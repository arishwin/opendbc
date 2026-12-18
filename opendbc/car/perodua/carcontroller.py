from opendbc.can.packer import CANPacker

from opendbc.car.can_definitions import CanData
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.perodua.peroduacan import create_can_steer_command, create_accel_command, perodua_buttons,\
                                       create_brake_command, create_hud
from opendbc.car.perodua.values import DBC, CarControllerParams, cluster_speed_ratio
from opendbc.car.common.pid import PIDController
from numpy import clip, interp
from opendbc.car import DT_CTRL, Bus
from opendbc.car.common.conversions import Conversions as CV

from bisect import bisect_left

BRAKE_THRESHOLD = 0.01
BRAKE_MAG = [BRAKE_THRESHOLD,.32,.46,.61,.76,.90,1.06,1.21,1.35,1.51,4.0]
PUMP_VALS = [0, .1, .2, .3, .4, .5, .6, .7, .8, .9, 1.0]
PUMP_RESET_INTERVAL = 1.5
PUMP_RESET_DURATION = 0.1

BRAKE_M = 1.4

# the ECU responds to the gap between ACC_CMD and its internal speed, so the lookahead sets
# how much speed error one m/s^2 of requested accel produces. A bigger error is needed at
# higher speed to make the ECU downshift / open the throttle against the reduced engine headroom.
SPEED_LOOKAHEAD_BP = [0., 3.8, 10.9, 21.9, 36.4]  # m/s (true units)
SPEED_LOOKAHEAD_V = [1.0, 1.2, 1.4, 1.6, 1.8]    # s

# Transfer-inversion gap controller (replaces the lookahead for positive accel), TRUE units.
# kph of (ACC_CMD - ECU internal speed) gap per 1 m/s^2 of requested accel. Measured from routes
# 00000104/00000128 in true units: (ACC_CMD - UI_SPEED)/kinA ~= 3-4 kph/(m/s^2), nearly flat
# 5-40 km/h. The old table ([5..90], steeply speed-growing) was fit while vEgo read 24% low and
# mostly compensated the resulting speed-proportional command deficit - the "weak servo needing
# 30-40 kph gaps" premise was a scale artifact; real gaps are a few kph, like stock. Points above
# ~40 km/h are conservative extrapolation (engine headroom does shrink with speed) - refit from
# the full maneuver suite.
GAP_GAIN_BP = [2.0, 5.5, 11.0, 18.0, 25.0, 40.0]   # m/s true (~7,20,40,65,90,145 km/h)
GAP_GAIN_V  = [3.0, 3.5, 4.0, 6.0, 9.0, 15.0]      # kph of gap per (m/s^2)
GAP_DEADBAND_KPH = 1.5     # stock ACC holds speed within ~+-1.5 kph of its internal speed
GAP_DEADBAND_RAMP = 0.3    # m/s^2 of request over which the deadband gap fades in, so the command
                           # is continuous through accel=0 instead of stepping by the full deadband
LEAD_GAP_CAP_KPH = 8.0     # cap commanded gap when a lead is visible (preserve fine following);
                           # the old 12 was in deficit-inflated units (effective true value ~5-9)
# Low-speed gap cap: sanity backstop only. The original tight values ([3,5,8,14,30], pre-dating the
# command slew and the always-on closed loop) limited launch authority to <1 m/s^2 and could not
# track the maneuver suite's +1.5 m/s^2 "start from stop" (route 0000011d). Launch jerk is now
# guarded by the rise slew + closed-loop pull-back, not by starving the command.
LOWSPEED_GAP_CAP_BP = [0., 6.5, 13.0, 26.0, 39.0]   # kph (true)
LOWSPEED_GAP_CAP_V = [8.0, 10.0, 14.0, 20.0, 30.0]  # max positive ACC_CMD-vEgo gap, kph

# Closed-loop accel correction wrapping the open-loop gap-inversion above. Feedback is the measured
# longitudinal accel (KINEMATICS 0x1F0, the Daihatsu GVC analogue). The integral of
# (target - measured) accel is added to the feedforward accel request, then inverted through
# GAP_GAIN to a gap. Expressing the correction in accel units keeps the loop gain ~speed-invariant
# (GAP_GAIN cancels the plant DC gain). Integral-dominant (kp=0), like the Toyota long PID.
# CONSERVATIVE start gains: an offline sim can't verify closed-loop stability against the real
# plant, so these are intentionally gentle - tune up on-car.
LONG_ACCEL_KP = 0.0
LONG_ACCEL_KI = 0.5
LONG_ACCEL_OVERSHOOT_KP = 0.8  # reduce positive speed demand when measured acceleration exceeds the request
LONG_I_MAX = 0.8       # m/s^2 cap on the integral alone; enough for grade compensation (~7% grade)
                       # without letting a wound-up integral hold a large gap after the target collapses
ACCEL_REQ_MAX = 5.0    # m/s^2 ceiling on the (feedforward + integral) accel request; the REAL command
                       # bound is the downstream set-speed-headroom clip, so keep this high enough that
                       # it doesn't artificially throttle the integral (FF alone is ~a_target ~2)
A_MEAS_TAU = 0.20      # s, low-pass time constant on the measured accel

# Low-speed jerk fixes (diagnosed on routes 00000100/101: launch + 5-20 km/h is where felt jerk lives,
# and it is OUR command, not ECU tip-in). At launch the gap-inversion lands des_speed as a near-instant
# step (74-105 kph/s) the ECU chases into a ~2.6 m/s^2 spike (un-commanded creep launches are smooth
# ~1.0). Route 00000104 still showed a re-engage at 8-15 km/h building a 14-16 kph gap in
# under a second, followed by a measured accel spike and brake correction. Cap the low-speed gap and
# slew the RISING speed command below LAUNCH_SLEW_VEGO so the deadband floor ramps in instead of
# stepping. And the closed-loop integral pumps the command faster at low speed (raises jerk), so bleed
# it out below LOWSPEED_KI_OFF. The ~0.9-1.0 mean|jerk| floor below this is plant-intrinsic (ECU servo
# decoupled at R2~0.01 + driveline lash) and is NOT reachable from the speed command - do not chase it.
LAUNCH_SLEW_VEGO = 40.0 * CV.KPH_TO_MS   # only slew the rising command below 40 true km/h
LAUNCH_SLEW_KPH_S = 12.0                  # max rise rate of the speed command at launch/low speed

# Launch handoff (route 00000104 t=429: 5.2 m/s^3 jerk AT motion onset with ~zero commanded gap and
# the pump still at 0.2 - the lurch is torque tip-in against a still-releasing brake, not the gap
# ramp). Hold the speed command at vEgo (zero gap) until the pump has fully bled off, then ramp.
LAUNCH_PUMP_RELEASED = 0.05

# The closed-loop integral is ACTIVE at low speed on purpose: route 00000102 t=269 showed the ECU
# tipping in to 1.65 m/s^2 against a 1.06 target at 7 km/h with nothing pulling the command back
# (the old LOWSPEED_KI_OFF unwind disabled the loop below 18 km/h). Its original justification -
# the integral pumping the command too fast at low speed - is gone now that the command rise is
# slew-capped at LAUNCH_SLEW_KPH_S; windup is bounded by LONG_I_MAX, the saturation freeze and the
# coast-band bleed. A negative integral (a_meas > target) shrinks the gap toward zero, actively
# countering low-speed tip-in overshoot.

# Steady-cruise chatter fixes (routes 00000102/00000104: at constant speed the planner accel dithers
# +-0.3 m/s^2 through zero ~90x/min; the old code stepped the full deadband gap on every 0+ crossing
# and tapped the friction brake on every 0- crossing -> constant surging + brake pulses).
# Light decel is left to the ECU (ACC_CMD below its internal speed = throttle lift / engine braking).
# CONFIRMED against stock captures (route 00000004--e1af24a36f, release3 dashcam, segs 7/8/11/12,
# 17-39 kph): stock holds IS_ACCEL with ACC_CMD 0.5-5 kph BELOW cluster speed and ZERO brake for 8+s
# (measured accel ~-0.33 m/s^2 = throttle lift), and flips to IS_DECEL + MAGNITUDE ~0.1-0.2 only
# around -0.5 m/s^2 of achieved decel. So the friction brake only engages below ACCEL_BRAKE_ON
# (slightly keener than stock's transition), with hysteresis, and its magnitude is offset so it is
# continuous at the engage point (offset mapping reproduces stock's mag->decel points: stock mag
# ~0.65 -> -0.87 m/s^2, ~1.0 -> -1.6). The rise of the brake command is slew-limited: at re-engage
# with a close lead the planner steps 0 -> -3 m/s^2 and the old code hit max pump within 400 ms
# (route 00000104 t=470, 4.9 m/s^3 head-nod). 2.5 mag/s ~= 3.5 m/s^2/s of decel build, still faster
# than the planner's own jerk envelope, so stopping capability is not meaningfully delayed.
ACCEL_BRAKE_ON = -0.25    # m/s^2: engage friction brake below this...
BRAKE_ON_FRAMES = 15      # ...only after it persists this long (0.15 s; planner dither spans -0.25)
ACCEL_BRAKE_URGENT = -0.8 # m/s^2: engage immediately below this, no debounce
ACCEL_BRAKE_OFF = -0.10   # m/s^2: release it above this
BRAKE_RISE_RATE = 2.5     # brake magnitude units per second, rise only (release is instant)

# global speed-command slew (on top of the tighter low-speed launch slew): keeps ACC_CMD continuous
# through accel-sign changes, closed-loop integral collapse and override re-engage instead of
# stepping 10-15 kph in one frame (the ECU chases such steps into a jerk). Fall is only limited
# outside friction braking - decel intent still lands promptly and the brake has its own slew.
DES_SPEED_RISE_KPH_S = 30.0
DES_SPEED_FALL_KPH_S = 40.0


class BrakingStatus:
  STANDSTILL_INIT = 0
  BRAKE_HOLD = 1
  PUMP_RESET = 2


def apply_steer_torque_limits(apply_torque, apply_torque_last, driver_torque, blinkerOn, LIMITS):

  # limits due to driver torque and lane change
  reduced_torque_mult = 10 if blinkerOn else 1.5
  driver_max_torque = 255 + driver_torque * reduced_torque_mult
  driver_min_torque = -255 - driver_torque * reduced_torque_mult
  max_steer_allowed = max(min(255, driver_max_torque), 0)
  min_steer_allowed = min(max(-255, driver_min_torque), 0)
  apply_torque = clip(apply_torque, min_steer_allowed, max_steer_allowed)

  # slow rate if steer torque increases in magnitude
  if apply_torque_last > 0:
    apply_torque = clip(apply_torque, max(apply_torque_last - LIMITS.STEER_DELTA_DOWN, -LIMITS.STEER_DELTA_UP),
                        apply_torque_last + LIMITS.STEER_DELTA_UP)
  else:
    apply_torque = clip(apply_torque, apply_torque_last - LIMITS.STEER_DELTA_UP,
                        min(apply_torque_last + LIMITS.STEER_DELTA_DOWN, LIMITS.STEER_DELTA_UP))

  return int(round(float(apply_torque)))


# reset pump every PUMP_RESET_INTERVAL seconds for. Reset to zero for PUMP_RESET_DURATION
def standstill_brake(min_accel, ts_last, ts_now, prev_status):
  brake = min_accel
  status = prev_status

  dt = ts_now - ts_last
  if prev_status == BrakingStatus.PUMP_RESET and dt > PUMP_RESET_DURATION:
    status = BrakingStatus.BRAKE_HOLD
    ts_last = ts_now

  if prev_status == BrakingStatus.BRAKE_HOLD and dt > PUMP_RESET_INTERVAL:
    status = BrakingStatus.PUMP_RESET
    ts_last = ts_now

  if prev_status == BrakingStatus.STANDSTILL_INIT and dt > PUMP_RESET_INTERVAL:
    status = BrakingStatus.PUMP_RESET
    ts_last = ts_now

  if status == BrakingStatus.PUMP_RESET:
    brake = 0

  return brake, status, ts_last


def psd_brake(apply_brake, last_pump):
  # reversed engineered from Ativa stock braking
  # this is necessary for noiseless pump braking
  pump = PUMP_VALS[bisect_left(BRAKE_MAG, apply_brake)]

  # make sure the pump value decrease and increases within 0.1
  # to prevent brake bleeding.
  # TODO does it really prevent brake bleed?
  if abs(pump - last_pump) > 0.1:
    pump = last_pump + clip(pump - last_pump, -0.1, 0.1)
  last_pump = pump

  if apply_brake >= BRAKE_THRESHOLD:
    brake_req = 1
  else:
    brake_req = 0

  return pump, brake_req, last_pump


# 100hz rate_limit
def rate_limit_positive_speed(x, last):
  if x > last:
    return min(x, last + 0.006)
  else:
    return x


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.last_steer = 0
    self.steer_rate_limited = False
    self.steering_direction = False
    self.brake_pressed = False
    self.params = CarControllerParams()
    self.packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    self.brake = 0
    self.last_pump = 0

    # standstill globals
    self.prev_ts = 0.
    self.standstill_status = BrakingStatus.STANDSTILL_INIT
    self.min_standstill_accel = 0

    self.stockLdw = False
    self.frame = 0

    self.using_stock_acc = False
    self.fingerprint = CP.carFingerprint

    self.last_des_speed = 0
    self.keepalive_enabled = CP.openpilotLongitudinalControl

    # closed-loop longitudinal accel correction
    self.a_meas = 0.0
    self._long_sat = False
    self.long_pid = PIDController(LONG_ACCEL_KP, LONG_ACCEL_KI, k_f=1.0,
                                  pos_limit=ACCEL_REQ_MAX, neg_limit=0.0, rate=int(1 / DT_CTRL))

    # friction brake engage hysteresis/debounce + rise slew state
    self.brake_active = False
    self.brake_on_cnt = 0
    self.last_op_brake = 0.0
    # launch handoff: hold zero gap after standstill until the brake pump has released
    self.launch_hold = False

  def update(self, CC, CS, now_nanos):
    can_sends = []

    # Use openpilot engagement for gating
    lat_active = CC.latActive
    long_active = CC.longActive
    actuators = CC.actuators
    lead_visible = CC.hudControl.leadVisible
    rlane_visible = CC.hudControl.rightLaneVisible
    llane_visible = CC.hudControl.leftLaneVisible
    pcm_cancel_cmd = CC.cruiseControl.cancel

    # steer
    new_steer = int(round(actuators.torque * self.params.STEER_MAX))

    isBlinkerOn = CS.out.leftBlinker != CS.out.rightBlinker
    apply_steer = apply_steer_torque_limits(new_steer, self.last_steer, CS.out.steeringTorqueEps, isBlinkerOn, self.params)

    ts = self.frame * DT_CTRL

    # speed and brake. dnga is speed controlled: the positive-accel PID is done by the car, which
    # only responds to a sizeable gap between ACC_CMD and its internal speed. Size the gap from the
    # inverted transfer and clip to the set speed (strong request -> target near set speed, ECU ramps).
    acceleration = (actuators.accel - CS.stock_brake_mag * 0.85) if CS.out.vEgo > 0.25 else actuators.accel
    # measured longitudinal accel feedback (KINEMATICS 0x1F0), low-pass filtered
    self.a_meas += (DT_CTRL / A_MEAS_TAU) * (CS.long_accel - self.a_meas)

    # friction brake engage/release hysteresis around the coast band, with an engage debounce so
    # planner dither across the threshold cannot tap the brake (urgent decel engages immediately)
    if not long_active or CS.out.gasPressed:
      self.brake_active = False
      self.brake_on_cnt = 0
    elif self.brake_active:
      self.brake_active = acceleration < ACCEL_BRAKE_OFF
      self.brake_on_cnt = 0
    else:
      self.brake_on_cnt = self.brake_on_cnt + 1 if acceleration < ACCEL_BRAKE_ON else 0
      self.brake_active = acceleration < ACCEL_BRAKE_URGENT or self.brake_on_cnt >= BRAKE_ON_FRAMES

    if acceleration > 0.:
      gain = float(interp(CS.out.vEgo, GAP_GAIN_BP, GAP_GAIN_V))   # kph of gap per m/s^2
      # closed loop: integrate (target - measured) accel onto the feedforward accel request, then
      # invert through the transfer to a speed gap. The speed-gap caps only limit increases,
      # so excess measured acceleration can still pull the request back below a cap.
      accel_error = acceleration - self.a_meas
      freeze_integrator = not long_active or (self._long_sat and accel_error > 0.)
      self.long_pid.update(accel_error, feedforward=acceleration, speed=CS.out.vEgo, freeze_integrator=freeze_integrator)
      self.long_pid.i = float(clip(self.long_pid.i, -LONG_I_MAX, LONG_I_MAX))
      overshoot_correction = min(accel_error, 0.) * LONG_ACCEL_OVERSHOOT_KP
      accel_req = float(clip(self.long_pid.p + self.long_pid.i + self.long_pid.f + overshoot_correction, 0., ACCEL_REQ_MAX))
      # deadband fades in with the request so the gap is continuous through accel=0
      gap_kph = gain * accel_req + GAP_DEADBAND_KPH * float(clip(accel_req / GAP_DEADBAND_RAMP, 0., 1.))
      sat = False
      if lead_visible and gap_kph > LEAD_GAP_CAP_KPH:   # behind a lead stay gentle; lean on the brake
        gap_kph = LEAD_GAP_CAP_KPH
        sat = True
      v_ego_kph = CS.out.vEgo * CV.MS_TO_KPH
      low_speed_gap_cap = float(interp(v_ego_kph, LOWSPEED_GAP_CAP_BP, LOWSPEED_GAP_CAP_V))
      if v_ego_kph < LOWSPEED_GAP_CAP_BP[-1] and gap_kph > low_speed_gap_cap:
        gap_kph = low_speed_gap_cap
        sat = True
      # the set speed is a cluster-scale value: bring it into wheel-true kph via the ratio
      # before differencing (mixing domains understated headroom by the scale margin)
      set_speed_kph = CS.out.cruiseState.speedCluster * CV.MS_TO_KPH
      headroom_kph = max(0., set_speed_kph / cluster_speed_ratio(CS.out.vEgo) - v_ego_kph)
      if gap_kph > headroom_kph:
        gap_kph = headroom_kph
        sat = True
      self._long_sat = sat
      # plain float: capnp actuators.speed rejects numpy scalars (clip/interp/pid return numpy)
      des_speed = float(CS.out.vEgo + max(gap_kph, 0.) * CV.KPH_TO_MS)
    else:
      if self.brake_active:
        # real decel intent: drop the closed-loop push entirely
        self.long_pid.reset()
      else:
        # coast band: bleed the integral gently instead of hard-resetting it, so a momentary
        # dip of the planner accel through zero does not sawtooth the gap on the way back up
        self.long_pid.update(0., feedforward=0., speed=CS.out.vEgo, override=True)
      self._long_sat = False
      speed_lookahead_s = float(interp(CS.out.vEgo, SPEED_LOOKAHEAD_BP, SPEED_LOOKAHEAD_V))
      des_speed = max(CS.out.vEgo + acceleration * speed_lookahead_s, 0.)

    # command slew: tight rise at launch/low speed (the ECU chases steps into a jerky spike),
    # gentler global rise above that, and a fall limit outside friction braking so accel-sign
    # changes / integral collapse / re-engage cannot step the command 10+ kph in one frame.
    # plain float() - capnp actuators.speed rejects numpy scalars.
    if long_active and not self.brake_active:
      rise_kph_s = LAUNCH_SLEW_KPH_S if CS.out.vEgo < LAUNCH_SLEW_VEGO else DES_SPEED_RISE_KPH_S
      des_speed = float(clip(des_speed,
                             self.last_des_speed - (DES_SPEED_FALL_KPH_S * CV.KPH_TO_MS) * DT_CTRL,
                             self.last_des_speed + (rise_kph_s * CV.KPH_TO_MS) * DT_CTRL))

    # launch handoff: after a standstill hold, do not ask the ECU for torque while the brake pump
    # is still bleeding off - hold the command at vEgo (zero gap) until it has fully released,
    # then let the ramp above take over. Torque against a dragging brake is the launch lurch.
    # (arm only while the pump is actually applied, else a lingering standstill flag would re-arm
    # after release and pin the command at zero - a deadlock on an incline where creep can't move)
    if long_active and CS.out.standstill and self.last_pump > LAUNCH_PUMP_RELEASED:
      self.launch_hold = True
    elif not long_active:
      self.launch_hold = False
    if self.launch_hold and acceleration > 0.:
      if self.last_pump > LAUNCH_PUMP_RELEASED:
        des_speed = float(min(des_speed, CS.out.vEgo))
      else:
        self.launch_hold = False

    # the ECU tracks ACC_CMD against its internal cluster-scale speed, which reads ~5% above
    # wheel speed. Sent in wheel-speed scale the command carries a speed-proportional deficit
    # (~5 kph at 100 km/h) that swallows the accel request, so convert the target into the
    # cluster scale. Uses the same ratio as the set-speed conversion in carstate so that at
    # steady state ACC_CMD == SET_SPEED.
    acc_cmd_speed = des_speed * cluster_speed_ratio(CS.out.vEgo)
    # offset by the engage threshold so the magnitude is continuous at brake engagement, and
    # slew-limit the rise so a stepped decel target builds brake pressure instead of grabbing
    op_brake = clip((-acceleration + ACCEL_BRAKE_ON) / BRAKE_M, 0., 1.25) if self.brake_active else 0.
    op_brake = min(op_brake, self.last_op_brake + BRAKE_RISE_RATE * DT_CTRL)
    self.last_op_brake = op_brake
    apply_brake = max(CS.stock_brake_mag * 0.6, op_brake)

    if apply_brake > 0:
      self.last_des_speed = CS.out.vEgo
    else:
      self.last_des_speed = des_speed

    # positive des_speed rate limit
    # if CS.out.vEgo > 8.33:
    #   des_speed = rate_limit_positive_speed(des_speed, self.last_des_speed)

    # reduce max brake at low speed to reduce jerk. TODO: more elegant way to do this?
    if CS.out.vEgo < 3.7:
      apply_brake = clip(apply_brake, 0., 0.8)

    # always clear dtc for dnga for the first 10s
    if self.frame <= 1000:
      can_sends.append(CanData(2015, b'\x01\x04\x00\x00\x00\x00\x00\x00', 0))

    if (self.frame % 2) == 0:
      # allow stock LDP passthrough
      self.stockLdw = CS.laneDepartWarning
      if self.stockLdw and not lat_active:
        apply_steer = -CS.ldpSteerV

      steer_req = (lat_active or self.stockLdw) and CS.lkas_latch and not CS.lkaDisabled
      can_sends.append(create_can_steer_command(self.packer, apply_steer, steer_req, (self.frame / 2) % 16))

    # CAN controlled longitudinal
    if (self.frame % 5) == 0:
      # spam cancel if op cancel
      if pcm_cancel_cmd:
        can_sends.append(perodua_buttons(self.packer, 0, 0, 1))

      # standstill logic
      if long_active and apply_brake > 0 and CS.out.standstill:
        if self.standstill_status == BrakingStatus.STANDSTILL_INIT:
          self.min_standstill_accel = apply_brake + 0.2
        apply_brake, self.standstill_status, self.prev_ts = standstill_brake(self.min_standstill_accel, self.prev_ts, ts, self.standstill_status)
      else:
        self.standstill_status = BrakingStatus.STANDSTILL_INIT
        self.prev_ts = ts

      # PSD brake logic
      pump, brake_req, self.last_pump = psd_brake(apply_brake, self.last_pump)

      can_sends.append(create_accel_command(self.packer, CS.out.cruiseState.speedCluster,
                       CS.out.cruiseState.available, long_active, lead_visible,
                       acc_cmd_speed, apply_brake, pump, CS.distance_val))

      # Let stock AEB kick in only when system not engaged
      aeb = not long_active and CS.aebV
      can_sends.append(create_brake_command(self.packer, long_active, brake_req, pump, apply_brake, aeb))
      can_sends.append(create_hud(self.packer, CS.out.cruiseState.available and CS.lkas_latch, lat_active, llane_visible,
                                  rlane_visible, self.stockLdw, CS.out.stockFcw, CS.out.stockAeb, CS.frontDepartWarning,
                                  CS.stock_lkc_off, CS.stock_fcw_off))

    self.last_steer = apply_steer
    new_actuators = actuators.as_builder()
    new_actuators.torque = apply_steer / self.params.STEER_MAX
    new_actuators.speed = des_speed

    self.frame += 1
    return new_actuators, can_sends
