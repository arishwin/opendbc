import math
from opendbc.car import DT_CTRL, structs
from opendbc.car.perodua.values import CAR
from opendbc.car.perodua.carcontroller import BRAKE_RISE_RATE
from opendbc.car.perodua.interface import CarInterface

FINGERPRINT = {i: {} for i in range(8)}


def _make_ci():
  CP = CarInterface.get_params(CAR.MYVI, FINGERPRINT, [], alpha_long=False, is_release=False, docs=False)
  ci = CarInterface(CP)
  ci.update([])  # populate CS.out + stock_* attrs from (empty) CAN
  ci.CS.out.gasPressed = False  # empty-CAN GAS_PEDAL_2 defaults decode as "pedal pressed"
  return ci


def _cc(accel, lead=False):
  CC = structs.CarControl()
  CC.enabled = True
  CC.latActive = True
  CC.longActive = True
  CC.actuators.accel = accel
  CC.hudControl.leadVisible = lead
  return CC


def _apply(ci, accel, now, n=1, lead=False):
  out = None
  for _ in range(n):
    out, _sends = ci.apply(_cc(accel, lead).as_reader(), now)
    now += int(DT_CTRL * 1e9)
  return out, now


def test_perodua_longitudinal_update_runs_and_is_sane():
  """Drive CarController.update() across the full accel range, speeds and lead states.

  Regression guard: a numpy scalar assigned to the capnp actuators.speed field raised a
  KjException and crash-looped `card` on-car (routes 000000fd/000000fe). The stock
  test_car_interfaces only calls update() with a default CarControl (accel == 0), so it
  never entered the positive-accel branch and missed it. Here we exercise that branch.
  """
  ci = _make_ci()
  now = 0
  for accel in (-3.0, -1.5, -0.2, 0.0, 0.2, 0.8, 1.5, 2.0):
    for v_ego in (0.0, 5.0, 13.0, 25.0):
      for lead in (False, True):
        for long_active in (False, True):
          ci.CS.out.vEgo = v_ego
          ci.CS.out.cruiseState.speedCluster = 25.0  # 90 km/h, leave headroom
          CC = structs.CarControl()
          CC.enabled = True
          CC.latActive = True
          CC.longActive = long_active
          CC.actuators.accel = accel
          CC.hudControl.leadVisible = lead
          out, _ = ci.apply(CC.as_reader(), now)  # reaching here means speed serialized cleanly
          now += int(DT_CTRL * 1e9)
          assert math.isfinite(out.speed) and out.speed >= 0.0, (accel, v_ego)
          assert out.speed <= 25.0 + 1e-3, f"des_speed {out.speed} exceeds set speed (accel={accel}, v={v_ego})"
          assert math.isfinite(out.accel)


def test_speed_command_continuous_through_zero_accel():
  """Regression: routes 00000102/104 showed the planner accel dithering through zero ~90x/min at
  steady cruise; the old fixed deadband stepped ACC_CMD by 4+ kph on every crossing (surging)."""
  v_ego = 13.9  # ~50 km/h
  speeds = {}
  for accel in (0.01, -0.01):
    ci = _make_ci()
    ci.CS.out.vEgo = v_ego
    ci.CS.out.cruiseState.speedCluster = 25.0
    out, _ = _apply(ci, accel, 0)
    speeds[accel] = out.speed
  assert abs(speeds[0.01] - speeds[-0.01]) < 1.0 * 0.278, \
    f"des_speed steps {speeds} across accel=0 (should be continuous within ~1 kph)"


def test_accel_feedback_can_reduce_a_capped_speed_gap():
  ci = _make_ci()
  ci.CS.out.vEgo = 5.5
  ci.CS.out.cruiseState.speedCluster = 25.0

  capped, now = _apply(ci, 2.0, 0, n=300, lead=True)
  assert ci.CC._long_sat
  capped_integral = ci.CC.long_pid.i
  _, now = _apply(ci, 2.0, now, n=20, lead=True)
  assert ci.CC.long_pid.i == capped_integral

  ci.CS.long_accel = 3.2
  recovered, _ = _apply(ci, 2.0, now, n=100, lead=True)
  assert ci.CC.long_pid.i < capped_integral
  assert recovered.speed < capped.speed - 0.2


def test_excess_accel_pulls_back_the_speed_command_before_the_integral_catches_up():
  ci = _make_ci()
  ci.CS.out.vEgo = 8.0
  ci.CS.out.cruiseState.speedCluster = 25.0
  ci.CS.long_accel = 1.0

  initial, now = _apply(ci, 1.0, 0, n=300)
  ci.CS.long_accel = 2.5
  corrected, _ = _apply(ci, 1.0, now, n=10)
  assert corrected.speed < initial.speed - 0.35


def test_no_friction_brake_in_coast_band():
  """Light decel must be a throttle lift (ACC_CMD below vEgo), not a brake tap."""
  ci = _make_ci()
  ci.CS.out.vEgo = 13.9
  ci.CS.out.cruiseState.speedCluster = 25.0
  _, now = _apply(ci, -0.2, 0, n=50)
  assert not ci.CC.brake_active and ci.CC.last_op_brake == 0.0
  # debounced engage below ACCEL_BRAKE_ON: not within 0.1 s, but after 0.3 s of persistent intent
  _, now = _apply(ci, -0.5, now, n=10)
  assert not ci.CC.brake_active, "brake engaged before the debounce elapsed"
  _, now = _apply(ci, -0.5, now, n=20)
  assert ci.CC.brake_active
  # hysteresis: holds through the band between OFF and ON, releases above OFF
  _, now = _apply(ci, -0.15, now, n=10)
  assert ci.CC.brake_active, "brake should hold through hysteresis band"
  _, now = _apply(ci, -0.05, now, n=10)
  assert not ci.CC.brake_active


def test_brake_rise_is_slew_limited():
  """Regression: on re-engage behind a close lead the planner steps 0 -> -3 m/s^2; the old code
  hit max brake within 400 ms (route 00000104 t=470, 4.9 m/s^3 head-nod)."""
  ci = _make_ci()
  ci.CS.out.vEgo = 13.9
  ci.CS.out.cruiseState.speedCluster = 25.0
  _, now = _apply(ci, -3.0, 0)
  first = ci.CC.last_op_brake
  assert first <= BRAKE_RISE_RATE * DT_CTRL + 1e-6, f"brake stepped to {first} on first frame"
  _, now = _apply(ci, -3.0, now, n=int(1.0 / DT_CTRL))
  assert ci.CC.last_op_brake > 1.0, "brake should reach deep braking within a second"
  # release is instant
  _, now = _apply(ci, 0.5, now)
  assert ci.CC.last_op_brake == 0.0


def test_launch_holds_zero_gap_until_brake_pump_released():
  """Regression: route 00000104 t=429 - 5.2 m/s^3 lurch at motion onset from torque tip-in while
  the brake pump was still bleeding off. The command must hold zero gap until the pump releases."""
  ci = _make_ci()
  ci.CS.out.vEgo = 0.0
  ci.CS.out.standstill = True
  ci.CS.out.cruiseState.speedCluster = 25.0
  # standstill hold: brake applied, pump builds
  _, now = _apply(ci, -1.0, 0, n=100)
  assert ci.CC.last_pump > 0.05, "pump should be applied during standstill hold"
  # green light: planner goes positive, car has not moved yet
  out, now = _apply(ci, 1.0, now, n=10)
  assert ci.CC.launch_hold
  assert out.speed <= 0.01, f"commanded speed {out.speed} while pump still at {ci.CC.last_pump}"
  # pump bleeds off within ~0.5 s, then the ramp starts
  out, now = _apply(ci, 1.0, now, n=60)
  assert ci.CC.last_pump <= 0.05
  ci.CS.out.standstill = False  # creep got the car moving
  out, now = _apply(ci, 1.0, now, n=50)
  assert not ci.CC.launch_hold
  assert out.speed > 0.2, "command should ramp once the brake is fully released"


def test_command_continuous_and_no_brake_under_planner_dither():
  """Regression: at steady cruise the planner accel dithers through zero (~90 sign flips/min on
  routes 00000102/104); the command must stay slew-continuous and never tap the friction brake."""
  ci = _make_ci()
  ci.CS.out.vEgo = 13.9
  ci.CS.out.cruiseState.speedCluster = 25.0
  now, prev, max_step = 0, None, 0.0
  for _ in range(8):
    for accel in (0.5, -0.2):
      for _ in range(30):  # 0.3 s per phase
        out, _ = ci.apply(_cc(accel).as_reader(), now)
        now += int(DT_CTRL * 1e9)
        if prev is not None:
          max_step = max(max_step, abs(out.speed - prev))
        prev = out.speed
  assert ci.CC.last_op_brake == 0.0, "friction brake tapped during coast-band dither"
  # per-frame command step bounded by the fall slew (40 kph/s -> ~0.111 m/s per 100 Hz frame)
  assert max_step < 0.12, f"speed command stepped {max_step:.3f} m/s in one frame"
