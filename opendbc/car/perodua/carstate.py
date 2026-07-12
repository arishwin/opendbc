from enum import StrEnum

from opendbc.can.parser import CANParser
from opendbc.can import CANDefine
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car import create_button_events, Bus, structs
from opendbc.car.interfaces import CarStateBase
from opendbc.car.perodua.values import DBC, HUD_MULTIPLIER, cluster_speed_ratio
from time import time # existing infra to reuse?

from opendbc.car.perodua.values import CarControllerParams

ButtonType = structs.CarState.ButtonEvent.Type
SEC_HOLD_TO_STEP_SPEED = 0.6

# gasPressed = the GAS_PEDAL_2.GAS_PEDAL_STEP contact switch (pressed when 0), the true
# DRIVER-pedal signal on this platform. Do NOT derive it from GAS_PEDAL.APPS_1: APPS is the
# post-arbitration throttle/pedal-position signal and reads up to ~48% when the ACC ECU itself
# accelerates with no foot on the pedal (route 00000104 t=575-580 it tracks the commanded gap
# 1:1; 886/886 engaged-acceleration frames read >2% while the switch correctly read 0). An
# APPS-thresholded gasPressed self-cancelled every ACC acceleration through its own throttle
# feedback (route 0000011d, ~2 Hz). The switch's apparent "unreliability while cruising" in
# earlier analysis was an artifact of using APPS as ground truth: its coast-time "false"
# presses are a genuinely resting foot (pedal touched, throttle closed - matches the any-touch
# override semantics), and its "missed" presses were ACC throttle, not a foot.
# Used RAW, no debounce: release resumes control instantly (user preference). A sub-250ms
# contact flicker from a feathering foot therefore re-engages long for a blink (~1x/min of
# pedal-riding), which the controller's command slew and brake engage-debounce render inert.


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.CP = CP
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    self.shifter_values = can_define.dv["TRANSMISSION"]['GEAR']
    self.is_cruise_latch = False
    self.cruise_speed = 30 * CV.KPH_TO_MS
    self.cruise_speed_counter = 0

    self.is_plus_btn_latch = False
    self.is_minus_btn_latch = False
    # shared by both + and - button, since release of another button will reset this
    self.rising_edge_since = 0
    self.last_frame = time() # todo: existing infra to reuse?
    self.dt = 0

    self.stock_lkc_off = True
    self.stock_fcw_off = True
    self.lkas_rdy = True
    self.lkas_latch = True # Set LKAS for Perodua to True by default
    self.lkas_btn_rising_edge_seen = False
    self.stock_acc_engaged = False
    self.stock_acc_cmd = 0
    self.stock_brake_mag = 0
    self.stock_acc_set_speed = 0

    self.laneDepartWarning = 0
    self.frontDepartWarning = 0
    self.ldpSteerV = 0
    self.aebV = 0
    self.long_accel = 0.0  # measured longitudinal accel (KINEMATICS 0x1F0 / GVC analogue), m/s^2

    self.distance_button = 0
    self.lkaDisabled = 0

    self.p = CarControllerParams(CP)
    self.prev_distance_val = -1

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    ret = structs.CarState()

    self.lkaDisabled = not self.lkas_latch

    # only the front wheel speed signal is usable (rear overflows to 0 at ~60 km/h).
    # parse_wheel_speeds applies CP.wheelSpeedFactor (1.31): the raw signal reads ~24% LOW.
    # Factor verified against GPS Doppler: 1.3086 +-0.5%, speed-invariant 14-75 km/h, 3 routes.
    # The factor was defined since the original port but never applied here - every historical
    # calibration was made in the shrunken units. Do not bypass the helper again.
    ws = cp.vl["WHEEL_SPEED"]['WHEELSPEED_F']
    self.parse_wheel_speeds(ret, ws, ws, ws, ws)
    ret.standstill = ret.vEgoRaw < 0.01

    # measured longitudinal acceleration from the chassis G-sensor (KINEMATICS 0x1F0, PT bus,
    # the Daihatsu analogue of Toyota GVC). Used as closed-loop accel feedback in the controller.
    self.long_accel = float(cp.vl["KINEMATICS"]["LONG_ACCEL"])

    # safety checks to engage
    can_gear = int(cp.vl["TRANSMISSION"]['GEAR'])

    ret.doorOpen = any([cp.vl["METER_CLUSTER"]['MAIN_DOOR'],
                     cp.vl["METER_CLUSTER"]['LEFT_FRONT_DOOR'],
                     cp.vl["METER_CLUSTER"]['RIGHT_BACK_DOOR'],
                     cp.vl["METER_CLUSTER"]['LEFT_BACK_DOOR']])

    ret.seatbeltUnlatched = cp.vl["METER_CLUSTER"]['SEAT_BELT_WARNING'] == 1 or cp.vl["METER_CLUSTER"]['SEAT_BELT_WARNING2'] == 1
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(can_gear, None))

    self.is_cruise_latch = False if (ret.doorOpen or ret.seatbeltUnlatched) else self.is_cruise_latch

    # gas pedal: driver contact switch, raw; never APPS (see comment at top)
    ret.gasPressed = not bool(cp.vl["GAS_PEDAL_2"]["GAS_PEDAL_STEP"])

    # brake pedal
    ret.brakePressed = bool(cp.vl["BRAKE"]['BRAKE_ENGAGED'])

    # steer
    ret.steeringAngleDeg = cp.vl["STEERING_MODULE"]['STEER_ANGLE']
    ret.steeringTorque = cp.vl["STEERING_MODULE"]['MAIN_TORQUE']
    ret.steeringTorqueEps = cp.vl["EPS_SHAFT_TORQUE"]['STEERING_TORQUE']
    ret.steeringPressed = bool(abs(ret.steeringTorqueEps) > 30)

    ret.vEgoCluster = cp.vl["BUTTONS"]["UI_SPEED"] * CV.KPH_TO_MS * HUD_MULTIPLIER
    self.frontDepartWarning = bool(cp_cam.vl["LKAS_HUD"]["FRONT_DEPART"])
    self.laneDepartWarning = bool(cp_cam.vl["LKAS_HUD"]["LDA_ALERT"])
    self.ldpSteerV = cp_cam.vl["STEERING_LKAS"]['STEER_CMD']
    self.aebV = cp_cam.vl["ACC_BRAKE"]['AEB_1019']

    ret.stockAeb = bool(cp_cam.vl["LKAS_HUD"]['AEB_BRAKE'])
    ret.stockFcw = bool(cp_cam.vl["LKAS_HUD"]['AEB_ALARM'])
    self.stock_lkc_off = bool(cp_cam.vl["LKAS_HUD"]['LDA_OFF'])
    self.lkas_rdy = bool(cp_cam.vl["LKAS_HUD"]['LKAS_SET'])
    self.stock_fcw_off = bool(cp_cam.vl["LKAS_HUD"]['FCW_DISABLE'])

    self.stock_acc_cmd = cp_cam.vl["ACC_CMD_HUD"]["ACC_CMD"] # kph
    self.stock_acc_engaged = self.stock_acc_cmd > 0
    self.stock_acc_set_speed = cp_cam.vl["ACC_CMD_HUD"]["SET_SPEED"] #kph
    self.stock_brake_mag = -1 * cp_cam.vl["ACC_BRAKE"]["MAGNITUDE"]

    # logic to engage LKC
    if bool(cp.vl["BUTTONS"]['LKC_BTN']):
      if not self.lkas_btn_rising_edge_seen:
        self.lkas_btn_rising_edge_seen = True

    if self.lkas_btn_rising_edge_seen and not bool(cp.vl["BUTTONS"]['LKC_BTN']):
      self.lkas_latch = not self.lkas_latch
      self.lkas_btn_rising_edge_seen = False

    ret.cruiseState.available = bool(cp_cam.vl["ACC_CMD_HUD"]["SET_ME_1_2"])
    self.distance_val = int(cp_cam.vl["ACC_CMD_HUD"]['FOLLOW_DISTANCE'])
    self.prev_distance_val = self.distance_val
    prev_distance_button = self.distance_button
    self.distance_button = cp.vl["BUTTONS"]["DISTANCE_BTN"]
    ret.buttonEvents = create_button_events(self.distance_button, prev_distance_button, {1: ButtonType.gapAdjustCruise})
    self.prev_distance_val = self.distance_val

    minus_button = bool(cp.vl["PCM_BUTTONS"]["SET_MINUS"])
    plus_button = bool(cp.vl["PCM_BUTTONS"]["RES_PLUS"])

    if self.is_cruise_latch:
      cur_time = time()
      self.dt += cur_time - self.last_frame
      self.last_frame = cur_time

      # Handle + button (increase speed)
      if self.is_plus_btn_latch != plus_button:
        if not plus_button:  # Released
          if cur_time - self.rising_edge_since < 1:
            self.cruise_speed += CV.KPH_TO_MS
        else:  # Pressed
          self.rising_edge_since = cur_time
          self.dt = 0
      elif plus_button:
        while self.dt >= SEC_HOLD_TO_STEP_SPEED:
          kph = self.cruise_speed * CV.MS_TO_KPH
          kph += 5 - (kph % 5)  # Step up to next multiple of 5
          self.cruise_speed = kph * CV.KPH_TO_MS
          self.dt -= SEC_HOLD_TO_STEP_SPEED

      # Handle - button (decrease speed)
      if self.is_minus_btn_latch != minus_button:
        if not minus_button:  # Released
          if cur_time - self.rising_edge_since < 1:
            self.cruise_speed -= CV.KPH_TO_MS
        else:  # Pressed
          self.rising_edge_since = cur_time
          self.dt = 0
      elif minus_button:
        while self.dt >= SEC_HOLD_TO_STEP_SPEED:
          kph = self.cruise_speed * CV.MS_TO_KPH
          kph = max(30, ((kph // 5) - 1) * 5)  # Step down to next multiple of 5
          self.cruise_speed = kph * CV.KPH_TO_MS
          self.dt -= SEC_HOLD_TO_STEP_SPEED

    # Logic to activate cruise
    if not self.is_cruise_latch:
      if self.is_plus_btn_latch and not plus_button:
        self.is_cruise_latch = True
      elif self.is_minus_btn_latch and not minus_button:
        self.cruise_speed = max(30 * CV.KPH_TO_MS, ret.vEgoCluster)
        self.is_cruise_latch = True

    self.is_plus_btn_latch = plus_button
    self.is_minus_btn_latch = minus_button

    if bool(cp.vl["PCM_BUTTONS"]["CANCEL"]):
      self.is_cruise_latch = False

    if ret.brakePressed:
      self.is_cruise_latch = False

    # set speed in range of 30 - 140kmh only
    self.cruise_speed = max(min(self.cruise_speed, 140 * CV.KPH_TO_MS), 30 * CV.KPH_TO_MS)
    ret.cruiseState.speedCluster = self.cruise_speed
    ret.cruiseState.speed = ret.cruiseState.speedCluster / cluster_speed_ratio(ret.vEgo)

    ret.cruiseState.standstill = False
    ret.cruiseState.nonAdaptive = False
    ret.cruiseState.enabled = self.is_cruise_latch
    if not ret.cruiseState.available:
      self.is_cruise_latch = False

    # button presses
    ret.leftBlinker = bool(cp.vl["METER_CLUSTER"]["LEFT_SIGNAL"])
    ret.rightBlinker = bool(cp.vl["METER_CLUSTER"]["RIGHT_SIGNAL"])
    ret.genericToggle = bool(cp.vl["RIGHT_STALK"]["GENERIC_TOGGLE"])

    # blindspot sensors
    ret.leftBlindspot = bool(cp.vl["BSM"]["BSM_CHIME"])
    ret.rightBlindspot = bool(cp.vl["BSM"]["BSM_CHIME"])

    return ret

  @staticmethod
  def get_can_parsers(CP) -> dict[StrEnum, CANParser]:
      return {
        Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
        Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2)
      }
