import copy
from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, structs
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.tesla.values import DBC, CANBUS, GEAR_MAP, STEER_THRESHOLD, HW1_DECISION_WINDOW_FRAMES, HW1_DOUBLE_DOWN_WINDOW_FRAMES, HW1_ARM_WINDOW_FRAMES, TeslaFlags, TeslaLegacyParams, CAR, LEGACY_CARS

class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.can_define = CANDefine(DBC[CP.carFingerprint][Bus.party])

    if self.CP.carFingerprint in LEGACY_CARS:
      # CANBUS is process-global: reset it first, so a candidate constructed earlier in this
      # process (e.g. HW3, radar on bus 5) can't leave HW1 parsing the radar on the wrong bus
      CANBUS.powertrain, CANBUS.chassis, CANBUS.autopilot_powertrain, CANBUS.radar = 4, 5, 6, 1
      if self.CP.carFingerprint == CAR.TESLA_MODEL_S_HW3:
        CANBUS.chassis = 1
        CANBUS.radar = 5
      elif self.CP.carFingerprint in (CAR.TESLA_MODEL_S_HW1, CAR.TESLA_MODEL_X_HW1, ):
        CANBUS.powertrain = CANBUS.party
        CANBUS.autopilot_powertrain = CANBUS.autopilot_party

      self.can_define_party = CANDefine(DBC[CP.carFingerprint][Bus.party])
      self.can_define_pt = CANDefine(DBC[CP.carFingerprint][Bus.pt])
      self.can_define_chassis = CANDefine(DBC[CP.carFingerprint][Bus.chassis])
      self.can_defines = {
        **self.can_define_party.dv,
        **self.can_define_pt.dv,
        **self.can_define_chassis.dv,
      }
      self.shifter_values = self.can_defines["DI_torque2"]["DI_gear"]
    else:
      self.shifter_values = self.can_define.dv["DI_systemStatus"]["DI_gear"]

    self.autopark = False
    self.autopark_prev = False
    self.cruise_enabled_prev = False

    self.hands_on_level = 0
    self.hw1_driver_mode = "off"  # off/pending/comma/factory, see tesla_legacy.h
    self.hw1_pending_frames = 0
    self.hw1_frame = 0
    self.hw1_last_down_frame = None
    self.hw1_arm_frame = None
    self.hw1_down_prev = False
    self.hw1_armed = False
    self.hw1_eac_log_prev: tuple[int, int] | None = None  # diagnostic logging only, never control
    self.das_control = None

  def update_autopark_state(self, autopark_now: bool, cruise_enabled: bool):
    if autopark_now and not self.autopark_prev and not self.cruise_enabled_prev:
      self.autopark = True
    if not autopark_now:
      self.autopark = False
    self.autopark_prev = autopark_now
    self.cruise_enabled_prev = cruise_enabled

  def update_hw1_driver_mode(self, cruise_enabled: bool, steering_type: int, stalk: int = 0, autopark: bool = False):
    # Regular commands stay factory: single pull stock TACC, double pull stock Autosteer.
    # Comma only from pressing the cruise stalk DOWN twice starting disengaged
    # (SpdCtrlLvr_Stat DN_1ST=32/DN_2ND=8). Manuals say up/down can itself engage cruise,
    # so the first down may engage TACC and the second land in the window; if down does
    # not engage, the double down arms comma for 10 s and a single pull completes it.
    # Camera ANGLE_CONTROL (1) in the window is factory at once. Panda mirrors this and
    # is the authority. Stalk values are DBC/manual evidence, not yet capture-proven.
    mode_prev, armed_prev = self.hw1_driver_mode, self.hw1_armed
    self.hw1_frame += 1
    if self.hw1_driver_mode == "off" and self.hw1_armed and self.hw1_frame - self.hw1_arm_frame >= HW1_ARM_WINDOW_FRAMES:
      self.hw1_armed = False
    if not cruise_enabled and self.hw1_driver_mode != "off":
      self.hw1_driver_mode, self.hw1_armed, self.hw1_last_down_frame = "off", False, None
    down_now = stalk in (32, 8)
    # Panda ignores down edges during Autopark (tesla_legacy.h) but still updates its
    # down-prev below, and does not clear a pre-existing arm. Mirror that exactly:
    # counting them here armed Python alone, then panda latched factory on cruise.
    if down_now and not self.hw1_down_prev and not autopark and self.hw1_driver_mode in ("off", "pending"):
      if self.hw1_last_down_frame is not None and self.hw1_frame - self.hw1_last_down_frame <= HW1_DOUBLE_DOWN_WINDOW_FRAMES:
        self.hw1_armed, self.hw1_arm_frame, self.hw1_last_down_frame = True, self.hw1_frame, None
      else:
        self.hw1_last_down_frame = self.hw1_frame
    self.hw1_down_prev = down_now

    if not cruise_enabled:
      pass
    elif self.hw1_driver_mode == "off":
      self.hw1_driver_mode, self.hw1_pending_frames = "pending", 0
      if steering_type == 1:
        self.hw1_driver_mode, self.hw1_armed = "factory", False
    elif self.hw1_driver_mode == "pending":
      if steering_type == 1:
        self.hw1_driver_mode, self.hw1_armed = "factory", False
      else:
        self.hw1_pending_frames += 1
        if self.hw1_pending_frames >= HW1_DECISION_WINDOW_FRAMES:
          self.hw1_driver_mode, self.hw1_armed = ("comma" if self.hw1_armed else "factory"), False
    elif self.hw1_driver_mode == "comma" and steering_type == 1:
      self.hw1_driver_mode = "blocked"  # late/ambiguous: neither steers until cruise off
    if (self.hw1_driver_mode, self.hw1_armed) != (mode_prev, armed_prev):  # edges only, diagnostic
      carlog.warning(f"tesla hw1 driver mode {mode_prev} -> {self.hw1_driver_mode} (armed {armed_prev} -> {self.hw1_armed})")
    return self.hw1_driver_mode

  def update(self, can_parsers) -> structs.CarState:
    if self.CP.carFingerprint in LEGACY_CARS:
      return self.update_legacy(can_parsers)

    cp_party = can_parsers[Bus.party]
    cp_ap_party = can_parsers[Bus.ap_party]
    ret = structs.CarState()

    # Vehicle speed
    ret.vEgoRaw = cp_party.vl["DI_speed"]["DI_vehicleSpeed"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)

    # Gas pedal
    ret.gasPressed = cp_party.vl["DI_systemStatus"]["DI_accelPedalPos"] > 0

    # Brake pedal
    ret.brakePressed = cp_party.vl["ESP_status"]["ESP_driverBrakeApply"] == 2

    # Steering wheel
    epas_status = cp_party.vl["EPAS3S_sysStatus"]
    self.hands_on_level = epas_status["EPAS3S_handsOnLevel"]
    ret.steeringAngleDeg = -epas_status["EPAS3S_internalSAS"]
    ret.steeringRateDeg = -cp_ap_party.vl["SCCM_steeringAngleSensor"]["SCCM_steeringAngleSpeed"]
    ret.steeringTorque = -epas_status["EPAS3S_torsionBarTorque"]

    # stock handsOnLevel uses >0.5 for 0.25s, but is too slow
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > STEER_THRESHOLD, 5)

    eac_status = self.can_define.dv["EPAS3S_sysStatus"]["EPAS3S_eacStatus"].get(int(epas_status["EPAS3S_eacStatus"]), None)
    ret.steerFaultPermanent = eac_status == "EAC_FAULT"
    ret.steerFaultTemporary = eac_status == "EAC_INHIBITED"

    # FSD disengages using union of handsOnLevel (slow overrides) and high angle rate faults (fast overrides, high speed)
    eac_error_code = self.can_define.dv["EPAS3S_sysStatus"]["EPAS3S_eacErrorCode"].get(int(epas_status["EPAS3S_eacErrorCode"]), None)
    ret.steeringDisengage = self.hands_on_level >= 3 or (eac_status == "EAC_INHIBITED" and
                                                         eac_error_code == "EAC_ERROR_HIGH_ANGLE_RATE_SAFETY")

    # Cruise state
    cruise_state = self.can_define.dv["DI_state"]["DI_cruiseState"].get(int(cp_party.vl["DI_state"]["DI_cruiseState"]), None)
    speed_units = self.can_define.dv["DI_state"]["DI_speedUnits"].get(int(cp_party.vl["DI_state"]["DI_speedUnits"]), None)

    autopark_state = self.can_define.dv["DI_state"]["DI_autoparkState"].get(int(cp_party.vl["DI_state"]["DI_autoparkState"]), None)
    cruise_enabled = cruise_state in ("ENABLED", "STANDSTILL", "OVERRIDE", "PRE_FAULT", "PRE_CANCEL")
    self.update_autopark_state(autopark_state in ("ACTIVE", "COMPLETE", "SELFPARK_STARTED"), cruise_enabled)

    # Match panda safety cruise engaged logic
    ret.cruiseState.enabled = cruise_enabled and not self.autopark
    if speed_units == "KPH":
      ret.cruiseState.speed = max(cp_party.vl["DI_state"]["DI_digitalSpeed"] * CV.KPH_TO_MS, 1e-3)
    elif speed_units == "MPH":
      ret.cruiseState.speed = max(cp_party.vl["DI_state"]["DI_digitalSpeed"] * CV.MPH_TO_MS, 1e-3)
    ret.cruiseState.available = cruise_state == "STANDBY" or ret.cruiseState.enabled
    ret.cruiseState.standstill = False  # This needs to be false, since we can resume from stop without sending anything special
    ret.standstill = cp_party.vl["ESP_B"]["ESP_vehicleStandstillSts"] == 1
    ret.accFaulted = cruise_state == "FAULT"

    # Gear
    ret.gearShifter = GEAR_MAP[self.can_define.dv["DI_systemStatus"]["DI_gear"].get(int(cp_party.vl["DI_systemStatus"]["DI_gear"]), "DI_GEAR_INVALID")]

    # Doors
    ret.doorOpen = cp_party.vl["UI_warning"]["anyDoorOpen"] == 1

    # Blinkers
    ret.leftBlinker = cp_party.vl["UI_warning"]["leftBlinkerBlinking"] in (1, 2)
    ret.rightBlinker = cp_party.vl["UI_warning"]["rightBlinkerBlinking"] in (1, 2)

    # Seatbelt
    ret.seatbeltUnlatched = cp_party.vl["UI_warning"]["buckleStatus"] != 1

    # Blindspot
    ret.leftBlindspot = cp_ap_party.vl["DAS_status"]["DAS_blindSpotRearLeft"] != 0
    ret.rightBlindspot = cp_ap_party.vl["DAS_status"]["DAS_blindSpotRearRight"] != 0

    # AEB
    ret.stockAeb = cp_ap_party.vl["DAS_control"]["DAS_aebEvent"] == 1

    # LKAS
    ret.stockLkas = cp_ap_party.vl["DAS_steeringControl"]["DAS_steeringControlType"] == 2  # LANE_KEEP_ASSIST

    # Stock Autosteer should be off (includes FSD)
    # TODO: find for TESLA_MODEL_X and HW2.5 vehicles
    if not (self.CP.flags & TeslaFlags.MISSING_DAS_SETTINGS):
      ret.invalidLkasSetting = cp_ap_party.vl["DAS_settings"]["DAS_autosteerEnabled"] != 0

    # Buttons # ToDo: add Gap adjust button

    # Messages needed by carcontroller
    self.das_control = copy.copy(cp_ap_party.vl["DAS_control"])

    return ret

  def update_legacy(self, can_parsers) -> structs.CarState:
    cp_party = can_parsers[Bus.party]
    cp_ap_party = can_parsers[Bus.ap_party]
    cp_pt = can_parsers[Bus.pt]
    cp_ap_pt = can_parsers[Bus.ap_pt]
    cp_chassis = can_parsers[Bus.chassis]
    ret = structs.CarState()

    # Vehicle speed
    ret.vEgoRaw = cp_chassis.vl["ESP_B"]["ESP_vehicleSpeed"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)

    # Gas pedal
    ret.gasPressed = cp_pt.vl["DI_torque1"]["DI_pedalPos"] > 0

    # Brake pedal
    ret.brakePressed = cp_chassis.vl["BrakeMessage"]["driverBrakeStatus"] == 2

    # Steering wheel
    if self.CP.carFingerprint == CAR.TESLA_MODEL_S_HW3:
      epas_status = cp_party.vl["EPAS_sysStatus"]
    else:
      epas_status = cp_chassis.vl["EPAS_sysStatus"]
    self.hands_on_level = epas_status["EPAS_handsOnLevel"]
    ret.steeringAngleDeg = -epas_status["EPAS_internalSAS"]
    ret.steeringRateDeg = -cp_chassis.vl["STW_ANGLHP_STAT"]["StW_AnglHP_Spd"]
    ret.steeringTorque = -epas_status["EPAS_torsionBarTorque"]

    # stock handsOnLevel uses >0.5 for 0.25s, but is too slow
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > STEER_THRESHOLD, 5)

    eac_status = self.can_defines["EPAS_sysStatus"]["EPAS_eacStatus"].get(int(epas_status["EPAS_eacStatus"]), None)
    ret.steerFaultPermanent = eac_status == "EAC_FAULT"
    ret.steerFaultTemporary = eac_status == "EAC_INHIBITED"

    # FSD disengages using union of handsOnLevel (slow overrides) and high angle rate faults (fast overrides, high speed)
    eac_error_code = self.can_defines["EPAS_sysStatus"]["EPAS_eacErrorCode"].get(int(epas_status["EPAS_eacErrorCode"]), None)
    ret.steeringDisengage = self.hands_on_level >= 3 or (eac_status == "EAC_INHIBITED" and
                                                         eac_error_code == "EAC_ERROR_HIGH_ANGLE_RATE_SAFETY")
    # Cruise state
    cruise_state = self.can_defines["DI_state"]["DI_cruiseState"].get(int(cp_chassis.vl["DI_state"]["DI_cruiseState"]), None)
    speed_units = self.can_defines["DI_state"]["DI_speedUnits"].get(int(cp_chassis.vl["DI_state"]["DI_speedUnits"]), None)

    cruise_enabled = cruise_state in ("ENABLED", "STANDSTILL", "OVERRIDE", "PRE_FAULT", "PRE_CANCEL")

    if self.CP.carFingerprint in (CAR.TESLA_MODEL_S_HW1, CAR.TESLA_MODEL_X_HW1):
      # Autopark/Summon is commanded by the camera in DAS_accState (DBC values, upstream PR
      # #4130; untested on a real HW1 car here). Without this, cruise reads enabled during Autopark and openpilot
      # would spam DAS_control cancels at it while panda blocks the stock steering.
      acc_state = self.can_defines["DAS_control"]["DAS_accState"].get(int(cp_ap_pt.vl["DAS_control"]["DAS_accState"]), None)
      self.update_autopark_state(acc_state in ("APC_BACKWARD", "APC_FORWARD", "APC_COMPLETE", "APC_SELFPARK_START"), cruise_enabled)

    # Match panda safety cruise engaged logic. On HW1 openpilot only sees cruise enabled
    # once comma has latched: pending and factory keep it completely disengaged.
    if self.CP.carFingerprint in (CAR.TESLA_MODEL_S_HW1, CAR.TESLA_MODEL_X_HW1):
      self.update_hw1_driver_mode(cruise_enabled and not self.autopark,
                                  int(cp_ap_party.vl["DAS_steeringControl"]["DAS_steeringControlType"]),
                                  int(cp_chassis.vl["STW_ACTN_RQ"]["SpdCtrlLvr_Stat"]), autopark=self.autopark)
      ret.cruiseState.enabled = self.hw1_driver_mode == "comma"
    else:
      ret.cruiseState.enabled = cruise_enabled and not self.autopark
    if speed_units == "KPH":
      ret.cruiseState.speed = max(cp_chassis.vl["DI_state"]["DI_digitalSpeed"] * CV.KPH_TO_MS, 1e-3)
    elif speed_units == "MPH":
      ret.cruiseState.speed = max(cp_chassis.vl["DI_state"]["DI_digitalSpeed"] * CV.MPH_TO_MS, 1e-3)
    ret.cruiseState.available = cruise_state == "STANDBY" or cruise_enabled
    # cruiseState.standstill stays False on purpose, HW1 included. Setting it from DI STANDSTILL
    # would pin longcontrol in its stopping state until the DI leaves standstill by itself, and
    # Tesla has neither a resume message in this port nor a resumeRequired event upstream, so it
    # could deadlock stop-and-go instead of prompting the driver. Whether HW1 needs a stalk/gas
    # input to resume is unproven and must come from a stock TACC capture, not a guessed ACC_HOLD.
    ret.cruiseState.standstill = False
    ret.standstill = cruise_state == "STANDSTILL"
    if self.CP.carFingerprint in (CAR.TESLA_MODEL_S_HW1, CAR.TESLA_MODEL_X_HW1):
      # Real standstill from ESP speed as well: DI cruise STANDSTILL alone is not a vehicle signal
      ret.standstill = ret.standstill or abs(ret.vEgoRaw) < 0.1
      # DI_vehicleHoldState (already-parsed DI_state): 3 = STANDSTILL, the DI is holding the car.
      # Upstream this is only a warning alert under openpilot longitudinal, never a disable.
      # No parkingBrake: tesla_can has only an unvalued MCU_parkBrakeRequest, no EPB state.
      ret.brakeHoldActive = cp_chassis.vl["DI_state"]["DI_vehicleHoldState"] == 3
    ret.accFaulted = cruise_state == "FAULT"

    # Gear
    ret.gearShifter = GEAR_MAP[self.can_defines["DI_torque2"]["DI_gear"].get(int(cp_chassis.vl["DI_torque2"]["DI_gear"]), "DI_GEAR_INVALID")]

    # Doors
    DOORS = ["DOOR_STATE_FL", "DOOR_STATE_FR", "DOOR_STATE_RL", "DOOR_STATE_RR", "DOOR_STATE_FrontTrunk", "BOOT_STATE"]
    ret.doorOpen = any((self.can_defines["GTW_carState"][door].get(int(cp_chassis.vl["GTW_carState"][door]), "OPEN") == "OPEN") for door in DOORS)

    # Blinkers
    if self.CP.carFingerprint == CAR.TESLA_MODEL_X_HW1:
      ret.leftBlinker = cp_chassis.vl["STW_ACTN_RQ"]["TurnIndLvr_Stat"] == 1
      ret.rightBlinker = cp_chassis.vl["STW_ACTN_RQ"]["TurnIndLvr_Stat"] == 2
    else:
      ret.leftBlinker = cp_chassis.vl["GTW_carState"]["BC_indicatorLStatus"] == 1
      ret.rightBlinker = cp_chassis.vl["GTW_carState"]["BC_indicatorRStatus"] == 1

    # Seatbelt
    if self.CP.flags & TeslaLegacyParams.NO_SDM1:
      ret.seatbeltUnlatched = cp_chassis.vl["RCM_status"]["RCM_buckleDriverStatus"] != 1
    else:
      ret.seatbeltUnlatched = cp_chassis.vl["SDM1"]["SDM_bcklDrivStatus"] != 1

    # AEB
    ret.stockAeb = cp_ap_pt.vl["DAS_control"]["DAS_aebEvent"] == 1

    # LKAS
    ret.stockLkas = cp_ap_party.vl["DAS_steeringControl"]["DAS_steeringControlType"] == 2  # LANE_KEEP_ASSIST

    # A factory angle command appearing only after comma latched does not switch systems
    # mid-engagement: both stop steering, and this warns the driver to
    # cancel first, then double pull. In pending/factory it is the chosen system, no alert.
    # Keep it for the whole blocked latch (until cruise off), not only while the camera
    # still sends type 1: otherwise neither system steers with no explanation on screen.
    # No opendbc control path reads invalidLkasSetting; openpilot only turns it into an event.
    # 0x399 AutopilotStatus is deliberately not parsed: unvalidated on a 2014 car, and lazily
    # adding a message that may be absent would fail canValid.
    if self.CP.carFingerprint in (CAR.TESLA_MODEL_S_HW1, CAR.TESLA_MODEL_X_HW1):
      ret.invalidLkasSetting = self.hw1_driver_mode == "blocked"

    # Buttons # ToDo: add Gap adjust button

    if self.CP.carFingerprint in (CAR.TESLA_MODEL_S_HW1, CAR.TESLA_MODEL_X_HW1):
      # Edges only, logged last so the context is this frame's (raw values keep
      # unnamed/SNA codes visible); fault handling above is unchanged
      eac_now = (int(epas_status["EPAS_eacStatus"]), int(epas_status["EPAS_eacErrorCode"]))
      if eac_now != self.hw1_eac_log_prev:
        carlog.warning(f"tesla hw1 eac status {eac_status} ({eac_now[0]}), error {eac_error_code} ({eac_now[1]}), "
                       f"v_ego_raw={ret.vEgoRaw:.2f} m/s, angle={ret.steeringAngleDeg:.1f} deg, rate={ret.steeringRateDeg:.1f} deg/s, "
                       f"hands_on={int(self.hands_on_level)}, blinkers={int(ret.leftBlinker)}/{int(ret.rightBlinker)}, mode={self.hw1_driver_mode}")
        self.hw1_eac_log_prev = eac_now

    # Messages needed by carcontroller
    self.das_control = copy.copy(cp_ap_pt.vl["DAS_control"])

    return ret

  @staticmethod
  def get_can_parsers(CP):
    if CP.carFingerprint in LEGACY_CARS:
      return {
        Bus.party: CANParser(DBC[CP.carFingerprint][Bus.party], [], CANBUS.party),
        Bus.ap_party: CANParser(DBC[CP.carFingerprint][Bus.party], [], CANBUS.autopilot_party),
        Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CANBUS.powertrain),
        Bus.ap_pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CANBUS.autopilot_powertrain),
        Bus.chassis: CANParser(DBC[CP.carFingerprint][Bus.chassis], [], CANBUS.chassis if CP.carFingerprint == CAR.TESLA_MODEL_S_HW3 else CANBUS.party),
      }

    return {
      Bus.party: CANParser(DBC[CP.carFingerprint][Bus.party], [], CANBUS.party),
      Bus.ap_party: CANParser(DBC[CP.carFingerprint][Bus.party], [], CANBUS.autopilot_party)
    }
