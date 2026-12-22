import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.lateral import apply_steer_angle_limits_vm
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.tesla.teslacan import TeslaCAN
from opendbc.car.tesla.values import CarControllerParams, CANBUS, CAR
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.tesla.preap.carcontroller import PreAPLongController, init_preap_can
from opendbc.car.tesla.preap.stock_cc_spoofer import StockCCSpoofer
from opendbc.car.tesla.preap.stalk_acc import StalkACC
from opendbc.car.tesla.preap.nap_conf import nap_conf as _nap_conf
from opendbc.car.common.conversions import Conversions as CV
import time as _time


def get_safety_CP():
  # We use the TESLA_MODEL_Y platform for lateral limiting to match safety
  # A Model 3 at 40 m/s using the Model Y limits sees a <0.3% difference in max angle (from curvature factor)
  from opendbc.car.tesla.interface import CarInterface
  return CarInterface.get_non_essential_params("TESLA_MODEL_Y")


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.apply_angle_last = 0
    self.packer = CANPacker(dbc_names[Bus.party])
    self.tesla_can = TeslaCAN(CP, self.packer)

    # Vehicle model used for lateral limiting
    self.VM = VehicleModel(get_safety_CP())

    if CP.carFingerprint == CAR.TESLA_MODEL_S_PREAP:
      self.packers = {CANBUS.party: CANPacker(dbc_names[Bus.party]),
                      CANBUS.autopilot_party: CANPacker(dbc_names[Bus.party])}
      self.preap_long = PreAPLongController()
      self.stock_cc = StockCCSpoofer()
      self.stalk_acc = StalkACC()
      self._last_driver_stalk_ms = -10000
      self.tesla_can = init_preap_can(dbc_names, self.packers)
      # Limiter vehicle model must match the safety VM params
      # (wheelbase 2.960, steer ratio 15.0 from the pre-AP platform specs).
      from opendbc.car.tesla.interface import CarInterface
      self.VM = VehicleModel(CarInterface.get_non_essential_params("TESLA_MODEL_S_PREAP"))

  def update(self, CC, CS, now_nanos):
    if self.CP.carFingerprint == CAR.TESLA_MODEL_S_PREAP:
      return self._update_preap(CC, CS)
    actuators = CC.actuators
    can_sends = []

    # Tesla EPS enforces disabling steering on heavy lateral override force.
    # When enabling in a tight curve, we wait until user reduces steering force to start steering.
    # Canceling is done on rising edge and is handled generically with CC.cruiseControl.cancel
    lat_active = CC.latActive and CS.hands_on_level < 3

    if self.frame % 2 == 0:
      # Angular rate limit based on speed
      self.apply_angle_last = apply_steer_angle_limits_vm(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw, CS.out.steeringAngleDeg,
                                                          lat_active, CarControllerParams, self.VM)

      can_sends.append(self.tesla_can.create_steering_control(self.apply_angle_last, lat_active))

    if self.frame % 10 == 0:
      can_sends.append(self.tesla_can.create_steering_allowed())

    # Longitudinal control
    if self.CP.openpilotLongitudinalControl:
      if self.frame % 4 == 0:
        state = 13 if CC.cruiseControl.cancel else 4  # 4=ACC_ON, 13=ACC_CANCEL_GENERIC_SILENT
        accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
        cntr = (self.frame // 4) % 8
        can_sends.append(self.tesla_can.create_longitudinal_command(state, accel, cntr, CS.out.vEgo, CC.longActive))

    else:
      # Increment counter so cancel is prioritized even without openpilot longitudinal
      if CC.cruiseControl.cancel:
        cntr = (CS.das_control["DAS_controlCounter"] + 1) % 8
        can_sends.append(self.tesla_can.create_longitudinal_command(13, 0, cntr, CS.out.vEgo, False))

    # TODO: HUD control
    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last

    self.frame += 1
    return new_actuators, can_sends


  def _update_preap(self, CC, CS):
    actuators = CC.actuators
    can_sends = []

    lat_active = CC.latActive and CS.hands_on_level < 3

    if self.frame % 2 == 0:
      self.apply_angle_last = apply_steer_angle_limits_vm(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw, CS.out.steeringAngleDeg,
                                                          lat_active, CarControllerParams, self.VM)
      cntr = (self.frame // 2) % 16
      can_sends.append(self.tesla_can.create_steering_control(cntr, self.apply_angle_last, lat_active))
      # EPB_epasControl mode 1 (EAC allow) is gated by controls_allowed in
      # panda safety; only request it while lateral is active.
      can_sends.append(self.tesla_can.create_epas_control(cntr, 1 if lat_active else 0))

    # One-frame edge events for teslaCC{Engaged,Disengaged} alerts
    CS.pccEvent = None

    if self.CP.openpilotLongitudinalControl:
      can_sends.extend(self.preap_long.update(CC, CS, self.frame, self.tesla_can, CANBUS.party))

    # Stalk-emulated ACC (no pedal, follow-lead opt-in)
    CS.preap_acc_step_button = None
    if self.CP.openpilotLongitudinalControl and not _nap_conf.use_pedal and _nap_conf.follow_lead_enabled:
      driver_stalk_ms = getattr(CS, "preap_driver_stalk_ms", -10000)
      if driver_stalk_ms != self._last_driver_stalk_ms:
        self._last_driver_stalk_ms = driver_stalk_ms
        if int(_time.time() * 1000) - driver_stalk_ms < 3000:
          self.stalk_acc.note_driver_stalk(self.frame)
      units = getattr(CS, "speed_units", "MPH") or "MPH"
      to_units = CV.MS_TO_MPH if units == "MPH" else CV.MS_TO_KPH
      CS.preap_acc_step_button = self.stalk_acc.update(
        frame=self.frame,
        active=bool(CC.longActive and CS.cruiseEnabled),
        accel=float(actuators.accel),
        v_ego_units=float(CS.out.vEgo) * to_units,
        set_speed_units=getattr(CS, "di_cruise_set_units", None),
        max_speed_units=float(CC.hudControl.setSpeed) * to_units if CC.hudControl.setSpeed > 0 else None,
        speed_units=units,
        di_cruise_state=getattr(CS, "di_cruise_state", "OFF"),
        gas_pressed=bool(CS.out.gasPressed),
        brake_pressed=bool(getattr(CS, "real_brake_pressed", False)),
      )

    # Stock-CC stalk spoofs (CANCEL / SET_ACCEL), the only 0x45 TX path
    can_sends.extend(self.stock_cc.update(CS, self.frame, self.tesla_can, CANBUS.party))
    if self.stock_cc.pcc_event:
      CS.pccEvent = self.stock_cc.pcc_event

    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last

    self.frame += 1
    return new_actuators, can_sends
