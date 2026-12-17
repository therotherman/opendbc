#!/usr/bin/env python3
import unittest
import numpy as np

from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.tesla.values import CarControllerParams, TeslaSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.car.vehicle_model import VehicleModel
from opendbc.can import CANDefine
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import CANPackerSafety, away_round, round_speed

MSG_DAS_steeringControl = 0x488
MSG_DAS_Control_HW1 = 0x2b9
MSG_DI_torque1 = 0x108  # HW1 uses different message ID

# tesla_legacy.h driver modes
HW1_OFF, HW1_PENDING, HW1_COMMA, HW1_FACTORY, HW1_BLOCKED = range(5)


def round_angle(apply_angle, can_offset=0):
  apply_angle_can = (apply_angle + 1638.35) / 0.1 + can_offset
  # 0.49999_ == 0.5
  rnd_offset = 1e-5 if apply_angle >= 0 else -1e-5
  return away_round(apply_angle_can + rnd_offset) * 0.1 - 1638.35


class TestTeslaHW1Safety(common.CarSafetyTest, common.AngleSteeringSafetyTest, common.LongitudinalAccelSafetyTest):
  # HW1 configuration - based on tesla_legacy.h
  RELAY_MALFUNCTION_ADDRS = {0: (MSG_DAS_steeringControl, MSG_DAS_Control_HW1)}
  FWD_BLACKLISTED_ADDRS = {2: [MSG_DAS_steeringControl, MSG_DAS_Control_HW1]}
  TX_MSGS = [[MSG_DAS_steeringControl, 0], [MSG_DAS_Control_HW1, 0]]

  STANDSTILL_THRESHOLD = 0.1
  LONGITUDINAL = True

  # Angle control limits
  STEER_ANGLE_MAX = 360  # deg
  DEG_TO_CAN = 10

  # Real time limits
  LATERAL_FREQUENCY = 50  # Hz

  # Long control limits
  MAX_ACCEL = 2.0
  MIN_ACCEL = -3.48
  INACTIVE_ACCEL = 0.0

  cnt_epas = 0
  cnt_angle_cmd = 0

  def _get_steer_cmd_angle_max(self, speed):
    return get_max_angle_vm(max(speed, 1), self.VM, CarControllerParams)

  def setUp(self):
    from opendbc.car.tesla.interface import CarInterface
    self.VM = VehicleModel(CarInterface.get_non_essential_params("TESLA_MODEL_S_HW3"))

    # HW1 uses tesla_can DBC for most messages
    self.packer = CANPackerSafety("tesla_can")

    self.define = CANDefine("tesla_can")
    self.acc_states = {d: v for v, d in self.define.dv["DAS_control"]["DAS_accState"].items()}
    self.steer_control_types = {d: v for v, d in
                                self.define.dv["DAS_steeringControl"]["DAS_steeringControlType"].items()}

    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.teslaLegacy, int(TeslaSafetyFlags.FLAG_HW1 | TeslaSafetyFlags.LONG_CONTROL))
    self.safety.init_tests()
    # OFF is the stock car (no openpilot TX at all), so the generic limit/forwarding
    # tests exercise the mode openpilot actually drives in. Mode transitions are
    # covered CAN-driven below; this only places the latch, it relaxes no limit.
    self._set_hw1_mode(HW1_COMMA)

  def _set_hw1_mode(self, mode):
    self.safety.safety_a.state.tesla_hw1_driver_mode = mode
    self.safety.safety_b.state.tesla_hw1_driver_mode = mode

  def _hw1_mode(self):
    return self.safety.safety_a.state.tesla_hw1_driver_mode

  def _angle_cmd_msg(self, angle: float, state: bool | int, increment_timer: bool = True, bus: int = 0):
    values = {"DAS_steeringAngleRequest": angle, "DAS_steeringControlType": state}
    if increment_timer:
      self.safety.set_timer(self.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.__class__.cnt_angle_cmd += 1
    return self.packer.make_can_msg_safety("DAS_steeringControl", bus, values)

  def _angle_meas_msg(self, angle: float, hands_on_level: int = 0, eac_status: int = 1, eac_error_code: int = 0):
    # HW1 uses EPAS_sysStatus message with EPAS_* signals (not EPAS3S_*)
    values = {
      "EPAS_internalSAS": angle,
      "EPAS_handsOnLevel": hands_on_level,
      "EPAS_eacStatus": eac_status,
      "EPAS_eacErrorCode": eac_error_code
    }
    return self.packer.make_can_msg_safety("EPAS_sysStatus", 0, values)

  def _user_brake_msg(self, brake):
    # HW1 uses BrakeMessage with driverBrakeStatus signal
    values = {"driverBrakeStatus": 2 if brake else 1}
    return self.packer.make_can_msg_safety("BrakeMessage", 0, values)

  def _speed_msg(self, speed):
    # HW1 uses ESP_B message with ESP_vehicleSpeed signal
    values = {"ESP_vehicleSpeed": speed * 3.6}  # Convert m/s to km/h
    return self.packer.make_can_msg_safety("ESP_B", 0, values)

  def _vehicle_moving_msg(self, speed: float):
    values = {"DI_cruiseState": 3 if speed <= self.STANDSTILL_THRESHOLD else 2}
    return self.packer.make_can_msg_safety("DI_state", 0, values)

  def _user_gas_msg(self, gas):
    # HW1 uses DI_torque1 message (0x108) with DI_pedalPos signal
    values = {"DI_pedalPos": gas}
    return self.packer.make_can_msg_safety("DI_torque1", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"DI_cruiseState": 2 if enable else 0}
    return self.packer.make_can_msg_safety("DI_state", 0, values)

  def _long_control_msg(self, set_speed, acc_state=4,  # ACC_ON
                        jerk_limits=(0, 0), accel_limits=(0, 0), aeb_event=0, bus=0):
    # HW1 uses DAS_control message (0x2b9)
    values = {
      "DAS_setSpeed": set_speed,
      "DAS_accState": acc_state,
      "DAS_aebEvent": aeb_event,
      "DAS_jerkMin": jerk_limits[0],
      "DAS_jerkMax": jerk_limits[1],
      "DAS_accelMin": accel_limits[0],
      "DAS_accelMax": accel_limits[1],
    }
    return self.packer.make_can_msg_safety("DAS_control", bus, values)

  def _accel_msg(self, accel: float):
    return self._long_control_msg(10, accel_limits=(accel, max(accel, 0)))

  def test_rx_hook(self):
    self._reset_hw1()  # OFF: a camera angle frame is stock traffic, not a mode command
    # Legacy models don't have checksums for most messages
    # Test basic message reception
    for msg_type in ("angle", "long", "speed"):
      for _ in range(5):
        if msg_type == "angle":
          msg = self._angle_cmd_msg(0, True, bus=2)
        elif msg_type == "long":
          msg = self._long_control_msg(0, bus=2)
        elif msg_type == "speed":
          msg = self._speed_msg(0)
        else:
          continue

        self.safety.set_controls_allowed(True)
        self.assertTrue(self._rx(msg))
        self.assertTrue(self.safety.get_controls_allowed())

  def test_vehicle_speed_measurements(self):
    # HW1 uses ESP_B message for speed
    self._common_measurement_test(self._speed_msg, 0, 285 / 3.6, 1,
                                  self.safety.get_vehicle_speed_min, self.safety.get_vehicle_speed_max)

  def test_steering_wheel_disengage(self):
    # Tesla disengages when the user forcibly overrides the locked-in angle steering control
    # Either when the hands on level is high, or if there is a high angle rate fault
    for hands_on_level in range(4):
      for eac_status in range(8):
        for eac_error_code in range(16):
          self.safety.set_controls_allowed(True)

          should_disengage = hands_on_level >= 3 or (eac_status == 0 and eac_error_code == 9)
          self.assertTrue(self._rx(self._angle_meas_msg(0, hands_on_level=hands_on_level, eac_status=eac_status,
                                                        eac_error_code=eac_error_code)))
          self.assertNotEqual(should_disengage, self.safety.get_controls_allowed())
          self.assertEqual(should_disengage, self.safety.get_steering_disengage_prev())

          # Should not recover
          self.assertTrue(self._rx(self._angle_meas_msg(0, hands_on_level=0, eac_status=1, eac_error_code=0)))
          self.assertNotEqual(should_disengage, self.safety.get_controls_allowed())
          self.assertFalse(self.safety.get_steering_disengage_prev())

  def test_steering_control_type(self):
    # Test valid steering control types
    self.safety.set_controls_allowed(True)
    for steer_control_type in range(4):
      should_tx = steer_control_type in (self.steer_control_types["NONE"],
                                         self.steer_control_types["ANGLE_CONTROL"])
      self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(0, state=steer_control_type)))

  def test_stock_lkas_passthrough(self):
    # TODO: make these generic passthrough tests
    no_lkas_msg = self._angle_cmd_msg(0, state=False)
    no_lkas_msg_cam = self._angle_cmd_msg(0, state=False, bus=2)  # type 0: type 1 in comma would latch blocked
    lkas_msg_cam = self._angle_cmd_msg(0, state=self.steer_control_types['LANE_KEEP_ASSIST'], bus=2)

    # stock system sends no LKAS -> no forwarding, and OP is allowed to TX
    self.assertEqual(1, self._rx(no_lkas_msg_cam))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, no_lkas_msg_cam.addr))
    self.assertTrue(self._tx(no_lkas_msg))

    # stock system sends LKAS -> forwarding, and OP is not allowed to TX
    self.assertEqual(1, self._rx(lkas_msg_cam))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, lkas_msg_cam.addr))
    self.assertFalse(self._tx(no_lkas_msg))

  def test_no_aeb(self):
    # Test that AEB events are blocked
    for aeb_event in range(4):
      self.assertEqual(self._tx(self._long_control_msg(10, aeb_event=aeb_event)), aeb_event == 0)

  def test_stock_aeb_passthrough(self):
    # HW1 AEB passthrough logic
    no_aeb_msg = self._long_control_msg(10, aeb_event=0)
    no_aeb_msg_cam = self._long_control_msg(10, aeb_event=0, bus=2)
    aeb_msg_cam = self._long_control_msg(10, aeb_event=1, bus=2)

    # stock system sends no AEB -> block forwarding, and OP is allowed to TX
    self.assertEqual(1, self._rx(no_aeb_msg_cam))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, no_aeb_msg_cam.addr))
    self.assertTrue(self._tx(no_aeb_msg))

    # stock system sends AEB -> allow forwarding, and OP is not allowed to TX
    self.assertEqual(1, self._rx(aeb_msg_cam))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, aeb_msg_cam.addr))
    self.assertFalse(self._tx(no_aeb_msg))

  def test_prevent_reverse(self):
    # Test reverse prevention logic - use the same test as modern Tesla
    self.safety.set_controls_allowed(True)

    # accel_min and accel_max are positive
    self.assertTrue(self._tx(self._long_control_msg(set_speed=10, accel_limits=(1.1, 0.8))))
    self.assertTrue(self._tx(self._long_control_msg(set_speed=0, accel_limits=(1.1, 0.8))))

    # accel_min and accel_max are both zero
    self.assertTrue(self._tx(self._long_control_msg(set_speed=10, accel_limits=(0, 0))))
    self.assertTrue(self._tx(self._long_control_msg(set_speed=0, accel_limits=(0, 0))))

    # accel_min and accel_max have opposing signs
    self.assertTrue(self._tx(self._long_control_msg(set_speed=10, accel_limits=(-0.8, 1.3))))
    self.assertTrue(self._tx(self._long_control_msg(set_speed=0, accel_limits=(0.8, -1.3))))
    self.assertTrue(self._tx(self._long_control_msg(set_speed=0, accel_limits=(0, -1.3))))

    # accel_min and accel_max are negative
    self.assertFalse(self._tx(self._long_control_msg(set_speed=10, accel_limits=(-1.1, -0.6))))
    self.assertFalse(self._tx(self._long_control_msg(set_speed=0, accel_limits=(-0.6, -1.1))))
    self.assertFalse(self._tx(self._long_control_msg(set_speed=0, accel_limits=(-0.1, -0.1))))

  def test_hw1_long_field_validation(self):
    self.safety.set_controls_allowed(True)
    # accState: only ACC_ON (4) and silent cancel (13, accel 0 only)
    for acc_state in range(16):
      self.assertEqual(acc_state in (4, 13), self._tx(self._long_control_msg(10, acc_state=acc_state)), acc_state)
    self.assertFalse(self._tx(self._long_control_msg(10, acc_state=13, accel_limits=(1.0, 1.0))))
    # setSpeed capped at 145 kph
    self.assertTrue(self._tx(self._long_control_msg(145)))
    self.assertFalse(self._tx(self._long_control_msg(145.1)))
    self.assertFalse(self._tx(self._long_control_msg(400)))
    # jerk limits: what the car port sends passes, beyond +/-4.9 m/s^3 does not
    self.assertTrue(self._tx(self._long_control_msg(10, jerk_limits=(-4.9, 4.9))))
    self.assertTrue(self._tx(self._long_control_msg(10, jerk_limits=(0, 0))))
    self.assertFalse(self._tx(self._long_control_msg(10, jerk_limits=(-5.5, 0))))
    self.assertFalse(self._tx(self._long_control_msg(10, jerk_limits=(0, 5.5))))
    # exact jerk bounds: jerkMin raw 344..508 (-4.912..0.008), jerkMax raw up to 83 (4.897)
    self.assertTrue(self._tx(self._long_control_msg(10, jerk_limits=(-4.912, 4.897))))
    self.assertTrue(self._tx(self._long_control_msg(10, jerk_limits=(0.008, 0))))
    self.assertFalse(self._tx(self._long_control_msg(10, jerk_limits=(-4.942, 0))))  # raw 343
    self.assertFalse(self._tx(self._long_control_msg(10, jerk_limits=(0.038, 0))))  # raw 509
    self.assertFalse(self._tx(self._long_control_msg(10, jerk_limits=(0, 4.956))))  # raw 84

  def test_hw1_stock_cancel_only_and_forwarding(self):
    # Without LONG_CONTROL: stock DAS_control is forwarded, openpilot TX is cancel-only
    self.safety.set_safety_hooks(CarParams.SafetyModel.teslaLegacy, int(TeslaSafetyFlags.FLAG_HW1))
    self.safety.init_tests()
    # OFF is the stock car: both stock messages forwarded
    self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_Control_HW1))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_steeringControl))
    # Stock TACC lead-following (DAS_control) is forwarded in every driver mode
    # without the longitudinal opt-in: decision window and late-factory blocked
    # mode stop steering, never Tesla's speed control or AEB message.
    for mode in (HW1_OFF, HW1_PENDING, HW1_COMMA, HW1_FACTORY, HW1_BLOCKED):
      self._set_hw1_mode(mode)
      self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_Control_HW1), mode)
    self._set_hw1_mode(HW1_COMMA)  # cancel-only TX is a comma-mode question
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, MSG_DAS_steeringControl))
    self.safety.set_controls_allowed(True)
    for acc_state in range(16):
      self.assertEqual(acc_state == 13, self._tx(self._long_control_msg(10, acc_state=acc_state)), acc_state)
    self.assertFalse(self._tx(self._long_control_msg(10, acc_state=13, accel_limits=(-1.0, 0))))
    self.assertFalse(self._tx(self._long_control_msg(200, acc_state=13)))
    # stock AEB still blocks even the cancel
    self.assertEqual(1, self._rx(self._long_control_msg(10, aeb_event=1, bus=2)))
    self.assertFalse(self._tx(self._long_control_msg(10, acc_state=13)))

  def _reset_hw1(self, longitudinal=True):
    param = TeslaSafetyFlags.FLAG_HW1 | (TeslaSafetyFlags.LONG_CONTROL if longitudinal else 0)
    self.safety.set_safety_hooks(CarParams.SafetyModel.teslaLegacy, int(param))
    self.safety.init_tests()

  def test_cruise_state_is_4_bits(self):
    # DI_cruiseState is 4 bits on legacy: undefined 8-15 must not alias onto an engaged state
    for cruise_state in range(16):
      self._reset_hw1()
      self.assertTrue(self._rx(self.packer.make_can_msg_safety("DI_state", 0, {"DI_cruiseState": cruise_state})))
      self.assertEqual(cruise_state in (2, 3, 4, 6, 7), self.safety.get_controls_allowed(), cruise_state)

  def test_autopark(self):
    for acc_state in (5, 6, 7, 11):  # APC_BACKWARD/FORWARD/COMPLETE/SELFPARK_START
      self._reset_hw1()
      self.assertTrue(self._rx(self._long_control_msg(10, acc_state=acc_state, bus=2)))
      # stock Autopark keeps its own steering and longitudinal, openpilot sends nothing
      self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_steeringControl))
      self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_Control_HW1))
      self.safety.set_controls_allowed(True)
      self.assertFalse(self._tx(self._angle_cmd_msg(0, state=False)))
      self.assertFalse(self._tx(self._long_control_msg(10, acc_state=13)))
      self.safety.set_controls_allowed(False)
      self.assertTrue(self._rx(self._pcm_status_msg(True)))
      self.assertFalse(self.safety.get_controls_allowed(), acc_state)
      # Autopark ends back in OFF, which is still the stock car; cruise then decides
      self.assertTrue(self._rx(self._long_control_msg(10, acc_state=4, bus=2)))
      self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_steeringControl))
      self.assertTrue(self._rx(self._pcm_status_msg(True)))
      self.assertTrue(self.safety.get_controls_allowed(), acc_state)

    # an APC state appearing while cruise is already engaged does not latch
    self._reset_hw1()
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    self.assertTrue(self._rx(self._long_control_msg(10, acc_state=6, bus=2)))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self._angle_cmd_msg(0, state=False)))

  def _stalk_msg(self, stalk):
    return self.packer.make_can_msg_safety("STW_ACTN_RQ", 0, {"SpdCtrlLvr_Stat": stalk})

  def test_hw1_driver_selection(self):
    # Regular single pull: factory only after the window, comma never engages
    self._reset_hw1()
    self.safety.set_timer(0)
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    self.safety.set_timer(1_500_000)
    self.assertTrue(self._rx(self._angle_cmd_msg(0, state=False, increment_timer=False, bus=2)))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_steeringControl))
    self.assertTrue(self._rx(self._pcm_status_msg(False)))

    # Double down (first may engage TACC), then comma latches at the window
    self._reset_hw1()
    self.safety.set_timer(0)
    self.assertTrue(self._rx(self._stalk_msg(32)))
    self.assertTrue(self._rx(self._stalk_msg(0)))
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    self.safety.set_timer(300_000)
    self.assertTrue(self._rx(self._stalk_msg(32)))
    self.assertTrue(self._rx(self._stalk_msg(0)))
    self.assertFalse(self._tx(self._angle_cmd_msg(0, state=True, increment_timer=False)))
    self.assertTrue(self._tx(self._angle_cmd_msg(0, state=False, increment_timer=False)))
    self.assertFalse(self._tx(self._long_control_msg(10, acc_state=13)))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, MSG_DAS_steeringControl))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_Control_HW1))  # stock TACC meanwhile
    self.safety.set_timer(1_400_000)
    self.assertTrue(self._rx(self._angle_cmd_msg(0, state=False, increment_timer=False, bus=2)))
    self.assertFalse(self._tx(self._angle_cmd_msg(0, state=True, increment_timer=False)))
    self.safety.set_timer(1_500_000)
    self.assertTrue(self._rx(self._angle_cmd_msg(0, state=False, increment_timer=False, bus=2)))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self._angle_cmd_msg(0, state=True, increment_timer=False)))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, MSG_DAS_steeringControl))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, MSG_DAS_Control_HW1))

    # Late factory command: no handoff, neither steers until cruise off
    self.assertTrue(self._rx(self._angle_cmd_msg(0, state=True, increment_timer=False, bus=2)))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self._tx(self._angle_cmd_msg(0, state=True, increment_timer=False)))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, MSG_DAS_steeringControl))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_Control_HW1))

    # Cancel, then double pull: factory latches, stock forwarded, openpilot sends nothing
    self.assertTrue(self._rx(self._pcm_status_msg(False)))
    self.safety.set_timer(2_000_000)
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    self.safety.set_timer(2_300_000)
    self.assertTrue(self._rx(self._angle_cmd_msg(0, state=True, increment_timer=False, bus=2)))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_steeringControl))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_Control_HW1))
    self.assertFalse(self._tx(self._angle_cmd_msg(0, state=False, increment_timer=False)))
    self.assertFalse(self._tx(self._long_control_msg(10, acc_state=13)))
    # Factory stays latched past the window and while cruise remains on
    self.safety.set_timer(9_000_000)
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_steeringControl))
    self.assertFalse(self.safety.get_controls_allowed())
    # Brake/cancel (cruise off) is the only way out; next single pull can choose comma again
    self.assertTrue(self._rx(self._user_brake_msg(True)))
    self.assertTrue(self._rx(self._pcm_status_msg(False)))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_steeringControl))  # OFF: stock car again

  def test_hw1_off_is_the_stock_car(self):
    for longitudinal in (False, True):
      for aeb_event in range(4):  # none/active/fault/...: all stock traffic in OFF
        self._reset_hw1(longitudinal=longitudinal)
        self.assertEqual(HW1_OFF, self._hw1_mode())
        self.assertTrue(self._rx(self._long_control_msg(10, aeb_event=aeb_event, bus=2)))
        self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_steeringControl), (longitudinal, aeb_event))
        self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_Control_HW1), (longitudinal, aeb_event))
        # every openpilot TX is refused, even with controls (wrongly) allowed
        self.safety.set_controls_allowed(True)
        for steer_type in range(4):
          self.assertFalse(self._tx(self._angle_cmd_msg(0, state=steer_type, increment_timer=False)), steer_type)
        for acc_state in (4, 13):  # ACC_ON and the silent cancel included
          self.assertFalse(self._tx(self._long_control_msg(10, acc_state=acc_state)), acc_state)
    # a stock angle frame in OFF (Autopark steering, say) latches nothing by itself:
    # no factory, no blocked, and Autopark still needs its own DAS_accState
    self._reset_hw1()
    self.assertTrue(self._rx(self._angle_cmd_msg(0, state=True, increment_timer=False, bus=2)))
    self.assertEqual(HW1_OFF, self._hw1_mode())
    self.assertFalse(self.safety.safety_a.state.tesla_autopark)
    self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_steeringControl))

  def test_hw1_pending_and_factory_command(self):
    for armed in (False, True):
      self._reset_hw1()  # longitudinal on: the strictest forwarding case
      self.safety.set_timer(0)
      if armed:  # double down before cruise
        for stalk in (32, 0, 32, 0):
          self.assertTrue(self._rx(self._stalk_msg(stalk)))
      self.assertTrue(self._rx(self._pcm_status_msg(True)))
      self.assertEqual(HW1_PENDING, self._hw1_mode(), armed)
      self.assertEqual(-1, self.safety.safety_fwd_hook(2, MSG_DAS_steeringControl))  # neither steers
      self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_Control_HW1))  # stock TACC meanwhile
      self.safety.set_controls_allowed(True)
      self.assertTrue(self._tx(self._angle_cmd_msg(0, state=False, increment_timer=False)))  # inactive only
      self.assertFalse(self._tx(self._angle_cmd_msg(0, state=True, increment_timer=False)))
      self.assertFalse(self._tx(self._long_control_msg(10, acc_state=13)))
      self.assertFalse(self._tx(self._long_control_msg(10, acc_state=4)))
      # camera angle control in the window is factory at once, armed or not
      self.assertTrue(self._rx(self._angle_cmd_msg(0, state=True, increment_timer=False, bus=2)))
      self.assertEqual(HW1_FACTORY, self._hw1_mode(), armed)
      self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_steeringControl))
      self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_Control_HW1))
      self.assertFalse(self._tx(self._angle_cmd_msg(0, state=False, increment_timer=False)))

  def test_hw1_longitudinal_aeb_ordering(self):
    # Experimental longitudinal replaces stock DAS_control only in comma mode
    for mode in (HW1_OFF, HW1_PENDING, HW1_FACTORY, HW1_BLOCKED):
      self._reset_hw1()
      self._set_hw1_mode(mode)
      self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_Control_HW1), mode)
    self._reset_hw1()
    self._set_hw1_mode(HW1_COMMA)
    self.safety.set_controls_allowed(True)
    # Ordering limitation, stated not hidden: before an AEB_ACTIVE frame has been
    # received the stock message is blocked, so if panda firmware forwards before it
    # runs the rx hook, that first AEB frame is lost. After receipt it is forwarded.
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, MSG_DAS_Control_HW1))
    self.assertTrue(self._rx(self._long_control_msg(10, aeb_event=1, bus=2)))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_Control_HW1))
    self.assertFalse(self._tx(self._long_control_msg(10, acc_state=4)))  # openpilot TX blocked under AEB
    self.assertFalse(self._tx(self._long_control_msg(10, acc_state=13)))
    for aeb_event in (0, 2, 3):  # an AEB fault/other event is suppressed in comma, not forwarded
      self.assertTrue(self._rx(self._long_control_msg(10, aeb_event=aeb_event, bus=2)))
      self.assertEqual(-1, self.safety.safety_fwd_hook(2, MSG_DAS_Control_HW1), aeb_event)

  def test_hw1_refused_angle_frame_keeps_baseline(self):
    # A frame refused for a reason known before the angle limits (decision window,
    # blocked, stock LKAS) never reaches EPAS, so it must not become the rate-limit
    # baseline (desired_angle_last) that the next frame is checked against
    for mode, stock_lkas in ((HW1_PENDING, False), (HW1_BLOCKED, False), (HW1_COMMA, True)):
      self._reset_hw1()
      self._set_hw1_mode(mode)
      self.assertTrue(self._rx(self._angle_meas_msg(0)))
      if stock_lkas:
        self.assertTrue(self._rx(self._angle_cmd_msg(0, state=2, increment_timer=False, bus=2)))
        self.assertTrue(self.safety.safety_a.state.tesla_stock_lkas)
      self.safety.set_controls_allowed(True)
      self.safety.set_desired_angle_last(0)
      self.assertFalse(self._tx(self._angle_cmd_msg(1, state=True, increment_timer=False)), mode)
      self.assertEqual(0, self.safety.safety_a.state.desired_angle_last, mode)
      self.assertEqual(0, self.safety.safety_b.state.desired_angle_last, mode)

  def _hw1_down(self, ts):
    self.safety.set_timer(ts)
    self.assertTrue(self._rx(self._stalk_msg(32)))
    self.assertTrue(self._rx(self._stalk_msg(0)))

  def _hw1_idle(self, ts):
    self.safety.set_timer(ts)
    self.assertTrue(self._rx(self._stalk_msg(0)))

  def test_hw1_lone_down_expires(self):
    # A lone stalk down is forgotten once the double-down window has passed. Without
    # that, the timestamp wraps every 2^32 us (~71.6 min) and a single down far later
    # pairs with the old one and arms comma.
    # The window is inclusive: exactly 1 s later the down still pairs
    self._reset_hw1()
    self._hw1_down(0)
    self._hw1_down(1_000_000)
    self.assertTrue(self.safety.safety_a.state.tesla_hw1_armed)
    # 1 s: remembered; 1 s + 1 us: forgotten
    self._reset_hw1()
    self._hw1_down(0)
    self._hw1_idle(1_000_000)
    self.assertTrue(self.safety.safety_a.state.tesla_hw1_down_seen)
    self._hw1_idle(1_000_001)
    self.assertFalse(self.safety.safety_a.state.tesla_hw1_down_seen)
    self._hw1_down(1_500_000)
    self.assertFalse(self.safety.safety_a.state.tesla_hw1_armed)
    # 2^32 us later the timestamp reads 0.5 s after the old down: a single down must not arm
    self._reset_hw1()
    self._hw1_down(0)
    self._hw1_idle(2_000_000)
    self._hw1_down(500_000)  # 2^32 + 500,000 us after the first down
    self.assertFalse(self.safety.safety_a.state.tesla_hw1_armed)
    self.assertTrue(self.safety.safety_a.state.tesla_hw1_down_seen)  # it is a new first down
    # A real double down across the wrap still arms, and expiry is exact across the wrap too
    start = 2**32 - 200_000
    self._reset_hw1()
    self._hw1_down(start)
    self._hw1_down(299_999)  # 499,999 us later
    self.assertTrue(self.safety.safety_a.state.tesla_hw1_armed)
    self._reset_hw1()
    self._hw1_down(start)
    self._hw1_idle(800_000)  # exactly 1 s later
    self.assertTrue(self.safety.safety_a.state.tesla_hw1_down_seen)
    self._hw1_idle(800_001)
    self.assertFalse(self.safety.safety_a.state.tesla_hw1_down_seen)

  def test_hw1_boot_assumes_autopark(self):
    # init_tests() clears the startup Autopark latch for the generic tests. This checks
    # the real post-init state: openpilot sends nothing and nothing is blocked until the
    # camera's DAS_control says Autopark is not running
    for longitudinal in (False, True):
      param = TeslaSafetyFlags.FLAG_HW1 | (TeslaSafetyFlags.LONG_CONTROL if longitudinal else 0)
      self.safety.set_safety_hooks(CarParams.SafetyModel.teslaLegacy, int(param))
      self.assertTrue(self.safety.safety_a.state.tesla_autopark, longitudinal)
      self.assertEqual(HW1_OFF, self._hw1_mode())
      self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_steeringControl))
      self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_DAS_Control_HW1))
      # cruise engaging under the startup latch neither allows controls nor starts the window
      self.assertTrue(self._rx(self._pcm_status_msg(True)))
      self.assertFalse(self.safety.get_controls_allowed())
      self.assertEqual(HW1_OFF, self._hw1_mode())
      self.safety.set_controls_allowed(True)
      for steer_type in range(4):
        self.assertFalse(self._tx(self._angle_cmd_msg(0, state=steer_type, increment_timer=False)), steer_type)
      self.assertFalse(self._tx(self._long_control_msg(10, acc_state=13)))
      self.safety.set_controls_allowed(False)
      # the camera's first ordinary DAS_control clears the latch; the next cruise edge decides
      self.assertTrue(self._rx(self._pcm_status_msg(False)))
      self.assertTrue(self._rx(self._long_control_msg(10, acc_state=4, bus=2)))
      self.assertFalse(self.safety.safety_a.state.tesla_autopark)
      self.assertTrue(self._rx(self._pcm_status_msg(True)))
      self.assertTrue(self.safety.get_controls_allowed())
      self.assertEqual(HW1_PENDING, self._hw1_mode())

  def test_hw1_arm_expires(self):
    # A double down that cruise never follows is forgotten after exactly 10 s
    self._reset_hw1()
    self._hw1_down(0)
    self._hw1_down(300_000)
    self.assertTrue(self.safety.safety_a.state.tesla_hw1_armed)
    self._hw1_idle(300_000 + 9_999_999)
    self.assertTrue(self.safety.safety_a.state.tesla_hw1_armed)
    self._hw1_idle(300_000 + 10_000_000)
    self.assertFalse(self.safety.safety_a.state.tesla_hw1_armed)
    # so the next single pull is factory
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    self.safety.set_timer(300_000 + 11_500_000)
    self.assertTrue(self._rx(self._angle_cmd_msg(0, state=False, increment_timer=False, bus=2)))
    self.assertEqual(HW1_FACTORY, self._hw1_mode())

  def test_hw1_second_detent_counts(self):
    # DN_2ND (8) is a down like DN_1ST (32), alone or mixed
    for first, second in ((8, 8), (32, 8), (8, 32)):
      self._reset_hw1()
      for ts, stalk in ((0, first), (300_000, second)):
        self.safety.set_timer(ts)
        self.assertTrue(self._rx(self._stalk_msg(stalk)))
        self.assertTrue(self._rx(self._stalk_msg(0)))
      self.assertTrue(self.safety.safety_a.state.tesla_hw1_armed, (first, second))

  def test_hw1_held_down_is_one_press(self):
    # the stalk reports at a steady rate while held, and pulling through the first
    # detent into the second is still one press: only a new down edge counts
    for frames in ((32, 32, 32), (32, 8), (8, 8, 32)):
      self._reset_hw1()
      for i, stalk in enumerate(frames):
        self.safety.set_timer(i * 100_000)
        self.assertTrue(self._rx(self._stalk_msg(stalk)))
      self.assertTrue(self.safety.safety_a.state.tesla_hw1_down_seen, frames)
      self.assertFalse(self.safety.safety_a.state.tesla_hw1_armed, frames)
      # releasing and pressing again inside the window is the second press
      self.assertTrue(self._rx(self._stalk_msg(0)))
      self.assertTrue(self._rx(self._stalk_msg(32)))
      self.assertTrue(self.safety.safety_a.state.tesla_hw1_armed, frames)

  def test_hw1_down_edges_only_count_in_off_and_pending(self):
    # once a mode is chosen, stalk downs (speed changes) never arm anything
    for mode in (HW1_COMMA, HW1_FACTORY, HW1_BLOCKED):
      self._reset_hw1()
      self._set_hw1_mode(mode)
      self._hw1_down(0)
      self._hw1_down(300_000)
      self.assertFalse(self.safety.safety_a.state.tesla_hw1_armed, mode)
      self.assertFalse(self.safety.safety_a.state.tesla_hw1_down_seen, mode)
    # nor during Autopark, where a camera ANGLE_CONTROL frame does not pick a mode either
    self._reset_hw1()
    self.assertTrue(self._rx(self._long_control_msg(10, acc_state=6, bus=2)))
    self.assertTrue(self.safety.safety_a.state.tesla_autopark)
    self._hw1_down(0)
    self._hw1_down(300_000)
    self.assertFalse(self.safety.safety_a.state.tesla_hw1_armed)
    self.assertFalse(self.safety.safety_a.state.tesla_hw1_down_seen)
    self.assertTrue(self._rx(self._angle_cmd_msg(0, state=True, increment_timer=False, bus=2)))
    self.assertEqual(HW1_OFF, self._hw1_mode())

  def test_hw1_cruise_off_ends_pending(self):
    # cruise off inside the window returns to OFF and drops the arm
    self._reset_hw1()
    self.safety.set_timer(0)
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    self._hw1_down(100_000)
    self._hw1_down(400_000)
    self.assertEqual(HW1_PENDING, self._hw1_mode())
    self.assertTrue(self.safety.safety_a.state.tesla_hw1_armed)
    self.assertTrue(self._rx(self._pcm_status_msg(False)))
    self.assertEqual(HW1_OFF, self._hw1_mode())
    self.assertFalse(self.safety.safety_a.state.tesla_hw1_armed)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_hw1_no_das_control_in_pending_or_blocked(self):
    for mode in (HW1_PENDING, HW1_BLOCKED):
      self._reset_hw1()
      self._set_hw1_mode(mode)
      self.safety.set_controls_allowed(True)
      self.assertFalse(self._tx(self._long_control_msg(10, acc_state=4)), mode)
      self.assertFalse(self._tx(self._long_control_msg(10, acc_state=13)), mode)

  def _hw1_comma_engage(self, brake_in_window=False):
    # double down, cruise on at t=0 (PENDING, controls allowed), latch at the 1.5 s window
    self._reset_hw1()
    self.safety.safety_heartbeat(False)  # openpilot does not engage during PENDING
    self._hw1_down(0)
    self._hw1_down(300_000)
    self.safety.set_timer(400_000)
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertEqual(HW1_PENDING, self._hw1_mode())
    # the 1 Hz heartbeat check can land twice inside the window
    self.safety.safety_heartbeat_check()
    if brake_in_window:
      self.assertTrue(self._rx(self._vehicle_moving_msg(10)))
      self.assertTrue(self._rx(self._user_brake_msg(True)))
      self.assertTrue(self._rx(self._user_brake_msg(False)))
      self.assertFalse(self.safety.get_controls_allowed())
    self.safety.safety_heartbeat_check()
    self.safety.set_timer(1_900_000)
    self.assertTrue(self._rx(self._angle_cmd_msg(0, state=False, increment_timer=False, bus=2)))
    self.assertEqual(HW1_COMMA, self._hw1_mode())

  def test_hw1_comma_latch_heartbeat_grace(self):
    # Checks that fell in PENDING do not count against COMMA: three fresh checks, like stock
    self._hw1_comma_engage()
    self.assertTrue(self.safety.get_controls_allowed())
    for copy in (self.safety.safety_a, self.safety.safety_b):
      self.assertEqual(0, copy.state.heartbeat_engaged_mismatches)
    self.safety.safety_heartbeat_check()
    self.safety.safety_heartbeat_check()
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.safety_heartbeat_check()
    self.assertFalse(self.safety.get_controls_allowed())  # openpilot never engaged: still exits
    self.assertEqual(HW1_COMMA, self._hw1_mode())
    # an engaged heartbeat inside the grace keeps controls
    self._hw1_comma_engage()
    self.safety.safety_heartbeat_check()
    self.safety.safety_heartbeat_check()
    self.safety.safety_heartbeat(True)
    for _ in range(5):
      self.safety.safety_heartbeat_check()
    self.assertTrue(self.safety.get_controls_allowed())

  def test_hw1_comma_latch_never_rearms(self):
    # Controls lost during PENDING (brake) stay lost at the COMMA latch, whatever the heartbeat says
    self._hw1_comma_engage(brake_in_window=True)
    self.assertFalse(self.safety.get_controls_allowed())
    self.safety.safety_heartbeat(True)
    for _ in range(3):
      self.safety.safety_heartbeat_check()
    self.assertTrue(self._rx(self._angle_cmd_msg(0, state=False, increment_timer=False, bus=2)))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self._tx(self._angle_cmd_msg(0, state=True, increment_timer=False)))

  def test_angle_cmd_when_enabled(self):
    # We properly test lateral acceleration and jerk below
    pass

  def test_lateral_accel_limit(self):
    for speed in np.linspace(0, 40, 100):
      speed = max(speed, 1)
      speed = round_speed(away_round(speed / 0.01 * 3.6) * 0.01 / 3.6)
      for sign in (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)  # safety fudges the speed

        # angle signal can't represent 0, so it biases one unit down
        angle_unit_offset = -1 if sign == -1 else 0

        # at limit (safety tolerance adds 1)
        max_angle = round_angle(get_max_angle_vm(speed, self.VM, CarControllerParams), angle_unit_offset + 1) * sign
        max_angle = np.clip(max_angle, -self.STEER_ANGLE_MAX, self.STEER_ANGLE_MAX)
        self.safety.set_desired_angle_last(round(max_angle * self.DEG_TO_CAN))

        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle, True)))

        # 1 unit above limit
        max_angle_raw = round_angle(get_max_angle_vm(speed, self.VM, CarControllerParams), angle_unit_offset + 2) * sign
        max_angle = np.clip(max_angle_raw, -self.STEER_ANGLE_MAX, self.STEER_ANGLE_MAX)
        self._tx(self._angle_cmd_msg(max_angle, True))

        # at low speeds max angle is above 360, so adding 1 has no effect
        should_tx = abs(max_angle_raw) >= self.STEER_ANGLE_MAX
        self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(max_angle, True)))

  def test_lateral_jerk_limit(self):
    for speed in np.linspace(0, 40, 100):
      speed = max(speed, 1)
      speed = round_speed(away_round(speed / 0.01 * 3.6) * 0.01 / 3.6)
      for sign in (-1, 1):  # (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)  # safety fudges the speed
        self._tx(self._angle_cmd_msg(0, True))

        # angle signal can't represent 0, so it biases one unit down
        angle_unit_offset = 1 if sign == -1 else 0

        # Stay within limits
        # Up
        max_angle_delta = round_angle(get_max_angle_delta_vm(speed, self.VM, CarControllerParams), angle_unit_offset) * sign
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle_delta, True)))

        # Don't change
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle_delta, True)))

        # Down
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

        # Inject too high rates
        # Up
        max_angle_delta = round_angle(get_max_angle_delta_vm(speed, self.VM, CarControllerParams), angle_unit_offset + 1) * sign
        self.assertFalse(self._tx(self._angle_cmd_msg(max_angle_delta, True)))

        # Don't change
        self.safety.set_desired_angle_last(round(max_angle_delta * self.DEG_TO_CAN))
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle_delta, True)))

        # Down
        self.assertFalse(self._tx(self._angle_cmd_msg(0, True)))

        # Recover
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))


class TestTeslaLegacyIgnition(common.CanIgnitionSafetyTest):
  DBC = "tesla_can"
  IGNITION_VALUES = range(2)
  IGNITION_ON_VALUES = {1}  # GTW_driveRailReq
  IGNITION_COUNTER_MOD = 16
  IGNITION_BUSES = (0, 1)  # GTW_status is on bus 0 or 1 depending on the harness

  def _ignition_msg(self, value, counter=None, bus=0):
    # No GTW_statusChecksum: it is unverified against a real capture, so safety must not
    # require it (see ignition.h). Per-bus counters are covered by the common tests.
    return self.packer.make_can_msg_safety("GTW_status", bus, {"GTW_driveRailReq": value, "GTW_statusCounter": counter})


if __name__ == "__main__":
  unittest.main()
