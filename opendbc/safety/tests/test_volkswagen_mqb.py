#!/usr/bin/env python3
import itertools
import unittest
import numpy as np
from opendbc.can.parser import CANParser
from opendbc.car import DT_CTRL
from opendbc.car.structs import CarControl, CarParams
import opendbc.safety.tests.common as common
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.values import CAR, VolkswagenSafetyFlags

MAX_ACCEL = 2.0
MIN_ACCEL = -3.5

MSG_LH_EPS_03 = 0x9F    # RX from EPS, for driver steering torque
MSG_ACC_06 = 0x122      # TX by OP, ACC control instructions to the drivetrain coordinator
MSG_HCA_01 = 0x126      # TX by OP, Heading Control Assist steering torque
MSG_GRA_ACC_01 = 0x12B  # TX by OP, ACC control buttons for cancel/resume
MSG_ACC_07 = 0x12E      # TX by OP, ACC control instructions to the drivetrain coordinator
MSG_ACC_02 = 0x30C      # TX by OP, ACC HUD data to the instrument cluster
MSG_LDW_02 = 0x397      # TX by OP, Lane line recognition and text alerts


class TestVolkswagenMqbSafetyBase(common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest):
  DBC = "vw_mqb"
  RELAY_MALFUNCTION_ADDRS = {0: (MSG_HCA_01, MSG_LDW_02), 2: (MSG_LH_EPS_03,)}

  MAX_RATE_UP = 4
  MAX_RATE_DOWN = 10
  MAX_TORQUE_LOOKUP = [0], [450]
  TORQUE_SIGNAL_MAX = 511  # HCA_01_LM_Offset is a 9-bit magnitude
  DRIVER_TORQUE_BASE = 300
  MAX_RT_DELTA = 75

  DRIVER_TORQUE_ALLOWANCE = 80
  DRIVER_TORQUE_FACTOR = 3

  def test_controller_driver_transition(self):
    for sign in (-1, 1):
      for driver in (-81, 81):
        ci = CarInterface(CarInterface.get_non_essential_params(CAR.SKODA_KODIAQ_MK1))
        cs = ci.CS.update(ci.can_parsers)
        ci.CS.out = cs.as_reader()
        cc = CarControl.new_message(latActive=True)
        cc.actuators.torque = sign * 450 / 300
        self.safety.set_controls_allowed(True)
        self._reset_torque_driver_measurement(0)
        self._set_prev_torque(450 * sign)
        ci.CC.apply_torque_last = 450 * sign
        # A queued command reaches Panda before card sees the intervention.
        for frame in range(35):
          sample = driver if frame < 32 else 0
          self.assertTrue(self._rx(self._torque_driver_msg(sample)))
          cs.steeringTorque = sample if frame else 0
          output, frames = ci.CC.update(cc.as_reader(), ci.CS, int(frame * DT_CTRL * 1e9))
          if frame % 2 == 0:
            data, = [data for addr, data, bus in frames if addr == MSG_HCA_01 and bus == 0]
            self.assertTrue(self._tx(common.make_msg(0, MSG_HCA_01, dat=data)))
          if frame <= 30:
            self.assertEqual(output.torqueOutputCan, sign * (450 - 10 * (frame // 2)))
          elif frame == 32:
            self.assertEqual(output.torqueOutputCan, sign * 304)

  def test_kodiaq_reversal_with_driver_input(self):
    # Route 163, segment 9, 2026-12-29. Sample at HCA sends and halfway between sends.
    # Driver torque (cNm), steering rate (deg/s), speed (m/s), requested torque (cNm).
    samples = [
      (-76, -130, 4.884, -350), (-79, -135, 4.882, -350),
      (-82, -140, 4.880, -350), (-84, -145, 4.879, -350),
      (-86, -145, 4.879, -350), (-90, -150, 4.880, -350),
      (-94, -150, 4.885, -350), (-97, -155, 4.888, -350),
      (-97, -165, 4.891, -350), (-100, -170, 4.895, -350),
      (-102, -175, 4.898, -350), (-105, -185, 4.903, -350),
      (-107, -190, 4.909, -350), (-107, -195, 4.915, -350),
      (-107, -200, 4.921, -350), (-106, -205, 4.929, -182.39),
      (-108, -205, 4.936, 175.79), (-108, -205, 4.941, 350),
      (-108, -205, 4.946, 350), (-104, -205, 4.949, 350),
      (-115, -190, 4.953, 0),
    ]
    # Same-direction driver input exceeds the allowance before the recorded ramp reaches -320.
    expected = [-292, -296, -300, -300, -300, -300, -300, -300, -290, -280, 0]
    ci = CarInterface(CarInterface.get_non_essential_params(CAR.SKODA_KODIAQ_MK1))
    cs = ci.CS.update(ci.can_parsers)
    ci.CS.out = cs.as_reader()
    cc = CarControl.new_message()
    parser = CANParser(self.DBC, [("HCA_01", 50)], 0)
    ci.CC.apply_torque_last = -288
    self._set_prev_torque(-288)
    self.safety.set_controls_allowed(True)
    for frame, (driver, rate, speed, request) in enumerate(samples):
      cs.steeringTorque, cs.steeringRateDeg, cs.vEgo = driver, rate, speed
      cs.steeringPressed = frame >= 2
      cc.latActive = frame < len(samples) - 1
      cc.actuators.torque = request / 300
      now = int(frame * DT_CTRL * 1e9)
      self.safety.set_timer(now // 1000)
      self.assertTrue(self._rx(self._torque_driver_msg(driver)))
      output, frames = ci.CC.update(cc.as_reader(), ci.CS, now)
      hca = [msg for msg in frames if msg[0] == MSG_HCA_01 and msg[2] == 0]
      self.assertEqual(len(hca), int(frame % 2 == 0))
      if hca:
        torque = expected[frame // 2]
        self.assertEqual(output.torqueOutputCan, torque)
        self.assertIn(MSG_HCA_01, parser.update((now, hca)))
        msg = parser.vl["HCA_01"]
        self.assertEqual(msg["HCA_01_LM_Offset"], abs(torque))
        self.assertEqual(msg["HCA_01_LM_OffSign"], int(torque < 0))
        self.assertEqual(msg["HCA_01_Sendestatus"], int(cc.latActive))
        self.assertTrue(self._tx(common.make_msg(0, MSG_HCA_01, dat=hca[0][1])))

  def test_reversal_from_extended_torque(self):
    for sign in (-1, 1):
      ci = CarInterface(CarInterface.get_non_essential_params(CAR.SKODA_KODIAQ_MK1))
      ci.CS.out = ci.CS.update(ci.can_parsers).as_reader()
      cc = CarControl.new_message(latActive=True)
      parser = CANParser(self.DBC, [("HCA_01", 50)], 0)
      self.safety.set_controls_allowed(True)
      self._reset_torque_driver_measurement(0)
      self._set_prev_torque(sign * 450)
      ci.CC.apply_torque_last = sign * 450
      # HCA runs at 50 Hz. Withdraw by 10 per command to zero, then build by 4 in the opposite direction.
      reversal = [*range(440, -1, -10), *range(-4, -450, -4), -450]
      expected_commands = reversal + [-t for t in reversal]
      ticks = 2 * len(reversal)
      # Reverse instantly, then use the intermediate 100 Hz requests seen on route 163, segment 9.
      demands = [-450] * (ticks - 1) + [-182, 176] + [450] * (ticks - 1)
      for frame, demand in enumerate(demands):
        cc.actuators.torque = sign * demand / 300
        now = int(frame * DT_CTRL * 1e9)
        output, frames = ci.CC.update(cc.as_reader(), ci.CS, now)
        hca = [msg for msg in frames if msg[0] == MSG_HCA_01 and msg[2] == 0]
        self.assertEqual(len(hca), int(frame % 2 == 0))
        if not hca:
          continue

        expected = sign * expected_commands[frame // 2]
        self.assertEqual(output.torqueOutputCan, expected)
        self.assertIn(MSG_HCA_01, parser.update((now, hca)))
        msg = parser.vl["HCA_01"]
        self.assertEqual(msg["HCA_01_LM_Offset"], abs(expected))
        self.assertEqual(msg["HCA_01_LM_OffSign"], int(expected < 0))
        self.assertEqual(msg["HCA_01_Sendestatus"], int(expected != 0))
        self.assertEqual(msg["HCA_01_Status_HCA"], 5 if expected else 3)
        self.safety.set_timer(now // 1000)
        self.assertTrue(self._tx(common.make_msg(0, MSG_HCA_01, dat=hca[0][1])))

  def test_instant_torque_sign_flip_blocked(self):
    for sign in (-1, 1):
      self.safety.set_controls_allowed(True)
      self._reset_torque_driver_measurement(0)
      self._set_prev_torque(sign * 450)
      self.assertFalse(self._tx(self._torque_cmd_msg(-sign * 450)))

  def test_driver_input_precedes_controller(self):
    for sign in (-1, 1):
      for driver in (-81, 81):
        self.safety.set_controls_allowed(True)
        self._reset_torque_driver_measurement(0)
        self._set_prev_torque(450 * sign)
        # Panda can receive the driver sample before the controller receives it.
        for _ in range(common.MAX_SAMPLE_VALS - 1):
          self.assertTrue(self._rx(self._torque_driver_msg(driver)))
          self.assertTrue(self._tx(self._torque_cmd_msg(450 * sign)))
        self.assertTrue(self._rx(self._torque_driver_msg(driver)))
        self.assertFalse(self._tx(self._torque_cmd_msg(450 * sign)))

  def test_sustained_driver_input_across_sign_changes(self):
    over = self.DRIVER_TORQUE_ALLOWANCE + 1
    for samples in itertools.product((-over, over), repeat=common.MAX_SAMPLE_VALS):
      for driver in samples:
        self.assertTrue(self._rx(self._torque_driver_msg(driver)))
      for sign in (-1, 1):
        for previous, command, allowed in ((300, 304, False), (350, 340, True), (450, 450, False), (450, 440, True)):
          self.safety.set_controls_allowed(True)
          self._set_prev_torque(sign * previous)
          self.assertEqual(self._tx(self._torque_cmd_msg(sign * command)), allowed, (samples, sign, previous, command))

  def test_alternating_driver_input_and_release(self):
    for sign in (-1, 1):
      self.safety.set_controls_allowed(True)
      self._reset_torque_driver_measurement(80 * sign)
      self._set_prev_torque(450 * sign)
      for i in range(common.MAX_SAMPLE_VALS - 1):
        self.assertTrue(self._rx(self._torque_driver_msg(81 if i % 2 else -81)))
        self.assertTrue(self._tx(self._torque_cmd_msg(450 * sign)))
      for torque in range(440, 299, -10):
        for driver in (81, -81):
          self.assertTrue(self._rx(self._torque_driver_msg(driver)))
        self.assertTrue(self._tx(self._torque_cmd_msg(torque * sign)))
      self.assertTrue(self._rx(self._torque_driver_msg(-80 * sign)))
      self.assertTrue(self._tx(self._torque_cmd_msg(304 * sign)))

  def test_driver_intervention_and_release(self):
    for sign in (-1, 1):
      for driver in (-81, 81):
        self.safety.set_controls_allowed(True)
        self._set_prev_torque(450 * sign)
        self._reset_torque_driver_measurement(driver)
        for torque in range(440, 299, -10):
          self.assertTrue(self._tx(self._torque_cmd_msg(torque * sign)))
        self.assertTrue(self._rx(self._torque_driver_msg(0)))
        self.assertTrue(self._tx(self._torque_cmd_msg(304 * sign)))

  def test_driver_override_from_extended_torque(self):
    for sign in (-1, 1):
      for previous, allowed in ((450, 440), (350, 340), (310, 300), (300, 297)):
        for extra in (0, 1):
          self.safety.set_controls_allowed(True)
          self._set_prev_torque(previous * sign)
          self._reset_torque_driver_measurement(-(self.DRIVER_TORQUE_ALLOWANCE + 1) * sign)
          self.assertEqual(self._tx(self._torque_cmd_msg((allowed + extra) * sign)), extra == 0)

  def test_driver_assist_disables_extended_torque(self):
    for sign in (-1, 1):
      self.safety.set_controls_allowed(True)
      self._set_prev_torque(450 * sign)
      self._reset_torque_driver_measurement(self.DRIVER_TORQUE_ALLOWANCE * sign)
      self.assertTrue(self._tx(self._torque_cmd_msg(450 * sign)))

      for extra in (0, 1):
        self.safety.set_controls_allowed(True)
        self._set_prev_torque(450 * sign)
        self._reset_torque_driver_measurement((self.DRIVER_TORQUE_ALLOWANCE + 1) * sign)
        self.assertEqual(self._tx(self._torque_cmd_msg((440 + extra) * sign)), extra == 0)

      for extra in (0, 1):
        self.safety.set_controls_allowed(True)
        self._set_prev_torque(300 * sign)
        self._reset_torque_driver_measurement((self.DRIVER_TORQUE_ALLOWANCE + 1) * sign)
        self.assertEqual(self._tx(self._torque_cmd_msg((300 + extra) * sign)), extra == 0)

  # Wheel speeds _esp_19_msg
  def _speed_msg(self, speed):
    values = {"ESP_%s_Radgeschw_02" % s: speed for s in ["HL", "HR", "VL", "VR"]}
    return self.packer.make_can_msg_safety("ESP_19", 0, values)

  # Driver brake pressure over threshold
  def _esp_05_msg(self, brake):
    values = {"ESP_Fahrer_bremst": brake}
    return self.packer.make_can_msg_safety("ESP_05", 0, values)

  # Brake pedal switch
  def _motor_14_msg(self, brake):
    values = {"MO_Fahrer_bremst": brake}
    return self.packer.make_can_msg_safety("Motor_14", 0, values)

  def _user_brake_msg(self, brake):
    return self._motor_14_msg(brake)

  # Driver throttle input
  def _user_gas_msg(self, gas):
    values = {"MO_Fahrpedalrohwert_01": gas}
    return self.packer.make_can_msg_safety("Motor_20", 0, values)

  # ACC engagement status
  def _tsk_status_msg(self, enable, main_switch=True):
    if main_switch:
      tsk_status = 3 if enable else 2
    else:
      tsk_status = 0
    values = {"TSK_Status": tsk_status}
    return self.packer.make_can_msg_safety("TSK_06", 0, values)

  def _pcm_status_msg(self, enable):
    return self._tsk_status_msg(enable)

  # Driver steering input torque
  def _torque_driver_msg(self, torque):
    values = {"EPS_Lenkmoment": abs(torque), "EPS_VZ_Lenkmoment": torque < 0}
    return self.packer.make_can_msg_safety("LH_EPS_03", 0, values)

  # openpilot steering output torque
  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"HCA_01_LM_Offset": abs(torque), "HCA_01_LM_OffSign": torque < 0, "HCA_01_Sendestatus": steer_req}
    return self.packer.make_can_msg_safety("HCA_01", 0, values)

  # Cruise control buttons
  def _gra_acc_01_msg(self, cancel=0, resume=0, _set=0, bus=2):
    values = {"GRA_Abbrechen": cancel, "GRA_Tip_Setzen": _set, "GRA_Tip_Wiederaufnahme": resume}
    return self.packer.make_can_msg_safety("GRA_ACC_01", bus, values)

  # Acceleration request to drivetrain coordinator
  def _acc_06_msg(self, accel):
    values = {"ACC_Sollbeschleunigung_02": accel}
    return self.packer.make_can_msg_safety("ACC_06", 0, values)

  # Acceleration request to drivetrain coordinator
  def _acc_07_msg(self, accel, secondary_accel=3.02):
    values = {"ACC_Sollbeschleunigung_02": accel, "ACC_Folgebeschl": secondary_accel}
    return self.packer.make_can_msg_safety("ACC_07", 0, values)

  def test_cancel_button(self):
    # Disable on rising edge of cancel button
    self._rx(self._tsk_status_msg(False, main_switch=True))
    self.safety.set_controls_allowed(1)
    self._rx(self._gra_acc_01_msg(cancel=True, bus=0))
    self.assertFalse(self.safety.get_controls_allowed(), "controls allowed after cancel")

  # Verify brake_pressed is true if either the switch or pressure threshold signals are true
  def test_redundant_brake_signals(self):
    test_combinations = [(True, True, True), (True, True, False), (True, False, True), (False, False, False)]
    for brake_pressed, motor_14_signal, esp_05_signal in test_combinations:
      self._rx(self._motor_14_msg(False))
      self._rx(self._esp_05_msg(False))
      self.assertFalse(self.safety.get_brake_pressed_prev())
      self._rx(self._motor_14_msg(motor_14_signal))
      self._rx(self._esp_05_msg(esp_05_signal))
      self.assertEqual(brake_pressed, self.safety.get_brake_pressed_prev(),
                       f"expected {brake_pressed=} with {motor_14_signal=} and {esp_05_signal=}")


class TestVolkswagenMqbStockSafety(TestVolkswagenMqbSafetyBase):
  SAFETY_MODEL = CarParams.SafetyModel.volkswagen

  TX_MSGS = [[MSG_HCA_01, 0], [MSG_LDW_02, 0], [MSG_LH_EPS_03, 2], [MSG_GRA_ACC_01, 0], [MSG_GRA_ACC_01, 2]]
  FWD_BLACKLISTED_ADDRS = {0: [MSG_LH_EPS_03], 2: [MSG_HCA_01, MSG_LDW_02]}

  def test_spam_cancel_safety_check(self):
    self.safety.set_controls_allowed(0)
    self.assertTrue(self._tx(self._gra_acc_01_msg(cancel=1)))
    self.assertFalse(self._tx(self._gra_acc_01_msg(resume=1)))
    self.assertFalse(self._tx(self._gra_acc_01_msg(_set=1)))
    # do not block resume if we are engaged already
    self.safety.set_controls_allowed(1)
    self.assertTrue(self._tx(self._gra_acc_01_msg(resume=1)))

  def test_cruise_states(self):
    for state in range(8):
      self._rx(self._tsk_status_msg(False))
      self._rx(self.packer.make_can_msg_safety("TSK_06", 0, {"TSK_Status": state}))
      self.assertEqual(state in (3, 4, 5), self.safety.get_controls_allowed())


class TestVolkswagenMqbLongSafety(TestVolkswagenMqbSafetyBase):
  SAFETY_MODEL = CarParams.SafetyModel.volkswagen
  SAFETY_PARAM = VolkswagenSafetyFlags.LONG_CONTROL

  TX_MSGS = [[MSG_HCA_01, 0], [MSG_LDW_02, 0], [MSG_LH_EPS_03, 2], [MSG_ACC_02, 0], [MSG_ACC_06, 0], [MSG_ACC_07, 0]]
  FWD_BLACKLISTED_ADDRS = {0: [MSG_LH_EPS_03], 2: [MSG_HCA_01, MSG_LDW_02, MSG_ACC_02, MSG_ACC_06, MSG_ACC_07]}
  RELAY_MALFUNCTION_ADDRS = {0: (MSG_HCA_01, MSG_LDW_02, MSG_ACC_02, MSG_ACC_06, MSG_ACC_07), 2: (MSG_LH_EPS_03,)}
  INACTIVE_ACCEL = 3.01

  # stock cruise controls are entirely bypassed under openpilot longitudinal control
  def test_disable_control_allowed_from_cruise(self):
    pass

  def test_enable_control_allowed_from_cruise(self):
    pass

  def test_cruise_engaged_prev(self):
    pass

  def test_set_and_resume_buttons(self):
    for button in ["set", "resume"]:
      # ACC main switch must be on, engage on falling edge
      self.safety.set_controls_allowed(0)
      self._rx(self._tsk_status_msg(False, main_switch=False))
      self._rx(self._gra_acc_01_msg(_set=(button == "set"), resume=(button == "resume"), bus=0))
      self.assertFalse(self.safety.get_controls_allowed(), f"controls allowed on {button} with main switch off")
      self._rx(self._tsk_status_msg(False, main_switch=True))
      self._rx(self._gra_acc_01_msg(_set=(button == "set"), resume=(button == "resume"), bus=0))
      self.assertFalse(self.safety.get_controls_allowed(), f"controls allowed on {button} rising edge")
      self._rx(self._gra_acc_01_msg(bus=0))
      self.assertTrue(self.safety.get_controls_allowed(), f"controls not allowed on {button} falling edge")

  def test_main_switch(self):
    # Disable as soon as main switch turns off
    self._rx(self._tsk_status_msg(False, main_switch=True))
    self.safety.set_controls_allowed(1)
    self._rx(self._tsk_status_msg(False, main_switch=False))
    self.assertFalse(self.safety.get_controls_allowed(), "controls allowed after ACC main switch off")

  def test_accel_safety_check(self):
    for controls_allowed in [True, False]:
      # enforce we don't skip over 0 or inactive accel
      for accel in np.concatenate((np.arange(MIN_ACCEL - 2, MAX_ACCEL + 2, 0.03), [0, self.INACTIVE_ACCEL])):
        accel = round(accel, 2)  # floats might not hit exact boundary conditions without rounding
        is_inactive_accel = accel == self.INACTIVE_ACCEL
        send = (controls_allowed and MIN_ACCEL <= accel <= MAX_ACCEL) or is_inactive_accel
        self.safety.set_controls_allowed(controls_allowed)
        # primary accel request used by ECU
        self.assertEqual(send, self._tx(self._acc_06_msg(accel)), (controls_allowed, accel))
        # additional accel request used by ABS/ESP
        self.assertEqual(send, self._tx(self._acc_07_msg(accel)), (controls_allowed, accel))
        # ensure the optional secondary accel field remains inactive for now
        self.assertEqual(is_inactive_accel, self._tx(self._acc_07_msg(accel, secondary_accel=accel)), (controls_allowed, accel))


if __name__ == "__main__":
  unittest.main()
