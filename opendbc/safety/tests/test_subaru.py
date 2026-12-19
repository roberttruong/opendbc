#!/usr/bin/env python3
import enum
import unittest
import numpy as np

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.subaru.values import CarControllerParams, SubaruSafetyFlags
from opendbc.sunnypilot.car.subaru.values_ext import SubaruSafetyFlagsSP
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py
from functools import partial
class SubaruMsg(enum.IntEnum):
  Brake_Status      = 0x13c
  CruiseControl     = 0x240
  Throttle          = 0x40
  Brake_Pedal       = 0x139
  Steering_Torque   = 0x119
  Wheel_Speeds      = 0x13a
  ES_LKAS           = 0x122
  ES_Brake          = 0x220
  ES_Distance       = 0x221
  ES_Status         = 0x222
  ES_DashStatus     = 0x321
  ES_LKAS_State     = 0x322
  ES_Infotainment   = 0x323
  ES_UDS_Request    = 0x787
  ES_HighBeamAssist = 0x22A
  ES_STATIC_1       = 0x325
  ES_STATIC_2       = 0x121
SUBARU_MAIN_BUS = 0
SUBARU_ALT_BUS  = 1
SUBARU_CAM_BUS  = 2


def lkas_tx_msgs(alt_bus):
  return [[SubaruMsg.ES_LKAS,           SUBARU_MAIN_BUS],
          [SubaruMsg.ES_Distance,       alt_bus],
          [SubaruMsg.ES_DashStatus,     SUBARU_MAIN_BUS],
          [SubaruMsg.ES_LKAS_State,     SUBARU_MAIN_BUS],
          [SubaruMsg.ES_Infotainment,   SUBARU_MAIN_BUS]]


def long_tx_msgs(alt_bus):
  return [[SubaruMsg.ES_Brake,          alt_bus],
          [SubaruMsg.ES_Status,         alt_bus]]


def gen2_long_additional_tx_msgs():
  return [[SubaruMsg.ES_UDS_Request,    SUBARU_CAM_BUS],
          [SubaruMsg.ES_HighBeamAssist, SUBARU_MAIN_BUS],
          [SubaruMsg.ES_STATIC_1,       SUBARU_MAIN_BUS],
          [SubaruMsg.ES_STATIC_2,       SUBARU_MAIN_BUS]]


def fwd_blacklisted_addr():
  return {SUBARU_CAM_BUS: [SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State, SubaruMsg.ES_Infotainment]}


class TestSubaruSafetyBase(common.CarSafetyTest):
  DBC = "subaru_global_2017_generated"
  SAFETY_MODEL = CarParams.SafetyModel.subaru

  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment)}
  FWD_BLACKLISTED_ADDRS = fwd_blacklisted_addr()

  MAX_RT_DELTA = 940

  DRIVER_TORQUE_ALLOWANCE = 60
  DRIVER_TORQUE_FACTOR = 50

  ALT_MAIN_BUS = SUBARU_MAIN_BUS

  INACTIVE_GAS = 1818

  def _torque_driver_msg(self, torque):
    values = {"Steer_Torque_Sensor": torque}
    return self.packer.make_can_msg_safety("Steering_Torque", 0, values)

  def _speed_msg(self, speed):
    values = {s: speed for s in ["FR", "FL", "RR", "RL"]}
    return self.packer.make_can_msg_safety("Wheel_Speeds", self.ALT_MAIN_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"Brake": brake}
    return self.packer.make_can_msg_safety("Brake_Status", self.ALT_MAIN_BUS, values)

  def _user_gas_msg(self, gas):
    values = {"Throttle_Pedal": gas}
    return self.packer.make_can_msg_safety("Throttle", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"Cruise_Activated": enable}
    return self.packer.make_can_msg_safety("CruiseControl", self.ALT_MAIN_BUS, values)

  def _lkas_button_msg(self, lkas_pressed=False, lkas_hud=0):
    values = {"LKAS_Dash_State": 2 if lkas_pressed else lkas_hud}
    return self.packer.make_can_msg_safety("ES_LKAS_State", SUBARU_CAM_BUS, values)

  def test_enable_control_allowed_with_mads_button(self):
    for enable_mads in (True, False):
      with self.subTest("enable_mads", mads_enabled=enable_mads):
        for mads_button_press in range(4):
          with self.subTest("mads_button_press", button_state=mads_button_press):
            self.safety.set_mads_params(enable_mads, False, False)

            self._rx(self._lkas_button_msg(False, mads_button_press))
            self.assertEqual(enable_mads and mads_button_press in range(1, 4),
                             self.safety.get_controls_allowed_lateral())
class TestSubaruStockLongitudinalSafetyBase(TestSubaruSafetyBase):
  def _cancel_msg(self, cancel, cruise_throttle=0):
    values = {"Cruise_Cancel": cancel, "Cruise_Throttle": cruise_throttle}
    return self.packer.make_can_msg_safety("ES_Distance", self.ALT_MAIN_BUS, values)

  def test_cancel_message(self):
    # test that we can only send the cancel message (ES_Distance) with inactive throttle (1818) and Cruise_Cancel=1
    for cancel in [True, False]:
      self._generic_limit_safety_check(partial(self._cancel_msg, cancel), self.INACTIVE_GAS, self.INACTIVE_GAS, 0, 2**12, 1, self.INACTIVE_GAS, cancel)
class TestSubaruLongitudinalSafetyBase(TestSubaruSafetyBase, common.LongitudinalGasBrakeSafetyTest):
  MIN_GAS = 808
  MAX_GAS_BP = CarControllerParams.THROTTLE_MAX_BP
  MAX_GAS_V = CarControllerParams.THROTTLE_MAX_V
  ABSOLUTE_MAX_GAS = CarControllerParams.THROTTLE_MAX
  INACTIVE_GAS = 1818
  MAX_POSSIBLE_GAS = 2**13

  MIN_BRAKE = 0
  MAX_BRAKE = 600
  MAX_POSSIBLE_BRAKE = 2**16

  MIN_RPM = 0
  MAX_RPM = 3600
  MAX_POSSIBLE_RPM = 2**13

  FWD_BLACKLISTED_ADDRS = {2: [SubaruMsg.ES_LKAS, SubaruMsg.ES_Brake, SubaruMsg.ES_Distance,
                               SubaruMsg.ES_Status, SubaruMsg.ES_DashStatus,
                               SubaruMsg.ES_LKAS_State, SubaruMsg.ES_Infotainment]}

  @classmethod
  def _max_gas_at(cls, speed):
    seen = round(round(speed * CV.MS_TO_KPH / 0.057) * 0.057 * CV.KPH_TO_MS * 1000) / 1000
    y = np.interp(seen + 1., cls.MAX_GAS_BP, cls.MAX_GAS_V)
    return min(int(y), cls.ABSOLUTE_MAX_GAS)

  def setUp(self):
    super().setUp()
    self.MAX_GAS = self._max_gas_at(0.)

  def _set_speed(self, speed):
    for _ in range(6):
      self.assertTrue(self._rx(self._speed_msg(speed * CV.MS_TO_KPH)))

  def test_gas_ceiling_follows_speed(self):
    self.safety.set_controls_allowed(True)
    for speed in (0., 5., 10., 15., 20., 25., 29., 35.):
      with self.subTest(speed=speed):
        self._set_speed(speed)
        limit = self._max_gas_at(speed)
        self.assertTrue(self._tx(self._send_gas_msg(limit)), f"{limit} should be allowed at {speed} m/s")
        self.assertFalse(self._tx(self._send_gas_msg(limit + 1)), f"{limit + 1} should be refused at {speed} m/s")

  def test_gas_ceiling_never_exceeds_absolute(self):
    self.safety.set_controls_allowed(True)
    self._set_speed(60.)
    self.assertTrue(self._tx(self._send_gas_msg(self.ABSOLUTE_MAX_GAS)))
    self.assertFalse(self._tx(self._send_gas_msg(self.ABSOLUTE_MAX_GAS + 1)))

  def test_gas_ceiling_is_tightest_at_a_standstill(self):
    self.safety.set_controls_allowed(True)
    self._set_speed(0.)
    self.assertFalse(self._tx(self._send_gas_msg(3400)))

  def test_rpm_safety_check(self):
    self._generic_limit_safety_check(self._send_rpm_msg, self.MIN_RPM, self.MAX_RPM, 0, self.MAX_POSSIBLE_RPM, 1)

  def test_aeb_status_blocked(self):
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      for aeb in range(16):
        msg = self.packer.make_can_msg_safety("ES_Brake", self.ALT_MAIN_BUS, {"Brake_Pressure": 0, "AEB_Status": aeb})
        self.assertEqual(aeb == 0, self._tx(msg))

  def test_cruise_epb_blocked(self):
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      for epb in (0, 1):
        msg = self.packer.make_can_msg_safety("ES_Distance", self.ALT_MAIN_BUS,
                                              {"Cruise_Throttle": self.INACTIVE_GAS, "Cruise_EPB": epb})
        self.assertEqual(epb == 0, self._tx(msg))

  def _send_brake_msg(self, brake, aeb_status=0):
    values = {"Brake_Pressure": brake, "AEB_Status": aeb_status}
    return self.packer.make_can_msg_safety("ES_Brake", self.ALT_MAIN_BUS, values)

  def _send_gas_msg(self, gas):
    values = {"Cruise_Throttle": gas}
    return self.packer.make_can_msg_safety("ES_Distance", self.ALT_MAIN_BUS, values)

  def _send_rpm_msg(self, rpm):
    values = {"Cruise_RPM": rpm}
    return self.packer.make_can_msg_safety("ES_Status", self.ALT_MAIN_BUS, values)

  def _cam_brake_msg(self, aeb_status, brake, active=0, cruise_activated=0):
    if not hasattr(self, "cam_packer"):
      self.cam_packer = common.CANPackerSafety("subaru_global_2017_generated")
    values = {"AEB_Status": aeb_status, "Brake_Pressure": brake, "Cruise_Brake_Active": active,
              "Cruise_Activated": cruise_activated}
    return self.cam_packer.make_can_msg_safety("ES_Brake", SUBARU_CAM_BUS, values)
class TestSubaruTorqueSafetyBase(TestSubaruSafetyBase, common.DriverTorqueSteeringSafetyTest, common.SteerRequestCutSafetyTest):
  MAX_RATE_UP = 50
  MAX_RATE_DOWN = 70
  MAX_TORQUE_LOOKUP = [0], [2047]

  # Safety around steering req bit
  MIN_VALID_STEERING_FRAMES = 7
  MAX_INVALID_STEERING_FRAMES = 1
  STEER_STEP = 2

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKAS_Output": torque, "LKAS_Request": steer_req}
    return self.packer.make_can_msg_safety("ES_LKAS", SUBARU_MAIN_BUS, values)
class TestSubaruGen1TorqueStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase, TestSubaruTorqueSafetyBase):
  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS)
class TestSubaruGen1TorqueStopAndGoSafety(TestSubaruGen1TorqueStockLongitudinalSafety):
  _safety_param_sp = SubaruSafetyFlagsSP.STOP_AND_GO

  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS) + [[SubaruMsg.Throttle, SUBARU_CAM_BUS], [SubaruMsg.Brake_Pedal, SUBARU_CAM_BUS]]
  RELAY_MALFUNCTION_ADDRS = {**TestSubaruSafetyBase.RELAY_MALFUNCTION_ADDRS, SUBARU_CAM_BUS: (SubaruMsg.Throttle, SubaruMsg.Brake_Pedal)}
  FWD_BLACKLISTED_ADDRS = {**fwd_blacklisted_addr(), SUBARU_MAIN_BUS: [SubaruMsg.Throttle, SubaruMsg.Brake_Pedal]}


class TestSubaruGen2TorqueSafetyBase(TestSubaruTorqueSafetyBase):
  ALT_MAIN_BUS = SUBARU_ALT_BUS

  MAX_RATE_UP = 35
  MAX_RATE_DOWN = 50
  MAX_TORQUE_LOOKUP = [0], [1500]
class TestSubaruGen2TorqueStockLongitudinalSafety(TestSubaruStockLongitudinalSafetyBase, TestSubaruGen2TorqueSafetyBase):
  SAFETY_PARAM = SubaruSafetyFlags.GEN2

  TX_MSGS = lkas_tx_msgs(SUBARU_ALT_BUS)
class TestSubaruGen1LongitudinalSafety(TestSubaruLongitudinalSafetyBase, TestSubaruTorqueSafetyBase):
  SAFETY_PARAM = SubaruSafetyFlags.LONG
  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS) + long_tx_msgs(SUBARU_MAIN_BUS)
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment, SubaruMsg.ES_Brake, SubaruMsg.ES_Status,
                                               SubaruMsg.ES_Distance)}

  def _cam_brake_forwarded(self):
    return self.safety.safety_fwd_hook(SUBARU_CAM_BUS, SubaruMsg.ES_Brake) == SUBARU_MAIN_BUS

  def _cam_status_forwarded(self):
    return self.safety.safety_fwd_hook(SUBARU_CAM_BUS, SubaruMsg.ES_Status) == SUBARU_MAIN_BUS

  def _cam_distance_forwarded(self):
    return self.safety.safety_fwd_hook(SUBARU_CAM_BUS, SubaruMsg.ES_Distance) == SUBARU_MAIN_BUS

  def _cam_warning_msg(self, lkas_alert=0, lkas_alert_msg=0):
    values = {"LKAS_Alert": lkas_alert, "LKAS_Alert_Msg": lkas_alert_msg}
    return self.packer.make_can_msg_safety("ES_LKAS_State", SUBARU_CAM_BUS, values)

  def test_stock_aeb_passthrough(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._send_brake_msg(100)))

    self.assertTrue(self._rx(self._cam_brake_msg(0, 0)))
    self.assertFalse(self._cam_brake_forwarded())
    self.assertFalse(self._cam_status_forwarded())
    self.assertFalse(self._cam_distance_forwarded())
    self.assertTrue(self._tx(self._send_brake_msg(100)))
    self.assertTrue(self._tx(self._send_rpm_msg(1000)))
    self.assertTrue(self._tx(self._send_gas_msg(self.INACTIVE_GAS + 1)))

    # weaker stock request never replaces a stronger openpilot brake
    self.assertTrue(self._rx(self._cam_brake_msg(8, 50)))
    self.assertFalse(self._cam_brake_forwarded())
    self.assertTrue(self._tx(self._send_brake_msg(100)))

    # status without pressure never latches
    self.assertTrue(self._tx(self._send_brake_msg(0)))
    self.assertTrue(self._rx(self._cam_brake_msg(8, 0)))
    self.assertFalse(self._cam_brake_forwarded())
    self.assertTrue(self._tx(self._send_brake_msg(100)))

    for aeb_status in (8, 4, 12):
      with self.subTest(aeb_status=aeb_status):
        self.assertTrue(self._rx(self._cam_brake_msg(aeb_status, 300)))
        self.assertTrue(self._cam_brake_forwarded())
        self.assertTrue(self._cam_status_forwarded())
        self.assertTrue(self._cam_distance_forwarded())
        self.assertFalse(self._tx(self._send_brake_msg(100)))
        self.assertFalse(self._tx(self._send_rpm_msg(0)))
        self.assertFalse(self._tx(self._send_gas_msg(self.INACTIVE_GAS)))
        # stays latched while event active
        self.assertTrue(self._rx(self._cam_brake_msg(aeb_status, 10)))
        self.assertTrue(self._cam_brake_forwarded())
        self.assertFalse(self._tx(self._send_brake_msg(100)))
        # stays latched after event ends while camera brake exceeds openpilot's
        self.assertTrue(self._rx(self._cam_brake_msg(0, 150)))
        self.assertTrue(self._cam_brake_forwarded())
        self.assertFalse(self._tx(self._send_brake_msg(100)))
        # releases once camera brake <= openpilot's
        self.assertTrue(self._rx(self._cam_brake_msg(0, 100)))
        self.assertFalse(self._cam_brake_forwarded())
        self.assertFalse(self._cam_status_forwarded())
        self.assertFalse(self._cam_distance_forwarded())
        self.assertTrue(self._tx(self._send_brake_msg(100)))
        self.assertTrue(self._tx(self._send_rpm_msg(1000)))
        self.assertTrue(self._tx(self._send_gas_msg(self.INACTIVE_GAS + 1)))

  def test_collision_warning_forwards_the_precharge(self):
    self.safety.set_controls_allowed(True)
    for alert, alert_msg in ((1, 0), (2, 0), (5, 0), (0, 6)):
      with self.subTest(alert=alert, alert_msg=alert_msg):
        self.assertTrue(self._tx(self._send_brake_msg(0)))
        self.assertTrue(self._rx(self._cam_warning_msg()))
        self.assertTrue(self._rx(self._cam_brake_msg(0, 100)))
        self.assertFalse(self._cam_brake_forwarded())

        self.assertTrue(self._rx(self._cam_warning_msg(alert, alert_msg)))
        self.assertTrue(self._rx(self._cam_brake_msg(0, 100)))
        self.assertTrue(self._cam_brake_forwarded())
        self.assertFalse(self._tx(self._send_brake_msg(100)))

        self.assertTrue(self._rx(self._cam_warning_msg()))
        self.assertTrue(self._rx(self._cam_brake_msg(0, 100)))
        self.assertFalse(self._cam_brake_forwarded())
        self.assertTrue(self._tx(self._send_brake_msg(0)))

  def test_ordinary_camera_braking_is_not_forwarded(self):
    self.assertTrue(self._rx(self._pcm_status_msg(True)))
    self.assertTrue(self._rx(self._cam_warning_msg()))
    for brake in (100, 346, 579):
      self.assertTrue(self._rx(self._cam_brake_msg(0, brake, active=1)))
      self.assertFalse(self._cam_brake_forwarded(), brake)

  def test_precharge_with_cruise_off_is_forwarded(self):
    self.assertTrue(self._rx(self._pcm_status_msg(False)))
    self.assertTrue(self._rx(self._cam_warning_msg()))
    self.assertTrue(self._rx(self._cam_brake_msg(0, 100)))
    self.assertFalse(self._cam_brake_forwarded())

    # lagging camera ACC brake (Cruise_Activated=1) after disengage must NOT falsely latch AEB
    self.assertTrue(self._rx(self._cam_brake_msg(0, 250, active=1, cruise_activated=1)))
    self.assertFalse(self._cam_brake_forwarded())

    # genuine cruise-off precharge (Cruise_Activated=0, Cruise_Brake_Active=1) opens the latch
    self.assertTrue(self._rx(self._cam_brake_msg(0, 100, active=1, cruise_activated=0)))
    self.assertTrue(self._cam_brake_forwarded())
    self.assertTrue(self._cam_status_forwarded())
    self.assertTrue(self._cam_distance_forwarded())
    self.assertFalse(self._tx(self._send_brake_msg(0)))

    self.assertTrue(self._rx(self._cam_brake_msg(0, 0)))
    self.assertFalse(self._cam_brake_forwarded())
    self.assertTrue(self._tx(self._send_brake_msg(0)))

  def test_stock_aeb_releases_on_zero_camera_brake(self):
    # Even if FCW or AEB_Status stays high, zero camera brake pressure must release the latch so openpilot can brake
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._send_brake_msg(0)))
    self.assertTrue(self._rx(self._cam_warning_msg(2, 0)))
    self.assertTrue(self._rx(self._cam_brake_msg(0, 100)))
    self.assertTrue(self._cam_brake_forwarded())
    self.assertTrue(self._rx(self._cam_brake_msg(0, 0)))
    self.assertFalse(self._cam_brake_forwarded())
    self.assertTrue(self._tx(self._send_brake_msg(300)))

  def test_stale_subaru_brake_does_not_block_aeb_when_disengaged(self):
    # Openpilot brakes at 400 then disengages/crashes without sending 0 -> camera AEB at 200 must still forward
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._send_brake_msg(400)))
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._rx(self._cam_brake_msg(8, 200)))
    self.assertTrue(self._cam_brake_forwarded())

  def test_invalid_brake_does_not_poison_aeb_threshold(self):
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._tx(self._send_brake_msg(500)))
    self.assertTrue(self._rx(self._cam_brake_msg(8, 200)))
    self.assertTrue(self._cam_brake_forwarded())

  def test_longitudinal_takes_priority_over_stop_and_go(self):
    # Positive control: with stock long (param=0) and SP STOP_AND_GO=1, bus 2 Throttle/Brake_Pedal TX are allowed.
    # With LONG and SP STOP_AND_GO=1, longitudinal takes priority and those bus 2 spoof frames stay blocked.
    self.safety.set_current_safety_param_sp(SubaruSafetyFlagsSP.STOP_AND_GO)
    try:
      self.safety.set_safety_hooks(CarParams.SafetyModel.subaru, 0)
      self.safety.set_controls_allowed(True)
      self.assertTrue(self._tx(self.packer.make_can_msg_safety("Throttle", SUBARU_CAM_BUS, {"Throttle_Pedal": 5})))
      self.assertTrue(self._tx(self.packer.make_can_msg_safety("Brake_Pedal", SUBARU_CAM_BUS, {"Speed": 3})))
      self.assertEqual(-1, self.safety.safety_fwd_hook(SUBARU_MAIN_BUS, SubaruMsg.Throttle))
      self.assertEqual(-1, self.safety.safety_fwd_hook(SUBARU_MAIN_BUS, SubaruMsg.Brake_Pedal))

      self.safety.set_safety_hooks(CarParams.SafetyModel.subaru, self.SAFETY_PARAM)
      self.safety.set_controls_allowed(True)
      self.assertFalse(self._tx(self.packer.make_can_msg_safety("Throttle", SUBARU_CAM_BUS, {"Throttle_Pedal": 5})))
      self.assertFalse(self._tx(self.packer.make_can_msg_safety("Brake_Pedal", SUBARU_CAM_BUS, {"Speed": 3})))
      self.assertEqual(SUBARU_CAM_BUS, self.safety.safety_fwd_hook(SUBARU_MAIN_BUS, SubaruMsg.Throttle))
      self.assertEqual(SUBARU_CAM_BUS, self.safety.safety_fwd_hook(SUBARU_MAIN_BUS, SubaruMsg.Brake_Pedal))
    finally:
      self.safety.set_current_safety_param_sp(0)

  def test_mads_button_resets_and_reengages(self):
    self.safety.set_mads_params(True, False, False)
    self._rx(self._lkas_button_msg(False, 2))
    self.assertEqual(self.safety.get_mads_button_press(), 1)
    self._rx(self._lkas_button_msg(False, 0))
    self.assertEqual(self.safety.get_mads_button_press(), 0)
    self.safety.set_controls_allowed_lateral(False)
    self.safety.set_controls_requested_lateral(False)
    self._rx(self._lkas_button_msg(False, 0))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._rx(self._lkas_button_msg(False, 2))
    self.assertTrue(self.safety.get_controls_allowed_lateral())


class TestSubaruGen1LongitudinalCameraEchoSafety(TestSubaruGen1LongitudinalSafety):
  _safety_param_sp = SubaruSafetyFlagsSP.CAMERA_ECHO
  TX_MSGS = lkas_tx_msgs(SUBARU_MAIN_BUS) + long_tx_msgs(SUBARU_MAIN_BUS) + \
            [[SubaruMsg.Brake_Status, SUBARU_CAM_BUS], [SubaruMsg.Throttle, SUBARU_CAM_BUS]]
  FWD_BLACKLISTED_ADDRS = {2: TestSubaruLongitudinalSafetyBase.FWD_BLACKLISTED_ADDRS[2], 0: [SubaruMsg.Brake_Status, SubaruMsg.Throttle]}
  RELAY_MALFUNCTION_ADDRS = {**TestSubaruGen1LongitudinalSafety.RELAY_MALFUNCTION_ADDRS,
                             SUBARU_CAM_BUS: (SubaruMsg.Brake_Status, SubaruMsg.Throttle)}

  def _cam_brake_status_msg(self, es_brake, brake):
    values = {"ES_Brake": es_brake, "Brake": brake}
    return self.packer.make_can_msg_safety("Brake_Status", SUBARU_CAM_BUS, values)

  def _cam_throttle_msg(self, pedal, cruise):
    values = {"Throttle_Pedal": pedal, "Throttle_Cruise": cruise}
    return self.packer.make_can_msg_safety("Throttle", SUBARU_CAM_BUS, values)

  def test_brake_status_copy_keeps_the_pedal_honest(self):
    for pedal in (0, 1):
      for _ in range(10):
        self._rx(self._user_brake_msg(pedal))
      for es_brake in (0, 1):
        self.assertTrue(self._tx(self._cam_brake_status_msg(es_brake, pedal)))
        self.assertFalse(self._tx(self._cam_brake_status_msg(es_brake, 1 - pedal)))

  def test_throttle_copy_keeps_the_pedal_honest(self):
    for pedal in (0, 30, 5):
      for _ in range(10):
        self._rx(self._user_gas_msg(pedal))
      for cruise in (0, 45, 87):
        self.assertTrue(self._tx(self._cam_throttle_msg(pedal, cruise)))
        self.assertFalse(self._tx(self._cam_throttle_msg(pedal + 1, cruise)))

  def test_copies_may_lag_the_car_by_100ms(self):
    ramp = [0, 4, 11, 17, 19, 22, 30, 41, 55, 60]
    for pedal in ramp:
      self._rx(self._user_gas_msg(pedal))
    for pedal in ramp:
      self.assertTrue(self._tx(self._cam_throttle_msg(pedal, 45)), pedal)
    self.assertFalse(self._tx(self._cam_throttle_msg(61, 45)))
    for pedal in range(70, 80):
      self._rx(self._user_gas_msg(pedal))
    for pedal in ramp:
      self.assertFalse(self._tx(self._cam_throttle_msg(pedal, 45)), pedal)

  def test_throttle_copy_gas_tap_only_below_walking_pace_while_engaged(self):
    self._rx(self._user_gas_msg(0))
    for controls_allowed in (False, True):
      for v_ms in (0.0, 1.0, 2.05, 5.0):
        self.safety.set_controls_allowed(controls_allowed)
        self._reset_speed_measurement(v_ms * CV.MS_TO_KPH)
        self.assertEqual(controls_allowed and v_ms < 2., self._tx(self._cam_throttle_msg(5, 0)), (controls_allowed, v_ms))
        self.assertFalse(self._tx(self._cam_throttle_msg(4, 0)))
        self.assertFalse(self._tx(self._cam_throttle_msg(6, 0)))

  def test_throttle_copy_gas_tap_blocked_during_fcw_or_aeb(self):
    self._rx(self._user_gas_msg(0))
    self.safety.set_controls_allowed(True)
    self._reset_speed_measurement(0.0)
    self.assertTrue(self._tx(self._cam_throttle_msg(5, 0)))
    self.assertTrue(self._rx(self._cam_warning_msg(2, 0)))
    self.assertFalse(self._tx(self._cam_throttle_msg(5, 0)))
    self.assertTrue(self._rx(self._cam_warning_msg(0, 0)))
    self.assertTrue(self._tx(self._cam_throttle_msg(5, 0)))


class TestSubaruGen1LongitudinalStockAebOffSafety(TestSubaruGen1LongitudinalCameraEchoSafety):
  def setUp(self):
    super().setUp()
    self.safety.set_alternative_experience(common.ALTERNATIVE_EXPERIENCE.DISABLE_STOCK_AEB)

  def _burst_stays_ours(self, cam_frames):
    self.safety.set_controls_allowed(True)
    for frame in cam_frames:
      self.assertTrue(self._rx(frame))
    self.assertFalse(self._cam_brake_forwarded())
    self.assertFalse(self._cam_status_forwarded())
    self.assertFalse(self._cam_distance_forwarded())
    self.assertTrue(self._tx(self._send_brake_msg(100)))
    self.assertTrue(self._tx(self._send_rpm_msg(1000)))
    self.assertTrue(self._tx(self._send_gas_msg(self.INACTIVE_GAS + 1)))

  def test_stock_aeb_passthrough(self):
    for aeb_status in (8, 4, 12):
      with self.subTest(aeb_status=aeb_status):
        self._burst_stays_ours([self._cam_brake_msg(aeb_status, 300)])

  def test_collision_warning_forwards_the_precharge(self):
    for alert, alert_msg in ((1, 0), (2, 0), (5, 0), (0, 6)):
      with self.subTest(alert=alert, alert_msg=alert_msg):
        self._burst_stays_ours([self._cam_warning_msg(alert, alert_msg), self._cam_brake_msg(0, 100)])

  def test_precharge_with_cruise_off_is_forwarded(self):
    self.assertTrue(self._rx(self._pcm_status_msg(False)))
    self._burst_stays_ours([self._cam_brake_msg(0, 100, active=1)])

  def test_invalid_brake_does_not_poison_aeb_threshold(self):
    pass

  def test_stock_aeb_releases_on_zero_camera_brake(self):
    pass

  def test_stale_subaru_brake_does_not_block_aeb_when_disengaged(self):
    pass


class TestSubaruGen2LongitudinalSafety(TestSubaruLongitudinalSafetyBase, TestSubaruGen2TorqueSafetyBase):
  SAFETY_PARAM = SubaruSafetyFlags.LONG | SubaruSafetyFlags.GEN2
  TX_MSGS = lkas_tx_msgs(SUBARU_ALT_BUS) + long_tx_msgs(SUBARU_ALT_BUS) + gen2_long_additional_tx_msgs()
  FWD_BLACKLISTED_ADDRS = {2: [SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                               SubaruMsg.ES_Infotainment]}
  RELAY_MALFUNCTION_ADDRS = {SUBARU_MAIN_BUS: (SubaruMsg.ES_LKAS, SubaruMsg.ES_DashStatus, SubaruMsg.ES_LKAS_State,
                                               SubaruMsg.ES_Infotainment),
                             SUBARU_ALT_BUS: (SubaruMsg.ES_Brake, SubaruMsg.ES_Status, SubaruMsg.ES_Distance)}

  def _rdbi_msg(self, did: int):
    return b'\x03\x22' + did.to_bytes(2) + b'\x00\x00\x00\x00'

  def _es_uds_msg(self, msg: bytes):
    return libsafety_py.make_CANPacket(SubaruMsg.ES_UDS_Request, 2, msg)

  def test_es_uds_message(self):
    tester_present = b'\x02\x3E\x80\x00\x00\x00\x00\x00'
    not_tester_present = b"\x03\xAA\xAA\x00\x00\x00\x00\x00"

    button_did = 0x1130

    # Tester present is allowed for gen2 long to keep eyesight disabled
    self.assertTrue(self._tx(self._es_uds_msg(tester_present)))
    self.assertFalse(self._tx(self._es_uds_msg(b'\x02\x3E\x80\x00\x00\x00\x00\x01')))

    # Non-Tester present is not allowed
    self.assertFalse(self._tx(self._es_uds_msg(not_tester_present)))

    # Only button_did with zero trailing bytes is allowed to be read via UDS
    self.assertFalse(self._tx(self._es_uds_msg(b'\x03\x22\x11\x30\x00\x00\x00\x01')))
    for did in range(0xFFFF):
      should_tx = (did == button_did)
      self.assertEqual(self._tx(self._es_uds_msg(self._rdbi_msg(did))), should_tx)

    # any other msg is not allowed
    for sid in range(0xFF):
      msg = b'\x03' + sid.to_bytes(1) + b'\x00' * 6
      self.assertFalse(self._tx(self._es_uds_msg(msg)))
if __name__ == "__main__":
  unittest.main()
