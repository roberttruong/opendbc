import itertools
import unittest

import numpy as np

from opendbc.can import CANParser
from opendbc.car import structs
from opendbc.car.interfaces import gen_empty_fingerprint
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.longitudinal import ACCEL_BP, RPM, RPM_STANDSTILL, SPEED_BP, THROTTLE, get_long_command
from opendbc.car.subaru.values import CAR, DBC, CarControllerParams as P
from opendbc.sunnypilot.car.interfaces import _initialize_stop_and_go
from opendbc.sunnypilot.car.subaru.stop_and_go import SnGCarController
from opendbc.sunnypilot.car.subaru.values_ext import SubaruFlagsSP, SubaruSafetyFlagsSP

LongControlState = structs.CarControl.Actuators.LongControlState

SPEEDS = np.arange(0., 40.1, 1.)
ACCELS = np.arange(-4., 3.01, 0.05)
HILLS = [-1., -0.3, 0., 0.3, 1.]


class TestSubaruLongitudinal(unittest.TestCase):
  def test_table_shape(self):
    for table in (THROTTLE, RPM):
      assert len(table) == len(SPEED_BP)
      assert all(len(row) == len(ACCEL_BP) for row in table)

  def test_within_safety_limits(self):
    for v, a, hill, braking_prev, stopping in itertools.product(SPEEDS, ACCELS, HILLS, (False, True), (False, True)):
      throttle, rpm, brake, _, _ = get_long_command(a, hill, v, braking_prev, stopping=stopping)
      assert P.THROTTLE_MIN <= throttle <= P.THROTTLE_MAX
      assert P.RPM_MIN <= rpm <= P.RPM_MAX
      assert P.BRAKE_MIN <= brake <= P.BRAKE_MAX

  def test_throttle_and_brake_exclusive(self):
    for v, a in itertools.product(SPEEDS, ACCELS):
      throttle, _, brake, braking, _ = get_long_command(a, 0., v, False)
      if braking:
        assert throttle == P.THROTTLE_ENGINE_BRAKE
      else:
        assert brake == 0

  def test_monotonic_in_accel(self):
    # asking for more accel never gives less throttle, RPM or more brake
    for v in SPEEDS:
      prev = None
      for a in ACCELS:
        throttle, rpm, brake, braking, _ = get_long_command(a, 0., v, False)
        if prev is not None and not braking and not prev[3]:
          assert throttle >= prev[0] and rpm >= prev[1]
        if prev is not None and braking and prev[3]:
          assert brake <= prev[2]
        prev = (throttle, rpm, brake, braking)

  def test_hill_adds_throttle(self):
    flat, *_ = get_long_command(0., 0., 30., False)
    uphill, *_ = get_long_command(0., 0.3, 30., False)  # ~3% grade
    assert uphill > flat + 300

  def test_highway_cruise(self):
    # EyeSight holds ~67 mph on flat road with ~2680 throttle and ~1870 rpm
    throttle, rpm, brake, braking, _ = get_long_command(0., 0., 30., False)
    assert not braking and brake == 0
    assert abs(throttle - 2680) < 20 and abs(rpm - 1870) < 20

  def test_hard_braking_saturates(self):
    _, _, brake, braking, _ = get_long_command(-3.0, 0., 20., False)
    assert braking and brake == P.BRAKE_MAX
    _, _, brake, _, _ = get_long_command(-2.0, 0., 20., False)
    assert 0 < brake < P.BRAKE_MAX

  def test_brake_hysteresis(self):
    # just above the 30 m/s brake threshold (-0.53): stays braking only if already braking
    assert not get_long_command(-0.51, 0., 30., False)[3]
    assert get_long_command(-0.51, 0., 30., True)[3]

  def test_standstill_hold(self):
    throttle, rpm, brake, braking, _ = get_long_command(-0.5, 0., 0., True)
    assert braking and throttle == P.THROTTLE_ENGINE_BRAKE and rpm == RPM_STANDSTILL
    assert 100 < brake < 150  # EyeSight holds the car with ~117

  def test_standstill_stopping_across_grades(self):
    # Flat standstill holds near EyeSight's ~117-125 brake pressure even when stopAccel is -2.0.
    throttle, rpm, flat_brake, braking, held = get_long_command(-2.0, 0., 0., True, stopping=True)
    assert braking and held and throttle == P.THROTTLE_ENGINE_BRAKE and rpm == RPM_STANDSTILL
    assert 100 < flat_brake < 150

    # Both uphill and downhill grades require extra static brake pressure at standstill to prevent rollback.
    for hill in (-1.0, 1.0):
      throttle, rpm, grade_brake, braking, held = get_long_command(-2.0, hill, 0., True, stopping=True)
      assert braking and held and throttle == P.THROTTLE_ENGINE_BRAKE and rpm == RPM_STANDSTILL
      assert grade_brake > flat_brake + 150

  def test_stopping_blend_and_hysteresis(self):
    # Rolling down from 0.5 -> 0.05 m/s in stopping blends brake pressure smoothly (no cliff at 0.1 m/s).
    brakes = [get_long_command(-2.0, 0., v, True, stopping=True)[2] for v in (0.5, 0.3, 0.15, 0.1, 0.05)]
    assert brakes == sorted(brakes, reverse=True)
    assert all(brakes[i] - brakes[i + 1] < 150 for i in range(len(brakes) - 1))

    # Once latched at standstill, small wheel-speed rock (0.15 m/s) stays latched with zero chatter.
    _, rpm0, brake0, _, held0 = get_long_command(-2.0, 0., 0.0, True, stopping=True)
    _, rpm1, brake1, _, held1 = get_long_command(-2.0, 0., 0.15, True, stopping=True, standstill_hold_prev=held0)
    assert held0 and held1 and rpm0 == RPM_STANDSTILL and rpm1 == RPM_STANDSTILL
    assert abs(brake1 - brake0) <= 2

    # Exiting stopping releases standstill latch immediately.
    assert not get_long_command(0.5, 0., 0.0, True, stopping=False, standstill_hold_prev=True)[4]

    # Slipping past 0.25 m/s on a steep uphill must keep brake near/above static hold across multiple frames
    _, _, hold_brk, _, held = get_long_command(-0.5, 1.5, 0.0, True, stopping=True, standstill_hold_prev=False)
    assert held
    for v_slip in (0.30, 0.35, 0.50):
      _, _, slip_brk, braking, held = get_long_command(-0.5, 1.5, v_slip, True, stopping=True, standstill_hold_prev=held)
      assert braking and held and slip_brk >= hold_brk - 2

    # Slipping past 0.25 m/s on a downhill still ramps up to stronger rolling brake
    _, _, dh_hold, _, held = get_long_command(-2.0, -0.5, 0.0, True, stopping=True, standstill_hold_prev=False)
    _, _, dh_slip, _, held = get_long_command(-2.0, -0.5, 0.50, True, stopping=True, standstill_hold_prev=held)
    assert held and dh_slip > dh_hold + 100

  def test_stopping_uphill_stays_braking(self):
    # While rolling to a stop on an uphill, positive grade must not pull stopping state into throttle
    throttle, _, brake, braking, _ = get_long_command(-0.3, 1.0, 0.5, False, stopping=True)
    assert braking and throttle == P.THROTTLE_ENGINE_BRAKE and brake > 0

  def test_hill_clamped(self):
    assert get_long_command(0., 10.0, 20., False) == get_long_command(0., 2.0, 20., False)
    assert get_long_command(0., -10.0, 20., False) == get_long_command(0., -2.0, 20., False)

  def test_sng_disabled_with_openpilot_long(self):
    for op_long in (False, True):
      cp = structs.CarParams(brand="subaru", carFingerprint=CAR.SUBARU_IMPREZA, openpilotLongitudinalControl=op_long)
      cp_sp = structs.CarParamsSP()
      _initialize_stop_and_go(cp, cp_sp, {"SubaruStopAndGo": "1"})
      if op_long:
        assert not (cp_sp.flags & SubaruFlagsSP.STOP_AND_GO)
        assert not (cp_sp.safetyParam & SubaruSafetyFlagsSP.STOP_AND_GO)
      else:
        assert cp_sp.flags & SubaruFlagsSP.STOP_AND_GO
        assert cp_sp.safetyParam & SubaruSafetyFlagsSP.STOP_AND_GO

      # Defense in depth: SnGCarController stays disabled even if flag was already set
      cp_sp_forced = structs.CarParamsSP(flags=SubaruFlagsSP.STOP_AND_GO.value)
      assert SnGCarController(cp, cp_sp_forced).enabled == (not op_long)

  def test_alpha_long_scoped_to_table_cars(self):
    fp = gen_empty_fingerprint()
    for plat in (CAR.SUBARU_IMPREZA, CAR.SUBARU_IMPREZA_2020):
      cp = CarInterface.get_params(plat, fp, [], alpha_long=True, is_release=False, docs=False)
      assert cp.alphaLongitudinalAvailable and cp.openpilotLongitudinalControl
    for plat in (CAR.SUBARU_ASCENT, CAR.SUBARU_FORESTER):
      cp = CarInterface.get_params(plat, fp, [], alpha_long=True, is_release=False, docs=False)
      assert not cp.alphaLongitudinalAvailable and not cp.openpilotLongitudinalControl

  def test_can_packing_clears_eyesight_aeb_epb_hold(self):
    fp = gen_empty_fingerprint()
    cp = CarInterface.get_params(CAR.SUBARU_IMPREZA_2020, fp, [], alpha_long=True, is_release=False, docs=False)
    cp_sp = CarInterface.get_params_sp(cp, CAR.SUBARU_IMPREZA_2020, fp, [], alpha_long=True, is_release_sp=False, docs=False)
    ci = CarInterface(cp, cp_sp)
    ci.update([])

    # Simulate EyeSight asserting AEB_Status, Cruise_EPB, Cruise_Hold on bus 2
    ci.CS.es_brake_msg["AEB_Status"] = 8
    ci.CS.es_distance_msg["Cruise_EPB"] = 1
    ci.CS.es_status_msg["Cruise_Hold"] = 1

    cc = structs.CarControl(enabled=True, latActive=True, longActive=True)
    cc.actuators.accel = -1.5
    cc.actuators.longControlState = LongControlState.pid
    _, sends = ci.apply(cc.as_reader(), structs.CarControlSP(), 0)

    parser = CANParser(DBC[CAR.SUBARU_IMPREZA_2020]["pt"],
                       [("ES_Brake", 20), ("ES_Distance", 20), ("ES_Status", 20), ("ES_DashStatus", 10)], 0)
    parser.update([(0, sends)])
    assert len(parser.vl_all["ES_Brake"]["AEB_Status"]) == 1
    assert len(parser.vl_all["ES_Distance"]["Cruise_EPB"]) == 1
    assert len(parser.vl_all["ES_Status"]["Cruise_Hold"]) == 1
    assert len(parser.vl_all["ES_DashStatus"]["Cruise_Activated_Dash"]) == 1
    assert parser.vl["ES_Brake"]["AEB_Status"] == 0
    assert parser.vl["ES_Distance"]["Cruise_EPB"] == 0
    assert parser.vl["ES_Distance"]["Cruise_Throttle"] == P.THROTTLE_ENGINE_BRAKE
    assert parser.vl["ES_Distance"]["Cruise_Brake_Active"] == 1
    assert parser.vl["ES_Status"]["Cruise_Hold"] == 0
    assert parser.vl["ES_Brake"]["Brake_Pressure"] > 0
    assert parser.vl["ES_Status"]["Brake_Lights"] == 1
    assert parser.vl["ES_DashStatus"]["Cruise_Activated_Dash"] == 1

    # On driver brakePressed or gasPressed, immediately emit inactive longitudinal commands
    ci.CS.out.brakePressed = True
    ci.CC.frame = 5
    _, sends_brk = ci.apply(cc.as_reader(), structs.CarControlSP(), 50_000_000)
    parser.update([(50_000_000, sends_brk)])
    assert len(parser.vl_all["ES_Brake"]["Brake_Pressure"]) == 1
    assert parser.vl["ES_Brake"]["Brake_Pressure"] == 0
    assert parser.vl["ES_Distance"]["Cruise_Throttle"] == P.THROTTLE_INACTIVE
    assert parser.vl["ES_Status"]["Cruise_RPM"] == P.RPM_MIN


if __name__ == "__main__":
  unittest.main()
