import itertools
import unittest

import numpy as np

from opendbc.can import CANPacker, CANParser
from opendbc.car import structs
from opendbc.car.interfaces import ACCEL_MAX, ACCEL_MIN, gen_empty_fingerprint
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.longitudinal import ACCEL_BP, RPM, RPM_STANDSTILL, SPEED_BP, THROTTLE, get_long_command
from opendbc.car.subaru.values import CAR, DBC, CarControllerParams as P
from opendbc.sunnypilot.car.interfaces import _initialize_stop_and_go
from opendbc.sunnypilot.car.subaru.stop_and_go import SnGCarController
from opendbc.sunnypilot.car.subaru.values_ext import SubaruFlagsSP, SubaruSafetyFlagsSP

LongControlState = structs.CarControl.Actuators.LongControlState

SPEEDS = np.arange(0., 40.1, 1.)
ACCELS = np.arange(-4., 3.01, 0.05)
HILLS = [-2., -1., -0.3, 0., 0.3, 1., 2.]


class TestSubaruLongitudinal(unittest.TestCase):
  def test_table_shape(self):
    for table in (THROTTLE, RPM):
      assert len(table) == len(SPEED_BP)
      assert all(len(row) == len(ACCEL_BP) for row in table)

  def test_within_safety_limits(self):
    for plat in (CAR.SUBARU_IMPREZA, CAR.SUBARU_IMPREZA_2020):
      for v, a, hill, braking_prev, stopping, held_prev in itertools.product(
        SPEEDS, ACCELS, HILLS, (False, True), (False, True), (False, True)
      ):
        throttle, rpm, brake, braking, _ = get_long_command(
          a, hill, v, braking_prev, stopping=stopping, standstill_hold_prev=held_prev,
          min_hold_hill=abs(hill), car_fingerprint=plat,
        )
        thr_ceil = min(float(np.interp(v, P.THROTTLE_MAX_BP, P.THROTTLE_MAX_V)), P.THROTTLE_MAX)
        assert P.THROTTLE_MIN <= throttle <= thr_ceil
        assert P.RPM_MIN <= rpm <= P.RPM_MAX
        assert P.BRAKE_MIN <= brake <= P.BRAKE_MAX
        if braking:
          assert throttle == P.THROTTLE_ENGINE_BRAKE and brake >= 1
        else:
          assert brake == 0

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
    # Extreme combined decel + steep downhill saturates cleanly at BRAKE_MAX
    _, _, brake, braking, _ = get_long_command(-3.5, -1.5, 0., False)
    assert braking and brake == P.BRAKE_MAX
    _, _, brake, braking, _ = get_long_command(-2.0, 0., 20., False)
    assert braking and 0 < brake < P.BRAKE_MAX

  def test_brake_hysteresis(self):
    # just above the 30 m/s brake threshold (-0.53): stays braking only if already braking
    assert not get_long_command(-0.51, 0., 30., False)[3]
    assert get_long_command(-0.51, 0., 30., True)[3]

    # Low-speed hysteresis release band (7.5 m/s) stays braking with Brake_Pressure >= 1 (never 808 + brake=0)
    throttle, _, brake, braking, _ = get_long_command(-0.07, 0., 7.5, True)
    assert braking and throttle == P.THROTTLE_ENGINE_BRAKE and brake >= 1

  def test_impreza_2020_vs_2017_brake_calibration(self):
    # SUBARU_IMPREZA_2020 uses empirically fitted 0.0080 gain (gentler onset and accurate moderate decel)
    _, _, bp_onset_2020, braking, _ = get_long_command(-0.26, 0., 12.5, False, car_fingerprint=CAR.SUBARU_IMPREZA_2020)
    assert braking and 1 <= bp_onset_2020 <= 25
    _, _, bp_mod_2020, _, _ = get_long_command(-1.5, 0., 10., False, car_fingerprint=CAR.SUBARU_IMPREZA_2020)
    assert 160 <= bp_mod_2020 <= 190

    # SUBARU_IMPREZA (2017-19) retains its original 0.0047 fleet calibration
    _, _, bp_mod_2017, _, _ = get_long_command(-1.5, 0., 10., False, car_fingerprint=CAR.SUBARU_IMPREZA)
    assert 300 <= bp_mod_2017 <= 330

  def test_standstill_hold(self):
    throttle, rpm, brake, braking, _ = get_long_command(-0.5, 0., 0., True, stopping=True)
    assert braking and throttle == P.THROTTLE_ENGINE_BRAKE and rpm == RPM_STANDSTILL
    assert 100 < brake < 150  # EyeSight holds the car with ~117

  def test_standstill_stopping_across_grades(self):
    # Flat standstill holds near EyeSight's ~117-122 brake pressure even when stopAccel is -2.0.
    throttle, rpm, flat_brake, braking, held = get_long_command(-2.0, 0., 0., True, stopping=True)
    assert braking and held and throttle == P.THROTTLE_ENGINE_BRAKE and rpm == RPM_STANDSTILL
    assert 100 < flat_brake < 150

    # Both uphill and downhill grades require extra static brake pressure at standstill to prevent rollback.
    for hill in (-1.0, 1.0):
      throttle, rpm, grade_brake, braking, held = get_long_command(-2.0, hill, 0., True, stopping=True)
      assert braking and held and throttle == P.THROTTLE_ENGINE_BRAKE and rpm == RPM_STANDSTILL
      assert grade_brake > flat_brake + 100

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

    # Monotonic min_hold_hill floor prevents unsigned rollback wheel-speed aEgo from decaying hold brake
    _, _, peak_brk, _, held = get_long_command(-0.5, 1.2, 0.0, True, stopping=True, standstill_hold_prev=False)
    _, _, floor_brk, _, held = get_long_command(-0.5, 0.2, 0.15, True, stopping=True, standstill_hold_prev=held, min_hold_hill=1.2)
    assert held and abs(floor_brk - peak_brk) <= 2

  def test_pid_accel_limits_speed_taper(self):
    fp = gen_empty_fingerprint()
    cp_imp = CarInterface.get_params(CAR.SUBARU_IMPREZA_2020, fp, [], alpha_long=True, is_release=False, docs=False)
    cp_for = CarInterface.get_params(CAR.SUBARU_FORESTER, fp, [], alpha_long=False, is_release=False, docs=False)
    assert CarInterface.get_pid_accel_limits(cp_imp, None, 0., 10.) == (ACCEL_MIN, ACCEL_MAX)
    assert CarInterface.get_pid_accel_limits(cp_imp, None, 10., 10.) == (ACCEL_MIN, ACCEL_MAX)
    assert CarInterface.get_pid_accel_limits(cp_imp, None, 20., 20.) == (ACCEL_MIN, 1.6)
    assert CarInterface.get_pid_accel_limits(cp_imp, None, 30., 30.) == (ACCEL_MIN, 1.4)
    assert CarInterface.get_pid_accel_limits(cp_imp, None, 35., 35.) == (ACCEL_MIN, 1.2)
    assert CarInterface.get_pid_accel_limits(cp_for, None, 30., 30.) == (ACCEL_MIN, ACCEL_MAX)

  def test_carstate_standstill_filters_g_sensor_directly(self):
    fp = gen_empty_fingerprint()
    cp = CarInterface.get_params(CAR.SUBARU_IMPREZA_2020, fp, [], alpha_long=True, is_release=False, docs=False)
    cp_sp = CarInterface.get_params_sp(cp, CAR.SUBARU_IMPREZA_2020, fp, [], alpha_long=True, is_release_sp=False, docs=False)
    ci = CarInterface(cp, cp_sp)
    packer = CANPacker(DBC[CAR.SUBARU_IMPREZA_2020]["pt"])

    # Simulate hard downhill stop: decelerate wheels to 0 so v_ego_kf has lagged negative aEgo,
    # while G_Sensor reads -1.0 m/s^2 (downhill) in Drive (Gear=121).
    # At standstill, hill_accel must filter g_long directly (negative), not g_long - aEgo (positive).
    for i, kph in enumerate((20.0, 15.0, 10.0, 5.0, 0.0)):
      ts = (i + 1) * 10_000_000
      msgs = [
        packer.make_can_msg("Wheel_Speeds", 0, {"FL": kph, "FR": kph, "RL": kph, "RR": kph}),
        packer.make_can_msg("G_Sensor", 0, {"Longitudinal": -1.0}),
        packer.make_can_msg("Transmission", 0, {"Gear": 121}),  # Drive
      ]
      cs, _ = ci.update([(ts, msgs)])
    assert cs.standstill
    assert cs.gearShifter == structs.CarState.GearShifter.drive
    assert cs.aEgo < -1.0
    hill_before = ci.CS.hill_accel
    # Another standstill frame with lagged negative aEgo must move hill_accel further negative toward g_long (-1.0)
    msgs = [
      packer.make_can_msg("Wheel_Speeds", 0, {"FL": 0.0, "FR": 0.0, "RL": 0.0, "RR": 0.0}),
      packer.make_can_msg("G_Sensor", 0, {"Longitudinal": -1.0}),
      packer.make_can_msg("Transmission", 0, {"Gear": 121}),
    ]
    cs, _ = ci.update([(60_000_000, msgs)])
    assert cs.standstill
    assert ci.CS.hill_accel < hill_before

  def test_carcontroller_standstill_hold_hill_floor_and_reset(self):
    fp = gen_empty_fingerprint()
    cp = CarInterface.get_params(CAR.SUBARU_IMPREZA_2020, fp, [], alpha_long=True, is_release=False, docs=False)
    cp_sp = CarInterface.get_params_sp(cp, CAR.SUBARU_IMPREZA_2020, fp, [], alpha_long=True, is_release_sp=False, docs=False)
    ci = CarInterface(cp, cp_sp)
    ci.update([])

    # Latch standstill on steep uphill (+1.2 m/s^2)
    ci.CS.out.vEgo = 0.0
    ci.CS.hill_accel = 1.2
    cc = structs.CarControl(enabled=True, latActive=True, longActive=True)
    cc.actuators.accel = -0.5
    cc.actuators.longControlState = LongControlState.stopping
    ci.apply(cc.as_reader(), structs.CarControlSP(), 0)
    peak_brake = ci.CC.cruise_brake
    assert ci.CC.standstill_hold and ci.CC.standstill_hold_hill == 1.2

    # Simulated rollback: unsigned wheel speeds pull hill_accel down to 0.2 while still stopping -> hold brake stays pinned
    ci.CS.out.vEgo = 0.15
    ci.CS.hill_accel = 0.2
    ci.CC.frame = 5
    ci.apply(cc.as_reader(), structs.CarControlSP(), 50_000_000)
    assert ci.CC.standstill_hold and ci.CC.standstill_hold_hill == 1.2
    assert abs(ci.CC.cruise_brake - peak_brake) <= 2

    # Exiting stopping to pid clears standstill_hold and standstill_hold_hill
    cc.actuators.accel = 0.5
    cc.actuators.longControlState = LongControlState.pid
    ci.CC.frame = 10
    ci.apply(cc.as_reader(), structs.CarControlSP(), 100_000_000)
    assert not ci.CC.standstill_hold and ci.CC.standstill_hold_hill == 0.0

    # Re-latch then disengage on non-%5 frame -> resets immediately
    ci.CS.out.vEgo = 0.0
    ci.CS.hill_accel = 1.0
    cc.actuators.accel = -0.5
    cc.actuators.longControlState = LongControlState.stopping
    ci.CC.frame = 15
    ci.apply(cc.as_reader(), structs.CarControlSP(), 150_000_000)
    assert ci.CC.standstill_hold and ci.CC.standstill_hold_hill == 1.0
    cc.longActive = False
    ci.CC.frame = 16
    ci.apply(cc.as_reader(), structs.CarControlSP(), 160_000_000)
    assert not ci.CC.standstill_hold and ci.CC.standstill_hold_hill == 0.0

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
        assert cp_sp.flags & SubaruFlagsSP.CAMERA_ECHO
        assert cp_sp.safetyParam & SubaruSafetyFlagsSP.CAMERA_ECHO
      else:
        assert cp_sp.flags & SubaruFlagsSP.STOP_AND_GO
        assert cp_sp.safetyParam & SubaruSafetyFlagsSP.STOP_AND_GO
        assert not (cp_sp.flags & SubaruFlagsSP.CAMERA_ECHO)
        assert not (cp_sp.safetyParam & SubaruSafetyFlagsSP.CAMERA_ECHO)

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

  def test_highway_throttle_uncapped_above_3400(self):
    # At 30 m/s uphill/accel, uncapped 2D table delivers > 3400 up to the 4100 speed-dependent ceiling
    throttle, _, brake, braking, _ = get_long_command(1.0, 0.5, 30., False)
    assert not braking and brake == 0 and 3800 <= throttle <= P.THROTTLE_MAX

  def test_camera_echo_and_aeb_mirror(self):
    fp = gen_empty_fingerprint()
    cp = CarInterface.get_params(CAR.SUBARU_IMPREZA_2020, fp, [], alpha_long=True, is_release=False, docs=False)
    cp_sp = CarInterface.get_params_sp(cp, CAR.SUBARU_IMPREZA_2020, fp, [], alpha_long=True, is_release_sp=False, docs=False)
    _initialize_stop_and_go(cp, cp_sp, {})
    ci = CarInterface(cp, cp_sp)
    ci.update([])

    # Camera asks for AEB with 300 brake -> controller mirrors stock_aeb and zeroes throttle/RPM
    ci.CS.es_brake_msg["AEB_Status"] = 8
    ci.CS.es_brake_msg["Brake_Pressure"] = 300
    ci.CS.es_brake_msg["Cruise_Brake_Active"] = 1
    ci.CS.es_distance_msg["Cruise_Throttle"] = 2400
    ci.CS.brake_status_msg["Brake"] = 0
    ci.CS.throttle_msg["Throttle_Pedal"] = 0

    cc = structs.CarControl(enabled=True, latActive=True, longActive=True)
    cc.actuators.accel = 1.0
    cc.actuators.longControlState = LongControlState.pid
    _, sends = ci.apply(cc.as_reader(), structs.CarControlSP(), 0)
    assert ci.CC.stock_aeb
    assert ci.CC.cruise_throttle == P.THROTTLE_MIN
    assert ci.CC.cruise_rpm == P.RPM_MIN

    # Camera echo emits Brake_Status and Throttle on bus 2
    cam_parser = CANParser(DBC[CAR.SUBARU_IMPREZA_2020]["pt"], [("Brake_Status", 50), ("Throttle", 100)], 2)
    cam_parser.update([(0, sends)])
    assert len(cam_parser.vl_all["Brake_Status"]["ES_Brake"]) == 1
    assert cam_parser.vl["Brake_Status"]["ES_Brake"] == 1
    assert len(cam_parser.vl_all["Throttle"]["Throttle_Cruise"]) == 1
    assert cam_parser.vl["Throttle"]["Throttle_Cruise"] == 41  # SUBARU_IMPREZA_2020 at 2400

    # Release AEB and simulate camera ACC standstill hold -> openpilot pull-away sets leaving_hold + gas tap
    ci.CS.es_brake_msg["AEB_Status"] = 0
    ci.CS.es_brake_msg["Brake_Pressure"] = 200
    ci.CS.es_brake_msg["Cruise_Brake_Active"] = 1
    ci.CS.es_brake_msg["Cruise_Activated"] = 1
    ci.CS.out.cruiseState.enabled = True
    ci.CS.out.standstill = True
    ci.CS.out.vEgo = 0.0
    ci.CC.stock_aeb = False
    ci.CC.frame = 5
    _, sends_pull = ci.apply(cc.as_reader(), structs.CarControlSP(), 50_000_000)
    assert ci.CC.leaving_hold
    assert ci.CC.brake_last == 0
    assert ci.CC.throttle_last > P.THROTTLE_INACTIVE
    cam_parser.update([(50_000_000, sends_pull)])
    assert cam_parser.vl["Throttle"]["Throttle_Pedal"] == 5

    # Gas tap continues across initial creep (vEgo = 0.5 < 1.8 m/s) even after standstill drops
    ci.CS.out.standstill = False
    ci.CS.out.vEgo = 0.5
    ci.CC.frame = 6
    _, sends_creep = ci.apply(cc.as_reader(), structs.CarControlSP(), 60_000_000)
    assert ci.CC.leaving_hold
    cam_parser.update([(60_000_000, sends_creep)])
    assert cam_parser.vl["Throttle"]["Throttle_Pedal"] == 5

    # Sudden AEB on non-%5 frame immediately stops gas tap and clears leaving_hold at 100 Hz
    ci.CS.es_brake_msg["AEB_Status"] = 8
    ci.CS.es_brake_msg["Brake_Pressure"] = 300
    ci.CC.frame = 7
    _, sends_aeb = ci.apply(cc.as_reader(), structs.CarControlSP(), 70_000_000)
    assert ci.CC.stock_aeb and not ci.CC.leaving_hold
    cam_parser.update([(70_000_000, sends_aeb)])
    assert cam_parser.vl["Throttle"]["Throttle_Pedal"] == 0

    # Downhill standstill pull-away (hill=-0.8, accel=+0.5 -> still needs light brake) still triggers leaving_hold
    ci.CS.es_brake_msg["AEB_Status"] = 0
    ci.CS.es_brake_msg["Brake_Pressure"] = 200
    ci.CS.out.standstill = True
    ci.CS.out.vEgo = 0.0
    ci.CS.hill_accel = -0.8
    ci.CC.stock_aeb = False
    cc.actuators.accel = 0.5
    ci.CC.frame = 10
    _, sends_dh = ci.apply(cc.as_reader(), structs.CarControlSP(), 100_000_000)
    assert ci.CC.leaving_hold
    assert ci.CC.cruise_brake < 200  # not trapped at camera's 200 hold by mirror_cam
    cam_parser.update([(100_000_000, sends_dh)])
    assert cam_parser.vl["Throttle"]["Throttle_Pedal"] == 5

    # Exceeding 1.8 m/s clears leaving_hold and allows mirror_cam
    ci.CS.out.standstill = False
    ci.CS.out.vEgo = 2.0
    ci.CS.hill_accel = 0.0
    ci.CC.frame = 15
    ci.apply(cc.as_reader(), structs.CarControlSP(), 150_000_000)
    assert not ci.CC.leaving_hold
    assert ci.CC.cruise_brake == 200
    assert ci.CC.cruise_throttle == P.THROTTLE_MIN

    # Post-AEB wind-down: AEB_Status drops 8 -> 0 while camera still brakes at 400 -> stock_aeb stays True
    # and mirror_cam must NOT run or poison brake_last
    ci.CS.es_brake_msg["AEB_Status"] = 8
    ci.CS.es_brake_msg["Brake_Pressure"] = 400
    ci.CS.es_brake_msg["Cruise_Brake_Active"] = 1
    ci.CC.brake_last = 0
    ci.CC.cruise_brake = 0
    ci.CC.frame = 20
    ci.apply(cc.as_reader(), structs.CarControlSP(), 200_000_000)
    assert ci.CC.stock_aeb
    ci.CS.es_brake_msg["AEB_Status"] = 0
    ci.CC.frame = 25
    ci.apply(cc.as_reader(), structs.CarControlSP(), 250_000_000)
    assert ci.CC.stock_aeb
    assert ci.CC.brake_last == 0  # mirror_cam did not overwrite cruise_brake with 400

    # Gas-tap timeout: staying at standstill for > GAS_TAP_MAX_FRAMES (200) stops tapping permanently without looping
    ci.CC.stock_aeb = False
    ci.CS.es_brake_msg["AEB_Status"] = 0
    ci.CS.es_brake_msg["Brake_Pressure"] = 200
    ci.CS.es_brake_msg["Cruise_Brake_Active"] = 1
    ci.CS.out.standstill = True
    ci.CS.out.vEgo = 0.0
    ci.CC.gas_tap_frames = 0
    ci.CC.leaving_hold = False
    for f in range(30, 245):
      ci.CC.frame = f
      _, sends_loop = ci.apply(cc.as_reader(), structs.CarControlSP(), f * 10_000_000)
      cam_parser.update([(f * 10_000_000, sends_loop)])
      if f >= 231:
        assert not ci.CC.leaving_hold
        assert cam_parser.vl["Throttle"]["Throttle_Pedal"] == 0

  def test_brake_lamp_immediate_on_hard_brake(self):
    fp = gen_empty_fingerprint()
    cp = CarInterface.get_params(CAR.SUBARU_IMPREZA_2020, fp, [], alpha_long=True, is_release=False, docs=False)
    cp_sp = CarInterface.get_params_sp(cp, CAR.SUBARU_IMPREZA_2020, fp, [], alpha_long=True, is_release_sp=False, docs=False)
    ci = CarInterface(cp, cp_sp)
    ci.update([])

    cc = structs.CarControl(enabled=True, latActive=True, longActive=True)
    cc.actuators.accel = -2.0
    cc.actuators.longControlState = LongControlState.pid
    ci.CS.out.vEgo = 20.0
    ci.CS.out.aEgo = 0.0
    # Must stay lit across 15 consecutive frames with lagged aEgo=0.0 (no strobing)
    for f in range(15):
      ci.CC.frame = f
      ci.apply(cc.as_reader(), structs.CarControlSP(), f * 10_000_000)
      assert ci.CC.cruise_brake >= 150
      assert ci.CC.brake_lamp, f"brake_lamp strobed off on frame {f}"

  def test_high_angle_cut_and_distance_bars(self):
    fp = gen_empty_fingerprint()
    cp = CarInterface.get_params(CAR.SUBARU_IMPREZA_2020, fp, [], alpha_long=True, is_release=False, docs=False)
    cp_sp = CarInterface.get_params_sp(cp, CAR.SUBARU_IMPREZA_2020, fp, [], alpha_long=True, is_release_sp=False, docs=False)
    ci = CarInterface(cp, cp_sp)
    packer = CANPacker(DBC[CAR.SUBARU_IMPREZA_2020]["pt"])
    ci.update([])

    # Hands-off at 90 deg VDC angle and 20 km/h triggers high_angle_cut -> steerFaultTemporary + highAngleCut
    msgs = [
      packer.make_can_msg("Brake_Pressure_L_R", 0, {"Steering_Angle": 90.0}),
      packer.make_can_msg("Brake_Pedal", 0, {"Speed": 20.0}),
      packer.make_can_msg("Steering_Torque", 0, {"Steer_Torque_Sensor": 0}),
      packer.make_can_msg("ES_DashStatus", 2, {"Cruise_Distance": 3}),
    ]
    cs, cs_sp = ci.update([(10_000_000, msgs)])
    assert cs.steerFaultTemporary and cs_sp.highAngleCut
    assert cs_sp.distanceBars == 3

    # Angle drops to 82 (still in hysteresis band >= 80) -> stays cut
    msgs = [
      packer.make_can_msg("Brake_Pressure_L_R", 0, {"Steering_Angle": 82.0}),
      packer.make_can_msg("Brake_Pedal", 0, {"Speed": 20.0}),
    ]
    cs, cs_sp = ci.update([(20_000_000, msgs)])
    assert cs.steerFaultTemporary and cs_sp.highAngleCut

    # Angle drops below 80 -> restores
    msgs = [
      packer.make_can_msg("Brake_Pressure_L_R", 0, {"Steering_Angle": 78.0}),
      packer.make_can_msg("Brake_Pedal", 0, {"Speed": 20.0}),
    ]
    cs, cs_sp = ci.update([(30_000_000, msgs)])
    assert not cs.steerFaultTemporary and not cs_sp.highAngleCut

    # Hands-on (>= 120) suppresses cut even at 95 deg
    msgs = [
      packer.make_can_msg("Brake_Pressure_L_R", 0, {"Steering_Angle": 95.0}),
      packer.make_can_msg("Brake_Pedal", 0, {"Speed": 20.0}),
      packer.make_can_msg("Steering_Torque", 0, {"Steer_Torque_Sensor": 130}),
    ]
    cs, cs_sp = ci.update([(40_000_000, msgs)])
    assert not cs.steerFaultTemporary and not cs_sp.highAngleCut


if __name__ == "__main__":
  unittest.main()
