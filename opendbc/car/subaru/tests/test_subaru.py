import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.values import CAR, DBC, SubaruFlags


class TestSubaruFingerprint(unittest.TestCase):
  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"


class TestSubaruGear(unittest.TestCase):
  PARK, REVERSE, NEUTRAL, DRIVE = 4, 3, 2, 121
  MANUAL_STEPS = [129 + 8 * step for step in range(1, 9)]

  def _gear_shifter(self, platform, raw_gear):
    CarInterface = interfaces[platform]
    fingerprints = dict.fromkeys(range(7), {})
    CP = CarInterface.get_params(platform, fingerprints, [], alpha_long=False, is_release=False, docs=False)
    CP_SP = CarInterface.get_params_sp(CP, platform, fingerprints, [], alpha_long=False, is_release_sp=False, docs=False)
    CI = CarInterface(CP, CP_SP)
    packer = CANPacker(DBC[platform][Bus.pt])
    CI.update([])
    addr, dat, bus = packer.make_can_msg("Transmission", 0, {"Gear": raw_gear})
    return CI.update([(0, [CanData(addr, dat, bus)])])[0].gearShifter

  def test_drive_and_manual_mode_are_drive(self):
    GearShifter = structs.CarState.GearShifter
    for platform in CAR:
      if interfaces[platform].get_non_essential_params(platform).flags & (SubaruFlags.PREGLOBAL | SubaruFlags.HYBRID):
        continue
      for raw in (self.DRIVE, *self.MANUAL_STEPS):
        with self.subTest(platform=platform, raw=raw):
          self.assertEqual(self._gear_shifter(platform, raw), GearShifter.drive)

  def test_other_gears_are_not_drive(self):
    GearShifter = structs.CarState.GearShifter
    for gear, raw in ((GearShifter.park, self.PARK), (GearShifter.reverse, self.REVERSE),
                      (GearShifter.neutral, self.NEUTRAL), (GearShifter.unknown, 0), (GearShifter.unknown, 200)):
      with self.subTest(gear=gear, raw=raw):
        self.assertEqual(self._gear_shifter(CAR.SUBARU_OUTBACK, raw), gear)
