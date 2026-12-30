import random
import re
import unittest

from opendbc.can import CANPacker
from opendbc.car import DT_CTRL, gen_empty_fingerprint
from opendbc.car.structs import CarParams
from opendbc.car.volkswagen.carcontroller import HCAMitigation
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.values import CAR, CarControllerParams as CCP, VolkswagenFlags, WMI, match_fw_to_car_fuzzy
from opendbc.car.volkswagen.fingerprints import FW_VERSIONS

Ecu = CarParams.Ecu

CHASSIS_CODE_PATTERN = re.compile('[A-Z0-9]{2}')
# TODO: determine the unknown groups
SPARE_PART_FW_PATTERN = re.compile(b'\xf1\x87(?P<gateway>[0-9][0-9A-Z]{2})(?P<unknown>[0-9][0-9A-Z][0-9])(?P<unknown2>[0-9A-Z]{2}[0-9])([A-Z0-9]| )')


class TestVolkswagenHCAMitigation(unittest.TestCase):
  STUCK_TORQUE_FRAMES = round(CCP.STEER_TIME_STUCK_TORQUE / (DT_CTRL * CCP.STEER_STEP))

  def test_same_torque_mitigation(self):
    """Same-torque nudge fires at the threshold, in the correct direction, and resets cleanly."""
    hca_mitigation = HCAMitigation(CCP)

    for actuator_value in (-CCP.STEER_MAX, -1, 0, 1, CCP.STEER_MAX):
      hca_mitigation.update(0, 0)  # Reset mitigation state
      for frame in range(self.STUCK_TORQUE_FRAMES + 2):
        should_nudge = actuator_value != 0 and frame == self.STUCK_TORQUE_FRAMES
        expected_torque = actuator_value - (1, -1)[actuator_value < 0] if should_nudge else actuator_value
        assert hca_mitigation.update(actuator_value, actuator_value) == expected_torque, f"{frame=}"

class TestVolkswagenMlbNoAcc(unittest.TestCase):
  PT_MSGS = ("ESP_03", "ESP_01", "ESP_05", "Motor_03", "LWI_01", "LH_EPS_03", "Kombi_01", "BCM", "Airbag_01", "LS_01", "SWA_01")
  ALT_MSGS = ("TSK_04", "Getriebe_03", "Gateway_05")

  def _run(self, acc, missing=(), cruise_status=1):
    """Simulate two seconds of traffic, return CarParams and the last CarState"""
    packer = CANPacker("vw_mlb")
    msgs = [(m, 0) for m in self.PT_MSGS] + [(m, 1) for m in self.ALT_MSGS] + ([("ACC_02", 2), ("ACC_05", 2)] if acc else [])
    msgs += [("SWA_01", 2)]
    msgs = [m for m in msgs if m[0] not in missing]
    values = {"TSK_04": {"TSK_Status_GRA_ACC_02": cruise_status}, "ACC_02": {"ACC_Wunschgeschw_02": 100}}

    fingerprint = gen_empty_fingerprint()
    for name, bus in msgs:
      addr, dat, _ = packer.make_can_msg(name, bus, {})
      fingerprint[bus][addr] = len(dat)

    CP = CarInterface.get_params(CAR.AUDI_Q5_MK1, fingerprint, [], False, False, False)
    CI = CarInterface(CP)
    CS = None
    for frame in range(200):
      nanos = (frame + 1) * 10_000_000
      CS = CI.update([(nanos, [packer.make_can_msg(n, bus, values.get(n, {})) for n, bus in msgs])])
    return CP, CS

  def test_with_acc(self):
    CP, CS = self._run(acc=True)
    assert not CP.flags & VolkswagenFlags.NO_ACC
    assert CS.canValid
    self.assertAlmostEqual(CS.cruiseState.speed * 3.6, 100, delta=0.4)

  def test_without_acc(self):
    for status in range(4):
      with self.subTest(status=status):
        CP, CS = self._run(acc=False, cruise_status=status)
        assert CP.flags & VolkswagenFlags.NO_ACC
        assert CP.dashcamOnly
        assert CS.canValid
        assert CS.cruiseState.speed == 0
        assert CS.cruiseState.enabled == (status in (1, 2))

  def test_missing_message_still_invalid(self):
    for name in ("TSK_04", "LS_01", "LH_EPS_03", "Motor_03"):
      with self.subTest(name=name):
        assert not self._run(acc=False, missing=(name,))[1].canValid


class TestVolkswagenPlatformConfigs(unittest.TestCase):
  def test_spare_part_fw_pattern(self):
    # Relied on for determining if a FW is likely VW
    for platform, ecus in FW_VERSIONS.items():
      with self.subTest(platform=platform.value):
        for fws in ecus.values():
          for fw in fws:
            assert SPARE_PART_FW_PATTERN.match(fw) is not None, f"Bad FW: {fw}"

  def test_chassis_codes(self):
    for platform in CAR:
      with self.subTest(platform=platform.value):
        assert len(platform.config.wmis) > 0, "WMIs not set"
        assert len(platform.config.chassis_codes) > 0, "Chassis codes not set"
        assert all(CHASSIS_CODE_PATTERN.match(cc) for cc in
                   platform.config.chassis_codes), "Bad chassis codes"

        # No two platforms should share chassis codes
        for comp in CAR:
          if platform == comp:
            continue
          assert set() == platform.config.chassis_codes & comp.config.chassis_codes, \
                           f"Shared chassis codes: {comp}"

  def test_custom_fuzzy_fingerprinting(self):
    all_radar_fw = list({fw for ecus in FW_VERSIONS.values() for fw in ecus[Ecu.fwdRadar, 0x757, None]})

    for platform in CAR:
      with self.subTest(platform=platform.name):
        for wmi in WMI:
          for chassis_code in platform.config.chassis_codes | {"00"}:
            vin = ["0"] * 17
            vin[0:3] = wmi
            vin[6:8] = chassis_code
            vin = "".join(vin)

            # Check a few FW cases - expected, unexpected
            for radar_fw in random.sample(all_radar_fw, 5) + [b'\xf1\x875Q0907572G \xf1\x890571', b'\xf1\x877H9907572AA\xf1\x890396']:
              should_match = ((wmi in platform.config.wmis and chassis_code in platform.config.chassis_codes) and
                              radar_fw in all_radar_fw)

              live_fws = {(0x757, None): {radar_fw}}
              matches = match_fw_to_car_fuzzy(live_fws, vin, FW_VERSIONS)

              expected_matches = {platform} if should_match else set()
              assert expected_matches == matches, "Bad match"
