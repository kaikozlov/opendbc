import unittest

from Crypto.Cipher import AES
from Crypto.Hash import CMAC

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, structs
from opendbc.car.secoc import add_mac, build_sync_mac
from opendbc.car.structs import CarParams
from opendbc.car.fw_versions import build_fw_dict
from opendbc.car.toyota.fingerprints import FW_VERSIONS
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.radar_interface import TSS3_DIST_INVALID, TSS3_GEOMETRY_MSGS, TSS3_SLOTS, RadarInterface
from opendbc.car.toyota.values import CAR, DBC, ToyotaFlags, FW_QUERY_CONFIG, \
                                      PLATFORM_CODE_ECUS, FUZZY_EXCLUDED_PLATFORMS, TSS3_CHASSIS_BUS, TSS3_SOURCE_BUS, \
                                      get_platform_codes, match_fw_to_car_fuzzy
from opendbc.testing import fuzzy_test

Ecu = CarParams.Ecu


def check_fw_version(fw_version: bytes) -> bool:
  # TODO: just use the FW patterns, need to support all chunks
  return b'?' not in fw_version and b'!' not in fw_version


def cars_with(flags):
  return {c for c in CAR if c.config.flags & flags}


TSS3_PLATFORMS = sorted(cars_with(ToyotaFlags.TSS3))
TSS3_PT_DBC = "toyota_tss3_pt_generated"
TSS3_RADAR_DBC = "toyota_tss3_radar_generated"
MS = 1_000_000

TSS3_EPS_STATUS = bytes.fromhex("000000ffc400201b00ffc0ff9e00003f22000000ff9e007000000000b96152f6")
TSS3_STOCK_08A = bytes.fromhex("0000000880002d47fe462afe467fff007fffff35c000100064003c005db7797f")


class TestToyotaInterfaces(unittest.TestCase):
  def test_car_flags(self):
    # Angle and radar-ACC cars are always TSS2 cars
    assert not (cars_with(ToyotaFlags.ANGLE_CONTROL | ToyotaFlags.RADAR_ACC) - cars_with(ToyotaFlags.TSS2))

  def test_lta_platforms(self):
    # At this time, only RAV4 2023 is expected to use LTA/angle control
    assert cars_with(ToyotaFlags.ANGLE_CONTROL) == {CAR.TOYOTA_RAV4_TSS2_2023}

  def test_tss2_dbc(self):
    # We make some assumptions about TSS2 platforms,
    # like looking up certain signals only in this DBC
    for car_model in CAR:
      if car_model.config.flags & ToyotaFlags.TSS2 and not (car_model.config.flags & ToyotaFlags.SECOC):
        assert DBC[car_model][Bus.pt] == "toyota_nodsu_pt_generated"

  def test_tss3_dbc(self):
    # TSS3 has its own CarState, CarController, and radar paths, which only read the TSS3 DBCs
    for car_model in TSS3_PLATFORMS:
      with self.subTest(car_model=car_model.value):
        assert DBC[car_model] == {Bus.pt: TSS3_PT_DBC, Bus.radar: TSS3_RADAR_DBC}
        assert not car_model.config.flags & (ToyotaFlags.TSS2 | ToyotaFlags.SECOC | ToyotaFlags.NO_DSU)

  def test_checksum_truncated_frame(self):
    # a frame ending before the bytes the CHECKSUM covers must be rejected, not raise
    parser = CANParser(TSS3_PT_DBC, [("EPS_STATUS", float("nan"))], TSS3_CHASSIS_BUS)
    self.assertEqual(parser.update([(0, [(0x030, TSS3_EPS_STATUS[:6], TSS3_CHASSIS_BUS)])]), set())
    self.assertEqual(parser.update([(0, [(0x030, TSS3_EPS_STATUS, TSS3_CHASSIS_BUS)])]), {0x030})

  def test_essential_ecus(self):
    # Asserts standard ECUs exist for each platform
    common_ecus = {Ecu.fwdRadar, Ecu.fwdCamera}
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        present_ecus = {ecu[0] for ecu in ecus}
        missing_ecus = common_ecus - present_ecus
        assert len(missing_ecus) == 0

        # Some exceptions for other common ECUs
        if car_model not in (CAR.TOYOTA_ALPHARD_TSS2,):
          assert Ecu.abs in present_ecus

        if car_model not in (CAR.TOYOTA_MIRAI,):
          assert Ecu.engine in present_ecus

        if car_model not in (CAR.TOYOTA_PRIUS_V, CAR.LEXUS_CTH):
          assert Ecu.eps in present_ecus


class TestToyotaFingerprint(unittest.TestCase):
  def test_non_essential_ecus(self):
    # Ensures only the cars that have multiple engine ECUs are in the engine non-essential ECU list
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        engine_ecus = {ecu for ecu in ecus if ecu[0] == Ecu.engine}
        assert (len(engine_ecus) > 1) == (car_model in FW_QUERY_CONFIG.non_essential_ecus[Ecu.engine]), \
          f"Car model unexpectedly {'not ' if len(engine_ecus) > 1 else ''}in non-essential list"

  def test_valid_fw_versions(self):
    # Asserts all FW versions are valid
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        for fws in ecus.values():
          for fw in fws:
            assert check_fw_version(fw), fw

  # Tests for part numbers, platform codes, and sub-versions which Toyota will use to fuzzy
  # fingerprint in the absence of full FW matches:
  @fuzzy_test(max_examples=100)
  def test_platform_codes_fuzzy_fw(self, fuzzy):
    get_platform_codes(fuzzy.list(fuzzy.binary))

  def test_platform_code_ecus_available(self):
    # Asserts ECU keys essential for fuzzy fingerprinting are available on all platforms
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        for platform_code_ecu in PLATFORM_CODE_ECUS:
          if platform_code_ecu == Ecu.eps and car_model in (CAR.TOYOTA_PRIUS_V, CAR.LEXUS_CTH,):
            continue
          if platform_code_ecu == Ecu.abs and car_model in (CAR.TOYOTA_ALPHARD_TSS2,):
            continue
          assert platform_code_ecu in [e[0] for e in ecus]

  def test_fw_format(self):
    # Asserts:
    # - every supported ECU FW version returns one platform code
    # - every supported ECU FW version has a part number
    # - expected parsing of ECU sub-versions

    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        for ecu, fws in ecus.items():
          if ecu[0] not in PLATFORM_CODE_ECUS:
            continue

          codes = dict()
          for fw in fws:
            result = get_platform_codes([fw])
            # Check only one platform code and sub-version
            assert 1 == len(result), f"Unable to parse FW: {fw}"
            assert 1 == len(list(result.values())[0]), f"Unable to parse FW: {fw}"
            codes |= result

          # Toyota places the ECU part number in their FW versions, assert all parsable
          # Note that there is only one unique part number per ECU across the fleet, so this
          # is not important for identification, just a sanity check.
          assert all(code.count(b"-") > 1 for code in codes), f"FW does not have part number: {fw} {codes}"

  def test_platform_codes_spot_check(self):
    # Asserts basic platform code parsing behavior for a few cases
    results = get_platform_codes([
      b"F152607140\x00\x00\x00\x00\x00\x00",
      b"F152607171\x00\x00\x00\x00\x00\x00",
      b"F152607110\x00\x00\x00\x00\x00\x00",
      b"F152607180\x00\x00\x00\x00\x00\x00",
    ])
    assert results == {b"F1526-07-1": {b"10", b"40", b"71", b"80"}}

    results = get_platform_codes([
      b"\x028646F4104100\x00\x00\x00\x008646G5301200\x00\x00\x00\x00",
      b"\x028646F4104100\x00\x00\x00\x008646G3304000\x00\x00\x00\x00",
    ])
    assert results == {b"8646F-41-04": {b"100"}}

    # Short version has no part number
    results = get_platform_codes([
      b"\x0235870000\x00\x00\x00\x00\x00\x00\x00\x00A0202000\x00\x00\x00\x00\x00\x00\x00\x00",
      b"\x0235883000\x00\x00\x00\x00\x00\x00\x00\x00A0202000\x00\x00\x00\x00\x00\x00\x00\x00",
    ])
    assert results == {b"58-70": {b"000"}, b"58-83": {b"000"}}

    results = get_platform_codes([
      b"F152607110\x00\x00\x00\x00\x00\x00",
      b"F152607140\x00\x00\x00\x00\x00\x00",
      b"\x028646F4104100\x00\x00\x00\x008646G5301200\x00\x00\x00\x00",
      b"\x0235879000\x00\x00\x00\x00\x00\x00\x00\x00A4701000\x00\x00\x00\x00\x00\x00\x00\x00",
    ])
    assert results == {b"F1526-07-1": {b"10", b"40"}, b"8646F-41-04": {b"100"}, b"58-79": {b"000"}}

  def test_fuzzy_excluded_platforms(self):
    # Asserts a list of platforms that will not fuzzy fingerprint with platform codes due to them being shared.
    platforms_with_shared_codes = set()
    for platform, fw_by_addr in FW_VERSIONS.items():
      car_fw = []
      for ecu, fw_versions in fw_by_addr.items():
        ecu_name, addr, sub_addr = ecu
        for fw in fw_versions:
          car_fw.append(CarParams.CarFw(ecu=ecu_name, fwVersion=fw, address=addr,
                                        subAddress=0 if sub_addr is None else sub_addr))

      CP = CarParams(carFw=car_fw)
      matches = match_fw_to_car_fuzzy(build_fw_dict(CP.carFw), CP.carVin, FW_VERSIONS)
      if len(matches) == 1:
        assert list(matches)[0] == platform
      else:
        # If a platform has multiple matches, add it and its matches
        platforms_with_shared_codes |= {str(platform), *matches}

    assert platforms_with_shared_codes == FUZZY_EXCLUDED_PLATFORMS, (len(platforms_with_shared_codes), len(FW_VERSIONS))


class TestToyotaTSS3SecOc(unittest.TestCase):
  KEY = bytes(range(16))
  TRIP = 533

  def setUp(self):
    self.packer = CANPacker(TSS3_PT_DBC)
    self.set_interface(alpha_long=True)

  def set_interface(self, alpha_long):
    CP = CarInterface.get_params(CAR.TOYOTA_CAMRY_TSS3, {bus: {} for bus in range(8)}, [], alpha_long, False, False)
    self.CI = CarInterface(CP)
    self.CI.CS.secoc_key = self.CI.CC.secoc_key = self.KEY
    self.t = 1_000 * MS
    self.step(enabled=False)  # the parsers subscribe to messages on the first read

  def sync_msg(self, reset, mac=None):
    mac = build_sync_mac(self.KEY, self.TRIP, reset) if mac is None else mac
    return self.packer.make_can_msg("SECOC_SYNCHRONIZATION", TSS3_CHASSIS_BUS, {"TRIP_CNT": self.TRIP, "RESET_CNT": reset, "AUTHENTICATOR": mac})

  def step(self, msgs=(), enabled=True):
    """Returns CarState and the CONTROL_REQUEST sent, if any."""
    CS = self.CI.update([(self.t, list(msgs))])
    CC = structs.CarControl()
    CC.enabled = CC.latActive = CC.longActive = enabled
    _, sends = self.CI.apply(CC.as_reader(), self.t)
    self.t += 10 * MS
    requests = [dat for addr, dat, bus in sends if addr == 0x08A and bus == TSS3_CHASSIS_BUS]
    assert len(requests) <= 1
    return CS, requests[0] if requests else None

  def assert_signed(self, request, reset, message_counter):
    self.assertEqual(request, add_mac(self.KEY, self.TRIP, reset, message_counter, (0x08A, request, 0))[1])

  def test_control_request_mac(self):
    # authenticated data of a CONTROL_REQUEST sent by a 2026 Camry, whose MAC was reproduced with the car's key
    data = bytes.fromhex("008a0000000080000012ffae00ffae7fff007fff004000000000000035000215013110c4")
    mac = CMAC.new(self.KEY, data, ciphermod=AES).hexdigest()[:7]
    signed = add_mac(self.KEY, self.TRIP, 4881, 12, (0x08A, data[2:30] + bytes(4), 0))
    self.assertEqual(signed, (0x08A, data[2:30] + bytes.fromhex("1" + mac), 0))

  def test_wrong_key(self):
    ready = self.packer.make_can_msg("READY_STATUS", TSS3_CHASSIS_BUS, {"READY_STATUS": 1})
    self.assertTrue(self.step([ready], enabled=False)[0].carNotReady)
    self.assertFalse(self.step([self.sync_msg(1)], enabled=False)[0].carNotReady)
    self.assertTrue(self.step([self.sync_msg(2, mac=0)], enabled=False)[0].carNotReady)

  def test_message_counter(self):
    frc = (0x08A, TSS3_STOCK_08A, TSS3_SOURCE_BUS)
    self.assertIsNone(self.step([self.sync_msg(7)], enabled=False)[1])
    for _ in range(5):
      self.assertIsNone(self.step([frc], enabled=False)[1])

    # continue from the FRC's counter, and count up from 1 after each reset
    self.assert_signed(self.step()[1], 7, 6)
    self.assert_signed(self.step([frc])[1], 7, 7)
    self.assert_signed(self.step([self.sync_msg(8)])[1], 8, 1)
    self.assert_signed(self.step([self.sync_msg(8)])[1], 8, 2)

  def test_frc_pcs_request(self):
    parser = CANParser(TSS3_PT_DBC, [("CONTROL_REQUEST", float("nan"))], TSS3_SOURCE_BUS)
    parser.update([(0, [(0x08A, TSS3_STOCK_08A, TSS3_SOURCE_BUS)])])
    pcs = self.packer.make_can_msg("CONTROL_REQUEST", TSS3_SOURCE_BUS, parser.vl["CONTROL_REQUEST"] | {"PCS_BRAKE_REQUEST": 1})
    self.step([self.sync_msg(7)])
    self.assertIsNone(self.step([pcs])[1])
    self.assertIsNone(self.step()[1])

    # lateral starts one request after taking over from the FRC
    self.assertEqual([self.step([(0x08A, TSS3_STOCK_08A, TSS3_SOURCE_BUS)])[1][21] & 0x3F for _ in range(2)], [0, 11])

  def test_stock_longitudinal_only_replaces_lateral_fields_and_sequence(self):
    self.set_interface(alpha_long=False)
    request = self.step([self.sync_msg(7), (0x08A, TSS3_STOCK_08A, TSS3_SOURCE_BUS)])[1]
    for i in range(28):
      mask = {18: 0, 19: 0, 24: 0, 25: 0, 21: 0xC0, 26: 0xC0}.get(i, 0xFF)  # as panda checks it
      self.assertEqual(request[i] & mask, TSS3_STOCK_08A[i] & mask, i)


class TestToyotaTSS3RadarInterface(unittest.TestCase):
  BUS = 1
  EMPTY = {'dist': TSS3_DIST_INVALID, 'lat': 0, 'vrel': 0, 'state': 0, 'new': 0, 'ended': 0}
  TRACK = {'dist': 20, 'lat': 1, 'vrel': -1, 'state': 2}

  def setUp(self):
    CP = CarInterface.get_non_essential_params(CAR.TOYOTA_CAMRY_TSS3)
    CP.radarUnavailable = False
    self.ri = RadarInterface(CP)
    self.packer = CANPacker(TSS3_RADAR_DBC)
    self.t = 1_000 * MS

  def _bank_msg(self, kind, bank, objects=None):
    vals = {}
    for slot in range(TSS3_SLOTS):
      obj = self.EMPTY | (objects or {}).get(bank * TSS3_SLOTS + slot, {})
      if kind == 'OBJECT_GEOMETRY':
        vals |= {f'DIST_{slot}': obj['dist'], f'LAT_{slot}': obj['lat']}
      else:
        vals |= {f'VREL_{slot}': obj['vrel'], f'TRACK_STATE_{slot}': obj['state'],
                 f'NEW_TRACK_{slot}': obj['new'], f'TRACK_ENDED_{slot}': obj['ended']}
    return self.packer.make_can_msg(f'{kind}_{bank}', self.BUS, vals)

  def cycle(self, objects=None):
    return [self._bank_msg(kind, bank, objects)
            for bank in range(len(TSS3_GEOMETRY_MSGS)) for kind in ('OBJECT_GEOMETRY', 'OBJECT_MOTION')]

  def send(self, msgs):
    rr = self.ri.update([(self.t, list(msgs))])
    self.t += 50 * MS
    return rr

  def track_ids(self, objects=None):
    return [pt.trackId for pt in self.send(self.cycle(objects)).points]

  def test_track_lifecycle_and_missed_frames(self):
    first = self.track_ids({0: self.TRACK | {'new': 1}})
    self.assertEqual(self.track_ids({0: self.TRACK}), first)
    replaced = self.track_ids({0: self.TRACK | {'new': 1, 'ended': 1}})
    self.assertNotEqual(replaced, first)
    self.assertEqual(self.track_ids({0: self.TRACK | {'ended': 1}}), [])

    # a missed geometry frame keeps existing state unless a lifecycle flag invalidates it
    first = self.track_ids({0: self.TRACK | {'new': 1}})
    rr = self.send(self.cycle({0: self.TRACK | {'vrel': -5}})[1:])
    self.assertEqual([(p.trackId, p.dRel, p.vRel) for p in rr.points], [(first[0], 20, -1)])
    rr = self.send(self.cycle({0: self.TRACK | {'ended': 1}})[1:])
    self.assertEqual(len(rr.points), 0)
    self.assertNotEqual(self.track_ids({0: self.TRACK}), first)

  def test_batched_track_lifecycle(self):
    for event in ({'new': 1, 'ended': 1}, {'ended': 1}):
      for same_packet in (False, True):
        with self.subTest(event=event, same_packet=same_packet):
          first, = self.track_ids({0: self.TRACK | {'new': 1}})
          transition = self.cycle({0: self.TRACK | event | {'dist': 45}})
          following = self.cycle({0: self.TRACK | {'dist': 44}})
          packets = [(self.t, transition + following)] if same_packet else [(self.t, transition), (self.t + 50 * MS, following)]
          rr = self.ri.update(packets)
          self.t += 100 * MS
          self.assertFalse(rr.errors.canError)
          self.assertEqual([(p.trackId, p.dRel) for p in rr.points], [(first + 1, 44)])
