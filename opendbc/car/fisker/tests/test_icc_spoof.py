"""
Tests for the ICC 0x52A spoof. We don't know ICC 0x52A's E2E DataID, but the
CheckSum is CRC-8 J1850 with init=0/xorout=0 over ([DataID] || payload[1:8]),
which is LINEAR over GF(2). fisker_icc_checksum_delta exploits that linearity
to compute the new checksum from just the byte-diff, without ever needing the
DataID. These tests pin that mathematical property, then check that
create_icc_spoof_0x52a end-to-end preserves every other byte and flips
ICCACCFuncTyp to 2.
"""

import unittest
from typing import Any
from unittest.mock import patch

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.fisker import fiskercan
from opendbc.car.fisker.fiskercan import (
  FiskerCAN,
  _crc8_j1850,
  fisker_icc_checksum_delta,
)
from opendbc.car.fisker.interface import CarInterface
from opendbc.car.fisker.values import (CANBUS, CAR, DBC, ICC_0x52A_OVERRIDES, SPOOF_ADOPT_TIMEOUT_FRAMES, SPOOF_RETRY_FRAMES,
                                        TAKEOVER_HOLD_FRAMES, TAKEOVER_STEADY_FRAMES)
from opendbc.sunnypilot.car.fisker.values_ext import FiskerFlagsSP
from opendbc.testing import parameterized


# Exhaustively sanity-check the XOR-linearity: for a range of hypothetical
# DataIDs and payloads, verify that (orig_crc XOR delta) equals the CRC
# recomputed from scratch after the same mutation.
def _icc_signal_defaults():
  """Return a dict with every ICC_0x52A signal set to 0 (matches
  fisker.carstate.ICC_0x52A_SIGNALS)."""
  return {
    "ICC_0x52ACheckSum": 0,
    "ICC_0x52AAliveCounter": 0,
    "ICC_FACMDynmcSenstvty": 0,
    "ICCUsrProfTiGapSet": 0,
    "ICC_LKASetting": 0,
    "ICC_FACMSetting": 0,
    "ICC_AEBSensitivity": 0,
    "ICC_BACMSetting": 0,
    "ICC_BACMSensitivity": 0,
    "ICC_AEBJerkSetReq": 0,
    "ICCActvStyGlblSetting": 0,
    "ICC_TSRSetting": 0,
    "ICC_ESASetting": 0,
    "ICCELKASteeringInterventionSet": 0,
    "ICCLaneTrajectorySetting": 0,
    "ICCACCSwt": 0,
    "ICCACCAutoSpdSts": 0,
    "ICCACCSpdStepSize": 0,
    "ICCACCFuncTyp": 0,
    "ICCACCSpdLimOffs": 0,
    "ICCACCSpdLimOffsTyp": 0,
    "ICCACCTerrainSetting": 0,
    "ICC_0x52A_Rsv49": 0,
    "ICCACCTiGapCfm": 0,
    "ICCISASetting": 0,
    "ICC_0x52A_Rsv55": 0,
    "ICC_FCTASensitivity": 0,
    "ICCISAWarnStopReq": 0,
    "ICC_TLRSetting": 0,
    "ICC_FCTA_Setting": 0,
  }


def _make_fcan():
  packer = CANPacker(DBC[CAR.FISKER_OCEAN][Bus.pt])
  return FiskerCAN(CP=None, packer=packer), packer


def _cartesian(*sets):
  """Every combination of the parameter sets, flattened into one tuple each."""
  combos = [()]
  for values in sets:
    combos = [c + (v if isinstance(v, tuple) else (v,)) for c in combos for v in values]
  return combos


class TestIccSpoof(unittest.TestCase):
  @parameterized('new_b4_top3, orig_payload, data_id', _cartesian(
    [0, 1, 2, 3, 5, 7],
    [bytes.fromhex("00000000000000"), bytes.fromhex("FFFFFFFFFFFFFF"),
     bytes.fromhex("123456789ABCDE"), bytes.fromhex("DEADBEEFCAFE01")],
    [0, 1, 16, 42, 128, 195, 255],
  ))
  def test_icc_checksum_delta_matches_from_scratch(self, data_id, orig_payload, new_b4_top3):
    # `orig_payload` is 7 bytes: what would sit at frame bytes [1..8).
    # frame byte 4 == orig_payload[3].
    b4_orig = orig_payload[3]
    b4_new = (b4_orig & 0x1F) | ((new_b4_top3 & 0x7) << 5)

    orig_crc = _crc8_j1850(bytes([data_id]) + orig_payload)

    new_payload = bytearray(orig_payload)
    new_payload[3] = b4_new
    scratch_crc = _crc8_j1850(bytes([data_id]) + bytes(new_payload))

    diff = bytearray(8)
    diff[4] = b4_orig ^ b4_new
    delta = fisker_icc_checksum_delta(bytes(diff))
    delta_crc = orig_crc ^ delta

    assert delta_crc == scratch_crc, (
      f"linearity broke: data_id={data_id:02X} b4 {b4_orig:02X}->{b4_new:02X} " +
      f"scratch={scratch_crc:02X} via_delta={delta_crc:02X}"
    )

  def test_spoof_byte4_is_fully_overridden_and_routes_to_cam_bus(self):
    """Byte 4 overrides ALL five ACC-related fields, not just ICCACCFuncTyp:
         ICCLaneTrajectorySetting(1) | ICCACCSwt(1) | ICCACCAutoSpdSts(1)
         | ICCACCSpdStepSize(1) | ICCACCFuncTyp(2)
       Nothing from OEM's byte 4 is preserved — the goal is to flip ACC on at the
       ADAS module, which requires ICCACCSwt=1 (not just the type field)."""
    fcan, _ = _make_fcan()
    addr, data, bus = fcan.create_icc_spoof_0x52a(_icc_signal_defaults())
    assert addr == 0x52A
    assert bus == CANBUS.cam
    # Expected packed byte 4 with ICCACCAutoSpdSts=1 (default):
    #   bits 39..37 ICCACCFuncTyp           = 2 << 5 = 0x40
    #   bit 36      ICCACCSpdStepSize       = 1 << 4 = 0x10
    #   bit 35      ICCACCAutoSpdSts        = 1 << 3 = 0x08
    #   bits 34..33 ICCACCSwt               = 1 << 1 = 0x02
    #   bit 32      ICCLaneTrajectorySetting = 1    = 0x01
    assert data[4] == 0x5B

  def test_spoof_byte4_with_acc_auto_speed_off(self):
    """Toggling off the sunnypilot FiskerACCAutoSpeed param drops bit 35
    (ICCACCAutoSpdSts) only. The remaining ACC-enable bits stay 1 so ACC itself
    still engages."""
    fcan, _ = _make_fcan()
    _, data, _ = fcan.create_icc_spoof_0x52a(_icc_signal_defaults(), acc_auto_speed=False)
    # 0x5B minus bit 35 (0x08) = 0x53
    assert data[4] == 0x53
    # ICCACCSwt (bits 34..33) still 1 — ACC master switch untouched by the toggle.
    assert (data[4] >> 1) & 0x3 == 1
    # ICCACCFuncTyp (bits 39..37) still 2.
    assert (data[4] >> 5) & 0x7 == 2

  def test_spoof_byte6_terrain_setting_off_forces_bit_clear(self):
    """terrain_setting=False forces byte-6 bit 0 to 0 (ICCACCTerrainSetting Off)
    regardless of what OEM sent. The toggle has enable/disable semantics, not
    passthrough — the point is to let the user override OEM's choice."""
    fcan, _ = _make_fcan()
    for oem_terrain in (0, 1):
      vals = _icc_signal_defaults()
      vals["ICCACCTerrainSetting"] = oem_terrain
      _, data, _ = fcan.create_icc_spoof_0x52a(vals, terrain_setting=False)
      assert data[6] & 0x01 == 0, f"with OEM terrain={oem_terrain}, got byte6=0x{data[6]:02X}"

  def test_spoof_byte6_terrain_setting_on_forces_bit(self):
    """terrain_setting=True forces byte-6 bit 0 to 1 regardless of what OEM sent."""
    fcan, _ = _make_fcan()
    for oem_terrain in (0, 1):
      vals = _icc_signal_defaults()
      vals["ICCACCTerrainSetting"] = oem_terrain
      _, data, _ = fcan.create_icc_spoof_0x52a(vals, terrain_setting=True)
      assert data[6] & 0x01 == 1, f"with OEM terrain={oem_terrain}, got byte6=0x{data[6]:02X}"

  def test_spoof_byte6_preserves_other_fields_regardless_of_terrain(self):
    """Flipping the terrain bit must NOT disturb TiGapCfm/ISASetting/reserved."""
    fcan, _ = _make_fcan()
    vals = _icc_signal_defaults()
    vals.update({
      "ICCACCTerrainSetting": 0,       # OEM says Off; we'll force On
      "ICCACCTiGapCfm": 2,             # bits 51..50
      "ICCISASetting": 5,              # bits 54..52
      "ICC_0x52A_Rsv49": 1,
      "ICC_0x52A_Rsv55": 1,
    })
    _, data, _ = fcan.create_icc_spoof_0x52a(vals, terrain_setting=True)
    # byte 6 top 7 bits should match what the OEM pack would have produced.
    _, oem, _ = _make_fcan()[1].make_can_msg("ICC_0x52A", CANBUS.pt, vals)
    assert data[6] & 0xFE == oem[6] & 0xFE
    assert data[6] & 0x01 == 1

  def test_eps_spoof_byte6_forces_available_and_routes_to_cam_bus(self):
    """EPS_0x1C2 spoof forces AdasLatCtrlSts to 1 (Available) in byte 6 bits 1..0,
    preserves every other bit of byte 6 (StsVld + high bits), and sends on bus 2."""
    fcan, _ = _make_fcan()
    from opendbc.car.fisker.carstate import EPS_0x1C2_SIGNALS
    vals: dict[str, float] = {k: 0 for k in EPS_0x1C2_SIGNALS}
    vals["EPS_AdasLatCtrlSts"] = 2       # Active (what EPS reports under our control)
    vals["EPS_AdasLatCtrlStsVld"] = 1    # Valid (OEM baseline)
    addr, data, bus = fcan.create_eps_spoof_0x1c2(vals)
    assert addr == 0x1C2
    assert bus == CANBUS.cam
    # Low 2 bits of byte 6 now say Available (01); bits 3..2 (StsVld) stayed at 01.
    assert (data[6] & 0x03) == 0x01
    assert ((data[6] >> 2) & 0x03) == 0x01

  def test_eps_spoof_checksum_valid_under_verified_algorithm(self):
    """With the EPS_0x1C2 algorithm now pinned (CRC-8 J1850, data_id=0x90), spoofing
    byte 6 and patching byte 0 via the XOR-delta trick must produce a frame that
    passes fisker_plain_checksum. Verifies both the delta logic AND that our
    override of byte 6 doesn't accidentally disturb the checksum invariant.

    The XOR delta trick is `new_chk = old_chk XOR crc(delta_payload)`, so the input
    frame MUST have a valid old_chk for the output to also be valid — in the live
    path that's always true because the input is a real EPS frame off the bus. We
    mimic that here by first computing the valid checksum for the input values and
    stuffing it into EPS_1C2_CheckSum before calling the spoof."""
    from opendbc.car.fisker.carstate import EPS_0x1C2_SIGNALS
    from opendbc.car.fisker.fiskercan import fisker_plain_checksum
    fcan, packer = _make_fcan()
    vals: dict[str, float] = {k: 0 for k in EPS_0x1C2_SIGNALS}
    vals["EPS_SteerWhlAgSig"] = 500.0      # non-zero angle
    vals["EPS_1C2_AliveCounter"] = 7
    vals["EPS_AdasLatCtrlSts"] = 2
    vals["EPS_AdasLatCtrlStsVld"] = 1
    vals["EPS_AsscMotCrtTq"] = 3.5
    # Seed a VALID checksum for the input so the spoof's XOR delta has something
    # correct to transform.
    vals["EPS_1C2_CheckSum"] = 0
    _, zeroed, _ = packer.make_can_msg("EPS_0x1C2", CANBUS.pt, vals)
    vals["EPS_1C2_CheckSum"] = fisker_plain_checksum(0x1C2, zeroed)
    # Now spoof and verify the output is still checksum-valid.
    _, spoofed, _ = fcan.create_eps_spoof_0x1c2(vals)
    expected = fisker_plain_checksum(0x1C2, bytes([0]) + spoofed[1:])
    assert spoofed[0] == expected, f"spoofed byte0=0x{spoofed[0]:02X} expected=0x{expected:02X}"

  def test_spoof_two_byte_overrides_fix_checksum_once(self):
    """When both byte 4 and byte 6 differ, the XOR delta must account for both so
    the resulting checksum is still valid under any hypothetical DataID."""
    fcan, packer = _make_fcan()
    vals = _icc_signal_defaults()
    vals.update({
      "ICCACCFuncTyp": 7,            # byte 4 differs from 0x5B / 0x53
      "ICCACCTerrainSetting": 0,     # byte 6 bit 0 differs if we flip it on
      "ICCISASetting": 4,            # extra byte-6 content to prove it's preserved
    })
    for hypothetical_data_id in (0x00, 0x7F, 0xF5, 0xFF):
      vals["ICC_0x52ACheckSum"] = 0
      _, zeroed, _ = packer.make_can_msg("ICC_0x52A", CANBUS.pt, vals)
      valid_chk = _crc8_j1850(bytes([hypothetical_data_id]) + zeroed[1:])
      vals["ICC_0x52ACheckSum"] = valid_chk

      _, spoofed, _ = fcan.create_icc_spoof_0x52a(vals, acc_auto_speed=False, terrain_setting=True)
      scratch = _crc8_j1850(bytes([hypothetical_data_id]) + spoofed[1:])
      assert spoofed[0] == scratch, (
        f"two-byte checksum invalid under data_id={hypothetical_data_id:02X}: " +
        f"got {spoofed[0]:02X}, expected {scratch:02X}"
      )

  def test_spoof_preserves_non_byte4_signals(self):
    fcan, packer = _make_fcan()
    # Choose distinct non-zero values across many signals so we can see them survive.
    vals = _icc_signal_defaults()
    vals.update({
      "ICC_0x52AAliveCounter": 11,
      "ICCUsrProfTiGapSet": 5,
      "ICC_LKASetting": 2,
      "ICC_FACMSetting": 3,
      "ICC_AEBSensitivity": 1,
      "ICC_BACMSetting": 2,
      "ICCACCSpdLimOffs": 12,
      "ICCACCSpdLimOffsTyp": 2,
      "ICCACCTerrainSetting": 1,
      "ICCACCTiGapCfm": 2,
      "ICCISASetting": 5,
      "ICC_FCTASensitivity": 3,
      "ICC_TLRSetting": 4,
      "ICC_FCTA_Setting": 2,
      # OEM byte-4 fields — all overridden regardless of the values here.
      "ICCACCFuncTyp": 7,
      "ICCLaneTrajectorySetting": 0,
      "ICCACCSwt": 3,
      "ICCACCAutoSpdSts": 0,
      "ICCACCSpdStepSize": 0,
    })

    # What the OEM would pack (no spoof) — for byte-by-byte comparison.
    _, oem_frame, _ = packer.make_can_msg("ICC_0x52A", CANBUS.pt, vals)

    # Spoof call matches OEM's byte-6 bit 0 (both terrain-on) so passthrough is clean;
    # the test's job is only to prove byte 4 overrides don't disturb anything else.
    _, spoofed, spoofed_bus = fcan.create_icc_spoof_0x52a(vals, terrain_setting=True)
    assert spoofed_bus == CANBUS.cam

    # Only byte 0 (checksum patch), byte 4 (full ACC overrides) and byte 2's ICC_LKASetting bits
    # (forced to Warning_only so only openpilot steers) should differ.
    differing = [i for i in range(8) if spoofed[i] != oem_frame[i]]
    assert differing == [0, 2, 4], f"unexpected byte changes: {differing}"
    assert (spoofed[2] ^ oem_frame[2]) & ~0x03 == 0, "only ICC_LKASetting (17|2) may change in byte 2"
    assert spoofed[2] & 0x03 == 1
    # Byte 4 is a constant 0x5B regardless of OEM — all five bit-fields overridden.
    assert spoofed[4] == 0x5B

  def test_spoof_checksum_stays_valid_for_arbitrary_hypothetical_data_id(self):
    """Even without knowing 0x52A's real DataID, the XOR-linearity guarantees
    that if the incoming frame's checksum was valid under some data_id, our
    spoofed frame's checksum will also be valid under that same data_id."""
    fcan, packer = _make_fcan()

    vals = _icc_signal_defaults()
    vals.update({
      "ICC_0x52AAliveCounter": 5,
      "ICCACCFuncTyp": 4,          # arbitrary "OEM" value
      "ICCACCSwt": 2,
      "ICCACCSpdLimOffs": 20,
      "ICCISASetting": 3,
    })

    # Simulate: pick an arbitrary DataID, compute the "valid" checksum, and
    # stuff it into ICC_0x52ACheckSum. Then run the spoof and verify the new
    # checksum is still valid under that same DataID.
    for hypothetical_data_id in (0x00, 0x2A, 0x7F, 0xFF):
      vals["ICC_0x52ACheckSum"] = 0
      _, packed_with_zero_chk, _ = packer.make_can_msg("ICC_0x52A", CANBUS.pt, vals)
      valid_chk = _crc8_j1850(bytes([hypothetical_data_id]) + packed_with_zero_chk[1:])
      vals["ICC_0x52ACheckSum"] = valid_chk

      _, spoofed, _ = fcan.create_icc_spoof_0x52a(vals)
      # Re-derive what a CRC-8 J1850 with that DataID would produce for the spoofed payload.
      scratch = _crc8_j1850(bytes([hypothetical_data_id]) + spoofed[1:])
      assert spoofed[0] == scratch, (
        f"spoof checksum invalid under data_id={hypothetical_data_id:02X}: " +
        f"got {spoofed[0]:02X}, expected {scratch:02X}"
      )

  def test_spoof_overrides_win_and_checksum_stays_valid(self):
    """values.ICC_0x52A_OVERRIDES (the web HUD's Assist settings) go on top of the
    on-device toggles, can reach any byte (the speed-limit offset is byte 5), and
    the CheckSum delta still yields the CRC a from-scratch recompute would, for
    any DataID."""
    fcan, packer = _make_fcan()
    vals = _icc_signal_defaults()
    vals.update({"ICC_0x52AAliveCounter": 7, "ICCACCSpdLimOffs": 1.0, "ICCACCSpdLimOffsTyp": 1, "ICCISASetting": 3})
    overrides = {"ICCACCSwt": 2, "ICCACCFuncTyp": 2, "ICCACCAutoSpdSts": 0, "ICCACCTerrainSetting": 1,
                 "ICCACCSpdLimOffsTyp": 2, "ICCACCSpdLimOffs": 12.5}
    for data_id in (0x00, 0xF5, 0x42):
      _, plain, _ = packer.make_can_msg("ICC_0x52A", CANBUS.pt, vals)
      vals["ICC_0x52ACheckSum"] = _crc8_j1850(bytes([data_id]) + plain[1:])   # a valid ICC frame for this DataID
      _, data, _ = fcan.create_icc_spoof_0x52a(vals, acc_auto_speed=True, terrain_setting=False, overrides=overrides)
      assert data[0] == _crc8_j1850(bytes([data_id]) + data[1:])
      _, want, _ = packer.make_can_msg("ICC_0x52A", CANBUS.pt, {**vals, **overrides})
      assert data[1:] == want[1:]   # counter, ISA setting and the rest stay the ICC's

  def test_spoof_empty_overrides_pass_the_icc_byte4_through(self):
    """With nothing in the override table only the toggles' two bits are set: the
    ICC's own ACC switch and type reach ADAS unchanged."""
    fcan, _ = _make_fcan()
    vals = _icc_signal_defaults()
    vals.update({"ICCACCSwt": 2, "ICCACCFuncTyp": 1})
    _, data, _ = fcan.create_icc_spoof_0x52a(vals, acc_auto_speed=False, overrides={})
    assert (data[4] >> 1) & 0x3 == 2 and (data[4] >> 5) & 0x7 == 1 and data[4] & 0x08 == 0


def _make_ci(basic_cruise: bool = False):
  CP = CarInterface.get_non_essential_params(CAR.FISKER_OCEAN)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.FISKER_OCEAN)
  if basic_cruise:
    CP_SP.flags |= FiskerFlagsSP.VCU_BASIC_CRUISE.value
  return CarInterface(CP, CP_SP)


def _spoof_ticks(CI, frames: int, taken_at: int | None = None, adas_typ: int = 2) -> list[int]:
  """Run the carcontroller with an ICC 0x52A tick every 20 frames (5 Hz); the ADAS reports ADAS_ACCFuncTyp
  `adas_typ` from frame `taken_at` (0 before). Returns the frames a copy went out on."""
  CI.CS.icc_52a_seen = True
  CI.CS.icc_52a_values = _icc_signal_defaults()
  sent = []
  for f in range(frames):
    CI.CS.icc_52a_alive = (f // 20) % 15
    CI.CS.adas_acc_func_typ = adas_typ if taken_at is not None and f >= taken_at else 0
    _, can_sends = CI.apply(structs.CarControl().as_reader(), structs.CarControlSP(), 0)
    if any(addr == 0x52A for addr, _, _ in can_sends):
      sent.append(f)
  return sent


class TestWaitForAdas(unittest.TestCase):
  def test_copy_keeps_going_once_taken(self):
    sent = _spoof_ticks(_make_ci(), 6000, taken_at=50)
    assert sent == list(range(0, 6000, 20))

  def test_copy_paused_until_retry_when_not_taken(self):
    sent = _spoof_ticks(_make_ci(), 2 * SPOOF_RETRY_FRAMES)
    first_attempt = [f for f in sent if f < SPOOF_ADOPT_TIMEOUT_FRAMES]
    assert first_attempt == list(range(0, SPOOF_ADOPT_TIMEOUT_FRAMES, 20))
    # nothing for SPOOF_RETRY_FRAMES, so the panda lets the ICC's own frame through again
    assert not [f for f in sent if SPOOF_ADOPT_TIMEOUT_FRAMES <= f < SPOOF_ADOPT_TIMEOUT_FRAMES + SPOOF_RETRY_FRAMES]
    assert SPOOF_ADOPT_TIMEOUT_FRAMES + SPOOF_RETRY_FRAMES + 20 > min(f for f in sent if f >= SPOOF_ADOPT_TIMEOUT_FRAMES)

  def test_retry_that_is_taken_keeps_going(self):
    retry = SPOOF_ADOPT_TIMEOUT_FRAMES + SPOOF_RETRY_FRAMES
    sent = _spoof_ticks(_make_ci(), retry + 3000, taken_at=retry + 50)
    assert sent[-1] >= retry + 3000 - 20
    assert len([f for f in sent if f >= retry]) >= 3000 // 20

  def test_never_paused_with_basic_cruise(self):
    # no ACC coded: the ADAS never runs on the copy
    assert _spoof_ticks(_make_ci(basic_cruise=True), 1000) == list(range(0, 1000, 20))

  def test_taken_means_the_function_type_our_copy_sets(self):
    # the web HUD can change the copy's ICCACCFuncTyp (values.ICC_0x52A_OVERRIDES)
    with patch.object(fiskercan, "ICC_0x52A_OVERRIDES", {**ICC_0x52A_OVERRIDES, "ICCACCFuncTyp": 3}):
      assert _spoof_ticks(_make_ci(), 1000, taken_at=50, adas_typ=3) == list(range(0, 1000, 20))
      assert max(_spoof_ticks(_make_ci(), 1000, taken_at=50, adas_typ=2)) < SPOOF_ADOPT_TIMEOUT_FRAMES
    # a copy that sets no function type can't be told apart from the ICC's own frame: never paused
    with patch.object(fiskercan, "ICC_0x52A_OVERRIDES", {**ICC_0x52A_OVERRIDES, "ICCACCFuncTyp": 0}):
      assert _spoof_ticks(_make_ci(), 1000) == list(range(0, 1000, 20))

  def _takeover_ready(self, started: bool = True, steady_frames: int = TAKEOVER_STEADY_FRAMES, speed: float = 50., gear: int = 4,
                      brake: int = 0, angle: float = 0., acc: int = 0, facm: int = 2, eps: int = 1, accel: float = 0., can_valid: bool = True) -> bool:
    CI = _make_ci()
    packer = CANPacker(DBC[CAR.FISKER_OCEAN][Bus.pt])
    msgs = [
      packer.make_can_msg("ESP_0x318", CANBUS.pt, {"ESP_VehSpd": speed, "ESP_BrkPedlSts": brake}),
      packer.make_can_msg("VCU_0x214", CANBUS.pt, {"VCU_GearSig": gear}),
      packer.make_can_msg("EPS_0x1C2", CANBUS.pt, {"EPS_SteerWhlAgSig": angle, "EPS_AdasLatCtrlSts": eps, "EPS_AdasLatCtrlStsVld": 1}),
      packer.make_can_msg("YRS_0x113", CANBUS.pt, {"YRS_LgtAcce": accel / 9.81}),
      packer.make_can_msg("ADAS_0x313", CANBUS.cam, {"ADAS_Sts_ACC_ICC": acc, "ADAS_FACM_Sts": facm}),
    ]
    CI.CS.updates = TAKEOVER_HOLD_FRAMES if started else 0
    for _ in range(steady_frames):
      CS, _ = CI.update([(0, msgs)])
    CS.canValid = can_valid
    return CI.ready_to_take_over(CS)

  def test_takeover_waits_for_the_adas_to_start(self):
    assert not self._takeover_ready(started=False)
    assert not self._takeover_ready(started=False, speed=0.)

  def test_takeover_while_stopped(self):
    # whatever the driver is doing, as before
    assert self._takeover_ready(speed=0., steady_frames=1, brake=1, angle=200.)

  def test_takeover_while_driving_steadily(self):
    assert self._takeover_ready()
    assert self._takeover_ready(angle=-5., accel=-0.5)
    assert not self._takeover_ready(steady_frames=TAKEOVER_STEADY_FRAMES - 1)

  def test_no_takeover_while_the_car_or_driver_is_busy(self):
    cases: tuple[dict[str, Any], ...] = ({"brake": 1}, {"angle": 15.}, {"angle": -15.}, {"accel": -2.},
                                         {"gear": 2}, {"acc": 3}, {"facm": 4}, {"eps": 2}, {"can_valid": False})
    for busy in cases:
      with self.subTest(busy):
        assert not self._takeover_ready(**busy)
