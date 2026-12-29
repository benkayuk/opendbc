"""
Cruise state comes from the ADAS module's ACC (ADAS_0x313 / ADAS_0x31C on bus 2), or, with
FiskerBasicCruise, from the VCU's basic cruise (VCU_0x358 on bus 0) on cars without ACC coded.
"""

import math
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.fisker.carstate import ACC_DROPOUT_FRAMES, ACC_FAULT_DEBOUNCE_FRAMES, ACC_STARTUP_GRACE_FRAMES, CarState
from opendbc.car.fisker.interface import CarInterface
from opendbc.car.fisker.values import CANBUS, CAR, DBC
from opendbc.sunnypilot.car.fisker.values_ext import FiskerFlagsSP
from opendbc.testing import parameterized

# ADAS_Sts_ACC_ICC -> (enabled, available, standstill)
ACC_STATES = {
  0: (False, False, False),   # ACC_Off
  1: (False, False, False),   # Initialization
  2: (False, True, False),    # Standby
  3: (True, True, False),     # Active
  4: (True, True, False),     # Override
  5: (True, True, True),      # Standstill_active
  6: (True, True, True),      # Standstill_wait
  7: (False, True, False),    # Deactivation_brake
  8: (False, True, False),    # Deactivation_other
  9: (False, False, False),   # Failure_reversible
  10: (False, False, False),  # Failure_irreversible
  11: (True, True, True),     # Standstill_GoNotification
}


def make_carstate(vcu_basic_cruise: bool = False, autospeed: bool = False):
  CP = CarInterface.get_non_essential_params(CAR.FISKER_OCEAN)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.FISKER_OCEAN)
  if vcu_basic_cruise:
    CP_SP.flags |= FiskerFlagsSP.VCU_BASIC_CRUISE.value
  if autospeed:
    CP_SP.flags |= FiskerFlagsSP.AUTOSPEED.value
  CS = CarState(CP, CP_SP)
  return CS, CS.get_can_parsers(CP, CP_SP), CANPacker(DBC[CAR.FISKER_OCEAN][Bus.pt])


def run_carstate(acc_state: int, set_speed: int, mph: bool, vcu_state: int = 0, vcu_set_speed: int = 255,
                 vcu_basic_cruise: bool = False):
  # held long enough for failure states to clear the accFaulted debounce
  CS, parsers, packer = make_carstate(vcu_basic_cruise)

  frames = [
    packer.make_can_msg("ADAS_0x313", CANBUS.cam, {"ADAS_Sts_ACC_ICC": acc_state}),
    packer.make_can_msg("ADAS_0x31C", CANBUS.cam, {"ADAS_AccTrgSpdDisp": set_speed}),
    # ACC set speed unit follows the cluster's own unit (ICC_DispVehSpdUnit), not the
    # unreliable ADAS_DispSpdUnit_ACC bit — see carstate.py.
    packer.make_can_msg("ICC_0x531", CANBUS.pt, {"ICC_DispVehSpdUnit": int(mph)}),
    packer.make_can_msg("VCU_0x358", CANBUS.pt, {"VCU_Sts_CC_ICC": vcu_state, "VCU_CcTrgSpdDisp": vcu_set_speed}),
  ]
  for _ in range(ACC_FAULT_DEBOUNCE_FRAMES):
    for cp in parsers.values():
      cp.update([(0, frames)])
    ret, _ = CS.update(parsers)
  return ret


def _feed_acc(cs, parsers, packer, states, gear: int = 4, func_typ: int = 2):
  """Feed a sequence of ADAS_Sts_ACC_ICC values (one carState update each) in the given
  VCU_GearSig, with the ADAS on our 0x52A copy (ADAS_ACCFuncTyp 2) unless func_typ says otherwise,
  and return (available, accFaulted) after each."""
  out = []
  for state in states:
    frames = [
      packer.make_can_msg("ADAS_0x313", CANBUS.cam, {"ADAS_Sts_ACC_ICC": state}),
      packer.make_can_msg("ADAS_0x31C", CANBUS.cam, {"ADAS_ACCFuncTyp": func_typ}),
      packer.make_can_msg("VCU_0x214", CANBUS.pt, {"VCU_GearSig": gear}),
    ]
    for cp in parsers.values():
      cp.update([(0, frames)])
    ret, _ = cs.update(parsers)
    out.append((ret.cruiseState.available, ret.accFaulted))
  return out


# VCU_Sts_CC_ICC -> (enabled, available); basic cruise has no standstill states
VCU_STATES = {0: (False, False), 1: (False, False), 2: (False, True), 3: (True, True),
              4: (True, True), 9: (False, False), 10: (False, False)}


def _feed_1d0(cs, parsers, packer, frames):
  """Feed a sequence of (wire, rflag) ADAS_0x1D0 frames and return the reconstructed
  full counters (CS.oem_1d0_secoc_full_ctr after each)."""
  out = []
  for wire, rflag in frames:
    msg = packer.make_can_msg("ADAS_0x1D0", CANBUS.cam,
                              {"ADAS_1D0_SSecOC_Fresh_Byte0": ((wire & 0x3F) << 2) | (rflag & 0x3)})
    for cp in parsers.values():
      cp.update([(0, [msg])])
    cs.update(parsers)
    out.append(cs.oem_1d0_secoc_full_ctr)
  return out


class TestCarstate(unittest.TestCase):
  def test_blinker_steady_across_lamp_flashes(self):
    # The BCM lamp output flashes 0.4 s on / 0.4 s off; carState must read one steady blinker until it stops.
    CS, parsers, packer = make_carstate()
    seen = []
    for lamp in ([1] * 40 + [0] * 40) * 3 + [0] * 61:
      frame = packer.make_can_msg("BCM_0x335", CANBUS.pt, {"BCM_RiTrunLampOutpCmd": lamp})
      for cp in parsers.values():
        cp.update([(0, [frame])])
      ret, _ = CS.update(parsers)
      seen.append((ret.leftBlinker, ret.rightBlinker))
    assert all(s == (False, True) for s in seen[:240])
    assert seen[-1] == (False, False)

  def _drive(self, CS, parsers, packer, esp_kph, dash, set_speed=130, mph=False, frames=300):
    msgs = [
      packer.make_can_msg("ESP_0x318", CANBUS.pt, {"ESP_VehSpd": esp_kph}),
      packer.make_can_msg("ICC_0x531", CANBUS.pt, {"ICC_DispVehSpd": dash, "ICC_DispVehSpdUnit": int(mph)}),
      packer.make_can_msg("ADAS_0x313", CANBUS.cam, {"ADAS_Sts_ACC_ICC": 3}),
      packer.make_can_msg("ADAS_0x31C", CANBUS.cam, {"ADAS_AccTrgSpdDisp": set_speed}),
    ]
    ret = None
    for _ in range(frames):
      for cp in parsers.values():
        cp.update([(0, msgs)])
      ret, _ = CS.update(parsers)
    return ret

  def test_cruise_speed_scaled_to_esp(self):
    # dash 130 at 123.6 by ESP: the set speed shown stays 130, the speed Autospeed caps at (against vEgo) is 123.6
    CS, parsers, packer = make_carstate()
    ret = self._drive(CS, parsers, packer, 123.6, 130)
    assert math.isclose(ret.cruiseState.speedCluster, 130 * CV.KPH_TO_MS, rel_tol=1e-6)
    assert math.isclose(ret.cruiseState.speed * CV.MS_TO_KPH, 123.6, abs_tol=0.2)

  def test_cruise_speed_scaled_in_mph(self):
    CS, parsers, packer = make_carstate()
    ret = self._drive(CS, parsers, packer, 66.6, 44, set_speed=44, mph=True)   # route 00000028
    assert math.isclose(ret.cruiseState.speedCluster, 44 * CV.MPH_TO_MS, rel_tol=1e-6)
    assert math.isclose(ret.cruiseState.speed * CV.MS_TO_KPH, 66.6, abs_tol=0.3)

  def test_cruise_speed_ratio_unmeasured_when_slow(self):
    CS, parsers, packer = make_carstate()
    ret = self._drive(CS, parsers, packer, 20.0, 21)
    assert math.isclose(ret.cruiseState.speed, ret.cruiseState.speedCluster, rel_tol=1e-6)

  def test_cruise_speed_ratio_limited(self):
    CS, parsers, packer = make_carstate()
    ret = self._drive(CS, parsers, packer, 80.0, 130)   # nonsense pairing: held at the 0.85 floor
    assert math.isclose(ret.cruiseState.speed / ret.cruiseState.speedCluster, 0.85, rel_tol=1e-3)

  @parameterized("acc_state", ACC_STATES)
  def test_cruise_state_from_adas_acc(self, acc_state):
    ret = run_carstate(acc_state, 100, mph=False)
    enabled, available, standstill = ACC_STATES[acc_state]
    assert ret.cruiseState.enabled == enabled
    assert ret.cruiseState.available == available
    assert ret.cruiseState.standstill == standstill

  @parameterized("set_speed,mph,expected", [
  (100, False, 100 * CV.KPH_TO_MS),
  (65, True, 65 * CV.MPH_TO_MS),
  (255, False, 0.0),  # no_display
])
  def test_cruise_set_speed(self, set_speed, mph, expected):
    ret = run_carstate(3, set_speed, mph)
    assert math.isclose(ret.cruiseState.speed, expected, rel_tol=1e-6)
    assert math.isclose(ret.cruiseState.speedCluster, expected, rel_tol=1e-6)

  @parameterized("vcu_state", VCU_STATES)
  def test_cruise_state_from_vcu_basic_cruise(self, vcu_state):
    ret = run_carstate(0, 255, mph=True, vcu_state=vcu_state, vcu_set_speed=55, vcu_basic_cruise=True)
    enabled, available = VCU_STATES[vcu_state]
    assert ret.cruiseState.enabled == enabled
    assert ret.cruiseState.available == available
    assert not ret.cruiseState.standstill
    if available:
      assert math.isclose(ret.cruiseState.speed, 55 * CV.MPH_TO_MS, rel_tol=1e-6)

  @parameterized("vcu_state", VCU_STATES)
  def test_vcu_basic_cruise_ignored_without_the_toggle(self, vcu_state):
    # with ACC coded, ADAS ACC is the only cruise: the VCU's basic cruise state means nothing
    ret = run_carstate(0, 255, mph=True, vcu_state=vcu_state, vcu_set_speed=55)
    assert not ret.cruiseState.enabled and not ret.cruiseState.available and not ret.accFaulted

  @parameterized("basic_cruise", [False, True])
  def test_no_autospeed_with_basic_cruise(self, basic_cruise):
    # without ACC coded the ADAS's ACC never leaves Off, so the Autospeed switch is ignored rather than shown as on
    CS, _, _ = make_carstate(vcu_basic_cruise=basic_cruise, autospeed=True)
    assert CS.autospeed == (not basic_cruise)

  @parameterized("value,on", [("0", False), ("1", True), (None, False)])
  def test_basic_cruise_toggle_sets_the_flags(self, value, on):
    # FiskerBasicCruise -> the carstate flag and panda's FISKER_PARAM_SP_VCU_BASIC_CRUISE, together
    from opendbc.sunnypilot.car.interfaces import _initialize_fisker
    from opendbc.sunnypilot.car.fisker.values_ext import FiskerSafetyFlagsSP
    CP = CarInterface.get_non_essential_params(CAR.FISKER_OCEAN)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.FISKER_OCEAN)
    _initialize_fisker(CP, CP_SP, {} if value is None else {"FiskerBasicCruise": value})
    assert bool(CP_SP.flags & FiskerFlagsSP.VCU_BASIC_CRUISE) == on
    assert bool(CP_SP.safetyParam & FiskerSafetyFlagsSP.VCU_BASIC_CRUISE) == on

  @parameterized("params,expected", [
    ({}, (0, 0, 0)),                                                                   # follow the dash, rest as the ICC sends
    ({"FiskerSpeedLimitUnit": 1, "FiskerTrafficSide": 1, "FiskerCountryCode": 826}, (1, 1, 826)),
    ({"FiskerSpeedLimitUnit": 3, "FiskerTrafficSide": 2, "FiskerCountryCode": 999}, (3, 2, 999)),
    ({"FiskerSpeedLimitUnit": 7, "FiskerTrafficSide": "x", "FiskerCountryCode": 1000}, (0, 0, 0)),  # out of range -> default
  ])
  def test_adasis_meta_settings_reach_panda(self, params, expected):
    # FiskerSpeedLimitUnit / FiskerTrafficSide / FiskerCountryCode -> panda's ICC_0x362 fix-up, next to basic cruise
    from opendbc.sunnypilot.car.interfaces import _initialize_fisker
    from opendbc.sunnypilot.car.fisker.values_ext import FiskerSafetyFlagsSP as F
    CP = CarInterface.get_non_essential_params(CAR.FISKER_OCEAN)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.FISKER_OCEAN)
    _initialize_fisker(CP, CP_SP, {"FiskerBasicCruise": "1", **{k: str(v) for k, v in params.items()}})
    p = CP_SP.safetyParam
    assert p & F.VCU_BASIC_CRUISE
    assert ((p >> F.META_UNIT_SHIFT) & 3, (p >> F.META_SIDE_SHIFT) & 3, (p >> F.META_COUNTRY_SHIFT) & 0x3FF) == expected
    assert p < (1 << 16)

  @parameterized("value,fires", [(1, False), (2, True)])
  def test_lkas_button_long_press_only(self, value, fires):
    # MFS_RiBtnSouth: 1 = short press, which the car keeps for the ACC follow distance; 2 = long press,
    # the MADS toggle (panda's mads_button_press uses the same predicate)
    CS, parsers, packer = make_carstate()

    events = []
    for v in (0, value, 0):
      msg = packer.make_can_msg("MFS_0x514", CANBUS.pt, {"MFS_RiBtnSouth": v})
      for cp in parsers.values():
        cp.update([(0, [msg])])
      ret, _ = CS.update(parsers)
      events += [(e.type, e.pressed) for e in ret.buttonEvents]

    lkas = structs.CarState.ButtonEvent.Type.lkas
    assert events == ([(lkas, True), (lkas, False)] if fires else [])

  @parameterized("autospeed,seq,expected", [
    (True, (0, 1, 1, 0), ["gap"]),
    (True, (0, 1, 2, 2, 0), ["lkas"]),
    (False, (0, 1, 1, 0), []),
  ])
  def test_south_short_press_is_following_distance_with_autospeed(self, autospeed, seq, expected):
    # with Autospeed the car's ACC gap does nothing, so a short press of South is sunnypilot's following distance;
    # the long press stays the MADS toggle
    CS, parsers, packer = make_carstate(autospeed=autospeed)
    CS.autospeed_on = autospeed
    events = []
    for v in seq:
      msg = packer.make_can_msg("MFS_0x514", CANBUS.pt, {"MFS_RiBtnSouth": v})
      for cp in parsers.values():
        cp.update([(0, [msg])])
      ret, _ = CS.update(parsers)
      events += [(e.type, e.pressed) for e in ret.buttonEvents]
    T = structs.CarState.ButtonEvent.Type
    want = {"gap": [(T.gapAdjustCruise, True), (T.gapAdjustCruise, False)], "lkas": [(T.lkas, True), (T.lkas, False)]}
    assert events == [e for name in expected for e in want[name]]

  @parameterized("autospeed,acc_state,standstill", [(False, 5, True), (True, 5, False), (True, 11, False), (False, 11, True),
                                                      (True, 6, False), (False, 6, True), (False, 3, False)])
  def test_standstill_wait_with_autospeed(self, autospeed, acc_state, standstill):
    # Autospeed moves off from the ADAS's standstill wait itself, so sunnypilot mustn't wait for a resume there
    CS, parsers, packer = make_carstate(autospeed=autospeed)
    CS.autospeed_on = autospeed
    msg = packer.make_can_msg("ADAS_0x313", CANBUS.cam, {"ADAS_Sts_ACC_ICC": acc_state})
    for cp in parsers.values():
      cp.update([(0, [msg])])
    ret, _ = CS.update(parsers)
    assert ret.cruiseState.standstill == standstill

  @parameterized("acc_state,expected", [(2, "mainCruise"), (3, "lkas")])
  def test_east_while_engaged_toggles_steering(self, acc_state, expected):
    # East engages ACC + steering from Standby. Pressed while ACC is engaged it is the MADS button: it adds
    # steering to North's ACC-only, or turns steering off (and panda cancels ACC). Decided at the press's start.
    CS, parsers, packer = make_carstate()
    acc = packer.make_can_msg("ADAS_0x313", CANBUS.cam, {"ADAS_Sts_ACC_ICC": acc_state})
    standby = packer.make_can_msg("ADAS_0x313", CANBUS.cam, {"ADAS_Sts_ACC_ICC": 2})
    speed = packer.make_can_msg("ESP_0x318", CANBUS.pt, {"ESP_VehSpd": 50.0})  # moving: East at a stop is the steering toggle

    events = []
    for v, state in ((0, acc), (1, acc), (1, standby), (0, standby)):
      msg = packer.make_can_msg("MFS_0x514", CANBUS.pt, {"MFS_RiBtnEast": v})
      for cp in parsers.values():
        cp.update([(0, [msg, state, speed])])
      ret, _ = CS.update(parsers)
      events += [(e.type, e.pressed) for e in ret.buttonEvents]

    btype = getattr(structs.CarState.ButtonEvent.Type, expected)
    assert events == [(btype, True), (btype, False)]
    assert CS._mads_arm_from_east

  @parameterized("basic_cruise,armed", [(False, False), (True, True)])
  def test_north_arms_steering_with_basic_cruise(self, basic_cruise, armed):
    # with ACC coded North is ACC only (East brings steering); without, North is the only way to the car's
    # cruise (the car ignores East), so it brings steering along
    CS, parsers, packer = make_carstate(vcu_basic_cruise=basic_cruise)
    CS._set_mads_arm(False)
    for v in (0, 1, 0):
      msg = packer.make_can_msg("MFS_0x514", CANBUS.pt, {"MFS_RiBtnNorth": v})
      for cp in parsers.values():
        cp.update([(0, [msg])])
      CS.update(parsers)
    assert CS._mads_arm_from_east == armed

  @parameterized("mads_enabled,armed", [
    (False, False),   # steering off: a roller resume is ACC only, so a leftover East arm is dropped
    (True, True),     # steering on: left as it is
  ])
  def test_roller_press_resume_is_acc_only(self, mads_enabled, armed):
    CS, parsers, packer = make_carstate()
    CS._set_mads_arm(True)
    CS.mads_enabled = mads_enabled
    standby = packer.make_can_msg("ADAS_0x313", CANBUS.cam, {"ADAS_Sts_ACC_ICC": 2})
    speed = packer.make_can_msg("ESP_0x318", CANBUS.pt, {"ESP_VehSpd": 50.0})
    for v in (0, 1, 1, 0):
      msg = packer.make_can_msg("MFS_0x514", CANBUS.pt, {"MFS_RiRollPress": v})
      for cp in parsers.values():
        cp.update([(0, [msg, standby, speed])])
      ret, _ = CS.update(parsers)
      assert not ret.buttonEvents
    assert CS._mads_arm_from_east == armed

  @parameterized("mads_enabled,speed_kph,expected,armed", [
    (True, 0.0, "lkas", False),        # stopped, ACC dropped by the brake, steering on: East turns steering off
    (False, 0.0, "lkas", True),        # stopped, steering off: East turns it on (the car won't engage ACC here)
    (True, 6.6, "lkas", False),        # crawling (route 0000008a): still too slow for the car's ACC
    (True, 12.0, "mainCruise", True),  # fast enough for ACC: East asks the car for it
    (True, 30.0, "mainCruise", True),  # moving: unchanged, East asks the car for ACC
    (False, 30.0, "mainCruise", True),
  ])
  def test_east_at_a_stop_toggles_steering(self, mads_enabled, speed_kph, expected, armed):
    CS, parsers, packer = make_carstate()
    CS._set_mads_arm(mads_enabled)
    CS.mads_enabled = mads_enabled
    standby = packer.make_can_msg("ADAS_0x313", CANBUS.cam, {"ADAS_Sts_ACC_ICC": 2})
    speed = packer.make_can_msg("ESP_0x318", CANBUS.pt, {"ESP_VehSpd": speed_kph})

    events = []
    for v in (0, 0, 1, 1, 0):
      msg = packer.make_can_msg("MFS_0x514", CANBUS.pt, {"MFS_RiBtnEast": v})
      for cp in parsers.values():
        cp.update([(0, [msg, standby, speed])])
      ret, _ = CS.update(parsers)
      events += [(e.type, e.pressed) for e in ret.buttonEvents]

    btype = getattr(structs.CarState.ButtonEvent.Type, expected)
    assert events == [(btype, True), (btype, False)]
    assert CS._mads_arm_from_east == armed

  def test_cancel_failure_blip_is_not_a_fault(self):
    # North (cancel) while ACC is active: 3 -> 8 -> 10 for one or two 0x313 frames -> 2.
    # Seen on every cancel on-vehicle; it must not raise accFaulted or drop available (MADS).
    CS, parsers, packer = make_carstate()
    out = _feed_acc(CS, parsers, packer, [3] * 10 + [8] * 4 + [10] * 4 + [2] * 10)
    assert all(avail and not faulted for avail, faulted in out), out

  @parameterized("states,dropped", [
    ([3] * 10 + [10] * 6 + [7, 2] + [2] * 60, True),        # route 000000fa: ACC switched itself off in a curve
    ([4] * 10 + [9] * 6 + [2] * 60, True),
    ([3] * 10 + [8] * 4 + [10] * 4 + [2] * 60, False),       # North / East cancel
    ([3] * 10 + [7] * 4 + [2] * 60, False),                   # brake
    ([2] * 10 + [10] * 4 + [2] * 60, False),                  # a blip in Standby
  ])
  def test_acc_switching_itself_off(self, states, dropped):
    # reported for ACC_DROPOUT_FRAMES from the update ACC fails straight from engaged, for sunnypilot's alert
    CS, parsers, packer = make_carstate()
    reported = []
    for state in states:
      frames = [packer.make_can_msg("ADAS_0x313", CANBUS.cam, {"ADAS_Sts_ACC_ICC": state}),
                packer.make_can_msg("VCU_0x214", CANBUS.pt, {"VCU_GearSig": 4})]
      for cp in parsers.values():
        cp.update([(0, frames)])
      _, ret_sp = CS.update(parsers)
      reported.append(ret_sp.accDroppedOut)
    if dropped:
      assert reported == [False] * 10 + [True] * ACC_DROPOUT_FRAMES + [False] * (len(states) - 10 - ACC_DROPOUT_FRAMES)
    else:
      assert not any(reported)

  @parameterized("failure_state", [9, 10])
  def test_persistent_failure_is_a_fault(self, failure_state):
    CS, parsers, packer = make_carstate()
    out = _feed_acc(CS, parsers, packer, [3] * 10 + [failure_state] * ACC_FAULT_DEBOUNCE_FRAMES)
    assert all(avail and not faulted for avail, faulted in out[:-1]), out
    assert out[-1] == (False, True)

  def test_failure_in_reverse_is_not_a_fault(self):
    # Shifting to R takes ACC 2 -> 9 -> 0 -> 10 for as long as the car stays in R or P, and it
    # stays 10 through N and for a few frames after reaching D
    CS, parsers, packer = make_carstate()
    out = _feed_acc(CS, parsers, packer, [2] * 10 + [9] * 2 + [0] * 4 + [10] * 400, gear=3)
    out += _feed_acc(CS, parsers, packer, [10] * 400, gear=1)
    out += _feed_acc(CS, parsers, packer, [10] * 130, gear=2)
    out += _feed_acc(CS, parsers, packer, [10] * 10 + [0] * 4 + [1] * 10 + [2] * 10, gear=4)
    assert not any(faulted for _, faulted in out)
    assert not out[409][0]  # unavailable while in R

  def test_failure_after_start_is_not_a_fault(self):
    # After a car start ACC sits in 10 until the ADAS has taken the 0x52A spoof, through D, R and P
    # (2026-11-13 route 00000012): still starting, so unavailable but not a fault, until it has
    # reached Standby once. From then on a persistent failure is a fault again.
    CS, parsers, packer = make_carstate()
    out = _feed_acc(CS, parsers, packer, [10] * 900, gear=4)
    out += _feed_acc(CS, parsers, packer, [10] * 400, gear=3)
    out += _feed_acc(CS, parsers, packer, [10] * 300, gear=4)
    out += _feed_acc(CS, parsers, packer, [0] * 10 + [1] * 10, gear=1)
    assert all(not avail and not faulted for avail, faulted in out), out
    out = _feed_acc(CS, parsers, packer, [2] * 10 + [10] * ACC_FAULT_DEBOUNCE_FRAMES, gear=4)
    assert out[9] == (True, False)
    assert out[-1] == (False, True)

  def test_failure_that_never_clears_after_start_is_a_fault(self):
    CS, parsers, packer = make_carstate()
    out = _feed_acc(CS, parsers, packer, [10] * 3000, gear=1)  # time in P doesn't use up the grace
    out += _feed_acc(CS, parsers, packer, [10] * (ACC_STARTUP_GRACE_FRAMES + ACC_FAULT_DEBOUNCE_FRAMES - 1), gear=4)
    assert not any(faulted for _, faulted in out[:-1])
    assert out[-1] == (False, True)

  def test_time_before_the_adas_takes_our_copy_is_not_a_fault(self):
    # Takeover held or copy paused (values.TAKEOVER_HOLD_FRAMES): driving before the ADAS runs on our
    # 0x52A copy doesn't use up the start-up grace
    CS, parsers, packer = make_carstate()
    out = _feed_acc(CS, parsers, packer, [10] * (ACC_STARTUP_GRACE_FRAMES + ACC_FAULT_DEBOUNCE_FRAMES), gear=4, func_typ=0)
    out += _feed_acc(CS, parsers, packer, [10] * (ACC_STARTUP_GRACE_FRAMES - 1), gear=4)
    assert not any(faulted for _, faulted in out)

  def test_secoc_full_counter_restarts_cleanly_across_reset(self):
    # The OEM 0x1D0 counter runs 1..102 per window (wire 1..63, wrap to 0..38), then the
    # window restarts at wire 1 with a new reset flag. The reconstructed full counter must
    # follow 1..102 then restart at 1 — never gain an extra 64-frame wrap from the wire drop
    # at the restart (the on-vehicle abort=8: delivered counter ran OEM+64).
    CS, parsers, packer = make_carstate()

    # One full window on rflag=2: wire 1..63 (full 1..63), wire 0..38 (full 64..102).
    win = [(w, 2) for w in list(range(1, 64)) + list(range(39))]
    full = _feed_1d0(CS, parsers, packer, win)
    assert full == list(range(1, 103)), full[:5] + ["..."] + full[-3:]

    # Window restart: reset flag flips to 3, wire drops back to 1. Full must restart at 1,
    # not jump to 65 (= 64 + 1), which was the +64 bug.
    restart = _feed_1d0(CS, parsers, packer, [(1, 3), (2, 3), (3, 3)])
    assert restart == [1, 2, 3], restart
