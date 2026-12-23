"""
Autospeed: sunnypilot's longitudinal control with the car's own ACC (the Hydra) running underneath. The port swaps
the Hydra's 0x121 request for sunnypilot's (autospeed.py) by sending 0x121 candidates for panda to put in its place
(fisker_autospeed_modify).
"""
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.fisker.autospeed import Autospeed, AutospeedState
from opendbc.car.fisker.carcontroller import ACCEL_CANDIDATE_ADDR, AUTOSPEED_ON_ADDR, LAT_CANDIDATE_BUS, CarController
from opendbc.car.fisker.carstate import EMERGENCY_HOLD_FRAMES, CarState
from opendbc.car.fisker.fiskercan import FiskerCAN, fisker_plain_checksum
from opendbc.car.fisker.interface import CarInterface
from opendbc.car.fisker.values import CANBUS, CAR, DBC, CarControllerParams as P, FiskerSafetyFlags
from opendbc.sunnypilot.car.fisker.values_ext import FiskerFlagsSP
from opendbc.testing import parameterized

KPH = 1 / 3.6
STEP = P.AUTOSPEED_JERK * 0.01
LongControlState = structs.CarControl.Actuators.LongControlState


def accel_of(data: bytes) -> float:
  return int.from_bytes(data[2:4], 'big') * P.ACCEL_SCALE + P.ACCEL_OFFSET


class TestAutospeed(unittest.TestCase):
  def setUp(self):
    self.a = Autospeed()

  def run_frames(self, n, allowed=True, active=True, target=-1.0, hydra=0.5):
    return [self.a.update(allowed, active, target, hydra) for _ in range(n)]

  def test_idle_until_active(self):
    assert self.run_frames(3, active=False) == [None] * 3
    assert self.a.state == AutospeedState.off

  @parameterized("target", [-1.0, 0.9])
  def test_ramps_from_the_hydra_to_ours(self, target):
    self.a = Autospeed()
    out = self.run_frames(300, target=target, hydra=0.0)
    self.assertAlmostEqual(out[0], STEP if target > 0 else -STEP)
    for a, b in zip(out, out[1:], strict=False):
      assert abs(b - a) <= STEP + 1e-9
    self.assertAlmostEqual(out[-1], target)
    assert self.a.state == AutospeedState.active

  def test_clipped_to_the_limits(self):
    assert self.run_frames(500, target=3.0)[-1] == P.ACCEL_MAX
    assert self.run_frames(500, target=-6.0)[-1] == P.ACCEL_MIN

  def test_hands_back_at_jerk_when_inactive(self):
    self.run_frames(300, target=-1.0, hydra=0.5)
    out = self.run_frames(400, active=False, hydra=0.5)
    assert out[-1] is None and self.a.state == AutospeedState.off
    vals = [o for o in out if o is not None]
    for a, b in zip(vals, vals[1:], strict=False):
      self.assertAlmostEqual(b - a, STEP)

  def test_not_allowed_hands_back_at_once(self):
    self.run_frames(100)
    assert self.run_frames(1, allowed=False) == [None]
    assert self.a.state == AutospeedState.off

  def test_stops_and_holds_itself(self):
    # a red light with nothing ahead: the Hydra still asks to go, Autospeed brings the car to a stop and holds it
    self.run_frames(300, target=-1.0, hydra=0.5)
    out = self.run_frames(300, target=P.AUTOSPEED_STOP_ACCEL, hydra=0.5)
    self.assertAlmostEqual(out[-1], P.AUTOSPEED_STOP_ACCEL)
    assert self.a.state == AutospeedState.active


def make_car(autospeed=True):
  CP = CarInterface.get_non_essential_params(CAR.FISKER_OCEAN)
  CP.secOcKeyAvailable = True
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.FISKER_OCEAN)
  if autospeed:
    CP.openpilotLongitudinalControl = True
    CP_SP.flags |= FiskerFlagsSP.AUTOSPEED.value
  return CP, CP_SP


class TestAutospeedToggle(unittest.TestCase):
  @parameterized("value", ["0", "1", None])
  def test_always_set_up(self, value):
    # FiskerAutospeed switches it live (CarState.autospeed_on), so the car port is always set up for it
    from opendbc.sunnypilot.car.interfaces import _initialize_fisker
    CP, CP_SP = make_car(autospeed=False)
    _initialize_fisker(CP, CP_SP, {} if value is None else {"FiskerAutospeed": value})
    assert CP.openpilotLongitudinalControl
    assert CP_SP.flags & FiskerFlagsSP.AUTOSPEED
    assert CP.safetyConfigs[0].safetyParam & FiskerSafetyFlags.AUTOSPEED
    self.assertAlmostEqual(CP.stopAccel, P.AUTOSPEED_STOP_ACCEL, places=5)

  def test_no_alpha_longitudinal(self):
    CP = CarInterface.get_params(CAR.FISKER_OCEAN, {0: {}, 1: {}, 2: {}}, [], alpha_long=True, is_release=False, docs=False)
    assert not CP.alphaLongitudinalAvailable
    assert not CP.openpilotLongitudinalControl
    assert CP.safetyConfigs[0].safetyParam & 1 == 0, "the old alpha longitudinal safety bit"


class TestHydraParsing(unittest.TestCase):
  def setUp(self):
    CP, CP_SP = make_car()
    self.CS = CarState(CP, CP_SP)
    self.parsers = self.CS.get_can_parsers(CP, CP_SP)
    self.packer = CANPacker(DBC[CAR.FISKER_OCEAN][Bus.pt])

  def tick(self, *frames, emergency=None):
    msgs = [self.packer.make_can_msg("ADAS_0x121", CANBUS.cam, {
      "ADAS_121_SSecOC_Fresh_Byte0": (wire << 2) | rflag, "ADAS_121_AliveCounter": alive,
      "ADAS_LgtCtrl_AccelVld": vld, "ADAS_LgtCtrl_AccelReq": accel}) for wire, rflag, alive, vld, accel in frames]
    if emergency is not None:
      msgs.append(self.packer.make_can_msg("ADAS_0x118", CANBUS.cam, emergency))
    for cp in self.parsers.values():
      cp.update([(0, msgs)])
    self.CS.update(self.parsers)
    return self.CS.hydra_121

  def test_request_and_counters(self):
    h = self.tick((62, 1, 3, 1, 0.75))
    assert (h.full_ctr, h.reset_flag, h.alive, h.valid) == (62, 1, 3, True)
    self.assertAlmostEqual(h.accel, 0.75, places=3)
    h = self.tick((63, 1, 4, 1, 0.7), (0, 1, 5, 1, 0.65))
    assert (h.full_ctr, h.alive) == (64, 5), "a 6-bit wrap within the window"
    h = self.tick((1, 2, 6, 1, 0.6))
    assert h.full_ctr == 1, "the window restarts with the reset flag"

  def test_validity(self):
    assert not self.tick((5, 0, 0, 0, 0.0)).valid
    assert self.tick((6, 0, 1, 1, 0.0)).valid
    for _ in range(4):
      assert self.tick().valid
    assert not self.tick().valid, "stale after 50 ms without a frame"

  @parameterized("sig,val", [("ADAS_AEB_ActvTyp", 1), ("ADAS_BrkPrefillReq", 1), ("ADAS_JerkReq", 1), ("ADAS_HBAReq", 2)])
  def test_emergency(self, sig, val):
    self.tick(emergency={})
    assert not self.CS.hydra_emergency
    self.tick(emergency={sig: val})
    for _ in range(EMERGENCY_HOLD_FRAMES - 1):
      assert self.CS.hydra_emergency
      self.tick()
    self.tick()
    assert not self.CS.hydra_emergency

  def test_not_parsed_without_the_toggle(self):
    CP, CP_SP = make_car(autospeed=False)
    vl = CarState(CP, CP_SP).get_can_parsers(CP, CP_SP)[Bus.cam].vl
    assert "ADAS_0x121" not in vl and "ADAS_0x118" not in vl


class TestAutospeedCandidates(unittest.TestCase):
  def run_controller(self, autospeed=True, long_active=True, acc_state=3, gas=False, emergency=False, brake=False, on=True,
                     addr=ACCEL_CANDIDATE_ADDR):
    CP, CP_SP = make_car(autospeed)
    controller = CarController(DBC[CAR.FISKER_OCEAN], CP, CP_SP)
    controller.secoc_key_verified = True
    controller.secoc_key = bytes(16)
    CS = CarState(CP, CP_SP)
    CS.autospeed_on = on
    CS.out = structs.CarState(vEgo=50 * KPH, gasPressed=gas, brakePressed=brake)
    CS.out.cruiseState.enabled = True
    CS.acc_state = acc_state
    CS.hydra_emergency = emergency
    CS.secoc_reset = 5
    h = CS.hydra_121
    h.accel, h.valid, h.full_ctr, h.alive, h.reset_flag = 0.5, True, 40, 7, 1
    CC = structs.CarControl(enabled=True, longActive=long_active)
    CC.actuators.accel = -1.0
    _, sends = controller.update(CC.as_reader(), structs.CarControlSP(), CS, 0)
    return CS, [(data, bus) for a, data, bus in sends if a == addr]

  def test_candidates_around_the_hydra_counters(self):
    CS, cands = self.run_controller()
    assert CS.autospeed_state == AutospeedState.active
    assert len(cands) == 11
    for k, (data, bus) in zip(range(-1, 10), cands, strict=True):
      assert bus == LAT_CANDIDATE_BUS
      assert data[4] == (((40 + k) & 0x3F) << 2) | 1
      assert data[1] == (1 << 4) | ((7 + k) % 15), "AccelVld Valid + the alive counter"
      assert data[0] == fisker_plain_checksum(0x121, data)
      self.assertAlmostEqual(accel_of(data), 0.5 - STEP, places=3)

  @parameterized("kw", [{"autospeed": False}, {"long_active": False}, {"acc_state": 4}, {"gas": True}, {"emergency": True},
                        {"on": False}])
  def test_no_candidates(self, kw):
    CS, cands = self.run_controller(**kw)
    assert cands == []

  @parameterized("on", [True, False])
  def test_switched_on_tells_the_panda(self, on):
    _, frames = self.run_controller(on=on, addr=AUTOSPEED_ON_ADDR)
    assert frames == ([(bytes(8), LAT_CANDIDATE_BUS)] if on else [])

  def test_switched_off_hands_back_smoothly(self):
    a = Autospeed()
    for _ in range(300):
      a.update(True, True, -1.0, 0.5)
    out = [a.update(True, False, -1.0, 0.5) for _ in range(5)]
    assert out[0] is not None
    self.assertAlmostEqual(out[0], -1.0 + STEP, msg="switched off (active=False): back to the Hydra's at the jerk limit")

  def test_candidates_in_the_standstill_wait(self):
    for state in (5, 6, 11):
      CS, cands = self.run_controller(acc_state=state)
      assert len(cands) == 11 and CS.autospeed_state == AutospeedState.active

  def test_no_own_long_messages(self):
    CP, CP_SP = make_car()
    controller = CarController(DBC[CAR.FISKER_OCEAN], CP, CP_SP)
    controller.secoc_key_verified = True
    controller.secoc_key = bytes(16)
    CS = CarState(CP, CP_SP)
    CS.out = structs.CarState(vEgo=50 * KPH)
    CS.out.cruiseState.enabled = True
    _, sends = controller.update(structs.CarControl(enabled=True, longActive=True).as_reader(), structs.CarControlSP(), CS, 0)
    assert not {addr for addr, _, _ in sends} & {0x117, 0x118, 0x121}

  def test_alive_patch_matches_packing(self):
    fcan = FiskerCAN(None, CANPacker("fisker_ocean_adas"))
    for accel in (-3.5, -0.3, 0.0, 1.0):
      base = fcan.create_accel_command(accel, True, 0)
      for alive in range(15):
        assert fcan.accel_command_with_alive(base, alive) == fcan.create_accel_command(accel, True, alive)


if __name__ == "__main__":
  unittest.main()
