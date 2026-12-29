#!/usr/bin/env python3
"""
Panda side of the Fisker Autospeed: sunnypilot does the longitudinal control with the car's own ACC (the Hydra)
running underneath, and sunnypilot's 0x121 candidates (0x521 on bus 1) replace the Hydra's 0x121 on its way to the
VCU, up or down, within -3.5..+1.5 m/s^2 and a per-frame step, while ACC is Active and the Hydra isn't asking the
ESP for an emergency stop.
"""
import unittest

import opendbc.safety.tests.common as common
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py

OLD_LONG_CONTROL = 1   # the removed alpha longitudinal bit: does nothing now
AUTOSPEED = 4
FRAME_US = 10_000


def raw(accel):
  return round((accel + 16) / 0.0004882)


def accel_frame(ctr, accel, vld=1, rflag=0, tag=0):
  """An 0x121-shaped payload. byte 1 = AccelVld (bits 5-4) + alive; bytes 2-3 = AccelReq;
  byte 4 = SecOC wire counter + reset flag; byte 5 is a marker to tell whose payload went out."""
  r = raw(accel)
  d = [0] * 8
  d[1] = ((vld & 0x3) << 4) | (ctr % 15)
  d[2], d[3] = (r >> 8) & 0xFF, r & 0xFF
  d[4] = (((ctr & 0x3F) << 2) | (rflag & 3)) & 0xFF
  d[5] = tag & 0xFF
  return bytes(d)


def emergency_frame(hba=0, jerk=0, prefill=0, aeb=0):
  """An ADAS_0x118-shaped payload: HBAReq 26|3, JerkReq 33|2, BrkPrefillReq 37|2, AEB_ActvTyp 43|4."""
  d = [0] * 8
  d[3] = hba & 0x07
  d[4] = (jerk & 0x03) | ((prefill & 0x03) << 4)
  d[5] = aeb & 0x0F
  return bytes(d)


class TestFiskerAutospeed(unittest.TestCase):
  def setUp(self):
    self.safety = libsafety_py.libsafety
    self._init(AUTOSPEED)

  def _init(self, param, acc_state=3):
    self.t = 1_000_000
    self.ctr = 10
    self.safety.set_safety_hooks(CarParams.SafetyModel.fisker, param)
    self.safety.init_tests()
    self.safety.set_timer(self.t)   # after init_tests, which zeroes it
    dat = bytearray(8)
    dat[4] = acc_state & 0x0F   # ADAS_Sts_ACC_ICC
    self.safety.safety_rx_hook(common.make_msg(2, 0x313, dat=bytes(dat)))

  def _cand(self, accel, ctr=None, **kw):
    ctr = self.ctr if ctr is None else ctr
    return self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x521, 1, accel_frame(ctr, accel, tag=0xC0, **kw)))

  def _hydra(self, accel, **kw):
    """The Hydra's frame for the current counter on its way to the VCU: (emitted, accel the VCU gets, ours)."""
    pkt = libsafety_py.make_CANPacket(0x121, 2, accel_frame(self.ctr, accel, tag=0xAA, **kw))
    emit = self.safety.safety_fwd_modify_hook(pkt)
    got = ((pkt.data[2] << 8) | pkt.data[3]) * 0.0004882 - 16
    return emit, round(got, 2), pkt.data[5] == 0xC0

  def _emergency(self, **kw):
    pkt = libsafety_py.make_CANPacket(0x118, 2, emergency_frame(**kw))
    self.assertTrue(self.safety.safety_fwd_modify_hook(pkt))

  def _next(self):
    self.ctr += 1
    self.t += FRAME_US
    self.safety.set_timer(self.t)

  def _step(self, hydra, cand, **kw):
    """One 10 ms cycle: our candidate for this counter (unless None), then the Hydra's frame."""
    if cand is not None:
      self._cand(cand)
    result = self._hydra(hydra, **kw)
    self._next()
    return result

  def _ramp_to(self, hydra, target):
    """The Hydra's frames at a steady request, then ours ramping from it at 0.05 per frame to target."""
    self._step(hydra, None)
    accel = hydra
    while abs(accel - target) > 1e-6:
      accel = max(target, accel - 0.05) if target < accel else min(target, accel + 0.05)
      emit, got, ours = self._step(hydra, accel)
      self.assertTrue(emit and ours)
      self.assertAlmostEqual(got, accel, places=2)

  def test_candidates_never_transmitted(self):
    self.assertFalse(self._cand(-1.0))

  def test_candidates_rejected_without_flag(self):
    for param in (0, OLD_LONG_CONTROL):
      with self.subTest(param=param):
        self._init(param)
        self._step(0.5, None)
        emit, got, ours = self._step(0.5, 0.45)
        self.assertTrue(emit)
        self.assertFalse(ours)
        self.assertEqual(got, 0.5)

  def test_old_long_bit_no_direct_accel(self):
    # the old alpha longitudinal's own 0x121/0x117/0x118 aren't in any TX list any more
    for param in (OLD_LONG_CONTROL, AUTOSPEED, OLD_LONG_CONTROL | AUTOSPEED):
      self._init(param)
      self.safety.set_controls_allowed(True)
      for addr in (0x121, 0x117, 0x118):
        with self.subTest(param=param, addr=hex(addr)):
          self.assertFalse(self.safety.safety_tx_hook(common.make_msg(0, addr, dat=accel_frame(self.ctr, 0.0))))

  def test_lowers_hydra_request(self):
    self._ramp_to(1.0, -1.5)
    emit, got, ours = self._step(1.0, -1.5)
    self.assertTrue(emit and ours)
    self.assertEqual(got, -1.5)

  def test_raises_hydra_request(self):
    self._ramp_to(-0.5, 0.8)
    emit, got, ours = self._step(-1.0, 0.8)
    self.assertTrue(emit and ours, "above the Hydra's request too, even while it slows")
    self.assertEqual(got, 0.8)

  def test_first_frame_never_replaced(self):
    emit, got, ours = self._step(0.5, 0.45)
    self.assertTrue(emit)
    self.assertFalse(ours, "nothing to step from before the Hydra's first frame")

  def test_limits(self):
    self._ramp_to(1.4, 1.5)
    self.assertFalse(self._step(1.4, 1.55)[2], "above +1.5 m/s^2 the Hydra's own frame goes through")
    self._init(AUTOSPEED)
    self._ramp_to(-3.4, -3.5)
    emit, got, ours = self._step(-3.4, -3.55)
    self.assertTrue(emit)
    self.assertFalse(ours, "below -3.5 m/s^2 the Hydra's own frame goes through")
    self.assertEqual(got, -3.4)

  def test_step_limit(self):
    self._step(0.5, None)
    self.assertFalse(self._step(0.5, 0.35)[2], "more than 0.1 m/s^2 from the last value in one frame is a jump")
    self.assertFalse(self._step(0.5, 0.65)[2], "both ways")
    self.assertTrue(self._step(0.5, 0.42)[2])
    self.assertFalse(self._step(0.5, 0.3)[2])
    self.assertTrue(self._step(0.5, 0.34)[2], "steps on from our last value, not from the Hydra's frame in between")
    self.assertTrue(self._step(0.5, 0.43)[2])

  def test_follows_ours_whatever_the_hydra_does(self):
    self._ramp_to(0.0, -1.0)
    for hydra in (0.5, 1.0, -1.4, -0.5):
      emit, got, ours = self._step(hydra, -1.0)
      self.assertTrue(ours)
      self.assertEqual(got, -1.0)

  def test_never_brakes_less_than_the_hydra_braking_hard(self):
    # route 0000008d: the Hydra at -3.5 for a nearly stopped car, Autospeed still at -2.7
    self._ramp_to(-1.0, -1.2)
    self.assertTrue(self._step(-1.45, -1.25)[2], "the Hydra not braking hard: ours")
    self.assertTrue(self._step(-1.6, -1.35)[2], "braking hard but within 0.3 m/s^2 of ours: ours")
    emit, got, ours = self._step(-2.9, -1.45)
    self.assertTrue(emit)
    self.assertFalse(ours, "braking hard and harder than ours: the Hydra's own frame")
    self.assertEqual(got, -2.9)
    self.assertTrue(self._step(-2.9, -2.85)[2], "ours again once it brakes as hard, within a step of the Hydra's")

  def test_emergency_hands_back(self):
    for kw in ({"aeb": 1}, {"prefill": 1}, {"jerk": 1}, {"hba": 2}):
      with self.subTest(**kw):
        self._init(AUTOSPEED)
        self._ramp_to(0.0, -0.5)
        self._emergency(**kw)
        emit, got, ours = self._step(-3.0, -0.5)
        self.assertTrue(emit)
        self.assertFalse(ours, "an AEB, pre-fill, jerk or brake-assist request: the Hydra's own frame")
        self.assertEqual(got, -3.0)
        for _ in range(95):
          self.assertFalse(self._step(-0.5, -0.5)[2], "for a second after it")
        for _ in range(10):
          self._step(-0.5, None)
        self.assertTrue(self._step(-0.5, -0.5)[2], "and back in after that")

  def test_no_emergency_frame(self):
    self._ramp_to(0.0, -0.5)
    self._emergency()
    self.assertTrue(self._step(0.0, -0.5)[2], "a 0x118 with nothing requested changes nothing")

  def test_missed_frames_resume(self):
    self._ramp_to(1.0, -1.0)
    for _ in range(5):
      emit, got, ours = self._step(1.0, None)
      self.assertTrue(emit)
      self.assertEqual(got, 1.0)
    self.assertTrue(self._step(1.0, -1.0)[2], "a short miss resumes at the same level")

  def test_long_miss_must_ramp_again(self):
    self._ramp_to(1.0, -1.0)
    for _ in range(26):
      self._step(1.0, None)
    self.assertFalse(self._step(1.0, -1.0)[2])
    self.assertTrue(self._step(1.0, 0.95)[2])

  def test_only_while_acc_active(self):
    for state in (0, 2, 4, 7, 8, 9, 10):
      with self.subTest(state=state):
        self._init(AUTOSPEED, acc_state=state)
        self._step(0.5, None)
        self.assertFalse(self._step(0.5, 0.45)[2])

  def test_moves_off_from_the_standstill_wait(self):
    # ACC_ICC 5 and 6 (wait) and 11 (go prompt): the ADAS holds the car and waits for the driver; Autospeed moves off itself
    for state in (5, 6, 11):
      with self.subTest(state=state):
        self._init(AUTOSPEED, acc_state=state)
        self._ramp_to(-0.3, -0.4)
        self._ramp_to(-0.3, 0.8)
        emit, got, ours = self._step(-0.3, 0.8)
        self.assertTrue(emit and ours)
        self.assertEqual(got, 0.8)

  def test_not_without_controls_allowed(self):
    self._step(0.5, None)
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._step(0.5, 0.45)[2])

  def test_both_frames_valid(self):
    self._step(0.5, None)
    self.assertFalse(self._step(0.5, 0.45, vld=0)[2], "the Hydra's request isn't valid")
    self._cand(0.45, vld=0)
    self.assertFalse(self._hydra(0.5)[2], "our candidate isn't valid")

  def test_counters_must_match(self):
    self._step(0.5, None)
    self._cand(0.45, ctr=self.ctr + 1)
    emit, got, ours = self._hydra(0.5)
    self.assertTrue(emit, "no candidate for this counter: the Hydra's frame, never a gap")
    self.assertFalse(ours)
    self._cand(0.45, rflag=1)
    self.assertFalse(self._hydra(0.5)[2])

  def test_stale_candidate(self):
    self._step(0.5, None)
    self._cand(0.45)
    self.safety.set_timer(self.t + 70_000)
    self.assertFalse(self._hydra(0.5)[2])

  def test_timer_wrap_does_not_revive_a_candidate(self):
    self._step(0.5, None)
    t_cand, ctr = self.t, self.ctr
    self.assertTrue(self._step(0.5, 0.45)[2])
    self._cand(0.45)
    for _ in range(64):   # wheel speeds sweep every wire counter: fresh candidates stay
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(0x115, 0, bytes(8)))
    self.assertTrue(self._hydra(0.45)[2])
    for _ in range(10):   # our candidates stop, the Hydra's frames go on
      self._step(0.45, None)
    for _ in range(64):   # wheel speeds: every wire counter's stale candidates emptied
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(0x115, 0, bytes(8)))
    # 2^32 us (71.6 min) on, the 32-bit timer is back just past our candidate, with the Hydra on its counter again
    self.ctr = ctr
    self.safety.set_timer((t_cand + 2**32 + 1000) % 2**32)
    self.assertFalse(self._hydra(0.45)[2])

  def test_steering_substitution_unaffected(self):
    # an 0x121 candidate doesn't arm the 0x1D0 substitution
    self._cand(0.45)
    pkt = libsafety_py.make_CANPacket(0x1D0, 2, accel_frame(self.ctr, 0.0, tag=0xAA))
    self.assertTrue(self.safety.safety_fwd_modify_hook(pkt))
    self.assertEqual(pkt.data[5], 0xAA)


def crc8_j1850(data_id, data):
  def shift(c):
    for _ in range(8):
      c = ((c << 1) ^ 0x1D) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c
  c = shift(data_id)
  for b in data:
    c = shift(c ^ b)
  return c


def vcu_0x214(aps=0, gear=4, alive=3):
  """A VCU_0x214-shaped payload as the comma sees it on ADASBUS (route 0000008e): APSPerc 55|8 (byte 6),
  GearSig 27|4, alive counter 11|4, E2E DataID 18 over bytes 1-7, SecOC bytes zero."""
  d = bytearray.fromhex("003054540004000000000000ffffffff")
  d[1] = (d[1] & 0xF0) | (alive & 0x0F)
  d[3] = (d[3] & 0xF0) | (gear & 0x0F)
  d[6] = aps
  d[0] = crc8_j1850(18, d[1:8])
  return bytes(d)


def vcu_0x1ba(aps=0, grdt=0, alive=3):
  """A VCU_0x1BA-shaped payload (route 0000008e): DrvrAPSPerc 16|8 (byte 2), DrvrAPSGrdt 56|8 (byte 7),
  alive counter 11|4, E2E DataID 0x75 over bytes 1-7."""
  d = bytearray.fromhex("008000a180000000")
  d[1] = (d[1] & 0xF0) | (alive & 0x0F)
  d[2] = aps
  d[7] = grdt
  d[0] = crc8_j1850(0x75, d[1:8])
  return bytes(d)


class TestFiskerGoTap(TestFiskerAutospeed):
  """Autospeed moving off from the ADAS's standstill wait (5, 6) or go prompt (11): the ADAS's copy of 0x214 shows a
  short throttle tap, so the ACC leaves the wait instead of dropping out once the car moves (route 00000090)."""
  def setUp(self):
    super().setUp()
    self._init(AUTOSPEED, acc_state=11)

  def _autospeed_on(self):
    self.assertFalse(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x614, 1, bytes(8))))

  def _vcu(self, **kw):
    """0x214 on its way to the ADAS: (APSPerc the ADAS gets, checksum ok)."""
    pkt = libsafety_py.make_CANPacket(0x214, 0, vcu_0x214(**kw))
    self.assertTrue(self.safety.safety_fwd_modify_hook(pkt))
    d = bytes(pkt.data[0:16])
    return d[6], d[0] == crc8_j1850(18, d[1:8])

  def _vcu_1ba(self, aps=0):
    """0x1BA on its way to the ADAS: (DrvrAPSPerc, DrvrAPSGrdt, checksum ok)."""
    pkt = libsafety_py.make_CANPacket(0x1BA, 0, vcu_0x1ba(aps=aps))
    self.assertTrue(self.safety.safety_fwd_modify_hook(pkt))
    d = bytes(pkt.data[0:8])
    return d[2], d[7], d[0] == crc8_j1850(0x75, d[1:8])

  def _cycle(self, cand, autospeed=True, **kw):
    """One 10 ms cycle: Autospeed on, our candidate, the Hydra's 0x121 (at -0.3), then the VCU's 0x214 and 0x1BA."""
    if autospeed:
      self._autospeed_on()
    self._cand(cand)
    self._hydra(-0.3)
    out = self._vcu(**kw)
    self.last_1ba = self._vcu_1ba(aps=kw.get('aps', 0))
    self._next()
    return out

  def test_tap_on_0x1ba_too(self):
    self._autospeed_on()
    self._ramp_to(-0.3, -0.4)
    seen, accel = [], -0.4
    for _ in range(60):
      accel = min(0.8, accel + 0.05)
      aps214 = self._cycle(accel)[0]
      seen.append((aps214,) + self.last_1ba)
    tap = [x for x in seen if x[0] == 12]
    self.assertEqual(len(tap), 15)
    self.assertTrue(all(x[1] == 12 and x[3] for x in tap), "0x1BA shows the same tap, checksum redone")
    self.assertEqual([x[2] for x in tap[:5]], [4] * 5, "a rising gradient for 50 ms")
    self.assertTrue(all(x[2] == 0 for x in tap[5:]))
    self.assertTrue(all(x[1] == 0 for x in seen if x[0] == 0), "no 0x1BA change outside the tap")

  def _stopped_then_pull(self, **kw):
    """Holding at -0.4, then ramping to +0.8; the APSPerc the ADAS got each frame of the ramp."""
    self._autospeed_on()
    self._ramp_to(-0.3, -0.4)
    out, accel = [], -0.4
    while accel < 0.8 - 1e-6:
      accel = min(0.8, accel + 0.05)
      out.append(self._cycle(accel, **kw))
    out += [self._cycle(0.8, **kw) for _ in range(30)]
    return out

  def test_tap_when_pulling_away(self):
    for state in (5, 6, 11):
      with self.subTest(state=state):
        self._init(AUTOSPEED, acc_state=state)
        out = self._stopped_then_pull()
        taps = [aps for aps, _ in out]
        self.assertTrue(all(ok for _, ok in out), "checksum redone")
        first = taps.index(12)
        self.assertEqual(taps[first:first + 15], [12] * 15, "150 ms")
        self.assertTrue(all(a == 0 for a in taps[:first]), "nothing while holding")
        self.assertEqual(taps[first + 15], 0)

  def test_no_tap_while_holding(self):
    self._autospeed_on()
    self._ramp_to(-0.3, -0.4)
    for _ in range(50):
      self.assertEqual(self._cycle(-0.4)[0], 0)
    for _ in range(50):
      self.assertEqual(self._cycle(0.1)[0], 0, "a small positive request isn't pulling away")

  def test_once_a_second(self):
    taps = [aps for aps, _ in self._stopped_then_pull()] + [self._cycle(0.8)[0] for _ in range(150)]
    starts = [i for i in range(1, len(taps)) if taps[i] == 12 and taps[i - 1] == 0]
    self.assertEqual(len(starts), 2, "taps again while the ADAS still waits")
    self.assertIn(starts[1] - starts[0], (100, 101), "no sooner than 1 s after the first")

  def test_no_tap_once_active(self):
    self._init(AUTOSPEED, acc_state=3)
    self.assertNotIn(12, [aps for aps, _ in self._stopped_then_pull()])

  def test_no_tap_with_autospeed_off(self):
    self._autospeed_on()
    self._ramp_to(-0.3, -0.4)
    self.t += 600_000
    self.safety.set_timer(self.t)
    for accel in (-0.3, -0.2, -0.1, 0.0, 0.1, 0.2, 0.3, 0.4, 0.5):
      self.assertEqual(self._cycle(accel, autospeed=False)[0], 0)

  def test_no_tap_out_of_forward_gear(self):
    for gear in (1, 2, 3):   # P R N
      with self.subTest(gear=gear):
        self._init(AUTOSPEED, acc_state=11)
        self.assertNotIn(12, [aps for aps, _ in self._stopped_then_pull(gear=gear)])

  def test_no_tap_with_brake(self):
    self._autospeed_on()
    self._ramp_to(-0.3, -0.4)
    d = bytearray(8)
    d[1] = 0x40
    self.safety.safety_rx_hook(common.make_msg(0, 0x318, dat=bytes(d)))
    for accel in (0.0, 0.3, 0.5, 0.8):
      self.assertEqual(self._cycle(accel)[0], 0)

  def test_real_pedal_passes(self):
    out = self._stopped_then_pull(aps=40)
    self.assertTrue(all(aps == 40 for aps, _ in out), "the driver's own press is never lowered")


if __name__ == "__main__":
  unittest.main()
