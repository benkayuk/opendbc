#!/usr/bin/env python3
"""
Panda-side proof for the Fisker 0x1D0 SecOC candidate-substitution (race-free handover).

openpilot ships a window of fully-stamped 0x1D0 payloads as 0x5D0 addressed to bus 1.
Panda buffers them keyed by on-wire counter+reset-flag (byte 4) and then rejects them (bus 1
is the MRR's receive-only link, so nothing is ever transmitted there). Instead of forwarding
OEM's own bus-2 0x1D0 to the EPS, substitutes our candidate that matches OEM's CURRENT
byte 4 (fisker_fwd_modify). The EPS therefore rides OEM's own counter with our angle, so
there is no duplicate/backward value at engage or disengage. This test exercises that logic
directly through libsafety.
"""

import unittest
from opendbc.safety.tests.libsafety import libsafety_py

SAFETY_FISKER = 39
ANGLE_ZERO = 12480  # FISKER_ANGLE_ZERO_CAN -> 0 deg
ARM_US = 60000


def _frame(full, angle_raw=ANGLE_ZERO, rflag=0, tag=0, alive=0):
  """An 0x1D0-shaped payload. byte4 = (wire<<2)|rflag; byte1 low nibble = E2E alive;
  byte5 is a test marker so we can tell whose payload the EPS would receive."""
  wire = full & 0x3F
  d = [0] * 8
  d[1] = alive & 0x0F
  d[2] = (angle_raw >> 8) & 0xFF
  d[3] = angle_raw & 0xFF
  d[4] = ((wire << 2) | (rflag & 3)) & 0xFF
  d[5] = tag & 0xFF
  return d


def _wheel_speed(safety, n=1):
  """ESP_0x115 frames (100 Hz on the car): each one shuts the windows that have run out (fisker_close_windows)."""
  for _ in range(n):
    safety.safety_rx_hook(libsafety_py.make_CANPacket(0x115, 0, bytes(8)))


class TestFiskerSecOCCandidate(unittest.TestCase):
  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(SAFETY_FISKER, 0)
    self.safety.set_controls_allowed(True)
    self.safety.set_timer(1_000_000)

  def _cand(self, full, **kw):
    return self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x5D0, 1, bytes(_frame(full, **kw))))

  def _oem(self, full, **kw):
    pkt = libsafety_py.make_CANPacket(0x1D0, 2, bytes(_frame(full, **kw)))
    emit = self.safety.safety_fwd_modify_hook(pkt)
    return emit, pkt

  def test_candidates_never_transmitted(self):
    for c in range(10, 15):
      self.assertFalse(self._cand(c, tag=c), "candidates must be buffered, never put on bus 1 (MRR link)")

  def test_armed_substitution(self):
    for c in range(10, 15):
      self._cand(c, tag=c)
    emit, pkt = self._oem(12, tag=0xAA)
    self.assertTrue(emit)
    self.assertEqual(pkt.data[5], 12, "OEM payload should be replaced by our candidate for counter 12")

  def test_no_candidate_drops(self):
    for c in range(10, 15):
      self._cand(c, tag=c)
    emit, _ = self._oem(20, tag=0xAA)   # 20 not buffered
    self.assertFalse(emit, "armed but no matching candidate must drop (gap), never emit a wrong frame")

  def test_wrong_reset_window_drops(self):
    self._cand(12, rflag=0, tag=12)
    emit, _ = self._oem(12, rflag=1, tag=0xAA)  # same wire, different reset flag
    self.assertFalse(emit, "a candidate from the wrong GW-reset window must not be emitted")

  def test_wrong_alive_drops(self):
    self._cand(12, alive=3, tag=12)
    emit, _ = self._oem(12, alive=4, tag=0xAA)  # same byte 4, different alive counter
    self.assertFalse(emit, "a candidate stamped for another alive counter must not be emitted")

  def test_alive_variants_for_next_window(self):
    # Pre-stamped first counters of the next GW reset window: one variant per possible
    # end of the current window, i.e. per possible alive counter. Panda keeps them all
    # and emits the one matching OEM's frame.
    for alive in (5, 6, 7):
      self._cand(1, rflag=2, alive=alive, tag=0x50 + alive)
    for alive in (7, 5, 6):
      emit, pkt = self._oem(1, rflag=2, alive=alive, tag=0xAA)
      self.assertTrue(emit)
      self.assertEqual(pkt.data[5], 0x50 + alive)

  def test_resent_candidate_replaces_its_own_slot(self):
    # The same (counter, alive) arriving again each tick refreshes in place instead of
    # pushing the other variants out.
    for alive in (5, 6, 7):
      self._cand(1, rflag=2, alive=alive, tag=0x50 + alive)
    for _ in range(10):
      self._cand(1, rflag=2, alive=5, tag=0x55)
    for alive in (5, 6, 7):
      emit, _ = self._oem(1, rflag=2, alive=alive, tag=0xAA)
      self.assertTrue(emit)

  def test_full_slots_evict_oldest(self):
    for i, alive in enumerate((1, 2, 3, 4, 5)):
      self.safety.set_timer(1_000_000 + i * 1000)
      self._cand(1, rflag=2, alive=alive, tag=0x50 + alive)
    emit, _ = self._oem(1, rflag=2, alive=1, tag=0xAA)
    self.assertFalse(emit, "the oldest variant makes room once every slot is fresh")
    for alive in (2, 3, 4, 5):
      emit, pkt = self._oem(1, rflag=2, alive=alive, tag=0xAA)
      self.assertTrue(emit)
      self.assertEqual(pkt.data[5], 0x50 + alive)

  def test_full_slots_evict_oldest_not_first(self):
    for i, alive in enumerate((1, 2, 3, 4)):
      self.safety.set_timer(1_000_000 + i * 1000)
      self._cand(1, rflag=2, alive=alive, tag=0x50 + alive)
    self.safety.set_timer(1_005_000)
    self._cand(1, rflag=2, alive=1, tag=0x51)   # refresh the first slot: the second is now oldest
    self._cand(1, rflag=2, alive=5, tag=0x55)
    emit, _ = self._oem(1, rflag=2, alive=2, tag=0xAA)
    self.assertFalse(emit, "the oldest variant is evicted, wherever it sits")
    for alive in (1, 3, 4, 5):
      emit, pkt = self._oem(1, rflag=2, alive=alive, tag=0xAA)
      self.assertTrue(emit)
      self.assertEqual(pkt.data[5], 0x50 + alive)

  def test_stale_variant_not_emitted(self):
    self._cand(1, rflag=2, alive=5, tag=0x55)
    self.safety.set_timer(1_000_000 + 40000)
    self._cand(30, tag=30)  # keeps substitution armed
    self.safety.set_timer(1_000_000 + 70000)
    emit, _ = self._oem(1, rflag=2, alive=5, tag=0xAA)
    self.assertFalse(emit, "a candidate older than the freshness window must not be emitted")

  def test_disarmed_passthrough(self):
    self._cand(12, tag=12)
    self.safety.set_timer(1_000_000 + 4 * ARM_US)   # let the candidate go stale
    emit, pkt = self._oem(12, tag=0xAA)
    self.assertTrue(emit)
    self.assertEqual(pkt.data[5], 0xAA, "disarmed must forward OEM's own 0x1D0 unchanged (seamless disengage)")

  def test_timer_wrap_does_not_revive_candidates(self):
    self._cand(12, tag=12)
    self.safety.set_timer(1_000_000 + 4 * ARM_US)
    emit, pkt = self._oem(12, tag=0xAA)
    self.assertEqual((emit, pkt.data[5]), (True, 0xAA))
    _wheel_speed(self.safety, 64)   # every wire counter's stale candidates emptied
    # 2^32 us (71.6 min) on, the 32-bit timer is back just past the candidate
    self.safety.set_timer((1_000_000 + 2**32 + 1000) % 2**32)
    emit, pkt = self._oem(12, tag=0xAA)
    self.assertTrue(emit)
    self.assertEqual(pkt.data[5], 0xAA, "a candidate from before the wrap must stay gone")

  def test_wheel_speed_frames_sweep_counters_in_order(self):
    # one wire counter per wheel-speed frame from 0 up: two frames after init empty counters 0 and 1
    t0 = 1_000_000
    self._cand(1, tag=0x55)
    self.safety.set_timer(t0 + 4 * ARM_US)
    _wheel_speed(self.safety, 2)
    # 2^32 us (71.6 min) on, armed again by a candidate on another counter
    self.safety.set_timer((t0 + 2**32 + 1000) % 2**32)
    self._cand(5, tag=5)
    emit, _ = self._oem(1, tag=0xAA)
    self.assertFalse(emit, "counter 1's candidate was emptied by the second sweep")

  def test_stale_variant_not_revived_while_armed_across_timer_wrap(self):
    # openpilot steers for the timer's whole 71.6 min wrap, never re-sending one variant of counter 1
    t0 = 1_000_000
    self._cand(1, tag=1)                          # refreshed below, so the second variant sits behind it
    self._cand(1, rflag=2, alive=5, tag=0x55)
    frames = [_frame(full, tag=full) for full in range(64)]
    for i, t in enumerate(range(t0 + 50_000, t0 + 2**32, 50_000)):
      self.safety.set_timer(t % 2**32)
      self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x5D0, 1, bytes(frames[i % 64])))
      _wheel_speed(self.safety)
    self.safety.set_timer((t0 + 2**32 + 1000) % 2**32)
    emit, _ = self._oem(1, rflag=2, alive=5, tag=0xAA)
    self.assertFalse(emit, "the variant from 71.6 min ago must not look fresh again")

  def test_bad_angle_candidate_dropped(self):
    self._cand(12, angle_raw=ANGLE_ZERO + 5000, tag=12)  # over the rate limit
    emit, _ = self._oem(12, tag=0xAA)
    self.assertFalse(emit, "a candidate that fails the angle-rate check must never reach the EPS")


if __name__ == "__main__":
  unittest.main()
