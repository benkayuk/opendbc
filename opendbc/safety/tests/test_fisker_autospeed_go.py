#!/usr/bin/env python3
"""
Fisker Autospeed moving off from the ACC's standstill wait (ADAS_Sts_ACC_ICC 5): while sunnypilot wants to go it
sends a resume request (0x614 on bus 1, never transmitted), and the panda presses the right roller on MFS_0x514
(bus 0 -> ADAS) for 2 frames, then waits 1 s before another.
"""
import unittest
from opendbc.car.structs import CarParams
from opendbc.car.fisker.fiskercan import fisker_plain_checksum
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_fisker_roll_resume import _0x514, _out

AUTOSPEED = 4
ACC_ACTIVE, ACC_STANDSTILL = 3, 5
FRAME_US = 50_000   # 0x514 is 20 Hz


class TestFiskerAutospeedGo(unittest.TestCase):
  def setUp(self):
    self._init(AUTOSPEED)

  def _init(self, param):
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.fisker, param)
    self.safety.init_tests()
    self.t = 1_000_000
    self.safety.set_timer(self.t)
    self._acc(ACC_STANDSTILL)
    self.safety.set_controls_allowed(True)

  def _acc(self, state):
    d = bytearray(8)
    d[4] = state & 0x0F
    self.safety.safety_rx_hook(libsafety_py.make_CANPacket(0x313, 2, bytes(d)))

  def _brake(self, on):
    d = bytearray(8)
    d[1] = 0x40 if on else 0
    for _ in range(6):
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(0x318, 0, bytes(d)))

  def _request(self):
    return self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x614, 1, b"\x01" + bytes(7)))

  def _frame(self, request=True, **btn):
    """One 0x514 frame (50 ms), with the request sent just before it: what the ADAS gets."""
    if request:
      self.assertFalse(self._request(), "the request is never transmitted")
    pkt = libsafety_py.make_CANPacket(0x514, 0, _0x514(**btn))
    self.assertTrue(self.safety.safety_fwd_modify_hook(pkt))
    out = bytes(pkt.data[0:8])
    self.assertEqual(out[0], fisker_plain_checksum(0x514, out), "checksum must stay valid")
    self.t += FRAME_US
    self.safety.set_timer(self.t)
    return _out(out)

  def presses(self, n, **kw):
    return [self._frame(**kw)["press"] for _ in range(n)]

  def test_press_then_wait(self):
    out = self.presses(45)
    self.assertEqual(out[:2], [1, 1], "a 100 ms press")
    self.assertEqual(out[2:22], [0] * 20, "then a second before another")
    self.assertEqual(out[22:24], [1, 1])
    self.assertEqual(sum(out), 5)

  def test_no_press_without_request(self):
    self.assertEqual(self.presses(5, request=False), [0] * 5)

  def test_stale_request(self):
    self.assertFalse(self._request())
    self.t += 150_000
    self.safety.set_timer(self.t)
    self.assertEqual(self.presses(3, request=False), [0] * 3)

  def test_only_at_the_standstill_wait(self):
    for state in (0, 2, ACC_ACTIVE, 4, 6, 7, 11):
      with self.subTest(state=state):
        self._init(AUTOSPEED)
        self._acc(state)
        self.safety.set_controls_allowed(True)
        self.assertEqual(self.presses(3), [0] * 3)

  def test_not_without_controls_allowed(self):
    self.safety.set_controls_allowed(False)
    self.assertEqual(self.presses(3), [0] * 3)

  def test_not_while_braking(self):
    self._brake(True)
    self.assertEqual(self.presses(3), [0] * 3)

  def test_not_without_the_flag(self):
    self._init(0)
    self.assertFalse(self._request(), "not in the TX list without Autospeed")
    self.assertEqual(self.presses(3, request=False), [0] * 3)

  def test_driver_buttons_win(self):
    for btn in ({"north": 1}, {"east": 1}, {"up": 1}, {"dn": 1}):
      with self.subTest(**btn):
        self._init(AUTOSPEED)
        out = self._frame(**btn)
        self.assertEqual(out["press"], 0)
        self.assertEqual({k: v for k, v in out.items() if k in btn}, btn, "the driver's button goes through as it was")

  def test_drivers_own_press_still_cancels(self):
    # a press of the driver's own with ACC engaged reaches the ADAS as North (cancel), as before
    out = self._frame(request=False, press=1)
    self.assertEqual(out["north"], 1)


if __name__ == "__main__":
  unittest.main()
