#!/usr/bin/env python3
"""
North/East engage ACC at the current speed; the right roller press resumes or cancels (MFS_0x514, bus 0 -> ADAS).

Engaging ACC brings back the last set speed. When North or East is pressed with ACC not engaged, moving at
12 km/h or more and off the brake, the press reaches the ADAS as it is, and once ACC is engaged and the button
is let go the panda adds roller clicks until the set speed (ADAS_AccTrgSpdDisp, 0x31C) matches the car's speed
the dash showed at the press (ICC_DispVehSpd, in ICC_DispVehSpdUnit), not ESP_VehSpd. The car itself does nothing with the roller press, so one
with ACC not engaged reaches the ADAS as North, which engages at the last set speed; one with ACC engaged reaches
the ADAS as North too (cancel).
"""
import unittest
from opendbc.car.structs import CarParams
from opendbc.car.fisker.fiskercan import fisker_plain_checksum
from opendbc.safety.tests.libsafety import libsafety_py

ACC_OFF, ACC_STANDBY, ACC_ACTIVE = 0, 2, 3


def _0x514(press=0, north=0, east=0, up=0, dn=0):
  d = bytearray(8)
  d[1] = 3 << 4
  d[2] = 0x11
  d[3] = (north & 0x03) << 5
  d[4] = (east & 0x03) << 4
  d[5] = ((press & 0x03) << 6) | ((dn & 0x07) << 3) | (up & 0x07)
  d[6] = 0x40
  d[0] = fisker_plain_checksum(0x514, bytes(d))
  return bytes(d)


def _out(d):
  return {"north": (d[3] >> 5) & 3, "east": (d[4] >> 4) & 3, "up": d[5] & 7, "dn": (d[5] >> 3) & 7, "press": (d[5] >> 6) & 3}


class TestFiskerRollResume(unittest.TestCase):
  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.fisker, 0)
    self.safety.init_tests()
    self.acc = ACC_OFF
    self.set = 255
    self._unit(mph=False)
    self._speed(50)

  def _unit(self, mph, dash=0):
    self.mph = mph
    d = bytearray(8)
    d[5] = dash
    d[6] = 1 if mph else 0
    self.assertTrue(self.safety.safety_fwd_modify_hook(libsafety_py.make_CANPacket(0x531, 0, bytes(d))))

  def _speed(self, kph, brake=False, dash=None):
    """ESP_VehSpd at kph; the dash shows dash, or kph in the dash unit (rounded) if not given"""
    if dash is None:
      dash = round(kph / 1.609344) if self.mph else round(kph)
    self._unit(self.mph, dash)
    d = bytearray(8)
    raw = int(kph * 10)
    d[5], d[6] = raw >> 8, raw & 0xFF
    d[1] = 0x40 if brake else 0
    for _ in range(6):
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(0x318, 0, bytes(d)))

  def _acc(self, state):
    self.acc = state
    d = bytearray(8)
    d[4] = state & 0x0F
    self.safety.safety_rx_hook(libsafety_py.make_CANPacket(0x313, 2, bytes(d)))

  def _set(self, v):
    self.set = v
    d = bytearray(8)
    d[2] = v
    pkt = libsafety_py.make_CANPacket(0x31C, 2, bytes(d))
    self.assertTrue(self.safety.safety_fwd_modify_hook(pkt))

  def _fwd(self, d):
    pkt = libsafety_py.make_CANPacket(0x514, 0, d)
    self.assertTrue(self.safety.safety_fwd_modify_hook(pkt))
    out = bytes(pkt.data[0:8])
    self.assertEqual(out[0], fisker_plain_checksum(0x514, out), "checksum must stay valid")
    return out

  def _run(self, frames, btn="north", hold=2, car=True):
    """Press btn for hold frames, then idle; the fake car engages on North/East/roller press (at set 21) and steps the set speed on clicks."""
    outs = []
    self.engaged_from = self.set if self.acc != ACC_ACTIVE else None
    for i in range(frames):
      kw = {btn: 1} if i < hold else {}
      o = _out(self._fwd(_0x514(**kw)))
      outs.append(o)
      if car:
        if (o["north"] or o["east"] or o["press"]) and self.acc != ACC_ACTIVE:
          self._acc(ACC_ACTIVE)   # the set speed shown follows a frame later
        elif self.engaged_from is not None and self.acc == ACC_ACTIVE:
          self._set(21)
          self.engaged_from = None
        elif o["up"]:
          self._set(self.set + 1)
        elif o["dn"]:
          self._set(self.set - 1)
    return outs

  def test_north_engages_at_current_speed(self):
    outs = self._run(80)
    self.assertEqual([o["north"] for o in outs[:3]], [1, 1, 0], "North itself goes to the car untouched")
    self.assertEqual(sum(o["up"] for o in outs), 29)
    self.assertEqual(self.set, 50)
    self.assertEqual(sum(o["dn"] for o in outs), 0)

  def test_east_engages_at_current_speed(self):
    outs = self._run(80, btn="east")
    self.assertEqual([o["east"] for o in outs[:3]], [1, 1, 0])
    self.assertFalse(any(o["north"] for o in outs))
    self.assertEqual(self.set, 50)

  def test_no_clicks_while_button_held(self):
    outs = self._run(100, hold=30)
    self.assertFalse(any(o["up"] for o in outs[:30]))
    self.assertEqual(self.set, 50)

  def test_roller_press_resumes_last_set_speed(self):
    # the car does nothing with the roller press itself (routes 0000008b/8c): the ADAS gets North, which engages at
    # the last set speed, and no clicks follow
    outs = self._run(60, btn="press")
    self.assertEqual([(o["north"], o["press"]) for o in outs[:3]], [(1, 0), (1, 0), (0, 0)])
    self.assertFalse(any(o["up"] or o["dn"] for o in outs))
    self.assertEqual(self.set, 21)

  def test_roller_press_left_alone_when_braking_or_slow(self):
    for speed, brake in ((50, True), (8, False)):
      with self.subTest(speed=speed, brake=brake):
        self.setUp()
        self._speed(speed, brake=brake)
        outs = [_out(self._fwd(_0x514(press=p))) for p in (1, 1, 0)]
        self.assertEqual([(o["north"], o["press"]) for o in outs], [(0, 1), (0, 1), (0, 0)])

  def test_current_speed_in_mph(self):
    self._unit(mph=True)
    self._speed(100)   # 62.1 mph
    self._run(100)
    self.assertEqual(self.set, 62)

  def test_rolls_to_dash_speed_not_esp(self):
    # the dash reads ~5% above ESP_VehSpd: 130 on the dash at 123.6 by ESP must set 130, not 124
    self._speed(123.6, dash=130)
    self._run(400)
    self.assertEqual(self.set, 130)

  def test_nothing_until_dash_speed_seen(self):
    self._speed(50, dash=0)
    outs = self._run(30)
    self.assertFalse(any(o["up"] or o["dn"] for o in outs))

  def test_rolls_down_when_engaged_above(self):
    self._speed(20)
    self._run(40)
    self.assertEqual(self.set, 20)

  def test_nothing_until_dash_unit_known(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.fisker, 0)
    self.safety.init_tests()
    d = bytearray(8)
    d[5], d[6] = 1, 0xF4   # ESP_VehSpd 50 km/h, but no 0x531 yet
    for _ in range(6):
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(0x318, 0, bytes(d)))
    outs = self._run(30)
    self.assertFalse(any(o["up"] or o["dn"] for o in outs))

  def test_north_while_engaged_untouched(self):
    self._acc(ACC_ACTIVE)
    self._set(30)
    outs = [_out(self._fwd(_0x514(north=n))) for n in (1, 1, 0, 0)]
    self.assertEqual([o["north"] for o in outs], [1, 1, 0, 0])
    self.assertFalse(any(o["up"] or o["dn"] for o in outs))

  def test_press_while_engaged_cancels(self):
    self._acc(ACC_ACTIVE)
    self._set(30)
    outs = [_out(self._fwd(_0x514(press=p))) for p in (1, 1, 1, 0, 0)]
    self.assertEqual([o["north"] for o in outs], [1, 1, 1, 0, 0])
    self.assertFalse(any(o["up"] or o["dn"] for o in outs))
    # ACC dropping mid-press doesn't turn the rest of it into a resume
    self._fwd(_0x514(press=1))
    self._acc(ACC_STANDBY)
    self.assertEqual(_out(self._fwd(_0x514(press=1)))["north"], 1)
    self.assertEqual(_out(self._fwd(_0x514()))["north"], 0)

  def test_cancel_then_north(self):
    self._acc(ACC_ACTIVE)
    self._set(40)
    self._fwd(_0x514(press=1))
    self._fwd(_0x514())
    self._acc(ACC_STANDBY)
    self._run(80)
    self.assertEqual(self.set, 50)

  def test_nothing_when_slow_or_braking(self):
    self._speed(8)
    self.assertFalse(any(o["up"] for o in self._run(40)))
    self._acc(ACC_STANDBY)
    self._speed(50, brake=True)
    self.assertFalse(any(o["up"] for o in self._run(40)))

  def test_gives_up_if_acc_never_engages(self):
    outs = self._run(40, car=False)
    self.assertFalse(any(o["up"] for o in outs))
    self._acc(ACC_ACTIVE)   # engaging long after doesn't start the clicks
    self.assertFalse(any(o["up"] for o in [_out(self._fwd(_0x514())) for _ in range(20)]))

  def test_brake_stops_the_clicks(self):
    self._run(8)
    self._speed(50, brake=True)
    before = self.set
    outs = [_out(self._fwd(_0x514())) for _ in range(30)]
    self.assertFalse(any(o["up"] for o in outs))
    self.assertLess(before, 50)

  def test_other_button_stops_the_clicks(self):
    self._run(8)
    self._fwd(_0x514(press=1))
    before = self.set
    for _ in range(20):
      self.assertEqual(_out(self._fwd(_0x514()))["up"], 0)
    self.assertEqual(self.set, before)


if __name__ == "__main__":
  unittest.main()
