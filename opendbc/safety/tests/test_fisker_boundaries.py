#!/usr/bin/env python3
"""
Exact limits and corner cases of the Fisker mode: the last value on each side of every threshold, windows at
the microsecond they shut, the candidate pool's slot choice, and each rewritten message on the wrong bus.
"""
import unittest

import opendbc.safety.tests.common as common
from opendbc.car.structs import CarParams
from opendbc.car.fisker.fiskercan import fisker_plain_checksum
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_fisker_autospeed import crc8_j1850, vcu_0x1ba, vcu_0x214

BASIC_CRUISE = 1   # safety param sp
AUTOSPEED = 4

ACCEL_STEP = 205
ACCEL_MAX = 35846
ACCEL_MIN = 25604
HARD_BRAKE = 29701
BRAKE_MARGIN = 615
GO_TAP_ACCEL = 33183
TAP = 12

ANGLE_ZERO = 12480
T0 = 1_000_000


class FiskerTest(unittest.TestCase):
  def setUp(self):
    self.safety = libsafety_py.libsafety
    self._init()

  def tearDown(self):
    self.safety.set_current_safety_param_sp(0)   # libsafety is shared: leave the other tests the default

  def _init(self, param=0, param_sp=0):
    self.safety.set_current_safety_param_sp(param_sp)
    self.safety.set_safety_hooks(CarParams.SafetyModel.fisker, param)
    self.safety.init_tests()
    self._time(T0)

  def _time(self, t):
    self.t = t
    self.safety.set_timer(t % 2**32)

  def _rx(self, addr, bus, dat):
    self.safety.safety_rx_hook(common.make_msg(bus, addr, dat=bytes(dat)))

  def _tx(self, addr, bus, dat):
    return self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, bytes(dat)))

  def _fwd(self, addr, bus, dat, fill=0):
    """A frame through the forwarding hook: (sent on, as it goes out)."""
    pkt = libsafety_py.make_CANPacket(addr, bus, bytes(dat), fill=fill)
    emit = self.safety.safety_fwd_modify_hook(pkt)
    return emit, bytes(pkt.data[0:len(dat)])

  def _acc(self, state):
    self._rx(0x313, 2, [0, 0, 0, 0, state, 0, 0, 0])

  def _speed(self, kph, brake=False):
    v = round(kph * 10)
    for _ in range(6):
      self._rx(0x318, 0, [0, 0x40 if brake else 0, 0, 0, 0, v >> 8, v & 0xFF, 0])

  def _autospeed_on(self):
    self.assertFalse(self._tx(0x614, 1, bytes(8)))


class TestFiskerConfig(FiskerTest):
  def test_message_tables(self):
    for param, tx_len in ((0, 5), (AUTOSPEED, 7)):
      for param_sp, rx_len in ((0, 6), (BASIC_CRUISE, 7)):
        with self.subTest(param=param, param_sp=param_sp):
          self._init(param, param_sp)
          cfg = self.safety.safety_a.setup.current_safety_config
          self.assertEqual((cfg.tx_msgs_len, cfg.rx_checks_len), (tx_len, rx_len))

  def test_buttons_and_speed_only_from_their_own_bus(self):
    self._rx(0x318, 2, [0, 0x40, 0, 0, 0, 3, 0xE8, 0])
    self.assertFalse(self.safety.get_brake_pressed_prev())

  def test_modes_without_a_forward_modify_hook(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.noOutput, 0)
    for addr, bus in ((0x1D0, 2), (0x121, 2), (0x214, 0)):
      self.assertEqual(self._fwd(addr, bus, bytes(range(8))), (True, bytes(range(8))))

  def test_wrong_bus_untouched(self):
    # everything the forwarding hook reads or rewrites, coming from the other side with every condition for it met
    self._init(AUTOSPEED, (1 << 1) | (1 << 3) | (826 << 5))
    self._autospeed_on()
    self._acc(11)
    self._tx(0x5D0, 1, [0, 0, ANGLE_ZERO >> 8, ANGLE_ZERO & 0xFF, 0, 0x55, 0, 0])
    dat = bytes([0, 0x15, 0x20, 0x4F, 0x11, 0x40, 0x04, 0x80])
    for addr, wrong_bus in ((0x214, 2), (0x1BA, 2), (0x317, 0), (0x314, 0), (0x31A, 0), (0x531, 2), (0x362, 2),
                            (0x514, 2), (0x31C, 0), (0x1D0, 0), (0x118, 0), (0x121, 0)):
      with self.subTest(addr=hex(addr)):
        self.assertEqual(self._fwd(addr, wrong_bus, dat), (True, dat))


class TestFiskerPool(FiskerTest):
  """The candidate pool, through steering: 0x5D0 in, the ADAS's 0x1D0 through it."""
  def setUp(self):
    super().setUp()
    self.safety.set_controls_allowed(True)

  def _frame(self, ctr, alive, tag=0):
    return [0, alive, ANGLE_ZERO >> 8, ANGLE_ZERO & 0xFF, ctr << 2, tag, 0, 0]

  def _cand(self, ctr, alive, tag):
    self.assertFalse(self._tx(0x5D0, 1, self._frame(ctr, alive, tag)))

  def _tag(self, ctr, alive):
    """Whose payload the EPS gets: a candidate's tag, 0xAA for the ADAS's own frame, None for a gap."""
    emit, dat = self._fwd(0x1D0, 2, self._frame(ctr, alive, 0xAA))
    return dat[5] if emit else None

  def test_freshness_limit(self):
    self._cand(1, 5, 0x55)
    self._time(T0 + 30_000)
    self._cand(2, 5, 0x66)   # keeps the substitution armed
    self._time(T0 + 59_999)
    self.assertEqual(self._tag(1, 5), 0x55)
    self._time(T0 + 60_000)
    self.assertIsNone(self._tag(1, 5))

  def test_armed_limit(self):
    self._cand(1, 5, 0x55)
    self._time(T0 + 59_999)
    self.assertIsNone(self._tag(2, 5))
    self._time(T0 + 60_000)
    self.assertEqual(self._tag(2, 5), 0xAA)

  def test_same_counter_other_freshness_bits_kept_apart(self):
    for low in range(4):
      dat = self._frame(1, 5, 0x50 + low)
      dat[4] |= low
      self.assertFalse(self._tx(0x5D0, 1, dat))
    for low in range(4):
      dat = self._frame(1, 5, 0xAA)
      dat[4] |= low
      self.assertEqual(self._fwd(0x1D0, 2, dat)[1][5], 0x50 + low)

  def test_resend_overwrites_its_own_slot(self):
    self._cand(1, 5, 0x50)
    self._cand(1, 5, 0x51)
    self.assertEqual(self._tag(1, 5), 0x51, "never the older payload")

  def test_resend_into_full_slots_evicts_nobody(self):
    for i, alive in enumerate((1, 2, 3, 4)):
      self._time(T0 + i * 1000)
      self._cand(1, alive, 0x50 + alive)
    self._cand(1, 4, 0x60)
    self.assertEqual([self._tag(1, a) for a in (1, 2, 3, 4)], [0x51, 0x52, 0x53, 0x60])

  def test_oldest_evicted_from_any_slot(self):
    for oldest in range(4):
      with self.subTest(oldest=oldest):
        self._init()
        self.safety.set_controls_allowed(True)
        for alive in range(4):
          self._cand(1, alive, 0x50 + alive)
        self._time(T0 + 1000)
        for alive in range(4):
          if alive != oldest:
            self._cand(1, alive, 0x50 + alive)
        self._cand(1, 9, 0x59)
        self.assertEqual([self._tag(1, a) for a in range(4)], [None if a == oldest else 0x50 + a for a in range(4)])
        self.assertEqual(self._tag(1, 9), 0x59)

  def test_empty_slot_before_evicting(self):
    # slots filled and emptied by an init at the same instant are free, however recent they look
    for alive in range(4):
      self._cand(1, alive, 0x50 + alive)
    self._init()
    self.safety.set_controls_allowed(True)
    for alive in range(4):
      self._cand(1, alive, 0x60 + alive)
    self.assertEqual([self._tag(1, a) for a in range(4)], [0x60, 0x61, 0x62, 0x63])

  def test_init_empties_every_slot(self):
    for ctr in (0, 63):
      for alive in range(4):
        self._cand(ctr, alive, 0x50 + alive)
    self._init()
    self.safety.set_controls_allowed(True)
    self._cand(30, 0, 0x30)
    for ctr in (0, 63):
      self.assertEqual([self._tag(ctr, a) for a in range(4)], [None] * 4)

  def test_last_counter_leaves_the_rest_alone(self):
    # filling and emptying the pool's last row mustn't reach past it (Autospeed's on-signal sits right behind)
    self._init(AUTOSPEED)
    self.safety.set_controls_allowed(True)
    self._autospeed_on()
    self._acc(11)
    self._cand(63, 1, 0x51)
    self._time(T0 + 60_000)
    self.assertEqual(self._tag(63, 1), 0xAA)
    warn = bytearray([0, 0, 4 << 3, 15, 0, 0, 0, 0])   # hidden only while Autospeed is on
    self.assertEqual(self._fwd(0x317, 2, warn)[1][3], 0)


class TestFiskerAutospeedLimits(FiskerTest):
  def setUp(self):
    super().setUp()
    self._init(AUTOSPEED)
    self._acc(3)
    self.ctr = 0

  def _frame(self, raw, tag):
    return [0, 0x10 | (self.ctr % 15), raw >> 8, raw & 0xFF, (self.ctr % 64) << 2, tag, 0, 0]

  def _step(self, hydra, cand=None):
    """One 10 ms cycle in raw accel units; whether the VCU got the candidate."""
    if cand is not None:
      self.assertFalse(self._tx(0x521, 1, self._frame(cand, 0xC0)))
    emit, dat = self._fwd(0x121, 2, self._frame(hydra, 0xAA))
    self.assertTrue(emit)
    self.ctr += 1
    self._time(self.t + 10_000)
    return dat[5] == 0xC0

  def test_step(self):
    for sign in (1, -1):
      with self.subTest(sign=sign):
        self._init(AUTOSPEED)
        self._acc(3)
        self._step(32000)
        self.assertFalse(self._step(32000, 32000 + sign * (ACCEL_STEP + 1)))
        self.assertTrue(self._step(32000, 32000 + sign * ACCEL_STEP))

  def test_range(self):
    for limit, inside in ((ACCEL_MAX, -1), (ACCEL_MIN, 1)):
      with self.subTest(limit=limit):
        self._init(AUTOSPEED)
        self._acc(3)
        self._step(limit)
        self.assertFalse(self._step(limit, limit - inside))
        self.assertTrue(self._step(limit, limit))

  def test_first_frame_never_replaced(self):
    for cand in (ACCEL_MAX, ACCEL_MAX - 100, ACCEL_MAX - ACCEL_STEP, ACCEL_MAX - 2 * ACCEL_STEP):
      with self.subTest(cand=cand):
        self._init(AUTOSPEED)
        self._acc(3)
        self.assertFalse(self._step(cand, cand))

  def test_hard_brake(self):
    ours = HARD_BRAKE + 1000
    self._step(ours)
    self.assertTrue(self._step(ours, ours))
    self.assertTrue(self._step(HARD_BRAKE, ours), "exactly -1.5 m/s^2 isn't hard braking")
    self.assertFalse(self._step(HARD_BRAKE - 1, ours))

  def test_hard_brake_margin(self):
    ours = HARD_BRAKE
    self._step(ours)
    self.assertTrue(self._step(ours, ours))
    self.assertTrue(self._step(ours - BRAKE_MARGIN, ours), "exactly the margin isn't harder")
    self.assertFalse(self._step(ours - BRAKE_MARGIN - 1, ours))

  def test_emergency_hold_limit(self):
    self._step(32000)
    self.assertTrue(self._step(32000, 32000))
    start = self.t
    self._fwd(0x118, 2, [0, 0, 0, 0, 0, 1, 0, 0])
    self._time(start + 999_999)
    self.assertFalse(self._step(32000, 32000))
    self._time(start + 1_000_000)
    self.assertTrue(self._step(32000, 32000))

  def test_resume_limit(self):
    for dt, swapped in ((249_999, True), (250_000, False)):
      with self.subTest(dt=dt):
        self._init(AUTOSPEED)
        self._acc(3)
        self._step(32000)
        start = self.t
        self.assertTrue(self._step(32000, 32000))
        self._step(33000)   # a missed candidate: the ADAS's own request goes out
        self._time(start + dt)
        self.assertEqual(self._step(33000, 32000), swapped)

  def test_on_signal_limit(self):
    self._autospeed_on()
    self._acc(11)
    warn = [0, 0, 4 << 3, 15, 0, 0, 0, 0]   # hidden only while Autospeed is on
    self._time(T0 + 499_999)
    self.assertEqual(self._fwd(0x317, 2, warn)[1][3], 0)
    self._time(T0 + 500_000)
    self.assertEqual(self._fwd(0x317, 2, warn)[1][3], 15)

  # the move-off tap
  def _pull(self, accel):
    """In the go prompt with Autospeed on, a candidate at accel swapped in just now."""
    self._init(AUTOSPEED)
    self._autospeed_on()
    self._acc(11)
    self._step(accel)
    self.assertTrue(self._step(accel, accel))
    self.swapped_at = self.t - 10_000

  def _aps(self, **kw):
    emit, dat = self._fwd(0x214, 0, vcu_0x214(**kw))
    self.assertTrue(emit)
    self.assertEqual(dat[0], crc8_j1850(18, dat[1:8]))
    return dat[6]

  def test_tap_accel(self):
    self._pull(GO_TAP_ACCEL)
    self.assertEqual(self._aps(), 0)
    self._pull(GO_TAP_ACCEL + 1)
    self.assertEqual(self._aps(), TAP)

  def test_tap_needs_a_recent_swap(self):
    self._pull(GO_TAP_ACCEL + 1000)
    self._time(self.swapped_at + 50_000)
    self.assertEqual(self._aps(), 0)
    self._pull(GO_TAP_ACCEL + 1000)
    self._time(self.swapped_at + 49_999)
    self.assertEqual(self._aps(), TAP)

  def test_tap_length_and_gap(self):
    accel = GO_TAP_ACCEL + 1000
    self._pull(accel)
    start = self.t
    self.assertEqual(self._aps(), TAP)
    self._time(start + 149_999)
    self.assertEqual(self._aps(), TAP)
    self._time(start + 150_000)
    self.assertEqual(self._aps(), 0)
    self._time(start + 980_000)
    self._autospeed_on()
    self._step(accel)
    self.assertTrue(self._step(accel, accel))
    self._time(start + 999_999)
    self.assertEqual(self._aps(), 0)
    self._time(start + 1_000_000)
    self.assertEqual(self._aps(), TAP)

  def test_tap_not_without_controls_allowed(self):
    self._pull(GO_TAP_ACCEL + 1000)
    self.safety.set_controls_allowed(False)
    self.assertEqual(self._aps(), 0)

  def test_tap_not_while_braking(self):
    # whatever controls_allowed says
    self._pull(GO_TAP_ACCEL + 1000)
    self._rx(0x318, 0, [0, 0x40, 0, 0, 0, 0, 0, 0])
    self.safety.set_controls_allowed(True)
    self.assertEqual(self._aps(), 0)

  def test_tap_leaves_an_equal_pedal_alone(self):
    self._pull(GO_TAP_ACCEL + 1000)
    dat = bytearray(vcu_0x214(aps=TAP))
    dat[0] ^= 0xFF   # not even its checksum
    self.assertEqual(self._fwd(0x214, 0, dat), (True, bytes(dat)))
    dat = vcu_0x1ba(aps=TAP)
    self.assertEqual(self._fwd(0x1BA, 0, dat), (True, dat))

  def test_tap_keeps_a_steeper_gradient(self):
    self._pull(GO_TAP_ACCEL + 1000)
    _, dat = self._fwd(0x1BA, 0, vcu_0x1ba(aps=1, grdt=6))
    self.assertEqual((dat[2], dat[7]), (TAP, 6))

  def test_tap_gradient_time(self):
    self._pull(GO_TAP_ACCEL + 1000)
    start = self.t
    for dt, grdt in ((0, 4), (49_999, 4), (50_000, 0)):
      self._time(start + dt)
      _, dat = self._fwd(0x1BA, 0, vcu_0x1ba())
      self.assertEqual((dat[2], dat[7]), (TAP, grdt))

  def test_tap_in_every_forward_gear(self):
    for gear in range(16):
      with self.subTest(gear=gear):
        self._pull(GO_TAP_ACCEL + 1000)
        self.assertEqual(self._aps(gear=gear), TAP if gear in (4, 6, 7) else 0)


class TestFiskerSteering(FiskerTest):
  def _angle(self, raw):
    return [0, 0, raw >> 8, raw & 0xFF, 0, 0x55, 0, 0]

  def _lateral(self, allowed):
    self.safety.set_controls_allowed(False)
    self.safety.set_controls_allowed_lateral(allowed)

  def test_steering_with_mads_only(self):
    # steering on without cruise: MADS alone allows the angle, the candidates and the activation
    for allowed in (False, True):
      with self.subTest(allowed=allowed):
        self._init()
        self.safety.set_desired_angle_last(0)
        self._lateral(allowed)
        self.assertEqual(self._tx(0x1C0, 0, [0, 0, 0, 0x40, 0, 0, 0, 0]), allowed)
        self.assertEqual(self._tx(0x1D0, 0, self._angle(ANGLE_ZERO + 16)), allowed)
        self._init()
        self.safety.set_desired_angle_last(0)
        self._lateral(allowed)
        self._tx(0x5D0, 1, self._angle(ANGLE_ZERO + 16))
        self.assertEqual(self._fwd(0x1D0, 2, self._angle(ANGLE_ZERO))[0], allowed)

  def test_baseline_kept_while_steering(self):
    # our candidates are on their way: the rate limit goes from the last command, not from the measured angle
    self.safety.set_controls_allowed(True)
    self._tx(0x5D0, 1, self._angle(ANGLE_ZERO))
    for _ in range(6):
      self._rx(0x1C2, 0, self._angle(ANGLE_ZERO + 640))
    self.assertEqual(self.safety.safety_a.state.desired_angle_last, 0)
    self._time(T0 + 60_000)
    self._rx(0x1C2, 0, self._angle(ANGLE_ZERO + 640))
    self.assertEqual(self.safety.safety_a.state.desired_angle_last, 640)

  def test_east_is_the_mads_button_slow_or_with_acc_engaged(self):
    # carstate: East is the steering toggle with ACC engaged (any speed), or slow with it not engaged
    for kph, state, button in ((5, 2, 1), (5, 3, 1), (100, 2, 0), (100, 3, 1), (100, 5, 1), (100, 11, 1), (100, 8, 0)):
      with self.subTest(kph=kph, state=state):
        self._init()
        self._speed(kph)
        self._acc(state)
        self._rx(0x514, 0, bytes(8))
        self._rx(0x514, 0, [0, 0, 0, 0, 0x10, 0, 0, 0])
        self.assertEqual(self.safety.get_mads_button_press(), button)

  def test_east_with_acc_only_keeps_steering_through_a_brake(self):
    # route 815d9395129ca5d1/0000007d (Dec 24): North engaged ACC only, East added steering 22 s later at
    # 60 mph, a brake cancelled ACC and steering must stay allowed (steering on brake: Remain Active)
    self.safety.set_mads_params(True, False, False)
    self.safety.set_heartbeat_engaged_mads(False)   # sunnypilot's steering is off while ACC-only
    self._speed(97)
    self._acc(2)
    self._acc(3)
    self.assertTrue(self.safety.get_controls_allowed())
    for _ in range(4):
      self.safety.mads_heartbeat_check()
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._rx(0x514, 0, [0, 0, 0, 0, 0x10, 0, 0, 0])   # East
    self._rx(0x514, 0, bytes(8))
    self.safety.set_heartbeat_engaged_mads(True)
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self._speed(97, brake=True)
    self._acc(7)                                       # Deactivation_brake
    self._acc(2)
    for _ in range(4):
      self.safety.mads_heartbeat_check()
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_controls_allowed_lateral())


class TestFiskerAccFaultLimits(FiskerTest):
  def _shown(self):
    dat = bytearray([0, 0, 3 << 3, 7, 0, 1 << 6, 0, 0])   # "ACC fault", its chime and the telltale
    return self._fwd(0x317, 2, dat)[1][3] == 7

  def test_both_failure_states(self):
    for state in range(16):
      with self.subTest(state=state):
        self._init()
        self._acc(state)
        self.assertEqual(self._shown(), state not in (9, 10))

  def test_transient_limit(self):
    self._acc(10)
    self._time(T0 + 999_999)
    self._acc(10)
    self.assertFalse(self._shown())
    self._time(T0 + 1_000_000)
    self._acc(10)
    self.assertTrue(self._shown())


class TestFiskerMeta(FiskerTest):
  def _meta(self, country, dat):
    self._init(0, (3 << 1) | (country << 5))
    return self._fwd(0x362, 0, dat)[1]

  def test_country(self):
    for before in (bytes(8), b"\xff" * 8):
      for country in (1, 276, 826):   # 276: high bits 01, 826: 11
        out = self._meta(country, before)
        self.assertEqual(((out[0] & 3) << 8) | out[1], country)
        self.assertEqual(out[0] & 0xFC, before[0] & 0xFC)
        self.assertEqual(out[2:], before[2:])
      self.assertEqual(self._meta(0, before), before, "0 leaves the car's own")


class TestFiskerButtons(FiskerTest):
  def setUp(self):
    super().setUp()
    self._setup_drive(50)

  def _setup_drive(self, kph):
    self._init()
    self._fwd(0x531, 0, [0, 0, 0, 0, 0, round(kph), 0, 0])   # dash in km/h, showing kph
    self._speed(kph)
    self._acc(2)

  def _set(self, v):
    self._fwd(0x31C, 2, [0, 0, v, 0, 0, 0, 0, 0])

  def _mfs(self, north=0, east=0, west=0, south=0, press=0, up=0, dn=0):
    """One 0x514 as the ADAS gets it. The bits around the buttons are all set, and must stay so."""
    dat = bytearray([0, 0x35, 0x11, 0x9F | (north << 5), 0xC0 | (east << 4) | (west << 2) | south, (press << 6) | (dn << 3) | up, 0xFF, 0x5A])
    dat[0] = fisker_plain_checksum(0x514, bytes(dat))
    emit, out = self._fwd(0x514, 0, dat)
    self.assertTrue(emit)
    self.assertEqual(out[0], fisker_plain_checksum(0x514, out))
    self.assertEqual((out[1:3], out[3] & 0x9F, out[4] & 0xC0, out[6:]), (dat[1:3], 0x9F, 0xC0, dat[6:]))
    return {"north": (out[3] >> 5) & 3, "east": (out[4] >> 4) & 3, "west": (out[4] >> 2) & 3, "south": out[4] & 3,
            "press": out[5] >> 6, "dn": (out[5] >> 3) & 7, "up": out[5] & 7}

  def _idle(self, n):
    """n frames with nothing pressed: the roller step the ADAS sees in each, up positive."""
    outs = [self._mfs() for _ in range(n)]
    for o in outs:
      self.assertEqual([o[k] for k in ("north", "east", "west", "press")], [0] * 4)
    return [o["up"] - o["dn"] for o in outs]

  def _engage(self, set_speed, button="north"):
    """North or East pressed for one frame, ACC engaging at set_speed; released from the next frame."""
    self._mfs(**{button: 1})
    self._acc(3)
    self._set(set_speed)

  def test_click_timing(self):
    # frames after the release: ACC seen engaged and the set speed settling, then a click every other frame
    self._engage(47)
    self.assertEqual(self._idle(5), [0] * 5)
    self.assertEqual(self._idle(6), [1, 0, 1, 0, 1, 0])
    self._set(50)
    self.assertEqual(self._idle(20), [0] * 20)

  def test_clicks_down(self):
    self._engage(52)
    self.assertEqual(self._idle(9), [0] * 5 + [-1, 0, -1, 0])

  def test_clicks_capped(self):
    self._setup_drive(200)
    self._engage(20)
    self.assertEqual(sum(self._idle(5 + 160)), 80)

  def test_one_correction_round(self):
    # the car takes none of the clicks: one more round, then it gives up
    self._engage(48)
    self.assertEqual(sum(self._idle(60)), 4)

  def test_no_clicks_without_a_set_speed(self):
    for set_speed in (0, 255):
      with self.subTest(set_speed=set_speed):
        self._setup_drive(50)
        self._engage(set_speed)
        self.assertEqual(self._idle(40), [0] * 40)
    for set_speed in (1, 254):
      with self.subTest(set_speed=set_speed):
        self._setup_drive(50)
        self._engage(set_speed)
        self.assertNotEqual(self._idle(40), [0] * 40)

  def test_acc_engaging_late(self):
    for frames, clicks in ((20, True), (21, True), (22, False)):
      with self.subTest(frames=frames):
        self._setup_drive(50)
        self._mfs(north=1)
        self._idle(frames - 1)
        self._acc(3)
        self._set(48)
        self.assertEqual(any(self._idle(20)), clicks)

  def test_acc_engaging_while_held_long(self):
    self._mfs(north=1)
    for _ in range(50):
      self._mfs(north=1)
    self._acc(3)
    self._set(48)
    self.assertTrue(any(self._idle(20)))

  def test_acc_dropping_ends_the_clicks(self):
    self._engage(30)
    self._idle(7)
    self._acc(2)
    self.assertEqual(self._idle(20), [0] * 20)

  def test_any_other_button_ends_the_clicks(self):
    for button in ("north", "east", "west", "south", "press", "up", "dn"):
      with self.subTest(button=button):
        self._setup_drive(50)
        self._engage(30)
        self._idle(7)
        out = self._mfs(**{button: 1})
        if button in ("west", "up", "dn"):
          self.assertEqual(out[button], 1, "the driver's own press goes through")
        self.assertFalse(any(self._idle(20)))

  def test_no_clicks_with_two_buttons_or_slow(self):
    for kph, pressed in ((50, {"north": 1, "east": 1}), (50, {"north": 1, "west": 1}), (50, {"north": 1, "up": 1}),
                         (50, {"north": 1, "press": 1}), (11.9, {"north": 1})):
      with self.subTest(kph=kph, **pressed):
        self._setup_drive(kph)
        self._mfs(**pressed)
        self._acc(3)
        self._set(30)
        self.assertFalse(any(self._idle(30)))
    self._setup_drive(12.1)
    self._engage(30)
    self.assertTrue(any(self._idle(30)))

  def test_roller_press_is_north(self):
    for other in ({}, {"west": 1}, {"north": 2}, {"east": 1}, {"up": 1}):
      with self.subTest(**other):
        self._setup_drive(50)
        out = self._mfs(press=1, **other)
        self.assertEqual((out["north"], out["press"]), (other.get("north", 0), 1) if other else (1, 0))

  def test_cancel_overrides_north_bits(self):
    # Long_Press (2) on North at the same time: the ADAS still gets a plain press (1)
    self._acc(3)
    self.assertEqual(self._mfs(press=1, north=2)["north"], 1)
    self._mfs()
    self.safety.set_heartbeat_engaged_mads(True)
    self.assertEqual(self._mfs(east=1, north=2)["north"], 1)

  def test_roller_press_held_with_north_added(self):
    self._mfs(press=1)
    self.assertEqual(self._mfs(press=1, north=2)["north"], 1)

  def test_roller_press_during_the_clicks_is_the_cars(self):
    self._engage(30)
    self._idle(7)
    out = self._mfs(press=1)
    self.assertEqual((out["north"], out["press"]), (0, 1))

  def test_roller_press_while_waiting_for_acc_is_the_cars(self):
    self._mfs(north=1)
    self._idle(1)
    out = self._mfs(press=1)
    self.assertEqual((out["north"], out["press"]), (0, 1))

  def test_south_invalid_value_counts_as_long(self):
    self.assertEqual([self._mfs(south=v)["south"] for v in (3, 1, 0, 0)], [0] * 4)


if __name__ == "__main__":
  unittest.main()
