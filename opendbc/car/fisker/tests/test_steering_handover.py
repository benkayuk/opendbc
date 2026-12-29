import math
import unittest

import numpy as np

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.fisker.carcontroller import (CarController, LAT_CANDIDATE_ADDR, LAT_CANDIDATE_BUS,
                                              apply_fisker_steer_angle_limits)
from opendbc.car.fisker.carstate import CarState
from opendbc.car.fisker.interface import CarInterface
from opendbc.car.fisker.values import (ANGLE_OVERRIDE_DEG, ANGLE_OVERRIDE_HANDS_OFF_FRAMES, ANGLE_OVERRIDE_RELEASE_DEG, CANBUS, CAR,
                                        DBC, HANDBACK_CENTER_ANGLE, HANDBACK_HANDS_ON_FRAMES, HOD_AFTER_TAKEOVER, HOD_STALE,
                                        LANE_CHANGE_TAKEOVER_MIN_SPEED, LANE_CHANGE_TAKEOVER_TORQUE,
                                        OVERRIDE_HANDS_OFF_TORQUE, OVERRIDE_HANDS_OFF_TRIP_FRAMES,
                                        OVERRIDE_HANDS_ON_TORQUE, OVERRIDE_HANDS_ON_TRIP_FRAMES,
                                        OVERRIDE_RATE_FRAMES, OVERRIDE_RELEASE_FRAMES, OVERRIDE_RELEASE_TORQUE,
                                        OVERRIDE_STEER_TORQUE, OVERRIDE_TRIP_FRAMES, RELEASE_RAMP_FRAMES, RELEASE_RAMP_MAX_TORQUE,
                                        RESUME_BLEND_FRAMES, STEER_BIAS_MAX,
                                        STEER_BIAS_MIN_SPEED, STEER_GIVE_DEADBAND, STEER_GIVE_MAX)
from opendbc.car.lateral import apply_std_steer_angle_limits
from opendbc.car.fisker.values import CarControllerParams
from opendbc.testing import parameterized


def candidate_angle(frames):
  """The 0x1D0 angle carried by this tick's candidate window (every candidate carries the same one)."""
  angles = {int.from_bytes(data[2:4], 'big') * .0625 - 780
            for addr, data, bus in frames if addr == LAT_CANDIDATE_ADDR and bus == LAT_CANDIDATE_BUS}
  assert len(angles) == 1
  return angles.pop()


def _make_car():
  cp = CarInterface.get_non_essential_params(CAR.FISKER_OCEAN)
  cp.secOcKeyAvailable = True
  sp = CarInterface.get_non_essential_params_sp(cp, CAR.FISKER_OCEAN)
  cs = CarState(cp, sp)
  return cp, sp, cs


def _steering_session(desired, measured, speed=20.0):
  """A controller already transmitting with the EPS Active, mid-session."""
  cp, sp, cs = _make_car()
  controller = CarController(DBC[CAR.FISKER_OCEAN], cp, sp)
  controller.secoc_key_verified = True
  controller.secoc_key = bytes(16)
  controller.was_lat_engaged_prev = True
  controller.was_lat_active_prev = True
  controller.was_tx_lateral_prev = True
  controller.engage_delay_remaining = 0
  controller.apply_angle_last = measured
  cs.out = structs.CarState(steeringAngleDeg=measured, vEgoRaw=speed)
  cs.eps_lat_sts = 2
  cc = structs.CarControl(latActive=True)
  cc.actuators.steeringAngleDeg = desired
  cc_sp = structs.CarControlSP()
  cc_sp.mads.active = True
  return controller, cs, cc, cc_sp


def candidate_wires(frames):
  """SecOC wire counters ((byte4 >> 2) & 0x3F) of this tick's 0x1D0 candidates."""
  return sorted({(data[4] >> 2) & 0x3F for addr, data, bus in frames
                 if addr == LAT_CANDIDATE_ADDR and bus == LAT_CANDIDATE_BUS})


def _cartesian(*sets):
  """Every combination of the parameter sets, flattened into one tuple each."""
  combos = [()]
  for values in sets:
    combos = [c + (v if isinstance(v, tuple) else (v,)) for c in combos for v in values]
  return combos


class TestSteeringHandover(unittest.TestCase):
  @parameterized('cruise, last, measured, speed', _cartesian([False, True], [(-1.8125, 3.3125, 18.52), (18.875, 11.6875, 18.78), (46.875, 41.25, 10.4)]))
  def test_override_releases_immediately_without_angle_jump(self, last, measured, speed, cruise):
    car = _make_car()
    cp, sp, cs = car
    controller = CarController(DBC[CAR.FISKER_OCEAN], cp, sp)
    controller.secoc_key_verified = True
    controller.secoc_key = bytes(16)  # synthetic key, no vehicle credentials
    controller.apply_angle_last = last
    controller.was_lat_engaged_prev = True
    controller.was_tx_lateral_prev = True  # mid-session: we were already transmitting
    cs.out = structs.CarState(steeringAngleDeg=measured, vEgoRaw=speed)
    cs.out.cruiseState.enabled = cruise
    cs.driver_intervening = True
    cc = structs.CarControl(latActive=True)
    cc.actuators.steeringAngleDeg = last
    cc_sp = structs.CarControlSP()
    cc_sp.mads.active = True
    _, frames = controller.update(cc.as_reader(), cc_sp, cs, 0)
    messages = {addr: data for addr, data, bus in frames if bus == CANBUS.pt}
    assert (messages[0x1C0][3] >> 6) & 3 == 0
    assert messages[0x1C0][2] & 32  # override remains signaled
    assert 0x1D0 not in messages  # the angle reaches the EPS only through panda's candidate substitution
    sent_angle = candidate_angle(frames)
    assert abs(sent_angle - last) < 2.0
    assert abs(sent_angle - measured) > 3

  @parameterized('last, target, speed', _cartesian([(-20, 20), (20, -20), (0, 900), (0, -900)], [0, 5, 10, 25, 40]))
  def test_active_limits_unchanged(self, speed, last, target):
    assert apply_fisker_steer_angle_limits(target, last, speed, 0, True, True) == apply_std_steer_angle_limits(
      target, last, speed, 0, True, CarControllerParams.ANGLE_LIMITS)

  def test_disabled_heartbeat_matches_measured_angle(self):
    assert apply_fisker_steer_angle_limits(50, 20, 15, -10, False, False) == -10

  @parameterized('eps_offset, bias', [(-1.05, 1.05), (0.7, -0.7), (-2.6, STEER_BIAS_MAX)])
  def test_learns_eps_tracking_offset(self, eps_offset, bias):
    # Routes 13-15 (2026-11-13/14): the EPS held the wheel ~1 deg right of the sent angle at every
    # speed, so the car sat 0.2-0.6 m right of the lane center. The learned correction must put the
    # measured wheel on the requested angle (within its clamp), carried in the sent angle.
    desired = -2.3
    controller, cs, cc, cc_sp = _steering_session(desired, desired + eps_offset)
    for _ in range(3000):
      _, frames = controller.update(cc.as_reader(), cc_sp, cs, 0)
      cs.out.steeringAngleDeg = candidate_angle(frames) + eps_offset
    assert abs(controller.steer_bias - bias) < 0.05
    assert abs(candidate_angle(frames) - (desired + controller.steer_bias)) <= 0.0625

  @parameterized('pressed, speed, eps_sts', [(True, 20.0, 2), (False, STEER_BIAS_MIN_SPEED - 1, 2), (False, 20.0, 1)])
  def test_steer_bias_held_unless_steering_steadily(self, pressed, speed, eps_sts):
    controller, cs, cc, cc_sp = _steering_session(0.0, -3.0, speed)
    controller.steer_bias = 0.5
    cs.out.steeringPressed = pressed
    cs.eps_lat_sts = eps_sts
    for _ in range(300):
      controller.update(cc.as_reader(), cc_sp, cs, 0)
    assert controller.steer_bias == 0.5

  @parameterized('cruise', [False, True])
  def test_disengagement_fade_respects_remaining_permission(self, cruise):
    car = _make_car()
    cp, sp, cs = car
    controller = CarController(DBC[CAR.FISKER_OCEAN], cp, sp)
    controller.secoc_key_verified = True
    controller.secoc_key = bytes(16)
    controller.apply_angle_last = 20
    controller.was_lat_engaged_prev = True
    controller.was_tx_lateral_prev = True  # the fade continues a transmitting session
    controller.lat_fade_remaining = controller.FADE_TICKS
    cs.out = structs.CarState(steeringAngleDeg=-10, vEgoRaw=15)
    cs.out.cruiseState.enabled = cruise
    cc = structs.CarControl(latActive=False)
    _, frames = controller.update(cc.as_reader(), structs.CarControlSP(), cs, 0)
    messages = {addr: data for addr, data, bus in frames if bus == CANBUS.pt}
    assert (messages[0x1C0][3] >> 6) & 3 == 0
    angle = candidate_angle(frames)
    if cruise:
      assert 18 < angle < 20  # ACC still leaves Panda's active rate check enabled
    else:
      assert angle == -10  # no permission: inactive check requires measured angle

  def test_fault_requires_valid_eps_recovery(self):
    car = _make_car()
    cp, sp, cs = car
    parsers = cs.get_can_parsers(cp, sp)
    packer = CANPacker(DBC[CAR.FISKER_OCEAN][Bus.pt])

    def update(state, validity, abort, field='steerFaultTemporary'):
      frame = packer.make_can_msg('EPS_0x1C2', CANBUS.pt, {
        'EPS_AdasLatCtrlSts': state, 'EPS_AdasLatCtrlStsVld': validity, 'EPS_AbortFb': abort})
      for parser in parsers.values():
        parser.update([(0, [frame])])
      return getattr(cs.update(parsers)[0], field)

    assert not update(0, 0, 0)  # startup is not a historical fault
    assert not update(2, 1, 0)
    assert not update(0, 0, 1)  # expected driver intervention alone
    assert update(3, 1, 8)
    for _ in range(100):
      assert update(0, 0, 0)  # recorded false-recovery state
    assert update(1, 2, 0)  # invalid Available must not clear it
    assert update(2, 0, 0)  # initializing Active must not clear it
    assert update(1, 1, 8)  # valid Available with an abort is still faulted
    assert not update(1, 1, 0)
    assert update(3, 1, 6)
    assert not update(2, 1, 0)

    # Sustained abort escalates to a permanent fault (MADS disengage); it tracks the live
    # abort, so it clears as soon as the EPS stops reporting one, even while the soft latch holds.
    assert not update(1, 1, 8, 'steerFaultPermanent')
    assert not update(1, 1, 8, 'steerFaultPermanent')
    assert update(1, 1, 8, 'steerFaultPermanent')
    assert not update(0, 0, 0, 'steerFaultPermanent')
    assert update(0, 0, 0)  # soft latch still waiting for a valid recovery

  def test_angle_divergence_override(self):
    car = _make_car()
    # On-vehicle 2026-10-27: during a hand U-turn the EPS assisted the turn, so column torque
    # stayed under the yield threshold and the EPS intervention bit never tripped, yet the wheel
    # ran ~70 deg past our command -> openpilot kept commanding into a near-full-lock abort=9
    # (permanent LKAS fault). When the measured wheel diverges far from the commanded angle we
    # must yield. Hysteresis: latch at OVERRIDE_DEG, release within RELEASE_DEG.
    cp, sp, cs = car
    controller = CarController(DBC[CAR.FISKER_OCEAN], cp, sp)
    controller.secoc_key_verified = True
    controller.secoc_key = bytes(16)
    cc_sp = structs.CarControlSP()
    cc_sp.mads.active = True
    controller.was_lat_engaged_prev = True
    controller.was_lat_active_prev = True
    controller.engage_delay_remaining = 0
    controller.apply_angle_last = 5.0
    cs.out = structs.CarState(steeringAngleDeg=5.0, vEgoRaw=20.0)
    cs.eps_lat_sts = 2
    cc = structs.CarControl(latActive=True)
    cc.actuators.steeringAngleDeg = 5.0   # model commands 5 deg throughout

    controller.update(cc.as_reader(), cc_sp, cs, 0)
    assert not controller._angle_override_latch                      # wheel on target

    cs.out.steeringAngleDeg = 5.0 + ANGLE_OVERRIDE_DEG + 10.0         # driver turns well past
    _, frames = controller.update(cc.as_reader(), cc_sp, cs, 0)
    assert controller._angle_override_latch                          # -> yield
    # fully de-assert while latched: no candidates sent, so OEM's own 0x1D0 feeds the EPS
    assert LAT_CANDIDATE_ADDR not in {addr for addr, _, bus in frames if bus == LAT_CANDIDATE_BUS}

    cs.out.steeringAngleDeg = 5.0 + (ANGLE_OVERRIDE_DEG + ANGLE_OVERRIDE_RELEASE_DEG) / 2
    controller.update(cc.as_reader(), cc_sp, cs, 0)
    assert controller._angle_override_latch                          # held in hysteresis band

    cs.out.steeringAngleDeg = 5.0 + ANGLE_OVERRIDE_RELEASE_DEG - 2.0  # wheel back near command
    controller.update(cc.as_reader(), cc_sp, cs, 0)
    assert not controller._angle_override_latch                      # -> resume

  def test_model_target_jump_keeps_steering(self):
    # Route 00000017 (2026-11-14): at 10-16 km/h the model's target swung 35-60 deg ahead of the wheel in
    # a tight turn; comparing the wheel to that target yielded and stopped steering for 9 s. The wheel
    # following our own rate-limited command, even with the EPS lagging it, is not the driver.
    controller, cs, cc, cc_sp = _steering_session(0.0, 0.0, speed=4.0)
    sent = [0.0] * 10
    for target in [60.0] * 150 + [-60.0] * 150:
      cc.actuators.steeringAngleDeg = target
      _, frames = controller.update(cc.as_reader(), cc_sp, cs, 0)
      assert not controller._angle_override_latch
      sent.append(candidate_angle(frames))
      cs.out.steeringAngleDeg = sent[-10]  # the wheel 0.1 s behind what we sent
    assert abs(sent[-1] + 60.0) < 1.0
    assert not cs.steering_yielded

  @parameterized('settled_wheel, released', [(0.0, True), (-120.0, False)])
  def test_yield_releases_when_hands_off(self, settled_wheel, released):
    controller, cs, cc, cc_sp = _steering_session(50.0, 0.0, speed=4.0)
    controller.update(cc.as_reader(), cc_sp, cs, 0)
    cs.out.steeringAngleDeg = -40.0   # the driver turns the wheel away from what we sent
    cs.out.steeringTorque = -2.0
    controller.update(cc.as_reader(), cc_sp, cs, 0)
    assert controller._angle_override_latch and cs.steering_yielded
    cs.out.steeringAngleDeg = settled_wheel  # then lets go, far from the model's 50 deg
    cs.out.steeringTorque = 0.0
    for _ in range(ANGLE_OVERRIDE_HANDS_OFF_FRAMES + 1):
      controller.update(cc.as_reader(), cc_sp, cs, 0)
    assert controller._angle_override_latch != released
    assert cs.steering_yielded != released

  def test_torque_takeover_reported_until_steering_again(self):
    # A plain torque takeover is reported as steeringYielded too (the "You Are Steering" alert), from
    # the grab until we're transmitting and steering again after the release.
    controller, cs, cc, cc_sp = _steering_session(5.0, 5.0)
    controller.update(cc.as_reader(), cc_sp, cs, 0)
    assert not cs.steering_yielded
    cs.driver_intervening = True
    controller.update(cc.as_reader(), cc_sp, cs, 0)
    assert cs.steering_yielded and not controller._angle_override_latch
    cs.driver_intervening = False      # carstate's release hysteresis has passed
    ticks = 0
    while cs.steering_yielded and ticks < 500:
      controller.update(cc.as_reader(), cc_sp, cs, 0)
      ticks += 1
    assert ticks >= controller.ENGAGE_DELAY_TICKS   # held through the re-entry delay
    assert not cs.steering_yielded and controller.was_lat_active_prev

  def test_torque_takeover_at_standstill_not_reported(self):
    controller, cs, cc, cc_sp = _steering_session(5.0, 5.0, speed=0.0)
    cs.driver_intervening = True
    controller.update(cc.as_reader(), cc_sp, cs, 0)
    assert not cs.steering_yielded     # stopped: lateral is paused anyway, nothing to tell

  def test_torque_override_yields_below_eps_threshold(self):
    car = _make_car()
    # The EPS's own intervention bit only trips at ~6.5 Nm. We yield proactively at
    # OVERRIDE_STEER_TORQUE (driver torque reads ~0 hands-off), so an override takes less
    # effort and releases before the EPS fights up to its hard threshold.
    cp, sp, cs = car
    parsers = cs.get_can_parsers(cp, sp)
    packer = CANPacker(DBC[CAR.FISKER_OCEAN][Bus.pt])

    def intervening(nm, detd=0, vld=1):
      frame = packer.make_can_msg('EPS_0x1C4', CANBUS.pt, {
        'EPS_DrvrSteerTq': abs(nm), 'EPS_DrvrSteerTqDir': 1 if nm < 0 else 0,
        'EPS_DrvrIntvSteerWhlDetd': detd, 'EPS_DrvrIntvSteerWhlVld': vld})
      for parser in parsers.values():
        parser.update([(0, [frame])])
      return cs.update(parsers)[0] is not None and cs.driver_intervening

    assert not intervening(OVERRIDE_STEER_TORQUE - 1.0)   # under threshold, EPS bit off -> hold
    # A bump: a spike just short of the trip time, then gone, never yields.
    for _ in range(OVERRIDE_TRIP_FRAMES - 1):
      assert not intervening(OVERRIDE_STEER_TORQUE + 3.0)
    assert not intervening(0.0)
    for _ in range(OVERRIDE_TRIP_FRAMES - 1):
      assert not intervening(OVERRIDE_STEER_TORQUE + 0.5)  # the count starts again after a dip
    assert intervening(OVERRIDE_STEER_TORQUE + 0.5)       # held for the trip time -> yield (latched)
    assert intervening(OVERRIDE_RELEASE_TORQUE + 0.5)     # held in the hysteresis band, no chatter
    assert intervening(-(OVERRIDE_STEER_TORQUE + 0.5))    # stays latched, either direction
    # Release only after torque stays below the release gate for the full hold time.
    released = False
    for _ in range(OVERRIDE_RELEASE_FRAMES + 2):
      released = not intervening(0.0)
    assert released
    assert intervening(0.0, detd=1)                       # EPS bit remains an independent backstop

    # The takeover torque is set live (OceanScape's slider); inf leaves only the EPS bit.
    intervening(0.0)
    cs.override_torque = 5.0
    for _ in range(OVERRIDE_TRIP_FRAMES + 2):
      assert not intervening(4.5)
    for _ in range(OVERRIDE_TRIP_FRAMES - 1):
      assert not intervening(5.5)
    assert intervening(5.5)
    for _ in range(OVERRIDE_RELEASE_FRAMES + 2):
      intervening(0.0)
    cs.override_torque = float('inf')
    for _ in range(OVERRIDE_TRIP_FRAMES + 2):
      assert not intervening(6.0)
    assert intervening(6.0, detd=1)

  def _takeover_feed(self, out=None):
    """Feeds 0x1C4 driver torque at 100 Hz, and the hands-on sensor (0x387) at 5 Hz when hod is given. Each
    update's CarState goes in out['ret'] when out is given."""
    cp, sp, cs = _make_car()
    parsers = cs.get_can_parsers(cp, sp)
    packer = CANPacker(DBC[CAR.FISKER_OCEAN][Bus.pt])
    clock = {'ns': 10**9, 'hod_ns': 0}

    def intervening(nm, hod=None, angle=None, kph=None, blinker=None):
      """kph sends the vehicle speed and blinker ('L', 'R' or 'LR') the turn lamps on this frame."""
      clock['ns'] += 10**7
      frames = [packer.make_can_msg('EPS_0x1C4', CANBUS.pt, {
        'EPS_DrvrSteerTq': abs(nm), 'EPS_DrvrSteerTqDir': 1 if nm < 0 else 0, 'EPS_DrvrIntvSteerWhlVld': 1})]
      if kph is not None:
        frames.append(packer.make_can_msg('ESP_0x318', CANBUS.pt, {'ESP_VehSpd': kph}))
      if blinker is not None:
        frames.append(packer.make_can_msg('BCM_0x335', CANBUS.pt, {'BCM_LeTrunLampOutpCmd': int('L' in blinker),
                                                                   'BCM_RiTrunLampOutpCmd': int('R' in blinker)}))
      if angle is not None:
        frames.append(packer.make_can_msg('EPS_0x1C2', CANBUS.pt, {'EPS_SteerWhlAgSig': angle}))
      if hod is not None and clock['ns'] - clock['hod_ns'] >= 2 * 10**8:
        frames.append(packer.make_can_msg('HOD_LINADAS_A_01', CANBUS.pt, {'HOD_Detection': hod}))
        clock['hod_ns'] = clock['ns']
      for parser in parsers.values():
        parser.update([(clock['ns'], frames)])
      ret, _ = cs.update(parsers)
      if out is not None:
        out['ret'] = ret
      return cs.driver_intervening
    return cs, intervening

  def test_hands_off_sensor_needs_more_torque(self):
    # The capacitive sensor sure the hands are off: a bump's torque through the column mustn't take over
    # at the normal threshold, only at OVERRIDE_HANDS_OFF_TORQUE held for OVERRIDE_HANDS_OFF_TRIP_FRAMES.
    cs, intervening = self._takeover_feed()
    for _ in range(50):
      intervening(0.0, hod=2)
    assert cs.hands_off_wheel and not cs.hands_on_wheel
    for _ in range(3 * OVERRIDE_HANDS_OFF_TRIP_FRAMES):
      assert not intervening(OVERRIDE_HANDS_OFF_TORQUE - 0.3, hod=2)
    for _ in range(OVERRIDE_HANDS_OFF_TRIP_FRAMES - 1):
      assert not intervening(OVERRIDE_HANDS_OFF_TORQUE + 0.3, hod=2)
    assert intervening(OVERRIDE_HANDS_OFF_TORQUE + 0.3, hod=2)

  def test_hands_count_as_on_after_takeover(self):
    # The sensor reads hands off just after a hand-back; a re-grab still trips at the hands-on torque.
    cs, intervening = self._takeover_feed()
    for _ in range(50):
      intervening(0.0, hod=1)
    for _ in range(OVERRIDE_TRIP_FRAMES + 2):
      intervening(OVERRIDE_HANDS_ON_TORQUE + 0.3, hod=1)
    for _ in range(OVERRIDE_RELEASE_FRAMES + 60):
      intervening(0.0, hod=2)
    assert not cs.driver_intervening and cs.hands_on_wheel
    for _ in range(OVERRIDE_TRIP_FRAMES + 1):
      intervening(OVERRIDE_HANDS_ON_TORQUE + 0.3, hod=2)
    assert cs.driver_intervening
    for _ in range(int(HOD_AFTER_TAKEOVER * 100) + 50):
      intervening(0.0, hod=2)
    assert cs.hands_off_wheel and not cs.hands_on_wheel

  def test_release_count_survives_drag_torque(self):
    # Letting go mid-corner, the unwinding wheel drags the hand: torque under the trip doesn't restart the count.
    cs, intervening = self._takeover_feed()
    for _ in range(OVERRIDE_TRIP_FRAMES + 2):
      intervening(OVERRIDE_STEER_TORQUE + 0.5)
    for _ in range(OVERRIDE_RELEASE_FRAMES - 1):
      intervening(0.0)
    assert intervening(OVERRIDE_STEER_TORQUE - 0.5)
    assert not intervening(0.0)

  def test_no_release_while_wheel_turning(self):
    # Steering back through centre by hand, torque drops near zero while the wheel still turns: keep yielding
    # until the wheel is nearly still (the 12 o'clock notch, route 88).
    cs, intervening = self._takeover_feed()
    angle = 20.0
    for _ in range(OVERRIDE_TRIP_FRAMES + 2):
      intervening(OVERRIDE_STEER_TORQUE + 0.5, angle=angle)
    assert cs.driver_intervening
    for _ in range(40):                    # 30 deg/s back toward centre, hands light on the wheel
      angle -= 0.3
      assert intervening(0.1, angle=angle)
    for _ in range(OVERRIDE_RATE_FRAMES + OVERRIDE_RELEASE_FRAMES + 2):
      intervening(0.1, angle=angle)
    assert not cs.driver_intervening

  def _take_over_near_center(self, cs, intervening, angle=1.0):
    cs.mads_enabled = True
    for _ in range(50):
      intervening(0.0, hod=1, angle=angle)
    for _ in range(OVERRIDE_HANDS_ON_TRIP_FRAMES + 2):
      intervening(OVERRIDE_HANDS_ON_TORQUE + 0.3, hod=1, angle=angle)
    assert cs.driver_intervening

  def test_no_handback_near_center_with_hands_on(self):
    # Steering straight by hand: light torque and a still wheel between small corrections (route 92). The wheel stays
    # the driver's while the sensor reads hands on, and comes back within a sensor frame of letting go.
    cs, intervening = self._takeover_feed()
    self._take_over_near_center(cs, intervening)
    for _ in range(5):
      for _ in range(HANDBACK_HANDS_ON_FRAMES - 20):
        assert intervening(0.1, hod=1, angle=1.0)
      assert cs.waiting_for_hands_off
      for _ in range(5):
        assert intervening(OVERRIDE_RELEASE_TORQUE + 0.2, hod=1, angle=1.0)
    for _ in range(OVERRIDE_RELEASE_FRAMES + 22):
      intervening(0.1, hod=2, angle=1.0)
    assert not cs.driver_intervening and not cs.waiting_for_hands_off

  def test_handback_near_center_with_resting_hand(self):
    cs, intervening = self._takeover_feed()
    self._take_over_near_center(cs, intervening)
    for _ in range(HANDBACK_HANDS_ON_FRAMES - 1):
      assert intervening(0.1, hod=1, angle=1.0)
    for _ in range(3):
      intervening(0.1, hod=1, angle=1.0)
    assert not cs.driver_intervening

  @parameterized('case', ['off_center', 'turn_signal', 'steering_was_off', 'no_sensor'])
  def test_quick_handback_kept(self, case):
    # Mid-corner, a lane-change nudge, steering switched on with a hand on the wheel, or no sensor: as before.
    cs, intervening = self._takeover_feed()
    angle = HANDBACK_CENTER_ANGLE + 5.0 if case == 'off_center' else 1.0
    self._take_over_near_center(cs, intervening, angle)
    if case == 'turn_signal':
      cs._blinker_on = True
    elif case == 'steering_was_off':
      cs.mads_enabled = False
      intervening(0.1, hod=1, angle=angle)
      cs.mads_enabled = True
    for _ in range(OVERRIDE_RELEASE_FRAMES + 2):
      intervening(0.1, hod=0 if case == 'no_sensor' else 1, angle=angle)
    if case == 'no_sensor':                # until the last hands-on frame has been replaced
      for _ in range(20):
        intervening(0.1, hod=0, angle=angle)
    assert not cs.driver_intervening

  def test_resume_from_wheel_after_steering_straight_by_hand(self):
    # The angle of a push seconds ago is stale once the driver has steered straight by hand since.
    controller, cs, cc, cc_sp = _steering_session(10.0, 10.0)
    cs.hands_on_wheel = True
    controller.update(cc.as_reader(), cc_sp, cs, 0)
    cs.driver_intervening = True
    cs.out.steeringTorque = 1.8
    cs.out.steeringAngleDeg = 8.0
    controller.update(cc.as_reader(), cc_sp, cs, 0)
    cs.waiting_for_hands_off = True
    cs.out.steeringTorque = 0.1
    cs.out.steeringAngleDeg = 1.0
    for _ in range(5):
      controller.update(cc.as_reader(), cc_sp, cs, 0)
    cs.driver_intervening = cs.waiting_for_hands_off = False
    controller.update(cc.as_reader(), cc_sp, cs, 0)
    assert controller._resume_from == 1.0 and controller.engage_delay_remaining == 0

  def test_late_hands_on_reading_trips_at_once(self):
    # A real grab lands before the sensor reports it: once it does, the push already held counts.
    cs, intervening = self._takeover_feed()
    for _ in range(50):
      intervening(0.0, hod=2)
    for _ in range(OVERRIDE_TRIP_FRAMES + 5):
      assert not intervening(OVERRIDE_STEER_TORQUE + 0.3, hod=2)
    for _ in range(20):
      if intervening(OVERRIDE_STEER_TORQUE + 0.3, hod=1):
        break
    assert cs.hands_on_wheel and cs.driver_intervening

  def test_hands_on_takes_over_lower(self):
    cs, intervening = self._takeover_feed()
    for _ in range(50):
      intervening(0.0, hod=1)
    assert cs.hands_on_wheel
    for _ in range(OVERRIDE_HANDS_ON_TRIP_FRAMES - 1):
      assert not intervening(OVERRIDE_HANDS_ON_TORQUE + 0.1, hod=1)
    assert intervening(OVERRIDE_HANDS_ON_TORQUE + 0.1, hod=1)

  def _lane_change_feed(self, kph, blinker, hod=1):
    out: dict = {}
    cs, intervening = self._takeover_feed(out)
    for _ in range(100):
      intervening(0.0, hod=hod, kph=kph, blinker=blinker)
    return cs, lambda nm: intervening(nm, hod=hod, kph=kph, blinker=blinker), out

  @parameterized('blinker, push', [('L', 1.0), ('R', -1.0)])
  def test_lane_change_nudge_takes_more_to_take_over(self, blinker, push):
    # Turn signal on at motorway speed, pushing the way it points: the lane-change nudge doesn't hand the wheel
    # over until LANE_CHANGE_TAKEOVER_TORQUE, but still counts as steeringPressed for the lane change.
    cs, nudge, out = self._lane_change_feed(110, blinker)
    assert cs.hands_on_wheel and out['ret'].vEgo > LANE_CHANGE_TAKEOVER_MIN_SPEED
    for _ in range(100):
      assert not nudge(push * (LANE_CHANGE_TAKEOVER_TORQUE - 0.2))
    assert out['ret'].steeringPressed
    for _ in range(OVERRIDE_HANDS_ON_TRIP_FRAMES - 1):
      assert not nudge(push * (LANE_CHANGE_TAKEOVER_TORQUE + 0.1))
    assert nudge(push * (LANE_CHANGE_TAKEOVER_TORQUE + 0.1))

  @parameterized('kph, blinker, push', [
    (110, 'L', -1.0),   # pushing against the signal
    (110, 'R', 1.0),
    (50, 'L', 1.0),     # town speed
    (110, '', 1.0),     # no signal
    (110, 'LR', 1.0),   # hazards
  ])
  def test_normal_takeover_outside_lane_change_nudge(self, kph, blinker, push):
    _, nudge, _ = self._lane_change_feed(kph, blinker)
    for _ in range(OVERRIDE_HANDS_ON_TRIP_FRAMES - 1):
      assert not nudge(push * (OVERRIDE_HANDS_ON_TORQUE + 0.1))
    assert nudge(push * (OVERRIDE_HANDS_ON_TORQUE + 0.1))

  def test_lane_change_nudge_keeps_higher_slider(self):
    # A takeover slider set above LANE_CHANGE_TAKEOVER_TORQUE isn't lowered by it.
    cs, nudge, _ = self._lane_change_feed(110, 'L', hod=None)
    cs.override_torque = LANE_CHANGE_TAKEOVER_TORQUE + 1.0
    for _ in range(50):
      assert not nudge(LANE_CHANGE_TAKEOVER_TORQUE + 0.5)
    for _ in range(OVERRIDE_TRIP_FRAMES - 1):
      assert not nudge(cs.override_torque + 0.1)
    assert nudge(cs.override_torque + 0.1)

  @parameterized('hod', [0, 3, None])
  def test_normal_takeover_unless_sensor_sure(self, hod):
    # Sensor unavailable / error, or no sensor frames at all: today's torque takeover.
    cs, intervening = self._takeover_feed()
    for _ in range(50):
      intervening(0.0, hod=hod)
    assert not cs.hands_off_wheel
    for _ in range(OVERRIDE_TRIP_FRAMES - 1):
      assert not intervening(OVERRIDE_STEER_TORQUE + 0.3, hod=hod)
    assert intervening(OVERRIDE_STEER_TORQUE + 0.3, hod=hod)

  def test_stale_hands_off_reading_ignored(self):
    cs, intervening = self._takeover_feed()
    for _ in range(50):
      intervening(0.0, hod=2)
    for _ in range(round(HOD_STALE * 100) + 1):
      intervening(0.0)                     # the sensor stops sending
    assert not cs.hands_off_wheel and not cs.hands_on_wheel
    for _ in range(OVERRIDE_TRIP_FRAMES - 1):
      intervening(OVERRIDE_STEER_TORQUE + 0.3)
    assert intervening(OVERRIDE_STEER_TORQUE + 0.3)

  @parameterized('torque', [1.8, -1.8])
  def test_wheel_gives_under_hands_on_push(self, torque):
    controller, cs, cc, cc_sp = _steering_session(0.0, 0.0)
    cs.hands_on_wheel = True
    cs.out.steeringTorque = torque
    for _ in range(100):                   # 1 s of push under the takeover torque
      _, frames = controller.update(cc.as_reader(), cc_sp, cs, 0)
      cs.out.steeringAngleDeg = candidate_angle(frames)
    sent = candidate_angle(frames)
    assert 4.0 < abs(sent) <= STEER_GIVE_MAX + 0.1 and np.sign(sent) == np.sign(torque)
    cs.out.steeringTorque = 0.0            # let go: back to the planned path
    for _ in range(600):
      _, frames = controller.update(cc.as_reader(), cc_sp, cs, 0)
    assert abs(candidate_angle(frames)) < 0.2

  @parameterized('hands_on, torque', [(False, 1.8), (True, STEER_GIVE_DEADBAND - 0.1)])
  def test_no_give_without_hands_or_under_deadband(self, hands_on, torque):
    controller, cs, cc, cc_sp = _steering_session(0.0, 0.0)
    cs.hands_on_wheel = hands_on
    cs.out.steeringTorque = torque
    for _ in range(100):
      _, frames = controller.update(cc.as_reader(), cc_sp, cs, 0)
    assert controller.steer_give == 0.0 and abs(candidate_angle(frames)) < 0.1

  def test_torque_takeover_ramps_release(self):
    # The request stays on while the command walks onto the wheel, then drops.
    controller, cs, cc, cc_sp = _steering_session(0.0, 0.0)
    controller.update(cc.as_reader(), cc_sp, cs, 0)
    cs.out.steeringAngleDeg = 3.0          # the driver has pushed the wheel 3 deg off the command
    cs.driver_intervening = True
    reqs, angles = [], []
    for _ in range(RELEASE_RAMP_FRAMES + 3):
      _, frames = controller.update(cc.as_reader(), cc_sp, cs, 0)
      messages = {addr: data for addr, data, bus in frames if bus == CANBUS.pt}
      reqs.append((messages[0x1C0][3] >> 6) & 3)
      angles.append(candidate_angle(frames))
    assert reqs[:RELEASE_RAMP_FRAMES] == [1] * RELEASE_RAMP_FRAMES and reqs[-1] == 0
    assert all(b >= a for a, b in zip(angles, angles[1:], strict=False))   # no step back
    assert angles[0] < 0.5 and abs(angles[RELEASE_RAMP_FRAMES - 1] - 3.0) < 0.07
    assert cs.steering_yielded

  def test_resume_blends_onto_plan(self):
    # Steering again after a takeover eases from where the wheel is onto the plan over about a second.
    controller, cs, cc, cc_sp = _steering_session(0.0, 0.0)
    cc.actuators.steeringAngleDeg = 8.0
    controller.was_lat_active_prev = False   # resuming
    angles = []
    for _ in range(400):
      _, frames = controller.update(cc.as_reader(), cc_sp, cs, 0)
      if controller.was_tx_lateral_prev:
        angles.append(candidate_angle(frames))
        cs.out.steeringAngleDeg = angles[-1]
    steps = np.diff(angles)
    assert max(steps) < 0.15                  # no slew at the rate limit
    assert abs(angles[-1] - 8.0) < 0.07 and len(angles) > RESUME_BLEND_FRAMES

  @parameterized('plan, start', [(25.0, 20.0), (15.0, 15.0), (-10.0, 8.0)])
  def test_quick_resume_at_held_angle(self, plan, start):
    # Mid-corner correction: the driver holds the wheel at 20 deg, then lets go and it unwinds to 8 deg. We take it
    # straight back (no engage delay or settle wait). From the angle they held when that is toward the plan, no
    # further than the plan; when the plan turns the other way (they were steering away from it), from the wheel.
    controller, cs, cc, cc_sp = _steering_session(plan, plan)
    controller._resume_blend = RESUME_BLEND_FRAMES
    controller.update(cc.as_reader(), cc_sp, cs, 0)
    cs.driver_intervening = True
    cs.out.steeringTorque = 1.8
    cs.out.steeringAngleDeg = 20.0
    for _ in range(RELEASE_RAMP_FRAMES + 20):
      controller.update(cc.as_reader(), cc_sp, cs, 0)
    cs.out.steeringTorque = 0.3            # hands off: the wheel unwinds through carstate's release hysteresis
    cs.out.steeringAngleDeg = 8.0
    controller.update(cc.as_reader(), cc_sp, cs, 0)
    cs.driver_intervening = False
    _, frames = controller.update(cc.as_reader(), cc_sp, cs, 0)
    messages = {addr: data for addr, data, bus in frames if bus == CANBUS.pt}
    assert (messages[0x1C0][3] >> 6) & 3 == 1 and controller.engage_delay_remaining == 0
    assert controller._resume_from == start
    angles = []
    for _ in range(RESUME_BLEND_FRAMES + 150):
      _, frames = controller.update(cc.as_reader(), cc_sp, cs, 0)
      angles.append(candidate_angle(frames))
      cs.out.steeringAngleDeg = angles[-1]
    assert abs(angles[-1] - plan) < 0.1                                           # then onto the plan
    if start == 8.0:
      assert np.all(np.diff(angles) <= 1e-6)                                      # never back the way they pushed

  def test_hands_on_takeover_lets_go_at_once(self):
    # With the sensor reading hands on, the request drops on the takeover tick: no hold to push through.
    controller, cs, cc, cc_sp = _steering_session(0.0, 0.0)
    cs.hands_on_wheel = True
    controller.update(cc.as_reader(), cc_sp, cs, 0)
    cs.out.steeringAngleDeg = 2.0
    cs.out.steeringTorque = 1.2
    cs.driver_intervening = True
    _, frames = controller.update(cc.as_reader(), cc_sp, cs, 0)
    messages = {addr: data for addr, data, bus in frames if bus == CANBUS.pt}
    assert (messages[0x1C0][3] >> 6) & 3 == 0

  def test_release_ramp_cut_by_hard_push(self):
    # A push past RELEASE_RAMP_MAX_TORQUE drops the request at once rather than storing more force in the EPS.
    controller, cs, cc, cc_sp = _steering_session(0.0, 0.0)
    controller.update(cc.as_reader(), cc_sp, cs, 0)
    cs.out.steeringAngleDeg = 2.0
    cs.out.steeringTorque = -1.8
    cs.driver_intervening = True
    _, frames = controller.update(cc.as_reader(), cc_sp, cs, 0)
    messages = {addr: data for addr, data, bus in frames if bus == CANBUS.pt}
    assert (messages[0x1C0][3] >> 6) & 3 == 1
    cs.out.steeringTorque = -(RELEASE_RAMP_MAX_TORQUE + 0.5)
    _, frames = controller.update(cc.as_reader(), cc_sp, cs, 0)
    messages = {addr: data for addr, data, bus in frames if bus == CANBUS.pt}
    assert (messages[0x1C0][3] >> 6) & 3 == 0

  def test_eps_release_not_ramped(self):
    controller, cs, cc, cc_sp = _steering_session(0.0, 0.0)
    controller.update(cc.as_reader(), cc_sp, cs, 0)
    cs.driver_intervening = cs.eps_driver_intervening = True
    _, frames = controller.update(cc.as_reader(), cc_sp, cs, 0)
    messages = {addr: data for addr, data, bus in frames if bus == CANBUS.pt}
    assert (messages[0x1C0][3] >> 6) & 3 == 0

  def test_standstill_pauses_lateral(self):
    car = _make_car()
    # Below ~1 mph we pause actuation so the wheel doesn't creep/center at a stop: Req follows
    # the measured angle (heartbeat) instead of steering to the model target.
    cp, sp, cs = car
    controller = CarController(DBC[CAR.FISKER_OCEAN], cp, sp)
    controller.secoc_key_verified = True
    controller.secoc_key = bytes(16)
    cc_sp = structs.CarControlSP()
    cc_sp.mads.active = True
    controller.was_lat_engaged_prev = True
    controller.was_lat_active_prev = True
    controller.engage_delay_remaining = 0
    controller.apply_angle_last = 10.0
    cs.out = structs.CarState(steeringAngleDeg=10.0, vEgoRaw=0.0)   # stopped
    cs.eps_lat_sts = 2
    cc = structs.CarControl(latActive=True)
    cc.actuators.steeringAngleDeg = 30.0                           # model wants 30 deg
    _, frames = controller.update(cc.as_reader(), cc_sp, cs, 0)
    assert abs(candidate_angle(frames) - 10.0) < 2.0              # paused: holds measured, not 30

  def test_resume_from_pause_rearms_engage_delay(self):
    car = _make_car()
    # Coming out of a pause (override release or crossing the standstill speed) within an
    # engaged session re-arms the engage delay, so we ease back in instead of yanking the wheel.
    cp, sp, cs = car
    controller = CarController(DBC[CAR.FISKER_OCEAN], cp, sp)
    controller.secoc_key_verified = True
    controller.secoc_key = bytes(16)
    cc_sp = structs.CarControlSP()
    cc_sp.mads.active = True
    controller.was_lat_engaged_prev = True
    controller.was_lat_active_prev = False    # lateral was paused last tick
    controller.engage_delay_remaining = 0
    cs.out = structs.CarState(steeringAngleDeg=0.0, vEgoRaw=20.0)
    cs.eps_lat_sts = 2
    cc = structs.CarControl(latActive=True)
    controller.update(cc.as_reader(), cc_sp, cs, 0)
    assert controller.engage_delay_remaining >= controller.ENGAGE_DELAY_TICKS - 1

  def test_settle_wait_holds_until_wheel_steadies(self):
    car = _make_car()
    # On resume we must not re-grab a wheel that's still self-centering fast, or we fight it
    # (jerk + transient EPS abort + false limit alert). Keep holding while the wheel moves,
    # resume only once it steadies.
    cp, sp, cs = car
    controller = CarController(DBC[CAR.FISKER_OCEAN], cp, sp)
    controller.secoc_key_verified = True
    controller.secoc_key = bytes(16)
    cc_sp = structs.CarControlSP()
    cc_sp.mads.active = True
    controller.was_lat_engaged_prev = True
    controller.was_lat_active_prev = False    # resuming from a pause
    controller.engage_delay_remaining = 0
    cs.eps_lat_sts = 2
    cc = structs.CarControl(latActive=True)

    angle = 60.0
    for _ in range(15):                       # wheel self-centering fast (4 deg/tick)
      cs.out = structs.CarState(steeringAngleDeg=angle, vEgoRaw=20.0)
      controller.update(cc.as_reader(), cc_sp, cs, 0)
      angle -= 4.0
    assert controller._settle_hold > 0                                        # still waiting
    assert controller.engage_delay_remaining >= controller.ENGAGE_DELAY_TICKS - 1   # still held

    for _ in range(5):                        # wheel steady now
      cs.out = structs.CarState(steeringAngleDeg=8.0, vEgoRaw=20.0)
      controller.update(cc.as_reader(), cc_sp, cs, 0)
    assert controller._settle_hold == 0                                       # settled -> resume

  def test_override_eps_off_deasserts_then_rearms(self):
    car = _make_car()
    # On-vehicle 2026-10-26: a hard overpower drives the EPS to Off (sts=0) and it stays there
    # while we keep asserting Sts=1, until we stop transmitting. So on EPS-Off we must de-assert
    # (send nothing) to let it reset to Available, then re-arm a fresh engage once it's back and
    # the driver has let go — otherwise lateral pauses on the first override and never resumes.
    cp, sp, cs = car
    controller = CarController(DBC[CAR.FISKER_OCEAN], cp, sp)
    controller.secoc_key_verified = True
    controller.secoc_key = bytes(16)
    cc_sp = structs.CarControlSP()
    cc_sp.mads.active = True
    controller.was_lat_engaged_prev = True
    controller.was_lat_active_prev = True
    controller.engage_delay_remaining = 0
    cs.out = structs.CarState(steeringAngleDeg=0.0, vEgoRaw=20.0)
    cs.eps_lat_sts = 2  # Active
    cc = structs.CarControl(latActive=True)

    def candidates_present():
      _, frames = controller.update(cc.as_reader(), cc_sp, cs, 0)
      return LAT_CANDIDATE_ADDR in {addr for addr, _, bus in frames if bus == LAT_CANDIDATE_BUS}

    assert candidates_present()                      # steady state: transmitting

    # Hard overpower drops the EPS to Off -> we must stop transmitting so it can reset.
    cs.eps_lat_sts = 0
    cs.out.steeringPressed = True
    for _ in range(3):
      assert not candidates_present()
    assert controller._override_eps_recovery

    # EPS back to Available but driver still holding -> stay de-asserted (don't fight).
    cs.eps_lat_sts = 1
    assert not candidates_present()
    assert controller._override_eps_recovery

    # EPS Available AND driver released -> re-arm the engage delay for a fresh handshake.
    cs.out.steeringPressed = False
    controller.update(cc.as_reader(), cc_sp, cs, 0)
    assert not controller._override_eps_recovery
    assert controller.engage_delay_remaining == controller.ENGAGE_DELAY_TICKS

  def test_engage_handoff_seeds_from_measured_angle(self):
    car = _make_car()
    # On-vehicle 2026-10-26: at a moving engage our command was still near 0 (model target)
    # while the wheel sat at -2.4 deg, so panda dropped every candidate for ~160 ms until the
    # limiter slewed in. Through the engage-delay hold apply_angle_last must track the measured
    # wheel angle so the first transmitted frame is a legal one-step slew from the real wheel
    # position, not from a stale reference.
    cp, sp, cs = car
    controller = CarController(DBC[CAR.FISKER_OCEAN], cp, sp)
    controller.secoc_key_verified = True
    controller.secoc_key = bytes(16)
    cc_sp = structs.CarControlSP()
    cc_sp.mads.active = True
    controller.apply_angle_last = 0.0            # stale straight-ahead reference
    measured = -2.4
    cs.out = structs.CarState(steeringAngleDeg=measured, vEgoRaw=20.0)
    cc = structs.CarControl(latActive=True)
    cc.actuators.steeringAngleDeg = 0.0          # model wants straight

    # Rising edge opens the engage delay; through the hold we send nothing and
    # apply_angle_last stays glued to the measured wheel angle. The rising-edge tick seeds
    # the delay and then counts one off it, so there are ENGAGE_DELAY_TICKS - 1 pure hold
    # ticks before the first TX.
    for _ in range(controller.ENGAGE_DELAY_TICKS - 1):
      _, frames = controller.update(cc.as_reader(), cc_sp, cs, 0)
      assert LAT_CANDIDATE_ADDR not in {addr for addr, _, bus in frames if bus == LAT_CANDIDATE_BUS}
      assert math.isclose(controller.apply_angle_last, measured, abs_tol=1e-3)

    # First tick past the hold: we transmit the measured angle itself (no slew, so panda's
    # fresher wheel angle can't put it past the rate limit), never the stale 0.
    _, frames = controller.update(cc.as_reader(), cc_sp, cs, 0)
    assert math.isclose(candidate_angle(frames), measured, abs_tol=0.0625)

    # Then we slew toward the target one rate-limited step at a time from there.
    _, frames = controller.update(cc.as_reader(), cc_sp, cs, 0)
    step = candidate_angle(frames) - measured
    limit = float(np.interp(20.0, *CarControllerParams.ANGLE_LIMITS.ANGLE_RATE_LIMIT_DOWN))
    assert 0.0 < step <= limit + 0.0625

  def test_gw_reset_prestamps_next_window(self):
    car = _make_car()
    # Near the end of a GW reset window the controller must also stamp the first counters of
    # the NEXT window (reset + 1), so panda has a match when OEM restarts at 1 before carstate
    # has seen the restart — otherwise those frames drop and the EPS aborts=8.
    cp, sp, cs = car
    controller = CarController(DBC[CAR.FISKER_OCEAN], cp, sp)
    controller.secoc_key_verified = True
    controller.secoc_key = bytes(16)
    cc_sp = structs.CarControlSP()
    cc_sp.mads.active = True
    controller.was_lat_engaged_prev = True   # already engaged: past the engage-delay window
    controller.was_lat_active_prev = True
    controller.engage_delay_remaining = 0
    cs.out = structs.CarState(steeringAngleDeg=0.0, vEgoRaw=20.0)
    cs.secoc_trip, cs.secoc_reset = 1, 5
    cs.oem_1d0_reset_flag = 5 & 0x3
    cs.oem_1d0_alive, cs.oem_1c0_alive = 3, 3
    cc = structs.CarControl(latActive=True)

    # Mid-window: candidates straddle OEM's counter, none for the next window.
    cs.oem_1d0_secoc_full_ctr = 47
    _, frames = controller.update(cc.as_reader(), cc_sp, cs, 0)
    assert 47 in candidate_wires(frames)
    assert not any(w <= 11 for w in candidate_wires(frames))

    # Near the end of the window: the next window's counters 1..6, stamped for reset 6.
    cs.oem_1d0_secoc_full_ctr = 98
    _, frames = controller.update(cc.as_reader(), cc_sp, cs, 10_000_000)
    low = {(data[4] >> 2) & 0x3F: data[4] & 0x3 for addr, data, bus in frames
           if addr == LAT_CANDIDATE_ADDR and bus == LAT_CANDIDATE_BUS and ((data[4] >> 2) & 0x3F) <= 6}
    assert set(low) == {1, 2, 3, 4, 5, 6}, low
    assert set(low.values()) == {6 & 0x3}

    # GW_Syn_All has stepped but OEM hasn't restarted yet: the window keeps OEM's reset.
    cs.secoc_reset = 6
    _, frames = controller.update(cc.as_reader(), cc_sp, cs, 20_000_000)
    flags = {data[4] & 0x3 for addr, data, bus in frames
             if addr == LAT_CANDIDATE_ADDR and bus == LAT_CANDIDATE_BUS and ((data[4] >> 2) & 0x3F) >= 30}
    assert flags == {5 & 0x3}, flags
