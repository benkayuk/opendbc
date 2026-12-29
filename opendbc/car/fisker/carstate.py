
import math
from collections import deque

from opendbc.can import CANDefine, CANParser
from opendbc.car import DT_CTRL, Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.sunnypilot.car.fisker.values_ext import FiskerFlagsSP
from opendbc.car.fisker.adasis import RouteTurnTracker
from opendbc.car.fisker.values import (
  BUTTON_MAP,
  CANBUS,
  DBC,
  HANDBACK_CENTER_ANGLE,
  HANDBACK_HANDS_ON_FRAMES,
  HOD_AFTER_TAKEOVER,
  HOD_HANDS_ON_HOLD,
  HOD_STALE,
  LANE_CHANGE_TAKEOVER_MIN_SPEED,
  LANE_CHANGE_TAKEOVER_TORQUE,
  OVERRIDE_HANDS_OFF_TORQUE,
  OVERRIDE_HANDS_OFF_TRIP_FRAMES,
  OVERRIDE_HANDS_ON_TORQUE,
  OVERRIDE_HANDS_ON_TRIP_FRAMES,
  OVERRIDE_RATE_FRAMES,
  OVERRIDE_RELEASE_FRAMES,
  OVERRIDE_RELEASE_MAX_RATE,
  OVERRIDE_RELEASE_TORQUE,
  OVERRIDE_STEER_TORQUE,
  OVERRIDE_TRIP_FRAMES,
  STEER_THRESHOLD,
  TAKEOVER_MAX_STEER_ANGLE,
  TAKEOVER_MIN_ACCEL,
)


ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter

BLINKER_HOLD_FRAMES = 60  # 0.6 s at 100 Hz, over the lamp's 0.4 s dark phase

# VCU_GearSig values from DBC VAL_ table
GEAR_MAP = {
  1: GearShifter.park,
  2: GearShifter.neutral,
  3: GearShifter.reverse,
  4: GearShifter.drive,
  6: GearShifter.eco,
  7: GearShifter.sport,
}


# Map from MFSS DBC signal name to openpilot ButtonType
_BUTTON_TYPE = {
  "mainCruise":   ButtonType.mainCruise,
  "setCruise":    ButtonType.setCruise,
  "accelCruise":  ButtonType.accelCruise,
  "decelCruise":  ButtonType.decelCruise,
  # MADS engage/disengage. Sunnypilot's MADS state machine listens for
  # ButtonType.lkas edges in ret.buttonEvents; carrying it through the same
  # BUTTON_MAP → ButtonEvent machinery gives us edge detection for free and
  # keeps MFSS handling in one place.
  "lkas":         ButtonType.lkas,
}
BUTTON_SIGNAL_TO_TYPE = {sig: _BUTTON_TYPE[name] for sig, name in BUTTON_MAP.items()}

# Per-signal predicates for "is this press active" on each MFS button. MFS_0x514 buttons
# are 2-bit (0=No_Pressed, 1=Pressed, 2=Long_Press, 3=Reserved). The car side already
# consumes short-press of MFS_RiBtnSouth for the ACC follow-distance adjustment, so to
# avoid stepping on it we only treat the long-press (value 2) as the MADS trigger.
# Everything else keeps the "any non-zero" meaning.
def get_new_frames(cp: CANParser, msg: str) -> list[dict[str, float]]:
  """Every `msg` frame received since the last update, decoded, oldest first. vl_all holds all of
  them (not just the latest), so a consumer built on this never drops or duplicates a frame."""
  sigs = cp.vl_all[msg]
  n_frames = max((len(vals) for vals in sigs.values()), default=0)
  return [{sig: vals[i] for sig, vals in sigs.items()} for i in range(n_frames)]


# The ADAS won't engage ACC from a stop or a crawl: on route 00000028 East at 2.2 km/h and North at
# 0 and 4.2 km/h did nothing, while North at 12.7 and East at 10.4 km/h engaged. Below this speed, with
# ACC not engaged, East is the steering toggle instead of a request the car would ignore. 4 km/h was too
# low: on route 0000008a East at 6.6, 5.7 and 4.7 km/h, slowing with steering on, did nothing at all.
EAST_SLOW_MAX_SPEED = 8.0 * CV.KPH_TO_MS

# The dash speed (ICC_DispVehSpd) reads above ESP_VehSpd, the speed vEgo comes from: about 6% on route 00000028
# (44 mph on the dash at 41.4 by ESP), more on smaller tyres. The car's ACC holds the dash number at its set speed,
# so cruiseState.speed (what Autospeed caps at, against vEgo) is the set speed times ESP/dash, measured while
# driving steadily; speedCluster stays the dash number. 1.0 until the first measurement.
DASH_RATIO_MIN_SPEED = 30.0 * CV.KPH_TO_MS
DASH_RATIO_MAX_ACCEL = 0.5   # m/s^2: the 10 Hz dash number lags while speeding up or slowing
DASH_RATIO_ALPHA = 0.01      # ~1 s at 100 Hz
DASH_RATIO_LIMITS = (0.85, 1.02)


def _dash_ratio_sample(v_esp: float, v_dash: float, a_ego: float) -> float | None:
  if v_dash < DASH_RATIO_MIN_SPEED or abs(a_ego) > DASH_RATIO_MAX_ACCEL:
    return None
  return min(max(v_esp / v_dash, DASH_RATIO_LIMITS[0]), DASH_RATIO_LIMITS[1])


def _is_pressed(sig: str, cur: int) -> bool:
  if sig == "MFS_RiBtnSouth":
    return cur == 2
  return cur != 0


# How many carState updates (~100 Hz card cycles) a hard EPS lateral abort must
# persist before we escalate from the instantaneous soft mute (steerFaultTemporary)
# to a full MADS disengage (steerFaultPermanent). Kept deliberately small: when the
# EPS raises AbortFb=8 (CAN/SecOC reject) or AdasLatCtrlSts=Failure it has stopped
# steering for us, and on-vehicle it does NOT reliably re-accept control afterwards
# (observed 2026-10-19: a ~52 ms abort dropped the EPS to Off and it stayed Off for
# the rest of the session while we kept TXing valid frames). So the right response
# is to STOP lateral, not keep pretending to steer. This few-frame window only
# rejects isolated single-frame CAN noise; a real abort trips it in ~30 ms. Tracked
# live (never latched) so it clears when the EPS recovers and the driver re-engages.
EPS_HARD_FAULT_DISENGAGE_FRAMES = 3

# How many carState updates (~100 Hz) ACC must sit in a Failure state (9/10) before we
# report accFaulted. Every North (cancel) press while ACC is active goes 3 -> 8
# (Deactivation_other) -> 10 for one or two ADAS_0x313 frames (20-40 ms) -> 2 (Standby);
# seen on all six cancels in the 2026-10-28 drive. Reporting that blip raised "Cruise Fault:
# Restart the car" and, through cruiseState.available, dropped MADS. A real failure stays put,
# so half a second costs nothing: cruiseState.enabled is already False in 9/10, which is what
# disengages openpilot.
ACC_FAULT_DEBOUNCE_FRAMES = 50

# After every car start the ADAS reports ACC as Failure_irreversible (10) until it has taken the
# 0x52A spoof, and often until the car has been through P once: 10 to 35 s, through D shifts too
# (2026-11-13 routes 0000000d, 00000012). Until ACC has reached Standby once since openpilot
# started, 9/10 means "still starting": unavailable, not a fault. If it never comes up, it is a
# fault after this long in a forward gear with the ADAS on our copy (ADAS_ACCFuncTyp set, not
# Default_no_function): before that the takeover is still held (TAKEOVER_HOLD_FRAMES) or the spoof
# watchdog paused the copy.
ACC_STARTUP_GRACE_FRAMES = 6000  # 60 s
ACC_READY_STATES = (2, 3, 4, 5, 6, 7, 8, 11)  # Standby and every state past it

# The ACC switching itself off: straight from engaged (Active, Override, the standstill holds) to a Failure state.
# A switch-off by the driver first goes through Deactivation (7 brake, 8 other) and blips through 10 from there
# (all 13 cancels on route 28). Iguins' route 000000fa (Dec 22) went 3 -> 10 -> 7 -> 2 in a curve with no pedal or
# button, and Ben's Dec 23 shutdown 3 -> 9 -> 0 -> 10; both times the car's own "ACC fault" warning, hidden by the
# panda, was the only sign. Held this long so selfdrived can't miss it (sunnypilot's accDroppedOut alert).
# (After Iguins' 52dca7e8.)
ACC_ENGAGED_STATES = (3, 4, 5, 6, 11)
ACC_DROPOUT_FRAMES = 50

FACM_ACTIVE_STATES = (4, 5, 7, 8)  # ADAS_FACM_Sts: the car's forward collision system is warning or braking


# Every signal in ICC_0x52A. Enumerated once here so carstate snapshots the whole frame
# and the carcontroller can round-trip it into the spoofed packet with only
# ICCACCFuncTyp overridden. The two "_Rsv" signals cover bits 49 and 55 (undefined in
# the source spec) so byte 6 is fully accounted for.
ICC_0x52A_SIGNALS = (
  "ICC_0x52ACheckSum",
  "ICC_0x52AAliveCounter",
  "ICC_FACMDynmcSenstvty",
  "ICCUsrProfTiGapSet",
  "ICC_LKASetting",
  "ICC_FACMSetting",
  "ICC_AEBSensitivity",
  "ICC_BACMSetting",
  "ICC_BACMSensitivity",
  "ICC_AEBJerkSetReq",
  "ICCActvStyGlblSetting",
  "ICC_TSRSetting",
  "ICC_ESASetting",
  "ICCELKASteeringInterventionSet",
  "ICCLaneTrajectorySetting",
  "ICCACCSwt",
  "ICCACCAutoSpdSts",
  "ICCACCSpdStepSize",
  "ICCACCFuncTyp",
  "ICCACCSpdLimOffs",
  "ICCACCSpdLimOffsTyp",
  "ICCACCTerrainSetting",
  "ICC_0x52A_Rsv49",
  "ICCACCTiGapCfm",
  "ICCISASetting",
  "ICC_0x52A_Rsv55",
  "ICC_FCTASensitivity",
  "ICCISAWarnStopReq",
  "ICC_TLRSetting",
  "ICC_FCTA_Setting",
)

# Every signal in EPS_0x1C2 — same round-trip pattern as ICC_0x52A so carstate can
# snapshot the whole frame and carcontroller can emit a bus-2 copy with just
# EPS_AdasLatCtrlSts overridden to 1 (Available) during our MADS engagement. Hides
# from the OEM ADAS module that another controller (us) is driving the EPS, which
# otherwise shows up on the cluster as "LKA not available" because of the mismatch
# between OEM's own ADAS_LatCtrl_Req=0 and the EPS reporting AdasLatCtrlSts=Active.
EPS_0x1C2_SIGNALS = (
  "EPS_1C2_CheckSum",
  "EPS_1C2_AliveCounter",
  "EPS_AbortFb",
  "EPS_SteerWhlAgSig",
  "EPS_SteerAgSnsrCalSts",
  "EPS_SteerWhlAgSigVld",
  "EPS_SteerWhlRotSpdDir",
  "EPS_SteerWhlRotSpdVld",
  "EPS_SteerWhlRotSpd",
  "EPS_AdasLatCtrlSts",
  "EPS_AdasLatCtrlStsVld",
  "EPS_AsscMotCrtTq",
)


class Secoc121Counter:
  """The Hydra's own ADAS_0x121 (ACC accel request) for Autospeed: its request, and the counters the carcontroller
  stamps its candidates for. The full SecOC counter is rebuilt like 0x1D0's in CarState.update: wire wraps
  counted within a window, which restarts when the frame's own reset flag changes."""
  STALE_FRAMES = 5  # carstate updates without a frame (50 ms) before the request no longer counts

  def __init__(self):
    self.accel = 0.0
    self.valid = False      # ADAS_LgtCtrl_AccelVld Valid, on a frame recent enough to use
    self.alive = 0
    self.full_ctr = 0
    self.reset_flag = 0
    self._wraps = 0
    self._wire_last = 0
    self._rflag_last: int | None = None
    self._missing = self.STALE_FRAMES
    self._vld = False

  def update(self, frames: list[dict[str, float]]) -> None:
    for f in frames:
      fresh0 = int(f["ADAS_121_SSecOC_Fresh_Byte0"])
      wire, rflag = (fresh0 >> 2) & 0x3F, fresh0 & 0x3
      if self._rflag_last is None or rflag != self._rflag_last:
        self._wraps = 0
      elif wire < self._wire_last:
        self._wraps += 1
      self._wire_last, self._rflag_last = wire, rflag
      self.reset_flag = rflag
      self.full_ctr = self._wraps * 64 + wire
      self.alive = int(f["ADAS_121_AliveCounter"])
      self.accel = float(f["ADAS_LgtCtrl_AccelReq"])
    if frames:
      self._missing = 0
      self._vld = int(frames[-1]["ADAS_LgtCtrl_AccelVld"]) == 1
    else:
      self._missing = min(self._missing + 1, self.STALE_FRAMES)
    self.valid = self._vld and self._missing < self.STALE_FRAMES


EMERGENCY_HOLD_FRAMES = 100   # carstate updates (1 s) the Hydra's own 0x121 keeps after an emergency request


class CarState(CarStateBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    self.accel_sensor = 0.0  # YRS_LgtAcce in m/s^2: feels the slope too, so not aEgo
    # FiskerBasicCruise: the VCU's basic cruise also counts (cars without ACC coded)
    self.vcu_basic_cruise = bool(CP_SP.flags & FiskerFlagsSP.VCU_BASIC_CRUISE)
    # FiskerAutospeed: the Hydra's 0x121 and 0x118 are parsed for autospeed.py, which the carcontroller runs and
    # reports here. Not with basic cruise: without ACC coded the ADAS's ACC never leaves Off, so Autospeed could
    # never act, and the switch would only make the screens say it's on
    self.autospeed = bool(CP_SP.flags & FiskerFlagsSP.AUTOSPEED) and not self.vcu_basic_cruise
    self.autospeed_on = False      # FiskerAutospeed, set live by card (10 Hz): off, the car's own ACC drives
    self.hydra_121 = Secoc121Counter()
    self.hydra_emergency = False   # an AEB, pre-fill, brake-jerk or brake-assist request on 0x118 in the last second
    self._emergency_frames = 0
    self.acc_state = 0
    self.autospeed_state = structs.CarStateSP.AutospeedState.off
    # The gateway mirrors the body/HMI signals (gear, pedal, doors, seatbelt,
    # blinkers, MFSS buttons) onto ADASBUS, so the port reads everything from
    # a single bus (Bus.pt = ADASBUS). No IBUS1 tap is required.
    self.can_define_pt = CANDefine(DBC[CP.carFingerprint][Bus.pt])

    # SecOC sync state parsed from GW_Syn_All (0x20): the current Trip and Reset
    # counters (shared by all secured PDUs) and the sync MAC for key verification.
    self.secoc_trip = 0
    self.secoc_reset = 0
    self.secoc_sync_mac = b"\x00\x00\x00"
    self.secoc_sync_seen = False

    # OEM ADAS's own counters on 0x1D0 / 0x1C0, snapshotted from bus 2 (cam-side of the
    # camera splice). The EPS validates our re-engage frames against its "last accepted
    # counter + 1" rule — if we transmit a value that isn't OEM_last + 1, EPS rejects and
    # latches an LKA fault. Feeding OEM's latest AliveCounter into our carcontroller lets
    # us seed our tx counter to (OEM + 1) at every engagement transition so hand-offs are
    # seamless (see fisker/carcontroller.py). SecOC wire byte is only 6 bits of the full
    # msg_counter; enough to align lower bits at engage.
    self.oem_1d0_alive = 0
    self.oem_1c0_alive = 0
    self.oem_1d0_secoc_wire_ctr = 0    # (byte >> 2) & 0x3F — lower 6 bits of msg_counter

    # Reconstructed FULL SecOC msg_counter for 0x1D0. Only 6 bits are on the wire; the
    # high bits are a per-GW-reset-window count (reset to 0 each ~1 Hz GW reset — see
    # update() for the on-vehicle evidence). The carcontroller seeds its own counter
    # from this at the block moment so the MAC's high bits match the EPS, then free-runs.
    self.oem_1d0_secoc_full_ctr = 0
    self._oem_secoc_wraps = 0
    self._oem_secoc_wire_last = 0
    self._oem_secoc_rflag_last = None   # 0x1D0's own reset flag (byte0 & 3); window-restart key
    self.oem_1d0_reset_flag = 0         # the same flag, for stamping candidates in OEM's window

    # ICC_0x52A cached values. This is the ICC settings frame we spoof on bus 2 when
    # cruise is engaged: we forward every OEM signal untouched EXCEPT ICCACCFuncTyp
    # (which we force to 2 so the ADAS module treats us as "type-2" ACC). Storing the
    # whole signal dict makes the carcontroller a pure passthrough+mutate — every
    # signal ICC set (including the reserved bits ICC_0x52A_Rsv{49,55}) round-trips
    # into our spoofed packet unchanged. `icc_52a_alive` is used to detect a new OEM
    # tick so we emit exactly one spoofed frame per OEM tick (no duplicates, no gaps).
    self.icc_52a_values: dict[str, float] = {}
    self.icc_52a_alive = -1     # sentinel; -1 means "no ICC frame seen yet"
    self.icc_52a_seen = False
    # ICC_0x35B (SVS view requests + BSD/DOW/APA/park-assist settings): every frame since
    # the last update, re-sent to the ADAS module on bus 2 with ICC_0x35B_OVERRIDES applied.
    self.icc_0x35b_frames: list[dict[str, float]] = []

    # EPS_0x1C2 cache for the LatCtrlSts spoof (see EPS_0x1C2_SIGNALS above).
    self.eps_1c2_values: dict[str, float] = {}
    self.eps_1c2_alive = -1

    # EPS lateral state cache + fault latches (see update()). Default to Off / No_Abort
    # so a startup race (CS consumed before first 0x1C2) reads as "EPS not yet in
    # control" instead of a false "Active".
    self.eps_lat_sts = 0             # 0=Off, 1=Available_For_Control, 2=Active, 3=Failure
    self.eps_abort = 0               # EPS_AbortFb enum
    self.eps_sts_ever_valid = False  # latches once EPS_AdasLatCtrlStsVld == 1
    self.eps_fault_latched = False
    self.eps_hard_fault_frames = 0   # consecutive updates with a hard EPS lateral abort

    # Driver-intervention bit (EPS_DrvrIntvSteerWhlDetd). Separate from steeringPressed:
    # steeringPressed is sensitive (light touch) for auto-lane-change / UI; this is
    # conservative (real overpower) for the EPS release in carcontroller. See update().
    self.driver_intervening = False
    # Torque-override hysteresis: latch set when driver torque exceeds OVERRIDE_STEER_TORQUE,
    # cleared only after it falls below OVERRIDE_RELEASE_TORQUE for OVERRIDE_RELEASE_FRAMES —
    # stops the ~10 Hz grab/release chatter when the driver holds right at the trip point.
    self._torque_override_latch = False
    self._torque_override_release_frames = 0
    self._torque_override_trip_frames = 0
    self._torque_override_trip_frames_hands_off = 0
    # Hand-back near centre (see HANDBACK_CENTER_ANGLE)
    self._handback_quiet_frames = 0        # updates in a row with light torque and a still wheel
    self._takeover_while_steering = False  # this takeover began with steering on and no turn signal
    self._blinker_on = False               # turn signal as of the last update
    self._blinker_dir = 0                  # 1 left, -1 right, 0 neither or both, as of the last update
    self.waiting_for_hands_off = False     # the takeover is held only because the hands are still on the wheel
    # Hands-on wheel sensor (0x387): hands_on_wheel / hands_off_wheel are both False with no fresh reading
    self.hands_on_wheel = False
    self.hands_off_wheel = False
    self._sensor_hands_on = False   # the latest fresh reading, without the holds
    self._hod_last_on_nanos = 0
    self._last_takeover_nanos = 0       # last frame a torque takeover was latched
    self._recent_angles = deque(maxlen=OVERRIDE_RATE_FRAMES + 1)   # wheel angle, for the release's stillness check
    # The EPS's own intervention bit (~6.5 Nm), apart from our torque takeover
    self.eps_driver_intervening = False
    # The takeover torque, set live by card from FiskerOverrideTorque (the OceanScape takeover slider). inf hands the
    # takeover to the EPS's own ~6.5 Nm intervention bit alone.
    self.override_torque = OVERRIDE_STEER_TORQUE

    # Per-button MADS arming. Both MFS_RiBtnNorth and MFS_RiBtnEast engage the car's ACC
    # on the vehicle side; this port differentiates them on whether sunnypilot MADS auto-
    # engages lateral alongside. Starts False (ACC-only) each boot — the FiskerMadsArmed
    # param is CLEAR_ON_MANAGER_START so it also comes back False after manager restart.
    # Params is imported lazily (openpilot.common.params requires libparams_c, which isn't
    # built in a plain opendbc test env on macOS); the first time we need to write the
    # sidechannel we construct it, and if even that fails (test harness) we swallow the
    # error so test_car_interfaces still passes.
    self._mads_arm_from_east = False
    self._east_toggle = False         # the current East press started with cruise engaged: MADS toggle
    self._roll_press_prev = False
    self._east_slow = False           # the current East press started below EAST_SLOW_MAX_SPEED with ACC not engaged
    self.mads_enabled = False         # set by carcontroller from CC_SP.mads.enabled (one update behind)
    self._params = None               # lazily constructed on first write
    self._prev_cc_state = 0           # tracks ADAS_Sts_ACC_ICC for cruise→Off reset edge
    self.dash_ratio = 1.0             # ESP_VehSpd / ICC_DispVehSpd, see DASH_RATIO_MIN_SPEED
    self._dash_ratio_seen = False
    self._acc_failure_frames = 0      # consecutive updates with ACC in a Failure state (9/10)
    self._acc_ready_seen = False      # ACC has reached Standby (or beyond) since openpilot started
    self._acc_startup_frames = 0      # updates in a forward gear with ACC failing before it was ever ready
    self._acc_dropout_frames = 0      # updates left to report ACC switching itself off (ACC_DROPOUT_FRAMES)
    self.updates = 0                  # carState updates since start (100 Hz), for the takeover hold
    self.steady_frames = 0            # consecutive updates of driving_steadily, for a takeover while moving
    self.adas_acc_func_typ = 0        # ADAS_ACCFuncTyp: the function type of our 0x52A copy once the ADAS has taken it

    # Button state edge detection
    self._prev_button_state = {sig: 0 for sig in BUTTON_SIGNAL_TO_TYPE}
    self._south_prev = 0
    self._south_short = False  # the current South press hasn't turned long

    # The next turn on the head unit's guided route (adasis.py)
    self.route_turn = RouteTurnTracker()
    # Set by carcontroller while it has stopped steering and left the wheel to the driver
    self.steering_yielded = False

  def _update_hands_on(self, cp_pt) -> None:
    """Hands-on wheel sensor (HOD_LINADAS_A_01, ~5 Hz). Hands on is held HOD_HANDS_ON_HOLD after the last
    hands-on frame (it flickers on a light grip); hands off needs a fresh hands-off frame and no hands on
    within the hold, and the hands count as on for HOD_AFTER_TAKEOVER after a takeover (the sensor is slow to
    see the hand that just let go come back). Otherwise unavailable, error, missing or stale frames leave both False."""
    now = cp_pt.ts_nanos["EPS_0x1C4"]["EPS_DrvrSteerTq"]
    hod_nanos = cp_pt.ts_nanos["HOD_LINADAS_A_01"]["HOD_Detection"]
    fresh = hod_nanos > 0 and now - hod_nanos < HOD_STALE * 1e9
    detection = int(cp_pt.vl["HOD_LINADAS_A_01"]["HOD_Detection"]) if fresh else 0
    if detection == 1:
      self._hod_last_on_nanos = hod_nanos
    recent_on = self._hod_last_on_nanos > 0 and now - self._hod_last_on_nanos < HOD_HANDS_ON_HOLD * 1e9
    if self._torque_override_latch:
      self._last_takeover_nanos = now
    after_takeover = self._last_takeover_nanos > 0 and now - self._last_takeover_nanos < HOD_AFTER_TAKEOVER * 1e9
    recent_on = recent_on or (fresh and after_takeover)
    self.hands_on_wheel = fresh and recent_on
    self.hands_off_wheel = fresh and detection == 2 and not recent_on
    self._sensor_hands_on = detection == 1

  def _set_mads_arm(self, armed: bool) -> None:
    """Update the MADS-arm state + its Params sidechannel to sunnypilot MADS.

    Params is imported lazily: the opendbc test harness on macOS doesn't have
    libparams_c built, so instantiating Params at import or __init__ time crashes
    test_car_interfaces. On-device the import succeeds; in tests the ImportError
    is swallowed and the in-memory state still updates (which is all the tests
    see). put_bool failures are swallowed for the same reason."""
    self._mads_arm_from_east = armed
    if self._params is None:
      try:
        from openpilot.common.params import Params
        self._params = Params()
      except Exception:  # Import or initialization failure means params are unavailable.
        return
    try:
      self._params.put_bool("FiskerMadsArmed", armed)
    except Exception:
      pass

  def driving_steadily(self, ret: structs.CarState, facm_sts: int) -> bool:
    """Nothing for the car's own driver assistance to do, so the takeover's ~35 ms bus cut can't interrupt it
    (values.TAKEOVER_STEADY_FRAMES): no braking, the wheel near straight, and no ACC, lane keeping or collision warning."""
    return (ret.gearShifter in (GearShifter.drive, GearShifter.eco, GearShifter.sport) and not ret.standstill and not ret.brakePressed and
            self.accel_sensor > TAKEOVER_MIN_ACCEL and abs(ret.steeringAngleDeg) < TAKEOVER_MAX_STEER_ANGLE and
            not ret.cruiseState.enabled and self.eps_lat_sts != 2 and facm_sts not in FACM_ACTIVE_STATES)

  def update_dash_ratio(self, ret: structs.CarState) -> None:
    sample = _dash_ratio_sample(ret.vEgoRaw, ret.vEgoCluster, ret.aEgo)
    if sample is not None:
      self.dash_ratio = sample if not self._dash_ratio_seen else self.dash_ratio + DASH_RATIO_ALPHA * (sample - self.dash_ratio)
      self._dash_ratio_seen = True

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp_pt = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    ret = structs.CarState()
    ret_sp = structs.CarStateSP()
    self.updates += 1

    # ---- Speed (wheel speeds + cluster) ----------------------------------
    wsf = cp_pt.vl["ESP_0x115"]
    wsr = cp_pt.vl["ESP_0x116"]
    ret.wheelSpeeds.fl = wsf["ESP_WhlSpd_LF"] * CV.KPH_TO_MS
    ret.wheelSpeeds.fr = wsf["ESP_WhlSpd_RF"] * CV.KPH_TO_MS
    ret.wheelSpeeds.rl = wsr["ESP_WhlSpd_RL"] * CV.KPH_TO_MS
    ret.wheelSpeeds.rr = wsr["ESP_WhlSpd_RR"] * CV.KPH_TO_MS

    ret.vEgoRaw = cp_pt.vl["ESP_0x318"]["ESP_VehSpd"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    # ICC_DispVehSpd is the number on the cluster, in the driver-selected unit
    # (ICC_DispVehSpdUnit VAL_: 0=KMH, 1=MPH). It MUST be converted with the matching
    # factor — on a US car (mph cluster) treating it as km/h reads ~1.609x low
    # (35 mph shows as 22). vEgoCluster is what the UI displays in preference to vEgo.
    icc = cp_pt.vl["ICC_0x531"]
    icc_to_ms = CV.MPH_TO_MS if icc["ICC_DispVehSpdUnit"] == 1 else CV.KPH_TO_MS
    ret.vEgoCluster = icc["ICC_DispVehSpd"] * icc_to_ms
    self.update_dash_ratio(ret)
    ret.standstill = ret.vEgoRaw < 0.01

    # ---- IMU ----
    yrs112 = cp_pt.vl["YRS_0x112"]
    ret.yawRate = yrs112["YRS_YawRate"] * CV.DEG_TO_RAD
    # aEgo stays the wheel-speed one from update_speed_kf above. YRS_LgtAcce (the accelerometer) also feels the
    # slope: uphill it read about +0.2 m/s^2 while the car was slowing (route 0000008d), which would push
    # sunnypilot's longitudinal correction (a_target - aEgo) the wrong way. The takeover gate keeps using it.
    self.accel_sensor = cp_pt.vl["YRS_0x113"]["YRS_LgtAcce"] * 9.81

    # ---- Steering ----
    eps_ang = cp_pt.vl["EPS_0x1C2"]
    eps_tq = cp_pt.vl["EPS_0x1C4"]
    ret.steeringAngleDeg = eps_ang["EPS_SteerWhlAgSig"]
    # rate from numerical diff is handled by selfdrived; provide raw signal if available

    drvr_tq_dir = eps_tq["EPS_DrvrSteerTqDir"]   # 0=CCW (positive), 1=CW (negative)
    drvr_tq_mag = eps_tq["EPS_DrvrSteerTq"]      # 0..8 Nm (column torque — INCLUDES motor reaction)
    ret.steeringTorque = drvr_tq_mag * (-1.0 if int(drvr_tq_dir) == 1 else 1.0)
    ret.steeringTorqueEps = eps_ang["EPS_AsscMotCrtTq"]

    # Two different "driver is touching the wheel" concepts, with different sources:
    #
    #   ret.steeringPressed  <- light column-torque threshold (sensitive)
    #     Consumed by sunnypilot for auto-lane-change ("blinker on + lean the wheel
    #     that way"), nudge-steer alerts, and the standard steering-pressed UI. A
    #     user tap for a lane change barely registers on the dedicated intervention
    #     bit, so if we drove this off that bit, ALC would silently stop working.
    #     The column torque is noisy during active LKA (includes motor reaction)
    #     but openpilot's lane-change gates it behind blinker anyway, so stray
    #     false-fires don't cause spurious lane changes.
    #
    #   self.driver_intervening  <- EPS's dedicated EPS_DrvrIntvSteerWhlDetd bit
    #     Consumed by carcontroller for the EPS release (drop ADAS_LatCtrl_Req=0
    #     so the EPS stops servoing). We want this to only trip on real driver
    #     overpower, not a tap — the EPS computes it with internal knowledge of
    #     its motor contribution, so it doesn't false-fire from reaction torque
    #     the way a plain column-torque threshold does. Fall back to the torque
    #     threshold only if the EPS reports the intervention bit as
    #     Initializing/Invalid, so we always have *some* release trigger.
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > STEER_THRESHOLD, 5)
    drvr_intv_vld = int(eps_tq["EPS_DrvrIntvSteerWhlVld"]) == 1
    drvr_intv = int(eps_tq["EPS_DrvrIntvSteerWhlDetd"]) == 1
    # Proactive torque yield: release lateral once the driver applies OVERRIDE_STEER_TORQUE,
    # well below the EPS's own ~6.5 Nm intervention trip (measured 2026-10-26). This makes an
    # override take less effort and releases before the EPS fights up to its hard threshold,
    # which is what made the wheel jump when control broke free. The EPS bit stays a backstop.
    #
    # Hysteresis: a single threshold chatters when the driver holds right at it — openpilot
    # grabs (adding torque), which moves the reading, which flips the state, ~10 Hz on-vehicle
    # 2026-10-26. So latch on once torque has stayed above OVERRIDE_STEER_TORQUE for OVERRIDE_TRIP_FRAMES (a
    # bump's spike is shorter) and only release once torque has
    # stayed below OVERRIDE_RELEASE_TORQUE for OVERRIDE_RELEASE_FRAMES: a clean grab and a
    # clean release when the driver actually lets go. Near centre, a hand still on the wheel also holds the
    # release (see HANDBACK_CENTER_ANGLE in values.py).
    #
    # The capacitive hands-on sensor tightens this when it is sure the hands are off: a bump or road
    # kick through the column then needs OVERRIDE_HANDS_OFF_TORQUE held for longer. Both counters run
    # all the time, so a grab the sensor reports late trips the moment it does. Sure the hands are on,
    # it lowers the trip to OVERRIDE_HANDS_ON_TORQUE for an easier, smoother takeover.
    self._update_hands_on(cp_pt)
    tq = abs(ret.steeringTorque)
    angle = ret.steeringAngleDeg
    if math.isfinite(angle):
      self._recent_angles.append(angle)
    wheel_rate = 0.0
    if len(self._recent_angles) > 1:
      wheel_rate = (self._recent_angles[-1] - self._recent_angles[0]) / ((len(self._recent_angles) - 1) * DT_CTRL)
    wheel_still = abs(wheel_rate) < OVERRIDE_RELEASE_MAX_RATE
    hands_off_torque = max(self.override_torque, OVERRIDE_HANDS_OFF_TORQUE)
    trip_torque = min(self.override_torque, OVERRIDE_HANDS_ON_TORQUE) if self.hands_on_wheel else self.override_torque
    # A lane-change nudge (turn signal on at speed, pushing the way it points) takes more to take over, so the push
    # that starts the lane change doesn't also hand the wheel over. See LANE_CHANGE_TAKEOVER_TORQUE.
    if self._blinker_dir and ret.vEgo > LANE_CHANGE_TAKEOVER_MIN_SPEED and ret.steeringTorque * self._blinker_dir > 0:
      trip_torque = max(trip_torque, LANE_CHANGE_TAKEOVER_TORQUE)
    self._torque_override_trip_frames_hands_off = self._torque_override_trip_frames_hands_off + 1 if tq > hands_off_torque else 0
    # Only a takeover from sunnypilot's own steering waits. Steering switched on with a hand on the wheel starts
    # at once, and with a turn signal on the push is a lane-change nudge that sunnypilot should carry on from.
    if not self.mads_enabled or self._blinker_on:
      self._takeover_while_steering = False
    self._handback_quiet_frames = self._handback_quiet_frames + 1 if tq < OVERRIDE_RELEASE_TORQUE and wheel_still else 0
    self.waiting_for_hands_off = False
    if tq > trip_torque:
      self._torque_override_trip_frames += 1
      self._torque_override_release_frames = 0
      if self.hands_off_wheel:
        trip = self._torque_override_trip_frames_hands_off >= OVERRIDE_HANDS_OFF_TRIP_FRAMES
      else:
        trip_frames = OVERRIDE_HANDS_ON_TRIP_FRAMES if self.hands_on_wheel else OVERRIDE_TRIP_FRAMES
        trip = self._torque_override_trip_frames >= trip_frames
      if trip:
        if not self._torque_override_latch:
          self._takeover_while_steering = self.mads_enabled and not self._blinker_on
        self._torque_override_latch = True
    elif self._torque_override_latch:
      if tq < OVERRIDE_RELEASE_TORQUE and wheel_still:
        self._torque_override_release_frames += 1
        if self._torque_override_release_frames >= OVERRIDE_RELEASE_FRAMES:
          self.waiting_for_hands_off = (self._takeover_while_steering and self._sensor_hands_on and
                                        abs(angle) < HANDBACK_CENTER_ANGLE and
                                        self._handback_quiet_frames < HANDBACK_HANDS_ON_FRAMES)
          self._torque_override_latch = self.waiting_for_hands_off
    if tq <= trip_torque:
      self._torque_override_trip_frames = 0
    torque_override = self._torque_override_latch
    self.eps_driver_intervening = drvr_intv_vld and drvr_intv
    if drvr_intv_vld:
      self.driver_intervening = drvr_intv or torque_override
    else:
      self.driver_intervening = abs(ret.steeringTorque) > STEER_THRESHOLD

    # EPS lateral control state (EPS_AdasLatCtrlSts on 0x1C2):
    #   0=Off, 1=Available_For_Control, 2=Active, 3=Failure
    # Surface faults in two tiers (see below): a latched soft mute and a hard MADS
    # disengage once an abort is sustained.
    # Retain a reported fault through Off/Initializing until valid Available/Active
    # feedback confirms recovery. Abort=0 alone is insufficient: recorded failures
    # reset that code while the EPS is still Off and cannot provide steering.
    #
    # EPS_AbortFb enum (0x1C2):
    #   0=No_Abort, 1=Driver_Interference_StrWhl, 6=EPS_Internal_Failure,
    #   7=Vehicle_Speed_Exceeds_Limits, 8=CAN_communication_issue, 9=Other_Abort_Reasons
    # Driver interference (1) is EXPECTED during co-steering and intentionally does NOT
    # raise a fault — carcontroller drops Req=0 on driver_intervening to release
    # the EPS. Any other non-zero AbortFb is a real abort worth surfacing.
    eps_lat_sts = int(eps_ang["EPS_AdasLatCtrlSts"])
    eps_lat_sts_vld = int(eps_ang["EPS_AdasLatCtrlStsVld"]) == 1
    eps_abort = int(eps_ang["EPS_AbortFb"])
    # Latch once we've seen the EPS report Valid at least once — avoids faulting
    # during boot while the signal is still Initializing. Reset at ignition cycle.
    self.eps_sts_ever_valid = self.eps_sts_ever_valid or eps_lat_sts_vld
    eps_hard_fault = self.eps_sts_ever_valid and (
      eps_lat_sts == 3 or (eps_abort not in (0, 1))
    )
    # Soft response (instantaneous, latched): mute the request (selfdrived drops
    # CC.latActive) and show "Lateral Fault" until the EPS confirms recovery.
    if eps_hard_fault:
      self.eps_fault_latched = True
    elif eps_lat_sts_vld and eps_lat_sts in (1, 2) and eps_abort == 0:
      self.eps_fault_latched = False
    ret.steerFaultTemporary = self.eps_fault_latched
    # On its own the soft response does NOT disengage MADS — selfdrived routes
    # steerFaultTemporary to steerTempUnavailable, which collapses to the WARNING-only
    # "silent" variant whenever the wheel was touched within 1.5 s or at standstill
    # (exactly the abort situation) and then sticks. So MADS stays `active`, the
    # carcontroller keeps TXing Sts=1/Req=0, and the UI claims lateral is engaged while
    # the EPS has actually bailed.
    # Hard response (~30 ms later): a real abort means the EPS has given up and
    # won't come back on its own, so escalate to steerFaultPermanent ->
    # steerUnavailable -> IMMEDIATE_DISABLE, which the MADS state machine honors
    # instantly and actually aborts lateral. Tracked live on the raw abort (never
    # latched) so it clears as soon as the EPS stops reporting it; the driver can
    # re-engage with a button press once the soft latch above has also cleared.
    self.eps_hard_fault_frames = self.eps_hard_fault_frames + 1 if eps_hard_fault else 0
    ret.steerFaultPermanent = self.eps_hard_fault_frames >= EPS_HARD_FAULT_DISENGAGE_FRAMES
    # Stash the raw EPS state for carcontroller / diagnostics.
    self.eps_lat_sts = eps_lat_sts
    self.eps_abort = eps_abort

    # ---- Pedals ----
    # VCU_0x214 is the gateway-mirrored VCU status on ADASBUS (SecOC-protected,
    # but the signal payload is cleartext). Carries gear, accel pedal %, brake.
    vcu = cp_pt.vl["VCU_0x214"]
    ret.gasPressed = vcu["VCU_APSPerc"] > 1.0    # > 1% pedal = pressed
    ret.brakePressed = (cp_pt.vl["ESP_0x318"]["ESP_BrkPedlSts"] == 1) or (vcu["VCU_BrkSig"] == 1)
    # NOTE: ret.brake (analog 0..1 pedal fraction from ESP_0x120 MstCylP) was set in the
    # tizi port. In this openpilot release the CarState.brake field moved to the deprecated
    # group and is no longer consumed by selfdrived — brakePressed alone drives the state
    # machine. We drop the master-cylinder computation entirely; if a future feature needs
    # analog brake force, expose it through CarStateSP instead.

    # ---- Gear ----
    gear_val = int(cp_pt.vl["VCU_0x214"]["VCU_GearSig"])
    ret.gearShifter = GEAR_MAP.get(gear_val, GearShifter.unknown)

    # ---- Doors / seatbelt ----
    doors = cp_pt.vl["BCM_0x343"]
    ret.doorOpen = bool(doors["BCM_DrFrntDoorSts"] or doors["BCM_PasFrntDoorSts"]
                        or doors["BCM_LeReDoorSts"] or doors["BCM_RiReDoorSts"])
    # ACU_BucSwtStFrntDrvr VAL_: 0=Buckled, 1=Not_Buckled, 2=Fault, 3=Invalid
    ret.seatbeltUnlatched = cp_pt.vl["ACU_0x159"]["ACU_BucSwtStFrntDrvr"] == 1

    # ---- Blinkers ----
    # The BCM's lamp outputs flash (0.4 s on, 0.4 s off; route 00000014). Hold each one over the dark
    # phase so a blinker reads as one steady signal for lane changes, lane turns and BlinkerPauseLateral.
    bcm335 = cp_pt.vl["BCM_0x335"]
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(BLINKER_HOLD_FRAMES, bool(bcm335["BCM_LeTrunLampOutpCmd"]),
                                                                      bool(bcm335["BCM_RiTrunLampOutpCmd"]))
    self._blinker_on = ret.leftBlinker or ret.rightBlinker
    self._blinker_dir = int(ret.leftBlinker) - int(ret.rightBlinker)

    # ---- Blind spot monitoring ----
    # BSM is authored by the OEM ADAS module on the cam-side bus (Bus.cam = bus 2).
    # 0x315 (BSD_CID_{Le,Ri}DispReq): 4-value threat enum
    # (1=threat, 2=threat+turn-indicator, 3=critical) plus 0=No_threat, 4=Error.
    # 0x314 (BSDSts): 0=Off, 1=Standby, 2=Available, 3=Active, 4=Error — trust the
    # display req only when the feature reports Available/Active so a BSM fault or
    # user-disabled BSM doesn't spuriously block openpilot lane changes.
    # These messages are also physically re-broadcast onto bus 0 by panda forwarding
    # (so the cluster sees them), but pandad records the ORIGINAL src (bus 2), so the
    # CANParser must be attached to bus 2 to receive them.
    bsds_state = int(cp_cam.vl["ADAS_0x314"]["ADAS_BSDSts"])
    bsm_available = bsds_state in (2, 3)
    le_disp = int(cp_cam.vl["ADAS_0x315"]["ADAS_BSD_CID_LeDispReq"])
    ri_disp = int(cp_cam.vl["ADAS_0x315"]["ADAS_BSD_CID_RiDispReq"])
    ret.leftBlindspot = bsm_available and le_disp in (1, 2, 3)
    ret.rightBlindspot = bsm_available and ri_disp in (1, 2, 3)

    # ---- Cruise state (ADAS ACC — ADAS_0x313 + ADAS_0x31C on cam bus) ----
    # Cruise now comes from the ADAS module rather than the VCU basic-CC path. Now that
    # the ICC_0x52A spoof forces ICCACCFuncTyp=2, ADAS enters full ACC mode (not just
    # VCU hold-speed), so its own ADAS_Sts_ACC_ICC and ADAS_AccTrgSpdDisp are the
    # authoritative signals for state + set speed. Both messages originate on bus 2
    # (cam side) — pandad tags them with src=2 even after panda forwards to bus 0, so a
    # CANParser subscribed to bus 0 doesn't see them (see cam parser in
    # get_can_parsers).
    # ADAS_Sts_ACC_ICC enum: 0=ACC_Off, 1=Init, 2=Standby, 3=Active, 4=Override,
    # 5=Standstill_active, 6=Standstill_wait, 7=Deactivation_brake, 8=Deactivation_other,
    # 9=Failure_reversible, 10=Failure_irreversible, 11=Standstill_GoNotification.
    # We treat every "commanding" state (3/4) AND the standstill variants (5/6/11) as
    # engaged — the ACC controller is holding the car in all of them.
    #
    # ADAS_AccTrgSpdDisp (set speed) is 0..254 in the driver-selected unit;
    # 255=no_display. The DBC pairs it with ADAS_DispSpdUnit_ACC but on real cars that
    # bit is hardcoded to 0 (doesn't track the cluster), so trusting it on a car whose
    # ADAS passes the mph cluster number through unchanged silently applies the km/h
    # factor and shows ~0.62x low (20 displayed → 12). ICC_DispVehSpdUnit (read above
    # for vEgoCluster) is the reliable source for the driver's unit, so reuse the
    # icc_to_ms factor here too.
    adas313 = cp_cam.vl["ADAS_0x313"]
    adas31c = cp_cam.vl["ADAS_0x31C"]
    cc_state = int(adas313["ADAS_Sts_ACC_ICC"])
    if self._prev_cc_state in ACC_ENGAGED_STATES and cc_state in (9, 10):
      self._acc_dropout_frames = ACC_DROPOUT_FRAMES
    acc_dropped_out = self._acc_dropout_frames > 0
    self._acc_dropout_frames = max(self._acc_dropout_frames - 1, 0)
    self.adas_acc_func_typ = int(adas31c["ADAS_ACCFuncTyp"])
    cc_disp = adas31c["ADAS_AccTrgSpdDisp"]
    cc_speed = 0.0 if cc_disp >= 255 else cc_disp * icc_to_ms

    # Cars without ACC coded never bring ADAS ACC out of Off; they only have the VCU's
    # basic hold-speed cruise (VCU_0x358 on bus 0, same Off/Init/Standby/Active/Override
    # enum, no standstill). With FiskerBasicCruise it counts too, and panda's
    # fisker_rx_hook accepts either source the same way; without it 0x358 isn't parsed.
    vcu_cc_state, vcu_cc_speed = 0, 0.0
    if self.vcu_basic_cruise:
      vcu358 = cp_pt.vl["VCU_0x358"]
      vcu_cc_state = int(vcu358["VCU_Sts_CC_ICC"])
      vcu_cc_disp = vcu358["VCU_CcTrgSpdDisp"]
      vcu_cc_speed = 0.0 if vcu_cc_disp >= 255 else vcu_cc_disp * icc_to_ms

    # Failure states only count as a fault once they persist (see ACC_FAULT_DEBOUNCE_FRAMES);
    # until then they read like the Deactivation state they follow: not enabled, still
    # available. Not outside a forward gear either: shifting to R takes ACC 2 -> 9 -> 0 -> 10
    # for as long as the car is in R or P (2026-10-28: 3.4 s in R, 47 s parked), and it
    # stays 10 through N and for ~90 ms after reaching D before going Off/Init/Standby.
    # That's ACC being unavailable, not a fault, and reverseGear/wrongGear already cover it
    # if engaged. The count restarts outside D so that tail gets the full debounce too.
    not_forward = ret.gearShifter in (GearShifter.reverse, GearShifter.park, GearShifter.neutral)
    acc_failure = cc_state in (9, 10) or vcu_cc_state in (9, 10)
    if cc_state in ACC_READY_STATES or vcu_cc_state in (2, 3, 4):
      self._acc_ready_seen = True
    on_our_copy = self.adas_acc_func_typ != 0 or self.vcu_basic_cruise
    if acc_failure and not not_forward and not self._acc_ready_seen and on_our_copy:
      self._acc_startup_frames += 1
    acc_starting = not self._acc_ready_seen and self._acc_startup_frames < ACC_STARTUP_GRACE_FRAMES
    self._acc_failure_frames = self._acc_failure_frames + 1 if acc_failure and not not_forward and not acc_starting else 0
    acc_failure_confirmed = self._acc_failure_frames >= ACC_FAULT_DEBOUNCE_FRAMES
    unavailable = (0, 1, 9, 10) if acc_failure_confirmed or not_forward or acc_starting else (0, 1)

    adas_enabled = cc_state in (3, 4, 5, 6, 11)
    adas_available = cc_state not in unavailable
    vcu_enabled = vcu_cc_state in (3, 4)
    vcu_available = vcu_cc_state not in unavailable
    use_vcu = not adas_available and vcu_available

    ret.cruiseState.enabled = adas_enabled or vcu_enabled
    ret.cruiseState.available = adas_available or vcu_available
    # With Autospeed, sunnypilot moves off from the ADAS's standstill states itself (autospeed.py), longitudinal
    # control still active (ADAS_LgtCtrl_Sts 3): on route 0000008e the ADAS went 3 -> 5 -> 11 within 40 ms of
    # stopping, on route 00000096 3 -> 5, then 6 after another 25 s
    ret.cruiseState.standstill = cc_state in (5, 6, 11) and not (self.autospeed and self.autospeed_on)
    ret.cruiseState.speedCluster = vcu_cc_speed if use_vcu else cc_speed
    ret.cruiseState.speed = ret.cruiseState.speedCluster * self.dash_ratio
    self.acc_state = cc_state
    self.steady_frames = self.steady_frames + 1 if self.driving_steadily(ret, int(adas313["ADAS_FACM_Sts"])) else 0
    if self.autospeed:
      self.hydra_121.update(get_new_frames(cp_cam, "ADAS_0x121"))
      # the same requests panda hands the car its own 0x121 back on (fisker_track_emergency)
      for f in get_new_frames(cp_cam, "ADAS_0x118"):
        if (int(f["ADAS_HBAReq"]) != 0 or int(f["ADAS_JerkReq"]) == 1 or int(f["ADAS_BrkPrefillReq"]) == 1 or
            int(f["ADAS_AEB_ActvTyp"]) != 0):
          self._emergency_frames = EMERGENCY_HOLD_FRAMES
      self.hydra_emergency = self._emergency_frames > 0
      self._emergency_frames = max(self._emergency_frames - 1, 0)

    # ---- Buttons (MFSS) ----
    # Edge-detect per signal with a signal-specific "is pressed" predicate so that e.g.
    # MFS_RiBtnSouth short press (used by the car for the ACC follow-distance adjustment)
    # doesn't trigger a MADS button event — only its long press does. See _is_pressed.
    #
    # In the same loop we also update the per-button MADS-arm flag:
    #   * RiBtnEast rising → arm (ACC + MADS when cruise engages)
    #   * RiBtnNorth rising → disarm (ACC only, no MADS)
    #   * RiBtnEast rising while cruise is engaged → reported as the MADS button (lkas) instead
    #     of mainCruise, so it toggles steering: ACC-only (engaged with North) adds steering;
    #     with steering on, sunnypilot turns it off and panda forwards the press to the ADAS as
    #     North, which cancels ACC (fisker_east_to_cancel in the safety mode). The car itself
    #     ignores East while ACC is engaged. Decided once, at the press's start.
    #   * RiBtnEast rising when stopped or crawling (below EAST_SLOW_MAX_SPEED) with ACC not engaged
    #     → also the MADS button, since the car won't engage ACC there: it turns steering on, or off
    #     (e.g. after braking to a stop, which drops ACC but leaves steering on). Turning it off
    #     disarms MADS, so resuming ACC with the roller doesn't bring steering back; turning it on
    #     arms it. ACC still needs East or North once moving.
    # The resulting state is written to the FiskerMadsArmed param so sunnypilot MADS
    # (openpilot/sunnypilot/mads/mads.py:block_unified_engagement_mode) can read it.
    # Writes are gated on actual value changes to keep disk I/O at a handful per drive.
    mfs = cp_pt.vl["MFS_0x514"]
    button_events = []
    for sig, btype in BUTTON_SIGNAL_TO_TYPE.items():
      cur = int(mfs[sig])
      prev = self._prev_button_state[sig]
      pressed_now = _is_pressed(sig, cur)
      pressed_prev = _is_pressed(sig, prev)
      rising = pressed_now and not pressed_prev
      if rising and sig == "MFS_RiBtnEast":
        self._east_slow = not ret.cruiseState.enabled and ret.vEgo < EAST_SLOW_MAX_SPEED
        self._east_toggle = ret.cruiseState.enabled or self._east_slow
      if sig == "MFS_RiBtnEast" and self._east_toggle:
        btype = ButtonType.lkas
      if rising:
        button_events.append(structs.CarState.ButtonEvent(pressed=True, type=btype))
        if sig == "MFS_RiBtnEast" and self._east_slow:
          if self._mads_arm_from_east == self.mads_enabled:
            self._set_mads_arm(not self.mads_enabled)
        elif sig == "MFS_RiBtnEast" and not self._mads_arm_from_east:
          self._set_mads_arm(True)
        elif sig == "MFS_RiBtnNorth" and self.vcu_basic_cruise:
          # without ACC coded, North (then the roller) is the only way to the car's cruise, and the car ignores
          # East: so North brings steering along, as East does on cars with ACC. Pressed while engaged it
          # cancels cruise and steering stays, as before
          if not ret.cruiseState.enabled and not self._mads_arm_from_east:
            self._set_mads_arm(True)
        elif sig == "MFS_RiBtnNorth" and self._mads_arm_from_east:
          self._set_mads_arm(False)
      elif not pressed_now and pressed_prev:
        button_events.append(structs.CarState.ButtonEvent(pressed=False, type=btype))
        if sig == "MFS_RiBtnEast":
          self._east_toggle = False
          self._east_slow = False
      self._prev_button_state[sig] = cur

    # Autospeed: a short press of South is sunnypilot's following distance (personality), reported once the press
    # ends without turning long. The panda then keeps it from the car's ACC gap (fisker_hold_south).
    if self.autospeed and self.autospeed_on:
      south = int(mfs["MFS_RiBtnSouth"])
      if south == 1 and self._south_prev == 0:
        self._south_short = True
      elif south not in (0, 1):
        self._south_short = False
      elif south == 0 and self._south_prev != 0 and self._south_short:
        self._south_short = False
        button_events += [structs.CarState.ButtonEvent(pressed=True, type=ButtonType.gapAdjustCruise),
                          structs.CarState.ButtonEvent(pressed=False, type=ButtonType.gapAdjustCruise)]
      self._south_prev = south
    ret.buttonEvents = button_events

    # Right roller press: the car resumes ACC at its last set speed, or the panda cancels it (fisker_roll_resume). Like
    # North, it disarms MADS when steering is off, so a lingering East arm doesn't bring steering in with it.
    roll_press = int(mfs["MFS_RiRollPress"]) != 0
    if roll_press and not self._roll_press_prev and not ret.cruiseState.enabled and not self.mads_enabled:
      if self._mads_arm_from_east:
        self._set_mads_arm(False)
    self._roll_press_prev = roll_press

    # Reset MADS arming when ACC transitions to Off (state 0). Guarantees each cruise
    # session begins in the safer "ACC-only until the user explicitly presses East"
    # state. Watching the edge (prev != 0 → cur == 0) rather than steady-state so we
    # don't re-write the param every tick while ACC is off.
    if cc_state == 0 and self._prev_cc_state != 0 and self._mads_arm_from_east:
      self._set_mads_arm(False)
    self._prev_cc_state = cc_state

    # ---- Faults ----
    # ADAS_Sts_ACC_ICC 9/10 = Failure_reversible/irreversible (same enum position as
    # the old VCU_Sts_CC_ICC path — the fault codes carry the same meaning across
    # both authors). Debounced and gear-gated as above.
    ret.accFaulted = acc_failure_confirmed or bool(cp_pt.vl["ESP_0x114"]["ESP_FltIndcn_AEB"])

    # ---- OEM ADAS lateral counters (bus 2, for takeover alignment) --------
    # Snapshot the OEM ADAS's own AliveCounter and SSecOC_Fresh_Byte0 from bus 2. The
    # EPS validates our re-engage frames against its last-accepted counter+1 rule — if
    # we transmit anything else, EPS latches an LKA fault (surfaces as "ADAS error" on
    # cluster and cruise fault in openpilot). Carcontroller reads these values and seeds
    # our tx counters at every engagement transition so hand-off is seamless.
    oem_1d0 = cp_cam.vl["ADAS_0x1D0"]
    oem_1c0 = cp_cam.vl["ADAS_0x1C0"]
    self.oem_1d0_alive = int(oem_1d0["ADAS_1D0_AliveCounter"])
    self.oem_1c0_alive = int(oem_1c0["ADAS_1C0_AliveCounter"])
    fresh0 = int(oem_1d0["ADAS_1D0_SSecOC_Fresh_Byte0"])
    cur_wire = (fresh0 >> 2) & 0x3F
    cur_rflag = fresh0 & 0x3        # low 2 bits of the SecOC reset counter, ON THIS 0x1D0 frame
    self.oem_1d0_secoc_wire_ctr = cur_wire
    # Rebuild the full msg_counter that the EPS validates the MAC against. Only 6 bits are
    # on the wire; the high bits are a per-reset-window wrap count. full = wraps*64 + wire,
    # wraps zeroed when the window restarts and bumped on each 6-bit wire wrap (63 -> 0).
    #
    # The window restart MUST be keyed on this 0x1D0 frame's OWN reset flag (byte0 & 3),
    # NOT on GW_Syn_All's reset counter (0x20). On-vehicle 2026-10-25 the 0x1D0 restart
    # lags the 0x20 reset by ~10 ms: keying on 0x20 zeroed wraps while 0x1D0 was still at
    # a high wire in the old window, then the next frame's wire drop to the new window was
    # miscounted as a wrap (+64). The decoded-from-MAC ground truth showed our delivered
    # counter running exactly OEM+64, so every re-stamped MAC failed and the EPS aborted
    # (abort=8) ~1 s in. The reset flag flips on the exact frame 0x1D0 restarts, so it
    # tracks the window boundary with no skew; the accompanying wire drop is the restart,
    # not a wrap, so it is not counted.
    if self._oem_secoc_rflag_last is None or cur_rflag != self._oem_secoc_rflag_last:
      self._oem_secoc_wraps = 0
    elif cur_wire < self._oem_secoc_wire_last:
      self._oem_secoc_wraps += 1
    self._oem_secoc_wire_last = cur_wire
    self._oem_secoc_rflag_last = cur_rflag
    self.oem_1d0_reset_flag = cur_rflag
    self.oem_1d0_secoc_full_ctr = self._oem_secoc_wraps * 64 + cur_wire

    # ---- EPS lateral status (0x1C2) — snapshot for the spoof --------------
    # EPS publishes this on bus 0 at ~50 Hz. During our MADS engagement we re-emit
    # it on bus 2 with EPS_AdasLatCtrlSts forced to Available (see
    # fiskercan.create_eps_spoof_0x1c2), so the OEM ADAS module can't see that
    # the EPS is actually under our control.
    self.eps_1c2_values = {k: eps_ang[k] for k in EPS_0x1C2_SIGNALS}
    self.eps_1c2_alive = int(eps_ang["EPS_1C2_AliveCounter"])

    # ---- ICC settings frame (0x52A) — snapshot for the spoof --------------
    # ICC broadcasts 0x52A on bus 0 at ~10 Hz. We forward every field into a
    # dict; the carcontroller re-packs it (with ICCACCFuncTyp forced to 2) and
    # emits it on bus 2. Include the reserved-bit signals so a firmware that
    # sets bits 49/55 to something non-zero still round-trips faithfully.
    icc52a = cp_pt.vl["ICC_0x52A"]
    self.icc_52a_values = {k: icc52a[k] for k in ICC_0x52A_SIGNALS}
    self.icc_52a_alive = int(icc52a["ICC_0x52AAliveCounter"])
    self.icc_52a_seen = True

    # ---- ICC_0x35B frames relayed to the ADAS module by carcontroller ----
    self.icc_0x35b_frames = get_new_frames(cp_pt, "ICC_0x35B")

    # ---- Next turn on the head unit's guided route, from the ADASIS horizon ----
    self.route_turn.update(get_new_frames(cp_pt, "ICC_0x250"), get_new_frames(cp_pt, "ICC_0x251"),
                           get_new_frames(cp_pt, "ICC_0x361"))
    ret_sp.routeTurn = self.route_turn.next_turn()
    ret_sp.steeringYielded = self.steering_yielded
    ret_sp.autospeed = self.autospeed_state
    ret_sp.autospeedEnabled = self.autospeed and self.autospeed_on
    ret_sp.accDroppedOut = acc_dropped_out

    # ---- SecOC sync (GW_Syn_All 0x20) ----
    # Trip counter = 2 bytes BE, Reset counter = 3 bytes BE, MAC = 3 bytes.
    sync = cp_pt.vl["GW_Syn_All"]
    self.secoc_trip = (int(sync["Syn_TripCntrVal_Byte0_All"]) << 8) | int(sync["Syn_TripCntrVal_Byte1_All"])
    self.secoc_reset = ((int(sync["Syn_RstCntrVal_Byte0_All"]) << 16)
                        | (int(sync["Syn_RstCntrVal_Byte1_All"]) << 8)
                        | int(sync["Syn_RstCntrVal_Byte2_All"]))
    self.secoc_sync_mac = bytes([
      int(sync["Syn_MACInfo_Byte0_All"]),
      int(sync["Syn_MACInfo_Byte1_All"]),
      int(sync["Syn_MACInfo_Byte2_All"]),
    ])
    self.secoc_sync_seen = True

    return ret, ret_sp

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    # All signals — including the gateway-mirrored body/HMI messages — are read
    # from ADASBUS (Bus.pt). No IBUS1 tap required.
    pt_msgs = [
      # ESP / IMU / EPS / ADAS (native ADASBUS)
      ("ESP_0x115", 100),
      ("ESP_0x116", 100),
      ("ESP_0x318", 50),
      ("ESP_0x114", 50),
      ("YRS_0x112", 100),
      ("YRS_0x113", 100),
      ("EPS_0x1C2", 50),
      ("EPS_0x1C4", 50),
      # ADAS module frames originate on bus 2 (cam-side of the splice). Cruise is
      # replaced (openpilot supplies its own via VCU basic CC below); BSM is read from
      # the cam-side parser below because pandad reports the packet's original src bus
      # (2) even after panda forwards it to bus 0 for the cluster.
      # Freqs are the real on-vehicle rates; over-declaring makes the CANParser flag a
      # message stale -> carState.canValid=False -> commIssue. Measured on ADASBUS.
      ("ICC_0x531", 10),
      ("ICC_0x52A", 10),    # ICC settings frame — we spoof this on bus 2 with ICCACCFuncTyp=2
      ("ICC_0x35B", 10),    # ICC SVS/BSD/DOW/APA settings — re-sent on bus 2 with overrides
      # ADASIS horizon from the ICC (route turns, adasis.py). Never checked for timeouts: the
      # head unit can restart while driving, and that mustn't fault openpilot.
      ("ICC_0x250", float('nan')),
      ("ICC_0x251", float('nan')),
      ("ICC_0x361", float('nan')),
      # Hands-on wheel sensor (~5 Hz). Optional: without it the takeover is torque-only, as before.
      ("HOD_LINADAS_A_01", float('nan')),
      ("GW_Syn_All", 2),    # SecOC sync (~3 Hz)
      # Gateway-mirrored body/HMI (also present on ADASBUS)
      ("VCU_0x214", 50),    # gear, accel pedal %, brake
      ("BCM_0x343", 20),    # doors
      ("BCM_0x335", 20),    # blinkers
      ("ACU_0x159", 20),    # driver seatbelt
      ("MFS_0x514", 20),    # MFSS buttons (~20 Hz)
    ]
    if CP_SP.flags & FiskerFlagsSP.VCU_BASIC_CRUISE:
      pt_msgs.append(("VCU_0x358", 10))   # VCU basic cruise state + set speed (cars without ACC coded)
    # ADAS-authored messages live on the cam-side bus (bus 2). Panda forwards them
    # onto bus 0 for the cluster, but pandad tags each packet with the src bus it was
    # originally received on — so a CANParser subscribed to bus 0 doesn't see them.
    cam_msgs = [
      ("ADAS_0x313", 50),   # ADAS ACC state (ADAS_Sts_ACC_ICC) — authoritative cruise state
      ("ADAS_0x314", 50),   # BSDSts + LKA/ELKA state enums
      ("ADAS_0x315", 20),   # BSD_CID_{Le,Ri}DispReq — blind-spot alert
      ("ADAS_0x31C", 20),   # ACC HUD — ADAS_AccTrgSpdDisp + ADAS_DispSpdUnit_ACC (set speed)
      # OEM ADAS's lateral commands on bus 2 — we snapshot the AliveCounters and SecOC
      # wire freshness byte so carcontroller can align its transmitted counters to what
      # the EPS was tracking BEFORE the panda takeover blocked OEM's stream. Rejection on
      # the very first re-engage frame is what surfaces as "ADAS error" on the cluster.
      ("ADAS_0x1C0", 100),  # ADAS_1C0_AliveCounter
      ("ADAS_0x1D0", 100),  # ADAS_1D0_AliveCounter + ADAS_1D0_SSecOC_Fresh_Byte0
    ]
    if CP_SP.flags & FiskerFlagsSP.AUTOSPEED:
      # The Hydra's accel request + counters, and its AEB requests, for Autospeed. No rate check: a missing 0x121
      # only pauses Autospeed (Secoc121Counter.valid), it mustn't be a CAN error.
      cam_msgs.append(("ADAS_0x121", float('nan')))
      cam_msgs.append(("ADAS_0x118", float('nan')))
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_msgs, CANBUS.pt),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_msgs, CANBUS.cam),
    }
