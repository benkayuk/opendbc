#ifndef SAFETY_MODES_FISKER_H
#define SAFETY_MODES_FISKER_H

#include "opendbc/safety/declarations.h"

#define FISKER_CAND_SLOTS      4U       // alive-counter variants kept per wire counter

typedef struct {
  uint8_t data[8];
  uint8_t byte4;     // on-wire counter+reset-flag this candidate was stamped for
  uint8_t alive;     // E2E AliveCounter this candidate was stamped for
  uint32_t rx_ts;    // when captured
  bool ok;           // passed its actuator check at capture (0x1D0: steer_angle_cmd_checks)
  bool used;         // slot holds a candidate
} FiskerCandidate;

// fork: the mode's own state, one per safety copy. The hooks run on both copies (B, then A)
// and every decision must come out the same, so nothing here may be shared between them.
// Too big for the copies' MPU region, so it sits next to it, picked by current_copy.
typedef struct {
  uint32_t icc_settings_tx_last;
  uint32_t icc_0x35b_tx_last;
  bool icc_0x35b_tx_seen;
  uint32_t lat_tx_last;
  FiskerCandidate cand[64][FISKER_CAND_SLOTS];
  uint32_t cand_last_rx;
  bool vcu_basic_cruise;
  int adas_cc_state;
  int vcu_cc_state;
  bool autospeed;
  bool autospeed_on_seen;
  uint32_t autospeed_on_last;  // last "Autospeed switched on" frame (0x614 on bus 1), 10 Hz while it is
  uint32_t emergency_last;  // last Hydra 0x118 with an AEB, pre-fill, brake-jerk or HBA request
  bool emergency_seen;
  FiskerCandidate accel_cand[64][FISKER_CAND_SLOTS];
  int accel_last_fwd;  // raw accel of the last 0x121 to the VCU
  int accel_last_sub;  // raw accel of the last candidate to the VCU
  uint32_t accel_last_sub_ts;
  bool accel_sub_seen;
  bool gear_forward;  // VCU_GearSig D/E/S; assume forward until seen
  bool acc_failing;
  uint32_t acc_fail_start;
  bool acc_fault_hideable;  // last hideable episode is still in its window
  uint32_t acc_fault_hide_last;  // last time a hideable episode was observed
  bool acc_fault_text_hiding;  // latched over one continuous ACC-fault text
  bool bsd_failing;
  uint32_t bsd_fail_start;
  bool bsd_hideable;  // the current/last dropout is transient
  uint32_t bsd_hide_last;  // last time a transient dropout was observed
  bool bsd_text_hiding;  // latched over one continuous BSM/ELKA fault text
  uint8_t icc_lka_setting_sent;  // ICC_LKASetting in our last 0x52A
  uint8_t lka_sts;  // ADAS_LKASts, from ADAS_0x314
  bool east_prev;
  bool east_as_cancel;
  bool east_rx_prev;
  bool east_rx_toggle;  // the current East press is sunnypilot's steering toggle (ACC engaged, or stopped/crawling)
  uint8_t south_held;  // Pressed frames of the current press, while short
  bool south_long;  // the current press has turned long (or invalid)
  uint8_t south_replay;  // Pressed frames left to hand on after a short press
  bool go_tap_seen;
  // windows opened by an event, shut once run out (fisker_close_windows)
  bool icc_settings_active;
  bool lat_tx_active;
  bool cand_armed;
  bool acc_fail_long;
  bool bsd_fail_long;
  uint8_t sweep_row;  // the wire counter whose stale candidates fisker_close_windows empties next
  uint32_t go_tap_start;  // start of the last throttle tap shown to the ADAS (Autospeed moving off)
  uint8_t set_speed;  // ADAS_AccTrgSpdDisp (0x31C), 255 = none
  uint8_t resume_target;  // the set speed to roll to: the speed at the press, in the dash unit
  bool roll_press_prev;
  bool roll_cancel;  // the current press started with ACC engaged
  bool roll_as_north;  // the current press resumes ACC: it reaches the ADAS as North
  bool north_prev;
  bool resume_east_prev;
  uint8_t resume_trigger;  // North/East that started it, while still held
  uint8_t resume;
  uint8_t resume_frames;
  uint8_t resume_clicks;  // clicks left in this round
  uint8_t resume_rounds;
  bool resume_up;
  uint8_t meta_unit_mode;
  uint8_t meta_side;
  uint16_t meta_country;  // ISO 3166-1 numeric; 0 = pass through
  uint8_t dash_unit;  // ICC_DispVehSpdUnit 0=KMH 1=MPH, until seen unknown
  uint8_t dash_speed;  // ICC_DispVehSpd, the speed the dash shows, in dash_unit
} FiskerState;

static FiskerState *fisker_state(void) {
  static FiskerState fisker_states[2];
  return &fisker_states[(current_copy == &safety_b) ? 1 : 0];
}

#define FK (*fisker_state())

// Fisker Ocean — angle steering control, AUTOSAR "Short SecOC" on the
// actuator commands. Panda enforces signal-level bounds and rate limits; it does
// NOT validate the SecOC MAC (the car gateway does that, and the key lives in
// userspace). Panda validates counters + frequency + actuator limits.
//
// Buses: ADASBUS = bus 0.
//   TX  0x1D0  ADAS_LatCtrl_SteerAnReq    steering angle (SecOC)
//   TX  0x1C0  ADAS_LatCtrl activation    plain E2E, lateral activation/status
//   TX  0x52A  ICC settings spoof         bus 2 (to ADAS); plain E2E — see below
//   TX  0x5D0  0x1D0 candidates           bus 1, buffered for fisker_fwd_modify, never sent
//   TX  0x521  0x121 candidates           bus 1, Autospeed only (see below), never sent
//   RX  0x115  wheel speeds -> safety.vehicle_moving
//   RX  0x318  vehicle speed + brake pedal
//   RX  0x1C2  EPS steering angle
//   RX  0x1C4  EPS driver torque
//   RX  0x313  ADAS ACC state (cruise engaged) — cam-side (bus 2)


// ICC_0x52A (ICC feature settings, 200 ms): openpilot reads the ICC's frame on bus 0 and
// re-sends it to the ADAS module on bus 2 with byte 4 overridden to enable ACC, keeping
// the ICC's own AliveCounter. The ICC's original is blocked bus 0 -> bus 2 only while
// openpilot's copies are flowing; if openpilot stops (crash, disabled), forwarding
// resumes so ADAS never actually loses 0x52A — just the "ACC enabled" overrides.
// 500 ms = 2.5 missed 200 ms cycles.
#define FISKER_ICC_RELAY_TIMEOUT_US 500000U

// The relay, candidate, hide and Autospeed windows: an event opens one, and it's open while its flag is set and its
// last event is under timeout_us old. Judged by the timestamp alone, the 32-bit microsecond timer, which wraps every
// 71.6 min, would reopen it for timeout_us at every wrap (blocking the OEM's 0x1C0/0x1D0 or 0x52A, reviving stale
// candidates, or hiding a real fault), so fisker_close_windows shuts the flag of every window that has run out. It
// runs on each wheel-speed frame (0x115, 100 Hz) rather than in every hook: checking every window at the top of each
// hook made the panda about twice as slow per candidate (6a8a726d, undone in 63e71ca4). Both safety copies run it at
// the same safety_ts. (After Iguins' dbc136be.)
static void fisker_window_close(bool *open, uint32_t last, uint32_t timeout_us) {
  if (*open && (safety_get_ts_elapsed(safety_ts, last) >= timeout_us)) {
    *open = false;
  }
}

static bool fisker_window_open(bool open, uint32_t last, uint32_t timeout_us) {
  return open && (safety_get_ts_elapsed(safety_ts, last) < timeout_us);
}

static bool fisker_icc_relay_active(void) {
  return fisker_window_open(FK.icc_settings_active, FK.icc_settings_tx_last, FISKER_ICC_RELAY_TIMEOUT_US);
}

// ICC_0x35B (SVS view requests + BSD/DOW/APA/park-assist settings, ~5 Hz): openpilot re-sends
// the ICC's frame on bus 2 with ICC_0x35B_OVERRIDES applied. Same time-based relay as 0x52A,
// but seeded idle: this relay is optional (only runs when overrides are configured), so the
// OEM's own 0x35B flows through until openpilot actually starts emitting its copies.

static bool fisker_icc_0x35b_relay_active(void) {
  // Only block the OEM's 0x35B once openpilot has actually started sending its own copies
  // (seen flag), and only within the timeout since the last one. Without the seen gate a
  // zero-seeded timestamp would read as "recent" right after init and wrongly block.
  return fisker_window_open(FK.icc_0x35b_tx_seen, FK.icc_0x35b_tx_last, FISKER_ICC_RELAY_TIMEOUT_US);
}

// (EPS_0x1C2 spoof panda plumbing was removed again after on-vehicle testing showed
// the spoofed byte-6 override doesn't quiet the OEM ADAS "LKA not available" alerts
// in MADS/Both — probably because ADAS cross-references other EPS signals we don't
// touch (0x1C4 torque, 0x475 mode). The Python-side helper + E2E data_id are kept
// as-is in fiskercan.py for easy revival once we have reason to try again with a
// multi-signal spoof. See the commented block at the spoof call site in carcontroller.py.)

// Lateral TX relay: while openpilot is injecting 0x1D0/0x1C0, panda blocks OEM's own
// 0x1D0/0x1C0 from reaching the EPS (bus 2 → bus 0) so the EPS is fed from exactly one
// source. The timestamp is refreshed on every injected frame, so the relay stays active
// as long as we TX at 100 Hz (plus the short post-disengage fade). TIMEOUT sets how long
// after our LAST frame the OEM stream resumes to the EPS — i.e. the disengage handoff
// gap. It was 500 ms, which left the EPS unfed for up to ~500 ms after the fade ended
// (OEM blocked the whole time) and could fault it on the gap. 60 ms = 6 control ticks:
// long enough to ride out normal TX jitter during engagement (we never miss 6 ticks in
// a row on the CAN-locked 100 Hz loop), short enough that OEM resumes almost immediately
// after we stop — our counter is OEM's exact continuation, so OEM picks up at our_last+N
// for a tiny N, never a backward/duplicate value (on-vehicle 2026-10-19 user request).
#define FISKER_LAT_RELAY_TIMEOUT_US 60000U

static bool fisker_lat_relay_active(void) {
  return fisker_window_open(FK.lat_tx_active, FK.lat_tx_last, FISKER_LAT_RELAY_TIMEOUT_US);
}

// ---- 0x1D0 candidate substitution (race-free SecOC handover) --------------------
// The SecOC MAC lives in userspace, so panda can't re-stamp 0x1D0. But the SecOC
// counter/MAC collision at the OEM→openpilot handover is a hard race in Python
// (our first frame vs OEM's identical next frame). We fix it entirely in panda WITHOUT
// crypto: openpilot ships a small WINDOW of fully-stamped 0x1D0 payloads each tick as
// 0x5D0 on the unused bus 1 (the "candidate pool"). Panda buffers them keyed by the
// on-wire counter+reset-flag (byte 4). Then, instead of forwarding OEM's own bus-2
// 0x1D0 to the EPS, panda SUBSTITUTES our candidate that matches OEM's current byte 4
// (fisker_fwd_modify). Result: the EPS receives exactly one valid frame per OEM frame,
// on OEM's own counter, carrying our angle — so there is no duplicate/backward value at
// engage OR disengage, regardless of timing (proven in sim 2026-10-19). If no matching
// fresh candidate exists we emit nothing that frame (benign 1-frame gap), never a wrong
// counter. "Armed" = we received a candidate recently; stop sending → OEM resumes.
//
// Candidates are matched on byte 4 AND the E2E AliveCounter (byte 1 low nibble). Near the
// end of each GW reset window openpilot pre-stamps the first counters of the NEXT window,
// so the EPS keeps getting frames while the host is still catching up with OEM's counter
// restart. Which alive value those frames need depends on whether OEM's window ends on
// counter 100, 101 or 102, so openpilot sends one variant per possible end and panda keeps
// several per wire counter, emitting only the one whose alive matches OEM's frame.
#define FISKER_LAT_CANDIDATE_ADDR 0x5D0U
#define FISKER_CAND_FRESH_US   60000U   // a buffered candidate is usable this long
#define FISKER_CAND_ARM_US     60000U   // substitution armed while candidates keep arriving



// keyed by wire counter = (byte4 >> 2) & 0x3F, then one slot per alive variant

// E2E AliveCounter, byte 1 low nibble on both 0x1D0 and 0x121
static uint8_t fisker_get_alive(const uint8_t *data) {
  return data[1] & 0x0FU;
}

static bool fisker_cand_fresh(const FiskerCandidate *c) {
  return c->used && (safety_get_ts_elapsed(safety_ts, c->rx_ts) < FISKER_CAND_FRESH_US);
}

// The slot for a new candidate: the one already holding the same byte 4 + alive, else an
// empty or stale one, else the oldest. (fisker_close_windows empties stale slots, so a candidate
// never outlives the timer's wrap.)
static FiskerCandidate *fisker_cand_slot(FiskerCandidate pool[64][FISKER_CAND_SLOTS], uint8_t byte4, uint8_t alive) {
  const uint32_t w = ((uint32_t)byte4 >> 2) & 0x3FU;
  FiskerCandidate *pick = NULL;
  for (uint32_t i = 0U; i < FISKER_CAND_SLOTS; i++) {
    if (pool[w][i].used && (pool[w][i].byte4 == byte4) && (pool[w][i].alive == alive)) {
      pick = &pool[w][i];
      break;
    }
  }
  if (pick == NULL) {
    for (uint32_t i = 0U; i < FISKER_CAND_SLOTS; i++) {
      if (!fisker_cand_fresh(&pool[w][i])) {
        pick = &pool[w][i];
        break;
      }
    }
  }
  if (pick == NULL) {
    pick = &pool[w][0];
    for (uint32_t i = 1U; i < FISKER_CAND_SLOTS; i++) {
      if (safety_get_ts_elapsed(safety_ts, pool[w][i].rx_ts) > safety_get_ts_elapsed(safety_ts, pick->rx_ts)) {
        pick = &pool[w][i];
      }
    }
  }
  return pick;
}

// Buffer one candidate frame in its pool.
static FiskerCandidate *fisker_cand_store(FiskerCandidate pool[64][FISKER_CAND_SLOTS], const CANPacket_t *msg, bool ok) {
  FiskerCandidate *c = fisker_cand_slot(pool, msg->data[4], fisker_get_alive(msg->data));
  for (int i = 0; i < 8; i++) {
    c->data[i] = msg->data[i];
  }
  c->byte4 = msg->data[4];
  c->alive = fisker_get_alive(msg->data);
  c->rx_ts = safety_ts;
  c->ok = ok;
  c->used = true;
  return c;
}

// The fresh candidate stamped for exactly this OEM frame: the FULL byte 4 (wire counter AND
// reset flag), so a candidate from the wrong GW-reset window is never emitted, and the alive
// counter, so the receiver's E2E sequence continues OEM's. NULL if there is none.
static const FiskerCandidate *fisker_cand_find(FiskerCandidate pool[64][FISKER_CAND_SLOTS], const CANPacket_t *oem) {
  const uint32_t w = ((uint32_t)oem->data[4] >> 2) & 0x3FU;
  const FiskerCandidate *c = NULL;
  for (uint32_t i = 0U; i < FISKER_CAND_SLOTS; i++) {
    if (fisker_cand_fresh(&pool[w][i]) && (pool[w][i].byte4 == oem->data[4]) &&
        (pool[w][i].alive == fisker_get_alive(oem->data))) {
      c = &pool[w][i];
      break;
    }
  }
  return c;
}

static bool fisker_cand_armed(void) {
  return fisker_window_open(FK.cand_armed, FK.cand_last_rx, FISKER_CAND_ARM_US);
}

// Steering: raw CAN at 0.0625 deg/LSB, offset -780 deg. Raw 12480 == 0 deg.
#define FISKER_ANGLE_ZERO_CAN 12480
#define FISKER_MAX_ANGLE_CAN 9600   // 600 deg * 16 CAN/deg

// Accel: raw CAN at 0.0004882 m/s^2/LSB, offset -16 m/s^2. raw = (accel + 16) / 0.0004882
#define FISKER_ACCEL_MAX      35846  // +1.5 m/s^2 (CarControllerParams.ACCEL_MAX)
#define FISKER_ACCEL_MIN      25604  // -3.5 m/s^2 (CarControllerParams.ACCEL_MIN)


// Cruise sources. Cars with ACC coded run the ADAS module's full ACC (ADAS_0x313, bus 2);
// cars without it (ACC not coded) only have the VCU's basic hold-speed cruise
// (VCU_0x358, bus 0) — the source jos-technion's original port used. Both share the
// same enum (0=Off 1=Init 2=Standby 3=Active 4=Override 9/10=Failure; ADAS adds the
// standstill states 5/6/11). The VCU one only engages with FISKER_PARAM_SP_VCU_BASIC_CRUISE
// (the FiskerBasicCruise toggle); without it 0x358 isn't even an rx check.

static bool fisker_cc_engaged(int cc_state, bool adas) {
  bool engaged = (cc_state == 3) || (cc_state == 4);
  if (adas) {
    engaged = engaged || (cc_state == 5) || (cc_state == 6) || (cc_state == 11);
  }
  return engaged;
}

static void fisker_update_cruise(void) {
  bool engaged = fisker_cc_engaged(FK.adas_cc_state, true);
  if (FK.vcu_basic_cruise) {
    engaged = engaged || fisker_cc_engaged(FK.vcu_cc_state, false);
  }
  pcm_cruise_check(engaged);
}

// ---- Autospeed: sunnypilot's acceleration in place of the car's own ACC request (0x121, bus 2 -> VCU) ----
// With FISKER_FLAG_AUTOSPEED (the FiskerAutospeed toggle) sunnypilot does the longitudinal control (openpilot
// 1.0's Autospeed planner), but the car's own ACC (the "Hydra") keeps running underneath: it still sends its
// 0x117/0x118 status and AEB frames and its own 0x121, so the VCU and ESP only ever hear one sender. The
// Hydra's ACC brakes and accelerates through 0x121 alone (route 00000015). Like steering, openpilot ships a
// window of fully-stamped 0x121 payloads as 0x521 on bus 1 (buffered, never sent), and fisker_fwd_modify
// swaps the one matching the Hydra's counters in for the Hydra's own frame on its way to the VCU, only when
// ALL of these hold:
//  * ACC Active (ADAS_Sts_ACC_ICC 3, not Override) or holding at a standstill (5, 6 or 11), and controls allowed. There
//    the ADAS holds the car and needs the driver to move off, but still reports longitudinal control
//    active to the VCU (ADAS_LgtCtrl_Sts 3; route 00000028 seg 8), so Autospeed moves off itself
//  * both frames ADAS_LgtCtrl_AccelVld Valid
//  * the Hydra has not asked for AEB, brake pre-fill, a brake jerk or HBA on 0x118 in the last second:
//    in an emergency the car's own request always goes through
//  * the Hydra is not braking hard (below -1.5 m/s^2) and more than 0.3 m/s^2 harder than the candidate:
//    Autospeed never brakes less than the car's own ACC when it brakes hard. On route 0000008d (Dec 21)
//    the Hydra asked -3.5 for a nearly stopped car while Autospeed was still at -2.7, and the ACC switched
//    itself off (3 -> 8 -> 10 -> 2) with the car 35 m behind it
//  * the candidate is within FISKER_ACCEL_MIN..FISKER_ACCEL_MAX (-3.5..+1.5 m/s^2)
//  * it is at most 0.1 m/s^2 (10 m/s^3) away from the last value forwarded, or from the last
//    candidate forwarded within 250 ms, so a missed frame resumes where it left off
// Otherwise the Hydra's own frame goes through untouched, as it does with the toggle off.
#define FISKER_ACCEL_CANDIDATE_ADDR  0x521U
#define FISKER_ACCEL_STEP            205      //  0.1 m/s^2 per 10 ms frame
#define FISKER_ACCEL_RESUME_US       250000U
#define FISKER_EMERGENCY_HOLD_US     1000000U
#define FISKER_ACCEL_HARD_BRAKE      29701    // -1.5 m/s^2
#define FISKER_ACCEL_BRAKE_MARGIN    615      //  0.3 m/s^2
#define FISKER_ACC_STATE_ACTIVE      3
#define FISKER_ACC_STATE_STANDSTILL  5   // Standstill_active (~5 s after stopping): the ADAS holds, and won't move off itself
#define FISKER_ACC_STATE_WAIT        6   // Standstill_wait: the same hold, 25 s later (route 00000096 seg 23)
#define FISKER_ACC_STATE_GO_PROMPT   11  // Standstill_GoNotification: still holding, asking the driver to move off (route 0000008e)

static int fisker_get_accel(const uint8_t *data) {
  return (data[2] << 8) | data[3];          // ADAS_LgtCtrl_AccelReq 23|16
}

static bool fisker_accel_valid(const uint8_t *data) {
  return ((data[1] >> 4) & 0x03U) == 1U;     // ADAS_LgtCtrl_AccelVld 13|2: 1 = Valid
}

// ADAS_0x118 (Hydra -> ESP): any AEB, brake pre-fill, brake jerk or hydraulic brake assist request
static void fisker_track_emergency(const CANPacket_t *msg) {
  bool hba = (msg->data[3] & 0x07U) != 0U;               // ADAS_HBAReq 26|3
  bool jerk = (msg->data[4] & 0x03U) == 1U;              // ADAS_JerkReq 33|2
  bool prefill = ((msg->data[4] >> 4) & 0x03U) == 1U;    // ADAS_BrkPrefillReq 37|2
  bool aeb = (msg->data[5] & 0x0FU) != 0U;               // ADAS_AEB_ActvTyp 43|4
  if (hba || jerk || prefill || aeb) {
    FK.emergency_last = safety_ts;
    FK.emergency_seen = true;
  }
}

static bool fisker_emergency_active(void) {
  return fisker_window_open(FK.emergency_seen, FK.emergency_last, FISKER_EMERGENCY_HOLD_US);
}

static bool fisker_accel_step_ok(int accel, int ref) {
  return (accel >= (ref - FISKER_ACCEL_STEP)) && (accel <= (ref + FISKER_ACCEL_STEP));
}

// The ADAS holds the car at a standstill and waits for the driver to move off
static bool fisker_acc_holding(void) {
  return (FK.adas_cc_state == FISKER_ACC_STATE_STANDSTILL) || (FK.adas_cc_state == FISKER_ACC_STATE_WAIT) ||
         (FK.adas_cc_state == FISKER_ACC_STATE_GO_PROMPT);
}

static void fisker_autospeed_modify(CANPacket_t *to_send) {
  uint32_t now = safety_ts;
  int emitted = fisker_get_accel(to_send->data);
  bool acc_on = (FK.adas_cc_state == FISKER_ACC_STATE_ACTIVE) || fisker_acc_holding();
  if (safety.controls_allowed && acc_on &&
      fisker_accel_valid(to_send->data) && !fisker_emergency_active()) {
    const FiskerCandidate *c = fisker_cand_find(FK.accel_cand, to_send);
    if ((c != NULL) && c->ok) {
      int accel = fisker_get_accel(c->data);
      bool hydra_brakes_harder = (emitted < FISKER_ACCEL_HARD_BRAKE) && (emitted < (accel - FISKER_ACCEL_BRAKE_MARGIN));
      bool resume = fisker_window_open(FK.accel_sub_seen, FK.accel_last_sub_ts, FISKER_ACCEL_RESUME_US);
      if (!hydra_brakes_harder &&
          (fisker_accel_step_ok(accel, FK.accel_last_fwd) || (resume && fisker_accel_step_ok(accel, FK.accel_last_sub)))) {
        for (int i = 0; i < 8; i++) {
          to_send->data[i] = c->data[i];
        }
        emitted = accel;
        FK.accel_last_sub = accel;
        FK.accel_last_sub_ts = now;
        FK.accel_sub_seen = true;
      }
    }
  }
  FK.accel_last_fwd = emitted;
}

// ---- ADAS dash warning filter (0x317, bus 2 -> cluster) ----------------------------
// With ACC unlocked by the 0x52A spoof, every ACC switch-off (North, brake, gas) passes
// through ADAS_Sts_ACC_ICC 10 (Failure_irreversible) for 20-40 ms on its way to Standby, and
// ACC sits in 9/10 the whole time the car is out of a forward gear. Each time, the ADAS
// lights the cluster's yellow ADAS fault telltale (ADAS_SysFltWarnReq=1) for ~50 ms and
// shows "ACC fault" (ADAS_IDS_WarnTxtReq=7) with the fault chime, sometimes 5-10 s later
// (2026-10-28, 2026-12-13 drives). None of it is a real fault: ACC is back in Standby straight away.
// fisker_fwd_modify clears just those values on their way to the cluster while the episode
// is "hideable": ACC failed for under FISKER_ACC_FAIL_TRANSIENT_US, or the car is out of a
// forward gear. A failure that persists in D, a critical fault (SysFltWarnReq=2) and every
// other ADAS warning still reach the cluster unchanged. So does a failure the ACC goes into
// straight from engaged (Active, Override, the standstill holds): that is the ACC switching
// itself off, not the blip a switch-off passes through after Deactivation (7/8). (After
// Iguins' 52dca7e8: his route 000000fa went 3 -> 10 -> 7 -> 2 in a curve; Ben's Dec 23
// shutdown went 3 -> 9 -> 0 -> 10. Both times the car's own warning was hidden.)
#define FISKER_ACC_FAIL_TRANSIENT_US  1000000U   // ACC failure longer than this in D is real
#define FISKER_ACC_TELLTALE_HIDE_US   1000000U   // telltale trails the failure by ~50 ms
#define FISKER_ACC_TEXT_HIDE_US      15000000U   // "ACC fault" text can follow up to ~10.1 s later (route 82)
#define FISKER_ACC_FAULT_TEXT         7U         // ADAS_IDS_WarnTxtReq ACC_fault
#define FISKER_ADAS_FAULT_CHIME       3U         // ADAS_ChimeReq Fault_chime
#define FISKER_0x317_DATA_ID          205U       // E2E DataID of ADAS_0x317
// With Autospeed the car stops further back than the ACC would (openpilot's gap), so the ACC goes straight to its
// "press to go" state (ADAS_Sts_ACC_ICC 11) and asks for it the whole stop: text 15 (unnamed in the matrix) with
// the amber warning chime every few seconds (route 00000090, Dec 22). Autospeed moves off itself, so both are hidden.
#define FISKER_GO_PROMPT_TEXT         15U
#define FISKER_GO_PROMPT_CHIME        4U         // ADAS_ChimeReq Warning_light_amber
static bool fisker_autospeed_on(void);

static void fisker_update_acc_fault_filter(bool from_engaged) {
  uint32_t now = safety_ts;
  bool failing = (FK.adas_cc_state == 9) || (FK.adas_cc_state == 10);
  // Like carstate's debounce, the failure clock restarts outside a forward gear so the tail
  // after shifting back to D isn't counted as a persistent failure.
  if ((failing && !FK.acc_failing) || !FK.gear_forward) {
    FK.acc_fail_start = now;
    FK.acc_fail_long = false;
  }
  FK.acc_failing = failing;
  // latched, so the timer's wrap can't make a long failure look transient again; a failure straight
  // from engaged is the ACC switching itself off, real from the start
  if (failing && FK.gear_forward &&
      (from_engaged || (safety_get_ts_elapsed(now, FK.acc_fail_start) >= FISKER_ACC_FAIL_TRANSIENT_US))) {
    FK.acc_fail_long = true;
  }
  bool transient = failing && !FK.acc_fail_long;
  if (!FK.gear_forward || transient) {
    FK.acc_fault_hideable = true;
    FK.acc_fault_hide_last = now;
  } else if (failing) {
    // a real ACC failure: let everything through, including a text we were already hiding
    FK.acc_fault_hideable = false;
    FK.acc_fault_text_hiding = false;
  } else {
  }
}

static bool fisker_acc_fault_hide_active(uint32_t window_us) {
  return fisker_window_open(FK.acc_fault_hideable, FK.acc_fault_hide_last, window_us);
}

static uint8_t fisker_crc8_j1850(uint8_t data_id, const uint8_t *data, int len) {
  uint8_t crc = data_id;
  for (int i = 0; i < 8; i++) {
    crc = ((crc & 0x80U) != 0U) ? (uint8_t)((crc << 1) ^ 0x1DU) : (uint8_t)(crc << 1);
  }
  for (int j = 0; j < len; j++) {
    crc ^= data[j];
    for (int i = 0; i < 8; i++) {
      crc = ((crc & 0x80U) != 0U) ? (uint8_t)((crc << 1) ^ 0x1DU) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

// ---- Blind-spot dropout tracker (ADAS_0x314, bus 2 -> car) ---------------------------------
// A rear corner radar drops out for ~2 s at a time (CMRR_RL DTC "MRR - E2E Validation Error"),
// taking BSD (ADAS_BSDSts 4=Error), DOW (ADAS_DOW_Sts 4=Off_fault) and LCA (ADAS_LCA_Sts 7=Error)
// down with it, several times a minute in D and in P (2026-11-13 routes 09 and 0b). Each time the
// ADAS lights the yellow ADAS fault telltale (ADAS_SysFltWarnReq=1) for the dropout and shows
// "BSM/ELKA system fault" (ADAS_IDS_WarnTxtReq=13) with the fault chime, the text staying up ~3 s
// after it. The dash warning filter below hides those while the dropout is transient (under
// FISKER_BSD_FAIL_TRANSIENT_US). A dropout that persists shows its text and telltale again, and
// ADAS_0x314 itself reaches the car unchanged.
#define FISKER_BSD_FAIL_TRANSIENT_US  20000000U  // a dropout longer than this is real
#define FISKER_BSD_TELLTALE_HIDE_US    1000000U  // the telltale clears with the dropout
#define FISKER_BSD_TEXT_HIDE_US        5000000U  // the text can start after the dropout ends
#define FISKER_BSD_FAULT_TEXT          13U       // ADAS_IDS_WarnTxtReq BSM_ELKA_System_fault

static void fisker_update_bsd_filter(const CANPacket_t *msg) {
  uint32_t now = safety_ts;
  uint8_t lca = (msg->data[3] >> 3) & 0x0FU;  // ADAS_LCA_Sts 30|4
  uint8_t dow = (msg->data[5] >> 3) & 0x07U;  // ADAS_DOW_Sts 45|3
  uint8_t bsd = msg->data[6] & 0x07U;         // ADAS_BSDSts 50|3
  bool failing = (bsd == 4U) || (dow == 4U) || (lca == 7U);
  if (failing && !FK.bsd_failing) {
    FK.bsd_fail_start = now;
    FK.bsd_fail_long = false;
  }
  FK.bsd_failing = failing;
  // latched, so the timer's wrap can't make a long dropout look transient again
  if (failing && (safety_get_ts_elapsed(now, FK.bsd_fail_start) >= FISKER_BSD_FAIL_TRANSIENT_US)) {
    FK.bsd_fail_long = true;
  }
  if (failing && !FK.bsd_fail_long) {
    FK.bsd_hideable = true;
    FK.bsd_hide_last = now;
  } else if (failing) {
    // a real dropout: let its warnings through, including a text we were already hiding
    FK.bsd_hideable = false;
    FK.bsd_text_hiding = false;
  } else {
  }
}

static bool fisker_bsd_hide_active(uint32_t window_us) {
  return fisker_window_open(FK.bsd_hideable, FK.bsd_hide_last, window_us);
}

static void fisker_filter_dash_warnings(CANPacket_t *to_send) {
  uint8_t chime = (to_send->data[2] >> 3) & 0x1FU;   // ADAS_ChimeReq 23|5
  uint8_t text = to_send->data[3] & 0x3FU;           // ADAS_IDS_WarnTxtReq 29|6
  uint8_t telltale = (to_send->data[5] >> 6) & 0x03U;  // ADAS_SysFltWarnReq 47|2
  bool modified = false;

  if (text != FISKER_ACC_FAULT_TEXT) {
    FK.acc_fault_text_hiding = false;
  } else if (fisker_acc_fault_hide_active(FISKER_ACC_TEXT_HIDE_US)) {
    FK.acc_fault_text_hiding = true;
  } else {
  }
  if (text != FISKER_BSD_FAULT_TEXT) {
    FK.bsd_text_hiding = false;
  } else if (fisker_bsd_hide_active(FISKER_BSD_TEXT_HIDE_US)) {
    FK.bsd_text_hiding = true;
  } else {
  }
  if (FK.acc_fault_text_hiding || FK.bsd_text_hiding) {
    to_send->data[3] &= 0xC0U;
    modified = true;
  }
  if ((telltale == 1U) && (fisker_acc_fault_hide_active(FISKER_ACC_TELLTALE_HIDE_US) ||
                           fisker_bsd_hide_active(FISKER_BSD_TELLTALE_HIDE_US))) {
    to_send->data[5] &= 0x3FU;
    modified = true;
  }
  // the fault chime only goes with a warning we hid
  if (modified && (chime == FISKER_ADAS_FAULT_CHIME)) {
    to_send->data[2] &= 0x07U;
  }
  if ((FK.adas_cc_state == 11) && fisker_autospeed_on()) {
    if (text == FISKER_GO_PROMPT_TEXT) {
      to_send->data[3] &= 0xC0U;
      modified = true;
    }
    if (chime == FISKER_GO_PROMPT_CHIME) {
      to_send->data[2] &= 0x07U;
      modified = true;
    }
  }
  if (modified) {
    to_send->data[0] = fisker_crc8_j1850(FISKER_0x317_DATA_ID, &to_send->data[1], 7);
  }
}

// ---- LKA "warning only" telltale filter (0x31A, bus 2 -> cluster) --------------------------
// openpilot's 0x52A copy sets ICC_LKASetting to Warning_only (values.ICC_0x52A_OVERRIDES) so the
// ADAS never steers, only openpilot does. The ADAS then lights the amber LKA telltale
// (ADAS_ELKA_TelltaleReq 2, ELKA_LKA_Fault_Degraded), exactly as when the driver picks Warning only
// on the head unit (2026-11-13 route 00000012). fisker_fwd_modify clears that request while the
// ADAS is getting our copy with Warning_only and its LKA reports no error (ADAS_LKASts 8). A real
// LKA error and every other telltale reach the cluster unchanged.
#define FISKER_LKA_SETTING_WARNING_ONLY  1U
#define FISKER_LKA_STS_ERROR             8U       // ADAS_LKASts LKA_Error
#define FISKER_ELKA_TELLTALE_DEGRADED    2U       // ADAS_ELKA_TelltaleReq ELKA_LKA_Fault_Degraded
#define FISKER_0x31A_DATA_ID             55U      // E2E DataID of ADAS_0x31A
#define FISKER_LKA_SETTING_UNKNOWN       0xFFU

static void fisker_filter_lka_telltale(CANPacket_t *to_send) {
  uint8_t telltale = (to_send->data[7] >> 6) & 0x03U;  // ADAS_ELKA_TelltaleReq 63|2
  if ((telltale == FISKER_ELKA_TELLTALE_DEGRADED) && fisker_icc_relay_active() &&
      (FK.icc_lka_setting_sent == FISKER_LKA_SETTING_WARNING_ONLY) && (FK.lka_sts != FISKER_LKA_STS_ERROR)) {
    to_send->data[7] &= 0x3FU;
    to_send->data[0] = fisker_crc8_j1850(FISKER_0x31A_DATA_ID, &to_send->data[1], 7);
  }
}

// ---- East = "all off" while ACC and steering are engaged (0x514, bus 0 -> ADAS) ----------
// MFS_RiBtnEast engages ACC (and, through sunnypilot, steering) from Standby, but the car
// ignores it while ACC is engaged (route 00000028, 2 Nov 2026). North cancels ACC back to
// Standby. A press of East that starts while cruise is engaged AND sunnypilot's MADS is
// engaged (heartbeat) reaches the ADAS as a North press for as long as it is held, which
// cancels ACC; carstate reports it as the MADS button, so sunnypilot turns steering off.
// With ACC engaged but MADS off, East passes untouched (the car ignores it) and sunnypilot
// adds steering. Decided once per press, at its start.
#define FISKER_0x514_DATA_ID  0xC5U

static bool fisker_east_to_cancel(CANPacket_t *to_send) {
  bool east = ((to_send->data[4] >> 4) & 0x03U) != 0U;   // MFS_RiBtnEast 37|2
  if (east && !FK.east_prev) {
    FK.east_as_cancel = safety.cruise_engaged_prev && safety.heartbeat_engaged_mads;
  } else if (!east) {
    FK.east_as_cancel = false;
  } else {
  }
  FK.east_prev = east;
  if (FK.east_as_cancel) {
    to_send->data[4] &= 0xCFU;                                            // East released
    to_send->data[3] = (uint8_t)((to_send->data[3] & 0x9FU) | 0x20U);     // MFS_RiBtnNorth 30|2 = 1 (Pressed)
  }
  return FK.east_as_cancel;
}

// ---- South: the long press is sunnypilot's steering toggle, not the car's (0x514) ----------
// A short press of MFS_RiBtnSouth is the ADAS's follow-distance (time gap) button; it steps
// the gap ~100 ms into the press (route 00000028, 2 Nov 2026). A long press is sunnypilot's
// MADS toggle, but it starts as a short press, so it changed the gap as well. The ADAS now
// sees South only once the press has ended without turning long: the same number of
// Pressed frames, replayed right after release. A long press never reaches the ADAS. The
// gap still changes on a short press, just after release instead of during it. With Autospeed switched on the
// short press is sunnypilot's following distance instead (carstate), and never reaches the ADAS either.
#define FISKER_SOUTH_MAX_FRAMES  10U   // replay cap (0x514 is 20 Hz; a tap is 1-3 frames)

#define FISKER_AUTOSPEED_ON_ADDR  0x614U
#define FISKER_AUTOSPEED_ON_US    500000U

// Autospeed switched on (FiskerAutospeed, live): the carcontroller says so at 10 Hz
static bool fisker_autospeed_on(void) {
  return FK.autospeed && fisker_window_open(FK.autospeed_on_seen, FK.autospeed_on_last, FISKER_AUTOSPEED_ON_US);
}

// ---- Autospeed move-off tap (VCU_0x214, bus 0 -> ADAS only) ----
// After a few seconds stopped the ADAS sits in its go prompt (11) or standstill wait (5) and only
// leaves it when the driver taps the throttle. When Autospeed moves off by itself from there the
// ACC, still waiting, drops out at ~12 mph (route 00000090, Dec 22: 11 -> 5 -> 10 -> 3 -> 7 -> 2).
// So when Autospeed's own request turns to pulling away (a fresh swapped-in 0x121 above
// FISKER_GO_TAP_ACCEL) in either state, the ADAS's copy of 0x214 shows a short, light tap
// (4.8 % for 150 ms; real taps of 4.4 % took 11 -> 3 in ~100 ms, route 0000008e seg 20). The ADAS
// reads the pedal from VCU_0x1BA (VCU_DrvrAPSPerc + VCU_DrvrAPSGrdt): a tap shown on 0x214 alone
// did nothing (route 00000092, Dec 22: 9 taps, ACC stayed 11), so both carry it, and 0x1BA also
// shows the rising-pedal gradient of a real tap for its first 50 ms. Never with the brake pressed or
// out of a forward gear, at most once a second, and a real pedal press above it passes unchanged.
// The VCU never sees this: only the copies forwarded to the ADAS change (E2E DataIDs 18 and 0x75;
// the SecOC bytes of 0x214 on this bus are zero, 0x1BA has none).
#define FISKER_GO_TAP_ACCEL     33183    // +0.2 m/s^2 (Autospeed holds at -0.4 while stopped)
#define FISKER_GO_TAP_APS       12U      // 4.8 % at 0.4 %/bit
#define FISKER_GO_TAP_US        150000U
#define FISKER_GO_TAP_GAP_US    1000000U
#define FISKER_GO_TAP_FRESH_US  50000U
#define FISKER_0x214_DATA_ID    18U
#define FISKER_0x1BA_DATA_ID    0x75U
#define FISKER_GO_TAP_GRDT      4U       // VCU_DrvrAPSGrdt while the tap rises (Ben's: 1..7)
#define FISKER_GO_TAP_RISE_US   50000U

// Starts a tap when due; true while one runs
static bool fisker_go_tap_active(void) {
  uint32_t now = safety_ts;
  bool pulling = FK.accel_sub_seen && (safety_get_ts_elapsed(now, FK.accel_last_sub_ts) < FISKER_GO_TAP_FRESH_US) &&
                 (FK.accel_last_sub > FISKER_GO_TAP_ACCEL);
  bool in_tap = fisker_window_open(FK.go_tap_seen, FK.go_tap_start, FISKER_GO_TAP_US);
  bool may_start = !fisker_window_open(FK.go_tap_seen, FK.go_tap_start, FISKER_GO_TAP_GAP_US);
  bool ok = fisker_autospeed_on() && safety.controls_allowed && !safety.brake_pressed && FK.gear_forward;
  if (ok && may_start && fisker_acc_holding() && pulling) {
    FK.go_tap_start = now;
    FK.go_tap_seen = true;
    in_tap = true;
  }
  return ok && in_tap;
}

static void fisker_go_tap(CANPacket_t *to_send) {
  const uint8_t tap_gradient = FISKER_GO_TAP_GRDT;
  if (fisker_go_tap_active()) {
    if (to_send->addr == 0x214U) {
      if (to_send->data[6] < FISKER_GO_TAP_APS) {
        to_send->data[6] = FISKER_GO_TAP_APS;   // VCU_APSPerc 55|8
        to_send->data[0] = fisker_crc8_j1850(FISKER_0x214_DATA_ID, &to_send->data[1], 7);
      }
    } else if (to_send->data[2] < FISKER_GO_TAP_APS) {
      to_send->data[2] = FISKER_GO_TAP_APS;   // VCU_DrvrAPSPerc 16|8
      bool rising = safety_get_ts_elapsed(safety_ts, FK.go_tap_start) < FISKER_GO_TAP_RISE_US;
      if (rising && (to_send->data[7] < tap_gradient)) {
        to_send->data[7] = tap_gradient;   // VCU_DrvrAPSGrdt 56|8
      }
      to_send->data[0] = fisker_crc8_j1850(FISKER_0x1BA_DATA_ID, &to_send->data[1], 7);
    } else {
    }
  }
}

static bool fisker_hold_south(CANPacket_t *to_send) {
  uint8_t south = to_send->data[4] & 0x03U;                // MFS_RiBtnSouth 33|2
  bool modified = false;
  if (south != 0U) {
    FK.south_replay = 0U;
    if ((south == 1U) && !FK.south_long) {
      if (FK.south_held < FISKER_SOUTH_MAX_FRAMES) {
        FK.south_held++;
      }
    } else {
      FK.south_long = true;
    }
    to_send->data[4] &= 0xFCU;
    modified = true;
  } else {
    if (!FK.south_long && (FK.south_held > 0U) && !fisker_autospeed_on()) {
      FK.south_replay = FK.south_held;
    }
    FK.south_held = 0U;
    FK.south_long = false;
    if (FK.south_replay > 0U) {
      FK.south_replay--;
      to_send->data[4] |= 0x01U;
      modified = true;
    }
  }
  return modified;
}

// ---- North/East at the current speed; right roller press cancels (0x514, bus 0 -> ADAS)
// Engaging ACC never sets the car's speed: North and East bring back the last set speed (route
// 0000008a: engaged at ~29 mph, set 21 mph), and so does the car's own roller press. When North or
// East engages ACC (pressed with ACC not engaged, at FISKER_RESUME_MIN_SPEED or more, off the brake),
// the press reaches the ADAS as it is, and once ACC is engaged and the button is let go the panda
// adds roller clicks (one roller step is one unit of the set speed, ~0.1 s to take; route 0000008a)
// until the set speed matches the speed the dash showed at the press. Braking, ACC
// dropping or any other right-side button ends it at once, and it gives up if ACC hasn't engaged
// FISKER_RESUME_ENGAGE_FRAMES after the button is let go. The car does nothing with the roller press
// itself (17 presses in standby on routes 0000008b/8c, 17 Dec 2026), so one that starts with ACC not
// engaged, at FISKER_RESUME_MIN_SPEED or more, off the brake and with no other right-side button,
// reaches the ADAS as North for as long as it is held, which engages ACC at its last set speed (no
// clicks to the current speed). A press that starts with ACC engaged reaches the ADAS as North too,
// which cancels ACC (steering, like after braking, stays).
#define FISKER_EAST_SLOW_MAX_SPEED    (10.0f * KPH_TO_MS)   // East = steering toggle below this, ACC off
#define FISKER_RESUME_MIN_SPEED       (12.0f * KPH_TO_MS)   // the ADAS refuses ACC below ~10 km/h
#define FISKER_RESUME_ENGAGE_FRAMES   20U                   // 1 s after the button is let go for ACC to engage (0x514 is 20 Hz)
#define FISKER_RESUME_SETTLE_FRAMES   4U                    // after engaging and after the clicks, for the set speed to catch up
#define FISKER_RESUME_MAX_ROUNDS      2U                    // clicks, then one correction for a missed one
#define FISKER_RESUME_MAX_CLICKS      80U
#define FISKER_RESUME_IDLE    0U
#define FISKER_RESUME_ENGAGE  1U
#define FISKER_RESUME_CLICK   2U
#define FISKER_RESUME_SETTLE  3U
#define FISKER_TRIGGER_NONE   0U
#define FISKER_UNIT_UNKNOWN 0xFFU
#define FISKER_TRIGGER_NORTH  1U
#define FISKER_TRIGGER_EAST   2U

static void fisker_track_set_speed(const CANPacket_t *to_send) {
  FK.set_speed = to_send->data[2];     // ADAS_AccTrgSpdDisp 23|8, in the dash unit
}

// the speed the dash shows now (ICC_DispVehSpd), in its unit; 0 until 0x531 has been seen. Not ESP_VehSpd: the dash
// reads ~6% above it (route 00000028: 44 mph on the dash at 41.4 by ESP), and the car's ACC holds the dash number,
// so rolling to ESP_VehSpd set 125 when the dash showed 130
static uint8_t fisker_speed_in_dash_unit(void) {
  return (uint8_t)safety_min_int(FK.dash_speed, 254);
}

static void fisker_resume_start_round(void) {
  if ((FK.set_speed == 0U) || (FK.set_speed == 255U) || (FK.set_speed == FK.resume_target) ||
      (FK.resume_rounds >= FISKER_RESUME_MAX_ROUNDS)) {
    FK.resume = FISKER_RESUME_IDLE;
  } else {
    FK.resume_up = FK.set_speed < FK.resume_target;
    uint8_t n = FK.resume_up ? (FK.resume_target - FK.set_speed) : (FK.set_speed - FK.resume_target);
    FK.resume_clicks = safety_min_int(n, FISKER_RESUME_MAX_CLICKS);
    FK.resume_rounds++;
    FK.resume = FISKER_RESUME_CLICK;
  }
  FK.resume_frames = 0U;
}

static bool fisker_roll_resume(CANPacket_t *to_send) {
  bool press = ((to_send->data[5] >> 6) & 0x03U) != 0U;                  // MFS_RiRollPress 47|2
  bool north = ((to_send->data[3] >> 5) & 0x03U) != 0U;                  // MFS_RiBtnNorth 30|2
  bool east = ((to_send->data[4] >> 4) & 0x03U) != 0U;                   // MFS_RiBtnEast 37|2
  bool rest = ((to_send->data[4] & 0x0FU) != 0U) ||                      // RiBtnWest/South
              ((to_send->data[5] & 0x3FU) != 0U);                        // RiRollUp/RiRollDwn
  bool rising = press && !FK.roll_press_prev;
  bool north_rising = north && !FK.north_prev;
  bool east_rising = east && !FK.resume_east_prev;
  FK.roll_press_prev = press;
  FK.north_prev = north;
  FK.resume_east_prev = east;
  if (((FK.resume_trigger == FISKER_TRIGGER_NORTH) && !north) || ((FK.resume_trigger == FISKER_TRIGGER_EAST) && !east)) {
    FK.resume_trigger = FISKER_TRIGGER_NONE;
  }
  bool other = rest || press || (north && (FK.resume_trigger != FISKER_TRIGGER_NORTH)) ||
               (east && (FK.resume_trigger != FISKER_TRIGGER_EAST));
  bool modified = false;

  if (rising) {
    FK.roll_cancel = safety.cruise_engaged_prev && (FK.resume == FISKER_RESUME_IDLE);
    FK.roll_as_north = !safety.cruise_engaged_prev && (FK.resume == FISKER_RESUME_IDLE) && !safety.brake_pressed &&
                       !rest && !north && !east && (safety.vehicle_speed.min >= ROUND(FISKER_RESUME_MIN_SPEED * VEHICLE_SPEED_FACTOR));
  } else if (!press) {
    FK.roll_cancel = false;
    FK.roll_as_north = false;
  } else {
  }
  if (FK.roll_as_north) {
    to_send->data[5] &= 0x3FU;                                            // MFS_RiRollPress released
    to_send->data[3] = (uint8_t)((to_send->data[3] & 0x9FU) | 0x20U);    // MFS_RiBtnNorth = 1 (Pressed)
    modified = true;
  } else if (FK.roll_cancel) {
    to_send->data[3] = (uint8_t)((to_send->data[3] & 0x9FU) | 0x20U);    // MFS_RiBtnNorth = 1 (Pressed)
    modified = true;
  } else {
    if (FK.resume != FISKER_RESUME_IDLE) {
      bool engaging = FK.resume == FISKER_RESUME_ENGAGE;
      if (safety.brake_pressed || other || (!engaging && !safety.cruise_engaged_prev)) {
        FK.resume = FISKER_RESUME_IDLE;
        FK.resume_trigger = FISKER_TRIGGER_NONE;
      }
    } else if ((north_rising != east_rising) && !safety.cruise_engaged_prev && !safety.brake_pressed && !rest && !press &&
               (safety.vehicle_speed.min >= ROUND(FISKER_RESUME_MIN_SPEED * VEHICLE_SPEED_FACTOR)) &&
               (fisker_speed_in_dash_unit() != 0U)) {
      FK.resume_target = fisker_speed_in_dash_unit();
      FK.resume_trigger = north_rising ? FISKER_TRIGGER_NORTH : FISKER_TRIGGER_EAST;
      FK.resume = FISKER_RESUME_ENGAGE;
      FK.resume_frames = 0U;
      FK.resume_rounds = 0U;
    } else {
    }

    if (FK.resume == FISKER_RESUME_ENGAGE) {
      // the button itself goes to the ADAS untouched; wait for ACC, giving up once it's let go
      if (safety.cruise_engaged_prev) {
        FK.resume = FISKER_RESUME_SETTLE;   // let the set speed it engaged at come through first
        FK.resume_frames = 0U;
      } else if (FK.resume_trigger != FISKER_TRIGGER_NONE) {
        FK.resume_frames = 0U;
      } else if (FK.resume_frames >= FISKER_RESUME_ENGAGE_FRAMES) {
        FK.resume = FISKER_RESUME_IDLE;
      } else {
        FK.resume_frames++;
      }
    } else if (FK.resume == FISKER_RESUME_CLICK) {
      // a click is one frame with the roller moved one step, then one at rest
      if (FK.resume_frames == 0U) {
        to_send->data[5] = (uint8_t)((to_send->data[5] & 0xC0U) | (FK.resume_up ? 0x01U : 0x08U));
        modified = true;
        FK.resume_clicks--;
      } else if (FK.resume_clicks == 0U) {
        FK.resume = FISKER_RESUME_SETTLE;
        FK.resume_frames = 0U;
      } else {
      }
      if (FK.resume == FISKER_RESUME_CLICK) {
        FK.resume_frames ^= 1U;
      }
    } else if (FK.resume == FISKER_RESUME_SETTLE) {
      if (FK.resume_trigger == FISKER_TRIGGER_NONE) {   // no clicks while North/East is still held
        FK.resume_frames++;
      }
      if (FK.resume_frames >= FISKER_RESUME_SETTLE_FRAMES) {
        fisker_resume_start_round();
      }
    } else {
    }
  }
  return modified;
}

static void fisker_fixup_mfs(CANPacket_t *to_send) {
  bool modified = fisker_roll_resume(to_send);
  modified = fisker_east_to_cancel(to_send) || modified;
  modified = fisker_hold_south(to_send) || modified;
  if (modified) {
    to_send->data[0] = fisker_crc8_j1850(FISKER_0x514_DATA_ID, &to_send->data[1], 7);
  }
}

// ---- ADASIS META fix-up (0x362, ICC bus 0 -> ADAS) ---------------------------------------
// The ADAS takes the unit of the speed-limit signs its camera reads from the head unit's map
// metadata, ICC_MetaSpdUnits. On UK cars the ICC sends that message blank (unit km/h, country
// 0, region 0, traffic on the right, map provider N/A; 2026-10-28 drive), so with auto speed on
// a 30 mph sign set ACC to 30 km/h (20 mph on the cluster) and ADAS_SpeedLimitUnit read KPH.
// fisker_fwd_modify rewrites these fields on their way to the ADAS, per the user's settings
// (FiskerSpeedLimitUnit, FiskerTrafficSide, FiskerCountryCode params -> safety_setup.current_safety_param_sp,
// applied at the next safety init). 0x362 has no E2E, so nothing needs re-stamping.
#define FISKER_META_UNIT_FOLLOW_DASH  0U   // ICC_DispVehSpdUnit (0x531), once one has been seen
#define FISKER_META_UNIT_MPH          1U
#define FISKER_META_UNIT_KMH          2U
#define FISKER_META_UNIT_PASSTHROUGH  3U
#define FISKER_META_SIDE_PASSTHROUGH  0U
#define FISKER_META_SIDE_LEFT         1U
#define FISKER_META_SIDE_RIGHT        2U

static void fisker_fixup_adasis_meta(CANPacket_t *to_send) {
  uint8_t unit = FISKER_UNIT_UNKNOWN;
  if (FK.meta_unit_mode == FISKER_META_UNIT_FOLLOW_DASH) {
    unit = FK.dash_unit;
  } else if (FK.meta_unit_mode == FISKER_META_UNIT_MPH) {
    unit = 1U;
  } else if (FK.meta_unit_mode == FISKER_META_UNIT_KMH) {
    unit = 0U;
  } else {
  }
  if (unit == 1U) {
    to_send->data[7] |= 0x10U;                   // ICC_MetaSpdUnits 60|1: 1=mph
  } else if (unit == 0U) {
    to_send->data[7] &= (uint8_t)~0x10U;
  } else {
  }
  if (FK.meta_side == FISKER_META_SIDE_LEFT) {
    to_send->data[4] &= 0x7FU;                   // ICC_MetaDrvSide 39|1: 0=left
  } else if (FK.meta_side == FISKER_META_SIDE_RIGHT) {
    to_send->data[4] |= 0x80U;
  } else {
  }
  if (FK.meta_country != 0U) {               // ICC_MetaCountryCode 1|10: byte 0 bits 1-0, byte 1
    to_send->data[0] = (uint8_t)((to_send->data[0] & 0xFCU) | ((FK.meta_country >> 8) & 0x03U));
    to_send->data[1] = (uint8_t)(FK.meta_country & 0xFFU);
  }
}

// Shut every window that has run out (see fisker_window_close), and empty the stale candidates of one wire counter
// of each pool (all 64 every 0.64 s). Run on each wheel-speed frame (0x115, 100 Hz).
static void fisker_close_windows(void) {
  fisker_window_close(&FK.icc_settings_active, FK.icc_settings_tx_last, FISKER_ICC_RELAY_TIMEOUT_US);
  fisker_window_close(&FK.icc_0x35b_tx_seen, FK.icc_0x35b_tx_last, FISKER_ICC_RELAY_TIMEOUT_US);
  fisker_window_close(&FK.lat_tx_active, FK.lat_tx_last, FISKER_LAT_RELAY_TIMEOUT_US);
  fisker_window_close(&FK.cand_armed, FK.cand_last_rx, FISKER_CAND_ARM_US);
  fisker_window_close(&FK.accel_sub_seen, FK.accel_last_sub_ts, FISKER_ACCEL_RESUME_US);
  fisker_window_close(&FK.emergency_seen, FK.emergency_last, FISKER_EMERGENCY_HOLD_US);
  fisker_window_close(&FK.autospeed_on_seen, FK.autospeed_on_last, FISKER_AUTOSPEED_ON_US);
  fisker_window_close(&FK.go_tap_seen, FK.go_tap_start, FISKER_GO_TAP_GAP_US);
  fisker_window_close(&FK.acc_fault_hideable, FK.acc_fault_hide_last, FISKER_ACC_TEXT_HIDE_US);
  fisker_window_close(&FK.bsd_hideable, FK.bsd_hide_last, FISKER_BSD_TEXT_HIDE_US);
  const uint32_t w = FK.sweep_row;
  for (uint32_t i = 0U; i < FISKER_CAND_SLOTS; i++) {
    if (!fisker_cand_fresh(&FK.cand[w][i])) {
      FK.cand[w][i].used = false;
    }
    if (!fisker_cand_fresh(&FK.accel_cand[w][i])) {
      FK.accel_cand[w][i].used = false;
    }
  }
  FK.sweep_row = (uint8_t)((w + 1U) & 0x3FU);
}

static void fisker_rx_hook(const CANPacket_t *msg) {
  if (msg->bus == 0U) {
    // EPS_0x1C2: measured steering wheel angle (BE 16-bit @ start 23 -> bytes 2,3).
    if (msg->addr == 0x1C2U) {
      int raw = (msg->data[2] << 8) | msg->data[3];
      update_sample(&safety.angle_meas, raw - FISKER_ANGLE_ZERO_CAN);

      // While openpilot is NOT injecting steering (OEM 0x1D0 passing through to the EPS),
      // keep the angle rate-limiter's baseline tracking the measured wheel angle. The
      // generic reset in steer_angle_cmd_checks only fires when controls aren't allowed,
      // but on this port cruise (safety.controls_allowed) stays on through the not-steering
      // window, so without this safety.desired_angle_last freezes at the last commanded value.
      // At re-engage the rate check would then crawl from that stale value and reject
      // every candidate for ~10 frames — the EPS sees the gap and aborts (observed
      // on-vehicle 2026-10-25: engage bursts of dropped frames with controlsAllowed=True
      // and a tiny commanded-vs-measured gap). Syncing to measured whenever we're not
      // armed makes the first re-engage command land within one frame's rate limit.
      if (!fisker_cand_armed()) {
        safety.desired_angle_last = safety_clamp_int(safety.angle_meas.values[0], -FISKER_MAX_ANGLE_CAN, FISKER_MAX_ANGLE_CAN);
      }
    }

    // EPS_0x1C4: driver steering torque magnitude (BE 12-bit @ start 23 -> bytes 2, hi-nibble 3).
    if (msg->addr == 0x1C4U) {
      int torque = (msg->data[2] << 4) | (msg->data[3] >> 4);
      update_sample(&safety.torque_driver, torque);
    }

    // ESP_0x318: vehicle speed (BE 16-bit @ start 47 -> bytes 5,6, 0.1 km/h) + brake pedal.
    if (msg->addr == 0x318U) {
      float speed = ((msg->data[5] << 8) | msg->data[6]) * 0.1f * KPH_TO_MS;
      UPDATE_VEHICLE_SPEED(speed);
      safety.brake_pressed = ((msg->data[1] >> 6) & 0x1U) != 0U;  // ESP_BrkPedlSts @ bit 14
    }

    // ESP_0x115: front-right wheel speed (BE 14-bit @ start 21) -> safety.vehicle_moving.
    if (msg->addr == 0x115U) {
      fisker_close_windows();
      int whl_rf = ((msg->data[1] & 0x3FU) << 8) | msg->data[2];
      safety.vehicle_moving = whl_rf > 0;
    }

    // VCU_0x358: VCU basic cruise state (VCU_Sts_CC_ICC, 4-bit @ start 35 -> data[4]
    // low nibble). The only cruise on cars without ACC coded; only an rx check (so only
    // reaching this hook) with FISKER_PARAM_SP_VCU_BASIC_CRUISE.
    if (msg->addr == 0x358U) {
      FK.vcu_cc_state = msg->data[4] & 0x0FU;
      fisker_update_cruise();
    }

    // MFS_0x514: MFSS steering-wheel buttons. MFS_RiBtnSouth (2-bit @ start 33, big-endian
    // -> byte 4 bits 0,1) is sunnypilot's MADS engage/disengage toggle. Values are
    // 0=No_Pressed, 1=Pressed(short), 2=Long_Press, 3=Reserved. We ONLY treat the long
    // press as the MADS trigger — short press is consumed by the car for the ACC
    // follow-distance adjustment, so firing MADS on it would clash. Openpilot's carstate
    // uses the same long-press-only predicate for the ButtonType.lkas edge, keeping the
    // two sides in lockstep.
    //
    // East is sunnypilot's steering toggle too, mirroring carstate (decided once, at the press's start):
    //  * with ACC engaged, at any speed: ACC-only (engaged with North) adds steering. Without it here,
    //    the panda's lateral latch had already been cleared by the heartbeat while steering was off,
    //    so steering rode on controls_allowed alone; a brake then cancelled ACC, the panda stopped
    //    steering while sunnypilot (steering on brake: Remain Active) kept it, and 2 s later sunnypilot
    //    showed "Controls Mismatch: Lateral" (route 815d9395129ca5d1/0000007d, Dec 24, twice at 60 mph).
    //    A press that turns steering off instead only re-requests a latch that is already set; the
    //    heartbeat clears it once sunnypilot's steering is off
    //  * stopped or crawling with ACC not engaged (carstate EAST_SLOW_MAX_SPEED, 8 km/h: the ADAS
    //    won't engage ACC that slowly; route 0000008d, Dec 21). The limit here is a little higher
    //    than carstate's, so a press near it can't turn steering on in sunnypilot alone.
    if (msg->addr == 0x514U) {
      int rbs = msg->data[4] & 0x03U;
      bool east = ((msg->data[4] >> 4) & 0x03U) != 0U;   // MFS_RiBtnEast 37|2
      if (east && !FK.east_rx_prev) {
        FK.east_rx_toggle = safety.cruise_engaged_prev ||
                            (safety.vehicle_speed.max < ROUND(FISKER_EAST_SLOW_MAX_SPEED * VEHICLE_SPEED_FACTOR));
      } else if (!east) {
        FK.east_rx_toggle = false;
      } else {
      }
      FK.east_rx_prev = east;
      safety.mads_button_press = ((rbs == 2) || FK.east_rx_toggle) ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
    }
  }

  // ADAS_0x313 lives on bus 2 (cam side). We read cruise-engaged state from the
  // ADAS module itself instead of the VCU basic-CC path — now that the ICC_0x52A
  // spoof forces ICCACCFuncTyp=2, ADAS enters full ACC mode and is the authoritative
  // source. ADAS_Sts_ACC_ICC is a 4-bit signal @ start bit 35 (big-endian) → the
  // low nibble of data[4] (byte 4 covers bits 32..39 in Motorola numbering; a 4-bit
  // field with MSB at 35 spans bits 35..32).
  //
  // ADAS_Sts_ACC_ICC enum: 0=ACC_Off, 1=Init, 2=Standby, 3=Active, 4=Override,
  //   5=Standstill_active, 6=Standstill_wait, 7=Deactivation_brake,
  //   8=Deactivation_other, 9=Failure_reversible, 10=Failure_irreversible,
  //   11=Standstill_GoNotification.
  // Treat every state where the ACC controller is commanding the car as engaged:
  // Active(3), Override(4), and the three Standstill_* holds (5, 6, 11).
  //
  // safety.acc_main_on is intentionally NOT set from either cruise state on fisker (the
  // full 2-step-ACC rationale applies to both sources: RiBtnNorth → cc_state 0→2 must not falling-edge MADS, and brake → 3→2
  // must not disengage MADS while steering_mode_on_brake=Remain Active).
  // Its rx check is on bus 2, so it never gets here from another bus.
  if (msg->addr == 0x313U) {
    bool was_engaged = fisker_cc_engaged(FK.adas_cc_state, true);
    FK.adas_cc_state = msg->data[4] & 0x0FU;
    fisker_update_cruise();
    fisker_update_acc_fault_filter(was_engaged);
  }
}


// Steering angle limits (mirror CarControllerParams.ANGLE_LIMITS in values.py). The
// upstream AngleSteeringLimits struct in this openpilot release is minimal — the
// tizi-era fields (max_angle_error, angle_error_min_speed, angle_is_curvature,
// enforce_angle_error, inactive_angle_is_zero) were dropped from the C struct when
// angle-error enforcement moved into the VM-based limits path. Fisker's carcontroller
// still uses the non-VM apply_std_steer_angle_limits, so the 5 fields below are all
// that apply.
static bool fisker_tx_hook(const CANPacket_t *msg) {
  static const AngleSteeringLimits FISKER_STEERING_LIMITS = {
    .max_angle = FISKER_MAX_ANGLE_CAN,  // 600 deg * 16 CAN/deg
    .angle_deg_to_can = 16.0f,     // 1 / 0.0625
    .angle_rate_up_lookup = {
      {0., 5., 25.},
      {2.5, 1.5, 0.2}
    },
    .angle_rate_down_lookup = {
      {0., 5., 25.},
      {5.0, 2.0, 0.3}
    },
  };

  // Only frames in the TX list get here, so each address below is always on its listed bus.
  bool tx = true;

  // Steering angle command (0x1D0). 0x1D0 carries no explicit enable bit, so the
  // steer-active state is derived from (safety.controls_allowed || safety.controls_allowed_lateral) —
  // openpilot only transmits this frame when it intends to steer, and the MADS gate
  // opens the lateral path even without cruise engaged.
  if (msg->addr == 0x1D0U) {
    int raw_angle = (msg->data[2] << 8) | msg->data[3];
    int desired_angle = raw_angle - FISKER_ANGLE_ZERO_CAN;

    if (steer_angle_cmd_checks(desired_angle, safety.controls_allowed || safety.controls_allowed_lateral, FISKER_STEERING_LIMITS)) {
      tx = false;
    }
  }

  // Lateral-control activation (0x1C0). Angle actuation is gated by 0x1D0's checks; also
  // only permit declaring the lateral request ACTIVE while lateral is authorized (either
  // by cruise or by MADS).
  // ADAS_LatCtrl_Req @ 31|2 -> data[3] bits 7..6 (0=Not_active, 1=Angle_request_active).
  if (msg->addr == 0x1C0U) {
    int lat_req = (msg->data[3] >> 6) & 0x03U;
    if ((lat_req != 0) && !(safety.controls_allowed || safety.controls_allowed_lateral)) {
      tx = false;
    }
  }

  // 0x1D0 candidate pool (0x5D0 on bus 1). Each candidate is a fully-stamped 0x1D0
  // payload for the counter in its byte 4. Validate the angle with the SAME limits as a
  // direct 0x1D0 (panda's actuator-rate safety must still hold — the angle reaches the
  // EPS via fisker_fwd_modify, not a normal TX), then buffer it keyed by wire counter.
  // Bus 1 is NOT unused here: it is the mid-range radar's private link, which we only
  // receive. So once buffered, the candidate is REJECTED (tx = false) and never reaches
  // the wire — fisker_fwd_modify is the only consumer. The cost is one rejected-frame
  // echo per candidate in the host's can stream. A candidate whose angle fails the check
  // is buffered with ok=false and will be skipped (gap), never emitted.
  if (msg->addr == FISKER_LAT_CANDIDATE_ADDR) {
    int raw_angle = (msg->data[2] << 8) | msg->data[3];
    int desired_angle = raw_angle - FISKER_ANGLE_ZERO_CAN;
    bool angle_ok = !steer_angle_cmd_checks(desired_angle, safety.controls_allowed || safety.controls_allowed_lateral, FISKER_STEERING_LIMITS);
    const FiskerCandidate *c = fisker_cand_store(FK.cand, msg, angle_ok);
    FK.cand_last_rx = c->rx_ts;
    FK.cand_armed = true;
    // Candidates keep the lateral relay fresh too (they mean "we're steering"), so OEM's
    // 0x1C0 stays blocked bus 2 -> bus 0 while we inject our own 0x1C0.
    FK.lat_tx_last = c->rx_ts;
    FK.lat_tx_active = true;
    tx = false;  // panda-internal: never transmit onto the radar link
  }

  // 0x121 candidate pool for Autospeed (0x521 on bus 1; only in the TX list with the Autospeed
  // flag). Buffered and rejected like 0x5D0; fisker_autospeed_modify does the checks against the
  // Hydra's own frame.
  if (msg->addr == FISKER_ACCEL_CANDIDATE_ADDR) {
    int cand_accel = fisker_get_accel(msg->data);
    bool accel_ok = fisker_accel_valid(msg->data) && (cand_accel >= FISKER_ACCEL_MIN) && (cand_accel <= FISKER_ACCEL_MAX);
    (void)fisker_cand_store(FK.accel_cand, msg, accel_ok);
    tx = false;
  }

  // Autospeed switched on (0x614 on bus 1, only in the TX list with the Autospeed flag): rejected, see fisker_autospeed_on
  if (msg->addr == FISKER_AUTOSPEED_ON_ADDR) {
    FK.autospeed_on_last = safety_ts;
    FK.autospeed_on_seen = true;
    tx = false;
  }

  // ICC settings spoof (0x52A, bus 2): record the TX timestamp so the fwd_hook knows
  // whether the ICC's own 0x52A should still be blocked bus 0 -> bus 2.
  if (msg->addr == 0x52AU) {
    FK.icc_settings_tx_last = safety_ts;
    FK.icc_settings_active = true;
    FK.icc_lka_setting_sent = msg->data[2] & 0x03U;  // ICC_LKASetting 17|2
  }
  // ICC_0x35B settings relay (bus 2): record the TX timestamp so the fwd_hook knows
  // whether the ICC's own 0x35B should still be blocked bus 0 -> bus 2.
  if (msg->addr == 0x35BU) {
    FK.icc_0x35b_tx_last = safety_ts;
    FK.icc_0x35b_tx_seen = true;
  }
  // Lateral activation (0x1C0, bus 0): record the TX timestamp so the fwd_hook keeps
  // blocking OEM 0x1C0 bus 2 → bus 0 across the engaged window and the fade. (0x1D0 is
  // now handled by the candidate pool above, not a direct bus-0 TX.)
  if (msg->addr == 0x1C0U) {
    FK.lat_tx_last = safety_ts;
    FK.lat_tx_active = true;
  }

  return tx;
}

// Substitute OEM's bus-2 0x1D0 with our matching candidate just before it is forwarded to
// the EPS on bus 0. See the candidate-pool comment above. Returns false to DROP the
// forward (benign one-frame gap) when armed but no fresh matching candidate exists.
static bool fisker_fwd_modify(CANPacket_t *to_send) {
  bool emit = true;
  // VCU_0x214 (bus 0 -> ADAS) is read here rather than as an rx check, so the dash filter
  // adds no liveness requirement on it. VCU_GearSig 27|4: 4=D 6=E 7=S.
  if ((to_send->addr == 0x214U) && (to_send->bus == 0U)) {
    uint8_t gear = to_send->data[3] & 0x0FU;
    FK.gear_forward = (gear == 4U) || (gear == 6U) || (gear == 7U);
    fisker_update_acc_fault_filter(false);
    fisker_go_tap(to_send);
  }
  if ((to_send->addr == 0x1BAU) && (to_send->bus == 0U)) {
    fisker_go_tap(to_send);
  }
  if ((to_send->addr == 0x317U) && (to_send->bus == 2U)) {
    fisker_filter_dash_warnings(to_send);
  }
  if ((to_send->addr == 0x314U) && (to_send->bus == 2U)) {
    FK.lka_sts = (to_send->data[2] >> 4) & 0x0FU;  // ADAS_LKASts 23|4
    fisker_update_bsd_filter(to_send);
  }
  if ((to_send->addr == 0x31AU) && (to_send->bus == 2U)) {
    fisker_filter_lka_telltale(to_send);
  }
  // ICC_0x531 (bus 0 -> ADAS): the dash unit, for the 0x362 fix-up, and the dash speed for North/East.
  // ICC_DispVehSpdUnit 48|1, ICC_DispVehSpd 47|8.
  if ((to_send->addr == 0x531U) && (to_send->bus == 0U)) {
    FK.dash_unit = to_send->data[6] & 0x01U;
    FK.dash_speed = to_send->data[5];
  }
  if ((to_send->addr == 0x362U) && (to_send->bus == 0U)) {
    fisker_fixup_adasis_meta(to_send);
  }
  if ((to_send->addr == 0x514U) && (to_send->bus == 0U)) {
    fisker_fixup_mfs(to_send);
  }
  if ((to_send->addr == 0x31CU) && (to_send->bus == 2U)) {
    fisker_track_set_speed(to_send);
  }
  if ((to_send->addr == 0x1D0U) && (to_send->bus == 2U) && fisker_cand_armed()) {
    // worst case is a one-frame gap, never a bad MAC or counter
    const FiskerCandidate *c = fisker_cand_find(FK.cand, to_send);
    if ((c != NULL) && c->ok) {
      for (int i = 0; i < 8; i++) {
        to_send->data[i] = c->data[i];
      }
    } else {
      emit = false;  // armed but nothing valid to send this frame -> gap
    }
  }
  if ((to_send->addr == 0x118U) && (to_send->bus == 2U)) {
    fisker_track_emergency(to_send);
  }
  if ((to_send->addr == 0x121U) && (to_send->bus == 2U) && FK.autospeed) {
    fisker_autospeed_modify(to_send);
  }
  return emit;
}


static safety_config fisker_init(uint16_t param) {
  // Forwarding intercept: the OEM ADAS module stays alive on bus 2 and its status/HUD
  // frames are forwarded to the car, so openpilot only injects the command it replaces.
  // disable_static_blocking lets fisker_fwd_hook forward the OEM's 0x1D0 when disengaged
  // and block it only while openpilot steers; check_relay still guards against the OEM's
  // steering leaking onto bus 0.
  // 0x52A goes to the ADAS module on bus 2. No check_relay: a relay malfunction stops
  // ALL forwarding, and bus 2 presence isn't reliable evidence of one — fisker_fwd_hook
  // blocks the OEM original via a time-based relay instead.
  static const CanMsg FISKER_TX_MSGS[] = {
    {0x1D0, 0, 8, .check_relay = true, .disable_static_blocking = true},    // steering angle (fwd path; see fisker_fwd_modify)
    {0x5D0, 1, 8, .check_relay = false},                                    // 0x1D0 candidate pool (buffered, then rejected: never sent on bus 1)
    {0x1C0, 0, 8, .check_relay = true, .disable_static_blocking = true},    // lateral activation
    {0x52A, 2, 8, .check_relay = false},                                    // ICC settings spoof (bus 2)
    {0x35B, 2, 8, .check_relay = false},                                    // ICC SVS/BSD/APA settings (bus 2)
  };
  static const CanMsg FISKER_AUTOSPEED_TX_MSGS[] = {
    {0x1D0, 0, 8, .check_relay = true, .disable_static_blocking = true},    // steering angle (fwd path; see fisker_fwd_modify)
    {0x5D0, 1, 8, .check_relay = false},                                    // 0x1D0 candidate pool (buffered, then rejected: never sent on bus 1)
    {0x521, 1, 8, .check_relay = false},                                    // 0x121 candidate pool (Autospeed; same)
    {0x614, 1, 8, .check_relay = false},                                    // Autospeed switched on (rejected; see fisker_autospeed_on)
    {0x1C0, 0, 8, .check_relay = true, .disable_static_blocking = true},    // lateral activation
    {0x52A, 2, 8, .check_relay = false},                                    // ICC settings spoof (bus 2)
    {0x35B, 2, 8, .check_relay = false},                                    // ICC SVS/BSD/APA settings (bus 2)
  };

  // ADAS_0x313 on bus 2 (cam side) is the ADAS ACC state (ADAS_Sts_ACC_ICC), the cruise source since we
  // spoof ICC_0x52A into ADAS ACC mode. MFS_0x514 (MFSS buttons) carries MFS_RiBtnSouth, the MADS trigger.
  // The safety framework gates rx_hook execution on rx_checks membership, so both must be here for
  // pcm_cruise_check and safety.mads_button_press to fire.
  #define FISKER_COMMON_RX_CHECKS \
    {.msg = {{0x115, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* wheel speeds */ \
    {.msg = {{0x318, 0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* speed + brake */ \
    {.msg = {{0x1C2, 0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* steering angle */ \
    {.msg = {{0x1C4, 0, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* driver torque */ \
    {.msg = {{0x313, 2, 8,  50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* ADAS ACC state */ \
    {.msg = {{0x514, 0, 8,  20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* MFSS buttons */

  // Autospeed: sunnypilot's acceleration in place of the car's own ACC request (bit 0, 1 = the old
  // alpha longitudinal, is no longer used)
  const uint16_t FISKER_FLAG_AUTOSPEED = 4;
  FK.autospeed = GET_FLAG(param, FISKER_FLAG_AUTOSPEED);
  const uint16_t FISKER_PARAM_SP_VCU_BASIC_CRUISE = 1;
  FK.vcu_basic_cruise = GET_FLAG(safety_setup.current_safety_param_sp, FISKER_PARAM_SP_VCU_BASIC_CRUISE);
  // ADASIS META fix-up: bits 1-2 speed-limit unit, bits 3-4 traffic side, bits 5-14 country
  FK.meta_unit_mode = (uint8_t)((safety_setup.current_safety_param_sp >> 1) & 0x03U);
  FK.meta_side = (uint8_t)((safety_setup.current_safety_param_sp >> 3) & 0x03U);
  FK.meta_country = (uint16_t)((safety_setup.current_safety_param_sp >> 5) & 0x3FFU);
  FK.dash_unit = FISKER_UNIT_UNKNOWN;
  FK.dash_speed = 0U;
  FK.adas_cc_state = 0;
  FK.gear_forward = true;
  FK.acc_failing = false;
  FK.acc_fail_start = 0U;
  FK.acc_fail_long = false;
  FK.acc_fault_hideable = false;
  FK.acc_fault_hide_last = 0U;
  FK.acc_fault_text_hiding = false;
  FK.bsd_failing = false;
  FK.bsd_fail_start = 0U;
  FK.bsd_fail_long = false;
  FK.bsd_hideable = false;
  FK.bsd_hide_last = 0U;
  FK.bsd_text_hiding = false;
  FK.icc_lka_setting_sent = FISKER_LKA_SETTING_UNKNOWN;
  FK.lka_sts = 0U;
  FK.east_prev = false;
  FK.east_as_cancel = false;
  FK.east_rx_prev = false;
  FK.east_rx_toggle = false;
  FK.south_held = 0U;
  FK.south_long = false;
  FK.south_replay = 0U;
  FK.go_tap_seen = false;
  FK.go_tap_start = 0U;
  FK.set_speed = 255U;
  FK.resume_target = 0U;
  FK.roll_press_prev = false;
  FK.roll_cancel = false;
  FK.roll_as_north = false;
  FK.north_prev = false;
  FK.resume_east_prev = false;
  FK.resume_trigger = FISKER_TRIGGER_NONE;
  FK.resume = FISKER_RESUME_IDLE;
  FK.resume_frames = 0U;
  FK.resume_clicks = 0U;
  FK.resume_rounds = 0U;
  FK.resume_up = true;
  // No candidates carry over from a previous safety mode init.
  FK.cand_last_rx = 0U;
  FK.cand_armed = false;
  FK.sweep_row = 0U;
  for (uint32_t w = 0U; w < 64U; w++) {
    for (uint32_t i = 0U; i < FISKER_CAND_SLOTS; i++) {
      FK.cand[w][i].used = false;
      FK.accel_cand[w][i].used = false;
    }
  }
  FK.accel_last_fwd = FISKER_ACCEL_MAX + (2 * FISKER_ACCEL_STEP);   // until the Hydra's first frame, nothing can pass the step check
  FK.accel_last_sub = FISKER_ACCEL_MAX;
  FK.accel_last_sub_ts = 0U;
  FK.accel_sub_seen = false;
  FK.emergency_last = 0U;
  FK.emergency_seen = false;
  FK.autospeed_on_seen = false;
  FK.autospeed_on_last = 0U;
  FK.vcu_cc_state = 0;

  // Initialize the ICC relay tracker. Seeding to "now" opens its window immediately so
  // the OEM's first bus-0 frame can't race openpilot's spoof — openpilot is already
  // pushing 0x52A spoofs by the time safety mode starts.
  FK.icc_settings_tx_last = safety_ts;
  FK.icc_settings_active = true;
  // Optional ICC_0x35B relay stays idle at init — the OEM's own 0x35B flows until
  // openpilot actually starts sending its overridden copy.
  FK.icc_0x35b_tx_last = 0U;
  FK.icc_0x35b_tx_seen = false;
  // Lateral relay stays idle at init — carcontroller only starts TXing lateral
  // when MADS engages, and we want OEM 0x1D0/0x1C0 to flow through until then.
  FK.lat_tx_last = 0U;
  FK.lat_tx_active = false;

  safety_config ret;
  if (FK.vcu_basic_cruise) {
    // With FiskerBasicCruise the VCU's basic cruise also engages (cars without ACC coded).
    static const RxCheck fisker_vcu_cruise_rx_checks[] = {
      FISKER_COMMON_RX_CHECKS
      // VCU_0x358: VCU basic cruise state — the cruise source on cars without ACC coded.
      {.msg = {{0x358, 0, 8,  10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // VCU basic CC state
    };
    // cppcheck-suppress knownConditionTrueFalse
    if (FK.autospeed) {
      ret = BUILD_SAFETY_CFG(fisker_vcu_cruise_rx_checks, FISKER_AUTOSPEED_TX_MSGS);
    } else {
      ret = BUILD_SAFETY_CFG(fisker_vcu_cruise_rx_checks, FISKER_TX_MSGS);
    }
  } else {
    static const RxCheck fisker_rx_checks[] = {
      FISKER_COMMON_RX_CHECKS
    };
    // cppcheck-suppress knownConditionTrueFalse
    if (FK.autospeed) {
      ret = BUILD_SAFETY_CFG(fisker_rx_checks, FISKER_AUTOSPEED_TX_MSGS);
    } else {
      ret = BUILD_SAFETY_CFG(fisker_rx_checks, FISKER_TX_MSGS);
    }
  }
  return ret;
}

static bool fisker_fwd_hook(int bus_num, int addr) {
  // Forwarding intercept: keep the OEM ADAS module (bus 2) alive by forwarding all
  // traffic between it and the vehicle (bus 0), so the car stays fault-free. Only steal
  // the steering command — block the OEM's 0x1D0 (bus 2 -> vehicle) while openpilot is
  // actively steering; openpilot injects its own on bus 0. When disengaged the OEM's
  // 0x1D0 is forwarded so the EPS keeps receiving a steering frame.
  bool block_msg = false;
  if (bus_num == 2) {
    // Steering angle (0x1D0) + lateral activation (0x1C0): time-based relay. OEM's
    // bus-2 → bus-0 stream is blocked while openpilot has TX'd its own in the last
    // 500 ms. That window covers both the live MADS engagement AND the post-disengage
    // fade (carcontroller keeps TXing Req=0 for FADE_TICKS so the EPS transitions
    // Active→Available on our terms, not from an OEM command surprise). If openpilot
    // crashes mid-engagement, the window naturally expires and OEM resumes.
    // 0x1C0 (lateral activation): time-based relay as before — openpilot sends its own
    // 0x1C0 directly on bus 0, so block OEM's while we're engaged.
    if ((addr == 0x1C0) && fisker_lat_relay_active()) {
      block_msg = true;
    }
    // 0x1D0 is NOT blocked here: it must reach the forward path so fisker_fwd_modify can
    // substitute our candidate (when armed) or pass OEM's through (when disarmed). The
    // modify hook drops it when armed-but-no-candidate, so OEM's raw 0x1D0 never reaches
    // the EPS during engagement.
  }
  if (bus_num == 0) {
    // ICC settings spoof (0x52A, ICC → ADAS/FCM): block the real ICC_0x52A from
    // reaching bus 2 while openpilot is TXing its overridden copy. The spoof is the
    // ENABLE for ACC — ADAS stays at ACC_Off until it sees our overridden byte 4 —
    // so blocking must NOT be gated on safety.controls_allowed (chicken-and-egg: cruise
    // can't enable because the spoof is gated on cruise). Time-based: block only
    // while openpilot has recently sent one of its own copies. If openpilot stops,
    // the ICC's original resumes flowing to ADAS cleanly.
    if ((addr == 0x52A) && fisker_icc_relay_active()) {
      block_msg = true;
    }
    // ICC_0x35B (ICC -> ADAS): block the OEM's own 0x35B whenever openpilot has recently
    // emitted its overridden copy on bus 2. Idle (not blocking) until op's first TX.
    if ((addr == 0x35B) && fisker_icc_0x35b_relay_active()) {
      block_msg = true;
    }
    // Keep openpilot's injected actuator frames OFF the OEM ADAS module's bus.
    // ADAS_0x1D0/0x1C0 are authored BY
    // the ADAS module; in stock operation they only ever travel ADAS(bus2) ->
    // vehicle(bus0). openpilot injects its own copies on bus 0 to drive the EPS/VCU
    // directly. Panda's default bus0->bus2 forwarding reflects those injections back
    // to the OEM ADAS, which then sees a SECOND sender of its own message IDs and
    // logs a DTC — observed on-vehicle 2026-10-19 as ADAS_Sts_ACC_ICC going to the
    // fault state and staying there until an ignition cycle. Blocking is safe
    // UNCONDITIONALLY: nothing on bus 0 legitimately originates these IDs, so the
    // only bus0->bus2 copy that ever exists is openpilot's own injection. (EPS_*,
    // VCU_*, wheel-speed etc. still forward bus0->bus2 normally so the ADAS keeps
    // sensing vehicle state.)
    if ((addr == 0x1D0) || (addr == 0x1C0)) {
      block_msg = true;
    }
    // (EPS_0x1C2 block disabled — see fiskercan.py / carcontroller.py comments.)
  }
  return block_msg;
}

static const safety_hooks fisker_hooks = {
  .init = fisker_init,
  .rx = fisker_rx_hook,
  .tx = fisker_tx_hook,
  .fwd = fisker_fwd_hook,
  .fwd_modify = fisker_fwd_modify,
};

#endif  // SAFETY_MODES_FISKER_H
