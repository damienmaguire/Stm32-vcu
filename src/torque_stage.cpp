/*
 * This file is part of the ZombieVerter project.
 *
 * Copyright (C) 2026 Damien Maguire <info@evbmw.com>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

// Global torque stage and drive faults, see torque_stage.h for the overview.
// Plain C++ with no Param:: calls, so the same file also runs in the host
// simulator. Where a number comes from is written next to it.
#include "torque_stage.h"
#include <string.h>

// ZV does not link libm, so two small helpers instead.
static float SqrtF(float x) { // seed + 2 Newton steps, error < 1e-5
  if (x <= 0)
    return 0;
  uint32_t i;
  float r;
  memcpy(&i, &x, 4);
  i = 0x1fbd1df5 + (i >> 1);
  memcpy(&r, &i, 4);
  r = 0.5f * (r + x / r);
  r = 0.5f * (r + x / r);
  return r;
}

// e^-x for 0 <= x <= 1: error under 0.03 % up to x = 1/3 (TqLift is at least
// 30 ms, so the lift ease is always in that range) and under 0.4 % at x = 1
// (TqEase 10-29 ms, regen ease only).
static float ExpNeg(float x) {
  return 1.0f / (1.0f + x + x * x / 2 + x * x * x / 6 + x * x * x * x / 24);
}

static float Absf(float v) { return v < 0 ? -v : v; }
static bool Finite(float v) { return v == v && v < 1e30f && v > -1e30f; }

#define TICK_MS 10.0f // Ms10Task period
#define TICK_S 0.01f
// Smallest torque step the GS450H can send (1 count = 0.125 Nm = 0.03 %).
// A remainder smaller than this snaps to its goal.
#define SNAP_PCT 0.03f
// Lift-off backstop: drive is exactly 0 this long after the lift, whatever
// TqLift is. OEM GS450h lift-off (Fred, LOG0004, n=1) reached 0 at 218 ms;
// the Leaf at 0.34 s. With TqLift 70 ms, 300 ms is 4.3 time constants, so
// the backstop only drops the last 1.4 %.
#define LIFT_DEADLINE_MS 300.0f
// Shortest usable TqLift: below 30 ms the 10 ms step is too coarse for the
// ease (Ian IR-14), so 1-29 ms is raised to 30 ms. 0 still means "cut".
#define LIFT_MIN_MS 30.0f
// The pedal counts as back on (and the lift timer restarts) only after
// PEDAL_ON_TICKS ticks in a row above PEDAL_ON_PCT. One noisy pedal frame
// must not restart the 300 ms backstop (Ian IR-7). 1 % is the throttle's own
// pedal-change threshold (CalcThrottle, PedalChange +-1.0).
#define PEDAL_ON_PCT 1.0f
#define PEDAL_ON_TICKS 3
// A flipped regen request (roll-back braking) is only trusted, and only then
// exempt from the pedal-off gate and the lift backstop, once the car has
// rolled against the torque direction by more than ROLLBACK_RPM for
// ROLLBACK_TICKS ticks in a row (Ian IR-6). Otherwise it counts as drive.
// The brake cuts it either way (Ian N-6), the same rule as the F11 wire cut
// in PR 308: with the friction brake on, no drive-signed torque at all.
#define ROLLBACK_RPM 100.0f
#define ROLLBACK_TICKS 3
// Anti-jerk authority (Damien, 5 Dec 2026: two-sided, up to 8 Nm above the
// request; Ian IR-12/IR-13): at most 8 Nm either way and at most half the
// shaped torque. Off below 5 Nm, so it cannot chatter in the gear lash.
#define DAMP_LIMIT_NM 8.0f
#define DAMP_ZONE_NM 5.0f
#define DAMP_MIN_HZ 3.0f
// Shared slow speed, the v6 values (car-tested in the v6 bench build).
#define SPEED_DEADBAND_RPM 150.0f
#define SPEED_FILTER_TICKS 20.0f // 0.2 s at 10 ms
// DriveFault, measured on the E39 GS450H logs LOG0009-LOG0017 (about 2.5 h,
// 0.9 M MTH frames):
//  - while the motor turns at 100 rpm or more the speed word never stayed at
//    exactly one value for longer than 70 ms. Frozen = 3x that.
//  - a latched fault only re-arms after this long with healthy feedback
//    (Ian, safety review section 2) and the pedal released.
#define FROZEN_MIN_RPM 100.0f
#define FROZEN_MS 210.0f
#define REARM_HEALTHY_MS 200.0f

float SharedSpeed::held = 0, SharedSpeed::filtered = 0;

float SharedSpeed::Update(float rawRpm) {
  float s = rawRpm < 0 ? -rawRpm : rawRpm;
  if (!Finite(s))
    return filtered;
  // Only follow the speed once it has moved more than the deadband away from
  // the held value; a smaller wobble (the driveline ring) does nothing.
  if (s > held + SPEED_DEADBAND_RPM)
    held = s - SPEED_DEADBAND_RPM;
  else if (s < held - SPEED_DEADBAND_RPM)
    held = s + SPEED_DEADBAND_RPM;
  filtered += (held - filtered) / SPEED_FILTER_TICKS;
  return filtered;
}

///////////////////////////////////////////////////////////////////////////
// DriveFault: pot fault and inverter feedback fault, latched.
///////////////////////////////////////////////////////////////////////////
int DriveFault::latched = TQF_NONE;
float DriveFault::healthyMs = 0;
float DriveFault::frozenMs = 0;
float DriveFault::lastSpeed = 0;

void DriveFault::Reset() {
  latched = TQF_NONE;
  healthyMs = 0;
  frozenMs = 0;
}

int DriveFault::Update(bool potFault, int invFault, bool checksFeedback,
                       float speed, bool pedalOff) {
  // Frames arrive but the speed is not live: stuck at one value while the
  // motor turns. Only for inverters that check their frames (GS450H).
  if (!checksFeedback || Absf(speed) < FROZEN_MIN_RPM || speed != lastSpeed)
    frozenMs = 0;
  else if (frozenMs < FROZEN_MS)
    frozenMs += TICK_MS;
  lastSpeed = speed;

  int cause = TQF_NONE;
  if (potFault)
    cause = TQF_POT;
  else if (invFault != TQF_NONE)
    cause = invFault;
  else if (frozenMs >= FROZEN_MS)
    cause = TQF_FROZEN;

  if (cause != TQF_NONE) {
    latched = cause; // cut now (both signs) and hold the cut
    healthyMs = 0;
  } else {
    if (healthyMs < REARM_HEALTHY_MS)
      healthyMs += TICK_MS;
    // Re-arm only with the cause gone for a while and the pedal released, so
    // torque never comes back by itself with the pedal held.
    if (latched != TQF_NONE && healthyMs >= REARM_HEALTHY_MS && pedalOff)
      latched = TQF_NONE;
  }
  return latched;
}

///////////////////////////////////////////////////////////////////////////
// TorqueStage
///////////////////////////////////////////////////////////////////////////
TqStageParams TorqueStage::prm = {0, 0, 0, 0, 0, 0, 0};
float TorqueStage::out = 0;
float TorqueStage::holdLeft = 0;
float TorqueStage::liftLeft = 0;
int TorqueStage::pedalOnTicks = 0;
int TorqueStage::rollTicks = 0;
bool TorqueStage::pedalDrive = false;
float TorqueStage::lastY = 0;
float TorqueStage::liftEase = 1;
float TorqueStage::ease = 1;
int TorqueStage::lastDir = 0;
bool TorqueStage::prime = true;
float TorqueStage::a1 = 0, TorqueStage::b0 = 0, TorqueStage::x1 = 0;
float TorqueStage::y1 = 0, TorqueStage::y2 = 0, TorqueStage::yPrev = 0;

TqStageParams TorqueStage::pending = {0, 0, 0, 0, 0, 0, 0};
bool TorqueStage::offPending = false;

bool TorqueStage::On(const TqStageParams &p) {
  return p.jerk > 0 || p.rate > 0 || p.easeMs > 0 || p.liftMs > 0 ||
         p.holdMs > 0 || p.damp > 0;
}

bool TorqueStage::Enabled() { return On(prm); }

// Only recomputes the coefficients. A param change while driving keeps the
// torque and any hold that is running (Ian IR-9). Switching the stage on
// starts it from what was being sent, not from zero.
void TorqueStage::SetParams(const TqStageParams &p) {
  bool was = Enabled();
  // Turning the stage off while torque is going out would step the output
  // straight to the request (Ian N-D). Keep shaping with the old values and
  // switch off at the next zero output (a lift, the brake, a fault or a stop).
  offPending = was && !On(p) && lastY != 0;
  if (offPending) {
    pending = p;
    return;
  }
  prm = p;
  float lift = p.liftMs;
  if (lift > 0 && lift < LIFT_MIN_MS)
    lift = LIFT_MIN_MS;
  ease = p.easeMs >= TICK_MS ? 1.0f - ExpNeg(TICK_MS / p.easeMs) : 1.0f;
  liftEase = lift >= TICK_MS ? 1.0f - ExpNeg(TICK_MS / lift) : 1.0f;
  if (p.dampHz >= DAMP_MIN_HZ) {
    // Band-pass = one-pole high-pass, then one-pole low-pass, both at the
    // ring frequency (Q 0.5, zero phase at dampHz). No trig needed.
    float tau = 1.0f / (2.0f * 3.14159265f * p.dampHz);
    b0 = TICK_S / (tau + TICK_S); // low-pass coefficient
    a1 = tau / (tau + TICK_S);    // high-pass coefficient
  }
  if (!was && Enabled()) {
    out = lastY; // carry on from the value being sent
    pedalDrive = false;
    prime = true;
  }
}

void TorqueStage::Reset() {
  out = 0;
  pedalDrive = false;
  lastY = 0;
}

// Step 4. Away from zero the allowed step grows with the torque, like a
// jerk-limited start: the first step is jerk*dt^2, then it grows with the
// square root of the torque. It is capped at TqRate, and the last part of a
// rise settles with TqEase (the OEM S-shaped take-up, no overshoot). Never
// used for a fall.
float TorqueStage::Rise(float u, float o) {
  if (!(Absf(u) > Absf(o) && u * o >= 0))
    return u * o < 0 ? 0 : o;
  float step = 1e9f;
  if (prm.jerk > 0)
    step =
        prm.jerk * TICK_S * TICK_S + SqrtF(2.0f * prm.jerk * Absf(o)) * TICK_S;
  if (prm.rate > 0 && step > prm.rate * TICK_S)
    step = prm.rate * TICK_S;
  float d = u - o;
  if (ease < 1.0f) {
    float e = Absf(d) * ease;
    if (e < SNAP_PCT)
      e = SNAP_PCT; // finish the last count
    if (step > e)
      step = e;
  }
  if (d > step)
    d = step;
  if (d < -step)
    d = -step;
  return o + d;
}

// Anti-jerk filter, run on every call (also during faults, holds and
// lift-offs) so it is settled whenever it is used (Ian IR-11). Band-pass of
// the speed, then a 90 degree lead from the derivative, so the torque opposes
// the ring after the ~50 ms loop delay. Returns the lead signal in rpm.
float TorqueStage::DampLead(float speed) {
  if (prime) { // start from the present speed, so a steady speed gives 0
    x1 = speed;
    y1 = y2 = yPrev = 0;
    prime = false;
  }
  float hp = a1 * (y2 + speed - x1); // high-pass
  x1 = speed;
  y2 = hp;
  y1 += b0 * (hp - y1); // low-pass
  float lead = (y1 - yPrev) / (2.0f * 3.14159265f * prm.dampHz * TICK_S);
  yPrev = y1;
  return lead;
}

float TorqueStage::Run(const TqStageIn &in) {
  if (offPending && lastY == 0)
    SetParams(pending); // the switch-off asked for earlier, now at zero
  if (!Enabled()) {     // all params 0: pass through, exactly as before
    lastDir = in.dir;
    out = lastY = in.target;
    prime = true;
    return in.target;
  }

  bool damper = prm.damp > 0 && prm.dampHz >= DAMP_MIN_HZ && in.fullScaleNm > 0;
  float lead = 0;
  if (damper && Finite(in.speed))
    lead = DampLead(in.speed);
  else
    prime = true;

  int dsgn = in.dir;
  // Trust a roll-back flip only when the car is clearly rolling the other way.
  if ((dsgn == 1 || dsgn == -1) && Finite(in.speed) &&
      in.speed * dsgn < -ROLLBACK_RPM) {
    if (rollTicks < ROLLBACK_TICKS)
      rollTicks++;
  } else {
    rollTicks = 0;
  }
  bool flip = in.regenFlip && rollTicks >= ROLLBACK_TICKS;

  // Pedal state. Off = raw pedal 0. Clearly on = above PEDAL_ON_PCT for
  // PEDAL_ON_TICKS ticks in a row.
  bool pedalOff = !(in.pedal > 0);
  if (in.pedal > PEDAL_ON_PCT) {
    if (pedalOnTicks < PEDAL_ON_TICKS)
      pedalOnTicks++;
  } else {
    pedalOnTicks = 0;
  }
  // Time since the lift. It keeps running through short pedal blips and only
  // restarts once the pedal is clearly back on.
  if (pedalOnTicks >= PEDAL_ON_TICKS)
    liftLeft = 0;
  else if (liftLeft < LIFT_DEADLINE_MS)
    liftLeft += TICK_MS;

  // 0. Any fault, a target that is not a number or out of range, neutral,
  //    park or a direction change: everything to 0 on this cycle, both
  //    signs, then hold zero for TqHold.
  bool badIn = !Finite(in.target) || Absf(in.target) > 100.0f;
  if (in.fault || badIn || (in.dir != 1 && in.dir != -1) || in.dir != lastDir) {
    lastDir = in.dir;
    Reset();
    holdLeft = prm.holdMs; // conservative zero hold, see DESIGN.md
    return 0;
  }
  if (holdLeft > 0) { // zero, both signs, until the hold has run out
    holdLeft -= TICK_MS;
    lastY = 0;
    return 0;
  }

  float u = in.target;
  bool uDrive = u * dsgn > 0 && !flip;
  bool oDrive = out * dsgn > 0 && !flip;
  bool driverOff = pedalOff || in.brake;

  // 1. Safety gate. Pedal off or brake: no drive request (this also stops
  //    the pedal-average "nudge" after a lift-off). Regen passes, and with
  //    the pedal off (no brake) so does trusted roll-back braking.
  if (driverOff && uDrive) {
    u = 0;
    uDrive = false;
  }
  // 1b. Brake: no drive-signed torque at all on this cycle, roll-back
  //     braking included (it is drive-signed).
  if (in.brake) {
    if (u * dsgn > 0) {
      u = 0;
      uDrive = false;
    }
    if (out * dsgn > 0)
      out = 0;
    oDrive = false;
  }
  // 1c. Pedal lift-off (no brake) with drive on the output: ease toward the
  //     request (0 or regen), so it can only fall. Snaps below 1 count, and
  //     is exactly 0 once the pedal has been off for LIFT_DEADLINE_MS,
  //     whatever happened in between.
  if (pedalOff && oDrive) {
    // Start from what was actually sent (the damper may have taken some off).
    if (lastY * dsgn >= 0 && lastY * dsgn < out * dsgn)
      out = lastY;
    float nxt = 0;
    // Only drive the driver had on the pedal is eased.
    if (prm.liftMs > 0 && pedalDrive && liftLeft < LIFT_DEADLINE_MS) {
      float step = (u - out) * liftEase; // u is 0 or regen here
      nxt = out + step;
      if (nxt * dsgn < SNAP_PCT) {
        // Drive is gone. If regen is asked for, carry straight on into it
        // by this tick's whole ease step (capped by TqRate), instead of
        // sitting at zero and restarting with tiny steps (Fred F7). Using
        // the whole step, not just the part past zero, means a step that
        // lands within a count of zero still carries on (Fred I1); there is
        // no minimum. It is regen only and never past the regen request.
        float r = Absf(step);
        if (prm.rate > 0 && r > prm.rate * TICK_S)
          r = prm.rate * TICK_S;
        if (r > Absf(u))
          r = Absf(u);
        nxt = (u * dsgn < 0) ? -r * dsgn : 0;
      }
    }
    out = nxt;
    lastY = out;
    return out; // no damping while the pedal is off
  }

  // 2. Drive never above the request: falls in drive are taken at once
  //    (with TqLift 0 this is also the plain cut on a lift-off).
  if (oDrive && (!uDrive || Absf(u) < Absf(out)))
    out = uDrive ? u : 0;

  if (out != 0 && !oDrive) {
    // 3. Regen side. Toward zero or the other sign: exponential ease.
    bool same = (u * out > 0);
    if (!same || Absf(u) < Absf(out)) {
      float goal = same ? u : 0;
      out += (goal - out) * ease;
      if (Absf(out - goal) < SNAP_PCT)
        out = goal;
    } else {
      out = Rise(u, out); // regen growing: same rise limit as drive
    }
  } else {
    out = Rise(u, out); // drive: rise limit (falls were taken in step 2)
  }
  oDrive = out * dsgn > 0 && !flip;
  pedalDrive = oDrive && !pedalOff;

  // 5. Anti-jerk (optional). Added to the output only (never stored), so it
  //    cannot hold or build up torque. Off with the pedal off or the brake
  //    on, in the lash zone, on roll-back braking and while the output is
  //    still on the other side of zero from the request (easing across), so
  //    it never adds regen the driver did not ask for.
  float y = out;
  if (damper) {
    float pctPerNm = 100.0f / in.fullScaleNm;
    float d = -prm.damp * pctPerNm * lead;
    float cap = DAMP_LIMIT_NM * pctPerNm;
    if (cap > 0.5f * Absf(out))
      cap = 0.5f * Absf(out);
    if (driverOff || flip || u * out <= 0 ||
        Absf(out) < DAMP_ZONE_NM * pctPerNm)
      d = 0;
    if (d > cap)
      d = cap;
    if (d < -cap)
      d = -cap;
    y = out + d;
    // 6. Final clamp: the damper never crosses zero, so it never makes
    //    regen out of drive or drive out of regen.
    if (y * out <= 0)
      y = 0;
  }
  // Never more than the motor's full scale, either sign: the anti-jerk term
  // can add up to 8 Nm on top of a 100 % request (Fred I3).
  if (y > 100.0f)
    y = 100.0f;
  if (y < -100.0f)
    y = -100.0f;
  if (!Finite(y)) { // last line of defence (Ian IR-8)
    Reset();
    y = 0;
  }
  lastY = y;
  return y;
}
