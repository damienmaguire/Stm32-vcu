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

// Global torque stage: one OEM-style shaping step for every drivetrain.
//
// It runs once per Ms10Task, after the throttle and direction code and just
// before selectedInverter->SetTorque(). It works in ZV torque percent
// (+-100 %), so it is the same for every inverter.
//
// In order, every 10 ms:
//  0. Fault, neutral, park or a direction change: torque is 0 on this cycle.
//     After a direction change or a fault it stays 0 for TqHold.
//  1. Safety gate: pedal off or brake means no drive request. The brake
//     cuts drive on this cycle. A pedal lift-off eases drive out with time
//     constant TqLift (Damien's choice, 70 ms; faster than both OEM cars),
//     never rises and is exactly 0 300 ms after the lift.
//  2. Drive never goes above what the driver asks for.
//  3. Regen eases into zero (TqEase).
//  4. New torque starts softly (TqJerk), with a top rate (TqRate).
//  5. Optional anti-jerk damping (TqDamp, off by default): at most 8 Nm
//     either way, never across zero, never with the pedal off.
//  6. Final clamp.
//
// All shaping params 0 = the stage is off and the request passes straight
// through, exactly as before this stage existed. Every new param ships at 0.
//
// DriveFault (below) is separate and works with the stage on or off: a
// pedal pot fault or lost / frozen inverter feedback zeroes the request in
// Ms10Task before the stage, and stays latched until the cause has gone,
// the feedback has been healthy for a while and the pedal is released.
#ifndef TORQUE_STAGE_H
#define TORQUE_STAGE_H
#include <stdint.h>

struct TqStageParams {
  float jerk;   // TqJerk %/s^2: how fast the allowed rise rate grows. 0 = off
  float rate;   // TqRate %/s: top rise rate away from zero. 0 = off
  float easeMs; // TqEase ms: regen eases into zero with this time constant
  float liftMs; // TqLift ms: drive eases out with this on a lift. 0 = cut
  float holdMs; // TqHold ms: zero hold after a direction change or fault
  float damp;   // TqDamp Nm/rpm: anti-jerk gain. 0 = off
  float dampHz; // TqDampHz Hz: driveline ring frequency (below 3 = damper off)
};

struct TqStageIn {
  float target;   // signed torque % after the rolling-direction flip and x dir
  int dir;        // Param::dir: 1 forward, -1 reverse, 0 neutral, 2 park
  float pedal;    // raw pedal % after the dead zone (not averaged); 0 = off
  bool brake;     // brake switch
  bool fault;     // not in RUN, or a DriveFault is latched
  bool regenFlip; // target is regen turned round to oppose a roll-back
  float speed;    // motor rpm, previous tick, in the torque frame (x -1 when
                  // reversemotor), so + speed = moving the + torque way
  float fullScaleNm; // Nm at 100 % for this inverter, 0 = unknown (no damper)
};

// Why DriveFault is holding the torque at zero (TqFault on the web page).
enum TqFaultCause {
  TQF_NONE = 0,
  TQF_POT = 1,      // no usable pedal reading (pot out of range)
  TQF_MISSING = 2,  // inverter feedback frames missing (RX timeouts)
  TQF_CHECKSUM = 3, // inverter feedback frames failing their checksum
  TQF_FROZEN = 4,   // frames arrive but the motor speed is stuck
};

// Shared slow speed (the v6 regen-taper speed): a +-150 rpm deadband, then a
// 0.2 s low pass. Updated once per Ms10Task. While the stage is on, the
// regen taper interpolates on it, so the 5-6 Hz driveline ring cannot move
// the taper. The "no regen below 100 rpm" guard stays on the raw speed.
class SharedSpeed {
public:
  static float Update(float rawRpm); // returns the shared speed (>= 0)
  static float Get() { return filtered; }

private:
  static float held, filtered;
};

class DriveFault {
public:
  // Call every 10 ms in RUN. potFault: no usable pedal this cycle.
  // invFault: the inverter's own debounced feedback fault (TqFaultCause,
  // 0 = healthy). checksFeedback: this inverter counts its frames, so the
  // frozen-speed check applies. Returns the latched cause, 0 = drive allowed.
  static int Update(bool potFault, int invFault, bool checksFeedback,
                    float speed, bool pedalOff);
  static void Reset(); // not in RUN: start again
  static int Cause() { return latched; }

private:
  static int latched;
  static float healthyMs, frozenMs, lastSpeed;
};

class TorqueStage {
public:
  static void SetParams(const TqStageParams &p);
  static float Run(const TqStageIn &in); // call every 10 ms, returns torque %
  static bool Enabled();

private:
  static void Reset();
  static float Rise(float u, float o);
  static float DampLead(float speed);
  static bool On(const TqStageParams &p);
  static TqStageParams prm;
  static TqStageParams pending; // all-0 params waiting for zero torque
  static bool offPending;
  static float out;        // shaped torque, without the anti-jerk term
  static float holdLeft;   // ms of zero hold left
  static float liftLeft;   // ms since the lift (capped at the deadline)
  static int pedalOnTicks; // ticks in a row with the pedal clearly on
  static int rollTicks;    // ticks in a row clearly rolling against the torque
  static bool pedalDrive;  // last pedal-on cycle ended with drive on the output
  static float lastY;      // last value returned
  static float liftEase;   // per-tick lift ease fraction
  static float ease;       // per-tick ease fraction
  static int lastDir;
  static bool prime; // prime the damper filter on the next call
  static float a1, b0, x1, y1, y2, yPrev; // anti-jerk band-pass state
};
#endif
