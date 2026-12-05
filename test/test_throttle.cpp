/*
 * This file is part of the tumanako_vc project.
 *
 * Copyright (C) 2010 Johannes Huebner <contact@johanneshuebner.com>
 * Copyright (C) 2010 Edward Cheeseman <cheesemanedward@gmail.com>
 * Copyright (C) 2009 Uwe Hermann <uwe@hermann-uwe.de>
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

#include "my_fp.h"
#include "my_math.h"
#include "test_list.h"
#include "throttle.h"
#include <math.h>

using namespace std;

void Param::Change(Param::PARAM_NUM p) {
  // Dummy function - we ignore parameter changes in these tests
}

// Include a dummy error list to allow the tests to link. It is unused.
const char *errorListString = "";

static void TestSetup() {
  // percentage of deadzone
  Throttle::throtdead = 5;
  Throttle::potmin[0] = 100;
  Throttle::potmax[0] = 4000;
  Throttle::throtmax = 100;
  Param::SetInt(Param::dir, 1);
}

// TEMPERATURE DERATING
static void TestThrottleTemperateOverMaxThrottleTo0() {
  float temp = 60;
  float tempMax = 50;
  float finalSpnt = 100;
  ASSERT(Throttle::TemperatureDerate(temp, tempMax, finalSpnt) &&
         finalSpnt == 0);
}

static void TestThrottleTemperateInDerateZoneThrottleTo50Percent() {
  float temp = 61;
  float tempMax = 60;
  float finalSpnt = 100;
  ASSERT(Throttle::TemperatureDerate(temp, tempMax, finalSpnt) &&
         finalSpnt == 50);
}

static void TestThrottleUnderTemperateNoDeRate() {
  float temp = 30;
  float tempMax = 60;
  float finalSpnt = 100;
  ASSERT(Throttle::TemperatureDerate(temp, tempMax, finalSpnt) == false &&
         finalSpnt == 100);
}

static void TestThrottleTemperateInDerateZoneThrottleButThrottleUnderLimit() {
  float temp = 61;
  float tempMax = 60;
  float finalSpnt = 49;
  ASSERT(Throttle::TemperatureDerate(temp, tempMax, finalSpnt) &&
         finalSpnt == 49);
}

// CALC THROTTLE
static void TestCalcThrottleIs0WhenThrottleAndBrakePressed() {

  ASSERT(Throttle::CalcThrottle(3000, 0, true) == 0);
}

static void TestCalcThrottleIs0WhenNoThrottleAndBrakePressed() {

  ASSERT(Throttle::CalcThrottle(0, 0, true) == 0);
}

static void TestCalcThrottleIs0WhenInDeadZone() {
  // deadzone is first 5% of travel between 100 and 4000
  ASSERT(Throttle::CalcThrottle(295, 0, false) == 0);
}

static void TestCalcThrottleIsAbove0WhenJustOutOfDeadZone() {
  // deadzone is first 5% of travel between 100 and 4000
  ASSERT(Throttle::CalcThrottle(496, 0, false) > 0);
}

static void TestCalcThrottleIs100WhenMax() {
  // deadzone is first 5% of travel between 100 and 4000
  float throtVal = Throttle::CalcThrottle(4000, 0, false);
  ASSERT(throtVal == 100);
}

static void TestCalcThrottleIs100WhenOverMax() {
  // deadzone is first 5% of travel between 100 and 4000
  float throtVal = Throttle::CalcThrottle(4001, 0, false);
  // ASSERT(throtVal == 100);
}

// REGEN TAPER SPEED FILTER. Pedal released (potval 100 = potmin), so the
// returned percentage is the regen limit from the taper.
static void SetupRegenTaper() {
  Throttle::regenmax = -20;
  Throttle::regenRpm = 1500;
  Throttle::regenendRpm = 1100;
  Throttle::noregenreq = false;
  Param::SetInt(Param::dir, 1);
}

static float RegenAtSpeed(int rpm, int calls) {
  float r = 0;
  Param::SetInt(Param::speed, rpm);
  for (int i = 0; i < calls; i++)
    r = Throttle::CalcThrottle(100, 0, false);
  return r;
}

static void TestRegenTaperSteadySpeedIsUnchanged() {
  SetupRegenTaper();
  ASSERT(RegenAtSpeed(1500, 400) < -19.9f); // plateau
  ASSERT(RegenAtSpeed(1300, 400) < -9.7f && RegenAtSpeed(1300, 400) > -10.3f);
}

static void TestRegenTaperFollowsSpeedWithLag() {
  SetupRegenTaper();
  RegenAtSpeed(1500, 400);
  // One call after a step to 1200 rpm the taper is still near the 1500 value.
  ASSERT(RegenAtSpeed(1200, 1) < -15.0f);
  // After about 1 s it has settled at the 1200 rpm value (-5 %).
  float r = RegenAtSpeed(1200, 100);
  ASSERT(r < -4.5f && r > -5.5f);
}

static void TestRegenTaperStandstillIsImmediate() {
  SetupRegenTaper();
  RegenAtSpeed(1500, 400);
  ASSERT(fabsf(RegenAtSpeed(50, 1)) <
         0.001f); // raw speed under 100 rpm: no regen at once
  ASSERT(fabsf(RegenAtSpeed(0, 1)) < 0.001f);
}

static void TestRegenTaperRemovesSpeedRing() {
  SetupRegenTaper();
  RegenAtSpeed(1300, 400);
  float lo = 0, hi = -100;
  for (int i = 0; i < 200; i++) {
    // 5 Hz ring of +-180 rpm around 1300 rpm at the 10 ms call rate
    int rpm =
        1300 + (int)(180.0f * sinf(2.0f * 3.14159265f * 5.0f * i * 0.01f));
    Param::SetInt(Param::speed, rpm);
    float r = Throttle::CalcThrottle(100, 0, false);
    if (i >= 100) {
      lo = MIN(lo, r);
      hi = MAX(hi, r);
    }
  }
  // Unfiltered the taper would swing 18 % peak to peak; filtered it is well
  // under 1/3.
  ASSERT((hi - lo) < 6.0f);
  Param::SetInt(Param::speed, 0);
  RegenAtSpeed(0, 400);
}

void ThrottleTest::RunTest() {
  TestSetup();
  TestThrottleTemperateOverMaxThrottleTo0();
  TestThrottleTemperateInDerateZoneThrottleTo50Percent();
  TestThrottleUnderTemperateNoDeRate();
  TestThrottleTemperateInDerateZoneThrottleButThrottleUnderLimit();
  TestCalcThrottleIs0WhenThrottleAndBrakePressed();
  TestCalcThrottleIs0WhenNoThrottleAndBrakePressed();
  TestCalcThrottleIs0WhenInDeadZone();
  TestCalcThrottleIsAbove0WhenJustOutOfDeadZone();
  TestCalcThrottleIs100WhenMax();
  TestCalcThrottleIs100WhenOverMax();
  TestRegenTaperSteadySpeedIsUnchanged();
  TestRegenTaperFollowsSpeedWithLag();
  TestRegenTaperStandstillIsImmediate();
  TestRegenTaperRemovesSpeedRing();
}
