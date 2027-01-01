/*
 * This file is part of the ZombieVeter project.
 *
 * Copyright (C) 2020 Johannes Huebner <dev@johanneshuebner.com>
 *               2021-2022 Damien Maguire <info@evbmw.com>
 * Yes I'm really writing software now........run.....run away.......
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

#ifndef UTILS_H
#define UTILS_H

#include "canhardware.h"
#include "errormessage.h"
#include "shifters/shifter.h"
#include "vehicles/vehicle.h"

namespace utils {
inline int32_t change(int32_t x, int32_t in_min, int32_t in_max,
                      int32_t out_min, int32_t out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

inline float changeFloat(float x, float in_min, float in_max, float out_min,
                         float out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// True while a throttle fault (or Neutral/Park) forces torque to 0. The
// GS450H class then cuts torque on its next frame, with no slew.
extern bool ForceCut;

float GetUserThrottleCommand(CanHardware *);
float ProcessThrottle(int);
float ProcessUdc(int);
void CalcSOC();
void GetDigInputs(CanHardware *);
void UpdateParkInput();
void PostErrorIfRunning(ERROR_MESSAGE_NUM);
void SelectDirection(Vehicle *, Shifter *);
void displayThrottle();
void ProcessCruiseControlButtons();
void CpSpoofOutput();
void SpeedoSet(uint16_t speed);
void SpeedoStart();
void GS450hOilPump(uint16_t pumpdc);
void SetTempgaugePWM(bool en);
void SetSocgaugePWM(bool en);
} // namespace utils

#endif
