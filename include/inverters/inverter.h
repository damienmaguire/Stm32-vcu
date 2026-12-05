/*
 * This file is part of the tumanako_vc project.
 *
 * Copyright (C) 2018 Johannes Huebner <dev@johanneshuebner.com>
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

#ifndef INVERTER_H_INCLUDED
#define INVERTER_H_INCLUDED

#include "canhardware.h"

class Inverter {
public:
  virtual void Task1Ms() {}   // Default does nothing
  virtual void Task10Ms() {}  // Default does nothing
  virtual void Task100Ms() {} // Default does nothing
  virtual void DecodeCAN(int, uint32_t *) {};
  virtual void SetTorque(float torquePercent) = 0;
  virtual float GetMotorTemperature() = 0;
  virtual float GetInverterTemperature() = 0;
  virtual float GetInverterVoltage() = 0;
  virtual float GetMotorSpeed() = 0;
  virtual int GetInverterState() = 0;
  // Whether this inverter honours the reversemotor parameter (flips rotation).
  // Default false; inverters that implement the flip override this to true.
  virtual bool SupportsReverseMotor() { return false; }
  // Drive-fault check and torque stage support (see torque_stage.h).
  // GetFeedbackFault: debounced feedback fault, a TqFaultCause (0 = healthy).
  // ChecksFeedback: true if this inverter checks its feedback frames, so a
  // stuck speed can be treated as stale data. GetTorqueScaleNm: motor Nm at
  // 100 % torque (0 = unknown, which keeps the anti-jerk damper off).
  // The defaults keep every other inverter exactly as before.
  virtual int GetFeedbackFault() { return 0; }
  virtual bool ChecksFeedback() { return false; }
  virtual float GetTorqueScaleNm() { return 0; }
  virtual void DeInit() {
  } // called when switching to another inverter, similar to a destructor
  virtual void SetCanInterface(CanHardware *c) { can = c; }

protected:
  CanHardware *can;
};

#endif // INVERTER_H_INCLUDED
