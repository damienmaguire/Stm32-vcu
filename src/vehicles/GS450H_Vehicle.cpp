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

#include "vehicles/GS450H_Vehicle.h"
#include "digio.h"

/* One bus: VehicleCan. CAN No.1 and CAN No.2 are joined on the car, so
 * chassis frames and the old engine-side frames all go out here.
 * Periods below are the firmware tick counts at ROM 0x8654 (1 tick =
 * 1.024 ms), used as milliseconds. The extra HV-box frames are not in
 * that table. Their periods use the same tick-as-millisecond counts:
 * 500, 977 and 10000.
 *
 * Toyota checksum, where the OEM checks it:
 *   last = (ID>>8) + (ID&0xFF) + DLC + sum(data[0 .. DLC-2])
 *
 * The first six frames already bring the brake ECU to Ready. The
 * HV-ECU box also sends 0x524, 0x579, 0x5B6 and 0x56A. Those frames
 * disappear when the box is unplugged. They are sent here with the
 * Ready-log payloads. 0x2E4, 0x346 and 0x347 are left out: with CAN
 * No.1 and CAN No.2 joined, another module still in the car already
 * sends them.
 *
 * The engine ECU is also gone, so this class sends its engine-off
 * frames: 0x039, 0x2C4, 0x3C8, 0x3CF, 0x52C, 0x5D4, and the remaining
 * engine frames 0x484, 0x498, 0x4C1, 0x552, 0x5CC and 0x5F8. Coolant
 * bytes on 0x039, 0x484, 0x498 and 0x52C follow the inverter
 * temperature. The outside-temp bytes stay as logged. 0x484, 0x498,
 * 0x4C1, 0x552, 0x5CC and 0x5F8 have no Toyota checksum.
 * Three HV-ECU frames that lived on the engine-side bus are sent too:
 * 0x348, 0x3CA and 0x529. The rest of that engine-side HV-ECU set is
 * sent as well, so the PCS ECU still hears the HV-ECU: 0x037, 0x2C1,
 * 0x340, 0x3CB, 0x499, 0x49A, 0x49B, 0x49E, 0x49F, 0x4D0, 0x4E0,
 * 0x526, 0x527, 0x528, 0x59D, 0x5B2, 0x5C8, 0x5EC and 0x602.
 * VIN-like 0x553/554/555 are still left out.
 *
 * Gear is not on this bus once the HV-ECU is gone. If din_park is on
 * the dash shows Park. Otherwise Param::dir is what SelectDirection
 * already chose (2 park, -1 reverse, 0 neutral, 1 drive). That is
 * published as:
 *   0x540 byte 1 high nibble, one-hot: 0x80 P, 0x40 R, 0x20 N, 0x10 D.
 *     P/R/D are [C] in the creep log. N is [I] (firmware shift logic,
 *     not seen in a log).
 *   0x120 byte 5 low nibble: 0 P, 1 R, 2 N, 3 D. N is [I].
 * Byte 0 of 0x540 stays the logged header 0x25. The other bits of
 * byte 1, and the high nibble of 0x120 byte 5, stay as logged.
 * Stock ECU sends 0x540 byte 0 = 0xA5 for about 1 s after a gear
 * change. That is not implemented; it is unknown if the dash needs it.
 *
 * 0x244 byte 6 follows the accelerator in creep, 0x00-0x0D [I]. Those
 * counts are not a known fraction of potnom, so the logged byte stays.
 * TODO(GS450H_HVECU_INPUTS 3.1): fill byte 6 once the scale is known.
 *
 * TODO(GS450H_HVECU_INPUTS 0): do not blend regen or apply a torque
 * limit from 0x0A6 byte 1, the signed 11-bit field in 0x0A6 bytes 5-6,
 * or the 0x0A4 9-bit / 10-bit fields. Those meanings are still [H].
 *
 * 0x224 is not decoded. The OEM HV-ECU does not read it and it has no
 * Toyota checksum. The brake switch used here is 0x230, with 0x320 as
 * the backup.
 */

struct GsTx {
  uint16_t id;
  uint16_t periodMs;
  uint16_t phase;
  uint8_t dlc;
  uint8_t checksum;
  const uint8_t *idle;
};

static const uint8_t k120[8] = {0x00, 0x00, 0x00, 0x00, 0x10, 0x20, 0x24, 0x7D};
static const uint8_t k124[6] = {0x00, 0x00, 0x00, 0x00, 0x40, 0x6B};
static const uint8_t k126[8] = {0x40, 0x00, 0x00, 0x00, 0x26, 0x14, 0xE8, 0x91};
static const uint8_t k244[8] = {0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x5E};
static const uint8_t k2C6[8] = {0x00, 0x00, 0x10, 0x19, 0x00, 0x00, 0x00, 0xF9};
static const uint8_t k540[4] = {0x25, 0x80, 0x00, 0x00};
// Extra HV-box keepalives. Payloads are the Ready log.
static const uint8_t k524[2] = {0x53, 0x00};
static const uint8_t k579[3] = {0x64, 0x00, 0x01};
static const uint8_t k5B6[3] = {0x64, 0x04, 0x00};
static const uint8_t k56A[3] = {0x54, 0x21, 0x00};
// Engine ECU stand-in. Payloads are engine-off / RPM 0 / warm coolant.
static const uint8_t k039[5] = {0x24, 0x02, 0x77, 0x80, 0x5B};
static const uint8_t k2C4[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xCE};
static const uint8_t k3C8[6] = {0x00, 0x2D, 0x00, 0x00, 0x00, 0xFE};
static const uint8_t k3CF[5] = {0x10, 0x07, 0x0C, 0x04, 0xFE};
static const uint8_t k52C[2] = {0x23, 0x48};
static const uint8_t k5D4[3] = {0x24, 0x00, 0x00};
// Remaining engine ECU frames. Sent as listed, with no checksum.
static const uint8_t k484[5] = {0x00, 0x3A, 0x00, 0x0B, 0xB0};
static const uint8_t k498[8] = {0x00, 0x00, 0x00, 0x1D, 0xAE, 0x00, 0x00, 0x06};
static const uint8_t k4C1[8] = {0x01, 0x00, 0x09, 0x05, 0x00, 0x00, 0x00, 0x00};
static const uint8_t k552[3] = {0x14, 0x20, 0x88};
static const uint8_t k5CC[3] = {0x24, 0x01, 0xED};
static const uint8_t k5F8[4] = {0x25, 0x00, 0x00, 0x00};
// HV-ECU frames from the engine-side bus, Ready log.
static const uint8_t k348[8] = {0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xD3};
static const uint8_t k3CA[6] = {0x00, 0x20, 0x00, 0x00, 0x00, 0xF3};
static const uint8_t k529[8] = {0x29, 0x00, 0x00, 0x83, 0x00, 0x00, 0x00, 0x00};
// Remaining HV-ECU frames from the engine-side bus. 0x037 / 0x2C1 /
// 0x340 / 0x3CB use the Toyota checksum. The others are sent as listed.
static const uint8_t k037[4] = {0x00, 0x00, 0x54, 0x8F};
static const uint8_t k2C1[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xCB};
static const uint8_t k340[8] = {0x20, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0xAB};
static const uint8_t k3CB[7] = {0x00, 0x00, 0x00, 0x00, 0x06, 0x06, 0xE1};
static const uint8_t k499[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20};
static const uint8_t k49A[8] = {0x10, 0x40, 0x00, 0x00, 0x22, 0x00, 0x40, 0x00};
static const uint8_t k49B[8] = {0x3C, 0x78, 0x00, 0x20, 0x43, 0x8E, 0x00, 0x00};
static const uint8_t k49E[8] = {0x00, 0x08, 0x30, 0x00, 0x00, 0x00, 0x16, 0x00};
static const uint8_t k49F[8] = {0x4B, 0x00, 0x04, 0xE5, 0x07, 0x80, 0x00, 0x00};
static const uint8_t k4D0[8] = {0x10, 0x00, 0x23, 0x06, 0x00, 0x00, 0x00, 0x00};
static const uint8_t k4E0[8] = {0x24, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00};
static const uint8_t k526[5] = {0x26, 0x00, 0x00, 0x14, 0x00};
static const uint8_t k527[4] = {0x25, 0x00, 0x00, 0x00};
static const uint8_t k528[4] = {0x25, 0x00, 0x00, 0x00};
static const uint8_t k59D[3] = {0x24, 0x00, 0x00};
static const uint8_t k5B2[4] = {0x25, 0x00, 0x00, 0x00};
static const uint8_t k5C8[6] = {0x27, 0x00, 0x00, 0x01, 0x00, 0x00};
static const uint8_t k5EC[7] = {0x28, 0x00, 0x00, 0x00, 0x00, 0x8C, 0x64};
static const uint8_t k602[2] = {0x03, 0x00};

static const GsTx kTx[] = {
    {0x120, 16, 1, 8, 1, k120},    {0x124, 16, 2, 6, 1, k124},
    {0x126, 16, 3, 8, 1, k126},    {0x244, 23, 4, 8, 1, k244},
    {0x2C6, 31, 5, 8, 1, k2C6},    {0x540, 977, 10, 4, 0, k540},
    {0x524, 500, 11, 2, 0, k524},  {0x579, 977, 12, 3, 0, k579},
    {0x5B6, 977, 13, 3, 0, k5B6},  {0x56A, 10000, 14, 3, 0, k56A},
    {0x039, 8, 0, 5, 1, k039},     {0x2C4, 24, 15, 8, 1, k2C4},
    {0x348, 41, 16, 8, 1, k348},   {0x3C8, 65, 17, 6, 1, k3C8},
    {0x3CA, 101, 18, 6, 1, k3CA},  {0x3CF, 131, 19, 5, 1, k3CF},
    {0x529, 1000, 20, 8, 0, k529}, {0x5D4, 1024, 21, 3, 0, k5D4},
    {0x52C, 1280, 22, 2, 0, k52C}, {0x037, 8, 6, 4, 1, k037},
    {0x2C1, 32, 7, 8, 1, k2C1},    {0x340, 48, 8, 8, 1, k340},
    {0x3CB, 100, 9, 7, 1, k3CB},   {0x499, 500, 23, 8, 0, k499},
    {0x49A, 500, 24, 8, 0, k49A},  {0x49B, 500, 25, 8, 0, k49B},
    {0x49E, 500, 26, 8, 0, k49E},  {0x49F, 500, 27, 8, 0, k49F},
    {0x4D0, 1050, 28, 8, 0, k4D0}, {0x4E0, 1040, 29, 8, 0, k4E0},
    {0x526, 500, 30, 5, 0, k526},  {0x527, 1000, 31, 4, 0, k527},
    {0x528, 500, 32, 4, 0, k528},  {0x59D, 1000, 33, 3, 0, k59D},
    {0x5B2, 5000, 34, 4, 0, k5B2}, {0x5C8, 1000, 35, 6, 0, k5C8},
    {0x5EC, 500, 36, 7, 0, k5EC},  {0x602, 30000, 37, 2, 0, k602},
    {0x484, 1000, 38, 5, 0, k484}, {0x498, 500, 39, 8, 0, k498},
    {0x4C1, 910, 40, 8, 0, k4C1},  {0x552, 6400, 41, 3, 0, k552},
    {0x5CC, 1280, 42, 3, 0, k5CC}, {0x5F8, 1152, 43, 4, 0, k5F8},
};

// 0x0B0 / 0x0B2: firmware uses the speed only when these b4 bits are
// clear (b4.1, b4.2, b4.5, b4.6). b6 is the per-wheel flag byte; 0x88
// is the wake-up value seen in the logs.
static const uint8_t kWhlFlagB4 = 0x66;

static uint8_t ToyotaSum(uint16_t id, const uint8_t *b, uint8_t dlc) {
  unsigned sum = (id >> 8) + (id & 0xFF) + dlc;

  for (uint8_t i = 0; i + 1 < dlc; i++)
    sum += b[i];
  return (uint8_t)sum;
}

static bool ToyotaOk(uint16_t id, const uint8_t *b, uint8_t dlc) {
  return ToyotaSum(id, b, dlc) == b[dlc - 1];
}

static int16_t BeS16(const uint8_t *p) {
  return (int16_t)((uint16_t)p[0] << 8 | p[1]);
}

static void Age(uint16_t *n) {
  if (*n < 10000)
    (*n)++;
}

static int RoundNearest(float x) {
  return (int)(x + (x >= 0.0f ? 0.5f : -0.5f));
}

// Dash coolant gauge from the inverter temperature (Param::tmphs).
// G = 15 + (tmphs - 15) * 1.5, held between 15 and 110 C.
// Inverter 15 C reads cold, 65 C is about 90 C (needle mid),
// 75 C is 105 C (high). Change the 1.5 and the 15 / 110 limits to retune.
static float GaugeTempC() {
  float t = Param::GetFloat(Param::tmphs);
  float g = 15.0f + (t - 15.0f) * 1.5f;

  if (g < 15.0f)
    g = 15.0f;
  if (g > 110.0f)
    g = 110.0f;
  return g;
}

// 0x52C byte 1. Straight lines between these gauge temperatures.
// 0x00 means a sensor fault, so the byte stays between 0x20 and 0xDC.
static uint8_t CoolantGaugeByte(float g) {
  static const float kTempC[] = {15, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110};
  static const uint8_t kByte[] = {0x20, 0x29, 0x3D, 0x52, 0x65, 0x7A,
                                  0x8E, 0xA1, 0xB6, 0xC9, 0xDC};
  const unsigned n = sizeof(kTempC) / sizeof(kTempC[0]);

  if (g <= kTempC[0])
    return kByte[0];
  if (g >= kTempC[n - 1])
    return kByte[n - 1];

  for (unsigned i = 1; i < n; i++) {
    if (g <= kTempC[i]) {
      float span = kTempC[i] - kTempC[i - 1];
      float frac = (g - kTempC[i - 1]) / span;
      int raw = RoundNearest(kByte[i - 1] + frac * (kByte[i] - kByte[i - 1]));
      if (raw < 0x20)
        raw = 0x20;
      if (raw > 0xDC)
        raw = 0xDC;
      return (uint8_t)raw;
    }
  }
  return kByte[n - 1];
}

// Coolant copies that have to agree with the gauge temperature G.
static void ApplyCoolant(uint16_t id, uint8_t *b) {
  float g = GaugeTempC();
  int scaled = RoundNearest(g / 0.625f);

  if (id == 0x52C) {
    b[0] = 0x23;
    b[1] = CoolantGaugeByte(g);
  } else if (id == 0x039) {
    b[0] = (uint8_t)RoundNearest(g);
  } else if (id == 0x484) {
    b[1] = (uint8_t)scaled;
  } else if (id == 0x498) {
    b[3] = (uint8_t)(scaled >> 1);
  }
}

// 0 P, 1 R, 2 N, 3 D. Same order as 0x120's low nibble.
int GS450H_Vehicle::GearCode() const {
  // Park switch wins. Otherwise use the direction SelectDirection chose.
  if (Param::GetBool(Param::din_park))
    return 0;

  int dir = Param::GetInt(Param::dir);

  if (dir == 2)
    return 0;
  if (dir < 0)
    return 1;
  if (dir > 0)
    return 3;
  return 2;
}

void GS450H_Vehicle::ApplyGear(uint16_t id, uint8_t *b) const {
  int code = GearCode();

  if (id == 0x120) {
    // High nibble stays the logged 0x2. Low nibble is the gear code.
    b[5] = (uint8_t)((b[5] & 0xF0) | (code & 0x0F));
  } else if (id == 0x540) {
    // One-hot in the high nibble: P=0x80, R=0x40, N=0x20, D=0x10.
    // Byte 0 stays 0x25. Other bytes stay as logged. No checksum.
    // Stock ECU sends byte 0 = 0xA5 for about 1 s after a gear change.
    // That is not implemented; it is unknown if the dash needs it.
    static const uint8_t kNibble[4] = {0x80, 0x40, 0x20, 0x10};
    b[1] = (uint8_t)(kNibble[code] | (b[1] & 0x0F));
  }
}

void GS450H_Vehicle::SetCanInterface(CanHardware *c) {
  can = c;
  if (can == 0)
    return;
  // Chassis frames the skid ECU still sends. Each of these has the
  // Toyota checksum in the OEM descriptor except 0x025, which the
  // HV-ECU does not receive. 0x025 is display-only.
  can->RegisterUserMessage(0x0A6);
  can->RegisterUserMessage(0x0B0);
  can->RegisterUserMessage(0x0B2);
  can->RegisterUserMessage(0x0B6);
  can->RegisterUserMessage(0x025);
  can->RegisterUserMessage(0x230);
  can->RegisterUserMessage(0x320);
}

bool GS450H_Vehicle::Ready() { return DigIo::t15_digi.Get(); }

void GS450H_Vehicle::Task1Ms() {
  tick++;
  Age(&age230);
  Age(&age320);
  if (!DigIo::t15_digi.Get() || can == 0)
    return;

  for (unsigned i = 0; i < sizeof(kTx) / sizeof(kTx[0]); i++) {
    const GsTx *f = &kTx[i];
    uint8_t b[8];

    if ((tick % f->periodMs) != f->phase)
      continue;
    for (uint8_t n = 0; n < f->dlc && n < 8; n++)
      b[n] = f->idle[n];
    ApplyGear(f->id, b);
    ApplyCoolant(f->id, b);
    if (f->checksum)
      b[f->dlc - 1] = ToyotaSum(f->id, b, f->dlc);
    can->Send(f->id, b, f->dlc);
  }
  (void)motorRpm;
}

void GS450H_Vehicle::ApplyBrake() const {
  // 0x230 is the switch the OEM reads. 0x320 is the slower copy, used
  // only when 0x230 has been quiet. A wired brake pin is sampled in
  // GetDigInputs before this runs; we only OR a pressed pedal in.
  bool pressed = false;
  if (age230 < 500)
    pressed = sw230;
  else if (age320 < 500)
    pressed = sw320;
  if (pressed)
    Param::SetInt(Param::din_brake, 1);
}

void GS450H_Vehicle::Task10Ms() {
  ApplyBrake();
  // ShuntType None leaves udc to whoever last wrote it. The Leaf
  // inverter does the same with its own DC-link reading. STW and the
  // BMW SP51 already publish the bus voltage when no shunt is fitted,
  // so those two keep udc. A shunt still overwrites udc in ProcessUdc.
  int bms = Param::GetInt(Param::BMS_Mode);
  if (Param::GetInt(Param::ShuntType) == 0 && bms != BMSSTW &&
      bms != BMSBMW_SP51)
    Param::SetFloat(Param::udc, Param::GetFloat(Param::INVudc));
}

void GS450H_Vehicle::Task100Ms() { Param::SetInt(Param::GsGear, GearCode()); }

static bool WheelFrameOk(const uint8_t *b) {
  // b6 == 0x88 for about 0.6 s after wake, while the words are 0.
  // Any set flag bit in b6, or the b4 bits the firmware requires
  // clear, means this sample is not a speed.
  if (b[6] != 0)
    return false;
  if ((b[4] & kWhlFlagB4) != 0)
    return false;
  return true;
}

static void PublishWheels(const uint8_t *b, Param::PARAM_NUM a,
                          Param::PARAM_NUM c) {
  if (!WheelFrameOk(b))
    return;
  // Signed, big-endian, 0.01 km/h per bit [I]. Negative in reverse.
  Param::SetFloat(a, BeS16(b + 0) * 0.01f);
  Param::SetFloat(c, BeS16(b + 2) * 0.01f);
}

void GS450H_Vehicle::DecodeCAN(int id, uint32_t *data) {
  uint8_t *b = (uint8_t *)data;

  if (id == 0x0B0 || id == 0x0B2) {
    if (!ToyotaOk((uint16_t)id, b, 8))
      return;
    if (id == 0x0B0)
      PublishWheels(b, Param::GsFrA, Param::GsFrB);
    else
      PublishWheels(b, Param::GsRrA, Param::GsRrB);
  } else if (id == 0x0B6) {
    if (!ToyotaOk(0x0B6, b, 8))
      return;
    // Byte 2 bit 7 is the invalid flag [I]. Hold the last speed.
    if ((b[2] & 0x80) != 0)
      return;
    Param::SetFloat(Param::Veh_Speed, BeS16(b) * 0.01f);
  } else if (id == 0x230) {
    if (!ToyotaOk(0x230, b, 7))
      return;
    // Byte 3 bit 2 is the brake switch [C].
    sw230 = (b[3] & 0x04) != 0;
    age230 = 0;
  } else if (id == 0x320) {
    if (!ToyotaOk(0x320, b, 3))
      return;
    // Byte 1 bit 3 is the same switch, slower [C].
    sw320 = (b[1] & 0x08) != 0;
    age320 = 0;
  } else if (id == 0x0A6) {
    if (!ToyotaOk(0x0A6, b, 8))
      return;
    // Byte 2 is the brake amount [C]. The unit is not known.
    Param::SetInt(Param::GsBrkAmt, b[2]);
  } else if (id == 0x025) {
    // Not an OEM HV-ECU receive frame, and the 1.5 deg/bit scale is
    // [H], so this is the raw signed 12-bit count only.
    int raw = ((b[0] & 0x0F) << 8) | b[1];
    if ((raw & 0x800) != 0)
      raw -= 0x1000;
    Param::SetInt(Param::GsSteer, raw);
  }
}
