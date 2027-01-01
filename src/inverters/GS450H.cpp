/*
 * This file is part of the ZombieVerter project.
 *
 * Copyright (C) 2019-2022 Damien Maguire <info@evbmw.com>
 * Changes by Tom de Bree <tom@voltinflux.com> 2024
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

#include "inverters/GS450H.h"
#include "anain.h"
#include "hwinit.h"
#include "my_math.h"
#include "temp_meas.h"
#include "torque_stage.h"
#include "utils.h"
#include <libopencm3/cm3/nvic.h>
#include <libopencm3/stm32/dma.h>
#include <libopencm3/stm32/timer.h>
#include <libopencm3/stm32/usart.h>

#if defined(STM32F4)
/* USART2 on the F407 (RM0090 Table 42): TX is DMA1 stream 6, RX is
 * DMA1 stream 5, both request channel 4. Stream numbers are not the
 * F1 channel numbers. Stream 5 on this request is RX, not TX.
 */
#define GS450_DMA_TX DMA_STREAM6
#define GS450_DMA_RX DMA_STREAM5
#define GS450_DMA_IRQ_TX NVIC_DMA1_STREAM6_IRQ
#define GS450_DMA_IRQ_RX NVIC_DMA1_STREAM5_IRQ
#define GS450_PSIZE DMA_SxCR_PSIZE_8BIT
#define GS450_MSIZE DMA_SxCR_MSIZE_8BIT
#define GS450_PRI_TX DMA_SxCR_PL_MEDIUM
#define GS450_PRI_RX DMA_SxCR_PL_LOW
#else
#define GS450_DMA_TX DMA_CHANNEL7
#define GS450_DMA_RX DMA_CHANNEL6
#define GS450_DMA_IRQ_TX NVIC_DMA1_CHANNEL7_IRQ
#define GS450_DMA_IRQ_RX NVIC_DMA1_CHANNEL6_IRQ
#define GS450_PSIZE DMA_CCR_PSIZE_8BIT
#define GS450_MSIZE DMA_CCR_MSIZE_8BIT
#define GS450_PRI_TX DMA_CCR_PL_MEDIUM
#define GS450_PRI_RX DMA_CCR_PL_LOW
#endif

// DMA completion flags - must be volatile for ISR access
static volatile bool tx_complete_flag = false;
static volatile bool rx_complete_flag = false;

// Timeout and error tracking
static uint16_t rx_timeout = 0;
static const uint16_t RX_TIMEOUT_MS = 20; // 20ms timeout for inverter response
// GS450H with the link up: the MTH reply (100 bytes at 500 kbaud, about
// 2 ms, starting about 80 us after REQ falls) is complete well before the
// wait state. A reply still missing MTH_WAIT_MS later is a missed exchange
// at once, so 3 missed exchanges in a row (the feedback fault) are seen in
// about 3 frame periods instead of about 80 ms (Ian S-B). During link-up
// (setup frames) the long RX_TIMEOUT_MS wait is kept.
static const uint16_t MTH_WAIT_MS = 3;
static uint16_t consecutive_failures = 0;
static const uint16_t MAX_FAILURES = 10; // Enter safe mode after 10 failures

// Feedback fault for the drive-fault check (GS450H drive type only).
// Measured on the E39 logs LOG0009-LOG0017 (about 2.5 h): at most 1 missing
// MTH frame in a row and at most 2 checksum failures in a row. A fault is
// declared at 3 missing frames in a row, or 4 frames in a row not accepted
// for any reason (checksum, the MthGateEn data-ready check, or missing).
static const uint8_t FEEDBACK_MISSING_FRAMES = 3;
static const uint8_t FEEDBACK_FAULT_FAILURES = 4;
static uint8_t gs_missed_run = 0; // MTH frames missing in a row
static uint8_t gs_bad_run = 0;    // MTH frames not accepted in a row
// After the first MTH reply, inv_status stays 0 and ZV only sends running
// HTM frames. Key-off drops MREL and the MG-ECU powers down, but ZV stays
// up. The next key-on then gets running frames with no setup handshake, and
// the MG-ECU can run the boost converter even with HTM[60] bit 2 set. 16
// missed frames in a row is about 80-100 ms with the short MTH_WAIT_MS wait
// (a missed running exchange is about 6 ms), long enough that the MG-ECU
// has powered down rather than dropped a frame or two. Then inv_status goes
// back to 1 so the next power-up gets htm_data_setup again.
static const uint8_t GS_MTH_LOST_FRAMES = 16;

// Double buffering for DMA to prevent data corruption
static uint8_t rx_buffer_a[140];
static uint8_t rx_buffer_b[140];
static uint8_t *active_rx_buffer = rx_buffer_a;     // DMA writes here
static uint8_t *processing_rx_buffer = rx_buffer_b; // CPU reads here

// Inverter processing delay counter
static uint8_t inverter_delay_counter = 0;
// Prius (case 7) and GS300H (case 12) still wait this long. The GS450H
// path does not. OEM exchange 0x02FC2E is a 4-tick machine on the
// FA20/FA22 port with DMAC channels 0 and 4. CSIB1 is a separate 66+66
// on-board link and is not this frame.
static const uint8_t INVERTER_PROCESSING_TIME_MS =
    3; // Give inverter time to process

#define LOW_Gear 0
#define HIGH_Gear 1
#define AUTO_Gear 2

#define GS450H 1
#define PRIUS 2
#define IS300H 3

static uint8_t DriveType = 0;
static uint8_t htm_state = 0;
static uint8_t inv_status = 1; // must be 1 for gs450h and gs300h
uint16_t counter;
// static uint16_t htm_checksum; //superseded by Checksum function
static uint8_t frame_count;
static uint8_t GearSW;
static int16_t mg1_torque, mg2_torque, speedSum;
static bool statusInv = 0;
static bool TorqueCut, ShiftInit = 0;
static int8_t TorqueShiftRamp = 0;
static uint8_t speedSum2;
static uint8_t gearAct, gearReq, gearStep = 0;
// Torque last written to HTM 5-6 (MG1) and 26-27 (MG2). The SetTorque
// command is the other slot (11-12 / 32-33), matching the OEM pair.
static int16_t mg1_final = 0;
static int16_t mg2_final = 0;
// GS450H frames rejected by the uint16 checksum. Saturates at 65535.
static uint16_t mth_csum_errors = 0;
// Checksum-good GS450H frames whose MTH[81] bit 0 was clear. Saturates.
static uint16_t mth_gate_errors = 0;

static void dma_read(uint8_t *data, int size);
static void dma_write(const uint8_t *data, int size);

// DMA interrupt service routines
#if defined(STM32F4)
extern "C" void dma1_stream5_isr(void)
#else
extern "C" void dma1_channel6_isr(void)
#endif
{
  // RX DMA complete interrupt
  if (dma_get_interrupt_flag(DMA1, GS450_DMA_RX, DMA_TCIF)) {
    dma_clear_interrupt_flags(DMA1, GS450_DMA_RX, DMA_TCIF);
    rx_complete_flag = true;

    // Swap buffers to prevent corruption while processing
    uint8_t *temp = active_rx_buffer;
    active_rx_buffer = processing_rx_buffer;
    processing_rx_buffer = temp;
  }
}

#if defined(STM32F4)
extern "C" void dma1_stream6_isr(void)
#else
extern "C" void dma1_channel7_isr(void)
#endif
{
  // TX DMA complete interrupt
  if (dma_get_interrupt_flag(DMA1, GS450_DMA_TX, DMA_TCIF)) {
    dma_clear_interrupt_flags(DMA1, GS450_DMA_TX, DMA_TCIF);
    tx_complete_flag = true;
  }
}

// Helper function to check if the USART2 TX DMA is busy
static bool gs450_tx_dma_busy(void) {
#if defined(STM32F4)
  return (DMA_SCR(DMA1, GS450_DMA_TX) & DMA_SxCR_EN) != 0;
#else
  return (DMA_CCR(DMA1, GS450_DMA_TX) & DMA_CCR_EN) != 0;
#endif
}

// Helper function to verify MTH frame checksum
static int VerifyMTHChecksumNew(uint8_t *data, int length) {
  uint8_t checksum = 0;
  for (int i = 0; i < length - 1; i++)
    checksum += data[i];
  return (checksum == data[length - 1]);
}

// 80 bytes out and 100 bytes back in (with offset of 8 bytes.
static uint8_t mth_data[140];
static const uint8_t htm_data_setup[100] = {
    0, 0, 0,  0, 0, 0, 0, 0, 0, 0, 0,   0, 0, 0, 0,   0, 4, 0, 0,  0,
    0, 0, 0,  0, 0, 0, 0, 0, 0, 0, 0,   0, 0, 0, 0,   0, 0, 4, 0,  0,
    0, 0, 0,  0, 0, 0, 0, 0, 0, 0, 0,   0, 0, 0, 0,   0, 0, 0, 0,  0,
    4, 0, 25, 0, 0, 0, 0, 0, 0, 0, 128, 0, 0, 0, 128, 0, 0, 0, 37, 1};
// Byte 60 bit 2 (0x04) is the boost converter gate shutdown. It is held
// on permanently because the boost stage must never run on this conversion.
static uint8_t htm_data[105] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,   0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,   0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,   0, 0, 0, 0, 0, 0, 0, 0, 0,
    4, 0, 0, 0, 0, 0, 0, 0, 0, 0, 255, 0, 0, 0, 0, 0, 0, 0, 0, 0};
static const uint8_t htm_data_GS300H[105] = {
    0,   14, 0,   2,  0,  0,   0,   0,  0,   0,   0,  0, 0, 23, 0, 97, 0, 0,
    0,   0,  0,   0,  0,  248, 254, 8,  1,   0,   0,  0, 0, 0,  0, 22, 0, 0,
    0,   0,  0,   23, 0,  1,   0,   0,  0,   0,   0,  0, 0, 0,  0, 0,  0, 0,
    0,   0,  0,   0,  0,  0,   0,   0,  0,   0,   0,  0, 0, 0,  0, 4,  0, 0,
    0,   0,  0,   23, 0,  75,  22,  47, 250, 137, 14, 0, 0, 23, 0, 0,  0, 0,
    201, 0,  218, 0,  16, 0,   0,   0,  29,  0,   0,  0, 0, 0,  0};
static const uint8_t htm_data_Prius[100] = {
    0, 30,  0,  2,   0,  0,   0,   55,  0,  128, 254, 0,  0,   40, 0,   97, 0,
    0, 0,   0,  0,   0,  136, 249, 120, 6,  143, 255, 50, 255, 48, 255, 49, 0,
    0, 0,   48, 255, 43, 0,   1,   128, 0,  0,   0,   0,  0,   0,  0,   0,  0,
    0, 0,   0,  0,   0,  0,   0,   0,   0,  0,   0,   0,  0,   0,  0,   0,  4,
    0, 0,   0,  0,   40, 0,   75,  33,  68, 246, 51,  8,  0,   0,  40,  0,  0,
    0, 201, 0,  222, 0,  16,  0,   0,   0,  211, 40,  0,  0,   62, 15};

#if 0
// Not currently used
static uint8_t htm_data_setup_auris[100]= {0x00, 0x0E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x19, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x88, 0x00, 0x00, 0x00, 0xA0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x5F, 0x01};
#endif
/*
uint8_t htm_data_init[7][100]=
{
    {0,14,0,0,0,0,0,0,0,0,0,0,0,0,0,0,4,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,4,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,4,0,0,0,0,0,4,0,25,0,0,0,0,0,0,0,0,0,0,136,0,0,0,160,0,0,0,0,0,0,0,95,1},
    {0,14,0,0,0,0,0,0,0,0,0,0,0,0,0,0,4,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,4,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,4,0,0,0,0,0,4,0,25,0,0,0,0,0,0,0,0,0,0,136,0,0,0,160,0,0,0,0,0,0,0,95,1},
    {0,30,0,0,0,0,0,18,0,154,250,0,0,0,0,97,4,0,0,0,0,0,173,255,82,0,0,0,0,0,0,0,16,0,0,0,0,0,0,0,0,4,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,4,0,0,0,0,0,4,75,25,60,246,52,8,0,0,0,0,0,0,138,0,0,0,168,0,0,0,1,0,0,0,72,7},
    {0,30,0,0,0,0,0,18,0,154,250,0,0,0,0,97,4,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,16,0,0,0,0,0,0,0,0,4,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,4,0,0,0,0,0,4,75,25,60,246,52,8,0,0,0,0,0,0,138,0,0,0,168,0,0,0,2,0,0,0,75,5},
    {0,30,0,0,0,0,0,18,0,154,250,0,0,0,0,97,4,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,16,0,0,0,0,0,0,0,0,4,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,4,0,0,0,0,0,4,75,25,60,246,52,8,0,0,0,0,0,0,138,0,0,0,168,0,0,0,2,0,0,0,75,5},
    {0,30,0,0,0,0,0,18,0,154,250,0,0,255,0,97,4,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,16,0,0,0,0,0,255,0,0,4,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,4,0,0,0,0,255,4,73,25,60,246,52,8,0,0,255,0,0,0,138,0,0,0,168,0,0,0,3,0,0,0,70,9},
    {0,30,0,2,0,0,0,18,0,154,250,0,0,16,0,97,0,0,0,0,0,0,200,249,56,6,165,0,136,0,63,0,16,0,0,0,63,0,16,0,3,128,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,4,0,0,0,0,16,0,75,12,45,248,21,6,0,0,16,0,0,0,202,0,211,0,16,0,0,0,134,16,0,0,130,10}
};
*/
uint8_t htm_data_init[7][100] = {
    {0, 14, 0, 0, 0, 0, 0,   0, 0, 0, 0,   0, 0, 0, 0, 0,  4, 0, 0,  0,
     0, 0,  0, 0, 0, 0, 0,   0, 0, 0, 0,   0, 0, 0, 0, 0,  0, 0, 0,  0,
     0, 4,  0, 0, 0, 0, 0,   0, 0, 0, 0,   0, 0, 0, 0, 0,  0, 0, 0,  0,
     0, 0,  0, 0, 0, 0, 0,   4, 0, 0, 0,   0, 0, 4, 0, 25, 0, 0, 0,  0,
     0, 0,  0, 0, 0, 0, 136, 0, 0, 0, 160, 0, 0, 0, 0, 0,  0, 0, 95, 1},
    {0, 14, 0, 0, 0, 0, 0,   0, 0, 0, 0,   0, 0, 0, 0, 0,  4, 0, 0,  0,
     0, 0,  0, 0, 0, 0, 0,   0, 0, 0, 0,   0, 0, 0, 0, 0,  0, 0, 0,  0,
     0, 4,  0, 0, 0, 0, 0,   0, 0, 0, 0,   0, 0, 0, 0, 0,  0, 0, 0,  0,
     0, 0,  0, 0, 0, 0, 0,   4, 0, 0, 0,   0, 0, 4, 0, 25, 0, 0, 0,  0,
     0, 0,  0, 0, 0, 0, 136, 0, 0, 0, 160, 0, 0, 0, 0, 0,  0, 0, 95, 1},
    {0, 30,  0, 0, 0, 0,   0,   18, 0,  154, 250, 0, 0, 0,  0, 97, 4,
     0, 0,   0, 0, 0, 173, 255, 82, 0,  0,   0,   0, 0, 0,  0, 16, 0,
     0, 0,   0, 0, 0, 0,   0,   4,  0,  0,   0,   0, 0, 0,  0, 0,  0,
     0, 0,   0, 0, 0, 0,   0,   0,  0,  0,   0,   0, 0, 0,  0, 0,  4,
     0, 0,   0, 0, 0, 4,   75,  12, 60, 251, 52,  4, 0, 0,  0, 0,  0,
     0, 138, 0, 0, 0, 168, 0,   0,  0,  1,   0,   0, 0, 72, 7},
    {0, 30, 0, 0, 0, 0, 0,   18, 0, 154, 250, 0, 0,  0, 0,  97, 4,  0,   0,  0,
     0, 0,  0, 0, 0, 0, 0,   0,  0, 0,   0,   0, 16, 0, 0,  0,  0,  0,   0,  0,
     0, 4,  0, 0, 0, 0, 0,   0,  0, 0,   0,   0, 0,  0, 0,  0,  0,  0,   0,  0,
     0, 0,  0, 0, 0, 0, 0,   4,  0, 0,   0,   0, 0,  4, 75, 12, 60, 251, 52, 4,
     0, 0,  0, 0, 0, 0, 138, 0,  0, 0,   168, 0, 0,  0, 2,  0,  0,  0,   75, 5},
    {0, 30, 0, 0, 0, 0, 0,   18, 0, 154, 250, 0, 0,  0, 0,  97, 4,  0,   0,  0,
     0, 0,  0, 0, 0, 0, 0,   0,  0, 0,   0,   0, 16, 0, 0,  0,  0,  0,   0,  0,
     0, 4,  0, 0, 0, 0, 0,   0,  0, 0,   0,   0, 0,  0, 0,  0,  0,  0,   0,  0,
     0, 0,  0, 0, 0, 0, 0,   4,  0, 0,   0,   0, 0,  4, 75, 12, 60, 251, 52, 4,
     0, 0,  0, 0, 0, 0, 138, 0,  0, 0,   168, 0, 0,  0, 2,  0,  0,  0,   75, 5},
    {0, 30,  0, 0, 0,   0,   0,  18, 0,  154, 250, 0, 0, 255, 0,   97, 4,
     0, 0,   0, 0, 0,   0,   0,  0,  0,  0,   0,   0, 0, 0,   0,   16, 0,
     0, 0,   0, 0, 255, 0,   0,  4,  0,  0,   0,   0, 0, 0,   0,   0,  0,
     0, 0,   0, 0, 0,   0,   0,  0,  0,  0,   0,   0, 0, 0,   0,   0,  4,
     0, 0,   0, 0, 255, 4,   73, 12, 60, 251, 52,  4, 0, 0,   255, 0,  0,
     0, 138, 0, 0, 0,   168, 0,  0,  0,  3,   0,   0, 0, 70,  9},
    {0, 30,  0,  2,   0,  0,   0,   18,  0,  154, 250, 0,   0, 16,  0,  97, 0,
     0, 0,   0,  0,   0,  200, 249, 56,  6,  165, 0,   136, 0, 63,  0,  16, 0,
     0, 0,   63, 0,   16, 0,   3,   128, 0,  0,   0,   0,   0, 0,   0,  0,  0,
     0, 0,   0,  0,   0,  0,   0,   0,   0,  0,   0,   0,   0, 0,   0,  0,  4,
     0, 0,   0,  0,   16, 0,   75,  12,  45, 251, 21,  4,   0, 0,   16, 0,  0,
     0, 202, 0,  211, 0,  16,  0,   0,   0,  134, 16,  0,   0, 130, 10}};

uint8_t htm_data_Init_GS300H[6][105] = {
    {0, 14, 0, 0, 0, 0, 0,   0, 0, 0, 0,   0, 0, 0, 0, 0,  4, 0, 0, 0,  0,
     0, 0,  0, 0, 0, 0, 0,   0, 0, 0, 0,   0, 0, 0, 0, 0,  0, 0, 0, 0,  0,
     4, 0,  0, 0, 0, 0, 0,   0, 0, 0, 0,   0, 0, 0, 0, 0,  0, 0, 0, 0,  0,
     0, 0,  0, 0, 0, 0, 4,   0, 0, 0, 0,   0, 0, 4, 0, 25, 0, 0, 0, 0,  0,
     0, 0,  0, 0, 0, 0, 136, 0, 0, 0, 160, 0, 0, 0, 0, 0,  0, 0, 0, 95, 1},
    {0, 14, 0, 0, 0, 0, 0,   0, 0, 0, 0,   0, 0, 0, 0, 0,  4, 0, 0, 0,  0,
     0, 0,  0, 0, 0, 0, 0,   0, 0, 0, 0,   0, 0, 0, 0, 0,  0, 0, 0, 0,  0,
     4, 0,  0, 0, 0, 0, 0,   0, 0, 0, 0,   0, 0, 0, 0, 0,  0, 0, 0, 0,  0,
     0, 0,  0, 0, 0, 0, 4,   0, 0, 0, 0,   0, 0, 4, 0, 25, 0, 0, 0, 0,  0,
     0, 0,  0, 0, 0, 0, 136, 0, 0, 0, 160, 0, 0, 0, 0, 0,  0, 0, 0, 95, 1},
    {0,   14, 0, 0, 0,   0,   0,   0,   0,   0,   0,  0, 0, 0,   0, 97, 4, 0,
     0,   0,  0, 0, 0,   173, 255, 82,  0,   0,   0,  0, 0, 0,   0, 22, 0, 0,
     0,   0,  0, 0, 0,   0,   4,   0,   0,   0,   0,  0, 0, 0,   0, 0,  0, 0,
     0,   0,  0, 0, 0,   0,   0,   0,   0,   0,   0,  0, 0, 0,   0, 4,  0, 0,
     0,   0,  0, 0, 4,   75,  25,  212, 254, 210, 15, 0, 0, 0,   0, 0,  0, 0,
     137, 0,  0, 0, 168, 0,   0,   0,   1,   0,   0,  0, 0, 220, 6},
    {0,   14, 0, 0, 0,   0,   0,   0,   0,   0,   0,  0, 0, 0,   0, 97, 4, 0,
     0,   0,  0, 0, 0,   173, 255, 82,  0,   0,   0,  0, 0, 0,   0, 22, 0, 0,
     0,   0,  0, 0, 0,   0,   4,   0,   0,   0,   0,  0, 0, 0,   0, 0,  0, 0,
     0,   0,  0, 0, 0,   0,   0,   0,   0,   0,   0,  0, 0, 0,   0, 4,  0, 0,
     0,   0,  0, 0, 4,   75,  25,  212, 254, 210, 15, 0, 0, 0,   0, 0,  0, 0,
     137, 0,  0, 0, 168, 0,   0,   0,   1,   0,   0,  0, 0, 220, 6},
    {0,   14, 0, 0, 0,   0,  0,  0,   0,   0,   0,  0, 0, 0,   0, 97, 4, 0,
     0,   0,  0, 0, 0,   0,  0,  0,   0,   0,   0,  0, 0, 0,   0, 22, 0, 0,
     0,   0,  0, 0, 0,   0,  4,  0,   0,   0,   0,  0, 0, 0,   0, 0,  0, 0,
     0,   0,  0, 0, 0,   0,  0,  0,   0,   0,   0,  0, 0, 0,   0, 4,  0, 0,
     0,   0,  0, 0, 4,   75, 25, 212, 254, 190, 15, 0, 0, 0,   0, 0,  0, 0,
     137, 0,  0, 0, 168, 0,  0,  0,   2,   0,   0,  0, 0, 203, 4},
    {0,   14, 0, 0, 0,   0,  0,  0,   0,   0,   0,  0, 0, 0,   0, 97, 4, 0,
     0,   0,  0, 0, 0,   0,  0,  0,   0,   0,   0,  0, 0, 0,   0, 22, 0, 0,
     0,   0,  0, 0, 0,   0,  4,  0,   0,   0,   0,  0, 0, 0,   0, 0,  0, 0,
     0,   0,  0, 0, 0,   0,  0,  0,   0,   0,   0,  0, 0, 0,   0, 4,  0, 0,
     0,   0,  0, 0, 4,   75, 25, 212, 254, 190, 15, 0, 0, 0,   0, 0,  0, 0,
     137, 0,  0, 0, 168, 0,  0,  0,   2,   0,   0,  0, 0, 203, 4}};

void GS450HClass::SetTorque(float torquePercent) {
  uint8_t MotorActive = Param::GetInt(Param::MotActive);
  if (DriveType == GS450H) {
    GS450Hgear(); // check if we need to shift - can modify torque limits so
                  // needs to ran before calculating requests

    if (!TorqueCut) // Cut torque only when shifting for now
    {
      mg1_torque =
          (torquePercent * 4375) /
          100.0f; // mg1 does not need shifting !!!verify max allowed request

      torquePercent = TorqueShiftRamp * torquePercent *
                      0.01; // multiply by the torque ramp for when shifting
      scaledTorqueTarget =
          (torquePercent * 3500) / 100.0f; // !!!verify max allowed request
      mg2_torque = this->scaledTorqueTarget;
      // mg1_torque = ((mg2_torque*5)/4); //no need to shift

      if (ShiftInit == true && TorqueShiftRamp > 0) {
        TorqueShiftRamp -=
            (5 * Param::GetFloat(Param::throtramp)); // ramp down 5 x throtramp
        if (TorqueShiftRamp < 0) {
          TorqueShiftRamp = 0; // if we go below 0 force it to zero to signify
                               // finishing ramp down
        }
      }

      if (TorqueShiftRamp < 100 &&
          ShiftInit == false) // ramp torque back in after shifting - Note this
                              // also runs on first power on so theoretically
                              // reduced throttle on start
      {
        TorqueShiftRamp += Param::GetFloat(
            Param::throtramp); // ramp back in 5% every time this is ran, every
                               // 10ms - Increased from 10.
        if (TorqueShiftRamp > 100) {
          TorqueShiftRamp = 100; // keep it limited to 100
        }
      }

      if (gear == 0) //!!!Low gear
      {
        if (torquePercent < 0) {
          mg2_torque *= 0.5;
          mg1_torque *= 0.5;
        }
      }
    } else {
      mg2_torque = 0;
      mg1_torque = 0;
    }

    if (MotorActive == 0) // Both motors
    {
      if (scaledTorqueTarget < 0)
        mg1_torque = 0;
    } else if (MotorActive == 1) // Only Mg1 active
    {
      mg2_torque = 0;
    } else if (MotorActive == 2) // Only Mg2 active
    {
      mg1_torque = 0;
    } else if (MotorActive == 3) // MG1 only at high torque
    {
      mg1_torque = 0;
      if (torquePercent > 50) // only have MG1 active above 50%
      {
        mg1_torque = utils::change(torquePercent, 50, 100, 0, 4375);
      }
    }
  } else if (DriveType == PRIUS) {
    if (!TorqueCut) // should not trigger at all, only used for shifting GS450h
    {
      scaledTorqueTarget = (torquePercent * 3500) / 100.0f;
      mg2_torque = this->scaledTorqueTarget;
      mg1_torque = ((mg2_torque * 5) / 4);

      if (MotorActive == 0) // Both motors
      {
        if (scaledTorqueTarget < 0)
          mg1_torque = 0;
      } else if (MotorActive == 1) // Only Mg1 active
      {
        mg2_torque = 0;
      } else if (MotorActive == 2) // Only Mg2 active
      {
        mg1_torque = 0;
      }
    } else {
      mg2_torque = 0;
      mg1_torque = 0;
    }
  } else if (DriveType == IS300H) {
    if (!TorqueCut) // should not trigger at all, only used for shifting GS450h
    {
      scaledTorqueTarget = (torquePercent * 3500) / 100.0f;
      mg2_torque = this->scaledTorqueTarget;
      mg1_torque = ((mg2_torque * 5) / 4);

      if (MotorActive == 0) // Both motors
      {
        if (scaledTorqueTarget < 0)
          mg1_torque = 0;
      } else if (MotorActive == 1) // Only Mg1 active
      {
        mg2_torque = 0;
      } else if (MotorActive == 2) // Only Mg2 active
      {
        mg1_torque = 0;
      } else if (MotorActive == 3) // MG1 only at high torque
      {
        mg1_torque = 0;
        if (torquePercent > 50) // only have MG1 active above 50%
        {
          mg1_torque = utils::change(torquePercent, 50, 100, 0, 4375);
        }
      }
    } else {
      mg2_torque = 0;
      mg1_torque = 0;
    }
  }
}

float GS450HClass::GetMotorTemperature() {
  int tmpmg1 =
      AnaIn::MG1_Temp.Get(); // in the gs450h case we must read the analog temp
                             // values from sensors in the gearbox
  int tmpmg2 = AnaIn::MG2_Temp.Get();

  float t1 = (tmpmg1 * (-0.02058758)) +
             56.56512898; // Trying a best fit line approach.
  float t2 = (tmpmg2 * (-0.02058758)) + 56.56512898;
  ;
  float tmpm = MAX(t1, t2); // which ever is the hottest gets displayed

  return float(tmpm);
}

// 100 ms code
void GS450HClass::Task100Ms() {
  if (DriveType == GS450H) {
    GS450Houtput();
  }
}

void GS450HClass::GS450Hgear() //!!! should be ran every 10ms - ran before
                               //! calculating torque request
{
  // Param::SetInt(Param::InvStat, GS450HClass::statusFB()); //update inverter
  // status on web interface
  gear = (Param::GetInt(Param::Gear));

  if (gear == 2) //!!!Auto Shifting always start in low gear when powered on
  {
    if (gearAct == 0 &&
        mg2_speed > 7000) // Shift up when in low gear and mg2 is over 7000rpm
    {
      gearReq = 1;                               // request high gear
    } else if (gearAct == 1 && mg2_speed < 2000) // Shift down when in high gear
                                                 // and mg2 is under 8000rpm
    {
      gearReq = 0; // request high gear
    }

    if (gearAct != gearReq) // check if we need to shift gears
    {
      // TorqueCut = true; //Cut Torque to motor
      // TorqueShiftRamp = 0; //Zero torque Limiter
      ShiftInit = true;
      if (TorqueShiftRamp == 0) {
        gearStep++; // increase gearStep by 1 adds 10ms delay before shifting
      }
      if (gearStep == 4) // wait some cycles before changing
      {
        gear = gearReq; // change the outputs
      } else if (gearStep == 5) {
        gearAct = gearReq; // we have now shifted gear
        gearStep = 0;      // reset shift loop
        // TorqueCut = false;//allow torque again
        ShiftInit = false; // Allow troque ramping we are done shifting
      }
    } else // no shifting needed so gear should be gearAct
    {
      gear = gearAct;
      ShiftInit = false; // always force it into false when not trying to shift.
                         // In case of exiting shifting boundries during process
    }
  }

  if (gear == 1) //!!!High gear
  {
    DigIo::SP_out.Clear();
    DigIo::SL1_out.Clear();
    DigIo::SL2_out.Clear();
  }

  if (gear == 0) //!!!Low gear
  {
    DigIo::SP_out.Clear();
    DigIo::SL1_out.Set();
    DigIo::SL2_out.Set();
  }

  if (gear == 3) //!!!High in FWD and Low in REV - Jamie Jones special
  {
    int dir = Param::GetInt(Param::dir);
    if (dir == -1) // reverse go low
    {
      DigIo::SP_out.Clear();
      DigIo::SL1_out.Set();
      DigIo::SL2_out.Set();
    } else // go high
    {
      DigIo::SP_out.Clear();
      DigIo::SL1_out.Clear();
      DigIo::SL2_out.Clear();
    }
  }
}

void GS450HClass::GS450Houtput() //!!! should be ran every 10ms
{
  if (Param::GetInt(Param::opmode) == MOD_OFF) {
    utils::GS450hOilPump(0);
  }

  if (Param::GetInt(Param::opmode) == MOD_RUN) {
    Param::SetInt(
        Param::Gear1,
        DigIo::gear1_in.Get()); // update web interface with status of gearbox
                                // PB feedbacks for diag purposes.
    Param::SetInt(Param::Gear2, DigIo::gear2_in.Get());
    Param::SetInt(Param::Gear3, DigIo::gear3_in.Get());
    GearSW = ((!DigIo::gear3_in.Get() << 2) | (!DigIo::gear2_in.Get() << 1) |
              (!DigIo::gear1_in.Get()));
    if (GearSW == 6)
      Param::SetInt(Param::GearFB, LOW_Gear); // set low gear
    if (GearSW == 5)
      Param::SetInt(Param::GearFB, HIGH_Gear); // set high gear
    utils::GS450hOilPump(Param::GetInt(
        Param::OilPump)); // toyota hybrid oil pump pwm to run set point
  }
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Dilbert's code here
//////////////////////////////////////////////////////////////////////////////////////////////////////

void GS450HClass::SetPrius() {
  setTimerState(true); // start toyota timers
  if (htm_state < 5) {
    htm_state = 5;
    inv_status = 0; // must be 0 for prius
  }
  for (int i = 0; i < 100; i++)
    htm_data[i] = htm_data_Prius[i];
  DriveType = PRIUS;
}

void GS450HClass::SetGS450H() {
  setTimerState(true); // start toyota timers
  if (htm_state > 4) {
    htm_state = 0;
    inv_status = 1; // must be 1 for gs450h
  }
  // Don't carry a slewed command across an inverter re-select.
  mg1_final = 0;
  mg2_final = 0;
  DriveType = GS450H;
}

void GS450HClass::SetGS300H() {
  setTimerState(true); // start toyota timers
  if (htm_state < 10) {
    htm_state = 10;
  }
  inv_status = 0; // must be 0 for gs300h
  for (int i = 0; i < 105; i++)
    htm_data[i] = htm_data_GS300H[i];
  DriveType = IS300H;
}

uint8_t GS450HClass::VerifyMTHChecksum(uint16_t len) {

  uint16_t mth_checksum = 0;

  for (int i = 0; i < (len - 2); i++)
    mth_checksum += mth_data[i];

  if (mth_checksum == (mth_data[len - 2] | (mth_data[len - 1] << 8)))
    return 1;
  else
    return 0;
}

void GS450HClass::CalcHTMChecksum(uint16_t len) {
  uint16_t htm_checksum = 0;

  for (int i = 0; i < (len - 2); i++)
    htm_checksum += htm_data[i];
  htm_data[len - 2] = htm_checksum & 0xFF;
  htm_data[len - 1] = htm_checksum >> 8;
}

// OEM MTH checksum at 0x02FD0E, same uint16 little-endian sum the HTM
// writer uses at 0x02FEDA: bytes [0 .. len-3]. The old helper summed
// mth_data, which is only filled after a frame is accepted, so it was
// scoring the previous good frame.
static bool Gs450hMthChecksumOk(const uint8_t *data, uint16_t len) {
  uint16_t sum = 0;

  if (len < 2)
    return false;
  for (uint16_t i = 0; i < (uint16_t)(len - 2); i++)
    sum += data[i];
  return sum == (uint16_t)(data[len - 2] | (data[len - 1] << 8));
}

// GS450H take-up shaper. Softens the MG2 request when it leaves zero, so the
// first step on the wire is small like the OEM Lexus, instead of the 35 count
// (4.4 Nm) step ZV sends today. All values are HTM request counts (8 = 1 Nm),
// and one "frame" means 7 ms. The amounts are scaled by the real time
// between HTM frames, so a shorter frame does not make the shaper faster.
// The shaper runs ahead of the Gs2Slew / GsTqBand stage below.
//
// - Safety: if the pedal is released or the brake is pressed, drive torque
//   is cut to zero on this frame, in Drive and in Reverse. No ease, no
//   smoother and no hold may keep it. The VCU multiplies the request by
//   Param::dir before SetTorque(), so in Reverse the drive request is
//   negative and regen (if any) is positive. The zero hold afterwards only
//   delays the next torque (regen or a new press), never this cut.
// - Inside GsTakeupBand, regen heading for zero, and the regen side of a
//   reversal, ease toward zero exponentially like the OEM demand lag: each
//   frame closes GsZeroEase/1000 of the remaining gap. 110 = 11 % per 7 ms
//   frame, about the OEM 128/1000 per 8.19 ms (tau 60 ms).
// - A final exponential smoother with the same fraction rounds off the small
//   steps of the regen fade. It never smooths a fall of drive torque and
//   never lets drive output sit beyond a lower driver target.
//
//   GsTakeup, GsZeroEase and GsZeroHold all 0 switches the whole shaper off,
//   smoother included (the request is passed through).
//   GsTakeupAcc  = how much the allowed rise grows each frame while the output
//                  is below GsTakeupBand. The allowed rise starts at 0, so the
//                  output leaves zero gently, then speeds up.
//   GsTakeup     = the most the output may rise per frame. Above GsTakeupBand
//                  the allowed rise stays at this value.
//   GsZeroEase   = fraction of the remaining gap closed each frame, in
//                  1/1000 (110 = 11 %). 0 = no easing and no smoother.
//   GsZeroHold   = after the output reaches zero, stay at zero this long (ms)
//                  even if the request has already gone the other way. This
//                  is what stops a 5 Hz re-arm. Trial default 250 ms, about
//                  the OEM 0.25 s zero hold, not a measured limiter value.
//                  After a drive-torque cut (lift-off or brake) the hold is
//                  only armed when MG2 is below 400 rpm. Above that the cut is
//                  the same, but the request may restart as soon as the target
//                  is drive again. Holds after regen reaches zero are
//                  unchanged.
static int32_t takeup_out_x100 = 0;  // shaped MG2 request, counts x100
static int32_t takeup_rate_x100 = 0; // allowed rise per frame, counts x100
static int16_t takeup_hold_ms = 0;   // time left of the zero hold
// MG2 rpm below which a drive cut arms the zero hold.
#define GS_HOLD_LASH_RPM 400
static bool takeup_commit = false;  // regen easing to zero; do not re-arm yet
static int32_t smooth_x100 = 0;     // final smoother state, counts x100
static uint16_t takeup_ms = 0;      // millisecond counter, from Task1Ms()
static uint16_t takeup_last_ms = 0; // counter value at the previous HTM frame
static uint16_t takeup_dt_ms = 0;   // measured time between the last two frames

// Move value a fraction (frac/1000 per 7 ms) of the way toward goal.
// If the step rounds to nothing, go straight to the goal, so the ease always
// reaches exactly zero and the zero hold can start.
static int32_t ExpToward(int32_t value, int32_t goal, int frac, uint16_t dt) {
  int64_t gap = (int64_t)goal - value;
  int64_t delta = gap * frac * dt / 7000;
  if (delta == 0 && gap != 0 && dt > 0)
    return goal;
  value += (int32_t)delta;
  if (ABS(goal - value) <= 200) // within 2 counts
    value = goal;
  return value;
}

// DriveSign: same sign the VCU applies to the request (Param::dir).
//  +1 Drive, -1 Reverse, 0 Neutral or Park (no selected drive direction).
static int DriveSign() {
  int dir = Param::GetInt(Param::dir);
  if (dir < 0)
    return -1;
  if (dir == 1)
    return 1;
  return 0;
}

static bool IsDriveVal(int32_t val, int dsgn) {
  if (dsgn < 0)
    return val < 0;
  if (dsgn > 0)
    return val > 0;
  return val != 0; // no gear: any leftover is treated as drive
}

static bool PedalReleased(int16_t target, int dsgn) {
  if (dsgn < 0)
    return target >= 0; // Reverse: 0 or positive (regen) means the pedal is up
  if (dsgn > 0)
    return target <= 0;
  return target == 0;
}

// Final smoother. Rounds off regen steps. Drive torque is never held
// beyond the shaped value, and never beyond a lower driver target.
static int16_t SmoothMg2(int16_t shaped, int16_t target, bool brake, int frac,
                         uint16_t dt, int dsgn) {
  if (frac <= 0) {
    smooth_x100 = (int32_t)shaped * 100;
    return shaped;
  }
  // Only regen and zero are smoothed. Drive torque passes straight through,
  // so the growing take-up ramp is unchanged.
  if (IsDriveVal(shaped, dsgn) || IsDriveVal(smooth_x100, dsgn)) {
    smooth_x100 = (int32_t)shaped * 100;
  } else {
    smooth_x100 = ExpToward(smooth_x100, (int32_t)shaped * 100, frac, dt);
  }

  // Safety: no drive torque once the driver has let go or is braking.
  if ((PedalReleased(target, dsgn) || brake) && IsDriveVal(smooth_x100, dsgn))
    smooth_x100 = 0;
  // A falling drive request is followed straight away.
  if (IsDriveVal(smooth_x100, dsgn)) {
    if (dsgn < 0) {
      if (shaped <= 0 && smooth_x100 < (int32_t)shaped * 100)
        smooth_x100 = (int32_t)shaped * 100;
      if (target < 0 && smooth_x100 < (int32_t)target * 100)
        smooth_x100 = (int32_t)target * 100;
    } else {
      if (shaped >= 0 && smooth_x100 > (int32_t)shaped * 100)
        smooth_x100 = (int32_t)shaped * 100;
      if (target > 0 && smooth_x100 > (int32_t)target * 100)
        smooth_x100 = (int32_t)target * 100;
    }
  }

  return (int16_t)(smooth_x100 / 100);
}

static int16_t ShapeMg2Takeup(int16_t target, int16_t mg2Rpm) {
  int step = Param::GetInt(Param::GsTakeup);
  int zeroEase = Param::GetInt(Param::GsZeroEase);
  int zeroHold = Param::GetInt(Param::GsZeroHold);
  bool brake = Param::GetBool(Param::din_brake);
  int dsgn = DriveSign();
  uint16_t now = takeup_ms;
  uint16_t dt = (uint16_t)(now - takeup_last_ms);
  takeup_last_ms = now;
  takeup_dt_ms = dt; // also used by the lift-off limit in Gs450hShapeTorque

  // The take-up shaper is also off while the global torque stage is on:
  // the stage already shapes the request, and two shapers in a row would
  // stretch a lift-off past the stage's 70 ms (Ian IR-5, item 6).
  if ((step == 0 && zeroEase == 0 && zeroHold == 0) || TorqueStage::Enabled()) {
    // Shaper off: pass the request straight through.
    takeup_out_x100 = target * 100;
    takeup_rate_x100 = 0;
    takeup_hold_ms = 0;
    takeup_commit = false;
    smooth_x100 = (int32_t)target * 100;
    return target;
  }

  int accel_x100 = (int)(Param::GetFloat(Param::GsTakeupAcc) * 100.0f);
  int band = Param::GetInt(Param::GsTakeupBand);

  // Scale the per-frame amounts by the time since the last frame. A long gap
  // (idle frames every 27 ms) is limited to two frames so it cannot jump.
  if (dt > 14)
    dt = 14;
  int32_t scale = dt * 100 / 7; // 100 = one 7 ms frame

  int32_t shaped_x100;
  bool done = false;

  // 0. Safety: drive torque (positive in Drive, negative in Reverse)
  //    is cut to zero this frame when the pedal is released or the brake is
  //    pressed. Neutral and Park cut any leftover of either sign.
  if ((PedalReleased(target, dsgn) || brake) &&
      IsDriveVal(takeup_out_x100, dsgn)) {
    takeup_out_x100 = 0;
    takeup_rate_x100 = 0;
    takeup_commit = false;
    // The zero hold only exists to stop the gear lash rocking near standstill.
    // At speed it is not needed, and after a one-frame dip of the request (the
    // 5 Hz speed ring in the regen taper) it turned a 50 ms blip into a 250 ms
    // torque hole and a fresh take-up. So arm it only below GS_HOLD_LASH_RPM.
    // It only delays the next torque, never this cut.
    takeup_hold_ms = (ABS(mg2Rpm) < GS_HOLD_LASH_RPM) ? zeroHold : 0;
    shaped_x100 = 0;
    done = true;
  }

  // 1. Zero hold. Stay at zero even if the request has already changed sign,
  //    so a 5 Hz flip cannot start a new take-up until the hold has finished.
  if (!done && takeup_hold_ms > 0) {
    takeup_hold_ms -= dt;
    if (takeup_hold_ms > 0) {
      takeup_out_x100 = 0;
      takeup_rate_x100 = 0;
      shaped_x100 = 0;
      done = true;
    } else {
      takeup_hold_ms = 0;
      takeup_commit = false;
    }
  }

  if (!done) {
    int32_t out = takeup_out_x100 / 100; // truncates toward zero
    int32_t band100 = (int32_t)band * 100;
    int32_t out_x100 = takeup_out_x100;
    int32_t tgt_x100 = (int32_t)target * 100;
    bool towardZeroSameSide =
        (out_x100 > 0 && tgt_x100 >= 0 && tgt_x100 < out_x100) ||
        (out_x100 < 0 && tgt_x100 <= 0 && tgt_x100 > out_x100);
    bool opposite =
        (out_x100 > 0 && tgt_x100 < 0) || (out_x100 < 0 && tgt_x100 > 0);

    // 2. Outside the band. Drive output heading down: follow the request
    //    straight away (the safety cut above already dealt with a released
    //    pedal or the brake). Regen heading for zero or reversing: drop to
    //    the band edge, then ease inside the band.
    if (ABS(out) > band && (towardZeroSameSide || opposite)) {
      takeup_rate_x100 = 0;
      if (IsDriveVal(out_x100, dsgn) || (!opposite && target != 0)) {
        out_x100 = tgt_x100;
        takeup_out_x100 = out_x100;
        takeup_commit = false;
        shaped_x100 = out_x100;
        done = true;
      } else {
        out_x100 = (out_x100 > 0) ? band100 : -band100;
        takeup_out_x100 = out_x100;
        out = takeup_out_x100 / 100;
        // Fall through to the in-band ease below.
      }
    }

    // 3. In-band. Drive output heading down to a still-drive request:
    //    follow it straight away. Regen heading for zero, or the regen side
    //    of a reversal: exponential ease toward zero.
    if (!done && ((takeup_commit && out_x100 != 0) ||
                  ((towardZeroSameSide || opposite) && ABS(out) <= band))) {
      if (IsDriveVal(out_x100, dsgn) && !opposite) {
        out_x100 = tgt_x100;
        takeup_commit = false;
      } else if (zeroEase > 0) {
        if (target == 0 || opposite)
          takeup_commit = true;
        int32_t goal = 0;
        // Regen reduced but not to zero: ease to the request.
        if (!takeup_commit && !IsDriveVal(tgt_x100, dsgn) && target != 0)
          goal = tgt_x100;
        out_x100 = ExpToward(out_x100, goal, zeroEase, dt);
      } else {
        out_x100 = (opposite || takeup_commit) ? 0 : tgt_x100;
      }
      takeup_rate_x100 = 0;
      takeup_out_x100 = out_x100;
      if (out_x100 == 0 && (target == 0 || opposite || takeup_commit)) {
        takeup_hold_ms = zeroHold;
        if (zeroHold <= 0)
          takeup_commit = false;
      }
      shaped_x100 = out_x100;
      done = true;
    }

    // 4. Moving away from zero: limited rise (grows up to GsTakeup).
    if (!done) {
      if (step == 0) {
        // Take-up limiting off (only the easing / hold is on): follow.
        out_x100 = tgt_x100;
      } else if (accel_x100 == 0) {
        // No soft start: use the plain GsTakeup rise limit from the first
        // frame.
        takeup_rate_x100 = step * 100;
        int32_t inc = takeup_rate_x100 * scale / 100;
        if (tgt_x100 > out_x100)
          out_x100 = MIN(tgt_x100, out_x100 + inc);
        else if (tgt_x100 < out_x100)
          out_x100 = MAX(tgt_x100, out_x100 - inc);
      } else {
        if (ABS(out) < band)
          takeup_rate_x100 += accel_x100 * scale / 100;
        else
          takeup_rate_x100 = step * 100;
        if (takeup_rate_x100 > step * 100)
          takeup_rate_x100 = step * 100;

        int32_t inc = takeup_rate_x100 * scale / 100;
        if (tgt_x100 > out_x100)
          out_x100 = MIN(tgt_x100, out_x100 + inc);
        else if (tgt_x100 < out_x100)
          out_x100 = MAX(tgt_x100, out_x100 - inc);
      }

      // Safety: outside the band, never hold more than the unshaped request
      // in the same direction.
      if (ABS(out_x100 / 100) > band) {
        if (tgt_x100 >= 0 && out_x100 > tgt_x100)
          out_x100 = tgt_x100;
        else if (tgt_x100 <= 0 && out_x100 < tgt_x100)
          out_x100 = tgt_x100;
      }

      if (out_x100 == 0)
        takeup_rate_x100 = 0;
      takeup_out_x100 = out_x100;
      shaped_x100 = out_x100;
    }
  }

  return SmoothMg2((int16_t)(shaped_x100 / 100), target, brake, zeroEase, dt,
                   dsgn);
}

// True when any of the take-up shaper params is set.
static bool TakeupShaperOn() {
  return Param::GetInt(Param::GsTakeup) != 0 ||
         Param::GetInt(Param::GsZeroEase) != 0 ||
         Param::GetInt(Param::GsZeroHold) != 0;
}

// Never more drive torque than the shaped request: drive goes to zero once
// the shaped value is zero or regen, and down to it when it is lower.
static int16_t LimitDrive(int16_t now, int16_t shaped, int dsgn) {
  if (!IsDriveVal(now, dsgn))
    return now;
  if (!IsDriveVal(shaped, dsgn))
    return 0;
  if (ABS(shaped) < ABS(now))
    return shaped;
  return now;
}

// Lift-off rule (Damien): once the request is 0 or regen (pedal lifted, or
// backed off into the regen zone) while drive torque is still on the wire,
// that drive torque must fall at least as fast as an exponential with a
// 70 ms time constant from the level at the lift, never rise, and be exactly
// 0 by 300 ms after the lift.
#define GS_LIFT_TAU_MS 70
#define GS_LIFT_MAX_MS 300
// Brake: cut at once on a press, but only let drive torque back once the
// brake input has been clear for this many frames in a row (about 12-20 ms),
// so a one-frame glitch on the brake input cannot kick the driveline.
#define GS_BRAKE_CLEAR_FRAMES 3
static int gs_last_dsgn = 0;    // drive direction on the previous frame
static bool gs_lift_on = false; // a lift-off fall of drive torque is running
static uint16_t gs_lift_ms = 0; // time since that fall started
static uint8_t gs_brake_clear = GS_BRAKE_CLEAR_FRAMES + 1; // clear frames

// Limit "now" (the slewed value) so that drive torque is at least
// dt/70 of the way lower than "prev" (last frame's value). Each frame then
// keeps at or below the 70 ms exponential (1 - x is never above e^-x),
// whatever the frame time. Only ever lowers drive torque, never raises it.
static int16_t GsLiftLimit(int16_t prev, int16_t now, int dsgn, uint16_t dt) {
  int32_t mag = ABS((int32_t)prev);

  if (!IsDriveVal(now, dsgn))
    return now;
  if (dt > GS_LIFT_TAU_MS) // a long gap: the curve is already below 37 %
    dt = GS_LIFT_TAU_MS;   // (and this keeps mag * dt from overflowing)
  mag -= (mag * dt + GS_LIFT_TAU_MS - 1) / GS_LIFT_TAU_MS; // rounded up
  if (mag < 0)
    mag = 0;
  if (ABS((int32_t)now) > mag)
    return (int16_t)(dsgn < 0 ? -mag : mag);
  return now;
}

static int16_t GsStepToward(int16_t now, int16_t target, int step) {
  int32_t delta;

  if (step < 1)
    step = 1;
  delta = (int32_t)target - (int32_t)now;
  if (delta > step)
    delta = step;
  else if (delta < -(int32_t)step)
    delta = -(int32_t)step;
  return (int16_t)((int32_t)now + delta);
}

// GsTqBand 0 leaves the command alone. OEM's +/-160 band is at 0x082946
// and 0x082D36, next to a creep bias (gp-664, 0x082D88) that is only [I]
// and would roll the car with the pedal up, so that bias is not applied.
static int16_t GsDeadband(int16_t target) {
  int band = Param::GetInt(Param::GsTqBand);

  if (band > 0 && target > -band && target < band)
    return 0;
  return target;
}

static void PutLeI16(uint8_t *p, int16_t v) {
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)((uint16_t)v >> 8);
}

// finalOut is what goes in the "after the limiter" slot. slotOut is the
// pre-limiter command. Both are 0 immediately when the inverter is not
// in RUN, torque is cut for a shift, or the direction is neutral/park.
static void Gs450hShapeTorque(int16_t *final1, int16_t *final2, int16_t *slot1,
                              int16_t *slot2, int16_t mg2Rpm) {
  int dir = Param::GetInt(Param::dir);
  // utils::ForceCut: the throttle code forced torque to 0 because of a fault
  // (pot out of range, bad pot mode, not in RUN), so cut on this frame too.
  bool forceOff = TorqueCut || utils::ForceCut ||
                  (Param::GetInt(Param::opmode) != MOD_RUN) || dir == 0 ||
                  dir == 2;
  int step1 = Param::GetInt(Param::Gs1Slew);
  int step2 = Param::GetInt(Param::Gs2Slew);
  int flagStep = Param::GetInt(Param::GsFlagStep);
  int16_t cmd1;
  int16_t cmd2;
  // MG2 take-up shaper (off by default). It runs every frame so its timing
  // stays right; while torque is forced off it is given a zero request.
  int16_t mg2_shaped = ShapeMg2Takeup(forceOff ? 0 : mg2_torque, mg2Rpm);

  if (forceOff) {
    mg1_final = 0;
    mg2_final = 0;
    gs_last_dsgn = DriveSign(); // so Neutral -> Drive is not a "change"
    gs_lift_on = false;
    *slot1 = 0;
    *slot2 = 0;
    *final1 = 0;
    *final2 = 0;
    return;
  }

  // Inverter-requested clamp. MTH[21].6 -> MG1 (0x080AF4), MTH[53].6 ->
  // MG2 (0x0830C0). OEM limits the change to +/-128 in the units it
  // shifts >>2 before packing. These counts are the wire values, and
  // 128 is the constant in the firmware. The wire step may be +/-32 [I];
  // GsFlagStep is the knob for that.
  if ((mth_data[21] & 0x40) != 0 && flagStep < step1)
    step1 = flagStep;
  if ((mth_data[53] & 0x40) != 0 && flagStep < step2)
    step2 = flagStep;

  // MG2 base ramp is 26/29/53/54 per tick (0x082C32). MG1 is +/-64
  // (0x080A98). The later 0x077AE2 limiter (8800 / 3648) is much wider,
  // so these defaults are the low-speed steps. Counts match the numbers
  // SetTorque already writes; a step of 4000 is effectively no slew.
  cmd1 = GsDeadband(mg1_torque);
  cmd2 = GsDeadband(mg2_shaped);
  *slot1 = mg1_torque;
  *slot2 = mg2_shaped;
  int dsgn = DriveSign();
  // Safety: a direct Drive <-> Reverse change (no Neutral in between) clears
  // both slew states on this frame, so no torque for the old direction is
  // left on the wire. The new direction then builds from 0 at the normal
  // slew. (Neutral and Park are already cut by forceOff above.)
  if (dsgn != gs_last_dsgn) {
    mg1_final = 0;
    mg2_final = 0;
    gs_lift_on = false;
  }
  gs_last_dsgn = dsgn;
  // With the take-up shaper on, the slew must not keep drive torque that
  // the shaper has already cut or lowered (pedal released, brake pressed).
  // With the global torque stage on, the same goes for both motors: the
  // stage has already shaped every drive fall, so the wire follows a fall
  // at once instead of walking it down at Gs1Slew / Gs2Slew. Rises and
  // regen still go through the slew (Ian IR-5, items 4 and 5). This comes
  // before prev1/prev2 are taken: LimitDrive only ever lowers drive.
  if (TakeupShaperOn() || TorqueStage::Enabled())
    mg2_final = LimitDrive(mg2_final, mg2_shaped, dsgn);
  if (TorqueStage::Enabled())
    mg1_final = LimitDrive(mg1_final, cmd1, dsgn);
  int16_t prev1 = mg1_final;
  int16_t prev2 = mg2_final;
  mg1_final = GsStepToward(mg1_final, cmd1, step1);
  mg2_final = GsStepToward(mg2_final, cmd2, step2);
  // Safety, lift-off: when a motor's request is <= 0 in the drive direction
  // (0 or regen) but drive torque is still on the wire, it falls each frame by
  // the bigger of its slew step and the 70 ms exponential step for the measured
  // frame time. From 300 ms after the lift it is 0. Below about 120 Nm (4 ms
  // frames; about 70 Nm at 7 ms frames) the slew step is already the bigger
  // one, so small lift-offs are unchanged. A new press ends the lift, and
  // the rise is slewed as before.
  bool lift1 = PedalReleased(cmd1, dsgn) && IsDriveVal(mg1_final, dsgn);
  bool lift2 = PedalReleased(cmd2, dsgn) && IsDriveVal(mg2_final, dsgn);
  if (lift1 || lift2) {
    // Time since the lift, counting this frame's time too, so the 300 ms
    // backstop runs from the lift itself. At least 1 ms per frame, so the
    // backstop still runs out even if the millisecond counter were to stop.
    uint16_t liftDt = (takeup_dt_ms > 0) ? takeup_dt_ms : 1;
    if (!gs_lift_on) {
      gs_lift_on = true;
      gs_lift_ms = liftDt;
    } else if (gs_lift_ms < GS_LIFT_MAX_MS) {
      gs_lift_ms += liftDt;
    }
    if (lift1)
      mg1_final = (gs_lift_ms >= GS_LIFT_MAX_MS)
                      ? 0
                      : GsLiftLimit(prev1, mg1_final, dsgn, takeup_dt_ms);
    if (lift2)
      mg2_final = (gs_lift_ms >= GS_LIFT_MAX_MS)
                      ? 0
                      : GsLiftLimit(prev2, mg2_final, dsgn, takeup_dt_ms);
  } else {
    gs_lift_on = false;
  }
  // Safety, with every setting (take-up shaper on or off): when the brake is
  // pressed, no drive torque goes out on this frame. Without this, Gs1Slew /
  // Gs2Slew would walk drive torque down a step per frame (54 counts =
  // 6.75 Nm for MG2), so after a brake press with the pedal still down a
  // high drive request stayed on the wire for over 0.1 s. Regen still
  // builds up at the normal slew rate from zero. Roll-back "flip" torque
  // (drive-signed torque that slows the car rolling the wrong way) is cut
  // too while the brake is on: the friction brake holds the car.
  // Faults, shifts, Neutral and Park are already cut at once by forceOff.
  if (Param::GetBool(Param::din_brake))
    gs_brake_clear = 0;
  else if (gs_brake_clear <= GS_BRAKE_CLEAR_FRAMES)
    gs_brake_clear++;
  if (gs_brake_clear <= GS_BRAKE_CLEAR_FRAMES) {
    if (IsDriveVal(mg1_final, dsgn))
      mg1_final = 0;
    if (IsDriveVal(mg2_final, dsgn))
      mg2_final = 0;
  }
  *final1 = mg1_final;
  *final2 = mg2_final;
}

void GS450HClass::Gs450hPackHtm() {
  int16_t mg1Wire;
  int16_t mg2Wire;
  int16_t mg1Slot;
  int16_t mg2Slot;

  Gs450hShapeTorque(&mg1Wire, &mg2Wire, &mg1Slot, &mg2Slot, mg2_speed);

  speedSum = mg2_speed + mg1_speed;
  speedSum /= 113;
  speedSum2 = speedSum;
  htm_data[0] = speedSum2;

  // TODO(sync note section 8, items 6-8 and 10): not changed.
  // 18-21 stay 0. OEM's MG2 limits come from 0x079F46; a guessed
  // limit could clamp drive torque, and the scale is not confirmed.
  // 63-66 stay -5000 / 27500. OEM moves these and keeps a 500 floor
  // (0x079AAC). The running values were not logged.
  // 75-76 stay mg1_torque*4. OEM stores an MG2 Q12 ratio there
  // (0x079F76), not MG1.
  // Bytes 1, 15-17, 36-38, 62, 71-74 and 77 stay at the existing
  // constants. HTM[0] stays (mg1+mg2)/113.
  // Byte 60 bit 2 is the boost converter gate shutdown. Hold it on
  // permanently because the boost stage must never run on this conversion.
  htm_data[60] |= 0x04;
  // TODO(S-box): do not move 56-57 onto 28-29, do not treat byte 31 as
  // the high half of 30-31, and do not rewrite byte 70. That reading
  // of halfwords 0x30014, 0x30032, 0x30052, 0x3015A, 0x3017A and
  // 0x3019E (sst.h that might be sst.b) is unconfirmed until the
  // descrambler S-box is corrected. Those bytes stay as this frame
  // already sends them.
  htm_data[75] = (mg1_torque * 4) & 0xFF;
  htm_data[76] = ((mg1_torque * 4) >> 8) & 0xFF;

  // MG1 final is 5-6, target is 11-12 (OEM 0x034DEE / 0x034E02).
  // Negative is still forward.
  PutLeI16(&htm_data[5], (int16_t)(-mg1Wire));
  PutLeI16(&htm_data[11], (int16_t)(-mg1Slot));

  // MG2 final is 26-27, target is 32-33 (OEM 0x034EA0 / 0x034EB6).
  PutLeI16(&htm_data[26], mg2Wire);
  PutLeI16(&htm_data[32], mg2Slot);

  htm_data[63] = (-5000) & 0xFF; // regen ability of battery
  htm_data[64] = ((-5000) >> 8);

  htm_data[65] = (27500) & 0xFF; // discharge ability of battery
  htm_data[66] = ((27500) >> 8);

  Param::SetInt(Param::MG1Raw, htm_data[5] | (htm_data[6] << 8));
  Param::SetInt(Param::MG1Raw2, htm_data[75] | (htm_data[76] << 8));
  Param::SetInt(Param::MG2Raw, htm_data[26] | (htm_data[27] << 8));

  CalcHTMChecksum(80);

  if (counter > 100)
    counter = 0;
  else
    counter++;
}

void GS450HClass::Task1Ms() {
  // Update debug parameters
  Param::SetInt(Param::DMA_RxComplete, rx_complete_flag ? 1 : 0);
  Param::SetInt(Param::DMA_TxComplete, tx_complete_flag ? 1 : 0);
  Param::SetInt(Param::DMA_RxTimeout, rx_timeout);
  Param::SetInt(Param::DMA_ConsecFail, consecutive_failures);
  Param::SetInt(Param::HTM_State, htm_state);
  Param::SetInt(Param::MthChkErr, mth_csum_errors);
  Param::SetInt(Param::MthGateErr, mth_gate_errors);

  takeup_ms++; // millisecond counter for the take-up shaper

  switch (htm_state) {
  case 0:
    // Start DMA read using double buffer - DMA writes to active_rx_buffer, we
    // process from processing_rx_buffer
    rx_complete_flag = false;
    rx_timeout = 0;
    dma_read(active_rx_buffer, 100);
    DigIo::req_out
        .Clear(); // HAL_GPIO_WritePin(HTM_SYNC_GPIO_Port, HTM_SYNC_Pin, 0);
    htm_state++;
    break;
  case 1:
    DigIo::req_out
        .Set(); // HAL_GPIO_WritePin(HTM_SYNC_GPIO_Port, HTM_SYNC_Pin, 1);

    // Wait for next TIM2 update event (start of new clock period = rising edge)
    while (!(TIM_SR(TIM2) & TIM_SR_UIF)) {
      // Wait for TIM2 update flag - indicates start of new CLK period
    }
    TIM_SR(TIM2) &= ~TIM_SR_UIF; // Clear the flag

    // Now start DMA synchronized to the rising edge of CLK
    // Only transmit if previous TX completed (checked via flag or channel not
    // busy)
    if (inv_status == 0) {
      if (tx_complete_flag || !gs450_tx_dma_busy()) {
        tx_complete_flag = false;
        // Byte 60 bit 2 is the boost converter gate shutdown. Hold it on
        // permanently because the boost stage must never run on this
        // conversion. Recalc the checksum so a late re-assert still matches the
        // frame.
        htm_data[60] |= 0x04;
        CalcHTMChecksum(80);
        dma_write(htm_data, 80);
      }
    } else {
      tx_complete_flag = false;
      dma_write(htm_data_setup, 80);
      if (processing_rx_buffer[1] != 0)
        inv_status--; // Use processing buffer
      if (processing_rx_buffer[1] == 0)
        inv_status = 1;
    }
    // Skip the 3 ms pause. Case 3 waits on the DMA flag, so the
    // exchange lands near the OEM 4 ms at 0x02FC2E (arm, send, RX done
    // + build). Lengths stay 80 out / 100 in and REQ polarity is
    // unchanged. TIM2 and the USART stay at the existing 500 kHz, and
    // the bit order is unchanged. The OEM clock is the FA20/FA22 port,
    // not CSIB1, and it has not been measured on this harness.
    htm_state = 3;
    break;
  case 2:
    // Not used by GS450H any more. One tick, then the RX check, so a
    // stale state cannot stick. Prius uses case 7 for this pause.
    inverter_delay_counter = 0;
    htm_state = 3;
    break;
  case 3:
    // Wait for RX completion with timeout
    if (rx_complete_flag) {
      rx_complete_flag = false;
      // Score the buffer the DMA just filled. OEM accepts the uint16
      // sum (0x02FD0E) and then MTH[81] bit 0 (0x02FD42). The 8-bit
      // alternative is not used on this path. A reject keeps the last
      // good speeds, temps and voltage.
      bool accept = Gs450hMthChecksumOk(processing_rx_buffer, 100);
      if (!accept) {
        if (mth_csum_errors < 65535)
          mth_csum_errors++;
      } else if ((processing_rx_buffer[81] & 0x01) == 0) {
        // Count every checksum-good frame the OEM would still drop.
        // MthGateEn defaults off, so the first car test only counts.
        if (mth_gate_errors < 65535)
          mth_gate_errors++;
        if (Param::GetBool(Param::MthGateEn))
          accept = false;
      }
      gs_missed_run = 0; // a frame came in, good or not
      if (!accept && gs_bad_run < 255)
        gs_bad_run++;
      if (accept) {
        consecutive_failures = 0;
        gs_bad_run = 0;
        statusInv = 1;
        dc_bus_voltage =
            ((processing_rx_buffer[84] | processing_rx_buffer[85] << 8) / 2);
        temp_inv_water = int8_t(processing_rx_buffer[42]);
        temp_inv_inductor = int8_t(processing_rx_buffer[86]);
        mg1_speed = processing_rx_buffer[6] | processing_rx_buffer[7] << 8;
        mg2_speed = processing_rx_buffer[31] | processing_rx_buffer[32] << 8;

        for (int i = 0; i < 100; i++)
          mth_data[i] = processing_rx_buffer[i];
      }
      Gs450hPackHtm();
      htm_state = 0;
    } else {
      // Handle timeout
      rx_timeout++;
      if (rx_timeout > (inv_status == 0 ? MTH_WAIT_MS : RX_TIMEOUT_MS)) {
        consecutive_failures++;
        statusInv = 0;
        if (gs_missed_run < 255)
          gs_missed_run++;
        if (gs_bad_run < 255)
          gs_bad_run++;
        // One or two missed frames: keep the last good speed, so the throttle
        // does not see a false 0 rpm. Zero it only once frames are missing.
        if (gs_missed_run >= FEEDBACK_MISSING_FRAMES) {
          mg1_speed = 0;
          mg2_speed = 0;
        }
        // Link gone long enough that the MG-ECU has powered down. Ask for
        // the setup handshake again on the next key-on. Case 1 treats the
        // last MTH reply's byte 1 != 0 as a live handshake, so clear that
        // byte or the next setup send would drop inv_status straight back
        // to 0 with no real reply. The short MTH_WAIT_MS wait stays in use
        // while inv_status is 0; once it is 1 the long RX_TIMEOUT_MS wait
        // is used again, same as at first power-up.
        if (gs_missed_run >= GS_MTH_LOST_FRAMES) {
          inv_status = 1;
          processing_rx_buffer[1] = 0;
        }
        Param::SetInt(Param::cruisespeed, 0);
        Gs450hPackHtm();
        htm_state = 0; // Move on despite timeout
      }
    }
    break;
  case 4:
    // Kept so a stale state still sends one shaped frame and restarts.
    Gs450hPackHtm();
    htm_state = 0;
    break;

  /***** Demo code for Gen3 Prius/Auris direct communications! */
  case 5:
    // Start DMA read using double buffer - DMA writes to active_rx_buffer, we
    // process from processing_rx_buffer
    rx_complete_flag = false;
    rx_timeout = 0;
    dma_read(active_rx_buffer, 120);
    DigIo::req_out
        .Clear(); // HAL_GPIO_WritePin(HTM_SYNC_GPIO_Port, HTM_SYNC_Pin, 0);
    htm_state++;
    break;
  case 6:
    DigIo::req_out
        .Set(); // HAL_GPIO_WritePin(HTM_SYNC_GPIO_Port, HTM_SYNC_Pin, 1);

    // Wait for next TIM2 update event (start of new clock period = rising edge)
    while (!(TIM_SR(TIM2) & TIM_SR_UIF)) {
      // Wait for TIM2 update flag - indicates start of new CLK period
    }
    TIM_SR(TIM2) &= ~TIM_SR_UIF; // Clear the flag

    // Now start DMA synchronized to the rising edge of CLK
    if (inv_status > 5) {
      if (tx_complete_flag || !gs450_tx_dma_busy()) {
        tx_complete_flag = false;
        dma_write(htm_data, 100);
      }
    } else {
      tx_complete_flag = false;
      dma_write(&htm_data_init[inv_status][0], 100);

      inv_status++;
      if (inv_status == 6) {
        // memcpy(htm_data, &htm_data_init[ inv_status ][0], 100);
      }
    }
    htm_state++;
    break;
  case 7:
    // Add delay to give inverter time to process the command
    inverter_delay_counter++;
    if (inverter_delay_counter >= INVERTER_PROCESSING_TIME_MS) {
      inverter_delay_counter = 0;
      htm_state++;
    }
    break;
  case 8:
    // Wait for RX completion with timeout
    if (rx_complete_flag) {
      rx_complete_flag = false;
      // Check buffer integrity - processing_rx_buffer was swapped by ISR
      if (VerifyMTHChecksum(120) == 0 &&
          VerifyMTHChecksumNew(processing_rx_buffer, 120) == 0) {
        consecutive_failures++;
        if (consecutive_failures > MAX_FAILURES) {
          statusInv = 0;
          mg1_speed = 0;
          mg2_speed = 0;
          Param::SetInt(Param::cruisespeed, 0);
        }
      } else {
        // exchange data and prepare next HTM frame using processing buffer
        consecutive_failures = 0;
        statusInv = 1;
        dc_bus_voltage =
            (((processing_rx_buffer[100] | processing_rx_buffer[101] << 8) -
              5) /
             2);
        temp_inv_water = int8_t(processing_rx_buffer[20]); // from 300h
        temp_inv_inductor =
            (processing_rx_buffer[86] | processing_rx_buffer[87] << 8);
        mg1_speed = processing_rx_buffer[6] | processing_rx_buffer[7] << 8;
        mg2_speed = processing_rx_buffer[38] | processing_rx_buffer[39] << 8;

        // Copy to mth_data for compatibility with existing code
        for (int i = 0; i < 120; i++)
          mth_data[i] = processing_rx_buffer[i];
      }
      htm_state++;
    } else {
      // Handle timeout
      rx_timeout++;
      if (rx_timeout > RX_TIMEOUT_MS) {
        consecutive_failures++;
        statusInv = 0;
        mg1_speed = 0;
        mg2_speed = 0;
        Param::SetInt(Param::cruisespeed, 0);
        htm_state++; // Move on despite timeout
      }
    }
    break;
  case 9:
    Param::SetInt(Param::torque,
                  mg2_torque); // post processed final torue value sent to inv
                               // to web interface

    // speed feedback
    speedSum = mg2_speed + mg1_speed;
    speedSum /= 113;
    // Possibly not needed
    // uint8_t speedSum2=speedSum;
    // htm_data[0]=speedSum2;

    // these bytes are used, and seem to be MG1 for startup, but can't work out
    // the relatino to the bytes earlier in the stream, possibly the byte order
    // has been flipped on these 2 bytes could be a software bug ?
    // htm_data[76]=(mg1_torque*4) & 0xFF; //Possibly wrong
    // htm_data[75]=((mg1_torque*4)>>8) & 0xFF; //Possibly wrong

    // mg1
    htm_data[5] = (mg1_torque) & 0xFF; // negative is forward
    htm_data[6] = ((mg1_torque) >> 8);
    htm_data[11] = htm_data[5];
    htm_data[12] = htm_data[6];

    // mg2 the MG2 values are now beside each other!
    htm_data[30] = (mg2_torque) & 0xFF; // positive is forward
    htm_data[31] = ((mg2_torque) >> 8) & 0xFF;

    if (scaledTorqueTarget > 0) {
      // forward direction these bytes should match
      htm_data[26] = htm_data[30];
      htm_data[27] = htm_data[31];
      htm_data[28] = (mg2_torque / 2) & 0xFF; // positive is forward
      htm_data[29] = ((mg2_torque / 2) >> 8) & 0xFF;
    }

    if (scaledTorqueTarget < 0) {
      // reverse direction these bytes should match
      htm_data[28] = htm_data[30];
      htm_data[29] = htm_data[31];
      htm_data[26] = (mg2_torque / 2) & 0xFF; // positive is forward
      htm_data[27] = ((mg2_torque / 2) >> 8) & 0xFF;
    }

    // Battery Limits
    /*
            htm_data[85]=(-5000)&0xFF;  // regen ability of battery !!!increased
            htm_data[86]=((-5000)>>8);

            htm_data[87]=(-10000)&0xFF;  // discharge ability of battery
       !!!Remove negative and increased htm_data[88]=((-10000)>>8);
    */
    // Battery Limits = forced zero
    // 40	4	75	12	60	251	52	4

    htm_data[72] = 0x40;
    htm_data[73] = 0x04;
    htm_data[74] = 0x75;
    htm_data[75] = 0x12;
    htm_data[76] = 0x60;
    htm_data[77] = 0x25;
    htm_data[78] = 0x52;
    htm_data[79] = 0x04;

    htm_data[86] = 137; // from start up
    htm_data[88] = 137; // 221 on start

    // checksum
    if (++frame_count & 0x01) {
      // b94_count++;
      htm_data[94]++;
    }

    CalcHTMChecksum(100);

    htm_state = 5;
    break;

  /***** Code for Lexus GS300H */
  case 10:
    if (Param::GetInt(Param::opmode) != MOD_RUN)
      inv_status = 0;
    // Start DMA read using double buffer - DMA writes to active_rx_buffer, we
    // process from processing_rx_buffer
    rx_complete_flag = false;
    rx_timeout = 0;
    dma_read(active_rx_buffer, 140);
    DigIo::req_out
        .Clear(); // HAL_GPIO_WritePin(HTM_SYNC_GPIO_Port, HTM_SYNC_Pin, 0);
    htm_state++;
    break;
  case 11:
    DigIo::req_out
        .Set(); // HAL_GPIO_WritePin(HTM_SYNC_GPIO_Port, HTM_SYNC_Pin, 1);

    // Wait for next TIM2 update event (start of new clock period = rising edge)
    while (!(TIM_SR(TIM2) & TIM_SR_UIF)) {
      // Wait for TIM2 update flag - indicates start of new CLK period
    }
    TIM_SR(TIM2) &= ~TIM_SR_UIF; // Clear the flag

    // Now start DMA synchronized to the rising edge of CLK
    if (inv_status > 6) {
      if (tx_complete_flag || !gs450_tx_dma_busy()) {
        tx_complete_flag = false;
        dma_write(htm_data, 105);
      }
    } else {
      tx_complete_flag = false;
      dma_write(&htm_data_Init_GS300H[inv_status][0], 105);

      inv_status++;
    }
    htm_state++;
    break;
  case 12:
    // Add delay to give inverter time to process the command
    inverter_delay_counter++;
    if (inverter_delay_counter >= INVERTER_PROCESSING_TIME_MS) {
      inverter_delay_counter = 0;
      htm_state++;
    }
    break;
  case 13:
    // Wait for RX completion with timeout
    if (rx_complete_flag) {
      rx_complete_flag = false;
      // Check buffer integrity - processing_rx_buffer was swapped by ISR
      if (VerifyMTHChecksum(140) == 0 &&
          VerifyMTHChecksumNew(processing_rx_buffer, 140) == 0) {
        consecutive_failures++;
        if (consecutive_failures > MAX_FAILURES) {
          statusInv = 0;
          // Optionally reset inv_status if needed
          // inv_status=0;
        }
      } else {
        // exchange data and prepare next HTM frame using processing buffer
        consecutive_failures = 0;
        statusInv = 1;
        dc_bus_voltage =
            (((processing_rx_buffer[117] | processing_rx_buffer[118] << 8)) /
             2);
        temp_inv_water = int8_t(processing_rx_buffer[20]);
        temp_inv_inductor =
            (processing_rx_buffer[25] | processing_rx_buffer[26] << 8);
        mg1_speed = processing_rx_buffer[10] | processing_rx_buffer[11] << 8;
        mg2_speed = processing_rx_buffer[43] | processing_rx_buffer[44] << 8;

        // Copy to mth_data for compatibility with existing code
        for (int i = 0; i < 140; i++)
          mth_data[i] = processing_rx_buffer[i];
      }
      htm_state++;
    } else {
      // Handle timeout
      rx_timeout++;
      if (rx_timeout > RX_TIMEOUT_MS) {
        consecutive_failures++;
        statusInv = 0;
        htm_state++; // Move on despite timeout
      }
    }
    break;
  case 14:
    Param::SetInt(Param::torque,
                  mg2_torque); // post processed final torue value sent to inv
                               // to web interface

    // speed feedback
    speedSum = mg2_speed + mg1_speed;
    speedSum /= 113;

    // mg1
    htm_data[5] = (mg1_torque * -1) & 0xFF; // negative is forward
    htm_data[6] = ((mg1_torque * -1) >> 8);
    htm_data[11] = htm_data[5];
    htm_data[12] = htm_data[6];

    // mg2
    htm_data[31] = (mg2_torque) & 0xFF; // positive is forward
    htm_data[32] = ((mg2_torque) >> 8);
    htm_data[37] = htm_data[26];
    htm_data[38] = htm_data[27];

    // Battery Limits

    htm_data[79] = (-5000) & 0xFF; // regen ability of battery
    htm_data[80] = ((-5000) >> 8);

    htm_data[81] = (10000) & 0xFF; // discharge ability of battery
    htm_data[82] = ((10000) >> 8);
    CalcHTMChecksum(105);

    htm_state = 10;
    break;
  }
}

void GS450HClass::setTimerState(bool desiredTimerState) {
  if (desiredTimerState != this->timerIsRunning) {
    if (desiredTimerState) {
      if (Param::GetInt(Param::PumpPWM) ==
          0) // If Pump PWM out is set to Oil Pump
      {
        tim_setup(); // trigger pump pwm out setup
      }
      tim2_setup();                // TOYOTA HYBRID INVERTER INTERFACE CLOCK
      this->timerIsRunning = true; // timers are now running
    } else {
      // These are only used with the Totoa hybrid option.
      timer_disable_counter(TIM2);  // TOYOTA HYBRID INVERTER INTERFACE CLOCK
      this->timerIsRunning = false; // timers are now stopped
    }
  }
}

int GS450HClass::GetInverterState() { return statusInv; }

// Debounced feedback fault (TqFaultCause numbers, see torque_stage.h).
// Only the GS450H drive type has been measured, so only it reports faults.
int GS450HClass::GetFeedbackFault() {
  if (DriveType != GS450H)
    return 0;
  if (gs_missed_run >= FEEDBACK_MISSING_FRAMES)
    return 2; // TQF_MISSING: frames missing
  if (gs_bad_run >= FEEDBACK_FAULT_FAILURES)
    return 3; // TQF_CHECKSUM: frames failing (checksum, data-ready, or mixed)
  return 0;
}

bool GS450HClass::ChecksFeedback() { return DriveType == GS450H; }

// MG2 Nm at 100 %: SetTorque sends 3500 counts at 100 %, 8 counts per Nm.
float GS450HClass::GetTorqueScaleNm() {
  return DriveType == GS450H ? 437.5f : 0;
}
//////////////////////////////////////////////////////////////

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Usart 2 DMA Transmitt and Receive Section
//////////////////////////////////////////////////////////////////////////

static void gs450_dma_stop(uint8_t stream) {
#if defined(STM32F4)
  /* The stream ignores new settings until the enable bit reads zero. */
  dma_disable_stream(DMA1, stream);
  while (DMA_SCR(DMA1, stream) & DMA_SxCR_EN) {
  }
  dma_stream_reset(DMA1, stream);
  dma_channel_select(DMA1, stream, DMA_SxCR_CHSEL_4);
#else
  dma_channel_reset(DMA1, stream);
#endif
}

static void dma_write(const uint8_t *data, int size) {
  /*
   * USART2 TX. F1 uses DMA1 channel 7. F4 uses DMA1 stream 6.
   */

  gs450_dma_stop(GS450_DMA_TX);
#if defined(STM32F4)
  dma_set_transfer_mode(DMA1, GS450_DMA_TX, DMA_SxCR_DIR_MEM_TO_PERIPHERAL);
#else
  dma_set_read_from_memory(DMA1, GS450_DMA_TX);
#endif

  dma_set_peripheral_address(DMA1, GS450_DMA_TX, (uint32_t)&USART2_DR);
  dma_set_memory_address(DMA1, GS450_DMA_TX, (uint32_t)data);
  dma_set_number_of_data(DMA1, GS450_DMA_TX, size);
  dma_enable_memory_increment_mode(DMA1, GS450_DMA_TX);
  dma_set_peripheral_size(DMA1, GS450_DMA_TX, GS450_PSIZE);
  dma_set_memory_size(DMA1, GS450_DMA_TX, GS450_MSIZE);
  dma_set_priority(DMA1, GS450_DMA_TX, GS450_PRI_TX);

  // Enable DMA transfer complete interrupt
  dma_enable_transfer_complete_interrupt(DMA1, GS450_DMA_TX);

  nvic_enable_irq(GS450_DMA_IRQ_TX);
  nvic_set_priority(GS450_DMA_IRQ_TX, 0x40);

#if defined(STM32F4)
  dma_enable_stream(DMA1, GS450_DMA_TX);
#else
  dma_enable_channel(DMA1, GS450_DMA_TX);
#endif

  usart_enable_tx_dma(USART2);
}

static void dma_read(uint8_t *data, int size) {
  /*
   * USART2 RX. F1 uses DMA1 channel 6. F4 uses DMA1 stream 5.
   */

  gs450_dma_stop(GS450_DMA_RX);
#if defined(STM32F4)
  dma_set_transfer_mode(DMA1, GS450_DMA_RX, DMA_SxCR_DIR_PERIPHERAL_TO_MEM);
#else
  dma_set_read_from_peripheral(DMA1, GS450_DMA_RX);
#endif

  dma_set_peripheral_address(DMA1, GS450_DMA_RX, (uint32_t)&USART2_DR);
  dma_set_memory_address(DMA1, GS450_DMA_RX, (uint32_t)data);
  dma_set_number_of_data(DMA1, GS450_DMA_RX, size);
  dma_enable_memory_increment_mode(DMA1, GS450_DMA_RX);
  dma_set_peripheral_size(DMA1, GS450_DMA_RX, GS450_PSIZE);
  dma_set_memory_size(DMA1, GS450_DMA_RX, GS450_MSIZE);
  dma_set_priority(DMA1, GS450_DMA_RX, GS450_PRI_RX);

  // Enable DMA transfer complete interrupt
  dma_enable_transfer_complete_interrupt(DMA1, GS450_DMA_RX);

  nvic_enable_irq(GS450_DMA_IRQ_RX);
  nvic_set_priority(GS450_DMA_IRQ_RX, 0x40);

#if defined(STM32F4)
  dma_enable_stream(DMA1, GS450_DMA_RX);
#else
  dma_enable_channel(DMA1, GS450_DMA_RX);
#endif

  usart_enable_rx_dma(USART2);
}