/*
 * This file is part of the libopenstm32 project.
 *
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

/*
 * Linker script for the ZombieVerter VCU: STM32F107VCT6 (256 KiB flash,
 * 64 KiB RAM). Every ZombieVerter board uses this chip. (This file used to
 * say "Olimex STM32-H103, STM32F103RBT6, 128K flash, 20K RAM", copied from
 * the libopencm3 example; that was never the ZombieVerter part.)
 *
 * Flash is in 2 KiB pages. Layout:
 *
 *   0x08000000   4 KiB  bootloader (stm32_loader / CAN loader), not linked
 *                       here. It starts the app at 0x08001000.
 *   0x08001000 244 KiB  this application (rom below)
 *   0x0803E000   2 KiB  free: CAN2_BLKNUM (4th page from the end) in
 *                       include/hwdefs.h is defined but not used today.
 *                       Kept out of the app so it can be used later.
 *   0x0803E800   2 KiB  free (nothing is stored here)
 *   0x0803F000   2 KiB  CAN map (CAN1_BLKNUM 2, libopeninv canmap.cpp).
 *                       The bootloader reads its pin table (1 KiB blocks,
 *                       end - 3 KiB) at 0x0803F400, inside this page. That
 *                       was already so with the old script; it only reads.
 *   0x0803F800   2 KiB  parameters (PARAM_BLKNUM 1, libopeninv
 *                       param_save.cpp)
 *
 * libopeninv finds the parameter and CAN map pages from the flash size the
 * chip reports (desig_get_flash_size(), 256 on the F107VCT6), counting back
 * from the end of flash, so they are at the same addresses as on every
 * board in use today. This script only lets the application grow into the free flash
 * between 0x0801F000 (the old 120 KiB limit) and 0x0803E000.
 *
 * The UART / ESP8266 and CAN updaters send the page count as one byte
 * (1 KiB pages), so an image must stay at or below 255 KiB. 244 KiB does.
 *
 * RAM is the whole 64 KiB SRAM. The stack starts at its top (0x20010000).
 */

/* Define memory regions. */
MEMORY
{
	rom (rx)    : ORIGIN = 0x08001000, LENGTH = 244K
	ram (rwx)   : ORIGIN = 0x20000000, LENGTH = 64K
}

/* Include the common ld script from libopenstm32. */
INCLUDE cortex-m-generic.ld

/* The image itself (code, constants and the .data initial values, which
 * are stored right after them) must end below the free pages and the
 * stores at the top of flash. The MEMORY region above already stops the
 * link; this checks the real end of the image too, in case the region or
 * the common script is ever changed. */
ASSERT(_data_loadaddr + SIZEOF(.data) <= 0x0803E000, "image overlaps the flash stores at the top of flash")
