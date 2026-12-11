/* -*-mode:c; tab-width: 8; indent-tabs-mode: t; c-basic-offset: 8 -*- */
// SPDX-License-Identifier: GPL-2.0-or-later

/*
*   OpenOCD One Cent RISCV uart driver
*   Copyright (C) 2026  Bernd Paysan
*   bernd(at)net2o.de
*/

#ifndef OPENOCD_JTAG_OC_UART_H
#define OPENOCD_JTAG_OC_UART_H

#define OC_UART_FREQ 4000000

typedef (*oc_uart_cb)(void * ctx, uint8_t cmd, uint8_t *data, int remaining);

struct oc_uart_driver {
	/**
	 * Enumerate a device.
	 *
	 * @return ERROR_OK on success, else a fault code.
	 */
	int (*oc_uart_enum_all)(void);

	/**
	 * Write a status query into the buffer
	 *
	 * @param cmd: the byte to send: ? for status, R/H/S for run/halt/step
	 * @return ERROR_OK on success, else a fault code.
	 */
	int (*oc_uart_status)(uint8_t cmd);

	/**
	 * Write an instruction query into the buffer
	 *
	 * @param cmd: the byte to send: 'E' for just execute,
	 * 'X' for execute and read back
	 * @param inst: the instruction (4 bytes)
	 * @return ERROR_OK on success, else a fault code.
	 */
	int (*oc_uart_instruction)(uint8_t cmd, uint32_t inst);

	/**
	 * Write an enum/select packet into the buffer
	 *
	 * @param cmd: the byte to send: '!' for enum,
	 * '#' for select
	 * @param core: the core number
	 * @return ERROR_OK on success, else a fault code.
	 */
	int (*oc_uart_enum)(uint8_t cmd, uint16_t core);

	/**
	 * Flush the buffer, write everything out
	 *
	 * @return ERROR_OK on success, else a fault code.
	 */
	int (*oc_uart_flush)();
	
	/**
	 * Read nonblocking into the input buffer
	 *
	 * @param bytes: The number of bytes actually read
	 * @return ERROR_OK on success, else a fault code.
	 */
	int (*oc_uart_readnb)(int * bytes);

	/**
	 * Read blocking into the input buffer
	 *
	 * @param bytes: The number of bytes to read
	 * @return ERROR_OK on success, else a fault code.
	 */
	int (*oc_uart_read)(int bytes);

	/**
	 * Parse input buffer
	 *
	 * @param cb: The callback to be called on every command parsed
	 * @return ERROR_OK on success, else a fault code.
	 */
	int oc_uart_parse_results(oc_uart_cb cb, void* ctx);

	/**
	 * Send out a reset (break)
	 *
	 * @return ERROR_OK on success, else a fault code.
	 */
	int (*oc_uart_reset)();
};

int oc_uart_reset(void);

#endif /* OPENOCD_JTAG_OC_UART_H */
