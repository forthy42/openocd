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
#define WRITEOUTSIZE 0x1000
#define ADDRLEN(string) (uint8_t*)(string), strlen(string)

typedef int (*oc_uart_cb)(void * ctx, uint8_t cmd, uint8_t *data, int remaining);

typedef enum oc_uart_state {
    OC_UART_STATE_RESET = 0,
    OC_UART_STATE_ENUMERATED,
    OC_UART_STATE_BROADCAST,
    OC_UART_STATE_SELECTED,
} oc_uart_state_t;

struct oc_uart_driver {
	/**
	 * Write a status query into the buffer
	 *
	 * @param cmd: the byte to send: ? for status, R/H/S for run/halt/step
	 * @return ERROR_OK on success, else a fault code.
	 */
	int (*status)(uint8_t cmd);

	/**
	 * Write an id query into the buffer
	 *
	 * @param cmd: the byte to send: I for id
	 * @return ERROR_OK on success, else a fault code.
	 */
	int (*id)(uint8_t cmd);

	/**
	 * Write an instruction query into the buffer
	 *
	 * @param cmd: the byte to send: 'E' for just execute,
	 * 'X' for execute and read back
	 * @param inst: the instruction (4 bytes)
	 * @return ERROR_OK on success, else a fault code.
	 */
	int (*instruction)(uint8_t cmd, uint32_t inst);

	/**
	 * Write an enum/select packet into the buffer
	 *
	 * @param cmd: the byte to send: '!' for enum,
	 * '#' for select
	 * @param core: the core number
	 * @return ERROR_OK on success, else a fault code.
	 */
	int (*enum_one)(uint8_t cmd, uint16_t core);

	/**
	 * Enumerate a device.
	 *
	 * @return ERROR_OK on success, else a fault code.
	 */
	int (*enum_all)(void);

	/**
	 * Flush the buffer, write everything out
	 *
	 * @return ERROR_OK on success, else a fault code.
	 */
	int (*flush)(void);
	
	/**
	 * Read nonblocking into the input buffer
	 *
	 * @param bytes: The number of bytes actually read
	 * @return ERROR_OK on success, else a fault code.
	 */
	int (*readnb)(unsigned int * bytes);

	/**
	 * Read blocking into the input buffer
	 *
	 * @param bytes: The number of bytes to read
	 * @return ERROR_OK on success, else a fault code.
	 */
	int (*read)(unsigned int bytes);

	/**
	 * Parse input buffer
	 *
	 * @param cb: The callback to be called on every command parsed
	 * @return ERROR_OK on success, else a fault code.
	 */
	int (*parse_results)(oc_uart_cb cb, void* ctx);

	/**
	 * Send out a reset (break)
	 *
	 * @return ERROR_OK on success, else a fault code.
	 */
	int (*reset)();
};

struct oc_uart_handle {
	struct oc_uart_driver *driver;
	oc_uart_state_t uart_configured;
	uint32_t uart_id;
	uint32_t uart_speed;
	FILE * uart;
        uint8_t dbgbuf[WRITEOUTSIZE];
	uint8_t readbuf[WRITEOUTSIZE];
	int dbgindex;
	int readindex;
	int readlimit;
	int cores;
	int selected_core; // selected core
};

int oc_uart_status(uint8_t cmd);
int oc_uart_instruction(uint8_t cmd, uint32_t inst);
int oc_uart_enum_one(uint8_t cmd, uint16_t core);
int oc_uart_enum_all(void);
int oc_uart_flush(void);
int oc_uart_readnb(unsigned int * bytes);
int oc_uart_read(unsigned int bytes);
int oc_uart_parse_results(oc_uart_cb cb, void* ctx);
int oc_uart_reset_driver(void);
int oc_uart_id(uint8_t cmd);

#endif /* OPENOCD_JTAG_OC_UART_H */
