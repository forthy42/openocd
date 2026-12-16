/* -*-mode:c; tab-width: 8; indent-tabs-mode: t; c-basic-offset: 8 -*- */
// SPDX-License-Identifier: GPL-2.0-or-later

/*
*   OpenOCD One Cent RISCV adapter driver
*   Copyright (C) 2026  Bernd Paysan
*   bernd(at)net2o.de
*/

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include <helper/align.h>
#include <helper/binarybuffer.h>
#include <helper/bits.h>
#include <helper/system.h>
#include <helper/time_support.h>
#include <jtag/adapter.h>
#include <jtag/interface.h>
#include <jtag/oc_uart.h>
#include <termios.h>
#include <sys/ioctl.h>
#include <helper/fileio.h>

struct oc_uart_handle *oc_uart_adapter;

#define ERRCHECK(x) { int errcheck_retval=x; if(errcheck_retval!=ERROR_OK) return errcheck_retval; }

#define WRITEBUF oc_uart_adapter->dbgbuf[oc_uart_adapter->dbgindex++]
#define READBUF oc_uart_adapter->readbuf[oc_uart_adapter->readindex++]

static int oc_uart_write_byte(uint8_t byte)
{
	if(oc_uart_adapter->dbgindex < WRITEOUTSIZE) {
		WRITEBUF = byte;
		return ERROR_OK;
	} else {
		LOG_ERROR("dbgindex overflow");
		return ERROR_BUF_TOO_SMALL;
	}
}
static int oc_uart_write_bytes(uint8_t* bytes, int len)
{
	for(int i=0; i<len; i++) {
		ERRCHECK(oc_uart_write_byte(bytes[i]));
	}
	return ERROR_OK;
}

int oc_uart_status(uint8_t cmd)
{
	ERRCHECK(oc_uart_write_byte(cmd));
	ERRCHECK(oc_uart_write_byte('.'));
	return ERROR_OK;
}

int oc_uart_id(uint8_t cmd)
{
	ERRCHECK(oc_uart_write_byte(cmd));
	ERRCHECK(oc_uart_write_bytes(ADDRLEN("........")));
	return ERROR_OK;
}

int oc_uart_instruction(uint8_t cmd, uint32_t inst)
{
	ERRCHECK(oc_uart_write_byte(cmd));
	ERRCHECK(oc_uart_write_bytes((uint8_t *)&inst, 4));
	return ERROR_OK;
}

int oc_uart_enum_one(uint8_t cmd, uint16_t number)
{
	ERRCHECK(oc_uart_write_byte(cmd));
	ERRCHECK(oc_uart_write_byte((uint8_t)(number)));
	ERRCHECK(oc_uart_write_byte((uint8_t)(number>>8)));
	return ERROR_OK;
}

int oc_uart_parse_results(oc_uart_cb cb, void* ctx)
{
	int remaining, cmd, skip;
	for(remaining = oc_uart_adapter->readlimit-oc_uart_adapter->readindex;
	    remaining > 0;
	    remaining -= skip) {
		cmd=READBUF;
		skip = cb(ctx, cmd, oc_uart_adapter->readbuf+oc_uart_adapter->readindex, remaining-1);
		oc_uart_adapter->readindex += skip;
		if(skip < 0) break;
		remaining=oc_uart_adapter->readlimit-oc_uart_adapter->readindex;
	}
	return 0;
}

int id_cb(void * ctx, uint8_t cmd, uint8_t *data, int remaining)
{
	if((cmd=='I') && (remaining >= 8)) {
		memcpy(ctx, data, 8);
		return 8;
	}
	return -1;
}

#define REMAIN(x) if(remaining >= x) return x; else return -1;

int reg_cb(void * ctx, uint8_t cmd, uint8_t *data, int remaining)
{
	switch(cmd) {
	case 'X': if(remaining >= 4) {
			memcpy(*(uint8_t**)ctx, data, 4);
			*(uint8_t**)ctx += 4;
			return 4;
		} else {
			return -1;
		}
	case 'E': REMAIN(4);
	case '#':
	case '!': REMAIN(2);
	case '?':
	case 'S':
	case 'R':
	case 'H': REMAIN(1);
	case '@': return 0;
	}
	return -1;
}

int enum_cb(void * ctx, uint8_t cmd, uint8_t *data, int remaining)
{
	if((cmd=='!') && (remaining >= 2)) {
		*(int*)ctx = data[0] + (data[1] << 8);
		return 2;
	}
	return -1;
}

int oc_uart_enum_all()
{
	int i=0, j=0;
	unsigned int bytes;
	for(i=0; i<0x10000;) {
		for(j=0; j<64; j++, i++) {
			ERRCHECK(oc_uart_enum_one('!', i));
		}
		oc_uart_flush();
		oc_uart_readnb(&bytes);
		if(bytes != 0) {
			oc_uart_parse_results(enum_cb, &oc_uart_adapter->cores);
		}
	}
	oc_uart_adapter->uart_configured = OC_UART_STATE_ENUMERATED;
	return ERROR_OK;
}

int oc_uart_read(unsigned int bytes)
{
	if((bytes + oc_uart_adapter->readindex) > WRITEOUTSIZE)
		bytes = WRITEOUTSIZE - oc_uart_adapter->readindex;
		
	int readin = fread(oc_uart_adapter->readbuf + oc_uart_adapter->readindex, bytes, 1, oc_uart_adapter->uart);
	oc_uart_adapter->readindex += readin;

	return ERROR_OK;
}

int oc_uart_flush(void)
{
	int writeout = fwrite(oc_uart_adapter->dbgbuf, oc_uart_adapter->dbgindex, 1, oc_uart_adapter->uart);
	if(writeout < 0)
		return ERROR_FILEIO_OPERATION_FAILED;
	oc_uart_adapter->dbgindex = 0;

	return ERROR_OK;
}

static int check_read(FILE* file)
{
	int buffer, result;
	result=ioctl(fileno(file), FIONREAD, &buffer);
	if(result<0)
		LOG_ERROR("check read error: %s", strerror(errno));
	return buffer;
}


int oc_uart_readnb(unsigned int * bytes)
{
	int readable = check_read(oc_uart_adapter->uart);
	if((readable + oc_uart_adapter->readindex) > WRITEOUTSIZE)
		readable = WRITEOUTSIZE - oc_uart_adapter->readindex;

	*bytes = readable;
	return oc_uart_read(readable);
}

int oc_uart_reset_driver(void)
{
	int fd = fileno(oc_uart_adapter->uart);
	if(!tcsendbreak(fd, 0))
		return ERROR_OK;
	else
		return ERROR_FILEIO_OPERATION_FAILED;
}

static const struct oc_uart_driver oc_uart_driver_ops = {
	.status = oc_uart_status,
        .instruction = oc_uart_instruction,
        .enum_one = oc_uart_enum_one,
        .enum_all = oc_uart_enum_all,
        .flush = oc_uart_flush,
        .readnb = oc_uart_readnb,
        .read = oc_uart_read,
        .parse_results = oc_uart_parse_results,
        .reset = oc_uart_reset_driver,
};

/** */
static const struct command_registration oc_uart_subcommand_handlers[] = {
	COMMAND_REGISTRATION_DONE
};

/** */
static const struct command_registration oc_uart_command_handlers[] = {
	{
		.name = "oc-uart",
		.mode = COMMAND_ANY,
		.help = "perform oc-uart management",
		.chain = oc_uart_subcommand_handlers,
		.usage = "",
	},
	COMMAND_REGISTRATION_DONE
};

static int oc_uart_speed(int speed)
{
	struct termios tbuf;

	LOG_DEBUG("Try set speed to %d", speed);
	if(speed <= 0 || speed > 4000000)
		return ERROR_OK;

	oc_uart_adapter->uart_speed = speed;
	cfmakeraw(&tbuf);
	tbuf.c_iflag |= CLOCAL;
	cfsetispeed(&tbuf, speed);
	cfsetospeed(&tbuf, speed);
	int retval = tcsetattr(fileno(oc_uart_adapter->uart), 0, &tbuf);
	LOG_DEBUG("Set speed to %d, returned %d", speed, retval);
	if(!retval)
		return ERROR_OK;
	else
		return ERROR_FILEIO_OPERATION_FAILED;
}

static int oc_uart_init(void)
{
	char uart_filename[64];

	oc_uart_adapter = calloc(1, sizeof(struct oc_uart_handle));
	oc_uart_adapter->uart_id = 1;
	
	snprintf(uart_filename, sizeof(uart_filename),
		 "/dev/ttyUSB%d", oc_uart_adapter->uart_id);
	oc_uart_adapter->uart = fopen(uart_filename, "r+");
	if(oc_uart_adapter->uart == NULL) {
		LOG_DEBUG("Can't open UART %s", uart_filename);
		return ERROR_FILEIO_NOT_FOUND;
	}
	LOG_DEBUG("Open UART %s=%d", uart_filename, fileno(oc_uart_adapter->uart));
	ERRCHECK(oc_uart_speed(OC_UART_FREQ));
	oc_uart_adapter->uart_configured = OC_UART_STATE_RESET;

	return ERROR_OK;
}
static int oc_uart_quit(void)
{
	if(fclose(oc_uart_adapter->uart)) {
		return ERROR_FILEIO_OPERATION_FAILED;
	} else {
		oc_uart_adapter->uart = 0;
		return ERROR_OK;
	}
}

static int oc_uart_reset(int req_trst, int req_srst)
{
	return req_trst ? oc_uart_adapter->driver->reset() : ERROR_OK;
}

static int oc_uart_khz(int khz, int *jtag_speed)
{
	LOG_DEBUG("oc_uart_khz %d", khz);
	if(khz == 0)
		return ERROR_FAIL;

	if(khz <= 4000)
		*jtag_speed = khz * 1000;
	else
		return ERROR_FAIL;

	return ERROR_OK;
}

/** */
static int oc_uart_speed_div(int speed, int *khz)
{
	*khz = speed / 1000;
	if(*khz <= 0) *khz = 1;
	return ERROR_OK;
}

struct adapter_driver oc_uart_adapter_driver = {
	.name = "oc-uart",
	.transport_ids = TRANSPORT_OC_UART,
	.transport_preferred_id = TRANSPORT_OC_UART,
	.commands = oc_uart_command_handlers,

	.init = oc_uart_init,
	.quit = oc_uart_quit,
	.reset = oc_uart_reset,
	.speed = oc_uart_speed,
	.khz = oc_uart_khz,
	.speed_div = oc_uart_speed_div,

	.oc_uart_ops = &oc_uart_driver_ops,
};
