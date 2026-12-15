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

static struct oc_uart_handle *oc_uart_adapter;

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

int oc_uart_enum_one(uint8_t cmd, uint16_t number)
{
	ERRCHECK(oc_uart_write_byte(cmd));
	ERRCHECK(oc_uart_write_byte((uint8_t)(number)));
	ERRCHECK(oc_uart_write_byte((uint8_t)(number>>8)));
	return ERROR_OK;
}

int oc_uart_parse_results(oc_uart_cb cb, void* ctx)
{
	int remaining=oc_uart_adapter->readlimit-oc_uart_adapter->readindex;
	int cmd;
	if(remaining > 0) {
		cmd=READBUF;
		return cb(ctx, cmd, oc_uart_adapter->readbuf+oc_uart_adapter->readindex, remaining-1);
	}
	return 0;
}

int enum_cb(void * ctx, uint8_t cmd, uint8_t *data, int remaining)
{
	if((cmd=='!') && (remaining >= 2)) {
		*(int*)ctx = data[0] + (data[1] << 8);
		return ERROR_OK;
	}
	return ERROR_FAIL;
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

static const struct oc_uart_driver oc_uart_driver_ops = {
	.status = oc_uart_status,
        .instruction = oc_uart_instruction,
        .enum_one = oc_uart_enum_one,
        .enum_all = oc_uart_enum_all,
        .flush = oc_uart_flush,
        .readnb = oc_uart_readnb,
        .read = oc_uart_read,
        .parse_results = oc_uart_parse_results,
        .reset = oc_uart_reset,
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
	.config_trace = oc_uart_config_trace,
	.poll_trace = oc_uart_trace_read,

	.oc_uart_ops = &oc_uart_driver_ops,
};
