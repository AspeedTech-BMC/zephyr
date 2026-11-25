/*
 * Copyright 2023 Lattice Semiconductor Corp.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef _HARDWARE_H_
#define _HARDWARE_H_

#include <zephyr/sys/sys_io.h>

/*
 * Select the CE control register of chip select @cs on the ASPEED SPI
 * controller at @ctrl_base, and the memory-mapped @window used for data.
 */
void sspi_hw_set_target(mm_reg_t ctrl_base, unsigned int cs, mm_reg_t window);

/* Hardware functions */
int SPI_init(void);
int SPI_final(void);
int TRANS_wait(int ms);

/* SPI transmission functions */
int TRANS_starttranx(unsigned char channel);
int TRANS_endtranx(void);
int TRANS_trsttoggle(unsigned char toggle);
int TRANS_runClk(int clk);
int TRANS_transmitBytes(unsigned char *trBuffer, int trCount);
int TRANS_receiveBytes(unsigned char *rcBuffer, int rcCount);
int TRANS_transceive_stream(int trCount, unsigned char *trBuffer,
			    int trCount2, int flag, unsigned char *trBuffer2,
			    int flag_mask, unsigned char *mask_buffer);

#define DEBUG_LEVEL_1	1
#ifdef DEBUG_LEVEL_1
#include "debug.h"
int dbgu_init(void);
void dbgu_putint(int debugCode, int debugCode2);
void dbgu_putbyte(const char *label, unsigned char actual, unsigned char expected);
void dbgu_puttrans(unsigned char opcode, unsigned char channel, int procReturn);
void dbgu_putcompare(unsigned int index, unsigned char actual, unsigned char expected);
void dbgu_putmismatch(unsigned int count);
#endif

#endif
