/*
 * Copyright 2023 Lattice Semiconductor Corp.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef _OPCODE_H_
#define _OPCODE_H_

/* transmission related opcode def */
#define	STARTTRAN		0x10
#define	CSTOGGLE		0x11
#define	TRANSOUT		0x12
#define	TRANSIN			0x13
#define	RUNCLOCK		0x14
#define TRSTTOGGLE		0x15
#define ENDTRAN			0x1F

/* data related opcode definition */
#define	MASK			0x21
#define	ALGODATA		0x22
#define PROGDATA		0x25
#define RESETDATA		0x26
#define PROGDATAEH		0x27

/* process related opcode definition */
#define	WAIT			0x40
#define	REPEAT			0x41
#define	ENDREPEAT		0x42
#define	LOOP			0x43
#define	ENDLOOP			0x44

#define	STARTOFALGO		0x60
#define	ENDOFALGO		0x61

#define HCOMMENT		0xA0
#define HENDCOMMENT		0xA1
#define ALGOID			0xA2
#define VERSION			0xA3
#define BUFFERREQ		0xA4
#define STACKREQ		0xA5
#define MASKBUFREQ		0xA6
#define HCHANNEL		0xA7
#define HEADERCRC		0xA8
#define COMPRESSION		0xA9
#define HDATASET_NUM	0xAA
#define HTOC			0xAB

/* process definition */
#define PROC_FAIL		0
#define PROC_COMPLETE	1
#define PROC_OVER		2

#endif
