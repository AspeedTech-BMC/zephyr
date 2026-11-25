/*
 * Copyright 2023 Lattice Semiconductor Corp.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef _INTRFACE_H_
#define _INTRFACE_H_

#include <stddef.h>
#include <stdint.h>
#include "util.h"

/* Load algo (.sea) and data (.sed) as in-memory buffers before calling SSPIEm(). */
int sspiem_load_buffers(const uint8_t *algo, size_t algo_len,
			const uint8_t *data, size_t data_len);

/* Algorithm utility functions */
int algoPreset(const char algoFileName[]);
int algoInit(void);
int algoGetByte(unsigned char *byteOut);
int algoFinal(void);

/* Data utility functions */
typedef struct toc {
	unsigned char ID;
	unsigned int uncomp_size;
	unsigned char compression;
	unsigned int address;
} DATA_TOC;

typedef struct dataPointer {
	unsigned char ID;
	unsigned int address;
} DATA_BUFFER;

int dataPreset(const char dataFileName[]);
int dataInit(void);
int dataGetByte(unsigned char *byteOut, short int incCurrentAddr, CSU *checksumUnit);
int dataReset(unsigned char isResetBuffer);
int dataFinal(void);

int HLDataGetByte(unsigned char dataSet, unsigned char *dataByte,
		  unsigned int uncomp_bitsize);
int HLDataGetBytes(unsigned char dataSet, unsigned char *outBuf,
		   unsigned int count, unsigned int uncomp_bitsize);
int dataReadthroughComment(void);
unsigned char getRequestNewData(void);
int dataLoadTOC(short int storeTOC);
int dataRequestSet(unsigned char dataSet);

/* Decompression utility functions */
void set_compression(unsigned char cmp);
unsigned char get_compression(void);
short int decomp_initFrame(int bitSize);
short int decomp_getByte(unsigned char *byteOut);
short int decomp_getNum(void);

#endif
