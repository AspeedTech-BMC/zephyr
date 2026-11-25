/*
 * Copyright 2023 Lattice Semiconductor Corp. / ASPEED Technology Inc.
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Zephyr buffer-based interface layer for SSPI Embedded.
 * Call sspiem_load_buffers() before SSPIEm().
 */

#include <zephyr/kernel.h>
#include <string.h>
#include "intrface.h"
#include "opcode.h"

/* ------------------------------------------------------------------ */
/* Buffer pointers set by sspiem_load_buffers()                        */
/* ------------------------------------------------------------------ */

static const uint8_t *g_algo_buf;
static size_t         g_algo_len;
static size_t         g_algo_pos;

static const uint8_t *g_data_buf;
static size_t         g_data_len;
static size_t         g_data_pos;

int sspiem_load_buffers(const uint8_t *algo, size_t algo_len,
			const uint8_t *data, size_t data_len)
{
	g_algo_buf = algo;
	g_algo_len = algo_len;
	g_algo_pos = 0;

	g_data_buf = data;
	g_data_len = data_len;
	g_data_pos = 0;

	return 1;
}

/* ------------------------------------------------------------------ */
/* Data utility globals (shared with HLDataGetByte etc.)               */
/* ------------------------------------------------------------------ */

#define DATA_BUFFER_SIZE   5
static DATA_BUFFER g_dataBufferArr[DATA_BUFFER_SIZE];

#define D_TOC_NUMBER  16
static DATA_TOC d_toc[D_TOC_NUMBER];

static unsigned short int  d_tocNumber;
static unsigned int        d_offset;
static unsigned int        d_currentAddress;
static unsigned char       d_requestNewData;
static unsigned int        d_currentSize;
static unsigned short int  d_currentDataSetIndex;
static CSU                 d_CSU;
static short int           d_SSPIDatautilVersion;

/* Decompression state, used by decomp_getByte() and HLDataGetByte(). */
static unsigned char      c_compByte;
static short int          c_currentCounter;
static unsigned short int c_frameSize;
static unsigned short int c_frameCounter;
static unsigned char      compression;

#define SSPI_DATAUTIL_VERSION1  1
#define SSPI_DATAUTIL_VERSION2  2
#define SSPI_DATAUTIL_VERSION3  3

/* ------------------------------------------------------------------ */
/* Algorithm functions                                                  */
/* ------------------------------------------------------------------ */

int algoPreset(const char algoFileName[])
{
	ARG_UNUSED(algoFileName);
	return 1;
}

int algoInit(void)
{
	g_algo_pos = 0;
	return (g_algo_buf && g_algo_len > 0) ? 1 : 0;
}

int algoGetByte(unsigned char *byteOut)
{
	if (!g_algo_buf || g_algo_pos >= g_algo_len)
		return 0;
	*byteOut = g_algo_buf[g_algo_pos++];
	return 1;
}

int algoFinal(void)
{
	return 1;
}

/* ------------------------------------------------------------------ */
/* Data functions                                                       */
/* ------------------------------------------------------------------ */

int dataPreset(const char dataFileName[])
{
	ARG_UNUSED(dataFileName);
	return 1;
}

int dataGetByte(unsigned char *byteOut, short int incCurrentAddr,
		CSU *checksumUnit)
{
	if (!g_data_buf || g_data_pos >= g_data_len) {
		*byteOut = 0xFF;
		return PROC_FAIL;
	}

	*byteOut = g_data_buf[g_data_pos++];

	if (checksumUnit)
		putChunk(checksumUnit, (unsigned int)(*byteOut));
	if (incCurrentAddr)
		d_currentAddress++;

	return PROC_COMPLETE;
}

int dataInit(void)
{
	unsigned char currentByte = 0;
	int temp = 0;
	int i;

	d_offset              = 0;
	d_currentDataSetIndex = 0;
	d_SSPIDatautilVersion = 0;
	g_data_pos            = 0;

	if (!g_data_buf || g_data_len == 0)
		return PROC_COMPLETE;

	for (i = 0; i < DATA_BUFFER_SIZE; i++) {
		g_dataBufferArr[i].ID      = 0x00;
		g_dataBufferArr[i].address = 0;
	}

	if (!dataGetByte(&currentByte, 0, NULL))
		return PROC_FAIL;
	d_offset++;

	if (currentByte == HCOMMENT) {
		temp = dataReadthroughComment();
		if (!temp)
			return PROC_FAIL;
		d_offset += temp;
		if (!dataGetByte(&currentByte, 0, NULL))
			return PROC_FAIL;
		d_offset++;
	}

	if (currentByte == HDATASET_NUM) {
		d_SSPIDatautilVersion = SSPI_DATAUTIL_VERSION3;
		temp = dataLoadTOC(1);
		if (!temp)
			return PROC_FAIL;
		d_offset += temp;
		d_currentAddress = 0x00000000;
		d_requestNewData = 1;
		return PROC_COMPLETE;
	} else if (currentByte == 0x00 || currentByte == 0x01) {
		d_SSPIDatautilVersion = SSPI_DATAUTIL_VERSION1;
		set_compression(currentByte);
		return PROC_COMPLETE;
	}

	return PROC_FAIL;
}

int dataReset(unsigned char isResetBuffer)
{
	unsigned char currentByte = 0;
	int i;

	if (!g_data_buf || g_data_len == 0)
		return PROC_COMPLETE;

	g_data_pos = 0;

	if (isResetBuffer) {
		for (i = 0; i < DATA_BUFFER_SIZE; i++) {
			g_dataBufferArr[i].ID      = 0x00;
			g_dataBufferArr[i].address = 0;
		}
	}

	if (!dataGetByte(&currentByte, 0, NULL))
		return PROC_FAIL;

	if (currentByte == HCOMMENT) {
		if (!dataReadthroughComment())
			return PROC_FAIL;
		if (!dataGetByte(&currentByte, 0, NULL))
			return PROC_FAIL;
	}

	if (d_SSPIDatautilVersion == SSPI_DATAUTIL_VERSION3) {
		dataLoadTOC(0);
		d_currentAddress      = 0x00000000;
		d_currentDataSetIndex = 0;
	}

	return PROC_COMPLETE;
}

int dataFinal(void)
{
	return 1;
}

/* ------------------------------------------------------------------ */
/* Shared data utility functions (unchanged from Lattice original)     */
/* ------------------------------------------------------------------ */

unsigned char getRequestNewData(void)
{
	return d_requestNewData;
}

int HLDataGetByte(unsigned char dataSet, unsigned char *dataByte,
		  unsigned int uncomp_bitsize)
{
	int retVal             = 0;
	unsigned char tempChar = 0;
	unsigned int bufferSize = 0;
	unsigned int i         = 0;

	if (d_SSPIDatautilVersion == SSPI_DATAUTIL_VERSION1) {
		if (compression) {
			if (uncomp_bitsize != 0 && !decomp_initFrame(uncomp_bitsize))
				return PROC_FAIL;

			/*
			 * Fast path for the hottest case: compression method 0
			 * (raw passthrough, c_currentCounter == -1). Manually
			 * inlines decomp_getByte()'s case -1, dataGetByte()'s
			 * body, and putChunk() to remove 3 nested function-call
			 * layers per byte (measured to dominate per-byte cost
			 * under -Os with CONFIG_STACK_SENTINEL). Reads
			 * g_data_buf in the exact same order/count as before -
			 * only the call structure changes. Must stay logically
			 * identical to decomp_getByte() +
			 * dataGetByte(dataByte, 1, &d_CSU) (which itself calls
			 * putChunk(&d_CSU, *dataByte)).
			 */
			if (c_currentCounter == -1) {
				if (c_frameCounter >= c_frameSize)
					return 0;
				if (!g_data_buf || g_data_pos >= g_data_len) {
					*dataByte = 0xFF;
					return PROC_FAIL;
				}
				*dataByte = g_data_buf[g_data_pos++];
				d_CSU.csValue += ((unsigned int)(*dataByte) &
						   (0xFFFFFFFFu >> (32 - d_CSU.csChunkSize)));
				d_currentAddress++;
				c_frameCounter++;
				return 1;
			}
			retVal = decomp_getByte(dataByte);
		} else {
			retVal = dataGetByte(dataByte, 1, &d_CSU);
		}
		return retVal;
	}

	if (d_requestNewData || dataSet != d_toc[d_currentDataSetIndex].ID) {
		if (!dataRequestSet(dataSet))
			return PROC_FAIL;
		d_currentSize = 0;
		for (i = 0; i < DATA_BUFFER_SIZE; i++) {
			if (g_dataBufferArr[i].ID == dataSet) {
				bufferSize = g_dataBufferArr[i].address;
				break;
			}
		}
		for (i = 0; i < bufferSize; i++)
			HLDataGetByte(dataSet, &tempChar, uncomp_bitsize);
	}

	if (d_toc[d_currentDataSetIndex].uncomp_size == 0) {
		*dataByte = 0xFF;
		return PROC_FAIL;
	}

	if (d_currentSize < d_toc[d_currentDataSetIndex].uncomp_size) {
		if (get_compression()) {
			if (uncomp_bitsize != 0 && !decomp_initFrame(uncomp_bitsize))
				return PROC_FAIL;
			retVal = decomp_getByte(dataByte);
		} else {
			retVal = dataGetByte(dataByte, 1, &d_CSU);
		}
		d_currentSize++;

		for (i = 0; i < DATA_BUFFER_SIZE; i++) {
			if (g_dataBufferArr[i].ID == dataSet) {
				if (d_currentSize != d_toc[d_currentDataSetIndex].uncomp_size)
					g_dataBufferArr[i].address = d_currentSize;
				else {
					g_dataBufferArr[i].ID      = 0x00;
					g_dataBufferArr[i].address = 0;
				}
				break;
			}
		}
		if (i == DATA_BUFFER_SIZE) {
			for (i = 0; i < DATA_BUFFER_SIZE; i++) {
				if (g_dataBufferArr[i].ID == 0x00) {
					g_dataBufferArr[i].ID      = dataSet;
					g_dataBufferArr[i].address = d_currentSize;
					break;
				}
			}
		}

		if (d_currentSize == d_toc[d_currentDataSetIndex].uncomp_size) {
			d_currentDataSetIndex = 0;
			d_requestNewData      = 1;
			if (!dataGetByte(&tempChar, 1, &d_CSU))
				return PROC_FAIL;
			if (!dataGetByte(&tempChar, 1, &d_CSU))
				return PROC_FAIL;
			if (!dataGetByte(&tempChar, 1, &d_CSU))
				return PROC_FAIL;
			if (!dataGetByte(&tempChar, 1, &d_CSU))
				return PROC_FAIL;
		}
		return retVal;
	}

	d_requestNewData = 1;
	return HLDataGetByte(dataSet, dataByte, uncomp_bitsize);
}

/*
 * Batch version of HLDataGetByte(): fetches `count` bytes into outBuf[].
 * Callers (hardware.c) used to call HLDataGetByte() once per byte, paying
 * one cross-translation-unit call per byte on top of whatever happens
 * inside it. This collapses that to one cross-file call per chunk.
 *
 * The V1-uncompressed-raw-passthrough case (by far the hottest path) is
 * fully inlined as a tight loop with zero per-byte function calls, byte
 * for byte identical to what count back-to-back HLDataGetByte() calls
 * would produce. Every other case (mid-RLE-run, V3 TOC format) falls back
 * to the exact same per-byte calls the caller used to make, so behavior
 * is unchanged there.
 */
int HLDataGetBytes(unsigned char dataSet, unsigned char *outBuf,
		   unsigned int count, unsigned int uncomp_bitsize)
{
	unsigned int k = 0;

	if (d_SSPIDatautilVersion == SSPI_DATAUTIL_VERSION1 && compression) {
		if (uncomp_bitsize != 0 && !decomp_initFrame(uncomp_bitsize))
			return 0;

		if (c_currentCounter == -1) {
			/*
			 * Cache the hot-loop state in locals so the compiler
			 * can keep them in registers instead of reloading each
			 * global from memory every iteration (measured to be
			 * the dominant remaining cost at -Os). Only written
			 * back to the real globals once, after the whole batch
			 * succeeds - safe because a failure anywhere in this
			 * loop aborts the whole SSPIEm() run, so no code ever
			 * observes the globals' state mid-batch.
			 */
			size_t local_pos          = g_data_pos;
			const size_t local_len    = g_data_len;
			const uint8_t *local_buf  = g_data_buf;
			unsigned int local_addr   = d_currentAddress;
			unsigned short local_fc   = c_frameCounter;
			const unsigned short local_fs = c_frameSize;
			unsigned int local_cs     = d_CSU.csValue;
			const unsigned int csmask = 0xFFFFFFFFu >> (32 - d_CSU.csChunkSize);

			for (; k < count; k++) {
				if (local_fc >= local_fs) {
					return 0;
				}
				if (!local_buf || local_pos >= local_len) {
					outBuf[k] = 0xFF;
					return 0;
				}
				outBuf[k] = local_buf[local_pos++];
				local_cs += ((unsigned int)outBuf[k] & csmask);
				local_addr++;
				local_fc++;
			}

			g_data_pos        = local_pos;
			d_currentAddress  = local_addr;
			c_frameCounter    = local_fc;
			d_CSU.csValue     = local_cs;
			return 1;
		}

		/* Mid-RLE-run (compression method 1/2): decomp_initFrame()
		 * above (if uncomp_bitsize != 0) already ran, so fetch the
		 * remaining bytes via decomp_getByte() directly - do not
		 * route back through HLDataGetByte() or it would re-trigger
		 * decomp_initFrame().
		 */
		for (; k < count; k++) {
			if (!decomp_getByte(&outBuf[k]))
				return 0;
		}
		return 1;
	}

	/* V1 uncompressed, or V3 TOC format: unchanged, one HLDataGetByte()
	 * call per byte exactly like the old caller loop did.
	 */
	for (; k < count; k++) {
		if (!HLDataGetByte(dataSet, &outBuf[k], k == 0 ? uncomp_bitsize : 0))
			return 0;
	}
	return 1;
}

int dataReadthroughComment(void)
{
	unsigned char currentByte = 0;
	int retVal                = 0;

	init_CS(&d_CSU, 16, 8);
	do {
		if (!dataGetByte(&currentByte, 0, NULL))
			break;
		retVal++;
	} while (currentByte != HENDCOMMENT);

	if (currentByte != HENDCOMMENT)
		return PROC_FAIL;
	return retVal;
}

int dataLoadTOC(short int storeTOC)
{
	unsigned char currentByte = 0;
	int i = 0, j = 0, retVal = 0;

	if (storeTOC) {
		for (i = 0; i < D_TOC_NUMBER; i++) {
			d_toc[i].ID           = 0;
			d_toc[i].uncomp_size  = 0;
			d_toc[i].compression  = 0;
			d_toc[i].address      = 0x00000000;
		}
	}

	if (!dataGetByte(&currentByte, 0, NULL))
		return PROC_FAIL;
	retVal++;
	if (storeTOC)
		d_tocNumber = currentByte;

	for (i = 0; i < d_tocNumber; i++) {
		if (!dataGetByte(&currentByte, 0, NULL) || currentByte != HTOC)
			return PROC_FAIL;
		retVal++;

		if (!dataGetByte(&currentByte, 0, NULL))
			return PROC_FAIL;
		if (storeTOC)
			d_toc[i].ID = currentByte;
		retVal++;

		if (!dataGetByte(&currentByte, 0, NULL))
			return PROC_FAIL;
		retVal++;

		if (storeTOC)
			d_toc[i].uncomp_size = 0;
		j = 0;
		do {
			if (!dataGetByte(&currentByte, 0, NULL))
				return PROC_FAIL;
			retVal++;
			if (storeTOC)
				d_toc[i].uncomp_size +=
					(unsigned long)((currentByte & 0x7F) << (7 * j));
			j++;
		} while (currentByte & 0x80);

		if (!dataGetByte(&currentByte, 0, NULL))
			return PROC_FAIL;
		if (storeTOC)
			d_toc[i].compression = currentByte;
		retVal++;

		if (storeTOC)
			d_toc[i].address = 0x00000000;
		for (j = 0; j < 4; j++) {
			if (!dataGetByte(&currentByte, 0, NULL))
				return PROC_FAIL;
			retVal++;
			if (storeTOC) {
				d_toc[i].address <<= 8;
				d_toc[i].address  += currentByte;
			}
		}
	}
	return retVal;
}

int dataRequestSet(unsigned char dataSet)
{
	int i = 0;
	unsigned char currentByte = 0;

	for (i = 0; i < d_tocNumber; i++) {
		if (d_toc[i].ID == dataSet) {
			d_currentDataSetIndex = i;
			break;
		}
	}
	if (i == d_tocNumber)
		return PROC_FAIL;

	if (d_currentAddress > d_toc[d_currentDataSetIndex].address) {
		i = d_currentDataSetIndex;
		dataReset(0);
		d_currentDataSetIndex = i;
	}
	set_compression(d_toc[d_currentDataSetIndex].compression);

	while (d_currentAddress < d_toc[d_currentDataSetIndex].address) {
		if (!dataGetByte(&currentByte, 1, NULL))
			return PROC_FAIL;
	}

	if (!dataGetByte(&currentByte, 1, &d_CSU))
		return PROC_FAIL;
	if (!dataGetByte(&currentByte, 1, &d_CSU))
		return PROC_FAIL;

	d_requestNewData = 0;
	return PROC_COMPLETE;
}

/* ------------------------------------------------------------------ */
/* Decompression                                                        */
/* ------------------------------------------------------------------ */

void set_compression(unsigned char cmp)
{
	compression = cmp;
}

unsigned char get_compression(void)
{
	return compression;
}

short int decomp_initFrame(int bitSize)
{
	unsigned char compressMethod = 0;

	if (!dataGetByte(&compressMethod, 1, &d_CSU))
		return 0;

	c_frameSize    = (unsigned short int)(bitSize / 8);
	if (bitSize % 8 != 0)
		c_frameSize++;
	c_frameCounter = 0;

	switch (compressMethod) {
	case 0x00:
		c_currentCounter = -1;
		break;
	case 0x01:
		c_currentCounter = 0;
		c_compByte = 0xFF;
		break;
	case 0x02:
		c_currentCounter = 0;
		c_compByte = 0x00;
		break;
	default:
		return 0;
	}
	return 1;
}

short int decomp_getByte(unsigned char *byteOut)
{
	if (c_frameCounter >= c_frameSize)
		return 0;

	switch (c_currentCounter) {
	case -1:
		if (!dataGetByte(byteOut, 1, &d_CSU))
			return 0;
		c_frameCounter++;
		return 1;

	case 0:
		if (!dataGetByte(byteOut, 1, &d_CSU))
			return 0;
		if (*byteOut == c_compByte) {
			if (!decomp_getNum())
				return 0;
			c_currentCounter--;
			c_frameCounter++;
			return 1;
		}
		c_frameCounter++;
		return 1;

	default:
		*byteOut = c_compByte;
		c_currentCounter--;
		c_frameCounter++;
		return 1;
	}
}

short int decomp_getNum(void)
{
	unsigned char byteIn = 0x80;

	if (!dataGetByte(&byteIn, 1, &d_CSU))
		return 0;
	c_currentCounter = (short int)byteIn;
	return 1;
}
