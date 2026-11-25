/*
 * Copyright 2023 Lattice Semiconductor Corp.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "core.h"
#include "hardware.h"
#include "intrface.h"
#include "opcode.h"
#include "debug.h"
#include "util.h"

#define MAXBUF		5000
#define MAXTRANSBUF	5000
#define HOLDAF		0
#define MAXSTACK	3
#define MAX_MASKSIZE	5000
#define MAX_DEBUGSTR	80
#define HEADERCRCSIZE	2

/*
 * proc_TRANS() nests: a REPEAT or LOOP inside a transaction runs its body
 * through SSPIEm_process(), which can start another transaction. With at
 * most MAXSTACK blocks nested inside the outermost REPEAT or LOOP, that is
 * at most MAXSTACK + 2 transaction levels.
 */
#define MAXTRANSDEPTH	(MAXSTACK + 2)

static const unsigned char version[] = {4, 0, 0};
static unsigned char algoBuffer[MAXBUF];
static unsigned char stack[MAXSTACK];

/* Too large for the thread stack, so one set per transaction level. */
static unsigned char trBuffers[MAXTRANSDEPTH][MAXTRANSBUF];
static unsigned char maskBuffers[MAXTRANSDEPTH][MAX_MASKSIZE / 8];
static unsigned int transDepth;

extern unsigned int a_uiCheckFailedRow;
extern unsigned int a_uiRowCount;

static unsigned char currentChannel;

unsigned char getCurrentChannel(void)
{
	return currentChannel;
}

int SSPIEm_init(unsigned int algoID)
{
	unsigned char currentByte = 0;
	int i                     = 0;
	unsigned int mask         = 0;
	CSU headerCS;

	init_CS(&headerCS, HEADERCRCSIZE * 8, 8);

	#ifdef DEBUG_LEVEL_1
	dbgu_init();
	#endif

	if (!SPI_init()) {
		#ifdef DEBUG_LEVEL_1
		dbgu_putint(DBGU_L1_ALGO_INIT, INIT_SPI_FAIL);
		#endif
		return ERROR_INIT_SPI;
	}

	#ifdef DEBUG_LEVEL_2
	dbgu_putint(DBGU_L2_INIT, INIT_BEGIN);
	#endif

	if (!algoInit()) {
		#ifdef DEBUG_LEVEL_1
		dbgu_putint(DBGU_L1_ALGO_INIT, INIT_ALGO_FAIL);
		#endif
		return ERROR_INIT_ALGO;
	}

	do {
		if (!VME_getByte(&currentByte, 0, 0, 0)) {
			#ifdef DEBUG_LEVEL_1
			dbgu_putint(DBGU_L1_ALGO_INIT, NO_ALGOID);
			#endif
			return ERROR_INIT;
		}
		putChunk(&headerCS, (unsigned int) currentByte);
		if (currentByte == HCOMMENT) {
			if (proc_HCOMMENT(0, 0, 0, &headerCS) == PROC_FAIL) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_ALGO_INIT, COMMENT_END_UNEXPECTED);
				#endif
				return ERROR_INIT;
			}
		}
	} while (currentByte == HCOMMENT);

	if (currentByte != ALGOID) {
		#ifdef DEBUG_LEVEL_1
		dbgu_putint(DBGU_L1_ALGO_INIT, NO_ALGOID);
		dbgu_putbyte("ALGOID", currentByte, ALGOID);
		#endif
		return ERROR_INIT;
	}
	for (i = 0; i < 4; i++) {
		if (VME_getByte(&currentByte, 0, 0, 0)) {
			putChunk(&headerCS, (unsigned int) currentByte);
			if (currentByte != (unsigned char)(algoID >> ((3 - i) * 8))) {
				if (algoID != 0xFFFFFFFF) {
					#ifdef DEBUG_LEVEL_1
					dbgu_putint(DBGU_L1_MISMATCH, NO_ALGOID);
					#endif
					return ERROR_INIT;
				}
			}
		} else {
			#ifdef DEBUG_LEVEL_1
			dbgu_putint(DBGU_L1_ALGO_INIT, NO_ALGOID);
			#endif
			return ERROR_INIT;
		}
	}

	if (!VME_getByte(&currentByte, 0, 0, 0) || currentByte != VERSION) {
		#ifdef DEBUG_LEVEL_1
		dbgu_putint(DBGU_L1_ALGO_INIT, NO_VERSION);
		dbgu_putbyte("VERSION", currentByte, VERSION);
		#endif
		return ERROR_INIT;
	}
	putChunk(&headerCS, (unsigned int) currentByte);
	for (i = 0; i < 3; i++) {
		if (VME_getByte(&currentByte, 0, 0, 0)) {
			putChunk(&headerCS, (unsigned int) currentByte);
			if (currentByte > version[i]) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_MISMATCH, NO_VERSION);
				#endif
				return ERROR_INIT_VERSION;
			}
		} else {
			#ifdef DEBUG_LEVEL_1
			dbgu_putint(DBGU_L1_ALGO_INIT, NO_VERSION);
			#endif
			return ERROR_INIT;
		}
	}

	if (!VME_getByte(&currentByte, 0, 0, 0) || currentByte != BUFFERREQ) {
		#ifdef DEBUG_LEVEL_1
		dbgu_putint(DBGU_L1_ALGO_INIT, NO_BUFFERREQ);
		dbgu_putbyte("BUFFERREQ", currentByte, BUFFERREQ);
		#endif
		return ERROR_INIT;
	}
	putChunk(&headerCS, (unsigned int) currentByte);
	/*
	 * The buffer and mask size requests are one byte each, so they can
	 * never exceed MAXBUF or MAX_MASKSIZE. Sizes are checked where the
	 * buffers are filled instead.
	 */
	if (!VME_getByte(&currentByte, 0, 0, 0)) {
		#ifdef DEBUG_LEVEL_1
		dbgu_putint(DBGU_L1_MISMATCH, NO_BUFFERREQ);
		#endif
		return ERROR_INIT;
	}
	putChunk(&headerCS, (unsigned int) currentByte);

	if (!VME_getByte(&currentByte, 0, 0, 0) || currentByte != STACKREQ) {
		#ifdef DEBUG_LEVEL_1
		dbgu_putint(DBGU_L1_ALGO_INIT, NO_STACKREQ);
		dbgu_putbyte("STACKREQ", currentByte, STACKREQ);
		#endif
		return ERROR_INIT;
	}
	putChunk(&headerCS, (unsigned int) currentByte);
	if (!VME_getByte(&currentByte, 0, 0, 0) || currentByte > MAXSTACK) {
		#ifdef DEBUG_LEVEL_1
		dbgu_putint(DBGU_L1_MISMATCH, NO_STACKREQ);
		#endif
		return ERROR_INIT;
	}
	putChunk(&headerCS, (unsigned int) currentByte);

	if (!VME_getByte(&currentByte, 0, 0, 0) || currentByte != MASKBUFREQ) {
		#ifdef DEBUG_LEVEL_1
		dbgu_putint(DBGU_L1_ALGO_INIT, NO_MASKBUFREQ);
		dbgu_putbyte("MASKBUFREQ", currentByte, MASKBUFREQ);
		#endif
		return ERROR_INIT;
	}
	putChunk(&headerCS, (unsigned int) currentByte);
	if (!VME_getByte(&currentByte, 0, 0, 0)) {
		#ifdef DEBUG_LEVEL_1
		dbgu_putint(DBGU_L1_MISMATCH, NO_MASKBUFREQ);
		#endif
		return ERROR_INIT;
	}
	putChunk(&headerCS, (unsigned int) currentByte);

	if (!VME_getByte(&currentByte, 0, 0, 0) || currentByte != HCHANNEL) {
		#ifdef DEBUG_LEVEL_1
		dbgu_putint(DBGU_L1_ALGO_INIT, NO_CHANNEL);
		dbgu_putbyte("HCHANNEL", currentByte, HCHANNEL);
		#endif
		return ERROR_INIT;
	}
	putChunk(&headerCS, (unsigned int) currentByte);
	if (!VME_getByte(&currentByte, 0, 0, 0)) {
		#ifdef DEBUG_LEVEL_1
		dbgu_putint(DBGU_L1_ALGO_INIT, NO_CHANNEL);
		#endif
		return ERROR_INIT;
	}
	putChunk(&headerCS, (unsigned int) currentByte);
	currentChannel = currentByte;

	if (!dataInit())
		return ERROR_INIT_DATA;

	if (!VME_getByte(&currentByte, 0, 0, 0)) {
		#ifdef DEBUG_LEVEL_1
		dbgu_putint(DBGU_L1_ALGO_INIT, NO_COMPRESSION);
		#endif
		return ERROR_INIT;
	}
	putChunk(&headerCS, (unsigned int) currentByte);
	if (currentByte == COMPRESSION || currentByte == HCOMMENT) {
		if (!VME_getByte(&currentByte, 0, 0, 0)) {
			#ifdef DEBUG_LEVEL_1
			dbgu_putint(DBGU_L1_ALGO_INIT, NO_COMPRESSION);
			#endif
			return ERROR_INIT;
		}
		putChunk(&headerCS, currentByte);
	} else {
		#ifdef DEBUG_LEVEL_1
		dbgu_putint(DBGU_L1_ALGO_INIT, NO_COMPRESSION);
		dbgu_putbyte("COMPRESSION", currentByte, COMPRESSION);
		#endif
		return ERROR_INIT;
	}

	if (!VME_getByte(&currentByte, 0, 0, 0) || currentByte != HEADERCRC) {
		#ifdef DEBUG_LEVEL_1
		dbgu_putint(DBGU_L1_ALGO_INIT, NO_HEADERCS);
		dbgu_putbyte("HEADERCRC", currentByte, HEADERCRC);
		#endif
		return ERROR_INIT;
	}
	for (i = 0; i < HEADERCRCSIZE; i++) {
		if (!VME_getByte(&currentByte, 0, 0, 0)) {
			#ifdef DEBUG_LEVEL_1
			dbgu_putint(DBGU_L1_ALGO_INIT, NO_HEADERCS);
			#endif
			return ERROR_INIT;
		}
		mask = 0xFF << (8 * (HEADERCRCSIZE - i - 1));
		if (currentByte !=
		    ((headerCS.csValue & mask) >> (8 * (HEADERCRCSIZE - i - 1))) &&
		    currentByte != 0xFF) {
			#ifdef DEBUG_LEVEL_1
			dbgu_putint(DBGU_L1_MISMATCH, NO_HEADERCS);
			#endif
			return ERROR_INIT_CHECKSUM;
		}
	}

	if (!VME_getByte(&currentByte, 0, 0, 0) || currentByte != STARTOFALGO) {
		#ifdef DEBUG_LEVEL_1
		dbgu_putint(DBGU_L1_ALGO_INIT, NO_STARTOFALGO);
		dbgu_putbyte("STARTOFALGO", currentByte, STARTOFALGO);
		#endif
		return ERROR_INIT;
	}
	#ifdef DEBUG_LEVEL_2
	dbgu_putint(DBGU_L2_INIT, INIT_COMPLETE);
	#endif

	a_uiCheckFailedRow = 0;
	a_uiRowCount       = 0;
	return PROC_COMPLETE;
}

int SSPIEm_process(unsigned char *bufAlgo, unsigned int bufAlgoSize)
{
	unsigned int  bufAlgoIndex = 0;
	short int     procReturn   = PROC_COMPLETE;
	unsigned char currentByte  = 0;
	unsigned int  temp         = 0;

	#ifdef DEBUG_LEVEL_2
	if (bufAlgo == 0)
		dbgu_putint(DBGU_L2_PROC, START_PROC);
	else
		dbgu_putint(DBGU_L2_PROC, START_PROC_BUFFER);
	#endif

	while (procReturn == PROC_COMPLETE) {
		if (!VME_getByte(&currentByte, bufAlgo, bufAlgoSize, &bufAlgoIndex)) {
			if (bufAlgo != 0) {
				#ifdef DEBUG_LEVEL_2
				dbgu_putint(DBGU_L2_PROC, END_PROC_BUFFER);
				#endif
				return PROC_OVER;
			}
			#ifdef DEBUG_LEVEL_1
			dbgu_putint(DBGU_L1_ALGO_PROC, UNABLE_TO_GET_BYTE);
			#endif
			return ERROR_PROC_ALGO;
		}

		switch (currentByte) {
		case HCOMMENT:
			if (proc_HCOMMENT(bufAlgo, bufAlgoSize, &bufAlgoIndex, 0) == PROC_FAIL) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_ALGO_PROC, COMMENT_END_UNEXPECTED);
				#endif
				return ERROR_PROC_ALGO;
			}
			break;

		case STARTTRAN:
			#ifdef DEBUG_LEVEL_2
			dbgu_putint(DBGU_L2_PROC, ENTER_STARTTRAN);
			#endif
			if (TRANS_starttranx(getCurrentChannel()) == PROC_FAIL) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_TRANX_PROC, STARTTRAN_FAIL);
				#endif
				return ERROR_PROC_HARDWARE;
			}
			break;

		case TRANSIN:
		case TRANSOUT:
			if (bufAlgo == 0)
				procReturn = proc_TRANS(bufAlgo, bufAlgoSize, &bufAlgoIndex,
							getCurrentChannel(), currentByte);
			else
				procReturn = proc_TRANS(&bufAlgo[bufAlgoIndex],
							bufAlgoSize - bufAlgoIndex,
							&bufAlgoIndex, getCurrentChannel(),
							currentByte);
			if (procReturn <= 0) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_PROCESS, TRANX_FAIL);
				dbgu_puttrans(currentByte, getCurrentChannel(), procReturn);
				#endif
			}
			break;

		case RUNCLOCK:
			#ifdef DEBUG_LEVEL_2
			dbgu_putint(DBGU_L2_PROC, ENTER_RUNCLOCK);
			#endif
			temp = VME_getNumber(bufAlgo, bufAlgoSize, &bufAlgoIndex, 0);
			if (temp == PROC_FAIL) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_PROCESS, RUNCLOCK_FAIL);
				#endif
				procReturn = ERROR_PROC_ALGO;
			} else {
				TRANS_runClk(temp);
			}
			break;

		case REPEAT:
			#ifdef DEBUG_LEVEL_2
			dbgu_putint(DBGU_L2_PROC, ENTER_REPEAT);
			#endif
			temp = VME_getNumber(bufAlgo, bufAlgoSize, &bufAlgoIndex, 0);
			if (temp == PROC_FAIL) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_ALGO_PROC, NO_NUMBER_OF_REPEAT);
				#endif
				procReturn = ERROR_PROC_ALGO;
			} else {
				a_uiCheckFailedRow = 1;
				a_uiRowCount       = 1;
				if (bufAlgo == 0)
					procReturn = proc_REPEAT(bufAlgo, bufAlgoSize,
								 &bufAlgoIndex, temp);
				else
					procReturn = proc_REPEAT(&bufAlgo[bufAlgoIndex],
								 bufAlgoSize - bufAlgoIndex,
								 &bufAlgoIndex, temp);
				a_uiCheckFailedRow = 0;
				if (procReturn <= 0) {
					#ifdef DEBUG_LEVEL_1
					dbgu_putint(DBGU_L1_PROCESS, REPEAT_FAIL);
					#endif
				}
			}
			break;

		case LOOP:
			#ifdef DEBUG_LEVEL_2
			dbgu_putint(DBGU_L2_PROC, ENTER_LOOP);
			#endif
			temp = VME_getNumber(bufAlgo, bufAlgoSize, &bufAlgoIndex, 0);
			if (temp == PROC_FAIL) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_ALGO_PROC, NO_NUMBER_OF_LOOP);
				#endif
				procReturn = ERROR_PROC_ALGO;
			} else {
				if (bufAlgo == 0)
					procReturn = proc_LOOP(bufAlgo, bufAlgoSize,
							       &bufAlgoIndex, temp);
				else
					procReturn = proc_LOOP(&bufAlgo[bufAlgoIndex],
							       bufAlgoSize - bufAlgoIndex,
							       &bufAlgoIndex, temp);
				if (procReturn <= 0) {
					#ifdef DEBUG_LEVEL_1
					dbgu_putint(DBGU_L1_PROCESS, LOOP_FAIL);
					#endif
					procReturn = ERROR_LOOP_COND;
				}
			}
			break;

		case WAIT:
			#ifdef DEBUG_LEVEL_2
			dbgu_putint(DBGU_L2_PROC, ENTER_WAIT);
			#endif
			temp = VME_getNumber(bufAlgo, bufAlgoSize, &bufAlgoIndex, 0);
			if (temp == PROC_FAIL) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_ALGO_PROC, NO_NUMBER_OF_WAIT);
				#endif
				procReturn = ERROR_PROC_ALGO;
			} else {
				procReturn = TRANS_wait(temp);
			}
			break;

		case RESETDATA:
			if (!dataReset(1)) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_PROCESS, RESETDATA_FAIL);
				#endif
				procReturn = ERROR_PROC_DATA;
			}
			break;

		case ENDTRAN:
			if (!TRANS_endtranx()) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_TRANX_PROC, ENDTRAN_FAIL);
				#endif
				procReturn = ERROR_PROC_HARDWARE;
			}
			break;

		case ENDOFALGO:
			#ifdef DEBUG_LEVEL_2
			if (bufAlgo != 0)
				dbgu_putint(DBGU_L2_PROC, END_PROC_BUFFER);
			else
				dbgu_putint(DBGU_L2_PROC, END_PROC);
			#endif
			procReturn = PROC_OVER;
			break;

		case TRSTTOGGLE:
			temp = VME_getNumber(bufAlgo, bufAlgoSize, &bufAlgoIndex, 0);
			procReturn = TRANS_trsttoggle(temp);
			break;

		default:
			#ifdef DEBUG_LEVEL_1
			dbgu_putint(DBGU_L1_ALGO_PROC, UNRECOGNIZED_OPCODE);
			#endif
			return ERROR_PROC_ALGO;
		}
	}

	if (bufAlgo == 0) {
		if (!algoFinal())
			procReturn = ERROR_PROC_ALGO;
		if (!dataFinal())
			procReturn = ERROR_PROC_DATA;
		if (!SPI_final())
			procReturn = ERROR_PROC_HARDWARE;
	}
	return procReturn;
}

#define NO_DATA    0
#define BUFFER_TX  1
#define BUFFER_RX  2
#define DATA_TX    3
#define DATA_RX    4

/* A mask is applied byte by byte, so it must cover the whole transfer. */
static int mask_covers(short int flag_mask, int maskNum, int byteNum)
{
	if (!flag_mask || byteNum <= maskNum)
		return 1;
	#ifdef DEBUG_LEVEL_1
	dbgu_putint(DBGU_L1_ALGO_TRANX, NO_TRANSIN_MASK);
	#endif
	return 0;
}

static int proc_TRANS_level(unsigned char *bufAlgo, unsigned int bufAlgoSize,
			    unsigned int *absbufAlgoIndex, unsigned char channel,
			    unsigned char currentByte, unsigned char *trBuffer,
			    unsigned char *maskBuffer)
{
	int trCount         = 0;
	unsigned int bufAlgoIndex = 0;
	short int flag_mask   = 0;
	short int flag_transin = 0;
	int byteNum = 0;
	int maskNum = 0;
	short int retVal = 0;
	unsigned int mismatch = 0;
	int temp;
	int i;

	while (retVal != PROC_OVER) {
		switch (currentByte) {
		case HCOMMENT:
			if (proc_HCOMMENT(bufAlgo, bufAlgoSize, &bufAlgoIndex, 0) == PROC_FAIL) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_ALGO_PROC, COMMENT_END_UNEXPECTED);
				#endif
				return ERROR_PROC_ALGO;
			}
			break;

		case WAIT:
			temp = VME_getNumber(bufAlgo, bufAlgoSize, &bufAlgoIndex, 0);
			if (temp == PROC_FAIL) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_ALGO_PROC, NO_NUMBER_OF_WAIT);
				#endif
				return ERROR_PROC_ALGO;
			}
			TRANS_wait(temp);
			break;

		case RUNCLOCK:
			temp = VME_getNumber(bufAlgo, bufAlgoSize, &bufAlgoIndex, 0);
			if (temp == PROC_FAIL) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_ALGO_PROC, NO_NUMBER_OF_WAIT);
				#endif
				return ERROR_PROC_ALGO;
			}
			TRANS_runClk(temp);
			break;

		case TRANSOUT:
			#ifdef DEBUG_LEVEL_2
			dbgu_putint(8, 2);
			#endif
			trCount = VME_getNumber(bufAlgo, bufAlgoSize, &bufAlgoIndex, 0);
			if (trCount == PROC_FAIL || trCount < 0 || trCount > MAXTRANSBUF * 8) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_ALGO_TRANX, NO_TRANSOUT_SIZE);
				#endif
				return ERROR_PROC_ALGO;
			}
			byteNum = trCount / 8;
			if (trCount % 8 != 0)
				byteNum++;
			if (!VME_getByte(&currentByte, bufAlgo, bufAlgoSize, &bufAlgoIndex)) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_ALGO_TRANX, NO_TRANSOUT_TYPE);
				#endif
				return ERROR_PROC_ALGO;
			}
			if (currentByte == ALGODATA) {
				for (i = 0; i < byteNum; i++) {
					if (!VME_getByte(&trBuffer[i], bufAlgo, bufAlgoSize,
							 &bufAlgoIndex)) {
						#ifdef DEBUG_LEVEL_1
						dbgu_putint(DBGU_L1_ALGO_TRANX, NO_TRANSOUT_DATA);
						#endif
						return ERROR_PROC_ALGO;
					}
				}
				retVal = TRANS_transceive_stream(trCount, trBuffer, 0, NO_DATA,
								 0, flag_mask, maskBuffer);
				if (retVal <= 0 && retVal != ERROR_VERIFICATION) {
					#ifdef DEBUG_LEVEL_1
					dbgu_putint(DBGU_L1_TRANX_PROC, TRANX_OPCODE_FAIL);
					#endif
					return retVal;
				}
			} else if (currentByte == PROGDATAEH) {
				retVal = TRANS_transceive_stream(0, trBuffer, trCount, DATA_TX,
								 &currentByte, flag_mask,
								 maskBuffer);
				if (retVal <= 0) {
					#ifdef DEBUG_LEVEL_1
					dbgu_putint(DBGU_L1_TRANX_PROC, TRANX_OUT_PROG_FAIL);
					#endif
					return retVal;
				}
			} else {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_ALGO_TRANX, NO_TRANSOUT_TYPE);
				#endif
				return ERROR_PROC_ALGO;
			}
			flag_transin = 0;
			break;

		case ALGODATA:
			if (!flag_transin) {
				retVal = TRANS_transceive_stream(0, 0, trCount, BUFFER_TX,
								 trBuffer, flag_mask, maskBuffer);
				if (retVal <= 0) {
					#ifdef DEBUG_LEVEL_1
					dbgu_putint(DBGU_L1_TRANX_PROC, TRANX_OUT_ALGO_FAIL);
					#endif
					return retVal;
				}
			} else {
				if (!mask_covers(flag_mask, maskNum, byteNum))
					return ERROR_PROC_ALGO;
				retVal = TRANS_transceive_stream(0, 0, trCount, BUFFER_RX,
								 trBuffer, flag_mask, maskBuffer);
				if (retVal <= 0 && retVal != ERROR_VERIFICATION) {
					#ifdef DEBUG_LEVEL_1
					dbgu_putint(DBGU_L1_TRANX_PROC, TRANX_IN_ALGO_FAIL);
					#endif
					return retVal;
				}
				for (i = 0; i < byteNum; i++) {
					if (!VME_getByte(&currentByte, bufAlgo, bufAlgoSize,
							 &bufAlgoIndex)) {
						#ifdef DEBUG_LEVEL_1
						dbgu_putint(DBGU_L1_ALGO_TRANX, NO_TRANSIN_DATA);
						#endif
						return ERROR_PROC_ALGO;
					}
					if (flag_mask) {
						trBuffer[i]  = trBuffer[i] & maskBuffer[i];
						currentByte  = currentByte & maskBuffer[i];
					} else if (i == byteNum - 1 && trCount % 8 != 0) {
						trBuffer[i] = trBuffer[i] &
							(~((unsigned char)(0xFF >> (trCount % 8))));
					}
					if (trBuffer[i] != currentByte) {
						mismatch++;
						#ifdef DEBUG_LEVEL_1
						dbgu_putcompare(i, trBuffer[i], currentByte);
						#endif
					}
				}
			}
			break;

		case PROGDATA:
			if (!flag_transin) {
				retVal = TRANS_transceive_stream(0, trBuffer, trCount, DATA_TX,
								 0, flag_mask, maskBuffer);
				if (retVal <= 0) {
					#ifdef DEBUG_LEVEL_1
					dbgu_putint(DBGU_L1_TRANX_PROC, TRANX_OUT_PROG_FAIL);
					#endif
					return retVal;
				}
			} else {
				if (!mask_covers(flag_mask, maskNum, byteNum))
					return ERROR_PROC_ALGO;
				retVal = TRANS_transceive_stream(0, trBuffer, trCount, DATA_RX,
								 0, flag_mask, maskBuffer);
				if (retVal <= 0 && retVal != ERROR_VERIFICATION) {
					#ifdef DEBUG_LEVEL_1
					dbgu_putint(DBGU_L1_TRANX_PROC, TRANX_IN_PROG_FAIL);
					#endif
					return retVal;
				}
			}
			break;

		case PROGDATAEH:
			if (!flag_transin) {
				retVal = TRANS_transceive_stream(0, trBuffer, trCount, DATA_TX,
								 &currentByte, flag_mask,
								 maskBuffer);
				if (retVal <= 0) {
					#ifdef DEBUG_LEVEL_1
					dbgu_putint(DBGU_L1_TRANX_PROC, TRANX_OUT_PROG_FAIL);
					#endif
					return retVal;
				}
			} else {
				if (!mask_covers(flag_mask, maskNum, byteNum))
					return ERROR_PROC_ALGO;
				retVal = TRANS_transceive_stream(0, trBuffer, trCount, DATA_RX,
								 &currentByte, flag_mask,
								 maskBuffer);
				if (retVal <= 0 && retVal != ERROR_VERIFICATION) {
					#ifdef DEBUG_LEVEL_1
					dbgu_putint(DBGU_L1_TRANX_PROC, TRANX_IN_PROG_FAIL);
					#endif
					return retVal;
				} else if (retVal == ERROR_VERIFICATION) {
					mismatch = 1;
				}
			}
			break;

		case TRANSIN:
			trCount = VME_getNumber(bufAlgo, bufAlgoSize, &bufAlgoIndex, 0);
			if (trCount == PROC_FAIL || trCount < 0 || trCount > MAXTRANSBUF * 8) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_ALGO_TRANX, NO_TRANSIN_SIZE);
				#endif
				return ERROR_PROC_ALGO;
			}
			byteNum = trCount / 8;
			if (trCount % 8 != 0)
				byteNum++;
			flag_transin = 1;
			break;

		case MASK:
			/* Skipping the mask would parse its bytes as opcodes. */
			if (byteNum > MAX_MASKSIZE / 8) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_ALGO_TRANX, NO_TRANSIN_MASK);
				#endif
				return ERROR_PROC_ALGO;
			}
			for (i = 0; i < byteNum; i++) {
				if (!VME_getByte(&maskBuffer[i], bufAlgo, bufAlgoSize,
						 &bufAlgoIndex)) {
					#ifdef DEBUG_LEVEL_1
					dbgu_putint(DBGU_L1_ALGO_TRANX, NO_TRANSIN_MASK);
					#endif
					return ERROR_PROC_ALGO;
				}
			}
			maskNum = byteNum;
			flag_mask = 1;
			break;

		case ENDTRAN:
			if (!TRANS_endtranx()) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_TRANX_PROC, ENDTRAN_FAIL);
				#endif
				return ERROR_PROC_HARDWARE;
			}
			if (bufAlgo != 0)
				(*absbufAlgoIndex) += bufAlgoIndex;
			#ifdef DEBUG_LEVEL_1
			if (mismatch)
				dbgu_putmismatch(mismatch);
			#endif
			return mismatch ? ERROR_VERIFICATION : PROC_COMPLETE;

		case REPEAT:
			temp = VME_getNumber(bufAlgo, bufAlgoSize, &bufAlgoIndex, 0);
			if (temp == PROC_FAIL) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_ALGO_PROC, NO_NUMBER_OF_REPEAT);
				#endif
				return ERROR_PROC_ALGO;
			}
			if (bufAlgo == 0)
				retVal = proc_REPEAT(bufAlgo, bufAlgoSize, &bufAlgoIndex, temp);
			else
				retVal = proc_REPEAT(&bufAlgo[bufAlgoIndex],
						     bufAlgoSize - bufAlgoIndex,
						     &bufAlgoIndex, temp);
			if (retVal <= 0) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_PROCESS, REPEAT_FAIL);
				#endif
				return ERROR_PROC_ALGO;
			}
			break;

		case RESETDATA:
			if (!dataReset(1)) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_PROCESS, RESETDATA_FAIL);
				#endif
				return ERROR_PROC_DATA;
			}
			break;

		case LOOP:
			#ifdef DEBUG_LEVEL_2
			dbgu_putint(DBGU_L2_PROC, ENTER_LOOP);
			#endif
			temp = VME_getNumber(bufAlgo, bufAlgoSize, &bufAlgoIndex, 0);
			if (temp == PROC_FAIL) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_ALGO_PROC, NO_NUMBER_OF_LOOP);
				#endif
				return ERROR_PROC_ALGO;
			}
			if (bufAlgo == 0)
				retVal = proc_LOOP(bufAlgo, bufAlgoSize, &bufAlgoIndex, temp);
			else
				retVal = proc_LOOP(&bufAlgo[bufAlgoIndex],
						   bufAlgoSize - bufAlgoIndex,
						   &bufAlgoIndex, temp);
			if (retVal <= 0) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_PROCESS, LOOP_FAIL);
				#endif
				return ERROR_LOOP_COND;
			}
			break;

		default:
			if (bufAlgo != 0) {
				(*absbufAlgoIndex) += bufAlgoIndex;
				return mismatch ? ERROR_VERIFICATION : PROC_COMPLETE;
			}
			#ifdef DEBUG_LEVEL_1
			dbgu_putint(DBGU_L1_ALGO_TRANX, UNRECOGNIZED_OPCODE);
			#endif
			return ERROR_PROC_ALGO;
		}

		if (!VME_getByte(&currentByte, bufAlgo, bufAlgoSize, &bufAlgoIndex)) {
			#ifdef DEBUG_LEVEL_1
			dbgu_putint(DBGU_L1_ALGO_TRANX, NO_TRANX_OPCODE);
			#endif
			return ERROR_PROC_ALGO;
		}
	}

	if (bufAlgo != 0)
		(*absbufAlgoIndex) += bufAlgoIndex;

	if (retVal <= 0)
		return retVal;

	if (mismatch) {
		#ifdef DEBUG_LEVEL_1
		dbgu_putint(DBGU_L1_TRANX_PROC, COMPARE_FAIL);
		dbgu_putint(8, mismatch);
		#endif
		return ERROR_VERIFICATION;
	}
	return PROC_COMPLETE;
}

int proc_TRANS(unsigned char *bufAlgo, unsigned int bufAlgoSize,
	       unsigned int *absbufAlgoIndex, unsigned char channel,
	       unsigned char currentByte)
{
	unsigned int level = transDepth;
	int retVal;

	if (level >= MAXTRANSDEPTH) {
		#ifdef DEBUG_LEVEL_1
		dbgu_putint(DBGU_L1_PROCESS, TRANX_FAIL);
		#endif
		return ERROR_PROC_ALGO;
	}

	transDepth++;
	retVal = proc_TRANS_level(bufAlgo, bufAlgoSize, absbufAlgoIndex, channel,
				  currentByte, trBuffers[level], maskBuffers[level]);
	transDepth--;
	return retVal;
}

int proc_REPEAT(unsigned char *bufAlgo, unsigned int bufAlgoSize,
		unsigned int *absBufAlgoIndex, unsigned int LoopMax)
{
	unsigned char    *bufferPtr   = 0;
	unsigned int      bufferSize  = 0;
	unsigned int      loopCount   = 0;
	unsigned int      stackIndex  = 0;
	unsigned char     currentByte = 0;
	unsigned int      bufAlgoIndex = 0;
	int               flag         = 1;
	int i = 0;

	if (bufAlgo == 0) {
		for (i = 0; i < MAXBUF; i++)
			algoBuffer[i] = 0;
		bufferPtr = algoBuffer;
	} else {
		bufferPtr = bufAlgo;
	}

	#ifdef DEBUG_LEVEL_2
	dbgu_putint(DBGU_L2_REPEAT, PREPARE_BUFFER);
	#endif

	do {
		if (!VME_getByte(&currentByte, bufAlgo, bufAlgoSize, &bufAlgoIndex)) {
			#ifdef DEBUG_LEVEL_1
			dbgu_putint(DBGU_L1_REPEAT, BUFFER_FAIL);
			#endif
			return ERROR_PROC_ALGO;
		}
		if (currentByte == HCOMMENT) {
			if (proc_HCOMMENT(bufAlgo, bufAlgoSize, &bufAlgoIndex, 0) == PROC_FAIL) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_REPEAT, REPEAT_COMMENT_FAIL);
				#endif
				return ERROR_PROC_ALGO;
			}
		} else if (currentByte == LOOP || currentByte == REPEAT) {
			if (stackIndex >= MAXSTACK) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_REPEAT, STACK_MISMATCH);
				#endif
				return ERROR_PROC_ALGO;
			}
			stack[stackIndex++] = currentByte;
		} else if (currentByte == ENDREPEAT) {
			if (stackIndex == 0) {
				flag = 0;
			} else {
				if (stack[stackIndex - 1] != REPEAT) {
					#ifdef DEBUG_LEVEL_1
					dbgu_putint(DBGU_L1_REPEAT, STACK_MISMATCH);
					#endif
					return ERROR_PROC_ALGO;
				}
				stackIndex--;
			}
		} else if (currentByte == ENDLOOP) {
			if (stackIndex == 0 || stack[stackIndex - 1] != LOOP) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_REPEAT, STACK_MISMATCH);
				#endif
				return ERROR_PROC_ALGO;
			}
			stackIndex--;
		}

		if (flag == 1 && currentByte != HCOMMENT) {
			if (bufferSize >= MAXBUF) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_REPEAT, REPEAT_SIZE_EXCEED);
				#endif
				return ERROR_PROC_ALGO;
			}
			if (bufAlgo == 0)
				algoBuffer[bufferSize] = currentByte;
			bufferSize++;
		}
	} while (flag == 1);

	#ifdef DEBUG_LEVEL_2
	dbgu_putint(DBGU_L2_REPEAT, FINISH_BUFFER);
	#endif

	bufAlgoIndex = 0;
	flag         = 0;
	loopCount    = 0;

	#ifdef DEBUG_LEVEL_2
	dbgu_putint(DBGU_L2_REPEAT, START_PROC_REPEAT);
	#endif

	do {
		flag = SSPIEm_process(bufferPtr, bufferSize);
		loopCount++;
	} while (flag == PROC_OVER && loopCount < LoopMax);

	if (flag <= 0) {
		#ifdef DEBUG_LEVEL_1
		dbgu_putint(DBGU_L1_REPEAT, REPEAT_COND_FAIL);
		#endif
		(*absBufAlgoIndex) += bufferSize + 1;
		return flag;
	}

	#ifdef DEBUG_LEVEL_2
	dbgu_putint(DBGU_L2_REPEAT, END_PROC_REPEAT);
	#endif
	(*absBufAlgoIndex) += bufferSize + 1;
	return PROC_COMPLETE;
}

int proc_LOOP(unsigned char *bufAlgo, unsigned int bufAlgoSize,
	      unsigned int *absBufAlgoIndex, unsigned int LoopMax)
{
	unsigned char    *bufferPtr    = 0;
	unsigned int      bufferSize   = 0;
	unsigned int      loopCount    = 0;
	unsigned int      stackIndex   = 0;
	unsigned char     currentByte  = 0;
	unsigned int      bufAlgoIndex = 0;
	int               flag         = 1;
	int i = 0;

	if (bufAlgo == 0) {
		for (i = 0; i < MAXBUF; i++)
			algoBuffer[i] = 0;
		bufferPtr = algoBuffer;
	} else {
		bufferPtr = bufAlgo;
	}

	#ifdef DEBUG_LEVEL_2
	dbgu_putint(DBGU_L2_LOOP, PREPARE_BUFFER);
	#endif

	do {
		if (!VME_getByte(&currentByte, bufAlgo, bufAlgoSize, &bufAlgoIndex)) {
			#ifdef DEBUG_LEVEL_1
			dbgu_putint(DBGU_L1_LOOP, BUFFER_FAIL);
			#endif
			return ERROR_PROC_ALGO;
		}
		if (currentByte == HCOMMENT) {
			if (proc_HCOMMENT(bufAlgo, bufAlgoSize, &bufAlgoIndex, 0) == PROC_FAIL) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_REPEAT, LOOP_COMMENT_FAIL);
				#endif
				return ERROR_PROC_ALGO;
			}
		} else if (currentByte == LOOP || currentByte == REPEAT) {
			if (stackIndex >= MAXSTACK) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_LOOP, STACK_MISMATCH);
				#endif
				return ERROR_PROC_ALGO;
			}
			stack[stackIndex++] = currentByte;
		} else if (currentByte == ENDREPEAT) {
			if (stackIndex == 0 || stack[stackIndex - 1] != REPEAT) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_LOOP, STACK_MISMATCH);
				#endif
				return ERROR_PROC_ALGO;
			}
			stackIndex--;
		} else if (currentByte == ENDLOOP) {
			if (stackIndex == 0) {
				flag = 0;
			} else {
				if (stack[stackIndex - 1] != LOOP) {
					#ifdef DEBUG_LEVEL_1
					dbgu_putint(DBGU_L1_LOOP, STACK_MISMATCH);
					#endif
					return ERROR_PROC_ALGO;
				}
				stackIndex--;
			}
		}

		if (flag == 1 && currentByte != HCOMMENT) {
			if (bufferSize >= MAXBUF) {
				#ifdef DEBUG_LEVEL_1
				dbgu_putint(DBGU_L1_LOOP, LOOP_SIZE_EXCEED);
				#endif
				return ERROR_PROC_ALGO;
			}
			if (bufAlgo == 0)
				algoBuffer[bufferSize] = currentByte;
			bufferSize++;
		}
	} while (flag == 1);

	#ifdef DEBUG_LEVEL_2
	dbgu_putint(DBGU_L2_LOOP, FINISH_BUFFER);
	#endif

	bufAlgoIndex = 0;
	flag         = 0;
	loopCount    = 0;

	#ifdef DEBUG_LEVEL_2
	dbgu_putint(DBGU_L2_LOOP, START_PROC_LOOP);
	#endif

	do {
		flag = SSPIEm_process(bufferPtr, bufferSize);
		loopCount++;
	} while (flag <= 0 && loopCount < LoopMax);

	if (flag <= 0) {
		#ifdef DEBUG_LEVEL_1
		dbgu_putint(DBGU_L1_LOOP, LOOP_COND_FAIL);
		#endif
		(*absBufAlgoIndex) += bufferSize + 1;
		return flag;
	}

	#ifdef DEBUG_LEVEL_2
	dbgu_putint(DBGU_L2_LOOP, END_PROC_LOOP);
	#endif
	(*absBufAlgoIndex) += bufferSize + 1;
	return PROC_COMPLETE;
}

int proc_HCOMMENT(unsigned char *bufferedAlgo, unsigned int bufferedAlgoSize,
		  unsigned int *absBufferedAlgoIndex, CSU *headerCS)
{
	unsigned char currentByte = 0;

	do {
		if (!VME_getByte(&currentByte, bufferedAlgo, bufferedAlgoSize,
				 absBufferedAlgoIndex))
			return PROC_FAIL;
		if (headerCS != 0)
			putChunk(headerCS, (unsigned int) currentByte);
	} while (currentByte != HENDCOMMENT);
	return PROC_COMPLETE;
}

int VME_getByte(unsigned char *byteOut, unsigned char *bufAlgo,
		unsigned int bufAlgoSize, unsigned int *bufAlgoIndex)
{
	if (bufAlgo == 0)
		return algoGetByte(byteOut);
	if (*bufAlgoIndex < bufAlgoSize) {
		*byteOut = bufAlgo[(*bufAlgoIndex)];
		(*bufAlgoIndex)++;
		return 1;
	}
	return 0;
}

unsigned int VME_getNumber(unsigned char *bufAlgo, unsigned int bufAlgoSize,
			   unsigned int *bufAlgoIndex, unsigned int *byteCount)
{
	unsigned char byteIn = 0x80;
	unsigned int  output = 0;
	short int i          = 0;

	do {
		/* A 32-bit number takes at most five bytes. */
		if (i == 5 || !VME_getByte(&byteIn, bufAlgo, bufAlgoSize, bufAlgoIndex))
			return PROC_FAIL;
		output |= (unsigned int)(byteIn & 0x7F) << (7 * i);
		i++;
	} while (byteIn & 0x80);

	if (byteCount)
		*byteCount += i;
	return output;
}
