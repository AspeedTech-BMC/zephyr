/*
 * Copyright 2023 Lattice Semiconductor Corp.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef _SSPIEM_H_
#define _SSPIEM_H_

int SSPIEm_preset(const char algoFileName[], const char dataFileName[]);
int SSPIEm(unsigned int algoID);

#endif
