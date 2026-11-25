/*
 * Copyright 2023 Lattice Semiconductor Corp.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "SSPIEm.h"
#include "intrface.h"
#include "core.h"

int SSPIEm_preset(const char algoFileName[], const char dataFileName[])
{
	int retVal = algoPreset(algoFileName);

	if (retVal)
		retVal = dataPreset(dataFileName);
	return retVal;
}

int SSPIEm(unsigned int algoID)
{
	int retVal = SSPIEm_init(algoID);

	if (retVal <= 0)
		return retVal;
	return SSPIEm_process(0, 0);
}
