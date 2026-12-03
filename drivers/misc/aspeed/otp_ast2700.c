/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Copyright (c) 2025 ASPEED Technology Inc.
 */

#include <stdint.h>
#include <string.h>
#define DT_DRV_COMPAT		aspeed_ast27xx_otp

#include <soc.h>
#include <stdio.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/__assert.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/drivers/misc/aspeed/otp_ast27xx.h>

#include "otp_info_ast27xx.h"
#include <zephyr/drivers/misc/aspeed/otp.h>

LOG_MODULE_REGISTER(otp_ast2700, CONFIG_LOG_DEFAULT_LEVEL);

/***********************
 *                     *
 * OTP regs definition *
 *                     *
 ***********************/
#define OTP_REG_SIZE			0x200

#define OTP_PASSWD			0x349fe38a
#define OTP_CMD_READ			0x23b1e361
#define OTP_CMD_PROG			0x23b1e364
#define OTP_CMD_PROG_MULTI		0x23b1e365

#define OTP_CMD_OFFSET			0x20

#if defined(CONFIG_SOC_AST2700_SSP)
#define OTP_MASTER			OTP_M2
#elif defined(CONFIG_SOC_AST2700_TSP)
#define OTP_MASTER			OTP_M3
#elif defined(CONFIG_SOC_AST1040_CM4) || defined(CONFIG_SOC_AST1042_CM4) || \
	defined(CONFIG_SOC_AST1840_CM4)
/* AST1040, AST1042, and AST1840 CM4 play the CA35 role on this OTP macro */
#define OTP_MASTER			OTP_M1
#else
/* bootmcu (AST2700 and AST1040 share OTP_M0 here) */
#define OTP_MASTER			OTP_M0
#endif


#define OTP_KEY				0x0
#define OTP_CMD				(OTP_MASTER * OTP_CMD_OFFSET + 0x4)
#define OTP_WDATA_0			(OTP_MASTER * OTP_CMD_OFFSET + 0x8)
#define OTP_WDATA_1			(OTP_MASTER * OTP_CMD_OFFSET + 0xc)
#define OTP_WDATA_2			(OTP_MASTER * OTP_CMD_OFFSET + 0x10)
#define OTP_WDATA_3			(OTP_MASTER * OTP_CMD_OFFSET + 0x14)
#define OTP_STATUS			(OTP_MASTER * OTP_CMD_OFFSET + 0x18)
#define OTP_ADDR			(OTP_MASTER * OTP_CMD_OFFSET + 0x1c)
#define OTP_RDATA			(OTP_MASTER * OTP_CMD_OFFSET + 0x20)

#define OTP_DBG01                   0x0C8
#define OTP_ECC_EN                  0x0D4
#define OTP_PMC_CQ                  0x0E4

#define OTP_MASTER_ID               0x1B0
#define OTP_MASTER_ID_EXT           0x1B4
#define OTP_R_MASTER_ID             0x1B8
#define OTP_R_MASTER_ID_EXT         0x1BC
#define OTP_MASTER_ID_LOCK          BIT(31)

/* Table 4.3: Manager ID for OTP Security Access Control */
#define OTP_MID_CA35_WRITE          0x00
#define OTP_MID_CA35_READ           0x01
#define OTP_MID_SSP_SBUS            0x04
#define OTP_MID_UARTDBG_CPU_DIE	    0x08
#define OTP_MID_TSP_SBUS            0x0B
#define OTP_MID_BOOTMCU_DCHANNEL    0x21
#define OTP_MID_UARTDBG_IO_DIE      0x30

/* Not in Table 4.3: parks unused master-id ports on an id nothing presents */
#define OTP_MID_NONE                0x3F

#define OTP_DAP_CFG_RQ			0x538
/* OTP_DAP_CFG_RQ self-config value: read back the corrected value with its ECC syndrome */
#define OTP_DAP_CFG_CORRECTED_ECC_SYNDROME	0x40008

/*
 * DAP timing register: controls the cell read reference current (IREF).
 * Writing a value here before OTP_CMD_READ selects normal/margin read.
 * Normal read: IREF=0x01 (bits[4:0]), VRR=0xe (bits[11:8]).
 * Margin read: IREF adjusted to OTP_SCREEN_IREF; change to tune margin level.
 * Must stay in lockstep with aspeed_app's OTP_DAP_RQ_OFFSET/OTP_*_TIMING
 * (otp/otp_ast2700.h) - same physical register, same offset.
 */
#define OTP_DAP_RQ			0x530
#define OTP_NORMAL_TIMING		0x04096e01u
#define OTP_SCREEN_IREF			0xa
#define OTP_MARGIN_TIMING		((OTP_NORMAL_TIMING & ~0x1Fu) | OTP_SCREEN_IREF)

/* OTP_DAP_RQ bits[11:8]: VRR level. Default 0xe selects VRR = 2.0V. */
#define OTP_DAP_VRR_MASK		GENMASK(11, 8)
#define OTP_DAP_VRR_DEFAULT		0xeu

/* OTP status: [0] */
#define OTP_STS_IDLE			0x0
#define OTP_STS_BUSY			0x1

/* OTP cmd status: [7:4] */
#define OTP_GET_CMD_STS(x)		(((x) & 0xF0) >> 4)
#define OTP_STS_PASS			0x0
#define OTP_STS_FAIL			0x1
#define OTP_STS_CMP_FAIL		0x2
#define OTP_STS_REGION_FAIL		0x3
#define OTP_STS_MASTER_FAIL		0x4

/*
 * OTP_DBG01 ECC status: [5] single-bit error (corrected), [4:0] ECC syndrome
 *   S[5]=0, S[4:0]=0    -> no error
 *   S[5]=0, S[4:0]!=0   -> dual-bit error in Data or ECC[4:0] (uncorrectable)
 *   S[5]=1, S[4:0]!=0   -> single-bit error in Data or ECC[4:0] (corrected)
 */
#define OTP_ECC_STS_SINGLE_ERR		BIT(5)
#define OTP_ECC_STS_SYNDROME(x)		((x) & GENMASK(4, 0))

/* OTP ECC EN */
#define ECC_ENABLE			0x1
#define ECC_DISABLE			0x0
#define ECCBRP_EN			BIT(0)

#define ROM_REGION_START_ADDR		0x0
#define ROM_REGION_END_ADDR		0x3e0
#define RBP_REGION_START_ADDR		ROM_REGION_END_ADDR
#define RBP_REGION_END_ADDR		0x400
#define CONF_REGION_START_ADDR		RBP_REGION_END_ADDR
#define CONF_REGION_END_ADDR		0x420
#define STRAP_REGION_START_ADDR		CONF_REGION_END_ADDR
#define STRAP_REGION_END_ADDR		0x430
#define STRAPEXT_REGION_START_ADDR	STRAP_REGION_END_ADDR
#define STRAPEXT_REGION_END_ADDR	0x440
#define USER_REGION_START_ADDR		STRAPEXT_REGION_END_ADDR
#define USER_REGION_END_ADDR		0x1000
#define SEC_REGION_START_ADDR		USER_REGION_END_ADDR
#define SEC_REGION_END_ADDR		0x1c00
#define CAL_REGION_START_ADDR		SEC_REGION_END_ADDR
#define CAL_REGION_END_ADDR		0x1f80
#define   CAL_VENDOR_KEY_HASH_OFFSET	0x12
#define   CAL_VENDOR_KEY_HASH_BYTES	48
#define SW_PUF_REGION_START_ADDR	CAL_REGION_END_ADDR
#define SW_PUF_REGION_END_ADDR		0x1fc0
#define HW_PUF_REGION_START_ADDR	SW_PUF_REGION_END_ADDR
#define HW_PUF_REGION_END_ADDR		0x2000

/*
 * OTPMISCREG dynamic region-protect registers - lock/wen/ren for each
 * region, settable at runtime until locked, as opposed to the fuse-based
 * static protect in OTPCFG. See struct otp_region_protect.
 */
#define OTP_REGION_ROM_PATCH		0x100
#define OTP_REGION_OTPCFG		0x104
#define OTP_REGION_OTPSTRAP		0x108
#define OTP_REGION_OTPSTRAP_EXT		0x10C
#define OTP_REGION_SECURE0		0x120
#define OTP_REGION_SECURE0_RANGE	0x124
#define OTP_REGION_SECURE1		0x128
#define OTP_REGION_SECURE1_RANGE	0x12C
#define OTP_REGION_SECURE2		0x130
#define OTP_REGION_SECURE2_RANGE	0x134
#define OTP_REGION_SECURE3		0x138
#define OTP_REGION_SECURE3_RANGE	0x13C
#define OTP_REGION_USR0			0x140
#define OTP_REGION_USR0_RANGE		0x144
#define OTP_REGION_USR1			0x148
#define OTP_REGION_USR1_RANGE		0x14C
#define OTP_REGION_USR2			0x150
#define OTP_REGION_USR2_RANGE		0x154
#define OTP_REGION_USR3			0x158
#define OTP_REGION_USR3_RANGE		0x15C
#define OTP_REGION_CALIPTRA_0		0x160
#define OTP_REGION_CALIPTRA_0_RANGE	0x164
#define OTP_REGION_CALIPTRA_1		0x168
#define OTP_REGION_CALIPTRA_1_RANGE	0x16C
#define OTP_REGION_CALIPTRA_2		0x170
#define OTP_REGION_CALIPTRA_2_RANGE	0x174
#define OTP_REGION_CALIPTRA_3		0x178
#define OTP_REGION_CALIPTRA_3_RANGE	0x17C
#define OTP_RBP_SOC_SVN			0x180
#define OTP_RBP_SOC_KEYRETIRE		0x184
#define OTP_RBP_CALIP_SVN		0x188
#define OTP_RBP_CALIP_KEYRETIRE		0x18C
#define OTP_PUF				0x1A0
#define OTP_CALIPTRA_OWNER_KEY		0x1D0

#define OTP_TIMEOUT_US			10000

/* OTPSTRAP */
#define OTPSTRAP0_ADDR			STRAP_REGION_START_ADDR
#define OTPSTRAP14_ADDR			(OTPSTRAP0_ADDR + 0xe)

#define SCU1_ROM_PATCH_OFFSET		0x180

#define ID0_AST2700A0			0x06000003
#define ID1_AST2700A0			0x06000003
#define ID0_AST2750A1			0x06010003
#define ID1_AST2750A1			0x06010003
#define ID0_AST2700A1			0x06010103
#define ID1_AST2700A1			0x06010103
#define ID0_AST2750A2			0x06020003
#define ID1_AST2750A2			0x06020003
#define ID0_AST2700A2			0x06020103
#define ID1_AST2700A2			0x06020103
#define ID0_AST2720A2			0x06020203
#define ID1_AST2720A2			0x06020203

#if defined(CONFIG_SOC_AST2700_SSP) || defined(CONFIG_SOC_AST2700_TSP)
#define SCU0_REVISION_ID		0x72C02000
#define SCU1_REVISION_ID		0x74C02000
#else
#define SCU0_REVISION_ID		0x12C02000
#define SCU1_REVISION_ID		0x14C02000
#endif

enum otp_error_code {
	OTP_SUCCESS,

	/*
	 * Dedicated error codes for OTP_STATUS[7:4] command results, kept
	 * out of the POSIX errno range so callers can tell them apart from
	 * generic I/O errors.
	 */
	OTP_CMD_ERR_BASE = 200,
	OTP_CMD_ERR_FAIL,           /* prog fail or soak limit exceeded */
	OTP_CMD_ERR_CMP_FAIL,       /* compare mismatch */
	OTP_CMD_ERR_REGION_FAIL,    /* region write/read protected */
	OTP_CMD_ERR_MASTER_FAIL,    /* master protection error */
	OTP_ECC_ERR_DUAL,           /* uncorrectable dual-bit ECC error */
};

enum aspeed_otp_master_id {
	OTP_M0 = 0,
	OTP_M1,
	OTP_M2,
	OTP_M3,
	OTP_M4,
	OTP_M5,
	OTP_MID_MAX,
};

enum rom_patch_version_a1 {
	A1_OTP_ROM_PATCH_NONE =	0x0,
	A1_OTP_ROM_PATCH_V1 =	0x3,
	A1_OTP_ROM_PATCH_V2 =	0x3276,
	A1_OTP_ROM_PATCH_V3 =	0x3376,
};


struct otp_ast27xx_config {
	uintptr_t base;
	uintptr_t scu_base;
	/* OTP macro cell width in bits (16 on AST2700, 32 on AST1040 - same design as AST2705) */
	uint8_t gran_bits;
};

struct otp_region_ecc {
	uint32_t start;
	uint32_t end;
	bool ecc_supported;
	bool ecc_en;
};

/*
 * Number of independent per-caller state slots. Slot 0 is reserved for any
 * caller that never bound (a local, non-IPC caller, or BootMCU's own code if
 * it ever calls in directly) - kept distinct from every real IPC master so
 * an unbound caller can never share state with one. Slots 1.. map to
 * otp_ipc.c's enum otp_ipc_master (SSP, non-secure CA35) offset by one; this
 * count must stay in sync with OTP_IPC_MASTER_COUNT there (+1 for slot 0).
 * Named distinctly from the unrelated OTP_MASTER/OTP_M0..M5 hardware
 * command-bank macros above - this is "which external caller", not "which
 * hardware port".
 */
#define OTP_MASTER_SLOT_COUNT 3

struct otp_ast27xx_drv_state {
	bool in_use;
	/* Hardware-latched ECC strap read at init; never changes afterward. */
	int otp_hw_gbl_ecc_effect;
	/*
	 * Starts equal to otp_hw_gbl_ecc_effect. Software may still turn it on, but
	 * once otp_hw_gbl_ecc_effect latched as 1, it can never be turned back off.
	 * One slot per caller (see OTP_MASTER_SLOT_COUNT) so one master's
	 * override can't leak into another's reads/programs.
	 */
	int sw_gbl_ecc_en[OTP_MASTER_SLOT_COUNT];
#if !defined(CONFIG_SOC_SERIES_AST10x0_G2) && !defined(CONFIG_BOARD_AST2700_EVB_AST2700_A1_BOOTMCU)
	struct otp_region_ecc region_ecc_tbl[OTP_MASTER_SLOT_COUNT][OTP_REGION_ID_MAX];
#endif
	/* Per-caller read-mode preference (enum otp_read_mode) - see otp_read_data(). */
	int read_mode[OTP_MASTER_SLOT_COUNT];
	/*
	 * Identifies which caller slot above belongs to the thread currently
	 * calling in, without changing any public function signature: each
	 * IPC master has its own fixed, dedicated service thread for its
	 * whole lifetime (see ipm_bootmcu.c), so otp_ast2700_bind_master()
	 * records that mapping once and otp_current_master() looks it up by
	 * k_current_get(). Each slot is only ever written by its own thread,
	 * so this is race-free without needing a lock. A thread that never
	 * bound (e.g. a local, non-IPC caller) falls back to slot 0, which
	 * no real IPC master is ever bound to (see OTP_MASTER_SLOT_COUNT).
	 */
	k_tid_t master_thread[OTP_MASTER_SLOT_COUNT];
	/*
	 * Serializes every complete multi-register command sequence
	 * (aspeed_otp_read()/aspeed_otp_write()/aspeed_otp_read_ecc_code())
	 * across both IPC masters' service threads. Nothing currently
	 * preempts one thread mid-sequence to let the other run (same
	 * priority, CONFIG_TIMESLICE_SIZE=0, command path never yields), so
	 * this isn't fixing an observed bug - it's removing the dependency on
	 * that scheduling coincidence, which breaks the moment any of those
	 * three things changes.
	 */
	struct k_mutex lock;
};

static int otp_current_master(const struct otp_ast27xx_drv_state *state)
{
	k_tid_t self = k_current_get();

	for (int i = 0; i < OTP_MASTER_SLOT_COUNT; i++) {
		if (state->master_thread[i] == self)
			return i;
	}

	return 0;
}

/*
 * Not part of struct otp_driver_api - a direct, AST2700-specific hook so
 * otp_ipc.c can tell the driver which caller slot its own service thread
 * maps to, without adding a "master" parameter to every otp_* call.
 *
 * master is otp_ipc.c's own 0-based enum otp_ipc_master index; it's shifted
 * up by one here so slot 0 stays reserved for unbound callers (see
 * OTP_MASTER_SLOT_COUNT) instead of colliding with master 0 (SSP).
 */
void otp_ast2700_bind_master(const struct device *dev, int master)
{
	struct otp_ast27xx_drv_state *state = (struct otp_ast27xx_drv_state *)dev->data;
	int slot = master + 1;

	/*
	 * Fires the moment a caller passes a master id this driver has no
	 * slot for - e.g. otp_ipc.c grew another IPC channel without
	 * OTP_MASTER_SLOT_COUNT being bumped to match. Deliberately loud
	 * instead of silently falling back to a shared slot, which would
	 * otherwise surface later as two masters' ECC/read-mode state
	 * mysteriously interfering with each other.
	 */
	__ASSERT(master >= 0 && slot < OTP_MASTER_SLOT_COUNT,
		 "master %d has no state slot (OTP_MASTER_SLOT_COUNT=%d) - bump it",
		 master, OTP_MASTER_SLOT_COUNT);

	if (master < 0 || slot >= OTP_MASTER_SLOT_COUNT)
		return;

	state->master_thread[slot] = k_current_get();
}

#if !defined(CONFIG_SOC_SERIES_AST10x0_G2) && !defined(CONFIG_BOARD_AST2700_EVB_AST2700_A1_BOOTMCU)
/*
 * Per-region ECC default, copied into each device's state->region_ecc_tbl
 * at init time and consulted when state->sw_gbl_ecc_en (force ECC) is off.
 * OTPRBP/OTPSTRAP don't support ECC in hardware, so ecc_supported is false
 * and ECC stays off for them even under the global force. Characterized
 * for AST2700-A2 only - the A1 bootmcu build skips this table entirely to
 * save the RAM, and otp_region_ecc_active()/aspeed_otp_ecc_get_policy()/
 * aspeed_otp_ecc_set_policy() fall back to the global flag or -ENOTSUP.
 */
static const struct otp_region_ecc otp_region_ecc_defaults[OTP_REGION_ID_MAX] = {
	[OTP_REGION_ID_ROM] = {
		ROM_REGION_START_ADDR, ROM_REGION_END_ADDR, true, true
	},
	[OTP_REGION_ID_RBP] = {
		RBP_REGION_START_ADDR, RBP_REGION_END_ADDR, false, false
	},
	[OTP_REGION_ID_CFG] = {
		CONF_REGION_START_ADDR, CONF_REGION_END_ADDR, true, false
	},
	[OTP_REGION_ID_STRAP] = {
		STRAP_REGION_START_ADDR, STRAP_REGION_END_ADDR, false, false
	},
	[OTP_REGION_ID_STRAPEXT] = {
		STRAPEXT_REGION_START_ADDR, STRAPEXT_REGION_END_ADDR, true, false
	},
	[OTP_REGION_ID_USR] = {
		USER_REGION_START_ADDR, USER_REGION_END_ADDR, true, false
	},
	[OTP_REGION_ID_SEC] = {
		SEC_REGION_START_ADDR, SEC_REGION_END_ADDR, true, false
	},
	[OTP_REGION_ID_CAL] = {
		CAL_REGION_START_ADDR, CAL_REGION_END_ADDR, true, false
	},
	[OTP_REGION_ID_PUF] = {
		SW_PUF_REGION_START_ADDR, HW_PUF_REGION_END_ADDR, true, true
	},
};
#endif /* !CONFIG_SOC_SERIES_AST10x0_G2 && !CONFIG_BOARD_AST2700_EVB_AST2700_A1_BOOTMCU */

static bool otp_region_ecc_active(const struct device *dev, uint32_t offset)
{
	struct otp_ast27xx_drv_state *state = (struct otp_ast27xx_drv_state *)dev->data;
	int master = otp_current_master(state);

#if defined(CONFIG_SOC_SERIES_AST10x0_G2) || defined(CONFIG_BOARD_AST2700_EVB_AST2700_A1_BOOTMCU)
	/* Region layout/ECC table above is AST2700-A2-specific; TBD on AST1040, skipped on A1 */
	return state->sw_gbl_ecc_en[master];
#else
	for (int i = 0; i < OTP_REGION_ID_MAX; i++) {
		const struct otp_region_ecc *region = &state->region_ecc_tbl[master][i];

		if (offset < region->start || offset >= region->end)
			continue;

		if (!region->ecc_supported)
			return false;

		return state->sw_gbl_ecc_en[master] || region->ecc_en;
	}

	return false;
#endif
}

#if !defined(CONFIG_SOC_SERIES_AST10x0_G2) && !defined(CONFIG_BOARD_AST2700_EVB_AST2700_A1_BOOTMCU)
static int aspeed_otp_addr_to_region(const struct device *dev, uint32_t addr, uint32_t *region)
{
	ARG_UNUSED(dev);

	for (int i = 0; i < OTP_REGION_ID_MAX; i++) {
		const struct otp_region_ecc *r = &otp_region_ecc_defaults[i];

		if (addr >= r->start && addr < r->end) {
			*region = i;
			return 0;
		}
	}

	return -EINVAL;
}
#else
static int aspeed_otp_addr_to_region(const struct device *dev, uint32_t addr, uint32_t *region)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(addr);
	ARG_UNUSED(region);

	return -ENOTSUP;
}
#endif

static void otp_unlock(const struct device *dev)
{
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;

	sys_write32(OTP_PASSWD, cfg->base + OTP_KEY);
}

static int wait_complete(const struct device *dev)
{
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;
	uint32_t val;
	uint32_t addr;
	uint32_t cmd_sts;
	bool done;

	done = WAIT_FOR(!((val = sys_read32(cfg->base + OTP_STATUS)) & OTP_STS_BUSY),
			OTP_TIMEOUT_US, k_busy_wait(1));
	if (!done) {
		LOG_WRN("%s: timeout. sts:0x%x", __func__, val);
		return -ETIMEDOUT;
	}

	addr = sys_read32(cfg->base + OTP_ADDR);

	cmd_sts = OTP_GET_CMD_STS(val);
	switch (cmd_sts) {
	case OTP_STS_PASS:
		return OTP_SUCCESS;
	case OTP_STS_FAIL:
		LOG_ERR("%s: prog fail or soak limit exceeded at addr 0x%x", __func__, addr);
		return -OTP_CMD_ERR_FAIL;
	case OTP_STS_CMP_FAIL:
		LOG_ERR("%s: compare mismatch at addr 0x%x", __func__, addr);
		return -OTP_CMD_ERR_CMP_FAIL;
	case OTP_STS_REGION_FAIL:
		LOG_ERR("%s: region write/read protected at addr 0x%x", __func__, addr);
		return -OTP_CMD_ERR_REGION_FAIL;
	case OTP_STS_MASTER_FAIL:
		LOG_ERR("%s: master protection error at addr 0x%x", __func__, addr);
		return -OTP_CMD_ERR_MASTER_FAIL;
	default:
		LOG_ERR("%s: unknown cmd sts:0x%x", __func__, cmd_sts);
		return -EIO;
	}
}

static int otp_check_ecc_status(const struct device *dev)
{
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;
	uint32_t status, addr, syndrome;

	status = sys_read32(cfg->base + OTP_DBG01);
	syndrome = OTP_ECC_STS_SYNDROME(status);

	if (!syndrome)
		return 0;

	addr = sys_read32(cfg->base + OTP_ADDR);

	if (status & OTP_ECC_STS_SINGLE_ERR) {
		LOG_DBG("%s: single-bit ECC error corrected, addr:0x%x, syndrome:0x%x",
			__func__, addr, syndrome);
		return 0;
	}

	LOG_ERR("%s: uncorrectable dual-bit ECC error, addr:0x%x, syndrome:0x%x",
		__func__, addr, syndrome);
	return -OTP_ECC_ERR_DUAL;
}

static void otp_ecc_cfg(const struct device *dev, bool ecc_en, bool auto_cfg)
{
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;
	bool self_cfg = ecc_en && !auto_cfg;

	sys_write32(ecc_en, cfg->base + OTP_ECC_EN);

	/* OTP_PMC_CQ/OTP_DAP_CFG_RQ don't exist on AST1040 */
	if (IS_ENABLED(CONFIG_SOC_SERIES_AST10x0_G2))
		return;

	/* Self config or auto config */
	sys_write32(self_cfg ? 0x4 : 0x0, cfg->base + OTP_PMC_CQ);
	/* Clearing OTP_PMC_CQ auto-reverts OTP_DAP_CFG_RQ, no explicit write needed to disable */
	if (self_cfg) {
		/* HW requirement: OTP_DAP_CFG_RQ must be written 8 times; sys_write32() is
		 * a volatile access so the compiler cannot merge/drop the repeated writes.
		 */
		for (int i = 0; i < 8; i++)
			sys_write32(OTP_DAP_CFG_CORRECTED_ECC_SYNDROME, cfg->base + OTP_DAP_CFG_RQ);
	}
}

static int aspeed_chip_version(const struct device *dev, uint32_t *chip_version)
{
#if defined(CONFIG_SOC_SERIES_AST10x0_G2)
	/*
	 * AST1040 is single-die and its chip-ID revision values aren't known
	 * yet, so don't touch AST2700's dual-die SCU0/SCU1 addresses here.
	 */
	*chip_version = -1;

	return 0;
#else
	uint32_t revid0, revid1;

	revid0 = sys_read32(SCU0_REVISION_ID);
	revid1 = sys_read32(SCU1_REVISION_ID);

	if (revid0 == ID0_AST2700A0 && revid1 == ID1_AST2700A0) {
		/* AST2700-A0 */
		*chip_version = OTP_AST2700_A0;
	} else if ((revid0 == ID0_AST2700A1 && revid1 == ID1_AST2700A1) ||
		   (revid0 == ID0_AST2750A1 && revid1 == ID1_AST2750A1)) {
		/* AST2700-A1 */
		*chip_version = OTP_AST2700_A1;
	}  else if ((revid0 == ID0_AST2700A2 && revid1 == ID1_AST2700A2) ||
		   (revid0 == ID0_AST2750A2 && revid1 == ID1_AST2750A2) ||
		   (revid0 == ID0_AST2720A2 && revid1 == ID1_AST2720A2)) {
		/* AST2700-A2 */
		*chip_version = OTP_AST2700_A2;
	} else {
		*chip_version = -1;
	}

	return 0;
#endif
}

static void aspeed_otp_set_dap_vrr_default(const struct device *dev)
{
#if defined(CONFIG_SOC_SERIES_AST10x0_G2)
	ARG_UNUSED(dev);
#else
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;
	uint32_t val, new_val, ver;

	/* VRR=0xe is only characterized for AST2700-A2, same as aspeed_otp_set_read_mode() */
	aspeed_chip_version(dev, &ver);
	if (ver != OTP_AST2700_A2)
		return;

	/* HW requirement: OTP_DAP_RQ must be read 8 times; sys_read32() is a
	 * volatile access so the compiler cannot merge/drop the repeated reads.
	 */
	for (int i = 0; i < 8; i++)
		val = sys_read32(cfg->base + OTP_DAP_RQ);

	new_val = (val & ~OTP_DAP_VRR_MASK) | FIELD_PREP(OTP_DAP_VRR_MASK, OTP_DAP_VRR_DEFAULT);
	if (new_val == val)
		return;

	/* HW requirement: OTP_DAP_RQ must be written 8 times; sys_write32() is a
	 * volatile access so the compiler cannot merge/drop the repeated writes.
	 */
	for (int i = 0; i < 8; i++)
		sys_write32(new_val, cfg->base + OTP_DAP_RQ);

	/* Wait for VRR to settle before issuing the next OTP command */
	k_busy_wait(7);
#endif
}

/*
 * Fully (re)writes OTP_DAP_RQ for the given read mode before a read, instead
 * of only patching the VRR field back to default afterward - that partial
 * restore left the IREF bits a margin-mode caller set behind for the next
 * read to inherit. Called with this caller's own otp_current_master() slot,
 * so one master's margin-mode read-screening session can never leak into
 * another's normal reads.
 */
static void aspeed_otp_apply_read_mode(const struct device *dev, int mode)
{
#if defined(CONFIG_SOC_SERIES_AST10x0_G2)
	ARG_UNUSED(dev);
	ARG_UNUSED(mode);
#else
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;
	uint32_t val, new_val, ver;

	/* DAP timing values below are only characterized for AST2700-A2 */
	aspeed_chip_version(dev, &ver);
	if (ver != OTP_AST2700_A2)
		return;

	new_val = mode == OTP_READ_MODE_MARGIN ? OTP_MARGIN_TIMING : OTP_NORMAL_TIMING;

	/* HW requirement: OTP_DAP_RQ must be read 8 times; sys_read32() is a
	 * volatile access so the compiler cannot merge/drop the repeated reads.
	 */
	for (int i = 0; i < 8; i++)
		val = sys_read32(cfg->base + OTP_DAP_RQ);

	if (new_val == val)
		return;

	/* HW requirement: OTP_DAP_RQ must be written 8 times; sys_write32() is a
	 * volatile access so the compiler cannot merge/drop the repeated writes.
	 */
	for (int i = 0; i < 8; i++)
		sys_write32(new_val, cfg->base + OTP_DAP_RQ);

	/* Wait for VRR/IREF to settle before issuing the next OTP command */
	k_busy_wait(7);
#endif
}

static int otp_read_data(const struct device *dev, uint32_t offset, uint32_t *data)
{
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;
	struct otp_ast27xx_drv_state *state = (struct otp_ast27xx_drv_state *)dev->data;
	int ret;
	bool ecc_en = otp_region_ecc_active(dev, offset);

	aspeed_otp_apply_read_mode(dev, state->read_mode[otp_current_master(state)]);

	sys_write32(offset, cfg->base + OTP_ADDR);
	otp_ecc_cfg(dev, ecc_en, false);

	sys_write32(OTP_CMD_READ, cfg->base + OTP_CMD);
	ret = wait_complete(dev);
	if (!ret)
		data[0] = sys_read32(cfg->base + OTP_RDATA);

	if (!ret && ecc_en)
		ret = otp_check_ecc_status(dev);

	/* Restore ECC config to default */
	otp_ecc_cfg(dev, ecc_en, true);

	return ret;
}

/*
 * Raw read that asks for ECC decode/correction to be bypassed (always reads
 * in normal mode, writes OTP_ECC_EN=0), used when a caller needs the actual
 * stored bits regardless of whether they're currently ECC-consistent.
 * otp_read_data() would apply ECC decode whenever the region has ECC active
 * and fail outright (uncorrectable ECC error) on a word that was burned
 * before ECC was turned on for it - exactly the word a caller comparing
 * against a pending program value needs to be able to read back. No
 * restore-to-default call afterward - unlike otp_read_data(), this is a
 * standalone raw read, not part of the normal read path other code relies
 * on being left in its default ECC config.
 *
 * If state->otp_hw_gbl_ecc_effect is set (the hardware strap forces ECC
 * globally), this request is effectively moot: every word was always
 * burned through the ECC-protected path, and the hardware still runs ECC
 * decode on the read regardless of OTP_ECC_EN here, so this still comes
 * back as an ECC read in that case.
 */
static int otp_read_data_raw(const struct device *dev, uint32_t offset, uint32_t *data)
{
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;
	int ret;

	aspeed_otp_apply_read_mode(dev, OTP_READ_MODE_NORMAL);

	sys_write32(offset, cfg->base + OTP_ADDR);
	otp_ecc_cfg(dev, false, true);

	sys_write32(OTP_CMD_READ, cfg->base + OTP_CMD);
	ret = wait_complete(dev);
	if (!ret)
		*data = sys_read32(cfg->base + OTP_RDATA);

	return ret;
}

static int aspeed_otp_read_ecc_code_locked(const struct device *dev, uint32_t offset,
					   uint32_t *data, uint32_t *ecc_code)
{
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;
	int ret;

	ret = otp_read_data_raw(dev, offset, data);
	if (!ret)
		*ecc_code = sys_read32(cfg->base + OTP_DBG01) & GENMASK(5, 0);

	return ret;
}

static int aspeed_otp_read_ecc_code(const struct device *dev, uint32_t offset,
				    uint32_t *data, uint32_t *ecc_code)
{
	struct otp_ast27xx_drv_state *state = (struct otp_ast27xx_drv_state *)dev->data;
	int ret;

	k_mutex_lock(&state->lock, K_FOREVER);
	ret = aspeed_otp_read_ecc_code_locked(dev, offset, data, ecc_code);
	k_mutex_unlock(&state->lock);

	return ret;
}

/*
 * Assumes the AST2700 OTPMISCREG layout (see the #defines above). This file
 * is also built for AST1040, AST1042, and AST1840 CM4 (see OTP_MASTER
 * above). Verify
 * the region-protect register offsets before using this on those SoCs.
 */
static int aspeed_otp_get_region_protect(const struct device *dev, struct otp_region_protect *prot)
{
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;

	prot->rom_patch = sys_read32(cfg->base + OTP_REGION_ROM_PATCH);
	prot->otpcfg = sys_read32(cfg->base + OTP_REGION_OTPCFG);
	prot->otpstrap = sys_read32(cfg->base + OTP_REGION_OTPSTRAP);
	prot->strap_ext = sys_read32(cfg->base + OTP_REGION_OTPSTRAP_EXT);
	prot->secure0 = sys_read32(cfg->base + OTP_REGION_SECURE0);
	prot->secure0_range = sys_read32(cfg->base + OTP_REGION_SECURE0_RANGE);
	prot->secure1 = sys_read32(cfg->base + OTP_REGION_SECURE1);
	prot->secure1_range = sys_read32(cfg->base + OTP_REGION_SECURE1_RANGE);
	prot->secure2 = sys_read32(cfg->base + OTP_REGION_SECURE2);
	prot->secure2_range = sys_read32(cfg->base + OTP_REGION_SECURE2_RANGE);
	prot->secure3 = sys_read32(cfg->base + OTP_REGION_SECURE3);
	prot->secure3_range = sys_read32(cfg->base + OTP_REGION_SECURE3_RANGE);
	prot->usr0 = sys_read32(cfg->base + OTP_REGION_USR0);
	prot->usr0_range = sys_read32(cfg->base + OTP_REGION_USR0_RANGE);
	prot->usr1 = sys_read32(cfg->base + OTP_REGION_USR1);
	prot->usr1_range = sys_read32(cfg->base + OTP_REGION_USR1_RANGE);
	prot->usr2 = sys_read32(cfg->base + OTP_REGION_USR2);
	prot->usr2_range = sys_read32(cfg->base + OTP_REGION_USR2_RANGE);
	prot->usr3 = sys_read32(cfg->base + OTP_REGION_USR3);
	prot->usr3_range = sys_read32(cfg->base + OTP_REGION_USR3_RANGE);
	prot->caliptra0 = sys_read32(cfg->base + OTP_REGION_CALIPTRA_0);
	prot->caliptra0_range = sys_read32(cfg->base + OTP_REGION_CALIPTRA_0_RANGE);
	prot->caliptra1 = sys_read32(cfg->base + OTP_REGION_CALIPTRA_1);
	prot->caliptra1_range = sys_read32(cfg->base + OTP_REGION_CALIPTRA_1_RANGE);
	prot->caliptra2 = sys_read32(cfg->base + OTP_REGION_CALIPTRA_2);
	prot->caliptra2_range = sys_read32(cfg->base + OTP_REGION_CALIPTRA_2_RANGE);
	prot->caliptra3 = sys_read32(cfg->base + OTP_REGION_CALIPTRA_3);
	prot->caliptra3_range = sys_read32(cfg->base + OTP_REGION_CALIPTRA_3_RANGE);
	prot->rbp_soc_svn = sys_read32(cfg->base + OTP_RBP_SOC_SVN);
	prot->rbp_soc_keyretire = sys_read32(cfg->base + OTP_RBP_SOC_KEYRETIRE);
	prot->rbp_calip_svn = sys_read32(cfg->base + OTP_RBP_CALIP_SVN);
	prot->rbp_calip_keyretire = sys_read32(cfg->base + OTP_RBP_CALIP_KEYRETIRE);
	prot->puf = sys_read32(cfg->base + OTP_PUF);

	return 0;
}

/* Assumes the AST2700 OTPMISCREG layout - see the comment above aspeed_otp_get_region_protect(). */
static int aspeed_otp_get_rbp_info(const struct device *dev, struct otp_rbp_info *info)
{
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;

	info->caliptra_owner_key_id = sys_read32(cfg->base + OTP_CALIPTRA_OWNER_KEY) &
				       GENMASK(15, 0);

	return 0;
}

int otp_prog_data(const struct device *dev, uint32_t offset, uint32_t data)
{
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;
	int ret;

	sys_write32(otp_region_ecc_active(dev, offset), cfg->base + OTP_ECC_EN);
	/* OTP_PMC_CQ doesn't exist on AST1040 */
	if (!IS_ENABLED(CONFIG_SOC_SERIES_AST10x0_G2))
		sys_write32(0x0, cfg->base + OTP_PMC_CQ);

	sys_write32(offset, cfg->base + OTP_ADDR);
	sys_write32(data, cfg->base + OTP_WDATA_0);
	sys_write32(OTP_CMD_PROG, cfg->base + OTP_CMD);

	ret = wait_complete(dev);
	aspeed_otp_set_dap_vrr_default(dev);

	return ret;
}

int otp_prog_multi_data(const struct device *dev, uint32_t offset, uint32_t *data, int count)
{
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;
	int ret;

	/* Only 4 WDATA registers (WDATA_0..WDATA_3) exist per OTP_CMD_PROG_MULTI */
	if (count > 4)
		return -EINVAL;

	sys_write32(otp_region_ecc_active(dev, offset), cfg->base + OTP_ECC_EN);
	/* OTP_PMC_CQ doesn't exist on AST1040 */
	if (!IS_ENABLED(CONFIG_SOC_SERIES_AST10x0_G2))
		sys_write32(0x0, cfg->base + OTP_PMC_CQ);

	sys_write32(offset, cfg->base + OTP_ADDR);
	for (int i = 0; i < count; i++)
		sys_write32(data[i], cfg->base + OTP_WDATA_0 + 4 * i);

	sys_write32(OTP_CMD_PROG_MULTI, cfg->base + OTP_CMD);

	ret = wait_complete(dev);
	aspeed_otp_set_dap_vrr_default(dev);

	return ret;
}

static int aspeed_otp_read_locked(const struct device *dev, uint32_t offset, void *buf, int size)
{
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;
	int ret = 0;
	uint32_t rdata;

	for (int i = 0; i < size; i++) {
		ret = otp_read_data(dev, offset + i, &rdata);
		if (ret) {
			LOG_ERR("%s: read failed", __func__);
			break;
		}
		if (cfg->gran_bits == 32)
			((uint32_t *)buf)[i] = rdata;
		else
			((uint16_t *)buf)[i] = (uint16_t)rdata;
	}

	return ret;
}

static int aspeed_otp_read(const struct device *dev, uint32_t offset, void *buf, int size)
{
	struct otp_ast27xx_drv_state *state = (struct otp_ast27xx_drv_state *)dev->data;
	int ret;

	k_mutex_lock(&state->lock, K_FOREVER);
	ret = aspeed_otp_read_locked(dev, offset, buf, size);
	k_mutex_unlock(&state->lock);

	return ret;
}

static int aspeed_otp_write_locked(const struct device *dev, uint32_t offset, void *buf, int size)
{
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;
	int ret;

	/* count==0 would still burn stale OTP_WDATA_0..3 left from a prior call */
	if (size == 0)
		return -EINVAL;

	if (size == 1) {
		uint32_t wval = cfg->gran_bits == 32 ? ((uint32_t *)buf)[0] : ((uint16_t *)buf)[0];

		/* A value of 0 sets no bits (OTP only burns 0->1) and may have side effects */
		if (wval == 0)
			return 0;
	}

	if (cfg->gran_bits == 32) {
		uint32_t *data = (uint32_t *)buf;

		if (size == 1)
			ret = otp_prog_data(dev, offset, data[0]);
		else
			ret = otp_prog_multi_data(dev, offset, data, size);
	} else {
		uint32_t *data32 = (uint32_t *)buf;
		uint16_t *data = (uint16_t *)buf;

		if (size == 1) {
			/*
			 * Only matters for ECC regions: programming over a mismatched
			 * existing value ORs stale bits into the stored word and leaves
			 * its ECC code inconsistent, which surfaces later as an
			 * uncorrectable ECC error on read.
			 *
			 * Reads raw (bypassing ECC decode) rather than via
			 * otp_read_data(): a word burned before ECC was turned on
			 * for this region has no valid ECC code yet, so an
			 * ECC-decoded read would fail outright here and block a
			 * legitimate catch-up burn before the mismatch check even
			 * runs.
			 */
			if (otp_region_ecc_active(dev, offset)) {
				uint32_t rdata;

				ret = otp_read_data_raw(dev, offset, &rdata);
				if (ret)
					return ret;

				if ((uint16_t)rdata != 0 && (uint16_t)rdata != data[0]) {
					LOG_ERR("%s: 0x%x holds 0x%x, prog 0x%x would corrupt ECC",
						__func__, offset, (uint16_t)rdata, data[0]);
					return -EEXIST;
				}
			}

			ret = otp_prog_data(dev, offset, data[0]);
		} else if (size % 2 != 0) {
			ret = -EINVAL;
		} else {
			ret = otp_prog_multi_data(dev, offset, data32, size / 2);
		}
	}

	if (ret) {
		LOG_ERR("%s: prog failed", __func__);
		return ret;
	}

	/* Confirm every requested bit actually latched before reporting success */
	for (int i = 0; i < size; i++) {
		uint32_t rdata;
		uint32_t wanted;

		if (cfg->gran_bits == 32)
			wanted = ((uint32_t *)buf)[i];
		else
			wanted = ((uint16_t *)buf)[i];

		ret = otp_read_data(dev, offset + i, &rdata);
		if (ret == -OTP_CMD_ERR_REGION_FAIL) {
			/* Write-allowed but read-protected - the program above
			 * already succeeded, so don't fail over being unable
			 * to verify it.
			 */
			ret = 0;
			continue;
		}
		if (ret)
			break;

		if (cfg->gran_bits != 32)
			rdata = (uint16_t)rdata;

		if ((rdata & wanted) != wanted) {
			LOG_ERR("%s: offset 0x%x verify failed: want 0x%x got 0x%x",
				__func__, offset + i, wanted, rdata);
			ret = -EIO;
			break;
		}
	}

	return ret;
}

static int aspeed_otp_write(const struct device *dev, uint32_t offset, void *buf, int size)
{
	struct otp_ast27xx_drv_state *state = (struct otp_ast27xx_drv_state *)dev->data;
	int ret;

	k_mutex_lock(&state->lock, K_FOREVER);
	ret = aspeed_otp_write_locked(dev, offset, buf, size);
	k_mutex_unlock(&state->lock);

	return ret;
}

/*
 * Burns each word individually through aspeed_otp_write_locked()'s size==1
 * path (ECC mismatch pre-check, then a single OTP_CMD_PROG per word),
 * rather than otp_program_multi's OTP_CMD_PROG_MULTI HW batch command -
 * that batch path skips the pre-check and is only safe for ECC-less
 * regions (RBP is its only real caller). Stops at the first word that
 * fails rather than pressing on into the rest of the buffer.
 *
 * Not part of struct otp_driver_api - like otp_ast2700_bind_master(), this
 * is a direct hook for otp_ipc.c, which only ever targets this AST2700
 * driver.
 */
int otp_ast2700_program_seq(const struct device *dev, uint32_t offset, void *buf, int size)
{
	struct otp_ast27xx_drv_state *state = (struct otp_ast27xx_drv_state *)dev->data;
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;
	int ret;

	if (size == 0)
		return -EINVAL;

	k_mutex_lock(&state->lock, K_FOREVER);

	for (int i = 0; i < size; i++) {
		if (cfg->gran_bits == 32) {
			uint32_t word = ((uint32_t *)buf)[i];

			ret = aspeed_otp_write_locked(dev, offset + i, &word, 1);
		} else {
			uint16_t word = ((uint16_t *)buf)[i];

			ret = aspeed_otp_write_locked(dev, offset + i, &word, 1);
		}
		if (ret)
			break;
	}

	k_mutex_unlock(&state->lock);

	return ret;
}

static int aspeed_otp_ecc_init(const struct device *dev)
{
	struct otp_ast27xx_drv_state *state = (struct otp_ast27xx_drv_state *)dev->data;

#if defined(CONFIG_SOC_SERIES_AST10x0_G2)
	/* OTPSTRAP14 location is AST2700-specific; region layout is TBD on AST1040 */
	state->otp_hw_gbl_ecc_effect = 0x0;
	for (int m = 0; m < OTP_MASTER_SLOT_COUNT; m++)
		state->sw_gbl_ecc_en[m] = 0x0;

	return 0;
#else
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;
	int ret;
	uint32_t val;

	/* Check cfg_ecc_en */
	aspeed_otp_set_dap_vrr_default(dev);
	sys_write32(0, cfg->base + OTP_ECC_EN);
	sys_write32(OTPSTRAP14_ADDR, cfg->base + OTP_ADDR);
	sys_write32(OTP_CMD_READ, cfg->base + OTP_CMD);
	ret = wait_complete(dev);
	if (ret)
		return ret;

	val = sys_read32(cfg->base + OTP_RDATA);
	state->otp_hw_gbl_ecc_effect = (val & 0x1) ? 0x1 : 0x0;

	for (int m = 0; m < OTP_MASTER_SLOT_COUNT; m++) {
		state->sw_gbl_ecc_en[m] = state->otp_hw_gbl_ecc_effect;
		state->read_mode[m] = OTP_READ_MODE_NORMAL;
#if !defined(CONFIG_BOARD_AST2700_EVB_AST2700_A1_BOOTMCU)
		memcpy(state->region_ecc_tbl[m], otp_region_ecc_defaults,
		       sizeof(state->region_ecc_tbl[m]));
#endif
	}

	return 0;
#endif
}

/*
 * Raw, undecoded SCU0/SCU1 revision ID registers - lets a caller (e.g. the
 * CA35-side otp_ipc client) run its own ID0/ID1 comparison table instead of
 * trusting this driver's own aspeed_chip_version() decode, so the two
 * stay a single source of truth instead of two decode tables that could
 * silently drift apart.
 */
static int aspeed_chip_revid(const struct device *dev, uint32_t *revid0, uint32_t *revid1)
{
	ARG_UNUSED(dev);

#if defined(CONFIG_SOC_SERIES_AST10x0_G2)
	*revid0 = 0;
	*revid1 = 0;

	return -ENOTSUP;
#else
	*revid0 = sys_read32(SCU0_REVISION_ID);
	*revid1 = sys_read32(SCU1_REVISION_ID);

	return 0;
#endif
}

/*
 * Raw, undecoded SCU1 ROM patch version register - decoding differs between
 * A1 and A2 (see aspeed_otp_rom_info_a1()/a2() below), so this hands the raw
 * value to the caller (e.g. the CA35-side otp_ipc client) rather than
 * picking a decode scheme here.
 */
static int aspeed_otp_get_rom_patch_version(const struct device *dev, uint32_t *version)
{
#if defined(CONFIG_SOC_SERIES_AST10x0_G2)
	ARG_UNUSED(dev);
	*version = 0;

	return -ENOTSUP;
#else
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;

	*version = sys_read32(cfg->scu_base + SCU1_ROM_PATCH_OFFSET);

	return 0;
#endif
}

/*
 * Only records this caller's own read-mode preference; the actual
 * OTP_DAP_RQ write happens per-read in otp_read_data(), via
 * aspeed_otp_apply_read_mode(), so it's always derived fresh from
 * whichever master is actually doing the read.
 */
static int aspeed_otp_set_read_mode(const struct device *dev, uint32_t mode)
{
#if defined(CONFIG_SOC_SERIES_AST10x0_G2)
	ARG_UNUSED(dev);
	ARG_UNUSED(mode);

	return -ENOTSUP;
#else
	struct otp_ast27xx_drv_state *state = (struct otp_ast27xx_drv_state *)dev->data;
	uint32_t ver;

	/* DAP timing values below are only characterized for AST2700-A2 */
	aspeed_chip_version(dev, &ver);
	if (ver != OTP_AST2700_A2)
		return -ENOTSUP;

	state->read_mode[otp_current_master(state)] =
		mode == OTP_READ_MODE_MARGIN ? OTP_READ_MODE_MARGIN : OTP_READ_MODE_NORMAL;

	return 0;
#endif
}

#if !defined(CONFIG_SOC_SERIES_AST10x0_G2)
static void aspeed_otp_rom_info_a2(const struct device *dev)
{
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;
	uint32_t rom_patch_ver;

	rom_patch_ver = sys_read32(cfg->scu_base + SCU1_ROM_PATCH_OFFSET);

	if (rom_patch_ver == 0x0) {
		LOG_INF("\tROM patch: None");
	} else if ((rom_patch_ver & 0xFF) == 'v') {
		LOG_INF("\tROM patch: %.4s", (char *)&rom_patch_ver);
	} else {
		LOG_INF("\tROM patch: Unknown (0x%x)", rom_patch_ver);
	}
}

static void aspeed_otp_rom_info_a1(const struct device *dev)
{
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;
	int rom_patch_ver;
	char *rom_ver_str;

	/* Check ROM patch version */
	rom_patch_ver = sys_read32(cfg->scu_base + SCU1_ROM_PATCH_OFFSET);
	switch (rom_patch_ver) {
	case A1_OTP_ROM_PATCH_NONE:
		rom_ver_str = "None";
		break;
	case A1_OTP_ROM_PATCH_V1:
		rom_ver_str = "v1";
		break;
	case A1_OTP_ROM_PATCH_V2:
		rom_ver_str = "v2";
		break;
	case A1_OTP_ROM_PATCH_V3:
		rom_ver_str = "v3";
		break;
	default:
		rom_ver_str = "Unknown";
		break;
	}

	LOG_INF("\tROM patch: %s", rom_ver_str);
}
#endif /* !CONFIG_SOC_SERIES_AST10x0_G2 */

static void aspeed_otp_dump_info(const struct device *dev)
{
#if defined(CONFIG_SOC_SERIES_AST10x0_G2)
	/*
	 * ROM patch info (SCU1_ROM_PATCH_OFFSET) and CAL_REGION_START_ADDR
	 * both belong to the AST2700 region/SCU layout; region layout is
	 * still TBD on AST1040, so skip the whole dump rather than print
	 * misleading info read from addresses that have no confirmed
	 * meaning there.
	 */
	ARG_UNUSED(dev);
#else
	uint32_t offset = CAL_REGION_START_ADDR + CAL_VENDOR_KEY_HASH_OFFSET;
	uint16_t hash[CAL_VENDOR_KEY_HASH_BYTES / sizeof(uint16_t)];
	uint32_t ver;
	int ret;

	/* Dump ROM patch version */
	aspeed_chip_version(dev, &ver);

	if (ver == OTP_AST2700_A2) {
		aspeed_otp_rom_info_a2(dev);
	} else {
		aspeed_otp_rom_info_a1(dev);
	}

	/* Dump vendor keyhash */
	ret = aspeed_otp_read(dev, offset, hash, ARRAY_SIZE(hash));
	if (ret) {
		LOG_ERR("Failed to read vendor key hash");
		return;
	}

	uint32_t hash_prefix = ((uint32_t)sys_be16_to_cpu(hash[0]) << 16) |
			       sys_be16_to_cpu(hash[1]);
	const char *hsm_solution;

	if (hash_prefix == 0xddd4b37b)
		hsm_solution = "Dual-HSM";
	else if (hash_prefix == 0x428d18b0)
		hsm_solution = "Single-HSM";
	else
		hsm_solution = "unknown";

	LOG_INF("\tVendor key hash: %04x%04x... (%s)",
		sys_be16_to_cpu(hash[0]), sys_be16_to_cpu(hash[1]), hsm_solution);
#endif
}

#if defined(CONFIG_SOC_AST2700_BOOTMCU)
static uint32_t otp_master_id_pack(uint8_t id0, uint8_t id1, uint8_t id2, uint8_t id3)
{
	return id0 | ((uint32_t)id1 << 8) | ((uint32_t)id2 << 16) | ((uint32_t)id3 << 24);
}

static uint32_t otp_master_id_ext_pack(uint8_t id4, uint8_t id5, bool lock)
{
	return id4 | ((uint32_t)id5 << 8) | (lock ? OTP_MASTER_ID_LOCK : 0);
}

static void otp_lock_master_access(const struct device *dev)
{
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;

	/*
	 * Restrict which masters may access OTP before handing off to
	 * SSP/TSP. REG_MASTER_LOCK/RLOCK covers master ids 0-5, so ports
	 * 0-3 must be written before the _EXT write that also sets the
	 * lock bit, or the lock would latch before ports 0-3 are set.
	 */
	sys_write32(otp_master_id_pack(OTP_MID_BOOTMCU_DCHANNEL, OTP_MID_CA35_WRITE,
				       OTP_MID_SSP_SBUS, OTP_MID_TSP_SBUS),
		    cfg->base + OTP_MASTER_ID);
	sys_write32(otp_master_id_pack(OTP_MID_BOOTMCU_DCHANNEL, OTP_MID_CA35_READ,
				       OTP_MID_SSP_SBUS, OTP_MID_TSP_SBUS),
		    cfg->base + OTP_R_MASTER_ID);
	sys_write32(otp_master_id_ext_pack(OTP_MID_NONE, OTP_MID_NONE, true),
		    cfg->base + OTP_MASTER_ID_EXT);
	sys_write32(otp_master_id_ext_pack(OTP_MID_NONE, OTP_MID_NONE, true),
		    cfg->base + OTP_R_MASTER_ID_EXT);
}
#endif

static int otp_ast27xx_init(const struct device *dev)
{
	struct otp_ast27xx_config *cfg = (struct otp_ast27xx_config *)dev->config;
	struct otp_ast27xx_drv_state *state = (struct otp_ast27xx_drv_state *)dev->data;
	int rc;

	/* Must be ready before anything below can call a locked entry point */
	k_mutex_init(&state->lock);

	otp_unlock(dev);

	/* OTP ECC init */
	rc = aspeed_otp_ecc_init(dev);
	if (rc) {
		LOG_ERR("OTP ECC init failed, rc:%d", rc);
		return rc;
	}

	aspeed_otp_dump_info(dev);

	LOG_INF("\tGlobal ECC: %s", state->otp_hw_gbl_ecc_effect ? "enabled" : "disabled");

#if defined(CONFIG_SOC_AST2700_BOOTMCU)
	otp_lock_master_access(dev);
	LOG_INF("\t0x%x: OTP driver initialized, MASTER: 0x%x, master access locked",
		(uint32_t)cfg->base, OTP_MASTER);
#else
	LOG_INF("\t0x%x: OTP driver initialized, MASTER: 0x%x", (uint32_t)cfg->base, OTP_MASTER);
#endif

	return rc;
}

static int aspeed_otp_ecc_get_status(const struct device *dev, int *ecc_status)
{
	struct otp_ast27xx_drv_state *state = (struct otp_ast27xx_drv_state *)dev->data;
	int master = otp_current_master(state);

	if (state->otp_hw_gbl_ecc_effect)
		*ecc_status = OTP_ECC_GLOBAL_HW_ENABLED;
	else if (state->sw_gbl_ecc_en[master])
		*ecc_status = OTP_ECC_GLOBAL_SW_ENABLED;
	else
		*ecc_status = OTP_ECC_GLOBAL_DISABLED;

	return 0;
}

static int aspeed_otp_ecc_set_enable(const struct device *dev, bool enable)
{
	struct otp_ast27xx_drv_state *state = (struct otp_ast27xx_drv_state *)dev->data;

	if (!enable && state->otp_hw_gbl_ecc_effect)
		return -EACCES;

	state->sw_gbl_ecc_en[otp_current_master(state)] = enable ? 1 : 0;

	return 0;
}

#if !defined(CONFIG_SOC_SERIES_AST10x0_G2) && !defined(CONFIG_BOARD_AST2700_EVB_AST2700_A1_BOOTMCU)
static int aspeed_otp_ecc_get_policy(const struct device *dev, uint32_t region,
				     bool *ecc_en, bool *ecc_supported)
{
	struct otp_ast27xx_drv_state *state = (struct otp_ast27xx_drv_state *)dev->data;
	int master = otp_current_master(state);

	if (region >= OTP_REGION_ID_MAX)
		return -EINVAL;

	*ecc_en = state->region_ecc_tbl[master][region].ecc_en;
	*ecc_supported = state->region_ecc_tbl[master][region].ecc_supported;

	return 0;
}

static int aspeed_otp_ecc_set_policy(const struct device *dev, uint32_t region, bool ecc_en)
{
	struct otp_ast27xx_drv_state *state = (struct otp_ast27xx_drv_state *)dev->data;
	int master = otp_current_master(state);

	if (region >= OTP_REGION_ID_MAX)
		return -EINVAL;
	if (ecc_en && !state->region_ecc_tbl[master][region].ecc_supported)
		return -EINVAL;

	state->region_ecc_tbl[master][region].ecc_en = ecc_en;

	return 0;
}
#else
static int aspeed_otp_ecc_get_policy(const struct device *dev, uint32_t region,
				     bool *ecc_en, bool *ecc_supported)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(region);

	*ecc_en = false;
	*ecc_supported = false;

	return -ENOTSUP;
}

static int aspeed_otp_ecc_set_policy(const struct device *dev, uint32_t region, bool ecc_en)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(region);
	ARG_UNUSED(ecc_en);

	return -ENOTSUP;
}
#endif /* !CONFIG_SOC_SERIES_AST10x0_G2 && !CONFIG_BOARD_AST2700_EVB_AST2700_A1_BOOTMCU */

static struct otp_driver_api otp_funcs = {
	.otp_read_multi = aspeed_otp_read,
	.otp_program_multi = aspeed_otp_write,
	.get_chip_version = aspeed_chip_version,
	.get_chip_revid = aspeed_chip_revid,
	.get_rom_patch_version = aspeed_otp_get_rom_patch_version,
	.ecc_get_status = aspeed_otp_ecc_get_status,
	.ecc_set_enable = aspeed_otp_ecc_set_enable,
	.ecc_get_policy = aspeed_otp_ecc_get_policy,
	.ecc_set_policy = aspeed_otp_ecc_set_policy,
	.set_read_mode = aspeed_otp_set_read_mode,
	.addr_to_region = aspeed_otp_addr_to_region,
	.read_ecc_code = aspeed_otp_read_ecc_code,
	.get_region_protect = aspeed_otp_get_region_protect,
	.get_rbp_info = aspeed_otp_get_rbp_info,
};

static const struct otp_ast27xx_config otp_ast27xx_config = {
	.base = DT_REG_ADDR(DT_DRV_INST(0)),
	.scu_base = DT_REG_ADDR_BY_IDX(DT_INST_PHANDLE_BY_IDX(0, aspeed_scu, 0), 0),
	.gran_bits = DT_INST_PROP_OR(0, aspeed_otp_gran_bits, 16),
};

static struct otp_ast27xx_drv_state otp_ast27xx_state;

#define ASPEED_AST27XX_OTP_INIT(inst)					\
DEVICE_DT_INST_DEFINE(inst, otp_ast27xx_init, NULL,			\
		      &otp_ast27xx_state, &otp_ast27xx_config,		\
		      POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEVICE,	\
		      (void *)&otp_funcs);

DT_INST_FOREACH_STATUS_OKAY(ASPEED_AST27XX_OTP_INIT)
