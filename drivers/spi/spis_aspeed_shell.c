/*
 * Copyright (c) 2026 ASPEED Technology Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <string.h>
#include <zephyr/cache.h>
#include <zephyr/device.h>
#include <zephyr/drivers/misc/aspeed/spis_aspeed.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/util.h>

#define SPIS_DEV_ENTRY(node_id) DEVICE_DT_GET(node_id),

static const struct device *const spis_devs[] = {
	DT_FOREACH_STATUS_OKAY(aspeed_ast10x0_g2_spis, SPIS_DEV_ENTRY)
};

/* Only devices of this driver are accepted, so the API never gets another device. */
static const struct device *spis_get_dev(const struct shell *sh, const char *name)
{
	for (size_t i = 0; i < ARRAY_SIZE(spis_devs); i++) {
		if (strcmp(spis_devs[i]->name, name) == 0) {
			if (!device_is_ready(spis_devs[i])) {
				shell_error(sh, "%s is not ready", name);
				return NULL;
			}
			return spis_devs[i];
		}
	}

	shell_error(sh, "%s is not a SPIS device", name);

	return NULL;
}

static int spis_parse(const struct shell *sh, const char *str, int base, unsigned long max,
		      unsigned long *val)
{
	int err = 0;

	*val = shell_strtoul(str, base, &err);
	if (err != 0 || *val > max) {
		shell_error(sh, "invalid value: %s", str);
		return -EINVAL;
	}

	return 0;
}

static int spis_report(const struct shell *sh, const char *what, int ret)
{
	switch (ret) {
	case 0:
		break;
	case -EACCES:
		shell_error(sh, "%s: blocked by write/read protection", what);
		break;
	case -EBUSY:
		shell_error(sh, "%s: engine is enabled, run \"spis disable\" first", what);
		break;
	case -ETIMEDOUT:
		shell_error(sh, "%s: timed out", what);
		break;
	default:
		shell_error(sh, "%s failed: %d", what, ret);
		break;
	}

	return ret;
}

static int cmd_dump(const struct shell *sh, size_t argc, char **argv)
{
	const struct device *dev = spis_get_dev(sh, argv[1]);
	struct spis_aspeed_regs r;
	bool is_4byte;

	if (dev == NULL) {
		return -ENODEV;
	}

	spis_aspeed_read_regs(dev, &r);
	spis_aspeed_is_4byte(dev, &is_4byte);

	shell_print(sh, "CTRL      0x%08x  en=%lu", r.ctrl, FIELD_GET(BIT(0), r.ctrl));
	shell_print(sh, "INIT_ADR  0x%08x  addr=0x%08lx done=%lu", r.init_adr,
		    r.init_adr & GENMASK(31, 10), FIELD_GET(BIT(0), r.init_adr));
	shell_print(sh, "CONFIG    0x%08x  ckdly=%lu 4b_sw=%lu 4b_mode=%u", r.config,
		    FIELD_GET(GENMASK(17, 16), r.config), FIELD_GET(BIT(13), r.config),
		    is_4byte ? 1U : 0U);
	shell_print(sh, "INFO_CTRL 0x%08x  wp=%lu rp=%lu sel=%lu offset=0x%02lx", r.info_ctrl,
		    FIELD_GET(BIT(31), r.info_ctrl), FIELD_GET(BIT(30), r.info_ctrl),
		    FIELD_GET(BIT(16), r.info_ctrl), r.info_ctrl & GENMASK(7, 2));
	shell_print(sh, "STATUS    0x%08x", r.status);
	shell_print(sh, "DC_CNT    0x%08x", r.dc_cnt);
	shell_print(sh, "WP        0x%08x", r.wp);

	return 0;
}

static int cmd_enable(const struct shell *sh, size_t argc, char **argv)
{
	const struct device *dev = spis_get_dev(sh, argv[1]);

	if (dev == NULL) {
		return -ENODEV;
	}

	return spis_report(sh, "enable", spis_aspeed_enable(dev, true));
}

static int cmd_disable(const struct shell *sh, size_t argc, char **argv)
{
	const struct device *dev = spis_get_dev(sh, argv[1]);

	if (dev == NULL) {
		return -ENODEV;
	}

	return spis_report(sh, "disable", spis_aspeed_enable(dev, false));
}

static int cmd_load(const struct shell *sh, size_t argc, char **argv)
{
	const struct device *dev = spis_get_dev(sh, argv[1]);
	unsigned long addr;
	uint32_t start;
	int ret;

	if (dev == NULL) {
		return -ENODEV;
	}

	ret = spis_parse(sh, argv[2], 0, UINT32_MAX, &addr);
	if (ret != 0) {
		return ret;
	}

	if ((addr % SPIS_ASPEED_LOAD_ALIGN) != 0U) {
		shell_error(sh, "address must be 2 KB aligned");
		return -EINVAL;
	}

	start = k_cycle_get_32();
	ret = spis_aspeed_load(dev, addr);
	if (ret == 0) {
		shell_print(sh, "INIT_DONE after %u us",
			    k_cyc_to_us_floor32(k_cycle_get_32() - start));
	}

	return spis_report(sh, "load", ret);
}

static int cmd_pattern(const struct shell *sh, size_t argc, char **argv)
{
	unsigned long addr;
	unsigned long len;
	unsigned long value;
	volatile uint32_t *p;
	int ret;

	ret = spis_parse(sh, argv[1], 0, UINT32_MAX, &addr);
	if (ret == 0) {
		ret = spis_parse(sh, argv[2], 0, UINT32_MAX, &len);
	}
	if (ret != 0) {
		return ret;
	}

	value = addr;
	if (argc > 3) {
		ret = spis_parse(sh, argv[3], 0, UINT32_MAX, &value);
		if (ret != 0) {
			return ret;
		}
	}

	if ((addr % 4) != 0U || (len % 4) != 0U || len == 0U) {
		shell_error(sh, "address and length must be 4-byte aligned and non-zero");
		return -EINVAL;
	}

	p = (volatile uint32_t *)addr;
	for (unsigned long i = 0; i < len / 4; i++) {
		p[i] = (uint32_t)(value + i * 4);
	}

	sys_cache_data_flush_range((void *)addr, len);

	shell_print(sh, "0x%08lx..0x%08lx = 0x%08lx + 4 * n", addr, addr + len - 1, value);

	return 0;
}

static int cmd_protect(const struct shell *sh, size_t argc, char **argv)
{
	const struct device *dev = spis_get_dev(sh, argv[1]);
	unsigned long mask;
	int ret;

	if (dev == NULL) {
		return -ENODEV;
	}

	ret = spis_parse(sh, argv[2], 16, UINT32_MAX, &mask);
	if (ret != 0) {
		return ret;
	}

	return spis_report(sh, "protect", spis_aspeed_protect(dev, mask));
}

static int cmd_info_write(const struct shell *sh, size_t argc, char **argv)
{
	const struct device *dev = spis_get_dev(sh, argv[1]);
	uint8_t buf[SPIS_ASPEED_INFO_SIZE];
	unsigned long offset;
	unsigned long val;
	size_t len = argc - 3;
	int ret;

	if (dev == NULL) {
		return -ENODEV;
	}

	ret = spis_parse(sh, argv[2], 0, SPIS_ASPEED_INFO_SIZE - 1, &offset);
	if (ret != 0) {
		return ret;
	}

	for (size_t i = 0; i < len; i++) {
		ret = spis_parse(sh, argv[3 + i], 16, 0xff, &val);
		if (ret != 0) {
			return ret;
		}
		buf[i] = val;
	}

	return spis_report(sh, "info write", spis_aspeed_info_write(dev, offset, buf, len));
}

static int cmd_info_read(const struct shell *sh, size_t argc, char **argv)
{
	const struct device *dev = spis_get_dev(sh, argv[1]);
	uint8_t buf[SPIS_ASPEED_INFO_SIZE];
	unsigned long offset;
	unsigned long len;
	int ret;

	if (dev == NULL) {
		return -ENODEV;
	}

	ret = spis_parse(sh, argv[2], 0, SPIS_ASPEED_INFO_SIZE - 1, &offset);
	if (ret == 0) {
		ret = spis_parse(sh, argv[3], 0, SPIS_ASPEED_INFO_SIZE, &len);
	}
	if (ret != 0) {
		return ret;
	}

	ret = spis_aspeed_info_read(dev, offset, buf, len);
	if (ret != 0) {
		return spis_report(sh, "info read", ret);
	}

	for (size_t i = 0; i < len; i += 16) {
		char line[16 * 3 + 1];
		size_t n = MIN(len - i, 16U);
		size_t pos = 0;

		for (size_t j = 0; j < n; j++) {
			pos += snprintf(&line[pos], sizeof(line) - pos, " %02x", buf[i + j]);
		}
		shell_print(sh, "%02lx:%s", offset + i, line);
	}

	return 0;
}

static int cmd_info_offset(const struct shell *sh, size_t argc, char **argv)
{
	const struct device *dev = spis_get_dev(sh, argv[1]);
	unsigned long offset;
	int ret;

	if (dev == NULL) {
		return -ENODEV;
	}

	ret = spis_parse(sh, argv[2], 0, SPIS_ASPEED_INFO_SIZE - 1, &offset);
	if (ret != 0) {
		return ret;
	}

	return spis_report(sh, "info offset", spis_aspeed_set_sfdp_offset(dev, offset));
}

static int cmd_info_protect(const struct shell *sh, size_t argc, char **argv)
{
	const struct device *dev = spis_get_dev(sh, argv[1]);
	bool wp;
	bool rp;

	if (dev == NULL) {
		return -ENODEV;
	}

	if (strcmp(argv[2], "w") == 0) {
		wp = true;
		rp = false;
	} else if (strcmp(argv[2], "r") == 0) {
		wp = false;
		rp = true;
	} else if (strcmp(argv[2], "rw") == 0) {
		wp = true;
		rp = true;
	} else {
		shell_error(sh, "expected w, r or rw");
		return -EINVAL;
	}

	return spis_report(sh, "info protect", spis_aspeed_info_protect(dev, wp, rp));
}

static void spis_device_name_get(size_t idx, struct shell_static_entry *entry)
{
	entry->syntax = (idx < ARRAY_SIZE(spis_devs)) ? spis_devs[idx]->name : NULL;
	entry->handler = NULL;
	entry->help = NULL;
	entry->subcmd = NULL;
}

SHELL_DYNAMIC_CMD_CREATE(dsub_spis_dev, spis_device_name_get);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_spis_info,
	SHELL_CMD_ARG(write, &dsub_spis_dev,
		      "Write Info RAM bytes (hex)\n"
		      "Usage: spis info write <device> <offset> <byte> [<byte> ...]",
		      cmd_info_write, 4, SHELL_OPT_ARG_MAX),
	SHELL_CMD_ARG(read, &dsub_spis_dev,
		      "Read Info RAM bytes back (engine must be disabled)\n"
		      "Usage: spis info read <device> <offset> <length>",
		      cmd_info_read, 4, 0),
	SHELL_CMD_ARG(offset, &dsub_spis_dev,
		      "Set the Info RAM offset of SFDP address 0\n"
		      "Usage: spis info offset <device> <offset>",
		      cmd_info_offset, 3, 0),
	SHELL_CMD_ARG(protect, &dsub_spis_dev,
		      "Block Info RAM writes (w), reads (r) or both (rw) until reset\n"
		      "Usage: spis info protect <device> <w|r|rw>",
		      cmd_info_protect, 3, 0),
	SHELL_SUBCMD_SET_END
);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_spis,
	SHELL_CMD_ARG(dump, &dsub_spis_dev,
		      "Dump registers\n"
		      "Usage: spis dump <device>",
		      cmd_dump, 2, 0),
	SHELL_CMD_ARG(enable, &dsub_spis_dev,
		      "Enable the SPI engine (takes effect at next CS# high)\n"
		      "Usage: spis enable <device>",
		      cmd_enable, 2, 0),
	SHELL_CMD_ARG(disable, &dsub_spis_dev,
		      "Disable the SPI engine (takes effect at next CS# high)\n"
		      "Usage: spis disable <device>",
		      cmd_disable, 2, 0),
	SHELL_CMD_ARG(load, &dsub_spis_dev,
		      "Prefetch 2 KB from an M-bus address (2 KB aligned)\n"
		      "Usage: spis load <device> <address>",
		      cmd_load, 3, 0),
	SHELL_CMD_ARG(protect, &dsub_spis_dev,
		      "Write-protect registers until reset (WP register bits, hex)\n"
		      "Usage: spis protect <device> <mask>",
		      cmd_protect, 3, 0),
	SHELL_CMD(info, &sub_spis_info, "Info RAM (JEDEC ID / SFDP) commands", NULL),
	SHELL_CMD_ARG(pattern, NULL,
		      "Fill memory with an address pattern: word n = <value> + 4 * n\n"
		      "<value> defaults to <address>.\n"
		      "Usage: spis pattern <address> <length> [<value>]",
		      cmd_pattern, 3, 1),
	SHELL_SUBCMD_SET_END
);

SHELL_CMD_REGISTER(spis, &sub_spis, "ASPEED SPI slave (SPIS) commands", NULL);
