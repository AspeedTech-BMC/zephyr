/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Copyright (c) 2023 ASPEED Technology Inc.
 */

/**
 * @file
 * @brief tinycrypt driver context info
 *
 * The file defines the structure which is used to store per session context
 * by the driver. Placed in common location so that crypto applications
 * can allocate memory for the required number of sessions, to free driver
 * from dynamic memory allocation.
 */

#ifndef ZEPHYR_DRIVERS_CRYPTO_ASPEED_PRIV_H_
#define ZEPHYR_DRIVERS_CRYPTO_ASPEED_PRIV_H_

#ifdef CONFIG_CRYPTO_ASPEED_G7
#define HACE_VAULT_KEY_COUNT (4)
#else
#define HACE_VAULT_KEY_COUNT (2)
#endif

struct aspeed_crypto_ctx {
	uint8_t ctx[64];
	struct aspeed_sg src_sg;
	struct aspeed_sg dst_sg;
	uint32_t cmd;
} __aligned(8);

BUILD_ASSERT(offsetof(struct aspeed_crypto_ctx, ctx) % 8 == 0);
BUILD_ASSERT(offsetof(struct aspeed_crypto_ctx, src_sg) % 8 == 0);
BUILD_ASSERT(offsetof(struct aspeed_crypto_ctx, dst_sg) % 8 == 0);

struct aspeed_crypto_drv_state {
	struct aspeed_crypto_ctx data;
	bool in_use;
};

#endif  /* ZEPHYR_DRIVERS_CRYPTO_ASPEED_PRIV_H_ */
