/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Copyright (c) 2023 ASPEED Technology Inc.
 */

/**
 * @file
 * @brief AES shell commands.
 */

#include <zephyr/device.h>
#include <zephyr/crypto/crypto.h>
#include <zephyr/crypto/cipher.h>
#include <zephyr/shell/shell.h>

/*
 * 0 (default): only aes_cbc/aes_cbc_vault run, and only against
 * aes256cbc_tv, to keep the test image small enough to fit in flash.
 * Set to 1 to build in the full AES ECB/CBC/CTR and DES/TDES test suite
 * (AES-128/192 CBC included).
 */
#define CRYPTO_TEST_HARDENING 0

#define LOG_LEVEL CONFIG_CRYPTO_LOG_LEVEL
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(crypto);

#ifdef CONFIG_CRYPTO_ASPEED
#define CRYPTO_DRV_NAME		DEVICE_DT_NAME(DT_INST(0, aspeed_hace))
#else
#error "You need to enable ASPEED crypto device"
#endif

struct cipher_testvec {
	const char *key;
	const char *iv;
	const char *iv_out;
	const char *ptext;
	const char *ctext;
	unsigned short klen;
	unsigned int len;
};

uint32_t cap_flags;

#if CRYPTO_TEST_HARDENING
/*
 * AES ECB/CBC vectors below are NIST CAVP AESVS KeySbox test vectors
 * (csrc.nist.gov/projects/cryptographic-algorithm-validation-program/
 * block-ciphers, KAT_AES.zip). KeySbox uses a distinct, non-zero,
 * non-repeating key per entry (GFSbox's all-zero key can't catch a
 * byte-order/endianness bug, since reversing an all-zero key is a no-op).
 */
static const struct cipher_testvec aes128ecb_tv[] = {
	{
		.key = "\x10\xa5\x88\x69\xd7\x4b\xe5\xa3\x74\xcf\x86\x7c\xfb\x47\x38\x59",
		.klen = 16,
		.ptext = "\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
		.ctext = "\x6d\x25\x1e\x69\x44\xb0\x51\xe0\x4e\xaa\x6f\xb4\xdb\xf7\x84\x65",
		.len = 16,
	},
	{
		.key = "\xca\xea\x65\xcd\xbb\x75\xe9\x16\x9e\xcd\x22\xeb\xe6\xe5\x46\x75",
		.klen = 16,
		.ptext = "\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
		.ctext = "\x6e\x29\x20\x11\x90\x15\x2d\xf4\xee\x05\x81\x39\xde\xf6\x10\xbb",
		.len = 16,
	},
};

static const struct cipher_testvec aes192ecb_tv[] = {
	{
		.key = "\xe9\xf0\x65\xd7\xc1\x35\x73\x58\x7f\x78\x75\x35\x7d\xfb\xb1\x6c"
		       "\x53\x48\x9f\x6a\x4b\xd0\xf7\xcd",
		.klen = 24,
		.ptext = "\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
		.ctext = "\x09\x56\x25\x9c\x9c\xd5\xcf\xd0\x18\x1c\xca\x53\x38\x0c\xde\x06",
		.len = 16,
	},
	{
		.key = "\x15\xd2\x0f\x6e\xbc\x7e\x64\x9f\xd9\x5b\x76\xb1\x07\xe6\xda\xba"
		       "\x96\x7c\x8a\x94\x84\x79\x7f\x29",
		.klen = 24,
		.ptext = "\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
		.ctext = "\x8e\x4e\x18\x42\x4e\x59\x1a\x3d\x5b\x6f\x08\x76\xf1\x6f\x85\x94",
		.len = 16,
	},
};

static const struct cipher_testvec aes256ecb_tv[] = {
	{
		.key = "\xc4\x7b\x02\x94\xdb\xbb\xee\x0f\xec\x47\x57\xf2\x2f\xfe\xee\x35"
		       "\x87\xca\x47\x30\xc3\xd3\x3b\x69\x1d\xf3\x8b\xab\x07\x6b\xc5\x58",
		.klen = 32,
		.ptext = "\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
		.ctext = "\x46\xf2\xfb\x34\x2d\x6f\x0a\xb4\x77\x47\x6f\xc5\x01\x24\x2c\x5f",
		.len = 16,
	},
	{
		.key = "\x28\xd4\x6c\xff\xa1\x58\x53\x31\x94\x21\x4a\x91\xe7\x12\xfc\x2b"
		       "\x45\xb5\x18\x07\x66\x75\xaf\xfd\x91\x0e\xde\xca\x5f\x41\xac\x64",
		.klen = 32,
		.ptext = "\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
		.ctext = "\x4b\xf3\xb0\xa6\x9a\xeb\x66\x57\x79\x4f\x29\x01\xb1\x44\x0a\xd4",
		.len = 16,
	},
	{
		.key = "\xc1\xcc\x35\x8b\x44\x99\x09\xa1\x94\x36\xcf\xbb\x3f\x85\x2e\xf8"
		       "\xbc\xb5\xed\x12\xac\x70\x58\x32\x5f\x56\xe6\x09\x9a\xab\x1a\x1c",
		.klen = 32,
		.ptext = "\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00",
		.ctext = "\x35\x20\x65\x27\x21\x69\xab\xf9\x85\x68\x43\x92\x7d\x06\x74\xfd",
		.len = 16,
	},
};
#endif /* CRYPTO_TEST_HARDENING */

/*
 * AES-128/192-CBC vectors are the NIST SP 800-38A Appendix F.2.1/F.2.3
 * example vectors -- same key/IV/plaintext family as the AES-256-CBC
 * vector below (F.2.5), so all three share one non-zero IV and one
 * non-zero, multi-block plaintext instead of the KeySbox all-zero
 * iv/ptext case (which can't catch an IV/plaintext byte-order bug).
 * AES-128/192 are only built in when CRYPTO_TEST_HARDENING is set --
 * aes256cbc_tv below is always kept, since it's the default test.
 */
static const struct cipher_testvec aes128cbc_tv[] = {
	{
		.key = "\x2b\x7e\x15\x16\x28\xae\xd2\xa6"
		       "\xab\xf7\x15\x88\x09\xcf\x4f\x3c",
		.klen = 16,
		.iv = "\x00\x01\x02\x03\x04\x05\x06\x07"
		      "\x08\x09\x0a\x0b\x0c\x0d\x0e\x0f",
		.iv_out = "\x3f\xf1\xca\xa1\x68\x1f\xac\x09"
			  "\x12\x0e\xca\x30\x75\x86\xe1\xa7",
		.ptext = "\x6b\xc1\xbe\xe2\x2e\x40\x9f\x96"
			 "\xe9\x3d\x7e\x11\x73\x93\x17\x2a"
			 "\xae\x2d\x8a\x57\x1e\x03\xac\x9c"
			 "\x9e\xb7\x6f\xac\x45\xaf\x8e\x51"
			 "\x30\xc8\x1c\x46\xa3\x5c\xe4\x11"
			 "\xe5\xfb\xc1\x19\x1a\x0a\x52\xef"
			 "\xf6\x9f\x24\x45\xdf\x4f\x9b\x17"
			 "\xad\x2b\x41\x7b\xe6\x6c\x37\x10",
		.ctext = "\x00\x01\x02\x03\x04\x05\x06\x07" /* IV */
			 "\x08\x09\x0a\x0b\x0c\x0d\x0e\x0f"
			 "\x76\x49\xab\xac\x81\x19\xb2\x46" /* Ciphertext */
			 "\xce\xe9\x8e\x9b\x12\xe9\x19\x7d"
			 "\x50\x86\xcb\x9b\x50\x72\x19\xee"
			 "\x95\xdb\x11\x3a\x91\x76\x78\xb2"
			 "\x73\xbe\xd6\xb8\xe3\xc1\x74\x3b"
			 "\x71\x16\xe6\x9e\x22\x22\x95\x16"
			 "\x3f\xf1\xca\xa1\x68\x1f\xac\x09"
			 "\x12\x0e\xca\x30\x75\x86\xe1\xa7",
		.len = 64,
	},
};

static const struct cipher_testvec aes192cbc_tv[] = {
	{
		.key = "\x8e\x73\xb0\xf7\xda\x0e\x64\x52"
		       "\xc8\x10\xf3\x2b\x80\x90\x79\xe5"
		       "\x62\xf8\xea\xd2\x52\x2c\x6b\x7b",
		.klen = 24,
		.iv = "\x00\x01\x02\x03\x04\x05\x06\x07"
		      "\x08\x09\x0a\x0b\x0c\x0d\x0e\x0f",
		.iv_out = "\x08\xb0\xe2\x79\x88\x59\x88\x81"
			  "\xd9\x20\xa9\xe6\x4f\x56\x15\xcd",
		.ptext = "\x6b\xc1\xbe\xe2\x2e\x40\x9f\x96"
			 "\xe9\x3d\x7e\x11\x73\x93\x17\x2a"
			 "\xae\x2d\x8a\x57\x1e\x03\xac\x9c"
			 "\x9e\xb7\x6f\xac\x45\xaf\x8e\x51"
			 "\x30\xc8\x1c\x46\xa3\x5c\xe4\x11"
			 "\xe5\xfb\xc1\x19\x1a\x0a\x52\xef"
			 "\xf6\x9f\x24\x45\xdf\x4f\x9b\x17"
			 "\xad\x2b\x41\x7b\xe6\x6c\x37\x10",
		.ctext = "\x00\x01\x02\x03\x04\x05\x06\x07" /* IV */
			 "\x08\x09\x0a\x0b\x0c\x0d\x0e\x0f"
			 "\x4f\x02\x1d\xb2\x43\xbc\x63\x3d" /* Ciphertext */
			 "\x71\x78\x18\x3a\x9f\xa0\x71\xe8"
			 "\xb4\xd9\xad\xa9\xad\x7d\xed\xf4"
			 "\xe5\xe7\x38\x76\x3f\x69\x14\x5a"
			 "\x57\x1b\x24\x20\x12\xfb\x7a\xe0"
			 "\x7f\xa9\xba\xac\x3d\xf1\x02\xe0"
			 "\x08\xb0\xe2\x79\x88\x59\x88\x81"
			 "\xd9\x20\xa9\xe6\x4f\x56\x15\xcd",
		.len = 64,
	},
};

static const struct cipher_testvec aes256cbc_tv[] = {
	{
		.key = "\x60\x3d\xeb\x10\x15\xca\x71\xbe"
		       "\x2b\x73\xae\xf0\x85\x7d\x77\x81"
		       "\x1f\x35\x2c\x07\x3b\x61\x08\xd7"
		       "\x2d\x98\x10\xa3\x09\x14\xdf\xf4",
		.klen = 32,
		.iv = "\x00\x01\x02\x03\x04\x05\x06\x07"
		      "\x08\x09\x0a\x0b\x0c\x0d\x0e\x0f",
		.iv_out = "\xb2\xeb\x05\xe2\xc3\x9b\xe9\xfc"
			  "\xda\x6c\x19\x07\x8c\x6a\x9d\x1b",
		.ptext = "\x6b\xc1\xbe\xe2\x2e\x40\x9f\x96"
			 "\xe9\x3d\x7e\x11\x73\x93\x17\x2a"
			 "\xae\x2d\x8a\x57\x1e\x03\xac\x9c"
			 "\x9e\xb7\x6f\xac\x45\xaf\x8e\x51"
			 "\x30\xc8\x1c\x46\xa3\x5c\xe4\x11"
			 "\xe5\xfb\xc1\x19\x1a\x0a\x52\xef"
			 "\xf6\x9f\x24\x45\xdf\x4f\x9b\x17"
			 "\xad\x2b\x41\x7b\xe6\x6c\x37\x10",
		.ctext = "\x00\x01\x02\x03\x04\x05\x06\x07" /* IV */
			 "\x08\x09\x0a\x0b\x0c\x0d\x0e\x0f"
			 "\xf5\x8c\x4c\x04\xd6\xe5\xf1\xba" /* Ciphertext */
			 "\x77\x9e\xab\xfb\x5f\x7b\xfb\xd6"
			 "\x9c\xfc\x4e\x96\x7e\xdb\x80\x8d"
			 "\x67\x9f\x77\x7b\xc6\x70\x2c\x7d"
			 "\x39\xf2\x33\x69\xa9\xd9\xba\xcf"
			 "\xa5\x30\xe2\x63\x04\x23\x14\x61"
			 "\xb2\xeb\x05\xe2\xc3\x9b\xe9\xfc"
			 "\xda\x6c\x19\x07\x8c\x6a\x9d\x1b",
		.len = 64,
	},
};

#if CRYPTO_TEST_HARDENING
/*
 * AES CTR vectors are derived from the NIST SP 800-38A Appendix F.5 example
 * key/plaintext/initial-counter values; the ciphertext was computed and
 * cross-checked with a reference AES implementation (not from a CAVP KAT
 * file -- AESVS does not cover CTR mode).
 *
 * The HACE driver reuses the same handler for CTR mode as it does for CBC
 * (see aspeed_crypto_session_setup()), which prefixes the IV/initial-counter
 * to the front of the output buffer the same way CBC does. So .ctext here is
 * "IV || ciphertext" (32 bytes total), matching the aes*cbc_tv convention,
 * not a bare 16-byte CTR ciphertext.
 */
static const struct cipher_testvec aes128ctr_tv[] = {
	{
		.key = "\x2b\x7e\x15\x16\x28\xae\xd2\xa6\xab\xf7\x15\x88\x09\xcf"
		       "\x4f\x3c",
		.klen = 16,
		.iv = "\xf0\xf1\xf2\xf3\xf4\xf5\xf6\xf7\xf8\xf9\xfa\xfb\xfc\xfd\xfe"
		      "\xff",
		.ptext = "\x6b\xc1\xbe\xe2\x2e\x40\x9f\x96\xe9\x3d\x7e\x11\x73\x93"
			 "\x17\x2a",
		.ctext = "\xf0\xf1\xf2\xf3\xf4\xf5\xf6\xf7\xf8\xf9\xfa\xfb\xfc\xfd"
			 "\xfe\xff" /* IV */
			 "\x87\x4d\x61\x91\xb6\x20\xe3\x26\x1b\xef\x68\x64\x99\x0d"
			 "\xb6\xce", /* Ciphertext */
		.len = 16,
	},
	{
		.key = "\x2b\x7e\x15\x16\x28\xae\xd2\xa6\xab\xf7\x15\x88\x09\xcf"
		       "\x4f\x3c",
		.klen = 16,
		.iv = "\xf0\xf1\xf2\xf3\xf4\xf5\xf6\xf7\xf8\xf9\xfa\xfb\xfc\xfd\xff"
		      "\x00",
		.ptext = "\xae\x2d\x8a\x57\x1e\x03\xac\x9c\x9e\xb7\x6f\xac\x45\xaf"
			 "\x8e\x51",
		.ctext = "\xf0\xf1\xf2\xf3\xf4\xf5\xf6\xf7\xf8\xf9\xfa\xfb\xfc\xfd"
			 "\xff\x00" /* IV */
			 "\x98\x06\xf6\x6b\x79\x70\xfd\xff\x86\x17\x18\x7b\xb9\xff"
			 "\xfd\xff", /* Ciphertext */
		.len = 16,
	},
};

static const struct cipher_testvec aes192ctr_tv[] = {
	{
		.key = "\x8e\x73\xb0\xf7\xda\x0e\x64\x52\xc8\x10\xf3\x2b\x80\x90"
		       "\x79\xe5"
		       "\x62\xf8\xea\xd2\x52\x2c\x6b\x7b",
		.klen = 24,
		.iv = "\xf0\xf1\xf2\xf3\xf4\xf5\xf6\xf7\xf8\xf9\xfa\xfb\xfc\xfd\xfe"
		      "\xff",
		.ptext = "\x6b\xc1\xbe\xe2\x2e\x40\x9f\x96\xe9\x3d\x7e\x11\x73\x93"
			 "\x17\x2a",
		.ctext = "\xf0\xf1\xf2\xf3\xf4\xf5\xf6\xf7\xf8\xf9\xfa\xfb\xfc\xfd"
			 "\xfe\xff" /* IV */
			 "\x1a\xbc\x93\x24\x17\x52\x1c\xa2\x4f\x2b\x04\x59\xfe\x7e"
			 "\x6e\x0b", /* Ciphertext */
		.len = 16,
	},
	{
		.key = "\x8e\x73\xb0\xf7\xda\x0e\x64\x52\xc8\x10\xf3\x2b\x80\x90"
		       "\x79\xe5"
		       "\x62\xf8\xea\xd2\x52\x2c\x6b\x7b",
		.klen = 24,
		.iv = "\xf0\xf1\xf2\xf3\xf4\xf5\xf6\xf7\xf8\xf9\xfa\xfb\xfc\xfd\xff"
		      "\x00",
		.ptext = "\xae\x2d\x8a\x57\x1e\x03\xac\x9c\x9e\xb7\x6f\xac\x45\xaf"
			 "\x8e\x51",
		.ctext = "\xf0\xf1\xf2\xf3\xf4\xf5\xf6\xf7\xf8\xf9\xfa\xfb\xfc\xfd"
			 "\xff\x00" /* IV */
			 "\x09\x03\x39\xec\x0a\xa6\xfa\xef\xd5\xcc\xc2\xc6\xf4\xce"
			 "\x8e\x94", /* Ciphertext */
		.len = 16,
	},
};

static const struct cipher_testvec aes256ctr_tv[] = {
	{
		.key = "\x60\x3d\xeb\x10\x15\xca\x71\xbe\x2b\x73\xae\xf0\x85\x7d"
		       "\x77\x81"
		       "\x1f\x35\x2c\x07\x3b\x61\x08\xd7\x2d\x98\x10\xa3\x09\x14"
		       "\xdf\xf4",
		.klen = 32,
		.iv = "\xf0\xf1\xf2\xf3\xf4\xf5\xf6\xf7\xf8\xf9\xfa\xfb\xfc\xfd\xfe"
		      "\xff",
		.ptext = "\x6b\xc1\xbe\xe2\x2e\x40\x9f\x96\xe9\x3d\x7e\x11\x73\x93"
			 "\x17\x2a",
		.ctext = "\xf0\xf1\xf2\xf3\xf4\xf5\xf6\xf7\xf8\xf9\xfa\xfb\xfc\xfd"
			 "\xfe\xff" /* IV */
			 "\x60\x1e\xc3\x13\x77\x57\x89\xa5\xb7\xa7\xf5\x04\xbb\xf3"
			 "\xd2\x28", /* Ciphertext */
		.len = 16,
	},
	{
		.key = "\x60\x3d\xeb\x10\x15\xca\x71\xbe\x2b\x73\xae\xf0\x85\x7d"
		       "\x77\x81"
		       "\x1f\x35\x2c\x07\x3b\x61\x08\xd7\x2d\x98\x10\xa3\x09\x14"
		       "\xdf\xf4",
		.klen = 32,
		.iv = "\xf0\xf1\xf2\xf3\xf4\xf5\xf6\xf7\xf8\xf9\xfa\xfb\xfc\xfd\xff"
		      "\x00",
		.ptext = "\xae\x2d\x8a\x57\x1e\x03\xac\x9c\x9e\xb7\x6f\xac\x45\xaf"
			 "\x8e\x51",
		.ctext = "\xf0\xf1\xf2\xf3\xf4\xf5\xf6\xf7\xf8\xf9\xfa\xfb\xfc\xfd"
			 "\xff\x00" /* IV */
			 "\xf4\x43\xe3\xca\x4d\x62\xb5\x9a\xca\x84\xe9\x90\xca\xca"
			 "\xf5\xc5", /* Ciphertext */
		.len = 16,
	},
	{
		.key = "\x60\x3d\xeb\x10\x15\xca\x71\xbe\x2b\x73\xae\xf0\x85\x7d"
		       "\x77\x81"
		       "\x1f\x35\x2c\x07\x3b\x61\x08\xd7\x2d\x98\x10\xa3\x09\x14"
		       "\xdf\xf4",
		.klen = 32,
		.iv = "\xf0\xf1\xf2\xf3\xf4\xf5\xf6\xf7\xf8\xf9\xfa\xfb\xfc\xfd\xff"
		      "\x01",
		.ptext = "\x30\xc8\x1c\x46\xa3\x5c\xe4\x11\xe5\xfb\xc1\x19\x1a\x0a"
			 "\x52\xef",
		.ctext = "\xf0\xf1\xf2\xf3\xf4\xf5\xf6\xf7\xf8\xf9\xfa\xfb\xfc\xfd"
			 "\xff\x01" /* IV */
			 "\x2b\x09\x30\xda\xa2\x3d\xe9\x4c\xe8\x70\x17\xba\x2d\x84"
			 "\x98\x8d", /* Ciphertext */
		.len = 16,
	},
};
#endif /* CRYPTO_TEST_HARDENING */

#if CRYPTO_TEST_HARDENING
/*
 * DES vectors use distinct, non-repeating-byte keys (from NIST's legacy
 * DES substitution-table KAT, TECBsubtab.rsp) -- a key like 0x0101...01
 * has the same blind spot as an all-zero key for catching a byte-order
 * bug, since reversing it is a no-op.
 */
static const struct cipher_testvec des_ecb_tv[] = {
	{
		.key = "\x7c\xa1\x10\x45\x4a\x1a\x6e\x57",
		.klen = 8,
		.ptext = "\x01\xa1\xd6\xd0\x39\x77\x67\x42",
		.ctext = "\x69\x0f\x5b\x0d\x9a\x26\x93\x9b",
		.len = 8,
	},
	{
		.key = "\x01\x31\xd9\x61\x9d\xc1\x37\x6e",
		.klen = 8,
		.ptext = "\x5c\xd5\x4c\xa8\x3d\xef\x57\xda",
		.ctext = "\x7a\x38\x9d\x10\x35\x4b\xd2\x71",
		.len = 8,
	},
	{
		.key = "\x07\xa1\x13\x3e\x4a\x0b\x26\x86",
		.klen = 8,
		.ptext = "\x02\x48\xd4\x38\x06\xf6\x71\x72",
		.ctext = "\x86\x8e\xbb\x51\xca\xb4\x59\x9a",
		.len = 8,
	},
};

/*
 * Genuine (independent K1/K2/K3) Triple DES vectors, from NIST CAVP's
 * Multi-block Message Test set for TDES ECB (tdesmmt.zip, TECBMMT3.rsp).
 */
static const struct cipher_testvec tdes_ecb_tv[] = {
	{
		.key = "\xe9\x7c\x83\x13\xba\x26\x5d\x43\x25\x4c\xbf\x9e\x8f\x7c\x2a\xa8"
		       "\xa7\x54\xd6\x5e\x8a\xe9\x97\xe3",
		.klen = 24,
		.ptext = "\x46\x56\xed\x81\xa8\xbc\x58\xa9",
		.ctext = "\x42\x6a\x0a\xc2\x65\x86\xbf\x6c",
		.len = 8,
	},
	{
		.key = "\x86\x6d\x38\x94\xb3\x67\x0e\xfe\x37\x54\xa2\xe5\x0e\x76\x7f\xcd"
		       "\x34\x51\xfb\x68\x89\xda\xfe\xb5",
		.klen = 24,
		.ptext = "\x50\xea\xab\x2a\x14\x14\x07\xc4\x7d\x71\x6b\x70\x36\x50\xf3\xa8",
		.ctext = "\xb7\x84\xaf\xf1\x1d\x71\x5d\x60\x18\x5d\x11\x1a\x29\x10\xeb\xca",
		.len = 16,
	},
	{
		.key = "\x02\x20\x04\x83\xba\x6d\xf7\x67\x5d\xea\x40\x73\xb0\x2a\x1c\x5b"
		       "\x85\x02\x54\x23\xe5\xc4\xa4\xb5",
		.klen = 24,
		.ptext = "\x30\x0c\xe0\x17\x8d\x4d\x54\x56\x40\x24\x3b\x9d\xb8\x18\x90\x4a"
			 "\xe9\x17\x19\x5d\xe7\xbb\x9a\xda",
		.ctext = "\x8f\x83\x4b\x37\xf7\x40\x4e\x5e\xdb\x32\xd1\x0b\x17\x5c\x28\xac"
			 "\x6d\x94\x3b\x19\xc2\x59\x83\x49",
		.len = 24,
	},
};
#endif /* CRYPTO_TEST_HARDENING */

static void print_buffer_comparison(const uint8_t *wanted_result,
				    uint8_t *result, size_t length)
{
	int i, j;

	printk("Was waiting for:\n");

	for (i = 0, j = 1; i < length; i++, j++) {
		printk("%02x ", wanted_result[i]);

		if (j == 0x10) {
			printk("\n");
			j = 0;
		}
	}

	printk("\n But got:\n");

	for (i = 0, j = 1; i < length; i++, j++) {
		printk("%02x ", result[i]);

		if (j == 0x10) {
			printk("\n");
			j = 0;
		}
	}

	printk("\n");
}

static int validate_hw_compatibility(const struct device *dev)
{
	uint32_t flags = 0U;

	flags = crypto_query_hwcaps(dev);
	if ((flags & CAP_RAW_KEY) == 0U) {
		LOG_INF("Please provision the key separately "
				"as the module doesn't support a raw key");
		return -1;
	}

	if ((flags & CAP_SYNC_OPS) == 0U) {
		LOG_ERR("The app assumes sync semantics. "
				"Please rewrite the app accordingly before proceeding");
		return -1;
	}

	if ((flags & CAP_SEPARATE_IO_BUFS) == 0U) {
		LOG_ERR("The app assumes distinct IO buffers. "
				"Please rewrite the app accordingly before proceeding");
		return -1;
	}

	cap_flags = CAP_RAW_KEY | CAP_SYNC_OPS | CAP_SEPARATE_IO_BUFS;

	return 0;

}

/* Pure byte-compare helper shared by the encrypt/decrypt known-answer
 * checks below -- logs a diff on mismatch. Callers that have no
 * known-answer to check against (e.g. a vault/opaque key test) simply
 * don't call this, instead of aes_encrypt()/aes_decrypt() having to
 * special-case that for them.
 */
static int cipher_compare(const uint8_t *expect, uint8_t *actual, size_t len)
{
	int ret = memcmp(expect, actual, len);

	if (ret)
		print_buffer_comparison(expect, actual, len);

	return ret;
}

#if CRYPTO_TEST_HARDENING
/* DES and TDES only differ by the algo passed to cipher_begin_session();
 * the driver only wires up ECB for them (see aspeed_crypto_session_setup()),
 * so unlike aes_encrypt()/aes_decrypt() these don't take a mode or IV.
 */
static int des_encrypt(const struct device *dev, enum cipher_algo algo, const uint8_t *key,
		       unsigned short klen, const uint8_t *ptext, unsigned int ptext_len,
		       uint8_t *out_buf, size_t out_buf_max)
{
	int ret = 0;
	struct cipher_ctx ini;
	struct cipher_pkt cipher;

	ini.keylen = klen;
	ini.flags = cap_flags;
	ini.key.bit_stream = key;

	cipher.in_buf = (uint8_t *)ptext;
	cipher.in_len = ptext_len;
	cipher.out_buf_max = out_buf_max;
	cipher.out_buf = out_buf;

	ret = cipher_begin_session(dev, &ini, algo, CRYPTO_CIPHER_MODE_ECB,
				   CRYPTO_CIPHER_OP_ENCRYPT);
	if (ret)
		return -EINVAL;

	ret = cipher_block_op(&ini, &cipher);

	cipher_free_session(dev, &ini);
	return ret;
}

static int des_decrypt(const struct device *dev, enum cipher_algo algo, const uint8_t *key,
		       unsigned short klen, const uint8_t *ctext, unsigned int ctext_len,
		       uint8_t *out_buf, size_t out_buf_max)
{
	int ret = 0;
	struct cipher_ctx ini;
	struct cipher_pkt cipher;

	ini.keylen = klen;
	ini.flags = cap_flags;
	ini.key.bit_stream = key;

	cipher.in_buf = (uint8_t *)ctext;
	cipher.in_len = ctext_len;
	cipher.out_buf_max = out_buf_max;
	cipher.out_buf = out_buf;

	ret = cipher_begin_session(dev, &ini, algo, CRYPTO_CIPHER_MODE_ECB,
				   CRYPTO_CIPHER_OP_DECRYPT);
	if (ret)
		return -EINVAL;

	ret = cipher_block_op(&ini, &cipher);

	cipher_free_session(dev, &ini);
	return ret;
}
#endif /* CRYPTO_TEST_HARDENING */

static int aes_encrypt(const struct device *dev, uint8_t mode, int *vault_idx, const uint8_t *key,
		       unsigned short klen, const uint8_t *iv, const uint8_t *ptext,
		       unsigned int ptext_len, uint8_t *out_buf, size_t out_buf_max)
{
	int ret = 0;
	struct cipher_ctx ini;
	struct cipher_pkt cipher;

	ini.keylen = klen;
	if (!vault_idx) {
		ini.flags = cap_flags;
		ini.key.bit_stream = key;
	} else {
		ini.flags = CAP_OPAQUE_KEY_HNDL | CAP_SYNC_OPS | CAP_SEPARATE_IO_BUFS;
		ini.key.handle = vault_idx;
	}

	cipher.in_buf = (uint8_t *)ptext;
	cipher.in_len = ptext_len;
	cipher.out_buf_max = out_buf_max;
	cipher.out_buf = out_buf;

	/* Init crypto session */
	ret = cipher_begin_session(dev, &ini, CRYPTO_CIPHER_ALGO_AES, mode,
				   CRYPTO_CIPHER_OP_ENCRYPT);
	if (ret)
		return -EINVAL;

	/* Do crypto operation */
	if (mode == CRYPTO_CIPHER_MODE_ECB)
		ret = cipher_block_op(&ini, &cipher);
	else if (mode == CRYPTO_CIPHER_MODE_CBC)
		ret = cipher_cbc_op(&ini, &cipher, (uint8_t *)iv);
	else if (mode == CRYPTO_CIPHER_MODE_CTR)
		ret = cipher_ctr_op(&ini, &cipher, (uint8_t *)iv);
	else
		ret = -EINVAL;

	cipher_free_session(dev, &ini);
	return ret;
}

static int aes_decrypt(const struct device *dev, uint8_t mode, int *vault_idx, const uint8_t *key,
		       unsigned short klen, const uint8_t *iv, const uint8_t *ctext,
		       unsigned int ctext_len, uint8_t *out_buf, size_t out_buf_max)
{
	int ret = 0;
	struct cipher_ctx ini;
	struct cipher_pkt cipher;

	ini.keylen = klen;
	if (!vault_idx) {
		ini.flags = cap_flags;
		ini.key.bit_stream = key;
	} else {
		ini.flags = CAP_OPAQUE_KEY_HNDL | CAP_SYNC_OPS | CAP_SEPARATE_IO_BUFS;
		ini.key.handle = vault_idx;
	}

	cipher.in_buf = (uint8_t *)ctext;
	cipher.in_len = ctext_len;
	cipher.out_buf_max = out_buf_max;
	cipher.out_buf = out_buf;

	/* Init crypto session */
	ret = cipher_begin_session(dev, &ini, CRYPTO_CIPHER_ALGO_AES, mode,
				   CRYPTO_CIPHER_OP_DECRYPT);
	if (ret)
		return -EINVAL;

	/* Do crypto operation */
	if (mode == CRYPTO_CIPHER_MODE_ECB)
		ret = cipher_block_op(&ini, &cipher);
	else if (mode == CRYPTO_CIPHER_MODE_CBC)
		ret = cipher_cbc_op(&ini, &cipher, (uint8_t *)iv);
	else if (mode == CRYPTO_CIPHER_MODE_CTR)
		ret = cipher_ctr_op(&ini, &cipher, (uint8_t *)iv);
	else
		ret = -EINVAL;

	cipher_free_session(dev, &ini);
	return ret;
}

#if CRYPTO_TEST_HARDENING
static void des_ecb_test(const struct device *dev)
{
	uint8_t cbuf[24];
	uint8_t pbuf[24];
	int i;
	int rc0 = 0;
	int rc1 = 0;

	for (i = 0; i < ARRAY_SIZE(des_ecb_tv); i++) {
		rc0 = des_encrypt(dev, CRYPTO_CIPHER_ALGO_DES, (uint8_t *)des_ecb_tv[i].key,
				  des_ecb_tv[i].klen, (uint8_t *)des_ecb_tv[i].ptext,
				  des_ecb_tv[i].len, cbuf, sizeof(cbuf));
		if (!rc0)
			rc0 = cipher_compare(des_ecb_tv[i].ctext, cbuf, des_ecb_tv[i].len);
		LOG_INF("DES ECB encrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;

		rc0 = des_decrypt(dev, CRYPTO_CIPHER_ALGO_DES, (uint8_t *)des_ecb_tv[i].key,
				  des_ecb_tv[i].klen, (uint8_t *)des_ecb_tv[i].ctext,
				  des_ecb_tv[i].len, pbuf, sizeof(pbuf));
		if (!rc0)
			rc0 = cipher_compare(des_ecb_tv[i].ptext, pbuf, des_ecb_tv[i].len);
		LOG_INF("DES ECB decrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;
	}

	for (i = 0; i < ARRAY_SIZE(tdes_ecb_tv); i++) {
		rc0 = des_encrypt(dev, CRYPTO_CIPHER_ALGO_TDES, (uint8_t *)tdes_ecb_tv[i].key,
				  tdes_ecb_tv[i].klen, (uint8_t *)tdes_ecb_tv[i].ptext,
				  tdes_ecb_tv[i].len, cbuf, sizeof(cbuf));
		if (!rc0)
			rc0 = cipher_compare(tdes_ecb_tv[i].ctext, cbuf, tdes_ecb_tv[i].len);
		LOG_INF("TDES ECB encrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;

		rc0 = des_decrypt(dev, CRYPTO_CIPHER_ALGO_TDES, (uint8_t *)tdes_ecb_tv[i].key,
				  tdes_ecb_tv[i].klen, (uint8_t *)tdes_ecb_tv[i].ctext,
				  tdes_ecb_tv[i].len, pbuf, sizeof(pbuf));
		if (!rc0)
			rc0 = cipher_compare(tdes_ecb_tv[i].ptext, pbuf, tdes_ecb_tv[i].len);
		LOG_INF("TDES ECB decrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;
	}

	if (!rc1)
		LOG_INF("DES/TDES ECB test pass");
	else
		LOG_ERR("DES/TDES ECB test fail");
}
#endif /* CRYPTO_TEST_HARDENING */

#if CRYPTO_TEST_HARDENING
static void aes_ecb_test(const struct device *dev)
{
	uint8_t cbuf[64];
	uint8_t pbuf[64];
	int i;
	int rc0 = 0;
	int rc1 = 0;

	for (i = 0; i < ARRAY_SIZE(aes128ecb_tv); i++) {
		rc0 = aes_encrypt(dev, CRYPTO_CIPHER_MODE_ECB, NULL, (uint8_t *)aes128ecb_tv[i].key,
				  aes128ecb_tv[i].klen, NULL, (uint8_t *)aes128ecb_tv[i].ptext,
				  aes128ecb_tv[i].len, cbuf, sizeof(cbuf));
		if (!rc0)
			rc0 = cipher_compare(aes128ecb_tv[i].ctext, cbuf, aes128ecb_tv[i].len);
		LOG_INF("AES 128 ECB encrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;

		rc0 = aes_decrypt(dev, CRYPTO_CIPHER_MODE_ECB, NULL, (uint8_t *)aes128ecb_tv[i].key,
				  aes128ecb_tv[i].klen, NULL, (uint8_t *)aes128ecb_tv[i].ctext,
				  aes128ecb_tv[i].len, pbuf, sizeof(pbuf));
		if (!rc0)
			rc0 = cipher_compare(aes128ecb_tv[i].ptext, pbuf, aes128ecb_tv[i].len);
		LOG_INF("AES 128 ECB decrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;
	}

	for (i = 0; i < ARRAY_SIZE(aes192ecb_tv); i++) {
		rc0 = aes_encrypt(dev, CRYPTO_CIPHER_MODE_ECB, NULL, (uint8_t *)aes192ecb_tv[i].key,
				  aes192ecb_tv[i].klen, NULL, (uint8_t *)aes192ecb_tv[i].ptext,
				  aes192ecb_tv[i].len, cbuf, sizeof(cbuf));
		if (!rc0)
			rc0 = cipher_compare(aes192ecb_tv[i].ctext, cbuf, aes192ecb_tv[i].len);
		LOG_INF("AES 192 ECB encrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;

		rc0 = aes_decrypt(dev, CRYPTO_CIPHER_MODE_ECB, NULL, (uint8_t *)aes192ecb_tv[i].key,
				  aes192ecb_tv[i].klen, NULL, (uint8_t *)aes192ecb_tv[i].ctext,
				  aes192ecb_tv[i].len, pbuf, sizeof(pbuf));
		if (!rc0)
			rc0 = cipher_compare(aes192ecb_tv[i].ptext, pbuf, aes192ecb_tv[i].len);
		LOG_INF("AES 192 ECB decrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;
	}

	for (i = 0; i < ARRAY_SIZE(aes256ecb_tv); i++) {
		rc0 = aes_encrypt(dev, CRYPTO_CIPHER_MODE_ECB, NULL, (uint8_t *)aes256ecb_tv[i].key,
				  aes256ecb_tv[i].klen, NULL, (uint8_t *)aes256ecb_tv[i].ptext,
				  aes256ecb_tv[i].len, cbuf, sizeof(cbuf));
		if (!rc0)
			rc0 = cipher_compare(aes256ecb_tv[i].ctext, cbuf, aes256ecb_tv[i].len);
		LOG_INF("AES 256 ECB encrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;

		rc0 = aes_decrypt(dev, CRYPTO_CIPHER_MODE_ECB, NULL, (uint8_t *)aes256ecb_tv[i].key,
				  aes256ecb_tv[i].klen, NULL, (uint8_t *)aes256ecb_tv[i].ctext,
				  aes256ecb_tv[i].len, pbuf, sizeof(pbuf));
		if (!rc0)
			rc0 = cipher_compare(aes256ecb_tv[i].ptext, pbuf, aes256ecb_tv[i].len);
		LOG_INF("AES 256 ECB decrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;
	}

	if (!rc1)
		LOG_INF("AES ECB test pass");
	else
		LOG_ERR("AES ECB test fail");
}

static void aes_ecb_vault_test(const struct device *dev, int vault_key)
{
	uint8_t cbuf[64];
	uint8_t pbuf[64];
	int rc0 = 0;
	int rc1 = 0;

	rc0 = aes_encrypt(dev, CRYPTO_CIPHER_MODE_ECB, &vault_key, (uint8_t *)aes128ecb_tv[0].key,
			  aes128ecb_tv[0].klen, NULL, (uint8_t *)aes128ecb_tv[0].ptext,
			  aes128ecb_tv[0].len, cbuf, sizeof(cbuf));
	if (!rc0) {
		rc0 = aes_decrypt(dev, CRYPTO_CIPHER_MODE_ECB, &vault_key,
				  (uint8_t *)aes128ecb_tv[0].key, aes128ecb_tv[0].klen, NULL, cbuf,
				  aes128ecb_tv[0].len, pbuf, sizeof(pbuf));
		if (!rc0)
			rc0 = cipher_compare(aes128ecb_tv[0].ptext, pbuf, aes128ecb_tv[0].len);
	}
	LOG_INF("AES 128 ECB vault decrypt test: %s", !rc0 ? "pass" : "fail");
	rc1 |= rc0;

	rc0 = aes_encrypt(dev, CRYPTO_CIPHER_MODE_ECB, &vault_key, (uint8_t *)aes192ecb_tv[0].key,
			  aes192ecb_tv[0].klen, NULL, (uint8_t *)aes192ecb_tv[0].ptext,
			  aes192ecb_tv[0].len, cbuf, sizeof(cbuf));
	if (!rc0) {
		rc0 = aes_decrypt(dev, CRYPTO_CIPHER_MODE_ECB, &vault_key,
				  (uint8_t *)aes192ecb_tv[0].key, aes192ecb_tv[0].klen, NULL, cbuf,
				  aes192ecb_tv[0].len, pbuf, sizeof(pbuf));
		if (!rc0)
			rc0 = cipher_compare(aes192ecb_tv[0].ptext, pbuf, aes192ecb_tv[0].len);
	}
	LOG_INF("AES 192 ECB vault decrypt test: %s", !rc0 ? "pass" : "fail");
	rc1 |= rc0;

	rc0 = aes_encrypt(dev, CRYPTO_CIPHER_MODE_ECB, &vault_key, (uint8_t *)aes256ecb_tv[0].key,
			  aes256ecb_tv[0].klen, NULL, (uint8_t *)aes256ecb_tv[0].ptext,
			  aes256ecb_tv[0].len, cbuf, sizeof(cbuf));
	if (!rc0) {
		rc0 = aes_decrypt(dev, CRYPTO_CIPHER_MODE_ECB, &vault_key,
				  (uint8_t *)aes256ecb_tv[0].key, aes256ecb_tv[0].klen, NULL, cbuf,
				  aes256ecb_tv[0].len, pbuf, sizeof(pbuf));
		if (!rc0)
			rc0 = cipher_compare(aes256ecb_tv[0].ptext, pbuf, aes256ecb_tv[0].len);
	}
	LOG_INF("AES 256 ECB vault decrypt test: %s", !rc0 ? "pass" : "fail");
	rc1 |= rc0;

	if (!rc1)
		LOG_INF("AES ECB vault test pass");
	else
		LOG_ERR("AES ECB vault test fail");
}
#endif /* CRYPTO_TEST_HARDENING */

#if CRYPTO_TEST_HARDENING
static void aes_ctr_test(const struct device *dev)
{
	uint8_t cbuf[32];
	uint8_t pbuf[16];
	int i;
	int rc0 = 0;
	int rc1 = 0;

	for (i = 0; i < ARRAY_SIZE(aes128ctr_tv); i++) {
		rc0 = aes_encrypt(dev, CRYPTO_CIPHER_MODE_CTR, NULL, (uint8_t *)aes128ctr_tv[i].key,
				  aes128ctr_tv[i].klen, (uint8_t *)aes128ctr_tv[i].iv,
				  (uint8_t *)aes128ctr_tv[i].ptext, aes128ctr_tv[i].len, cbuf,
				  sizeof(cbuf));
		if (!rc0)
			rc0 = cipher_compare(aes128ctr_tv[i].ctext, cbuf, aes128ctr_tv[i].len + 16);
		LOG_INF("AES 128 CTR encrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;

		rc0 = aes_decrypt(dev, CRYPTO_CIPHER_MODE_CTR, NULL, (uint8_t *)aes128ctr_tv[i].key,
				  aes128ctr_tv[i].klen, (uint8_t *)aes128ctr_tv[i].iv,
				  (uint8_t *)aes128ctr_tv[i].ctext, aes128ctr_tv[i].len + 16, pbuf,
				  sizeof(pbuf));
		if (!rc0)
			rc0 = cipher_compare(aes128ctr_tv[i].ptext, pbuf, aes128ctr_tv[i].len);
		LOG_INF("AES 128 CTR decrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;
	}

	for (i = 0; i < ARRAY_SIZE(aes192ctr_tv); i++) {
		rc0 = aes_encrypt(dev, CRYPTO_CIPHER_MODE_CTR, NULL, (uint8_t *)aes192ctr_tv[i].key,
				  aes192ctr_tv[i].klen, (uint8_t *)aes192ctr_tv[i].iv,
				  (uint8_t *)aes192ctr_tv[i].ptext, aes192ctr_tv[i].len, cbuf,
				  sizeof(cbuf));
		if (!rc0)
			rc0 = cipher_compare(aes192ctr_tv[i].ctext, cbuf, aes192ctr_tv[i].len + 16);
		LOG_INF("AES 192 CTR encrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;

		rc0 = aes_decrypt(dev, CRYPTO_CIPHER_MODE_CTR, NULL, (uint8_t *)aes192ctr_tv[i].key,
				  aes192ctr_tv[i].klen, (uint8_t *)aes192ctr_tv[i].iv,
				  (uint8_t *)aes192ctr_tv[i].ctext, aes192ctr_tv[i].len + 16, pbuf,
				  sizeof(pbuf));
		if (!rc0)
			rc0 = cipher_compare(aes192ctr_tv[i].ptext, pbuf, aes192ctr_tv[i].len);
		LOG_INF("AES 192 CTR decrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;
	}

	for (i = 0; i < ARRAY_SIZE(aes256ctr_tv); i++) {
		rc0 = aes_encrypt(dev, CRYPTO_CIPHER_MODE_CTR, NULL, (uint8_t *)aes256ctr_tv[i].key,
				  aes256ctr_tv[i].klen, (uint8_t *)aes256ctr_tv[i].iv,
				  (uint8_t *)aes256ctr_tv[i].ptext, aes256ctr_tv[i].len, cbuf,
				  sizeof(cbuf));
		if (!rc0)
			rc0 = cipher_compare(aes256ctr_tv[i].ctext, cbuf, aes256ctr_tv[i].len + 16);
		LOG_INF("AES 256 CTR encrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;

		rc0 = aes_decrypt(dev, CRYPTO_CIPHER_MODE_CTR, NULL, (uint8_t *)aes256ctr_tv[i].key,
				  aes256ctr_tv[i].klen, (uint8_t *)aes256ctr_tv[i].iv,
				  (uint8_t *)aes256ctr_tv[i].ctext, aes256ctr_tv[i].len + 16, pbuf,
				  sizeof(pbuf));
		if (!rc0)
			rc0 = cipher_compare(aes256ctr_tv[i].ptext, pbuf, aes256ctr_tv[i].len);
		LOG_INF("AES 256 CTR decrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;
	}

	if (!rc1)
		LOG_INF("AES CTR test pass");
	else
		LOG_ERR("AES CTR test fail");
}

static void aes_ctr_vault_test(const struct device *dev, int vault_key)
{
	uint8_t cbuf[32];
	uint8_t pbuf[16];
	int rc0 = 0;
	int rc1 = 0;

	rc0 = aes_encrypt(dev, CRYPTO_CIPHER_MODE_CTR, &vault_key, (uint8_t *)aes128ctr_tv[0].key,
			  aes128ctr_tv[0].klen, (uint8_t *)aes128ctr_tv[0].iv,
			  (uint8_t *)aes128ctr_tv[0].ptext, aes128ctr_tv[0].len, cbuf,
			  sizeof(cbuf));
	if (!rc0) {
		rc0 = aes_decrypt(dev, CRYPTO_CIPHER_MODE_CTR, &vault_key,
				  (uint8_t *)aes128ctr_tv[0].key, aes128ctr_tv[0].klen,
				  (uint8_t *)aes128ctr_tv[0].iv, cbuf, aes128ctr_tv[0].len + 16,
				  pbuf, sizeof(pbuf));
		if (!rc0)
			rc0 = cipher_compare(aes128ctr_tv[0].ptext, pbuf, aes128ctr_tv[0].len);
	}
	LOG_INF("AES 128 CTR vault decrypt test: %s", !rc0 ? "pass" : "fail");
	rc1 |= rc0;

	rc0 = aes_encrypt(dev, CRYPTO_CIPHER_MODE_CTR, &vault_key, (uint8_t *)aes192ctr_tv[0].key,
			  aes192ctr_tv[0].klen, (uint8_t *)aes192ctr_tv[0].iv,
			  (uint8_t *)aes192ctr_tv[0].ptext, aes192ctr_tv[0].len, cbuf,
			  sizeof(cbuf));
	if (!rc0) {
		rc0 = aes_decrypt(dev, CRYPTO_CIPHER_MODE_CTR, &vault_key,
				  (uint8_t *)aes192ctr_tv[0].key, aes192ctr_tv[0].klen,
				  (uint8_t *)aes192ctr_tv[0].iv, cbuf, aes192ctr_tv[0].len + 16,
				  pbuf, sizeof(pbuf));
		if (!rc0)
			rc0 = cipher_compare(aes192ctr_tv[0].ptext, pbuf, aes192ctr_tv[0].len);
	}
	LOG_INF("AES 192 CTR vault decrypt test: %s", !rc0 ? "pass" : "fail");
	rc1 |= rc0;

	rc0 = aes_encrypt(dev, CRYPTO_CIPHER_MODE_CTR, &vault_key, (uint8_t *)aes256ctr_tv[0].key,
			  aes256ctr_tv[0].klen, (uint8_t *)aes256ctr_tv[0].iv,
			  (uint8_t *)aes256ctr_tv[0].ptext, aes256ctr_tv[0].len, cbuf,
			  sizeof(cbuf));
	if (!rc0) {
		rc0 = aes_decrypt(dev, CRYPTO_CIPHER_MODE_CTR, &vault_key,
				  (uint8_t *)aes256ctr_tv[0].key, aes256ctr_tv[0].klen,
				  (uint8_t *)aes256ctr_tv[0].iv, cbuf, aes256ctr_tv[0].len + 16,
				  pbuf, sizeof(pbuf));
		if (!rc0)
			rc0 = cipher_compare(aes256ctr_tv[0].ptext, pbuf, aes256ctr_tv[0].len);
	}
	LOG_INF("AES 256 CTR vault decrypt test: %s", !rc0 ? "pass" : "fail");
	rc1 |= rc0;

	if (!rc1)
		LOG_INF("AES CTR vault test pass");
	else
		LOG_ERR("AES CTR vault test fail");
}
#endif /* CRYPTO_TEST_HARDENING */

static void aes_cbc_test(const struct device *dev)
{
	uint8_t cbuf[80];
	uint8_t pbuf[64];
	int i;
	int rc0 = 0;
	int rc1 = 0;

	for (i = 0; i < ARRAY_SIZE(aes128cbc_tv); i++) {
		rc0 = aes_encrypt(dev, CRYPTO_CIPHER_MODE_CBC, NULL, (uint8_t *)aes128cbc_tv[i].key,
				  aes128cbc_tv[i].klen, (uint8_t *)aes128cbc_tv[i].iv,
				  (uint8_t *)aes128cbc_tv[i].ptext, aes128cbc_tv[i].len, cbuf,
				  sizeof(cbuf));
		if (!rc0)
			rc0 = cipher_compare(aes128cbc_tv[i].ctext, cbuf, aes128cbc_tv[i].len + 16);
		LOG_INF("AES 128 CBC encrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;

		rc0 = aes_decrypt(dev, CRYPTO_CIPHER_MODE_CBC, NULL, (uint8_t *)aes128cbc_tv[i].key,
				  aes128cbc_tv[i].klen, (uint8_t *)aes128cbc_tv[i].iv,
				  (uint8_t *)aes128cbc_tv[i].ctext, aes128cbc_tv[i].len + 16, pbuf,
				  sizeof(pbuf));
		if (!rc0)
			rc0 = cipher_compare(aes128cbc_tv[i].ptext, pbuf, aes128cbc_tv[i].len);
		LOG_INF("AES 128 CBC decrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;
	}

	for (i = 0; i < ARRAY_SIZE(aes192cbc_tv); i++) {
		rc0 = aes_encrypt(dev, CRYPTO_CIPHER_MODE_CBC, NULL, (uint8_t *)aes192cbc_tv[i].key,
				  aes192cbc_tv[i].klen, (uint8_t *)aes192cbc_tv[i].iv,
				  (uint8_t *)aes192cbc_tv[i].ptext, aes192cbc_tv[i].len, cbuf,
				  sizeof(cbuf));
		if (!rc0)
			rc0 = cipher_compare(aes192cbc_tv[i].ctext, cbuf, aes192cbc_tv[i].len + 16);
		LOG_INF("AES 192 CBC encrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;

		rc0 = aes_decrypt(dev, CRYPTO_CIPHER_MODE_CBC, NULL, (uint8_t *)aes192cbc_tv[i].key,
				  aes192cbc_tv[i].klen, (uint8_t *)aes192cbc_tv[i].iv,
				  (uint8_t *)aes192cbc_tv[i].ctext, aes192cbc_tv[i].len + 16, pbuf,
				  sizeof(pbuf));
		if (!rc0)
			rc0 = cipher_compare(aes192cbc_tv[i].ptext, pbuf, aes192cbc_tv[i].len);
		LOG_INF("AES 192 CBC decrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;
	}

	for (i = 0; i < ARRAY_SIZE(aes256cbc_tv); i++) {
		rc0 = aes_encrypt(dev, CRYPTO_CIPHER_MODE_CBC, NULL, (uint8_t *)aes256cbc_tv[i].key,
				  aes256cbc_tv[i].klen, (uint8_t *)aes256cbc_tv[i].iv,
				  (uint8_t *)aes256cbc_tv[i].ptext, aes256cbc_tv[i].len, cbuf,
				  sizeof(cbuf));
		if (!rc0)
			rc0 = cipher_compare(aes256cbc_tv[i].ctext, cbuf, aes256cbc_tv[i].len + 16);
		LOG_INF("AES 256 CBC encrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;

		rc0 = aes_decrypt(dev, CRYPTO_CIPHER_MODE_CBC, NULL, (uint8_t *)aes256cbc_tv[i].key,
				  aes256cbc_tv[i].klen, (uint8_t *)aes256cbc_tv[i].iv,
				  (uint8_t *)aes256cbc_tv[i].ctext, aes256cbc_tv[i].len + 16, pbuf,
				  sizeof(pbuf));
		if (!rc0)
			rc0 = cipher_compare(aes256cbc_tv[i].ptext, pbuf, aes256cbc_tv[i].len);
		LOG_INF("AES 256 CBC decrypt test[%d]: %s", i, !rc0 ? "pass" : "fail");
		rc1 |= rc0;
	}

	if (!rc1)
		LOG_INF("AES CBC test pass");
	else
		LOG_ERR("AES CBC test fail");
}

static void aes_cbc_vault_test(const struct device *dev, int vault_key)
{
	uint8_t cbuf[80];
	uint8_t pbuf[64];
	int rc0 = 0;
	int rc1 = 0;

	/* No known-answer ciphertext to compare against for a vault key --
	 * just round-trip it: encrypt, then decrypt the real output and
	 * check the recovered plaintext.
	 */
	rc0 = aes_encrypt(dev, CRYPTO_CIPHER_MODE_CBC, &vault_key, (uint8_t *)aes128cbc_tv[0].key,
			  aes128cbc_tv[0].klen, (uint8_t *)aes128cbc_tv[0].iv,
			  (uint8_t *)aes128cbc_tv[0].ptext, aes128cbc_tv[0].len, cbuf,
			  sizeof(cbuf));
	if (!rc0) {
		rc0 = aes_decrypt(dev, CRYPTO_CIPHER_MODE_CBC, &vault_key,
				  (uint8_t *)aes128cbc_tv[0].key, aes128cbc_tv[0].klen,
				  (uint8_t *)aes128cbc_tv[0].iv, cbuf, aes128cbc_tv[0].len + 16,
				  pbuf, sizeof(pbuf));
		if (!rc0)
			rc0 = cipher_compare(aes128cbc_tv[0].ptext, pbuf, aes128cbc_tv[0].len);
	}
	LOG_INF("AES 128 CBC vault decrypt test: %s", !rc0 ? "pass" : "fail");
	rc1 |= rc0;

	rc0 = aes_encrypt(dev, CRYPTO_CIPHER_MODE_CBC, &vault_key, (uint8_t *)aes192cbc_tv[0].key,
			  aes192cbc_tv[0].klen, (uint8_t *)aes192cbc_tv[0].iv,
			  (uint8_t *)aes192cbc_tv[0].ptext, aes192cbc_tv[0].len, cbuf,
			  sizeof(cbuf));
	if (!rc0) {
		rc0 = aes_decrypt(dev, CRYPTO_CIPHER_MODE_CBC, &vault_key,
				  (uint8_t *)aes192cbc_tv[0].key, aes192cbc_tv[0].klen,
				  (uint8_t *)aes192cbc_tv[0].iv, cbuf, aes192cbc_tv[0].len + 16,
				  pbuf, sizeof(pbuf));
		if (!rc0)
			rc0 = cipher_compare(aes192cbc_tv[0].ptext, pbuf, aes192cbc_tv[0].len);
	}
	LOG_INF("AES 192 CBC vault decrypt test: %s", !rc0 ? "pass" : "fail");
	rc1 |= rc0;

	rc0 = aes_encrypt(dev, CRYPTO_CIPHER_MODE_CBC, &vault_key, (uint8_t *)aes256cbc_tv[0].key,
			  aes256cbc_tv[0].klen, (uint8_t *)aes256cbc_tv[0].iv,
			  (uint8_t *)aes256cbc_tv[0].ptext, aes256cbc_tv[0].len, cbuf,
			  sizeof(cbuf));
	if (!rc0) {
		rc0 = aes_decrypt(dev, CRYPTO_CIPHER_MODE_CBC, &vault_key,
				  (uint8_t *)aes256cbc_tv[0].key, aes256cbc_tv[0].klen,
				  (uint8_t *)aes256cbc_tv[0].iv, cbuf, aes256cbc_tv[0].len + 16,
				  pbuf, sizeof(pbuf));
		if (!rc0)
			rc0 = cipher_compare(aes256cbc_tv[0].ptext, pbuf, aes256cbc_tv[0].len);
	}
	LOG_INF("AES 256 CBC vault decrypt test: %s", !rc0 ? "pass" : "fail");
	rc1 |= rc0;

	if (!rc1)
		LOG_INF("AES CBC vault test pass");
	else
		LOG_ERR("AES CBC vault test fail");
}

#if CRYPTO_TEST_HARDENING
/* Same shape as aes_test() -- dispatch by mode -- but the driver only
 * wires up ECB for DES/TDES so that's the only case here for now.
 */
static void des_test(const struct device *dev, enum cipher_mode mode)
{
	switch (mode) {
	case CRYPTO_CIPHER_MODE_ECB:
		des_ecb_test(dev);
		break;
	default:
		LOG_ERR("Incompatible mode");
	}
}
#endif /* CRYPTO_TEST_HARDENING */

static void aes_test(const struct device *dev, enum cipher_mode mode)
{
	switch (mode) {
#if CRYPTO_TEST_HARDENING
	case CRYPTO_CIPHER_MODE_ECB:
		aes_ecb_test(dev);
		break;
	case CRYPTO_CIPHER_MODE_CTR:
		aes_ctr_test(dev);
		break;
#endif
	case CRYPTO_CIPHER_MODE_CBC:
		aes_cbc_test(dev);
		break;
	default:
		LOG_ERR("Incompatible mode");
	}
}

static void aes_vault_test(const struct device *dev, enum cipher_mode mode, int vault_key)
{
	switch (mode) {
#if CRYPTO_TEST_HARDENING
	case CRYPTO_CIPHER_MODE_ECB:
		aes_ecb_vault_test(dev, vault_key);
		break;
	case CRYPTO_CIPHER_MODE_CTR:
		aes_ctr_vault_test(dev, vault_key);
		break;
#endif
	case CRYPTO_CIPHER_MODE_CBC:
		aes_cbc_vault_test(dev, vault_key);
		break;
	default:
		LOG_ERR("Incompatible mode");
	}
}

static void _crypto_test(const struct shell *shell, enum cipher_algo algo,
			 enum cipher_mode mode, int vault)
{
	const struct device *dev = device_get_binding(CRYPTO_DRV_NAME);

	if (validate_hw_compatibility(dev)) {
		LOG_ERR("Incompatible h/w");
		return;
	}

	switch (algo) {
	case CRYPTO_CIPHER_ALGO_AES:
		if (!vault)
			aes_test(dev, mode);
		else
			aes_vault_test(dev, mode, vault);
		break;
#if CRYPTO_TEST_HARDENING
	case CRYPTO_CIPHER_ALGO_DES:
	case CRYPTO_CIPHER_ALGO_TDES:
		des_test(dev, mode);
		break;
#endif /* CRYPTO_TEST_HARDENING */
	default:
		LOG_ERR("Incompatible algo");
	}
}

#if CRYPTO_TEST_HARDENING
static void des_ecb(const struct shell *shell, size_t argc, char **argv)
{
	shell_print(shell, "des_ecb");
	_crypto_test(shell, CRYPTO_CIPHER_ALGO_DES, CRYPTO_CIPHER_MODE_ECB, 0);
}

static void aes_ecb(const struct shell *shell, size_t argc, char **argv)
{
	shell_print(shell, "aes_ecb");
	_crypto_test(shell, CRYPTO_CIPHER_ALGO_AES, CRYPTO_CIPHER_MODE_ECB, 0);
}

static void aes_ecb_vault(const struct shell *shell, size_t argc, char **argv)
{
	shell_print(shell, "aes ecb vault key 1");
	_crypto_test(shell, CRYPTO_CIPHER_ALGO_AES, CRYPTO_CIPHER_MODE_ECB, 1);

	shell_print(shell, "aes ecb vault key 2");
	_crypto_test(shell, CRYPTO_CIPHER_ALGO_AES, CRYPTO_CIPHER_MODE_ECB, 2);
}

static void aes_ctr(const struct shell *shell, size_t argc, char **argv)
{
	shell_print(shell, "aes_ctr");
	_crypto_test(shell, CRYPTO_CIPHER_ALGO_AES, CRYPTO_CIPHER_MODE_CTR, 0);
}

static void aes_ctr_vault(const struct shell *shell, size_t argc, char **argv)
{
	shell_print(shell, "aes ctr vault key 1");
	_crypto_test(shell, CRYPTO_CIPHER_ALGO_AES, CRYPTO_CIPHER_MODE_CTR, 1);

	shell_print(shell, "aes ctr vault key 2");
	_crypto_test(shell, CRYPTO_CIPHER_ALGO_AES, CRYPTO_CIPHER_MODE_CTR, 2);
}
#endif /* CRYPTO_TEST_HARDENING */

static void aes_cbc(const struct shell *shell, size_t argc, char **argv)
{
	shell_print(shell, "aes_cbc");
	_crypto_test(shell, CRYPTO_CIPHER_ALGO_AES, CRYPTO_CIPHER_MODE_CBC, 0);
}

static void aes_cbc_vault(const struct shell *shell, size_t argc, char **argv)
{
	shell_print(shell, "aes cbc vault key 1");
	_crypto_test(shell, CRYPTO_CIPHER_ALGO_AES, CRYPTO_CIPHER_MODE_CBC, 1);

	shell_print(shell, "aes cbc vault key 2");
	_crypto_test(shell, CRYPTO_CIPHER_ALGO_AES, CRYPTO_CIPHER_MODE_CBC, 2);

	shell_print(shell, "aes cbc vault key 3");
	_crypto_test(shell, CRYPTO_CIPHER_ALGO_AES, CRYPTO_CIPHER_MODE_CBC, 3);

	shell_print(shell, "aes cbc vault key 4");
	_crypto_test(shell, CRYPTO_CIPHER_ALGO_AES, CRYPTO_CIPHER_MODE_CBC, 4);
}

SHELL_STATIC_SUBCMD_SET_CREATE(crypto_cmds,
#if CRYPTO_TEST_HARDENING
			       SHELL_CMD_ARG(des_ecb, NULL, "", des_ecb, 1, 0),
			       SHELL_CMD_ARG(aes_ecb, NULL, "", aes_ecb, 1, 0),
			       SHELL_CMD_ARG(aes_ecb_vault, NULL, "", aes_ecb_vault, 1, 0),
			       SHELL_CMD_ARG(aes_ctr, NULL, "", aes_ctr, 1, 0),
			       SHELL_CMD_ARG(aes_ctr_vault, NULL, "", aes_ctr_vault, 1, 0),
#endif
			       SHELL_CMD_ARG(aes_cbc, NULL, "", aes_cbc, 1, 0),
			       SHELL_CMD_ARG(aes_cbc_vault, NULL, "", aes_cbc_vault, 1, 0),
			       SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(crypto, &crypto_cmds, "Crypto shell commands", NULL);
