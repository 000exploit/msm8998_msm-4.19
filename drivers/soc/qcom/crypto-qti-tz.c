// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2020, Linux Foundation. All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 and
 * only version 2 as published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/string.h>
#include <asm/cacheflush.h>
#include <crypto/ice.h>
#include <soc/qcom/scm.h>
#include <soc/qcom/qtee_shmbridge.h>
#include <linux/crypto-qti-common.h>
#include "crypto-qti-platform.h"
#include "crypto-qti-tz.h"

unsigned int storage_type = SDCC_CE;

static bool crypto_qti_legacy_tz(void)
{
	return of_machine_is_compatible("qcom,msm8998");
}

static void crypto_qti_shm_clear(struct qtee_shm *shm)
{
	if (!shm->vaddr)
		return;

	memzero_explicit(shm->vaddr, shm->size);
	dmac_flush_range(shm->vaddr, shm->vaddr + shm->size);
}

static int crypto_qti_program_key_legacy(const struct blk_crypto_key *key,
					 unsigned int slot)
{
	struct scm_desc desc = {0};
	struct qtee_shm shm = {0};
	int i, err, disable_err;

	if (key->is_hw_wrapped || key->size != 64)
		return -EINVAL;

	err = qtee_shmbridge_allocate_shm(key->size, &shm);
	if (err)
		return -ENOMEM;

	memcpy(shm.vaddr, key->raw, key->size);
	for (i = 0; i < key->size / sizeof(u32); i++)
		__cpu_to_be32s((u32 *)shm.vaddr + i);
	dmac_flush_range(shm.vaddr, shm.vaddr + key->size);

	err = qcom_ice_setup_ice_hw("ufs", true);
	if (err) {
		pr_err("%s: ICE enable failed: %d slot %u\n",
		       __func__, err, slot);
		goto out;
	}

	desc.arginfo = TZ_SYSCALL_CREATE_PARAM_ID_5(
		TZ_SYSCALL_PARAM_TYPE_VAL,
		TZ_SYSCALL_PARAM_TYPE_BUF_RW,
		TZ_SYSCALL_PARAM_TYPE_VAL,
		TZ_SYSCALL_PARAM_TYPE_BUF_RW,
		TZ_SYSCALL_PARAM_TYPE_VAL);
	desc.args[0] = slot + 2;
	desc.args[1] = shm.paddr;
	desc.args[2] = 32;
	desc.args[3] = shm.paddr + 32;
	desc.args[4] = 32;

	err = scm_call2_noretry(TZ_SYSCALL_CREATE_SMC_ID(TZ_OWNER_SIP,
			TZ_SVC_ES, 0x2), &desc);
	if (err)
		pr_err("%s: SCM call Error: 0x%x slot %u\n",
		       __func__, err, slot);

	disable_err = qcom_ice_setup_ice_hw("ufs", false);
	if (disable_err) {
		pr_err("%s: ICE disable failed: %d slot %u\n",
		       __func__, disable_err, slot);
		if (!err)
			err = disable_err;
	}

out:
	crypto_qti_shm_clear(&shm);
	qtee_shmbridge_free_shm(&shm);
	return err;
}

int crypto_qti_program_key(struct crypto_vops_qti_entry *ice_entry,
			   const struct blk_crypto_key *key,
			   unsigned int slot, unsigned int data_unit_mask,
			   int capid)
{
	int err = 0;
	uint32_t smc_id = 0;
	char *tzbuf = NULL;
	struct qtee_shm shm;
	struct scm_desc desc = {0};
	int i;
	union {
		u8 bytes[BLK_CRYPTO_MAX_WRAPPED_KEY_SIZE];
		u32 words[BLK_CRYPTO_MAX_WRAPPED_KEY_SIZE / sizeof(u32)];
	} key_new = {0};

	if (crypto_qti_legacy_tz())
		return crypto_qti_program_key_legacy(key, slot);

	err = qtee_shmbridge_allocate_shm(key->size, &shm);
	if (err)
		return -ENOMEM;

	tzbuf = shm.vaddr;

	memcpy(key_new.bytes, key->raw, key->size);
	if (!key->is_hw_wrapped) {
		for (i = 0; i < ARRAY_SIZE(key_new.words); i++)
			__cpu_to_be32s(&key_new.words[i]);
	}

	memcpy(tzbuf, key_new.bytes, key->size);
	memzero_explicit(&key_new, sizeof(key_new));
	dmac_flush_range(tzbuf, tzbuf + key->size);

	smc_id = TZ_ES_CONFIG_SET_ICE_KEY_CE_TYPE_ID;
	desc.arginfo = TZ_ES_CONFIG_SET_ICE_KEY_CE_TYPE_PARAM_ID;
	desc.args[0] = slot;
	desc.args[1] = shm.paddr;
	desc.args[2] = key->size;
	desc.args[3] = ICE_CIPHER_MODE_XTS_256;
	desc.args[4] = data_unit_mask;
	desc.args[5] = storage_type;


	err = scm_call2_noretry(smc_id, &desc);
	if (err)
		pr_err("%s:SCM call Error: 0x%x slot %d\n",
				__func__, err, slot);

	crypto_qti_shm_clear(&shm);
	qtee_shmbridge_free_shm(&shm);

	return err;
}

int crypto_qti_invalidate_key(
		struct crypto_vops_qti_entry *ice_entry, unsigned int slot)
{
	int err = 0;
	uint32_t smc_id = 0;
	struct scm_desc desc = {0};

	if (crypto_qti_legacy_tz()) {
		int disable_err;

		err = qcom_ice_setup_ice_hw("ufs", true);
		if (err) {
			pr_err("%s: ICE enable failed: %d slot %u\n",
			       __func__, err, slot);
			return err;
		}

		desc.arginfo = TZ_SYSCALL_CREATE_PARAM_ID_1(
			TZ_SYSCALL_PARAM_TYPE_VAL);
		desc.args[0] = slot + 2;
		err = scm_call2_noretry(TZ_SYSCALL_CREATE_SMC_ID(TZ_OWNER_SIP,
				TZ_SVC_ES, 0x3), &desc);
		if (err)
			pr_err("%s: SCM call Error: 0x%x slot %u\n",
			       __func__, err, slot);

		disable_err = qcom_ice_setup_ice_hw("ufs", false);
		if (disable_err) {
			pr_err("%s: ICE disable failed: %d slot %u\n",
			       __func__, disable_err, slot);
			if (!err)
				err = disable_err;
		}
		return err;
	}

	smc_id = TZ_ES_INVALIDATE_ICE_KEY_CE_TYPE_ID;

	desc.arginfo = TZ_ES_INVALIDATE_ICE_KEY_CE_TYPE_PARAM_ID;
	desc.args[0] = slot;
	desc.args[1] = storage_type;

	err = scm_call2_noretry(smc_id, &desc);
	if (err)
		pr_err("%s:SCM call Error: 0x%x\n", __func__, err);
	return err;
}

int crypto_qti_tz_raw_secret(const u8 *wrapped_key,
			     unsigned int wrapped_key_size, u8 *secret,
			     unsigned int secret_size)
{
	int err = 0;
	struct qtee_shm shm_key = {0}, shm_secret = {0};
	uint32_t smc_id = 0;

	struct scm_desc desc = {0};
	char *tzbuf_key;

	err = qtee_shmbridge_allocate_shm(wrapped_key_size, &shm_key);
	if (err)
		return -ENOMEM;

	err = qtee_shmbridge_allocate_shm(secret_size, &shm_secret);
	if (err) {
		crypto_qti_shm_clear(&shm_key);
		qtee_shmbridge_free_shm(&shm_key);
		return -ENOMEM;
	}

	tzbuf_key = shm_key.vaddr;
	memcpy(tzbuf_key, wrapped_key, wrapped_key_size);
	dmac_flush_range(tzbuf_key, tzbuf_key + wrapped_key_size);

	smc_id = TZ_ES_RETRIEVE_RAW_SECRET_CE_TYPE_ID;
	desc.arginfo = TZ_ES_RETRIEVE_RAW_SECRET_CE_TYPE_PARAM_ID;
	desc.args[0] = shm_key.paddr;
	desc.args[1] = wrapped_key_size;
	desc.args[2] = shm_secret.paddr;
	desc.args[3] = secret_size;

	memset(shm_secret.vaddr, 0, secret_size);
	dmac_flush_range(shm_secret.vaddr, shm_secret.vaddr + secret_size);

	err = scm_call2_noretry(smc_id, &desc);
	if (err) {
		pr_err("%s failed to retrieve raw secret: %d\n", __func__, err);
		goto out;
	}

	dmac_inv_range(shm_secret.vaddr, shm_secret.vaddr + secret_size);
	memcpy(secret, shm_secret.vaddr, secret_size);

out:
	crypto_qti_shm_clear(&shm_key);
	crypto_qti_shm_clear(&shm_secret);
	qtee_shmbridge_free_shm(&shm_key);
	qtee_shmbridge_free_shm(&shm_secret);

	return err;
}

static int crypto_qti_storage_type(unsigned int *s_type)
{
	char boot[20] = {'\0'};
	char *match = (char *)strnstr(saved_command_line,
				"androidboot.bootdevice=",
				strlen(saved_command_line));
	if (match) {
		memcpy(boot, (match + strlen("androidboot.bootdevice=")),
			sizeof(boot) - 1);
		if (strnstr(boot, "ufs", strlen(boot)))
			*s_type = UFS_CE;

		return 0;
	}
	return -EINVAL;
}

static int __init crypto_qti_init(void)
{
	return crypto_qti_storage_type(&storage_type);
}

module_init(crypto_qti_init);
