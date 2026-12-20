// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2012-2020, The Linux Foundation. All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 and
 * only version 2 as published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/init.h>
#include <linux/ioctl.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/types.h>
#include <linux/version.h>
#include <linux/io.h>
#include "msm_vidc.h"
#include "msm_vidc_common.h"
#include "msm_vidc_debug.h"
#include "msm_vidc_internal.h"
#include "msm_vidc_res_parse.h"
#include "msm_vidc_resources.h"
#include "venus_boot.h"
#include "vidc_hfi_api.h"

#define BASE_DEVICE_NUMBER 32

struct msm_vidc_drv *vidc_driver;

uint32_t msm_vidc_pwr_collapse_delay = 2000;

static inline struct msm_vidc_inst *get_vidc_inst(struct file *filp, void *fh)
{
	return container_of(filp->private_data,
					struct msm_vidc_inst, event_handler);
}

static int msm_v4l2_open(struct file *filp)
{
	struct video_device *vdev = video_devdata(filp);
	struct msm_video_device *vid_dev =
		container_of(vdev, struct msm_video_device, vdev);
	struct msm_vidc_core *core = video_drvdata(filp);
	struct msm_vidc_inst *vidc_inst;

	trace_msm_v4l2_vidc_open_start("v4l2-vidc open start");
	vidc_inst = msm_vidc_open(core->id, vid_dev->type);
	if (!vidc_inst) {
		dprintk(VIDC_ERR,
		"Failed to create video instance, core: %d, type = %d\n",
		core->id, vid_dev->type);
		return -ENOMEM;
	}
	clear_bit(V4L2_FL_USES_V4L2_FH, &vdev->flags);
	filp->private_data = &(vidc_inst->event_handler);
	trace_msm_v4l2_vidc_open_end("v4l2-vidc open end");
	return 0;
}

static int msm_v4l2_close(struct file *filp)
{
	int rc = 0;
	struct msm_vidc_inst *vidc_inst;

	trace_msm_v4l2_vidc_close_start("v4l2-vidc close start");
	vidc_inst = get_vidc_inst(filp, NULL);
	rc = msm_vidc_release_buffers(vidc_inst,
			V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	if (rc)
		dprintk(VIDC_WARN,
			"Failed in %s for release output buffers\n", __func__);

	rc = msm_vidc_close(vidc_inst);
	trace_msm_v4l2_vidc_close_end("v4l2-vidc close end");
	return rc;
}

static int msm_v4l2_querycap(struct file *filp, void *fh,
			struct v4l2_capability *cap)
{
	struct msm_vidc_inst *vidc_inst = get_vidc_inst(filp, fh);

	return msm_vidc_querycap((void *)vidc_inst, cap);
}

int msm_v4l2_enum_fmt(struct file *file, void *fh,
					struct v4l2_fmtdesc *f)
{
	struct msm_vidc_inst *vidc_inst = get_vidc_inst(file, fh);

	return msm_vidc_enum_fmt((void *)vidc_inst, f);
}

int msm_v4l2_s_fmt(struct file *file, void *fh,
					struct v4l2_format *f)
{
	struct msm_vidc_inst *vidc_inst = get_vidc_inst(file, fh);

	return msm_vidc_s_fmt((void *)vidc_inst, f);
}

int msm_v4l2_g_fmt(struct file *file, void *fh,
					struct v4l2_format *f)
{
	struct msm_vidc_inst *vidc_inst = get_vidc_inst(file, fh);

	return msm_vidc_g_fmt((void *)vidc_inst, f);
}

/*
 * The stock msm8998 vendor OMX libraries use the msm-4.4 private VIDC
 * control IDs.  The msm-4.19 vidc_3x driver renumbered these controls,
 * so translate the old IDs (and the few enum values whose ABI changed)
 * at the V4L2 ioctl boundary.
 */
static const s16 msm_vidc_legacy_ctrl_map[105] = {
	[0 ... 104] = -1,
	[0] = 0,	/* PICTYPE_DEC_MODE */
	[1] = 1,	/* KEEP_ASPECT_RATIO */
	[2] = 160,	/* POST_LOOP_DEBLOCKER_MODE */
	[3] = 161,	/* DIVX_FORMAT */
	[4] = 70,	/* MB_ERROR_MAP_REPORTING */
	[5] = 71,	/* CONTINUE_DATA_TRANSFER */
	[6] = 2,	/* STREAM_FORMAT */
	[7] = 75,	/* OUTPUT_ORDER */
	[8] = 119,	/* FRAME_RATE */
	[9] = 5,	/* IDR_PERIOD */
	[10] = 6,	/* NUM_P_FRAMES */
	[11] = 7,	/* NUM_B_FRAMES */
	[12] = 8,	/* REQUEST_IFRAME */
	[13] = 9,	/* RATE_CONTROL */
	[14] = 10,	/* ROTATION */
	[15] = 11,	/* H264_CABAC_MODEL */
	[16] = 165,	/* INTRA_REFRESH_MODE */
	[17] = 134,	/* AIR_MBS */
	[18] = 135,	/* AIR_REF */
	[19] = 136,	/* CIR_MBS */
	[20] = 74,	/* H263_PROFILE */
	[21] = 159,	/* H263_LEVEL */
	[22] = 14,	/* H264_AU_DELIMITER */
	[23] = 15,	/* SYNC_FRAME_DECODE */
	[24] = 16,	/* SECURE */
	[25] = 17,	/* EXTRADATA */
	[26] = 128,	/* SET_PERF_LEVEL */
	[27] = 138,	/* MULTI_SLICE_GOB */
	[28] = 18,	/* MULTI_SLICE_DELIVERY_MODE */
	[29] = 137,	/* H264_VUI_TIMING_INFO */
	[30] = 72,	/* ALLOC_MODE_INPUT */
	[31] = 31,	/* ALLOC_MODE_OUTPUT */
	[32] = 73,	/* FRAME_ASSEMBLY */
	[33] = 20,	/* VP8_PROFILE_LEVEL */
	[34] = 139,	/* H264_VUI_BITSTREAM_RESTRICT */
	[35] = 21,	/* PRESERVE_TEXT_QUALITY */
	[36] = 140,	/* DEINTERLACE */
	[37] = 141,	/* MPEG4_TIME_RESOLUTION */
	[38] = 22,	/* STREAM_OUTPUT_MODE */
	[39] = 153,	/* SCS_THRESHOLD */
	[40] = 23,	/* MPEG2_LEVEL */
	[41] = 24,	/* MPEG2_PROFILE */
	[42] = 142,	/* REQUEST_SEQ_HEADER */
	[43] = 154,	/* MVC_BUFFER_LAYOUT */
	[44] = 157,	/* VP8_MIN_QP */
	[45] = 158,	/* VP8_MAX_QP */
	[46] = 25,	/* CONCEAL_COLOR */
	[47] = 26,	/* LTRMODE */
	[48] = 27,	/* LTRCOUNT */
	[49] = 28,	/* USELTRFRAME */
	[50] = 29,	/* MARKLTRFRAME */
	[51] = 30,	/* HIER_P_NUM_LAYERS */
	[52] = 143,	/* RATE_CONTROL_TIMESTAMP_MODE */
	[53] = 144,	/* ENABLE_INITIAL_QP */
	[54] = 145,	/* INITIAL_I_FRAME_QP */
	[55] = 146,	/* INITIAL_P_FRAME_QP */
	[56] = 147,	/* INITIAL_B_FRAME_QP */
	[57] = 32,	/* IFRAME_X_RANGE */
	[58] = 33,	/* PFRAME_X_RANGE */
	[59] = 34,	/* BFRAME_X_RANGE */
	[60] = 35,	/* IFRAME_Y_RANGE */
	[61] = 36,	/* PFRAME_Y_RANGE */
	[62] = 37,	/* BFRAME_Y_RANGE */
	[63] = 38,	/* VPX_ERROR_RESILIENCE */
	[64] = 39,	/* BUFFER_SIZE_LIMIT */
	[65] = 40,	/* HEVC_PROFILE */
	[66] = 41,	/* HEVC_TIER_LEVEL */
	[67] = 148,	/* H264_NAL_SVC */
	[68] = 149,	/* PERF_MODE */
	[69] = 42,	/* HIER_B_NUM_LAYERS */
	[70] = 155,	/* SECURE_SCALING_THRESHOLD */
	[71] = 156,	/* NON_SECURE_OUTPUT2 */
	[72] = 43,	/* HYBRID_HIERP_MODE */
	[73] = 44,	/* DPB_COLOR_FORMAT */
	[74] = 150,	/* MBI_STATISTICS_MODE */
	[75] = 45,	/* QBUF_MODE */
	[76] = 46,	/* MAX_HIERP_LAYERS */
	[77] = 47,	/* BASELAYER_ID */
	[78] = 151,	/* CONFIG_QP */
	[79] = 48,	/* VENC_PARAM_SAR_WIDTH */
	[80] = 49,	/* VENC_PARAM_SAR_HEIGHT */
	[81] = 50,	/* VQZIP_SEI */
	[82] = 51,	/* VENC_PARAM_LAYER_BITRATE */
	[83] = 52,	/* PRIORITY */
	[84] = 53,	/* OPERATING_RATE */
	[85] = 54,	/* VENC_BITRATE_TYPE */
	[86] = 152,	/* H264_PIC_ORDER_CNT */
	[87] = 55,	/* VPE_CSC */
	[88] = 56,	/* LOWLATENCY_MODE */
	[89] = 58,	/* BLUR_WIDTH */
	[90] = 59,	/* BLUR_HEIGHT */
	[91] = 96,	/* MIN_QP_PACKED */
	[92] = 97,	/* MAX_QP_PACKED */
	[93] = 76,	/* H264_TRANSFORM_8x8 */
	[94] = 60,	/* COLOR_SPACE */
	[95] = 61,	/* FULL_RANGE */
	[96] = 62,	/* TRANSFER_CHARS */
	[97] = 63,	/* MATRIX_COEFFS */
	[98] = 64,	/* IFRAME_SIZE_TYPE */
	[99] = 99,	/* I_FRAME_QP */
	[100] = 100,	/* P_FRAME_QP */
	[101] = 101,	/* B_FRAME_QP */
	[102] = 14,	/* AU_DELIMITER */
};

static void msm_v4l2_convert_legacy_val(u32 off, s32 *val, bool from_driver)
{
	switch (off) {
	case 16:	/* INTRA_REFRESH_MODE */
		/* old: NONE=0, CYCLIC=1, ADAPTIVE=2, CYCLIC_ADAPTIVE=3,
		 *      RANDOM=4; new: NONE=0, CYCLIC=1, RANDOMMODE=2,
		 *      ADAPTIVE=3, CYCLIC_ADAPTIVE=4
		 */
		if (!from_driver) {
			if (*val == 2)
				*val = 3;
			else if (*val == 3)
				*val = 4;
			else if (*val == 4)
				*val = 2;
		} else {
			if (*val == 3)
				*val = 2;
			else if (*val == 4)
				*val = 3;
			else if (*val == 2)
				*val = 4;
		}
		break;
	case 25:	/* EXTRADATA */
		if (!from_driver) {
			if (*val == 3)		/* VC1_FRAMEDISP */
				*val = 4;
			else if (*val == 4)	/* VC1_SEQDISP */
				*val = 33;
			else if (*val == 23)	/* YUV_STATS */
				*val = 34;
		} else {
			if (*val == 4)
				*val = 3;
			else if (*val == 33)
				*val = 4;
			else if (*val == 34)
				*val = 23;
		}
		break;
	case 41:	/* MPEG2_PROFILE: old HIGH=5, new HIGH=2 */
		if (!from_driver) {
			if (*val == 5)
				*val = 2;
		} else if (*val == 2) {
			*val = 5;
		}
		break;
	}
}

static bool msm_v4l2_is_legacy_ctrl(u32 id)
{
	return id >= V4L2_CID_MPEG_MSM_VIDC_BASE &&
		id < V4L2_CID_MPEG_MSM_VIDC_BASE +
			ARRAY_SIZE(msm_vidc_legacy_ctrl_map);
}

/*
 * Returns 0 on success, -ENOTSUPP for legacy controls the msm-4.19
 * driver does not implement (caller can ignore them), or -EINVAL.
 */
static int msm_v4l2_translate_legacy_ctrl(u32 *id, s32 *val, bool from_driver)
{
	u32 off;
	s16 map;

	if (!msm_v4l2_is_legacy_ctrl(*id))
		return 0;

	off = *id - V4L2_CID_MPEG_MSM_VIDC_BASE;
	map = msm_vidc_legacy_ctrl_map[off];
	if (map < 0)
		return -ENOTSUPP;

	*id = V4L2_CID_MPEG_MSM_VIDC_BASE + map;
	if (val)
		msm_v4l2_convert_legacy_val(off, val, from_driver);
	return 0;
}

int msm_v4l2_s_ctrl(struct file *file, void *fh,
					struct v4l2_control *a)
{
	struct msm_vidc_inst *vidc_inst = get_vidc_inst(file, fh);
	struct v4l2_control ctrl = *a;
	int rc;

	rc = msm_v4l2_translate_legacy_ctrl(&ctrl.id, &ctrl.value, false);
	if (rc == -ENOTSUPP)
		return 0;
	if (rc)
		return rc;
	return msm_vidc_s_ctrl((void *)vidc_inst, &ctrl);
}

int msm_v4l2_g_ctrl(struct file *file, void *fh,
					struct v4l2_control *a)
{
	struct msm_vidc_inst *vidc_inst = get_vidc_inst(file, fh);
	struct v4l2_control ctrl = *a;
	int rc;

	rc = msm_v4l2_translate_legacy_ctrl(&ctrl.id, NULL, true);
	if (rc == -ENOTSUPP)
		return -EINVAL;
	if (rc)
		return rc;
	rc = msm_vidc_g_ctrl((void *)vidc_inst, &ctrl);
	if (!rc) {
		u32 off = a->id - V4L2_CID_MPEG_MSM_VIDC_BASE;

		if (msm_v4l2_is_legacy_ctrl(a->id)) {
			msm_v4l2_convert_legacy_val(off, &ctrl.value, true);
			a->value = ctrl.value;
		} else {
			a->value = ctrl.value;
		}
	}
	return rc;
}

int msm_v4l2_s_ext_ctrl(struct file *file, void *fh,
					struct v4l2_ext_controls *a)
{
	struct msm_vidc_inst *vidc_inst = get_vidc_inst(file, fh);
	struct v4l2_ext_controls ctrl = *a;
	struct v4l2_ext_control *ctrls = a->controls;
	u32 i, n = 0;

	if (a->count > 0) {
		ctrls = kmemdup(a->controls,
			sizeof(*a->controls) * a->count, GFP_KERNEL);
		if (!ctrls)
			return -ENOMEM;
	}
	ctrl.controls = ctrls;
	for (i = 0; i < a->count; i++) {
		int rc = msm_v4l2_translate_legacy_ctrl(&ctrls[i].id,
							&ctrls[i].value, false);

		if (rc == -ENOTSUPP)
			continue;
		if (rc) {
			kfree(ctrls);
			return rc;
		}
		if (n != i)
			ctrls[n] = ctrls[i];
		n++;
	}
	ctrl.count = n;
	if (n)
		i = msm_vidc_s_ext_ctrl((void *)vidc_inst, &ctrl);
	else
		i = 0;
	kfree(ctrls);
	return i;
}

int msm_v4l2_reqbufs(struct file *file, void *fh,
				struct v4l2_requestbuffers *b)
{
	struct msm_vidc_inst *vidc_inst = get_vidc_inst(file, fh);
	int rc = 0;

	if (!b->count)
		rc = msm_vidc_release_buffers(vidc_inst, b->type);
	if (rc)
		dprintk(VIDC_WARN,
			"Failed in %s for release output buffers\n", __func__);
	return msm_vidc_reqbufs((void *)vidc_inst, b);
}

int msm_v4l2_prepare_buf(struct file *file, void *fh,
				struct v4l2_buffer *b)
{
	return msm_vidc_prepare_buf(get_vidc_inst(file, fh), b);
}

int msm_v4l2_qbuf(struct file *file, void *fh,
				struct v4l2_buffer *b)
{
	return msm_vidc_qbuf(get_vidc_inst(file, fh), b);
}

int msm_v4l2_dqbuf(struct file *file, void *fh,
				struct v4l2_buffer *b)
{
	return msm_vidc_dqbuf(get_vidc_inst(file, fh), b);
}

int msm_v4l2_streamon(struct file *file, void *fh,
				enum v4l2_buf_type i)
{
	struct msm_vidc_inst *vidc_inst = get_vidc_inst(file, fh);

	return msm_vidc_streamon((void *)vidc_inst, i);
}

int msm_v4l2_streamoff(struct file *file, void *fh,
				enum v4l2_buf_type i)
{
	struct msm_vidc_inst *vidc_inst = get_vidc_inst(file, fh);

	return msm_vidc_streamoff((void *)vidc_inst, i);
}

static int msm_v4l2_subscribe_event(struct v4l2_fh *fh,
				const struct v4l2_event_subscription *sub)
{
	struct msm_vidc_inst *vidc_inst = container_of(fh,
			struct msm_vidc_inst, event_handler);

	return msm_vidc_subscribe_event((void *)vidc_inst, sub);
}

static int msm_v4l2_unsubscribe_event(struct v4l2_fh *fh,
				const struct v4l2_event_subscription *sub)
{
	struct msm_vidc_inst *vidc_inst = container_of(fh,
			struct msm_vidc_inst, event_handler);

	return msm_vidc_unsubscribe_event((void *)vidc_inst, sub);
}

static int msm_v4l2_decoder_cmd(struct file *file, void *fh,
				struct v4l2_decoder_cmd *dec)
{
	struct msm_vidc_inst *vidc_inst = get_vidc_inst(file, fh);

	return msm_vidc_comm_cmd((void *)vidc_inst, (union msm_v4l2_cmd *)dec);
}

static int msm_v4l2_encoder_cmd(struct file *file, void *fh,
				struct v4l2_encoder_cmd *enc)
{
	struct msm_vidc_inst *vidc_inst = get_vidc_inst(file, fh);

	return msm_vidc_comm_cmd((void *)vidc_inst, (union msm_v4l2_cmd *)enc);
}
static int msm_v4l2_s_parm(struct file *file, void *fh,
			struct v4l2_streamparm *a)
{
	struct msm_vidc_inst *vidc_inst = get_vidc_inst(file, fh);

	return msm_vidc_comm_s_parm(vidc_inst, a);
}
static int msm_v4l2_g_parm(struct file *file, void *fh,
		struct v4l2_streamparm *a)
{
	return 0;
}

static int msm_v4l2_enum_framesizes(struct file *file, void *fh,
				struct v4l2_frmsizeenum *fsize)
{
	struct msm_vidc_inst *vidc_inst = get_vidc_inst(file, fh);

	return msm_vidc_enum_framesizes((void *)vidc_inst, fsize);
}

static const struct v4l2_ioctl_ops msm_v4l2_ioctl_ops = {
	.vidioc_querycap = msm_v4l2_querycap,
	.vidioc_enum_fmt_vid_cap_mplane = msm_v4l2_enum_fmt,
	.vidioc_enum_fmt_vid_out_mplane = msm_v4l2_enum_fmt,
	.vidioc_s_fmt_vid_cap_mplane = msm_v4l2_s_fmt,
	.vidioc_s_fmt_vid_out_mplane = msm_v4l2_s_fmt,
	.vidioc_g_fmt_vid_cap_mplane = msm_v4l2_g_fmt,
	.vidioc_g_fmt_vid_out_mplane = msm_v4l2_g_fmt,
	.vidioc_reqbufs = msm_v4l2_reqbufs,
	.vidioc_prepare_buf = msm_v4l2_prepare_buf,
	.vidioc_qbuf = msm_v4l2_qbuf,
	.vidioc_dqbuf = msm_v4l2_dqbuf,
	.vidioc_streamon = msm_v4l2_streamon,
	.vidioc_streamoff = msm_v4l2_streamoff,
	.vidioc_s_ctrl = msm_v4l2_s_ctrl,
	.vidioc_g_ctrl = msm_v4l2_g_ctrl,
	.vidioc_s_ext_ctrls = msm_v4l2_s_ext_ctrl,
	.vidioc_subscribe_event = msm_v4l2_subscribe_event,
	.vidioc_unsubscribe_event = msm_v4l2_unsubscribe_event,
	.vidioc_decoder_cmd = msm_v4l2_decoder_cmd,
	.vidioc_encoder_cmd = msm_v4l2_encoder_cmd,
	.vidioc_s_parm = msm_v4l2_s_parm,
	.vidioc_g_parm = msm_v4l2_g_parm,
	.vidioc_enum_framesizes = msm_v4l2_enum_framesizes,
};

static const struct v4l2_ioctl_ops msm_v4l2_enc_ioctl_ops = {
};

static unsigned int msm_v4l2_poll(struct file *filp,
	struct poll_table_struct *pt)
{
	struct msm_vidc_inst *vidc_inst = get_vidc_inst(filp, NULL);

	return msm_vidc_poll((void *)vidc_inst, filp, pt);
}

static const struct v4l2_file_operations msm_v4l2_vidc_fops = {
	.owner = THIS_MODULE,
	.open = msm_v4l2_open,
	.release = msm_v4l2_close,
	.unlocked_ioctl = video_ioctl2,
	.poll = msm_v4l2_poll,
};

void msm_vidc_release_video_device(struct video_device *pvdev)
{
}

static int read_platform_resources(struct msm_vidc_core *core,
		struct platform_device *pdev)
{
	if (!core || !pdev) {
		dprintk(VIDC_ERR, "%s: Invalid params %pK %pK\n",
			__func__, core, pdev);
		return -EINVAL;
	}

	core->hfi_type = VIDC_HFI_VENUS;
	core->resources.pdev = pdev;
	if (pdev->dev.of_node) {
		/* Target supports DT, parse from it */
		return read_platform_resources_from_dt(&core->resources);
	}
	dprintk(VIDC_ERR, "pdev node is NULL\n");
	return -EINVAL;
}

static int msm_vidc_initialize_core(struct platform_device *pdev,
				struct msm_vidc_core *core)
{
	int i = 0;
	int rc = 0;

	if (!core)
		return -EINVAL;
	rc = read_platform_resources(core, pdev);
	if (rc) {
		dprintk(VIDC_ERR, "Failed to get platform resources\n");
		return rc;
	}

	INIT_LIST_HEAD(&core->instances);
	mutex_init(&core->lock);

	core->state = VIDC_CORE_UNINIT;
	for (i = SYS_MSG_INDEX(SYS_MSG_START);
		i <= SYS_MSG_INDEX(SYS_MSG_END); i++) {
		init_completion(&core->completions[i]);
	}

	INIT_DELAYED_WORK(&core->fw_unload_work, msm_vidc_fw_unload_handler);
	return rc;
}

static ssize_t link_name_show(struct device *dev,
		struct device_attribute *attr,
		char *buf)
{
	struct msm_vidc_core *core = dev_get_drvdata(dev);

	if (core)
		if (dev == &core->vdev[MSM_VIDC_DECODER].vdev.dev)
			return scnprintf(buf, PAGE_SIZE, "venus_dec");
		else if (dev == &core->vdev[MSM_VIDC_ENCODER].vdev.dev)
			return scnprintf(buf, PAGE_SIZE, "venus_enc");
		else
			return 0;
	else
		return 0;
}

static DEVICE_ATTR_RO(link_name);

static ssize_t pwr_collapse_delay_store(struct device *dev,
		struct device_attribute *attr,
		const char *buf, size_t count)
{
	unsigned long val = 0;
	int rc = 0;

	rc = kstrtoul(buf, 0, &val);
	if (rc)
		return rc;
	else if (!val)
		return -EINVAL;
	msm_vidc_pwr_collapse_delay = val;
	return count;
}

static ssize_t pwr_collapse_delay_show(struct device *dev,
		struct device_attribute *attr,
		char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n", msm_vidc_pwr_collapse_delay);
}

static DEVICE_ATTR_RW(pwr_collapse_delay);

static ssize_t thermal_level_show(struct device *dev,
		struct device_attribute *attr,
		char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d\n", vidc_driver->thermal_level);
}

static ssize_t thermal_level_store(struct device *dev,
		struct device_attribute *attr,
		const char *buf, size_t count)
{
	int rc = 0, val = 0;

	rc = kstrtoint(buf, 0, &val);
	if (rc || val < 0) {
		dprintk(VIDC_WARN,
			"Invalid thermal level value: %s\n", buf);
		return -EINVAL;
	}
	dprintk(VIDC_DBG, "Thermal level old %d new %d\n",
			vidc_driver->thermal_level, val);

	if (val == vidc_driver->thermal_level)
		return count;
	vidc_driver->thermal_level = val;

	msm_comm_handle_thermal_event();
	return count;
}

static DEVICE_ATTR_RW(thermal_level);

static ssize_t platform_version_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d",
			vidc_driver->platform_version);
}

static ssize_t platform_version_store(struct device *dev,
		struct device_attribute *attr, const char *buf,
		size_t count)
{
	dprintk(VIDC_WARN, "store platform version is not allowed\n");
	return count;
}

static DEVICE_ATTR_RW(platform_version);

static ssize_t capability_version_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%d",
			vidc_driver->capability_version);
}

static ssize_t capability_version_store(struct device *dev,
		struct device_attribute *attr, const char *buf,
		size_t count)
{
	dprintk(VIDC_WARN, "store capability version is not allowed\n");
	return count;
}

static DEVICE_ATTR_RW(capability_version);

static struct attribute *msm_vidc_core_attrs[] = {
		&dev_attr_pwr_collapse_delay.attr,
		&dev_attr_thermal_level.attr,
		&dev_attr_platform_version.attr,
		&dev_attr_capability_version.attr,
		NULL
};

static struct attribute_group msm_vidc_core_attr_group = {
		.attrs = msm_vidc_core_attrs,
};

static const struct of_device_id msm_vidc_dt_match[] = {
	{.compatible = "qcom,msm-vidc"},
	{.compatible = "qcom,msm-vidc,context-bank"},
	{.compatible = "qcom,msm-vidc,bus"},
	{}
};

static u32 msm_vidc_read_efuse_version(struct platform_device *pdev,
	struct version_table *table, const char *fuse_name)
{
	void __iomem *base;
	struct resource *res;
	u32 ret = 0;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, fuse_name);
	if (!res) {
		dprintk(VIDC_DBG, "Failed to get resource %s\n", fuse_name);
		goto exit;
	}
	base = devm_ioremap(&pdev->dev, res->start, resource_size(res));
	if (!base) {
		dprintk(VIDC_ERR,
			"failed ioremap: res->start %#x, size %d\n",
			(u32)res->start, (u32)resource_size(res));
		goto exit;
	} else {
		ret = readl_relaxed(base);
		ret = (ret & table->version_mask) >>
			table->version_shift;

//		devm_iounmap(&pdev->dev, base);
	}
exit:
	return ret;
}

static int msm_vidc_probe_vidc_device(struct platform_device *pdev)
{
	int rc = 0;
	struct msm_vidc_core *core;
	struct device *dev;
	int nr = BASE_DEVICE_NUMBER;

	if (!vidc_driver) {
		dprintk(VIDC_ERR, "Invalid vidc driver\n");
		return -EINVAL;
	}

	core = kzalloc(sizeof(*core), GFP_KERNEL);
	if (!core) {
		dprintk(VIDC_ERR,
			"Failed to allocate memory for device core\n");
		return -ENOMEM;
	}

	dev_set_drvdata(&pdev->dev, core);
	rc = msm_vidc_initialize_core(pdev, core);
	if (rc) {
		dprintk(VIDC_ERR, "Failed to init core\n");
		goto err_core_init;
	}
	rc = sysfs_create_group(&pdev->dev.kobj, &msm_vidc_core_attr_group);
	if (rc) {
		dprintk(VIDC_ERR,
				"Failed to create attributes\n");
		goto err_core_init;
	}

	core->id = MSM_VIDC_CORE_VENUS;

	rc = v4l2_device_register(&pdev->dev, &core->v4l2_dev);
	if (rc) {
		dprintk(VIDC_ERR, "Failed to register v4l2 device\n");
		goto err_v4l2_register;
	}

	/* setup the decoder device */
	core->vdev[MSM_VIDC_DECODER].vdev.release =
		msm_vidc_release_video_device;
	core->vdev[MSM_VIDC_DECODER].vdev.fops = &msm_v4l2_vidc_fops;
	core->vdev[MSM_VIDC_DECODER].vdev.ioctl_ops = &msm_v4l2_ioctl_ops;
	core->vdev[MSM_VIDC_DECODER].vdev.vfl_dir = VFL_DIR_M2M;
	core->vdev[MSM_VIDC_DECODER].type = MSM_VIDC_DECODER;
	core->vdev[MSM_VIDC_DECODER].vdev.v4l2_dev = &core->v4l2_dev;
	rc = video_register_device(&core->vdev[MSM_VIDC_DECODER].vdev,
					VFL_TYPE_GRABBER, nr);
	if (rc) {
		dprintk(VIDC_ERR, "Failed to register video decoder device");
		goto err_dec_register;
	}

	video_set_drvdata(&core->vdev[MSM_VIDC_DECODER].vdev, core);
	dev = &core->vdev[MSM_VIDC_DECODER].vdev.dev;
	rc = device_create_file(dev, &dev_attr_link_name);
	if (rc) {
		dprintk(VIDC_ERR,
				"Failed to create link name sysfs for decoder");
		goto err_dec_attr_link_name;
	}

	/* setup the encoder device */
	core->vdev[MSM_VIDC_ENCODER].vdev.release =
		msm_vidc_release_video_device;
	core->vdev[MSM_VIDC_ENCODER].vdev.fops = &msm_v4l2_vidc_fops;
	core->vdev[MSM_VIDC_ENCODER].vdev.ioctl_ops = &msm_v4l2_ioctl_ops;
	core->vdev[MSM_VIDC_ENCODER].vdev.vfl_dir = VFL_DIR_M2M;
	core->vdev[MSM_VIDC_ENCODER].type = MSM_VIDC_ENCODER;
	core->vdev[MSM_VIDC_ENCODER].vdev.v4l2_dev = &core->v4l2_dev;
	rc = video_register_device(&core->vdev[MSM_VIDC_ENCODER].vdev,
				VFL_TYPE_GRABBER, nr + 1);
	if (rc) {
		dprintk(VIDC_ERR, "Failed to register video encoder device");
		goto err_enc_register;
	}

	video_set_drvdata(&core->vdev[MSM_VIDC_ENCODER].vdev, core);
	dev = &core->vdev[MSM_VIDC_ENCODER].vdev.dev;
	rc = device_create_file(dev, &dev_attr_link_name);
	if (rc) {
		dprintk(VIDC_ERR,
				"Failed to create link name sysfs for encoder");
		goto err_enc_attr_link_name;
	}

	/* finish setting up the 'core' */
	mutex_lock(&vidc_driver->lock);
	if (vidc_driver->num_cores  + 1 > MSM_VIDC_CORES_MAX) {
		mutex_unlock(&vidc_driver->lock);
		dprintk(VIDC_ERR, "Maximum cores already exist, core_no = %d\n",
				vidc_driver->num_cores);
		goto err_cores_exceeded;
	}
	vidc_driver->num_cores++;
	mutex_unlock(&vidc_driver->lock);

	core->device = vidc_hfi_initialize(core->hfi_type, core->id,
				&core->resources, &handle_cmd_response);
	if (IS_ERR_OR_NULL(core->device)) {
		mutex_lock(&vidc_driver->lock);
		vidc_driver->num_cores--;
		mutex_unlock(&vidc_driver->lock);

		rc = PTR_ERR(core->device) ?: -EBADHANDLE;
		if (rc != -EPROBE_DEFER)
			dprintk(VIDC_ERR, "Failed to create HFI device\n");
		else
			dprintk(VIDC_DBG, "msm_vidc: request probe defer\n");
		goto err_cores_exceeded;
	}

	mutex_lock(&vidc_driver->lock);
	list_add_tail(&core->list, &vidc_driver->cores);
	mutex_unlock(&vidc_driver->lock);

	core->debugfs_root = msm_vidc_debugfs_init_core(
		core, vidc_driver->debugfs_root);

	vidc_driver->platform_version =
		msm_vidc_read_efuse_version(pdev,
			core->resources.pf_ver_tbl, "efuse");

	vidc_driver->capability_version =
		msm_vidc_read_efuse_version(
			pdev, core->resources.pf_cap_tbl, "efuse2");

	rc = call_hfi_op(core->device, core_early_init,
		core->device->hfi_device_data);
	if (rc) {
		dprintk(VIDC_ERR, "Failed to early init core\n");
		goto err_fail_sub_device_probe;
	}
	dprintk(VIDC_DBG, "populating sub devices\n");
	/*
	 * Trigger probe for each sub-device i.e. qcom,msm-vidc,context-bank.
	 * When msm_vidc_probe is called for each sub-device, parse the
	 * context-bank details and store it in core->resources.context_banks
	 * list.
	 */
	rc = of_platform_populate(pdev->dev.of_node, msm_vidc_dt_match, NULL,
			&pdev->dev);
	if (rc) {
		dprintk(VIDC_ERR, "Failed to trigger probe for sub-devices\n");
		call_hfi_op(core->device, core_early_release,
			core->device->hfi_device_data);
		goto err_fail_sub_device_probe;
	}
	call_hfi_op(core->device, core_early_release,
		core->device->hfi_device_data);

	return rc;

err_fail_sub_device_probe:
	vidc_hfi_deinitialize(core->hfi_type, core->device);
err_cores_exceeded:
	device_remove_file(&core->vdev[MSM_VIDC_ENCODER].vdev.dev,
			&dev_attr_link_name);
err_enc_attr_link_name:
	video_unregister_device(&core->vdev[MSM_VIDC_ENCODER].vdev);
err_enc_register:
	device_remove_file(&core->vdev[MSM_VIDC_DECODER].vdev.dev,
			&dev_attr_link_name);
err_dec_attr_link_name:
	video_unregister_device(&core->vdev[MSM_VIDC_DECODER].vdev);
err_dec_register:
	v4l2_device_unregister(&core->v4l2_dev);
err_v4l2_register:
	sysfs_remove_group(&pdev->dev.kobj, &msm_vidc_core_attr_group);
err_core_init:
	dev_set_drvdata(&pdev->dev, NULL);
	kfree(core);
	return rc;
}

static int msm_vidc_probe_context_bank(struct platform_device *pdev)
{
	return read_context_bank_resources_from_dt(pdev);
}

static int msm_vidc_probe_bus(struct platform_device *pdev)
{
	return read_bus_resources_from_dt(pdev);
}

static int msm_vidc_probe(struct platform_device *pdev)
{
	/*
	 * Sub devices probe will be triggered by of_platform_populate() towards
	 * the end of the probe function after msm-vidc device probe is
	 * completed. Return immediately after completing sub-device probe.
	 */
	if (of_device_is_compatible(pdev->dev.of_node, "qcom,msm-vidc")) {
		return msm_vidc_probe_vidc_device(pdev);
	} else if (of_device_is_compatible(pdev->dev.of_node,
		"qcom,msm-vidc,bus")) {
		return msm_vidc_probe_bus(pdev);
	} else if (of_device_is_compatible(pdev->dev.of_node,
		"qcom,msm-vidc,context-bank")) {
		return msm_vidc_probe_context_bank(pdev);
	}
	/* How did we end up here? */
	WARN_ON(VIDC_DBG_WARN_ENABLE);
	return -EINVAL;
}

static int msm_vidc_remove(struct platform_device *pdev)
{
	int rc = 0;
	struct msm_vidc_core *core;

	if (!pdev) {
		dprintk(VIDC_ERR, "%s invalid input %pK", __func__, pdev);
		return -EINVAL;
	}

	core = dev_get_drvdata(&pdev->dev);
	if (!core) {
		dprintk(VIDC_ERR, "%s invalid core", __func__);
		return -EINVAL;
	}

	if (core->resources.use_non_secure_pil)
		venus_boot_deinit();

	vidc_hfi_deinitialize(core->hfi_type, core->device);
	device_remove_file(&core->vdev[MSM_VIDC_ENCODER].vdev.dev,
				&dev_attr_link_name);
	video_unregister_device(&core->vdev[MSM_VIDC_ENCODER].vdev);
	device_remove_file(&core->vdev[MSM_VIDC_DECODER].vdev.dev,
				&dev_attr_link_name);
	video_unregister_device(&core->vdev[MSM_VIDC_DECODER].vdev);
	v4l2_device_unregister(&core->v4l2_dev);

	msm_vidc_free_platform_resources(&core->resources);
	sysfs_remove_group(&pdev->dev.kobj, &msm_vidc_core_attr_group);
	dev_set_drvdata(&pdev->dev, NULL);
	kfree(core);
	return rc;
}

static int msm_vidc_pm_suspend(struct device *dev)
{
	int rc = 0;
	struct msm_vidc_core *core;

	/*
	 * Bail out if
	 * - driver possibly not probed yet
	 * - not the main device. We don't support power management on
	 *   subdevices (e.g. context banks)
	 */
	if (!dev || !dev->driver ||
		!of_device_is_compatible(dev->of_node, "qcom,msm-vidc"))
		return 0;

	core = dev_get_drvdata(dev);
	if (!core) {
		dprintk(VIDC_ERR, "%s invalid core\n", __func__);
		return -EINVAL;
	}

	rc = msm_vidc_suspend(core->id);
	if (rc == -ENOTSUPP)
		rc = 0;
	else if (rc)
		dprintk(VIDC_WARN, "Failed to suspend: %d\n", rc);


	return rc;
}

static int msm_vidc_pm_resume(struct device *dev)
{
	dprintk(VIDC_INFO, "%s\n", __func__);
	return 0;
}

static const struct dev_pm_ops msm_vidc_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(msm_vidc_pm_suspend, msm_vidc_pm_resume)
};

MODULE_DEVICE_TABLE(of, msm_vidc_dt_match);

static struct platform_driver msm_vidc_driver = {
	.probe = msm_vidc_probe,
	.remove = msm_vidc_remove,
	.driver = {
		.name = "msm_vidc_v4l2",
		.of_match_table = msm_vidc_dt_match,
		.pm = &msm_vidc_pm_ops,
	},
};

static int __init msm_vidc_init(void)
{
	int rc = 0;

	vidc_driver = kzalloc(sizeof(*vidc_driver),
						GFP_KERNEL);
	if (!vidc_driver) {
		dprintk(VIDC_ERR,
			"Failed to allocate memroy for msm_vidc_drv\n");
		return -ENOMEM;
	}

	INIT_LIST_HEAD(&vidc_driver->cores);
	mutex_init(&vidc_driver->lock);
	vidc_driver->debugfs_root = msm_vidc_debugfs_init_drv();
	if (!vidc_driver->debugfs_root)
		dprintk(VIDC_ERR,
			"Failed to create debugfs for msm_vidc\n");

	rc = platform_driver_register(&msm_vidc_driver);
	if (rc) {
		dprintk(VIDC_ERR,
			"Failed to register platform driver\n");
		debugfs_remove_recursive(vidc_driver->debugfs_root);
		kfree(vidc_driver);
		vidc_driver = NULL;
	}

	return rc;
}

static void __exit msm_vidc_exit(void)
{
	platform_driver_unregister(&msm_vidc_driver);
	debugfs_remove_recursive(vidc_driver->debugfs_root);
	kfree(vidc_driver);
	vidc_driver = NULL;
}

module_init(msm_vidc_init);
module_exit(msm_vidc_exit);
