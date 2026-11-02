/*
 * Copyright (c) 2025 HiSilicon (Shanghai) Technologies Co., Ltd.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <pthread.h>
#include <signal.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <errno.h>

#include "sample_comm.h"
#include "vio_bridge.h"
#include "sample_ipc.h"
#include "securec.h"
#include "ot_common_dis.h"
#include "ss_mpi_vi.h"
#include "ss_mpi_awb.h"
#include "sdk_module_init.h"
static volatile sig_atomic_t g_sig_flag = 0;

/* sc4336 case debug prints (live AWB status / raw dump info): 0=off 1=on */
#define SAMPLE_VIO_SC4336_DBG 0

#define check_digit(x) ((x) >= '0' && (x) <= '9')

#define VB_RAW_CNT_NONE     0
#define VB_LINEAR_RAW_CNT   5
#define VB_WDR_RAW_CNT      8
#define VB_YUV_ROUTE_CNT    10
#define VB_DOUBLE_YUV_CNT   15

static sample_vo_cfg g_vo_cfg = {
    .vo_dev            = SAMPLE_VO_DEV_UHD,
    .vo_intf_type      = OT_VO_INTF_HDMI,
    .intf_sync         = OT_VO_OUT_1080P30,
    .bg_color          = COLOR_RGB_BLACK,
    .pix_format        = OT_PIXEL_FORMAT_YVU_SEMIPLANAR_420,
    .disp_rect         = {0, 0, 1920, 1080},
    .image_size        = {1920, 1080},
    .vo_part_mode      = OT_VO_PARTITION_MODE_SINGLE,
    .dis_buf_len       = 3, /* 3: def buf len for single */
    .dst_dynamic_range = OT_DYNAMIC_RANGE_SDR8,
    .vo_mode           = VO_MODE_1MUX,
    .compress_mode     = OT_COMPRESS_MODE_NONE,
};

static sample_comm_venc_chn_param g_venc_chn_param = {
    .frame_rate           = 30, /* 30 is a number */
    .stats_time           = 1,  /* 1 is a number */
    .gop                  = 30, /* 30 is a number */
    .venc_size            = {1920, 1080},
    .size                 = PIC_1080P,
    .profile              = 0,
    .is_rcn_ref_share_buf = TD_FALSE,
    .gop_attr             = {
        .gop_mode = OT_VENC_GOP_MODE_NORMAL_P,
        .normal_p = {2},
    },
    .type                 = OT_PT_H265,
    .rc_mode              = SAMPLE_RC_VBR,
};

static td_void sample_get_char(td_void)
{
    if (g_sig_flag == 1) {
        return;
    }

    sample_pause();
}

static td_void sample_vi_get_default_vb_config(ot_size *size, ot_vb_cfg *vb_cfg, ot_vi_video_mode video_mode,
    td_u32 yuv_cnt, td_u32 raw_cnt)
{
    ot_vb_calc_cfg calc_cfg;
    ot_pic_buf_attr buf_attr;

    (td_void)memset_s(vb_cfg, sizeof(ot_vb_cfg), 0, sizeof(ot_vb_cfg));
    vb_cfg->max_pool_cnt = 128; /* 128 blks */

    /* default YUV pool: SP420 + compress_seg */
    buf_attr.width         = size->width;
    buf_attr.height        = size->height;
    buf_attr.align         = OT_DEFAULT_ALIGN;
    buf_attr.bit_width     = OT_DATA_BIT_WIDTH_8;
    buf_attr.pixel_format  = OT_PIXEL_FORMAT_YVU_SEMIPLANAR_420;
    buf_attr.compress_mode = OT_COMPRESS_MODE_SEG;
    ot_common_get_pic_buf_cfg(&buf_attr, &calc_cfg);

    vb_cfg->common_pool[0].blk_size = calc_cfg.vb_size;
    vb_cfg->common_pool[0].blk_cnt  = yuv_cnt;

    /* default raw pool: raw12bpp + compress_line */
    buf_attr.pixel_format  = OT_PIXEL_FORMAT_RGB_BAYER_12BPP;
    buf_attr.compress_mode = (video_mode == OT_VI_VIDEO_MODE_NORM ? OT_COMPRESS_MODE_LINE : OT_COMPRESS_MODE_NONE);
    ot_common_get_pic_buf_cfg(&buf_attr, &calc_cfg);
    vb_cfg->common_pool[1].blk_size = calc_cfg.vb_size;
    vb_cfg->common_pool[1].blk_cnt  = raw_cnt;
}

/* define SAMPLE_MEM_SHARE_ENABLE, when use tools to dump YUV/RAW. */
#ifdef SAMPLE_MEM_SHARE_ENABLE
td_void sample_vio_init_mem_share(td_void)
{
    td_u32 i;
    ot_vb_common_pools_id pools_id = {0};

    if (ss_mpi_vb_get_common_pool_id(&pools_id) != TD_SUCCESS) {
        sample_print("get common pool_id failed!\n");
        return;
    }
    for (i = 0; i < pools_id.pool_cnt; ++i) {
        ss_mpi_vb_pool_share_all(pools_id.pool[i]);
    }
}
#endif

/* sensor type auto-identified by chip id at startup, defaults to SENSOR0_TYPE;
 * all cases read this instead of the compile-time macro so a swapped module
 * just works without recompiling */
static sample_sns_type g_sample_vio_sns_type = SENSOR0_TYPE;

/* same as sample_vio_sys_init, but size the VB pools by an explicit sensor type
 * (mixed-sensor cases must size for the biggest sensor, not the auto-detected one) */
static td_s32 sample_vio_sys_init_size(ot_vi_vpss_mode_type mode_type, ot_vi_video_mode video_mode,
    td_u32 yuv_cnt, td_u32 raw_cnt, sample_sns_type size_sns_type)
{
    td_s32 ret;
    ot_size size;
    ot_vb_cfg vb_cfg;
    td_u32 supplement_config;

    sample_comm_vi_get_size_by_sns_type(size_sns_type, &size);
    sample_vi_get_default_vb_config(&size, &vb_cfg, video_mode, yuv_cnt, raw_cnt);

    supplement_config = OT_VB_SUPPLEMENT_BNR_MOT_MASK;
    ret = sample_comm_sys_init_with_vb_supplement(&vb_cfg, supplement_config);
    if (ret != TD_SUCCESS) {
        return TD_FAILURE;
    }

#ifdef SAMPLE_MEM_SHARE_ENABLE
    sample_vio_init_mem_share();
#endif

    ret = sample_comm_vi_set_vi_vpss_mode(mode_type, video_mode);
    if (ret != TD_SUCCESS) {
        return TD_FAILURE;
    }

    return TD_SUCCESS;
}

static td_s32 sample_vio_sys_init(ot_vi_vpss_mode_type mode_type, ot_vi_video_mode video_mode,
    td_u32 yuv_cnt, td_u32 raw_cnt)
{
    return sample_vio_sys_init_size(mode_type, video_mode, yuv_cnt, raw_cnt, g_sample_vio_sns_type);
}

static td_s32 sample_vio_start_vpss(ot_vpss_grp grp, const ot_size *in_size)
{
    td_s32 ret;
    ot_low_delay_info low_delay_info;
    ot_vpss_grp_attr grp_attr;
    ot_vpss_chn_attr chn_attr;
    td_bool chn_enable[OT_VPSS_MAX_PHYS_CHN_NUM] = {TD_TRUE, TD_FALSE, TD_FALSE, TD_FALSE};

    sample_comm_vpss_get_default_grp_attr(&grp_attr);
    grp_attr.max_width  = in_size->width;
    grp_attr.max_height = in_size->height;
    sample_comm_vpss_get_default_chn_attr(&chn_attr);
    chn_attr.width  = in_size->width;
    chn_attr.height = in_size->height;

    ret = sample_common_vpss_start(grp, chn_enable, &grp_attr, &chn_attr, OT_VPSS_MAX_PHYS_CHN_NUM);
    if (ret != TD_SUCCESS) {
        return ret;
    }

    low_delay_info.enable     = TD_TRUE;
    low_delay_info.line_cnt   = 200; /* 200: lowdelay line */
    low_delay_info.one_buf_en = TD_FALSE;
    ret = ss_mpi_vpss_set_low_delay_attr(grp, 0, &low_delay_info);
    if (ret != TD_SUCCESS) {
        sample_common_vpss_stop(grp, chn_enable, OT_VPSS_MAX_PHYS_CHN_NUM);
        return ret;
    }

    return TD_SUCCESS;
}

static td_void sample_vio_stop_vpss(ot_vpss_grp grp)
{
    td_bool chn_enable[OT_VPSS_MAX_PHYS_CHN_NUM] = {TD_TRUE, TD_FALSE, TD_FALSE, TD_FALSE};

    sample_common_vpss_stop(grp, chn_enable, OT_VPSS_MAX_PHYS_CHN_NUM);
}

/* in_sizes: one size per venc chn (mixed-sensor cases encode each sensor at its own size) */
static td_s32 sample_vio_start_venc(ot_venc_chn venc_chn[], td_u32 chn_num, const ot_size *in_sizes)
{
    td_s32 i, ret;

    for (i = 0; i < (td_s32)chn_num; i++) {
        g_venc_chn_param.venc_size.width  = in_sizes[i].width;
        g_venc_chn_param.venc_size.height = in_sizes[i].height;
        g_venc_chn_param.size = sample_comm_sys_get_pic_enum(&in_sizes[i]);
        ret = sample_comm_venc_start(venc_chn[i], &g_venc_chn_param);
        if (ret != TD_SUCCESS) {
            goto exit;
        }
    }

    ret = sample_comm_venc_start_get_stream(venc_chn, chn_num);
    if (ret != TD_SUCCESS) {
        goto exit;
    }

    return TD_SUCCESS;

exit:
    for (i = i - 1; i >= 0; i--) {
        sample_comm_venc_stop(venc_chn[i]);
    }
    return TD_FAILURE;
}

static td_void sample_vio_stop_venc(ot_venc_chn venc_chn[], td_u32 chn_num)
{
    td_u32 i;

    sample_comm_venc_stop_get_stream(chn_num);

    for (i = 0; i < chn_num; i++) {
        sample_comm_venc_stop(venc_chn[i]);
    }
}

/* Some sinks don't declare 1080P30 (vic 34) in their EDID and can't sync to it
 * (black screen), e.g. RTK panels; sample_comm_vo_start_vo() now falls back to
 * the sink-declared 60Hz variant via sample_comm_vo_adapt_sync_to_sink(). */

static td_s32 sample_vio_start_vo(sample_vo_mode vo_mode)
{
    g_vo_cfg.vo_mode = vo_mode;

    return sample_comm_vo_start_vo(&g_vo_cfg);
}

static td_void sample_vio_stop_vo(td_void)
{
    sample_comm_vo_stop_vo(&g_vo_cfg);
}

/* in_sizes: one size per grp, same order as vpss_grp (single-sensor cases pass &one_size) */
static td_s32 sample_vio_start_venc_and_vo(ot_vpss_grp vpss_grp[], td_u32 grp_num, const ot_size *in_sizes)
{
    td_u32 i;
    td_s32 ret;
    sample_vo_mode vo_mode = VO_MODE_1MUX;
    const ot_vpss_chn vpss_chn = 0;
    const ot_vo_layer vo_layer = 0;
    ot_vo_chn vo_chn[4] = {0, 1, 2, 3};     /* 4: max chn num, 0/1/2/3 chn id */
    ot_venc_chn venc_chn[4] = {0, 1, 2, 3}; /* 4: max chn num, 0/1/2/3 chn id */

    if (grp_num > 1) {
        vo_mode = VO_MODE_4MUX;
    }

    ret = sample_vio_start_vo(vo_mode);
    if (ret != TD_SUCCESS) {
        goto start_vo_failed;
    }

    ret = sample_vio_start_venc(venc_chn, grp_num, in_sizes);
    if (ret != TD_SUCCESS) {
        goto start_venc_failed;
    }

    for (i = 0; i < grp_num; i++) {
        sample_comm_vpss_bind_vo(vpss_grp[i], vpss_chn, vo_layer, vo_chn[i]);
        sample_comm_vpss_bind_venc(vpss_grp[i], vpss_chn, venc_chn[i]);
    }
    return TD_SUCCESS;

start_venc_failed:
    sample_vio_stop_vo();
start_vo_failed:
    return TD_FAILURE;
}

static td_void sample_vio_stop_venc_and_vo(ot_vpss_grp vpss_grp[], td_u32 grp_num)
{
    td_u32 i;
    const ot_vpss_chn vpss_chn = 0;
    const ot_vo_layer vo_layer = 0;
    ot_vo_chn vo_chn[4] = {0, 1, 2, 3};     /* 4: max chn num, 0/1/2/3 chn id */
    ot_venc_chn venc_chn[4] = {0, 1, 2, 3}; /* 4: max chn num, 0/1/2/3 chn id */

    for (i = 0; i < grp_num; i++) {
        sample_comm_vpss_un_bind_vo(vpss_grp[i], vpss_chn, vo_layer, vo_chn[i]);
        sample_comm_vpss_un_bind_venc(vpss_grp[i], vpss_chn, venc_chn[i]);
    }

    sample_vio_stop_venc(venc_chn, grp_num);
    sample_vio_stop_vo();
}

/* ===== case 8: v4l2 loopback preview (vpss chn0 -> /dev/videoN) =====
 * pipeline lives in sample/common/vio_bridge.c; this case wraps it with its
 * own sys_init/sys_exit for standalone testing (desktop use is via the
 * embedded bridge in sample_gfbg) */

static td_s32 sample_vio_sys_init_loopback(ot_vi_vpss_mode_type mode_type, ot_vi_video_mode video_mode)
{
    td_s32 ret;
    ot_size size;
    ot_vb_cfg vb_cfg;
    sample_sns_type sns_type = SENSOR0_TYPE;

    sample_comm_vi_get_size_by_sns_type(sns_type, &size);
    sample_vio_bridge_get_vb_config(&size, &vb_cfg);

    ret = sample_comm_sys_init_with_vb_supplement(&vb_cfg, OT_VB_SUPPLEMENT_BNR_MOT_MASK);
    if (ret != TD_SUCCESS) {
        return TD_FAILURE;
    }

    ret = sample_comm_vi_set_vi_vpss_mode(mode_type, video_mode);
    if (ret != TD_SUCCESS) {
        return TD_FAILURE;
    }

    return TD_SUCCESS;
}

static td_void sample_vio_print_vi_mode_list(td_bool is_wdr_mode)
{
    printf("vi vpss mode list: \n");
    printf("    (0) VI_ONLINE_VPSS_ONLINE,   Normal mode\n");
    printf("    (1) VI_ONLINE_VPSS_OFFLINE,  Normal mode\n");
    printf("    (2) VI_OFFLINE_VPSS_ONLINE,  Normal mode\n");
    printf("    (3) VI_OFFLINE_VPSS_OFFLINE, Normal mode\n");
    if (is_wdr_mode == TD_FALSE) {
        printf("    (4) VI_ONLINE_VPSS_ONLINE,   Advanced mode\n");
        printf("    (5) VI_ONLINE_VPSS_OFFLINE,  Advanced mode\n");
        printf("    (6) VI_OFFLINE_VPSS_ONLINE,  Advanced mode\n");
        printf("    (7) VI_OFFLINE_VPSS_OFFLINE, Advanced mode\n");
    }

    printf("please select mode: ");
}

static td_void sample_vio_get_vb_blk_num_by_char(td_char ch, td_u32 *yuv_cnt, td_u32 *raw_cnt, td_bool is_wdr)
{
    *yuv_cnt  = VB_YUV_ROUTE_CNT;
    switch (ch) {
        case '0':
        case '1':
            *raw_cnt = VB_RAW_CNT_NONE;
            break;
        case '2':
        case '3':
            *raw_cnt = (is_wdr ? VB_WDR_RAW_CNT : VB_LINEAR_RAW_CNT);
            break;
        case '4':
        case '5':
            *raw_cnt = VB_LINEAR_RAW_CNT;
            break;
        case '6':
        case '7':
            *raw_cnt = VB_WDR_RAW_CNT;
            break;
        default:
            *raw_cnt = VB_WDR_RAW_CNT;
            break;
    }
}

static td_void sample_vio_get_vi_vpss_mode_by_char(td_char ch,
    ot_vi_vpss_mode_type *mode_type, ot_vi_video_mode *video_mode)
{
    switch (ch) {
        case '0':
            *mode_type  = OT_VI_ONLINE_VPSS_ONLINE;
            *video_mode = OT_VI_VIDEO_MODE_NORM;
            break;
        case '1':
            *mode_type  = OT_VI_ONLINE_VPSS_OFFLINE;
            *video_mode = OT_VI_VIDEO_MODE_NORM;
            break;
        case '2':
            *mode_type  = OT_VI_OFFLINE_VPSS_ONLINE;
            *video_mode = OT_VI_VIDEO_MODE_NORM;
            break;
        case '3':
            *mode_type  = OT_VI_OFFLINE_VPSS_OFFLINE;
            *video_mode = OT_VI_VIDEO_MODE_NORM;
            break;
        case '4':
            *mode_type  = OT_VI_ONLINE_VPSS_ONLINE;
            *video_mode = OT_VI_VIDEO_MODE_ADVANCED;
            break;
        case '5':
            *mode_type  = OT_VI_ONLINE_VPSS_OFFLINE;
            *video_mode = OT_VI_VIDEO_MODE_ADVANCED;
            break;
        case '6':
            *mode_type  = OT_VI_OFFLINE_VPSS_ONLINE;
            *video_mode = OT_VI_VIDEO_MODE_ADVANCED;
            break;
        case '7':
            *mode_type  = OT_VI_OFFLINE_VPSS_OFFLINE;
            *video_mode = OT_VI_VIDEO_MODE_ADVANCED;
            break;
        default:
            *mode_type  = OT_VI_ONLINE_VPSS_ONLINE;
            *video_mode = OT_VI_VIDEO_MODE_NORM;
            break;
    }
}
static td_void sample_vio_get_vi_vpss_mode(ot_vi_vpss_mode_type *mode_type, ot_vi_video_mode *video_mode,
    td_u32 *yuv_cnt, td_u32 *raw_cnt, td_bool is_wdr_mode)
{
    td_char ch = '0';
    td_char end_ch;

    if (is_wdr_mode == TD_TRUE) {
        end_ch = '3';
    } else {
        end_ch = '7';
    }

    sample_vio_print_vi_mode_list(is_wdr_mode);

    while (((ch = getchar()) != EOF) && (g_sig_flag == 0)) {
        if ((ch >= '0') && (ch <= end_ch)) {
            getchar();
            break;
        } else {
            printf("\nInvalid param, please enter again!\n\n");
            sample_vio_print_vi_mode_list(is_wdr_mode);
        }
    }

    sample_vio_get_vi_vpss_mode_by_char(ch, mode_type, video_mode);
    sample_vio_get_vb_blk_num_by_char(ch, yuv_cnt, raw_cnt, is_wdr_mode);
}

/* camera route: 0 = MIPI_RX0(i2c3, lane 0/2, divide mode 0), 1 = MIPI_RX1(i2c0, lane 4/6, divide mode 2);
 * -1 = auto detect at startup by probing the i2c buses for the sensor answer */
static td_s32 g_sample_vio_route = -1;
static td_bool g_sample_vio_route_pinned = TD_FALSE; /* user passed argv rx, not auto-detected */

static td_void sample_vio_apply_rx0_cfg(sample_vi_cfg *vi_cfg);

static td_void sample_vi_get_two_sensor_vi_cfg(sample_sns_type sns_type, sample_vi_cfg *vi_cfg0, sample_vi_cfg *vi_cfg1)
{
    const ot_vi_dev vi_dev = 2; /* dev2 for sensor1 (MIPI_RX1) */
    const ot_vi_pipe vi_pipe = 1; /* dev2 bind pipe1 */

    sample_comm_vi_get_default_vi_cfg(sns_type, vi_cfg0);
    sample_comm_vi_get_default_vi_cfg(sns_type, vi_cfg1);

    /* sensor0: always MIPI_RX0 in two-sensor mode, devno=0, lane0/2, i2c3 */
    g_sample_vio_route = 0; /* pin RX0 for sensor0 */
    sample_vio_apply_rx0_cfg(vi_cfg0);
    /* divide_mode 是 MIPI RX 全局 lane 分割, 两组 cfg 必须一致;
     * RX0 lane0/2 同为 mode2 的合法分组, 与 sensor1 统一为 mode2 */
    vi_cfg0->mipi_info.divide_mode = LANE_DIVIDE_MODE_2;

    /* sensor1: MIPI_RX1 (default attr: devno=2, lane4/6, divide mode 2), i2c0 */
    vi_cfg1->sns_info.bus_id = 0; /* i2c0 */
    vi_cfg1->sns_info.sns_clk_src = 1;
    vi_cfg1->sns_info.sns_rst_src = 1;

    vi_cfg1->mipi_info.divide_mode = LANE_DIVIDE_MODE_2;
    vi_cfg1->mipi_info.mipi_dev = vi_dev;
    vi_cfg1->mipi_info.combo_dev_attr.devno = vi_dev;
    vi_cfg1->mipi_info.ext_data_type_attr.devno = vi_dev;
    vi_cfg1->dev_info.vi_dev = vi_dev;
    vi_cfg1->bind_pipe.pipe_id[0] = vi_pipe;
    vi_cfg1->grp_info.grp_num = 1;
    vi_cfg1->grp_info.fusion_grp[0] = 1;
    vi_cfg1->grp_info.fusion_grp_attr[0].pipe_id[0] = vi_pipe;
}

static td_s32 sample_vio_all_mode(td_void)
{
    td_s32 ret;
    td_u32 yuv_cnt, raw_cnt;
    ot_vi_vpss_mode_type mode_type = OT_VI_ONLINE_VPSS_OFFLINE;
    ot_vi_video_mode video_mode = OT_VI_VIDEO_MODE_NORM;
    const ot_vi_pipe vi_pipe = 0;
    const ot_vi_chn vi_chn = 0;
    ot_vpss_grp vpss_grp[1] = {0};
    const td_u32 grp_num = 1;
    const ot_vpss_chn vpss_chn = 0;
    sample_vi_cfg vi_cfg;
    sample_sns_type sns_type;
    ot_size in_size;

    sample_vio_get_vi_vpss_mode(&mode_type, &video_mode, &yuv_cnt, &raw_cnt, TD_FALSE);
    ret = sample_vio_sys_init(mode_type, video_mode, yuv_cnt, raw_cnt);
    if (ret != TD_SUCCESS) {
        goto sys_init_failed;
    }

    sns_type = g_sample_vio_sns_type;
    sample_comm_vi_get_size_by_sns_type(sns_type, &in_size);
    sample_comm_vi_get_default_vi_cfg(sns_type, &vi_cfg);
    sample_vio_apply_rx0_cfg(&vi_cfg);
    ret = sample_comm_vi_start_vi(&vi_cfg);
    if (ret != TD_SUCCESS) {
        goto start_vi_failed;
    }

    sample_comm_vi_bind_vpss(vi_pipe, vi_chn, vpss_grp[0], vpss_chn);
    ret = sample_vio_start_vpss(vpss_grp[0], &in_size);
    if (ret != TD_SUCCESS) {
        goto start_vpss_failed;
    }

    ret = sample_vio_start_venc_and_vo(vpss_grp, grp_num, &in_size);
    if (ret != TD_SUCCESS) {
        goto start_venc_and_vo_failed;
    }

    sample_get_char();

    sample_vio_stop_venc_and_vo(vpss_grp, grp_num);

start_venc_and_vo_failed:
    sample_vio_stop_vpss(vpss_grp[0]);
start_vpss_failed:
    sample_comm_vi_un_bind_vpss(vi_pipe, vi_chn, vpss_grp[0], vpss_chn);
    sample_comm_vi_stop_vi(&vi_cfg);
start_vi_failed:
    sample_comm_sys_exit();
sys_init_failed:
    return ret;
}

/* imx219 on MIPI_RX1: devno=2, 2 lane (lane 4/6), lane divide mode 2 */
static td_s32 sample_vio_rx1_mode2(td_void)
{
    td_s32 ret;
    ot_vi_vpss_mode_type mode_type = OT_VI_OFFLINE_VPSS_OFFLINE;
    ot_vi_video_mode video_mode = OT_VI_VIDEO_MODE_NORM;
    const ot_vi_pipe vi_pipe = 0; /* dev2 bind pipe0 (offline allows any pair) */
    const ot_vi_chn vi_chn = 0;
    ot_vpss_grp vpss_grp[1] = {0};
    const td_u32 grp_num = 1;
    const ot_vpss_chn vpss_chn = 0;
    sample_vi_cfg vi_cfg;
    sample_sns_type sns_type;
    ot_size in_size;

    ret = sample_vio_sys_init(mode_type, video_mode, VB_YUV_ROUTE_CNT, VB_LINEAR_RAW_CNT);
    if (ret != TD_SUCCESS) {
        goto sys_init_failed;
    }

    sns_type = g_sample_vio_sns_type;
    sample_comm_vi_get_size_by_sns_type(sns_type, &in_size);
    sample_comm_vi_get_default_vi_cfg(sns_type, &vi_cfg);

    /* reroute the default (dev0/RX0) config to devno=2 / MIPI_RX1 */
    vi_cfg.mipi_info.divide_mode = LANE_DIVIDE_MODE_2;
    vi_cfg.mipi_info.mipi_dev = 2; /* combo dev 2 */
    vi_cfg.mipi_info.combo_dev_attr.devno = 2;
    vi_cfg.mipi_info.ext_data_type_attr.devno = 2;
    vi_cfg.sns_info.bus_id = 0; /* i2c0 */
    vi_cfg.sns_info.sns_clk_src = 1; /* SENSOR1_CLK: sc4336 has no on-module oscillator */
    vi_cfg.sns_info.sns_rst_src = 1; /* SENSOR1_RSTN */
    vi_cfg.dev_info.vi_dev = 2;
    vi_cfg.bind_pipe.pipe_num = 1;
    vi_cfg.bind_pipe.pipe_id[0] = 0; /* pipe_info[0] follows */
    vi_cfg.grp_info.fusion_grp_attr[0].pipe_id[0] = 0; /* grp refs pipe0 */

    ret = sample_comm_vi_start_vi(&vi_cfg);
    if (ret != TD_SUCCESS) {
        goto start_vi_failed;
    }

    sample_comm_vi_bind_vpss(vi_pipe, vi_chn, vpss_grp[0], vpss_chn);
    ret = sample_vio_start_vpss(vpss_grp[0], &in_size);
    if (ret != TD_SUCCESS) {
        goto start_vpss_failed;
    }
    ret = sample_vio_start_venc_and_vo(vpss_grp, grp_num, &in_size);
    if (ret != TD_SUCCESS) {
        goto start_venc_and_vo_failed;
    }

    sample_get_char();

    sample_vio_stop_venc_and_vo(vpss_grp, grp_num);

start_venc_and_vo_failed:
    sample_vio_stop_vpss(vpss_grp[0]);
start_vpss_failed:
    sample_comm_vi_un_bind_vpss(vi_pipe, vi_chn, vpss_grp[0], vpss_chn);
    sample_comm_vi_stop_vi(&vi_cfg);
start_vi_failed:
    sample_comm_sys_exit();
sys_init_failed:
    return ret;
}

/* sc4336 on MIPI_RX1: same electrical config as case 8 (devno=2, lane 4/6,
 * divide mode 2, i2c0); sns_type is fixed to SC4336 regardless of g_sample_vio_sns_type */
static td_s32 sample_vio_sc4336_rx1_mode2(td_void)
{
    td_s32 ret;
    ot_vi_vpss_mode_type mode_type = OT_VI_OFFLINE_VPSS_OFFLINE;
    ot_vi_video_mode video_mode = OT_VI_VIDEO_MODE_NORM;
    const ot_vi_pipe vi_pipe = 0; /* dev2 bind pipe0 (offline allows any pair) */
    const ot_vi_chn vi_chn = 0;
    ot_vpss_grp vpss_grp[1] = {0};
    const td_u32 grp_num = 1;
    const ot_vpss_chn vpss_chn = 0;
    sample_vi_cfg vi_cfg;
    sample_sns_type sns_type;
    ot_size in_size;

    ret = sample_vio_sys_init(mode_type, video_mode, VB_YUV_ROUTE_CNT, VB_LINEAR_RAW_CNT);
    if (ret != TD_SUCCESS) {
        goto sys_init_failed;
    }

    sns_type = SMARTSENS_SC4336_MIPI_4M_30FPS_10BIT;
    sample_comm_vi_get_size_by_sns_type(sns_type, &in_size);
    sample_comm_vi_get_default_vi_cfg(sns_type, &vi_cfg);

    /* reroute the default (dev0/RX0) config to devno=2 / MIPI_RX1 */
    vi_cfg.mipi_info.divide_mode = LANE_DIVIDE_MODE_2;
    vi_cfg.mipi_info.mipi_dev = 2; /* combo dev 2 */
    vi_cfg.mipi_info.combo_dev_attr.devno = 2;
    vi_cfg.mipi_info.ext_data_type_attr.devno = 2;
    vi_cfg.sns_info.bus_id = 0; /* i2c0 */
    vi_cfg.sns_info.sns_clk_src = 1; /* SENSOR1_CLK: sc4336 has no on-module oscillator */
    vi_cfg.sns_info.sns_rst_src = 1; /* SENSOR1_RSTN */
    vi_cfg.dev_info.vi_dev = 2;
    vi_cfg.bind_pipe.pipe_num = 1;
    vi_cfg.bind_pipe.pipe_id[0] = 0; /* pipe_info[0] follows */
    vi_cfg.grp_info.fusion_grp_attr[0].pipe_id[0] = 0; /* grp refs pipe0 */

    ret = sample_comm_vi_start_vi(&vi_cfg);
    if (ret != TD_SUCCESS) {
        goto start_vi_failed;
    }

    sample_comm_vi_bind_vpss(vi_pipe, vi_chn, vpss_grp[0], vpss_chn);
    ret = sample_vio_start_vpss(vpss_grp[0], &in_size);
    if (ret != TD_SUCCESS) {
        goto start_vpss_failed;
    }
    ret = sample_vio_start_venc_and_vo(vpss_grp, grp_num, &in_size);
    if (ret != TD_SUCCESS) {
        goto start_venc_and_vo_failed;
    }

#if SAMPLE_VIO_SC4336_DBG
    /* sc4336 debug: dump live AWB status for sc4336 color debugging */
    {
        int wb_i;
        for (wb_i = 0; wb_i < 4; wb_i++) {
            ot_isp_wb_info wb;
            sleep(2);
            if (ss_mpi_isp_query_wb_info(vi_pipe, &wb) == TD_SUCCESS) {
                if (SAMPLE_VIO_SC4336_DBG) {
                    printf("[wb%ds] r_gain=%d(%.2fx) b_gain=%d(%.2fx) ct=%d stable=%u in_out=%d bv=%d\n",
                        (wb_i + 1) * 2, wb.r_gain, wb.r_gain / 256.0, wb.b_gain, wb.b_gain / 256.0,
                        wb.color_temp, wb.first_stable_time, (int)wb.in_out_status, wb.bv);
                }
            } else if (SAMPLE_VIO_SC4336_DBG) {
                printf("[wb%ds] query wb info failed\n", (wb_i + 1) * 2);
            }
        }
    }

    /* sc4336 debug: dump 2 raw pipe frames for BLC/WB calibration (cap lens / aim at white paper) */
    {
        ot_vi_frame_dump_attr dump_attr = {
            .depth = 2,
            .enable = TD_TRUE
        };
        const td_s32 millsec = 2000;
        td_char path[32];
        td_s32 d;
        td_bool pipe_attr_changed = TD_FALSE;
        ot_vi_pipe_attr pipe_attr;

        /* dump needs uncompressed raw: the framework sets LINE compress for BNR */
        if (ss_mpi_vi_get_pipe_attr(vi_pipe, &pipe_attr) == TD_SUCCESS &&
            pipe_attr.compress_mode != OT_COMPRESS_MODE_NONE) {
            pipe_attr.compress_mode = OT_COMPRESS_MODE_NONE;
            if (ss_mpi_vi_set_pipe_attr(vi_pipe, &pipe_attr) == TD_SUCCESS) {
                pipe_attr_changed = TD_TRUE;
            } else if (SAMPLE_VIO_SC4336_DBG) {
                printf("set pipe attr uncompressed failed, raw stays line-compressed\n");
            }
        }

        if (ss_mpi_vi_set_pipe_frame_dump_attr(vi_pipe, &dump_attr) == TD_SUCCESS) {
            for (d = 0; d < 2; d++) { /* 2: dump twice, 1s apart */
                ot_video_frame_info frame;
                sleep(1); /* 1s between the two frames */
                if (ss_mpi_vi_get_pipe_frame(vi_pipe, &frame, millsec) == TD_SUCCESS) {
                    td_u64 size = (td_u64)frame.video_frame.stride[0] * frame.video_frame.height;
                    td_void *vir = ss_mpi_sys_mmap(frame.video_frame.phys_addr[0], (td_u32)size);
                    if (vir != NULL) {
                        FILE *fp;
                        (td_void)snprintf_s(path, sizeof(path), sizeof(path) - 1, "/tmp/sc4336_raw_%d.raw", d);
                        fp = fopen(path, "wb");
                        if (fp != NULL) {
                            (td_void)fwrite(vir, 1, size, fp);
                            fclose(fp);
                            if (SAMPLE_VIO_SC4336_DBG) {
                                printf("[raw%d] %ux%u stride=%u fmt=%d compress=%d vfmt=%d -> %s (%.1fMB)\n", d,
                                    frame.video_frame.width, frame.video_frame.height,
                                    frame.video_frame.stride[0], frame.video_frame.pixel_format,
                                    frame.video_frame.compress_mode, frame.video_frame.video_format,
                                    path, size / 1048576.0); /* 1048576: bytes to MB */
                            }
                        }
                        (td_void)ss_mpi_sys_munmap(vir, (td_u32)size);
                    } else if (SAMPLE_VIO_SC4336_DBG) {
                        printf("[raw%d] mmap failed\n", d);
                    }
                    (td_void)ss_mpi_vi_release_pipe_frame(vi_pipe, &frame);
                } else if (SAMPLE_VIO_SC4336_DBG) {
                    printf("[raw%d] get pipe frame failed\n", d);
                }
            }
            dump_attr.enable = TD_FALSE;
            (td_void)ss_mpi_vi_set_pipe_frame_dump_attr(vi_pipe, &dump_attr);
            if (pipe_attr_changed) {
                pipe_attr.compress_mode = OT_COMPRESS_MODE_LINE;
                (td_void)ss_mpi_vi_set_pipe_attr(vi_pipe, &pipe_attr);
            }
        } else if (SAMPLE_VIO_SC4336_DBG) {
            printf("set pipe dump attr failed\n");
        }
    }
#endif /* SAMPLE_VIO_SC4336_DBG */

    sample_get_char();

    sample_vio_stop_venc_and_vo(vpss_grp, grp_num);

start_venc_and_vo_failed:
    sample_vio_stop_vpss(vpss_grp[0]);
start_vpss_failed:
    sample_comm_vi_un_bind_vpss(vi_pipe, vi_chn, vpss_grp[0], vpss_chn);
    sample_comm_vi_stop_vi(&vi_cfg);
start_vi_failed:
    sample_comm_sys_exit();
sys_init_failed:
    return ret;
}

/* case 8: camera preview as v4l2loopback devices; desktop apps open them like
 * any webcam (NV12: video8=RX0 cam, video9=RX1 cam; BGRx: video10/11 for the
 * zero-convert gst preview). Every camera that answers runs, no VO/VENC used.
 * The pipeline (route detect, vi/vpss, loopback writer) lives in
 * sample/common/vio_bridge.c; for desktop use the same bridge is embedded in
 * sample_gfbg (GFBG_CAMERA=1). argv route pins a single camera. */
static td_s32 sample_vio_v4l2_loopback(td_void)
{
    td_s32 ret;
    ot_vi_vpss_mode_type mode_type = OT_VI_OFFLINE_VPSS_OFFLINE;
    ot_vi_video_mode video_mode = OT_VI_VIDEO_MODE_NORM;

    /* only an explicit argv route (./sample_vio 8 [0|1]) pins the bridge to a
     * single camera; the auto-detected value must NOT pin (it would force
     * single-cam and disable the dual-camera mode) */
    sample_vio_bridge_set_route(g_sample_vio_route_pinned ? g_sample_vio_route : -1);

    ret = sample_vio_sys_init_loopback(mode_type, video_mode);
    if (ret != TD_SUCCESS) {
        goto sys_init_failed;
    }

    ret = sample_vio_bridge_start();
    if (ret != TD_SUCCESS) {
        goto bridge_start_failed;
    }

    /* stdin is never read: safe to start via nohup/setsid in the background,
     * exits on SIGINT/SIGTERM via g_sig_flag, or when the bridge died */
    while ((g_sig_flag == 0) && (sample_vio_bridge_is_running() == TD_TRUE)) {
        usleep(200 * 1000); /* 200ms poll, bridge thread does the real work */
    }

    sample_vio_bridge_stop();

bridge_start_failed:
    sample_comm_sys_exit();
sys_init_failed:
    return ret;
}

/* read one sensor register (16bit reg addr, 8bit value) over i2c */
static td_bool sample_vio_i2c_read_reg(td_s32 bus, td_u8 slave_addr, td_u16 reg, td_u8 *val)
{
    td_char dev[16];
    td_u8 buf[2];
    td_s32 fd;
    td_s32 ret;
    td_s32 i;

    (td_void)snprintf_s(dev, sizeof(dev), sizeof(dev) - 1, "/dev/i2c-%d", bus);
    fd = open(dev, O_RDWR);
    if (fd < 0) {
        return TD_FALSE;
    }
    /* 0x0703: I2C_SLAVE, set the 7bit slave address; no answer means the slot is empty */
    if (ioctl(fd, 0x0703, slave_addr) < 0) {
        close(fd);
        return TD_FALSE;
    }
    /* a just-stopped previous instance may leave the sensor busy for a short while */
    buf[0] = (reg >> 8) & 0xff; /* 16bit big endian reg addr */
    buf[1] = reg & 0xff;
    for (i = 0; i < 3; i++) { /* 3: probe retries */
        ret = write(fd, buf, 2);
        if (ret == 2) {
            ret = read(fd, val, 1); /* one byte read, hi35xx controllers do not support smbus quick write */
            if (ret == 1) {
                close(fd);
                return TD_TRUE;
            }
        }
        usleep(100 * 1000); /* 100ms between retries */
    }
    close(fd);

    return TD_FALSE;
}

/* identify the sensor answering on this bus by its chip id register */
static td_bool sample_vio_sensor_detect(td_s32 bus, sample_sns_type *sns_type)
{
    td_u8 id;
    td_u8 id_lo;

    /* sc4336: 7bit 0x30, chip id 0x9c42 at 0x3107/0x3108 (read off the real
     * module). The module has no on-board oscillator — its i2c answers only
     * after MCLK is up (sample already ran, or someone else clocked it), so
     * a cold first probe legitimately misses it and falls through. */
    if (sample_vio_i2c_read_reg(bus, 0x30, 0x3107, &id) && id == 0x9c &&
        sample_vio_i2c_read_reg(bus, 0x30, 0x3108, &id_lo) && id_lo == 0x42) {
        *sns_type = SMARTSENS_SC4336_MIPI_4M_30FPS_10BIT;
        return TD_TRUE;
    }
    /* imx219: 7bit 0x10, chip id 0x0219 at 0x0000/0x0001; the module has a
     * built-in oscillator, so it answers even before this sample powers it */
    if (sample_vio_i2c_read_reg(bus, 0x10, 0x0000, &id) && id == 0x02 &&
        sample_vio_i2c_read_reg(bus, 0x10, 0x0001, &id_lo) && id_lo == 0x19) {
        *sns_type = SONY_IMX219_MIPI_4M_30FPS_12BIT;
        return TD_TRUE;
    }

    return TD_FALSE;
}

static const td_char *sample_vio_sns_type_name(sample_sns_type sns_type)
{
    switch (sns_type) {
        case SMARTSENS_SC4336_MIPI_4M_30FPS_10BIT:
            return "SMARTSENS_SC4336_MIPI_4M_30FPS_10BIT";
        case SONY_IMX219_MIPI_4M_30FPS_12BIT:
            return "SONY_IMX219_MIPI_4M_30FPS_12BIT";
        case HY_S0603_MIPI_8M_30FPS_12BIT:
            return "HY_S0603_MIPI_8M_30FPS_12BIT";
        default:
            return "unknown";
    }
}

/* pick the camera route and identify the sensor: keep the user-specified route,
 * else probe i2c3 (RX0) then i2c0 (RX1) for a known chip id */
static td_void sample_vio_detect_route(td_void)
{
    const td_char *route_desc[2] = {
        "devno=0 lane0/2 divide_mode0 i2c3",
        "devno=2 lane4/6 divide_mode2 i2c0"
    };
    const td_s32 route_bus[2] = {3, 0}; /* i2c3 = MIPI_RX0, i2c0 = MIPI_RX1 */
    sample_sns_type sns_type = g_sample_vio_sns_type;
    td_bool found = TD_FALSE;

    if (g_sample_vio_route != -1) {
        found = sample_vio_sensor_detect(route_bus[g_sample_vio_route], &sns_type);
        if (found) {
            g_sample_vio_sns_type = sns_type;
        }
        printf("camera route: MIPI_RX%d (%s), user-specified\n", g_sample_vio_route, route_desc[g_sample_vio_route]);
        if (found) {
            printf("sensor type: %s (auto by chip id)\n", sample_vio_sns_type_name(g_sample_vio_sns_type));
        } else {
            printf("sensor type: unknown (no known chip answered on this bus, keep default)\n");
        }
        return;
    }

    if (sample_vio_sensor_detect(route_bus[0], &sns_type)) { /* i2c3 = MIPI_RX0 */
        g_sample_vio_route = 0;
        g_sample_vio_sns_type = sns_type;
        found = TD_TRUE;
    } else if (sample_vio_sensor_detect(route_bus[1], &sns_type)) { /* i2c0 = MIPI_RX1 */
        g_sample_vio_route = 1;
        g_sample_vio_sns_type = sns_type;
        found = TD_TRUE;
    } else {
        g_sample_vio_route = 0; /* no answer, fall back to MIPI_RX0 */
        printf("no camera answered on i2c3/i2c0, fall back to MIPI_RX0\n");
    }
    printf("camera route: MIPI_RX%d (%s), auto-detected\n", g_sample_vio_route, route_desc[g_sample_vio_route]);
    if (found) {
        printf("sensor type: %s (auto by chip id)\n", sample_vio_sns_type_name(g_sample_vio_sns_type));
    } else {
        printf("sensor type: unknown (no known chip answered)\n");
    }
}

/* reroute the default (dev0/RX0-shaped) config to the selected camera route */
static td_void sample_vio_apply_rx0_cfg(sample_vi_cfg *vi_cfg)
{
    if (g_sample_vio_route == 1) {
        /* MIPI_RX1: devno=2, lane 4/6, divide mode 2, i2c0 (same as case 8) */
        vi_cfg->mipi_info.divide_mode = LANE_DIVIDE_MODE_2;
        vi_cfg->mipi_info.mipi_dev = 2; /* combo dev 2 */
        vi_cfg->mipi_info.combo_dev_attr.devno = 2;
        vi_cfg->mipi_info.combo_dev_attr.mipi_attr.lane_id[0] = 4; /* MIPI_RX1_D4 */
        vi_cfg->mipi_info.combo_dev_attr.mipi_attr.lane_id[1] = 6; /* MIPI_RX1_D6 */
        vi_cfg->mipi_info.ext_data_type_attr.devno = 2;
        vi_cfg->sns_info.bus_id = 0; /* i2c0 */
        vi_cfg->sns_info.sns_clk_src = 1; /* SENSOR1_CLK: sc4336 has no on-module oscillator */
        vi_cfg->sns_info.sns_rst_src = 1; /* SENSOR1_RSTN */
        vi_cfg->dev_info.vi_dev = 2;
        vi_cfg->bind_pipe.pipe_num = 1;
        vi_cfg->bind_pipe.pipe_id[0] = 0; /* pipe_info[0] follows */
        vi_cfg->grp_info.grp_num = 1;
        vi_cfg->grp_info.fusion_grp[0] = 0;
        vi_cfg->grp_info.fusion_grp_attr[0].pipe_id[0] = 0; /* grp refs pipe0 */
        return;
    }

    /* MIPI_RX0: devno=0, lane 0/2, divide mode 0, i2c3 (same as case 7) */
    vi_cfg->mipi_info.divide_mode = LANE_DIVIDE_MODE_0;
    vi_cfg->mipi_info.mipi_dev = 0; /* combo dev 0 */
    vi_cfg->mipi_info.combo_dev_attr.devno = 0;
    vi_cfg->mipi_info.combo_dev_attr.mipi_attr.lane_id[0] = 0; /* MIPI_RX0_D0 */
    vi_cfg->mipi_info.combo_dev_attr.mipi_attr.lane_id[1] = 2; /* MIPI_RX0_D2 */
    vi_cfg->mipi_info.ext_data_type_attr.devno = 0;
    vi_cfg->sns_info.bus_id = 3; /* i2c3 */
    vi_cfg->sns_info.sns_clk_src = 0;
    vi_cfg->sns_info.sns_rst_src = 0;
    vi_cfg->dev_info.vi_dev = 0;
    vi_cfg->bind_pipe.pipe_num = 1;
    vi_cfg->bind_pipe.pipe_id[0] = 0; /* pipe_info[0] follows */
    vi_cfg->grp_info.grp_num = 1;
    vi_cfg->grp_info.fusion_grp[0] = 0;
    vi_cfg->grp_info.fusion_grp_attr[0].pipe_id[0] = 0; /* grp refs pipe0 */
}

/* imx219 on MIPI_RX0: devno=0, 2 lane (MIPI_RX0_D0/D2 -> lane 0/2), divide mode 0, i2c3 */
static td_s32 sample_vio_rx0_i2c3(td_void)
{
    td_s32 ret;
    ot_vi_vpss_mode_type mode_type = OT_VI_OFFLINE_VPSS_OFFLINE;
    ot_vi_video_mode video_mode = OT_VI_VIDEO_MODE_NORM;
    const ot_vi_pipe vi_pipe = 0;
    const ot_vi_chn vi_chn = 0;
    ot_vpss_grp vpss_grp[1] = {0};
    const td_u32 grp_num = 1;
    const ot_vpss_chn vpss_chn = 0;
    sample_vi_cfg vi_cfg;
    sample_sns_type sns_type;
    ot_size in_size;

    g_sample_vio_route = 0; /* this case pins MIPI_RX0 */

    ret = sample_vio_sys_init(mode_type, video_mode, VB_YUV_ROUTE_CNT, VB_LINEAR_RAW_CNT);
    if (ret != TD_SUCCESS) {
        goto sys_init_failed;
    }

    sns_type = g_sample_vio_sns_type;
    sample_comm_vi_get_size_by_sns_type(sns_type, &in_size);
    sample_comm_vi_get_default_vi_cfg(sns_type, &vi_cfg);
    sample_vio_apply_rx0_cfg(&vi_cfg);

    ret = sample_comm_vi_start_vi(&vi_cfg);
    if (ret != TD_SUCCESS) {
        goto start_vi_failed;
    }

    sample_comm_vi_bind_vpss(vi_pipe, vi_chn, vpss_grp[0], vpss_chn);
    ret = sample_vio_start_vpss(vpss_grp[0], &in_size);
    if (ret != TD_SUCCESS) {
        goto start_vpss_failed;
    }
    ret = sample_vio_start_venc_and_vo(vpss_grp, grp_num, &in_size);
    if (ret != TD_SUCCESS) {
        goto start_venc_and_vo_failed;
    }

    sample_get_char();

    sample_vio_stop_venc_and_vo(vpss_grp, grp_num);

start_venc_and_vo_failed:
    sample_vio_stop_vpss(vpss_grp[0]);
start_vpss_failed:
    sample_comm_vi_un_bind_vpss(vi_pipe, vi_chn, vpss_grp[0], vpss_chn);
    sample_comm_vi_stop_vi(&vi_cfg);
start_vi_failed:
    sample_comm_sys_exit();
sys_init_failed:
    return ret;
}

static td_s32 sample_vio_switch_first_route(sample_sns_type sns_type)
{
    const ot_vi_pipe vi_pipe = 0;
    const ot_vi_chn vi_chn = 0;
    ot_vpss_grp vpss_grp[1] = {0};
    const td_u32 grp_num = 1;
    const ot_vpss_chn vpss_chn = 0;
    sample_vi_cfg vi_cfg;
    ot_size in_size;
    td_s32 ret;

    sample_comm_vi_get_size_by_sns_type(sns_type, &in_size);
    sample_comm_vi_get_default_vi_cfg(sns_type, &vi_cfg);
    sample_vio_apply_rx0_cfg(&vi_cfg);
    ret = sample_comm_vi_start_vi(&vi_cfg);
    if (ret != TD_SUCCESS) {
        goto start_vi_failed;
    }
    sample_comm_vi_bind_vpss(vi_pipe, vi_chn, vpss_grp[0], vpss_chn);
    ret = sample_vio_start_vpss(vpss_grp[0], &in_size);
    if (ret != TD_SUCCESS) {
        goto start_vpss_failed;
    }
    ret = sample_vio_start_venc_and_vo(vpss_grp, grp_num, &in_size);
    if (ret != TD_SUCCESS) {
        goto start_venc_and_vo_failed;
    }
    sample_get_char();

    sample_vio_stop_venc_and_vo(vpss_grp, grp_num);
start_venc_and_vo_failed:
    sample_vio_stop_vpss(vpss_grp[0]);
start_vpss_failed:
    sample_comm_vi_un_bind_vpss(vi_pipe, vi_chn, vpss_grp[0], vpss_chn);
    if (ret == TD_SUCCESS) {
        sample_comm_vi_mode_switch_stop_vi(&vi_cfg);
    } else {
        sample_comm_vi_stop_vi(&vi_cfg);
    }
start_vi_failed:
    return ret;
}

static td_s32 sample_vio_switch_resolution_route(sample_sns_type sns_type)
{
    const ot_vi_pipe vi_pipe = 0;
    const ot_vi_chn vi_chn = 0;
    ot_vpss_grp vpss_grp[1] = {0};
    const td_u32 grp_num = 1;
    const ot_vpss_chn vpss_chn = 0;
    ot_size in_size;
    sample_vi_cfg vi_cfg;
    td_s32 ret;

    in_size.width = 1920;  // 1920: target width
    in_size.height = 1080; // 1080: target height
    sample_comm_vi_init_vi_cfg(sns_type, &in_size, &vi_cfg);
    sample_vio_apply_rx0_cfg(&vi_cfg);

    ret = sample_comm_vi_mode_switch_start_vi(&vi_cfg, TD_TRUE, &in_size);
    if (ret != TD_SUCCESS) {
        return TD_FAILURE;
    }

    sample_comm_vi_bind_vpss(vi_pipe, vi_chn, vpss_grp[0], vpss_chn);
    ret = sample_vio_start_vpss(vpss_grp[0], &in_size);
    if (ret != TD_SUCCESS) {
        goto start_vpss_failed;
    }

    ret = sample_vio_start_venc_and_vo(vpss_grp, grp_num, &in_size);
    if (ret != TD_SUCCESS) {
        goto start_venc_and_vo_failed;
    }

    sample_get_char();

    sample_vio_stop_venc_and_vo(vpss_grp, grp_num);
start_venc_and_vo_failed:
    sample_vio_stop_vpss(vpss_grp[0]);
start_vpss_failed:
    sample_comm_vi_un_bind_vpss(vi_pipe, vi_chn, vpss_grp[0], vpss_chn);
    sample_comm_vi_stop_vi(&vi_cfg);

    return ret;
}

static td_s32 sample_vio_switch_resolution(td_void)
{
    td_s32 ret;
    td_u32 yuv_cnt, raw_cnt;
    ot_vi_vpss_mode_type mode_type = OT_VI_ONLINE_VPSS_OFFLINE;
    ot_vi_video_mode video_mode = OT_VI_VIDEO_MODE_NORM;
    sample_sns_type sns_type = g_sample_vio_sns_type;

    sample_vio_get_vi_vpss_mode(&mode_type, &video_mode, &yuv_cnt, &raw_cnt, TD_TRUE);
    ret = sample_vio_sys_init(mode_type, video_mode, yuv_cnt, raw_cnt);
    if (ret != TD_SUCCESS) {
        return ret;
    }

    ret = sample_vio_switch_first_route(sns_type);
    if (ret != TD_SUCCESS) {
        sample_comm_sys_exit();
        return ret;
    }

    ret = sample_vio_switch_resolution_route(sns_type);
    sample_comm_sys_exit();
    return ret;
}

static td_void sample_vio_set_dis_en(ot_vi_pipe vi_pipe, ot_vi_chn vi_chn, td_bool enable)
{
    td_s32 ret;
    ot_dis_cfg dis_cfg = {0};
    ot_dis_attr dis_attr = {0};

    dis_cfg.motion_level  = OT_DIS_MOTION_LEVEL_NORM;
    dis_cfg.crop_ratio    = 80; /* 80 sample crop  ratio */
    dis_cfg.buf_num       = 10; /* 10 sample buf   num   */
    dis_cfg.frame_rate    = 30; /* 30 sample frame rate  */
    dis_cfg.camera_steady = TD_FALSE;
    dis_cfg.scale         = TD_TRUE;
    dis_cfg.pdt_type      = OT_DIS_PDT_TYPE_IPC;
    dis_cfg.mode          = OT_DIS_MODE_6_DOF_GME;
    ret = ss_mpi_vi_set_chn_dis_cfg(vi_pipe, vi_chn, &dis_cfg);
    if (ret != TD_SUCCESS) {
        sample_print("set dis config failed.ret:0x%x !\n", ret);
    }

    dis_attr.enable               = enable;
    dis_attr.moving_subject_level = 0;
    dis_attr.rolling_shutter_coef = 0;
    dis_attr.timelag              = 1000;     /* 1000: timelag */
    dis_attr.still_crop           = TD_FALSE;
    dis_attr.hor_limit            = 512;      /* 512  sample hor_limit */
    dis_attr.ver_limit            = 512;      /* 512  sample ver_limit */
    dis_attr.gdc_bypass           = TD_FALSE;
    dis_attr.strength             = 1024;     /* 1024 sample strength  */
    ret = ss_mpi_vi_set_chn_dis_attr(vi_pipe, vi_chn, &dis_attr);
    if (ret != TD_SUCCESS) {
        sample_print("set dis attr failed.ret:0x%x !\n", ret);
    }
}

static td_void sample_vio_set_ldc_en(ot_vi_pipe vi_pipe, ot_vi_chn vi_chn, td_bool enable)
{
    td_s32 ret;
    ot_ldc_attr ldc_attr;

    ldc_attr.enable                       = enable;
    ldc_attr.ldc_version                  = OT_LDC_V1;
    ldc_attr.ldc_v1_attr.aspect           = 0;
    ldc_attr.ldc_v1_attr.x_ratio          = 100; /* 100: x ratio */
    ldc_attr.ldc_v1_attr.y_ratio          = 100; /* 100: y ratio */
    ldc_attr.ldc_v1_attr.xy_ratio         = 100; /* 100: x y ratio */
    ldc_attr.ldc_v1_attr.center_x_offset  = 0;
    ldc_attr.ldc_v1_attr.center_y_offset  = 0;
    ldc_attr.ldc_v1_attr.distortion_ratio = 500; /* 500: distortion ratio */

    ret = ss_mpi_vi_set_chn_ldc_attr(vi_pipe, vi_chn, &ldc_attr);
    if (ret != TD_SUCCESS) {
        sample_print("set ldc attr failed.ret:0x%x !\n", ret);
    }
}

static td_void sample_vio_switch_ldc_dis_en(ot_vi_pipe vi_pipe, ot_vi_chn vi_chn)
{
    printf("please enter any key to enable ldc && dis!\n");
    sample_get_char();

    sample_vio_set_dis_en(vi_pipe, vi_chn, TD_TRUE);
    sample_vio_set_ldc_en(vi_pipe, vi_chn, TD_TRUE);

    printf("please enter any key to disable ldc && dis!\n");
    sample_get_char();

    sample_vio_set_ldc_en(vi_pipe, vi_chn, TD_FALSE);
    sample_vio_set_dis_en(vi_pipe, vi_chn, TD_FALSE);
}

static td_s32 sample_vio_ldc_dis(td_void)
{
    td_s32 ret;
    ot_vi_vpss_mode_type mode_type = OT_VI_OFFLINE_VPSS_OFFLINE;
    ot_vi_video_mode video_mode = OT_VI_VIDEO_MODE_NORM;
    const ot_vi_pipe vi_pipe = 0;
    const ot_vi_chn vi_chn = 0;
    ot_vpss_grp vpss_grp[1] = {0};
    const td_u32 grp_num = 1;
    const ot_vpss_chn vpss_chn = 0;
    sample_vi_cfg vi_cfg;
    sample_sns_type sns_type;
    ot_size in_size;

    ret = sample_vio_sys_init(mode_type, video_mode, VB_YUV_ROUTE_CNT, VB_LINEAR_RAW_CNT);
    if (ret != TD_SUCCESS) {
        goto sys_init_failed;
    }

    sns_type = g_sample_vio_sns_type;
    sample_comm_vi_get_size_by_sns_type(sns_type, &in_size);
    sample_comm_vi_get_default_vi_cfg(sns_type, &vi_cfg);
    sample_vio_apply_rx0_cfg(&vi_cfg);
    ret = sample_comm_vi_start_vi(&vi_cfg);
    if (ret != TD_SUCCESS) {
        goto start_vi_failed;
    }

    sample_comm_vi_bind_vpss(vi_pipe, vi_chn, vpss_grp[0], vpss_chn);
    ret = sample_vio_start_vpss(vpss_grp[0], &in_size);
    if (ret != TD_SUCCESS) {
        goto start_vpss_failed;
    }

    ret = sample_vio_start_venc_and_vo(vpss_grp, grp_num, &in_size);
    if (ret != TD_SUCCESS) {
        goto start_venc_and_vo_failed;
    }

    sample_vio_switch_ldc_dis_en(vi_pipe, vi_chn);
    sample_get_char();

    sample_vio_stop_venc_and_vo(vpss_grp, grp_num);

start_venc_and_vo_failed:
    sample_vio_stop_vpss(vpss_grp[0]);
start_vpss_failed:
    sample_comm_vi_un_bind_vpss(vi_pipe, vi_chn, vpss_grp[0], vpss_chn);
    sample_comm_vi_stop_vi(&vi_cfg);
start_vi_failed:
    sample_comm_sys_exit();
sys_init_failed:
    return ret;
}

static td_void sample_vio_switch_low_delay(ot_vi_pipe vi_pipe, ot_vi_chn vi_chn)
{
    td_s32 ret;
    ot_low_delay_info low_delay_info;

    low_delay_info.enable = TD_TRUE;
    low_delay_info.line_cnt = 300; /* 300: low delay line cnt */
    low_delay_info.one_buf_en = TD_FALSE;

    printf("please enter any key to enable pipe low delay!\n");
    sample_get_char();

    ret = ss_mpi_vi_set_pipe_low_delay_attr(vi_pipe, &low_delay_info);
    if (ret != TD_SUCCESS) {
        sample_print("enable pipe low delay failed!\n");
    }

    printf("please enter any key to disable pipe low delay!\n");
    sample_get_char();

    low_delay_info.enable = TD_FALSE;
    ret = ss_mpi_vi_set_pipe_low_delay_attr(vi_pipe, &low_delay_info);
    if (ret != TD_SUCCESS) {
        sample_print("disable pipe low delay failed!\n");
    }

    printf("please enter any key to enable chn low delay!\n");
    sample_get_char();

    low_delay_info.enable = TD_TRUE;
    ret = ss_mpi_vi_set_chn_low_delay_attr(vi_pipe, vi_chn, &low_delay_info);
    if (ret != TD_SUCCESS) {
        sample_print("enable chn low delay failed!\n");
    }

    printf("please enter any key to disable chn low delay!\n");
    sample_get_char();

    low_delay_info.enable = TD_FALSE;
    ret = ss_mpi_vi_set_chn_low_delay_attr(vi_pipe, vi_chn, &low_delay_info);
    if (ret != TD_SUCCESS) {
        sample_print("disable chn low delay failed!\n");
    }
}

static td_s32 sample_vio_lowdelay(td_void)
{
    td_s32 ret;
    ot_vi_vpss_mode_type mode_type = OT_VI_OFFLINE_VPSS_OFFLINE;
    ot_vi_video_mode video_mode = OT_VI_VIDEO_MODE_NORM;
    const ot_vi_pipe vi_pipe = 0;
    const ot_vi_chn vi_chn = 0;
    ot_vpss_grp vpss_grp[1] = {0};
    const td_u32 grp_num = 1;
    const ot_vpss_chn vpss_chn = 0;
    sample_vi_cfg vi_cfg;
    sample_sns_type sns_type;
    ot_size in_size;

    ret = sample_vio_sys_init(mode_type, video_mode, VB_YUV_ROUTE_CNT, VB_LINEAR_RAW_CNT);
    if (ret != TD_SUCCESS) {
        goto sys_init_failed;
    }

    sns_type = g_sample_vio_sns_type;
    sample_comm_vi_get_size_by_sns_type(sns_type, &in_size);
    sample_comm_vi_get_default_vi_cfg(sns_type, &vi_cfg);
    sample_vio_apply_rx0_cfg(&vi_cfg);
    ret = sample_comm_vi_start_vi(&vi_cfg);
    if (ret != TD_SUCCESS) {
        goto start_vi_failed;
    }

    sample_comm_vi_bind_vpss(vi_pipe, vi_chn, vpss_grp[0], vpss_chn);
    ret = sample_vio_start_vpss(vpss_grp[0], &in_size);
    if (ret != TD_SUCCESS) {
        goto start_vpss_failed;
    }

    ret = sample_vio_start_venc_and_vo(vpss_grp, grp_num, &in_size);
    if (ret != TD_SUCCESS) {
        goto start_venc_and_vo_failed;
    }

    sample_vio_switch_low_delay(vi_pipe, vi_chn);
    sample_get_char();

    sample_vio_stop_venc_and_vo(vpss_grp, grp_num);

start_venc_and_vo_failed:
    sample_vio_stop_vpss(vpss_grp[0]);
start_vpss_failed:
    sample_comm_vi_un_bind_vpss(vi_pipe, vi_chn, vpss_grp[0], vpss_chn);
    sample_comm_vi_stop_vi(&vi_cfg);
start_vi_failed:
    sample_comm_sys_exit();
sys_init_failed:
    return ret;
}

static td_void sample_switch_user_pic(ot_vi_pipe vi_pipe)
{
    td_s32 ret;
    sample_vi_user_pic_type user_pic_type;
    sample_vi_user_frame_info user_frame_info;

    for (user_pic_type = VI_USER_PIC_FRAME; user_pic_type <= VI_USER_PIC_BGCOLOR; user_pic_type++) {
        ret = sample_common_vi_load_user_pic(vi_pipe, user_pic_type, &user_frame_info);
        if (ret != TD_SUCCESS) {
            sample_print("load user pic failed!\n");
            return;
        }

        ret = ss_mpi_vi_set_user_pic(vi_pipe, &user_frame_info.frame_info);
        if (ret != TD_SUCCESS) {
            sample_print("ss_mpi_vi_set_user_pic failed!\n");
        }

        printf("Enter any key to enable user pic!\n");
        sample_get_char();
        ret = ss_mpi_vi_enable_user_pic(vi_pipe);
        if (ret != TD_SUCCESS) {
            sample_print("ss_mpi_vi_enable_user_pic failed!\n");
        }

        printf("Enter any key to disable user pic!\n");
        sample_get_char();
        ret = ss_mpi_vi_disable_user_pic(vi_pipe);
        if (ret != TD_SUCCESS) {
            sample_print("ss_mpi_vi_disable_user_pic failed!\n");
        }

        sleep(1);
        sample_common_vi_unload_user_pic(&user_frame_info);
    }
}

static td_s32 sample_vio_user_pic(td_void)
{
    td_s32 ret;
    ot_vi_vpss_mode_type mode_type = OT_VI_OFFLINE_VPSS_OFFLINE;
    ot_vi_video_mode video_mode = OT_VI_VIDEO_MODE_NORM;
    const ot_vi_pipe vi_pipe = 0;
    const ot_vi_chn vi_chn = 0;
    ot_vpss_grp vpss_grp[1] = {0};
    const td_u32 grp_num = 1;
    const ot_vpss_chn vpss_chn = 0;
    sample_vi_cfg vi_cfg;
    sample_sns_type sns_type;
    ot_size in_size;

    ret = sample_vio_sys_init(mode_type, video_mode, VB_YUV_ROUTE_CNT, VB_LINEAR_RAW_CNT);
    if (ret != TD_SUCCESS) {
        goto sys_init_failed;
    }

    sns_type = g_sample_vio_sns_type;
    sample_comm_vi_get_size_by_sns_type(sns_type, &in_size);
    sample_comm_vi_get_default_vi_cfg(sns_type, &vi_cfg);
    sample_vio_apply_rx0_cfg(&vi_cfg);
    ret = sample_comm_vi_start_vi(&vi_cfg);
    if (ret != TD_SUCCESS) {
        goto start_vi_failed;
    }

    sample_comm_vi_bind_vpss(vi_pipe, vi_chn, vpss_grp[0], vpss_chn);
    ret = sample_vio_start_vpss(vpss_grp[0], &in_size);
    if (ret != TD_SUCCESS) {
        goto start_vpss_failed;
    }

    ret = sample_vio_start_venc_and_vo(vpss_grp, grp_num, &in_size);
    if (ret != TD_SUCCESS) {
        goto start_venc_and_vo_failed;
    }

    sample_switch_user_pic(vi_pipe);
    sample_get_char();

    sample_vio_stop_venc_and_vo(vpss_grp, grp_num);

start_venc_and_vo_failed:
    sample_vio_stop_vpss(vpss_grp[0]);
start_vpss_failed:
    sample_comm_vi_un_bind_vpss(vi_pipe, vi_chn, vpss_grp[0], vpss_chn);
    sample_comm_vi_stop_vi(&vi_cfg);
start_vi_failed:
    sample_comm_sys_exit();
sys_init_failed:
    return ret;
}

/* in_sizes: one size per grp, same order as vpss_grp (pipe i binds grp i) */
static td_s32 sample_vio_start_multi_vi_vpss(sample_vi_cfg *vi_cfg, ot_vpss_grp *vpss_grp,
                                             td_s32 dev_num, td_s32 grp_num, const ot_size *in_sizes)
{
    td_s32 ret;
    td_s32 i, j;

    if (dev_num != grp_num) {
        return TD_FAILURE;
    }

    for (i = 0; i < dev_num; i++) {
        ret = sample_comm_vi_start_vi(&vi_cfg[i]);
        if (ret != TD_SUCCESS) {
        goto start_vi_failed;
        }
    }

    for (i = 0; i < grp_num; i++) {
        sample_comm_vi_bind_vpss(i, 0, vpss_grp[i], 0);
    }

    for (i = 0; i < grp_num; i++) {
        ret = sample_vio_start_vpss(vpss_grp[i], &in_sizes[i]);
        if (ret != TD_SUCCESS) {
            goto start_vpss_failed;
        }
    }

    return TD_SUCCESS;

start_vpss_failed:
    for (j = i - 1; j >= 0; j--) {
        sample_vio_stop_vpss(vpss_grp[j]);
    }

    for (i = 0; i < grp_num; i++) {
        sample_comm_vi_un_bind_vpss(i, 0, vpss_grp[i], 0);
    }

start_vi_failed:
    for (j = i - 1; j >= 0; j--) {
        sample_comm_vi_stop_vi(&vi_cfg[j]);
    }

    return TD_FAILURE;
}

/* Set pin_mux i2c2 & i2c5 & sensor0 & sensor1 & MIPI0 & MIPI1 before using this sample! */
static td_s32 sample_vio_two_sensor(td_void)
{
    td_s32 ret;
    ot_vi_vpss_mode_type mode_type = OT_VI_OFFLINE_VPSS_OFFLINE;
    ot_vi_video_mode video_mode = OT_VI_VIDEO_MODE_NORM;
    ot_vi_pipe vi_pipe[2] = {0, 1}; /* 2 pipe */
    const ot_vi_chn vi_chn = 0;
    ot_vpss_grp vpss_grp[2] = {0, 1}; /* 2 vpss grp */
    const td_u32 grp_num = 2; /* 2 vpss grp */
    const ot_vpss_chn vpss_chn = 0;
    sample_vi_cfg vi_cfg[2];
    sample_sns_type sns_type = g_sample_vio_sns_type;
    ot_size in_size;
    ot_size in_sizes[2]; /* 2: one per grp, both sensors are the same type here */

    ret = sample_vio_sys_init(mode_type, video_mode, VB_DOUBLE_YUV_CNT, VB_WDR_RAW_CNT);
    if (ret != TD_SUCCESS) {
        goto sys_init_failed;
    }

    sample_vi_get_two_sensor_vi_cfg(sns_type, &vi_cfg[0], &vi_cfg[1]);
    sample_comm_vi_get_size_by_sns_type(sns_type, &in_size);
    in_sizes[0] = in_size;
    in_sizes[1] = in_size;
    ret = sample_vio_start_multi_vi_vpss(vi_cfg, vpss_grp, 2, 2, in_sizes);  /* start 2 route */
    if (ret != TD_SUCCESS) {
        goto start_vi_vpss_failed;
    }

    ret = sample_vio_start_venc_and_vo(vpss_grp, grp_num, in_sizes);
    if (ret != TD_SUCCESS) {
        goto start_venc_and_vo_failed;
    }

    sample_get_char();

    sample_vio_stop_venc_and_vo(vpss_grp, grp_num);

start_venc_and_vo_failed:
    sample_vio_stop_vpss(vpss_grp[0]);
    sample_vio_stop_vpss(vpss_grp[1]);
    sample_comm_vi_un_bind_vpss(vi_pipe[0], vi_chn, vpss_grp[0], vpss_chn);
    sample_comm_vi_un_bind_vpss(vi_pipe[1], vi_chn, vpss_grp[1], vpss_chn);
    sample_comm_vi_stop_vi(&vi_cfg[0]);
    sample_comm_vi_stop_vi(&vi_cfg[1]);
start_vi_vpss_failed:
    sample_comm_sys_exit();
sys_init_failed:
    return ret;
}

/* imx219 on MIPI_RX0 (devno=0, lane 0/2, i2c3) + sc4336 on MIPI_RX1 (devno=2,
 * lane 4/6, i2c0) dual view; fixed wiring, each pipe runs its own ISP lib and
 * VPSS/VENC work at the sensor's own size (VB pools sized for the bigger one) */
static td_s32 sample_vio_dual_imx219_sc4336(td_void)
{
    td_s32 ret;
    td_s32 i, j;
    ot_vi_vpss_mode_type mode_type = OT_VI_OFFLINE_VPSS_OFFLINE;
    ot_vi_video_mode video_mode = OT_VI_VIDEO_MODE_NORM;
    ot_vi_pipe vi_pipe[2] = {0, 1}; /* 2 pipe: pipe0=MIPI_RX0, pipe1=MIPI_RX1 */
    const ot_vi_chn vi_chn = 0;
    ot_vpss_grp vpss_grp[2] = {0, 1}; /* 2 vpss grp */
    const td_u32 grp_num = 2; /* 2 vpss grp */
    const ot_vpss_chn vpss_chn = 0;
    sample_vi_cfg vi_cfg[2];
    ot_size in_sizes[2]; /* 2: one per grp, [0]=imx219 [1]=sc4336 */

    /* VB pools sized for imx219 (3280x2464), the bigger of the two sensors */
    ret = sample_vio_sys_init_size(mode_type, video_mode, VB_DOUBLE_YUV_CNT, VB_LINEAR_RAW_CNT,
        SONY_IMX219_MIPI_4M_30FPS_12BIT);
    if (ret != TD_SUCCESS) {
        goto sys_init_failed;
    }

    /* pipe0: imx219 on MIPI_RX0, devno=0, lane 0/2, i2c3 */
    sample_comm_vi_get_default_vi_cfg(SONY_IMX219_MIPI_4M_30FPS_12BIT, &vi_cfg[0]);
    g_sample_vio_route = 0; /* pin RX0 for pipe0 */
    sample_vio_apply_rx0_cfg(&vi_cfg[0]);
    /* divide_mode 是 MIPI RX 全局 lane 分割, 两组 cfg 必须一致, 统一为 mode2 */
    vi_cfg[0].mipi_info.divide_mode = LANE_DIVIDE_MODE_2;

    /* pipe1: sc4336 on MIPI_RX1 (default attr is already devno=2, lane 4/6), i2c0 */
    sample_comm_vi_get_default_vi_cfg(SMARTSENS_SC4336_MIPI_4M_30FPS_10BIT, &vi_cfg[1]);
    vi_cfg[1].sns_info.bus_id = 0; /* i2c0 */
    vi_cfg[1].sns_info.sns_clk_src = 1; /* SENSOR1_CLK: sc4336 has no on-module oscillator */
    vi_cfg[1].sns_info.sns_rst_src = 1; /* SENSOR1_RSTN */
    vi_cfg[1].mipi_info.divide_mode = LANE_DIVIDE_MODE_2;
    vi_cfg[1].mipi_info.mipi_dev = 2; /* combo dev 2 */
    vi_cfg[1].mipi_info.combo_dev_attr.devno = 2;
    vi_cfg[1].mipi_info.ext_data_type_attr.devno = 2;
    vi_cfg[1].dev_info.vi_dev = 2;
    vi_cfg[1].bind_pipe.pipe_num = 1;
    vi_cfg[1].bind_pipe.pipe_id[0] = 1; /* pipe_info[0] follows */
    vi_cfg[1].grp_info.grp_num = 1;
    vi_cfg[1].grp_info.fusion_grp[0] = 1;
    vi_cfg[1].grp_info.fusion_grp_attr[0].pipe_id[0] = 1;

    sample_comm_vi_get_size_by_sns_type(SONY_IMX219_MIPI_4M_30FPS_12BIT, &in_sizes[0]);
    sample_comm_vi_get_size_by_sns_type(SMARTSENS_SC4336_MIPI_4M_30FPS_10BIT, &in_sizes[1]);

    for (i = 0; i < (td_s32)grp_num; i++) {
        ret = sample_comm_vi_start_vi(&vi_cfg[i]);
        if (ret != TD_SUCCESS) {
            goto start_vi_failed;
        }
    }

    for (i = 0; i < (td_s32)grp_num; i++) {
        sample_comm_vi_bind_vpss(vi_pipe[i], vi_chn, vpss_grp[i], vpss_chn);
    }

    for (i = 0; i < (td_s32)grp_num; i++) {
        ret = sample_vio_start_vpss(vpss_grp[i], &in_sizes[i]);
        if (ret != TD_SUCCESS) {
            goto start_vpss_failed;
        }
    }

    ret = sample_vio_start_venc_and_vo(vpss_grp, grp_num, in_sizes);
    if (ret != TD_SUCCESS) {
        goto start_venc_and_vo_failed;
    }

    sample_get_char();

    sample_vio_stop_venc_and_vo(vpss_grp, grp_num);

start_venc_and_vo_failed:
    for (i = 0; i < (td_s32)grp_num; i++) {
        sample_vio_stop_vpss(vpss_grp[i]);
        sample_comm_vi_un_bind_vpss(vi_pipe[i], vi_chn, vpss_grp[i], vpss_chn);
        sample_comm_vi_stop_vi(&vi_cfg[i]);
    }
    goto sys_exit_failed;
start_vpss_failed:
    for (j = i - 1; j >= 0; j--) {
        sample_vio_stop_vpss(vpss_grp[j]);
    }
    for (i = 0; i < (td_s32)grp_num; i++) {
        sample_comm_vi_un_bind_vpss(vi_pipe[i], vi_chn, vpss_grp[i], vpss_chn);
        sample_comm_vi_stop_vi(&vi_cfg[i]);
    }
    goto sys_exit_failed;
start_vi_failed:
    for (j = i - 1; j >= 0; j--) {
        sample_comm_vi_stop_vi(&vi_cfg[j]);
    }
sys_exit_failed:
    sample_comm_sys_exit();
sys_init_failed:
    return ret;
}

static td_void sample_vio_usage(char *prg_name)
{
    printf("usage : %s <index> [rx] [vo] \n", prg_name);
    printf("rx    : camera route, 0: MIPI_RX0(i2c3) 1: MIPI_RX1(i2c0), default auto-detect.\n");
    printf("vo    : HDMI output timing, 30: 1080P30(default) 60: 1080P60.\n");
    printf("index:\n");
    printf("    (0) all mode route          :vi linear(Online/Offline) -> vpss(Online/Offline) -> venc && vo.\n");
    printf("    (1) ldc & dis               :vi ldc & dis -> vpss -> venc && vo.\n");
    printf("    (2) low delay               :vi(pipe & chn lowdelay) -> vpss(lowdelay) -> venc && vo.\n");
    printf("    (3) user pic                :vi user pic (offline) -> vpss -> venc && vo.\n");
    printf("    (4) two imx219 sensor       :vi two imx219 (offline) -> vpss -> venc && vo.\n");
    printf("    (5) imx219+sc4336 dual      :vi imx219 rx0 + sc4336 rx1 (offline) -> vpss -> venc && vo.\n");
    printf("    (6) switch resolution       :vi 4K switch to FHD -> vpss -> venc && vo.\n");
    printf("    (7) rx0 (auto, imx219)      :vi(devno=0 lane0/2 divide_mode0 i2c3) -> vpss -> venc && vo.\n");
    printf("    (8) rx1 (auto, imx219)      :vi(devno=2 lane4/6 divide_mode2 i2c0) -> vpss -> venc && vo.\n");
    printf("    (9) sc4336 rx1 (fixed)      :vi(devno=2 lane4/6 divide_mode2 i2c0) -> vpss -> venc && vo.\n");
    printf("    (10) v4l2 loopback preview  :all cameras -> vpss(NV12 1080p) -> video8/9(nv12)+video10/11(bgrx),\n");
    printf("                                  rx pins one camera, no vo/venc.\n");
    printf("sensor type is auto-identified by chip id at startup (imx219 / sc4336).\n");
}

static td_void sample_vio_handle_sig(td_s32 signo)
{
    if (signo == SIGINT || signo == SIGTERM) {
        g_sig_flag = 1;
    }
}

static td_void sample_register_sig_handler(td_void (*sig_handle)(td_s32))
{
    struct sigaction sa;

    (td_void)memset_s(&sa, sizeof(struct sigaction), 0, sizeof(struct sigaction));
    sa.sa_handler = sig_handle;
    sa.sa_flags = 0;
    sigaction(SIGINT, &sa, TD_NULL);
    sigaction(SIGTERM, &sa, TD_NULL);
}

static td_s32 sample_vio_execute_case(td_u32 case_index)
{
    td_s32 ret;

    switch (case_index) {
        case 0: /* 0 all mode route */
            ret = sample_vio_all_mode();
            break;
        case 1: /* 1 ldc and dis */
            ret = sample_vio_ldc_dis();
            break;
        case 2: /* 2 low delay */
            ret = sample_vio_lowdelay();
            break;
        case 3: /* 3 user pic */
            ret = sample_vio_user_pic();
            break;
        case 4: /* 4 two sensor (both same auto-detected type, e.g. two imx219) */
            ret = sample_vio_two_sensor();
            break;
        case 5: /* 5 imx219 on MIPI_RX0 + sc4336 on MIPI_RX1 dual view (fixed wiring) */
            ret = sample_vio_dual_imx219_sc4336();
            break;
        case 6: /* 6 switch resolution */
            ret = sample_vio_switch_resolution();
            break;
        case 7: /* 7 imx219 on MIPI_RX0 (devno=0, lane 0/2, divide mode 0, i2c3) */
            ret = sample_vio_rx0_i2c3();
            break;
        case 8: /* 8 imx219 on MIPI_RX1 (devno=2, lane 4/6, divide mode 2) */
            ret = sample_vio_rx1_mode2();
            break;
        case 9: /* 9 sc4336 on MIPI_RX1 (devno=2, lane 4/6, divide mode 2, i2c0) */
            ret = sample_vio_sc4336_rx1_mode2();
            break;
        case 10: /* 10 v4l2 loopback preview (desktop apps read the loopback devices) */
            ret = sample_vio_v4l2_loopback();
            break;
        default:
            ret = TD_FAILURE;
            break;
    }

    return ret;
}


static td_s32 sample_vio_msg_proc_vb_pool_share(td_s32 pid)
{
    td_s32 ret;
    td_u32 i;
    td_bool isp_states[OT_VI_MAX_PIPE_NUM];
#ifndef SAMPLE_MEM_SHARE_ENABLE
    ot_vb_common_pools_id pools_id = {0};

    if (ss_mpi_vb_get_common_pool_id(&pools_id) != TD_SUCCESS) {
        sample_print("get common pool_id failed!\n");
        return TD_FAILURE;
    }

    for (i = 0; i < pools_id.pool_cnt; ++i) {
        if (ss_mpi_vb_pool_share(pools_id.pool[i], pid) != TD_SUCCESS) {
            sample_print("vb pool share failed!\n");
            return TD_FAILURE;
        }
    }
#endif
    ret = sample_comm_vi_get_isp_run_state(isp_states, OT_VI_MAX_PIPE_NUM);
    if (ret != TD_SUCCESS) {
        sample_print("get isp states fail\n");
        return TD_FAILURE;
    }

    for (i = 0; i < OT_VI_MAX_PIPE_NUM; i++) {
        if (!isp_states[i]) {
            continue;
        }
        ret = ss_mpi_isp_mem_share(i, pid);
        if (ret != TD_SUCCESS) {
            sample_print("ss_mpi_isp_mem_share vi_pipe %d, pid %d fail\n", i, pid);
        }
    }

    return TD_SUCCESS;
}

static td_void sample_vio_msg_proc_vb_pool_unshare(td_s32 pid)
{
    td_s32 ret;
    td_u32 i;
    td_bool isp_states[OT_VI_MAX_PIPE_NUM];
#ifndef SAMPLE_MEM_SHARE_ENABLE
    ot_vb_common_pools_id pools_id = {0};
    if (ss_mpi_vb_get_common_pool_id(&pools_id) == TD_SUCCESS) {
        for (i = 0; i < pools_id.pool_cnt; ++i) {
            ret = ss_mpi_vb_pool_unshare(pools_id.pool[i], pid);
            if (ret != TD_SUCCESS) {
                sample_print("ss_mpi_vb_pool_unshare vi_pipe %d, pid %d fail\n", pools_id.pool[i], pid);
            }
        }
    }
#endif
    ret = sample_comm_vi_get_isp_run_state(isp_states, OT_VI_MAX_PIPE_NUM);
    if (ret != TD_SUCCESS) {
        sample_print("get isp states fail\n");
        return;
    }

    for (i = 0; i < OT_VI_MAX_PIPE_NUM; i++) {
        if (!isp_states[i]) {
            continue;
        }
        ret = ss_mpi_isp_mem_unshare(i, pid);
        if (ret != TD_SUCCESS) {
            sample_print("ss_mpi_isp_mem_unshare vi_pipe %d, pid %d fail\n", i, pid);
        }
    }
}

static td_s32 sample_vio_ipc_msg_proc(const sample_ipc_msg_req_buf *msg_req_buf,
    td_bool *is_need_fb, sample_ipc_msg_res_buf *msg_res_buf)
{
    td_s32 ret;

    if (msg_req_buf == TD_NULL || is_need_fb == TD_NULL) {
        return TD_FAILURE;
    }

    /* need feedback default */
    *is_need_fb = TD_TRUE;

    switch ((sample_msg_type)msg_req_buf->msg_type) {
        case SAMPLE_MSG_TYPE_VB_POOL_SHARE_REQ: {
            if (msg_res_buf == TD_NULL) {
                return TD_FAILURE;
            }
            ret = sample_vio_msg_proc_vb_pool_share(msg_req_buf->msg_data.pid);
            msg_res_buf->msg_type = SAMPLE_MSG_TYPE_VB_POOL_SHARE_RES;
            msg_res_buf->msg_data.is_req_success = (ret == TD_SUCCESS) ? TD_TRUE : TD_FALSE;
            break;
        }
        case SAMPLE_MSG_TYPE_VB_POOL_UNSHARE_REQ: {
            if (msg_res_buf == TD_NULL) {
                return TD_FAILURE;
            }
            sample_vio_msg_proc_vb_pool_unshare(msg_req_buf->msg_data.pid);
            msg_res_buf->msg_type = SAMPLE_MSG_TYPE_VB_POOL_UNSHARE_RES;
            msg_res_buf->msg_data.is_req_success = TD_TRUE;
            break;
        }
        default: {
            printf("unsupported msg type(%ld)!\n", msg_req_buf->msg_type);
            return TD_FAILURE;
        }
    }
    return TD_SUCCESS;
}

#ifdef __LITEOS__
td_s32 app_main(td_s32 argc, td_char *argv[])
#else
td_s32 main(td_s32 argc, td_char *argv[])
#endif
{
    td_s32 ret;
    td_u32 index;

    if (argc != 2 && argc != 3 && argc != 4) { /* 2/3/4:arg num, argv[2]: camera route 0/1, argv[3]: vo timing 30/60 */
        sample_vio_usage(argv[0]);
        return TD_FAILURE;
    }

    if (!strncmp(argv[1], "-h", 2)) { /* 2:arg num */
        sample_vio_usage(argv[0]);
        return TD_FAILURE;
    }

    if (strlen(argv[1]) > 2 || strlen(argv[1]) <= 0 || !check_digit(argv[1][0]) || /* 2:arg len */
        (strlen(argv[1]) == 2 && (!check_digit(argv[1][1]) || argv[1][0] == '0'))) { /* 2:arg len */
        sample_vio_usage(argv[0]);
        return TD_FAILURE;
    }

#ifndef __LITEOS__
    sample_register_sig_handler(sample_vio_handle_sig);
#endif

    if (sample_ipc_server_init(sample_vio_ipc_msg_proc) != TD_SUCCESS) {
        printf("sample_ipc_server_init failed!!!\n");
    }

#ifdef CONFIG_USER_SPACE
    SDK_init();
#endif

    if (argc >= 3) { /* 3:arg num */
        if (strlen(argv[2]) != 1 || !check_digit(argv[2][0]) || argv[2][0] > '1') { /* route: 0/1 only */
            sample_vio_usage(argv[0]);
            return TD_FAILURE;
        }
        g_sample_vio_route = argv[2][0] - '0'; /* 0: MIPI_RX0(i2c3), 1: MIPI_RX1(i2c0) */
        g_sample_vio_route_pinned = TD_TRUE;
    }
    if (argc == 4) { /* 4:arg num */
        if ((strcmp(argv[3], "30") != 0) && (strcmp(argv[3], "60") != 0)) { /* vo timing: 30/60 only */
            sample_vio_usage(argv[0]);
            return TD_FAILURE;
        }
        g_vo_cfg.intf_sync = (argv[3][0] == '6') ? OT_VO_OUT_1080P60 : OT_VO_OUT_1080P30;
    }
    index = atoi(argv[1]);
    /* 固定路由 case 在探测前预置, 避免 detect_route 误报 auto-detected 路由 */
    if (index == 7) {
        g_sample_vio_route = 0; /* case 7 pins MIPI_RX0 */
    } else if (index == 8 || index == 9) {
        g_sample_vio_route = 1; /* case 8/9 pin MIPI_RX1 */
    }
    sample_vio_detect_route();

    ret = sample_vio_execute_case(index);
    if ((ret == TD_SUCCESS) && (g_sig_flag == 0)) {
        printf("\033[0;32mprogram exit normally!\033[0;39m\n");
    } else {
        printf("\033[0;31mprogram exit abnormally!\033[0;39m\n");
    }

    sample_ipc_server_deinit();

#ifdef CONFIG_USER_SPACE
    SDK_exit();
#endif

#ifdef __LITEOS__
    return ret;
#else
    exit(ret);
#endif
}
