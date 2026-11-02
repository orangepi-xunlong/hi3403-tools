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

/* v4l2 loopback camera bridge, shared by sample_vio(case 8) and sample_gfbg.
 * Pipeline: vi(offline) -> vpss grp0/chn0 (NV12 1080p, grp crop 16:9, depth 2, no VO/VENC)
 *     -> ss_mpi_vpss_get_chn_frame -> mmap -> write(/dev/video9).
 * The caller owns the MPP sys/vb lifecycle (sys_init with the pools from
 * sample_vio_bridge_get_vb_config, sys_exit after bridge stop). */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <pthread.h>
#include <fcntl.h>
#include <errno.h>
#include <time.h>
#include <sys/ioctl.h>
#include <sys/syscall.h>
#include <linux/videodev2.h>
#ifdef __ARM_NEON
#include <arm_neon.h>
#endif

#include "sample_comm.h"
#include "securec.h"
#include "vio_bridge.h"

/* per-camera loopback devices. NV12 twins come first in the device numbering:
 * generic v4l2 apps (cheese etc) enumerate from the lowest node and cannot all
 * handle BGRx, while gst software conversion would burn a core in each of them
 * - so BGRx (the zero-convert gst preview, consumed by camera-preview) lives
 * on the higher nodes. Both sockets can be active at the same time. */
#define V4L2_NV12_DEV(cam)    ((cam) == 0 ? "/dev/video8" : "/dev/video9")
#define V4L2_BGRX_DEV(cam)    ((cam) == 0 ? "/dev/video10" : "/dev/video11")
#define V4L2_PREVIEW_WIDTH    1920          /* preview size (16:9, even) */
#define V4L2_PREVIEW_HEIGHT   1080
#define VB_PREVIEW_CNT        6             /* preview chn vb blocks per cam: depth 2 + margin */
#define BRIDGE_CAM_CNT        2

/* camera route: 0 = MIPI_RX0(i2c3, lane 0/2), 1 = MIPI_RX1(i2c0, lane 4/6).
 * The lane divide mode is a global MIPI RX setting: with both cameras active
 * both cfgs must agree on divide mode 2 (RX0 lane0/2 is a legal mode-2 group,
 * same as the two-sensor sample); route 0 alone keeps the validated mode 0. */
typedef struct {
    td_s32 route;
    sample_sns_type sns_type; /* chip-id probe result; fallback type when unreadable */
    td_bool present; /* sensor answered on the route i2c bus, or route pinned */
    td_bool active;  /* pipeline started successfully */
    sample_vi_cfg vi_cfg;
    ot_vpss_grp grp;
    td_s32 fd_bgrx;  /* zero-convert gst preview device */
    td_s32 fd_nv12;  /* raw NV12 twin for generic v4l2 apps */
    td_u8 *staging;  /* BGRx conversion buffer */
    pthread_t pid;
    volatile td_bool run;
} bridge_cam_t;

static bridge_cam_t g_bridge_cams[BRIDGE_CAM_CNT];
static td_s32 g_bridge_route_pin = -1;      /* argv/env pin: -1 auto, else single-cam */
static td_bool g_bridge_detected = TD_FALSE; /* probe once per process, vb cfg shares it */

/* Persistent frame mappings, keyed by phys addr. The closed lib's
 * mmap_cached/munmap is NOT concurrent-safe: with two camera threads mapping
 * and unmapping frames at the same time one thread's window got torn under
 * the other (SEGV_ACCERR on the last frame page, repro'd on board with a
 * core dump; single-camera modes never race and never crashed). VB blocks
 * cycle through a small fixed set of phys addrs, so map each addr once and
 * keep it for the process lifetime - no per-frame unmap, no race. New maps
 * are serialized by the lock; the hot path (cache hit) only takes it briefly. */
#define BRIDGE_MAP_CACHE_MAX 16
static pthread_mutex_t g_bridge_map_lock = PTHREAD_MUTEX_INITIALIZER;
static struct {
    td_u64 phys;
    td_char *virt;
    td_u32 size;
} g_bridge_map_cache[BRIDGE_MAP_CACHE_MAX];
static td_s32 g_bridge_map_cnt = 0;

static td_char *bridge_map_frame(td_u64 phys, td_u32 size)
{
    td_s32 i;

    pthread_mutex_lock(&g_bridge_map_lock);
    for (i = 0; i < g_bridge_map_cnt; i++) {
        if (g_bridge_map_cache[i].phys == phys && g_bridge_map_cache[i].size == size) {
            pthread_mutex_unlock(&g_bridge_map_lock);
            return g_bridge_map_cache[i].virt;
        }
    }
    if (g_bridge_map_cnt < BRIDGE_MAP_CACHE_MAX) {
        td_char *virt = (td_char *)ss_mpi_sys_mmap_cached(phys, size);
        if (virt != TD_NULL) {
            g_bridge_map_cache[g_bridge_map_cnt].phys = phys;
            g_bridge_map_cache[g_bridge_map_cnt].virt = virt;
            g_bridge_map_cache[g_bridge_map_cnt].size = size;
            g_bridge_map_cnt++;
            pthread_mutex_unlock(&g_bridge_map_lock);
            return virt;
        }
    }
    pthread_mutex_unlock(&g_bridge_map_lock);
    return TD_NULL; /* cache exhausted or map failed: caller skips this frame */
}

/* tear down every cached mapping; only called after all frame threads died */
static td_void bridge_unmap_all(td_void)
{
    td_s32 i;

    pthread_mutex_lock(&g_bridge_map_lock);
    for (i = 0; i < g_bridge_map_cnt; i++) {
        (td_void)ss_mpi_sys_munmap(g_bridge_map_cache[i].virt, g_bridge_map_cache[i].size);
        g_bridge_map_cache[i].virt = TD_NULL;
    }
    g_bridge_map_cnt = 0;
    pthread_mutex_unlock(&g_bridge_map_lock);
}

static td_void bridge_detect_cams(td_void);

td_void sample_vio_bridge_get_vb_config(ot_size *in_size, ot_vb_cfg *vb_cfg)
{
    ot_vb_calc_cfg calc_cfg;
    ot_pic_buf_attr buf_attr;
    ot_size raw_size;
    td_u32 cam_cnt;

    (td_void)in_size; /* raw/vi pool size comes from the detected sensors below */

    /* probe the camera sockets now: sys_init runs before bridge_start, the
     * pool counts must already cover every pipeline that will be started */
    bridge_detect_cams();
    cam_cnt = (g_bridge_cams[0].present ? 1 : 0) + (g_bridge_cams[1].present ? 1 : 0);
    if (cam_cnt == 0) {
        cam_cnt = 1; /* pool sizing needs a non-zero floor */
    }

    /* the raw and vi pools must fit every present camera: with two different
     * sensors (e.g. imx219 4:3 3280x2464 and sc4336 16:9 2560x1440) take the
     * larger frame; the 12bpp/raw-line pool layout also holds a 10bit sensor */
    sample_comm_vi_get_size_by_sns_type(g_bridge_cams[0].sns_type, &raw_size);
    if (g_bridge_cams[1].present == TD_TRUE) {
        ot_size s1;
        sample_comm_vi_get_size_by_sns_type(g_bridge_cams[1].sns_type, &s1);
        if ((td_u32)s1.width * s1.height > (td_u32)raw_size.width * raw_size.height) {
            raw_size = s1;
        }
    }

    (td_void)memset_s(vb_cfg, sizeof(ot_vb_cfg), 0, sizeof(ot_vb_cfg));
    vb_cfg->max_pool_cnt = 128; /* 128 blks */

    /* preview pool: NV12 1080p, uncompressed */
    buf_attr.width         = V4L2_PREVIEW_WIDTH;
    buf_attr.height        = V4L2_PREVIEW_HEIGHT;
    buf_attr.align         = OT_DEFAULT_ALIGN;
    buf_attr.bit_width     = OT_DATA_BIT_WIDTH_8;
    buf_attr.pixel_format  = OT_PIXEL_FORMAT_YUV_SEMIPLANAR_420;
    buf_attr.compress_mode = OT_COMPRESS_MODE_NONE;
    ot_common_get_pic_buf_cfg(&buf_attr, &calc_cfg);
    vb_cfg->common_pool[0].blk_size = calc_cfg.vb_size;
    vb_cfg->common_pool[0].blk_cnt  = VB_PREVIEW_CNT * cam_cnt;

    /* raw pool: raw12bpp + compress_line, one ring per isp pipe */
    buf_attr.width         = raw_size.width;
    buf_attr.height        = raw_size.height;
    buf_attr.align         = OT_DEFAULT_ALIGN;
    buf_attr.bit_width     = OT_DATA_BIT_WIDTH_8;
    buf_attr.pixel_format  = OT_PIXEL_FORMAT_RGB_BAYER_12BPP;
    buf_attr.compress_mode = OT_COMPRESS_MODE_LINE;
    ot_common_get_pic_buf_cfg(&buf_attr, &calc_cfg);
    vb_cfg->common_pool[1].blk_size = calc_cfg.vb_size;
    vb_cfg->common_pool[1].blk_cnt  = 5 * cam_cnt; /* 5: raw ring per cam */

    /* vi chn output pool: the offline vi->vpss bind carries full-size NV12
     * frames (chn compress NONE, see sample_comm_vi.c) through the common
     * pool; the small preview pool cannot hold them */
    buf_attr.width         = raw_size.width;
    buf_attr.height        = raw_size.height;
    buf_attr.align         = OT_DEFAULT_ALIGN;
    buf_attr.bit_width     = OT_DATA_BIT_WIDTH_8;
    buf_attr.pixel_format  = OT_PIXEL_FORMAT_YUV_SEMIPLANAR_420;
    buf_attr.compress_mode = OT_COMPRESS_MODE_NONE;
    ot_common_get_pic_buf_cfg(&buf_attr, &calc_cfg);
    vb_cfg->common_pool[2].blk_size = calc_cfg.vb_size;
    vb_cfg->common_pool[2].blk_cnt  = 4 * cam_cnt; /* 4: vi chn ring per cam */
}

/* read one sensor register (16bit reg addr, 8bit value) over i2c */
static td_bool bridge_i2c_read_reg(td_s32 bus, td_u8 slave_addr, td_u16 reg, td_u8 *val)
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

/* identify the sensor on a route bus by chip id (same method as the
 * sample_vio route detect): sc4336 (7bit 0x30, id 0x9c42@0x3107/8) or imx219
 * (7bit 0x10, id 0x0219@0x0000/1). Note the sc4336 module has no on-board
 * oscillator: its i2c answers only once MCLK is up, so a cold first probe
 * legitimately misses it - pin the route or set GFBG_CAMERA_SNS then. */
static td_bool bridge_sensor_detect(td_s32 bus, sample_sns_type *sns_type)
{
    td_u8 id;
    td_u8 id_lo;

    if (bridge_i2c_read_reg(bus, 0x30, 0x3107, &id) && id == 0x9c &&
        bridge_i2c_read_reg(bus, 0x30, 0x3108, &id_lo) && id_lo == 0x42) {
        *sns_type = SMARTSENS_SC4336_MIPI_4M_30FPS_10BIT;
        return TD_TRUE;
    }
    if (bridge_i2c_read_reg(bus, 0x10, 0x0000, &id) && id == 0x02 &&
        bridge_i2c_read_reg(bus, 0x10, 0x0001, &id_lo) && id_lo == 0x19) {
        *sns_type = SONY_IMX219_MIPI_4M_30FPS_12BIT;
        return TD_TRUE;
    }

    return TD_FALSE;
}

static const td_char *bridge_sns_name(sample_sns_type sns_type)
{
    if (sns_type == SMARTSENS_SC4336_MIPI_4M_30FPS_10BIT) {
        return "sc4336";
    }
    if (sns_type == SONY_IMX219_MIPI_4M_30FPS_12BIT) {
        return "imx219";
    }
    return "unknown";
}

/* type used when the chip id cannot be read (pinned slot, cold sc4336 with no
 * MCLK yet): GFBG_CAMERA_SNS=sc4336 overrides, else the build-time default */
static sample_sns_type bridge_fallback_sns_type(td_void)
{
    const char *env = getenv("GFBG_CAMERA_SNS");

    if (env != TD_NULL && strcmp(env, "sc4336") == 0) {
        return SMARTSENS_SC4336_MIPI_4M_30FPS_10BIT;
    }
    return SENSOR0_TYPE;
}

/* pin a single camera route before start: 0 = only MIPI_RX0, 1 = only MIPI_RX1,
 * -1 = auto (both cameras when both answer). gfbg cannot pass argv, it uses
 * the GFBG_CAMERA_ROUTE env (read at detect time). */
td_void sample_vio_bridge_set_route(td_s32 route)
{
    if (route == 0 || route == 1 || route == -1) {
        g_bridge_route_pin = route;
    }
}

static td_void bridge_detect_cams(td_void)
{
    const char *env = getenv("GFBG_CAMERA_ROUTE"); /* "0"/"1", unset: probe */
    td_s32 i;

    if (g_bridge_detected) {
        return;
    }
    for (i = 0; i < BRIDGE_CAM_CNT; i++) {
        g_bridge_cams[i].route = i;
        g_bridge_cams[i].active = TD_FALSE;
        g_bridge_cams[i].grp = (ot_vpss_grp)i; /* grp index follows the route, like the two-sensor sample */
        g_bridge_cams[i].fd_bgrx = -1;
        g_bridge_cams[i].fd_nv12 = -1;
    }

    if (env != TD_NULL && env[0] >= '0' && env[0] <= '1' && env[1] == '\0') {
        g_bridge_route_pin = env[0] - '0';
    }
    if (g_bridge_route_pin != -1) {
        bridge_cam_t *cam = &g_bridge_cams[g_bridge_route_pin];

        cam->present = TD_TRUE;
        printf("bridge: pinned to MIPI_RX%d only (env/argv)\n", g_bridge_route_pin);
    } else {
        td_bool env_forced;
        sample_sns_type forced_type;

        g_bridge_cams[0].present = bridge_sensor_detect(3, &g_bridge_cams[0].sns_type); /* i2c3 = MIPI_RX0 */
        g_bridge_cams[1].present = bridge_sensor_detect(0, &g_bridge_cams[1].sns_type); /* i2c0 = MIPI_RX1 */
        /* a cold sc4336 answers i2c only after its first vi init (no on-module
         * oscillator, case-9 style direct init works).  With GFBG_CAMERA_SNS
         * naming the type, force unreadable slots on: vi start runs the sensor
         * power-up and fails gracefully when the slot is really empty */
        env_forced = (getenv("GFBG_CAMERA_SNS") != TD_NULL);
        if (env_forced == TD_TRUE) {
            forced_type = bridge_fallback_sns_type();
            if (g_bridge_cams[0].present != TD_TRUE) {
                g_bridge_cams[0].present = TD_TRUE;
                g_bridge_cams[0].sns_type = forced_type;
                printf("bridge: cam0 not detected, forcing %s per GFBG_CAMERA_SNS\n", bridge_sns_name(forced_type));
            }
            if (g_bridge_cams[1].present != TD_TRUE) {
                g_bridge_cams[1].present = TD_TRUE;
                g_bridge_cams[1].sns_type = forced_type;
                printf("bridge: cam1 not detected, forcing %s per GFBG_CAMERA_SNS\n", bridge_sns_name(forced_type));
            }
        }
        if (!g_bridge_cams[0].present && !g_bridge_cams[1].present) {
            printf("bridge: no camera answered, trying MIPI_RX0 anyway\n");
            g_bridge_cams[0].present = TD_TRUE; /* fails gracefully at vi start */
        }
    }
    /* a pinned slot ran no probe: resolve its type now (a cold sc4336 may not
     * answer on i2c until MCLK is up, so fall back instead of guessing) */
    for (i = 0; i < BRIDGE_CAM_CNT; i++) {
        bridge_cam_t *cam = &g_bridge_cams[i];
        td_s32 bus = (i == 0) ? 3 : 0; /* i2c3 = MIPI_RX0, i2c0 = MIPI_RX1 */

        if (cam->present != TD_TRUE || cam->sns_type != 0) { /* 0: unresolved (never a probe result) */
            continue;
        }
        if (bridge_sensor_detect(bus, &cam->sns_type) != TD_TRUE) {
            cam->sns_type = bridge_fallback_sns_type();
            printf("bridge: cam%d chip id unreadable, assuming %s\n", i, bridge_sns_name(cam->sns_type));
        }
    }
    printf("bridge: cameras: MIPI_RX0(%s) MIPI_RX1(%s)\n",
        g_bridge_cams[0].present ? "on" : "off",
        g_bridge_cams[1].present ? "on" : "off");
    for (i = 0; i < BRIDGE_CAM_CNT; i++) {
        if (g_bridge_cams[i].present == TD_TRUE) {
            printf("bridge: cam%d sensor %s\n", i, bridge_sns_name(g_bridge_cams[i].sns_type));
        }
    }
    g_bridge_detected = TD_TRUE;
}

static td_void bridge_build_vi_cfg(bridge_cam_t *cam, td_bool dual)
{
    sample_vi_cfg *vi_cfg = &cam->vi_cfg;

    sample_comm_vi_get_default_vi_cfg(cam->sns_type, vi_cfg);
    if (cam->route == 0) {
        /* MIPI_RX0: devno=0, lane0/2, i2c3; divide mode 0 alone, mode 2 dual */
        vi_cfg->mipi_info.divide_mode = dual ? LANE_DIVIDE_MODE_2 : LANE_DIVIDE_MODE_0;
        vi_cfg->mipi_info.mipi_dev = 0; /* combo dev 0 */
        vi_cfg->mipi_info.combo_dev_attr.devno = 0;
        vi_cfg->mipi_info.combo_dev_attr.mipi_attr.lane_id[0] = 0; /* MIPI_RX0_D0 */
        vi_cfg->mipi_info.combo_dev_attr.mipi_attr.lane_id[1] = 2; /* MIPI_RX0_D2 */
        vi_cfg->mipi_info.ext_data_type_attr.devno = 0;
        vi_cfg->sns_info.bus_id = 3; /* i2c3 */
        vi_cfg->sns_info.sns_clk_src = 0;
        vi_cfg->sns_info.sns_rst_src = 0;
        vi_cfg->dev_info.vi_dev = 0;
        vi_cfg->bind_pipe.pipe_id[0] = 0; /* pipe/grp index follows the route */
    } else {
        /* MIPI_RX1: devno=2, lane4/6, divide mode 2, i2c0. Second socket
         * clock/reset = SENSOR1 (sns1=imx219 in load_hi3403 outputs 24MHz),
         * same as the two-sensor sample. If the camera here has no i2c
         * answer, check this clock source choice first. */
        vi_cfg->mipi_info.divide_mode = LANE_DIVIDE_MODE_2;
        vi_cfg->mipi_info.mipi_dev = 2; /* combo dev 2 */
        vi_cfg->mipi_info.combo_dev_attr.devno = 2;
        vi_cfg->mipi_info.ext_data_type_attr.devno = 2;
        vi_cfg->sns_info.bus_id = 0; /* i2c0 */
        vi_cfg->sns_info.sns_clk_src = 1;
        vi_cfg->sns_info.sns_rst_src = 1;
        vi_cfg->dev_info.vi_dev = 2;
        vi_cfg->bind_pipe.pipe_id[0] = 1;
    }
    vi_cfg->bind_pipe.pipe_num = 1;
    /* pipe_info[0] follows bind_pipe.pipe_id[0] */
    vi_cfg->grp_info.grp_num = 1;
    vi_cfg->grp_info.fusion_grp[0] = cam->route;
    vi_cfg->grp_info.fusion_grp_attr[0].pipe_id[0] = cam->route; /* grp refs its pipe */
}

static td_s32 bridge_start_vpss(ot_vpss_grp grp, ot_size *in_size)
{
    ot_vpss_grp_attr grp_attr;
    ot_vpss_chn_attr chn_attr;
    ot_vpss_crop_info crop;
    td_bool chn_enable[OT_VPSS_MAX_PHYS_CHN_NUM] = {TD_TRUE, TD_FALSE, TD_FALSE, TD_FALSE};
    td_s32 ret;

    sample_comm_vpss_get_default_grp_attr(&grp_attr);
    grp_attr.max_width  = in_size->width;
    grp_attr.max_height = in_size->height;
    sample_comm_vpss_get_default_chn_attr(&chn_attr);
    chn_attr.width         = V4L2_PREVIEW_WIDTH;
    chn_attr.height        = V4L2_PREVIEW_HEIGHT;
    chn_attr.depth         = 2; /* 2: user frames for ss_mpi_vpss_get_chn_frame */
    chn_attr.pixel_format  = OT_PIXEL_FORMAT_YUV_SEMIPLANAR_420; /* NV12 -> V4L2_PIX_FMT_NV12 */
    chn_attr.compress_mode = OT_COMPRESS_MODE_NONE;

    ret = sample_common_vpss_start(grp, chn_enable, &grp_attr, &chn_attr, OT_VPSS_MAX_PHYS_CHN_NUM);
    if (ret != TD_SUCCESS) {
        return ret;
    }

    /* the sensor is 4:3 (imx219 3280x2464) while the preview is 16:9; crop the
     * group to the center 16:9 region so scaling to 1080p keeps aspect ratio */
    (td_void)memset_s(&crop, sizeof(crop), 0, sizeof(crop));
    crop.enable    = TD_TRUE;
    crop.crop_mode = OT_COORD_ABS;
    crop.crop_rect.width  = in_size->width;              /* full width */
    crop.crop_rect.height = in_size->width / 16 * 9 / 2 * 2; /* 16:9 height, even */
    if (crop.crop_rect.height > in_size->height) {
        crop.crop_rect.height = in_size->height;         /* input already <= 16:9 */
    }
    crop.crop_rect.x = 0;
    crop.crop_rect.y = (in_size->height - crop.crop_rect.height) / 2 / 2 * 2; /* even */
    if (ss_mpi_vpss_set_grp_crop(grp, &crop) != TD_SUCCESS) {
        printf("bridge: vpss grp crop %ux%u+%d+%d failed (preview stretches)\n",
            crop.crop_rect.width, crop.crop_rect.height, crop.crop_rect.x, crop.crop_rect.y);
    }
    return TD_SUCCESS;
}

/* BT.601 limited-range NV12 -> BGRx. VPSS phys chns only output YUV on this
 * platform and the gst software convert of 1080p burns a whole core (measured
 * ~95%), so the csc runs here in NEON: 2M px/frame costs well under 10%.
 * Coefficients in 1<<5 fixed point, s16 arithmetic (verified range fits). */
#define BRG_CSC_YF 37 /* 1.164 */
#define BRG_CSC_RV 51 /* 1.596 */
#define BRG_CSC_UG 12 /* 0.391 */
#define BRG_CSC_VG 26 /* 0.813 */
#define BRG_CSC_BU 65 /* 2.018 */

#ifdef __ARM_NEON
static td_void bridge_csc_8px_pair(const td_u8 *y0, const td_u8 *y1, const td_u8 *uv,
    td_u8 *d0, td_u8 *d1)
{
    uint8x8x2_t uvl = vld2_u8(uv); /* val[0]=u0..u3 val[1]=v0..v3, one uv per 2x2 px */
    uint8x8_t ud = vzip1_u8(uvl.val[0], uvl.val[0]); /* u0 u0 u1 u1 u2 u2 u3 u3 */
    uint8x8_t vd = vzip1_u8(uvl.val[1], uvl.val[1]);
    int16x8_t us = vreinterpretq_s16_u16(vsubl_u8(ud, vdup_n_u8(128)));
    int16x8_t vs = vreinterpretq_s16_u16(vsubl_u8(vd, vdup_n_u8(128)));
    int16x8_t bias = vdupq_n_s16(16); /* rounding only, no level offset: csc is already absolute */
    int16x8_t y, r, g, b;
    uint8x8_t r8, g8, b8;
    uint8x8x2_t bg, rx;
    uint16x8_t bgq, rxq;
    uint16x8x2_t pxu16;
    uint8x16x2_t px;

    y = vreinterpretq_s16_u16(vsubl_u8(vld1_u8(y0), vdup_n_u8(16)));
    r = vaddq_s16(vmlaq_n_s16(vmulq_n_s16(y, BRG_CSC_YF), vs, BRG_CSC_RV), bias);
    b = vaddq_s16(vmlaq_n_s16(vmulq_n_s16(y, BRG_CSC_YF), us, BRG_CSC_BU), bias);
    g = vaddq_s16(vmlsq_n_s16(vmlsq_n_s16(vmulq_n_s16(y, BRG_CSC_YF), us, BRG_CSC_UG), vs, BRG_CSC_VG), bias);
    r8 = vqshrun_n_s16(r, 5);
    g8 = vqshrun_n_s16(g, 5);
    b8 = vqshrun_n_s16(b, 5);
    bg = vzip_u8(b8, g8);
    rx = vzip_u8(r8, vdup_n_u8(0xff)); /* x byte opaque, display ignores it */
    bgq = vreinterpretq_u16_u8(vcombine_u8(bg.val[0], bg.val[1]));
    rxq = vreinterpretq_u16_u8(vcombine_u8(rx.val[0], rx.val[1]));
    pxu16 = vzipq_u16(bgq, rxq); /* zip at u16 granularity: B G R X per px */
    vst1q_u8(d0, vreinterpretq_u8_u16(pxu16.val[0]));
    vst1q_u8(d0 + 16, vreinterpretq_u8_u16(pxu16.val[1]));

    y = vreinterpretq_s16_u16(vsubl_u8(vld1_u8(y1), vdup_n_u8(16)));
    r = vaddq_s16(vmlaq_n_s16(vmulq_n_s16(y, BRG_CSC_YF), vs, BRG_CSC_RV), bias);
    b = vaddq_s16(vmlaq_n_s16(vmulq_n_s16(y, BRG_CSC_YF), us, BRG_CSC_BU), bias);
    g = vaddq_s16(vmlsq_n_s16(vmlsq_n_s16(vmulq_n_s16(y, BRG_CSC_YF), us, BRG_CSC_UG), vs, BRG_CSC_VG), bias);
    r8 = vqshrun_n_s16(r, 5);
    g8 = vqshrun_n_s16(g, 5);
    b8 = vqshrun_n_s16(b, 5);
    bg = vzip_u8(b8, g8);
    rx = vzip_u8(r8, vdup_n_u8(0xff));
    bgq = vreinterpretq_u16_u8(vcombine_u8(bg.val[0], bg.val[1]));
    rxq = vreinterpretq_u16_u8(vcombine_u8(rx.val[0], rx.val[1]));
    pxu16 = vzipq_u16(bgq, rxq); /* zip at u16 granularity: B G R X per px */
    vst1q_u8(d1, vreinterpretq_u8_u16(pxu16.val[0]));
    vst1q_u8(d1 + 16, vreinterpretq_u8_u16(pxu16.val[1]));
}
#else
static td_void bridge_csc_8px_pair(const td_u8 *y0, const td_u8 *y1, const td_u8 *uv,
    td_u8 *d0, td_u8 *d1)
{
    td_s32 i;
    for (i = 0; i < 8; i++) {
        td_s32 u = uv[2 * i] - 128;
        td_s32 v = uv[2 * i + 1] - 128;
        td_s32 dr = BRG_CSC_RV * v;
        td_s32 dg = -BRG_CSC_UG * u - BRG_CSC_VG * v;
        td_s32 db = BRG_CSC_BU * u;
        td_s32 row;
        for (row = 0; row < 2; row++) {
            td_s32 y = (row == 0 ? y0[i] : y1[i]) - 16;
            td_s32 csc;
            td_u8 *d = (row == 0 ? d0 : d1) + i * 4;
            csc = BRG_CSC_YF * y + dr + 16;
            d[2] = (td_u8)(csc >> 5 < 0 ? 0 : (csc >> 5 > 255 ? 255 : csc >> 5));
            csc = BRG_CSC_YF * y + dg + 16;
            d[1] = (td_u8)(csc >> 5 < 0 ? 0 : (csc >> 5 > 255 ? 255 : csc >> 5));
            csc = BRG_CSC_YF * y + db + 16;
            d[0] = (td_u8)(csc >> 5 < 0 ? 0 : (csc >> 5 > 255 ? 255 : csc >> 5));
            d[3] = 0xff;
        }
    }
}
#endif

/* convert a full NV12 frame into the packed BGRx staging buffer */
static td_void bridge_nv12_to_bgrx(const td_char *virt, td_u32 stride, td_u32 w, td_u32 h, td_u8 *staging)
{
    const td_u8 *yp = (const td_u8 *)virt;
    const td_u8 *uvp = yp + (td_u32)stride * h;
    td_u8 *dst = staging;
    td_u32 pw = w * 4;
    td_u32 row, x;

    for (row = 0; row < h; row += 2) {
        const td_u8 *y0 = yp + row * stride;
        const td_u8 *y1 = y0 + stride;
        const td_u8 *uv = uvp + (row / 2) * stride;
        td_u8 *d0 = dst + row * pw;
        td_u8 *d1 = d0 + pw;
        for (x = 0; x < w; x += 8) {
            bridge_csc_8px_pair(y0 + x, y1 + x, uv + x, d0 + x * 4, d1 + x * 4);
        }
    }
}

static td_s32 bridge_open_cam_devices(bridge_cam_t *cam)
{
    struct v4l2_capability cap;
    struct v4l2_format fmt;
    const td_u32 out_size = V4L2_PREVIEW_WIDTH * V4L2_PREVIEW_HEIGHT * 4; /* 4: BGRx bytes/px */

    cam->fd_bgrx = open(V4L2_BGRX_DEV(cam->route), O_RDWR);
    if (cam->fd_bgrx < 0) {
        printf("bridge: cam%d open %s failed, errno %d (insmod v4l2loopback.ko video_nr=8,9,10,11 first)\n",
            cam->route, V4L2_BGRX_DEV(cam->route), errno);
        return TD_FAILURE;
    }

    (td_void)memset_s(&cap, sizeof(cap), 0, sizeof(cap));
    if ((ioctl(cam->fd_bgrx, VIDIOC_QUERYCAP, &cap) < 0) ||
        ((cap.device_caps & V4L2_CAP_VIDEO_OUTPUT) == 0)) {
        printf("bridge: cam%d %s has no video output cap (not a v4l2loopback device?)\n",
            cam->route, V4L2_BGRX_DEV(cam->route));
        close(cam->fd_bgrx);
        cam->fd_bgrx = -1;
        return TD_FAILURE;
    }

    (td_void)memset_s(&fmt, sizeof(fmt), 0, sizeof(fmt));
    fmt.type                 = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    fmt.fmt.pix.width        = V4L2_PREVIEW_WIDTH;
    fmt.fmt.pix.height       = V4L2_PREVIEW_HEIGHT;
    fmt.fmt.pix.pixelformat  = V4L2_PIX_FMT_BGR32; /* gst BGRx, fed by the NEON csc */
    fmt.fmt.pix.field        = V4L2_FIELD_NONE;
    fmt.fmt.pix.bytesperline = V4L2_PREVIEW_WIDTH * 4; /* 4: BGRx bytes/px */
    fmt.fmt.pix.sizeimage    = out_size;
    if (ioctl(cam->fd_bgrx, VIDIOC_S_FMT, &fmt) < 0) {
        printf("bridge: cam%d set format %ux%u BGRx failed, errno %d\n",
            cam->route, V4L2_PREVIEW_WIDTH, V4L2_PREVIEW_HEIGHT, errno);
        close(cam->fd_bgrx);
        cam->fd_bgrx = -1;
        return TD_FAILURE;
    }

    cam->staging = (td_u8 *)malloc(out_size);
    if (cam->staging == TD_NULL) {
        printf("bridge: cam%d alloc staging buffer failed\n", cam->route);
        close(cam->fd_bgrx);
        cam->fd_bgrx = -1;
        return TD_FAILURE;
    }

    /* optional raw-NV12 twin device; failure only disables it */
    cam->fd_nv12 = open(V4L2_NV12_DEV(cam->route), O_RDWR);
    if (cam->fd_nv12 >= 0) {
        (td_void)memset_s(&fmt, sizeof(fmt), 0, sizeof(fmt));
        fmt.type                 = V4L2_BUF_TYPE_VIDEO_OUTPUT;
        fmt.fmt.pix.width        = V4L2_PREVIEW_WIDTH;
        fmt.fmt.pix.height       = V4L2_PREVIEW_HEIGHT;
        fmt.fmt.pix.pixelformat  = V4L2_PIX_FMT_NV12;
        fmt.fmt.pix.field        = V4L2_FIELD_NONE;
        fmt.fmt.pix.bytesperline = V4L2_PREVIEW_WIDTH;
        fmt.fmt.pix.sizeimage    = V4L2_PREVIEW_WIDTH * V4L2_PREVIEW_HEIGHT * 3 / 2;
        if (ioctl(cam->fd_nv12, VIDIOC_S_FMT, &fmt) < 0) {
            printf("bridge: cam%d %s set NV12 failed, errno %d, disabled\n",
                cam->route, V4L2_NV12_DEV(cam->route), errno);
            close(cam->fd_nv12);
            cam->fd_nv12 = -1;
        } else {
            printf("bridge: cam%d raw NV12 twin on %s\n", cam->route, V4L2_NV12_DEV(cam->route));
        }
    }

    return TD_SUCCESS;
}

static td_void *bridge_frame_thread(td_void *p)
{
    /* get_chn_frame busy-spins in userspace for as long as it has to wait
     * for a frame (burns a whole core at ~13fps) whatever the timeout is.
     * So sleep to the frame period ourselves and only call it when a frame
     * is (almost surely) already queued; chn depth 2 absorbs the jitter. */
    bridge_cam_t *cam = (bridge_cam_t *)p;
    const td_s32 milli_sec = 0;
    const useconds_t pace_min = 15000; /* 15ms: below any sensor period */
    const useconds_t pace_max = 70000; /* 70ms: above ~14fps period */
    useconds_t pace = 30000;
    const td_u32 out_size = V4L2_PREVIEW_WIDTH * V4L2_PREVIEW_HEIGHT * 4; /* 4: BGRx bytes/px */
    ot_video_frame_info frame_info;
    const ot_video_frame *vf;
    td_char *virt;
    td_char *src;
    td_u32 stride, frame_size, written, w, h;
    td_s32 ret;
    td_u32 iter, wr_calls, wr_partial, timeouts, wr_err, map_fail;
    time_t last_t = time(NULL);

    iter = wr_calls = wr_partial = timeouts = wr_err = map_fail = 0;
    while ((cam->run == TD_TRUE) && (cam->fd_bgrx >= 0)) {
        (td_void)usleep(pace); /* pace: keep the mpi out of its spin-wait */
        ret = ss_mpi_vpss_get_chn_frame(cam->grp, 0, &frame_info, milli_sec);
        if (ret != TD_SUCCESS) {
            timeouts++;
            pace += 4000; /* dry: back off towards the frame period */
            if (pace > pace_max) {
                pace = pace_max;
            }
            continue; /* timeout or stopping, just re-check the run flag */
        }
        if (pace > pace_min) {
            pace -= 1000; /* frame was queued: nudge pace just under it */
        }
        iter++;

        vf = &frame_info.video_frame;
        stride     = vf->stride[0];
        frame_size = stride * vf->height * 3 / 2; /* 3/2: NV12 y+uv */
        /* cached mapping: reading the default uncached mapping runs at
         * ~50MB/s (every access hits the bus) and dominates the copy.
         * Persistent per-phys mapping from the cache: never per-frame
         * munmap'd, see the comment at g_bridge_map_cache. */
        virt = bridge_map_frame(vf->phys_addr[0], frame_size);
        if (virt == TD_NULL) {
            map_fail++;
            (td_void)ss_mpi_vpss_release_chn_frame(cam->grp, 0, &frame_info);
            continue;
        }
        /* vpss dma just wrote the frame: invalidate the cpu cache lines of
         * the region before reading it through the cached mapping */
        (td_void)ss_mpi_sys_flush_cache(vf->phys_addr[0], virt, frame_size);

        w = vf->width;
        h = vf->height;
        if (cam->fd_nv12 >= 0) {
            if (stride == w) { /* packed NV12, straight out of the mapping */
                written = 0;
                while (written < frame_size) {
                    ret = write(cam->fd_nv12, virt + written, frame_size - written);
                    if (ret <= 0) {
                        printf("bridge: cam%d raw write failed, errno %d, disabling %s\n",
                            cam->route, errno, V4L2_NV12_DEV(cam->route));
                        close(cam->fd_nv12);
                        cam->fd_nv12 = -1;
                        break;
                    }
                    written += (td_u32)ret;
                }
            } else {
                printf("bridge: cam%d stride %u != width %u, %s disabled\n",
                    cam->route, stride, w, V4L2_NV12_DEV(cam->route));
                close(cam->fd_nv12);
                cam->fd_nv12 = -1;
            }
        }
        bridge_nv12_to_bgrx(virt, stride, w, h, cam->staging);
        src = (td_char *)cam->staging;

        /* write with the frame still mapped+held: VPSS cannot overwrite it
         * before release_chn_frame, so the direct path reads stable memory */
        written = 0;
        while ((written < out_size) && (cam->run == TD_TRUE)) {
            ret = write(cam->fd_bgrx, src + written, out_size - written);
            wr_calls++;
            if (ret <= 0) {
                wr_err++;
                printf("bridge: cam%d write failed, errno %d\n", cam->route, errno);
                cam->run = TD_FALSE; /* this camera only, the other keeps running */
                break;
            }
            if ((td_u32)ret != out_size - written) {
                wr_partial++;
            }
            written += (td_u32)ret;
        }
        (td_void)ss_mpi_vpss_release_chn_frame(cam->grp, 0, &frame_info);

        /* 1s stats: iter/fps, stride layout, write behaviour, timeouts, pace */
        if (time(NULL) != last_t) {
            last_t = time(NULL);
            printf("bridge: cam%d 1s tid=%ld iter=%u (get_fail=%u) %ux%u stride=%u out=%u "
                "wr_calls=%u partial=%u err=%u pace=%u map_fail=%u\n",
                cam->route, (long)syscall(SYS_gettid), iter, timeouts, w, h, stride, out_size,
                wr_calls, wr_partial, wr_err, (td_u32)pace, map_fail);
            iter = wr_calls = wr_partial = timeouts = wr_err = map_fail = 0;
        }
    }

    return TD_NULL;
}

static td_s32 bridge_start_cam(bridge_cam_t *cam, td_bool dual, const ot_size *in_size)
{
    const ot_vi_pipe vi_pipe = (ot_vi_pipe)cam->route;
    const ot_vi_chn vi_chn = 0;
    td_bool chn_enable[OT_VPSS_MAX_PHYS_CHN_NUM] = {TD_TRUE, TD_FALSE, TD_FALSE, TD_FALSE};
    td_s32 ret;

    bridge_build_vi_cfg(cam, dual);

    ret = sample_comm_vi_start_vi(&cam->vi_cfg);
    if (ret != TD_SUCCESS) {
        printf("bridge: cam%d (MIPI_RX%d) vi start failed 0x%x\n", cam->route, cam->route, ret);
        return ret;
    }

    sample_comm_vi_bind_vpss(vi_pipe, vi_chn, cam->grp, 0);
    ret = bridge_start_vpss(cam->grp, in_size);
    if (ret != TD_SUCCESS) {
        printf("bridge: cam%d vpss start failed 0x%x\n", cam->route, ret);
        goto stop_vi;
    }

    ret = bridge_open_cam_devices(cam);
    if (ret != TD_SUCCESS) {
        goto stop_vpss;
    }

    cam->run = TD_TRUE;
    ret = pthread_create(&cam->pid, TD_NULL, bridge_frame_thread, cam);
    if (ret != 0) {
        printf("bridge: cam%d create thread failed, errno %d\n", cam->route, ret);
        cam->run = TD_FALSE;
        goto close_dev;
    }

    cam->active = TD_TRUE;
    printf("bridge: cam%d running: MIPI_RX%d -> %s (BGRx) + %s (NV12), %ux%u\n",
        cam->route, cam->route, V4L2_BGRX_DEV(cam->route), V4L2_NV12_DEV(cam->route),
        V4L2_PREVIEW_WIDTH, V4L2_PREVIEW_HEIGHT);
    return TD_SUCCESS;

close_dev:
    free(cam->staging);
    cam->staging = TD_NULL;
    if (cam->fd_nv12 >= 0) {
        close(cam->fd_nv12);
        cam->fd_nv12 = -1;
    }
    if (cam->fd_bgrx >= 0) {
        close(cam->fd_bgrx);
        cam->fd_bgrx = -1;
    }
stop_vpss:
    sample_common_vpss_stop(cam->grp, chn_enable, OT_VPSS_MAX_PHYS_CHN_NUM);
stop_vi:
    sample_comm_vi_un_bind_vpss(vi_pipe, vi_chn, cam->grp, 0);
    sample_comm_vi_stop_vi(&cam->vi_cfg);
    return TD_FAILURE;
}

static td_void bridge_stop_cam(bridge_cam_t *cam)
{
    const ot_vi_pipe vi_pipe = (ot_vi_pipe)cam->route;
    const ot_vi_chn vi_chn = 0;
    td_bool chn_enable[OT_VPSS_MAX_PHYS_CHN_NUM] = {TD_TRUE, TD_FALSE, TD_FALSE, TD_FALSE};

    if (cam->active != TD_TRUE) {
        return; /* this camera never started (absent, failed, or pinned off) */
    }
    cam->run = TD_FALSE;
    pthread_join(cam->pid, TD_NULL);

    if (cam->staging != TD_NULL) {
        free(cam->staging);
        cam->staging = TD_NULL;
    }
    if (cam->fd_nv12 >= 0) {
        close(cam->fd_nv12);
        cam->fd_nv12 = -1;
    }
    if (cam->fd_bgrx >= 0) {
        close(cam->fd_bgrx);
        cam->fd_bgrx = -1;
    }

    sample_common_vpss_stop(cam->grp, chn_enable, OT_VPSS_MAX_PHYS_CHN_NUM);
    sample_comm_vi_un_bind_vpss(vi_pipe, vi_chn, cam->grp, 0);
    sample_comm_vi_stop_vi(&cam->vi_cfg);
    cam->active = TD_FALSE;
}

td_s32 sample_vio_bridge_start(td_void)
{
    td_s32 i, ret;
    td_u32 started = 0;
    td_bool dual;

    bridge_detect_cams();
    for (i = 0; i < BRIDGE_CAM_CNT; i++) {
        if (g_bridge_cams[i].active == TD_TRUE) {
            started++; /* idempotent start */
        }
    }
    if (started > 0) {
        return TD_SUCCESS;
    }

    dual = (g_bridge_cams[0].present == TD_TRUE) && (g_bridge_cams[1].present == TD_TRUE);
    if (dual == TD_TRUE) {
        printf("bridge: dual camera mode, MIPI divide mode 2 on both routes\n");
    }

    for (i = 0; i < BRIDGE_CAM_CNT; i++) {
        ot_size in_size;

        if (g_bridge_cams[i].present != TD_TRUE) {
            continue;
        }
        /* per-camera input size: the vpss group crop keeps the aspect of each
         * sensor (imx219 4:3 gets centre-cropped to 16:9, sc4336 is 16:9) */
        sample_comm_vi_get_size_by_sns_type(g_bridge_cams[i].sns_type, &in_size);
        ret = bridge_start_cam(&g_bridge_cams[i], dual, &in_size);
        if (ret == TD_SUCCESS) {
            started++;
        } else {
            /* one camera failing must not take down the other */
            printf("bridge: cam%d disabled, the other camera is not affected\n", i);
        }
    }
    if (started == 0) {
        printf("bridge: no camera pipeline started\n");
        return TD_FAILURE;
    }
    return TD_SUCCESS;
}

td_void sample_vio_bridge_stop(td_void)
{
    td_s32 i;

    if (g_bridge_detected == TD_FALSE) {
        return; /* never even probed, nothing to stop */
    }
    for (i = 0; i < BRIDGE_CAM_CNT; i++) {
        bridge_stop_cam(&g_bridge_cams[i]);
    }
    bridge_unmap_all(); /* threads are dead: no concurrent map users left */
}

td_bool sample_vio_bridge_is_running(td_void)
{
    td_s32 i;

    for (i = 0; i < BRIDGE_CAM_CNT; i++) {
        if (g_bridge_cams[i].run == TD_TRUE) {
            return TD_TRUE;
        }
    }
    return TD_FALSE;
}
