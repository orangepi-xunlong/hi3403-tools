/*
  Copyright (c), 2001-2022, Shenshu Tech. Co., Ltd.
 */

#ifndef SC4336_CMOS_H
#define SC4336_CMOS_H

#include "ot_common_isp.h"
#include "ot_sns_ctrl.h"
#include "securec.h"

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif
#endif

#ifndef clip3
#define clip3(x, min, max) ((x) < (min) ? (min) : ((x) > (max) ? (max) : (x)))
#endif

/* 7bit slave addr 0x30, expressed in 8bit write-from like imx219 (addr >> 1 at ioctl) */
#define SC4336_I2C_ADDR    0x60
#define SC4336_ADDR_BYTE   2
#define SC4336_DATA_BYTE   1
#define sc4336_sensor_get_ctx(dev, ctx)   ((ctx) = sc4336_get_ctx(dev))

#define SC4336_FULL_LINES_MAX 0x7FFF
#define SC4336_INCREASE_LINES 0  /* make real fps less than stand fps because NVR require */
/* 24MHz xclk, pclk 126MHz: VTS 1500 -> 30fps (HTS 2800 kept at sensor default) */
#define SC4336_VMAX_4M_30FPS_10BIT_LINEAR     (1500 + SC4336_INCREASE_LINES)
#define SC4336_EXP_OFFSET_LINEAR              10

typedef enum {
    SC4336_4M_30FPS_10BIT_LINEAR_MODE = 0,
    SC4336_MODE_BUTT
} sc4336_res_mode;

typedef struct {
    td_u32      ver_lines;
    td_u32      max_ver_lines;
    td_float    max_fps;
    td_float    min_fps;
    td_u32      width;
    td_u32      height;
    td_u8       sns_mode;
    ot_wdr_mode wdr_mode;
    const char *mode_name;
} sc4336_video_mode_tbl;

/* 20bit exposure at 0x3e00/01/02, LSB = 1/16 line; sensor coarse again at 0x3e09 */
typedef enum {
    EXPO_H_IDX = 0,
    EXPO_M_IDX,
    EXPO_L_IDX,
    AGAIN_H_IDX,
    AGAIN_L_IDX,
    DGAIN_H_IDX,
    DGAIN_L_IDX,
    VMAX_H_IDX,
    VMAX_L_IDX,
    REG_MAX_IDX
} sc4336_linear_reg_index;

ot_isp_sns_state *sc4336_get_ctx(ot_vi_pipe vi_pipe);
ot_isp_sns_commbus *sc4336_get_bus_info(ot_vi_pipe vi_pipe);

td_void sc4336_init(ot_vi_pipe vi_pipe);
td_void sc4336_exit(ot_vi_pipe vi_pipe);
td_void sc4336_standby(ot_vi_pipe vi_pipe);
td_void sc4336_restart(ot_vi_pipe vi_pipe);
td_s32  sc4336_write_register(ot_vi_pipe vi_pipe, td_u32 addr, td_u32 data);
td_s32  sc4336_read_register(ot_vi_pipe vi_pipe, td_u32 addr);

#ifdef __cplusplus
#if __cplusplus
}
#endif
#endif /* End of #ifdef __cplusplus */
#endif /* SC4336_CMOS_H */
