/*
  Copyright (c), 2001-2022, Shenshu Tech. Co., Ltd.
 */

#ifndef OV5647_CMOS_H
#define OV5647_CMOS_H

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


#define OV5647_I2C_ADDR    0x6c
#define OV5647_ADDR_BYTE   2
#define OV5647_DATA_BYTE   1
#define ov5647_sensor_get_ctx(dev, ctx)   ((ctx) = ov5647_get_ctx(dev))

#define OV5647_FULL_LINES_MAX 0xFFFF
#define OV5647_INCREASE_LINES 0  /* make real fps less than stand fps because NVR require */
#define OV5647_VMAX_4M_30FPS_12BIT_LINEAR     (1968 + OV5647_INCREASE_LINES)

typedef enum {
    OV5647_4M_30FPS_12BIT_LINEAR_MODE = 0,
    OV5647_MODE_BUTT
} ov5647_res_mode;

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
} ov5647_video_mode_tbl;

typedef enum {
    EXPO_L_IDX = 0,
    EXPO_M_IDX,
    EXPO_H_IDX,
    AGAIN_L_IDX,
    AGAIN_H_IDX,
    VMAX_L_IDX,
    VMAX_H_IDX,
    REG_MAX_IDX
}ov5647_linear_reg_index;

ot_isp_sns_state *ov5647_get_ctx(ot_vi_pipe vi_pipe);
ot_isp_sns_commbus *ov5647_get_bus_info(ot_vi_pipe vi_pipe);

td_void ov5647_init(ot_vi_pipe vi_pipe);
td_void ov5647_exit(ot_vi_pipe vi_pipe);
td_void ov5647_standby(ot_vi_pipe vi_pipe);
td_void ov5647_restart(ot_vi_pipe vi_pipe);
td_s32  ov5647_write_register(ot_vi_pipe vi_pipe, td_u32 addr, td_u32 data);
td_s32  ov5647_read_register(ot_vi_pipe vi_pipe, td_u32 addr);

#ifdef __cplusplus
#if __cplusplus
}
#endif
#endif /* End of #ifdef __cplusplus */
#endif /* OV5647_CMOS_H */
