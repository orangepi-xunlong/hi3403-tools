/*
  Copyright (c), 2001-2022, Shenshu Tech. Co., Ltd.
 */

#ifndef IMX219_CMOS_H
#define IMX219_CMOS_H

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


#define IMX219_I2C_ADDR    0x20
#define IMX219_ADDR_BYTE   2
#define IMX219_DATA_BYTE   1
#define imx219_sensor_get_ctx(dev, ctx)   ((ctx) = imx219_get_ctx(dev))

#define IMX219_FULL_LINES_MAX 0xFFFF
#define IMX219_INCREASE_LINES 0  /* make real fps less than stand fps because NVR require */
#define IMX219_VMAX_4M_30FPS_12BIT_LINEAR     (2499 + IMX219_INCREASE_LINES)

typedef enum {
    IMX219_4M_30FPS_12BIT_LINEAR_MODE = 0,
    IMX219_MODE_BUTT
} imx219_res_mode;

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
} imx219_video_mode_tbl;

typedef enum {
    EXPO_L_IDX = 0,
    EXPO_H_IDX,
    AGAIN_IDX,
    VMAX_L_IDX,
    VMAX_H_IDX,
    REG_MAX_IDX
}imx219_linear_reg_index;

ot_isp_sns_state *imx219_get_ctx(ot_vi_pipe vi_pipe);
ot_isp_sns_commbus *imx219_get_bus_info(ot_vi_pipe vi_pipe);

td_void imx219_init(ot_vi_pipe vi_pipe);
td_void imx219_exit(ot_vi_pipe vi_pipe);
td_void imx219_standby(ot_vi_pipe vi_pipe);
td_void imx219_restart(ot_vi_pipe vi_pipe);
td_s32  imx219_write_register(ot_vi_pipe vi_pipe, td_u32 addr, td_u32 data);
td_s32  imx219_read_register(ot_vi_pipe vi_pipe, td_u32 addr);

#ifdef __cplusplus
#if __cplusplus
}
#endif
#endif /* End of #ifdef __cplusplus */
#endif /* IMX219_CMOS_H */
