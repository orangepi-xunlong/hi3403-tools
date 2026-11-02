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

#ifndef __VIO_BRIDGE_H__
#define __VIO_BRIDGE_H__

#include "ot_common.h"
#include "ot_common_vb.h"

#ifndef SENSOR0_TYPE
#define SENSOR0_TYPE SONY_IMX219_MIPI_4M_30FPS_12BIT
#endif

/* v4l2 loopback camera bridge, dual camera capable:
 *   cam0 = MIPI_RX0(i2c3) -> /dev/video10 (BGRx, gst preview) + /dev/video8 (NV12)
 *   cam1 = MIPI_RX1(i2c0) -> /dev/video11 (BGRx, gst preview) + /dev/video9 (NV12)
 * Both sockets run at once when both sensors answer; a failing camera only
 * disables itself. NV12 nodes come first in numbering so generic v4l2 apps
 * enumerate them before the BGRx preview nodes.
 * Sensor types are resolved per socket by chip id (imx219 and sc4336), so
 * mixed dual setups work. The sc4336 module has no on-board oscillator: cold
 * (before any media process ran) its i2c does not answer, in that case pin
 * the route (argv/GFBG_CAMERA_ROUTE) or set GFBG_CAMERA_SNS=sc4336 to force
 * the type; an unreadable slot falls back to GFBG_CAMERA_SNS or SENSOR0_TYPE.
 * The owner process must have done sys_init BEFORE sample_vio_bridge_start;
 * merge sample_vio_bridge_get_vb_config into the vb_cfg passed to sys_init.
 * Designed to be embedded in the desktop owner process (sample_gfbg): VB
 * module registration is single-holder, so a separate bridge process cannot
 * run next to gfbg. */

td_void sample_vio_bridge_get_vb_config(ot_size *in_size, ot_vb_cfg *vb_cfg);

/* pin a single camera before start: 0 = only MIPI_RX0, 1 = only MIPI_RX1,
 * -1 = auto (default: every camera that answers). Only effective before
 * sample_vio_bridge_start; the GFBG_CAMERA_ROUTE env (0/1) does the same for
 * argv-less callers like gfbg. */
td_void sample_vio_bridge_set_route(td_s32 route);

td_s32 sample_vio_bridge_start(td_void);
td_void sample_vio_bridge_stop(td_void);
td_bool sample_vio_bridge_is_running(td_void);

#endif
