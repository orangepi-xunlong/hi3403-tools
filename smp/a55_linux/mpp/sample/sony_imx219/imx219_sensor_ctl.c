/*
  Copyright (c), 2001-2022, Shenshu Tech. Co., Ltd.
 */

#include <stdio.h>
#include <stdlib.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <unistd.h>

#ifdef OT_GPIO_I2C
#include "gpioi2c_ex.h"
#else
#include "ot_i2c.h"
#endif

#include "imx219_cmos.h"
#include "ss_mpi_isp.h"

#define I2C_DEV_FILE_NUM     16
#define I2C_BUF_NUM          8

static int g_fd[OT_ISP_MAX_PIPE_NUM] = {[0 ...(OT_ISP_MAX_PIPE_NUM - 1)] = -1};

int imx219_i2c_init(ot_vi_pipe vi_pipe)
{
    int ret;
    char dev_file[I2C_DEV_FILE_NUM] = {0};
    td_u8 dev_num;

    if (g_fd[vi_pipe] >= 0) {
        return TD_SUCCESS;
    }
#ifdef OT_GPIO_I2C
    g_fd[vi_pipe] = open("/dev/gpioi2c_ex", O_RDONLY, S_IRUSR);
    if (g_fd[vi_pipe] < 0) {
        isp_err_trace("Open gpioi2c_ex error!\n");
        return TD_FAILURE;
    }
#else
    ot_isp_sns_commbus *imx219businfo = TD_NULL;
    imx219businfo = imx219_get_bus_info(vi_pipe);
    dev_num = imx219businfo->i2c_dev;
    (td_void)snprintf_s(dev_file, sizeof(dev_file), sizeof(dev_file) - 1, "/dev/i2c-%u", dev_num);

    g_fd[vi_pipe] = open(dev_file, O_RDWR, S_IRUSR | S_IWUSR);
    if (g_fd[vi_pipe] < 0) {
        isp_err_trace("Open /dev/ot_i2c_drv-%u error!\n", dev_num);
        return TD_FAILURE;
    }

    ret = ioctl(g_fd[vi_pipe], OT_I2C_SLAVE_FORCE, (IMX219_I2C_ADDR >> 1));
    if (ret < 0) {
        isp_err_trace("I2C_SLAVE_FORCE error!\n");
        close(g_fd[vi_pipe]);
        g_fd[vi_pipe] = -1;
        return ret;
    }
#endif

    return TD_SUCCESS;
}

int imx219_i2c_exit(ot_vi_pipe vi_pipe)
{
    if (g_fd[vi_pipe] >= 0) {
        close(g_fd[vi_pipe]);
        g_fd[vi_pipe] = -1;
        return TD_SUCCESS;
    }
    return TD_FAILURE;
}

td_s32 imx219_read_register(ot_vi_pipe vi_pipe, td_u32 addr)
{
    ot_unused(vi_pipe);
    ot_unused(addr);
    return TD_SUCCESS;
}

td_s32 imx219_write_register(ot_vi_pipe vi_pipe, td_u32 addr, td_u32 data)
{
    if (g_fd[vi_pipe] < 0) {
        return TD_SUCCESS;
    }

#ifdef OT_GPIO_I2C
    i2c_data.dev_addr = IMX219_I2C_ADDR;
    i2c_data.reg_addr = addr;
    i2c_data.addr_byte_num = IMX219_ADDR_BYTE;
    i2c_data.data = data;
    i2c_data.data_byte_num = IMX219_DATA_BYTE;

    ret = ioctl(g_fd[vi_pipe], GPIO_I2C_WRITE, &i2c_data);
    if (ret) {
        isp_err_trace("GPIO-I2C write failed!\n");
        return ret;
    }
#else
    td_u32 idx = 0;
    td_s32 ret;
    td_u8 buf[I2C_BUF_NUM];

    if (IMX219_ADDR_BYTE == 2) {  /* 2 byte */
        buf[idx] = (addr >> 8) & 0xff;  /* shift 8 */
        idx++;
        buf[idx] = addr & 0xff;
        idx++;
    } else {
    }

    if (IMX219_DATA_BYTE == 2) {  /* 2 byte */
    } else {
        buf[idx] = data & 0xff;
        idx++;
    }

    ret = write(g_fd[vi_pipe], buf, IMX219_ADDR_BYTE + IMX219_DATA_BYTE);
    if (ret < 0) {
        isp_err_trace("I2C_WRITE error!\n");
        return TD_FAILURE;
    }

#endif
    return TD_SUCCESS;
}

static void delay_ms(int ms)
{
    usleep(ms * 1000); /* 1ms: 1000us */
    return;
}

void imx219_prog(ot_vi_pipe vi_pipe, const td_u32 *rom)
{
    ot_unused(vi_pipe);
    ot_unused(rom);
    return;
}

void imx219_standby(ot_vi_pipe vi_pipe)
{
    ot_unused(vi_pipe);
    return;
}

void imx219_restart(ot_vi_pipe vi_pipe)
{
    ot_unused(vi_pipe);
    return;
}

static void imx219_linear_4m30_12bit_init(ot_vi_pipe vi_pipe);

/* MIPI 信号完整性调试: 读 IMX219_LANE_DIV 环境变量, 仅支持 1/2/4, 其它按 1 处理 */
static int imx219_get_lane_div(void)
{
    int lane_div;
    const char *env = getenv("IMX219_LANE_DIV");

    lane_div = (env != TD_NULL) ? atoi(env) : 1;
    if (lane_div != 2 && lane_div != 4) {
        lane_div = 1;
    }
    return lane_div;
}

static void imx219_default_reg_init(ot_vi_pipe vi_pipe)
{
    td_u32 i;
    td_s32 ret = TD_SUCCESS;
    ot_isp_sns_state *pastimx219 = TD_NULL;

    pastimx219 = imx219_get_ctx(vi_pipe);
    for (i = 0; i < pastimx219->regs_info[0].reg_num; i++) {
        ret += imx219_write_register(vi_pipe,
            pastimx219->regs_info[0].i2c_data[i].reg_addr,
            pastimx219->regs_info[0].i2c_data[i].data);
    }

    if (ret != TD_SUCCESS) {
        isp_err_trace("write register failed!\n");
    }

    return;
}

void imx219_init(ot_vi_pipe vi_pipe)
{
    td_bool          init;
    td_s32           ret;
    ot_isp_sns_state *pastimx219 = TD_NULL;

    pastimx219 = imx219_get_ctx(vi_pipe);
    init        = pastimx219->init;

    ret = imx219_i2c_init(vi_pipe);
    if (ret != TD_SUCCESS) {
        isp_err_trace("i2c init failed!\n");
        return;
    }

    /* When sensor first init, config all registers */
    if (init == TD_FALSE) {
        imx219_linear_4m30_12bit_init(vi_pipe);
    } else {
        imx219_linear_4m30_12bit_init(vi_pipe);
    }

    pastimx219->init = TD_TRUE;
    return;
}

void imx219_exit(ot_vi_pipe vi_pipe)
{
    td_s32 ret;

    ret = imx219_i2c_exit(vi_pipe);
    if (ret != TD_SUCCESS) {
        isp_err_trace("IMX219 exit failed!\n");
    }

    return;
}



static void imx219_linear_4m30_12bit_init(ot_vi_pipe vi_pipe)
{
    td_s32 ret = TD_SUCCESS;
    int lane_div;

    // Mode Select
    ret += imx219_write_register(vi_pipe,0x0100,0x00);

    //Access Address
    // unlock sequence: this order (0x0c first) is verified working on this imx219 module;
    // writing 0x05 first (per some kernel versions) leaves regs write-protected and MIPI output dead
    ret += imx219_write_register(vi_pipe,0x30EB,0x0c);
	ret += imx219_write_register(vi_pipe,0x30EB,0x05);
	ret += imx219_write_register(vi_pipe,0x300A,0xFF);
	ret += imx219_write_register(vi_pipe,0x300B,0xFF);
	ret += imx219_write_register(vi_pipe,0x30EB,0x05);
	ret += imx219_write_register(vi_pipe,0x30EB,0x09);

    //PLL Clock Table
    /* lane 速率与像素时钟必须等比缩放: lane 速率由 OP 路(PLL_OP_MPY)决定,
     * 像素时钟由 VT 路(VTPXCK_DIV)决定, 只降一边会导致像素吞吐超过 MIPI 带宽 */
    lane_div = imx219_get_lane_div();
	ret += imx219_write_register(vi_pipe,0x0301,0x05 * lane_div);
	ret += imx219_write_register(vi_pipe,0x0303,0x01);
	ret += imx219_write_register(vi_pipe,0x0304,0x03);
	ret += imx219_write_register(vi_pipe,0x0305,0x03);
	ret += imx219_write_register(vi_pipe,0x0306,0x00);
	ret += imx219_write_register(vi_pipe,0x0307,0x39);
	ret += imx219_write_register(vi_pipe,0x030b,0x01);
	ret += imx219_write_register(vi_pipe,0x030c,0x00);
	ret += imx219_write_register(vi_pipe,0x030d,(0x72 + lane_div / 2) / lane_div);
    /* div=1: 912Mbps/lane, div=2: 456Mbps/lane, div=4: 232Mbps/lane, 帧率同比例下降 */
    printf("imx219: IMX219_LANE_DIV=%d -> mipi %d Mbps/lane\n",
        lane_div, 24 / 3 * ((0x72 + lane_div / 2) / lane_div));

    //Undocumented registers
	ret += imx219_write_register(vi_pipe,0x455e,0x00);
	ret += imx219_write_register(vi_pipe,0x471e,0x4b);
	ret += imx219_write_register(vi_pipe,0x4767,0x0f);
	ret += imx219_write_register(vi_pipe,0x4750,0x14);
	ret += imx219_write_register(vi_pipe,0x4540,0x00);
	ret += imx219_write_register(vi_pipe,0x47b4,0x14);
	ret += imx219_write_register(vi_pipe,0x4713,0x30);
	ret += imx219_write_register(vi_pipe,0x478b,0x10);
	ret += imx219_write_register(vi_pipe,0x478f,0x10);
	ret += imx219_write_register(vi_pipe,0x4793,0x10);
	ret += imx219_write_register(vi_pipe,0x4797,0x0e);
	ret += imx219_write_register(vi_pipe,0x479b,0x0e);

    //Frame Bank Register Group A
	ret += imx219_write_register(vi_pipe,0x0162,0x0d);
	ret += imx219_write_register(vi_pipe,0x0163,0x78);
	ret += imx219_write_register(vi_pipe,0x0170,0x01);
	ret += imx219_write_register(vi_pipe,0x0171,0x01);

    //Output setup registers
	ret += imx219_write_register(vi_pipe,0x0114,0x01);
	ret += imx219_write_register(vi_pipe,0x0128,0x00);
	ret += imx219_write_register(vi_pipe,0x012a,0x18);
	ret += imx219_write_register(vi_pipe,0x012b,0x00);

    //Mode Select 3280x2464
	ret += imx219_write_register(vi_pipe,0x0164,0x00);
	ret += imx219_write_register(vi_pipe,0x0165,0x00);
	ret += imx219_write_register(vi_pipe,0x0166,0x0C);
	ret += imx219_write_register(vi_pipe,0x0167,0xcf);
	ret += imx219_write_register(vi_pipe,0x0168,0x00);
	ret += imx219_write_register(vi_pipe,0x0169,0x00);
	ret += imx219_write_register(vi_pipe,0x016a,0x09);
	ret += imx219_write_register(vi_pipe,0x016b,0x9f);
	ret += imx219_write_register(vi_pipe,0x016c,0x0c);
	ret += imx219_write_register(vi_pipe,0x016d,0xd0);
    ret += imx219_write_register(vi_pipe,0x016e,0x09);
    ret += imx219_write_register(vi_pipe,0x016f,0xa0);
    ret += imx219_write_register(vi_pipe,0x0624,0x0c);
    ret += imx219_write_register(vi_pipe,0x0625,0xd0);
    ret += imx219_write_register(vi_pipe,0x0626,0x09);
    ret += imx219_write_register(vi_pipe,0x0627,0xa0);
	
    //Mode Select
    ret += imx219_write_register(vi_pipe,0x0100,0x01);

    imx219_default_reg_init(vi_pipe);  
    
    if (ret != TD_SUCCESS) {
        isp_err_trace("imx219 write register failed!\n");
        return;
    }

    printf("========================================================================\n");
    printf("vi_pipe:%d,== imx219 24Mclk 4M30fps(MIPI) 12bit linear init success! ==\n", vi_pipe);
    printf("========================================================================\n");
    return;
}




