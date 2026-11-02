/*
  Copyright (c), 2001-2022, Shenshu Tech. Co., Ltd.
 */

#include <stdio.h>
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

#include "ov5647_cmos.h"

#define I2C_DEV_FILE_NUM     16
#define I2C_BUF_NUM          8

static int g_fd[OT_ISP_MAX_PIPE_NUM] = {[0 ...(OT_ISP_MAX_PIPE_NUM - 1)] = -1};

int ov5647_i2c_init(ot_vi_pipe vi_pipe)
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
    ot_isp_sns_commbus *ov5647businfo = TD_NULL;
    ov5647businfo = ov5647_get_bus_info(vi_pipe);
    dev_num = ov5647businfo->i2c_dev;
    (td_void)snprintf_s(dev_file, sizeof(dev_file), sizeof(dev_file) - 1, "/dev/i2c-%u", dev_num);

    g_fd[vi_pipe] = open(dev_file, O_RDWR, S_IRUSR | S_IWUSR);
    if (g_fd[vi_pipe] < 0) {
        isp_err_trace("Open /dev/ot_i2c_drv-%u error!\n", dev_num);
        return TD_FAILURE;
    }

    ret = ioctl(g_fd[vi_pipe], OT_I2C_SLAVE_FORCE, (OV5647_I2C_ADDR >> 1));
    if (ret < 0) {
        isp_err_trace("I2C_SLAVE_FORCE error!\n");
        close(g_fd[vi_pipe]);
        g_fd[vi_pipe] = -1;
        return ret;
    }
#endif

    return TD_SUCCESS;
}

int ov5647_i2c_exit(ot_vi_pipe vi_pipe)
{
    if (g_fd[vi_pipe] >= 0) {
        close(g_fd[vi_pipe]);
        g_fd[vi_pipe] = -1;
        return TD_SUCCESS;
    }
    return TD_FAILURE;
}

td_s32 ov5647_read_register(ot_vi_pipe vi_pipe, td_u32 addr)
{
    ot_unused(vi_pipe);
    ot_unused(addr);
    return TD_SUCCESS;
}

td_s32 ov5647_write_register(ot_vi_pipe vi_pipe, td_u32 addr, td_u32 data)
{
    if (g_fd[vi_pipe] < 0) {
        return TD_SUCCESS;
    }

#ifdef OT_GPIO_I2C
    i2c_data.dev_addr = OV5647_I2C_ADDR;
    i2c_data.reg_addr = addr;
    i2c_data.addr_byte_num = OV5647_ADDR_BYTE;
    i2c_data.data = data;
    i2c_data.data_byte_num = OV5647_DATA_BYTE;

    ret = ioctl(g_fd[vi_pipe], GPIO_I2C_WRITE, &i2c_data);
    if (ret) {
        isp_err_trace("GPIO-I2C write failed!\n");
        return ret;
    }
#else
    td_u32 idx = 0;
    td_s32 ret;
    td_u8 buf[I2C_BUF_NUM];

    if (OV5647_ADDR_BYTE == 2) {  /* 2 byte */
        buf[idx] = (addr >> 8) & 0xff;  /* shift 8 */
        idx++;
        buf[idx] = addr & 0xff;
        idx++;
    } else {
    }

    if (OV5647_DATA_BYTE == 2) {  /* 2 byte */
    } else {
        buf[idx] = data & 0xff;
        idx++;
    }

    ret = write(g_fd[vi_pipe], buf, OV5647_ADDR_BYTE + OV5647_DATA_BYTE);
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

void ov5647_prog(ot_vi_pipe vi_pipe, const td_u32 *rom)
{
    ot_unused(vi_pipe);
    ot_unused(rom);
    return;
}

void ov5647_standby(ot_vi_pipe vi_pipe)
{
    ot_unused(vi_pipe);
    return;
}

void ov5647_restart(ot_vi_pipe vi_pipe)
{
    ot_unused(vi_pipe);
    return;
}

static void ov5647_linear_4m30_12bit_init(ot_vi_pipe vi_pipe);

static void ov5647_default_reg_init(ot_vi_pipe vi_pipe)
{
    td_u32 i;
    td_s32 ret = TD_SUCCESS;
    ot_isp_sns_state *pastov5647 = TD_NULL;

    pastov5647 = ov5647_get_ctx(vi_pipe);
    for (i = 0; i < pastov5647->regs_info[0].reg_num; i++) {
        ret += ov5647_write_register(vi_pipe,
            pastov5647->regs_info[0].i2c_data[i].reg_addr,
            pastov5647->regs_info[0].i2c_data[i].data);
    }

    if (ret != TD_SUCCESS) {
        isp_err_trace("write register failed!\n");
    }

    return;
}

void ov5647_init(ot_vi_pipe vi_pipe)
{
    td_bool          init;
    td_s32           ret;
    ot_isp_sns_state *pastov5647 = TD_NULL;

    pastov5647 = ov5647_get_ctx(vi_pipe);
    init        = pastov5647->init;

    ret = ov5647_i2c_init(vi_pipe);
    if (ret != TD_SUCCESS) {
        isp_err_trace("i2c init failed!\n");
        return;
    }

    /* When sensor first init, config all registers */
    if (init == TD_FALSE) {
        ov5647_linear_4m30_12bit_init(vi_pipe);
    } else {
        ov5647_linear_4m30_12bit_init(vi_pipe);
    }

    pastov5647->init = TD_TRUE;
    return;
}

void ov5647_exit(ot_vi_pipe vi_pipe)
{
    td_s32 ret;

    ret = ov5647_i2c_exit(vi_pipe);
    if (ret != TD_SUCCESS) {
        isp_err_trace("OV5647 exit failed!\n");
    }

    return;
}



static void ov5647_linear_4m30_12bit_init(ot_vi_pipe vi_pipe)
{
    td_s32 ret = TD_SUCCESS;

    ret += ov5647_write_register(vi_pipe,0x0100, 0x00);
    ret += ov5647_write_register(vi_pipe,0x0103, 0x01);
    ret += ov5647_write_register(vi_pipe,0x3034, 0x1a);
    ret += ov5647_write_register(vi_pipe,0x3035, 0x21);
    ret += ov5647_write_register(vi_pipe,0x3036, 0x69);
    ret += ov5647_write_register(vi_pipe,0x303c, 0x11);
    ret += ov5647_write_register(vi_pipe,0x3106, 0xf5);
    ret += ov5647_write_register(vi_pipe,0x3821, 0x06);
    ret += ov5647_write_register(vi_pipe,0x3820, 0x00);
    ret += ov5647_write_register(vi_pipe,0x3827, 0xec);
    ret += ov5647_write_register(vi_pipe,0x370c, 0x03);
    ret += ov5647_write_register(vi_pipe,0x3612, 0x5b);
    ret += ov5647_write_register(vi_pipe,0x3618, 0x04);
    ret += ov5647_write_register(vi_pipe,0x5000, 0x06);
    ret += ov5647_write_register(vi_pipe,0x5002, 0x41);
    ret += ov5647_write_register(vi_pipe,0x5003, 0x08);
    ret += ov5647_write_register(vi_pipe,0x5a00, 0x08);
    ret += ov5647_write_register(vi_pipe,0x3000, 0x00);
    ret += ov5647_write_register(vi_pipe,0x3001, 0x00);
    ret += ov5647_write_register(vi_pipe,0x3002, 0x00);
    ret += ov5647_write_register(vi_pipe,0x3016, 0x08);
    ret += ov5647_write_register(vi_pipe,0x3017, 0xe0);
    ret += ov5647_write_register(vi_pipe,0x3018, 0x44);
    ret += ov5647_write_register(vi_pipe,0x301c, 0xf8);
    ret += ov5647_write_register(vi_pipe,0x301d, 0xf0);
    ret += ov5647_write_register(vi_pipe,0x3a18, 0x00);
    ret += ov5647_write_register(vi_pipe,0x3a19, 0xf8);
    ret += ov5647_write_register(vi_pipe,0x3c01, 0x80);
    ret += ov5647_write_register(vi_pipe,0x3b07, 0x0c);
    ret += ov5647_write_register(vi_pipe,0x380c, 0x0b);
    ret += ov5647_write_register(vi_pipe,0x380d, 0x1c);
    ret += ov5647_write_register(vi_pipe,0x3814, 0x11);
    ret += ov5647_write_register(vi_pipe,0x3815, 0x11);
    ret += ov5647_write_register(vi_pipe,0x3708, 0x64);
    ret += ov5647_write_register(vi_pipe,0x3709, 0x12);
    ret += ov5647_write_register(vi_pipe,0x3808, 0x0a);
    ret += ov5647_write_register(vi_pipe,0x3809, 0x20);
    ret += ov5647_write_register(vi_pipe,0x380a, 0x07);
    ret += ov5647_write_register(vi_pipe,0x380b, 0x98);
    ret += ov5647_write_register(vi_pipe,0x3800, 0x00);
    ret += ov5647_write_register(vi_pipe,0x3801, 0x00);
    ret += ov5647_write_register(vi_pipe,0x3802, 0x00);
    ret += ov5647_write_register(vi_pipe,0x3803, 0x00);
    ret += ov5647_write_register(vi_pipe,0x3804, 0x0a);
    ret += ov5647_write_register(vi_pipe,0x3805, 0x3f);
    ret += ov5647_write_register(vi_pipe,0x3806, 0x07);
    ret += ov5647_write_register(vi_pipe,0x3807, 0xa3);
    ret += ov5647_write_register(vi_pipe,0x3811, 0x10);
    ret += ov5647_write_register(vi_pipe,0x3813, 0x06);
    ret += ov5647_write_register(vi_pipe,0x3630, 0x2e);
    ret += ov5647_write_register(vi_pipe,0x3632, 0xe2);
    ret += ov5647_write_register(vi_pipe,0x3633, 0x23);
    ret += ov5647_write_register(vi_pipe,0x3634, 0x44);
    ret += ov5647_write_register(vi_pipe,0x3636, 0x06);
    ret += ov5647_write_register(vi_pipe,0x3620, 0x64);
    ret += ov5647_write_register(vi_pipe,0x3621, 0xe0);
    ret += ov5647_write_register(vi_pipe,0x3600, 0x37);
    ret += ov5647_write_register(vi_pipe,0x3704, 0xa0);
    ret += ov5647_write_register(vi_pipe,0x3703, 0x5a);
    ret += ov5647_write_register(vi_pipe,0x3715, 0x78);
    ret += ov5647_write_register(vi_pipe,0x3717, 0x01);
    ret += ov5647_write_register(vi_pipe,0x3731, 0x02);
    ret += ov5647_write_register(vi_pipe,0x370b, 0x60);
    ret += ov5647_write_register(vi_pipe,0x3705, 0x1a);
    ret += ov5647_write_register(vi_pipe,0x3f05, 0x02);
    ret += ov5647_write_register(vi_pipe,0x3f06, 0x10);
    ret += ov5647_write_register(vi_pipe,0x3f01, 0x0a);
    ret += ov5647_write_register(vi_pipe,0x3a08, 0x01);
    ret += ov5647_write_register(vi_pipe,0x3a09, 0x28);
    ret += ov5647_write_register(vi_pipe,0x3a0a, 0x00);
    ret += ov5647_write_register(vi_pipe,0x3a0b, 0xf6);
    ret += ov5647_write_register(vi_pipe,0x3a0d, 0x08);
    ret += ov5647_write_register(vi_pipe,0x3a0e, 0x06);
    ret += ov5647_write_register(vi_pipe,0x3a0f, 0x58);
    ret += ov5647_write_register(vi_pipe,0x3a10, 0x50);
    ret += ov5647_write_register(vi_pipe,0x3a1b, 0x58);
    ret += ov5647_write_register(vi_pipe,0x3a1e, 0x50);
    ret += ov5647_write_register(vi_pipe,0x3a11, 0x60);
    ret += ov5647_write_register(vi_pipe,0x3a1f, 0x28);
    ret += ov5647_write_register(vi_pipe,0x4001, 0x02);
    ret += ov5647_write_register(vi_pipe,0x4004, 0x04);
    ret += ov5647_write_register(vi_pipe,0x4000, 0x09);
    ret += ov5647_write_register(vi_pipe,0x4837, 0x19);
    ret += ov5647_write_register(vi_pipe,0x4800, 0x24);
    ret += ov5647_write_register(vi_pipe,0x3503, 0x03);
	ret += ov5647_write_register(vi_pipe,0x5001, 0x00);   //额外加的
    ret += ov5647_write_register(vi_pipe,0x0100, 0x01);


    ov5647_default_reg_init(vi_pipe);
  
  
    if (ret != TD_SUCCESS) {
        isp_err_trace("ov5647 write register failed!\n");
        return;
    }

    printf("========================================================================\n");
    printf("vi_pipe:%d,== ov5647 24Mclk 4M30fps(MIPI) 12bit linear init success! ==\n", vi_pipe);
    printf("========================================================================\n");
    return;
}




