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

#include "sc4336_cmos.h"
#include "ss_mpi_isp.h"
#include "ot_mipi_rx.h"

#define I2C_DEV_FILE_NUM     16
#define I2C_BUF_NUM          8

static int g_fd[OT_ISP_MAX_PIPE_NUM] = {[0 ...(OT_ISP_MAX_PIPE_NUM - 1)] = -1};

/*
 * This module sits on SENSOR1_CLK/SENSOR1_RSTN and has no on-module
 * oscillator, so the chip stays dead until the clock source 1 is on.
 * The sample framework drives it via sns_info.sns_clk_src/sns_rst_src, but
 * the PQTool stream framework hardcodes clock source 0 when it opens
 * /dev/ot_mipi_rx (PQT_VI_StartMipi passes a constant 0 to
 * OT_MIPI_ENABLE_SENSOR_CLOCK and never touches the sensor reset), which
 * left i2c dead under PQTools. Pulse reset and enable the clock here so
 * the first i2c access succeeds no matter which framework brought the
 * pipe up; repeating the ioctl pair is a no-op once it is already on.
 */
static void sc4336_sensor_clk_reset_enable(td_void)
{
    sns_clk_source_t clk_src = 1; /* SENSOR1_CLK */
    sns_rst_source_t rst_src = 1; /* SENSOR1_RSTN */
    int fd = open("/dev/ot_mipi_rx", O_RDWR);

    if (fd < 0) {
        isp_err_trace("open /dev/ot_mipi_rx failed!\n");
        return;
    }
    (td_void)ioctl(fd, OT_MIPI_ENABLE_SENSOR_CLOCK, &clk_src);
    (td_void)ioctl(fd, OT_MIPI_RESET_SENSOR, &rst_src);
    (td_void)ioctl(fd, OT_MIPI_UNRESET_SENSOR, &rst_src);
    close(fd);
}

int sc4336_i2c_init(ot_vi_pipe vi_pipe)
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
    ot_isp_sns_commbus *sc4336businfo = TD_NULL;
    sc4336businfo = sc4336_get_bus_info(vi_pipe);
    dev_num = sc4336businfo->i2c_dev;
    (td_void)snprintf_s(dev_file, sizeof(dev_file), sizeof(dev_file) - 1, "/dev/i2c-%u", dev_num);

    g_fd[vi_pipe] = open(dev_file, O_RDWR, S_IRUSR | S_IWUSR);
    if (g_fd[vi_pipe] < 0) {
        isp_err_trace("Open /dev/ot_i2c_drv-%u error!\n", dev_num);
        return TD_FAILURE;
    }

    ret = ioctl(g_fd[vi_pipe], OT_I2C_SLAVE_FORCE, (SC4336_I2C_ADDR >> 1));
    if (ret < 0) {
        isp_err_trace("I2C_SLAVE_FORCE error!\n");
        close(g_fd[vi_pipe]);
        g_fd[vi_pipe] = -1;
        return ret;
    }
#endif

    return TD_SUCCESS;
}

int sc4336_i2c_exit(ot_vi_pipe vi_pipe)
{
    if (g_fd[vi_pipe] >= 0) {
        close(g_fd[vi_pipe]);
        g_fd[vi_pipe] = -1;
        return TD_SUCCESS;
    }
    return TD_FAILURE;
}

td_s32 sc4336_read_register(ot_vi_pipe vi_pipe, td_u32 addr)
{
    ot_unused(vi_pipe);
    ot_unused(addr);
    return TD_SUCCESS;
}

td_s32 sc4336_write_register(ot_vi_pipe vi_pipe, td_u32 addr, td_u32 data)
{
    if (g_fd[vi_pipe] < 0) {
        return TD_SUCCESS;
    }

#ifdef OT_GPIO_I2C
    i2c_data.dev_addr = SC4336_I2C_ADDR;
    i2c_data.reg_addr = addr;
    i2c_data.addr_byte_num = SC4336_ADDR_BYTE;
    i2c_data.data = data;
    i2c_data.data_byte_num = SC4336_DATA_BYTE;

    ret = ioctl(g_fd[vi_pipe], GPIO_I2C_WRITE, &i2c_data);
    if (ret) {
        isp_err_trace("GPIO-I2C write failed!\n");
        return ret;
    }
#else
    td_u32 idx = 0;
    td_s32 ret;
    td_u8 buf[I2C_BUF_NUM];

    if (SC4336_ADDR_BYTE == 2) {  /* 2 byte */
        buf[idx] = (addr >> 8) & 0xff;  /* shift 8 */
        idx++;
        buf[idx] = addr & 0xff;
        idx++;
    } else {
    }

    if (SC4336_DATA_BYTE == 2) {  /* 2 byte */
    } else {
        buf[idx] = data & 0xff;
        idx++;
    }

    ret = write(g_fd[vi_pipe], buf, SC4336_ADDR_BYTE + SC4336_DATA_BYTE);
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

static void sc4336_linear_4m30_10bit_init(ot_vi_pipe vi_pipe);

void sc4336_standby(ot_vi_pipe vi_pipe)
{
    /* standby: stream off via 0x0100 */
    (td_void)sc4336_write_register(vi_pipe, 0x0100, 0x00);
    return;
}

void sc4336_restart(ot_vi_pipe vi_pipe)
{
    /* resume streaming */
    (td_void)sc4336_write_register(vi_pipe, 0x0100, 0x01);
    return;
}

static void sc4336_default_reg_init(ot_vi_pipe vi_pipe)
{
    td_u32 i;
    td_s32 ret = TD_SUCCESS;
    ot_isp_sns_state *pastsc4336 = TD_NULL;

    pastsc4336 = sc4336_get_ctx(vi_pipe);
    for (i = 0; i < pastsc4336->regs_info[0].reg_num; i++) {
        ret += sc4336_write_register(vi_pipe,
            pastsc4336->regs_info[0].i2c_data[i].reg_addr,
            pastsc4336->regs_info[0].i2c_data[i].data);
    }

    if (ret != TD_SUCCESS) {
        isp_err_trace("write register failed!\n");
    }

    return;
}

void sc4336_init(ot_vi_pipe vi_pipe)
{
    td_bool          init;
    td_s32           ret;
    ot_isp_sns_state *pastsc4336 = TD_NULL;

    sc4336_sensor_clk_reset_enable();

    pastsc4336 = sc4336_get_ctx(vi_pipe);
    init        = pastsc4336->init;

    ret = sc4336_i2c_init(vi_pipe);
    if (ret != TD_SUCCESS) {
        isp_err_trace("i2c init failed!\n");
        return;
    }

    /* When sensor first init, config all registers */
    if (init == TD_FALSE) {
        sc4336_linear_4m30_10bit_init(vi_pipe);
    } else {
        sc4336_linear_4m30_10bit_init(vi_pipe);
    }

    pastsc4336->init = TD_TRUE;
    return;
}

void sc4336_exit(ot_vi_pipe vi_pipe)
{
    td_s32 ret;

    ret = sc4336_i2c_exit(vi_pipe);
    if (ret != TD_SUCCESS) {
        isp_err_trace("SC4336 exit failed!\n");
    }

    return;
}

/*
 * SC4336 MIPI 2lane RAW10 2560x1440 linear init.
 * PLL/timing part taken from the rockchip 24MHz xclk table; VTS is written
 * 1500 (instead of 1800@25fps) so the 126MHz pixel clock gives 30fps.
 * 0x3221 (mirror/flip) is intentionally NOT touched: power-on default is
 * no flip, BGGR.
 */
static void sc4336_linear_4m30_10bit_init(ot_vi_pipe vi_pipe)
{
    td_s32 ret = TD_SUCCESS;

    /* software reset, then stream off */
    ret += sc4336_write_register(vi_pipe, 0x0103, 0x01);
    delay_ms(3); /* wait 3ms for internal oscillator stabilization */
    ret += sc4336_write_register(vi_pipe, 0x0100, 0x00);

    /* hold PLL in reset while programming */
    ret += sc4336_write_register(vi_pipe, 0x36e9, 0x80);
    ret += sc4336_write_register(vi_pipe, 0x37f9, 0x80);

    ret += sc4336_write_register(vi_pipe, 0x301f, 0x03);
    ret += sc4336_write_register(vi_pipe, 0x30b8, 0x44);
    ret += sc4336_write_register(vi_pipe, 0x3253, 0x10);
    ret += sc4336_write_register(vi_pipe, 0x3301, 0x0a);
    ret += sc4336_write_register(vi_pipe, 0x3302, 0xff);
    ret += sc4336_write_register(vi_pipe, 0x3305, 0x00);
    ret += sc4336_write_register(vi_pipe, 0x3306, 0x90);
    ret += sc4336_write_register(vi_pipe, 0x3308, 0x08);
    ret += sc4336_write_register(vi_pipe, 0x330a, 0x01);
    ret += sc4336_write_register(vi_pipe, 0x330b, 0xb0);
    ret += sc4336_write_register(vi_pipe, 0x330d, 0xf0);
    ret += sc4336_write_register(vi_pipe, 0x3333, 0x10);
    ret += sc4336_write_register(vi_pipe, 0x335e, 0x06);
    ret += sc4336_write_register(vi_pipe, 0x335f, 0x0a);
    ret += sc4336_write_register(vi_pipe, 0x3364, 0x5e);
    ret += sc4336_write_register(vi_pipe, 0x337d, 0x0e);
    ret += sc4336_write_register(vi_pipe, 0x338f, 0x20);
    ret += sc4336_write_register(vi_pipe, 0x3390, 0x08);
    ret += sc4336_write_register(vi_pipe, 0x3391, 0x09);
    ret += sc4336_write_register(vi_pipe, 0x3392, 0x0f);
    ret += sc4336_write_register(vi_pipe, 0x3393, 0x18);
    ret += sc4336_write_register(vi_pipe, 0x3394, 0x60);
    ret += sc4336_write_register(vi_pipe, 0x3395, 0xff);
    ret += sc4336_write_register(vi_pipe, 0x3396, 0x08);
    ret += sc4336_write_register(vi_pipe, 0x3397, 0x09);
    ret += sc4336_write_register(vi_pipe, 0x3398, 0x0f);
    ret += sc4336_write_register(vi_pipe, 0x3399, 0x0a);
    ret += sc4336_write_register(vi_pipe, 0x339a, 0x18);
    ret += sc4336_write_register(vi_pipe, 0x339b, 0x60);
    ret += sc4336_write_register(vi_pipe, 0x339c, 0xff);
    ret += sc4336_write_register(vi_pipe, 0x33a2, 0x04);
    ret += sc4336_write_register(vi_pipe, 0x33ad, 0x0c);
    ret += sc4336_write_register(vi_pipe, 0x33b2, 0x40);
    ret += sc4336_write_register(vi_pipe, 0x33b3, 0x30);
    ret += sc4336_write_register(vi_pipe, 0x33f8, 0x00);
    ret += sc4336_write_register(vi_pipe, 0x33f9, 0xa0);
    ret += sc4336_write_register(vi_pipe, 0x33fa, 0x00);
    ret += sc4336_write_register(vi_pipe, 0x33fb, 0xe0);
    ret += sc4336_write_register(vi_pipe, 0x33fc, 0x09);
    ret += sc4336_write_register(vi_pipe, 0x33fd, 0x1f);
    ret += sc4336_write_register(vi_pipe, 0x349f, 0x03);
    ret += sc4336_write_register(vi_pipe, 0x34a6, 0x09);
    ret += sc4336_write_register(vi_pipe, 0x34a7, 0x1f);
    ret += sc4336_write_register(vi_pipe, 0x34a8, 0x28);
    ret += sc4336_write_register(vi_pipe, 0x34a9, 0x28);
    ret += sc4336_write_register(vi_pipe, 0x34aa, 0x01);
    ret += sc4336_write_register(vi_pipe, 0x34ab, 0xd0);
    ret += sc4336_write_register(vi_pipe, 0x34ac, 0x02);
    ret += sc4336_write_register(vi_pipe, 0x34ad, 0x10);
    ret += sc4336_write_register(vi_pipe, 0x34f8, 0x1f);
    ret += sc4336_write_register(vi_pipe, 0x34f9, 0x20);
    ret += sc4336_write_register(vi_pipe, 0x3630, 0xc0);
    ret += sc4336_write_register(vi_pipe, 0x3631, 0x84);
    ret += sc4336_write_register(vi_pipe, 0x3633, 0x44);
    ret += sc4336_write_register(vi_pipe, 0x3637, 0x4c);
    ret += sc4336_write_register(vi_pipe, 0x3641, 0x38);
    ret += sc4336_write_register(vi_pipe, 0x3670, 0x56);
    ret += sc4336_write_register(vi_pipe, 0x3674, 0xc0);
    ret += sc4336_write_register(vi_pipe, 0x3675, 0xa0);
    ret += sc4336_write_register(vi_pipe, 0x3676, 0xa0);
    ret += sc4336_write_register(vi_pipe, 0x3677, 0x84);
    ret += sc4336_write_register(vi_pipe, 0x3678, 0x88);
    ret += sc4336_write_register(vi_pipe, 0x3679, 0x8d);
    ret += sc4336_write_register(vi_pipe, 0x367c, 0x09);
    ret += sc4336_write_register(vi_pipe, 0x367d, 0x0b);
    ret += sc4336_write_register(vi_pipe, 0x367e, 0x08);
    ret += sc4336_write_register(vi_pipe, 0x367f, 0x0f);
    ret += sc4336_write_register(vi_pipe, 0x3696, 0x44);
    ret += sc4336_write_register(vi_pipe, 0x3697, 0x54);
    ret += sc4336_write_register(vi_pipe, 0x3698, 0x54);
    ret += sc4336_write_register(vi_pipe, 0x36a0, 0x0f);
    ret += sc4336_write_register(vi_pipe, 0x36a1, 0x1f);
    ret += sc4336_write_register(vi_pipe, 0x36b0, 0x81);
    ret += sc4336_write_register(vi_pipe, 0x36b1, 0x83);
    ret += sc4336_write_register(vi_pipe, 0x36b2, 0x85);
    ret += sc4336_write_register(vi_pipe, 0x36b3, 0x8b);
    ret += sc4336_write_register(vi_pipe, 0x36b4, 0x09);
    ret += sc4336_write_register(vi_pipe, 0x36b5, 0x0b);
    ret += sc4336_write_register(vi_pipe, 0x36b6, 0x0f);
    ret += sc4336_write_register(vi_pipe, 0x36ea, 0x07);
    ret += sc4336_write_register(vi_pipe, 0x36eb, 0x04);
    ret += sc4336_write_register(vi_pipe, 0x36ec, 0x0c);
    ret += sc4336_write_register(vi_pipe, 0x36ed, 0xaa);
    ret += sc4336_write_register(vi_pipe, 0x370f, 0x01);
    ret += sc4336_write_register(vi_pipe, 0x3722, 0x09);
    ret += sc4336_write_register(vi_pipe, 0x3724, 0x21);
    ret += sc4336_write_register(vi_pipe, 0x3771, 0x09);
    ret += sc4336_write_register(vi_pipe, 0x3772, 0x05);
    ret += sc4336_write_register(vi_pipe, 0x3773, 0x05);
    ret += sc4336_write_register(vi_pipe, 0x377a, 0x0f);
    ret += sc4336_write_register(vi_pipe, 0x377b, 0x1f);
    ret += sc4336_write_register(vi_pipe, 0x37fa, 0x07);
    ret += sc4336_write_register(vi_pipe, 0x37fb, 0x31);
    ret += sc4336_write_register(vi_pipe, 0x37fc, 0x11);
    ret += sc4336_write_register(vi_pipe, 0x37fd, 0x16);
    ret += sc4336_write_register(vi_pipe, 0x3905, 0x8c);
    ret += sc4336_write_register(vi_pipe, 0x391d, 0x04);
    ret += sc4336_write_register(vi_pipe, 0x3926, 0x21);
    ret += sc4336_write_register(vi_pipe, 0x3933, 0x80);
    ret += sc4336_write_register(vi_pipe, 0x3934, 0x03);
    ret += sc4336_write_register(vi_pipe, 0x3935, 0x00);
    ret += sc4336_write_register(vi_pipe, 0x3936, 0x08);
    ret += sc4336_write_register(vi_pipe, 0x3937, 0x74);
    ret += sc4336_write_register(vi_pipe, 0x3938, 0x6f);
    ret += sc4336_write_register(vi_pipe, 0x3939, 0x00);
    ret += sc4336_write_register(vi_pipe, 0x393a, 0x00);
    ret += sc4336_write_register(vi_pipe, 0x39dc, 0x02);

    /* initial exposure 450 lines = 10ms (1/100s) with 4x analog gain.
     * Exposure regs are LSB=1/16 line: write lines<<4, so 450 = 0x1C20 ->
     * 0x3e00=0x01/0x3e01=0xc2/0x3e02=0x00 (0x3e02[3:0] is the fraction,
     * kept 0). Must stay below VTS(1500). Bright first frames instead of
     * sitting dark until AE converges; AE takes over from init_exposure. */
    ret += sc4336_write_register(vi_pipe, 0x3e00, 0x01);
    ret += sc4336_write_register(vi_pipe, 0x3e01, 0xc2);
    ret += sc4336_write_register(vi_pipe, 0x3e02, 0x00);
    ret += sc4336_write_register(vi_pipe, 0x3e09, 0x09); /* 4x analog gain */

    ret += sc4336_write_register(vi_pipe, 0x440e, 0x02);
    ret += sc4336_write_register(vi_pipe, 0x4509, 0x28);
    ret += sc4336_write_register(vi_pipe, 0x450d, 0x32);
    ret += sc4336_write_register(vi_pipe, 0x5000, 0x06);
    ret += sc4336_write_register(vi_pipe, 0x5799, 0x46);
    ret += sc4336_write_register(vi_pipe, 0x579a, 0x77);
    ret += sc4336_write_register(vi_pipe, 0x57d9, 0x46);
    ret += sc4336_write_register(vi_pipe, 0x57da, 0x77);
    ret += sc4336_write_register(vi_pipe, 0x5ae0, 0xfe);
    ret += sc4336_write_register(vi_pipe, 0x5ae1, 0x40);
    ret += sc4336_write_register(vi_pipe, 0x5ae2, 0x38);
    ret += sc4336_write_register(vi_pipe, 0x5ae3, 0x30);
    ret += sc4336_write_register(vi_pipe, 0x5ae4, 0x28);
    ret += sc4336_write_register(vi_pipe, 0x5ae5, 0x38);
    ret += sc4336_write_register(vi_pipe, 0x5ae6, 0x30);
    ret += sc4336_write_register(vi_pipe, 0x5ae7, 0x28);
    ret += sc4336_write_register(vi_pipe, 0x5ae8, 0x3f);
    ret += sc4336_write_register(vi_pipe, 0x5ae9, 0x34);
    ret += sc4336_write_register(vi_pipe, 0x5aea, 0x2c);
    ret += sc4336_write_register(vi_pipe, 0x5aeb, 0x3f);
    ret += sc4336_write_register(vi_pipe, 0x5aec, 0x34);
    ret += sc4336_write_register(vi_pipe, 0x5aed, 0x2c);

    /* release PLL */
    ret += sc4336_write_register(vi_pipe, 0x36e9, 0x53);
    ret += sc4336_write_register(vi_pipe, 0x37f9, 0x23);

    /* VTS=1500 @ pclk 126MHz, HTS 2800 -> 30fps (rockchip table ships 1800 -> 25fps) */
    ret += sc4336_write_register(vi_pipe, 0x320e, (SC4336_VMAX_4M_30FPS_10BIT_LINEAR >> 8) & 0xff);
    ret += sc4336_write_register(vi_pipe, 0x320f, SC4336_VMAX_4M_30FPS_10BIT_LINEAR & 0xff);

    /* stream on */
    ret += sc4336_write_register(vi_pipe, 0x0100, 0x01);
    delay_ms(10); /* wait 10ms before first frame */

    sc4336_default_reg_init(vi_pipe);

    if (ret != TD_SUCCESS) {
        isp_err_trace("sc4336 write register failed!\n");
        return;
    }

    printf("========================================================================\n");
    printf("vi_pipe:%d,== SC4336 24Mclk 4M30fps(MIPI 2lane) 10bit linear init success! ==\n", vi_pipe);
    printf("========================================================================\n");
    return;
}
