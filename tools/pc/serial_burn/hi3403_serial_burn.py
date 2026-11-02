#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
hi3403_serial_burn.py — hi3403/SS928V100 串口烧写工具（Ubuntu/Linux 版）

对标 Windows 端 ToolPlatform/BurnTool 的串口烧写流程，仅用 Python3 标准库
（termios），无需安装 pyserial。

烧写原理（与 ToolPlatform 在 SD3403 上的实际行为一致，实板实测 +
libburn.dll TransportPartTwo 反汇编 + 板端 u-boot v2020.01 源码三方定论）：
  1. 工具先启动并监听串口，然后给单板上电；
  2. 【引导字节握手】板上引导程序上电自检（uart_self_boot_check）发 5 轮
     ×5 个引导字节（板上实发 0x20 空格），每轮开 10ms 窗等 PC 回单个
     0xAA；命中即写 START_MAGIC 进入下载接收态。5 轮全败板子继续正常
     启动（eMMC 无效时打 "\nE7D6"）。DLL 侧对应 ReceiveBootInfo
     （BOOT_INFO=" "×5 / BARE_BURN=" "×10，总窗 ~30s，命中回 1 字节
     0xAA）。工具在此阶段不发任何其它字节；
  3. 【TYPE 帧握手】工具连发 TYPE 帧（BD 00 FF 01 ...，13ms/轮），芯片
     下载接收机应答 15 字节 0xBD 帧（flags/版本/systemId）。TYPE 无应答
     时按镜像内容自动识别布局直传（接收机也可能不实现 TYPE 解析）；
  4. 工具按版本解析镜像布局（SS928=版本 7：PubKey/HslKey/HslCode/
     HeadData/Boot 区），依序发送——FILE 帧字段 <len><addr>（长度在前），
     发出后【不等应答】；DATA/EOT 逐帧等 0xAA；
  5. 收完 boot 启动（"start download process."），进入 AB/CD 命令循环
     （common/download_process.c）；工具用 AB/CD 帧驱动 mmc write 写入
     eMMC 扇区 0、回读 cmp 校验。

  本流程不需要 bootrom 串口烧写 strap（FAST_BOOT_MODE）。Orange Pi Ai Fly
  板上该 strap 由网口管脚上电锁存值决定、用户不可切换，ToolPlatform 在此
  板上走的就是上述流程。

TYPE 帧协议（libburn GetTypeFrame/SendTypeFrame，串口裸烧即用）：
  BD 00 FF 01 <type:4 大端> <ddrOrFlash:4 大端> <crc16:2 大端>（14 字节）
  CRC=crc16_uboot（u-boot 查表+补 2 轮零字节），覆盖前 12 字节；
  应答 15 字节：[0]=BD [1]=flags [4..7]=版本 [8..11]=systemId
  [12..13]=CRC [14]=0xAA；单轮收发窗 13ms，无应答立即重发。

FE/DA 帧协议（gsl drivers/uart/uart.c）：
  FILE 帧：FE 00 FF <type=01> <len:4 大端> <addr:4 大端> <crc16:2 大端>（14 字节）
  DATA 帧：DA <seq> <~seq> <payload≤1024> <crc16:2>
  EOT  帧：ED <seq> <~seq> <crc16:2>（5 字节）
  每帧芯片回 ACK=0xAA / NAK=0x55。

AB/CD 命令帧协议（common/download_process.c）：
  AB 头帧：AB <lenHi> <lenLo> <crcHi> <crcLo>（5 字节；len=命令长度，
           crc=crc16_uboot(前 3 字节)，大端）
  CD 命令帧：CD <命令串> <crcHi> <crcLo>（crc=crc16_uboot(CD+命令)）
  应答：AB/CD 帧各回 ACK=0xAA / NAK=0x55；命令执行完后回 [EOT](OK) 或
        [EOT](ERROR)。CRC 算法同 u-boot lib/crc16.c（查表，表后补 2 轮
        零字节）。

U-Boot 端镜像上传采用标准 XMODEM-1K（loadx，u-boot xyzModem 实现）。

示例：
  # 解析镜像头，检查 4G/8G 与自描述长度
  ./hi3403_serial_burn.py inspect --image boot_image_8G.bin

  # 握手自检：等 U-Boot 引导字节并回 ACK（先启动本命令，再给单板上电）
  ./hi3403_serial_burn.py probe --port /dev/ttyUSB0 --ack

  # 完整烧写（写 eMMC 扇区 0）：先启动命令，再给单板上电
  ./hi3403_serial_burn.py burn --port /dev/ttyUSB0 --image boot_image_8G.bin

  # 单板上 U-Boot 控制台可正常打断 autoboot 时，跳过握手直接烧写
  ./hi3403_serial_burn.py burn --port /dev/ttyUSB0 --image boot_image_8G.bin --skip-download

  # 人工透传 U-Boot 控制台（Ctrl+] 退出）
  ./hi3403_serial_burn.py console --port /dev/ttyUSB0
"""

import argparse
import binascii
import os
import re
import select
import struct
import sys
import termios
import time

# ---------------------------------------------------------------------------
# 常量（来源见注释，均为 gsl 源码定义）
# ---------------------------------------------------------------------------

# gsl cfg.mk / include/ss928v100/platform.h
RAM_BASE = 0x04010000          # cfg.mk RAM_BASE（片内 SRAM）
STACK_SIZE = 0xA00             # platform.h STACK_SIZE
STEP1_ADDR = RAM_BASE + STACK_SIZE   # CP_STEP1_ADDR，bootrom 收 step1 的落点
STEP1_SIZE = 0x10000           # SECURE_IMAGE_STEP1_SIZE：64KB（bootrom 阶段收取）
STEP2_SIZE = 0x3C00            # SECURE_IMAGE_STEP2_SIZE：15KB（gsl 阶段收取）
STEP2_ADDR = 0x04020A00        # libburn GetChipVer11FileList：fi[0x6c4]
DDR_DOWNLOAD_ADDR = 0x41000000  # DDR_DOWNLOAD_ADDR，整个镜像的 DDR 落点

# libburn TransportPartOne 裸烧首传（GetChipVer11FileList：fi[0x264]=0x04013000、
# fi[0x268]=0x48；数据为 DLL .rdata 内嵌 g_preStep0_CHIPVER11，ddrOrFlash==0
# 即 eMMC 目标所用的变体）——bootrom 在收镜像头之前先收这 72 字节小代码块
#（ARM64 代码，含 DEADBEEF/"DOWN" 标记字）
PRE_STEP0_ADDR = 0x04013000
PRE_STEP0 = bytes.fromhex(
    "fd7bbfa9a001005841010018010000b98001005801010018014400b81e0000b9"
    "fd7bc1a8c0035fd6efbeaddeefbeadde4e574f44756a697a3c01021100000000"
    "4001021100000000")

# libburn IsGslStartup：镜像 +0x1800 处 LE32 等于该值 → this[0x158]=1，
# BurnDdrTableDataBySerialOrNet 才会追加 15KB 参数区（this+0x5c0）传输
GSL_STARTUP_MAGIC = 0x3C78691E

# gsl include/flash_map.h
CFG_PARAM_SIZE = 0x2B10        # CFG_PARAM_SIZE
GSL_KEY_AREA_OFF = 0x1200      # gsl_key_area_s 在镜像内的偏移
PARAMS_AREA_OFF_BASE = 0x1E00  # BOOTLOADER_PARAMS_AREA_ADDR_OFFSET
BOOT_CODE_ID_OFF_BASE = 0x20F0  # BOOTLOADER_BOOT_CODE_ID_OFFSET（不含 CFG_PARAM_SIZE）
RSA_4096_LEN = 0x200

# 帧协议（gsl drivers/uart/uart.c，--bootrom 模式）
XHEAD_FILE = 0xFE              # XFILE / XSTART
XHEAD_DATA = 0xDA              # XDATA
XHEAD_EOT = 0xED               # XEOT
ACK_BYTE = 0xAA
NAK_BYTE = 0x55
LOAD_RAM = 0x01
XUSER_DATA_LENGTH = 1024       # 单个 DATA 帧负载

# selfboot 握手与 AB/CD 命令帧
# 引导字节：板上引导程序上电自检（uart_self_boot_check）发 5 轮×5 个
# 0x20（每轮开 10ms 窗等 PC 回 1 个 0xAA）；新版源码用 0x1F，两种都认。
# 详细参数见 boot_info_gate 一节的常量定义。
BOOT_FLAG_BYTES = (0x20, 0x1F)
XHEAD_AB = 0xAB                # download_process.c XHEAD
XHEAD_CD = 0xCD                # download_process.c XCMD
DOWNLOAD_READY_MARK = b"start download process"   # download_boot() 打印
MAX_CMD_PAYLOAD = 1021         # cmd_len(=len+3) 不得超过 MAX_BUFF_SIZE(1024)

# TYPE 帧（libburn GetTypeFrame/SendTypeFrame，串口裸烧即用）
XHEAD_TYPE = 0xBD

# U-Boot 交互默认值
DEFAULT_BAUD = 115200
DEFAULT_LOAD_ADDR = 0x45000000  # loadx 缓冲（避开 0x41000000 的镜像与 u-boot 自身）
DEFAULT_READ_ADDR = 0x46000000  # 回读校验缓冲
ENV_OFFSET_BLK = 0x800          # env 位于 boot 盘 1MB（CONFIG_ENV_OFFSET=0x100000）

# gsl err_print 输出形如 "\nG<type>S<idx>"，常见组合含义
# （boot/ss928v100/main.c、boot/checkup.c）
GSL_ERR_HINTS = {
    "31": "数据通道类型未知（DATA_CHANNEL_TYPE_REG 异常）",
    "42": "串口收取参数区头（step2）失败",
    "43": "SDIO 通道收取参数区失败",
    "51": "OEM 根公钥校验失败", "52": "bootloader key 区签名失败",
    "53": "key 区 MSID 不匹配", "54": "key 区版本不符", "55": "证书 ID 错",
    "56": "key 区结构版本错", "61": "params 区签名失败", "62": "params 区 MSID",
    "63": "params 区版本", "64": "params 区 params_id 错",
    "65": "params 区结构版本错", "66": "镜像头长度自洽性检查失败",
    "91": "镜像从 0x41000000 拷贝到入口地址失败",
    "92": "boot 区二次签名失败", "93": "boot 区签名失败",
    "94": "boot 区 MSID", "95": "boot 区版本", "96": "boot code id 错",
    "97": "boot 区结构版本错",
    "f1": "klad 会话密钥装载失败", "f2": "klad 会话密钥装载失败",
    "f3": "AES-CBC 解密失败",
}


# ANSI 颜色（stdout 重定向到文件时自动禁用）
_TTY = sys.stdout.isatty()
C_TITLE = "1;36"               # 阶段标题：亮青
C_OK = "1;32"                  # 成功/关键事件：亮绿
C_WARN = "33"                  # 等待/提示：黄
C_ERR = "1;31"                 # 错误：亮红


def _c(color, s):
    return "\033[%sm%s\033[0m" % (color, s) if _TTY else s


def log(msg, color=None):
    sys.stdout.write((_c(color, msg) if color else msg) + "\n")
    sys.stdout.flush()


def progress_bar(done, total, verbose=False):
    """统一单行进度条（原地刷新，24 字符宽 + 计数）——FE/DA 帧传输与
    xmodem 上传共用。verbose 时不画，避免与逐字节日志交叉刷屏。"""
    if verbose or total == 0:
        return
    pct = done * 100 // total
    filled = pct * 24 // 100
    sys.stdout.write("\r  %s%s %3d%% (%d/%d)"
                     % ("█" * filled, "·" * (24 - filled), pct, done, total))
    sys.stdout.flush()
    if done >= total:
        sys.stdout.write("\n")
        sys.stdout.flush()


class BurnError(Exception):
    pass


# ---------------------------------------------------------------------------
# 串口（termios 原生实现，无第三方依赖）
# ---------------------------------------------------------------------------

def list_serial_devices():
    """列出可用的 USB 串口设备（by-id 名称最稳定）"""
    import glob
    out = []
    for pat in ("/dev/serial/by-id/*", "/dev/ttyUSB*", "/dev/ttyACM*"):
        out.extend(sorted(glob.glob(pat)))
    return out


class Serial(object):
    def __init__(self, dev, baud=DEFAULT_BAUD):
        try:
            self.fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except FileNotFoundError:
            devs = list_serial_devices()
            hint = "\n".join("  %s" % d for d in devs) if devs \
                else "  （没有发现任何 USB 串口适配器）"
            raise BurnError(
                "串口设备 %s 不存在。当前可用：\n%s\n"
                "插上 USB 转 TTL 后用 dmesg | tail 看新出现的设备名，"
                "再用 --port 指定。" % (dev, hint))
        except PermissionError:
            raise BurnError(
                "无权访问 %s：把当前用户加入 dialout 组"
                "（sudo usermod -aG dialout $USER，重新登录生效），"
                "或用 sudo 运行。" % dev)
        try:
            self._raw(baud)
            termios.tcflush(self.fd, termios.TCIOFLUSH)
        except Exception:
            os.close(self.fd)
            raise

    def _raw(self, baud):
        iflag, oflag, cflag, lflag, ispeed, ospeed, cc = termios.tcgetattr(self.fd)
        iflag = 0                      # 关闭输入转换/流控
        oflag = 0                      # 关闭 ONLCR 等输出转换
        cflag = (cflag & ~(termios.PARENB | termios.CSTOPB | termios.CSIZE |
                           termios.HUPCL))
        try:
            cflag &= ~termios.CRTSCTS  # 部分平台无此宏
        except AttributeError:
            pass
        cflag |= termios.CS8 | termios.CLOCAL | termios.CREAD
        lflag = 0                      # 非规范模式
        cc = list(cc)
        cc[termios.VMIN] = 0
        cc[termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW,
                          [iflag, oflag, cflag, lflag, ispeed, ospeed, cc])
        self.set_baud(baud)

    def set_baud(self, baud):
        attrs = termios.tcgetattr(self.fd)
        attrs[4] = attrs[5] = getattr(termios, "B%d" % baud)
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)

    def close(self):
        try:
            os.close(self.fd)
        except OSError:
            pass

    def write(self, data):
        while data:
            n = os.write(self.fd, data)
            data = data[n:]

    def unread(self, data):
        """把读出来的字节推回输入流前端（应答字节与后续标记串合块到达时，
        不能把 ACK 之后的内容丢掉——如 boot ACK 与 "start download process"
        同块到达）"""
        self._pushback = getattr(self, "_pushback", b"") + data

    def read(self, timeout=0.1, maxbuf=4096):
        """读一段可用数据：timeout 秒窗口内收到即返回，超时返回 b''"""
        end = time.time() + timeout
        pb = getattr(self, "_pushback", b"")
        if pb:
            out, self._pushback = pb[:maxbuf], pb[maxbuf:]
            return out
        out = b""
        while time.time() < end:
            r = select.select([self.fd], [], [],
                              max(0.0, min(0.05, end - time.time())))[0]
            if not r:
                continue
            try:
                chunk = os.read(self.fd, maxbuf - len(out))
            except OSError:
                break
            if not chunk:
                break
            out += chunk
            if len(out) >= maxbuf:
                break
            return out               # 拿到即返回，降低应答延迟
        return out

    def drain(self, quiet=0.1):
        """丢弃当前缓冲，直到静默 quiet 秒"""
        end = time.time() + quiet
        while True:
            data = self.read(0.05)
            if not data and time.time() >= end:
                return
            end = time.time() + quiet

    def flush_input(self, quiet=0.008):
        """丢弃已到达与随后 quiet 秒内的输入字节（libburn SendFrameACK
        发帧前 ClearRecvBuff 的等价语义：防止陈旧字节冒充帧应答）"""
        self._pushback = b""
        try:
            termios.tcflush(self.fd, termios.TCIFLUSH)
        except termios.error:
            pass
        end = time.time() + quiet
        while time.time() < end:
            data = self.read(max(0.001, end - time.time()))
            if not data:
                break


# ---------------------------------------------------------------------------
# 帧协议：CRC16 与帧构造
# ---------------------------------------------------------------------------

def crc16_xmodem(data):
    """CRC-16/XMODEM：poly 0x1021，初值 0，不反射。
    仅 gsl uart.c 参考实现用（串口烧写链路实际走 crc16_uboot，见下）。"""
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if (crc & 0x8000) else (crc << 1)
            crc &= 0xFFFF
    return crc


def _build_crc16_table():
    """u-boot lib/crc16.c crc16_tab：x^16+x^12+x^5+1，MSB first（256 项）"""
    tab = []
    for i in range(256):
        crc = i << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if (crc & 0x8000) else (crc << 1)
            crc &= 0xFFFF
        tab.append(crc)
    return tab


_CRC16_TAB = _build_crc16_table()


def crc16_uboot(data):
    """u-boot download_process.c calc_crc16 的逐行移植：
    查表 crc16 = ((crc<<8)|b) ^ tab[crc>>8]，结束后再补 2 轮零字节。
    向量（与源码编译出的 C 参考交叉验证）：
      crc16_uboot(b"AB\\x00\\x08") == 0xCC65
      crc16_uboot(b"\\xCDmmc dev 0") == 0x121F
      crc16_uboot(b"123456789") == 0x31C3
    """
    crc = 0
    for b in data:
        crc = (((crc << 8) | b) ^ _CRC16_TAB[(crc >> 8) & 0xFF]) & 0xFFFF
    for _ in range(2):
        crc = ((crc << 8) ^ _CRC16_TAB[(crc >> 8) & 0xFF]) & 0xFFFF
    return crc


def ab_frame(payload_len):
    """AB 头帧：AB <len:2 大端> <crc:2 大端>，crc 覆盖前 3 字节"""
    body = struct.pack(">BH", XHEAD_AB, payload_len)
    return body + struct.pack(">H", crc16_uboot(body))


def cd_frame(payload):
    """CD 命令帧：CD <命令> <crc:2 大端>，crc 覆盖 CD+命令"""
    body = bytes([XHEAD_CD]) + payload
    return body + struct.pack(">H", crc16_uboot(body))


def file_frame(addr, length, ftype=LOAD_RAM):
    """FILE 头帧：FE 00 FF <type> <len:4BE> <addr:4BE> <crc:2BE>。
    字段序=长度在前、地址在后！libburn SendHeadFrame(this, edx, r8d) 的
    帧体按参数序写字节：SendFileInfo 传 edx=fi[0x108]=长度、r8d=fi[0x104]
    =地址（SendFile 同理 edx=DataInfo.len、r8d=DataInfo.addr），与 gsl
    uart.c 的 PROC_BYTE_FILE_LENG0..3 在前一致。此前误读为 <addr><len>，
    实板把 0x04013000 当长度→等 67MB 数据→DATA 帧石沉大海→E4D2（实测
    踩坑）。CRC=Common::calc_crc16（u-boot 查表算法+补 2 轮零字节），
    覆盖前 12 字节。"""
    body = struct.pack(">BBBBII", XHEAD_FILE, 0x00, 0xFF, ftype, length, addr)
    return body + struct.pack(">H", crc16_uboot(body))


def data_frame(seq, payload):
    """DATA 帧：DA <seq> <~seq> <payload> <crc:2BE>，CRC 覆盖前 3+size
    字节（SendDataFrame：calc_crc16(frame, size+3)）。"""
    body = struct.pack(">BBB", XHEAD_DATA, seq & 0xFF, (~seq) & 0xFF) + payload
    return body + struct.pack(">H", crc16_uboot(body))


def eot_frame(seq):
    """EOT 帧：ED <seq> <~seq> <crc:2BE>，CRC 覆盖前 3 字节
    （SendTailFrame：calc_crc16(frame, 3)）。"""
    body = struct.pack(">BBB", XHEAD_EOT, seq & 0xFF, (~seq) & 0xFF)
    return body + struct.pack(">H", crc16_uboot(body))


def split_payload(data):
    """按 XUSER_DATA_LENGTH 切片；返回 (chunks, eot_seq)。
    DATA 帧序号 seq 从 1 起；EOT 序号 = 分片数+1 —— gsl uart.c 定论
    （parse_eot_frame：EOT seq 必须等于 exp_frame_idx；最后一个 DATA 帧
    收完后 exp_frame_idx 已推进到 total_frame=(len-1)/1024+2=分片数+1）。
    实板 E4D2@EOT 的根因（此前按 libburn SendTailFrame 误发分片数）。"""
    total = (len(data) + XUSER_DATA_LENGTH - 1) // XUSER_DATA_LENGTH
    chunks = [data[i * XUSER_DATA_LENGTH:(i + 1) * XUSER_DATA_LENGTH]
              for i in range(total)]
    return chunks, total + 1


# ---------------------------------------------------------------------------
# boot_image 解析（自描述字段，公式同 gsl boot/checkup.c）
# ---------------------------------------------------------------------------

def parse_boot_image(data):
    if len(data) < 0x2400:
        raise BurnError("镜像太小（%d 字节），不像 boot_image" % len(data))
    gsl_len = struct.unpack_from("<I", data, GSL_KEY_AREA_OFF + 8)[0]
    pa = PARAMS_AREA_OFF_BASE + gsl_len
    if pa + 0x20 > len(data):
        raise BurnError("镜像异常：params 区超出文件（gsl_code_area_len=0x%x）"
                        % gsl_len)
    boot_entry = struct.unpack_from("<Q", data, pa + 0x8)[0]
    unchecked, checked, boot_area = struct.unpack_from("<III", data, pa + 0x10)
    if (unchecked + checked + 2 * RSA_4096_LEN) != boot_area:
        raise BurnError("镜像异常：unchecked(0x%x)+checked(0x%x)+2*RSA != "
                        "boot_area_len(0x%x)" % (unchecked, checked, boot_area))
    total_len = (BOOT_CODE_ID_OFF_BASE + CFG_PARAM_SIZE) + gsl_len + \
        unchecked + checked + 2 * RSA_4096_LEN
    return {
        "gsl_code_area_len": gsl_len,
        "params_area_off": pa,
        "boot_entry_point": boot_entry,
        "unchecked_area_len": unchecked,
        "checked_area_len": checked,
        "boot_area_len": boot_area,
        "total_len": total_len,
        "file_size": len(data),
        "size_match": total_len == len(data),
    }


# ---------------------------------------------------------------------------
# 阶段 1：bootrom + gsl 下载（帧协议）
# ---------------------------------------------------------------------------

class Downloader(object):
    def __init__(self, ser, verbose=False):
        self.ser = ser
        self.verbose = verbose
        self._noise = b""
        self._t0 = time.time()
        self.saw_e4d2 = False

    def _t(self):
        """相对 Downloader 创建时刻的秒数（trace 时间轴）"""
        return time.time() - self._t0

    def _trace_rx(self, data):
        """verbose：打印收到的原始字节；单字节 ACK/NAK 不打（逐帧刷屏）"""
        if (self.verbose and data
                and (len(data) > 1 or data[0] not in (ACK_BYTE, NAK_BYTE))):
            log("  [RX +%6.3fs] %s"
                % (self._t(), binascii.hexlify(data[:48]).decode()))

    def _trace_tx(self, kind, frame, note=""):
        if self.verbose:
            log("  [TX +%6.3fs] %-4s %3dB %s %s"
                % (self._t(), kind, len(frame),
                   binascii.hexlify(frame[:8]).decode(), note))

    def _on_noise(self, data):
        """解析芯片侧非应答字节：gsl 错误码 \nG<type>S<idx>，其余横幅按需打印"""
        if self.verbose and data:
            text = "".join(chr(c) if 32 <= c < 127 else "." for c in data)
            log("  [串口] %-32s %s"
                % (binascii.hexlify(data).decode(), text))
        for mark, code in ((b"\nE4D2", "E4D2"), (b"\nE7D6", "E7D6")):
            if mark in data:
                if code == "E4D2":
                    self.saw_e4d2 = True
                    hint = "bootrom 下载分支失败码：帧被拒/被清/等待超时"
                else:
                    hint = "bootrom 上电广播：引导字节无人应答"
                log("  [bootrom] 收到状态码 %s（+%6.3fs）：%s"
                    % (code, self._t(), hint))
        self._noise += data
        while True:
            i = self._noise.find(b"\nG")
            if i < 0 or len(self._noise) - i < 5:
                break
            code = chr(self._noise[i + 2]) + chr(self._noise[i + 4])
            hint = GSL_ERR_HINTS.get(code, "未知错误")
            log("  [gsl] 错误码 G%sS%s： %s" % (self._noise[i + 2:i + 3].decode(),
                                                self._noise[i + 4:i + 5].decode(),
                                                hint))
            self._noise = self._noise[i + 5:]
        if len(self._noise) > 512:
            self._noise = b""
        self.stray = getattr(self, "stray", bytearray()) + data
        if len(self.stray) > 256:
            del self.stray[:-256]

    def _wait_ack(self, timeout):
        """等待 ACK/NAK；其余字节进 _on_noise。返回 'ack'/'nak'/None。
        应答字节后同块到达的内容经 unread 推回输入流（如 boot ACK 与
        "start download process" 合块——丢掉会错过 WaitBootRun）。"""
        end = time.time() + timeout
        while time.time() < end:
            data = self.ser.read(max(0.01, min(0.1, end - time.time())))
            if data:
                self._trace_rx(data)
                for i, b in enumerate(data):
                    if b == ACK_BYTE or b == NAK_BYTE:
                        self.ser.unread(data[i + 1:])
                        self._on_noise(data[:i])
                        return "ack" if b == ACK_BYTE else "nak"
                self._on_noise(data)
        return None

    def _progress(self, seq, total):
        """单行进度条（统一 progress_bar，verbose 时静默）"""
        progress_bar(seq, total, self.verbose)

    MAX_SEG_RESTARTS = 3

    def send_file(self, data, addr, label, file_timeout=180.0):
        """一次完整传输：FILE 帧 + DATA 帧 + EOT，直至 ACK。

        段级自愈（实板 E4D2 排查结论）：bootrom 进下载态/执行上一段时存在
        就绪窗——过早的 FILE 帧可能被 RX FIFO 清空，且 FILE 等到的 0xAA
        可能是模式切换确认（幻影 ACK）。DATA 帧无应答时不再直接报错，而是
        从 FILE 帧整段重发（libburn SendFrameACK 对 FILE 本就带 200 次重试
        语义），重新与芯片同步，直至 file_timeout。"""
        chunks, eot_seq = split_payload(data)
        log("  [%s] 大小 %d 字节，%d 个 DATA 帧，目标地址 0x%08X"
            % (label, len(data), len(chunks), addr))
        deadline = time.time() + file_timeout

        for restart in range(1 + self.MAX_SEG_RESTARTS):
            if time.time() > deadline:
                break
            if restart:
                sys.stdout.write("\n")
                sys.stdout.flush()
                log("  [%s] 第 %d/%d 次整段重发（重发 FILE 帧与芯片重新同步）"
                    % (label, restart, self.MAX_SEG_RESTARTS))
                self.ser.flush_input()
            self.stray = bytearray()

            # --- FILE 帧：反复发送直到首个 ACK；同时收集芯片发来的其他字节
            #（XMODEM 'C' 请求、杂散输出）——bootrom 层若不认 FILE 帧会在
            # 这里显形 ---
            n_file = 0
            while True:
                if time.time() > deadline:
                    raise BurnError("[%s] 等待 FILE 帧应答超时（%.0fs）；"
                                    "期间芯片杂散字节：%s"
                                    % (label, file_timeout,
                                       binascii.hexlify(bytes(self.stray[-32:])
                                                        ).decode() or "无"))
                n_file += 1
                ff = file_frame(addr, len(data))
                self._trace_tx("FILE", ff, "addr=0x%08X len=%d 重发#%d"
                               % (addr, len(data), n_file))
                t_sent = time.time()
                self.ser.write(ff)
                r = self._wait_ack(0.4)
                if r == "ack":
                    if self.verbose:
                        log("  [RX +%6.3fs] FILE 应答（距发送 %.0f ms）"
                            % (self._t(), (time.time() - t_sent) * 1000))
                    break
                if r == "nak":
                    log("  [%s] FILE 帧被 NAK，重发" % label)
                    continue
                if b"C" in self.stray:
                    log("  [%s] 芯片请求 XMODEM（'C'）——切换 XMODEM-1K 传输"
                        % label)
                    self.stray.clear()
                    xmodem1k_send(self.ser, data, assume_c=True,
                                  verbose=self.verbose)
                    log("  [%s] XMODEM 传输完成" % label)
                    return
                if n_file % 10 == 0:
                    tail = binascii.hexlify(bytes(self.stray[-16:])).decode()
                    log("  [%s] FILE×%d 无应答（芯片杂散字节：%s）"
                        % (label, n_file, tail or "无"))

            # FILE→首 DATA 就绪窗：Windows 链路的 5~20ms 写延迟天然存在，
            # bootrom 收完 FILE 帧可能有短暂初始化；留 20ms 防首 DATA 撞窗
            time.sleep(0.02)

            # --- DATA 帧；连续无应答则跳出→整段重发 ---
            failed_seq = None
            n_consec_timeout = 0
            for idx, chunk in enumerate(chunks):
                seq = idx + 1
                while True:
                    if time.time() > deadline:
                        raise BurnError("[%s] 传输超时于 DATA 帧 %d/%d"
                                        % (label, seq, len(chunks)))
                    df = data_frame(seq, chunk)
                    self._trace_tx("DATA", df, "seq=%d/%d"
                                   % (seq, len(chunks)))
                    self.ser.write(df)
                    r = self._wait_ack(1.0)
                    if r == "ack":
                        n_consec_timeout = 0
                        break
                    if r == "nak":
                        # gsl 对重复 seq 有回退处理，重发同帧即可
                        n_consec_timeout = 0
                        continue
                    n_consec_timeout += 1
                    if n_consec_timeout >= 4:
                        failed_seq = seq
                        break
                if failed_seq is not None:
                    break
                self._progress(seq, len(chunks))

            if failed_seq is None:
                # --- EOT ---
                for _ in range(10):
                    if time.time() > deadline:
                        break
                    ef = eot_frame(eot_seq)
                    self._trace_tx("EOT", ef, "seq=%d" % eot_seq)
                    self.ser.write(ef)
                    r = self._wait_ack(1.0)
                    if r == "ack":
                        log("  [%s] 传输完成" % label)
                        return
                    if r == "nak":
                        log("  [%s] EOT 被 NAK，重发" % label)
                failed_seq = "EOT"

            # 走到这里说明该段需要重发
            log("  [%s] 卡在 %s（连续无应答），准备整段重发..."
                % (label, failed_seq))

        hint = ""
        if self.saw_e4d2:
            hint = ("；bootrom 已打 E4D2 中止下载分支，整段重发无法"
                    "恢复，请断电重新上电后再试（若仍复现请保留本次 "
                    "--verbose 输出）")
        raise BurnError("[%s] %d 次整段重发后仍未完成，链路未同步%s"
                        % (label, 1 + self.MAX_SEG_RESTARTS, hint))


# ---------------------------------------------------------------------------
# bootrom 裸烧（libburn TransportPartTwo::BootDownload——CAM 产品线
# department=1，SD3403/hi3403 实际走这条协议链，勿再回退 PartOne 流程）
# ---------------------------------------------------------------------------

TYPE_REPLY_LEN = 15            # GetTypeFrameRepalylength：chipType!=0x22
TYPE_RESEND_WIN = 0.013        # SendTypeFrame：SetTimeout(13,13) 收发窗
TYPE_TOTAL_TIMEOUT = 34.5      # m_typeframeTimeout 默认 0x86a0=34464ms
BOOT_RUN_MARK = b"start download process"   # FLASH_BOOT_STARTE(ddrOrFlash=0)
DDR_BOOT_RUN_MARK = b"fastboot#"            # DDR_BOOT_STARTE

# CheckSystemId：按芯片上报版本校验 systemId；0/4/≥7 无白名单=直接通过
SYSTEM_ID_WHITELIST = {
    1: (0xC3020200, 0xC3030100, 0x19060812, 0x19060560),
    2: (0xC3090100, 0xC3030200),
    3: (0xC3010200, 0x37980320, 0x19060570),
    5: (0xC3090100, 0xC3030200),
    6: (0xC3090100, 0xC3030200),
}


def check_system_id(version, chip_id):
    wl = SYSTEM_ID_WHITELIST.get(version)
    return True if wl is None else chip_id in wl


# 引导字节握手（板端 uart_self_boot_check，u-boot v2020.01 源码实锤：
# PROC_LOOP=5 轮 × 每轮 5 个 DOWNLOAD_FLAG 字节，每轮开 PROC_TIME_OUT=
# 100×100us=10ms 窗等 PC 回【单个 0xAA】，命中即写 START_MAGIC 进下载态；
# 5 轮全败打 '\n' 继续正常启动）。板上实发 0x20（空格），新源码为 0x1F，
# 两种都认。DLL 侧对应 ReceiveBootInfo：BOOT_INFO=" "×5 / BARE_BURN=
# " "×10，总窗 0x752f≈30s，命中即回 1 字节 0xAA。
BOOT_INFO_WAIT = 30.0          # ReceiveBootInfo 总窗
# 连续 ≥15 个引导字节才命中：真实自检是 5 轮×5 个=25 个（每轮间隔
# ~10ms，ACK 在第 5 字节发完后 10ms 窗内均有效，第 3 轮命中仍在窗内）；
# 运行日志的连续空格缩进/关机毛刺到不了 15 个，避免假命中。
BOOT_INFO_MIN_RUN = 15
BOOT_INFO_POLL = 0.003         # 门控轮询间隔（窗口只有 10ms，必须快）
TYPE_POST_GATE_TIMEOUT = 8.0   # 门控命中后 TYPE 应答窗（正常毫秒级）
BOOT_RUN_SNIFF = 8.0           # 门控后嗅探下载态就绪标记的窗口

E_CODE_RE = re.compile(rb"\nE([0-9A-F]{3,4})")
E_CODE_HINT = {
    "E7D6": "引导字节 5 轮窗口均无人应答，板子继续正常启动失败",
    "E4D2": "下载接收分支失败（帧被拒/等待超时）",
}


def boot_info_gate(ser, verbose=False, timeout=BOOT_INFO_WAIT):
    """ReceiveBootInfo：等板端引导字节（连续 ≥15 个 0x20/0x1F，即第 3 轮
    自检）并回【1 个】0xAA。窗口每轮 10ms，命中立即发送；此阶段不发任何
    其它字节（板端把窗内非 0xAA 字节直接丢弃）。板端打 "\nE????" 状态码
    说明本轮上电窗口已错过，报错提示断电重上电。
    timeout=None 表示无限等待：检测到板端在跑系统/引导日志时提示用户
    断电重新上电，然后一直等到引导字节出现。返回 True=已回 ACK。"""
    ser.flush_input()
    end = None if timeout is None else time.time() + timeout
    run = 0                    # 连续同值引导字节计数
    flag = 0
    tail = b""
    running_hint = False
    while True:
        if end is not None and time.time() > end:
            break
        data = ser.read(BOOT_INFO_POLL)
        if not data:
            continue
        if verbose:
            log("  [RX] %s" % binascii.hexlify(data[:48]).decode())
        tail = (tail + data)[-16:]
        m = E_CODE_RE.search(tail)
        if m:
            code = "E" + m.group(1).decode()
            raise BurnError(
                "板上报出状态码 %s（%s）。本轮上电的引导字节窗口已错过，"
                "请断电重新上电后立即重试：先启动本命令、再给板子上电。"
                % (code, E_CODE_HINT.get(code, "板端自检/下载阶段报错")))
        # 板端启动日志检测（含字母的可打印文本流；引导字节是纯 0x20 不误判）
        if not running_hint and any(65 <= b <= 90 or 97 <= b <= 122
                                    for b in data) \
                and sum(1 for b in data if 32 <= b < 127) >= 4:
            running_hint = True
            log("  检测到板端正在运行（启动/系统日志输出）。请给板子"
                "【断电重新上电】，本命令会一直等待引导字节，无需退出...",
                C_WARN)
        for b in data:
            if b in BOOT_FLAG_BYTES and (run == 0 or flag == b):
                run += 1
                flag = b
                if run >= BOOT_INFO_MIN_RUN:
                    ser.write(bytes([ACK_BYTE]))
                    log("  已捕获引导字节 0x%02X×%d → 回 0xAA"
                        "（uart_self_boot_check 命中）" % (flag, run), C_OK)
                    return True
            else:
                run = 0
                flag = 0
    return False


def looks_like_v7_image(image):
    """TYPE 未应答时按镜像内容自辨 V7（SS928）布局：
    L=image[0x808] 合理且头区落在镜像内。"""
    if len(image) < 0x4000:
        return False
    L = struct.unpack_from("<I", image, 0x808)[0]
    base = 0x0C00 + L
    return L <= 0x2000 and base + 0x3000 <= len(image)


def type_handshake(ser, verbose=False, timeout=TYPE_TOTAL_TIMEOUT):
    """SendTypeFrame：连发 TYPE 帧（BD 00 FF 01 <type:4BE><ddrOrFlash:4BE>
    <crc>，14B）直至收到 0xBD 应答。应答 15 字节：[1]=flags（bit0→发 HSL/
    param 区开关、bit1/bit2→ASC/extra 开关）、[6:8]=芯片上报版本（决定镜像
    解析分支）、[8:12]=芯片 systemId、[12:14]=CRC(前12B)、[14]=0xAA。
    返回 (version, chip_id, flags)。"""
    frame = type_frame(0, 0)
    end = time.time() + timeout
    buf = b""
    n = 0
    while time.time() < end:
        n += 1
        ser.write(frame)
        # TX 日志只打首帧与每 25 帧（连发时刷屏会淹没关键应答日志）
        if verbose and (n == 1 or n % 25 == 0):
            log("  [TX] TYPE×%-3d %s" % (n, binascii.hexlify(frame).decode()))
        t_end = time.time() + TYPE_RESEND_WIN
        while time.time() < t_end:
            data = ser.read(0.002)
            if not data:
                continue
            if verbose:
                log("  [RX] %s" % binascii.hexlify(data[:40]).decode())
            buf = (buf + data)[-64:]
            i = buf.find(bytes([XHEAD_TYPE]))
            if i < 0 or len(buf) - i < TYPE_REPLY_LEN:
                continue
            r = buf[i:i + TYPE_REPLY_LEN]
            if r[-1] != ACK_BYTE:
                # 伪头（非 15 字节完整应答形状）：丢 1 字节继续扫
                buf = buf[i + 1:]
                continue
            if struct.unpack(">H", r[12:14])[0] != crc16_uboot(r[:12]):
                log("      0xBD 应答 CRC 不符（%s），丢弃后继续等"
                    % binascii.hexlify(r).decode())
                buf = buf[i + TYPE_REPLY_LEN:]
                continue
            flags = r[1]
            version = int.from_bytes(r[6:8], "big")
            chip_id = struct.unpack(">I", r[8:12])[0]
            log("      TYPE 握手成功：版本=%d 芯片ID=0x%08X flags=0x%02X"
                % (version, chip_id, flags))
            return version, chip_id, flags
    raise BurnError("TYPE 帧握手超时（%.0f 秒无 0xBD 应答）" % timeout)


def read_boot_params(version, chip_id, image):
    """ReadBootParamsOfVersion：按芯片上报版本解析镜像内部布局。
    所有 (off,len) 的 off 同时用作 FILE 帧第二字段（芯片侧缓冲偏移）。
    返回 dict；不认识的字段一律置 None/0（对应 libburn 各 no-op 分支）。"""
    flen = len(image)

    def u32(o):
        return struct.unpack_from("<I", image, o)[0] if o + 4 <= flen else 0

    p = {"version": version, "pubkey": None, "hslkey": None, "hslcode": None,
         "head": None, "aux": None, "extra": None, "multitable": False,
         "param": None, "boot": None, "asc": [], "resend_param": False}
    if version == 7:
        # SS928V100/hi3403 分支：公钥区/HSL 区/头数据/引导区连续覆盖镜像
        L = u32(0x808)
        p["pubkey"] = (0x0000, 0x400)
        p["hslkey"] = (0x0400, 0x800)
        p["hslcode"] = (0x0C00, L)
        base = 0x0C00 + L
        p["head"] = (base, 0x3000)
        P1, P2, P3 = u32(base + 0x444), u32(base + 0x418), u32(base + 0x448)
        if P1 == 0x3C7896E1 and P3:
            p["param"] = (base + P2 + 0x3000, P3)
            p["resend_param"] = True
        p["boot"] = (base, flen - base)
    elif version in (1, 6):
        head_len = (0x3600 if (version == 1 and chip_id == 0x19060812)
                    else 0x2000 if version == 6 else 0x3000)
        p1 = ({(1, True): 0x35E0, (1, False): 0x2FE0, (6, False): 0x1FE0}
              [(version, chip_id == 0x19060812)])
        aux_off, aux_len = u32(0x214), u32(0x218)
        m_230, m_234 = u32(0x408), u32(0x40C)
        v21c, v220, v224 = u32(p1), u32(p1 + 4), u32(p1 + 8)
        p["aux"] = (aux_off, aux_len)
        p["head"] = (0, head_len)
        if m_234 == 0x2A13C812 and aux_off + aux_len + m_230 + 0x2A00 <= flen:
            p["extra"] = (aux_off + aux_len + m_230, 0x2A00)
        if v21c == 1:
            p["param"] = (v220, v224) if v224 else None
            p["resend_param"] = bool(v224)
        p["boot"] = (0, flen)
    elif version == 2:
        a214, a218 = 0x13000, u32(0x10214)
        p["aux"] = (a214, a218)
        p["head"] = (0x10000, 0x3000)
        p["asc"] = [(a214 + a218, 0x400),
                    (a214 + a218 + 0x400, u32(0x10218) - 0x400)]
        if u32(0x12FE0) == 1:
            p["param"] = (u32(0x12FE4), u32(0x12FE8)) or None
            p["resend_param"] = True
        p["boot"] = (0, flen)
    elif version == 3:
        a214, a218 = 0x3000, u32(0x214)
        m_22c, m_230, m_234 = u32(0x218), u32(0x408), u32(0x428)
        p["aux"] = (a214, a218)
        p["head"] = (0, 0x3000)
        p["asc"] = [(a214 + a218, 0x400),
                    (a214 + a218 + 0x400, m_22c - 0x400)]
        if m_234 == 0x83855248:
            p["multitable"] = True
            p["param"] = (a218 + m_22c + m_230 + 0x3000, u32(0x42C))
            p["resend_param"] = True
        p["boot"] = (0, flen)
    elif version == 4:
        base = 0 if u32(0x210) == 0x3C78962D else 0x10000
        a214 = u32(base + 0x214)
        p["aux"] = (a214, u32(base + 0x214 + 4))
        p["head"] = (base, 0x3000)
        m_22c, m_230, m_234 = u32(base + 0x218), u32(base + 0x408), \
            u32(base + 0x428)
        p["asc"] = [(a214 + p["aux"][1], 0x400),
                    (a214 + p["aux"][1] + 0x400, m_22c - 0x400)]
        if m_234 == 0x83855248:
            p["multitable"] = True
            p["param"] = (p["aux"][1] + base + m_22c + m_230 + 0x3000,
                          u32(base + 0x42C))
            p["resend_param"] = True
        p["boot"] = (0, flen)
    elif version == 5:
        tmp = u32(0x408) + 0x400
        p["head"] = (tmp + 0x400, 0x3000)
        P1, P2 = u32(tmp + 0x830), u32(tmp + 0x818)
        P3, P4 = u32(tmp + 0x838), u32(tmp + 0x834)
        if P1 == 0x3C7896E1 and P4:
            p["param"] = (tmp + P2 + 0x3400, P4)
            p["resend_param"] = True
        p["boot"] = (0, flen)
    else:
        # 未知版本：libburn 不解析镜像，仅整段发送（Boot=全镜像）
        log("      （芯片上报版本 %d 无解析分支，按整镜像单段发送）" % version)
        p["boot"] = (0, flen)
    return p


def send_area(dl, name, off, data, file_timeout=180.0):
    """按板端 gsl uart.c 接收机语义传输一段：
    FILE 帧收完芯片回 ACK（copy_from_uart 的 OCR_STATUS_OK→putc(ACK)），
    无应答则周期性重发（兼作等待第二段传输的 DDR init 窗口）；
    DATA 逐帧等 ACK/NAK；EOT seq=分片数+1（exp_frame_idx 终值，
    gsl uart.c parse_eot_frame 定论，libburn SendTailFrame 同款）。"""
    chunks, eot_seq = split_payload(data)
    dl.ser.flush_input()
    ff = file_frame(off, len(data))
    log("  [%s] %d 字节（%d 个 DATA 帧），缓冲偏移 0x%06X"
        % (name, len(data), len(chunks), off))
    deadline = time.time() + file_timeout
    for restart in range(1 + dl.MAX_SEG_RESTARTS):
        if restart:
            sys.stdout.write("\n")
            sys.stdout.flush()
            log("  [%s] 第 %d/%d 次整段重发" % (name, restart,
                                                dl.MAX_SEG_RESTARTS))
            dl.ser.flush_input()
        dl._trace_tx("FILE", ff, "off=0x%06X len=%d" % (off, len(data)))
        first_to = True
        n_nak = 0
        while True:
            if time.time() > deadline:
                raise BurnError("[%s] 传输超时于 FILE 帧应答" % name)
            dl.ser.write(ff)
            r = dl._wait_ack(0.5)
            if r == "ack":
                break
            if r == "nak":
                n_nak += 1
                if n_nak >= 3:
                    raise BurnError(
                        "[%s] FILE 帧被连续 NAK：板端不是裸烧接收机"
                        "（可能已处于 AB/CD 命令态）" % name)
                log("  [%s] FILE 帧被拒（NAK），重发" % name)
                continue
            # 无应答：接收端可能尚未就绪（第二段需等芯片 DDR init 完成，
            # main.c 两段 copy_from_uart 之间无握手信号），周期性重发 FILE
            if first_to:
                log("  [%s] FILE 等待接收端就绪（每 0.5s 重发）..." % name)
                first_to = False
        n_to = 0
        ok = True
        for idx, chunk in enumerate(chunks):
            seq = idx + 1
            while True:
                if time.time() > deadline:
                    raise BurnError("[%s] 传输超时于 DATA 帧 %d/%d"
                                    % (name, seq, len(chunks)))
                df = data_frame(seq, chunk)
                # TX 日志只打首帧与每 50 帧（传输进度由进度条呈现）
                if seq == 1 or seq % 50 == 0 or seq == len(chunks):
                    dl._trace_tx("DATA", df, "seq=%d/%d" % (seq, len(chunks)))
                dl.ser.write(df)
                r = dl._wait_ack(0.3)
                if r == "ack":
                    n_to = 0
                    break
                if r == "nak":
                    n_to = 0
                    continue
                n_to += 1
                if n_to >= 4:
                    ok = False
                    break
            if not ok:
                break
            dl._progress(seq, len(chunks))
        if ok:
            for _ in range(10):
                if time.time() > deadline:
                    break
                ef = eot_frame(eot_seq)
                dl._trace_tx("EOT", ef, "seq=%d" % eot_seq)
                dl.ser.write(ef)
                r = dl._wait_ack(0.3)
                if r == "ack":
                    log("  [%s] 传输完成" % name, C_OK)
                    return
                if r == "nak":
                    continue
            dl.stray = getattr(dl, "stray", bytearray())
        log("  [%s] 卡住（无应答），整段重发..." % name)
    raise BurnError("[%s] 多次整段重发仍未完成；若 bootrom 已打 E4D2 需断电"
                    "重上电" % name)


def phase_bootrom_download(ser, image, verbose=False,
                           hs_timeout=TYPE_TOTAL_TIMEOUT):
    """裸烧主线（gsl 自引导 UART 流程，板端源码定论）：
    boot-info 引导字节握手（uart_self_boot_check → 0xAA）→ main_entry
    的两段 copy_from_uart：
      段1  参数区头 0x3C00 → 0x04020A00（get_head_area_data，长度写死）；
      段2  整镜像 → 0x41000000（get_bootloader_code_area，长度=自描述
           总长；两段之间芯片做 key/params 校验 + DDR init 且【无握手
           信号】，靠 FILE 帧周期重发等 ACK 对齐）；
    → WaitBootRun 等 "start download process"（U-Boot 命令态）。
    返回 "uploaded"=镜像已进芯片（免 loadx）；
         "console"=门控后板端即就绪下载命令态（走 loadx 上传）。"""
    # 引导字节握手：命中前属于 [1/3] 等待阶段，命中后才进入 [2/3] 传输
    # 无限等待引导字节：板端在跑系统时会提示断电重上电，一直等到命中
    boot_info_gate(ser, verbose, timeout=None)
    log("\n[2/3] 四段传输（gsl 自引导 UART 流程）", C_TITLE)
    if wait_for_boot_run(ser, BOOT_RUN_SNIFF, verbose):
        log("      门控后即见 \"start download process\"（下载命令态已就绪）")
        return "console"

    dl = Downloader(ser, verbose)
    # 四段全序（libburn PartOne GetChipVer11FileList，Windows 实测序列）：
    #   preStep0（DDR 训练参数，工具内嵌 0x48B）→ 0x04013000
    #   step1 64KB = 镜像[0x00000:0x10000]      → 0x04010A00（gsl 落 SRAM）
    #   step2 15KB = 镜像[0x10000:0x13C00]      → 0x04020A00（参数区头）
    #   整镜像      → 0x41000000（gsl 校验后跳转 U-Boot）
    # 跨两级接收机（step1 收完跳 gsl），段间无握手信号——靠 FILE 帧周期
    # 重发等 ACK 对齐。段内容错位时 EOT 仍会 ACK，但校验失败即打 E4D2。
    try:
        send_area(dl, "prestep0", PRE_STEP0_ADDR, PRE_STEP0)
        send_area(dl, "step1", STEP1_ADDR, image[:STEP1_SIZE])
        send_area(dl, "step2", STEP2_ADDR,
                  image[STEP1_SIZE:STEP1_SIZE + STEP2_SIZE])
        send_area(dl, "image", DDR_DOWNLOAD_ADDR, image, file_timeout=300.0)
    except BurnError as e:
        # eMMC 引导已有效时，门控后第二级 U-Boot 直接进 AB/CD 命令态，
        # FILE 会被连续 NAK——此时命令态标记多半已打完（启动快于嗅探），
        # 直接发 AB/CD 探测命令确认，而非等未来的标记
        if "连续 NAK" in str(e):
            log("      %s" % e)
            log("      转 AB/CD 命令态对接（探测命令通道）...")
            try:
                probe = DownloadConsole(ser, verbose)
                ok, _ = probe.command("mmc info", timeout=5)
                if ok:
                    log("      AB/CD 探测命中：命令通道就绪",
                        C_OK)
                    return "console"
            except BurnError:
                pass
            # 探测未命中：板端可能仍在启动中，再等一次就绪标记
            if wait_for_boot_run(ser, 20, verbose):
                return "console"
        raise

    log("      四段传输完成，等待 boot 运行（WaitBootRun，30s）...")
    if wait_for_boot_run(ser, 30, verbose):
        log("      boot 已进入 download 命令态", C_OK)
        return "uploaded"
    raise BurnError("30 秒未等到 \"start download process\"。可能原因：\n"
                    "  - 镜像与板载 DDR 不匹配（4G/8G 选错）；\n"
                    "  - 参数区头校验失败（G5Sx/G6Sx，镜像与芯片不匹配）；\n"
                    "  - 传输有误（用 --verbose 查看逐帧时序）。")


# ---------------------------------------------------------------------------
# 阶段 2：U-Boot 控制台交互
# ---------------------------------------------------------------------------

class UbootConsole(object):
    def __init__(self, ser, verbose=False):
        self.ser = ser
        self.verbose = verbose

    def _read_until_prompt(self, timeout):
        end = time.time() + timeout
        buf = b""
        while time.time() < end:
            data = self.ser.read(0.1)
            if data:
                buf += data
                if self.verbose:
                    sys.stdout.write(data.decode("latin-1"))
                    sys.stdout.flush()
                if buf.endswith(b"\n# ") or buf == b"# ":
                    return buf
        return buf if buf else None

    def sync(self, timeout=90):
        """等待 U-Boot 提示符：期间持续发回车打断 autoboot"""
        log("      等待 U-Boot 提示符（连续回车打断 autoboot）...")
        end = time.time() + timeout
        buf = b""
        next_key = 0.0
        while time.time() < end:
            if time.time() >= next_key:
                self.ser.write(b"\n")
                next_key = time.time() + 0.3
            data = self.ser.read(0.05)
            if data:
                buf += data
                if self.verbose:
                    sys.stdout.write(data.decode("latin-1"))
                    sys.stdout.flush()
                if buf.endswith(b"\n# ") or buf.lstrip().startswith(b"# "):
                    self.ser.drain(0.05)
                    return True
        return False

    def cmd(self, s, timeout=60):
        self.ser.write(s.encode() + b"\n")
        buf = self._read_until_prompt(timeout)
        if buf is None:
            raise BurnError("命令无响应：%s" % s)
        return buf.decode("latin-1", "replace")


def mmc_info_summary(out):
    """从 mmc info 输出提取单行摘要：容量/速率模式/位宽"""
    cap = mode = bus = None
    for line in out.splitlines():
        s = line.strip()
        if s.startswith("User Capacity:"):
            cap = s.split(":", 1)[1].strip().replace(" WRREL", "")
        elif s.startswith("Mode:"):
            mode = s.split(":", 1)[1].strip()
        elif s.startswith("Bus Width:"):
            bus = s.split(":", 1)[1].strip()
    parts = [p for p in (cap, mode, bus) if p]
    return "eMMC: " + " · ".join(parts) if parts else ""


UBOOT_BANNER_RE = re.compile(rb"U-Boot [^\r\n]*")


def wait_for_boot_run(ser, timeout, verbose=False):
    """等 "start download process"；命中时顺带提取板端 U-Boot banner
    （含版本与编译时间）打印，便于确认烧进板子的镜像版本。"""
    end = time.time() + timeout
    buf = b""
    while time.time() < end:
        data = ser.read(0.05)
        if data:
            buf += data
            if verbose:
                sys.stdout.write(data.decode("latin-1"))
            if BOOT_RUN_MARK in buf:
                m = UBOOT_BANNER_RE.search(buf)
                if m:
                    log("      板端 U-Boot：%s"
                        % m.group(0).decode("latin-1", "replace"), C_OK)
                return True
    return False


def wait_for(ser, pattern, timeout, verbose=False):
    """等待串口出现指定字节串"""
    end = time.time() + timeout
    buf = b""
    while time.time() < end:
        data = ser.read(0.05)
        if data:
            buf += data
            if verbose:
                sys.stdout.write(data.decode("latin-1"))
            if pattern in buf:
                return True
    return False


# ---------------------------------------------------------------------------
# TYPE 帧握手（TransportPartTwo::SendTypeFrame，CAM department=1 实际链路；
# 前置引导字节握手见 boot_info_gate——实板 E7D6 实证芯片只认 0xAA 门控，
# 门控后才应答 TYPE 帧）
# ---------------------------------------------------------------------------

def type_frame(itype=0, ddr_or_flash=0):
    """TYPE 帧：BD 00 FF 01 <type:4 大端> <ddrOrFlash:4 大端> <crc:2 大端>
    （libburn GetTypeFrame 非 W1 分支；CRC=Common::calc_crc16 算法=
    crc16_uboot，与 FILE/DATA/EOT 帧同款，仅 USB 路径使用）"""
    body = struct.pack(">BBBB", XHEAD_TYPE, 0x00, 0xFF, 0x01) \
        + struct.pack(">II", itype, ddr_or_flash)
    return body + struct.pack(">H", crc16_uboot(body))




class DownloadConsole(object):
    """U-Boot download_process() 的 AB/CD 命令通道
    （u-boot common/download_process.c）"""

    def __init__(self, ser, verbose=False):
        self.ser = ser
        self.verbose = verbose
        self._pending = b""            # ACK 窗口吞掉的命令输出（推回待读）

    def _recv(self, timeout):
        """读串口：优先消费 _send_frame 等_ack 窗口内吞掉的尾随输出"""
        if self._pending:
            out, self._pending = self._pending, b""
            return out
        return self.ser.read(timeout)

    def _read_eot(self, timeout):
        """读命令回显直到 [EOT](OK) / [EOT](ERROR)。None=超时"""
        end = time.time() + timeout
        buf = b""
        while time.time() < end:
            data = self._recv(0.05)
            if data:
                buf += data
                if self.verbose:
                    sys.stdout.write(data.decode("latin-1"))
                    sys.stdout.flush()
                if b"[EOT](OK)" in buf:
                    return True, buf
                if b"[EOT](ERROR)" in buf:
                    return False, buf
        return None, buf

    def _send_frame(self, frame, what, tries=3):
        for i in range(tries):
            self.ser.write(frame)
            r = self.ser.read(0.5)
            if b"\xAA" in r:
                # ACK 之后同块到达的字节是命令回显/输出，推回给 _read_eot
                tail = r[r.index(b"\xAA") + 1:]
                if tail:
                    self._pending += tail
                return
            if b"\x55" in r:
                self._pending += r[r.index(b"\x55") + 1:]
                continue               # NAK → 重发
        raise BurnError("%s 帧连续 %d 次无应答/NAK" % (what, tries))

    def command(self, cmd, timeout=60):
        """执行一条 U-Boot 命令，返回 (ok, 输出文本)"""
        payload = cmd.encode()
        if not payload or len(payload) > MAX_CMD_PAYLOAD:
            raise BurnError("命令长度非法（1~%d 字节）：%r"
                            % (MAX_CMD_PAYLOAD, cmd))
        self._send_frame(ab_frame(len(payload)), "AB")
        self._send_frame(cd_frame(payload), "CD")
        ok, buf = self._read_eot(timeout)
        if ok is None:
            raise BurnError("命令无 [EOT] 应答（%.0fs）：%s" % (timeout, cmd))
        return ok, buf.decode("latin-1", "replace")

    def loadx(self, addr, image, timeout=420.0):
        """loadx 命令 + XMODEM-1K 上传。[EOT] 在传输结束后才出现"""
        payload = ("loadx %x" % addr).encode()
        self._send_frame(ab_frame(len(payload)), "AB")
        self._send_frame(cd_frame(payload), "CD")
        # xmodem 直接读串口：把 ACK 窗口吞进 _pending 的 banner 尾巴
        # （"## Ready for binary ..."，'C' 可能混在其中）推回串口缓冲
        if self._pending:
            self.ser.unread(self._pending)
            self._pending = b""
        xmodem1k_send(self.ser, image, timeout=timeout, verbose=self.verbose)
        ok, buf = self._read_eot(90)
        if ok is None:
            raise BurnError("loadx 完成后未等到 [EOT]，期间收到：%r"
                            % buf.decode("latin-1", "replace")[:400])
        return ok, buf.decode("latin-1", "replace")


# ---------------------------------------------------------------------------
# XMODEM-1K 发送（U-Boot loadx / xyzModem）
# ---------------------------------------------------------------------------

def xmodem1k_send(ser, data, timeout=300.0, assume_c=False, verbose=False):
    XMODEM_BLK = 1024
    STX, EOT, ACK, CAN = 0x02, 0x04, 0x06, 0x18
    if not assume_c:
        log("      等待接收端 'C' 握手 ...")
        end = time.time() + 90
        while time.time() < end:
            if b"C" in ser.read(0.2):
                break
        else:
            raise BurnError("等待 XMODEM 'C' 握手超时（loadx 是否已执行？）")

    blocks = (len(data) + XMODEM_BLK - 1) // XMODEM_BLK
    deadline = time.time() + timeout
    for idx in range(blocks):
        blk = data[idx * XMODEM_BLK:(idx + 1) * XMODEM_BLK]
        blk = blk + b"\x1a" * (XMODEM_BLK - len(blk))
        seq = (idx + 1) & 0xFF
        frame = (bytes([STX, seq, (~seq) & 0xFF]) + blk +
                 struct.pack(">H", crc16_xmodem(blk)))
        tries = 0
        while True:
            if time.time() > deadline:
                raise BurnError("XMODEM 传输超时于块 %d/%d" % (idx + 1, blocks))
            ser.write(frame)
            r = ser.read(2.0)
            if b"\x06" in r:
                break
            if b"\x18" in r:
                raise BurnError("XMODEM 接收端取消（CAN）")
            tries += 1
            if tries > 8:
                raise BurnError("XMODEM 块 %d 连续无应答/NAK" % (idx + 1))
        progress_bar(idx + 1, blocks, verbose)

    # EOT：板上 xyzModem（xmodem 模式）收到单个 EOT 后连回两个 ACK 即结束
    # （xyzModem.c：get_hdr 301 行 ACK on EOT + stream_read 563 行 eof ACK）。
    # 多发 EOT 会被 download_process 层当垃圾字节，保持单发。
    # 关键：ACK 之后紧跟着 "## Total Size"/[EOT](OK) 文本（合块到达），
    # 这些字节必须推回输入流，不能在 ACK 计数窗口里丢掉——丢了
    # download_console 的 _read_eot 就会等 90s 超时（实板已踩坑）。
    ser.write(bytes([EOT]))
    n_ack = 0
    tail = b""
    end = time.time() + 10
    while time.time() < end and n_ack < 2:
        r = ser.read(0.2)
        if r:
            n_ack += r.count(b"\x06")
            tail += r
    tail = tail.replace(b"\x06", b"")
    if n_ack == 0 and not (b"[EOT](OK)" in tail or b"Total Size" in tail):
        raise BurnError("XMODEM EOT 无应答（接收端未结束传输）")
    if tail:
        ser.unread(tail)       # 由 _read_eot / cons.cmd("") 继续消费


# ---------------------------------------------------------------------------
# 烧写主流程
# ---------------------------------------------------------------------------

def phase_reach_console(ser, args, image, stage="1/3"):
    """阶段 1/2：把板端带到可执行命令的 U-Boot（burn/erase 共用）。
    返回 (cons, uploaded, load)：
      uploaded=True   bootrom 阶段已把 boot 镜像送进芯片（load=DDR 下载地址）
      uploaded=False  镜像未传输（load=args.load_addr，需要时走 loadx）"""
    # erase 子命令不定义 --load-addr（上传地址对它无意义），取默认即可
    load = getattr(args, "load_addr", DEFAULT_LOAD_ADDR)
    uploaded = False           # True=bootrom 阶段已把镜像送进芯片

    if args.skip_download:
        log("[%s] 跳过握手（--skip-download），直接对接 U-Boot 控制台"
            % stage, C_TITLE)
        cons = UbootConsole(ser, args.verbose)
        if not cons.sync():
            raise BurnError(
                "未等到 U-Boot 提示符。可能原因：\n"
                "  - 没在 autoboot 窗口内打断（重新上电趁 1 秒倒计时时回车）；\n"
                "  - 串口线/端口不对；用 probe --ack 或 probe 查看实际输出。")
    else:
        # 裸烧定论链（板端 uart_self_boot_check 源码 + Windows 实测）：
        #   引导字节握手（自检 5 轮×5 字节 0x20，回 0xAA）→ [下载态嗅探]
        #   → 四段 FE/DA 传输（FILE/DATA/EOT 逐帧 ACK）→ WaitBootRun 等
        #   "start download process" → AB/CD：mmc write → 校验 → reset
        log("\n[%s] 等待板子上电自检（引导字节握手）" % stage, C_TITLE)
        log("      若板子正在运行，请断电重新上电；本命令会一直等待。",
            C_WARN)
        cons = None
        if wait_for_boot_run(ser, 1.0, args.verbose):
            log("      已看到 \"start download process\"（半砖：U-Boot 层"
                "就绪，跳过 bootrom 阶段）")
            cons = DownloadConsole(ser, args.verbose)
        else:
            # AB/CD 探测：上次烧写后板子可能仍停在下载命令态（未断电
            # 重试场景），mmc dev 有 [EOT] 应答即直接对接
            try:
                probe = DownloadConsole(ser, args.verbose)
                ok, out = probe.command("mmc dev %d" % args.mmc_dev,
                                        timeout=3)
                if ok:
                    log("      AB/CD 探测命中：板端已在下载命令态，直接对接",
                        C_OK)
                    cons = probe
            except BurnError:
                pass
        if cons is None:
            st = phase_bootrom_download(ser, image, args.verbose,
                                        hs_timeout=180.0)
            if st == "console":
                # 板端门控后直接就绪下载命令态：镜像未传输，走 loadx 上传
                cons = DownloadConsole(ser, args.verbose)
            else:
                uploaded = True          # 镜像已在芯片内，AB/CD 免 loadx
                load = DDR_DOWNLOAD_ADDR  # Windows log：mmc write 0x0 0x41000000 ...
                cons = DownloadConsole(ser, args.verbose)

        if cons is None:
            uc = UbootConsole(ser, args.verbose)
            if uc.sync(timeout=60):
                cons = uc
            else:
                raise BurnError(
                    "传输完成后未能对接 U-Boot（download 模式/控制台均未"
                    "就绪）。\n"
                    "  - 确认镜像与板载 DDR 容量匹配（4G/8G）；\n"
                    "  - 用 probe --ack --verbose 复核传输后的串口输出。")
        log("      对接完成：%s"
            % ("AB/CD 命令通道" if isinstance(cons, DownloadConsole)
               else "U-Boot 控制台"))
    return cons, uploaded, load


def do_burn(ser, args, specs):
    boot = specs[0]            # 引导镜像（cmd_burn 已排到首位）
    read = args.read_addr
    cons, uploaded, load = phase_reach_console(ser, args, boot["image"])

    log("\n[3/3] 选择介质并写入（%s）"
        % ("SPI Flash" if args.target == "spi" else "eMMC"), C_TITLE)
    sf_erase = 0x10000                  # SPI erase 粒度（由 sf probe 刷新）
    if args.target == "spi":
        if isinstance(cons, DownloadConsole):
            ok, out = cons.command("sf probe", timeout=30)
            if not ok and "Unknown command" not in out:
                raise BurnError("sf probe 失败：\n%s"
                                % "\n".join(out.splitlines()[:3]))
        else:
            out = cons.cmd("sf probe", timeout=30)
        if "Unknown command" in out:
            raise BurnError(
                "板端 U-Boot 没有 sf 命令：SPI 烧写需要换用编入 "
                "CONFIG_CMD_SF/SPI_FLASH 的 boot 镜像（量产 defconfig "
                "未编入，需改配置重出镜像）")
        sline = ""
        for ln in out.splitlines():
            if "SF:" in ln:
                sline = ln.strip()
        m = re.search(r"erase size (\d+) (\w+)", sline)
        if m:
            sf_erase = int(m.group(1)) * {
                "Bytes": 1, "KiB": 1024,
                "MiB": 1024 * 1024}.get(m.group(2), 1)
        if sline:
            log("      %s" % sline)
    elif isinstance(cons, DownloadConsole):
        ok, out = cons.command("mmc dev %d" % args.mmc_dev, timeout=30)
        if not ok or "is current device" not in out:
            raise BurnError("mmc dev 失败：\n%s" % "\n".join(out.splitlines()[:3]))
        ok, out = cons.command("mmc info", timeout=30)
        s = mmc_info_summary(out)
        if s:
            log("      %s" % s)
    else:
        out = cons.cmd("mmc dev %d" % args.mmc_dev)
        if "is current device" not in out:
            raise BurnError("mmc dev 失败：\n%s" % "\n".join(out.splitlines()[:3]))
        out = cons.cmd("mmc info")
        s = mmc_info_summary(out)
        if s:
            log("      %s" % s)

    multi = len(specs) > 1
    for n, sp in enumerate(specs):
        if multi:
            log("\n  ── 镜像 %d/%d：%s → [%dM, %dM) ──"
                % (n + 1, len(specs), sp["path"], sp["off_blk"] // 2048,
                   sp["off_blk"] // 2048 + -(-sp["blk"] // 2048)))
        if isinstance(cons, DownloadConsole):
            size = None
            if n == 0 and uploaded:
                log("      镜像已在 DDR 0x%x（串口裸烧已传输），跳过 loadx"
                    % load)
                size = sp["file_size"]
            else:
                log("      loadx 上传镜像（%.1f KB @ %d baud）..."
                    % (sp["file_size"] / 1024.0, args.baud))
                ok, out = cons.loadx(load, sp["image"])
                for line in out.splitlines():
                    if "Total Size" in line:
                        try:
                            size = int(
                                line.split("=")[-1].strip().split()[0], 0)
                        except ValueError:
                            pass
                if size is None:
                    log("      警告：未解析到 loadx 上传长度，按文件大小继续")
                    size = sp["file_size"]
            log("      上传完成：%d 字节（%d 块）" % (size, sp["blk"]))
        else:
            log("      loadx 上传镜像（%.1f KB @ %d baud）..."
                % (sp["file_size"] / 1024.0, args.baud))
            cons.ser.write(("loadx %x" % load).encode() + b"\n")
            if not wait_for(ser, b"Ready for binary (xmodem) download", 20,
                            args.verbose):
                raise BurnError("未等到 loadx 就绪提示")
            xmodem1k_send(ser, sp["image"], verbose=args.verbose)

            out = cons.cmd("", timeout=30)   # 收尾：等 loadx 打印 Total Size 后回提示符
            size = sp["file_size"]
            for line in out.splitlines():
                if "Total Size" in line:
                    try:
                        size = int(line.split("=")[-1].strip().split()[0])
                    except ValueError:
                        pass
            log("      上传完成：%d 字节（%d 块）" % (size, sp["blk"]))

        off = sp["off_blk"] * 512      # SPI 用字节地址；eMMC 用 512 扇区号
        if args.target == "spi":
            erase_len = -(-sp["file_size"] // sf_erase) * sf_erase
            log("      sf erase：0x%x 起 %d 字节（%dK 对齐）"
                % (off, erase_len, sf_erase // 1024))
            if isinstance(cons, DownloadConsole):
                ok, out = cons.command(
                    "sf erase %x %x" % (off, erase_len), timeout=600)
                if not ok:
                    raise BurnError("sf erase 失败：\n%s" % out.strip())
            else:
                cons.cmd("sf erase %x %x" % (off, erase_len), timeout=600)
        if args.target == "spi":
            log("      sf write：源 0x%x → 地址 0x%x，%d 字节"
                % (load, off, sp["file_size"]))
            wcmd = "sf write %x %x %x" % (load, off, sp["file_size"])
        else:
            log("      mmc write：源 0x%x → 扇区 0x%x，%d 块"
                % (load, sp["off_blk"], sp["blk"]))
            # u-boot 2020.01 语法：mmc write <dev> <addr> <blk#> <cnt>（四参
            # 数，与 Windows log "mmc write 0x0 0x41000000 0x0 0x32a" 一致）
            wcmd = ("mmc write %d %x %x %x"
                    % (args.mmc_dev, load, sp["off_blk"], sp["blk"]))
        if isinstance(cons, DownloadConsole):
            ok, out = cons.command(wcmd, timeout=180 if
                                   args.target == "emmc" else 600)
            if not ok:
                raise BurnError("%s 失败：\n%s" % (wcmd.split()[0], out.strip()))
        else:
            cons.cmd(wcmd, timeout=180 if args.target == "emmc" else 600)

        if args.skip_verify:
            log("      跳过回读校验（--skip-verify）")
        else:
            log("      回读校验 ...")
            words = (sp["file_size"] + 3) // 4
            if args.target == "spi":
                rcmd = "sf read %x %x %x" % (read, off, sp["file_size"])
                rerr = "sf read 失败"
            else:
                rcmd = ("mmc read %d %x %x %x"
                        % (args.mmc_dev, read, sp["off_blk"], sp["blk"]))
                rerr = "mmc read 失败"
            if isinstance(cons, DownloadConsole):
                ok, _ = cons.command(rcmd, timeout=180)
                if not ok:
                    raise BurnError(rerr)
                ok, out = cons.command("cmp %x %x %x" % (load, read, words),
                                       timeout=60)
            else:
                cons.cmd(rcmd, timeout=180)
                out = cons.cmd("cmp %x %x %x" % (load, read, words),
                               timeout=60)
            if "were the same" in out:
                log("      校验通过：cmp %d 字节一致" % sp["file_size"],
                    C_OK)
            else:
                raise BurnError("回读校验失败：\n%s" % out.strip())

    if not args.no_reset:
        if isinstance(cons, DownloadConsole):
            try:
                cons.command("reset", timeout=15)
            except BurnError:
                pass                  # reset 后 [EOT] 可能不来，忽略
        else:
            cons.ser.write(b"reset\n")
        log("      已发 reset")


# ---------------------------------------------------------------------------
# 清空（erase）
# ---------------------------------------------------------------------------

_SIZE_UNITS = {"Bytes": 1, "KiB": 1024, "MiB": 1024 ** 2,
               "GiB": 1024 ** 3, "TiB": 1024 ** 4}


def parse_size_text(text, safety=0.0):
    """u-boot print_size 文本（如 "7.28 GiB"）→ 字节数。print_size 只保留
    3 位有效数字（四舍五入），safety 为预扣的数值余量（同单位），用于
    容量类取值防高估越界。解析不到返回 None"""
    m = re.search(r"([\d.]+)\s*(Bytes|KiB|MiB|GiB|TiB)", text)
    if not m:
        return None
    return int((float(m.group(1)) - safety) * _SIZE_UNITS[m.group(2)])


def mmc_erase_geometry(out):
    """从 mmc info 输出提取 (容量字节|None, erase group 字节|None)"""
    cap = grp = None
    for line in out.splitlines():
        s = line.strip()
        if cap is None and (s.startswith("User Capacity:")
                            or s.startswith("Capacity:")):
            cap = parse_size_text(s.split(":", 1)[1], safety=0.01)
        elif s.startswith("Erase Group Size:"):
            grp = parse_size_text(s.split(":", 1)[1])
    return cap, grp


def do_erase(ser, args, image):
    cons, _uploaded, _load = phase_reach_console(ser, args, image, stage="1/2")

    tgt = "SPI Flash" if args.target == "spi" else "eMMC dev %d" % args.mmc_dev
    desc = ("全盘" if args.all
            else "[%dM, %dM) 区间" % (args.offset_mb,
                                      args.offset_mb + args.size_mb))
    log("\n[2/2] 清空介质（%s：%s）" % (tgt, desc), C_TITLE)

    def run(cmd, timeout, ok_text=None):
        """按控制台类型发命令；ok_text 提供时输出文本优先于 [EOT] 标志
        判定成败（mmc erase 的返回值被 bkops 检查污染）"""
        if isinstance(cons, DownloadConsole):
            ok, out = cons.command(cmd, timeout=timeout)
            if not ok and not (ok_text and ok_text in out):
                raise BurnError("%s 失败：\n%s" % (cmd, out.strip()))
            return out
        out = cons.cmd(cmd, timeout=timeout)
        if ok_text and ok_text not in out:
            raise BurnError("%s 失败：\n%s" % (cmd, out.strip()))
        return out

    if args.target == "spi":
        if isinstance(cons, DownloadConsole):
            ok, out = cons.command("sf probe", timeout=30)
            if not ok and "Unknown command" not in out:
                raise BurnError("sf probe 失败：\n%s"
                                % "\n".join(out.splitlines()[:3]))
        else:
            out = cons.cmd("sf probe", timeout=30)
        if "Unknown command" in out:
            raise BurnError(
                "板端 U-Boot 没有 sf 命令：SPI 清空需要换用编入 "
                "CONFIG_CMD_SF/SPI_FLASH 的 boot 镜像（量产 defconfig "
                "未编入，需改配置重出镜像）")
        sline = ""
        for ln in out.splitlines():
            if "SF:" in ln:
                sline = ln.strip()
        m = re.search(r"erase size (\d+) (\w+)", sline)
        sf_erase = int(m.group(1)) * _SIZE_UNITS.get(m.group(2), 1) \
            if m else 0x10000
        m = re.search(r"total (\d+) (\w+)", sline)
        sf_total = parse_size_text(m.group(0)) if m else None
        if sline:
            log("      %s" % sline)
        if args.all and sf_total is None:
            raise BurnError("未能从 sf probe 输出解析 flash 容量，无法确定"
                            "全盘范围；请用 --offset-mb/--size-mb 指定区域")
        if args.all:
            start, end = 0, sf_total
        else:
            start = args.offset_mb * 1024 ** 2
            end = start + args.size_mb * 1024 ** 2
            if sf_total is not None and end > sf_total:
                raise BurnError(
                    "清空范围 [%dM, %dM) 超出 flash 容量（约 %.1f MiB）"
                    % (args.offset_mb, args.offset_mb + args.size_mb,
                       sf_total / 1024 ** 2))
        # sf erase 要求按 erase 粒度对齐：起始向下、长度向上
        start -= start % sf_erase
        end = -(-end // sf_erase) * sf_erase
        log("      sf erase：0x%x 起 0x%x 字节（%dK 粒度对齐）"
            % (start, end - start, sf_erase // 1024))
        chunk = max(sf_erase, 0x40000)
        done = start
        while done < end:
            n = min(chunk, end - done)
            run("sf erase %x %x" % (done, n), timeout=600)
            done += n
            progress_bar(done - start, end - start, args.verbose)
    else:
        if isinstance(cons, DownloadConsole):
            ok, out = cons.command("mmc dev %d" % args.mmc_dev, timeout=30)
            if not ok or "is current device" not in out:
                raise BurnError("mmc dev 失败：\n%s"
                                % "\n".join(out.splitlines()[:3]))
            ok, out = cons.command("mmc info", timeout=30)
        else:
            out = cons.cmd("mmc dev %d" % args.mmc_dev)
            if "is current device" not in out:
                raise BurnError("mmc dev 失败：\n%s"
                                % "\n".join(out.splitlines()[:3]))
            out = cons.cmd("mmc info")
        s = mmc_info_summary(out)
        if s:
            log("      %s" % s)
        cap, grp = mmc_erase_geometry(out)
        grp_blk = max(grp // 512, 1) if grp else 1024
        if args.all:
            if cap is None:
                raise BurnError("未能从 mmc info 解析到容量，无法确定全盘"
                                "范围；请用 --offset-mb/--size-mb 显式指定"
                                "区域")
            # 容量取保守下界（print_size 3 位有效数字）并按 erase 组对齐，
            # 防止越界擦除；尾部 < ~16M 可能残留
            cap_blk = cap // 512
            cap_blk -= cap_blk % grp_blk
            start_blk, cnt_blk = 0, cap_blk
        else:
            start_blk = args.offset_mb * 2048
            end_blk = start_blk + args.size_mb * 2048
            # eMMC erase 组对齐：起始向下、长度向上（与 mmc_berase 一致）
            start_blk -= start_blk % grp_blk
            end_blk = -(-end_blk // grp_blk) * grp_blk
            cnt_blk = end_blk - start_blk
            if cap is not None and end_blk > -(-cap // 512):
                raise BurnError(
                    "清空范围 [%dM, %dM) 超出 eMMC 容量（约 %.1f GiB）"
                    % (args.offset_mb, args.offset_mb + args.size_mb,
                       cap / 1024 ** 3))
        log("      mmc erase：扇区 0x%x ~ 0x%x（0x%x 块，erase 组 0x%x 块"
            "对齐）" % (start_blk, start_blk + cnt_blk, cnt_blk, grp_blk))
        chunk = 0x20000                    # 每条命令擦 64MB（参数为 hex）
        done = 0
        while done < cnt_blk:
            n = min(chunk, cnt_blk - done)
            run("mmc erase %x %x" % (start_blk + done, n), timeout=300,
                ok_text="blocks erased: OK")
            done += n
            progress_bar(done, cnt_blk, args.verbose)

    if not args.no_reset:
        if isinstance(cons, DownloadConsole):
            try:
                cons.command("reset", timeout=15)
            except BurnError:
                pass                  # reset 后 [EOT] 可能不来，忽略
        else:
            cons.ser.write(b"reset\n")
        log("      已发 reset")


# ---------------------------------------------------------------------------
# 子命令
# ---------------------------------------------------------------------------

def parse_size_mb(text):
    """解析 MB 粒度位置/长度："0M"、"1"、"2G" 均可，最小单位 1M"""
    t = text.strip()
    mult = 1
    if t[-1:] in ("G", "g"):
        mult, t = 1024, t[:-1]
    elif t[-1:] in ("M", "m"):
        t = t[:-1]
    try:
        return int(t) * mult
    except ValueError:
        raise BurnError("无法解析位置/长度 %r（格式如 0M:1M，单位 M/G，最小 1M）"
                        % text)


def parse_image_spec(spec):
    """--image 支持内联指定烧录位置与长度上限：
    镜像 / 镜像:起始 / 镜像:起始:长度（如 boot_image_4G.bin:0M:1M，
    起始=从 0M 处烧，长度=上限 1M）。返回 (路径, 起始MB|None, 长度MB|None)"""
    parts = spec.rsplit(":", 2)
    if len(parts) == 1:
        return spec, None, None
    path = parts[0]
    if not path:
        raise BurnError("--image 缺少镜像路径：%r" % spec)
    off_mb = parse_size_mb(parts[1])
    max_mb = parse_size_mb(parts[2]) if len(parts) == 3 else None
    if max_mb is not None and max_mb <= 0:
        raise BurnError("镜像长度上限必须大于 0：%r" % spec)
    return path, off_mb, max_mb


def cmd_inspect(args):
    args.image = parse_image_spec(args.image)[0]
    with open(args.image, "rb") as f:
        data = f.read()
    info = parse_boot_image(data)
    log("镜像文件         : %s" % args.image)
    log("文件大小         : %d (0x%x) 字节" % (info["file_size"], info["file_size"]))
    log("gsl_code_area_len: 0x%x" % info["gsl_code_area_len"])
    log("params 区偏移    : 0x%x" % info["params_area_off"])
    log("Boot_Entry_Point : 0x%08x" % info["boot_entry_point"])
    log("unchecked/checked: 0x%x / 0x%x" %
        (info["unchecked_area_len"], info["checked_area_len"]))
    log("自描述总长       : %d (0x%x)" % (info["total_len"], info["total_len"]))
    if not info["size_match"]:
        raise BurnError("自描述总长 0x%x 与文件大小 0x%x 不一致，不是完整镜像！"
                        % (info["total_len"], info["file_size"]))
    log("自描述校验       : 与文件大小一致 OK")
    log("eMMC 占用        : %d 块（0x%x 扇区，1MB 引导区内为正常）"
        % ((info["file_size"] + 511) // 512, (info["file_size"] + 511) // 512))
    return 0


def cmd_probe(args):
    ser = Serial(args.port, args.baud)
    if args.trigger or args.ack:
        log("引导字节 + TYPE 握手探测 %s @ %d 8N1，最长 %d 秒"
            % (args.port, args.baud, args.timeout))
        log("请【现在给单板上电】（板端上电自检发引导字节等 0xAA，随后应答"
            "TYPE 帧）。")
        try:
            if not boot_info_gate(ser, verbose=True,
                                  timeout=float(args.timeout)):
                log("== %.0fs 未捕获引导字节，改发 TYPE 帧探测..."
                    % float(args.timeout))
            version, chip_id, flags = type_handshake(
                ser, verbose=True, timeout=TYPE_POST_GATE_TIMEOUT)
            log("== [关键] TYPE 应答成功：版本=%d 芯片ID=0x%08X flags=0x%02X"
                % (version, chip_id, flags))
            log("== 可进入裸烧传输（burn 命令）。")
            return 0
        except BurnError as e:
            log("== %s" % e)
            log("== 无应答通常是：本命令启动前板子已上电（引导字节窗口只有"
                "5 轮×10ms，请断电重上电），或串口线/端口不对。")
            return 1
        except KeyboardInterrupt:
            return 1
        finally:
            ser.close()
    log("监听 %s @ %d 8N1，Ctrl+C 退出（十六进制 + 文本）..."
        % (args.port, args.baud))
    try:
        while True:
            data = ser.read(0.2)
            if data:
                stamp = time.strftime("%H:%M:%S")
                text = "".join(chr(c) if 32 <= c < 127 else "." for c in data)
                log("%s  %-48s  %s"
                    % (stamp, binascii.hexlify(data).decode(), text))
    except KeyboardInterrupt:
        log("\n退出")
        return 0
    finally:
        ser.close()


def cmd_burn(args):
    # 解析全部镜像规格（--image 可重复，一次会话循环烧录多个镜像）
    specs = []
    for spec in args.image:
        path, off_mb, max_mb = parse_image_spec(spec)
        specs.append({"path": path, "off_mb": off_mb, "max_mb": max_mb})
    if any(s["off_mb"] is not None or s["max_mb"] is not None for s in specs):
        if args.offset_mb is not None or args.max_mb is not None:
            raise BurnError(
                "--image 镜像:起始:长度 与 --offset-mb/--max-mb 只能用一种")
    if args.offset_mb is not None:
        if args.offset_blk:
            raise BurnError("--offset-blk 与 --offset-mb 只能指定一个")
        args.offset_blk = args.offset_mb * 2048    # 1MB = 2048 扇区
    if len(specs) > 1 and (args.offset_blk or args.max_mb is not None):
        raise BurnError("多镜像烧录：起始/长度请在每个 --image 中内联指定"
                        "（镜像:起始[:长度]）")

    # 读入全部镜像；自描述头校验通过的即 boot 镜像（全表仅允许一个）
    for s in specs:
        with open(s["path"], "rb") as f:
            data = f.read()
        s["image"] = data
        s["file_size"] = len(data)
        s["blk"] = (len(data) + 511) // 512
        try:
            info = parse_boot_image(data)
        except BurnError:
            info = None
        s["info"] = info if info and info["size_match"] else None
    boots = [s for s in specs if s["info"] is not None]
    if len(boots) != 1:
        raise BurnError(
            "必须且只能有一个合法 boot 镜像（自描述头校验通过），实际 %d 个；"
            "裸数据镜像（如 bootenv.bin）需与 boot 镜像一起烧录" % len(boots))
    boot = boots[0]
    # 下载链靠 boot 镜像拉起 U-Boot，故它必须最先烧，其余按指定顺序随后
    specs = [boot] + [s for s in specs if s is not boot]

    for s in specs:
        if s["off_mb"] is not None:
            s["off_blk"] = s["off_mb"] * 2048
        elif len(specs) == 1:
            s["off_blk"] = args.offset_blk
        else:
            raise BurnError("多镜像烧录：%s 必须内联起始位置（%s:起始[:长度]）"
                            % (s["path"], s["path"]))
        if s["max_mb"] is not None and s["blk"] > s["max_mb"] * 2048:
            raise BurnError(
                "%s 需写 %d 块（约 %dM），超过长度上限 %dM；"
                "不做截断写入，请调整限制或更换镜像"
                % (s["path"], s["blk"], -(-s["blk"] // 2048), s["max_mb"]))
    # 镜像间写入区间不得重叠
    rs = sorted((s["off_blk"], s["off_blk"] + s["blk"], s["path"])
                for s in specs)
    for a, b in zip(rs, rs[1:]):
        if b[0] < a[1]:
            raise BurnError("镜像写入区间重叠：%s 与 %s" % (a[2], b[2]))
    # 位置/长度由用户显式指定即授权，不再做 env 区重叠拦截
    # （1M 边界提示仅 eMMC 目标有意义：1M 起是 env 区）
    if args.target == "emmc":
        for s in specs:
            if s["off_blk"] + s["blk"] > ENV_OFFSET_BLK:
                log("      注意：%s 写入范围越过 1M 引导区边界，将覆盖 env/"
                    "后续分区" % s["path"], C_WARN)

    def _tgt_text(s):
        if args.target == "spi":
            return ("SPI Flash，[%dM, %dM) 区间（起始地址 0x%x，写入 %d 字节"
                    % (s["off_blk"] // 2048,
                       s["off_blk"] // 2048 + -(-s["blk"] // 2048),
                       s["off_blk"] * 512, s["file_size"]))
        return ("eMMC dev %d，[%dM, %dM) 区间（起始扇区 0x%x，写入 %d 块"
                % (args.mmc_dev, s["off_blk"] // 2048,
                   s["off_blk"] // 2048 + -(-s["blk"] // 2048),
                   s["off_blk"], s["blk"]))

    if len(specs) == 1:
        s = specs[0]
        log("镜像       : %s（%d 字节，%d 块）"
            % (s["path"], s["file_size"], s["blk"]))
        tgt = _tgt_text(s)
        if s["max_mb"] is not None:
            tgt += "，上限 %dM" % s["max_mb"]
        log("目标       : " + tgt + ")")
        log("Boot 入口  : 0x%08x" % boot["info"]["boot_entry_point"])
    else:
        log("烧写顺序   : " + "  →  ".join(
            "%s@%dM" % (s["path"], s["off_blk"] // 2048) for s in specs))
        for i, s in enumerate(specs):
            log("  [%d/%d] %s → [%dM, %dM)（%d 字节，%d 块）"
                % (i + 1, len(specs), s["path"], s["off_blk"] // 2048,
                   s["off_blk"] // 2048 + -(-s["blk"] // 2048),
                   s["file_size"], s["blk"]))
            log("        目标 : " + _tgt_text(s) + ")")
        log("Boot 入口  : 0x%08x（%s）"
            % (boot["info"]["boot_entry_point"], boot["path"]))
    # 不做二次确认：目标介质/位置/长度均在命令行显式指定，指定即执行
    # （--yes 参数保留兼容，已无实际作用）

    ser = Serial(args.port, args.baud)
    try:
        if not args.skip_download:
            log("串口已监听，等待板子上电/重新上电...")
        do_burn(ser, args, specs)
        log("\n烧写完成。", C_OK)
        return 0
    finally:
        ser.close()


def cmd_erase(args):
    # 清空范围：--all 全盘，或 --offset-mb + --size-mb 局部（成对，最小 1M）
    if args.all:
        if args.offset_mb is not None or args.size_mb is not None:
            raise BurnError("--all 与 --offset-mb/--size-mb 只能用一种")
    else:
        if args.offset_mb is None or args.size_mb is None:
            raise BurnError(
                "需指定清空范围：--all 清全盘，或 --offset-mb 与 --size-mb"
                " 成对指定（如 --offset-mb 2 --size-mb 10 = 清空 2M~12M）")
        if args.offset_mb < 0:
            raise BurnError("--offset-mb 不能为负")
        if args.size_mb <= 0:
            raise BurnError("--size-mb 必须大于 0")

    # boot 镜像：串口下载链拉起 U-Boot 用（--skip-download 时可省）
    image = None
    if not args.skip_download:
        if not args.image:
            raise BurnError(
                "串口下载链需要 --image 提供 boot 镜像（boot_image_4G.bin/"
                "boot_image_8G.bin）；板子已在 U-Boot 控制台时可用 "
                "--skip-download 免镜像")
        with open(args.image, "rb") as f:
            image = f.read()
        try:
            info = parse_boot_image(image)
        except BurnError as e:
            raise BurnError("%s 不是合法 boot 镜像：%s" % (args.image, e))
        if not info["size_match"]:
            raise BurnError("%s 不是完整镜像（自描述总长 0x%x ≠ 文件大小"
                            " 0x%x）" % (args.image, info["total_len"],
                                         info["file_size"]))

    log("目标       : " + ("SPI Flash" if args.target == "spi"
                          else "eMMC dev %d" % args.mmc_dev))
    if args.all:
        log("清空范围   : 全盘")
    else:
        log("清空范围   : [%dM, %dM)（--size-mb %d）"
            % (args.offset_mb, args.offset_mb + args.size_mb, args.size_mb))
    if image:
        log("Boot 镜像  : %s（入口 0x%08x，仅用于拉起 U-Boot，不写入介质）"
            % (args.image, info["boot_entry_point"]))
    # 不做二次确认：目标介质/清空范围均在命令行显式指定，指定即执行
    # （--yes 参数保留兼容，已无实际作用）

    ser = Serial(args.port, args.baud)
    try:
        if not args.skip_download:
            log("串口已监听，等待板子上电/重新上电...")
        do_erase(ser, args, image)
        log("\n清空完成。", C_OK)
        if args.all:
            log("介质已全盘清空，板子重启后为空板，可用 burn 重新烧写。")
        return 0
    finally:
        ser.close()


def cmd_console(args):
    """人工透传：终端 ↔ 串口，Ctrl+] 退出"""
    import tty as _tty
    old_attrs = termios.tcgetattr(sys.stdin)
    ser = Serial(args.port, args.baud)
    log("透传 %s @ %d，Ctrl+] 退出" % (args.port, args.baud))
    try:
        _tty.setraw(sys.stdin.fileno())
        while True:
            r, _, _ = select.select([sys.stdin, ser.fd], [], [], 0.1)
            if sys.stdin in r:
                ch = os.read(sys.stdin.fileno(), 1)
                if ch == b"\x1d":          # Ctrl+]
                    break
                ser.write(ch)
            if ser.fd in r:
                data = ser.read(0.05)
                if data:
                    sys.stdout.buffer.write(data)
                    sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_attrs)
        ser.close()
        log("\n退出")
    return 0


def cmd_selftest(_args):
    # CRC-16/XMODEM 标准向量："123456789" -> 0x31C3
    v = crc16_xmodem(b"123456789")
    assert v == 0x31C3, "CRC16 自检失败：0x%04x" % v
    # u-boot AB/CD CRC16（向量与 lib/crc16.c 编译出的 C 参考交叉验证）
    assert crc16_uboot(b"\xAB\x00\x08") == 0xCC65
    assert crc16_uboot(b"\xCDmmc dev 0") == 0x121F
    assert crc16_uboot(b"123456789") == 0x31C3
    # AB/CD 帧结构
    f = ab_frame(8)
    assert f == b"\xAB\x00\x08" + struct.pack(">H", crc16_uboot(b"\xAB\x00\x08"))
    c = cd_frame(b"mmc dev 0")
    assert c[:1] == b"\xCD" and c[1:-2] == b"mmc dev 0"
    assert struct.unpack(">H", c[-2:])[0] == crc16_uboot(c[:-2])
    # TYPE 帧（14 字节，CRC=uboot 算法覆盖前 12 字节）
    tf = type_frame(0, 0)
    assert len(tf) == 14 and tf[:4] == b"\xBD\x00\xFF\x01"
    assert struct.unpack(">H", tf[-2:])[0] == crc16_uboot(tf[:12])
    # 帧长度与字段（FILE 帧 <len:4BE><addr:4BE>，长度在前——SendHeadFrame
    # 按参数序写帧体：edx=长度先上、r8d=地址后上，与 gsl uart.c 一致）
    ff = file_frame(STEP1_ADDR, 0x10000)
    assert len(ff) == 14 and ff[0] == 0xFE and ff[1] == 0 and ff[2] == 0xFF
    assert ff[3] == LOAD_RAM and ff[4:8] == b"\x00\x01\x00\x00"
    assert ff[8:12] == struct.pack(">I", STEP1_ADDR)
    df = data_frame(1, b"\x00" * 1024)
    assert len(df) == 3 + 1024 + 2 and df[0] == 0xDA and df[1] == 1 \
        and df[2] == 0xFE
    ef = eot_frame(3)
    assert len(ef) == 5 and ef[0] == 0xED and ef[1] == 3 and ef[2] == 0xFC
    # CRC 覆盖 pos 0..len-2，末两字节大端；算法=Common::calc_crc16
    # （=crc16_uboot，u-boot 查表+补 2 轮零字节；FILE/DATA/EOT 同款）
    assert struct.unpack(">H", ff[-2:])[0] == crc16_uboot(ff[:-2])
    assert struct.unpack(">H", df[-2:])[0] == crc16_uboot(df[:-2])
    assert struct.unpack(">H", ef[-2:])[0] == crc16_uboot(ef[:-2])
    # 分片与 EOT 序号（gsl uart.c parse_eot_frame：EOT seq = 分片数+1）
    chunks, eot_seq = split_payload(b"\x00" * 100)
    assert len(chunks) == 1 and eot_seq == 2 and len(chunks[0]) == 100
    chunks, eot_seq = split_payload(b"\x00" * 2048)
    assert len(chunks) == 2 and eot_seq == 3
    # 尾帧长度（4 + 剩余字节数）
    tail = split_payload(b"\x00" * 414544)[0][-1]
    assert len(tail) == 414544 - 404 * 1024 == 848
    # 裸烧首传块与分段参数（libburn GetChipVer11FileList，chipType 0xB）
    assert len(PRE_STEP0) == 0x48 and PRE_STEP0_ADDR == 0x04013000
    assert STEP2_ADDR == 0x04020A00 and DDR_DOWNLOAD_ADDR == 0x41000000
    # PartTwo（CAM department=1 实际链）：CheckSystemId 白名单 + 版本化
    # 镜像解析（V7=SS928V100 分支，段表套实际镜像尺寸 0x65340）
    assert check_system_id(3, 0x37980320) and check_system_id(0, 0xDEADBEEF)
    assert not check_system_id(3, 0xDEADBEEF) and check_system_id(7, 0x1234)
    img = bytearray(0x65340)
    struct.pack_into("<I", img, 0x808, 0)              # V7 的 L（HslCode 长度）
    base = 0x0C00
    struct.pack_into("<I", img, base + 0x444, 0x3C7896E1)   # P1 参数 magic
    struct.pack_into("<I", img, base + 0x418, 0x100)        # P2
    struct.pack_into("<I", img, base + 0x448, 0x2000)       # P3
    p = read_boot_params(7, 0xC3020200, bytes(img))
    assert p["pubkey"] == (0x0000, 0x400)
    assert p["hslkey"] == (0x0400, 0x800)
    assert p["hslcode"] == (0x0C00, 0)
    assert p["head"] == (0x0C00, 0x3000)
    assert p["param"] == (0x0C00 + 0x100 + 0x3000, 0x2000)
    assert p["boot"] == (0x0C00, 0x65340 - 0x0C00)
    # 未知版本：不解析，整镜像单段（libburn 默认分支 Boot=全文件）
    p9 = read_boot_params(9, 0x11223344, bytes(img))
    assert p9["boot"] == (0, 0x65340) and p9["head"] is None
    log("自检通过：FE/DA/ED 帧 CRC=u-boot 查表算法(0x31C3)，帧长 14/1029/5，"
        "FILE 帧 <len><addr> 字段序正确，EOT seq=分片数，尾帧 848 字节；")
    log("u-boot AB/CD CRC16 向量 CC65/121F/31C3，AB/CD 帧结构正确；")
    log("PartTwo：TYPE 帧 14B/应答 15B 解析、CheckSystemId 白名单、"
        "V7 段表 PubKey/HslKey/HslCode/Head/Param/Boot 与 libburn 一致")
    return 0


def _add_common(p, suppress=False):
    """公共串口参数；子命令层用 SUPPRESS 默认值，避免覆盖子命令前给出的值，
    同时让 --port/--baud/--verbose 放在子命令前或后都可用。"""
    sup = argparse.SUPPRESS if suppress else None
    p.add_argument("--port", default=sup or "/dev/ttyUSB0",
                   help="串口设备（默认 /dev/ttyUSB0）")
    p.add_argument("--baud", type=int, default=sup if sup else DEFAULT_BAUD)
    p.add_argument("--verbose", action="store_true", default=sup if sup else False,
                   help="输出原始串口日志")


def main():
    ap = argparse.ArgumentParser(
        description="hi3403/SS928V100 串口烧写工具（对齐 ToolPlatform 串口烧写流程）")
    _add_common(ap)

    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("inspect", help="解析 boot_image 自描述头")
    _add_common(p, suppress=True)
    p.add_argument("--image", required=True)

    p = sub.add_parser("probe", help="监听串口输出（诊断）")
    _add_common(p, suppress=True)
    p.add_argument("--ack", action="store_true",
                   help="引导字节门控 + TYPE 握手探测（诊断用，字节级日志；"
                        "先启动本命令再给板子上电）")
    p.add_argument("--trigger", action="store_true",
                   help="同 --ack（保留旧参数名）")
    p.add_argument("--timeout", type=int, default=60,
                   help="握手探测等待秒数（默认 60）")

    p = sub.add_parser(
        "burn", help="烧写镜像到 eMMC/SPI flash（支持多镜像循环烧录）",
        formatter_class=argparse.RawTextHelpFormatter,
        epilog="示例：\n"
               "  # 单镜像：默认烧 eMMC 0-1M 引导区（先启动命令再给板上电）\n"
               "  python3 hi3403_serial_burn.py burn --port /dev/ttyUSB0 "
               "--image boot_image_4G.bin\n"
               "  # 内联指定起始位置与长度上限（MB，最小 1M；超限报错不截断）\n"
               "  python3 hi3403_serial_burn.py burn "
               "--image boot_image_4G.bin:0M:1M\n"
               "  # 多镜像循环烧录：boot_image 0-1M + bootenv 1-2M\n"
               "  #（boot 镜像自动最先烧；每个镜像都必须内联起始位置）\n"
               "  python3 hi3403_serial_burn.py burn --port /dev/ttyUSB0 "
               "--target emmc --image boot_image_4G.bin:0M:1M "
               "--image bootenv.bin:1M:2M\n"
               "  # 烧 SPI NOR flash（需板端 U-Boot 编入 sf 命令）\n"
               "  python3 hi3403_serial_burn.py burn --target spi "
               "--image boot_image_4G.bin:0M:1M\n")
    _add_common(p, suppress=True)
    p.add_argument("--image", required=True, action="append",
                   help="boot_image_4G.bin / boot_image_8G.bin；可内联指定烧录"
                        "位置与长度上限：镜像:起始:长度（MB，最小 1M）\n"
                        "  boot_image_4G.bin:0M:1M = 从 0M 烧、上限 1M\n"
                        "  boot_image_4G.bin:1M    = 从 1M 烧、不限长度\n"
                        "可重复本参数循环烧录多个镜像（boot 镜像自动最先烧；\n"
                        "多镜像时每个都必须内联起始位置，且区间不得重叠）")
    p.add_argument("--mmc-dev", type=int, default=0,
                   help="eMMC 设备号（默认 0；仅 --target emmc 有效）")
    p.add_argument("--target", choices=("emmc", "spi"), default="emmc",
                   help="烧写目标介质：\n"
                        "  emmc  eMMC（默认）\n"
                        "  spi   SPI NOR flash（需板端 U-Boot 编入 sf 命令，\n"
                        "        量产 defconfig 未编入，需改配置重出 boot 镜像）")
    p.add_argument("--offset-blk", type=lambda x: int(x, 0), default=0,
                   help="起始扇区（默认 0；单镜像时可用）")
    p.add_argument("--offset-mb", type=lambda x: int(x, 0), default=None,
                   help="起始位置，MB 粒度（如 --offset-mb 1 = 从 1M 处烧）；\n"
                        "与 --offset-blk 及 --image 内联写法互斥")
    p.add_argument("--max-mb", type=lambda x: int(x, 0), default=None,
                   help="写入长度上限，MB 粒度（镜像超过即报错，不截断）；\n"
                        "与 --image 内联写法互斥")
    p.add_argument("--load-addr", type=lambda x: int(x, 0), default=DEFAULT_LOAD_ADDR)
    p.add_argument("--read-addr", type=lambda x: int(x, 0), default=DEFAULT_READ_ADDR)
    p.add_argument("--skip-download", action="store_true",
                   help="跳过握手，直接驱动控制台可用的 U-Boot")
    p.add_argument("--skip-verify", action="store_true")
    p.add_argument("--no-reset", action="store_true", help="完成后不发 reset")
    p.add_argument("--yes", action="store_true",
                   help="（已废弃）命令行显式指定即执行，不再有二次确认")

    p = sub.add_parser(
        "erase", help="清空 eMMC/SPI Flash 的部分或全部空间",
        formatter_class=argparse.RawTextHelpFormatter,
        epilog="示例：\n"
               "  # 清空 eMMC 全盘（先启动命令再给板上电，串口链拉起 U-Boot）\n"
               "  python3 hi3403_serial_burn.py erase --port /dev/ttyUSB0 "
               "--image boot_image_4G.bin --all\n"
               "  # 清空 eMMC 2M~12M 区间（MB 粒度，按 erase 组对齐）\n"
               "  python3 hi3403_serial_burn.py erase "
               "--image boot_image_4G.bin --offset-mb 2 --size-mb 10\n"
               "  # 板子已在 U-Boot 控制台（autoboot 倒计时内回车）时免下载链\n"
               "  python3 hi3403_serial_burn.py erase --skip-download --all\n"
               "  # 清空 SPI NOR flash（需板端 U-Boot 编入 sf 命令）\n"
               "  python3 hi3403_serial_burn.py erase --target spi "
               "--skip-download --all\n")
    _add_common(p, suppress=True)
    p.add_argument("--image",
                   help="boot 镜像（串口下载链拉起 U-Boot 用，同 burn；\n"
                        "--skip-download 时可省）")
    p.add_argument("--target", choices=("emmc", "spi"), default="emmc",
                   help="清空目标介质：\n"
                        "  emmc  eMMC（默认）\n"
                        "  spi   SPI NOR flash（需板端 U-Boot 编入 sf 命令，\n"
                        "        量产 defconfig 未编入，需改配置重出 boot 镜像）")
    p.add_argument("--mmc-dev", type=int, default=0,
                   help="eMMC 设备号（默认 0；仅 --target emmc 有效）")
    p.add_argument("--all", action="store_true",
                   help="清空整个介质（容量按 mmc info/sf probe 上报值）")
    p.add_argument("--offset-mb", type=lambda x: int(x, 0), default=None,
                   help="起始位置，MB 粒度（与 --size-mb 成对使用，"
                        "不能与 --all 同用）")
    p.add_argument("--size-mb", type=lambda x: int(x, 0), default=None,
                   help="清空长度，MB 粒度（与 --offset-mb 成对使用）")
    p.add_argument("--skip-download", action="store_true",
                   help="跳过握手，直接驱动控制台可用的 U-Boot")
    p.add_argument("--no-reset", action="store_true", help="完成后不发 reset")
    p.add_argument("--yes", action="store_true",
                   help="（已废弃）命令行显式指定即执行，不再有二次确认")

    p = sub.add_parser("console", help="人工透传 U-Boot 控制台（Ctrl+] 退出）")
    _add_common(p, suppress=True)
    sub.add_parser("selftest", help="帧协议自检")

    args = ap.parse_args()
    if args.cmd == "inspect":
        return cmd_inspect(args)
    if args.cmd == "probe":
        return cmd_probe(args)
    if args.cmd == "burn":
        return cmd_burn(args)
    if args.cmd == "erase":
        return cmd_erase(args)
    if args.cmd == "console":
        return cmd_console(args)
    if args.cmd == "selftest":
        return cmd_selftest(args)
    return 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except BurnError as e:
        log("错误：%s" % e, C_ERR)
        sys.exit(2)
    except KeyboardInterrupt:
        log("\n中断")
        sys.exit(130)
