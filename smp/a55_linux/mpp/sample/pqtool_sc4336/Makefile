include ../Makefile.param

SMP_SRCS := test_main.c isoc23_compat.c
TARGET := test_pqt

TARGET_PATH := $(PWD)

# run on board with isolated glibc via sysroot ld-linux (board glibc is too old for openeuler toolchain)
# link rule in smp_linux.mak uses CFLAGS, not LDFLAGS
CFLAGS += -Wl,--allow-multiple-definition

MPI_LIBS += -l_pqstream -l_pqcontrol -lss_snap -lss_hnr -lss_motionfusion -lot_mpi_isp -lot_sensor_i2c
# static link: -lm must sit inside --start-group (isp_bayernr needs sqrtf)
MPI_LIBS += -lm
MPI_LIBS += -lstdc++

# 官方 pqtool 链接形态(见 "Makefile - 副本")除 lib_pqstream/lib_pqcontrol 外均为动态库。
# Makefile.param 默认把 ISP 算法库静态链入, 会与 sensor 注册的实例分裂:
# 症状为 "Sensor doesn't register to ae/awb(0)" PQStream 黑屏, 故统一替换为动态。
PQTOOL_DYN_LIBS = ss_mpi ss_ae ss_isp ot_isp ss_awb ss_dehaze ss_extend_stats \
    ss_drc ss_ldci ss_crb ss_bnr ss_calcflicker ss_ir_auto ss_acs sns_hy_s0603
$(foreach l,$(PQTOOL_DYN_LIBS),$(eval MPI_LIBS := $(subst $(REL_LIB)/lib$(l).a,-l$(l),$(MPI_LIBS))))

include $(PWD)/../$(ARM_ARCH)_$(OSTYPE).mak
