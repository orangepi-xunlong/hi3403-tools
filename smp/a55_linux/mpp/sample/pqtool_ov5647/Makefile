include ../Makefile.param

SMP_SRCS := test_main.c
TARGET := test_pqt

TARGET_PATH := $(PWD)

# 添加 -static 标志进行完全静态链接
LDFLAGS += -static

MPI_LIBS += -l_pqstream -l_pqcontrol -lss_snap -lss_hnr -lss_motionfusion -lot_mpi_isp -lot_sensor_i2c

include $(PWD)/../$(ARM_ARCH)_$(OSTYPE).mak
