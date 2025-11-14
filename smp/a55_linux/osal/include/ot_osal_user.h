/*
 * Copyright (c) 2025 HiSilicon (Shanghai) Technologies Co., Ltd.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 * 
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 * 
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, see
 * <https://www.gnu.org/licenses/>.
 */

#ifndef __OT_OSAL_USER__
#define __OT_OSAL_USER__

#include "autoconf.h"
#ifdef CONFIG_USER_SPACE
#include <sys/types.h>
#else
#include <linux/types.h>
#endif
#include "ot_osal.h"

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif
#endif

#ifdef CONFIG_USER_SPACE
int osal_opendev(const char *path, int flag, ...);
int osal_closedev(int fd);
int osal_readdev(int fd, void *buf, unsigned long count);
int osal_writedev(int fd, const void *buf, unsigned long count);
int osal_ioctldev(int fd, unsigned int cmd, ...);
void *osal_mmapdev(void *addr, unsigned long length, int prot, int flags, int fd, unsigned long offset);
int osal_select(int nfds, fd_set *readfds, fd_set *writefds, fd_set *exceptfds, struct timeval *timeout);
int osal_init(void);
void osal_exit(void);

#define OSAL_OPEN     osal_opendev
#define OSAL_READ     osal_readdev
#define OSAL_WRITE    osal_writedev
#define OSAL_IOCTL    osal_ioctldev
#define OSAL_CLOSE    osal_closedev
#define OSAL_MMAP     osal_mmapdev
#define OSAL_SELECT   osal_select

#else // kernel space
#define OSAL_OPEN     open
#define OSAL_READ     read
#define OSAL_WRITE    write
#define OSAL_IOCTL    ioctl
#define OSAL_CLOSE    close
#define OSAL_MMAP     mmap
#define OSAL_SELECT   select
#endif

#ifdef __cplusplus
#if __cplusplus
}
#endif
#endif

#endif
