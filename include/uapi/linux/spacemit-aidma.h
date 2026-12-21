/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_SPACEMIT_AIDMA_H
#define _UAPI_LINUX_SPACEMIT_AIDMA_H

#include <linux/ioctl.h>
#include <linux/types.h>

/*
 * /dev/aidma_list, 32 slots. Fill the selected slots with status FREE
 * before submitting. Pass a pointer to a mask, bit i for slot i. Zero
 * checks support. Submitting a busy mask fails without starting any slot.
 * Cancel changes queued requests to ERROR. Running DMA cannot be canceled.
 */
#define SPACEMIT_AIDMA_SUBMIT	_IOW('H', 0xd0, __u32)
#define SPACEMIT_AIDMA_CANCEL	_IOW('H', 0xd1, __u32)

#endif
