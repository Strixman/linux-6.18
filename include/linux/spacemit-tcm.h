/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SPACEMIT_TCM_H
#define _LINUX_SPACEMIT_TCM_H

#include <linux/errno.h>
#include <linux/types.h>

struct vm_area_struct;

#ifdef CONFIG_SPACEMIT_TCM
int spacemit_tcm_range(struct vm_area_struct *vma, unsigned long addr,
		       size_t len, phys_addr_t *phys);
#else
static inline int spacemit_tcm_range(struct vm_area_struct *vma, unsigned long addr,
				     size_t len, phys_addr_t *phys)
{
	return -ENODEV;
}
#endif

#endif
