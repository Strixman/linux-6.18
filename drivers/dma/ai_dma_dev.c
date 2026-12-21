// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spacemit hdma service driver support
 *
 * Copyright (c) 2025 SPACEMIT, Co. Ltd.
 */
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/kref.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/msi.h>
#include <linux/mutex.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/sched/mm.h>
#include <linux/slab.h>
#include <linux/spacemit-tcm.h>
#include <uapi/linux/spacemit-aidma.h>
#include <linux/workqueue.h>
#include "ai_dma.h"

#define DEVICE_NAME	"ai_dma"
#define REQLIST_NAME	"aidma_list"
#define DMAMSI_NAME	"dma_msi"
#define GET_MSI_HWIRQ	0
#define LIST_BYTES	(AIDMA_MAX_REQ * sizeof(struct aidma_req))

struct aidma_buffer {
	struct kref ref;
	struct device *dev;
	size_t size;
	void *cpu;
	dma_addr_t addr;
};

struct aidma_list {
	struct kref ref;
	struct list_head node;
	struct mm_struct *mm;
	struct device *dev;
	struct aidma_req *slots;
	dma_addr_t addr;
	unsigned long busy;
	unsigned int cursor;
	unsigned int mappings;
};

struct aidma_engine {
	struct ai_dmac *dma;
	struct aidma_list *owner;
	struct aidma_buffer *src;
	struct aidma_buffer *dst;
	unsigned int slot;
	unsigned long started;
	bool warned;
};

static DEFINE_MUTEX(aidma_lock);
static LIST_HEAD(dma_req_list);
static struct aidma_engine engines[AXI_DMAC_NUM];
static unsigned long msi_addr;
static unsigned int msi_hwirq;

/* K3's eight coherent controllers share a direct DMA address space. */
int aidma_register(struct ai_dmac *dma)
{
	unsigned int i;

	guard(mutex)(&aidma_lock);
	for (i = 0; i < ARRAY_SIZE(engines); i++) {
		if (!engines[i].dma) {
			dma->id = i;
			engines[i].dma = dma;
			return 0;
		}
	}
	return -ENOSPC;
}

static struct device *aidma_device(void)
{
	guard(mutex)(&aidma_lock);
	return engines[0].dma ? engines[0].dma->dev : NULL;
}

static void aidma_free_buffer(struct kref *ref)
{
	struct aidma_buffer *b = container_of(ref, struct aidma_buffer, ref);

	dma_free_coherent(b->dev, b->size, b->cpu, b->addr);
	kfree(b);
}

static void aidma_put_buffer(struct aidma_buffer *b)
{
	if (b)
		kref_put(&b->ref, aidma_free_buffer);
}

static void dma_vma_open(struct vm_area_struct *vma)
{
	struct aidma_buffer *b = vma->vm_private_data;

	kref_get(&b->ref);
}

static void dma_vma_close(struct vm_area_struct *vma)
{
	aidma_put_buffer(vma->vm_private_data);
}

static const struct vm_operations_struct dma_vm_ops = {
	.open = dma_vma_open,
	.close = dma_vma_close,
};

static int dma_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct device *dev = aidma_device();
	struct aidma_buffer *b;
	size_t size = vma->vm_end - vma->vm_start;
	int ret;

	if (!dev)
		return -ENODEV;
	if (!(vma->vm_flags & VM_SHARED) || vma->vm_pgoff || size > SZ_4M)
		return -EINVAL;

	b = kzalloc(sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	b->cpu = dma_alloc_coherent(dev, size, &b->addr, GFP_KERNEL);
	if (!b->cpu) {
		kfree(b);
		return -ENOMEM;
	}
	b->size = size;
	b->dev = dev;
	kref_init(&b->ref);
	ret = dma_mmap_coherent(dev, vma, b->cpu, b->addr, size);
	if (ret) {
		aidma_put_buffer(b);
		return ret;
	}

	vma->vm_ops = &dma_vm_ops;
	vma->vm_private_data = b;
	vm_flags_set(vma, VM_DONTCOPY | VM_DONTEXPAND | VM_DONTDUMP);
	return 0;
}

static void aidma_free_list(struct kref *ref)
{
	struct aidma_list *list = container_of(ref, struct aidma_list, ref);

	dma_free_coherent(list->dev, LIST_BYTES, list->slots, list->addr);
	mmdrop(list->mm);
	kfree(list);
}

static int dma_list_open(struct inode *inode, struct file *filp)
{
	struct device *dev = aidma_device();
	struct aidma_list *list;

	if (!dev || !current->mm)
		return -ENODEV;
	list = kzalloc(sizeof(*list), GFP_KERNEL);
	if (!list)
		return -ENOMEM;
	list->slots = dma_alloc_coherent(dev, LIST_BYTES, &list->addr, GFP_KERNEL);
	if (!list->slots) {
		kfree(list);
		return -ENOMEM;
	}
	list->dev = dev;
	list->mm = current->mm;
	mmgrab(list->mm);
	kref_init(&list->ref);
	filp->private_data = list;

	INIT_LIST_HEAD(&list->node);
	return 0;
}

/* A file descriptor can outlive every userspace mapping of its list.
 * Stop dispatching as soon as the last VMA goes away. An active engine
 * still owns its slot and buffers until EOT.
 */
static void dma_list_vma_open(struct vm_area_struct *vma)
{
	struct aidma_list *list = vma->vm_private_data;

	guard(mutex)(&aidma_lock);
	if (!list->mappings++)
		list_add_tail(&list->node, &dma_req_list);
}

static void dma_list_vma_close(struct vm_area_struct *vma)
{
	struct aidma_list *list = vma->vm_private_data;
	unsigned int i;

	guard(mutex)(&aidma_lock);
	if (--list->mappings)
		return;
	list_del_init(&list->node);
	for (i = 0; i < AIDMA_MAX_REQ; i++)
		if (!(list->busy & BIT(i)))
			WRITE_ONCE(list->slots[i].status, DMA_REQ_FREE);
}

static const struct vm_operations_struct dma_list_vm_ops = {
	.open = dma_list_vma_open,
	.close = dma_list_vma_close,
};

static int dma_list_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct aidma_list *list = file->private_data;
	int ret;

	if (current->mm != list->mm || !(vma->vm_flags & VM_SHARED) ||
	    vma->vm_pgoff || vma_pages(vma) != 1)
		return -EINVAL;
	vm_flags_set(vma, VM_DONTCOPY | VM_DONTEXPAND | VM_DONTDUMP);
	ret = dma_mmap_coherent(list->dev, vma, list->slots, list->addr, LIST_BYTES);
	if (ret)
		return ret;
	vma->vm_private_data = list;
	vma->vm_ops = &dma_list_vm_ops;
	dma_list_vma_open(vma);
	return 0;
}

static int dma_list_release(struct inode *inode, struct file *filp)
{
	struct aidma_list *list = filp->private_data;

	kref_put(&list->ref, aidma_free_list);
	return 0;
}

/*
 * Optional submission path without a userspace interrupt mapping.
 * Publish the full batch under the dispatch lock, so another client's
 * completion cannot observe partially prepared slots.
 */
static long dma_list_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct aidma_list *list = file->private_data;
	unsigned long mask;
	unsigned int i;
	u32 bits;

	if (cmd != SPACEMIT_AIDMA_SUBMIT && cmd != SPACEMIT_AIDMA_CANCEL)
		return -ENOTTY;
	if (current->mm != list->mm)
		return -EXDEV;
	if (get_user(bits, (u32 __user *)arg))
		return -EFAULT;
	if (!bits)
		return 0;

	mask = bits;
	guard(mutex)(&aidma_lock);
	if (!list->mappings)
		return -ENXIO;
	if (mask & list->busy)
		return -EBUSY;

	if (cmd == SPACEMIT_AIDMA_CANCEL) {
		for_each_set_bit(i, &mask, AIDMA_MAX_REQ) {
			if (READ_ONCE(list->slots[i].status) == DMA_REQ_SUBMIT)
				/* Publish terminal status as for validation failure. */
				smp_store_release(&list->slots[i].status, DMA_REQ_ERROR);
		}
		return 0;
	}

	for_each_set_bit(i, &mask, AIDMA_MAX_REQ)
		if (READ_ONCE(list->slots[i].status) != DMA_REQ_FREE)
			return -EBUSY;
	for_each_set_bit(i, &mask, AIDMA_MAX_REQ)
		/* Pair with dispatch's acquire load of SUBMIT. */
		smp_store_release(&list->slots[i].status, DMA_REQ_SUBMIT);
	aidma_kick();
	return 0;
}

static const struct file_operations ai_dma_fops = {
	.owner		= THIS_MODULE,
	.mmap		= dma_mmap,
};

static const struct file_operations req_fops = {
	.owner		= THIS_MODULE,
	.open		= dma_list_open,
	.release	= dma_list_release,
	.mmap		= dma_list_mmap,
	.unlocked_ioctl	= dma_list_ioctl,
};

/* Caller holds mmap_lock. Only driver allocations and fixed TCM qualify. */
static int aidma_resolve(struct mm_struct *mm, unsigned long addr, size_t len,
			 vm_flags_t access, struct aidma_buffer **hold, dma_addr_t *out)
{
	struct vm_area_struct *vma = vma_lookup(mm, addr);
	struct aidma_buffer *b;
	unsigned long offset;
	phys_addr_t phys;

	if (!vma || !(vma->vm_flags & access) || !(vma->vm_flags & VM_SHARED) ||
	    len > vma->vm_end - addr)
		return -EINVAL;

	if (vma->vm_ops != &dma_vm_ops) {
		if (spacemit_tcm_range(vma, addr, len, &phys) ||
		    phys > DMA_BIT_MASK(38) || len - 1 > DMA_BIT_MASK(38) - phys)
			return -EINVAL;
		*out = phys;
		return 0;
	}

	b = vma->vm_private_data;
	if (vma->vm_pgoff >= b->size >> PAGE_SHIFT)
		return -EINVAL;
	offset = (vma->vm_pgoff << PAGE_SHIFT) + (addr - vma->vm_start);
	if (offset >= b->size || len > b->size - offset)
		return -EINVAL;

	kref_get(&b->ref);
	*hold = b;
	*out = b->addr + offset;
	return 0;
}

/* Bound both endpoints by the padded matrix, including partial tiles. */
static size_t aidma_extent(const struct dma_transfer_param *p)
{
	const struct aipack_param *a = &p->ai_param;
	size_t m, k, elements;

	if (!p->is_sgdg)
		return p->size >= 512 && p->size <= SZ_4M ? p->size : 0;

	if (p->is_sgdg != 1 || a->pack > 1 || a->transpose > 1 ||
	    (unsigned int)a->ele_size > ELEMENT_SIZE_BIT16 ||
	    !a->m_size || !a->k_size || !a->mr_size || !a->kr_size ||
	    a->m_size > SZ_8M || a->k_size > SZ_8M ||
	    a->mr_size > SZ_8M || a->kr_size > SZ_8M)
		return 0;

	m = roundup(a->m_size, a->mr_size);
	k = roundup(a->k_size, a->kr_size);
	if (check_mul_overflow(m, k, &elements) || elements > SZ_8M)
		return 0;
	return DIV_ROUND_UP(elements << a->ele_size, 2);
}

static int aidma_submit(struct aidma_engine *e, struct aidma_list *list,
			unsigned int slot)
{
	struct aidma_req *req = &list->slots[slot];
	struct dma_transfer_param p;
	dma_addr_t src, dst;
	size_t len;
	int ret;

	/* Never re-read fields from the user-writable slot after validation. */
	memcpy(&p, &req->params, sizeof(p));
	barrier_data(&p);
	len = aidma_extent(&p);
	if (!len || len > SZ_4M)
		return -EINVAL;

	ret = aidma_resolve(list->mm, (unsigned long)p.src, len, VM_READ, &e->src, &src);
	if (ret)
		return ret;
	ret = aidma_resolve(list->mm, (unsigned long)p.dst, len, VM_WRITE, &e->dst, &dst);
	if (ret)
		goto put;
	if (src < dst + len && dst < src + len) {
		ret = -EINVAL;
		goto put;
	}

	WRITE_ONCE(req->status, DMA_REQ_PROCESS);
	ret = ai_dmac_start(e->dma, &p, dst, src);
	if (!ret) {
		kref_get(&list->ref);
		list->busy |= BIT(slot);
		e->owner = list;
		e->slot = slot;
		e->started = jiffies;
		e->warned = false;
		return 0;
	}
put:
	aidma_put_buffer(e->src);
	aidma_put_buffer(e->dst);
	e->src = NULL;
	e->dst = NULL;
	return ret;
}

static void aidma_complete(struct aidma_engine *e)
{
	struct aidma_list *list = e->owner;

	dma_rmb();
	list->busy &= ~BIT(e->slot);
	/* Publish DMA writes before userspace observes completion. */
	smp_store_release(&list->slots[e->slot].status, DMA_REQ_DONE);
	aidma_put_buffer(e->src);
	aidma_put_buffer(e->dst);
	e->src = NULL;
	e->dst = NULL;
	e->owner = NULL;
	kref_put(&list->ref, aidma_free_list);
}

static struct aidma_engine *aidma_idle(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(engines); i++)
		if (engines[i].dma && !engines[i].owner)
			return &engines[i];
	return NULL;
}

static void aidma_dispatch(struct work_struct *work);
static DECLARE_WORK(aidma_work, aidma_dispatch);

void aidma_kick(void)
{
	queue_work(system_highpri_wq, &aidma_work);
}

static void aidma_retry(struct work_struct *work)
{
	aidma_kick();
}

static DECLARE_DELAYED_WORK(retry, aidma_retry);
static DECLARE_DELAYED_WORK(watchdog, aidma_retry);

static void aidma_dispatch(struct work_struct *work)
{
	struct aidma_list *list;
	struct aidma_engine *e;
	unsigned int i, slot, first;

	guard(mutex)(&aidma_lock);
	for (i = 0; i < ARRAY_SIZE(engines); i++) {
		e = &engines[i];
		if (!e->owner)
			continue;
		if (ai_dmac_collect(e->dma, time_after(jiffies, e->started + HZ / 10))) {
			aidma_complete(e);
		} else if (!e->warned && time_after(jiffies, e->started + 2 * HZ)) {
			/* No proven stop/reset protocol. Never recycle live storage. */
			dev_err(e->dma->dev, "no EOT after 2 seconds, retaining buffers\n");
			e->warned = true;
		}
	}

	list_for_each_entry(list, &dma_req_list, node) {
		first = list->cursor;
		for (i = 0; i < AIDMA_MAX_REQ; i++) {
			slot = (first + i) % AIDMA_MAX_REQ;
			if (list->busy & BIT(slot))
				continue;
			/* Userspace publishes the parameters before SUBMIT. */
			if (smp_load_acquire(&list->slots[slot].status) != DMA_REQ_SUBMIT)
				continue;
			e = aidma_idle();
			if (!e)
				goto out;

			/* mmgrab retains identity, not a dead process's mappings.
			 * mmap() can take aidma_lock, so never block on mmap_lock.
			 */
			if (!mmget_not_zero(list->mm))
				break;
			if (!mmap_read_trylock(list->mm)) {
				mmput_async(list->mm);
				schedule_delayed_work(&retry, 1);
				break;
			}
			if (aidma_submit(e, list, slot)) {
				/* As for DONE, the slot may now be reused. */
				smp_store_release(&list->slots[slot].status, DMA_REQ_ERROR);
			}
			mmap_read_unlock(list->mm);
			mmput_async(list->mm);
			list->cursor = (slot + 1) % AIDMA_MAX_REQ;
			if (!aidma_idle()) {
				list_move_tail(&list->node, &dma_req_list);
				goto out;
			}
		}
	}
out:
	for (i = 0; i < ARRAY_SIZE(engines); i++)
		if (engines[i].owner) {
			schedule_delayed_work(&watchdog, HZ / 4);
			break;
		}
}

static void dma_msi_write(struct msi_desc *desc, struct msi_msg *msg)
{
	WRITE_ONCE(msi_addr, ((u64)msg->address_hi << 32) | msg->address_lo);
	WRITE_ONCE(msi_hwirq, msg->data);
}

static int dma_msi_mmap(struct file *file, struct vm_area_struct *vma)
{
	unsigned long addr = READ_ONCE(msi_addr);

	if (!addr || !PAGE_ALIGNED(addr) || vma->vm_pgoff || vma_pages(vma) != 1 ||
	    !(vma->vm_flags & VM_SHARED))
		return -EINVAL;

	vm_flags_set(vma, VM_DONTCOPY | VM_DONTEXPAND | VM_DONTDUMP);
	return io_remap_pfn_range(vma, vma->vm_start, addr >> PAGE_SHIFT,
				  PAGE_SIZE, pgprot_noncached(vma->vm_page_prot));
}

static long dma_msi_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	if (cmd != GET_MSI_HWIRQ)
		return -ENOTTY;
	return put_user(READ_ONCE(msi_hwirq), (unsigned int __user *)arg);
}

static const struct file_operations dma_msi_fops = {
	.owner		= THIS_MODULE,
	.mmap		= dma_msi_mmap,
	.unlocked_ioctl	= dma_msi_ioctl,
};

static irqreturn_t ai_dma_start_transfer(int irq, void *devid)
{
	aidma_kick();
	return IRQ_HANDLED;
}

static char *ai_dma_devnode(const struct device *dev, umode_t *mode)
{
	if (mode)
		*mode = 0666;
	return NULL;
}

static int ai_dmadev_probe(struct platform_device *pdev)
{
	struct device *dev;
	int dma_major, dma_req, msi_major;
	struct class *dma_class, *req_class, *msi_class;
	int msi_irq, ret = 0;

	static_assert(sizeof(struct aidma_req) == 128);
	static_assert(offsetof(struct aidma_req, status) == 80);
	static_assert(LIST_BYTES <= PAGE_SIZE);

	dev = &pdev->dev;
	if (!dev_get_msi_domain(dev)) {
		if (is_of_node(dev->fwnode))
			of_msi_configure(dev, to_of_node(dev->fwnode));
	}
	ret = platform_device_msi_init_and_alloc_irqs(dev, 1, dma_msi_write);
	if (ret) {
		return dev_err_probe(&pdev->dev, ret, "Failed to allocate 1 MSI\n");
	}
	msi_irq = msi_get_virq(&pdev->dev, 0);
	if (!msi_irq) {
		ret = -ENODEV;
		goto err_free_msi;
	}
	ret = request_irq(msi_irq, ai_dma_start_transfer,
			  IRQF_SHARED | IRQF_NOBALANCING, dev_name(dev), dev);
	if (ret) {
		dev_err(&pdev->dev, "failed to request msi irq\n");
		goto err_free_msi;
	}

	msi_major = register_chrdev(0, DMAMSI_NAME, &dma_msi_fops);
	if (msi_major < 0) {
		ret = msi_major;
		goto err_free_irq;
	}

	msi_class = class_create(DMAMSI_NAME);
	if (IS_ERR(msi_class)) {
		ret = PTR_ERR(msi_class);
		goto err_unregister_msi_chrdev;
	}

	msi_class->devnode = ai_dma_devnode;

	dev = device_create(msi_class, NULL, MKDEV(msi_major, 0), NULL, DMAMSI_NAME);
	if (IS_ERR(dev)) {
		ret = PTR_ERR(dev);
		goto err_destroy_msi_class;
	}

	dma_major = register_chrdev(0, DEVICE_NAME, &ai_dma_fops);
	if (dma_major < 0) {
		ret = dma_major;
		goto err_destroy_msi_device;
	}

	dma_class = class_create(DEVICE_NAME);
	if (IS_ERR(dma_class)) {
		ret = PTR_ERR(dma_class);
		goto err_unregister_dma_chrdev;
	}

	dma_class->devnode = ai_dma_devnode;

	dev = device_create(dma_class, NULL, MKDEV(dma_major, 0), NULL, DEVICE_NAME);
	if (IS_ERR(dev)) {
		ret = PTR_ERR(dev);
		goto err_destroy_dma_class;
	}

	dma_req = register_chrdev(0, REQLIST_NAME, &req_fops);
	if (dma_req < 0) {
		ret = dma_req;
		goto err_destroy_dma_device;
	}

	req_class = class_create(REQLIST_NAME);
	if (IS_ERR(req_class)) {
		ret = PTR_ERR(req_class);
		goto err_unregister_req_chrdev;
	}

	req_class->devnode = ai_dma_devnode;

	dev = device_create(req_class, NULL, MKDEV(dma_req, 0), NULL, REQLIST_NAME);
	if (IS_ERR(dev)) {
		ret = PTR_ERR(dev);
		goto err_destroy_req_class;
	}

	return 0;

err_destroy_req_class:
	class_destroy(req_class);
err_unregister_req_chrdev:
	unregister_chrdev(dma_req, REQLIST_NAME);
err_destroy_dma_device:
	device_destroy(dma_class, MKDEV(dma_major, 0));
err_destroy_dma_class:
	class_destroy(dma_class);
err_unregister_dma_chrdev:
	unregister_chrdev(dma_major, DEVICE_NAME);
err_destroy_msi_device:
	device_destroy(msi_class, MKDEV(msi_major, 0));
err_destroy_msi_class:
	class_destroy(msi_class);
err_unregister_msi_chrdev:
	unregister_chrdev(msi_major, DMAMSI_NAME);
err_free_irq:
	free_irq(msi_irq, &pdev->dev);
err_free_msi:
	platform_device_msi_free_irqs_all(&pdev->dev);

	return ret;
}

static const struct of_device_id ai_dmadev_of_match[] = {
	{ .compatible = "ai-dma-dev", },
	{},
};
MODULE_DEVICE_TABLE(of, ai_dmadev_of_match);

static struct platform_driver ai_dma_driver = {
	.driver		= {
		.name	= "ai_dma_dev",
		.suppress_bind_attrs = true,
		.of_match_table = ai_dmadev_of_match,
	},
	.probe		= ai_dmadev_probe,
};
module_platform_driver(ai_dma_driver);
