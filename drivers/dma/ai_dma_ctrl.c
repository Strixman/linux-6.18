// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spacemit hdma controller driver support
 *
 * Copyright (c) 2025 SPACEMIT, Co. Ltd.
 */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/reset.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_dma.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/adi-axi-common.h>

#include "ai_dma.h"

#define AXI_DMAC_REG_INTERFACE_DESC	0x10
#define AXI_DMAC_DMA_SRC_TYPE_MSK	GENMASK(13, 12)
#define AXI_DMAC_DMA_SRC_TYPE_GET(x)	FIELD_GET(AXI_DMAC_DMA_SRC_TYPE_MSK, x)
#define AXI_DMAC_DMA_SRC_WIDTH_MSK	GENMASK(11, 8)
#define AXI_DMAC_DMA_SRC_WIDTH_GET(x)	FIELD_GET(AXI_DMAC_DMA_SRC_WIDTH_MSK, x)
#define AXI_DMAC_DMA_DST_TYPE_MSK	GENMASK(5, 4)
#define AXI_DMAC_DMA_DST_TYPE_GET(x)	FIELD_GET(AXI_DMAC_DMA_DST_TYPE_MSK, x)
#define AXI_DMAC_DMA_DST_WIDTH_MSK	GENMASK(3, 0)
#define AXI_DMAC_DMA_DST_WIDTH_GET(x)	FIELD_GET(AXI_DMAC_DMA_DST_WIDTH_MSK, x)
#define AXI_DMAC_REG_COHERENCY_DESC	0x14
#define AXI_DMAC_DST_COHERENT_MSK	BIT(0)
#define AXI_DMAC_DST_COHERENT_GET(x)	FIELD_GET(AXI_DMAC_DST_COHERENT_MSK, x)

#define AXI_DMAC_REG_IRQ_MASK		0x80
#define AXI_DMAC_REG_IRQ_PENDING	0x84
#define AXI_DMAC_REG_IRQ_SOURCE		0x88

#define AXI_DMAC_REG_CTRL		0x400
#define AXI_DMAC_REG_TRANSFER_ID	0x404
#define AXI_DMAC_REG_START_TRANSFER	0x408
#define AXI_DMAC_REG_FLAGS		0x40c
#define AXI_DMAC_REG_DEST_ADDRESS	0x410
#define AXI_DMAC_REG_SRC_ADDRESS	0x414
#define AXI_DMAC_REG_X_LENGTH		0x418
#define AXI_DMAC_REG_Y_LENGTH		0x41c
#define AXI_DMAC_REG_DEST_STRIDE	0x420
#define AXI_DMAC_REG_SRC_STRIDE		0x424
#define AXI_DMAC_REG_TRANSFER_DONE	0x428
#define AXI_DMAC_REG_ACTIVE_TRANSFER_ID 0x42c
#define AXI_DMAC_REG_STATUS		0x430
#define AXI_DMAC_REG_CURRENT_SRC_ADDR	0x434
#define AXI_DMAC_REG_CURRENT_DEST_ADDR	0x438
#define AXI_DMAC_REG_PARTIAL_XFER_LEN	0x44c
#define AXI_DMAC_REG_PARTIAL_XFER_ID	0x450
#define AXI_DMAC_REG_CURRENT_SG_ID	0x454
#define AXI_DMAC_REG_SG_ADDRESS		0x47c
#define AXI_DMAC_REG_DEST_ADDRESS_HIGH	0x490
#define AXI_DMAC_REG_SRC_ADDRESS_HIGH	0x494
#define AXI_DMAC_REG_CUR_DEST_ADDR_HIGH	0x498
#define AXI_DMAC_REG_CUR_SRC_ADDR_HIGH	0x498
#define AXI_DMAC_REG_SG_ADDRESS_HIGH	0x4bc
#define AXI_DMAC_REG_SGDG_CFG		0x600
#define AXI_DMAC_REG_PAD_VALUE		0x604
#define AXI_DMAC_REG_SGDG_M_SIZE	0x608
#define AXI_DMAC_REG_SGDG_K_SIZE	0x60c
#define AXI_DMAC_REG_SGDG_MR_SIZE	0x610
#define AXI_DMAC_REG_SGDG_KR_SIZE	0x614
#define AXI_DMAC_REG_SGDG_MP_SIZE	0x618
#define AXI_DMAC_REG_SGDG_KP_SIZE	0x61c
#define AXI_DMAC_REG_SGDG_MB_SIZE	0x624

#define AXI_DMAC_REG_SGDG_MODE		BIT(0)
#define AXI_DMAC_REG_PACK_MODE		BIT(1)
#define AXI_DMAC_REG_TRANSPOSE		BIT(2)
#define AXI_DMAC_REG_PAD_MODE		(BIT(3) | BIT(8))
#define AXI_DMAC_REG_ELE_SIZE_OFFSET	4

#define AXI_DMAC_CTRL_ENABLE		BIT(0)
#define AXI_DMAC_CTRL_PAUSE		BIT(1)
#define AXI_DMAC_CTRL_ENABLE_SG		BIT(2)

#define AXI_DMAC_IRQ_SOT		BIT(0)
#define AXI_DMAC_IRQ_EOT		BIT(1)

#define AXI_DMAC_FLAG_CYCLIC		BIT(0)
#define AXI_DMAC_FLAG_LAST		BIT(1)
#define AXI_DMAC_FLAG_PARTIAL_REPORT	BIT(2)

#define AXI_DMAC_FLAG_PARTIAL_XFER_DONE BIT(31)

/* The maximum ID allocated by the hardware is 31 */
#define AXI_DMAC_SG_UNUSED 32U

/* Flags for axi_dmac_hw_desc.flags */
#define AXI_DMAC_HW_FLAG_LAST		BIT(0)
#define AXI_DMAC_HW_FLAG_IRQ		BIT(1)

/* Two interleaved 256-byte lanes and an optional final partial row. */
#define AI_DMAC_SG_COUNT	3

struct ai_dmac_hw_desc {
	u32 flags;
	u32 id;
	u64 dest_addr;
	u64 src_addr;
	u64 next_sg_addr;
	u32 y_len;
	u32 x_len;
	u32 src_stride;
	u32 dst_stride;
	u64 __pad[2];
};

static void ai_dmac_write(struct ai_dmac *ai_dmac, unsigned int reg, unsigned int val)
{
	writel(val, ai_dmac->base + reg);
}

static int ai_dmac_read(struct ai_dmac *ai_dmac, unsigned int reg)
{
	return readl(ai_dmac->base + reg);
}

static void ai_dmac_copy(struct ai_dmac *c, dma_addr_t dst,
			 dma_addr_t src, size_t len)
{
	struct ai_dmac_hw_desc *hw = c->desc;
	unsigned int rows = len / 512, tail = len % 512;
	unsigned int count = tail ? 3 : 2;
	unsigned int i;

	memset(hw, 0, AI_DMAC_SG_COUNT * sizeof(*hw));
	for (i = 0; i < count; i++) {
		hw[i].id = AXI_DMAC_SG_UNUSED;
		if (i + 1 < count)
			hw[i].next_sg_addr = c->desc_addr + (i + 1) * sizeof(*hw);
	}

	for (i = 0; i < 2; i++) {
		/* Preserve the vendor's alternating lane order. */
		unsigned int off = (i == (c->id & 1)) ? 256 : 0;

		hw[i].x_len = 255;
		hw[i].y_len = rows - 1;
		hw[i].src_stride = 512;
		hw[i].dst_stride = 512;
		hw[i].src_addr = src + off;
		hw[i].dest_addr = dst + off;
	}

	if (tail) {
		hw[2].x_len = tail - 1;
		hw[2].src_addr = src + len - tail;
		hw[2].dest_addr = dst + len - tail;
	}

	hw[count - 1].flags = AXI_DMAC_HW_FLAG_LAST | AXI_DMAC_HW_FLAG_IRQ;
	hw[0].id = ai_dmac_read(c, AXI_DMAC_REG_TRANSFER_ID);
	dma_wmb();
	ai_dmac_write(c, AXI_DMAC_REG_SGDG_CFG, 0);
	ai_dmac_write(c, AXI_DMAC_REG_CTRL, AXI_DMAC_CTRL_ENABLE | AXI_DMAC_CTRL_ENABLE_SG);
	ai_dmac_write(c, AXI_DMAC_REG_SG_ADDRESS, lower_32_bits(c->desc_addr));
	ai_dmac_write(c, AXI_DMAC_REG_SG_ADDRESS_HIGH, upper_32_bits(c->desc_addr));
	ai_dmac_write(c, AXI_DMAC_REG_FLAGS, 0);
}

static void ai_dmac_pack(struct ai_dmac *c, const struct aipack_param *param,
			 dma_addr_t dma_dst, dma_addr_t dma_src)
{
	u32 kp, mp;
	u32 reg = AXI_DMAC_REG_SGDG_MODE;

	kp = (param->k_size % param->kr_size) ? (param->kr_size - (param->k_size % param->kr_size)) : 0;
	mp = (param->m_size % param->mr_size) ? (param->mr_size - (param->m_size % param->mr_size)) : 0;

	ai_dmac_write(c, AXI_DMAC_REG_SRC_ADDRESS, dma_src & 0xffffffff);
	ai_dmac_write(c, AXI_DMAC_REG_DEST_ADDRESS, dma_dst & 0xffffffff);
	ai_dmac_write(c, AXI_DMAC_REG_SRC_ADDRESS_HIGH, dma_src >> 32);
	ai_dmac_write(c, AXI_DMAC_REG_DEST_ADDRESS_HIGH, dma_dst >> 32);
	if (param->pack == false)
		reg |= AXI_DMAC_REG_PACK_MODE;
	if (param->transpose == true)
		reg |= AXI_DMAC_REG_TRANSPOSE;
	if (kp || mp)
		reg |= AXI_DMAC_REG_PAD_MODE;
	reg |= param->ele_size << AXI_DMAC_REG_ELE_SIZE_OFFSET;
	ai_dmac_write(c, AXI_DMAC_REG_SGDG_CFG, reg);
	ai_dmac_write(c, AXI_DMAC_REG_CTRL, AXI_DMAC_CTRL_ENABLE | AXI_DMAC_CTRL_ENABLE_SG);

	ai_dmac_write(c, AXI_DMAC_REG_PAD_VALUE, param->pad_value);
	ai_dmac_write(c, AXI_DMAC_REG_SGDG_M_SIZE, param->m_size);
	ai_dmac_write(c, AXI_DMAC_REG_SGDG_K_SIZE, param->k_size);
	ai_dmac_write(c, AXI_DMAC_REG_SGDG_MR_SIZE, param->mr_size);
	ai_dmac_write(c, AXI_DMAC_REG_SGDG_KR_SIZE, param->kr_size);
	ai_dmac_write(c, AXI_DMAC_REG_SGDG_MP_SIZE, mp);
	ai_dmac_write(c, AXI_DMAC_REG_SGDG_KP_SIZE, kp);
	if ((param->pack == false) && (mp == 0))
		ai_dmac_write(c, AXI_DMAC_REG_SGDG_MB_SIZE, param->m_size / param->mr_size);
	else if ((param->pack == false) && (mp != 0))
		ai_dmac_write(c, AXI_DMAC_REG_SGDG_MB_SIZE, (param->m_size / param->mr_size) + 1);

	ai_dmac_write(c, AXI_DMAC_REG_FLAGS, 0);
	ai_dmac_write(c, AXI_DMAC_REG_SRC_STRIDE, 0);
	ai_dmac_write(c, AXI_DMAC_REG_DEST_STRIDE, 0);
	ai_dmac_write(c, AXI_DMAC_REG_X_LENGTH, 0);
	ai_dmac_write(c, AXI_DMAC_REG_Y_LENGTH, 0);
}

/* The service serializes descriptor ownership until collect sees EOT. */
int ai_dmac_start(struct ai_dmac *dma, const struct dma_transfer_param *p,
		  dma_addr_t dst, dma_addr_t src)
{
	unsigned long flags;

	if ((src | dst) & dma->address_align_mask)
		return -EINVAL;
	if (p->is_sgdg) {
		ai_dmac_pack(dma, &p->ai_param, dst, src);
	} else {
		if (p->size < 512 || (p->size & dma->length_align_mask))
			return -EINVAL;
		ai_dmac_copy(dma, dst, src, p->size);
	}

	spin_lock_irqsave(&dma->irq_lock, flags);
	ai_dmac_write(dma, AXI_DMAC_REG_IRQ_PENDING,
		      AXI_DMAC_IRQ_SOT | AXI_DMAC_IRQ_EOT);
	dma->active = true;
	ai_dmac_write(dma, AXI_DMAC_REG_START_TRANSFER, 1);
	spin_unlock_irqrestore(&dma->irq_lock, flags);
	return 0;
}

/* Also used by the watchdog if a completion interrupt was missed. */
static bool ai_dmac_ack(struct ai_dmac *dma)
{
	unsigned int pending = ai_dmac_read(dma, AXI_DMAC_REG_IRQ_PENDING);

	if (!pending)
		return false;

	ai_dmac_write(dma, AXI_DMAC_REG_IRQ_PENDING, pending);
	/* Flush the acknowledgment before returning from a level IRQ. */
	ai_dmac_read(dma, AXI_DMAC_REG_IRQ_PENDING);
	if ((pending & AXI_DMAC_IRQ_EOT) && dma->active) {
		dma->complete = true;
		dma->active = false;
	}
	return true;
}

bool ai_dmac_collect(struct ai_dmac *dma, bool recover)
{
	unsigned long flags;
	bool complete;

	spin_lock_irqsave(&dma->irq_lock, flags);
	/* Let the IRQ handler acknowledge normal completions. Early polling
	 * consumes the pending bit before the interrupt reaches the CPU.
	 */
	if (recover && dma->active)
		ai_dmac_ack(dma);
	complete = dma->complete;
	dma->complete = false;
	spin_unlock_irqrestore(&dma->irq_lock, flags);
	return complete;
}

static irqreturn_t axi_dmac_start_next_handler(int irq, void *devid)
{
	struct ai_dmac *dma = devid;
	unsigned long flags;
	bool pending, complete;

	spin_lock_irqsave(&dma->irq_lock, flags);
	pending = ai_dmac_ack(dma);
	complete = dma->complete;
	spin_unlock_irqrestore(&dma->irq_lock, flags);
	if (complete)
		aidma_kick();
	return IRQ_RETVAL(pending);
}

static int axi_dmac_get_config(struct device *dev, struct ai_dmac *dma)
{
	unsigned int val, reg;

	reg = ai_dmac_read(dma, AXI_DMAC_REG_INTERFACE_DESC);
	if (reg == 0) {
		dev_err(dev, "DMA interface register reads zero\n");
		return -EFAULT;
	}

	val = AXI_DMAC_DMA_SRC_WIDTH_GET(reg);
	if (val == 0) {
		dev_err(dev, "Source bus width is zero\n");
		return -EINVAL;
	}
	dma->src_width = 1 << val;

	val = AXI_DMAC_DMA_DST_WIDTH_GET(reg);
	if (val == 0) {
		dev_err(dev, "Destination bus width is zero\n");
		return -EINVAL;
	}
	dma->dest_width = 1 << val;
	dma->address_align_mask = max(dma->src_width, dma->dest_width) - 1;

	ai_dmac_write(dma, AXI_DMAC_REG_X_LENGTH, 0xffffffff);
	dma->max_length = ai_dmac_read(dma, AXI_DMAC_REG_X_LENGTH);
	if (dma->max_length != UINT_MAX)
		dma->max_length++;

	ai_dmac_write(dma, AXI_DMAC_REG_X_LENGTH, 0x00);
	dma->length_align_mask =
		ai_dmac_read(dma, AXI_DMAC_REG_X_LENGTH);

	return 0;
}

static void ai_dmac_assert_reset(void *data)
{
	reset_control_assert(data);
}

static int ai_dmac_probe(struct platform_device *pdev)
{
	struct ai_dmac *dma_dev;
	u32 irq_mask = 0;
	int ret;

	dma_dev = devm_kzalloc(&pdev->dev, sizeof(struct ai_dmac), GFP_KERNEL);
	if (!dma_dev)
		return -ENOMEM;

	dma_dev->irq = platform_get_irq(pdev, 0);
	if (dma_dev->irq < 0)
		return dma_dev->irq;

	dma_dev->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dma_dev->base))
		return PTR_ERR(dma_dev->base);

	dma_dev->clk = devm_clk_get_enabled(&pdev->dev, NULL);
	if (IS_ERR(dma_dev->clk))
		return PTR_ERR(dma_dev->clk);

	dma_dev->resets = devm_reset_control_array_get_optional_shared(&pdev->dev);
	if (IS_ERR(dma_dev->resets))
		return PTR_ERR(dma_dev->resets);
	ret = reset_control_deassert(dma_dev->resets);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(&pdev->dev, ai_dmac_assert_reset, dma_dev->resets);
	if (ret)
		return ret;

	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(38));
	if (ret)
		return ret;

	dma_dev->dev = &pdev->dev;
	ret = axi_dmac_get_config(&pdev->dev, dma_dev);
	if (ret < 0)
		return ret;

	static_assert(sizeof(struct ai_dmac_hw_desc) == 64);
	dma_dev->desc = dmam_alloc_coherent(&pdev->dev,
					    AI_DMAC_SG_COUNT * sizeof(*dma_dev->desc),
					    &dma_dev->desc_addr, GFP_KERNEL);
	if (!dma_dev->desc)
		return -ENOMEM;
	spin_lock_init(&dma_dev->irq_lock);

	irq_mask |= AXI_DMAC_IRQ_SOT;
	ai_dmac_write(dma_dev, AXI_DMAC_REG_IRQ_MASK, irq_mask);

	ret = devm_request_irq(&pdev->dev, dma_dev->irq, axi_dmac_start_next_handler,
				IRQF_SHARED, dev_name(&pdev->dev), dma_dev);
	if (ret)
		return ret;

	return aidma_register(dma_dev);
}

static const struct of_device_id ai_dmac_of_match_table[] = {
	{ .compatible = "spacemit-ai-dmac" },
	{ },
};
MODULE_DEVICE_TABLE(of, ai_dmac_of_match_table);

static struct platform_driver ai_dmac_driver = {
	.driver = {
		.name = "ai-dmac",
		.suppress_bind_attrs = true,
		.of_match_table = ai_dmac_of_match_table,
	},
	.probe = ai_dmac_probe,
};
module_platform_driver(ai_dmac_driver);
