// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spacemit hdmac driver support
 *
 * Copyright (c) 2025 SPACEMIT, Co. Ltd.
 */

struct ai_dmac {
	struct ai_dmac_hw_desc *desc;
	dma_addr_t desc_addr;
	spinlock_t irq_lock;
	bool active;
	bool complete;
	struct device *dev;
	void __iomem *base;
	int irq;
	int id;

	struct clk *clk;
	struct reset_control *resets;

	unsigned int src_width;
	unsigned int dest_width;
	unsigned int max_length;
	unsigned int address_align_mask;
	unsigned int length_align_mask;
};

enum aipack_element {
	ELEMENT_SIZE_BIT4,
	ELEMENT_SIZE_BIT8,
	ELEMENT_SIZE_BIT16,
};

enum dma_req_status {
	DMA_REQ_FREE = 0,
	DMA_REQ_SUBMIT = 1,
	DMA_REQ_PROCESS = 2,
	DMA_REQ_DONE = 3,
	DMA_REQ_ERROR = 4,
};

struct aipack_param {
	size_t k_size;
	size_t m_size;
	size_t kr_size;
	size_t mr_size;
	u8 pack;
	u8 transpose;
	unsigned int pad_value;
	enum aipack_element ele_size;
};

struct dma_transfer_param {
	void *src;
	void *dst;
	pid_t pid;
	u8 is_sgdg;
	size_t size;
	struct aipack_param ai_param;
};

struct aidma_req {
	struct dma_transfer_param params;
	enum dma_req_status status;
} __attribute__((aligned(64)));

#define AXI_DMAC_NUM	8
#define AIDMA_MAX_REQ	32

int aidma_register(struct ai_dmac *dma);
void aidma_kick(void);
bool ai_dmac_collect(struct ai_dmac *dma, bool recover);
int ai_dmac_start(struct ai_dmac *dma, const struct dma_transfer_param *p,
		  dma_addr_t dst, dma_addr_t src);
