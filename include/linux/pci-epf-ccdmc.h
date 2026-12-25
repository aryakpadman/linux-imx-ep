/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * ccDMC PCIe endpoint DMA control block (BAR1)
 *
 * Shared by the endpoint function driver (pci-epf-ccdmc) and the host
 * driver. BAR0 is reserved for MMIO and BAR1 holds this control block.
 * All registers are 32-bit little endian.
 *
 * Transfers are always run by the endpoint eDMA. The host posts buffers
 * and polls for completion; no interrupt is used.
 *
 * One buffer is used per direction (rx and tx):
 *   rx_*  Host receives data. EP pushes data into the posted host buffer
 *         via an eDMA write from the EP staging memory.
 *   tx_*  Host transmits data. EP pulls data from the posted host buffer
 *         via an eDMA read into the EP staging memory.
 *
 * Host sequence to post a buffer (rx_* shown, tx_* is identical):
 *   1. Write rx_addr_lo/hi and rx_len, only while rx_state != POSTED.
 *   2. Write rx_post = 1 last (with memory barrier).
 *   3. Poll until rx_post == 0       (the EP accepted and holds the buffer).
 *   4. Poll until rx_state != POSTED (DONE or ERROR, details in rx_result).
 *
 * EP sequence:
 *   1. Detects rx_post == 1.
 *   2. Sets rx_state = POSTED and clears rx_post = 0.
 *   3. Performs the eDMA transfer when data is ready.
 *   4. Sets rx_xfer_len and rx_result, then writes rx_state = DONE (or ERROR).
 *
 * During endpoint initialization, the EP programs all BAR1 registers and
 * writes magic last (with memory barrier) to indicate the block is ready.
 *
 * Copyright 2026 IBM Corp.
 * Author: Arya K Padman <arya.padman@ibm.com>
 */
#ifndef _LINUX_PCI_EPF_CCDMC_H
#define _LINUX_PCI_EPF_CCDMC_H

#include <linux/bits.h>
#include <linux/sizes.h>
#include <linux/types.h>

#define CCDMC_DMA_BAR_DATA		0	/* shared data window (BAR0) */
#define CCDMC_DMA_BAR_CTRL		1	/* struct ccdmc_dma_regs (BAR1) */
#define CCDMC_DMA_CTRL_BAR_SIZE		SZ_64K	/* i.MX95 BAR1 is fixed 64 KiB */
#define CCDMC_DMA_MAX_MSG_SIZE		(256 * SZ_1K)	/* 256 KiB max message */

/* Magic: reads "CDMC" as a number, "CMDC" in LE memory */
#define CCDMC_DMA_MAGIC			0x43444d43
#define CCDMC_DMA_VERSION		3

/* caps */
#define CCDMC_DMA_CAP_EDMA		BIT(0)	/* EP has eDMA channels */
#define CCDMC_DMA_CAP_RX_BUF		BIT(1)	/* EP pushes into a posted rx buffer */
#define CCDMC_DMA_CAP_TX_BUF		BIT(2)	/* EP pulls from a posted tx buffer */

/* rx_state, tx_state: EP -> host */
#define CCDMC_DMA_BUF_EMPTY		0	/* no buffer posted */
#define CCDMC_DMA_BUF_POSTED		1	/* the EP holds the buffer */
#define CCDMC_DMA_BUF_DONE		2	/* the EP used the buffer */
#define CCDMC_DMA_BUF_ERROR		3	/* the EP failed, see result */

struct ccdmc_dma_regs {
	/* Header */
	__le32 magic;		/* EP, written last when the block is ready */
	__le32 version;		/* EP */
	__le32 caps;		/* EP */
	__le32 max_msg;		/* EP, maximum message size in bytes */

	/* rx buffer: host receives, EP pushes (eDMA write) */
	__le32 rx_addr_lo;	/* host, PCI bus address (an IOVA with an IOMMU) */
	__le32 rx_addr_hi;	/* host */
	__le32 rx_len;		/* host, size of the posted buffer in bytes */
	__le32 rx_post;		/* host, written last, cleared by the EP */
	__le32 rx_state;	/* EP, CCDMC_DMA_BUF_* */
	__le32 rx_xfer_len;	/* EP, bytes pushed */
	__le32 rx_result;	/* EP, 0 or a positive errno */

	/* tx buffer: host transmits, EP pulls (eDMA read) */
	__le32 tx_addr_lo;	/* host, PCI bus address (an IOVA with an IOMMU) */
	__le32 tx_addr_hi;	/* host */
	__le32 tx_len;		/* host, size of the posted buffer in bytes */
	__le32 tx_post;		/* host, written last, cleared by the EP */
	__le32 tx_state;	/* EP, CCDMC_DMA_BUF_* */
	__le32 tx_xfer_len;	/* EP, bytes pulled */
	__le32 tx_result;	/* EP, 0 or a positive errno */
};

#endif /* _LINUX_PCI_EPF_CCDMC_H */
