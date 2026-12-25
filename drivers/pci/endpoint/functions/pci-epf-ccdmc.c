// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * PCI Endpoint Function driver for ccDMC (NXP i.MX95)
 *
 * Copyright 2026 IBM Corp.
 * Author: Arya K Padman <arya.padman@ibm.com>
 */

#include <linux/completion.h>
#include <linux/dmaengine.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/pci-epc.h>
#include <linux/pci-epf.h>
#include <linux/pci-epf-ccdmc.h>
#include <linux/pci_regs.h>
#include <linux/sizes.h>

/* Fallback BAR0 size if not present in DTS */
#define PCIE_DEVICE_DEFAULT_BAR0_SIZE	SZ_1M

#define CCDMC_DMA_TIMEOUT_MS		5000

#define ccdmc_reg_read(r)		le32_to_cpu(READ_ONCE(r))
#define ccdmc_reg_write(r, v)		WRITE_ONCE(r, cpu_to_le32(v))

struct pci_epf_ccdmc_dev {
	struct pci_epf			*epf;
	void				*bar0_virt;
	dma_addr_t			bar0_phys;
	size_t				bar0_size;
	void				*bar1_virt;	/* struct ccdmc_dma_regs */
	const struct pci_epc_features	*epc_features;
	bool				pool_attached;

	/* Staging DRAM (pcie_ep_dma_memory, 16 MiB) */
	void				*staging_virt;
	phys_addr_t			staging_phys;
	size_t				staging_size;

	/* eDMA engine */
	struct dma_chan			*dma_chan_tx;	/* EP -> host (write) */
	struct dma_chan			*dma_chan_rx;	/* host -> EP (read) */
	struct dma_chan			*transfer_chan;
	dma_cookie_t			transfer_cookie;
	enum dma_status			transfer_status;
	struct completion		transfer_complete;
	bool				dma_supported;
};

static struct pci_epf_header default_header = {
	.vendorid	= 0x1957, /* Freescale/NXP */
	.deviceid	= 0x0808, /* PCI_DEVICE_ID_IMX8 */
	.revid		= 0x01,
	.progif_code	= 0x00,
	.subclass_code	= 0x00,
	.baseclass_code	= PCI_CLASS_OTHERS,
	.subsys_vendor_id = 0x1014,
	.subsys_id	= 0x0001,
	.interrupt_pin	= PCI_INTERRUPT_INTA,
};

static int pci_epf_ccdmc_get_dts_memory(struct pci_epf *epf, size_t *size)
{
	struct device_node *np = NULL;
	struct pci_epc *epc = epf->epc;
	struct device *dev = &epf->dev;
	u64 dts_size;

	*size = PCIE_DEVICE_DEFAULT_BAR0_SIZE;

	/* Look up 'memory-region' phandle from parent PCIe EP controller node */
	if (epc && epc->dev.parent && epc->dev.parent->of_node)
		np = of_parse_phandle(epc->dev.parent->of_node, "memory-region", 0);

	/* Find reserved-memory node directly by name from DTS file */
	if (!np)
		np = of_find_node_by_name(NULL, "pcie_ep_memory");

	if (!np) {
		dev_warn(dev, "No DTS reserved-memory found; using default BAR0 size: 0x%zx\n",
			 *size);
		return 0;
	}

	if (of_property_read_u64(np, "size", &dts_size) == 0 && dts_size > 0) {
		*size = (size_t)dts_size;
		dev_info(dev, "DTS reserved-memory '%pOFn': size=0x%zx (%zu KiB)\n",
			 np, *size, *size / SZ_1K);
	} else {
		dev_warn(dev, "DTS reserved-memory '%pOFn' missing 'size' property; using default: 0x%zx\n",
			 np, *size);
	}

	of_node_put(np);
	return 0;
}

static int pci_epf_ccdmc_get_dts_staging_memory(struct pci_epf *epf,
						phys_addr_t *phys,
						void **virt,
						size_t *size)
{
	struct device_node *np = NULL;
	struct pci_epc *epc = epf->epc;
	struct device *dev = &epf->dev;
	struct reserved_mem *rmem;

	/* Look up second 'memory-region' entry (pcie_ep_dma_memory) */
	if (epc && epc->dev.parent && epc->dev.parent->of_node)
		np = of_parse_phandle(epc->dev.parent->of_node, "memory-region", 1);

	if (!np)
		np = of_find_node_by_name(NULL, "pcie_ep_dma_memory");

	if (!np) {
		dev_err(dev, "No DTS pcie_ep_dma_memory node found\n");
		return -ENODEV;
	}

	rmem = of_reserved_mem_lookup(np);
	of_node_put(np);
	if (!rmem) {
		dev_err(dev, "Failed to look up reserved memory for pcie_ep_dma_memory\n");
		return -ENODEV;
	}

	*phys = rmem->base;
	*size = rmem->size;
	*virt = memremap(rmem->base, rmem->size, MEMREMAP_WC);
	if (!*virt) {
		dev_err(dev, "Failed to memremap staging memory at %pad (size 0x%zx)\n",
			phys, *size);
		return -ENOMEM;
	}

	dev_info(dev, "Staging memory: phys=%pad, virt=%p, size=0x%zx (%zu MiB)\n",
		 phys, *virt, *size, *size / SZ_1M);
	return 0;
}

static void pci_epf_ccdmc_dma_callback(void *param)
{
	struct pci_epf_ccdmc_dev *priv = param;
	struct dma_tx_state state;

	priv->transfer_status = dmaengine_tx_status(priv->transfer_chan,
						    priv->transfer_cookie, &state);
	if (priv->transfer_status == DMA_COMPLETE ||
	    priv->transfer_status == DMA_ERROR)
		complete(&priv->transfer_complete);
}

/*
 * Move @len bytes between local buffer @dma_local and remote (host)
 * outbound window address @dma_remote with one private dw-edma slave channel.
 */
static int pci_epf_ccdmc_dma_transfer(struct pci_epf_ccdmc_dev *priv,
				      dma_addr_t dma_local, size_t len,
				      dma_addr_t dma_remote,
				      enum dma_transfer_direction dir)
{
	struct dma_chan *chan = (dir == DMA_MEM_TO_DEV) ?
				 priv->dma_chan_tx : priv->dma_chan_rx;
	struct dma_async_tx_descriptor *tx;
	struct dma_slave_config sconf = {};
	struct device *dev = &priv->epf->dev;
	int ret = 0;

	if (IS_ERR_OR_NULL(chan)) {
		dev_err(dev, "Invalid DMA channel\n");
		return -EINVAL;
	}

	sconf.direction = dir;
	if (dir == DMA_MEM_TO_DEV)
		sconf.dst_addr = dma_remote;
	else
		sconf.src_addr = dma_remote;

	if (dmaengine_slave_config(chan, &sconf)) {
		dev_err(dev, "DMA slave config fail\n");
		return -EIO;
	}

	tx = dmaengine_prep_slave_single(chan, dma_local, len, dir,
					 DMA_CTRL_ACK | DMA_PREP_INTERRUPT);
	if (!tx) {
		dev_err(dev, "Failed to prepare DMA slave transfer\n");
		return -EIO;
	}

	reinit_completion(&priv->transfer_complete);
	priv->transfer_chan = chan;
	tx->callback = pci_epf_ccdmc_dma_callback;
	tx->callback_param = priv;
	priv->transfer_cookie = dmaengine_submit(tx);

	ret = dma_submit_error(priv->transfer_cookie);
	if (ret) {
		dev_err(dev, "Failed to do DMA tx_submit %d\n", ret);
		goto terminate;
	}

	dma_async_issue_pending(chan);
	if (!wait_for_completion_timeout(&priv->transfer_complete,
					 msecs_to_jiffies(CCDMC_DMA_TIMEOUT_MS))) {
		dev_err(dev, "DMA transfer timed out\n");
		ret = -ETIMEDOUT;
	} else if (priv->transfer_status == DMA_ERROR) {
		dev_err(dev, "DMA transfer failed\n");
		ret = -EIO;
	}

terminate:
	dmaengine_terminate_sync(chan);
	return ret;
}

struct pci_epf_ccdmc_dma_filter {
	struct device	*dev;
	u32		dma_mask;
};

static bool pci_epf_ccdmc_dma_filter_fn(struct dma_chan *chan, void *node)
{
	struct pci_epf_ccdmc_dma_filter *filter = node;
	struct dma_slave_caps caps;

	memset(&caps, 0, sizeof(caps));
	dma_get_slave_caps(chan, &caps);

	return chan->device->dev == filter->dev &&
	       (filter->dma_mask & caps.directions);
}

/* Request one private eDMA channel per direction from the EPC's dw-edma. */
static int pci_epf_ccdmc_init_dma_chan(struct pci_epf_ccdmc_dev *priv)
{
	struct pci_epf *epf = priv->epf;
	struct pci_epf_ccdmc_dma_filter filter;
	dma_cap_mask_t mask;

	filter.dev = epf->epc->dev.parent;

	dma_cap_zero(mask);
	dma_cap_set(DMA_SLAVE, mask);

	/* eDMA read channel: host -> EP (pull) */
	filter.dma_mask = BIT(DMA_DEV_TO_MEM);
	priv->dma_chan_rx = dma_request_channel(mask, pci_epf_ccdmc_dma_filter_fn,
						&filter);
	if (!priv->dma_chan_rx) {
		dev_warn(&epf->dev, "Failed to get eDMA rx channel\n");
		return -ENODEV;
	}

	/* eDMA write channel: EP -> host (push) */
	filter.dma_mask = BIT(DMA_MEM_TO_DEV);
	priv->dma_chan_tx = dma_request_channel(mask, pci_epf_ccdmc_dma_filter_fn,
						&filter);
	if (!priv->dma_chan_tx) {
		dev_warn(&epf->dev, "Failed to get eDMA tx channel\n");
		dma_release_channel(priv->dma_chan_rx);
		priv->dma_chan_rx = NULL;
		return -ENODEV;
	}

	priv->dma_supported = true;
	dev_info(&epf->dev, "eDMA channels initialized (rx=%p, tx=%p)\n",
		 priv->dma_chan_rx, priv->dma_chan_tx);
	return 0;
}

static void pci_epf_ccdmc_clean_dma_chan(struct pci_epf_ccdmc_dev *priv)
{
	if (priv->dma_chan_tx) {
		dma_release_channel(priv->dma_chan_tx);
		priv->dma_chan_tx = NULL;
	}
	if (priv->dma_chan_rx) {
		dma_release_channel(priv->dma_chan_rx);
		priv->dma_chan_rx = NULL;
	}
	priv->dma_supported = false;
}

/*
 * Run eDMA between host PCI bus address @host_addr and local staging DRAM
 * @local. The host address goes through outbound iATU window chunk by chunk.
 */
static int pci_epf_ccdmc_dma_xfer(struct pci_epf_ccdmc_dev *priv, u64 host_addr,
				  dma_addr_t local, size_t len,
				  enum dma_transfer_direction dir)
{
	struct pci_epf *epf = priv->epf;
	struct pci_epc *epc = epf->epc;
	struct pci_epc_map map;
	size_t chunk;
	int ret;

	if (!priv->dma_supported)
		return -EOPNOTSUPP;

	while (len) {
		ret = pci_epc_mem_map(epc, epf->func_no, epf->vfunc_no,
				      host_addr, len, &map);
		if (ret) {
			dev_err(&epf->dev, "Failed to map host address %llx\n",
				host_addr);
			return ret;
		}

		chunk = map.pci_size;
		ret = pci_epf_ccdmc_dma_transfer(priv, local, chunk, host_addr, dir);
		pci_epc_mem_unmap(epc, epf->func_no, epf->vfunc_no, &map);
		if (ret)
			return ret;

		len -= chunk;
		host_addr += chunk;
		local += chunk;
	}

	return 0;
}

static int pci_epf_ccdmc_epc_init(struct pci_epf *epf)
{
	struct pci_epf_ccdmc_dev *priv = epf_get_drvdata(epf);
	struct ccdmc_dma_regs *regs = priv->bar1_virt;
	struct pci_epc *epc = epf->epc;
	struct device *dev = &epf->dev;
	u32 caps = 0;
	int ret;

	ret = pci_epc_write_header(epc, epf->func_no, epf->vfunc_no, epf->header);
	if (ret) {
		dev_err(dev, "Failed to write PCIe configuration header: %d\n", ret);
		return ret;
	}

	ret = pci_epc_set_bar(epc, epf->func_no, epf->vfunc_no, &epf->bar[BAR_0]);
	if (ret) {
		dev_err(dev, "Failed to set BAR0 configuration: %d\n", ret);
		return ret;
	}

	ret = pci_epc_set_bar(epc, epf->func_no, epf->vfunc_no, &epf->bar[BAR_1]);
	if (ret) {
		dev_err(dev, "Failed to set BAR1 configuration: %d\n", ret);
		pci_epc_clear_bar(epc, epf->func_no, epf->vfunc_no, &epf->bar[BAR_0]);
		return ret;
	}

	/* Initialize BAR1 control block */
	if (regs) {
		memset(regs, 0, sizeof(*regs));
		if (priv->dma_supported)
			caps |= CCDMC_DMA_CAP_EDMA | CCDMC_DMA_CAP_RX_BUF | CCDMC_DMA_CAP_TX_BUF;

		ccdmc_reg_write(regs->version, CCDMC_DMA_VERSION);
		ccdmc_reg_write(regs->caps, caps);
		ccdmc_reg_write(regs->max_msg, CCDMC_DMA_MAX_MSG_SIZE);

		/* Magic is written last with a write barrier */
		smp_wmb();
		ccdmc_reg_write(regs->magic, CCDMC_DMA_MAGIC);
	}

	dev_info(dev, "PCIe BAR0 mapped to phys %pad (size 0x%zx)\n",
		 &priv->bar0_phys, priv->bar0_size);
	dev_info(dev, "PCIe BAR1 DMA control block ready (eDMA %s)\n",
		 priv->dma_supported ? "available" : "unavailable");
	return 0;
}

static void pci_epf_ccdmc_epc_deinit(struct pci_epf *epf)
{
	struct pci_epf_ccdmc_dev *priv = epf_get_drvdata(epf);
	struct ccdmc_dma_regs *regs = priv->bar1_virt;
	struct pci_epc *epc = epf->epc;

	if (regs)
		ccdmc_reg_write(regs->magic, 0);

	pci_epc_clear_bar(epc, epf->func_no, epf->vfunc_no, &epf->bar[BAR_1]);
	pci_epc_clear_bar(epc, epf->func_no, epf->vfunc_no, &epf->bar[BAR_0]);
	dev_info(&epf->dev, "PCIe BAR0/BAR1 mappings cleared\n");
}

static const struct pci_epc_event_ops pci_epf_ccdmc_event_ops = {
	.epc_init	= pci_epf_ccdmc_epc_init,
	.epc_deinit	= pci_epf_ccdmc_epc_deinit,
};

static int pci_epf_ccdmc_bind(struct pci_epf *epf)
{
	struct pci_epf_ccdmc_dev *priv = epf_get_drvdata(epf);
	const struct pci_epc_features *epc_features;
	struct pci_epc *epc = epf->epc;
	struct device *dev = &epf->dev;
	size_t bar_size = 0;
	void *base;
	int ret;

	if (WARN_ON_ONCE(!epc))
		return -EINVAL;

	epc_features = pci_epc_get_features(epc, epf->func_no, epf->vfunc_no);
	if (!epc_features) {
		dev_err(dev, "EPC features not implemented\n");
		return -EOPNOTSUPP;
	}
	priv->epc_features = epc_features;

	/* Query memory size from ccDMC Device Tree */
	ret = pci_epf_ccdmc_get_dts_memory(epf, &bar_size);
	if (ret || bar_size == 0)
		bar_size = PCIE_DEVICE_DEFAULT_BAR0_SIZE;

	/*
	 * Allocate BAR1 before the reserved pool is attached. Once the pool is
	 * attached, dma_alloc_coherent() on the controller only uses the pool
	 * and never falls back to normal memory, and the pool is fully used by
	 * BAR0.
	 */
	base = pci_epf_alloc_space(epf, CCDMC_DMA_CTRL_BAR_SIZE, BAR_1,
				   epc_features, PRIMARY_INTERFACE);
	if (!base) {
		dev_err(dev, "Failed to allocate 0x%x bytes for BAR1\n",
			CCDMC_DMA_CTRL_BAR_SIZE);
		return -ENOMEM;
	}
	priv->bar1_virt = base;

	/*
	 * Attach pcie_ep_memory pool to the controller device so that
	 * dma_alloc_coherent() allocates from the reserved DRAM region.
	 */
	ret = of_reserved_mem_device_init_by_idx(epc->dev.parent,
						 epc->dev.parent->of_node, 0);
	if (ret) {
		dev_err(dev, "Failed to attach pcie_ep_memory pool: %d\n", ret);
		goto free_bar1;
	}
	priv->pool_attached = true;

	/* Allocate BAR0 from the attached reserved memory pool */
	base = pci_epf_alloc_space(epf, bar_size, BAR_0,
				   epc_features, PRIMARY_INTERFACE);
	if (!base) {
		dev_err(dev, "Failed to allocate 0x%zx bytes for BAR0\n", bar_size);
		ret = -ENOMEM;
		goto release_pool;
	}

	priv->bar0_virt = base;
	priv->bar0_phys = epf->bar[BAR_0].phys_addr;
	priv->bar0_size = epf->bar[BAR_0].size;

	/* Map the 16 MiB staging DRAM region (pcie_ep_dma_memory) */
	ret = pci_epf_ccdmc_get_dts_staging_memory(epf, &priv->staging_phys,
						   &priv->staging_virt,
						   &priv->staging_size);
	if (ret) {
		dev_err(dev, "Failed to map staging memory: %d\n", ret);
		goto free_bar0;
	}

	/* Initialize eDMA channels */
	pci_epf_ccdmc_init_dma_chan(priv);

	dev_info(dev, "BAR0 bound: phys=%pad, virt=%p, size=0x%zx\n",
		 &priv->bar0_phys, priv->bar0_virt, priv->bar0_size);
	dev_info(dev, "BAR1 bound: phys=%pad, virt=%p, size=0x%zx\n",
		 &epf->bar[BAR_1].phys_addr, priv->bar1_virt,
		 epf->bar[BAR_1].size);

	return 0;

free_bar0:
	pci_epf_free_space(epf, priv->bar0_virt, BAR_0, PRIMARY_INTERFACE);
	priv->bar0_virt = NULL;
	priv->bar0_phys = 0;
	priv->bar0_size = 0;
release_pool:
	of_reserved_mem_device_release(epc->dev.parent);
	priv->pool_attached = false;
free_bar1:
	pci_epf_free_space(epf, priv->bar1_virt, BAR_1, PRIMARY_INTERFACE);
	priv->bar1_virt = NULL;
	return ret;
}

static void pci_epf_ccdmc_unbind(struct pci_epf *epf)
{
	struct pci_epf_ccdmc_dev *priv = epf_get_drvdata(epf);
	struct pci_epc *epc = epf->epc;

	pci_epf_ccdmc_clean_dma_chan(priv);

	if (priv->staging_virt) {
		memunmap(priv->staging_virt);
		priv->staging_virt = NULL;
		priv->staging_phys = 0;
		priv->staging_size = 0;
	}

	if (epc && epc->init_complete) {
		pci_epc_clear_bar(epc, epf->func_no, epf->vfunc_no, &epf->bar[BAR_1]);
		pci_epc_clear_bar(epc, epf->func_no, epf->vfunc_no, &epf->bar[BAR_0]);
	}

	if (priv->bar1_virt) {
		pci_epf_free_space(epf, priv->bar1_virt, BAR_1, PRIMARY_INTERFACE);
		priv->bar1_virt = NULL;
	}

	if (priv->bar0_virt) {
		pci_epf_free_space(epf, priv->bar0_virt, BAR_0, PRIMARY_INTERFACE);
		priv->bar0_virt = NULL;
		priv->bar0_phys = 0;
		priv->bar0_size = 0;
	}

	/* Release the pool only after pci_epf_free_space() has returned BAR0 */
	if (epc && priv->pool_attached) {
		of_reserved_mem_device_release(epc->dev.parent);
		priv->pool_attached = false;
	}
}

static const struct pci_epf_device_id pci_epf_ccdmc_ids[] = {
	{ .name = "pci_epf_ccdmc" },
	{ .name = "pcie_device" },
	{},
};

static int pci_epf_ccdmc_probe(struct pci_epf *epf,
			       const struct pci_epf_device_id *id)
{
	struct pci_epf_ccdmc_dev *priv;
	struct device *dev = &epf->dev;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->epf = epf;
	init_completion(&priv->transfer_complete);
	epf->header = &default_header;
	epf->event_ops = &pci_epf_ccdmc_event_ops;
	epf_set_drvdata(epf, priv);

	dev_info(dev, "pci_epf_ccdmc driver probed\n");
	return 0;
}

static struct pci_epf_ops pci_epf_ccdmc_ops = {
	.bind	= pci_epf_ccdmc_bind,
	.unbind	= pci_epf_ccdmc_unbind,
};

static struct pci_epf_driver pci_epf_ccdmc_driver = {
	.driver.name	= "pci_epf_ccdmc",
	.probe		= pci_epf_ccdmc_probe,
	.id_table	= pci_epf_ccdmc_ids,
	.ops		= &pci_epf_ccdmc_ops,
	.owner		= THIS_MODULE,
};

static int __init pci_epf_ccdmc_init(void)
{
	return pci_epf_register_driver(&pci_epf_ccdmc_driver);
}
module_init(pci_epf_ccdmc_init);

static void __exit pci_epf_ccdmc_exit(void)
{
	pci_epf_unregister_driver(&pci_epf_ccdmc_driver);
}
module_exit(pci_epf_ccdmc_exit);

MODULE_DESCRIPTION("PCI Endpoint Function driver for ccDMC");
MODULE_AUTHOR("Arya K Padman <arya.padman@ibm.com>");
MODULE_LICENSE("GPL");
