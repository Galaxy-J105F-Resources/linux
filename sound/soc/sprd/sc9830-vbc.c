// SPDX-License-Identifier: GPL-2.0-only
/*
 * SC9830 VBC (r2p0), the buffer between memory and the audio codec.
 * Playback only: two DMA channels, left and right, each pick their own samples
 * out of one interleaved buffer and refill a pair of 160 sample FIFOs.
 *
 * Register names and order of work follow Samsung's vbc.c / vbc-comm.c.
 */
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/dma/sprd-dma.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#define VBDA(ch)		(0x00 + 4 * (ch))
#define VBBUFFSIZE		0x10
#define  VBBUFFSIZE_DA		GENMASK(15, 8)
#define VBDABUFFDTA		0x18
#define  VBDA_RAMSW_NUMB	BIT(9)
#define  VBDA_RAMSW_EN		BIT(10)
#define  VBDA_DMA_EN		GENMASK(14, 13)
#define  VBDA_ENABLE		BIT(15)
#define VBIISSEL		0x3c
#define  VBIISSEL_DA_PORT	GENMASK(8, 6)
#define  VBIISSEL_DA_LRCK	BIT(14)
#define DAPATCHCTL		0x40
#define DADGCTL			0x44
#define  DADG_EN		(BIT(7) | BIT(15))
#define DAHPCTL			0x48
#define  DAHP_EFFECTS		GENMASK(12, 10)		/* EQ6, ALC, EQ4 */
#define DACSRCCTL		0x94
#define MIXERCTL		0x98
#define VBCHNEN			0xc8
#define  VBCHNEN_DA		GENMASK(1, 0)

/* AON APB */
#define AON_EB0			0x0000
#define  AON_VBC_EB		BIT(19)
#define AON_RST0		0x0008
#define  AON_VBC_RST		BIT(20)
#define AON_VBC_CTRL		0x0020
#define  AON_VBC_OWNER		GENMASK(17, 4)		/* 0: this processor */
#define AON_AP_WPROT		0x3018
#define AON_CP0_WPROT		0x3020
#define AON_CP1_WPROT		0x3024
#define  AON_WPROT_VBC		BIT(6)

#define VBC_FIFO		160			/* samples per channel */
#define VBC_CHANNELS		2
#define VBC_FRAME		(VBC_CHANNELS * 2)	/* S16 */
#define VBC_BURST		(VBC_FIFO * VBC_FRAME)
#define VBC_PERIODS_MAX		32
#define VBC_LLI_SIZE		(VBC_PERIODS_MAX * 64)	/* 64: one DMA descriptor */

struct vbc_chan {
	struct dma_chan *dma;
	void *lli;
	dma_addr_t lli_phys;
	dma_cookie_t cookie;
};

struct sc9830_vbc {
	struct device *dev;
	void __iomem *base;
	phys_addr_t phys;
	struct regmap *aon;
	struct vbc_chan chan[VBC_CHANNELS];
};

static const char * const vbc_dma_names[VBC_CHANNELS] = { "left", "right" };

static void vbc_update(struct sc9830_vbc *vbc, u32 reg, u32 mask, u32 val)
{
	writel((readl(vbc->base + reg) & ~mask) | val, vbc->base + reg);
}

/* Both halves of the FIFO keep their last samples: without this they replay. */
static void vbc_clear_fifo(struct sc9830_vbc *vbc)
{
	int half, i;

	vbc_update(vbc, VBCHNEN, VBCHNEN_DA, VBCHNEN_DA);
	vbc_update(vbc, VBDABUFFDTA, VBDA_RAMSW_EN, VBDA_RAMSW_EN);
	vbc_update(vbc, VBBUFFSIZE, VBBUFFSIZE_DA,
		   FIELD_PREP(VBBUFFSIZE_DA, VBC_FIFO - 1));
	for (half = 1; half >= 0; half--) {
		vbc_update(vbc, VBDABUFFDTA, VBDA_RAMSW_NUMB,
			   half ? VBDA_RAMSW_NUMB : 0);
		for (i = 0; i < VBC_FIFO; i++) {
			writel(0, vbc->base + VBDA(0));
			writel(0, vbc->base + VBDA(1));
		}
	}
	vbc_update(vbc, VBDABUFFDTA, VBDA_RAMSW_EN, 0);
	vbc_update(vbc, VBCHNEN, VBCHNEN_DA, 0);
}

static void vbc_reset(struct sc9830_vbc *vbc)
{
	regmap_set_bits(vbc->aon, AON_RST0, AON_VBC_RST);
	udelay(10);
	regmap_clear_bits(vbc->aon, AON_RST0, AON_VBC_RST);
}

static int vbc_startup(struct snd_pcm_substream *substream,
		       struct snd_soc_dai *dai)
{
	struct sc9830_vbc *vbc = snd_soc_dai_get_drvdata(dai);

	regmap_set_bits(vbc->aon, AON_EB0, AON_VBC_EB);
	vbc_reset(vbc);
	vbc_clear_fifo(vbc);

	/* codec port, left sample first, no volume, mixing, EQ or resampling */
	vbc_update(vbc, VBIISSEL, VBIISSEL_DA_PORT | VBIISSEL_DA_LRCK,
		   VBIISSEL_DA_LRCK);
	vbc_update(vbc, DADGCTL, DADG_EN, 0);
	vbc_update(vbc, DAHPCTL, DAHP_EFFECTS, 0);
	writel(0, vbc->base + DAPATCHCTL);
	writel(0, vbc->base + DACSRCCTL);
	writel(0, vbc->base + MIXERCTL);
	return 0;
}

static void vbc_shutdown(struct snd_pcm_substream *substream,
			 struct snd_soc_dai *dai)
{
	struct sc9830_vbc *vbc = snd_soc_dai_get_drvdata(dai);

	vbc_clear_fifo(vbc);
	vbc_reset(vbc);
	regmap_clear_bits(vbc->aon, AON_EB0, AON_VBC_EB);
}

static int vbc_trigger(struct snd_pcm_substream *substream, int cmd,
		       struct snd_soc_dai *dai)
{
	struct sc9830_vbc *vbc = snd_soc_dai_get_drvdata(dai);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
		vbc_update(vbc, VBCHNEN, VBCHNEN_DA, VBCHNEN_DA);
		vbc_update(vbc, VBDABUFFDTA, VBDA_DMA_EN, VBDA_DMA_EN);
		vbc_update(vbc, VBDABUFFDTA, VBDA_ENABLE, VBDA_ENABLE);
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
		vbc_update(vbc, VBCHNEN, VBCHNEN_DA, 0);
		vbc_update(vbc, VBDABUFFDTA, VBDA_DMA_EN, 0);
		vbc_update(vbc, VBDABUFFDTA, VBDA_ENABLE, 0);
		return 0;
	}
	return -EINVAL;
}

static const struct snd_soc_dai_ops vbc_dai_ops = {
	.startup = vbc_startup,
	.shutdown = vbc_shutdown,
	.trigger = vbc_trigger,
};

static struct snd_soc_dai_driver vbc_dai = {
	.name = "sc9830-vbc",
	.playback = {
		.stream_name = "VBC Playback",
		.channels_min = VBC_CHANNELS,
		.channels_max = VBC_CHANNELS,
		.rates = SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
	.ops = &vbc_dai_ops,
};

static const struct snd_pcm_hardware vbc_pcm_hardware = {
	.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
		SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.period_bytes_min = VBC_BURST,
	.period_bytes_max = VBC_BURST * 50,
	.periods_min = 2,
	.periods_max = VBC_PERIODS_MAX,
	.buffer_bytes_max = VBC_BURST * 200,
};

static void vbc_pcm_put_channels(struct sc9830_vbc *vbc)
{
	int i;

	for (i = 0; i < VBC_CHANNELS; i++) {
		if (vbc->chan[i].dma)
			dma_release_channel(vbc->chan[i].dma);
		vbc->chan[i].dma = NULL;
	}
}

static int vbc_pcm_open(struct snd_soc_component *component,
			struct snd_pcm_substream *substream)
{
	struct sc9830_vbc *vbc = snd_soc_component_get_drvdata(component);
	int i, ret;

	snd_soc_set_runtime_hwparams(substream, &vbc_pcm_hardware);
	/* the FIFO asks for whole bursts */
	ret = snd_pcm_hw_constraint_step(substream->runtime, 0,
					 SNDRV_PCM_HW_PARAM_PERIOD_BYTES,
					 VBC_BURST);
	if (ret < 0)
		return ret;
	ret = snd_pcm_hw_constraint_integer(substream->runtime,
					    SNDRV_PCM_HW_PARAM_PERIODS);
	if (ret < 0)
		return ret;

	for (i = 0; i < VBC_CHANNELS; i++) {
		struct dma_chan *dma = dma_request_chan(vbc->dev, vbc_dma_names[i]);

		if (IS_ERR(dma)) {
			vbc_pcm_put_channels(vbc);
			return dev_err_probe(vbc->dev, PTR_ERR(dma),
					     "no %s DMA channel\n", vbc_dma_names[i]);
		}
		vbc->chan[i].dma = dma;
	}
	return 0;
}

static int vbc_pcm_close(struct snd_soc_component *component,
			 struct snd_pcm_substream *substream)
{
	vbc_pcm_put_channels(snd_soc_component_get_drvdata(component));
	return 0;
}

static void vbc_pcm_period(void *data)
{
	snd_pcm_period_elapsed(data);
}

static int vbc_pcm_prepare_channel(struct sc9830_vbc *vbc, int ch,
				   struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	size_t period = snd_pcm_lib_period_bytes(substream);
	struct vbc_chan *chan = &vbc->chan[ch];
	struct dma_slave_config config = {
		.src_addr = runtime->dma_addr + ch * 2,
		.dst_addr = vbc->phys + VBDA(ch),
		.src_addr_width = DMA_SLAVE_BUSWIDTH_2_BYTES,
		.dst_addr_width = DMA_SLAVE_BUSWIDTH_2_BYTES,
		.src_maxburst = VBC_FIFO * 2,
	};
	struct sprd_dma_linklist link = {
		.virt_addr = (unsigned long)chan->lli,
		.phy_addr = chan->lli_phys,
		.mem_step = VBC_FRAME,
	};
	unsigned long flags = SPRD_DMA_FLAGS(SPRD_DMA_CHN_MODE_NONE, SPRD_DMA_NO_TRG,
					     SPRD_DMA_FRAG_REQ, SPRD_DMA_TRANS_INT);
	struct dma_async_tx_descriptor *desc;
	struct scatterlist sg[VBC_PERIODS_MAX];
	int i, ret;

	ret = dmaengine_slave_config(chan->dma, &config);
	if (ret)
		return ret;

	sg_init_table(sg, runtime->periods);
	for (i = 0; i < runtime->periods; i++) {
		sg_dma_address(&sg[i]) = config.src_addr + i * period;
		sg_dma_len(&sg[i]) = period / VBC_CHANNELS;
	}
	/* the last period links back to the first, so this runs until stopped */
	desc = chan->dma->device->device_prep_slave_sg(chan->dma, sg, runtime->periods,
						       DMA_MEM_TO_DEV, flags, &link);
	if (!desc)
		return -ENOMEM;
	/* right goes last: when it is done with a period, both are */
	if (ch == VBC_CHANNELS - 1 && !runtime->no_period_wakeup) {
		desc->callback = vbc_pcm_period;
		desc->callback_param = substream;
	}
	chan->cookie = dmaengine_submit(desc);
	return dma_submit_error(chan->cookie);
}

static void vbc_pcm_terminate(struct sc9830_vbc *vbc)
{
	int i;

	for (i = 0; i < VBC_CHANNELS; i++)
		if (vbc->chan[i].dma)
			dmaengine_terminate_async(vbc->chan[i].dma);
}

static int vbc_pcm_trigger(struct snd_soc_component *component,
			   struct snd_pcm_substream *substream, int cmd)
{
	struct sc9830_vbc *vbc = snd_soc_component_get_drvdata(component);
	int i, ret;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
		for (i = 0; i < VBC_CHANNELS; i++) {
			ret = vbc_pcm_prepare_channel(vbc, i, substream);
			if (ret) {
				vbc_pcm_terminate(vbc);
				return ret;
			}
		}
		for (i = 0; i < VBC_CHANNELS; i++)
			dma_async_issue_pending(vbc->chan[i].dma);
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
		vbc_pcm_terminate(vbc);
		return 0;
	}
	return -EINVAL;
}

static int vbc_pcm_sync_stop(struct snd_soc_component *component,
			     struct snd_pcm_substream *substream)
{
	struct sc9830_vbc *vbc = snd_soc_component_get_drvdata(component);
	int i;

	for (i = 0; i < VBC_CHANNELS; i++)
		if (vbc->chan[i].dma)
			dmaengine_synchronize(vbc->chan[i].dma);
	return 0;
}

/* sprd-dma reports the address it reads from as the "residue". */
static snd_pcm_uframes_t vbc_pcm_pointer(struct snd_soc_component *component,
					 struct snd_pcm_substream *substream)
{
	struct sc9830_vbc *vbc = snd_soc_component_get_drvdata(component);
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct vbc_chan *chan = &vbc->chan[VBC_CHANNELS - 1];
	size_t size = snd_pcm_lib_buffer_bytes(substream);
	struct dma_tx_state state;
	u32 pos;

	dmaengine_tx_status(chan->dma, chan->cookie, &state);
	if (state.residue < runtime->dma_addr)
		return 0;
	pos = state.residue - runtime->dma_addr;
	return pos >= size ? 0 : bytes_to_frames(runtime, pos);
}

static int vbc_pcm_new(struct snd_soc_component *component,
		       struct snd_soc_pcm_runtime *rtd)
{
	return snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_DEV,
					      component->dev,
					      vbc_pcm_hardware.buffer_bytes_max,
					      vbc_pcm_hardware.buffer_bytes_max);
}

static const struct snd_soc_component_driver vbc_component = {
	.name = "sc9830-vbc",
	.open = vbc_pcm_open,
	.close = vbc_pcm_close,
	.trigger = vbc_pcm_trigger,
	.sync_stop = vbc_pcm_sync_stop,
	.pointer = vbc_pcm_pointer,
	.pcm_new = vbc_pcm_new,
};

static int sc9830_vbc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sc9830_vbc *vbc;
	struct resource *res;
	int i, ret;

	vbc = devm_kzalloc(dev, sizeof(*vbc), GFP_KERNEL);
	if (!vbc)
		return -ENOMEM;
	vbc->dev = dev;
	vbc->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(vbc->base))
		return PTR_ERR(vbc->base);
	vbc->phys = res->start;
	vbc->aon = syscon_regmap_lookup_by_phandle(dev->of_node, "sprd,aon-apb");
	if (IS_ERR(vbc->aon))
		return dev_err_probe(dev, PTR_ERR(vbc->aon), "no AON APB\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	for (i = 0; i < VBC_CHANNELS; i++) {
		vbc->chan[i].lli = dmam_alloc_coherent(dev, VBC_LLI_SIZE,
						       &vbc->chan[i].lli_phys,
						       GFP_KERNEL);
		if (!vbc->chan[i].lli)
			return -ENOMEM;
	}

	/* The modem's processors may own the buffer: lock them out, take it. */
	regmap_set_bits(vbc->aon, AON_CP0_WPROT, AON_WPROT_VBC);
	regmap_set_bits(vbc->aon, AON_CP1_WPROT, AON_WPROT_VBC);
	regmap_clear_bits(vbc->aon, AON_VBC_CTRL, AON_VBC_OWNER);
	regmap_clear_bits(vbc->aon, AON_AP_WPROT, AON_WPROT_VBC);
	vbc_reset(vbc);
	regmap_clear_bits(vbc->aon, AON_EB0, AON_VBC_EB);

	platform_set_drvdata(pdev, vbc);
	return devm_snd_soc_register_component(dev, &vbc_component, &vbc_dai, 1);
}

static const struct of_device_id sc9830_vbc_of_match[] = {
	{ .compatible = "sprd,sc9830-vbc" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc9830_vbc_of_match);

static struct platform_driver sc9830_vbc_driver = {
	.driver = {
		.name = "sc9830-vbc",
		.of_match_table = sc9830_vbc_of_match,
	},
	.probe = sc9830_vbc_probe,
};
module_platform_driver(sc9830_vbc_driver);

MODULE_DESCRIPTION("SC9830 VBC audio buffer, playback");
MODULE_LICENSE("GPL");
