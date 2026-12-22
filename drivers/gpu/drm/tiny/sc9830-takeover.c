// SPDX-License-Identifier: GPL-2.0
/*
 * Display on the Spreadtrum SC9830, taking over what the boot loader set up.
 *
 * The boot loader leaves the display controller scanning a framebuffer to a
 * MIPI DSI video mode panel. This driver never touches panel, DSI or clocks:
 * it only changes the address of that one layer, at vertical sync, so that
 * rendered buffers reach the screen without a copy and without tearing.
 *
 * The controller cannot be switched off. A blanked screen is a black buffer
 * with the backlight off.
 */
#include <linux/aperture.h>
#include <linux/backlight.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/workqueue.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_vblank.h>

#define DISPC_SIZE_XY		0x04
#define DISPC_OSD_BASE_ADDR	0x44
#define DISPC_INT_EN		0x70
#define DISPC_INT_CLR		0x74
#define DISPC_INT_STATUS	0x78
#define DISPC_DPI_CTRL		0x80
#define DPI_CTRL_UPDATE		BIT(5)	/* take the new address at the next frame */
#define INT_DPI_VSYNC		BIT(5)

#define WIDTH			480
#define HEIGHT			800
#define PITCH			(WIDTH * 4)
#define SIZE_XY_WANTED		((HEIGHT << 16) | WIDTH)

static bool no_vsync;
module_param(no_vsync, bool, 0444);
MODULE_PARM_DESC(no_vsync, "leave the vsync interrupt off, to test the timeout");

struct sc9830_dispc {
	struct drm_device drm;
	struct drm_simple_display_pipe pipe;
	struct drm_connector connector;
	struct delayed_work vsync_lost;
	void __iomem *regs;
	u32 boot_addr;
	dma_addr_t black_addr;
	struct backlight_device *backlight;
};

static struct sc9830_dispc *to_dispc(struct drm_device *drm)
{
	return container_of(drm, struct sc9830_dispc, drm);
}

static void sc9830_dispc_show(struct sc9830_dispc *dispc, u32 addr)
{
	writel(addr, dispc->regs + DISPC_OSD_BASE_ADDR);
	writel(readl(dispc->regs + DISPC_DPI_CTRL) | DPI_CTRL_UPDATE,
	       dispc->regs + DISPC_DPI_CTRL);
}

static irqreturn_t sc9830_dispc_irq(int irq, void *data)
{
	struct sc9830_dispc *dispc = data;
	u32 status = readl(dispc->regs + DISPC_INT_STATUS);

	if (!status)
		return IRQ_NONE;
	writel(status, dispc->regs + DISPC_INT_CLR);
	if (status & INT_DPI_VSYNC) {
		cancel_delayed_work(&dispc->vsync_lost);
		drm_crtc_handle_vblank(&dispc->pipe.crtc);
	}
	return IRQ_HANDLED;
}

/* A flip must not hang userspace when no interrupt comes. */
static void sc9830_dispc_vsync_lost(struct work_struct *work)
{
	struct sc9830_dispc *dispc = container_of(to_delayed_work(work),
						  struct sc9830_dispc,
						  vsync_lost);

	dev_warn_once(dispc->drm.dev, "no vsync interrupt, completing flips late\n");
	local_irq_disable();
	drm_crtc_handle_vblank(&dispc->pipe.crtc);
	local_irq_enable();
}

static int sc9830_dispc_enable_vblank(struct drm_simple_display_pipe *pipe)
{
	struct sc9830_dispc *dispc = to_dispc(pipe->crtc.dev);

	writel(INT_DPI_VSYNC, dispc->regs + DISPC_INT_CLR);
	if (!no_vsync)
		writel(INT_DPI_VSYNC, dispc->regs + DISPC_INT_EN);
	return 0;
}

static void sc9830_dispc_disable_vblank(struct drm_simple_display_pipe *pipe)
{
	writel(0, to_dispc(pipe->crtc.dev)->regs + DISPC_INT_EN);
}

static int sc9830_dispc_check(struct drm_simple_display_pipe *pipe,
			      struct drm_plane_state *plane_state,
			      struct drm_crtc_state *crtc_state)
{
	/* The layer's pitch is not ours to change. */
	if (plane_state->fb && plane_state->fb->pitches[0] != PITCH)
		return -EINVAL;
	return 0;
}

static void sc9830_dispc_flip(struct sc9830_dispc *dispc,
			      struct drm_plane_state *state)
{
	struct drm_crtc *crtc = &dispc->pipe.crtc;
	struct drm_pending_vblank_event *event = crtc->state->event;

	/* Plane updates also come while blanked: keep the black buffer. */
	if (state->fb && crtc->state->active)
		sc9830_dispc_show(dispc,
				  drm_fb_dma_get_gem_addr(state->fb, state, 0));
	if (!event)
		return;
	crtc->state->event = NULL;

	spin_lock_irq(&dispc->drm.event_lock);
	if (drm_crtc_vblank_get(crtc) == 0) {
		drm_crtc_arm_vblank_event(crtc, event);
		/* before the DRM helpers give up waiting, at 100 ms */
		mod_delayed_work(system_wq, &dispc->vsync_lost,
				 msecs_to_jiffies(50));
	} else {
		drm_crtc_send_vblank_event(crtc, event);
	}
	spin_unlock_irq(&dispc->drm.event_lock);
}

static void sc9830_dispc_enable(struct drm_simple_display_pipe *pipe,
				struct drm_crtc_state *crtc_state,
				struct drm_plane_state *plane_state)
{
	struct sc9830_dispc *dispc = to_dispc(pipe->crtc.dev);

	drm_crtc_vblank_on(&pipe->crtc);
	sc9830_dispc_flip(dispc, plane_state);
	backlight_enable(dispc->backlight);
}

static void sc9830_dispc_disable(struct drm_simple_display_pipe *pipe)
{
	struct sc9830_dispc *dispc = to_dispc(pipe->crtc.dev);
	struct drm_pending_vblank_event *event = pipe->crtc.state->event;

	backlight_disable(dispc->backlight);
	sc9830_dispc_show(dispc, dispc->black_addr);
	cancel_delayed_work_sync(&dispc->vsync_lost);
	drm_crtc_vblank_off(&pipe->crtc);
	if (event) {
		pipe->crtc.state->event = NULL;
		spin_lock_irq(&dispc->drm.event_lock);
		drm_crtc_send_vblank_event(&pipe->crtc, event);
		spin_unlock_irq(&dispc->drm.event_lock);
	}
}

static void sc9830_dispc_update(struct drm_simple_display_pipe *pipe,
				struct drm_plane_state *old_state)
{
	sc9830_dispc_flip(to_dispc(pipe->crtc.dev), pipe->plane.state);
}

static const struct drm_simple_display_pipe_funcs sc9830_dispc_pipe_funcs = {
	.enable = sc9830_dispc_enable,
	.disable = sc9830_dispc_disable,
	.check = sc9830_dispc_check,
	.update = sc9830_dispc_update,
	.enable_vblank = sc9830_dispc_enable_vblank,
	.disable_vblank = sc9830_dispc_disable_vblank,
};

/* The boot loader's timings are not read back: no blanking, measured 58 Hz. */
static const struct drm_display_mode sc9830_dispc_mode = {
	DRM_MODE("480x800", DRM_MODE_TYPE_DRIVER, WIDTH * HEIGHT * 58 / 1000,
		 WIDTH, WIDTH, WIDTH, WIDTH, 0,
		 HEIGHT, HEIGHT, HEIGHT, HEIGHT, 0, 0),
	.width_mm = 56,
	.height_mm = 93,
};

static int sc9830_dispc_get_modes(struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector,
						    &sc9830_dispc_mode);
}

static const struct drm_connector_helper_funcs sc9830_dispc_conn_helpers = {
	.get_modes = sc9830_dispc_get_modes,
};

static const struct drm_connector_funcs sc9830_dispc_conn_funcs = {
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_mode_config_funcs sc9830_dispc_mode_config_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

DEFINE_DRM_GEM_DMA_FOPS(sc9830_dispc_fops);

static const struct drm_driver sc9830_dispc_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC,
	.name = "sc9830-dispc",
	.desc = "SC9830 display, taken over from the boot loader",
	.major = 1,
	.minor = 0,
	.fops = &sc9830_dispc_fops,
	DRM_GEM_DMA_DRIVER_OPS,
	DRM_FBDEV_DMA_DRIVER_OPS,
};

static void sc9830_dispc_restore(void *data)
{
	struct sc9830_dispc *dispc = data;

	writel(0, dispc->regs + DISPC_INT_EN);
	sc9830_dispc_show(dispc, dispc->boot_addr);
	backlight_enable(dispc->backlight);
}

static int sc9830_dispc_probe(struct platform_device *pdev)
{
	/* The layer uses one alpha for the whole plane, not the pixels'. */
	static const u32 formats[] = { DRM_FORMAT_XRGB8888 };
	struct device *dev = &pdev->dev;
	struct sc9830_dispc *dispc;
	struct drm_device *drm;
	struct device_node *np;
	struct resource boot_fb;
	void *black;
	int irq, ret;

	dispc = devm_drm_dev_alloc(dev, &sc9830_dispc_driver,
				   struct sc9830_dispc, drm);
	if (IS_ERR(dispc))
		return PTR_ERR(dispc);
	drm = &dispc->drm;
	INIT_DELAYED_WORK(&dispc->vsync_lost, sc9830_dispc_vsync_lost);

	dispc->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dispc->regs))
		return PTR_ERR(dispc->regs);

	np = of_parse_phandle(dev->of_node, "sprd,boot-framebuffer", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "no boot framebuffer\n");
	ret = of_address_to_resource(np, 0, &boot_fb);
	of_node_put(np);
	if (ret)
		return ret;
	dispc->boot_addr = boot_fb.start;

	dispc->backlight = devm_of_find_backlight(dev);
	if (IS_ERR(dispc->backlight))
		return PTR_ERR(dispc->backlight);

	/* Only take over a controller that is already driving our panel. */
	if (readl(dispc->regs + DISPC_SIZE_XY) != SIZE_XY_WANTED)
		return dev_err_probe(dev, -ENODEV,
				     "the boot loader did not set up %ux%u\n",
				     WIDTH, HEIGHT);

	dev_info(dev, "scanning %08x, boot framebuffer %08x\n",
		 readl(dispc->regs + DISPC_OSD_BASE_ADDR), dispc->boot_addr);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	/* Comes zeroed, which is black. */
	black = dmam_alloc_coherent(dev, PITCH * HEIGHT, &dispc->black_addr,
				    GFP_KERNEL);
	if (!black)
		return -ENOMEM;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	drm->mode_config.min_width = WIDTH;
	drm->mode_config.max_width = WIDTH;
	drm->mode_config.min_height = HEIGHT;
	drm->mode_config.max_height = HEIGHT;
	drm->mode_config.funcs = &sc9830_dispc_mode_config_funcs;

	drm_connector_helper_add(&dispc->connector, &sc9830_dispc_conn_helpers);
	ret = drm_connector_init(drm, &dispc->connector,
				 &sc9830_dispc_conn_funcs,
				 DRM_MODE_CONNECTOR_DSI);
	if (ret)
		return ret;
	ret = drm_simple_display_pipe_init(drm, &dispc->pipe,
					   &sc9830_dispc_pipe_funcs, formats,
					   ARRAY_SIZE(formats), NULL,
					   &dispc->connector);
	if (ret)
		return ret;
	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;
	drm_mode_config_reset(drm);

	/* simpledrm lets go; from here every failure restores the picture */
	ret = aperture_remove_conflicting_devices(boot_fb.start,
						  resource_size(&boot_fb),
						  "sc9830-dispc");
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, sc9830_dispc_restore, dispc);
	if (ret)
		return ret;

	writel(0, dispc->regs + DISPC_INT_EN);
	writel(~0, dispc->regs + DISPC_INT_CLR);
	ret = devm_request_irq(dev, irq, sc9830_dispc_irq, 0,
			       dev_name(dev), dispc);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, drm);
	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;
	drm_client_setup_with_fourcc(drm, DRM_FORMAT_XRGB8888);
	return 0;
}

static void sc9830_dispc_remove(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);

	drm_dev_unplug(drm);
	drm_atomic_helper_shutdown(drm);
}

static void sc9830_dispc_shutdown(struct platform_device *pdev)
{
	drm_atomic_helper_shutdown(platform_get_drvdata(pdev));
}

static const struct of_device_id sc9830_dispc_of_match[] = {
	{ .compatible = "sprd,sc9830-dispc-takeover" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc9830_dispc_of_match);

static struct platform_driver sc9830_dispc_platform_driver = {
	.probe = sc9830_dispc_probe,
	.remove = sc9830_dispc_remove,
	.shutdown = sc9830_dispc_shutdown,
	.driver = {
		.name = "sc9830-dispc",
		.of_match_table = sc9830_dispc_of_match,
	},
};
module_platform_driver(sc9830_dispc_platform_driver);

MODULE_DESCRIPTION("SC9830 display, taken over from the boot loader");
MODULE_LICENSE("GPL");
