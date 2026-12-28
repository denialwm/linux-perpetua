// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6897 VCP stateful video decoder platform driver.
 */

#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>

#include "mtk_vdec_vcp.h"

static int mtk_vdec_vcp_open(struct file *file)
{
	struct mtk_vdec_vcp_dev *dev = video_drvdata(file);
	struct mtk_vdec_vcp_ctx *ctx;
	int ret;

	ret = mtk_vcp_power_get(dev->vcp);
	if (ret) {
		dev_err(dev->dev, "VCP power-on failed: %d\n", ret);
		return ret;
	}

	ctx = kzalloc_obj(*ctx);
	if (!ctx) {
		mtk_vcp_power_put(dev->vcp);
		return -ENOMEM;
	}

	mutex_lock(&dev->dev_mutex);
	ctx->dev = dev;
	ctx->id = dev->next_ctx_id++;

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	v4l2_fh_add(&ctx->fh, file);

	ret = mtk_vdec_vcp_ctx_init(ctx);
	if (ret)
		goto err_fh;

	ctx->m2m_ctx = v4l2_m2m_ctx_init(dev->m2m_dev, ctx,
					 mtk_vdec_vcp_queue_init);
	if (IS_ERR(ctx->m2m_ctx)) {
		ret = PTR_ERR(ctx->m2m_ctx);
		goto err_ctx;
	}
	ctx->fh.m2m_ctx = ctx->m2m_ctx;

	/* Populate dynamic codec capabilities from VCP on first open. */
	if (!dev->cap_queried) {
		if (mtk_vdec_vcp_query_cap(ctx))
			dev_warn(dev->dev, "VCP capability query failed; using defaults\n");
		else
			mtk_vdec_vcp_set_default_fmts(ctx);
	}

	mutex_unlock(&dev->dev_mutex);
	return 0;

err_ctx:
	mtk_vdec_vcp_ctx_release(ctx);
err_fh:
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	mutex_unlock(&dev->dev_mutex);
	mtk_vcp_power_put(dev->vcp);
	return ret;
}

static int mtk_vdec_vcp_release(struct file *file)
{
	struct mtk_vdec_vcp_dev *dev = video_drvdata(file);
	struct mtk_vdec_vcp_ctx *ctx =
		container_of(file_to_v4l2_fh(file), struct mtk_vdec_vcp_ctx, fh);

	mutex_lock(&dev->dev_mutex);
	v4l2_m2m_ctx_release(ctx->m2m_ctx);
	mtk_vdec_vcp_ctx_release(ctx);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	mutex_unlock(&dev->dev_mutex);

	mtk_vcp_power_put(dev->vcp);
	return 0;
}

static const struct v4l2_file_operations mtk_vdec_vcp_fops = {
	.owner = THIS_MODULE,
	.open = mtk_vdec_vcp_open,
	.release = mtk_vdec_vcp_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static int mtk_vdec_vcp_parse_larbs(struct mtk_vdec_vcp_dev *dev)
{
	struct device_node *np;
	struct platform_device *larb_pdev;
	unsigned int i;

	for (i = 0; i < MTK_VDEC_VCP_MAX_LARBS; i++) {
		np = of_parse_phandle(dev->dev->of_node, "mediatek,larbs", i);
		if (!np)
			break;

		larb_pdev = of_find_device_by_node(np);
		of_node_put(np);
		if (!larb_pdev)
			return -EPROBE_DEFER;

		if (!device_is_bound(&larb_pdev->dev)) {
			put_device(&larb_pdev->dev);
			return -EPROBE_DEFER;
		}

		if (!device_link_add(dev->dev, &larb_pdev->dev,
				     DL_FLAG_PM_RUNTIME | DL_FLAG_STATELESS)) {
			put_device(&larb_pdev->dev);
			return -EINVAL;
		}
		dev->larbs[dev->num_larbs++] = &larb_pdev->dev;
	}

	if (!dev->num_larbs)
		return dev_err_probe(dev->dev, -ENODEV,
				     "no mediatek,larbs found\n");
	return 0;
}

static void mtk_vdec_vcp_put_larbs(struct mtk_vdec_vcp_dev *dev)
{
	unsigned int i;

	for (i = 0; i < dev->num_larbs; i++)
		put_device(dev->larbs[i]);
	dev->num_larbs = 0;
}

static int mtk_vdec_vcp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_vdec_vcp_dev *vdev;
	struct video_device *vfd;
	int i, ret;

	vdev = devm_kzalloc(dev, sizeof(*vdev), GFP_KERNEL);
	if (!vdev)
		return -ENOMEM;

	vdev->dev = dev;
	vdev->pdev = pdev;
	mutex_init(&vdev->dev_mutex);
	mutex_init(&vdev->ipi_mutex);
	mutex_init(&vdev->ipi_mutex_res);
	mutex_init(&vdev->ctx_mutex);
	mutex_init(&vdev->pw_lock);
	mutex_init(&vdev->racing_lock);
	mutex_init(&vdev->cap_lock);
	spin_lock_init(&vdev->curr_ctx_lock);
	INIT_LIST_HEAD(&vdev->ctx_list);
	for (i = 0; i < MTK_VDEC_HW_NUM; i++)
		sema_init(&vdev->hw_sem[i], 1);

	vdev->vcp = mtk_vcp_get_by_phandle(dev, "mediatek,vcp");
	if (IS_ERR(vdev->vcp))
		return dev_err_probe(dev, PTR_ERR(vdev->vcp),
				     "failed to get VCP handle\n");

	ret = mtk_vdec_vcp_parse_larbs(vdev);
	if (ret)
		goto err_put_vcp;

	vdev->reg_base = devm_platform_ioremap_resource_byname(pdev, "vdec_base");
	if (IS_ERR(vdev->reg_base)) {
		ret = PTR_ERR(vdev->reg_base);
		goto err_put_larbs;
	}
	vdev->reg_misc = devm_platform_ioremap_resource_byname(pdev, "vdec_misc");
	if (IS_ERR(vdev->reg_misc)) {
		ret = PTR_ERR(vdev->reg_misc);
		goto err_put_larbs;
	}
	vdev->reg_lat_misc = devm_platform_ioremap_resource_byname(pdev, "vdec_lat_misc");
	if (IS_ERR(vdev->reg_lat_misc)) {
		ret = PTR_ERR(vdev->reg_lat_misc);
		goto err_put_larbs;
	}
	{
		struct resource *res;

		res = platform_get_resource_byname(pdev, IORESOURCE_MEM,
						   "vdec_soc_gcon");
		if (res)
			vdev->reg_soc_gcon = devm_ioremap(dev, res->start,
							  resource_size(res));
	}
	vdev->reg_racing_ctrl = devm_platform_ioremap_resource_byname(pdev, "vdec_racing_ctrl");
	if (IS_ERR(vdev->reg_racing_ctrl))
		vdev->reg_racing_ctrl = NULL;

	vdev->clk_sel = devm_clk_get_optional(dev, "sel");
	if (IS_ERR(vdev->clk_sel)) {
		ret = dev_err_probe(dev, PTR_ERR(vdev->clk_sel),
				    "failed to get sel clock\n");
		goto err_put_larbs;
	}
	vdev->clk_soc = devm_clk_get(dev, "soc");
	if (IS_ERR(vdev->clk_soc)) {
		ret = dev_err_probe(dev, PTR_ERR(vdev->clk_soc),
				    "failed to get soc clock\n");
		goto err_put_larbs;
	}
	vdev->clk_lat = devm_clk_get(dev, "lat");
	if (IS_ERR(vdev->clk_lat)) {
		ret = dev_err_probe(dev, PTR_ERR(vdev->clk_lat),
				    "failed to get lat clock\n");
		goto err_put_larbs;
	}
	vdev->clk_core = devm_clk_get(dev, "core");
	if (IS_ERR(vdev->clk_core)) {
		ret = dev_err_probe(dev, PTR_ERR(vdev->clk_core),
				    "failed to get core clock\n");
		goto err_put_larbs;
	}

	vdev->irq[MTK_VDEC_HW_CORE] = platform_get_irq_byname(pdev, "core");
	if (vdev->irq[MTK_VDEC_HW_CORE] < 0) {
		ret = vdev->irq[MTK_VDEC_HW_CORE];
		goto err_put_larbs;
	}
	vdev->irq[MTK_VDEC_HW_LAT] = platform_get_irq_byname(pdev, "lat");
	if (vdev->irq[MTK_VDEC_HW_LAT] < 0) {
		ret = vdev->irq[MTK_VDEC_HW_LAT];
		goto err_put_larbs;
	}

	ret = devm_request_irq(dev, vdev->irq[MTK_VDEC_HW_CORE],
			       mtk_vdec_vcp_core_irq, IRQF_NO_AUTOEN,
			       "vdec-core", vdev);
	if (ret)
		goto err_put_larbs;

	ret = devm_request_irq(dev, vdev->irq[MTK_VDEC_HW_LAT],
			       mtk_vdec_vcp_lat_irq, IRQF_NO_AUTOEN,
			       "vdec-lat", vdev);
	if (ret)
		goto err_put_larbs;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(34));
	if (ret)
		goto err_put_larbs;

	mtk_vdec_vcp_init_default_caps(vdev);

	vdev->decode_wq = alloc_ordered_workqueue("mtk-vdec-vcp-dec",
						  WQ_MEM_RECLAIM | WQ_FREEZABLE);
	if (!vdev->decode_wq) {
		ret = -ENOMEM;
		goto err_put_larbs;
	}
	vdev->set_frame_wq = alloc_ordered_workqueue("mtk-vdec-vcp-fb",
						     WQ_MEM_RECLAIM | WQ_FREEZABLE);
	if (!vdev->set_frame_wq) {
		ret = -ENOMEM;
		goto err_dec_wq;
	}

	ret = mtk_vdec_vcp_if_probe(vdev);
	if (ret)
		goto err_fb_wq;

	ret = v4l2_device_register(dev, &vdev->v4l2_dev);
	if (ret)
		goto err_if_remove;

	vdev->m2m_dev = v4l2_m2m_init(&mtk_vdec_vcp_m2m_ops);
	if (IS_ERR(vdev->m2m_dev)) {
		ret = PTR_ERR(vdev->m2m_dev);
		goto err_v4l2_unreg;
	}

	vfd = video_device_alloc();
	if (!vfd) {
		ret = -ENOMEM;
		goto err_m2m_release;
	}
	vfd->fops = &mtk_vdec_vcp_fops;
	vfd->ioctl_ops = &mtk_vdec_vcp_ioctl_ops;
	vfd->release = video_device_release;
	vfd->lock = &vdev->dev_mutex;
	vfd->v4l2_dev = &vdev->v4l2_dev;
	vfd->vfl_dir = VFL_DIR_M2M;
	vfd->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	strscpy(vfd->name, "mt6897-vdec", sizeof(vfd->name));
	video_set_drvdata(vfd, vdev);
	vdev->vfd = vfd;

	ret = video_register_device(vfd, VFL_TYPE_VIDEO, -1);
	if (ret) {
		video_device_release(vfd);
		goto err_m2m_release;
	}

	platform_set_drvdata(pdev, vdev);
	dev_info(dev, "registered MT6897 VCP video decoder as /dev/%s\n",
		 video_device_node_name(vfd));
	return 0;

err_m2m_release:
	v4l2_m2m_release(vdev->m2m_dev);
err_v4l2_unreg:
	v4l2_device_unregister(&vdev->v4l2_dev);
err_if_remove:
	mtk_vdec_vcp_if_remove(vdev);
err_fb_wq:
	destroy_workqueue(vdev->set_frame_wq);
err_dec_wq:
	destroy_workqueue(vdev->decode_wq);
err_put_larbs:
	mtk_vdec_vcp_put_larbs(vdev);
err_put_vcp:
	mtk_vcp_put_handle(vdev->vcp);
	return ret;
}

static void mtk_vdec_vcp_remove(struct platform_device *pdev)
{
	struct mtk_vdec_vcp_dev *vdev = platform_get_drvdata(pdev);

	video_unregister_device(vdev->vfd);
	v4l2_m2m_release(vdev->m2m_dev);
	v4l2_device_unregister(&vdev->v4l2_dev);
	mtk_vdec_vcp_if_remove(vdev);
	destroy_workqueue(vdev->set_frame_wq);
	destroy_workqueue(vdev->decode_wq);
	mtk_vdec_vcp_put_larbs(vdev);
	mtk_vcp_put_handle(vdev->vcp);
}

static const struct of_device_id mtk_vdec_vcp_of_match[] = {
	{ .compatible = "mediatek,mt6897-vcodec-dec" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_vdec_vcp_of_match);

static struct platform_driver mtk_vdec_vcp_driver = {
	.probe = mtk_vdec_vcp_probe,
	.remove = mtk_vdec_vcp_remove,
	.driver = {
		.name = MTK_VDEC_VCP_NAME,
		.of_match_table = mtk_vdec_vcp_of_match,
	},
};
module_platform_driver(mtk_vdec_vcp_driver);

MODULE_DESCRIPTION("MediaTek MT6897 VCP stateful video decoder driver");
MODULE_LICENSE("GPL");
