// SPDX-License-Identifier: GPL-2.0-only
/*
 * TI PRU parallel camera capture driver (V4L2)
 *
 * The PRU samples the parallel bus of a camera sensor and writes each
 * frame to memory. This driver boots the PRU through remoteproc and
 * exposes the captured frames as a V4L2 video capture device.
 *
 * Copyright (C) 2026 Nhat Tran <nhat.tranminhk2@gmail.com>
 */

#include <linux/types.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/init.h>
#include <linux/platform_device.h>
#include <linux/videodev2.h>
#include <media/v4l2-device.h>
#include <media/v4l2-dev.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>

#define CAM_NAME	"pru-cam"
#define CAM_WIDTH	320
#define CAM_HEIGHT	240

struct pru_cam {
	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct mutex lock;
};

static int pru_cam_querycap(struct file *file, void *priv,
							struct v4l2_capability *cap)
{
	strscpy(cap->driver, CAM_NAME, sizeof(cap->driver));
	strscpy(cap->card, "PRU Camera", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:v4l2", sizeof(cap->bus_info));
	return 0;
}

/* Define V4L2 IOCTL operations */
static const struct v4l2_ioctl_ops pru_cam_ioctl_ops = {
	.vidioc_querycap = pru_cam_querycap,
};

/* Define standard V4L2 file operations */
static const struct v4l2_file_operations pru_cam_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = v4l2_fh_release,
	.unlocked_ioctl = video_ioctl2,	/* dispatches to ioctl_ops */
};

static int pru_cam_probe(struct platform_device *pdev)
{
	struct pru_cam *cam;
	struct device *dev = &pdev->dev;
	int ret;

	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;

	mutex_init(&cam->lock);

	/* Register top-level v4l2_device */
	strscpy(cam->v4l2_dev.name, CAM_NAME, sizeof(cam->v4l2_dev.name));

	ret = v4l2_device_register(dev, &cam->v4l2_dev);
	if (ret)
		return ret;

	/* Configure video_device node */
	strscpy(cam->vdev.name, CAM_NAME, sizeof(cam->vdev.name));
	cam->vdev.v4l2_dev = &cam->v4l2_dev;
	cam->vdev.fops = &pru_cam_fops;
	cam->vdev.ioctl_ops = &pru_cam_ioctl_ops;
	cam->vdev.release = video_device_release_empty;
	cam->vdev.lock = &cam->lock;
	cam->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE;

	video_set_drvdata(&cam->vdev, cam);
	platform_set_drvdata(pdev, cam);

	/* Expose /dev/videoX */
	ret = video_register_device(&cam->vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		v4l2_device_unregister(&cam->v4l2_dev);
		return ret;
	}

	dev_info(dev, "registered %s\n",
		video_device_node_name(&cam->vdev));

	return 0;
}

static void pru_cam_remove(struct platform_device *pdev)
{
	struct pru_cam *cam = platform_get_drvdata(pdev);

	video_unregister_device(&cam->vdev);
	v4l2_device_unregister(&cam->v4l2_dev);

	dev_info(&pdev->dev, "PRU camera removed\n");
}

static const struct of_device_id pru_cam_of_match[] = {
	{ .compatible = "ti,pru-camera"},
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, pru_cam_of_match);

static struct platform_driver pru_cam_driver = {
	.probe = pru_cam_probe,
	.remove = pru_cam_remove,
	.driver = {
		.name = "pru-camera",
		.of_match_table = pru_cam_of_match,
	},
};

module_platform_driver(pru_cam_driver);

MODULE_DESCRIPTION("PRU parallel camera capture driver (V4L2)");
MODULE_AUTHOR("Nhat Tran <nhat.tranminhk2@gmail.com>");
MODULE_LICENSE("GPL v2");
