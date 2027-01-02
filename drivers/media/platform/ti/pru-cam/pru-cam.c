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
#include <linux/kthread.h>
#include <linux/wait.h>
#include <linux/delay.h>
#include <linux/platform_device.h>
#include <linux/videodev2.h>
#include <media/v4l2-device.h>
#include <media/v4l2-dev.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-vmalloc.h>

#define CAM_NAME	"pru-cam"
#define CAM_WIDTH	320
#define CAM_HEIGHT	240
#define CTRL_ADDR	0x4A310000
#define FRAME_ADDR	0x9F000000

struct pru_cam_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct pru_cam {
	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct mutex lock;
	struct v4l2_pix_format fmt;

	struct vb2_queue queue;
	spinlock_t qlock;
	struct list_head buf_list;
	wait_queue_head_t wait;
	struct task_struct *kthread;
	u32 sequence;

	void __iomem *ctrl_addr;	/* PRU shared RAM, 0x4A310000 */
	void __iomem *frame_addr;	/* reserved DDR, 0x9F000000 */
};

/* The only format the hardware can produce */
static void pru_cam_fill_fmt(struct v4l2_pix_format *pix)
{
	pix->width = CAM_WIDTH;
	pix->height = CAM_HEIGHT;
	pix->pixelformat = V4L2_PIX_FMT_UYVY;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = CAM_WIDTH * 2;
	pix->sizeimage = CAM_WIDTH * CAM_HEIGHT * 2;
	pix->colorspace = V4L2_COLORSPACE_SRGB;
}

static int pru_cam_querycap(struct file *file, void *priv,
							struct v4l2_capability *cap)
{
	strscpy(cap->driver, CAM_NAME, sizeof(cap->driver));
	strscpy(cap->card, "PRU Camera", sizeof(cap->card));
	return 0;
}

/* Enumerate supported pixel formats (VIDIOC_ENUM_FMT) */
static int pru_cam_enum_fmt_vid_cap(struct file *file, void *priv,
									struct v4l2_fmtdesc *f)
{
	if (f->index > 0)
		return -EINVAL;

	f->pixelformat = V4L2_PIX_FMT_UYVY;
	return 0;
}

static int pru_cam_enum_framesizes(struct file *file, void *priv,
				   struct v4l2_frmsizeenum *fs)
{
	if (fs->index || fs->pixel_format != V4L2_PIX_FMT_UYVY)
		return -EINVAL;

	fs->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	fs->discrete.width = CAM_WIDTH;
	fs->discrete.height = CAM_HEIGHT;

	return 0;
}

/* Get current format (VIDIOC_G_FMT) */
static int pru_cam_g_fmt_vid_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct pru_cam *cam = video_drvdata(file);

	f->fmt.pix = cam->fmt;
	return 0;
}

static int pru_cam_try_fmt_vid_cap(struct file *file, void *priv,
				   struct v4l2_format *f)
{
	pru_cam_fill_fmt(&f->fmt.pix);
	return 0;
}

/* Set format (VIDIOC_S_FMT) */
static int pru_cam_s_fmt_vid_cap(struct file *file, void *priv,
								struct v4l2_format *f)
{
	struct pru_cam *cam = video_drvdata(file);

	pru_cam_fill_fmt(&f->fmt.pix);

	cam->fmt = f->fmt.pix;
	return 0;
}

static int pru_cam_queue_setup(struct vb2_queue *q,
						unsigned int *num_buffers,
						unsigned int *num_planes,
						unsigned int sizes[],
						struct device *alloc_devs[])
{
	struct pru_cam *cam = vb2_get_drv_priv(q);

	/*
	 * Validation mode (triggered by VIDIOC_CREATE_BUFS)
	 * User space is adding extra buffers to an existing queue.
	 * Verify that plane 0 is at least large enough to hold one full
	 * camera frame
	 */
	if (*num_planes)
		return (sizes[0] < cam->fmt.sizeimage) ? -EINVAL : 0;

	/*
	 * Negotiation mode (triggered by VIDIOC_REQBUFS).
	 * User space is allocating buffers for the first time
	 * Tell VB2 that each frame uses 1 memory plane and
	 * requires cam->fmt.pixelformat bytes per buffer
	 */
	*num_planes = 1;
	sizes[0] = cam->fmt.sizeimage;

	return 0;
}

static int pru_cam_buf_prepare(struct vb2_buffer *vb)
{
	struct pru_cam *cam = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < cam->fmt.sizeimage)
		return -EINVAL;

	vb2_set_plane_payload(vb, 0, cam->fmt.sizeimage);
	return 0;
}

void pru_cam_buf_queue(struct vb2_buffer *vb)
{
	struct pru_cam *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct pru_cam_buffer *buf = container_of(vb,
								struct pru_cam_buffer,
								vb.vb2_buf);
	spin_lock_irq(&cam->qlock);
	/* Add a buffer to buffer list */
	list_add_tail(&buf->list, &cam->buf_list);
	spin_unlock_irq(&cam->qlock);

	wake_up_interruptible(&cam->wait);
}

static void pru_cam_return_all_buffers(struct pru_cam *cam,
				       enum vb2_buffer_state state)
{
	struct pru_cam_buffer *buf, *tmp;

	spin_lock_irq(&cam->qlock);

	list_for_each_entry_safe(buf, tmp, &cam->buf_list, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}

	spin_unlock_irq(&cam->qlock);
}

static bool pru_cam_frame_ready(struct pru_cam *cam)
{
	return (ioread32(cam->ctrl_addr) == 0);
}

static int pru_cam_thread(void *data)
{
	struct pru_cam *cam = (struct pru_cam *)data;
	struct pru_cam_buffer *buf;
	int ret;

	while (!kthread_should_stop()) {
		/* Sleep until there is a buffer, or we must stop */
		wait_event_interruptible(cam->wait,
								 !list_empty(&cam->buf_list) ||
								 kthread_should_stop());
		if (kthread_should_stop())
			break;

		/* Take the first buffer from the buffer list */
		spin_lock_irq(&cam->qlock);
		buf = list_first_entry(&cam->buf_list,
							   struct pru_cam_buffer,
							   list);
		list_del(&buf->list);
		spin_unlock_irq(&cam->qlock);

		/* Ask the PRU for one frame */
		iowrite32(1, cam->ctrl_addr);
		ret = wait_event_interruptible_timeout(cam->wait,
						pru_cam_frame_ready(cam) || kthread_should_stop(),
						msecs_to_jiffies(500));

		if (kthread_should_stop()) {
			spin_lock_irq(&cam->qlock);
			list_add(&buf->list, &cam->buf_list);
			spin_unlock_irq(&cam->qlock);
			break;
		}

		if (ret == 0 || !pru_cam_frame_ready(cam)) { /* Timeout */
			vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
			continue;
		}

		/* Copy the frame out of DDR */
		memcpy_fromio(vb2_plane_vaddr(&buf->vb.vb2_buf, 0),
					  cam->frame_addr, cam->fmt.sizeimage);

		/* Label it and give it back to app */
		buf->vb.sequence = cam->sequence++;
		buf->vb.field = V4L2_FIELD_NONE;
		buf->vb.vb2_buf.timestamp = ktime_get_ns();

		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);

		msleep(33); /* About 30 fps */
	}

	return 0;
}

static int pru_cam_start_streaming(struct vb2_queue *q,
							 unsigned int count)
{
	struct pru_cam *cam = vb2_get_drv_priv(q);

	cam->sequence = 0;
	cam->kthread = kthread_run(pru_cam_thread, cam, "pru-cam");
	if (IS_ERR(cam->kthread)) {
		int ret = PTR_ERR(cam->kthread);

		cam->kthread = NULL;
		pru_cam_return_all_buffers(cam, VB2_BUF_STATE_QUEUED);
		return ret;
	}

	return 0;
}

static void pru_cam_stop_streaming(struct vb2_queue *q)
{
	struct pru_cam *cam = vb2_get_drv_priv(q);

	if (cam->kthread) {
		kthread_stop(cam->kthread);
		cam->kthread = NULL;
	}

	pru_cam_return_all_buffers(cam, VB2_BUF_STATE_ERROR);
}


/* Assign callbacks to vb2_ops */
static const struct vb2_ops pru_cam_vb2_ops = {
	.queue_setup     = pru_cam_queue_setup,
	.buf_prepare	= pru_cam_buf_prepare,
	.buf_queue       = pru_cam_buf_queue,
	.start_streaming = pru_cam_start_streaming,
	.stop_streaming  = pru_cam_stop_streaming,
};

/* Define V4L2 IOCTL operations */
static const struct v4l2_ioctl_ops pru_cam_ioctl_ops = {
	.vidioc_querycap = pru_cam_querycap,
	.vidioc_enum_fmt_vid_cap = pru_cam_enum_fmt_vid_cap,
	.vidioc_enum_framesizes = pru_cam_enum_framesizes,
	.vidioc_g_fmt_vid_cap   = pru_cam_g_fmt_vid_cap,
	.vidioc_s_fmt_vid_cap   = pru_cam_s_fmt_vid_cap,
	.vidioc_try_fmt_vid_cap = pru_cam_try_fmt_vid_cap,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

/* Define standard V4L2 file operations */
static const struct v4l2_file_operations pru_cam_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.unlocked_ioctl = video_ioctl2,	/* dispatches to ioctl_ops */
	.release = vb2_fop_release,
	.mmap = vb2_fop_mmap,
	.poll = vb2_fop_poll,
	.read = vb2_fop_read,
};

static int pru_cam_init_vb2_queue(struct pru_cam *dev)
{
	struct vb2_queue *q = &dev->queue;

	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_USERPTR | VB2_READ;
	q->drv_priv = dev;
	q->buf_struct_size = sizeof(struct pru_cam_buffer);
	q->ops = &pru_cam_vb2_ops;
	q->mem_ops = &vb2_vmalloc_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->lock = &dev->lock;
	q->min_queued_buffers = 2; /* Start streaming once 2 bufs queued */

	return vb2_queue_init(q);
}

static int pru_cam_probe(struct platform_device *pdev)
{
	struct pru_cam *cam;
	struct device *dev = &pdev->dev;
	int ret;

	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;

	mutex_init(&cam->lock);
	spin_lock_init(&cam->qlock);
	INIT_LIST_HEAD(&cam->buf_list);
	init_waitqueue_head(&cam->wait);

	/* Set default resolution/format */
	pru_cam_fill_fmt(&cam->fmt);

	/* Map memory regions */
	cam->ctrl_addr = devm_ioremap(dev, CTRL_ADDR, 4096);
	if (!cam->ctrl_addr)
		return -ENOMEM;

	cam->frame_addr = devm_ioremap(dev, FRAME_ADDR, cam->fmt.sizeimage);
	if (!cam->frame_addr)
		return -ENOMEM;

	/* Register top-level v4l2_device */
	strscpy(cam->v4l2_dev.name, CAM_NAME, sizeof(cam->v4l2_dev.name));

	ret = v4l2_device_register(dev, &cam->v4l2_dev);
	if (ret)
		return ret;

	/* Initialize the vb2 queue */
	ret = pru_cam_init_vb2_queue(cam);
	if (ret) {
		v4l2_device_unregister(&cam->v4l2_dev);
		return ret;
	}

	/* Configure video_device node */
	strscpy(cam->vdev.name, CAM_NAME, sizeof(cam->vdev.name));
	cam->vdev.v4l2_dev = &cam->v4l2_dev;
	cam->vdev.fops = &pru_cam_fops;
	cam->vdev.ioctl_ops = &pru_cam_ioctl_ops;
	cam->vdev.release = video_device_release_empty;
	cam->vdev.lock = &cam->lock;
	cam->vdev.queue = &cam->queue;
	cam->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE |
							V4L2_CAP_READWRITE |
							V4L2_CAP_STREAMING;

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

	vb2_video_unregister_device(&cam->vdev);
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
