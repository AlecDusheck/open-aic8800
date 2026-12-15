// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2026, Alec Dusheck */
/* The shim's state and the entry points tools/test_driver.py calls (shim.h). */
#include "shim.h"

#include "aic15d4_fdrv.h"

int testmode = 1;

/* The emulated chip, from Python: memory reads and writes, and RF-test commands (result: 32 words). */
static int (*chip_read)(u32 addr, u32 len, void *out);
static int (*chip_write)(u32 addr, u32 len, const void *in);
static int (*chip_rftest)(u32 cmd, u32 argc, const u8 *argv, u32 *result);
static int max_read; /* the most bytes one block read asked for */

static struct device dev;
static struct wiphy wiphy = { { 0x88, 0x00, 0x33, 0x12, 0x34, 0x56 } };
static struct rwnx_hw hw = { &dev, &wiphy };
static const struct file_operations *fops;
static struct file file;
static struct inode inode;
static struct task_struct task;
static int passes;
static const char *patch_path;

void shim_init(void *rd, void *wr, void *rf, const char *patch)
{
	chip_read = rd;
	chip_write = wr;
	chip_rftest = rf;
	patch_path = patch;
	aic15d4_register(&hw);
}

int shim_max_read(void) { return max_read; }
int shim_open(int nonblock)
{
	file.f_flags = nonblock ? O_NONBLOCK : 0;
	return fops->open(&inode, &file);
}
int shim_close(void) { return fops->release(&inode, &file); }
long shim_read(void *buf, size_t n) { return fops->read(&file, buf, n, NULL); }
long shim_write(const void *buf, size_t n) { return fops->write(&file, buf, n, NULL); }
unsigned int shim_poll_mask(void) { return fops->poll(&file, NULL); }

/* One pass of the poller. */
void shim_poll(void)
{
	passes = 1;
	task.fn(task.data);
}

struct task_struct *kthread_run(int (*fn)(void *), void *data, const char *name)
{
	(void)name;
	task.fn = fn;
	task.data = data;
	return &task;
}
bool kthread_should_stop(void) { return passes-- <= 0; }
int kthread_stop(struct task_struct *t) { (void)t; return 0; }

int request_firmware(const struct firmware **fw, const char *name, struct device *d)
{
	struct firmware *f = calloc(1, sizeof(*f));
	FILE *in = fopen(patch_path, "rb");
	(void)name;
	(void)d;
	if (!in)
		return -ENOENT;
	fseek(in, 0, SEEK_END);
	f->size = (size_t)ftell(in);
	rewind(in);
	f->data = malloc(f->size);
	if (fread((void *)f->data, 1, f->size, in) != f->size)
		return -EIO;
	fclose(in);
	*fw = f;
	return 0;
}
void release_firmware(const struct firmware *fw)
{
	free((void *)fw->data);
	free((void *)fw);
}

int misc_register(struct miscdevice *m) { fops = m->fops; return 0; }
void misc_deregister(struct miscdevice *m) { (void)m; fops = NULL; }

int rwnx_send_dbg_mem_read_req(struct rwnx_hw *h, u32 addr, struct dbg_mem_read_cfm *cfm)
{
	(void)h;
	cfm->memaddr = addr;
	return chip_read(addr, 4, &cfm->memdata);
}
int rwnx_send_dbg_mem_write_req(struct rwnx_hw *h, u32 addr, u32 data)
{
	(void)h;
	return chip_write(addr, 4, &data);
}
int rwnx_send_dbg_mem_block_write_req(struct rwnx_hw *h, u32 addr, u32 size, u32 *data)
{
	(void)h;
	return size > 1024 ? -EINVAL : chip_write(addr, size, data);
}
int rwnx_send_dbg_mem_block_read_req(struct rwnx_hw *h, u32 addr, u32 size, struct dbg_mem_block_read_cfm *cfm)
{
	(void)h;
	if ((int)size > max_read)
		max_read = (int)size;
	cfm->memaddr = addr;
	cfm->memsize = size;
	return chip_read(addr, size, cfm->memdata);
}
int rwnx_send_rftest_req(struct rwnx_hw *h, u32 cmd, u32 argc, u8 *argv, struct dbg_rftest_cmd_cfm *cfm)
{
	u32 result[32] = { 0 };
	int err = chip_rftest(cmd, argc, argv, result);
	(void)h;
	if (cfm)
		memcpy(cfm->rftest_result, result, sizeof(result));
	return err;
}
