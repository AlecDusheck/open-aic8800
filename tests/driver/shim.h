/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026, Alec Dusheck */
/* Just enough of the kernel and of the vendor driver for driver/aic15d4.c to run as a host library under
 * tools/test_driver.py: chip messages go to callbacks into the emulator, the poller runs one pass per
 * shim_poll(), and waits that would block fail with -ERESTARTSYS instead. */
#ifndef SHIM_H
#define SHIM_H

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int8_t s8;
typedef uint32_t u32_l;
typedef uint8_t u8_l;
typedef uint32_t __le32;
typedef unsigned int __poll_t;
typedef long loff_t_;
#define loff_t loff_t_
#define __user
#define __packed __attribute__((packed))
#define ERESTARTSYS 512
#define EMSGSIZE_ EMSGSIZE
#define GFP_KERNEL 0
#define THIS_MODULE NULL
#define MISC_DYNAMIC_MINOR 255
#define EPOLLIN 0x1
#define EPOLLRDNORM 0x40
#define EPOLLOUT 0x4
#define EPOLLWRNORM 0x100
#define EPOLLERR 0x8
#ifndef O_NONBLOCK
#define O_NONBLOCK 04000
#endif

#define min_t(t, a, b) ((t)(a) < (t)(b) ? (t)(a) : (t)(b))
#define round_up(x, y) ((((x) + (y) - 1) / (y)) * (y))
#define le32_to_cpu(x) (x)
#define IS_ERR(p) ((uintptr_t)(p) >= (uintptr_t)-4095)
#define PTR_ERR(p) ((long)(intptr_t)(p))
#define kzalloc(n, f) calloc(1, n)
#define kmalloc(n, f) malloc(n)
#define kfree free
#define dev_err(d, ...) fprintf(stderr, __VA_ARGS__)
#define dev_info(d, ...) fprintf(stderr, __VA_ARGS__)

struct mutex { int x; };
typedef struct { int x; } spinlock_t;
typedef struct { int x; } wait_queue_head_t;
#define mutex_init(m) ((void)(m))
#define mutex_lock(m) ((void)(m))
#define mutex_unlock(m) ((void)(m))
#define spin_lock_init(l) ((void)(l))
#define spin_lock(l) ((void)(l))
#define spin_unlock(l) ((void)(l))
#define init_waitqueue_head(q) ((void)(q))
#define wake_up_interruptible(q) ((void)(q))
#define wait_event_interruptible(q, cond) ((cond) ? 0 : -ERESTARTSYS)
#define usleep_range(a, b) ((void)0)

struct task_struct { int (*fn)(void *); void *data; };
struct task_struct *kthread_run(int (*fn)(void *), void *data, const char *name);
bool kthread_should_stop(void);
int kthread_stop(struct task_struct *t);

struct device { int x; };
struct wiphy { u8 perm_addr[6]; };
struct rwnx_hw { struct device *dev; struct wiphy *wiphy; };

struct firmware { size_t size; const u8 *data; };
int request_firmware(const struct firmware **fw, const char *name, struct device *dev);
void release_firmware(const struct firmware *fw);

struct inode { int x; };
struct file { unsigned int f_flags; void *private_data; };
typedef struct { int x; } poll_table;
#define poll_wait(f, q, w) ((void)0)
struct file_operations {
	void *owner;
	int (*open)(struct inode *, struct file *);
	int (*release)(struct inode *, struct file *);
	ssize_t (*read)(struct file *, char *, size_t, loff_t *);
	ssize_t (*write)(struct file *, const char *, size_t, loff_t *);
	__poll_t (*poll)(struct file *, poll_table *);
	long (*llseek)(void);
};
#define noop_llseek NULL
struct miscdevice { int minor; const char *name; const struct file_operations *fops; };
int misc_register(struct miscdevice *m);
void misc_deregister(struct miscdevice *m);
#define copy_to_user(d, s, n) (memcpy(d, s, n), 0)
#define copy_from_user(d, s, n) (memcpy(d, s, n), 0)

/* lmac_msg.h */
struct dbg_mem_read_cfm { u32 memaddr; u32 memdata; };
struct dbg_mem_block_read_cfm { u32 memaddr; u32 memsize; u32 memdata[1024 / 4]; };
struct dbg_rftest_cmd_cfm { u32 rftest_result[32]; };

/* rwnx_msg_tx.h */
int rwnx_send_dbg_mem_read_req(struct rwnx_hw *hw, u32 addr, struct dbg_mem_read_cfm *cfm);
int rwnx_send_dbg_mem_write_req(struct rwnx_hw *hw, u32 addr, u32 data);
int rwnx_send_dbg_mem_block_write_req(struct rwnx_hw *hw, u32 addr, u32 size, u32 *data);
int rwnx_send_dbg_mem_block_read_req(struct rwnx_hw *hw, u32 addr, u32 size, struct dbg_mem_block_read_cfm *cfm);
int rwnx_send_rftest_req(struct rwnx_hw *hw, u32 cmd, u32 argc, u8 *argv, struct dbg_rftest_cmd_cfm *cfm);

#endif
