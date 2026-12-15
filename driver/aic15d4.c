// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2026, Alec Dusheck */
/*
 * /dev/aic8800-15d4: the 802.15.4 radio of patches/ieee802154 as records (include/aic15d4.h), for the
 * aic8800 full driver with the RF-test firmware loaded (aic8800_bsp testmode=1).
 *
 * Opening the device applies the patch from the firmware file AIC15D4_PATCH (aicpatch's live.aicp) if
 * the chip does not run it yet, starts RF-test reception (which the patch's tuning relies on) and hooks
 * the radio into the firmware's main loop. A thread then polls the mailbox's status words every POLL_US
 * and turns what the radio advanced into records; writes go into the mailbox and bump its sequence
 * numbers. Closing unhooks the radio and stops reception. The patch stays in chip RAM until the
 * firmware is loaded again.
 *
 * Any failed chip access ends the session: reads and writes then return the error until the device is
 * closed.
 */
#include <linux/firmware.h>
#include <linux/kthread.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "aic15d4_fdrv.h"
#include "aic15d4_mailbox.h"
#include "rwnx_defs.h"
#include "rwnx_msg_tx.h"

#define AIC15D4_PATCH "aic15d4.aicp"
/* The radio's ring of AIC15D4_RX_SLOTS fills no faster than every 2.8 ms (eleven-byte frames back to
 * back), so a poll every millisecond keeps up. */
#define POLL_US 1000
#define RECORDS 32
#define BLOCK_MAX 1024 /* DBG_MEM_BLOCK_WRITE */
/* DBG_MEM_BLOCK_READ: the firmware sends the host at most 128 bytes of message parameters (its forwarder,
 * 0x130d70, refuses more), 8 of them the address and size. */
#define READ_MAX 120
#define TYPES (AIC15D4_ENERGY_SCAN_DONE + 1)
#define FW_RFTEST_MODE 1 /* aic8800_bsp's testmode for the RF-test firmware */

extern int testmode; /* rwnx_main.c */

/* RF-test commands (the vendor's aic_priv_cmd.c) and the patch's replies to command RDWR_DRVIBIT. */
#define RFTEST_SET_RX 3
#define RFTEST_SET_RXSTOP 5
#define RFTEST_RDWR_DRVIBIT 23
#define RADIO_PING 0
#define RADIO_HOOK 1
#define RADIO_UNHOOK 2
#define RADIO_TAG 0x31444152 /* "RAD1" */

#define MB(field) offsetof(struct aic15d4_mailbox, field)

struct record {
	struct aic15d4_hdr hdr;
	union {
		struct aic15d4_info info;
		struct aic15d4_config config;
		struct aic15d4_src_match src_match;
		struct aic15d4_tx tx;
		struct aic15d4_tx_done tx_done;
		struct aic15d4_rx rx;
		struct aic15d4_energy_scan scan;
		struct aic15d4_energy_scan_done scan_done;
	};
} __packed;

/* Where each request the host writes goes in the mailbox. A transmit's length is its frame's. */
static const struct request {
	u32 body, seq;
	u16 len;
} requests[TYPES] = {
	[AIC15D4_CONFIG] = { MB(config), MB(config_seq), sizeof(struct aic15d4_config) },
	[AIC15D4_SRC_MATCH] = { MB(src_match), MB(src_match_seq), sizeof(struct aic15d4_src_match) },
	[AIC15D4_TX] = { MB(tx), MB(tx_seq), 0 },
	[AIC15D4_ENERGY_SCAN] = { MB(scan), MB(scan_seq), sizeof(struct aic15d4_energy_scan) },
};

static struct aic15d4 {
	struct rwnx_hw *hw;
	struct mutex lock; /* the chip, the session, st, seq and io */
	bool open;
	int err; /* the error that ended the session */
	u32 mb; /* the mailbox's chip address */
	struct aic15d4_status st; /* as last polled */
	u32 seq[TYPES]; /* each request's sequence number as last written */
	u32 rx_tail;
	struct task_struct *poller;
	union {
		struct dbg_mem_block_read_cfm cfm;
		u32 words[BLOCK_MAX / 4];
	} io;

	spinlock_t qlock; /* qhead and qtail */
	struct record q[RECORDS];
	unsigned int qhead, qtail;
	wait_queue_head_t readable; /* a record queued, or the session ended */
	wait_queue_head_t acked; /* a request applied, or the session ended */
} radio;

static int mem_read(struct aic15d4 *r, u32 addr, void *buf, u32 len)
{
	u32 i, n;
	int err;

	if (len % 4)
		return -EINVAL;
	for (i = 0; i < len; i += n) {
		n = min_t(u32, len - i, READ_MAX);
		err = rwnx_send_dbg_mem_block_read_req(r->hw, addr + i, n, &r->io.cfm);
		if (!err && r->io.cfm.memsize != n)
			err = -EIO;
		if (err)
			return err;
		memcpy((u8 *)buf + i, r->io.cfm.memdata, n);
	}
	return 0;
}

/* len is rounded up to whole words: each mailbox body sits on its own words (AIC15D4_WORDS). */
static int mem_write(struct aic15d4 *r, u32 addr, const void *buf, u32 len)
{
	if (len > BLOCK_MAX)
		return -EINVAL;
	memset(r->io.words, 0, round_up(len, 4));
	memcpy(r->io.words, buf, len);
	return rwnx_send_dbg_mem_block_write_req(r->hw, addr, round_up(len, 4), r->io.words);
}

static int word_write(struct aic15d4 *r, u32 addr, u32 v)
{
	return rwnx_send_dbg_mem_write_req(r->hw, addr, v);
}

static int word_read(struct aic15d4 *r, u32 addr, u32 *v)
{
	struct dbg_mem_read_cfm cfm;
	int err = rwnx_send_dbg_mem_read_req(r->hw, addr, &cfm);

	*v = cfm.memdata;
	return err;
}

/* The patch's reply to RDWR_DRVIBIT 1 n: "RAD1", the mailbox address, whether the radio is hooked, and
 * whether the main loop's call was where the patch expected it. */
static int radio_cmd(struct aic15d4 *r, u8 n, u32 reply[4])
{
	struct dbg_rftest_cmd_cfm cfm = {};
	u8 arg[2] = { 1, n };
	int err = rwnx_send_rftest_req(r->hw, RFTEST_RDWR_DRVIBIT, sizeof(arg), arg, &cfm);

	memcpy(reply, cfm.rftest_result, 4 * sizeof(u32));
	return err;
}

static int check_patch(const struct firmware *fw)
{
	const __le32 *p = (const __le32 *)fw->data;
	size_t words = fw->size / 4, nhooks;

	if (fw->size % 4 || words < 4 || memcmp(fw->data, "AICP", 4))
		return -EINVAL;
	nhooks = le32_to_cpu(p[1]);
	if (nhooks > (words - 4) / 3 || le32_to_cpu(p[2 + 3 * nhooks + 1]) != words - 4 - 3 * nhooks)
		return -EINVAL;
	return 0;
}

/* Write the patch into chip RAM as apply.sh does: check every hook word against the unpatched firmware,
 * write the code and read it back, then write the hook words. */
static int apply_patch(struct aic15d4 *r)
{
	const struct firmware *fw;
	const __le32 *hook, *code;
	u32 nhooks, addr, nwords, i, v, back[READ_MAX / 4];
	int err;

	err = request_firmware(&fw, AIC15D4_PATCH, r->hw->dev);
	if (err) {
		dev_err(r->hw->dev, "aic15d4: firmware file %s: %d\n", AIC15D4_PATCH, err);
		return err;
	}
	err = check_patch(fw);
	if (err) {
		dev_err(r->hw->dev, "aic15d4: %s is not a patch file\n", AIC15D4_PATCH);
		goto out;
	}
	hook = (const __le32 *)fw->data + 2;
	nhooks = le32_to_cpu(hook[-1]);
	addr = le32_to_cpu(hook[3 * nhooks]);
	nwords = le32_to_cpu(hook[3 * nhooks + 1]);
	code = hook + 3 * nhooks + 2;

	for (i = 0; i < nhooks && !err; i++) {
		err = word_read(r, le32_to_cpu(hook[3 * i]), &v);
		if (!err && v != le32_to_cpu(hook[3 * i + 1])) {
			dev_err(r->hw->dev, "aic15d4: hook word %#x holds %#x, not %#x: another firmware\n",
				le32_to_cpu(hook[3 * i]), v, le32_to_cpu(hook[3 * i + 1]));
			err = -ENOEXEC;
		}
	}
	for (i = 0; i < nwords && !err; i += READ_MAX / 4) {
		u32 n = min_t(u32, nwords - i, READ_MAX / 4);

		err = mem_write(r, addr + 4 * i, code + i, 4 * n);
		if (!err)
			err = mem_read(r, addr + 4 * i, back, 4 * n);
		if (!err && memcmp(back, code + i, 4 * n)) {
			dev_err(r->hw->dev, "aic15d4: patch code at %#x reads back different\n", addr + 4 * i);
			err = -EIO;
		}
	}
	for (i = 0; i < nhooks && !err; i++) {
		err = word_write(r, le32_to_cpu(hook[3 * i]), le32_to_cpu(hook[3 * i + 2]));
		if (!err)
			err = word_read(r, le32_to_cpu(hook[3 * i]), &v);
		if (!err && v != le32_to_cpu(hook[3 * i + 2]))
			err = -EIO;
	}
	if (!err)
		dev_info(r->hw->dev, "aic15d4: patch applied, %u code words at %#x\n", nwords, addr);
out:
	release_firmware(fw);
	return err;
}

static unsigned int queued(struct aic15d4 *r)
{
	unsigned int n;

	spin_lock(&r->qlock);
	n = r->qhead - r->qtail;
	spin_unlock(&r->qlock);
	return n;
}

/* Queue a record whose body is len bytes; the caller checked there is room. */
static void queue(struct aic15d4 *r, u8 type, const void *body, u16 len)
{
	struct record *rec = &r->q[r->qhead % RECORDS];

	rec->hdr = (struct aic15d4_hdr){ .type = type, .len = len };
	memcpy(&rec->info, body, len);
	spin_lock(&r->qlock);
	r->qhead++;
	spin_unlock(&r->qlock);
	wake_up_interruptible(&r->readable);
}

static void end_session(struct aic15d4 *r, int err, const char *what)
{
	dev_err(r->hw->dev, "aic15d4: %s: %d\n", what, err);
	r->err = err;
	wake_up_interruptible(&r->readable);
	wake_up_interruptible(&r->acked);
}

/* One poll: the status words, then what they say the radio has done. Frames stay in the radio's ring
 * while the record queue is full. */
static int poll_once(struct aic15d4 *r)
{
	struct aic15d4_status st;
	u32 buf[round_up(sizeof(struct aic15d4_rx), 4) / 4];
	int err = mem_read(r, r->mb, &st, sizeof(st));

	if (err)
		return err;
	if (st.magic != AIC15D4_MAILBOX_MAGIC) {
		dev_err(r->hw->dev, "aic15d4: the mailbox lost its magic: the firmware restarted\n");
		return -EIO;
	}
	if (st.tx_done_seq != r->st.tx_done_seq && queued(r) < RECORDS) {
		struct aic15d4_tx_done *d = (struct aic15d4_tx_done *)buf;

		err = mem_read(r, r->mb + MB(tx_done), buf, round_up(sizeof(*d), 4));
		if (!err && d->ack_len > AIC15D4_PSDU_MAX)
			err = -EIO;
		if (err)
			return err;
		queue(r, AIC15D4_TX_DONE, d, offsetof(struct aic15d4_tx_done, ack) + d->ack_len);
		r->st.tx_done_seq = st.tx_done_seq;
	}
	if (st.scan_done_seq != r->st.scan_done_seq && queued(r) < RECORDS) {
		err = mem_read(r, r->mb + MB(scan_done), buf, sizeof(struct aic15d4_energy_scan_done));
		if (err)
			return err;
		queue(r, AIC15D4_ENERGY_SCAN_DONE, buf, sizeof(struct aic15d4_energy_scan_done));
		r->st.scan_done_seq = st.scan_done_seq;
	}
	if (st.rx_head - r->rx_tail > AIC15D4_RX_SLOTS)
		return -EIO;
	while (r->rx_tail != st.rx_head && queued(r) < RECORDS) {
		struct aic15d4_rx *f = (struct aic15d4_rx *)buf;
		u32 slot = r->mb + MB(rx) + (r->rx_tail % AIC15D4_RX_SLOTS) * sizeof(*f);

		err = mem_read(r, slot, buf, sizeof(buf));
		if (!err && f->len > AIC15D4_PSDU_MAX)
			err = -EIO;
		if (!err)
			err = word_write(r, r->mb + MB(rx_tail), r->rx_tail + 1);
		if (err)
			return err;
		queue(r, AIC15D4_RX, f, offsetof(struct aic15d4_rx, psdu) + f->len);
		r->rx_tail++;
	}
	r->st.config_ack = st.config_ack;
	r->st.src_match_ack = st.src_match_ack;
	wake_up_interruptible(&r->acked);
	return 0;
}

static int poller(void *data)
{
	struct aic15d4 *r = data;

	while (!kthread_should_stop()) {
		mutex_lock(&r->lock);
		if (!r->err) {
			int err = poll_once(r);

			if (err)
				end_session(r, err, "polling the mailbox");
		}
		mutex_unlock(&r->lock);
		usleep_range(POLL_US, POLL_US + POLL_US / 4);
	}
	return 0;
}

/* Patch if needed, start reception, hook the radio, and take the mailbox's state as it is. */
static int start(struct aic15d4 *r)
{
	struct aic15d4_info info = {};
	u32 reply[4], host[5];
	u8 rx[2] = { 1, 0 }; /* any 2.4 GHz channel, 20 MHz: the radio tunes itself */
	const u8 *mac = r->hw->wiphy->perm_addr;
	int err;

	err = radio_cmd(r, RADIO_PING, reply);
	if (!err && reply[0] != RADIO_TAG) {
		err = apply_patch(r);
		if (!err)
			err = radio_cmd(r, RADIO_PING, reply);
		if (!err && reply[0] != RADIO_TAG)
			err = -ENOEXEC;
	}
	if (err)
		return err;
	r->mb = reply[1];
	err = mem_read(r, r->mb, &r->st, sizeof(r->st));
	if (!err)
		err = mem_read(r, r->mb + MB(config_seq), host, sizeof(host));
	if (err)
		return err;
	if (r->st.magic != AIC15D4_MAILBOX_MAGIC)
		return -ENOEXEC;
	/* Requests left from an earlier session are cancelled, and frames it did not read dropped: the
	 * radio is not running yet, so it cannot be applying them. */
	memset(r->seq, 0, sizeof(r->seq));
	r->seq[AIC15D4_CONFIG] = host[0];
	r->seq[AIC15D4_SRC_MATCH] = host[1];
	r->seq[AIC15D4_TX] = r->st.tx_done_seq;
	r->seq[AIC15D4_ENERGY_SCAN] = r->st.scan_done_seq;
	r->rx_tail = r->st.rx_head;
	err = word_write(r, r->mb + MB(tx_seq), r->seq[AIC15D4_TX]);
	if (!err)
		err = word_write(r, r->mb + MB(scan_seq), r->seq[AIC15D4_ENERGY_SCAN]);
	if (!err)
		err = word_write(r, r->mb + MB(rx_tail), r->rx_tail);
	if (!err)
		err = rwnx_send_rftest_req(r->hw, RFTEST_SET_RX, sizeof(rx), rx, NULL);
	if (!err)
		err = radio_cmd(r, RADIO_HOOK, reply);
	if (err)
		return err;
	if (!reply[2]) {
		dev_err(r->hw->dev, "aic15d4: the radio did not hook into the main loop (ok=%u)\n", reply[3]);
		err = rwnx_send_rftest_req(r->hw, RFTEST_SET_RXSTOP, 0, NULL, NULL);
		if (err)
			dev_err(r->hw->dev, "aic15d4: stopping reception: %d\n", err);
		return -ENOEXEC;
	}

	/* EUI-64 from the MAC address, most significant byte first. */
	memcpy(info.eui64, mac, 3);
	info.eui64[3] = 0xff;
	info.eui64[4] = 0xfe;
	memcpy(info.eui64 + 5, mac + 3, 3);
	info.rx_sensitivity_dbm = (s8)r->st.rx_sensitivity_dbm;
	queue(r, AIC15D4_INFO, &info, sizeof(info));
	return 0;
}

static void stop(struct aic15d4 *r)
{
	u32 reply[4];
	int err;

	if (r->err)
		return;
	err = radio_cmd(r, RADIO_UNHOOK, reply);
	if (!err && reply[2])
		err = -EIO;
	if (!err)
		err = rwnx_send_rftest_req(r->hw, RFTEST_SET_RXSTOP, 0, NULL, NULL);
	if (err)
		dev_err(r->hw->dev, "aic15d4: stopping the radio: %d\n", err);
}

/* Stop the poller, outside the lock it takes. */
static void stop_poller(struct aic15d4 *r)
{
	struct task_struct *p;

	mutex_lock(&r->lock);
	p = r->poller;
	r->poller = NULL;
	mutex_unlock(&r->lock);
	if (p)
		kthread_stop(p);
}

static int aic15d4_open(struct inode *inode, struct file *file)
{
	struct aic15d4 *r = &radio;
	struct task_struct *p;
	int err;

	mutex_lock(&r->lock);
	if (!r->hw) {
		err = -ENODEV;
		goto out;
	}
	if (r->open) {
		err = -EBUSY;
		goto out;
	}
	r->err = 0;
	r->qhead = r->qtail = 0;
	err = start(r);
	if (err) {
		dev_err(r->hw->dev, "aic15d4: starting the radio: %d\n", err);
		goto out;
	}
	p = kthread_run(poller, r, "aic15d4");
	if (IS_ERR(p)) {
		err = PTR_ERR(p);
		stop(r);
		goto out;
	}
	r->poller = p;
	r->open = true;
	file->private_data = r;
out:
	mutex_unlock(&r->lock);
	return err;
}

static int aic15d4_release(struct inode *inode, struct file *file)
{
	struct aic15d4 *r = file->private_data;

	stop_poller(r);
	mutex_lock(&r->lock);
	stop(r);
	r->open = false;
	mutex_unlock(&r->lock);
	return 0;
}

static ssize_t aic15d4_read(struct file *file, char __user *buf, size_t count, loff_t *ppos)
{
	struct aic15d4 *r = file->private_data;
	struct record *rec;
	size_t n;
	int err;

	while (!queued(r)) {
		if (r->err)
			return r->err;
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		err = wait_event_interruptible(r->readable, queued(r) || r->err);
		if (err)
			return err;
	}
	rec = &r->q[r->qtail % RECORDS];
	n = sizeof(rec->hdr) + rec->hdr.len;
	if (count < n)
		return -EMSGSIZE;
	if (copy_to_user(buf, rec, n))
		return -EFAULT;
	spin_lock(&r->qlock);
	r->qtail++;
	spin_unlock(&r->qlock);
	return n;
}

/* Whether the last request of a kind has been applied, so the next may go. */
static bool applied(struct aic15d4 *r, u8 type)
{
	switch (type) {
	case AIC15D4_CONFIG:
		return r->st.config_ack == r->seq[type];
	case AIC15D4_SRC_MATCH:
		return r->st.src_match_ack == r->seq[type];
	case AIC15D4_TX:
		return r->st.tx_done_seq == r->seq[type];
	default:
		return r->st.scan_done_seq == r->seq[type];
	}
}

static ssize_t aic15d4_write(struct file *file, const char __user *buf, size_t count, loff_t *ppos)
{
	struct aic15d4 *r = file->private_data;
	const struct request *req;
	struct record rec;
	u16 len;
	int err;

	if (count < sizeof(rec.hdr) || count > sizeof(rec))
		return -EINVAL;
	if (copy_from_user(&rec, buf, count))
		return -EFAULT;
	if (rec.hdr.type >= TYPES || !requests[rec.hdr.type].body || rec.hdr.len != count - sizeof(rec.hdr))
		return -EINVAL;
	req = &requests[rec.hdr.type];
	len = req->len;
	if (rec.hdr.type == AIC15D4_TX) {
		if (rec.hdr.len < offsetof(struct aic15d4_tx, psdu) || rec.tx.len > AIC15D4_PSDU_MAX)
			return -EINVAL;
		len = offsetof(struct aic15d4_tx, psdu) + rec.tx.len;
	}
	if (rec.hdr.type == AIC15D4_SRC_MATCH &&
	    (rec.src_match.n_short > AIC15D4_SRC_SHORT_MAX || rec.src_match.n_ext > AIC15D4_SRC_EXT_MAX))
		return -EINVAL;
	if (rec.hdr.len != len)
		return -EINVAL;

	mutex_lock(&r->lock);
	while (!r->err && !applied(r, rec.hdr.type)) {
		mutex_unlock(&r->lock);
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		err = wait_event_interruptible(r->acked, applied(r, rec.hdr.type) || r->err);
		if (err)
			return err;
		mutex_lock(&r->lock);
	}
	err = r->err;
	if (!err)
		err = mem_write(r, r->mb + req->body, &rec.info, len);
	if (!err)
		err = word_write(r, r->mb + req->seq, r->seq[rec.hdr.type] + 1);
	if (!err)
		r->seq[rec.hdr.type]++;
	else if (!r->err)
		end_session(r, err, "writing the mailbox");
	mutex_unlock(&r->lock);
	return err ? err : count;
}

static __poll_t aic15d4_poll(struct file *file, poll_table *wait)
{
	struct aic15d4 *r = file->private_data;
	__poll_t mask = EPOLLOUT | EPOLLWRNORM;

	poll_wait(file, &r->readable, wait);
	if (queued(r))
		mask |= EPOLLIN | EPOLLRDNORM;
	if (r->err)
		mask |= EPOLLERR;
	return mask;
}

static const struct file_operations aic15d4_fops = {
	.owner = THIS_MODULE,
	.open = aic15d4_open,
	.release = aic15d4_release,
	.read = aic15d4_read,
	.write = aic15d4_write,
	.poll = aic15d4_poll,
	.llseek = noop_llseek,
};

static struct miscdevice aic15d4_dev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "aic8800-15d4",
	.fops = &aic15d4_fops,
};

/* From the full driver once it has started the chip; the radio is offered only with the RF-test
 * firmware. Failing leaves Wi-Fi as it is. */
void aic15d4_register(struct rwnx_hw *hw)
{
	int err;

	if (testmode != FW_RFTEST_MODE)
		return;
	mutex_init(&radio.lock);
	spin_lock_init(&radio.qlock);
	init_waitqueue_head(&radio.readable);
	init_waitqueue_head(&radio.acked);
	radio.hw = hw;
	err = misc_register(&aic15d4_dev);
	if (err) {
		dev_err(hw->dev, "aic15d4: registering /dev/%s: %d\n", aic15d4_dev.name, err);
		radio.hw = NULL;
	}
}

/* From the full driver before it lets go of the chip. An open session ends with -ENODEV. */
void aic15d4_unregister(void)
{
	if (!radio.hw)
		return;
	misc_deregister(&aic15d4_dev);
	mutex_lock(&radio.lock);
	if (radio.open && !radio.err)
		end_session(&radio, -ENODEV, "the driver let go of the chip");
	mutex_unlock(&radio.lock);
	stop_poller(&radio);
	mutex_lock(&radio.lock);
	radio.hw = NULL;
	mutex_unlock(&radio.lock);
}
