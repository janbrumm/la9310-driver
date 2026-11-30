/* SPDX-License-Identifier: MPL-2.0 */
#ifndef RFNM_RX_RAW_TRACE_H
#define RFNM_RX_RAW_TRACE_H

#include <linux/ktime.h>
#include <linux/kstrtox.h>
#include <linux/moduleparam.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

/* Optional metadata only, before USB assembly. No allocation or printk in RX.
 * Keep the start and the latest subs, with full counters even when rows wrap.
 */
#define RFNM_RX_RAW_FIRST 32
#define RFNM_RX_RAW_TAIL 128

struct rfnm_rx_raw_row {
	u64 seq, host_ns;
	u32 raw_adc, cc, size, phytimer, current_epoch, r_shift, t0;
	u32 ring_head, ring_tail, sub, usb_pending;
};

struct rfnm_rx_raw_lane {
	u64 subs, samples, source_discont, stale, cc_breaks, stamp_breaks;
	u32 epoch, shift, last_cc, expected_pt;
	bool valid;
};

struct rfnm_rx_raw_state {
	u64 count;
	struct rfnm_rx_raw_lane lane[4];
	struct rfnm_rx_raw_row first[RFNM_RX_RAW_FIRST];
	struct rfnm_rx_raw_row tail[RFNM_RX_RAW_TAIL];
};

static struct rfnm_rx_raw_state rfnm_rx_raw;
static DEFINE_SPINLOCK(rfnm_rx_raw_lock);
static bool rx_raw_trace;

/* Caller owns state. Compare the chains EVEN WHEN DISCONT is set: ordinary
 * driver validation deliberately re-anchors then, hiding the gaps we need here.
 */
static void rfnm_rx_raw_store(struct rfnm_rx_raw_state *state,
		const struct rfnm_rx_raw_row *input)
{
	struct rfnm_rx_raw_row row = *input;
	u32 adc = row.raw_adc & 0xff;
	u32 epoch = (row.raw_adc >> 16) & 0xff;
	struct rfnm_rx_raw_lane *lane;
	u64 index;

	if(adc >= 4)
		return;
	lane = &state->lane[adc];
	lane->subs++;
	lane->samples += row.size;
	if(row.raw_adc & (1u << 8))
		lane->source_discont++;
	if(epoch != (row.current_epoch & 0xff) || row.r_shift > 31) {
		lane->stale++;
		lane->valid = false;
	} else {
		if(lane->valid && lane->epoch == row.current_epoch && lane->shift == row.r_shift) {
			if(row.cc != lane->last_cc + 1)
				lane->cc_breaks++;
			if(row.phytimer != lane->expected_pt)
				lane->stamp_breaks++;
		}
		lane->valid = true;
		lane->epoch = row.current_epoch;
		lane->shift = row.r_shift;
		lane->last_cc = row.cc;
		lane->expected_pt = row.phytimer + (u32)(((u64)row.size << row.r_shift) >> 1);
	}
	index = state->count++;
	row.seq = index + 1;
	if(index < RFNM_RX_RAW_FIRST)
		state->first[index] = row;
	else
		state->tail[index % RFNM_RX_RAW_TAIL] = row;
}

static const struct rfnm_rx_raw_row *rfnm_rx_raw_at(
		const struct rfnm_rx_raw_state *state, u64 index)
{
	return index < RFNM_RX_RAW_FIRST ? &state->first[index] :
		&state->tail[index % RFNM_RX_RAW_TAIL];
}

static int rfnm_rx_raw_set(const char *value, const struct kernel_param *kp)
{
	unsigned long flags;
	bool enabled;
	int ret = kstrtobool(value, &enabled);

	if(ret)
		return ret;
	spin_lock_irqsave(&rfnm_rx_raw_lock, flags);
	if(enabled)
		memset(&rfnm_rx_raw, 0, sizeof(rfnm_rx_raw));
	WRITE_ONCE(rx_raw_trace, enabled);
	spin_unlock_irqrestore(&rfnm_rx_raw_lock, flags);
	return 0;
}

static const struct kernel_param_ops rfnm_rx_raw_ops = {
	.set = rfnm_rx_raw_set,
	.get = param_get_bool,
};
module_param_cb(rx_raw_trace, &rfnm_rx_raw_ops, &rx_raw_trace, 0644);
MODULE_PARM_DESC(rx_raw_trace,
	"Raw RX descriptor trace: write 1 to clear/enable, 0 to freeze; read debugfs rx_raw_trace");

static void rfnm_rx_raw_note(u32 raw_adc, u32 cc, u32 size, u32 phytimer,
		u32 epoch, u32 shift, u32 t0, u32 head, u32 tail, u32 sub, u32 pending)
{
	struct rfnm_rx_raw_row row;
	unsigned long flags;

	if(!READ_ONCE(rx_raw_trace))
		return;
	row = (struct rfnm_rx_raw_row) {
		.host_ns = ktime_get_ns(), .raw_adc = raw_adc, .cc = cc,
		.size = size, .phytimer = phytimer, .current_epoch = epoch,
		.r_shift = shift, .t0 = t0, .ring_head = head, .ring_tail = tail,
		.sub = sub, .usb_pending = pending,
	};
	spin_lock_irqsave(&rfnm_rx_raw_lock, flags);
	if(rx_raw_trace)
		rfnm_rx_raw_store(&rfnm_rx_raw, &row);
	spin_unlock_irqrestore(&rfnm_rx_raw_lock, flags);
}

static int rfnm_rx_raw_show(struct seq_file *s, void *unused)
{
	const struct rfnm_rx_raw_state *snapshot = s->private;
	u64 kept = min_t(u64, snapshot->count, RFNM_RX_RAW_FIRST + RFNM_RX_RAW_TAIL);
	u64 index, tail_start;
	unsigned int adc;

	seq_puts(s, "# rfnm_rx_raw_trace_v1\n");
	seq_printf(s, "# total=%llu retained=%llu omitted=%llu\n",
		(unsigned long long)snapshot->count, (unsigned long long)kept,
		(unsigned long long)(snapshot->count - kept));
	for(adc = 0; adc < 4; adc++) {
		const struct rfnm_rx_raw_lane *lane = &snapshot->lane[adc];
		seq_printf(s, "# adc=%u subs=%llu samples=%llu source_discont=%llu stale=%llu cc_breaks=%llu stamp_breaks=%llu\n",
			adc, (unsigned long long)lane->subs, (unsigned long long)lane->samples,
			(unsigned long long)lane->source_discont, (unsigned long long)lane->stale,
			(unsigned long long)lane->cc_breaks, (unsigned long long)lane->stamp_breaks);
	}
	seq_puts(s, "seq,host_ns,raw_adc,cc,size,phytimer,current_epoch,r_shift,t0,ring_head,ring_tail,sub,usb_pending\n");
	tail_start = snapshot->count > RFNM_RX_RAW_TAIL ? snapshot->count - RFNM_RX_RAW_TAIL : 0;
	for(index = 0; index < snapshot->count; index++) {
		const struct rfnm_rx_raw_row *row;

		if(index == RFNM_RX_RAW_FIRST && index < tail_start)
			index = tail_start;
		row = rfnm_rx_raw_at(snapshot, index);
		seq_printf(s, "%llu,%llu,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
			(unsigned long long)row->seq, (unsigned long long)row->host_ns,
			row->raw_adc, row->cc, row->size, row->phytimer, row->current_epoch,
			row->r_shift, row->t0, row->ring_head, row->ring_tail, row->sub, row->usb_pending);
	}
	return 0;
}

static int rfnm_rx_raw_open(struct inode *inode, struct file *file)
{
	struct rfnm_rx_raw_state *snapshot;
	unsigned long flags;
	int ret;

	snapshot = kmalloc(sizeof(*snapshot), GFP_KERNEL);
	if(!snapshot)
		return -ENOMEM;
	spin_lock_irqsave(&rfnm_rx_raw_lock, flags);
	memcpy(snapshot, &rfnm_rx_raw, sizeof(*snapshot));
	spin_unlock_irqrestore(&rfnm_rx_raw_lock, flags);
	ret = single_open(file, rfnm_rx_raw_show, snapshot);
	if(ret)
		kfree(snapshot);
	return ret;
}

static int rfnm_rx_raw_release(struct inode *inode, struct file *file)
{
	struct seq_file *s = file->private_data;

	kfree(s->private);
	return single_release(inode, file);
}

static const struct file_operations rfnm_rx_raw_fops = {
	.owner = THIS_MODULE,
	.open = rfnm_rx_raw_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = rfnm_rx_raw_release,
};
#endif
