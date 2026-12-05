// SPDX-License-Identifier: BSD-2-Clause-Patent
// Xiaomi 13 (fuxi) live stall/CPU/memory/stack diagnostic snapshot over USB serial.
// Compiled with Mach private headers (osfmk/DEVELOPMENT/startup.o.json) by build-sheng-source-storage.py.
#include <kern/task.h>
#include <kern/thread.h>
#include <kern/simple_lock.h>
#include <kern/clock.h>
#include <kern/misc_protos.h>
#include <machine/machine_routines.h>
#include <arm/thread.h>
#include <vm/vm_map.h>
#if __has_include(<vm/vm_map_xnu.h>)
#include <vm/vm_map_xnu.h>
#endif
#include <ipc/ipc_space.h>
#include <ipc/ipc_port.h>
#include <pexpert/pexpert.h>
#include <string.h>
#if defined(__arm64e__)
#include <ptrauth.h>
#define FUXI_STRIP_PC(v) ((uint64_t)ptrauth_strip((void *)(uintptr_t)(v), ptrauth_key_return_address))
#else
#define FUXI_STRIP_PC(v) ((uint64_t)(v))
#endif

// Exact private BSD process ABI (do not mix BSD headers with Mach-private headers).
struct proc;
typedef struct proc *proc_t;
extern const char *proc_best_name(struct proc *);
extern int proc_pid(proc_t);
extern task_t proc_task(proc_t);
extern void proc_name(int pid, char *buf, int size);
extern void proc_iterate(unsigned, int (*)(proc_t, void *), void *, int (*)(proc_t, void *), void *);
extern uint64_t recount_thread_time_mach(struct thread *thread);
extern int fuxi_pref_lookup_reply(int pid, uint64_t tid, uint32_t rport, uint32_t dport,
    int *peer_pid_out, char *peer_name_out, size_t name_sz,
    uint32_t *msgid_out, uint64_t *age_ms_out);
extern void fuxi_pref_dump_recent(int pid, uint64_t tid);

#define PROC_RETURNED 0
#define PROC_ALLPROCLIST (1U << 0)
#define PROC_NOWAITTRANS (1U << 2)

#define FUXI_TOP_CPU 5
#define FUXI_TOP_MEM 5
#define FUXI_WATCHED 8
#define FUXI_PREV_SLOTS 512
#define FUXI_PREV_PROBE 8
#define FUXI_BT_FRAMES 12

static const char *const kWatchedProcs[FUXI_WATCHED] = {
	"SpringBoard",
	"backboardd",
	"InputUI",
	"kbd",
	"Spotlight",
	"Preferences",
	"MobileNotes",
	"iconservicesagent",
};

struct fuxi_prev_thr {
	uint64_t tid;
	uint64_t cpu;
	uint32_t gen;
};

struct fuxi_cpu_row {
	char name[18];
	int pid;
	uint64_t tid;
	uint64_t delta_mach;
	uint64_t pc;
	int64_t trap;
	unsigned state;
	int pri;
};

struct fuxi_mem_row {
	char name[18];
	int pid;
	uint64_t fp_bytes;
	unsigned threads;
};

struct fuxi_watch_row {
	int present;
	int pid;
	uint64_t fp_bytes;
	uint64_t proc_delta_mach;
	unsigned threads;
	unsigned running;
	unsigned slide;
	/* Main thread (first thread in task->threads) */
	int has_main;
	uint64_t main_tid;
	uint64_t main_delta_mach;
	unsigned main_state;
	int main_pri;
	unsigned main_hint;
	uint64_t main_wait_ev;
	uint64_t main_cont;
	uint64_t main_pc;
	uint64_t main_lr;
	uint64_t main_fp;
	int64_t main_trap;
	uint64_t main_opt;
	unsigned main_dest_port;
	unsigned main_rcv_port;
	int main_peer_pid;
	/* User backtrace for non-idle main thread */
	uint64_t main_image;
	unsigned bt_count;
	uint64_t bt_frames[FUXI_BT_FRAMES];
	/* Hottest non-main thread in this watched process */
	int has_hot;
	uint64_t hot_tid;
	uint64_t hot_delta_mach;
	unsigned hot_state;
	int hot_pri;
	int64_t hot_trap;
	uint64_t hot_pc;
	uint64_t hot_lr;
};

struct fuxi_snap_ctx {
	uint32_t gen;
	unsigned procs_seen;
	unsigned busy_tasks;
	struct fuxi_cpu_row top_cpu[FUXI_TOP_CPU];
	struct fuxi_mem_row top_mem[FUXI_TOP_MEM];
	struct fuxi_watch_row watched[FUXI_WATCHED];
};

static struct fuxi_prev_thr gPrevThr[FUXI_PREV_SLOTS];
static struct fuxi_snap_ctx gSnap;
static uint32_t gSnapGen;
static unsigned gSnapBusy;
static int gLastPrefDumpedPid;

static int
fuxi_user_valid(uint64_t addr, unsigned size)
{
	return addr >= 4096ULL && addr < (1ULL << 47) && size <= (1ULL << 47) - addr;
}

static unsigned
fuxi_walk_user_bt(vm_map_t map, uint64_t fp, uint64_t *out, unsigned max_frames)
{
	unsigned n = 0;
	for (; n < max_frames && fp; ++n) {
		uint64_t pair[2] = {0, 0};
		if (!fuxi_user_valid(fp, sizeof(pair)) || (fp & 15ULL)) {
			break;
		}
		if (vm_map_read_user(map, fp, pair, sizeof(pair)) != KERN_SUCCESS) {
			break;
		}
		uint64_t ret = FUXI_STRIP_PC(pair[1]);
		if (!ret || !fuxi_user_valid(ret, 4)) {
			break;
		}
		out[n] = ret;
		if (!pair[0] || pair[0] <= fp || pair[0] - fp > 1048576ULL) {
			++n;
			break;
		}
		fp = pair[0];
	}
	return n;
}

static uint64_t
prev_thr_delta(uint64_t tid, uint64_t now_cpu, uint32_t gen)
{
	struct fuxi_prev_thr *slot = NULL;
	struct fuxi_prev_thr *spare = NULL;
	for (unsigned p = 0; p < FUXI_PREV_PROBE; ++p) {
		struct fuxi_prev_thr *cand = &gPrevThr[(tid + p) & (FUXI_PREV_SLOTS - 1)];
		if (cand->tid == tid) {
			slot = cand;
			break;
		}
		if (!spare && (!cand->tid || (uint32_t)(gen - cand->gen) > 2)) {
			spare = cand;
		}
	}
	uint64_t delta = 0;
	if (slot) {
		if (now_cpu >= slot->cpu) {
			delta = now_cpu - slot->cpu;
		}
		slot->cpu = now_cpu;
		slot->gen = gen;
	} else {
		struct fuxi_prev_thr *dst = spare ? spare : &gPrevThr[tid & (FUXI_PREV_SLOTS - 1)];
		dst->tid = tid;
		dst->cpu = now_cpu;
		dst->gen = gen;
	}
	return delta;
}

static void
insert_top_cpu(struct fuxi_snap_ctx *ctx, const struct fuxi_cpu_row *row)
{
	if (!row->delta_mach) {
		return;
	}
	for (unsigned i = 0; i < FUXI_TOP_CPU; ++i) {
		if (row->delta_mach > ctx->top_cpu[i].delta_mach) {
			for (unsigned j = FUXI_TOP_CPU - 1; j > i; --j) {
				ctx->top_cpu[j] = ctx->top_cpu[j - 1];
			}
			ctx->top_cpu[i] = *row;
			return;
		}
	}
}

static void
insert_top_mem(struct fuxi_snap_ctx *ctx, const char *name, int pid, uint64_t fp_bytes, unsigned nthreads)
{
	if (!fp_bytes) {
		return;
	}
	for (unsigned i = 0; i < FUXI_TOP_MEM; ++i) {
		if (fp_bytes > ctx->top_mem[i].fp_bytes) {
			for (unsigned j = FUXI_TOP_MEM - 1; j > i; --j) {
				ctx->top_mem[j] = ctx->top_mem[j - 1];
			}
			strlcpy(ctx->top_mem[i].name, name ? name : "?", sizeof(ctx->top_mem[i].name));
			ctx->top_mem[i].pid = pid;
			ctx->top_mem[i].fp_bytes = fp_bytes;
			ctx->top_mem[i].threads = nthreads;
			return;
		}
	}
}

static int
watched_index(const char *name)
{
	if (!name) {
		return -1;
	}
	for (unsigned i = 0; i < FUXI_WATCHED; ++i) {
		if (!strcmp(name, kWatchedProcs[i])) {
			return (int)i;
		}
	}
	return -1;
}

static uint64_t
mach_to_ms(uint64_t ticks)
{
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(ticks, &ns);
	return ns / 1000000ULL;
}

static int
scan_proc(proc_t p, void *arg)
{
	struct fuxi_snap_ctx *ctx = (struct fuxi_snap_ctx *)arg;
	const char *name = proc_best_name(p);
	const int pid = proc_pid(p);
	task_t task = proc_task(p);
	if (!task) {
		return PROC_RETURNED;
	}
	++ctx->procs_seen;

	const uint64_t fp_bytes = (pid > 0) ? get_task_phys_footprint(task) : 0ULL;
	const int widx = watched_index(name);

	if (!task_lock_try(task)) {
		++ctx->busy_tasks;
		return PROC_RETURNED;
	}

	const unsigned total_thr = (unsigned)task->thread_count;
	const unsigned slide = task->task_shared_region_slide;
	ipc_space_t space = NULL;
	vm_map_t map = NULL;
	uint64_t images_addr = 0;
	if (widx >= 0) {
		if (task->itk_space) {
			space = task->itk_space;
			is_reference(space);
		}
		if (task->map) {
			map = task->map;
			vm_map_reference(map);
			images_addr = task_get_all_image_info_addr(task);
		}
	}

	struct fuxi_watch_row *wr = (widx >= 0) ? &ctx->watched[widx] : NULL;
	if (wr && !wr->present) {
		wr->present = 1;
		wr->pid = pid;
		wr->fp_bytes = fp_bytes;
		wr->threads = total_thr;
		wr->slide = slide;
		wr->main_peer_pid = -1;
	} else {
		wr = NULL;
	}

	unsigned visited = 0;
	thread_t thread;
	queue_iterate(&task->threads, thread, thread_t, task_threads) {
		if (visited++ >= 128) {
			break;
		}
		bool irq = ml_set_interrupts_enabled(false);
		if (!simple_lock_try(&thread->sched_lock, &thread_lck_grp)) {
			ml_set_interrupts_enabled(irq);
			continue;
		}
		const uint64_t tid = thread->thread_id;
		const unsigned st = (unsigned)thread->state;
		const int pri = thread->sched_pri;
		const unsigned hint = (unsigned)thread->block_hint;
		const uint64_t wait_ev = (uint64_t)thread->wait_event;
		const uint64_t cont = (uint64_t)thread->continuation;
		const uint64_t now_cpu = recount_thread_time_mach(thread);
		uint64_t pc = 0, lr = 0, fp = 0, opt = 0;
		int64_t trap = 0;
		unsigned dest_port = 0, rcv_port = 0;
		arm_saved_state_t *upcb = thread->machine.upcb;
		if (upcb && is_saved_state64(upcb)) {
			pc = FUXI_STRIP_PC((uint64_t)get_saved_state_pc(upcb));
			lr = FUXI_STRIP_PC((uint64_t)get_saved_state_lr(upcb));
			fp = (uint64_t)get_saved_state_fp(upcb);
			trap = (int64_t)get_saved_state_reg(upcb, 16);
			opt = (uint64_t)get_saved_state_reg(upcb, 1);
			dest_port = (unsigned)get_saved_state_reg(upcb, 3);
			rcv_port = (unsigned)(get_saved_state_reg(upcb, 5) >> 32);
		}
		thread_unlock(thread);
		ml_set_interrupts_enabled(irq);

		const uint64_t delta = prev_thr_delta(tid, now_cpu, ctx->gen);
		if (delta && !(st & TH_IDLE)) {
			struct fuxi_cpu_row crow;
			memset(&crow, 0, sizeof(crow));
			strlcpy(crow.name, name ? name : "?", sizeof(crow.name));
			crow.pid = pid;
			crow.tid = tid;
			crow.delta_mach = delta;
			crow.pc = pc;
			crow.trap = trap;
			crow.state = st;
			crow.pri = pri;
			insert_top_cpu(ctx, &crow);
		}

		if (wr) {
			wr->proc_delta_mach += delta;
			if ((st & TH_RUN) && !(st & TH_IDLE)) {
				++wr->running;
			}
			if (visited == 1) {
				wr->has_main = 1;
				wr->main_tid = tid;
				wr->main_delta_mach = delta;
				wr->main_state = st;
				wr->main_pri = pri;
				wr->main_hint = hint;
				wr->main_wait_ev = wait_ev;
				wr->main_cont = cont;
				wr->main_pc = pc;
				wr->main_lr = lr;
				wr->main_fp = fp;
				wr->main_trap = trap;
				wr->main_opt = opt;
				wr->main_dest_port = dest_port;
				wr->main_rcv_port = rcv_port;
			} else if (delta > wr->hot_delta_mach) {
				wr->has_hot = 1;
				wr->hot_tid = tid;
				wr->hot_delta_mach = delta;
				wr->hot_state = st;
				wr->hot_pri = pri;
				wr->hot_trap = trap;
				wr->hot_pc = pc;
				wr->hot_lr = lr;
			}
		}
	}

	task_unlock(task);

	if (wr && wr->has_main && wr->main_trap == -47 && wr->main_dest_port && space) {
		ipc_port_t port = IP_NULL;
		if (ipc_port_translate_send(space, wr->main_dest_port, &port) == KERN_SUCCESS) {
			if (ip_in_space(port, ipc_space_kernel)) {
				wr->main_peer_pid = 0;
			} else {
				wr->main_peer_pid = ipc_port_get_receiver_task_locked(port, NULL);
			}
			ip_mq_unlock(port);
		}
	}
	if (space) {
		is_release(space);
	}

	/* Walk user stack for non-idle watched UI main threads (especially stuck Preferences). */
	if (wr && wr->has_main && map && wr->main_fp && wr->main_pri > 4 &&
	    !(wr->main_trap == -47 && wr->main_opt == 0x507000806ULL) &&
	    !(widx == 7 && wr->main_trap == 410)) {
		uint64_t info[2] = {0, 0}, image[3] = {0, 0, 0};
		if (fuxi_user_valid(images_addr, sizeof(info)) &&
		    vm_map_read_user(map, images_addr, info, sizeof(info)) == KERN_SUCCESS &&
		    (unsigned)(info[0] >> 32) && fuxi_user_valid(info[1], sizeof(image)) &&
		    vm_map_read_user(map, info[1], image, sizeof(image)) == KERN_SUCCESS &&
		    fuxi_user_valid(image[0], 32)) {
			wr->main_image = image[0];
		}
		wr->bt_count = fuxi_walk_user_bt(map, wr->main_fp, wr->bt_frames, FUXI_BT_FRAMES);
	}
	if (map) {
		vm_map_deallocate(map);
	}

	insert_top_mem(ctx, name, pid, fp_bytes, total_thr);
	return PROC_RETURNED;
}

void fuxi_stall_diag_tick(unsigned sec);

void
fuxi_stall_diag_tick(unsigned sec)
{
	if (__atomic_exchange_n(&gSnapBusy, 1, __ATOMIC_ACQUIRE)) {
		return;
	}
	memset(&gSnap, 0, sizeof(gSnap));
	gSnap.gen = ++gSnapGen;
	proc_iterate(PROC_ALLPROCLIST | PROC_NOWAITTRANS, scan_proc, &gSnap, NULL, NULL);

	printf("\n[fuxi-snap t=%us] gen=%u procs=%u busy=%u\n",
	    sec, gSnap.gen, gSnap.procs_seen, gSnap.busy_tasks);

	/* Top 5 active CPU threads over the last interval (skipped on baseline gen==1) */
	if (gSnap.gen > 1) {
		for (unsigned i = 0; i < FUXI_TOP_CPU; ++i) {
			const struct fuxi_cpu_row *r = &gSnap.top_cpu[i];
			if (!r->delta_mach) {
				break;
			}
			const uint64_t ms = mach_to_ms(r->delta_mach);
			if (ms < 50) {
				break;
			}
			printf("[fuxi-top] #%u %s[%d] tid=%llu cpu=%llums st=0x%x pri=%d trap=%lld pc=0x%llx\n",
			    i + 1, r->name, r->pid, (unsigned long long)r->tid, (unsigned long long)ms,
			    r->state, r->pri, (long long)r->trap, (unsigned long long)r->pc);
		}
	}

	/* Top 5 memory processes */
	printf("[fuxi-mem]");
	for (unsigned i = 0; i < FUXI_TOP_MEM; ++i) {
		const struct fuxi_mem_row *m = &gSnap.top_mem[i];
		if (!m->fp_bytes) {
			break;
		}
		printf(" %s[%d]=%lluMB(%ut)",
		    m->name, m->pid, (unsigned long long)(m->fp_bytes >> 20), m->threads);
	}
	printf("\n");

	/* Watched UI processes: main thread + peer resolution + user stack + hot helper thread */
	for (unsigned i = 0; i < FUXI_WATCHED; ++i) {
		const struct fuxi_watch_row *w = &gSnap.watched[i];
		if (!w->present) {
			continue;
		}
		char peer_buf[20] = "-";
		if (w->main_peer_pid == 0) {
			strlcpy(peer_buf, "kernel", sizeof(peer_buf));
		} else if (w->main_peer_pid > 0) {
			proc_name(w->main_peer_pid, peer_buf, sizeof(peer_buf));
			if (!peer_buf[0]) {
				strlcpy(peer_buf, "?", sizeof(peer_buf));
			}
		}
		const uint64_t proc_ms = (gSnap.gen > 1) ? mach_to_ms(w->proc_delta_mach) : 0ULL;
		const uint64_t main_ms = (gSnap.gen > 1) ? mach_to_ms(w->main_delta_mach) : 0ULL;
		printf("[fuxi-ui] %s[%d] fp=%lluMB thr=%u run=%u dcpu=%llums slide=0x%x | main st=0x%x pri=%d cpu=%llums trap=%lld opt=0x%llx dp=0x%x rp=0x%x peer=%s[%d] hint=%u ev=0x%llx pc=0x%llx lr=0x%llx\n",
		    kWatchedProcs[i], w->pid, (unsigned long long)(w->fp_bytes >> 20),
		    w->threads, w->running, (unsigned long long)proc_ms, w->slide,
		    w->main_state, w->main_pri, (unsigned long long)main_ms,
		    (long long)w->main_trap, (unsigned long long)w->main_opt,
		    w->main_dest_port, w->main_rcv_port,
		    peer_buf, w->main_peer_pid, w->main_hint,
		    (unsigned long long)w->main_wait_ev,
		    (unsigned long long)w->main_pc, (unsigned long long)w->main_lr);

		if (i == 5 && w->main_trap == -47 && w->main_opt != 0x507000806ULL) {
			int ppid = -1;
			char pname[20] = "?";
			uint32_t msgid = 0;
			uint64_t age_ms = 0;
			const int match = fuxi_pref_lookup_reply(w->pid, w->main_tid,
			    w->main_rcv_port, w->main_dest_port, &ppid, pname, sizeof(pname),
			    &msgid, &age_ms);
			printf("[fuxi-pref-wait] Preferences[%d] match=%d rp=0x%x dp=0x%x -> peer=%s[%d] id=0x%x age=%llums\n",
			    w->pid, match, w->main_rcv_port, w->main_dest_port,
			    pname, ppid, msgid, (unsigned long long)age_ms);
			if (gLastPrefDumpedPid != w->pid) {
				gLastPrefDumpedPid = w->pid;
				fuxi_pref_dump_recent(w->pid, w->main_tid);
			}
		}

		if (w->bt_count) {
			printf("[fuxi-bt] %s[%d] img=0x%llx slide=0x%x raw:",
			    kWatchedProcs[i], w->pid, (unsigned long long)w->main_image, w->slide);
			for (unsigned f = 0; f < w->bt_count; ++f) {
				printf(" 0x%llx", (unsigned long long)w->bt_frames[f]);
			}
			printf("\n");
		}

		if (gSnap.gen > 1 && w->has_hot) {
			const uint64_t hot_ms = mach_to_ms(w->hot_delta_mach);
			if (hot_ms >= 200) {
				printf("[fuxi-ui]   %s[%d] hot tid=%llu st=0x%x pri=%d cpu=%llums trap=%lld pc=0x%llx lr=0x%llx\n",
				    kWatchedProcs[i], w->pid, (unsigned long long)w->hot_tid,
				    w->hot_state, w->hot_pri, (unsigned long long)hot_ms,
				    (long long)w->hot_trap, (unsigned long long)w->hot_pc,
				    (unsigned long long)w->hot_lr);
			}
		}
	}

	__atomic_store_n(&gSnapBusy, 0, __ATOMIC_RELEASE);
}
