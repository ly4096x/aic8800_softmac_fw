// SPDX-License-Identifier: MIT
/*
 * prof SECONDS [HZ]: what the kernel's time goes to, on a board without perf.
 *
 * Every CPU is looked at HZ times a second (1999), by the kernel's own clock event
 * (perf_event_open(), PERF_COUNT_SW_CPU_CLOCK). Each different stack is a line,
 * "cpu<n>;<thread>;<outermost>;...;<innermost> <count>", for tools/prof.py. A CPU with
 * nothing to do is "[idle]". What runs with interrupts masked is seen where they are
 * unmasked again.
 *
 * Built with tools/board-cc. Needs root.
 */
#include <errno.h>
#include <linux/perf_event.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#define CPUS	8
#define PAGES	256		/* of a ring, a power of two */
#define DEPTH	64

struct sym {
	uint64_t addr;
	char name[56];
};

struct stack {
	uint64_t ip[DEPTH];
	uint32_t n, cpu, tid, count;
	struct stack *next;
};

struct comm {
	uint32_t tid;
	char name[32];
	struct comm *next;
};

static struct sym *syms;
static size_t nsyms;
static struct stack *table[1 << 14];
static struct comm *comms[1024];
static unsigned long samples, lost;

static int by_addr(const void *a, const void *b)
{
	const struct sym *x = a, *y = b;

	return x->addr < y->addr ? -1 : x->addr > y->addr;
}

static void read_syms(void)
{
	FILE *f = fopen("/proc/kallsyms", "r");
	char line[512], name[256], type;
	unsigned long long addr;
	size_t room = 0;

	if (!f)
		return;
	while (fgets(line, sizeof(line), f)) {
		if (sscanf(line, "%llx %c %255s", &addr, &type, name) != 3 || !addr)
			continue;
		if (type != 't' && type != 'T' && type != 'w' && type != 'W')
			continue;
		if (name[0] == '$')	/* the assembler's marks */
			continue;
		if (nsyms == room) {
			room = room ? 2 * room : 1 << 16;
			syms = realloc(syms, room * sizeof(*syms));
			if (!syms)
				exit(1);
		}
		syms[nsyms].addr = addr;
		snprintf(syms[nsyms].name, sizeof(syms[nsyms].name), "%s", name);
		nsyms++;
	}
	fclose(f);
	qsort(syms, nsyms, sizeof(*syms), by_addr);
}

static const char *sym_of(uint64_t ip)
{
	size_t lo = 0, hi = nsyms;

	while (lo < hi) {
		size_t mid = (lo + hi) / 2;

		if (syms[mid].addr <= ip)
			lo = mid + 1;
		else
			hi = mid;
	}
	return lo ? syms[lo - 1].name : "[unknown]";
}

/* While it runs: a thread that has gone has no name any more. */
static struct comm *comm_of(uint32_t tid)
{
	struct comm **c = &comms[tid % 1024];
	char path[64];
	FILE *f;

	for (; *c; c = &(*c)->next)
		if ((*c)->tid == tid)
			return *c;
	*c = calloc(1, sizeof(**c));
	if (!*c)
		exit(1);
	(*c)->tid = tid;
	snprintf((*c)->name, sizeof((*c)->name), "[%u]", tid);
	snprintf(path, sizeof(path), "/proc/%u/comm", tid);
	f = tid ? fopen(path, "r") : NULL;
	if (f) {
		if (fgets((*c)->name, sizeof((*c)->name), f))
			(*c)->name[strcspn((*c)->name, "\n")] = 0;
		fclose(f);
	}
	if (!tid)
		strcpy((*c)->name, "swapper");
	return *c;
}

static void take(uint32_t cpu, uint32_t tid, const uint64_t *ips, uint64_t nr, uint64_t ip)
{
	struct stack s = { .cpu = cpu, .tid = tid }, **p;
	uint64_t h = 14695981039346656037ull;
	int kernel = 0;

	for (uint64_t i = 0; i < nr && s.n < DEPTH; i++) {
		if (ips[i] >= PERF_CONTEXT_MAX) {
			kernel = ips[i] == PERF_CONTEXT_KERNEL;
			if (!kernel && ips[i] == PERF_CONTEXT_USER)
				s.ip[s.n++] = 0;	/* user space: no more than that */
			continue;
		}
		if (kernel)
			s.ip[s.n++] = ips[i];
	}
	if (!s.n)
		s.ip[s.n++] = ip;
	/* by function, not by address */
	for (uint32_t i = 0; i < s.n; i++) {
		const char *name = s.ip[i] ? sym_of(s.ip[i]) : "[user]";

		s.ip[i] = (uint64_t)(uintptr_t)name;
		h = (h ^ s.ip[i]) * 1099511628211ull;
	}
	h = (h ^ tid ^ (uint64_t)cpu << 32) * 1099511628211ull;
	comm_of(tid);
	samples++;
	for (p = &table[(h >> 20) % (1 << 14)]; *p; p = &(*p)->next) {
		if ((*p)->n == s.n && (*p)->cpu == cpu && (*p)->tid == tid &&
		    !memcmp((*p)->ip, s.ip, s.n * sizeof(s.ip[0]))) {
			(*p)->count++;
			return;
		}
	}
	*p = malloc(sizeof(s));
	if (!*p)
		exit(1);
	s.count = 1;
	**p = s;
}

static void drain(struct perf_event_mmap_page *m)
{
	uint8_t *data = (uint8_t *)m + sysconf(_SC_PAGESIZE);
	uint64_t size = PAGES * sysconf(_SC_PAGESIZE), tail = m->data_tail;
	uint64_t head = __atomic_load_n(&m->data_head, __ATOMIC_ACQUIRE);
	static uint8_t rec[65536];

	while (tail < head) {
		struct perf_event_header h;

		for (size_t i = 0; i < sizeof(h); i++)
			((uint8_t *)&h)[i] = data[(tail + i) % size];
		if (h.size < sizeof(h))
			break;
		for (size_t i = 0; i < h.size; i++)
			rec[i] = data[(tail + i) % size];
		if (h.type == PERF_RECORD_SAMPLE) {
			/* ip; pid, tid; cpu, res; nr, ips[nr] */
			uint64_t *w = (uint64_t *)(rec + sizeof(h));
			uint32_t *id = (uint32_t *)&w[1], *cpu = (uint32_t *)&w[2];

			take(cpu[0], id[1], &w[4], w[3], w[0]);
		} else if (h.type == PERF_RECORD_LOST) {
			lost += ((uint64_t *)(rec + sizeof(h)))[1];
		}
		tail += h.size;
	}
	__atomic_store_n(&m->data_tail, tail, __ATOMIC_RELEASE);
}

int main(int argc, char **argv)
{
	double secs = argc > 1 ? atof(argv[1]) : 0;
	struct perf_event_attr a = {
		.type = PERF_TYPE_SOFTWARE, .config = PERF_COUNT_SW_CPU_CLOCK, .size = sizeof(a),
		.freq = 1, .sample_freq = argc > 2 ? atoi(argv[2]) : 1999,
		.sample_type = PERF_SAMPLE_IP | PERF_SAMPLE_TID | PERF_SAMPLE_CPU | PERF_SAMPLE_CALLCHAIN,
		.disabled = 1, .exclude_callchain_user = 0, .sample_max_stack = DEPTH - 4,
	};
	struct perf_event_mmap_page *ring[CPUS];
	struct pollfd fds[CPUS];
	struct timespec t0, t;
	int n = 0;

	if (secs <= 0) {
		fprintf(stderr, "prof SECONDS [HZ]\n");
		return 2;
	}
	read_syms();
	for (int cpu = 0; cpu < CPUS; cpu++) {
		int fd = syscall(SYS_perf_event_open, &a, -1, cpu, -1, 0);

		if (fd < 0) {
			if (errno == ENODEV || errno == EINVAL)
				break;
			perror("perf_event_open");
			return 1;
		}
		ring[n] = mmap(NULL, (PAGES + 1) * sysconf(_SC_PAGESIZE), PROT_READ | PROT_WRITE,
			       MAP_SHARED, fd, 0);
		if (ring[n] == MAP_FAILED) {
			perror("mmap");
			return 1;
		}
		fds[n++] = (struct pollfd){ .fd = fd, .events = POLLIN };
	}
	for (int i = 0; i < n; i++)
		ioctl(fds[i].fd, PERF_EVENT_IOC_ENABLE, 0);
	clock_gettime(CLOCK_MONOTONIC, &t0);
	do {
		usleep(100000);
		for (int i = 0; i < n; i++)
			drain(ring[i]);
		clock_gettime(CLOCK_MONOTONIC, &t);
	} while (t.tv_sec - t0.tv_sec + (t.tv_nsec - t0.tv_nsec) / 1e9 < secs);
	for (int i = 0; i < n; i++)
		ioctl(fds[i].fd, PERF_EVENT_IOC_DISABLE, 0);

	for (int i = 0; i < 1 << 14; i++) {
		for (struct stack *s = table[i]; s; s = s->next) {
			if (!s->tid) {
				/* idle, unless an interrupt is at work in it */
				int irq = 0;

				for (uint32_t j = 0; j < s->n; j++)
					irq |= strstr((char *)(uintptr_t)s->ip[j], "softirq") ||
					       strstr((char *)(uintptr_t)s->ip[j], "handle_irq") ||
					       strstr((char *)(uintptr_t)s->ip[j], "handle_domain_irq");
				if (!irq) {
					printf("cpu%u;[idle] %u\n", s->cpu, s->count);
					continue;
				}
			}
			printf("cpu%u;%s", s->cpu, comm_of(s->tid)->name);
			for (uint32_t j = s->n; j-- > 0;)
				printf(";%s", (char *)(uintptr_t)s->ip[j]);
			printf(" %u\n", s->count);
		}
	}
	fprintf(stderr, "%lu samples of %d CPUs, %lu lost\n", samples, n, lost);
	return 0;
}
