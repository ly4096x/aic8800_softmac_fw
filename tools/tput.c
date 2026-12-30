/* SPDX-License-Identifier: MIT */
/*
 * tput: the board's end of a TCP throughput test (tools/tput.py is the other).
 *
 *   tput <listen address> [port]        (default port 5210)
 *
 * Serves one connection at a time. The client's first 2 bytes say what to do:
 *   'D' <seconds>   the client sends for <seconds>: we count what arrives and
 *                   answer "<bytes> <microseconds>\n" when it closes its side
 *   'U' <seconds>   we send for <seconds>, then close
 *   'V' <seconds>   and a third byte, Mbit/s: in 30 bursts
 *                   a second that make that rate together, then close
 * So 'D' measures the downlink to the board and 'U' the uplink from it, both
 * on a connection the host opened.
 */
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

static long long now_us(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec * 1000000LL + ts.tv_nsec / 1000;
}

int main(int argc, char **argv)
{
	static char buf[65536];
	struct sockaddr_in sa = { .sin_family = AF_INET };
	int one = 1, ls;

	if (argc < 2 || inet_pton(AF_INET, argv[1], &sa.sin_addr) != 1) {
		fprintf(stderr, "usage: %s <listen address> [port]\n", argv[0]);
		return 2;
	}
	sa.sin_port = htons(argc > 2 ? atoi(argv[2]) : 5210);
	ls = socket(AF_INET, SOCK_STREAM, 0);
	setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
	if (bind(ls, (struct sockaddr *)&sa, sizeof(sa)) < 0 || listen(ls, 1) < 0) {
		perror("bind/listen");
		return 1;
	}
	memset(buf, 0x5a, sizeof(buf));

	for (;;) {
		int fd = accept(ls, NULL, NULL);
		unsigned char cmd[2];
		long long start, total = 0;

		if (fd < 0)
			continue;
		if (recv(fd, cmd, 2, MSG_WAITALL) != 2) {
			close(fd);
			continue;
		}
		start = now_us();
		if (cmd[0] == 'D') {
			char line[64];
			ssize_t n;

			while ((n = recv(fd, buf, sizeof(buf), 0)) > 0)
				total += n;
			n = snprintf(line, sizeof(line), "%lld %lld\n", total, now_us() - start);
			send(fd, line, n, MSG_NOSIGNAL);
		} else if (cmd[0] == 'U') {
			long long end = start + cmd[1] * 1000000LL;

			while (now_us() < end) {
				/* a client that goes away mid-test must not take us with it */
				ssize_t n = send(fd, buf, sizeof(buf), MSG_NOSIGNAL);

				if (n <= 0)
					break;
				total += n;
			}
		} else if (cmd[0] == 'V' && recv(fd, cmd, 1, MSG_WAITALL) == 1) {
			size_t burst = cmd[0] * 1000000 / 8 / 30;
			long long i;

			for (i = 0; i < cmd[1] * 30LL; i++) {
				long long early = start + i * 1000000 / 30 - now_us();
				size_t left;

				if (early > 0)
					usleep(early);
				for (left = burst; left;) {
					ssize_t n = send(fd, buf, left < sizeof(buf) ? left : sizeof(buf), MSG_NOSIGNAL);

					if (n <= 0)
						goto gone;
					left -= n;
				}
			}
		}
gone:
		close(fd);
		memset(buf, 0x5a, sizeof(buf));
	}
}
