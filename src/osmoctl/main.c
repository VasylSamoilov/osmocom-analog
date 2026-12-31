/* osmo-ctl: read and change a running program over its control socket (docs/CONTROL.md) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <dirent.h>
#include <getopt.h>
#include <math.h>
#include <signal.h>
#include <time.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include "../libcontrol/control.h"
#include "../libcontrol/json.h"
#include "../libcontrol/stream.h"

#define TIMEOUT	5	/* for an answer (s) */

static int raw;
static int sock = -1;
static char *line;
static size_t line_len, line_size;	/* received, the memory */
static size_t line_used;		/* of the line given out last, with its end */
static json_node_t *nodes;
static int passed_fd = -1;		/* the descriptor that came last */
static volatile sig_atomic_t stop;

static void print_help(const char *name)
{
	printf("Usage: %s [options] <program> <command> ...\n", name);
	printf("       %s                               the running programs\n\n", name);
	printf("Commands:\n");
	printf(" hello                                  program, version, kind, limits, components\n");
	printf(" list [<address>]                       what can be read, set and done\n");
	printf(" get [<address>]                        one value, or all below a path\n");
	printf(" set <component>.<setting> <value>\n");
	printf(" set <component> <setting>=<value> ...  several as one change\n");
	printf(" do <component>.<action> [<argument>=<value> ...]\n");
	printf(" watch [<address> [<seconds>]]          the values, then every change; at most\n");
	printf("                                        this often (default = 0.1)\n");
	printf(" history [<address>]                    the last events, 100 of each kind at most\n");
	printf(" stream <component>.<stream> [<seconds>]\n");
	printf("                                        the samples to standard output, float; the\n");
	printf("                                        channels of a frame follow each other\n");
	printf(" send <component>.<stream> <file>       a file of such samples to the program, at the\n");
	printf("                                        rate of the stream\n");
	printf(" raw                                    requests from standard input, answers as sent\n\n");
	printf("<program> is the name of a socket in $XDG_RUNTIME_DIR/osmocom without .sock, the path\n");
	printf("of a socket, or tcp:<address>:<port>. Over TCP the program asks for its secret: it is\n");
	printf("read from $XDG_RUNTIME_DIR/osmocom/" CONTROL_SECRET_FILE ", or from the file that the\n");
	printf("environment variable OSMO_CONTROL_SECRET names.\n\n");
	printf("Options:\n");
	printf(" -h --help      This help\n");
	printf(" -j --json      Print the answers as they were sent\n\n");
	printf("Exit status: 0 done, 1 refused, 2 no connection or a wrong command line.\n");
}

static void runtime_dir(char *dir, size_t len)
{
	const char *base = getenv("XDG_RUNTIME_DIR");

	if (base && base[0] == '/')
		snprintf(dir, len, "%s/osmocom", base);
	else if (getuid() == 0)
		snprintf(dir, len, "/run/osmocom");
	else
		snprintf(dir, len, "/run/user/%u/osmocom", (unsigned int)getuid());
}

/* 0 or -errno */
static int connect_to(const char *where)
{
	struct timeval timeout = { TIMEOUT, 0 };
	int rc;

	if (!strncmp(where, "tcp:", 4)) {
		struct sockaddr_in a = { .sin_family = AF_INET };
		const char *colon = strrchr(where + 4, ':');
		char address[32];

		if (!colon || (size_t)(colon - where - 4) >= sizeof(address))
			return -EINVAL;
		snprintf(address, sizeof(address), "%.*s", (int)(colon - where - 4), where + 4);
		a.sin_port = htons(atoi(colon + 1));
		if (inet_pton(AF_INET, address, &a.sin_addr) != 1)
			return -EINVAL;
		sock = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
		rc = connect(sock, (struct sockaddr *)&a, sizeof(a));
	} else {
		struct sockaddr_un a = { .sun_family = AF_UNIX };
		char dir[400] = "";
		int n;

		if (!strchr(where, '/')) {
			runtime_dir(dir, sizeof(dir));
			n = snprintf(a.sun_path, sizeof(a.sun_path), "%s/%s.sock", dir, where);
		} else {
			n = snprintf(a.sun_path, sizeof(a.sun_path), "%s", where);
		}
		if (n >= (int)sizeof(a.sun_path))
			return -ENAMETOOLONG;
		sock = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
		rc = connect(sock, (struct sockaddr *)&a, sizeof(a));
	}
	if (rc < 0) {
		rc = -errno;
		close(sock);
		sock = -1;
		return rc;
	}
	setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
	return 0;
}

/* recv(), and keep a descriptor that comes with it */
static ssize_t receive(char *buff, size_t len)
{
	char control[CMSG_SPACE(sizeof(int))];
	struct iovec part = { buff, len };
	struct msghdr m = { .msg_iov = &part, .msg_iovlen = 1, .msg_control = control, .msg_controllen = sizeof(control) };
	struct cmsghdr *c;
	ssize_t n = recvmsg(sock, &m, MSG_CMSG_CLOEXEC);

	c = (n > 0) ? CMSG_FIRSTHDR(&m) : NULL;
	if (c && c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_RIGHTS) {
		if (passed_fd >= 0)
			close(passed_fd);
		memcpy(&passed_fd, CMSG_DATA(c), sizeof(int));
	}
	return n;
}

/* The next line without its end; NULL: closed, or no answer in time (errno EAGAIN) */
static char *next_line(void)
{
	char *end, *p;
	ssize_t n;

	if (line)
		memmove(line, line + line_used, line_len - line_used);
	line_len -= line_used;
	line_used = 0;
	while (!line_len || !(end = memchr(line, '\n', line_len))) {
		if (line_len == line_size) {
			line_size = line_size ? line_size * 2 : 65536;
			p = realloc(line, line_size);
			if (!p)
				exit(2);
			line = p;
		}
		n = receive(line + line_len, line_size - line_len);
		if (n < 0 && errno == EINTR)
			continue;
		if (n <= 0) {
			if (n == 0)
				errno = ECONNRESET;
			return NULL;
		}
		line_len += n;
	}
	*end = '\0';
	line_used = end - line + 1;
	return line;
}

/* 0, or a negative value: this is no JSON */
static int read_json(char *text)
{
	size_t n = json_count_nodes(text);

	free(nodes);
	nodes = calloc(n, sizeof(*nodes));
	return nodes ? json_parse(nodes, n, text) : -ENOMEM;
}

static const char *text_of(const json_node_t *object, const char *key);

/* The program says that it closes the connection; then its reason is printed */
static int is_closing(const json_node_t *message)
{
	if (strcmp(text_of(message, "event"), "closing"))
		return 0;
	fprintf(stderr, "The program closes the connection: %s.\n", text_of(message, "reason"));
	return 1;
}

/* Read a line and its JSON; with --json it is printed. NULL: message printed */
static const json_node_t *next_message(void)
{
	char *text = next_line();

	if (!text) {
		fprintf(stderr, "%s\n", (errno == EAGAIN) ? "No answer." : "The program has closed the connection.");
		return NULL;
	}
	if (raw) {
		printf("%s\n", text);
		fflush(stdout);
	}
	if (read_json(text) < 0) {
		fprintf(stderr, "The answer cannot be read, try --json.\n");
		return NULL;
	}
	return is_closing(nodes) ? NULL : nodes;
}

static int send_text(const char *text, size_t len)
{
	ssize_t n;

	while (len) {
		n = send(sock, text, len, MSG_NOSIGNAL);
		if (n < 0)
			return -errno;
		text += n;
		len -= n;
	}
	return 0;
}

static void print_value(const json_node_t *v)
{
	const json_node_t *n;

	if (v->type == JSON_OBJECT || v->type == JSON_ARRAY) {
		for (n = v->child; n; n = n->next) {
			if (n->key)
				printf("%s=", n->key);
			print_value(n);
			if (n->next)
				printf((n->type == JSON_OBJECT) ? "; " : " ");
		}
	} else if (v->type == JSON_NULL) {
		printf("-");
	} else {
		printf("%s", v->text);
	}
}

static const char *text_of(const json_node_t *object, const char *key)
{
	const json_node_t *n = json_get(object, key);

	return (n && n->text) ? n->text : "";
}

/* The samples of this stream go to the program */
static int is_to_program(const json_node_t *stream)
{
	return !strcmp(text_of(stream, "direction"), "to_program");
}

/* A moment (seconds since 1970) as local date and time with ms; "-" if it is no number */
static const char *moment_text(const char *seconds)
{
	static char text[40];
	char *end;
	double t = strtod(seconds, &end);
	time_t s = (time_t)floor(t);
	struct tm tm;
	size_t n;

	if (end == seconds || *end || !isfinite(t) || !localtime_r(&s, &tm))
		return "-";
	n = strftime(text, sizeof(text), "%Y-%m-%d %H:%M:%S", &tm);
	snprintf(text + n, sizeof(text) - n, ".%03d", (int)((t - floor(t)) * 1000.0 + 0.5) % 1000);
	return text;
}

/* Over TCP the first request carries the secret. 0, or -errno with a message printed */
static int send_secret(void)
{
	const char *file = getenv("OSMO_CONTROL_SECRET");
	char path[512], secret[CONTROL_SECRET_LEN + 1] = "", request[CONTROL_SECRET_LEN + 40], *answer;
	FILE *fp;
	int len;

	if (!file) {
		runtime_dir(path, sizeof(path) - sizeof(CONTROL_SECRET_FILE) - 1);
		strcat(path, "/" CONTROL_SECRET_FILE);
		file = path;
	}
	fp = fopen(file, "r");
	len = fp ? (int)fread(secret, 1, CONTROL_SECRET_LEN, fp) : 0;
	if (fp)
		fclose(fp);
	if (len != CONTROL_SECRET_LEN || strspn(secret, "0123456789abcdef") != CONTROL_SECRET_LEN) {
		fprintf(stderr, "No secret of the program in %s (OSMO_CONTROL_SECRET names another file).\n", file);
		return -EACCES;
	}
	len = snprintf(request, sizeof(request), "{\"op\":\"hello\",\"secret\":\"%s\"}\n", secret);
	answer = (send_text(request, len) == 0) ? next_line() : NULL;
	len = answer ? read_json(answer) : -1;
	if (len == 0 && is_closing(nodes))
		return -EACCES;
	if (len < 0 || strcmp(text_of(nodes, "ok"), "true")) {
		fprintf(stderr, "The program does not take the secret of %s.\n", file);
		return -EACCES;
	}
	return 0;
}

static void print_item(const char *path, const json_node_t *n, int setting)
{
	const json_node_t *v;

	printf("  %s%s%s", path, path[0] ? "." : "", text_of(n, "name"));
	if (!json_get(n, "type")) {
		printf("\n");
		return;
	}
	printf("  (%s%s%s", text_of(n, "type"), text_of(n, "unit")[0] ? ", " : "", text_of(n, "unit"));
	if (json_get(n, "min"))
		printf(", %s .. %s", text_of(n, "min"), text_of(n, "max"));
	if ((v = json_get(n, "choices"))) {
		printf(": ");
		print_value(v);
	}
	if (json_get(n, "pattern"))
		printf(", %s", text_of(n, "pattern"));
	if (json_get(n, "required"))
		printf(", required");
	else if (setting && json_get(n, "default"))
		printf(", default = %s", text_of(n, "default"));
	if (json_get(n, "apply") && strcmp(text_of(n, "apply"), "live"))
		printf(", %s", text_of(n, "apply"));
	if (!strcmp(text_of(n, "ticks"), "true"))
		printf(", ticks");
	printf(")\n");
}

static void print_help_text(const json_node_t *n)
{
	if (text_of(n, "help")[0])
		printf("      %s\n", text_of(n, "help"));
}

static void print_list(const json_node_t *answer)
{
	const json_node_t *list = json_get(answer, "components"), *c, *n, *a, *part;
	const char *path;

	for (c = list ? list->child : NULL; c; c = c->next) {
		path = text_of(c, "path");
		printf("%s%s%s\n", path, text_of(c, "help")[0] ? ": " : "", text_of(c, "help"));
		if ((part = json_get(c, "settings")))
			printf(" settings\n");
		for (n = part ? part->child : NULL; n; n = n->next) {
			print_item(path, n, 1);
			print_help_text(n);
		}
		if ((part = json_get(c, "status")))
			printf(" status\n");
		for (n = part ? part->child : NULL; n; n = n->next) {
			print_item(path, n, 0);
			print_help_text(n);
		}
		if ((part = json_get(c, "actions")))
			printf(" actions\n");
		for (n = part ? part->child : NULL; n; n = n->next) {
			print_item(path, n, 0);
			print_help_text(n);
			for (a = json_get(n, "args") ? json_get(n, "args")->child : NULL; a; a = a->next) {
				printf("    ");
				print_item("", a, 1);
			}
			for (a = json_get(n, "result") ? json_get(n, "result")->child : NULL; a; a = a->next) {
				printf("    result");
				print_item("", a, 0);
			}
		}
		if ((part = json_get(c, "events")))
			printf(" events\n");
		for (n = part ? part->child : NULL; n; n = n->next) {
			print_item(path, n, 0);
			print_help_text(n);
			for (a = json_get(n, "values") ? json_get(n, "values")->child : NULL; a; a = a->next) {
				printf("    ");
				print_item("", a, 0);
			}
		}
		if ((part = json_get(c, "streams")))
			printf(" streams\n");
		for (n = part ? part->child : NULL; n; n = n->next) {
			printf("  %s.%s  (%s channel%s, %s per second%s%s%s)\n", path, text_of(n, "name"), text_of(n, "channels"),
			       strcmp(text_of(n, "channels"), "1") ? "s" : "", text_of(n, "rate"), text_of(n, "unit")[0] ? ", " : "", text_of(n, "unit"),
			       is_to_program(n) ? ", to the program" : "");
			print_help_text(n);
		}
	}
}

/* What has happened: the time, the address and the values */
static void print_happened(const json_node_t *event)
{
	printf("%s  %s  ", moment_text(text_of(event, "t")), text_of(event, "addr"));
	print_value(json_get(event, "values"));
	printf("\n");
}

static int print_answer(const json_node_t *answer)
{
	const json_node_t *n, *v;

	if (strcmp(text_of(answer, "ok"), "true")) {
		if (!raw)
			fprintf(stderr, "%s: %s\n", text_of(answer, "error"), text_of(answer, "reason"));
		return 1;
	}
	if (raw)
		return 0;
	if (json_get(answer, "program")) {
		printf("%s %s, protocol %s, process %s\n", text_of(answer, "program"), text_of(answer, "version"),
		       text_of(answer, "protocol"), text_of(answer, "pid"));
		printf("kind %s, root %s, has", text_of(answer, "kind"), *text_of(answer, "root") ? text_of(answer, "root") : "none");
		for (n = json_get(answer, "has") ? json_get(answer, "has")->child : NULL; n; n = n->next)
			printf(" %s", n->text);
		printf("%s\nlimits", (json_get(answer, "has") && json_get(answer, "has")->child) ? "" : " none of the shared tables");
		for (n = json_get(answer, "limits") ? json_get(answer, "limits")->child : NULL; n; n = n->next)
			printf(" %s %s", n->key, n->text);
		printf("\n");
		for (n = json_get(answer, "components") ? json_get(answer, "components")->child : NULL; n; n = n->next)
			printf(" %s\n", n->text);
	} else if (json_get(answer, "components")) {
		print_list(answer);
	}
	for (n = json_get(answer, "events") ? json_get(answer, "events")->child : NULL; n; n = n->next)
		print_happened(n);
	if ((v = json_get(answer, "value"))) {
		print_value(v);
		printf("\n");
	}
	for (n = json_get(answer, "values") ? json_get(answer, "values")->child : NULL; n; n = n->next) {
		printf("%s = ", n->key);
		print_value(n);
		printf("\n");
	}
	if ((v = json_get(answer, "result"))) {
		print_value(v);
		printf("\n");
	}
	for (n = json_get(answer, "notice") ? json_get(answer, "notice")->child : NULL; n; n = n->next)
		fprintf(stderr, "%s\n", n->text);
	if (!strcmp(text_of(answer, "applied"), "unchanged"))
		fprintf(stderr, "Nothing has changed.\n");
	return 0;
}

/* Print events until the program ends or the user stops */
static int watch(void)
{
	struct timeval forever = { 0, 0 };
	const json_node_t *n;
	char *text;

	setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &forever, sizeof(forever));
	while ((text = next_line())) {
		if (raw) {
			printf("%s\n", text);
		} else if (read_json(text) == 0) {
			n = nodes;
			if (is_closing(n))
				return 2;
			if (!strcmp(text_of(n, "event"), "synced")) {
				printf("--\n");
			} else if (!strcmp(text_of(n, "event"), "happened")) {
				print_happened(n);
			} else {
				printf("%s  %s", moment_text(text_of(n, "t")), text_of(n, "addr"));
				if (json_get(n, "value")) {
					printf(" = ");
					print_value(json_get(n, "value"));
				} else if (json_get(n, "values")) {
					printf("  added  ");
					print_value(json_get(n, "values"));
				} else {
					printf("  %s", text_of(n, "event"));
				}
				printf("\n");
			}
		}
		fflush(stdout);
	}
	fprintf(stderr, "The program has closed the connection.\n");
	return 2;
}

static void on_signal(int sig)
{
	(void)sig;
	stop = 1;
}

/* The program has ended, or the component of the stream */
static int stream_ended(void)
{
	char text[4096];
	ssize_t n = recv(sock, text, sizeof(text), MSG_DONTWAIT);

	return n >= 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR);
}

static void print_format(const json_node_t *stream, int channels)
{
	fprintf(stderr, "%s frames per second, %d channel%s, float%s%s\n", text_of(stream, "rate"), channels, (channels == 1) ? "" : "s",
		text_of(stream, "unit")[0] ? ", " : "", text_of(stream, "unit"));
}

/* The exit status */
static int copy_result(unsigned long long all, unsigned long long lost, int failed, int early)
{
	fprintf(stderr, "%llu frames, %llu lost\n", all, lost);
	if (failed)
		fprintf(stderr, "Standard output cannot be written.\n");
	else if (early)
		fprintf(stderr, "The stream has ended before.\n");
	return (failed || early) ? 2 : 0;
}

/* Write the samples to standard output, all frames of so many seconds (0: until the end) */
static int copy_stream(const json_node_t *answer, double seconds)
{
	const struct timespec pause = { 0, 10000000 };
	const json_node_t *stream = json_get(answer, "stream");
	unsigned long long left, all = 0;
	stream_reader_t r;
	float *frames;
	size_t max, n;
	int rc, ended = 0, failed = 0;

	if (!stream || passed_fd < 0 || (rc = stream_reader_open(&r, passed_fd)) < 0) {
		fprintf(stderr, "The answer has no stream that can be read.\n");
		return 2;
	}
	close(passed_fd);
	passed_fd = -1;
	print_format(stream, r.channels);
	left = (seconds > 0.0) ? (unsigned long long)(seconds * r.rate + 0.5) : ~0ULL;
	max = 16384 / r.channels + 1;
	frames = malloc(max * r.channels * sizeof(*frames));
	signal(SIGINT, on_signal);
	signal(SIGTERM, on_signal);
	signal(SIGPIPE, SIG_IGN);
	while (frames && left && !stop && !failed) {
		n = stream_read(&r, frames, (left < max) ? left : max);
		if (n) {
			failed = (fwrite(frames, r.channels * sizeof(*frames), n, stdout) != n);
			all += n;
			left -= n;
		} else if (ended) {
			break;
		} else {
			/* what was written before the end is still read */
			ended = stream_ended();
			if (!ended) {
				fflush(stdout);
				nanosleep(&pause, NULL);
			}
		}
	}
	if (fflush(stdout) != 0)
		failed = 1;
	rc = copy_result(all, r.lost, failed || !frames, ended && left && seconds > 0.0);
	free(frames);
	stream_reader_close(&r);
	return rc;
}

/* The next bytes of the connection, those first that came with the answer. 0, -1: closed or stopped */
static int read_bytes(void *data, size_t len)
{
	char *to = data;
	size_t have = line_len - line_used;
	ssize_t n;

	if (have > len)
		have = len;
	memcpy(to, line + line_used, have);
	line_used += have;
	for (len -= have, to += have; len; len -= n, to += n) {
		n = recv(sock, to, len, 0);
		if (n < 0 && !stop && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
			n = 0;
		else if (n <= 0)
			return -1;
	}
	return 0;
}

/* As copy_stream() over TCP, where the samples come in chunks on the connection */
static int copy_chunks(const json_node_t *answer, double seconds)
{
	const json_node_t *stream = json_get(answer, "stream");
	const int channels = stream ? atoi(text_of(stream, "channels")) : 0;
	unsigned long long left, n, all = 0, lost = 0;
	uint64_t next = 0;
	stream_chunk_t head;
	char *data = NULL, *p;
	size_t size = 0;
	int ended, failed = 0, begun = 0;

	if (channels < 1) {
		fprintf(stderr, "The answer has no stream that can be read.\n");
		return 2;
	}
	print_format(stream, channels);
	left = (seconds > 0.0) ? (unsigned long long)(seconds * atoi(text_of(stream, "rate")) + 0.5) : ~0ULL;
	signal(SIGINT, on_signal);
	signal(SIGTERM, on_signal);
	signal(SIGPIPE, SIG_IGN);
	while (left && !stop && !failed && read_bytes(&head, sizeof(head)) == 0) {
		if (head.bytes != (uint64_t)head.frames * channels * sizeof(float))
			break;
		if (head.bytes > size) {
			p = realloc(data, head.bytes);
			if (!p)
				break;
			data = p;
			size = head.bytes;
		}
		if (read_bytes(data, head.bytes) < 0)
			break;
		if (begun)
			lost += head.number - next;
		begun = 1;
		next = head.number + head.frames;
		n = (head.frames < left) ? head.frames : left;
		failed = (fwrite(data, channels * sizeof(float), n, stdout) != n || fflush(stdout) != 0);
		all += n;
		left -= n;
	}
	free(data);
	ended = (left && !stop && !failed);
	return copy_result(all, lost, failed, ended && seconds > 0.0);
}

#define SEND_FRAMES	2048		/* at once at most */
#define SEND_CHANNELS	7		/* of a stream at most: so many frames fit into a chunk */
#define SEND_STEP	0.01		/* s */
#define SEND_LATE	0.5		/* after a longer stop the pace starts anew (s) */
#define NANOSECONDS	1e9		/* of a second */
#define SEND_REST	0.05		/* the program looks at the memory this often at least (s) */

/* Where the samples go: to the memory, or over TCP */
typedef struct sink {
	stream_writer_t	w;		/* without a header: over TCP */
	uint64_t	number;		/* of the next frame */
	int		channels, rate;
} sink_t;

/* 0 or -errno */
static int put_frames(sink_t *sink, const float *frames, size_t n)
{
	char chunk[STREAM_CHUNK_MAX];

	if (sink->w.header) {
		stream_write(&sink->w, frames, n);
		return 0;
	}
	n = stream_chunk_make(chunk, sink->number, frames, n, sink->channels);
	return send_text(chunk, n);
}

/* 0 or -1: the answer has no stream to write to */
static int open_sink(sink_t *sink, const json_node_t *stream, int tcp)
{
	int rc = -1;

	memset(sink, 0, sizeof(*sink));
	if (tcp) {
		sink->channels = (int)strtol(text_of(stream, "channels"), NULL, 0);
		sink->rate = (int)strtol(text_of(stream, "rate"), NULL, 0);
	} else if (passed_fd >= 0) {
		rc = stream_writer_attach(&sink->w, passed_fd, &sink->rate);
		sink->channels = sink->w.channels;
		close(passed_fd);
		passed_fd = -1;
		if (rc < 0)
			return -1;
	}
	return (sink->rate > 0 && sink->channels > 0 && sink->channels <= SEND_CHANNELS) ? 0 : -1;
}

static double seconds_now(void)
{
	struct timespec time_now;

	clock_gettime(CLOCK_MONOTONIC, &time_now);
	return (double)time_now.tv_sec + (double)time_now.tv_nsec / NANOSECONDS;
}

/* The frames of the file at their pace. Returns the exit status */
static int send_frames(sink_t *sink, FILE *file)
{
	const struct timespec pause = { 0, (long)(SEND_STEP * NANOSECONDS) }, rest = { 0, (long)(SEND_REST * NANOSECONDS) };
	const size_t frame = sink->channels * sizeof(float);
	float *frames = malloc(SEND_FRAMES * frame);
	const long late = (long)(SEND_LATE * sink->rate);
	double begun = seconds_now();
	size_t n;
	long due;
	int ended = 0;

	while (frames && !feof(file) && !ferror(file) && !stop && !ended) {
		due = (long)((seconds_now() - begun) * sink->rate - (double)sink->number);
		if (due > late) {
			begun = seconds_now() - (double)sink->number / sink->rate;
			due = 0;
		}
		if (due > 0) {
			n = fread(frames, frame, (due < SEND_FRAMES) ? due : SEND_FRAMES, file);
			ended = n && put_frames(sink, frames, n) < 0;
			sink->number += n;
		}
		if (due <= SEND_FRAMES)
			nanosleep(&pause, NULL);
		ended |= stream_ended();
	}
	free(frames);
	nanosleep(&rest, NULL);
	fprintf(stderr, "%llu frames sent\n", (unsigned long long)sink->number);
	if (ferror(file))
		fprintf(stderr, "The file cannot be read.\n");
	else if (ended)
		fprintf(stderr, "The stream has ended before.\n");
	return (ferror(file) || ended || !frames) ? 2 : 0;
}

static int send_stream(const json_node_t *stream, const char *name, int tcp)
{
	const struct timeval timeout = { TIMEOUT, 0 };
	const int on = 1;
	FILE *file;
	sink_t sink;
	int rc;

	if (open_sink(&sink, stream, tcp) < 0) {
		fprintf(stderr, "The answer has no stream that can be written.\n");
		return 2;
	}
	file = fopen(name, "rb");
	if (!file) {
		fprintf(stderr, "%s: %s\n", name, strerror(errno));
		stream_writer_close(&sink.w);
		return 2;
	}
	print_format(stream, sink.channels);
	setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
	/* a chunk does not wait for the acknowledgement of the one before */
	if (tcp)
		setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &on, sizeof(on));
	signal(SIGINT, on_signal);
	signal(SIGTERM, on_signal);
	rc = send_frames(&sink, file);
	fclose(file);
	stream_writer_close(&sink.w);
	return rc;
}

/* End the connection and wait until the program has done so too: then another client can have the stream */
static void give_back(void)
{
	char text[4096];

	shutdown(sock, SHUT_WR);
	while (recv(sock, text, sizeof(text), 0) > 0)
		;
}

/* Samples to standard output, or from the file of this name. Returns the exit status */
static int run_stream(const json_node_t *answer, const char *name, double seconds, int tcp)
{
	const json_node_t *stream = json_get(answer, "stream");
	int rc = 2;

	if (!stream || !is_to_program(stream)) {
		if (!name)
			return tcp ? copy_chunks(answer, seconds) : copy_stream(answer, seconds);
		fprintf(stderr, "This stream comes from the program, see the command stream.\n");
		return rc;
	}
	if (name)
		rc = send_stream(stream, name, tcp);
	else
		fprintf(stderr, "This stream goes to the program, see the command send.\n");
	give_back();
	return rc;
}

/* Lines from standard input as requests, one answer for each */
static int run_raw(void)
{
	char *request = NULL;
	size_t size = 0;
	ssize_t len;

	raw = 1;
	while ((len = getline(&request, &size, stdin)) > 0) {
		/* there is no answer to an empty line */
		if (strspn(request, "\r\n") == (size_t)len)
			continue;
		if (send_text(request, len) < 0 || (request[len - 1] != '\n' && send_text("\n", 1) < 0) || !next_message()) {
			free(request);
			return 2;
		}
	}
	free(request);
	return 0;
}

/* The programs that have a socket in the runtime directory */
static int show_programs(void)
{
	char dir[400], path[700];
	struct dirent **names;
	const json_node_t *answer;
	int n, i, found = 0;
	size_t len;

	runtime_dir(dir, sizeof(dir));
	n = scandir(dir, &names, NULL, alphasort);
	for (i = 0; i < n; i++) {
		len = strlen(names[i]->d_name);
		if (len > 5 && !strcmp(names[i]->d_name + len - 5, ".sock")) {
			snprintf(path, sizeof(path), "%s/%s", dir, names[i]->d_name);
			line_len = line_used = 0;
			if (connect_to(path) == 0) {
				names[i]->d_name[len - 5] = '\0';
				if (send_text("{\"op\":\"hello\"}\n", 15) == 0 && (answer = next_message()) && !raw)
					printf("%-24s %s %s, process %s\n", names[i]->d_name, text_of(answer, "program"),
					       text_of(answer, "version"), text_of(answer, "pid"));
				close(sock);
				found++;
			}
		}
		free(names[i]);
	}
	if (n >= 0)
		free(names);
	if (!found)
		fprintf(stderr, "No program with a control socket in %s.\n", dir);
	return found ? 0 : 1;
}

/* "<name>=<value>" arguments as the members of an object */
static int add_pairs(json_out_t *out, const char *key, char **argv, int argc)
{
	char *eq;
	int i;

	json_open(out, key, '{');
	for (i = 0; i < argc; i++) {
		eq = strchr(argv[i], '=');
		if (!eq || eq == argv[i]) {
			fprintf(stderr, "'%s': <name>=<value> expected\n", argv[i]);
			return -EINVAL;
		}
		*eq = '\0';
		json_string(out, argv[i], eq + 1);
	}
	json_close(out, '}');
	return 0;
}

int main(int argc, char *argv[])
{
	static const struct option options[] = {
		{ "help", no_argument, NULL, 'h' },
		{ "json", no_argument, NULL, 'j' },
		{ NULL, 0, NULL, 0 }
	};
	json_out_t out = { 0 };
	const json_node_t *answer;
	const char *name = argv[0], *command, *addr;
	const char *file = NULL;
	char *end;
	double every, seconds = 0.0;
	int c, rc;

	while ((c = getopt_long(argc, argv, "+hj", options, NULL)) >= 0) {
		if (c == 'h') {
			print_help(name);
			return 0;
		}
		if (c != 'j')
			return 2;
		raw = 1;
	}
	argc -= optind;
	argv += optind;
	if (argc == 0)
		return show_programs();
	if (argc == 1) {
		fprintf(stderr, "A command is missing, see --help.\n");
		return 2;
	}
	command = argv[1];
	addr = (argc > 2) ? argv[2] : NULL;

	json_open(&out, NULL, '{');
	json_string(&out, "op", !strcmp(command, "watch") ? "subscribe" : !strcmp(command, "send") ? "stream" : command);
	if (addr)
		json_string(&out, "addr", addr);
	rc = 0;
	if (!strcmp(command, "hello") || !strcmp(command, "raw")) {
		if (argc != 2)
			rc = -EINVAL;
	} else if (!strcmp(command, "list") || !strcmp(command, "get") || !strcmp(command, "history")) {
		if (argc > 3)
			rc = -EINVAL;
	} else if (!strcmp(command, "set") && argc == 4 && strchr(addr, '.')) {
		json_string(&out, "value", argv[3]);
	} else if (!strcmp(command, "set") && argc >= 4 && !strchr(addr, '.')) {
		rc = add_pairs(&out, "values", argv + 3, argc - 3);
	} else if (!strcmp(command, "do") && argc >= 3) {
		rc = add_pairs(&out, "args", argv + 3, argc - 3);
	} else if (!strcmp(command, "watch") && argc <= 4) {
		if (argc == 4) {
			every = strtod(argv[3], &end);
			if (end == argv[3] || *end || !(every >= 0.0))
				rc = -EINVAL;
			json_number(&out, "every", every);
		}
	} else if (!strcmp(command, "stream") && (argc == 3 || argc == 4)) {
		if (argc == 4) {
			seconds = strtod(argv[3], &end);
			if (end == argv[3] || *end || !(seconds > 0.0))
				rc = -EINVAL;
		}
		if (raw || isatty(STDOUT_FILENO)) {
			fprintf(stderr, "Standard output has the samples: send it to a file or a program, without --json.\n");
			return 2;
		}
	} else if (!strcmp(command, "send") && argc == 4) {
		file = argv[3];
	} else {
		rc = -EINVAL;
	}
	json_close(&out, '}');
	json_newline(&out);
	if (rc < 0 || out.nomem) {
		fprintf(stderr, "Wrong command, see --help.\n");
		return 2;
	}

	rc = connect_to(argv[0]);
	if (rc < 0) {
		fprintf(stderr, "No connection to %s: %s\n", argv[0], strerror(-rc));
		return 2;
	}
	if (!strncmp(argv[0], "tcp:", 4) && send_secret() < 0) {
		rc = 2;
	} else if (!strcmp(command, "raw")) {
		rc = run_raw();
	} else {
		rc = send_text(out.text, out.len);
		/* a program that closes the connection at once has still written why */
		answer = next_message();
		if (rc < 0 || !answer)
			rc = 2;
		else
			rc = print_answer(answer);
		if (rc == 0 && !strcmp(command, "watch"))
			rc = watch();
		else if (rc == 0 && (file || !strcmp(command, "stream")))
			rc = run_stream(answer, file, seconds, !strncmp(argv[0], "tcp:", 4));
	}
	json_free(&out);
	free(line);
	free(nodes);
	close(sock);
	return rc;
}
