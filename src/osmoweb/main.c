/* osmo-web: the bridge between browsers and the control sockets of the programs
 *
 * It serves the page files, and carries the messages of a WebSocket to the control sockets and
 * back, each with the name of its program in front. It also starts and stops programs.
 */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <time.h>
#include <unistd.h>
#include <netdb.h>
#include <sys/random.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include "../libcontrol/private.h"
#include "../libconsole/child.h"
#include "store.h"
#include "web.h"

#ifndef WEB_ROOT
#define WEB_ROOT	"/usr/local/share/osmocom-analog/www"
#endif
#define TOKEN_FILE	"web.token"
#define RADIOS_FILE	".osmocom/analog/web-radios.json"	/* below the home directory */
#define CERT_FILE	".osmocom/analog/web-tls.crt"		/* below the home directory */
#define KEY_FILE	".osmocom/analog/web-tls.key"		/* below the home directory */
#define TOKEN_BYTES	32
#define FDS_MAX		(1 + WEB_CLIENT_MAX * (1 + WEB_UPSTREAM_MAX) + CHILD_MAX)

web_config_t web_config;

static const char *listen_address = "127.0.0.1";
static const char *listen_port = "8074";
static const char *token_file;
static const char *tls_cert, *tls_key;		/* of the user, NULL: the self-signed one */
static char tls_fingerprint[TLS_FINGERPRINT_MAX];
static volatile sig_atomic_t quit;

static void print_help(const char *name)
{
	printf("Usage: %s [options]\n", name);
	printf("\nThe programs in a web browser: it serves the pages and carries their requests to\n");
	printf("the control sockets of the running programs (docs/WEB.md).\n\n");
	printf(" -h --help\n");
	printf("        This help\n");
	printf("    --listen <address>[:<port>]\n");
	printf("        Where browsers connect (default = %s:%s). An address of the\n", listen_address, listen_port);
	printf("        computer other than 127.0.0.1 lets other computers in: they need the token.\n");
	printf("    --token-file <file>\n");
	printf("        File with the token that every request must carry (default =\n");
	printf("        %s/%s). It is made with a random token and mode\n", CONTROL_PRIVATE_DIR, TOKEN_FILE);
	printf("        0600 if it is missing. A file that others can read is not taken.\n");
	printf("    --tls\n");
	printf("        Serve HTTPS instead of HTTP%s. A browser gives its microphone\n", tls_built_in() ? "" : " (not built in)");
	printf("        only to a page at 127.0.0.1 or over HTTPS. The certificate is\n");
	printf("        self-signed: each device has to accept it once. It is made at the first\n");
	printf("        start and kept in ~/%s, its key in\n", CERT_FILE);
	printf("        ~/%s.\n", KEY_FILE);
	printf("    --tls-cert <file>\n");
	printf("        Certificate of your own for --tls (PEM, with its chain if it has one).\n");
	printf("        It needs --tls-key.\n");
	printf("    --tls-key <file>\n");
	printf("        Key of the certificate given with --tls-cert (PEM, without password)\n");
	printf("    --dir <directory>\n");
	printf("        Directory of the control sockets (default = %s)\n", CONTROL_PRIVATE_DIR);
	printf("    --web-root <directory>\n");
	printf("        Directory of the page files (default = %s, or\n", WEB_ROOT);
	printf("        the directory www beside %s when that one is missing, as in the\n", name);
	printf("        source tree)\n");
	printf("    --bin-dir <directory>\n");
	printf("        Directory of the programs to start (default = where %s is)\n", name);
	printf("    --radios-file <file>\n");
	printf("        File that keeps the radios picked on the pages (default =\n");
	printf("        ~/%s). It is written with mode 0600.\n", RADIOS_FILE);
}

/* The text of an option's parameter into a field of the configuration. 0 or -1 */
static int take_text(char *to, size_t size, const char *from)
{
	if (!from || strlen(from) >= size)
		return -1;
	strcpy(to, from);
	return 0;
}

/* The command line. 0, 1: help was shown, -1: wrong */
static int handle_options(int argc, char *argv[])
{
	static char address[128];
	char *colon;
	int i, rc = 0;

	for (i = 1; i < argc && rc == 0; i++) {
		const char *value = (i + 1 < argc) ? argv[i + 1] : NULL;

		if (!strcmp(argv[i], "-h") || !strcmp(argv[i], "--help")) {
			print_help(argv[0]);
			return 1;
		} else if (!strcmp(argv[i], "--listen")) {
			rc = take_text(address, sizeof(address), value);
			colon = strrchr(address, ':');
			if (rc == 0 && colon) {
				*colon = '\0';
				listen_port = colon + 1;
			}
			listen_address = address;
		} else if (!strcmp(argv[i], "--token-file")) {
			token_file = value;
			rc = value ? 0 : -1;
		} else if (!strcmp(argv[i], "--tls")) {
			web_config.tls = 1;
			continue;
		} else if (!strcmp(argv[i], "--tls-cert")) {
			tls_cert = value;
			rc = value ? 0 : -1;
		} else if (!strcmp(argv[i], "--tls-key")) {
			tls_key = value;
			rc = value ? 0 : -1;
		} else if (!strcmp(argv[i], "--dir")) {
			rc = take_text(web_config.dir, sizeof(web_config.dir), value);
		} else if (!strcmp(argv[i], "--web-root")) {
			rc = take_text(web_config.web_root, sizeof(web_config.web_root), value);
		} else if (!strcmp(argv[i], "--bin-dir")) {
			rc = take_text(web_config.bin_dir, sizeof(web_config.bin_dir), value);
		} else if (!strcmp(argv[i], "--radios-file")) {
			rc = take_text(web_config.radios_file, sizeof(web_config.radios_file), value);
		} else {
			rc = -1;
		}
		if (rc < 0)
			fprintf(stderr, "Option '%s': not known or without its parameter, use '-h' for help.\n", argv[i]);
		i++;
	}
	return rc;
}

/* What the options for HTTPS ask for together. 0 or -1 with a message */
static int check_tls_options(void)
{
	if (!tls_cert != !tls_key) {
		fprintf(stderr, "--tls-cert and --tls-key are given together or not at all.\n");
		return -1;
	}
	if (tls_cert)
		web_config.tls = 1;
	if (web_config.tls && !tls_built_in()) {
		fprintf(stderr, "--tls: HTTPS is not built in, this osmo-web was compiled without GnuTLS.\n");
		return -1;
	}
	return 0;
}

/* The directories that no option has named */
static int default_directories(void)
{
	char exe[380] = "", *slash;
	const char *home = getenv("HOME");
	struct stat st;
	ssize_t n;

	if (!web_config.dir[0] && control_private_path(web_config.dir, sizeof(web_config.dir), NULL) < 0) {
		fprintf(stderr, "No directory of the control sockets, give --dir.\n");
		return -1;
	}
	n = readlink("/proc/self/exe", exe, sizeof(exe) - 1);
	exe[n > 0 ? n : 0] = '\0';
	slash = strrchr(exe, '/');
	if (slash)
		*slash = '\0';
	if (!web_config.web_root[0]) {
		strcpy(web_config.web_root, WEB_ROOT);
		if (stat(WEB_ROOT, &st) < 0 && exe[0])
			snprintf(web_config.web_root, sizeof(web_config.web_root), "%s/www", exe);
	}
	if (!web_config.bin_dir[0])
		strcpy(web_config.bin_dir, exe);
	if (!web_config.radios_file[0] && home && (size_t)snprintf(web_config.radios_file, sizeof(web_config.radios_file), "%s/%s", home, RADIOS_FILE) >= sizeof(web_config.radios_file))
		web_config.radios_file[0] = '\0';
	return 0;
}

/* A new token of 64 hexadecimal digits in a new file of mode 0600. 0 or -errno */
static int make_token(const char *path)
{
	unsigned char bytes[TOKEN_BYTES];
	int fd, i;

	if (getrandom(bytes, sizeof(bytes), 0) != sizeof(bytes))
		return -EIO;
	for (i = 0; i < TOKEN_BYTES; i++)
		sprintf(web_config.token + i * 2, "%02x", bytes[i]);
	fd = open(path, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0600);
	if (fd < 0)
		return -errno;
	if (write(fd, web_config.token, TOKEN_BYTES * 2) != TOKEN_BYTES * 2 || write(fd, "\n", 1) != 1) {
		close(fd);
		unlink(path);
		return -EIO;
	}
	close(fd);
	return 0;
}

/* The token from its file, which is made if it is missing. 0 or -1 with a message */
static int read_token(void)
{
	char path[500];
	struct stat st;
	ssize_t n;
	int fd, rc;

	if (token_file)
		rc = take_text(path, sizeof(path), token_file);
	else
		rc = control_private_path(path, sizeof(path), TOKEN_FILE);
	if (rc < 0) {
		fprintf(stderr, "No place for the token file, give --token-file.\n");
		return -1;
	}
	fd = open(path, O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
	if (fd < 0 && errno == ENOENT) {
		rc = make_token(path);
		if (rc < 0)
			fprintf(stderr, "The token file '%s' cannot be made: %s\n", path, strerror(-rc));
		return rc < 0 ? -1 : 0;
	}
	if (fd < 0 || fstat(fd, &st) < 0 || !S_ISREG(st.st_mode) || st.st_uid != getuid() || (st.st_mode & 077)) {
		fprintf(stderr, "The token file '%s' is not taken: it must be a file of this user that no one else can read (mode 0600).\n", path);
		if (fd >= 0)
			close(fd);
		return -1;
	}
	n = read(fd, web_config.token, sizeof(web_config.token) - 1);
	close(fd);
	web_config.token[n > 0 ? n : 0] = '\0';
	web_config.token[strcspn(web_config.token, "\r\n")] = '\0';
	if (strlen(web_config.token) < 16 || strspn(web_config.token, "0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ-_") != strlen(web_config.token)) {
		fprintf(stderr, "The token in '%s' is not taken: 16 to %d letters, digits, '-' or '_'.\n", path, HTTP_TOKEN_MAX - 1);
		return -1;
	}
	return 0;
}

/* The socket browsers connect to, or -1 with a message */
static int open_listen(void)
{
	struct addrinfo hints = { .ai_family = AF_UNSPEC, .ai_socktype = SOCK_STREAM, .ai_flags = AI_NUMERICHOST | AI_PASSIVE }, *info;
	int fd, on = 1, rc;

	rc = getaddrinfo(listen_address, listen_port, &hints, &info);
	if (rc != 0) {
		fprintf(stderr, "--listen %s:%s: %s (a numeric address and a port)\n", listen_address, listen_port, gai_strerror(rc));
		return -1;
	}
	fd = socket(info->ai_family, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
	if (fd >= 0)
		setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
	if (fd < 0 || bind(fd, info->ai_addr, info->ai_addrlen) < 0 || listen(fd, 16) < 0) {
		fprintf(stderr, "Cannot listen on %s:%s: %s\n", listen_address, listen_port, strerror(errno));
		if (fd >= 0)
			close(fd);
		fd = -1;
	}
	freeaddrinfo(info);
	return fd;
}

/* The certificate for HTTPS, that of the user or the self-signed one for the address of the socket. 0 or -1 with
 * a message */
static int prepare_tls(int listen_fd)
{
	static char cert_file[400], key_file[400];
	const char *home = getenv("HOME");
	struct sockaddr_storage address = { 0 };
	socklen_t len = sizeof(address);

	if (!tls_cert) {
		if (!home || (size_t)snprintf(cert_file, sizeof(cert_file), "%s/%s", home, CERT_FILE) >= sizeof(cert_file)
		 || (size_t)snprintf(key_file, sizeof(key_file), "%s/%s", home, KEY_FILE) >= sizeof(key_file)) {
			fprintf(stderr, "No place for the certificate, give --tls-cert and --tls-key.\n");
			return -1;
		}
		web_make_directories(cert_file);
		if (getsockname(listen_fd, (struct sockaddr *)&address, &len) < 0) {
			fprintf(stderr, "The address of --listen is not known: %s\n", strerror(errno));
			return -1;
		}
		if (tls_own_files(cert_file, key_file, (struct sockaddr *)&address, time(NULL)) < 0)
			return -1;
		tls_cert = cert_file;
		tls_key = key_file;
	}
	return tls_load(tls_cert, tls_key, tls_fingerprint);
}

static void on_signal(int sig)
{
	(void)sig;
	quit = 1;
}

static long long now_ms(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

/* What each entry of the poll list belongs to */
typedef struct fd_owner {
	web_client_t	*client;
	web_upstream_t	*up;
} fd_owner_t;

/* The poll list: the listening socket, the browsers, their programs, the outputs of children */
static int collect_fds(int listen_fd, struct pollfd *fds, fd_owner_t *owners)
{
	web_client_t *client;
	int count = 0, i, k;

	fds[count] = (struct pollfd){ .fd = listen_fd, .events = POLLIN };
	owners[count++] = (fd_owner_t){ NULL, NULL };
	for (i = 0; i < WEB_CLIENT_MAX; i++) {
		client = &web_clients[i];
		if (client->fd < 0)
			continue;
		fds[count] = (struct pollfd){ .fd = client->fd, .events = web_client_events(client) };
		owners[count++] = (fd_owner_t){ client, NULL };
		for (k = 0; k < WEB_UPSTREAM_MAX; k++) {
			if (client->up[k].fd < 0)
				continue;
			fds[count] = (struct pollfd){ .fd = client->up[k].fd, .events = (short)(POLLIN | (client->up[k].out.len ? POLLOUT : 0)) };
			owners[count++] = (fd_owner_t){ client, &client->up[k] };
		}
	}
	return count;
}

/* What poll has found for the browsers and their programs */
static void serve_fds(const struct pollfd *fds, const fd_owner_t *owners, int count)
{
	int i;

	for (i = 1; i < count; i++) {
		web_client_t *client = owners[i].client;
		web_upstream_t *up = owners[i].up;

		if (client->fd < 0 || (up ? up->fd : client->fd) != fds[i].fd)
			continue;
		if (up && (fds[i].revents & (POLLIN | POLLHUP | POLLERR)))
			web_upstream_readable(client, up);
		if (up && up->fd == fds[i].fd && (fds[i].revents & POLLOUT))
			web_upstream_writable(client, up);
		if (!up && (fds[i].revents & (POLLIN | POLLHUP | POLLERR)))
			web_client_readable(client);
	}
}

/* Output to the browsers, and the end of those that are done or have failed */
static void flush_clients(long long now)
{
	web_client_t *client;
	int i;

	for (i = 0; i < WEB_CLIENT_MAX; i++) {
		client = &web_clients[i];
		if (client->fd < 0)
			continue;
		web_client_check_time(client, now);
		if (!client->failed)
			web_client_writable(client);
		if (client->failed || (client->finish && !client->out.len))
			web_client_close(client);
	}
}

static int any_websocket(void)
{
	int i, any = 0;

	for (i = 0; i < WEB_CLIENT_MAX; i++)
		any |= web_clients[i].fd >= 0 && web_clients[i].websocket;
	return any;
}

static void main_loop(int listen_fd)
{
	static struct pollfd fds[FDS_MAX];
	static fd_owner_t owners[FDS_MAX];
	long long now, stream_at = 0, scan_at = 0;
	int count, extra, i, scan;

	while (!quit) {
		count = collect_fds(listen_fd, fds, owners);
		extra = web_bridge_fds(fds + count, FDS_MAX - count);
		if (poll(fds, (nfds_t)(count + extra), WEB_STREAM_MS) < 0 && errno != EINTR)
			break;
		if (fds[0].revents & POLLIN)
			web_client_accept(listen_fd, now_ms());
		serve_fds(fds, owners, count);
		now = now_ms();
		scan = any_websocket() && now - scan_at >= WEB_SCAN_MS;
		if (scan)
			scan_at = now;
		web_bridge_tick(scan);
		if (now - stream_at >= WEB_STREAM_MS) {
			stream_at = now;
			for (i = 0; i < WEB_CLIENT_MAX; i++) {
				if (web_clients[i].fd >= 0 && web_clients[i].websocket)
					web_upstream_streams(&web_clients[i]);
			}
		}
		flush_clients(now);
	}
}

int main(int argc, char *argv[])
{
	struct sigaction act = { .sa_handler = on_signal };
	int listen_fd, rc, i, ipv6;

	rc = handle_options(argc, argv);
	if (rc != 0)
		return rc > 0 ? 0 : 2;
	if (check_tls_options() < 0)
		return 2;
	if (default_directories() < 0 || read_token() < 0)
		return 2;
	if (web_config.radios_file[0] && web_store_load(web_config.radios_file) < 0)
		fprintf(stderr, "The file of the radios '%s' is not read; it is left as it is and the picked radios are not kept.\n", web_config.radios_file);
	signal(SIGPIPE, SIG_IGN);
	sigaction(SIGINT, &act, NULL);
	sigaction(SIGTERM, &act, NULL);
	web_clients_init();
	listen_fd = open_listen();
	if (listen_fd < 0)
		return 2;
	if (web_config.tls && prepare_tls(listen_fd) < 0) {
		tls_unload();
		close(listen_fd);
		return 2;
	}
	ipv6 = strchr(listen_address, ':') != NULL;
	printf("Open %s://%s%s%s:%s/?token=%s\n", web_config.tls ? "https" : "http", ipv6 ? "[" : "", listen_address, ipv6 ? "]" : "",
		listen_port, web_config.token);
	if (web_config.tls)
		printf("Certificate %s, SHA-256 fingerprint %s\n", tls_cert, tls_fingerprint);
	printf("Control sockets in %s, pages in %s, programs in %s, radios in %s\n", web_config.dir, web_config.web_root, web_config.bin_dir,
		web_config.radios_file[0] ? web_config.radios_file : "no file");
	fflush(stdout);
	main_loop(listen_fd);
	for (i = 0; i < WEB_CLIENT_MAX; i++) {
		if (web_clients[i].fd >= 0)
			web_client_close(&web_clients[i]);
	}
	child_stop_all();
	tls_unload();
	close(listen_fd);
	return 0;
}
