/* osmo-ctl: read and change a running program over its control socket (docs/CONTROL.md) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <getopt.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/time.h>
#include "../libconsole/lines.h"
#include "../libconsole/print.h"
#include "../libconsole/request.h"
#include "../libconsole/socket.h"
#include "../libcontrol/control.h"
#include "../libcontrol/json.h"
#include "samples.h"

#define HELLO	"{\"op\":\"hello\"}\n"

static int raw;
static lines_t in = { .sock = -1, .passed_fd = -1 };	/* the connection */
static json_node_t *nodes;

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

static void write_text(FILE *to, const char *text)
{
	fputs(text, to);
}

/* 0 or -errno */
static int connect_to(const char *where)
{
	struct timeval timeout = { TIMEOUT, 0 };
	char dir[400];
	int sock;

	socket_dir(dir, sizeof(dir));
	sock = socket_connect(dir, where, 0);
	if (sock < 0)
		return sock;
	setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
	lines_init(&in, sock, 0);
	return 0;
}

static void disconnect(void)
{
	close(in.sock);
	lines_free(&in);
}

/* 0, or a negative value: this is no JSON */
static int read_json(char *text)
{
	size_t n = json_count_nodes(text);

	free(nodes);
	nodes = calloc(n, sizeof(*nodes));
	return nodes ? json_parse(nodes, n, text) : -ENOMEM;
}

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
	char *text = lines_next(&in);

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

/* Over TCP the first request carries the secret. 0, or -errno with a message printed */
static int send_secret(void)
{
	char file[4096], request[SOCKET_HELLO_MAX], *answer;
	int len = socket_hello(request, sizeof(request), file, sizeof(file));

	if (len < 0) {
		fprintf(stderr, "No secret of the program in %s (OSMO_CONTROL_SECRET names another file).\n", file);
		return len;
	}
	answer = (socket_send(in.sock, request, (size_t)len) == 0) ? lines_next(&in) : NULL;
	len = answer ? read_json(answer) : -1;
	if (len == 0 && is_closing(nodes))
		return -EACCES;
	if (len < 0 || strcmp(text_of(nodes, "ok"), "true")) {
		fprintf(stderr, "The program does not take the secret of %s.\n", file);
		return -EACCES;
	}
	return 0;
}

static void print_event(const print_t *to, const json_node_t *event)
{
	const json_node_t *value = json_get(event, "value"), *values = json_get(event, "values");

	if (!strcmp(text_of(event, "event"), "synced")) {
		printf("--\n");
	} else if (!strcmp(text_of(event, "event"), "happened")) {
		print_happened(to, event);
	} else {
		printf("%s  %s", moment_text(text_of(event, "t")), text_of(event, "addr"));
		if (value || values) {
			printf(value ? " = " : "  added  ");
			print_value(to, value ? value : values);
		} else {
			printf("  %s", text_of(event, "event"));
		}
		printf("\n");
	}
}

/* Print events until the program ends or the user stops */
static int watch(const print_t *to)
{
	struct timeval forever = { 0, 0 };
	char *text;

	setsockopt(in.sock, SOL_SOCKET, SO_RCVTIMEO, &forever, sizeof(forever));
	while ((text = lines_next(&in))) {
		if (raw) {
			printf("%s\n", text);
		} else if (read_json(text) == 0) {
			if (is_closing(nodes))
				return 2;
			print_event(to, nodes);
		}
		fflush(stdout);
	}
	fprintf(stderr, "The program has closed the connection.\n");
	return 2;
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
		if (socket_send(in.sock, request, (size_t)len) < 0 || (request[len - 1] != '\n' && socket_send(in.sock, "\n", 1) < 0) || !next_message()) {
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
	char dir[400], path[700], **names;
	const json_node_t *answer;
	int n, i, found = 0;

	socket_dir(dir, sizeof(dir));
	n = socket_names(dir, &names);
	for (i = 0; i < n; i++) {
		snprintf(path, sizeof(path), "%s/%s" SOCKET_SUFFIX, dir, names[i]);
		if (connect_to(path) < 0)
			continue;
		if (socket_send(in.sock, HELLO, strlen(HELLO)) == 0 && (answer = next_message()) && !raw)
			printf("%-24s %s %s, process %s\n", names[i], text_of(answer, "program"),
			       text_of(answer, "version"), text_of(answer, "pid"));
		disconnect();
		found++;
	}
	if (n >= 0)
		socket_names_free(names, n);
	free(nodes);
	if (!found)
		fprintf(stderr, "No program with a control socket in %s.\n", dir);
	return found ? 0 : 1;
}

/* What the command line asks for */
typedef struct command {
	json_out_t	request;	/* nothing in it: the requests come from standard input */
	const char	*file;		/* send: the samples */
	double		seconds;	/* stream: so many, 0: all */
	int		watch, stream;	/* what follows the answer */
} command_t;

/* A number of 0 or more. 0 or -EINVAL */
static int read_seconds(const char *text, double *seconds)
{
	char *end;

	*seconds = strtod(text, &end);
	return (end == text || *end || !(*seconds >= 0.0)) ? -EINVAL : 0;
}

/* watch, stream and send. 0 or -EINVAL */
static int make_streaming(command_t *command, char **words, int count)
{
	const int is_watch = !strcmp(words[0], "watch"), is_send = !strcmp(words[0], "send");
	double every = 0.0;
	int rc = 0;

	if (count > 3 || (!is_watch && count < 2) || (is_send && count < 3))
		return -EINVAL;
	json_open(&command->request, NULL, '{');
	json_string(&command->request, "op", is_watch ? "subscribe" : "stream");
	if (count > 1)
		json_string(&command->request, "addr", words[1]);
	if (is_send)
		command->file = words[2];
	else if (count > 2)
		rc = read_seconds(words[2], is_watch ? &every : &command->seconds);
	if (!is_watch && !is_send && count > 2 && command->seconds == 0.0)
		rc = -EINVAL;
	if (is_watch && count > 2)
		json_number(&command->request, "every", every);
	json_close(&command->request, '}');
	json_newline(&command->request);
	command->watch = is_watch;
	command->stream = !is_watch;
	return rc;
}

/* The words behind the name of the program. 0, or -1 with a message printed */
static int make_command(command_t *command, char **words, int count)
{
	const char *no_pair = NULL;
	int rc;

	if (!strcmp(words[0], "raw"))
		rc = (count == 1) ? 0 : -EINVAL;
	else if (!strcmp(words[0], "watch") || !strcmp(words[0], "stream") || !strcmp(words[0], "send"))
		rc = make_streaming(command, words, count);
	else
		rc = request_words(&command->request, words, count, &no_pair);
	if (command->stream && !command->file && (raw || isatty(STDOUT_FILENO))) {
		fprintf(stderr, "Standard output has the samples: send it to a file or a program, without --json.\n");
		return -1;
	}
	if (no_pair)
		fprintf(stderr, "'%s': <name>=<value> expected\n", no_pair);
	if (rc < 0 || command->request.nomem) {
		fprintf(stderr, "Wrong command, see --help.\n");
		return -1;
	}
	return 0;
}

/* Send the request, print the answer and what follows it. Returns the exit status */
static int run_command(const command_t *command, int tcp)
{
	const print_t to = { .out = stdout, .notes = stderr, .text = write_text };
	const json_node_t *answer;
	int rc;

	if (!command->request.len)
		return run_raw();
	rc = socket_send(in.sock, command->request.text, command->request.len);
	/* a program that closes the connection at once has still written why */
	answer = next_message();
	if (rc < 0 || !answer)
		return 2;
	rc = raw ? strcmp(text_of(answer, "ok"), "true") != 0 : print_answer(&to, answer);
	if (rc == 0 && command->watch)
		return watch(&to);
	if (rc == 0 && command->stream)
		return run_stream(&in, answer, command->file, command->seconds, tcp);
	return rc;
}

int main(int argc, char *argv[])
{
	static const struct option options[] = {
		{ "help", no_argument, NULL, 'h' },
		{ "json", no_argument, NULL, 'j' },
		{ NULL, 0, NULL, 0 }
	};
	command_t command = { 0 };
	const char *name = argv[0];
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
	if (make_command(&command, argv + 1, argc - 1) < 0)
		return 2;
	rc = connect_to(argv[0]);
	if (rc < 0) {
		fprintf(stderr, "No connection to %s: %s\n", argv[0], strerror(-rc));
		return 2;
	}
	if (socket_is_tcp(argv[0]) && send_secret() < 0)
		rc = 2;
	else
		rc = run_command(&command, socket_is_tcp(argv[0]));
	json_free(&command.request);
	free(nodes);
	disconnect();
	return rc;
}
