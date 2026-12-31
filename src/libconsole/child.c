/* The programs that a client starts: child processes with their output kept */

#define _GNU_SOURCE

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <unistd.h>
#include <sys/wait.h>
#include "child.h"

/* The programs that may be started, each with its directory in the source tree */
static const char *const programs[][2] = {
	{ "osmo-sdr-list", "osmoweb" }, { "osmo-sdr-backend", "sdrbackend" }, { "recalibrate", "recalibrate" },
	{ "pocsag", "pocsag" }, { "flexpager", "flex" }, { "golay", "golay" }, { "ermes", "ermes" },
	{ "mobitex", "mobitex" }, { "osmoradio", "radio" },
	{ "nmt", "nmt" }, { "amps", "amps" }, { "tacs", "amps" }, { "jtacs", "amps" }, { "cnetz", "cnetz" },
	{ "bnetz", "bnetz" }, { "anetz", "anetz" }, { "radiocom2000", "r2000" }, { "imts", "imts" },
	{ "mpt1327", "mpt1327" }, { "rtms", "rtms" }, { "eurosignal", "eurosignal" }, { "selcall", "selcall" },
	{ "osmo-phone", "osmophone" },
	{ NULL, NULL }
};

static child_t children[CHILD_MAX];
static int next_id = 1;

int child_program_known(const char *program)
{
	int i;

	for (i = 0; programs[i][0]; i++) {
		if (!strcmp(programs[i][0], program))
			return 1;
	}
	return 0;
}

/* The file of a program: in the directory of the programs, or, when it is not there, in the
 * program's own directory beside it, as the source tree has them. 0 or -ENOENT */
static int program_path(char *path, size_t size, const char *dir, const char *program)
{
	int i, n;

	n = snprintf(path, size, "%s/%s", dir, program);
	if (n < 0 || (size_t)n >= size)
		return -ENOENT;
	if (access(path, X_OK) == 0)
		return 0;
	for (i = 0; programs[i][0]; i++) {
		if (strcmp(programs[i][0], program))
			continue;
		n = snprintf(path, size, "%s/../%s/%s", dir, programs[i][1], program);
		if (n > 0 && (size_t)n < size && access(path, X_OK) == 0)
			return 0;
	}
	snprintf(path, size, "%s/%s", dir, program);
	return 0;
}

child_t *child_find(int id)
{
	int i;

	for (i = 0; i < CHILD_MAX; i++) {
		if (children[i].id && children[i].id == id)
			return &children[i];
	}
	return NULL;
}

child_t *child_at(int index)
{
	if (index < 0 || index >= CHILD_MAX || !children[index].id)
		return NULL;
	return &children[index];
}

/* The arguments into the child's own memory. 0 or -E2BIG */
static int keep_args(child_t *child, const char *const *args, int argc)
{
	size_t used = 0, len;
	int i;

	if (argc > CHILD_ARGS_MAX)
		return -E2BIG;
	for (i = 0; i < argc; i++) {
		len = strlen(args[i]) + 1;
		if (used + len > sizeof(child->args))
			return -E2BIG;
		memcpy(child->args + used, args[i], len);
		used += len;
	}
	child->argc = argc;
	return 0;
}

/* In the new process: the output to the pipe, no input, then the program */
static void run_program(const char *path, child_t *child, int out)
{
	char *argv[CHILD_ARGS_MAX + 2];
	char *arg = child->args;
	int i, null;

	null = open("/dev/null", O_RDONLY);
	if (null >= 0)
		dup2(null, STDIN_FILENO);
	dup2(out, STDOUT_FILENO);
	dup2(out, STDERR_FILENO);
	for (i = 3; i < 1024; i++)
		close(i);
	signal(SIGPIPE, SIG_DFL);
	argv[0] = child->program;
	for (i = 0; i < child->argc; i++) {
		argv[i + 1] = arg;
		arg += strlen(arg) + 1;
	}
	argv[child->argc + 1] = NULL;
	execv(path, argv);
	fprintf(stderr, "%s: %s\n", path, strerror(errno));
	_exit(127);
}

child_t *child_start(const char *dir, const char *program, const char *const *args, int argc, int *error)
{
	char path[512];
	child_t *child = NULL;
	int fds[2], i;

	*error = -ENOENT;
	if (!child_program_known(program))
		return NULL;
	if (program_path(path, sizeof(path), dir, program) < 0)
		return NULL;
	*error = -ENFILE;
	for (i = 0; i < CHILD_MAX && !child; i++) {
		if (!children[i].id)
			child = &children[i];
	}
	if (!child)
		return NULL;
	memset(child, 0, sizeof(*child));
	snprintf(child->program, sizeof(child->program), "%s", program);
	*error = keep_args(child, args, argc);
	if (*error < 0)
		return NULL;
	if (pipe2(fds, O_CLOEXEC) < 0) {
		*error = -errno;
		return NULL;
	}
	child->pid = fork();
	if (child->pid < 0) {
		*error = -errno;
		close(fds[0]);
		close(fds[1]);
		return NULL;
	}
	if (child->pid == 0)
		run_program(path, child, fds[1]);
	close(fds[1]);
	fcntl(fds[0], F_SETFL, O_NONBLOCK);
	child->fd = fds[0];
	child->id = next_id++;
	child->running = 1;
	child->started = time(NULL);
	*error = 0;
	return child;
}

void child_stop(child_t *child)
{
	if (!child->running || child->stop_asked)
		return;
	kill(child->pid, SIGTERM);
	child->stop_asked = time(NULL);
}

int child_forget(child_t *child)
{
	if (child->running)
		return -EBUSY;
	if (child->fd >= 0)
		close(child->fd);
	child->id = 0;
	return 0;
}

/* Text at the end of the kept output; the oldest half goes when it is full */
static void keep_output(child_t *child, const char *text, size_t len)
{
	size_t half = sizeof(child->output) / 2;

	if (len > half) {
		text += len - half;
		len = half;
	}
	if (child->output_len + len > sizeof(child->output)) {
		memmove(child->output, child->output + child->output_len - half, half);
		child->output_len = half;
	}
	memcpy(child->output + child->output_len, text, len);
	child->output_len += len;
}

size_t child_read(child_t *child, char *text, size_t size)
{
	ssize_t n;

	if (child->fd < 0)
		return 0;
	n = read(child->fd, text, size);
	if (n > 0) {
		keep_output(child, text, (size_t)n);
		return (size_t)n;
	}
	if (n == 0 || (errno != EAGAIN && errno != EINTR)) {
		close(child->fd);
		child->fd = -1;
	}
	return 0;
}

int child_poll(void)
{
	time_t now = time(NULL);
	int i, status, changed = 0;
	child_t *child;

	for (i = 0; i < CHILD_MAX; i++) {
		child = &children[i];
		if (!child->id || !child->running)
			continue;
		if (waitpid(child->pid, &status, WNOHANG) == child->pid) {
			child->running = 0;
			child->ended = now;
			child->code = WIFEXITED(status) ? WEXITSTATUS(status) : -WTERMSIG(status);
			changed = 1;
		} else if (child->stop_asked && now - child->stop_asked >= CHILD_STOP_SEC) {
			kill(child->pid, SIGKILL);
		}
	}
	return changed;
}

void child_stop_all(void)
{
	int i, tries, running = 1;

	for (i = 0; i < CHILD_MAX; i++) {
		if (children[i].id)
			child_stop(&children[i]);
	}
	for (tries = 0; tries < (CHILD_STOP_SEC + 1) * 20 && running; tries++) {
		child_poll();
		running = 0;
		for (i = 0; i < CHILD_MAX; i++)
			running |= children[i].id && children[i].running;
		if (running)
			usleep(50000);
	}
}
