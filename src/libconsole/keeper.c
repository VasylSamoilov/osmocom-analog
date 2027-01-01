/* Programs that go on running when the one that has started them ends (keeper.h) */

#define _GNU_SOURCE

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include "keeper.h"

#define LOG_BEFORE	".1"		/* behind the name of the log before this one */

/* What the helper tells: first the process number or -errno, at the end the exit status */
typedef struct told {
	int	value;
} told_t;

/*
 * The helper process
 */

/* The signals as a program expects them */
static void default_signals(void)
{
	sigset_t none;
	int i;

	for (i = 1; i < NSIG; i++)
		signal(i, SIG_DFL);
	sigemptyset(&none);
	sigprocmask(SIG_SETMASK, &none, NULL);
}

static void tell(int fd, int value)
{
	const told_t told = { value };

	/* nobody reads it when the one that has started the program is gone */
	if (write(fd, &told, sizeof(told)) < 0)
		return;
}

static int open_log(const char *path)
{
	return open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC | O_NOFOLLOW, 0600);
}

/* Write the output to the log until the program closes it */
static void keep_output(const char *path, int from)
{
	char bytes[4096], before[600];
	int log = open_log(path);
	size_t written = 0;
	ssize_t n;

	snprintf(before, sizeof(before), "%s" LOG_BEFORE, path);
	while ((n = read(from, bytes, sizeof(bytes))) > 0 || (n < 0 && errno == EINTR)) {
		if (n < 0 || log < 0)
			continue;
		if (written + (size_t)n > KEEPER_LOG_BYTES) {
			close(log);
			rename(path, before);
			log = open_log(path);
			written = 0;
		}
		if (log >= 0 && write(log, bytes, (size_t)n) > 0)
			written += (size_t)n;
	}
	if (log >= 0)
		close(log);
}

static int wait_code(pid_t pid)
{
	int status;

	while (waitpid(pid, &status, 0) < 0) {
		if (errno != EINTR)
			return 0;
	}
	return WIFEXITED(status) ? WEXITSTATUS(status) : -WTERMSIG(status);
}

static void run_program(const char *path, char *const *argv, int out)
{
	dup2(out, STDOUT_FILENO);
	dup2(out, STDERR_FILENO);
	default_signals();
	execv(path, argv);
	fprintf(stderr, "%s: %s\n", path, strerror(errno));
	_exit(127);
}

/* The name of the log of a program in a directory */
static void log_path(char *log, size_t size, const char *dir, const char *program, pid_t pid)
{
	snprintf(log, size, "%s/%s-%d.log", dir, program, (int)pid);
}

static void help(const char *path, char *const *argv, const char *dir, int status)
{
	char log[sizeof(((keeper_t *)0)->log)], before[600];
	int out[2], null = open("/dev/null", O_RDWR), code, i;
	pid_t pid;

	setsid();
	signal(SIGHUP, SIG_IGN);
	signal(SIGINT, SIG_IGN);
	signal(SIGTERM, SIG_IGN);
	signal(SIGPIPE, SIG_IGN);
	for (i = 0; i <= STDERR_FILENO && null >= 0; i++)
		dup2(null, i);
	/* nothing of the terminal, the connections or the other programs stays open here */
	for (i = STDERR_FILENO + 1; i < 1024; i++) {
		if (i != status)
			close(i);
	}
	pid = (pipe2(out, O_CLOEXEC) < 0) ? -1 : fork();
	if (pid < 0) {
		tell(status, -errno);
		_exit(1);
	}
	if (!pid)
		run_program(path, argv, out[1]);
	close(out[1]);
	tell(status, pid);
	log_path(log, sizeof(log), dir, argv[0], pid);
	keep_output(log, out[0]);
	code = wait_code(pid);
	if (!code) {
		unlink(log);
		snprintf(before, sizeof(before), "%s" LOG_BEFORE, log);
		unlink(before);
	}
	tell(status, code);
	_exit(0);
}

/*
 * The one that starts it
 */

int keeper_start(keeper_t *keeper, const char *path, char *const *argv, const char *dir)
{
	told_t told = { -EIO };
	int status[2], rc;

	memset(keeper, 0, sizeof(*keeper));
	keeper->fd = -1;
	if (mkdir(dir, 0700) < 0 && errno != EEXIST)
		return -errno;
	if (pipe2(status, O_CLOEXEC) < 0)
		return -errno;
	keeper->helper = fork();
	if (keeper->helper < 0) {
		rc = -errno;
		close(status[0]);
		close(status[1]);
		return rc;
	}
	if (!keeper->helper)
		help(path, argv, dir, status[1]);
	close(status[1]);
	while (read(status[0], &told, sizeof(told)) < 0 && errno == EINTR)
		;
	if (told.value <= 0) {
		close(status[0]);
		waitpid(keeper->helper, NULL, 0);
		return told.value;
	}
	keeper->pid = told.value;
	keeper->fd = status[0];
	log_path(keeper->log, sizeof(keeper->log), dir, argv[0], keeper->pid);
	return 0;
}

int keeper_ended(keeper_t *keeper)
{
	told_t told = { 0 };
	ssize_t n;

	if (keeper->fd < 0)
		return 0;
	n = read(keeper->fd, &told, sizeof(told));
	if (n < 0 && (errno == EINTR || errno == EAGAIN))
		return 0;
	close(keeper->fd);
	keeper->fd = -1;
	keeper->code = told.value;
	waitpid(keeper->helper, NULL, 0);
	return 1;
}

char *keeper_tail(const keeper_t *keeper, size_t bytes)
{
	int fd = open(keeper->log, O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
	char *text = (fd < 0) ? NULL : malloc(bytes + 1), *line;
	off_t size;
	ssize_t n = -1;
	size_t i;

	if (text) {
		size = lseek(fd, 0, SEEK_END);
		lseek(fd, (size > (off_t)bytes) ? size - (off_t)bytes : 0, SEEK_SET);
		n = read(fd, text, bytes);
	}
	if (fd >= 0)
		close(fd);
	if (n < 0) {
		free(text);
		return NULL;
	}
	for (i = 0; i < (size_t)n; i++) {
		if (!text[i])
			text[i] = '?';
	}
	text[n] = '\0';
	line = ((size_t)n == bytes) ? strchr(text, '\n') : NULL;
	if (line)
		memmove(text, line + 1, strlen(line + 1) + 1);
	return text;
}
