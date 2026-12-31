/* The message FIFO: long lines, several lines at once, a line in parts */

#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <stdlib.h>
#include <sys/stat.h>
#include "../libmobile/msg_fifo.h"

static int fails;
static msg_fifo_t fifo;

static void check(const char *expected, const char *what)
{
	const char *line = msg_fifo_line(&fifo);
	int ok = expected ? line && !strcmp(line, expected) : !line;

	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

/* in parts, if the pipe takes less at once */
static void put(int fd, const char *text)
{
	size_t left = strlen(text);
	ssize_t n;

	while (left) {
		n = write(fd, text, left);
		if (n <= 0) {
			fails++;
			printf("FAIL  writing to the pipe\n");
			return;
		}
		msg_fifo_read(&fifo);
		text += n;
		left -= n;
	}
}

static void expect(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

/* A pipe without a path is made in the directory of the control sockets, for this user only; one
 * with a path (the open one at given) as the process's mask says */
static void test_place(const char *given)
{
	static msg_fifo_t own;
	char dir[] = "msg-fifo-test-XXXXXX", cwd[200], full[256], path[300];
	mode_t mask = umask(0);
	struct stat st;

	umask(mask);
	expect(stat(given, &st) == 0 && S_ISFIFO(st.st_mode) && (st.st_mode & 0777) == (0666 & ~mask), "a pipe with a path: the mode of the process");
	if (!mkdtemp(dir) || !getcwd(cwd, sizeof(cwd)))
		exit(1);
	snprintf(full, sizeof(full), "%s/%s", cwd, dir);
	setenv("XDG_RUNTIME_DIR", full, 1);
	expect(msg_fifo_open(&own, NULL, "test_msg_send", NULL) == 0, "a pipe without a path");
	snprintf(path, sizeof(path), "%s/osmocom", full);
	expect(stat(path, &st) == 0 && S_ISDIR(st.st_mode) && (st.st_mode & 0777) == 0700, "its directory is only for this user");
	snprintf(path, sizeof(path), "%s/osmocom/test_msg_send", full);
	expect(stat(path, &st) == 0 && S_ISFIFO(st.st_mode) && (st.st_mode & 0777) == 0600, "the pipe is only for this user");
	msg_fifo_close(&own);
	expect(stat(path, &st) < 0, "removed at the end");
	snprintf(path, sizeof(path), "%s/osmocom", full);
	rmdir(path);
	rmdir(full);
	expect(msg_fifo_open(&own, NULL, NULL, NULL) < 0, "no path and no name: refused");
}

/* A pipe that is read by another program, a leftover, and a path with something else */
static void test_taken(void)
{
	static msg_fifo_t first, second;
	const char *path = "test_msg_fifo.taken";
	struct stat st;
	int fd;

	unlink(path);
	expect(msg_fifo_open(&first, path, "name", NULL) == 0 && first.fd >= 0, "the first program opens the pipe");
	expect(msg_fifo_open(&second, path, "name", NULL) == 0 && second.fd < 0, "a second one runs without it");
	msg_fifo_read(&second);
	expect(msg_fifo_line(&second) == NULL, "and reads nothing");
	msg_fifo_close(&second);
	fd = open(path, O_WRONLY | O_NONBLOCK);
	expect(fd >= 0 && write(fd, "still\n", 6) == 6, "the pipe is there after the end of the second one");
	msg_fifo_read(&first);
	expect(!strcmp(msg_fifo_line(&first) ? : "", "still"), "and the first one reads it");
	if (fd >= 0)
		close(fd);
	/* the end of a program without its clean-up */
	close(first.fd);
	expect(msg_fifo_open(&second, path, "name", NULL) == 0 && second.fd >= 0, "a pipe that nobody reads is replaced");
	msg_fifo_close(&second);
	expect(stat(path, &st) < 0, "and removed at the end");

	fd = open(path, O_WRONLY | O_CREAT, 0600);
	expect(fd >= 0 && write(fd, "text", 4) == 4, "a file at the path");
	if (fd >= 0)
		close(fd);
	expect(msg_fifo_open(&second, path, "name", NULL) == -EEXIST, "it is refused");
	msg_fifo_close(&second);
	expect(stat(path, &st) == 0 && st.st_size == 4, "and stays as it is");
	unlink(path);
}

int main(void)
{
	static char text[MSG_FIFO_BUFFER + 1000];
	const char *path = "test_msg_fifo.pipe";
	int fd, i;

	if (msg_fifo_open(&fifo, path, "name", NULL) < 0)
		return 1;
	fd = open(path, O_WRONLY | O_NONBLOCK);

	check(NULL, "nothing written");
	memset(text, 'x', 700);
	strcpy(text + 700, "\n");
	put(fd, text);
	text[700] = '\0';
	check(text, "line of 700 characters");
	put(fd, "one\r\ntwo\n\nthree\n");
	check("one", "first of three lines");
	check("two", "second");
	check("three", "third, after an empty one");
	check(NULL, "no more");
	put(fd, "first ");
	check(NULL, "line without its end");
	put(fd, "half\nnext\n");
	check("first half", "line in two parts");
	check("next", "the line after it");

	/* a line larger than the buffer is dropped, the one after it is taken */
	memset(text, 'y', 10000);
	text[10000] = '\0';
	for (i = 0; i < 8; i++)
		put(fd, text);
	check(NULL, "line too long for the buffer");
	put(fd, "\n");
	put(fd, "after\n");
	while (msg_fifo_line(&fifo) && fifo.pos < fifo.len - 6)
		;
	check("after", "the line after the one too long");

	close(fd);
	test_place(path);
	test_taken();
	msg_fifo_close(&fifo);
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
