/* The message FIFO: long lines, several lines at once, a line in parts */

#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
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

int main(void)
{
	static char text[MSG_FIFO_BUFFER + 1000];
	const char *path = "test_msg_fifo.pipe";
	int fd, i;

	if (msg_fifo_open(&fifo, path, NULL) < 0)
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
	msg_fifo_close(&fifo);
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
