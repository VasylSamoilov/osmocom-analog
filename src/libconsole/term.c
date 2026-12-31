/* The terminal of the program: its modes, its size, and the signals that concern it (term.h) */

#define _GNU_SOURCE
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include "layout.h"
#include "term.h"

#define ROWS_DEFAULT	24
#define COLS_DEFAULT	80
#define ROWS_MAX	500
#define COLS_MAX	1000
#define LEAVE_MS	200		/* for the rest of a frame at the end */
#define LEAVE_STEP_MS	20
#define NS_PER_MS	1000000L
#define MS_PER_S	1000
#define STACK_BYTES	65536		/* for the handler of an error, which may be a stack that is full */

/* the alternate screen, marks around a paste, no line wrap */
#define ENTER_TEXT	"\033[?1049h\033[?2004h\033[?7l"
#define LEAVE_TEXT	"\033[0m\033[?2004l\033[?7h\033[?25h\033[?1049l"

static const int event_signals[] = { SIGWINCH, SIGTSTP, SIGCONT, SIGINT, SIGTERM, SIGHUP };
static const int error_signals[] = { SIGSEGV, SIGBUS, SIGFPE, SIGILL, SIGABRT, SIGQUIT };

#define COUNT(list)	(sizeof(list) / sizeof((list)[0]))

static struct termios saved;		/* the modes that were found */
static sigset_t wait_mask;		/* while waiting */
static int out_fd = -1;
static int out_flags = -1;		/* of standard output when it is used itself, else -1 */
static volatile sig_atomic_t taken;	/* the terminal is in our modes */
static volatile sig_atomic_t events;
static char error_stack[STACK_BYTES];

/* The modes and the screen as they were found. Only functions that a signal handler may call. */
static void give_back(void)
{
	const size_t len = sizeof(LEAVE_TEXT) - 1;

	if (!taken)
		return;
	taken = 0;
	if (write(out_fd, LEAVE_TEXT, len) != (ssize_t)len) {
		/* what the terminal has not taken makes room */
		tcflush(out_fd, TCOFLUSH);
		if (write(out_fd, LEAVE_TEXT, len) < 0)
			errno = 0;
	}
	tcflush(STDIN_FILENO, TCIFLUSH);
	tcsetattr(STDIN_FILENO, TCSANOW, &saved);
	if (out_flags >= 0)
		fcntl(out_fd, F_SETFL, out_flags);
}

static void on_error(int sig)
{
	give_back();
	/* the handler was reset when it was called: now the signal ends the program */
	raise(sig);
}

static void on_event(int sig)
{
	if (sig == SIGWINCH)
		events |= TERM_RESIZED;
	else if (sig == SIGTSTP)
		events |= TERM_STOP;
	else if (sig == SIGCONT)
		events |= TERM_CONTINUED;
	else
		events |= TERM_END;
}

static void set_signals(void)
{
	const stack_t stack = { .ss_sp = error_stack, .ss_size = sizeof(error_stack) };
	struct sigaction act = { .sa_handler = on_event };
	sigset_t block;
	size_t i;

	sigemptyset(&block);
	for (i = 0; i < COUNT(event_signals); i++) {
		sigaction(event_signals[i], &act, NULL);
		sigaddset(&block, event_signals[i]);
	}
	sigprocmask(SIG_BLOCK, &block, &wait_mask);
	for (i = 0; i < COUNT(event_signals); i++)
		sigdelset(&wait_mask, event_signals[i]);
	sigaltstack(&stack, NULL);
	act = (struct sigaction){ .sa_handler = on_error, .sa_flags = (int)(SA_RESETHAND | SA_ONSTACK) };
	for (i = 0; i < COUNT(error_signals); i++)
		sigaction(error_signals[i], &act, NULL);
}

/* A descriptor of our own for the terminal, so that writing to it never waits and the one of the shell stays as it
 * is. Where the terminal cannot be opened, standard output is used and set back at the end. */
static void open_output(void)
{
	const char *name = ttyname(STDOUT_FILENO);

	out_fd = name ? open(name, O_WRONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC) : -1;
	if (out_fd >= 0)
		return;
	out_fd = STDOUT_FILENO;
	out_flags = fcntl(out_fd, F_GETFL);
	fcntl(out_fd, F_SETFL, out_flags | O_NONBLOCK);
}

/* Set the modes and the alternate screen */
static void take_over(void)
{
	struct termios raw = saved;
	buffer_t out = { 0 };

	raw.c_iflag &= ~(tcflag_t)(IXON | ICRNL | INLCR | IGNCR | ISTRIP | BRKINT | PARMRK);
	raw.c_oflag &= ~(tcflag_t)OPOST;
	raw.c_lflag &= ~(tcflag_t)(ICANON | ECHO | ECHONL | IEXTEN | ISIG);
	raw.c_cc[VMIN] = 1;
	raw.c_cc[VTIME] = 0;
	taken = 1;
	tcsetattr(STDIN_FILENO, TCSANOW, &raw);
	if (buffer_add(&out, ENTER_TEXT, strlen(ENTER_TEXT)) == 0)
		term_write(&out);
	buffer_free(&out);
}

const char *term_open(void)
{
	const char *kind = getenv("TERM");

	if (!isatty(STDIN_FILENO) || !isatty(STDOUT_FILENO))
		return "standard input and output must be a terminal";
	if (!kind || !kind[0] || !strcmp(kind, "dumb"))
		return "this terminal cannot show pages (TERM is not set or 'dumb')";
	if (tcgetattr(STDIN_FILENO, &saved) < 0)
		return strerror(errno);
	open_output();
	set_signals();
	take_over();
	return NULL;
}

void term_close(buffer_t *rest)
{
	struct pollfd out = { .fd = out_fd, .events = POLLOUT };
	int left;

	for (left = LEAVE_MS; left > 0 && term_write(rest) > 0; left -= LEAVE_STEP_MS)
		poll(&out, 1, LEAVE_STEP_MS);
	give_back();
	if (out_fd >= 0 && out_fd != STDOUT_FILENO)
		close(out_fd);
	out_fd = -1;
}

void term_size(int *rows, int *cols)
{
	struct winsize size;

	*rows = ROWS_DEFAULT;
	*cols = COLS_DEFAULT;
	if (ioctl(STDOUT_FILENO, TIOCGWINSZ, &size) < 0 || !size.ws_row || !size.ws_col)
		return;
	*rows = layout_limit(size.ws_row, 1, ROWS_MAX);
	*cols = layout_limit(size.ws_col, 1, COLS_MAX);
}

int term_write(buffer_t *out)
{
	ssize_t n;

	while (out->len) {
		n = write(out_fd, out->data, out->len);
		if (n < 0 && errno == EINTR)
			continue;
		if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
			return -errno;
		if (n <= 0)
			return 1;
		buffer_drop(out, (size_t)n);
	}
	return 0;
}

int term_output_fd(void)
{
	return out_fd;
}

int term_poll(struct pollfd *fds, int count, int timeout_ms)
{
	const struct timespec timeout = { timeout_ms / MS_PER_S, timeout_ms % MS_PER_S * NS_PER_MS };

	return ppoll(fds, (nfds_t)count, (timeout_ms < 0) ? NULL : &timeout, &wait_mask);
}

int term_events(void)
{
	const int now = events;

	/* the signals are blocked here */
	events = 0;
	return now;
}

void term_suspend(int group)
{
	const struct timespec now = { 0, 0 };
	struct sigaction act = { .sa_handler = SIG_DFL }, old;
	sigset_t stop, before, cont;

	give_back();
	sigemptyset(&stop);
	sigaddset(&stop, SIGTSTP);
	sigaction(SIGTSTP, &act, &old);
	sigprocmask(SIG_UNBLOCK, &stop, &before);
	kill(group ? 0 : getpid(), SIGTSTP);
	/* here it goes on after SIGCONT */
	sigprocmask(SIG_SETMASK, &before, NULL);
	sigaction(SIGTSTP, &old, NULL);
	/* the signal that has continued it needs no more work */
	sigemptyset(&cont);
	sigaddset(&cont, SIGCONT);
	sigtimedwait(&cont, NULL, &now);
	term_resume();
}

void term_resume(void)
{
	if (out_flags >= 0)
		fcntl(out_fd, F_SETFL, out_flags | O_NONBLOCK);
	take_over();
}
