/* The control socket: JSON, the operations on a component, subscriptions, clients that misbehave */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <time.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <sys/wait.h>
#include "../liblogging/logging.h"
#include "../libcontrol/control.h"
#include "../libcontrol/history.h"

void osmo_cc_set_log_cat(int cc_log_cat);
void osmo_cc_set_log_cat(int __attribute__((unused)) cc_log_cat) {}

typedef struct cfg {
	double	gain;
	int	on, mode, code;
	char	name[16];
} cfg_t;

typedef struct status {
	double		level;
	int		open, state;
	unsigned long	count;
	char		text[16];
	const char	*reason;
} status_t;

typedef struct page {
	int	ric;
	char	text[32];
} page_t;

typedef struct heard {
	int	ric;
	char	text[32];
} heard_t;

static const char *const modes[] = { "off", "tone", "code", NULL };

static const setting_t settings[] = {
	{ .name = "gain", .type = SETTING_DOUBLE, .offset = offsetof(cfg_t, gain), .def = 20, .min = 0, .max = 60, .range = SETTING_REFUSE, .unit = "dB" },
	{ .name = "on", .type = SETTING_BOOL, .offset = offsetof(cfg_t, on), .def = 1 },
	{ .name = "mode", .type = SETTING_ENUM, .offset = offsetof(cfg_t, mode), .choices = modes, .apply = SETTING_REINIT },
	{ .name = "code", .type = SETTING_OCTAL, .offset = offsetof(cfg_t, code), .def = 023, .max = 0777, .range = SETTING_CLAMP },
	{ .name = "name", .type = SETTING_STRING, .offset = offsetof(cfg_t, name), .max = 16, .apply = SETTING_RESTART, .def_text = "one" },
	{ .name = NULL }
};

static const control_field_t fields[] = {
	{ .name = "level", .type = CONTROL_DOUBLE, .offset = offsetof(status_t, level), .unit = "dB" },
	{ .name = "open", .type = CONTROL_BOOL, .offset = offsetof(status_t, open) },
	{ .name = "state", .type = CONTROL_ENUM, .offset = offsetof(status_t, state), .choices = modes },
	{ .name = "count", .type = CONTROL_ULONG, .offset = offsetof(status_t, count) },
	{ .name = "text", .type = CONTROL_STRING, .offset = offsetof(status_t, text) },
	{ .name = "reason", .type = CONTROL_TEXT, .offset = offsetof(status_t, reason) },
	{ .name = NULL }
};

static const setting_t page_args[] = {
	{ .name = "ric", .type = SETTING_INT, .offset = offsetof(page_t, ric), .def = 8, .min = 8, .max = 2097151 },
	{ .name = "text", .type = SETTING_STRING, .offset = offsetof(page_t, text), .max = 32 },
	{ .name = NULL }
};

static cfg_t cfg;
static status_t status;
static page_t last_page;
static int applies, status_reads, fails;

static const control_component_t rx, row;

static void get_cfg(void *obj, void *c)
{
	(void)obj;
	*(cfg_t *)c = cfg;
}

static int apply(void *obj, const void *c, char *why, size_t len)
{
	const cfg_t *new = c;

	(void)obj;
	/* two settings that do not go together */
	if (!new->on && new->mode) {
		snprintf(why, len, "a mode needs on");
		return -EINVAL;
	}
	cfg = *new;
	applies++;
	if (new->code == 0111)
		control_event(&rx, "full", NULL);
	return 0;
}

static void get_status(void *obj, void *s)
{
	(void)obj;
	*(status_t *)s = status;
	status_reads++;
}

static int send_page(void *obj, const void *args, json_out_t *result, char *why, size_t len)
{
	(void)obj;
	last_page = *(const page_t *)args;
	if (!last_page.text[0]) {
		snprintf(why, len, "an empty page");
		return -EINVAL;
	}
	json_integer(result, "number", 7);
	if (last_page.ric == 9)
		control_event(&rx, "heard", &(heard_t){ 9, "sent" });
	if (last_page.ric == 10) {
		control_add(&row);
		control_changed(&row);
	}
	if (last_page.ric == 11)
		control_remove(&row);
	return 0;
}

static const control_required_t call_required[] = { { "text", "[0-9]{3}|0x[0-9a-f]+" }, { NULL, NULL } };
static const control_field_t call_result[] = {
	{ .name = "number", .type = CONTROL_INT, .help = "of the call" },
	{ .name = NULL }
};

static const control_action_t actions[] = {
	{ .name = "page", .args = page_args, .args_size = sizeof(page_t), .run = send_page },
	{ .name = "call", .args = page_args, .args_size = sizeof(page_t), .required = call_required, .result = call_result, .run = send_page },
	{ .name = NULL }
};

static const control_field_t heard_fields[] = {
	{ .name = "ric", .type = CONTROL_INT, .offset = offsetof(heard_t, ric) },
	{ .name = "text", .type = CONTROL_STRING, .offset = offsetof(heard_t, text) },
	{ .name = NULL }
};

static const control_event_t events[] = {
	{ .name = "heard", .help = "a page", .fields = heard_fields },
	{ .name = "full" },
	{ .name = NULL }
};

static const control_component_t rx = {
	.path = "sdr/rx", .settings = settings, .cfg_size = sizeof(cfg_t), .get_cfg = get_cfg, .apply = apply,
	.status = fields, .status_size = sizeof(status_t), .get_status = get_status, .actions = actions, .events = events,
};
static void device_limits(void __attribute__((unused)) *obj, const setting_t *s, control_limits_t *limits)
{
	if (!strcmp(s->name, "gain")) {
		limits->min = -3.0;
		limits->max = 71.5;
	} else if (!strcmp(s->name, "name")) {
		strcpy(limits->choices, "[\"one\",\"two\"]");
	}
}

static const control_component_t fixed = {
	.path = "sdr/rx2", .settings = settings, .cfg_size = sizeof(cfg_t), .get_cfg = get_cfg, .limits = device_limits,
};
static const control_component_t dotted = { .path = "a.b" };

static const control_event_t count_events[] = {
	{ .name = "count" },
	{ .name = NULL }
};
static const control_component_t twice = {
	.path = "twice", .status = fields, .status_size = sizeof(status_t), .get_status = get_status, .events = count_events,
};

typedef struct timed {
	double	at, run;
	int	n;
} timed_t;

static timed_t timed;

static void get_timed(void *obj, void *s)
{
	(void)obj;
	*(timed_t *)s = timed;
}

static const control_field_t timed_fields[] = {
	{ .name = "at", .type = CONTROL_TIME, .offset = offsetof(timed_t, at) },
	{ .name = "run", .type = CONTROL_DOUBLE, .offset = offsetof(timed_t, run), .unit = "s", .ticks = 1 },
	{ .name = "n", .type = CONTROL_INT, .offset = offsetof(timed_t, n) },
	{ .name = NULL }
};

static const control_component_t timer = { .path = "timer/1", .status = timed_fields, .status_size = sizeof(timed_t), .get_status = get_timed };
static const control_component_t row = { .path = "row/1", .status = fields, .status_size = sizeof(status_t), .get_status = get_status };

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

static double now;
static int listening = 1;

static void poll_control(int n)
{
	while (n--)
		control_poll(now += 0.01);
}

static int client(const char *path)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX };
	int fd = socket(AF_UNIX, SOCK_STREAM, 0);

	strcpy(a.sun_path, path);
	if (connect(fd, (struct sockaddr *)&a, sizeof(a)) < 0) {
		close(fd);
		return -1;
	}
	return fd;
}

/* What the program has sent, "" for nothing */
static const char *take(int fd)
{
	static char text[262144];
	size_t len = 0;
	ssize_t n;

	poll_control(3);
	while (len < sizeof(text) - 1 && (n = recv(fd, text + len, sizeof(text) - 1 - len, MSG_DONTWAIT)) > 0) {
		len += n;
		poll_control(1);
	}
	text[len] = '\0';
	return text;
}

static const char *ask(int fd, const char *request)
{
	if (send(fd, request, strlen(request), MSG_NOSIGNAL) < 0 || send(fd, "\n", 1, MSG_NOSIGNAL) < 0)
		return "";
	return take(fd);
}

/* The answer is this line */
static void expect(int fd, const char *request, const char *answer)
{
	const char *got = ask(fd, request);
	size_t len = strlen(answer);
	int ok = !strncmp(got, answer, len) && !strcmp(got + len, "\n");

	check(ok, request);
	if (!ok)
		printf("      got      %s      expected %s\n", got, answer);
}

static int count(const char *text, const char *part)
{
	int n = 0;

	for (; (text = strstr(text, part)); text++)
		n++;
	return n;
}

static int is_closed(int fd)
{
	char c;

	return recv(fd, &c, 1, MSG_DONTWAIT) == 0;
}

static char last_bytes[128];

/* The bytes that the program sends until it closes the connection or sends no more; the last of them are kept */
static size_t drain(int fd, int *lines, int *closed)
{
	static char text[sizeof(last_bytes) + 65536];
	const size_t keep = sizeof(last_bytes) - 1;
	size_t all = 0, len = 0;
	ssize_t n;
	int quiet = 0, i;

	*lines = *closed = 0;
	while (quiet < (listening ? 50 : 500) && !*closed) {
		if (listening)
			poll_control(1);
		else
			usleep(1000);
		n = recv(fd, text + len, sizeof(text) - len, MSG_DONTWAIT);
		*closed = (n == 0 || (n < 0 && errno == ECONNRESET));
		quiet = (n > 0) ? 0 : quiet + 1;
		if (n <= 0)
			continue;
		for (i = 0; i < n; i++)
			*lines += (text[len + i] == '\n');
		all += n;
		len += n;
		if (len > keep) {
			memmove(text, text + len - keep, keep);
			len = keep;
		}
	}
	memcpy(last_bytes, text, len);
	last_bytes[len] = '\0';
	return all;
}

/* What came last ends with this */
static int ended_with(const char *end)
{
	size_t len = strlen(last_bytes), n = strlen(end);

	return len >= n && !strcmp(last_bytes + len - n, end);
}

static void test_json(void)
{
	static const char *const bad[] = {
		"", "{", "{\"a\"}", "{\"a\":1,}", "[1,]", "[1 2]", "01", "1.", "-", "+1", "tru", "truex", "nan", "\"a",
		"\"\\x\"", "\"\\u12\"", "\"\\u0000\"", "\"\\ud800\"", "\"\\udc00\"", "\"\t\"", "{a:1}", "{1:1}", "1 1", "{}}", "\"a\"b",
		"[[[[[[[[[[1]]]]]]]]]]",
	};
	static json_node_t nodes[512];
	json_out_t out = { 0 };
	char text[4096];
	size_t i;

	for (i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		strcpy(text, bad[i]);
		if (json_parse(nodes, 512, text) == 0) {
			check(0, "refused:");
			printf("      %s\n", bad[i]);
		}
	}
	strcpy(text, " { \"a\" : [ 1 , -2.5e+3,true ,false,null,\"x\\\"\\\\\\/\\n\\u00e4\\ud83d\\ude00\" , { } , [ ] ] ,\"b\":0 } ");
	check(json_parse(nodes, 512, text) == 0, "a text with every kind of value is read");
	json_copy(&out, NULL, &nodes[0]);
	check(!strcmp(out.text, "{\"a\":[1,-2.5e+3,true,false,null,\"x\\\"\\\\/\\u000a\303\244\360\237\230\200\",{},[]],\"b\":0}"), "and written again");
	check(!strcmp(json_get(&nodes[0], "b")->text, "0") && !json_get(&nodes[0], "c"), "members are found by name");
	json_reset(&out);
	json_string(&out, NULL, "a\377\300\200\355\240\200z");
	check(!strcmp(out.text, "\"a\\ufffd\\ufffd\\ufffd\\ufffd\\ufffd\\ufffdz\""), "bytes that are no UTF-8 are replaced");
	json_reset(&out);
	json_number(&out, NULL, 169.625e6);
	json_number(&out, NULL, 0.1);
	json_number(&out, NULL, NAN);
	check(!strcmp(out.text, "169625000,0.1,null"), "numbers");
	{
		char list[12] = "";
		int rc[3];

		json_reset(&out);
		json_string(&out, NULL, "ab");
		for (i = 0; i < 3; i++)
			rc[i] = json_list_add(list, sizeof(list), &out);
		check(!rc[0] && !rc[1] && rc[2] == -ENOSPC && !strcmp(list, "[\"ab\",\"ab\"]"), "a list as text: an item without place is left out whole");
	}
	json_free(&out);
	strcpy(text, "[");
	for (i = 0; i < 600; i++)
		strcat(text, "1,");
	strcat(text, "1]");
	check(json_parse(nodes, 512, text) == -E2BIG, "too many values are refused");
	check(json_count_nodes("{\"a\":[1,2],\"b\":{}}") == 6, "the nodes of a text are counted");
}

static void test_operations(int fd)
{
	const char *got;
	char many[2048];
	int i;

	got = ask(fd, "{\"id\":1,\"op\":\"hello\"}");
	check(strstr(got, "{\"id\":1,\"ok\":true,\"program\":\"test\",\"version\":\"1.0\",\"protocol\":2,") == got
	      && strstr(got, "\"components\":[\"sdr/rx\",\"sdr/rx2\",\"program\"]}\n"), "hello");
	check(strstr(got, "\"root\":\"sdr\",\"kind\":\"radio\",\"has\":[],\"limits\":{\"clients\":16,\"streams\":8,\"values\":512,\"line\":65536,\"output\":4194304},\"components\"") != NULL,
	      "hello: what the program is and what it can take");
	check(strstr(ask(fd, "{\"op\":\"list\",\"addr\":\"program\"}"), "{\"path\":\"program\",\"kind\":\"program\",") != NULL, "list: the kind of a component");
	expect(fd, "{\"id\":\"x\",\"op\":\"get\",\"addr\":\"sdr/rx.gain\"}", "{\"id\":\"x\",\"ok\":true,\"value\":20}");
	expect(fd, "{\"op\":\"get\",\"addr\":\"sdr/rx.code\"}", "{\"ok\":true,\"value\":\"023\"}");
	expect(fd, "{\"op\":\"get\",\"addr\":\"sdr/rx.level\"}", "{\"ok\":true,\"value\":null}");
	expect(fd, "{\"op\":\"get\",\"addr\":\"sdr/rx\"}",
	       "{\"ok\":true,\"values\":{\"sdr/rx.gain\":20,\"sdr/rx.on\":true,\"sdr/rx.mode\":\"off\",\"sdr/rx.code\":\"023\",\"sdr/rx.name\":\"one\","
	       "\"sdr/rx.level\":null,\"sdr/rx.open\":false,\"sdr/rx.state\":\"off\",\"sdr/rx.count\":0,\"sdr/rx.text\":\"\",\"sdr/rx.reason\":null}}");
	status.open = -1;
	expect(fd, "{\"op\":\"get\",\"addr\":\"sdr/rx.open\"}", "{\"ok\":true,\"value\":null}");
	status.open = 0;
	check(count(ask(fd, "{\"op\":\"get\",\"addr\":\"sdr\"}"), "sdr/rx2.") == 5, "get of all below a path");
	expect(fd, "{\"op\":\"get\",\"addr\":\"sdr/r\"}", "{\"ok\":false,\"error\":\"ENOENT\",\"reason\":\"nothing at 'sdr/r'\"}");
	expect(fd, "{\"op\":\"get\",\"addr\":\"sdr/rx.x\"}", "{\"ok\":false,\"error\":\"ENOENT\",\"reason\":\"nothing at 'sdr/rx.x'\"}");

	expect(fd, "{\"id\":2,\"op\":\"set\",\"addr\":\"sdr/rx.gain\",\"value\":30.5}", "{\"id\":2,\"ok\":true,\"value\":30.5,\"applied\":\"live\"}");
	check(cfg.gain == 30.5 && applies == 1, "the gain is applied");
	expect(fd, "{\"op\":\"set\",\"addr\":\"sdr/rx.gain\",\"value\":30.5}", "{\"ok\":true,\"value\":30.5,\"applied\":\"unchanged\"}");
	check(applies == 1, "nothing is applied when nothing changes");
	check(strstr(ask(fd, "{\"op\":\"set\",\"addr\":\"sdr/rx.gain\",\"value\":61}"), "\"error\":\"ERANGE\"") && cfg.gain == 30.5, "out of range is refused");
	check(strstr(ask(fd, "{\"op\":\"set\",\"addr\":\"sdr/rx.gain\",\"value\":\"nan\"}"), "\"ok\":false") && cfg.gain == 30.5, "nan is refused");
	check(strstr(ask(fd, "{\"op\":\"set\",\"addr\":\"sdr/rx.code\",\"value\":\"777777777777\"}"), "\"error\":\"ERANGE\"") && cfg.code == 023, "a number too large for the setting is refused");
	check(strstr(ask(fd, "{\"op\":\"set\",\"addr\":\"sdr/rx.gain\",\"value\":null}"), "\"error\":\"EINVAL\"") != NULL, "null is no value");
	got = ask(fd, "{\"op\":\"set\",\"addr\":\"sdr/rx.code\",\"value\":\"7777\"}");
	check(strstr(got, "\"value\":\"777\"") && strstr(got, "\"notice\":[\""), "a limited value comes with a notice");
	expect(fd, "{\"op\":\"set\",\"addr\":\"sdr/rx\",\"values\":{\"mode\":\"tone\",\"gain\":10}}",
	       "{\"ok\":true,\"values\":{\"mode\":\"tone\",\"gain\":10},\"applied\":\"reinit\"}");
	expect(fd, "{\"op\":\"set\",\"addr\":\"sdr/rx\",\"values\":{\"mode\":\"tone\",\"gain\":12}}",
	       "{\"ok\":true,\"values\":{\"mode\":\"tone\",\"gain\":12},\"applied\":\"live\"}");
	expect(fd, "{\"op\":\"set\",\"addr\":\"sdr/rx\",\"values\":{\"mode\":\"tone\",\"gain\":10}}",
	       "{\"ok\":true,\"values\":{\"mode\":\"tone\",\"gain\":10},\"applied\":\"live\"}");
	expect(fd, "{\"op\":\"set\",\"addr\":\"sdr/rx\",\"values\":{\"mode\":\"tone\",\"gain\":10}}",
	       "{\"ok\":true,\"values\":{\"mode\":\"tone\",\"gain\":10},\"applied\":\"unchanged\"}");
	expect(fd, "{\"op\":\"set\",\"addr\":\"sdr/rx\",\"values\":{\"gain\":11,\"on\":false}}", "{\"ok\":false,\"error\":\"EINVAL\",\"reason\":\"a mode needs on\"}");
	check(cfg.gain == 10 && cfg.on, "a refused change changes nothing");
	expect(fd, "{\"op\":\"set\",\"addr\":\"sdr/rx\",\"values\":{\"gain\":11,\"x\":1}}", "{\"ok\":false,\"error\":\"ENOENT\",\"reason\":\"'x': no such setting\"}");
	check(cfg.gain == 10, "nor does one with an unknown name");
	expect(fd, "{\"op\":\"set\",\"addr\":\"sdr/rx.name\",\"value\":\"two\"}",
	       "{\"ok\":false,\"error\":\"ENOTSUP\",\"reason\":\"name: only at the start of the program\"}");
	expect(fd, "{\"op\":\"set\",\"addr\":\"sdr/rx2.gain\",\"value\":1}",
	       "{\"ok\":false,\"error\":\"ENOTSUP\",\"reason\":\"gain: only at the start of the program\"}");
	check(strstr(ask(fd, "{\"op\":\"set\",\"addr\":\"sdr/rx.level\",\"value\":1}"), "\"error\":\"EPERM\"") != NULL, "status cannot be set");
	check(strstr(ask(fd, "{\"op\":\"set\",\"addr\":\"sdr/rx.gain\"}"), "\"error\":\"EINVAL\"") != NULL, "set without a value");

	expect(fd, "{\"op\":\"do\",\"addr\":\"sdr/rx.page\",\"args\":{\"ric\":1234,\"text\":\"hi\"}}", "{\"ok\":true,\"result\":{\"number\":7}}");
	check(last_page.ric == 1234 && !strcmp(last_page.text, "hi"), "the action has its arguments");
	expect(fd, "{\"op\":\"do\",\"addr\":\"sdr/rx.page\"}", "{\"ok\":false,\"error\":\"EINVAL\",\"reason\":\"an empty page\"}");
	check(last_page.ric == 8, "an argument that is not given has its default");
	expect(fd, "{\"op\":\"do\",\"addr\":\"sdr/rx.call\",\"args\":{\"ric\":9}}", "{\"ok\":false,\"error\":\"EINVAL\",\"reason\":\"text is missing\"}");
	check(strstr(ask(fd, "{\"op\":\"do\",\"addr\":\"sdr/rx.call\",\"args\":{\"text\":\"1234\"}}"), "text: '1234' is not ") && strstr(ask(fd, "{\"op\":\"do\",\"addr\":\"sdr/rx.call\",\"args\":{\"text\":\"x123\"}}"), "EINVAL")
	   && last_page.ric == 8, "a required argument of another form is refused before the action runs");
	check(strstr(ask(fd, "{\"op\":\"do\",\"addr\":\"sdr/rx.call\",\"args\":{\"text\":\"123\"}}"), "\"ok\":true") && !strcmp(last_page.text, "123")
	   && strstr(ask(fd, "{\"op\":\"do\",\"addr\":\"sdr/rx.call\",\"args\":{\"text\":\"0x1f\"}}"), "\"ok\":true"), "each form of the pattern is taken");
	got = ask(fd, "{\"op\":\"list\",\"addr\":\"sdr/rx\"}");
	check(strstr(got, "{\"name\":\"text\",\"type\":\"string\",\"required\":true,\"pattern\":\"[0-9]{3}|0x[0-9a-f]+\",") && count(got, "\"required\":true") == 1
	   && strstr(got, "\"result\":[{\"name\":\"number\",\"type\":\"int\",\"help\":\"of the call\"}]"), "list tells what is required and the members of the result");
	expect(fd, "{\"op\":\"do\",\"addr\":\"sdr/rx.page\",\"args\":{\"x\":1}}", "{\"ok\":false,\"error\":\"EINVAL\",\"reason\":\"'x': no such argument\"}");
	expect(fd, "{\"op\":\"do\",\"addr\":\"sdr/rx.gain\"}", "{\"ok\":false,\"error\":\"ENOENT\",\"reason\":\"nothing at 'sdr/rx.gain'\"}");

	got = ask(fd, "{\"op\":\"list\",\"addr\":\"sdr/rx\"}");
	check(strstr(got, "{\"name\":\"gain\",\"type\":\"double\",\"unit\":\"dB\",\"default\":20,\"min\":0,\"max\":60,\"range\":\"refuse\",\"apply\":\"live\"}")
	      && strstr(got, "{\"name\":\"mode\",\"type\":\"enum\",\"default\":\"off\",\"choices\":[\"off\",\"tone\",\"code\"],\"apply\":\"reinit\"}")
	      && strstr(got, "{\"name\":\"page\",\"args\":[{\"name\":\"ric\""), "list");
	got = ask(fd, "{\"op\":\"list\",\"addr\":\"sdr/rx2\"}");
	check(count(got, "\"apply\":\"restart\"") == 5, "without apply all settings are for the start");
	check(strstr(got, "\"default\":20,\"min\":-3,\"max\":71.5,") && strstr(got, "\"length\":15,\"choices\":[\"one\",\"two\"],") && strstr(got, "\"min\":0,\"max\":511,"),
	      "the range and the choices of the device, else those of the table");
	check(strstr(ask(fd, "{\"op\":\"x\"}"), "\"error\":\"EINVAL\"") && strstr(ask(fd, "[]"), "\"error\":\"EINVAL\"")
	      && strstr(ask(fd, "{\"op\":\"get\",\"addr\":1}"), "\"error\":\"EINVAL\"") && strstr(ask(fd, "x"), "\"error\":\"EINVAL\""), "wrong requests are answered");
	check(count(ask(fd, "{\"op\":\"hello\"}\r\n\n{\"op\":\"hello\"}"), "\n") == 2, "two requests at once, CR LF, an empty line");
	expect(fd, "{\"id\":3,\"op\":\"get\",\"x\":[[[[[[[[[1]]]]]]]]]}", "{\"ok\":false,\"error\":\"E2BIG\",\"reason\":\"too many values or too deep\"}");
	strcpy(many, "{\"id\":3,\"op\":\"get\",\"x\":[");
	for (i = 0; i < 600; i++)
		strcat(many, "1,");
	strcat(many, "1]}");
	expect(fd, many, "{\"ok\":false,\"error\":\"E2BIG\",\"reason\":\"too many values or too deep\"}");
	expect(fd, "{\"id\":3,\"op\":", "{\"ok\":false,\"error\":\"EINVAL\",\"reason\":\"one JSON object per line expected\"}");
}

static void test_subscription(int fd)
{
	const char *got, *stamp;
	char *end = NULL;
	double at;
	int reads;

	reads = status_reads;
	poll_control(100);
	check(status_reads == reads, "without a subscriber nothing is read");
	got = ask(fd, "{\"id\":5,\"op\":\"subscribe\",\"addr\":\"sdr/rx\",\"every\":0.1}");
	check(strstr(got, "{\"id\":5,\"ok\":true,\"every\":0.1,\"covers\":1}\n") == got && count(got, "\"event\":\"snapshot\"") == 11
	      && count(got, "\"event\":\"synced\"") == 1 && strstr(got, "\"seq\":12,"), "subscribe: the snapshot, then synced");
	poll_control(100);
	check(!take(fd)[0], "no change, no event");
	reads = status_reads;
	poll_control(100);
	check(status_reads - reads >= 9 && status_reads - reads <= 11, "read every 0.1 s");
	status.level = -3.5;
	status.reason = "noise";
	cfg.gain = 40;
	poll_control(12);
	got = take(fd);
	check(count(got, "\"event\":\"changed\"") == 3 && strstr(got, "\"addr\":\"sdr/rx.level\"") && strstr(got, "\"value\":\"noise\"}")
	      && strstr(got, "\"value\":40}"), "only what changed is told");
	control_event(&rx, "heard", &(heard_t){ 1234, "a \"b\"" });
	control_event(&rx, "full", NULL);
	control_event(&rx, "none", NULL);
	control_event(&fixed, "heard", &(heard_t){ 1, "" });
	poll_control(1);
	got = take(fd);
	check(count(got, "\n") == 2 && strstr(got, "{\"event\":\"happened\",\"addr\":\"sdr/rx.heard\",\"seq\":") == got && count(got, "\"number\":") == 2
	      && strstr(got, "\"values\":{\"ric\":1234,\"text\":\"a \\\"b\\\"\"}}") && strstr(got, "\"sdr/rx.full\"") && strstr(got, "\"values\":{}}"), "what happens is told once");
	stamp = strstr(got, "\"t\":");
	at = stamp ? strtod(stamp + 4, &end) : 0.0;
	check(stamp && end > stamp + 4 && (*end == ',' || *end == '}') && fabs(at - (double)time(NULL)) < 5.0,
	      "the time of an event is a number of seconds since 1970");
	control_remove(&rx);
	control_event(&rx, "heard", &(heard_t){ 1234, "" });
	poll_control(12);
	got = take(fd);
	check(strstr(got, "{\"event\":\"removed\",\"addr\":\"sdr/rx\"") == got && count(got, "\n") == 1, "a component removed");
	control_add(&rx);
	poll_control(1);
	got = take(fd);
	check(strstr(got, "{\"event\":\"added\",\"addr\":\"sdr/rx\",") == got && count(got, "\n") == 1
	      && strstr(got, "\"values\":{\"gain\":40,\"on\":true,\"mode\":\"tone\",\"code\":\"777\",\"name\":\"one\",\"level\":-3.5,\"open\":false,"
			     "\"state\":\"off\",\"count\":0,\"text\":\"\",\"reason\":\"noise\"}}"), "and offered again: one line with all its values");
	expect(fd, "{\"op\":\"unsubscribe\",\"addr\":\"sdr/rx\"}", "{\"ok\":true}");
	status.level = 1;
	poll_control(12);
	control_event(&rx, "heard", &(heard_t){ 1234, "" });
	poll_control(12);
	check(!take(fd)[0], "no events after unsubscribe");
}

/* A subscription to one value, and to addresses where nothing is */
/* The events that a client has missed */
static void test_history(int fd)
{
	char request[100], first[40], second[40];
	unsigned long number;
	const char *got;
	int i;

	history_clear();
	expect(fd, "{\"id\":1,\"op\":\"history\"}", "{\"id\":1,\"ok\":true,\"events\":[]}");
	control_event(&rx, "heard", &(heard_t){ 1234, "a \"b\"" });
	control_event(&rx, "full", NULL);
	got = ask(fd, "{\"id\":2,\"op\":\"history\"}");
	number = strstr(got, "\"number\":") ? strtoul(strstr(got, "\"number\":") + 9, NULL, 10) : 0;
	snprintf(first, sizeof(first), "\"number\":%lu,", number);
	snprintf(second, sizeof(second), "\"number\":%lu,", number + 1);
	check(number > 0 && strstr(got, "{\"id\":2,\"ok\":true,\"events\":[{\"addr\":\"sdr/rx.heard\",") == got && strstr(got, second)
	      && strstr(got, "\"values\":{\"ric\":1234,\"text\":\"a \\\"b\\\"\"}},{\"addr\":\"sdr/rx.full\",") && count(got, "\"addr\"") == 2, "history: the events so far");
	snprintf(request, sizeof(request), "{\"op\":\"history\",\"addr\":\"sdr/rx\",\"after\":%lu}", number);
	got = ask(fd, request);
	check(count(got, "\"addr\"") == 1 && strstr(got, second), "those after a number, below a path");
	got = ask(fd, "{\"op\":\"history\",\"addr\":\"sdr/rx.heard\"}");
	check(count(got, "\"addr\"") == 1 && strstr(got, first), "those of one address");
	check(!strstr(ask(fd, "{\"op\":\"history\",\"addr\":\"sdr/r\"}"), "\"addr\""), "a part of a name is no path");
	check(!!strstr(ask(fd, "{\"op\":\"history\",\"after\":-1}"), "EINVAL"), "a negative number is refused");
	/* a frequent event does not push out another one */
	for (i = 0; i < 150; i++)
		control_event(&rx, "heard", &(heard_t){ i, "x" });
	got = ask(fd, "{\"op\":\"history\"}");
	check(count(got, "\"sdr/rx.heard\"") == 100 && count(got, "\"sdr/rx.full\"") == 1 && strstr(got, "\"ric\":50,") && !strstr(got, "\"ric\":49,")
	      && strstr(got, "\"ric\":149,"), "the last 100 of each event are kept");
	snprintf(request, sizeof(request), "{\"op\":\"history\",\"after\":%lu}", number + 151);
	check(!strstr(ask(fd, request), "\"addr\""), "nothing after the last one");
}

static int any_event(const char __attribute__((unused)) *event, const char __attribute__((unused)) *addr)
{
	return 1;
}

/* The history has at most 1 MB */
static void test_history_size(void)
{
	static char values[30010];
	json_out_t out = { 0 };
	unsigned long number = 0;
	int i, n;

	history_clear();
	memset(values, '1', sizeof(values) - 1);
	for (i = 0; i < 60; i++)
		number = history_add("a.b", 1.5, values);
	json_open(&out, NULL, '{');
	history_write(&out, "", 0, any_event);
	json_close(&out, '}');
	n = count(out.text, "\"number\"");
	check(!out.nomem && n == (1 << 20) / 30100 && strstr(out.text, "\"addr\":\"a.b\"") != NULL, "above 1 MB the oldest events go");
	json_reset(&out);
	json_open(&out, NULL, '{');
	history_write(&out, "", number - 1, any_event);
	json_close(&out, '}');
	check(count(out.text, "\"number\"") == 1, "the last one is there");
	json_free(&out);
	history_clear();
}

static void test_field_subscription(int fd)
{
	const char *got;

	got = ask(fd, "{\"id\":6,\"op\":\"subscribe\",\"addr\":\"sdr/rx.level\",\"every\":0.1}");
	check(strstr(got, "{\"id\":6,\"ok\":true,\"every\":0.1,\"covers\":1}\n{\"event\":\"snapshot\",\"addr\":\"sdr/rx.level\",") == got
	      && count(got, "\n") == 3 && strstr(got, "{\"event\":\"synced\",\"addr\":\"sdr/rx.level\","), "subscribe to one value: its snapshot, then synced");
	status.level = -7;
	status.open = 1;
	cfg.gain = 41;
	control_event(&rx, "full", NULL);
	poll_control(12);
	got = take(fd);
	check(count(got, "\n") == 1 && strstr(got, "{\"event\":\"changed\",\"addr\":\"sdr/rx.level\",") == got && strstr(got, "\"value\":-7}"), "only this value is told");
	expect(fd, "{\"op\":\"unsubscribe\",\"addr\":\"sdr/rx.level\"}", "{\"ok\":true}");
	status.level = -8;
	poll_control(12);
	check(!take(fd)[0], "no events after unsubscribe");
	expect(fd, "{\"op\":\"subscribe\",\"addr\":\"sdr/rx.nope\"}", "{\"ok\":false,\"error\":\"ENOENT\",\"reason\":\"nothing at 'sdr/rx.nope'\"}");
	expect(fd, "{\"op\":\"subscribe\",\"addr\":\"nope.level\"}", "{\"ok\":false,\"error\":\"ENOENT\",\"reason\":\"nothing at 'nope.level'\"}");
	expect(fd, "{\"op\":\"subscribe\",\"addr\":\"sdr/rx.heard\"}", "{\"ok\":false,\"error\":\"ENOENT\",\"reason\":\"nothing at 'sdr/rx.heard'\"}");
	got = ask(fd, "{\"op\":\"subscribe\",\"addr\":\"nope/nope\"}");
	check(strstr(got, "{\"ok\":true,\"every\":0.1,\"covers\":0}\n{\"event\":\"synced\",\"addr\":\"nope/nope\",") == got && count(got, "\n") == 2,
	      "a path without a component is accepted, it covers none");
	check(strstr(ask(fd, "{\"op\":\"subscribe\",\"addr\":\"sdr\"}"), "{\"ok\":true,\"every\":0.1,\"covers\":2}\n") != NULL, "a path above two components covers two");
	expect(fd, "{\"op\":\"unsubscribe\",\"addr\":\"nope/nope\"}", "{\"ok\":true}");
	expect(fd, "{\"op\":\"unsubscribe\",\"addr\":\"sdr\"}", "{\"ok\":true}");
}

/* Subscriptions of one connection that cover the same values */
static void test_overlap(int fd)
{
	const char *got;

	got = ask(fd, "{\"op\":\"subscribe\",\"addr\":\"sdr\",\"every\":0.1}");
	check(count(got, "\"event\":\"snapshot\"") == 16 && count(got, "\"covers\":2") == 1, "a subscription to two components");
	got = ask(fd, "{\"op\":\"subscribe\",\"addr\":\"sdr/rx\",\"every\":0.1}");
	check(count(got, "\"event\":\"snapshot\"") == 11 && count(got, "\n") == 13, "a second one to one of them has its whole snapshot");
	status.level = -9;
	cfg.gain = 42;
	poll_control(12);
	got = take(fd);
	check(count(got, "\"addr\":\"sdr/rx.level\"") == 1 && count(got, "\"addr\":\"sdr/rx.gain\"") == 1 && count(got, "\"addr\":\"sdr/rx2.gain\"") == 1
	      && count(got, "\n") == 3, "a change that both cover is told once");
	control_event(&rx, "full", NULL);
	check(count(take(fd), "\n") == 1, "what happens is told once");
	got = ask(fd, "{\"op\":\"subscribe\",\"addr\":\"sdr/rx.count\",\"every\":0.1}");
	check(count(got, "\"event\":\"snapshot\"") == 1 && count(got, "\n") == 3, "a third one to one value has its snapshot");
	status.count = 5;
	poll_control(12);
	check(count(take(fd), "\n") == 1, "a change that three cover is told once");

	expect(fd, "{\"op\":\"unsubscribe\",\"addr\":\"sdr\"}", "{\"ok\":true}");
	cfg.gain = 43;
	poll_control(12);
	got = take(fd);
	check(count(got, "\"addr\":\"sdr/rx.gain\"") == 1 && count(got, "\n") == 1, "one of them ended: the other still tells its component, and only that");
	expect(fd, "{\"op\":\"unsubscribe\",\"addr\":\"sdr/rx\"}", "{\"ok\":true}");
	status.level = -10;
	status.count = 6;
	poll_control(12);
	got = take(fd);
	check(count(got, "\"addr\":\"sdr/rx.count\"") == 1 && count(got, "\n") == 1, "the one to one value is left: only that value");
	control_remove(&rx);
	poll_control(12);
	got = take(fd);
	check(strstr(got, "{\"event\":\"removed\",\"addr\":\"sdr/rx\"") == got && count(got, "\n") == 1, "its component removed");
	control_add(&rx);
	poll_control(12);
	got = take(fd);
	check(count(got, "\"addr\":\"sdr/rx.count\"") == 1 && count(got, "\n") == 1, "and offered again");
	expect(fd, "{\"op\":\"unsubscribe\",\"addr\":\"sdr/rx.count\"}", "{\"ok\":true}");

	/* the shorter interval counts where two cover a component */
	ask(fd, "{\"op\":\"subscribe\",\"addr\":\"sdr\",\"every\":1}");
	ask(fd, "{\"op\":\"subscribe\",\"addr\":\"sdr/rx\",\"every\":0.1}");
	poll_control(100);
	take(fd);
	cfg.code = 7;
	poll_control(12);
	got = take(fd);
	check(count(got, "\"addr\":\"sdr/rx.code\"") == 1 && count(got, "\n") == 1, "the component of both is told after the shorter interval");
	poll_control(100);
	got = take(fd);
	check(count(got, "\"addr\":\"sdr/rx2.code\"") == 1 && count(got, "\n") == 1, "the other one after the longer");
	/* a change that waits for its interval is not lost by the snapshot of a new subscription */
	cfg.code = 8;
	got = ask(fd, "{\"id\":9,\"op\":\"subscribe\",\"addr\":\"sdr/rx2.code\",\"every\":0.1}");
	check(count(got, "\"event\":\"changed\",\"addr\":\"sdr/rx.code\"") == 1 && count(got, "\"event\":\"changed\",\"addr\":\"sdr/rx2.code\"") == 1
	      && count(got, "\"event\":\"snapshot\",\"addr\":\"sdr/rx2.code\"") == 1 && count(got, "\n") == 5
	      && strstr(got, "{\"id\":9,") > strstr(got, "\"changed\""), "a new subscription: what waits is told first, then its snapshot");
	poll_control(120);
	check(!take(fd)[0], "and not again");
	expect(fd, "{\"op\":\"unsubscribe\",\"addr\":\"sdr\"}", "{\"ok\":true}");
	expect(fd, "{\"op\":\"unsubscribe\",\"addr\":\"sdr/rx\"}", "{\"ok\":true}");
	expect(fd, "{\"op\":\"unsubscribe\",\"addr\":\"sdr/rx2.code\"}", "{\"ok\":true}");
}

/* Events that a request causes */
static void test_answer_first(int fd)
{
	const char *got, *reply, *event;
	int other = client(control_where());

	ask(fd, "{\"op\":\"subscribe\",\"addr\":\"sdr/rx\",\"every\":0.1}");
	ask(other, "{\"op\":\"subscribe\",\"addr\":\"sdr/rx\",\"every\":0.1}");
	got = ask(fd, "{\"id\":31,\"op\":\"do\",\"addr\":\"sdr/rx.page\",\"args\":{\"ric\":9,\"text\":\"x\"}}");
	reply = strstr(got, "{\"id\":31,\"ok\":true,");
	event = strstr(got, "\"addr\":\"sdr/rx.heard\"");
	check(reply == got && event && count(got, "\n") == 2, "an action that raises an event: its answer is first");
	check(count(take(other), "\"addr\":\"sdr/rx.heard\"") == 1, "another client has the event too");
	got = ask(fd, "{\"id\":32,\"op\":\"set\",\"addr\":\"sdr/rx.code\",\"value\":\"111\"}");
	reply = strstr(got, "{\"id\":32,\"ok\":true,");
	event = strstr(got, "\"addr\":\"sdr/rx.full\"");
	check(reply == got && event, "a change of a setting that raises an event: its answer is first");
	poll_control(12);
	take(fd);
	got = ask(fd, "{\"id\":33,\"op\":\"do\",\"addr\":\"sdr/rx.page\",\"args\":{\"ric\":9}}");
	check(strstr(got, "{\"id\":33,\"ok\":false,") == got && count(got, "\n") == 1, "a refused action: only its answer");
	take(other);
	close(other);
	ask(fd, "{\"op\":\"set\",\"addr\":\"sdr/rx.code\",\"value\":\"23\"}");
	expect(fd, "{\"op\":\"unsubscribe\",\"addr\":\"sdr/rx\"}", "{\"ok\":true}");
}

/* Components that come and go while a client is subscribed */
static void test_rows(int fd)
{
	const char *got, *first, *second;
	int other = client(control_where()), reads;

	reads = status_reads;
	control_add(&row);
	control_remove(&row);
	check(status_reads == reads, "a component that nobody covers is not read when it goes");
	got = ask(fd, "{\"op\":\"subscribe\",\"addr\":\"row\",\"every\":10}");
	check(strstr(got, "\"covers\":0}") != NULL, "a subscription to a path where rows will come");
	ask(other, "{\"op\":\"subscribe\",\"addr\":\"\",\"every\":10}");

	status.count = 21;
	control_add(&row);
	control_remove(&row);
	got = take(fd);
	first = strstr(got, "{\"event\":\"added\",\"addr\":\"row/1\",");
	second = strstr(got, "{\"event\":\"removed\",\"addr\":\"row/1\",");
	check(first == got && second > first && count(got, "\n") == 2 && strstr(got, "\"count\":21,"), "added and removed within one pass: both are told, with its values");
	got = take(other);
	check(count(got, "\"event\":\"added\"") == 1 && count(got, "\"event\":\"removed\"") == 1, "to each client that covers it");

	control_add(&row);
	control_poll(now += 0.005);
	got = take(fd);
	check(strstr(got, "{\"event\":\"added\",\"addr\":\"row/1\",") == got && count(got, "\n") == 1, "added: told at the next pass, not at the interval");
	status.count = 22;
	control_changed(&row);
	got = take(fd);
	check(strstr(got, "{\"event\":\"changed\",\"addr\":\"row/1.count\",") == got && count(got, "\n") == 1 && strstr(got, "\"value\":22}"),
	      "a change that the program tells: at once, only what differs");
	control_changed(&row);
	check(!take(fd)[0], "told again without a change: nothing");
	control_changed_later(&row);
	status.count = 25;
	control_poll(now += 0.005);
	got = take(fd);
	check(strstr(got, "{\"event\":\"changed\",\"addr\":\"row/1.count\",") == got && count(got, "\n") == 1 && strstr(got, "\"value\":25}"),
	      "a change that the program makes after it has told: at the next pass");
	status.count = 23;
	control_remove(&row);
	got = take(fd);
	first = strstr(got, "{\"event\":\"changed\",\"addr\":\"row/1.count\",");
	second = strstr(got, "{\"event\":\"removed\",\"addr\":\"row/1\",");
	check(first == got && second > first && count(got, "\n") == 2, "removed: its last change, then removed");

	control_add(&row);
	take(fd);
	control_remove(&row);
	control_add(&row);
	got = take(fd);
	first = strstr(got, "{\"event\":\"removed\",\"addr\":\"row/1\",");
	second = strstr(got, "{\"event\":\"added\",\"addr\":\"row/1\",");
	check(first == got && second > first && count(got, "\n") == 2, "removed and offered again at the same path: in this order");
	status.count = 24;
	reads = status_reads;
	control_remove_gone(&row);
	got = take(fd);
	check(strstr(got, "{\"event\":\"removed\",\"addr\":\"row/1\",") == got && count(got, "\n") == 1 && status_reads == reads,
	      "removed after its object is gone: nothing is read");

	take(other);
	got = ask(fd, "{\"id\":41,\"op\":\"do\",\"addr\":\"sdr/rx.page\",\"args\":{\"ric\":10,\"text\":\"x\"}}");
	first = strstr(got, "{\"id\":41,\"ok\":true,");
	second = strstr(got, "{\"event\":\"added\",\"addr\":\"row/1\",");
	check(first == got && second > first && count(got, "\n") == 2, "an action that offers a component: its answer, then added");
	check(count(take(other), "\"event\":\"added\",\"addr\":\"row/1\"") == 1, "the other client has it once");
	got = ask(fd, "{\"id\":42,\"op\":\"do\",\"addr\":\"sdr/rx.page\",\"args\":{\"ric\":11,\"text\":\"x\"}}");
	first = strstr(got, "{\"id\":42,\"ok\":true,");
	second = strstr(got, "{\"event\":\"removed\",\"addr\":\"row/1\",");
	check(first == got && second > first && count(got, "\n") == 2, "an action that removes it: its answer, then removed");

	expect(fd, "{\"op\":\"unsubscribe\",\"addr\":\"row\"}", "{\"ok\":true}");
	control_add(&row);
	control_changed(&row);
	control_remove(&row);
	check(!take(fd)[0], "no rows after unsubscribe");
	check(count(take(other), "\"addr\":\"row/1\"") == 3, "the other client still has them");
	status.count = 6;
	close(other);
	poll_control(3);
}

static void run_tool(const char *path, const char *args, int status, const char *expected);

/* Moments, and values that count time */
static void test_time(int fd)
{
	const char *got;
	int i, lines = 0;

	timed = (timed_t){ .at = 1766678400.25, .run = 1.5, .n = 1 };
	control_add(&timer);
	got = ask(fd, "{\"op\":\"list\",\"addr\":\"timer/1\"}");
	check(strstr(got, "{\"name\":\"at\",\"type\":\"time\"}") && strstr(got, "{\"name\":\"run\",\"type\":\"double\",\"unit\":\"s\",\"ticks\":true}"),
	      "list: a moment has the type time, a value that counts has ticks");
	expect(fd, "{\"op\":\"get\",\"addr\":\"timer/1.at\"}", "{\"ok\":true,\"value\":1766678400.25}");
	timed.at = NAN;
	expect(fd, "{\"op\":\"get\",\"addr\":\"timer/1.at\"}", "{\"ok\":true,\"value\":null}");
	got = ask(fd, "{\"op\":\"subscribe\",\"addr\":\"timer\",\"every\":0.05}");
	check(strstr(got, "\"addr\":\"timer/1.run\"") && strstr(got, "\"value\":1.5}"), "the snapshot has the value that counts");
	for (i = 0; i < 100; i++) {
		timed.run += 0.0078125;
		poll_control(1);
		lines += count(take(fd), "\n");
	}
	check(lines == 0, "a value that counts gives no line while it counts");
	expect(fd, "{\"op\":\"get\",\"addr\":\"timer/1.run\"}", "{\"ok\":true,\"value\":2.28125}");
	timed.n = 2;
	timed.at = 1766678401.5;
	timed.run += 0.5;
	control_changed(&timer);
	got = take(fd);
	check(count(got, "\n") == 2 && strstr(got, "\"addr\":\"timer/1.at\"") && strstr(got, "\"value\":1766678401.5}") && strstr(got, "\"addr\":\"timer/1.n\""),
	      "the other values of its component are told, a moment as a number");
	control_remove(&timer);
	control_add(&timer);
	got = take(fd);
	check(strstr(got, "\"values\":{\"at\":1766678401.5,\"run\":2.78125,\"n\":2}}") != NULL, "added has all values");
	expect(fd, "{\"op\":\"unsubscribe\",\"addr\":\"timer\"}", "{\"ok\":true}");
	got = ask(fd, "{\"op\":\"subscribe\",\"addr\":\"timer/1.run\",\"every\":0.05}");
	check(count(got, "\"event\":\"snapshot\"") == 1, "a subscription to the value that counts has its snapshot");
	timed.run += 1.0;
	poll_control(12);
	check(!take(fd)[0], "and no changes");
	expect(fd, "{\"op\":\"unsubscribe\",\"addr\":\"timer/1.run\"}", "{\"ok\":true}");
	run_tool(control_where(), "list timer/1", 0, "  timer/1.at  (time)\n  timer/1.run  (double, s, ticks)\n");
	control_remove(&timer);
}

static void test_clients(const char *path)
{
	static char big[70000];
	int fd[16], i, n, slow, other, lines, closed, many;
	const char *got;

	fd[0] = client(path);
	memset(big, ' ', sizeof(big));
	for (i = 0; i < (int)sizeof(big); i += n) {
		n = send(fd[0], big + i, sizeof(big) - i, MSG_DONTWAIT | MSG_NOSIGNAL);
		if (n <= 0)
			break;
		poll_control(2);
	}
	got = take(fd[0]);
	poll_control(2);
	check(strstr(got, "\"error\":\"E2BIG\"") != NULL, "a line without an end is refused");
	close(fd[0]);

	/* a client that asks and does not read is dropped when 4 MiB wait, the others go on */
	slow = client(path);
	other = client(path);
	fcntl(slow, F_SETFL, O_NONBLOCK);
	many = (5 << 20) / strlen(ask(other, "{\"op\":\"list\"}"));
	for (i = 0; i < many; i++) {
		if (send(slow, "{\"op\":\"list\"}\n", 14, MSG_NOSIGNAL) < 0)
			break;
		if (i % 8 == 7)
			poll_control(1);
	}
	drain(slow, &lines, &closed);
	check(closed, "a client that does not read is closed");
	check(ended_with("]}\n{\"event\":\"closing\",\"reason\":\"output not read\"}\n"), "after a whole line and a line that says why");
	check(strstr(ask(other, "{\"op\":\"hello\"}"), "\"ok\":true") != NULL, "another one is served");
	close(slow);
	/* the same with answers of 60000 bytes, of which the socket takes a part */
	slow = client(path);
	fcntl(slow, F_SETFL, O_NONBLOCK);
	memset(big, 'x', 60000);
	memcpy(big, "{\"id\":\"", 7);
	strcpy(big + 60000, "\",\"op\":\"hello\"}\n");
	for (i = 0; i < 90; i++) {
		if (send(slow, big, strlen(big), MSG_NOSIGNAL) < 0)
			break;
		poll_control(2);
		/* it reads once: the program sends on from the middle of an answer */
		for (n = 0; i == 10 && n < 150000; n += 1000) {
			if (recv(slow, big + 61000, 1000, MSG_DONTWAIT) != 1000)
				break;
		}
	}
	drain(slow, &lines, &closed);
	check(closed && ended_with("]}\n{\"event\":\"closing\",\"reason\":\"output not read\"}\n"), "long answers: also after a whole line");
	close(slow);
	close(other);
	poll_control(2);

	/* with the one of the tests before */
	for (i = 0; i < 16; i++) {
		fd[i] = client(path);
		poll_control(2);
	}
	check(strstr(ask(fd[14], "{\"op\":\"hello\"}"), "\"ok\":true") != NULL, "16 clients");
	check(!strcmp(take(fd[15]), "{\"event\":\"closing\",\"reason\":\"too many clients\"}\n") && is_closed(fd[15]), "the next one is told why and closed");
	run_tool(path, "hello", 2, "The program closes the connection: too many clients.\n");
	for (i = 0; i < 16; i++)
		close(fd[i]);
	poll_control(2);
	/* half a request, then gone */
	fd[0] = client(path);
	i = send(fd[0], "{\"op\":", 6, 0);
	poll_control(2);
	close(fd[0]);
	poll_control(2);
	fd[0] = client(path);
	check(i == 6 && strstr(ask(fd[0], "{\"op\":\"hello\"}"), "\"ok\":true"), "a place is free again");
	close(fd[0]);
	poll_control(2);
}

/* A client that closes its sending side after its requests, as a pipe into the socket does */
static void test_half_close(const char *path)
{
	static char requests[65536];
	int fd, i, many, lines, closed;
	size_t one, all;

	fd = client(path);
	one = strlen(ask(fd, "{\"op\":\"list\"}"));
	/* more answers than the socket takes at once */
	many = 1000000 / one + 1;
	for (i = 0; i < many; i++)
		strcat(requests, "{\"op\":\"list\"}\n");
	i = send(fd, requests, strlen(requests), MSG_NOSIGNAL);
	shutdown(fd, SHUT_WR);
	all = drain(fd, &lines, &closed);
	check(i == (int)strlen(requests) && all == many * one && lines == many && closed, "the sending side closed: all requests are answered, then it is closed");
	if (all != many * one)
		printf("      got %zu bytes in %d lines of %zu in %d\n", all, lines, many * one, many);
	close(fd);

	fd = client(path);
	i = send(fd, "{\"op\":\"hello\"}\n{\"op\":", 21, MSG_NOSIGNAL);
	shutdown(fd, SHUT_WR);
	drain(fd, &lines, &closed);
	check(i == 21 && lines == 1 && closed, "half a request before the end is dropped");
	close(fd);

	/* answers that are not taken wait 5 s */
	fd = client(path);
	i = send(fd, requests, strlen(requests), MSG_NOSIGNAL);
	shutdown(fd, SHUT_WR);
	poll_control(600);
	all = drain(fd, &lines, &closed);
	check(all < many * one && closed, "the sending side closed and nothing read: closed after a time");
	close(fd);
	poll_control(2);
}

/* A connection that sends no request is closed after 30 s */
static void test_idle(const char *path)
{
	int silent, half, asked;

	silent = client(path);
	half = client(path);
	asked = client(path);
	check(send(half, "{\"op\":", 6, MSG_NOSIGNAL) == 6 && strstr(ask(asked, "{\"op\":\"hello\"}"), "\"ok\":true"), "three connections, one has sent a request");
	poll_control(2900);
	check(!take(silent)[0] && !is_closed(silent), "29 s without a request: open");
	poll_control(200);
	check(!strcmp(take(silent), "{\"event\":\"closing\",\"reason\":\"idle\"}\n") && is_closed(silent), "after 30 s it is told why and closed");
	check(!strcmp(take(half), "{\"event\":\"closing\",\"reason\":\"idle\"}\n") && is_closed(half), "half a request is no request");
	check(strstr(ask(asked, "{\"op\":\"hello\"}"), "\"ok\":true") != NULL, "the one that has sent a request stays");
	close(silent);
	close(half);
	close(asked);
	poll_control(2);
}

/* The end of the program: what is queued is still sent, the last line says why. The client that reads is
 * a second process, as control_stop() returns only when all is sent or after 0.2 s. */
static void test_end(const char *path)
{
	static const char last[] = "{\"event\":\"closing\",\"reason\":\"program ends\"}\n";
	static char requests[65536];
	int fd, quiet, i, many, lines, closed, go[2], result[2];
	size_t one, len;
	char ok = 0;
	pid_t pid;

	fd = client(path);
	one = strlen(ask(fd, "{\"op\":\"list\"}"));
	close(fd);
	poll_control(2);
	many = 1000000 / one + 1;
	for (i = 0; i < many; i++)
		strcat(requests, "{\"op\":\"list\"}\n");
	len = strlen(requests);
	if (pipe(go) < 0 || pipe(result) < 0)
		exit(1);
	pid = fork();
	if (pid == 0) {
		listening = 0;
		fd = client(path);
		ok = send(fd, requests, len, MSG_NOSIGNAL) == (ssize_t)len;
		if (write(result[1], &ok, 1) != 1 || read(go[0], &ok, 1) != 1)
			_exit(1);
		ok = drain(fd, &lines, &closed) == many * one + strlen(last) && lines == many + 1 && closed && ended_with(last);
		_exit(write(result[1], &ok, 1) != 1);
	}
	if (read(result[0], &ok, 1) != 1 || !ok)
		exit(1);
	quiet = client(path);
	i = send(quiet, requests, len, MSG_NOSIGNAL);
	poll_control(many / 16 + 4);
	if (write(go[1], &ok, 1) != 1)
		exit(1);
	control_stop();
	listening = 0;
	if (read(result[0], &ok, 1) != 1)
		ok = 0;
	waitpid(pid, NULL, 0);
	check(i == (int)len && ok, "the end of the program: all answers are sent, then a line that says why");
	drain(quiet, &lines, &closed);
	check(closed && !ended_with(last), "a client that does not read is closed without its last lines");
	listening = 1;
	close(quiet);
	close(go[0]);
	close(go[1]);
	close(result[0]);
	close(result[1]);
}

/* What the program tells about itself, and its end */
static void test_program(const char *path)
{
	static const char closing[] = "{\"event\":\"closing\",\"reason\":\"program ends\"}\n";
	const char *got;
	int fd, other;

	control_start("test", "1.0", path);
	fd = client(path);
	other = client(path);
	got = ask(fd, "{\"op\":\"get\",\"addr\":\"program\"}");
	check(strstr(got, "{\"ok\":true,\"values\":{\"program.root\":\"sdr\",\"program.kind\":\"radio\",\"program.started_at\":") == got
	   && fabs(atof(strstr(got, "started_at") + 12) - (double)time(NULL)) < 5.0, "the program: what the first call has said, and the time of its start");
	check(strstr(ask(fd, "{\"op\":\"list\",\"addr\":\"program\"}"), "{\"name\":\"started_at\",\"type\":\"time\"}") != NULL, "the start is a moment");
	ask(fd, "{\"op\":\"subscribe\",\"addr\":\"program\"}");
	ask(other, "{\"op\":\"subscribe\",\"addr\":\"sdr\"}");
	control_exit_code(3);
	control_stop();
	got = take(fd);
	check(strstr(got, "{\"event\":\"happened\",\"addr\":\"program.exit\",") == got && strstr(got, "\"values\":{\"code\":3}}\n") && count(got, "\n") == 2
	   && strstr(got, closing) == got + strlen(got) - strlen(closing), "the end of the program: the exit code, then closing");
	check(!strcmp(take(other), closing), "a client that does not cover the program has only closing");
	close(fd);
	close(other);
	control_exit_code(0);
}

/* A socket file that nobody listens on */
static void make_socket(const char *path)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX };
	int fd = socket(AF_UNIX, SOCK_STREAM, 0);

	strcpy(a.sun_path, path);
	if (bind(fd, (struct sockaddr *)&a, sizeof(a)) < 0)
		exit(1);
	close(fd);
}

/* The process id of a process that has ended */
static pid_t ended_process(void)
{
	pid_t pid = fork();

	if (pid == 0)
		_exit(0);
	waitpid(pid, NULL, 0);
	return pid;
}

/* Sockets with a process id in the name that were left behind: only those of this program whose process is gone are removed */
static void test_old_sockets(const char *dir)
{
	char gone[300], file[300], alive[300], other[300], named[300], more[300];
	struct stat st;

	snprintf(gone, sizeof(gone), "%s/osmocom/test-%d.sock", dir, (int)ended_process());
	snprintf(file, sizeof(file), "%s/osmocom/test-%d.sock", dir, (int)ended_process());
	snprintf(alive, sizeof(alive), "%s/osmocom/test-%d.sock", dir, (int)getpid());
	snprintf(other, sizeof(other), "%s/osmocom/test_old-%d.sock", dir, (int)ended_process());
	snprintf(named, sizeof(named), "%s/osmocom/test-name.sock", dir);
	snprintf(more, sizeof(more), "%s/osmocom/test-%dx.sock", dir, (int)ended_process());
	make_socket(gone);
	fclose(fopen(file, "w"));
	make_socket(alive);
	make_socket(other);
	make_socket(named);
	make_socket(more);
	check(control_start("test", "1.0", NULL) == 0, "started with sockets left behind");
	check(stat(gone, &st) < 0, "the socket of an ended process is removed");
	check(stat(file, &st) == 0 && stat(alive, &st) == 0 && stat(other, &st) == 0 && stat(named, &st) == 0 && stat(more, &st) == 0,
	      "a file, the socket of a process that lives, of another program, with a name: they stay");
	control_stop();
	unlink(gone);
	unlink(file);
	unlink(alive);
	unlink(other);
	unlink(named);
	unlink(more);
}

static void test_names(const char *dir)
{
	char path[300], own[300];
	struct stat st;
	int ready[2], done[2], state;
	char c = 0;
	pid_t pid;

	setenv("XDG_RUNTIME_DIR", dir, 1);
	snprintf(path, sizeof(path), "%s/osmocom/test.sock", dir);
	check(control_start("test", "1.0", NULL) == 0 && !strcmp(control_where(), path), "the name in the runtime directory");
	check(stat(path, &st) == 0 && (st.st_mode & 0777) == 0600, "only for this user");
	control_stop();
	check(stat(path, &st) < 0 && !control_where(), "removed at the end");
	test_old_sockets(dir);

	/* another process that has the name, first alive, then killed */
	if (pipe(ready) < 0 || pipe(done) < 0)
		exit(1);
	pid = fork();
	if (pid == 0) {
		if (control_start("test", "1.0", NULL) < 0 || write(ready[1], &c, 1) != 1 || read(done[0], &c, 1) != 1)
			_exit(1);
		_exit(0);
	}
	if (read(ready[0], &c, 1) != 1)
		exit(1);
	snprintf(own, sizeof(own), "%s/osmocom/test-%d.sock", dir, (int)getpid());
	check(control_start("test", "1.0", NULL) == 0 && !strcmp(control_where(), own), "a name in use: the one with the process number");
	control_stop();
	check(control_start("test", "1.0", path) == -EADDRINUSE && stat(path, &st) == 0, "a path in use is refused and stays");
	if (write(done[1], &c, 1) != 1)
		exit(1);
	waitpid(pid, &state, 0);
	check(stat(path, &st) == 0 && control_start("test", "1.0", NULL) == 0 && !strcmp(control_where(), path), "the socket of an ended process is replaced");
	control_stop();

	snprintf(path, sizeof(path), "%s/file", dir);
	fclose(fopen(path, "w"));
	check(control_start("test", "1.0", path) == -EEXIST && stat(path, &st) == 0, "a file is not replaced");
	unlink(path);
	check(control_start("test", "1.0", "tcp:0.0.0.0:47113") == -EACCES, "tcp: only a loopback address");
	check(control_start("test", "1.0", "tcp:127.0.0.1:x") == -EINVAL, "tcp: a wrong port");
	check(control_start("test", "1.0", "none") == 0 && !control_where(), "none");
	control_poll(1.0);
	snprintf(path, sizeof(path), "%s/osmocom", dir);
	rmdir(path);
}

/* Run osmo-ctl and compare what it prints and its exit status; the program is served meanwhile */
static void run_tool(const char *path, const char *args, int status, const char *expected)
{
	char command[1024], text[8192];
	size_t len = 0, n;
	FILE *fp;
	int rc;

	snprintf(command, sizeof(command), "../osmoctl/osmo-ctl %s %s 2>&1", path, args);
	fp = popen(command, "r");
	if (!fp)
		exit(1);
	fcntl(fileno(fp), F_SETFL, O_NONBLOCK);
	while (len < sizeof(text) - 1) {
		errno = 0;
		n = fread(text + len, 1, sizeof(text) - 1 - len, fp);
		len += n;
		if (!n && errno != EAGAIN)
			break;
		clearerr(fp);
		poll_control(1);
		usleep(1000);
	}
	text[len] = '\0';
	rc = pclose(fp);
	rc = WIFEXITED(rc) ? WEXITSTATUS(rc) : -1;
	check(rc == status && strstr(text, expected), args);
	if (rc != status || !strstr(text, expected))
		printf("      exit %d, got: %s\n", rc, text);
}

static void test_tool(const char *path)
{
	settings_defaults(settings, &cfg);
	run_tool(path, "hello", 0, "test 1.0, protocol 2, process ");
	run_tool(path, "get sdr/rx.gain", 0, "20\n");
	run_tool(path, "get sdr/rx", 0, "sdr/rx.mode = off\n");
	run_tool(path, "set sdr/rx.gain 25", 0, "25\n");
	run_tool(path, "set sdr/rx.gain 25", 0, "Nothing has changed.\n");
	run_tool(path, "set sdr/rx gain=26 mode=tone", 0, "gain = 26\nmode = tone\n");
	check(cfg.gain == 26 && cfg.mode == 1, "both are set");
	run_tool(path, "set sdr/rx.gain 99", 1, "ERANGE: gain: 99dB is not allowed");
	run_tool(path, "do sdr/rx.page ric=99 'text=a \"b\"'", 0, "number=7\n");
	check(last_page.ric == 99 && !strcmp(last_page.text, "a \"b\""), "the arguments arrive");
	run_tool(path, "list sdr/rx", 0, "  sdr/rx.gain  (double, dB, 0 .. 60, default = 20)\n");
	run_tool(path, "list sdr/rx", 0, " events\n  sdr/rx.heard\n      a page\n      ric  (int)\n");
	run_tool(path, "history sdr/rx.full", 0, "  sdr/rx.full  \n");
	run_tool(path, "-j get sdr/rx.gain", 2, "");
	run_tool(path, "get x", 1, "ENOENT");
	run_tool(path, "set x", 2, "Wrong command");
	run_tool("no-such-program", "get", 2, "No connection");
}

/* osmo-ctl over TCP: it sends the secret of the file in the runtime directory */
static void test_tcp_tool(const char *dir)
{
	char path[300];

	setenv("XDG_RUNTIME_DIR", dir, 1);
	check(control_start("test", "1.0", "tcp:127.0.0.1:47114") == 0, "tcp: started");
	run_tool("tcp:127.0.0.1:47114", "get sdr/rx.gain", 0, "26\n");
	setenv("OSMO_CONTROL_SECRET", "/dev/null", 1);
	run_tool("tcp:127.0.0.1:47114", "get sdr/rx.gain", 2, "No secret");
	unsetenv("OSMO_CONTROL_SECRET");
	control_stop();
	snprintf(path, sizeof(path), "%s/osmocom/" CONTROL_SECRET_FILE, dir);
	check(unlink(path) == 0, "tcp: the secret was in the runtime directory");
	snprintf(path, sizeof(path), "%s/osmocom", dir);
	rmdir(path);
}

int main(void)
{
	char dir[] = "control-test-XXXXXX", cwd[200], full[256], path[300];
	int fd;

	logging_init();
	settings_defaults(settings, &cfg);
	status.level = NAN;
	if (!mkdtemp(dir) || !getcwd(cwd, sizeof(cwd)))
		return 1;
	snprintf(full, sizeof(full), "%s/%s", cwd, dir);
	snprintf(path, sizeof(path), "%s/s", dir);

	test_json();
	control_program("sdr", "radio");
	control_program("other", "pager");
	check(control_add(&rx) == 0 && control_add(&fixed) == 0 && control_add(&rx) == -EEXIST && control_add(&dotted) == -EINVAL, "components");
	check(control_add(&twice) == -EINVAL, "a component with a status field and an event of one name is refused");
	check(control_start("test", "1.0", path) == 0, "the socket opens");
	fd = client(path);
	test_operations(fd);
	test_subscription(fd);
	test_history(fd);
	test_field_subscription(fd);
	test_overlap(fd);
	test_answer_first(fd);
	test_rows(fd);
	test_time(fd);
	test_clients(path);
	test_half_close(path);
	test_idle(path);
	test_tool(path);
	close(fd);
	test_end(path);
	test_program(path);
	test_tcp_tool(full);
	test_names(full);
	test_history_size();
	control_remove(&rx);
	control_remove(&fixed);
	rmdir(full);

	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails ? 1 : 0;
}
