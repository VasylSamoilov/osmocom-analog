/* The requests a browser makes to the bridge itself: the programs that run, and those it starts */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include "../libconsole/child.h"
#include "../libconsole/socket.h"
#include "../libcontrol/json.h"
#include "store.h"
#include "web.h"

#define PROGRAMS_MAX	64
#define NODES_MAX	4096

static char *programs_told;	/* the list of programs as the browsers know it */

/* The start of an answer: the id of the request and ok */
static void answer_open(json_out_t *out, const json_node_t *request, int ok)
{
	const json_node_t *id = request ? json_get(request, "id") : NULL;

	json_open(out, NULL, '{');
	if (id)
		json_copy(out, "id", id);
	json_bool(out, "ok", ok);
}

static void answer_send(web_client_t *client, json_out_t *out)
{
	json_close(out, '}');
	if (!out->nomem)
		web_client_text(client, WEB_NAME, out->text, out->len);
	json_free(out);
}

/* An answer that refuses, with the name of a system error and a reason for people */
static void refuse(web_client_t *client, const json_node_t *request, const char *error, const char *reason)
{
	json_out_t out = { 0 };

	answer_open(&out, request, 0);
	json_string(&out, "error", error);
	json_string(&out, "reason", reason);
	answer_send(client, &out);
}

static int compare_names(const void *a, const void *b)
{
	return strcmp((const char *)a, (const char *)b);
}

/* 1 if some browser has a connection to the program of this name */
static int program_connected(const char *name)
{
	int i, k;

	for (i = 0; i < WEB_CLIENT_MAX; i++) {
		for (k = 0; web_clients[i].fd >= 0 && k < WEB_UPSTREAM_MAX; k++) {
			if (web_clients[i].up[k].fd >= 0 && !strcmp(web_clients[i].up[k].name, name))
				return 1;
		}
	}
	return 0;
}

/* The programs that listen in the directory of the sockets, as an array "programs" */
static void write_programs(json_out_t *out)
{
	static char names[PROGRAMS_MAX][64];
	char **files;
	int count = 0, i, n;

	n = socket_names(web_config.dir, &files);
	for (i = 0; i < n && count < PROGRAMS_MAX; i++) {
		if (strlen(files[i]) >= sizeof(names[0]))
			continue;
		strcpy(names[count], files[i]);
		if (program_connected(names[count]) || web_upstream_alive(names[count]))
			count++;
	}
	if (n >= 0)
		socket_names_free(files, n);
	qsort(names, (size_t)count, sizeof(names[0]), compare_names);
	json_open(out, "programs", '[');
	for (i = 0; i < count; i++)
		json_string(out, NULL, names[i]);
	json_close(out, ']');
}

/* One started program as an object */
static void write_child(json_out_t *out, const char *key, const child_t *child)
{
	const char *arg = child->args;
	int i;

	json_open(out, key, '{');
	json_integer(out, "child", child->id);
	json_string(out, "program", child->program);
	json_open(out, "args", '[');
	for (i = 0; i < child->argc; i++) {
		json_string(out, NULL, arg);
		arg += strlen(arg) + 1;
	}
	json_close(out, ']');
	json_integer(out, "pid", child->pid);
	json_string(out, "state", child->running ? (child->stop_asked ? "stopping" : "running") : "ended");
	if (!child->running)
		json_integer(out, "code", child->code);
	json_integer(out, "started", child->started);
	if (!child->running)
		json_integer(out, "ended", child->ended);
	json_close(out, '}');
}

static void write_children(json_out_t *out)
{
	const child_t *child;
	int i;

	json_open(out, "children", '[');
	for (i = 0; i < CHILD_MAX; i++) {
		child = child_at(i);
		if (child)
			write_child(out, NULL, child);
	}
	json_close(out, ']');
}

/* An event with the list of started programs, to one browser or to all */
static void tell_children(web_client_t *client)
{
	json_out_t out = { 0 };

	json_open(&out, NULL, '{');
	json_string(&out, "event", "children");
	write_children(&out);
	answer_send(client, &out);
}

/* An event with the list of running programs; to all only when it has changed */
static void tell_programs(web_client_t *client)
{
	json_out_t out = { 0 };

	json_open(&out, NULL, '{');
	json_string(&out, "event", "programs");
	write_programs(&out);
	json_close(&out, '}');
	if (out.nomem) {
		json_free(&out);
		return;
	}
	if (client) {
		web_client_text(client, WEB_NAME, out.text, out.len);
		json_free(&out);
		return;
	}
	if (!programs_told || strcmp(programs_told, out.text)) {
		web_client_text(NULL, WEB_NAME, out.text, out.len);
		free(programs_told);
		programs_told = out.text;
		return;
	}
	json_free(&out);
}

/* The picked radios as the members "radios", "saved_at" and "revision" */
static void write_radios(json_out_t *out)
{
	static json_node_t nodes[NODES_MAX];
	char *text = strdup(web_store_radios());

	if (text && json_parse(nodes, NODES_MAX, text) >= 0 && nodes[0].type == JSON_ARRAY) {
		json_copy(out, "radios", &nodes[0]);
	} else {
		json_open(out, "radios", '[');
		json_close(out, ']');
	}
	json_integer(out, "saved_at", web_store_saved_at());
	json_integer(out, "revision", web_store_revision());
	free(text);
}

/* An event with the picked radios, to one browser or to all */
static void tell_radios(web_client_t *client)
{
	json_out_t out = { 0 };

	json_open(&out, NULL, '{');
	json_string(&out, "event", "radios");
	write_radios(&out);
	answer_send(client, &out);
}

void web_bridge_hello(web_client_t *client)
{
	tell_programs(client);
	tell_children(client);
	tell_radios(client);
}

/* radios_save: {"radios":[{...}...],"revision":<number>}. With the revision of the list that was changed, a list
 * that another browser has replaced meanwhile is kept. */
static void request_radios_save(web_client_t *client, const json_node_t *request)
{
	const json_node_t *radios = json_get(request, "radios"), *revision = json_get(request, "revision"), *radio;
	json_out_t out = { 0 };
	int rc;

	for (radio = (radios && radios->type == JSON_ARRAY) ? radios->child : NULL; radio && radio->type == JSON_OBJECT; radio = radio->next)
		;
	if (!radios || radios->type != JSON_ARRAY || radio) {
		refuse(client, request, "EINVAL", "radios_save needs a list radios of objects");
		return;
	}
	if (revision && (revision->type != JSON_NUMBER || atoll(revision->text) != web_store_revision())) {
		refuse(client, request, "ESTALE", "another browser has changed the radios");
		return;
	}
	rc = web_store_save(radios);
	if (rc < 0) {
		refuse(client, request, (rc == -EEXIST) ? "EEXIST" : (rc == -E2BIG) ? "E2BIG" : "EIO",
			(rc == -EEXIST) ? "the file of the radios is not one the bridge wrote; it is left as it is" : strerror(-rc));
		return;
	}
	answer_open(&out, request, 1);
	json_integer(&out, "saved_at", web_store_saved_at());
	json_integer(&out, "revision", web_store_revision());
	answer_send(client, &out);
	tell_radios(NULL);
}

/* start: {"program":<name>,"args":[<text>...]} */
static void request_start(web_client_t *client, const json_node_t *request)
{
	const char *program = json_get_string(request, "program");
	const json_node_t *args = json_get(request, "args"), *arg;
	const char *argv[CHILD_ARGS_MAX];
	json_out_t out = { 0 };
	child_t *child;
	int argc = 0, error;

	if (!program || (args && args->type != JSON_ARRAY)) {
		refuse(client, request, "EINVAL", "start needs program and a list args of texts");
		return;
	}
	for (arg = args ? args->child : NULL; arg; arg = arg->next) {
		if ((arg->type != JSON_STRING && arg->type != JSON_NUMBER) || argc >= CHILD_ARGS_MAX) {
			refuse(client, request, "EINVAL", "args: texts, not more than the bridge takes");
			return;
		}
		argv[argc++] = arg->text;
	}
	child = child_start(web_config.bin_dir, program, argv, argc, &error);
	if (!child) {
		refuse(client, request, (error == -ENOENT) ? "ENOENT" : (error == -E2BIG) ? "E2BIG" : "EAGAIN",
			(error == -ENOENT) ? "not a program the bridge starts" : (error == -ENFILE) ? "too many started programs, forget ended ones" : strerror(-error));
		return;
	}
	answer_open(&out, request, 1);
	write_child(&out, "started", child);
	answer_send(client, &out);
	tell_children(NULL);
}

/* The started program that the member "child" of a request names, or NULL after a refusal */
static child_t *request_child(web_client_t *client, const json_node_t *request)
{
	const json_node_t *id = json_get(request, "child");
	child_t *child = (id && id->type == JSON_NUMBER) ? child_find(atoi(id->text)) : NULL;

	if (!child)
		refuse(client, request, "ENOENT", "no started program with this number");
	return child;
}

/* stop, forget, output: {"child":<number>} */
static void request_on_child(web_client_t *client, const json_node_t *request, const char *op)
{
	child_t *child = request_child(client, request);
	json_out_t out = { 0 };
	char *text;

	if (!child)
		return;
	if (!strcmp(op, "forget") && child_forget(child) < 0) {
		refuse(client, request, "EBUSY", "the program still runs");
		return;
	}
	if (!strcmp(op, "stop"))
		child_stop(child);
	answer_open(&out, request, 1);
	if (!strcmp(op, "output")) {
		text = malloc(child->output_len + 1);
		if (text) {
			memcpy(text, child->output, child->output_len);
			text[child->output_len] = '\0';
		}
		json_integer(&out, "child", child->id);
		json_string(&out, "text", text ? text : "");
		free(text);
	}
	answer_send(client, &out);
	if (strcmp(op, "output"))
		tell_children(NULL);
}

void web_bridge_request(web_client_t *client, char *json)
{
	static json_node_t nodes[NODES_MAX];
	json_out_t out = { 0 };
	const char *op;

	if (json_parse(nodes, NODES_MAX, json) < 0 || nodes[0].type != JSON_OBJECT) {
		refuse(client, NULL, "EINVAL", "a request is one JSON object");
		return;
	}
	op = json_get_string(&nodes[0], "op");
	if (op && !strcmp(op, "programs")) {
		answer_open(&out, &nodes[0], 1);
		write_programs(&out);
		answer_send(client, &out);
	} else if (op && !strcmp(op, "children")) {
		answer_open(&out, &nodes[0], 1);
		write_children(&out);
		answer_send(client, &out);
	} else if (op && !strcmp(op, "radios")) {
		answer_open(&out, &nodes[0], 1);
		write_radios(&out);
		answer_send(client, &out);
	} else if (op && !strcmp(op, "radios_save")) {
		request_radios_save(client, &nodes[0]);
	} else if (op && !strcmp(op, "start")) {
		request_start(client, &nodes[0]);
	} else if (op && (!strcmp(op, "stop") || !strcmp(op, "forget") || !strcmp(op, "output"))) {
		request_on_child(client, &nodes[0], op);
	} else {
		refuse(client, &nodes[0], "ENOTSUP", "op: programs, children, radios, radios_save, start, stop, forget or output");
	}
}

/* What a started program has written since the last look, to all browsers */
static void tell_output(child_t *child)
{
	char text[4096];
	json_out_t out = { 0 };
	size_t n;

	while ((n = child_read(child, text, sizeof(text) - 1)) > 0) {
		text[n] = '\0';
		json_reset(&out);
		json_open(&out, NULL, '{');
		json_string(&out, "event", "output");
		json_integer(&out, "child", child->id);
		json_string(&out, "text", text);
		json_close(&out, '}');
		if (!out.nomem)
			web_client_text(NULL, WEB_NAME, out.text, out.len);
	}
	json_free(&out);
}

void web_bridge_tick(int scan)
{
	child_t *child;
	int i;

	for (i = 0; i < CHILD_MAX; i++) {
		child = child_at(i);
		if (child)
			tell_output(child);
	}
	if (child_poll())
		tell_children(NULL);
	if (scan)
		tell_programs(NULL);
}

int web_bridge_fds(struct pollfd *fds, int max)
{
	child_t *child;
	int i, count = 0;

	for (i = 0; i < CHILD_MAX && count < max; i++) {
		child = child_at(i);
		if (child && child->fd >= 0)
			fds[count++] = (struct pollfd){ .fd = child->fd, .events = POLLIN };
	}
	return count;
}
