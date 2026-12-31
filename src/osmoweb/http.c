/* The HTTP requests a browser sends to the bridge: the head, the token, the names of page files */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <errno.h>
#include "http.h"

/* A copy that is cut at the size of the destination */
static void copy_text(char *to, size_t size, const char *from, size_t len)
{
	if (len >= size)
		len = size - 1;
	memcpy(to, from, len);
	to[len] = '\0';
}

/* The value of name=<value> in a list with this separator, into out; 1 if it is there */
static int list_value(const char *list, char separator, const char *name, char *out, size_t size)
{
	size_t nlen = strlen(name);
	const char *p = list, *end;

	while (*p) {
		while (*p == ' ' || *p == separator)
			p++;
		end = strchr(p, separator);
		if (!end)
			end = p + strlen(p);
		if (!strncmp(p, name, nlen) && p[nlen] == '=') {
			copy_text(out, size, p + nlen + 1, (size_t)(end - p) - nlen - 1);
			return 1;
		}
		p = end;
	}
	return 0;
}

/* The request line: method, path and query */
static int parse_request_line(char *line, http_request_t *req)
{
	char *path, *version, *query;

	path = strchr(line, ' ');
	if (!path)
		return -EPROTO;
	*path++ = '\0';
	version = strchr(path, ' ');
	if (!version || strncmp(version + 1, "HTTP/1.", 7))
		return -EPROTO;
	*version = '\0';
	query = strchr(path, '?');
	if (query) {
		*query++ = '\0';
		list_value(query, '&', "token", req->query_token, sizeof(req->query_token));
	}
	if (strlen(line) >= sizeof(req->method) || strlen(path) >= sizeof(req->path))
		return -EPROTO;
	strcpy(req->method, line);
	strcpy(req->path, path);
	return 0;
}

/* 1 if a list of words separated by commas has this word, letters of any case */
static int has_word(const char *list, const char *word)
{
	size_t wlen = strlen(word);
	const char *p = list;

	while (*p) {
		while (*p == ' ' || *p == ',')
			p++;
		if (!strncasecmp(p, word, wlen) && (p[wlen] == '\0' || p[wlen] == ',' || p[wlen] == ' '))
			return 1;
		while (*p && *p != ',')
			p++;
	}
	return 0;
}

/* One header line of the head */
static void parse_header(const char *name, const char *value, http_request_t *req, int *connection_upgrade)
{
	if (!strcasecmp(name, "Host"))
		copy_text(req->host, sizeof(req->host), value, strlen(value));
	else if (!strcasecmp(name, "Origin"))
		copy_text(req->origin, sizeof(req->origin), value, strlen(value));
	else if (!strcasecmp(name, "Sec-WebSocket-Key"))
		copy_text(req->ws_key, sizeof(req->ws_key), value, strlen(value));
	else if (!strcasecmp(name, "Sec-WebSocket-Version"))
		req->ws_version = atoi(value);
	else if (!strcasecmp(name, "Upgrade"))
		req->upgrade = has_word(value, "websocket");
	else if (!strcasecmp(name, "Connection"))
		*connection_upgrade = has_word(value, "upgrade");
	else if (!strcasecmp(name, "Cookie")) {
		if (!list_value(value, ';', HTTP_COOKIE_TLS, req->cookie_token, sizeof(req->cookie_token)))
			list_value(value, ';', HTTP_COOKIE, req->cookie_token, sizeof(req->cookie_token));
	} else if (!strcasecmp(name, "Authorization") && !strncasecmp(value, "Bearer ", 7))
		copy_text(req->bearer_token, sizeof(req->bearer_token), value + 7, strlen(value + 7));
}

long http_parse(char *text, size_t len, http_request_t *req)
{
	char *end = NULL, *line, *next, *colon, *value;
	int connection_upgrade = 0;
	size_t i, head;

	for (i = 0; i + 3 < len && i < HTTP_HEAD_MAX; i++) {
		if (!memcmp(text + i, "\r\n\r\n", 4)) {
			end = text + i;
			break;
		}
	}
	if (!end)
		return (len >= HTTP_HEAD_MAX) ? -E2BIG : 0;
	head = (size_t)(end - text) + 4;
	if (memchr(text, '\0', head))
		return -EPROTO;
	end[2] = '\0';
	memset(req, 0, sizeof(*req));
	line = text;
	next = strstr(line, "\r\n");
	*next = '\0';
	if (parse_request_line(line, req) < 0)
		return -EPROTO;
	for (line = next + 2; *line; line = next + 2) {
		next = strstr(line, "\r\n");
		*next = '\0';
		colon = strchr(line, ':');
		if (!colon)
			return -EPROTO;
		*colon = '\0';
		for (value = colon + 1; *value == ' ' || *value == '\t'; value++)
			;
		parse_header(line, value, req, &connection_upgrade);
	}
	req->upgrade = req->upgrade && connection_upgrade;
	return (long)head;
}

int http_same_text(const char *expected, const char *given)
{
	size_t elen = strlen(expected), glen = strlen(given), i;
	unsigned char diff = (unsigned char)(elen != glen);

	for (i = 0; i < elen; i++)
		diff |= (unsigned char)(expected[i] ^ given[glen ? i % glen : 0]);
	return !diff && glen > 0;
}

enum http_token_place http_token_place(const http_request_t *req, const char *token)
{
	int header = http_same_text(token, req->cookie_token) | http_same_text(token, req->bearer_token);
	int query = http_same_text(token, req->query_token);

	if (header)
		return HTTP_TOKEN_HEADER;
	return query ? HTTP_TOKEN_QUERY : HTTP_TOKEN_NONE;
}

int http_origin_ok(const http_request_t *req, int tls)
{
	const char *host;

	if (!req->origin[0])
		return 1;
	if (!tls && !strncmp(req->origin, "http://", 7))
		host = req->origin + 7;
	else if (!strncmp(req->origin, "https://", 8))
		host = req->origin + 8;
	else
		return 0;
	return req->host[0] && !strcasecmp(host, req->host);
}

const char *http_file_name(const char *path)
{
	const char *name = path + 1, *p;

	if (path[0] != '/')
		return NULL;
	if (!name[0])
		return "index.html";
	if (!isalnum((unsigned char)name[0]))
		return NULL;
	for (p = name; *p; p++) {
		if (!isalnum((unsigned char)*p) && *p != '.' && *p != '-' && *p != '_')
			return NULL;
	}
	return name;
}

const char *http_content_type(const char *name)
{
	const char *dot = strrchr(name, '.');

	if (dot && !strcmp(dot, ".html"))
		return "text/html; charset=utf-8";
	if (dot && !strcmp(dot, ".js"))
		return "text/javascript; charset=utf-8";
	if (dot && !strcmp(dot, ".css"))
		return "text/css; charset=utf-8";
	if (dot && !strcmp(dot, ".svg"))
		return "image/svg+xml";
	return "application/octet-stream";
}
