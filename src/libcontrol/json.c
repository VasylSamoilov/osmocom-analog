/* JSON (RFC 8259) for the control socket: a reader for one text and a writer (json.h) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include "json.h"

/*
 * Reader
 */

static char *skip_space(char *p)
{
	while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')
		p++;
	return p;
}

static int read_hex4(const char *p)
{
	int i, value = 0;

	for (i = 0; i < 4; i++) {
		char c = p[i];

		if (c >= '0' && c <= '9')
			value = value << 4 | (c - '0');
		else if (c >= 'a' && c <= 'f')
			value = value << 4 | (c - 'a' + 10);
		else if (c >= 'A' && c <= 'F')
			value = value << 4 | (c - 'A' + 10);
		else
			return -1;
	}
	return value;
}

static char *put_utf8(char *to, unsigned int c)
{
	if (c < 0x80) {
		*to++ = c;
	} else if (c < 0x800) {
		*to++ = 0xc0 | c >> 6;
		*to++ = 0x80 | (c & 0x3f);
	} else if (c < 0x10000) {
		*to++ = 0xe0 | c >> 12;
		*to++ = 0x80 | (c >> 6 & 0x3f);
		*to++ = 0x80 | (c & 0x3f);
	} else {
		*to++ = 0xf0 | c >> 18;
		*to++ = 0x80 | (c >> 12 & 0x3f);
		*to++ = 0x80 | (c >> 6 & 0x3f);
		*to++ = 0x80 | (c & 0x3f);
	}
	return to;
}

/* Read a string from its opening quote. The text is written over its escaped form, which is
 * never shorter. Returns what follows the closing quote, or NULL. */
static char *read_string(char *p, const char **text)
{
	char *to = ++p;
	int c, low;

	*text = to;
	while (*p != '"') {
		if ((unsigned char)*p < 0x20)
			return NULL;
		if (*p != '\\') {
			*to++ = *p++;
			continue;
		}
		p++;
		switch (*p++) {
		case '"': *to++ = '"'; break;
		case '\\': *to++ = '\\'; break;
		case '/': *to++ = '/'; break;
		case 'b': *to++ = '\b'; break;
		case 'f': *to++ = '\f'; break;
		case 'n': *to++ = '\n'; break;
		case 'r': *to++ = '\r'; break;
		case 't': *to++ = '\t'; break;
		case 'u':
			c = read_hex4(p);
			if (c <= 0)
				return NULL;
			p += 4;
			/* a character above U+FFFF is written as two halves */
			if (c >= 0xd800 && c <= 0xdfff) {
				if (c > 0xdbff || p[0] != '\\' || p[1] != 'u')
					return NULL;
				low = read_hex4(p + 2);
				if (low < 0xdc00 || low > 0xdfff)
					return NULL;
				p += 6;
				c = 0x10000 + ((c - 0xd800) << 10) + (low - 0xdc00);
			}
			to = put_utf8(to, c);
			break;
		default:
			return NULL;
		}
	}
	*to = '\0';
	return p + 1;
}

static char *skip_digits(char *p)
{
	if (*p < '0' || *p > '9')
		return NULL;
	while (*p >= '0' && *p <= '9')
		p++;
	return p;
}

/* Returns what follows the number, or NULL */
static char *skip_number(char *p)
{
	if (*p == '-')
		p++;
	if (*p == '0')
		p++;
	else
		p = skip_digits(p);
	if (p && *p == '.')
		p = skip_digits(p + 1);
	if (p && (*p == 'e' || *p == 'E')) {
		p++;
		if (*p == '+' || *p == '-')
			p++;
		p = skip_digits(p);
	}
	return p;
}

/* A number or word ends where the next character of the structure stands, which is still to be
 * read when the text gets its end: it is kept here */
typedef struct reader {
	json_node_t	*nodes;
	size_t		used, max;
	char		*p;
	char		next;		/* the character at p, if it was overwritten, else 0 */
} reader_t;

static char peek(reader_t *r)
{
	if (r->next)
		return r->next;
	r->p = skip_space(r->p);
	return *r->p;
}

static void advance(reader_t *r)
{
	r->next = 0;
	r->p++;
}

/* The word or number from the present position to end becomes a text */
static const char *take_text(reader_t *r, char *end)
{
	const char *text = r->p;

	r->p = end;
	r->next = *end;
	*end = '\0';
	/* white space after it is not needed */
	if (r->next && strchr(" \t\r\n", r->next))
		advance(r);
	return text;
}

static int read_value(reader_t *r, const char *key, int depth, json_node_t **result)
{
	json_node_t *node, **link;
	char *end, close;
	int rc;

	if (r->used == r->max || depth > JSON_MAX_DEPTH)
		return -E2BIG;
	node = &r->nodes[r->used++];
	memset(node, 0, sizeof(*node));
	node->key = key;
	*result = node;

	switch (peek(r)) {
	case '{':
	case '[':
		node->type = (peek(r) == '{') ? JSON_OBJECT : JSON_ARRAY;
		close = (node->type == JSON_OBJECT) ? '}' : ']';
		advance(r);
		link = &node->child;
		if (peek(r) == close) {
			advance(r);
			return 0;
		}
		while (1) {
			const char *name = NULL;

			if (node->type == JSON_OBJECT) {
				if (peek(r) != '"')
					return -EINVAL;
				end = read_string(r->p, &name);
				if (!end)
					return -EINVAL;
				r->p = end;
				if (peek(r) != ':')
					return -EINVAL;
				advance(r);
			}
			rc = read_value(r, name, depth + 1, link);
			if (rc < 0)
				return rc;
			link = &(*link)->next;
			if (peek(r) == close) {
				advance(r);
				return 0;
			}
			if (peek(r) != ',')
				return -EINVAL;
			advance(r);
		}
	case '"':
		node->type = JSON_STRING;
		end = read_string(r->p, &node->text);
		if (!end)
			return -EINVAL;
		r->p = end;
		return 0;
	case 't':
	case 'f':
	case 'n':
		if (!strncmp(r->p, "true", 4) || !strncmp(r->p, "null", 4))
			end = r->p + 4;
		else if (!strncmp(r->p, "false", 5))
			end = r->p + 5;
		else
			return -EINVAL;
		node->type = (*r->p == 'n') ? JSON_NULL : JSON_BOOL;
		node->text = take_text(r, end);
		return 0;
	default:
		end = skip_number(r->p);
		if (!end)
			return -EINVAL;
		node->type = JSON_NUMBER;
		node->text = take_text(r, end);
		return 0;
	}
}

size_t json_count_nodes(const char *text)
{
	size_t n = 1;

	/* a value is at the start or behind one of these */
	for (; *text; text++)
		n += *text == ',' || *text == ':' || *text == '[';
	return n;
}

int json_parse(json_node_t *nodes, size_t max_nodes, char *text)
{
	reader_t r = { .nodes = nodes, .max = max_nodes, .p = text };
	json_node_t *top;
	int rc;

	rc = read_value(&r, NULL, 0, &top);
	if (rc < 0)
		return rc;
	return peek(&r) ? -EINVAL : 0;
}

const json_node_t *json_get(const json_node_t *object, const char *key)
{
	const json_node_t *node;

	if (!object || object->type != JSON_OBJECT)
		return NULL;
	for (node = object->child; node; node = node->next) {
		if (!strcmp(node->key, key))
			return node;
	}
	return NULL;
}

const char *json_get_string(const json_node_t *object, const char *key)
{
	const json_node_t *node = json_get(object, key);

	return (node && node->type == JSON_STRING) ? node->text : NULL;
}

/*
 * Writer
 */

static void put(json_out_t *out, const char *text, size_t len)
{
	if (out->nomem)
		return;
	if (out->len + len + 1 > out->size) {
		size_t size = out->size ? out->size : 512;
		char *p;

		while (size < out->len + len + 1)
			size *= 2;
		p = realloc(out->text, size);
		if (!p) {
			out->nomem = 1;
			return;
		}
		out->text = p;
		out->size = size;
	}
	memcpy(out->text + out->len, text, len);
	out->len += len;
	out->text[out->len] = '\0';
}

/* Bytes of the UTF-8 character at p, 0 if there is none */
static int utf8_length(const unsigned char *p)
{
	int n, i;

	if (p[0] < 0x80)
		return 1;
	if (p[0] >= 0xc2 && p[0] <= 0xdf)
		n = 2;
	else if (p[0] >= 0xe0 && p[0] <= 0xef)
		n = 3;
	else if (p[0] >= 0xf0 && p[0] <= 0xf4)
		n = 4;
	else
		return 0;
	for (i = 1; i < n; i++) {
		if ((p[i] & 0xc0) != 0x80)
			return 0;
	}
	/* longer than needed, half of a pair, or above U+10FFFF */
	if ((p[0] == 0xe0 && p[1] < 0xa0) || (p[0] == 0xed && p[1] > 0x9f)
	 || (p[0] == 0xf0 && p[1] < 0x90) || (p[0] == 0xf4 && p[1] > 0x8f))
		return 0;
	return n;
}

static void put_string(json_out_t *out, const char *text)
{
	const unsigned char *p = (const unsigned char *)text;
	char escape[8];
	int n;

	put(out, "\"", 1);
	while (*p) {
		n = utf8_length(p);
		if (n == 0) {
			put(out, "\\ufffd", 6);
			n = 1;
		} else if (*p == '"' || *p == '\\') {
			escape[0] = '\\';
			escape[1] = *p;
			put(out, escape, 2);
		} else if (*p < 0x20 || *p == 0x7f) {
			snprintf(escape, sizeof(escape), "\\u%04x", *p);
			put(out, escape, 6);
		} else {
			put(out, (const char *)p, n);
		}
		p += n;
	}
	put(out, "\"", 1);
}

/* The comma and the name before a value */
static void begin(json_out_t *out, const char *key)
{
	char last = out->len ? out->text[out->len - 1] : '\n';

	if (last != '{' && last != '[' && last != '\n')
		put(out, ",", 1);
	if (key) {
		put_string(out, key);
		put(out, ":", 1);
	}
}

void json_open(json_out_t *out, const char *key, char bracket)
{
	begin(out, key);
	put(out, &bracket, 1);
}

void json_close(json_out_t *out, char bracket)
{
	put(out, &bracket, 1);
}

void json_string(json_out_t *out, const char *key, const char *text)
{
	begin(out, key);
	if (text)
		put_string(out, text);
	else
		put(out, "null", 4);
}

void json_number(json_out_t *out, const char *key, double value)
{
	char text[32];

	begin(out, key);
	if (isfinite(value))
		snprintf(text, sizeof(text), "%.15g", value);
	else
		strcpy(text, "null");
	put(out, text, strlen(text));
}

void json_integer(json_out_t *out, const char *key, long long value)
{
	char text[32];

	begin(out, key);
	snprintf(text, sizeof(text), "%lld", value);
	put(out, text, strlen(text));
}

void json_bool(json_out_t *out, const char *key, int value)
{
	begin(out, key);
	put(out, value ? "true" : "false", value ? 4 : 5);
}

void json_text(json_out_t *out, const char *key, const char *value)
{
	begin(out, key);
	put(out, value, strlen(value));
}

int json_list_add(char *list, size_t size, const json_out_t *item)
{
	size_t len = strlen(list);

	if (item->nomem || !item->len || (len ? len : 1) + item->len + 2 > size)
		return -ENOSPC;
	if (len)
		list[len - 1] = ',';
	else
		list[len++] = '[';
	memcpy(list + len, item->text, item->len);
	strcpy(list + len + item->len, "]");
	return 0;
}

void json_copy(json_out_t *out, const char *key, const json_node_t *node)
{
	const json_node_t *n;

	switch (node->type) {
	case JSON_STRING:
		json_string(out, key, node->text);
		break;
	case JSON_OBJECT:
	case JSON_ARRAY:
		json_open(out, key, (node->type == JSON_OBJECT) ? '{' : '[');
		for (n = node->child; n; n = n->next)
			json_copy(out, n->key, n);
		json_close(out, (node->type == JSON_OBJECT) ? '}' : ']');
		break;
	default:
		json_text(out, key, node->text);
	}
}

void json_newline(json_out_t *out)
{
	put(out, "\n", 1);
}

void json_reset(json_out_t *out)
{
	out->len = 0;
	out->nomem = 0;
	if (out->text)
		out->text[0] = '\0';
}

void json_free(json_out_t *out)
{
	free(out->text);
	memset(out, 0, sizeof(*out));
}
