/* The HTTP requests a browser sends to the bridge: the head, the token, the names of page files */

#ifndef _OSMOWEB_HTTP_H
#define _OSMOWEB_HTTP_H

#include <stddef.h>

#define HTTP_HEAD_MAX	8192	/* bytes of a request head */
#define HTTP_TOKEN_MAX	129	/* characters of a token and the end */

typedef struct http_request {
	char	method[8];
	char	path[256];			/* without the query */
	char	query_token[HTTP_TOKEN_MAX];	/* token=<t> of the query */
	char	cookie_token[HTTP_TOKEN_MAX];	/* of HTTP_COOKIE_TLS, or else of HTTP_COOKIE */
	char	bearer_token[HTTP_TOKEN_MAX];	/* Authorization: Bearer <t> */
	char	host[160];
	char	origin[200];
	char	ws_key[64];
	int	ws_version;
	int	upgrade;			/* Upgrade: websocket with Connection: Upgrade */
} http_request_t;

/* Two names, because a browser does not let an answer over HTTP replace a cookie that was set over HTTPS */
#define HTTP_COOKIE	"osmo_web_token"
#define HTTP_COOKIE_TLS	"osmo_web_token_tls"

/* Where a request carries the token */
enum http_token_place {
	HTTP_TOKEN_NONE = 0,
	HTTP_TOKEN_HEADER,	/* cookie or Authorization */
	HTTP_TOKEN_QUERY,
};

/* The head of a request at the start of the text. Returns its bytes with the empty line, 0: not
 * all of it is there yet, -E2BIG: longer than HTTP_HEAD_MAX, -EPROTO: no request. The text is
 * changed. */
long http_parse(char *text, size_t len, http_request_t *req);

/* Where the request carries this token, compared in constant time */
enum http_token_place http_token_place(const http_request_t *req, const char *token);

/* 1 if two texts are equal; the time depends only on the length of the first */
int http_same_text(const char *expected, const char *given);

/* 1 if the request has no Origin, or the Origin is https://<Host> or, without tls, http://<Host> */
int http_origin_ok(const http_request_t *req, int tls);

/* The name of the page file a path asks for ("/" is index.html), NULL if the path is not one
 * file name of letters, digits, '.', '-' and '_' that begins with a letter or digit */
const char *http_file_name(const char *path);

/* The Content-Type of a page file by the end of its name */
const char *http_content_type(const char *name);

#endif /* _OSMOWEB_HTTP_H */
