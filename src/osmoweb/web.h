/* The bridge between browsers and the control sockets of the programs: shared parts */

#ifndef _OSMOWEB_WEB_H
#define _OSMOWEB_WEB_H

#include <stddef.h>
#include <poll.h>
#include "../libcontrol/stream.h"
#include "http.h"
#include "tls.h"

#define WEB_NAME		"osmo-web"	/* the name of the bridge itself in a message */
#define WEB_CLIENT_MAX		16		/* browsers at once */
#define WEB_UPSTREAM_MAX	24		/* programs of one browser */
#define WEB_STREAM_MAX		8		/* streams of one program, as the programs allow */
#define WEB_PENDING_MAX		8		/* stream requests without their answer */
#define WEB_MESSAGE_MAX		65536		/* bytes of a message of a browser, the limit of a request */
#define WEB_OUT_MAX		(8 << 20)	/* bytes that may wait for a browser or a program */
#define WEB_FILE_MAX		(4 << 20)	/* bytes of a page file */
#define WEB_STREAM_FLOATS	16384		/* values of a stream sent in one message */
#define WEB_STREAM_WHOLE	400000.0	/* values a second up to which a stream is sent whole */
#define WEB_STREAM_MS		50		/* between two looks at the streams */
#define WEB_SCAN_MS		2000		/* between two looks into the directory of the sockets */
#define WEB_HANDSHAKE_MS	10000		/* from the connection to the end of the TLS handshake */
#define WEB_REQUEST_MS		30000		/* from the connection to the end of the request head */
#define WEB_GONE_MS		30000		/* without any answer of the browser to what was sent */

typedef struct web_buffer {
	char	*data;
	size_t	len, size;
} web_buffer_t;

typedef struct web_stream {
	int		id;		/* from 1, 0: the place is free */
	char		addr[128];
	stream_reader_t	reader;
	stream_writer_t	writer;		/* a stream to the program, the browser sends it; its header is NULL for the others */
} web_stream_t;

typedef struct web_pending {
	char	id[32];			/* the id of the request as written, empty: none */
	char	addr[128];
} web_pending_t;

typedef struct web_upstream {
	int		fd;		/* -1: the place is free */
	char		name[64];
	web_buffer_t	in, out;
	int		passed_fd;	/* a descriptor that came with the line at passed_at, -1: none */
	size_t		passed_at;
	web_pending_t	pending[WEB_PENDING_MAX];
	int		pending_count;
	web_stream_t	streams[WEB_STREAM_MAX];
} web_upstream_t;

typedef struct web_client {
	int		fd;		/* -1: the place is free */
	tls_session_t	*tls;		/* NULL: not encrypted */
	int		websocket;	/* the handshake is done */
	int		finish;		/* close when all output is sent */
	int		failed;		/* close now */
	long long	since;		/* when it connected (ms, monotonic clock) */
	web_buffer_t	in, out;
	web_upstream_t	up[WEB_UPSTREAM_MAX];
} web_client_t;

typedef struct web_config {
	char	dir[400];		/* of the control sockets */
	char	web_root[400];		/* of the page files */
	char	bin_dir[400];		/* of the programs to start */
	char	radios_file[400];	/* of the picked radios */
	char	token[HTTP_TOKEN_MAX];
	int	tls;			/* HTTPS only */
} web_config_t;

extern web_config_t web_config;
extern web_client_t web_clients[WEB_CLIENT_MAX];

/* buffer.c */
int web_buffer_add(web_buffer_t *buffer, const void *data, size_t len);	/* 0 or -ENOMEM */
void web_buffer_drop(web_buffer_t *buffer, size_t len);			/* from its start */
void web_buffer_free(web_buffer_t *buffer);

/* client.c */
void web_clients_init(void);
void web_client_accept(int listen_fd, long long now);	/* now: ms, monotonic clock */
short web_client_events(const web_client_t *client);	/* what poll() has to wait for */
void web_client_readable(web_client_t *client);
void web_client_writable(web_client_t *client);
void web_client_check_time(web_client_t *client, long long now);	/* fails one that sends no request */
void web_client_close(web_client_t *client);
/* A text message "<name> <json>" to one browser, or to all with client NULL */
void web_client_text(web_client_t *client, const char *name, const char *json, size_t len);
void web_client_binary(web_client_t *client, const void *head, size_t head_len, const void *data, size_t len);

/* upstream.c */
void web_upstream_init(web_upstream_t *up);
/* A request of a browser for a program; the connection is made with the first one */
void web_upstream_request(web_client_t *client, const char *name, char *json, size_t len);
void web_upstream_readable(web_client_t *client, web_upstream_t *up);
void web_upstream_writable(web_client_t *client, web_upstream_t *up);
void web_upstream_close(web_client_t *client, web_upstream_t *up, const char *reason);
void web_upstream_streams(web_client_t *client);	/* every WEB_STREAM_MS */
/* A binary message of a browser: frames for a stream to a program, in the form of those to the browser. 0, or
 * -EPROTO: it has another form. Frames for a stream that the browser does not hold are left out. */
int web_upstream_frames(web_client_t *client, const uint8_t *data, size_t len);
/* 1 if a program listens at the socket of this name */
int web_upstream_alive(const char *name);

/* bridge.c */
void web_bridge_request(web_client_t *client, char *json);
void web_bridge_tick(int scan);				/* children; with scan also the directory */
int web_bridge_fds(struct pollfd *fds, int max);	/* the outputs of the children */
void web_bridge_hello(web_client_t *client);		/* what a new browser is told */

#endif /* _OSMOWEB_WEB_H */
