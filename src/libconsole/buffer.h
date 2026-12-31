/* Bytes that wait to be sent or to be read as a whole */

#ifndef _LIBCONSOLE_BUFFER_H
#define _LIBCONSOLE_BUFFER_H

#include <stddef.h>

typedef struct buffer {
	char	*data;
	size_t	len, size;
} buffer_t;

int buffer_reserve(buffer_t *buffer, size_t len);		/* room for so many more bytes. 0 or -ENOMEM */
int buffer_add(buffer_t *buffer, const void *data, size_t len);	/* 0 or -ENOMEM */
void buffer_drop(buffer_t *buffer, size_t len);			/* from its start */
void buffer_free(buffer_t *buffer);

#endif /* _LIBCONSOLE_BUFFER_H */
