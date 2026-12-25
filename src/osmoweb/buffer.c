/* Bytes that wait to be sent or to be read as a whole */

#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include "web.h"

int web_buffer_add(web_buffer_t *buffer, const void *data, size_t len)
{
	size_t size = buffer->size ? buffer->size : 4096;
	char *grown;

	while (size < buffer->len + len)
		size *= 2;
	if (size != buffer->size) {
		grown = realloc(buffer->data, size);
		if (!grown)
			return -ENOMEM;
		buffer->data = grown;
		buffer->size = size;
	}
	memcpy(buffer->data + buffer->len, data, len);
	buffer->len += len;
	return 0;
}

void web_buffer_drop(web_buffer_t *buffer, size_t len)
{
	if (len >= buffer->len) {
		buffer->len = 0;
		return;
	}
	memmove(buffer->data, buffer->data + len, buffer->len - len);
	buffer->len -= len;
}

void web_buffer_free(web_buffer_t *buffer)
{
	free(buffer->data);
	memset(buffer, 0, sizeof(*buffer));
}
