/* Bytes that wait to be sent or to be read as a whole */

#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include "buffer.h"

#define SIZE_MIN	4096

int buffer_reserve(buffer_t *buffer, size_t len)
{
	size_t size = buffer->size ? buffer->size : SIZE_MIN;
	char *grown;

	while (size < buffer->len + len)
		size *= 2;
	if (size == buffer->size)
		return 0;
	grown = realloc(buffer->data, size);
	if (!grown)
		return -ENOMEM;
	buffer->data = grown;
	buffer->size = size;
	return 0;
}

int buffer_add(buffer_t *buffer, const void *data, size_t len)
{
	if (buffer_reserve(buffer, len) < 0)
		return -ENOMEM;
	memcpy(buffer->data + buffer->len, data, len);
	buffer->len += len;
	return 0;
}

void buffer_drop(buffer_t *buffer, size_t len)
{
	if (len >= buffer->len) {
		buffer->len = 0;
		return;
	}
	memmove(buffer->data, buffer->data + len, buffer->len - len);
	buffer->len -= len;
}

void buffer_free(buffer_t *buffer)
{
	free(buffer->data);
	memset(buffer, 0, sizeof(*buffer));
}
