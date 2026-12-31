/* A JSON value with memory of its own (doc.h) */

#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include "doc.h"

int doc_read(doc_t *doc, char *text)
{
	const size_t count = text ? json_count_nodes(text) : 0;
	int rc = -ENOMEM;

	doc_free(doc);
	doc->text = text;
	doc->bytes = (text ? strlen(text) : 0) + count * sizeof(*doc->nodes);
	doc->nodes = count ? calloc(count, sizeof(*doc->nodes)) : NULL;
	if (doc->nodes)
		rc = json_parse(doc->nodes, count, text);
	if (rc < 0)
		doc_free(doc);
	return rc;
}

int doc_copy(doc_t *doc, const json_node_t *value)
{
	json_out_t out = { 0 };

	json_copy(&out, NULL, value);
	if (out.nomem) {
		json_free(&out);
		return -ENOMEM;
	}
	return doc_read(doc, out.text);
}

void doc_free(doc_t *doc)
{
	free(doc->nodes);
	free(doc->text);
	memset(doc, 0, sizeof(*doc));
}
