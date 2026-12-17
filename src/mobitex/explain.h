#ifndef EXPLAIN_H
#define EXPLAIN_H

#include "mobitex.h"

/* Explain every received frame field by field (--explain) */
extern int mobitex_explain;

/* A frame received to its end, with the name of its type */
void mobitex_explain_frame(mobitex_t *mobitex, const char *name);
/* A header without blocks, or a frame that ends after its header or a bad first block */
void mobitex_explain_header_only(mobitex_t *mobitex, const char *what);

#endif
