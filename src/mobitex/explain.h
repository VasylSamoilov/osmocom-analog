#ifndef EXPLAIN_H
#define EXPLAIN_H

#include "mobitex.h"

/* Explain every received frame field by field (--explain) */
extern int mobitex_explain;

/* A frame received to its end, with the name of its type */
void mobitex_explain_frame(mobitex_t *mobitex, const char *name);
/* A header without blocks, or a frame that ends after its header or a bad first block */
void mobitex_explain_header_only(mobitex_t *mobitex, const char *what);
/* An uplink short block (the short ACK, SBF_ACK): the mobile's MAN, the tag and the sequence number of
 * the acknowledged MRM, with the bit errors its FEC corrected */
void mobitex_explain_short_block(mobitex_t *mobitex, const uint8_t data[MOBITEX_SHORT_DATA_BYTES], int fec_errors);

#endif
