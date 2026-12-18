#ifndef FRAME_H
#define FRAME_H

#include <stdint.h>
#include "mobitex.h"

/* ---- Bit Scrambler ---- */
void     mobitex_scrambler_reset(uint16_t *sr);

/* ---- Data Block Processing ---- */
int      mobitex_encode_block(mobitex_t *mobitex, const uint8_t data[MOBITEX_DATA_BYTES],
                              uint8_t bits_out[MOBITEX_BLOCK_BITS]);
int      mobitex_decode_short_block(const mobitex_t *mobitex, const uint8_t bits_in[MOBITEX_SHORT_BITS],
                                    uint8_t data_out[MOBITEX_SHORT_DATA_BYTES], int *fec_errors);
int      mobitex_decode_block(mobitex_t *mobitex, const uint8_t bits_in[MOBITEX_BLOCK_BITS],
                              uint8_t data_out[MOBITEX_DATA_BYTES], int *fec_errors);

/* ---- Frame Header ---- */
void     mobitex_encode_header(const mobitex_frame_header_t *hdr,
                               uint8_t bits_out[MOBITEX_HEADER_BITS]);
int      mobitex_decode_header(const uint8_t bits_in[MOBITEX_HEADER_BITS],
                               mobitex_frame_header_t *hdr);

/* ---- Link Control ---- */
void     mobitex_parse_link_control(const uint8_t block[MOBITEX_BLOCK_BYTES],
                                    mobitex_link_control_t *lc);
void     mobitex_build_link_control(const mobitex_link_control_t *lc,
                                    uint8_t block[MOBITEX_BLOCK_BYTES]);

/* ---- MPAK Header ---- */
void     mobitex_parse_mpak_header(const uint8_t block[MOBITEX_BLOCK_BYTES],
                                   mobitex_mpak_header_t *mpak);

/* ---- Frame Sync ---- */
extern const uint16_t mobitex_frsyncs[MOBITEX_FRSYNC_COUNT];
int      mobitex_match_frsync(uint16_t word, int wanted, int *index);

/* ---- Frequency Mapping ---- */
double   mobitex_fbi_to_freq(int fbi, int channel_number);

#endif /* FRAME_H */
