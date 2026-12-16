#ifndef FRAME_H
#define FRAME_H

/* ---- Bit Scrambler ---- */
void     mobitex_scrambler_reset(uint16_t *sr);
int      mobitex_scrambler_bit(uint16_t *sr, int scrambling);

/* ---- FEC (12,8) Hamming ---- */
int      mobitex_fec_encode(int data_byte);
int      mobitex_fec_decode(int *codeword);

/* ---- CRC-16 ---- */
void     mobitex_crc_reset(uint16_t *sr, uint16_t *cr);
void     mobitex_crc_bit(uint16_t *sr, uint16_t *cr, int bit);

/* ---- Interleaving ---- */
void     mobitex_interleave(const uint16_t codewords[MOBITEX_CODEWORDS], uint8_t bits[MOBITEX_BLOCK_BITS]);
void     mobitex_deinterleave(const uint8_t bits[MOBITEX_BLOCK_BITS], uint16_t codewords[MOBITEX_CODEWORDS]);

/* ---- Data Block Processing ---- */
int      mobitex_encode_block(mobitex_t *mobitex, const uint8_t data[MOBITEX_DATA_BYTES],
                              uint8_t bits_out[MOBITEX_BLOCK_BITS]);
uint16_t mobitex_crc_bytes(const uint8_t *data, int n);
int      mobitex_decode_short_block(mobitex_t *mobitex, const uint8_t bits_in[MOBITEX_SHORT_BITS],
                                    uint8_t data_out[MOBITEX_SHORT_DATA_BYTES], int *fec_errors);
int      mobitex_decode_block(mobitex_t *mobitex, const uint8_t bits_in[MOBITEX_BLOCK_BITS],
                              uint8_t data_out[MOBITEX_DATA_BYTES], int *fec_errors);

/* ---- Frame Header ---- */
void     mobitex_encode_header(const mobitex_frame_header_t *hdr,
                               uint8_t bits_out[MOBITEX_HEADER_BITS]);
int      mobitex_decode_header(const uint8_t bits_in[MOBITEX_HEADER_BITS],
                               mobitex_frame_header_t *hdr);

/* ---- Link Control ---- */
void     mobitex_parse_link_control(const uint8_t block[20],
                                    mobitex_link_control_t *lc);
void     mobitex_build_link_control(const mobitex_link_control_t *lc,
                                    uint8_t block[20]);

/* ---- MPAK Header ---- */
void     mobitex_parse_mpak_header(const uint8_t block[20],
                                   mobitex_mpak_header_t *mpak);
void     mobitex_build_mpak_header(const mobitex_mpak_header_t *mpak,
                                   uint8_t block[20]);

/* ---- Frame Sync ---- */
extern const uint16_t mobitex_frsyncs[18];
extern const uint16_t mobitex_frevsyncs[18];
int      mobitex_match_frsync(uint16_t word, int *index);

/* ---- Frequency Mapping ---- */
double   mobitex_fbi_to_freq(int fbi, int channel_number);

#endif /* FRAME_H */
