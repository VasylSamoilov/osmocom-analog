
const char *print_message(const char *message, int message_length);
int scan_message(const char *message_input, int message_input_length, char *message_output, int message_output_length);
int pocsag_bch_correct(uint32_t *word, uint32_t *corrections_out);
int64_t get_codeword(pocsag_t *pocsag);
void put_codeword(pocsag_t *pocsag, uint32_t word, int8_t slot, int8_t subslot);
void put_codeword_lost(pocsag_t *pocsag, uint32_t word, int8_t slot, int8_t subslot);
void put_rx_end(pocsag_t *pocsag, int whole);

