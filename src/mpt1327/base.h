
#define MAX_GROUP_BLOCKS	64
#define MAX_DISPATCHERS		64

void init_sysdef (uint16_t sys, int wt, int per, int pon, int timeout);
int mpt1327_pressel_messages(void);
int mpt1327_add_groups(const char *text);
int mpt1327_add_dispatcher(const char *text);
int mpt1327_set_numbers(int offset, const char *prefix);
enum mpt1327_number_rule {
	NUMBER_RULE_CALLED,	/* number a radio unit dials, given to the network */
	NUMBER_RULE_CALLER,	/* number of the calling radio unit, given to the network */
};
int mpt1327_set_number_rule(enum mpt1327_number_rule which, const char *strip, const char *prefix);
int mpt1327_set_queue(int seconds);
int mpt1327_add_units(const char *text);
void mpt1327_set_register_demand(int on);
void flush_units(void);
void mpt1327_flush_queue(mpt1327_t *cc);
mpt1327_call_t *find_call_callref(uint32_t callref);
int mpt1327_send_codeword(mpt1327_t *mpt1327, uint64_t *bits);
void mpt1327_receive_corrupt(mpt1327_t *mpt1327);
void mpt1327_receive_codeword(mpt1327_t *mpt1327, uint64_t bits, double quality, double level);
void mpt1327_signal_indication(mpt1327_t *mpt1327);
int mpt1327_send_status(uint8_t prefix, uint16_t ident, int status);
int mpt1327_send_text(uint8_t prefix, uint16_t ident, const char *text);
