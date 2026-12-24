/* Messages of a base station to the fuvst that end too early: no answer, no call, the database is kept */

#define mtp_send keep_send
#include "../fuvst/fuvst.c"
#undef mtp_send

/* The settings and the texts of the program */
double gebuehren;
int alarms, authentication, warmstart;
const char *aaimage[] = { NULL };
void print_help(const char __attribute__((unused)) *arg0) {}

/* Messages sent to the base station */
static int sent;

int keep_send(mtp_t __attribute__((unused)) *mtp, enum mtp_prim __attribute__((unused)) prim, uint8_t __attribute__((unused)) slc, uint8_t __attribute__((unused)) *data, int __attribute__((unused)) len)
{
	sent++;
	return 0;
}

static int fails;

static void check(int ok, const char *what, int opcode, int len)
{
	if (ok)
		return;
	fails++;
	printf("FAIL  opcode %02x with %d octets: %s\n", opcode, len, what);
}

static int subscribers(void)
{
	cnetz_db_t *db;
	int n = 0;

	for (db = cnetz_db_head; db; db = db->next)
		n++;
	return n;
}

int main(void)
{
	/* the messages with fields and the octets they need */
	static const struct { uint8_t opcode; int len; } msg[] = {
		{ OPCODE_SSSAF, 11 }, { OPCODE_SSAF, 1 }, { OPCODE_SFAF, 1 }, { OPCODE_EBAF, 6 },
		{ OPCODE_ABAF, 3 }, { OPCODE_GVAF, 11 }, { OPCODE_GVWAF, 11 }, { OPCODE_STAF, 10 },
		{ OPCODE_NAF, 1 }, { OPCODE_AAF, 2 }, { OPCODE_AQF, 1 }, { OPCODE_XADBF, 6 },
		{ OPCODE_SADQF, 11 },
	};
	static fuvst_t zzk;
	static const char *kanal = "1";
	uint8_t call[11] = { 0x39, 0x30, 0x43, 0x03, 0x21 };
	size_t i;
	int len;

	zzk.sender.kanal = kanal;
	zzk.chan_type = CHAN_TYPE_ZZK;
	zzk.link = 1;
	sender_head = &zzk.sender;
	add_db(2, 3, 12345, 1, -1);

	for (i = 0; i < sizeof(msg) / sizeof(msg[0]); i++) {
		for (len = 0; len < msg[i].len; len++) {
			/* exact size, for the address sanitizer */
			uint8_t *data = calloc(1, len ? len : 1);

			sent = 0;
			message_receive(&zzk, 1, msg[i].opcode, data, len);
			free(data);
			check(!sent, "answered", msg[i].opcode, len);
			check(!search_transaction_ident(1), "call created", msg[i].opcode, len);
			check(subscribers() == 1, "database changed", msg[i].opcode, len);
		}
	}

	/* a whole one is taken */
	sent = 0;
	message_receive(&zzk, 1, OPCODE_GVAF, call, sizeof(call));
	check(sent == 1 && search_transaction_ident(1), "call not taken", OPCODE_GVAF, sizeof(call));
	if (search_transaction_ident(1))
		check(!strcmp(search_transaction_ident(1)->number, "012"), "wrong number", OPCODE_GVAF, sizeof(call));

	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
