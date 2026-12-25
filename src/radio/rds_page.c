/* RDS paging calls from the FIFO and from the control socket (rds_page.h) */

#include <stdio.h>
#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <errno.h>
#include "../liblogging/logging.h"
#include "rds.h"
#include "rds_tables.h"
#include "rds_page.h"

/*
 * FIFO
 */

static const struct {
	const char			*name;
	enum rds_paging_msg_type	type;
} line_types[] = {
	{ "tone", RDS_PAGING_TONE },
	{ "numeric", RDS_PAGING_NUM10 },
	{ "numeric10", RDS_PAGING_NUM10 },
	{ "numeric18", RDS_PAGING_NUM18 },
	{ "alpha", RDS_PAGING_ALPHA },
	{ "vnum", RDS_PAGING_VNUM },
	{ "functions", RDS_PAGING_FUNCTIONS },
	{ "func", RDS_PAGING_FUNCTIONS },
	{ "intl15", RDS_PAGING_INTL15 },
	{ "intlfunc", RDS_PAGING_INTLFUNC },
	{ .name = NULL }
};

/* Decode <0xCC> hex escapes in a message string in-place.
 * Returns new length. E.g. "AB<0x0D>CD" -> "AB\rCD" (len=5).
 * Invalid escapes are passed through verbatim. */
static int paging_decode_hex_escapes(char *msg, int len)
{
	int r = 0, w = 0;

	while (r < len) {
		if (r + 5 < len &&
		    msg[r] == '<' && msg[r+1] == '0' && msg[r+2] == 'x' &&
		    msg[r+5] == '>') {
			/* Try to parse 2 hex digits */
			char hex[3] = { msg[r+3], msg[r+4], '\0' };
			char *end;
			unsigned long val = strtoul(hex, &end, 16);
			if (end == hex + 2) {
				msg[w++] = (char)(uint8_t)val;
				r += 6;
				continue;
			}
		}
		msg[w++] = msg[r++];
	}
	msg[w] = '\0';
	return w;
}

/* Parse space-separated key=value options for paging FIFO.
 * Supported: repeat=N interval=N tonetype=N ni=0|1 cc=NNN opc=N priority=high|normal */
static void paging_parse_options(const char *opts, int opts_len,
				 int *repeat, double *interval,
				 uint8_t *tonetype, uint8_t *ni,
				 uint16_t *country_code, uint8_t *opc, int *priority)
{
	char buf[256];
	char *p, *token, *saveptr;

	*repeat = 0;
	*interval = 0;
	*tonetype = 0;
	*ni = 0;
	*country_code = 0;
	*opc = 0;
	*priority = 0;

	if (!opts || opts_len <= 0)
		return;

	if (opts_len >= (int)sizeof(buf))
		opts_len = sizeof(buf) - 1;
	memcpy(buf, opts, opts_len);
	buf[opts_len] = '\0';

	for (token = strtok_r(buf, " \t", &saveptr);
	     token;
	     token = strtok_r(NULL, " \t", &saveptr)) {
		if ((p = strchr(token, '=')) != NULL) {
			*p++ = '\0';
			if (!strcasecmp(token, "repeat"))
				*repeat = atoi(p);
			else if (!strcasecmp(token, "interval"))
				*interval = atoi(p);
			else if (!strcasecmp(token, "tonetype"))
				*tonetype = (uint8_t)atoi(p);
			else if (!strcasecmp(token, "ni"))
				*ni = (uint8_t)atoi(p);
			else if (!strcasecmp(token, "cc"))
				*country_code = (uint16_t)atoi(p);
			else if (!strcasecmp(token, "opc"))
				*opc = (uint8_t)atoi(p);
			else if (!strcasecmp(token, "priority")) {
				*priority = page_priority_is_high(p);
				if (*priority < 0) {
					LOGP(DRADIO, LOGL_NOTICE, "RDS paging FIFO: invalid priority '%s', use high or normal\n", p);
					*priority = 0;
				}
			}
		}
	}
}

/* Process a single paging command line.
 * Format: address,type,options,message  (always 3 commas)
 * Types: tone, numeric, numeric10, numeric18, alpha
 * Options: space-separated key=value (can be empty):
 *   repeat=N      total send count (1-15, default 1)
 *   interval=N    seconds between repeats (default 5)
 *   tonetype=N    E2-E0 for tone-only (0-7, default 0)
 *   ni=0|1        national/international (default 0)
 *   cc=NNN        E.212 MCC for international (e.g. 255=Ukraine)
 *   opc=N         Operator Code 1-15 for international
 *   priority=high the first transmission before the calls without
 * Message: everything after 3rd comma (commas in payload preserved) */
void rds_page_line(rds_tx_app_t *app, char *line)
{
	int i, comma_count = 0;
	int comma1 = -1, comma2 = -1, comma3 = -1;
	int len = strlen(line);
	char addr_buf[16], type_buf[32];
	rds_page_t page = { .address = 0 };
	char *msg, why[256] = "";
	int msg_len, type;

	/* Find exactly 3 commas */
	for (i = 0; i < len; i++) {
		if (line[i] == ',') {
			comma_count++;
			if (comma_count == 1) comma1 = i;
			else if (comma_count == 2) comma2 = i;
			else if (comma_count == 3) { comma3 = i; break; }
		}
	}

	if (comma_count < 3) {
		LOGP(DRADIO, LOGL_NOTICE,
		     "RDS paging FIFO: format is address,type,options,message\n"
		     "  address: 0-999999\n"
		     "  types:   tone|numeric|numeric10|numeric18|alpha|vnum|functions|intl15|intlfunc\n"
		     "  options: repeat=N interval=N tonetype=N ni=0|1 cc=NNN opc=N priority=high\n"
		     "  message: payload after 3rd comma (commas allowed)\n"
		     "  examples:\n"
		     "    200078,tone,,\n"
		     "    200078,tone,tonetype=3 repeat=2,\n"
		     "    200078,numeric,,1234567890\n"
		     "    200078,alpha,,Hello World\n"
		     "    200078,alpha,repeat=3 interval=5,Hello, World!\n"
		     "    200078,alpha,ni=1 cc=255 opc=1,International msg\n"
		     "    200078,vnum,,31415926535\n");
		return;
	}

	/* Extract address */
	if (comma1 >= (int)sizeof(addr_buf)) comma1 = sizeof(addr_buf) - 1;
	memcpy(addr_buf, line, comma1);
	addr_buf[comma1] = '\0';
	page.address = (uint32_t)atoi(addr_buf);

	/* Extract type */
	{
		int tlen = comma2 - comma1 - 1;
		if (tlen >= (int)sizeof(type_buf)) tlen = sizeof(type_buf) - 1;
		memcpy(type_buf, line + comma1 + 1, tlen);
		type_buf[tlen] = '\0';
	}

	/* Parse options */
	paging_parse_options(line + comma2 + 1, comma3 - comma2 - 1,
			     &page.sends, &page.interval, &page.tonetype, &page.ni,
			     &page.country_code, &page.opc, &page.priority);

	/* Message is everything after 3rd comma */
	msg = line + comma3 + 1;
	msg_len = len - comma3 - 1;

	/* Decode <0xCC> hex escapes in message (in-place) */
	msg_len = paging_decode_hex_escapes(msg, msg_len);

	for (type = 0; line_types[type].name; type++) {
		if (!strcasecmp(type_buf, line_types[type].name))
			break;
	}
	if (!line_types[type].name) {
		LOGP(DRADIO, LOGL_ERROR, "RDS paging FIFO: unknown type '%s'\n", type_buf);
		return;
	}
	page.type = line_types[type].type;
	page.text = msg;
	if (rds_tx_app_page(app, &page, why, sizeof(why)) < 0) {
		LOGP(DRADIO, LOGL_ERROR, "RDS paging FIFO: %s addr=%02u-%04u: %s, nothing sent\n",
		     line_types[type].name, page.address / 10000, page.address % 10000, why);
		return;
	}
	LOGP(DRADIO, LOGL_NOTICE, "RDS Paging FIFO: %s addr=%02u-%04u len=%d repeat=%d interval=%.0f tonetype=%d ni=%d cc=%d opc=%d msg=\"%s\"\n",
	     line_types[type].name, page.address / 10000, page.address % 10000, msg_len, page.sends, page.interval,
	     page.tonetype, page.ni, page.country_code, page.opc, msg);
}

/*
 * control socket
 */

static const char *const page_types[] = { "auto", "tone", "numeric", "alpha", "vnum", "functions", "intl15", "intlfunc", NULL };
static const enum rds_paging_msg_type page_type_values[] = {
	RDS_PAGING_TONE, RDS_PAGING_TONE, RDS_PAGING_NUM10, RDS_PAGING_ALPHA,
	RDS_PAGING_VNUM, RDS_PAGING_FUNCTIONS, RDS_PAGING_INTL15, RDS_PAGING_INTLFUNC,
};
static const char *const page_charsets[] = { "standard", "pager", NULL };

#define ARG(member)	.name = #member, .offset = offsetof(rds_page_args_t, member)
#define ARG_INT(member, minimum, maximum)	ARG(member), .type = SETTING_INT, .min = minimum, .max = maximum, .range = SETTING_REFUSE

const setting_t rds_page_args[] = {
	{ ARG(to), .type = SETTING_STRING, .max = sizeof(((rds_page_args_t *)0)->to), .range = SETTING_REFUSE, .help = "address of the pager, 0-999999" },
	{ ARG(type), .type = SETTING_ENUM, .choices = page_types, .help = "auto: tone, numeric or alpha, from the text; vnum, functions and ni are enhanced paging" },
	{ ARG(text), .type = SETTING_STRING, .max = sizeof(((rds_page_args_t *)0)->text), .range = SETTING_REFUSE, .help = "UTF-8, a code of the pager as <0xNN>" },
	{ ARG(charset), .type = SETTING_ENUM, .choices = page_charsets, .help = "of an alpha text: standard: table E.1 of EN 50067; pager: the table read from the display of a pager, only the characters it shows, $ is code 0x24" },
	{ ARG_INT(repeat, 0, RDS_PAGING_COUNTER_MAX - 1), .help = "transmissions after the first one" },
	{ ARG(interval), .type = SETTING_DOUBLE, .min = 1, .max = 86400, .range = SETTING_REFUSE, .def = RDS_PAGING_DEFAULT_INTERVAL, .unit = "s", .help = "between transmissions" },
	{ ARG(priority), .type = SETTING_ENUM, .choices = page_priority_names, .help = "high: its first transmission before the others; not told to the pager, default and low are normal" },
	{ ARG_INT(tonetype, 0, 7), .help = "of a tone" },
	{ ARG_INT(ni, 0, 1), .help = "1: an international message" },
	{ ARG_INT(cc, 0, 999), .help = "mobile country code of an international message, 0: --rds-paging-cc with ni=1" },
	{ ARG_INT(opc, 0, 15), .help = "operator code of an international message, 0: --rds-paging-opc" },
	{ .name = NULL }
};

/* The text in the code of the pager, table E.1 of EN 50067 or the table of a pager's display
 * (pager_table): its length, or -EINVAL */
static int encode_text(const char *text, int pager_table, char *out, int size, char *why, size_t len)
{
	int (*encode)(const char *utf8, uint8_t *codes, int max_len, int *bad) = pager_table ? nokia_pager_encode_text : rds_encode_text;
	int n = 0, bytes, bad, used;
	unsigned int value;
	uint8_t code[4];
	char one[5];

	while (*text) {
		if (n == size - 1) {
			snprintf(why, len, "the text is too long");
			return -EINVAL;
		}
		used = 0;
		if (sscanf(text, "<0x%2x>%n", &value, &used) == 1 && used == 6) {
			if (!value) {
				snprintf(why, len, "code 0x00 cannot be sent");
				return -EINVAL;
			}
			out[n++] = value;
			text += used;
			continue;
		}
		if ((uint8_t)*text < 0x20) {
			out[n++] = *text++;
			continue;
		}
		for (bytes = 1; bytes < 4 && ((uint8_t)text[bytes] & 0xc0) == 0x80; bytes++)
			;
		memcpy(one, text, bytes);
		one[bytes] = '\0';
		bad = 0;
		if (encode(one, code, sizeof(code), &bad) != 1 || bad) {
			snprintf(why, len, "a pager has no code for '%s'", one);
			return -EINVAL;
		}
		out[n++] = code[0];
		text += bytes;
	}
	out[n] = '\0';
	return n;
}

int rds_page_run(rds_tx_app_t *app, const void *args, json_out_t *result, char *why, size_t len)
{
	const rds_page_args_t *a = args;
	char text[RDS_PAGING_MSG_MAX + 2];
	rds_page_t page = {
		.type = page_type_values[a->type], .text = text, .shown = a->text, .sends = a->repeat + 1, .interval = a->interval,
		.tonetype = a->tonetype, .ni = a->ni, .country_code = a->cc, .opc = a->opc,
		.priority = (a->priority == PAGE_PRIORITY_HIGH),
	};
	int rc;

	page.address = atoi(a->to);
	if (!strcmp(page_types[a->type], "auto") && a->text[0]) {
		if (!a->ni && strlen(a->text) <= RDS_PAGING_NUM18_DIGITS && strspn(a->text, "0123456789 ") == strlen(a->text))
			page.type = RDS_PAGING_NUM10;
		else
			page.type = RDS_PAGING_ALPHA;
	}
	if (page.type == RDS_PAGING_TONE && a->text[0]) {
		snprintf(why, len, "a tone has no text");
		return -EINVAL;
	}
	if (page.type == RDS_PAGING_ALPHA) {
		rc = encode_text(a->text, a->charset, text, sizeof(text), why, len);
		if (rc < 0)
			return rc;
	} else if (snprintf(text, sizeof(text), "%s", a->text) >= (int)sizeof(text)) {
		snprintf(why, len, "the text is too long");
		return -EINVAL;
	}
	rc = rds_tx_app_page(app, &page, why, len);
	if (rc < 0)
		return rc;
	json_integer(result, "msg", rc);
	return 0;
}
