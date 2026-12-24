/* The remote control servers of the radio: XDR-GTK scan, serial endpoints, UECP replies,
 * and the AF list of another network in the RDS decoder */

#define _GNU_SOURCE
#include "../radio/rds_protocol.c"

#define RATE		2000000
#define TONE_KHZ	100300
#define STATION_KHZ	98000

static int fails;
static int tuned_khz;

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

static void tune(int freq_khz, void *arg)
{
	rds_server_t *srv = arg;

	tuned_khz = freq_khz;
	srv->freq_khz = freq_khz;
}

static void command(rds_server_t *srv, const char *cmd)
{
	xdr_process_cmd(srv, cmd, strlen(cmd));
}

/* What the server has sent since the last call */
static const char *sent(rds_server_t *srv)
{
	static char text[RDS_RING_SIZE];
	int len = rds_ring_used(&srv->tx_ring);

	rds_ring_read(&srv->tx_ring, (uint8_t *)text, len);
	text[len] = '\0';
	return text;
}

#define WEAK_KHZ	100700	/* 60 dB below the carrier on TONE_KHZ */

/* Feed both carriers with weak noise as the tuned receiver sees them, for at most this many blocks */
static void feed(rds_server_t *srv, int blocks)
{
	static float iq[2 * SCAN_FFT_SIZE];
	static unsigned int seed = 1;
	int i;

	while (srv->scan_active && blocks--) {
		double w = 2.0 * M_PI * (TONE_KHZ - tuned_khz) * 1000.0 / RATE;
		double v = 2.0 * M_PI * (WEAK_KHZ - tuned_khz) * 1000.0 / RATE;
		double strong = abs(TONE_KHZ - tuned_khz) < RATE / 2000 ? 0.1 : 0.0;
		double weak = abs(WEAK_KHZ - tuned_khz) < RATE / 2000 ? 0.0001 : 0.0;

		for (i = 0; i < SCAN_FFT_SIZE; i++) {
			iq[2 * i] = strong * cos(w * i) + weak * cos(v * i) + 1e-4 * (rand_r(&seed) / (double)RAND_MAX - 0.5);
			iq[2 * i + 1] = strong * sin(w * i) + weak * sin(v * i) + 1e-4 * (rand_r(&seed) / (double)RAND_MAX - 0.5);
		}
		rds_server_scan_feed_iq(srv, iq, SCAN_FFT_SIZE, tuned_khz * 1000.0, RATE);
	}
}

/* Level of a point in a scan result (dB) */
static double scan_level(const char *result, int khz)
{
	char name[16];
	const char *p;

	snprintf(name, sizeof(name), "%d=", khz);
	p = strstr(result, name);
	return p ? atof(p + strlen(name)) : -1000.0;
}

/* Points in a scan result and the frequency of the strongest */
static int scan_points(const char *result, int *peak_khz)
{
	double best = -1000.0, level;
	int points = 0, freq, used;

	*peak_khz = 0;
	if (*result++ != 'U')
		return -1;
	while (sscanf(result, "%d=%lf,%n", &freq, &level, &used) == 2) {
		points++;
		if (level > best) {
			best = level;
			*peak_khz = freq;
		}
		result += used;
	}
	return points;
}

static void scan_init(rds_server_t *srv)
{
	memset(srv, 0, sizeof(*srv));
	srv->proto = RDS_PROTO_XDR_GTK;
	rds_server_set_scan_callback(srv, tune, srv);
	tune(STATION_KHZ, srv);
}

static void test_deemphasis(void)
{
	static rds_server_t srv;

	scan_init(&srv);
	rds_server_set_deemphasis(&srv, 1);
	check(!strcmp(sent(&srv), "D1\n"), "a client is told of another de-emphasis");
	rds_server_set_deemphasis(&srv, 1);
	check(!strcmp(sent(&srv), ""), "once");
}

static void test_scan(void)
{
	static const char *refused[][3] = {
		{ "Sa0", "Sb200000", "Sc1000" },
		{ "Sa87500", "Sb108000", "Sc0" },
		{ "Sa87500", "Sb108000", "Sc-10" },
		{ "Sa108000", "Sb87500", "Sc100" },
		{ "Sa-2000000000", "Sb2000000000", "Sc1" },
		{ "Sa1", "Sb2147483647", "Sc2147483647" },
	};
	static rds_server_t srv;
	const char *result;
	int i, points, peak;

	scan_init(&srv);
	command(&srv, "Sa99000");
	command(&srv, "Sb103000");
	command(&srv, "Sc100");
	command(&srv, "S");
	feed(&srv, 1000);
	points = scan_points(sent(&srv), &peak);
	printf("      %d points, strongest %d kHz, tuned to %d kHz\n", points, peak, tuned_khz);
	check(points == 41 && peak == TONE_KHZ, "scan wider than the sample rate");
	check(!srv.scan_active && tuned_khz == STATION_KHZ, "back to the station after the scan");

	for (i = 0; i < (int)(sizeof(refused) / sizeof(refused[0])); i++) {
		scan_init(&srv);
		command(&srv, refused[i][0]);
		command(&srv, refused[i][1]);
		command(&srv, refused[i][2]);
		command(&srv, "S");
		check(!srv.scan_active && !strcmp(sent(&srv), "U\n"), "impossible range refused");
		feed(&srv, 10);
	}

	scan_init(&srv);
	command(&srv, "Sa65000");
	command(&srv, "Sb108000");
	command(&srv, "Sc10");
	command(&srv, "S");
	feed(&srv, 3000);
	result = sent(&srv);
	points = scan_points(result, &peak);
	printf("      %d points, strongest %d kHz\n", points, peak);
	check(points == 4301, "65 to 108 MHz in steps of 10 kHz");
	/* a point takes the power from 20 kHz below to 20 kHz above */
	check(abs(peak - TONE_KHZ) <= 20, "strongest point at the carrier");
	printf("      weak carrier %.1f dB, 100 kHz above it %.1f dB\n", scan_level(result, WEAK_KHZ), scan_level(result, WEAK_KHZ + 100));
	check(scan_level(result, WEAK_KHZ) > scan_level(result, WEAK_KHZ + 100) + 10.0, "weak carrier seen beside a strong one");

	scan_init(&srv);
	command(&srv, "Sa1");
	command(&srv, "Sb200000");
	command(&srv, "Sc1");
	command(&srv, "S");
	feed(&srv, 1000);
	check(srv.scan_points_done == SCAN_MAX_POINTS, "scan of 200000 points limited");

	scan_init(&srv);
	command(&srv, "Sa99000");
	command(&srv, "Sb103000");
	command(&srv, "Sc100");
	command(&srv, "S");
	feed(&srv, 3);
	command(&srv, "Sa0");
	command(&srv, "Sb2000000000");
	command(&srv, "Sc0");
	feed(&srv, 1000);
	check(scan_points(sent(&srv), &peak) == 41 && peak == TONE_KHZ, "range changed during a scan");

	scan_init(&srv);
	command(&srv, "Sa99000");
	command(&srv, "Sb103000");
	command(&srv, "Sc100");
	command(&srv, "Sm");
	feed(&srv, 100);
	command(&srv, "S");
	feed(&srv, 1000);
	check(!srv.scan_active && tuned_khz == STATION_KHZ, "back to the station after a scan started in a scan");
}

/* The reply to a request for the PI, with bytes that the frame format reserves */
static void test_uecp(uint16_t pi)
{
	static rds_server_t srv, client;
	static rds_encoder_t encoder;
	uint8_t request[] = { 3, UECP_MEC_PI, 0, 0 };
	const uint8_t *frame;
	int len, i, ends = 0;

	memset(&srv, 0, sizeof(srv));
	memset(&client, 0, sizeof(client));
	srv.encoder = &encoder;
	client.encoder = &encoder;
	rds_enc_set_pi(&encoder, pi);
	uecp_handle_request(&srv, request, sizeof(request));
	len = rds_ring_used(&srv.tx_ring);
	frame = (const uint8_t *)sent(&srv);
	printf("      PI %04X:", pi);
	for (i = 0; i < len; i++) {
		printf(" %02X", frame[i]);
		if (i < len - 1)
			ends += uecp_feed_byte(&client, frame[i]);
	}
	printf("\n");
	/* the frame before its end: address, counter, length, the message with the PI last, CRC */
	check(!ends && client.uecp_len >= 9
	   && client.uecp_frame[client.uecp_len - 4] == pi >> 8 && client.uecp_frame[client.uecp_len - 3] == (pi & 0xff)
	   && uecp_crc16(client.uecp_frame, client.uecp_len - 2) == (client.uecp_frame[client.uecp_len - 2] << 8 | client.uecp_frame[client.uecp_len - 1]),
	   "UECP reply arrives as one frame with a right CRC");
}

static int asciig(rds_server_t *srv, char *command, char answer)
{
	asciig_process_cmd(srv, command, strlen(command));
	return sent(srv)[0] == answer;
}

static void test_asciig_af(void)
{
	static rds_server_t srv;
	static rds_encoder_t encoder;
	const uint8_t *codes = encoder.af_codes;

	srv.encoder = &encoder;
	check(asciig(&srv, "AF=87.6,98.5,107.9", '+'), "ASCII-G sets alternative frequencies");
	check(encoder.af_code_count == 4 && codes[0] == 224 + 3 && codes[1] == 1 && codes[2] == 110 && codes[3] == 204, "with the codes of 87.6, 98.5 and 107.9 MHz");
	check(asciig(&srv, "AF=98.5,120", '-') && encoder.af_code_count == 4 && encoder.af_method_a.vhf_count == 3, "a refused list leaves the one before");
}

/* A frame with one message */
static void uecp_set(rds_server_t *srv, const char *hex)
{
	uint8_t frame[64] = { 0 };
	unsigned int byte;
	int n = 4, used;
	uint16_t crc;

	while (sscanf(hex, "%x%n", &byte, &used) == 1) {
		frame[n++] = byte;
		hex += used;
	}
	frame[3] = n - 4;
	crc = uecp_crc16(frame, n);
	frame[n++] = crc >> 8;
	frame[n++] = crc;
	uecp_process_frame(srv, frame, n);
}

/* IEC 62106-10: programme service 2 is the first other network */
static void test_uecp_eon(void)
{
	static rds_server_t srv;
	static rds_encoder_t encoder;
	const rds_eon_entry_t *eon;
	const uint8_t *answer;
	int i;

	rds_encoder_init(&encoder, 192000, 0x1234, "RADIO 1", "", 0, NULL);
	srv.encoder = &encoder;
	uecp_set(&srv, "01 00 02 56 78");
	eon = rds_enc_eon_get_by_index(&encoder, 0);
	check(eon && eon->pi == 0x5678 && rds_enc_eon_get_enabled(&encoder), "UECP adds another network, which is sent");
	if (!eon)
		return;
	/* the example of A.2.10: 89.6 to 90.0 MHz, 89.9 to 89.1 MHz */
	uecp_set(&srv, "14 00 02 09 00 00 05 15 19 05 18 10 00");
	check(eon->af_count == 0 && eon->mapped_af_count == 2 && eon->mapped_af[0].tuned_af == 0x15 && eon->mapped_af[0].on_af == 0x19
	   && eon->mapped_af[1].tuned_af == 0x18 && eon->mapped_af[1].on_af == 0x10, "UECP mapped frequencies");
	uecp_set(&srv, "14 00 02 06 FF FF 09 15 02 00");
	check(eon->mapped_af_count == 3 && eon->mapped_af[2].kind == RDS_MAPPED_LF_MF && eon->mapped_af[2].on_af == 2, "one more at the end, long wave");
	/* a list: 87.6, 98.5, 100.0 MHz, 225 kHz */
	uecp_set(&srv, "14 00 02 0C 00 00 04 E4 01 04 6E 7D 04 FA 09 00");
	check(eon->mapped_af_count == 0 && eon->af_count == 4 && eon->af[0] == 876 && eon->af[1] == 985 && eon->af[2] == 1000
	   && eon->af[3] == 225 && eon->af_type[3] == RDS_AF_FREQ_LF, "UECP frequency list");
	/* what is asked for (A.6.19) is told in the same form, also when the memory is full */
	sent(&srv);
	uecp_set(&srv, "17 05 14 00 02 00 00");
	answer = (const uint8_t *)sent(&srv);
	check(!memcmp(answer + 5, "\x14\x00\x02\x0C\x00\x00\x04\xE4\x01\x04\x6E\x7D\x04\xFA\x09\x00", 16), "UECP tells the frequency list");
	for (i = 0; i < RDS_EON_MAX_MAPPED_AF; i++) {
		char unit[80];

		snprintf(unit, sizeof(unit), "14 00 02 06 %s 05 %02X 19 00", i ? "FF FF" : "00 00", i + 1);
		uecp_set(&srv, unit);
	}
	sent(&srv);
	uecp_set(&srv, "17 05 14 00 02 00 00");
	answer = (const uint8_t *)sent(&srv);
	check(eon->mapped_af_count == 25 && answer[8] == 75 + 3 && answer[11 + 72] == 5 && answer[11 + 73] == 25 && answer[11 + 75] == 0, "and a full one");
	/* the name in the character set of RDS: 0x91 is a with diaeresis */
	uecp_set(&srv, "02 00 02 52 91 44 49 4F 20 20 20");
	check(!memcmp(eon->ps, "R\x91" "DIO   ", 8), "UECP name of another network");
	/* A.6.8: at the end eight 14B, one other group between them */
	uecp_set(&srv, "15 01 08");
	check(encoder.eon_ta_gap == 1 && encoder.eon_ta_on == 0 && encoder.eon_ta_off == 8, "UECP control of the 14B bursts");
	/* A.6.5: nothing of this network */
	uecp_set(&srv, "3F 00 02 00");
	check(eon->enable_set && !eon->enable_flags, "UECP switches all elements off");
}

/* A text that runs through the service name */
static void test_dynamic_ps(void)
{
	static rds_server_t srv;
	static rds_encoder_t encoder;
	char text[256], request[300];

	rds_encoder_init(&encoder, 192000, 0x1234, "RADIO 1", "", 0, NULL);
	srv.encoder = &encoder;
	check(asciig(&srv, "DPS1=R\303\244dio 7 plays music", '+') && rds_enc_get_dynamic_ps_active(&encoder), "ASCII-G starts a running name");
	asciig_process_cmd(&srv, "DPS1", 4);
	check(!strcmp(sent(&srv), "R\303\244dio 7 plays music\r\n"), "and tells its text as it was given");
	check(asciig(&srv, "DPS1=SHORT", '+') && !rds_enc_get_dynamic_ps_active(&encoder) && !strcmp(encoder.ps, "SHORT   "), "a text that fits is a name that stands");
	memset(text, 'x', 255);
	text[255] = '\0';
	snprintf(request, sizeof(request), "DPS1=%s", text);
	check(asciig(&srv, request, '+') && encoder.ps_dyn_text_len == (int)strlen(encoder.ps_dyn_text) && encoder.ps_dyn_text_len < (int)sizeof(encoder.ps_dyn_text),
	      "the longest text keeps its end in the buffer");
}

void rds_dps_on_ps_cycle_complete(rds_encoder_t *rds);

static int word_pages(const char *text, const char *pages)
{
	static rds_encoder_t encoder;
	char seen[200] = "";
	int i;

	rds_encoder_init(&encoder, 192000, 0x1234, "RADIO 1", "", 0, NULL);
	rds_enc_set_dynamic_ps(&encoder, text, RDS_DPS_WORD, 1, 0);
	for (i = 0; i < encoder.ps_dyn_word_count; i++) {
		snprintf(seen + strlen(seen), sizeof(seen) - strlen(seen), "%s|", encoder.ps);
		rds_dps_on_ps_cycle_complete(&encoder);
	}
	if (strcmp(seen, pages))
		printf("      %s: %s\n", text, seen);
	return !strcmp(seen, pages);
}

static void test_dynamic_ps_words(void)
{
	check(word_pages("NOW PLAYING SONG", "NOW     |PLAYING |SONG    |"), "words that do not fit start a new page");
	check(word_pages("HOT HITS NOW", "HOT HITS|NOW     |"), "words that fill a page");
	check(word_pages("BROADCASTING ON 98.5", "BROADCAS|TING ON |98.5    |"), "a word longer than a page");
}

static void test_serial(void)
{
	static rds_server_t srv;
	char endpoint[RDS_EP_DEV_LEN + 16], answer[64];
	int terminal = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
	int len, i;

	if (terminal < 0 || grantpt(terminal) || unlockpt(terminal)) {
		check(0, "pseudo terminal");
		return;
	}
	snprintf(endpoint, sizeof(endpoint), "%s,9600,8N1", ptsname(terminal));
	check(rds_server_init(&srv, endpoint, RDS_PROTO_XDR_GTK, NULL) == 0, "serial endpoint opened");
	rds_server_poll(&srv);
	rds_server_poll(&srv);
	check(srv.client_fd != RDS_FD_NONE, "serial endpoint open while no data arrives");
	answer[0] = '\0';
	if (write(terminal, "x\n", 2) != 2)
		check(0, "write to the terminal");
	/* signal reports may be sent before the answer, the terminal passes data on with a delay */
	for (i = 0; i < 100 && !strstr(answer, "OK\n"); i++) {
		rds_server_poll(&srv);
		usleep(10000);
		len = read(terminal, answer, sizeof(answer) - 1);
		answer[len > 0 ? len : 0] = '\0';
	}
	check(strstr(answer, "OK\n") != NULL, "serial command answered");
	close(terminal);
	rds_server_poll(&srv);
	check(srv.client_fd == RDS_FD_NONE, "serial endpoint closed when the device is gone");
	rds_server_cleanup(&srv);
}

/* Group 14A variant 4: two AF codes of another network, repeated as a transmitter does */
static void test_eon_af(void)
{
	static rds_decoder_t decoder;
	uint8_t status[4] = { RDS_STATUS_VALID, RDS_STATUS_VALID, RDS_STATUS_VALID, RDS_STATUS_VALID };
	uint16_t first[4] = { 0x1234, 0xE004, 0x0A14, 0x5678 }, second[4] = { 0x1234, 0xE004, 0x141E, 0x5678 };
	int i, seen = 0;

	rds_decoder_init_groups(&decoder, 0, 0, 0);
	for (i = 0; i < 30; i++) {
		rds_decoder_feed_group(&decoder, first, status);
		rds_decoder_feed_group(&decoder, second, status);
	}
	for (i = 0; i < decoder.eon[0].af_count; i++) {
		if (decoder.eon[0].af[i] >= 885 && decoder.eon[0].af[i] <= 905)
			seen |= 1 << (decoder.eon[0].af[i] - 885);
	}
	check(decoder.eon_count == 1 && decoder.eon[0].af_count == 3 && seen == (1 | 1 << 10 | 1 << 20), "AF list of another network without repeats, without a count");
	rds_decoder_exit(&decoder);
}

int main(void)
{
	test_scan();
	test_deemphasis();
	test_uecp(0x1234);
	test_uecp(0xFEFF);
	test_uecp(0xFDFD);
	test_asciig_af();
	test_uecp_eon();
	test_dynamic_ps();
	test_dynamic_ps_words();
	test_serial();
	test_eon_af();
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
