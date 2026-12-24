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

/* Feed a carrier on TONE_KHZ with weak noise as the tuned receiver sees it, for at most this many blocks */
static void feed(rds_server_t *srv, int blocks)
{
	static float iq[2 * SCAN_FFT_SIZE];
	static unsigned int seed = 1;
	int i;

	while (srv->scan_active && blocks--) {
		double w = 2.0 * M_PI * (TONE_KHZ - tuned_khz) * 1000.0 / RATE;
		int audible = abs(TONE_KHZ - tuned_khz) < RATE / 2000;

		for (i = 0; i < SCAN_FFT_SIZE; i++) {
			iq[2 * i] = (audible ? 0.1 * cos(w * i) : 0.0) + 1e-4 * (rand_r(&seed) / (double)RAND_MAX - 0.5);
			iq[2 * i + 1] = (audible ? 0.1 * sin(w * i) : 0.0) + 1e-4 * (rand_r(&seed) / (double)RAND_MAX - 0.5);
		}
		rds_server_scan_feed_iq(srv, iq, SCAN_FFT_SIZE, tuned_khz * 1000.0, RATE);
	}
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

int main(void)
{
	test_scan();
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
