/* Subaudible signalling for land mobile FM: CTCSS and DCS (subaudible.h, ANSI/TIA-603-E) */

#include <string.h>
#include <math.h>
#include <errno.h>
#include "subaudible.h"

/* Table 2 */
const double subaud_ctcss[SUBAUD_CTCSS_NUM] = {
	67.0, 69.3, 71.9, 74.4, 77.0, 79.7, 82.5, 85.4, 88.5, 91.5,
	94.8, 97.4, 100.0, 103.5, 107.2, 110.9, 114.8, 118.8, 123.0, 127.3,
	131.8, 136.5, 141.3, 146.2, 151.4, 156.7, 162.2, 167.9, 173.8, 179.9,
	186.2, 192.8, 203.5, 210.7, 218.1, 225.7, 233.6, 241.8, 250.3,
};

/* Table 4 (octal) */
const int subaud_dcs[SUBAUD_DCS_NUM] = {
	0023, 0025, 0026, 0031, 0032, 0043, 0047, 0051, 0054, 0065, 0071, 0072, 0073, 0074, 0114,
	0115, 0116, 0125, 0131, 0132, 0134, 0143, 0152, 0155, 0156, 0162, 0165, 0172, 0174, 0205,
	0223, 0226, 0243, 0244, 0245, 0251, 0261, 0263, 0265, 0271, 0306, 0311, 0315, 0331, 0343,
	0346, 0351, 0364, 0365, 0371, 0411, 0412, 0413, 0423, 0431, 0432, 0445, 0464, 0465, 0466,
	0503, 0506, 0516, 0532, 0546, 0565, 0606, 0612, 0624, 0627, 0631, 0632, 0654, 0662, 0664,
	0703, 0712, 0723, 0731, 0732, 0734, 0743, 0754,
};

int subaud_ctcss_index(double hz)
{
	for (int i = 0; i < SUBAUD_CTCSS_NUM; i++)
		if (subaud_ctcss[i] > 0.0 && fabs(subaud_ctcss[i] - hz) < 0.05)
			return i;
	return -1;
}

int subaud_dcs_index(int code)
{
	for (int i = 0; i < SUBAUD_DCS_NUM; i++)
		if (subaud_dcs[i] == code)
			return i;
	return -1;
}

/* Golay (23,12), generator x^11 + x^10 + x^6 + x^5 + x^4 + x^2 + 1 (0xc75), systematic: the
 * data in the low 12 bits ("100" and the code), the check bits above them (Table 4: all 83
 * patterns, test_subaudible) */
uint32_t subaud_dcs_word(int code)
{
	uint32_t data = (4u << 9) | ((uint32_t)code & 0x1ff), r = data << 11;

	for (int i = 22; i >= 11; i--)
		if (r & (1u << i))
			r ^= 0xc75u << (i - 11);
	return ((r & 0x7ff) << 12) | data;
}

double subaud_std_level(double rated_hz, double *min_hz, double *max_hz)
{
	double std = (rated_hz <= 2500.0) ? 350.0 : (rated_hz <= 4000.0) ? 400.0 : 500.0;

	if (min_hz)
		*min_hz = std;
	if (max_hz)
		*max_hz = 2.0 * std - ((std == 350.0) ? 100.0 : 0.0);	/* 600 / 800 / 1000 */
	return std;
}

void subaud_enc_init(subaud_enc_t *e, double rate)
{
	memset(e, 0, sizeof(*e));
	e->rate = rate;
}

void subaud_enc_set_level(subaud_enc_t *e, double level)
{
	e->level = (level < 0.0) ? 0.0 : level;
}

int subaud_enc_set_ctcss(subaud_enc_t *e, double hz, int burst)
{
	if (subaud_ctcss_index(hz) < 0 || subaud_enc_set_burst(e, burst) < 0)
		return -EINVAL;
	/* the phase goes on: no step when the tone changes */
	e->freq = hz;
	e->mode = SUBAUD_CTCSS;
	e->tail = 0;
	return 0;
}

int subaud_enc_set_dcs(subaud_enc_t *e, int code, int inverted)
{
	if (subaud_dcs_index(code) < 0)
		return -EINVAL;
	if (e->mode == SUBAUD_DCS && e->tail == 0) {
		/* the word being sent ends first */
		e->next_code = code;
		e->next_inverted = inverted;
		e->code_pending = 1;
		return 0;
	}
	e->code = code;
	e->inverted = inverted;
	e->word = subaud_dcs_word(code);
	e->bitpos = 0.0;
	e->last_level = 0.0;
	e->code_pending = 0;
	e->mode = SUBAUD_DCS;
	e->tail = 0;
	return 0;
}

void subaud_enc_off(subaud_enc_t *e)
{
	e->mode = SUBAUD_OFF;
	e->tail = 0;
	e->code_pending = 0;
}

int subaud_enc_set_burst(subaud_enc_t *e, int burst)
{
	if (burst != SUBAUD_BURST_OFF && burst != SUBAUD_BURST_120 && burst != SUBAUD_BURST_180)
		return -EINVAL;
	e->burst = burst;
	return 0;
}

void subaud_enc_reset(subaud_enc_t *e)
{
	double rate = e->rate, level = e->level;

	subaud_enc_init(e, rate);
	e->level = level;
}

void subaud_enc_get(const subaud_enc_t *e, subaud_enc_info_t *info)
{
	memset(info, 0, sizeof(*info));
	info->mode = e->mode;
	info->level = e->level;
	info->ctcss_hz = e->freq;
	info->burst = e->burst;
	info->dcs_code = e->code;
	info->dcs_inverted = e->inverted;
	info->pending = e->code_pending;
	info->pending_code = e->next_code;
	info->pending_inverted = e->next_inverted;
	info->tail = e->tail;
}

double subaud_enc_tail(subaud_enc_t *e)
{
	if (e->tail)
		return 0.0;
	if (e->mode == SUBAUD_CTCSS && e->burst != SUBAUD_BURST_OFF) {
		e->phase += (e->burst == SUBAUD_BURST_180) ? 0.5 : 1.0 / 3.0;
		e->tail_left = (e->burst == SUBAUD_BURST_180) ? 0.150 : 0.180;
	} else if (e->mode == SUBAUD_DCS) {
		e->phase = 0.0;
		e->tail_left = SUBAUD_TURNOFF_S;
	} else {
		e->tail = 2;
		return 0.0;
	}
	e->tail = 1;
	return e->tail_left;
}

static double bit_level(const subaud_enc_t *e, int k)
{
	double v = ((e->word >> k) & 1) ? 1.0 : -1.0;

	return e->inverted ? -v : v;
}

void subaud_enc_add(subaud_enc_t *e, double *buf, int n)
{
	double dt = 1.0 / e->rate;

	for (int i = 0; i < n; i++) {
		double v = 0.0;

		if (e->tail == 2 || e->mode == SUBAUD_OFF)
			continue;
		if (e->tail == 1) {
			e->tail_left -= dt;
			if (e->tail_left < 0.0) {
				e->tail = 2;
				continue;
			}
		}
		if (e->mode == SUBAUD_CTCSS || (e->mode == SUBAUD_DCS && e->tail == 1)) {
			double f = (e->mode == SUBAUD_CTCSS) ? e->freq : SUBAUD_TURNOFF_HZ;

			v = sin(2.0 * M_PI * e->phase);
			e->phase += f * dt;
			if (e->phase >= 1.0)
				e->phase -= floor(e->phase);
		} else {
			int k = (int)e->bitpos;
			double frac = e->bitpos - k, now = bit_level(e, k);
			double before = k ? bit_level(e, k - 1) : e->last_level;

			v = now;
			if (frac < SUBAUD_DCS_EDGE && before != now)
				v = before + (now - before) * (0.5 - 0.5 * cos(M_PI * frac / SUBAUD_DCS_EDGE));
			e->bitpos += SUBAUD_DCS_RATE * dt;
			if (e->bitpos >= SUBAUD_DCS_BITS) {
				e->bitpos -= SUBAUD_DCS_BITS;
				e->last_level = bit_level(e, SUBAUD_DCS_BITS - 1);
				if (e->code_pending) {
					e->code = e->next_code;
					e->inverted = e->next_inverted;
					e->word = subaud_dcs_word(e->code);
					e->code_pending = 0;
				}
			}
		}
		buf[i] += e->level * v;
	}
}
