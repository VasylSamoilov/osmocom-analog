/* osmo-sdr-list: what a driver tells about a device, as JSON */

#ifndef _OSMOWEB_SDR_FORM_H
#define _OSMOWEB_SDR_FORM_H

#include "../libcontrol/json.h"
#include "../libsdr/sdr_duplex.h"

#define SDR_FORM_PAIRS		24	/* key=value pairs of a device */
#define SDR_FORM_NAMES		16	/* antennas or clock sources of a device */
#define SDR_FORM_NAME_BYTES	32
#define SDR_FORM_RANGES		16	/* ranges of sample rates */

/* The parameters of one direction of a device */
typedef struct sdr_parameters {
	int	present;		/* the device has this direction */
	int	gain_known;
	double	gain_min, gain_max;	/* dB */
	double	gain_step;		/* dB, 0: not known */
	char	antennas[SDR_FORM_NAMES][SDR_FORM_NAME_BYTES];
	int	antenna_count;
	double	rate_min[SDR_FORM_RANGES], rate_max[SDR_FORM_RANGES];	/* samples a second */
	int	rate_count;
	int	rates_joined;		/* more than fit: one range from the lowest to the highest */
} sdr_parameters_t;

typedef struct sdr_probe {
	sdr_parameters_t	rx, tx;
	enum sdr_duplex	duplex;
	int		time_stamps;		/* 1: hardware time, 0: none, -1: not known before it runs */
	char		clocks[SDR_FORM_NAMES][SDR_FORM_NAME_BYTES];
	int		clock_count;
	char		clock[SDR_FORM_NAME_BYTES];	/* the source in use, "": not told */
	int		ref_locked, gps_locked;	/* 1: locked, 0: not, -1: not told */
	double		temperature;		/* C, NAN: not told */
} sdr_probe_t;

/* Split "key=value,key=value" in place. Returns the pairs, at most max */
int sdr_form_split(char *text, const char **keys, const char **vals, int max);
/* The value of a key, or NULL */
const char *sdr_form_value(const char **keys, const char **vals, int count, const char *key);

/* How the device is reached, from what its driver tells: "usb", "network", "local" (the program runs on
 * the radio itself), or "" if the driver does not tell */
const char *sdr_form_connection(const char *driver, const char **keys, const char **vals, int count);
/* One device as an object: {"driver","args","values":{...},"label","serial","connection"} */
void sdr_form_device(json_out_t *out, const char *driver, const char *args, const char *label, const char *serial,
	const char **keys, const char **vals, int count);
/* A device as UHD's search names it ("type=...,name=...,serial=...,product=..."); the text is changed.
 * It is selected by its serial, or by the whole text if it has none. */
void sdr_form_uhd(json_out_t *out, char *address);
/* An RTL-SDR stick at this index. It is selected by its serial if no other stick has the same,
 * else by its index. */
void sdr_form_rtl(json_out_t *out, int index, const char *name, const char *manufacturer, const char *product,
	const char *serial, int serial_unique);

/* A name into a list of names, if there is room and it is not empty */
void sdr_form_add_name(char names[][SDR_FORM_NAME_BYTES], int *count, const char *name);
/* A range of sample rates into the parameters; more than fit become one range from the lowest to the highest */
void sdr_form_add_rate(sdr_parameters_t *parameters, double min, double max);
/* The parameters of a device: {"probe":{"driver","args","duplex","time_stamps","rx":{...},"tx":{...},"clock_sources":[...],
 * "clock":{"source","reference","gps","temperature"}}}, a lock as "locked", "unlocked" or null */
void sdr_form_probe(json_out_t *out, const char *driver, const char *args, const sdr_probe_t *probe);

#endif /* _OSMOWEB_SDR_FORM_H */
