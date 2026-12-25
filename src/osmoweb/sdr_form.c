/* osmo-sdr-list: what a driver tells about a device, as JSON */

#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <math.h>
#include "sdr_form.h"

int sdr_form_split(char *text, const char **keys, const char **vals, int max)
{
	char *pair, *equal, *next;
	int count = 0;

	for (pair = text; pair && *pair && count < max; pair = next) {
		next = strchr(pair, ',');
		if (next)
			*next++ = '\0';
		while (*pair == ' ')
			pair++;
		equal = strchr(pair, '=');
		if (!equal || equal == pair)
			continue;
		*equal = '\0';
		keys[count] = pair;
		vals[count++] = equal + 1;
	}
	return count;
}

const char *sdr_form_value(const char **keys, const char **vals, int count, const char *key)
{
	int i;

	for (i = 0; i < count; i++) {
		if (!strcmp(keys[i], key))
			return vals[i];
	}
	return NULL;
}

const char *sdr_form_connection(const char *driver, const char **keys, const char **vals, int count)
{
	/* SoapySDR drivers for radios that have only USB */
	static const char *const usb_only[] = { "rtlsdr", "hackrf", "airspy", "airspyhf", "bladerf" };
	const char *name = sdr_form_value(keys, vals, count, "driver"), *uri = sdr_form_value(keys, vals, count, "uri");
	const char *type = sdr_form_value(keys, vals, count, "type"), *media = sdr_form_value(keys, vals, count, "media");
	size_t i;

	if (!strcmp(driver, "rtl"))
		return "usb";
	if ((name && !strcasecmp(name, "remote")) || sdr_form_value(keys, vals, count, "remote"))
		return "network";
	if (uri && !strncasecmp(uri, "usb:", 4))
		return "usb";
	if (uri && !strncasecmp(uri, "ip:", 3))
		return "network";
	if (uri && !strncasecmp(uri, "local:", 6))
		return "local";
	/* LimeSDR: "USB 3.0" or "PCIe"; its addr is no network address */
	if (media)
		return strncasecmp(media, "USB", 3) ? "" : "usb";
	if (sdr_form_value(keys, vals, count, "hostname") || sdr_form_value(keys, vals, count, "addr"))
		return "network";
	/* UHD: the B200 series is found as b200, the others with USB as usrp1 and b100 */
	if (type && (!strcmp(type, "b200") || !strcmp(type, "b100") || !strcmp(type, "usrp1")))
		return "usb";
	for (i = 0; name && i < sizeof(usb_only) / sizeof(usb_only[0]); i++) {
		if (!strcasecmp(name, usb_only[i]))
			return "usb";
	}
	return "";
}

void sdr_form_device(json_out_t *out, const char *driver, const char *args, const char *label, const char *serial,
	const char **keys, const char **vals, int count)
{
	int i;

	json_open(out, NULL, '{');
	json_string(out, "driver", driver);
	json_string(out, "args", args);
	json_open(out, "values", '{');
	for (i = 0; i < count; i++)
		json_string(out, keys[i], vals[i]);
	json_close(out, '}');
	json_string(out, "label", (label && label[0]) ? label : args);
	json_string(out, "serial", serial ? serial : "");
	json_string(out, "connection", sdr_form_connection(driver, keys, vals, count));
	json_close(out, '}');
}

void sdr_form_uhd(json_out_t *out, char *address)
{
	const char *keys[SDR_FORM_PAIRS], *vals[SDR_FORM_PAIRS], *serial, *product, *name, *type;
	char whole[512], args[512], label[160];
	int count;

	snprintf(whole, sizeof(whole), "%s", address);
	count = sdr_form_split(address, keys, vals, SDR_FORM_PAIRS);
	serial = sdr_form_value(keys, vals, count, "serial");
	product = sdr_form_value(keys, vals, count, "product");
	name = sdr_form_value(keys, vals, count, "name");
	type = sdr_form_value(keys, vals, count, "type");
	if (serial && serial[0])
		snprintf(args, sizeof(args), "serial=%s", serial);
	else
		snprintf(args, sizeof(args), "%s", whole);
	snprintf(label, sizeof(label), "%s%s%s%s%s",
		(product && product[0]) ? product : ((type && type[0]) ? type : "UHD device"),
		(name && name[0]) ? " " : "", (name && name[0]) ? name : "",
		(serial && serial[0]) ? " " : "", (serial && serial[0]) ? serial : "");
	sdr_form_device(out, "uhd", args, label, serial, keys, vals, count);
}

void sdr_form_rtl(json_out_t *out, int index, const char *name, const char *manufacturer, const char *product,
	const char *serial, int serial_unique)
{
	const char *keys[4] = { "index", "name", "manufacturer", "product" }, *vals[4];
	char number[16], args[300], label[400];

	snprintf(number, sizeof(number), "%d", index);
	vals[0] = number;
	vals[1] = name ? name : "";
	vals[2] = manufacturer ? manufacturer : "";
	vals[3] = product ? product : "";
	if (serial && serial[0] && serial_unique)
		snprintf(args, sizeof(args), "serial=%s", serial);
	else
		snprintf(args, sizeof(args), "index=%d", index);
	snprintf(label, sizeof(label), "%s%s%s", (name && name[0]) ? name : "RTL-SDR",
		(serial && serial[0]) ? " " : "", (serial && serial[0]) ? serial : "");
	sdr_form_device(out, "rtl", args, label, serial, keys, vals, 4);
}

void sdr_form_add_name(char names[][SDR_FORM_NAME_BYTES], int *count, const char *name)
{
	if (!name || !name[0] || *count >= SDR_FORM_NAMES)
		return;
	snprintf(names[*count], SDR_FORM_NAME_BYTES, "%s", name);
	(*count)++;
}

void sdr_form_add_rate(sdr_parameters_t *parameters, double min, double max)
{
	int i;

	if (parameters->rate_count >= SDR_FORM_RANGES) {
		for (i = 1; i < parameters->rate_count; i++) {
			parameters->rate_min[0] = fmin(parameters->rate_min[0], parameters->rate_min[i]);
			parameters->rate_max[0] = fmax(parameters->rate_max[0], parameters->rate_max[i]);
		}
		parameters->rate_count = 1;
		parameters->rates_joined = 1;
	}
	if (parameters->rates_joined) {
		parameters->rate_min[0] = fmin(parameters->rate_min[0], min);
		parameters->rate_max[0] = fmax(parameters->rate_max[0], max);
		return;
	}
	parameters->rate_min[parameters->rate_count] = min;
	parameters->rate_max[parameters->rate_count++] = max;
}

/* One direction: null if the device has none */
static void form_parameters(json_out_t *out, const char *key, const sdr_parameters_t *parameters)
{
	int i;

	if (!parameters->present) {
		json_number(out, key, NAN);
		return;
	}
	json_open(out, key, '{');
	if (parameters->gain_known) {
		json_number(out, "gain_min", parameters->gain_min);
		json_number(out, "gain_max", parameters->gain_max);
		if (parameters->gain_step > 0.0)
			json_number(out, "gain_step", parameters->gain_step);
	}
	json_open(out, "antennas", '[');
	for (i = 0; i < parameters->antenna_count; i++)
		json_string(out, NULL, parameters->antennas[i]);
	json_close(out, ']');
	json_open(out, "rates", '[');
	for (i = 0; i < parameters->rate_count; i++) {
		json_open(out, NULL, '[');
		json_number(out, NULL, parameters->rate_min[i]);
		json_number(out, NULL, parameters->rate_max[i]);
		json_close(out, ']');
	}
	json_close(out, ']');
	json_close(out, '}');
}

/* A lock as the control sockets tell it: "locked", "unlocked", or null when it is not told */
static void form_lock(json_out_t *out, const char *name, int locked)
{
	if (locked < 0)
		json_number(out, name, NAN);
	else
		json_string(out, name, locked ? "locked" : "unlocked");
}

void sdr_form_probe(json_out_t *out, const char *driver, const char *args, const sdr_probe_t *probe)
{
	int i;

	json_open(out, NULL, '{');
	json_open(out, "probe", '{');
	json_string(out, "driver", driver);
	json_string(out, "args", args);
	json_string(out, "duplex", sdr_duplex_name(probe->duplex));
	if (probe->time_stamps < 0)
		json_number(out, "time_stamps", NAN);
	else
		json_bool(out, "time_stamps", probe->time_stamps);
	form_parameters(out, "rx", &probe->rx);
	form_parameters(out, "tx", &probe->tx);
	json_open(out, "clock_sources", '[');
	for (i = 0; i < probe->clock_count; i++)
		json_string(out, NULL, probe->clocks[i]);
	json_close(out, ']');
	json_open(out, "clock", '{');
	json_string(out, "source", probe->clock);
	form_lock(out, "reference", probe->ref_locked);
	form_lock(out, "gps", probe->gps_locked);
	json_number(out, "temperature", probe->temperature);
	json_close(out, '}');
	json_close(out, '}');
	json_close(out, '}');
}
