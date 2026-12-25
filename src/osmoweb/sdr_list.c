/* osmo-sdr-list: the SDR devices that are found, and the parameters of one device, as one line of JSON
 *
 * {"devices":[{"driver":"soapy","args":"driver=...,serial=...","label":"...","serial":"...","values":{...}}],
 *  "drivers":["uhd","soapy","rtl"]}
 * "driver" and "args" are what selects the device: --sdr-uhd, --sdr-soapy or --sdr-rx-rtl with
 * --sdr-device-args (--sdr-rx-device-args for rtl); "drivers" are those that were asked.
 * Each device also has "connection": "usb", "network", "local" (on the radio itself) or "" (not told).
 *
 * --probe: {"probe":{"driver":"soapy","args":"...","duplex":"rx","time_stamps":true,
 *  "rx":{"gain_min":0,"gain_max":76,"gain_step":1,"antennas":["RX2"],"rates":[[200000,56000000]]},
 *  "tx":null,"clock_sources":["internal"],
 *  "clock":{"source":"internal","reference":"locked","gps":null,"temperature":38.4}}}
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <math.h>
#include <unistd.h>
#ifdef HAVE_SOAPY
#include <SoapySDR/Device.h>
#include <SoapySDR/Types.h>
#endif
#ifdef HAVE_UHD
#include <uhd.h>
#endif
#ifdef HAVE_RTLSDR
#include <dlfcn.h>
#include <stdint.h>
#endif
#include "sdr_form.h"

#define RTL_STICKS_MAX	32
#define LOCK_WAIT_MS	3000	/* for a clock source that was just set */
#define LOCK_STEP_MS	100

static void print_help(const char *name)
{
	printf("Usage: %s [--driver <driver>] [--args <arguments>]\n", name);
	printf("       %s [--clock-source <name>] --probe <driver> <arguments>\n", name);
	printf("\nLists the SDR devices that the drivers find, as one line of JSON. It opens none:\n");
	printf("each driver is asked for its list. With --probe it opens one device for a moment\n");
	printf("and tells its parameters: directions, gain range, antennas, sample rates, clock\n");
	printf("sources, whether its clock is locked.\n\n");
	printf(" -h --help\n");
	printf("        This help\n");
	printf("    --driver uhd | soapy | rtl\n");
	printf("        Only the devices of this driver (default = all that are built in)\n");
	printf("    --args <arguments>\n");
	printf("        Only the devices that match, as the driver takes them, for example\n");
	printf("        driver=rtlsdr with SoapySDR or serial=<serial> with UHD (default = all)\n");
	printf("    --clock-source <name>\n");
	printf("        Before --probe: set this clock source and wait up to 3 s for its lock\n");
	printf("        (default = the one that the device starts with)\n");
	printf("    --probe <driver> <arguments>\n");
	printf("        The parameters of the device that these arguments select, as --sdr-device-args\n");
	printf("        takes them. The device must be free: no program may use it meanwhile.\n");
}

#ifdef HAVE_SOAPY
/* The devices SoapySDR finds for these arguments, each as an object */
static void list_soapy(json_out_t *out, const char *args)
{
	SoapySDRKwargs filter = SoapySDRKwargs_fromString(args), *found;
	const char *label, *serial;
	size_t count = 0, i, k;
	char *text;

	found = SoapySDRDevice_enumerate(&filter, &count);
	for (i = 0; found && i < count; i++) {
		text = SoapySDRKwargs_toString(&found[i]);
		label = serial = NULL;
		for (k = 0; k < found[i].size; k++) {
			if (!strcmp(found[i].keys[k], "label"))
				label = found[i].vals[k];
			if (!strcmp(found[i].keys[k], "serial"))
				serial = found[i].vals[k];
		}
		sdr_form_device(out, "soapy", text ? text : "", label, serial,
			(const char **)found[i].keys, (const char **)found[i].vals, (int)found[i].size);
		free(text);
	}
	if (found)
		SoapySDRKwargsList_clear(found, count);
	SoapySDRKwargs_clear(&filter);
}

/* The parameters of one direction of a SoapySDR device */
static void probe_soapy_side(SoapySDRDevice *dev, int direction, sdr_parameters_t *parameters)
{
	SoapySDRRange gain, *rates;
	size_t count = 0, i;
	char **names;

	if (SoapySDRDevice_getNumChannels(dev, direction) < 1)
		return;
	parameters->present = 1;
	gain = SoapySDRDevice_getGainRange(dev, direction, 0);
	parameters->gain_known = gain.maximum > gain.minimum;
	parameters->gain_min = gain.minimum;
	parameters->gain_max = gain.maximum;
	parameters->gain_step = gain.step;
	names = SoapySDRDevice_listAntennas(dev, direction, 0, &count);
	for (i = 0; names && i < count; i++)
		sdr_form_add_name(parameters->antennas, &parameters->antenna_count, names[i]);
	if (names)
		SoapySDRStrings_clear(&names, count);
	count = 0;
	rates = SoapySDRDevice_getSampleRateRange(dev, direction, 0, &count);
	for (i = 0; rates && i < count; i++)
		sdr_form_add_rate(parameters, rates[i].minimum, rates[i].maximum);
	free(rates);
}

/* A lock sensor of a SoapySDR device: 1 locked, 0 not, -1 it has none */
static int soapy_lock(SoapySDRDevice *dev, const char *sensor)
{
	size_t count = 0, i;
	char **names = SoapySDRDevice_listSensors(dev, &count), *value;
	int locked = -1;

	for (i = 0; names && i < count; i++) {
		if (strcmp(names[i], sensor))
			continue;
		value = SoapySDRDevice_readSensor(dev, sensor);
		if (value && *value)
			locked = !strcasecmp(value, "true") || !strcasecmp(value, "locked") || !strcmp(value, "1");
		free(value);
	}
	if (names)
		SoapySDRStrings_clear(&names, count);
	return locked;
}

/* Sets the clock source if one is given, and reads the one in use and its locks. 0, or -1 with a message */
static int probe_soapy_clock(SoapySDRDevice *dev, const char *source, sdr_probe_t *probe)
{
	char *name;
	int waited;

	if (*source && SoapySDRDevice_setClockSource(dev, source) != 0) {
		fprintf(stderr, "SoapySDR refuses the clock source '%s': %s\n", source, SoapySDRDevice_lastError());
		return -1;
	}
	name = SoapySDRDevice_getClockSource(dev);
	snprintf(probe->clock, sizeof(probe->clock), "%s", name ? name : "");
	free(name);
	probe->ref_locked = soapy_lock(dev, "ref_locked");
	for (waited = 0; *source && probe->ref_locked == 0 && waited < LOCK_WAIT_MS; waited += LOCK_STEP_MS) {
		usleep(LOCK_STEP_MS * 1000);
		probe->ref_locked = soapy_lock(dev, "ref_locked");
	}
	probe->gps_locked = soapy_lock(dev, "gps_locked");
	return 0;
}

/* 0, or -1 with a message if the device cannot be opened */
static int probe_soapy(const char *args, const char *source, sdr_probe_t *probe)
{
	SoapySDRKwargs kwargs = SoapySDRKwargs_fromString(args);
	SoapySDRDevice *dev = SoapySDRDevice_make(&kwargs);
	size_t count = 0, i;
	char **names, *name;
	int rc;

	SoapySDRKwargs_clear(&kwargs);
	if (!dev) {
		fprintf(stderr, "SoapySDR cannot open '%s': %s\n", args, SoapySDRDevice_lastError());
		return -1;
	}
	probe_soapy_side(dev, SOAPY_SDR_RX, &probe->rx);
	probe_soapy_side(dev, SOAPY_SDR_TX, &probe->tx);
	probe->duplex = sdr_duplex(probe->rx.present, probe->tx.present, SoapySDRDevice_getFullDuplex(dev, SOAPY_SDR_RX, 0));
	probe->time_stamps = SoapySDRDevice_hasHardwareTime(dev, "");
	name = SoapySDRDevice_getDriverKey(dev);
	/* some builds of its driver give time stamps with the argument timestamp_every, which the stream
	 * takes: a no before the stream is set up is not final */
	if (!probe->time_stamps && name && !strcasecmp(name, "PlutoSDR"))
		probe->time_stamps = -1;
	free(name);
	names = SoapySDRDevice_listClockSources(dev, &count);
	for (i = 0; names && i < count; i++)
		sdr_form_add_name(probe->clocks, &probe->clock_count, names[i]);
	if (names)
		SoapySDRStrings_clear(&names, count);
	rc = probe_soapy_clock(dev, source, probe);
	SoapySDRDevice_unmake(dev);
	return rc;
}
#endif

#ifdef HAVE_UHD
/* The devices UHD finds for these arguments, each as an object */
static void list_uhd(json_out_t *out, const char *args)
{
	uhd_string_vector_handle found = NULL;
	char address[512];
	size_t count = 0, i;

	if (uhd_string_vector_make(&found) != UHD_ERROR_NONE)
		return;
	if (uhd_usrp_find(args, &found) == UHD_ERROR_NONE)
		uhd_string_vector_size(found, &count);
	for (i = 0; i < count; i++) {
		if (uhd_string_vector_at(found, i, address, sizeof(address)) == UHD_ERROR_NONE)
			sdr_form_uhd(out, address);
	}
	uhd_string_vector_free(&found);
}

/* The names of a list of UHD into a list of names */
static void take_uhd_names(uhd_string_vector_handle list, char names[][SDR_FORM_NAME_BYTES], int *count)
{
	char name[SDR_FORM_NAME_BYTES];
	size_t n = 0, i;

	uhd_string_vector_size(list, &n);
	for (i = 0; i < n; i++) {
		if (uhd_string_vector_at(list, i, name, sizeof(name)) == UHD_ERROR_NONE)
			sdr_form_add_name(names, count, name);
	}
}

/* The parameters of one direction of a UHD device */
static void probe_uhd_side(uhd_usrp_handle usrp, int tx, sdr_parameters_t *parameters)
{
	uhd_meta_range_handle range = NULL;
	uhd_string_vector_handle names = NULL;
	uhd_range_t part;
	size_t channels = 0, parts = 0, i;

	if ((tx ? uhd_usrp_get_tx_num_channels(usrp, &channels) : uhd_usrp_get_rx_num_channels(usrp, &channels)) != UHD_ERROR_NONE || channels < 1)
		return;
	parameters->present = 1;
	if (uhd_meta_range_make(&range) != UHD_ERROR_NONE || uhd_string_vector_make(&names) != UHD_ERROR_NONE) {
		if (range)
			uhd_meta_range_free(&range);
		return;
	}
	if ((tx ? uhd_usrp_get_tx_gain_range(usrp, "", 0, range) : uhd_usrp_get_rx_gain_range(usrp, "", 0, range)) == UHD_ERROR_NONE
	 && uhd_meta_range_start(range, &parameters->gain_min) == UHD_ERROR_NONE
	 && uhd_meta_range_stop(range, &parameters->gain_max) == UHD_ERROR_NONE) {
		parameters->gain_known = parameters->gain_max > parameters->gain_min;
		uhd_meta_range_step(range, &parameters->gain_step);
	}
	if ((tx ? uhd_usrp_get_tx_antennas(usrp, 0, &names) : uhd_usrp_get_rx_antennas(usrp, 0, &names)) == UHD_ERROR_NONE)
		take_uhd_names(names, parameters->antennas, &parameters->antenna_count);
	if ((tx ? uhd_usrp_get_tx_rates(usrp, 0, range) : uhd_usrp_get_rx_rates(usrp, 0, range)) == UHD_ERROR_NONE)
		uhd_meta_range_size(range, &parts);
	for (i = 0; i < parts; i++) {
		if (uhd_meta_range_at(range, i, &part) == UHD_ERROR_NONE)
			sdr_form_add_rate(parameters, part.start, part.stop);
	}
	uhd_string_vector_free(&names);
	uhd_meta_range_free(&range);
}

/* A sensor of the UHD device, its mainboard's or with rx that of the first receiver: for a lock
 * 1 or 0, with value the number goes there and 0 is returned. -1: it has none */
static int uhd_sensor(uhd_usrp_handle usrp, int rx, const char *name, double *value)
{
	uhd_string_vector_handle names = NULL;
	uhd_sensor_value_handle sensor = NULL;
	char has[64];
	size_t count = 0, i;
	bool locked;
	int rc = -1;

	if (uhd_string_vector_make(&names) != UHD_ERROR_NONE)
		return -1;
	if ((rx ? uhd_usrp_get_rx_sensor_names(usrp, 0, &names) : uhd_usrp_get_mboard_sensor_names(usrp, 0, &names)) == UHD_ERROR_NONE)
		uhd_string_vector_size(names, &count);
	for (i = 0; i < count; i++) {
		if (uhd_string_vector_at(names, i, has, sizeof(has)) == UHD_ERROR_NONE && !strcmp(has, name))
			break;
	}
	uhd_string_vector_free(&names);
	if (i >= count || uhd_sensor_value_make(&sensor) != UHD_ERROR_NONE)
		return -1;
	if ((rx ? uhd_usrp_get_rx_sensor(usrp, name, 0, &sensor) : uhd_usrp_get_mboard_sensor(usrp, name, 0, &sensor)) == UHD_ERROR_NONE) {
		if (value)
			rc = (uhd_sensor_value_to_realnum(sensor, value) == UHD_ERROR_NONE) ? 0 : -1;
		else if (uhd_sensor_value_to_bool(sensor, &locked) == UHD_ERROR_NONE)
			rc = locked;
	}
	uhd_sensor_value_free(&sensor);
	return rc;
}

/* Sets the clock source if one is given, and reads the one in use, its locks and the temperature.
 * 0, or -1 with a message */
static int probe_uhd_clock(uhd_usrp_handle usrp, const char *source, sdr_probe_t *probe)
{
	int waited;

	if (*source && uhd_usrp_set_clock_source(usrp, source, 0) != UHD_ERROR_NONE) {
		fprintf(stderr, "UHD refuses the clock source '%s'\n", source);
		return -1;
	}
	if (uhd_usrp_get_clock_source(usrp, 0, probe->clock, sizeof(probe->clock)) != UHD_ERROR_NONE)
		probe->clock[0] = '\0';
	probe->ref_locked = uhd_sensor(usrp, 0, "ref_locked", NULL);
	for (waited = 0; *source && probe->ref_locked == 0 && waited < LOCK_WAIT_MS; waited += LOCK_STEP_MS) {
		usleep(LOCK_STEP_MS * 1000);
		probe->ref_locked = uhd_sensor(usrp, 0, "ref_locked", NULL);
	}
	probe->gps_locked = uhd_sensor(usrp, 0, "gps_locked", NULL);
	if (uhd_sensor(usrp, 1, "temp", &probe->temperature) < 0)
		probe->temperature = NAN;
	return 0;
}

/* 0, or -1 with a message if the device cannot be opened */
static int probe_uhd(const char *args, const char *source, sdr_probe_t *probe)
{
	uhd_usrp_handle usrp = NULL;
	uhd_string_vector_handle names = NULL;
	int rc;

	if (uhd_usrp_make(&usrp, args) != UHD_ERROR_NONE || !usrp) {
		fprintf(stderr, "UHD cannot open '%s'\n", args);
		return -1;
	}
	probe_uhd_side(usrp, 0, &probe->rx);
	probe_uhd_side(usrp, 1, &probe->tx);
	/* UHD does not tell whether a daughterboard does both directions at the same time */
	probe->duplex = sdr_duplex(probe->rx.present, probe->tx.present, 1);
	probe->time_stamps = 1;
	if (uhd_string_vector_make(&names) == UHD_ERROR_NONE) {
		if (uhd_usrp_get_clock_sources(usrp, 0, &names) == UHD_ERROR_NONE)
			take_uhd_names(names, probe->clocks, &probe->clock_count);
		uhd_string_vector_free(&names);
	}
	rc = probe_uhd_clock(usrp, source, probe);
	uhd_usrp_free(&usrp);
	return rc;
}
#endif

#ifdef HAVE_RTLSDR
/* The calls of librtlsdr that are used here; the library is loaded when it is asked */
typedef struct rtl_calls {
	uint32_t	(*get_device_count)(void);
	const char	*(*get_device_name)(uint32_t index);
	int		(*get_device_usb_strings)(uint32_t index, char *manufacturer, char *product, char *serial);
	int		(*get_index_by_serial)(const char *serial);
	int		(*open)(void **dev, uint32_t index);
	int		(*close)(void *dev);
	int		(*get_tuner_gains)(void *dev, int *gains);
} rtl_calls_t;

/* 0, or -1 if the library or one of the calls is missing */
static int rtl_load(rtl_calls_t *rtl)
{
	void *lib = dlopen("librtlsdr.so.0", RTLD_NOW);

	if (!lib)
		return -1;
	*(void **)&rtl->get_device_count = dlsym(lib, "rtlsdr_get_device_count");
	*(void **)&rtl->get_device_name = dlsym(lib, "rtlsdr_get_device_name");
	*(void **)&rtl->get_device_usb_strings = dlsym(lib, "rtlsdr_get_device_usb_strings");
	*(void **)&rtl->get_index_by_serial = dlsym(lib, "rtlsdr_get_index_by_serial");
	*(void **)&rtl->open = dlsym(lib, "rtlsdr_open");
	*(void **)&rtl->close = dlsym(lib, "rtlsdr_close");
	*(void **)&rtl->get_tuner_gains = dlsym(lib, "rtlsdr_get_tuner_gains");
	if (!rtl->get_device_count || !rtl->get_device_name || !rtl->get_device_usb_strings || !rtl->get_index_by_serial
	 || !rtl->open || !rtl->close || !rtl->get_tuner_gains)
		return -1;
	return 0;
}

/* The RTL-SDR sticks, each as an object. The library reads the names from USB, it sets up no stick. */
static void list_rtl(json_out_t *out)
{
	static char manufacturer[RTL_STICKS_MAX][256], product[RTL_STICKS_MAX][256], serial[RTL_STICKS_MAX][256];
	rtl_calls_t rtl;
	uint32_t count, i, k;
	int unique;

	if (rtl_load(&rtl) < 0)
		return;
	count = rtl.get_device_count();
	if (count > RTL_STICKS_MAX)
		count = RTL_STICKS_MAX;
	for (i = 0; i < count; i++) {
		if (rtl.get_device_usb_strings(i, manufacturer[i], product[i], serial[i]) != 0)
			manufacturer[i][0] = product[i][0] = serial[i][0] = '\0';
	}
	for (i = 0; i < count; i++) {
		unique = 1;
		for (k = 0; k < count; k++)
			unique &= (k == i) || strcmp(serial[i], serial[k]) != 0;
		sdr_form_rtl(out, (int)i, rtl.get_device_name(i), manufacturer[i], product[i], serial[i], unique);
	}
}

/* 0, or -1 with a message if the stick cannot be opened */
static int probe_rtl(const char *args, sdr_probe_t *probe)
{
	/* sample rates (S/s) at which 28.8 MHz x 2^22 / rate is a multiple of 4 */
	static const double rates[] = { 960000, 1024000, 1152000, 1200000, 1440000, 1536000, 1600000, 1800000, 1920000,
		2048000, 2304000, 2400000, 2560000, 2880000, 3200000 };
	rtl_calls_t rtl;
	const char *p;
	char serial[256];
	int index = 0, gains[64], n;
	size_t len, i;
	void *dev;

	if (rtl_load(&rtl) < 0) {
		fprintf(stderr, "librtlsdr.so.0 cannot be loaded\n");
		return -1;
	}
	if ((p = strstr(args, "serial="))) {
		len = strcspn(p + 7, ",");
		if (len >= sizeof(serial))
			len = sizeof(serial) - 1;
		memcpy(serial, p + 7, len);
		serial[len] = '\0';
		index = rtl.get_index_by_serial(serial);
	} else if ((p = strstr(args, "index="))) {
		index = atoi(p + 6);
	}
	if (index < 0 || rtl.open(&dev, (uint32_t)index) != 0) {
		fprintf(stderr, "RTL-SDR cannot open '%s'\n", args);
		return -1;
	}
	probe->rx.present = 1;
	probe->duplex = SDR_DUPLEX_RX;
	n = rtl.get_tuner_gains(dev, NULL);
	if (n > 0 && n <= 64 && rtl.get_tuner_gains(dev, gains) == n) {
		probe->rx.gain_known = 1;
		probe->rx.gain_min = gains[0] / 10.0;		/* the library counts tenths of a dB */
		probe->rx.gain_max = gains[n - 1] / 10.0;
	}
	for (i = 0; i < sizeof(rates) / sizeof(rates[0]); i++)
		sdr_form_add_rate(&probe->rx, rates[i], rates[i]);
	rtl.close(dev);
	return 0;
}
#endif

/* The parameters of one device as a line of JSON. Exit code: 0, 1: it cannot be opened, 2: no such driver */
static int probe(const char *driver, const char *args, const char *source)
{
	static sdr_probe_t result;
	json_out_t out = { 0 };
	int rc = -2;

	(void)source;
	result.ref_locked = result.gps_locked = -1;
	result.temperature = NAN;
#ifdef HAVE_SOAPY
	if (!strcmp(driver, "soapy"))
		rc = probe_soapy(args, source, &result);
#endif
#ifdef HAVE_UHD
	if (!strcmp(driver, "uhd"))
		rc = probe_uhd(args, source, &result);
#endif
#ifdef HAVE_RTLSDR
	if (!strcmp(driver, "rtl"))
		rc = probe_rtl(args, &result);
#endif
	if (rc == -2) {
		fprintf(stderr, "Driver '%s' is not built in; drivers: uhd, soapy, rtl.\n", driver);
		return 2;
	}
	if (rc < 0)
		return 1;
	sdr_form_probe(&out, driver, args, &result);
	if (out.nomem)
		return 1;
	printf("%s\n", out.text);
	json_free(&out);
	return 0;
}

/* 1 if this driver is asked for */
static int wanted(const char *only, const char *driver)
{
	return !only || !strcmp(only, driver);
}

int main(int argc, char *argv[])
{
	const char *args = "", *only = NULL, *source = "";
	json_out_t out = { 0 };
	int i;

	for (i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "--args") && i + 1 < argc) {
			args = argv[++i];
		} else if (!strcmp(argv[i], "--driver") && i + 1 < argc) {
			only = argv[++i];
		} else if (!strcmp(argv[i], "--clock-source") && i + 1 < argc) {
			source = argv[++i];
		} else if (!strcmp(argv[i], "--probe") && i + 2 < argc) {
			return probe(argv[i + 1], argv[i + 2], source);
		} else {
			print_help(argv[0]);
			return (!strcmp(argv[i], "-h") || !strcmp(argv[i], "--help")) ? 0 : 2;
		}
	}
	(void)args;
	(void)only;
	json_open(&out, NULL, '{');
	json_open(&out, "devices", '[');
#ifdef HAVE_UHD
	if (wanted(only, "uhd"))
		list_uhd(&out, args);
#endif
#ifdef HAVE_SOAPY
	if (wanted(only, "soapy"))
		list_soapy(&out, args);
#endif
#ifdef HAVE_RTLSDR
	if (wanted(only, "rtl"))
		list_rtl(&out);
#endif
	json_close(&out, ']');
	json_open(&out, "drivers", '[');
#ifdef HAVE_UHD
	if (wanted(only, "uhd"))
		json_string(&out, NULL, "uhd");
#endif
#ifdef HAVE_SOAPY
	if (wanted(only, "soapy"))
		json_string(&out, NULL, "soapy");
#endif
#ifdef HAVE_RTLSDR
	if (wanted(only, "rtl"))
		json_string(&out, NULL, "rtl");
#endif
	json_close(&out, ']');
	json_close(&out, '}');
	if (out.nomem)
		return 1;
	printf("%s\n", out.text);
	json_free(&out);
	return 0;
}
