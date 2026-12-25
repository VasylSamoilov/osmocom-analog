/* osmo-sdr-list: the SDR devices that are found, as one line of JSON
 *
 * {"devices":[{"driver":"soapy","args":"driver=...,serial=...","label":"...","values":{...}}],
 *  "drivers":["soapy"]}
 * "args" is what --sdr-device-args takes to select the device; "drivers" are those that were asked.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef HAVE_SOAPY
#include <SoapySDR/Device.h>
#include <SoapySDR/Types.h>
#endif
#include "../libcontrol/json.h"

static void print_help(const char *name)
{
	printf("Usage: %s [--args <arguments>]\n", name);
	printf("\nLists the SDR devices that SoapySDR finds, as one line of JSON. It opens none.\n\n");
	printf(" -h --help\n");
	printf("        This help\n");
	printf("    --args <arguments>\n");
	printf("        Only the devices that match, as --sdr-device-args takes them, for\n");
	printf("        example driver=rtlsdr (default = all drivers)\n");
}

#ifdef HAVE_SOAPY
/* The devices SoapySDR finds for these arguments, each as an object */
static void list_soapy(json_out_t *out, const char *args)
{
	SoapySDRKwargs filter = SoapySDRKwargs_fromString(args), *found;
	size_t count = 0, i, k;
	const char *label;
	char *text;

	found = SoapySDRDevice_enumerate(&filter, &count);
	for (i = 0; found && i < count; i++) {
		text = SoapySDRKwargs_toString(&found[i]);
		label = NULL;
		json_open(out, NULL, '{');
		json_string(out, "driver", "soapy");
		json_string(out, "args", text ? text : "");
		json_open(out, "values", '{');
		for (k = 0; k < found[i].size; k++) {
			json_string(out, found[i].keys[k], found[i].vals[k]);
			if (!strcmp(found[i].keys[k], "label"))
				label = found[i].vals[k];
		}
		json_close(out, '}');
		json_string(out, "label", label ? label : (text ? text : ""));
		json_close(out, '}');
		free(text);
	}
	if (found)
		SoapySDRKwargsList_clear(found, count);
	SoapySDRKwargs_clear(&filter);
}
#endif

int main(int argc, char *argv[])
{
	const char *args = "";
	json_out_t out = { 0 };
	int i;

	for (i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "--args") && i + 1 < argc) {
			args = argv[++i];
		} else {
			print_help(argv[0]);
			return (!strcmp(argv[i], "-h") || !strcmp(argv[i], "--help")) ? 0 : 2;
		}
	}
	json_open(&out, NULL, '{');
	json_open(&out, "devices", '[');
#ifdef HAVE_SOAPY
	list_soapy(&out, args);
#else
	(void)args;
#endif
	json_close(&out, ']');
	json_open(&out, "drivers", '[');
#ifdef HAVE_SOAPY
	json_string(&out, NULL, "soapy");
#endif
	json_close(&out, ']');
	json_close(&out, '}');
	if (out.nomem)
		return 1;
	printf("%s\n", out.text);
	json_free(&out);
	return 0;
}
