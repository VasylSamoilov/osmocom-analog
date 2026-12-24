/* FLEX messages from the FIFO: the values of the option speed= */

#define main flexpager_main
int flexpager_main(int argc, char *argv[]);
#include "../flex/main.c"
#undef main

static int fails;
static flex_t flex;

static void check(const char *options, int expected_speed, int expected_modulation)
{
	char text[256];
	flex_msg_t *msg;
	int ok;

	flex.msg_list = flex.msg_list_tail = NULL;
	snprintf(text, sizeof(text), "1234567,alpha,%s,Hello", options);
	fifo_process_line(text, strlen(text));
	msg = flex.msg_list;
	if (expected_speed)
		ok = msg && msg->speed == expected_speed && msg->modulation_type == expected_modulation;
	else
		ok = !msg;
	if (!ok)
		fails++;
	if (msg)
		printf("%s  '%s': %d, %s\n", ok ? "ok  " : "FAIL", options, msg->speed, flex_mod_name(msg->modulation_type));
	else
		printf("%s  '%s': refused\n", ok ? "ok  " : "FAIL", options);

	/* the same for a group call */
	flex.msg_list = flex.msg_list_tail = NULL;
	snprintf(text, sizeof(text), "tempgroup:1234567 1234569,alpha,%s,Hello", options);
	fifo_process_line(text, strlen(text));
	ok = expected_speed ? flex.msg_list != NULL : flex.msg_list == NULL;
	if (!ok)
		fails++;
	printf("%s  '%s' group call: %s\n", ok ? "ok  " : "FAIL", options, flex.msg_list ? "queued" : "refused");
}

/* A system message has the polarity of the channel, and is counted there: else it is never selected */
static void check_sysmsg(double polarity)
{
	const char *text = "sysmsg,alpha,lsb=home,Hello";
	int pol = (polarity < 0.0) ? FLEX_POL_INVERTED : FLEX_POL_NORMAL, ok;

	flex.msg_list = flex.msg_list_tail = NULL;
	flex.tx_pol[0].msg_count = flex.tx_pol[1].msg_count = 0;
	flex.default_polarity = polarity;
	fifo_process_line(text, strlen(text));
	ok = flex.msg_list && flex.msg_list->polarity == polarity && flex.tx_pol[pol].msg_count == 1 && flex.tx_pol[!pol].msg_count == 0;
	if (!ok)
		fails++;
	printf("%s  system message, polarity %.0f\n", ok ? "ok  " : "FAIL", polarity);
}

/* A group call: how many messages it queues, and their phase */
static void check_group(const char *members, const char *type, const char *message_text, int expected, int phase)
{
	char text[256];
	flex_msg_t *msg;
	int count = 0, ok = 1;

	flex.msg_list = flex.msg_list_tail = NULL;
	snprintf(text, sizeof(text), "tempgroup:%s,%s,speed=6400,%s", members, type, message_text);
	fifo_process_line(text, strlen(text));
	for (msg = flex.msg_list; msg; msg = msg->next) {
		count++;
		ok &= msg->phase == phase;
	}
	ok &= count == expected;
	if (!ok)
		fails++;
	printf("%s  group '%s' %s '%s': %d messages\n", ok ? "ok  " : "FAIL", members, type, message_text, count);
}

int main(void)
{
	tx = flex.tx = 1;
	flex_charset = &pager_charset_flex_generic_generic_ascii;
	flex.sender.kanal = "1";
	flex.fixed_speed = -1;
	flex.state = FLEX_STATE_MESSAGE;
	sender_head = &flex.sender;

	check("", 1600, FLEX_MOD_2FSK);
	check("speed=1600", 1600, FLEX_MOD_2FSK);
	check("speed=3200", 3200, FLEX_MOD_2FSK);
	check("speed=3200-4fsk", 3200, FLEX_MOD_4FSK);
	check("priority=1 speed=6400", 6400, FLEX_MOD_4FSK);
	check("speed=2400", 0, 0);
	check("speed=fast", 0, 0);
	check("speed=", 0, 0);
	check("speed=1600x", 0, 0);

	check_group("1234567 1234569", "alpha", "x", 3, -1);
	check_group("U1234567 1234569", "alpha", "x", 3, 0);
	check_group("1234567 1234569", "hex", "xyz", 0, 0);
	check_sysmsg(1.0);
	check_sysmsg(-1.0);
	/* only short and long addresses can be tone-only */
	flex.msg_list = flex.msg_list_tail = NULL;
	fifo_process_line("sysmsg,tone,,", 13);
	fails += !!flex.msg_list;
	printf("%s  a tone system message is refused\n", flex.msg_list ? "FAIL" : "ok  ");
	/* the transmitter is locked to one speed */
	flex.fixed_speed = 6400;
	flex.fixed_mod_type = FLEX_MOD_4FSK;
	check_sysmsg(1.0);
	fails += !(flex.msg_list && flex.msg_list->speed == 6400 && flex.msg_list->modulation_type == FLEX_MOD_4FSK);
	printf("%s  at the speed of the transmitter\n", (flex.msg_list && flex.msg_list->speed == 6400) ? "ok  " : "FAIL");

	/* a group call at another speed or polarity than the locked one */
	check_group("1234567 1234569", "alpha", "x", 3, -1);
	flex.fixed_polarity = -1.0;
	check_group("1234567 1234569", "alpha", "x", 0, -1);
	flex.fixed_polarity = 0.0;
	flex.fixed_speed = 3200;
	check_group("1234567 1234569", "alpha", "x", 0, -1);

	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
