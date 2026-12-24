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

int main(void)
{
	tx = 1;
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

	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
