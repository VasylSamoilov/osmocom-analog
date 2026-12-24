/* C-Netz SIM: the CHK-PIN and SET-PIN commands with valid and invalid lengths */

#include "../sim/sim.c"

static uint8_t eeprom[2048];

uint8_t eeprom_read(enum eeprom_locations loc)
{
	return eeprom[loc];
}

void eeprom_write(enum eeprom_locations loc, uint8_t value)
{
	eeprom[loc] = value;
}

uint8_t *eeprom_memory(void)
{
	return eeprom;
}

size_t eeprom_length(void)
{
	return sizeof(eeprom);
}

static int fails;

static void start(sim_sim_t *sim)
{
	sim_init_eeprom();
	memcpy(eeprom + EEPROM_PIN_DATA, "1235", 4);
	sim_reset(sim, 0);
}

/* Send one command, compare the error bits of the response and the PIN then stored */
static void check(const char *what, sim_sim_t *sim, uint8_t ins, const char *data, int length, uint8_t ccrc, const char *pin)
{
	uint8_t block[64] = { 0, CLA_EXEC, ins, length };
	int ok;

	memcpy(block + 4, data, length);
	rx_pdu(sim, block, length + 4);
	ok = (sim->block_tx_data[1] & (CCRC_PIN_NOK | CCRC_ERROR)) == ccrc && sim->pin_len == strlen(pin)
	  && !memcmp(eeprom + EEPROM_PIN_DATA, pin, strlen(pin));
	if (!ok)
		fails++;
	printf("%s  %s: response 0x%02x, PIN %.*s\n", ok ? "ok  " : "FAIL", what,
		sim->block_tx_data[1], sim->pin_len, eeprom + EEPROM_PIN_DATA);
}

int main(void)
{
	sim_sim_t sim;
	char data[51];

	loglevel = LOGL_ERROR;

	start(&sim);
	check("right old PIN", &sim, SET_PIN, "\0041235" "4321", 9, 0, "4321");
	start(&sim);
	check("right old PIN, new one longer", &sim, SET_PIN, "\0041235" "87654321", 13, 0, "87654321");
	start(&sim);
	check("wrong old PIN", &sim, SET_PIN, "\0047777" "4321", 9, CCRC_PIN_NOK, "1235");
	start(&sim);
	check("new PIN too short", &sim, SET_PIN, "\0041235" "432", 8, CCRC_ERROR, "1235");
	start(&sim);
	check("old PIN longer than the message", &sim, SET_PIN, "\3741234", 5, CCRC_ERROR, "1235");

	start(&sim);
	check("unlocked with the PIN", &sim, CHK_PIN, "1235", 4, 0, "1235");
	check("wrong old PIN on the unlocked card", &sim, SET_PIN, "\0047777" "4321", 9, CCRC_PIN_NOK, "1235");
	if (sim.pin_try != MAX_PIN_TRY - 1 || sim.pin_required) {
		printf("FAIL  one try less, still unlocked\n");
		fails++;
	}
	check("right old PIN on the unlocked card", &sim, SET_PIN, "\0041235" "4321", 9, 0, "4321");
	sim_init_eeprom();
	sim_reset(&sim, 0);
	check("card without a PIN", &sim, SET_PIN, "\0047777" "4321", 9, 0, "4321");

	memset(data, '1', sizeof(data));
	data[0] = 41;
	start(&sim);
	check("programming mode", &sim, CHK_PIN, "8881", 4, CCRC_PIN_NOK, "1235");
	check("old PIN of 41 digits", &sim, SET_PIN, data, 50, CCRC_ERROR, "1235");

	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
