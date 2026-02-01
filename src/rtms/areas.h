/* The areas of the network, each with its name and its booking-in code: the first digit is the paging
 * channel (1 to 4: A to D), the second one the interval code (1 to 3: I to III) */
void area_list(void);
uint8_t area_by_name(const char *name);
int area_info(uint8_t area, uint8_t *booking_in_p, const char **name_p);
uint8_t booking_in_by_name(const char *name);
int booking_in_info(uint8_t booking_in, uint8_t *area_p, const char **name_p);
