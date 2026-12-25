
/* number type, includes presentation info */
enum number_type {
	TYPE_NOTAVAIL,
	TYPE_ANONYMOUS,
	TYPE_UNKNOWN,
	TYPE_SUBSCRIBER,
	TYPE_NATIONAL,
	TYPE_INTERNATIONAL,
};

void encode_l16(uint8_t *src_data, int src_len, uint8_t **dst_data, int *dst_len, void __attribute__((unused)) *arg);
void decode_l16(uint8_t *src_data, int src_len, uint8_t **dst_data, int *dst_len, void __attribute__((unused)) *arg);

int call_init(const char *name, int _send_patterns, int _release_on_disconnect, int use_socket, int argc, const char *argv[], int no_l16, const char *toneset);
void call_exit(void);
int call_handle(void);
void call_media_handle(void);

/* function pointer to delive MNCC messages to upper layer */
extern int (*mncc_up)(uint8_t *buf, int length);
/* MNCC messages from upper layer */
void mncc_down(uint8_t *buf, int length);
/* flush all calls in case of MNCC socket failure */
void mncc_flush(void);

/* received messages */
int call_up_setup(const char *callerid, const char *dialing, uint8_t network, const char *network_id);
void call_up_alerting(int callref);
void call_up_call_waiting(int callref);

/* Tones and announcements played by us: this many cycles, at most call_tone_timeout seconds (--tone-repeats,
 * --tone-timeout); tones sent by the network itself are waited for up to call_tone_timeout. */
extern int mobile_tones;
extern int call_cross;	/* calls between our own phones (-x) */
/* optional, from the radio system: when its phones can hear tones from the network (for -t list) */
const char *call_mobile_tone_note(void) __attribute__((weak));
extern int call_tone_repeats;
extern double call_tone_timeout;
double call_tone_seconds(int cycle_samples, int samplerate);
void call_up_early(int callref);
void call_up_answer(int callref, const char *connect_id);
void call_up_flash(int callref);
void call_up_hold(int callref, int held);
void call_up_release(int callref, int cause);
void call_up_dtmf(int callref, char digit);
void call_tone_recall(int callref, int on);

/* Reading the calls, and ending one (the control socket) */
enum call_info_state {
	CALL_INFO_SETUP,
	CALL_INFO_ALERTING,
	CALL_INFO_ACTIVE,
	CALL_INFO_DISCONNECT,	/* over, a tone or an announcement is still played */
};
typedef struct call_info {
	int		state;		/* CALL_INFO_* */
	int		from_phone;
	char		caller[33], called[33], codec[16];
	char		channel[16];	/* the radio channel the phone's audio came from last */
	int		held;		/* the phone has put the other side on hold */
	double		started_at, answered_at;	/* the moments of the setup and of the answer (NAN: none yet), s since 1970 */
	double		duration;		/* s since the answer, NAN: none yet */
} call_info_t;
typedef struct call_counters {
	int		now;
	unsigned long	from_phones, to_phones, answered;
	int		last_cause;	/* Q.850, 0: no call has ended */
} call_counters_t;
int call_get_callref(int index);	/* of all calls, from 0 on; 0: no more */
int call_get_info(int callref, call_info_t *info);	/* info may be NULL; 0 or -ENOENT */
void call_get_counters(call_counters_t *c);
/* The echo suppressor of a call. Its configuration, from the options at the setup of the call; a change is
 * taken at once, enabled as well. state NULL: it does not run now. 0 or -ENOENT, -ENOMEM */
struct echo_suppressor_config;
struct echo_suppressor_state;
int call_get_echo(int callref, struct echo_suppressor_config *config, const struct echo_suppressor_state **state);
int call_set_echo(int callref, const struct echo_suppressor_config *config);
int call_release(int callref, int cause);	/* towards the phone and the network; 0 or -ENOENT */

/* send messages */
int call_down_setup(int callref, const char *caller_id, enum number_type caller_type, const char *dialing);
void call_down_answer(int callref, struct timeval *tv_meter);
void call_down_disconnect(int callref, int cause);
void call_down_release(int callref, int cause);
void call_down_proceeding(int callref);  /* Network sent PROCEEDING - can assign channel now */

/* send and receive audio */
void call_up_audio(int callref, sample_t *samples, int count);
void call_down_audio(void *decoder, void *decoder_priv, int callref, uint16_t sequence, uint8_t marker, uint32_t timestamp, uint32_t ssrc, uint8_t *payload, int payload_len);

/* A network tells what comes from the other side of a call when it takes it out of the jitter buffer (8000 per second) */
void call_to_phone(int callref, const int16_t *spl, int num);
/* Who gets the audio of the calls, to_phone or from it, 8000 per second; NULL: nobody */
void call_set_audio_tap(void (*tap)(int callref, int to_phone, const int16_t *spl, int num));

/* echo suppressor (for analog telephony) - wrapper to hold opaque pointer */
typedef struct {
	void *suppressor_state;  /* Pointer to echo_suppressor_state_t (opaque) */
} echo_suppressor_wrapper_t;

echo_suppressor_wrapper_t *call_get_echo_suppressor_wrapper(int callref);
/* A network that gives the audio of its calls to the two functions below says so before its calls */
void call_echo_suppressor_used(void);
int call_echo_suppressor_is_used(void);
void call_echo_suppressor_tx(int callref, sample_t *samples, int count);
void call_echo_suppressor_rx(int callref, sample_t *samples, int count);

/* DTMF processing (per-call) */
void call_dtmf_rx(int callref, sample_t *samples, int count);
void call_dtmf_tx(int callref, sample_t *samples, int count);
void call_dtmf_queue(int callref, const char *digits);

/* clock to transmit to */
void call_clock(void); /* from main loop */
void call_down_clock(void); /* towards mobile implementation */

/* display call states */
void dump_info(void);
void dump_scheduler_hotkey(void);

