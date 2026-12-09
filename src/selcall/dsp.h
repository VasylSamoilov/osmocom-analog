
int dsp_init_sender(selcall_t *selcall, int samplerate, double max_deviation, double signal_deviation);
void dsp_cleanup_sender(selcall_t *selcall);
int dsp_setup(selcall_t *selcall, const char *callsign, enum selcall_funktion funktion, double f1, double f2);
int dsp_setup_tones(selcall_t *selcall, const char *code);
int dsp_setup_twotone(selcall_t *selcall, const char *code);
int dsp_setup_dtmf(selcall_t *selcall, const char *code);
int dsp_append_ani(selcall_t *selcall);
int dsp_setup_ani(selcall_t *selcall);

