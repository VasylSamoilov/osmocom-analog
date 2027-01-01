AM_CPPFLAGS = -Wall -Wextra -Wmissing-prototypes -g $(all_includes)

# Sources of other directories are compiled for each test by itself: with flags of its own a test
# has its own object files, otherwise it would write those of the program.
test_dcf77_weather_CPPFLAGS = $(AM_CPPFLAGS)
test_msg_fifo_CPPFLAGS = $(AM_CPPFLAGS)
test_fuvst_short_CPPFLAGS = $(AM_CPPFLAGS)
test_golay_batch_CPPFLAGS = $(AM_CPPFLAGS)
test_golay_page_CPPFLAGS = $(AM_CPPFLAGS)
test_pocsag_nomem_CPPFLAGS = $(AM_CPPFLAGS)
test_pocsag_repeat_CPPFLAGS = $(AM_CPPFLAGS)
test_pocsag_capcode_CPPFLAGS = $(AM_CPPFLAGS)
test_pocsag_page_CPPFLAGS = $(AM_CPPFLAGS)
test_pocsag_end_CPPFLAGS = $(AM_CPPFLAGS)
test_flex_speed_CPPFLAGS = $(AM_CPPFLAGS)
test_flex_repeat_CPPFLAGS = $(AM_CPPFLAGS)
test_flex_page_CPPFLAGS = $(AM_CPPFLAGS)
test_fir_window_CPPFLAGS = $(AM_CPPFLAGS)
test_gmsk_CPPFLAGS = $(AM_CPPFLAGS)
test_clock_drift_CPPFLAGS = $(AM_CPPFLAGS)
test_clock_ntp_CPPFLAGS = $(AM_CPPFLAGS)
test_nmt_area_CPPFLAGS = $(AM_CPPFLAGS)
test_nmt_cw_CPPFLAGS = $(AM_CPPFLAGS)
test_nmt_sms_CPPFLAGS = $(AM_CPPFLAGS)
test_subscribers_CPPFLAGS = $(AM_CPPFLAGS)
test_phone_CPPFLAGS = $(AM_CPPFLAGS)
test_sound_voice_CPPFLAGS = $(AM_CPPFLAGS)
test_img_load_CPPFLAGS = $(AM_CPPFLAGS)
test_selcall_tone_CPPFLAGS = $(AM_CPPFLAGS)
test_selcall_dtmf_CPPFLAGS = $(AM_CPPFLAGS)
test_selcall_twotone_CPPFLAGS = $(AM_CPPFLAGS)
test_amps_rx_CPPFLAGS = $(AM_CPPFLAGS)
test_amps_states_CPPFLAGS = $(AM_CPPFLAGS)
test_rtms_CPPFLAGS = $(AM_CPPFLAGS)
test_mpt1327_CPPFLAGS = $(AM_CPPFLAGS)
test_ermes_code_CPPFLAGS = $(AM_CPPFLAGS)
test_dcf77_time_CPPFLAGS = $(AM_CPPFLAGS)
test_rds_charset_CPPFLAGS = $(AM_CPPFLAGS)

noinst_PROGRAMS = \
	test_filter \
	test_sendevolumenregler \
	test_compandor \
	test_emphasis \
	test_goertzel \
	test_dtmf \
	test_dms \
	test_sms \
	test_linesignal \
	test_sms_escape \
	test_nmt_charset \
	test_nmt_area \
	test_nmt_cw \
	test_nmt_sms \
	test_performance \
	test_hagelbarger \
	test_v27scrambler \
	test_channelizer \
	test_fm_channel_filter \
	test_rx_offset \
	test_wave_record \
	test_calibrate_window \
	test_echo_analysis \
	test_echo_analysis_edge_cases \
	test_echo_analysis_final_checkpoint \
	test_amps_orders \
	test_selcall_tone \
	test_selcall_twotone \
	test_selcall_dtmf \
	test_amps_rx \
	test_amps_states \
	test_mpt1327 \
	test_ermes_code \
	test_ermes_sched \
	test_ermes_sched_seed_text16 \
	test_ermes_sched_seed_page_first \
	test_ermes_sched_seed_channel_ban \
	test_lte_cell \
	test_clock_drift \
	test_clock_ntp \
	test_clock_ntp_hooks \
	test_gmsk \
	test_options \
	test_sim_pin \
	test_rds_server \
	test_rds_groups \
	test_rds_tmc \
	test_rigctl_server \
	test_dcf77_weather \
	test_msg_fifo \
	test_fuvst_short \
	test_golay_batch \
	test_pocsag_repeat \
	test_pocsag_capcode \
	test_pocsag_page \
	test_pocsag_check \
	test_pocsag_end \
	test_golay_page \
	test_golay_check \
	test_ermes_page \
	test_flex_speed \
	test_flex_repeat \
	test_flex_page \
	test_flex_check \
	test_fir_window \
	test_settings_list \
	test_web \
	test_console \
	test_control \
	test_pages_cap \
	test_recalibrate_progress \
	test_config_save \
	test_stream \
	test_squelch \
	test_control_stream \
	test_channels_control \
	test_calls_control \
	test_phone \
	test_sound_voice \
	test_subscribers \
	test_img_load \
	test_pocsag_nomem

# also run by make check
CHECK_RUNS = \
	test_options \
	test_mpt1327 \
	test_sim_pin \
	test_rds_server \
	test_rds_groups \
	test_rds_tmc \
	test_rigctl_server \
	test_dcf77_weather \
	test_msg_fifo \
	test_fuvst_short \
	test_golay_batch \
	test_pocsag_repeat \
	test_pocsag_capcode \
	test_pocsag_page \
	test_pocsag_check \
	test_pocsag_end \
	test_golay_page \
	test_golay_check \
	test_ermes_page \
	test_flex_speed \
	test_flex_repeat \
	test_flex_page \
	test_flex_check \
	test_fir_window \
	test_dms \
	test_nmt_sms \
	test_settings_list \
	test_web \
	test_console \
	test_control \
	test_pages_cap \
	test_recalibrate_progress \
	test_config_save \
	test_stream \
	test_squelch \
	test_control_stream \
	test_channels_control \
	test_calls_control \
	test_phone \
	test_sound_voice \
	test_subscribers \
	test_img_load \
	test_pocsag_nomem

if HAVE_SDR
noinst_PROGRAMS += test_sdr_options
CHECK_RUNS += test_sdr_options
endif

if HAVE_SDR
noinst_PROGRAMS += test_sdr_control
CHECK_RUNS += test_sdr_control
endif

# a SoapySDR driver for the test, in a directory of its own: SoapySDR loads all that is in one
if HAVE_SOAPY
noinst_PROGRAMS += test_sdr_duplex soapy/duplextest.so
CHECK_RUNS += test_sdr_duplex
endif

if HAVE_RTLSDR
noinst_PROGRAMS += test_sdr_rate
CHECK_RUNS += test_sdr_rate
endif

if HAVE_GNUTLS
noinst_PROGRAMS += test_web_tls
CHECK_RUNS += test_web_tls
endif

test_options_SOURCES = test_options.c

test_options_LDADD = \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_sim_pin_SOURCES = test_sim_pin.c

test_sim_pin_LDADD = \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_rds_server_SOURCES = test_rds_server.c

test_rds_server_LDADD = \
	$(top_builddir)/src/radio/librds.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_rds_tmc_SOURCES = test_rds_tmc.c

test_rds_tmc_LDADD = \
	$(top_builddir)/src/radio/librds.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_rds_groups_SOURCES = test_rds_groups.c

test_rds_groups_LDADD = \
	$(top_builddir)/src/radio/librds.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_rigctl_server_SOURCES = test_rigctl_server.c

test_rigctl_server_LDADD = \
	$(top_builddir)/src/libfmsql/libfmsql.a \
	$(top_builddir)/src/libmsgrec/libmsgrec.a \
	$(top_builddir)/src/libsca/libsca.a \
	$(top_builddir)/src/libfmsql/libfmsql.a \
	$(top_builddir)/src/libsubaudible/libsubaudible.a \
	$(top_builddir)/src/libtxctl/libtxctl.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_dcf77_weather_SOURCES = test_dcf77_weather.c ../dcf77/weather_crypt.c ../dcf77/weather_pic.c

test_dcf77_weather_LDADD = \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_msg_fifo_SOURCES = test_msg_fifo.c ../libmobile/msg_fifo.c

test_msg_fifo_LDADD = \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_fuvst_short_SOURCES = test_fuvst_short.c ../fuvst/mup.c ../fuvst/systemmeldungen.c

test_fuvst_short_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libmobile/libmobile.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libdtmf/libdtmf.a \
	$(top_builddir)/src/libtones/libtones.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libcompandor/libcompandor.a \
	$(top_builddir)/src/libjitter/libjitter.a \
	$(top_builddir)/src/libsamplerate/libsamplerate.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libv27/libv27.a \
	$(top_builddir)/src/libmtp/libmtp.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libaaimage/libaaimage.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libecho/libecho.a \
	$(top_builddir)/src/libgoertzel/libgoertzel.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm

if HAVE_ALSA
test_fuvst_short_LDADD += \
	$(top_builddir)/src/libsound/libsound.a \
	$(ALSA_LIBS)
endif

if HAVE_SDR
test_fuvst_short_LDADD += \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS)
endif

test_golay_batch_SOURCES = test_golay_batch.c ../golay/dsp.c ../golay/image.c

test_golay_batch_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libpagercharset/libpagercharset.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libmobile/libmobile.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libdtmf/libdtmf.a \
	$(top_builddir)/src/libtones/libtones.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libjitter/libjitter.a \
	$(top_builddir)/src/libsamplerate/libsamplerate.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libcompandor/libcompandor.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libfsk/libfsk.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libaaimage/libaaimage.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libecho/libecho.a \
	$(top_builddir)/src/libgoertzel/libgoertzel.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm

if HAVE_ALSA
test_golay_batch_LDADD += \
	$(top_builddir)/src/libsound/libsound.a \
	$(ALSA_LIBS)
endif

if HAVE_SDR
test_golay_batch_LDADD += \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS)
endif

test_golay_check_SOURCES = test_golay_check.c ../golay/golay.c ../golay/dsp.c ../golay/image.c
test_golay_check_CPPFLAGS = $(AM_CPPFLAGS)
test_golay_check_LDADD = $(test_golay_page_LDADD)

test_golay_page_SOURCES = test_golay_page.c ../golay/golay.c ../golay/dsp.c ../golay/image.c

test_golay_page_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libpagercharset/libpagercharset.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libmobile/libmobile.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libdtmf/libdtmf.a \
	$(top_builddir)/src/libtones/libtones.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libjitter/libjitter.a \
	$(top_builddir)/src/libsamplerate/libsamplerate.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libcompandor/libcompandor.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libfsk/libfsk.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libaaimage/libaaimage.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libecho/libecho.a \
	$(top_builddir)/src/libgoertzel/libgoertzel.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm

if HAVE_ALSA
test_golay_page_LDADD += \
	$(top_builddir)/src/libsound/libsound.a \
	$(ALSA_LIBS)
endif

if HAVE_SDR
test_golay_page_LDADD += \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS)
endif

test_pocsag_nomem_SOURCES = test_pocsag_nomem.c ../pocsag/pocsag.c ../pocsag/dsp.c

test_pocsag_nomem_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libpagercharset/libpagercharset.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libmobile/libmobile.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libdtmf/libdtmf.a \
	$(top_builddir)/src/libtones/libtones.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libjitter/libjitter.a \
	$(top_builddir)/src/libsamplerate/libsamplerate.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libfsk/libfsk.a \
	$(top_builddir)/src/libfsk_pll/libfsk_pll.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libaaimage/libaaimage.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libecho/libecho.a \
	$(top_builddir)/src/libgoertzel/libgoertzel.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm

if HAVE_ALSA
test_pocsag_nomem_LDADD += \
	$(top_builddir)/src/libsound/libsound.a \
	$(ALSA_LIBS)
endif

if HAVE_SDR
test_pocsag_nomem_LDADD += \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS)
endif

test_pocsag_repeat_SOURCES = test_pocsag_repeat.c ../pocsag/pocsag.c ../pocsag/dsp.c ../pocsag/image.c

test_pocsag_repeat_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libpagercharset/libpagercharset.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libmobile/libmobile.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libdtmf/libdtmf.a \
	$(top_builddir)/src/libtones/libtones.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libjitter/libjitter.a \
	$(top_builddir)/src/libsamplerate/libsamplerate.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libfsk/libfsk.a \
	$(top_builddir)/src/libfsk_pll/libfsk_pll.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libaaimage/libaaimage.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libecho/libecho.a \
	$(top_builddir)/src/libgoertzel/libgoertzel.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm

if HAVE_ALSA
test_pocsag_repeat_LDADD += \
	$(top_builddir)/src/libsound/libsound.a \
	$(ALSA_LIBS)
endif

if HAVE_SDR
test_pocsag_repeat_LDADD += \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS)
endif

test_pocsag_capcode_SOURCES = test_pocsag_capcode.c ../pocsag/pocsag.c ../pocsag/frame.c ../pocsag/dsp.c ../pocsag/image.c

test_pocsag_capcode_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libpagercharset/libpagercharset.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libmobile/libmobile.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libdtmf/libdtmf.a \
	$(top_builddir)/src/libtones/libtones.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libjitter/libjitter.a \
	$(top_builddir)/src/libsamplerate/libsamplerate.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libfsk/libfsk.a \
	$(top_builddir)/src/libfsk_pll/libfsk_pll.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libaaimage/libaaimage.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libecho/libecho.a \
	$(top_builddir)/src/libgoertzel/libgoertzel.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm

if HAVE_ALSA
test_pocsag_capcode_LDADD += \
	$(top_builddir)/src/libsound/libsound.a \
	$(ALSA_LIBS)
endif

if HAVE_SDR
test_pocsag_capcode_LDADD += \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS)
endif

test_pocsag_check_SOURCES = test_pocsag_check.c ../pocsag/pocsag.c ../pocsag/frame.c ../pocsag/dsp.c ../pocsag/image.c
test_pocsag_check_CPPFLAGS = $(AM_CPPFLAGS)
test_pocsag_check_LDADD = $(test_pocsag_page_LDADD)

test_pocsag_page_SOURCES = test_pocsag_page.c ../pocsag/pocsag.c ../pocsag/frame.c ../pocsag/dsp.c ../pocsag/image.c

test_pocsag_page_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libpagercharset/libpagercharset.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libmobile/libmobile.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libdtmf/libdtmf.a \
	$(top_builddir)/src/libtones/libtones.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libjitter/libjitter.a \
	$(top_builddir)/src/libsamplerate/libsamplerate.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libfsk/libfsk.a \
	$(top_builddir)/src/libfsk_pll/libfsk_pll.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libaaimage/libaaimage.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libecho/libecho.a \
	$(top_builddir)/src/libgoertzel/libgoertzel.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm

if HAVE_ALSA
test_pocsag_page_LDADD += \
	$(top_builddir)/src/libsound/libsound.a \
	$(ALSA_LIBS)
endif

if HAVE_SDR
test_pocsag_page_LDADD += \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS)
endif

test_pocsag_end_SOURCES = test_pocsag_end.c ../pocsag/pocsag.c ../pocsag/frame.c ../pocsag/dsp.c ../pocsag/image.c

test_pocsag_end_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libpagercharset/libpagercharset.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libmobile/libmobile.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libdtmf/libdtmf.a \
	$(top_builddir)/src/libtones/libtones.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libjitter/libjitter.a \
	$(top_builddir)/src/libsamplerate/libsamplerate.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libfsk/libfsk.a \
	$(top_builddir)/src/libfsk_pll/libfsk_pll.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libaaimage/libaaimage.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libecho/libecho.a \
	$(top_builddir)/src/libgoertzel/libgoertzel.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm

if HAVE_ALSA
test_pocsag_end_LDADD += \
	$(top_builddir)/src/libsound/libsound.a \
	$(ALSA_LIBS)
endif

if HAVE_SDR
test_pocsag_end_LDADD += \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS)
endif

test_flex_speed_SOURCES = test_flex_speed.c ../flex/page.c ../flex/page_control.c ../flex/flex.c ../flex/frame.c ../flex/scheduler.c ../flex/n_counter.c ../flex/biw_carousel.c ../flex/dsp.c ../flex/image.c

test_flex_speed_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libpagercharset/libpagercharset.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libmobile/libmobile.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libdtmf/libdtmf.a \
	$(top_builddir)/src/libtones/libtones.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libjitter/libjitter.a \
	$(top_builddir)/src/libsamplerate/libsamplerate.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libfsk/libfsk.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libaaimage/libaaimage.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libecho/libecho.a \
	$(top_builddir)/src/libgoertzel/libgoertzel.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm

if HAVE_ALSA
test_flex_speed_LDADD += \
	$(top_builddir)/src/libsound/libsound.a \
	$(ALSA_LIBS)
endif

if HAVE_SDR
test_flex_speed_LDADD += \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS)
endif

test_flex_repeat_SOURCES = test_flex_repeat.c ../flex/page.c ../flex/flex.c ../flex/frame.c ../flex/scheduler.c ../flex/n_counter.c ../flex/biw_carousel.c ../flex/image.c

test_flex_repeat_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libpagercharset/libpagercharset.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libmobile/libmobile.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libdtmf/libdtmf.a \
	$(top_builddir)/src/libtones/libtones.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libjitter/libjitter.a \
	$(top_builddir)/src/libsamplerate/libsamplerate.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libfsk/libfsk.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libaaimage/libaaimage.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libecho/libecho.a \
	$(top_builddir)/src/libgoertzel/libgoertzel.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm

if HAVE_ALSA
test_flex_repeat_LDADD += \
	$(top_builddir)/src/libsound/libsound.a \
	$(ALSA_LIBS)
endif

if HAVE_SDR
test_flex_repeat_LDADD += \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS)
endif

test_flex_check_SOURCES = test_flex_check.c ../flex/page.c ../flex/page_control.c ../flex/flex.c ../flex/frame.c ../flex/scheduler.c ../flex/n_counter.c ../flex/biw_carousel.c ../flex/dsp.c ../flex/image.c
test_flex_check_CPPFLAGS = $(AM_CPPFLAGS)
test_flex_check_LDADD = $(test_flex_page_LDADD)

test_flex_page_SOURCES = test_flex_page.c ../flex/page.c ../flex/page_control.c ../flex/flex.c ../flex/frame.c ../flex/scheduler.c ../flex/n_counter.c ../flex/biw_carousel.c ../flex/dsp.c ../flex/image.c

test_flex_page_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libpagercharset/libpagercharset.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libmobile/libmobile.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libdtmf/libdtmf.a \
	$(top_builddir)/src/libtones/libtones.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libjitter/libjitter.a \
	$(top_builddir)/src/libsamplerate/libsamplerate.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libfsk/libfsk.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libaaimage/libaaimage.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libecho/libecho.a \
	$(top_builddir)/src/libgoertzel/libgoertzel.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm

if HAVE_ALSA
test_flex_page_LDADD += \
	$(top_builddir)/src/libsound/libsound.a \
	$(ALSA_LIBS)
endif

if HAVE_SDR
test_flex_page_LDADD += \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS)
endif

test_fir_window_SOURCES = test_fir_window.c ../libfilter/fir_filter.c

test_fir_window_LDADD = -lm

test_gmsk_SOURCES = test_gmsk.c ../libfsk/gmsk.c

test_gmsk_LDADD = -lm

test_clock_drift_SOURCES = test_clock_drift.c ../libmobile/clock_drift.c

test_clock_drift_LDADD = -lm

# the parser on the captures in clock_ntp/ (make check); the _hooks build also runs the NTP
# helper against fake timedatectl programs: test_clock_ntp_hooks --helper <case> <work dir>
test_clock_ntp_SOURCES = test_clock_ntp.c ../libmobile/clock_ntp_parse.c
test_clock_ntp_LDADD = -lm
test_clock_ntp_hooks_SOURCES = test_clock_ntp.c ../libmobile/clock_ntp_parse.c ../libmobile/clock_ntp.c dummy.c
test_clock_ntp_hooks_CPPFLAGS = $(AM_CPPFLAGS) -DTEST_NTP_HOOKS
test_clock_ntp_hooks_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lm -lpthread

test_filter_SOURCES = test_filter.c dummy.c

test_filter_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_sendevolumenregler_SOURCES = test_sendevolumenregler.c

test_sendevolumenregler_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libsendevolumenregler/libsendevolumenregler.a \
	-lm

test_compandor_SOURCES = dummy.x test_compandor.c

test_compandor_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libcompandor/libcompandor.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_emphasis_SOURCES = test_emphasis.c dummy.c

test_emphasis_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_dtmf_SOURCES = dummy.x test_dtmf.c

test_dtmf_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libdtmf/libdtmf.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	-lm

test_dms_SOURCES = test_dms.c dummy.c

test_dms_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libmobile/libmobile.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libdtmf/libdtmf.a \
	$(top_builddir)/src/libtones/libtones.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/nmt/libdmssms.a \
	$(top_builddir)/src/libjitter/libjitter.a \
	$(top_builddir)/src/libsamplerate/libsamplerate.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libaaimage/libaaimage.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libecho/libecho.a \
	$(top_builddir)/src/libgoertzel/libgoertzel.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm

if HAVE_ALSA
test_dms_LDADD += \
	$(top_builddir)/src/libsound/libsound.a \
	$(ALSA_LIBS)
endif

if HAVE_SDR
test_dms_LDADD += \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libam/libam.a \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS)
endif

test_sms_SOURCES = dummy.c test_sms.c

test_sms_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libmobile/libmobile.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libdtmf/libdtmf.a \
	$(top_builddir)/src/libtones/libtones.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/nmt/libdmssms.a \
	$(top_builddir)/src/libjitter/libjitter.a \
	$(top_builddir)/src/libsamplerate/libsamplerate.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libaaimage/libaaimage.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libecho/libecho.a \
	$(top_builddir)/src/libgoertzel/libgoertzel.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm

if HAVE_ALSA
test_sms_LDADD += \
	$(top_builddir)/src/libsound/libsound.a \
	$(ALSA_LIBS)
endif

if HAVE_SDR
test_sms_LDADD += \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libam/libam.a \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS)
endif

test_linesignal_SOURCES = test_linesignal.c

test_linesignal_LDADD = \
	-lm

test_sms_escape_SOURCES = test_sms_escape.c

test_sms_escape_LDADD = \
	-lm

test_nmt_charset_SOURCES = test_nmt_charset.c

test_nmt_charset_LDADD = \
	$(top_builddir)/src/libpagercharset/libpagercharset.a

test_nmt_area_SOURCES = test_nmt_area.c ../nmt/nmt_control.c ../nmt/nmt.c ../nmt/countries.c ../nmt/sms_queue.c ../nmt/transaction.c ../nmt/dsp.c ../nmt/tx_limiter.c ../nmt/frame.c ../nmt/image.c

test_nmt_area_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/nmt/libdmssms.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libmobile/libmobile.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libtones/libtones.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libcompandor/libcompandor.a \
	$(top_builddir)/src/libgoertzel/libgoertzel.a \
	$(top_builddir)/src/libjitter/libjitter.a \
	$(top_builddir)/src/libhagelbarger/libhagelbarger.a \
	$(top_builddir)/src/libdtmf/libdtmf.a \
	$(top_builddir)/src/libsamplerate/libsamplerate.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libfsk/libfsk.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libaaimage/libaaimage.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libecho/libecho.a \
	$(top_builddir)/src/libpagercharset/libpagercharset.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm

if HAVE_ALSA
test_nmt_area_LDADD += \
	$(top_builddir)/src/libsound/libsound.a \
	$(ALSA_LIBS)
endif

if HAVE_SDR
test_nmt_area_LDADD += \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS)
endif

test_nmt_cw_SOURCES = test_nmt_cw.c ../nmt/nmt_control.c ../nmt/nmt.c ../nmt/countries.c ../nmt/sms_queue.c ../nmt/transaction.c ../nmt/dsp.c ../nmt/tx_limiter.c ../nmt/frame.c ../nmt/image.c

test_nmt_cw_LDADD = $(test_nmt_area_LDADD)

test_nmt_cw_LDFLAGS = -Wl,--wrap=call_up_audio -Wl,--wrap=call_up_hold -Wl,--wrap=call_up_release -Wl,--wrap=call_up_alerting -Wl,--wrap=call_up_call_waiting -Wl,--wrap=call_up_answer

test_nmt_sms_SOURCES = test_nmt_sms.c ../nmt/nmt_control.c ../nmt/nmt.c ../nmt/countries.c ../nmt/sms_queue.c ../nmt/transaction.c ../nmt/dsp.c ../nmt/tx_limiter.c ../nmt/frame.c ../nmt/image.c

test_nmt_sms_LDADD = $(test_nmt_area_LDADD)

test_performance_SOURCES = dummy.c test_performance.c

test_performance_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	-lm

test_hagelbarger_SOURCES = dummy.c test_hagelbarger.c

test_hagelbarger_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libhagelbarger/libhagelbarger.a \
	-lm

test_v27scrambler_SOURCES = dummy.c test_v27scrambler.c

test_v27scrambler_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libv27/libv27.a \
	-lm

test_goertzel_SOURCES = test_goertzel.c dummy.c

test_goertzel_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libgoertzel/libgoertzel.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lm

# libsdr is built only with an SDR driver (src/Makefile.am)
if HAVE_SDR
noinst_PROGRAMS += \
	test_sdr_engine \
	test_sdr_backend \
	test_sdr_bands \
	test_sdr_lo \
	test_sdr_cal
endif

noinst_PROGRAMS += test_mtp
CHECK_RUNS += test_mtp

test_mtp_SOURCES = test_mtp.c

test_mtp_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libmtp/libmtp.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm

noinst_PROGRAMS += test_testsig test_subaudible test_subaudible_dec test_txctl test_msgrec test_fmsql test_amsql test_sca

test_sca_SOURCES = test_sca.c

test_sca_LDADD = \
	$(top_builddir)/src/libsca/libsca.a \
	$(top_builddir)/src/libfmsql/libfmsql.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	-lm

test_amsql_SOURCES = test_amsql.c

test_amsql_LDADD = \
	$(top_builddir)/src/libamsql/libamsql.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	-lm

test_fmsql_SOURCES = test_fmsql.c

test_fmsql_LDADD = \
	$(top_builddir)/src/libfmsql/libfmsql.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	-lm

test_settings_list_SOURCES = test_settings_list.c

test_web_SOURCES = test_web.c

test_web_LDADD = \
	$(top_builddir)/src/osmoweb/libosmoweb.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	-lm

test_console_SOURCES = test_console.c

test_console_LDADD = \
	$(top_builddir)/src/osmoconsole/libosmoconsole.a \
	$(top_builddir)/src/libconsole/libconsole.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	-lm

test_web_tls_SOURCES = test_web_tls.c

test_web_tls_LDADD = \
	$(top_builddir)/src/osmoweb/libosmoweb.a \
	$(GNUTLS_LIBS)

test_settings_list_LDADD = \
	$(top_builddir)/src/libsettings/libsettings.a \
	-lm

test_control_stream_SOURCES = test_control_stream.c

test_control_stream_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_squelch_SOURCES = test_squelch.c

test_squelch_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libsquelch/libsquelch.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_stream_SOURCES = test_stream.c

test_stream_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libcontrol/libcontrol.a

test_config_save_SOURCES = test_config_save.c

test_config_save_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_control_SOURCES = test_control.c

test_control_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_pages_cap_SOURCES = test_pages_cap.c

test_pages_cap_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_recalibrate_progress_SOURCES = test_recalibrate_progress.c ../recalibrate/progress.c
test_recalibrate_progress_CPPFLAGS = $(AM_CPPFLAGS)

test_recalibrate_progress_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_channels_control_SOURCES = test_channels_control.c

test_channels_control_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libmobile/libmobile.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_calls_control_SOURCES = test_calls_control.c

test_calls_control_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libmobile/libmobile.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/libecho/libecho.a \
	$(top_builddir)/src/libdtmf/libdtmf.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libtones/libtones.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm

test_phone_SOURCES = test_phone.c ../osmophone/phone.c ../osmophone/microphone.c

test_phone_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm

test_sound_voice_SOURCES = test_sound_voice.c ../osmosound/voice.c

test_sound_voice_LDADD = \
	$(top_builddir)/src/libchannels/libchannels.a \
	-lm

test_subscribers_SOURCES = test_subscribers.c ../libmobile/subscribers.c

test_subscribers_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_img_load_SOURCES = test_img_load.c ../libimage/img.c

test_img_load_LDADD = -lm

test_txctl_SOURCES = test_txctl.c

test_txctl_LDADD = \
	$(top_builddir)/src/libtxctl/libtxctl.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	-lm

test_msgrec_SOURCES = test_msgrec.c

test_msgrec_LDADD = \
	$(top_builddir)/src/libmsgrec/libmsgrec.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_subaudible_dec_SOURCES = test_subaudible_dec.c

test_subaudible_dec_LDADD = \
	$(top_builddir)/src/libsubaudible/libsubaudible.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	-lm

test_subaudible_SOURCES = test_subaudible.c

test_subaudible_LDADD = \
	$(top_builddir)/src/libsubaudible/libsubaudible.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	-lm

test_testsig_SOURCES = test_testsig.c

test_testsig_LDADD = \
	$(top_builddir)/src/libcalibrate/libcalibrate.a \
	-lm

test_sdr_cal_SOURCES = test_sdr_cal.c

test_sdr_cal_LDADD = \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_sdr_engine_SOURCES = test_sdr_engine.c

test_sdr_backend_SOURCES = test_sdr_backend.c

test_sdr_backend_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lpthread \
	-lm

test_sdr_bands_SOURCES = test_sdr_bands.c

test_sdr_bands_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lpthread \
	-lm

test_sdr_control_SOURCES = test_sdr_control.c

test_sdr_control_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS) \
	-lpthread \
	-lm

test_sdr_duplex_SOURCES = test_sdr_duplex.c
test_sdr_duplex_CPPFLAGS = $(AM_CPPFLAGS) $(SOAPY_CFLAGS)

test_sdr_duplex_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS) \
	-lpthread \
	-lm

soapy_duplextest_so_SOURCES = soapy/duplextest.cpp
soapy_duplextest_so_CPPFLAGS = -Wall -Wextra -g $(all_includes)
soapy_duplextest_so_CXXFLAGS = $(AM_CXXFLAGS) -fPIC
soapy_duplextest_so_LDFLAGS = -shared
soapy_duplextest_so_LDADD = $(SOAPY_LIBS)

test_sdr_rate_SOURCES = test_sdr_rate.c

test_sdr_rate_CPPFLAGS = $(AM_CPPFLAGS) $(SOAPY_CFLAGS) -DHAVE_SDR -DHAVE_RTLSDR
if HAVE_UHD
test_sdr_rate_CPPFLAGS += -DHAVE_UHD
endif
if HAVE_SOAPY
test_sdr_rate_CPPFLAGS += -DHAVE_SOAPY
endif

test_sdr_rate_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS) \
	-lpthread \
	-lm

test_sdr_options_SOURCES = test_sdr_options.c

test_sdr_options_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS) \
	-lpthread \
	-lm

test_sdr_lo_SOURCES = test_sdr_lo.c

test_sdr_lo_LDADD = \
	$(top_builddir)/src/libsdr/libsdr.a \
	-lm

test_sdr_engine_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libsample/libsample.a \
	-lpthread \
	-lm

test_fm_channel_filter_SOURCES = test_fm_channel_filter.c

test_fm_channel_filter_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libsample/libsample.a \
	-lm

# the estimate only (objects of its own, without the SDR glue)
test_rx_offset_SOURCES = test_rx_offset.c ../libmobile/rx_offset.c
test_rx_offset_CPPFLAGS = $(AM_CPPFLAGS) -DRX_OFFSET_TEST
test_rx_offset_LDADD = -lm

test_calibrate_window_SOURCES = test_calibrate_window.c
test_calibrate_window_LDADD = \
	$(top_builddir)/src/libcalibrate/libcalibrate.a \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libclipper/libclipper.a \
	$(top_builddir)/src/libcompandor/libcompandor.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libsamplerate/libsamplerate.a \
	$(top_builddir)/src/libjitter/libjitter.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS) \
	-lm -ldl -lpthread

test_wave_record_SOURCES = test_wave_record.c
test_wave_record_LDADD = \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm -ldl -lpthread

test_channelizer_SOURCES = test_channelizer.c

test_channelizer_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libsample/libsample.a \
	-lm


test_echo_analysis_SOURCES = test_echo_analysis.c dummy.c

test_echo_analysis_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libecho/libecho.a \
	$(top_builddir)/src/libgoertzel/libgoertzel.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_echo_analysis_edge_cases_SOURCES = test_echo_analysis_edge_cases.c dummy.c

test_echo_analysis_edge_cases_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libecho/libecho.a \
	$(top_builddir)/src/libgoertzel/libgoertzel.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_echo_analysis_final_checkpoint_SOURCES = test_echo_analysis_final_checkpoint.c dummy.c

test_echo_analysis_final_checkpoint_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/libecho/libecho.a \
	$(top_builddir)/src/libgoertzel/libgoertzel.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_amps_orders_SOURCES = test_amps_orders.c

test_amps_orders_LDADD = \
	-lm

test_selcall_tone_SOURCES = test_selcall_tone.c ../selcall/tone.c

test_selcall_tone_LDADD = \
	-lm

test_selcall_dtmf_SOURCES = test_selcall_dtmf.c ../selcall/dtmfrx.c

test_selcall_dtmf_LDADD = \
	-lm

test_selcall_twotone_SOURCES = test_selcall_twotone.c ../selcall/twotone.c

test_selcall_twotone_LDADD = \
	$(top_builddir)/src/libfft/libfft.a \
	-lm

test_amps_rx_SOURCES = test_amps_rx.c ../amps/amps_stations.c ../amps/amps_image.c

test_amps_rx_LDFLAGS = -Wl,--wrap=amps_rx_recc -Wl,--wrap=amps_control_confirmed -Wl,--wrap=amps_rx_release_order -Wl,--wrap=amps_decode_frame

test_amps_rx_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/amps/libamps.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libmobile/libmobile.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libtones/libtones.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libcompandor/libcompandor.a \
	$(top_builddir)/src/libgoertzel/libgoertzel.a \
	$(top_builddir)/src/libjitter/libjitter.a \
	$(top_builddir)/src/libsamplerate/libsamplerate.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libaaimage/libaaimage.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libclipper/libclipper.a \
	$(top_builddir)/src/libecho/libecho.a \
	$(top_builddir)/src/libdtmf/libdtmf.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm

if HAVE_ALSA
test_amps_rx_LDADD += \
	$(top_builddir)/src/libsound/libsound.a \
	$(ALSA_LIBS)
endif

if HAVE_SDR
test_amps_rx_LDADD += \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS)
endif

test_mpt1327_SOURCES = test_mpt1327.c ../mpt1327/mpt1327.c ../mpt1327/band.c ../mpt1327/base.c ../mpt1327/message.c

test_mpt1327_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_amps_states_SOURCES = test_amps_states.c ../amps/amps_stations.c ../amps/amps_image.c

test_amps_states_LDADD = $(test_amps_rx_LDADD)

test_amps_states_LDFLAGS = -Wl,--wrap=call_up_audio -Wl,--wrap=call_up_setup -Wl,--wrap=call_up_hold -Wl,--wrap=call_up_flash -Wl,--wrap=call_up_release -Wl,--wrap=call_up_alerting -Wl,--wrap=call_up_call_waiting -Wl,--wrap=call_up_answer

noinst_PROGRAMS += test_rtms
CHECK_RUNS += test_rtms

test_rtms_SOURCES = test_rtms.c ../rtms/rtms.c ../rtms/paging.c ../rtms/dsp.c ../rtms/image.c ../rtms/areas.c

test_rtms_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/libmobile/libmobile.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libtones/libtones.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libcompandor/libcompandor.a \
	$(top_builddir)/src/libjitter/libjitter.a \
	$(top_builddir)/src/libsamplerate/libsamplerate.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libscrambler/libscrambler.a \
	$(top_builddir)/src/libmf/libmf.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libaaimage/libaaimage.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libecho/libecho.a \
	$(top_builddir)/src/libgoertzel/libgoertzel.a \
	$(top_builddir)/src/libdtmf/libdtmf.a \
	$(LIBOSMOCORE_LIBS) \
	$(LIBOSMOCC_LIBS) \
	-lm

if HAVE_ALSA
test_rtms_LDADD += \
	$(top_builddir)/src/libsound/libsound.a \
	$(ALSA_LIBS)
endif

if HAVE_SDR
test_rtms_LDADD += \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS)
endif

test_rtms_LDFLAGS = -Wl,--wrap=call_up_audio -Wl,--wrap=call_up_setup -Wl,--wrap=call_up_release -Wl,--wrap=call_up_alerting -Wl,--wrap=call_up_answer

test_ermes_code_SOURCES = test_ermes_code.c ../ermes/code.c ../ermes/frame.c ../ermes/rx.c ../ermes/dsp.c

test_ermes_code_LDADD = \
	$(top_builddir)/src/libpagercharset/libpagercharset.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	-lm

# ERMES scheduler verification (docs/ERMES-TRACE.md, ermes_sched/): the real scheduler on a scenario,
# a trace out; the seed builds each carry one bug on purpose, for the checker to catch (never the program)
ERMES_SCHED_SOURCES = test_ermes_sched.c ../ermes/code.c ../ermes/frame.c ../ermes/book.c ../ermes/numbers.c \
	../ermes/queue.c ../ermes/ssi.c ../ermes/scheduler.c
ERMES_SCHED_LDADD = \
	$(top_builddir)/src/libpagercharset/libpagercharset.a \
	$(top_builddir)/src/libmobile/libmobile.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lm

test_ermes_sched_SOURCES = $(ERMES_SCHED_SOURCES)
test_ermes_sched_LDADD = $(ERMES_SCHED_LDADD)
# (objects of its own: the program's scheduler.o is built with HAVE_SDR and the clock monitor)
test_ermes_sched_CPPFLAGS = $(AM_CPPFLAGS)
test_ermes_sched_seed_text16_SOURCES = $(ERMES_SCHED_SOURCES)
test_ermes_sched_seed_text16_LDADD = $(ERMES_SCHED_LDADD)
test_ermes_sched_seed_text16_CPPFLAGS = $(AM_CPPFLAGS) -DTEST_SEED_TEXT16
test_ermes_sched_seed_page_first_SOURCES = $(ERMES_SCHED_SOURCES)
test_ermes_sched_seed_page_first_LDADD = $(ERMES_SCHED_LDADD)
test_ermes_sched_seed_page_first_CPPFLAGS = $(AM_CPPFLAGS) -DTEST_SEED_PAGE_FIRST
test_ermes_sched_seed_channel_ban_SOURCES = $(ERMES_SCHED_SOURCES)
test_ermes_sched_seed_channel_ban_LDADD = $(ERMES_SCHED_LDADD)
test_ermes_sched_seed_channel_ban_CPPFLAGS = $(AM_CPPFLAGS) -DTEST_SEED_CHANNEL_BAN

test_ermes_page_SOURCES = test_ermes_page.c ../ermes/page_control.c ../ermes/code.c ../ermes/frame.c ../ermes/book.c \
	../ermes/numbers.c ../ermes/queue.c ../ermes/ssi.c ../ermes/scheduler.c
test_ermes_page_LDADD = $(ERMES_SCHED_LDADD)
test_ermes_page_CPPFLAGS = $(AM_CPPFLAGS)

# make check: the scenarios through the real scheduler and the invariant checker, and each seeded
# bug caught on its scenario
check-local: test_ermes_sched test_ermes_sched_seed_text16 test_ermes_sched_seed_page_first test_ermes_sched_seed_channel_ban test_clock_ntp $(CHECK_RUNS)
	$(srcdir)/ermes_sched/run.sh $(builddir) $(srcdir)/ermes_sched
	$(builddir)/test_clock_ntp $(srcdir)/clock_ntp
	set -e; for t in $(CHECK_RUNS); do $(builddir)/$$t; done

test_lte_cell_SOURCES = test_lte_cell.c

test_lte_cell_LDADD = \
	$(top_builddir)/src/libcalibrate/libcalibrate.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libfft/libfft.a \
	-lm

if HAVE_SDR
noinst_PROGRAMS += test_dcf77_time
CHECK_RUNS += test_dcf77_time

test_dcf77_time_SOURCES = test_dcf77_time.c ../dcf77/dcf77.c ../dcf77/weather.c ../dcf77/weather_crypt.c ../dcf77/weather_pic.c

test_dcf77_time_LDADD = \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lm

noinst_PROGRAMS += test_rds_charset
CHECK_RUNS += test_rds_charset

test_rds_charset_SOURCES = test_rds_charset.c ../radio/rds_tables.c

test_rds_charset_LDADD = \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(LIBOSMOCC_LIBS) \
	$(LIBOSMOCORE_LIBS) \
	-lm

noinst_PROGRAMS += test_radio_control
CHECK_RUNS += test_radio_control

test_radio_control_SOURCES = test_radio_control.c ../radio/radio.c ../radio/radio_control.c ../radio/rds_page.c ../radio/signal_meter.c ../radio/audio_debug.c ../radio/station_search.c

test_radio_control_CPPFLAGS = $(AM_CPPFLAGS) -DHAVE_SDR

test_radio_control_LDADD = \
	$(COMMON_LA) \
	$(top_builddir)/src/radio/librds.a \
	$(top_builddir)/src/libcalibrate/libcalibrate.a \
	$(top_builddir)/src/libsubaudible/libsubaudible.a \
	$(top_builddir)/src/libtxctl/libtxctl.a \
	$(top_builddir)/src/libmsgrec/libmsgrec.a \
	$(top_builddir)/src/libfmsql/libfmsql.a \
	$(top_builddir)/src/libamsql/libamsql.a \
	$(top_builddir)/src/libsca/libsca.a \
	$(top_builddir)/src/libfmsql/libfmsql.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/libtime/libtime.a \
	$(top_builddir)/src/libwave/libwave.a \
	$(top_builddir)/src/libsample/libsample.a \
	$(top_builddir)/src/libsdr/libsdr.a \
	$(top_builddir)/src/libchannels/libchannels.a \
	$(top_builddir)/src/libclipper/libclipper.a \
	$(top_builddir)/src/libcompandor/libcompandor.a \
	$(top_builddir)/src/libpll/libpll.a \
	$(top_builddir)/src/libfm/libfm.a \
	$(top_builddir)/src/libam/libam.a \
	$(top_builddir)/src/libemphasis/libemphasis.a \
	$(top_builddir)/src/libsamplerate/libsamplerate.a \
	$(top_builddir)/src/libjitter/libjitter.a \
	$(top_builddir)/src/libfilter/libfilter.a \
	$(top_builddir)/src/libdisplay/libdisplay.a \
	$(top_builddir)/src/libfft/libfft.a \
	$(top_builddir)/src/libcontrol/libcontrol.a \
	$(top_builddir)/src/libsettings/libsettings.a \
	$(top_builddir)/src/liboptions/liboptions.a \
	$(top_builddir)/src/liblogging/liblogging.a \
	$(LIBOSMOCORE_LIBS) \
	$(UHD_LIBS) \
	$(SOAPY_LIBS) \
	$(RPITX_LIBS) \
	-lm

if HAVE_ALSA
test_radio_control_CPPFLAGS += -DHAVE_ALSA
test_radio_control_LDADD += \
	$(top_builddir)/src/libsound/libsound.a \
	$(ALSA_LIBS)
endif
endif
