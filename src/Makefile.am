AUTOMAKE_OPTIONS = foreign

SUBDIRS = \
	liblogging \
	liboptions \
	libtime \
	libmobile \
	libdisplay \
	libsample \
	libimage \
	libsendevolumenregler \
	libcompandor \
	libgoertzel \
	libjitter \
	libsquelch \
	libhagelbarger \
	libdtmf \
	libsamplerate \
	libscrambler \
	libemphasis \
	libfsk \
	libfsk_pll \
	libam \
	libfm \
	libmf \
	libfilter \
	libpll \
	libchannels \
	libcalibrate \
	libsettings \
	libcontrol \
	libconsole \
	libsubaudible \
	libtxctl \
	libmsgrec \
	libfmsql \
	libamsql \
	libsca \
	libwave \
	libfft \
	libclipper \
	libserial \
	libv27 \
	libmtp \
	libaaimage \
	libtones \
	libecho \
	libpagercharset

if HAVE_ALSA
SUBDIRS += \
	libsound
endif

if HAVE_SDR
SUBDIRS += \
	libsdr
endif

SUBDIRS += \
	anetz \
	bnetz \
	cnetz \
	nmt \
	amps \
	r2000 \
	imts \
	mpt1327 \
	rtms \
	jolly \
	eurosignal \
	pocsag \
	flex \
	ermes \
	golay \
	mobitex \
	selcall \
	tv \
	radio \
	zeitansage \
	sim \
	magnetic \
	fuvst \
	dcf77 \
	mate \
	recalibrate \
	osmoconvert \
	osmoctl \
	osmoconsole \
	osmophone \
	osmoweb \
	sdrbackend

if HAVE_ALSA
SUBDIRS += \
	osmosound
if HAVE_FUSE
SUBDIRS += \
	datenklo
endif
endif

SUBDIRS += \
	test

