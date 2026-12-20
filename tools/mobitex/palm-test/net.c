/* MbxTest: the Net Library.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include "app.h"

#define HOLD_SOCKET_TIMEOUT_S	10
#define CONFIG_NAMES		2
#define POWER_SETTLE_S		1	/* wait after a power-up before its result is read */

/* The Mobitex interface's last radio error (Palm OS 3.2 NetIF): UInt16, cleared when read */
#define IF_SETTING_RADIO_ERROR	0x800A

/* HwrBattery selectors (Palm OS 3.2 HwrBatteryTD1) */
#define hwrBatteryCmdAAA	2	/* out: UInt16 voltage, UInt16 raw ADC value >> 4 */
#define hwrBatteryCmdNiCd	3	/* the transmitter battery, the same output */
#define hwrBatteryCmdChargeInfo	6	/* the charge info block below, its first word set to its size */

/* The charge info block: offsets and flags; times in seconds since 1904 */
#define CHARGE_INFO_BYTES	0x24
#define CI_FLAGS		0x04	/* UInt16 */
#define CI_SCHEDULED		0x06	/* UInt32 scheduled charge start, 0 = none */
#define CI_END			0x0E	/* UInt32 end of the last charge */
#define CI_REMAINING_S		0x1C	/* UInt32 seconds left to the 4200 s charge limit */
#define CF_CHARGING		0x0001	/* a charge runs, also paused or suspended */
#define CF_PAUSED_LOAD		0x0004	/* charger paused while another load is on */
#define CF_SUSPENDED_AAA	0x0010	/* charge suspended, AAA cells low */
#define CF_RESULT_SHIFT		8
#define CF_RESULT_MASK		0x7	/* how the last charge ended, CHARGE_END_* */
#define CHARGE_END_STOPPED	0
#define CHARGE_END_DV_FIRST	1	/* the NiCd voltage fell at the first comparison */
#define CHARGE_END_DV		2	/* the NiCd voltage fell (-dV) */
#define CHARGE_END_TIME		3	/* 4200 s of charger-on time */
#define CHARGE_END_AAA_START	5	/* AAA cells too low at the start */
#define CHARGE_END_AAA		6	/* AAA cells too low after 1200 s */
#define CHARGE_END_FAULT	7	/* NiCd voltage out of range with the charger on */

UInt16 netRef;
Boolean netOpen;
UInt16 openedCfg;		/* opened by name: 1 .CTPWireless, 2 .DefWireless; 0 the default */
NetSocketRef holdSock = -1;
UInt32 myIP;
Char radioWhy[RADIO_WHY_MAX];

static UInt16 Word(const UInt8 *b, UInt16 off)
{
	return ((UInt16)b[off] << 8) | b[off + 1];
}

static UInt32 Long(const UInt8 *b, UInt16 off)
{
	return ((UInt32)Word(b, off) << 16) | Word(b, off + 2);
}

/* The wireless configuration by name, as the Palm's own Diagnostics opens it (".CTPWireless"); on a
 * Palm VII (OS 3.2) the default configuration has no interface (NetLibOpen: netErrNoInterfaces). */
static Err OpenByName(UInt16 *ifErr)
{
	static const Char *names[CONFIG_NAMES] = { ".CTPWireless", netCfgNameDefWireless };
	NetConfigNameType cfg;
	UInt16 idx, k;
	Char line[LINE_MAX];
	Err err = 1;

	for (k = 0; k < CONFIG_NAMES && err && err != netErrAlreadyOpen; k++) {
		StrCopy(cfg.name, names[k]);
		err = NetLibConfigIndexFromName(netRef, &cfg, &idx);
		if (!err)
			err = NetLibOpenConfig(netRef, idx, 0, ifErr);
		StrPrintF(line, "open %s: 0x%x", names[k], err);
		Say(line);
		if (!err || err == netErrAlreadyOpen)
			openedCfg = k + 1;
	}
	if (err && err != netErrAlreadyOpen)
		err = NetLibOpen(netRef, ifErr);
	return err;
}

/* "hh:mm" of a time in seconds since 1904 */
static void HourMinute(UInt32 secs, Char *s)
{
	DateTimeType dt;

	TimSecondsToDateTime(secs, &dt);
	TimeToAscii(dt.hour, dt.minute, tfColon24h, s);
}

static const Char *ChargeResult(UInt16 code)
{
	switch (code) {
	case CHARGE_END_STOPPED:
		return "stopped";
	case CHARGE_END_DV_FIRST:
		return "-dV at first check";
	case CHARGE_END_DV:
		return "-dV";
	case CHARGE_END_TIME:
		return "time limit";
	case CHARGE_END_AAA_START:
		return "AAA low at start";
	case CHARGE_END_AAA:
		return "AAA low";
	case CHARGE_END_FAULT:
		return "fault (NiCd range)";
	default:
		return "?";
	}
}

/* The transmitter charge state from HwrBattery's info block, one line "radio: ..."; true while a charge
 * runs (also paused or suspended), when the radio refuses to power up, the state then in radioWhy */
Boolean SayCharge(void)
{
	UInt8 b[CHARGE_INFO_BYTES];
	UInt16 flags;
	UInt32 t, now;
	Char line[LINE_MAX], hm[timeStringLength];
	Err err;

	MemSet(b, sizeof(b), 0);
	b[0] = CHARGE_INFO_BYTES >> 8;
	b[1] = CHARGE_INFO_BYTES & 0xFF;
	err = HwrBattery(hwrBatteryCmdChargeInfo, b);
	if (err) {
		StrPrintF(line, "radio: charge state not available (0x%x)", err);
		Say(line);
		return false;
	}
	flags = Word(b, CI_FLAGS);
	now = TimGetSeconds();
	if ((flags & CF_CHARGING) && (flags & CF_SUSPENDED_AAA))
		StrCopy(radioWhy, "charge suspended, AAA low");
	else if ((flags & CF_CHARGING) && (flags & CF_PAUSED_LOAD))
		StrCopy(radioWhy, "charging, paused for another load");
	else if (flags & CF_CHARGING)
		StrPrintF(radioWhy, "charging, at most %lu min left", (Long(b, CI_REMAINING_S) + 59) / 60);
	if (flags & CF_CHARGING)
		StrPrintF(line, "radio: %s", radioWhy);
	else if ((t = Long(b, CI_SCHEDULED)) != 0) {
		HourMinute(t, hm);
		StrPrintF(line, "radio: charge scheduled %s, in %ld min", hm, ((Int32)(t - now) + 59) / 60);
	} else if ((t = Long(b, CI_END)) != 0) {
		HourMinute(t, hm);
		StrPrintF(line, "radio: not charging, last charge %s: %s", hm,
			  ChargeResult((flags >> CF_RESULT_SHIFT) & CF_RESULT_MASK));
	} else
		StrCopy(line, "radio: not charging, none scheduled");
	Say(line);
	return (flags & CF_CHARGING) != 0;
}

/* The transmitter (NiCd) and AAA battery voltages, from HwrBattery */
void SayBatteries(void)
{
	UInt16 nicd[2], aaa[2];
	Char line[LINE_MAX];
	Err e1, e2;

	e1 = HwrBattery(hwrBatteryCmdNiCd, nicd);
	e2 = HwrBattery(hwrBatteryCmdAAA, aaa);
	StrPrintF(line, "batteries: NiCd %ld, AAA %ld (mV, unit inferred)", e1 ? -1L : (Int32)nicd[0],
		  e2 ? -1L : (Int32)aaa[0]);
	Say(line);
}

static const Char *RadioReason(UInt16 r)
{
	switch (r) {
	case netErrNiCdCharging:
		return "charging";
	case netErrNiCdChargeSuspend:
		return "charge suspended (AAA low)";
	case netErrNiCdLowBattery:
		return "NiCd low";
	case netErrNiCdSag:
		return "NiCd sag";
	case netErrAAARadioLoad:
		return "refused (AAA would sag)";
	case netErrAntennaDown:
		return "antenna down";
	case netErrAntennaWentDown:
		return "antenna went down";
	default:
		return "";
	}
}

/* Whether the interface answers netIFSettingPowerUp; *on its value */
static Boolean PowerGet(UInt8 *on)
{
	UInt16 len = sizeof(*on);
	Char line[LINE_MAX];
	Err err;

	*on = 0;
	err = NetLibIFSettingGet(netRef, netIFCreatorRAM, 0, netIFSettingPowerUp, on, &len);
	if (!err && len)
		return true;
	StrPrintF(line, "radio power: interface not found (0x%x, len %u)", err, len);
	Say(line);
	return false;
}

/* After a power-up: the power setting and the reason the interface gives for a refusal, which it clears
 * once read. False when the radio stays off because of a charge; *unanswered when the power reads 0
 * without a reason, as when the interface was down. */
static Boolean PowerResult(Boolean *unanswered)
{
	UInt16 r = 0, len = sizeof(r);
	UInt8 on;
	Char line[LINE_MAX];
	Err err;

	*unanswered = false;
	Pause(SysTicksPerSecond() * POWER_SETTLE_S);
	if (!PowerGet(&on))
		return true;
	err = NetLibIFSettingGet(netRef, netIFCreatorRAM, 0, IF_SETTING_RADIO_ERROR, &r, &len);
	if (err || len != sizeof(r))
		StrPrintF(line, "radio power: %u, reason get 0x%x len %u", (UInt16)on, err, len);
	else if (r)
		StrPrintF(line, "radio power: %u, reason 0x%x %s", (UInt16)on, r, RadioReason(r));
	else
		StrPrintF(line, "radio power: %u, no reason", (UInt16)on);
	Say(line);
	if (err || len != sizeof(r))
		return true;
	if (r == netErrNiCdCharging || r == netErrNiCdChargeSuspend) {
		StrCopy(radioWhy, RadioReason(r));
		return false;
	}
	*unanswered = !on && !r;
	return true;
}

/* Brings the interface up if it is down, then sets netIFSettingPowerUp to 1 once */
static Boolean PowerSet(void)
{
	UInt8 on = 1, up = 0, allUp = 0;
	UInt16 len = sizeof(up), ifErr = 0;
	Boolean unanswered;
	Char line[LINE_MAX];
	Err err;

	err = NetLibIFSettingGet(netRef, netIFCreatorRAM, 0, netIFSettingUp, &up, &len);
	StrPrintF(line, "radio power: 0, interface %s", err || !len ? "-" : up ? "up" : "down");
	Say(line);
	err = NetLibConnectionRefresh(netRef, true, &allUp, &ifErr);
	StrPrintF(line, "radio power: refresh 0x%x/0x%x", err, ifErr);
	Say(line);
	err = NetLibIFSettingSet(netRef, netIFCreatorRAM, 0, netIFSettingPowerUp, &on, sizeof(on));
	StrPrintF(line, "radio power: set 1: 0x%x", err);
	Say(line);
	return PowerResult(&unanswered);
}

/* Switches the Mobitex radio on when it is off and no charge runs. The first open socket powers it up
 * (the Net Library sets netIFSettingPowerUp then), so without the held socket that socket is opened;
 * with it, netIFSettingPowerUp is set when it reads 0. Returns false when the radio cannot be used now,
 * the reason in radioWhy. */
Boolean RadioCheck(void)
{
	UInt8 on;
	Boolean unanswered;
	Err err;

	radioWhy[0] = 0;
	if (holdSock < 0) {
		if (SayCharge())
			return false;
		/* the socket stays open while the application runs: the Palm keeps its radio up then */
		holdSock = NetLibSocketOpen(netRef, netSocketAddrINET, netSocketTypeDatagram, netSocketProtoIPUDP,
					    SysTicksPerSecond() * HOLD_SOCKET_TIMEOUT_S, &err);
		if (holdSock < 0) {
			SayErr("radio power: socket", err);
			return true;
		}
		Say("radio power: socket open");
		if (!PowerResult(&unanswered))
			return false;
		return unanswered ? PowerSet() : true;
	}
	if (!PowerGet(&on)) {
		StrCopy(radioWhy, "interface not found");
		return false;
	}
	if (on) {
		Say("radio power: 1");
		return true;
	}
	if (SayCharge())
		return false;
	return PowerSet();
}

Boolean NetUp(void)
{
	Err err;
	UInt16 ifErr = 0, len = sizeof(myIP);

	if (netOpen)
		return true;
	err = SysLibFind("Net.lib", &netRef);
	if (err) {
		SayErr("Net.lib", err);
		return false;
	}
	Say("opening the network...");
	err = OpenByName(&ifErr);
	if (err == netErrAlreadyOpen)
		err = 0;
	if (err || ifErr) {
		SayErr("NetLibOpen", err ? err : ifErr);
		if (!err)
			NetLibClose(netRef, true);
		return false;
	}
	netOpen = true;
	NetLibIFSettingGet(netRef, netIFCreatorRAM, 0, netIFSettingActualIPAddr, &myIP, &len);
	return true;
}

/* Palm OS 4 or later: the Palm i705 */
Boolean PalmOs4(void)
{
	UInt32 rom = 0;

	FtrGet(sysFtrCreator, sysFtrNumROMVersion, &rom);
	return sysGetROMVerMajor(rom) >= 4;
}

/* Whether IP to host can leave the handheld. On Palm OS 4 the Mobitex interface's subnet is 10/8 and the
 * Net Library never gives it the default route (it skips the interfaces 'ram_' and 'loop'), so IP to
 * any address outside 10/8 is dropped before the interface sees it. */
Boolean HostRouted(const Char *host)
{
	NetIPAddr a = NetLibAddrAToIN(netRef, (Char *)host);

	return !PalmOs4() || (a >> 24) == 10;
}

Boolean Address(NetSocketAddrINType *a, const Char *host, UInt16 port)
{
	MemSet(a, sizeof(*a), 0);
	a->family = netSocketAddrINET;
	a->addr = NetLibAddrAToIN(netRef, (Char *)host);
	a->port = port;
	if (a->addr == (NetIPAddr)-1 || !a->addr) {
		Say("host: give an IP address");
		return false;
	}
	return true;
}

/* The local address a socket is bound to */
void BindAddress(NetSocketAddrINType *a, NetIPAddr addr, UInt16 port)
{
	MemSet(a, sizeof(*a), 0);
	a->family = netSocketAddrINET;
	a->addr = addr;
	a->port = port;
}
