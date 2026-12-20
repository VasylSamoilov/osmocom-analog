/* MbxTest: Info, the handheld's address and identity, the proxy, the network configurations and the
 * radio's settings.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include "app.h"

#define MAN_MASK	0xFFFFFFUL	/* the handheld's IP address carries its MAN in the low 24 bits */
#define CONFIGS_MAX	12
#define RADIO_STATES	4
#define SETTING_BYTES	8

/* An interface setting of 1, 2 or 4 bytes, NO_VALUE if the radio has none */
static Int32 IfSetting(UInt16 setting, Boolean sign)
{
	UInt8 b[SETTING_BYTES];
	UInt16 len = sizeof(b);

	MemSet(b, sizeof(b), 0);
	if (NetLibIFSettingGet(netRef, netIFCreatorRAM, 0, setting, b, &len) || !len)
		return NO_VALUE;
	if (len == 1)
		return sign ? (Int32)(Int8)b[0] : b[0];
	if (len == 2)
		return sign ? (Int32)(Int16)((b[0] << 8) | b[1]) : (UInt16)((b[0] << 8) | b[1]);
	return (Int32)(((UInt32)b[0] << 24) | ((UInt32)b[1] << 16) | ((UInt32)b[2] << 8) | b[3]);
}

static void SayVal(const Char *name, Int32 v, const Char *unit)
{
	Char line[LINE_MAX];

	if (v == NO_VALUE)
		StrPrintF(line, "%s: -", name);
	else
		StrPrintF(line, "%s: %ld%s", name, v, unit);
	Say(line);
}

/* The configurations, and what the alias .Default stands for */
static void SayConfigs(void)
{
	NetConfigNameType names[CONFIGS_MAX], q;
	UInt16 n = CONFIGS_MAX, i, idx, to;
	Boolean another = false;
	Char line[LINE_MAX];
	Err e;

	MemSet(names, sizeof(names), 0);
	if (NetLibConfigList(netRef, names, &n))
		return;
	for (i = 0; i < n; i++) {
		StrPrintF(line, "config %u: %s", i, names[i].name);
		Say(line);
	}
	StrCopy(q.name, netCfgNameDefault);
	if (!NetLibConfigIndexFromName(netRef, &q, &idx)) {
		e = NetLibConfigAliasGet(netRef, idx, &to, &another);
		StrPrintF(line, ".Default = %u -> %u%s (0x%x)", idx, to, another ? ", alias" : "", e);
		Say(line);
	}
}

static void SayRadio(void)
{
	static const Char *states[RADIO_STATES] = { "off", "on, scanning", "on, has a channel", "off, connected" };
	Char line[LINE_MAX];
	UInt32 id[2];
	UInt16 len = sizeof(id);
	Int32 v;

	v = IfSetting(netIFSettingRadioState, false);
	StrPrintF(line, "radio: %s", (v >= 0 && v < RADIO_STATES) ? states[v] : "-");
	Say(line);
	SayVal("signal", IfSetting(netIFSettingRssi, true), " dBm");
	SayVal("signal", IfSetting(netIFSettingRssiAsPercent, true), " %");
	v = IfSetting(netIFSettingBase, false);
	if (v != NO_VALUE) {
		StrPrintF(line, "base: 0x%lx", v);
		Say(line);
	}
	MemSet(id, sizeof(id), 0);
	if (!NetLibIFSettingGet(netRef, netIFCreatorRAM, 0, netIFSettingRadioID, id, &len)) {
		StrPrintF(line, "radio ID: %lx %lx", id[0], id[1]);
		Say(line);
	}
	SayVal("battery", IfSetting(netIFSettingBattery, false), " %");
	SayVal("network load", IfSetting(netIFSettingNetworkLoad, false), " %");
	SayVal("packets sent", IfSetting(netIFSettingTxSent, false), "");
	SayVal("waiting to be sent", IfSetting(netIFSettingTxInQueue, false), "");
}

/* The radio's state without a test: the charge state and battery voltages, then what Info reports of the
 * radio, the interface and power-up settings and a counter snapshot. The interface answers these only
 * while it is up, so they need the network open; false if it is not. */
Boolean SayStatus(void)
{
	Int32 up;

	SayCharge();
	SayBatteries();
	if (!netOpen)
		return false;
	SayRadio();
	up = IfSetting(netIFSettingUp, false);
	Say(up == NO_VALUE ? "interface: -" : up ? "interface: up" : "interface: down");
	SayVal("power-up setting", IfSetting(netIFSettingPowerUp, false), "");
	CtrSnap("status");
	return true;
}

void TestInfo(void)
{
	Char line[LINE_MAX], ip[20];

	if (!NetUp())
		return;
	NetLibAddrINToA(netRef, myIP, ip);
	StrPrintF(line, "my IP %s, MAN %lu (0x%lx)", ip, myIP & MAN_MASK, myIP & MAN_MASK);
	Say(line);
	Say("proxy " PROXY " port 5002");
	Say(openedCfg == 1 ? "net opened: .CTPWireless" : openedCfg == 2 ? "net opened: .DefWireless"
	    : "net opened: the default");
	SayConfigs();
	SayRadio();
}
