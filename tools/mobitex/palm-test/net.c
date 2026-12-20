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

UInt16 netRef;
Boolean netOpen;
UInt16 openedCfg;		/* opened by name: 1 .CTPWireless, 2 .DefWireless; 0 the default */
NetSocketRef holdSock = -1;
UInt32 myIP;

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

/* Switches the Mobitex radio on as the Palm's Diagnostics does: if netIFSettingPowerUp reads 0, it is set
 * to 1. The interface acts on it only once it is up, so this follows the network open. */
static void PowerUp(void)
{
	UInt8 on = 0;
	UInt16 len = sizeof(on);
	Err getErr, setErr = 0;
	Char line[LINE_MAX];

	getErr = NetLibIFSettingGet(netRef, netIFCreatorRAM, 0, netIFSettingPowerUp, &on, &len);
	if (!getErr && !on) {
		on = 1;
		setErr = NetLibIFSettingSet(netRef, netIFCreatorRAM, 0, netIFSettingPowerUp, &on, sizeof(on));
		StrPrintF(line, "radio power: 0, set 1: 0x%x", setErr);
	} else if (!getErr)
		StrPrintF(line, "radio power: 1");
	else
		StrPrintF(line, "radio power: get 0x%x", getErr);
	Say(line);
}

Boolean NetUp(void)
{
	Err err;
	UInt16 ifErr = 0, len = sizeof(myIP);

	if (netOpen) {
		PowerUp();
		return true;
	}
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
	PowerUp();
	NetLibIFSettingGet(netRef, netIFCreatorRAM, 0, netIFSettingActualIPAddr, &myIP, &len);
	/* keep a socket open while the application runs: the Palm keeps its radio up then */
	holdSock = NetLibSocketOpen(netRef, netSocketAddrINET, netSocketTypeDatagram, netSocketProtoIPUDP,
				    SysTicksPerSecond() * HOLD_SOCKET_TIMEOUT_S, &err);
	return true;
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
