/* Page 1, Radios: the devices that are found, the radios picked, their parameters and settings, started and stopped */
'use strict';

const DRIVERS = {
	uhd: 'UHD device',
	soapy: 'SoapySDR device',
	rtl: 'RTL-SDR, receive only',
	rpitx: 'Raspberry Pi GPIO, transmit only',
	file: 'IQ file',
};

/* How a device is reached, as osmo-sdr-list names it, in words */
const CONNECTIONS = { usb: 'by USB', network: 'by network', local: 'on the radio itself' };

/* What to type as the arguments of a device that is added by hand */
const ARGS_HELP = {
	uhd: 'serial=... for one by its serial number, addr=<ip> for one in the network; empty: the first device.',
	soapy: 'driver=hackrf; driver=plutosdr,uri=ip:192.168.2.1 or uri=usb:...; driver=remote,remote=<host> for one at another computer.',
	rtl: 'serial=... or index=0; empty: the first device.',
	rpitx: 'No arguments: the program sends on the GPIO pin of the Raspberry Pi it runs on, if it was built with rpitx.',
	file: 'No arguments: the files to receive from and send to are named on the card of the radio.',
};

/* The radios the user has picked, kept by the bridge in its file:
 * { id, name, driver, args, connection, rxfile, txfile, rate, rxgain, txgain, rxant, txant, ppm, correction, use,
 *   timestamps, clock, more, parameters: { at, rx, tx, clock_sources, clock, duplex, time_stamps } } with the parameters as
 * osmo-sdr-list --probe gives them and connection as it lists it ('usb', 'network', 'local' or empty).
 * use is 'rx' or 'tx' for a radio that is opened in one direction only, timestamps '1' or '0', correction
 * 'none', 'stored' or 'ppm' (see correctionOf()), clock the clock source, empty for the device's own choice. */
const Radios = {
	list: [],
	loaded: false,		/* the bridge has told its list */
	saving: false,		/* a list was sent to the bridge and is not answered yet: until then its events tell older ones */
	unsaved: false,		/* changed again meanwhile */
	revision: 0,		/* the number that the bridge gives to the list this one was made from */
	version: 0,		/* counts the lists that came from the bridge and differ from this one */
	found: null,		/* devices of the last search, null: none yet */
	finding: 0,		/* the child that searches now */
	probing: {},		/* child number -> id of the radio whose parameters it reads */
	notes: {},		/* id of a radio -> what the last reading of its parameters said */
	message: '',
	live: {},		/* id of a radio -> { ok, text }, what the running program said to its last changed setting */
	run: { child: 0, title: '', lines: '' },	/* the radio started last, and how it has failed */
};

/* The list of the bridge, at the start and when another browser has changed it */
App.bridgeEvents.radios = m => {
	if (Radios.saving) return;
	Radios.revision = m.revision;
	if (Radios.loaded && JSON.stringify(m.radios) === JSON.stringify(Radios.list)) return;
	Radios.list = m.radios;
	Radios.loaded = true;
	Radios.version++;
};

/* Keeps the list. One that another browser has changed at the same moment is not replaced: it is shown here instead. */
function saveRadios() {
	changed();
	Radios.unsaved = Radios.saving;
	if (Radios.saving) return;
	Radios.saving = true;
	request(BRIDGE, { op: 'radios_save', radios: Radios.list, revision: Radios.revision }).then(a => {
		const again = Radios.unsaved;

		Radios.saving = Radios.unsaved = false;
		Radios.message = a.ok ? '' : 'The radios are not kept: ' + (a.reason || a.error);
		if (a.ok) Radios.revision = a.revision;
		if (a.error === 'ESTALE') {
			Radios.message = 'Another browser has changed the radios at the same moment. Its list is shown, the last change made here is lost.';
			request(BRIDGE, { op: 'radios' }).then(now => { if (now.ok) App.bridgeEvents.radios(now); changed(); });
		} else if (again) {
			saveRadios();
		}
		changed();
	});
}

/* What a radio can do at once: 'full' receives and transmits at the same time, 'half' one of them at
 * a time, 'rx' or 'tx' one direction only, 'none' neither. 'full' while it is not known. */
function radioDuplex(r) {
	if (r.driver === 'rtl') return 'rx';
	if (r.driver === 'rpitx') return 'tx';
	if (r.driver === 'file') return r.rxfile && r.txfile ? 'full' : r.rxfile ? 'rx' : r.txfile ? 'tx' : 'none';
	const l = r.parameters;
	if (!l) return 'full';
	return l.duplex || (l.rx && l.tx ? 'full' : l.rx ? 'rx' : l.tx ? 'tx' : 'none');
}

const DUPLEX_WORDS = {
	full: 'full duplex: receives and transmits at once',
	half: 'half duplex: receives or transmits, one at a time',
	rx: 'receives only',
	tx: 'transmits only',
	none: 'neither receives nor transmits',
};

/* The directions a radio can be used in, as { rx, tx }: what it has, and for a full-duplex one the choice of the user */
function radioDirections(r) {
	const duplex = radioDuplex(r);
	const use = r.driver !== 'file' && duplex === 'full' ? r.use : '';

	return { rx: ['full', 'half', 'rx'].includes(duplex) && use !== 'tx', tx: ['full', 'half', 'tx'].includes(duplex) && use !== 'rx' };
}

/* Whether the radio is reached through UHD or SoapySDR, whose devices can have both directions */
function isLive(r) {
	return r.driver === 'uhd' || r.driver === 'soapy';
}

/* The one direction in which a program opens a radio that needs only those named, or '' for both */
function radioOpens(r, needs) {
	const has = radioDirections(r);

	if (has.rx !== has.tx) return has.rx ? 'rx' : 'tx';
	return radioDuplex(r) === 'half' && needs.length === 1 ? needs[0] : '';
}

/* Whether the options of a program name this radio for a side: '' for both directions, 'rx-' or 'tx-' for one */
function namesRadio(list, r, side) {
	if (r.driver === 'file') {
		const at = side ? list.indexOf('--sdr-' + side + 'file') : -1;
		return at >= 0 && list[at + 1] === r[side.slice(0, 2) + 'file'];
	}
	const at = list.indexOf('--sdr-' + side + 'device-args');
	return list.includes('--sdr-' + side + r.driver) && (at < 0 ? '' : list[at + 1]) === (r.args || '').trim();
}

/* A running program that the pages have started on this radio, for both directions or for one, or undefined */
function radioUser(r, sides) {
	return App.children.find(c => c.state !== 'ended' && (sides || ['', 'rx-', 'tx-']).some(side => namesRadio(c.args, r, side)));
}

/* The name under which a started program answers, or undefined */
function nameOfChild(c) {
	return c && App.names.find(n => App.programs[n] && App.programs[n].hello && App.programs[n].hello.pid === c.pid);
}

/* Why a program cannot have a radio for itself, or an empty text. An IQ file is read by several at once. */
function radioBusy(r) {
	const user = r.driver !== 'file' && radioUser(r);

	return user ? '"' + r.name + '" is in use by ' + user.program + ': stop it first.' : '';
}

/* The radios that run for several programs: the names of their osmo-sdr-backend */
function runningRadios() {
	return App.names.filter(n => n.startsWith('osmo-sdr-backend') && App.programs[n] && App.programs[n].components.client);
}

/* What to call one of them: the names of the picked radios that it was started on, else its own */
function runningName(name) {
	const hello = App.programs[name].hello, c = hello && App.children.find(x => x.pid === hello.pid);
	const names = c ? Radios.list.filter(r => ['', 'rx-', 'tx-'].some(side => namesRadio(c.args, r, side))).map(r => r.name) : [];

	return names.join(' and ') || name;
}

/* The settings of a radio that a running program takes over at once: its direction and its name there */
const LIVE_SETTINGS = { rxgain: ['rx', 'gain'], txgain: ['tx', 'gain'], rxant: ['rx', 'antenna'], txant: ['tx', 'antenna'], ppm: ['', 'ppm'], correction: ['', 'ppm'] };

/* Gives a changed setting of a radio to the program that runs on it; what it answers is noted for the card.
 * A value that it refuses gives way to the one before, old. oneSide: only for 'rx' or 'tx'. */
function applyLive(r, key, old, oneSide) {
	const [only, setting] = LIVE_SETTINGS[key] || [], tried = r[key];

	if (!setting) return;
	for (const side of oneSide ? [oneSide] : only ? [only] : ['rx', 'tx']) {
		const user = radioUser(r, ['', side + '-']), name = nameOfChild(user);
		if (!user) continue;
		if (!name || !App.programs[name].synced) {
			/* the program has started and does not answer yet */
			setTimeout(() => { if (r[key] === tried) applyLive(r, key, old, side); }, 300);
			continue;
		}
		if (!App.programs[name].components['sdr/' + side]) continue;
		const text = setting === 'ppm' && correctionOf(r) !== 'ppm' ? '' : r[key === 'correction' ? 'ppm' : key];
		const words = (side === 'rx' ? 'receive ' : 'transmit ') + setting;
		if (text === '' && setting !== 'antenna') { Radios.live[r.id] = { ok: true, text: words + ' from the next start' }; continue; }
		request(name, { op: 'set', addr: 'sdr/' + side + '.' + setting, value: setting === 'antenna' ? text : Number(text) }).then(a => {
			Radios.live[r.id] = { ok: a.ok, text: words + ': ' + answerText(a) };
			if (!a.ok && !a.lost && r[key] === tried) {
				r[key] = old;
				Radios.version++;
				saveRadios();
			}
			changed();
		});
	}
}

/* The clock of a radio: { source, reference, gps, temperature, now }, from the program that runs on it
 * alone (now is its name) or from the last reading of its parameters, or null */
function radioClock(r) {
	const user = radioUser(r);
	const name = user && user.args.includes('--sdr-' + r.driver) && nameOfChild(user);
	const v = n => App.programs[name].values['sdr/clock.' + n];

	/* a driver refuses a clock source that the device does not take, so the one asked for is in use */
	const at = name ? user.args.indexOf('--sdr-clock-source') : -1;

	if (name && v('clock_source')) return { source: at >= 0 ? user.args[at + 1] : v('clock_source'), reference: v('reference'), gps: v('gps'), temperature: v('temperature'), now: name };
	return (r.parameters && r.parameters.clock) || null;
}

/* That clock in words; the chosen source is named when it is another one */
function radioClockText(r) {
	const c = radioClock(r);

	if (!c) return 'Clock: its source and lock are told when the parameters are read';
	return 'Clock: ' + [c.source || 'source not told', c.reference ? 'reference ' + c.reference : 'lock not told', c.gps ? 'GPS ' + c.gps : '',
		c.temperature == null ? '' : c.temperature.toFixed(1) + ' \u00b0C'].filter(x => x).join(', ')
		+ (c.now ? ' (now, ' + c.now + ')' : ' (when the parameters were read)')
		+ (r.clock && c.source && r.clock.toLowerCase() !== c.source.toLowerCase() ? (c.now ? '; ' + r.clock + ' from the next start' : '; not read on ' + r.clock + ' yet') : '');
}

/* Why a program that needs these directions ('rx', 'tx') cannot be started with rx as the radio that
 * receives and tx as the one that sends (the same one for both, or undefined), or an empty text */
function radiosRefuse(needs, rx, tx) {
	if (needs.includes('rx') && !rx) return 'No picked radio can receive (page 1).';
	if (needs.includes('tx') && !tx) return 'No picked radio can transmit (page 1).';
	const used = needs.map(side => side === 'rx' ? rx : tx);

	if (used.length > 1 && rx === tx && radioDuplex(rx) === 'half') return '"' + rx.name + '" is half duplex: pick a second radio for the other direction.';
	for (const r of used) {
		const running = radioUser(r);
		if (running && running.program === 'osmo-sdr-backend' && r.driver !== 'file') return '"' + r.name + '" runs for several programs: choose it under "Radio".';
		const user = radioDuplex(r) === 'half' && running;
		if (user) return '"' + r.name + '" is half duplex and in use by ' + user.program + ': one program at a time.';
	}
	return '';
}

/* How the clock of a radio is corrected: 'none', 'stored' for the measurement in the calibration
 * store, 'ppm' for a typed number. A radio without the member has a typed number or none. */
function correctionOf(r) {
	return r.correction || ((r.ppm || '').trim() ? 'ppm' : 'none');
}

const CORRECTION_HINTS = {
	none: 'a stored measurement is not used',
	stored: 'used if the store has one for this device and clock source',
	ppm: 'positive when the crystal is slow',
};

/* What is said below the choice of the correction; the program that runs on the radio tells whether it has used a stored one */
function correctionHint(r, correction) {
	const user = correction === 'stored' && radioUser(r);
	const name = user && user.args.includes('--sdr-calibration-apply') && nameOfChild(user);
	const values = name ? App.programs[name].values : {};
	const path = ['sdr/rx/calibration', 'sdr/tx/calibration'].find(p => values[p + '.used'] != null);

	if (!path) return CORRECTION_HINTS[correction];
	const ppm = values[path + '.ppm'], clock = values[path + '.clock_source'];

	if (ppm != null) return ppm.toFixed(3) + ' ppm' + (values[path + '.used'] ? ', in use' : ' stored, not in use');
	return 'not used: none stored' + (clock ? ' for the clock source ' + clock : '');
}

/* Whether the choice of TX time stamps is offered: the radio has them, or it is known only while it runs (null) */
function stampsOffered(r) {
	const l = r.parameters;

	return isLive(r) && !!l && (l.time_stamps === true || l.time_stamps === null) && radioDuplex(r) !== 'rx';
}

/* Adds an option with its value to a list of arguments, unless the value is empty */
function addOption(args, name, value) {
	if (value !== undefined && value !== null && String(value).trim() !== '') args.push(name, String(value).trim());
}

/* The options that select one radio and set it up. needs names the directions the program uses, both
 * if it is left out; gain and antenna of another one are not passed. With rxClock the receive antenna
 * stays for a program that sends with time stamps, which takes its time from the receive stream. */
function radioArgs(r, needs, rxClock) {
	const a = [];
	const wants = needs || ['rx', 'tx'];
	const has = radioDirections(r);
	const opens = isLive(r) ? radioOpens(r, wants) : '';
	const stamps = stampsOffered(r) ? r.timestamps : '';
	const timed = stamps !== '0' && !(r.parameters && r.parameters.time_stamps === false);
	const rx = has.rx && wants.includes('rx'), tx = has.tx && wants.includes('tx') && r.driver !== 'rpitx';

	if (isLive(r)) { a.push('--sdr-' + r.driver); addOption(a, '--sdr-device-args', r.args); }
	if (r.driver === 'rtl') { a.push('--sdr-rx-rtl'); addOption(a, '--sdr-rx-device-args', r.args); }
	if (r.driver === 'rpitx') a.push('--sdr-tx-rpitx');
	if (r.driver === 'file') { addOption(a, '--sdr-rx-file', r.rxfile); addOption(a, '--sdr-tx-file', r.txfile); }
	if (opens) a.push(opens === 'rx' ? '--sdr-rx-only' : '--sdr-tx-only');
	else addOption(a, '--sdr-timestamps', stamps);
	if (isLive(r)) addOption(a, '--sdr-clock-source', r.clock);
	addOption(a, '--sdr-samplerate', r.rate);
	if (r.driver !== 'file') {
		if (rx) addOption(a, '--sdr-rx-gain', r.rxgain);
		if (tx) addOption(a, '--sdr-tx-gain', r.txgain);
		if (rx || (rxClock && isLive(r) && !opens && has.rx && timed)) addOption(a, '--sdr-rx-antenna', r.rxant);
		if (tx) addOption(a, '--sdr-tx-antenna', r.txant);
		if (correctionOf(r) === 'ppm') addOption(a, '--sdr-ppm', r.ppm);
		if (correctionOf(r) === 'stored') a.push('--sdr-calibration-apply');
	}
	return a.concat(words(r.more));
}

/* The options of two radios, one that receives and one that sends. The stored correction is asked for
 * by one option for both, so a radio that is not to have it gets a correction of 0. */
function pairArgs(rx, tx) {
	const a = [];
	const stored = [rx, tx].some(r => r.driver !== 'file' && correctionOf(r) === 'stored');

	for (const [side, r] of [['rx', rx], ['tx', tx]]) {
		const name = '--sdr-' + side + '-';
		if (r.driver === 'file') {
			addOption(a, name + 'file', r[side + 'file']);
			addOption(a, name + 'samplerate', r.rate);
			continue;
		}
		a.push(name + r.driver);
		addOption(a, name + 'device-args', r.args);
		if (isLive(r)) addOption(a, name + 'clock-source', r.clock);
		addOption(a, name + 'samplerate', r.rate);
		if (r.driver !== 'rpitx') {
			addOption(a, name + 'gain', r[side + 'gain']);
			addOption(a, name + 'antenna', r[side + 'ant']);
		}
		if (correctionOf(r) === 'ppm' && r.ppm.trim()) a.push(name + 'ppm', r.ppm.trim());
		else if (correctionOf(r) !== 'stored' && stored) a.push(name + 'ppm', '0');
	}
	if (stored) a.push('--sdr-calibration-apply');
	return a.concat(words(rx.more), words(tx.more));
}

/* The options for a program that needs these directions, from the radio or the two radios picked for them */
function radiosArgs(needs, rx, tx, rxClock) {
	if (needs.length > 1 && rx && tx && rx !== tx) return pairArgs(rx, tx);
	const r = needs.includes('rx') ? rx : tx;
	return r ? radioArgs(r, needs, rxClock) : [];
}

/* A select of the picked radios that have a direction, 'rx' or 'tx'. Until the user has chosen it
 * shows the first of them, or with update(true) the first one that has both at once. */
function radioSelect(side) {
	const select = el('select', { onchange: () => { chosen = true; changed(); } });
	const list = () => Radios.list.filter(r => radioDirections(r)[side]);

	let chosen = false;

	return {
		node: select,
		value: () => list().find(r => String(r.id) === select.value),
		update: both => {
			const all = list();
			const want = all.map(r => r.id + '\t' + r.name).join('\n');
			if (select.dataset.shown !== want) {
				const keep = select.value;
				select.dataset.shown = want;
				select.replaceChildren(...all.map(r => el('option', { value: r.id }, r.name)));
				if (all.some(r => String(r.id) === keep)) select.value = keep;
				else chosen = false;
			}
			if (chosen || !all.length) return;
			const first = (both && all.find(r => radioDuplex(r) === 'full' && radioDirections(r).rx && radioDirections(r).tx)) || all[0];
			select.value = String(first.id);
		},
	};
}

function addRadio(driver, args, name, connection) {
	const id = Radios.list.reduce((m, r) => Math.max(m, r.id), 0) + 1;

	Radios.list.push({ id: id, name: name || DRIVERS[driver].split(',')[0] + ' ' + id, driver: driver, args: args || '', connection: connection || '', rxfile: '', txfile: '', rate: '', rxgain: '', txgain: '', rxant: '', txant: '', ppm: '', correction: 'none', use: '', timestamps: '', clock: '' });
	saveRadios();
}

const BACKEND_SOCKET = '@osmocom-sdr-backend';

/* The socket that a program names with --sdr-backend to use this running radio */
function backendSocket(prog) {
	return valueOf(prog, 'client', 'socket') || BACKEND_SOCKET;
}

/* The option for the socket of another running radio: none for the first one, which has the default */
function socketArgs() {
	const used = runningRadios().map(n => backendSocket(App.programs[n]));
	let n = 1;

	while (used.includes(BACKEND_SOCKET + (n > 1 ? '-' + n : ''))) n++;
	return n > 1 ? ['--socket', BACKEND_SOCKET + '-' + n] : [];
}

/* The line of JSON that osmo-sdr-list has written last, parsed, or null */
function listOutput(text, member) {
	const line = plain(text || '').split('\n').reverse().find(l => l.startsWith('{"' + member + '"'));

	try { return JSON.parse(line); } catch (e) { return null; }
}

/* The lines of a search in which a driver tells an error, three at most */
function driverErrors(text) {
	return plain(text || '').split('\n').map(l => l.trim()).filter(l => l && !l.startsWith('{') && /\b(error|fatal|warning|failed|cannot|could not|not found)\b/i.test(l)).slice(-3);
}

/* The search has ended: its last line of JSON is the list */
function takeFound(child) {
	request(BRIDGE, { op: 'output', child: child.child }).then(a => {
		const out = listOutput(a.text, 'devices');

		if (out) {
			Radios.found = out.devices;
			/* a driver that has failed gives no devices either: what it wrote is shown */
			Radios.message = [out.devices.length ? '' : 'No device found.', ...driverErrors(a.text)].filter(x => x).join(' ');
		} else {
			Radios.found = [];
			Radios.message = 'The search has failed: ' + (!a.ok ? answerText(a) : child.code === 127 ? 'osmo-sdr-list is not installed.' : 'exit code ' + child.code);
		}
		request(BRIDGE, { op: 'forget', child: child.child });
		changed();
	});
}

/* A reading of parameters has ended: they go into the radio, or the note says why not */
function takeProbe(child, id) {
	request(BRIDGE, { op: 'output', child: child.child }).then(a => {
		const out = listOutput(a.text, 'probe');
		/* read from the device that the card still names */
		const r = Radios.list.find(x => x.id === id && (x.args || '') === child.args[child.args.length - 1]);
		const last = plain(a.text || '').trim().split('\n').pop();

		if (r && out) {
			r.parameters = { at: Math.floor(Date.now() / 1000), rx: out.probe.rx, tx: out.probe.tx, clock_sources: out.probe.clock_sources, clock: out.probe.clock,
				duplex: out.probe.duplex, time_stamps: out.probe.time_stamps };
			for (const [side, gain, ant] of [['rx', 'rxgain', 'rxant'], ['tx', 'txgain', 'txant']]) {
				const l = r.parameters[side];
				if (!l) continue;
				if (r[gain] !== '' && l.gain_min != null && isFinite(Number(r[gain]))) r[gain] = String(Math.min(l.gain_max, Math.max(l.gain_min, Number(r[gain]))));
			}
			Radios.notes[id] = '';
			Radios.version++;
			saveRadios();
		} else if (r) {
			Radios.notes[id] = 'Not read: ' + (!a.ok ? answerText(a) : child.code === 127 ? 'osmo-sdr-list is not installed.' : (last || 'exit code ' + child.code));
		}
		request(BRIDGE, { op: 'forget', child: child.child });
		changed();
	});
}

/* A sample rate with its unit */
function rateText(rate) {
	return rate >= 1e6 ? Number((rate / 1e6).toFixed(3)) + ' MS/s' : Number((rate / 1e3).toFixed(2)) + ' kS/s';
}

/* A typed sample rate as the text of a number of S/s: 480000, 480k, 1.92M, also with "S/s" behind.
 * An empty text stays empty, null: the text is no rate. */
function parseRate(text) {
	const t = text.trim();
	const m = /^(\d+(?:\.\d+)?)\s*([kM]?)(?:S\/s)?$/i.exec(t);

	if (!t) return '';
	const rate = m ? Math.round(Number(m[1]) * { '': 1, k: 1e3, m: 1e6 }[m[2].toLowerCase()]) : 0;
	return rate > 0 ? String(rate) : null;
}

/* The rate ranges of the directions that are used, as [['RX', ranges], ['TX', ranges]] */
function usedRates(r) {
	const l = r.parameters || {}, has = radioDirections(r);

	return [['RX', has.rx && l.rx], ['TX', has.tx && l.tx]].filter(([, side]) => side && side.rates.length).map(([name, side]) => [name, side.rates]);
}

/* The lowest and highest rate of the device in words, once when both directions have the same */
function rateRanges(r) {
	const texts = usedRates(r).map(([name, rates]) => [name, rateText(Math.min(...rates.map(x => x[0]))) + ' to ' + rateText(Math.max(...rates.map(x => x[1])))]);

	if (texts.length === 2 && texts[0][1] === texts[1][1]) return texts[0][1];
	return texts.map(([name, text]) => name + ' ' + text).join(', ');
}

/* Whether every direction that is used has a range with this rate in it */
function rateFits(r, rate) {
	return usedRates(r).every(([, rates]) => rates.some(([low, high]) => rate >= low && rate <= high));
}

/* The card that starts a radio for several programs, and the radios that run */
function runCard() {
	const rxRadio = radioSelect('rx'), txRadio = radioSelect('tx');
	const kept = load('run', {});
	const centre = el('input', { type: 'text', class: 'narrow', 'data-key': 'rxcentre' });
	const tx = el('input', { type: 'text', class: 'narrow', 'data-key': 'txcentre' });
	const message = el('span', { class: 'state bad', 'data-state': 'run' });
	const button = el('button', { class: 'primary', onclick: start }, 'Start');
	const failed = errorBox();
	const table = keyedTable(['Radio', 'Receive centre', 'Transmit centre', 'Used by', 'Programs may tune it', ''], { 'Used by': 'words' });
	const none = el('p', { class: 'help' }, 'No radio runs.');
	const parts = {};

	centre.value = kept.rx || '';
	tx.value = kept.tx || '';

	function start() {
		const rx = rxRadio.value(), send = txRadio.value();
		const fields = [['rx', centre.value.trim().replace(',', '.')], ['tx', tx.value.trim().replace(',', '.')]].filter(f => f[1]);
		const needs = fields.map(f => f[0]);

		if (!needs.length || fields.some(f => !(Number(f[1]) > 0))) { setText(message, 'Give a centre frequency in MHz.'); return; }
		const refused = needs.map(side => side === 'rx' ? rx : send).map(r => r ? radioBusy(r) : '').find(x => x) || radiosRefuse(needs, rx, send);
		setText(message, refused);
		if (refused) return;
		save('run', { rx: centre.value.trim(), tx: tx.value.trim() });
		Object.assign(Radios.run, { child: 0, title: '', lines: '' });
		startProgram('osmo-sdr-backend', [].concat(...fields.map(f => ['--' + f[0], f[1]]), socketArgs(), radiosArgs(needs, rx, send))).then(a => {
			if (a.ok) Radios.run.child = a.started.child;
			setText(message, a.ok ? '' : (a.reason || a.error));
			changed();
		});
	}

	function rowParts(name) {
		const answer = el('span', { class: 'answer' });
		const tune = el('input', { type: 'checkbox', 'aria-label': 'Programs may tune it',
			onchange: () => request(name, { op: 'set', addr: 'client.tune', value: tune.checked }).then(a => { if (a.ok) setText(answer, ''); else showAnswer(answer, a); }) });
		const child = () => { const hello = App.programs[name].hello; return hello && App.children.find(c => c.pid === hello.pid); };
		const stop = el('button', { class: 'danger', onclick: () => { const c = child(); if (c) request(BRIDGE, { op: 'stop', child: c.child }); } }, 'Stop');

		return { tune: tune, cell: el('span', {}, tune, answer), stop: stop, child: child };
	}

	function update() {
		const names = runningRadios();
		const c = Radios.run.child && App.children.find(x => x.child === Radios.run.child);

		rxRadio.update(true);
		txRadio.update(true);
		button.disabled = !App.connected || !!(c && c.state !== 'ended' && !nameOfChild(c));
		if (Radios.run.child && (!c || c.state === 'ended')) {
			Radios.run.child = 0;
			if (c && c.code !== 0) takeFailure(Radios.run, c);
		}
		failed.update(Radios.run);
		none.hidden = names.length > 0;
		table.node.hidden = !names.length;
		table.update(names, name => {
			const p = App.programs[name], row = parts[name] || (parts[name] = rowParts(name));
			const users = componentsOf(p, /^client\/./).map(x => x.slice(x.indexOf('/') + 1).split('/')[0]);

			if (document.activeElement !== row.tune) row.tune.checked = valueOf(p, 'client', 'tune') === true;
			row.stop.disabled = !row.child() || row.child().state === 'stopping';
			row.stop.title = row.child() ? '' : 'It was not started from these pages';
			return [runningName(name), mhz(valueOf(p, 'sdr/rx', 'centre')), mhz(valueOf(p, 'sdr/tx', 'centre')), users.join(', ') || 'nothing yet', row.cell, row.stop];
		});
		for (const name of Object.keys(parts)) if (!names.includes(name)) delete parts[name];
	}

	return {
		node: card('Run a radio',
			el('p', { class: 'help' }, 'A running radio serves several programs at once: check it on page 2, choose on page 3 what uses it. The centre is where it begins. A program that asks for a frequency outside of its band tunes it, if it is the only one on it and "Programs may tune it" is on.'),
			el('div', { class: 'row' }, labelled('Receive with', rxRadio.node), labelled('Receive centre (MHz)', centre),
				labelled('Send with', txRadio.node), labelled('Transmit centre (MHz)', tx, null), button, message),
			el('p', { class: 'help' }, 'An empty centre leaves that direction off.'),
			failed.node, none, table.node),
		update: update,
	};
}

App.pages.radios = (() => {
	let found, picked, none, filter, only, message, findButton, version, run;
	let adds = {}, cards = {};

	function find() {
		const args = (only.value ? ['--driver', only.value] : []).concat(filter.value.trim() ? ['--args', filter.value.trim()] : []);

		Radios.message = 'Searching ...';
		startProgram('osmo-sdr-list', args).then(a => {
			if (a.ok) Radios.finding = a.started.child;
			else Radios.message = a.reason || a.error;
		});
	}

	function probe(r) {
		const busy = radioBusy(r);
		Radios.notes[r.id] = busy ? 'Not read: ' + busy : 'Reading ...';
		if (busy) { changed(); return; }
		startProgram('osmo-sdr-list', (r.clock ? ['--clock-source', r.clock] : []).concat(['--probe', r.driver, r.args || ''])).then(a => {
			if (a.ok) Radios.probing[a.started.child] = r.id;
			else Radios.notes[r.id] = 'Not read: ' + (a.reason || a.error);
			changed();
		});
	}

	/* A text input that keeps its value in the member key of a radio */
	function textInput(r, key, attrs) {
		const input = el('input', Object.assign({ type: 'text', 'data-key': key, onchange: () => { const old = r[key]; r[key] = input.value.trim(); saveRadios(); applyLive(r, key, old); } }, attrs));

		input.value = r[key] || '';
		return input;
	}

	/* The device arguments; what was read belongs to the device named before */
	function argsInput(r) {
		const input = textInput(r, 'args', { placeholder: 'the first device' });

		input.addEventListener('change', () => {
			if (r.args === argsRead) return;
			argsRead = r.args;
			delete r.parameters;
			Radios.notes[r.id] = '';
			Radios.version++;
			saveRadios();
			changed();
		});
		let argsRead = r.args || '';
		return input;
	}

	/* A select that keeps its value in the member key of a radio; choices are [value, text] */
	function choiceInput(r, key, choices) {
		const select = el('select', { 'data-key': key, onchange: () => { const old = r[key]; r[key] = select.value; saveRadios(); applyLive(r, key, old); } },
			choices.map(([value, text]) => el('option', { value: value }, text)));

		select.value = r[key] || '';
		return select;
	}

	/* The sample rate: typed as 480000, 480k or 1.92M, kept in S/s; a text that is no rate is marked and not kept */
	function rateInput(r) {
		const input = el('input', { type: 'text', 'data-key': 'rate', placeholder: 'chosen by the program', onchange: () => {
			const rate = parseRate(input.value);

			input.classList.toggle('invalid', rate === null);
			if (rate !== null) {
				input.value = rate;
				r.rate = rate;
				saveRadios();
			}
			changed();
		} });

		input.value = r.rate || '';
		return input;
	}

	/* A gain in dB; when the range of the device is known it is a number that stays in it */
	function gainInput(r, key, l) {
		if (!l || l.gain_min == null) return textInput(r, key, { placeholder: 'default' });
		const input = el('input', { type: 'number', 'data-key': key, min: l.gain_min, max: l.gain_max, step: l.gain_step || 'any', placeholder: 'default', onchange: () => {
			if (input.value !== '') input.value = String(Math.min(l.gain_max, Math.max(l.gain_min, Number(input.value))));
			const old = r[key];
			r[key] = input.value;
			saveRadios();
			applyLive(r, key, old);
		} });

		input.value = r[key] || '';
		return input;
	}

	/* An antenna; when those of the device are known, one of them */
	function antennaInput(r, key, l) {
		if (!l || !l.antennas.length) return textInput(r, key, { placeholder: 'default' });
		const names = l.antennas.includes(r[key]) || !r[key] ? l.antennas : l.antennas.concat([r[key]]);

		return choiceInput(r, key, [['', 'default']].concat(names.map(n => [n, l.antennas.includes(n) ? n : n + ' (not on the device)'])));
	}

	/* The clock source, one of those that the device has */
	function clockInput(r, sources) {
		const names = !r.clock || sources.includes(r.clock) ? sources : sources.concat([r.clock]);

		return choiceInput(r, 'clock', [['', 'default']].concat(names.map(n => [n, sources.includes(n) ? n : n + ' (not on the device)'])));
	}

	/* A field of a card: the input under its label and two lines of room for a hint */
	function field(text, input, hint) {
		return labelled(text, input, hint instanceof Node ? hint : el('span', { class: 'hint' }, hint || ''));
	}

	/* The group of one direction: the file, or gain and antenna with what the device has */
	function sideGroup(r, side) {
		const l = r.parameters ? r.parameters[side] : undefined;
		const fields = r.driver === 'file'
			? [field(side === 'rx' ? 'Receive from file' : 'Send to file', textInput(r, side + 'file'), side === 'rx' ? 'empty: nothing is received' : 'empty: nothing is sent')]
			: r.driver === 'rpitx' ? [el('p', { class: 'help' }, 'The level is an option of the program: --sdr-rpitx-drive 0 to 7, under More options.')]
			: [field('Gain (dB)', gainInput(r, side + 'gain', l), !l ? '' : l.gain_min == null ? 'range not told' : l.gain_min + ' to ' + l.gain_max + ' dB' + (l.gain_step ? ', step ' + l.gain_step : '')),
				field('Antenna', antennaInput(r, side + 'ant', l), l && l.antennas.length ? l.antennas.join(', ') : '')];

		return el('div', { class: 'group ' + side, 'data-group': side }, el('h3', {}, side === 'rx' ? 'Receive' : 'Transmit'), el('div', { class: 'fields' }, fields));
	}

	/* The card of one radio */
	function radioCard(r) {
		const file = r.driver === 'file';
		const probed = isLive(r) || r.driver === 'rtl';
		const duplex = radioDuplex(r);
		const told = r.driver === 'rtl' || r.driver === 'rpitx' || (r.parameters && r.parameters.duplex);
		const correction = choiceInput(r, 'correction', [['none', 'none']].concat(probed ? [['stored', 'stored measurement']] : [], [['ppm', 'typed ppm']]));
		const ppm = textInput(r, 'ppm', { class: 'ppm', placeholder: 'ppm', 'aria-label': 'Clock correction in ppm' });
		const correctionText = el('span', { class: 'hint' });
		const rateHint = el('span', { class: 'hint' });
		const useHint = el('span', { class: 'hint' });
		const stampHint = el('span', { class: 'hint' });
		const rate = rateInput(r);
		const stamps = choiceInput(r, 'timestamps', [['', 'default (on)'], ['1', 'on'], ['0', 'off']]);
		const clocks = (r.parameters && r.parameters.clock_sources) || [];
		const clockChoice = clockInput(r, clocks);
		const both = [field('Sample rate (S/s)', rate, rateHint)];
		const button = el('button', { onclick: () => probe(r) }, 'Read parameters');
		const state = el('span', { class: 'state', 'data-state': 'parameters' });
		const failed = el('p', { class: 'bad', 'data-state': 'failed', hidden: true });
		const clock = isLive(r) ? el('p', { class: 'duplex', 'data-state': 'clock' }) : null;
		const rx = sideGroup(r, 'rx'), tx = sideGroup(r, 'tx');
		const live = file ? null : el('p', { class: 'duplex', 'data-state': 'live' });

		correction.value = correctionOf(r);
		if (!file) both.push(el('div', { class: 'field' }, el('span', { class: 'caption' }, 'Clock correction'), el('div', { class: 'pair' }, correction, ppm), correctionText));
		if (isLive(r) && duplex === 'full') both.push(field('Use for', choiceInput(r, 'use', [['', 'RX and TX'], ['rx', 'RX only'], ['tx', 'TX only']]), useHint));
		/* before the parameters are read these two are there, but give no choice, so that nothing moves later */
		if (isLive(r) && (!r.parameters || clocks.length || r.clock)) both.push(field('Clock source', clockChoice, r.parameters ? 'default: the device\'s choice, mostly internal' : 'known when the parameters are read'));
		if (stampsOffered(r) || (isLive(r) && !r.parameters)) both.push(field('TX time stamps', stamps, stampHint));

		const node = el('section', { class: 'card radio', 'data-radio': r.id },
			el('div', { class: 'card-head' },
				labelled('Name', textInput(r, 'name'), null, 'name'),
				el('div', { class: 'field' }, el('span', { class: 'caption' }, 'Driver'),
					el('span', { class: 'fixed' }, DRIVERS[r.driver] + (CONNECTIONS[r.connection] ? ', ' + CONNECTIONS[r.connection] : ''))),
				!probed ? null : [labelled('Device arguments', argsInput(r), null, 'args'), button, state],
				el('button', { class: 'danger last', onclick: () => { Radios.list = Radios.list.filter(x => x !== r); saveRadios(); } }, 'Remove'),
				file ? null : el('p', { class: 'duplex', 'data-state': 'duplex' }, (told ? DUPLEX_WORDS[duplex] : '') + (r.driver === 'rpitx' ? '; the program corrects the carrier by the NTP time of the computer' : '')), clock, live),
			failed,
			el('div', { class: 'groups' },
				el('div', { class: 'group both', 'data-group': 'both' }, el('h3', {}, file || duplex === 'full' || duplex === 'half' ? 'Both directions' : 'Radio'), el('div', { class: 'fields' }, both)),
				rx, tx),
			labelled('More options', textInput(r, 'more', { placeholder: 'as on the command line, for example --sdr-bandwidth 2000000' }), null, 'wide'));

		function update() {
			const busy = Object.values(Radios.probing).includes(r.id);
			const note = Radios.notes[r.id] || '';
			const ranges = rateRanges(r);
			const has = radioDirections(r);

			button.disabled = busy || !App.connected;
			setText(state, busy || note === 'Reading ...' ? 'Reading ...' : note ? 'Not read' : r.parameters ? 'Read ' + ageText(r.parameters.at * 1000) : 'Not read yet');
			state.title = r.parameters ? when(r.parameters.at) : '';
			if (clock) {
				const c = radioClock(r);
				setText(clock, radioClockText(r));
				clock.classList.toggle('bad', !!c && c.reference === 'unlocked');
			}
			if (live) {
				const user = radioUser(r), said = Radios.live[r.id];
				if (!user) delete Radios.live[r.id];
				setText(live, user ? 'In use by ' + user.program + '; gain, antenna and typed ppm are changed at once' + (said ? '. ' + said.text : '') : 'Not in use');
				live.classList.toggle('bad', !!user && !!said && !said.ok);
			}
			failed.hidden = !note.startsWith('Not read');
			setText(failed, note.startsWith('Not read') ? note : '');
			if (rate.classList.contains('invalid')) {
				setText(rateHint, 'Not a sample rate: 480000, 480k or 1.92M');
				rateHint.className = 'hint bad';
			} else {
				const outside = r.rate && ranges && !rateFits(r, Number(r.rate));
				setText(rateHint, (r.rate ? rateText(Number(r.rate)) : '') + (r.rate && ranges ? (outside ? ', outside ' : ', device ') : '') + ranges);
				rateHint.className = 'hint' + (outside ? ' bad' : '');
			}
			rx.classList.toggle('unused', !file && !has.rx);
			tx.classList.toggle('unused', !file && !has.tx);
			ppm.hidden = correction.value !== 'ppm';
			setText(correctionText, probed || correction.value === 'ppm' ? correctionHint(r, correction.value) : '');
			stamps.disabled = !r.parameters || duplex !== 'full' || !!r.use;
			clockChoice.disabled = !r.parameters && !r.clock;
			setText(useHint, r.use === 'rx' ? 'the transmitter stays closed' : r.use === 'tx' ? 'the receiver stays closed' : 'a program opens what it needs');
			setText(stampHint, !r.parameters ? 'known when the parameters are read' : !has.tx ? 'only for sending' : stamps.disabled ? 'off: they need the receive stream as clock'
				: r.parameters && r.parameters.time_stamps === null ? 'used if the radio gives them' : 'sending timed by the radio\'s clock');
		}

		return { node: node, update: update };
	}

	return {
		show(main) {
			const argsHelp = el('p', { class: 'help two' }, ARGS_HELP.uhd);
			const driver = el('select', { onchange: () => setText(argsHelp, ARGS_HELP[driver.value]) }, Object.entries(DRIVERS).map(([k, v]) => el('option', { value: k }, v)));
			const args = el('input', { type: 'text', placeholder: 'device arguments, may stay empty' });

			adds = {};
			cards = {};
			version = Radios.version;
			only = el('select', {}, el('option', { value: '' }, 'all drivers'), ['uhd', 'soapy', 'rtl'].map(d => el('option', { value: d }, DRIVERS[d])));
			filter = el('input', { type: 'text', placeholder: 'all devices, or driver=... serial=...' });
			findButton = el('button', { class: 'primary', onclick: find }, 'Find devices');
			message = el('span', { class: 'state' });
			found = keyedTable(['Device', 'Driver', 'Connection', 'Arguments', ''], { Arguments: 'wrap mono' });
			picked = el('div', { class: 'cards' });
			run = runCard();
			none = el('p', { class: 'help' }, 'No radio is picked yet. Find devices above, or add one by hand.');
			main.append(
				el('p', { class: 'steps' }, 'Pick the radios here, set them up and start them. Page 2 checks a running radio, page 3 chooses what uses it.'),
				el('div', { class: 'split' },
					card('Find devices',
						el('div', { class: 'row' }, labelled('Search with', only), labelled('Only', filter, null, 'grow'), findButton),
						el('p', { class: 'help' }, 'The search asks each driver for its list and opens no device. ', message),
						found.node),
					card('Add by hand',
						el('div', { class: 'row' }, labelled('Driver', driver), labelled('Arguments', args, null, 'grow'),
							el('button', { onclick: () => { addRadio(driver.value, args.value.trim()); args.value = ''; } }, 'Add')),
						argsHelp)),
				el('h2', {}, 'Radios picked'),
				el('p', { class: 'help' }, 'An empty field leaves the choice to the device and the program. "Read parameters" opens the radio for a moment, no program may use it meanwhile; then its gain range, antennas and sample rates are shown here.'),
				none, picked, run.node);
		},
		update() {
			const child = Radios.finding && App.children.find(c => c.child === Radios.finding);

			if (child && child.state === 'ended') {
				Radios.finding = 0;
				takeFound(child);
			}
			for (const [number, id] of Object.entries(Radios.probing)) {
				const c = App.children.find(x => String(x.child) === number);
				if (c && c.state !== 'ended') continue;
				delete Radios.probing[number];
				if (c) takeProbe(c, id);
			}
			if (version !== Radios.version) {
				version = Radios.version;
				cards = {};
				picked.replaceChildren();
			}
			findButton.disabled = !!Radios.finding || !App.connected;
			setText(message, Radios.message);
			const devices = Radios.found || [];
			found.node.hidden = !devices.length;
			found.update(devices.map((d, i) => String(i)), key => {
				const d = devices[Number(key)];
				const k = key + d.driver + d.args;
				if (!adds[k]) adds[k] = el('button', { onclick: () => addRadio(d.driver, d.args, d.label, d.connection) }, 'Add');
				return [d.label, DRIVERS[d.driver] || d.driver, CONNECTIONS[d.connection] || '', d.args, adds[k]];
			});
			none.hidden = Radios.list.length > 0;
			run.update();
			for (const r of Radios.list) {
				if (!cards[r.id]) {
					cards[r.id] = radioCard(r);
					picked.append(cards[r.id].node);
				}
				cards[r.id].update();
			}
			for (const id of Object.keys(cards)) {
				if (!Radios.list.some(r => String(r.id) === id)) { cards[id].node.remove(); delete cards[id]; }
			}
		},
	};
})();
