/* Page 1, Radios: the devices that are found, the radios picked, their limits and settings */
'use strict';

const DRIVERS = {
	uhd: 'UHD device',
	soapy: 'SoapySDR device',
	rtl: 'RTL-SDR, receive only',
	file: 'IQ file',
};

/* The radios the user has picked, kept by the bridge in its file:
 * { id, name, driver, args, rxfile, txfile, rate, rxgain, txgain, rxant, txant, ppm, more,
 *   limits: { at, rx, tx, clock_sources } } with rx and tx as osmo-sdr-list --probe gives them */
const Radios = {
	list: [],
	loaded: false,		/* the bridge has told its list */
	version: 0,		/* counts the lists that came from the bridge and differ from this one */
	found: null,		/* devices of the last search, null: none yet */
	finding: 0,		/* the child that searches now */
	probing: {},		/* child number -> id of the radio whose limits it reads */
	notes: {},		/* id of a radio -> what the last reading of its limits said */
	message: '',
};

/* The list of the bridge, at the start and when another browser has changed it */
App.bridgeEvents.radios = m => {
	if (Radios.loaded && JSON.stringify(m.radios) === JSON.stringify(Radios.list)) return;
	Radios.list = m.radios;
	Radios.loaded = true;
	Radios.version++;
};

function saveRadios() {
	request(BRIDGE, { op: 'radios_save', radios: Radios.list }).then(a => {
		Radios.message = a.ok ? '' : 'The radios are not kept: ' + (a.reason || a.error);
	});
	changed();
}

/* The options that select a radio and set it up, as every program takes them */
function radioArgs(r) {
	const a = [];
	const opt = (name, value) => { if (value !== undefined && value !== null && String(value).trim() !== '') a.push(name, String(value).trim()); };

	if (r.driver === 'uhd') { a.push('--sdr-uhd'); opt('--sdr-device-args', r.args); }
	if (r.driver === 'soapy') { a.push('--sdr-soapy'); opt('--sdr-device-args', r.args); }
	if (r.driver === 'rtl') { a.push('--sdr-rx-rtl'); opt('--sdr-rx-device-args', r.args); }
	if (r.driver === 'file') { opt('--sdr-rx-file', r.rxfile); opt('--sdr-tx-file', r.txfile); }
	opt('--sdr-samplerate', r.rate);
	if (r.driver !== 'file') {
		opt('--sdr-rx-gain', r.rxgain);
		opt('--sdr-tx-gain', r.txgain);
		opt('--sdr-rx-antenna', r.rxant);
		opt('--sdr-tx-antenna', r.txant);
		opt('--sdr-ppm', r.ppm);
	}
	return a.concat((r.more || '').trim().split(/\s+/).filter(w => w));
}

/* A select of the picked radios */
function radioSelect() {
	const select = el('select', {});

	return {
		node: select,
		value: () => Radios.list.find(r => String(r.id) === select.value),
		update: () => {
			const want = Radios.list.map(r => r.id + '\t' + r.name).join('\n');
			if (select.dataset.shown === want) return;
			const keep = select.value;
			select.dataset.shown = want;
			select.replaceChildren(...Radios.list.map(r => el('option', { value: r.id }, r.name)));
			if (Radios.list.some(r => String(r.id) === keep)) select.value = keep;
		},
	};
}

function addRadio(driver, args, name) {
	const id = Radios.list.reduce((m, r) => Math.max(m, r.id), 0) + 1;

	Radios.list.push({ id: id, name: name || DRIVERS[driver] + ' ' + id, driver: driver, args: args || '', rxfile: '', txfile: '', rate: '', rxgain: '', txgain: '', rxant: '', txant: '', ppm: '' });
	saveRadios();
}

/* The socket that a program names with --sdr-backend to take its samples from this shared receiver */
function backendSocket(prog) {
	return valueOf(prog, 'client', 'socket') || '@osmocom-sdr-backend';
}

/* The line of JSON that osmo-sdr-list has written last, parsed, or null */
function listOutput(text, member) {
	const line = plain(text || '').split('\n').reverse().find(l => l.startsWith('{"' + member + '"'));

	try { return JSON.parse(line); } catch (e) { return null; }
}

/* The search has ended: its last line of JSON is the list */
function takeFound(child) {
	request(BRIDGE, { op: 'output', child: child.child }).then(a => {
		const out = listOutput(a.text, 'devices');

		if (out) {
			Radios.found = out.devices;
			Radios.message = out.devices.length ? '' : 'No device found.';
		} else {
			Radios.found = [];
			Radios.message = 'The search has failed: ' + (child.code === 127 ? 'osmo-sdr-list is not installed.' : 'exit code ' + child.code);
		}
		request(BRIDGE, { op: 'forget', child: child.child });
		changed();
	});
}

/* A reading of limits has ended: they go into the radio, or the note says why not */
function takeProbe(child, id) {
	request(BRIDGE, { op: 'output', child: child.child }).then(a => {
		const out = listOutput(a.text, 'probe');
		const r = Radios.list.find(x => x.id === id);
		const last = plain(a.text || '').trim().split('\n').pop();

		if (r && out) {
			r.limits = { at: Math.floor(Date.now() / 1000), rx: out.probe.rx, tx: out.probe.tx, clock_sources: out.probe.clock_sources };
			for (const [side, gain, ant] of [['rx', 'rxgain', 'rxant'], ['tx', 'txgain', 'txant']]) {
				const l = r.limits[side];
				if (!l) continue;
				if (r[gain] !== '' && l.gain_min != null && isFinite(Number(r[gain]))) r[gain] = String(Math.min(l.gain_max, Math.max(l.gain_min, Number(r[gain]))));
			}
			Radios.notes[id] = '';
			Radios.version++;
			saveRadios();
		} else if (r) {
			Radios.notes[id] = 'Not read: ' + (child.code === 127 ? 'osmo-sdr-list is not installed.' : (last || 'exit code ' + child.code));
		}
		request(BRIDGE, { op: 'forget', child: child.child });
		changed();
	});
}

/* A sample rate with its unit */
function rateText(rate) {
	return rate >= 1e6 ? Number((rate / 1e6).toFixed(3)) + ' MS/s' : Number((rate / 1e3).toFixed(2)) + ' kS/s';
}

/* What is known of one direction of a radio, in words */
function limitsText(name, l) {
	if (!l) return name + ': none';
	const parts = [];
	if (l.gain_min != null) parts.push('gain ' + l.gain_min + ' to ' + l.gain_max + ' dB');
	if (l.antennas.length) parts.push('antennas ' + l.antennas.join(', '));
	if (l.rates.length) parts.push('rate ' + rateText(Math.min(...l.rates.map(r => r[0]))) + ' to ' + rateText(Math.max(...l.rates.map(r => r[1]))));
	return name + ': ' + (parts.join('; ') || 'nothing told');
}

App.pages.radios = (() => {
	let found, picked, filter, only, message, findButton, version;
	let inputs = {};

	function find() {
		const args = (only.value ? ['--driver', only.value] : []).concat(filter.value.trim() ? ['--args', filter.value.trim()] : []);

		Radios.message = 'Searching ...';
		startProgram('osmo-sdr-list', args).then(a => {
			if (a.ok) Radios.finding = a.started.child;
			else Radios.message = a.reason || a.error;
		});
	}

	function probe(r) {
		Radios.notes[r.id] = 'Reading ...';
		startProgram('osmo-sdr-list', ['--probe', r.driver, r.args || '']).then(a => {
			if (a.ok) Radios.probing[a.started.child] = r.id;
			else Radios.notes[r.id] = 'Not read: ' + (a.reason || a.error);
			changed();
		});
	}

	function field(r, key, cls) {
		const k = r.id + '.' + key;
		if (!inputs[k]) {
			inputs[k] = el('input', { type: 'text', class: cls || 'narrow', onchange: () => { r[key] = inputs[k].value; saveRadios(); } });
			inputs[k].value = r[key] || '';
		}
		return inputs[k];
	}

	/* A gain within the limits that were read: a number that stays in its range */
	function gainField(r, key, side) {
		const k = r.id + '.' + key;
		const l = r.limits ? r.limits[side] : undefined;

		if (l === undefined || (l && l.gain_min == null)) return field(r, key);
		if (!inputs[k]) {
			if (!l) {
				inputs[k] = el('input', { type: 'text', class: 'narrow', disabled: true, placeholder: 'none' });
				return inputs[k];
			}
			inputs[k] = el('input', { type: 'number', class: 'narrow', min: l.gain_min, max: l.gain_max, step: l.gain_step || 'any',
				placeholder: l.gain_min + ' to ' + l.gain_max, title: l.gain_min + ' to ' + l.gain_max + ' dB',
				onchange: () => {
					const i = inputs[k];
					if (i.value !== '') i.value = String(Math.min(l.gain_max, Math.max(l.gain_min, Number(i.value))));
					r[key] = i.value;
					saveRadios();
				} });
			inputs[k].value = r[key] || '';
		}
		return inputs[k];
	}

	/* An antenna out of those that were read: a list, the first entry leaves the choice to the device */
	function antennaField(r, key, side) {
		const k = r.id + '.' + key;
		const l = r.limits ? r.limits[side] : undefined;

		if (l === undefined || (l && !l.antennas.length)) return field(r, key);
		if (!inputs[k]) {
			if (!l) {
				inputs[k] = el('input', { type: 'text', class: 'narrow', disabled: true, placeholder: 'none' });
				return inputs[k];
			}
			const names = l.antennas.includes(r[key]) || !r[key] ? l.antennas : l.antennas.concat([r[key]]);
			inputs[k] = el('select', { onchange: () => { r[key] = inputs[k].value; saveRadios(); } },
				el('option', { value: '' }, 'device\'s choice'),
				names.map(n => el('option', { value: n }, l.antennas.includes(n) ? n : n + ' (not on the device)')));
			inputs[k].value = r[key] || '';
		}
		return inputs[k];
	}

	function limitsCell(r) {
		const k = r.id + '.limits';
		if (!inputs[k]) {
			const button = el('button', { onclick: () => probe(r) }, 'Read the radio\'s limits');
			const note = el('div', { class: 'help' });
			inputs[k] = el('div', { class: 'limits' }, button, note);
			inputs[k].button = button;
			inputs[k].note = note;
		}
		const busy = Object.values(Radios.probing).includes(r.id);
		const l = r.limits;
		inputs[k].button.disabled = busy || !App.connected;
		setText(inputs[k].note, Radios.notes[r.id] || (l
			? limitsText('RX', l.rx) + '\n' + limitsText('TX', l.tx)
				+ (l.clock_sources.length ? '\nClock: ' + l.clock_sources.join(', ') : '') + '\nRead ' + when(l.at)
			: 'Not read yet: gains and antennas are free text.'));
		return inputs[k];
	}

	function pickedCells(r) {
		const k = r.id + '.remove';
		if (!inputs[k]) inputs[k] = el('button', { onclick: () => { Radios.list = Radios.list.filter(x => x !== r); saveRadios(); } }, 'Remove');
		if (!inputs[r.id + '.device']) {
			inputs[r.id + '.device'] = r.driver === 'file'
				? el('div', { class: 'row' }, el('label', {}, 'receive from', field(r, 'rxfile', '')), el('label', {}, 'send to', field(r, 'txfile', '')))
				: field(r, 'args', '');
		}
		return [field(r, 'name', ''), DRIVERS[r.driver], inputs[r.id + '.device'], field(r, 'rate'),
			gainField(r, 'rxgain', 'rx'), gainField(r, 'txgain', 'tx'), antennaField(r, 'rxant', 'rx'), antennaField(r, 'txant', 'tx'),
			field(r, 'ppm'), field(r, 'more', ''), r.driver === 'file' ? '' : limitsCell(r), inputs[k]];
	}

	return {
		show(main) {
			const driver = el('select', {}, Object.entries(DRIVERS).map(([k, v]) => el('option', { value: k }, v)));
			const args = el('input', { type: 'text', placeholder: 'device arguments, may stay empty' });

			inputs = {};
			version = Radios.version;
			only = el('select', {}, el('option', { value: '' }, 'all drivers'), ['uhd', 'soapy', 'rtl'].map(d => el('option', { value: d }, DRIVERS[d])));
			filter = el('input', { type: 'text', placeholder: 'all devices' });
			findButton = el('button', { class: 'primary', onclick: find }, 'Find devices');
			message = el('span', { class: 'state' });
			found = keyedTable(['Device', 'Driver', 'Connection', 'Arguments', '']);
			picked = keyedTable(['Name', 'Driver', 'Device arguments / files', 'Rate, RX and TX (S/s)', 'RX gain (dB)', 'TX gain (dB)', 'RX antenna', 'TX antenna', 'ppm', 'More options', 'Limits', '']);
			main.append(
				el('p', { class: 'steps' }, 'Pick the radios here, check them on page 2, then choose on page 3 what runs on them.'),
				el('h2', {}, 'Devices found'),
				el('div', { class: 'row' }, el('label', {}, 'Search with', only), el('label', {}, 'Only (the driver\'s arguments, e.g. driver=rtlsdr or serial=...)', filter), findButton, message),
				el('p', { class: 'help' }, 'The search asks each driver for its list and opens no device. An IQ file, or a device the search does not find, is added by hand below.'),
				found.node,
				el('h2', {}, 'Add by hand'),
				el('div', { class: 'row' }, el('label', {}, 'Driver', driver), el('label', {}, 'Arguments', args),
					el('button', { onclick: () => { addRadio(driver.value, args.value); args.value = ''; } }, 'Add')),
				el('h2', {}, 'Radios picked'),
				el('p', { class: 'help' }, 'An empty field leaves the choice to the device and the program. "Read the radio\'s limits" opens the radio for a moment (no program may use it meanwhile) and then offers its gain range and antennas here. The radios are kept in a file of the bridge.'),
				picked.node);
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
				inputs = {};
			}
			findButton.disabled = !!Radios.finding || !App.connected;
			setText(message, Radios.message);
			const devices = Radios.found || [];
			found.update(devices.map((d, i) => String(i)), key => {
				const d = devices[Number(key)];
				const k = 'found.' + key + d.driver + d.args;
				if (!inputs[k]) inputs[k] = el('button', { onclick: () => addRadio(d.driver, d.args, d.label) }, 'Add');
				return [d.label, DRIVERS[d.driver] || d.driver, { usb: 'USB', network: 'network', local: 'on the radio' }[d.connection] || '', d.args, inputs[k]];
			});
			picked.update(Radios.list.map(r => String(r.id)), key => pickedCells(Radios.list.find(r => String(r.id) === key)));
		},
	};
})();
