/* Page 1, Radios: the devices that are found, the radios picked and their settings */
'use strict';

const DRIVERS = {
	uhd: 'UHD device',
	soapy: 'SoapySDR device',
	rtl: 'RTL-SDR, receive only',
	file: 'IQ file',
};

/* The radios the user has picked: { id, name, driver, args, rxfile, txfile, rate, rxgain, txgain, rxant, txant, ppm, more } */
const Radios = {
	list: load('radios', []),
	found: null,		/* devices of the last search, null: none yet */
	finding: 0,		/* the child that searches now */
	message: '',
};

function saveRadios() {
	save('radios', Radios.list);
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

/* The search has ended: its last line of JSON is the list */
function takeFound(child) {
	request(BRIDGE, { op: 'output', child: child.child }).then(a => {
		const line = plain(a.text || '').split('\n').reverse().find(l => l.startsWith('{"devices"'));

		try {
			Radios.found = JSON.parse(line).devices;
			Radios.message = Radios.found.length ? '' : 'No device found.';
		} catch (e) {
			Radios.found = [];
			Radios.message = 'The search has failed: ' + (child.code === 127 ? 'osmo-sdr-list is not installed.' : 'exit code ' + child.code);
		}
		request(BRIDGE, { op: 'forget', child: child.child });
		changed();
	});
}

App.pages.radios = (() => {
	let found, picked, filter, message, findButton;
	const inputs = {};

	function find() {
		const args = filter.value.trim() ? ['--args', filter.value.trim()] : [];

		Radios.message = 'Searching ...';
		startProgram('osmo-sdr-list', args).then(a => {
			if (a.ok) Radios.finding = a.started.child;
			else Radios.message = a.reason || a.error;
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

	function pickedCells(r) {
		const k = r.id + '.remove';
		if (!inputs[k]) inputs[k] = el('button', { onclick: () => { Radios.list = Radios.list.filter(x => x !== r); saveRadios(); } }, 'Remove');
		if (!inputs[r.id + '.device']) {
			inputs[r.id + '.device'] = r.driver === 'file'
				? el('div', { class: 'row' }, el('label', {}, 'receive from', field(r, 'rxfile', '')), el('label', {}, 'send to', field(r, 'txfile', '')))
				: field(r, 'args', '');
		}
		return [field(r, 'name', ''), DRIVERS[r.driver], inputs[r.id + '.device'], field(r, 'rate'), field(r, 'rxgain'), field(r, 'txgain'),
			field(r, 'rxant'), field(r, 'txant'), field(r, 'ppm'), field(r, 'more', ''), inputs[k]];
	}

	return {
		show(main) {
			const driver = el('select', {}, Object.entries(DRIVERS).map(([k, v]) => el('option', { value: k }, v)));
			const args = el('input', { type: 'text', placeholder: 'device arguments, may stay empty' });

			filter = el('input', { type: 'text', placeholder: 'all drivers' });
			findButton = el('button', { class: 'primary', onclick: find }, 'Find devices');
			message = el('span', { class: 'state' });
			found = keyedTable(['Device', 'Arguments', '']);
			picked = keyedTable(['Name', 'Driver', 'Device arguments / files', 'Rate (S/s)', 'RX gain (dB)', 'TX gain (dB)', 'RX antenna', 'TX antenna', 'ppm', 'More options', '']);
			main.append(
				el('p', { class: 'steps' }, 'Pick the radios here, check them on page 2, then choose on page 3 what runs on them.'),
				el('h2', {}, 'Devices found'),
				el('div', { class: 'row' }, el('label', {}, 'Only (SoapySDR arguments, e.g. driver=rtlsdr)', filter), findButton, message),
				el('p', { class: 'help' }, 'The search asks SoapySDR and opens no device. A UHD device, an RTL-SDR on its own driver and an IQ file are added by hand below.'),
				found.node,
				el('h2', {}, 'Add by hand'),
				el('div', { class: 'row' }, el('label', {}, 'Driver', driver), el('label', {}, 'Arguments', args),
					el('button', { onclick: () => { addRadio(driver.value, args.value); args.value = ''; } }, 'Add')),
				el('h2', {}, 'Radios picked'),
				el('p', { class: 'help' }, 'An empty field leaves the choice to the device and the program. Gain range and antennas of a radio are known once a program runs on it: see page 2.'),
				picked.node);
		},
		update() {
			const child = Radios.finding && App.children.find(c => c.child === Radios.finding);

			if (child && child.state === 'ended') {
				Radios.finding = 0;
				takeFound(child);
			}
			findButton.disabled = !!Radios.finding || !App.connected;
			setText(message, Radios.message);
			const devices = Radios.found || [];
			found.update(devices.map((d, i) => String(i)), key => {
				const d = devices[Number(key)];
				if (!inputs['found.' + key + d.args])
					inputs['found.' + key + d.args] = el('button', { onclick: () => addRadio('soapy', d.args, d.label) }, 'Add');
				return [d.label, d.args, inputs['found.' + key + d.args]];
			});
			picked.update(Radios.list.map(r => String(r.id)), key => pickedCells(Radios.list.find(r => String(r.id) === key)));
		},
	};
})();
