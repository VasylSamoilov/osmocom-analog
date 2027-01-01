/* The FM radio page: the stations a broadcast program receives and sends, RDS, the audio */
'use strict';

/* The interpolation between samples: a low-pass of FOLLOW_TAPS samples at FOLLOW_PHASES places between
 * two samples. It is flat to 0.375 of the sample rate and 90 dB down from 0.625 of it on. */
const FOLLOW_TAPS = 32, FOLLOW_PHASES = 512;
const FOLLOW_TABLE = (() => {
	const beta = 9;		/* of the Kaiser window */
	const table = new Float32Array((FOLLOW_PHASES + 1) * FOLLOW_TAPS);
	const bessel = x => { let sum = 1, term = 1; for (let k = 1; term > sum * 1e-12; k++) { term *= (x / 2 / k) ** 2; sum += term; } return sum; };

	for (let p = 0; p <= FOLLOW_PHASES; p++) {
		let sum = 0;
		for (let t = 0; t < FOLLOW_TAPS; t++) {
			const x = t - FOLLOW_TAPS / 2 + 1 - p / FOLLOW_PHASES;	/* distance from the wanted place in samples */
			const w = 1 - (x / (FOLLOW_TAPS / 2)) ** 2;
			const h = (x === 0 ? 1 : Math.sin(Math.PI * x) / (Math.PI * x)) * (w > 0 ? bessel(beta * Math.sqrt(w)) : 1) / bessel(beta);
			table[p * FOLLOW_TAPS + t] = h;
			sum += h;
		}
		for (let t = 0; t < FOLLOW_TAPS; t++) table[p * FOLLOW_TAPS + t] /= sum;
	}
	return table;
})();

/* Fits audio that comes at the clock of the radio to the clock of the sound card: it is played faster
 * or slower by at most 500 ppm, so that the time kept ahead of the player stays at lead seconds. The
 * place between two samples goes on from one call to the next, so the pieces join without a step. */
function rateFollower(rate, channels, lead) {
	const LIMIT = 500e-6;
	const GAIN = 0.01, DRIFT_GAIN = GAIN * GAIN / 4;	/* per second, per second squared: settles in some minutes without overshoot */
	const SMOOTH = 10;	/* seconds over which the time ahead is averaged */
	let past = Array.from({ length: channels }, () => new Float32Array(FOLLOW_TAPS));
	let place = 0;		/* of the next sample to make, in samples from the first one of past */
	let error = 0, drift = 0, speed = 0;

	return {
		channels: channels,
		speed: () => speed,	/* 1e-6: one ppm faster */
		/* The samples to play for these interleaved ones, one array per channel; ahead is the time (s) still to be played */
		next: (frames, ahead) => {
			const n = frames.length / channels, t = n / rate;

			error += (ahead - lead - error) * Math.min(1, t / SMOOTH);
			drift = Math.max(-LIMIT, Math.min(LIMIT, drift + error * DRIFT_GAIN * t));
			speed = Math.max(-LIMIT, Math.min(LIMIT, drift + error * GAIN));
			const step = 1 + speed, count = Math.max(0, Math.ceil((n - place) / step));
			const taps = FOLLOW_TAPS, phases = FOLLOW_PHASES, table = FOLLOW_TABLE;
			const made = past.map((before, c) => {
				const all = new Float32Array(taps + n);
				const out = new Float32Array(count);
				all.set(before);
				for (let i = 0; i < n; i++) all[taps + i] = frames[i * channels + c];
				for (let i = 0; i < count; i++) {
					const at = place + i * step, first = Math.floor(at);
					const phase = (at - first) * phases, p = Math.floor(phase), part = phase - p;
					let k = p * taps, sum = 0;
					for (let j = 0; j < taps; j++, k++) sum += all[first + j] * (table[k] + part * (table[k + taps] - table[k]));
					out[i] = sum;
				}
				past[c] = all.slice(n);
				return out;
			});
			place += count * step - n;
			return made;
		},
	};
}

/* The received audio of one station, played through Web Audio with a short buffer in front */
function audioPlayer() {
	const meterL = el('div', { class: 'meter' }, el('div', {}));
	const meterR = el('div', { class: 'meter' }, el('div', {}));
	const state = el('span', { class: 'state' }, 'off');
	const button = el('button', {}, 'Listen');
	const lead = 0.25;	/* seconds of audio kept ahead of the player */
	let context = null, handle = null, next = 0, held = null, chunks = 0, gaps = 0, follower = null;

	/* The peak of one channel of a chunk as the width of its meter, 0 dBFS is full */
	function meter(node, frames, channels, which) {
		let peak = 0;
		for (let i = which; i < frames.length; i += channels) peak = Math.max(peak, Math.abs(frames[i]));
		const db = peak > 0 ? 20 * Math.log10(peak) : -60;
		node.firstChild.style.width = Math.max(0, Math.min(100, (db + 60) / 60 * 100)) + '%';
	}

	function onFrames(frames, channels, stream) {
		const n = frames.length / channels;
		if (!context || !n) return;
		if (next < context.currentTime + 0.02 || next > context.currentTime + 2) {
			if (chunks) gaps++;
			next = Math.round((context.currentTime + lead) * stream.rate) / stream.rate;
		}
		if (!follower || follower.channels !== channels) follower = rateFollower(stream.rate, channels, lead);
		const samples = follower.next(frames, next - context.currentTime);
		if (samples[0].length) {
			const buffer = context.createBuffer(channels, samples[0].length, stream.rate);
			samples.forEach((s, c) => buffer.getChannelData(c).set(s));
			const source = context.createBufferSource();
			source.buffer = buffer;
			source.connect(context.destination);
			source.start(next);
			next = Math.round(next * stream.rate + samples[0].length) / stream.rate;
		}
		chunks++;
		meter(meterL, frames, channels, 0);
		meter(meterR, frames, channels, channels > 1 ? 1 : 0);
		setText(state, stream.rate + ' Hz, ' + (channels > 1 ? 'two channels' : 'one channel') + ', ' + Math.round((next - context.currentTime) * 1000) + ' ms ahead, ' + gaps + ' gaps');
	}

	function stop() {
		dropStream(handle);
		handle = null;
		held = null;
		if (context) context.close();
		context = null;
		setText(button, 'Listen');
		setText(state, 'off');
		meterL.firstChild.style.width = '0';
		meterR.firstChild.style.width = '0';
	}

	function start(name, addr) {
		const meta = metaOf(App.programs[name], addr.slice(0, addr.lastIndexOf('.')), 'streams', 'audio');
		stop();
		context = new AudioContext({ sampleRate: meta && meta.rate ? meta.rate : 48000 });
		chunks = 0;
		gaps = 0;
		next = 0;
		follower = null;
		held = name + ' ' + addr;
		handle = holdStream(name, addr, onFrames);
		setText(button, 'Stop listening');
		setText(state, 'waiting for audio');
	}

	return {
		node: el('div', { class: 'row' }, button, el('div', { class: 'meters' }, meterL, meterR), state),
		start: start,
		bind: (name, addr) => { button.onclick = () => { if (held === name + ' ' + addr) stop(); else start(name, addr); }; },
		stop: stop,
		held: () => held,
	};
}

/* The streams of a call played at the same time, for Players */
function callPlayer(name, path, streams) {
	const sides = streams.map(() => audioPlayer());

	return {
		start: () => sides.forEach((s, i) => s.start(name, path + '.' + streams[i])),
		stop: () => sides.forEach(s => s.stop()),
		held: () => sides[0].held(),
	};
}

/* The audio players of the received stations and of calls. They belong to no page, so the sound goes on while
 * another page is shown; the header has a button to stop each one. */
const Players = {
	all: {},	/* program and address of the audio -> { program, path, player, label } */

	/* The player of a station, the one that already plays if there is one */
	of(name, path) {
		const key = name + ' ' + path;

		if (!this.all[key]) {
			this.all[key] = { program: name, path: path, player: audioPlayer(), stopper: null, label: prog => mhz(prog.values[path + '/receiver.freq']) };
			this.all[key].player.bind(name, path + '/receiver.audio');
		}
		return this.all[key].player;
	},

	/* The player of a call, of both sides if streams names no others */
	ofCall(name, path, streams) {
		const key = name + ' ' + path;

		if (!this.all[key]) this.all[key] = { program: name, path: path, player: callPlayer(name, path, streams || ['from_phone', 'to_phone']), stopper: null, label: () => 'call ' + path.slice(path.lastIndexOf('/') + 1) };
		return this.all[key].player;
	},

	/* Stop the players whose program or call has ended, and show the others in the header */
	update() {
		for (const [key, p] of Object.entries(this.all)) {
			const prog = App.programs[p.program], gone = !prog || !prog.components[p.path];

			if (p.player.held() && gone) p.player.stop();
			if (!p.player.held()) {
				if (p.stopper) p.stopper.remove();
				p.stopper = null;
				if (gone) delete this.all[key];
				continue;
			}
			if (!p.stopper) {
				p.stopper = el('button', { onclick: () => { p.player.stop(); this.update(); }, title: 'Stop the sound of ' + p.program + ' in this browser' });
				document.getElementById('playing').append(p.stopper);
			}
			setText(p.stopper, 'Mute ' + p.label(prog));
		}
	},
};

/* Another network of rds.networks (EON) */
function networkText(n) {
	return [(n.pi === '0000' ? 'announced without a station code' : n.pi) + (n.name ? ' ' + n.name : ''), n.pty != null ? 'type ' + n.pty : '', n.tp ? 'traffic programme' : '', n.ta ? 'announcement now' : '', n.af.join(', ')]
		.filter(x => x).join(', ');
}

/* The two traffic flags of a station: together they have the four meanings of EN 50067 table 8 */
function trafficText(tp, ta) {
	if (tp == null || ta == null) return '\u2013';
	if (tp) return ta ? 'traffic announcement now' : 'has traffic announcements, none now';
	return ta ? 'none here, another station has them' : 'no traffic announcements';
}

/* The service of traffic messages (RDS-TMC) that a station tells of; v gives a value of its component rds */
function trafficServiceText(v) {
	if (v('traffic_table') == null && v('traffic_encrypted') == null) return '\u2013';
	return [v('traffic_provider'), v('traffic_table') == null ? '' : 'location table ' + v('traffic_table') + (v('traffic_country') == null ? '' : ' of country ' + v('traffic_country').toString(16).toUpperCase()),
		(v('traffic_scope') || []).join(' and '), v('traffic_encrypted') ? 'locations are encrypted' : ''].filter(x => x).join(', ');
}

/* The optional contents of a traffic message: the meaning where there is one, else the code */
function trafficContents(m) {
	return m.contents.map(c => c.type === 'separator' ? '|' : c.type.replace(/_/g, ' ') + ' ' + (c.text == null ? 'code ' + c.code : c.text)).join('; ')
		+ (m.complete ? '' : (m.contents.length ? '; ' : '') + 'the rest is missing');
}

/* The traffic messages that the receiver of a station has told */
function trafficMessages(name, path) {
	const table = keyedTable(['Received', 'Event', 'Location', 'Table', 'Direction', 'Steps', 'Diversion', 'Duration', 'Contents'],
		{ Received: 'time', Event: 'num', Location: 'num', Table: 'num', Steps: 'num', Duration: 'num', Contents: 'words' });
	const node = el('details', { open: true }, el('summary', {}, 'Traffic messages'),
		el('p', { class: 'help' }, 'Events, locations and durations are codes of the standard (ISO 14819). The last ones are kept, also those of a station tuned to before.'), table.node);

	return {
		node: node,
		update: () => {
			const p = App.programs[name];
			const list = (p ? p.events : []).filter(e => e.addr === path + '/rds.traffic_received');

			node.hidden = !list.length;
			table.update(list.map(e => String(e.number)), k => {
				const e = list.find(x => String(x.number) === k), m = e.values;
				return [when(e.t), m.event === 2047 ? '2047 (cancels)' : m.event, m.location === 65535 && !m.encrypted ? 'all' : m.location + (m.encrypted ? ' (encrypted)' : ''),
					show(m.table), m.direction, m.extent, m.diversion ? 'yes' : 'no', show(m.duration), trafficContents(m)];
			});
		},
	};
}

/* What the AFC takes off; its measurement wavers with the audio and is among all values as afc_error */
function afcText(correction, freq) {
	if (typeof correction !== 'number') return '\u2013';
	return correction.toFixed(0) + ' Hz' + (freq ? ' (' + (correction / freq * 1e6).toFixed(1) + ' ppm)' : '') + ', corrected';
}

/* The frequency of a station, typed in MHz or moved by steps. A step counts from the frequency asked
 * for last, so that several quick ones add up while the radio still moves. */
function tuner(name, path) {
	const freq = () => { const p = App.programs[name]; return p ? p.values[path + '.freq'] : undefined; };
	const steps = [['5000', '5 kHz'], ['12500', '12.5 kHz'], ['25000', '25 kHz'], ['50000', '50 kHz'], ['100000', '100 kHz'], ['200000', '200 kHz'], ['1000000', '1 MHz']];
	const input = el('input', { type: 'text', inputmode: 'decimal' });
	const step = el('select', { onchange: () => save('radio.step', step.value) }, steps.map(s => el('option', { value: s[0] }, s[1])));
	const answer = el('span', { class: 'answer' });
	let wanted = null, asked = 0, edited = false;

	const tune = hz => {
		const mine = ++asked;
		edited = false;
		wanted = hz;
		request(name, { op: 'set', addr: path + '.freq', value: hz }).then(a => {
			if (mine !== asked) return;
			wanted = null;
			if (a.ok) setText(answer, ''); else showAnswer(answer, a);
			if (!a.ok) input.value = freq() / 1e6;
		});
	};
	const move = sign => { if (freq() != null) tune(Math.round((wanted == null ? freq() : wanted) + sign * Number(step.value))); };

	const value = n => { const p = App.programs[name]; return p ? p.values[path + '.' + n] : undefined; };
	const search = direction => {
		setText(answer, '');
		request(name, { op: 'do', addr: path + '.search', args: { direction: direction } }).then(a => { if (!a.ok) showAnswer(answer, a); });
	};
	const down = el('button', { onclick: () => search('down') }, 'Search down'), up = el('button', { onclick: () => search('up') }, 'Search up');
	const stop = el('button', { onclick: () => request(name, { op: 'do', addr: path + '.search_stop' }) }, 'Stop the search');
	let searchSeen;	/* number of the event that ended the last search shown; undefined: before the first look */

	/* The buttons of the search, and what a search without a station has ended with */
	const updateSearch = () => {
		const p = App.programs[name], can = !!p && !!metaOf(p, path, 'actions', 'search'), on = value('searching') === true;
		const last = p && p.events.filter(e => e.addr === path + '.search_done').pop();

		down.hidden = up.hidden = !can;
		stop.hidden = !can;
		stop.disabled = !on;
		const seq = last ? last.number : null, old = searchSeen === undefined;

		if (seq === searchSeen) return;
		searchSeen = seq;
		if (!last || old || last.past) return;
		if (last.values.found) setText(answer, ''); else showAnswer(answer, { ok: false, reason: 'No station found.' });
	};

	step.value = load('radio.step', '100000');
	input.addEventListener('input', () => { edited = true; });
	input.addEventListener('change', () => {
		const mhzTyped = Number(input.value.trim().replace(',', '.'));
		if (mhzTyped > 0) { tune(Math.round(mhzTyped * 1e6)); return; }
		edited = false;
		if (freq() != null) input.value = freq() / 1e6;
		showAnswer(answer, { ok: false, reason: 'Give a frequency in MHz.' });
	});
	return {
		node: el('div', { class: 'row' }, labelled('Tune to (MHz)', input),
			el('button', { onclick: () => move(-1), title: 'One step down' }, '\u2212'), el('button', { onclick: () => move(1), title: 'One step up' }, '+'),
			labelled('Step', step), down, up, stop, answer),
		/* The nearest multiple of the step, of 100 kHz at most: stations are on odd ones of these too */
		pick: hz => { const grid = Math.min(100000, Number(step.value)); tune(Math.round(hz / grid) * grid); },
		update: () => {
			const now = wanted == null ? freq() : wanted;
			if (!edited && now != null && input.value !== String(now / 1e6)) input.value = now / 1e6;
			updateSearch();
		},
	};
}

/* One received station: what the receiver measures, RDS, the audio, the settings */
function receivedStation(name, path) {
	const v = n => { const p = App.programs[name]; return p ? p.values[path + '/' + n] : undefined; };
	const num = (n, unit, digits) => { const x = v(n); return typeof x === 'number' ? x.toFixed(digits === undefined ? 1 : digits) + ' ' + unit : '\u2013'; };
	const yes = (n, a, b) => { const x = v(n); return x == null ? '\u2013' : (x ? a : b); };
	const afcAnswer = el('span', {});
	const afc = el('button', { onclick: () => request(name, { op: 'set', addr: path + '/receiver.afc', value: !v('receiver.afc') }).then(a => showAnswer(afcAnswer, a)) });
	const facts = factTable([
		['Frequency', () => mhz(v('receiver.freq'))],
		['Level', () => num('receiver.level', 'dBFS')],
		['Signal to noise', () => num('receiver.snr', 'dB')],
		['Carrier to noise', () => num('receiver.cnr', 'dB')],
		['Stereo pilot', () => yes('receiver.pilot', 'locked, ' + num('receiver.pilot_level', '%'), 'none')],
		['Stereo now', () => v('receiver.blend_low') == null ? '\u2013' : num('receiver.blend_low', '%', 0) + ' (above 3 kHz ' + num('receiver.blend_high', '%', 0) + ')'],
		['Frequency error (AFC)', () => v('receiver.afc') === false ? 'AFC is off' : afcText(v('receiver.afc_correction'), v('receiver.freq')), el('span', {}, afc, ' ', afcAnswer)],
	]);
	const rds = factTable([
		['RDS', () => yes('rds.sync', 'in step', 'no signal')],
		['Station (PS)', () => show(v('rds.ps'))],
		['Programme identification (PI)', () => show(v('rds.pi')) + (v('rds.ecc') ? ', country code ' + v('rds.ecc') : '')],
		['Radio text', () => show(v('rds.text'))],
		['Enhanced radio text', () => show(v('rds.ert'))],
		['Text tags', () => show([].concat(v('rds.tags') || [], v('rds.ert_tags') || []).map(t => t.type + ': ' + t.text))],
		['Programme type', () => show(v('rds.pty')) + (v('rds.ptyn') ? ' ' + v('rds.ptyn') : '') + ', ' + yes('rds.music', 'music', 'speech')],
		['Clock', () => v('rds.clock') == null ? '\u2013' : when(v('rds.clock')) + (typeof v('rds.clock_offset') === 'number' ? ', station time UTC' + (v('rds.clock_offset') < 0 ? '' : '+') + v('rds.clock_offset') + ' h' : '')],
		['Traffic', () => trafficText(v('rds.tp'), v('rds.ta'))],
		['Traffic messages', () => trafficServiceText(n => v('rds.' + n))],
		['Programme item', () => show(v('rds.item'))],
		['Other networks', () => (v('rds.networks') || []).map(networkText).join('; ') || '\u2013'],
		['Blocks', () => show(v('rds.blocks_ok')) + ' good, ' + show(v('rds.blocks_bad')) + ' bad, ' + num('rds.errors', '%') + ' errors, ' + show(v('rds.groups')) + ' groups'],
	]);
	const traffic = trafficMessages(name, path);
	const player = Players.of(name, path);
	const computer = ComputerSound.button(name, path + '/receiver', false, ['audio']), fault = ComputerSound.faultBox();
	const tuning = tuner(name, path);
	const spectrum = spectrumView(tuning.pick, () => v('receiver.freq'));
	const band = el('details', { open: true }, el('summary', {}, 'Spectrum, a click tunes'), spectrum.node);
	/* the program with the spectrum around the only station: this one, or the running radio that it uses; empty: none */
	const spectrumFrom = () => {
		const p = App.programs[name], gives = n => !!App.programs[n] && !!metaOf(App.programs[n], 'sdr/rx', 'streams', 'spectrum');
		if (!p || componentsOf(p, /^sdr\/rx\/ch\d+$/).length !== 1) return '';
		if (gives(name)) return name;
		const socket = valueOf(p, 'sdr', 'backend');
		return (socket && runningRadios().find(n => backendSocket(App.programs[n]) === socket && gives(n))) || '';
	};
	const settings = componentPanel(name, path + '/receiver', ['stereo', 'mono', 'soft_mute', 'afc', 'deemphasis', 'blend_stereo', 'blend_mono', 'blend_hf_mono']);

	return {
		node: el('div', { class: 'panel' }, el('h3', {}, 'Received: ' + path), tuning.node, player.node, el('div', { class: 'row' }, computer.node), fault.node, band,
			el('div', { class: 'columns' }, facts.node, rds.node), traffic.node, el('details', {}, el('summary', {}, 'Receiver settings'), settings.node)),
		update: () => { tuning.update(); computer.update(); fault.update(); const from = spectrumFrom(); band.hidden = !from; spectrum.hold(band.open ? from : ''); facts.update(); setText(afc, v('receiver.afc') ? 'Switch off' : 'Switch on'); afc.hidden = v('receiver.afc') == null; rds.update(); traffic.update(); settings.update(); },
		stop: () => spectrum.drop(),
	};
}

/* One sent station: the carrier, the modulation, and what RDS sends, changeable */
function sentStation(name, path) {
	const v = n => { const p = App.programs[name]; return p ? p.values[path + '/' + n] : undefined; };
	const facts = factTable([
		['Frequency', () => mhz((App.programs[name] || { values: {} }).values[path + '.freq'])],
		['Carrier', () => (v('keying.carrier') == null ? '\u2013' : v('keying.carrier') ? 'on' : 'off') + ', ' + show(v('keying.state'))],
		['Audio source', () => show(v('keying.source')) + (v('test.signal') && v('test.signal') !== 'off' ? ', test signal ' + v('test.signal') : '')],
		['Limiter', () => show(v('modulation.limited')) + ' limited, ' + show(v('modulation.clipped')) + ' clipped'],
		['Station name sent now', () => show(v('rds.ps_now'))],
	]);
	const rds = componentPanel(name, path + '/rds', ['pi', 'ps', 'text', 'ert', 'pty', 'ptyn', 'tp', 'ta', 'music', 'af', 'clock', 'clock_offset', 'ecc', 'language', 'run_text']);
	const tuning = tuner(name, path);
	const parts = {};
	const more = el('div', {});

	return {
		node: el('div', { class: 'panel' }, el('h3', {}, 'Sent: ' + path), tuning.node, facts.node, el('h3', {}, 'RDS sent'), rds.node, more),
		update: () => {
			const prog = App.programs[name];
			tuning.update();
			facts.update();
			rds.update();
			for (const p of prog ? componentsOf(prog, new RegExp('^' + path + '/(sca\\d+|keying|modulation|test)$')) : []) {
				if (!parts[p]) {
					parts[p] = componentPanel(name, p);
					more.append(el('details', {}, el('summary', {}, p.slice(path.length + 1) + (prog.components[p].help ? ': ' + prog.components[p].help : '')), parts[p].node));
				}
				parts[p].update();
			}
		},
		stop: () => {},
	};
}

App.pages.radio = (() => {
	let select, head, stationsNode, stations, shownFor, empty;
	const isRadio = p => Object.keys(p.components).some(c => /^sdr\/(rx|tx)\/ch\d+\/(receiver|rds|modulation)$/.test(c));

	function reset(name) {
		for (const s of Object.values(stations || {})) s.stop();
		stations = {};
		shownFor = name;
		stationsNode.replaceChildren();
	}

	return {
		show(main) {
			select = programSelect(isRadio, () => changed());
			stationsNode = el('div', {});
			head = programHead(select);
			empty = el('p', { class: 'help' });
			stations = {};
			shownFor = null;
			main.append(head.node, empty, stationsNode);
		},
		update() {
			select.update();
			head.update();
			const name = select.value();
			const prog = App.programs[name];

			setText(empty, prog ? '' : 'No broadcast radio program runs. Start one on page 3: "FM broadcast radio with RDS" or "FM broadcast transmitter with RDS".');
			if (shownFor !== (prog ? name : '')) reset(prog ? name : '');
			if (!prog) return;
			for (const path of componentsOf(prog, /^sdr\/(rx|tx)\/ch\d+$/)) {
				if (!stations[path]) {
					if (!prog.components[path + '/receiver'] && !prog.components[path + '/rds'] && !prog.components[path + '/modulation']) continue;
					stations[path] = path.startsWith('sdr/rx') ? receivedStation(name, path) : sentStation(name, path);
					stationsNode.append(stations[path].node);
				}
				stations[path].update();
			}
		},
		hide() {
			reset(null);
		},
	};
})();
