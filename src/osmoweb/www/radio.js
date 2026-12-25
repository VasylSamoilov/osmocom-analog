/* The FM radio page: the stations a broadcast program receives and sends, RDS, the audio */
'use strict';

/* The received audio of one station, played through Web Audio with a short buffer in front */
function audioPlayer() {
	const meterL = el('div', { class: 'meter' }, el('div', {}));
	const meterR = el('div', { class: 'meter' }, el('div', {}));
	const state = el('span', { class: 'state' }, 'off');
	const button = el('button', {}, 'Listen');
	const lead = 0.25;	/* seconds of audio kept ahead of the player */
	let context = null, handle = null, next = 0, held = null, chunks = 0, gaps = 0;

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
		const buffer = context.createBuffer(channels, n, stream.rate);
		for (let c = 0; c < channels; c++) {
			const data = buffer.getChannelData(c);
			for (let i = 0; i < n; i++) data[i] = frames[i * channels + c];
		}
		const source = context.createBufferSource();
		source.buffer = buffer;
		source.connect(context.destination);
		if (next < context.currentTime + 0.02 || next > context.currentTime + 2) {
			if (chunks) gaps++;
			next = context.currentTime + lead;
		}
		source.start(next);
		next += n / stream.rate;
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
		held = name + ' ' + addr;
		handle = holdStream(name, addr, onFrames);
		setText(button, 'Stop listening');
		setText(state, 'waiting for audio');
	}

	return {
		node: el('div', { class: 'row' }, button, el('div', { class: 'meters' }, meterL, meterR), state),
		bind: (name, addr) => { button.onclick = () => { if (held === name + ' ' + addr) stop(); else start(name, addr); }; },
		stop: stop,
		held: () => held,
	};
}

/* Another network of rds.networks (EON) */
function networkText(n) {
	return [n.pi + (n.name ? ' ' + n.name : ''), n.pty != null ? 'type ' + n.pty : '', n.tp ? 'traffic programme' : '', n.ta ? 'announcement now' : '', n.af.join(', ')]
		.filter(x => x).join(', ');
}

/* One received station: what the receiver measures, RDS, the audio, the settings */
function receivedStation(name, path) {
	const v = n => { const p = App.programs[name]; return p ? p.values[path + '/' + n] : undefined; };
	const num = (n, unit, digits) => { const x = v(n); return typeof x === 'number' ? x.toFixed(digits === undefined ? 1 : digits) + ' ' + unit : '\u2013'; };
	const yes = (n, a, b) => { const x = v(n); return x == null ? '\u2013' : (x ? a : b); };
	const facts = factTable([
		['Frequency', () => mhz(v('receiver.freq'))],
		['Level', () => num('receiver.level', 'dBFS')],
		['Signal to noise', () => num('receiver.snr', 'dB')],
		['Carrier to noise', () => num('receiver.cnr', 'dB')],
		['Stereo pilot', () => yes('receiver.pilot', 'locked, ' + num('receiver.pilot_level', '%'), 'none')],
		['Stereo now', () => v('receiver.blend_low') == null ? '\u2013' : num('receiver.blend_low', '%', 0) + ' (above 3 kHz ' + num('receiver.blend_high', '%', 0) + ')'],
		['Frequency error (AFC)', () => num('receiver.afc_error', 'Hz', 0)],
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
		['Traffic', () => yes('rds.tp', 'traffic programme', 'no traffic programme') + ', ' + yes('rds.ta', 'announcement now', 'no announcement')],
		['Programme item', () => show(v('rds.item'))],
		['Other networks', () => (v('rds.networks') || []).map(networkText).join('; ') || '\u2013'],
		['Blocks', () => show(v('rds.blocks_ok')) + ' good, ' + show(v('rds.blocks_bad')) + ' bad, ' + num('rds.errors', '%') + ' errors, ' + show(v('rds.groups')) + ' groups'],
	]);
	const player = audioPlayer();
	const settings = componentPanel(name, path + '/receiver', ['stereo', 'mono', 'soft_mute', 'afc', 'deemphasis', 'blend_stereo', 'blend_mono', 'blend_hf_mono']);

	player.bind(name, path + '/receiver.audio');
	return {
		node: el('div', { class: 'panel' }, el('h3', {}, 'Received: ' + path), player.node,
			el('div', { class: 'columns' }, facts.node, rds.node), el('details', {}, el('summary', {}, 'Receiver settings'), settings.node)),
		update: () => { facts.update(); rds.update(); settings.update(); },
		stop: player.stop,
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
	const parts = {};
	const more = el('div', {});

	return {
		node: el('div', { class: 'panel' }, el('h3', {}, 'Sent: ' + path), facts.node, el('h3', {}, 'RDS sent'), rds.node, more),
		update: () => {
			const prog = App.programs[name];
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
	let select, stationsNode, stations, shownFor, saveResult, empty;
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
			saveResult = el('span', { class: 'answer' });
			empty = el('p', { class: 'help' });
			stations = {};
			shownFor = null;
			main.append(
				el('div', { class: 'row' }, el('label', {}, 'Program', select.node),
					el('button', { onclick: () => request(select.value(), { op: 'do', addr: 'config.save' }).then(a => showAnswer(saveResult, a)) }, 'Save the settings to the config file'), saveResult),
				empty, stationsNode);
		},
		update() {
			select.update();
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
