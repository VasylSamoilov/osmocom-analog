/* Page 2, Check: what a radio measures, its spectrum, the calibration */
'use strict';

/* The spectrum of a receiver on a canvas: levels in dBFS over the band. With onpick a click gives it
 * the frequency (Hz) there; tuned gives the frequency that is marked, or null. */
function spectrumView(onpick, tuned) {
	const canvas = el('canvas', { class: 'spectrum' });
	const note = el('p', { class: 'help' });
	let handle = null, held = '', last = null, centre = null, rate = null;

	function draw() {
		const c = canvas.getContext('2d');
		const w = canvas.clientWidth, h = canvas.clientHeight;
		const ratio = window.devicePixelRatio || 1;	/* pixels of the screen for one of the page */
		const style = getComputedStyle(document.documentElement);
		const top = 0, bottom = -140;

		canvas.width = Math.round(w * ratio);
		canvas.height = Math.round(h * ratio);
		c.scale(ratio, ratio);
		c.strokeStyle = style.getPropertyValue('--line');
		c.fillStyle = style.getPropertyValue('--dim');
		c.font = '11px sans-serif';
		for (let db = -20; db > bottom; db -= 20) {
			const y = h * (top - db) / (top - bottom);
			c.beginPath(); c.moveTo(0, y); c.lineTo(w, y); c.stroke();
			c.fillText(db + ' dBFS', 4, y - 2);
		}
		if (centre != null && rate) {
			c.fillText(mhz(centre - rate / 2), 4, h - 4);
			c.fillText(mhz(centre), w / 2 - 30, h - 4);
			c.fillText(mhz(centre + rate / 2), w - 90, h - 4);
		}
		const mark = tuned ? tuned() : null;
		if (mark != null && centre != null && rate) {
			const x = w * ((mark - centre) / rate + 0.5);
			c.strokeStyle = style.getPropertyValue('--good');
			c.beginPath(); c.moveTo(x, 0); c.lineTo(x, h); c.stroke();
		}
		if (!last) return;
		c.strokeStyle = style.getPropertyValue('--accent');
		c.beginPath();
		for (let i = 0; i < last.length; i++) {
			const x = w * i / (last.length - 1);
			const y = h * (top - Math.max(bottom, last[i])) / (top - bottom);
			if (i) c.lineTo(x, y); else c.moveTo(x, y);
		}
		c.stroke();
	}

	function hold(name) {
		const prog = App.programs[name];
		const has = prog && metaOf(prog, 'sdr/rx', 'streams', 'spectrum');
		const want = has ? name : '';

		if (prog) { centre = valueOf(prog, 'sdr/rx', 'centre'); rate = valueOf(prog, 'sdr/rx', 'stream_rate'); }
		if (want === held) return;
		dropStream(handle);
		handle = null;
		last = null;
		held = want;
		setText(note, name && !has ? 'This program gives no spectrum: it has no receiver, or uses a running radio, which gives it.' : '');
		if (want) {
			handle = holdStream(name, 'sdr/rx.spectrum', (values, channels) => {
				last = values.slice(values.length - channels);
				draw();
			});
		}
		draw();
	}

	if (onpick) {
		canvas.classList.add('pick');
		canvas.title = 'Click a station to tune to it';
		canvas.addEventListener('click', e => { if (held && centre != null && rate) onpick(centre + (e.offsetX / canvas.clientWidth - 0.5) * rate); });
	}
	return { node: el('div', {}, canvas, note), hold: hold, drop: () => hold('') };
}

/* The calibration that the page has started: the child that measures now and what the last one said */
const Calibration = {
	child: 0,
	result: null,		/* the JSON line of recalibrate, parsed */
	note: '',
};

/* The program that measures now, with its component "calibration", or null */
function calibrationProgram() {
	const child = Calibration.child && App.children.find(c => c.child === Calibration.child);
	const name = child && nameOfChild(child);

	return name && App.programs[name].components.calibration ? App.programs[name] : null;
}

/* How far that program is, in words */
function calibrationProgress(prog) {
	const v = n => prog.values['calibration.' + n];

	return (v('band') ? v('band') + ' (' + v('band_number') + ' of ' + v('bands') + ')' : 'starting') + ', '
		+ v('carriers') + ' carriers measured, ' + v('towers') + ' of them base stations'
		+ (v('agree') ? ', ' + v('agree') + ' agree at ' + v('ppm').toFixed(3) + ' ppm' : '') + '.';
}

/* The JSON line that recalibrate has written at its end, or null */
function calibrationResult(text) {
	const line = plain(text || '').split('\n').reverse().find(l => l.startsWith('{"success"'));

	try { return JSON.parse(line); } catch (e) { return null; }
}

/* The result of a calibration as a table of what was found, and one row for each carrier measured */
function calibrationView() {
	const note = el('p', { class: 'help' });
	const facts = el('table', { class: 'facts' });
	const carriers = keyedTable(['System', 'Band', 'Channel', 'Frequency', 'Level (dBFS)', 'Error (ppm)', 'Decoded', 'Agrees'],
		{ Channel: 'num', Frequency: 'num', 'Level (dBFS)': 'num', 'Error (ppm)': 'num' });
	let shown;

	function row(label, value) {
		return el('tr', {}, el('th', {}, label), el('td', {}, value));
	}

	/* The carriers that the program has told so far, as in its result */
	function measuredSoFar(prog) {
		return prog.events.filter(e => e.addr === 'calibration.carrier').map(e => e.values)
			.map(c => ({ system: c.system, band: c.band, earfcn: c.channel, arfcn: c.channel, frequency: c.freq, rsrp_dbfs: show(c.level == null ? null : Math.round(c.level * 10) / 10),
				level_dbfs: show(c.level == null ? null : Math.round(c.level * 10) / 10), ppm: c.ppm, confirmed: c.confirmed }));
	}

	function update() {
		const prog = calibrationProgram();
		const r = Calibration.result || (prog && { running: true, carriers: measuredSoFar(prog) });
		const text = Calibration.note + (prog ? ' ' + calibrationProgress(prog) : '');
		const key = JSON.stringify(r) + text;

		if (key === shown) return;
		shown = key;
		setText(note, text);
		facts.replaceChildren();
		carriers.node.hidden = !r || !(r.carriers || []).length;
		if (!r) { carriers.update([], () => []); return; }
		if (r.success) {
			facts.append(
				row('Result', 'measured'),
				row('Clock error', r.ppm.toFixed(3) + ' ppm'),
				row('Clock source', show(r.clock_source) + (r.reference ? ', reference ' + r.reference : '') + (r.temperature == null ? '' : ', the radio at ' + r.temperature.toFixed(1) + ' \u00b0C')),
				row('Towers used', r.agree + ' of ' + r.towers + (r.disagree ? ', the others disagree' : '') + ', spread ' + r.spread_ppm.toFixed(3) + ' ppm'),
				row('Stored', r.stored ? 'yes, in ' + r.stored : 'no'),
				row('Measured with', 'gain ' + r.rx_gain_db + ' dB, ' + r.samplerate + ' S/s, in ' + r.time_s + ' s'));
		} else if (!r.running) {
			facts.append(row('Result', 'no result'), row('Reason', r.error || 'not told'), row('Stored', 'no'));
		}
		if (r.stopped) facts.append(row('Stopped', r.stopped));
		const list = r.carriers || [];
		carriers.update(list.map((c, i) => String(i)), k => {
			const c = list[Number(k)];
			return [c.system, c.band, c.system === 'LTE' ? c.earfcn : c.arfcn, mhz(c.frequency), c.system === 'LTE' ? c.rsrp_dbfs : c.level_dbfs,
				c.ppm == null ? '\u2013' : c.ppm.toFixed(3), c.confirmed ? 'yes' : 'no', c.agrees == null ? '\u2013' : c.agrees ? 'yes' : 'no'];
		});
	}

	return { node: el('div', {}, note, facts, carriers.node), update: update };
}

App.pages.check = (() => {
	let select, calMessage, spectrum, panels, panelsNode, children, calRadio, calClock, calClocks, calKind, calBand, calView, calButton, calStop, shownFor;

	/* The clock sources of the radio to calibrate; the first choice is the one set on its card */
	function updateCalClock() {
		const r = calRadio.value();
		const names = (r && r.parameters && r.parameters.clock_sources) || [];
		const key = JSON.stringify([r && r.id, r && r.clock, names]);

		if (key === calClocks) return;
		calClocks = key;
		calClock.replaceChildren(el('option', { value: '' }, 'as on its card: ' + ((r && r.clock) || 'default')), ...names.map(n => el('option', { value: n }, n)));
		calClock.disabled = !names.length;
	}

	function calibrate() {
		const r = calRadio.value();
		const args = ['-j'];

		const refused = (r && radioBusy(r)) || radiosRefuse(['rx'], r);
		setText(calMessage, refused);
		if (refused) return;
		const bands = calBand.value.trim() || calKind.value;
		if (bands) args.push('--band', bands);
		startProgram('recalibrate', args.concat(radioArgs(calClock.value ? Object.assign({}, r, { clock: calClock.value }) : r, ['rx']))).then(a => {
			setText(calMessage, a.ok ? '' : (a.reason || a.error));
			if (!a.ok) return;
			Calibration.child = a.started.child;
			Calibration.result = null;
			Calibration.note = 'Measuring on ' + r.name + ':';
			changed();
		});
	}

	/* The measuring program has ended: its last line of JSON is the result */
	function takeCalibration(child) {
		request(BRIDGE, { op: 'output', child: child.child }).then(a => {
			const last = plain(a.text || '').trim().split('\n').pop();

			Calibration.result = calibrationResult(a.text);
			Calibration.note = !a.ok ? 'No result: ' + answerText(a) : Calibration.result ? 'Ended ' + when(child.ended) + '.'
				: 'No result (' + (child.code < 0 ? 'signal ' + -child.code : 'exit code ' + child.code) + '): ' + (last || 'nothing written');
			changed();
		});
	}

	function showProgram(name) {
		const prog = App.programs[name];

		spectrum.hold(name);
		if (!prog) { if (shownFor !== '') { panelsNode.replaceChildren(); panels = {}; shownFor = ''; } return; }
		if (shownFor !== name) { panelsNode.replaceChildren(); panels = {}; shownFor = name; }
		for (const path of componentsOf(prog, /^sdr(\/|$)/).filter(p => !/\/ch\d+/.test(p))) {
			if (!panels[path]) {
				panels[path] = componentPanel(name, path);
				panelsNode.append(el('details', { open: /^sdr\/(rx|tx)\/level$|^sdr\/rx$|^sdr\/clock\/drift$/.test(path) },
					el('summary', {}, path + (prog.components[path].help ? ': ' + prog.components[path].help : '')), panels[path].node));
			}
			panels[path].update();
		}
	}

	return {
		show(main) {
			panels = {};
			shownFor = null;
			select = programSelect(p => !!p.components.sdr, () => changed());
			calRadio = radioSelect('rx');
			calClock = el('select', { 'data-key': 'calclock' });
			calClocks = '';
			calBand = el('input', { type: 'text', class: 'narrow', placeholder: 'as chosen' });
			calKind = el('select', { 'data-key': 'calkind' }, el('option', { value: '' }, 'first 3 that agree (quick, GSM first)'),
				el('option', { value: 'all' }, 'GSM and LTE'), el('option', { value: 'lte' }, 'LTE only'));
			calView = calibrationView();
			calButton = el('button', { onclick: calibrate }, 'Measure against mobile network towers');
			calStop = el('button', { title: 'It ends with what is measured, stored only if enough towers agree', onclick: () => {
				const prog = calibrationProgram();
				if (prog) request(prog.name, { op: 'do', addr: 'calibration.stop' });
			} }, 'Stop measuring');
			calMessage = el('span', { class: 'state bad' });
			spectrum = spectrumView();
			panelsNode = el('div', {});
			children = childrenPanel();
			main.append(
				el('p', { class: 'steps' }, 'Look at what a radio receives: levels, counters, the clock, the spectrum. A radio is started on page 1.'),
				card('Measured',
					el('div', { class: 'row' }, labelled('Program', select.node)),
					spectrum.node, panelsNode),
				card('Calibrate the clock of a receiver',
					el('div', { class: 'row' }, labelled('Radio', calRadio.node), labelled('Clock source', calClock), labelled('Towers', calKind), labelled('Only these bands (900, 1800, lte3 ...)', calBand),
						calButton, calStop, calMessage),
					el('p', { class: 'help' }, 'recalibrate needs the radio for itself and takes minutes. It measures one clock source of the radio; one that is not locked is not stored. Its result goes to the calibration store; a program on the same clock source uses it when the clock correction of the radio is "stored measurement". Its output is below.'),
					calView.node),
				card('Started from here', children.node));
		},
		update() {
			calRadio.update();
			updateCalClock();
			select.update();
			const cal = Calibration.child && App.children.find(c => c.child === Calibration.child);
			if (Calibration.child && (!cal || cal.state === 'ended')) {
				Calibration.child = 0;
				if (cal) takeCalibration(cal);
			}
			calButton.disabled = !!Calibration.child || !App.connected;
			calStop.disabled = !calibrationProgram();
			calView.update();
			showProgram(select.value());
			children.update();
		},
		hide() {
			spectrum.drop();
		},
	};
})();
