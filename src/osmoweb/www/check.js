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
		setText(note, name && !has ? 'This program gives no spectrum: it has no receiver, or takes the samples from a backend.' : '');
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

	function update() {
		const r = Calibration.result;
		const key = JSON.stringify(r) + Calibration.note;

		if (key === shown) return;
		shown = key;
		setText(note, Calibration.note);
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
		} else {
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
	let select, rxRadio, txRadio, centre, tx, message, calMessage, spectrum, panels, panelsNode, children, calRadio, calClock, calClocks, calKind, calBand, calView, calButton, shownFor;

	function measure() {
		const rx = rxRadio.value(), send = txRadio.value();
		const args = [];

		if (centre.value.trim()) args.push('--rx', centre.value.trim());
		if (tx.value.trim()) args.push('--tx', tx.value.trim());
		if (!args.length) { setText(message, 'Give a centre frequency in MHz.'); return; }
		const needs = (centre.value.trim() ? ['rx'] : []).concat(tx.value.trim() ? ['tx'] : []);
		const refused = radiosRefuse(needs, rx, send);
		if (refused) { setText(message, refused); return; }
		startProgram('osmo-sdr-backend', args.concat(radiosArgs(needs, rx, send))).then(a => setText(message, a.ok ? '' : (a.reason || a.error)));
	}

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

		const refused = radiosRefuse(['rx'], r);
		setText(calMessage, refused);
		if (refused) return;
		const bands = calBand.value.trim() || calKind.value;
		if (bands) args.push('--band', bands);
		startProgram('recalibrate', args.concat(radioArgs(calClock.value ? Object.assign({}, r, { clock: calClock.value }) : r, ['rx']))).then(a => {
			setText(calMessage, a.ok ? '' : (a.reason || a.error));
			if (!a.ok) return;
			Calibration.child = a.started.child;
			Calibration.result = null;
			Calibration.note = 'Measuring on ' + r.name + ' ... its output is below.';
			changed();
		});
	}

	/* The measuring program has ended: its last line of JSON is the result */
	function takeCalibration(child) {
		request(BRIDGE, { op: 'output', child: child.child }).then(a => {
			const last = plain(a.text || '').trim().split('\n').pop();

			Calibration.result = calibrationResult(a.text);
			Calibration.note = Calibration.result ? 'Ended ' + when(child.ended) + '.'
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
			rxRadio = radioSelect('rx');
			txRadio = radioSelect('tx');
			calRadio = radioSelect('rx');
			calClock = el('select', { 'data-key': 'calclock' });
			calClocks = '';
			centre = el('input', { type: 'text', class: 'narrow' });
			tx = el('input', { type: 'text', class: 'narrow' });
			calBand = el('input', { type: 'text', class: 'narrow', placeholder: 'as chosen' });
			calKind = el('select', { 'data-key': 'calkind' }, el('option', { value: '' }, 'first 3 that agree (quick, GSM first)'),
				el('option', { value: 'all' }, 'GSM and LTE'), el('option', { value: 'lte' }, 'LTE only'));
			calView = calibrationView();
			calButton = el('button', { onclick: calibrate }, 'Measure against mobile network towers');
			message = el('span', { class: 'state bad' });
			calMessage = el('span', { class: 'state bad' });
			spectrum = spectrumView();
			panelsNode = el('div', {});
			children = childrenPanel();
			main.append(
				el('p', { class: 'steps' }, 'Look at what a radio receives before a program uses it: levels, counters, the clock, the spectrum.'),
				card('Start a receiver that only measures',
					el('div', { class: 'row' }, labelled('Receive centre (MHz)', centre), labelled('Receive with', rxRadio.node),
						labelled('Transmit centre (MHz), empty: none', tx), labelled('Send with', txRadio.node),
						el('button', { class: 'primary', onclick: measure }, 'Start'), message),
					el('p', { class: 'help' }, 'This starts the shared receiver (osmo-sdr-backend) on the radio, or on two radios, one for each direction. Stop it below before a program takes the radio for itself.')),
				card('Measured',
					el('div', { class: 'row' }, labelled('Program', select.node)),
					spectrum.node, panelsNode),
				card('Calibrate the clock of a receiver',
					el('div', { class: 'row' }, labelled('Radio', calRadio.node), labelled('Clock source', calClock), labelled('Towers', calKind), labelled('Only these bands (900, 1800, lte3 ...)', calBand),
						calButton, calMessage),
					el('p', { class: 'help' }, 'recalibrate needs the radio for itself and takes minutes. It measures one clock source of the radio; one that is not locked is not stored. Its result goes to the calibration store; a program on the same clock source uses it when the clock correction of the radio is "stored measurement". Its output is below.'),
					calView.node),
				card('Started from here', children.node));
		},
		update() {
			rxRadio.update(true);
			txRadio.update(true);
			calRadio.update();
			updateCalClock();
			select.update();
			const cal = Calibration.child && App.children.find(c => c.child === Calibration.child);
			if (Calibration.child && (!cal || cal.state === 'ended')) {
				Calibration.child = 0;
				if (cal) takeCalibration(cal);
			}
			calButton.disabled = !!Calibration.child || !App.connected;
			calView.update();
			showProgram(select.value());
			children.update();
		},
		hide() {
			spectrum.drop();
		},
	};
})();
