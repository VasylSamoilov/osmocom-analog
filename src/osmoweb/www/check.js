/* Page 2, Check: what a radio measures, its spectrum, the calibration */
'use strict';

/* The spectrum of a receiver on a canvas: levels in dBFS over the band */
function spectrumView() {
	const canvas = el('canvas', { class: 'spectrum', width: 1024, height: 260 });
	const note = el('p', { class: 'help' });
	let handle = null, held = '', last = null, centre = null, rate = null;

	function draw() {
		const c = canvas.getContext('2d');
		const w = canvas.width, h = canvas.height;
		const style = getComputedStyle(document.documentElement);
		const top = 0, bottom = -140;

		c.clearRect(0, 0, w, h);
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

	return { node: el('div', {}, canvas, note), hold: hold, drop: () => hold('') };
}

App.pages.check = (() => {
	let select, radio, centre, tx, message, spectrum, panels, panelsNode, children, calRadio, calBand, shownFor;

	function measure() {
		const r = radio.value();
		const args = [];

		if (!r) { setText(message, 'Pick a radio on page 1 first.'); return; }
		if (centre.value.trim()) args.push('--rx', centre.value.trim());
		if (tx.value.trim()) args.push('--tx', tx.value.trim());
		if (!args.length) { setText(message, 'Give a centre frequency in MHz.'); return; }
		startProgram('osmo-sdr-backend', args.concat(radioArgs(r))).then(a => setText(message, a.ok ? '' : (a.reason || a.error)));
	}

	function calibrate() {
		const r = calRadio.value();
		const args = ['-j'];

		if (!r) { setText(message, 'Pick a radio on page 1 first.'); return; }
		if (calBand.value.trim()) args.push('--band', calBand.value.trim());
		startProgram('recalibrate', args.concat(radioArgs(r))).then(a => setText(message, a.ok ? '' : (a.reason || a.error)));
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
			radio = radioSelect();
			calRadio = radioSelect();
			centre = el('input', { type: 'text', class: 'narrow' });
			tx = el('input', { type: 'text', class: 'narrow' });
			calBand = el('input', { type: 'text', class: 'narrow', placeholder: 'all' });
			message = el('span', { class: 'bad' });
			spectrum = spectrumView();
			panelsNode = el('div', {});
			children = childrenPanel();
			main.append(
				el('p', { class: 'steps' }, 'Look at what a radio receives before a program uses it: levels, counters, the clock, the spectrum.'),
				el('h2', {}, 'Start a receiver that only measures'),
				el('div', { class: 'row' }, el('label', {}, 'Radio', radio.node), el('label', {}, 'Receive centre (MHz)', centre), el('label', {}, 'Transmit centre (MHz), empty: none', tx),
					el('button', { class: 'primary', onclick: measure }, 'Start'), message),
				el('p', { class: 'help' }, 'This starts the shared receiver (osmo-sdr-backend) on the radio. Stop it below before a program takes the radio for itself.'),
				el('h2', {}, 'Measured'),
				el('div', { class: 'row' }, el('label', {}, 'Program', select.node)),
				spectrum.node, panelsNode,
				el('h2', {}, 'Calibrate the clock of a receiver'),
				el('div', { class: 'row' }, el('label', {}, 'Radio', calRadio.node), el('label', {}, 'Bands (900, 1800, lte3 ...)', calBand),
					el('button', { onclick: calibrate }, 'Measure against mobile network towers')),
				el('p', { class: 'help' }, 'recalibrate needs the radio for itself and takes minutes. Its result goes to the calibration store that every program reads at its start; its output is below.'),
				el('h2', {}, 'Started from here'),
				children.node);
		},
		update() {
			radio.update();
			calRadio.update();
			select.update();
			showProgram(select.value());
			children.update();
		},
		hide() {
			spectrum.drop();
		},
	};
})();
