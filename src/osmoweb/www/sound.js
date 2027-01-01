/* The sound devices of the computer on which the programs run (program osmo-sound): calls and receivers played
 * there, its microphone for a call, and the page with the devices */
'use strict';

const SOUND = 'osmo-sound';
const SOUND_START_MS = 8000;	/* until osmo-sound must run after it was started */
const SOUND_ENDS = ['stopped', 'the stream has ended', 'the program has ended'];	/* reasons of event ended that are no fault */

/* A stream of sound in this direction: one with a unit is a measurement, and iq are the samples of a radio */
function soundStreams(component, sends) {
	return (component.streams || []).filter(s => !s.unit && s.name !== 'iq' && (s.direction === 'to_program') === sends).map(s => s.name);
}

/* What osmo-sound plays and sends, for the buttons of all pages. The state is that of the program: another browser
 * or the console can change it as well. */
const ComputerSound = {
	pending: null,		/* { program, streams, sends, since, child, sent }: waits for osmo-sound */
	fault: { title: '', lines: '' },
	seen: null,		/* the program whose events were read, and the number of the last one */
	last: 0,
	link: null,

	/* The name of the running osmo-sound, or undefined */
	find() {
		return App.names.find(n => App.programs[n] && metaOf(App.programs[n], 'sound', 'actions', 'play'));
	},

	/* The paths of its sounds that belong to the component at path of a program */
	of(name, path, sends) {
		const sound = App.programs[this.find()];

		return !sound ? [] : componentsOf(sound, sends ? /^sound\/sends\/\d+$/ : /^sound\/plays\/\d+$/)
			.filter(p => valueOf(sound, p, 'program') === name && String(valueOf(sound, p, 'stream')).startsWith(path + '.'));
	},

	tell(title, lines) {
		this.fault = { title: title, lines: lines || '' };
		changed();
	},

	/* Stop the sounds of a component, or start these streams of it */
	toggle(name, path, sends, streams) {
		const running = this.of(name, path, sends);

		if (this.pending) return;
		this.tell('');
		if (running.length) {
			for (const p of running) request(this.find(), { op: 'do', addr: p + '.stop' }).then(a => { if (!a.ok && !a.lost) this.tell('The sound goes on', answerText(a)); });
			return;
		}
		this.begin({ program: name, streams: streams.map(s => path + '.' + s), sends: sends, device: '' });
	},

	/* what: { program, streams, sends, device }; osmo-sound is started when it does not run */
	begin(what) {
		const own = this.pending = Object.assign({ since: Date.now(), child: 0, sent: false }, what);

		this.tell('');
		if (this.find()) {
			this.ask(own);
			return;
		}
		startProgram(SOUND, []).then(a => {
			if (this.pending !== own) return;
			if (a.ok) own.child = a.started.child;
			else this.fail(SOUND + ' was not started', a.reason || a.error);
		});
	},

	fail(title, lines) {
		this.pending = null;
		this.tell(title, lines);
	},

	ask(own) {
		const name = this.find();

		own.sent = true;
		Promise.all(own.streams.map(s => request(name, { op: 'do', addr: own.sends ? 'sound.send' : 'sound.play',
			args: Object.assign({ program: own.program, stream: s }, own.device ? { [own.sends ? 'input' : 'output']: own.device } : {}) }))).then(answers => {
			const bad = answers.find(a => !a.ok);

			if (this.pending === own) this.pending = null;
			if (bad) this.tell('The sound at the computer has failed', answerText(bad));
			changed();
		});
	},

	/* What is wrong now: a device that is needed and has failed, or the last fault */
	wrong() {
		const sound = App.programs[this.find()];
		const bad = sound && componentsOf(sound, /^sound\/(out|in)\/[^/]+$/).find(p => valueOf(sound, p, 'state') === 'failed' && valueOf(sound, p, 'sounds') > 0);

		return bad ? { title: 'The sound at the computer has failed', lines: show(valueOf(sound, bad, 'name')) + ': ' + show(valueOf(sound, bad, 'why')) } : this.fault;
	},

	readEvents(sound) {
		const events = sound.events.filter(e => e.addr === 'sound.ended' && !e.past && e.number > this.last);

		for (const e of events) {
			this.last = e.number;
			if (!SOUND_ENDS.includes(e.values.why)) this.tell('The sound at the computer has failed', e.values.program + ' ' + e.values.stream + ': ' + e.values.why);
		}
	},

	update() {
		const name = this.find(), sound = App.programs[name], own = this.pending;

		if (this.seen !== sound) { this.seen = sound; this.last = 0; }
		if (sound) this.readEvents(sound);
		if (own && !App.connected) {
			this.fail('The sound at the computer has failed', 'the connection was lost');
		} else if (own && !own.sent && sound) {
			this.ask(own);
		} else if (own && !own.sent) {
			const child = App.children.find(c => c.child === own.child);

			if (child && child.state === 'ended') {
				this.pending = null;
				takeFailure(this.fault = { title: '', lines: '' }, child);
			} else if (Date.now() - own.since > SOUND_START_MS) {
				this.fail(SOUND + ' does not run', 'It was started and has not answered.');
			}
		}
		this.show(sound);
	},

	/* The header: how much is played and whether the microphone of the computer is open, with a link to the page */
	show(sound) {
		const plays = sound ? valueOf(sound, 'sound', 'plays') || 0 : 0, sends = sound ? valueOf(sound, 'sound', 'sends') || 0 : 0;

		if (!this.link) {
			this.link = el('a', { href: '#sound', title: 'The sound devices of the computer on which the programs run' });
			document.getElementById('playing').append(this.link);
		}
		this.link.hidden = !plays && !sends;
		setText(this.link, 'Computer: ' + [plays ? plays + ' played' : '', sends ? 'microphone open' : ''].filter(x => x).join(', '));
		this.link.className = 'computer' + (sends ? ' open' : '');
	},

	/* A button for a component of a program. streams gives the names of its streams when it is pressed */
	button(name, path, sends, streams) {
		const node = el('button', { onclick: () => { this.toggle(name, path, sends, streams); changed(); },
			title: (sends ? 'Speak into the microphone' : 'Hear it on the sound device') + ' of the computer on which the programs run, not of this browser' });

		return { node: node, update: allowed => {
			const on = this.of(name, path, sends).length > 0;

			setText(node, sends ? (on ? 'Close the computer\u2019s microphone' : 'Open the computer\u2019s microphone') : on ? 'Stop at the computer' : 'Play at the computer');
			node.disabled = !!this.pending || (!on && allowed === false);
		} };
	},

	/* The box with the fault, for the pages that have such buttons */
	faultBox() {
		const box = errorBox();
		const close = el('button', { onclick: () => this.tell('') }, 'Close');

		box.node.append(close);
		return { node: box.node, update: () => {
			const wrong = this.wrong();

			box.update(wrong);
			close.hidden = wrong !== this.fault;
		} };
	},
};

/* An input for one setting of a component: it follows the program and sets it when it is changed */
function settingInput(name, path, setting, label, answer) {
	let input = null, meta = null;
	const node = el('span', { class: 'setting' });

	function apply() {
		const value = inputGet(input, meta);

		if (Number.isNaN(value)) { showAnswer(answer, NO_NUMBER); return; }
		request(name, { op: 'set', addr: path + '.' + setting, value: value }).then(a => {
			if (a.ok) { delete input.dataset.edited; setText(answer, ''); } else { showAnswer(answer, a); }
			changed();
		});
	}

	return { node: node, update: () => {
		const prog = App.programs[name];

		if (!input) {
			meta = prog && metaOf(prog, path, 'settings', setting);
			if (!meta) return;
			input = inputFor(meta);
			input.setAttribute('aria-label', label);
			input.title = meta.help || '';
			input.addEventListener('input', () => { input.dataset.edited = '1'; });
			input.addEventListener('change', apply);
			node.append(input);
		}
		if (prog && !input.dataset.edited && document.activeElement !== input) inputSet(input, meta, valueOf(prog, path, setting));
	} };
}

App.pages.sound = (() => {
	let select, head, offer, start, fault, parts, place, partsFor;
	const isSound = p => !!metaOf(p, 'sound', 'actions', 'play');
	const last = path => path.slice(path.lastIndexOf('/') + 1);

	/* A select whose choices are [value, text]; a value that is missing among them stays to be seen */
	function fill(node, choices, value) {
		const all = value && !choices.some(c => c[0] === value) ? choices.concat([[value, value + ' (not there)']]) : choices;
		const now = JSON.stringify(all);

		if (node.dataset.choices !== now) {
			const keep = value === undefined ? node.value : value;
			node.dataset.choices = now;
			node.replaceChildren(...all.map(c => el('option', { value: c[0] }, c[1])));
			if (all.some(c => c[0] === keep)) node.value = keep;
		}
		if (value !== undefined && document.activeElement !== node) node.value = value;
	}

	const devices = (prog, records) => componentsOf(prog, records ? /^sound\/in\/[^/]+$/ : /^sound\/out\/[^/]+$/);
	const deviceNames = (prog, records) => devices(prog, records).map(p => [last(p), show(valueOf(prog, p, 'name'))]);

	/* A level with one decimal */
	const peakText = (prog, path) => { const peak = valueOf(prog, path, 'peak'); return peak == null ? '\u2013' : peak.toFixed(1) + ' dBFS'; };

	/* The sounds that are played or sent now */
	function soundsCard(name) {
		const answer = el('p', { class: 'answer' }), rows = {};
		const none = el('p', { class: 'help' }, 'Nothing is played and no microphone is open.');
		const table = keyedTable(['Sound', 'Device', 'State', 'Level (dB)', 'Mute', 'Highest', 'Gaps', ''], { Sound: 'words', Device: 'words' });

		return { node: card('Now', none, table.node, answer), update: prog => {
			const paths = componentsOf(prog, /^sound\/(plays|sends)\/\d+$/);

			none.hidden = paths.length > 0;
			table.node.hidden = !paths.length;
			table.update(paths, path => {
				const v = n => showValue(valueOf(prog, path, n), metaOf(prog, path, 'status', n)), sends = path.startsWith('sound/sends/');
				const device = valueOf(prog, path, 'device');
				const r = rows[path] || (rows[path] = { level: settingInput(name, path, 'level', 'Level in dB', answer), mute: settingInput(name, path, 'mute', 'Mute', answer),
					stop: el('button', { class: 'danger', onclick: () => request(name, { op: 'do', addr: path + '.stop' }).then(a => { if (!a.ok) showAnswer(answer, a); }) }, 'Stop') });
				r.level.update();
				r.mute.update();
				return [v('program') + ' ' + v('stream'), (sends ? 'from ' : 'on ') + show(valueOf(prog, 'sound/' + (sends ? 'in/' : 'out/') + device, 'name') || device),
					v('state'), r.level.node, r.mute.node, peakText(prog, path), v('gaps'), r.stop];
			});
			for (const path of Object.keys(rows)) {
				if (!paths.includes(path)) delete rows[path];
			}
		} };
	}

	/* Any sound of any program on any device */
	function addCard(sends) {
		const what = el('select', {}), device = el('select', {});
		const button = el('button', { onclick: () => {
			const [program, stream] = JSON.parse(what.value);
			ComputerSound.begin({ program: program, streams: [stream], sends: sends, device: device.value });
		} }, sends ? 'Send' : 'Play');
		const row = el('div', { class: 'row' }, labelled(sends ? 'Microphone to' : 'Play', what, null, 'grow'), labelled(sends ? 'Input' : 'Output', device), button);

		return { node: row, update: prog => {
			const found = [];

			for (const n of App.names.filter(x => App.programs[x])) {
				for (const p of componentsOf(App.programs[n], /./)) {
					for (const s of soundStreams(App.programs[n].components[p], sends)) found.push([JSON.stringify([n, p + '.' + s]), n + ' ' + p + '.' + s]);
				}
			}
			fill(what, found);
			fill(device, [['', 'the usual one']].concat(deviceNames(prog, sends)));
			button.disabled = !found.length || !!ComputerSound.pending;
			what.disabled = !found.length;
		} };
	}

	/* The outputs or the inputs, and which one is used when none is named */
	function devicesCard(name, records) {
		const answer = el('p', { class: 'answer' }), rows = {}, usual = el('select', {});
		const table = keyedTable(['Device', 'State', 'Level (dB)', 'Mute', 'Rate (S/s)', 'Highest', 'Clipped / late'], { Device: 'words', State: 'words' });
		const setting = records ? 'input' : 'output';

		table.node.querySelector('th:last-child').title = 'Samples cut off at full scale / times that the device was not served in time';
		usual.addEventListener('change', () => request(name, { op: 'set', addr: 'sound.' + setting, value: usual.value }).then(a => { if (a.ok) setText(answer, ''); else showAnswer(answer, a); changed(); }));
		return { node: card(records ? 'Inputs' : 'Outputs', el('div', { class: 'row' }, labelled(records ? 'The usual input' : 'The usual output', usual, null, 'grow')), table.node, answer), update: prog => {
			const paths = devices(prog, records);

			fill(usual, deviceNames(prog, records), show(valueOf(prog, 'sound', setting)));
			table.update(paths, path => {
				const v = n => showValue(valueOf(prog, path, n), metaOf(prog, path, 'status', n)), state = valueOf(prog, path, 'state');
				const r = rows[path] || (rows[path] = ['level', 'mute', 'rate'].map(s => settingInput(name, path, s, s + ' of ' + last(path), answer)));

				for (const s of r) s.update();
				return [v('name'), state === 'failed' ? { text: 'failed: ' + v('why'), cls: 'words bad' } : { text: v('state') + (state === 'running' ? ', ' + v('rate_used') + ', ' + v('channels') + ' channels' : ''), cls: 'words' + (state === 'running' ? ' good' : '') },
					r[0].node, r[1].node, r[2].node, peakText(prog, path), show(valueOf(prog, path, 'clipped')) + ' / ' + v('late')];
			});
			for (const path of Object.keys(rows)) {
				if (!paths.includes(path)) delete rows[path];
			}
		} };
	}

	/* Start any sound, and look for devices again */
	function startCard(name) {
		const play = addCard(false), send = addCard(true), answer = el('span', { class: 'answer' });
		const scan = el('button', { onclick: () => request(name, { op: 'do', addr: 'sound.scan' }).then(a => showAnswer(answer, a)) }, 'Look for devices again');

		return { node: card('Play or send', el('p', { class: 'help' }, 'Calls and receivers have these buttons on their own pages.'), play.node, send.node, el('div', { class: 'row' }, scan, answer)),
			update: prog => { play.update(prog); send.update(prog); } };
	}

	return {
		show(main) {
			select = programSelect(isSound, () => changed());
			head = programHead(select);
			fault = ComputerSound.faultBox();
			start = el('button', { class: 'primary', onclick: () => {
				start.disabled = true;
				startProgram(SOUND, []).then(a => { if (!a.ok) ComputerSound.tell(SOUND + ' was not started', a.reason || a.error); changed(); });
			} }, 'Start');
			offer = card('Sound devices of the computer', el('p', { class: 'help' }, 'Calls and receivers can be played on the sound devices of the computer on which the programs run, and its microphone can speak into a call. The program ' + SOUND + ' does it. The sound in this browser does not need it.'), el('div', { class: 'row' }, start));
			place = el('div', {});
			partsFor = null;
			main.append(head.node, fault.node, offer, place);
		},
		update() {
			select.update();
			const name = select.value(), prog = App.programs[name];

			head.node.hidden = !prog;
			head.update();
			fault.update();
			offer.hidden = !!prog;
			start.disabled = !App.connected || App.children.some(c => c.program === SOUND && c.state !== 'ended');
			if (!prog) { place.replaceChildren(); partsFor = null; return; }
			if (partsFor !== prog) {
				partsFor = prog;
				parts = [soundsCard(name), startCard(name), devicesCard(name, false), devicesCard(name, true)];
				place.replaceChildren(...parts.map(p => p.node));
			}
			for (const p of parts) p.update(prog);
		},
	};
})();
