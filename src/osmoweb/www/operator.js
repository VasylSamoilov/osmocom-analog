/* The operator's telephone (program osmo-phone): dial, answer, and the sound of a call in both directions */
'use strict';

const OPERATOR = 'osmo-phone';
const OPERATOR_CALL = /^phone\/calls\/\d+$/;
const REJECTED = 21;	/* cause of ITU-T Q.850: call rejected */

/* The running telephones: programs that dial phones */
function operators() {
	return App.names.filter(n => App.programs[n] && metaOf(App.programs[n], 'phone', 'actions', 'call') && App.programs[n].components['phone/calls']);
}

/* A call from a phone that nobody has answered yet */
function ringsHere(prog, path) {
	return valueOf(prog, path, 'direction') === 'from_phone' && ['setup', 'alerting'].includes(valueOf(prog, path, 'state'));
}

/* The microphone of this browser, for one call at a time. It belongs to no page: the header has a button to
 * close it. It closes by itself with the call, the program and the connection. */
const Microphone = {
	open: null,		/* { program, path, media, context, handle } */
	message: '',		/* why it is not open */
	button: null,

	isOpen(name, path) {
		return !!this.open && this.open.program === name && this.open.path === path;
	},

	/* The sound as the microphone gives it: the phone gets no echo cancelling, noise reduction or automatic level */
	async start(name, path) {
		const own = { program: name, path: path, media: null, context: null, handle: null };

		this.stop();
		this.open = own;
		try {
			if (!navigator.mediaDevices) throw new Error('The browser gives a microphone only to a page at 127.0.0.1 or over HTTPS.');
			const media = await navigator.mediaDevices.getUserMedia({ audio: { echoCancellation: false, noiseSuppression: false, autoGainControl: false } });
			if (this.open !== own) { media.getTracks().forEach(t => t.stop()); return; }
			own.media = media;
			media.getTracks()[0].onended = () => { if (this.open === own) this.stop('The microphone was taken away.'); };
			own.context = new AudioContext({ sampleRate: 8000 });
			await own.context.audioWorklet.addModule('microphone.js');
			if (this.open !== own) return;
			const parts = new AudioWorkletNode(own.context, 'microphone', { numberOfOutputs: 0, channelCount: 1, channelCountMode: 'explicit' });
			own.handle = holdStream(name, path + '.microphone', null);
			parts.port.onmessage = e => sendFrames(own.handle, e.data);
			own.context.createMediaStreamSource(media).connect(parts);
		} catch (e) {
			if (this.open === own) this.stop(e.name === 'NotAllowedError' ? 'The browser has refused the microphone.' : e.name === 'NotFoundError' ? 'No microphone was found.' : e.message);
		}
	},

	stop(message) {
		const own = this.open;

		this.open = null;
		this.message = message || '';
		if (own && own.media) own.media.getTracks().forEach(t => t.stop());
		if (own && own.context) own.context.close();
		if (own) dropStream(own.handle);
		changed();
	},

	update() {
		const own = this.open, prog = own && App.programs[own.program];

		if (own && own.handle && own.handle.error) this.stop('The microphone is not taken: ' + own.handle.error);
		else if (own && (!prog || !prog.components[own.path] || valueOf(prog, own.path, 'state') !== 'active')) this.stop();
		if (!this.button) {
			this.button = el('button', { class: 'danger', onclick: () => this.stop(), title: 'The microphone of this browser is open for this call' });
			document.getElementById('playing').append(this.button);
		}
		this.button.hidden = !this.open;
		if (this.open) setText(this.button, 'Close the microphone, call ' + this.open.path.split('/').pop());
	},
};

/* The calls that ring here, in the header of every page */
const Ringing = {
	link: null,

	update() {
		const calls = [].concat(...operators().map(n => componentsOf(App.programs[n], OPERATOR_CALL).filter(p => ringsHere(App.programs[n], p)).map(p => valueOf(App.programs[n], p, 'caller') || 'unknown number')));

		if (!this.link) {
			this.link = el('a', { href: '#phones', class: 'ringing' });
			document.getElementById('playing').prepend(this.link);
		}
		this.link.hidden = !calls.length;
		setText(this.link, 'Call from ' + calls.join(', '));
	},
};

/* One running telephone: dialling, its calls, those that are over */
function operatorPanel(name) {
	const to = el('input', { type: 'text', required: true, pattern: '[!-~]{1,32}' }), from = el('input', { type: 'text' });
	const answer = el('span', { class: 'answer' }), sound = el('p', { class: 'answer bad' });
	const none = el('p', { class: 'help' }, 'No call now.');
	const table = keyedTable(['Call', 'State', 'Caller', 'Called', 'Since', '']);
	const ended = keyedTable(['Ended', 'Direction', 'Caller', 'Called', 'Answered for', 'Cause (Q.850)'], { Ended: 'time' });
	const before = el('div', {}, el('h3', {}, 'Calls before'), ended.node);
	const fault = ComputerSound.faultBox();
	const buttons = {}, hear = {};	/* hear: calls dialled or answered here, their sound is played once they are listed */
	const states = { setup: 'dialled', alerting: 'rings at the phone', active: 'answered', disconnect: 'over, tone' };

	const act = (path, action, args) => request(name, { op: 'do', addr: path + '.' + action, args: args || {} }).then(a => { if (a.ok) setText(answer, ''); else showAnswer(answer, a); });
	const dial = () => {
		if (!to.reportValidity()) return;
		request(name, { op: 'do', addr: 'phone.call', args: Object.assign({ to: to.value.trim() }, from.value.trim() ? { from: from.value.trim() } : {}) }).then(a => {
			if (!a.ok) { showAnswer(answer, a); return; }
			setText(answer, '');
			hear['phone/calls/' + a.result.call] = true;
			changed();
		});
	};

	to.addEventListener('keydown', e => { if (e.key === 'Enter') dial(); });

	function buttonsOf(path) {
		const player = Players.ofCall(name, path, ['received']);

		const b = {
			answer: el('button', { class: 'primary', onclick: () => { hear[path] = true; act(path, 'answer'); } }, 'Answer'),
			listen: el('button', { onclick: () => { if (player.held()) player.stop(); else player.start(); changed(); } }),
			microphone: el('button', { onclick: () => { if (Microphone.isOpen(name, path)) Microphone.stop(); else Microphone.start(name, path); changed(); } }),
			release: el('button', { class: 'danger', onclick: () => act(path, 'release', ringsHere(App.programs[name], path) ? { cause: REJECTED } : {}) }),
		};
		b.play = ComputerSound.button(name, path, false, ['received']);
		b.speak = ComputerSound.button(name, path, true, ['microphone']);
		b.all = el('div', { class: 'buttons' }, b.answer, b.listen, b.microphone, b.play.node, b.speak.node, b.release);
		return b;
	}

	return {
		node: el('div', {},
			el('div', { class: 'row' }, labelled('Number', to), labelled('Caller shown to the phone', from), el('button', { class: 'primary', onclick: dial }, 'Call'), answer),
			none, table.node, sound, fault.node, before),
		update: () => {
			const prog = App.programs[name];
			const rows = componentsOf(prog, OPERATOR_CALL), over = prog.events.filter(e => e.addr === 'phone/calls.ended');

			none.hidden = rows.length > 0;
			table.node.hidden = !rows.length;
			before.hidden = !over.length;
			table.update(rows, path => {
				const v = n => showValue(valueOf(prog, path, n), metaOf(prog, path, 'status', n));
				const state = valueOf(prog, path, 'state'), player = Players.ofCall(name, path, ['received']);
				const b = buttons[path] || (buttons[path] = buttonsOf(path));

				if (hear[path] && !player.held()) player.start();
				delete hear[path];
				b.answer.hidden = !ringsHere(prog, path);
				setText(b.listen, player.held() ? 'Stop listening' : 'Listen');
				setText(b.microphone, Microphone.isOpen(name, path) ? 'Close the microphone' : 'Open the microphone');
				b.microphone.disabled = state !== 'active';
				b.play.update();
				b.speak.update(state === 'active');
				setText(b.release, ringsHere(prog, path) ? 'Refuse' : 'Release');
				return [path.split('/').pop(), ringsHere(prog, path) ? { text: 'rings here', cls: 'warn' } : { text: states[state] || show(state), cls: state === 'active' ? 'good' : '' },
					v('caller'), v('called'), ageText((valueOf(prog, path, 'answered_at') || valueOf(prog, path, 'started_at')) * 1000), b.all];
			});
			for (const path of Object.keys(buttons)) {
				if (!rows.includes(path)) delete buttons[path];
			}
			setText(sound, Microphone.message);
			sound.hidden = !Microphone.message;
			fault.update();
			ended.update(over.map(e => String(e.number)), key => {
				const e = over.find(x => String(x.number) === key), v = e.values;

				return [when(e.t), v.direction === 'from_phone' ? 'from a phone' : 'to a phone', show(v.caller || null), show(v.called || null), v.duration == null ? 'not answered' : Math.round(v.duration) + ' s', show(v.cause)];
			});
		},
	};
}

/* The card on the page Phones: a button to start the telephone, then what it offers */
function operatorCard() {
	const state = { title: '', lines: '' }, failed = errorBox();
	const start = el('button', { class: 'primary', onclick: () => {
		child = 0;
		state.title = '';
		startProgram(OPERATOR, []).then(a => {
			if (a.ok) child = a.started.child;
			else state.title = OPERATOR + ' was not started: ' + (a.reason || a.error);
			changed();
		});
	} }, 'Start');
	const offer = el('div', {}, el('p', { class: 'help' }, 'Dials the phones of a network, and calls of phones ring here. The program ' + OPERATOR + ' does it. It finds a network by itself when both are the only Osmo-CC programs of this computer.'),
		el('div', { class: 'row' }, start), failed.node);
	const place = el('div', {});
	let child = 0, panels = {};

	return { node: card('Telephone', offer, place), update: () => {
		const names = operators(), started = App.children.find(c => c.child === child);

		if (started && started.state === 'ended') {
			child = 0;
			if (started.code !== 0) takeFailure(state, started);
		}
		start.disabled = !App.connected || (!!started && started.state !== 'ended');
		failed.update(state);
		offer.hidden = names.length > 0;
		if (names.join(' ') !== Object.keys(panels).join(' ')) {
			panels = Object.fromEntries(names.map(n => [n, panels[n] || operatorPanel(n)]));
			place.replaceChildren(...names.map(n => panels[n].node));
		}
		for (const n of names) panels[n].update();
	} };
}
