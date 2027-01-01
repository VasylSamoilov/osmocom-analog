/* The connection to the bridge and the model of the programs that all pages share */
'use strict';

const BRIDGE = 'osmo-web';

const App = {
	ws: null,
	connected: false,
	heardAt: 0,		/* the last message of the connection, and the last question whether it is alive (ms) */
	askedAt: 0,
	names: [],		/* running programs, as the bridge lists them */
	programs: {},		/* name -> { name, hello, components, values, events, synced } */
	children: [],		/* programs the bridge has started */
	outputs: {},		/* child number -> text */
	streams: {},		/* stream number -> { program, addr, channels, rate, onFrames } */
	streamWaiters: [],
	waiting: {},		/* "<name> <id>" -> function for the answer */
	nextId: 1,
	pages: {},		/* name -> { show(main), update(), hide() } */
	bridgeEvents: {},	/* name of an event of the bridge -> function of a page for it */
	current: null,
	dirty: false,
};

/* An element with attributes and children; a text child may be a string */
function el(tag, attrs, ...children) {
	const e = document.createElement(tag);
	for (const [k, v] of Object.entries(attrs || {})) {
		if (k === 'class') e.className = v;
		else if (k.startsWith('on')) e.addEventListener(k.slice(2), v);
		else if (v === true) e.setAttribute(k, '');
		else if (v !== false && v != null) e.setAttribute(k, v);
	}
	for (const c of children.flat()) {
		if (c == null) continue;
		e.append(c instanceof Node ? c : document.createTextNode(String(c)));
	}
	return e;
}

/* The text of an element, written only when it differs, so that a selection in it stays */
function setText(e, text) {
	if (e.textContent !== text) e.textContent = text;
}

/* A value as text: unknown values as a dash, control characters as glyphs */
function show(value) {
	if (value == null) return '\u2013';
	if (value === true) return 'yes';
	if (value === false) return 'no';
	if (Array.isArray(value)) return value.length ? value.map(show).join(typeof value[0] === 'object' ? '; ' : ', ') : '\u2013';
	if (typeof value === 'object') return Object.keys(value).filter(k => value[k] != null).map(k => k + ' ' + show(value[k])).join(', ');
	return String(value).replace(/\n/g, '\u240a').replace(/\r/g, '\u240d')
		.replace(/[\x00-\x1f\x7f]/g, c => '<0x' + c.charCodeAt(0).toString(16).toUpperCase().padStart(2, '0') + '>');
}

/* A frequency in Hz as MHz with the digits that matter */
function mhz(hz) {
	if (hz == null || hz === '') return '\u2013';
	return (Number(hz) / 1e6).toFixed(6).replace(/\.?0+$/, '') + ' MHz';
}

/* Text of a program's output without the control sequences of a terminal: colours, cursor, scroll region */
function plain(text) {
	return text.replace(/\x1b(?:\[[0-?]*[ -\/]*[@-~]|[0-9=>])/g, '');
}

function send(name, object) {
	if (App.ws && App.ws.readyState === WebSocket.OPEN)
		App.ws.send(name + ' ' + JSON.stringify(object));
}

/* A request to a program or to the bridge; the promise gives its answer, also one that refuses. Without a connection,
 * or when it or the program ends before the answer, that is { ok: false, lost: true, error }. */
function request(name, object) {
	if (!App.ws || App.ws.readyState !== WebSocket.OPEN)
		return Promise.resolve({ ok: false, lost: true, error: 'not connected' });
	return new Promise(resolve => {
		const id = App.nextId++;
		App.waiting[name + ' ' + id] = resolve;
		send(name, Object.assign({ id: id }, object));
	});
}

/* Answer the requests that wait for a program, or all without a name: nobody else will */
function refuseWaiting(error, name) {
	for (const [key, resolve] of Object.entries(App.waiting)) {
		if (name !== undefined && !key.startsWith(name + ' ')) continue;
		delete App.waiting[key];
		resolve({ ok: false, lost: true, error: error });
	}
}

/* The components of a program whose path matches a regular expression, sorted by path */
function componentsOf(prog, pattern) {
	return Object.keys(prog.components).filter(p => pattern.test(p)).sort((a, b) => a.localeCompare(b, undefined, { numeric: true }));
}

/* The value of <path>.<name> of a program */
function valueOf(prog, path, name) {
	return prog.values[path + '.' + name];
}

/* The description that list has given of an item of a component, or undefined */
function metaOf(prog, path, kind, name) {
	const c = prog.components[path];
	return c && (c[kind] || []).find(i => i.name === name);
}

function changed() {
	App.dirty = true;
}

/* Reads the values of a component that count time, at most once a second: a program does not tell
 * them as changes. */
function readCounting(prog, path) {
	const c = prog.components[path];
	const now = Date.now();

	if (!c || !(c.status || []).some(s => s.ticks)) return;
	if (prog.counted[path] && now - prog.counted[path] < 1000) return;
	prog.counted[path] = now;
	request(prog.name, { op: 'get', addr: path }).then(a => {
		for (const [key, value] of Object.entries(a.values || {})) {
			const addr = key.includes('.') ? key : path + '.' + key;
			if (addr.startsWith(path + '.')) prog.values[addr] = value;
		}
		changed();
	});
}

/* What list has answered: each component by its path */
function takeList(prog, answer) {
	for (const c of answer.components || [])
		prog.components[c.path] = c;
	changed();
}

function addProgram(name) {
	const prog = { name: name, hello: null, components: {}, values: {}, events: [], synced: false, asked: {}, counted: {} };
	App.programs[name] = prog;
	request(name, { op: 'hello' }).then(a => { if (a.ok) prog.hello = a; });
	request(name, { op: 'list' }).then(a => takeList(prog, a));
	request(name, { op: 'subscribe', addr: '', every: 0.5 });
	/* asked behind the subscription: an event may come twice, but none is missed */
	request(name, { op: 'history' }).then(a => { for (const e of a.events || []) takeHappened(prog, Object.assign({ past: true }, e)); changed(); });
}

/* Keep an event of a program in the order of the numbers, once */
function takeHappened(prog, e) {
	if (prog.events.some(x => x.number === e.number)) return;
	prog.events.push(e);
	prog.events.sort((a, b) => a.number - b.number);
	if (prog.events.length > 1000) prog.events.shift();
}

/* The running programs as the bridge has listed them */
function takePrograms(names) {
	App.names = names;
	for (const name of names) {
		if (!App.programs[name]) addProgram(name);
	}
	for (const name of Object.keys(App.programs)) {
		if (names.includes(name)) continue;
		delete App.programs[name];
		refuseWaiting(name + ' has ended before the answer', name);
	}
}

/* An event of a program: values, removed components, things that happened */
function takeEvent(prog, m) {
	const dot = (m.addr || '').lastIndexOf('.');
	const path = dot < 0 ? m.addr : m.addr.slice(0, dot);

	const describe = p => {
		if (prog.components[p] || prog.asked[p]) return;
		prog.asked[p] = true;
		request(prog.name, { op: 'list', addr: p }).then(a => takeList(prog, a));
	};

	if (m.event === 'snapshot' || m.event === 'changed') {
		prog.values[m.addr] = m.value;
		describe(path);
	} else if (m.event === 'added') {
		for (const [key, value] of Object.entries(m.values || {})) prog.values[m.addr + '.' + key] = value;
		describe(m.addr);
	} else if (m.event === 'removed') {
		for (const addr of Object.keys(prog.values)) {
			if (addr.startsWith(m.addr + '.') || addr.startsWith(m.addr + '/')) delete prog.values[addr];
		}
		for (const p of Object.keys(prog.components)) {
			if (p === m.addr || p.startsWith(m.addr + '/')) { delete prog.components[p]; delete prog.asked[p]; }
		}
	} else if (m.event === 'synced') {
		prog.synced = true;
	} else if (m.event === 'happened') {
		takeHappened(prog, m);
	}
}

function takeBridge(m) {
	if (m.event === 'programs') {
		takePrograms(m.programs);
	} else if (m.event === 'children') {
		App.children = m.children;
		for (const c of m.children) {
			if (App.outputs[c.child] !== undefined) continue;
			App.outputs[c.child] = '';
			request(BRIDGE, { op: 'output', child: c.child }).then(a => { if (a.ok) App.outputs[c.child] = plain(a.text); });
		}
	} else if (m.event === 'output') {
		const text = plain((App.outputs[m.child] || '') + m.text);
		App.outputs[m.child] = text.length > 60000 ? text.slice(-40000) : text;
	} else if (m.event === 'disconnected') {
		/* told once for each request that is not answered; a program that runs again under its name is asked anew */
		refuseWaiting(m.program + ' has ended before the answer', m.program);
		if (!App.programs[m.program]) return;
		delete App.programs[m.program];
		setTimeout(() => { if (App.names.includes(m.program) && !App.programs[m.program]) addProgram(m.program); }, 500);
	} else if (App.bridgeEvents[m.event]) {
		App.bridgeEvents[m.event](m);
	} else if (m.event === 'stream') {
		const i = App.streamWaiters.findIndex(w => w.program === m.program && w.addr === m.addr);
		if (i >= 0) {
			const w = App.streamWaiters.splice(i, 1)[0];
			App.streams[m.stream] = { program: m.program, addr: m.addr, channels: m.channels, rate: m.rate, onFrames: w.onFrames };
			w.handle.stream = m.stream;
		}
	}
}

function takeText(text) {
	const space = text.indexOf(' ');
	const name = text.slice(0, space);
	let m;

	try { m = JSON.parse(text.slice(space + 1)); } catch (e) { return; }
	changed();
	if (m.id != null && App.waiting[name + ' ' + m.id]) {
		const resolve = App.waiting[name + ' ' + m.id];
		delete App.waiting[name + ' ' + m.id];
		resolve(m);
		return;
	}
	if (name === BRIDGE) takeBridge(m);
	else if (App.programs[name] && m.event) takeEvent(App.programs[name], m);
}

/* A message of a stream: its number, the values of a frame, then the frames */
function takeBinary(buffer) {
	const head = new Uint32Array(buffer, 0, 2);
	const stream = App.streams[head[0]];

	if (stream && stream.onFrames)
		stream.onFrames(new Float32Array(buffer, 8), head[1], stream);
}

/* Samples for a stream to a program, in the form of those that come. They are left out while the connection
 * is so slow that SEND_WAITING_MAX bytes of others wait. */
const SEND_WAITING_MAX = 32000;		/* one second at 8000 samples per second */

function sendFrames(handle, samples) {
	const stream = App.streams[handle.stream];

	if (!stream || App.ws.readyState !== WebSocket.OPEN || App.ws.bufferedAmount > SEND_WAITING_MAX) return;
	const message = new Uint32Array(2 + samples.length);
	message[0] = handle.stream;
	message[1] = stream.channels;
	new Float32Array(message.buffer, 8).set(samples);
	App.ws.send(message);
}

/* Hold a stream of a program; onFrames gets (values, channels, stream), null for a stream to the program.
 * Returns a handle for dropStream */
function holdStream(name, addr, onFrames) {
	const handle = { program: name, addr: addr, stream: 0 };

	App.streamWaiters.push({ program: name, addr: addr, onFrames: onFrames, handle: handle });
	request(name, { op: 'stream', addr: addr }).then(a => {
		if (!a.ok) {
			App.streamWaiters = App.streamWaiters.filter(w => w.handle !== handle);
			handle.error = a.reason || a.error;
		}
	});
	return handle;
}

function dropStream(handle) {
	if (!handle) return;
	App.streamWaiters = App.streamWaiters.filter(w => w.handle !== handle);
	if (handle.stream) delete App.streams[handle.stream];
	send(handle.program, { op: 'unstream', addr: handle.addr });
}

const LINK_QUIET_MS = 5000;	/* without a message until the bridge is asked for one */
const LINK_LOST_MS = 8000;	/* without an answer, or without a connection */

/* The connection has ended: nothing of it is valid any more, a new one is made */
function lost() {
	App.connected = false;
	App.programs = {};
	App.names = [];
	App.streams = {};
	refuseWaiting('the connection was lost before the answer');
	changed();
	setTimeout(connect, 2000);
}

/* A device that has slept or changed its network is not told that its connection is gone: only a question
 * without an answer shows it */
function watchLink() {
	const ws = App.ws, now = Date.now();

	if (!ws || ws.readyState > WebSocket.OPEN) return;
	if (ws.readyState === WebSocket.OPEN && App.askedAt <= App.heardAt) {
		if (now - App.heardAt < LINK_QUIET_MS) return;
		App.askedAt = now;
		send(BRIDGE, { op: 'children' });
	} else if (now - App.askedAt >= LINK_LOST_MS) {
		ws.onopen = ws.onmessage = ws.onclose = null;
		ws.close();
		App.ws = null;
		lost();
	}
}

function connect() {
	const ws = new WebSocket((location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + '/ws');

	ws.binaryType = 'arraybuffer';
	App.ws = ws;
	App.askedAt = Date.now();
	ws.onopen = () => { App.connected = true; App.heardAt = Date.now(); changed(); };
	ws.onmessage = e => { App.heardAt = Date.now(); if (typeof e.data === 'string') takeText(e.data); else takeBinary(e.data); };
	ws.onclose = lost;
}

/* What the user has chosen, kept in the browser */
function load(key, fallback) {
	try {
		const text = localStorage.getItem('osmo-web.' + key);
		return text ? JSON.parse(text) : fallback;
	} catch (e) {
		return fallback;
	}
}

function save(key, value) {
	try { localStorage.setItem('osmo-web.' + key, JSON.stringify(value)); } catch (e) { /* kept for this visit only */ }
}

function showPage() {
	const name = location.hash.slice(1).split('/')[0];
	const page = App.pages[name] || App.pages[document.querySelector('#tabs a').dataset.page];
	const main = document.getElementById('page');

	if (App.current && App.current.hide) App.current.hide();
	App.current = page;
	for (const a of document.querySelectorAll('#tabs a'))
		a.classList.toggle('current', App.pages[a.dataset.page] === page);
	main.replaceChildren();
	page.show(main);
	page.update();
}

function tick() {
	const link = document.getElementById('link');

	watchLink();
	setText(link, App.connected ? 'connected, ' + App.names.length + ' running' : 'not connected');
	link.className = 'state ' + (App.connected ? 'good' : 'bad');
	Players.update();
	Microphone.update();
	Ringing.update();
	ComputerSound.update();
	if (App.dirty && App.current) {
		App.dirty = false;
		App.current.update();
	}
}
