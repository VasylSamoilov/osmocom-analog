/* Parts that several pages use: values with their units, the table of a component, action forms, logs */
'use strict';

/* The age of a moment given in ms since 1970, empty for one that is still to come */
function ageText(ms) {
	const age = Math.round((Date.now() - ms) / 1000);

	return age < 0 ? '' : age < 90 ? age + ' s ago' : age < 5400 ? Math.round(age / 60) + ' min ago' : age < 172800 ? Math.round(age / 3600) + ' h ago' : Math.round(age / 86400) + ' days ago';
}

/* A moment given as seconds since 1970, or as a text of a date, in local time with its age */
function when(value) {
	const ms = typeof value === 'number' ? value * 1000 : Date.parse(value);
	if (value == null || value === '' || value === 0 || Number.isNaN(ms)) return '\u2013';
	const ago = ageText(ms);
	return new Date(ms).toLocaleString() + (ago ? ' (' + ago + ')' : '');
}

/* A value for people by what list says of it, with its unit */
function showValue(value, meta) {
	const unit = meta && meta.unit ? ' ' + meta.unit : '';

	if (value == null) return '\u2013';
	if (meta && meta.type === 'time') return when(value);
	if (Array.isArray(value) && unit) return value.map(x => showValue(x, meta)).join(', ');
	if (meta && meta.unit === 'Hz' && typeof value === 'number' && Math.abs(value) >= 1e6) return mhz(value);
	if (typeof value === 'number' && !Number.isInteger(value)) return String(Math.round(value * 1000) / 1000) + unit;
	return show(value) + unit;
}

/* An input for a setting or an argument of an action, by its type */
function inputFor(meta) {
	if (meta.type === 'bool') return el('input', { type: 'checkbox' });
	if (meta.choices) return el('select', {}, (meta.type === 'enum' ? [] : ['']).concat(meta.choices).map(c => el('option', { value: c }, c || 'default')));
	return el('input', { type: 'text', class: (meta.type === 'string') ? '' : 'narrow', maxlength: meta.length || null, required: meta.required || null, pattern: meta.pattern || null });
}

function inputGet(input, meta) {
	if (meta.type === 'bool') return input.checked;
	if (meta.type === 'int' || meta.type === 'double') return input.value.trim() === '' ? null : Number(input.value);
	return input.value;
}

const NO_NUMBER = { ok: false, reason: 'not a number' };

function inputSet(input, meta, value) {
	if (meta.type === 'bool') input.checked = !!value;
	else input.value = value == null ? '' : String(value);
}

/* An input with its label: above it, or to the right of a checkbox. hint is an element below it. */
function labelled(text, input, hint, cls) {
	if (input.type === 'checkbox') return el('label', { class: 'check' }, input, el('span', {}, text));
	return el('label', { class: 'field' + (cls ? ' ' + cls : '') }, el('span', { class: 'caption' }, text), input, hint);
}

/* What a program has answered to a set or an action, in a few words */
function answerText(a) {
	if (!a.ok) return (a.reason || a.error || 'refused');
	if (a.unchanged) return 'unchanged';
	const parts = [];
	if (a.applied) parts.push(a.applied === 'live' ? 'applied' : 'applied, ' + a.applied);
	if (a.notice) parts.push(a.notice);
	if (a.result !== undefined) parts.push(typeof a.result === 'object' ? JSON.stringify(a.result) : String(a.result));
	return parts.join('; ') || 'done';
}

function showAnswer(cell, a) {
	setText(cell, answerText(a));
	cell.className = 'answer ' + (a.ok ? 'good' : 'bad');
}

/* The button that takes a message out of a queue; answer shows why it was not taken out */
function cancelButton(name, path, answer) {
	const button = el('button', { onclick: () => {
		button.disabled = true;
		request(name, { op: 'do', addr: path + '.cancel' }).then(a => {
			button.disabled = false;
			if (a.ok) setText(answer, '');
			else showAnswer(answer, { ok: false, reason: 'Number ' + path.slice(path.lastIndexOf('/') + 1) + ' is not cancelled: ' + answerText(a) });
		});
	} }, 'Cancel');

	return button;
}

/* The table of one component: settings that can be changed, status, actions. names limits it to
 * these items in this order; update() brings in new items and values. given: arguments of the actions
 * by name that are sent with these values and not asked for. */
function componentPanel(name, path, names, given) {
	const table = el('table', { class: 'values' }, el('colgroup', {}, ['name', 'value', 'about', 'answer'].map(c => el('col', { class: c }))));
	const rows = {};
	let shownProg = null;
	const wanted = n => !names || names.includes(n);

	function settingRow(prog, meta) {
		const input = inputFor(meta);
		const result = el('td', { class: 'answer' });
		const row = { input: input, meta: meta, edited: false };
		const apply = () => {
			const value = inputGet(input, meta), text = input.value;
			if (Number.isNaN(value)) { showAnswer(result, NO_NUMBER); return; }
			request(name, { op: 'set', addr: path + '.' + meta.name, value: value }).then(a => {
				/* a refused value stays in the input to be corrected */
				if (a.ok && input.value === text) row.edited = false;
				showAnswer(result, a);
			});
		};
		input.setAttribute('aria-label', meta.name + (meta.unit ? ' (' + meta.unit + ')' : ''));
		input.addEventListener('input', () => { row.edited = true; });
		input.addEventListener('change', apply);
		row.tr = el('tr', {}, el('td', { class: 'name', title: meta.help || '' }, meta.name), el('td', {}, input, meta.unit ? el('span', { class: 'unit' }, ' ' + meta.unit) : null),
			el('td', { class: 'help' }, (meta.apply && meta.apply !== 'live' ? '[' + meta.apply + '] ' : '') + (meta.help || '')), result);
		return row;
	}

	function statusRow(meta) {
		const value = el('td', {});
		return { value: value, meta: meta, tr: el('tr', {}, el('td', { class: 'name', title: meta.help || '' }, meta.name), value, el('td', { class: 'help' }, meta.help || ''), el('td', {})) };
	}

	function actionRow(meta) {
		const inputs = (meta.args || []).filter(a => !given || given[a.name] === undefined).map(a => ({ meta: a, input: inputFor(a) }));
		const result = el('td', { class: 'answer' });
		const run = () => {
			const args = {}, wrong = inputs.find(i => i.input.checkValidity && !i.input.checkValidity());
			if (wrong) { wrong.input.reportValidity(); return; }
			for (const i of inputs) {
				const v = inputGet(i.input, i.meta);
				if (Number.isNaN(v)) { showAnswer(result, { ok: false, reason: i.meta.name + ': ' + NO_NUMBER.reason }); return; }
				if (v !== null && v !== '' && v !== i.meta.default) args[i.meta.name] = v;
			}
			for (const a of meta.args || []) {
				if (given && given[a.name] !== undefined) args[a.name] = given[a.name];
			}
			/* a second click while the first one waits would do it twice */
			button.disabled = true;
			request(name, { op: 'do', addr: path + '.' + meta.name, args: args }).then(a => { button.disabled = false; showAnswer(result, a); });
		};
		const button = el('button', { onclick: run, title: meta.help || '' }, meta.name);
		for (const i of inputs) inputSet(i.input, i.meta, i.meta.default);
		return { tr: el('tr', {}, el('td', { class: 'name' }, button),
			el('td', { colspan: 2 }, inputs.length ? el('div', { class: 'row' }, inputs.map(i => {
				const label = labelled(i.meta.name + (i.meta.required ? ' *' : '') + (i.meta.unit ? ' (' + i.meta.unit + ')' : ''), i.input);
				label.title = i.meta.help || '';
				return label;
			})) : null, el('div', { class: 'help' }, meta.help || '')), result) };
	}

	function update() {
		const prog = App.programs[name];
		const c = prog && prog.components[path];
		if (!c) return;
		readCounting(prog, path);
		/* what was typed for a program that has ended is not for the next one of its name */
		if (shownProg !== prog) {
			for (const row of Object.values(rows)) row.edited = false;
			shownProg = prog;
		}
		for (const meta of c.settings || []) {
			const key = 's.' + meta.name;
			if (!wanted(meta.name)) continue;
			if (!rows[key]) { rows[key] = settingRow(prog, meta); table.append(rows[key].tr); }
			const row = rows[key];
			if (!row.edited && document.activeElement !== row.input) inputSet(row.input, meta, prog.values[path + '.' + meta.name]);
		}
		for (const meta of c.status || []) {
			const key = 't.' + meta.name;
			if (!wanted(meta.name)) continue;
			if (!rows[key]) { rows[key] = statusRow(meta); table.append(rows[key].tr); }
			setText(rows[key].value, showValue(prog.values[path + '.' + meta.name], meta));
		}
		for (const meta of c.actions || []) {
			const key = 'a.' + meta.name;
			if (!wanted(meta.name)) continue;
			if (!rows[key]) { rows[key] = actionRow(meta); table.append(rows[key].tr); }
		}
	}

	return { node: table, update: update };
}

/* Named values in a fixed grid: items are [label, function that gives the text] */
function factTable(items) {
	const cells = items.map(i => ({ get: i[1], text: el('span', {}) }));
	const table = el('table', { class: 'pairs' }, items.map((i, n) => el('tr', {}, el('th', {}, i[0]), el('td', {}, cells[n].text, i[2] ? ' ' : null, i[2] || null))));

	return { node: table, update: () => { for (const c of cells) setText(c.text, String(c.get())); } };
}

/* A table whose rows are kept by a key: a row is changed in place and new ones go to the end.
 * classes gives the class of a column by its header: 'time', 'num', 'wrap' for a long
 * text that may break anywhere, or 'words' for one that breaks between words.
 * A cell is a text, an element, or { text, cls } for a text with a class. */
function keyedTable(headers, classes) {
	const classOf = h => (classes || {})[h] || '';
	const body = el('tbody', {});
	const table = el('table', { class: 'keyed' }, el('thead', {}, el('tr', {}, headers.map(h => el('th', { class: classOf(h) }, h)))), body);
	const rows = {};

	function update(keys, cells) {
		for (const key of keys) {
			if (!rows[key]) {
				rows[key] = el('tr', {}, headers.map(h => el('td', { class: classOf(h) })));
				body.append(rows[key]);
			}
			cells(key).forEach((c, i) => {
				const td = rows[key].children[i];
				if (c instanceof Node) {
					if (td.firstChild !== c) td.replaceChildren(c);
				} else if (c !== null && typeof c === 'object') {
					setText(td, c.text);
					td.className = c.cls;
				} else {
					setText(td, String(c));
				}
			});
		}
		for (const key of Object.keys(rows)) {
			if (!keys.includes(key)) { rows[key].remove(); delete rows[key]; }
		}
	}

	return { node: table, update: update, rows: rows };
}

/* A log that stays at its end while the reader is there */
function logBox() {
	const pre = el('pre', { class: 'log' });
	let shown = '';

	return {
		node: pre,
		update: text => {
			if (text === shown) return;
			const atEnd = pre.scrollTop + pre.clientHeight >= pre.scrollHeight - 4;
			shown = text;
			pre.textContent = text;
			if (atEnd) pre.scrollTop = pre.scrollHeight;
		},
	};
}

/* A select of the running programs that pass a test; keeps the choice while it runs */
function programSelect(test, onchange) {
	/* the page changes with the choice, before a click can reach the program chosen before */
	const select = el('select', { onchange: () => { onchange(select.value); App.current.update(); } });

	return {
		node: select,
		value: () => select.value,
		update: () => {
			const names = App.names.filter(n => App.programs[n] && test(App.programs[n]));
			const have = Array.from(select.options).map(o => o.value);
			if (names.join('\n') === have.join('\n')) return;
			const keep = select.value;
			select.replaceChildren(...names.map(n => el('option', { value: n }, n)));
			if (names.includes(keep)) select.value = keep;
			onchange(select.value);
		},
	};
}

/* What config.save has done, in words */
function savedText(r) {
	const wins = r.saved.filter(s => s.command_line_wins).map(s => s.setting);

	return [r.saved.length + ' saved in ' + r.file,
		wins.length ? 'the command line has another value for the next start: ' + wins.join(', ') : '',
		r.not_saved.length ? 'not saved: ' + r.not_saved.map(s => s.setting + ' (' + s.why + ')').join(', ') : ''].filter(x => x).join('; ');
}

/* What config.revert has done, in words */
function revertedText(r) {
	return [r.reverted.length + ' undone', r.not_reverted.length ? 'not undone: ' + r.not_reverted.map(s => s.setting + ' (' + s.why + ')').join(', ') : ''].filter(x => x).join('; ');
}

/* The head of a page for one program: its select, the settings that are changed and not saved, and
 * the buttons that save them or give them the values again that they had */
function programHead(select) {
	const answer = el('span', { class: 'answer' });
	const saveButton = el('button', { onclick: () => run('save', {}, savedText) }, 'Save the settings');
	const undoButton = el('button', { onclick: () => run('revert', {}, revertedText) }, 'Undo all');
	const count = el('summary', {});
	const table = keyedTable(['Setting', 'Before', 'Now', ''], { Setting: 'mono', Before: 'words', Now: 'words' });
	const more = el('p', { class: 'help' });
	const list = el('details', {}, count, table.node, more);
	const undo = {};
	let shownFor = null;

	function run(action, args, text) {
		const name = select.value();

		request(name, { op: 'do', addr: 'config.' + action, args: args }).then(a => {
			if (name !== select.value()) return;
			const left = a.ok && (a.result.not_saved || a.result.not_reverted).length;
			setText(answer, a.ok ? text(a.result) : answerText(a));
			answer.className = 'answer ' + (!a.ok ? 'bad' : left ? 'warn' : 'good');
		});
	}

	return {
		node: el('div', {}, el('div', { class: 'row' }, labelled('Program', select.node), saveButton, undoButton, answer), list),
		update: () => {
			const name = select.value(), prog = App.programs[name];
			const unsaved = (prog && prog.values['config.unsaved']) || [];
			const changes = (prog && prog.values['config.changed']) || 0;
			const noFile = !!prog && !prog.values['config.file'];

			if (shownFor !== name) { shownFor = name; setText(answer, ''); }
			list.hidden = !prog || !prog.components.config;
			saveButton.disabled = !changes || noFile;
			saveButton.title = noFile ? 'The program was started without a config file (--no-config)' : 'Write them into ' + (prog ? prog.values['config.file'] : 'the config file');
			undoButton.disabled = !changes;
			setText(count, 'Settings not saved: ' + (changes || 'none'));
			table.node.hidden = !unsaved.length;
			setText(more, changes > unsaved.length ? (changes - unsaved.length) + ' more' : '');
			more.hidden = changes <= unsaved.length;
			table.update(unsaved.map(u => u.setting), key => {
				const u = unsaved.find(x => x.setting === key), dot = key.lastIndexOf('.');
				const meta = metaOf(prog, key.slice(0, dot), 'settings', key.slice(dot + 1));

				if (!undo[key]) undo[key] = el('button', { onclick: () => run('revert', { setting: key }, revertedText) }, 'Undo');
				return [key, showValue(u.saved, meta), showValue(u.value, meta), undo[key]];
			});
		},
	};
}

/* The state of a started program as { text, cls }; a negative code is the signal that has ended it */
function childState(c) {
	if (c.state !== 'ended') return { text: c.state, cls: c.state === 'running' ? 'good' : 'dim' };
	if (c.code === 0) return { text: 'ended (exit code 0)', cls: 'dim' };
	if (c.code === 127) return { text: 'failed (not installed)', cls: 'bad' };
	return { text: 'failed (' + (c.code < 0 ? 'signal ' + -c.code : 'exit code ' + c.code) + ')', cls: 'bad' };
}

/* The last lines of an output, from the first one that names an error if there is one among them */
function lastErrors(text) {
	const last = plain(text || '').split('\n').map(l => l.trimEnd()).filter(l => l).slice(-12);
	const first = last.findIndex(l => /\b(ERROR|FATAL)\b/.test(l));

	return (first < 0 ? last.slice(-6) : last.slice(first)).join('\n');
}

/* Puts into state = { title, lines } how a started program that has ended with an error did so */
function takeFailure(state, child) {
	request(BRIDGE, { op: 'output', child: child.child }).then(a => {
		state.title = child.program + ' has ' + childState(child).text;
		state.lines = a.ok ? lastErrors(a.text) || 'It has written nothing.' : 'Its output is not known: ' + answerText(a);
		changed();
	});
}

/* The box with such a state; it is hidden while the title is empty */
function errorBox() {
	const title = el('strong', {}), text = el('pre', {});
	const node = el('div', { class: 'error-box', role: 'alert', hidden: true }, title, text);

	return { node: node, update: state => { node.hidden = !state.title; setText(title, state.title); setText(text, state.lines); text.hidden = !state.lines; } };
}

/* The programs the bridge has started, with their state, stop and forget, and the output of one */
function childrenPanel() {
	const table = keyedTable(['Program', 'State', 'Started', 'Command', 'Output', ''], { State: 'state-cell', Started: 'time', Command: 'wrap mono' });
	const log = logBox();
	const logTitle = el('h3', {});
	const none = el('p', { class: 'help' }, 'Nothing has been started from here.');
	const some = el('div', {}, table.node, logTitle, log.node);
	const buttons = {};
	let shown = null;

	function update() {
		const keys = App.children.map(c => String(c.child));
		none.hidden = keys.length > 0;
		some.hidden = !keys.length;
		table.update(keys, key => {
			const c = App.children.find(x => String(x.child) === key);
			if (!buttons[key]) {
				buttons[key] = {
					show: el('button', { onclick: () => { shown = c.child; changed(); } }, 'Show'),
					stop: el('button', { class: 'act danger', onclick: () => request(BRIDGE, { op: 'stop', child: Number(key) }) }, 'Stop'),
					forget: el('button', { class: 'act', onclick: () => request(BRIDGE, { op: 'forget', child: Number(key) }) }, 'Forget'),
				};
			}
			buttons[key].stop.disabled = c.state === 'stopping';
			const state = childState(c);
			return [c.program, { text: state.text, cls: 'state-cell ' + state.cls },
				when(c.started), commandText(c.program, c.args), buttons[key].show, c.state === 'ended' ? buttons[key].forget : buttons[key].stop];
		});
		for (const key of Object.keys(buttons)) {
			if (!keys.includes(key)) delete buttons[key];
		}
		if (shown != null && !keys.includes(String(shown))) shown = null;
		if (shown == null && App.children.length) shown = App.children[App.children.length - 1].child;
		for (const key of keys) buttons[key].show.setAttribute('aria-pressed', String(shown) === key);
		const c = App.children.find(x => x.child === shown);
		setText(logTitle, c ? 'Output of ' + c.program + ', started ' + new Date(c.started * 1000).toLocaleTimeString() : '');
		log.update(shown == null ? '' : (App.outputs[shown] || ''));
	}

	return { node: el('div', {}, none, some), update: update };
}

/* A command line as it could be typed: an argument with blanks or quotes in quotes */
function commandText(program, args) {
	return program + ' ' + args.map(a => /[\s"']/.test(a) ? JSON.stringify(a) : a).join(' ');
}

/* A titled group of a page */
function card(title, ...children) {
	return el('section', { class: 'card' }, title ? el('h2', {}, title) : null, ...children);
}

/* Start a program through the bridge; the promise gives the answer */
function startProgram(prog, args) {
	return request(BRIDGE, { op: 'start', program: prog, args: args }).then(a => {
		/* the list with the new program comes after the answer */
		if (a.ok && !App.children.some(c => c.child === a.started.child)) App.children.push(a.started);
		return a;
	});
}
