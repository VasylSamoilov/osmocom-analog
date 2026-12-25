/* Parts that several pages use: values with their units, the table of a component, action forms, logs */
'use strict';

/* A moment given as seconds since 1970, or as a text of a date, in local time with its age */
function when(value) {
	const ms = typeof value === 'number' ? value * 1000 : Date.parse(value);
	if (value == null || value === '' || value === 0 || Number.isNaN(ms)) return '\u2013';
	const age = Math.round((Date.now() - ms) / 1000);
	const ago = age < 0 ? '' : age < 90 ? age + ' s ago' : age < 5400 ? Math.round(age / 60) + ' min ago' : Math.round(age / 3600) + ' h ago';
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

function inputSet(input, meta, value) {
	if (meta.type === 'bool') input.checked = !!value;
	else input.value = value == null ? '' : String(value);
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

/* The table of one component: settings that can be changed, status, actions. names limits it to
 * these items in this order; update() brings in new items and values. */
function componentPanel(name, path, names) {
	const table = el('table', {});
	const rows = {};
	const wanted = n => !names || names.includes(n);

	function settingRow(prog, meta) {
		const input = inputFor(meta);
		const result = el('td', { class: 'answer' });
		const row = { input: input, meta: meta, edited: false };
		const apply = () => {
			row.edited = false;
			request(name, { op: 'set', addr: path + '.' + meta.name, value: inputGet(input, meta) }).then(a => showAnswer(result, a));
		};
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
		const inputs = (meta.args || []).map(a => ({ meta: a, input: inputFor(a) }));
		const result = el('td', { class: 'answer' });
		const run = () => {
			const args = {}, wrong = inputs.find(i => i.input.checkValidity && !i.input.checkValidity());
			if (wrong) { wrong.input.reportValidity(); return; }
			for (const i of inputs) {
				const v = inputGet(i.input, i.meta);
				if (v !== null && v !== '' && v !== i.meta.default) args[i.meta.name] = v;
			}
			request(name, { op: 'do', addr: path + '.' + meta.name, args: args }).then(a => showAnswer(result, a));
		};
		for (const i of inputs) inputSet(i.input, i.meta, i.meta.default);
		return { tr: el('tr', {}, el('td', { class: 'name' }, el('button', { onclick: run, title: meta.help || '' }, meta.name)),
			el('td', {}, el('div', { class: 'row' }, inputs.map(i => el('label', { title: i.meta.help || '' }, i.meta.name + (i.meta.required ? ' *' : '') + (i.meta.unit ? ' (' + i.meta.unit + ')' : ''), i.input)))),
			el('td', { class: 'help' }, meta.help || ''), result) };
	}

	function update() {
		const prog = App.programs[name];
		const c = prog && prog.components[path];
		if (!c) return;
		readCounting(prog, path);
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
	const cells = items.map(i => ({ get: i[1], td: el('td', {}) }));
	const table = el('table', {}, items.map((i, n) => el('tr', {}, el('th', {}, i[0]), cells[n].td)));

	return { node: table, update: () => { for (const c of cells) setText(c.td, String(c.get())); } };
}

/* A table whose rows are kept by a key: a row is changed in place and new ones go to the end */
function keyedTable(headers) {
	const body = el('tbody', {});
	const table = el('table', {}, el('thead', {}, el('tr', {}, headers.map(h => el('th', {}, h)))), body);
	const rows = {};

	function update(keys, cells) {
		for (const key of keys) {
			if (!rows[key]) {
				rows[key] = el('tr', {}, headers.map(() => el('td', {})));
				body.append(rows[key]);
			}
			cells(key).forEach((c, i) => {
				const td = rows[key].children[i];
				if (c instanceof Node) { if (td.firstChild !== c) td.replaceChildren(c); } else setText(td, String(c));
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
	const select = el('select', { onchange: () => onchange(select.value) });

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

/* The programs the bridge has started, with their state, stop and forget, and the output of one */
function childrenPanel() {
	const table = keyedTable(['', 'Program', 'State', 'Started', 'Command', '']);
	const log = logBox();
	const buttons = {};
	let shown = null;

	function update() {
		const keys = App.children.map(c => String(c.child));
		table.update(keys, key => {
			const c = App.children.find(x => String(x.child) === key);
			if (!buttons[key]) {
				buttons[key] = {
					show: el('button', { onclick: () => { shown = c.child; changed(); } }, 'Output'),
					act: el('button', { onclick: () => request(BRIDGE, { op: App.children.find(x => String(x.child) === key).state === 'ended' ? 'forget' : 'stop', child: Number(key) }) }),
				};
			}
			setText(buttons[key].act, c.state === 'ended' ? 'Forget' : 'Stop');
			buttons[key].act.disabled = c.state === 'stopping';
			return [buttons[key].show, c.program, c.state === 'ended' ? 'ended, ' + (c.code < 0 ? 'signal ' + -c.code : 'exit code ' + c.code) : c.state,
				when(c.started), c.program + ' ' + c.args.join(' '), buttons[key].act];
		});
		for (const key of Object.keys(buttons)) {
			if (!keys.includes(key)) delete buttons[key];
		}
		if (shown != null && !keys.includes(String(shown))) shown = null;
		if (shown == null && App.children.length) shown = App.children[App.children.length - 1].child;
		log.update(shown == null ? '' : (App.outputs[shown] || ''));
	}

	return { node: el('div', {}, table.node, log.node), update: update };
}

/* Start a program through the bridge; the promise gives the answer */
function startProgram(prog, args) {
	return request(BRIDGE, { op: 'start', program: prog, args: args });
}
