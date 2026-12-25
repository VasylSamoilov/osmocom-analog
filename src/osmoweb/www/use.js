/* Page 3, Use: what runs on the radios, chosen by task, started and stopped here */
'use strict';

/* A list of words from a text field, split at blanks */
function words(text) {
	return (text || '').trim().split(/\s+/).filter(w => w);
}

/* A frequency typed in MHz as the Hz the programs take */
function hzOf(text) {
	return String(Math.round(Number(text) * 1e6));
}

/* The tasks: what to do, the program that does it, the fields asked for, and the options made of
 * them. needs names the directions that the task uses at once; rxClock: the program keeps the
 * receive stream open as the clock while it sends. A field is [key, label, default, kind]; kind
 * 'check' is a checkbox, 'narrow' a short input. missing says what ready() still waits for. */
const TASKS = [
	{
		id: 'fm-listen', group: 'Listen', label: 'FM broadcast radio with RDS', program: 'osmoradio', page: 'radio', needs: ['rx'],
		fields: [['freq', 'Frequency (MHz)', '', 'narrow'], ['stereo', 'Stereo', true, 'check'], ['rds', 'RDS', true, 'check']],
		args: f => ['-R', '-f', hzOf(f.freq), '-M', 'fm'].concat(f.stereo ? ['-S'] : [], f.rds ? ['--rds'] : []),
		ready: f => Number(f.freq) > 0, missing: 'Give a frequency.',
	},
	{
		id: 'fm-send', group: 'Run', label: 'FM broadcast transmitter with RDS', program: 'osmoradio', page: 'radio', needs: ['tx'],
		fields: [['freq', 'Frequency (MHz)', '', 'narrow'], ['stereo', 'Stereo', true, 'check'], ['rds', 'RDS', true, 'check'],
			['pi', 'PI code (4 hex digits)', '', 'narrow'], ['ps', 'Station name (8 characters)', '', 'narrow'], ['text', 'Radio text', '', ''],
			['audio', 'Audio: wave file, empty: the test signal', '', '']],
		args: f => ['-T', '-f', hzOf(f.freq), '-M', 'fm', '--tx-always'].concat(f.stereo ? ['-S'] : [], f.rds ? ['--rds'] : [],
			f.rds && f.pi ? ['--pi', f.pi] : [], f.rds && f.ps ? ['--rds-set', 'ps=' + f.ps] : [], f.rds && f.text ? ['--rds-set', 'text=' + f.text] : [],
			f.audio ? ['-r', f.audio] : ['--tx-test-signal']),
		ready: f => Number(f.freq) > 0, missing: 'Give a frequency.',
	},
	{
		id: 'pager-listen', group: 'Listen', label: 'Pager messages on air', page: 'pager', needs: ['rx'],
		fields: [['system', 'System', 'pocsag', ['pocsag', 'flexpager', 'golay', 'ermes']], ['channels', 'Channels (MHz or numbers, blanks between)', '', '']],
		program: f => f.system,
		args: f => ['-R', '--headless'].concat(...words(f.channels).map(c => ['-k', c])),
		ready: f => words(f.channels).length > 0, missing: 'Give a channel.',
	},
	{
		id: 'pager-run', group: 'Run', label: 'Pager network', page: 'pager', needs: ['tx'], rxClock: true,
		fields: [['system', 'System', 'pocsag', ['pocsag', 'flexpager', 'golay', 'ermes']], ['channels', 'Channels (MHz or numbers, blanks between)', '', '']],
		program: f => f.system,
		args: f => ['-T', '--headless'].concat(...words(f.channels).map(c => ['-k', c])),
		ready: f => words(f.channels).length > 0, missing: 'Give a channel.',
	},
	{
		id: 'nmt', group: 'Run', label: 'NMT telephone network', program: 'nmt', page: 'overview', needs: ['rx', 'tx'],
		fields: [['system', 'System', '450', ['450', '900']], ['channels', 'Channel numbers (first one calling, blanks between)', '', ''],
			['area', 'Country and traffic area (such as SE,1)', '', 'narrow']],
		args: f => ['-N', f.system, '--headless'].concat(...words(f.channels).map(c => ['-k', c]), f.area ? ['-Y', f.area] : []),
		ready: f => words(f.channels).length > 0 && /^\w+,\w+$/.test(f.area), missing: 'Give a channel and the country with its traffic area.',
	},
	{
		id: 'amps', group: 'Run', label: 'AMPS telephone network', program: 'amps', page: 'overview', needs: ['rx', 'tx'],
		fields: [['channels', 'Channel numbers (first one control, blanks between)', '', ''], ['sid', 'System ID (empty: by the channel)', '', 'narrow']],
		args: f => ['--headless'].concat(...words(f.channels).map(c => ['-k', c]), f.sid ? ['-S', 'sid=' + f.sid] : []),
		ready: f => words(f.channels).length > 0, missing: 'Give a channel.',
	},
];

/* The last program started on this page: its child number, the page of its task, what became of it */
const Started = {
	child: 0,
	page: '',
	follow: false,		/* go to the page of the task once the program has its control socket */
	title: '',		/* of the error box, empty: no error */
	lines: '',
};

/* The last lines of an output, from the first one that names an error if there is one among them */
function lastErrors(text) {
	const last = plain(text || '').split('\n').map(l => l.trimEnd()).filter(l => l).slice(-12);
	const first = last.findIndex(l => /\b(ERROR|FATAL)\b/.test(l));

	return (first < 0 ? last.slice(-6) : last.slice(first)).join('\n');
}

App.pages.use = (() => {
	let task, rxRadio, txRadio, rxField, txField, shared, fieldsNode, extra, command, message, children, startButton, backendNote, failBox, failTitle, failText;
	let inputs = {}, values = load('use', {});

	const current = () => TASKS.find(t => t.id === task.value);

	function fieldValues() {
		const f = {};
		for (const [key, , def, kind] of current().fields) {
			const input = inputs[key];
			f[key] = input ? (kind === 'check' ? input.checked : input.value.trim()) : def;
		}
		return f;
	}

	/* The whole command line of the task as it would be started now; refused and missing say why it
	 * cannot be started */
	function compose() {
		const t = current();
		const f = fieldValues();
		const rx = rxRadio.value(), tx = txRadio.value();
		const prog = typeof t.program === 'function' ? t.program(f) : t.program;

		const backend = App.programs[App.names.find(n => n.startsWith('osmo-sdr-backend'))];
		const rate = backend ? valueOf(backend, 'sdr/rx', 'stream_rate') || valueOf(backend, 'sdr/tx', 'stream_rate') : null;
		const device = shared.checked ? ['--sdr-backend', backend ? backendSocket(backend) : '@osmocom-sdr-backend'].concat(rate ? ['--sdr-samplerate', String(rate)] : [])
			: radiosArgs(t.needs, rx, tx, t.rxClock);
		const refused = shared.checked ? (backend ? '' : 'No shared receiver runs: start it on page 2.') : radiosRefuse(t.needs, rx, tx);

		return { program: prog, args: t.args(f).concat(device, words(extra.value)), refused: refused, missing: t.ready(f) ? '' : t.missing };
	}

	function showFields() {
		const t = current();
		const kept = values[t.id] || {};

		inputs = {};
		fieldsNode.replaceChildren(...t.fields.map(([key, label, def, kind]) => {
			const stored = kept[key] !== undefined ? kept[key] : def;
			let input;
			if (kind === 'check') { input = el('input', { type: 'checkbox' }); input.checked = !!stored; }
			else if (Array.isArray(kind)) { input = el('select', {}, kind.map(k => el('option', { value: k }, k))); input.value = stored; }
			else { input = el('input', { type: 'text' }); input.value = stored; }
			input.addEventListener('input', changed);
			input.addEventListener('change', changed);
			inputs[key] = input;
			return labelled(label, input, null, kind === '' ? 'grow' : '');
		}));
		changed();
	}

	function start() {
		const c = compose();
		const page = current().page;

		values[current().id] = fieldValues();
		save('use', values);
		Object.assign(Started, { child: 0, page: page, follow: false, title: '', lines: '' });
		startProgram(c.program, c.args).then(a => {
			if (a.ok) Object.assign(Started, { child: a.started.child, follow: App.current === App.pages.use });
			else Started.title = c.program + ' was not started: ' + (a.reason || a.error);
			changed();
		});
	}

	/* The program started last: to the page of its task once it answers, its last lines when it has
	 * failed. Returns what it does now, empty when there is nothing to wait for. */
	function follow() {
		const c = Started.child && App.children.find(x => x.child === Started.child);

		if (!c) return '';
		if (c.state === 'ended') {
			Started.child = 0;
			Started.follow = false;
			if (c.code === 0) return '';
			request(BRIDGE, { op: 'output', child: c.child }).then(a => {
				Started.title = c.program + ' has ' + childState(c).text;
				Started.lines = lastErrors(a.text) || 'It has written nothing.';
				changed();
			});
			return '';
		}
		if (!Started.follow) return '';
		if (!App.names.some(n => App.programs[n] && App.programs[n].hello && App.programs[n].hello.pid === c.pid)) return 'Starting ' + c.program + ' ...';
		Started.follow = false;
		location.hash = '#' + Started.page;
		return '';
	}

	return {
		show(main) {
			task = el('select', { onchange: showFields }, ['Listen', 'Run'].map(g => el('optgroup', { label: g === 'Run' ? 'Run a network or a transmitter' : 'Listen' },
				TASKS.filter(t => t.group === g).map(t => el('option', { value: t.id }, t.label)))));
			rxRadio = radioSelect('rx');
			txRadio = radioSelect('tx');
			rxField = labelled('Receive with', rxRadio.node);
			txField = labelled('Send with', txRadio.node);
			shared = el('input', { type: 'checkbox', onchange: changed });
			fieldsNode = el('div', { class: 'row' });
			extra = el('input', { type: 'text', placeholder: 'as on the command line of the program' });
			extra.addEventListener('input', changed);
			command = el('code', { class: 'command' });
			message = el('span', { 'data-state': 'start' });
			startButton = el('button', { class: 'primary', onclick: start }, 'Start');
			backendNote = el('p', { class: 'help' });
			failTitle = el('strong', {});
			failText = el('pre', {});
			failBox = el('div', { class: 'error-box', role: 'alert', hidden: true }, failTitle, failText);
			children = childrenPanel();
			main.append(
				el('p', { class: 'steps' }, 'Choose what to do. Each task starts one program; several run at once. A task that receives and sends can use one full-duplex radio or two radios.'),
				card('Task',
					el('div', { class: 'row' }, labelled('What to do', task, null, 'task'), rxField, txField, labelled('From the shared receiver instead', shared)),
					fieldsNode,
					labelled('More options', extra, null, 'wide'),
					el('div', { class: 'field wide' }, el('span', { class: 'caption' }, 'Command'), command),
					el('div', { class: 'row start' }, startButton, message),
					failBox,
					backendNote),
				card('Started from here', children.node));
			showFields();
		},
		update() {
			const needs = current().needs;
			for (const [side, field, select] of [['rx', rxField, rxRadio], ['tx', txField, txRadio]]) {
				field.hidden = !needs.includes(side);
				select.update(needs.length > 1);
				select.node.disabled = shared.checked;
			}
			const c = compose();
			const doing = follow();
			setText(command, commandText(c.program, c.args));
			startButton.disabled = !!(c.refused || c.missing || doing) || !App.connected;
			setText(message, doing || c.refused || c.missing);
			message.className = 'state' + (!doing && c.refused ? ' warn' : '');
			failBox.hidden = !Started.title;
			setText(failTitle, Started.title);
			setText(failText, Started.lines);
			failText.hidden = !Started.lines;
			const backends = App.names.filter(n => n.startsWith('osmo-sdr-backend'));
			setText(backendNote, backends.length
				? 'A shared receiver runs (' + backends.join(', ') + '). With "From the shared receiver instead" a program takes its samples there; its channels must lie in the band of that receiver.'
				: 'Two programs on one radio need the shared receiver (osmo-sdr-backend, page 2); otherwise each program takes a radio for itself.');
			children.update();
		},
		hide() {
			Started.follow = false;
		},
	};
})();
