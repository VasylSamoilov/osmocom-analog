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
 * them. A field is [key, label, default, kind]; kind 'check' is a checkbox, 'narrow' a short input. */
const TASKS = [
	{
		id: 'fm-listen', group: 'Listen', label: 'FM broadcast radio with RDS', program: 'osmoradio', page: 'radio',
		fields: [['freq', 'Frequency (MHz)', '', 'narrow'], ['stereo', 'Stereo', true, 'check'], ['rds', 'RDS', true, 'check']],
		args: f => ['-R', '-f', hzOf(f.freq), '-M', 'fm'].concat(f.stereo ? ['-S'] : [], f.rds ? ['--rds'] : []),
		ready: f => Number(f.freq) > 0,
	},
	{
		id: 'fm-send', group: 'Run', label: 'FM broadcast transmitter with RDS', program: 'osmoradio', page: 'radio',
		fields: [['freq', 'Frequency (MHz)', '', 'narrow'], ['stereo', 'Stereo', true, 'check'], ['rds', 'RDS', true, 'check'],
			['pi', 'PI code (4 hex digits)', '', 'narrow'], ['ps', 'Station name (8 characters)', '', 'narrow'], ['text', 'Radio text', '', ''],
			['audio', 'Audio: wave file, empty: the test signal', '', '']],
		args: f => ['-T', '-f', hzOf(f.freq), '-M', 'fm', '--tx-always'].concat(f.stereo ? ['-S'] : [], f.rds ? ['--rds'] : [],
			f.rds && f.pi ? ['--pi', f.pi] : [], f.rds && f.ps ? ['--rds-set', 'ps=' + f.ps] : [], f.rds && f.text ? ['--rds-set', 'text=' + f.text] : [],
			f.audio ? ['-r', f.audio] : ['--tx-test-signal']),
		ready: f => Number(f.freq) > 0,
	},
	{
		id: 'pager-listen', group: 'Listen', label: 'Pager messages on air', page: 'pager',
		fields: [['system', 'System', 'pocsag', ['pocsag', 'flexpager', 'golay', 'ermes']], ['channels', 'Channels (MHz or numbers, blanks between)', '', '']],
		program: f => f.system,
		args: f => ['-R', '--headless'].concat(...words(f.channels).map(c => ['-k', c])),
		ready: f => words(f.channels).length > 0,
	},
	{
		id: 'pager-run', group: 'Run', label: 'Pager network', page: 'pager',
		fields: [['system', 'System', 'pocsag', ['pocsag', 'flexpager', 'golay', 'ermes']], ['channels', 'Channels (MHz or numbers, blanks between)', '', '']],
		program: f => f.system,
		args: f => ['-T', '--headless'].concat(...words(f.channels).map(c => ['-k', c])),
		ready: f => words(f.channels).length > 0,
	},
];

App.pages.use = (() => {
	let task, radio, shared, fieldsNode, extra, command, message, children, startButton, backendNote;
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

	/* The whole command line of the task as it would be started now */
	function compose() {
		const t = current();
		const f = fieldValues();
		const r = radio.value();
		const prog = typeof t.program === 'function' ? t.program(f) : t.program;

		const backend = App.programs[App.names.find(n => n.startsWith('osmo-sdr-backend'))];
		const rate = backend ? valueOf(backend, 'sdr/rx', 'stream_rate') || valueOf(backend, 'sdr/tx', 'stream_rate') : null;
		const device = shared.checked ? ['--sdr-backend', backend ? backendSocket(backend) : '@osmocom-sdr-backend'].concat(rate ? ['--sdr-samplerate', String(rate)] : []) : (r ? radioArgs(r) : []);

		return { program: prog, args: t.args(f).concat(device, words(extra.value)), ready: t.ready(f) && (shared.checked ? !!backend : !!r) };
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
			else { input = el('input', { type: 'text', class: kind }); input.value = stored; }
			input.addEventListener('input', changed);
			input.addEventListener('change', changed);
			inputs[key] = input;
			return el('label', {}, label, input);
		}));
		changed();
	}

	function start() {
		const c = compose();

		values[current().id] = fieldValues();
		save('use', values);
		startProgram(c.program, c.args).then(a => {
			setText(message, a.ok ? '' : (a.reason || a.error));
			if (a.ok && App.pages[current().page]) location.hash = '#' + current().page;
		});
	}

	return {
		show(main) {
			task = el('select', { onchange: showFields }, ['Listen', 'Run'].map(g => el('optgroup', { label: g === 'Run' ? 'Run a network or a transmitter' : 'Listen' },
				TASKS.filter(t => t.group === g).map(t => el('option', { value: t.id }, t.label)))));
			radio = radioSelect();
			shared = el('input', { type: 'checkbox', onchange: changed });
			fieldsNode = el('div', { class: 'row' });
			extra = el('input', { type: 'text', class: 'wide', placeholder: 'more options of the program, as on its command line' });
			extra.addEventListener('input', changed);
			command = el('code', {});
			message = el('span', { class: 'bad' });
			startButton = el('button', { class: 'primary', onclick: start }, 'Start');
			backendNote = el('p', { class: 'help' });
			children = childrenPanel();
			main.append(
				el('p', { class: 'steps' }, 'Choose what to do with a radio. Each task starts one program; several run at once.'),
				el('h2', {}, 'Task'),
				el('div', { class: 'row' }, el('label', {}, 'What to do', task), el('label', {}, 'On radio', radio.node),
					el('label', {}, 'Instead: from the shared receiver', shared)),
				fieldsNode,
				el('div', { class: 'row' }, el('label', { class: 'wide' }, 'More options', extra)),
				el('p', {}, 'Command: ', command),
				el('div', { class: 'row' }, startButton, message),
				backendNote,
				el('h2', {}, 'Started from here'),
				children.node);
			showFields();
		},
		update() {
			radio.update();
			const c = compose();
			setText(command, c.program + ' ' + c.args.map(a => /[\s"']/.test(a) ? JSON.stringify(a) : a).join(' '));
			startButton.disabled = !c.ready || !App.connected;
			const backends = App.names.filter(n => n.startsWith('osmo-sdr-backend'));
			setText(backendNote, backends.length
				? 'A shared receiver runs (' + backends.join(', ') + '). With "from the shared receiver" a program takes its samples there instead of a radio of its own; its channels must lie in the band of that receiver.'
				: 'Two programs on one radio need the shared receiver (osmo-sdr-backend, page 2); otherwise each program takes a radio for itself.');
			children.update();
		},
	};
})();
