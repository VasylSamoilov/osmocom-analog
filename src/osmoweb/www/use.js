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

/* The option of each channel typed */
function channelArgs(f) {
	return [].concat(...words(f.channels).map(c => ['-k', c]));
}

/* The paging channel of an RTMS area for phones whose numbers begin with 7 or 8: 193 to 196 for 8 and
 * 197 to 200 for 7, by the first digit of the booking-in code of the area */
function rtmsPaging(area, phones) {
	const digit = { Torino: 1, Ancona: 1, Cagliari: 1, Roma: 2, Milano: 2, Venezia: 3, Catania: 3, Firenze: 3, Bologna: 4, Napoli: 4 }[area];

	return (phones === '7' ? 196 : 192) + digit;
}

/* A task that listens does not read the config file: a line "tx" in it would turn the transmitter on, and -R does not turn it off. */
const LISTEN = ['--no-config', '-R'];

/* Options of all telephone networks. With -t 0 a call shows when the phone rings and when it answers; with the
 * default of the programs it counts as answered at once, because the network plays the ringing tone itself. */
const TELEPHONE = ['--headless', '-t', '0'];

/* The tasks: what to do, the program that does it, the fields asked for, and the options made of
 * them. needs names the directions that the task uses at once; rxClock: the program keeps the
 * receive stream open as the clock while it sends. A field is [key, label, default, kind]; kind
 * 'check' is a checkbox, 'narrow' a short input, a list the choices of a select (values, or [value, text]). missing says what ready() still waits for. */
const TASKS = [
	{
		id: 'fm-listen', group: 'Listen', label: 'FM broadcast radio with RDS', program: 'osmoradio', page: 'radio', needs: ['rx'],
		fields: [['freq', 'Frequency (MHz)', '', 'narrow'], ['stereo', 'Stereo', true, 'check'], ['rds', 'RDS', true, 'check']],
		args: f => LISTEN.concat(['-f', hzOf(f.freq), '-M', 'fm'], f.stereo ? ['-S'] : [], f.rds ? ['--rds'] : []),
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
		args: f => LISTEN.concat(['--headless'], channelArgs(f)),
		ready: f => words(f.channels).length > 0, missing: 'Give a channel.',
	},
	{
		id: 'pager-run', group: 'Run', label: 'Pager network', page: 'pager', needs: ['tx'], rxClock: true,
		fields: [['system', 'System', 'pocsag', ['pocsag', 'flexpager', 'golay', 'ermes']], ['channels', 'Channels (MHz or numbers, blanks between)', '', '']],
		program: f => f.system,
		args: f => ['-T', '--headless'].concat(channelArgs(f)),
		ready: f => words(f.channels).length > 0, missing: 'Give a channel.',
	},
	{
		id: 'nmt', group: 'Run', label: 'NMT telephone network', program: 'nmt', page: 'phones', needs: ['rx', 'tx'],
		fields: [['system', 'System', '450', ['450', '900']], ['channels', 'Channel numbers (first one calling, blanks between)', '', ''],
			['area', 'Country and traffic area (such as SE,1)', '', 'narrow']],
		args: f => ['-N', f.system].concat(TELEPHONE, channelArgs(f), f.area ? ['-Y', f.area] : []),
		ready: f => words(f.channels).length > 0 && /^\w+,\w+$/.test(f.area), missing: 'Give a channel and the country with its traffic area.',
	},
	{
		id: 'amps', group: 'Run', label: 'AMPS telephone network', program: 'amps', page: 'phones', needs: ['rx', 'tx'],
		fields: [['channels', 'Channel numbers (first one control, blanks between)', '', ''], ['sid', 'System ID (empty: by the channel)', '', 'narrow']],
		args: f => TELEPHONE.concat(channelArgs(f), f.sid ? ['-S', 'sid=' + f.sid] : []),
		ready: f => words(f.channels).length > 0, missing: 'Give a channel.',
	},
	{
		id: 'tacs', group: 'Run', label: 'TACS telephone network', program: 'tacs', page: 'phones', needs: ['rx', 'tx'],
		fields: [['channels', 'Channel numbers (first one control, such as 23)', '', ''], ['aid', 'Area ID (empty: default)', '', 'narrow']],
		args: f => TELEPHONE.concat(channelArgs(f), f.aid ? ['-S', 'aid=' + f.aid] : []),
		ready: f => words(f.channels).length > 0, missing: 'Give a channel.',
	},
	{
		id: 'jtacs', group: 'Run', label: 'JTACS telephone network', program: 'jtacs', page: 'phones', needs: ['rx', 'tx'],
		fields: [['channels', 'Channel numbers (first one control, such as 418)', '', ''], ['aid', 'Area ID (empty: default)', '', 'narrow']],
		args: f => TELEPHONE.concat(channelArgs(f), f.aid ? ['-S', 'aid=' + f.aid] : []),
		ready: f => words(f.channels).length > 0, missing: 'Give a channel.',
	},
	{
		id: 'cnetz', group: 'Run', label: 'C-Netz telephone network', program: 'cnetz', page: 'phones', needs: ['rx', 'tx'],
		fields: [['channels', 'Channel numbers (131 is the control channel, then speech)', '131', ''], ['name', 'Base station name (empty: default)', '', 'narrow']],
		args: f => TELEPHONE.concat(channelArgs(f), f.name ? ['-S', 'fuz-name=' + f.name] : []),
		ready: f => words(f.channels).length > 0, missing: 'Give a channel.',
	},
	{
		id: 'bnetz', group: 'Run', label: 'B-Netz telephone network', program: 'bnetz', page: 'phones', needs: ['rx', 'tx'],
		fields: [['channels', 'Channel numbers (such as 17)', '', ''], ['gfs', 'Group signal, 1 to 19 (empty: default)', '', 'narrow'], ['squelch', 'End a call when its signal is lost', true, 'check']],
		args: f => TELEPHONE.concat(channelArgs(f), f.gfs ? ['-G', f.gfs] : [], f.squelch ? ['-S', 'auto'] : []),
		ready: f => words(f.channels).length > 0, missing: 'Give a channel.',
	},
	{
		id: 'anetz', group: 'Run', label: 'A-Netz telephone network', program: 'anetz', page: 'phones', needs: ['rx', 'tx'],
		fields: [['channels', 'Channel numbers (such as 30)', '', ''], ['operator', 'Number of the operator (empty: default)', '', 'narrow'], ['squelch', 'End a call when its signal is lost', true, 'check']],
		args: f => TELEPHONE.concat(channelArgs(f), f.operator ? ['-O', f.operator] : [], f.squelch ? ['-S', 'auto'] : []),
		ready: f => words(f.channels).length > 0, missing: 'Give a channel.',
	},
	{
		id: 'radiocom2000', group: 'Run', label: 'Radiocom 2000 telephone network', program: 'radiocom2000', page: 'phones', needs: ['rx', 'tx'],
		fields: [['band', 'Band number (1: UHF, 3 to 12: VHF)', '1', ['1', '3', '4', '5', '6', '7', '8', '9', '10', '11', '12']], ['channels', 'Channel numbers (first one control)', '', ''],
			['relais', 'Relay number, 1 to 511 (empty: default)', '', 'narrow']],
		args: f => TELEPHONE.concat(['-B', f.band], channelArgs(f), f.relais ? ['-R', f.relais] : []),
		ready: f => words(f.channels).length > 0, missing: 'Give a channel.',
	},
	{
		id: 'imts', group: 'Run', label: 'IMTS telephone network', program: 'imts', page: 'phones', needs: ['rx', 'tx'],
		fields: [['channels', 'Channels (such as JL or QC)', '', ''], ['squelch', 'End a call when its signal is lost', true, 'check']],
		/* the program must answer the seizure of a phone within 350 ms: short buffers */
		args: f => TELEPHONE.concat(['-b', '5', '-i', '0.1'], channelArgs(f), f.squelch ? ['-S', 'auto'] : []),
		ready: f => words(f.channels).length > 0, missing: 'Give a channel.',
	},
	{
		id: 'rtms', group: 'Run', label: 'RTMS telephone network (Italy)', program: 'rtms', page: 'phones', needs: ['rx', 'tx'],
		fields: [['area', 'Area', 'Firenze', ['Torino', 'Ancona', 'Cagliari', 'Roma', 'Milano', 'Venezia', 'Catania', 'Firenze', 'Bologna', 'Napoli']],
			['phones', 'Phones with numbers', '7', [['7', '7xxxxx'], ['8', '8xxxxx']]], ['channels', 'Conversation channels, 1 to 192', '192', '']],
		args: f => TELEPHONE.concat(['-B', f.area], channelArgs(f), ['-k', String(rtmsPaging(f.area, f.phones))]),
		ready: f => words(f.channels).length > 0, missing: 'Give a conversation channel.',
	},
	{
		id: 'mpt1327', group: 'Run', label: 'MPT 1327 trunked radio', program: 'mpt1327', page: 'phones', needs: ['rx', 'tx'],
		fields: [['band', 'Band (a name or tx=<MHz>,rx=<MHz>)', 'Regionet43/1', ''], ['channels', 'Channel numbers (first one control)', '', ''],
			['kind', 'Network', '-O', [['-O', 'regional: OPID NDD LAB'], ['-N', 'national: NET NDD LAB']]], ['code', 'System identity code (three numbers)', '', 'narrow']],
		args: f => TELEPHONE.concat(['-B', f.band], channelArgs(f), [f.kind], words(f.code)),
		ready: f => f.band !== '' && words(f.channels).length > 0 && words(f.code).length === 3, missing: 'Give a band, a channel and the three numbers of the system identity code of the radios.',
	},
	{
		id: 'eurosignal', group: 'Run', label: 'Eurosignal pager network', program: 'eurosignal', page: 'overview', needs: ['tx'],
		fields: [['channels', 'Channels (A, B, C, D)', 'A', '']],
		args: f => ['-T', '--headless'].concat(channelArgs(f)),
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

App.pages.use = (() => {
	let task, rxRadio, txRadio, rxField, txField, source, fieldsNode, extra, command, message, children, startButton, failed;
	let inputs = {}, values = load('use', {});

	const DIRECT = 'direct';	/* the choice of a program that opens a picked radio by itself */

	/* The running radios to choose from, and the direct way. The first running one is taken until the user chooses. */
	function updateSource() {
		const names = runningRadios();
		const choices = (names.length ? names.map(n => [n, runningName(n)]) : [['', 'none runs, start one on page 1']]).concat([[DIRECT, 'none: the program opens a radio itself']]);
		const key = JSON.stringify(choices), keep = source.value;

		if (source.dataset.shown === key) return;
		source.dataset.shown = key;
		source.replaceChildren(...choices.map(([value, text]) => el('option', { value: value }, text)));
		if (choices.some(c => c[0] === keep)) source.value = keep;
	}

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

		const backend = App.programs[source.value];
		const rates = backend ? t.needs.map(side => valueOf(backend, 'sdr/' + side, 'stream_rate')) : [];
		const lacks = t.needs.find((side, i) => !rates[i]);
		const direct = source.value === DIRECT;
		const device = direct ? radiosArgs(t.needs, rx, tx, t.rxClock)
			: ['--sdr-backend', backend ? backendSocket(backend) : BACKEND_SOCKET].concat(rates[0] ? ['--sdr-samplerate', String(rates[0])] : []);
		const refused = direct ? radiosRefuse(t.needs, rx, tx) : !backend ? 'No radio runs: start one on page 1.'
			: lacks ? 'This radio runs without ' + (lacks === 'rx' ? 'a receiver: start it on page 1 with a receive centre.' : 'a transmitter: start it on page 1 with a transmit centre.') : '';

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
			else if (Array.isArray(kind)) { input = el('select', {}, kind.map(k => Array.isArray(k) ? el('option', { value: k[0] }, k[1]) : el('option', { value: k }, k))); input.value = stored; }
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
			takeFailure(Started, c);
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
			source = el('select', { onchange: changed });
			updateSource();
			fieldsNode = el('div', { class: 'row' });
			extra = el('input', { type: 'text', placeholder: 'as on the command line of the program' });
			extra.addEventListener('input', changed);
			command = el('code', { class: 'command' });
			message = el('span', { 'data-state': 'start' });
			startButton = el('button', { class: 'primary', onclick: start }, 'Start');
			failed = errorBox();
			children = childrenPanel();
			main.append(
				el('p', { class: 'steps' }, 'Choose what to do and the running radio it uses. Each task starts one program; several can use one radio. Gain, antenna and clock of a radio are set on page 1.'),
				card('Task',
					el('div', { class: 'row' }, labelled('What to do', task, null, 'task'), labelled('Radio', source, null, 'task'), rxField, txField),
					fieldsNode,
					labelled('More options', extra, null, 'wide'),
					el('div', { class: 'field wide' }, el('span', { class: 'caption' }, 'Command'), command),
					el('div', { class: 'row start' }, startButton, message),
					failed.node),
				card('Started from here', children.node));
			/* #use/<task>: the task that another page has chosen */
			const asked = location.hash.split('/')[1];
			if (TASKS.some(t => t.id === asked)) task.value = asked;
			showFields();
		},
		update() {
			const needs = current().needs;
			updateSource();
			for (const [side, field, select] of [['rx', rxField, rxRadio], ['tx', txField, txRadio]]) {
				field.hidden = !needs.includes(side) || source.value !== DIRECT;
				select.update(needs.length > 1);
			}
			const c = compose();
			const doing = follow();
			setText(command, commandText(c.program, c.args));
			startButton.disabled = !!(c.refused || c.missing || doing) || !App.connected;
			setText(message, doing || c.refused || c.missing);
			message.className = 'state' + (!doing && c.refused ? ' warn' : '');
			failed.update(Started);
			children.update();
		},
		hide() {
			Started.follow = false;
		},
	};
})();
