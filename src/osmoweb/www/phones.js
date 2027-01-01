/* The page of the phone networks: their channels, calls, short messages and phones */
'use strict';

App.pages.phones = (() => {
	const ACTIVITY = 30;	/* events in the list */
	let select, head, empty, operator, board, left, right, below, place, parts, partsFor, record;

	/* The path of a network: the component that has the calls below it. The operator's telephone is none. */
	const networkOf = p => (Object.keys(p.components).find(c => /^[^/]+\/calls$/.test(c) && c !== 'phone/calls') || '').split('/')[0];
	const last = path => path.slice(path.lastIndexOf('/') + 1);

	/* A number with the name that its phone was given */
	function named(prog, net, number) {
		const path = componentsOf(prog, new RegExp('^' + net + '/subscribers/')).find(p => prog.values[p + '.number'] === number);
		const name = path && prog.values[path + '.name'];

		return show(number || null) + (name ? ' (' + name + ')' : '');
	}

	/* The component that takes orders for a phone, and the names of these actions */
	function ordersOf(prog, net) {
		return componentsOf(prog, new RegExp('^' + net + '(/[a-z_]+)?$'))
			.map(path => [path, (prog.components[path].actions || []).filter(a => (a.args || []).some(x => x.name === 'to')).map(a => a.name)])
			.filter(o => o[1].length);
	}

	/* Who calls whom, with the names of the phones */
	const parties = (prog, net, v) => named(prog, net, v.caller) + ' \u2192 ' + named(prog, net, v.called);

	function channelsCard(name, net) {
		const table = keyedTable(['Channel', 'Type', 'State', 'Phones', 'Sent / received on', 'Level', 'Offset', 'Signal'], { Phones: 'words', Signal: 'words' });

		return { node: card('Channels', table.node), update: prog => table.update(componentsOf(prog, new RegExp('^' + net + '/ch\\d+$')), path => {
			const v = n => showValue(prog.values[path + '.' + n], metaOf(prog, path, 'status', n));
			const rx = prog.values[path + '.iq_rx'];
			const r = n => rx ? showValue(prog.values[rx + '.' + n], metaOf(prog, rx, 'status', n)) : '\u2013';
			const signal = (prog.components[path + '/signal'] || {}).status || [];

			return [v('channel'), v('type'), v('state'), (prog.values[path + '.subscribers'] || []).map(s => named(prog, net, s.number) + (s.state ? ' ' + s.state : '')).join(', ') || '\u2013',
				v('tx_freq').replace(' MHz', '') + ' / ' + v('rx_freq'), r('level'), r('offset'),
				signal.filter(m => prog.values[path + '/signal.' + m.name] != null).map(m => m.name.replace(/_/g, ' ') + ' ' + showValue(prog.values[path + '/signal.' + m.name], m)).join(', ') || '\u2013'];
		}) };
	}

	function callsCard(name, net) {
		const table = keyedTable(['Call', 'State', 'Caller \u2192 called', 'Channel', ''], { State: 'words', 'Caller \u2192 called': 'words' });
		const none = el('p', { class: 'help' }, 'No call now.');
		const answer = el('p', { class: 'answer' });
		const buttons = {}, fault = ComputerSound.faultBox();

		function buttonsOf(path) {
			const computer = ComputerSound.button(name, path, false, ['from_phone', 'to_phone']);
			const listen = el('button', { title: 'Hear both sides of the call in this browser', onclick: () => { const player = Players.ofCall(name, path); if (player.held()) player.stop(); else player.start(); changed(); } });
			const release = el('button', { class: 'danger', onclick: () => request(name, { op: 'do', addr: path + '.release' }).then(a => showAnswer(answer, a)) }, 'Release');

			return { listen: listen, computer: computer, node: el('div', { class: 'buttons' }, listen, computer.node, release) };
		}

		return { node: card('Calls', none, table.node, answer, fault.node), update: prog => {
			const rows = componentsOf(prog, new RegExp('^' + net + '/calls/\\d+$'));

			fault.update();
			none.hidden = rows.length > 0;
			table.node.hidden = !rows.length;
			table.update(rows, path => {
				const raw = n => prog.values[path + '.' + n];

				if (!buttons[path]) buttons[path] = buttonsOf(path);
				setText(buttons[path].listen, Players.ofCall(name, path).held() ? 'Stop listening' : 'Listen');
				buttons[path].computer.update();
				return [last(path), show(raw('state')) + (raw('held') ? ', held' : '') + ', ' + show(raw('direction')) + (raw('started_at') ? ', ' + ageText(raw('started_at') * 1000) : ''), parties(prog, net, { caller: raw('caller'), called: raw('called') }),
					show(raw('channel')) + (raw('codec') ? ', ' + raw('codec') : ''), buttons[path].node];
			});
			for (const path of Object.keys(buttons)) {
				if (!rows.includes(path)) delete buttons[path];
			}
		} };
	}

	/* The calls that are over */
	function endedCard(net) {
		const ended = keyedTable(['Ended', 'Direction', 'Caller', 'Called', 'Channel', 'Answered for', 'Cause (Q.850)'], { Ended: 'time' });
		const node = card('Calls before', ended.node);

		return { node: node, update: prog => {
			const over = prog.events.filter(e => e.addr === net + '/calls.ended');

			node.hidden = !over.length;
			ended.update(over.map(e => String(e.number)), key => {
				const e = over.find(x => String(x.number) === key), v = e.values;

				return [when(e.t), show(v.direction), named(prog, net, v.caller), named(prog, net, v.called), show(v.channel || null), v.duration == null ? 'not answered' : Math.round(v.duration) + ' s', show(v.cause)];
			});
		} };
	}

	/* What an event of the network tells, in one line */
	function eventText(prog, net, e) {
		const v = e.values, what = e.addr.slice(net.length + 1).replace(/_/g, ' ');

		if (e.addr === net + '/calls.ended') return 'call over: ' + parties(prog, net, v) + (v.duration == null ? ', not answered' : ', ' + Math.round(v.duration) + ' s') + ', cause ' + show(v.cause);
		if (e.addr === net + '/subscribers.heard') return named(prog, net, v.number) + ': ' + show(v.how) + (v.channel ? ', channel ' + v.channel : '') + (v.state === 'registered' ? '' : ', ' + v.state);
		if (e.addr === net + '/subscribers.gone') return named(prog, net, v.number) + ': no longer answers';
		return what + ': ' + valuesText(Object.fromEntries(Object.entries(v).map(([k, x]) => [k, ['to', 'from', 'caller', 'called', 'number'].includes(k) ? named(prog, net, x) : x])));
	}

	const valuesText = values => Object.entries(values).filter(x => x[1] != null && x[1] !== '').map(([k, x]) => k + ': ' + (k.endsWith('_at') ? when(x) : show(x))).join(', ');

	/* The latest events of the network, the newest first */
	function activityCard(net) {
		const none = el('p', { class: 'help' }, 'Nothing has happened yet.');
		const list = el('div', { class: 'activity' });
		let shown = null;

		return { node: card('Activity', none, list), update: prog => {
			const events = prog.events.filter(e => e.addr.startsWith(net + '/') || e.addr.startsWith(net + '.')).slice(-ACTIVITY).reverse();
			const lines = events.map(e => [e.t, eventText(prog, net, e)]), now = JSON.stringify(lines);

			if (now === shown) return;
			shown = now;
			none.hidden = lines.length > 0;
			list.replaceChildren(...lines.map(([t, text]) => el('div', {}, el('span', { class: 'dim', title: new Date(t * 1000).toLocaleString() }, new Date(t * 1000).toLocaleTimeString()), el('span', {}, text))));
		} };
	}

	function messagesCard(name, net) {
		const path = net + '/sms';
		const form = componentPanel(name, path, ['send']);
		const queue = keyedTable(['Number', 'To', 'Text', 'State', 'Given', 'Next try', ''], { Text: 'wrap', Given: 'time', 'Next try': 'time' });
		const log = keyedTable(['When', 'What', 'From', 'To', 'Text'], { When: 'time', Text: 'wrap' });
		const answer = el('p', { class: 'answer' });
		const buttons = {};

		return { node: card('Short messages', form.node, el('h3', {}, 'Queue'), queue.node, answer, el('h3', {}, 'Received and sent'), log.node), update: prog => {
			const rows = componentsOf(prog, new RegExp('^' + path + '/queue/[^/]+$'));
			const happened = prog.events.filter(e => e.addr.startsWith(path + '.'));

			form.update();
			queue.update(rows, row => {
				const v = n => showValue(prog.values[row + '.' + n], metaOf(prog, row, 'status', n));

				if (!buttons[row]) buttons[row] = cancelButton(name, row, answer);
				return [last(row), named(prog, net, prog.values[row + '.to']), show(prog.values[row + '.text']), v('state'), v('queued_at'), prog.values[row + '.due_at'] == null ? 'at once' : v('due_at'), buttons[row]];
			});
			for (const row of Object.keys(buttons)) {
				if (!rows.includes(row)) delete buttons[row];
			}
			log.update(happened.map(e => String(e.number)), key => {
				const e = happened.find(x => String(x.number) === key), v = e.values, what = e.addr.slice(path.length + 1);

				return [when(e.t), what + (v.msg ? ', number ' + v.msg : '') + (v.cause ? ', cause ' + v.cause + (v.cause === 22 ? ' (memory full)' : '') : ''),
					v.from ? named(prog, net, v.from) : '\u2013', named(prog, net, v.to), show(v.text)];
			});
		} };
	}

	/* Everything about one phone: what is known, its name and note, the orders to it, what has happened */
	function recordOf(name, net, path) {
		const prog = App.programs[name], number = prog.values[path + '.number'];
		const v = n => showValue(prog.values[path + '.' + n], metaOf(prog, path, 'status', n));
		const input = {}, answer = el('span', { class: 'answer' });
		const facts = factTable([['State', () => v('state') + (prog.values[path + '.heard'] ? '' : ', known from the file')], ['Sent last', () => v('how')], ['Identities', () => v('ids')],
			['Channel', () => v('channel')], ['Heard first', () => v('first_at')], ['Heard last', () => v('last_at') + ', ' + v('count') + ' times']]);
		const orders = ordersOf(prog, net).map(([p, names]) => {
			const panel = componentPanel(name, p, names, { to: number });

			return { panel: panel, node: el('details', {}, el('summary', {}, p === net ? 'Orders' : (prog.components[p].help || p)), panel.node) };
		});
		const log = keyedTable(['When', 'What', 'Values'], { When: 'time', Values: 'wrap' });
		const describe = () => request(name, { op: 'do', addr: path + '.describe', args: { name: input.name.value, note: input.note.value } }).then(a => {
			if (a.ok) input.name.dataset.edited = input.note.dataset.edited = '';
			showAnswer(answer, a);
		});

		for (const key of ['name', 'note']) {
			input[key] = el('input', { type: 'text', maxlength: key === 'name' ? 63 : 511 });
			input[key].addEventListener('input', () => { input[key].dataset.edited = '1'; });
		}
		return {
			path: path,
			node: el('div', { class: 'panel' }, el('h3', {}, 'Phone ' + number),
				el('div', { class: 'row' }, labelled('Name', input.name), labelled('Note', input.note, null, 'grow'), el('button', { onclick: describe }, 'Keep'), answer),
				facts.node, ...orders.map(o => o.node), el('h3', {}, 'What has happened'), log.node,
				el('div', { class: 'row' }, el('button', { onclick: () => { record = null; changed(); } }, 'Close'),
					el('button', { class: 'danger', title: 'Take it from the list, with its name and note', onclick: () => request(name, { op: 'do', addr: path + '.forget' }).then(a => { if (!a.ok) showAnswer(answer, a); }) }, 'Forget this phone'))),
			update: () => {
				const happened = prog.events.filter(e => ['to', 'from', 'caller', 'called', 'number'].some(k => e.values[k] === number));

				facts.update();
				for (const o of orders) o.panel.update();
				for (const key of ['name', 'note']) {
					if (!input[key].dataset.edited && document.activeElement !== input[key]) input[key].value = prog.values[path + '.' + key] || '';
				}
				log.update(happened.map(e => String(e.number)), key => {
					const e = happened.find(x => String(x.number) === key);

					return [when(e.t), e.addr.slice(net.length + 1), valuesText(e.values)];
				});
			},
		};
	}

	function phonesCard(name, net) {
		const table = keyedTable(['Number', 'Name', 'State', 'Channel', 'Heard last', ''], { Name: 'words' });
		const none = el('p', { class: 'help' }, 'No phone has been heard yet.');
		const buttons = {};

		return { node: card('Phones', none, table.node), update: prog => {
			const rows = componentsOf(prog, new RegExp('^' + net + '/subscribers/[^/]+$'));

			none.hidden = rows.length > 0;
			table.node.hidden = !rows.length;
			table.update(rows, path => {
				const v = n => showValue(prog.values[path + '.' + n], metaOf(prog, path, 'status', n));

				if (!buttons[path]) buttons[path] = el('button', { onclick: () => { record = recordOf(name, net, path); changed(); App.current.update(); record.node.scrollIntoView({ block: 'nearest' }); } }, 'Open');
				buttons[path].setAttribute('aria-pressed', String(!!record && record.path === path));
				return [v('number'), show(prog.values[path + '.name'] || null), prog.values[path + '.call'] ? 'in call ' + prog.values[path + '.call'] : v('state'), v('channel'), prog.values[path + '.last_at'] ? ageText(prog.values[path + '.last_at'] * 1000) : '\u2013', buttons[path]];
			});
			for (const path of Object.keys(buttons)) {
				if (!rows.includes(path)) delete buttons[path];
			}
			if (record && !rows.includes(record.path)) record = null;
			if (!record) place.replaceChildren();
			else if (place.firstChild !== record.node) place.replaceChildren(record.node);
			if (record) record.update();
		} };
	}

	return {
		show(main) {
			select = programSelect(p => !!networkOf(p), () => changed());
			head = programHead(select);
			empty = el('p', { class: 'help' });
			partsFor = record = null;
			operator = operatorCard();
			left = el('div', {});
			right = el('div', {});
			place = el('div', {});
			below = el('div', {});
			board = el('div', {}, left, el('div', {}, operator.node, right));
			main.append(head.node, empty, board, place, below);
		},
		update() {
			select.update();
			head.update();
			operator.update();
			const name = select.value(), prog = App.programs[name], net = prog ? networkOf(prog) : '';

			setText(empty, net ? '' : 'No phone network runs. Start one on page 3.');
			empty.hidden = !!net;
			board.className = net ? 'board' : '';
			if (!net) { for (const n of [left, right, place, below]) n.replaceChildren(); partsFor = null; return; }
			const has = [name, prog.components[net + '/subscribers'] ? 'phones' : '', prog.components[net + '/sms'] ? 'sms' : ''].join(' ');
			if (partsFor === null || partsFor.has !== has || partsFor.prog !== prog) {
				partsFor = { has: has, prog: prog };
				record = null;
				const at = [[left, channelsCard(name, net)], [right, callsCard(name, net)], [right, activityCard(net)], [below, endedCard(net)]];
				if (prog.components[net + '/subscribers']) at.push([left, phonesCard(name, net)]);
				if (prog.components[net + '/sms']) at.push([below, messagesCard(name, net)]);
				for (const n of [left, right, below]) n.replaceChildren(...at.filter(a => a[0] === n).map(a => a[1].node));
				place.replaceChildren();
				parts = at.map(a => a[1]);
			}
			for (const p of parts) p.update(prog);
		},
	};
})();
