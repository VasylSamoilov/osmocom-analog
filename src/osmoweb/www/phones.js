/* The page of the phone networks: their channels, calls, short messages and phones */
'use strict';

App.pages.phones = (() => {
	let select, head, empty, operator, node, parts, partsFor, record;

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

	function channelsCard(name, net) {
		const table = keyedTable(['Channel', 'Type', 'State', 'Phones', 'Sent on', 'Received on', 'Level', 'Offset', 'Signal'], { Phones: 'words', Signal: 'words' });

		return { node: card('Channels', table.node), update: prog => table.update(componentsOf(prog, new RegExp('^' + net + '/ch\\d+$')), path => {
			const v = n => showValue(prog.values[path + '.' + n], metaOf(prog, path, 'status', n));
			const rx = prog.values[path + '.iq_rx'];
			const r = n => rx ? showValue(prog.values[rx + '.' + n], metaOf(prog, rx, 'status', n)) : '\u2013';
			const signal = (prog.components[path + '/signal'] || {}).status || [];

			return [v('channel'), v('type'), v('state'), (prog.values[path + '.subscribers'] || []).map(s => named(prog, net, s.number) + (s.state ? ' ' + s.state : '')).join(', ') || '\u2013',
				v('tx_freq'), v('rx_freq'), r('level'), r('offset'),
				signal.filter(m => prog.values[path + '/signal.' + m.name] != null).map(m => m.name.replace(/_/g, ' ') + ' ' + showValue(prog.values[path + '/signal.' + m.name], m)).join(', ') || '\u2013'];
		}) };
	}

	function callsCard(name, net) {
		const table = keyedTable(['Call', 'State', 'Direction', 'Caller', 'Called', 'Channel', 'Codec', 'Set up', '', ''], { 'Set up': 'time' });
		const none = el('p', { class: 'help' }, 'No call now.');
		const ended = keyedTable(['Ended', 'Direction', 'Caller', 'Called', 'Channel', 'Answered for', 'Cause (Q.850)'], { Ended: 'time' });
		const answer = el('p', { class: 'answer' });
		const before = el('div', {}, el('h3', {}, 'Calls before'), ended.node);
		const buttons = {}, listen = {};

		return { node: card('Calls', none, table.node, answer, before), update: prog => {
			const rows = componentsOf(prog, new RegExp('^' + net + '/calls/\\d+$'));
			const over = prog.events.filter(e => e.addr === net + '/calls.ended');

			none.hidden = rows.length > 0;
			table.node.hidden = !rows.length;
			before.hidden = !over.length;
			table.update(rows, path => {
				const v = n => showValue(prog.values[path + '.' + n], metaOf(prog, path, 'status', n));

				if (!buttons[path]) buttons[path] = el('button', { class: 'danger', onclick: () => request(name, { op: 'do', addr: path + '.release' }).then(a => showAnswer(answer, a)) }, 'Release');
				if (!listen[path]) listen[path] = el('button', { title: 'Hear both sides of the call in this browser' });
				const player = Players.ofCall(name, path);

				setText(listen[path], player.held() ? 'Stop listening' : 'Listen');
				listen[path].onclick = () => { if (player.held()) player.stop(); else player.start(); changed(); };
				return [last(path), v('state') + (prog.values[path + '.held'] ? ', held' : ''), v('direction'), named(prog, net, prog.values[path + '.caller']), named(prog, net, prog.values[path + '.called']),
					v('channel'), v('codec'), v('started_at'), listen[path], buttons[path]];
			});
			for (const path of Object.keys(buttons)) {
				if (!rows.includes(path)) { delete buttons[path]; delete listen[path]; }
			}
			ended.update(over.map(e => String(e.number)), key => {
				const e = over.find(x => String(x.number) === key), v = e.values;

				return [when(e.t), show(v.direction), named(prog, net, v.caller), named(prog, net, v.called), show(v.channel || null), v.duration == null ? 'not answered' : Math.round(v.duration) + ' s', show(v.cause)];
			});
		} };
	}

	function messagesCard(name, net) {
		const path = net + '/sms';
		const form = componentPanel(name, path, ['send']);
		const queue = keyedTable(['Number', 'To', 'Text', 'State', 'Given', 'Next try', ''], { Text: 'wrap', Given: 'time', 'Next try': 'time' });
		const log = keyedTable(['When', 'What', 'From', 'To', 'Text'], { When: 'time', Text: 'wrap' });
		const buttons = {};

		return { node: card('Short messages', form.node, el('h3', {}, 'Queue'), queue.node, el('h3', {}, 'Received and sent'), log.node), update: prog => {
			const rows = componentsOf(prog, new RegExp('^' + path + '/queue/[^/]+$'));
			const happened = prog.events.filter(e => e.addr.startsWith(path + '.'));

			form.update();
			queue.update(rows, row => {
				const v = n => showValue(prog.values[row + '.' + n], metaOf(prog, row, 'status', n));

				if (!buttons[row]) buttons[row] = el('button', { onclick: () => request(name, { op: 'do', addr: row + '.cancel' }) }, 'Cancel');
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
				const happened = prog.events.filter(e => ['to', 'from', 'caller', 'called'].some(k => e.values[k] === number));

				facts.update();
				for (const o of orders) o.panel.update();
				for (const key of ['name', 'note']) {
					if (!input[key].dataset.edited && document.activeElement !== input[key]) input[key].value = prog.values[path + '.' + key] || '';
				}
				log.update(happened.map(e => String(e.number)), key => {
					const e = happened.find(x => String(x.number) === key);

					return [when(e.t), e.addr.slice(net.length + 1), Object.entries(e.values).filter(x => x[1] != null && x[1] !== '').map(([k, x]) => k + ': ' + (k.endsWith('_at') ? when(x) : show(x))).join(', ')];
				});
			},
		};
	}

	function phonesCard(name, net) {
		const table = keyedTable(['Number', 'Name', 'State', 'Sent last', 'Channel', 'Heard last', 'Times', ''], { Name: 'words', 'Heard last': 'time', Times: 'num' });
		const none = el('p', { class: 'help' }, 'No phone has been heard yet.');
		const place = el('div', {});
		const buttons = {};

		return { node: card('Phones', none, table.node, place), update: prog => {
			const rows = componentsOf(prog, new RegExp('^' + net + '/subscribers/[^/]+$'));

			none.hidden = rows.length > 0;
			table.node.hidden = !rows.length;
			table.update(rows, path => {
				const v = n => showValue(prog.values[path + '.' + n], metaOf(prog, path, 'status', n));

				if (!buttons[path]) buttons[path] = el('button', { onclick: () => { record = recordOf(name, net, path); changed(); } }, 'Open');
				buttons[path].setAttribute('aria-pressed', String(!!record && record.path === path));
				return [v('number'), show(prog.values[path + '.name'] || null), prog.values[path + '.call'] ? 'in call ' + prog.values[path + '.call'] : v('state'), v('how'), v('channel'), v('last_at'), v('count'), buttons[path]];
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
			node = el('div', {});
			partsFor = record = null;
			operator = operatorCard();
			main.append(head.node, empty, operator.node, node);
		},
		update() {
			select.update();
			head.update();
			operator.update();
			const name = select.value(), prog = App.programs[name], net = prog ? networkOf(prog) : '';

			setText(empty, net ? '' : 'No phone network runs. Start one on page 3.');
			empty.hidden = !!net;
			if (!net) { node.replaceChildren(); partsFor = null; return; }
			const has = [name, prog.components[net + '/subscribers'] ? 'phones' : '', prog.components[net + '/sms'] ? 'sms' : ''].join(' ');
			if (partsFor === null || partsFor.has !== has || partsFor.prog !== prog) {
				partsFor = { has: has, prog: prog };
				record = null;
				parts = [channelsCard(name, net), callsCard(name, net)];
				if (prog.components[net + '/subscribers']) parts.push(phonesCard(name, net));
				if (prog.components[net + '/sms']) parts.push(messagesCard(name, net));
				node.replaceChildren(...parts.map(p => p.node));
			}
			for (const p of parts) p.update(prog);
		},
	};
})();
