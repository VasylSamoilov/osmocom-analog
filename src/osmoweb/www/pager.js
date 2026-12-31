/* The pager page: send a message, the queue, what was sent and received */
'use strict';

App.pages.pager = (() => {
	let select, head, form, formFor, queue, answer, sent, received, empty, node, buttons;
	/* The component of a pager system: it has the action page and a queue below it */
	const systemOf = p => Object.keys(p.components).find(c => metaOf(p, c, 'actions', 'page') && p.components[c + '/queue']);
	const receiverOf = p => Object.keys(p.components).find(c => !c.includes('/') && metaOf(p, c, 'events', 'received'));
	/* Whether it can send: a program that has opened a radio only to receive has no sdr/tx */
	const sends = p => !p.components['sdr/rx'] || !!p.components['sdr/tx'];

	/* When a message may be sent: a moment, or for a system that counts its own time the seconds until then */
	function dueText(prog, path) {
		const counted = metaOf(prog, path, 'status', 'due'), name = counted ? 'due' : 'due_at';
		const value = prog.values[path + '.' + name];

		if (!value) return 'at once';
		return (counted ? 'in ' : '') + showValue(value, metaOf(prog, path, 'status', name));
	}

	/* What a received message tells besides the columns of the table */
	const others = v => Object.entries(v).filter(([k, x]) => !['channel', 'to', 'type', 'text'].includes(k) && x != null && x !== '' && x !== -1).map(([k, x]) => k + ': ' + show(x)).join(', ');

	return {
		show(main) {
			select = programSelect(p => !!(systemOf(p) || receiverOf(p)), () => changed());
			head = programHead(select);
			empty = el('p', { class: 'help' });
			formFor = null;
			node = el('div', {});
			queue = keyedTable(['Number', 'To', 'Type', 'Text', 'State', 'Sent', 'Repeats', 'Given', 'May be sent', ''], { Text: 'wrap', Given: 'time', 'May be sent': 'time' });
			answer = el('p', { class: 'answer' });
			sent = keyedTable(['When', 'Number', 'To', 'Type'], { When: 'time' });
			received = keyedTable(['When', 'Channel', 'To', 'Type', 'Text', 'More'], { When: 'time', Text: 'wrap', More: 'wrap' });
			main.append(head.node, empty, node);
		},
		update() {
			select.update();
			head.update();
			const name = select.value();
			const prog = App.programs[name];
			const system = prog && prog.hello && (systemOf(prog) || receiverOf(prog));

			setText(empty, system ? '' : 'No pager program runs. Start one on page 3: "Pager messages on air" or "Pager network".');
			if (!system) { node.replaceChildren(); formFor = null; return; }
			const parts = name + ' ' + system + ' ' + prog.hello.pid + (sends(prog) ? ' sends' : '');
			if (formFor !== parts) {
				formFor = parts;
				buttons = {};
				setText(answer, '');
				form = componentPanel(name, system, ['page']);
				node.replaceChildren(...sends(prog) ? [card('Send a message', form.node), card('Queue', queue.node, answer), card('Sent', sent.node)] : [], card('Received', received.node));
			}
			form.update();
			const rows = componentsOf(prog, new RegExp('^' + system + '/queue/[^/]+$'));
			queue.update(rows, path => {
				const v = n => showValue(prog.values[path + '.' + n], metaOf(prog, path, 'status', n));
				if (!buttons[path]) buttons[path] = cancelButton(name, path, answer);
				readCounting(prog, path);
				return [path.slice(path.lastIndexOf('/') + 1), v('to'), v('type'), show(prog.values[path + '.text']), v('state'), v('sent'), v('repeat'), v('queued_at'),
					dueText(prog, path), metaOf(prog, path, 'actions', 'cancel') ? buttons[path] : ''];
			});
			for (const path of Object.keys(buttons)) {
				if (!rows.includes(path)) delete buttons[path];
			}
			const happened = prog.events.filter(e => e.addr === system + '/queue.sent');
			sent.update(happened.map(e => String(e.number)), key => {
				const e = happened.find(x => String(x.number) === key);
				return [when(e.t), show(e.values.msg), show(e.values.to), show(e.values.type)];
			});
			const got = prog.events.filter(e => e.addr === system + '.received');
			received.update(got.map(e => String(e.number)), key => {
				const e = got.find(x => String(x.number) === key);
				return [when(e.t), show(e.values.channel), show(e.values.to), show(e.values.type), show(e.values.text), others(e.values)];
			});
		},
	};
})();
