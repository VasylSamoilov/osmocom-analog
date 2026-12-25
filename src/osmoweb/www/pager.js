/* The pager page: send a message, the queue, what was sent and received */
'use strict';

App.pages.pager = (() => {
	let select, form, formFor, queue, sent, received, empty, node;
	/* The component of a pager system: it has the action page and a queue below it */
	const systemOf = p => Object.keys(p.components).find(c => metaOf(p, c, 'actions', 'page') && p.components[c + '/queue']);
	const receiverOf = p => Object.keys(p.components).find(c => !c.includes('/') && metaOf(p, c, 'events', 'received'));

	return {
		show(main) {
			select = programSelect(p => !!(systemOf(p) || receiverOf(p)), () => changed());
			empty = el('p', { class: 'help' });
			formFor = null;
			node = el('div', {});
			queue = keyedTable(['Number', 'To', 'Type', 'State', 'Sent', 'Repeats left', 'Given', 'May be sent', '']);
			sent = keyedTable(['When', 'Number', 'To', 'Type']);
			received = keyedTable(['When', 'Values']);
			main.append(el('div', { class: 'row' }, el('label', {}, 'Program', select.node)), empty, node);
		},
		update() {
			select.update();
			const name = select.value();
			const prog = App.programs[name];
			const system = prog && (systemOf(prog) || receiverOf(prog));

			setText(empty, system ? '' : 'No pager program runs. Start one on page 3: "Pager messages on air" or "Pager network".');
			if (!system) { node.replaceChildren(); formFor = null; return; }
			if (formFor !== name + ' ' + system) {
				formFor = name + ' ' + system;
				form = componentPanel(name, system, ['page']);
				node.replaceChildren(el('h2', {}, 'Send a message'), form.node, el('h2', {}, 'Queue'), queue.node,
					el('h2', {}, 'Sent'), sent.node, el('h2', {}, 'Received'), received.node);
			}
			form.update();
			const rows = componentsOf(prog, new RegExp('^' + system + '/queue/[^/]+$'));
			queue.update(rows, path => {
				const v = n => showValue(prog.values[path + '.' + n], metaOf(prog, path, 'status', n));
				const cancel = metaOf(prog, path, 'actions', 'cancel');
				readCounting(prog, path);
				return [path.slice(path.lastIndexOf('/') + 1), v('address'), v('type'), v('state'), v('sent'), v('repeat'), v('queued_at'),
					prog.values[path + '.due_at'] == null ? 'at once' : v('due_at'),
					cancel ? el('button', { onclick: () => request(name, { op: 'do', addr: path + '.cancel' }) }, 'Cancel') : ''];
			});
			const happened = prog.events.filter(e => e.addr === system + '/queue.sent');
			sent.update(happened.map(e => String(e.seq)), key => {
				const e = happened.find(x => String(x.seq) === key);
				return [when(e.t), show(e.values.msg), show(e.values.address), show(e.values.type)];
			});
			const got = prog.events.filter(e => e.addr === system + '.received');
			received.update(got.map(e => String(e.seq)), key => {
				const e = got.find(x => String(x.seq) === key);
				return [when(e.t), Object.entries(e.values).map(([k, v]) => k + ': ' + show(v)).join(', ')];
			});
		},
	};
})();
