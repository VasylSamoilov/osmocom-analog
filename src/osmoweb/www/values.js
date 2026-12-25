/* All values: every component of a program with its settings, status and actions, and a request line */
'use strict';

App.pages.values = (() => {
	let select, node, panels, shownFor, line, answer, events;

	function ask() {
		let object;
		try { object = JSON.parse(line.value); } catch (e) { setText(answer, 'Not JSON: ' + e.message); return; }
		request(select.value(), object).then(a => setText(answer, JSON.stringify(a, null, 1)));
	}

	return {
		show(main) {
			select = programSelect(() => true, () => changed());
			node = el('div', {});
			panels = {};
			shownFor = null;
			line = el('input', { type: 'text', class: 'wide', placeholder: '{"op":"get","addr":"sdr/rx.rate"}' });
			line.addEventListener('keydown', e => { if (e.key === 'Enter') ask(); });
			answer = el('pre', { class: 'log' });
			events = keyedTable(['When', 'Event', 'Values']);
			main.append(el('div', { class: 'row' }, el('label', {}, 'Program', select.node)),
				el('h2', {}, 'Request'), el('div', { class: 'row' }, el('label', { class: 'wide' }, 'One request as JSON, Enter sends it', line)), answer,
				el('h2', {}, 'Components'), node, el('h2', {}, 'Events'), events.node);
		},
		update() {
			select.update();
			const name = select.value();
			const prog = App.programs[name];

			if (shownFor !== (prog ? name : '')) { node.replaceChildren(); panels = {}; shownFor = prog ? name : ''; }
			if (!prog) return;
			for (const path of componentsOf(prog, /./)) {
				if (!panels[path]) {
					const c = prog.components[path];
					panels[path] = componentPanel(name, path);
					panels[path].details = el('details', {}, el('summary', {}, path + (c.help ? ': ' + c.help : '')), panels[path].node,
						(c.streams || []).length ? el('p', { class: 'help' }, 'Streams: ' + c.streams.map(s => s.name + ' (' + s.channels + ' x ' + s.rate + '/s' + (s.unit ? ', ' + s.unit : '') + ')').join(', ')) : null,
						(c.events || []).length ? el('p', { class: 'help' }, 'Events: ' + c.events.map(s => s.name).join(', ')) : null);
					node.append(panels[path].details);
				}
				if (panels[path].details.open) panels[path].update();
			}
			for (const path of Object.keys(panels)) {
				if (!prog.components[path]) { panels[path].details.remove(); delete panels[path]; }
			}
			events.update(prog.events.map(e => String(e.seq)), key => {
				const e = prog.events.find(x => String(x.seq) === key);
				return [when(e.t), e.addr, JSON.stringify(e.values)];
			});
		},
	};
})();
