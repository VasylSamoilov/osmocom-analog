/* The overview: every running program with its state, channels and counts */
'use strict';

App.pages.overview = (() => {
	let table, children;

	/* The channels of a program outside the radio: the path below its system, and the state */
	function channels(prog) {
		return componentsOf(prog, /^[^/]+\/ch\d+$/).filter(p => !p.startsWith('sdr/'))
			.map(p => show(prog.values[p + '.channel'] !== undefined ? prog.values[p + '.channel'] : p) + ' ' + show(prog.values[p + '.state'])).join(', ');
	}

	function stations(prog) {
		return componentsOf(prog, /^sdr\/(rx|tx)\/ch\d+$/).map(p => (p.startsWith('sdr/rx') ? 'RX ' : 'TX ') + mhz(prog.values[p + '.freq'])).join(', ');
	}

	/* Counts of rows below a program: waiting messages, calls */
	function counts(prog) {
		const out = [];
		for (const p of componentsOf(prog, /\/queue$/)) out.push(show(prog.values[p + '.waiting']) + ' waiting, ' + show(prog.values[p + '.sent_count']) + ' sent');
		const calls = componentsOf(prog, /\/calls\/[^/]+$/).length;
		if (calls) out.push(calls + ' calls');
		return out.join('; ');
	}

	return {
		show(main) {
			table = keyedTable(['Program', 'Version', 'Process', 'Started', 'Radio', 'Driver', 'Channels', 'Stations', 'Counts', 'Unsaved settings'],
				{ Started: 'time', Channels: 'wrap', Stations: 'words', Counts: 'words' });
			children = childrenPanel();
			main.append(card('Running programs', table.node), card('Started from here', children.node));
		},
		update() {
			table.update(App.names.filter(n => App.programs[n]), name => {
				const p = App.programs[name];
				const h = p.hello || {};
				const driver = [p.values['sdr/rx.driver'], p.values['sdr/tx.driver']].filter((d, i, a) => d && a.indexOf(d) === i).join(', ');
				return [name, show(h.version), show(h.pid), when(p.values['program.started_at']), show(p.values['sdr.state']), driver || '\u2013', channels(p), stations(p), counts(p), show(p.values['config.changed'])];
			});
			children.update();
		},
	};
})();
