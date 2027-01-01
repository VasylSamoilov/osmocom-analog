/* The start page: the radios, what is known about their clocks, what runs, and the next thing to do */
'use strict';

App.pages.home = (() => {
	let steps, radios, clocks, running, listen, run;

	/* The page of a program that the tasks start */
	function pageOf(program) {
		if (program === SOUND) return 'sound';
		if (program === OPERATOR) return 'phones';
		const t = TASKS.find(x => x.program === program || (typeof x.program === 'function' && x.fields[0][3].includes(program)));

		return t ? t.page : 'overview';
	}

	/* Whether its parameters are read from the device */
	const isProbed = r => isLive(r) || r.driver === 'rtl';

	/* What is missing before a task can be started, and the button that leads there */
	function missing() {
		if (!Radios.list.length) return 'Pick a radio';
		if (!Radios.list.some(r => r.parameters || !isProbed(r))) return 'Read its parameters';
		return runningRadios().length || Radios.list.some(r => radioUser(r)) ? '' : 'Start the radio';
	}

	function correctionText(r) {
		const c = correctionOf(r);

		return c === 'ppm' ? 'typed: ' + show(r.ppm) + ' ppm' : c === 'stored' ? 'stored measurement, ' + correctionHint(r, c) : 'none';
	}

	/* One step: its number, what it is for, the button to its page */
	function step(number, title, page, label, ...content) {
		const mark = el('b', {}, String(number));
		const button = el('button', { onclick: () => { location.hash = '#' + page; } }, label);

		return { mark: mark, button: button, label: label, node: el('section', { class: 'card stage' }, el('div', { class: 'stage-head' }, mark, el('h2', {}, title), button), ...content) };
	}

	/* The tasks of a group as links to page 3; one that no picked radio can do says what it needs */
	function taskList(group) {
		const rows = TASKS.filter(t => t.group === group).map(t => ({ needs: t.needs, lacks: el('span', { class: 'dim' }), link: el('a', { href: '#use/' + t.id }, t.label) }));

		return { node: el('ul', { class: 'tasks' }, rows.map(r => el('li', {}, r.link, r.lacks))), update: () => {
			for (const r of rows) {
				const side = Radios.list.length ? r.needs.find(s => !Radios.list.some(x => radioDirections(x)[s])) : '';
				setText(r.lacks, side ? ' needs a radio that ' + (side === 'rx' ? 'receives' : 'sends') : '');
			}
		} };
	}

	return {
		show(main) {
			radios = { table: keyedTable(['Radio', 'Driver', 'Parameters', 'State'], { State: 'words' }), none: el('p', { class: 'help' }, 'No radio is picked yet.') };
			clocks = keyedTable(['Radio', 'Clock', 'Clock correction'], { Clock: 'words', 'Clock correction': 'words' });
			running = { table: keyedTable(['Program', 'Started', ''], { Started: 'time' }), none: el('p', { class: 'help' }, 'Nothing runs.'), links: {} };
			listen = taskList('Listen');
			run = taskList('Run');
			steps = [
				step(1, 'Radios', 'radios', 'Radios', radios.none, radios.table.node),
				step(2, 'Check', 'check', 'Check a radio', el('p', { class: 'help' }, 'Levels, spectrum and the error of the clock. It can be left out.'), clocks.node),
				step(3, 'Use', 'use', 'Choose a task', running.none, running.table.node,
					el('div', { class: 'split' }, el('div', {}, el('h3', {}, 'Listen'), listen.node), el('div', {}, el('h3', {}, 'Run a network or a transmitter'), run.node))),
			];
			main.append(...steps.map(s => s.node));
		},
		update() {
			const need = missing(), timed = Radios.list.filter(r => r.driver !== 'file');
			const programs = App.names.filter(n => App.programs[n] && !n.startsWith('osmo-sdr-backend'));

			setText(steps[0].button, need || steps[0].label);
			steps[0].button.className = need ? 'primary' : '';
			steps[0].mark.className = need ? 'next' : 'done';
			steps[2].mark.className = need ? '' : programs.length ? 'done' : 'next';
			radios.none.hidden = Radios.list.length > 0;
			radios.table.node.hidden = !Radios.list.length;
			radios.table.update(Radios.list.map(r => String(r.id)), id => {
				const r = Radios.list.find(x => String(x.id) === id), user = radioUser(r);

				return [r.name, DRIVERS[r.driver], !isProbed(r) ? '\u2013' : r.parameters ? 'read ' + ageText(r.parameters.at * 1000) : 'not read yet',
					!user ? 'not in use' : user.program === 'osmo-sdr-backend' ? 'runs for several programs' : 'in use by ' + user.program];
			});
			clocks.node.hidden = !timed.length;
			clocks.update(timed.map(r => String(r.id)), id => {
				const r = Radios.list.find(x => String(x.id) === id);

				return [r.name, isLive(r) ? radioClockText(r).replace(/^Clock: /, '') : '\u2013', correctionText(r)];
			});
			running.none.hidden = programs.length > 0;
			running.table.node.hidden = !programs.length;
			running.table.update(programs, name => {
				if (!running.links[name]) running.links[name] = el('a', { href: '#' + pageOf(name.replace(/-\d+$/, '')) }, 'Open');
				return [name, when(App.programs[name].values['program.started_at']), running.links[name]];
			});
			listen.update();
			run.update();
		},
	};
})();
