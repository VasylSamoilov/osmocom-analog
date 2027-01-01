/* The pages of the console and what they share */

#ifndef _OSMOCONSOLE_APP_H
#define _OSMOCONSOLE_APP_H

#include <stdio.h>
#include "../libconsole/keys.h"
#include "../libconsole/screen.h"
#include "hear.h"
#include "input.h"
#include "links.h"
#include "lists.h"
#include "show.h"
#include "start.h"

#define NAME_MAX_BYTES	200		/* of a program, an item or a title */
#define TEXT_MAX_BYTES	1024		/* of a value or a message in one row */
#define ROWS_LEAST	10		/* a smaller screen shows no page */
#define COLS_LEAST	40
#define ASKED_MAX	8		/* questions at a time for components that are not described yet */
#define VIEW_LISTS	5		/* lists of a page at most */

enum page { PAGE_OVERVIEW, PAGE_PROGRAM };

/* What the page of a program shows */
enum view { VIEW_OWN, VIEW_COMPONENTS, VIEW_PAGER, VIEW_NETWORK, VIEW_TELEPHONE, VIEW_RADIO };

/* The panel of the program page that has the keys */
enum panel { PANEL_COMPONENTS, PANEL_VALUES };

/* What the user has asked a program for */
enum purpose { FOR_NOTHING, FOR_SETTING, FOR_ACTION, FOR_SAVE, FOR_LINE };

typedef struct asked {
	enum purpose	purpose;
	char		program[NAME_MAX_BYTES];
	char		title[LINK_ADDR_MAX];	/* the address, or the line that was typed */
	long		id;
	double		since;
	int		late;			/* it was told that there is no answer yet */
} asked_t;

enum dialog_kind {
	DIALOG_NONE,
	DIALOG_EDIT,			/* a value of a setting is typed */
	DIALOG_CHOOSE,			/* a value of a setting is chosen */
	DIALOG_FORM,			/* the arguments of an action */
	DIALOG_TEXT,			/* an answer or the help is read */
	DIALOG_LINE,			/* a request is typed */
	DIALOG_FILTER,			/* the filter is typed */
	DIALOG_START,			/* a program is started */
	DIALOG_STOP,			/* one is stopped */
	DIALOG_MENU,			/* one of several actions is chosen */
};

/* An argument of an action with its value */
typedef struct form_field {
	const json_node_t	*meta;	/* in dialog_t.meta */
	input_t			input;
} form_field_t;

/* What lies over the page and has the keys */
typedef struct dialog {
	enum dialog_kind	kind;
	char			title[LINK_ADDR_MAX];	/* the address of the setting or action, or a title */
	doc_t			meta;		/* what list tells of it */
	input_t			input;		/* the line that is typed */
	const char		**choices;	/* the names, in meta; NULL: nothing is chosen now */
	int			choice_count, choice;
	form_field_t		*fields;
	int			field_count, field;	/* field == field_count: the button to run it */
	int			waiting;	/* for the answer of the program */
	char			error[TEXT_MAX_BYTES];	/* why the program has refused */
	char			*text;		/* DIALOG_TEXT: lines */
	int			top;		/* the first line of it that is shown */
	int			lines, rows;	/* of the last drawing: all lines, those that are shown */
	long			pid;		/* DIALOG_STOP: of the program */
	char			(*menu)[LINK_ADDR_MAX];	/* DIALOG_MENU: the addresses of the actions */
	int			menu_count;
	char			number[NAME_MAX_BYTES];	/* of the phone they are for, "": none */
} dialog_t;

typedef struct app {
	screen_t	screen;
	links_t		links;
	enum page	page;
	char		program[NAME_MAX_BYTES];	/* chosen on the overview, or shown on its page */
	int		program_at;			/* its place, for the next one when it is gone */
	enum panel	panel;
	char		path[LINK_ADDR_MAX];		/* the component that is chosen */
	int		path_at;
	char		row[NAME_MAX_BYTES];		/* the row of it that is chosen, see row_t */
	int		row_at;
	int		page_rows;			/* of the list that has the keys, for PgUp and PgDn */
	enum view	view;				/* asked for by a key, VIEW_OWN: that of its kind */
	int		list;				/* the one of such a page that has the keys */
	chosen_t	chosen[VIEW_LISTS];
	input_t		filter;
	dialog_t	dialog;
	start_t		start;
	hear_t		hear;
	asked_t		asked;
	char		status[TEXT_MAX_BYTES];		/* the line above the keys */
	int		status_look;
	int		quit;
} app_t;

/* app.c */
void app_init(app_t *app, const char *dir);
void app_free(app_t *app);
void app_draw(app_t *app);
void app_key(app_t *app, enum key key, const char *text);
/* What the programs have to be asked for on this page; after every change */
void app_subscribe(app_t *app);
/* Once a second. Returns 1 when something has changed besides the clock */
int app_second(app_t *app);
/* An answer to the user or the end of a connection, as link_told_t */
void app_told(void *arg, link_t *link, long id, const json_node_t *answer);
/* The program that is chosen or shown, NULL: it does not run */
link_t *app_link(const app_t *app);
/* What is shown of that program; its own view: that of its kind, never VIEW_OWN */
enum view app_view(const app_t *app);
enum view app_own_view(const link_t *link);
/* Show the page of the program with this name */
void app_open(app_t *app, const char *name);
void app_status(app_t *app, int look, const char *text);
/* 1, with a message: the answer to the last request is still waited for */
int app_busy(app_t *app);
/* Remember what the user waits for; id < 0: the program does not take it */
void app_asked(app_t *app, enum purpose purpose, const char *title, long id);

/* overview.c */
void overview_draw(app_t *app, int row, int rows);
void overview_key(app_t *app, enum key key, const char *text);
void overview_wants(const link_t *link, wants_t *wants);
/* Once a second: ask for what tells of the values of the last events */
void overview_second(app_t *app);

/* program.c */
void program_draw(app_t *app, int row, int rows);
void program_key(app_t *app, enum key key, const char *text);
void program_wants(const app_t *app, wants_t *wants);
/* Ask for the descriptions of components that came after the list was read */
void program_describe(link_t *link);
void program_second(app_t *app);

/* pager.c, network.c: the pages of programs of one kind. is: 1 if it is such a program */
int pager_is(const link_t *link);
void pager_draw(app_t *app, int row, int rows);
void pager_key(app_t *app, enum key key, const char *text);
void pager_wants(const link_t *link, wants_t *wants, double every);
/* Once a second: ask for the values that count time */
void pager_second(app_t *app, link_t *link);
int network_is(const link_t *link);
void network_draw(app_t *app, int row, int rows);
void network_key(app_t *app, enum key key, const char *text);
void network_wants(const link_t *link, wants_t *wants, double every);

/* telephone.c. rings: the number of a phone whose call nobody has answered yet, or NULL */
int telephone_is(const link_t *link);
const char *telephone_rings(const link_t *link);
void telephone_draw(app_t *app, int row, int rows);
void telephone_key(app_t *app, enum key key, const char *text);
void telephone_wants(const link_t *link, wants_t *wants, double every);

/* hear.c: listen to a component (sends: speak to it), or stop that if it is done already. NULL: nothing is chosen */
void hear_toggle(app_t *app, const component_t *component, int sends);
/* After every change: ask for what waits, and tell of faults */
void hear_serve(app_t *app);
/* Whether a component of the shown program is heard, or how many sounds are in use */
void hear_add_state(words_t *out, const app_t *app, const component_t *component);
void hear_add_count(words_t *out, const app_t *app);
void hear_wants(const link_t *link, wants_t *wants, double every);

/* radio.c. is: 1 if the program has a radio */
int radio_is(const link_t *link);
void radio_draw(app_t *app, int row, int rows);
void radio_key(app_t *app, enum key key, const char *text);
void radio_wants(wants_t *wants, double every);
/* Once a second: ask for the values that count time */
void radio_second(link_t *link);

/* dialog.c, dialog_draw.c, form.c */
void dialog_close(app_t *app);
void dialog_key(app_t *app, enum key key, const char *text);
void dialog_draw(app_t *app);
void dialog_text(app_t *app, const char *title, char *text);	/* the text is freed by the dialog */
void dialog_line(app_t *app);
void dialog_filter(app_t *app);
void dialog_start(app_t *app);
void dialog_stop(app_t *app, const char *title, long pid);
void dialog_setting(app_t *app, const char *addr, const json_node_t *meta, const json_node_t *value);
void dialog_action(app_t *app, const char *addr, const json_node_t *meta);
/* Choose one of several actions, which are added one by one; number: written into their argument "to" */
void dialog_menu(app_t *app, const char *title, const char *number);
void dialog_menu_add(app_t *app, const char *addr);
/* Open the form of the action that is chosen */
void dialog_menu_run(app_t *app);
/* The action at an address, or NULL */
const json_node_t *dialog_find_action(const app_t *app, const char *addr);
/* Fill dialog.choices from the choices of an item; chosen: the value of now. 0: it has none */
int dialog_choices(dialog_t *dialog, const json_node_t *meta, const char *chosen);
/* A choice as it is shown */
const char *dialog_choice_text(const json_node_t *meta, const char *choice);
/* 0 or -1: no memory */
int form_open(dialog_t *dialog);
void form_free(dialog_t *dialog);
/* Write a value into the argument with this name, if there is one */
void form_fill(dialog_t *dialog, const char *name, const char *value);
void form_key(app_t *app, enum key key, const char *text);

/* start_keys.c */
void start_open(app_t *app);
void start_key(app_t *app, enum key key, const char *text);
void stop_open(app_t *app);
void stop_key(app_t *app, enum key key);
/* Tell of the programs that have ended, for the list of start_poll_list(). 1: one has */
int start_serve(app_t *app, const struct pollfd *fds, int count);

/* answer.c */
#define LINE_WORDS_MAX	64
/* Divide a line into words at blanks; between "" or '' blanks belong to the word. The line is changed.
 * Their number, or -1: a quote has no end or there are too many */
int line_divide(char *line, char **words);
void answer_take(app_t *app, const json_node_t *answer);
/* Send a typed line. 0, or -1 with a message in the status line */
int answer_send_line(app_t *app, char *line);
/* Write a text of a program so that it is harmless on the terminal and has no line ends */
void answer_put(FILE *to, const char *text);

/* help.c */
void help_show(app_t *app);

/* draw.c */
/* The title of a panel in a rule over its width; active: it has the keys */
void draw_title(screen_t *screen, int row, int col, int width, int active, const char *title);
/* A text in as many rows as it needs, broken at blanks where possible. The first skip rows are left out, and those
 * beyond rows. Returns the rows that all of it needs */
int draw_wrapped(screen_t *screen, int row, int col, int width, int rows, int look, const char *text, int skip);
/* The keys of a page in a row: pairs of a key and what it does, ends with NULL. The last two pairs always stay. */
void draw_keys(screen_t *screen, int row, const char *const *pairs);
void draw_box(screen_t *screen, int row, int col, int rows, int cols, const char *title);

/* choose.c: the chosen one of a list that is known by its name, and by its place when it is gone */
int choose_place(const char *const *names, int count, char *chosen, size_t size, int *place);
/* The place after a key, or -1: the key does not move in a list */
int choose_move(enum key key, int place, int count, int page_rows);

#endif /* _OSMOCONSOLE_APP_H */
