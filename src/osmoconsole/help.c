/* The help of the console (app.h) */

#include <string.h>
#include "app.h"

static const char help[] =
	"On every page\n"
	"  0             the overview\n"
	"  1 to 9        the page of a program, by the number in its tab\n"
	"  n             start a program: its command line, and the saved or running radio it uses\n"
	"  X             stop the program that is chosen, if it was started in this console\n"
	"  ?             this help\n"
	"  q, Ctrl-C     end; the programs go on running\n"
	"  Ctrl-L        write the screen anew\n"
	"  Ctrl-Z        stop until the shell continues it with 'fg'\n"
	"\n"
	"In a list\n"
	"  Up, Down, PgUp, PgDn, Home, End\n"
	"\n"
	"Overview\n"
	"  Enter         the page of the program\n"
	"\n"
	"Page of a program\n"
	"  Tab           to the other panel; the one with the double line has the keys\n"
	"  Enter         at a component: to its values\n"
	"                at a setting: edit it\n"
	"                at an action: its arguments, and run it\n"
	"                at any other: its whole value\n"
	"  /             show only components and names that contain a text\n"
	"  :             a request in the words of osmo-ctl: get, set, do, list, history, hello.\n"
	"                Words with blanks stand between \" or '\n"
	"  S             save the changed settings in the configuration file\n"
	"  Esc           back: to the components, without filter, to the overview\n"
	"\n"
	"While a value is typed\n"
	"  Enter         send it; the program decides whether it takes it\n"
	"  Esc           leave it as it was\n"
	"  Left, Right, Home, End, Backspace, Delete\n"
	"In the arguments of an action\n"
	"  Up, Down, Tab the other arguments and [ Run ]; one with * must be given\n"
	"  Left, Right   another choice\n"
	"\n"
	"Rows of a component\n"
	"  [at start]    a setting that counts only at the start of the program: read only\n"
	"  Last          what has happened, the newest first\n"
	"\n"
	"Characters that a terminal would not show, or would obey\n"
	"  <0x1B>        a control character by its number; a line feed and a carriage return are signs of one column\n"
	"  <U+202E>      a character that changes the direction of the text\n";

void help_show(app_t *app)
{
	dialog_text(app, "Help", strdup(help));
}
