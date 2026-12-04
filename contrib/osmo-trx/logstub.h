/* rpitx.c's logging, for fuzz_crystal.c: every line to log_line() */
#include <stdio.h>
extern int log_verbose;
void log_line(int level, const char *text);
enum { DSDR };
#define LOGL_DEBUG 1
#define LOGL_INFO 3
#define LOGL_NOTICE 5
#define LOGL_ERROR 7
#define LOGP(ss, level, fmt, args...) do { char _l[1024]; snprintf(_l, sizeof(_l), fmt, ## args); log_line(level, _l); } while (0)
