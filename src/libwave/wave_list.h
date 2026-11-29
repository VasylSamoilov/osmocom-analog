/* lists of files read as one stream (libwave internal)
 *
 * A name is a list if it is one of:
 *  - several names, one per line ('\n' between them: the option given more than once, wave_name_append())
 *  - a glob pattern (* ? [) that is no existing file: the matches, sorted
 *  - a .m3u or .m3u8 file (by its extension), "@<file>" or "@-" (the names from stdin): one name per line,
 *    '#' lines (#EXTM3U, #EXTINF ...) and empty lines left out, relative names relative to the list's folder
 *    (of stdin: to the current folder), a UTF-8 BOM at the start left out; read as the stream goes on
 * The items of a line list may be lists themselves (a glob, a .m3u); the lines of a .m3u are files.
 */

struct wave_list;

/* 1 if the name is a list (as above) */
int wave_name_is_list(const char *name);
/* the list, NULL on error (logged, *rc_p) */
struct wave_list *wave_list_open(const char *name, int *rc_p);
/* the next file name (valid until the next call), NULL at the end; *number_p: its number in the list, from 1 */
const char *wave_list_next(struct wave_list *list, int *number_p);
void wave_list_close(struct wave_list *list);
/* the name of a list's first file (wave.h) */
int wave_list_first(const char *name, char *first, size_t size);
/* an SDR program's IQ recording name (wave.h) */
int wave_iq_name_info(const char *name, double *centre, int *rate, char *type, size_t type_size);
