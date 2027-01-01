/* The radios the user has picked, kept in a file so that they are there after a restart
 *
 * The file is one line: {"saved_at":<seconds since 1970>,"radios":[{...},...]}
 * The bridge does not look into a radio: the pages write and read its members.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <time.h>
#include <unistd.h>
#include <sys/stat.h>
#include "store.h"

static char store_path[512];
static char *store_radios;		/* the array as text, NULL: none */
static long long store_saved_at, store_revision;
static int store_blocked;		/* a file that is not the store's is there */

const char *web_store_radios(void)
{
	return store_radios ? store_radios : "[]";
}

long long web_store_saved_at(void)
{
	return store_saved_at;
}

long long web_store_revision(void)
{
	return store_revision;
}

/* The whole file as text, at most STORE_FILE_MAX bytes. NULL with errno */
static char *read_file(const char *path)
{
	struct stat st;
	char *text;
	ssize_t n;
	int fd;

	fd = open(path, O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
	if (fd < 0)
		return NULL;
	if (fstat(fd, &st) < 0 || !S_ISREG(st.st_mode) || st.st_size > STORE_FILE_MAX) {
		close(fd);
		errno = EFBIG;
		return NULL;
	}
	text = malloc((size_t)st.st_size + 1);
	n = text ? read(fd, text, (size_t)st.st_size) : -1;
	close(fd);
	if (n < 0) {
		free(text);
		errno = EIO;
		return NULL;
	}
	text[n] = '\0';
	return text;
}

/* Keep an array as the list. 0 or -ENOMEM */
static int keep(const json_node_t *radios, long long saved_at)
{
	json_out_t out = { 0 };

	json_copy(&out, NULL, radios);
	if (out.nomem || !out.text) {
		json_free(&out);
		return -ENOMEM;
	}
	free(store_radios);
	store_radios = out.text;
	store_saved_at = saved_at;
	store_revision++;
	return 0;
}

int web_store_load(const char *path)
{
	const json_node_t *radios, *saved;
	json_node_t *nodes;
	size_t count;
	char *text;
	int rc;

	snprintf(store_path, sizeof(store_path), "%s", path);
	store_blocked = 0;
	text = read_file(path);
	if (!text)
		return (errno == ENOENT) ? 0 : -(store_blocked = errno);
	count = json_count_nodes(text);
	nodes = calloc(count + 1, sizeof(*nodes));
	rc = -EINVAL;
	if (nodes && json_parse(nodes, count + 1, text) >= 0 && nodes[0].type == JSON_OBJECT) {
		radios = json_get(&nodes[0], "radios");
		saved = json_get(&nodes[0], "saved_at");
		if (radios && radios->type == JSON_ARRAY)
			rc = keep(radios, (saved && saved->type == JSON_NUMBER) ? atoll(saved->text) : 0);
	}
	free(nodes);
	free(text);
	if (rc < 0)
		store_blocked = -rc;
	return rc;
}

void web_make_directories(const char *path)
{
	char dir[sizeof(store_path)];
	char *slash;

	snprintf(dir, sizeof(dir), "%s", path);
	for (slash = strchr(dir + 1, '/'); slash; slash = strchr(slash + 1, '/')) {
		*slash = '\0';
		mkdir(dir, 0700);
		*slash = '/';
	}
}

int web_store_save(const json_node_t *radios)
{
	char temp[sizeof(store_path) + 8];
	json_out_t out = { 0 };
	long long now = (long long)time(NULL);
	int fd, rc;

	if (!store_path[0])
		return -ENOENT;
	if (store_blocked)
		return -EEXIST;
	json_open(&out, NULL, '{');
	json_integer(&out, "saved_at", now);
	json_copy(&out, "radios", radios);
	json_close(&out, '}');
	json_newline(&out);
	if (out.nomem || out.len > STORE_FILE_MAX) {
		rc = out.nomem ? -ENOMEM : -E2BIG;
		json_free(&out);
		return rc;
	}
	web_make_directories(store_path);
	snprintf(temp, sizeof(temp), "%s.new", store_path);
	fd = open(temp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC | O_NOFOLLOW, 0600);
	if (fd < 0) {
		rc = -errno;
		json_free(&out);
		return rc;
	}
	rc = (write(fd, out.text, out.len) == (ssize_t)out.len && fchmod(fd, 0600) == 0) ? 0 : -EIO;
	if (close(fd) < 0)
		rc = -EIO;
	json_free(&out);
	if (rc == 0 && rename(temp, store_path) < 0)
		rc = -errno;
	if (rc < 0) {
		unlink(temp);
		return rc;
	}
	return keep(radios, now);
}
