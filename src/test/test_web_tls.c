/* The certificate for HTTPS of the bridge for web browsers: made, kept, replaced, refused */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/stat.h>
#include <arpa/inet.h>
#include <gnutls/gnutls.h>
#include <gnutls/x509.h>
#include "../osmoweb/tls.h"

#define DAY	(24 * 60 * 60)

static int fails;
static char dir[] = "test_web_tls_XXXXXX";
static char cert_file[64], key_file[64];
static time_t now;

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

static struct sockaddr *address_of(const char *text)
{
	static struct sockaddr_in6 address6;
	static struct sockaddr_in address;

	if (strchr(text, ':')) {
		address6 = (struct sockaddr_in6){ .sin6_family = AF_INET6 };
		inet_pton(AF_INET6, text, &address6.sin6_addr);
		return (struct sockaddr *)&address6;
	}
	address = (struct sockaddr_in){ .sin_family = AF_INET };
	inet_pton(AF_INET, text, &address.sin_addr);
	return (struct sockaddr *)&address;
}

static int own_files(const char *address, time_t at)
{
	return tls_own_files(cert_file, key_file, address_of(address), at);
}

/* The whole file as text, empty if it cannot be read */
static const char *content(const char *path, char *text, size_t size)
{
	FILE *file = fopen(path, "r");

	text[file ? fread(text, 1, size - 1, file) : 0] = '\0';
	if (file)
		fclose(file);
	return text;
}

static void put(const char *path, const char *text, mode_t mode)
{
	FILE *file;

	unlink(path);
	file = fopen(path, "w");
	if (file) {
		fputs(text, file);
		fclose(file);
	}
	chmod(path, mode);
}

static void remove_files(void)
{
	unlink(cert_file);
	unlink(key_file);
}

static int mode_of(const char *path)
{
	struct stat st;

	return stat(path, &st) < 0 ? -1 : (int)(st.st_mode & 0777);
}

static gnutls_x509_crt_t read_certificate(void)
{
	gnutls_datum_t text = { NULL, 0 };
	gnutls_x509_crt_t cert;

	gnutls_x509_crt_init(&cert);
	gnutls_load_file(cert_file, &text);
	if (gnutls_x509_crt_import(cert, &text, GNUTLS_X509_FMT_PEM) < 0)
		check(0, "the certificate can be read");
	gnutls_free(text.data);
	return cert;
}

static int no_name_twice(gnutls_x509_crt_t cert)
{
	unsigned char one[256], other[256];
	size_t len, other_len;
	unsigned int i, k;

	for (i = 0; len = sizeof(one), gnutls_x509_crt_get_subject_alt_name(cert, i, one, &len, NULL) >= 0; i++) {
		for (k = 0; k < i; k++) {
			other_len = sizeof(other);
			gnutls_x509_crt_get_subject_alt_name(cert, k, other, &other_len, NULL);
			if (len == other_len && !memcmp(one, other, len))
				return 0;
		}
	}
	return i >= 3;
}

static void test_made(void)
{
	gnutls_x509_crt_t cert;
	unsigned int bits, critical, ca;
	gnutls_ecc_curve_t curve;
	gnutls_datum_t x, y;
	char oid[64];
	size_t size = sizeof(oid);
	time_t from, until;

	check(own_files("127.0.0.1", now) == 0, "both files are made");
	check(mode_of(key_file) == 0600, "no one else can read the key");
	cert = read_certificate();
	check(gnutls_x509_crt_get_pk_algorithm(cert, &bits) == GNUTLS_PK_ECDSA && bits == 256, "the key is ECDSA with 256 bits");
	if (gnutls_x509_crt_get_pk_ecc_raw(cert, &curve, &x, &y) >= 0) {
		check(curve == GNUTLS_ECC_CURVE_SECP256R1, "on the curve P-256");
		gnutls_free(x.data);
		gnutls_free(y.data);
	}
	from = gnutls_x509_crt_get_activation_time(cert);
	until = gnutls_x509_crt_get_expiration_time(cert);
	check(from <= now && until > now + 390 * DAY && until - from <= 397 * DAY, "it is valid now and for 397 days at most");
	check(gnutls_x509_crt_check_hostname(cert, "localhost") != 0, "it names localhost");
	check(gnutls_x509_crt_check_ip(cert, (const unsigned char *)"\x7f\0\0\1", 4, 0) != 0, "it names 127.0.0.1");
	check(gnutls_x509_crt_check_ip(cert, (const unsigned char *)"\0\0\0\0\0\0\0\0\0\0\0\0\0\0\0\1", 16, 0) != 0, "it names ::1");
	check(gnutls_x509_crt_get_key_purpose_oid(cert, 0, oid, &size, &critical) >= 0 && !strcmp(oid, GNUTLS_KP_TLS_WWW_SERVER), "it is for a server");
	check(gnutls_x509_crt_get_basic_constraints(cert, &critical, &ca, NULL) >= 0 && !ca, "it is not for signing others");
	check(no_name_twice(cert), "it has no name or address twice");
	gnutls_x509_crt_deinit(cert);
}

static void test_kept(void)
{
	char cert[8192], key[4096], text[8192], first[TLS_FINGERPRINT_MAX], second[TLS_FINGERPRINT_MAX];

	content(cert_file, cert, sizeof(cert));
	content(key_file, key, sizeof(key));
	check(tls_load(cert_file, key_file, first) == 0 && strlen(first) == 95, "the files can be used, the fingerprint has 32 pairs");
	tls_unload();
	check(own_files("127.0.0.1", now + 300 * DAY) == 0 && !strcmp(content(cert_file, text, sizeof(text)), cert), "a later start keeps the certificate");
	check(own_files("0.0.0.0", now) == 0 && own_files("::", now) == 0 && own_files("::1", now) == 0
		&& !strcmp(content(cert_file, text, sizeof(text)), cert), "so do the addresses of all interfaces and one that it names");
	check(own_files("127.0.0.1", now + 397 * DAY) == 0 && strcmp(content(cert_file, text, sizeof(text)), cert), "one that is over is replaced");
	check(!strcmp(content(key_file, text, sizeof(text)), key), "for the same key");
	check(tls_load(cert_file, key_file, second) == 0 && strcmp(first, second), "it has another fingerprint");
	tls_unload();
	content(cert_file, cert, sizeof(cert));
	check(own_files("192.0.2.7", now) == 0 && strcmp(content(cert_file, text, sizeof(text)), cert), "one that does not name the address is replaced");
	content(cert_file, cert, sizeof(cert));
	check(own_files("192.0.2.7", now) == 0 && !strcmp(content(cert_file, text, sizeof(text)), cert), "the new one names it");
	check(own_files("2001:db8::7", now) == 0 && strcmp(content(cert_file, text, sizeof(text)), cert), "the same with an IPv6 address");
	content(cert_file, cert, sizeof(cert));
	check(own_files("2001:db8::7", now) == 0 && !strcmp(content(cert_file, text, sizeof(text)), cert), "which the new one names");
}

/* Files that are not taken stay as they are */
static void test_refused(void)
{
	char cert[8192], key[4096], text[8192], print[TLS_FINGERPRINT_MAX];

	content(cert_file, cert, sizeof(cert));
	content(key_file, key, sizeof(key));
	chmod(key_file, 0640);
	check(own_files("127.0.0.1", now) < 0 && mode_of(key_file) == 0640 && !strcmp(content(key_file, text, sizeof(text)), key), "a key that others can read is refused");
	chmod(key_file, 0600);

	put(key_file, "no key\n", 0600);
	check(own_files("127.0.0.1", now) < 0 && !strcmp(content(key_file, text, sizeof(text)), "no key\n"), "a key file of another form is refused");
	unlink(key_file);
	check(own_files("127.0.0.1", now) < 0 && access(key_file, F_OK) < 0 && !strcmp(content(cert_file, text, sizeof(text)), cert), "a certificate without its key is refused");
	put(key_file, key, 0600);

	put(cert_file, "no certificate\n", 0644);
	check(own_files("127.0.0.1", now) < 0 && !strcmp(content(cert_file, text, sizeof(text)), "no certificate\n"), "a certificate file of another form is refused");
	unlink(cert_file);
	check(symlink("nowhere", cert_file) == 0 && own_files("127.0.0.1", now) < 0, "a link is refused");
	unlink(cert_file);
	check(own_files("127.0.0.1", now) == 0 && !strcmp(content(key_file, text, sizeof(text)), key), "a key without a certificate gets one");
	content(cert_file, cert, sizeof(cert));

	remove_files();
	check(own_files("127.0.0.1", now) == 0, "new files");
	put(cert_file, cert, 0644);
	check(tls_load(cert_file, key_file, print) < 0, "a certificate for another key cannot be used");
	check(tls_load("missing", key_file, print) < 0 && tls_load(cert_file, "missing", print) < 0, "nor can missing files");
}

/* A certificate of the user in the place of the one made here */
static void test_foreign(void)
{
	gnutls_datum_t text = { NULL, 0 };
	gnutls_x509_privkey_t key;
	gnutls_x509_crt_t cert;
	char before[8192], after[8192];

	gnutls_x509_privkey_init(&key);
	gnutls_load_file(key_file, &text);
	gnutls_x509_privkey_import2(key, &text, GNUTLS_X509_FMT_PEM, NULL, 0);
	gnutls_free(text.data);
	gnutls_x509_crt_init(&cert);
	gnutls_x509_crt_set_version(cert, 3);
	gnutls_x509_crt_set_serial(cert, "\1", 1);
	gnutls_x509_crt_set_dn_by_oid(cert, GNUTLS_OID_X520_COMMON_NAME, 0, "example", 7);
	gnutls_x509_crt_set_activation_time(cert, now - 2 * DAY);
	gnutls_x509_crt_set_expiration_time(cert, now - DAY);
	gnutls_x509_crt_set_key(cert, key);
	gnutls_x509_crt_sign2(cert, cert, key, GNUTLS_DIG_SHA256, 0);
	gnutls_x509_crt_export2(cert, GNUTLS_X509_FMT_PEM, &text);
	put(cert_file, (const char *)text.data, 0644);
	gnutls_free(text.data);
	gnutls_x509_crt_deinit(cert);
	gnutls_x509_privkey_deinit(key);
	content(cert_file, before, sizeof(before));
	check(before[0] && own_files("127.0.0.1", now) < 0 && !strcmp(content(cert_file, after, sizeof(after)), before), "one that is over and has another subject is not replaced");
}

int main(void)
{
	now = time(NULL);
	if (!mkdtemp(dir)) {
		perror(dir);
		return 1;
	}
	snprintf(cert_file, sizeof(cert_file), "%s/web-tls.crt", dir);
	snprintf(key_file, sizeof(key_file), "%s/web-tls.key", dir);
	test_made();
	test_kept();
	test_refused();
	test_foreign();
	remove_files();
	check(rmdir(dir) == 0, "no other file is left");
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails ? 1 : 0;
}
