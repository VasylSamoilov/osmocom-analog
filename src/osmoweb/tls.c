/* HTTPS for the browsers: the certificate and its key, the encrypted connections */

#include <stdio.h>
#include "tls.h"

#ifdef HAVE_GNUTLS

#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#include <ifaddrs.h>
#include <sys/stat.h>
#include <netinet/in.h>
#include <gnutls/gnutls.h>
#include <gnutls/crypto.h>
#include <gnutls/x509.h>

#define TLS_PRIORITY	"NORMAL:-VERS-ALL:+VERS-TLS1.3:+VERS-TLS1.2"
#define TLS_NAME	"osmo-web"		/* the subject and issuer of the certificates made here */
#define TLS_FILE_MAX	65536			/* bytes of a file made here */
#define TLS_DAY		(24 * 60 * 60)		/* seconds */
#define TLS_VALID_DAYS	397			/* browsers may refuse a longer validity */
#define TLS_RECORD	0x16			/* the first byte of a client that speaks TLS */

struct tls_session {
	gnutls_session_t	gnutls;
	int			fd;
	int			begun;		/* the first byte was that of a handshake */
	int			ready;		/* the handshake is done */
	int			unsent;		/* the library holds a record that the socket has not taken */
};

static gnutls_certificate_credentials_t tls_credentials;
static gnutls_priority_t tls_priority;

int tls_built_in(void)
{
	return 1;
}

/* A file made here as text to be freed. With secret it must be readable by this user only. 0, -ENOENT, or
 * -EPERM: it is not taken */
static int read_own(const char *path, int secret, gnutls_datum_t *text)
{
	struct stat st;
	ssize_t n;
	int fd;

	fd = open(path, O_RDONLY | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK);
	if (fd < 0)
		return (errno == ENOENT) ? -ENOENT : -EPERM;
	if (fstat(fd, &st) < 0 || !S_ISREG(st.st_mode) || st.st_uid != getuid() || (secret && (st.st_mode & 077)) || st.st_size > TLS_FILE_MAX) {
		close(fd);
		return -EPERM;
	}
	text->data = malloc((size_t)st.st_size + 1);
	n = text->data ? read(fd, text->data, (size_t)st.st_size) : -1;
	close(fd);
	if (n < 0) {
		free(text->data);
		text->data = NULL;
		return -EPERM;
	}
	text->data[n] = '\0';
	text->size = (unsigned int)n;
	return 0;
}

/* The whole file at once, by a second one that takes its name. 0 or -errno */
static int write_own(const char *path, const gnutls_datum_t *text, mode_t mode)
{
	char temp[600];
	int fd, rc = 0;

	if ((size_t)snprintf(temp, sizeof(temp), "%s.new", path) >= sizeof(temp))
		return -ENAMETOOLONG;
	unlink(temp);
	fd = open(temp, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, mode);
	if (fd < 0)
		return -errno;
	if (write(fd, text->data, text->size) != (ssize_t)text->size)
		rc = -EIO;
	if (close(fd) < 0)
		rc = -EIO;
	if (rc == 0 && rename(temp, path) < 0)
		rc = -errno;
	if (rc < 0)
		unlink(temp);
	return rc;
}

/* The bytes of an IPv4 or IPv6 address, size 0 for that of all interfaces and for one of another family */
static gnutls_datum_t address_bytes(const struct sockaddr *address)
{
	static const unsigned char all[16];
	gnutls_datum_t bytes = { NULL, 0 };

	if (address && address->sa_family == AF_INET) {
		bytes.data = (unsigned char *)&((struct sockaddr_in *)address)->sin_addr;
		bytes.size = 4;
	} else if (address && address->sa_family == AF_INET6) {
		bytes.data = (unsigned char *)&((struct sockaddr_in6 *)address)->sin6_addr;
		bytes.size = 16;
	}
	if (bytes.size && !memcmp(bytes.data, all, bytes.size))
		bytes.size = 0;
	return bytes;
}

static int same_address(const struct sockaddr *one, const struct sockaddr *other)
{
	gnutls_datum_t a = address_bytes(one), b = address_bytes(other);

	return a.size == b.size && (!a.size || !memcmp(a.data, b.data, a.size));
}

/* 1 if the certificate names the address, or the address is that of all interfaces */
static int names_address(gnutls_x509_crt_t cert, const struct sockaddr *address)
{
	gnutls_datum_t bytes = address_bytes(address);

	return !bytes.size || gnutls_x509_crt_check_ip(cert, bytes.data, bytes.size, 0) != 0;
}

static int add_address(gnutls_x509_crt_t cert, const struct sockaddr *address)
{
	gnutls_datum_t bytes = address_bytes(address);

	if (!bytes.size)
		return 0;
	return gnutls_x509_crt_set_subject_alt_name(cert, GNUTLS_SAN_IPADDRESS, bytes.data, bytes.size, GNUTLS_FSAN_APPEND);
}

/* The addresses of the interfaces, each once, without those that are named already */
static int add_interfaces(gnutls_x509_crt_t cert, const struct ifaddrs *list, const struct sockaddr *const named[], int count)
{
	const struct ifaddrs *entry, *before;
	int i, rc = 0;

	for (entry = list; entry && rc >= 0; entry = entry->ifa_next) {
		for (i = 0; i < count && !same_address(named[i], entry->ifa_addr); i++)
			;
		for (before = list; before != entry && !same_address(before->ifa_addr, entry->ifa_addr); before = before->ifa_next)
			;
		if (i == count && before == entry)
			rc = add_address(cert, entry->ifa_addr);
	}
	return rc;
}

/* The host name of the computer, if it is one that a certificate can carry */
static int add_host_name(gnutls_x509_crt_t cert)
{
	char name[256] = "";
	const char *p;

	if (gethostname(name, sizeof(name) - 1) < 0 || !name[0] || !strcasecmp(name, "localhost"))
		return 0;
	for (p = name; *p; p++) {
		if (!isalnum((unsigned char)*p) && *p != '-' && *p != '.')
			return 0;
	}
	return gnutls_x509_crt_set_subject_alt_name(cert, GNUTLS_SAN_DNSNAME, name, (unsigned int)strlen(name), GNUTLS_FSAN_APPEND);
}

/* The names and addresses under which browsers may reach this computer */
static int add_names(gnutls_x509_crt_t cert, const struct sockaddr *address)
{
	const struct sockaddr_in loopback = { .sin_family = AF_INET, .sin_addr.s_addr = htonl(INADDR_LOOPBACK) };
	const struct sockaddr_in6 loopback6 = { .sin6_family = AF_INET6, .sin6_addr = IN6ADDR_LOOPBACK_INIT };
	const struct sockaddr *const named[] = { (const struct sockaddr *)&loopback, (const struct sockaddr *)&loopback6, address };
	struct ifaddrs *list = NULL;
	int rc;

	rc = gnutls_x509_crt_set_subject_alt_name(cert, GNUTLS_SAN_DNSNAME, "localhost", 9, GNUTLS_FSAN_SET);
	if (rc >= 0)
		rc = add_host_name(cert);
	if (rc >= 0)
		rc = add_address(cert, named[0]);
	if (rc >= 0)
		rc = add_address(cert, named[1]);
	if (rc >= 0 && !same_address(address, named[0]) && !same_address(address, named[1]))
		rc = add_address(cert, address);
	if (rc < 0 || getifaddrs(&list) < 0)
		return rc;
	rc = add_interfaces(cert, list, named, 3);
	freeifaddrs(list);
	return rc;
}

/* The fields of a new certificate, signed with its own key. 0 or an error of the library */
static int fill_certificate(gnutls_x509_crt_t cert, gnutls_x509_privkey_t key, const struct sockaddr *address, time_t now)
{
	const time_t from = now - TLS_DAY;	/* for devices with a clock that is late */
	unsigned char serial[16];
	int rc;

	rc = gnutls_rnd(GNUTLS_RND_NONCE, serial, sizeof(serial));
	/* the serial number is positive and has no leading zeros */
	serial[0] = (unsigned char)((serial[0] & 0x3f) | 0x40);
	if (rc >= 0)
		rc = gnutls_x509_crt_set_version(cert, 3);
	if (rc >= 0)
		rc = gnutls_x509_crt_set_serial(cert, serial, sizeof(serial));
	if (rc >= 0)
		rc = gnutls_x509_crt_set_dn_by_oid(cert, GNUTLS_OID_X520_COMMON_NAME, 0, TLS_NAME, sizeof(TLS_NAME) - 1);
	if (rc >= 0)
		rc = gnutls_x509_crt_set_activation_time(cert, from);
	if (rc >= 0)
		rc = gnutls_x509_crt_set_expiration_time(cert, from + (time_t)TLS_VALID_DAYS * TLS_DAY);
	if (rc >= 0)
		rc = gnutls_x509_crt_set_key(cert, key);
	if (rc >= 0)
		rc = gnutls_x509_crt_set_basic_constraints(cert, 0, -1);
	if (rc >= 0)
		rc = gnutls_x509_crt_set_key_usage(cert, GNUTLS_KEY_DIGITAL_SIGNATURE);
	if (rc >= 0)
		rc = gnutls_x509_crt_set_key_purpose_oid(cert, GNUTLS_KP_TLS_WWW_SERVER, 0);
	if (rc >= 0)
		rc = add_names(cert, address);
	if (rc >= 0)
		rc = gnutls_x509_crt_sign2(cert, cert, key, GNUTLS_DIG_SHA256, 0);
	return rc;
}

/* A new certificate for the key into its file. 0 or -1 with a message */
static int make_certificate(const char *path, gnutls_x509_privkey_t key, const struct sockaddr *address, time_t now)
{
	gnutls_x509_crt_t cert;
	gnutls_datum_t text = { NULL, 0 };
	const char *why = NULL;
	int rc;

	rc = gnutls_x509_crt_init(&cert);
	if (rc >= 0) {
		rc = fill_certificate(cert, key, address, now);
		if (rc >= 0)
			rc = gnutls_x509_crt_export2(cert, GNUTLS_X509_FMT_PEM, &text);
		gnutls_x509_crt_deinit(cert);
	}
	if (rc < 0) {
		why = gnutls_strerror(rc);
	} else {
		rc = write_own(path, &text, 0644);
		if (rc < 0)
			why = strerror(-rc);
	}
	gnutls_free(text.data);
	if (why)
		fprintf(stderr, "The certificate '%s' cannot be made: %s\n", path, why);
	return why ? -1 : 0;
}

/* A new key into its file. 0 or -1 with a message */
static int make_key(const char *path, gnutls_x509_privkey_t key)
{
	gnutls_datum_t text = { NULL, 0 };
	const char *why = NULL;
	int rc;

	rc = gnutls_x509_privkey_generate(key, GNUTLS_PK_ECDSA, GNUTLS_CURVE_TO_BITS(GNUTLS_ECC_CURVE_SECP256R1), 0);
	if (rc >= 0)
		rc = gnutls_x509_privkey_export2_pkcs8(key, GNUTLS_X509_FMT_PEM, NULL, GNUTLS_PKCS_PLAIN, &text);
	if (rc < 0) {
		why = gnutls_strerror(rc);
	} else {
		rc = write_own(path, &text, 0600);
		if (rc < 0)
			why = strerror(-rc);
		gnutls_memset(text.data, 0, text.size);
	}
	gnutls_free(text.data);
	if (why)
		fprintf(stderr, "The key '%s' cannot be made: %s\n", path, why);
	return why ? -1 : 0;
}

/* The key from its file, or a new one if there is neither a key nor a certificate. 0 or -1 with a message */
static int own_key(const char *key_file, const char *cert_file, gnutls_x509_privkey_t key)
{
	gnutls_datum_t text = { NULL, 0 };
	int rc;

	rc = read_own(key_file, 1, &text);
	if (rc == -ENOENT && access(cert_file, F_OK) == 0) {
		fprintf(stderr, "The certificate '%s' is not taken: its key '%s' is missing. Remove the certificate to get a new one.\n", cert_file, key_file);
		return -1;
	}
	if (rc == -ENOENT)
		return make_key(key_file, key);
	if (rc < 0) {
		fprintf(stderr, "The key file '%s' is not taken: it must be a file of this user that no one else can read (mode 0600).\n", key_file);
		return -1;
	}
	rc = gnutls_x509_privkey_import2(key, &text, GNUTLS_X509_FMT_PEM, NULL, 0);
	gnutls_memset(text.data, 0, text.size);
	free(text.data);
	if (rc < 0) {
		fprintf(stderr, "The key file '%s' is not taken: it has no key in PEM form.\n", key_file);
		return -1;
	}
	return 0;
}

/* 1 if the certificate has the subject that those made here have */
static int made_here(gnutls_x509_crt_t cert)
{
	char name[64] = "";
	size_t size = sizeof(name);

	return gnutls_x509_crt_get_dn_by_oid(cert, GNUTLS_OID_X520_COMMON_NAME, 0, 0, name, &size) >= 0 && !strcmp(name, TLS_NAME);
}

/* Look at the certificate in the file. 0: it is good, 1: a new one is needed, -1: it is not taken, with a message */
static int check_certificate(const char *path, const struct sockaddr *address, time_t now)
{
	gnutls_datum_t text = { NULL, 0 };
	gnutls_x509_crt_t cert;
	const char *why = NULL;
	int rc;

	rc = read_own(path, 0, &text);
	if (rc == -ENOENT)
		return 1;
	if (rc < 0) {
		fprintf(stderr, "The certificate '%s' is not taken: it must be a file of this user.\n", path);
		return -1;
	}
	rc = gnutls_x509_crt_init(&cert);
	if (rc >= 0) {
		rc = gnutls_x509_crt_import(cert, &text, GNUTLS_X509_FMT_PEM);
		if (rc >= 0 && gnutls_x509_crt_get_expiration_time(cert) <= now)
			why = "is over";
		else if (rc >= 0 && !names_address(cert, address))
			why = "does not name the address of --listen";
		if (why && !made_here(cert)) {
			fprintf(stderr, "The certificate '%s' %s and was not made by osmo-web: give another one with --tls-cert and --tls-key, or remove it.\n", path, why);
			gnutls_x509_crt_deinit(cert);
			free(text.data);
			return -1;
		}
		gnutls_x509_crt_deinit(cert);
	}
	free(text.data);
	if (rc < 0) {
		fprintf(stderr, "The certificate '%s' is not taken: it is not in PEM form.\n", path);
		return -1;
	}
	if (why)
		fprintf(stderr, "The certificate '%s' %s: a new one is made, each device has to accept it once.\n", path, why);
	return why ? 1 : 0;
}

int tls_own_files(const char *cert_file, const char *key_file, const struct sockaddr *address, time_t now)
{
	gnutls_x509_privkey_t key;
	int rc;

	if (gnutls_x509_privkey_init(&key) < 0)
		return -1;
	rc = own_key(key_file, cert_file, key);
	if (rc == 0)
		rc = check_certificate(cert_file, address, now);
	if (rc > 0)
		rc = make_certificate(cert_file, key, address, now);
	gnutls_x509_privkey_deinit(key);
	return rc;
}

/* The SHA-256 digest of the first certificate as pairs of hexadecimal digits */
static int make_fingerprint(char fingerprint[TLS_FINGERPRINT_MAX])
{
	unsigned char digest[32];
	size_t size = sizeof(digest), i;
	gnutls_datum_t der;
	int rc;

	rc = gnutls_certificate_get_crt_raw(tls_credentials, 0, 0, &der);
	if (rc >= 0)
		rc = gnutls_fingerprint(GNUTLS_DIG_SHA256, &der, digest, &size);
	if (rc < 0)
		return rc;
	for (i = 0; i < size; i++)
		sprintf(fingerprint + i * 3, "%02X%s", digest[i], (i + 1 < size) ? ":" : "");
	return 0;
}

int tls_load(const char *cert_file, const char *key_file, char fingerprint[TLS_FINGERPRINT_MAX])
{
	gnutls_datum_t cert = { NULL, 0 }, key = { NULL, 0 };
	int rc;

	if (gnutls_load_file(cert_file, &cert) < 0 || gnutls_load_file(key_file, &key) < 0) {
		fprintf(stderr, "The %s '%s' cannot be read.\n", cert.data ? "key" : "certificate", cert.data ? key_file : cert_file);
		gnutls_free(cert.data);
		return -1;
	}
	rc = gnutls_certificate_allocate_credentials(&tls_credentials);
	if (rc >= 0)
		rc = gnutls_certificate_set_x509_key_mem2(tls_credentials, &cert, &key, GNUTLS_X509_FMT_PEM, NULL, 0);
	if (rc >= 0)
		rc = gnutls_priority_init(&tls_priority, TLS_PRIORITY, NULL);
	if (rc >= 0)
		rc = make_fingerprint(fingerprint);
	gnutls_memset(key.data, 0, key.size);
	gnutls_free(key.data);
	gnutls_free(cert.data);
	if (rc < 0) {
		fprintf(stderr, "The certificate '%s' with the key '%s' cannot be used: %s\n", cert_file, key_file, gnutls_strerror(rc));
		tls_unload();
		return -1;
	}
	return 0;
}

void tls_unload(void)
{
	if (tls_priority)
		gnutls_priority_deinit(tls_priority);
	if (tls_credentials)
		gnutls_certificate_free_credentials(tls_credentials);
	tls_priority = NULL;
	tls_credentials = NULL;
}

tls_session_t *tls_open(int fd)
{
	tls_session_t *session = calloc(1, sizeof(*session));

	if (!session)
		return NULL;
	if (gnutls_init(&session->gnutls, GNUTLS_SERVER | GNUTLS_NONBLOCK) < 0) {
		free(session);
		return NULL;
	}
	if (gnutls_priority_set(session->gnutls, tls_priority) < 0 || gnutls_credentials_set(session->gnutls, GNUTLS_CRD_CERTIFICATE, tls_credentials) < 0) {
		tls_close(session, 0);
		return NULL;
	}
	gnutls_certificate_server_set_request(session->gnutls, GNUTLS_CERT_IGNORE);
	gnutls_transport_set_int(session->gnutls, fd);
	session->fd = fd;
	return session;
}

void tls_close(tls_session_t *session, int last)
{
	if (last && session->ready)
		gnutls_bye(session->gnutls, GNUTLS_SHUT_WR);
	gnutls_deinit(session->gnutls);
	free(session);
}

short tls_handshake_events(const tls_session_t *session)
{
	if (session->ready)
		return 0;
	return (session->begun && gnutls_record_get_direction(session->gnutls)) ? POLLOUT : POLLIN;
}

/* One step of the handshake. 0: it is done, -EAGAIN: it waits for the socket, -EPROTO: it has failed */
static int handshake(tls_session_t *session)
{
	int rc = gnutls_handshake(session->gnutls);

	if (rc >= 0) {
		session->ready = 1;
		return 0;
	}
	if (!gnutls_error_is_fatal(rc))
		return -EAGAIN;
	gnutls_alert_send_appropriate(session->gnutls, rc);
	return -EPROTO;
}

/* Look at the first byte of the client and leave it in the socket. 0 when it begins a handshake */
static int first_byte(tls_session_t *session)
{
	unsigned char byte;
	ssize_t n = recv(session->fd, &byte, 1, MSG_PEEK);

	if (n < 0)
		return (errno == EAGAIN || errno == EINTR) ? -EAGAIN : -errno;
	if (n == 0)
		return -ECONNRESET;
	if (byte != TLS_RECORD)
		return isupper(byte) ? -EPROTONOSUPPORT : -EPROTO;
	session->begun = 1;
	return 0;
}

ssize_t tls_read(tls_session_t *session, void *data, size_t len)
{
	ssize_t n;
	int rc = 0;

	if (!session->begun)
		rc = first_byte(session);
	if (rc == 0 && !session->ready)
		rc = handshake(session);
	if (rc < 0)
		return rc;
	n = gnutls_record_recv(session->gnutls, data, len);
	if (n >= 0)
		return n;
	/* a client that asks for another handshake is not served */
	if (n == GNUTLS_E_REHANDSHAKE || gnutls_error_is_fatal((int)n))
		return -EPROTO;
	return -EAGAIN;
}

int tls_pending(const tls_session_t *session)
{
	return session->ready && gnutls_record_check_pending(session->gnutls) > 0;
}

ssize_t tls_write(tls_session_t *session, const void *data, size_t len)
{
	size_t done = 0;
	ssize_t n;

	if (!session->ready) {
		if (tls_handshake_events(session) == POLLOUT && handshake(session) == -EPROTO)
			return -EPROTO;
		return 0;
	}
	while (done < len) {
		/* a record that the library holds is sent with a call without data, which returns the bytes in it */
		if (session->unsent)
			n = gnutls_record_send(session->gnutls, NULL, 0);
		else
			n = gnutls_record_send(session->gnutls, (const char *)data + done, len - done);
		session->unsent = (n == GNUTLS_E_AGAIN || n == GNUTLS_E_INTERRUPTED);
		if (session->unsent)
			break;
		if (n <= 0)
			return -EPROTO;
		done += (size_t)n;
	}
	return (ssize_t)done;
}

#else /* HAVE_GNUTLS */

int tls_built_in(void)
{
	return 0;
}

int tls_own_files(const char *cert_file, const char *key_file, const struct sockaddr *address, time_t now)
{
	(void)cert_file;
	(void)key_file;
	(void)address;
	(void)now;
	return -1;
}

int tls_load(const char *cert_file, const char *key_file, char fingerprint[TLS_FINGERPRINT_MAX])
{
	(void)cert_file;
	(void)key_file;
	(void)fingerprint;
	return -1;
}

void tls_unload(void)
{
}

tls_session_t *tls_open(int fd)
{
	(void)fd;
	return NULL;
}

void tls_close(tls_session_t *session, int last)
{
	(void)session;
	(void)last;
}

short tls_handshake_events(const tls_session_t *session)
{
	(void)session;
	return 0;
}

ssize_t tls_read(tls_session_t *session, void *data, size_t len)
{
	(void)session;
	(void)data;
	(void)len;
	return -1;
}

int tls_pending(const tls_session_t *session)
{
	(void)session;
	return 0;
}

ssize_t tls_write(tls_session_t *session, const void *data, size_t len)
{
	(void)session;
	(void)data;
	(void)len;
	return -1;
}

#endif /* HAVE_GNUTLS */
