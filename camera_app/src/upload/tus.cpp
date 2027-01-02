/* Upload backend for a file server that speaks tus 1.0 (https://tus.io), the open resumable-upload protocol, such as
 * AP_Cloud. Each file is created as an upload (POST), sent in chunks (PATCH) and, after a dropped connection,
 * continued from the offset the server reports (HEAD). The whole file's SHA-256 goes with the creation request and the
 * server checks it, so a finished upload is a verified one. Before sending, the file server is asked whether it already
 * has the same content (AP_Cloud's GET /api/v1/files/<folder>/<name>; leave `stat_path` blank for a server without it).
 *
 * The credentials are in the rclone-format file under [tus]:
 *   url = https://files.example.org      the server, https only (a port and a path prefix may follow the host)
 *   token = apfs_...                     a bearer token (AP_Cloud: Vehicles > Create upload token)
 *   tus_path = /api/v1/uploads           optional: where uploads are created, below url (this is the default)
 *   stat_path = /api/v1/files            optional: the "already there?" lookup (this is the default; blank = skip it)
 * The folder the camera is set to upload into is sent as the `folder` metadata, so it is the vehicle's name,
 * optionally with subfolders, and photos and recordings go below it. */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "apcam/json_reader.h"
#include "camera_app/https.h"
#include "camera_app/upload_backend.h"
#include "upload_util.h"

#include <psa/crypto.h>

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <new>
#include <set>
#include <string>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <unistd.h>

#define CHUNK_BYTES (4U * 1024U * 1024U)
#define ATTEMPTS 4
#define BODY_BYTES 4096
#define NAME_MAX_BYTES 255
#define TUS_HEADERS "Tus-Resumable: 1.0.0\r\n"

/* SHA-256 of an open local file (the descriptor that is then uploaded, so what is hashed is what is sent). `stop` is
 * checked on every read: `*stopped` is set and false returned. */
static bool file_sha256(int fd, char out[65], uint64_t *size_out, const std::atomic<bool> *stop, bool *stopped)
{
    if (psa_crypto_init() != PSA_SUCCESS) return false;
    psa_hash_operation_t hash = PSA_HASH_OPERATION_INIT;
    if (psa_hash_setup(&hash, PSA_ALG_SHA_256) != PSA_SUCCESS) return false;
    unsigned char buffer[16384];
    uint64_t total = 0;
    for (;;) {
        if (stop && stop->load()) { *stopped = true; psa_hash_abort(&hash); return false; }
        const ssize_t n = pread(fd, buffer, sizeof(buffer), (off_t)total);
        if (n < 0 && errno == EINTR) continue;
        if (n < 0) { psa_hash_abort(&hash); return false; }
        if (n == 0) break;
        if (psa_hash_update(&hash, buffer, (size_t)n) != PSA_SUCCESS) { psa_hash_abort(&hash); return false; }
        total += (uint64_t)n;
    }
    unsigned char digest[32];
    size_t length = 0;
    if (psa_hash_finish(&hash, digest, sizeof(digest), &length) != PSA_SUCCESS || length != 32) return false;
    for (int i = 0; i < 32; i++) snprintf(out + i * 2, 3, "%02x", digest[i]);
    if (size_out) *size_out = total;
    return true;
}

namespace {

class APC_TusBackend : public APC_UploadBackend {
public:
    ~APC_TusBackend() override
    {
        ca_https_close(_api);
        secure_zero(_token, sizeof(_token));
    }
    bool init(const ca_upload_target *target, char *error, size_t error_size);
    ca_put_result put(const char *remote_dir, const char *name, const char *local_path,
                      void (*progress)(void *, uint64_t), void *user, char *error, size_t error_size) override;
    bool can_verify() const override { return _stat_path[0] != '\0'; }
    void set_bandwidth(unsigned kib_s) override
    {
        _bandwidth = kib_s;
        if (_api) ca_https_set_bandwidth(_api, kib_s);
    }

private:
    bool stopped() const { return _stop && _stop->load(); }
    bool pause_ms(unsigned ms);
    int call(const char *method, const char *path, const char *headers, const void *body, size_t length,
             ca_https_response &response, char *error, size_t error_size, bool replay_safe = true);
    /* What the server said, for a message: its "detail" if it gave one. */
    void server_detail(char *out, size_t size) const
    {
        out[0] = '\0';
        json_string(_body, "detail", out, size);
        /* A proxy can echo the request back; the token must not reach a log or the status page. */
        const size_t token_length = strlen(_token);
        for (char *at = out; token_length && (at = strstr(at, _token)) != NULL; at += token_length) memset(at, '*', token_length);
    }
    bool join_path(char *out, size_t size, const char *tail) const
    {
        return snprintf(out, size, "%s%s", _prefix, tail) < (int)size;
    }
    int already_there(const char *folder, const char *name, const char *sha256, uint64_t size, char *error, size_t error_size,
                      double *remote_size = NULL);
    /* The lookup after the last byte: UPLOADED if the server holds the file, else STOPPED or FAILED with `unconfirmed`. */
    ca_put_result confirm(const char *folder, const char *name, const char *sha256, uint64_t size, const char *unconfirmed,
                          char *error, size_t error_size)
    {
        const int there = already_there(folder, name, sha256, size, error, error_size);
        if (there == 1) return CA_PUT_UPLOADED;
        if (there == CA_HTTPS_ERR_STOPPED) return CA_PUT_STOPPED;
        if (there == 0) set_error(error, error_size, "%s", unconfirmed);
        return CA_PUT_FAILED;
    }
    ca_put_result create(const char *folder, const char *name, uint64_t size, const char *sha256, char *session_path,
                         size_t session_size, ca_https_response &response, char *error, size_t error_size);
    ca_put_result send_file(const char *folder, const char *name, const char *sha256, int fd, uint64_t size,
                            void (*progress)(void *, uint64_t), void *user, char *error, size_t error_size);

    char _ca_file[256] = "", _root_folder[256] = "", _server_name[128] = "", _host[128] = "", _prefix[128] = "";
    const char *_ca_pem = NULL;
    char _token[256] = "", _tus_path[96] = "/api/v1/uploads", _stat_path[96] = "/api/v1/files";
    unsigned _port = 443, _bandwidth = 0;
    const std::atomic<bool> *_stop = NULL;
    ca_https *_api = NULL;
    char _body[BODY_BYTES] = "";
};

/* A lookup must be one complete object with its own size and checksum. */
static bool parse_lookup(const ca_https_response &r, char *sha256, size_t sha_size, double &size)
{
    if (r.truncated) return false;
    gcu_json j = {r.body, r.body + r.body_length};
    if (!gcu_json_take(&j, '{')) return false;
    std::set<std::string> keys;
    do {
        char key[BODY_BYTES];
        if (!gcu_json_string(&j, key, sizeof(key)) || !keys.insert(key).second || !gcu_json_take(&j, ':'))
            return false;
        if (!strcmp(key, "sha256")) {
            if (!gcu_json_string(&j, sha256, sha_size)) return false;
        } else if (!strcmp(key, "size")) {
            gcu_json_space(&j);
            const char *start = j.p;
            if (!gcu_json_value(&j, 0)) return false;
            char *end;
            size = strtod(start, &end);
            if (end == start || end != j.p || !isfinite(size) || size < 0) return false;
        } else if (!gcu_json_value(&j, 0)) {
            return false;
        }
        if (gcu_json_take(&j, '}')) {
            gcu_json_space(&j);
            return j.p == j.end && keys.count("sha256") && keys.count("size");
        }
    } while (gcu_json_take(&j, ','));
    return false;
}

/* An Upload-Offset: digits only (a space or tab after them is allowed), no sign, and it fits in 64 bits. */
static bool parse_offset(const char *text, uint64_t *out)
{
    if (!*text) return false;
    uint64_t value = 0;
    for (; *text >= '0' && *text <= '9'; text++) {
        const unsigned digit = (unsigned)(*text - '0');
        if (value > (UINT64_MAX - digit) / 10) return false;
        value = value * 10 + digit;
    }
    while (*text == ' ' || *text == '\t') text++;
    if (*text) return false;
    *out = value;
    return true;
}

/* A request path from the credentials file: it goes into the request line, so no space or control character. */
static bool path_ok(const char *path, bool may_be_empty)
{
    if (!*path) return may_be_empty;
    if (*path != '/') return false;
    for (const char *p = path; *p; p++)
        if ((unsigned char)*p <= 0x20 || (unsigned char)*p >= 0x7f || *p == '?' || *p == '#') return false;
    return true;
}

/* https://host[:port][/prefix] */
static bool parse_url(const char *url, char *host, size_t host_size, unsigned *port, char *prefix, size_t prefix_size)
{
    if (strncasecmp(url, "https://", 8) != 0) return false;
    const char *p = url + 8;
    const size_t host_length = strcspn(p, ":/");
    if (host_length == 0 || host_length >= host_size) return false;
    memcpy(host, p, host_length);
    host[host_length] = '\0';
    for (size_t n = host_length; n > 1 && host[n - 1] == '.'; n--) host[n - 1] = '\0'; /* "example.org." is "example.org" */
    p += host_length;
    if (*p == ':') {
        char *end;
        const unsigned long value = strtoul(p + 1, &end, 10);
        if (end == p + 1 || value == 0 || value > 65535) return false;
        *port = (unsigned)value;
        p = end;
    }
    size_t prefix_length = strlen(p);
    while (prefix_length && p[prefix_length - 1] == '/') prefix_length--;
    if (prefix_length >= prefix_size || (prefix_length && *p != '/')) return false;
    memcpy(prefix, p, prefix_length);
    prefix[prefix_length] = '\0';
    return true;
}

bool APC_TusBackend::init(const ca_upload_target *t, char *error, size_t error_size)
{
    if (!t->credentials_path || !t->credentials_section || !(t->ca_file || t->ca_pem) || !t->root_folder || !t->root_folder[0] ||
        (t->ca_file && strlen(t->ca_file) >= sizeof(_ca_file)) || strlen(t->root_folder) >= sizeof(_root_folder)) {
        set_error(error, error_size, "bad upload settings");
        return false;
    }
    snprintf(_ca_file, sizeof(_ca_file), "%s", t->ca_file ? t->ca_file : "");
    _ca_pem = t->ca_pem;
    snprintf(_root_folder, sizeof(_root_folder), "%s", t->root_folder);
    _stop = t->stop;
    _bandwidth = t->bandwidth_kib_s;

    /* The address and the token come from one read of the file: the web page can replace it between two reads, and
     * a token must never be sent to an address it was not saved with. */
    char url[256] = "";
    const char *keys[4] = {"url", "token", "tus_path", "stat_path"};
    char *outs[4] = {url, _token, _tus_path, _stat_path};
    const size_t sizes[4] = {sizeof(url), sizeof(_token), sizeof(_tus_path), sizeof(_stat_path)};
    int found[4];
    bool missing;
    if (!config_values(t->credentials_path, t->credentials_section, 4, keys, outs, sizes, found, &missing) && !missing) {
        secure_zero(_token, sizeof(_token));
        set_error(error, error_size, "Upload settings unreadable");
        return false;
    }
    if (found[0] != 1 || found[1] != 1 || !url[0] || !_token[0]) {
        secure_zero(_token, sizeof(_token));
        set_error(error, error_size, "No file server address and token saved");
        return false;
    }
    if (found[2] < 0 || found[3] < 0) {
        secure_zero(_token, sizeof(_token));
        set_error(error, error_size, "tus_path or stat_path is too long");
        return false;
    }
    if (!parse_url(url, _host, sizeof(_host), &_port, _prefix, sizeof(_prefix))) {
        secure_zero(_token, sizeof(_token));
        set_error(error, error_size, "The file server address must look like https://files.example.org");
        return false;
    }
    if (!path_ok(_prefix, true) || !path_ok(_tus_path, false) || !path_ok(_stat_path, true)) {
        set_error(error, error_size, "tus_path and stat_path must start with / and have no spaces");
        return false;
    }
    size_t stat_length = strlen(_stat_path);
    while (stat_length > 1 && _stat_path[stat_length - 1] == '/') _stat_path[--stat_length] = '\0';
    _server_name[0] = '\0';
    if (t->server_name && t->server_name[0]) snprintf(_server_name, sizeof(_server_name), "%s", t->server_name);
    if (t->api_host && t->api_host[0]) snprintf(_host, sizeof(_host), "%s", t->api_host); /* tests */
    if (t->api_port) _port = t->api_port;
    return true;
}

bool APC_TusBackend::pause_ms(unsigned ms)
{
    for (unsigned waited = 0; waited < ms; waited += 50) {
        if (stopped()) return false;
        usleep(50000);
    }
    return !stopped();
}

/* One request, with the token. Returns 0 with the response (any status that is not worth retrying here: 401, 403 and
 * the rest are for the caller), or a negative ca_https_error. A 429, a 5xx and a lost connection are retried after a pause. */
int APC_TusBackend::call(const char *method, const char *path, const char *headers, const void *body, size_t length,
                         ca_https_response &response, char *error, size_t error_size, bool replay_safe)
{
    int last = CA_HTTPS_ERR_IO;
    for (int attempt = 0; attempt < ATTEMPTS; attempt++) {
        if (stopped()) return CA_HTTPS_ERR_STOPPED;
        if (attempt && !pause_ms(1000U << (attempt - 1))) return CA_HTTPS_ERR_STOPPED;
        if (!_api) {
            ca_https_options options = {};
            options.ca_file = _ca_file;
            options.ca_pem = _ca_pem;
            options.server_name = _server_name[0] ? _server_name : NULL;
            options.bandwidth_kib_s = _bandwidth;
            options.stop = _stop;
            options.timeout_ms = 60000;
            _api = ca_https_connect(_host, _port, &options, error, error_size);
            if (!_api) {
                if (stopped()) return CA_HTTPS_ERR_STOPPED;
                last = CA_HTTPS_ERR_CONNECT;
                continue;
            }
        }
        char head[3200];
        if (snprintf(head, sizeof(head), "Authorization: Bearer %s\r\n" TUS_HEADERS "%s", _token, headers ? headers : "") >=
            (int)sizeof(head)) {
            set_error(error, error_size, "request header too long");
            return CA_HTTPS_ERR_ARGS;
        }
        ca_https_req q = {};
        q.method = method;
        q.path = path;
        q.headers = head;
        q.body = body;
        q.length = length;
        q.fd = -1;
        q.no_replay = !replay_safe;
        response = ca_https_response {};
        response.body = _body;
        response.body_capacity = sizeof(_body);
        const int rc = ca_https_request(_api, &q, &response, error, error_size);
        secure_zero(head, sizeof(head));
        if (rc == CA_HTTPS_ERR_STOPPED) return rc;
        if (rc != CA_HTTPS_OK) {
            ca_https_close(_api);
            _api = NULL;
            last = rc;
            /* A creation whose answer was lost may have made an upload: repeating it would make a second one. */
            if (!replay_safe) return rc;
            continue;
        }
        /* Some servers do not implement OPTIONS; an HTTP answer still establishes connectivity. */
        if (response.status == 429 || (response.status >= 500 &&
            !(response.status == 501 && !strcmp(method, "OPTIONS")))) {
            set_error(error, error_size, "The file server returned HTTP %d", response.status);
            last = CA_HTTPS_ERR_IO;
            if (!replay_safe && response.status >= 500) return last; /* it may have made the upload before failing */
            const unsigned wait = (unsigned)atoi(response.retry_after);
            if (wait && wait <= 30 && !pause_ms(wait * 1000U)) return CA_HTTPS_ERR_STOPPED;
            continue;
        }
        return 0;
    }
    return last;
}

/* Does the server already hold this content under this name? 1 yes, 0 no, negative: could not tell (error set). */
int APC_TusBackend::already_there(const char *folder, const char *name, const char *sha256, uint64_t size,
                                  char *error, size_t error_size, double *remote_size)
{
    if (remote_size) *remote_size = -1; /* what the server holds under this name, if it said */
    if (!_stat_path[0]) return 0;
    char path[1400];
    size_t used = (size_t)snprintf(path, sizeof(path), "%s%s", _prefix, !strcmp(_stat_path, "/") ? "" : _stat_path);
    const char *parts[2] = {folder, name};
    for (int i = 0; i < 2; i++) {
        for (const char *p = parts[i]; *p;) {  /* the folder's "/" separates segments; the name is one */
            const size_t length = i == 0 ? strcspn(p, "/") : strlen(p);
            char piece[300];
            if (length >= sizeof(piece)) { set_error(error, error_size, "name too long: %.40s", p); return CA_HTTPS_ERR_ARGS; }
            memcpy(piece, p, length);
            piece[length] = '\0';
            if (length) {
                if (used + 2 > sizeof(path)) { set_error(error, error_size, "name too long: %.40s", name); return CA_HTTPS_ERR_ARGS; }
                path[used++] = '/';
                if (!url_encode(path, sizeof(path), &used, piece)) { set_error(error, error_size, "name too long: %.40s", name); return CA_HTTPS_ERR_ARGS; }
            }
            p += length;
            if (*p == '/') p++;
        }
    }
    /* ?sha256=: a server that keeps both versions of a name under another name still finds this content */
    if (used + 80 >= sizeof(path)) { set_error(error, error_size, "name too long: %.40s", name); return CA_HTTPS_ERR_ARGS; }
    snprintf(path + used, sizeof(path) - used, "?sha256=%s", sha256);
    ca_https_response r;
    const int rc = call("GET", path, NULL, NULL, 0, r, error, error_size);
    if (rc != 0) return rc;
    if (r.status == 404) return 0;
    if (r.status == 401 || r.status == 403) {
        char detail[100];
        server_detail(detail, sizeof(detail));
        set_error(error, error_size, "The file server refused the token or the folder (HTTP %d%s%s)", r.status,
                  detail[0] ? ": " : "", detail);
        return CA_HTTPS_ERR_PROTOCOL;
    }
    if (r.status != 200) {
        char detail[100];
        server_detail(detail, sizeof(detail));
        set_error(error, error_size, "The file server refused the lookup (HTTP %d%s%s)", r.status, detail[0] ? ": " : "", detail);
        return CA_HTTPS_ERR_PROTOCOL;
    }
    char remote_sha[80] = "";
    double remote_size_value = -1;
    if (!parse_lookup(r, remote_sha, sizeof(remote_sha), remote_size_value)) {
        /* A 200 that does not say what it holds is not "not there": the file would be sent again on every scan. */
        set_error(error, error_size, "The file server's answer to the lookup was not understood (a server with no file lookup needs stat_path blank)");
        return CA_HTTPS_ERR_PROTOCOL;
    }
    if (remote_size) *remote_size = remote_size_value;
    return !strcasecmp(remote_sha, sha256) && remote_size_value == (double)size ? 1 : 0;
}

/* POST: creates the upload. On success the session's path is in `session_path` and CA_PUT_UPLOADED is returned (an empty
 * file is stored by the creation itself). */
ca_put_result APC_TusBackend::create(const char *folder, const char *name, uint64_t size, const char *sha256,
                                     char *session_path, size_t session_size, ca_https_response &response,
                                     char *error, size_t error_size)
{
    if (strlen(name) > NAME_MAX_BYTES) {
        set_error(error, error_size, "name too long: %.40s", name);
        return CA_PUT_REJECTED;
    }
    char headers[2000];
    size_t used = (size_t)snprintf(headers, sizeof(headers), "Upload-Length: %llu\r\nUpload-Metadata: folder ", (unsigned long long)size);
    bool ok = base64_encode(headers, sizeof(headers), &used, folder, strlen(folder));
    ok = ok && used + 16 < sizeof(headers) && (used += (size_t)snprintf(headers + used, sizeof(headers) - used, ",filename "), true) &&
         base64_encode(headers, sizeof(headers), &used, name, strlen(name));
    ok = ok && used + 16 < sizeof(headers) && (used += (size_t)snprintf(headers + used, sizeof(headers) - used, ",sha256 "), true) &&
         base64_encode(headers, sizeof(headers), &used, sha256, strlen(sha256));
    if (!ok || used + 3 > sizeof(headers)) {
        set_error(error, error_size, "name too long: %.40s", name);
        return CA_PUT_REJECTED;
    }
    memcpy(headers + used, "\r\n", 3);
    char path[256];
    if (!join_path(path, sizeof(path), _tus_path)) {
        set_error(error, error_size, "bad upload settings");
        return CA_PUT_REJECTED;
    }
    /* The creation is not repeated on a lost connection, so it starts on a new one, not one the server may have closed. */
    if (_api) { ca_https_close(_api); _api = NULL; }
    const int rc = call("POST", path, headers, NULL, 0, response, error, error_size, false);
    if (rc == CA_HTTPS_ERR_STOPPED) return CA_PUT_STOPPED;
    if (rc != 0) return CA_PUT_FAILED;
    if (response.status != 201) {
        char detail[100];
        server_detail(detail, sizeof(detail));
        if (response.status == 401 || response.status == 403) {
            set_error(error, error_size, "The file server refused the token or the folder (HTTP %d%s%s)", response.status,
                      detail[0] ? ": " : "", detail);
            return CA_PUT_FAILED; /* settings to fix; not this file's fault */
        }
        set_error(error, error_size, "The file server refused the upload (HTTP %d%s%s)", response.status, detail[0] ? ": " : "", detail);
        /* 400, 413 and 415: this file cannot be accepted. 412: not a tus server. Anything else may pass. */
        return response.status == 400 || response.status == 413 || response.status == 415 ? CA_PUT_REJECTED : CA_PUT_FAILED;
    }
    if (size == 0) return CA_PUT_UPLOADED;
    /* The address is absolute (https://host/path) or a path. An absolute one must name this server: the token goes to
     * whatever it says. Only its path is used. */
    const char *location = response.location;
    const char *scheme = strstr(location, "://");
    if (scheme && scheme > location && (size_t)(scheme - location) <= strcspn(location, "/?#")) {
        const char *authority = scheme + 3;
        size_t host_length = strcspn(authority, ":/?#");
        const char *expected = _server_name[0] ? _server_name : _host;
        unsigned long port = 443;
        const char *after = authority + host_length;
        while (host_length > 1 && authority[host_length - 1] == '.') host_length--;
        size_t expected_length = strlen(expected);
        while (expected_length > 1 && expected[expected_length - 1] == '.') expected_length--;
        if (*after == ':') {
            char *end;
            port = strtoul(after + 1, &end, 10);
            after = end;
        }
        if (scheme - location != 5 || strncasecmp(location, "https", 5) != 0 || host_length != expected_length ||
            strncasecmp(authority, expected, host_length) != 0 || port != _port || (*after != '/' && *after != '\0')) {
            set_error(error, error_size, "The file server gave an upload address on another server");
            return CA_PUT_FAILED;
        }
        location = *after == '/' ? after : "";
    }
    if (!location || !*location || strlen(location) >= session_size || strpbrk(location, " \t\r\n")) {
        set_error(error, error_size, "The file server gave an unusable upload address");
        return CA_PUT_FAILED;
    }
    if (location[0] == '/' && location[1] == '/') { /* "//host/path" names a host: not a path on this server */
        set_error(error, error_size, "The file server gave an unusable upload address");
        return CA_PUT_FAILED;
    }
    if (location[0] != '/') {
        /* A relative address is resolved against the creation URL (RFC 3986 5.2): "?x" keeps its path, anything else
         * replaces its last segment, and "." and ".." segments are then removed. */
        char merged[512];
        const char *slash = strrchr(path, '/');
        const size_t base = location[0] == '?' ? strlen(path) : (slash ? (size_t)(slash - path) + 1 : 0);
        if (base + strlen(location) >= sizeof(merged)) {
            set_error(error, error_size, "The file server gave an unusable upload address");
            return CA_PUT_FAILED;
        }
        memcpy(merged, path, base);
        memcpy(merged + base, location, strlen(location) + 1);
        char *query = strchr(merged, '?');
        const size_t query_at = query ? (size_t)(query - merged) : strlen(merged);
        char tail[512];
        snprintf(tail, sizeof(tail), "%s", merged + query_at);
        merged[query_at] = '\0';
        char out[512];
        size_t used = 0;
        for (const char *seg = merged; *seg;) {
            const size_t length = strcspn(seg + 1, "/") + 1; /* "/name" */
            if (length == 2 && seg[1] == '.') {
                seg += length;
                if (!*seg) out[used++] = '/';
                continue;
            }
            if (length == 3 && seg[1] == '.' && seg[2] == '.') {
                while (used > 0 && out[used - 1] != '/') used--;
                if (used > 0) used--;
                seg += length;
                if (!*seg) out[used++] = '/';
                continue;
            }
            memcpy(out + used, seg, length);
            used += length;
            seg += length;
        }
        out[used] = '\0';
        if (!used || used + strlen(tail) >= session_size) {
            set_error(error, error_size, "The file server gave an unusable upload address");
            return CA_PUT_FAILED;
        }
        memcpy(session_path, out, used); /* both fit: checked above */
        memcpy(session_path + used, tail, strlen(tail) + 1);
    } else {
        snprintf(session_path, session_size, "%s", location);
    }
    return CA_PUT_UPLOADED;
}

ca_put_result APC_TusBackend::send_file(const char *folder, const char *name, const char *sha256, int fd, uint64_t size,
                                        void (*progress)(void *, uint64_t), void *user, char *error, size_t error_size)
{
    for (int session_try = 0; session_try < 2; session_try++) {
        ca_https_response r;
        char session_path[512];
        ca_put_result created = create(folder, name, size, sha256, session_path, sizeof(session_path), r, error, error_size);
        if (created != CA_PUT_UPLOADED) return created;

        uint64_t offset = 0;
        int failures = 0;
        bool synced = true, restart = false;
        uint64_t attempted = 0; /* the end of the furthest chunk sent in this session */
        uint64_t furthest = 0;  /* the most the server has confirmed: only going past it counts as progress */
        while (!restart) {
            if (!synced) {
                /* Ask where the upload stands: after a lost answer, a refused offset or a pause. */
                const int rc = call("HEAD", session_path, NULL, NULL, 0, r, error, error_size);
                if (rc == CA_HTTPS_ERR_STOPPED) return CA_PUT_STOPPED;
                if (rc != 0) return CA_PUT_FAILED;
                if (r.status == 404 || r.status == 410) {
                    /* Gone: the server finished it (we missed the answer), expired it or dropped it after a bad digest. */
                    const int there = already_there(folder, name, sha256, size, error, error_size);
                    if (there == 1) return CA_PUT_UPLOADED;
                    if (there < 0) return there == CA_HTTPS_ERR_STOPPED ? CA_PUT_STOPPED : CA_PUT_FAILED; /* unknown: not a second copy */
                    set_error(error, error_size, "upload session expired");
                    restart = true;
                    break;
                }
                if (r.status == 401 || r.status == 403) {
                    set_error(error, error_size, "The file server refused the token (HTTP %d)", r.status);
                    return CA_PUT_FAILED;
                }
                if (r.status != 200 && r.status != 204) {
                    set_error(error, error_size, "The file server returned HTTP %d", r.status);
                    if (++failures >= ATTEMPTS) return CA_PUT_FAILED;
                    if (!pause_ms(1000U << (failures - 1))) return CA_PUT_STOPPED;
                    continue;
                }
                uint64_t reported = 0;
                /* The server cannot have more than the bytes this client has sent so far. */
                if (!parse_offset(r.upload_offset, &reported) || reported > size || reported > attempted) {
                    set_error(error, error_size, "The file server gave an unusable upload offset");
                    return CA_PUT_FAILED;
                }
                if (reported > furthest) { furthest = reported; failures = 0; }
                offset = reported;
                synced = true;
            }
            if (offset >= size) {
                /* Every byte is there but we never saw the server's final answer. A server with no lookup is a plain
                 * tus server, for which an offset at the length is a finished upload. */
                if (!_stat_path[0]) return CA_PUT_UPLOADED;
                return confirm(folder, name, sha256, size, "the upload finished but the file server's answer was lost", error, error_size);
            }
            const uint64_t count = size - offset < CHUNK_BYTES ? size - offset : CHUNK_BYTES;
            if (offset + count > attempted) attempted = offset + count;
            char headers[160];
            snprintf(headers, sizeof(headers), "Upload-Offset: %llu\r\nContent-Type: application/offset+octet-stream\r\n",
                     (unsigned long long)offset);
            struct Progress { void (*fn)(void *, uint64_t); void *user; uint64_t base; } p = {progress, user, offset};
            ca_https_req q = {};
            q.method = "PATCH";
            q.path = session_path;
            q.fd = fd;
            q.offset = (off_t)offset;
            q.length = count;
            if (progress) {
                q.progress = [](void *context, uint64_t sent) {
                    Progress *s = (Progress *)context;
                    s->fn(s->user, s->base + sent);
                };
                q.progress_user = &p;
            }
            /* The chunk is sent straight from the file, so this one request is made here, not through call(), which
             * retries without knowing what the server has already applied. */
            if (!_api) {
                ca_https_options options = {};
                options.ca_file = _ca_file;
                options.ca_pem = _ca_pem;
                options.server_name = _server_name[0] ? _server_name : NULL;
                options.bandwidth_kib_s = _bandwidth;
                options.stop = _stop;
                options.timeout_ms = 60000;
                _api = ca_https_connect(_host, _port, &options, error, error_size);
            }
            char head[512];
            snprintf(head, sizeof(head), "Authorization: Bearer %s\r\n" TUS_HEADERS "%s", _token, headers);
            q.headers = head;
            ca_https_response chunk = {};
            chunk.body = _body;
            chunk.body_capacity = sizeof(_body);
            const int rc = _api ? ca_https_request(_api, &q, &chunk, error, error_size) : CA_HTTPS_ERR_CONNECT;
            secure_zero(head, sizeof(head));
            if (rc == CA_HTTPS_ERR_STOPPED) return CA_PUT_STOPPED;
            if (rc == CA_HTTPS_ERR_FILE) return CA_PUT_FAILED;
            if (rc == CA_HTTPS_OK && chunk.status == 204) {
                /* The answer must be a number that is no less than where this chunk started and no more than where it
                 * ends: a file ID or any other header does not say the file is complete, the offset does. */
                uint64_t next = 0;
                if (parse_offset(chunk.upload_offset, &next) && next > offset && next <= offset + count) {
                    if (next == size) {
                        /* The last byte is in, but only a lookup shows the server stored the right contents: a
                         * server that ignores the checksum would answer the same. Without a lookup path it is a plain
                         * tus server and the offset is all there is. */
                        if (!_stat_path[0]) return CA_PUT_UPLOADED;
                        return confirm(folder, name, sha256, size, "the file server did not confirm the uploaded file's checksum (a server with no file lookup needs stat_path blank)", error, error_size);
                    }
                    offset = next;
                    if (next > furthest) { furthest = next; failures = 0; }
                    continue;
                }
                set_error(error, error_size, "The file server did not accept the data");
            } else if (rc == CA_HTTPS_OK && (chunk.status == 401 || chunk.status == 403)) {
                set_error(error, error_size, "The file server refused the token (HTTP %d)", chunk.status);
                return CA_PUT_FAILED;
            } else if (rc == CA_HTTPS_OK && (chunk.status == 404 || chunk.status == 410)) {
                set_error(error, error_size, "upload session expired");
                restart = true;
                break;
            } else if (rc == CA_HTTPS_OK && (chunk.status == 400 || chunk.status == 413 || chunk.status == 415)) {
                char detail[100];
                server_detail(detail, sizeof(detail));
                set_error(error, error_size, "The file server refused the data (HTTP %d%s%s)", chunk.status, detail[0] ? ": " : "", detail);
                return CA_PUT_REJECTED;
            } else if (rc != CA_HTTPS_OK) {
                ca_https_close(_api);
                _api = NULL;
            } else {
                /* 409 (the offset was not the server's), 423 (a write in progress), 422 and 460 (a bad digest), 429, 5xx */
                set_error(error, error_size, "The file server returned HTTP %d", chunk.status);
                const unsigned wait = chunk.status == 429 ? (unsigned)atoi(chunk.retry_after) : 0;
                if (wait && wait <= 30 && !pause_ms(wait * 1000U)) return CA_PUT_STOPPED;
            }
            synced = false; /* ask the server how much it has, then go on from there */
            if (++failures >= ATTEMPTS) return CA_PUT_FAILED;
            if (!pause_ms(1000U << (failures - 1))) return CA_PUT_STOPPED;
        }
    }
    return CA_PUT_FAILED;
}

ca_put_result APC_TusBackend::put(const char *remote_dir, const char *name, const char *local_path,
                                  void (*progress)(void *, uint64_t), void *user, char *error, size_t error_size)
{
    if (error && error_size) error[0] = '\0';
    if (stopped()) return CA_PUT_STOPPED;
    char folder[512];
    if (snprintf(folder, sizeof(folder), "%s%s%s", _root_folder, remote_dir && remote_dir[0] ? "/" : "", remote_dir ? remote_dir : "") >=
        (int)sizeof(folder)) {
        set_error(error, error_size, "folder path too long");
        return CA_PUT_REJECTED;
    }
    const int fd = open(local_path, O_RDONLY | O_CLOEXEC | O_NONBLOCK); /* a FIFO must not block the open */
    struct stat info;
    if (fd < 0 || fstat(fd, &info) != 0 || !S_ISREG(info.st_mode)) {
        if (fd >= 0) close(fd);
        set_error(error, error_size, "cannot read %.60s", name);
        return CA_PUT_REJECTED;
    }
    /* Check connectivity before reading a potentially large recording. OPTIONS is safe even without a file lookup. */
    char path[256];
    ca_https_response probe;
    if (!join_path(path, sizeof(path), _tus_path)) {
        close(fd);
        set_error(error, error_size, "bad upload settings");
        return CA_PUT_REJECTED;
    }
    const int rc = call("OPTIONS", path, NULL, NULL, 0, probe, error, error_size);
    if (rc != 0) {
        close(fd);
        return rc == CA_HTTPS_ERR_STOPPED ? CA_PUT_STOPPED : CA_PUT_FAILED;
    }
    char sha256[65];
    uint64_t hashed = 0;
    bool hash_stopped = false;
    if (!file_sha256(fd, sha256, &hashed, _stop, &hash_stopped)) {
        close(fd);
        if (hash_stopped) return CA_PUT_STOPPED;
        set_error(error, error_size, "cannot read %.60s", name);
        return CA_PUT_REJECTED;
    }
    const uint64_t size = hashed; /* what was hashed is what is sent: a file still growing fails the server's check */

    double remote_size = -1;
    const int there = already_there(folder, name, sha256, size, error, error_size, &remote_size);
    if (there == CA_HTTPS_ERR_STOPPED) { close(fd); return CA_PUT_STOPPED; }
    if (there == CA_HTTPS_ERR_ARGS) { close(fd); return CA_PUT_REJECTED; }
    if (there < 0) { close(fd); return CA_PUT_FAILED; }
    if (there == 1) { close(fd); return CA_PUT_SKIPPED; }
    if (size == 0 && remote_size > 0) { close(fd); return CA_PUT_LEFT; } /* an empty file must not replace one with content */

    ca_put_result result;
    if (size == 0) {
        ca_https_response r;
        char unused[8];
        result = create(folder, name, 0, sha256, unused, sizeof(unused), r, error, error_size);
        if (result == CA_PUT_UPLOADED && _stat_path[0])
            result = confirm(folder, name, sha256, 0, "the file server did not confirm the uploaded file's checksum (a server with no file lookup needs stat_path blank)", error, error_size);
    } else {
        result = send_file(folder, name, sha256, fd, size, progress, user, error, error_size);
    }
    close(fd);
    return result;
}

} // namespace

APC_UploadBackend *ca_tus_backend_create(const ca_upload_target *target, char *error, size_t error_size)
{
    APC_TusBackend *backend = new (std::nothrow) APC_TusBackend();
    if (!backend) {
        set_error(error, error_size, "out of memory");
        return NULL;
    }
    if (!backend->init(target, error, error_size)) {
        delete backend;
        return NULL;
    }
    return backend;
}
