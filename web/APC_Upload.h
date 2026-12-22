#pragma once
// Cloud upload on the Parameters page, included by mt11-web.cpp where the file,
// form and translation helpers it uses are already defined.
#include "APC_StringBuffer.h"

#if APCAM_HAVE_UPLOAD
/* Cloud upload: the camera app sends the files to the cloud service. This page shows
 * its status and signs in to Google Drive and Dropbox (APC_CloudSignIn.h). The credentials
 * are kept in a file in rclone's format, which only the camera software can read. */
#define UPLOAD_REMOTE_NAME APCAM_UPLOAD_REMOTE_NAME

/* explicit_bzero is not in every C library the cameras use (uClibc lacks it); volatile stores are not
 * optimised away, which a plain memset can be. */
static void upload_zero(void *memory, size_t length)
{
    volatile unsigned char *p = static_cast<volatile unsigned char *>(memory);
    while (length--) *p++ = 0;
}

static const char *upload_rclone_config_path(void)
{
    const char *path = getenv("CAMERA_APP_RCLONE_CONFIG");
    return path != NULL && *path ? path : APCAM_RCLONE_CONFIG;
}

/* Whether a resolved path is the credentials file or one beside it (its lock, a sign-in in progress, a temporary copy).
 * The file pages must not serve these: they hold the cloud services' tokens. */
static bool upload_is_credentials_file(const char *resolved)
{
    char config[PATH_MAX], directory[PATH_MAX], real_directory[PATH_MAX], prefix[2 * PATH_MAX + 2];
    snprintf(config, sizeof(config), "%s", upload_rclone_config_path());
    const char *slash = strrchr(config, '/');
    if (slash == NULL) snprintf(directory, sizeof(directory), ".");  /* a bare file name is in the working directory */
    else snprintf(directory, sizeof(directory), "%.*s", slash == config ? 1 : (int)(slash - config), config);
    if (realpath(directory, real_directory) == NULL) return false;
    snprintf(prefix, sizeof(prefix), "%s%s%s", real_directory, strcmp(real_directory, "/") == 0 ? "" : "/", (slash == NULL ? config : slash + 1));
    return strncmp(resolved, prefix, strlen(prefix)) == 0;
}

static bool upload_status_value(const char *text, const char *key, char *out, size_t size)
{
    const size_t key_length = strlen(key);
    for (const char *line = text; line != NULL && *line; line = strchr(line, '\n') ? strchr(line, '\n') + 1 : NULL) {
        if (strncmp(line, key, key_length) == 0 && line[key_length] == '=') {
            size_t length = strcspn(line + key_length + 1, "\n");
            if (length >= size) length = size - 1;
            memcpy(out, line + key_length + 1, length);
            out[length] = '\0';
            return true;
        }
    }
    out[0] = '\0';
    return false;
}

static bool camera_app_running(void)
{
    size_t size;
    char *ready = read_file(CAMERA_READY_PATH, 512, &size);
    const char *pid_line = ready != NULL ? strstr(ready, "\npid=") : NULL;
    long pid = 0;
    const bool running = pid_line != NULL && sscanf(pid_line, "\npid=%ld", &pid) == 1 &&
                         pid > 1 && kill((pid_t)pid, 0) == 0;
    free(ready);
    return running;
}

/* Asks the camera app to start the next upload scan at once, by creating the
 * file it watches for. Only the camera software and this server can write there. */
static bool upload_request_now(char *error, size_t error_size)
{
    char path[sizeof(CAMERA_READY_PATH) + 16];
    snprintf(path, sizeof(path), "%s.upload-now", CAMERA_READY_PATH);
    if (!camera_app_running()) {
        snprintf(error, error_size, "%s", T(S_UPLOAD_NO_STATUS));
        return false;
    }
    int fd = open(path, O_WRONLY | O_CREAT | O_CLOEXEC, 0600);
    if (fd < 0) {
        snprintf(error, error_size, T(S_UPLOAD_NOW_FAILED), strerror(errno));
        return false;
    }
    close(fd);
    return true;
}

/* Why uploads are waiting, if the uploader says (the clock is not set, say), else false. */
static bool upload_waiting_reason(char *reason, size_t reason_size)
{
    char path[sizeof(CAMERA_READY_PATH) + 8], state[16];
    size_t size;
    snprintf(path, sizeof(path), "%s.upload", CAMERA_READY_PATH);
    char *text = camera_app_running() ? read_file(path, 2048, &size) : NULL;
    bool waiting = text != NULL && upload_status_value(text, "state", state, sizeof(state)) && !strcmp(state, "waiting") &&
                   upload_status_value(text, "reason", reason, reason_size) && reason[0];
    free(text);
    return waiting;
}

/* The status paragraph, also fetched on its own by the page every few seconds.
 * state is set to the uploader's state, or "none" when there is no status. */
static void append_upload_status_text(APC_StringBuffer *page, char state[16])
{
    char path[sizeof(CAMERA_READY_PATH) + 8], reason[128], success[24], error[192];
    char done[16], total[16], bytes_done[24], bytes_total[24], service[16];
    size_t size;
    snprintf(path, sizeof(path), "%s.upload", CAMERA_READY_PATH);
    char *text = camera_app_running() ? read_file(path, 2048, &size) : NULL;
    if (text == NULL || !upload_status_value(text, "state", state, 16)) {
        snprintf(state, 16, "none");
        page->append("<p class=help id=upload-status>");
        page->append_html(T(S_UPLOAD_NO_STATUS));
        page->append("</p>");
        free(text);
        return;
    }
    upload_status_value(text, "service", service, sizeof(service));
    upload_status_value(text, "reason", reason, sizeof(reason));
    upload_status_value(text, "last_success", success, sizeof(success));
    upload_status_value(text, "last_error", error, sizeof(error));
    upload_status_value(text, "files_done", done, sizeof(done));
    upload_status_value(text, "files_total", total, sizeof(total));
    upload_status_value(text, "bytes_done", bytes_done, sizeof(bytes_done));
    upload_status_value(text, "bytes_total", bytes_total, sizeof(bytes_total));
    const struct { const char *name; enum string_id label; } states[] = {
        {"disabled", S_UPLOAD_STATE_DISABLED}, {"waiting", S_UPLOAD_STATE_WAITING},
        {"running", S_UPLOAD_STATE_RUNNING}, {"stopping", S_UPLOAD_STATE_STOPPING},
        {"backoff", S_UPLOAD_STATE_BACKOFF},
    };
    page->append("<p class=notice id=upload-status>");
    /* The service the camera is really using, which is what the saved settings say, not what the
     * dropdown shows right now. */
    if (service[0]) {
        const char *name = T(!strcmp(service, APCAM_UPLOAD_TUS_NAME) ? S_UPLOAD_SERVICE_TUS
                             : !strcmp(service, "dropbox") ? S_UPLOAD_SERVICE_DROPBOX : S_UPLOAD_SERVICE_GDRIVE);
        char line[96];
        snprintf(line, sizeof(line), T(S_UPLOAD_ACTIVE_SERVICE), name);
        page->append_html(line);
        page->append("<br>");
    }
    if (!strcmp(state, "running")) {
        /* "Uploading 4 of 10": the file being sent is the one after those done. */
        unsigned long finished = strtoul(done, NULL, 10), all = strtoul(total, NULL, 10);
        unsigned long long sent = strtoull(bytes_done, NULL, 10), bytes = strtoull(bytes_total, NULL, 10);
        if (all > 0 && bytes > 0) {
            const unsigned percent = sent >= bytes ? 100U : (unsigned)(sent * 100ULL / bytes);
            page->appendf(T(S_UPLOAD_PROGRESS_PERCENT), finished < all ? finished + 1 : all, all, percent);
        } else if (all > 0) {
            page->appendf(T(S_UPLOAD_PROGRESS), finished < all ? finished + 1 : all, all);
        } else {
            /* No files to send have been reported yet: the uploader is checking what is already uploaded. */
            page->append_html(T(S_UPLOAD_CHECKING));
        }
    } else {
        for (const auto &entry : states) {
            if (!strcmp(state, entry.name)) page->append_html(T(entry.label));
        }
    }
    if ((!strcmp(state, "disabled") || !strcmp(state, "waiting")) && reason[0] && strcmp(reason, "Disabled") != 0) {
        page->append(": ");
        page->append_html(reason);
    }
    time_t when = (time_t)atoll(success);
    struct tm local;
    if (when > 0 && localtime_r(&when, &local) != NULL) {
        char when_text[40];
        strftime(when_text, sizeof(when_text), "%Y-%m-%d %H:%M:%S", &local);
        page->appendf("<br>%s: ", T(S_UPLOAD_LAST_SUCCESS));
        page->append_html(when_text);
    }
    if (error[0]) {
        page->appendf("<br>%s: ", T(S_UPLOAD_LAST_ERROR));
        page->append_html(error);
    }
    page->append("</p>");
    free(text);
}

static void append_upload_status(APC_StringBuffer *page)
{
    char state[16];
    page->appendf("<h3>%s</h3>", T(S_UPLOAD_STATUS));
    append_upload_status_text(page, state);
    /* Pressing it while uploading does nothing; it is only unavailable when
     * there is nothing to start. The page keeps this up to date. */
    const bool unavailable = !strcmp(state, "none") || !strcmp(state, "disabled");
    /* The form itself is outside the parameters form (forms cannot be nested). */
    page->appendf("<p><button type=submit form=upload-now%s>%s</button></p>",
                  unavailable ? " disabled" : "", T(S_UPLOAD_NOW));
}

/* GET /upload-status: the uploader's state on the first line, then the status paragraph. */
static void send_upload_status(int fd)
{
    char state[16];
    APC_StringBuffer body;
    APC_StringBuffer text;
    append_upload_status_text(&text, state);
    body.appendf("%s\n", state);
    body.append_n(text.data(), text.size());
    send_response(fd, 200, "OK", "text/plain; charset=utf-8", body.data(), body.size(), "Cache-Control: no-store\r\n");
}

static bool google_sign_in_available(void);
static bool dropbox_sign_in_available(void);
/* The file server (tus) has no sign-in: the user types its address and an upload token. */
static bool tus_available(void)
{
    return true;
}

/* The cloud services. Each has a section in the credentials file, a form (for signing out), and its own words on
 * the page. The user signs in on the page (APC_CloudSignIn.h). */
struct upload_service_ui {
    const char *section, *form;
    const char *guide_anchor; /* the part of the setup guide for this service */
    string_id heading, help, saved_for, sign_in, unavailable;
    bool (*available)(void); /* this firmware has the service's sign-in */
};
static const struct upload_service_ui upload_services[] = {
    {UPLOAD_REMOTE_NAME, "upload-credentials", "google-drive", S_UPLOAD_CRED_HEADING, S_UPLOAD_CRED_HELP,
     S_UPLOAD_CRED_SAVED_FOR, S_GOOGLE_SIGN_IN, S_GOOGLE_UNAVAILABLE, google_sign_in_available},
    {APCAM_UPLOAD_DROPBOX_NAME, "upload-credentials-dropbox", "dropbox", S_UPLOAD_DBX_HEADING, S_UPLOAD_DBX_HELP,
     S_UPLOAD_DBX_SAVED_FOR, S_DROPBOX_SIGN_IN, S_DROPBOX_UNAVAILABLE, dropbox_sign_in_available},
    {APCAM_UPLOAD_TUS_NAME, "upload-credentials-tus", "your-own-file-server-tus", S_UPLOAD_TUS_HEADING, S_UPLOAD_TUS_HELP,
     S_UPLOAD_TUS_SAVED_FOR, S_UPLOAD_TUS_SAVE, S_UPLOAD_TUS_HEADING, tus_available},
};
#define UPLOAD_SERVICE_GOOGLE (&upload_services[0])
#define UPLOAD_SERVICE_TUS (&upload_services[2])

static const struct upload_service_ui *upload_service_named(const char *name, size_t length)
{
    for (const struct upload_service_ui &service : upload_services)
        if (strlen(service.section) == length && memcmp(service.section, name, length) == 0) return &service;
    return NULL;
}

static bool upload_credentials_saved(const struct upload_service_ui *service)
{
    size_t size;
    char *config = read_file(upload_rclone_config_path(), 65536, &size);
    bool saved = false;
    for (const char *line = config; line != NULL && *line;) {
        if (ini_section_matches(line, service->section)) { saved = true; break; }
        const char *next = strchr(line, '\n');
        if (!next) break;
        line = next + 1;
    }
    if (config != NULL) upload_zero(config, size);
    free(config);
    return saved;
}

/* The file server's credentials: its address and an upload token, typed here and kept in the [tus] section for the camera
 * app. The fields belong to the service's own form (outside the parameters form, which would otherwise send them with
 * the other settings). The token is never put back in the page; a blank token on Save keeps the saved one. */
static void append_upload_tus_block(APC_StringBuffer *page, const struct upload_service_ui *service)
{
    char url[256] = "", token[320] = "", stat_path[128] = "";
    size_t size = 0;
    char *config = read_file(upload_rclone_config_path(), 65536, &size);
    bool has_url = false, has_token = false, no_lookup = false;
    if (config != NULL) {
        no_lookup = ini_get_value(config, service->section, "stat_path", stat_path, sizeof(stat_path)) && !stat_path[0];
        has_url = ini_get_value(config, service->section, "url", url, sizeof(url)) && url[0];
        has_token = ini_get_value(config, service->section, "token", token, sizeof(token)) && token[0];
        upload_zero(config, size);
        free(config);
    }
    upload_zero(token, sizeof(token));
    const bool saved = has_url && has_token;
    page->appendf("<h3>%s</h3><p class=help>", T(service->heading));
    page->append_html(T(service->help));
    page->appendf("</p><p class=help><a href=\"%s#%s\" target=_blank rel=\"noopener noreferrer\">", APCAM_UPLOAD_GUIDE_URL,
                  service->guide_anchor);
    page->append_html(T(S_UPLOAD_SETUP_GUIDE));
    page->append("</a></p>");
    if (no_lookup) {
        page->append("<p class=help id=tus-no-lookup>");
        page->append_html(T(S_UPLOAD_TUS_NO_LOOKUP));
        page->append("</p>");
    }
    page->appendf("<p class=notice id=%s-status>", service->form);
    if (saved) {
        char line[320];
        snprintf(line, sizeof(line), T(S_UPLOAD_TUS_SAVED_FOR), url);
        page->append_html(line);
    } else {
        page->append_html(T(S_UPLOAD_TUS_NONE));
    }
    page->appendf("</p><p><label>%s<br><input form=%s name=url size=50 maxlength=200 placeholder=\"https://files.example.org\" "
                  "autocomplete=off spellcheck=false autocapitalize=off value=\"", T(S_UPLOAD_TUS_URL), service->form);
    if (has_url) page->append_html(url);
    page->appendf("\"></label></p><p><label>%s<br><input form=%s name=token type=password size=50 maxlength=255 "
                  "autocomplete=new-password spellcheck=false autocapitalize=off></label><br><span class=help>", T(S_UPLOAD_TUS_TOKEN),
                  service->form);
    page->append_html(T(saved ? S_UPLOAD_TUS_TOKEN_KEPT : S_UPLOAD_TUS_TOKEN_HELP));
    /* Save is first, so it is what Enter does in the boxes. Remove is always there, hidden until something is saved. */
    page->appendf("</span></p><p><button type=submit form=%s name=action value=save>%s</button> "
                  "<button type=submit id=tus-remove form=%s name=action value=remove formnovalidate%s>%s</button></p>",
                  service->form, T(S_UPLOAD_TUS_SAVE), service->form, has_url || has_token ? "" : " hidden", T(S_UPLOAD_TUS_REMOVE));
}

/* The service's sign-in: a button that starts it, Sign out once signed in (a button for the service's form, which
 * sits before the parameters form because forms cannot be nested), and the steps the page's script fills in. */
static void append_upload_credentials_block(APC_StringBuffer *page, const struct upload_service_ui *service)
{
    if (service == UPLOAD_SERVICE_TUS) {
        append_upload_tus_block(page, service);
        return;
    }
    const bool saved = upload_credentials_saved(service);
    const bool google = service == UPLOAD_SERVICE_GOOGLE;
    const char *name = google ? "google" : "dropbox";
    page->appendf("<h3>%s</h3><p class=help>", T(service->heading));
    page->append_html(T(service->help));
    page->appendf("</p><p class=help><a href=\"%s#%s\" target=_blank rel=\"noopener noreferrer\">", APCAM_UPLOAD_GUIDE_URL,
                  service->guide_anchor);
    page->append_html(T(S_UPLOAD_SETUP_GUIDE));
    page->appendf("</a></p><p class=notice id=%s-status>", service->form);
    page->append_html(T(saved ? service->saved_for : S_UPLOAD_CRED_NONE));
    page->append("</p>");
    if (service->available()) {
        page->appendf("<p><button type=button id=%s-sign-in>%s</button>", name, T(service->sign_in));
    } else {
        page->append("<p class=\"notice error\">");
        page->append_html(T(service->unavailable));
        page->append("</p><p>");
    }
    /* Always there, hidden until signed in, so the page's script can show it after a sign-in. */
    page->appendf(" <button type=submit id=%s-sign-out form=%s name=action value=remove formnovalidate%s>%s</button>", name,
                  service->form, saved ? "" : " hidden", T(S_SIGN_OUT));
    page->appendf("</p><div id=%s-sign-in-steps hidden><p>", name);
    if (google) {
        /* Google's address and code, then the camera waits for the user to allow access. */
        page->appendf(T(S_GOOGLE_STEPS), "<a id=google-sign-in-url target=_blank rel=\"noopener noreferrer\"></a>");
        page->append("</p><p id=google-sign-in-code style=\"font:600 1.6em monospace;letter-spacing:.1em\"></p>");
    } else {
        /* Dropbox's page, then the code it shows pasted here. The box has no name, so it is never sent with the
         * parameters form it sits in. */
        page->append("<a id=dropbox-sign-in-url target=_blank rel=\"noopener noreferrer\">");
        page->append_html(T(S_DROPBOX_OPEN));
        page->append("</a></p><p class=help>");
        page->append_html(T(S_DROPBOX_STEPS));
        page->appendf("</p><p><label>%s<br><input id=dropbox-sign-in-code size=50 maxlength=256 autocomplete=off "
                      "spellcheck=false autocapitalize=off></label></p>", T(S_DROPBOX_CODE));
    }
    page->appendf("<p class=help id=%s-sign-in-message aria-live=polite></p><p>", name);
    if (!google) page->appendf("<button type=button id=dropbox-sign-in-finish>%s</button> ", T(S_DROPBOX_FINISH));
    page->appendf("<button type=button id=%s-sign-in-cancel>%s</button></p></div>", name, T(S_SIGN_IN_CANCEL));
}

/* Which service's credentials the page shows: the one just saved or removed, then the one in the
 * parameters being edited, then the saved setting. */
static const struct upload_service_ui *upload_selected_service(const char *config, const APC_HTTPRequest *submitted)
{
    static const char *const fields[] = {"service", "upload_service"};
    for (const char *name : fields) {
        size_t length = 0;
        char *value = submitted != NULL ? form_value(submitted, name, &length) : NULL;
        const struct upload_service_ui *service = value != NULL ? upload_service_named(value, length) : NULL;
        free(value);
        if (service != NULL) return service;
    }
    char value[32] = "";
    ini_get_value(config, "upload", "service", value, sizeof(value));
    const struct upload_service_ui *service = upload_service_named(value, strlen(value));
    return service != NULL ? service : &upload_services[0];
}

/* Both services' credential blocks are in the page, and only the selected one is shown; the
 * page's script switches them when the Cloud service setting changes. They sit right below
 * that setting. Without the script the saved setting decides. */
static void append_upload_credentials(APC_StringBuffer *page, const struct upload_service_ui *selected)
{
    for (const struct upload_service_ui &service : upload_services) {
        page->appendf("<div class=upload-credentials data-service=%s style=\"grid-column:1/-1\"%s>", service.section,
                      &service == selected ? "" : " hidden");
        append_upload_credentials_block(page, &service);
        page->append("</div>");
    }
}

/* Replace (or with a NULL section remove) one section of the rclone config,
 * keeping any others. The file is written 0600 and swapped in atomically.
 * The caller holds the lock (see upload_replace_section()). */
static bool upload_replace_section_locked(const char *path, const char *name, const char *section,
                                          char *error, size_t error_size)
{
    size_t size = 0;
    char *old = read_file(path, 65536, &size);
    if (old == NULL && errno != ENOENT) {
        snprintf(error, error_size, T(S_UPLOAD_CRED_FAILED), strerror(errno));
        return false;
    }
    if (old == NULL) old = strdup("");
    char temporary[PATH_MAX];
    APC_StringBuffer out;
    out.reset();
    bool skipping = false;
    for (const char *line = old; *line;) {
        const size_t length = strcspn(line, "\n");
        if (line[strspn(line, " \t")] == '[') skipping = ini_section_matches(line, name);
        if (!skipping) {
            out.append_n(line, length);
            out.append("\n");
        }
        line += length;
        if (*line == '\n') line++;
    }
    if (section != NULL) out.append(section);
    if (!out.valid()) {
        upload_zero(old, strlen(old));
        free(old);
        snprintf(error, error_size, T(S_UPLOAD_CRED_FAILED), strerror(ENOMEM));
        return false;
    }
    bool ok = false;
    int fd = -1;
    if (snprintf(temporary, sizeof(temporary), "%s.web.new.%ld", path, (long)getpid()) < (int)sizeof(temporary)) {
        (void)unlink(temporary);
        fd = open(temporary, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
        ok = fd >= 0 && write_all(fd, out.data(), out.size()) && fsync(fd) == 0 && close(fd) == 0 &&
             rename(temporary, path) == 0;
        if (!ok) {
            snprintf(error, error_size, T(S_UPLOAD_CRED_FAILED), strerror(errno));
            if (fd >= 0) close(fd);
            (void)unlink(temporary);
        }
    } else {
        snprintf(error, error_size, T(S_UPLOAD_CRED_FAILED), strerror(ENAMETOOLONG));
    }
    /* The copies hold the old and the new secret and token. */
    upload_zero(old, strlen(old));
    upload_zero((void *)out.data(), out.size());
    free(old);
    return ok;
}

/* Each request is its own process, so two saves at once (the Google and the Dropbox form, say) would each
 * read the file, change their own section and rename, and one section would be lost. A lock on a separate
 * file, held for the whole read, change and rename, makes the second wait for the first. */
static int upload_lock(const char *path, char *error, size_t error_size)
{
    char lock_path[PATH_MAX];
    int lock_fd = -1;
    errno = ENAMETOOLONG;
    if (snprintf(lock_path, sizeof(lock_path), "%s.lock", path) < (int)sizeof(lock_path))
        lock_fd = open(lock_path, O_RDWR | O_CREAT | O_CLOEXEC, 0600);
    if (lock_fd < 0 || flock(lock_fd, LOCK_EX) != 0) {
        snprintf(error, error_size, T(S_UPLOAD_CRED_FAILED), strerror(errno));
        if (lock_fd >= 0) close(lock_fd);
        return -1;
    }
    return lock_fd;
}

static bool upload_replace_section(const char *path, const char *name, const char *section,
                                   char *error, size_t error_size)
{
    const int lock_fd = upload_lock(path, error, error_size);
    if (lock_fd < 0) return false;
    const bool ok = upload_replace_section_locked(path, name, section, error, error_size);
    close(lock_fd); /* releases the lock */
    return ok;
}

/* Pasted values often carry a trailing space or line break. */
static void upload_trim(char *text, size_t *length)
{
    while (*length > 0 && (text[*length - 1] == ' ' || text[*length - 1] == '\t' || text[*length - 1] == '\r' || text[*length - 1] == '\n'))
        (*length)--;
    size_t skip = 0;
    while (skip < *length && (text[skip] == ' ' || text[skip] == '\t' || text[skip] == '\r' || text[skip] == '\n')) skip++;
    memmove(text, text + skip, *length - skip);
    *length -= skip;
    text[*length] = '\0';
}

static void sign_in_forget(const char *service); /* APC_CloudSignIn.h, included below */

/* The server address for the file server (tus): https://host[:port][/path], with the characters of an ordinary address. */
static bool upload_tus_url_valid(const char *url, size_t length)
{
    if (length < 9 || length > 200 || strncasecmp(url, "https://", 8) != 0) return false;
    for (size_t i = 0; i < length; i++) {
        const unsigned char c = (unsigned char)url[i];
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || strchr("-._~:/", c) != NULL))
            return false;
    }
    if (strchr(":/", url[8]) != NULL) return false; /* a name must follow https:// */
    if (strcspn(url + 8, ":/") > 127) return false; /* what the camera's uploader accepts: a host and a path of 127 */
    const char *path = strchr(url + 8, '/');
    if (path != NULL) {
        size_t path_length = strlen(path);
        while (path_length > 0 && path[path_length - 1] == '/') path_length--;
        if (path_length > 127) return false;
    }
    const char *colon = strchr(url + 8, ':');
    const char *slash = strchr(url + 8, '/');
    if (colon != NULL && (slash == NULL || colon < slash)) {
        char *end;
        const unsigned long port = strtoul(colon + 1, &end, 10);
        if (end == colon + 1 || port == 0 || port > 65535 || (*end != '\0' && *end != '/')) return false;
    }
    return true;
}

/* Where a saved token may be sent: the scheme, host and port of the address, with the host's case and the port's
 * default (443) and leading zeros not mattering. */
static bool upload_tus_origin(const char *url, char *host, size_t host_size, unsigned long *port)
{
    if (strncasecmp(url, "https://", 8) != 0) return false;
    const size_t length = strcspn(url + 8, ":/");
    if (length == 0 || length >= host_size) return false;
    for (size_t i = 0; i < length; i++) host[i] = (char)tolower((unsigned char)url[8 + i]);
    host[length] = '\0';
    for (size_t n = strlen(host); n > 0 && host[n - 1] == '.'; n--) host[n - 1] = '\0'; /* "example.org." is "example.org" */
    *port = url[8 + length] == ':' ? strtoul(url + 8 + length + 1, NULL, 10) : 443;
    return true;
}

static bool upload_tus_same_origin(const char *a, const char *b)
{
    char host_a[256], host_b[256];
    unsigned long port_a = 0, port_b = 0;
    return upload_tus_origin(a, host_a, sizeof(host_a), &port_a) && upload_tus_origin(b, host_b, sizeof(host_b), &port_b) &&
           port_a == port_b && strcmp(host_a, host_b) == 0;
}

/* An upload token is made of printable characters with no spaces. */
static bool upload_tus_token_valid(const char *token, size_t length)
{
    if (length < 1 || length > 255) return false;
    for (size_t i = 0; i < length; i++)
        if ((unsigned char)token[i] < 0x21 || (unsigned char)token[i] > 0x7e) return false;
    return true;
}

/* Saves the file server's address and token as the [tus] section. A blank token keeps the saved one, and the
 * optional tus_path and stat_path lines someone added to the file by hand are carried over. */
static bool upload_tus_save(const APC_HTTPRequest *request, char *error, size_t error_size)
{
    size_t url_length = 0, token_length = 0, old_size = 0;
    char *url = form_value(request, "url", &url_length);
    bool token_present = false;
    char *token = form_value(request, "token", &token_length, &token_present);
    const size_t original_token_length = token_length;
    /* The saved token is read with the lock held, so a save running at the same time cannot be undone by this one. */
    const int lock_fd = upload_lock(upload_rclone_config_path(), error, error_size);
    char *old = lock_fd >= 0 ? read_file(upload_rclone_config_path(), 65536, &old_size) : NULL;
    const bool read_failed = lock_fd >= 0 && old == NULL && errno != ENOENT; /* no file yet is fine; a file that cannot be read is not */
    char saved_token[320] = "", saved_url[256] = "", tus_path[96] = "", stat_path[96] = "", section[1024];
    bool ok = false, has_stat_path = false, path_too_long = false;
    if (url != NULL) upload_trim(url, &url_length);
    if (token != NULL) upload_trim(token, &token_length);
    if (lock_fd < 0) {
        /* upload_lock() has set the error */
    } else if (read_failed) {
        snprintf(error, error_size, T(S_UPLOAD_CRED_FAILED), strerror(errno));
    } else if (url == NULL || !upload_tus_url_valid(url, url_length)) {
        snprintf(error, error_size, "%s", T(S_UPLOAD_TUS_URL_INVALID));
    } else if ((token_present && token == NULL) || (original_token_length && !token_length)) {
        snprintf(error, error_size, "%s", T(S_UPLOAD_TUS_TOKEN_INVALID));
    } else {
        if (old != NULL) {
            ini_get_value(old, UPLOAD_SERVICE_TUS->section, "token", saved_token, sizeof(saved_token));
            ini_get_value(old, UPLOAD_SERVICE_TUS->section, "url", saved_url, sizeof(saved_url));
            ini_get_value(old, UPLOAD_SERVICE_TUS->section, "tus_path", tus_path, sizeof(tus_path), &path_too_long);
            has_stat_path = ini_get_value(old, UPLOAD_SERVICE_TUS->section, "stat_path", stat_path, sizeof(stat_path), &path_too_long);
        }
        const char *use = token_length > 0 ? token : saved_token;
        if (path_too_long) {
            snprintf(error, error_size, T(S_UPLOAD_CRED_FAILED), strerror(ENAMETOOLONG));
        } else if (token_length == 0 && saved_token[0] && !upload_tus_same_origin(url, saved_url)) {
            /* A saved token is only ever sent where it was saved for. */
            snprintf(error, error_size, "%s", T(S_UPLOAD_TUS_TOKEN_NEW_ADDRESS));
        } else if (!upload_tus_token_valid(use, strlen(use))) {
            snprintf(error, error_size, "%s", T(S_UPLOAD_TUS_TOKEN_INVALID));
        } else {
            int used = snprintf(section, sizeof(section), "[%s]\ntype = tus\nurl = %s\ntoken = %s\n", UPLOAD_SERVICE_TUS->section,
                                url, use);
            if (used > 0 && (size_t)used < sizeof(section) && tus_path[0])
                used += snprintf(section + used, sizeof(section) - (size_t)used, "tus_path = %s\n", tus_path);
            if (used > 0 && (size_t)used < sizeof(section) && has_stat_path)
                used += snprintf(section + used, sizeof(section) - (size_t)used, "stat_path = %s\n", stat_path);
            if (used > 0 && (size_t)used + 2 < sizeof(section)) {
                section[used] = '\n';
                section[used + 1] = '\0';
                ok = upload_replace_section_locked(upload_rclone_config_path(), UPLOAD_SERVICE_TUS->section, section, error, error_size);
            } else {
                snprintf(error, error_size, T(S_UPLOAD_CRED_FAILED), strerror(ENAMETOOLONG));
            }
        }
    }
    /* They held the token, new or saved. */
    upload_zero(section, sizeof(section));
    upload_zero(saved_token, sizeof(saved_token));
    if (lock_fd >= 0) close(lock_fd);
    if (token != NULL) upload_zero(token, original_token_length);
    if (old != NULL) upload_zero(old, old_size);
    free(url);
    free(token);
    free(old);
    return ok;
}

/* POST /upload-credentials: action=remove signs out of a service by deleting its credentials, and action=save stores the
 * file server's address and token (the other services get theirs only by signing in). `done` names the message to show. */
static bool upload_credentials_update(const APC_HTTPRequest *request, enum string_id *done,
                                      char *error, size_t error_size)
{
    size_t action_length = 0, service_length = 0;
    char *action = form_value(request, "action", &action_length);
    bool service_present = false;
    char *service_name = form_value(request, "service", &service_length, &service_present);
    /* No service named means Google Drive, as before the form had one. */
    const struct upload_service_ui *service = !service_present ? UPLOAD_SERVICE_GOOGLE :
        (service_name != NULL ? upload_service_named(service_name, service_length) : NULL);
    const bool removed = action != NULL && action_length == strlen("remove") && memcmp(action, "remove", action_length) == 0;
    const bool save = action != NULL && action_length == strlen("save") && memcmp(action, "save", action_length) == 0;
    bool ok = false;
    if (service == UPLOAD_SERVICE_TUS && save) {
        ok = upload_tus_save(request, error, error_size);
        *done = S_UPLOAD_TUS_DONE;
    } else if (service == NULL || !removed) {
        /* The other services' credentials come only from signing in on the page. */
        snprintf(error, error_size, "%s", T(S_UPLOAD_CRED_INVALID));
    } else {
        /* A sign-in still waiting is ended first (this waits for a token being saved), or the token could be saved
         * after the credentials are removed. It also stops a page left open from signing the camera in again. */
        if (service != UPLOAD_SERVICE_TUS) sign_in_forget(service == UPLOAD_SERVICE_GOOGLE ? "google" : "dropbox");
        ok = upload_replace_section(upload_rclone_config_path(), service->section, NULL, error, error_size);
        *done = service == UPLOAD_SERVICE_TUS ? S_UPLOAD_TUS_REMOVED : S_UPLOAD_CRED_REMOVED;
    }
    free(action);
    free(service_name);
    return ok;
}

/* The Sign out buttons sit in the Cloud Upload tab but belong to these forms,
 * which come before the parameters form because forms cannot be nested. */
static void append_upload_credentials_form(APC_StringBuffer *page)
{
    page->appendf("<form id=upload-credentials method=post action=/upload-credentials data-return-tab>"
                  "<input type=hidden name=csrf value=\"%s\"><input type=hidden name=service value=gdrive></form>"
                  "<form id=upload-credentials-dropbox method=post action=/upload-credentials data-return-tab>"
                  "<input type=hidden name=csrf value=\"%s\"><input type=hidden name=service value=dropbox></form>"
                  "<form id=upload-credentials-tus method=post action=/upload-credentials data-return-tab autocomplete=off>"
                  "<input type=hidden name=csrf value=\"%s\"><input type=hidden name=service value=tus></form>"
                  "<form id=upload-now method=post action=/upload-now data-return-tab>"
                  "<input type=hidden name=csrf value=\"%s\"></form>", csrf_token, csrf_token, csrf_token, csrf_token);
}

/* The status comes first in the panel, across the whole width of the fields grid. */
static void append_upload_panel_top(APC_StringBuffer *page)
{
    page->append("<div style=\"grid-column:1/-1\">");
    append_upload_status(page);
    page->append("</div>");
}

#include "APC_CloudSignIn.h"

#else
/* A camera without cloud upload has no credentials file for the file pages to hide. */
static bool upload_is_credentials_file(const char *)
{
    return false;
}
#endif
