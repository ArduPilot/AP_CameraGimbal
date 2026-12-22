#ifndef CAMERA_APP_UPLOAD_UTIL_H
#define CAMERA_APP_UPLOAD_UTIL_H
/* Small helpers shared by the cloud upload backends: JSON values, URL encoding
 * and the credentials file. Not a general JSON parser; it reads what the
 * services' replies need. */
#include <errno.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "apcam/ini_section.h"

/* Overwrites memory that held a secret. explicit_bzero is not in every C library the cameras use (uClibc
 * lacks it), and a plain memset can be optimised away; stores through a volatile pointer are not. */
static inline void secure_zero(void *memory, size_t length)
{
    volatile unsigned char *p = (volatile unsigned char *)memory;
    while (length--) *p++ = 0;
}

static inline void set_error(char *error, size_t size, const char *format, ...)
{
    if (!error || !size) return;
    va_list args;
    va_start(args, format);
    vsnprintf(error, size, format, args);
    va_end(args);
}

static inline uint64_t monotonic_ms()
{
    timespec t {};
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000U + (uint64_t)t.tv_nsec / 1000000U;
}

/* ---- JSON: only what Google's replies need ---- */

/* The string value of the first "key" in the text. Escapes are decoded; \u
 * sequences become '?'. */
static inline bool json_string(const char *text, const char *key, char *out, size_t size)
{
    char pattern[64];
    snprintf(pattern, sizeof(pattern), "\"%s\"", key);
    const char *p = text;
    if (size) out[0] = '\0'; /* every failure below leaves an empty string, never an unterminated one */
    while ((p = strstr(p, pattern)) != NULL) {
        p += strlen(pattern);
        while (*p == ' ' || *p == '\n' || *p == '\r' || *p == '\t') p++;
        if (*p != ':') continue; /* the text was a value, not a key */
        p++;
        while (*p == ' ' || *p == '\n' || *p == '\r' || *p == '\t') p++;
        if (*p != '"') return false;
        size_t used = 0;
        for (p++; *p && *p != '"'; p++) {
            char c = *p;
            if (c == '\\' && p[1]) {
                p++;
                if (*p == 'u') {
                    for (int i = 0; i < 4 && p[1]; i++) p++;
                    c = '?';
                } else if (*p == 'n' || *p == 't' || *p == 'r') {
                    c = ' ';
                } else {
                    c = *p;
                }
            }
            if (used + 1 >= size) { out[0] = '\0'; return false; } /* it does not fit: never hand back half of it */
            out[used++] = c;
        }
        if (*p != '"') { out[0] = '\0'; return false; } /* no closing quote: the text was cut short */
        out[used] = '\0';
        return true;
    }
    return false;
}

static inline bool json_number(const char *text, const char *key, double *out)
{
    char pattern[64];
    snprintf(pattern, sizeof(pattern), "\"%s\"", key);
    const char *p = strstr(text, pattern);
    if (!p) return false;
    p += strlen(pattern);
    while (*p == ' ' || *p == ':') p++;
    char *end;
    const double value = strtod(p, &end);
    if (end == p) return false;
    *out = value;
    return true;
}

/* Appends `text` as the inside of a JSON string. */
static inline bool json_escape(char *out, size_t size, size_t *used, const char *text)
{
    for (const unsigned char *p = (const unsigned char *)text; *p; p++) {
        char piece[8];
        size_t n;
        if (*p == '"' || *p == '\\') n = (size_t)snprintf(piece, sizeof(piece), "\\%c", *p);
        else if (*p < 0x20) n = (size_t)snprintf(piece, sizeof(piece), "\\u%04x", *p);
        else { piece[0] = (char)*p; n = 1; }
        if (*used + n + 1 > size) return false;
        memcpy(out + *used, piece, n);
        *used += n;
    }
    out[*used] = '\0';
    return true;
}

/* Appends `text` percent-encoded (everything but unreserved characters). */
static inline bool url_encode(char *out, size_t size, size_t *used, const char *text)
{
    for (const unsigned char *p = (const unsigned char *)text; *p; p++) {
        const bool plain = (*p >= 'A' && *p <= 'Z') || (*p >= 'a' && *p <= 'z') || (*p >= '0' && *p <= '9') ||
                           *p == '-' || *p == '_' || *p == '.' || *p == '~';
        if (*used + (plain ? 1U : 3U) + 1 > size) return false;
        if (plain) out[(*used)++] = (char)*p;
        else *used += (size_t)snprintf(out + *used, 4, "%%%02X", *p);
    }
    out[*used] = '\0';
    return true;
}

/* Appends `length` bytes of `data` as standard base64 with padding (tus's Upload-Metadata values). */
static inline bool base64_encode(char *out, size_t size, size_t *used, const void *data, size_t length)
{
    static const char alphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    const unsigned char *in = (const unsigned char *)data;
    if (*used + (length + 2) / 3 * 4 + 1 > size) return false;
    for (size_t i = 0; i < length; i += 3) {
        const unsigned value = (unsigned)in[i] << 16 | (i + 1 < length ? (unsigned)in[i + 1] << 8 : 0U) | (i + 2 < length ? in[i + 2] : 0U);
        out[(*used)++] = alphabet[value >> 18 & 63];
        out[(*used)++] = alphabet[value >> 12 & 63];
        out[(*used)++] = i + 1 < length ? alphabet[value >> 6 & 63] : '=';
        out[(*used)++] = i + 2 < length ? alphabet[value & 63] : '=';
    }
    out[*used] = '\0';
    return true;
}

/* ---- the credentials file ---- */

/* Copies `key = value` for several keys of the named [section] of an rclone-format file, all from one read of the
 * file: values that belong together (an address and its token) cannot come from two different versions of it.
 * found[i] is 1 if keys[i] was copied, 0 if absent and -1 if its value did not fit in sizes[i] (it is not cut short).
 * Returns false if the file cannot be opened or read; missing distinguishes a missing file from other failures.
 * With section_found, also reports whether the section exists (count may be zero). */
static inline bool config_values(const char *path, const char *section, size_t count, const char *const *keys,
                                 char *const *outs, const size_t *sizes, int *found, bool *missing = NULL,
                                 bool *section_found = NULL)
{
    if (missing) *missing = false;
    if (section_found) *section_found = false;
    for (size_t i = 0; i < count; i++) found[i] = 0;
    FILE *file = fopen(path, "re");
    if (!file) {
        if (missing) *missing = errno == ENOENT;
        return false;
    }
    char *line = (char *)malloc(8192);
    bool in_section = false;
    while (line && fgets(line, 8192, file)) {
        const char *start = line + strspn(line, " \t"); /* an indented line is a header or a setting too */
        if (*start == '[') {
            in_section = ini_section_matches(start, section);
            if (in_section && section_found) *section_found = true;
            continue;
        }
        if (!in_section) continue;
        for (size_t i = 0; i < count; i++) {
            if (found[i] || strncmp(start, keys[i], strlen(keys[i]))) continue;
            const char *p = start + strlen(keys[i]);
            while (*p == ' ' || *p == '\t') p++;
            if (*p != '=') continue;
            p++;
            while (*p == ' ' || *p == '\t') p++;
            const size_t length = strcspn(p, "\r\n");
            if (length >= sizes[i]) { found[i] = -1; break; } /* too long for the caller: not found, rather than cut short */
            memcpy(outs[i], p, length);
            outs[i][length] = '\0';
            found[i] = 1;
            break;
        }
    }
    const bool ok = line && !ferror(file);
    if (line) secure_zero(line, 8192); /* it held credentials */
    free(line);
    fclose(file);
    return ok;
}

#endif
