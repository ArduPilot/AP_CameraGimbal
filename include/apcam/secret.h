#pragma once
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <cerrno>
#include <string>
#include <fcntl.h>
#include <unistd.h>
#include "sha256.h"

namespace apcam {
/* Overwrites memory that held a secret. explicit_bzero is not in every C library the cameras use (uClibc lacks
 * it); volatile stores are not optimised away, which a plain memset can be. */
static inline void secure_zero(void *memory, size_t length)
{
    volatile unsigned char *p = static_cast<volatile unsigned char *>(memory);
    while (length--) *p++ = 0;
}

/* /dev/urandom, because getrandom() is not in every C library the cameras use. */
static inline bool random_bytes(void *output, size_t length)
{
    int fd = open("/dev/urandom", O_RDONLY | O_CLOEXEC);
    unsigned char *p = static_cast<unsigned char *>(output);
    size_t used = 0;
    if (fd < 0) return false;
    while (used < length) {
        ssize_t got = read(fd, p + used, length - used);
        if (got < 0 && errno == EINTR) continue;
        if (got <= 0) {
            close(fd);
            return false;
        }
        used += (size_t)got;
    }
    close(fd);
    return true;
}

static inline std::string hex_encode(const uint8_t *data, size_t length)
{
    static const char digits[] = "0123456789abcdef";
    std::string text;
    for (size_t i = 0; i < length; i++) {
        text += digits[data[i] >> 4];
        text += digits[data[i] & 15];
    }
    return text;
}

/* Exactly 2 * length lower-case hex digits. */
static inline bool hex_decode(const char *text, size_t text_length, uint8_t *output, size_t length)
{
    if (text_length != 2 * length) return false;
    for (size_t i = 0; i < text_length; i++) {
        char c = text[i];
        if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
        unsigned value = c <= '9' ? (unsigned)(c - '0') : (unsigned)(c - 'a' + 10);
        if (i % 2 == 0) output[i / 2] = (uint8_t)(value << 4);
        else output[i / 2] = (uint8_t)(output[i / 2] | value);
    }
    return true;
}

/* HMAC-SHA256 with the key and message state kept apart, so PBKDF2 can reuse the pad states. */
class HMAC_SHA256 {
    SHA256 inner_start, outer_start;
public:
    HMAC_SHA256(const void *key, size_t key_length)
    {
        uint8_t block[64] = {0}, pad[64];
        if (key_length > 64) {
            SHA256 hash;
            hash.update(key, key_length);
            hash.finish_raw(block);
        } else if (key_length > 0) {
            memcpy(block, key, key_length);
        }
        for (unsigned i = 0; i < 64; i++) pad[i] = block[i] ^ 0x36;
        inner_start.update(pad, 64);
        for (unsigned i = 0; i < 64; i++) pad[i] = block[i] ^ 0x5c;
        outer_start.update(pad, 64);
        secure_zero(block, sizeof(block));
        secure_zero(pad, sizeof(pad));
    }
    void compute(const void *message, size_t length, uint8_t out[32]) const
    {
        uint8_t inner[32];
        SHA256 hash = inner_start;
        hash.update(message, length);
        hash.finish_raw(inner);
        hash = outer_start;
        hash.update(inner, 32);
        hash.finish_raw(out);
    }
};

static inline void hmac_sha256(const void *key, size_t key_length, const void *message, size_t length, uint8_t out[32])
{
    HMAC_SHA256(key, key_length).compute(message, length, out);
}

/* PBKDF2-HMAC-SHA256 for one 32-byte output block (RFC 8018). */
static inline void pbkdf2_sha256(const void *password, size_t password_length, const uint8_t *salt, size_t salt_length,
                                 uint32_t iterations, uint8_t out[32])
{
    const HMAC_SHA256 hmac(password, password_length);
    uint8_t first[64 + 4], u[32];
    if (salt_length > 64) salt_length = 64;
    memcpy(first, salt, salt_length);
    first[salt_length] = 0;
    first[salt_length + 1] = 0;
    first[salt_length + 2] = 0;
    first[salt_length + 3] = 1;
    hmac.compute(first, salt_length + 4, u);
    memcpy(out, u, 32);
    for (uint32_t i = 1; i < iterations; i++) {
        hmac.compute(u, 32, u);
        for (unsigned j = 0; j < 32; j++) out[j] ^= u[j];
    }
    secure_zero(u, sizeof(u));
}

/* The stored admin password: "$pbkdf2-sha256$<iterations>$<32 hex salt>$<64 hex hash>" with an optional trailing
 * "$default" (the shipped password, still in use). Anything not starting with "$pbkdf2-sha256$" is a legacy plaintext
 * password. */
enum password_kind { PASSWORD_PLAIN, PASSWORD_HASHED, PASSWORD_CORRUPT };

struct password_record {
    uint32_t iterations;
    uint8_t salt[16];
    uint8_t hash[32];
    bool is_default;
};

#define APCAM_PASSWORD_PREFIX "$pbkdf2-sha256$"
#define APCAM_PASSWORD_MIN_ITERATIONS 1000UL
#define APCAM_PASSWORD_MAX_ITERATIONS 10000000UL

static inline password_kind password_parse(const char *line, size_t length, password_record *record)
{
    const size_t prefix = sizeof(APCAM_PASSWORD_PREFIX) - 1;
    if (length < prefix || memcmp(line, APCAM_PASSWORD_PREFIX, prefix) != 0) return PASSWORD_PLAIN;
    std::string text(line + prefix, length - prefix);
    size_t first = text.find('$'), second = first == std::string::npos ? first : text.find('$', first + 1);
    if (second == std::string::npos) return PASSWORD_CORRUPT;
    size_t third = text.find('$', second + 1);
    std::string count = text.substr(0, first), salt = text.substr(first + 1, second - first - 1),
                hash = text.substr(second + 1, third == std::string::npos ? std::string::npos : third - second - 1);
    record->is_default = false;
    if (third != std::string::npos) {
        if (text.substr(third + 1) != "default") return PASSWORD_CORRUPT;
        record->is_default = true;
    }
    if (count.empty() || count.size() > 8 || count.find_first_not_of("0123456789") != std::string::npos) return PASSWORD_CORRUPT;
    unsigned long iterations = strtoul(count.c_str(), NULL, 10);
    if (iterations < APCAM_PASSWORD_MIN_ITERATIONS || iterations > APCAM_PASSWORD_MAX_ITERATIONS ||
        !hex_decode(salt.data(), salt.size(), record->salt, sizeof(record->salt)) ||
        !hex_decode(hash.data(), hash.size(), record->hash, sizeof(record->hash))) return PASSWORD_CORRUPT;
    record->iterations = (uint32_t)iterations;
    return PASSWORD_HASHED;
}

static inline void password_derive(const char *password, size_t length, password_record *record)
{
    pbkdf2_sha256(password, length, record->salt, sizeof(record->salt), record->iterations, record->hash);
}

/* A new record for the password, with a fresh salt. false if there is no randomness. */
static inline bool password_make(const char *password, size_t length, uint32_t iterations, bool is_default,
                                 std::string *line)
{
    password_record record;
    record.iterations = iterations;
    record.is_default = is_default;
    if (!random_bytes(record.salt, sizeof(record.salt))) return false;
    password_derive(password, length, &record);
    *line = std::string(APCAM_PASSWORD_PREFIX) + std::to_string(iterations) + "$" +
            hex_encode(record.salt, sizeof(record.salt)) + "$" + hex_encode(record.hash, sizeof(record.hash)) +
            (is_default ? "$default" : "") + "\n";
    secure_zero(record.hash, sizeof(record.hash));
    return true;
}
} // namespace apcam
