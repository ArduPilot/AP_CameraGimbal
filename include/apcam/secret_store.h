#pragma once
/* Encrypted-at-rest values for the secrets the camera must read back (the SupportProxy passphrases, the cloud
 * credentials). A value is stored as "enc:v1:" and base64(nonce | AES-256-GCM ciphertext | tag), inside the same
 * file it was in, so camera.ini and rclone.conf keep their layout. The key is a random file, secret.key, created beside
 * that file on first use (mode 0600, written once). It needs no vendor hardware: where a device identifier can be read
 * (APCAM_SECRET_DEVICE_ID_PATH, a file) it is mixed into the key, so a copy of the flash or card alone does not decrypt.
 *
 * Built with -DAPCAM_SECRET_STORE=1 (it links Mbed TLS). Without it nothing is sealed: secret_seal fails, the
 * caller keeps the plaintext, and a sealed value cannot be opened. */
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#include "secret.h"

#ifndef APCAM_SECRET_STORE
#define APCAM_SECRET_STORE 0
#endif
#if APCAM_SECRET_STORE
#include <psa/crypto.h>
#endif

#define APCAM_SEALED_PREFIX "enc:v1:"

namespace apcam {
static inline bool secret_is_sealed(const char *text)
{
    return strncmp(text, APCAM_SEALED_PREFIX, sizeof(APCAM_SEALED_PREFIX) - 1) == 0;
}

#if APCAM_SECRET_STORE
static inline std::string base64_encode(const uint8_t *data, size_t length)
{
    static const char digits[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string text;
    for (size_t i = 0; i < length; i += 3) {
        uint32_t group = (uint32_t)data[i] << 16 | (i + 1 < length ? (uint32_t)data[i + 1] << 8 : 0) |
                         (i + 2 < length ? data[i + 2] : 0);
        text += digits[group >> 18 & 63];
        text += digits[group >> 12 & 63];
        text += i + 1 < length ? digits[group >> 6 & 63] : '=';
        text += i + 2 < length ? digits[group & 63] : '=';
    }
    return text;
}

static inline bool base64_decode(const char *text, std::string *out)
{
    const size_t length = strlen(text);
    uint32_t group = 0;
    unsigned bits = 0;
    size_t padding = 0;
    out->clear();
    if (length % 4 != 0) return false;
    for (size_t i = 0; i < length; i++) {
        char c = text[i];
        int value = c >= 'A' && c <= 'Z' ? c - 'A' : c >= 'a' && c <= 'z' ? c - 'a' + 26 :
                    c >= '0' && c <= '9' ? c - '0' + 52 : c == '+' ? 62 : c == '/' ? 63 : -1;
        if (c == '=' && i >= length - 2) {
            padding++;
            value = 0;
        } else if (value < 0 || padding != 0) {
            return false;
        }
        group = group << 6 | (uint32_t)value;
        if (++bits == 4) {
            *out += (char)(group >> 16);
            *out += (char)(group >> 8);
            *out += (char)group;
            group = 0;
            bits = 0;
        }
    }
    if (padding > 2) return false;
    out->resize(out->size() - padding);
    return true;
}

/* The key file lives beside the file that holds the sealed value. */
static inline bool secret_key_path(const char *beside, std::string *path)
{
    const char *slash = beside != NULL ? strrchr(beside, '/') : NULL;
    if (slash == NULL) return false;
    *path = std::string(beside, (size_t)(slash - beside)) + "/secret.key";
    return true;
}

static inline bool secret_read_key(const std::string &path, uint8_t key[32])
{
    struct stat info;
    int fd = open(path.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    bool ok = false;
    if (fd < 0) return false;
    if (fstat(fd, &info) == 0 && S_ISREG(info.st_mode) && (info.st_mode & 077) == 0 && info.st_size == 32) {
        size_t used = 0;
        ok = true;
        while (ok && used < 32) {
            ssize_t got = read(fd, key + used, 32 - used);
            if (got < 0 && errno == EINTR) continue;
            if (got <= 0) ok = false;
            else used += (size_t)got;
        }
    }
    close(fd);
    if (!ok) errno = EINVAL; /* only a missing file (ENOENT) may be made */
    return ok;
}

/* The key, made if there is none. Two processes may race to make it: each writes its own temporary file and links it
 * in, so only one wins and both then read the winner's. */
static inline bool secret_load_key(const std::string &path, bool create, uint8_t key[32])
{
    if (secret_read_key(path, key)) return true;
    if (!create || errno != ENOENT) return false;
    std::string temporary = path + ".XXXXXX";
    int fd = mkstemp(&temporary[0]);
    uint8_t fresh[32];
    bool written = false;
    if (fd < 0) return false;
    if (fchmod(fd, 0600) == 0 && random_bytes(fresh, sizeof(fresh)) && write(fd, fresh, sizeof(fresh)) == 32 &&
        fsync(fd) == 0) written = true;
    close(fd);
    secure_zero(fresh, sizeof(fresh));
    if (written && link(temporary.c_str(), path.c_str()) < 0 && errno != EEXIST) written = false;
    unlink(temporary.c_str());
    return written && secret_read_key(path, key);
}

/* AES-256 key = HKDF-SHA256(key file, optional device id). The PSA key is made for one operation and destroyed. */
static inline bool secret_import(const uint8_t master[32], psa_key_id_t *id)
{
    uint8_t material[96], derived[32];
    size_t used = 32;
    psa_status_t status;
    psa_key_derivation_operation_t operation = PSA_KEY_DERIVATION_OPERATION_INIT;
    psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;

    memcpy(material, master, 32);
#ifdef APCAM_SECRET_DEVICE_ID_PATH
    {
        int fd = open(APCAM_SECRET_DEVICE_ID_PATH, O_RDONLY | O_CLOEXEC);
        ssize_t got = fd < 0 ? -1 : read(fd, material + used, sizeof(material) - used);
        if (fd >= 0) close(fd);
        if (got <= 0) return false; /* a device id was asked for: never fall back to a weaker key */
        used += (size_t)got;
    }
#endif
    status = psa_key_derivation_setup(&operation, PSA_ALG_HKDF(PSA_ALG_SHA_256));
    if (status == PSA_SUCCESS) status = psa_key_derivation_input_bytes(&operation, PSA_KEY_DERIVATION_INPUT_SALT,
                                            (const uint8_t *)"apcam-secret-v1", 15);
    if (status == PSA_SUCCESS) status = psa_key_derivation_input_bytes(&operation, PSA_KEY_DERIVATION_INPUT_SECRET,
                                            material, used);
    if (status == PSA_SUCCESS) status = psa_key_derivation_input_bytes(&operation, PSA_KEY_DERIVATION_INPUT_INFO,
                                            (const uint8_t *)"aes-256-gcm", 11);
    if (status == PSA_SUCCESS) status = psa_key_derivation_output_bytes(&operation, derived, sizeof(derived));
    psa_key_derivation_abort(&operation);
    secure_zero(material, sizeof(material));
    if (status != PSA_SUCCESS) return false;
    psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT);
    psa_set_key_algorithm(&attributes, PSA_ALG_GCM);
    psa_set_key_type(&attributes, PSA_KEY_TYPE_AES);
    psa_set_key_bits(&attributes, 256);
    status = psa_import_key(&attributes, derived, sizeof(derived), id);
    secure_zero(derived, sizeof(derived));
    return status == PSA_SUCCESS;
}

/* Seals the value. context names where it lives ("support_proxy.signing_passphrase"), so a sealed value moved to
 * another setting does not open. beside is the file that will hold it. */
static inline bool secret_seal(const char *beside, const char *context, const char *plain, size_t length,
                               std::string *sealed)
{
    std::string key_path;
    uint8_t master[32], nonce[12];
    psa_key_id_t id;
    std::string aad = std::string("apcam-secret-v1:") + context, packed(12 + length + 16, '\0');
    size_t produced = 0;
    bool ok = false;

    if (!secret_key_path(beside, &key_path) || psa_crypto_init() != PSA_SUCCESS ||
        !secret_load_key(key_path, true, master) || !random_bytes(nonce, sizeof(nonce))) return false;
    ok = secret_import(master, &id);
    secure_zero(master, sizeof(master));
    if (!ok) return false;
    memcpy(&packed[0], nonce, sizeof(nonce));
    ok = psa_aead_encrypt(id, PSA_ALG_GCM, nonce, sizeof(nonce), (const uint8_t *)aad.data(), aad.size(),
                          (const uint8_t *)plain, length, (uint8_t *)&packed[12], packed.size() - 12,
                          &produced) == PSA_SUCCESS;
    psa_destroy_key(id);
    if (!ok) return false;
    *sealed = std::string(APCAM_SEALED_PREFIX) + base64_encode((const uint8_t *)packed.data(), 12 + produced);
    return true;
}

/* false if the value is damaged, was sealed for another setting, or the key is missing or wrong. */
static inline bool secret_open(const char *beside, const char *context, const char *sealed, std::string *plain)
{
    std::string key_path, packed, aad = std::string("apcam-secret-v1:") + context;
    uint8_t master[32];
    psa_key_id_t id;
    size_t produced = 0;
    bool ok;

    if (!secret_is_sealed(sealed) || !base64_decode(sealed + sizeof(APCAM_SEALED_PREFIX) - 1, &packed) ||
        packed.size() < 12 + 16 || !secret_key_path(beside, &key_path) || psa_crypto_init() != PSA_SUCCESS ||
        !secret_load_key(key_path, false, master)) return false;
    ok = secret_import(master, &id);
    secure_zero(master, sizeof(master));
    if (!ok) return false;
    plain->assign(packed.size() - 12 - 16 + 1, '\0');
    ok = psa_aead_decrypt(id, PSA_ALG_GCM, (const uint8_t *)packed.data(), 12, (const uint8_t *)aad.data(),
                          aad.size(), (const uint8_t *)packed.data() + 12, packed.size() - 12,
                          (uint8_t *)&(*plain)[0], plain->size(), &produced) == PSA_SUCCESS;
    psa_destroy_key(id);
    if (!ok) {
        secure_zero(&(*plain)[0], plain->size());
        plain->clear();
        return false;
    }
    plain->resize(produced);
    return true;
}
#else
static inline bool secret_seal(const char *, const char *, const char *, size_t, std::string *) { return false; }
static inline bool secret_open(const char *, const char *, const char *, std::string *) { return false; }
#endif /* APCAM_SECRET_STORE */
} // namespace apcam
