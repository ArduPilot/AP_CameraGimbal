/* camera.ini secrets stored encrypted: the loader opens them, and refuses ones it cannot. */
#include "camera_app/config.h"
#include "apcam/secret_store.h"
#include "../src/upload/upload_util.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define CHECK(condition) do { if (!(condition)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #condition); return 1; } } while (0)

static void write_file(const std::string &path, const std::string &text)
{
    FILE *f = fopen(path.c_str(), "w");
    fputs(text.c_str(), f);
    fclose(f);
}

int main()
{
    char root[] = "/tmp/config-secrets-test-XXXXXX";
    CHECK(mkdtemp(root));
    const std::string path = std::string(root) + "/camera.ini";
    std::string passphrase, publish;
    CHECK(apcam::secret_seal(path.c_str(), "support_proxy.signing_passphrase", " pass phrase ", 13, &passphrase));
    CHECK(apcam::secret_seal(path.c_str(), "support_proxy.publish_password", "publish&secret", 14, &publish));
    const std::string head = "[support_proxy]\nenabled = true\nhost = 192.0.2.1\nsigning = true\n";
    char error[256];
    ca_config config;

    write_file(path, head + "signing_passphrase = " + passphrase + "\npublish_password = " + publish + "\n");
    ca_config_defaults(&config);
    int loaded = ca_config_load(&config, path.c_str(), error, sizeof(error));
    if (loaded != 0) fprintf(stderr, "load error: %s\n", error);
    CHECK(loaded == 0);
    CHECK(!strcmp(config.support.signing_passphrase, " pass phrase "));
    CHECK(!strcmp(config.support.publish_password, "publish&secret"));

    /* a plaintext value, with the quotes the web page writes, still loads (a camera set up before encryption) */
    write_file(path, head + "signing_passphrase = \" pass phrase \"\npublish_password = plain\n");
    ca_config_defaults(&config);
    CHECK(ca_config_load(&config, path.c_str(), error, sizeof(error)) == 0);
    CHECK(!strcmp(config.support.signing_passphrase, " pass phrase ") && !strcmp(config.support.publish_password, "plain"));

    /* a sealed value for the other setting, a damaged one, or a missing key loads as empty (the service still starts) */
    write_file(path, head + "signing_passphrase = " + publish + "\n");
    ca_config_defaults(&config);
    CHECK(ca_config_load(&config, path.c_str(), error, sizeof(error)) == 0 && config.support.signing_passphrase[0] == '\0');
    write_file(path, head + "signing_passphrase = " + passphrase + "\n");
    CHECK(unlink((std::string(root) + "/secret.key").c_str()) == 0);
    ca_config_defaults(&config);
    CHECK(ca_config_load(&config, path.c_str(), error, sizeof(error)) == 0 && config.support.signing_passphrase[0] == '\0');
    CHECK(access((std::string(root) + "/secret.key").c_str(), F_OK) != 0); /* loading never makes a key */
    CHECK(!config.support.enabled); /* SupportProxy is off, not the service */

    /* rclone.conf: the cloud client secret and token (a 4 KB token is longer still once sealed) are opened by
     * config_value, which is what the uploaders use; a plaintext line still reads */
    const std::string rclone = std::string(root) + "/rclone.conf", long_token(4000, 't');
    std::string sealed_secret, sealed_token;
    CHECK(apcam::secret_seal(rclone.c_str(), "rclone.gdrive.client_secret", "the-secret", 10, &sealed_secret));
    CHECK(apcam::secret_seal(rclone.c_str(), "rclone.gdrive.token", long_token.data(), long_token.size(), &sealed_token));
    write_file(rclone, "[gdrive]\ntype = drive\nclient_id = id\nclient_secret = " + sealed_secret + "\ntoken = " + sealed_token +
                       "\n\n[dropbox]\nclient_secret = plain-secret\n");
    char value[4352];
    CHECK(config_value(rclone.c_str(), "gdrive", "client_secret", value, sizeof(value)) && !strcmp(value, "the-secret"));
    CHECK(config_value(rclone.c_str(), "gdrive", "token", value, sizeof(value)) && long_token == value);
    CHECK(config_value(rclone.c_str(), "gdrive", "client_id", value, sizeof(value)) && !strcmp(value, "id"));
    CHECK(config_value(rclone.c_str(), "dropbox", "client_secret", value, sizeof(value)) && !strcmp(value, "plain-secret"));
    CHECK(!config_value(rclone.c_str(), "dropbox", "token", value, sizeof(value)));
    CHECK(!config_value(rclone.c_str(), "gdrive", "token", value, 100)); /* too small for the opened value */
    write_file(rclone, "[dropbox]\nclient_secret = " + sealed_secret + "\n"); /* sealed for another service */
    CHECK(!config_value(rclone.c_str(), "dropbox", "client_secret", value, sizeof(value)));

    printf("PASS camera.ini encrypted secrets: opened on load, plaintext still accepted, bad values refused\n");
    return 0;
}
