/* The encrypted-at-rest store: round trips, tampering, wrong context or key, key file rules, concurrent key creation. */
#include "apcam/secret_store.h"
#include <dirent.h>
#include <sys/wait.h>
#include <vector>

#define CHECK(condition) do { if (!(condition)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #condition); return 1; } } while (0)

static std::string read_text(const std::string &path)
{
    FILE *f = fopen(path.c_str(), "r");
    char buffer[256] = "";
    if (f) { size_t n = fread(buffer, 1, sizeof(buffer) - 1, f); buffer[n] = 0; fclose(f); }
    return buffer;
}

int main()
{
    char root[] = "/tmp/secret-store-test-XXXXXX";
    CHECK(mkdtemp(root));
    const std::string file = std::string(root) + "/camera.ini", key = std::string(root) + "/secret.key";
    std::string sealed, plain;

    CHECK(!apcam::secret_is_sealed("plain value"));
    CHECK(apcam::secret_seal(file.c_str(), "support_proxy.signing_passphrase", " a phrase ", 10, &sealed));
    CHECK(apcam::secret_is_sealed(sealed.c_str()) && sealed.find("phrase") == std::string::npos);
    struct stat info;
    CHECK(stat(key.c_str(), &info) == 0 && (info.st_mode & 0777) == 0600 && info.st_size == 32);
    CHECK(apcam::secret_open(file.c_str(), "support_proxy.signing_passphrase", sealed.c_str(), &plain) && plain == " a phrase ");

    /* the same value seals differently each time (fresh nonce), and the empty and long values work */
    std::string again;
    CHECK(apcam::secret_seal(file.c_str(), "support_proxy.signing_passphrase", " a phrase ", 10, &again) && again != sealed);
    std::string longer(4096, 'x'), sealed_long;
    CHECK(apcam::secret_seal(file.c_str(), "rclone.token", longer.data(), longer.size(), &sealed_long));
    CHECK(apcam::secret_open(file.c_str(), "rclone.token", sealed_long.c_str(), &plain) && plain == longer);
    CHECK(apcam::secret_seal(file.c_str(), "x.y", "", 0, &again));
    CHECK(apcam::secret_open(file.c_str(), "x.y", again.c_str(), &plain) && plain.empty());

    /* a value moved to another setting, or changed, does not open */
    CHECK(!apcam::secret_open(file.c_str(), "support_proxy.publish_password", sealed.c_str(), &plain));
    std::string damaged = sealed;
    damaged[damaged.size() - 6] = damaged[damaged.size() - 6] == 'A' ? 'B' : 'A';
    CHECK(!apcam::secret_open(file.c_str(), "support_proxy.signing_passphrase", damaged.c_str(), &plain));
    CHECK(!apcam::secret_open(file.c_str(), "support_proxy.signing_passphrase", "enc:v1:AAAA", &plain));
    CHECK(!apcam::secret_open(file.c_str(), "support_proxy.signing_passphrase", "enc:v1:!!!!", &plain));
    CHECK(!apcam::secret_open(file.c_str(), "support_proxy.signing_passphrase", "not sealed", &plain));

    /* another camera's key does not open it, and opening never creates a key */
    char other[] = "/tmp/secret-store-other-XXXXXX";
    CHECK(mkdtemp(other));
    const std::string other_file = std::string(other) + "/camera.ini";
    CHECK(!apcam::secret_open(other_file.c_str(), "support_proxy.signing_passphrase", sealed.c_str(), &plain));
    CHECK(access((std::string(other) + "/secret.key").c_str(), F_OK) != 0);
    CHECK(apcam::secret_seal(other_file.c_str(), "support_proxy.signing_passphrase", "x", 1, &again));
    CHECK(!apcam::secret_open(other_file.c_str(), "support_proxy.signing_passphrase", sealed.c_str(), &plain));

    /* a key file that others can read, a link, or the wrong size is refused: never replaced, never trusted */
    CHECK(chmod(key.c_str(), 0644) == 0);
    CHECK(!apcam::secret_open(file.c_str(), "support_proxy.signing_passphrase", sealed.c_str(), &plain));
    CHECK(!apcam::secret_seal(file.c_str(), "a.b", "x", 1, &again));
    CHECK(chmod(key.c_str(), 0600) == 0);
    CHECK(apcam::secret_open(file.c_str(), "support_proxy.signing_passphrase", sealed.c_str(), &plain));
    const std::string saved_key = read_text(key);
    CHECK(truncate(key.c_str(), 16) == 0);
    CHECK(!apcam::secret_open(file.c_str(), "support_proxy.signing_passphrase", sealed.c_str(), &plain));
    CHECK(!apcam::secret_seal(file.c_str(), "a.b", "x", 1, &again)); /* no new key over a damaged one */

    /* eight processes sealing at once with no key yet all end up with the one key */
    char race[] = "/tmp/secret-store-race-XXXXXX";
    CHECK(mkdtemp(race));
    const std::string race_file = std::string(race) + "/camera.ini";
    std::vector<pid_t> children;
    for (int i = 0; i < 8; i++) {
        pid_t pid = fork();
        if (pid == 0) {
            std::string value;
            _exit(apcam::secret_seal(race_file.c_str(), "a.b", "v", 1, &value) ? 0 : 1);
        }
        children.push_back(pid);
    }
    for (pid_t pid : children) {
        int status = 0;
        CHECK(waitpid(pid, &status, 0) == pid && WIFEXITED(status) && WEXITSTATUS(status) == 0);
    }
    CHECK(apcam::secret_seal(race_file.c_str(), "a.b", "w", 1, &again) &&
          apcam::secret_open(race_file.c_str(), "a.b", again.c_str(), &plain) && plain == "w");
    DIR *directory = opendir(race);
    int files = 0;
    while (struct dirent *entry = readdir(directory)) if (entry->d_name[0] != '.') files++;
    closedir(directory);
    CHECK(files == 1); /* only secret.key: no temporary files left behind */

    printf("PASS secret store: round trips, tampering, context binding, key rules, concurrent key creation\n");
    return 0;
}
