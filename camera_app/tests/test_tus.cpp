/* Exercises the tus backend against tests/test_tus.py's fake file server.
 * Usage: test_tus <port> <ca.pem> <scratch dir> */
#include "camera_app/https.h"
#include "camera_app/upload_backend.h"
#include "../src/upload/upload_util.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <thread>
#include <sys/stat.h>
#include <fcntl.h>
#include <time.h>
#include <unistd.h>

static int failures;
#define CHECK(cond) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #cond); } } while (0)

static unsigned g_port;
static const char *g_ca;
static std::string g_dir;

static double now_s()
{
    timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec / 1e9;
}

static std::string control(const char *query)
{
    char error[200], body[16384];
    ca_https_options o = {};
    o.ca_file = g_ca;
    ca_https *c = ca_https_connect("localhost", g_port, &o, error, sizeof(error));
    CHECK(c != NULL);
    if (!c) return "";
    char path[256];
    snprintf(path, sizeof(path), "/__control?%s", query);
    ca_https_req q = {};
    q.method = "GET"; q.path = path; q.fd = -1;
    ca_https_response r = {};
    r.body = body; r.body_capacity = sizeof(body);
    const int rc = ca_https_request(c, &q, &r, error, sizeof(error));
    ca_https_close(c);
    CHECK(rc == CA_HTTPS_OK && r.status == 200 && !r.truncated);
    return rc == CA_HTTPS_OK && r.status == 200 && !r.truncated ? body : "";
}

static void write_file(const std::string &path, const std::string &data)
{
    FILE *f = fopen(path.c_str(), "wb");
    fwrite(data.data(), 1, data.size(), f);
    fclose(f);
}

/* An independent SHA-256 (python's hashlib). */
static std::string sha256_of(const std::string &path)
{
    const std::string command =
        "python3 -c \"import hashlib,sys;print(hashlib.sha256(open(sys.argv[1],'rb').read()).hexdigest())\" '" + path + "'";
    FILE *p = popen(command.c_str(), "r");
    char hex[80] = "";
    if (p) { if (fscanf(p, "%64s", hex) != 1) hex[0] = 0; pclose(p); }
    return hex;
}

static ca_upload_target target(const std::atomic<bool> *stop, const char *credentials)
{
    ca_upload_target t = {};
    t.service = "tus";
    t.credentials_path = credentials;
    t.credentials_section = "tus";
    t.root_folder = "Plane1";
    t.ca_file = g_ca;
    t.stop = stop;
    t.api_host = "localhost"; /* tests: the real address in the file is not used */
    t.api_port = g_port;
    return t;
}

struct Seen { uint64_t last = 0; bool backwards = false; };
static void on_progress(void *user, uint64_t sent)
{
    Seen *s = (Seen *)user;
    if (sent < s->last) s->backwards = true;
    s->last = sent;
}

static bool listed(const std::string &listing, const std::string &line)
{
    return listing.find(line) != std::string::npos;
}

int main(int argc, char **argv)
{
    if (argc != 4) return 2;
    g_port = (unsigned)atoi(argv[1]);
    g_ca = argv[2];
    g_dir = argv[3];
    char error[200] = "";
    std::atomic<bool> stop(false);

    {   /* A long "detail" must not leave an unterminated string, and one read of the file gives one set of values. */
        char small[10];
        memset(small, 'x', sizeof(small));
        CHECK(!json_string("{\"detail\":\"0123456789abcdef\"}", "detail", small, sizeof(small)) && small[0] == '\0');
        memset(small, 'x', sizeof(small));
        CHECK(!json_string("{\"detail\":\"abc", "detail", small, sizeof(small)) && small[0] == '\0');
        const std::string conf = g_dir + "/values.conf";
        write_file(conf, "[a]\nurl = https://one\ntoken = t1\n[b]\nurl = https://two\ntoken = t2\ntus_path = /0123456789\n");
        char url[40] = "", token[40] = "", path[8] = "";
        const char *keys[3] = {"url", "token", "tus_path"};
        char *outs[3] = {url, token, path};
        const size_t sizes[3] = {sizeof(url), sizeof(token), sizeof(path)};
        int found[3];
        CHECK(config_values(conf.c_str(), "b", 3, keys, outs, sizes, found) && found[0] == 1 && found[1] == 1 && found[2] == -1);
        CHECK(!strcmp(url, "https://two") && !strcmp(token, "t2"));
        write_file(conf, "[a]\nurl = https://wrong\n  [b]\n  url\t=\thttps://three\n\ttoken = t3\n");
        CHECK(config_values(conf.c_str(), "b", 2, keys, outs, sizes, found) && found[0] == 1 && !strcmp(url, "https://three") && !strcmp(token, "t3"));
        /* A directory opens for reading on Linux, but fgets fails. */
        bool missing;
        CHECK(!config_values(g_dir.c_str(), "b", 3, keys, outs, sizes, found, &missing) && !missing);
        CHECK(!config_values("/nonexistent/rclone.conf", "b", 3, keys, outs, sizes, found, &missing) && missing);
    }

    const std::string credentials = g_dir + "/rclone.conf", bad_token = g_dir + "/bad.conf", no_stat = g_dir + "/nostat.conf",
                      prefixed = g_dir + "/prefixed.conf", http_only = g_dir + "/http.conf", no_token = g_dir + "/notoken.conf";
    write_file(credentials, "[gdrive]\nclient_id = google\n\n \t[ tus ]\ntype = tus\nurl = https://files.example.org\ntoken = apfs_testtoken\n");
    write_file(bad_token, "[tus]\nurl = https://files.example.org\ntoken = apfs_revoked\n");
    write_file(no_stat, "[tus]\nurl = https://files.example.org\ntoken = apfs_testtoken\nstat_path =\n");
    write_file(prefixed, "[tus]\nurl = https://files.example.org:8443/fs/\ntoken = apfs_testtoken\ntus_path = /custom/uploads\nstat_path = /api/v1/files/\n");
    write_file(http_only, "[tus]\nurl = http://files.example.org\ntoken = apfs_testtoken\n");
    write_file(no_token, "[tus]\nurl = https://files.example.org\n");

    /* no credentials, no backend; an address that is not https is refused */
    ca_upload_target t = target(&stop, "/nonexistent/rclone.conf");
    CHECK(ca_upload_backend_create(&t, error, sizeof(error)) == NULL && strstr(error, "file server address and token"));
    t = target(&stop, g_dir.c_str());
    CHECK(ca_upload_backend_create(&t, error, sizeof(error)) == NULL && strstr(error, "settings unreadable"));
    t = target(&stop, no_token.c_str());
    CHECK(ca_upload_backend_create(&t, error, sizeof(error)) == NULL);
    t = target(&stop, http_only.c_str());
    CHECK(ca_upload_backend_create(&t, error, sizeof(error)) == NULL && strstr(error, "https://"));
    t = target(&stop, credentials.c_str());
    t.credentials_section = "other";
    CHECK(ca_upload_backend_create(&t, error, sizeof(error)) == NULL);
    t.credentials_section = "tus";
    APC_UploadBackend *tus = ca_upload_backend_create(&t, error, sizeof(error));
    if (!tus) { fprintf(stderr, "FAIL create: %s\n", error); return 1; }

    /* a new file, the same file again, then a changed one */
    const std::string photo = g_dir + "/a.jpg";
    write_file(photo, std::string(70000, 'a'));
    /* When the server is unavailable the recording is not read, even across a failed request's retries. */
    const timespec times[2] = {{1, 0}, {2, 0}};
    CHECK(utimensat(AT_FDCWD, photo.c_str(), times, 0) == 0);
    control("error500=4");
    CHECK(tus->put("photos", "a.jpg", photo.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_FAILED);
    struct stat info;
    CHECK(stat(photo.c_str(), &info) == 0 && info.st_atim.tv_sec == 1);
    CHECK(control("pending=1") == "0");
    Seen seen;
    CHECK(tus->put("photos", "a.jpg", photo.c_str(), on_progress, &seen, error, sizeof(error)) == CA_PUT_UPLOADED);
    CHECK(seen.last == 70000 && !seen.backwards);
    CHECK(control("state=1") == "Plane1/photos/a.jpg|70000|" + sha256_of(photo));
    CHECK(tus->put("photos", "a.jpg", photo.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_SKIPPED);
    control("echo_size=70000");
    for (int mode : {1, 2, 3, 5, 6}) {
        control(("lookup_reply=" + std::to_string(mode)).c_str());
        CHECK(tus->put("photos", "a.jpg", photo.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_FAILED);
        CHECK(strstr(error, "not understood"));
    }
    control("lookup_reply=4");
    CHECK(tus->put("photos", "a.jpg", photo.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_SKIPPED);
    control("lookup_reply=0");
    CHECK(control("counts=1") == "stats=9 creates=1");
    write_file(photo, std::string(5000, 'b'));
    CHECK(tus->put("photos", "a.jpg", photo.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);

    /* nested folders, names that need escaping (quotes, spaces, a non-ASCII letter), and an empty file */
    const std::string odd = g_dir + "/caf\xc3\xa9 \"x\" & y.mp4";
    write_file(odd, "video");
    CHECK(tus->put("recordings/2026/day 1", "caf\xc3\xa9 \"x\" & y.mp4", odd.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);
    CHECK(tus->put("recordings/2026/day 1", "caf\xc3\xa9 \"x\" & y.mp4", odd.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_SKIPPED);
    const std::string empty = g_dir + "/empty.txt";
    write_file(empty, "");
    CHECK(tus->put("", "empty.txt", empty.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);
    CHECK(tus->put("", "empty.txt", empty.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_SKIPPED);
    {   /* an empty file must not replace one that has content */
        const std::string full = g_dir + "/full.txt";
        write_file(full, "content");
        CHECK(tus->put("", "keepme.txt", full.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);
        CHECK(tus->put("", "keepme.txt", empty.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_LEFT);
        CHECK(listed(control("state=1"), "Plane1/keepme.txt|7|" + sha256_of(full)));
    }
    const std::string listing = control("state=1");
    CHECK(listed(listing, "Plane1/recordings/2026/day 1/caf\xc3\xa9 \"x\" & y.mp4|5|"));
    CHECK(listed(listing, "Plane1/empty.txt|0|"));

    /* a big file goes up in several chunks */
    const std::string big = g_dir + "/big.mp4";
    std::string data(9 * 1024 * 1024 + 123, 0);
    for (size_t i = 0; i < data.size(); i++) data[i] = (char)((i * 2654435761u) >> 13);
    write_file(big, data);
    seen = Seen();
    CHECK(tus->put("recordings", "big.mp4", big.c_str(), on_progress, &seen, error, sizeof(error)) == CA_PUT_UPLOADED);
    CHECK(seen.last == data.size() && !seen.backwards);
    CHECK(listed(control("state=1"), "Plane1/recordings/big.mp4|" + std::to_string(data.size()) + "|" + sha256_of(big)));

    /* a chunk applied by the server but never acknowledged: HEAD says where it is, and the upload goes on from there */
    const std::string big2 = g_dir + "/big2.mp4";
    data[100] ^= 1;
    write_file(big2, data);
    control("drop_after=1");
    double start = now_s();
    CHECK(tus->put("recordings", "big2.mp4", big2.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);
    CHECK(control("pending=1") == "0"); /* the fault happened, so this tested a retry */
    CHECK(now_s() - start < 15);
    CHECK(listed(control("state=1"), "Plane1/recordings/big2.mp4|" + std::to_string(data.size()) + "|" + sha256_of(big2)));

    CHECK(control("counts=1").find("creates=") != std::string::npos);

    /* a chunk lost on the way, so the server has nothing of it */
    const std::string big3 = g_dir + "/big3.mp4";
    data[200] ^= 1;
    write_file(big3, data);
    control("drop_before=1");
    CHECK(tus->put("recordings", "big3.mp4", big3.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);
    CHECK(control("pending=1") == "0"); /* the fault happened, so this tested a retry */
    CHECK(listed(control("state=1"), "Plane1/recordings/big3.mp4|" + std::to_string(data.size()) + "|" + sha256_of(big3)));

    /* the session expires part way: the upload starts again */
    const std::string big4 = g_dir + "/big4.mp4";
    data[300] ^= 1;
    write_file(big4, data);
    control("expire=1");
    CHECK(tus->put("recordings", "big4.mp4", big4.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);
    CHECK(control("pending=1") == "0"); /* the fault happened, so this tested a retry */
    CHECK(listed(control("state=1"), "Plane1/recordings/big4.mp4|" + std::to_string(data.size()) + "|" + sha256_of(big4)));

    /* the server reports a digest mismatch (a corrupted chunk) and drops the session: it starts again and succeeds */
    const std::string corrupt = g_dir + "/corrupt.jpg";
    write_file(corrupt, "will be damaged once");
    control("corrupt=1");
    CHECK(tus->put("photos", "corrupt.jpg", corrupt.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);
    CHECK(control("pending=1") == "0"); /* the fault happened, so this tested a retry */
    CHECK(listed(control("state=1"), "Plane1/photos/corrupt.jpg|20|" + sha256_of(corrupt)));

    /* the last chunk is stored but the answer is lost: the file is found there, so it counts as uploaded */
    const std::string lost = g_dir + "/lost.jpg";
    write_file(lost, "stored, answer lost");
    control("drop_final=1");
    CHECK(tus->put("photos", "lost.jpg", lost.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);
    CHECK(control("pending=1") == "0"); /* the fault happened, so this tested a retry */
    CHECK(listed(control("state=1"), "Plane1/photos/lost.jpg|19|"));

    /* server errors and rate limits are retried */
    const std::string retry = g_dir + "/retry.jpg";
    write_file(retry, "retry me");
    control("error500=2");
    CHECK(tus->put("photos", "retry.jpg", retry.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);
    CHECK(control("pending=1") == "0"); /* the fault happened, so this tested a retry */
    const std::string retry_chunk = g_dir + "/retry_chunk.jpg";
    write_file(retry_chunk, "a chunk gets a 500");
    control("error500_patch=1");
    CHECK(tus->put("photos", "retry_chunk.jpg", retry_chunk.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);
    CHECK(control("pending=1") == "0"); /* the fault happened, so this tested a retry */
    control("ratelimit=1");
    start = now_s();
    const std::string limited = g_dir + "/limited.jpg";
    write_file(limited, "rate limited");
    CHECK(tus->put("photos", "limited.jpg", limited.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);
    CHECK(control("pending=1") == "0"); /* the fault happened, so this tested a retry */
    CHECK(now_s() - start >= 0.9 && now_s() - start < 10); /* it waited for Retry-After */

    /* a file type the server will not take is rejected, and the next file goes */
    const std::string exe = g_dir + "/setup.exe";
    write_file(exe, "MZ");
    CHECK(tus->put("photos", "setup.exe", exe.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_REJECTED);
    CHECK(strstr(error, "not accepted") != NULL);
    CHECK(tus->put("photos", "after.jpg", photo.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);

    /* a file that is not there, and a name that cannot be sent */
    CHECK(tus->put("photos", "gone.jpg", (g_dir + "/gone.jpg").c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_REJECTED);
    CHECK(tus->put("photos", std::string(300, 'n').c_str(), photo.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_REJECTED);
    CHECK(strstr(error, "too long") != NULL);

    /* stop interrupts a slow upload */
    tus->set_bandwidth(8);
    std::thread stopper([&] { usleep(1500000); stop = true; });
    start = now_s();
    CHECK(tus->put("recordings", "slow.mp4", big.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_STOPPED);
    CHECK(now_s() - start < 5);
    stopper.join();
    delete tus;
    stop = false;
    control("reset=1");

    /* a server that repeats an X-File-Id on every answer must not make the first chunk look like the whole file */
    control("reset=1");
    control("echo_id=1");
    t = target(&stop, credentials.c_str());
    tus = ca_upload_backend_create(&t, error, sizeof(error));
    CHECK(tus != NULL);
    if (tus) {
        const std::string echo = g_dir + "/echo.mp4";
        write_file(echo, std::string(9 * 1024 * 1024 + 123, 'e'));
        CHECK(tus->put("recordings", "echo.mp4", echo.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);
        CHECK(listed(control("state=1"), "Plane1/recordings/echo.mp4|" + std::to_string(9 * 1024 * 1024 + 123) + "|" + sha256_of(echo)));
        delete tus;
    }
    control("reset=1");

    /* a refused token is a failure to fix in the settings, not a retry loop */
    t = target(&stop, bad_token.c_str());
    tus = ca_upload_backend_create(&t, error, sizeof(error));
    CHECK(tus != NULL);
    if (tus) {
        start = now_s();
        CHECK(tus->put("photos", "a.jpg", photo.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_FAILED);
        CHECK(strstr(error, "refused the token") != NULL);
        CHECK(now_s() - start < 2);
        delete tus;
    }

    /* With the lookup turned off, an unsupported OPTIONS is harmless and no file lookup is made. */
    control("reset=1");
    control("options_unsupported=1");
    t = target(&stop, no_stat.c_str());
    tus = ca_upload_backend_create(&t, error, sizeof(error));
    CHECK(tus != NULL);
    if (tus) {
        CHECK(tus->put("photos", "a.jpg", photo.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);
        CHECK(tus->put("photos", "a.jpg", photo.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);
        CHECK(control("counts=1") == "stats=0 creates=2");
        delete tus;
    }

    /* a plain tus server: a relative Location, no X-File-Id, HEAD answered with 204 and no lookup of files */
    control("reset=1");
    control("relative=1");
    control("plain=1");
    t = target(&stop, no_stat.c_str());
    tus = ca_upload_backend_create(&t, error, sizeof(error));
    CHECK(tus != NULL);
    if (tus) {
        const std::string plain = g_dir + "/plain.bin";
        write_file(plain, std::string(5 * 1024 * 1024, 'p'));
        CHECK(tus->put("photos", "plain.bin", plain.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);
        CHECK(listed(control("state=1"), "Plane1/photos/plain.bin|" + std::to_string(5 * 1024 * 1024) + "|"));
        for (int form = 2; form <= 3; form++) {  /* "./uploads/<id>" and "../v1/uploads/<id>" */
            control(("relative=" + std::to_string(form)).c_str());
            const std::string name = "rel" + std::to_string(form) + ".bin";
            CHECK(tus->put("photos", name.c_str(), plain.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);
            CHECK(listed(control("state=1"), "Plane1/photos/" + name + "|"));
        }
        control("relative=4");
        CHECK(tus->put("photos", "dot.bin", plain.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);
        for (int form = 5; form <= 6; form++) {  /* terminal "." and ".." keep the trailing slash */
            control(("relative=" + std::to_string(form)).c_str());
            const std::string name = "rel" + std::to_string(form) + ".bin";
            CHECK(tus->put("photos", name.c_str(), plain.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);
            CHECK(listed(control("state=1"), "Plane1/photos/" + name + "|"));
        }
        control("relative=9"); /* an upload address on another server: the token is not sent there */
        CHECK(tus->put("photos", "foreign.bin", plain.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_FAILED && strstr(error, "another server"));
        control("relative=1");
        control("drop_after=1"); /* the first chunk is applied but unanswered: HEAD says 204 with the offset */
        write_file(plain, std::string(9 * 1024 * 1024, 'q'));
        CHECK(tus->put("photos", "plain2.bin", plain.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);
    CHECK(control("pending=1") == "0"); /* the fault happened, so this tested a retry */
        CHECK(listed(control("state=1"), "Plane1/photos/plain2.bin|" + std::to_string(9 * 1024 * 1024) + "|"));
        delete tus;
    }
    control("reset=1");

    /* a server that says more is stored than this client has sent is not believed: the file is not reported uploaded */
    control("reset=1");
    t = target(&stop, no_stat.c_str());
    tus = ca_upload_backend_create(&t, error, sizeof(error));
    CHECK(tus != NULL);
    if (tus) {
        const std::string liar = g_dir + "/liar.bin";
        write_file(liar, std::string(9 * 1024 * 1024, 'l'));
        control("drop_after=1");
        control("head_lie=1");
        CHECK(tus->put("photos", "liar.bin", liar.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_FAILED);
        CHECK(strstr(error, "unusable upload offset") != NULL);
        delete tus;
    }
    control("reset=1");

    /* a server that echoes the Authorization header in its error must not put the token in the message, and a token
     * made of the masking character must not hang the masking */
    {
        const std::string stars = g_dir + "/stars.conf";
        write_file(stars, "[tus]\nurl = https://files.example.org\ntoken = ***\n");
        control("echo_auth=1");
        t = target(&stop, bad_token.c_str());
        tus = ca_upload_backend_create(&t, error, sizeof(error));
        CHECK(tus != NULL);
        if (tus) {
            CHECK(tus->put("photos", "a.jpg", photo.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_FAILED);
            CHECK(strstr(error, "apfs_revoked") == NULL);
            delete tus;
        }
        t = target(&stop, stars.c_str());
        tus = ca_upload_backend_create(&t, error, sizeof(error));
        CHECK(tus != NULL);
        if (tus) {
            CHECK(tus->put("photos", "a.jpg", photo.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_FAILED);
            delete tus;
        }
        control("reset=1");
    }

    /* a path with a space cannot go into the request line */
    {
        const std::string spaced = g_dir + "/spaced.conf";
        write_file(spaced, "[tus]\nurl = https://files.example.org\ntoken = apfs_testtoken\ntus_path = /api/v1/up loads\n");
        t = target(&stop, spaced.c_str());
        CHECK(ca_upload_backend_create(&t, error, sizeof(error)) == NULL && strstr(error, "tus_path"));
    }

    /* a port and a path prefix in the address, and another place to create uploads */
    control("reset=1");
    t = target(&stop, prefixed.c_str());
    tus = ca_upload_backend_create(&t, error, sizeof(error));
    CHECK(tus != NULL);
    if (tus) {
        CHECK(tus->put("photos", "p.jpg", photo.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_UPLOADED);
        CHECK(listed(control("state=1"), "Plane1/photos/p.jpg|5000|"));
        CHECK(tus->put("photos", "p.jpg", photo.c_str(), NULL, NULL, error, sizeof(error)) == CA_PUT_SKIPPED);
        delete tus;
    }

    if (failures) { fprintf(stderr, "%d failures\n", failures); return 1; }
    printf("PASS tus backend\n");
    return 0;
}
