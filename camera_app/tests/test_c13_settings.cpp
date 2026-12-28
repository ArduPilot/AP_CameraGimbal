/* The C13's own settings: defaults, ranges, ini keys and parameter names. Needs no hardware. */
#include "camera_app/config.h"
#include <assert.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static void load(struct ca_config *config, const char *ini, int expected)
{
    char path[] = "/tmp/camera-c13-XXXXXX";
    int fd = mkstemp(path);
    assert(fd >= 0);
    assert(write(fd, ini, strlen(ini)) == (ssize_t)strlen(ini));
    close(fd);
    char error[256] = "";
    ca_config_defaults(config);
    assert((ca_config_load(config, path, error, sizeof(error)) == 0) == (expected == 0));
    unlink(path);
}

static void check_range(const char *name, unsigned low, unsigned high, unsigned *field, struct ca_config *c)
{
    int index = ca_config_param_find(name);
    assert(index >= 0);
    assert(ca_config_param_assign(c, (size_t)index, low) == 0 && *field == low);
    assert(ca_config_param_assign(c, (size_t)index, high) == 0 && *field == high);
    assert(ca_config_param_assign(c, (size_t)index, low - 1) < 0 && *field == high);
    assert(ca_config_param_assign(c, (size_t)index, high + 1) < 0 && *field == high);
}

int main(void)
{
    struct ca_config c;
    ca_config_defaults(&c);
    // RGB live stream, RGB recording and thermal each have their own rate and bitrate
    assert(c.main_bitrate_kbps == 3072 && c.main_frame_rate == 15);
    assert(c.record_bitrate_kbps == 8192 && c.record_frame_rate == 30);
    assert(c.sub_bitrate_kbps == 768 && c.sub_frame_rate == 15);
    // the stock SkyDroid RTSP names
    assert(strcmp(c.main_alias, "stream=1") == 0 && strcmp(c.sub_alias, "stream=2") == 0);

    check_range("VIDEO_MAIN_FPS", 5, 30, &c.main_frame_rate, &c);
    check_range("REC_MAIN_FPS", 5, 30, &c.record_frame_rate, &c);
    check_range("VIDEO_SUB_FPS", 5, 30, &c.sub_frame_rate, &c);
    check_range("REC_MAIN_KBPS", 2000, 40000, &c.record_bitrate_kbps, &c);
    // the names before REC_ was qualified with the stream must be gone
    assert(ca_config_param_find("REC_KBPS") < 0 && ca_config_param_find("REC_FPS") < 0);

    struct ca_config loaded;
    load(&loaded, "[stream.main]\nframe_rate = 20\n[stream.sub]\nframe_rate = 10\n[recording]\nbitrate_kbps = 20000\nframe_rate = 24\n", 0);
    assert(loaded.main_frame_rate == 20 && loaded.sub_frame_rate == 10);
    assert(loaded.record_bitrate_kbps == 20000 && loaded.record_frame_rate == 24);
    load(&loaded, "[stream.sub]\nframe_rate = 31\n", -1);
    load(&loaded, "[recording]\nframe_rate = 4\n", -1);
    load(&loaded, "[recording]\nbitrate_kbps = 1999\n", -1);
    // settings left out of the file keep the C13 defaults
    load(&loaded, "[stream.main]\ncodec = h264\n", 0);
    assert(loaded.sub_frame_rate == 15 && loaded.record_frame_rate == 30 && strcmp(loaded.main_alias, "stream=1") == 0);
    // aliases may be cleared, and an '=' is not allowed in the other names that share the rule
    load(&loaded, "[stream.main]\nalias = \"\"\n", 0);
    assert(loaded.main_alias[0] == '\0');
    load(&loaded, "[support_proxy]\nhost = bad=host\n", -1);
    // a saved 1080p main stream loads as 720p, and cannot be selected again
    load(&loaded, "[stream.main]\nresolution = 1920x1080\n", 0);
    assert(loaded.main_resolution == CA_VIDEO_720P);
    load(&loaded, "[stream.main]\nresolution = 3840x2160\n", -1);
    int resolution = ca_config_param_find("VIDEO_MAIN_RES");
    assert(resolution >= 0 && ca_config_param_assign(&c, (size_t)resolution, CA_VIDEO_1080P) < 0);
    printf("C13 settings tests passed\n");
    return 0;
}
