// The C13's saved palette applies live, and its unread palette still answers.
// Unrelated server functions are discarded by --gc-sections.
#include "apcam/target.h"
#ifndef APCAM_LIDAR_MIN_CM
#define APCAM_LIDAR_MIN_CM 1
#define APCAM_LIDAR_MAX_CM 65535
#endif
#include "../src/protocol/mavlink_server.cpp"
#include <cassert>

// The camera, gimbal and log are not under test.
void ca_log(const char *, ...) {}
static char last_message[64];
void ca_binlog_message(const char *text) { snprintf(last_message, sizeof last_message, "%s", text); }
void ca_binlog_parameter(const char *, double, bool) {}
bool ca_backend_has_gimbal(const ca_backend *) { return false; }
int ca_backend_set_gimbal_rates(ca_backend *, float, float) { return 0; }
void ca_calibration_reload(const ca_config &) {}
int ca_media_configure(ca_media *, const ca_config *) { return 0; }
void ca_media_defer_autorecord(ca_media *) {}
int ca_media_get_thermal_gain(ca_media *, uint8_t *) { return -1; }
enum ca_media_lens ca_media_lens(const ca_media *) { return CA_MEDIA_LENS_WIDE; }
float ca_media_lens_zoom(const ca_media *, enum ca_media_lens) { return 1; }
bool ca_media_recording(const ca_media *) { return false; }
int ca_media_set_recording(ca_media *, bool) { return 0; }
void ca_media_survey_cancel(ca_media *) {}
bool ca_media_thermal_main(const ca_media *) { return false; }
void ca_support_mavlink_send(ca_support_mavlink *, const mavlink_message_t *) {}

static int module_palette = -1;
int ca_media_get_thermal_palette(ca_media *, uint8_t *value)
{
    if (module_palette < 0) { errno = EAGAIN; return -1; }
    *value = uint8_t(module_palette);
    return 0;
}

static int cached_palette = -1;
bool ca_media_cached_thermal_controls(ca_media *, uint8_t *, uint8_t *palette)
{
    if (cached_palette < 0) return false;
    *palette = uint8_t(cached_palette);
    return true;
}

static int sent_palette = -1;
int ca_media_set_thermal_palette(ca_media *, uint8_t value) { sent_palette = value; return 0; }

static int refused_palette = -1;
bool ca_media_thermal_palette_failed(ca_media *, uint8_t *value)
{
    if (refused_palette < 0) return false;
    *value = uint8_t(refused_palette);
    refused_palette = -1;
    return true;
}

// Save the palette as the web page does, and have the running app pick it up.
static void test_web_save()
{
    char path[] = "/tmp/c13-palette-XXXXXX";
    const int fd = mkstemp(path);
    assert(fd >= 0 && close(fd) == 0);
    static ca_mavlink_server server{};
    ca_config_defaults(&server.settings);
    server.parameters = server.settings;
    server.config_path = path;
    snprintf(server.config_status_path, sizeof(server.config_status_path), "%s.status", path);
    ca_config desired = server.settings;
    const size_t index = size_t(ca_config_param_find("THERMAL_PALETTE"));
    assert(ca_config_param_save(&desired, path, index, CA_PALETTE_RAINBOW) == 0);
    reload_config(&server, 1000);
    assert(sent_palette == CA_PALETTE_RAINBOW && server.settings.thermal_palette == CA_PALETTE_RAINBOW);
    assert(strstr(server.config_last_status, " applied"));
    // Saved again after the module refused it, it is sent again, but only once.
    refused_palette = CA_PALETTE_RAINBOW;
    report_palette_failure(&server);
    for (const int expected : {int(CA_PALETTE_RAINBOW), -1}) {
        sent_palette = -1;
        assert(ca_config_param_save(&desired, path, index, CA_PALETTE_RAINBOW) == 0);
        server.config_seen = false;
        server.config_check_ms = 0;
        reload_config(&server, 1000);
        assert(sent_palette == expected);
    }
    unlink(server.config_status_path);
    unlink(path);
}

// A change the module refused is announced, and sending the same value tries it again.
static void test_failed_change()
{
    char path[] = "/tmp/c13-palette-XXXXXX";
    const int fd = mkstemp(path);
    assert(fd >= 0 && close(fd) == 0);
    static ca_mavlink_server server{};
    ca_config_defaults(&server.settings);
    server.parameters = server.settings;
    server.config_path = path;
    const size_t index = size_t(ca_config_param_find("THERMAL_PALETTE"));
    assert(apply_camera_config(&server, index, CA_PALETTE_IRONBOW) == 0 && sent_palette == CA_PALETTE_IRONBOW);
    report_palette_failure(&server);
    assert(!strstr(last_message, "not set"));
    // Without a failure, the saved value does not undo a live choice.
    sent_palette = -1;
    assert(apply_camera_config(&server, index, CA_PALETTE_IRONBOW) == 0 && sent_palette == -1);
    refused_palette = CA_PALETTE_IRONBOW;
    report_palette_failure(&server);
    assert(!strcmp(last_message, "Thermal palette not set: ironbow"));
    assert(apply_camera_config(&server, index, CA_PALETTE_IRONBOW) == 0 && sent_palette == CA_PALETTE_IRONBOW);
    sent_palette = -1;
    assert(apply_camera_config(&server, index, CA_PALETTE_IRONBOW) == 0 && sent_palette == -1);
    // A refused live choice does not bring back the saved one.
    refused_palette = CA_PALETTE_RAINBOW;
    report_palette_failure(&server);
    assert(!strcmp(last_message, "Thermal palette not set: rainbow"));
    assert(apply_camera_config(&server, index, CA_PALETTE_IRONBOW) == 0 && sent_palette == -1);
    unlink(path);
}

int main()
{
    static_assert(APCAM_TARGET == APCAM_TARGET_C13 && !APCAM_HAVE_THERMAL, "build this for the C13");
    const int saved = ca_config_param_find("THERMAL_PALETTE");
    assert(saved >= 0 && live_config_parameter(size_t(saved)));

    static ca_mavlink_server server{};
    server.settings.thermal_palette = CA_PALETTE_IRONBOW;
    ca_camera_parameter p;
    const int index = ca_camera_param_find("CAM_PALETTE");
    assert(index >= 0 && ca_camera_param_info(size_t(index), &p));
    double value = -1;
    assert(camera_parameter_get(&server, &p, &value) && value == CA_PALETTE_IRONBOW);
    // While a change is under way the last known value answers.
    cached_palette = CA_PALETTE_RAINBOW;
    assert(camera_parameter_get(&server, &p, &value) && value == CA_PALETTE_RAINBOW);
    module_palette = CA_PALETTE_BLACK_HOT;
    assert(camera_parameter_get(&server, &p, &value) && value == CA_PALETTE_BLACK_HOT);
    test_web_save();
    test_failed_change();
    puts("PASS C13 palette applies live, always answers and reports a failed change");
}
