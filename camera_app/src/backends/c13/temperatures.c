// Query and control the WN2640 with the C13's installed infrared SDK.
// This short-lived process owns its handles and file descriptors for one request.
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <unistd.h>

#ifndef THERMAL_BUS
#define THERMAL_BUS "/dev/i2c-1"
#endif

struct frame_extrema {
    float maximum_c, minimum_c;
    uint16_t maximum_x, maximum_y, minimum_x, minimum_y;
};

struct digital_output {
    uint32_t enabled, format, rate, reserved;
};

static int start_video(void *lib, void *commands)
{
    int (*get_output)(void *, struct digital_output *) = dlsym(lib, "adv_digital_video_output_get");
    int (*set_output)(void *, struct digital_output) = dlsym(lib, "adv_digital_video_output_set");
    int (*get_yuv)(void *, uint32_t *) = dlsym(lib, "adv_yuv_format_get");
    int (*set_yuv)(void *, uint32_t) = dlsym(lib, "adv_yuv_format_set");
    struct digital_output output = {0};
    if (!get_output || !set_output || !get_yuv || !set_yuv)
        return 1;
    int rc = get_output(commands, &output);
    if (rc) { fprintf(stderr, "thermal output query failed: %d\n", rc); return 1; }
    if (output.enabled != 1 || output.format != 1 || output.rate != 30) {
        output.enabled = 1;
        output.format = 1;
        output.rate = 30;
        rc = set_output(commands, output);
        if (rc) { fprintf(stderr, "thermal output enable failed: %d\n", rc); return 1; }
        sleep(1);
    }
    for (unsigned attempt = 0; attempt < 10; ++attempt) {
        uint32_t yuv = 0;
        rc = get_yuv(commands, &yuv);
        if (!rc) {
            if (yuv == 2) return 0;
            if (set_yuv(commands, 2)) return 1;
        }
        usleep(200000);
    }
    fprintf(stderr, "thermal YUV readback failed: %d\n", rc);
    return 1;
}

// Selects the module's palette if value is not NULL, then prints the one in use.
static int palette(void *lib, void *commands, const char *value)
{
    int (*get)(void *, int *) = dlsym(lib, "basic_palette_idx_get");
    int (*set)(void *, int) = dlsym(lib, "basic_palette_idx_set");
    int current = -1;
    if (!get || !set || get(commands, &current)) return 1;
    if (value) {
        char *end;
        errno = 0;
        const long wanted = strtol(value, &end, 10);
        if (errno || end == value || *end || wanted < 0 || wanted > 11 || wanted == 1) {
            fprintf(stderr, "thermal palette must be 0 or 2 to 11\n");
            return 2;
        }
        if (current != wanted && set(commands, (int)wanted)) return 1;
        for (unsigned attempt = 0; current != wanted && attempt < 5; ++attempt) {
            usleep(50000);
            if (get(commands, &current)) return 1;
        }
        if (current != wanted) {
            fprintf(stderr, "thermal palette is %d after setting %ld\n", current, wanted);
            return 1;
        }
    }
    printf("%d\n", current);
    return 0;
}

int main(int argc, char **argv)
{
    const bool video = argc == 2 && !strcmp(argv[1], "--start-video");
    const bool colours = (argc == 2 || argc == 3) && !strcmp(argv[1], "--palette");
    if (argc != 1 && !video && !colours) return 2;
    // One process at a time: a command is several I2C transfers.
    const int lock = open(THERMAL_BUS, O_RDONLY | O_CLOEXEC);
    int locked = -1;
    if (lock >= 0) while ((locked = flock(lock, LOCK_EX)) && errno == EINTR) {}
    if (locked) { perror("thermal bus lock"); return 1; }
    void *cam = dlopen("libircam.so", RTLD_NOW | RTLD_GLOBAL);
    void *bus = dlopen("libiri2c.so", RTLD_NOW | RTLD_GLOBAL);
    void *cmd = dlopen("libircmd.so", RTLD_NOW);
    if (!cam || !bus || !cmd) return 1;
    int (*make_control)(void **) = dlsym(cam, "ir_control_handle_create");
    void *(*make_bus)(void *) = dlsym(bus, "iri2c_handle_create");
    int (*open_bus)(void *, const char *) = dlsym(bus, "iri2c_device_open");
    void *(*make_command)(void *) = dlsym(cmd, "ircmd_create_handle");
    int (*read_extrema)(void *, struct frame_extrema *) = dlsym(cmd, "basic_frame_temp_info_get");
    if (!make_control || !make_bus || !open_bus || !make_command || !read_extrema) return 1;
    void *control = NULL;
    if (make_control(&control) || !control) return 1;
    void *transport = make_bus(control);
    if (!transport || open_bus(transport, THERMAL_BUS) != 0) return 1;
    void *commands = make_command(control);
    if (!commands) return 1;
    if (video) return start_video(cmd, commands);
    if (colours) return palette(cmd, commands, argc == 3 ? argv[2] : NULL);
    struct frame_extrema v = {.maximum_c = NAN, .minimum_c = NAN};
    if (read_extrema(commands, &v) != 0 ||
        !isfinite(v.minimum_c) || !isfinite(v.maximum_c) || v.minimum_c <= -273.15f ||
        v.maximum_c < v.minimum_c ||
        v.maximum_x >= 640 || v.minimum_x >= 640 || v.maximum_y >= 512 || v.minimum_y >= 512)
        return 1;
    printf("{\"minimum_c\":%.2f,\"minimum_x\":%u,\"minimum_y\":%u,"
           "\"maximum_c\":%.2f,\"maximum_x\":%u,\"maximum_y\":%u}\n",
           (double)v.minimum_c, v.minimum_x, v.minimum_y,
           (double)v.maximum_c, v.maximum_x, v.maximum_y);
    return 0;
}
