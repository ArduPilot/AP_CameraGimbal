// The C13 has a palette but no gain, so the log's cache must not wait for a gain.
// The cache holds what the module reported, and a failure waits for the startup check.
#include "test_media_backend.h"
#include "camera_app/binlog.h"
#include <atomic>
#include <cassert>
#include <cerrno>
#include <cstdio>
#include <unistd.h>

static std::atomic<int> module_palette{CA_PALETTE_IRONBOW}; // -1: does not answer
static std::atomic<int> answers{-1}; // stop answering after this many readings; -1: never

class PaletteOnly final : public TestMediaBackend {
public:
    int get_thermal_gain(uint8_t *) override { errno = ENOTSUP; return -1; }
    int get_thermal_palette(uint8_t *value) override 
    {
        const int palette = module_palette;
        if (palette < 0) { errno = EAGAIN; return -1; }
        if (answers >= 0 && answers-- == 0) { answers = 0; errno = EAGAIN; return -1; }
        *value = uint8_t(palette);
        return 0;
    }
    int set_thermal_palette(uint8_t) override { return 0; }
    bool thermal_palette_failed(uint8_t *value) override { *value = CA_PALETTE_RAINBOW; return true; }
};
std::unique_ptr<APC_Media_Backend> APC_Media_Backend::create(const ca_media_config &)
{ return std::unique_ptr<APC_Media_Backend>(new PaletteOnly); }
bool ca_binlog_active(void) { return false; }
void ca_log(const char *, ...) {}
uint64_t ca_binlog_time_us(void) { return 0; }
void ca_binlog_emit(uint8_t, const void *, size_t) {}
int ca_backend_set_gimbal_rates(ca_backend *, float, float) { return 0; }
bool ca_c13_media_unmounted(const char *) { return false; }

int main()
{
    static_assert(APCAM_TARGET == APCAM_TARGET_C13, "build this for the C13");
    ca_media *media;
    ca_media_config config{};
    config.settings.thermal_palette = CA_PALETTE_IRONBOW;
    assert(ca_media_open(&media, &config) == 0);
    uint8_t gain, palette = 0;
    bool read = false;
    for (unsigned i = 0; !read && i < 100; i++) {
        usleep(50000);
        read = ca_media_cached_thermal_controls(media, nullptr, &palette);
    }
    assert(read && palette == CA_PALETTE_IRONBOW);
    assert(!ca_media_cached_thermal_controls(media, &gain, nullptr));
    for (unsigned i = 0; !ca_media_thermal_palette_failed(media, &palette); i++) {
        assert(i < 100);
        usleep(50000);
    }
    module_palette = -1;
    assert(ca_media_set_thermal_palette(media, CA_PALETTE_RAINBOW) == 0);
    assert(ca_media_cached_thermal_controls(media, nullptr, &palette) && palette == CA_PALETTE_IRONBOW);
    ca_media_close(media);

    // The module does not answer yet, so the startup check is still trying.
    assert(ca_media_open(&media, &config) == 0);
    usleep(3500000);
    assert(!ca_media_thermal_palette_failed(media, &palette));
    ca_media_close(media);

    // One reading, which starts a correction in the second check, is still what the module shows.
    assert(ca_media_open(&media, &config) == 0);
    usleep(500000);
    answers = 1;
    module_palette = CA_PALETTE_BLACK_HOT;
    usleep(1000000);
    assert(answers == 0);
    assert(ca_media_cached_thermal_controls(media, nullptr, &palette) && palette == CA_PALETTE_BLACK_HOT);
    ca_media_close(media);

    // So is a reading made for a request.
    answers = -1;
    module_palette = -1;
    assert(ca_media_open(&media, &config) == 0);
    usleep(200000);
    module_palette = CA_PALETTE_RAINBOW;
    assert(ca_media_get_thermal_palette(media, &palette) == 0);
    assert(ca_media_cached_thermal_controls(media, nullptr, &palette) && palette == CA_PALETTE_RAINBOW);
    ca_media_close(media);
    puts("PASS C13 palette cache holds readings, and a failure waits for the startup check");
}
