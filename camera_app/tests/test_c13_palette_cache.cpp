// The C13 has a palette but no gain, so the log's cache must not wait for a gain.
#include "test_media_backend.h"
#include "camera_app/binlog.h"
#include <cassert>
#include <cerrno>
#include <cstdio>
#include <unistd.h>

class PaletteOnly final : public TestMediaBackend {
public:
    int get_thermal_gain(uint8_t *) override { errno = ENOTSUP; return -1; }
    int get_thermal_palette(uint8_t *value) override { *value = CA_PALETTE_IRONBOW; return 0; }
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
    ca_media_close(media);
    puts("PASS C13 palette is cached for the log without a gain");
}
