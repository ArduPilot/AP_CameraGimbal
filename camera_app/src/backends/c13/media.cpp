#include "pipeline.h"
#include "camera_app/APC_Media_Backend.h"
#include "camera_app/calibration.h"
#include "camera_app/directories.h"
#include "camera_app/live_video_server.h"
#include "camera_app/log.h"
#include "camera_app/mp4.h"
#include "camera_app/rtsp.h"
#include "camera_app/still.h"
#include "camera_app/video_fov.h"
#include "camera_app/video_metadata.h"
#include "apcam/c13_zoom.h"
#include "camera_app/binlog.h"
#include "apcam/target.h"
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <dlfcn.h>
#include <limits.h>
#include <mutex>
#include <string>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>

namespace {
constexpr unsigned capture_fps = 30;
int unsupported() { errno = ENOTSUP; return -1; }

// Rockchip's controller consumes ISP statistics and submits the next frame's
// exposure, white balance and colour parameters. Start it before STREAMON.
class RgbIsp {
public:
    // flip turns the image 180 degrees in the sensor, which costs nothing.
    bool start(bool flip)
    {
        lib = dlopen("librkaiq.so", RTLD_NOW);
        if (!lib) {
            ca_log("C13 RGB ISP: %s", dlerror());
            return false;
        }
        auto sensor_for = reinterpret_cast<const char *(*)(const char *)>(
            dlsym(lib, "rk_aiq_uapi2_sysctl_getBindedSnsEntNmByVd"));
        auto init = reinterpret_cast<void *(*)(const char *, const char *, void *, void *)>(
            dlsym(lib, "rk_aiq_uapi2_sysctl_init"));
        auto prepare = reinterpret_cast<int (*)(void *, unsigned, unsigned, int)>(
            dlsym(lib, "rk_aiq_uapi2_sysctl_prepare"));
        auto run = reinterpret_cast<int (*)(void *)>(dlsym(lib, "rk_aiq_uapi2_sysctl_start"));
        orient = reinterpret_cast<int (*)(void *, bool, bool, int)>(
            dlsym(lib, "rk_aiq_uapi2_setMirrorFlip"));
        stop = reinterpret_cast<decltype(stop)>(dlsym(lib, "rk_aiq_uapi2_sysctl_stop"));
        deinit = reinterpret_cast<decltype(deinit)>(dlsym(lib, "rk_aiq_uapi2_sysctl_deinit"));
        if (!sensor_for || !init || !prepare || !run || !orient || !stop || !deinit) {
            ca_log("C13 RGB ISP: incomplete AIQ API");
            return false;
        }
        const char *sensor = sensor_for("/dev/video22");
        if (!sensor || !(ctx = init(sensor, "/oem/usr/share/iqfiles", nullptr, nullptr)) ||
            prepare(ctx, 0, 0, 0) || run(ctx)) {
            ca_log("C13 RGB ISP failed to start for %s", sensor ? sensor : "/dev/video22");
            return false;
        }
        running = true;
        // The SC500AI tuning profile sets CISFlip=3, so always set the orientation explicitly.
        if (!set_flip(flip)) {
            ca_log("C13 RGB ISP could not set the sensor mirror/flip");
            return false;
        }
        return true;
    }
    bool set_flip(bool flip) { return orient && ctx && orient(ctx, flip, flip, 0) == 0; }
    bool apply(const ca_config &cfg)
    {
        using Setter = int (*)(void *, unsigned);
        auto set = [&](const char *name, int percent) {
            auto setter = reinterpret_cast<Setter>(dlsym(lib, name));
            return setter && setter(ctx, (percent * 255 + 50) / 100) == 0;
        };
        bool brightness = set("rk_aiq_uapi2_setBrightness", cfg.brightness);
        bool contrast = set("rk_aiq_uapi2_setContrast", cfg.contrast);
        bool saturation = set("rk_aiq_uapi2_setSaturation", cfg.saturation);
        return brightness && contrast && saturation;
    }
    ~RgbIsp()
    {
        if (running) stop(ctx, false);
        if (ctx) deinit(ctx);
        if (lib) dlclose(lib);
    }
private:
    void *lib{}, *ctx{};
    int (*orient)(void *, bool, bool, int){};
    int (*stop)(void *, bool){};
    void (*deinit)(void *){};
    bool running{};
};

class Media final : public APC_Media_Backend {
public:
    explicit Media(const ca_media_config &cfg) : config(cfg),
        rotate_image(cfg.settings.orientation != CA_MOUNT_INVERTED)
    {
        ca_video_resolution_size(cfg.settings.main_resolution, &widths[0], &heights[0]);
    }
    ~Media() override
    {
        running = false;
        for (auto &s : streams) if (s.worker.joinable()) s.worker.join();
        set_recording(false);
        for (auto &s : streams) s.pipeline.reset();
        if (system_started) C13Pipeline::stop_media();
        ca_live_video_server_close(live);
        ca_rtsp_close(rtsp);
    }
    bool open()
    {
        isp.reset(new RgbIsp);
        if (!isp->start(rotate_image.load())) {
            isp.reset();
            ca_log("C13 continuing capture without RGB ISP tuning or orientation");
        }
        if (isp && !isp->apply(config.settings)) ca_log("C13 RGB image settings failed");
        system_started = C13Pipeline::start_media();
        unsigned thermal_id;
        if (!system_started || ca_rtsp_open(&rtsp, config.rtsp_port, "video1", codec(0), stream_fps(0)) ||
            ca_rtsp_add_video(rtsp, "video2", codec(1), stream_fps(1), &thermal_id) || thermal_id != 1 ||
            ca_live_video_server_open(&live, 8555)) return false;
        ca_rtsp_add_config_aliases(rtsp, &config.settings);
        if (ca_rtsp_support_proxy(rtsp, &config.settings.support) < 0)
            ca_log("SupportProxy video startup failed: %s", strerror(errno));
        for (unsigned i = 0; i < 2; ++i) {
            auto &s = streams[i];
            s.pipeline.reset(new C13Pipeline);
            if (!open_pipeline(i) ||
                ca_live_video_server_configure(live, i, widths[i], heights[i], stream_fps(i), codec(i) == CA_VIDEO_H264))
                return false;
        }
        running = true;
        for (unsigned i = 0; i < 2; ++i) streams[i].worker = std::thread(&Media::stream, this, i);
        return true;
    }
    bool ready() const override { return running && streams[0].healthy && streams[1].healthy; }
    int capture_photo(ca_photo_scope scope) override
    {
        if (!running) { errno = ENODATA; return -1; }
        if (ca_mkdir_p_mounted(config.capture_root, 0755) < 0) return -1;
        timespec t{};
        clock_gettime(CLOCK_REALTIME, &t);
        for (unsigned i = (scope == CA_PHOTO_SCOPE_THERMAL); i < 2; ++i) {
            std::vector<uint8_t> image;
            {
                std::lock_guard<std::mutex> guard(streams[i].mutex);
                if (!streams[i].pipeline || !streams[i].pipeline->photo(image)) { errno = EIO; return -1; }
            }
            char path[PATH_MAX];
            const ca_optics optics = ca_optics_sample_unzoomed(i ? CA_CAL_THERMAL : CA_CAL_WIDE, 0);
            if (ca_still_write_jpeg(config.capture_root, i ? 'I' : 'C', image.data(), image.size(),
                                    &t, path, sizeof(path), &optics.pose)) return -1;
        }
        return 0;
    }
    int set_recording(bool on) override
    {
        std::lock_guard<std::mutex> serial(recording_control);
        if (!on) return finish_recording();
        if (streams[0].writer) return 0;
        if (!ready()) { errno = ENODATA; return -1; }
        if (ca_mkdir_p_mounted(config.record_root, 0755) < 0) return -1;
        timespec t{};
        clock_gettime(CLOCK_REALTIME, &t);
        // The RGB recording is the full capture size, not the live-stream size.
        unsigned rgb_w, rgb_h;
        {
            std::lock_guard<std::mutex> guard(streams[0].mutex);
            if (!streams[0].pipeline || !streams[0].pipeline->capture_size(rgb_w, rgb_h)) { errno = ENODATA; return -1; }
        }
        {
            std::lock_guard<std::mutex> lock(record_mutex);
            for (unsigned i = 0; i < 2; ++i) {
                auto &s = streams[i];
                char filename[96];
                snprintf(filename, sizeof(filename), "/C13_%lld_%09ld_%s.%s",
                         (long long)t.tv_sec, t.tv_nsec, i ? "thermal" : "rgb", ca_video_recording_extension());
                s.path = std::string(config.record_root) + filename;
                if (ca_mp4_open(&s.writer, s.path.c_str(), i ? widths[i] : rgb_w, i ? heights[i] : rgb_h,
                                i ? stream_fps(i) : record_fps(), codec(i))) {
                    discard_recorders();
                    return -1;
                }
                // Capture intervals vary; time samples from pts.
                ca_mp4_use_pts_timing(s.writer);
                s.wait_key = true;
            }
            record_error = false;
        }
        bool started;
        {
            std::lock_guard<std::mutex> guard(streams[0].mutex);
            started = start_rgb_recorder();
            // Set with the lock held, so that a capture reopen restarts the recorder.
            recording_active = started;
        }
        if (started) return 0;
        std::lock_guard<std::mutex> lock(record_mutex);
        discard_recorders();
        return -1;
    }
    // Lock-free: the control loop polls this while a worker may be in recording I/O.
    bool recording() const override { return recording_active; }
    const char *recording_path() const override { return streams[0].path.c_str(); }
    const char *recording_path_at(unsigned index) const override
    {
        return index < 2 ? streams[index].path.c_str() : nullptr;
    }
    int set_zoom(float ratio) override
    {
        if (!std::isfinite(ratio) || ratio < 1 || ratio > APCAM_ZOOM_MAX) {
            errno = EINVAL;
            return -1;
        }
        // The RGB stream thread applies it between frames, so this never waits on a capture.
        want_zoom_step = C13Zoom::from_ratio(ratio).step;
        requested_zoom = ratio;
        return 0;
    }
    float zoom() const override { return C13Zoom{zoom_step.load()}.ratio(); }
    float lens_zoom_command(enum ca_media_lens lens) const override
    {
        return lens == CA_MEDIA_LENS_WIDE ? requested_zoom.load() : NAN;
    }
    bool photo_size(unsigned *width, unsigned *height) const override
    {
        *width = photo_width;
        *height = photo_height;
        return *width && *height;
    }
    float hfov(bool thermal) const override { return thermal ? NAN : ca_lens1_hfov(zoom()); }
    unsigned frame_rate(bool thermal) const override { return stream_fps(thermal); }
    int set_lens(enum ca_media_lens lens) override { return lens == CA_MEDIA_LENS_WIDE ? 0 : unsupported(); }
    enum ca_media_lens lens() const override { return CA_MEDIA_LENS_WIDE; }
    int set_thermal_main(bool on) override { return on ? unsupported() : 0; }
    bool thermal_main() const override { return false; }
    int autofocus(uint16_t, uint16_t) override { return unsupported(); }
    int manual_focus(int) override { return unsupported(); }
    int set_focus_percent(float) override { return unsupported(); }
    bool thermal_range(ca_thermal_range *) override { return false; }
    int get_thermal_gain(uint8_t *) override { return unsupported(); }
    int set_thermal_gain(uint8_t) override { return unsupported(); }
    int get_thermal_palette(uint8_t *) override { return unsupported(); }
    int set_thermal_palette(uint8_t) override { return unsupported(); }
    int set_inverted(bool on) override
    {
        // Both C13 sensors are upside down in the normal, underslung mount.
        rotate_image = !on;
        if (isp && !isp->set_flip(!on)) ca_log("C13 RGB orientation change failed");
        return 0;
    }
    int exposure(unsigned, ca_exposure *) override { return unsupported(); }
    int apply_overlay(const ca_config *) override { return 0; } // no overlay to update
    int apply_image(const ca_config *cfg) override
    {
        if (isp && isp->apply(*cfg)) return 0;
        errno = EIO;
        return -1;
    }
private:
    unsigned record_fps() const
    {
        const unsigned wanted = config.settings.record_frame_rate;
        return wanted < 1 || wanted > capture_fps ? capture_fps : wanted;
    }
    // The live stream rate; the thermal stream has one encoder, so this is also its recording rate.
    unsigned stream_fps(unsigned i) const
    {
        const unsigned wanted = i ? config.settings.sub_frame_rate : config.settings.main_frame_rate;
        return wanted < 1 || wanted > capture_fps ? capture_fps : wanted;
    }
    ca_video_codec codec(unsigned i) const
    {
        return i ? config.settings.sub_codec : config.settings.main_codec;
    }
    bool open_pipeline(unsigned i)
    {
        if (!open_encoder(i)) return false;
        unsigned width, height;
        if (!i && streams[i].pipeline->capture_size(width, height)) {
            photo_width = width;
            photo_height = height;
        }
        return true;
    }
    bool open_encoder(unsigned i)
    {
        return streams[i].pipeline->open(i, widths[i], heights[i], stream_fps(i),
            i ? config.settings.sub_bitrate_kbps : config.settings.main_bitrate_kbps, codec(i) == CA_VIDEO_H265);
    }
    void stream(unsigned i)
    {
        auto &s = streams[i];
        std::vector<uint8_t> frame;
        while (running) {
            uint64_t pts;
            bool key, open, have = false;
            {
                std::lock_guard<std::mutex> guard(s.mutex);
                if (!s.pipeline) {
                    s.pipeline.reset(new C13Pipeline);
                    if (!i) zoom_step = 0; // a new pipeline starts uncropped
                    if (!open_pipeline(i))
                        s.pipeline.reset();
                    else if (!i && recording_active && !start_rgb_recorder())
                        record_error = true;
                }
                if (s.pipeline && !i) apply_zoom(*s.pipeline);
                if (s.pipeline && !s.pipeline->video(frame, pts, key, have, rotate_image.load())) {
                    ca_log("C13 stream %u capture failed; reopening", i);
                    s.pipeline.reset();
                }
                open = bool(s.pipeline);
                s.healthy = open && s.pipeline->live();
            }
            if (!i) stop_failed_recording();
            if (!open) {
                {
                    std::lock_guard<std::mutex> lock(record_mutex);
                    // Capture will reopen. Keep both files open and resume this
                    // encoder at the next independently decodable frame.
                    s.wait_key = true;
                }
                usleep(500000);
                continue;
            }
            if (!have) continue;
            // one pose and field of view for every copy of this frame
            ca_optics optics = i ? ca_optics_sample_unzoomed(CA_CAL_THERMAL, hfov(true)) :
                ca_optics_sample(CA_CAL_WIDE, hfov(false), 0);
            if (!i) optics.pose.zoom = zoom(); // this frame's crop; the sampled value can be older
            ca_live_video_server_publish(live, i, frame.data(), frame.size(), pts, key, &optics);
            ca_rtsp_push_video_timed(rtsp, i, frame.data(), frame.size(), key, &optics, pts);
            if (!i) continue; // the RGB recorder thread writes the full-size frames
            std::lock_guard<std::mutex> lock(record_mutex);
            if (key) s.wait_key = false;
            if (s.writer && !s.wait_key &&
                ca_mp4_write_video(s.writer, frame.data(), frame.size(), pts, key, &optics) < 0) {
                ca_log("C13 recording failed: %s", strerror(errno));
                record_error = true;
            }
        }
    }
    // The caller holds streams[0].mutex.
    void apply_zoom(C13Pipeline &pipeline)
    {
        uint32_t step = want_zoom_step;
        if (step == zoom_step) return;
        timespec before{}, after{};
        clock_gettime(CLOCK_MONOTONIC, &before);
        if (!pipeline.set_zoom(step)) {
            // Keep the picture as it is, unless another zoom was asked for meanwhile.
            ca_log("C13 zoom step %u refused", step);
            if (want_zoom_step.compare_exchange_strong(step, zoom_step)) requested_zoom = zoom();
            return;
        }
        clock_gettime(CLOCK_MONOTONIC, &after);
        const unsigned took_ms = unsigned((after.tv_sec - before.tv_sec)*1000 + (after.tv_nsec - before.tv_nsec)/1000000);
        // In the flight .BIN too, so a stall in the recording can be matched to a zoom change.
        char text[64];
        snprintf(text, sizeof text, "ZOOM step %u (%.2fx) applied in %u ms", step, C13Zoom{step}.ratio(), took_ms);
        ca_log("C13 %s", text);
        if (ca_binlog_active()) ca_binlog_message(text);
        zoom_step = step;
    }
    // The caller holds streams[0].mutex.
    bool start_rgb_recorder()
    {
        if (!streams[0].pipeline) { errno = ENODATA; return false; }
        {
            std::lock_guard<std::mutex> lock(record_mutex);
            streams[0].wait_key = true;
        }
        return streams[0].pipeline->start_recording(config.settings.record_bitrate_kbps, record_fps(),
            codec(0) == CA_VIDEO_H265,
            [this](const uint8_t *data, size_t size, uint64_t pts, bool key, const ca_optics &optics) {
                write_rgb_record(data, size, pts, key, optics);
            });
    }
    // Runs on the pipeline's recorder thread.
    void write_rgb_record(const uint8_t *data, size_t size, uint64_t pts, bool key, const ca_optics &optics)
    {
        std::lock_guard<std::mutex> lock(record_mutex);
        auto &s = streams[0];
        if (key) s.wait_key = false;
        if (s.writer && !s.wait_key && ca_mp4_write_video(s.writer, data, size, pts, key, &optics) < 0) {
            ca_log("C13 recording failed: %s", strerror(errno));
            record_error = true;
        }
    }
    // The caller holds recording_control. The recorder thread must stop before the
    // files close, and without record_mutex held, because its sink takes that mutex.
    int finish_recording()
    {
        {
            std::lock_guard<std::mutex> guard(streams[0].mutex);
            recording_active = false; // a capture reopen must not restart the recorder
            if (streams[0].pipeline) streams[0].pipeline->stop_recording();
        }
        std::lock_guard<std::mutex> lock(record_mutex);
        record_error = false;
        return close_recorders();
    }
    bool recording_failed()
    {
        if (!recording_active) return false;
        if (record_error) return true;
        std::lock_guard<std::mutex> guard(streams[0].mutex);
        return streams[0].pipeline && streams[0].pipeline->recording_lost();
    }
    void stop_failed_recording()
    {
        if (!recording_failed()) return;
        std::lock_guard<std::mutex> serial(recording_control);
        if (!recording_failed()) return; // restarted meanwhile
        ca_log("C13 recording stopped after a failure");
        finish_recording();
    }
    // The caller holds record_mutex. For files that a failed start left empty; keeps errno.
    void discard_recorders()
    {
        const int saved = errno;
        const bool opened[2] = {streams[0].writer != nullptr, streams[1].writer != nullptr};
        close_recorders();
        for (unsigned i = 0; i < 2; ++i) if (opened[i]) unlink(streams[i].path.c_str());
        errno = saved;
    }
    int close_recorders()
    {
        int rc = 0;
        for (auto &s : streams) {
            if (s.writer && ca_mp4_close(s.writer)) rc = -1;
            s.writer = nullptr;
        }
        recording_active = false;
        return rc;
    }
    std::unique_ptr<RgbIsp> isp;
    const ca_media_config config;
    unsigned widths[2]{0, APCAM_THERMAL_STREAM_WIDTH};
    unsigned heights[2]{0, APCAM_THERMAL_STREAM_HEIGHT};
    std::atomic<bool> rotate_image;
    std::atomic<uint32_t> zoom_step{0}, want_zoom_step{0};
    std::atomic<float> requested_zoom{1};
    std::atomic<unsigned> photo_width{0}, photo_height{0};
    struct Stream {
        std::unique_ptr<C13Pipeline> pipeline;
        std::thread worker;
        std::mutex mutex;
        ca_mp4 *writer{};
        std::string path;
        bool wait_key{};
        std::atomic<bool> healthy{false};
    } streams[2];
    bool system_started{};
    std::atomic<bool> running{false}, recording_active{false};
    mutable std::mutex record_mutex;
    std::mutex recording_control;
    std::atomic<bool> record_error{false};
    ca_live_video_server *live{};
    ca_rtsp *rtsp{};
};
}

std::unique_ptr<APC_Media_Backend> APC_Media_Backend::create(const ca_media_config &config)
{
    std::unique_ptr<Media> media(new Media(config));
    if (!media->open()) return {};
    return media;
}
