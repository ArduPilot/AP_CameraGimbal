#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>
#include "camera_app/calibration.h"

// Receives each encoded full-size recording frame on the recorder's writer thread.
using C13RecordSink = std::function<void(const uint8_t *annex_b, size_t size, uint64_t pts, bool key,
                                         const ca_optics &optics)>;

class C13Pipeline {
public:
    C13Pipeline();
    ~C13Pipeline();
    static bool start_media();
    static void stop_media();
    // Stream 0 is the RGB camera, 1 the thermal one. fps and kbps describe the
    // live stream. The RGB capture always runs at the sensor rate.
    bool open(unsigned stream, unsigned w, unsigned h, unsigned fps, unsigned kbps, bool hevc);
    // Capture one frame. have is false when this capture produced no live-stream frame.
    bool video(std::vector<uint8_t> &frame, uint64_t &pts, bool &key, bool &have, bool rotate);
    // False while the live encoder is failing, before video() gives up on it.
    bool live() const;
    bool photo(std::vector<uint8_t> &jpeg);
    // RGB only: the native capture size that recordings use.
    bool capture_size(unsigned &w, unsigned &h) const;
    // fps caps the recording frame rate; 30 records every captured frame.
    bool start_recording(unsigned kbps, unsigned fps, bool hevc, C13RecordSink sink);
    void stop_recording();
    // RGB only: crops the live stream to the zoom step (0 is the full frame). Recordings stay full size.
    bool set_zoom(unsigned step);
    // True once the recorder gave up (encoder failure or low memory); stop_recording() resets it.
    bool recording_lost() const;
private:
    struct State;
    std::unique_ptr<State> s;
};
