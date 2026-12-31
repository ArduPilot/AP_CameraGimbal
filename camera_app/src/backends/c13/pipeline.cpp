#include "pipeline.h"
#include "frame_pacer.h"
#include "apcam/c13_zoom.h"
#include "camera_app/binlog.h"
#include "camera_app/log.h"
#include "camera_app/video_fov.h"
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <deque>
#include <dirent.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <mutex>
#include <poll.h>
#include <pthread.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include "rk_mpi_mb.h"
#include "rk_mpi_sys.h"
#include "rk_mpi_venc.h"
#include "rk_mpi_vpss.h"

namespace {
bool sdk(const char *op, int rc)
{
    if (rc) ca_log("C13 %s returned %#x", op, unsigned(rc));
    return !rc;
}

bool ctl(int fd, unsigned long request, void *arg)
{
    int rc;
    do { rc = ioctl(fd, request, arg); } while (rc < 0 && errno == EINTR);
    return rc == 0;
}

// std::thread ends the app if it cannot start, because exceptions are disabled.
class Worker {
public:
    bool start(std::function<void()> work)
    {
        body = std::move(work);
        const int error = pthread_create(&id, nullptr, run, this);
        if (error) errno = error;
        started = !error;
        return started;
    }
    bool joinable() const { return started; }
    void join() { pthread_join(id, nullptr); started = false; }
private:
    static void *run(void *self) { static_cast<Worker *>(self)->body(); return nullptr; }
    pthread_t id{};
    bool started{};
    std::function<void()> body;
};

class Encoder {
public:
    bool open(int id, bool jpeg, unsigned w, unsigned h, unsigned fps, unsigned kbps, bool use_hevc,
              unsigned gop = 5, bool high_profile = false, bool vbr = false)
    {
        hevc = use_hevc;
        VENC_CHN_ATTR_S c{};
        static_assert(sizeof(c) == 136 && sizeof(VENC_PACK_S) == 136, "C13 Rockit ABI");
        auto &a = c.stVencAttr;
        a.enType = jpeg ? RK_VIDEO_ID_JPEG : (hevc ? RK_VIDEO_ID_HEVC : RK_VIDEO_ID_AVC);
        a.enPixelFormat = RK_FMT_YUV420SP;
        a.u32MaxPicWidth = a.u32PicWidth = a.u32VirWidth = w;
        a.u32MaxPicHeight = a.u32PicHeight = h;
        a.u32VirHeight = h;   // the scaler's frames are not padded to 16 rows (1080p stalled the encoder)
        a.bByFrame = RK_TRUE;
        a.u32StreamBufCnt = 2;
        // A full-size recording keyframe is far smaller than a raw frame.
        a.u32BufSize = (!jpeg && w*h > 1920U*1088U) ? w*h/2 : w*h*3/2;
        if (!jpeg) {
            a.u32Profile = hevc ? 0 : (high_profile ? 100 : 66);
            // Recording uses VBR like SkyDroid's firmware: kbps is the average, and busy
            // scenes may burst to 1.5x instead of being squeezed to fit a fixed rate.
            c.stRcAttr.enRcMode = vbr ? (hevc ? VENC_RC_MODE_H265VBR : VENC_RC_MODE_H264VBR)
                                      : (hevc ? VENC_RC_MODE_H265CBR : VENC_RC_MODE_H264CBR);
            // This Rockit version rejects on-demand IDRs. The GOP bounds the time a
            // recorder or a newly connected viewer waits for a decodable frame.
            if (vbr) {
                auto &v = hevc ? c.stRcAttr.stH265Vbr : c.stRcAttr.stH264Vbr;
                v.u32Gop = gop;
                v.u32SrcFrameRateNum = v.fr32DstFrameRateNum = fps;
                v.u32SrcFrameRateDen = v.fr32DstFrameRateDen = 1;
                v.u32BitRate = kbps;
                v.u32MaxBitRate = kbps + kbps/2;
                v.u32MinBitRate = kbps/2;
                v.u32StatTime = 3;
            } else {
                auto &rc = hevc ? c.stRcAttr.stH265Cbr : c.stRcAttr.stH264Cbr;
                rc.u32Gop = gop;
                rc.u32SrcFrameRateNum = rc.fr32DstFrameRateNum = fps;
                rc.u32SrcFrameRateDen = rc.fr32DstFrameRateDen = rc.u32StatTime = 1;
                rc.u32BitRate = kbps;
            }
        }
        if (!sdk("CreateChn", RK_MPI_VENC_CreateChn(id, &c))) return false;
        channel = id;
        if (vbr && !jpeg) limit_qp();
        VENC_RECV_PIC_PARAM_S r{};
        r.s32RecvPicNum = jpeg ? 1 : -1;
        receiving = sdk("StartRecvFrame", RK_MPI_VENC_StartRecvFrame(channel, &r));
        return receiving;
    }

    bool encode(VIDEO_FRAME_INFO_S &input, std::vector<uint8_t> &out, bool &key)
    {
        refused = timed_out && !drop_late_packets();
        if (refused) return false;
        if (!sdk("SendFrame", RK_MPI_VENC_SendFrame(channel, &input, 1000))) return false;
        VENC_PACK_S pack{};
        VENC_STREAM_S stream{};
        stream.pstPack = &pack;
        stream.u32PackCount = 1;
        timed_out = !sdk("GetStream", RK_MPI_VENC_GetStream(channel, &stream, 1500));
        if (timed_out) return false;
        // The SDK maps the sub-block. pack.u32Offset addresses the parent ring.
        auto *p = static_cast<uint8_t *>(RK_MPI_MB_Handle2VirAddr(pack.pMbBlk));
        bool ok = p && stream.u32PackCount == 1 && pack.u32Len &&
                  pack.u32Len <= RK_MPI_MB_GetSize(pack.pMbBlk);
        if (ok) out.assign(p, p + pack.u32Len);
        key = false;
        if (ok) {
            for (size_t i = 2; i+1 < out.size(); ++i) {
                if (out[i-2] || out[i-1] || out[i] != 1) continue;
                unsigned type = hevc ? (out[i+1] >> 1) & 63 : out[i+1] & 31;
                if (hevc ? (type >= 16 && type <= 21) : type == 5) {
                    key = true;
                    break;
                }
            }
        }
        return sdk("ReleaseStream", RK_MPI_VENC_ReleaseStream(channel, &stream)) && ok;
    }

    // The last frame was not sent, because the one before it is still encoding.
    bool busy() const { return refused; }

    ~Encoder() { close(); }
    void close()
    {
        if (receiving) RK_MPI_VENC_StopRecvFrame(channel);
        if (channel >= 0) RK_MPI_VENC_DestroyChn(channel);
        channel = -1;
        receiving = timed_out = refused = false;
    }
private:
    // A packet that arrives after its timeout would be taken for the next frame's.
    bool drop_late_packets()
    {
        VENC_CHN_STATUS_S status{};
        while (sdk("QueryStatus", RK_MPI_VENC_QueryStatus(channel, &status))) {
            if (!status.u32LeftStreamFrames) return !status.u32LeftPics;
            VENC_PACK_S pack{};
            VENC_STREAM_S stream{};
            stream.pstPack = &pack;
            stream.u32PackCount = 1;
            if (!sdk("GetStream", RK_MPI_VENC_GetStream(channel, &stream, 0)) ||
                !sdk("ReleaseStream", RK_MPI_VENC_ReleaseStream(channel, &stream))) return false;
        }
        return false;
    }
    // SkyDroid's recording QP range (options.cfg MIN_QP/MAX_QP). A failure leaves the SDK defaults.
    void limit_qp()
    {
        VENC_RC_PARAM_S p{};
        if (!sdk("GetRcParam", RK_MPI_VENC_GetRcParam(channel, &p))) return;
        static_assert(sizeof(VENC_PARAM_H264_S) == sizeof(VENC_PARAM_H265_S), "H.264 and H.265 QP layouts match");
        auto set = [](auto &q) {
            q.u32MinQp = q.u32MinIQp = q.u32FrmMinQp = q.u32FrmMinIQp = 25;
            q.u32MaxQp = q.u32MaxIQp = q.u32FrmMaxQp = q.u32FrmMaxIQp = 35;
        };
        if (hevc) set(p.stParamH265); else set(p.stParamH264);
        sdk("SetRcParam", RK_MPI_VENC_SetRcParam(channel, &p));
    }
    int channel{-1};
    bool hevc{}, receiving{}, timed_out{}, refused{};
};

// Memory guards for the RGB path. The camera has 45 MB of RAM and a 78 MB CMA heap.
constexpr unsigned stats_interval_s = 30;
constexpr unsigned baseline_after_s = 60;
constexpr unsigned record_cma_needed_kb = 24576;   // free CMA required to start a full-size recorder
constexpr unsigned low_cma_free_kb = 3072;         // below this a recording is stopped
constexpr unsigned low_ram_available_kb = 5120;    // below this a recording is stopped
constexpr unsigned warn_rss_growth_kb = 4096, reopen_rss_growth_kb = 12288;
constexpr unsigned warn_fd_growth = 16, reopen_fd_growth = 64, warn_thread_growth = 4;

struct Resources {
    unsigned avail_kb{}, rss_kb{}, cma_used_kb{}, cma_total_kb{}, fds{}, threads{};
};

Resources read_resources()
{
    Resources r;
    char line[160];
    if (FILE *f = fopen("/proc/meminfo", "r")) {
        while (fgets(line, sizeof line, f)) if (sscanf(line, "MemAvailable: %u kB", &r.avail_kb) == 1) break;
        fclose(f);
    }
    if (FILE *f = fopen("/proc/self/statm", "r")) {
        unsigned pages = 0;
        if (fscanf(f, "%*u %u", &pages) == 1) r.rss_kb = pages * (unsigned(sysconf(_SC_PAGESIZE)) / 1024);
        fclose(f);
    }
    if (FILE *f = fopen("/proc/self/status", "r")) {
        while (fgets(line, sizeof line, f)) if (sscanf(line, "Threads: %u", &r.threads) == 1) break;
        fclose(f);
    }
    if (FILE *f = fopen("/proc/rk_dma_heap/alloc_bitmap", "r")) {
        while (fgets(line, sizeof line, f)) {
            if (sscanf(line, " Total: %u KiB", &r.cma_total_kb) == 1) continue;
            sscanf(line, " Used: %u KiB", &r.cma_used_kb);
        }
        fclose(f);
    }
    if (DIR *d = opendir("/proc/self/fd")) {
        while (readdir(d)) ++r.fds;
        closedir(d);
        r.fds = r.fds > 3 ? r.fds - 3 : 0;   // ".", ".." and the directory's own descriptor
    }
    return r;
}

uint64_t now_us()
{
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    return uint64_t(t.tv_sec)*1000000 + uint64_t(t.tv_nsec)/1000;
}

uint64_t monotonic_s()
{
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    return uint64_t(t.tv_sec);
}

// RGB camera: V4L2 captures into Rockit buffers, RGA scales to the live stream, and
// an optional thread encodes every full-size frame for recording.
class RgbPath {
public:
    ~RgbPath() { close(); }

    bool open(unsigned stream_w, unsigned stream_h, unsigned stream_fps, unsigned kbps, bool hevc)
    {
        fps = stream_fps ? stream_fps : 30;
        stream_pacer.set_rate(fps);
        fd = ::open("/dev/video22", O_RDWR|O_NONBLOCK|O_CLOEXEC);
        v4l2_format f{}; f.type = type;
        if (fd < 0 || !ctl(fd, VIDIOC_G_FMT, &f)) return false;
        const auto &p = f.fmt.pix_mp;
        pitch = p.plane_fmt[0].bytesperline; sw = p.width; sh = p.height; size = p.plane_fmt[0].sizeimage;
        if (p.pixelformat != V4L2_PIX_FMT_NV12 || p.num_planes != 1 || ((sw|sh) & 1) || sw > 4096 || sh > 4096 ||
            pitch < sw || size < pitch*sh*3/2 || sw < stream_w || sh < stream_h) {
            ca_log("C13 RGB capture format %ux%u pitch %u is not usable", sw, sh, pitch);
            return false;
        }
        for (unsigned i = 0; i < buffers; ++i)
            if (!sdk("MmzAlloc", RK_MPI_SYS_MmzAlloc(&mb[i], nullptr, nullptr, size))) return false;
        v4l2_requestbuffers req{}; req.count = buffers; req.type = type; req.memory = V4L2_MEMORY_DMABUF;
        if (!ctl(fd, VIDIOC_REQBUFS, &req) || req.count != buffers) {
            ca_log("C13 RGB capture cannot import Rockit buffers: %s", strerror(errno));
            return false;
        }
        for (unsigned i = 0; i < buffers; ++i) if (!queue(i)) return false;
        if (!open_scaler(stream_w, stream_h)) return false;
        if (!stream_enc.open(0, false, stream_w, stream_h, fps, kbps, hevc, fps)) return false;
        if (!ctl(fd, VIDIOC_STREAMON, &type)) return false;
        streaming = true;
        started_s = monotonic_s();
        last_stats_s = started_s;
        ca_log("C13 RGB capture %ux%u, live stream %ux%u at %u fps on the RGA scaler", sw, sh, stream_w, stream_h, fps);
        return true;
    }

    bool video(std::vector<uint8_t> &frame, uint64_t &pts, bool &key, bool &have)
    {
        have = false;
        unsigned idx;
        if (!dequeue(idx, pts)) return false;
        ++captured;
        if (rec_active && record_due(pts)) offer_record(idx, pts);
        if (stream_pacer.take(pts)) {
            have = stream_live = encode_stream(idx, pts, frame, key);
            if (have) { ++stream_encoded; stream_failures = 0; }
            else ++stream_failures;
        }
        release(idx);
        if (requeue_failed) {
            ca_log("C13 RGB capture lost a buffer; reopening capture");
            return false;
        }
        if (scaler_failed) {
            ca_log("C13 RGB scaler failed; reopening capture");
            return false;
        }
        if (stream_failures >= max_stream_failures) {
            ca_log("C13 live stream failed %u times in a row; reopening capture", stream_failures);
            return false;
        }
        return monitor();
    }

    bool live() const { return stream_live; }

    bool photo(std::vector<uint8_t> &jpeg)
    {
        unsigned idx;
        uint64_t pts;
        if (!dequeue(idx, pts)) return false;
        Encoder encoder;
        bool key;
        VIDEO_FRAME_INFO_S in = frame_info(idx, pts);
        bool ok = encoder.open(2, true, sw, sh, 30, 0, false) && encoder.encode(in, jpeg, key);
        release(idx);
        return ok;
    }

    bool start_recording(unsigned kbps, unsigned fps_limit, bool hevc, C13RecordSink record_sink)
    {
        if (rec_active) return true;
        Resources r = read_resources();
        if (r.cma_total_kb && r.cma_total_kb - r.cma_used_kb < record_cma_needed_kb) {
            ca_log("C13 recording refused: %u kB of CMA free, %u kB needed", r.cma_total_kb - r.cma_used_kb, record_cma_needed_kb);
            errno = ENOMEM;
            return false;
        }
        rec_fps = fps_limit < 1 || fps_limit > 30 ? 30 : fps_limit;
        rec_pacer.set_rate(rec_fps);
        if (!rec_enc.open(4, false, sw, sh, rec_fps, kbps, hevc, rec_fps, true, true)) {
            rec_enc.close();
            errno = EIO;
            return false;
        }
        const Resources after = read_resources();
        ca_log("C13 recording encoder took %d kB of CMA", int(after.cma_used_kb) - int(r.cma_used_kb));
        sink = std::move(record_sink);
        rec_quit = false; rec_lost = false; rec_failures = 0;
        last_encoded_us = now_us();
        rec_pending = -1;
        writer_quit = false;
        writer_queue.clear();
        if (!rec_writer.start([this] { writer_loop(); }) || !rec_thread.start([this] { record_loop(); })) {
            const int error = errno;
            ca_log("C13 recording threads could not start: %s", strerror(error));
            stop_recording();
            errno = error;
            return false;
        }
        rec_active = true;
        ca_log("C13 recording %ux%u at up to %u fps, %u kbps started", sw, sh, rec_fps, kbps);
        return true;
    }

    void stop_recording()
    {
        if (rec_thread.joinable()) {
            { std::lock_guard<std::mutex> g(rec_mutex); rec_quit = true; }
            rec_cv.notify_one();
            rec_thread.join();
        }
        if (rec_writer.joinable()) {
            { std::lock_guard<std::mutex> g(writer_mutex); writer_quit = true; }
            writer_cv.notify_all();
            rec_writer.join();   // writes what is still queued
        }
        if (rec_pending >= 0) { release(unsigned(rec_pending)); rec_pending = -1; }
        rec_enc.close();
        if (rec_active) ca_log("C13 recording stopped: %u encoded, %u dropped", rec_encoded.load(), rec_dropped.load());
        rec_active = false; rec_lost = false;
        rec_encoded = 0; rec_dropped = 0; logged_drops = 0;
        rec_window = 0; rec_encode_us = 0; rec_encode_max_us = 0;
    }

    bool recording_lost() const { return rec_lost; }
    bool set_zoom(unsigned step)
    {
        const C13Zoom zoom{step};
        VPSS_CROP_INFO_S crop{};
        crop.bEnable = step ? RK_TRUE : RK_FALSE;
        crop.enCropCoordinate = VPSS_CROP_ABS_COOR;
        crop.stCropRect = {int(zoom.x()), int(zoom.y()), zoom.width(), zoom.height()};
        return sdk("VPSS_SetChnCrop", RK_MPI_VPSS_SetChnCrop(0, 0, &crop));
    }
    unsigned width() const { return sw; }
    unsigned height() const { return sh; }

private:
    static constexpr unsigned buffers = 4;
    static constexpr unsigned max_stream_failures = 5;
    static constexpr uint64_t max_stall_us = 5000000;

    void close()
    {
        stop_recording();
        if (streaming) ctl(fd, VIDIOC_STREAMOFF, &type);
        streaming = false;
        stream_enc.close();
        if (grp_started) RK_MPI_VPSS_StopGrp(0);
        if (chn_enabled) RK_MPI_VPSS_DisableChn(0, 0);
        if (grp_created) RK_MPI_VPSS_DestroyGrp(0);
        grp_started = chn_enabled = grp_created = false;
        if (fd >= 0) { v4l2_requestbuffers req{}; req.type = type; req.memory = V4L2_MEMORY_DMABUF; ctl(fd, VIDIOC_REQBUFS, &req); ::close(fd); }
        fd = -1;
        for (auto &b : mb) if (b) { RK_MPI_SYS_MmzFree(b); b = nullptr; }
    }

    bool open_scaler(unsigned w, unsigned h)
    {
        VPSS_GRP_ATTR_S g{};
        g.u32MaxW = sw; g.u32MaxH = sh; g.enPixelFormat = RK_FMT_YUV420SP;
        g.enDynamicRange = DYNAMIC_RANGE_SDR8; g.stFrameRate = {-1, -1}; g.enCompressMode = COMPRESS_MODE_NONE;
        if (!sdk("VPSS_CreateGrp", RK_MPI_VPSS_CreateGrp(0, &g))) return false;
        grp_created = true;
        if (!sdk("VPSS_SetVProcDev", RK_MPI_VPSS_SetVProcDev(0, VIDEO_PROC_DEV_RGA))) return false;
        VPSS_CHN_ATTR_S c{};
        c.enChnMode = VPSS_CHN_MODE_USER; c.u32Width = w; c.u32Height = h;
        c.enVideoFormat = VIDEO_FORMAT_LINEAR; c.enPixelFormat = RK_FMT_YUV420SP;
        c.enDynamicRange = DYNAMIC_RANGE_SDR8; c.enCompressMode = COMPRESS_MODE_NONE;
        c.stFrameRate = {-1, -1}; c.u32Depth = 2; c.stAspectRatio.enMode = ASPECT_RATIO_NONE; c.u32FrameBufCnt = 3;
        if (!sdk("VPSS_SetChnAttr", RK_MPI_VPSS_SetChnAttr(0, 0, &c))) return false;
        if (!sdk("VPSS_EnableChn", RK_MPI_VPSS_EnableChn(0, 0))) return false;
        chn_enabled = true;
        if (!sdk("VPSS_StartGrp", RK_MPI_VPSS_StartGrp(0))) return false;
        grp_started = true;
        return true;
    }

    bool queue(unsigned idx)
    {
        v4l2_plane plane{};
        v4l2_buffer b{};
        b.type = type; b.memory = V4L2_MEMORY_DMABUF; b.index = idx; b.length = 1; b.m.planes = &plane;
        plane.m.fd = RK_MPI_MB_Handle2Fd(mb[idx]);
        plane.length = size;
        return ctl(fd, VIDIOC_QBUF, &b);
    }

    bool dequeue(unsigned &idx, uint64_t &pts)
    {
        pollfd pfd{fd, POLLIN, 0};
        int r;
        do { r = poll(&pfd, 1, 1500); } while (r < 0 && errno == EINTR);
        if (r <= 0) return false;
        v4l2_plane plane{};
        v4l2_buffer b{};
        b.type = type; b.memory = V4L2_MEMORY_DMABUF; b.length = 1; b.m.planes = &plane;
        if (!ctl(fd, VIDIOC_DQBUF, &b) || b.index >= buffers) return false;
        idx = b.index;
        pts = uint64_t(b.timestamp.tv_sec)*1000000 + b.timestamp.tv_usec;
        { std::lock_guard<std::mutex> g(refs_mutex); refs[idx] = 1; }
        // Rockit reads the buffer from its start, so an offset cannot be used.
        if ((b.flags & V4L2_BUF_FLAG_ERROR) || plane.data_offset || plane.bytesused < pitch*sh*3/2) {
            ca_log("C13 RGB capture: bad frame, flags %#x, %u bytes at offset %u", b.flags, plane.bytesused, plane.data_offset);
            release(idx);
            return false;
        }
        return true;
    }

    void hold(unsigned idx) { std::lock_guard<std::mutex> g(refs_mutex); ++refs[idx]; }
    // The last user returns the buffer to the driver.
    void release(unsigned idx)
    {
        std::lock_guard<std::mutex> g(refs_mutex);
        if (--refs[idx] || queue(idx)) return;
        ca_log("C13 RGB capture could not requeue buffer %u", idx);
        requeue_failed = true;
    }

    VIDEO_FRAME_INFO_S frame_info(unsigned idx, uint64_t pts) const
    {
        VIDEO_FRAME_INFO_S in{};
        auto &f = in.stVFrame;
        f.pMbBlk = mb[idx]; f.u32Width = sw; f.u32Height = sh; f.u32VirWidth = pitch; f.u32VirHeight = sh;
        f.enPixelFormat = RK_FMT_YUV420SP; f.enField = VIDEO_FIELD_FRAME; f.u64PTS = pts;
        return f.pMbBlk ? in : VIDEO_FRAME_INFO_S{};
    }

    bool encode_stream(unsigned idx, uint64_t pts, std::vector<uint8_t> &frame, bool &key)
    {
        VIDEO_FRAME_INFO_S in = frame_info(idx, pts), scaled{};
        const uint64_t started_us = now_us();
        if (!sdk("VPSS_SendFrame", RK_MPI_VPSS_SendFrame(0, 0, &in, 1000)) ||
            !sdk("VPSS_GetChnFrame", RK_MPI_VPSS_GetChnFrame(0, 0, &scaled, 1000))) {
            // If the frame still came out later, every picture after it would be one behind.
            scaler_failed = true;
            return false;
        }
        ++scaler_out;
        const uint64_t scaled_us = now_us();
        scale_us += scaled_us - started_us;
        bool ok = stream_enc.encode(scaled, frame, key);
        live_encode_us += now_us() - scaled_us;
        if (sdk("VPSS_ReleaseChnFrame", RK_MPI_VPSS_ReleaseChnFrame(0, 0, &scaled))) --scaler_out;
        return ok;
    }

    // The recorder frame rate can be capped below the capture rate; frames are chosen by time.
    bool record_due(uint64_t pts)
    {
        return rec_pacer.take(pts);
    }

    void offer_record(unsigned idx, uint64_t pts)
    {
        { std::lock_guard<std::mutex> g(rec_mutex);
          if (rec_pending >= 0) { ++rec_dropped; return; }
          hold(idx);
          rec_pending = int(idx);
          rec_pending_pts = pts;
          // The recording is always the full frame, whatever the live zoom.
          rec_pending_optics = ca_optics_sample_unzoomed(CA_CAL_WIDE, ca_lens1_hfov(1));
          timespec utc{};
          clock_gettime(CLOCK_REALTIME, &utc);
          rec_pending_optics.utc_us = uint64_t(utc.tv_sec)*1000000 + uint64_t(utc.tv_nsec)/1000; }
        rec_cv.notify_one();
    }

    void record_loop()
    {
        std::vector<uint8_t> out;
        for (;;) {
            unsigned idx;
            uint64_t pts;
            ca_optics optics;
            {
                std::unique_lock<std::mutex> g(rec_mutex);
                rec_cv.wait(g, [this] { return rec_pending >= 0 || rec_quit; });
                if (rec_quit) return;
                idx = unsigned(rec_pending); pts = rec_pending_pts; optics = rec_pending_optics;
                // Free the slot now so the next frame can wait while this one encodes; the buffer
                // stays held until release() below.
                rec_pending = -1;
            }
            VIDEO_FRAME_INFO_S in = frame_info(idx, pts);
            bool key;
            const uint64_t began_us = now_us();
            const bool encoded = rec_enc.encode(in, out, key);
            const uint64_t took_us = now_us() - began_us;
            if (took_us > rec_encode_max_us) rec_encode_max_us = took_us;
            if (encoded) {
                rec_failures = 0;
                last_encoded_us = began_us + took_us;
                rec_encode_us += took_us;
                ++rec_encoded;
                ++rec_window;
                queue_for_writer(out, pts, key, optics);
            } else {
                // Frames refused during one stall are not more failures, but a stall must end.
                if (rec_enc.busy()) ++rec_dropped;
                else ++rec_failures;
                if (!rec_lost && (rec_failures >= 5 || began_us + took_us - last_encoded_us > max_stall_us)) {
                    ca_log("C13 recording encoder failed %u times in a row, last frame %.1f s ago", rec_failures,
                           (began_us + took_us - last_encoded_us) / 1e6);
                    rec_lost = true;
                }
            }
            release(idx);
        }
    }

    // Hands the frame to the writer thread, so a slow disk never delays the encoder. A full
    // queue pauses the encoder, and the capture side then drops whole frames.
    void queue_for_writer(std::vector<uint8_t> &out, uint64_t pts, bool key, const ca_optics &optics)
    {
        std::unique_lock<std::mutex> g(writer_mutex);
        writer_cv.wait(g, [this] { return writer_queue.size() < writer_depth || writer_quit; });
        if (writer_quit) return;
        writer_queue.push_back({std::move(out), pts, key, optics});
        out.clear();
        g.unlock();
        writer_cv.notify_all();
    }

    void writer_loop()
    {
        for (;;) {
            Encoded frame;
            {
                std::unique_lock<std::mutex> g(writer_mutex);
                writer_cv.wait(g, [this] { return !writer_queue.empty() || writer_quit; });
                if (writer_queue.empty()) return;
                frame = std::move(writer_queue.front());
                writer_queue.pop_front();
            }
            writer_cv.notify_all();
            sink(frame.data.data(), frame.data.size(), frame.pts, frame.key, frame.optics);
        }
    }

    // Periodic resource log, and the guards that stop a recording or force a reopen
    // before a leak can take the camera down.
    bool monitor()
    {
        const uint64_t now = monotonic_s();
        if (now - last_stats_s < stats_interval_s) return true;
        const double secs = double(now - last_stats_s);
        last_stats_s = now;
        const Resources r = read_resources();
        const unsigned live = stream_encoded ? stream_encoded : 1, recorded = rec_window ? rec_window.load() : 1;
        ca_log("C13 RGB stats: capture %.1f fps, live %.1f fps (scale %.1f + encode %.1f ms), record %u encoded %u dropped "
               "(encode mean %.1f max %.1f ms), scaler frames out %d, RAM available %u kB, RSS %u kB, "
               "CMA %u/%u kB used, %u fds, %u threads",
               captured/secs, stream_encoded/secs, scale_us/1000.0/live, live_encode_us/1000.0/live,
               rec_encoded.load(), rec_dropped.load(), rec_encode_us.load()/1000.0/recorded, rec_encode_max_us.load()/1000.0,
               scaler_out, r.avail_kb, r.rss_kb, r.cma_used_kb, r.cma_total_kb, r.fds, r.threads);
        if (rec_active && ca_binlog_active()) {
            // Per-window recorder health in the flight log (64 character limit).
            const unsigned dropped = rec_dropped.load();
            char text[64];
            snprintf(text, sizeof text, "REC enc %u drop %u mean %.1f max %.1f ms", rec_window.load(),
                     dropped - logged_drops, rec_encode_us.load()/1000.0/recorded, rec_encode_max_us.load()/1000.0);
            ca_binlog_message(text);
            logged_drops = dropped;
        }
        captured = stream_encoded = 0;
        scale_us = live_encode_us = 0;
        rec_encode_us = 0; rec_encode_max_us = 0; rec_window = 0;
        if (rec_active && !rec_lost &&
            (r.avail_kb < low_ram_available_kb || (r.cma_total_kb && r.cma_total_kb - r.cma_used_kb < low_cma_free_kb))) {
            ca_log("C13 low memory (RAM available %u kB, CMA free %u kB): stopping the recording", r.avail_kb,
                   r.cma_total_kb - r.cma_used_kb);
            rec_lost = true;
        }
        if (scaler_out > 1) {
            ca_log("C13 RGB scaler holds %d frames; reopening capture", scaler_out);
            return false;
        }
        if (!baseline_set) {
            if (now - started_s >= baseline_after_s) { baseline = r; baseline_set = true; }
            return true;
        }
        return leak_check(r);
    }

    bool leak_check(const Resources &r)
    {
        const unsigned expected_threads = baseline.threads + (rec_active ? 2U : 0U);
        if (r.rss_kb > baseline.rss_kb + warn_rss_growth_kb)
            ca_log("C13 possible leak: RSS grew from %u to %u kB", baseline.rss_kb, r.rss_kb);
        if (r.fds > baseline.fds + warn_fd_growth)
            ca_log("C13 possible leak: open descriptors grew from %u to %u", baseline.fds, r.fds);
        if (r.threads > expected_threads + warn_thread_growth)
            ca_log("C13 possible leak: threads grew from %u to %u", expected_threads, r.threads);
        if (r.rss_kb > baseline.rss_kb + reopen_rss_growth_kb || r.fds > baseline.fds + reopen_fd_growth) {
            ca_log("C13 resource growth exceeds the limit; reopening capture to release it");
            return false;
        }
        return true;
    }

    int fd{-1};
    v4l2_buf_type type{V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE};
    unsigned sw{}, sh{}, pitch{}, size{}, fps{30};
    FramePacer stream_pacer;
    MB_BLK mb[buffers]{};
    std::mutex refs_mutex;
    unsigned refs[buffers]{};
    bool streaming{}, grp_created{}, chn_enabled{}, grp_started{}, stream_live{};
    std::atomic<bool> requeue_failed{false};
    Encoder stream_enc;
    int scaler_out{};
    bool scaler_failed{};
    unsigned captured{}, stream_encoded{}, stream_failures{};
    unsigned rec_fps{30};
    FramePacer rec_pacer;
    uint64_t scale_us{}, live_encode_us{};
    uint64_t started_s{}, last_stats_s{};
    bool baseline_set{};
    Resources baseline;

    struct Encoded { std::vector<uint8_t> data; uint64_t pts; bool key; ca_optics optics; };
    static constexpr size_t writer_depth = 4;
    Worker rec_writer;
    std::mutex writer_mutex;
    std::condition_variable writer_cv;
    std::deque<Encoded> writer_queue;
    bool writer_quit{};
    Encoder rec_enc;
    C13RecordSink sink;
    Worker rec_thread;
    std::mutex rec_mutex;
    std::condition_variable rec_cv;
    int rec_pending{-1};
    uint64_t rec_pending_pts{};
    ca_optics rec_pending_optics{};
    bool rec_quit{};
    std::atomic<bool> rec_active{false}, rec_lost{false};
    std::atomic<unsigned> rec_encoded{0}, rec_dropped{0}, rec_window{0};
    unsigned logged_drops{0};
    std::atomic<uint64_t> rec_encode_us{0}, rec_encode_max_us{0};
    unsigned rec_failures{};
    uint64_t last_encoded_us{};
};
}

struct C13Pipeline::State {
    int fd{-1};
    unsigned stream{}, width{}, height{}, fps{}, pitch{}, sw{}, sh{}, count{};
    v4l2_buf_type type{V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE};
    // Spare buffers ride out a slow encoder; with too few the rkcif driver stalls ("not active buffer").
    static constexpr unsigned thermal_buffers = 8;
    struct { uint8_t *data{}; size_t length{}; } buffers[thermal_buffers];
    bool streaming{}, have_image{};
    FramePacer pacer;  // thermal: keeps the frames the fps cap needs
    VIDEO_FRAME_INFO_S input{};
    uint8_t *pixels{};
    std::vector<unsigned> xmap;
    Encoder encoder;
    std::unique_ptr<RgbPath> rgb;
    ~State()
    {
        rgb.reset();
        encoder.close();
        if (streaming) ctl(fd, VIDIOC_STREAMOFF, &type);
        for (auto &b : buffers) if (b.data) munmap(b.data, b.length);
        if (fd >= 0) close(fd);
        if (input.stVFrame.pMbBlk) RK_MPI_SYS_MmzFree(input.stVFrame.pMbBlk);
    }
    bool queue(unsigned index)
    {
        v4l2_plane plane{};
        v4l2_buffer b{};
        b.type = type; b.memory = V4L2_MEMORY_MMAP; b.index = index;
        b.length = 1; b.m.planes = &plane;
        return ctl(fd, VIDIOC_QBUF, &b);
    }
    void convert(const uint8_t *src, bool rotate)
    {
        for (unsigned y = 0; y < height; ++y) {
            unsigned sy = y*sh/height;
            const uint8_t *row = src + sy*pitch;
            unsigned dy = rotate ? height - 1 - y : y;
            uint8_t *dst = pixels + dy*width;
            if (!rotate && stream == 0 && sw == width) memcpy(dst, row, width);
            else for (unsigned x = 0; x < width; ++x) {
                unsigned sx = xmap[rotate ? width - 1 - x : x];
                dst[x] = row[sx*(stream ? 2 : 1)];
            }
            if (y & 1) continue;
            dst = pixels + (input.stVFrame.u32VirHeight+dy/2)*width;
            if (!stream) row = src + (sh+sy/2)*pitch;
            for (unsigned x = 0; x < width; x += 2) {
                unsigned pos = xmap[rotate ? width - 2 - x : x] & ~1U;
                dst[x] = stream ? row[2*pos+1] : row[pos];
                dst[x+1] = stream ? row[2*pos+3] : row[pos+1];
            }
        }
    }
};

C13Pipeline::C13Pipeline() : s(new State) {}
C13Pipeline::~C13Pipeline() = default;
bool C13Pipeline::start_media() { return sdk("SYS_Init", RK_MPI_SYS_Init()); }
void C13Pipeline::stop_media() { RK_MPI_SYS_Exit(); }

bool C13Pipeline::open(unsigned stream, unsigned w, unsigned h, unsigned fps, unsigned kbps, bool hevc)
{
    State &v = *s;
    v.stream = stream; v.width = w; v.height = h; v.fps = fps; v.pacer.set_rate(fps);
    if (!stream) {
        v.rgb.reset(new RgbPath);
        return v.rgb->open(w, h, fps, kbps, hevc);
    }
    v.fd = ::open(stream ? "/dev/video0" : "/dev/video22", O_RDWR|O_NONBLOCK|O_CLOEXEC);
    v4l2_format f{}; f.type = v.type;
    if (v.fd < 0 || !ctl(v.fd, VIDIOC_G_FMT, &f)) return false;
    // On a factory cold boot rkcif has no capture format until its first consumer sets it.
    if (stream && !f.fmt.pix_mp.pixelformat) {
        f.fmt.pix_mp.width = 640;
        f.fmt.pix_mp.height = 512;
        f.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_YUYV;
        f.fmt.pix_mp.field = V4L2_FIELD_NONE;
        if (!ctl(v.fd, VIDIOC_S_FMT, &f)) {
            ca_log("C13 thermal capture format: %s", strerror(errno));
            return false;
        }
    }
    const auto &p = f.fmt.pix_mp;
    v.pitch = p.plane_fmt[0].bytesperline; v.sw = p.width; v.sh = p.height;
    if (p.pixelformat != (stream ? V4L2_PIX_FMT_YUYV : V4L2_PIX_FMT_NV12) ||
        p.num_planes != 1 || v.sw < w || v.sh < h || ((v.sw|v.sh|w|h)&1) ||
        v.sw > 4096 || v.sh > 4096 || v.pitch < v.sw*(stream ? 2U : 1U)) return false;
    v.xmap.resize(w);
    for (unsigned x = 0; x < w; ++x) v.xmap[x] = x*v.sw/w;
    v4l2_requestbuffers req{}; req.count = State::thermal_buffers; req.type = v.type; req.memory = V4L2_MEMORY_MMAP;
    if (!ctl(v.fd, VIDIOC_REQBUFS, &req) || !req.count || req.count > State::thermal_buffers) return false;
    v.count = req.count;
    for (unsigned i = 0; i < req.count; ++i) {
        v4l2_plane plane{}; v4l2_buffer b{};
        b.type = v.type; b.memory = V4L2_MEMORY_MMAP; b.index = i; b.length = 1; b.m.planes = &plane;
        if (!ctl(v.fd, VIDIOC_QUERYBUF, &b)) return false;
        void *map = mmap(nullptr, plane.length, PROT_READ|PROT_WRITE, MAP_SHARED, v.fd, plane.m.mem_offset);
        if (map == MAP_FAILED) return false;
        v.buffers[i] = {static_cast<uint8_t *>(map), plane.length};
        if (!v.queue(i)) return false;
    }
    if (!ctl(v.fd, VIDIOC_STREAMON, &v.type)) return false;
    v.streaming = true;
    auto &in = v.input.stVFrame;
    in.u32VirHeight = (h + 15U) & ~15U;
    if (!sdk("MmzAlloc", RK_MPI_SYS_MmzAlloc(&in.pMbBlk, nullptr, nullptr, w*in.u32VirHeight*3/2))) return false;
    v.pixels = static_cast<uint8_t *>(RK_MPI_MB_Handle2VirAddr(in.pMbBlk));
    if (!v.pixels) return false;
    if (in.u32VirHeight != h) {
        memset(v.pixels + w*h, 16, w*(in.u32VirHeight-h));
        memset(v.pixels + w*(in.u32VirHeight+h/2), 128, w*(in.u32VirHeight-h)/2);
    }
    in.u32Width = in.u32VirWidth = w;
    in.u32Height = h;
    in.enPixelFormat = RK_FMT_YUV420SP;
    in.enField = VIDEO_FIELD_FRAME;
    return v.encoder.open(stream, false, w, h, fps, kbps, hevc);
}


bool C13Pipeline::video(std::vector<uint8_t> &frame, uint64_t &pts, bool &key, bool &have, bool rotate)
{
    State &v = *s;
    if (v.rgb) return v.rgb->video(frame, pts, key, have);
    have = true;
    pollfd pfd{v.fd, POLLIN, 0};
    int r;
    do { r = poll(&pfd, 1, 1500); } while (r < 0 && errno == EINTR);
    static unsigned reported;
    auto fail = [&](const char *why) { if (reported++ < 20) ca_log("C13 thermal capture: %s", why); return false; };
    if (r <= 0) return fail("no frame for 1.5 s");
    v4l2_buffer b{}; v4l2_plane plane{};
    b.type = v.type; b.memory = V4L2_MEMORY_MMAP; b.length = 1; b.m.planes = &plane;
    if (!ctl(v.fd, VIDIOC_DQBUF, &b) || b.index >= v.count) return fail("dequeue failed");
    bool valid = !(b.flags & V4L2_BUF_FLAG_ERROR) && plane.bytesused <= v.buffers[b.index].length &&
        plane.data_offset <= plane.bytesused && uint64_t(v.pitch)*(v.stream ? v.sh : v.sh+v.sh/2)
        <= plane.bytesused-plane.data_offset;
    pts = uint64_t(b.timestamp.tv_sec)*1000000 + b.timestamp.tv_usec;
    // The sensor runs at its own rate; encode only the frames the configured rate needs.
    if (valid && !v.pacer.take(pts)) {
        have = false;
        return v.queue(b.index) || fail("requeue failed");
    }
    if (valid) v.convert(v.buffers[b.index].data + plane.data_offset, rotate);
    if (!v.queue(b.index)) return fail("requeue failed");
    if (!valid) return fail(b.flags & V4L2_BUF_FLAG_ERROR ? "driver flagged the frame as bad" : "frame has the wrong size");
    pts = uint64_t(b.timestamp.tv_sec)*1000000 + b.timestamp.tv_usec;
    v.input.stVFrame.u64PTS = pts;
    v.have_image = true;
    return v.encoder.encode(v.input, frame, key);
}

bool C13Pipeline::live() const { return !s->rgb || s->rgb->live(); }

bool C13Pipeline::capture_size(unsigned &w, unsigned &h) const
{
    if (!s->rgb) return false;
    w = s->rgb->width(); h = s->rgb->height();
    return true;
}

bool C13Pipeline::start_recording(unsigned kbps, unsigned fps, bool hevc, C13RecordSink sink)
{
    return s->rgb && s->rgb->start_recording(kbps, fps, hevc, std::move(sink));
}

void C13Pipeline::stop_recording() { if (s->rgb) s->rgb->stop_recording(); }
bool C13Pipeline::recording_lost() const { return s->rgb && s->rgb->recording_lost(); }

bool C13Pipeline::set_zoom(unsigned step) { return s->rgb && s->rgb->set_zoom(step); }

bool C13Pipeline::photo(std::vector<uint8_t> &jpeg)
{
    State &v = *s;
    if (v.rgb) return v.rgb->photo(jpeg);
    Encoder encoder;
    bool key;
    return v.have_image && encoder.open(2 + v.stream, true, v.width, v.height, v.fps, 0, false) &&
           encoder.encode(v.input, jpeg, key);
}
