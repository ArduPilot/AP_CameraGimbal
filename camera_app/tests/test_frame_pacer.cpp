/* FramePacer: which frames survive a frame-rate cap. Needs no hardware. */
#include "../src/backends/c13/frame_pacer.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>

/* Frames from a source at source_fps for seconds, each timestamp moved by up to +/-jitter_us. */
static unsigned kept(FramePacer &pacer, unsigned source_fps, unsigned seconds, unsigned jitter_us, uint64_t start = 1000000)
{
    uint32_t seed = 12345;
    const uint64_t period = 1000000ULL / source_fps;
    unsigned count = 0;
    for (uint64_t i = 0; i < (uint64_t)source_fps * seconds; i++) {
        seed = seed * 1664525U + 1013904223U;
        int64_t jitter = jitter_us ? (int64_t)(seed >> 8) % (2 * jitter_us + 1) - jitter_us : 0;
        count += pacer.take(start + i * period + jitter);
    }
    return count;
}

static void near_count(unsigned actual, unsigned expected, unsigned tolerance)
{
    if (actual + tolerance < expected || actual > expected + tolerance)
        fprintf(stderr, "kept %u frames, expected %u +/- %u\n", actual, expected, tolerance);
    assert(actual + tolerance >= expected && actual <= expected + tolerance);
}

int main(void)
{
    {   // half rate keeps every other frame
        FramePacer p(15);
        near_count(kept(p, 30, 60, 0), 900, 1);
        FramePacer q(15);
        bool pattern[8];
        for (int i = 0; i < 8; i++) pattern[i] = q.take(1000000 + (uint64_t)i * 33333);
        for (int i = 2; i < 8; i++) assert(pattern[i] == pattern[i - 2] && pattern[i] != pattern[i - 1]);
    }
    {   // a rate that does not divide the source rate still averages out
        FramePacer p(16);
        near_count(kept(p, 30, 60, 0), 960, 2);
    }
    {   // timestamp jitter keeps the average rate and, thanks to the early allowance, an even cadence
        FramePacer p(15);
        near_count(kept(p, 30, 60, 4000), 900, 3);
        FramePacer q(16);
        near_count(kept(q, 30, 60, 4000), 960, 3);
        // consecutive kept frames stay within a period plus the jitter, never a whole extra source frame
        FramePacer r(15);
        uint32_t seed = 777;
        uint64_t last = 0, widest = 0;
        for (uint64_t i = 0; i < 1800; i++) {
            seed = seed * 1664525U + 1013904223U;
            const uint64_t t = 1000000 + i * 33333 + (seed >> 8) % 8001 - 4000;
            if (!r.take(t)) continue;
            if (last && t - last > widest) widest = t - last;
            last = t;
        }
        if (widest > 66666 + 8000 + 100) fprintf(stderr, "widest gap %llu us\n", (unsigned long long)widest);
        assert(widest <= 66666 + 8000 + 100);
    }
    {   // a rate at or above the source rate keeps everything
        FramePacer p(30);
        assert(kept(p, 30, 10, 3000) == 300);
        FramePacer q(40);
        assert(kept(q, 30, 10, 3000) == 300);
        FramePacer r(0);
        assert(kept(r, 30, 10, 0) == 300);
    }
    {   // a slower source than the cap's assumption (25 fps down to 10)
        FramePacer p(10, 30);
        near_count(kept(p, 25, 60, 0), 600, 2);
    }
    {   // after a stall the next frame is kept, with no burst of catch-up frames
        FramePacer p(15);
        uint64_t t = 1000000;
        for (int i = 0; i < 30; i++, t += 33333) p.take(t);
        t += 5000000; // a 5 s stall
        assert(p.take(t));
        t += 33333;
        assert(!p.take(t));
        t += 33333;
        assert(p.take(t));
    }
    {   // a clock that steps back is followed, not waited out
        FramePacer p(15);
        uint64_t t = 3600ULL * 1000000;
        for (int i = 0; i < 30; i++, t += 33333) p.take(t);
        t = 1000000; // an hour earlier
        assert(p.take(t));
        unsigned count = 0;
        for (int i = 1; i <= 60; i++) count += p.take(t + (uint64_t)i * 33333);
        near_count(count, 30, 1);
    }
    {   // changing the rate starts afresh
        FramePacer p(15);
        kept(p, 30, 5, 0);
        p.set_rate(10);
        assert(p.period_us() == 100000);
        near_count(kept(p, 30, 30, 0, 90000000), 300, 1);
    }
    printf("frame pacer tests passed\n");
    return 0;
}
