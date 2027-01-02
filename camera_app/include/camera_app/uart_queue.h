#pragma once
/* Frames for the gimbal MCU that its UART does not take at once. Nothing here waits, because the control loop
 * also times the stops. With replacement firmware a stop or a disarm goes ahead of everything that waits, and
 * motion that it overtakes is dropped, so that the gimbal cannot move again after it. For stock firmware the
 * order never changes. */
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include "apcam/gimbal_mcu_link.h"

class ca_uart_queue {
public:
    enum kind : uint8_t { OTHER, MOTION, STOP, DISARM };

    // Of a whole private frame: 11 bytes of header, the payload, two of CRC.
    static kind classify(const uint8_t *frame, size_t length)
    {
        if (length < 13 || frame[9] != 0x6b) return OTHER;
        const uint8_t *payload = frame + 11;
        const size_t size = length - 13;
        if (frame[10] == APCAM_GMCU_DISARM) return DISARM;
        if (frame[10] == 0x06) return still(payload, size);
        if (frame[10] == 0x07) return MOTION;
        if (frame[10] != 0x16 || size < 10) return OTHER;
        const uint8_t opcode = payload[7];  // a SIYI SDK packet
        if (opcode == 0x07) return still(payload + 8, size - 10);
        return opcode == 0x08 || opcode == 0x0e || opcode == 0x40 || opcode == 0x55 || opcode == 0x56 ? MOTION : OTHER;
    }

    // 0 when written or waiting. EAGAIN when there is no room.
    int send(int fd, const uint8_t *frame, size_t length, bool urgent_first)
    {
        if (length > FRAME) { errno = EMSGSIZE; return -1; }
        const kind type = classify(frame, length);
        const bool urgent = urgent_first && type >= STOP;
        if (urgent) {
            // An unfinished frame stays, or the MCU would lose the next one too.
            for (unsigned i = started(); i < count_;) {
                const kind waiting = at(i).type;
                if (waiting == MOTION || waiting == STOP || waiting == type) remove(i);
                else i++;
            }
            if (count_ == FRAMES) remove(count_ - 1);
        }
        if (count_ == FRAMES && flush(fd, urgent_first) < 0) return -1;
        if (count_ == FRAMES) { errno = EAGAIN; return -1; }
        unsigned place = count_;
        if (urgent) {
            place = started();
            while (place < count_ && at(place).type == DISARM) place++;
        }
        for (unsigned i = count_++; i > place; i--) at(i) = at(i - 1);
        slot &item = at(place);
        memcpy(item.data, frame, length);
        item.length = length;
        item.sent = 0;
        item.type = type;
        return flush(fd, urgent_first);
    }

    int flush(int fd, bool urgent_first)
    {
        while (count_) {
            slot &item = at(0);
            // Keep the driver's own queue short, as nothing overtakes that: 512 bytes take 22 ms.
#ifdef TIOCOUTQ    // Cygwin's simulator has none
            int waiting = 0;
            if (urgent_first && !item.sent && item.type < STOP && ioctl(fd, TIOCOUTQ, &waiting) == 0 && waiting > 512) return 0;
#else
            (void)urgent_first;
#endif
            const ssize_t written = write(fd, item.data + item.sent, item.length - item.sent);
            if (written < 0 && errno == EINTR) continue;
            if (written < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
                const int error = errno;
                count_ = 0;
                errno = error;
                return -1;
            }
            if (written <= 0) return 0;
            item.sent += written;
            if (item.sent == item.length) remove(0);
        }
        return 0;
    }

    bool empty() const { return !count_; }

private:
    static constexpr unsigned FRAMES = 32;  // 0.4 s of full frames
    static constexpr size_t FRAME = 268;
    struct slot {
        uint16_t length, sent;
        kind type;
        uint8_t data[FRAME];
    };
    static kind still(const uint8_t *rates, size_t size) { return size == 2 && !rates[0] && !rates[1] ? STOP : MOTION; }
    slot &at(unsigned i) { return slots_[(first_ + i) % FRAMES]; }
    unsigned started() { return count_ && at(0).sent ? 1 : 0; }
    void remove(unsigned i)
    {
        if (!i) first_ = (first_ + 1) % FRAMES;
        else for (; i + 1 < count_; i++) at(i) = at(i + 1);
        count_--;
    }

    slot slots_[FRAMES];
    unsigned first_, count_;
};
