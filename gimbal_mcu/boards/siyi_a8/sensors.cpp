// IMU and three absolute encoders on SPI2, read by DMA once per tick.
//
// Only the sensor interrupt touches the bus: the tick asks it to begin a round, so neither can
// cut into the other's chip selects. An encoder reply has no parity or status that we know of,
// and a lost or extra byte would shift every later angle. So each round starts with an empty
// receiver, counts every byte, and ends by reading the IMU's fixed identity. A round that
// fails any of these gives no frame at all.
// Encoder registers are never written: they hold the electrical zero of this unit
// [electrical_offset_encoder]. Only two words are ever sent to an encoder: the 0x0000 angle
// read, and at the start 0x4000 | register << 8, which stock uses to read a register
// (0x08011E00). Stock writes with 0x8000 (0x08011E58), which appears nowhere here.
#include <string.h>

#include "board.h"
#include "registers.h"

namespace Siyi_A8 {

namespace {

struct Register_Setup {
    uint8_t address, mask, value;
};
// [imu.setup]. A start writes them in this order, and so does a repair.
constexpr Register_Setup IMU_SETUP[] = {
    {0x4C, 0x80, 0x80}, {0x4E, 0x0C, 0x0C}, {0x4E, 0x0F, 0x0F}, {0x50, 0xFF, 0x42}, {0x4F, 0xFF, 0x42}, {0x52, 0xFF, 0x11}};
constexpr uint8_t SETUP_COUNT = sizeof(IMU_SETUP) / sizeof(IMU_SETUP[0]);
constexpr uint8_t SETUP_FIRST = 0x4C, SETUP_LENGTH = 7;  // one read covers them all
// The same table as one little-endian number, so that a check takes two comparisons.
constexpr uint64_t setup_bits(uint8_t Register_Setup::*part)
{
    uint64_t bits = 0;
    for (const Register_Setup &setup : IMU_SETUP) {
        bits |= static_cast<uint64_t>(setup.*part) << 8 * (setup.address - SETUP_FIRST);
    }
    return bits;
}
constexpr uint64_t SETUP_MASK = setup_bits(&Register_Setup::mask), SETUP_VALUE = setup_bits(&Register_Setup::value);
constexpr uint32_t IMU_SETTLE_US = 50000;  // stock's wait after the setup

constexpr uint8_t IMU_WHO_AM_I = 0x75, IMU_ID = 0x3D;  // [imu.who_am_i]

// Command bytes: IMU read from 0x1D [imu.sample_read], encoder 0x0000.
const uint8_t IMU_COMMAND[15] = {0x80 | 0x1D};
const uint8_t ENCODER_COMMAND[2] = {0, 0};
const uint8_t SETUP_CHECK[1 + SETUP_LENGTH] = {0x80 | SETUP_FIRST};
const uint8_t IDENTITY_CHECK[2] = {0x80 | IMU_WHO_AM_I, 0};

struct Device {
    uint32_t port;
    uint32_t pin;
    uint32_t length;
    const uint8_t *command;
};

// [imu.chip_select] [angle.chip_select]. First the IMU's setup registers, of which stock checks
// one before each sample (board-check item 8), then the sample, then enum Encoder, and last the
// identity.
const Device DEVICES[] = {
    {GPIOC, 10, sizeof(SETUP_CHECK), SETUP_CHECK}, {GPIOC, 10, sizeof(IMU_COMMAND), IMU_COMMAND},
    {GPIOB, 3, 2, ENCODER_COMMAND}, {GPIOB, 4, 2, ENCODER_COMMAND}, {GPIOB, 5, 2, ENCODER_COMMAND},
    {GPIOC, 10, 2, IDENTITY_CHECK}};
constexpr uint8_t DEVICE_COUNT = 6, IDENTITY = 5;
constexpr uint8_t SAMPLE = 1, FIRST_ENCODER = 2;
constexpr uint8_t IDLE = 0xFF;
constexpr uint8_t STUCK_LIMIT = 20;
constexpr uint32_t IMU_STALE_US = 1000000;

constexpr uint32_t RX = dma1_channel(4), TX = dma1_channel(5);

volatile uint8_t active = IDLE;  // written by the sensor interrupt only
volatile bool round_wanted;
bool intact;  // no byte too many or too few in this round
alignas(4) uint8_t spi_receive[DEVICE_COUNT][16];
Sensor_Frame frames[2];
volatile uint8_t newest;
volatile uint32_t completed;  // rounds, with or without a frame
volatile uint32_t accepted;   // frames
volatile uint32_t timeouts;
volatile uint32_t rejected;
uint8_t stuck[ENCODER_COUNT];
uint32_t last_imu[4];
uint64_t imu_changed_us;
bool imu_ok;
uint8_t imu_id_read;
Encoder_Registers registers;
uint64_t setup_read;    // as last read
uint8_t setup_write[2];
uint8_t setup_step = SETUP_COUNT;  // which entry of IMU_SETUP this round writes. At the end it reads them
bool setup_lost;                   // the last read was wrong
uint64_t imu_good_from_us;         // samples before this do not count

void select(const Device &device, bool on)
{
    reg32(device.port + GPIO_SET) = 1U << (device.pin + (on ? 16 : 0));
}

void deselect_all()
{
    for (const Device &device : DEVICES) {
        select(device, false);
    }
}

void transfer(uint8_t index)
{
    const Device &device = DEVICES[index];
    active = index;
    reg32(RX + DMA_CTRL) = DMA_PRIORITY_HIGH | DMA_MEMORY_STEP | DMA_DONE_IRQ;
    reg32(TX + DMA_CTRL) = DMA_PRIORITY_HIGH | DMA_MEMORY_STEP | DMA_TO_PERIPHERAL;
    reg32(RX + DMA_MEMORY) = reinterpret_cast<uint32_t>(spi_receive[index]);
    const bool writing = index == 0 && setup_step < SETUP_COUNT;
    const uint8_t *command = writing ? setup_write : device.command;
    const uint32_t length = writing ? sizeof(setup_write) : device.length;
    reg32(TX + DMA_MEMORY) = reinterpret_cast<uint32_t>(command);
    reg32(RX + DMA_COUNT) = length;
    reg32(TX + DMA_COUNT) = length;
    select(device, true);
    reg32(RX + DMA_CTRL) = DMA_PRIORITY_HIGH | DMA_MEMORY_STEP | DMA_DONE_IRQ | DMA_ENABLE;
    reg32(TX + DMA_CTRL) =
        DMA_PRIORITY_HIGH | DMA_MEMORY_STEP | DMA_TO_PERIPHERAL | DMA_ENABLE;
}

bool byte_waiting()
{
    return (reg32(SPI2_STS) & SPI_RX_READY) != 0;
}

// Cuts off an old round, if any, and starts a new one with an empty receiver.
void begin_round()
{
    reg32(RX + DMA_CTRL) = 0;
    reg32(TX + DMA_CTRL) = 0;
    reg32(DMA1 + DMA_CLEAR) = dma_flags(4) | dma_flags(5);
    if (active != IDLE) {
        // Stock waits for ever here with the last motor vector applied. This abort is
        // the bound: a transfer may never outlive one tick.
        deselect_all();
        timeouts = timeouts + 1;
    }
    reg32(SPI2_CTRL1) = SPI_RUN & ~0x40U;
    reg32(SPI2_CTRL1) = SPI_RUN;
    reg_touch(SPI2_DAT);
    spi_receive[IDENTITY][1] = 0;
    intact = !byte_waiting();
    transfer(0);
}

int16_t big_endian(const uint8_t *p)
{
    return static_cast<int16_t>(p[0] << 8 | p[1]);
}

uint8_t setup_value(const Register_Setup &setup)
{
    const uint8_t kept = static_cast<uint8_t>(setup_read >> 8 * (setup.address - SETUP_FIRST) & ~setup.mask);
    return kept | setup.value;
}

// A sensor that was reset has lost scales and filters as well as power. One wrong read costs its
// sample. After a second every register is written again, one a round, and then the sensor has
// time to start. Samples count again when all registers read right and that time is over.
bool setup_good(uint64_t now)
{
    bool good = false;
    if (setup_step < SETUP_COUNT) {
        setup_step++;
        imu_good_from_us = now + IMU_SETTLE_US;
    } else {
        memcpy(&setup_read, &spi_receive[0][1], sizeof(setup_read));
        good = (setup_read & SETUP_MASK) == SETUP_VALUE;
        setup_step = imu_ok && !good && setup_lost ? 0 : SETUP_COUNT;
        setup_lost = !good && !setup_lost;
    }
    if (setup_step < SETUP_COUNT) {
        setup_write[0] = IMU_SETUP[setup_step].address;
        setup_write[1] = setup_value(IMU_SETUP[setup_step]);
    }
    return good && now >= imu_good_from_us;
}

// False if the round cannot be trusted. The last frame then stays as it is.
bool finish()
{
    completed = completed + 1;
    if (!intact || spi_receive[IDENTITY][1] != IMU_ID) {
        rejected = rejected + 1;
        return false;
    }
    const uint64_t now = time_us();
    Sensor_Frame &frame = frames[newest ^ 1];
    frame.time_us = now;

    const bool set_up = setup_good(now);

    const uint8_t *imu = &spi_receive[SAMPLE][1];
    uint32_t words[4];  // the 14 bytes at imu, and one on each side that does not count
    memcpy(words, imu - 1, sizeof(words));
    words[0] &= 0xFFFFFF00;
    words[3] &= 0x00FFFFFF;
    uint32_t changed = 0;
    for (uint8_t i = 0; i < 4; i++) {
        changed |= words[i] ^ last_imu[i];
        last_imu[i] = words[i];
    }
    imu_changed_us = changed != 0 ? now : imu_changed_us;
    frame.imu_valid = imu_ok && set_up && now - imu_changed_us < IMU_STALE_US;
    frame.temperature_raw = big_endian(imu);
    for (uint8_t i = 0; i < 3; i++) {
        frame.accel_raw[i] = big_endian(imu + 2 + 2 * i);
        frame.gyro_raw[i] = big_endian(imu + 8 + 2 * i);
    }

    uint16_t word[ENCODER_COUNT];
    for (uint8_t i = 0; i < ENCODER_COUNT; i++) {
        word[i] = static_cast<uint16_t>(spi_receive[FIRST_ENCODER + i][0] << 8 |
                                        spi_receive[FIRST_ENCODER + i][1]);
    }
    // One encoder may rest at zero. All three at once means the data line is held low.
    const bool line_low = (word[0] | word[1] | word[2]) == 0;
    for (uint8_t i = 0; i < ENCODER_COUNT; i++) {
        if (line_low || word[i] == 0xFFFF) {
            stuck[i] = stuck[i] < STUCK_LIMIT ? stuck[i] + 1 : STUCK_LIMIT;
        } else {
            stuck[i] = 0;
        }
        frame.encoder_raw[i] = word[i] >> 4;  // [angle.read]
        frame.encoder_valid[i] = stuck[i] < STUCK_LIMIT;
    }
    newest = newest ^ 1;
    accepted = accepted + 1;
    return true;
}

// Polled byte exchange for setup only. Returns false on timeout.
bool exchange(uint8_t out, uint8_t &in)
{
    reg32(SPI2_DAT) = out;
    for (uint32_t i = 0; i < 100000; i++) {
        if ((reg32(SPI2_STS) & SPI_RX_READY) != 0) {
            in = static_cast<uint8_t>(reg32(SPI2_DAT));
            return true;
        }
    }
    return false;
}

bool imu_access(uint8_t address, uint8_t out, uint8_t &in)
{
    select(DEVICES[0], true);
    const bool ok = exchange(address, in) && exchange(out, in);
    delay_us(2);
    select(DEVICES[0], false);
    delay_us(2);
    return ok;
}

bool imu_read(uint8_t address, uint8_t &value)
{
    return imu_access(0x80 | address, 0, value);
}

bool imu_write(uint8_t address, uint8_t value)
{
    uint8_t unused;
    return imu_access(address, value, unused);
}

bool imu_set(const Register_Setup &setup)
{
    uint8_t value;
    if (!imu_read(setup.address, value)) {
        return false;
    }
    const uint8_t wanted = static_cast<uint8_t>((value & ~setup.mask) | setup.value);
    return imu_write(setup.address, wanted) && imu_read(setup.address, value) && value == wanted;
}

bool encoder_word(const Device &device, uint8_t high, uint8_t &value)
{
    uint8_t low;
    select(device, true);
    const bool ok = exchange(high, value) && exchange(0, low);
    delay_us(2);
    select(device, false);
    delay_us(2);
    return ok;
}

// The value comes in the high byte of the next word, as in stock. Stops at the first
// transfer that hangs, so a dead bus costs one timeout.
void encoder_registers_read()
{
    for (uint8_t i = 0; i < ENCODER_COUNT; i++) {
        const Device &device = DEVICES[FIRST_ENCODER + i];
        for (uint8_t r = 0; r < ENCODER_REGISTERS; r++) {
            uint8_t unused, first, second;
            const uint8_t command = static_cast<uint8_t>(0x40 | r);
            if (!encoder_word(device, command, unused) || !encoder_word(device, 0, first) ||
                !encoder_word(device, command, unused) || !encoder_word(device, 0, second)) {
                return;
            }
            registers.value[i][r] = second;
            registers.same[i] |= (first == second ? 1U : 0U) << r;
        }
    }
    registers.complete = true;
}

// [imu.setup] [imu.who_am_i]
bool imu_setup()
{
    uint8_t &id = imu_id_read;
    if (!imu_write(0x76, 0) || !imu_read(IMU_WHO_AM_I, id) || id != IMU_ID || !imu_write(0x11, 1)) {
        return false;
    }
    delay_us(100000);
    bool ok = true;
    for (const Register_Setup &setup : IMU_SETUP) {
        ok = ok && imu_set(setup);
    }
    ok = ok && imu_write(0x76, 0);
    delay_us(IMU_SETTLE_US);
    return ok;
}

}  // namespace

void sensors_init()
{
    deselect_all();
    reg32(SPI2_CTRL2) = 0;
    reg32(SPI2_CTRL1) = SPI_SETUP;
    delay_us(400000);
    imu_ok = imu_setup();
    encoder_registers_read();

    reg32(SPI2_CTRL1) = SPI_SETUP & ~0x40U;  // disable while the divider changes
    reg32(SPI2_CTRL1) = SPI_RUN & ~0x40U;
    reg32(SPI2_CTRL2) = 3;  // DMA in both directions
    reg32(SPI2_CTRL1) = SPI_RUN;
    reg_touch(SPI2_DAT);
    reg32(RX + DMA_PERIPHERAL) = SPI2_DAT;
    reg32(TX + DMA_PERIPHERAL) = SPI2_DAT;
    reg32(DMA1 + DMA_CLEAR) = dma_flags(4) | dma_flags(5);
    *reinterpret_cast<volatile uint8_t *>(NVIC_IPR + IRQ_SPI_DMA) = 0x40;
    reg32(NVIC_ISER) = 1U << IRQ_SPI_DMA;
}

void sensors_start()
{
    round_wanted = true;
    reg32(NVIC_SET_PENDING) = 1U << IRQ_SPI_DMA;
}

bool sensors_running()
{
    return active != IDLE;
}

const Sensor_Frame &sensors_latest()
{
    return frames[newest];
}

uint32_t sensors_completed()
{
    return completed;
}

uint32_t sensors_accepted()
{
    return accepted;
}

uint32_t sensors_timeouts()
{
    return timeouts;
}

uint32_t sensors_rejected()
{
    return rejected;
}

bool imu_identified()
{
    return imu_ok;
}

uint8_t imu_id()
{
    return imu_id_read;
}

const Encoder_Registers &encoder_registers()
{
    return registers;
}

}  // namespace Siyi_A8

using namespace Siyi_A8;

extern "C" void spi_dma_irq()
{
    if (round_wanted) {
        round_wanted = false;
        begin_round();
        return;
    }
    reg32(DMA1 + DMA_CLEAR) = dma_flags(4) | dma_flags(5);
    if (active == IDLE || reg32(RX + DMA_COUNT) != 0) {
        return;  // completion of an aborted transfer
    }
    intact = intact && reg32(TX + DMA_COUNT) == 0 && !byte_waiting();
    reg32(RX + DMA_CTRL) = 0;
    reg32(TX + DMA_CTRL) = 0;
    select(DEVICES[active], false);
    if (active + 1 < DEVICE_COUNT) {
        transfer(active + 1);
        return;
    }
    active = IDLE;
    if (finish()) {
        sensors_ready_irq();
    }
}
