// Reads the sensors for ten seconds from RAM and stops. tools/a8_ram_probe.py loads it by SWD.
// It has no motor, heater, flash or watchdog code and never writes a register of GPIOA, where the
// driver pin PA9 is. All nine motor pins, PA9 and the heater pin stay as the reset left them.
#include "../board.h"
#include "../registers.h"

using namespace Siyi_A8;

extern "C" {
extern uint32_t _stack_top;
void probe_entry();
void spi_dma_irq();
void probe_pause();
}

namespace {

constexpr uint32_t TICK_PENDING = 1U << 26, TICK_PENDING_CLEAR = 1U << 25, NVIC_CLEAR_PENDING = 0xE000E280;
constexpr uint32_t SAMPLES = 100, ROUNDS_PER_SAMPLE = 10, ROUND_US = 10000;  // 1000 rounds, ten seconds

enum State : uint32_t { LOADED, STARTING, READING, DONE };
enum Flag : uint16_t { ENCODER_VALID = 1, IMU_VALID = 8, FRAME_NEW = 16, SUPPLY_FRESH = 32 };

struct Sample {
    uint32_t time_us;
    uint16_t encoder_raw[ENCODER_COUNT];
    uint16_t flags;
    int16_t temperature_raw, accel_raw[3], gyro_raw[3];
    uint16_t supply_raw;
};

// The same layout is in tools/a8_ram_probe.py.
struct Block {
    uint32_t magic = 0x50523841, version = 2, bytes = sizeof(Block);  // "A8RP"
    volatile uint32_t state = LOADED, heartbeat = 0;
    uint32_t reset_flags, core_hz;
    uint32_t rounds_started, rounds_completed, frames, timeouts, rejected;
    uint32_t imu_id, imu_ok, adc_health, samples;
    uint32_t registers_complete, registers_same[ENCODER_COUNT];
    uint8_t registers[ENCODER_COUNT][ENCODER_REGISTERS];
    Sample sample[SAMPLES];
    uint32_t check;
};
static_assert(sizeof(Sample) == 28);

__attribute__((section(".block"), used)) __constinit Block block = {};

volatile uint32_t round_ticks;  // zero: no rounds

// Only what the three chip selects, SPI2 and the supply reading need, as in pins_init().
void probe_pins()
{
    reg32(AFIO_MAP) = AFIO_SWD_ONLY;  // PB3 and PB4 become pins, SWD stays on
    reg32(GPIOB + GPIO_SET) = 7U << 3;
    reg32(GPIOC + GPIO_SET) = 1U << 10;
    for (uint32_t pin = 3; pin <= 5; pin++) {
        pin_mode(GPIOB, pin, PIN_OUTPUT);
    }
    pin_mode(GPIOC, 10, PIN_OUTPUT);
    pin_mode(GPIOB, 13, PIN_ALTERNATE);
    pin_mode(GPIOB, 15, PIN_ALTERNATE);
    pin_mode(GPIOB, 2, PIN_ANALOG);
}

void counters_store()
{
    block.rounds_completed = sensors_completed();
    block.frames = sensors_accepted();
    block.timeouts = sensors_timeouts();
    block.rejected = sensors_rejected();
    block.adc_health = static_cast<uint32_t>(adc_health());
}

void sample_store(Sample &sample)
{
    static uint32_t frames_before;
    const uint64_t now = time_us();
    const uint32_t mask = mask_shared();
    const Sensor_Frame frame = sensors_latest();
    unmask_shared(mask);
    uint32_t flags = 0;
    sample.time_us = static_cast<uint32_t>(now);
    for (uint8_t i = 0; i < ENCODER_COUNT; i++) {
        sample.encoder_raw[i] = frame.encoder_raw[i];
        flags |= frame.encoder_valid[i] ? ENCODER_VALID << i : 0;
    }
    for (uint8_t i = 0; i < 3; i++) {
        sample.accel_raw[i] = frame.accel_raw[i];
        sample.gyro_raw[i] = frame.gyro_raw[i];
    }
    sample.temperature_raw = frame.temperature_raw;
    sample.supply_raw = adc_latest().supply_raw;
    flags |= frame.imu_valid ? IMU_VALID : 0;
    flags |= sensors_accepted() != frames_before ? FRAME_NEW : 0;
    flags |= adc_latest().time_us != 0 && age_us(now, adc_latest().time_us) < 200000 ? SUPPLY_FRESH : 0;
    frames_before = sensors_accepted();
    sample.flags = static_cast<uint16_t>(flags);
}

void tick()
{
    static uint32_t left;
    tick_advance();
    if (round_ticks == 0) {
        left = 0;
    } else if (left != 0) {
        left--;
    } else if (block.rounds_started < SAMPLES * ROUNDS_PER_SAMPLE) {
        left = round_ticks - 1;
        block.rounds_started = block.rounds_started + 1;
        sensors_start();
    }
}

// Interrupts stay masked, and this calls their handlers. They cannot be taken from RAM: the MCU's memory
// protection (MMU) resets it as soon as code in RAM writes SCB_VTOR, and the table in flash is SIYI's.
void serve_interrupts()
{
    if ((reg32(SCB_ICSR) & TICK_PENDING) != 0) {
        reg32(SCB_ICSR) = TICK_PENDING_CLEAR;
        tick();
    }
    if ((reg32(NVIC_SET_PENDING) & 1U << IRQ_SPI_DMA) != 0) {
        reg32(NVIC_CLEAR_PENDING) = 1U << IRQ_SPI_DMA;
        spi_dma_irq();  // it ignores a call without a finished transfer
    }
}

// Everything after the heartbeat. The state comes last, so a reader never sees half a result.
[[noreturn]] void finish(State state)
{
    const uint32_t *word = &block.reset_flags;
    uint32_t check = block.magic;
    while (word != &block.check) {
        check = (check << 5 | check >> 27) ^ *word++;
    }
    block.check = check;
    __asm volatile("dsb");
    block.state = state;
    for (;;) {
    }
}

}  // namespace

namespace Siyi_A8 {

void sensors_ready_irq()
{
}

// Not an interrupt table: only where a8_ram_probe.py finds the program's start.
struct Header {
    uint32_t *stack;
    void (*entry)();
};
__attribute__((section(".vectors"), used)) const Header header = {&_stack_top, probe_entry};

}  // namespace Siyi_A8

extern "C" {

// The debugger starts here, out of a reset in which nothing else has run.
__attribute__((naked)) void probe_entry()
{
    __asm volatile(
        "cpsid i\n"
        "ldr r0, =_stack_top\n"
        "mov sp, r0\n"
        "ldr r0, =0xE000ED88\n"  // FPU
        "mov r1, #0xF00000\n"
        "str r1, [r0]\n"
        "dsb\n isb\n"
        "b probe_main\n"
        ".ltorg\n");
}

// No sleep instruction: a sleeping core can shut the debugger out. The emulator skips time here.
__attribute__((noinline)) void probe_pause()
{
    __asm volatile("nop\n nop");
}

[[noreturn, gnu::used]] void probe_main()
{
    block.state = STARTING;
    block.reset_flags = reg32(RCC_RESET_FLAGS);
    clock_init();
    block.core_hz = clock_state.core_hz;
    probe_pins();
    sensors_init();
    block.imu_id = imu_id();
    block.imu_ok = imu_identified();
    const Encoder_Registers &registers = encoder_registers();
    block.registers_complete = registers.complete;
    for (uint8_t i = 0; i < ENCODER_COUNT; i++) {
        block.registers_same[i] = registers.same[i];
        for (uint8_t r = 0; r < ENCODER_REGISTERS; r++) {
            block.registers[i][r] = registers.value[i][r];
        }
    }
    tick_start();
    adc_init();
    round_ticks = ROUND_US / clock_state.tick_us;
    block.state = READING;

    const uint32_t ticks_per_sample = ROUNDS_PER_SAMPLE * round_ticks;
    uint32_t seen = tick_count(), next = seen + ticks_per_sample;
    while (block.samples < SAMPLES) {
        while (tick_count() == seen) {
            serve_interrupts();
            probe_pause();
        }
        seen = tick_count();
        block.heartbeat = block.heartbeat + 1;
        adc_poll();
        if (static_cast<int32_t>(seen - next) >= 0) {
            next += ticks_per_sample;
            sample_store(block.sample[block.samples]);
            block.samples = block.samples + 1;
        }
    }
    // The last round ended long ago, or it hangs and no further round will be asked for.
    reg32(SYST_CTRL) = 0;
    counters_store();
    finish(DONE);
}

}  // extern "C"
