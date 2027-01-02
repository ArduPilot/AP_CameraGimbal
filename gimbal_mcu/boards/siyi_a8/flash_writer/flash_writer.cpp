// Writes one flash page per request, from RAM. tools/a8_swd_flash.py loads it by SWD and sends the requests.
// It has no motor, heater or pin code: all pins stay as the reset left them. It polls with the interrupts masked
// and never writes the address of the interrupt table, which makes this MCU's memory protection reset the chip.
// It knows no mass erase and no option byte key.
#include "../registers.h"

using namespace Siyi_A8;

extern "C" {
void writer_entry();
void writer_idle();
}

namespace {

constexpr uint32_t FLASH_START_ADDRESS = 0x08000000, FLASH_END = 0x08080000, PAGE_BYTES = 4 * PAGE_WORDS;
constexpr uint32_t GO = 0x21574F4E, LOADER_TOO = 0x4C4F4144;
constexpr uint32_t CHIP_ID = 0xE0042000, CHIP_MASK = 0x00FFFF00, CHIP = 0x00A84500;  // N32G4FR, 512 KiB
constexpr uint32_t FLASH_OPTIONS = 0x4002201C, PROTECTED = 1U << 31 | 2U;
// The lock bit is from the chip maker's library. SIYI's code never locks. So the program first checks that the
// bit reads 1 after the reset, 0 after the keys and 1 again at the end.
constexpr uint32_t FLASH_LOCK = 0x80;
constexpr uint32_t BLANK = 0xFFFFFFFF;

enum State : uint32_t { LOADED, READY, BUSY };
enum Result : uint32_t {
    NONE, WRITTEN, SAME, BAD_LENGTH, BAD_ADDRESS, LOADER_REFUSED, BAD_CHECKSUM, WRONG_CHIP, READ_PROTECTED,
    WRONG_CLOCK, LOCK_UNKNOWN, FLASH_STUCK, ERASE_FAILED, PROGRAM_FAILED, VERIFY_FAILED, NOT_LOCKED
};

// The same layout is in tools/a8_swd_flash.py.
struct Block {
    uint32_t magic = 0x57463841, version = 1, bytes = sizeof(Block);  // "A8FW"
    volatile uint32_t state = LOADED, heartbeat = 0;
    volatile uint32_t completed = 0, result = NONE, failed_at = 0, flash_status = 0;
    volatile uint32_t go = 0;  // written last
    volatile uint32_t address = 0, length = 0, permission = 0, checksum = 0;
    volatile uint32_t data[PAGE_WORDS] = {};
};

__attribute__((section(".block"), used)) __constinit Block block = {};

uint32_t crc_word(uint32_t crc, uint32_t value)
{
    crc ^= value;
    for (uint32_t bit = 0; bit < 32; bit++) {
        crc = (crc >> 1) ^ ((crc & 1) != 0 ? 0xEDB88320U : 0U);
    }
    return crc;
}

struct Request {
    uint32_t address, length, permission, checksum;
};

// CRC-32 of the address, length, permission and the page's words, taken from RAM or from flash.
uint32_t checksum(const Request &request, const volatile uint32_t *words)
{
    uint32_t crc = crc_word(crc_word(crc_word(BLANK, request.address), request.length), request.permission);
    for (uint32_t i = 0; i < PAGE_WORDS; i++) {
        crc = crc_word(crc, words[i]);
    }
    return ~crc;
}

// Over a second at 8 MHz, longer than a page erase, as in the board's driver.
bool flash_idle()
{
    for (uint32_t i = 0; i < 0x100000; i++) {
        if ((reg32(FLASH_STS) & FLASH_BUSY) == 0) {
            return true;
        }
    }
    return false;
}

// The next two have the register sequence of boot_guard.cpp and settings_flash.cpp.
bool erase_page(uint32_t page)
{
    if (!flash_idle()) {
        return false;
    }
    reg32(FLASH_STS) = FLASH_FLAGS;
    reg32(FLASH_CTRL) = FLASH_PAGE_ERASE;
    reg32(FLASH_ADD) = page;
    reg32(FLASH_CTRL) = FLASH_PAGE_ERASE | FLASH_START;
    __asm volatile("dsb");
    const bool finished = flash_idle();
    block.flash_status = reg32(FLASH_STS);
    reg32(FLASH_CTRL) = 0;
    return finished;
}

bool program_word(uint32_t address, uint32_t value)
{
    if (!flash_idle()) {
        return false;
    }
    reg32(FLASH_STS) = FLASH_FLAGS;
    reg32(FLASH_CTRL) = FLASH_PROGRAM;
    reg32(address) = value;
    __asm volatile("dsb");
    const bool finished = flash_idle();
    block.flash_status = reg32(FLASH_STS);
    reg32(FLASH_CTRL) = 0;
    return finished;
}

// Everything that can be wrong before flash is unlocked.
Result refusal(const Request &request)
{
    if (request.length != PAGE_BYTES) {
        return BAD_LENGTH;
    }
    if (request.address % PAGE_BYTES != 0 || request.address < FLASH_START_ADDRESS ||
        request.address > FLASH_END - PAGE_BYTES) {
        return BAD_ADDRESS;
    }
    if (request.permission != 0 && request.permission != LOADER_TOO) {
        return LOADER_REFUSED;
    }
    if (request.address < APP_BASE && request.permission != LOADER_TOO) {
        return LOADER_REFUSED;
    }
    if (checksum(request, block.data) != request.checksum) {
        return BAD_CHECKSUM;
    }
    if ((reg32(CHIP_ID) & CHIP_MASK) != CHIP) {
        return WRONG_CHIP;
    }
    if ((reg32(FLASH_OPTIONS) & PROTECTED) != 0) {
        return READ_PROTECTED;
    }
    // The internal oscillator is on and drives the core at 8 MHz, as after a reset. No wait states are needed.
    if ((reg32(RCC_CTRL) & 3) != 3 || (reg32(RCC_CFG) & 0xF) != 0) {
        return WRONG_CLOCK;
    }
    return NONE;
}

Result change_page(const Request &request)
{
    const uint32_t page = request.address;
    if (!erase_page(page)) {
        return FLASH_STUCK;
    }
    for (uint32_t i = 0; i < PAGE_WORDS; i++) {
        if (reg32(page + 4 * i) != BLANK) {
            block.failed_at = page + 4 * i;
            return ERASE_FAILED;
        }
    }
    // Backwards, so that the vectors or the ready word at the start of a page come last.
    for (uint32_t i = PAGE_WORDS; i-- > 0;) {
        const uint32_t value = block.data[i];
        if (value == BLANK) {
            continue;
        }
        if (!program_word(page + 4 * i, value)) {
            return FLASH_STUCK;
        }
        if (reg32(page + 4 * i) != value) {
            block.failed_at = page + 4 * i;
            return PROGRAM_FAILED;
        }
    }
    return WRITTEN;
}

Result serve(const Request &request)
{
    block.failed_at = 0;
    block.flash_status = 0;
    const Result refused = refusal(request);
    if (refused != NONE) {
        return refused;
    }
    const volatile uint32_t *const flash = &reg32(request.address);
    bool same = true;
    for (uint32_t i = 0; i < PAGE_WORDS; i++) {
        same = same && flash[i] == block.data[i];
    }
    if (same) {
        return SAME;
    }
    if (!flash_idle()) {
        return FLASH_STUCK;
    }
    if ((reg32(FLASH_CTRL) & FLASH_LOCK) == 0) {
        return LOCK_UNKNOWN;
    }
    reg32(FLASH_KEY) = 0x45670123;
    reg32(FLASH_KEY) = 0xCDEF89AB;
    Result result = LOCK_UNKNOWN;
    if ((reg32(FLASH_CTRL) & FLASH_LOCK) == 0) {
        result = change_page(request);
    }
    reg32(FLASH_CTRL) = FLASH_LOCK;
    if (result == WRITTEN && checksum(request, flash) != request.checksum) {
        result = VERIFY_FAILED;
    }
    if (result == WRITTEN && (reg32(FLASH_CTRL) & FLASH_LOCK) == 0) {
        result = NOT_LOCKED;
    }
    return result;
}

}  // namespace

extern "C" {

// The debugger starts here. The stack pointer still has SIYI's value.
__attribute__((naked, used)) void writer_entry()
{
    __asm volatile(
        "cpsid i\n"
        "ldr r0, =_stack_top\n"
        "mov sp, r0\n"
        "b writer_main\n"
        ".ltorg\n");
}

// One turn without a request.
__attribute__((noinline)) void writer_idle()
{
    block.heartbeat = block.heartbeat + 1;
}

[[noreturn, gnu::used]] void writer_main()
{
    block.state = READY;
    for (;;) {
        writer_idle();
        if (block.go != GO) {
            continue;
        }
        block.go = 0;
        block.state = BUSY;
        const Request request = {block.address, block.length, block.permission, block.checksum};
        block.result = serve(request);
        block.state = READY;
        __asm volatile("dsb");
        block.completed = block.completed + 1;  // last: the tool waits for it
    }
}

}  // extern "C"
