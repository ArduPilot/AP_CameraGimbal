#pragma once
#include <cstddef>

namespace apcam {
/* Overwrites memory that held a secret. explicit_bzero is not in every C library the cameras use (uClibc lacks
 * it); volatile stores are not optimised away, which a plain memset can be. */
static inline void secure_zero(void *memory, size_t length)
{
    volatile unsigned char *p = static_cast<volatile unsigned char *>(memory);
    while (length--) *p++ = 0;
}
} // namespace apcam
