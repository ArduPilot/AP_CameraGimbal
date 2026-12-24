#pragma once
#include <string.h>

/* A section header permits spaces and tabs before and inside the brackets. */
static inline bool ini_section_matches(const char *line, const char *section)
{
    const char *p = line + strspn(line, " \t");
    if (*p++ != '[') return false;
    p += strspn(p, " \t");
    const size_t length = strlen(section);
    if (strncmp(p, section, length) != 0) return false;
    p += length;
    return p[strspn(p, " \t")] == ']';
}
