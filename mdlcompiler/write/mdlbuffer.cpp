// mdlbuffer.cpp - see mdlbuffer.h.

#include "write/mdlbuffer.h"

#include <cstdarg>
#include <cstdio>
#include <string>
#include <vector>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#else
#include <sys/mman.h>
#endif

namespace pulse::writer::detail {

void Report(std::vector<std::string>& into, const char* fmt, ...) {
    char line[256];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    into.emplace_back(line);
}

void FlushReport(std::vector<std::string>& from) {
    for (const std::string& line : from)
        std::printf("%s\n", line.c_str());
    from.clear();
}

// Address-space backing for Buf. Windows must commit explicitly; POSIX
// anonymous maps are demand-paged, so the whole range is mapped at once.
#ifdef _WIN32
uint8_t* MapReserve(size_t bytes) {
    return static_cast<uint8_t*>(VirtualAlloc(nullptr, bytes, MEM_RESERVE, PAGE_READWRITE));
}
bool MapCommit(uint8_t* base, size_t bytes) {
    return VirtualAlloc(base, bytes, MEM_COMMIT, PAGE_READWRITE) != nullptr;
}
void MapRelease(uint8_t* base, size_t) { VirtualFree(base, 0, MEM_RELEASE); }
#else
uint8_t* MapReserve(size_t bytes) {
    void* p = mmap(nullptr, bytes, PROT_READ | PROT_WRITE,
                   MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
    return p == MAP_FAILED ? nullptr : static_cast<uint8_t*>(p);
}
bool MapCommit(uint8_t*, size_t) { return true; }
void MapRelease(uint8_t* base, size_t bytes) { munmap(base, bytes); }
#endif

} // namespace pulse::writer::detail
