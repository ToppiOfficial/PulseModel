// diagnostic.h - PulseModel
//
// Warnings and errors with a source location: logged to stderr, and under -api
// also sent as @diagnostic records.

#ifndef PULSEMDL_DIAGNOSTIC_H
#define PULSEMDL_DIAGNOSTIC_H

#include <cstdarg>
#include <cstdio>
#include <string>

#include "common/api.h"

namespace pulse::diag {

struct Location {
    std::string file; // absolute, or empty for none
    int line = 0;
};

// The script command running now; warnings without their own location get it.
inline Location& Current() {
    static Location location;
    return location;
}

inline Location Resolve(const Location& origin) {
    Location at = origin;
    return at;
}

inline std::string Where(const Location& at, const std::string& file) {
    return at.line > 0 ? file + "(" + std::to_string(at.line) + ")" : file;
}

inline void Record(const char* severity, const Location& at, const std::string& text) {
    if (!pulse::api::Active()) return;
    pulse::api::Record("diagnostic", std::string("{\"severity\":\"") + severity +
        "\",\"file\":" + pulse::api::String(at.file) + ",\"line\":" + std::to_string(at.line) +
        ",\"text\":" + pulse::api::String(text) + "}");
}

// Drops the warnings while it lives, for a pass that repeats one whose warnings are already out.
class Quiet {
public:
    Quiet() { ++Depth(); }
    ~Quiet() { --Depth(); }
    Quiet(const Quiet&) = delete;
    Quiet& operator=(const Quiet&) = delete;

    static int& Depth() {
        static int depth = 0;
        return depth;
    }
};

inline void WarnAt(const Location& origin, const std::string& text) {
    if (Quiet::Depth() > 0) return;

    const Location at = Resolve(origin);
    if (at.file.empty()) std::fprintf(stderr, "warning: %s\n", text.c_str());
    else std::fprintf(stderr, "warning: %s: %s\n", Where(at, at.file).c_str(), text.c_str());
    Record("warning", at, text);
}

// printf-style; a trailing newline in the format is dropped.
inline std::string Format(const char* format, va_list args) {
    va_list copy;
    va_copy(copy, args);
    const int length = std::vsnprintf(nullptr, 0, format, copy);
    va_end(copy);

    std::string text(length > 0 ? static_cast<size_t>(length) : 0, '\0');
    if (length > 0) std::vsnprintf(text.data(), text.size() + 1, format, args);
    if (!text.empty() && text.back() == '\n') text.pop_back();
    return text;
}

inline void WarnAtf(const Location& at, const char* format, ...) {
    va_list args;
    va_start(args, format);
    const std::string text = Format(format, args);
    va_end(args);
    WarnAt(at, text);
}

inline void Warnf(const char* format, ...) {
    va_list args;
    va_start(args, format);
    const std::string text = Format(format, args);
    va_end(args);
    WarnAt(Current(), text);
}

// The fatal error's location, kept with the exact message it produced so a later
// unrelated error is never reported at a stale location.
struct Failure {
    std::string message, text;
    Location at;
    bool recorded = false; // already sent as a diagnostic
};

inline Failure& LastFailure() {
    static Failure failure;
    return failure;
}

inline void NoteFailure(const std::string& message, const Location& at, const std::string& text) {
    LastFailure() = {message, text, Resolve(at)};
}

// Sends the last failure now, for a loader that carries on after it.
inline void RecordLastFailure() {
    Failure& failure = LastFailure();
    Record("error", failure.at, failure.text);
    failure.recorded = true;
}

inline void RecordFatal(const std::string& message) {
    const Failure& failure = LastFailure();
    if (failure.message != message) Record("error", {}, message);
    else if (!failure.recorded) Record("error", failure.at, failure.text);
}

} // namespace pulse::diag

#endif
