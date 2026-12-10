#pragma once

// Opt-in, tag-based debug logger. The old printf debug lines polled getenv at
// every event (including once per ray-march step inside the hover loop), which
// spammed the console even when the user only wanted one subsystem. This header
// centralises the switch:
//
//   YOUSPLASH_LOG=glue              -> every tag whose name is "glue" or under it
//                                   ("glue/commit", "glue/field", ...)
//   YOUSPLASH_LOG=glue/break        -> only that tag
//   YOUSPLASH_LOG=*                 -> everything
//   YOUSPLASH_LOG=glue,light/foo    -> a comma/space separated list
//
// Tag matching is PREFIX based on '/' boundaries: "glue" matches "glue/commit"
// but not "gluey". A tag prints only when dbg::enabled(tag) is true, so disabled
// tags cost a single getenv-cached comparison. When enabled, a line goes to
// YOUSPLASH_LOG_FILE (default "yousplash_debug.log", append) and optionally to stderr
// when YOUSPLASH_LOG_STDERR=1.
//
// Qt-free and header-only so any translation unit (including the standalone
// gates) can include it without linking anything.

#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>

namespace dbg {

// True when `tag` is selected by the comma/space separated `list`. A token
// matches when it is "*", equals the tag, or is a '/'-prefix segment of it
// (token "glue" -> "glue/*"; token "glue/break" -> exactly that tag). Empty
// tokens are ignored so trailing/duplicate separators are harmless.
inline bool tagMatch(const char *list, const char *tag) {
    if (!list || !*list || !tag || !*tag)
        return false;
    const char *p = list;
    while (*p) {
        while (*p == ',' || *p == ' ' || *p == '\t')
            ++p;
        const char *s = p;
        while (*p && *p != ',' && *p != ' ' && *p != '\t')
            ++p;
        const size_t len = size_t(p - s);
        if (len == 0)
            continue;
        if (len == 1 && s[0] == '*')
            return true;
        if (std::strncmp(tag, s, len) == 0 && (tag[len] == '\0' || tag[len] == '/'))
            return true;
    }
    return false;
}

// Selected tags, read once from YOUSPLASH_LOG. A function-local static keeps the
// getenv out of the hot path; the environment is expected to be set before the
// app starts (it cannot be re-read per call).
inline const char *selectedList() {
    static const char *list = std::getenv("YOUSPLASH_LOG");
    return list;
}

inline bool enabled(const char *tag) { return tagMatch(selectedList(), tag); }

// Write one line "[timestamp] [tag] message" to the log file (and stderr when
// YOUSPLASH_LOG_STDERR=1). Compose the message with the YS_LOG macro so the
// formatting only happens when the tag is enabled.
inline void log(const char *tag, const char *fmt, ...) {
    const char *file = std::getenv("YOUSPLASH_LOG_FILE");
    if (!file || !*file)
        file = "yousplash_debug.log";
    const bool toErr = std::getenv("YOUSPLASH_LOG_STDERR") != nullptr;

    char ts[24] = "";
    {
        const std::time_t now = std::time(nullptr);
        std::tm tmv{};
#if defined(_WIN32)
        localtime_s(&tmv, &now);
#else
        localtime_r(&now, &tmv);
#endif
        std::strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", &tmv);
    }

    FILE *f = std::fopen(file, "a");
    if (f) {
        std::fprintf(f, "[%s] [%s] ", ts, tag);
        va_list ap;
        va_start(ap, fmt);
        std::vfprintf(f, fmt, ap);
        va_end(ap);
        std::fputc('\n', f);
        std::fclose(f);
    }
    if (toErr) {
        std::fprintf(stderr, "[%s] [%s] ", ts, tag);
        va_list ap;
        va_start(ap, fmt);
        std::vfprintf(stderr, fmt, ap);
        va_end(ap);
        std::fputc('\n', stderr);
    }
}

} // namespace dbg

// YS_LOG("glue/commit", "samples=%zu N=%d", n, N); Only formats/prints when the
// tag is enabled.
#define YS_LOG(tag, ...)                                                                          \
    do {                                                                                           \
        if (::dbg::enabled(tag))                                                                   \
            ::dbg::log(tag, __VA_ARGS__);                                                          \
    } while (0)
