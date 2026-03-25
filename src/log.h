#pragma once
// log.h — replaces Qt QDebug / QLoggingCategory with a simple callback.
//
// Usage in source files (replacing qCDebug(category) << "msg"):
//   GFSK8_LOG("message %s", value);
//
// The callback is optional. If not set, debug messages are silently dropped.
// Set at startup via gfsk8::setLogCallback() (declared in include/gfsk8modem.h).

#include <cstdio>
#include <functional>

namespace gfsk8 {
    // User-settable log callback.  signature: (const char* msg)
    // Set via gfsk8::setLogCallback() before using the library.
    // Thread-safe for single-assignment at startup.
    extern std::function<void(const char*)> g_logCallback;

    inline void logMessage(const char* msg) {
        if (g_logCallback) g_logCallback(msg);
    }
} // namespace gfsk8

// Macro that formats a message and passes it to the callback.
// Silently dropped if no callback is set.
#define GFSK8_LOG(fmt, ...) \
    do { \
        if (::gfsk8::g_logCallback) { \
            char _js8_buf[512]; \
            std::snprintf(_js8_buf, sizeof(_js8_buf), fmt, ##__VA_ARGS__); \
            ::gfsk8::logMessage(_js8_buf); \
        } \
    } while(0)

// Compatibility shims for the qCDebug call sites in JS8.cpp:
//   qCDebug(category) << expr1 << expr2;
// We silently discard all such output (they are diagnostic-only).
// A no-op stream that discards everything:
struct _JS8NullStream {
    template<typename T>
    _JS8NullStream& operator<<(T const&) { return *this; }
    _JS8NullStream& noquote() { return *this; }
    _JS8NullStream& nospace() { return *this; }
    _JS8NullStream& space()   { return *this; }
};
#define qCDebug(cat)   _JS8NullStream()
#define qCWarning(cat) _JS8NullStream()
#define qCInfo(cat)    _JS8NullStream()

// QLoggingCategory replacement — no-op category and its accessor.
// Q_DECLARE_LOGGING_CATEGORY(name) declares name() as a function; replace
// with a function returning a dummy that always reports debugging disabled.
struct _JS8LogCat {
    constexpr bool isDebugEnabled()   const { return false; }
    constexpr bool isInfoEnabled()    const { return false; }
    constexpr bool isWarningEnabled() const { return false; }
};
#define Q_DECLARE_LOGGING_CATEGORY(name) \
    inline _JS8LogCat name() { return {}; }
#define Q_LOGGING_CATEGORY(name, ...)    \
    inline _JS8LogCat name() { return {}; }
