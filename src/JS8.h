#pragma once
// JS8.h — stripped of Qt (no QObject/QThread/QSemaphore/Q_NAMESPACE).
// Decoder is now synchronous; caller manages threading if desired.

#include "commons.h"

#include <array>
#include <functional>
#include <memory>
#include <string>
#include <variant>

namespace GFSK8 {

namespace Costas {
enum class Type { ORIGINAL, MODIFIED };

using Array = std::array<std::array<int, 7>, 3>;

constexpr auto array = [] {
    constexpr auto COSTAS =
        std::array{std::array{std::array{4, 2, 5, 6, 1, 3, 0},
                              std::array{4, 2, 5, 6, 1, 3, 0},
                              std::array{4, 2, 5, 6, 1, 3, 0}},
                   std::array{std::array{0, 6, 2, 3, 5, 4, 1},
                              std::array{1, 5, 0, 2, 3, 6, 4},
                              std::array{2, 5, 0, 6, 4, 1, 3}}};

    return [COSTAS](Type type) -> Array const & {
        return COSTAS[static_cast<std::underlying_type_t<Type>>(type)];
    };
}();
} // namespace Costas

// Encode a JS8 message into 79 tone values.
void encode(int type, Costas::Array const &costas, const char *message,
            int *tones);

namespace Event {
struct DecodeStarted { int submodes; };
struct SyncStart     { int position; int size; };

struct SyncState {
    enum class Type { CANDIDATE, DECODED } type;
    int mode;
    float frequency;
    float dt;
    union { int candidate; float decoded; } sync;
};

struct Decoded {
    int utc;
    int snr;
    float xdt;
    float frequency;
    std::string data;
    int type;
    float quality;
    int mode;
};

struct DecodeFinished { std::size_t decoded; };

using Variant =
    std::variant<DecodeStarted, SyncStart, SyncState, Decoded, DecodeFinished>;

using Emitter = std::function<void(Variant const &)>;
} // namespace Event

// Synchronous decoder — no Qt dependencies.
// Usage:
//   GFSK8::Decoder dec;
//   // populate the global dec_data struct (from commons.h)
//   dec.copy();        // snapshot current dec_data into internal buffer
//   dec.decode(cb);   // run decode; cb called for each decoded frame
class Decoder {
    struct dec_data m_data;  // internal snapshot of the global dec_data

    class Impl;
    std::unique_ptr<Impl> m_impl;

public:
    Decoder();
    ~Decoder();

    Decoder(Decoder const &) = delete;
    Decoder &operator=(Decoder const &) = delete;
    Decoder(Decoder &&) = delete;
    Decoder &operator=(Decoder &&) = delete;

    // Snapshot the global dec_data (from commons.h) into this decoder.
    void copy();

    // Run a synchronous decode pass; the emitter is called (synchronously,
    // on this thread) for each event produced during decoding.
    void decode(Event::Emitter const &emitEvent);
};

} // namespace GFSK8
