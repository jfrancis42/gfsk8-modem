# Using gfsk8modem in Your Application

`libgfsk8modem` is a C++20 static library that encodes and decodes JS8 radio
messages without any Qt, FFTW3, Boost, or Eigen dependencies.

## Dependencies

| Package | Purpose |
|---------|---------|
| `libkissfft-float131` | KissFFT runtime (replaces FFTW3) |
| `libkissfft-dev` | KissFFT headers and cmake config |

```bash
sudo apt install libkissfft-dev libkissfft-float131
```

## Building the Library

```bash
git clone <this repo> gfsk8modem
cd gfsk8modem
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release
cmake --build build
# Result: build/libgfsk8modem.a
```

## Linking Against gfsk8modem

In your CMakeLists.txt:

```cmake
add_subdirectory(path/to/gfsk8modem)
target_link_libraries(your_target PRIVATE gfsk8modem)
```

Or, if installed to a prefix, use `find_library` and add the include path manually.

## Public API

The single public header is `include/gfsk8modem.h`. All public symbols are in
the `js8` namespace.

### Submodes

JS8 has five submodes with different speed/sensitivity trade-offs:

```cpp
#include "gfsk8modem.h"

gfsk8::SubmodeParms p = gfsk8::submodeParms(gfsk8::Submode::Normal);
// p.samplesPerSymbol  == 1920
// p.toneSpacingHz     == 6.25
// p.periodSeconds     == 15
// p.startDelayMs      == 500
// p.numSymbols        == 79
// p.sampleRate        == 12000
// p.rxSnrThresholdDb  == -24
```

| `Submode` | Name | Period | Spacing | SNR threshold |
|-----------|------|--------|---------|---------------|
| `Normal`  | Normal (JS8A) | 15 s | 6.25 Hz | −24 dB |
| `Fast`    | Fast (JS8B)   | 10 s | 10.0 Hz | −22 dB |
| `Turbo`   | Turbo (JS8C, "JS8 40") | 6 s | 20.0 Hz | −20 dB |
| `Slow`    | Slow (JS8E)   | 30 s | 3.125 Hz | −28 dB |
| `Ultra`   | Ultra (JS8I, "JS8 60") | 4 s | 31.25 Hz | −18 dB |

`AllSubmodes` (0x1F) is the bitmask for all five modes.

---

### Encoding (TX)

#### Physical-layer payload

JS8 operates on 12-byte physical-layer payloads.  The 6-bit alphabet used
at this level is `{0–9, A–Z, a–z, +, -}` (64 symbols, no space).

Human-readable callsign/message text is normally packed into this 12-byte
payload by the JS8 *message layer* (Varicode), which is **not** included in
this library.  If you are interoperating with JS8Call, construct your 12-byte
payloads the same way JS8Call does, then pass them to `encode()`.

```cpp
// Encode → 79 tones
std::vector<int> tones;
bool ok = gfsk8::encode(
    gfsk8::Submode::Normal,   // submode (picks Costas array)
    0,                       // frame type (lower 3 bits; 0 = data)
    "HELLOWORLD--",         // exactly 12 chars from the 6-bit alphabet
    tones                    // output: 79 values in [0, 7]
);
if (!ok) { /* invalid characters or wrong length */ }
```

#### PCM audio (ready to transmit)

```cpp
// Encode + modulate → 12 kHz float32 PCM
std::vector<float> pcm = gfsk8::modulate(
    gfsk8::Submode::Normal,
    0,              // frame type
    "HELLOWORLD--", // 12-char payload
    1500.0          // carrier frequency in Hz (default 1500)
);
// pcm.size() == startDelayMs*12 + 79*samplesPerSymbol
// For Normal: 500ms silence (6000 samples) + 79*1920 = 157680 samples total
```

The returned vector is a float PCM signal at 12 000 Hz, ready to be:
- Written to a WAV file
- Fed to a soundcard at 12 kHz (or upsampled to 48 kHz first)
- Passed to an SDR TX chain

---

### Decoding (RX)

#### Setup

```cpp
// Decode all submodes, 200–4000 Hz passband
gfsk8::Decoder dec(gfsk8::AllSubmodes, 200, 4000);

// Optional: enable diagnostic logging
gfsk8::setLogCallback([](const char *msg) {
    fprintf(stderr, "[js8] %s\n", msg);
});
```

#### Feeding audio

The decoder expects a 12 000 Hz int16 audio ring buffer sized to
`GFSK8_RX_SAMPLE_SIZE` (60 seconds × 12 000 = 720 000 samples).  This mirrors
the internal JS8Call ring buffer.  Fill it continuously from your audio
source; call `decode()` once per receive period.

```cpp
// Audio ring buffer — fill continuously from your SDR/soundcard
std::vector<int16_t> ring(GFSK8_RX_SAMPLE_SIZE, 0);

// ... (fill ring with audio) ...

// Decode once per period; nutc is UTC in code_time() format
int nutc = gfsk8::code_time(hour, minute, second);  // from commons.h
// Or just pass 0 if you don't need timestamps

dec.decode(
    std::span<int16_t const>(ring.data(), ring.size()),
    nutc,
    [](gfsk8::Decoded const &d) {
        printf("Decoded: '%s'  SNR=%d dB  freq=%.1f Hz  dt=%.2f s  mode=%d\n",
               d.message.c_str(), d.snrDb, d.frequencyHz,
               d.dtSeconds, d.submode);
    }
);
```

#### `gfsk8::Decoded` fields

| Field | Type | Description |
|-------|------|-------------|
| `message` | `std::string` | 12-char physical-layer payload |
| `snrDb` | `int` | SNR estimate in dB |
| `frequencyHz` | `float` | Signal frequency (Hz) |
| `dtSeconds` | `float` | Time offset from period start (s) |
| `submode` | `int` | Submode value (0,1,2,4,8) |
| `quality` | `float` | Decoder quality metric (higher = better) |
| `frameType` | `int` | Frame type field (lower 3 bits) |
| `utc` | `int` | UTC in `code_time()` format |

---

### Thread Safety

`gfsk8::Decoder` is **not** thread-safe.  Create one instance per decode thread,
or protect calls with a mutex.

`gfsk8::encode()` and `gfsk8::modulate()` are stateless and thread-safe.

`gfsk8::setLogCallback()` must be called once at startup before any other use.

---

### Minimal Example (TX + RX loopback)

```cpp
#include "gfsk8modem.h"
#include <cassert>
#include <cstdio>

int main() {
    // 1. Encode
    auto pcm = gfsk8::modulate(gfsk8::Submode::Normal, 0, "HELLOWORLD--");
    assert(!pcm.empty());

    // 2. Convert float PCM to int16 (scale to full range)
    std::vector<int16_t> samples(pcm.size());
    for (size_t i = 0; i < pcm.size(); ++i)
        samples[i] = static_cast<int16_t>(pcm[i] * 32767.0f);

    // 3. Pad to ring buffer size
    samples.resize(GFSK8_RX_SAMPLE_SIZE, 0);

    // 4. Decode
    gfsk8::Decoder dec(gfsk8::AllSubmodes);
    dec.decode(samples, 0, [](gfsk8::Decoded const &d) {
        printf("Decoded: '%s'  SNR=%d dB  freq=%.1f Hz\n",
               d.message.c_str(), d.snrDb, d.frequencyHz);
    });

    return 0;
}
```

Build it:

```bash
g++ -std=c++20 -O2 example.cpp \
    -I path/to/gfsk8modem/include \
    -L path/to/gfsk8modem/build -lgfsk8modem \
    -lkissfft-float \
    -o example
```

---

### Porting Notes

**Audio rate**: The library works exclusively at **12 000 Hz**.  If your
hardware runs at 48 kHz, downsample 4:1 before feeding the decoder (a simple
4th-order IIR low-pass at 5 kHz suffices for this purpose).

**Clocks**: JS8 framing is synchronized to UTC.  The decoder searches across
timing offsets internally, so you do not need millisecond-accurate
synchronization, but passing a correct `nutc` enables accurate `dtSeconds`
output in decoded frames.

**ESP32 / embedded**: The encoder (`gfsk8::encode()` and `gfsk8::modulate()`) is
lightweight and suitable for embedded use.  The decoder is heavyweight (large
FFT plans, per-mode state); it is not recommended for microcontrollers with
less than 1 MB of RAM.

---

### License

This library is **GPL-3.0**.  Any application that statically links
`libgfsk8modem` must also be distributed under GPL-3.0 or a compatible license.
