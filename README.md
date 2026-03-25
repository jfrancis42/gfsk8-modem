# gfsk8-modem

A standalone C++20 static library (`libgfsk8modem`) that extracts the JS8 modem
from [JS8Call-improved](https://github.com/JS8Call-improved/JS8Call-improved) and
exposes it with zero external dependencies beyond KissFFT.

This is the first-generation extraction. The newer, fully ground-up rewrite is
[gfsk8-modem-clean](https://github.com/jfrancis42/gfsk8-modem-clean).

---

## What it does

JS8 is an 8-FSK weak-signal digital mode for HF amateur radio, derived from FT8.
This library provides encode, modulate, and decode for all five JS8 submodes
(Normal, Fast, Turbo, Slow, Ultra) at the physical-layer level.

All Qt, FFTW3, Boost, and Eigen dependencies from the original JS8Call source have
been replaced with lightweight equivalents:

| Replaced | With |
|----------|------|
| Qt (logging, threading) | `log.h` shim + synchronous decoder |
| FFTW3 | KissFFT (vendored, MIT) |
| Boost.CRC | `vendor/crc12.h` (30 lines) |
| Boost.MultiIndex | `std::vector` + sort |
| Eigen | Plain C++ Gaussian elimination |

---

## Dependencies

```
libkissfft-dev libkissfft-float131
```

```bash
sudo apt-get install libkissfft-dev libkissfft-float131
```

---

## Building

```bash
git clone https://github.com/jfrancis42/gfsk8-modem
cd gfsk8-modem
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
# Result: build/libgfsk8modem.a
```

---

## Usage

See [USAGE.md](USAGE.md) for the complete API reference, including encode, modulate,
decode examples, and porting notes for ESP32 and embedded targets.

The public API is in `include/gfsk8modem.h`. All symbols are in the `gfsk8` namespace.

### Minimal example

```cpp
#include "gfsk8modem.h"

// TX: encode + modulate to 12 kHz float32 PCM
auto pcm = gfsk8::modulate(gfsk8::Submode::Normal, 0, "HELLOWORLD--");

// RX: decode one period's worth of 12 kHz int16 audio
gfsk8::Decoder dec(gfsk8::AllSubmodes);
dec.decode(samples, nutc, [](gfsk8::Decoded const &d) {
    printf("Decoded: %s  SNR=%d dB\n", d.message.c_str(), d.snrDb);
});
```

---

## JS8 Submode Parameters

| Submode | Period | Tone spacing | SNR threshold |
|---------|--------|--------------|---------------|
| Normal (JS8A) | 15 s | 6.25 Hz | −24 dB |
| Fast (JS8B) | 10 s | 10.0 Hz | −22 dB |
| Turbo (JS8C) | 6 s | 20.0 Hz | −20 dB |
| Slow (JS8E) | 30 s | 3.125 Hz | −28 dB |
| Ultra (JS8I) | 4 s | 31.25 Hz | −18 dB |

---

## License

GPL-3.0. The JS8 modem implementation is derived from
[JS8Call-improved](https://github.com/JS8Call-improved/JS8Call-improved) (GPL-3.0),
which is in turn based on JS8Call by Jordan Sherer KN4CRD and WSJT-X by K1JT.

Any project that statically links `libgfsk8modem` must also be distributed under
GPL-3.0 or a compatible license.
