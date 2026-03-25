/**
 * @file api.cpp
 * @brief Implementation of the public gfsk8modem API.
 *
 * Also defines the globals declared extern in commons.h:
 *   struct dec_data dec_data;
 *   struct specData specData;
 *   std::mutex fftw_mutex;
 */

#include "gfsk8modem.h"

#include "commons.h"
#include "JS8.h"
#include "JS8Submode.h"
#include "Varicode.h"
#include "log.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <mutex>
#include <numbers>
#include <stdexcept>

// ── Global definitions required by commons.h ─────────────────────────────────

struct dec_data dec_data;
struct specData specData;
std::mutex fftw_mutex;

// ── Logging ───────────────────────────────────────────────────────────────────

namespace gfsk8 {

std::function<void(const char *)> g_logCallback;

void setLogCallback(std::function<void(const char *)> cb) {
    g_logCallback = std::move(cb);
}

// ── SubmodeParms ─────────────────────────────────────────────────────────────

SubmodeParms submodeParms(Submode s) {
    int const sm = static_cast<int>(s);
    return SubmodeParms{
        static_cast<int>(GFSK8::Submode::samplesForOneSymbol(sm)),
        GFSK8::Submode::toneSpacing(sm),
        static_cast<int>(GFSK8::Submode::period(sm)),
        static_cast<int>(GFSK8::Submode::startDelayMS(sm)),
        GFSK8_NUM_SYMBOLS,
        GFSK8_RX_SAMPLE_RATE,
        GFSK8::Submode::rxSNRThreshold(sm),
    };
}

// ── Encode ───────────────────────────────────────────────────────────────────

bool encode(Submode submode, int frameType,
            std::string_view message,
            std::vector<int> &tonesOut)
{
    if (message.size() != 12) return false;

    int const sm = static_cast<int>(submode);
    auto const &costas = GFSK8::Costas::array(GFSK8::Submode::costas(sm));

    tonesOut.resize(GFSK8_NUM_SYMBOLS);
    try {
        GFSK8::encode(frameType, costas, message.data(), tonesOut.data());
    } catch (...) {
        return false;
    }
    return true;
}

// ── Modulate ─────────────────────────────────────────────────────────────────

std::vector<float> modulate(Submode submode, int frameType,
                             std::string_view message,
                             double audioFrequencyHz)
{
    std::vector<int> tones;
    if (!encode(submode, frameType, message, tones))
        return {};

    int const sm        = static_cast<int>(submode);
    int const sps       = static_cast<int>(GFSK8::Submode::samplesForOneSymbol(sm));
    int const delaySamp = static_cast<int>(
        GFSK8::Submode::startDelayMS(sm) * GFSK8_RX_SAMPLE_RATE / 1000.0 + 0.5);
    double const df = GFSK8::Submode::toneSpacing(sm);

    int const totalSamples = delaySamp + GFSK8_NUM_SYMBOLS * sps;
    std::vector<float> pcm(static_cast<std::size_t>(totalSamples), 0.0f);

    double phase = 0.0;
    int idx = delaySamp;

    for (int sym = 0; sym < GFSK8_NUM_SYMBOLS; ++sym) {
        double const freq = audioFrequencyHz + tones[sym] * df;
        double const dphi = 2.0 * std::numbers::pi * freq / GFSK8_RX_SAMPLE_RATE;

        for (int i = 0; i < sps; ++i, ++idx) {
            pcm[static_cast<std::size_t>(idx)] = static_cast<float>(std::sin(phase));
            phase += dphi;
            if (phase > std::numbers::pi) phase -= 2.0 * std::numbers::pi;
        }
    }

    return pcm;
}

// ── Message packing ──────────────────────────────────────────────────────────

std::vector<TxFrame> pack(std::string const &mycall,
                          std::string const &mygrid,
                          std::string const &text,
                          Submode submode)
{
    int const sm = static_cast<int>(submode);
    auto raw = Varicode::buildMessageFrames(
        mycall, mygrid, /*selectedCall=*/"", text,
        /*forceIdentify=*/false, /*forceData=*/false, sm, nullptr);

    std::vector<TxFrame> result;
    result.reserve(raw.size());
    for (auto const &[payload, ft] : raw)
        result.push_back({payload, ft});
    return result;
}

// ── Decoder ──────────────────────────────────────────────────────────────────

struct Decoder::Impl {
    int submodes;
    int nfa;
    int nfb;
    // GFSK8::Decoder is non-copyable/non-moveable (heavy FFT plan allocations),
    // so we heap-allocate it.
    std::unique_ptr<GFSK8::Decoder> inner;

    Impl(int submodes, int nfa, int nfb)
        : submodes(submodes), nfa(nfa), nfb(nfb),
          inner(std::make_unique<GFSK8::Decoder>()) {}
};

Decoder::Decoder(int submodes, int nfa, int nfb)
    : m_impl(std::make_unique<Impl>(submodes, nfa, nfb))
{}

Decoder::~Decoder() = default;

void Decoder::decode(std::span<std::int16_t const> samples,
                     int nutc,
                     DecodeCallback const &cb)
{
    // Copy supplied audio into the global dec_data buffer.
    std::size_t const n = std::min(samples.size(),
                                   static_cast<std::size_t>(GFSK8_RX_SAMPLE_SIZE));
    std::memcpy(dec_data.d2, samples.data(), n * sizeof(std::int16_t));
    if (n < static_cast<std::size_t>(GFSK8_RX_SAMPLE_SIZE))
        std::memset(dec_data.d2 + n, 0,
                    (GFSK8_RX_SAMPLE_SIZE - static_cast<int>(n)) * sizeof(std::int16_t));

    dec_data.params.nutc      = nutc;
    dec_data.params.newdat    = true;
    dec_data.params.nfa       = m_impl->nfa;
    dec_data.params.nfb       = m_impl->nfb;
    dec_data.params.nsubmodes = m_impl->submodes;
    dec_data.params.syncStats = false;
    dec_data.params.kin       = static_cast<int>(n);
    dec_data.params.nfqso     = 0;

    // Each mode's dd[] array is exactly Mode::NMAX = TX_SECONDS * 12000 floats.
    // ksz must not exceed NMAX or the copy overflows dd and corrupts the plans
    // array that follows it in DecodeMode<>.  Set each window to the most
    // recent NMAX samples in the linearised snapshot (oldest at index 0).
    {
        int const nmaxA = static_cast<int>(GFSK8::Submode::samplesPerPeriod(0));
        int const nmaxB = static_cast<int>(GFSK8::Submode::samplesPerPeriod(1));
        int const nmaxC = static_cast<int>(GFSK8::Submode::samplesPerPeriod(2));
        int const nmaxE = static_cast<int>(GFSK8::Submode::samplesPerPeriod(4));
        int const nmaxI = static_cast<int>(GFSK8::Submode::samplesPerPeriod(8));
        dec_data.params.kposA = GFSK8_RX_SAMPLE_SIZE - nmaxA; dec_data.params.kszA = nmaxA;
        dec_data.params.kposB = GFSK8_RX_SAMPLE_SIZE - nmaxB; dec_data.params.kszB = nmaxB;
        dec_data.params.kposC = GFSK8_RX_SAMPLE_SIZE - nmaxC; dec_data.params.kszC = nmaxC;
        dec_data.params.kposE = GFSK8_RX_SAMPLE_SIZE - nmaxE; dec_data.params.kszE = nmaxE;
        dec_data.params.kposI = GFSK8_RX_SAMPLE_SIZE - nmaxI; dec_data.params.kszI = nmaxI;
    }

    m_impl->inner->copy();

    m_impl->inner->decode([&cb](GFSK8::Event::Variant const &v) {
        if (auto const *d = std::get_if<GFSK8::Event::Decoded>(&v)) {
            gfsk8::Decoded out;
            out.message     = d->data;
            out.snrDb       = d->snr;
            out.frequencyHz = d->frequency;
            out.dtSeconds   = d->xdt;
            out.submode     = d->mode;
            out.quality     = d->quality;
            out.frameType   = d->type;
            out.utc         = d->utc;
            cb(out);
        }
    });
}

void Decoder::reset() {
    // Reallocate the inner JS8 decoder to clear all soft-combining state.
    m_impl->inner = std::make_unique<GFSK8::Decoder>();
}

} // namespace gfsk8
