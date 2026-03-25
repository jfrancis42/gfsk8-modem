/**
 * js8tx — JS8 single-message transmitter
 *
 * Packs a human-readable JS8Call message, waits for the next period
 * boundary, keys PTT via rigctl/flrig, and plays the modulated audio
 * through PortAudio.  Multi-frame messages are transmitted in successive
 * periods.
 *
 * Usage:
 *   js8tx [options] <callsign> <grid>
 *
 * Options:
 *   --message <text>      Message to transmit (default: "@APRSIS GRID <grid>")
 *   --submode <A|B|C|E|I> JS8 submode (default A = Normal, 15 s period)
 *   --freq <hz>           Audio carrier frequency in Hz (default 1500)
 *   --tx-device <n>       PortAudio output device index (-1 = default)
 *   --list-devices        List PortAudio devices and exit
 *   --no-ptt              Dry run: generate audio but do not key PTT
 *   --flrig-host <host>   flrig hostname (default localhost)
 *   --flrig-port <port>   flrig XML-RPC port (default 12345)
 *   --rig-model <n>       HamLib rig model (default 4 = FLRig)
 *   --help
 *
 * Examples:
 *   js8tx W5XYZ DM79AA
 *   js8tx --submode B W5XYZ DM79AA
 *   js8tx --message "@ALLCALL: CQ DE W5XYZ DM79" W5XYZ DM79
 *   js8tx --no-ptt W5XYZ DM79AA
 *
 * Audio note:
 *   gfsk8modem produces 12 kHz float PCM.  js8tx upsamples 4:1 to 48 kHz
 *   (matching the PipeWire internal rate) before handing to PortAudio.
 *   The PortAudio output device is typically the same PCM2901 USB soundcard
 *   used for receive; through PipeWire both share the device cleanly.
 *
 * PTT note:
 *   PTT is keyed via rigctl before the audio starts.  The modulated audio
 *   begins with the submode's start-delay silence (500 ms for Normal),
 *   giving the radio time to switch from RX to TX before the first symbol.
 */

#include <gfsk8modem.h>

#include <portaudio.h>

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <csignal>
#include <string>
#include <vector>

// ── Constants ─────────────────────────────────────────────────────────────────

static constexpr int TX_RATE  = 12000;          // gfsk8modem output sample rate
static constexpr int OUT_RATE = 48000;          // PortAudio output sample rate
static constexpr int UPSAMPLE = OUT_RATE / TX_RATE;  // 4

// ── Globals ───────────────────────────────────────────────────────────────────

static std::atomic<bool> g_running{true};
static void on_signal(int) { g_running.store(false); }

// ── Audio upsampling ──────────────────────────────────────────────────────────

// Upsample 4:1 by linear interpolation (12 kHz float → 48 kHz int16).
// Linear interpolation is sufficient for narrowband JS8 signals (< 4 kHz).
static std::vector<int16_t> upsample(const std::vector<float> &in)
{
    std::vector<int16_t> out;
    out.reserve(in.size() * UPSAMPLE);
    for (size_t i = 0; i < in.size(); i++) {
        float a = in[i];
        float b = (i + 1 < in.size()) ? in[i + 1] : 0.0f;
        for (int k = 0; k < UPSAMPLE; k++) {
            float s = a + (b - a) * (k / (float)UPSAMPLE);
            float v = std::max(-32768.0f, std::min(32767.0f, s * 32767.0f));
            out.push_back(static_cast<int16_t>(v));
        }
    }
    return out;
}

// ── Time helpers ──────────────────────────────────────────────────────────────

static int utc_sec_of_day()
{
    time_t now = time(nullptr);
    struct tm t{};
    gmtime_r(&now, &t);
    return t.tm_hour * 3600 + t.tm_min * 60 + t.tm_sec;
}

static const char *utc_str()
{
    static char buf[12];
    time_t now = time(nullptr);
    struct tm t{};
    gmtime_r(&now, &t);
    snprintf(buf, sizeof(buf), "%02d:%02d:%02d", t.tm_hour, t.tm_min, t.tm_sec);
    return buf;
}

static void sleep_ms(long ms)
{
    while (ms > 0 && g_running.load()) {
        long chunk = ms > 50 ? 50 : ms;
        struct timespec ts{0, chunk * 1'000'000L};
        nanosleep(&ts, nullptr);
        ms -= chunk;
    }
}

// Sleep until the next UTC second divisible by period_secs.
static void wait_period(int period_secs)
{
    while (g_running.load()) {
        if (utc_sec_of_day() % period_secs == 0) return;
        struct timespec ts{0, 50'000'000L};
        nanosleep(&ts, nullptr);
    }
}

// ── Radio control ─────────────────────────────────────────────────────────────

// Key or unkey PTT via flrig XML-RPC (rig.set_ptt).
// Uses the same XML-RPC path as the ATU call in js8rx.
static void ptt_set(const char *host, int port, int /*model*/, bool on)
{
    char cmd[512];
    snprintf(cmd, sizeof(cmd),
        "curl -s -m 5 -X POST 'http://%s:%d/RPC2' "
        "-H 'Content-Type: text/xml' "
        "-d '<?xml version=\"1.0\"?>"
        "<methodCall><methodName>rig.set_ptt</methodName>"
        "<params><param><value><i4>%d</i4></value></param>"
        "</params></methodCall>' >/dev/null",
        host, port, on ? 1 : 0);
    if (system(cmd) != 0)
        fprintf(stderr, "js8tx: warning: flrig rig.set_ptt(%d) failed\n",
                on ? 1 : 0);
}

// ── Argument helpers ──────────────────────────────────────────────────────────

static gfsk8::Submode parse_submode(const char *s)
{
    switch (s[0]) {
        case 'B': case 'b': return gfsk8::Submode::Fast;
        case 'C': case 'c': return gfsk8::Submode::Turbo;
        case 'E': case 'e': return gfsk8::Submode::Slow;
        case 'I': case 'i': return gfsk8::Submode::Ultra;
        default:            return gfsk8::Submode::Normal;
    }
}

static const char *submode_str(gfsk8::Submode sm)
{
    switch (sm) {
        case gfsk8::Submode::Fast:  return "B";
        case gfsk8::Submode::Turbo: return "C";
        case gfsk8::Submode::Slow:  return "E";
        case gfsk8::Submode::Ultra: return "I";
        default:                  return "A";
    }
}

// ── Usage ─────────────────────────────────────────────────────────────────────

static void usage(const char *prog)
{
    fprintf(stderr,
"Usage: %s [options] <callsign> <grid>\n"
"\n"
"Transmits \"@APRSIS GRID <grid>\" at the next JS8 period boundary.\n"
"\n"
"Options:\n"
"  --message <text>      Custom message (default: @APRSIS GRID <grid>)\n"
"  --submode <A|B|C|E|I> JS8 submode (default A = Normal, 15 s period)\n"
"  --freq <hz>           Audio carrier frequency in Hz (default 1500)\n"
"  --tx-device <n>       PortAudio output device index (-1 = system default)\n"
"  --list-devices        List PortAudio devices and exit\n"
"  --no-ptt              Dry run: generate audio but do not key PTT\n"
"  --flrig-host <host>   flrig hostname (default localhost)\n"
"  --flrig-port <port>   flrig XML-RPC port (default 12345)\n"
"  --rig-model <n>       HamLib rig model number (default 4 = FLRig)\n"
"  --help\n"
"\n"
"Examples:\n"
"  js8tx W5XYZ DM79AA\n"
"  js8tx --submode B W5XYZ DM79AA\n"
"  js8tx --message \"@ALLCALL: CQ DE W5XYZ DM79\" W5XYZ DM79\n"
"  js8tx --no-ptt W5XYZ DM79AA\n",
        prog);
}

// ── main ──────────────────────────────────────────────────────────────────────

int main(int argc, char *argv[])
{
    // ── Parse arguments ────────────────────────────────────────────────────
    std::string callsign, grid, custom_message;
    gfsk8::Submode submode    = gfsk8::Submode::Normal;
    double       freq_hz    = 1500.0;
    int          tx_device  = -1;
    bool         list_devs  = false;
    bool         do_ptt     = true;
    const char  *flrig_host = "localhost";
    int          flrig_port = 12345;
    int          rig_model  = 4;

    for (int i = 1; i < argc; i++) {
        if      (!strcmp(argv[i], "--message")    && i+1 < argc) custom_message = argv[++i];
        else if (!strcmp(argv[i], "--submode")    && i+1 < argc) submode = parse_submode(argv[++i]);
        else if (!strcmp(argv[i], "--freq")       && i+1 < argc) freq_hz = atof(argv[++i]);
        else if (!strcmp(argv[i], "--tx-device")  && i+1 < argc) tx_device = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--list-devices"))              list_devs = true;
        else if (!strcmp(argv[i], "--no-ptt"))                    do_ptt = false;
        else if (!strcmp(argv[i], "--flrig-host") && i+1 < argc) flrig_host = argv[++i];
        else if (!strcmp(argv[i], "--flrig-port") && i+1 < argc) flrig_port = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--rig-model")  && i+1 < argc) rig_model = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--help") || !strcmp(argv[i], "-h"))
            { usage(argv[0]); return 0; }
        else if (argv[i][0] != '-') {
            if      (callsign.empty()) callsign = argv[i];
            else if (grid.empty())     grid     = argv[i];
            else {
                fprintf(stderr, "js8tx: unexpected argument '%s'\n", argv[i]);
                usage(argv[0]); return 1;
            }
        } else {
            fprintf(stderr, "js8tx: unknown option '%s'\n", argv[i]);
            usage(argv[0]); return 1;
        }
    }

    // ── PortAudio init ─────────────────────────────────────────────────────
    PaError paerr = Pa_Initialize();
    if (paerr != paNoError) {
        fprintf(stderr, "js8tx: Pa_Initialize: %s\n", Pa_GetErrorText(paerr));
        return 1;
    }

    if (list_devs) {
        int n = Pa_GetDeviceCount();
        int def_in  = Pa_GetDefaultInputDevice();
        int def_out = Pa_GetDefaultOutputDevice();
        printf("PortAudio devices:\n");
        for (int i = 0; i < n; i++) {
            const PaDeviceInfo *di = Pa_GetDeviceInfo(i);
            if (!di) continue;
            printf("  %2d  in=%-2d out=%-2d  %s%s%s\n", i,
                   di->maxInputChannels, di->maxOutputChannels, di->name,
                   (i == def_in)  ? " [DEFAULT-IN]"  : "",
                   (i == def_out) ? " [DEFAULT-OUT]" : "");
        }
        Pa_Terminate();
        return 0;
    }

    if (callsign.empty() || grid.empty()) {
        fprintf(stderr, "js8tx: callsign and grid are required\n");
        usage(argv[0]); Pa_Terminate(); return 1;
    }

    if (custom_message.empty())
        custom_message = "@APRSIS GRID " + grid;

    // ── Pack message into frames ───────────────────────────────────────────
    auto frames = gfsk8::pack(callsign, grid, custom_message, submode);
    if (frames.empty()) {
        fprintf(stderr, "js8tx: could not pack message: '%s'\n",
                custom_message.c_str());
        fprintf(stderr,
                "  (check callsign and message format; "
                "callsign must be a valid amateur callsign)\n");
        Pa_Terminate(); return 1;
    }

    auto parms      = gfsk8::submodeParms(submode);
    int  period     = parms.periodSeconds;

    fprintf(stderr, "js8tx: callsign=%s  grid=%s  submode=JS8%s  "
            "period=%ds  freq=%.0f Hz  PTT=%s\n",
            callsign.c_str(), grid.c_str(), submode_str(submode),
            period, freq_hz, do_ptt ? "on" : "off (dry run)");
    fprintf(stderr, "js8tx: message: '%s'\n", custom_message.c_str());
    fprintf(stderr, "js8tx: %zu frame(s):\n", frames.size());
    for (size_t i = 0; i < frames.size(); i++)
        fprintf(stderr, "  [%zu] type=%d  payload='%s'\n",
                i + 1, frames[i].frameType, frames[i].payload.c_str());

    // ── Open PortAudio output stream ───────────────────────────────────────
    if (tx_device < 0)
        tx_device = Pa_GetDefaultOutputDevice();
    if (tx_device == paNoDevice) {
        fprintf(stderr, "js8tx: no audio output device\n");
        Pa_Terminate(); return 1;
    }
    const PaDeviceInfo *dev = Pa_GetDeviceInfo(tx_device);
    if (!dev || dev->maxOutputChannels < 1) {
        fprintf(stderr, "js8tx: device %d has no output channels\n", tx_device);
        Pa_Terminate(); return 1;
    }

    fprintf(stderr, "js8tx: output device %d: %s @ %d Hz\n",
            tx_device, dev->name, OUT_RATE);

    PaStreamParameters outparam{};
    outparam.device           = tx_device;
    outparam.channelCount     = 1;
    outparam.sampleFormat     = paInt16;
    outparam.suggestedLatency = dev->defaultLowOutputLatency;

    PaStream *stream = nullptr;
    paerr = Pa_OpenStream(&stream, nullptr, &outparam,
                          OUT_RATE, 512, paClipOff,
                          /*callback=*/nullptr, /*userData=*/nullptr);
    if (paerr != paNoError) {
        fprintf(stderr, "js8tx: Pa_OpenStream: %s\n", Pa_GetErrorText(paerr));
        Pa_Terminate(); return 1;
    }

    signal(SIGINT,  on_signal);
    signal(SIGTERM, on_signal);

    // ── Transmit each frame at successive period boundaries ────────────────
    //
    // For each frame:
    //   1. sleep_ms(1100) — ensure we're past any current boundary
    //   2. wait_period()  — wait for the next UTC boundary
    //   3. PTT on
    //   4. Play audio (which begins with the submode's start-delay silence)
    //   5. PTT off
    //
    // Multi-frame messages are transmitted in successive periods.
    // For Normal mode a 2-frame message takes 30 seconds total.

    for (size_t fi = 0; fi < frames.size() && g_running.load(); fi++) {
        sleep_ms(1100);
        wait_period(period);
        if (!g_running.load()) break;

        fprintf(stderr, "js8tx: [%s] frame %zu/%zu — transmitting …\n",
                utc_str(), fi + 1, frames.size());

        // Modulate → 12 kHz float PCM, then upsample to 48 kHz int16
        auto pcm12 = gfsk8::modulate(submode, frames[fi].frameType,
                                   frames[fi].payload, freq_hz);
        if (pcm12.empty()) {
            fprintf(stderr, "js8tx: modulate failed for frame %zu — skipping\n",
                    fi + 1);
            continue;
        }
        auto pcm48 = upsample(pcm12);

        fprintf(stderr, "js8tx: [%s] audio: %.1f s  (%zu samples at %d Hz)\n",
                utc_str(),
                pcm48.size() / (double)OUT_RATE,
                pcm48.size(), OUT_RATE);

        // Key PTT, play, unkey
        if (do_ptt) ptt_set(flrig_host, flrig_port, rig_model, true);

        Pa_StartStream(stream);
        paerr = Pa_WriteStream(stream, pcm48.data(),
                               static_cast<unsigned long>(pcm48.size()));
        Pa_StopStream(stream);

        if (do_ptt) ptt_set(flrig_host, flrig_port, rig_model, false);

        if (paerr != paNoError && paerr != paOutputUnderflowed)
            fprintf(stderr, "js8tx: Pa_WriteStream: %s\n",
                    Pa_GetErrorText(paerr));

        fprintf(stderr, "js8tx: [%s] frame %zu done.\n", utc_str(), fi + 1);
    }

    Pa_CloseStream(stream);
    Pa_Terminate();
    return g_running.load() ? 0 : 1;
}
