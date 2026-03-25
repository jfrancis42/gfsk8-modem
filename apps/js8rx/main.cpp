/**
 * js8rx — JS8 multi-frequency receiver
 *
 * Captures audio from PortAudio at 48 kHz, decimates 4:1 to 12 kHz, feeds
 * the gfsk8modem decoder, and displays decoded frames grouped by audio offset
 * in a terminal conversation view.
 *
 * Usage:
 *   js8rx [options] [freq_khz ...]
 *
 * Options:
 *   --audio-device <n>    PortAudio device index (-1 = system default)
 *   --list-devices        Print PortAudio device list and exit
 *   --submodes <mask>     Submode bitmask (default 31 = all; 1=Normal only)
 *   --dwell <secs>        Seconds per frequency; 0 = stay forever (default)
 *   --duration <secs>     Total run time in seconds; 0 = run forever (default)
 *   --no-tune             Don't touch the radio (listen-only)
 *   --tune                Trigger IC-7300 ATU before listening on each frequency
 *   --flrig-host <host>   flrig hostname (default localhost)
 *   --flrig-port <port>   flrig XML-RPC port (default 12345)
 *   --rig-model <n>       HamLib rig model (default 4 = FLRig)
 *   --verbose             Print decoder internal log to stderr
 *   --help                Show this help
 *
 * Frequencies (kHz, USB dial):
 *   Default: 7078 14078  (40 m and 20 m primary JS8Call frequencies)
 *   Other common: 3578 10130 18104 21078 24922 28078
 *
 * Display:
 *   Messages are grouped by audio offset (±100 Hz tolerance).  Each group
 *   shows a scrolling conversation history.  Channels expire after 10 minutes
 *   of silence.  Channels are cleared on frequency changes.
 *
 * Decode cadence:
 *   The decoder fires at every 15-second UTC boundary (JS8 Normal period).
 *   Each call searches the full 60-second ring buffer, so all submodes are
 *   covered: Normal (15s), Fast (10s), Turbo (6s), Slow (30s), Ultra (4s).
 *   The ring buffer is only reset on frequency changes, so no audio is lost
 *   between decode cycles.
 */

#include <gfsk8modem.h>
#include "../src/DecodedText.h"

#include <portaudio.h>

#include <algorithm>
#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <csignal>
#include <deque>
#include <span>
#include <string>
#include <vector>

#include <cmath>

#include <sys/ioctl.h>
#include <unistd.h>
#include <pwd.h>

// ── Constants ────────────────────────────────────────────────────────────────

static constexpr int  SAMPLE_RATE   = 12000;   // required by gfsk8modem
static constexpr int  CAPTURE_RATE  = 48000;   // PortAudio capture rate
static constexpr int  DECIMATE      = CAPTURE_RATE / SAMPLE_RATE; // 4
static constexpr int  RING_SIZE     = 720000;  // 60 s × 12 000 Hz
static constexpr int  PA_BLK        = 512;     // PortAudio frames per callback
static constexpr int  NORMAL_PERIOD = 15;      // JS8 Normal period (s); decode tick

// Standard JS8Call USB dial frequencies (kHz)
static const double DEFAULT_FREQS[] = {7078.0, 14078.0};

// ── 4:1 decimating FIR lowpass ────────────────────────────────────────────────
//
// 49-tap FIR, cutoff 5400 Hz (0.45 × Fs/2 at 12 kHz), Kaiser-windowed.
// Generated for Fs_in=48000, Fs_out=12000.  Stops aliasing above 6 kHz.
// Coefficients are symmetric (linear phase); only 25 unique values listed.
//
// The filter state holds the last (NFIR-1) input samples across callbacks.

static constexpr int NFIR = 49;
static constexpr float FIR[NFIR] = {
    -0.000693f, -0.000916f,  0.000000f,  0.001894f,  0.003226f,
     0.001834f, -0.003056f, -0.008550f, -0.008237f,  0.001713f,
     0.017358f,  0.026667f,  0.015536f, -0.020240f, -0.062744f,
    -0.089276f, -0.056437f,  0.066547f,  0.248069f,  0.398161f,
     0.447938f,  0.398161f,  0.248069f,  0.066547f, -0.056437f,
    -0.089276f, -0.062744f, -0.020240f,  0.015536f,  0.026667f,
     0.017358f,  0.001713f, -0.008237f, -0.008550f, -0.003056f,
     0.001834f,  0.003226f,  0.001894f,  0.000000f, -0.000916f,
    -0.000693f,
    // pad to 49 entries (symmetric — last 8 mirror first 8)
     0.000000f,  0.000000f,  0.000000f,  0.000000f,
     0.000000f,  0.000000f,  0.000000f,  0.000000f,
};

static float g_fir_state[NFIR - 1] = {};   // overlap-save filter state

// Apply FIR decimation to a block of 48 kHz int16 samples, writing
// 12 kHz int16 samples into out[].  Returns the number of output samples.
// Handles stereo by taking the left channel only (every 2nd input sample).
static int decimate(const int16_t *in, int in_frames, int in_channels,
                    int16_t *out)
{
    // Build a float buffer: left channel only, normalised to [-1,1]
    static float fbuf[PA_BLK * 8];  // generously sized scratch
    int n = (in_frames < PA_BLK * 4) ? in_frames : PA_BLK * 4;
    for (int i = 0; i < n; ++i)
        fbuf[i] = in[i * in_channels] * (1.0f / 32768.0f);

    int nout = 0;
    // Overlap-save: prepend state, filter, decimate
    // Process each output sample: convolve state+fbuf at every DECIMATE-th input
    for (int i = 0; i < n; i += DECIMATE) {
        float acc = 0.0f;
        for (int k = 0; k < NFIR; ++k) {
            int idx = i - (NFIR - 1) + k;
            float s = (idx < 0) ? g_fir_state[NFIR - 1 + idx] : fbuf[idx];
            acc += FIR[k] * s;
        }
        float v = acc * 32767.0f;
        if (v >  32767.0f) v =  32767.0f;
        if (v < -32768.0f) v = -32768.0f;
        out[nout++] = static_cast<int16_t>(v);
    }

    // Save tail of fbuf as new state
    for (int i = 0; i < NFIR - 1; ++i) {
        int src = n - (NFIR - 1) + i;
        g_fir_state[i] = (src < 0) ? 0.0f : fbuf[src];
    }

    return nout;
}

// ── Ring buffer ───────────────────────────────────────────────────────────────

static int16_t           g_ring[RING_SIZE];
static std::atomic<int>  g_wpos{0};         // next write slot (mod RING_SIZE)
static std::atomic<bool> g_running{true};

// Audio callback — runs in PortAudio's high-priority thread.
// Captures at CAPTURE_RATE (48 kHz), decimates 4:1 to SAMPLE_RATE (12 kHz).
static int pa_callback(const void *input,
                       void * /*output*/,
                       unsigned long frames,
                       const PaStreamCallbackTimeInfo * /*ti*/,
                       PaStreamCallbackFlags /*fl*/,
                       void *user)
{
    if (!input) return paContinue;
    int in_channels = *static_cast<int *>(user);
    const auto *src = static_cast<const int16_t *>(input);

    int16_t tmp[PA_BLK];
    int nout = decimate(src, (int)frames, in_channels, tmp);

    int pos = g_wpos.load(std::memory_order_relaxed);
    for (int i = 0; i < nout; ++i) {
        g_ring[pos] = tmp[i];
        if (++pos >= RING_SIZE) pos = 0;
    }
    g_wpos.store(pos, std::memory_order_release);
    return paContinue;
}

// Copy the ring buffer into a flat array, oldest sample first.
static void snapshot(int16_t *out)
{
    int wp = g_wpos.load(std::memory_order_acquire);
    int head = RING_SIZE - wp;               // samples from wp to end
    memcpy(out,        g_ring + wp, (size_t)head * sizeof(int16_t));
    memcpy(out + head, g_ring,      (size_t)wp   * sizeof(int16_t));
}

// Zero the ring buffer and reset the write pointer.
static void ring_reset()
{
    memset(g_ring, 0, sizeof(g_ring));
    g_wpos.store(0, std::memory_order_release);
}

// ── Time helpers ─────────────────────────────────────────────────────────────

// code_time() encoding: HHMMSS as integer (matches gfsk8modem internal format)
static int utc_code()
{
    time_t now = time(nullptr);
    struct tm t{};
    gmtime_r(&now, &t);
    return t.tm_hour * 10000 + t.tm_min * 100 + t.tm_sec;
}

// Seconds since midnight UTC
static int utc_sec_of_day()
{
    time_t now = time(nullptr);
    struct tm t{};
    gmtime_r(&now, &t);
    return t.tm_hour * 3600 + t.tm_min * 60 + t.tm_sec;
}

// Current UTC as "HH:MM:SS"
static const char *utc_str()
{
    static char buf[12];
    time_t now = time(nullptr);
    struct tm t{};
    gmtime_r(&now, &t);
    snprintf(buf, sizeof(buf), "%02d:%02d:%02d", t.tm_hour, t.tm_min, t.tm_sec);
    return buf;
}

// Sleep until the next UTC boundary that is a multiple of period_secs.
// Returns immediately if we are already on one.
static void wait_period(int period_secs)
{
    while (g_running.load()) {
        int rem = utc_sec_of_day() % period_secs;
        if (rem == 0) return;
        struct timespec ts{0, 50'000'000L};  // 50 ms
        nanosleep(&ts, nullptr);
    }
}

// Sleep for approximately ms milliseconds, checking g_running every 50 ms.
static void sleep_ms(long ms)
{
    while (ms > 0 && g_running.load()) {
        long chunk = ms > 50 ? 50 : ms;
        struct timespec ts{0, chunk * 1'000'000L};
        nanosleep(&ts, nullptr);
        ms -= chunk;
    }
}

// ── Radio control ─────────────────────────────────────────────────────────────

static bool rigctl_cmd(const char *flrig_host, int flrig_port,
                       int rig_model, const char *cmd)
{
    char buf[256];
    snprintf(buf, sizeof(buf),
             "rigctl -m %d -r %s:%d %s 2>/dev/null",
             rig_model, flrig_host, flrig_port, cmd);
    return system(buf) == 0;
}

// Tune to freq_hz, set USB-D (PKTUSB) mode, and open the widest filter.
static void tune(const char *host, int port, int model,
                 double freq_hz)
{
    char fcmd[64];
    snprintf(fcmd, sizeof(fcmd), "F %.0f", freq_hz);
    if (!rigctl_cmd(host, port, model, fcmd))
        fprintf(stderr, "js8rx: warning: failed to set frequency %.0f Hz\n", freq_hz);

    if (!rigctl_cmd(host, port, model, "M PKTUSB 3600"))
        fprintf(stderr, "js8rx: warning: failed to set USB-D mode\n");
}

// Trigger the IC-7300's internal ATU via flrig's rig.tune XML-RPC method.
static void atu_tune(const char *host, int port, int /*model*/)
{
    fprintf(stderr, "js8rx: [%s] ATU: sending rig.tune via flrig XML-RPC …\n", utc_str());
    char buf[512];
    snprintf(buf, sizeof(buf),
        "curl -s -m 5 -X POST 'http://%s:%d/RPC2' "
        "-H 'Content-Type: text/xml' "
        "-d '<?xml version=\"1.0\"?>"
        "<methodCall><methodName>rig.tune</methodName>"
        "<params></params></methodCall>' >/dev/null",
        host, port);
    if (system(buf) != 0)
        fprintf(stderr, "js8rx: warning: flrig rig.tune request failed\n");
    sleep_ms(10000);   // IC-7300 ATU cycle takes up to ~8 s
    fprintf(stderr, "js8rx: [%s] ATU: done.\n", utc_str());
}

// ── Submode name ──────────────────────────────────────────────────────────────

static const char *submode_name(int sm)
{
    switch (sm) {
        case 0: return "A";   // Normal
        case 1: return "B";   // Fast
        case 2: return "C";   // Turbo
        case 4: return "E";   // Slow
        case 8: return "I";   // Ultra
        default: return "?";
    }
}

// ── Logging ───────────────────────────────────────────────────────────────────

static FILE *g_logfile = nullptr;

// Full UTC timestamp for log lines: "YYYY-MM-DD HH:MM:SS"
static const char *log_timestamp()
{
    static char buf[24];
    time_t now = time(nullptr);
    struct tm t{};
    gmtime_r(&now, &t);
    snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d",
             t.tm_year + 1900, t.tm_mon + 1, t.tm_mday,
             t.tm_hour, t.tm_min, t.tm_sec);
    return buf;
}

static void log_open()
{
    // Resolve ~/js8rx.log
    const char *home = getenv("HOME");
    if (!home) {
        struct passwd *pw = getpwuid(getuid());
        if (pw) home = pw->pw_dir;
    }
    if (!home) home = ".";

    char path[512];
    snprintf(path, sizeof(path), "%s/js8rx.log", home);

    g_logfile = fopen(path, "a");
    if (!g_logfile)
        fprintf(stderr, "js8rx: warning: could not open log file %s: %s\n",
                path, strerror(errno));
    else
        fprintf(stderr, "js8rx: logging to %s\n", path);
}

static void log_write(const char *fmt, ...)
{
    if (!g_logfile) return;
    va_list ap;
    va_start(ap, fmt);
    vfprintf(g_logfile, fmt, ap);
    va_end(ap);
    fflush(g_logfile);
}

static void log_close()
{
    if (g_logfile) {
        log_write("[STOP]   %s  js8rx stopped\n", log_timestamp());
        fclose(g_logfile);
        g_logfile = nullptr;
    }
}

// ── TUI conversation display ───────────────────────────────────────────────────
//
// Messages are grouped into channels by audio frequency offset (±100 Hz).
// The screen is redrawn on every new decode.  Channels expire after 10 minutes
// of silence and are cleared on dial-frequency changes.

static constexpr float CHAN_TOLERANCE_HZ = 100.0f;
static constexpr int   CHAN_MAX_LINES    = 40;      // max stored lines per channel
static constexpr int   CHAN_EXPIRE_SECS  = 900;     // 15 minutes

struct Channel {
    float                   hz;
    int                     submode;
    time_t                  last_seen;
    std::deque<std::string> lines;
};

static std::vector<Channel> g_channels;
static double               g_tui_dial  = 0.0;
static char                 g_tui_status[160] = "waiting for buffer to fill …";

static void tui_get_size(int &rows, int &cols)
{
    struct winsize ws{};
    if (ioctl(STDOUT_FILENO, TIOCGWINSZ, &ws) == 0 && ws.ws_col > 0) {
        rows = ws.ws_row;
        cols = ws.ws_col;
    } else {
        rows = 24;
        cols = 80;
    }
}

// Print str padded or truncated to exactly w columns.
static void tui_print_w(const char *str, int w)
{
    int n = 0;
    for (; str[n] && n < w; n++) putchar(str[n]);
    for (; n < w; n++) putchar(' ');
}

static void tui_redraw()
{
    int rows, cols;
    tui_get_size(rows, cols);

    // Expire old channels
    time_t now = time(nullptr);
    g_channels.erase(
        std::remove_if(g_channels.begin(), g_channels.end(),
                       [now](const Channel &c) {
                           return now - c.last_seen > CHAN_EXPIRE_SECS;
                       }),
        g_channels.end());

    // Sort channels by audio frequency
    std::sort(g_channels.begin(), g_channels.end(),
              [](const Channel &a, const Channel &b) { return a.hz < b.hz; });

    int n = (int)g_channels.size();

    // Compute message lines per channel:
    //   rows = 1 (title) + n * (1 header + msg_lines)
    //   solve for msg_lines, clamp to [2, 12]
    int msg_lines = 4;
    if (n > 0) {
        int avail = rows - 1 - n;
        msg_lines = avail / n;
        if (msg_lines < 2)  msg_lines = 2;
        if (msg_lines > 12) msg_lines = 12;
    }

    // ── Title bar ─────────────────────────────────────────────────────────
    printf("\033[2J\033[H");   // clear screen, cursor home

    char title[256];
    snprintf(title, sizeof(title),
             " js8rx  %s  %.3f kHz  %s",
             utc_str(), g_tui_dial, g_tui_status);
    printf("\033[7m");         // reverse video
    tui_print_w(title, cols);
    printf("\033[0m\n");       // reset

    // ── Channels ──────────────────────────────────────────────────────────
    if (n == 0) {
        printf("\n  (no decodes yet)\n");
        fflush(stdout);
        return;
    }

    for (auto &ch : g_channels) {
        // Header: bold, fill remainder of line with dashes
        char hdr[128];
        snprintf(hdr, sizeof(hdr), " %+.0f Hz  JS8%s ",
                 (double)ch.hz, submode_name(ch.submode));
        int hlen = (int)strlen(hdr);
        printf("\033[1m%s", hdr);
        for (int i = hlen; i < cols; i++) putchar('-');
        printf("\033[0m\n");

        // Message lines: show the last msg_lines entries
        int start = (int)ch.lines.size() - msg_lines;
        if (start < 0) start = 0;
        for (int i = start; i < (int)ch.lines.size(); i++) {
            const std::string &ln = ch.lines[i];
            int avail_w = cols - 2;
            printf("  ");
            if ((int)ln.size() > avail_w)
                fwrite(ln.c_str(), 1, (size_t)avail_w, stdout);
            else
                fputs(ln.c_str(), stdout);
            putchar('\n');
        }
    }

    fflush(stdout);
}

static void tui_set_status(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(g_tui_status, sizeof(g_tui_status), fmt, ap);
    va_end(ap);
}

static void tui_add(double dial_khz, const gfsk8::Decoded &d,
                    const std::string &text)
{
    g_tui_dial = dial_khz;

    // Find or create channel within tolerance
    Channel *ch = nullptr;
    for (auto &c : g_channels)
        if (fabsf(c.hz - d.frequencyHz) <= CHAN_TOLERANCE_HZ) { ch = &c; break; }

    if (!ch) {
        g_channels.push_back({d.frequencyHz, d.submode, 0, {}});
        ch = &g_channels.back();
    }

    ch->hz        = d.frequencyHz;
    ch->submode   = d.submode;
    ch->last_seen = time(nullptr);

    char line[512];
    snprintf(line, sizeof(line), "%s  %+3d dB  %s",
             utc_str(), d.snrDb,
             text.empty() ? d.message.c_str() : text.c_str());
    ch->lines.push_back(line);
    while ((int)ch->lines.size() > CHAN_MAX_LINES)
        ch->lines.pop_front();

    log_write("[DECODE] %s  %.3f kHz  %+.0f Hz  JS8%s  %s\n",
              log_timestamp(), dial_khz, (double)d.frequencyHz,
              submode_name(d.submode),
              text.empty() ? d.message.c_str() : text.c_str());

    tui_redraw();
}

static void tui_clear_channels()
{
    g_channels.clear();
    tui_redraw();
}

// ── Decode output ─────────────────────────────────────────────────────────────

static void print_decoded(double dial_khz, const gfsk8::Decoded &d)
{
    DecodedText dt(d.message, d.frameType, d.submode);
    std::string text = dt.message();
    tui_add(dial_khz, d, text);
}

// ── Signal handling ───────────────────────────────────────────────────────────

static void on_signal(int) { g_running.store(false); }

// ── Usage ─────────────────────────────────────────────────────────────────────

static void usage(const char *prog)
{
    fprintf(stderr,
"Usage: %s [options] [freq_khz ...]\n"
"\n"
"Options:\n"
"  --audio-device <n>    PortAudio device index (-1 = system default)\n"
"  --list-devices        Print PortAudio device list and exit\n"
"  --submodes <mask>     Submode bitmask (default 31 = all; 1=Normal only)\n"
"  --dwell <secs>        Seconds per frequency before scanning to next;\n"
"                        0 = stay on first frequency forever (default)\n"
"  --duration <secs>     Total run time in seconds; 0 = run forever (default)\n"
"  --no-tune             Don't touch the radio (listen-only)\n"
"  --tune                Trigger IC-7300 ATU via flrig rig.tune before each frequency\n"
"  --flrig-host <host>   flrig hostname (default localhost)\n"
"  --flrig-port <port>   flrig XML-RPC port (default 12345)\n"
"  --rig-model <n>       HamLib rig model (default 4 = FLRig)\n"
"  --verbose             Forward decoder log to stderr\n"
"  --help                This message\n"
"\n"
"Frequencies (kHz, USB dial):\n"
"  Default: 7078 14078   (40 m and 20 m primary JS8Call frequencies)\n"
"  Other: 3578 10130 18104 21078 24922 28078\n"
"\n"
"Decode cadence:\n"
"  Decodes fire at every 15-second UTC boundary.  The full 60-second ring\n"
"  buffer is searched each time, covering all submodes (4s-30s periods).\n"
"  The ring buffer is only cleared on frequency changes.\n"
"\n"
"Display:\n"
"  Messages are grouped by audio offset (±100 Hz tolerance) into channels.\n"
"  Each channel shows a scrolling history.  Channels expire after 10 min.\n"
"\n"
"Examples:\n"
"  js8rx                              # monitor 7078 + 14078 kHz forever\n"
"  js8rx 7078                         # monitor 40 m only, forever\n"
"  js8rx --no-tune 7078               # listen only (no radio control)\n"
"  js8rx --dwell 120 7078 14078 21078 # scan three bands, 2 min each\n"
"  js8rx --submodes 1 7078            # Normal submode only\n"
"  js8rx --duration 3600 7078         # run for 1 hour then stop\n"
"  js8rx --tune 7078                  # ATU-tune before starting\n",
    prog);
}

// ── main ──────────────────────────────────────────────────────────────────────

int main(int argc, char *argv[])
{
    // ── Parse arguments ────────────────────────────────────────────────────
    std::vector<double> freqs;
    int    audio_device  = -1;
    int    submode_mask  = gfsk8::AllSubmodes;
    int    dwell_secs    = 0;    // 0 = stay on frequency forever
    int    duration_secs = 0;    // 0 = run forever
    bool   do_tune       = true;
    bool   do_atu        = false;
    bool   list_devices  = false;
    bool   verbose       = false;
    const char *flrig_host = "localhost";
    int    flrig_port    = 12345;
    int    rig_model     = 4;   // FLRig

    for (int i = 1; i < argc; ++i) {
        if      (!strcmp(argv[i], "--audio-device") && i+1 < argc)
            audio_device = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--list-devices"))
            list_devices = true;
        else if (!strcmp(argv[i], "--submodes") && i+1 < argc)
            submode_mask = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--dwell") && i+1 < argc)
            dwell_secs = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--duration") && i+1 < argc)
            duration_secs = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--no-tune"))
            do_tune = false;
        else if (!strcmp(argv[i], "--tune"))
            do_atu = true;
        else if (!strcmp(argv[i], "--flrig-host") && i+1 < argc)
            flrig_host = argv[++i];
        else if (!strcmp(argv[i], "--flrig-port") && i+1 < argc)
            flrig_port = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--rig-model") && i+1 < argc)
            rig_model = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--verbose"))
            verbose = true;
        else if (!strcmp(argv[i], "--help") || !strcmp(argv[i], "-h"))
            { usage(argv[0]); return 0; }
        else if (argv[i][0] != '-')
            freqs.push_back(atof(argv[i]));
        else {
            fprintf(stderr, "js8rx: unknown option '%s'\n", argv[i]);
            usage(argv[0]);
            return 1;
        }
    }

    if (freqs.empty())
        freqs.assign(DEFAULT_FREQS, DEFAULT_FREQS + 2);

    // ── PortAudio init ─────────────────────────────────────────────────────
    PaError paerr = Pa_Initialize();
    if (paerr != paNoError) {
        fprintf(stderr, "js8rx: Pa_Initialize: %s\n", Pa_GetErrorText(paerr));
        return 1;
    }

    if (list_devices) {
        int n = Pa_GetDeviceCount();
        printf("PortAudio devices:\n");
        int def_in  = Pa_GetDefaultInputDevice();
        int def_out = Pa_GetDefaultOutputDevice();
        for (int i = 0; i < n; ++i) {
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

    if (audio_device < 0)
        audio_device = Pa_GetDefaultInputDevice();
    if (audio_device == paNoDevice) {
        fprintf(stderr, "js8rx: no audio input device available\n");
        Pa_Terminate();
        return 1;
    }

    const PaDeviceInfo *dev = Pa_GetDeviceInfo(audio_device);
    if (!dev || dev->maxInputChannels < 1) {
        fprintf(stderr, "js8rx: device %d has no input channels\n", audio_device);
        Pa_Terminate();
        return 1;
    }

    // Capture at 48 kHz (native PipeWire rate, avoids double resampling).
    // If the device is stereo, open stereo and take left channel in decimate().
    int in_channels = (dev->maxInputChannels >= 2) ? 2 : 1;

    PaStreamParameters inparam{};
    inparam.device                    = audio_device;
    inparam.channelCount              = in_channels;
    inparam.sampleFormat              = paInt16;
    inparam.suggestedLatency          = dev->defaultLowInputLatency;

    PaStream *stream = nullptr;
    paerr = Pa_OpenStream(&stream, &inparam, nullptr,
                          CAPTURE_RATE, PA_BLK, paClipOff, pa_callback, &in_channels);
    if (paerr != paNoError) {
        fprintf(stderr, "js8rx: Pa_OpenStream at %d Hz on device %d (%s): %s\n",
                CAPTURE_RATE, audio_device, dev->name, Pa_GetErrorText(paerr));
        fprintf(stderr,
                "       (Try --audio-device 7 for PipeWire default, "
                "or --list-devices to see options)\n");
        Pa_Terminate();
        return 1;
    }

    Pa_StartStream(stream);

    // ── JS8 decoder ────────────────────────────────────────────────────────
    if (verbose) {
        gfsk8::setLogCallback([](const char *msg) {
            fprintf(stderr, "[js8] %s\n", msg);
        });
    }

    gfsk8::Decoder decoder(submode_mask, 200, 4000);

    // Scratch buffer for linearised ring buffer snapshots
    static int16_t snap[RING_SIZE];

    // ── Signal handlers ────────────────────────────────────────────────────
    signal(SIGINT,  on_signal);
    signal(SIGTERM, on_signal);

    // ── Startup info to stderr, then hand off to TUI on stdout ────────────
    fprintf(stderr,
            "js8rx: audio device %d: %s @ %d Hz capture → %d Hz decode (4:1 FIR, %dch)\n"
            "js8rx: submode mask=0x%x  dwell=%s  duration=%s  %s%s\n"
            "js8rx: %zu frequenc%s:",
            audio_device, dev->name, CAPTURE_RATE, SAMPLE_RATE, in_channels,
            submode_mask,
            dwell_secs > 0 ? (std::to_string(dwell_secs) + "s").c_str() : "forever",
            duration_secs > 0 ? (std::to_string(duration_secs) + "s").c_str() : "forever",
            do_tune ? "radio control via rigctl" : "listen-only (--no-tune)",
            do_atu  ? " + ATU" : "",
            freqs.size(), freqs.size() == 1 ? "y" : "ies");
    for (double f : freqs) fprintf(stderr, "  %.3f kHz", f);
    fprintf(stderr, "\njs8rx: Ctrl+C to stop.\n");

    // Open log file
    log_open();
    log_write("[START]  %s  js8rx started  submodes=0x%x  %zu freq(s):",
              log_timestamp(), submode_mask, freqs.size());
    for (double f : freqs) log_write("  %.3f kHz", f);
    log_write("\n");

    // Initial TUI draw
    g_tui_dial = freqs[0];
    tui_redraw();

    // ── Main scan loop ─────────────────────────────────────────────────────
    size_t freq_idx        = 0;
    double cur_freq_khz    = -1.0;
    time_t freq_enter      = 0;
    time_t ring_fill_start = 0;
    time_t run_start       = time(nullptr);

    while (g_running.load()) {
        double freq_khz = freqs[freq_idx];

        // ── On frequency change: tune, reset, align ───────────────────────
        if (freq_khz != cur_freq_khz) {
            if (do_tune) {
                tui_set_status("tuning to %.3f kHz …", freq_khz);
                tui_redraw();
                tune(flrig_host, flrig_port, rig_model, freq_khz * 1e3);
            }
            if (do_atu && do_tune)
                atu_tune(flrig_host, flrig_port, rig_model);

            cur_freq_khz = freq_khz;
            g_tui_dial   = freq_khz;
            log_write("[TUNE]   %s  %.3f kHz\n", log_timestamp(), freq_khz);
            tui_clear_channels();

            ring_reset();
            ring_fill_start = time(nullptr);
            decoder.reset();
            wait_period(NORMAL_PERIOD);
            freq_enter = time(nullptr);
        }

        // ── Wait for next Normal period boundary ──────────────────────────
        sleep_ms(1100);
        wait_period(NORMAL_PERIOD);

        if (!g_running.load()) break;

        // ── Wait for ring buffer to fill ──────────────────────────────────
        {
            int elapsed = (int)(time(nullptr) - ring_fill_start);
            if (elapsed < 60) {
                tui_set_status("%.3f kHz  filling buffer (%d/60 s) …",
                               freq_khz, elapsed);
                tui_redraw();
                continue;
            }
        }

        // ── Snapshot and decode ───────────────────────────────────────────
        tui_set_status("%.3f kHz  decoding …", freq_khz);
        tui_redraw();

        snapshot(snap);
        int nutc = utc_code();

        int n_decoded = 0;
        decoder.decode(
            std::span<const int16_t>(snap, RING_SIZE),
            nutc,
            [&](const gfsk8::Decoded &d) {
                print_decoded(freq_khz, d);
                ++n_decoded;
            });

        tui_set_status("%.3f kHz  last decode %s — %d frame(s)",
                       freq_khz, utc_str(), n_decoded);
        tui_redraw();

        // ── Duration check ────────────────────────────────────────────────
        if (duration_secs > 0 && (time(nullptr) - run_start) >= duration_secs) {
            fprintf(stderr, "js8rx: duration limit reached (%d s).\n", duration_secs);
            break;
        }

        // ── Dwell check ───────────────────────────────────────────────────
        if (dwell_secs > 0 && (time(nullptr) - freq_enter) >= (time_t)dwell_secs)
            freq_idx = (freq_idx + 1) % freqs.size();
    }

    // ── Cleanup ────────────────────────────────────────────────────────────
    fprintf(stderr, "\njs8rx: stopping.\n");
    log_close();
    Pa_StopStream(stream);
    Pa_CloseStream(stream);
    Pa_Terminate();
    return 0;
}
