#ifndef COMMONS_H
#define COMMONS_H

#include <cstdint>
#include <mutex>

#define GFSK8_NSPS           6192
#define GFSK8_NSMAX          6827
#define GFSK8_NTMAX          60
#define GFSK8_RX_SAMPLE_RATE 12000
#define GFSK8_RX_SAMPLE_SIZE (GFSK8_NTMAX * GFSK8_RX_SAMPLE_RATE)

#define GFSK8_ALLOW_EXTENDED 1
#define GFSK8_AUTO_SYNC      1

#define GFSK8_NUM_SYMBOLS    79
#define GFSK8_ENABLE_NORMAL    1
#define GFSK8_ENABLE_FAST    1
#define GFSK8_ENABLE_TURBO    1
#define GFSK8_ENABLE_SLOW    1
#define GFSK8_ENABLE_ULTRA    1

#define GFSK8_NORMAL_SYMBOL_SAMPLES 1920
#define GFSK8_NORMAL_TX_SECONDS     15
#define GFSK8_NORMAL_START_DELAY_MS 500

#define GFSK8_FAST_SYMBOL_SAMPLES 1200
#define GFSK8_FAST_TX_SECONDS     10
#define GFSK8_FAST_START_DELAY_MS 200

#define GFSK8_TURBO_SYMBOL_SAMPLES 600
#define GFSK8_TURBO_TX_SECONDS     6
#define GFSK8_TURBO_START_DELAY_MS 100

#define GFSK8_SLOW_SYMBOL_SAMPLES 3840
#define GFSK8_SLOW_TX_SECONDS     30
#define GFSK8_SLOW_START_DELAY_MS 500

#define GFSK8_ULTRA_SYMBOL_SAMPLES 384
#define GFSK8_ULTRA_TX_SECONDS     4
#define GFSK8_ULTRA_START_DELAY_MS 100

extern struct dec_data
{
  std::int16_t d2[GFSK8_RX_SAMPLE_SIZE];
  struct
  {
    int nutc;
    int nfqso;
    bool newdat;
    int nfa;
    int nfb;
    bool syncStats;
    int kin;
    int kposA;
    int kposB;
    int kposC;
    int kposE;
    int kposI;
    int kszA;
    int kszB;
    int kszC;
    int kszE;
    int kszI;
    int nsubmodes;
  } params;
} dec_data;

extern struct specData
{
  float savg[GFSK8_NSMAX];
  float slin[GFSK8_NSMAX];
} specData;

extern std::mutex fftw_mutex;

inline int code_time(int hour, int minute, int second) {
    return hour * 10000 + minute * 100 + second;
}

struct hour_minute_second { int hour; int minute; int second; };

inline hour_minute_second decode_time(int nutc) {
    return { nutc / 10000, nutc % 10000 / 100, nutc % 100 };
}

#endif // COMMONS_H
