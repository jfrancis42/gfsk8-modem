/**
 * @file JSC.h
 * @brief JSC compression/decompression for JS8Call
 *
 * Ported from JS8Call-improved source (GPL-3.0).
 * Qt types replaced with std equivalents; logic is verbatim.
 *
 * (C) 2018 Jordan Sherer <kn4crd@gmail.com> - All Rights Reserved
 */

#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

typedef std::pair<std::vector<bool>, uint32_t>
    CodewordPair; // Pair(Codeword, N) where N = number of characters
typedef std::vector<bool> Codeword; // Codeword bit vector

typedef struct Tuple {
    char const *str;
    int size;
    int index;
} Tuple;

class JSC {
  public:
    static Codeword codeword(uint32_t index, bool separate, uint32_t bytesize,
                             uint32_t s, uint32_t c);
    static std::vector<CodewordPair> compress(std::string const &text);
    static std::string decompress(Codeword const &bits);

    static bool exists(std::string const &w, uint32_t *pIndex);
    static uint32_t lookup(std::string const &w, bool *ok);
    static uint32_t lookup(char const *b, bool *ok);

    static const uint32_t size = 262144;
    static const Tuple map[262144];
    static const Tuple list[262144];

    static const uint32_t prefixSize = 103;
    static const Tuple prefix[103];
};
