/**
 * @file JSC.cpp
 * @brief Implementation of JSC class for compression and decompression
 *
 * Ported from JS8Call-improved source (GPL-3.0).
 * Qt types replaced with std equivalents; logic is verbatim.
 *
 * (C) 2018 Jordan Sherer <kn4crd@gmail.com> - All Rights Reserved
 */

#include "JSC.h"
#include "Varicode.h"

#include <cmath>
#include <cstring>
#include <unordered_map>

static std::unordered_map<std::string, uint32_t> LOOKUP_CACHE;

/**
 * @brief Generates a codeword for the given index and parameters.
 */
Codeword JSC::codeword(uint32_t index, bool separate, uint32_t bytesize,
                       uint32_t s, uint32_t c) {
    std::vector<Codeword> out;

    uint32_t v = ((index % s) << 1) + (uint32_t)separate;
    out.insert(out.begin(), Varicode::intToBits(v, bytesize + 1));

    uint32_t x = index / s;
    while (x > 0) {
        x -= 1;
        out.insert(out.begin(), Varicode::intToBits((x % c) + s, bytesize));
        x /= c;
    }

    Codeword word;
    for (auto const &w : out) {
        word.insert(word.end(), w.begin(), w.end());
    }

    return word;
}

/**
 * @brief Compresses the given text into a list of codeword pairs.
 */
std::vector<CodewordPair> JSC::compress(std::string const &text) {
    std::vector<CodewordPair> out;

    const uint32_t b = 4;
    const uint32_t s = 7;
    const uint32_t c = (uint32_t)pow(2, 4) - s;

    std::string space(" ");

    // Split text by spaces (keeping empty parts)
    std::vector<std::string> words;
    {
        std::string cur;
        for (char ch : text) {
            if (ch == ' ') {
                words.push_back(cur);
                cur.clear();
            } else {
                cur += ch;
            }
        }
        words.push_back(cur);
    }

    for (int i = 0, len = (int)words.size(); i < len; i++) {
        std::string w = words[i];

        bool isLastWord = (i == len - 1);
        bool ok = false;
        bool isSpaceCharacter = false;

        // if this is an empty part, it should be a space, unless its the last word.
        if (w.empty() && !isLastWord) {
            w = space;
            isSpaceCharacter = true;
        }

        while (!w.empty()) {
            // this does both prefix and full match lookup
            auto index = lookup(w, &ok);
            if (!ok) {
                break;
            }

            auto t = JSC::map[index];

            w = w.substr(t.size);

            bool isLast = w.empty();
            bool shouldAppendSpace = isLast && !isSpaceCharacter && !isLastWord;

            out.push_back(
                {codeword(index, shouldAppendSpace, b, s, c),
                 (uint32_t)t.size + (shouldAppendSpace
                                         ? 1
                                         : 0) /* for the space that follows */});
        }
    }

    return out;
}

/**
 * @brief Decompresses the given bit vector into a string.
 */
std::string JSC::decompress(Codeword const &bitvec) {
    const uint32_t b = 4;
    const uint32_t s = 7;
    const uint32_t c = (uint32_t)pow(2, b) - s;

    std::vector<std::string> out;

    uint32_t base[8];
    base[0] = 0;
    base[1] = s;
    base[2] = base[1] + s * c;
    base[3] = base[2] + s * c * c;
    base[4] = base[3] + s * c * c * c;
    base[5] = base[4] + s * c * c * c * c;
    base[6] = base[5] + s * c * c * c * c * c;
    base[7] = base[6] + s * c * c * c * c * c * c;

    std::vector<uint64_t> bytes;
    std::vector<uint32_t> separators;

    int i = 0;
    int count = (int)bitvec.size();
    while (i < count) {
        Codeword b4(bitvec.begin() + i, bitvec.begin() + std::min(i + 4, count));
        if ((int)b4.size() != 4) {
            break;
        }
        uint64_t byte = Varicode::bitsToInt(b4);
        bytes.push_back(byte);
        i += 4;

        if (byte < s) {
            if (count - i > 0 && bitvec[i]) {
                separators.push_back((uint32_t)bytes.size() - 1);
            }
            i += 1;
        }
    }

    uint32_t start = 0;
    while (start < (uint32_t)bytes.size()) {
        uint32_t k = 0;
        uint32_t j = 0;

        while (start + k < (uint32_t)bytes.size() && bytes[start + k] >= s) {
            j = j * c + (uint32_t)(bytes[start + k] - s);
            k++;
        }
        if (j >= JSC::size) {
            break;
        }

        if (start + k >= (uint32_t)bytes.size()) {
            break;
        }
        j = j * s + (uint32_t)bytes[start + k] + base[k];

        if (j >= JSC::size) {
            break;
        }

        // map is in latin1 format
        out.push_back(std::string(JSC::map[j].str));
        if (!separators.empty() && separators.front() == start + k) {
            out.push_back(" ");
            separators.erase(separators.begin());
        }

        start = start + (k + 1);
    }

    std::string result;
    for (auto const &s2 : out) {
        result += s2;
    }
    return result;
}

/**
 * @brief Checks if the given word exists in the compression map.
 */
bool JSC::exists(std::string const &w, uint32_t *pIndex) {
    bool found = false;
    uint32_t index = lookup(w, &found);
    if (pIndex)
        *pIndex = index;
    return found && JSC::map[index].size == (int)w.length();
}

/**
 * @brief Looks up the index of the given word in the compression map.
 */
uint32_t JSC::lookup(std::string const &w, bool *ok) {
    auto it = LOOKUP_CACHE.find(w);
    if (it != LOOKUP_CACHE.end()) {
        if (ok)
            *ok = true;
        return it->second;
    }

    bool found = false;
    uint32_t result = lookup(w.c_str(), &found);
    if (found) {
        LOOKUP_CACHE[w] = result;
    }

    if (ok)
        *ok = found;
    return result;
}

/**
 * @brief Looks up the index of the given C-style string in the compression map.
 */
uint32_t JSC::lookup(char const *b, bool *ok) {
    uint32_t index = 0;
    uint32_t count = 0;
    bool found = false;

    // first find prefix match to jump into the list faster
    for (uint32_t i = 0; i < JSC::prefixSize; i++) {
        // skip obvious non-prefixes...
        if (b[0] != JSC::prefix[i].str[0]) {
            continue;
        }

        // ok, we found one... let's end early for single char strings.
        if (JSC::prefix[i].size == 1) {
            if (ok)
                *ok = true;
            return JSC::list[JSC::prefix[i].index].index;
        }

        // otherwise, keep track of the first index in the list and the number
        // of elements
        index = JSC::prefix[i].index;
        count = JSC::prefix[i].size;
        found = true;
        break;
    }

    // no prefix found... no lookup
    if (!found) {
        if (ok)
            *ok = false;
        return 0;
    }

    // now that we have the first index in the list, let's just iterate through
    // the list, comparing words along the way
    for (uint32_t i = index; i < index + count; i++) {
        uint32_t len = JSC::list[i].size;
        if (strncmp(b, JSC::list[i].str, len) == 0) {
            if (ok)
                *ok = true;
            return JSC::list[i].index;
        }
    }

    if (ok)
        *ok = false;
    return 0;
}
