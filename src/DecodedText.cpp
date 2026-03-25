// Ported from JS8Call-improved source (GPL-3.0).
// Qt types replaced with std equivalents; logic is verbatim.

/**
 * @file DecodedText.cpp
 * @brief Implementation of DecodedText class
 */

#include "DecodedText.h"
#include "Varicode.h"

#include <algorithm>
#include <cctype>
#include <string>
#include <vector>

/******************************************************************************/
// Constants
/******************************************************************************/

namespace {
// Quality level below which we'll consider a decode to be suspect;
// the UI will generally enclose the decode within [] characters to
// denote it as being sketchy.

constexpr auto QUALITY_THRESHOLD = 0.17f;
} // namespace

/******************************************************************************/
// Local Routines
/******************************************************************************/

namespace {

// Translation of standard submode IDs to their character equivalents.
// This is only used when writing out to ALL.TXT, so we've defined it
// here, but arguably it should be part of GFSK8::Submode or Varicode.

char submodeChar(int const submode) {
    switch (submode) {
    case Varicode::SubmodeType::JS8CallNormal:
        return 'A';
    case Varicode::SubmodeType::JS8CallFast:
        return 'B';
    case Varicode::SubmodeType::JS8CallTurbo:
        return 'C';
    case Varicode::SubmodeType::JS8CallSlow:
        return 'E';
    case Varicode::SubmodeType::JS8CallUltra:
        return 'I';
    default:
        return '~';
    }
}

// Create and return a potentially compound call from the provided
// parts; the parts are at this point guaranteed to be at least of
// size 2, but any part might be empty.

std::string buildCompound(std::vector<std::string> const &parts) {
    // Take first two parts, remove empty strings, join with '/'
    std::vector<std::string> subset;
    for (int i = 0; i < 2 && i < (int)parts.size(); i++) {
        if (!parts[i].empty()) subset.push_back(parts[i]);
    }
    std::string result;
    for (size_t i = 0; i < subset.size(); i++) {
        if (i > 0) result += '/';
        result += subset[i];
    }
    return result;
}

// Helper: trim whitespace from both ends of a string
std::string trimmed(const std::string &s) {
    size_t start = s.find_first_not_of(" \t\r\n");
    if (start == std::string::npos) return "";
    size_t end = s.find_last_not_of(" \t\r\n");
    return s.substr(start, end - start + 1);
}

// Helper: split string by separator, skip empty parts
std::vector<std::string> splitSkipEmpty(const std::string &s, char sep) {
    std::vector<std::string> out;
    std::string cur;
    for (char c : s) {
        if (c == sep) {
            if (!cur.empty()) { out.push_back(cur); cur.clear(); }
        } else {
            cur += c;
        }
    }
    if (!cur.empty()) out.push_back(cur);
    return out;
}

// Helper: join vector of strings with separator
std::string join(const std::vector<std::string> &v, const std::string &sep) {
    std::string out;
    for (size_t i = 0; i < v.size(); i++) {
        if (i > 0) out += sep;
        out += v[i];
    }
    return out;
}

} // namespace

/******************************************************************************/
// Private Implementation
/******************************************************************************/

// Core constructor, called by the two public constructors.
// Attempts to unpack, using the unpack strategies defined
// in the order of the unpack strategies array, until one
// of them works or all of them have failed.

/**
 * @private
 * @brief Construct a new Decoded Text:: Decoded Text object (private)
 */
DecodedText::DecodedText(std::string const &frame, int bits, int submode,
                         bool isLowConfidence, int time, int frequencyOffset,
                         float snr, float dt)
    : frameType_(Varicode::FrameUnknown), frame_(frame), isAlt_(false),
      isHeartbeat_(false), isLowConfidence_(isLowConfidence), message_(frame_),
      bits_(bits), submode_(submode), time_(time),
      frequencyOffset_(frequencyOffset), snr_((int)snr), dt_(dt) {
    auto const m = trimmed(message());

    if ((int)m.size() < 12 || m.find(' ') != std::string::npos)
        return;

    for (auto unpack : unpackStrategies) {
        if ((this->*unpack)(m))
            break;
    }
}

/**
 * @private
 * @brief Try to unpack fast data message (private)
 */
bool DecodedText::tryUnpackFastData(std::string const &m) {
    if ((bits_ & Varicode::JS8CallData) != Varicode::JS8CallData)
        return false;

    auto const data = Varicode::unpackFastDataMessage(m);
    if (data.empty()) {
        return false;
    } else {
        message_ = data;
        frameType_ = Varicode::FrameData;
        return true;
    }
}

/**
 * @private
 * @brief Try to unpack data message (private)
 */
bool DecodedText::tryUnpackData(std::string const &m) {
    if ((bits_ & Varicode::JS8CallData) == Varicode::JS8CallData)
        return false;

    auto const data = Varicode::unpackDataMessage(m);
    if (data.empty()) {
        return false;
    } else {
        message_ = data;
        frameType_ = Varicode::FrameData;
        return true;
    }
}

/**
 * @private
 * @brief Try to unpack heartbeat message (private)
 */
bool DecodedText::tryUnpackHeartbeat(std::string const &m) {
    if ((bits_ & Varicode::JS8CallData) == Varicode::JS8CallData)
        return false;

    bool isAlt = false;
    uint8_t type = Varicode::FrameUnknown;
    uint8_t bits3 = 0;
    auto const parts =
        Varicode::unpackHeartbeatMessage(m, &type, &isAlt, &bits3);

    if ((int)parts.size() < 2)
        return false;

    // Heartbeat Alt Type
    // ------------------
    // 1         0   HB
    // 1         1   CQ

    frameType_ = type;
    isHeartbeat_ = true;
    isAlt_ = isAlt;
    extra_ = (parts.size() > 2) ? parts[2] : std::string{};
    compound_ = buildCompound(parts);
    message_ = compound_ + ": ";

    if (isAlt) {
        message_ += "@ALLCALL " + Varicode::cqString(bits3);
    } else {
        auto const sbits3 = Varicode::hbString(bits3);
        message_ += "@HB " + (sbits3 == "HB" ? std::string("HEARTBEAT") : sbits3);
    }

    message_ += ' ' + extra_ + ' ';

    return true;
}

/**
 * @private
 * @brief Try to unpack compound message (private)
 */
bool DecodedText::tryUnpackCompound(std::string const &m) {
    uint8_t type = Varicode::FrameUnknown;
    uint8_t bits3 = 0;
    auto const parts = Varicode::unpackCompoundMessage(m, &type, &bits3);

    if ((int)parts.size() < 2 ||
        (bits_ & Varicode::JS8CallData) == Varicode::JS8CallData)
        return false;

    frameType_ = type;
    // extra_ = parts[2..].join(' ')
    {
        std::vector<std::string> tail(parts.begin() + 2, parts.end());
        extra_ = join(tail, " ");
    }
    compound_ = buildCompound(parts);

    if (type == Varicode::FrameCompound) {
        message_ = compound_ + ": ";
    } else if (type == Varicode::FrameCompoundDirected) {
        message_ = compound_ + extra_ + ' ';

        directed_.reserve(parts.size() - 2 + 2);
        directed_ = {"<....>", compound_};
        for (size_t i = 2; i < parts.size(); i++) {
            directed_.push_back(parts[i]);
        }
    }

    return true;
}

/**
 * @private
 * @brief Try to unpack directed message (private)
 */
bool DecodedText::tryUnpackDirected(std::string const &m) {
    if ((bits_ & Varicode::JS8CallData) == Varicode::JS8CallData)
        return false;

    uint8_t type = Varicode::FrameUnknown;
    std::vector<std::string> const parts = Varicode::unpackDirectedMessage(m, &type);

    if (parts.empty())
        return false;

    switch ((int)parts.size()) {
    case 3: // Directed message         => "0: 12 "
    case 4: // Directed numeric message => "0: 12 3 "
    {
        // parts[0] + ": " + parts[1] + parts[2..].join(' ') + ' '
        std::vector<std::string> tail(parts.begin() + 2, parts.end());
        message_ = parts[0] + ": " + parts[1] + join(tail, " ") + ' ';
        break;
    }
    default: // Free text message
        message_ = join(parts, "");
        break;
    }

    directed_ = parts;
    frameType_ = type;

    return true;
}

/******************************************************************************/
// Public Implementation
/******************************************************************************/

// Main constructor, used to interpret Decoded events emitted by the JS8
// decoder.

/**
 * @brief Construct a new Decoded Text:: Decoded Text object
 * @param decoded — GFSK8::Event::Decoded (std::string-based, no Qt)
 */
DecodedText::DecodedText(GFSK8::Event::Decoded const &decoded)
    : DecodedText(decoded.data, decoded.type,
                  decoded.mode, decoded.quality < QUALITY_THRESHOLD,
                  decoded.utc, (int)decoded.frequency, decoded.snr, decoded.xdt) {}

// Constructor used internally.

/**
 * @brief Construct a new Decoded Text:: Decoded Text object
 * @param frame
 * @param bits
 * @param submode
 */
DecodedText::DecodedText(std::string const &frame, int const bits,
                         int const submode)
    : DecodedText(frame, bits, submode, false, 0, 0, 0.0f, 0.0f) {}

// Simple word split for free text messages.

/**
 * @brief Get the message words
 * @return std::vector<std::string>
 */
std::vector<std::string> DecodedText::messageWords() const {
    std::vector<std::string> words;

    // Item 0 is the whole message (mimic regex capture list)
    words.push_back(message_);
    auto split = splitSkipEmpty(message_, ' ');
    words.insert(words.end(), split.begin(), split.end());

    return words;
}

/******************************************************************************/
