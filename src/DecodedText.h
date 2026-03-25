// Ported from JS8Call-improved source (GPL-3.0).
// Qt types replaced with std equivalents; logic is verbatim.
// -*- Mode: C++ -*-
/*
 * Class to handle the formatted string as returned from the decoder
 *
 * VK3ACF August 2013
 */

#pragma once

#include "JS8.h"
#include "Varicode.h"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

class DecodedText {
  public:
    // Constructors

    // Constructor from a GFSK8::Event::Decoded (ported version — no Qt).
    explicit DecodedText(GFSK8::Event::Decoded const &);
    explicit DecodedText(std::string const &frame, int bits, int submode);

    // Inline accessors

    int bits() const { return bits_; }
    std::string compoundCall() const { return compound_; }
    std::vector<std::string> directedMessage() const { return directed_; }
    float dt() const { return dt_; }
    std::string extra() const { return extra_; }
    std::string frame() const { return frame_; }
    uint8_t frameType() const { return frameType_; }
    int frequencyOffset() const { return frequencyOffset_; }
    bool isAlt() const { return isAlt_; }
    bool isCompound() const { return !compound_.empty(); }
    bool isDirectedMessage() const { return (int)directed_.size() > 2; }
    bool isHeartbeat() const { return isHeartbeat_; }
    bool isLowConfidence() const { return isLowConfidence_; }
    std::string message() const { return message_; }
    int snr() const { return snr_; }
    int submode() const { return submode_; }
    // You can use decode_time() from commons.h to split up this integer:
    int time() const { return time_; }

    // Accessors

    std::vector<std::string> messageWords() const;
    // string() method removed: it depends on decode_time() from commons.h
    // which is Qt-specific in the original source.

  private:
    // Unpacking strategies, attempted in order until one of them
    // works or all of them have failed.

    bool tryUnpackFastData(std::string const &);
    bool tryUnpackData(std::string const &);
    bool tryUnpackHeartbeat(std::string const &);
    bool tryUnpackCompound(std::string const &);
    bool tryUnpackDirected(std::string const &);

    static constexpr std::array unpackStrategies = {
        &DecodedText::tryUnpackFastData, &DecodedText::tryUnpackData,
        &DecodedText::tryUnpackHeartbeat, &DecodedText::tryUnpackCompound,
        &DecodedText::tryUnpackDirected};

    // Core constructor; delegated to by the public constructors.

    DecodedText(std::string const &frame, int bits, int submode,
                bool isLowConfidence,
                int time,
                int frequencyOffset, float snr, float dt);

    // Data members ** ORDER DEPENDENCY **

    uint8_t frameType_;
    std::string frame_;
    bool isAlt_;
    bool isHeartbeat_;
    bool isLowConfidence_;
    std::string compound_;
    std::vector<std::string> directed_;
    std::string extra_;
    std::string message_;
    int bits_;
    int submode_;
    int time_;
    int frequencyOffset_;
    int snr_;
    float dt_;
};
