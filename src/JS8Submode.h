#pragma once
// JS8Submode.h — stripped of Qt (no QString, no QObject::tr).

#include "JS8.h"

#include <stdexcept>
#include <string>

namespace GFSK8::Submode {

struct error : public std::runtime_error {
    explicit error(std::string const &what) : std::runtime_error(what) {}
};

std::string name(int);
unsigned int bandwidth(int);
Costas::Type costas(int);
unsigned int period(int);
unsigned int samplesForOneSymbol(int);
unsigned int samplesForSymbols(int);
unsigned int samplesNeeded(int);
unsigned int samplesPerPeriod(int);
int rxSNRThreshold(int);
int rxThreshold(int);
unsigned int startDelayMS(int);
double toneSpacing(int);
double dataDuration(int);
double txDuration(int);

int computeCycleForDecode(int, int);
int computeAltCycleForDecode(int, int, int);
double computeRatio(int, double);

} // namespace GFSK8::Submode
