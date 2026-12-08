/*
 * sst-effects - an open source library of audio effects
 * built by Surge Synth Team.
 *
 * Copyright 2018-2023, various authors, as described in the GitHub
 * transaction log.
 *
 * sst-effects is released under the GNU General Public Licence v3
 * or later (GPL-3.0-or-later). The license is found in the "LICENSE"
 * file in the root of this repository, or at
 * https://www.gnu.org/licenses/gpl-3.0.en.html
 *
 * The majority of these effects at initiation were factored from
 * Surge XT, and so git history prior to April 2023 is found in the
 * surge repo, https://github.com/surge-synthesizer/surge
 *
 * All source in sst-effects available at
 * https://github.com/surge-synthesizer/sst-effects
 */

#ifndef INCLUDE_SST_EFFECTS_TAILESTIMATE_H
#define INCLUDE_SST_EFFECTS_TAILESTIMATE_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

/*
 * Tail estimates for the ringout of an effect, in seconds, down to a floor of
 * -120 dB below the signal that went in. An infinite tail (self oscillation,
 * a noise floor, a loop gain of one or more) is `infinite`.
 *
 * The pieces compose with serial (one stage feeds the next, so the tails add)
 * and parallel (the longest branch wins), and toBlocks turns the result into the
 * block count returned by getRingoutDecay, where -1 means run forever.
 */
namespace sst::effects::tail
{
static constexpr double floorDb{120.0};
static constexpr double infinite{std::numeric_limits<double>::infinity()};

// A recirculating loop of length loopSeconds with a gain of g per trip.
inline double feedbackLoop(double loopSeconds, double g)
{
    auto ag = std::fabs(g);
    if (!(ag < 1.0))
        return infinite;
    if (ag == 0.0)
        return loopSeconds;
    return loopSeconds * (1.0 + floorDb / (-20.0 * std::log10(ag)));
}

// A tail described by the time it takes to fall 60 dB.
inline double fromRT60(double rt60Seconds) { return rt60Seconds * floorDb / 60.0; }

// A resonance at f0 with quality Q, whose envelope falls 8.686 dB per time constant
// of Q / (pi * f0). A one pole filter is the Q = 0.5 case.
inline double resonance(double f0, double Q)
{
    return (floorDb / 8.686) * Q / (M_PI * std::max(f0, 1e-6));
}

// A fixed allowance for short filters and smoothers which settle in a few ms each.
static constexpr double shortStageSeconds{0.005};
inline double shortFixed(int stages = 1) { return std::max(stages, 0) * shortStageSeconds; }

inline double serial(double a, double b) { return a + b; }
inline double parallel(double a, double b) { return std::max(a, b); }

// Convert to whole blocks, rounding up. Anything infinite, NaN or too long to count,
// or a count made negative or NaN by the sample rate or block size, returns -1.
inline int32_t toBlocks(double seconds, double sampleRate, int blockSize)
{
    if (std::isnan(seconds) || std::isinf(seconds))
        return -1;

    auto blocks = std::ceil(std::max(seconds, 0.0) * sampleRate / blockSize);
    if (!(blocks >= 0.0 && blocks < (double)std::numeric_limits<int32_t>::max()))
        return -1;

    return (int32_t)blocks;
}

/*
 * The values an estimate was last made from, like the lastf values Reverb 1 keeps, so
 * an effect only redoes its estimate when one of them has changed: a parameter, through
 * the UI or modulation, or the sample rate or tempo. The comparison is exact, so the
 * estimate is always the one those values give.
 */
template <size_t N> struct InputCache
{
    double last[N]{};
    bool valid{false};
    uint32_t recomputes{0}; // how often an estimate was redone, which the tests count

    // true, and remember the values, if any differ from last time or nothing is cached
    template <typename... T> bool changed(T... now)
    {
        static_assert(sizeof...(T) == N, "one value per input");
        const double v[N]{static_cast<double>(now)...};

        bool same = valid;
        for (size_t i = 0; i < N && same; ++i)
            same = v[i] == last[i];
        if (same)
            return false;

        for (size_t i = 0; i < N; ++i)
            last[i] = v[i];
        valid = true;
        ++recomputes;
        return true;
    }

    void invalidate() { valid = false; }
};
} // namespace sst::effects::tail

#endif // INCLUDE_SST_EFFECTS_TAILESTIMATE_H
