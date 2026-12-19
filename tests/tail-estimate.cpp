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

#include <cmath>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "catch2.hpp"
#include "sst/basic-blocks/simd/setup.h"

#include "sst/effects/ConcreteConfig.h"
#include "sst/effects/TailEstimate.h"

#include "sst/effects/Bonsai.h"
#include "sst/effects/Delay.h"
#include "sst/effects/Flanger.h"
#include "sst/effects/Reverb2.h"
#include "sst/effects/TreeMonster.h"

namespace sfx = sst::effects;
namespace tail = sst::effects::tail;
using cfg = sfx::core::ConcreteConfig;

TEST_CASE("Tail estimate formulas")
{
    SECTION("Feedback loop")
    {
        REQUIRE(tail::feedbackLoop(0.1, 1.0) == tail::infinite);
        REQUIRE(tail::feedbackLoop(0.1, -1.0) == tail::infinite);
        REQUIRE(tail::feedbackLoop(0.1, 1.5) == tail::infinite);
        REQUIRE(tail::feedbackLoop(0.1, std::nan("")) == tail::infinite);

        // no feedback is one trip through the loop
        REQUIRE(tail::feedbackLoop(0.1, 0.0) == 0.1);

        // a half gain loses 6.02 dB a trip, so takes 1 + 120 / 6.02 trips
        REQUIRE(tail::feedbackLoop(0.1, 0.5) == Approx(0.1 * (1 + 120 / 6.0206)).epsilon(1e-4));
        REQUIRE(tail::feedbackLoop(0.1, -0.5) == tail::feedbackLoop(0.1, 0.5));
        REQUIRE(tail::feedbackLoop(0.1, 0.9) > tail::feedbackLoop(0.1, 0.5));
    }

    SECTION("RT60 and resonance")
    {
        REQUIRE(tail::fromRT60(2.0) == Approx(4.0));
        REQUIRE(tail::fromRT60(0.0) == 0.0);

        // a one pole at f has a time constant of 1 / (2 pi f) and falls 120 dB in ln(1e6) of them
        auto onePole = std::log(1e6) / (2 * M_PI * 100.0);
        REQUIRE(tail::resonance(100.0, 0.5) == Approx(onePole).epsilon(1e-3));
        REQUIRE(tail::resonance(100.0, 10.0) == Approx(20 * tail::resonance(100.0, 0.5)));
        REQUIRE(tail::resonance(200.0, 10.0) == Approx(0.5 * tail::resonance(100.0, 10.0)));
    }

    SECTION("Short, serial and parallel")
    {
        REQUIRE(tail::shortFixed() == tail::shortStageSeconds);
        REQUIRE(tail::shortFixed(3) == Approx(3 * tail::shortStageSeconds));
        REQUIRE(tail::shortFixed(-1) == 0.0);

        REQUIRE(tail::serial(1.0, 2.0) == 3.0);
        REQUIRE(tail::parallel(1.0, 2.0) == 2.0);
        REQUIRE(tail::serial(1.0, tail::infinite) == tail::infinite);
        REQUIRE(tail::parallel(1.0, tail::infinite) == tail::infinite);
    }

    SECTION("Seconds to blocks")
    {
        REQUIRE(tail::toBlocks(1.0, 48000, 32) == 1500);
        REQUIRE(tail::toBlocks(1.0, 44100, 32) == 1379);
        REQUIRE(tail::toBlocks(0.0001, 48000, 32) == 1);
        REQUIRE(tail::toBlocks(0.0, 48000, 32) == 0);
        REQUIRE(tail::toBlocks(-1.0, 48000, 32) == 0);
        REQUIRE(tail::toBlocks(tail::infinite, 48000, 32) == -1);
        REQUIRE(tail::toBlocks(std::nan(""), 48000, 32) == -1);
        REQUIRE(tail::toBlocks(1e9, 48000, 1) == -1);
        REQUIRE(tail::toBlocks(1.0, -48000, 32) == -1);
        REQUIRE(tail::toBlocks(1.0, 48000, -32) == -1);
        REQUIRE(tail::toBlocks(1.0, 48000, 0) == -1);
    }
}

namespace
{
struct Ringout
{
    int estimate{-1};
    int measured{0};
    bool decayed{false};
};

/*
 * Half a second of noise at -6 dBFS, then silence. The estimate is read when the noise
 * stops, and measured is the count of silent blocks until the output last sits above
 * -96 dB relative to the burst. A finite estimate is run past by a quarter plus a second,
 * an infinite one for maxSeconds, and the tail has decayed if the last half second of that
 * is quiet.
 */
template <typename FX>
Ringout measureRingout(double sampleRate, const std::function<void(float *)> &setParams,
                       double maxSeconds)
{
    auto gs = cfg::GlobalStorage(sampleRate);
    auto es = cfg::EffectStorage();
    auto fx = std::make_unique<FX>(&gs, &es, nullptr);
    for (int i = 0; i < FX::numParams; ++i)
        fx->paramStorage[i] = fx->paramAt(i).defaultVal;
    setParams(fx->paramStorage);
    fx->initialize();

    float L alignas(16)[cfg::blockSize], R alignas(16)[cfg::blockSize];
    uint32_t seed{8675309};
    auto noise = [&seed]() {
        seed = seed * 1664525u + 1013904223u;
        return (float)(seed >> 8) / (float)(1 << 24) * 2.f - 1.f;
    };

    auto burstBlocks = (int)(0.5 * sampleRate / cfg::blockSize);
    for (int b = 0; b < burstBlocks; ++b)
    {
        for (int s = 0; s < cfg::blockSize; ++s)
        {
            L[s] = 0.5f * noise();
            R[s] = 0.5f * noise();
        }
        fx->processBlock(L, R);
    }

    Ringout res;
    res.estimate = fx->getRingoutDecay();

    auto secondBlocks = (int)(sampleRate / cfg::blockSize);
    auto runBlocks = res.estimate >= 0 ? res.estimate + res.estimate / 4 + secondBlocks
                                       : (int)(maxSeconds * secondBlocks);

    const float threshold = 0.5f * std::pow(10.f, -96.f / 20.f);
    for (int b = 0; b < runBlocks; ++b)
    {
        memset(L, 0, sizeof(L));
        memset(R, 0, sizeof(R));
        fx->processBlock(L, R);
        for (int s = 0; s < cfg::blockSize; ++s)
        {
            if (std::fabs(L[s]) > threshold || std::fabs(R[s]) > threshold)
                res.measured = b + 1;
        }
    }
    res.decayed = res.measured < runBlocks - secondBlocks / 2;
    return res;
}

enum class Expect
{
    finite,  // a finite estimate which the measured tail never passes
    infinite // an estimate of run forever, where the effect really never goes quiet
};

struct Case
{
    std::string name;
    std::function<void(float *)> setParams;
    Expect expect{Expect::finite};
    double sampleRate{48000};
};

template <typename FX> void checkRingout(const std::vector<Case> &cases)
{
    for (const auto &c : cases)
    {
        auto r = measureRingout<FX>(c.sampleRate, c.setParams, 20.0);
        INFO(FX::displayName << " " << c.name << " at " << c.sampleRate << " estimate "
                             << r.estimate << " measured " << r.measured << " blocks");
        if (c.expect == Expect::finite)
        {
            REQUIRE(r.estimate >= 0);
            REQUIRE(r.decayed);
            REQUIRE(r.measured <= r.estimate);
            // nor wildly long, within 25 times the measured tail plus a second
            REQUIRE(r.estimate <= 25 * r.measured + (int)(c.sampleRate / cfg::blockSize));
        }
        else
        {
            REQUIRE(r.estimate == -1);
            REQUIRE(!r.decayed);
        }
    }
}
} // namespace

TEST_CASE("Measured ringout never outlasts the estimate")
{
    SECTION("Flanger")
    {
        using FX = sfx::flanger::Flanger<cfg>;
        checkRingout<FX>({
            {"defaults", [](auto *) {}},
            {"defaults", [](auto *) {}, Expect::finite, 44100},
            {"defaults", [](auto *) {}, Expect::finite, 96000},
            {"low pitch full depth",
             [](auto *p) {
                 p[FX::fl_voice_basepitch] = 0;
                 p[FX::fl_depth] = 1;
             }},
            {"one voice feedback 0.25 low pitch",
             [](auto *p) {
                 p[FX::fl_voices] = 1;
                 p[FX::fl_feedback] = 0.25;
                 p[FX::fl_voice_basepitch] = 0;
             }},
            {"one voice feedback 0.5",
             [](auto *p) {
                 p[FX::fl_voices] = 1;
                 p[FX::fl_feedback] = 0.5;
             }},
            {"high pitch undamped light feedback",
             [](auto *p) {
                 p[FX::fl_voice_basepitch] = 127;
                 p[FX::fl_damping] = 0;
                 p[FX::fl_feedback] = 0.05;
             }},
            {"one voice feedback 0.9 high pitch",
             [](auto *p) {
                 p[FX::fl_voices] = 1;
                 p[FX::fl_feedback] = 0.9;
                 p[FX::fl_voice_basepitch] = 127;
             }},
            {"arp feedback 0.5 undamped",
             [](auto *p) {
                 p[FX::fl_mode] = FX::flm_arp_mix;
                 p[FX::fl_feedback] = 0.5;
                 p[FX::fl_damping] = 0;
             }},
            {"one voice feedback 0.5 noise lfo",
             [](auto *p) {
                 p[FX::fl_voices] = 1;
                 p[FX::fl_feedback] = 0.5;
                 p[FX::fl_wave] = FX::flw_sng;
             }},
            {"four voices feedback 0.75 low pitch",
             [](auto *p) {
                 p[FX::fl_feedback] = 0.75;
                 p[FX::fl_voice_basepitch] = 0;
             },
             Expect::infinite},
            {"one voice full feedback",
             [](auto *p) {
                 p[FX::fl_voices] = 1;
                 p[FX::fl_feedback] = 1;
             },
             Expect::infinite},
        });
    }

    SECTION("Bonsai")
    {
        using FX = sfx::bonsai::Bonsai<cfg>;
        checkRingout<FX>({
            {"defaults", [](auto *) {}},
            {"defaults", [](auto *) {}, Expect::finite, 44100},
            {"defaults", [](auto *) {}, Expect::finite, 96000},
            {"no noise sensitivity", [](auto *p) { p[FX::b_noise_sensitivity] = 0; }},
            {"noise sensitivity 0.3 loud noise",
             [](auto *p) {
                 p[FX::b_noise_sensitivity] = 0.3;
                 p[FX::b_noise_gain] = 24;
             }},
            {"full dull", [](auto *p) { p[FX::b_dull] = 1; }},
            {"full bass boost and distortion",
             [](auto *p) {
                 p[FX::b_bass_boost] = 24;
                 p[FX::b_bass_distort] = 1;
             }},
            {"full saturation and gains",
             [](auto *p) {
                 p[FX::b_tape_sat] = 1;
                 p[FX::b_gain_in] = 24;
                 p[FX::b_gain_out] = 24;
             }},
            {"slight dull with gain",
             [](auto *p) {
                 p[FX::b_dull] = 0.05;
                 p[FX::b_tape_dist_mode] = FX::bdm_tanh;
                 p[FX::b_tape_sat] = 0.5;
                 p[FX::b_noise_gain] = 17;
                 p[FX::b_gain_out] = 16;
             },
             Expect::finite, 96000},
            {"full noise sensitivity", [](auto *p) { p[FX::b_noise_sensitivity] = 1; },
             Expect::infinite},
            {"noise sensitivity 0.75 quiet noise",
             [](auto *p) {
                 p[FX::b_noise_sensitivity] = 0.75;
                 p[FX::b_noise_gain] = -24;
             },
             Expect::infinite, 44100},
        });
    }

    SECTION("Delay")
    {
        using FX = sfx::delay::Delay<cfg>;
        checkRingout<FX>({
            {"defaults", [](auto *) {}},
            {"defaults", [](auto *) {}, Expect::finite, 44100},
            {"short with feedback 0.9",
             [](auto *p) {
                 p[FX::dly_time_left] = -4;
                 p[FX::dly_time_right] = -4;
                 p[FX::dly_feedback] = 0.9;
             }},
            {"long with feedback 0.5",
             [](auto *p) {
                 p[FX::dly_time_left] = 0;
                 p[FX::dly_time_right] = 1;
                 p[FX::dly_feedback] = 0.5;
             }},
            {"feedback and crossfeed",
             [](auto *p) {
                 p[FX::dly_feedback] = 0.6;
                 p[FX::dly_crossfeed] = 0.6;
             }},
            {"deep modulation",
             [](auto *p) {
                 p[FX::dly_feedback] = 0.7;
                 p[FX::dly_mod_depth] = 2;
                 p[FX::dly_mod_rate] = 3;
             }},
            {"narrow filters in the loop",
             [](auto *p) {
                 p[FX::dly_time_left] = -6;
                 p[FX::dly_time_right] = -6;
                 p[FX::dly_feedback] = 0.8;
                 p[FX::dly_highcut] = -40;
                 p[FX::dly_lowcut] = -50;
             }},
        });
    }

    SECTION("Reverb2")
    {
        using FX = sfx::reverb2::Reverb2<cfg>;
        checkRingout<FX>({
            {"defaults", [](auto *) {}},
            {"defaults", [](auto *) {}, Expect::finite, 96000},
            {"shortest decay largest room",
             [](auto *p) {
                 p[FX::rev2_decay_time] = -4;
                 p[FX::rev2_room_size] = 1;
             }},
            {"shortest decay smallest room no diffusion",
             [](auto *p) {
                 p[FX::rev2_decay_time] = -4;
                 p[FX::rev2_room_size] = -1;
                 p[FX::rev2_diffusion] = 0;
                 p[FX::rev2_buildup] = 0;
             }},
            {"undamped 1 s largest room",
             [](auto *p) {
                 p[FX::rev2_decay_time] = 0;
                 p[FX::rev2_room_size] = 1;
                 p[FX::rev2_hf_damping] = 0;
                 p[FX::rev2_lf_damping] = 0;
             }},
            {"undamped 4 s full modulation",
             [](auto *p) {
                 p[FX::rev2_decay_time] = 2;
                 p[FX::rev2_modulation] = 1;
                 p[FX::rev2_hf_damping] = 0;
                 p[FX::rev2_lf_damping] = 0;
             }},
            {"longest predelay",
             [](auto *p) {
                 p[FX::rev2_predelay] = 1;
                 p[FX::rev2_decay_time] = -2;
             }},
        });
    }

    SECTION("TreeMonster")
    {
        using FX = sfx::treemonster::TreeMonster<cfg>;
        checkRingout<FX>({
            {"defaults", [](auto *) {}},
            {"defaults", [](auto *) {}, Expect::finite, 44100},
            {"lowest threshold mostly ring mod",
             [](auto *p) {
                 p[FX::tm_threshold] = -96;
                 p[FX::tm_ring_mix] = 0.9;
             }},
            {"no ring mod", [](auto *p) { p[FX::tm_ring_mix] = 0; }},
        });
    }
}

namespace
{
// one effect at defaults plus setParams, with its storage kept alive alongside it
template <typename FX> struct Running
{
    cfg::GlobalStorage gs;
    cfg::EffectStorage es;
    std::unique_ptr<FX> fx;
    uint32_t seed{8675309};

    Running(double sampleRate, const std::function<void(float *)> &setParams) : gs(sampleRate)
    {
        fx = std::make_unique<FX>(&gs, &es, nullptr);
        for (int i = 0; i < FX::numParams; ++i)
            fx->paramStorage[i] = fx->paramAt(i).defaultVal;
        setParams(fx->paramStorage);
        fx->initialize();
    }

    void run(int blocks)
    {
        float L alignas(16)[cfg::blockSize], R alignas(16)[cfg::blockSize];
        for (int b = 0; b < blocks; ++b)
        {
            for (int s = 0; s < cfg::blockSize; ++s)
            {
                seed = seed * 1664525u + 1013904223u;
                L[s] = (float)(seed >> 8) / (float)(1 << 24) - 0.5f;
                R[s] = -L[s];
            }
            fx->processBlock(L, R);
        }
    }

    int estimate() const { return fx->getRingoutDecay(); }
    uint32_t recomputes() const { return fx->ringoutInputs.recomputes; }
};

// long enough for the Flanger's smoothed voice count to land
constexpr int settleBlocks{2000};

template <typename FX> int freshEstimate(double sampleRate, std::function<void(float *)> setParams)
{
    auto r = Running<FX>(sampleRate, setParams);
    r.run(settleBlocks);
    return r.estimate();
}

/*
 * Settled at a, nothing is recomputed however long it runs. Then b is applied between two
 * blocks, as a host or modulation would, and the very next block has the estimate a fresh
 * effect made at b has. Then b is swept a little every block, like modulation, and each
 * block recomputes once and has the estimate of a fresh effect at that value.
 */
template <typename FX>
void checkRecompute(
    int param, float a, float b, float sweepStep,
    const std::function<void(float *)> &setParams = [](auto *) {})
{
    for (auto sr : {44100.0, 48000.0, 96000.0})
    {
        INFO(FX::displayName << " param " << param << " at " << sr);
        auto at = [&](float v) {
            return [&setParams, param, v](float *p) {
                setParams(p);
                p[param] = v;
            };
        };

        auto r = Running<FX>(sr, at(a));
        r.run(settleBlocks);
        auto settled = r.recomputes();
        REQUIRE(settled >= 1);
        auto estA = r.estimate();
        REQUIRE(estA == freshEstimate<FX>(sr, at(a)));

        r.run(settleBlocks);
        REQUIRE(r.recomputes() == settled);
        REQUIRE(r.estimate() == estA);

        r.fx->paramStorage[param] = b;
        r.run(1);
        REQUIRE(r.recomputes() == settled + 1);
        auto estB = freshEstimate<FX>(sr, at(b));
        REQUIRE(estB != estA);
        REQUIRE(r.estimate() == estB);

        r.run(100);
        REQUIRE(r.recomputes() == settled + 1);

        for (int k = 1; k <= 8; ++k)
        {
            auto v = b + k * sweepStep;
            r.fx->paramStorage[param] = v;
            r.run(1);
            REQUIRE(r.recomputes() == settled + 1 + k);
            REQUIRE(r.estimate() == freshEstimate<FX>(sr, at(v)));
        }

        // a sample rate change is redone too, and lands where a fresh effect would
        auto before = r.recomputes();
        auto v = r.fx->paramStorage[param];
        r.gs.sampleRate = sr * 2;
        r.fx->onSampleRateChanged();
        r.run(1);
        REQUIRE(r.recomputes() > before);
        REQUIRE(r.estimate() == freshEstimate<FX>(sr * 2, at(v)));
    }
}
} // namespace

TEST_CASE("Tail estimates are only redone when what they depend on changes")
{
    SECTION("Flanger")
    {
        using FX = sfx::flanger::Flanger<cfg>;
        auto oneVoice = [](auto *p) { p[FX::fl_voices] = 1; };
        checkRecompute<FX>(FX::fl_feedback, 0.25f, 0.5f, 0.01f, oneVoice);
        checkRecompute<FX>(FX::fl_damping, 0.1f, 0.6f, 0.02f, [](auto *p) {
            p[FX::fl_voices] = 1;
            p[FX::fl_feedback] = 0.3f;
        });
        checkRecompute<FX>(FX::fl_depth, 0.5f, 1.f, 0.05f, oneVoice);
    }

    SECTION("Flanger base pitch glide")
    {
        // the estimate follows the glide, which is state and not a parameter, until it lands
        using FX = sfx::flanger::Flanger<cfg>;
        auto r = Running<FX>(48000, [](auto *p) {
            p[FX::fl_voices] = 1;
            p[FX::fl_feedback] = 0.5f;
        });
        r.run(settleBlocks);
        auto settled = r.recomputes();
        auto high = r.estimate();

        r.fx->paramStorage[FX::fl_voice_basepitch] = 0;
        r.run(settleBlocks);
        REQUIRE(r.recomputes() > settled + 1);
        REQUIRE(r.estimate() > high);
        REQUIRE(r.estimate() == freshEstimate<FX>(48000, [](auto *p) {
                    p[FX::fl_voices] = 1;
                    p[FX::fl_feedback] = 0.5f;
                    p[FX::fl_voice_basepitch] = 0;
                }));

        auto landed = r.recomputes();
        r.run(settleBlocks);
        REQUIRE(r.recomputes() == landed);
    }

    SECTION("Bonsai")
    {
        using FX = sfx::bonsai::Bonsai<cfg>;
        checkRecompute<FX>(FX::b_dull, 0.2f, 0.05f, 0.002f);
        // the gains only count once they add more than 24 dB
        checkRecompute<FX>(FX::b_gain_out, 0.f, 24.f, -0.5f, [](auto *p) {
            p[FX::b_dull] = 0.05f;
            p[FX::b_gain_in] = 24;
        });
        // across the line where the noise keys itself
        checkRecompute<FX>(FX::b_noise_sensitivity, 0.2f, 1.f, -0.01f);
    }

    SECTION("Delay")
    {
        using FX = sfx::delay::Delay<cfg>;
        checkRecompute<FX>(FX::dly_feedback, 0.5f, 0.8f, 0.005f);
        checkRecompute<FX>(FX::dly_time_left, -2.f, 0.f, 0.05f, [](auto *p) {
            p[FX::dly_time_right] = -6;
            p[FX::dly_feedback] = 0.6f;
        });
        checkRecompute<FX>(FX::dly_mod_depth, 0.f, 1.f, 0.1f,
                           [](auto *p) { p[FX::dly_feedback] = 0.6f; });
        checkRecompute<FX>(FX::dly_lowcut, -30.f, 0.f, 1.f, [](auto *p) {
            p[FX::dly_time_left] = -6;
            p[FX::dly_time_right] = -6;
            p[FX::dly_feedback] = 0.6f;
        });
    }

    SECTION("Reverb2")
    {
        using FX = sfx::reverb2::Reverb2<cfg>;
        checkRecompute<FX>(FX::rev2_decay_time, 0.75f, 3.f, 0.05f);
        checkRecompute<FX>(FX::rev2_room_size, 0.f, 0.8f, 0.02f);
        checkRecompute<FX>(FX::rev2_predelay, -4.f, 0.f, 0.1f);
        checkRecompute<FX>(FX::rev2_buildup, 0.5f, 1.f, -0.05f, [](auto *p) {
            p[FX::rev2_decay_time] = -4;
            p[FX::rev2_room_size] = 1;
        });
    }

    SECTION("Reverb2 has an estimate before its first block")
    {
        using FX = sfx::reverb2::Reverb2<cfg>;
        auto r = Running<FX>(48000, [](auto *) {});
        REQUIRE(r.recomputes() == 1);
        REQUIRE(r.estimate() == freshEstimate<FX>(48000, [](auto *) {}));
    }
}

namespace
{
template <typename FX>
void checkPinned(const std::string &name, const std::function<void(float *)> &setParams,
                 const std::vector<int> &expected)
{
    auto rates = std::vector<double>{44100.0, 48000.0, 96000.0};
    for (size_t i = 0; i < rates.size(); ++i)
    {
        auto est = freshEstimate<FX>(rates[i], setParams);
        INFO(FX::displayName << " " << name << " at " << rates[i]);
        REQUIRE(est == expected[i]);
    }
}
} // namespace

TEST_CASE("Tail estimates are what they were before they were cached")
{
    // at 44.1, 48 and 96 kHz, as the estimate came out when it was redone every block
    using FL = sfx::flanger::Flanger<cfg>;
    checkPinned<FL>("defaults", [](auto *) {}, {35, 38, 76});
    checkPinned<FL>("one voice feedback 0.5",
                    [](auto *p) {
                        p[FL::fl_voices] = 1;
                        p[FL::fl_feedback] = 0.5;
                    },
                    {1723, 1989, 5072});

    using BO = sfx::bonsai::Bonsai<cfg>;
    checkPinned<BO>("defaults", [](auto *) {}, {2102, 2288, 4575});
    checkPinned<BO>("slight dull with gain",
                    [](auto *p) {
                        p[BO::b_dull] = 0.05;
                        p[BO::b_gain_out] = 16;
                    },
                    {15781, 17177, 34353});

    using DL = sfx::delay::Delay<cfg>;
    checkPinned<DL>("defaults", [](auto *) {}, {2061, 2243, 4486});
    checkPinned<DL>("long with feedback 0.5",
                    [](auto *p) {
                        p[DL::dly_time_left] = 0;
                        p[DL::dly_time_right] = 1;
                        p[DL::dly_feedback] = 0.5;
                    },
                    {43120, 46933, 93865});

    using R2 = sfx::reverb2::Reverb2<cfg>;
    checkPinned<R2>("defaults", [](auto *) {}, {22544, 24538, 49075});
    checkPinned<R2>("16 s largest room longest predelay",
                    [](auto *p) {
                        p[R2::rev2_decay_time] = 4;
                        p[R2::rev2_room_size] = 1;
                        p[R2::rev2_predelay] = 1;
                    },
                    {166701, 181443, 362886});

    using TM = sfx::treemonster::TreeMonster<cfg>;
    checkPinned<TM>("defaults", [](auto *) {}, {4149, 4515, 9030});
}
