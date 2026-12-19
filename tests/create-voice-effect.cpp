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

#include <set>
#include <cmath>
#include <limits>
#include <tuple>
#include <vector>
#include "catch2.hpp"
#include "sst/basic-blocks/dsp/RNG.h"

// delay
#include "sst/voice-effects/delay/Microgate.h"
#include "sst/voice-effects/delay/ShortDelay.h"
#include "sst/voice-effects/delay/Widener.h"

// distortion
#include "sst/voice-effects/distortion/Slewer.h"
#include "sst/voice-effects/distortion/TreeMonster.h"
#include "sst/voice-effects/distortion/BitCrusher.h"

// dynamics
#include "sst/voice-effects/dynamics/Compressor.h"
#include "sst/voice-effects/dynamics/AutoWah.h"

// eq
#include "sst/voice-effects/eq/EqGraphic6Band.h"
#include "sst/voice-effects/eq/EqNBandParametric.h"
#include "sst/voice-effects/eq/MorphEQ.h"
#include "sst/voice-effects/eq/TiltEQ.h"

// filter
#include "sst/voice-effects/filter/FiltersPlusPlus.h"
#include "sst/voice-effects/filter/StaticPhaser.h"
#include "sst/voice-effects/filter/UtilityFilters.h"

// generator
#include "sst/voice-effects/generator/3opPhaseMod.h"
#include "sst/voice-effects/generator/EllipticBlepWaveforms.h"
#include "sst/voice-effects/generator/FourVoiceResonator.h"
#include "sst/voice-effects/generator/GenCorrelatedNoise.h"
#include "sst/voice-effects/generator/SinePlus.h"
#include "sst/voice-effects/generator/StringResonator.h"
#include "sst/voice-effects/generator/TiltNoise.h"

// lifted_bus_effects
#include "sst/voice-effects/lifted_bus_effects/LiftedDelay.h"
#include "sst/voice-effects/lifted_bus_effects/LiftedReverb1.h"
#include "sst/voice-effects/lifted_bus_effects/LiftedReverb2.h"

// modulation
#include "sst/voice-effects/modulation/Chorus.h"
#include "sst/voice-effects/modulation/Flanger.h"
#include "sst/voice-effects/modulation/FMFilter.h"
#include "sst/voice-effects/modulation/FreqShiftMod.h"
#include "sst/voice-effects/modulation/NoiseAM.h"
#include "sst/voice-effects/modulation/PhaseMod.h"
#include "sst/voice-effects/modulation/Phaser.h"
#include "sst/voice-effects/modulation/RingMod.h"
#include "sst/voice-effects/modulation/ShepardPhaser.h"
#include "sst/voice-effects/modulation/Tremolo.h"

// utilities
#include "sst/voice-effects/utilities/StereoTool.h"
#include "sst/voice-effects/utilities/VolumeAndPan.h"
#include "sst/voice-effects/utilities/GainMatrix.h"

// waveshaper
#include "sst/voice-effects/waveshaper/WaveShaper.h"

struct VTestConfig
{
    struct BaseClass
    {
        std::array<float, 256> fb{};
        std::array<int, 256> ib{};
        double samplerate{48000.0}; // SimpleLFO reads this
    };
    static constexpr int blockSize{16};
    static void setFloatParam(BaseClass *b, int i, float f) { b->fb[i] = f; }
    static float getFloatParam(const BaseClass *b, int i) { return b->fb[i]; }

    static void setIntParam(BaseClass *b, int i, int v) { b->ib[i] = v; }
    static int getIntParam(const BaseClass *b, int i) { return b->ib[i]; }

    static float dbToLinear(const BaseClass *, float f) { return std::pow(10.f, f / 20.f); }
    static float equalNoteToPitch(const BaseClass *, float f) { return pow(2.f, f / 12.f); }
    static float getSampleRate(const BaseClass *) { return 48000.f; }
    static float getSampleRateInv(const BaseClass *) { return 1.0 / 48000.f; }

    static void preReservePool(BaseClass *, size_t) {}
    static void preReserveSingleInstancePool(BaseClass *, size_t) {}
    static uint8_t *checkoutBlock(BaseClass *, size_t s) { return (uint8_t *)malloc(s); }
    static void returnBlock(BaseClass *, uint8_t *p, size_t) { free(p); }
};
namespace sve = sst::voice_effects;

// where the defaults leave pitch inaudible, set params that let it be heard
template <typename T> void engagePitch(T &) {}
template <typename C> void engagePitch(sve::dynamics::Compressor<C> &fx)
{
    using fx_t = sve::dynamics::Compressor<C>;
    fx.setFloatParam(fx_t::fpThreshold, -24.f);
    fx.setFloatParam(fx_t::fpSCTiltAmt, 12.f);
}
template <typename C> void engagePitch(sve::eq::TiltEQ<C> &fx)
{
    fx.setFloatParam(sve::eq::TiltEQ<C>::fpTilt, 12.f);
}
template <typename C> void engagePitch(sve::generator::ThreeOpPhaseMod<C> &fx)
{
    fx.setFloatParam(sve::generator::ThreeOpPhaseMod<C>::fpLevel2, 1.f);
}
template <typename C> void engagePitch(sve::modulation::FMFilter<C> &fx)
{
    fx.setFloatParam(sve::modulation::FMFilter<C>::fpDepth, 0.5f);
}
template <typename C> void engagePitch(sve::modulation::Tremolo<C> &fx)
{
    fx.setIntParam(sve::modulation::Tremolo<C>::ipHarmonic, 1);
}

// fm modulator follows pitch with keytrack off; under review in shortcircuit-xt#2803
template <typename T> constexpr bool pitchSilentWithoutKeytrack{true};
template <typename C>
constexpr bool pitchSilentWithoutKeytrack<sve::modulation::FMFilter<C>>{false};

template <typename T> struct VTester
{
    using pitch_t = sst::voice_effects::core::Pitch<T>;
    static constexpr int bs{VTestConfig::blockSize};

    // declaring float would let an effect read pitch without keytrack
    static void checkPitchSignatures()
    {
        static_assert(std::is_same_v<decltype(&T::processStereo),
                                     void (T::*)(const float *const, const float *const, float *,
                                                 float *, pitch_t)>);
        if constexpr (requires { &T::processMonoToMono; })
            static_assert(std::is_same_v<decltype(&T::processMonoToMono),
                                         void (T::*)(const float *const, float *, pitch_t)>);
        if constexpr (requires { &T::processMonoToStereo; })
            static_assert(
                std::is_same_v<decltype(&T::processMonoToStereo),
                               void (T::*)(const float *const, float *, float *, pitch_t)>);
        if constexpr (requires { &T::initVoiceEffectPitch; })
            static_assert(std::is_same_v<decltype(&T::initVoiceEffectPitch), void (T::*)(pitch_t)>);
    }

    enum Variant
    {
        STEREO,
        MONO_TO_MONO,
        MONO_TO_STEREO
    };

    // args by value so each run gets the same rng state
    template <typename Tup>
    static std::vector<float> render(Tup args, Variant v, bool keytrack, float pitch)
    {
        auto fx = std::apply([](auto &...a) { return std::make_unique<T>(a...); }, args);
        if constexpr (sst::voice_effects::core::Keytrackable<T>)
            fx->enableKeytrack(keytrack);
        fx->initVoiceEffectParams();
        engagePitch(*fx);
        if constexpr (requires { fx->initVoiceEffect(); })
            fx->initVoiceEffect();
        if constexpr (requires { &T::initVoiceEffectPitch; })
            fx->initVoiceEffectPitch(pitch);

        float inL alignas(16)[bs], inR alignas(16)[bs], outL alignas(16)[bs], outR alignas(16)[bs];
        std::vector<float> res;
        float phase{0.f};
        for (int b = 0; b < 200; ++b)
        {
            for (int s = 0; s < bs; ++s)
            {
                inL[s] = 0.6f * (phase * 2 - 1);
                inR[s] = 0.57f * (phase > 0.7f ? 1 : -1);
                phase += 1.f / 317.4f;
                if (phase > 1)
                    phase -= 1;
            }
            std::fill(outL, outL + bs, 0.f);
            std::fill(outR, outR + bs, 0.f);
            switch (v)
            {
            case STEREO:
                fx->processStereo(inL, inR, outL, outR, pitch);
                break;
            case MONO_TO_MONO:
                if constexpr (requires { &T::processMonoToMono; })
                    fx->processMonoToMono(inL, outL, pitch);
                break;
            case MONO_TO_STEREO:
                if constexpr (requires { &T::processMonoToStereo; })
                    fx->processMonoToStereo(inL, outL, outR, pitch);
                break;
            }
            res.insert(res.end(), outL, outL + bs);
            res.insert(res.end(), outR, outR + bs);
        }
        return res;
    }

    // not bitwise: x86 -march=native vectorizes by buffer alignment, which moves the last ulp
    static constexpr float pitchTolerance{1e-4f};
    static float maxDiff(const std::vector<float> &a, const std::vector<float> &b)
    {
        if (a.size() != b.size())
            return std::numeric_limits<float>::infinity();
        float res{0.f};
        for (size_t i = 0; i < a.size(); ++i)
        {
            auto d = std::fabs(a[i] - b[i]);
            if (!(d <= res))
                res = std::isnan(d) ? std::numeric_limits<float>::infinity() : d;
        }
        return res;
    }

    template <typename Tup> static void checkPitchFollowsKeytrack(const Tup &args)
    {
        constexpr bool kt = sst::voice_effects::core::Keytrackable<T>;
        std::vector<Variant> variants{STEREO};
        if constexpr (requires { &T::processMonoToMono; })
            variants.push_back(MONO_TO_MONO);
        if constexpr (requires { &T::processMonoToStereo; })
            variants.push_back(MONO_TO_STEREO);

        // both directions, since a default can sit at either end of its range
        bool anyDiffers{false};
        for (auto v : variants)
        {
            INFO("Variant " << (int)v);
            if constexpr (pitchSilentWithoutKeytrack<T>)
            {
                auto mid = render(args, v, false, 0.f);
                CHECK(maxDiff(mid, render(args, v, false, 24.f)) < pitchTolerance);
                CHECK(maxDiff(mid, render(args, v, false, -24.f)) < pitchTolerance);
            }

            if constexpr (kt)
            {
                auto kmid = render(args, v, true, 0.f);
                anyDiffers = anyDiffers ||
                             maxDiff(kmid, render(args, v, true, 24.f)) > pitchTolerance ||
                             maxDiff(kmid, render(args, v, true, -24.f)) > pitchTolerance;
            }
        }
        if constexpr (kt)
            CHECK(anyDiffers);
    }

    template <class... Args> static void TestVFX(Args &&...a)
    {
        INFO("Starting test with instantiation : " << T::displayName);
        checkPitchSignatures();
        auto args = std::tuple<std::decay_t<Args>...>(a...);
        checkPitchFollowsKeytrack(args);

        auto fx = std::make_unique<T>(std::forward<Args>(a)...);
        REQUIRE(fx);
        fx->initVoiceEffectParams();

        namespace pf = sst::effects_shared::param_features;
        std::set<pf::Role> roles;
        auto checkRole = [&roles](const auto &md) {
            auto r = pf::roleOf(md);
            if (r == pf::Role::NONE)
                return;
            INFO("Role " << (int)r << " repeated on '" << md.name << "'");
            REQUIRE(roles.insert(r).second);
        };

        for (int i = 0; i < T::numFloatParams; ++i)
            checkRole(fx->paramAt(i));

        // a stereo switch a host can't find gets shown and runs mono
        if constexpr (T::numIntParams > 0)
        {
            for (int i = 0; i < T::numIntParams; ++i)
            {
                auto md = fx->intParamAt(i);
                INFO("Int param " << i << " '" << md.name << "'");
                REQUIRE(pf::isStereoSwitch(md) == (md.name == "Stereo"));
                checkRole(md);
            }
        }
    };
};

TEST_CASE("Can Create Voice FX")
{
    // delay
    SECTION("MicroGate")
    {
        sst::basic_blocks::tables::SurgeSincTableProvider s;
        VTester<sst::voice_effects::delay::MicroGate<VTestConfig>>::TestVFX(s);
    }
    SECTION("ShortDelay")
    {
        sst::basic_blocks::tables::SurgeSincTableProvider s;
        VTester<sst::voice_effects::delay::ShortDelay<VTestConfig>>::TestVFX(s);
    }
    SECTION("Widener")
    {
        sst::basic_blocks::tables::SurgeSincTableProvider s;
        VTester<sst::voice_effects::delay::Widener<VTestConfig>>::TestVFX(s);
    }

    // distortion
    SECTION("Slewer") { VTester<sst::voice_effects::distortion::Slewer<VTestConfig>>::TestVFX(); }
    SECTION("BitCrusher")
    {
        VTester<sst::voice_effects::distortion::BitCrusher<VTestConfig>>::TestVFX();
    }
    SECTION("TreeMonster")
    {
        VTester<sst::voice_effects::distortion::TreeMonster<VTestConfig>>::TestVFX();
    }

    // dynamics
    SECTION("Compressor")
    {
        VTester<sst::voice_effects::dynamics::Compressor<VTestConfig>>::TestVFX();
    }
    SECTION("AutoWah") { VTester<sst::voice_effects::dynamics::AutoWah<VTestConfig>>::TestVFX(); }

    // eq
    SECTION("GraphicEQ")
    {
        VTester<sst::voice_effects::eq::EqGraphic6Band<VTestConfig>>::TestVFX();
    }
    SECTION("ParmEQ")
    {
        VTester<sst::voice_effects::eq::EqNBandParametric<VTestConfig, 1>>::TestVFX();
        VTester<sst::voice_effects::eq::EqNBandParametric<VTestConfig, 2>>::TestVFX();
        VTester<sst::voice_effects::eq::EqNBandParametric<VTestConfig, 3>>::TestVFX();
    }
    SECTION("MorphEQ") { VTester<sst::voice_effects::eq::MorphEQ<VTestConfig>>::TestVFX(); }
    SECTION("TiltEQ") { VTester<sst::voice_effects::eq::TiltEQ<VTestConfig>>::TestVFX(); }

    // filter
    SECTION("FiltersPlusPlus")
    {
        using fmd = sst::filtersplusplus::FilterModel;
        VTester<
            sst::voice_effects::filter::FiltersPlusPlus<VTestConfig, fmd::CytomicSVF>>::TestVFX();
        VTester<sst::voice_effects::filter::FiltersPlusPlus<VTestConfig,
                                                            fmd::CytomicCascade>>::TestVFX();
        VTester<sst::voice_effects::filter::FiltersPlusPlus<VTestConfig,
                                                            fmd::VemberClassic>>::TestVFX();
        VTester<
            sst::voice_effects::filter::FiltersPlusPlus<VTestConfig, fmd::DiodeLadder>>::TestVFX();
        VTester<sst::voice_effects::filter::FiltersPlusPlus<VTestConfig, fmd::TriPole>>::TestVFX();
        VTester<
            sst::voice_effects::filter::FiltersPlusPlus<VTestConfig, fmd::OBXD_4Pole>>::TestVFX();
        VTester<
            sst::voice_effects::filter::FiltersPlusPlus<VTestConfig, fmd::OBXD_Xpander>>::TestVFX();
        VTester<
            sst::voice_effects::filter::FiltersPlusPlus<VTestConfig, fmd::CutoffWarp>>::TestVFX();
        VTester<sst::voice_effects::filter::FiltersPlusPlus<VTestConfig,
                                                            fmd::ResonanceWarp>>::TestVFX();
        VTester<sst::voice_effects::filter::FiltersPlusPlus<VTestConfig,
                                                            fmd::SampleAndHold>>::TestVFX();
        VTester<sst::voice_effects::filter::FiltersPlusPlus<VTestConfig, fmd::K35>>::TestVFX();
        VTester<sst::voice_effects::filter::FiltersPlusPlus<VTestConfig, fmd::Comb>>::TestVFX();
        VTester<sst::voice_effects::filter::FiltersPlusPlus<VTestConfig,
                                                            fmd::VintageLadder>>::TestVFX();
    }
    SECTION("Static Phaser")
    {
        VTester<sst::voice_effects::filter::StaticPhaser<VTestConfig>>::TestVFX();
    }
    SECTION("Utility Filters")
    {
        VTester<sst::voice_effects::filter::UtilityFilters<VTestConfig>>::TestVFX();
    }

    // generator
    SECTION("3-op PM")
    {
        sst::basic_blocks::tables::TwoToTheXProvider t;
        t.init();
        sst::basic_blocks::tables::SixSinesWaveProvider s(false);
        s.setSampleRate(VTestConfig::getSampleRate(nullptr));
        VTester<sst::voice_effects::generator::ThreeOpPhaseMod<VTestConfig>>::TestVFX(t, s);
    }
    SECTION("Elliptic Blep Waveforms")
    {
        sst::basic_blocks::dsp::RNG rng;
        VTester<sst::voice_effects::generator::EllipticBlepWaveforms<VTestConfig>>::TestVFX(rng);
    }
    SECTION("FourVoiceRes")
    {
        sst::basic_blocks::tables::SimpleSineProvider s;
        sst::basic_blocks::dsp::RNG rng;
        VTester<sst::voice_effects::generator::FourVoiceResonator<VTestConfig>>::TestVFX(s, rng);
    }
    SECTION("GenCorrelatedNoise")
    {
        sst::basic_blocks::dsp::RNG rng;
        VTester<sst::voice_effects::generator::GenCorrelatedNoise<VTestConfig>>::TestVFX(rng);
    }
    SECTION("Sine Plus")
    {
        VTester<sst::voice_effects::generator::SinePlus<VTestConfig>>::TestVFX();
    }
    SECTION("StringResonator")
    {
        sst::basic_blocks::tables::SurgeSincTableProvider s;
        VTester<sst::voice_effects::generator::StringResonator<VTestConfig>>::TestVFX(s);
    }
    SECTION("Tilt Noise")
    {
        sst::basic_blocks::dsp::RNG rng;
        VTester<sst::voice_effects::generator::TiltNoise<VTestConfig>>::TestVFX(rng);
    }

    // lifted_bus_effects
    SECTION("Lifted Reverb 1")
    {
        VTester<sst::voice_effects::liftbus::LiftedReverb1<VTestConfig>>::TestVFX();
    }
    SECTION("Lifted Reverb 2")
    {
        VTester<sst::voice_effects::liftbus::LiftedReverb2<VTestConfig>>::TestVFX();
    }
    SECTION("Lifted Delay")
    {
        VTester<sst::voice_effects::liftbus::LiftedDelay<VTestConfig>>::TestVFX();
    }

    // modulation
    SECTION("Chorus")
    {
        sst::basic_blocks::tables::SurgeSincTableProvider s;
        sst::basic_blocks::dsp::RNG rng;
        VTester<sst::voice_effects::modulation::Chorus<VTestConfig>>::TestVFX(s, rng);
    }
    SECTION("Voice Flanger")
    {
        sst::basic_blocks::tables::SimpleSineProvider s;
        sst::basic_blocks::dsp::RNG rng;
        VTester<sst::voice_effects::modulation::VoiceFlanger<VTestConfig>>::TestVFX(s, rng);
    }
    SECTION("FM Filter")
    {
        VTester<sst::voice_effects::modulation::FMFilter<VTestConfig>>::TestVFX();
    }
    SECTION("FreqShiftMod")
    {
        VTester<sst::voice_effects::modulation::FreqShiftMod<VTestConfig>>::TestVFX();
    }
    SECTION("Noise AM")
    {
        sst::basic_blocks::dsp::RNG rng;
        VTester<sst::voice_effects::modulation::NoiseAM<VTestConfig>>::TestVFX(rng);
    }
    SECTION("Phase Mod")
    {
        VTester<sst::voice_effects::modulation::PhaseMod<VTestConfig>>::TestVFX();
    }
    SECTION("Phaser")
    {
        sst::basic_blocks::dsp::RNG rng;
        VTester<sst::voice_effects::modulation::Phaser<VTestConfig>>::TestVFX(rng);
    }
    SECTION("RingMod") { VTester<sst::voice_effects::modulation::RingMod<VTestConfig>>::TestVFX(); }
    SECTION("Shepard Phaser")
    {
        sst::basic_blocks::dsp::RNG rng;
        VTester<sst::voice_effects::modulation::ShepardPhaser<VTestConfig>>::TestVFX(rng);
    }
    SECTION("Tremolo")
    {
        sst::basic_blocks::dsp::RNG rng;
        VTester<sst::voice_effects::modulation::Tremolo<VTestConfig>>::TestVFX(rng);
    }

    // utilities
    SECTION("VolumeAndPan")
    {
        VTester<sst::voice_effects::utilities::VolumeAndPan<VTestConfig>>::TestVFX();
    }
    SECTION("StereoTool")
    {
        VTester<sst::voice_effects::utilities::StereoTool<VTestConfig>>::TestVFX();
    }
    SECTION("GainMatrix")
    {
        VTester<sst::voice_effects::utilities::GainMatrix<VTestConfig>>::TestVFX();
    }

    // waveshaper
    SECTION("WaveShaper")
    {
        VTester<sst::voice_effects::waveshaper::WaveShaper<VTestConfig>>::TestVFX();
    }
}
