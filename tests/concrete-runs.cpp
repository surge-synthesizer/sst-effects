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

#include <memory>

#include "catch2.hpp"
#include "sst/basic-blocks/simd/setup.h"

#include "sst/effects/ConcreteConfig.h"

#include "sst/effects/Delay.h"
#include "sst/effects/Flanger.h"
#include "sst/effects/Reverb1.h"
#include "sst/effects/Bonsai.h"
#include "sst/effects/Phaser.h"
#include "sst/effects/Reverb2.h"
#include "sst/effects/TreeMonster.h"
#include "sst/effects/Nimbus.h"
#include "sst/effects/NimbusImpl.h"
#include "sst/effects/RotarySpeaker.h"

namespace sfx = sst::effects;

template <typename T> struct Tester
{
    static_assert(sst::effects::core::ValidEffect<T>);

    static void TestFX()
    {
        using FX = T;

        INFO("Starting test with concrete implementation " << T::streamingName);

        auto gs = sst::effects::core::ConcreteConfig::GlobalStorage(48000);
        auto es = sfx::core::ConcreteConfig::EffectStorage();

        auto fx = std::make_unique<FX>(&gs, &es, nullptr);

        // By using the concrete configuration you get a collection of params you can address
        for (int i = 0; i < FX::numParams; ++i)
            fx->paramStorage[i] = fx->paramAt(i).defaultVal;

        fx->initialize();

        float L alignas(16)[sfx::core::ConcreteConfig::blockSize],
            R alignas(16)[sfx::core::ConcreteConfig::blockSize];

        float phase = 0.f;
        float dphase = 1.0 / 317.4;
        for (int blocks = 0; blocks < 1000; ++blocks)
        {
            for (int s = 0; s < sfx::core::ConcreteConfig::blockSize; ++s)
            {
                L[s] = 0.6 * (phase * 2 - 1);
                R[s] = 0.57 * (phase > 0.7 ? 1 : -1);
                phase += dphase;
                if (phase > 1)
                    phase -= 1;
            }

            fx->processBlock(L, R);

            for (int s = 0; s < sfx::core::ConcreteConfig::blockSize; ++s)
            {
                REQUIRE(fabs(L[s]) < 2.0);
                REQUIRE(fabs(R[s]) < 2.0);
            }
        }
    };
};

TEST_CASE("Can Run Types with Concrete Config")
{
    SECTION("Flanger") { Tester<sfx::flanger::Flanger<sfx::core::ConcreteConfig>>::TestFX(); }
    SECTION("Reverb1") { Tester<sfx::reverb1::Reverb1<sfx::core::ConcreteConfig>>::TestFX(); }
    SECTION("Reverb2") { Tester<sfx::reverb2::Reverb2<sfx::core::ConcreteConfig>>::TestFX(); }
    SECTION("Delay") { Tester<sfx::delay::Delay<sfx::core::ConcreteConfig>>::TestFX(); }
    SECTION("Bonsai") { Tester<sfx::bonsai::Bonsai<sfx::core::ConcreteConfig>>::TestFX(); }
    SECTION("Phaser") { Tester<sfx::phaser::Phaser<sfx::core::ConcreteConfig>>::TestFX(); }
    SECTION("TreeMonster")
    {
        Tester<sst::effects::treemonster::TreeMonster<sfx::core::ConcreteConfig>>::TestFX();
    }
    SECTION("Nimbus") { Tester<sst::effects::nimbus::Nimbus<sfx::core::ConcreteConfig>>::TestFX(); }
    SECTION("RotarySpeaker")
    {
        Tester<sst::effects::rotaryspeaker::RotarySpeaker<sfx::core::ConcreteConfig>>::TestFX();
    }
}
TEST_CASE("Delay with a longer line, and its wet signal")
{
    using cfg = sfx::core::ConcreteConfig;

    SECTION("A 2^20 line runs") { Tester<sfx::delay::Delay<cfg, 20>>::TestFX(); }

    SECTION("The wet signal is the fully wet output, and is there at any mix")
    {
        using FX = sfx::delay::Delay<cfg>;
        auto run = [](float mix, std::vector<float> &out, std::vector<float> &wet) {
            auto gs = cfg::GlobalStorage(48000);
            auto es = cfg::EffectStorage();
            auto fx = std::make_unique<FX>(&gs, &es, nullptr);
            for (int i = 0; i < FX::numParams; ++i)
                fx->paramStorage[i] = fx->paramAt(i).defaultVal;
            fx->paramStorage[FX::dly_mix] = mix;
            fx->initialize();

            float L alignas(16)[cfg::blockSize], R alignas(16)[cfg::blockSize];
            for (int b = 0; b < 2000; ++b)
            {
                for (int s = 0; s < cfg::blockSize; ++s)
                    L[s] = R[s] = 0.5f * std::sin(0.01f * (b * cfg::blockSize + s));
                fx->processBlock(L, R);
                out.insert(out.end(), L, L + cfg::blockSize);
                wet.insert(wet.end(), fx->wetL, fx->wetL + cfg::blockSize);
            }
        };
        std::vector<float> dryOut, dryWet, fullOut, fullWet;
        run(0.f, dryOut, dryWet);
        run(1.f, fullOut, fullWet);

        float level{0};
        for (auto i = dryOut.size() / 2; i < dryOut.size(); ++i)
        {
            REQUIRE(fullOut[i] == Approx(fullWet[i]).margin(1e-6));
            REQUIRE(dryWet[i] == Approx(fullWet[i]).margin(1e-6));
            level = std::max(level, std::fabs(dryWet[i]));
        }
        REQUIRE(level > 0.1f);
    }
}
