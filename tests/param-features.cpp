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

#include "catch2.hpp"
#include "sst/effects-shared/ParamFeatures.h"

namespace pf = sst::effects_shared::param_features;
using pmd = sst::basic_blocks::params::ParamMetaData;

TEST_CASE("Param Features Bit Layout")
{
    REQUIRE((pf::ownedMask & 0xFFFFFFFFULL) == 0);
    REQUIRE((pf::ownedMask >> 48) == 0);
    REQUIRE((pf::roleMask & pf::flagMask) == 0);
    REQUIRE((pf::roleMask & pf::stereoSwitch) == 0);
    REQUIRE((pf::flagMask & pf::stereoSwitch) == pf::stereoSwitch);
}

TEST_CASE("Param Features Defaults")
{
    auto md = pmd().asPercent().withName("Plain");
    REQUIRE(pf::roleOf(md) == pf::Role::NONE);
    REQUIRE(!pf::isStereoSwitch(md));

    // basic-blocks' stereo switch alone carries no effect-level flag
    REQUIRE(!pf::isStereoSwitch(pmd().asStereoSwitch()));
}

TEST_CASE("Param Features Every Role Round Trips")
{
    for (int r = 0; r < (int)pf::Role::NUM_ROLES; ++r)
    {
        INFO("Role " << r);
        auto md = pmd().asPercent().withSupportsMultiplicativeModulation().withFeature(
            pf::role((pf::Role)r));
        REQUIRE(pf::roleOf(md) == (pf::Role)r);
        REQUIRE(!pf::isStereoSwitch(md));
        REQUIRE(md.hasSupportsMultiplicativeModulation());
    }
}

TEST_CASE("Param Features Role And Flag Together")
{
    auto md =
        pmd().asStereoSwitch().withFeature(pf::stereoSwitch).withFeature(pf::role(pf::Role::PAN));
    REQUIRE(pf::isStereoSwitch(md));
    REQUIRE(pf::roleOf(md) == pf::Role::PAN);
}

TEST_CASE("Param Features Leave Host Bits Alone")
{
    static constexpr uint64_t hostBit{1ULL << 48};
    auto md = pmd().asPercent().withFeature(hostBit).withFeature(pf::role(pf::Role::LEVEL));
    REQUIRE(pf::roleOf(md) == pf::Role::LEVEL);
    REQUIRE(md.hasFeature(hostBit));
    REQUIRE(!pf::isStereoSwitch(md));
}
