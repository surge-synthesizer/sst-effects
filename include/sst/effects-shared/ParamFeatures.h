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

#ifndef INCLUDE_SST_EFFECTS_SHARED_PARAMFEATURES_H
#define INCLUDE_SST_EFFECTS_SHARED_PARAMFEATURES_H

#include <cstdint>
#include "sst/basic-blocks/params/ParamMetadata.h"

/*
 * Effect-level meaning carried on ParamMetaData::features.
 *
 * basic-blocks owns the low 32 bits of ParamMetaData::features and leaves the high 32
 * (USER_FEATURE_0 and up) to whoever builds the metadata. sst-effects claims the lower 16
 * of those so a host can ask what a param *is* without knowing which effect it came from.
 *
 *     bits 32-37  role: a 6 bit id, so 64 roles, with 0 meaning no role
 *     bits 38-47  behaviour flags, one bit each
 *     bits 48-63  unused by sst-effects; free for a host to add to metadata it gets from us
 *
 * Roles
 *
 * A role says what a param means: this is the output level, this is the main frequency.
 * A param has at most one role. The point is that a host swapping one effect for another
 * can match old and new params by meaning, not by index, so a modulation routed to the
 * level of one effect lands on the level of the next (shortcircuit-xt issue 1826), and
 * no effect is ever held to keeping a param at a particular index.
 *
 * Tag a param only when the role is the obvious reading a user would give it. A dry or
 * wet level is not LEVEL; a drive that happens to be in dB is DRIVE. An effect should
 * have at most one param per role, which is what FREQUENCY_SECONDARY is for. Roles say
 * nothing about units: one effect's LEVEL may be in dB and another's linear. A param
 * whose metadata swaps with keytrack (Cutoff and Cutoff Offset) keeps one role in both.
 *
 * Inside sst-effects, `pf` aliases this namespace in sst::effects and sst::voice_effects.
 *
 * Flags
 *
 * A flag marks behaviour a host may want to treat specially. STEREO_SWITCH marks the int
 * a voice effect uses to choose its mono or stereo path; a host running the effect where
 * stereo is always wanted can force that int on and hide it.
 *
 * Usage
 *
 * Both go through the existing withFeature chain, and are read with the functions below:
 *
 *     pmd().asCubicDecibelAttenuation().withName("Level").withFeature(role(Role::LEVEL))
 *     pmd().asStereoSwitch().withFeature(stereoSwitch)
 *
 *     if (roleOf(md) == Role::LEVEL) ...
 *     if (isStereoSwitch(md)) ...
 *
 * withFeature ORs bits in, so set a role once per param; two calls merge into a third role.
 *
 * Stability
 *
 * Like the rest of ParamMetaData::features these are stable within a session, not at rest.
 * Never stream a role or flag value; ask the metadata again after loading. New roles and
 * flags still go at the end of their lists so a value never silently changes meaning.
 */
namespace sst::effects_shared::param_features
{
using pmd_t = sst::basic_blocks::params::ParamMetaData;

static constexpr int roleShift{32};
static constexpr int roleBits{6};
static constexpr uint64_t roleMask{((1ULL << roleBits) - 1) << roleShift};

static constexpr int flagShift{roleShift + roleBits};
static constexpr int flagBits{10};
static constexpr uint64_t flagMask{((1ULL << flagBits) - 1) << flagShift};

static constexpr uint64_t ownedMask{roleMask | flagMask};

static_assert((1ULL << roleShift) == (uint64_t)pmd_t::Features::USER_FEATURE_0,
              "roles must start at the first user feature bit");

enum struct Role : uint8_t
{
    NONE = 0,

    LEVEL,  // output or generator level
    COLOUR, // spectral tilt or colour of a source

    FREQUENCY,           // main frequency of a filter, resonator or modulator
    FREQUENCY_SECONDARY, // the second of a stereo or dual frequency pair
    RESONANCE,
    FEEDBACK,

    RATE,  // modulation rate
    DEPTH, // modulation depth

    DRIVE,
    PAN,
    PITCH, // pitch of an oscillator or pitch shifter

    MIX,
    WIDTH, // stereo width or spread

    NUM_ROLES
};
static_assert((int)Role::NUM_ROLES <= (1 << roleBits), "roles have outgrown their bits");

inline constexpr uint64_t role(Role r) { return ((uint64_t)r << roleShift) & roleMask; }

inline Role roleOf(const pmd_t &md) { return (Role)((md.features & roleMask) >> roleShift); }

static constexpr uint64_t stereoSwitch{1ULL << (flagShift + 0)};

inline bool isStereoSwitch(const pmd_t &md) { return (md.features & stereoSwitch) != 0; }

} // namespace sst::effects_shared::param_features

#endif // INCLUDE_SST_EFFECTS_SHARED_PARAMFEATURES_H
