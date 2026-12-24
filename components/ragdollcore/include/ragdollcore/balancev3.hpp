#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_BALANCEV3_H
#define OPENMW_COMPONENTS_RAGDOLLCORE_BALANCEV3_H

// Balance V3 (26 Nov 2026, build\overnight\bookmarks-1302\root-causes.md part 2):
// the stage of the one balance controller, OPENMW_RAGDOLL_BALANCE_V3. Each stage
// includes the ones before it; 0 = today's controller, untouched.
//   1 shadow: estimate and step choice logged only (RAGDOLL_BAL3), trace lines
//   2 one owner per arm per step; shield box from the rig build; knockdown step
//   3 reaction steps   4 capsule follows the body   5 push from the impulse
//   6 stance and footwork   7 the player
// Stages above the highest one built behave as the highest one built.

#include <ragdollcore/tuning.hpp>

#include <algorithm>
#include <cstdlib>

namespace RagdollCore
{
    // The highest stage with code in it (a stage being built counts: the
    // bench sets it by number; the launcher sets the highest stage that
    // passed its harm lines).
    inline constexpr int sBalanceV3Built = 7;

    // Stages built but stopped on their harm lines: read as off even when a
    // higher stage is set (bit n = stage n).
    //   5 push (27 Nov night): plank 14 vs 10 and late 14 vs 9 against stage 2
    //     after two fix rounds (the uncapped push on head and weapon-arm blows
    //     tips the body as one piece): build\overnight\balance-v3\STAGE5.md.
    //   6 stance and footwork (27 Nov night): the fight passes (bladed stance,
    //     legs-lead flips 1 vs 32-36), but on the reaction bench heavy chest and
    //     abdomen blows fall without a knockdown roll (6 cell-runs vs 1 at
    //     stage 4) after two fix rounds: build\overnight\balance-v3\STAGE6.md.
    // OPENMW_RAGDOLL_BALANCE_V3_TRY = "6" turns a stopped stage back on (to
    // judge it by eye or bench it again).
    // Stage 5 (ImpulsePush) enabled with calibrated VIS=1.0 knee & torso/pelvis
    // transfer split; Stage 6 runs via OPENMW_RAGDOLL_FULL_PHYSICAL.
    inline constexpr unsigned sBalanceV3Stopped = (1u << 6);

    // Parses "3,4" into bit n = stage n (1-31).
    inline unsigned balanceV3StageMask(const char* text)
    {
        unsigned mask = 0u;
        for (const char* p = text; p && *p;)
        {
            char* end = nullptr;
            const long value = std::strtol(p, &end, 10);
            if (end == p)
            {
                ++p;
                continue;
            }
            if (value >= 1 && value <= 31)
                mask |= 1u << value;
            p = end;
        }
        return mask;
    }

    inline int balanceV3Stage()
    {
        static const auto stage_tuned = tuned<int>([] {
            const char* text = tuningText("OPENMW_RAGDOLL_BALANCE_V3");
            const int value = text ? std::atoi(text) : 0;
            return std::clamp(value, 0, sBalanceV3Built);
        });
        return stage_tuned.get();
    }

    // OPENMW_RAGDOLL_BALANCE_V3_SKIP = "3,4": these stages read as off even
    // when a higher stage is set (to bench one stage on its own, e.g. the push
    // of stage 5 on stage 2). Bit n = stage n, with the stopped stages less
    // those named in OPENMW_RAGDOLL_BALANCE_V3_TRY.
    inline unsigned balanceV3Skipped()
    {
        static const auto skip_tuned = tuned<unsigned>([] {
            const unsigned tried = balanceV3StageMask(tuningText("OPENMW_RAGDOLL_BALANCE_V3_TRY"));
            return (sBalanceV3Stopped & ~tried)
                | balanceV3StageMask(tuningText("OPENMW_RAGDOLL_BALANCE_V3_SKIP"));
        });
        return skip_tuned.get();
    }

    inline bool balanceV3At(int stage)
    {
        if (stage >= 1 && stage <= 31 && (balanceV3Skipped() & (1u << stage)) != 0)
            return false;
        return balanceV3Stage() >= stage;
    }
}

#endif
