#include <ragdollcore/armarbiter.hpp>

#include <algorithm>
#include <cmath>

namespace RagdollCore
{
    const char* armClaimName(ArmClaim claim)
    {
        switch (claim)
        {
            case ArmClaim::Animation:
                return "animation";
            case ArmClaim::Rest:
                return "rest";
            case ArmClaim::Wound:
                return "wound";
            case ArmClaim::Support:
                return "support";
            case ArmClaim::Guard:
                return "guard";
            case ArmClaim::Strike:
                return "strike";
            case ArmClaim::Brace:
                return "brace";
            default:
                return "unknown";
        }
    }

    const char* armUseName(ArmUse use)
    {
        switch (use)
        {
            case ArmUse::PostureOverlay:
                return "posture";
            case ArmUse::ReflexFling:
                return "fling";
            case ArmUse::ReflexCover:
                return "cover";
            case ArmUse::FallGrab:
                return "fall-grab";
            case ArmUse::SupportReach:
                return "support-reach";
            case ArmUse::WoundHand:
                return "wound-hand";
            default:
                return "unknown";
        }
    }

    namespace
    {
        constexpr std::size_t sUses = static_cast<std::size_t>(ArmUse::Count);
        using Row = std::array<float, sUses>;
        // Columns: posture, fling, cover, fall grab, support reach, wound hand.

        // An empty hand nobody holds: everything may use it (as before).
        constexpr Row sAnimationEmpty{ 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
        // An NPC's weapon hand between attacks (no request: the animation's). Before it
        // counted free and the stagger posture swung the axe arm (conflicts (d) 2):
        // no posture; a reduced fling (0.3) and part cover (0.5) so a struck weapon arm
        // still answers the blow; no hand over a wound with an axe in it. A fall grab or
        // a support reach may still take it, as before (the weapon goes with the hand).
        constexpr Row sAnimationWeapon{ 0.0f, 0.3f, 0.5f, 1.0f, 1.0f, 0.0f };
        // The weapon rest pose: as free as before (every list counted it free).
        constexpr Row sRest{ 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
        // The wound hand: as free as before; a later claim takes the arm by priority.
        constexpr Row sWound{ 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
        // The two-hander's off hand on the haft: held as before for every list; the
        // fling cut to 0.2 (it tore the hand off the grip), cover part way as a held arm.
        constexpr Row sSupport{ 0.0f, 0.2f, 0.5f, 0.0f, 0.0f, 0.0f };
        // A guard keeps its target: a small fling (0.2; before, the full fling on any
        // owner sagged the guard) and the held arm's part cover; nothing else.
        constexpr Row sGuard{ 0.0f, 0.2f, 0.5f, 0.0f, 0.0f, 0.0f };
        // A strike (hand control, tip, AI clip, drag) keeps its arm: no fling (before
        // it was applied to any owner), only the held arm's part cover on a stagger
        // (the cover only rises on one); no grab or reach (before, a clip or a drag
        // counted free for those).
        constexpr Row sStrike{ 0.0f, 0.0f, 0.5f, 0.0f, 0.0f, 0.0f };
        // A brace is a fall: nothing on top. The brace family itself (a fall grab or a
        // support reach) still hands among itself, as before, by equal priority: 1 there.
        constexpr Row sBrace{ 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0.0f };

        const Row& rowFor(ArmClaim owner, bool weapon)
        {
            switch (owner)
            {
                case ArmClaim::Rest:
                    return sRest;
                case ArmClaim::Wound:
                    return sWound;
                case ArmClaim::Support:
                    return sSupport;
                case ArmClaim::Guard:
                    return sGuard;
                case ArmClaim::Strike:
                    return sStrike;
                case ArmClaim::Brace:
                    return sBrace;
                default:
                    return weapon ? sAnimationWeapon : sAnimationEmpty;
            }
        }
    }

    float armUseWeight(ArmUse use, ArmClaim owner, bool weapon, bool shield)
    {
        const auto column = static_cast<std::size_t>(use);
        if (column >= sUses)
            return 0.0f;
        if (shield)
        {
            // The shield arm never gets the posture (RXN2_ARMS_TIER's shield gate: lifted
            // 63 deg out it laid the shield flat like a tray, play 25 Nov).
            if (use == ArmUse::PostureOverlay)
                return 0.0f;
            // Its reflex fling as before (the reaction controller's RXN2_GUARD_FLING cut
            // already takes a blocked blow's share), except on a brace.
            if (use == ArmUse::ReflexFling)
                return owner == ArmClaim::Brace ? 0.0f : 1.0f;
        }
        return rowFor(owner, weapon)[column];
    }

    float armReflexCover(float weight, float visibility)
    {
        if (!std::isfinite(weight) || weight <= 0.0f)
            return 0.0f;
        if (weight >= 1.0f)
            return 1.0f;
        const float held = std::isfinite(visibility) ? 0.35f * (visibility - 1.0f) : 0.0f;
        return std::clamp(held, 0.0f, weight);
    }

    ArmOwnerTrace::ArmOwnerTrace(int none, float hold, int budget, float window)
        : mHold(hold)
        , mBudget(budget)
        , mWindow(window)
        , mReported{ none, none }
        , mCandidate{ none, none }
    {
    }

    std::array<std::optional<ArmOwnerTrace::Change>, 2> ArmOwnerTrace::step(
        const std::array<int, 2>& owners, float dt)
    {
        std::array<std::optional<Change>, 2> out;
        const float step = std::isfinite(dt) ? std::max(0.0f, dt) : 0.0f;
        mWindowClock += step;
        if (mWindowClock >= mWindow)
        {
            mWindowClock = 0.0f;
            mWindowLines = 0;
        }
        for (std::size_t side = 0; side < 2; ++side)
        {
            if (owners[side] != mCandidate[side])
            {
                mCandidate[side] = owners[side];
                mHeld[side] = 0.0f;
            }
            else
                mHeld[side] += step;
            if (mCandidate[side] == mReported[side] || mHeld[side] + 1e-6f < mHold)
                continue;
            if (mWindowLines >= mBudget)
                continue; // reported when the window opens again, if it still holds
            out[side] = Change{ mCandidate[side], mReported[side] };
            mReported[side] = mCandidate[side];
            ++mWindowLines;
        }
        return out;
    }
}
