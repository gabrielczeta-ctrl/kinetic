#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_ARMARBITER_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_ARMARBITER_HPP

#include <array>
#include <cstddef>
#include <optional>

namespace RagdollCore
{
    // Balance V3 stage 2 (OPENMW_RAGDOLL_BALANCE_V3 >= 2; build\overnight\bookmarks-1302
    // controller-map.md (d) and its conflicts 1-3, research\hit-reactions-causes.md 2):
    // one owner per arm per physics step, chosen by priority, and one rule for what the
    // layers on top of the owner (the stagger/slope/teeter posture, the reflex fling and
    // cover, a fall grab, a support reach, the wound hand) may add to that arm. Before,
    // the last claim in a step won, the owner was never cleared, and four "busy arm"
    // lists disagreed: an arm could be held for one rule and free for the next.
    //
    // Pure: no Jolt or engine types. The engine maps its own owner enum onto ArmClaim.

    // The claim families, lowest priority first: a claim replaces the arm's owner of
    // this step only when its priority is the same or higher (armClaimReplaces).
    enum class ArmClaim : std::size_t
    {
        Animation, // nobody asked for the arm (also an arm no claim reached this step)
        Rest, // the weapon rest pose
        Wound, // a hand over a wound (the reaction extras)
        Support, // the off hand on a two-hander
        Guard, // the ready / held guard
        Strike, // hand control, the tip controller, an AI strike's clip, a drag
        Brace, // a hand to the ground or a wall, a fall grab, a support reach, a mantle, a roll
        Count
    };

    // What may be added on top of the arm's owner.
    enum class ArmUse : std::size_t
    {
        PostureOverlay, // the stagger plan's, the slope's and the teeter's arms (and the flail)
        ReflexFling, // the struck arm's reflex fling
        ReflexCover, // the arms-up cover of the face
        FallGrab, // a falling body's grab for an edge
        SupportReach, // a hand to a slope, a crawl, an edge, a shove
        WoundHand, // a hand to a wound
        Count
    };

    const char* armClaimName(ArmClaim claim);
    const char* armUseName(ArmUse use);

    inline std::size_t armClaimPriority(ArmClaim claim)
    {
        return static_cast<std::size_t>(claim);
    }

    // True when a claim of `incoming` takes the arm from `held` (claimed earlier this
    // step): the same or a higher priority (the same: the later of two strikes or two
    // braces, as before).
    inline bool armClaimReplaces(ArmClaim incoming, ArmClaim held)
    {
        return armClaimPriority(incoming) >= armClaimPriority(held);
    }

    // The weight 0-1 a use may add to an arm with this owner. `weapon`: a weapon is
    // drawn in this hand; `shield`: a shield is strapped to this arm. For the busy
    // checks (fall grab, support reach, wound hand) a weight of 0 is "busy".
    float armUseWeight(ArmUse use, ArmClaim owner, bool weapon, bool shield);

    // The reflex cover's share for an arm whose cover weight is `weight`: a free arm
    // (weight 1) covers fully; a held one covers part way by the reaction visibility
    // (OPENMW_RAGDOLL_REACTION_V2_VIS, 0.35 x (vis - 1)), at most its weight. Today's
    // held arm is armReflexCover(0.5, vis).
    float armReflexCover(float weight, float visibility);

    // RAGDOLL_ARM_OWNER's filter: an arm's owner is reported once it has changed and
    // held mHold seconds (no flicker lines), at most mBudget lines per actor (both
    // arms together) per mWindow seconds. Owners are the engine's codes; mNone is the
    // owner an arm starts with (not reported).
    class ArmOwnerTrace
    {
    public:
        struct Change
        {
            int mOwner = 0;
            int mPrevious = 0;
        };

        explicit ArmOwnerTrace(int none = 0, float hold = 0.1f, int budget = 60, float window = 60.0f);

        // One step: each arm's owner now. Returns the changes to report.
        std::array<std::optional<Change>, 2> step(const std::array<int, 2>& owners, float dt);

    private:
        float mHold;
        int mBudget;
        float mWindow;
        std::array<int, 2> mReported, mCandidate;
        std::array<float, 2> mHeld{ 0.0f, 0.0f };
        float mWindowClock = 0.0f;
        int mWindowLines = 0;
    };
}

#endif
