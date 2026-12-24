#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_CROWDROOM_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_CROWDROOM_HPP

#include <cstdint>

namespace RagdollCore
{
    // CROWD on narrow ground (user 11-23: on a bridge or narrow stairs the
    // spread-out attackers cannot follow the player, and they keep walking
    // off platforms). The crowd's own approach point and every sideways or
    // backward step of a fighter are cut to the walkable ground the caller
    // measured that way: with no room they come in single file and stand
    // their ground. Pure: the caller measures (the navmesh, or the floor).

    struct CrowdRoomSettings
    {
        float mEdgeMargin = 16.0f; // an approach point stays this far inside the measured ground
        float mApproachLeast = 48.0f; // an approach point nearer the target than this: the target itself
        float mStepNone = 24.0f; // walkable ground this short to a side: no step that way
        float mStepFull = 56.0f; // ... and this long: the whole step
    };

    // How far out from the target a fighter's own approach point sits:
    // `wanted`, cut to the walkable ground out from the target toward that
    // point (`clear`; negative = not known). 0 = head for the target itself.
    float crowdApproachOut(float wanted, float clear, const CrowdRoomSettings& settings = {});

    // The share (0..1) of a step that `clear` units of walkable ground in its
    // direction allow.
    float crowdStepShare(float clear, const CrowdRoomSettings& settings = {});

    // The share (0..1) of a forward step toward a target `flatDistance` away
    // and `rise` above/below, given `forwardRoom` units of walkable ground ahead.
    // On level ground where walkable ground reaches all the way to the target,
    // allows the full step; otherwise fades to 0 by `mStepNone` so a fighter
    // in duel steering never steps past a rim or off a high edge.
    float crowdForwardShare(
        float forwardRoom, float flatDistance, float rise, const CrowdRoomSettings& settings = {});

    struct CloseDetourStep
    {
        float mSide = 0.0f;
        float mForward = 0.0f;
    };

    // Close-range combat detour local movement (side, forward) gated by
    // walkable clearance to the right and left: no clearance on a side means
    // zero step toward that side, including when a waypoint is behind and
    // neither side clears the sidestep threshold.
    CloseDetourStep resolveCloseDetourStep(float rawSide, float rawForward, float rightRoom, float leftRoom,
        bool preferRightTiebreak, const CrowdRoomSettings& settings = {});

    // CROWD up stairs (user 11-24: "when a enemy lets say follows me up
    // stairs the other two couldnt go up the stairs and left the 'weakest'
    // one to 'solo' me"). Within 400 units the duel tactics steer straight at
    // the target, which on stairs, a ramp, a bridge or round a ledge walks
    // into the wall or the rail; an ally in line forced a sideways strafe
    // with no room. A fighter that cannot reach its target in a straight
    // line follows its navmesh path instead, and behind an ally on a narrow
    // way it queues. Pure: the caller measures.

    enum class DuelPathReason
    {
        None, // a straight line will do: duel steering
        Detour, // the path is much longer than the straight line
        Height, // the target is well above or below
        Blocked, // no walkable ground ahead toward the target
        Queued, // an ally in line and no room to step round it
    };

    const char* duelPathReasonName(DuelPathReason reason);

    struct DuelPathView
    {
        float mStraight = 0.0f; // flat distance to the target
        float mPath = -1.0f; // the navmesh path's length (3D) to its end (negative = none)
        float mPathStraight = -1.0f; // the straight distance (3D) to the path's end (negative = mStraight)
        float mRise = 0.0f; // the target's height above the fighter (negative = below)
        float mForwardRoom = 1.0e9f; // real walkable ground toward the target (stepRoom / direct ray reach)
        bool mDirectBlocked = false; // straight walkable line stops short of the target
        bool mAllyInLine = false; // an ally near and between it and the target
        float mSideRoom = 1.0e9f; // the more walkable side, left or right (measured only with an ally in line)
    };

    struct DuelPathSettings
    {
        float mDetourRatio = 1.35f; // path > straight * ratio + slack: a detour
        float mDetourSlack = 48.0f;
        float mDetourExit = 1.15f; // ... and back under straight * this + slack to call it clear
        float mRise = 72.0f; // a height difference this large: not a straight line
        float mRiseExit = 48.0f;
        float mNearDistance = 96.0f; // nearer than this the height and a blocked step do not count
        float mRoomNone = 24.0f; // walkable ground this short: no room
        float mClearHold = 0.5f; // seconds every reason must stay clear before the duel resumes
        // Close-range detours (OPENMW_RAGDOLL_DUEL_PATH_NEAR = "near, commit,
        // cooldown"; all 0 = as before). Video review 11-25 (play_1125_2326.log):
        // 38 duel/path switches in ~200 s, often under 1 s apart, detours
        // starting 88-170 u from the player with navmesh paths of 455-830 u;
        // on "path" the guard turned away, on "duel" it came back. Height and
        // Blocked already stop counting within mNearDistance; Detour did not.
        // mDetourNear: within this flat distance a detour does not count while
        // there is room to step toward the target (mForwardRoom >= mRoomNone).
        float mDetourNear = 0.0f;
        // mCommit: once following, keep following at least this long, unless
        // the duel is clearly better (within mNearDistance with room ahead).
        float mCommit = 0.0f;
        // mDetourCooldown: after going back to the duel, no new Detour for this
        // long (Height, Blocked and Queued still count).
        float mDetourCooldown = 0.0f;
        // mNearBand: a duelling fighter starts following for Height or Blocked
        // only past mNearDistance + this (it stops at mNearDistance as before).
        // Test phase 11-26 (unattended Balmora fights): every duel/path flip
        // was a Height one, the fighters stepping in and out across the one
        // 96 u line (32-38 flips in 2 minutes).
        float mNearBand = 0.0f;
        // mEnterHold: a duelling fighter starts following for Height or
        // Blocked only once that reason has held this long without a break.
        // Test phase 11-26 (Seyda Neen): the height flips were a capsule on a
        // kerb for a moment (rise 72-89 u at 160-200 u, path as long as the
        // straight line), back to the duel 0.7 s later 16-65 u apart. A real
        // flight of stairs holds the rise and still follows. 0 = at once.
        float mEnterHold = 0.0f;
    };

    // OPENMW_RAGDOLL_DUEL_PATH_NEAR's fields onto the defaults ("" or unset =
    // the defaults, i.e. as before). Fields: near u, commit s, cooldown s,
    // near band u, enter hold s.
    DuelPathSettings parseDuelPathNear(const char* text, DuelPathSettings base = {});

    struct DuelPathState
    {
        bool mFollowing = false;
        DuelPathReason mReason = DuelPathReason::None;
        float mClearFor = 0.0f;
        float mFollowFor = 0.0f; // time since following began
        float mDuelFor = 1.0e9f; // time since the duel last resumed
        float mPendingFor = 0.0f; // how long Height/Blocked has held while duelling
    };

    // One frame: whether the fighter follows its path (true) or duels. Sets
    // `changed` when that flips, with `state.mReason` the reason it follows
    // (or the one it last followed for, on the way back).
    bool stepDuelPath(DuelPathState& state, const DuelPathView& view, float dt, bool& changed,
        const DuelPathSettings& settings = {});

    // The share (0..1) of a forward step a queued fighter takes with the ally
    // ahead `allyDistance` units away: none within `gap`, the whole step from
    // `gap + 40` (negative distance = none ahead: the whole step).
    float crowdQueueForward(float allyDistance, float gap = 110.0f);

    // CROWD variety (user 11-24: "combat AI formations are too 'stiff' or
    // 'predictable'"). Each fighter seeded its duel tactics from its own
    // pointer and the crowd broke ties by pointer order, so the same guards
    // replayed the same circle/give-ground/riposte rolls and split the same
    // way every fight. A seed per fighter per engagement, and a temper drawn
    // from it: deterministic given the seed, different each engagement.

    // A seed from the fighter (any stable id) and an engagement count that
    // grows each time a fight or duel begins. Never 0 or 1 (DuelTacticsState
    // reads 1 as unseeded).
    std::uint32_t crowdEngagementSeed(std::uint64_t actor, std::uint32_t engagement);

    struct CrowdTemper
    {
        float mSide = 1.0f; // +1 / -1: the side it parts to on a tie and strafes to round an ally in line
        float mGapScale = 1.0f; // times the share of the circle it keeps from the others
        float mSettle = 1.0f; // times the strafe that re-spaces it (higher = settles sooner)
        std::uint32_t mTie = 0; // ordered against another's to part two on one line
    };

    struct CrowdTemperSettings
    {
        float mGapLeast = 0.85f;
        float mGapMost = 1.2f;
        float mSettleLeast = 0.7f;
        float mSettleMost = 1.4f;
    };

    CrowdTemper crowdTemper(std::uint32_t seed, const CrowdTemperSettings& settings = {});

    // Which way a fighter parts from another on the same bearing: +1 or -1,
    // opposite for the other (`fallback` when the two ties are equal).
    float crowdTieSide(std::uint32_t self, std::uint32_t other, float fallback);
}

#endif
