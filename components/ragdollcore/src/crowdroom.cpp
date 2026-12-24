#include <ragdollcore/crowdroom.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace RagdollCore
{
    float crowdApproachOut(float wanted, float clear, const CrowdRoomSettings& settings)
    {
        if (!(wanted > 0.0f) || !(clear >= 0.0f))
            return 0.0f;
        // The whole way is clear: no margin to keep.
        const float out = clear >= wanted ? wanted : std::min(wanted, clear - settings.mEdgeMargin);
        return out >= settings.mApproachLeast ? out : 0.0f;
    }

    float crowdStepShare(float clear, const CrowdRoomSettings& settings)
    {
        if (!(clear > settings.mStepNone))
            return 0.0f;
        if (!(settings.mStepFull > settings.mStepNone))
            return 1.0f;
        return std::min(1.0f, (clear - settings.mStepNone) / (settings.mStepFull - settings.mStepNone));
    }

    float crowdForwardShare(float forwardRoom, float flatDistance, float rise, const CrowdRoomSettings& settings)
    {
        if (!std::isfinite(forwardRoom))
            return 0.0f;
        if (std::isfinite(rise) && std::abs(rise) <= 28.0f && std::isfinite(flatDistance) && flatDistance >= 0.0f
            && forwardRoom >= flatDistance)
            return 1.0f;
        return crowdStepShare(forwardRoom, settings);
    }

    CloseDetourStep resolveCloseDetourStep(float rawSide, float rawForward, float rightRoom, float leftRoom,
        bool preferRightTiebreak, const CrowdRoomSettings& settings)
    {
        float side = std::isfinite(rawSide) ? rawSide : 0.0f;
        float fwd = std::isfinite(rawForward) ? rawForward : 0.0f;
        const float rightShare = crowdStepShare(rightRoom, settings);
        const float leftShare = crowdStepShare(leftRoom, settings);

        if (fwd < -0.45f && std::abs(side) < 0.50f)
        {
            float bias = (std::abs(side) > 0.05f) ? (side > 0.0f ? 1.0f : -1.0f)
                                                  : (preferRightTiebreak ? 1.0f : -1.0f);
            float sideShare = bias > 0.0f ? rightShare : leftShare;
            const float oppShare = bias > 0.0f ? leftShare : rightShare;
            if (sideShare < 0.25f && oppShare > 0.25f)
            {
                bias = -bias;
                sideShare = oppShare;
            }
            if (sideShare >= 0.25f)
            {
                side = bias * 0.80f * sideShare;
                fwd = std::max(fwd, -0.35f);
            }
            else
            {
                side *= (side > 0.0f ? rightShare : leftShare);
            }
        }
        else if (side > 0.0f)
        {
            side *= rightShare;
        }
        else if (side < 0.0f)
        {
            side *= leftShare;
        }

        return { std::clamp(side, -1.0f, 1.0f), std::clamp(fwd, -0.75f, 1.0f) };
    }

    const char* duelPathReasonName(DuelPathReason reason)
    {
        switch (reason)
        {
            case DuelPathReason::None:
                return "clear";
            case DuelPathReason::Detour:
                return "detour";
            case DuelPathReason::Height:
                return "height";
            case DuelPathReason::Blocked:
                return "blocked";
            case DuelPathReason::Queued:
                return "queued";
        }
        return "clear";
    }

    namespace
    {
        // `entering`: the stricter thresholds; otherwise the looser ones that
        // keep a following fighter following (no flicker at the edge).
        // Close enough to step straight at the target (DUEL_PATH_NEAR): a
        // detour then is the navmesh's way round, not the fighter's.
        bool roomUpClose(const DuelPathView& view, const DuelPathSettings& s, float distance)
        {
            return view.mStraight < distance && !view.mDirectBlocked && view.mForwardRoom > s.mRoomNone;
        }

        DuelPathReason duelPathReason(
            const DuelPathView& view, const DuelPathSettings& s, bool entering, bool detourAllowed = true)
        {
            const bool hasPath = std::isfinite(view.mPath) && view.mPath >= 0.0f;
            const float ratio = entering ? s.mDetourRatio : s.mDetourExit;
            // Against the straight line to the path's own end: the crowd's
            // approach point off to the target's side is no detour.
            const float straight = view.mPathStraight >= 0.0f ? view.mPathStraight : view.mStraight;
            const bool nearWithRoom = s.mDetourNear > 0.0f && roomUpClose(view, s, s.mDetourNear);
            if (detourAllowed && !nearWithRoom && hasPath && view.mPath > straight * ratio + s.mDetourSlack)
                return DuelPathReason::Detour;
            // DUEL_PATH_NEAR band: entering needs the band past the near line
            // for Height (stops curb/stair-edge flips on open ground).
            // Never switch to path-following on Height or Blocked without a path
            // (with mPath negative nothing moves the fighter: wall-strut freeze).
            const bool far = view.mStraight > s.mNearDistance + (entering ? s.mNearBand : 0.0f);
            if (hasPath && far && std::abs(view.mRise) > (entering ? s.mRise : s.mRiseExit))
                return DuelPathReason::Height;
            // Whenever edge protection stops forward motion (mForwardRoom <= mRoomNone)
            // or the straight walkable line stops short of the target (mDirectBlocked),
            // follow a valid path even inside the near band / close range (< 96 u) so
            // edge protection and the path entry gate can never deadlock into standing still.
            const bool flatReachable = std::isfinite(view.mRise) && std::abs(view.mRise) <= 28.0f
                && std::isfinite(view.mStraight) && view.mStraight >= 0.0f && view.mForwardRoom >= view.mStraight;
            if (hasPath && !flatReachable && (view.mForwardRoom <= s.mRoomNone || view.mDirectBlocked))
                return DuelPathReason::Blocked;
            if (view.mAllyInLine && view.mSideRoom < s.mRoomNone)
                return DuelPathReason::Queued;
            return DuelPathReason::None;
        }
    }

    bool stepDuelPath(
        DuelPathState& state, const DuelPathView& view, float dt, bool& changed, const DuelPathSettings& settings)
    {
        changed = false;
        const float step = std::max(0.0f, dt);
        if (!state.mFollowing)
        {
            state.mDuelFor += step;
            const bool detourAllowed = !(settings.mDetourCooldown > 0.0f && state.mDuelFor < settings.mDetourCooldown);
            const DuelPathReason reason = duelPathReason(view, settings, true, detourAllowed);
            // DUEL_PATH_NEAR enter hold: Height and Blocked must last.
            const bool held = reason == DuelPathReason::Height || reason == DuelPathReason::Blocked;
            state.mPendingFor = held ? state.mPendingFor + step : 0.0f;
            if (held && settings.mEnterHold > 0.0f && state.mPendingFor < settings.mEnterHold)
                return false;
            if (reason != DuelPathReason::None)
            {
                state.mPendingFor = 0.0f;
                state.mFollowing = true;
                state.mReason = reason;
                state.mClearFor = 0.0f;
                state.mFollowFor = 0.0f;
                changed = true;
            }
            return state.mFollowing;
        }
        state.mFollowFor += step;
        const bool hasPath = std::isfinite(view.mPath) && view.mPath >= 0.0f;
        const DuelPathReason reason = duelPathReason(view, settings, false);
        if (reason != DuelPathReason::None)
        {
            state.mReason = reason;
            state.mClearFor = 0.0f;
            return true;
        }
        // If the path vanished while following on Height, Blocked, or Detour,
        // return to duel steering immediately instead of standing still through
        // mCommit / mClearHold with no path to follow.
        if (!hasPath
            && (state.mReason == DuelPathReason::Height || state.mReason == DuelPathReason::Blocked
                || state.mReason == DuelPathReason::Detour))
        {
            state.mFollowing = false;
            state.mClearFor = 0.0f;
            state.mDuelFor = 0.0f;
            changed = true;
            return false;
        }
        state.mClearFor += step;
        // DUEL_PATH_NEAR commit: a path just taken is kept, unless the duel is
        // clearly better (within mNearDistance with room to step forward).
        const bool committed = settings.mCommit > 0.0f && state.mFollowFor < settings.mCommit
            && !roomUpClose(view, settings, settings.mNearDistance);
        if (state.mClearFor >= settings.mClearHold && !committed)
        {
            state.mFollowing = false;
            state.mClearFor = 0.0f;
            state.mDuelFor = 0.0f;
            changed = true;
        }
        return state.mFollowing;
    }

    DuelPathSettings parseDuelPathNear(const char* text, DuelPathSettings base)
    {
        if (!text)
            return base;
        float near = 0.0f, commit = 0.0f, cooldown = 0.0f, band = 0.0f, hold = 0.0f;
        const int read = std::sscanf(text, "%f,%f,%f,%f,%f", &near, &commit, &cooldown, &band, &hold);
        if (read >= 5 && std::isfinite(hold) && hold > 0.0f)
            base.mEnterHold = std::min(hold, 5.0f);
        if (read >= 4 && std::isfinite(band) && band > 0.0f)
            base.mNearBand = std::min(band, 400.0f);
        if (read >= 1 && std::isfinite(near) && near > 0.0f)
            base.mDetourNear = std::min(near, 2000.0f);
        if (read >= 2 && std::isfinite(commit) && commit > 0.0f)
            base.mCommit = std::min(commit, 10.0f);
        if (read >= 3 && std::isfinite(cooldown) && cooldown > 0.0f)
            base.mDetourCooldown = std::min(cooldown, 10.0f);
        return base;
    }

    float crowdQueueForward(float allyDistance, float gap)
    {
        if (!(allyDistance >= 0.0f))
            return 1.0f;
        return std::clamp((allyDistance - gap) / 40.0f, 0.0f, 1.0f);
    }

    namespace
    {
        std::uint64_t mixBits(std::uint64_t x)
        {
            // splitmix64's finaliser
            x += 0x9e3779b97f4a7c15ull;
            x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ull;
            x = (x ^ (x >> 27)) * 0x94d049bb133111ebull;
            return x ^ (x >> 31);
        }

        float unit(std::uint32_t bits)
        {
            return static_cast<float>(bits & 0xffffu) / 65535.0f;
        }
    }

    std::uint32_t crowdEngagementSeed(std::uint64_t actor, std::uint32_t engagement)
    {
        const std::uint32_t seed
            = static_cast<std::uint32_t>(mixBits(mixBits(actor) ^ (static_cast<std::uint64_t>(engagement) << 1)));
        return seed > 1u ? seed : seed + 2u;
    }

    CrowdTemper crowdTemper(std::uint32_t seed, const CrowdTemperSettings& settings)
    {
        const std::uint64_t bits = mixBits(seed);
        CrowdTemper temper;
        temper.mSide = (bits & 1u) ? 1.0f : -1.0f;
        temper.mGapScale = settings.mGapLeast
            + (settings.mGapMost - settings.mGapLeast) * unit(static_cast<std::uint32_t>(bits >> 8));
        temper.mSettle = settings.mSettleLeast
            + (settings.mSettleMost - settings.mSettleLeast) * unit(static_cast<std::uint32_t>(bits >> 24));
        temper.mTie = static_cast<std::uint32_t>(bits >> 32);
        return temper;
    }

    float crowdTieSide(std::uint32_t self, std::uint32_t other, float fallback)
    {
        if (self == other)
            return fallback;
        return self < other ? 1.0f : -1.0f;
    }
}
