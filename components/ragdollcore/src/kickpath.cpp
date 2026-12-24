#include <ragdollcore/kickpath.hpp>

#include <algorithm>
#include <cmath>

namespace RagdollCore
{
    namespace
    {
        float finiteOr(float value, float fallback)
        {
            return std::isfinite(value) ? value : fallback;
        }

        float smooth(float x)
        {
            x = std::clamp(finiteOr(x, 0.0f), 0.0f, 1.0f);
            return x * x * (3.0f - 2.0f * x);
        }

        float share(float value, float fallback)
        {
            return std::clamp(finiteOr(value, fallback), 0.05f, 0.95f);
        }

        KickPoint clean(const KickPoint& p)
        {
            return { finiteOr(p.mForward, 0.0f), finiteOr(p.mSide, 0.0f), finiteOr(p.mUp, 0.0f) };
        }

        KickPoint mix(const KickPoint& a, const KickPoint& b, float s)
        {
            return { a.mForward + (b.mForward - a.mForward) * s, a.mSide + (b.mSide - a.mSide) * s,
                a.mUp + (b.mUp - a.mUp) * s };
        }

        // The point no further from the hip than `reach`.
        KickPoint within(const KickPoint& p, float reach)
        {
            const float length = std::sqrt(p.mForward * p.mForward + p.mSide * p.mSide + p.mUp * p.mUp);
            if (!(length > reach) || !(length > 0.0f))
                return p;
            const float scale = reach / length;
            return { p.mForward * scale, p.mSide * scale, p.mUp * scale };
        }

        // The strike's end for an aim past the leg's span: the foot keeps its
        // line out (forward and side) and comes up toward hip height until
        // the leg spans it, so a far target is kicked higher instead of
        // short (in game, 12-13: aimed 40 u under the hip at a body 62 u away
        // the foot stopped 51 u out and met nothing). Only an aim further
        // out than the leg is long is brought in, level.
        KickPoint reaching(const KickPoint& p, float reach)
        {
            const float flat = p.mForward * p.mForward + p.mSide * p.mSide;
            if (!(flat + p.mUp * p.mUp > reach * reach))
                return p;
            if (flat < reach * reach)
            {
                const float up = std::sqrt(reach * reach - flat);
                return { p.mForward, p.mSide, p.mUp < 0.0f ? -up : up };
            }
            return within({ p.mForward, p.mSide, 0.0f }, reach);
        }

        struct Times
        {
            float mChamber, mStrike, mRecover;
        };

        Times times(const KickPathInput& in)
        {
            return { std::max(0.02f, finiteOr(in.mChamber, 0.3f)), std::max(0.02f, finiteOr(in.mStrike, 0.16f)),
                std::max(0.02f, finiteOr(in.mRecover, 0.45f)) };
        }

        float legLength(const KickPathInput& in)
        {
            return std::max(1e-3f, finiteOr(in.mLegLength, 1.0f));
        }
    }

    float kickPathDuration(const KickPathInput& input)
    {
        const Times t = times(input);
        return t.mChamber + t.mStrike + t.mRecover;
    }

    KickPoint kickPathStrikePoint(const KickPathInput& input)
    {
        const float leg = legLength(input);
        return reaching(clean(input.mAim), leg * std::clamp(finiteOr(input.mShape.mReach, 0.97f), 0.3f, 1.0f));
    }

    KickPathSample kickPath(const KickPathInput& input, float time)
    {
        const Times t = times(input);
        const KickPathShape& shape = input.mShape;
        const float leg = legLength(input);
        const KickPoint start = within(clean(input.mStart), leg);
        const KickPoint landing = within(clean(input.mLanding), leg);
        const KickPoint strike = kickPathStrikePoint(input);
        const KickPoint chamber = within(
            { finiteOr(shape.mChamberForward, 0.25f) * leg, 0.0f, finiteOr(shape.mChamberUp, -0.42f) * leg }, leg);
        const KickPoint low = within({ finiteOr(shape.mReturnForward, 0.22f) * leg,
                                         0.5f * (strike.mSide + landing.mSide),
                                         finiteOr(shape.mReturnUp, -0.55f) * leg },
            leg);
        const float back = std::max(0.0f, finiteOr(shape.mLeanBack, 0.0f));
        const float fore = std::max(0.0f, finiteOr(shape.mLeanForward, 0.0f));
        time = std::max(0.0f, finiteOr(time, 0.0f));

        KickPathSample out;
        if (time < t.mChamber)
        {
            const float x = time / t.mChamber;
            const float load = std::clamp(finiteOr(shape.mLoad, 0.3f), 0.0f, 0.9f);
            out.mPhase = KickPhase::Chamber;
            out.mFoot = mix(start, chamber, smooth((x - load) / (1.0f - load)));
            out.mLean = -back * smooth(x);
            out.mOverStance = smooth(x / 0.5f);
            out.mWeight = 1.0f;
        }
        else if (time < t.mChamber + t.mStrike)
        {
            const float x = (time - t.mChamber) / t.mStrike;
            const float s = smooth(x / share(shape.mArrive, 0.8f));
            out.mPhase = KickPhase::Strike;
            out.mFoot = mix(chamber, strike, s);
            out.mLean = -back + (back + fore) * s;
            out.mOverStance = 1.0f;
            out.mWeight = 1.0f;
        }
        else if (time < t.mChamber + t.mStrike + t.mRecover)
        {
            const float x = (time - t.mChamber - t.mStrike) / t.mRecover;
            const float drawn = share(shape.mReturn, 0.45f);
            const float release = share(shape.mRelease, 0.6f);
            out.mPhase = KickPhase::Recover;
            out.mFoot = x < drawn ? mix(strike, low, smooth(x / drawn))
                                  : mix(low, landing, smooth((x - drawn) / (1.0f - drawn)));
            out.mLean = fore * (1.0f - smooth(x / release));
            out.mOverStance = 1.0f - smooth((x - drawn) / (1.0f - drawn));
            out.mWeight = 1.0f - smooth((x - release) / (1.0f - release));
        }
        else
        {
            out.mPhase = KickPhase::Done;
            out.mFoot = landing;
        }
        // The knee bends square to the leg's line, to its front: forward
        // under a hanging leg, up over one held out ahead.
        const float line = std::hypot(out.mFoot.mForward, out.mFoot.mUp);
        if (line > 1e-4f * leg)
        {
            out.mKneeForward = -out.mFoot.mUp / line;
            out.mKneeUp = out.mFoot.mForward / line;
        }
        return out;
    }

    bool kickFindsOffBalance(const KickVictimBalance& victim)
    {
        return victim.mStaggered || victim.mAirborne || victim.mOneLegged
            || finiteOr(victim.mFatigue, 1.0f) < sKickSpentFatigue
            || (victim.mStepping && finiteOr(victim.mSpeed, 0.0f) >= sKickStrideSpeed);
    }
}
