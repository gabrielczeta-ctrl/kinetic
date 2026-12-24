#include <ragdollcore/shovepath.hpp>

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

        ShovePoint clean(const ShovePoint& p)
        {
            return { finiteOr(p.mForward, 0.0f), finiteOr(p.mSide, 0.0f), finiteOr(p.mUp, 0.0f) };
        }

        ShovePoint mix(const ShovePoint& a, const ShovePoint& b, float s)
        {
            return { a.mForward + (b.mForward - a.mForward) * s, a.mSide + (b.mSide - a.mSide) * s,
                a.mUp + (b.mUp - a.mUp) * s };
        }

        float length(const ShovePoint& p)
        {
            return std::sqrt(p.mForward * p.mForward + p.mSide * p.mSide + p.mUp * p.mUp);
        }

        // The point no further from the shoulder than `reach`.
        ShovePoint within(const ShovePoint& p, float reach)
        {
            const float l = length(p);
            if (!(l > reach) || !(l > 0.0f))
                return p;
            const float scale = reach / l;
            return { p.mForward * scale, p.mSide * scale, p.mUp * scale };
        }

        ShovePoint unit(const ShovePoint& p, const ShovePoint& fallback)
        {
            const float l = length(p);
            if (!(l > 1e-5f) || !std::isfinite(l))
                return fallback;
            return { p.mForward / l, p.mSide / l, p.mUp / l };
        }

        struct Times
        {
            float mWindUp, mStrike, mRecover;
        };

        Times times(const ShovePathInput& in)
        {
            return { std::max(0.02f, finiteOr(in.mWindUp, 0.12f)), std::max(0.02f, finiteOr(in.mStrike, 0.14f)),
                std::max(0.02f, finiteOr(in.mRecover, 0.28f)) };
        }

        float armLength(const ShoveArmInput& arm)
        {
            return std::max(1e-3f, finiteOr(arm.mLength, 1.0f));
        }

        // Toward the body's middle, along mSide: the left arm's is to the
        // right.
        float inward(std::size_t arm)
        {
            return arm == 0 ? 1.0f : -1.0f;
        }
    }

    ShovePathShape shovePathShape(ShoveKind kind)
    {
        ShovePathShape shape;
        if (kind == ShoveKind::ShieldBash)
        {
            // Cocked beside the shoulder, the elbow down and behind.
            shape.mChamberForward = 0.2f;
            shape.mChamberIn = 0.1f;
            shape.mChamberUp = -0.1f;
            shape.mChamberElbowOut = 0.2f;
            shape.mChamberElbowUp = -0.9f;
            shape.mChamberElbowBack = 0.4f;
            shape.mStrikeElbowOut = 0.35f;
            shape.mStrikeElbowUp = -0.9f;
            shape.mReach = 0.95f;
            shape.mArrive = 0.85f;
            // Back in front of the chest, where the guard holds a shield.
            shape.mGuardForward = 0.45f;
            shape.mGuardIn = 0.12f;
            shape.mGuardUp = -0.18f;
            shape.mRelease = 0.5f;
            shape.mLeanBack = 0.04f;
            shape.mLeanForward = 0.1f;
            shape.mCoil = 0.14f;
            shape.mUncoil = 0.1f;
            shape.mDriveBack = 0.05f;
            shape.mDriveForward = 0.16f;
            shape.mStepLead = 0.04f;
            shape.mStepTime = 0.16f;
            shape.mStepLength = 0.3f;
        }
        return shape;
    }

    ShovePathInput shovePathInput(ShoveKind kind, std::size_t bashArm)
    {
        ShovePathInput input;
        input.mKind = kind;
        input.mShape = shovePathShape(kind);
        if (kind == ShoveKind::ShieldBash)
        {
            input.mWindUp = 0.16f;
            input.mStrike = 0.12f;
            input.mRecover = 0.3f;
            input.mArms[bashArm < 2 ? bashArm : 0].mDrives = true;
        }
        else
        {
            input.mArms[0].mDrives = true;
            input.mArms[1].mDrives = true;
        }
        return input;
    }

    float shovePathDuration(const ShovePathInput& input)
    {
        const Times t = times(input);
        return t.mWindUp + t.mStrike + t.mRecover;
    }

    float shovePathStrikeEnd(const ShovePathInput& input)
    {
        const Times t = times(input);
        return t.mWindUp + t.mStrike;
    }

    float shovePathContactFrom(const ShovePathInput& input)
    {
        const Times t = times(input);
        return t.mWindUp + 0.4f * share(input.mShape.mArrive, 0.9f) * t.mStrike;
    }

    ShovePoint shovePathStrikePoint(const ShovePathInput& input, std::size_t arm)
    {
        const ShoveArmInput& in = input.mArms[arm < 2 ? arm : 0];
        return within(clean(in.mAim), armLength(in) * std::clamp(finiteOr(input.mShape.mReach, 0.92f), 0.3f, 1.0f));
    }

    ShovePathSample shovePath(const ShovePathInput& input, float time)
    {
        const Times t = times(input);
        const ShovePathShape& shape = input.mShape;
        const float leanBack = std::max(0.0f, finiteOr(shape.mLeanBack, 0.0f));
        const float leanFore = std::max(0.0f, finiteOr(shape.mLeanForward, 0.0f));
        const float coil = std::max(0.0f, finiteOr(shape.mCoil, 0.0f));
        const float uncoil = std::max(0.0f, finiteOr(shape.mUncoil, 0.0f));
        const float driveBack = std::max(0.0f, finiteOr(shape.mDriveBack, 0.0f));
        const float driveFore = std::max(0.0f, finiteOr(shape.mDriveForward, 0.0f));
        const float release = share(shape.mRelease, 0.4f);
        time = std::max(0.0f, finiteOr(time, 0.0f));

        ShovePathSample out;
        // How far the hand is from the start to the chamber, from the
        // chamber to the strike point and from there to the guard; and how
        // far the elbow is tucked as in the chamber.
        float drawn = 1.0f, struck = 1.0f, back = 1.0f, tuck = 0.5f;
        // The body's share of its way back (0 the wind-up's end) and
        // forward (1 the strike's end).
        float body = 0.0f;
        if (time < t.mWindUp)
        {
            const float x = time / t.mWindUp;
            out.mPhase = ShovePhase::WindUp;
            drawn = smooth(x);
            struck = 0.0f;
            back = 0.0f;
            tuck = drawn;
            out.mLean = -leanBack * drawn;
            out.mCoil = coil * drawn;
            out.mDrive = -driveBack * drawn;
            out.mWeight = 1.0f;
        }
        else if (time < t.mWindUp + t.mStrike)
        {
            const float x = (time - t.mWindUp) / t.mStrike;
            out.mPhase = ShovePhase::Strike;
            struck = smooth(x / share(shape.mArrive, 0.9f));
            back = 0.0f;
            tuck = 1.0f - struck;
            body = struck;
            out.mLean = -leanBack + (leanBack + leanFore) * body;
            out.mCoil = coil - (coil + uncoil) * body;
            out.mDrive = -driveBack + (driveBack + driveFore) * body;
            out.mWeight = 1.0f;
        }
        else if (time < t.mWindUp + t.mStrike + t.mRecover)
        {
            const float x = (time - t.mWindUp - t.mStrike) / t.mRecover;
            out.mPhase = ShovePhase::Recover;
            back = smooth(x);
            tuck = 0.5f * back;
            body = 1.0f - smooth(x / release);
            out.mLean = leanFore * body;
            out.mCoil = -uncoil * body;
            out.mDrive = driveFore * body;
            out.mWeight = 1.0f - smooth((x - release) / (1.0f - release));
        }
        else
            out.mPhase = ShovePhase::Done;

        const float lead = std::clamp(finiteOr(shape.mStepLead, 0.0f), 0.0f, t.mWindUp);
        out.mStep = time >= t.mWindUp - lead && time < t.mWindUp + t.mStrike;
        out.mStepTime = std::max(0.0f, finiteOr(shape.mStepTime, 0.18f));
        out.mStepLength = std::max(0.0f, finiteOr(shape.mStepLength, 0.28f));

        for (std::size_t arm = 0; arm < 2; ++arm)
        {
            const ShoveArmInput& in = input.mArms[arm];
            ShoveArmSample& sample = out.mArms[arm];
            sample.mDrives = in.mDrives;
            if (!in.mDrives)
                continue;
            const float l = armLength(in);
            const float inSide = inward(arm);
            const ShovePoint start = within(clean(in.mStart), l);
            const ShovePoint chamber = within({ finiteOr(shape.mChamberForward, 0.28f) * l,
                                                  inSide * finiteOr(shape.mChamberIn, 0.16f) * l,
                                                  finiteOr(shape.mChamberUp, -0.14f) * l },
                l);
            const ShovePoint strike = shovePathStrikePoint(input, arm);
            const ShovePoint guard = within({ finiteOr(shape.mGuardForward, 0.34f) * l,
                                                inSide * finiteOr(shape.mGuardIn, 0.05f) * l,
                                                finiteOr(shape.mGuardUp, -0.42f) * l },
                l);
            switch (out.mPhase)
            {
                case ShovePhase::WindUp:
                    sample.mHand = mix(start, chamber, drawn);
                    break;
                case ShovePhase::Strike:
                    sample.mHand = mix(chamber, strike, struck);
                    break;
                case ShovePhase::Recover:
                    sample.mHand = mix(strike, guard, back);
                    break;
                case ShovePhase::Done:
                    sample.mHand = guard;
                    break;
            }
            // Out is away from the body's middle.
            const ShovePoint tucked{ -finiteOr(shape.mChamberElbowBack, 0.35f),
                -inSide * finiteOr(shape.mChamberElbowOut, 0.75f), finiteOr(shape.mChamberElbowUp, -0.55f) };
            const ShovePoint driven{ -0.1f, -inSide * finiteOr(shape.mStrikeElbowOut, 0.6f),
                finiteOr(shape.mStrikeElbowUp, -0.75f) };
            sample.mElbow = unit(mix(driven, tucked, tuck), { 0.0f, 0.0f, -1.0f });
        }
        return out;
    }

    std::size_t shoveDriveFoot(ShoveKind kind, std::size_t bashArm, float leftAhead, float rightAhead,
        float legLength)
    {
        const float leg = std::max(1e-3f, finiteOr(legLength, 1.0f));
        const float left = finiteOr(leftAhead, 0.0f);
        const float right = finiteOr(rightAhead, 0.0f);
        if (kind == ShoveKind::ShieldBash)
        {
            const std::size_t side = bashArm < 2 ? bashArm : 0;
            const float lead = side == 0 ? left - right : right - left;
            return lead > 0.25f * leg ? 1 - side : side;
        }
        return left < right - 0.05f * leg ? 0 : 1;
    }

    PostGetUpShoveGrace evaluatePostGetUpShoveGrace(float sinceGetUpSeconds, float graceSeconds) noexcept
    {
        PostGetUpShoveGrace out;
        const float grace = std::max(0.0f, finiteOr(graceSeconds, 1.8f));
        if (grace <= 0.0f)
            return out;
        const float elapsed = finiteOr(sinceGetUpSeconds, grace);
        if (elapsed < grace)
        {
            out.mPushScale = 0.55f;
            out.mAllowKnockdown = false;
        }
        return out;
    }

    bool evaluateShoveKnockdown(const ShoveKnockdownInput& /*input*/) noexcept
    {
        // Shoving (player and enemy alike) is a controlled push-back / guard-break,
        // never a direct knockdown onto the floor.
        return false;
    }

    float shoveRunIn(float closingSpeed) noexcept
    {
        return 0.6f * std::clamp(finiteOr(closingSpeed, 0.0f) - 120.0f, 0.0f, 700.0f);
    }

    BodyRam evaluateBodyRam(const BodyRamInput& input) noexcept
    {
        BodyRam out;
        const float trigger = finiteOr(input.mTrigger, 0.0f);
        const float closing = finiteOr(input.mClosing, 0.0f);
        if (trigger <= 0.0f || closing < trigger || !(finiteOr(input.mFlatDistance, 1e6f) <= 62.0f)
            || !(std::abs(finiteOr(input.mHeightGap, 1e6f)) <= 70.0f))
            return out;
        out.mHits = true;
        const float guard = input.mVictimGuards ? 0.62f : 1.0f; // as a shove's
        const float fresh = input.mVictimFreshlyUp ? 0.55f : 1.0f;
        // A stagger at the trigger (about 2,400 kg u/s: a hard blocked
        // blow's), a heavy one at a sprint; the fall is the rule below,
        // not the blow's size.
        out.mSpeed = std::clamp(closing - trigger + 120.0f, 120.0f, 260.0f) * guard * fresh;
        out.mMass = std::clamp(0.25f * finiteOr(input.mRammerMass, 80.0f), 8.0f, 22.0f);
        out.mCarry = std::min(0.15f * closing, 160.0f) * guard * fresh;
        out.mBack = 0.3f;
        const float knock = std::max(trigger, finiteOr(input.mKnock, 700.0f)) * (input.mVictimGuards ? 1.25f : 1.0f);
        out.mFalls = !input.mVictimFreshlyUp && closing >= knock;
        return out;
    }
}
