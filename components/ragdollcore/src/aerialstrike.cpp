#include <ragdollcore/aerialstrike.hpp>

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

        float unit(float x)
        {
            return std::clamp(finiteOr(x, 0.0f), 0.0f, 1.0f);
        }

        float smooth(float x)
        {
            x = unit(x);
            return x * x * (3.0f - 2.0f * x);
        }

        float mix(float a, float b, float s)
        {
            return a + (b - a) * s;
        }

        KickPoint mix(const KickPoint& a, const KickPoint& b, float s)
        {
            return { mix(a.mForward, b.mForward, s), mix(a.mSide, b.mSide, s), mix(a.mUp, b.mUp, s) };
        }

        KickPoint scaled(const KickPoint& p, float s)
        {
            return { p.mForward * s, p.mSide * s, p.mUp * s };
        }

        // The point no further from the hip than `reach`.
        KickPoint within(const KickPoint& p, float reach)
        {
            const float length = std::sqrt(p.mForward * p.mForward + p.mSide * p.mSide + p.mUp * p.mUp);
            if (!(length > reach) || !(length > 0.0f))
                return p;
            return scaled(p, reach / length);
        }

        // The knee bends square to the leg's line, to its front (as
        // kickPath's): forward under a hanging leg, down under one trailing.
        AerialLeg legTo(const KickPoint& foot)
        {
            AerialLeg leg;
            leg.mFoot = foot;
            const float line = std::hypot(foot.mForward, foot.mUp);
            if (line > 1e-6f)
            {
                leg.mKneeForward = -foot.mUp / line;
                leg.mKneeUp = foot.mForward / line;
            }
            return leg;
        }

        float legLength(float value)
        {
            return std::max(1e-3f, finiteOr(value, 1.0f));
        }

        // The shapes, in shares of the leg. `own` is the leg's side (-1 the
        // left, 1 the right), `side` the cut's travel; a leg on the side the
        // cut travels to is the one that drives (the knee up, drawn across),
        // the one on the side it comes from trails (thrown out and back).

        // The jump's own tuck, about: what a shape of no amount is.
        KickPoint restFoot(float own)
        {
            return { 0.26f, 0.07f * own, -0.56f };
        }

        // The wind-up's end: the knees up harder, the legs a little toward
        // the side the cut will travel to (against the trunk's coil).
        KickPoint coiledFoot(float own, float side)
        {
            const KickPoint straight{ 0.26f, 0.06f * own, -0.40f };
            const float share = side * own;
            if (share >= 0.0f)
                return mix(straight, { 0.30f, 0.10f * side, -0.38f }, share);
            return mix(straight, { 0.20f, 0.06f * side, -0.42f }, -share);
        }

        // The cut's end: the legs thrown against the cut - the driving knee
        // held up and drawn across, the trailing leg long, out and back. A
        // straight blow (no side) opens both legs back and down.
        KickPoint openFoot(float own, float side)
        {
            const KickPoint straight{ -0.22f, 0.08f * own, -0.78f };
            const float share = side * own;
            if (share >= 0.0f)
                return mix(straight, { 0.30f, -0.10f * side, -0.45f }, share);
            return mix(straight, { -0.25f, -0.38f * side, -0.80f }, -share);
        }

        // The plunge: the heels drawn up behind an arched back, then the
        // legs trailing long behind the fold.
        KickPoint archedFoot(float own)
        {
            return { -0.30f, 0.08f * own, -0.50f };
        }

        KickPoint trailingFoot(float own)
        {
            return { -0.30f, 0.10f * own, -0.84f };
        }

        // The trunk (radians at the full shape).
        constexpr float sCoil = 0.22f; // turned away from the cut in the wind-up
        constexpr float sOpen = 0.30f; // turned into it at the cut's end
        constexpr float sSideBack = 0.06f, sSideFore = 0.12f; // the pitch of a cut across
        constexpr float sArch = 0.26f, sFold = 0.38f; // the plunge's
        // The share of the cut by which the hips, the chest and the legs
        // have arrived.
        constexpr float sHipsArrive = 0.4f, sChestArrive = 0.6f, sLegsArrive = 0.75f;
    }

    float aerialTouchdownWeight(float timeToTouchdown, const AerialFade& fade)
    {
        if (!std::isfinite(timeToTouchdown))
            return 0.0f;
        if (timeToTouchdown < 0.0f)
            return 1.0f;
        const float clear = std::max(0.0f, finiteOr(fade.mClear, 0.25f));
        const float span = std::max(1e-3f, finiteOr(fade.mSpan, 0.15f));
        return smooth((timeToTouchdown - clear) / span);
    }

    float aerialSkillShare(float skill)
    {
        return 0.5f + 0.5f * unit(skill);
    }

    AerialCut aerialCutFromDrag(float dragRight, float dragUp, float verticalSpeed)
    {
        AerialCut cut;
        dragRight = finiteOr(dragRight, 0.0f);
        dragUp = finiteOr(dragUp, 0.0f);
        const float length = std::hypot(dragRight, dragUp);
        if (!(length > 1e-4f))
            return cut;
        cut.mSide = std::clamp(-dragRight / length, -1.0f, 1.0f);
        const float down = std::clamp(dragUp / length, 0.0f, 1.0f);
        cut.mPlunge = down * smooth((-finiteOr(verticalSpeed, 0.0f) - 60.0f) / 200.0f);
        return cut;
    }

    float stepAerialPresence(float presence, bool striking, float dt)
    {
        dt = std::max(0.0f, finiteOr(dt, 0.0f));
        presence = unit(presence);
        return unit(striking ? presence + dt / 0.1f : presence - dt / 0.25f);
    }

    void stepAerialRoute(AerialRoute& route, AerialStage stage, float wind, float cut, const AerialCut& direction,
        bool fresh, float dt)
    {
        dt = std::max(0.0f, finiteOr(dt, 0.0f));
        const auto toward = [&](float value, float target, float up, float down) {
            if (fresh)
                return target;
            return value + std::clamp(target - value, -down * dt, up * dt);
        };
        if (stage == AerialStage::None)
        {
            if (fresh)
                route = {};
            return;
        }
        const float side = std::clamp(finiteOr(direction.mSide, 0.0f), -1.0f, 1.0f);
        const float plunge = unit(direction.mPlunge);
        if (stage == AerialStage::Wind)
        {
            route.mWind = toward(unit(route.mWind), unit(wind), 6.0f, 6.0f);
            route.mCut = toward(unit(route.mCut), 0.0f, 12.0f, 5.0f);
        }
        else
        {
            // A cut with no wind-up before it (a snap from the guard) is
            // read as wound up: it opens from the coil.
            if (fresh)
                route.mWind = 1.0f;
            route.mCut = toward(unit(route.mCut), unit(cut), 12.0f, 5.0f);
        }
        route.mDirection.mSide = toward(std::clamp(finiteOr(route.mDirection.mSide, 0.0f), -1.0f, 1.0f), side, 6.0f, 6.0f);
        route.mDirection.mPlunge = toward(unit(route.mDirection.mPlunge), plunge, 6.0f, 6.0f);
    }

    AerialStrikeSample aerialStrike(const AerialStrikeInput& in)
    {
        AerialStrikeSample out;
        const float leg = legLength(in.mLegLength);
        const float side = std::clamp(finiteOr(in.mDirection.mSide, 0.0f), -1.0f, 1.0f);
        const float plunge = unit(in.mDirection.mPlunge);
        const float amount = unit(aerialSkillShare(in.mSkill) * std::clamp(finiteOr(in.mAmount, 1.0f), 0.0f, 2.0f));
        const float wind = smooth(in.mWind);
        const float cut = unit(in.mCut);
        const float legsCut = smooth(cut / sLegsArrive);
        for (std::size_t i = 0; i < 2; ++i)
        {
            const float own = i == 0 ? -1.0f : 1.0f;
            const KickPoint rest = restFoot(own);
            const KickPoint coiled = mix(coiledFoot(own, side), archedFoot(own), plunge);
            const KickPoint open = mix(openFoot(own, side), trailingFoot(own), plunge);
            const KickPoint shape = mix(mix(rest, coiled, wind), open, legsCut);
            out.mLegs[i] = legTo(within(scaled(mix(rest, shape, amount), leg), 0.97f * leg));
        }
        // The trunk: away from the cut, then into it - the hips first.
        const float across = 1.0f - 0.5f * plunge;
        const auto turn = [&](float arrive) { return side * across * (-sCoil * wind + (sCoil + sOpen) * smooth(cut / arrive)); };
        out.mTwist = amount * turn(sChestArrive);
        out.mTwistLead = amount * turn(sHipsArrive);
        const float chestCut = smooth(cut / sChestArrive);
        const float back = mix(sSideBack, sArch, plunge), fore = mix(sSideFore, sFold, plunge);
        out.mPitch = amount * (-back * wind + (back + fore) * chestCut);
        if (in.mAirborne)
            out.mWeight = unit(in.mPresence) * aerialTouchdownWeight(in.mTimeToTouchdown, in.mFade)
                * smooth(finiteOr(in.mAirTime, 0.0f) / std::max(1e-3f, finiteOr(in.mFade.mAirIn, 0.1f)));
        return out;
    }

    namespace
    {
        struct KickTimes
        {
            float mChamber, mStrike, mRecover;
        };

        KickTimes kickTimes(const AerialKickInput& in)
        {
            return { std::max(0.02f, finiteOr(in.mChamber, 0.12f)), std::max(0.02f, finiteOr(in.mStrike, 0.14f)),
                std::max(0.02f, finiteOr(in.mRecover, 0.26f)) };
        }

        // The share of the recover from which the legs are the jump's again.
        constexpr float sKickRelease = 0.5f;
        // The trunk's lean back (radians at Acrobatics 1): in the chamber,
        // and with the leg out.
        constexpr float sKickChamberLean = 0.10f, sKickLean = 0.26f;
    }

    float aerialKickDuration(const AerialKickInput& input)
    {
        const KickTimes t = kickTimes(input);
        return t.mChamber + t.mStrike + t.mRecover;
    }

    KickPathInput aerialKickPathInput(const AerialKickInput& input)
    {
        const KickTimes t = kickTimes(input);
        const float leg = legLength(input.mLegLength);
        KickPathInput path;
        path.mChamber = t.mChamber;
        path.mStrike = t.mStrike;
        path.mRecover = t.mRecover;
        path.mLegLength = leg;
        path.mStart = input.mStart;
        path.mAim = input.mAim;
        // Back to a bent leg under the hip, ready to come down.
        path.mLanding = { 0.12f * leg, 0.0f, -0.72f * leg };
        path.mShape.mLoad = 0.0f; // nothing to stand on: the knee comes up at once
        path.mShape.mRelease = sKickRelease;
        return path;
    }

    bool aerialKickHasTime(const AerialKickInput& input)
    {
        if (!input.mAirborne || !std::isfinite(input.mTimeToTouchdown))
            return false;
        if (input.mTimeToTouchdown < 0.0f)
            return true;
        const KickTimes t = kickTimes(input);
        return input.mTimeToTouchdown >= std::max(0.0f, finiteOr(input.mFade.mClear, 0.25f)) + t.mChamber + t.mStrike;
    }

    float stepAerialKickTime(const AerialKickInput& input, float time, float dt, bool landed, bool hold)
    {
        time = std::max(0.0f, finiteOr(time, 0.0f));
        const float next = time + std::max(0.0f, finiteOr(dt, 0.0f));
        if (!hold || landed || !input.mAirborne)
            return next;
        const KickTimes t = kickTimes(input);
        const float out = t.mChamber + t.mStrike;
        return time > out ? next : std::min(next, out);
    }

    AerialKickSample aerialKick(const AerialKickInput& input, float time)
    {
        const KickTimes t = kickTimes(input);
        const float leg = legLength(input.mLegLength);
        const KickPathInput path = aerialKickPathInput(input);
        const KickPathSample kick = kickPath(path, time);
        time = std::max(0.0f, finiteOr(time, 0.0f));
        const float share = aerialSkillShare(input.mSkill);
        const float fade = input.mAirborne ? aerialTouchdownWeight(input.mTimeToTouchdown, input.mFade) : 0.0f;

        AerialKickSample out;
        out.mPhase = kick.mPhase;
        out.mKick.mFoot = kick.mFoot;
        out.mKick.mKneeForward = kick.mKneeForward;
        out.mKick.mKneeUp = kick.mKneeUp;
        out.mKickWeight = kick.mWeight * fade;
        // The other leg: from hanging bent to the heel drawn up under the
        // seat, by the skill.
        const KickPoint hang{ 0.10f, 0.05f, -0.70f }, tucked{ -0.08f, 0.05f, -0.48f };
        out.mTuck = legTo(within(scaled(mix(hang, tucked, share), leg), 0.97f * leg));
        out.mTuckWeight = smooth(time / t.mChamber) * kick.mWeight * fade;
        // The trunk leans back from the leg: a little as the knee comes up,
        // all of it as the foot arrives, and upright again as the leg is
        // drawn back.
        float lean = 0.0f;
        if (time < t.mChamber)
            lean = sKickChamberLean * smooth(time / t.mChamber);
        else if (time < t.mChamber + t.mStrike)
            lean = mix(sKickChamberLean, sKickLean,
                smooth((time - t.mChamber) / t.mStrike / std::clamp(finiteOr(path.mShape.mArrive, 0.8f), 0.05f, 0.95f)));
        else if (time < t.mChamber + t.mStrike + t.mRecover)
            lean = sKickLean * (1.0f - smooth((time - t.mChamber - t.mStrike) / t.mRecover / sKickRelease));
        out.mPitch = -lean * share * fade;
        return out;
    }
}
