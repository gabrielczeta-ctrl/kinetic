#include <ragdollcore/capsulefollow.hpp>

#include <ragdollcore/tuning.hpp>

#include <algorithm>
#include <cmath>

namespace RagdollCore
{
    namespace
    {
        JPH::Vec3 flat(JPH::RVec3Arg a, JPH::RVec3Arg b)
        {
            return JPH::Vec3(static_cast<float>(a.GetX() - b.GetX()), static_cast<float>(a.GetY() - b.GetY()), 0.0f);
        }

        bool finite(JPH::RVec3Arg p)
        {
            return std::isfinite(p.GetX()) && std::isfinite(p.GetY()) && std::isfinite(p.GetZ());
        }
    }

    CapsuleFollowResult followCapsule(const CapsuleFollowInput& in, const CapsuleFollowSettings& settings)
    {
        CapsuleFollowResult r;
        r.mPlaced = in.mCapsule;
        r.mTarget = in.mCapsule;
        if (!finite(in.mCapsule) || !finite(in.mCom) || !finite(in.mFeet[0]) || !finite(in.mFeet[1]))
            return r;
        // The support centre: the feet in contact (both: their middle). No
        // foot down (a stride's flight, a hop): the centre of mass itself.
        const int down = (in.mContact[0] ? 1 : 0) + (in.mContact[1] ? 1 : 0);
        r.mSupported = down > 0;
        r.mSupport = down == 2 ? (in.mFeet[0] + in.mFeet[1]) * 0.5
            : in.mContact[0]   ? in.mFeet[0]
            : in.mContact[1]   ? in.mFeet[1]
                               : in.mCom;
        // Toward the centre of mass, at most the reach from the support.
        JPH::Vec3 toward = flat(in.mCom, r.mSupport) * std::clamp(settings.mComWeight, 0.0f, 1.0f);
        const float reach = std::max(0.0f, settings.mSupportReach);
        if (r.mSupported && toward.Length() > reach)
            toward = toward.Normalized() * reach;
        // Less the clip's own offset of that point from the capsule.
        const JPH::Vec3 clip = std::isfinite(in.mClipOffset.GetX()) && std::isfinite(in.mClipOffset.GetY())
            ? JPH::Vec3(in.mClipOffset.GetX(), in.mClipOffset.GetY(), 0.0f)
            : JPH::Vec3::sZero();
        r.mTarget = JPH::RVec3(r.mSupport.GetX() + toward.GetX() - clip.GetX(),
            r.mSupport.GetY() + toward.GetY() - clip.GetY(), in.mCapsule.GetZ());
        // Eased, then capped at the body's speed plus the margin.
        JPH::Vec3 move = flat(r.mTarget, in.mCapsule);
        if (!in.mMoving && settings.mRestDeadband > 0.0f)
        {
            const float length = move.Length();
            move = length > settings.mRestDeadband ? move * ((length - settings.mRestDeadband) / length)
                                                   : JPH::Vec3::sZero();
        }
        if (settings.mSmoothing > 0.0f && in.mDt > 0.0f)
        {
            const float alpha = std::clamp(in.mDt / settings.mSmoothing, 0.0f, 1.0f);
            // Velocity feed-forward: smooth only the residual error relative to
            // the body's steady travel so 1st-order smoothing eliminates step
            // jitter without building up an unbounded mSmoothing * speed lag.
            const JPH::Vec3 ff = (in.mMoving && std::isfinite(in.mBodyVelocity.GetX())
                                     && std::isfinite(in.mBodyVelocity.GetY()))
                ? JPH::Vec3(in.mBodyVelocity.GetX() * in.mDt, in.mBodyVelocity.GetY() * in.mDt, 0.0f)
                : JPH::Vec3::sZero();
            const float ffLenSq = ff.LengthSq();
            const float ffDot = move.Dot(ff);
            if (ffLenSq > 1e-6f && ffDot > 0.0f)
            {
                const JPH::Vec3 ffApplied = ff * std::min(1.0f, ffDot / ffLenSq);
                move = ffApplied + (move - ffApplied) * alpha;
            }
            else
                move *= alpha;
        }
        if (settings.mFollowCap > 0.0f && in.mDt > 0.0f)
        {
            const float most = (std::max(0.0f, in.mBodySpeed) + settings.mFollowCap) * in.mDt;
            const float length = move.Length();
            if (length > most && length > 0.0f)
            {
                move *= most / length;
                r.mCapped = true;
            }
        }
        r.mPlaced = JPH::RVec3(in.mCapsule.GetX() + move.GetX(), in.mCapsule.GetY() + move.GetY(), in.mCapsule.GetZ());
        r.mGap = flat(in.mCom, r.mPlaced).Length();
        return r;
    }

    JPH::RVec3 leadRootTarget(
        JPH::RVec3Arg previous, JPH::RVec3Arg pelvis, JPH::Vec3Arg desiredVelocity, float lead, float dt)
    {
        if (!finite(previous) || !std::isfinite(desiredVelocity.GetX()) || !std::isfinite(desiredVelocity.GetY())
            || !(dt > 0.0f))
            return JPH::RVec3(pelvis);
        JPH::RVec3 next(previous.GetX() + desiredVelocity.GetX() * dt, previous.GetY() + desiredVelocity.GetY() * dt,
            pelvis.GetZ());
        const JPH::Vec3 ahead = flat(next, pelvis);
        const float most = std::max(0.0f, lead);
        if (ahead.Length() > most)
        {
            const JPH::Vec3 kept = ahead.Length() > 0.0f ? ahead * (most / ahead.Length()) : JPH::Vec3::sZero();
            next = JPH::RVec3(pelvis.GetX() + kept.GetX(), pelvis.GetY() + kept.GetY(), pelvis.GetZ());
        }
        return next;
    }

    CapsuleFollowSettings capsuleFollowSettings()
    {
        return capsuleFollowSettings("OPENMW_RAGDOLL_CAPSULE4", CapsuleFollowSettings{});
    }

    CapsuleFollowSettings capsuleFollowPlayerDefaults()
    {
        CapsuleFollowSettings s;
        s.mSupportReach = 45.0f;
        s.mFollowCap = 650.0f;
        s.mRootLead = 16.0f;
        s.mRestDeadband = 2.0f;
        return s;
    }

    CapsuleFollowSettings capsuleFollowPlayerSettings()
    {
        return capsuleFollowSettings("OPENMW_RAGDOLL_CAPSULE4_PLAYER", capsuleFollowPlayerDefaults());
    }

    CapsuleFollowSettings capsuleFollowSettings(const char* name, const CapsuleFollowSettings& base)
    {
        CapsuleFollowSettings s = base;
        std::array<float, 6> v{ s.mComWeight, s.mSupportReach, s.mFollowCap, s.mSmoothing, s.mRootLead,
            s.mRestDeadband };
        tuningList(name, v);
        s.mComWeight = std::clamp(v[0], 0.0f, 1.0f);
        s.mSupportReach = std::max(0.0f, v[1]);
        s.mFollowCap = std::max(0.0f, v[2]);
        s.mSmoothing = std::max(0.0f, v[3]);
        s.mRootLead = std::max(0.0f, v[4]);
        s.mRestDeadband = std::max(0.0f, v[5]);
        return s;
    }
}
