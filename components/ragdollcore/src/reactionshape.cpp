#include <ragdollcore/reactionshape.hpp>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numbers>

namespace RagdollCore
{
    namespace
    {
        constexpr float sDegrees = 180.0f / std::numbers::pi_v<float>;

        JPH::Vec3 flat(JPH::Vec3Arg v)
        {
            return JPH::Vec3(v.GetX(), v.GetY(), 0.0f);
        }

        // The angle of `v` from the vertical toward `axis`, in the vertical
        // plane through `axis` (radians).
        float tiltToward(JPH::Vec3Arg v, JPH::Vec3Arg axis)
        {
            return std::atan2(v.Dot(axis), v.GetZ());
        }

        float wrapDegrees(float radians)
        {
            constexpr float pi = std::numbers::pi_v<float>;
            while (radians > pi)
                radians -= 2.0f * pi;
            while (radians < -pi)
                radians += 2.0f * pi;
            return radians * sDegrees;
        }

        float elevation(JPH::Vec3Arg v)
        {
            const float length = v.Length();
            return length > 1e-6f ? std::asin(std::clamp(v.GetZ() / length, -1.0f, 1.0f)) : 0.0f;
        }

        JPH::Vec3 hipOffset(const ShapeFrame& f)
        {
            const JPH::RVec3 middle = (f.mFoot[0] + f.mFoot[1]) * 0.5f;
            return flat(JPH::Vec3(f.mPelvis - middle));
        }

        void writeNumber(std::ostream& out, float value)
        {
            out << (std::isfinite(value) ? value : 0.0f);
        }
    }

    ShapeSample measureReactionShape(const ShapeFrame& start, const ShapeFrame& now, JPH::Vec3Arg blow)
    {
        const JPH::Vec3 along = flat(blow).NormalizedOr(JPH::Vec3::sAxisY());
        const JPH::Vec3 across = JPH::Vec3::sAxisZ().Cross(along);
        ShapeSample s;

        const JPH::Vec3 spine0(start.mChest - start.mPelvis), spine(now.mChest - now.mPelvis);
        s.mSpineAlong = wrapDegrees(tiltToward(spine, along) - tiltToward(spine0, along));
        s.mSpineAcross = wrapDegrees(tiltToward(spine, across) - tiltToward(spine0, across));

        const JPH::Vec3 hip = hipOffset(now) - hipOffset(start);
        s.mHipAlong = hip.Dot(along);
        s.mHipAcross = hip.Dot(across);

        // Each body's up axis: the body-fixed axis that pointed up at t = 0.
        const JPH::Vec3 up = JPH::Vec3::sAxisZ();
        const JPH::Vec3 headUp = now.mHeadRotation * (start.mHeadRotation.Conjugated() * up);
        const JPH::Vec3 chestUp = now.mChestRotation * (start.mChestRotation.Conjugated() * up);
        s.mHeadLag = std::acos(std::clamp(headUp.NormalizedOr(up).Dot(chestUp.NormalizedOr(up)), -1.0f, 1.0f)) * sDegrees;

        for (std::size_t side = 0; side < 2; ++side)
            s.mArmRise[side] = (elevation(JPH::Vec3(now.mElbow[side] - now.mShoulder[side]))
                                   - elevation(JPH::Vec3(start.mElbow[side] - start.mShoulder[side])))
                * sDegrees;
        return s;
    }

    ShapeWait classifyShapeWait(bool catching, bool bracing, bool footInAir, bool planStepped)
    {
        if (catching)
            return ShapeWait::Catch;
        if (bracing)
            return ShapeWait::Brace;
        if (footInAir)
            return ShapeWait::Swing;
        if (!planStepped)
            return ShapeWait::NoPlan;
        return ShapeWait::Gate;
    }

    const char* shapeWaitName(ShapeWait wait)
    {
        switch (wait)
        {
            case ShapeWait::Catch: return "catch";
            case ShapeWait::Brace: return "brace";
            case ShapeWait::Swing: return "swing";
            case ShapeWait::NoPlan: return "noplan";
            case ShapeWait::Gate: return "gate";
            default: return "?";
        }
    }

    void ReactionShapeTrace::begin(const ShapeFrame& start, JPH::Vec3Arg blow)
    {
        *this = ReactionShapeTrace{};
        mActive = true;
        mStart = start;
        mBlow = flat(blow).NormalizedOr(JPH::Vec3::sAxisY());
    }

    std::optional<std::size_t> ReactionShapeTrace::advance(float dt)
    {
        if (!mActive)
            return std::nullopt;
        mAge += std::max(0.0f, dt);
        for (std::size_t i = 0; i < sSampleTimes.size(); ++i)
            if (!mTaken[i] && mAge >= sSampleTimes[i] - 1e-4f)
                return i;
        return std::nullopt;
    }

    void ReactionShapeTrace::sample(std::size_t index, const ShapeFrame& now, const char* ownerLeft, const char* ownerRight)
    {
        if (!mActive || index >= sSampleTimes.size())
            return;
        mSamples[index] = measureReactionShape(mStart, now, mBlow);
        mOwners[index] = { ownerLeft, ownerRight };
        mTaken[index] = true;
    }

    void ReactionShapeTrace::observeLegs(bool planActive, std::optional<int> issuedFoot,
        const std::array<bool, 2>& swinging, ShapeWait wait, float dt)
    {
        if (!mActive)
            return;
        mPlanSeen = mPlanSeen || planActive;
        if (issuedFoot && !mFootOff && (*issuedFoot == 0 || *issuedFoot == 1))
        {
            mFootOff = mAge;
            mStepFoot = *issuedFoot;
            mStepSwung = swinging[*issuedFoot];
            return;
        }
        if (mStepFoot && !mFootDown)
        {
            if (swinging[*mStepFoot])
                mStepSwung = true;
            else if (mStepSwung)
                mFootDown = mAge;
        }
        if (planActive && !mFootOff)
            mWait[static_cast<std::size_t>(wait)] += std::max(0.0f, dt);
    }

    void ReactionShapeTrace::write(std::ostream& out, std::optional<float> cut) const
    {
        const auto flags = out.flags();
        const auto precision = out.precision();
        out << std::fixed << std::setprecision(1);
        for (std::size_t i = 0; i < sSampleTimes.size(); ++i)
        {
            out << (i ? " t=" : "t=") << sSampleTimes[i];
            if (!mTaken[i])
            {
                out << " spine=- hip=- head=- arm_l=- arm_r=-";
                continue;
            }
            const ShapeSample& s = mSamples[i];
            out << " spine=";
            writeNumber(out, s.mSpineAlong);
            out << ',';
            writeNumber(out, s.mSpineAcross);
            out << " hip=";
            writeNumber(out, s.mHipAlong);
            out << ',';
            writeNumber(out, s.mHipAcross);
            out << " head=";
            writeNumber(out, s.mHeadLag);
            for (std::size_t side = 0; side < 2; ++side)
            {
                out << (side == 0 ? " arm_l=" : " arm_r=");
                writeNumber(out, s.mArmRise[side]);
                out << ',' << (mOwners[i][side] ? mOwners[i][side] : "-");
            }
        }
        out << std::setprecision(2) << " plan=" << (mPlanSeen ? 1 : 0) << " step=";
        if (mFootOff)
            out << *mFootOff;
        else
            out << '-';
        out << " down=";
        if (mFootDown)
            out << *mFootDown;
        else
            out << '-';
        out << " wait=";
        for (std::size_t w = 0; w < mWait.size(); ++w)
            out << (w ? "," : "") << shapeWaitName(static_cast<ShapeWait>(w)) << ':' << mWait[w];
        out << " cut=";
        if (cut)
            out << *cut;
        else
            out << '-';
        out.flags(flags);
        out.precision(precision);
    }
}
