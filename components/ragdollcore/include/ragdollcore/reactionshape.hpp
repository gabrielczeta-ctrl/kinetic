#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_REACTIONSHAPE_H
#define OPENMW_COMPONENTS_RAGDOLLCORE_REACTIONSHAPE_H

// Round 4 (hit reactions), the shape of a reaction in the play log: one
// RAGDOLL_RXN2_SHAPE line per blow on a powered body, 0.7 s after it, so a
// play session reports what the reaction bench reports. The measures are the
// ones in build/overnight/ROUND4.md "Definitions", relative to the pose at the
// step the blow lands (t = 0). "Along" is the blow's horizontal direction,
// "across" 90 degrees to its left (up x along).
//
// - Spine bend: the pelvis-to-chest (spine2) line against that line at t = 0,
//   in degrees, split by the two vertical planes: along (positive = the top
//   went the way the blow travels) and across.
// - Hip shift: the pelvis's horizontal travel relative to the midpoint of the
//   two feet, in units, along and across.
// - Head lag: the angle in degrees between the head's up axis and the
//   chest's up axis, minus its value at t = 0. Each body's up axis is the
//   body-fixed axis that pointed world up at t = 0, so the value at t = 0 is
//   zero and the lag is the head's tilt against the chest since the blow.
// - Arm rise, per arm: the change in elevation in degrees of the
//   shoulder-to-elbow line above the horizontal.
//
// The trace also keeps the first stagger step after the blow (foot-off: the
// step issued; foot-down: that foot's swing ended) and, until that step, why
// no step was taken, one physics step at a time (ShapeWait).
//
// OPENMW_RAGDOLL_RXN2_SHAPE (on; 0 = no line).

#include <Jolt/Jolt.h>
#include <Jolt/Math/Quat.h>
#include <Jolt/Math/Real.h>
#include <Jolt/Math/Vec3.h>

#include <array>
#include <optional>
#include <ostream>

namespace RagdollCore
{
    // The bodies the measures read, in world space.
    struct ShapeFrame
    {
        JPH::RVec3 mPelvis = JPH::RVec3::sZero();
        JPH::RVec3 mChest = JPH::RVec3::sZero(); // spine2
        std::array<JPH::RVec3, 2> mFoot{ JPH::RVec3::sZero(), JPH::RVec3::sZero() }; // [0] left, [1] right
        JPH::Quat mHeadRotation = JPH::Quat::sIdentity();
        JPH::Quat mChestRotation = JPH::Quat::sIdentity();
        std::array<JPH::RVec3, 2> mShoulder{ JPH::RVec3::sZero(), JPH::RVec3::sZero() };
        std::array<JPH::RVec3, 2> mElbow{ JPH::RVec3::sZero(), JPH::RVec3::sZero() };
    };

    struct ShapeSample
    {
        float mSpineAlong = 0.0f, mSpineAcross = 0.0f; // degrees
        float mHipAlong = 0.0f, mHipAcross = 0.0f; // units
        float mHeadLag = 0.0f; // degrees
        std::array<float, 2> mArmRise{ 0.0f, 0.0f }; // degrees, [0] left
    };

    // The measures at `now` against `start`. `blow`: the blow's direction
    // (its horizontal part is used; none: the world's +Y).
    ShapeSample measureReactionShape(const ShapeFrame& start, const ShapeFrame& now, JPH::Vec3Arg blow);

    // Why the first step had not been taken, in the order the legs decide:
    // the stumble catch owns the feet; the legs are in their bracing route
    // (the plan is not stepped); a foot is in the air (the plan waits for it
    // to land); the plan was not stepped for another reason (the legs held
    // on the clip, Footfall not run); the plan ran with both feet down and
    // gave no step (its own gate: the 0.03 s after a landing).
    enum class ShapeWait
    {
        Catch,
        Brace,
        Swing,
        NoPlan,
        Gate,
        Count
    };
    ShapeWait classifyShapeWait(bool catching, bool bracing, bool footInAir, bool planStepped);
    const char* shapeWaitName(ShapeWait wait);

    class ReactionShapeTrace
    {
    public:
        static constexpr std::array<float, 3> sSampleTimes{ 0.1f, 0.3f, 0.7f };

        void begin(const ShapeFrame& start, JPH::Vec3Arg blow);
        bool active() const { return mActive; }
        float age() const { return mAge; }

        // A physics step passed. Returns the sample due now (its index in
        // sSampleTimes), if any: the caller passes the frame to sample().
        std::optional<std::size_t> advance(float dt);
        void sample(std::size_t index, const ShapeFrame& now, const char* ownerLeft, const char* ownerRight);
        // The 0.7 s sample is in: the line is due.
        bool complete() const { return mActive && mTaken[sSampleTimes.size() - 1]; }

        // The legs this step (after advance): a stagger plan runs, the first
        // step was issued (`issuedFoot`), the feet in the air, and (while no
        // step yet) the wait's cause.
        void observeLegs(bool planActive, std::optional<int> issuedFoot, const std::array<bool, 2>& swinging,
            ShapeWait wait, float dt);

        // The fields after the actor and blow: "t=0.1 spine=.. hip=.. head=..
        // arm_l=rise,owner arm_r=rise,owner ... plan=.. step=.. down=..
        // wait=swing:..,brace:..,catch:..,noplan:..,gate:.. cut=..". A field
        // not reached reads "-". `cut`: the age a newer blow cut the line at.
        void write(std::ostream& out, std::optional<float> cut = std::nullopt) const;
        void end() { mActive = false; }

        const ShapeSample& sampleAt(std::size_t index) const { return mSamples[index]; }
        bool taken(std::size_t index) const { return mTaken[index]; }
        std::optional<float> footOff() const { return mFootOff; }
        std::optional<float> footDown() const { return mFootDown; }
        float waited(ShapeWait wait) const { return mWait[static_cast<std::size_t>(wait)]; }
        bool planSeen() const { return mPlanSeen; }

    private:
        bool mActive = false;
        float mAge = 0.0f;
        ShapeFrame mStart;
        JPH::Vec3 mBlow = JPH::Vec3::sAxisY();
        std::array<ShapeSample, 3> mSamples{};
        std::array<bool, 3> mTaken{ false, false, false };
        std::array<std::array<const char*, 2>, 3> mOwners{};
        bool mPlanSeen = false;
        std::optional<int> mStepFoot;
        bool mStepSwung = false;
        std::optional<float> mFootOff, mFootDown;
        std::array<float, static_cast<std::size_t>(ShapeWait::Count)> mWait{};
    };
}

#endif
