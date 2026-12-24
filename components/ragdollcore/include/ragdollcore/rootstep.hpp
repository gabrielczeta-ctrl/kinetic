#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_ROOTSTEP_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_ROOTSTEP_HPP

#include <ragdollcore/roothold.hpp>
#include <ragdollcore/rootstrength.hpp>
#include <ragdollcore/roottarget.hpp>

#include <array>
#include <optional>

namespace RagdollCore
{
    // One physics step of the soft root's hold, in one place.
    //
    // roothold.hpp says when the root lets a body go and takes it back, and
    // rootstrength.hpp how hard it holds. Each is a pure function; the order
    // they run in was written out in the engine's root update, between its
    // own measuring and applying, where no test reached it. stepRootHold()
    // is that order:
    //
    //   1. the retake: is this a mode the held root drives, does a recovery
    //      own it, has a body physics owned earned the root back
    //   2. on a soft root:
    //      the strength a hit took grows back
    //      the root's strength and horizontal hold, from their named terms
    //      the topple and the rehold
    //   3. whether the held root owns the body this step
    //
    // The caller is a RootStepPort: it measures the body when a stage asks
    // and applies what the stage decided. Measurements are asked for at the
    // point of use, because what one stage stores is what the next one reads.
    //
    // Pure: no engine types.

    struct RootHitRecovery
    {
        float mStrength = 1.0f; // the strength the hit rules leave, 0-1
        float mPerSecond = 0.0f; // how fast it grows back
        float mWeaponControl = 1.0f; // the fighter's control, 0-1
        float mRecoverySkill = 0.0f; // the share of the rate lost at no control
    };

    class RootStepPort
    {
    public:
        virtual ~RootStepPort() = default;

        // The body as the hold rules read it, and their state as it stands
        // now. Asked before the retake, before the topple and before the
        // final verdict.
        virtual void measureHold(RootHoldInput& in, RootHoldState& state) = 0;
        // The retake ran: keep `state`.
        virtual void retakeDecided(const RootRetake& /*retake*/, const RootHoldState& /*state*/) {}
        // A hit suppresses the powered body and does not itself hold the root.
        virtual bool interrupted() { return false; }
        // The root is the soft root (stage 2 runs).
        virtual bool softRoot() { return false; }

        // The hit's hold on the strength, and the strength once recovered.
        virtual void measureHitRecovery(RootHitRecovery& /*in*/) {}
        virtual void hitRecovered(float /*strength*/) {}
        // The body as the strength's terms read it, and their state. What
        // the caller steps between the hit recovery and the strength (its
        // own reactions to the retake) it steps here.
        virtual void measureStrength(
            const RootRetake& /*retake*/, float /*dt*/, RootStrengthInput& /*in*/, RootStrengthState& /*state*/)
        {
        }
        // The strength ran: keep `state` and set the root's springs.
        virtual void strengthDecided(
            const RootStrength& /*strength*/, const RootStrengthState& /*state*/, const RootRetake& /*retake*/, float /*dt*/)
        {
        }
        // The topple ran: keep `state`; a rehold restarts the strength's ramp.
        virtual void toppleDecided(const ToppleEvents& /*events*/, const RootHoldState& /*state*/) {}
    };

    struct RootStepResult
    {
        RootRetake mRetake;
        bool mInterrupted = false;
        bool mSoftRoot = false;
        // Set on a soft root.
        std::optional<RootStrength> mStrength;
        ToppleEvents mTopple;
        // The held root owns the body this step (rootHeld).
        bool mHeld = false;
    };

    // `routeMatches`: the profile's locomotion route is the held root's;
    // `powered`: the body is powered.
    RootStepResult stepRootHold(RootStepPort& port, const RootHoldSettings& hold, const RootStrengthSettings& strength,
        bool routeMatches, bool powered, float dt);

    // ---- Where a held root goes ------------------------------------------------
    //
    // The second half of the root's step, for a root that stepRootHold left
    // held: where it holds the pelvis, how much of the weight it carries and
    // through which feet, and how that target follows the capsule.
    // roottarget.hpp has each rule; stepRootTarget() is their order:
    //
    //   1. the drops: the settle nudge, and the blow's recoil eased back
    //   2. the pelvis offset: the clip's, its rise capped, the run's bob
    //      flattened
    //   3. the target: actor + offset - drops + recoil, then the jump's crouch
    //   4. on a soft root, against that target:
    //      the weight the root carries
    //      the feet it goes down through
    //      the anchor's give under a shove
    //   5. on a soft root: the target follows the capsule with inertia
    //   6. on a soft root: the caller's jump and landing
    //   7. on a soft root: the stop is absorbed, the swing's weight shift added
    //
    // The give (4) is measured against the target before it follows (5): the
    // capsule is carried to where the pelvis was pushed, not to where the
    // follower lags.

    struct RootTargetSettings
    {
        SupportDropSettings mSupportDrop;
        RootRecoilSettings mRecoil;
        float mRiseRate = 90.0f; // capRootRise
        RunBobSettings mBob;
        RootSupportSettings mSupport;
        FootRouteSettings mRoute;
        // rootYieldVelocity
        float mYieldDeadZone = 0.0f;
        float mYieldGain = 0.0f;
        float mYieldMaximumSpeed = 0.0f;
        float mInertia = 0.0f; // followRootTarget's acceleration cap
        StopAbsorbSettings mStop;
    };

    struct RootGroundInput
    {
        bool mSupported = false; // a foot is down
        bool mStill = false; // no travel is asked
        bool mOnGround = false;
    };

    struct RootOffsetInput
    {
        JPH::Vec3 mOffset = JPH::Vec3::sZero(); // the clip's pelvis from the actor, actor-rotated
        JPH::Vec3 mRequest = JPH::Vec3::sZero(); // the travel asked, horizontal
        bool mFootfall = false; // Footfall drives the legs
    };

    class RootTargetPort
    {
    public:
        virtual ~RootTargetPort() = default;

        // 1. The ground under the body and the settle drop as it stands.
        virtual void measureGround(RootGroundInput& in, float& drop) = 0;
        virtual void supportDropDecided(float /*drop*/) {}
        virtual void measureRecoil(RootRecoilState& /*state*/) {}
        virtual void recoilDecided(const RootRecoilState& /*state*/) {}

        // 2. The clip's pelvis offset, and the rise cap's and the bob's state.
        virtual void measureOffset(RootOffsetInput& in, std::optional<float>& rise, RunBobState& bob) = 0;
        virtual void offsetDecided(
            JPH::Vec3Arg /*offset*/, const std::optional<float>& /*rise*/, const RunBobState& /*bob*/)
        {
        }

        // 3. `in` holds the offset, the settle drop and the recoil: set the
        // actor and the teeter, and add the caller's own drops to mDrop.
        virtual void measureTarget(RootTargetInput& in) = 0;
        virtual void measureJumpCrouch(JumpCrouchState& /*state*/) {}
        virtual void jumpCrouchDecided(const JumpCrouchState& /*state*/) {}
        // The offset and the target, crouched, before anything follows it.
        virtual void targetPlanned(JPH::Vec3Arg /*offset*/, JPH::RVec3Arg /*target*/) {}

        // The root is the soft root (stages 4 to 7 run).
        virtual bool softRoot() { return false; }
        // It is not: the foot routing's state starts over.
        virtual void feetUnrouted() {}

        // 4.
        virtual void measureSupport(RootSupportInput& /*in*/, RootSupportState& /*state*/) {}
        virtual void supportDecided(float /*support*/, const RootSupportState& /*state*/) {}
        virtual void measureFeet(FootRouteInput& /*in*/, FootRouteState& /*state*/) {}
        virtual void feetRouted(const std::array<bool, 2>& /*routed*/, const FootRouteState& /*state*/) {}
        virtual JPH::RVec3 measurePelvis() { return JPH::RVec3::sZero(); }
        virtual void yieldDecided(JPH::Vec3Arg /*velocity*/) {}

        // 5.
        virtual void measureFollower(RootFollowerState& /*state*/) {}
        virtual void followed(const RootFollowerState& /*state*/) {}

        // 6. The caller's jump window, launch and landing.
        virtual void stepJump(float /*dt*/) {}

        // 7. `in` holds the followed target: set the rest.
        virtual void measureStop(StopAbsorbInput& /*in*/, StopAbsorbState& /*state*/) {}
        virtual void stopAbsorbed(const StopAbsorbState& /*state*/) {}
        // The weight a big swing shifts (added last).
        virtual JPH::Vec3 swingShift() { return JPH::Vec3::sZero(); }
        // The soft root's target this step.
        virtual void softTargetDecided(JPH::RVec3Arg /*target*/) {}
    };

    struct RootTargetResult
    {
        JPH::Vec3 mOffset = JPH::Vec3::sZero(); // the pelvis offset used
        JPH::RVec3 mPlanned = JPH::RVec3::sZero(); // the target before it follows
        JPH::RVec3 mTarget = JPH::RVec3::sZero(); // where the root goes this step
        bool mSoftRoot = false;
        // Set on a soft root.
        float mSupport = 1.0f;
        std::array<bool, 2> mRouted{};
        JPH::Vec3 mYield = JPH::Vec3::sZero();
    };

    RootTargetResult stepRootTarget(RootTargetPort& port, const RootTargetSettings& settings, float dt);
    // ---- The feet's grip ---------------------------------------------------------
    //
    // Before the root's target, on a held root: the feet's friction against
    // the floor (roottarget.hpp has each rule). stepFootGrip() is their order:
    //
    //   1. the clip's feet tracked (their world position and blended velocity)
    //   2. if the swing friction is on (OPENMW_RAGDOLL_SWING_FOOT_FRICTION):
    //      each clip foot's scuff friction, sampled when the clip moves
    //      each foot's grip: pinned, swinging or the clip's
    //      the STEP-01 step hold on the feet that are down

    struct FootGripStepSettings
    {
        bool mSwingFriction = true;
        SwingFrictionSettings mSwing;
        FootGripSettings mGrip;
        float mStepHoldGrip = 0.9f; // STEP-01's grip
    };

    class FootGripPort
    {
    public:
        virtual ~FootGripPort() = default;

        // Both feet have bodies (nothing runs otherwise).
        virtual bool feetKnown() = 0;
        // 1. The clip's feet in the world (unset when the pose lacks them)
        // and the tracking as it stands.
        virtual void measureClipFeet(
            std::optional<JPH::RVec3>& left, std::optional<JPH::RVec3>& right, ClipFeetState& state)
            = 0;
        virtual void clipFeetTracked(const ClipFeetState& /*state*/) {}

        // 2. Each clip foot in the clip pose (unset: no friction change, the
        // sample is kept), the samples, the actor's velocity and rotation.
        virtual void measureSwing(std::array<std::optional<JPH::Vec3>, 2>& /*clip*/,
            std::array<ClipFootSample, 2>& /*samples*/, JPH::Vec3& /*actorVelocity*/, JPH::Quat& /*actorRotation*/)
        {
        }
        virtual void swingSampled(const std::array<ClipFootSample, 2>& /*samples*/) {}
        // `in` holds the clip's friction: set the rest.
        virtual void measureGrip(FootGripInput& /*in*/) {}
        virtual void gripDecided(const std::array<float, 2>& /*scale*/) {}
        // False: the step hold is off this step (its plants are let go).
        virtual bool measureStepHold(std::array<StepHoldFoot, 2>& /*feet*/,
            std::array<std::optional<JPH::RVec3>, 2>& /*plants*/, float& /*bodyMass*/)
        {
            return false;
        }
        virtual void stepHoldReleased() {}
        // Per side, in order: keep `plant`, apply the force when held.
        virtual void stepHeld(std::size_t /*side*/, const StepHoldStep& /*step*/,
            const std::optional<JPH::RVec3>& /*plant*/, bool /*held*/)
        {
        }
    };

    struct FootGripResult
    {
        bool mRan = false;
        bool mGripped = false; // the friction was set
        std::array<float, 2> mScale{ 1.0f, 1.0f };
    };

    FootGripResult stepFootGrip(FootGripPort& port, const FootGripStepSettings& settings, float dt);
}

#endif
