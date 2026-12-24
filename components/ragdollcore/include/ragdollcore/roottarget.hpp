#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_ROOTTARGET_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_ROOTTARGET_HPP

#include <Jolt/Jolt.h>
#include <Jolt/Math/Real.h>
#include <Jolt/Math/Quat.h>
#include <Jolt/Math/Vec3.h>

#include <array>
#include <optional>

namespace RagdollCore
{
    // KINETIC-2 phase 4, the root's target (PLAN.md "KINETIC-2"): where the
    // soft root holds the pelvis. The actor's position plus the clip's
    // pelvis offset, the run's bob flattened, the drops and the teeter
    // subtracted, the blow's recoil added; then followed with inertia, and
    // the anchor's give under a shove. Moved from the old integration's
    // updateKinematicRoot (with rootstrength). It is the only path: the old
    // copy and its switch, OPENMW_RAGDOLL_K2_ROOT, are gone.
    //
    // Pure: no engine types.

    // The run's bob (user 10-30: "when running sometimes the two feet are
    // suspended and the character slides"): the root target rode the run
    // clip's pelvis bob and the spring threw the body up on every rise.
    // Running, the bob keeps `keep` of its swing about its own mean and the
    // pelvis sits `sink` lower, faded in from 60% to 100% of `speed` asked;
    // the sink fades out while the request turns (full straight, gone at
    // 1.5 rad/s: a warhammer's fast-turn run ended leaning 15-23 deg with it).
    // OPENMW_RAGDOLL_RUN_BOB = "keep, sink, speed" (1,0 = off).
    struct RunBobSettings
    {
        float mKeep = 1.0f;
        float mSink = 0.0f;
        float mSpeed = 250.0f;
    };
    struct RunBobState
    {
        std::optional<float> mMean;
        float mShare = 0.0f;
        std::optional<float> mHeading;
        float mTurnRate = 0.0f;
    };
    // The offset's height after the bob rule; `request` is the asked
    // horizontal velocity, `footfall` whether Footfall drives the legs.
    float applyRunBob(RunBobState& state, float z, JPH::Vec3Arg request, bool footfall, const RunBobSettings& settings,
        float dt);

    struct RootTargetInput
    {
        JPH::RVec3 mActor = JPH::RVec3::sZero();
        JPH::Vec3 mOffset = JPH::Vec3::sZero(); // the clip's pelvis, actor-rotated, after the bob
        // Lowered by the support drop, Footfall's pelvis drop, the daze and
        // the integration's own crouch (landing, slope).
        float mDrop = 0.0f;
        // The ledge teeter (EDGE teeter): the hips toward the edge, and the
        // pelvis lowered 20 u per unit past 0.4.
        float mTeeter = 0.0f;
        JPH::Vec3 mTeeterToward = JPH::Vec3::sZero();
        float mTeeterHips = 0.0f;
        JPH::Vec3 mRecoil = JPH::Vec3::sZero(); // a blow's recoil offset
    };
    JPH::RVec3 rootTargetPosition(const RootTargetInput& input);

    // Target inertia: Morrowind changes the capsule's velocity in one frame
    // (a stop from a 230 u/s run is ~20 g); the target follows the capsule
    // through an acceleration-limited follower, so the body carries its
    // momentum a short way instead of pivoting over planted feet.
    // OPENMW_RAGDOLL_SOFT_ROOT_INERTIA = the follower's acceleration cap
    // (u/s^2, 0 = off: the capsule itself). A capsule jump over 2000 u/s (a
    // teleport) resets the follower.
    struct RootFollowerState
    {
        std::optional<JPH::RVec3> mPrevious; // the capsule target last step
        std::optional<JPH::RVec3> mFollower;
        JPH::Vec3 mVelocity = JPH::Vec3::sZero();
    };
    JPH::RVec3 followRootTarget(RootFollowerState& state, JPH::RVec3Arg target, float maximumAcceleration, float dt);

    // The anchor gives way: the pelvis pushed more than `deadZone` off its
    // target carries the capsule toward it at `gain` per unit of excess, at
    // most `maximumSpeed`, so a shove displaces the fighter
    // (OPENMW_RAGDOLL_SOFT_ROOT_YIELD = "deadZone, gain, maximumSpeed").
    JPH::Vec3 rootYieldVelocity(
        JPH::RVec3Arg pelvis, JPH::RVec3Arg target, float deadZone, float gain, float maximumSpeed);

    // ---- The pieces of the target the root's step (rootstep.hpp) puts in order.
    // Each was written out in the engine's root update; moved as they stood.

    // The settle nudge: a body standing still on the ground with no foot
    // down has its root lowered `rate` u/s, at most `maximum`, so the feet
    // reach the floor. Only while stationary (dropping while walking sinks
    // the gait under the floor and reads as a fall) and only on the ground
    // (a standing jump left the body 10 u low for good, 2026-09-24). It
    // comes back at `recover` u/s once a foot is down (it never did, and a
    // long session walked up to 10 u under the animation, 2026-09-27).
    // OPENMW_RAGDOLL_SUPPORT_DROP_RECOVER = recover (0 = never).
    struct SupportDropSettings
    {
        float mRate = 40.0f;
        float mMaximum = 10.0f;
        float mRecover = 20.0f;
    };
    // `supported`: a foot is down; `still`: no travel is asked.
    float stepSupportDrop(
        float drop, bool supported, bool still, bool onGround, const SupportDropSettings& settings, float dt);

    // The recoil: a landed blow pushes the root a bounded few units off the
    // clip, and a spring-damper brings it back - the flinch behind a stagger
    // that never leaves the feet. The blow sets the velocity; this steps it.
    struct RootRecoilSettings
    {
        float mStiffness = 90.0f;
        float mDamping = 11.0f;
        float mLimit = 12.0f; // units off the clip, at most
    };
    struct RootRecoilState
    {
        JPH::Vec3 mOffset = JPH::Vec3::sZero();
        JPH::Vec3 mVelocity = JPH::Vec3::sZero();
    };
    void stepRootRecoil(RootRecoilState& state, const RootRecoilSettings& settings, float dt);

    // The clip's pelvis may rise at most `rate` u/s: the landing clip drops
    // it ~30 u and snaps it back within 0.15 s, and the soft body following
    // the snap was thrown 24 u above standing height (the hop after a jump,
    // 2026-09-24 R2); a walk's bob is well under it. `last`: the height
    // last step (none = no cap this step). OPENMW_RAGDOLL_ROOT_RISE_RATE
    // (0 = off).
    float capRootRise(std::optional<float>& last, float z, float rate, float dt);

    // Jump anticipation: the root crouches into a buffered jump (90 u/s, at
    // most 14 u), the jump is released when the anticipation runs out, and
    // the crouch eases off (70 u/s) once it has been.
    struct JumpCrouchState
    {
        float mAnticipation = 0.0f; // seconds left of the crouch
        float mCrouch = 0.0f;
        bool mReleasePending = false;
    };
    void stepJumpCrouch(JumpCrouchState& state, float dt);

    // Which feet the root's weight goes down through (setSoftRootGrounded).
    // The routed weight is shared equally by every foot in contact, so a
    // foot that should be leaving the floor is held on it; four rules take
    // such a foot out.
    struct FootRouteSettings
    {
        // Both feet down and the clip holds one this many units above the
        // other: the clip's swing foot takes no weight. Unarmed walking
        // lifted that foot 5-8 u under the clip's 13, dragged it, then
        // whipped it through across the midline (2026-09-24).
        // OPENMW_RAGDOLL_SOFT_ROOT_SWING_UNROUTE (0 = off).
        float mSwingLift = 0.0f;
        // Standing (under 15 u/s asked) with both feet down, the foot
        // Footfall swings takes no weight: a commanded swing stayed pressed
        // for its whole 0.3 s and slid ~5 u (2026-09-29). Standing only:
        // walking with it the step timing spread rose past its bar.
        // OPENMW_RAGDOLL_SOFT_ROOT_FOOTFALL_UNROUTE (0 = off).
        bool mFootfallStanding = true;
        // Moving (15 u/s or more asked), a foot Footfall swings takes no
        // weight, also when it is the only one touching. A swing that began
        // with the foot still on the floor kept its share of the body's
        // weight: the floor held it down and the run sank into a foot-skim
        // (lift 5-12 u for 25, the hips at 0.92-0.95 of standing; stride
        // sim, 213-600 u/s, 2026-12-13). With no foot routed the air catch
        // carries the root, as in any flight.
        // OPENMW_RAGDOLL_SOFT_ROOT_FOOTFALL_SWING_UNROUTE (0 = off).
        bool mFootfallMoving = true;
        // A foot the clip holds `mLift` units above its stance level takes
        // no weight, also when it is the only one down (toe-off of every
        // running step: it stayed on the floor 80-95% of its lift frames,
        // lifting 117-142 ms late, 2026-09-25). The level follows the lower
        // clip foot down at once and up at `mLiftRise` u/s; a step of more
        // than 3 u in it (a clip change) reseeds it. With no unlifted foot
        // touching, none is routed for at most `mLiftHold` s (below the
        // 0.12 s air catch), then the lower touching foot takes it back.
        // OPENMW_RAGDOLL_SOFT_ROOT_LIFT_UNROUTE = "lift, rise, hold" (0 = off).
        float mLift = 0.0f;
        float mLiftRise = 40.0f;
        float mLiftHold = 0.08f;
    };
    struct FootRouteInput
    {
        std::array<bool, 2> mTouching{}; // left, right: the foot is in contact
        bool mClipFeetKnown = false; // the clip's feet have been sampled
        float mClipLeftOverRight = 0.0f; // the clip's left foot above its right
        std::array<float, 2> mClipFootHeight{}; // each clip foot above the actor
        float mRequestSpeed = 0.0f;
        bool mFootfall = false; // Footfall drives the legs
        std::array<bool, 2> mSwinging{}; // Footfall's swings
        bool mJumpWindow = false; // the body rides a jumping capsule
    };
    struct FootRouteState
    {
        std::optional<float> mFloor; // the clip's stance level above the actor
        std::optional<float> mLowest; // the lower clip foot last step
        float mNoneTimer = 0.0f; // how long the lift rule has left no foot routed while one touches
    };
    std::array<bool, 2> routeRootFeet(
        const FootRouteInput& input, const FootRouteSettings& settings, FootRouteState& state, float dt);

    // Stop absorb: the capsule stops from a run in 0.17 s, the pelvis coasts
    // ~6 u past it, and the spring then hauled it back at 15-20 u/s for
    // 0.4 s - a backward rebound after every stop (2026-09-25). At a stop
    // the target moves forward to where the pelvis coasts (along the last
    // travel direction, only while it still moves forward), holds while
    // standing and bleeds off at 30 u/s once the capsule moves again.
    // Only commanded travel opens a stop (a capsule shoved by a blow is not
    // walking); a target jump over 40 u (a teleport), a recovery or a held
    // NPC whose legs are the clip's clears it.
    // With the carry (`mCarry` > 0) the absorb is measured from the capsule,
    // takes up to the carry's limit, and the stop closes once the pelvis
    // stops moving forward or has crept under 10 u/s for 0.15 s - the
    // capsule then takes the offset (the engine's root synchronization).
    // The camera rides the target, and the absorb is taken in one step, so
    // the camera sees it through a critically damped follower (`mCameraRate`
    // 1/s; user 10-31: "when I stopped I felt like the camera did a small
    // tweak").
    // OPENMW_RAGDOLL_STOP_ABSORB, OPENMW_RAGDOLL_STOP_CARRY,
    // OPENMW_RAGDOLL_STOP_CAMERA (each 0 = off).
    struct StopAbsorbSettings
    {
        float mAbsorb = 12.0f; // most units absorbed
        float mCarry = 0.0f;
        float mCameraRate = 18.0f;
    };
    struct StopAbsorbInput
    {
        JPH::RVec3 mTarget = JPH::RVec3::sZero(); // the root's target, followed
        JPH::Vec3 mTravel = JPH::Vec3::sZero(); // the capsule's measured velocity
        JPH::Vec3 mCommanded = JPH::Vec3::sZero(); // the travel asked
        bool mRecovering = false; // a roll, fall or get-up owns the target
        bool mCalmLegs = false; // a held NPC whose legs are the clip's
        JPH::RVec3 mActor = JPH::RVec3::sZero(); // the capsule
        JPH::RVec3 mPelvis = JPH::RVec3::sZero();
        JPH::Vec3 mPelvisVelocity = JPH::Vec3::sZero();
    };
    struct StopAbsorbState
    {
        std::optional<JPH::RVec3> mPrevious; // the target last step
        JPH::Vec3 mAbsorb = JPH::Vec3::sZero();
        bool mOpen = false; // a commanded travel may be absorbed at its stop
        bool mBraking = false; // the stop is being absorbed
        JPH::Vec3 mTravelDirection = JPH::Vec3::sZero();
        float mTravelSpeed = 0.0f; // recent travel speed, decaying at 200 u/s^2
        float mCreepTime = 0.0f; // how long the pelvis has crept under 10 u/s
        JPH::Vec3 mCameraAbsorb = JPH::Vec3::sZero();
        JPH::Vec3 mCameraVelocity = JPH::Vec3::sZero();
        JPH::Vec3 mCameraOffset = JPH::Vec3::sZero(); // what the camera adds to the target
        JPH::Vec3 mCameraOffsetPrevious = JPH::Vec3::sZero();
    };
    // The target with the absorb added.
    JPH::RVec3 absorbStop(
        const StopAbsorbInput& input, const StopAbsorbSettings& settings, StopAbsorbState& state, float dt);

    // The gait's speed cap (user 11-06: fast charges; KINETIC-2 phase 4): the
    // capsule moves no faster on the ground than the legs carry the body. A
    // level-50 guard's charge ran the capsule at ~680 u/s while the walking
    // legs carry ~230 (the course's run) and Stride's sprint ~340 offline; the
    // root towed the body by the hips. Applied to the actor's own movement
    // speed (CharacterController), so the capsule, the legs' request and the
    // movement clip's playback all slow together and the AI's closing speed
    // is the real one; capped in the physics alone, the clip kept the
    // sprint's cadence over a 230 u/s capsule (PLAY-01 sprint, 11-06).
    // OPENMW_RAGDOLL_K2_GAIT_CAP = "speed, player": the cap in u/s (0 = off);
    // player 1 caps the player too, 0 NPCs only.
    struct GaitCapSettings
    {
        float mSpeed = 0.0f;
        bool mPlayer = false;
    };
    GaitCapSettings gaitCapSettings();

    // K2_NPC_START: an NPC's capsule ramps up from a stop instead of leaping
    // to full speed, and turns no faster than `turn` rad/s.
    // K2_NPC_START (settled) = "u/s^2, rad/s" (each 0 = off).
    struct NpcStartSettings
    {
        float mAcceleration = 0.0f;
        float mTurnRate = 0.0f;
    };
    NpcStartSettings npcStartSettings();
    // The speed allowed this step: `target` once ramped, 0 when not moving.
    float npcStartSpeed(float current, float target, bool moving, float acceleration, float dt);

    // K2_MOVE_ACCEL (user 11-12: "a bit less friction/inertia ... maybe
    // scaled by agility? speed?", "it takes so long for the player to start
    // running"): the bound on how fast a held body's capsule changes its
    // horizontal velocity (active-body.cfg capsule_acceleration, 1400 u/s^2
    // for everyone) read from the actor's Speed attribute instead: `low` at
    // Speed 0, `high` at Speed 100, linear between. Starts, stops and
    // reversals all quicken together. The user's 11-12 sessions at 1400: the
    // capsule at 90% of a 230-270 u/s run 0.17-0.2 s after the key, the
    // pelvis 0.28-0.43 s; a walk 0.08 / 0.13 s.
    // OPENMW_RAGDOLL_K2_MOVE_ACCEL = "low, high" u/s^2 (low 0 = off).
    struct MoveAccelSettings
    {
        float mLow = 0.0f;
        float mHigh = 0.0f;
    };
    MoveAccelSettings moveAccelSettings();
    // The bound for an actor of this Speed; `base` when the switch is off.
    float moveAcceleration(const MoveAccelSettings& settings, float base, float speedAttribute);

    // K2_ARM_STEP: the movement clip's loop (the arms) matched to the legs'
    // cycle, and pulled onto their phase by when the clip's feet pass.
    // K2_ARM_STEP (settled) = "on, gain" (on 0 = off).
    struct ArmStepSettings
    {
        bool mOn = false;
        float mGain = 0.5f;
    };
    ArmStepSettings armStepSettings();
    struct ArmStepState
    {
        float mLastAhead = 0.0f; // the clip's left foot ahead of its right, last step
        float mLastDelta = 0.0f;
        bool mHave = false;
        float mFactor = 1.0f; // the clip's rate over the legs'
        float mWanted = 1.0f;
        float mError = 0.0f; // the last phase error, cycles (clip late > 0)
        unsigned mEvents = 0;
        float mLastPhysAhead = 0.0f; // actual physical left foot ahead of right, last step
        float mPhysVel = 0.0f; // filtered d(physAhead)/dt
        float mClipVel = 0.0f; // filtered d(clipAhead)/dt
        float mMeasuredCycle = 0.0f; // measured physical stride cycle, seconds
        float mSinceCross = 0.0f; // seconds since last physical foot crossing
    };
    // The clip loop to play, seconds; 0 = not walking on Footfall's clock.
    float stepArmStep(ArmStepState& state, float leftAhead, float cycle, float clock, float duty, float gain, float dt);
    // Continuous 60 Hz phase lock between the actual physical feet and the
    // animation clip's feet (so arms and torso twist stay contralateral to the
    // real physical stride even when Balance V3 holds the Footfall clock).
    float stepArmStepFromFeet(ArmStepState& state, float physLeftAhead, float clipLeftAhead, float nominalCycle,
        bool moving, float dt);

    // The whole-body drive (user 11-07, instead of the cap): at a run the
    // root's horizontal pull acts on the whole body by mass (every part but
    // a grounded foot) instead of on the upper body, which towed the legs
    // through the hips; the same force, only where it acts.
    // OPENMW_RAGDOLL_K2_ROOT_FIELD = "from, full" u/s asked: the share rises
    // smoothly from 0 at `from` to `full` and stays 1 above (from 0 = off).
    struct RootFieldSettings
    {
        float mFrom = 0.0f;
        float mFull = 0.0f;
    };
    RootFieldSettings rootFieldSettings();
    float rootFieldShare(const RootFieldSettings& settings, float speed);
    // `velocity`'s horizontal part held to `cap` (its direction and vertical
    // part kept); cap <= 0 returns it unchanged.
    JPH::Vec3 capGaitSpeed(JPH::Vec3Arg velocity, float cap);
    // ---- The feet's grip (moved as they stood from updateKinematicRoot) ----

    // The clip's feet in the world, and their horizontal velocity. The
    // animation capture can jump a frame's worth of travel back and forth on
    // consecutive drive steps, so the per-step delta is blended; the stride
    // match steers on the trend, not the sampling noise.
    struct ClipFeetState
    {
        std::array<JPH::RVec3, 2> mFoot{ JPH::RVec3::sZero(), JPH::RVec3::sZero() };
        std::array<JPH::Vec3, 2> mVelocity{ JPH::Vec3::sZero(), JPH::Vec3::sZero() };
        bool mSeeded = false;
    };
    void trackClipFeet(ClipFeetState& state, JPH::RVec3Arg left, JPH::RVec3Arg right, float dt);

    // Swing-foot scuff. The motors trail a swinging target, so the physical
    // foot can reach the floor while the clip still carries it forward; with
    // full friction the saturated hip and knee then press it down and it
    // stops dead under the body until the target has run a whole step ahead
    // (the right foot stalled about 12 ticks at the origin, 2026-09-18). The
    // held root does not push off its feet, so a foot whose target is
    // travelling over the ground gives up its grip and slides on; a foot
    // whose target is planted keeps the authored friction.
    //
    // The ground speed of a target foot is the actor's velocity plus the
    // foot's velocity inside the clip. The clip pose only changes when a
    // render frame advances, so its share is sampled and held; differencing
    // world positions every fixed step instead reads a planted foot as
    // alternately racing forward and snapping back.
    struct ClipFootSample
    {
        JPH::Vec3 mPosition = JPH::Vec3::sZero();
        JPH::Vec3 mVelocity = JPH::Vec3::sZero();
        float mAge = 0.0f;
        bool mSeeded = false;
        float mGroundSpeed = 0.0f;
    };
    struct SwingFrictionSettings
    {
        float mPlantedSpeed = 60.0f;
        float mSwingingSpeed = 140.0f;
        float mSwingingScale = 0.05f;
    };
    // `clip`: the foot in the clip pose (actor frame). The friction scale, 1
    // planted to mSwingingScale swinging.
    float swingFootFriction(ClipFootSample& sample, JPH::Vec3Arg clip, JPH::Vec3Arg actorVelocity,
        JPH::QuatArg actorRotation, const SwingFrictionSettings& settings, float dt);

    // Which grip each foot gets. A foot Footfall has pinned keeps its full
    // grip (the clip's own stance foot skates and read as a swinging foot),
    // harder on a slope stance; a foot Footfall swings gets mSwing, or the
    // pinned grip when it is down while staggering (stagger grip, 10-05: at
    // 0.05 it glided, 0.09 combined, when a staggering body put it down
    // before Footfall counted the landing; OPENMW_RAGDOLL_STAGGER_GRIP=1);
    // any other foot the clip's scuff friction, but full grip when it is down
    // while the STEP-01 feet hold is on (S2: the stumble walk read it as
    // swinging and gave it 0.05).
    struct FootGripSettings
    {
        float mPinned = 2.0f; // OPENMW_RAGDOLL_PINNED_FOOT_FRICTION(_NPC)
        float mSwing = 0.05f;
        bool mStaggerGrip = false; // OPENMW_RAGDOLL_STAGGER_GRIP
        float mSlopeGrip = 1.0f; // the slope stance's grip factor
        float mSlopeCap = 4.0f;
    };
    struct FootGripInput
    {
        std::array<bool, 2> mPinned{}; // Footfall pins the foot
        std::array<bool, 2> mSwinging{}; // Footfall swings it
        std::array<bool, 2> mDown{}; // the support estimate has it down
        bool mStaggering = false; // an episode, a hit stun or a weakened root
        bool mStepHold = false; // the STEP-01 feet hold, staggering
        float mSlopeStance = 0.0f; // 0-1
        std::array<float, 2> mClip{ 1.0f, 1.0f }; // swingFootFriction
    };
    std::array<float, 2> footGripScales(const FootGripInput& in, const FootGripSettings& settings);

    // S2: the floor's static friction on a planted foot while staggering. A
    // 12 Hz critically damped horizontal hold of the foot on its plant, at
    // most grip x half the body's weight; past 8 u the grip was lost (it
    // slid) and it holds again from there.
    struct StepHoldFoot
    {
        bool mHeld = false; // down, not swinging
        JPH::RVec3 mAt = JPH::RVec3::sZero(); // the foot's centre of mass
        JPH::Vec3 mVelocity = JPH::Vec3::sZero();
        float mMass = 0.0f;
    };
    struct StepHoldStep
    {
        JPH::Vec3 mForce = JPH::Vec3::sZero(); // apply when held
        bool mBegan = false;
        bool mSlipped = false;
        bool mEnded = false; // a plant was let go
    };
    StepHoldStep stepHoldFoot(std::optional<JPH::RVec3>& plant, const StepHoldFoot& foot, float bodyMass, float grip,
        float dt = 1.0f / 60.0f);

    // ---- Stride matching (moved as it stood from updateKinematicRoot) -----------
    //
    // Morrowind's walk clip is authored for strides far shorter than the
    // actor's movement speed, so left at the game's own scaling the
    // animation's planted foot itself skates forward. The played speed must
    // remove that slide: measure the animation stance foot's world velocity
    // (the foot the animation keeps planted) and steer the playback factor
    // until it is still. Physical contacts are deliberately not the sensor
    // here - a swing foot that scuffs reads the same contact as a planted one.
    //
    // Running is matched too: measured 2026-09-24, at 231 u/s the run clip's
    // stance foot moved back at only 171 u/s relative to the pelvis, so the
    // clip itself skated 60-76 u/s and the physical planted foot slid at
    // ~185 u/s ("floaty especially when running").
    // OPENMW_RAGDOLL_RUN_STRIDE_MATCH=0 restores retiring it: running, the
    // game's own run scaling already matches its clip, so the walk correction
    // is retired instead of hunting on the run's short, fast stance phases.
    //
    // A planted clip foot is slow relative to travel; the fixed 80 u/s test
    // sat right at a running stance foot's speed (mPlantedSpeed, mPlantedShare).
    //
    // Slide is the planted target foot's velocity along the direction of
    // travel, whatever world heading that is; the earlier world-Y projection
    // measured nothing on an east-west walk and half on a diagonal.
    //
    // A sample is a foot the clip itself has on the floor. Gating on the
    // physical contact let weighted feet, which stay down after the clip has
    // lifted them, feed the lift-off roll into the sensor: running, 100% of
    // clip feet 8-10 units up still touched (weightless armed legs 23%) and
    // read +85 u/s, so the factor overshot to 1.45 (3.0-3.2 steps/s, vanilla
    // 2.1-2.2) and the clip's stance foot then ran backward 38-54 u/s.
    // Referenced to the lowest 20% of each foot's clip lift, the stance foot
    // read -39..-54 u/s at 1.45 (r2) and +12..+24 at the weightless factor
    // 1.07 (wb warhammer): the match is expected near 1.2-1.3 (2.7-2.9
    // steps/s unarmed), 2026-09-25 run straight/turn. A fixed height above
    // the actor is not used: at 7/8/9 units it read -37/-25/-9 u/s, and race
    // height moves the stance level by ~0.6 units. So each foot is measured
    // against its own running minimum clip lift, which follows the foot down
    // at once and up with the time constant mStanceRise (about one run
    // cycle). OPENMW_RAGDOLL_STRIDE_STANCE_LIFT="units,seconds" (default
    // 2,0.7; units 0 = the physical contact gate).
    //
    // A soft cap while running, against the next sensor bias: the
    // contact-gated sensor ran the factor to 1.45 where the clip's stance foot
    // is still near 1.2-1.3. OPENMW_RAGDOLL_RUN_STRIDE_CAP (default 1.35; 9 = off).
    struct StrideMatchSettings
    {
        bool mRunMatch = true; // OPENMW_RAGDOLL_RUN_STRIDE_MATCH
        float mStanceLift = 2.0f; // OPENMW_RAGDOLL_STRIDE_STANCE_LIFT units
        float mStanceRise = 0.7f; // and seconds
        float mRunCap = 1.35f; // OPENMW_RAGDOLL_RUN_STRIDE_CAP
        float mRunSpeed = 180.0f; // u/s: running
        float mPlantedSpeed = 80.0f;
        float mPlantedShare = 0.6f; // of the travel speed
        float mGain = 0.02f;
        float mRetireRate = 6.0f; // per second
        float mMinimum = 0.6f;
        float mMaximum = 2.0f;
        float mAppliedMinimum = 0.3f; // the factor the animation gets
        float mAppliedMaximum = 3.0f;
    };
    struct StrideMatchInput
    {
        JPH::Vec3 mTravel = JPH::Vec3::sZero(); // the actor's smoothed horizontal velocity
        bool mSupportKnown = false; // there is a support estimate
        std::array<bool, 2> mSupported{}; // its feet down
        bool mClipFeetKnown = false; // ClipFeetState::mSeeded
        float mActorZ = 0.0f;
        std::array<float, 2> mClipFootZ{}; // the clip's feet, world height
        std::array<JPH::Vec3, 2> mClipFootVelocity{ JPH::Vec3::sZero(), JPH::Vec3::sZero() };
    };
    struct StrideMatchState
    {
        float mFactor = 1.0f;
        std::array<std::optional<float>, 2> mStanceFloor; // each foot's running minimum clip lift
    };
    // Steers mFactor; returns the factor the animation plays at.
    float matchStride(const StrideMatchInput& in, const StrideMatchSettings& settings, StrideMatchState& state, float dt);

    // ---- The landing release and the root's pickup (moved as they stood from
    // updateKinematicRoot) --------------------------------------------------------
    //
    // Hard-landing release: track the actor's vertical speed. A landing above
    // the registered threshold hands the root to the passive ragdoll so the
    // impact and recovery are physical; softer landings stay kinematic and
    // are absorbed by the limbs. The root is re-taken once the body is
    // standing and slow again. A mantle or crawl down moves the capsule
    // itself (a 260 u crawl down peaked at ~570 u/s and was released as a
    // hard landing), so it never counts as a fall.
    struct LandingReleaseSettings
    {
        float mHardSpeed = 0.0f; // the profile's hard landing speed, u/s
        float mReleaseSpeed = 0.0f; // the peak that releases (smart landing's, or mHardSpeed)
        float mRetakeSpeed = 30.0f; // the centre of mass, u/s
        float mRetakeDelay = 0.75f; // s after the release
    };
    struct LandingReleaseInput
    {
        bool mActive = false; // the held root's route, powered, not interrupted
        float mActorZ = 0.0f;
        bool mMantling = false;
        bool mCanRelease = false; // a kinematic root the roll does not own
        bool mStanding = false; // the controller stands
        float mComSpeed = 0.0f;
    };
    struct LandingReleaseState
    {
        bool mHasLastZ = false;
        float mLastZ = 0.0f;
        float mSmoothedFall = 0.0f; // downward speed, smoothed
        bool mFalling = false;
        float mPeak = 0.0f;
        bool mReleased = false;
        float mCooldown = 0.0f;
    };
    struct LandingRelease
    {
        bool mLanded = false; // a fall ended this step
        bool mRelease = false; // let the root go
        float mPeak = 0.0f; // the fall's peak speed (at a landing)
    };
    LandingRelease stepLandingRelease(
        const LandingReleaseInput& in, const LandingReleaseSettings& settings, LandingReleaseState& state, float dt);

    // The root's pickup. Start and finish the lift at zero blend velocity: a
    // quarter-second linear lift jerked the loaded chain away from its
    // contacts even with extra position iterations; a 0.75 s smoothstep from
    // where physics left the pelvis to the clip's.
    struct RootPickupState
    {
        std::optional<JPH::Vec3> mOffset; // the pelvis from the actor, actor frame, at the pickup
        std::optional<JPH::Quat> mRotation;
        float mBlend = 1.0f;
    };
    constexpr float sRootPickupSeconds = 0.75f;
    void startRootPickup(RootPickupState& state, JPH::RVec3Arg actor, JPH::QuatArg actorRotation,
        JPH::RVec3Arg pelvis, JPH::QuatArg pelvisRotation);
    // A held root whose clip pelvis jumps (R3 Movement, 11-25): the pickup
    // ran only when the root was taken, so a clip that changed under a held
    // root moved the target in one step - at a get-up the knockout clip's
    // first frame put it 80 u (the paralyzed guard, round two) and 99 u (the
    // player, 18:30 fight, 8 ms after RAGDOLL_GETUP_START) from the lying
    // pelvis, and the body was hauled there. A jump of more than `jump`
    // units between two steps' clip offsets starts the pickup again from
    // where the pelvis is. OPENMW_RAGDOLL_PICKUP_ON_CLIP_JUMP = units
    // (0 = off: the target follows the clip at once, as before).
    bool clipOffsetJumped(const std::optional<JPH::Vec3>& last, JPH::Vec3Arg now, float jump);
    // The root's local pelvis this step, from the clip's.
    void blendRootPickup(RootPickupState& state, JPH::Vec3Arg clipOffset, JPH::QuatArg clipRotation, float dt,
        JPH::Vec3& offset, JPH::Quat& rotation);

    // ---- The actor as the held root reads it (moved as it stood from
    // updateKinematicRoot) --------------------------------------------------------
    //
    // Bounded root yaw. The camera can spin the actor thousands of degrees
    // per second; a root that mirrors that in one fixed step gets an angular
    // velocity that flings the limbs. The body turns toward the actor's
    // facing at `maximumRate` (rad/s) and catches up when the spin stops.
    // `followed`: the rotation the root followed last step (unset: none yet).
    JPH::Quat boundRootYaw(
        JPH::QuatArg facing, const std::optional<JPH::Quat>& followed, float maximumRate, float dt);

    // Smoothed actual actor velocity: the engine integrates the actor
    // movement, so these deltas are ground truth for the clip speed. The
    // vertical share is kept separately: a release must carry it, otherwise
    // a body leaving the root mid-fall restarts from zero vertical speed and
    // the fall reads as floaty.
    //
    // A stop carry's handoff is no travel: read as a 660 u/s step it
    // re-aimed a stopping foot at a run's landing (30 units past the body).
    // The first delta holding most of what is pending drops it; it lapses
    // after 0.2 s. K2_LEASH_GAIT: nor is the feet leash's pull (the capsule
    // waiting for the feet must not stop them).
    struct ActorVelocityState
    {
        bool mHasLast = false;
        JPH::RVec3 mLast = JPH::RVec3::sZero();
        JPH::Vec3 mVelocity = JPH::Vec3::sZero(); // horizontal
        float mVertical = 0.0f;
        JPH::Vec3 mHandoffPending = JPH::Vec3::sZero();
        float mHandoffAge = 0.0f;
    };
    void trackActorVelocity(ActorVelocityState& state, JPH::RVec3Arg actor, JPH::Vec3Arg leashPull, float dt);

    // ---- The capsule following the body (round 2 item C, 11-24) ----------------
    //
    // A gate held steady before it acts: on after `onDelay` s of a raw "on",
    // off after `offDelay` s of a raw "off" (a delay of 0 follows the raw gate
    // at once). The legs lead's gate flipped every 16-60 ms against a post
    // (play 11-24, video 1:08, after STAGGER_PLAN_END), and each flip swapped
    // the capsule between following the body and the AI's push: a 30 Hz
    // tug-of-war that read as "vibrating like crazy".
    struct GateDebounceState
    {
        bool mOn = false; // the debounced gate
        float mHeld = 0.0f; // how long the raw gate has disagreed with it
    };
    bool debounceGate(GateDebounceState& state, bool raw, float onDelay, float offDelay, float dt);

    // The capsule's step toward the body it follows: at most the body's own
    // speed plus `extraSpeed` (u/s) per step, so a gap is closed at that rate
    // instead of in one placement past whatever the body went around (a post,
    // a rope fence: "straight up teleporting"). A body the capsule already
    // follows moves its own speed's worth a step and is untouched.
    // extraSpeed <= 0 returns the move unchanged.
    JPH::Vec3 capFollowStep(JPH::Vec3Arg move, float bodySpeed, float extraSpeed, float dt);

    // K2_CAPSULE_LEASH: at a run (asked over `asked` u/s) a capsule more than
    // `leash` units ahead of the pelvis is drawn back to that distance, so it
    // waits for the body. It acted only with a foot supported, and a run's
    // stride is airborne for a part of every step: through the flights the
    // gap grew unchecked, and the next supported step drew the capsule back
    // by all of it at once (R3 Movement, 11-25: the 18:30 fight's three
    // guard RAGDOLL_CAPSULE_JUMPs, 53-101 u in one step at asked 450-471,
    // gap 80-123). It now holds through a flight of up to `flight` seconds
    // that is no real drop (a drop off a ledge still lets go: at a walk off
    // one the leash pulled the stepping body over).
    // OPENMW_RAGDOLL_LEASH_FLIGHT = seconds (0 = supported only, as before).
    // The walking leash (R3 trial 11-25): under `asked` the capsule was
    // never held, and two NPCs caught on something (6-10 side contacts) had
    // their capsules walk on at 133-200 u/s, 78 -> 256 u and 114 -> 416 u
    // ahead, the root pulling saturated all the while. A capsule more than
    // `walkLeash` units ahead waits for the body at any travel over 15 u/s
    // (supported only: a walk off a drop is the case the run's limit kept
    // out). OPENMW_RAGDOLL_LEASH_WALK = units (0 = off).
    struct CapsuleLeashSettings
    {
        float mLeash = 45.0f;
        float mAsked = 250.0f;
        float mFlight = 0.25f;
        float mWalkLeash = 90.0f;
        // At most this many units drawn back a step (R3 trials 11-25: a
        // charge's flight past `flight` let the gap reach 144 u, and the
        // touchdown placed the capsule 131 u back at once). The rest follows
        // over the next steps. OPENMW_RAGDOLL_LEASH_STEP (0 = all at once).
        float mMaxStep = 15.0f;
    };
    struct CapsuleLeashInput
    {
        float mAsked = 0.0f; // the request, horizontal u/s
        float mGap = 0.0f; // the pelvis behind the target, horizontal u
        bool mSupported = false;
        bool mAirborne = false;
        float mAirTime = 0.0f;
        bool mRealDrop = false;
        bool mOtherwiseFollowed = false; // the physics owns the root, a stagger settles, the body leads
    };
    // The share of the gap the capsule is drawn back by this step (0: none).
    float capsuleLeashShare(const CapsuleLeashInput& in, const CapsuleLeashSettings& settings);

    // RAGDOLL_BODY_BLOCKED, judged (round 2 item C; R3 Movement 11-25): the
    // pelvis has not followed the travel for `seconds`. It compared the
    // pelvis with the AI's asked velocity, which jumps at once while the
    // capsule ramps (an NPC's at 350 u/s^2 from a stop) and turns: in the
    // 18:30 fight 98 of its 112 lines were single 0.25-0.4 s episodes, two
    // thirds with the capsule itself still short of or turning from the
    // request. Judged against the capsule's own travel, held 0.4 s, it says
    // when the body really does not follow its capsule.
    // OPENMW_RAGDOLL_BODY_BLOCKED_LOG = "speed u/s, share, seconds, jump u,
    // against capsule" ("60,0.4,0.25,40,0" = as before; speed 0 = off).
    struct BodyBlockedSettings
    {
        float mSpeed = 60.0f;
        float mShare = 0.4f;
        float mSeconds = 0.4f;
        bool mAgainstCapsule = true;
    };
    struct BodyBlockedState
    {
        float mTime = 0.0f; // seconds blocked
        float mSince = 1e9f; // seconds since the last line
    };
    struct BodyBlockedJudgement
    {
        bool mWrite = false;
        float mReference = 0.0f; // the speed judged against, u/s
        JPH::Vec3 mDirection = JPH::Vec3::sZero(); // and its direction
        float mPelvisAlong = 0.0f;
        float mCapsuleAlong = 0.0f;
        float mAskedAlong = 0.0f;
    };
    // Velocities horizontal, world; one call a step, one line a second at most.
    BodyBlockedJudgement judgeBodyBlocked(JPH::Vec3Arg asked, JPH::Vec3Arg capsule, JPH::Vec3Arg pelvis,
        const BodyBlockedSettings& settings, BodyBlockedState& state, float dt);
}

#endif
