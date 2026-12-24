#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_CAPSULEFOLLOW_H
#define OPENMW_COMPONENTS_RAGDOLLCORE_CAPSULEFOLLOW_H

// Balance V3 stage 4 (BALANCE-V3-DESIGN.md; root-causes.md part 2 section 3,
// "the capsule always follows the body"): a powered NPC's game capsule is
// computed from its body and from nothing else. Today about twelve rules move
// it (controller-map.md (b): body leads, STAGGER_SETTLE, the stance follow, the
// leashes, the anchor yield, the stop carry, the AI's own move) and they
// disagree, so the root pulls the body toward wherever the last one put it.
// Here the capsule goes to the support centre (the feet in contact) moved
// toward the whole-body centre of mass, every physics step, at most the body's
// own speed plus a margin per step (the capsule is placed, not swept: a body
// that went round a post must not be overtaken through it).
//
// The root's horizontal target stops being the capsule: it leads the pelvis
// by the desired velocity (the AI's request), at most `lead` units ahead, so
// the root is a small push toward the wanted motion and a brake toward
// standing still, never a pull back to a capsule.
//
// Pure: no Jolt bodies, no engine types.

#include <Jolt/Jolt.h>
#include <Jolt/Math/Real.h>
#include <Jolt/Math/Vec3.h>

#include <array>

namespace RagdollCore
{
    struct CapsuleFollowSettings
    {
        // How far from the support centre toward the centre of mass (0 = the
        // feet, 1 = the centre of mass). The fight bench measures the gap as
        // the centre of mass from the capsule, so most of the way.
        float mComWeight = 0.9f;
        // The capsule at most this far from the support centre (u): a body
        // leaning out past its feet keeps its capsule over them. 30 (first
        // bench, fight-s4-*) held a striding guard's capsule 10-26 u short:
        // with one foot down the centre of mass is 40-50 u from it mid-stride.
        float mSupportReach = 60.0f;
        // Per step at most (body speed + this) x dt (u/s; 0 = placed at once).
        float mFollowCap = 300.0f;
        // Eased toward the target over this many seconds (0 = every step).
        float mSmoothing = 0.0f;
        // The root's lead ahead of the pelvis (u; 0 = the root target on the
        // pelvis, no horizontal assist at all).
        float mRootLead = 8.0f;
        // At rest (nothing asked, the body slow) the capsule waits until its
        // target is this far off and then closes only the excess (u). Bench
        // s4-b10: placed exactly, the capsule moved with every tidy-up step,
        // the clip's foot spots with it, and Footfall stepped after them (a
        // crossed start took 10-11 steps instead of 2).
        float mRestDeadband = 4.0f;
    };

    struct CapsuleFollowInput
    {
        JPH::RVec3 mCapsule = JPH::RVec3::sZero(); // where the capsule is now
        JPH::RVec3 mCom = JPH::RVec3::sZero(); // the whole-body centre of mass
        std::array<JPH::RVec3, 2> mFeet{};
        std::array<bool, 2> mContact{ false, false };
        // The same point on the animation's pose (the clip's feet toward its
        // centre of mass) from the capsule, flat: the capsule goes where the
        // clip would stand it over the real body. Without it a standing body
        // whose clip stands 2-4 u off its own centre of mass had its capsule
        // moved each step, the clip's feet with it, and Footfall's tidy-up
        // stepped after them for ever (bench s4-a: a tap took 9-11 steps).
        JPH::Vec3 mClipOffset = JPH::Vec3::sZero();
        JPH::Vec3 mBodyVelocity = JPH::Vec3::sZero(); // horizontal COM velocity, u/s (velocity feed-forward for smoothing)
        float mBodySpeed = 0.0f; // horizontal, u/s
        bool mMoving = false; // travel asked or the body moving: no rest deadband
        float mDt = 1.0f / 60.0f;
    };

    struct CapsuleFollowResult
    {
        JPH::RVec3 mSupport = JPH::RVec3::sZero(); // the support centre (the COM when no foot is down)
        bool mSupported = false;
        JPH::RVec3 mTarget = JPH::RVec3::sZero(); // where the capsule wants to be (z = the capsule's)
        JPH::RVec3 mPlaced = JPH::RVec3::sZero(); // where it goes this step (z = the capsule's)
        bool mCapped = false; // the follow cap held it short of the target
        float mGap = 0.0f; // the centre of mass from the placed capsule, flat
    };

    CapsuleFollowResult followCapsule(const CapsuleFollowInput& in, const CapsuleFollowSettings& settings);

    // The root's horizontal target at stage 4: last step's lead moved by the
    // desired velocity, kept within `lead` units of the pelvis (flat; z = the
    // pelvis's, the caller keeps its own height). Its step-to-step motion is
    // the root's target velocity: the desired velocity while the body keeps
    // up, the body's own when it does not.
    JPH::RVec3 leadRootTarget(
        JPH::RVec3Arg previous, JPH::RVec3Arg pelvis, JPH::Vec3Arg desiredVelocity, float lead, float dt);

    // OPENMW_RAGDOLL_CAPSULE4 = "com weight, support reach, follow cap, smoothing, root lead, rest deadband".
    CapsuleFollowSettings capsuleFollowSettings();
    // The same six fields from switch `name` over `base` (unset fields keep base's).
    CapsuleFollowSettings capsuleFollowSettings(const char* name, const CapsuleFollowSettings& base);

    // Stage 7, the player's copy (STAGE7-PLAN.md section 2): a shorter leash
    // under the camera (support reach 45 u), a faster catch-up (400 u/s) so
    // the hand-back gap is about 0, a 2 u rest deadband (the reaction ends
    // with the capsule on the body) and a 16 u root lead (closer to today's
    // starts if the always-follow mode is tried).
    CapsuleFollowSettings capsuleFollowPlayerDefaults();
    // OPENMW_RAGDOLL_CAPSULE4_PLAYER (CAPSULE4's fields) over those defaults.
    CapsuleFollowSettings capsuleFollowPlayerSettings();
}

#endif
