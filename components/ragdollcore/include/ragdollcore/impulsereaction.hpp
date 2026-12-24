#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_IMPULSEREACTION_H
#define OPENMW_COMPONENTS_RAGDOLLCORE_IMPULSEREACTION_H

// Balance V3 stage 5, "push from the impulse" (build\overnight\bookmarks-1302\
// root-causes.md 2:01.4 and part 2 section 4). A blow's push today is
// 1.4 x min(2.4 x momentum, part mass x 1360): the part cap decides most blows,
// so the push follows where he was struck, not how hard. Stage 5 replaces the
// cap by an effective-mass rule:
//  - the struck limb passes a share of the impulse on to the trunk by how
//    braced it is (a guard held on a strong arm passes most, a loose hand
//    little): the chain transfer T;
//  - the struck part then acts as a mass m / (1 - T), and the blow delivers
//    the impulse of a plastic collision of the carried mass with it,
//    scale x momentum x m_eff / (m_carried + m_eff): monotonic in the blow's
//    strength and ordered by region (hand < arm < trunk), never capped;
//  - a blow's downward part does not go into the floor: it becomes a knee
//    give (0-1);
//  - one continuous severity (0-1) from what the impulse did to the capture
//    point and the trunk's spin, given the body's state, drives the reflex,
//    the give and the recovery; the tiers are labels read from it.
// Pure: Jolt math only. Game units (70 per metre), kg, seconds.

// clang-format off
#include <Jolt/Jolt.h>
#include <Jolt/Math/Vec3.h>
// clang-format on

#include <ragdollcore/anatomy.hpp>

namespace RagdollCore
{
    struct ImpulseReactionSettings
    {
        // The share a segment passes on to the trunk, loose and fully braced.
        float mHandLoose = 0.08f;
        float mHandBraced = 0.5f;
        float mForearmLoose = 0.25f;
        float mForearmBraced = 0.9f;
        float mUpperArmLoose = 0.4f;
        float mUpperArmBraced = 0.92f;
        float mHead = 0.55f; // through the neck
        float mNeck = 0.6f;
        float mTrunk = 0.85f;
        float mThigh = 0.6f;
        float mCalf = 0.45f;
        float mFoot = 0.3f;
        float mMaxTransfer = 0.92f;
        // How braced an arm is that swings (attack), as a share of a guard.
        float mAttackBrace = 0.7f;
        // The whole body's speed change (u/s) above which the rest of the
        // impulse counts at `mBodyKneeSlope` only: the play visibility (x3.36)
        // was sized for ordinary blows, and uncapped it threw the bench's
        // heaviest blow at 6 m/s (s5-a: falls without the dice). Not a part
        // cap: it reads the whole body and stays monotonic in the blow's
        // strength. OPENMW_RAGDOLL_PUSH5_KNEE = "dv, slope" (slope 1 = off).
        // (s5-b 150,0.2 still planked heavy head and arm blows; s5-c 120,0.15.)
        float mBodyKneeDv = 120.0f;
        float mBodyKneeSlope = 0.15f;
        // A downward part's whole-body speed (u/s) that gives the full knee give.
        float mKneeFullDv = 60.0f;
        // Severity: the whole-body dv (u/s) at severity 1 (93 = 1.33 m/s:
        // flinch at 0.3 m/s = 0.225, stagger at 0.8 m/s = 0.6, as today's tiers).
        float mFullDv = 93.0f;
        // The trunk's spin adds kSpin x COM height x its angular speed to the dv.
        float mSpinWeight = 0.1f;
        float mComHeight = 63.0f; // u
        float mGyration = 29.4f; // u, the whole body's radius of gyration
        // The struck part's own dv (m/s) x this = its local severity; only the
        // head may reach a stagger from it alone.
        float mLocalPerMs = 0.1f;
        float mLocalLimbMax = 0.55f;
        // State: already moving (speed u/s at full), getting its bearings, tired or hurt.
        float mMovingGain = 0.3f;
        float mMovingFull = 250.0f;
        float mStaggeringGain = 1.25f;
        float mPoiseFloor = 0.55f;
        // The tier labels read from the severity.
        float mFlinchSeverity = 0.225f;
        float mStaggerSeverity = 0.6f;
    };

    // How the struck limb is held when the blow lands.
    struct ImpulseBrace
    {
        bool mBlocked = false; // the blow struck the guard (shield or blade)
        bool mGuardBeaten = false; // ... and beat it: the arm is driven into the body
        bool mGuarding = false; // a guard is held
        bool mAttacking = false; // the weapon arm swings
        bool mShield = false; // the left arm carries a shield (the guard arm)
        float mArmStrength = 1.0f; // 0-1: arm motors (strain spent, fatigue)
    };

    // How braced (0-1) the struck region's chain is.
    float impulseBrace(AnatomicalRegion region, const ImpulseBrace& brace, const ImpulseReactionSettings& settings = {});
    // The share of the impulse the struck region passes on to the trunk, by its brace.
    float chainTransfer(AnatomicalRegion region, float brace, const ImpulseReactionSettings& settings = {});

    struct ImpulsePush
    {
        float mEffectiveMass = 0.0f; // kg the blow meets
        float mImpulse = 0.0f; // the whole impulse delivered (kg u/s), along the blow
        float mApplied = 0.0f; // the part pushed (horizontal and up), kg u/s
        float mLocal = 0.0f; // of mApplied: on the struck part
        float mTransferred = 0.0f; // of mApplied: on the trunk
        float mDownDv = 0.0f; // the downward part's whole-body speed (u/s), not pushed
        float mKneeGive = 0.0f; // 0-1
        JPH::Vec3 mDirection = JPH::Vec3::sZero(); // unit, of the applied part
    };

    // The push of a blow of `momentum` (kg u/s) carried by `carriedMass` kg
    // along `direction` (already lift-limited upward) on a part of `partMass`
    // in a body of `bodyMass`, x `scale` (visibility), with chain transfer T.
    ImpulsePush impulsePush(float momentum, float carriedMass, float scale, float partMass, float bodyMass,
        float transfer, JPH::Vec3Arg direction, const ImpulseReactionSettings& settings = {});

    struct ImpulseState
    {
        float mSpeed = 0.0f; // horizontal body speed before the blow, u/s
        bool mStaggering = false;
        float mFatigue = 1.0f; // 0-1
        float mHealth = 1.0f; // 0-1
    };

    // One severity, 0-1: the whole-body dv (u/s, world), the angular momentum
    // change about the COM (kg u^2/s), the body's mass, the struck part's dv
    // (u/s), whether it was the head, and the state.
    float impulseSeverity(JPH::Vec3Arg comDv, JPH::Vec3Arg angularMomentumChange, float bodyMass, float partDv,
        bool head, const ImpulseState& state, const ImpulseReactionSettings& settings = {});

    // The tier label (0 absorb, 1 flinch, 2 stagger) of a severity.
    int severityTierIndex(float severity, const ImpulseReactionSettings& settings = {});
}

#endif
