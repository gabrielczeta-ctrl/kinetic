#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_KINETICCONFIG_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_KINETICCONFIG_HPP

// Typed, live-refreshable domain configuration structs backed by RagdollCore's
// Tuned<T> dependency registry. Each domain owns its own Tuned<T> singleton so
// live overrides (setTuningOverride + refreshTuning) re-evaluate only the
// affected domain and preserve fine-grained tunedDependents() tracking.
//
// All defaults and switch names stay 100% backward-compatible with
// OPENMW_RAGDOLL_* environment variables, ragdoll.cfg, playdefaults.cpp, and
// kinetic_combat.cfg. Pure ragdollcore: no engine or OSG types.

#include <ragdollcore/balancev3.hpp>
#include <ragdollcore/fistcontrol.hpp>
#include <ragdollcore/footfall.hpp>
#include <ragdollcore/lodge.hpp>

#include <array>
#include <cstdint>

namespace RagdollCore
{
    struct DiagnosticsConfig
    {
        bool mReframeIdleOnly = true; // OPENMW_RAGDOLL_REFRAME_IDLE
        bool mCorpseTrace = false;    // OPENMW_RAGDOLL_CORPSE_TRACE
        bool mBalanceSigil = false;   // OPENMW_RAGDOLL_K2_BALANCE_SIGIL
    };

    struct BalanceV3Config
    {
        int mStage = 0;                            // OPENMW_RAGDOLL_BALANCE_V3
        unsigned mSkippedMask = sBalanceV3Stopped; // OPENMW_RAGDOLL_BALANCE_V3_TRY / _SKIP
        bool mFullPhysical = true;                 // OPENMW_RAGDOLL_FULL_PHYSICAL
        int mBal7CapsuleMode = 1;                  // OPENMW_RAGDOLL_BAL7_CAPSULE

        bool at(int stage) const noexcept
        {
            if (stage >= 1 && stage <= 31 && (mSkippedMask & (1u << stage)) != 0)
                return false;
            return mStage >= stage;
        }
    };

    struct WeaponRigConfig
    {
        int mSwingRigVersion = 1;         // OPENMW_RAGDOLL_SWING_RIG
        float mWeaponMassScale = 0.08f;   // OPENMW_RAGDOLL_WEAPON_MASS_SCALE
        float mWeaponClavicleCone = 0.5f; // OPENMW_RAGDOLL_WEAPON_CLAVICLE
        bool mOneHandWristLoad = true;    // OPENMW_RAGDOLL_ONE_HAND_WRIST_LOAD
        float mSwingLoadExponent = 0.25f; // OPENMW_RAGDOLL_SWING_LOAD[0]
        float mSwingLoadDamping = 0.9f;   // OPENMW_RAGDOLL_SWING_LOAD[1]
    };

    struct ConnectConfig
    {
        bool mOn = false;
        std::uint64_t mWindow = 0;
        float mApproach = 0.0f;
        float mTrailing = 0.0f;
        float mTopUp = 0.0f;
        bool mWindCloses = false;
    };

    struct CombatTuningConfig
    {
        ConnectConfig mConnect;                                // OPENMW_RAGDOLL_CONNECT
        std::array<float, 4> mGore{ 0.0f, 0.35f, 6.0f, 0.0f }; // OPENMW_RAGDOLL_GORE
        bool mHitSounds = false;                               // OPENMW_RAGDOLL_HIT_SOUNDS
        bool mGuardHitSound = false;                           // OPENMW_RAGDOLL_GUARD_HIT_SOUND
        bool mSparks = true;                                   // OPENMW_RAGDOLL_SPARKS
        int mRegionDamageTable = 0;                            // OPENMW_RAGDOLL_REGION_DAMAGE
        std::array<float, 3> mPartialPay{ 0.75f, 0.75f, 0.6f }; // OPENMW_RAGDOLL_PARTIAL_PAY
        std::array<float, 2> mImpactBounce{ 1.0f, 900.0f };    // OPENMW_RAGDOLL_IMPACT_BOUNCE
        std::array<float, 2> mHitStop{ 0.05f, 150.0f };        // OPENMW_RAGDOLL_HITSTOP
        std::array<float, 2> mImpactPush{ 4.0f, 3000.0f };     // OPENMW_RAGDOLL_IMPACT_PUSH
        float mLockoutShare = 1.0f;                            // OPENMW_RAGDOLL_K2_LOCKOUT
        PunchMassSettings mPunchMass;                          // OPENMW_RAGDOLL_K2_PUNCH_MASS
        LodgeSettings mLodge;                                  // OPENMW_RAGDOLL_K2_LODGE
        bool mStrikeGuardContact = true;                       // OPENMW_RAGDOLL_STRIKE_GUARD_CONTACT
    };

    struct SoftRootYieldConfig
    {
        float mDeadZone = 4.0f;
        float mGain = 0.0f;
        float mMaximumSpeed = 250.0f;
    };

    struct LocomotionTuningConfig
    {
        bool mSoftRootEnabled = false;                 // OPENMW_RAGDOLL_SOFT_ROOT
        bool mUseDataFiles = false;                    // OPENMW_RAGDOLL_DATA_FILES
        float mSoftRootInertia = 0.0f;                 // OPENMW_RAGDOLL_SOFT_ROOT_INERTIA
        SoftRootYieldConfig mSoftRootYield;            // OPENMW_RAGDOLL_SOFT_ROOT_YIELD
        bool mDeathCarryTrueCap = false;               // OPENMW_RAGDOLL_DEATH_CARRY_TRUE_CAP
        std::array<float, 2> mDeathDrag{ 3.0f, 2.5f }; // OPENMW_RAGDOLL_DEATH_DRAG
        bool mCorpseFollow = true;                     // OPENMW_RAGDOLL_CORPSE_FOLLOW
    };

    struct KineticConfigSnapshot
    {
        DiagnosticsConfig mDiagnostics;
        BalanceV3Config mBalanceV3;
        WeaponRigConfig mWeaponRig;
        CombatTuningConfig mCombat;
        LocomotionTuningConfig mLocomotion;
        FootfallSettings mFootfall;
    };

    const DiagnosticsConfig& diagnosticsConfig();
    const BalanceV3Config& balanceV3Config();
    const WeaponRigConfig& weaponRigConfig();
    const CombatTuningConfig& combatTuningConfig();
    const LocomotionTuningConfig& locomotionTuningConfig();
    const FootfallSettings& footfallTuningConfig();

    // Captures a value copy of every active domain configuration.
    KineticConfigSnapshot kineticConfigSnapshot();
}

#endif
