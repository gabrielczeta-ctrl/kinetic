#include <ragdollcore/kineticconfig.hpp>

#include <ragdollcore/tuning.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace RagdollCore
{
    const DiagnosticsConfig& diagnosticsConfig()
    {
        static const auto cfg = tuned<DiagnosticsConfig>([] {
            DiagnosticsConfig c;
            c.mReframeIdleOnly = tuningBool("OPENMW_RAGDOLL_REFRAME_IDLE", true);
            c.mCorpseTrace = tuningBool("OPENMW_RAGDOLL_CORPSE_TRACE", false);
            c.mBalanceSigil = tuningBool("OPENMW_RAGDOLL_K2_BALANCE_SIGIL", false);
            return c;
        });
        return cfg.get();
    }

    const BalanceV3Config& balanceV3Config()
    {
        static const auto cfg = tuned<BalanceV3Config>([] {
            BalanceV3Config c;
            c.mStage = tuningInt("OPENMW_RAGDOLL_BALANCE_V3", 0, 0, sBalanceV3Built);
            const unsigned tried = balanceV3StageMask(tuningText("OPENMW_RAGDOLL_BALANCE_V3_TRY"));
            c.mSkippedMask = (sBalanceV3Stopped & ~tried)
                | balanceV3StageMask(tuningText("OPENMW_RAGDOLL_BALANCE_V3_SKIP"));
            c.mFullPhysical = tuningBool("OPENMW_RAGDOLL_FULL_PHYSICAL", false);
            c.mBal7CapsuleMode = tuningInt("OPENMW_RAGDOLL_BAL7_CAPSULE", 1, 0, 2);
            return c;
        });
        return cfg.get();
    }

    const WeaponRigConfig& weaponRigConfig()
    {
        static const auto cfg = tuned<WeaponRigConfig>([] {
            WeaponRigConfig c;
            c.mSwingRigVersion = tuningInt("OPENMW_RAGDOLL_SWING_RIG", 1);
            c.mWeaponMassScale = tuningPositiveFloat("OPENMW_RAGDOLL_WEAPON_MASS_SCALE", 0.08f);
            c.mWeaponClavicleCone = tuningNonNegativeFloat("OPENMW_RAGDOLL_WEAPON_CLAVICLE", 0.5f);
            c.mOneHandWristLoad = tuningBool("OPENMW_RAGDOLL_ONE_HAND_WRIST_LOAD", true);
            if (const char* text = tuningText("OPENMW_RAGDOLL_SWING_LOAD"))
            {
                float exponent = 0.0f;
                float zeta = 0.0f;
                if (std::sscanf(text, "%f,%f", &exponent, &zeta) == 2 && std::isfinite(exponent)
                    && std::isfinite(zeta) && exponent >= 0.0f && zeta >= 0.0f)
                {
                    c.mSwingLoadExponent = exponent;
                    c.mSwingLoadDamping = zeta;
                }
            }
            return c;
        });
        return cfg.get();
    }

    const CombatTuningConfig& combatTuningConfig()
    {
        static const auto cfg = tuned<CombatTuningConfig>([] {
            CombatTuningConfig c;
            if (const char* text = tuningText("OPENMW_RAGDOLL_CONNECT"))
            {
                float window = 0.0f;
                float approach = 60.0f;
                float trailing = 0.35f;
                float topUp = 2.0f;
                float windCloses = 0.0f;
                if (std::sscanf(text, "%f,%f,%f,%f,%f", &window, &approach, &trailing, &topUp, &windCloses) >= 1
                    && std::isfinite(window) && window > 0.0f)
                {
                    c.mConnect.mOn = true;
                    c.mConnect.mWindow = static_cast<std::uint64_t>(std::clamp(window, 1.0f, 12.0f));
                    c.mConnect.mApproach = std::isfinite(approach) ? std::clamp(approach, 0.0f, 400.0f) : 60.0f;
                    c.mConnect.mTrailing = std::isfinite(trailing) ? std::clamp(trailing, 0.0f, 1.0f) : 0.35f;
                    c.mConnect.mTopUp = std::isfinite(topUp) ? std::max(0.0f, topUp) : 2.0f;
                    c.mConnect.mWindCloses = std::isfinite(windCloses) && windCloses > 0.0f;
                }
            }
            if (const char* text = tuningText("OPENMW_RAGDOLL_GORE"))
                std::sscanf(text, "%f,%f,%f,%f", &c.mGore[0], &c.mGore[1], &c.mGore[2], &c.mGore[3]);
            c.mHitSounds = tuningBool("OPENMW_RAGDOLL_HIT_SOUNDS", false);
            c.mGuardHitSound = tuningBool("OPENMW_RAGDOLL_GUARD_HIT_SOUND", false);
            c.mSparks = tuningBool("OPENMW_RAGDOLL_SPARKS", true);
            c.mRegionDamageTable = tuningInt("OPENMW_RAGDOLL_REGION_DAMAGE", 0);
            if (const char* text = tuningText("OPENMW_RAGDOLL_PARTIAL_PAY"))
                std::sscanf(text, "%f,%f,%f", &c.mPartialPay[0], &c.mPartialPay[1], &c.mPartialPay[2]);
            for (float& v : c.mPartialPay)
                v = std::clamp(v, 0.0f, 1.0f);
            if (const char* text = tuningText("OPENMW_RAGDOLL_IMPACT_BOUNCE"))
                std::sscanf(text, "%f,%f", &c.mImpactBounce[0], &c.mImpactBounce[1]);
            if (const char* text = tuningText("OPENMW_RAGDOLL_HITSTOP"))
                std::sscanf(text, "%f,%f", &c.mHitStop[0], &c.mHitStop[1]);
            if (const char* text = tuningText("OPENMW_RAGDOLL_IMPACT_PUSH"))
                std::sscanf(text, "%f,%f", &c.mImpactPush[0], &c.mImpactPush[1]);
            c.mLockoutShare = tuningFloat("OPENMW_RAGDOLL_K2_LOCKOUT", 1.0f, 0.0f, 1.0f);
            {
                std::array<float, 3> list{
                    c.mPunchMass.mMass, c.mPunchMass.mLowControl, c.mPunchMass.mPress ? 1.0f : 0.0f
                };
                tuningList("OPENMW_RAGDOLL_K2_PUNCH_MASS", list);
                c.mPunchMass.mMass = std::isfinite(list[0]) ? std::clamp(list[0], 0.0f, 8.0f) : 0.0f;
                c.mPunchMass.mLowControl = std::isfinite(list[1]) ? std::clamp(list[1], 0.0f, 1.0f) : 1.0f;
                c.mPunchMass.mPress = c.mPunchMass.mMass > 0.0f && list[2] > 0.0f;
            }
            {
                float stab = 0.0f;
                float chop = 0.0f;
                float pass = 0.0f;
                if (const char* text = tuningText("OPENMW_RAGDOLL_K2_LODGE"))
                    std::sscanf(text, "%f,%f,%f", &stab, &chop, &pass);
                c.mLodge.mStab = stab > 0.0f;
                c.mLodge.mChop = chop > 0.0f;
                c.mLodge.mPass = pass > 0.0f;
            }
            c.mStrikeGuardContact = tuningBool("OPENMW_RAGDOLL_STRIKE_GUARD_CONTACT", true);
            return c;
        });
        return cfg.get();
    }

    const LocomotionTuningConfig& locomotionTuningConfig()
    {
        static const auto cfg = tuned<LocomotionTuningConfig>([] {
            LocomotionTuningConfig c;
            c.mSoftRootEnabled = tuningBool("OPENMW_RAGDOLL_SOFT_ROOT", false);
            c.mUseDataFiles = tuningBool("OPENMW_RAGDOLL_DATA_FILES", false);
            c.mSoftRootInertia = tuningFloat("OPENMW_RAGDOLL_SOFT_ROOT_INERTIA", 0.0f);
            if (const char* text = tuningText("OPENMW_RAGDOLL_SOFT_ROOT_YIELD"))
                std::sscanf(text, "%f,%f,%f", &c.mSoftRootYield.mDeadZone, &c.mSoftRootYield.mGain,
                    &c.mSoftRootYield.mMaximumSpeed);
            c.mDeathCarryTrueCap = tuningBool("OPENMW_RAGDOLL_DEATH_CARRY_TRUE_CAP", false);
            if (const char* text = tuningText("OPENMW_RAGDOLL_DEATH_DRAG"))
                std::sscanf(text, "%f,%f", &c.mDeathDrag[0], &c.mDeathDrag[1]);
            c.mCorpseFollow = tuningBool("OPENMW_RAGDOLL_CORPSE_FOLLOW", true);
            return c;
        });
        return cfg.get();
    }

    const FootfallSettings& footfallTuningConfig()
    {
        static const auto cfg = tuned<FootfallSettings>([] { return FootfallSettings::fromEnvironment(); });
        return cfg.get();
    }

    KineticConfigSnapshot kineticConfigSnapshot()
    {
        return KineticConfigSnapshot{
            diagnosticsConfig(),
            balanceV3Config(),
            weaponRigConfig(),
            combatTuningConfig(),
            locomotionTuningConfig(),
            footfallTuningConfig(),
        };
    }
}
