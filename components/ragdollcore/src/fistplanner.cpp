#include <ragdollcore/fistplanner.hpp>
#include <ragdollcore/swingstats.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace RagdollCore
{
    namespace
    {
        constexpr float sDegToRad = std::numbers::pi_v<float> / 180.0f;

        std::size_t findFistLineIndex(std::string_view name) noexcept
        {
            const WheelLines& lines = fistLines();
            for (std::size_t i = 0; i < lines.size(); ++i)
                if (lines[i].mName == name)
                    return i;
            return 0;
        }

        // Learnable multi-hand unarmed strings per NPC fighting style.
        constexpr std::array<UnarmedString, 3> sBoxingStrings{ {
            { "boxing_1_2_hook", 3, { {
                { FistHand::Left, "cross", PunchKind::Straight, true, false, 0.22f, 0.0f },
                { FistHand::Right, "cross", PunchKind::Straight, false, false, 0.14f, 0.25f },
                { FistHand::Left, "hook", PunchKind::Hook, false, true, 0.16f, 0.55f },
            } } },
            { "boxing_double_jab_cross", 3, { {
                { FistHand::Left, "cross", PunchKind::Straight, true, false, 0.22f, 0.0f },
                { FistHand::Left, "cross", PunchKind::Straight, true, false, 0.11f, 0.10f },
                { FistHand::Right, "long cross", PunchKind::Straight, false, true, 0.16f, 0.65f },
            } } },
            { "boxing_body_uppercut", 4, { {
                { FistHand::Left, "cross", PunchKind::Straight, true, false, 0.22f, 0.0f },
                { FistHand::Right, "body", PunchKind::Body, false, false, 0.14f, 0.25f },
                { FistHand::Left, "hook", PunchKind::Hook, false, false, 0.15f, 0.35f },
                { FistHand::Right, "uppercut", PunchKind::Uppercut, false, true, 0.18f, 0.70f },
            } } },
        } };

        constexpr std::array<UnarmedString, 3> sBrawlerStrings{ {
            { "brawler_hook_overhand", 3, { {
                { FistHand::Left, "hook", PunchKind::Hook, false, false, 0.26f, 0.25f },
                { FistHand::Right, "overhand", PunchKind::Hook, false, false, 0.18f, 0.65f },
                { FistHand::Left, "backfist", PunchKind::Hook, false, true, 0.16f, 0.45f },
            } } },
            { "brawler_haymaker_rush", 3, { {
                { FistHand::Right, "long cross", PunchKind::Straight, false, false, 0.26f, 0.30f },
                { FistHand::Left, "hook", PunchKind::Hook, false, false, 0.16f, 0.40f },
                { FistHand::Right, "uppercut", PunchKind::Uppercut, false, true, 0.18f, 0.75f },
            } } },
            { "brawler_double_hooks", 3, { {
                { FistHand::Left, "hook", PunchKind::Hook, false, false, 0.25f, 0.20f },
                { FistHand::Right, "hook", PunchKind::Hook, false, false, 0.17f, 0.45f },
                { FistHand::Right, "overhand", PunchKind::Hook, false, true, 0.20f, 0.80f },
            } } },
        } };

        constexpr std::array<UnarmedString, 3> sMonkStrings{ {
            { "monk_palm_flurry", 4, { {
                { FistHand::Left, "cross", PunchKind::Straight, true, false, 0.20f, 0.0f },
                { FistHand::Right, "cross", PunchKind::Straight, false, false, 0.12f, 0.20f },
                { FistHand::Left, "backfist", PunchKind::Hook, false, false, 0.13f, 0.30f },
                { FistHand::Right, "long cross", PunchKind::Straight, false, true, 0.15f, 0.60f },
            } } },
            { "monk_ribs_chin", 3, { {
                { FistHand::Left, "cross", PunchKind::Straight, true, false, 0.20f, 0.0f },
                { FistHand::Right, "body", PunchKind::Body, false, false, 0.13f, 0.30f },
                { FistHand::Left, "uppercut", PunchKind::Uppercut, false, true, 0.15f, 0.65f },
            } } },
            { "monk_twin_strikes", 3, { {
                { FistHand::Left, "body", PunchKind::Body, false, false, 0.22f, 0.15f },
                { FistHand::Right, "hook", PunchKind::Hook, false, false, 0.14f, 0.35f },
                { FistHand::Left, "long cross", PunchKind::Straight, false, true, 0.15f, 0.60f },
            } } },
        } };

        constexpr std::array<UnarmedString, 3> sBeastStrings{ {
            { "beast_feral_rake", 4, { {
                { FistHand::Left, "cross", PunchKind::Straight, true, false, 0.21f, 0.10f },
                { FistHand::Right, "hook", PunchKind::Hook, false, false, 0.13f, 0.30f },
                { FistHand::Left, "hook", PunchKind::Hook, false, false, 0.14f, 0.35f },
                { FistHand::Right, "overhand", PunchKind::Hook, false, true, 0.16f, 0.65f },
            } } },
            { "beast_rend_cross", 3, { {
                { FistHand::Left, "hook", PunchKind::Hook, false, false, 0.22f, 0.20f },
                { FistHand::Right, "hook", PunchKind::Hook, false, false, 0.14f, 0.35f },
                { FistHand::Right, "long cross", PunchKind::Straight, false, true, 0.16f, 0.60f },
            } } },
            { "beast_low_pounce", 3, { {
                { FistHand::Left, "cross", PunchKind::Straight, true, false, 0.21f, 0.05f },
                { FistHand::Right, "uppercut", PunchKind::Uppercut, false, false, 0.15f, 0.40f },
                { FistHand::Left, "hook", PunchKind::Hook, false, true, 0.16f, 0.55f },
            } } },
        } };

        constexpr std::array<UnarmedString, 2> sUntrainedStrings{ {
            { "untrained_slaps", 2, { {
                { FistHand::Right, "overhand hook", PunchKind::Hook, false, false, 0.34f, 0.10f },
                { FistHand::Left, "backfist", PunchKind::Hook, false, false, 0.24f, 0.10f },
            } } },
            { "untrained_flail", 2, { {
                { FistHand::Left, "hook", PunchKind::Hook, false, false, 0.34f, 0.10f },
                { FistHand::Right, "hook", PunchKind::Hook, false, false, 0.26f, 0.15f },
            } } },
        } };

        float nextRand01(std::uint32_t& state) noexcept
        {
            state = state * 1664525u + 1013904223u;
            return static_cast<float>((state >> 8) & 0xFFFFFFu) / static_cast<float>(0x1000000u);
        }

        JPH::Vec3 fistKnuckleDirAt(const AttackLine& rightLine, FistHand hand, FistHandStage stage, float u)
        {
            const AttackLine line = hand == FistHand::Left ? mirroredLine(rightLine) : rightLine;
            const auto& keys = (stage == FistHandStage::Wind) ? line.mWind : line.mCut;
            if (keys.empty())
                return JPH::Vec3::sAxisY();
            if (stage == FistHandStage::Hold || stage == FistHandStage::Recover)
                return keys.back().mBlade.NormalizedOr(JPH::Vec3::sAxisY());
            const float s = std::clamp(u, 0.0f, 1.0f);
            std::size_t i = 0;
            while (i + 2 < keys.size() && s > keys[i + 1].mS)
                ++i;
            const ChamberKey& a = keys[i];
            const ChamberKey& b = keys[std::min(i + 1, keys.size() - 1)];
            const float t = std::clamp((s - a.mS) / std::max(1e-4f, b.mS - a.mS), 0.0f, 1.0f);
            return (a.mBlade + (b.mBlade - a.mBlade) * t).NormalizedOr(JPH::Vec3::sAxisY());
        }
    }

    const UnarmedString& selectUnarmedString(
        UnarmedStance stance, std::uint32_t fighterKey, std::uint32_t exchangeIndex) noexcept
    {
        const std::uint32_t h = fighterKey + exchangeIndex;
        switch (stance)
        {
            case UnarmedStance::Untrained:
                return sUntrainedStrings[h % sUntrainedStrings.size()];
            case UnarmedStance::Brawler:
                return sBrawlerStrings[h % sBrawlerStrings.size()];
            case UnarmedStance::Monk:
                return sMonkStrings[h % sMonkStrings.size()];
            case UnarmedStance::Beast:
                return sBeastStrings[h % sBeastStrings.size()];
            case UnarmedStance::Boxing:
            default:
                return sBoxingStrings[h % sBoxingStrings.size()];
        }
    }

    UnarmedStringStep unarmedStringStepAt(const UnarmedString& seq, int stepIndex) noexcept
    {
        const int clamped = std::clamp(stepIndex, 0, std::max(0, seq.mLength - 1));
        return seq.mSteps[static_cast<std::size_t>(clamped)];
    }

    FistSweepBucket classifyFistSweepTarget(const FistSweepTargetPart& part) noexcept
    {
        if (part.mIsShield)
        {
            if (!part.mShieldActive || part.mGuardPassed)
                return FistSweepBucket::Skip;
            return part.mGuardActive ? FistSweepBucket::Guard : FistSweepBucket::PassiveShield;
        }
        if (part.mIsWeapon)
        {
            if (!part.mWeaponActive || !part.mGuardActive || part.mGuardPassed)
                return FistSweepBucket::Skip;
            return FistSweepBucket::Guard;
        }
        return FistSweepBucket::Body;
    }

    const char* fistMetKindName(FistMetKind kind) noexcept
    {
        switch (kind)
        {
            case FistMetKind::Body:
                return "body";
            case FistMetKind::Guard:
                return "guard";
            case FistMetKind::Shield:
                return "shield";
            case FistMetKind::None:
            default:
                return "none";
        }
    }

    float npcPowerPunchChance(float h2hSkill, float fatigueRatio, const UnarmedStringStep& step) noexcept
    {
        const float skill01 = std::isfinite(h2hSkill) ? std::clamp(h2hSkill / 100.0f, 0.0f, 1.0f) : 0.0f;
        const float fat01 = std::isfinite(fatigueRatio) ? std::clamp(fatigueRatio, 0.0f, 1.0f) : 0.0f;
        if (fat01 < 0.20f)
            return 0.0f;
        const float fatFactor = std::clamp((fat01 - 0.20f) / 0.80f, 0.0f, 1.0f);
        const float baseSkill = 0.12f + 0.68f * skill01;
        const float beatBias = step.mIsFinisher ? 1.15f
            : step.mIsJab                       ? 0.40f
                                                : (0.70f + 0.45f * std::clamp(step.mPower, 0.0f, 1.0f));
        return std::clamp(baseSkill * beatBias * fatFactor, 0.0f, 0.90f);
    }

    FistSteerPunch chooseNpcFistPunch(
        const UnarmedStringStep& step, int comboBeat, float h2hSkill, float fatigueRatio, float draw01) noexcept
    {
        const float skill01 = std::isfinite(h2hSkill) ? std::clamp(h2hSkill / 100.0f, 0.0f, 1.0f) : 0.0f;
        const float fat01 = std::isfinite(fatigueRatio) ? std::clamp(fatigueRatio, 0.0f, 1.0f) : 0.0f;
        const float draw = std::isfinite(draw01) ? std::clamp(draw01, 0.0f, 1.0f) : 1.0f;
        const float chance = npcPowerPunchChance(h2hSkill, fatigueRatio, step);

        FistSteerPunch p;
        p.mHand = step.mHand;
        p.mComboBeat = std::max(0, comboBeat) % 4;
        if (draw < chance)
        {
            const std::string_view lineName = step.mLineName ? std::string_view(step.mLineName) : std::string_view("cross");
            const bool upgradeJabLine = step.mIsJab && lineName == "cross";
            p.mLine = findFistLineIndex(upgradeJabLine ? std::string_view("long cross") : lineName);
            p.mKind = step.mKind;
            const float strength = std::clamp(0.35f + 0.45f * skill01 + 0.20f * fat01, 0.35f, 1.0f);
            p.mPower = std::clamp(std::max(step.mPower, strength), 0.35f, 1.0f);
            p.mWound = true;
            p.mCoilPrewound = 0.0f;
            p.mRapidCombo = false;
            p.mIsJab = false;
            p.mIsFinisher = step.mIsFinisher || p.mPower >= 0.72f;
        }
        else
        {
            p.mKind = PunchKind::Straight;
            p.mLine = findFistLineIndex("cross");
            p.mIsJab = true;
            p.mIsFinisher = false;
            p.mPower = 0.0f;
            p.mWound = false;
            p.mCoilPrewound = 0.0f;
            p.mRapidCombo = true;
        }
        return p;
    }

    float fistSkillCadenceScale(float h2hSkill) noexcept
    {
        if (!std::isfinite(h2hSkill))
            return 1.0f;
        const float s = std::clamp(h2hSkill, 0.0f, 120.0f);
        if (s <= 30.0f)
            return 0.76f + 0.24f * (s / 30.0f);
        if (s <= 100.0f)
            return 1.00f + 1.00f * ((s - 30.0f) / 70.0f);
        return std::min(2.20f, 2.00f + 0.20f * ((s - 100.0f) / 20.0f));
    }

    PunchTiming computeSymmetricFistTiming(PunchKind kind, bool isJab, bool isFinisher, float power, float control,
        float h2hSkill, float fatigueRatio, UnarmedStance stance, bool rapidCombo, float coilPrewound,
        float speedScale) noexcept
    {
        const UnarmedStanceProfile& prof = unarmedStanceProfile(stance);
        const float c = std::isfinite(control) ? std::clamp(control, 0.0f, 1.0f) : 1.0f;
        const float p = std::isfinite(power) ? std::clamp(power, 0.0f, 1.0f) : 0.0f;
        const float spd = std::isfinite(speedScale) ? std::clamp(speedScale, 0.55f, 1.85f) : 1.0f;

        // Cadence rate anchored to vanilla Morrowind H2H (~0.53 s/punch) at skill 30
        // and 2.0x (~0.26 s/punch) at skill 100, scaled symmetrically on both hands.
        const float cadence = std::clamp(
            fistSkillCadenceScale(h2hSkill) * fatigueCadenceScale(fatigueRatio) * spd, 0.48f, 2.35f);
        const float invCadence = 1.0f / cadence;
        const float controlSlow = 1.0f + 0.06f * (1.0f - c);

        PunchTiming t;
        if (rapidCombo)
        {
            // Level 30 (cadence = 1.0) base timings match vanilla Morrowind H2H
            // (~0.53 s average across 4-beat Jab/Cross/Hook/Finisher rhythm);
            // Level 100 (cadence = 2.0) halves cycle duration to ~0.264 s (~3.8/s).
            if (isJab)
            {
                // Lead jab ("POP"): zero-telegraph snap, fast extension & crisp whip-back
                // so the arm snaps straight home to guard right after impact!
                t = { 0.085f, 0.145f, 0.115f, 0.50f, 0.052f };
            }
            else if (isFinisher)
            {
                // Combo finisher ("BOOM"): heavier torque & punchy snap-back
                t = { 0.195f, 0.205f, 0.200f, 1.15f, 0.110f };
            }
            else if (kind == PunchKind::Hook || kind == PunchKind::Uppercut)
            {
                // Hook / Uppercut ("CRACK"): arcing sweep with snappy retraction
                t = { 0.175f, 0.195f, 0.180f, 0.95f, 0.095f };
            }
            else if (kind == PunchKind::Body)
            {
                // Body rip: compact rib snap & rapid pull-back
                t = { 0.145f, 0.170f, 0.155f, 0.80f, 0.082f };
            }
            else
            {
                // Rear cross ("CRACK!"): crisp hip-driven straight & fast recovery
                t = { 0.145f, 0.175f, 0.160f, 0.88f, 0.090f };
            }
            t.mWind = std::max(0.045f, t.mWind * prof.mWindScale * controlSlow * invCadence);
            t.mCut = std::max(0.065f, t.mCut * prof.mCutScale * controlSlow * invCadence);
            t.mHold = std::max(0.028f, t.mHold * prof.mCutScale * invCadence);
            t.mBack = std::max(0.060f, t.mBack * prof.mBackScale * invCadence);
            return t;
        }

        // Charged / coiled power punches: visual coil pre-winds up to 55% of windup,
        // skill scales speed up to 1.85x, and brisk retraction snaps back to guard cleanly.
        const float powerInv = 1.0f / std::clamp(cadence, 0.65f, 1.85f);
        switch (kind)
        {
            case PunchKind::Hook:
            case PunchKind::Uppercut:
                t = { 0.210f + 0.075f * p, 0.195f + 0.030f * p, 0.195f + 0.035f * p, 1.25f + 1.35f * p,
                    0.110f + 0.025f * p };
                break;
            case PunchKind::Body:
                t = { 0.185f + 0.065f * p, 0.180f + 0.025f * p, 0.175f + 0.030f * p, 1.15f + 1.25f * p,
                    0.100f + 0.020f * p };
                break;
            default:
                t = { 0.195f + 0.070f * p, 0.185f + 0.030f * p, 0.185f + 0.030f * p, 1.15f + 1.35f * p,
                    0.105f + 0.025f * p };
                break;
        }
        const float coil = std::isfinite(coilPrewound) ? std::clamp(coilPrewound, 0.0f, 1.0f) : 0.0f;
        t.mWind = std::max(0.065f, t.mWind * prof.mWindScale * controlSlow * powerInv * (1.0f - 0.55f * coil));
        t.mCut = std::max(0.085f, t.mCut * prof.mCutScale * controlSlow * powerInv);
        t.mHold = std::max(0.055f, t.mHold * prof.mCutScale * powerInv);
        t.mBack = std::max(0.085f, t.mBack * prof.mBackScale * powerInv);
        return t;
    }

    float computeFistComboGap(PunchKind kind, bool isJab, bool isFinisher, float h2hSkill, float fatigueRatio,
        UnarmedStance stance, float speedScale) noexcept
    {
        const UnarmedStanceProfile& prof = unarmedStanceProfile(stance);
        const float spd = std::isfinite(speedScale) ? std::clamp(speedScale, 0.55f, 1.85f) : 1.0f;
        const float cadence = std::clamp(
            fistSkillCadenceScale(h2hSkill) * fatigueCadenceScale(fatigueRatio) * spd, 0.48f, 2.35f);

        // Level 30 (cadence = 1.0): alternating light jabs run at 0.50 s/punch
        // (matching vanilla Morrowind H2H 0.533 s); Level 100 halves every gap (2.0x!).
        // Follow-up Aim Wheel power flicks ignore the tap gap for instant Jab -> Power combos.
        float base = 0.530f;
        if (isJab)
            base = 0.500f;
        else if (isFinisher)
            base = 0.585f;
        else if (kind == PunchKind::Hook || kind == PunchKind::Uppercut)
            base = 0.545f;
        else if (kind == PunchKind::Body)
            base = 0.500f;

        return std::clamp(base * prof.mCutScale / cadence, 0.12f, 0.95f);
    }

    JPH::Vec3 FistStrikePlanner::guardHandChest(
        std::size_t side, UnarmedStance stance, const JPH::Vec3& shoulder, float armLength, bool tightShell,
        float stanceSign)
    {
        const UnarmedStanceProfile& prof = unarmedStanceProfile(stance);
        const float len = std::max(14.0f, armLength);
        if (tightShell)
        {
            // High compact forearm/cheek boxing shell protecting jaw & ribs
            // while keeping the center viewport sightline open.
            const float sign = (side == 0) ? -1.0f : 1.0f;
            return JPH::Vec3(shoulder.GetX() * 0.52f + sign * 2.5f,
                shoulder.GetY() + 0.46f * len,
                shoulder.GetZ() + 0.24f * len);
        }
        // Smoothly interpolate lead vs rear guard offsets by switch-hitter polarity:
        //   stanceSign = -1 (Orthodox): Left = lead (prof.mLeftGuard), Right = rear (prof.mRightGuard)
        //   stanceSign = +1 (Southpaw): Right = lead (prof.mLeftGuard), Left = rear (prof.mRightGuard)
        const float s = std::isfinite(stanceSign) ? std::clamp(stanceSign, -1.0f, 1.0f) : -1.0f;
        const float southpaw01 = 0.5f * (s + 1.0f);
        const float leadWeight = (side == 0) ? (1.0f - southpaw01) : southpaw01;
        const std::array<float, 3> g{
            prof.mRightGuard[0] + (prof.mLeftGuard[0] - prof.mRightGuard[0]) * leadWeight,
            prof.mRightGuard[1] + (prof.mLeftGuard[1] - prof.mRightGuard[1]) * leadWeight,
            prof.mRightGuard[2] + (prof.mLeftGuard[2] - prof.mRightGuard[2]) * leadWeight,
        };
        const float inwardSign = (side == 0) ? 1.0f : -1.0f;
        return JPH::Vec3(
            shoulder.GetX() + inwardSign * g[1] * len,
            shoulder.GetY() + g[0] * len,
            shoulder.GetZ() + g[2] * len);
    }

    JPH::Vec3 FistStrikePlanner::guardPoleChest(std::size_t side, UnarmedStance stance, bool tightShell)
    {
        if (tightShell)
            return JPH::Vec3(side == 0 ? -0.35f : 0.35f, 0.10f, -0.93f).Normalized();
        const UnarmedStanceProfile& prof = unarmedStanceProfile(stance);
        return JPH::Vec3(side == 0 ? -prof.mElbowFlare : prof.mElbowFlare, -0.15f, -prof.mElbowDown).Normalized();
    }

    void FistStrikePlanner::reset()
    {
        mHands = {};
        mLastComboGap = 0.28f;
        mGuardRaiseTime = 0.0f;
        mWasGuarding = false;
        mNpcStringStep = 0;
        mNpcChainRemaining = 0;
        mNpcChainWait = 0.0f;
    }

    void FistStrikePlanner::triggerParryDeflect(int side)
    {
        const std::size_t s = (side == 0) ? 0u : 1u;
        HandState& h = mHands[s];
        h.mParrySweepTime = 0.24f;
        h.mKnockTime = 0.0f;
        h.mKnockOffset = JPH::Vec3::sZero();
        if (h.mStage != FistHandStage::Guard)
        {
            h.mStage = FistHandStage::Guard;
            h.mTime = 0.0f;
            h.mCutStarted = false;
        }
    }

    void FistStrikePlanner::knockBack(int hand, const JPH::Vec3& offsetChest, bool endStroke)
    {
        for (std::size_t side = 0; side < 2; ++side)
        {
            if (hand >= 0 && static_cast<std::size_t>(hand) != side)
                continue;
            HandState& h = mHands[side];
            h.mKnockOffset = offsetChest;
            h.mKnockTime = 0.18f;
            if (endStroke && h.mStage != FistHandStage::Guard)
            {
                h.mStage = FistHandStage::Recover;
                h.mTime = h.mTiming.mWind + h.mTiming.mCut + h.mTiming.mHold;
            }
        }
        if (endStroke)
            mNpcChainRemaining = 0;
    }

    void FistStrikePlanner::startPunch(std::size_t side, const FistSteerPunch& punch, const FistPlannerInput& input,
        bool isNpcOpener, float npcMinWind, FistPlannerOutput& output)
    {
        HandState& h = mHands[side];
        const WheelLines& lines = fistLines();
        h.mLineIndex = std::min(punch.mLine, lines.size() - 1);
        h.mKind = punch.mKind;
        h.mIsJab = punch.mIsJab;
        h.mIsFinisher = punch.mIsFinisher;
        h.mJabFollowUp = input.mJabPrimed && !punch.mIsJab;
        h.mWound = punch.mWound;
        h.mRapidCombo = punch.mRapidCombo;
        h.mPower = std::clamp(punch.mPower + (h.mJabFollowUp ? 0.15f : 0.0f), 0.0f, 1.0f);
        h.mComboBeat = punch.mComboBeat;
        const float jabBoost = h.mJabFollowUp ? 1.16f : 1.0f;
        h.mTiming = computeSymmetricFistTiming(h.mKind, h.mIsJab, h.mIsFinisher, h.mPower, input.mControl,
            input.mSkill, input.mFatigue, input.mStance, h.mRapidCombo, punch.mCoilPrewound,
            input.mSpeedScale * jabBoost);
        if (h.mJabFollowUp)
            output.mConsumedJabPrime = true;

        if (!input.mPlayer && isNpcOpener && npcMinWind > h.mTiming.mWind)
            h.mTiming.mWind = npcMinWind;
        if (h.mWound && input.mWoundMinCut > 0.0f)
            h.mTiming.mCut = woundStrikeSeconds(h.mTiming.mCut, h.mKind, input.mWoundMinCut);

        h.mFrom.reset();
        if (punch.mWound && punch.mCoilPrewound >= 0.30f)
            h.mFrom = punch.mFrom;
        else if (h.mHasLastPose && h.mStage == FistHandStage::Recover)
            h.mFrom = h.mLastHand;

        h.mStage = FistHandStage::Wind;
        h.mTime = 0.0f;
        h.mCutStarted = false;
        h.mKnockTime = 0.0f;
        h.mKnockOffset = JPH::Vec3::sZero();
        ++h.mSerial;

        mLastComboGap = computeFistComboGap(
            h.mKind, h.mIsJab, h.mIsFinisher, input.mSkill, input.mFatigue, input.mStance, input.mSpeedScale);
        output.mBobTriggered = true;
        output.mBobBeat = h.mComboBeat;
        output.mBobPower = h.mWound || h.mIsFinisher;
    }

    FistPlannerOutput FistStrikePlanner::step(const FistPlannerInput& input)
    {
        FistPlannerOutput output;
        const float dt = std::isfinite(input.mDt) ? std::clamp(input.mDt, 0.0f, 0.1f) : 0.0f;
        const WheelLines& lines = fistLines();

        // Guarding, shoving, or blocked cancels any unlaunched windups cleanly.
        if (input.mGuardActive || input.mShoveActive || input.mBlocked)
        {
            for (std::size_t side = 0; side < 2; ++side)
            {
                HandState& h = mHands[side];
                if (h.mStage == FistHandStage::Wind || h.mStage == FistHandStage::Cut || h.mStage == FistHandStage::Hold)
                    h.mStage = FistHandStage::Guard;
                else if (h.mStage == FistHandStage::Recover)
                    h.mStage = FistHandStage::Guard;
                h.mTime = 0.0f;
                h.mCutStarted = false;
                h.mPower = 0.0f;
                h.mJabFollowUp = false;
            }
            mNpcChainRemaining = 0;
            mNpcChainWait = 0.0f;
        }
        else if (input.mPlayer)
        {
            if (input.mLeftPunch)
                startPunch(0, *input.mLeftPunch, input, false, 0.0f, output);
            if (input.mRightPunch)
                startPunch(1, *input.mRightPunch, input, false, 0.0f, output);
        }
        else
        {
            // NPC learnable multi-hand unarmed strings!
            if (input.mNpcStrikePulse && !anyBusy())
            {
                ++mNpcExchangeIndex;
                mNpcStringStep = 0;
                const UnarmedString& seq = selectUnarmedString(input.mStance, input.mNpcFighterKey, mNpcExchangeIndex);
                if (mNpcRng == 0x9E3779B9u)
                    mNpcRng ^= (input.mNpcFighterKey * 2654435761u) + 17u;
                // Skilled fighters chain 2-4 beat combos; untrained throw 1-2 slaps.
                const float skill01 = std::clamp(input.mSkill / 100.0f, 0.0f, 1.0f);
                const float chainProb = std::clamp(input.mNpcComboChance * (0.45f + 0.55f * skill01)
                        * std::clamp(input.mFatigue + 0.25f, 0.25f, 1.0f),
                    0.0f, 0.92f);
                int beats = 1;
                while (beats < seq.mLength && nextRand01(mNpcRng) < chainProb)
                    ++beats;
                mNpcChainRemaining = beats - 1;
                mNpcChainWait = 0.0f;

                const UnarmedStringStep step0 = unarmedStringStepAt(seq, 0);
                const FistSteerPunch p
                    = chooseNpcFistPunch(step0, 0, input.mSkill, input.mFatigue, nextRand01(mNpcRng));
                const std::size_t side = (p.mHand == FistHand::Left) ? 0u : 1u;
                startPunch(side, p, input, true, std::max(input.mNpcOpenerMinWind, step0.mMinWind), output);
            }
            else if (mNpcChainRemaining > 0)
            {
                if (!anyBusy())
                {
                    mNpcChainWait += dt;
                    if (mNpcChainWait >= 0.04f)
                    {
                        ++mNpcStringStep;
                        --mNpcChainRemaining;
                        mNpcChainWait = 0.0f;
                        const UnarmedString& seq
                            = selectUnarmedString(input.mStance, input.mNpcFighterKey, mNpcExchangeIndex);
                        const UnarmedStringStep stepN = unarmedStringStepAt(seq, mNpcStringStep);
                        const FistSteerPunch p
                            = chooseNpcFistPunch(stepN, mNpcStringStep, input.mSkill, input.mFatigue, nextRand01(mNpcRng));
                        const std::size_t side = (p.mHand == FistHand::Left) ? 0u : 1u;
                        startPunch(side, p, input, false, stepN.mMinWind, output);
                    }
                }
            }
        }

        if (input.mGuardActive)
        {
            if (!mWasGuarding)
                mGuardRaiseTime = 0.0f;
            else
                mGuardRaiseTime += dt;
        }
        else
        {
            mGuardRaiseTime = 0.0f;
        }
        mWasGuarding = input.mGuardActive;

        float totalTwistDeg = 0.0f;
        for (std::size_t side = 0; side < 2; ++side)
        {
            HandState& h = mHands[side];
            FistHandOutput& out = output.mHands[side];
            const FistHand handEnum = (side == 0) ? FistHand::Left : FistHand::Right;
            const auto& holdOpt = (side == 0) ? input.mLeftHold : input.mRightHold;

            if (h.mKnockTime > 0.0f)
                h.mKnockTime = std::max(0.0f, h.mKnockTime - dt);
            if (h.mParrySweepTime > 0.0f)
                h.mParrySweepTime = std::max(0.0f, h.mParrySweepTime - dt);

            const JPH::Vec3 knock = (h.mKnockTime > 0.0f) ? (h.mKnockOffset * (h.mKnockTime / 0.18f)) : JPH::Vec3::sZero();

            // Active bare-hand parry deflect sweep (0.24 s): crisp outward open-palm
            // slap that clears an incoming punch or blade off-line, then snaps back
            // to ready guard so the player can immediately fire a counter-punch!
            if (h.mParrySweepTime > 0.0f && !input.mShoveActive && h.mStage == FistHandStage::Guard)
            {
                const float elapsed = std::clamp(0.24f - h.mParrySweepTime, 0.0f, 0.24f);
                const float sign = (side == 0) ? -1.0f : 1.0f;
                const JPH::Vec3 baseGuard
                    = guardHandChest(side, input.mStance, input.mShoulder[side], input.mArmLength[side],
                        input.mGuardActive, input.mStanceSign);
                // 0..0.09 s explosive brush across & outward; 0.09..0.24 s crisp recovery.
                float sweepEnv = 0.0f;
                float crossBias = 0.0f;
                if (elapsed < 0.09f)
                {
                    const float u = elapsed / 0.09f;
                    sweepEnv = u * (2.0f - u);
                    crossBias = std::sin(u * 3.1415926f) * 0.35f;
                }
                else
                {
                    const float u = std::clamp((elapsed - 0.09f) / 0.15f, 0.0f, 1.0f);
                    sweepEnv = (1.0f - u) * (1.0f - u);
                }
                // Starts slightly inside centerline (meeting the blow), sweeps sharply forward & outward!
                const JPH::Vec3 deflectOffset(
                    sign * (15.0f * sweepEnv - 6.0f * crossBias),
                    17.0f * sweepEnv,
                    5.5f * sweepEnv);
                out.mStage = FistHandStage::Guard;
                out.mHand = baseGuard + deflectOffset;
                out.mPole = JPH::Vec3(sign * (0.55f + 0.25f * sweepEnv), 0.15f, -0.80f).Normalized();
                out.mKnuckleDir = JPH::Vec3(sign * 0.55f * sweepEnv, 0.72f, 0.45f).Normalized();
                out.mTwistDegrees = sign * 18.0f * sweepEnv;
                totalTwistDeg += out.mTwistDegrees;
                h.mLastHand = out.mHand;
                h.mLastPole = out.mPole;
                h.mHasLastPose = true;
                continue;
            }

            if (input.mShoveActive)
            {
                // Two-hand chest shove thrust straight ahead from guard.
                const float sign = (side == 0) ? -1.0f : 1.0f;
                const float len = std::max(14.0f, input.mArmLength[side]);
                out.mStage = FistHandStage::Cut;
                out.mHand = JPH::Vec3(input.mShoulder[side].GetX() * 0.65f + sign * 3.0f,
                    input.mShoulder[side].GetY() + 0.92f * len,
                    input.mShoulder[side].GetZ() + 0.04f * len);
                out.mPole = JPH::Vec3(sign * 0.45f, -0.10f, -0.88f).Normalized();
                out.mKnuckleDir = JPH::Vec3::sAxisY();
                out.mStriking = false;
                h.mLastHand = out.mHand;
                h.mLastPole = out.mPole;
                h.mHasLastPose = true;
                continue;
            }

            if (input.mGuardActive)
            {
                out.mStage = FistHandStage::Guard;
                if (input.mPalmOverride && input.mPalmHand[side])
                {
                    out.mHand = *input.mPalmHand[side] + knock;
                    out.mPole = input.mPalmPole[side];
                }
                else
                {
                    JPH::Vec3 gHand = guardHandChest(
                        side, input.mStance, input.mShoulder[side], input.mArmLength[side], true, input.mStanceSign);
                    // Active RMB tap parry-check gesture during the first 0.20 s of raising guard:
                    // active lead palm snaps forward & slightly outward like a martial-arts check!
                    if (input.mTimedParryWindow && mGuardRaiseTime < 0.20f)
                    {
                        const float u = std::clamp(mGuardRaiseTime / 0.20f, 0.0f, 1.0f);
                        const float checkEnv = std::sin(u * 3.1415926f);
                        const std::size_t leadSide = (input.mStanceSign > 0.0f) ? 1u : 0u;
                        const float outSign = (side == 0) ? -1.0f : 1.0f;
                        if (side == leadSide)
                        {
                            gHand += JPH::Vec3(outSign * 4.5f * checkEnv, 8.5f * checkEnv, 3.0f * checkEnv);
                            out.mTwistDegrees = outSign * 8.0f * checkEnv;
                            totalTwistDeg += out.mTwistDegrees;
                        }
                        else
                        {
                            gHand += JPH::Vec3(outSign * 2.0f * checkEnv, 3.5f * checkEnv, 1.5f * checkEnv);
                        }
                    }
                    out.mHand = gHand + knock;
                    out.mPole = guardPoleChest(side, input.mStance, true);
                }
                out.mKnuckleDir = JPH::Vec3(0.0f, 0.55f, 0.83f).Normalized();
                h.mLastHand = out.mHand;
                h.mLastPole = out.mPole;
                h.mHasLastPose = true;
                continue;
            }

            if (h.mStage == FistHandStage::Guard)
            {
                if (holdOpt)
                {
                    // Coiling a power punch on this hand while LMB is held!
                    out.mStage = FistHandStage::Wind;
                    out.mHand = holdOpt->mHand + knock;
                    out.mPole = holdOpt->mPole;
                    out.mKnuckleDir = JPH::Vec3(0.0f, 0.60f, 0.80f).Normalized();
                    out.mTwistDegrees = holdOpt->mTwist / sDegToRad;
                    out.mStageProgress = holdOpt->mAmount;
                    totalTwistDeg += out.mTwistDegrees;
                }
                else
                {
                    out.mStage = FistHandStage::Guard;
                    const HandState& other = mHands[1u - side];
                    const bool otherPunching = other.mStage == FistHandStage::Wind
                        || other.mStage == FistHandStage::Cut || other.mStage == FistHandStage::Hold;
                    JPH::Vec3 gHand = guardHandChest(
                        side, input.mStance, input.mShoulder[side], input.mArmLength[side], false, input.mStanceSign);
                    JPH::Vec3 gPole = guardPoleChest(side, input.mStance, false);
                    if (otherPunching)
                    {
                        // Active boxer's cheek-tuck: pull the non-punching hand crisply
                        // back against the jaw/cheek (below forehead) with elbow tucked cleanly!
                        const float sign = (side == 0) ? -1.0f : 1.0f;
                        const JPH::Vec3 cheekHand(
                            input.mShoulder[side].GetX() * 0.62f + sign * 2.0f,
                            input.mShoulder[side].GetY() + 0.36f * std::max(14.0f, input.mArmLength[side]),
                            input.mShoulder[side].GetZ() + 0.16f * std::max(14.0f, input.mArmLength[side]));
                        gHand = gHand + (cheekHand - gHand) * 0.80f;
                        gPole = JPH::Vec3(sign * 0.24f, -0.22f, -0.94f).Normalized();
                    }
                    out.mHand = gHand + knock;
                    out.mPole = gPole;
                    // Align guard knuckles gently inward along the natural forearm line so
                    // both wrists stay straight & vertical in 1P and 3P!
                    const float sideSign = (side == 0) ? -1.0f : 1.0f;
                    out.mKnuckleDir = JPH::Vec3(-0.18f * sideSign, 0.66f, 0.73f).Normalized();
                }
                h.mLastHand = out.mHand;
                h.mLastPole = out.mPole;
                h.mHasLastPose = true;
                continue;
            }

            // Advance active punch symmetrically for both left and right hands!
            h.mTime += dt;
            const float wind = std::max(1e-3f, h.mTiming.mWind);
            const float cut = std::max(1e-3f, h.mTiming.mCut);
            const float hold = std::max(0.0f, h.mTiming.mHold);
            const float back = std::max(1e-3f, h.mTiming.mBack);

            const AttackLine& rightLine
                = h.mIsJab ? fistJabLine() : lines[std::min(h.mLineIndex, lines.size() - 1)];
            const float through = fistThroughShare(h.mKind, input.mThroughShare);
            const FistPunchPose pose = fistLinePunchPose(
                rightLine, handEnum, h.mTiming, h.mTime, h.mFrom ? &*h.mFrom : nullptr, through);

            if (h.mTime < wind)
            {
                h.mStage = FistHandStage::Wind;
                out.mStageProgress = std::clamp(h.mTime / wind, 0.0f, 1.0f);
            }
            else if (h.mTime < wind + cut)
            {
                h.mStage = FistHandStage::Cut;
                out.mStageProgress = std::clamp((h.mTime - wind) / cut, 0.0f, 1.0f);
                if (!h.mCutStarted)
                {
                    h.mCutStarted = true;
                    out.mJustStartedCut = true;
                }
            }
            else if (hold > 0.0f && h.mTime < wind + cut + hold)
            {
                h.mStage = FistHandStage::Hold;
                out.mStageProgress = std::clamp((h.mTime - wind - cut) / hold, 0.0f, 1.0f);
                if (!h.mCutStarted)
                {
                    h.mCutStarted = true;
                    out.mJustStartedCut = true;
                }
            }
            else if (!pose.mDone)
            {
                h.mStage = FistHandStage::Recover;
                out.mStageProgress = std::clamp((h.mTime - wind - cut - hold) / back, 0.0f, 1.0f);
            }
            else
            {
                h.mStage = FistHandStage::Guard;
                h.mTime = 0.0f;
                h.mPower = 0.0f;
                h.mJabFollowUp = false;
                h.mCutStarted = false;
                h.mFrom.reset();
                out.mStage = FistHandStage::Guard;
                out.mHand = guardHandChest(
                                side, input.mStance, input.mShoulder[side], input.mArmLength[side], false,
                                input.mStanceSign)
                    + knock;
                out.mPole = guardPoleChest(side, input.mStance, false);
                const float sideSign = (side == 0) ? -1.0f : 1.0f;
                out.mKnuckleDir = JPH::Vec3(-0.18f * sideSign, 0.66f, 0.73f).Normalized();
                h.mLastHand = out.mHand;
                h.mLastPole = out.mPole;
                h.mHasLastPose = true;
                continue;
            }

            // Smoothly blend Recover target toward the stance's own idle guard so
            // there is zero pop when transitioning from Recover back into Guard.
            JPH::Vec3 targetHand = pose.mHand;
            JPH::Vec3 targetPole = pose.mPole;
            if (h.mStage == FistHandStage::Recover)
            {
                const JPH::Vec3 stanceGuard = guardHandChest(
                    side, input.mStance, input.mShoulder[side], input.mArmLength[side], false, input.mStanceSign);
                const JPH::Vec3 stancePole = guardPoleChest(side, input.mStance, false);
                const float blend = out.mStageProgress * out.mStageProgress * (3.0f - 2.0f * out.mStageProgress);
                targetHand = pose.mHand + (stanceGuard - pose.mHand) * blend;
                targetPole = (pose.mPole + (stancePole - pose.mPole) * blend).NormalizedOr(stancePole);
            }

            out.mStage = h.mStage;
            out.mHand = targetHand + knock;
            out.mPole = targetPole;
            out.mKnuckleDir = fistKnuckleDirAt(rightLine, handEnum, h.mStage, out.mStageProgress);
            out.mTwistDegrees = pose.mTwistDegrees;
            out.mPower = h.mPower;
            out.mKind = h.mKind;
            out.mLineIndex = h.mLineIndex;
            out.mIsJab = h.mIsJab;
            out.mIsFinisher = h.mIsFinisher;
            out.mJabFollowUp = h.mJabFollowUp;
            out.mStriking = pose.mStriking;
            out.mPeakCommitted = (h.mStage == FistHandStage::Cut && out.mStageProgress >= 0.30f)
                || h.mStage == FistHandStage::Hold;
            out.mSwishSize = h.mIsJab ? 0.48f : std::clamp(0.62f + 0.38f * h.mPower + (h.mIsFinisher ? 0.15f : 0.0f), 0.45f, 1.0f);
            out.mFatigueShare = h.mTiming.mFatigue;
            out.mSwingSerial = h.mSerial;
            out.mComboBeat = h.mComboBeat;

            const bool isBusy = h.mStage == FistHandStage::Wind || h.mStage == FistHandStage::Cut
                || h.mStage == FistHandStage::Hold;
            output.mHandBusy[side] = isBusy;
            output.mBlocksOpposite[side] = (h.mStage == FistHandStage::Wind)
                || (h.mStage == FistHandStage::Cut && out.mStageProgress < 0.72f);
            output.mAnyAttacking |= isBusy;
            output.mAnyActive = true;

            const float twistWeight = isBusy ? 1.0f : (1.0f - out.mStageProgress);
            totalTwistDeg += pose.mTwistDegrees * twistWeight;

            // Publish Footfall-coupled step-in lunge intent from the most active punching hand.
            if (h.mStage == FistHandStage::Wind || h.mStage == FistHandStage::Cut)
            {
                const bool prefer = (output.mLungeHand < 0)
                    || (h.mStage == FistHandStage::Cut && !output.mLungeInCut);
                if (prefer)
                {
                    output.mLungeHand = static_cast<int>(side);
                    output.mLungeInWind = (h.mStage == FistHandStage::Wind);
                    output.mLungeInCut = (h.mStage == FistHandStage::Cut);
                    output.mLungeWindProgress = output.mLungeInWind ? out.mStageProgress : 1.0f;
                    output.mLungeCutProgress = output.mLungeInCut ? out.mStageProgress : 0.0f;
                    output.mLungePower = std::clamp(
                        h.mPower + (h.mIsFinisher ? 0.35f : 0.0f), 0.0f, 1.0f);
                    output.mLungeIsJab = h.mIsJab;
                    // Subtle lateral slip-step toward the open flank on hooks!
                    output.mLungeSideBias = (h.mKind == PunchKind::Hook) ? (side == 0 ? -0.35f : 0.35f) : 0.0f;
                }
            }

            h.mLastHand = out.mHand;
            h.mLastPole = out.mPole;
            h.mHasLastPose = true;
        }

        // Clamp combined trunk twist to anatomical shoulder-hip range (±34 deg).
        output.mTrunkTwistRadians = std::clamp(totalTwistDeg, -34.0f, 34.0f) * sDegToRad;
        output.mLastComboGap = mLastComboGap;
        return output;
    }
}
