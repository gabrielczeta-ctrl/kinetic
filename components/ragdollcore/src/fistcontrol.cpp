#include <ragdollcore/fistcontrol.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace RagdollCore
{
    namespace
    {
        constexpr float sPi = std::numbers::pi_v<float>;

        float smooth(float t)
        {
            t = std::clamp(t, 0.0f, 1.0f);
            return t * t * (3.0f - 2.0f * t);
        }

        // Hand, pole and turn along keys by s (0..1), eased within each span.
        void along(const std::vector<ChamberKey>& keys, float s, FistPunchPose& pose)
        {
            if (keys.empty())
                return;
            if (keys.size() == 1 || s <= keys.front().mS)
            {
                pose.mHand = keys.front().mHand;
                pose.mPole = keys.front().mPole;
                pose.mTwistDegrees = keys.front().mTwistDegrees;
                return;
            }
            std::size_t i = 0;
            while (i + 2 < keys.size() && s > keys[i + 1].mS)
                ++i;
            const ChamberKey& a = keys[i];
            const ChamberKey& b = keys[i + 1];
            const float t = smooth((s - a.mS) / std::max(1e-4f, b.mS - a.mS));
            pose.mHand = a.mHand + (b.mHand - a.mHand) * t;
            pose.mPole = (a.mPole + (b.mPole - a.mPole) * t).NormalizedOr(a.mPole);
            pose.mTwistDegrees = a.mTwistDegrees + (b.mTwistDegrees - a.mTwistDegrees) * t;
        }
    }

    JPH::Vec3 aimFistTarget(JPH::Vec3 target, JPH::Vec3 rayOrigin, JPH::Vec3 rayDirection,
        float reach, float weight)
    {
        const auto finite = [](JPH::Vec3 v) {
            return std::isfinite(v.GetX()) && std::isfinite(v.GetY()) && std::isfinite(v.GetZ());
        };
        if (!finite(target) || !finite(rayOrigin) || !finite(rayDirection)
            || !std::isfinite(reach) || reach <= 0.0f || !std::isfinite(weight) || weight <= 0.0f
            || rayDirection.LengthSq() < 1e-6f)
            return target;
        const float radius = std::min(target.Length(), reach);
        if (radius < 1e-3f)
            return target;
        target = target.Normalized() * radius;
        const JPH::Vec3 ray = rayDirection.Normalized();
        const float along = -rayOrigin.Dot(ray);
        const JPH::Vec3 nearest = rayOrigin + ray * std::max(0.0f, along);
        const float discriminant = radius * radius - (rayOrigin + ray * along).LengthSq();
        JPH::Vec3 wanted = nearest.NormalizedOr(target.Normalized()) * radius;
        if (discriminant >= 0.0f)
        {
            const float far = along + std::sqrt(discriminant);
            if (far >= 0.0f)
                wanted = rayOrigin + ray * far;
        }
        return target + (wanted - target) * std::clamp(weight, 0.0f, 1.0f);
    }

    JPH::Vec3 easeFistToHold(JPH::Vec3 from, JPH::Vec3 hold, float elapsed, float seconds)
    {
        if (!(seconds > 0.0f) || !std::isfinite(elapsed) || elapsed >= seconds || from.IsNaN())
            return hold;
        return from + (hold - from) * smooth(elapsed / seconds);
    }

    std::string_view fistLineName(PunchKind kind)
    {
        switch (kind)
        {
            case PunchKind::Hook:
                return "hook";
            case PunchKind::Uppercut:
                return "uppercut";
            case PunchKind::Body:
                return "body";
            default:
                return "cross";
        }
    }

    const AttackLine* fistLine(PunchKind kind)
    {
        const std::string_view name = fistLineName(kind);
        for (const AttackLine& line : fistLines())
            if (line.mName == name)
                return &line;
        return nullptr;
    }

    ChamberKey mirroredKey(const ChamberKey& key)
    {
        ChamberKey result = key;
        const auto flip = [](JPH::Vec3 v) { return JPH::Vec3(-v.GetX(), v.GetY(), v.GetZ()); };
        result.mHand = flip(key.mHand);
        result.mBlade = flip(key.mBlade);
        result.mPole = flip(key.mPole);
        result.mEdge = flip(key.mEdge);
        result.mTwistDegrees = -key.mTwistDegrees;
        return result;
    }

    AttackLine mirroredLine(const AttackLine& line)
    {
        AttackLine result = line;
        result.mDragRight = -line.mDragRight;
        for (ChamberKey& key : result.mWind)
            key = mirroredKey(key);
        for (ChamberKey& key : result.mCut)
            key = mirroredKey(key);
        return result;
    }

    PunchTiming punchTiming(PunchKind kind, float power, float control)
    {
        PunchTiming timing;
        switch (kind)
        {
            case PunchKind::Hook:
                timing = { 0.14f, 0.16f, 0.30f, 1.2f };
                break;
            case PunchKind::Uppercut:
                timing = { 0.14f, 0.14f, 0.30f, 1.2f };
                break;
            default: // straights and body shots
                timing = { 0.10f, 0.12f, 0.25f, 1.0f };
                break;
        }
        const float p = std::isfinite(power) ? std::clamp(power, 0.0f, 1.0f) : 0.0f;
        const float slow = 1.0f + 0.3f * (1.0f - (std::isfinite(control) ? std::clamp(control, 0.0f, 1.0f) : 1.0f));
        timing.mWind *= (1.0f + 1.5f * p) * slow;
        timing.mCut *= (1.0f - 0.25f * p) * slow;
        timing.mBack *= (1.0f + 0.4f * p) * slow;
        timing.mFatigue *= 1.0f + 2.0f * p;
        return timing;
    }

    const UnarmedStanceProfile& unarmedStanceProfile(UnarmedStance stance)
    {
        static const std::array<UnarmedStanceProfile, 5> sProfiles = [] {
            std::array<UnarmedStanceProfile, 5> p{};

            // 0: Untrained — clumsy low civilian stance, drooping hands, wide wild slaps
            p[0].mStance = UnarmedStance::Untrained;
            p[0].mName = "Untrained";
            p[0].mLeftGuard = { 0.26f, -0.06f, -0.26f };
            p[0].mRightGuard = { 0.24f, -0.04f, -0.24f };
            p[0].mElbowFlare = 0.55f;
            p[0].mElbowDown = 0.75f;
            p[0].mStanceYawDeg = -6.0f;
            p[0].mStanceLean = 0.02f;
            p[0].mWindScale = 1.40f;
            p[0].mCutScale = 1.22f;
            p[0].mBackScale = 1.32f;
            p[0].mDriveScale = 0.74f;
            p[0].mMassScale = 0.78f;
            p[0].mGuardBias = 0.35f;
            p[0].mPalmParryBonus = 0.0f;
            p[0].mClawSlashes = false;
            p[0].mCombo = { {
                { FistHand::Left, "hook", PunchKind::Hook, 0.55f, 0.03f, 0.02f },
                { FistHand::Right, "overhand hook", PunchKind::Hook, 0.65f, -0.04f, 0.03f },
                { FistHand::Left, "backfist", PunchKind::Hook, 0.50f, 0.02f, 0.01f },
                { FistHand::Right, "hook", PunchKind::Hook, 0.70f, -0.04f, 0.04f },
            } };

            // 1: Street Brawler — wide, aggressive, heavy hooks/backfists/haymakers
            p[1].mStance = UnarmedStance::Brawler;
            p[1].mName = "Street Brawler";
            p[1].mLeftGuard = { 0.52f, 0.04f, 0.05f };
            p[1].mRightGuard = { 0.44f, 0.06f, 0.07f };
            p[1].mElbowFlare = 0.34f;
            p[1].mElbowDown = 0.90f;
            p[1].mStanceYawDeg = -22.0f;
            p[1].mStanceLean = 0.11f;
            p[1].mWindScale = 1.06f;
            p[1].mCutScale = 0.98f;
            p[1].mBackScale = 1.04f;
            p[1].mDriveScale = 1.04f;
            p[1].mMassScale = 1.15f;
            p[1].mGuardBias = 0.82f;
            p[1].mPalmParryBonus = 0.0f;
            p[1].mClawSlashes = false;
            p[1].mCombo = { {
                { FistHand::Left, "hook", PunchKind::Hook, 1.15f, -0.05f, 0.05f },
                { FistHand::Right, "long cross", PunchKind::Straight, 1.25f, 0.04f, 0.08f },
                { FistHand::Left, "backfist", PunchKind::Hook, 1.05f, -0.06f, 0.04f },
                { FistHand::Right, "overhand", PunchKind::Hook, 1.35f, 0.06f, 0.10f },
            } };

            // 2: Grounded Boxing — unified player stance: upright athletic posture,
            // compact visible guard framing the sightline, tight crosshair-convergent combo
            p[2].mStance = UnarmedStance::Boxing;
            p[2].mName = "Boxing";
            p[2].mLeftGuard = { 0.50f, 0.08f, 0.05f };
            p[2].mRightGuard = { 0.40f, 0.08f, 0.03f };
            p[2].mElbowFlare = 0.20f;
            p[2].mElbowDown = 1.20f;
            p[2].mStanceYawDeg = -20.0f;
            p[2].mStanceLean = 0.03f;
            p[2].mWindScale = 1.00f;
            p[2].mCutScale = 1.00f;
            p[2].mBackScale = 1.00f;
            p[2].mDriveScale = 1.00f;
            p[2].mMassScale = 1.12f;
            p[2].mGuardBias = 1.18f;
            p[2].mPalmParryBonus = 0.12f;
            p[2].mClawSlashes = false;
            p[2].mCombo = { {
                { FistHand::Left, "cross", PunchKind::Straight, 0.95f, 0.02f, 0.015f },
                { FistHand::Right, "cross", PunchKind::Straight, 1.10f, -0.025f, 0.020f },
                { FistHand::Left, "hook", PunchKind::Hook, 1.15f, 0.03f, 0.020f },
                { FistHand::Right, "long cross", PunchKind::Straight, 1.20f, -0.025f, 0.025f },
            } };

            // 3: Martial Arts / Monk (NPC style) — poised open-palm thrusts, chops, top palm parry
            p[3].mStance = UnarmedStance::Monk;
            p[3].mName = "Monk";
            p[3].mLeftGuard = { 0.58f, 0.06f, 0.08f };
            p[3].mRightGuard = { 0.44f, 0.08f, 0.05f };
            p[3].mElbowFlare = 0.18f;
            p[3].mElbowDown = 1.15f;
            p[3].mStanceYawDeg = -22.0f;
            p[3].mStanceLean = 0.02f;
            p[3].mWindScale = 0.92f;
            p[3].mCutScale = 0.94f;
            p[3].mBackScale = 0.92f;
            p[3].mDriveScale = 1.05f;
            p[3].mMassScale = 1.02f;
            p[3].mGuardBias = 1.28f;
            p[3].mPalmParryBonus = 0.25f;
            p[3].mClawSlashes = false;
            p[3].mCombo = { {
                { FistHand::Left, "cross", PunchKind::Straight, 0.85f, 0.02f, 0.015f },
                { FistHand::Right, "cross", PunchKind::Straight, 1.05f, -0.02f, 0.020f },
                { FistHand::Left, "backfist", PunchKind::Hook, 1.05f, 0.03f, 0.015f },
                { FistHand::Right, "long cross", PunchKind::Straight, 1.15f, -0.025f, 0.025f },
            } };

            // 4: Beast Claws (Khajiit / Argonian) — grounded predatory guard, tight centerline claw rakes
            p[4].mStance = UnarmedStance::Beast;
            p[4].mName = "Beast Claws";
            p[4].mLeftGuard = { 0.48f, 0.04f, 0.03f };
            p[4].mRightGuard = { 0.42f, 0.04f, 0.01f };
            p[4].mElbowFlare = 0.30f;
            p[4].mElbowDown = 1.00f;
            p[4].mStanceYawDeg = -16.0f;
            p[4].mStanceLean = 0.05f;
            p[4].mWindScale = 0.96f;
            p[4].mCutScale = 0.96f;
            p[4].mBackScale = 0.96f;
            p[4].mDriveScale = 1.04f;
            p[4].mMassScale = 1.08f;
            p[4].mGuardBias = 0.95f;
            p[4].mPalmParryBonus = 0.12f;
            p[4].mClawSlashes = true;
            p[4].mCombo = { {
                { FistHand::Left, "cross", PunchKind::Straight, 1.00f, -0.025f, 0.020f },
                { FistHand::Right, "hook", PunchKind::Hook, 1.12f, 0.03f, 0.025f },
                { FistHand::Left, "hook", PunchKind::Hook, 1.10f, -0.03f, 0.020f },
                { FistHand::Right, "long cross", PunchKind::Straight, 1.18f, 0.025f, 0.025f },
            } };

            return p;
        }();
        const std::size_t idx = static_cast<std::size_t>(stance);
        return sProfiles[idx < sProfiles.size() ? idx : static_cast<std::size_t>(UnarmedStance::Boxing)];
    }

    std::string_view unarmedStanceName(UnarmedStance stance)
    {
        return unarmedStanceProfile(stance).mName;
    }

    UnarmedStance defaultPlayerUnarmedStance(bool isBeastRace)
    {
        return isBeastRace ? UnarmedStance::Beast : UnarmedStance::Boxing;
    }

    UnarmedStance cyclePlayerUnarmedStance(UnarmedStance /*current*/, bool isBeastRace)
    {
        // Player uses one unified, grounded unarmed stance (Beast Claws for
        // Khajiit/Argonian, Boxing for all other races); style variety lives on NPCs.
        return defaultPlayerUnarmedStance(isBeastRace);
    }

    UnarmedStance assignNpcUnarmedStance(
        std::uint64_t seed, float h2hSkill, bool isBeastRace, bool isMonkClass, bool isCivilian)
    {
        // SplitMix64 hash for deterministic per-NPC style selection.
        std::uint64_t z = seed + 0x9E3779B97F4A7C15ULL;
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        z = z ^ (z >> 31);
        const unsigned roll = static_cast<unsigned>(z % 100ULL);
        const float skill = std::isfinite(h2hSkill) ? std::max(0.0f, h2hSkill) : 0.0f;

        if (isBeastRace)
        {
            if (isMonkClass && skill >= 35.0f)
                return roll < 50 ? UnarmedStance::Monk : UnarmedStance::Beast;
            if (isCivilian && skill < 15.0f)
                return roll < 55 ? UnarmedStance::Beast : UnarmedStance::Untrained;
            if (roll < 70)
                return UnarmedStance::Beast;
            if (roll < 84)
                return UnarmedStance::Brawler;
            if (roll < 93)
                return UnarmedStance::Boxing;
            return UnarmedStance::Monk;
        }

        if (isMonkClass)
            return roll < 80 ? UnarmedStance::Monk : UnarmedStance::Boxing;

        // Untrained civilians use the clumsy low-skill stance.
        if (isCivilian && skill < 25.0f)
            return UnarmedStance::Untrained;
        if (skill < 15.0f)
            return roll < 75 ? UnarmedStance::Untrained : UnarmedStance::Brawler;

        // Mid-skill fighters: random mix leaning toward Brawler & Boxing.
        if (skill < 45.0f)
        {
            if (roll < 42)
                return UnarmedStance::Brawler;
            if (roll < 80)
                return UnarmedStance::Boxing;
            return UnarmedStance::Monk;
        }

        // Skilled unarmed fighters: balanced random mix of Boxing, Monk, and Brawler.
        if (roll < 40)
            return UnarmedStance::Boxing;
        if (roll < 72)
            return UnarmedStance::Monk;
        return UnarmedStance::Brawler;
    }

    PunchTiming stancePunchTiming(
        PunchKind kind, float power, float control, UnarmedStance stance, bool rapidCombo)
    {
        const UnarmedStanceProfile& prof = unarmedStanceProfile(stance);
        const float c = std::isfinite(control) ? std::clamp(control, 0.0f, 1.0f) : 1.0f;
        const float slow = 1.0f + 0.12f * (1.0f - c);
        if (rapidCombo)
        {
            // Snappy arcadey boxing rhythm (~2.8-3.4 punches/sec):
            // brisk visible chamber -> explosive full-reach snap -> compact settle -> clean return.
            PunchTiming t;
            switch (kind)
            {
                case PunchKind::Hook:
                case PunchKind::Uppercut:
                    t = { 0.130f, 0.135f, 0.195f, 0.95f };
                    break;
                case PunchKind::Body:
                    t = { 0.105f, 0.120f, 0.170f, 0.80f };
                    break;
                default: // straights
                    t = { 0.110f, 0.125f, 0.175f, 0.85f };
                    break;
            }
            t.mWind *= prof.mWindScale * slow;
            t.mCut *= prof.mCutScale * slow;
            t.mBack *= prof.mBackScale * slow;
            t.mHold = (kind == PunchKind::Hook || kind == PunchKind::Uppercut ? 0.095f : 0.085f) * prof.mCutScale;
            return t;
        }
        // Coiled power punches: deliberate chamber + explosive drive + weighty impact hold.
        const float p = std::isfinite(power) ? std::clamp(power, 0.0f, 1.0f) : 0.0f;
        PunchTiming t;
        switch (kind)
        {
            case PunchKind::Hook:
            case PunchKind::Uppercut:
                t = { 0.175f + 0.065f * p, 0.145f + 0.025f * p, 0.225f + 0.045f * p, 1.25f + 1.35f * p };
                break;
            case PunchKind::Body:
                t = { 0.155f + 0.055f * p, 0.135f + 0.020f * p, 0.205f + 0.040f * p, 1.15f + 1.25f * p };
                break;
            default:
                t = { 0.160f + 0.060f * p, 0.135f + 0.025f * p, 0.215f + 0.040f * p, 1.15f + 1.35f * p };
                break;
        }
        t.mWind *= prof.mWindScale * slow;
        t.mCut *= prof.mCutScale * slow;
        t.mBack *= prof.mBackScale * slow;
        t.mHold = (0.130f + 0.030f * p) * prof.mCutScale;
        return t;
    }

    bool takeJabTurn(JabTurn& turn, bool forced, bool jabBusy, float reset)
    {
        if (forced)
        {
            if (jabBusy)
                return false;
            turn.mNextLeft = true;
        }
        if (!(turn.mSince <= reset))
            turn.mNextLeft = true;
        if (!turn.mNextLeft || jabBusy)
        {
            turn.mNextLeft = true; // this click is the right hand's; the next the jab
            turn.mSince = 0.0f;
            return false;
        }
        turn.mNextLeft = false;
        turn.mSince = 0.0f;
        return true;
    }

    bool fistJabAllowed(bool player, const NpcFistSettings& npc)
    {
        return player || npc.mJab;
    }

    float fistLungeGap(float chests, float lungeTo, float maxStep, bool troubled, bool steady)
    {
        if (steady && troubled)
            return 0.0f;
        const float gap = chests - lungeTo;
        return std::isfinite(gap) && gap > 2.0f && gap <= maxStep + 20.0f ? gap : 0.0f;
    }

    bool fistStepAllowed(bool player, bool playerStepMode, const NpcFistSettings& npc)
    {
        return player ? playerStepMode : npc.mStep;
    }

    float punchCarriedMass(float fistMass, float control, const PunchMassSettings& settings)
    {
        const float fist = std::isfinite(fistMass) ? std::max(0.0f, fistMass) : 0.0f;
        if (!std::isfinite(settings.mMass) || settings.mMass <= 0.0f)
            return fist;
        const float c = std::isfinite(control) ? std::clamp(control, 0.0f, 1.0f) : 1.0f;
        const float low = std::isfinite(settings.mLowControl) ? std::clamp(settings.mLowControl, 0.0f, 1.0f) : 1.0f;
        return std::max(fist, settings.mMass * (low + (1.0f - low) * c));
    }

    bool woundPunchPaced(PunchKind kind)
    {
        return kind == PunchKind::Hook || kind == PunchKind::Uppercut;
    }

    float woundStrikeSeconds(float cut, PunchKind kind, float seconds)
    {
        return woundPunchPaced(kind) && seconds > 0.0f ? std::max(cut, seconds) : cut;
    }

    float woundWindShare(PunchKind kind, float share)
    {
        return woundPunchPaced(kind) && share > 0.0f ? share : 0.5f;
    }

    FistPunchPose fistPunchPose(PunchKind kind, FistHand hand, const PunchTiming& timing, float time)
    {
        const AttackLine* right = fistLine(kind);
        if (!right)
        {
            FistPunchPose pose;
            pose.mDone = true;
            return pose;
        }
        return fistLinePunchPose(*right, hand, timing, time);
    }

    float fistThroughShare(PunchKind kind, float share)
    {
        return woundPunchPaced(kind) && std::isfinite(share) ? std::clamp(share, 0.0f, 1.0f) : 0.0f;
    }

    JPH::Vec3 fistThroughOffset(const AttackLine& rightLine, FistHand hand, float through)
    {
        if (!(through > 0.0f) || rightLine.mCut.empty())
            return JPH::Vec3::sZero();
        const AttackLine line = hand == FistHand::Left ? mirroredLine(rightLine) : rightLine;
        FistPunchPose start, late, end;
        along(line.mCut, 0.0f, start);
        along(line.mCut, 0.9f, late);
        along(line.mCut, 1.0f, end);
        const float chord = (end.mHand - start.mHand).Length();
        JPH::Vec3 direction = end.mHand - late.mHand;
        if (direction.LengthSq() < 1e-8f)
            direction = end.mHand - start.mHand;
        if (direction.LengthSq() < 1e-8f || !std::isfinite(chord))
            return JPH::Vec3::sZero();
        return direction.Normalized() * (std::min(through, 1.0f) * chord);
    }

    FistPunchPose fistLinePunchPose(const AttackLine& rightLine, FistHand hand, const PunchTiming& timing, float time,
        const JPH::Vec3* from, float through)
    {
        FistPunchPose pose;
        const AttackLine line = hand == FistHand::Left ? mirroredLine(rightLine) : rightLine;
        const JPH::Vec3 past = fistThroughOffset(rightLine, hand, through);
        const float wind = std::max(1e-3f, timing.mWind), cut = std::max(1e-3f, timing.mCut),
                    hold = std::max(0.0f, timing.mHold), back = std::max(1e-3f, timing.mBack);
        if (time < wind)
        {
            along(line.mWind, time / wind, pose);
            if (from)
            {
                // From the held fist's place to the line's chamber.
                FistPunchPose chamber;
                along(line.mWind, 1.0f, chamber);
                const float t = smooth(time / wind);
                pose.mHand = *from + (chamber.mHand - *from) * t;
                pose.mPole = chamber.mPole;
                pose.mTwistDegrees = chamber.mTwistDegrees;
            }
        }
        else if (time < wind + cut)
        {
            along(line.mCut, (time - wind) / cut, pose);
            // FIST_THROUGH: aimed through the end, growing over the strike.
            pose.mHand += past * smooth((time - wind) / cut);
            // The fist strikes from a third of the way through.
            pose.mStriking = (time - wind) / cut >= 0.3f;
        }
        else if (hold > 0.0f && time < wind + cut + hold)
        {
            // Weighted hold at full extension: keep the fist and trunk committed
            // out at the end of the punch and live for contact throughout the settle.
            along(line.mCut, 1.0f, pose);
            pose.mHand += past;
            pose.mStriking = true;
            pose.mDone = false;
        }
        else
        {
            FistPunchPose end, guard;
            along(line.mCut, 1.0f, end);
            end.mHand += past;
            along(line.mWind, 0.0f, guard);
            const float ret = time - wind - cut - hold;
            const float t = smooth(ret / back);
            pose.mHand = end.mHand + (guard.mHand - end.mHand) * t;
            pose.mPole = (end.mPole + (guard.mPole - end.mPole) * t).NormalizedOr(guard.mPole);
            pose.mTwistDegrees = end.mTwistDegrees + (guard.mTwistDegrees - end.mTwistDegrees) * t;
            // Still striking just past the end when no explicit hold phase was used.
            pose.mStriking = hold <= 0.0f && ret < 0.25f * back;
            pose.mDone = ret >= back;
        }
        return pose;
    }

    void SwitchHitterStance::reset(float initialSign) noexcept
    {
        const float sign = (std::isfinite(initialSign) && initialSign > 0.0f) ? 1.0f : -1.0f;
        mCurrentSign = sign;
        mTargetSign = sign;
        mIdleWeight = 1.0f;
        mStrafeHold = 0.0f;
        mStrafeDir = 0;
    }

    SwitchHitterOutput SwitchHitterStance::step(const SwitchHitterInput& input) noexcept
    {
        const float dt = std::isfinite(input.mDt) ? std::max(0.0f, input.mDt) : 0.0f;
        const float baseYaw = std::isfinite(input.mBaseYawDegrees)
            ? std::clamp(input.mBaseYawDegrees, 0.0f, 35.0f)
            : 16.0f;
        const bool coiling = input.mCoilingLeft || input.mCoilingRight;
        const bool punching = input.mPunchingLeft || input.mPunchingRight;
        const bool combatAction = input.mActiveAttack || coiling || punching;

        // 1. Choose desired stance polarity:
        //    - Coiling a hand loads that hand into the rear power slot
        //      (Right coil -> Orthodox -1; Left coil -> Southpaw +1).
        //    - Driving a punch through shifts weight forward onto that side so the
        //      opposite hand is pre-loaded behind for the follow-up blow.
        //    - Sustained idle strafing (>= 0.14 s) leads with the strafe-side shoulder.
        if (input.mCoilingRight && !input.mCoilingLeft)
        {
            mTargetSign = -1.0f;
            mStrafeHold = 0.0f;
            mStrafeDir = 0;
        }
        else if (input.mCoilingLeft && !input.mCoilingRight)
        {
            mTargetSign = 1.0f;
            mStrafeHold = 0.0f;
            mStrafeDir = 0;
        }
        else if (input.mPunchingRight && !input.mPunchingLeft)
        {
            mTargetSign = 1.0f;
            mStrafeHold = 0.0f;
            mStrafeDir = 0;
        }
        else if (input.mPunchingLeft && !input.mPunchingRight)
        {
            mTargetSign = -1.0f;
            mStrafeHold = 0.0f;
            mStrafeDir = 0;
        }
        else if (!combatAction)
        {
            const float side = std::isfinite(input.mMoveSide) ? input.mMoveSide : 0.0f;
            const int dir = side > 0.35f ? 1 : side < -0.35f ? -1 : 0;
            if (dir != 0 && dir == mStrafeDir)
            {
                mStrafeHold += dt;
                if (mStrafeHold >= 0.14f)
                    mTargetSign = static_cast<float>(dir);
            }
            else
            {
                mStrafeDir = dir;
                mStrafeHold = dir != 0 ? dt : 0.0f;
            }
        }

        // 2. Smoothly slew stance sign (fast enough to feel crisp on coils/combos,
        //    calm enough that 1P guard hands never snap or ring).
        const float slewRate = coiling ? 6.0f : 4.2f;
        const float maxStep = slewRate * dt;
        mCurrentSign = std::clamp(
            mCurrentSign + std::clamp(mTargetSign - mCurrentSign, -maxStep, maxStep), -1.0f, 1.0f);

        // 3. Fade idle bladed stance yaw cleanly to 0 during active punches/coils so
        //    neither shoulder ever fights an opposing stance rubber-band!
        const float targetWeight = combatAction ? 0.0f : 1.0f;
        const float weightRate = (targetWeight < mIdleWeight ? 10.0f : 4.5f) * dt;
        mIdleWeight = std::clamp(
            mIdleWeight + std::clamp(targetWeight - mIdleWeight, -weightRate, weightRate), 0.0f, 1.0f);

        SwitchHitterOutput out;
        out.mStanceSign = mCurrentSign;
        out.mIdleStanceWeight = mIdleWeight;
        out.mStanceYawDegrees = mCurrentSign * baseYaw * mIdleWeight;
        return out;
    }
}
