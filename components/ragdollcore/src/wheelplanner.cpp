#include <ragdollcore/wheelplanner.hpp>
#include <ragdollcore/swingstats.hpp>

#include <ragdollcore/kineticconfig.hpp>
#include <ragdollcore/tuning.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <utility>
#include <numbers>

namespace RagdollCore
{
    namespace
    {
        constexpr float sPi = std::numbers::pi_v<float>;
        constexpr float sTau = 2.0f * sPi;
        constexpr float sEighth = sPi / 4.0f;
        constexpr float sThrustAngle = 1.5f * sPi;

        // The game's values (play-2026-11-03-7), named; the rules that use
        // them are in the design's inventory.
        constexpr float sPickCounts = 40.0f; // a drag this long is not a click (HSC_PICK_COUNTS)
        constexpr float sMaxRadius = sStanceRadius + sCommitCounts;
        constexpr float sRunOnCounts = 2500.0f; // a stroke runs on into the next wind-up (HSC_RUN_ON_COUNTS)
        constexpr float sCutSpeed = 2500.0f; // counts/s inward: the cut (HSC_CUT_SPEED)
        constexpr float sCutTravel = 150.0f; // counts inward first (HSC_CUT_TRAVEL)
        constexpr float sSnapSpeed = 3500.0f; // a flick inside the circle (HSC_SNAP_SPEED)
        constexpr float sSnapStart = 0.2f; // along its cut route
        constexpr float sSnapRate = 1.6f;
        constexpr float sInwardHold = 120.0f; // counts held while undecided
        // K2_REVERSE_CUT: back-run minimum charge, travel floor, outward reset,
        // idle reset, and overshoot past the middle that ends a slow cross.
        constexpr float sReverseMinRadius = 60.0f;
        constexpr float sReverseMinTravel = 40.0f;
        constexpr float sReverseOutwardReset = 10.0f;
        constexpr float sReverseIdleReset = 0.1f;
        constexpr float sReversePastMiddle = 40.0f;
        constexpr float sSteerCounts = 1500.0f; // counts per radian (HSC_STEER)
        constexpr float sSteerMost = 0.5f; // radians
        constexpr float sChainDrift = 0.12f; // s (HSC_CHAIN_DRIFT)
        constexpr float sChainTurn = 0.2f; // s per half turn (HSC_CHAIN_TURN)
        constexpr float sChainSpeedCap = 200.0f; // u/s carried at most
        constexpr float sChainSpinCap = 30.0f; // rad/s carried at most
        constexpr float sChainSpinMost = 12.0f; // rad/s the carried pose turns at most
        constexpr float sWaitReturn = 0.15f; // a waiting press starts here in the return (HSC_WAIT_RETURN)
        constexpr float sFromBlock = 0.3f; // s after a block a press is the guard-to-attack press
        constexpr float sFeintFatigue = 4.0f; // FEINT[0]
        constexpr float sNpcFeintChance = 0.25f; // FEINT[1], times skill/100
        constexpr float sRiposteWindow = 0.6f; // HSC_RIPOSTE[0]
        constexpr float sChainFlowFatigue = 0.5f; // HSC_CHAIN_FLOW[1]
        constexpr float sBlockTime = 0.12f;
        // K2_PARRY_STEER: where on the blade it meets the blow (a share of
        // hand to tip), the stretch either side the blade covers anyway, how
        // far ahead the blow is read (s) and from what closing speed (u/s).
        constexpr float sSteerMeet = 0.4f;
        constexpr float sSteerCover = 0.25f;
        constexpr float sSteerLead = 0.25f;
        constexpr float sSteerClosing = 30.0f;
        constexpr float sShoveReach = 0.97f; // K2_SHOVE_ARMS: the thrust, a share of the arm
        constexpr float sShoveDrive = 0.8f; // ... and the trunk's lean into it, a share of a thrust's (0.22 rad)
        constexpr float sBodyLead = 0.06f; // s (HSC_BODY_LEAD)
        // K2_POINT_AIM: a press shorter than this without a drag is a click;
        // a fast drag this long, or one this far past the cone, is a swing's;
        // the point guard is taken over this long, its thrust over that.
        constexpr float sPointTap = 0.2f;
        constexpr float sPointOver = 300.0f;
        constexpr float sPointEase = 0.25f;
        constexpr float sPointThrustEase = 0.15f;
        constexpr float sPointDrive = 0.45f; // the share of the cut the drive takes

        float wrap(float a)
        {
            a = std::fmod(a, sTau);
            return a < 0.0f ? a + sTau : a;
        }

        float signedDiff(float a, float b)
        {
            float d = std::fmod(a - b + sPi, sTau);
            return (d < 0.0f ? d + sTau : d) - sPi;
        }

        float smoothStep(float x)
        {
            x = std::clamp(x, 0.0f, 1.0f);
            return x * x * (3.0f - 2.0f * x);
        }

        // The spin between two rotations over dt (axis x rad/s).
        JPH::Vec3 spinBetween(const JPH::Quat& from, const JPH::Quat& to, float dt, float share)
        {
            JPH::Quat delta = (to * from.Conjugated()).Normalized();
            if (delta.GetW() < 0.0f)
                delta = -delta;
            JPH::Vec3 axis;
            float angle = 0.0f;
            delta.GetAxisAngle(axis, angle);
            if (!(angle > 1e-5f) || !(dt > 0.0f))
                return JPH::Vec3::sZero();
            return axis * (std::min(angle / dt, sChainSpinCap) * share);
        }

        // Slerp that keeps the way it started (no side switch mid-blend).
        JPH::Quat slerpWay(JPH::QuatArg from, JPH::QuatArg to, float t)
        {
            const float d = std::clamp(from.Dot(to), -1.0f, 1.0f);
            if (d < -0.9999f)
            {
                // Antipodal quaternions (from ~= -to): avoid 0 / 0 = NaN by rotating
                // cleanly along a deterministic unit axis orthogonal to `from`.
                JPH::Quat ortho(-from.GetY(), from.GetX(), -from.GetW(), from.GetZ());
                if (ortho.LengthSq() < 1e-6f)
                    ortho = JPH::Quat(-from.GetZ(), from.GetW(), from.GetX(), -from.GetY());
                ortho = ortho.Normalized();
                const float halfTheta = t * 3.14159265358979323846f;
                return (from * std::cos(halfTheta) + ortho * std::sin(halfTheta)).Normalized();
            }
            const float angle = std::acos(d);
            const float sine = std::sin(angle);
            if (sine < 1e-4f)
                return (from * (1.0f - t) + to * t).Normalized();
            return ((from * (std::sin((1.0f - t) * angle) / sine)) + (to * (std::sin(t * angle) / sine))).Normalized();
        }

        std::uint64_t mixHash(std::uint64_t serial, std::uint64_t swing)
        {
            return (serial * 0x9E3779B97F4A7C15ull) ^ (swing * 0xBF58476D1CE4E5B9ull);
        }

        struct BlockKey
        {
            JPH::Vec3 mHand, mBlade, mPole;
            float mTwistDegrees;
        };

        // The zone an incoming blade (chest-centre frame) comes from
        // (K2_GUARD_THREAT): above the head high, below the belt low, wide of
        // a shoulder that side, else the middle.
        WheelGuardZone threatZone(const JPH::Vec3& threat)
        {
            if (threat.GetZ() > 14.0f)
                return WheelGuardZone::High;
            if (threat.GetZ() < -16.0f)
                return WheelGuardZone::Low;
            if (threat.GetX() < -14.0f)
                return WheelGuardZone::Left;
            if (threat.GetX() > 14.0f)
                return WheelGuardZone::Right;
            return WheelGuardZone::Middle;
        }

        BlockKey blockKey(WheelGuardZone zone)
        {
            switch (zone)
            {
                case WheelGuardZone::High:
                    return { { 6.0f, 20.0f, 22.0f }, { -0.94f, 0.25f, 0.24f }, { 0.25f, -0.15f, -0.95f }, 0.0f };
                case WheelGuardZone::Left:
                    return { { -8.0f, 24.0f, 4.0f }, { -0.15f, 0.3f, 0.94f }, { 0.15f, -0.15f, -0.97f }, -10.0f };
                case WheelGuardZone::Right:
                    return { { 16.0f, 22.0f, 2.0f }, { 0.2f, 0.3f, 0.93f }, { 0.45f, -0.15f, -0.88f }, -10.0f };
                case WheelGuardZone::Low:
                    return { { 6.0f, 26.0f, -14.0f }, { -0.3f, 0.4f, -0.86f }, { 0.3f, -0.15f, -0.94f }, -10.0f };
                case WheelGuardZone::Shove:
                    // The weapon upright, leaning back over the hand: its
                    // flat goes first, not its point.
                    return { { 6.0f, 45.0f, 6.0f }, { -0.3f, -0.15f, 0.94f }, { 0.35f, -0.1f, -0.93f }, 0.0f };
                case WheelGuardZone::Middle:
                    break;
            }
            // The high block across the body (the old tip block: azimuth -20,
            // elevation 55).
            return { { 4.0f, 24.0f, 6.0f }, { -0.196f, 0.539f, 0.819f }, { 0.3f, -0.15f, -0.94f }, -10.0f };
        }

        // K2_POINT_AIM: the point guard's pose - the shaft from the rear
        // hand's place (`mPointGrip` behind the weapon hand's, level) to the
        // aim's point (on the aim's line from the chest centre, at the aim's
        // distance, never nearer than 25 past the spear's point), the weapon
        // hand on it; `along`: the hand moved along the shaft (within 0.95 of
        // the arm), the shaft as it was - the thrust runs straight down its
        // own shaft to the aim's point (user 11-12: "the spear should go
        // straight forward and it goes up forward and diagonally": the hand
        // ran along the aim's line, 10 deg off the shaft, came 9 u back
        // across the body and the trim faded through the drive; the user's
        // three point thrusts ended 11-34 u to the side).
        // The rear hand is the pivot because it is the boxed one: beside the
        // hip it has no room to swing, the front hand has (turned about the
        // front hand, the point stopped at the middle going left: commanded
        // -13.5 u, 0.9 real, 11-12).
        ChamberPose pointPose(const WheelStriker& striker, const WheelActor& actor, const WheelInput& input,
            const WheelAim& aim, float along, float twist, const ChamberPose& guard)
        {
            ChamberPose pose;
            pose.mPole = JPH::Vec3(0.3f, 0.1f, -0.95f).Normalized();
            pose.mTwist = twist;
            const float grip = std::max(actor.mPointGrip, 0.0f);
            const JPH::Vec3 rear = actor.mPointHand - JPH::Vec3(0.0f, grip, 0.0f);
            const JPH::Vec3 direction = aim.mDirection.NormalizedOr(JPH::Vec3::sAxisY());
            const float length = grip + std::max(striker.mTip, 1.0f);
            const float depth = std::max(aim.mDistance, rear.Dot(direction) + length + 25.0f);
            const JPH::Vec3 shaft = (direction * depth - rear).NormalizedOr(direction);
            const JPH::Vec3 base = rear + shaft * grip;
            if (input.mShoulder && along > 0.0f)
            {
                // |base + shaft x s - shoulder| = limit, the far root.
                const JPH::Vec3 from = base - *input.mShoulder;
                const float limit = 0.95f * input.mArmLength;
                const float b = from.Dot(shaft);
                const float c = from.LengthSq() - limit * limit;
                const float most = c < 0.0f ? -b + std::sqrt(b * b - c) : 0.0f;
                if (std::isfinite(most))
                    along = std::min(along, std::max(most, 0.0f));
            }
            pose.mHand = base + shaft * along;
            const JPH::Vec3 down(0.0f, 0.0f, -1.0f);
            const auto rotation = alignedStrikeHandRotation(
                striker.mAxes, shaft, (down - shaft * shaft.Dot(down)).NormalizedOr(JPH::Vec3::sAxisX()));
            pose.mRotation = rotation ? rotation->Normalized() : guard.mRotation;
            return pose;
        }
    }

    void WheelPlanner::take(const ChamberPose& taken)
    {
        mStage = WheelStage::Recover;
        mRecoverFromBlock = false;
        mRecover = 0.0f;
        mRecoverFrom = taken;
        mLastPose = taken;
        mPrevPose.reset();
        mChainFrom.reset();
        mAuto = false;
        mComboLeft = 0;
        mComboClick = false;
        mReleased = 1.0f;
        mFlow = {};
        mPose = taken;
        mRollPrimed = mRollSwing = false;
        clearReverseRun();
    }

    void WheelPlanner::primeFromRoll()
    {
        mStage = WheelStage::Guard;
        mChainFrom = mLastPose;
        mChainTime = 0.0f;
        mClickQueued = true;
        mRollPrimed = mRollSwing = true;
    }

    const char* wheelCutOriginName(WheelCutOrigin origin)
    {
        switch (origin)
        {
            case WheelCutOrigin::Click:
                return "click";
            case WheelCutOrigin::Stroke:
                return "stroke";
            case WheelCutOrigin::Flick:
                return "flick";
            case WheelCutOrigin::Reverse:
                return "reverse";
            case WheelCutOrigin::None:
                break;
        }
        return "";
    }

    float WheelPlanner::strokeSpeed() const
    {
        return std::hypot(mStrokeVX, mStrokeVY);
    }

    void WheelPlanner::clearReverseRun()
    {
        mRevActive = false;
        mRevR0 = 0.0f;
        mRevBackX = mRevBackY = 0.0f;
        mRevDragX = mRevDragY = 0.0f;
        mRevPeakBack = 0.0f;
        mRevIdle = 0.0f;
    }

    void WheelPlanner::beginCut(
        float sx, float sy, bool snap, float progress, const WheelStriker& striker, WheelCutOrigin origin)
    {
        const float l = std::max(1e-3f, std::hypot(sx, sy));
        mCutStrokeX = sx / l;
        mCutStrokeY = sy / l;
        mCutAccX = mCutAccY = 0.0f;
        mSteerWantX = mSteerWantY = 0.0f;
        mCutOverflow = 0.0f;
        mSnapCut = snap;
        mLastCutOrigin = origin;
        mCutFrom = mLastPose;
        // The wind-up's line, before the cut takes its own.
        const float windAngle = mAngle;
        // The line whose wind-up is opposite the stroke.
        mCutAngle = wrap(std::atan2(-mCutStrokeY, -mCutStrokeX));
        if (striker.mSpearThrusts)
            mCutAngle = sThrustAngle;
        // K2_THRUST_KEEP: a long haft wound up on the thrust line thrusts for
        // any stroke roughly ahead.
        else if (striker.mSpearSwings && mThrustKeep > 0.0f
            && std::abs(signedDiff(windAngle, sThrustAngle)) < sEighth * 0.5f
            && std::abs(signedDiff(mCutAngle, sThrustAngle)) < mThrustKeep)
            mCutAngle = sThrustAngle;
        mAngle = mCutAngle;
        mStage = WheelStage::Cut;
        mCut = std::clamp((snap ? sSnapStart : 0.0f) + progress, 0.0f, 1.0f);
        // The shown route starts at the cut's start and catches up with the
        // mouse (FLOW-01: set to the mouse's place it jumped).
        mCutFromU = snap ? sSnapStart : 0.0f;
        mFlow.mU = 1.0f + mCutFromU;
        mFlow.mV = 0.0f;
        mStanceX = mStanceY = 0.0f;
        mChainFrom.reset();
        clearReverseRun();
    }

    void WheelPlanner::startChain(float momentumShare, float dt)
    {
        mChainFrom = mLastPose;
        mChainWayTarget.reset();
        mChainStraightNow.reset();
        mChainTime = 0.0f;
        mChainVelocity = mChainSpin = JPH::Vec3::sZero();
        if (mPrevPose && mLastPose && dt > 0.0f)
            mChainSpin = spinBetween(mPrevPose->mRotation, mLastPose->mRotation, dt, momentumShare);
        mChainPrevAngle = mCutAngle;
        mChainFlowPending = true;
        mChainFlowGain = 0.0f;
    }

    struct WheelPlanner::StepWork
    {
        WheelPlanner& self;
        const WheelInput& input;
        const WheelStriker& striker;
        const WheelActor& actor;
        const WheelHooks& hooks;
        const WheelAimInput* aimInput;
        WheelEvents& events;
        const WheelLines& lines;

        float dt = 0.0f;
        bool held = false;
        bool npc = false;
        bool fists = false;

        // K2_ARM_LEASH holds the place along the route back while the arm catches up, and the cut
        // itself runs on its clock. Whether a leashed cut has passed a share of its way, or is over,
        // is asked of its place (play 12-18: "the slash doesn't go all the way, it stops at the middle
        // then begins the next swing" - a second click, or a queued one, took the clock's word and
        // began the next attack from a blade at mid-arc; a cut took 20 steps before the leash, 35
        // with it). The real tip behind the commanded one by more than the leash's free slack takes
        // off a third of the way per blade length (a cut's arc is some three blade lengths: a queued
        // click's route ran 0.85 of its way in 4 steps, its blade 29 degrees, AIM-06). 0.5 s past
        // the clock's end the cut counts as over wherever the blade is (held by a shield or a wall).
        // How the route waits for the arm: a click's swing on its own values
        // (K2_CLICK_LEASH), a held stroke's on K2_ARM_LEASH's.
        struct Leash
        {
            float mFree, mFull, mFloor, mLead;
        };
        Leash leash() const
        {
            if (self.mAuto && actor.mArmLeashFull > actor.mArmLeashFree && actor.mClickLeashFull > actor.mClickLeashFree)
                return { actor.mClickLeashFree, actor.mClickLeashFull, actor.mClickLeashFloor, actor.mClickLeashLead };
            return { actor.mArmLeashFree, actor.mArmLeashFull, actor.mArmLeashFloor, actor.mArmLeashLead };
        }

        float cutPlace() const
        {
            const Leash wait = leash();
            if (!(actor.mPlayer && !fists && wait.mFull > wait.mFree) || self.mCutLate >= 0.5f)
                return self.mCut;
            float place = std::min(self.mCut, std::max(0.0f, (self.mFlow.mU - 1.0f) / 0.95f));
            // At the route's end the slack is the leash's whole length: the blade settles into the
            // follow-through some way off its mark (a held stroke's stayed over the free slack, and
            // its return waited the 0.5 s out, AIM-05).
            if (input.mTipGap && std::isfinite(*input.mTipGap) && striker.mTip > 1.0f)
                place -= std::max(0.0f, *input.mTipGap / striker.mTip
                             - (self.mFlow.mU >= 1.95f ? wait.mFull : wait.mFree)) / 3.0f;
            return std::max(0.0f, place);
        }
        WheelStage stageBefore = WheelStage::Guard;
        bool newPress = false;
        bool newRelease = false;
        bool autoBeforePress = false;
        bool undragged = true;
        float stanceRadius = sStanceRadius;
        float maxRadius = sStanceRadius + sCommitCounts;
        bool blocking = false;
        bool pointGuard = false;
        bool pointThrustNow = false;
        bool fistSteer = false;
        bool steerRight = false;
        float momentumShare = 0.0f;
        bool exhaustedNoChain = false;
        Pace pace;
        ChamberPose guardAt;
        std::optional<ChamberPose> pose;

        StepWork(WheelPlanner& planner, const WheelInput& in, const WheelStriker& st, const WheelActor& ac,
            const WheelHooks& hk, const WheelAimInput* aim, WheelEvents& ev)
            : self(planner)
            , input(in)
            , striker(st)
            , actor(ac)
            , hooks(hk)
            , aimInput(aim)
            , events(ev)
            , lines(*st.mLines)
        {
        }

        bool daggerThrustNow() const
        {
            return actor.mDaggerThrust && actor.mPlayer && striker.mShort && !fists
                && std::abs(signedDiff(self.mStage == WheelStage::Cut ? self.mCutAngle : self.mAngle, sThrustAngle)) < sEighth * 0.5f;
        }

        bool spearThrustNow() const
        {
            return actor.mSpearThrustWind > 0.0f && actor.mPlayer && !striker.mShort && !fists
                && (striker.mSpearSwings || striker.mSpearThrusts || striker.mPointGuard)
                && (striker.mSpearThrusts
                    || std::abs(signedDiff(self.mStage == WheelStage::Cut ? self.mCutAngle : self.mAngle, sThrustAngle)) < sEighth * 0.5f);
        }

        bool quickThrustNow() const
        {
            return daggerThrustNow() || spearThrustNow();
        }

        Pace pacing() const
        {
            PaceInput p;
            p.mWeight = striker.mWeight;
            p.mTwoHanded = striker.mTwoHanded;
            p.mShort = striker.mShort;
            p.mPlayer = actor.mPlayer;
            p.mControl = actor.mControl;
            p.mSkill = actor.mSkill;
            p.mFatigue = actor.mFatigue;
            p.mResponse = actor.mResponse;
            p.mPlayerRiposte = self.mPlayerRiposte;
            p.mNpcRiposte = self.mRiposteAttack;
            p.mChainFlowGain = self.mChainFlowGain;
            p.mMomentumHaste = self.mMomentumHaste;
            p.mDaggerThrust = daggerThrustNow();
            if (npc)
            {
                p.mNpcWindScale = self.mNpcWindScale;
                p.mNpcChamberHoldScale = self.mNpcChamberHoldScale;
                p.mNpcCutTimeScale = self.mNpcCutTimeScale;
                p.mNpcReleaseHoldScale = self.mNpcReleaseHoldScale;
            }
            if (spearThrustNow())
            {
                p.mSpearThrustWind = actor.mSpearThrustWind;
                p.mSpearThrustCut = actor.mSpearThrustCut;
                p.mSpearThrustReturn = actor.mSpearThrustReturn;
            }
            Pace result = attackPace(p);
            // Player two-handed weapons: keep swing wind/cut full speed at all
            // skill levels, and scale ONLY post-swing recovery (release hold &
            // return to guard) so fastest cadence is earned at 100+ skill.
            if (actor.mPlayer && striker.mTwoHanded && !fists && !spearThrustNow() && !p.mDaggerThrust)
            {
                const float skillMastery = std::clamp((actor.mSkill - 15.0f) / 85.0f, 0.0f, 1.0f);
                const float freshShare = std::clamp(actor.mFatigue / 0.45f, 0.0f, 1.0f);
                const float mastery = skillMastery * freshShare;
                result.mWind *= 0.84f;
                result.mWindHaste *= 1.18f;
                const float maxHold = 0.46f - 0.24f * mastery;
                result.mReleaseHold = std::min(result.mReleaseHold, maxHold);
                result.mReturn *= 0.94f - 0.26f * mastery;
            }
            // FIST-05: a right-hand haymaker winds up longer and strikes quicker.
            // FIST-06: a fist thrown from its held place is wound up already -
            // half a quick punch's wind-up to its chamber, whatever its power.
            if ((self.mPunchPower > 0.0f || self.mPunchWound) && fists)
            {
                const PunchTiming quick = punchTiming(PunchKind::Straight, 0.0f, 1.0f);
                const PunchTiming hit = punchTiming(PunchKind::Straight, self.mPunchPower, 1.0f);
                result.mWind *= self.mPunchWound ? woundWindShare(self.mPunchKind, actor.mFistWoundWind) : hit.mWind / quick.mWind;
                result.mCut *= hit.mCut / quick.mCut;
            }
            // R3 order 3 (STRIKE_OPENER): an NPC's opening cut winds up no
            // quicker than the opener's read (research 11-25: a spear thrust
            // showed 0.3 s from first motion to contact against a 0.12 s guard
            // rise and a 0.2 s parry window).
            if (npc && self.mOpenerSwing && self.mOpenerMinWind > 0.0f)
            {
                const float minWind = self.mOpenerMinWind * std::clamp(self.mNpcMinWindCap, 0.4f, 1.0f);
                if (minWind > result.mWind)
                    result.mWind = minWind;
            }
            // Grounded symmetrical fist timing across both rapid tap combos and
            // coiled power punches (matching left-hand stancePunchTiming).
            if (fists && actor.mPlayer && (self.mPunchRapidCombo || self.mPunchWound || self.mPunchPower > 0.0f))
            {
                const float fistCadence
                    = std::clamp(weaponSkillCadenceScale(actor.mSkill) * fatigueCadenceScale(actor.mFatigue), 0.34f, 1.0f);
                const float fistRecoverySlow = 1.0f + 1.8f * (1.0f - fistCadence);
                const PunchTiming timed
                    = stancePunchTiming(self.mPunchKind, self.mPunchPower, actor.mControl, actor.mUnarmedStance, self.mPunchRapidCombo);
                result.mWind = self.mPunchWound
                    ? std::max(0.065f, timed.mWind * (1.0f - 0.65f * std::clamp(self.mPunchCoilPrewound, 0.0f, 1.0f)))
                    : timed.mWind;
                result.mCut = timed.mCut;
                result.mReleaseHold = std::max(0.11f, timed.mHold * fistRecoverySlow);
                result.mReturn = timed.mBack * fistRecoverySlow;
            }
            else if (fists && actor.mPlayer && actor.mFistSnapReturn > 0.0f)
            {
                result.mReleaseHold = std::max(0.12f, actor.mFistSnapHold);
                result.mReturn = std::min(result.mReturn, std::max(0.16f, actor.mFistSnapReturn));
            }
            // Stance-scaled NPC unarmed cadence (Untrained clumsy/slow, Boxing/Monk/Beast snappy).
            if (fists && npc)
            {
                const UnarmedStanceProfile& prof = unarmedStanceProfile(actor.mUnarmedStance);
                result.mWind *= prof.mWindScale;
                result.mCut *= prof.mCutScale;
                result.mReturn *= prof.mBackScale;
            }
            // K2_FIST_WOUND: a wound hook or uppercut strikes no quicker than this.
            if (fists && actor.mPlayer && self.mPunchWound)
                result.mCut = woundStrikeSeconds(result.mCut, self.mPunchKind, actor.mFistWoundCut);
            return result;
        }

        void prepareInputAndPacing()
        {
            events = {};
            dt = std::max(0.0f, input.mDt);
            held = input.mHeld;
            // ROLL_STRIKE: the roll's attack plays as a click with the button
            // up or still down; a button still down after it is a new press.
            if (self.mRollSwing)
            {
                if (!input.mHeld
                    || (!self.mRollPrimed && self.mStage != WheelStage::Wind && self.mStage != WheelStage::Cut))
                    self.mRollSwing = false;
                else
                    held = false;
            }
            npc = !actor.mPlayer;
            self.mNpcGuardNoSwing = npc && combatTuningConfig().mStrikeGuardContact;
            fists = striker.mLines == &fistLines();
            self.mThrustKeep = actor.mPlayer ? std::max(0.0f, actor.mThrustKeep) : 0.0f;
            self.mMomentumHaste = 1.0f;
            if (actor.mMomentumWind > 0.0f && (self.mStage == WheelStage::Wind || self.mStage == WheelStage::Guard))
            {
                const JPH::Vec3 v = input.mChestFromWorld * input.mBodyVelocity;
                const bool thrustLine = std::abs(signedDiff(self.mAngle, sThrustAngle)) < sEighth * 0.5f;
                const float along = thrustLine
                    ? v.GetY()
                    : -(v.GetX() * std::cos(self.mAngle) + v.GetZ() * std::sin(self.mAngle)) + 0.5f * std::max(0.0f, v.GetY());
                if (std::isfinite(along))
                    self.mMomentumHaste = 1.0f + actor.mMomentumWind * std::clamp(along / 300.0f, 0.0f, 1.0f);
            }
            self.mReleased = held ? 0.0f : self.mReleased + dt;
            self.mThrustDriveWant = 0.0f;
            self.mPreview.clear();
            self.mMark.reset();
            self.mCutPlaneMiss = 0.0f;
            self.mFoe = aimInput ? aimInput->mFoe : std::nullopt;
            self.mFoeDowned = aimInput && aimInput->mFoeDowned;
            stageBefore = self.mStage;
            self.mCutLate = self.mStage == WheelStage::Cut && self.mCut >= 1.0f ? self.mCutLate + dt : 0.0f;
            newPress = held && !self.mPathWasHeld;
            newRelease = !held && self.mPathWasHeld;
            self.mPathWasHeld = held;
            if (newPress)
            {
                events.mPress = true;
                ++self.mSwing;
            }
            autoBeforePress = self.mAuto;
            if (newPress)
                self.mAuto = false;
            undragged = std::hypot(self.mDragRight, self.mDragUp) < sPickCounts;
            // K2_WINDUP_RADIUS: the player's stance circle (aiming with the click
            // held), every weapon; the commit distance past it stays.
            stanceRadius = actor.mPlayer && actor.mStanceRadius > 0.0f ? actor.mStanceRadius : sStanceRadius;
            maxRadius = stanceRadius + sCommitCounts;
            // An opened guard does not raise the block until it closes.
            self.mGuardOpen = std::max(0.0f, self.mGuardOpen - dt);
            blocking = input.mShove || (input.mBlocking && self.mGuardOpen <= 0.0f);
            // K2_POINT_AIM: the point guard ends with the button; held a moment
            // or dragged, its release is the thrust (else the click below).
            pointGuard = actor.mPlayer && striker.mPointGuard && actor.mPointCone > 0.0f;
            pointThrustNow = false;
            if (self.mPointing && (!pointGuard || blocking || self.mStage != WheelStage::Guard))
                self.mPointing = false;
            else if (self.mPointing && !held)
            {
                self.mPointing = false;
                pointThrustNow = self.mPointTime >= sPointTap || !undragged;
            }

            // FIST-06: steered right fist punches fed into the wheel (unit tests);
            // live bare-hand gameplay uses RagdollCore::FistStrikePlanner.
            fistSteer = fists && actor.mFistSteer && actor.mPlayer;
            steerRight = fistSteer && input.mFistPunch && input.mFistPunch->mHand == FistHand::Right
                && !blocking && !input.mArmTrapped && (self.mStage == WheelStage::Guard || self.mStage == WheelStage::Recover);
        }

        void stepClicksAndAutoCombo()
        {
            // The click: a press released before its drag picked a line, a tap
            // that started Morrowind's attack, or a queued click; from the guard
            // or a kept stance only.
            const bool keptStance = !self.mAuto && self.mStage == WheelStage::Wind && self.mWind <= 0.5f;
            const bool explicitTap = actor.mPlayer && actor.mExplicitClickTap;
            const bool fromBlockRecover = self.mStage == WheelStage::Recover && self.mRecoverFromBlock;
            bool clickNow = false;
            if (explicitTap)
            {
                // Player quick-click taps only fire once back in ready Guard (or a
                // kept stance / lowering a block to riposte), ignoring mid-swing
                // spam clicks instead of queuing or cutting recovery short.
                // Releasing an undragged Aim Wheel hold cancels cleanly.
                const bool readyForTap = !blocking && !self.mAuto && !self.mChainFrom
                    && (self.mStage == WheelStage::Guard || keptStance || fromBlockRecover);
                const bool rollReady = self.mRollPrimed && !blocking && !self.mAuto && self.mStage == WheelStage::Guard;
                clickNow = (readyForTap && !held && (input.mClickTap || (input.mNativeStarted && undragged)))
                    || (rollReady && self.mClickQueued && !held);
            }
            else
            {
                clickNow = !blocking && (self.mStage == WheelStage::Guard || keptStance || fromBlockRecover) && !self.mAuto
                    && ((newRelease && undragged) || (input.mNativeStarted && !held && undragged)
                        || (self.mClickQueued && !held));
            }
            // Re-check reach both when queueing a 2nd/3rd combo cut and again
            // when that queued cut starts.
            auto comboTargetInReach = [&]() -> bool {
                if (!aimInput)
                    return true;
                if (!aimInput->mFoe)
                    return false;
                const float flatDist = std::hypot(aimInput->mFoe->GetX(), aimInput->mFoe->GetY());
                const float maxComboReach = input.mArmLength * 0.85f + striker.mTip + 10.0f;
                return flatDist <= maxComboReach && aimInput->mFoe->GetY() >= -15.0f;
            };
            // ROLL_STRIKE: a block instead, or fists, and the roll's attack is off.
            if (self.mRollPrimed && (blocking || fistSteer))
                self.mRollPrimed = self.mRollSwing = self.mClickQueued = false;
            if (fistSteer)
                clickNow = steerRight;
            if (pointThrustNow)
                clickNow = true;
            if (clickNow && npc && self.mComboClick && !comboTargetInReach())
            {
                self.mClickQueued = false;
                self.mComboClick = false;
                self.mComboLeft = 0;
                self.mComboSwing = false;
                self.mChainFrom.reset();
                clickNow = false;
            }
            if (clickNow && input.mArmTrapped)
            {
                if (!explicitTap)
                    self.mClickQueued = true;
            }
            else if (clickNow && !fistSteer && hooks.mLeftJab && hooks.mLeftJab())
                self.mClickQueued = false;
            else if (clickNow)
            {
                if (explicitTap && input.mClickTap && !newPress)
                {
                    events.mPress = true;
                    ++self.mSwing;
                }
                self.mClickQueued = false;
                self.mRecoverFromBlock = false;
                float angle = pointThrustNow ? sThrustAngle : hooks.mClickLine ? wrap(hooks.mClickLine()) : 0.5f * sPi;
                self.mPunchPower = 0.0f;
                self.mPunchWound = false;
                self.mPunchCoilPrewound = 0.0f;
                self.mPunchRapidCombo = false;
                self.mPunchKind = PunchKind::Straight;
                if (steerRight)
                {
                    const FistSteerPunch& punch = *input.mFistPunch;
                    angle = lines[std::min(punch.mLine, lines.size() - 1)].angle();
                    self.mPunchPower = punch.mPower;
                    self.mPunchWound = punch.mWound;
                    self.mPunchCoilPrewound = punch.mCoilPrewound;
                    self.mPunchRapidCombo = punch.mRapidCombo;
                    self.mPunchKind = punch.mKind;
                    events.mPunch = true;
                    events.mPunchHand = FistHand::Right;
                    events.mPunchKind = punch.mKind;
                    events.mPunchPower = punch.mPower;
                }
                // (FIST-06: a wound fist's punch starts where the fist was held.)
                const bool fromRoll = self.mRollPrimed;
                self.mRollPrimed = false;
                if ((keptStance || fromRoll || fromBlockRecover || (steerRight && self.mPunchWound)) && self.mLastPose)
                {
                    self.mChainFrom = self.mLastPose;
                    self.mChainTime = 0.0f;
                    self.mFlow = {};
                }
                self.mStanceX = self.mStanceY = 0.0f;
                self.mAngle = angle;
                self.mStage = WheelStage::Wind;
                self.mWind = self.mCut = 0.0f;
                self.mDragRight = self.mDragUp = 0.0f;
                self.mAuto = true;
                // K2_POINT_AIM: a long haft's thrust goes along its shaft, from
                // the point guard where the mouse left the point (a click's: at
                // the aim).
                self.mPointThrust = pointGuard && std::abs(signedDiff(angle, sThrustAngle)) < sEighth * 0.5f;
                if (self.mPointThrust)
                {
                    if (!pointThrustNow)
                        self.mPointX = self.mPointY = 0.0f;
                    self.mPointFrom = self.mLastPose;
                    self.mPointTime = 0.0f;
                    self.mChainFrom.reset();
                }
                self.mPlayerRiposte = actor.mPlayer && input.mSinceParryWon < sRiposteWindow;
                if (!self.mChainFlowPending)
                    self.mChainFlowGain = 0.0f;
                // R3 order 3: the click hook marked this NPC click an exchange's
                // opener (a combo's own clicks never are).
                self.mOpenerSwing = npc && self.mOpenerNext && !self.mComboClick;
                self.mOpenerNext = false;
                events.mClick = true;
                events.mClickAngle = angle;
                // An NPC's attack pattern (K2_NPC_COMBO, play-6 bookmark "enemies
                // should have more than one attack pattern"): drawn once per
                // attack, seeded, by skill - a single cut, two or three.
                self.mComboSwing = npc && self.mComboClick;
                if (npc && !self.mComboClick)
                {
                    const float skill = std::clamp(actor.mSkill / 100.0f, 0.0f, 1.0f);
                    const auto roll = [&](std::uint64_t salt) {
                        return static_cast<float>((mixHash(actor.mSerial ^ salt, self.mSwing) >> 11) % 10000) / 10000.0f;
                    };
                    self.mComboLeft = 0;
                    if (roll(0x5ec0dull) < actor.mComboSecond * skill)
                        self.mComboLeft = roll(0x7a1edull) < actor.mComboThird * skill ? 2 : 1;
                    if (actor.mComboMaxFollowUps >= 0)
                        self.mComboLeft = std::min(self.mComboLeft, std::max(0, actor.mComboMaxFollowUps - 1));
                }
                self.mComboClick = false;
                // What the foe has to read: first motion to mid-cut at this pace.
                const Pace clickPace = pacing();
                self.mClickRead = clickPace.mWind + (npc ? clickPace.mChamberHold : 0.0f) + 0.5f * clickPace.mCut;
            }

            if (self.mStage == WheelStage::Guard && !self.mClickQueued)
            {
                self.mComboLeft = 0;
                self.mComboClick = false;
                self.mComboSwing = false;
                self.mNpcWindScale = 1.0f;
                self.mNpcChamberHoldScale = 1.0f;
                self.mNpcCutTimeScale = 1.0f;
                self.mNpcMinWindCap = 1.0f;
                self.mNpcReleaseHoldScale = 1.0f;
            }
            // A click plays on its own at the weapon's pace.
            if (self.mStage == WheelStage::Guard)
                self.mRiposteAttack = npc && input.mNpcRiposteReady;
            else if (self.mStage == WheelStage::Recover)
                self.mRiposteAttack = false;
            pace = pacing();
            self.mLastPace = pace;
            if (self.mAuto && dt > 0.0f)
            {
                if (self.mStage == WheelStage::Wind)
                {
                    self.mWind = std::min(1.0f, self.mWind + dt / std::max(1e-3f, pace.mWind));
                    const float twoHandChainDelay
                        = 0.22f + 0.18f * std::clamp((100.0f - actor.mSkill) / 50.0f, 0.0f, 1.0f);
                    const bool twoHandChainReady
                        = !(actor.mPlayer && striker.mTwoHanded && self.mChainFrom && self.mChainTime < twoHandChainDelay);
                    const float chamberFlowThreshold = (actor.mPlayer && striker.mTwoHanded) ? 0.93f : 0.97f;
                    const bool chambered = self.mWind >= 1.0f && self.mFlow.mU >= chamberFlowThreshold && twoHandChainReady;
                    self.mNpcChamberHeld = chambered ? self.mNpcChamberHeld + dt : 0.0f;
                    if (chambered && (!npc || self.mRiposteAttack || self.mNpcChamberHeld >= pace.mChamberHold))
                    {
                        if (npc && self.mComboSwing && !comboTargetInReach())
                        {
                            self.mStage = WheelStage::Recover;
                            self.mRecover = 0.0f;
                            self.mRecoverFrom = self.mLastPose;
                            self.mAuto = false;
                            self.mComboLeft = 0;
                            self.mComboSwing = false;
                        }
                        else
                        {
                            self.mStage = WheelStage::Cut;
                            self.mCutAngle = self.mAngle;
                            self.mCut = 0.0f;
                            self.mLastCutOrigin = WheelCutOrigin::Click;
                        }
                    }
                }
                else if (self.mStage == WheelStage::Cut)
                {
                    self.mCut = std::min(1.0f, self.mCut + dt / std::max(1e-3f, pace.mCut));
                    // An NPC's feint: drawn once per swing by skill, never twice
                    // running; a third into the cut it pulls back into a chamber a
                    // quarter turn round.
                    if (npc)
                    {
                        if (self.mFeintDecided != self.mSwing)
                        {
                            self.mFeintDecided = self.mSwing;
                            const float roll
                                = static_cast<float>((mixHash(actor.mSerial, self.mSwing) >> 11) % 10000) / 10000.0f;
                            self.mFeinting = !self.mOpenerSwing && !self.mFeintedLast
                                && roll < sNpcFeintChance * std::clamp(actor.mSkill / 100.0f, 0.0f, 1.0f);
                            self.mFeintedLast = self.mFeinting;
                        }
                        if (self.mFeinting && self.mCut >= 0.33f)
                        {
                            self.mFeinting = false;
                            events.mNpcFeint = true;
                            self.mStage = WheelStage::Wind;
                            self.mWind = 1.0f;
                            self.mCut = 0.0f;
                            self.mAngle = std::fmod(self.mAngle + ((self.mSwing & 1) ? 0.5f : 1.5f) * sPi, sTau);
                            self.mNpcChamberHeld = 0.0f;
                            self.mCutFrom.reset();
                        }
                    }
                }
                else
                    self.mAuto = false;
                // The follow-through holds, then the release rule returns it.
                self.mReleased = std::min(self.mReleased, self.mCut >= 1.0f ? self.mReleased : 0.0f);
            }

            // Chains by skill & stamina: from skill 50 a press carries momentum
            // (all of it at 100); below 50 or when exhausted (< 15% fatigue),
            // rapid combo chaining is cut off and attacks wait for recovery.
            const float chainFresh = std::clamp((actor.mFatigue - 0.12f) / 0.28f, 0.0f, 1.0f);
            momentumShare = std::clamp((actor.mSkill - 50.0f) / 50.0f, 0.0f, 1.0f) * chainFresh;
            exhaustedNoChain = actor.mFatigue < 0.15f;
            const bool stanceHeld = self.mStage == WheelStage::Wind && !self.mAuto && self.mWind <= 0.5f;
            self.mSinceBlock += dt;
            const bool fromBlock = actor.mPlayer && self.mStage == WheelStage::Recover && self.mSinceBlock < sFromBlock;
            // The NPC's combo: its click's cut, at its end, chains into the next
            // click (the line from the click hook: the NPC's turn of lines, an
            // open line by skill), carrying the momentum as a skilled press does.
            // Drop remaining combo hits if the foe already left strike reach or moved behind.
            if (npc && self.mComboLeft > 0 && !blocking && self.mAuto && self.mStage == WheelStage::Cut && self.mCut >= 1.0f && self.mLastPose)
            {
                const bool comboInReach
                    = comboTargetInReach() && (actor.mComboMaxFollowUps < 0 || actor.mComboMaxFollowUps > 0);
                if (!comboInReach)
                {
                    self.mComboLeft = 0;
                }
                else
                {
                    --self.mComboLeft;
                    const float carriedFlow = std::max(0.0f, self.mFlow.mV) * momentumShare;
                    self.startChain(momentumShare, dt);
                    self.mChainVelocity = input.mHandVelocity * momentumShare;
                    if (self.mChainVelocity.Length() > sChainSpeedCap)
                        self.mChainVelocity *= sChainSpeedCap / self.mChainVelocity.Length();
                    self.mChainTiming = 1.0f;
                    self.mStage = WheelStage::Guard;
                    self.mWind = self.mCut = 0.0f;
                    self.mDragRight = self.mDragUp = 0.0f;
                    self.mFlow.mU = 0.0f;
                    self.mFlow.mV = carriedFlow;
                    self.mStanceX = self.mStanceY = 0.0f;
                    self.mCutFrom.reset();
                    self.mAuto = false;
                    self.mClickQueued = true;
                    self.mComboClick = true;
                    events.mChained = true;
                }
            }
            if (!blocking && newPress && !npc && self.mStage != WheelStage::Guard && !stanceHeld && self.mLastPose)
            {
                const bool clickProtected = autoBeforePress && actor.mClickCommitCut > 0.0f && !quickThrustNow()
                    && (self.mStage == WheelStage::Wind || (self.mStage == WheelStage::Cut && cutPlace() < actor.mClickCommitCut));
                if (((actor.mSkill < 50.0f || exhaustedNoChain) && !fromBlock && !quickThrustNow()) || clickProtected)
                {
                    // A click's attack and a cut under way finish first.
                    const bool cutGoesOn = (self.mStage == WheelStage::Cut && cutPlace() < 1.0f)
                        || (self.mStage == WheelStage::Wind && autoBeforePress);
                    if (cutGoesOn && autoBeforePress)
                        self.mAuto = true;
                    if (self.mStage != WheelStage::Recover && !cutGoesOn)
                    {
                        self.mStage = WheelStage::Recover;
                        self.mRecoverFromBlock = false;
                        self.mRecover = 0.0f;
                        self.mRecoverFrom = self.mLastPose;
                    }
                    self.mWaitRecover = true;
                }
                else
                {
                    self.mRecoverFromBlock = false;
                    self.startChain(momentumShare, dt);
                    // The hand's measured velocity (the weapon's real momentum).
                    if (self.mPrevPose && dt > 0.0f)
                    {
                        self.mChainVelocity = input.mHandVelocity * momentumShare;
                        if (self.mChainVelocity.Length() > sChainSpeedCap)
                            self.mChainVelocity *= sChainSpeedCap / self.mChainVelocity.Length();
                    }
                    else
                        self.mChainSpin = JPH::Vec3::sZero();
                    self.mChainTiming = self.mStage == WheelStage::Cut ? 1.0f
                        : self.mStage == WheelStage::Recover
                        ? std::clamp(1.0f - self.mRecover / std::max(0.05f, self.mReturnTime), 0.0f, 1.0f)
                        : 0.0f; // from a wind-up: a feint, nothing carried
                    const float carriedFlow = std::max(0.0f, self.mFlow.mV) * momentumShare;
                    self.mStage = WheelStage::Guard;
                    self.mWind = self.mCut = 0.0f;
                    self.mDragRight = self.mDragUp = 0.0f;
                    self.mFlow.mU = 0.0f;
                    self.mFlow.mV = carriedFlow;
                    self.mStanceX = self.mStanceY = 0.0f;
                    self.mCutFrom.reset();
                    events.mChained = true;
                }
            }
            // A finished cut that a press waits on skips its hold.
            if (self.mWaitRecover && self.mStage == WheelStage::Cut && cutPlace() >= 1.0f)
            {
                self.mStage = WheelStage::Recover;
                self.mRecoverFromBlock = false;
                self.mRecover = 0.0f;
                self.mRecoverFrom = self.mLastPose;
            }
            // A click released while it waits plays at the guard (legacy mode only;
            // explicit-tap players never queue clicks on hold release).
            if (newPress || blocking)
                self.mClickQueued = false;
            if (!explicitTap && !npc && self.mWaitRecover && newRelease)
                self.mClickQueued = true;
            if (explicitTap && !held)
                self.mWaitRecover = false;
            if (self.mWaitRecover && self.mStage == WheelStage::Guard)
                self.mWaitRecover = false;

            // The carried momentum: the chain's start goes on the way the weapon
            // went, fading over 0.12 s.
            if (self.mChainFrom && dt > 0.0f && (self.mChainVelocity.LengthSq() > 1e-4f || self.mChainSpin.LengthSq() > 1e-6f))
            {
                self.mChainFrom->mHand += self.mChainVelocity * dt;
                const float reachLimit = 0.95f * input.mArmLength;
                if (self.mChainFrom->mHand.Length() > reachLimit)
                {
                    self.mChainFrom->mHand *= reachLimit / self.mChainFrom->mHand.Length();
                    self.mChainVelocity *= 0.5f;
                }
                const float spin = std::min(self.mChainSpin.Length(), sChainSpinMost);
                if (spin > 1e-4f)
                    self.mChainFrom->mRotation
                        = (JPH::Quat::sRotation(self.mChainSpin.Normalized(), spin * dt) * self.mChainFrom->mRotation).Normalized();
                const float decay = std::exp(-dt / sChainDrift);
                self.mChainVelocity *= decay;
                self.mChainSpin *= decay;
            }
            else if (!self.mChainFrom)
                self.mChainVelocity = self.mChainSpin = JPH::Vec3::sZero();
        }

        void stepManualDragAndPointAim()
        {
            // The mouse's velocity over about two steps (input comes in bursts).
            const float dragRight = input.mDragRight, dragUp = input.mDragUp;
            if (held && dt > 0.0f)
            {
                const float k = std::min(1.0f, dt / 0.03f);
                self.mStrokeVX += (dragRight / dt - self.mStrokeVX) * k;
                self.mStrokeVY += (dragUp / dt - self.mStrokeVY) * k;
            }
            else if (!held)
                self.mStrokeVX = self.mStrokeVY = 0.0f;

            // K2_FLICK_CHAIN: held, a finished cut or its return takes a drag
            // away from the blade as the next wind-up, from where the blade is.
            const bool flickable = actor.mFlickChain && held && !blocking && !self.mWaitRecover && self.mLastPose
                && ((self.mStage == WheelStage::Cut && self.mCutDone && !self.mAuto
                        && (actor.mRunOnPlace <= 0.0f || cutPlace() >= actor.mRunOnPlace))
                    || self.mStage == WheelStage::Recover);
            if (flickable)
            {
                // Along the finished stroke is the run-on's (above); count the rest.
                const float along = dragRight * self.mCutStrokeX + dragUp * self.mCutStrokeY;
                if (!(self.mStage == WheelStage::Cut && along > 0.0f))
                {
                    self.mFlickX += dragRight;
                    self.mFlickY += dragUp;
                }
                const bool skilled = (!exhaustedNoChain && actor.mSkill >= 50.0f) || quickThrustNow()
                    || (self.mStage == WheelStage::Recover && self.mRecover >= 0.08f * std::max(0.05f, self.mReturnTime));
                if (skilled && std::hypot(self.mFlickX, self.mFlickY) >= sPickCounts)
                {
                    const float carriedFlow = std::max(0.0f, self.mFlow.mV) * momentumShare;
                    self.startChain(momentumShare, dt);
                    self.mChainVelocity = input.mHandVelocity * momentumShare;
                    if (self.mChainVelocity.Length() > sChainSpeedCap)
                        self.mChainVelocity *= sChainSpeedCap / self.mChainVelocity.Length();
                    self.mChainTiming = self.mStage == WheelStage::Cut
                        ? 1.0f
                        : std::clamp(1.0f - self.mRecover / std::max(0.05f, self.mReturnTime), 0.0f, 1.0f);
                    self.mStage = WheelStage::Guard;
                    self.mWind = self.mCut = 0.0f;
                    self.mFlow.mU = 0.0f;
                    self.mFlow.mV = carriedFlow;
                    self.mCutFrom.reset();
                    self.mCutDone = false;
                    self.mHeldDone = 0.0f;
                    self.mCutOverflow = 0.0f;
                    // The travel so far is the new stance (this step's own drag is
                    // added below).
                    self.mStanceX = self.mFlickX - dragRight;
                    self.mStanceY = self.mFlickY - dragUp;
                    self.mDragRight = self.mStanceX;
                    self.mDragUp = self.mStanceY;
                    self.mFlickX = self.mFlickY = 0.0f;
                    events.mChained = true;
                }
            }
            else
                self.mFlickX = self.mFlickY = 0.0f;

            // K2_POINT_AIM: a press in the guard takes the point guard; the mouse
            // moves the point inside the cone. A swing's drag leaves it for the
            // wheel (the stance below starts with that travel): `mPointFlick`
            // counts of net travel within 0.2 s, or a drag pushed on past the
            // cone's edge. Not the mouse's speed: counts come in bursts (the
            // user's 11-12 session: 4,000-38,000 counts/s peaks on moves of 60-400
            // counts; a 3,200 counts/s rule ended the point guard in 26 of 29
            // presses).
            if (pointGuard && !blocking && held && !self.mPointing && !self.mAuto && !self.mWaitRecover
                && self.mStage == WheelStage::Guard && std::hypot(self.mStanceX, self.mStanceY) < 1.0f)
            {
                self.mPointing = true;
                self.mPointX = self.mPointY = self.mPointShownX = self.mPointShownY = 0.0f;
                self.mPointTime = 0.0f;
                self.mPointOverX = self.mPointOverY = 0.0f;
                self.mPointRecentX.fill(0.0f);
                self.mPointRecentY.fill(0.0f);
                self.mPointFrom = self.mChainFrom ? self.mChainFrom : self.mLastPose;
                self.mChainFrom.reset();
            }
            if (self.mPointing)
            {
                self.mDragRight += dragRight;
                self.mDragUp += dragUp;
                const float counts = std::max(100.0f, actor.mPointCounts);
                self.mPointX += dragRight / counts;
                self.mPointY += dragUp / counts;
                const float length = std::hypot(self.mPointX, self.mPointY);
                if (length > actor.mPointCone)
                {
                    const float keep = actor.mPointCone / length;
                    self.mPointOverX += self.mPointX * (1.0f - keep) * counts;
                    self.mPointOverY += self.mPointY * (1.0f - keep) * counts;
                    self.mPointX *= keep;
                    self.mPointY *= keep;
                }
                else
                    self.mPointOverX = self.mPointOverY = 0.0f;
                if (!std::isfinite(self.mPointX) || !std::isfinite(self.mPointY))
                    self.mPointX = self.mPointY = 0.0f;
                // The last 0.2 s of travel (12 steps at 60 Hz).
                self.mPointRecentAt = (self.mPointRecentAt + 1) % self.mPointRecentX.size();
                self.mPointRecentX[self.mPointRecentAt] = dragRight;
                self.mPointRecentY[self.mPointRecentAt] = dragUp;
                float recentX = 0.0f, recentY = 0.0f;
                for (std::size_t i = 0; i < self.mPointRecentX.size(); ++i)
                {
                    recentX += self.mPointRecentX[i];
                    recentY += self.mPointRecentY[i];
                }
                const bool flicked = std::hypot(recentX, recentY) >= std::max(actor.mPointFlick, 50.0f);
                if (flicked || std::hypot(self.mPointOverX, self.mPointOverY) >= sPointOver)
                {
                    self.mPointing = false;
                    self.mChainFrom = self.mLastPose;
                    self.mChainTime = 0.0f;
                    self.mChainVelocity = self.mChainSpin = JPH::Vec3::sZero();
                    self.mFlow = {};
                    // The stance below adds this step's drag again.
                    self.mStanceX = (flicked ? recentX : self.mPointOverX) - dragRight;
                    self.mStanceY = (flicked ? recentY : self.mPointOverY) - dragUp;
                    self.mDragRight -= dragRight;
                    self.mDragUp -= dragUp;
                }
            }

            const bool reverseEligible = actor.mPlayer && !fists && !self.mPointing && !striker.mSpearThrusts
                && !blocking && std::isfinite(actor.mReverseCutSpeed) && actor.mReverseCutSpeed > 0.0f;
            if (!held || blocking || self.mAuto || self.mWaitRecover || fistSteer || self.mPointing
                || self.mStage != WheelStage::Wind || !reverseEligible)
                self.clearReverseRun();
            self.mLastCutAlong = 0.0f;
            if (held && !blocking && !self.mAuto && !self.mWaitRecover && !fistSteer && !self.mPointing
                && (self.mStage == WheelStage::Guard || self.mStage == WheelStage::Wind))
            {
                // The stance circle: inside it the point moves among compact
                // guards; past it the wind-up commits.
                self.mDragRight += dragRight;
                self.mDragUp += dragUp;
                float px = self.mStanceX, py = self.mStanceY;
                const float r = std::hypot(px, py);
                // K2_REVERSE_CUT: follow raw drag from pre-step P0 because px
                // is held still outside the circle while the old rule decides.
                const float revSpeed = std::isfinite(actor.mReverseCutSpeed) ? std::max(0.0f, actor.mReverseCutSpeed) : 0.0f;
                const float revShare = std::isfinite(actor.mReverseCutShare) ? std::clamp(actor.mReverseCutShare, 0.0f, 1.0f) : 0.4f;
                const float revDeg = std::isfinite(actor.mReverseCutDegrees) ? std::clamp(actor.mReverseCutDegrees, 0.0f, 89.0f) : 35.0f;
                const float revCos = std::cos(revDeg * (sPi / 180.0f));
                if (reverseEligible && self.mStage == WheelStage::Wind)
                {
                    const float dragLen = std::hypot(dragRight, dragUp);
                    if (self.mRevActive)
                    {
                        if (dragLen <= 0.0f)
                        {
                            self.mRevIdle += dt;
                            if (self.mRevIdle >= sReverseIdleReset)
                                self.clearReverseRun();
                        }
                        else
                        {
                            self.mRevIdle = 0.0f;
                            self.mRevDragX += dragRight;
                            self.mRevDragY += dragUp;
                            const float back = self.mRevDragX * self.mRevBackX + self.mRevDragY * self.mRevBackY;
                            self.mRevPeakBack = std::max(self.mRevPeakBack, back);
                            const float runLen = std::hypot(self.mRevDragX, self.mRevDragY);
                            if (self.mRevPeakBack - back > sReverseOutwardReset
                                || !(runLen > 0.0f && back >= runLen * revCos))
                                self.clearReverseRun();
                        }
                    }
                    if (!self.mRevActive && dragLen > 0.0f && r >= sReverseMinRadius)
                    {
                        const float bx = -px / r, by = -py / r;
                        const float back = dragRight * bx + dragUp * by;
                        if (back >= dragLen * revCos)
                        {
                            self.mRevActive = true;
                            self.mRevR0 = r;
                            self.mRevBackX = bx;
                            self.mRevBackY = by;
                            self.mRevDragX = dragRight;
                            self.mRevDragY = dragUp;
                            self.mRevPeakBack = back;
                            self.mRevIdle = 0.0f;
                        }
                    }
                }
                bool cut = false;
                if (r > stanceRadius)
                {
                    const float ex = px / r, ey = py / r;
                    const float dr = dragRight * ex + dragUp * ey;
                    const float tx = dragRight - ex * dr, ty = dragUp - ey * dr;
                    const float tl = std::hypot(tx, ty);
                    const float inward = -(self.mStrokeVX * ex + self.mStrokeVY * ey);
                    const bool radialIn = dr < 0.0f && tl <= std::abs(dr);
                    if (dr < 0.0f)
                        self.mCutTravel += -dr;
                    else if (dr > 0.0f)
                        self.mCutTravel = 0.0f;
                    if (radialIn)
                        self.mInwardPending += -dr;
                    else if (dr > 0.0f)
                        self.mInwardPending = 0.0f;
                    if (inward > sCutSpeed && dr < 0.0f && r > stanceRadius + 0.2f * sCommitCounts
                        && self.mCutTravel >= sCutTravel)
                    {
                        self.mCutTravel = 0.0f;
                        self.beginCut(self.mStrokeVX, self.mStrokeVY, false,
                            std::max(-dr, self.mInwardPending) / sStanceCutCounts, striker, WheelCutOrigin::Stroke);
                        self.mInwardPending = 0.0f;
                        cut = true;
                    }
                    else if (radialIn && self.mInwardPending < sInwardHold)
                    {
                        // Held while it is decided.
                    }
                    else if (radialIn && self.mInwardPending - (-dr) < sInwardHold)
                    {
                        // Undecided long enough: a slow retraction, all of it.
                        const float rn = std::max(r - self.mInwardPending, 0.0f);
                        px = ex * rn;
                        py = ey * rn;
                    }
                    else if (tl <= std::abs(dr))
                    {
                        px += dragRight;
                        py += dragUp;
                    }
                    else
                    {
                        // Mostly sideways from deep: retract toward the circle
                        // first, then turn.
                        const float need = r + dr - stanceRadius;
                        if (need <= 0.0f)
                        {
                            px = ex * (r + dr) + tx;
                            py = ey * (r + dr) + ty;
                        }
                        else if (tl <= need)
                        {
                            const float rn = std::min(r + dr - tl, maxRadius);
                            px = ex * rn;
                            py = ey * rn;
                        }
                        else
                        {
                            const float left = tl - need;
                            px = ex * stanceRadius + tx / tl * left;
                            py = ey * stanceRadius + ty / tl * left;
                        }
                    }
                }
                else
                {
                    // A quick flick across the circle from a stance: a snap cut.
                    const float speed = std::hypot(self.mStrokeVX, self.mStrokeVY);
                    if (speed > sSnapSpeed && r > 0.3f * stanceRadius && self.mStrokeVX * px + self.mStrokeVY * py < 0.0f
                        && self.mStage == WheelStage::Wind)
                    {
                        self.beginCut(self.mStrokeVX, self.mStrokeVY, true, 0.0f, striker, WheelCutOrigin::Flick);
                        cut = true;
                    }
                    else
                    {
                        px += dragRight;
                        py += dragUp;
                    }
                }
                // K2_REVERSE_CUT: after the two existing rules so a fast deep
                // stroke keeps its non-snap cut; leaves from the charged side.
                if (!cut && reverseEligible && self.mStage == WheelStage::Wind && self.mRevActive)
                {
                    const float back = self.mRevDragX * self.mRevBackX + self.mRevDragY * self.mRevBackY;
                    const float need = std::max(sReverseMinTravel, revShare * std::min(self.mRevR0, stanceRadius));
                    const float speed = std::hypot(self.mStrokeVX, self.mStrokeVY);
                    const float strokeBack = self.mStrokeVX * self.mRevBackX + self.mStrokeVY * self.mRevBackY;
                    if (self.mRevR0 >= sReverseMinRadius && back >= need && speed >= revSpeed
                        && strokeBack >= speed * revCos)
                    {
                        self.mCutTravel = 0.0f;
                        self.mInwardPending = 0.0f;
                        self.beginCut(self.mStrokeVX, self.mStrokeVY, true, 0.0f, striker, WheelCutOrigin::Reverse);
                        cut = true;
                    }
                    else if (back > self.mRevR0 + sReversePastMiddle)
                        self.clearReverseRun();
                }
                if (!cut)
                {
                    float rn = std::hypot(px, py);
                    if (rn > maxRadius)
                    {
                        px *= maxRadius / rn;
                        py *= maxRadius / rn;
                        rn = maxRadius;
                    }
                    self.mStanceX = px;
                    self.mStanceY = py;
                    // A press that has not moved yet stays in the guard (a click).
                    if (!(self.mStage == WheelStage::Guard && rn < sPickCounts))
                    {
                        if (rn > 1.0f)
                            self.mAngle = striker.mSpearThrusts ? sThrustAngle : wrap(std::atan2(py, px));
                        self.mStage = WheelStage::Wind;
                        self.mWind = windAt(rn, stanceRadius);
                        self.mCut = 0.0f;
                    }
                }
            }
            else if (held && !blocking && !self.mAuto && self.mStage == WheelStage::Cut)
            {
                // The cut follows the stroke (a snap 1.6x as fast); the line turns
                // to the stroke's own way, at most an eighth from where the cut
                // began, at most 3 rad/s.
                self.mCutAccX += dragRight;
                self.mCutAccY += dragUp;
                const float along = dragRight * self.mCutStrokeX + dragUp * self.mCutStrokeY;
                self.mCut += along / sStanceCutCounts * (self.mSnapCut ? sSnapRate : 1.0f);
                // B14 (K2_HELD_RECOVER): a cut that has reached its end is done;
                // the mouse no longer drags it back along its path (it was a
                // forceless swing at the mouse's pace, the button still down).
                if (actor.mHeldRecover && self.mCutDone)
                    self.mCut = std::max(self.mCut, 1.0f);
                self.mLastCutAlong = along;
                // Cross-stroke mouse steering is opt-in (off by default so mouse
                // wrist curvature never drifts swings off the crosshair).
                static const auto crossSteer_tuned = tuned<bool>([] {
                    const char* text = tuningText("OPENMW_RAGDOLL_HSC_CROSS_STEER");
                    return text && std::atoi(text) != 0;
                });
                if (crossSteer_tuned.get())
                {
                    const float across = dragUp * self.mCutStrokeX - dragRight * self.mCutStrokeY;
                    self.mSteerWantX += -self.mCutStrokeY * across / sSteerCounts;
                    self.mSteerWantY += self.mCutStrokeX * across / sSteerCounts;
                    const float length = std::hypot(self.mSteerWantX, self.mSteerWantY);
                    if (length > sSteerMost && length > 0.0f)
                    {
                        self.mSteerWantX *= sSteerMost / length;
                        self.mSteerWantY *= sSteerMost / length;
                    }
                }
                // A spear's thrust stays a thrust (HSC_THRUST_AIM: build 61 "spear
                // is broken").
                const bool spearThrustCut = (striker.mSpearThrusts || striker.mSpearSwings)
                    && std::abs(signedDiff(self.mCutAngle, sThrustAngle)) < sEighth * 0.5f;
                if (std::hypot(self.mCutAccX, self.mCutAccY) > 80.0f && !spearThrustCut)
                {
                    const float strokeAngle = wrap(std::atan2(-self.mCutAccY, -self.mCutAccX));
                    const float wanted = std::clamp(signedDiff(strokeAngle, self.mCutAngle), -sEighth, sEighth);
                    const float current = signedDiff(self.mAngle, self.mCutAngle);
                    const float rate = 3.0f * dt;
                    self.mAngle = wrap(self.mCutAngle + current + std::clamp(wanted - current, -rate, rate));
                }
                // Dragged on past the follow-through (skill 50 up): the stroke runs
                // on into the next wind-up the same way, with the momentum.
                // The run-on waits for the blade as a click does (the travel
                // counted meanwhile is the next wind-up's depth) - until the
                // mouse strokes back: that asks for the next cut now, and the
                // hand-over begins from where the blade is (AIM-07, strokes
                // 0.17 s apart: the stroke back was dropped and the cut after
                // it came from the wrong side).
                const bool waiting = actor.mRunOnPlace > 0.0f && self.mCutOverflow > sRunOnCounts;
                if (self.mCut > 1.0f)
                    self.mCutOverflow += (self.mCut - 1.0f) * sStanceCutCounts / (self.mSnapCut ? sSnapRate : 1.0f);
                else if (along < 0.0f && !waiting)
                    self.mCutOverflow = 0.0f;
                const float overflow = self.mCutOverflow;
                const bool strokedBack = waiting && along < -30.0f;
                const bool bladeThere
                    = actor.mRunOnPlace <= 0.0f || cutPlace() >= actor.mRunOnPlace || strokedBack;
                if (actor.mSkill >= 50.0f && overflow > sRunOnCounts && self.mLastPose && bladeThere)
                {
                    const float carriedFlow = std::max(0.0f, self.mFlow.mV) * momentumShare;
                    self.mCutOverflow = 0.0f;
                    self.startChain(momentumShare, dt);
                    self.mChainVelocity = input.mHandVelocity * momentumShare;
                    if (self.mChainVelocity.Length() > sChainSpeedCap)
                        self.mChainVelocity *= sChainSpeedCap / self.mChainVelocity.Length();
                    self.mChainTiming = 1.0f; // a held stroke running on: all of it
                    const float rn = std::min(stanceRadius + std::max(overflow - sRunOnCounts, 0.0f), maxRadius);
                    self.mStanceX = self.mCutStrokeX * rn;
                    self.mStanceY = self.mCutStrokeY * rn;
                    self.mAngle = wrap(std::atan2(self.mStanceY, self.mStanceX));
                    self.mStage = WheelStage::Wind;
                    self.mWind = windAt(rn);
                    self.mCut = 0.0f;
                    self.mFlow.mU = 0.0f;
                    self.mFlow.mV = carriedFlow;
                    self.mCutFrom.reset();
                    events.mChained = true;
                }
                else if (self.mCut <= 0.0f)
                {
                    // Dragged back: the wind-up again, in its chamber - a feint,
                    // which costs fatigue.
                    events.mFeintFatigue = sFeintFatigue;
                    self.mStage = WheelStage::Wind;
                    self.mWind = 1.0f;
                    self.mCut = 0.0f;
                    self.mAngle = self.mCutAngle;
                    self.mStanceX = -self.mCutStrokeX * sMaxRadius;
                    self.mStanceY = -self.mCutStrokeY * sMaxRadius;
                    self.mCutFrom.reset();
                }
                self.mCut = std::min(1.0f, self.mCut);
            }
            if (!held)
                self.mDragRight = self.mDragUp = 0.0f;

            // A cut beginning is an attack: a whoosh and a committed attack's
            // fatigue (less for a chain that flowed).
            if (self.mStage == WheelStage::Cut && stageBefore == WheelStage::Wind)
            {
                events.mCutStarted = true;
                // Every cut is its own swing (CONNECT-01; an NPC's attacks start
                // with no press).
                if (!newPress)
                    ++self.mSwing;
                events.mSwishSize = self.mAuto ? 1.0f : 0.8f;
                events.mFatigueShare = 1.0f - sChainFlowFatigue * self.mChainFlowGain;
                events.mFlowGain = self.mChainFlowGain;
                events.mRiposte = self.mPlayerRiposte;
                self.mChainFlowGain = 0.0f;
                self.mChainFlowPending = false;
                self.mPlayerRiposte = false;
            }
            else if (self.mStage == WheelStage::Recover || (self.mStage == WheelStage::Guard && !self.mChainFrom))
            {
                self.mChainFlowGain = 0.0f;
                self.mChainFlowPending = false;
                self.mPlayerRiposte = false;
            }

            // The route's flow.
            pace = pacing();
            const bool routed = self.mStage == WheelStage::Wind || self.mStage == WheelStage::Cut;
            if (!routed)
                self.mFlow = {};
            else
            {
                const float rawU = self.mStage == WheelStage::Cut ? 1.0f + self.mCut : self.mWind;
                const float flowBefore = self.mFlow.mU;
                stepRouteFlow(self.mFlow, rawU, dt, pace, self.mStage == WheelStage::Wind ? pace.mWindHaste : 1.0f);
                // K2_ARM_LEASH: the route waits for the arm (WheelActor).
                self.mLeashed = false;
                // Only the place moves less: the flow keeps its speed, so the
                // route is at once at pace again when the blade has caught up.
                const bool thrustLine = -std::sin(self.mAngle) > 0.925f; // the aim's thrustness past a half
                const Leash wait = leash();
                if (actor.mPlayer && !fists && wait.mFull > wait.mFree && striker.mTip > 1.0f
                    && !thrustLine && !self.mPointThrust && input.mTipGap && std::isfinite(*input.mTipGap)
                    && self.mFlow.mU > flowBefore
                    && (self.mStage == WheelStage::Cut || actor.mArmLeashWind >= 2
                        || (actor.mArmLeashWind == 1 && !self.mChainFrom)))
                {
                    const float free = wait.mFree * striker.mTip, full = wait.mFull * striker.mTip;
                    float share = std::clamp((full - *input.mTipGap) / (full - free),
                        std::clamp(wait.mFloor, 0.05f, 1.0f), 1.0f);
                    // The lead's limit: the tips' gap as the angle between the
                    // blades (the hands are within a few units of each other).
                    if (self.mStage == WheelStage::Cut && wait.mLead > 0.0f && self.mCutLate < 0.5f)
                    {
                        const float limit
                            = 2.0f * std::sin(0.5f * std::min(wait.mLead, 170.0f) * sPi / 180.0f) * striker.mTip;
                        if (*input.mTipGap > limit)
                            share = 0.0f;
                    }
                    if (share < 1.0f)
                    {
                        self.mFlow.mU = flowBefore + (self.mFlow.mU - flowBefore) * share;
                        self.mLeashed = true;
                    }
                }
                // Do not consume a punch's extension settle (mReleaseHold) until the
                // smoothed trajectory actually arrives near full extension (mU >= 1.95);
                // nor a leashed cut's, which is still on its way.
                if ((fists || self.mLeashed) && self.mStage == WheelStage::Cut && self.mFlow.mU < 1.95f)
                    self.mReleased = 0.0f;
            }

            const auto guard = guardPose(lines, striker.mAxes);
            guardAt = guard ? *guard : ChamberPose{};

            // A stance inside the circle stays when the button comes up.
            const bool stanceStays = !self.mAuto && !self.mChainFrom && self.mStage == WheelStage::Wind && self.mWind <= 0.5f;
            // A committed cut finishes at least at the weapon's own cut pace, held or
            // released, unless deliberately pulled back into a feint (so low mouse
            // speed / small wrist motion never produces a sluggish slow-motion swing).
            if (!self.mAuto && !blocking && self.mStage == WheelStage::Cut && self.mCut >= 0.0f && self.mCut < 1.0f && dt > 0.0f
                && self.mLastCutAlong >= -20.0f)
            {
                const float cutTime = std::min(0.25f * pace.mWeightPace, std::max(0.04f, pace.mCut));
                const float minimum = dt / std::max(0.04f, cutTime);
                const float dragged
                    = held && self.mLastCutAlong > 0.0f ? self.mLastCutAlong / sStanceCutCounts * (self.mSnapCut ? sSnapRate : 1.0f) : 0.0f;
                if (dragged < minimum)
                    self.mCut = std::min(1.0f, self.mCut + (minimum - dragged));
                self.mReleased = 0.0f;
            }
            if (!held && self.mReleased > pace.mReleaseHold && self.mStage != WheelStage::Guard && self.mStage != WheelStage::Recover
                && !stanceStays)
            {
                self.mStage = WheelStage::Recover;
                self.mRecoverFromBlock = false;
                self.mRecover = 0.0f;
                self.mRecoverFrom = self.mLastPose;
            }
            // B14 (play bookmark 11-03, "after a swing if I havent recovered if I
            // hold the click button it starts swinging but without any force"):
            // with K2_HELD_RECOVER a finished cut recovers after its hold with the
            // button still down, unless the mouse is dragging on along the stroke
            // (the run-on into the next swing, a combo). Back in the guard, a held
            // drag starts a new wind-up from there.
            if (self.mStage == WheelStage::Cut && self.mCut >= 1.0f)
                self.mCutDone = true;
            else if (self.mStage != WheelStage::Cut)
                self.mCutDone = false;
            // Nor does its hold run while the route still waits for the blade
            // (as a release's does not, above): the return began at mid-arc.
            const bool onItsWay
                = actor.mRunOnPlace > 0.0f && self.mLeashed && self.mStage == WheelStage::Cut && self.mFlow.mU < 1.95f;
            self.mHeldDone = self.mCutDone && held && !onItsWay ? self.mHeldDone + dt : 0.0f;
            if (actor.mHeldRecover && held && !blocking && self.mCutDone && self.mHeldDone > pace.mReleaseHold
                && !(self.mLastCutAlong > 0.0f && !self.mAuto))
            {
                self.mStage = WheelStage::Recover;
                self.mRecoverFromBlock = false;
                self.mRecover = 0.0f;
                self.mRecoverFrom = self.mLastPose;
                self.mAuto = false;
                self.mCutDone = false;
                self.mHeldDone = 0.0f;
                self.mStanceX = self.mStanceY = 0.0f;
                self.mDragRight = self.mDragUp = 0.0f;
                self.mCutOverflow = 0.0f;
            }
        }

        void composeBlockPose()
        {
            if (blocking)
            {
                if (!self.mBlocking)
                {
                    self.mBlocking = true;
                    self.mRecoverFromBlock = false;
                    self.mBlockFrom = self.mLastPose ? *self.mLastPose : guardAt;
                    self.mBlockTime = 0.0f;
                    self.mBlockSteer = JPH::Vec3::sZero();
                    self.mStage = WheelStage::Guard;
                    self.mWind = self.mCut = 0.0f;
                    self.mFlow = {};
                    self.mChainFrom.reset();
                    self.mAuto = false;
                }
                self.mBlockTime += dt;
                WheelGuardZone zone = input.mGuardZone;
                if (actor.mThreatZone && !actor.mPlayer && input.mThreat)
                    zone = threatZone(*input.mThreat);
                const bool shoving = input.mShove;
                if (shoving)
                    zone = WheelGuardZone::Shove;
                if (zone != self.mBlockZone)
                {
                    self.mBlockZone = zone;
                    if (self.mLastPose)
                        self.mBlockFrom = *self.mLastPose;
                    self.mBlockTime = 0.0f;
                }
                BlockKey key = blockKey(self.mBlockZone);
                // The thrust: straight out from the shoulder, the arm's length
                // (the player's guard already holds the hand two thirds of it
                // out: 0.85 added 6 u, SHOVE-03), the chest leaning into it.
                if (shoving)
                {
                    key.mHand = (input.mShoulder ? *input.mShoulder : JPH::Vec3(11.5f, 0.0f, 8.0f))
                        + JPH::Vec3(-3.0f, sShoveReach * input.mArmLength, 0.0f);
                    self.mThrustDriveWant = sShoveDrive;
                }
                JPH::Vec3 bladeDir = key.mBlade.Normalized();
                if (input.mThreat && !shoving)
                {
                    const JPH::Vec3 threat = (*input.mThreat - key.mHand).NormalizedOr(bladeDir);
                    bladeDir = (bladeDir + threat).NormalizedOr(bladeDir);
                }
                // K2_PARRY_STEER: the hand goes to where the foe's striking part
                // will cross the guard, within the zone's tolerance.
                JPH::Vec3 steer = JPH::Vec3::sZero();
                if (actor.mParrySteer > 0.0f && input.mThreatStrike && !shoving)
                {
                    // The blade meets it with its strong half.
                    const JPH::Vec3 meet = key.mHand + bladeDir * (sSteerMeet * striker.mTip);
                    JPH::Vec3 at = *input.mThreatStrike;
                    const float closing = -input.mThreatVelocity.GetY();
                    if (closing > sSteerClosing)
                        at += input.mThreatVelocity
                            * std::clamp((at.GetY() - meet.GetY()) / closing, 0.0f, sSteerLead);
                    steer = at - meet;
                    steer.SetY(0.0f);
                    // Along its own length the blade already covers a stretch.
                    JPH::Vec3 along(bladeDir.GetX(), 0.0f, bladeDir.GetZ());
                    if (along.LengthSq() > 0.04f)
                    {
                        along = along.Normalized();
                        const float cover = sSteerCover * striker.mTip;
                        steer -= along * std::clamp(steer.Dot(along), -cover, cover);
                    }
                    const float control = std::clamp(actor.mControl, 0.0f, 1.0f);
                    const float reach = actor.mParrySteer * (0.4f + 0.6f * control);
                    if (const float length = steer.Length(); length > reach)
                        steer *= reach / length;
                }
                {
                    const float control = std::clamp(actor.mControl, 0.0f, 1.0f);
                    self.mBlockSteer += (steer - self.mBlockSteer) * std::min(1.0f, dt * (12.0f + 16.0f * control));
                }
                ChamberPose block;
                block.mHand = key.mHand + self.mBlockSteer;
                block.mPole = key.mPole.Normalized();
                block.mTwist = key.mTwistDegrees * (sPi / 180.0f);
                const JPH::Vec3 edge = JPH::Vec3(0.0f, 1.0f, 0.0f) - bladeDir * bladeDir.GetY();
                const auto rotation
                    = alignedStrikeHandRotation(striker.mAxes, bladeDir, edge.NormalizedOr(JPH::Vec3::sAxisY()));
                block.mRotation = rotation ? rotation->Normalized() : guardAt.mRotation;
                pose = blendPose(self.mBlockFrom, block, smoothStep(self.mBlockTime / sBlockTime));
            }
            else if (self.mBlocking)
            {
                self.mBlocking = false;
                // The attack press that ended the block goes straight into the
                // attack from it (GUARD-03).
                if (held && actor.mPlayer && self.mLastPose)
                {
                    self.mStage = WheelStage::Guard;
                    self.mWind = self.mCut = 0.0f;
                    self.mChainFrom = self.mLastPose;
                    self.mChainTime = 0.0f;
                    self.mChainVelocity = self.mChainSpin = JPH::Vec3::sZero();
                    self.mFlow = {};
                    self.mCutFrom.reset();
                }
                else
                {
                    self.mStage = WheelStage::Recover;
                    self.mRecoverFromBlock = true;
                    self.mRecover = 0.0f;
                    self.mRecoverFrom = self.mLastPose;
                    self.mSinceBlock = 0.0f;
                }
            }

            if (!(self.mAuto && (self.mStage == WheelStage::Wind || self.mStage == WheelStage::Cut)))
                self.mPointThrust = false;
        }

        void composePointAimPose()
        {
            // K2_POINT_AIM: the point guard, and its thrust along the shaft -
            // drawn back over the wind-up, driven out over the cut's first
            // 0.45 (sPointDrive), the chest turning with it.
            if (aimInput)
                self.mAim = solveWheelAim(*aimInput, sThrustAngle, striker.mTip);
            else
            {
                self.mAim = {};
                self.mAim.mThrustness = 1.0f;
            }
            // The point follows the mouse over 0.05 s (its counts come in bursts).
            {
                const float k = std::min(1.0f, dt / 0.05f);
                self.mPointShownX += (self.mPointX - self.mPointShownX) * k;
                self.mPointShownY += (self.mPointY - self.mPointShownY) * k;
            }
            self.mSteerX = self.mSteerY = 0.0f;
            self.mPointTime += dt;
            const bool cutting = self.mStage == WheelStage::Cut && self.mFlow.mU > 1.0f;
            // How far out the thrust is: 0 in the guard and the draw, 1 driven out.
            const auto outAt = [&](float u) {
                return self.mPointThrust && u > 1.0f ? smoothStep((u - 1.0f) / sPointDrive) : 0.0f;
            };
            const auto poseWith = [&](const WheelAim& aim, float u) {
                float along = 0.0f, twist = actor.mPointTwist;
                if (self.mPointThrust && u <= 1.0f)
                {
                    const float w = smoothStep(u);
                    along = -actor.mPointDraw * w;
                    twist += 0.2f * w;
                }
                else if (self.mPointThrust)
                {
                    const float w = outAt(u);
                    along = -actor.mPointDraw + (actor.mPointDraw + actor.mPointReach) * w;
                    twist += 0.2f - 0.5f * w;
                }
                return pointPose(striker, actor, input, aim, along, twist, guardAt);
            };
            const float routeU = self.mPointThrust ? self.mFlow.mU : 0.0f;
            // The trims: the command moves until the real point's bearing is
            // the asked one. The held weapon lies off its command by an amount
            // that depends on the arms' place (the iron spear, 11-12: 11 u
            // right of it at 70 in the guard, 3 driven out), so there are two:
            // the guard's, learned at 3/s of the error while the guard is
            // settled, and the driven-out thrust's, learned at 2/s while a
            // thrust is held at its end (before the first: 0.35 of the guard's
            // sideways, all of it in height). The drive goes from one to the
            // other, so the real shaft keeps its line (with the guard's trim
            // kept, the real point ended 12 u left of where it aimed).
            const bool settledGuard = self.mPointing && self.mPointTime > 2.0f * sPointEase;
            // (0.12 s after it arrives: learned at once and at 8/s, the trim
            // chased the still-moving weapon and threw the point 7 u aside.)
            self.mPointOutTime = self.mPointThrust && self.mStage == WheelStage::Cut && self.mCut >= 1.0f && self.mFlow.mU >= 1.97f
                ? self.mPointOutTime + dt
                : 0.0f;
            const bool settledOut = self.mPointOutTime > 0.12f;
            if ((settledGuard || settledOut) && input.mPoint && input.mPoint->GetY() > 10.0f)
            {
                // Where the point was asked: the untrimmed pose's.
                WheelAim asked = self.mAim;
                steerWheelAim(asked, sThrustAngle, self.mPointShownX, self.mPointShownY, false);
                const ChamberPose want = poseWith(asked, routeU);
                const JPH::Vec3 wanted
                    = want.mHand + (want.mRotation * striker.mBladeAxis).NormalizedOr(JPH::Vec3::sAxisY()) * striker.mTip;
                const JPH::Vec3 real = *input.mPoint;
                const auto azimuth = [](const JPH::Vec3& v) { return std::atan2(v.GetX(), v.GetY()); };
                const auto elevation
                    = [](const JPH::Vec3& v) { return std::atan2(v.GetZ(), std::hypot(v.GetX(), v.GetY())); };
                if (settledOut && !self.mPointTrimOutKnown)
                {
                    self.mPointTrimOutX = 0.35f * self.mPointTrimX;
                    self.mPointTrimOutY = self.mPointTrimY;
                    self.mPointTrimOutKnown = true;
                }
                float& trimX = settledGuard ? self.mPointTrimX : self.mPointTrimOutX;
                float& trimY = settledGuard ? self.mPointTrimY : self.mPointTrimOutY;
                const float gain = std::min(1.0f, (settledGuard ? 3.0f : 2.0f) * dt);
                trimX = std::clamp(trimX + (azimuth(wanted) - azimuth(real)) * gain, -0.3f, 0.3f);
                trimY = std::clamp(trimY + (elevation(wanted) - elevation(real)) * gain, -0.3f, 0.3f);
                if (!std::isfinite(trimX) || !std::isfinite(trimY))
                    trimX = trimY = 0.0f;
            }
            {
                const float outX = self.mPointTrimOutKnown ? self.mPointTrimOutX : 0.35f * self.mPointTrimX;
                const float outY = self.mPointTrimOutKnown ? self.mPointTrimOutY : self.mPointTrimY;
                // By the physical hand's way out, not the command's: the hand
                // trails it (8 u mid-drive), and with the command's the point
                // went 7 u to the weapon side on the way.
                float out = outAt(routeU);
                if (self.mPointThrust && input.mHand && out > 0.0f)
                {
                    WheelAim asked = self.mAim;
                    steerWheelAim(asked, sThrustAngle, self.mPointShownX, self.mPointShownY, false);
                    const JPH::Vec3 from = poseWith(asked, 1.0f).mHand;
                    const JPH::Vec3 way = poseWith(asked, 2.0f).mHand - from;
                    if (const float span = way.Length(); span > 1.0f)
                        out = std::min(out, std::clamp((*input.mHand - from).Dot(way) / (span * span), 0.0f, 1.0f));
                }
                steerWheelAim(self.mAim, sThrustAngle, self.mPointShownX + self.mPointTrimX + (outX - self.mPointTrimX) * out,
                    self.mPointShownY + self.mPointTrimY + (outY - self.mPointTrimY) * out, self.mPointThrust);
            }
            const auto at = [&](float u) { return poseWith(self.mAim, u); };
            self.mShownU = self.mPointThrust ? self.mFlow.mU : 0.0f;
            pose = at(self.mShownU);
            if (self.mPointFrom)
            {
                const float w = smoothStep(self.mPointTime / (self.mPointThrust ? sPointThrustEase : sPointEase));
                pose = blendPose(*self.mPointFrom, *pose, w);
                if (w >= 1.0f)
                    self.mPointFrom.reset();
            }
            if (self.mPointThrust)
            {
                self.mThrustDriveWant = thrustDrive(self.mAim, actor.mPlayer, self.mShownU, cutting);
                if (actor.mPlayer && cutting)
                    for (int k = 0; k < 16; ++k)
                    {
                        const ChamberPose p = at(1.0f + static_cast<float>(k) / 15.0f);
                        self.mPreview.push_back(
                            p.mHand + (p.mRotation * striker.mBladeAxis).NormalizedOr(JPH::Vec3::sAxisY()) * striker.mTip);
                    }
                self.mTwistLead = pose->mTwist;
                self.mTwistCut.reset();
                const WheelSlot slot = wheelSlot(self.mAngle);
                self.mLine = static_cast<int>(slot.mWeight < 0.5f ? slot.mFirst : slot.mSecond);
                self.mChainFrom.reset();
            }
        }

        void composeGuardOrRecoverPose()
        {
            if ((self.mStage == WheelStage::Guard || self.mStage == WheelStage::Recover) && fistSteer && input.mFistHold
                && !blocking)
            {
                // FIST-06: the held fist, where the mouse has it - the hand's
                // turn from the wheel's wind-up there; taken from where the hand
                // was (the guard, a punch's return) over 0.12 s.
                const FistSteerHold& hold = *input.mFistHold;
                const auto turned = wheelPose(lines, striker.mAxes, hold.mAngle, hold.mAmount);
                ChamberPose shown = turned ? *turned : guardAt;
                shown.mHand = hold.mHand;
                shown.mPole = hold.mPole;
                shown.mTwist = hold.mTwist;
                if (!self.mFistHeld)
                {
                    self.mFistHoldFrom = self.mLastPose;
                    self.mFistHoldTime = 0.0f;
                }
                self.mFistHoldTime += dt;
                if (self.mFistHoldFrom && self.mFistHoldTime < 0.12f)
                    shown = blendPose(*self.mFistHoldFrom, shown, smoothStep(self.mFistHoldTime / 0.12f));
                else
                    self.mFistHoldFrom.reset();
                pose = shown;
                self.mStage = WheelStage::Guard;
                self.mWind = self.mCut = 0.0f;
                self.mChainFrom.reset();
                self.mFistHeld = true;
            }
            else if (self.mStage == WheelStage::Recover)
            {
                self.mRecover += dt;
                self.mReturnTime = pace.mReturn;
                const float u = std::clamp(self.mRecover / self.mReturnTime, 0.0f, 1.0f);
                const float w = smoothStep(u);
                if (!self.mRecoverFrom || u >= 1.0f)
                {
                    self.mStage = WheelStage::Guard;
                    self.mRecoverFromBlock = false;
                    self.mWind = self.mCut = 0.0f;
                    pose = guardAt;
                }
                else if (self.mWaitRecover && u >= (actor.mPlayer && striker.mTwoHanded ? 0.28f : sWaitReturn))
                {
                    // The waiting press goes from here, with no momentum.
                    self.mStage = WheelStage::Guard;
                    self.mRecoverFromBlock = false;
                    self.mWind = self.mCut = 0.0f;
                    self.mChainFrom = blendPose(*self.mRecoverFrom, guardAt, w);
                    self.mChainVelocity = self.mChainSpin = JPH::Vec3::sZero();
                    self.mChainTime = 0.0f;
                    pose = *self.mChainFrom;
                }
                else
                    pose = blendPose(*self.mRecoverFrom, guardAt, w);
            }
            else if (self.mStage == WheelStage::Guard && self.mFistHeld && self.mLastPose)
            {
                // The hold ended with nothing thrown (the guard, a cancel): the
                // fist returns from where it was.
                self.mFistHeld = false;
                self.mStage = WheelStage::Recover;
                self.mRecoverFromBlock = false;
                self.mRecover = 0.0f;
                self.mRecoverFrom = self.mLastPose;
                pose = *self.mLastPose;
            }
            else if (self.mStage == WheelStage::Guard)
            {
                pose = self.mChainFrom ? *self.mChainFrom : guardAt;
                // Released without a new drag: back to the guard from there.
                if (self.mChainFrom && !held)
                {
                    self.mStage = WheelStage::Recover;
                    self.mRecoverFromBlock = false;
                    self.mRecover = 0.0f;
                    self.mRecoverFrom = self.mChainFrom;
                    self.mChainFrom.reset();
                }
            }
        }

        void composeAttackPoseAndAim()
        {
            const WheelSlot slot = wheelSlot(self.mAngle);
            const bool cutting = self.mStage == WheelStage::Cut && self.mFlow.mU > 1.0f;
            const bool winding = self.mStage == WheelStage::Wind;
            // The aim: the crosshair point, the foe assist, then the steering
            // (at most 4 rad/s, let go outside the cut).
            if (self.mStage != WheelStage::Cut)
                self.mSteerWantX = self.mSteerWantY = 0.0f;
            {
                const float rate = 4.0f * dt;
                self.mSteerX += std::clamp(self.mSteerWantX - self.mSteerX, -rate, rate);
                self.mSteerY += std::clamp(self.mSteerWantY - self.mSteerY, -rate, rate);
                if (!std::isfinite(self.mSteerX) || !std::isfinite(self.mSteerY))
                    self.mSteerX = self.mSteerY = self.mSteerWantX = self.mSteerWantY = 0.0f;
            }
            if (aimInput)
            {
                // B6 ("the axe range is too small sometimes"): a two-handed
                // grip reaches with less of the arm (the support hand holds the
                // shoulders square), so its step-in toward a foe past the sweet
                // reach starts sooner (K2_TWO_HAND_REACH, the arm's share; the
                // step-in's size is HSC_LUNGE's).
                if (striker.mTwoHanded && actor.mTwoHandReach > 0.0f && actor.mTwoHandReach < 1.0f)
                {
                    WheelAimInput twoHanded = *aimInput;
                    twoHanded.mArmLength *= actor.mTwoHandReach;
                    self.mAim = solveWheelAim(twoHanded, self.mAngle, striker.mTip);
                }
                else
                    self.mAim = solveWheelAim(*aimInput, self.mAngle, striker.mTip);
                steerWheelAim(self.mAim, self.mAngle, self.mSteerX, self.mSteerY, self.mAuto);
            }
            // The plane holds until the real blade is through (K2_ARM_LEASH's
            // lead limit on): its end waits a third of the cut per blade
            // length the real tip is behind, past the free slack. Only for the
            // pose shown: the even route and the preview keep the route's own.
            float planeLag = 0.0f;
            const Leash waits = leash();
            const float bladeLag = self.mStage == WheelStage::Cut && actor.mPlayer && !fists && waits.mLead > 0.0f
                    && waits.mFull > waits.mFree && striker.mTip > 1.0f && input.mTipGap
                    && std::isfinite(*input.mTipGap) && self.mCutLate < 0.5f
                ? std::max(0.0f, *input.mTipGap / striker.mTip - waits.mFree) / 3.0f
                : 0.0f;
            const auto planeAt = [&](float u, bool asCut, bool asWind) {
                return aimInput ? planeWeight(self.mAim, self.mAngle, self.mAuto, u, asCut, asWind, planeLag) : 0.0f;
            };
            // A chain goes straight on to the outer half of its wind-up
            // (Meyer's square), blended over the whole wind-up - not into a
            // low chamber, which chains through the guard over the first half.
            const bool directHere = std::sin(self.mAngle) > -0.3f;
            const float lineSpan = lines[slot.mFirst].mChainSpan
                + (lines[slot.mSecond].mChainSpan - lines[slot.mFirst].mChainSpan) * slot.mWeight;
            const float chainSpan = (directHere ? 1.0f : 0.5f) * std::clamp(lineSpan, 0.1f, 1.0f);
            if (self.mChainFrom)
            {
                if (self.mChainTime <= 0.0f)
                    self.mChainWayTarget.reset();
                self.mChainTime += dt;
            }
            const float chainByTime = std::clamp(self.mChainTime / 0.5f, 0.0f, 1.0f);
            // Chain flow: does the new wind-up lie where the last cut ended?
            if (self.mChainFrom && self.mChainFlowPending && self.mStage == WheelStage::Wind)
            {
                self.mChainFlowPending = false;
                const float along = -std::cos(self.mAngle - self.mChainPrevAngle);
                self.mChainFlowGain = std::clamp(along, 0.0f, 1.0f) * self.mChainTiming * (0.5f + 0.5f * momentumShare);
            }
            // K2_SWING_WIDE: the hand's path, wider across the body. The lines
            // keep the hand within some 20 units of the chest's middle (a
            // forehand's wind-up 9 units from its own shoulder), so the blade
            // turned about a hand that hardly moved. Sideways from a point a
            // little to the weapon's side, the hand is taken further out: on
            // the weapon's side by 0.6 of its distance per unit of the switch,
            // across the body by 0.25 (the arm is soon at its length there),
            // half that with two hands on the grip; in full on a level cut, not at all on a chop
            // or a thrust (cos^2 of the line's angle), growing over the first
            // half of the wind-up (its start is the guard). Never further
            // from the shoulder than the line had it or 0.95 of the arm.
            const float wide = actor.mSwingWide > 0.0f && !fists && !striker.mShort && !striker.mSpearThrusts
                ? std::min(actor.mSwingWide, 3.0f) * std::cos(self.mAngle) * std::cos(self.mAngle)
                    * (striker.mTwoHanded ? 0.5f : 1.0f)
                : 0.0f;
            const auto widen = [&](ChamberPose& p, float u) {
                if (wide <= 1e-4f)
                    return;
                const float grown = wide * (u < 1.0f ? smoothStep(u / 0.5f) : 1.0f);
                const float middle = input.mShoulder ? 0.3f * input.mShoulder->GetX() : 3.5f;
                const float side = p.mHand.GetX() - middle;
                const float before = input.mShoulder ? (p.mHand - *input.mShoulder).Length() : 0.0f;
                p.mHand.SetX(middle + side * (1.0f + (side > 0.0f ? 0.6f : 0.25f) * grown));
                if (input.mShoulder)
                {
                    const JPH::Vec3 out = p.mHand - *input.mShoulder;
                    const float most = std::max(before, 0.95f * input.mArmLength);
                    if (out.Length() > most && most > 1.0f)
                        p.mHand = *input.mShoulder + out * (most / out.Length());
                }
            };
            const auto lineBlend = [&](float u) -> std::optional<ChamberPose> {
                const auto a = linePose(lines[slot.mFirst], striker.mAxes, u);
                const auto b = linePose(lines[slot.mSecond], striker.mAxes, u);
                if (!a || !b)
                    return std::nullopt;
                ChamberPose blended = blendPose(*a, *b, slot.mWeight);
                widen(blended, u);
                return blended;
            };
            // Never faster than the arm can turn the blade: 0.12 s plus 0.2 s
            // per half turn to the new chamber.
            float chainCap = 1.0f;
            if (self.mChainFrom)
                if (const auto chamber = lineBlend(directHere && lineSpan < 1.0f ? 0.5f + 0.5f * chainSpan : 1.0f))
                {
                    const float turn
                        = 2.0f * std::acos(std::clamp(std::abs(chamber->mRotation.Dot(self.mChainFrom->mRotation)), 0.0f, 1.0f));
                    chainCap = std::clamp(self.mChainTime / (0.12f + sChainTurn * turn / sPi), 0.0f, 1.0f);
                }
            const float chainProgress = self.mChainFrom
                ? std::max(std::min(std::clamp(self.mFlow.mU / chainSpan, 0.0f, 1.0f), chainCap), chainByTime)
                : 1.0f;
            const float chainWeight = self.mChainFrom ? smoothStep(chainProgress) : 1.0f;
            const float remap = self.mChainFrom && directHere ? 1.0f : 0.0f;
            // The hand-over's end on the wind-up's own way: its half-way key
            // on (the outer half), or the chamber itself (mChainStraight) -
            // unless the nearest way there takes the blade through the body,
            // as from a cut's end to the same cut's chamber (AIM-07: after a
            // left-to-right cut the next one's wind-up took the tip behind
            // the eye and 50 units under it). Decided as the wind-up begins.
            if (self.mChainFrom && !self.mChainStraightNow && self.mStage == WheelStage::Wind)
            {
                bool straight = actor.mChainStraight;
                const auto chamber = straight ? lineBlend(1.0f) : std::nullopt;
                if (chamber)
                {
                    JPH::Quat to = chamber->mRotation;
                    if (to.Dot(self.mChainFrom->mRotation) < 0.0f)
                        to = -to;
                    for (const float w : { 0.25f, 0.5f, 0.75f })
                    {
                        const JPH::Vec3 blade = (slerpWay(self.mChainFrom->mRotation, to, w) * striker.mBladeAxis)
                            .NormalizedOr(JPH::Vec3::sAxisY());
                        const JPH::Vec3 tip
                            = self.mChainFrom->mHand + (chamber->mHand - self.mChainFrom->mHand) * w + blade * striker.mTip;
                        if (tip.GetY() < 5.0f && std::abs(tip.GetX()) < 30.0f && tip.GetZ() < 35.0f)
                            straight = false;
                    }
                }
                self.mChainStraightNow = straight;
            }
            const float chainTo = self.mChainStraightNow.value_or(false) ? 1.0f : 0.5f;
            const auto lineAt = [&](float u) -> std::optional<ChamberPose> {
                const float routeU = u <= 1.0f ? u + remap * chainTo * (1.0f - u) : u;
                auto p = lineBlend(routeU);
                if (!p || !self.mChainFrom)
                    return p;
                ChamberPose blended = blendPose(*self.mChainFrom, *p, chainWeight);
                JPH::Quat target = p->mRotation;
                // Enforce shortest-hemisphere alignment so chained combo cuts never
                // wrap 270 deg the long way around when self.mChainFrom spins mid-blend.
                if (target.Dot(self.mChainFrom->mRotation) < -0.10f)
                    target = -target;
                else if (!self.mChainWayTarget)
                    target = target.Dot(self.mChainFrom->mRotation) >= 0.0f ? target : -target;
                else if (target.Dot(*self.mChainWayTarget) < 0.0f && (-target).Dot(self.mChainFrom->mRotation) >= -0.10f)
                    target = -target;
                self.mChainWayTarget = target;
                blended.mRotation = slerpWay(self.mChainFrom->mRotation, target, chainWeight);
                return blended;
            };
            // Even speed along the route: retimed by the tip's arc length
            // (16 samples, shaped as shown).
            const auto evenRoute = [&](float base, float cu) {
                constexpr int samples = 16;
                std::array<float, samples + 1> length{};
                JPH::Vec3 previousTip = JPH::Vec3::sZero();
                for (int k = 0; k <= samples; ++k)
                {
                    const float s = static_cast<float>(k) / samples;
                    auto p = lineBlend(base + s);
                    if (!p)
                        return cu;
                    putInPlane(*p, self.mAim, planeAt(base + s, cutting, winding), striker.mBladeAxis, striker.mTip);
                    const JPH::Vec3 blade = (p->mRotation * striker.mBladeAxis).NormalizedOr(JPH::Vec3::sAxisY());
                    const JPH::Vec3 tip = p->mHand + blade * striker.mTip;
                    length[static_cast<std::size_t>(k)]
                        = k > 0 ? length[static_cast<std::size_t>(k - 1)] + (tip - previousTip).Length() : 0.0f;
                    previousTip = tip;
                }
                const float total = length[samples];
                if (total < 1e-3f)
                    return cu;
                const float target = std::clamp(cu, 0.0f, 1.0f) * total;
                int k = 0;
                while (k < samples - 1 && length[static_cast<std::size_t>(k + 1)] < target)
                    ++k;
                const float span = length[static_cast<std::size_t>(k + 1)] - length[static_cast<std::size_t>(k)];
                const float f = span > 1e-5f ? (target - length[static_cast<std::size_t>(k)]) / span : 0.0f;
                return (static_cast<float>(k) + std::clamp(f, 0.0f, 1.0f)) / samples;
            };
            // K2_CUT_REACH: a one-handed cut reaches out from the shoulder at
            // route position u (1..2), most from a third of the cut to three
            // quarters, half kept at its end; excluded on pure thrusts (which
            // use reachThrust / reachShort) and on two-handed grips (opening
            // around the right shoulder pulls the hilt away from the left).
            const auto reachOut = [&](ChamberPose& p, float u) {
                const float thrustness = std::clamp((-std::sin(self.mAngle) - 0.85f) / 0.15f, 0.0f, 1.0f);
                if (actor.mCutReach <= 0.0f || !input.mShoulder || striker.mTwoHanded || striker.mShort
                    || striker.mSpearThrusts || thrustness >= 0.99f)
                    return;
                const float c = u - 1.0f;
                const float along = smoothStep((c - 0.05f) / 0.3f) * (1.0f - 0.5f * smoothStep((c - 0.75f) / 0.25f));
                const float share = std::min(actor.mCutReach, 1.0f) * along * (1.0f - thrustness);
                const JPH::Vec3 out = p.mHand - *input.mShoulder;
                const float now = out.Length();
                const float most = 0.95f * input.mArmLength;
                if (share <= 0.0f || now < 1.0f || now >= most || !std::isfinite(now))
                    return;
                JPH::Vec3 delta = out * (((now + (most - now) * share) / now) - 1.0f);
                if (aimInput && self.mStage == WheelStage::Cut)
                {
                    const float w = planeAt(u, true, false);
                    delta -= self.mAim.mPlaneNormal * (self.mAim.mPlaneNormal.Dot(delta) * w);
                }
                p.mHand += delta;
            };
            const float supportArmLen = input.mSupportArmLength > 0.0f ? input.mSupportArmLength : input.mArmLength;
            const std::optional<JPH::Vec3> effectiveSupportFromHand = striker.mSupportFromHand
                ? striker.mSupportFromHand
                : (striker.mTwoHanded && input.mSupportShoulder
                        ? std::optional<JPH::Vec3>(
                              -striker.mBladeAxis.NormalizedOr(JPH::Vec3::sAxisY()) * 15.0f)
                        : std::nullopt);
            const auto fitWorkspace = [&](ChamberPose& p, float u, bool asCut, bool asWind, float thrustShare) {
                const bool twoHandWorkspace = (striker.mTwoHanded || effectiveSupportFromHand.has_value())
                    && (input.mShoulder.has_value() || input.mSupportShoulder.has_value());
                const bool fpThrustClamp
                    = aimInput && self.mAim.mFirstPerson && thrustShare > 0.0f && input.mShoulder.has_value();
                if (!twoHandWorkspace && !fpThrustClamp)
                    return;
                const float pw = aimInput ? planeAt(u, asCut, asWind) : 0.0f;
                const bool pointAfter = aimInput && thrustShare > 0.0f && (striker.mPointThrust || self.mAim.mFirstPerson);
                const int passes = pointAfter ? 3 : 1;
                for (int pass = 0; pass < passes; ++pass)
                {
                    fitTwoHandedWheelPose(p, input.mShoulder, input.mArmLength,
                        twoHandWorkspace ? input.mSupportShoulder : std::nullopt, supportArmLen,
                        twoHandWorkspace ? effectiveSupportFromHand : std::nullopt,
                        aimInput ? &self.mAim : nullptr, pw, striker.mBladeAxis, striker.mTip);
                    if (pointAfter)
                        pointThrust(p, self.mAim, thrustShare, striker.mBladeAxis, striker.mTip);
                }
                if (pointAfter && twoHandWorkspace)
                    fitTwoHandedWheelPose(p, input.mShoulder, input.mArmLength, input.mSupportShoulder, supportArmLen,
                        effectiveSupportFromHand, aimInput ? &self.mAim : nullptr, pw, striker.mBladeAxis, striker.mTip);
            };
            self.mShownU = cutting ? 1.0f + evenRoute(1.0f, self.mFlow.mU - 1.0f) : evenRoute(0.0f, std::min(self.mFlow.mU, 1.0f));
            pose = lineAt(self.mShownU);
            if (!pose)
                pose = self.mLastPose ? *self.mLastPose : guardAt;
            planeLag = bladeLag;
            // A cut along another line than its wind-up's (or a snap) starts
            // from where the weapon was.
            if (self.mCutFrom && self.mStage == WheelStage::Cut)
            {
                const float c = (self.mFlow.mU - 1.0f - self.mCutFromU) / 0.25f;
                pose = blendPose(*self.mCutFrom, *pose, smoothStep(c));
                if (c >= 1.0f)
                    self.mCutFrom.reset();
            }
            else if (self.mStage != WheelStage::Cut)
                self.mCutFrom.reset();
            const float liveThrustShare = aimInput
                ? self.mAim.mThrustness * (cutting ? 1.0f : winding ? smoothStep((self.mShownU - 0.5f) / 0.5f) : 0.0f)
                : 0.0f;
            if (aimInput)
            {
                putInPlane(*pose, self.mAim, planeAt(self.mShownU, cutting, winding), striker.mBladeAxis, striker.mTip);
                // Thrusts turn to the aim, in full from the wind-up's second half.
                turnThrust(*pose, self.mAim, liveThrustShare);
                if ((striker.mShort || (self.mFoeDowned && self.mAim.mThrustness > 0.0f)) && cutting)
                    reachShort(*pose, self.mAim, self.mShownU, striker.mTip);
                self.mThrustDriveWant = thrustDrive(self.mAim, actor.mPlayer, self.mShownU, cutting);
                reachThrust(*pose, self.mThrustDriveWant, striker.mBladeAxis, striker.mShort);
                if (striker.mPointThrust || self.mAim.mFirstPerson)
                    pointThrust(*pose, self.mAim, liveThrustShare, striker.mBladeAxis, striker.mTip);
            }
            if (cutting)
                reachOut(*pose, self.mShownU);
            fitWorkspace(*pose, self.mShownU, cutting, winding, liveThrustShare);
            if (aimInput)
            {
                // The swing's trajectory for the reticle (TRAJ-01): the
                // commanded tip along the cut once it is under way; none while
                // winding up (user 11-08: "they dont provide much info").
                if (actor.mPlayer && cutting)
                {
                    constexpr int points = 16;
                    // The mark: the foe's body as an upright capsule through
                    // its chest (thighs to crown; a downed foe's a ball).
                    const float radius = actor.mPreviewFoeRadius;
                    const bool marking = radius > 0.0f && self.mFoe.has_value();
                    const JPH::Vec3 foeLow = marking ? *self.mFoe - JPH::Vec3(0.0f, 0.0f, self.mFoeDowned ? 10.0f : 50.0f)
                                                     : JPH::Vec3::sZero();
                    const JPH::Vec3 foeHigh = marking ? *self.mFoe + JPH::Vec3(0.0f, 0.0f, self.mFoeDowned ? 10.0f : 22.0f)
                                                      : JPH::Vec3::sZero();
                    // The blade's nearest point to the body and its gap.
                    const auto bladeGap = [&](const JPH::Vec3& hand, const JPH::Vec3& tip) {
                        std::pair<float, JPH::Vec3> best{ std::numeric_limits<float>::max(), tip };
                        // Only the striking part (an axe's head, not its haft).
                        constexpr int along = 6;
                        const float from = std::clamp(striker.mStrikeStart, 0.0f, 0.95f);
                        for (int i = 0; i <= along; ++i)
                        {
                            const float share = from + (1.0f - from) * (static_cast<float>(i) / along);
                            const JPH::Vec3 at = hand + (tip - hand) * share;
                            const JPH::Vec3 axis = foeHigh - foeLow;
                            const float t = std::clamp((at - foeLow).Dot(axis) / std::max(axis.LengthSq(), 1e-4f), 0.0f, 1.0f);
                            const float gap = (at - (foeLow + axis * t)).Length() - radius;
                            if (gap < best.first)
                                best = { gap, at };
                        }
                        return best;
                    };
                    std::optional<WheelMark> closest;
                    std::optional<std::pair<float, JPH::Vec3>> before;
                    // The preview only reads: lineAt keeps a chain's turn
                    // direction, which the swing itself must not see moved.
                    const std::optional<JPH::Quat> chainWay = self.mChainWayTarget;
                    planeLag = 0.0f;
                    for (int k = 0; k < points; ++k)
                    {
                        const float u = 1.0f + static_cast<float>(k) / static_cast<float>(points - 1);
                        auto p = lineAt(u);
                        if (!p)
                        {
                            self.mPreview.clear();
                            closest.reset();
                            self.mMark.reset();
                            break;
                        }
                        putInPlane(*p, self.mAim, planeAt(u, true, false), striker.mBladeAxis, striker.mTip);
                        turnThrust(*p, self.mAim, self.mAim.mThrustness);
                        if (striker.mShort || (self.mFoeDowned && self.mAim.mThrustness > 0.0f))
                            reachShort(*p, self.mAim, u, striker.mTip);
                        reachThrust(*p, thrustDrive(self.mAim, actor.mPlayer, u, true), striker.mBladeAxis, striker.mShort);
                        if (striker.mPointThrust || self.mAim.mFirstPerson)
                            pointThrust(*p, self.mAim, self.mAim.mThrustness, striker.mBladeAxis, striker.mTip);
                        reachOut(*p, u);
                        fitWorkspace(*p, u, true, false, self.mAim.mThrustness);
                        const JPH::Vec3 tip
                            = p->mHand + (p->mRotation * striker.mBladeAxis).NormalizedOr(JPH::Vec3::sAxisY()) * striker.mTip;
                        self.mPreview.push_back(tip);
                        if (!marking)
                            continue;
                        const auto gap = bladeGap(p->mHand, tip);
                        if (!std::isfinite(gap.first))
                            continue;
                        if (gap.first <= 0.0f && !self.mMark)
                        {
                            // The first touch, between this sample and the last.
                            JPH::Vec3 point = gap.second;
                            if (before && before->first > 0.0f)
                            {
                                const float f = before->first / (before->first - gap.first);
                                point = before->second + (gap.second - before->second) * std::clamp(f, 0.0f, 1.0f);
                            }
                            self.mMark = WheelMark{ point, true, gap.first };
                        }
                        if (!closest || gap.first < closest->mGap)
                            closest = WheelMark{ gap.second, false, gap.first };
                        before = gap;
                    }
                    if (marking && closest && !self.mPreview.empty())
                    {
                        if (!self.mMark)
                            self.mMark = closest;
                        else
                            self.mMark->mGap = closest->mGap; // the deepest the cut goes in
                    }
                    self.mChainWayTarget = chainWay;
                    planeLag = bladeLag;
                }
                if (cutting)
                {
                    const JPH::Vec3 planeRef = self.mAim.mFirstPerson ? self.mAim.mEyeOffset : JPH::Vec3::sZero();
                    const float planeReach = self.mAim.mFirstPerson ? 0.75f * striker.mTip : striker.mTip;
                    self.mCutPlaneMiss = std::abs(self.mAim.mPlaneNormal.Dot(
                        pose->mHand + (pose->mRotation * striker.mBladeAxis) * planeReach - planeRef));
                }
            }
            // A steady NPC keeps its weapon hand in front of its body: deeper
            // than 6 behind the chest centre is pressed to 30% of the excess
            // (NPC_STEADY).
            if (!actor.mPlayer && pose->mHand.GetY() < -6.0f)
                pose->mHand.SetY(-6.0f + (pose->mHand.GetY() + 6.0f) * 0.3f);
            // The body leads the arm: the chest's turn taken ahead on the route.
            self.mTwistLead = pose->mTwist;
            self.mTwistCut.reset();
            if (std::abs(self.mFlow.mV) > 1e-3f)
            {
                // In a cut the chest itself is taken `mCutLead` ahead, and the
                // hips lead it as before (K2_CUT_LEAD).
                const float cutLead = self.mStage == WheelStage::Cut && actor.mCutLead > 0.0f ? actor.mCutLead : 0.0f;
                if (cutLead > 0.0f)
                    if (const auto ahead = lineAt(std::clamp(self.mShownU + self.mFlow.mV * cutLead, 0.0f, 2.0f)))
                        self.mTwistCut = ahead->mTwist;
                if (const auto ahead = lineAt(std::clamp(self.mShownU + self.mFlow.mV * (cutLead + sBodyLead), 0.0f, 2.0f)))
                    self.mTwistLead = ahead->mTwist;
            }
            if (self.mChainFrom && self.mFlow.mU >= chainSpan && chainProgress >= 1.0f
                && !(actor.mPlayer && striker.mTwoHanded && self.mChainTime < 0.22f))
                self.mChainFrom.reset();
            self.mLine = static_cast<int>(slot.mWeight < 0.5f ? slot.mFirst : slot.mSecond);
        }

        const ChamberPose& finalizeStep()
        {
            if (self.mStage == WheelStage::Guard)
                self.mLine = -1;
            if (self.mStage == WheelStage::Recover || self.mBlocking || (self.mStage == WheelStage::Guard && !held))
            {
                self.mStanceX = self.mStanceY = 0.0f;
                self.mCutFrom.reset();
            }
            if (!(self.mStage == WheelStage::Wind || self.mStage == WheelStage::Cut))
            {
                self.mTwistLead = pose->mTwist;
                self.mShownU = 0.0f;
            }
            if (self.mStage != WheelStage::Cut)
                self.mTwistCut.reset();
            if (self.mStage != WheelStage::Cut)
                self.mSteerWantX = self.mSteerWantY = 0.0f;
            if (self.mStage != WheelStage::Guard)
                self.mFistHeld = false;
            if (!(self.mStage == WheelStage::Wind || self.mStage == WheelStage::Cut) && !self.mPointing && !self.mPointThrust && !input.mShove
                && (striker.mTwoHanded || striker.mSupportFromHand.has_value()) && input.mSupportShoulder.has_value())
            {
                const float supArmLen = input.mSupportArmLength > 0.0f ? input.mSupportArmLength : input.mArmLength;
                const std::optional<JPH::Vec3> effSup = striker.mSupportFromHand
                    ? striker.mSupportFromHand
                    : std::optional<JPH::Vec3>(-striker.mBladeAxis.NormalizedOr(JPH::Vec3::sAxisY()) * 15.0f);
                fitTwoHandedWheelPose(*pose, input.mShoulder, input.mArmLength, input.mSupportShoulder, supArmLen, effSup);
            }
            self.mPose = *pose;
            self.stepDrivePhase(input, striker, dt);
            self.stepKnock(input, striker, dt);
            self.mPrevPose = self.mLastPose;
            self.mLastPose = self.mPose;
            self.stepTrunk(input, striker, actor, dt);
            return self.mPose;
        }
    };

    const ChamberPose& WheelPlanner::step(const WheelInput& input, const WheelStriker& striker,
        const WheelActor& actor, const WheelHooks& hooks, const WheelAimInput* aimInput, WheelEvents& events)
    {
        StepWork work(*this, input, striker, actor, hooks, aimInput, events);
        work.prepareInputAndPacing();
        work.stepClicksAndAutoCombo();
        work.stepManualDragAndPointAim();
        work.composeBlockPose();
        if (!work.pose)
        {
            if (mPointing || mPointThrust)
                work.composePointAimPose();
            else if (mStage == WheelStage::Guard || mStage == WheelStage::Recover)
                work.composeGuardOrRecoverPose();
            else
                work.composeAttackPoseAndAim();
        }
        return work.finalizeStep();
    }

    void WheelPlanner::beginKnock(const JPH::Vec3& worldOffset, bool endStroke, bool chain, float control)
    {
        if (worldOffset.IsNearZero())
            return;
        const float skillLoss = std::clamp((1.0f - control) / 0.8f, 0.0f, 1.0f);
        mKnock = worldOffset;
        mKnockTime = 0.0f;
        mKnockRecovery = (0.35f + 0.35f * skillLoss) * (chain ? 0.5f : 1.0f);
        mKnockAbort = mKnockAbort || endStroke;
        mKnockChain = endStroke && chain;
    }

    void WheelPlanner::stepDrivePhase(const WheelInput& input, const WheelStriker& striker, float dt)
    {
        // Stiff while the cut drives (to two thirds), soft in the
        // follow-through where the weapon's weight carries it (two-handers
        // firm: a soft heavy blade swung 50-140 deg past the cut's end).
        constexpr float cutStiff = 1.5f; // HSC_CUT_STIFF
        const float followSoft = striker.mTwoHanded ? 1.0f : 0.6f; // HSC_FOLLOW_SOFT(_TWO)
        float phase = 1.0f;
        if (mStage == WheelStage::Cut)
        {
            const float cu = mFlow.mU - 1.0f;
            phase = cutStiff + (followSoft - cutStiff) * std::clamp((cu - 0.65f) / 0.25f, 0.0f, 1.0f);
            // Firm again once the follow-through has spent itself (0.15 s at
            // the cut's end, over as long again: HSC_FOLLOW_HOLD).
            mFollowHeld = mFlow.mU >= 1.99f ? mFollowHeld + dt : 0.0f;
            phase += (1.0f - phase) * std::clamp(mFollowHeld / 0.15f - 1.0f, 0.0f, 1.0f);
            // Firm until the real tip has caught up within 40 (HSC_CATCH_UP).
            if (input.mTipGap && std::isfinite(*input.mTipGap) && *input.mTipGap > 40.0f)
                phase = std::max(phase, cutStiff);
        }
        else
            mFollowHeld = 0.0f;
        mDrivePhase += std::clamp(phase - mDrivePhase, -8.0f * dt, 8.0f * dt);
    }

    void WheelPlanner::stepKnock(const WheelInput& input, const WheelStriker& striker, float dt)
    {
        if (mKnockTime < 0.0f)
            return;
        if (mKnockAbort && !mBlocking && (mStage == WheelStage::Cut || mStage == WheelStage::Wind))
        {
            // The stroke is spent: it returns from where the clash left it,
            // or (the even bounce) the rebound is the next chain point.
            mStage = mKnockChain ? WheelStage::Guard : WheelStage::Recover;
            mRecover = 0.0f;
            mRecoverFrom = mPose;
            if (mKnockChain)
                mChainFrom = mPose;
            else
                mChainFrom.reset();
            mAuto = false;
            mComboLeft = 0;
            mComboClick = false;
            mFlow = {};
            mStanceX = mStanceY = 0.0f;
            mCutFrom.reset();
            clearReverseRun();
        }
        mKnockAbort = false;
        mKnockTime += dt;
        constexpr float out = 0.07f;
        const float t = mKnockTime;
        float envelope = 0.0f;
        if (t < out)
        {
            const float u = t / out;
            envelope = u * (2.0f - u);
        }
        else if (t < out + mKnockRecovery)
        {
            const float u = (t - out) / mKnockRecovery;
            envelope = 1.0f - u * u * (3.0f - 2.0f * u);
        }
        else
            mKnockTime = -1.0f;
        mPose.mHand += (input.mChestFromWorld * mKnock) * envelope;
        // The blade is let go while it flies (two-handers less: a loose heavy
        // blade pulls the support hand off).
        mDrivePhase = std::min(mDrivePhase, 1.0f - (striker.mTwoHanded ? 0.3f : 0.5f) * envelope);
    }

    void WheelPlanner::stepTrunk(const WheelInput& input, const WheelStriker& striker, const WheelActor& actor, float dt)
    {
        const bool attacking = mStage == WheelStage::Wind || mStage == WheelStage::Cut;
        // A sideways cut turns the chest more than its keys (play-6 bookmark:
        // "a lot more chest rotation when swinging sideways"): the keys' turn
        // x (1 + K2_SIDE_TURN x cos^2 of the line's angle), a forehand or a
        // backhand all of it, a diagonal half, a chop or a thrust none. The
        // share eases at 4/s, so a change of line or the return to the guard
        // never jumps the chest. Weapons only (a punch has its own turn).
        {
            float want = 0.0f;
            if (actor.mSideTurn > 0.0f && striker.mLines != &fistLines() && mStage != WheelStage::Guard)
            {
                const float c = std::cos(mStage == WheelStage::Recover ? mCutAngle : mAngle);
                want = actor.mSideTurn * c * c;
            }
            if (!std::isfinite(want))
                want = 0.0f;
            mSideShare += std::clamp(want - mSideShare, -4.0f * dt, 4.0f * dt);
        }
        mTrunk.mTwist = mTwistCut.value_or(mPose.mTwist) * (1.0f + mSideShare);
        mTrunk.mTwistLead = mTwistLead * (1.0f + mSideShare);
        mTrunk.mLean = 0.0f;
        mTrunk.mRoll = 0.0f;
        // The thrust's drive in the trunk (THRUST-02): bent forward 0.22 rad
        // as it drives (attenuated when thrusting steep upward), back a little
        // in the wind-up; eased in at 10/s, out at 3. Weapons only—bare fists
        // keep an upright, grounded brawler spine instead of folding forward.
        const bool bareFists = striker.mLines == &fistLines();
        {
            const float targetThrust = bareFists ? 0.0f : mThrustDriveWant;
            const float rate = (std::abs(targetThrust) > std::abs(mTrunk.mThrustDrive) ? 10.0f : 3.0f) * dt;
            mTrunk.mThrustDrive += std::clamp(targetThrust - mTrunk.mThrustDrive, -rate, rate);
            if (!std::isfinite(mTrunk.mThrustDrive))
                mTrunk.mThrustDrive = 0.0f;
            const float upThrustFade = 1.0f - std::clamp((mAim.mElevation - 0.15f) / 0.55f, 0.0f, 1.0f);
            mTrunk.mLean -= mTrunk.mThrustDrive * 0.22f * upThrustFade;
        }
        // The cut's momentum turns the chest on past its end, the way the
        // blade went across: up to 18 deg at a 1200 u/s tip (from 30%), in
        // 0.08 s, back over 0.6 s (HSC_FOLLOW_TURN). Chops and thrusts stay square.
        {
            constexpr float degrees = 18.0f, seconds = 0.6f;
            const bool cutEnded = !bareFists && mStage == WheelStage::Cut && mFollowTurnPrevCut < 1.0f && mCut >= 1.0f;
            mFollowTurnPrevCut = mStage == WheelStage::Cut ? mCut : 0.0f;
            if (cutEnded)
            {
                const float across = -std::cos(mCutAngle);
                if (std::abs(across) > 0.2f && std::isfinite(input.mSwingSpeed))
                {
                    mFollowTurnAmplitude = degrees * (std::numbers::pi_v<float> / 180.0f) * across
                        * std::clamp(input.mSwingSpeed / 1200.0f, 0.3f, 1.0f);
                    mFollowTurnTime = 0.0f;
                }
            }
            if (mFollowTurnAmplitude != 0.0f)
            {
                mFollowTurnTime += dt;
                const float t = mFollowTurnTime, rise = 0.08f, fall = std::max(0.1f, seconds - rise);
                const float envelope = smoothStep(t < rise ? t / rise : 1.0f - std::clamp((t - rise) / fall, 0.0f, 1.0f));
                mTrunk.mTwist += mFollowTurnAmplitude * envelope;
                mTrunk.mTwistLead += mFollowTurnAmplitude * envelope;
                if (t >= rise + fall || !std::isfinite(mFollowTurnAmplitude))
                    mFollowTurnAmplitude = 0.0f;
            }
        }
        // The torso helps the hand reach: in an attack, while the physical
        // hand trails its target by over 2, the chest turns toward it (0.5 rad
        // at most), bends forward (0.35) or back (0.15) and tilts sideways
        // (0.35) at 1.5 rad/s; otherwise it comes back (HSC_TORSO_ASSIST).
        // Disabled on bare fists, which use anatomical shoulder-hip twists and
        // must never hunch 20+ deg forward while walking and punching.
        {
            const float rate = 1.5f * dt;
            const auto ease = [&](float& v) { v -= std::clamp(v, -rate, rate); };
            if (!bareFists && input.mHand && attacking)
            {
                const JPH::Vec3 t = mPose.mHand, h = *input.mHand;
                if ((t - h).Length() > 2.0f)
                {
                    const auto wrapPi = [](float a) {
                        constexpr float pi = std::numbers::pi_v<float>;
                        while (a > pi)
                            a -= 2.0f * pi;
                        while (a < -pi)
                            a += 2.0f * pi;
                        return a;
                    };
                    const float bearing = wrapPi(std::atan2(t.GetX(), t.GetY()) - std::atan2(h.GetX(), h.GetY()));
                    const float height = std::atan2(t.GetZ(), std::hypot(t.GetX(), t.GetY()))
                        - std::atan2(h.GetZ(), std::hypot(h.GetX(), h.GetY()));
                    const float forward = (t.GetY() - h.GetY()) - (t.GetZ() - h.GetZ());
                    mAssistTwist += std::clamp(0.5f * bearing, -rate, rate);
                    mAssistLean += std::clamp(-0.02f * forward, -rate, rate);
                    mAssistRoll += std::clamp(0.5f * height, -rate, rate);
                }
                else
                {
                    ease(mAssistTwist);
                    ease(mAssistLean);
                    ease(mAssistRoll);
                }
            }
            else if (!attacking)
            {
                ease(mAssistTwist);
                ease(mAssistLean);
                ease(mAssistRoll);
            }
            mAssistTwist = std::clamp(mAssistTwist, -0.5f, 0.5f);
            // Two-handed weapons carry high inertia; cap backward spine arch (positive
            // mAssistLean) so overhead/diagonal swings never pull the fighter backward
            // off balance into unprovoked topples on slopes.
            const float maxBackAssist = striker.mTwoHanded ? 0.03f : 0.15f;
            mAssistLean = std::clamp(mAssistLean, -0.35f, maxBackAssist);
            mAssistRoll = std::clamp(mAssistRoll, -0.35f, 0.35f);
            mTrunk.mAssistTwist = mAssistTwist;
            mTrunk.mAssistLean = mAssistLean;
            mTrunk.mAssistRoll = mAssistRoll;
            mTrunk.mTwist += mAssistTwist;
            mTrunk.mTwistLead += mAssistTwist;
            mTrunk.mLean += mAssistLean;
            if (striker.mTwoHanded && (mStage == WheelStage::Cut || mFollowTurnAmplitude != 0.0f))
                mTrunk.mLean -= 0.055f;
            mTrunk.mRoll += mAssistRoll;
        }
        // The body follows the foe assist (NPCs only; player has zero auto-aim):
        // in an attack the chest turns toward an aimed foe (0.4 rad at most) and
        // bends toward one up to 45 past the blade's sweet spot (0.3 at most), at
        // 3 rad/s (HSC_FOE_BODY 1, 0.006).
        {
            float wantTwist = 0.0f, wantLean = 0.0f;
            if (attacking && !actor.mPlayer && mFoe && mAim.mFoeAssist > 0.0f)
            {
                const float fx = mFoe->GetX(), fy = mFoe->GetY();
                const float flat = std::hypot(fx, fy);
                wantTwist = std::clamp(std::atan2(fx, fy) * mAim.mFoeAssist, -0.4f, 0.4f);
                const float excess = flat - (35.0f + 0.55f * striker.mTip);
                const float window = excess < 25.0f ? excess : std::max(0.0f, 25.0f - (excess - 25.0f) * 1.25f);
                wantLean = -std::clamp(0.006f * window * mAim.mFoeAssist, 0.0f, 0.3f);
            }
            if (!std::isfinite(wantTwist) || !std::isfinite(wantLean))
                wantTwist = wantLean = 0.0f;
            const float rate = 3.0f * dt;
            mFoeTwist += std::clamp(wantTwist - mFoeTwist, -rate, rate);
            mFoeLean += std::clamp(wantLean - mFoeLean, -rate, rate);
            mTrunk.mTwist += mFoeTwist;
            mTrunk.mTwistLead += mFoeTwist;
            mTrunk.mLean += mFoeLean;
        }
        // The low stance: the trunk bends further at a low cut, ramping in
        // briskly (5.5/s) so quick low cuts reach ground targets on time and
        // easing back smoothly (2.8/s). For the player, never apply automatic
        // stoop outside Wind and Cut (Guard/Recover stay upright) and cap
        // total forward lean from stoop + torso help to 0.52 rad (~30 deg)
        // so low targets never tip the player past the topple threshold.
        {
            bool overDowned = false;
            if (!bareFists && mFoeDowned && mFoe)
                overDowned = std::hypot(mFoe->GetX(), mFoe->GetY()) < striker.mTip + 75.0f && mFoe->GetY() > -20.0f;
            const float rawWant = actor.mPlayer
                ? (attacking ? (overDowned ? 1.0f : mAim.mLowWant) : 0.0f)
                : (overDowned ? 1.0f : (attacking ? mAim.mLowWant : 0.0f));
            // Bare fists aim with the arms and knees rather than folding the trunk 86 deg
            // forward over downed/dying foes (which toppled the player into cause=unheld).
            const float want = bareFists ? std::min(rawWant, 0.12f) : rawWant;
            const float lowRate = (want > mTrunk.mLow ? 5.5f : 2.8f) * dt;
            mTrunk.mLow += std::clamp(want - mTrunk.mLow, -lowRate, lowRate);
            if (!std::isfinite(mTrunk.mLow))
                mTrunk.mLow = 0.0f;
            if (!bareFists && input.mCrouched)
            {
                // Deep crouch already drops the hips ~30 u; fade base forward bow out
                // while sneak-walking so walk_stealth's hunch does not stack past 40 deg,
                // while stationary crouched attacks still bow cleanly onto downed foes!
                const float walkSpeed = std::hypot(input.mBodyVelocity.GetX(), input.mBodyVelocity.GetY());
                const float moveFade = 1.0f - std::clamp((walkSpeed - 25.0f) / 60.0f, 0.0f, 1.0f);
                mTrunk.mLean -= 0.16f * moveFade + mTrunk.mLow * (mFoeDowned ? 0.48f : 0.38f);
            }
            else
            {
                mTrunk.mLean -= mTrunk.mLow * (mFoeDowned ? 0.78f : 0.6f);
            }
            if (actor.mPlayer)
            {
                mTrunk.mLean = std::max(mTrunk.mLean, -0.48f);
                if (mTrunk.mLean < 0.0f)
                {
                    const float maxRoll = std::sqrt(std::max(0.0f, 0.50f * 0.50f - mTrunk.mLean * mTrunk.mLean));
                    mTrunk.mRoll = std::clamp(mTrunk.mRoll, -maxRoll, maxRoll);
                }
            }
        }
        // The high stance: when aiming upward (flyers, elevated foes, skyward
        // swings), lift the upper chest up to 0.24 rad (~14 deg) so the
        // shoulders open cleanly overhead without tipping balance backward.
        {
            const float wantHigh = attacking ? mAim.mHighWant : 0.0f;
            const float highRate = (wantHigh > mTrunk.mHigh ? 5.0f : 3.0f) * dt;
            mTrunk.mHigh += std::clamp(wantHigh - mTrunk.mHigh, -highRate, highRate);
            if (!std::isfinite(mTrunk.mHigh))
                mTrunk.mHigh = 0.0f;
            mTrunk.mLean += mTrunk.mHigh * (striker.mTwoHanded ? 0.10f : 0.24f);
        }
        // Running two-handed hafts (spears, staves): cap the sum of procedural
        // trunk lean and roll while running so hard swing reversals never stack
        // on top of the running posture past the topple threshold.
        if (striker.mWideSpearGrip)
        {
            const float runSpeed = std::hypot(input.mBodyVelocity.GetX(), input.mBodyVelocity.GetY());
            const float runBlend = std::clamp((runSpeed - 140.0f) / 80.0f, 0.0f, 1.0f);
            if (runBlend > 0.0f)
            {
                const float maxTilt = 0.50f - 0.42f * runBlend;
                const float tilt = std::hypot(mTrunk.mLean, mTrunk.mRoll);
                if (tilt > maxTilt && tilt > 1e-6f)
                {
                    const float scale = maxTilt / tilt;
                    mTrunk.mLean *= scale;
                    mTrunk.mRoll *= scale;
                }
            }
        }
        // The hips take their share of the turn (K2_HIP_TURN; play-6 bookmark,
        // "a lot more chest rotation when swinging sideways"): the spine's
        // three joints twist 53 deg at most, so a turn past that stopped at
        // the spine. The pelvis turns over the planted legs by `share` of the
        // lead turn (0.45 rad at most, inside the hips' 0.6), and the spine
        // is asked only the rest: the chest's turn from the actor stays the
        // keys'. The engine turns the root by mHipTurn.
        {
            // In a cut and its follow-through the cap rises to K2_CUT_HIP_CAP
            // (the hips' range is 0.6), so the chest turns further past the
            // stroke's end; it eases back in the recovery.
            const bool through = mStage == WheelStage::Cut || mFollowTurnAmplitude != 0.0f;
            const float capWant = through && actor.mCutHipCap > 0.45f ? std::min(actor.mCutHipCap, 0.6f) : 0.45f;
            mHipCap += std::clamp(capWant - mHipCap, -1.5f * dt, 1.5f * dt);
            float hip = 0.0f;
            if (actor.mHipShare > 0.0f)
                hip = std::clamp(actor.mHipShare * mTrunk.mTwistLead, -mHipCap, mHipCap);
            if (!std::isfinite(hip))
                hip = 0.0f;
            mTrunk.mHipTurn = hip;
            mTrunk.mTwist -= hip;
            mTrunk.mTwistLead -= hip;
        }
    }
}
