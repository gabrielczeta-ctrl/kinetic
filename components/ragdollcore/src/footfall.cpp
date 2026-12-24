#include <ragdollcore/footfall.hpp>
#include <ragdollcore/tuning.hpp>

#include <ragdollcore/twoboneik.hpp>
#include <ragdollcore/stepplanner.hpp>
#include <ragdollcore/unitmodel.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string_view>
#include <iomanip>
#include <span>
#include <sstream>

// Line-for-line port of applyFootfall (task/footfall-motionbricks
// 5898dbd9f9); the comments that explain each rule stay with it there and
// are summarised here. Keep the two in step until the adapter calls this.

namespace RagdollCore
{
    namespace
    {
        constexpr float sPi = 3.14159265f;

        JPH::Vec3 horizontal(JPH::Vec3 v)
        {
            v.SetZ(0.0f);
            return v;
        }

        float smoothstep(float x)
        {
            x = std::clamp(x, 0.0f, 1.0f);
            return x * x * (3.0f - 2.0f * x);
        }
    }

    FootfallSettings FootfallSettings::fromEnvironment()
    {
        FootfallSettings s;
        tuningList("OPENMW_RAGDOLL_FOOTFALL_GAIT", s.mGait);
        tuningList("OPENMW_RAGDOLL_FOOTFALL_REF", s.mReference);
        tuningList("OPENMW_RAGDOLL_FOOTFALL_CUSHION", s.mCushion);
        tuningList("OPENMW_RAGDOLL_FOOTFALL_TURN", s.mTurn);
        tuningList("OPENMW_RAGDOLL_FOOTFALL_ANCHOR_SETTLE", s.mAnchorSettle);
        tuningList("OPENMW_RAGDOLL_FOOTFALL_STAND_TURN", s.mStandTurn);
        s.mSettleStepMax = tuningFloat("OPENMW_RAGDOLL_FOOTFALL_SETTLE_STEP", s.mSettleStepMax);
        tuningList("OPENMW_RAGDOLL_FOOTFALL_CROUCH", s.mCrouch);
        tuningList("OPENMW_RAGDOLL_FOOTFALL_SNEAK", s.mSneak);
        tuningList("OPENMW_RAGDOLL_FOOTFALL_CROUCH_LEGS", s.mCrouchLegs);
        s.mStepUp = tuningFloat("OPENMW_RAGDOLL_FOOTFALL_STEP_UP", s.mStepUp);
        tuningList("OPENMW_RAGDOLL_FOOTFALL_EXTEND", s.mExtend);
        tuningList("OPENMW_RAGDOLL_FOOTFALL_EXTEND_I", s.mExtendIntegral);
        tuningList("OPENMW_RAGDOLL_FOOTFALL_LEAN", s.mLean);
        s.mCushion[1] = std::max(s.mCushion[1], 0.02f);
        s.mCushion[2] = std::clamp(s.mCushion[2], 0.0f, 0.9f);
        s.mBackTime = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_BACK_TIME", s.mBackTime);
        s.mLandTaper = std::clamp(tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_LAND_TAPER", s.mLandTaper), 0.0f, 0.9f);
        s.mMoveWidth = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_MOVE_WIDTH", s.mMoveWidth);
        s.mClipWidthMoving = tuningBool("OPENMW_RAGDOLL_FOOTFALL_CLIP_WIDTH", true);
        s.mLeadScale = tuningBool("OPENMW_RAGDOLL_FOOTFALL_LEAD_SCALE", true);
        s.mSideCorrection = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_SIDE_CORRECTION", s.mSideCorrection);
        s.mRunPathGain = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_RUN_PATH_GAIN", s.mRunPathGain);
        s.mTreadSnap = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_TREAD_SNAP", s.mTreadSnap);
        tuningList("OPENMW_RAGDOLL_FOOTFALL_STAIR", s.mStair);
        s.mRunLiftGain = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_RUN_LIFT_GAIN", s.mRunLiftGain);
        s.mFollowPath = tuningBool("OPENMW_RAGDOLL_FOOTFALL_PATH", true);
        s.mPathMatch = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_PATH_MATCH", s.mPathMatch);
        s.mRunPathMatch = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_RUN_PATH_MATCH", s.mRunPathMatch);
        s.mHighSpeedShaping
            = std::clamp(tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_HIGH_SPEED", s.mHighSpeedShaping), 0.0f, 1.0f);
        if (const char* text = tuningText("OPENMW_RAGDOLL_K2_FAST_RUN"))
        {
            float from = 0.0f, full = 0.0f;
            s.mFastRunShaping = std::sscanf(text, "%f,%f", &from, &full) == 2 && from > 0.0f && full > from
                ? std::array<float, 2>{ from, full }
                : std::array<float, 2>{ 0.0f, 0.0f };
        }
        s.mFastRunSprint = tuningBool("OPENMW_RAGDOLL_K2_FAST_SPRINT", false);
        s.mFastRunSprintTop = tuningNonNegativeFloat("OPENMW_RAGDOLL_K2_FAST_SPRINT_TOP", s.mFastRunSprintTop);
        s.mBound = std::clamp(tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_BOUND", s.mBound), 0.0f, 1.0f);
        s.mOverrunRun = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_OVERRUN_RUN", s.mOverrunRun);
        tuningList("OPENMW_RAGDOLL_FOOTFALL_DRAG_LIFT", s.mDragLift);
        s.mAirHold = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_AIR_HOLD", s.mAirHold);
        // K2_STRIDE_TURN, settled: "10,0.12" (the game's value; the library's
        // own default stays off for the simulator tests).
        s.mTurnCut = { 10.0f, 0.12f };
        // K2_TURN_STEP, settled: "14,0.3,0.3".
        s.mTurnStep = { 14.0f, 0.3f, 0.3f };
        tuningList("OPENMW_RAGDOLL_K2_STRIDE_LEAD_FIRST", s.mLeadFirst);
        // K2_STRIDE_SIDE_RISE, settled: "26,0.5,0.3" (26 u clears a standard
        // ~23 u street curb in one stride instead of pulling feet back behind it).
        s.mSideRise = { 26.0f, 0.5f, 0.3f };
        // K2_DESCENT, settled: "30,0.8,4".
        s.mDescent = { 30.0f, 0.8f, 4.0f };
        // K2_SIDE_STAIRS, settled: "1,0.3,0.05".
        s.mSideStairs = { 1.0f, 0.3f, 0.05f };
        s.mFirstStep = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_FIRST_STEP", s.mFirstStep);
        s.mRunSwingDamping = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_RUN_SWING_DAMPING", s.mRunSwingDamping);
        s.mRunSwingStiffness = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_RUN_SWING_STIFFNESS", s.mRunSwingStiffness);
        s.mLookAhead = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_LEAD", s.mLookAhead);
        s.mPathLead = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_PATH_LEAD", s.mPathLead);
        s.mSettle = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_SETTLE", s.mSettle);
        s.mClearance = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_CLEARANCE", s.mClearance);
        s.mStartBlend = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_START_BLEND", s.mStartBlend);
        s.mReach = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_REACH", s.mReach);
        s.mFootPitch = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_FOOT_PITCH", s.mFootPitch);
        s.mFootPitchStance = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_FOOT_PITCH_STANCE", s.mFootPitchStance);
        s.mFootPitchRate = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_FOOT_PITCH_RATE", s.mFootPitchRate);
        s.mStanceKnee = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_STANCE_KNEE", s.mStanceKnee);
        s.mRunStanceKnee = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_RUN_STANCE_KNEE", s.mRunStanceKnee);
        s.mArmedStanceKnee = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_ARMED_STANCE_KNEE", s.mArmedStanceKnee);
        s.mFootLevel = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_FOOT_LEVEL", s.mFootLevel);
        tuningList("OPENMW_RAGDOLL_FOOTFALL_STANCE_KNEE_AIR", s.mStanceKneeAir);
        s.mSwingFeedForward = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_SWING_FF", s.mSwingFeedForward);
        tuningList("OPENMW_RAGDOLL_FOOTFALL_CAPTURE", s.mCapture);
        tuningList("OPENMW_RAGDOLL_FOOTFALL_SLOPE", s.mSlope);
        tuningList("OPENMW_RAGDOLL_FOOTFALL_OVERRUN_PLAN", s.mOverrunPlan);
        tuningList("OPENMW_RAGDOLL_FOOTFALL_CONTACT_LAND", s.mContactLand);
        tuningList("OPENMW_RAGDOLL_FOOTFALL_MOTOR_LEAD", s.mMotorLead);
        s.mPhaseLock = std::clamp(tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_PHASE_LOCK", s.mPhaseLock), 0.0f, 1.0f);
        tuningList("OPENMW_RAGDOLL_FOOTFALL_LIFT_LEFT", s.mLiftLeft);
        // Cap lateral hip abduction in-game (~38 deg = 44 u from hip) so sharp
        // running cuts never splay into 60-72 u splits; simulator default stays 0.
        s.mHipRange = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_HIP_RANGE", 38.0f);
        s.mSideGait = std::clamp(tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_SIDE_GAIT", 1.0f), 0.0f, 1.0f);
        tuningList("OPENMW_RAGDOLL_FOOTFALL_SIDE_WALK", s.mSideWalk);
        s.mWidthBlend = tuningBool("OPENMW_RAGDOLL_FOOTFALL_WIDTH_BLEND", true);
        s.mStopLead = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_STOP_LEAD", s.mStopLead);
        s.mHipGap = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_HIP_GAP", s.mHipGap);
        s.mHipGapTurn = tuningNonNegativeFloat("OPENMW_RAGDOLL_FOOTFALL_HIP_GAP_TURN", s.mHipGapTurn);
        return s;
    }

    JPH::RVec3 FootfallFrame::worldPosition(JPH::Vec3Arg model) const
    {
        const JPH::Vec3 scaled = model / mInverseUniformScale;
        return mReferencePosition + mInverseReferenceRotation.Conjugated() * scaled;
    }

    JPH::Vec3 FootfallFrame::modelPosition(JPH::RVec3Arg world) const
    {
        return (mInverseReferenceRotation * JPH::Vec3(world - mReferencePosition)) * mInverseUniformScale;
    }

    JPH::Vec3 FootfallFrame::modelVector(JPH::Vec3Arg world) const
    {
        return (mInverseReferenceRotation * world) * mInverseUniformScale;
    }

    float footfallFootPitch(int clip, bool swinging, float phase)
    {
        static const float curves[3][2][11] = {
            { { 50, 71, 67, 52, 31, 23, 0, -21, -39, -31, -11 }, { -11, 0, 0, 0, 0, 0, 0, 2, 5, 19, 50 } },
            { { 60, 81, 99, 107, 94, 61, 48, 19, 1, -10, -3 }, { -3, -1, 0, 0, 1, 4, 10, 19, 35, 49, 60 } },
            { { 40, 52, 51, 45, 38, 35, 17, 1, -13, -23, -24 }, { -24, -5, 0, 0, 0, 1, 4, 8, 10, 20, 40 } },
        };
        const float* curve = curves[std::clamp(clip, 0, 2)][swinging ? 0 : 1];
        const float x = std::clamp(phase, 0.0f, 1.0f) * 10.0f;
        const std::size_t i = std::min<std::size_t>(static_cast<std::size_t>(x), 9);
        return curve[i] + (curve[i + 1] - curve[i]) * (x - static_cast<float>(i));
    }

    FastSprintGait fastSprintGait(float speed, float basePeriod, float baseDuty, std::array<float, 2> band,
        float sideShare, float legReach, float share)
    {
        FastSprintGait out;
        out.mPeriod = basePeriod;
        out.mDuty = baseDuty;
        if (!(band[0] > 0.0f && band[1] > band[0]) || !std::isfinite(speed) || speed <= band[0] || sideShare >= 0.45f)
            return out;
        const float bandU = smoothstep((speed - band[0]) / (band[1] - band[0]));
        const float forwardFade = 1.0f - smoothstep((sideShare - 0.15f) / 0.30f);
        const float blend = bandU * forwardFade * std::clamp(share, 0.0f, 1.0f);
        if (blend <= 0.0f)
            return out;
        out.mBlend = blend;

        // Cadence rises smoothly across 680..1300 u/s from ~2.95 to 3.40 steps/leg/s,
        // then holds so faster runs take longer flights rather than buzzing legs.
        const float cadenceU = smoothstep((speed - 680.0f) / 620.0f);
        const float sprintFreq = 2.95f + 0.45f * cadenceU;
        const float baseFreq = basePeriod > 1e-4f ? 0.5f / basePeriod : 2.14f;
        const float freq = baseFreq + (sprintFreq - baseFreq) * blend;
        const float cycle = 1.0f / std::max(freq, 0.5f);
        out.mPeriod = 0.5f * cycle;

        // Ground contact target ~85 u of travel (always <= 90/speed), capped
        // at duty <= 0.262 so both-feet-off stays cleanly in 45..60% even at 745 u/s.
        const float maxGroundedStance = 85.0f / std::max(speed, 1.0f);
        const float sprintStance = std::min(maxGroundedStance, 0.262f / sprintFreq);
        const float sprintDuty = std::clamp(sprintStance * sprintFreq, 0.20f, 0.262f);
        out.mDuty = baseDuty + (sprintDuty - baseDuty) * blend;

        const float reach = std::max(legReach, 45.0f);
        // Front-side sprinter reach: aim touchdown cleanly at +23.5..29.5 u IK target
        // (dynamic inertia lands at +31..36 u flat on the floor on tick 0 of stance
        // so the full stance sweeps back cleanly behind the hip).
        const float speedReachU = smoothstep((speed - 720.0f) / 360.0f);
        out.mTouchAhead = std::clamp((0.42f + 0.045f * speedReachU) * reach, 25.0f, 30.5f);
        out.mPawBack = std::clamp(0.090f * reach, 5.2f, 6.8f);
        out.mLeanDegrees = 23.0f;
        out.mFlightBob = 3.2f;
        out.mGlideBlend = smoothstep((speed - 1350.0f) / 250.0f);
        out.mGroundedStance = speed <= 1350.0f;
        return out;
    }

    FastSprintSwingSample fastSprintSwing(float phase, float liftAlong, float touchAhead, float pawBack,
        float legReach, float swingDuration)
    {
        const float u = std::clamp(phase, 0.0f, 1.0f);
        const float reach = std::max(legReach, 45.0f);
        const float safeDur = std::max(swingDuration, 0.05f);

        // Piecewise cubic Hermite through five front-side sprinter keypoints:
        // 0.00 lift-off -> 0.22 heel tucked under seat -> 0.42 high front knee
        // (thigh near level ~78-82 deg) -> 0.56 front apex -> 1.00 downward
        // paw-back sweep onto the floor right at phase 0.94..1.00.
        constexpr std::array<float, 5> knots{ 0.00f, 0.22f, 0.42f, 0.56f, 1.00f };
        const float startAlong = std::max(liftAlong, -0.58f * reach);
        const std::array<float, 5> alongY{
            startAlong,
            0.06f * reach,
            0.34f * reach,
            touchAhead + pawBack,
            touchAhead,
        };
        const float pawSpan = knots[4] - knots[3];
        const std::array<float, 5> alongM{
            1.45f * (alongY[1] - alongY[0]) / (knots[1] - knots[0]),
            (alongY[2] - alongY[0]) / (knots[2] - knots[0]),
            (alongY[3] - alongY[1]) / (knots[3] - knots[1]),
            -0.35f * pawBack / pawSpan,
            -2.10f * pawBack / pawSpan,
        };

        // Keep heel-lift target modest, drive knee high in front (~78 deg thigh),
        // then sweep the sole cleanly onto the floor right as paw-back finishes.
        const float heelLift = 0.24f * reach;
        const float kneeLift = 0.34f * reach;
        const float peakLift = 0.04f * reach;
        const std::array<float, 5> liftY{
            0.0f,
            heelLift,
            kneeLift,
            peakLift,
            0.0f,
        };
        const std::array<float, 5> liftM{
            0.9f * heelLift,
            0.0f,
            -0.35f * kneeLift / (knots[3] - knots[2]),
            -1.80f * peakLift / pawSpan,
            0.0f,
        };

        std::size_t seg = 0;
        while (seg + 1 < knots.size() - 1 && u > knots[seg + 1])
            ++seg;
        const float h = knots[seg + 1] - knots[seg];
        const float s = std::clamp((u - knots[seg]) / h, 0.0f, 1.0f);
        const float s2 = s * s;
        const float s3 = s2 * s;
        const float h00 = 2.0f * s3 - 3.0f * s2 + 1.0f;
        const float h10 = s3 - 2.0f * s2 + s;
        const float h01 = -2.0f * s3 + 3.0f * s2;
        const float h11 = s3 - s2;
        const float d00 = (6.0f * s2 - 6.0f * s) / h;
        const float d10 = 3.0f * s2 - 4.0f * s + 1.0f;
        const float d01 = (-6.0f * s2 + 6.0f * s) / h;
        const float d11 = 3.0f * s2 - 2.0f * s;

        FastSprintSwingSample sample;
        sample.mAlong = h00 * alongY[seg] + h10 * h * alongM[seg] + h01 * alongY[seg + 1] + h11 * h * alongM[seg + 1];
        const float dAlongDu = d00 * alongY[seg] + d10 * alongM[seg] + d01 * alongY[seg + 1] + d11 * alongM[seg + 1];
        sample.mAlongVelocity = dAlongDu / safeDur;
        const float rawLift = h00 * liftY[seg] + h10 * h * liftM[seg] + h01 * liftY[seg + 1] + h11 * h * liftM[seg + 1];
        sample.mLift = std::max(0.0f, rawLift);
        return sample;
    }

    float fastSprintHipPlaneCone(float authoredPlaneCone, float thighForwardRad, float fastSprintBlend)
    {
        if (!std::isfinite(authoredPlaneCone) || !std::isfinite(thighForwardRad) || !std::isfinite(fastSprintBlend))
            return authoredPlaneCone;
        const float sb = std::clamp(fastSprintBlend, 0.0f, 1.0f);
        if (sb <= 0.0f)
            return authoredPlaneCone;
        // Anatomical hip asymmetry: keep rear extension <= ~0.78 rad (~45 deg) so
        // 1000+ u/s lift-off cannot whip the folded shin straight up above the hip,
        // and open forward flexion smoothly to 1.45 rad (~83 deg) for high-knee drive.
        const float rearStop = std::min(authoredPlaneCone, 0.78f);
        const float forwardOpen = smoothstep((thighForwardRad - 0.05f) / 0.35f);
        const float target = rearStop + (std::max(authoredPlaneCone, 1.45f) - rearStop) * forwardOpen;
        return authoredPlaneCone + (target - authoredPlaneCone) * sb;
    }

    float fastSprintMotorTorqueScale(float speed, bool swinging, float fastSprintBlend, float legReach)
    {
        if (!std::isfinite(speed) || !std::isfinite(fastSprintBlend))
            return 1.0f;
        const float sb = std::clamp(fastSprintBlend, 0.0f, 1.0f);
        if (sb <= 0.0f)
            return 1.0f;
        // Swing needs strong hip-flexor torque (3.4-4.2x authored at a 59.5 u leg,
        // growing with the leg's inertia: half again at the game's 70 u) to recover and
        // paw down inside 0.21-0.24 s; stance stays moderate (1.6x) so ground
        // reaction torque never pitches the pelvis forward or pole-vaults it.
        if (!swinging)
            return 1.0f + 1.0f * sb;
        const float speedU = smoothstep((speed - 700.0f) / 450.0f);
        const float inertia = std::isfinite(legReach) ? std::pow(std::clamp(legReach / 59.5f, 0.8f, 1.35f), 2.5f) : 1.0f;
        return 1.0f + (2.4f + 0.8f * speedU) * inertia * sb;
    }

    void FootfallController::reset(FootfallOutput& output)
    {
        mSettleCenter.reset();
        for (std::size_t side = 0; side < 2; ++side)
        {
            if (mLegDampingScale[side] != 1.0f || mLegStiffnessScale[side] != 1.0f || mKneeGive[side] != 1.0f)
            {
                output.mSprings[side] = {};
                output.mSpringsChanged[side] = true;
            }
            mLegDampingScale[side] = 1.0f;
            mLegStiffnessScale[side] = 1.0f;
            mFootPitch[side] = 0.0f;
            mFootSideYaw[side] = 0.0f;
            mFootSideRoll[side] = 0.0f;
            mKneeGive[side] = 1.0f;
        }
        mPelvisDrop = std::max(0.0f, mPelvisDrop - 0.5f);
        mSprintFlightBob = 0.0f;
        mSprintReady = 0.0f;
        mSprintWait = 0.0f;
        mSprintGroundZ.reset();
        mSprintGroundRate = 0.0f;
        mSprintLevelTime = 1.0f;
        mUphillRun = 0.0f;
        mCushionDrop = 0.0f;
        mSideLean = 0.0f;
        mSideTwist = 0.0f;
        mTurnBank = 0.0f;
        mCommand = {};
        mFeet = {};
        mReady = false;
        mDoubleSupport = 0.0f;
        mClock = 0.0f;
        mWalking = false;
        mSinceLanding = 0.0f;
        mLiftDue = { false, false };
        mSideStairNext = 2;
        mSideStairsHold = 0.0f;
        mSideWalkStairs = 0.0f;
        mPreviousPelvis.reset();
        mSurplus = JPH::Vec3::sZero();
        mPreviousCommand.reset();
        mLaggedCommand.reset();
        mLaggedForward.reset();
        mLaggedTravel.reset();
        mCutHold = 0.0f;
        mTurnStepLeft = 0.0f;
        mYawRate = 0.0f;
        mTurnAcceleration = JPH::Vec3::sZero();
        mPreviousTurnSwingGoal = {};
        mExtendIntegral = 0.0f;
        mCrouchLength = -1.0f;
        mPinned = { false, false };
        mSwinging = { false, false };
        mPreviousRotation.clear();
        mPhysToDrive.reset();
        mHip = {};
        mPreviousGoal = {};
        mPreviousRelGoal = {};
        output.mAngularVelocity.clear();
    }

    struct FootfallController::StepWork
    {
        FootfallController& self;
        const FootfallInput& input;
        RagdollPose& drivePose;
        FootfallOutput& output;
        const FootfallSettings& settings;
        const bool loadPolicy;
        std::vector<Transform>& drive;
        const FootfallFrame& frame;
        const std::function<void(const std::string&)>& trace;
        const decltype(FootfallSettings::mGait)& gait;
        const decltype(FootfallSettings::mReference)& referenceScales;

        const std::vector<Transform>* phys = nullptr;
        float dt = 0.0f;
        float smoothing = 0.0f;
        std::array<const FootfallLeg*, 2> legs{ nullptr, nullptr };
        std::size_t pelvis = 0;
        JPH::Vec3 upModel = JPH::Vec3::sAxisZ();
        JPH::Quat physToDrive = JPH::Quat::sIdentity();
        JPH::RVec3 physPelvis = JPH::RVec3::sZero();
        std::array<JPH::RVec3, 2> physFeet{ JPH::RVec3::sZero(), JPH::RVec3::sZero() };
        JPH::Vec3 hipLeft = JPH::Vec3::sAxisX();
        bool hipLineKnown = false;
        std::array<JPH::Vec3, 2> clipOffset{ JPH::Vec3::sZero(), JPH::Vec3::sZero() };
        double actorZ = 0.0;
        float yaw = 0.0f;
        JPH::Vec3 forward = JPH::Vec3::sAxisY();
        JPH::Vec3 left = -JPH::Vec3::sAxisX();
        JPH::Vec3 command = JPH::Vec3::sZero();
        float speed = 0.0f;
        JPH::Vec3 pelvisVelocity = JPH::Vec3::sZero();
        JPH::Vec3 pelvisForward = JPH::Vec3::sAxisY();
        JPH::Vec3 pelvisLeft = -JPH::Vec3::sAxisX();
        JPH::Vec3 pelvisBoundedForward = JPH::Vec3::sAxisY();
        JPH::Vec3 pelvisBoundedLeft = -JPH::Vec3::sAxisX();
        float pelvisSpeed = 0.0f;
        float sharpCut = 0.0f;
        float turnIntensity = 0.0f;
        float acrossSigned = 0.0f;
        float sideShare = 0.0f;
        // Running off the facing (diagonally, sideways): each leg swings under its own hip along the travel.
        float crossover = 0.0f;
        float sideStride = 0.0f; // how much of _SIDE_WALK's shorter stride applies
        float diagShare = 0.0f;
        JPH::Vec3 strideForward = JPH::Vec3::sAxisY();
        std::size_t strafeLead = 0;
        std::size_t strafeTrail = 1;
        float strafeSign = 1.0f;
        JPH::Vec3 strafeDir = JPH::Vec3::sZero();
        bool captureOn = false;
        float captureTime = 0.3f;
        float legReach = 72.0f;
        JPH::Vec3 turnOffset = JPH::Vec3::sZero();
        JPH::Vec3 curveBankOffset = JPH::Vec3::sZero();
        float restHeight = 6.5f;
        float halfWidth = 10.0f;
        bool turnStep = false;
        bool procedural = false;
        float strideScale = 1.0f;
        float stepLength = 20.0f;
        float period = 0.45f;
        float liftHeight = 5.0f;
        float running = 0.0f;
        float highSpeed = 0.0f;
        float hsRelBlend = 0.0f;
        FastSprintGait fastSprint{};
        float duty = 0.62f;
        std::optional<FootfallGaitSample> reference;
        std::optional<FootfallGaitSample> referenceMirror;
        float referenceWeight = 0.0f;
        float runWeight = 0.0f;
        float forwardness = 1.0f;
        float referenceSwing = 0.0f;
        float moveWidth = 0.0f;
        float footWidth = 10.0f;
        bool stairOn = false;
        bool probeFix = false;
        int probeMisses = 0;
        bool slopeOn = false;
        float uphillRun = 0.0f;
        JPH::Vec3 travelDir = JPH::Vec3::sAxisY();
        bool moving = false;
        bool anySwing = false;
        FootfallCommand helperCommand;
        bool sideStairs = false;
        std::size_t sideLead = 0;
        JPH::Vec3 sideTravel = JPH::Vec3::sZero();

        StepWork(FootfallController& controller, const FootfallInput& in, RagdollPose& pose, FootfallOutput& out)
            : self(controller)
            , input(in)
            , drivePose(pose)
            , output(out)
            , settings(controller.mSettings)
            , loadPolicy(in.mLoadPolicyActive)
            , drive(pose.mBodyTransforms)
            , frame(in.mFrame)
            , trace(in.mTrace)
            , gait(controller.mSettings.mGait)
            , referenceScales(controller.mSettings.mReference)
        {
        }

        // ---- Geometry, ground & swing planning helpers ----

        JPH::Quat footBase(JPH::QuatArg pelvisRotation) const
        {
            if (settings.mFootLevel <= 0.0f)
                return JPH::Quat(pelvisRotation);
            const JPH::Quat level = (JPH::Quat::sFromTo(pelvisRotation * upModel, upModel) * pelvisRotation).Normalized();
            return settings.mFootLevel >= 1.0f ? level : pelvisRotation.SLERP(level, settings.mFootLevel).Normalized();
        }

        JPH::RVec3 physWorld(std::size_t body) const
        {
            return frame.worldPosition((*phys)[body].mTranslation);
        }

        std::optional<double> groundAt(const JPH::RVec3& point, double referenceZ) const
        {
            return input.mGround(point, referenceZ);
        }

        JPH::RVec3 spotFacing(std::size_t side, const JPH::RVec3& at, JPH::Vec3Arg facing) const
        {
            const JPH::Vec3 facingLeft(-facing.GetY(), facing.GetX(), 0.0f);
            const float sign = side == 0 ? 1.0f : -1.0f;
            // Balance V3 stage 6 / athletic battle stance: standing and slow-to-medium
            // combat footwork hold the widened, staggered stance shape instead of
            // collapsing feet into a narrow straight walk at speed >= 15 u/s.
            if (speed < 15.0f && input.mStanceShape)
            {
                const auto& shape = *input.mStanceShape;
                self.mDebug[2] = shape[0];
                return at + JPH::RVec3(facingLeft * (sign * shape[0]) + facing * (sign * shape[1]));
            }
            const float clipWidth = sign * clipOffset[side].Dot(left);
            float width = clipWidth > 3.0f && (speed < 15.0f || settings.mClipWidthMoving)
                ? std::clamp(clipWidth, 4.0f, 16.0f) * gait[2]
                : halfWidth;
            if (speed >= 15.0f)
            {
                const float narrow = std::min(width, moveWidth * (1.0f - 0.3f * runWeight));
                const float u = std::clamp((speed - 15.0f) / 60.0f, 0.0f, 1.0f);
                width += (narrow - width) * (settings.mWidthBlend ? u * u * (3.0f - 2.0f * u) : 1.0f);
                if (input.mStanceShape)
                {
                    const float cu = std::clamp((speed - 15.0f) / 150.0f, 0.0f, 1.0f);
                    const float combatBlend = 1.0f - cu * cu * (3.0f - 2.0f * cu);
                    width += ((*input.mStanceShape)[0] - width) * combatBlend;
                }
            }
            self.mDebug[2] = width;
            if (speed < 15.0f && !clipOffset[side].IsNearZero())
            {
                const float along = clipOffset[side].Dot(forward);
                return at + JPH::RVec3(facingLeft * (sign * width) + facing * std::clamp(along, -20.0f, 20.0f));
            }
            if (speed >= 15.0f && sideShare > 0.05f)
            {
                float along = 0.0f;
                if (input.mStanceShape)
                    along = sign * (*input.mStanceShape)[1] * 0.65f * sideShare * (1.0f - 0.55f * running);
                else
                    along = (side == strafeTrail ? 3.5f : -2.0f) * sideShare * (1.0f - 0.65f * running);
                return at + JPH::RVec3(facingLeft * (sign * width) + facing * along);
            }
            if (speed >= 15.0f && input.mStanceShape)
            {
                const float cu = std::clamp((speed - 15.0f) / 140.0f, 0.0f, 1.0f);
                const float combatBlend = 1.0f - cu * cu * (3.0f - 2.0f * cu);
                const float along = sign * (*input.mStanceShape)[1] * 0.50f * combatBlend * (1.0f - 0.5f * running);
                return at + JPH::RVec3(facingLeft * (sign * width) + facing * along);
            }
            return at + JPH::RVec3(facingLeft * (sign * width));
        }

        JPH::RVec3 spot(std::size_t side, const JPH::RVec3& at) const
        {
            return spotFacing(side, at, pelvisBoundedForward);
        }

        std::optional<double> groundNear(const JPH::RVec3& point, const JPH::RVec3& foot)
        {
            auto ground = groundAt(point, actorZ);
            if (ground || !probeFix)
                return ground;
            // Follow the ground from under the foot toward the point, 8 u at
            // a time, each step at most a riser (30 u) up or down: a
            // staircase is found however far it goes down, a ledge (a drop
            // past a riser) is not - as before, the capsule's height.
            auto at = groundAt(foot, foot.GetZ() - restHeight);
            if (!at)
                return std::nullopt;
            const JPH::Vec3 way = horizontal(JPH::Vec3(point - foot));
            const int steps = std::clamp(static_cast<int>(std::ceil(way.Length() / 8.0f)), 1, 16);
            for (int k = 1; k <= steps; ++k)
            {
                const auto next = groundAt(foot + JPH::RVec3(way * (static_cast<float>(k) / steps)), *at);
                if (!next || std::abs(*next - *at) > 30.0)
                    return std::nullopt;
                at = next;
            }
            ++probeMisses;
            return at;
        }

        JPH::Vec3 normalAt(const JPH::RVec3& point) const
        {
            if (!slopeOn)
                return JPH::Vec3::sAxisZ();
            const auto normal = input.mGroundNormal(point, point.GetZ() - restHeight);
            if (!normal || normal->IsNearZero() || normal->Normalized().GetZ() < 0.45f)
                return JPH::Vec3::sAxisZ();
            return normal->Normalized();
        }

        float restOn(JPH::Vec3Arg normal) const
        {
            if (!slopeOn)
                return restHeight;
            const float share = std::min(settings.mSlope[0], 1.0f);
            return restHeight * (1.0f + share * (1.0f / std::max(normal.GetZ(), 0.8f) - 1.0f));
        }

        float planarFinishOf(const Foot& foot) const
        {
            if (foot.mStepDown && settings.mStair[1] < 1.0f)
            {
                const float runShare = std::clamp((running - 0.25f) / 0.55f, 0.0f, 1.0f);
                return settings.mStair[1] + (0.94f - settings.mStair[1]) * runShare;
            }
            if (loadPolicy && !foot.mPathCurve && settings.mLoadPlanarFinish < 1.0f)
                return settings.mLoadPlanarFinish;
            return 1.0f;
        }

        JPH::RVec3 onTread(JPH::RVec3 target, std::size_t side)
        {
            if (settings.mTreadSnap > 0.0f)
            {
                // Smooth tilted slopes (> ~26 deg) are not stair treads; skip
                // riser-edge snapping so steep mountainsides never drag landings.
                if (slopeOn && normalAt(target).GetZ() < 0.90f)
                {
                    self.mFeet[side].mTreadZ.reset();
                    return target;
                }
                const JPH::Vec3 along = speed > 1.0f ? command / speed : forward;
                const JPH::RVec3 footAt = physFeet[side];
                const auto heightAt = [&](float offset) -> std::optional<double> {
                    return groundNear(target + JPH::RVec3(along * offset), footAt);
                };
                // Hysteresis: a raw target a few units either side of a riser
                // (pelvis-velocity noise) flipped the snap between the treads
                // every step - 18 u along and a riser up or down. When walking
                // briskly (> 90 u/s) or running forward on stairs (up OR down),
                // allow advancing onto the next tread instead of pulling the
                // stride back onto the old upper tread.
                const bool forwardStairAdvance = (running > 0.25f || speed > 90.0f) && forward.Dot(along) > 0.5f;
                if (const auto& kept = self.mFeet[side].mTreadZ)
                {
                    const auto now = heightAt(0.0f);
                    const bool advancingTread
                        = forwardStairAdvance && now && std::abs(*now - *kept) > 4.0 && std::abs(*now - *kept) <= 32.0;
                    if (now && !advancingTread && std::abs(*now - *kept) > 4.0)
                        for (const float offset : { 6.0f, -6.0f })
                            if (const auto h = heightAt(offset); h && std::abs(*h - *kept) <= 4.0)
                            {
                                target += JPH::RVec3(along * offset);
                                break;
                            }
                }
                const auto here = heightAt(0.0f);
                const auto before = heightAt(-12.0f), after = heightAt(12.0f);
                const auto differs = [&](const std::optional<double>& a) {
                    return here && a && std::abs(*a - *here) > 4.0;
                };
                if (here && (differs(before) || differs(after)))
                {
                    constexpr float spacing = 4.0f;
                    constexpr int samples = 6; // each way
                    float edgeBehind = -1e9f, edgeAhead = 1e9f;
                    std::optional<double> previous = here;
                    for (int k = 1; k <= samples; ++k)
                    {
                        const auto h = heightAt(k * spacing);
                        if (!h || !previous)
                            break;
                        if (std::abs(*h - *previous) > 4.0)
                        {
                            edgeAhead = (k - 0.5f) * spacing;
                            break;
                        }
                        previous = h;
                    }
                    previous = here;
                    for (int k = 1; k <= samples; ++k)
                    {
                        const auto h = heightAt(-k * spacing);
                        if (!h || !previous)
                            break;
                        if (std::abs(*h - *previous) > 4.0)
                        {
                            edgeBehind = -(k - 0.5f) * spacing;
                            break;
                        }
                        previous = h;
                    }
                    // The foot's extent along the travel: 11 u forward, 5 u
                    // strafing (the stair gait; else 11).
                    const float halfFoot = stairOn
                        ? 11.0f * std::abs(forward.Dot(along)) + 5.0f * std::abs(left.Dot(along)) : 11.0f;
                    bool snappedForwardStair = false;
                    // When running forward toward a stair edge (uphill riser
                    // +4..+28 u OR downhill step -28..-4 u, never a sheer wall
                    // or cliff drop), reach forward onto the next tread
                    // (bounded by hip reach to prevent splits) rather than
                    // pulling the landing backward onto the previous tread.
                    if (forwardStairAdvance && edgeAhead < 1e8f && edgeAhead <= 18.0f)
                    {
                        const auto stepH = heightAt(edgeAhead + 4.0f);
                        const double stepDelta = stepH ? (*stepH - *here) : 0.0;
                        const bool validStairStep = stepH && std::abs(stepDelta) > 4.0 && std::abs(stepDelta) <= 28.0;
                        if (validStairStep)
                        {
                            const float maxForwardSnap = std::max(settings.mTreadSnap, 20.0f);
                            const float forwardShift = std::clamp(edgeAhead + halfFoot, 0.0f, maxForwardSnap);
                            const auto treadH = heightAt(forwardShift);
                            if (treadH && std::abs(*treadH - *stepH) <= 4.0)
                            {
                                const JPH::RVec3 candidate = target + JPH::RVec3(along * forwardShift);
                                const auto& geometry = legs[side]->mGeometry;
                                const float legReach
                                    = geometry ? geometry->mUpperOffset.Length() + geometry->mLowerOffset.Length() : 72.0f;
                                const float hipFlat
                                    = horizontal(JPH::Vec3(candidate - physWorld(legs[side]->mHip))).Length();
                                if (hipFlat <= 0.78f * legReach)
                                {
                                    target = candidate;
                                    snappedForwardStair = true;
                                }
                            }
                        }
                    }
                    if (!snappedForwardStair)
                    {
                        float wanted = 0.0f;
                        if (edgeAhead - edgeBehind >= 2.0f * halfFoot)
                            wanted = std::clamp(0.0f, edgeBehind + halfFoot, edgeAhead - halfFoot);
                        else if (edgeAhead < 1e8f && edgeBehind > -1e8f)
                            wanted = 0.5f * (edgeAhead + edgeBehind);
                        target += JPH::RVec3(along * std::clamp(wanted, -settings.mTreadSnap, settings.mTreadSnap));
                    }
                    // A tread only where an edge was found: on a smooth slope
                    // the kept height dragged every re-aim 6 u back (SLOPE-01
                    // stand 40 fell 3 of 4).
                    if (edgeAhead < 1e8f || edgeBehind > -1e8f)
                        self.mFeet[side].mTreadZ = groundNear(target, footAt);
                    else
                        self.mFeet[side].mTreadZ.reset();
                }
                else
                    self.mFeet[side].mTreadZ.reset();
            }
            return target;
        }

        JPH::RVec3 keepAcrossHips(JPH::RVec3 target, std::size_t side, const JPH::RVec3& otherAt) const
        {
            if (settings.mHipGap <= 0.0f || !hipLineKnown)
                return target;
            const float sign = side == 0 ? 1.0f : -1.0f;
            float turnShare = 1.0f;
            if (settings.mHipGapTurn > 0.0f)
            {
                const float aligned = std::clamp(std::abs(hipLeft.Dot(left)), 0.0f, 1.0f);
                const float full = 1.0f - std::cos(settings.mHipGapTurn * sPi / 180.0f);
                turnShare = std::clamp((1.0f - aligned) / std::max(full, 1e-4f), 0.0f, 1.0f);
            }
            const float gap = settings.mHipGap * footWidth * turnShare;
            const float across = sign * JPH::Vec3(target - otherAt).Dot(hipLeft);
            if (across < gap)
                target += JPH::RVec3(hipLeft * (sign * (gap - across)));
            return target;
        }

        JPH::RVec3 sideRise(JPH::RVec3 target, std::size_t side)
        {
            const auto& other = self.mFeet[1 - side];
            const JPH::RVec3 otherAt = other.mSwinging ? other.mTarget : other.mPin;
            const float sign = side == 0 ? 1.0f : -1.0f;
            if (settings.mSideRise[0] > 0.0f && speed > 15.0f && speed <= 185.0f
                && std::abs(command.Dot(left)) / speed >= settings.mSideRise[1])
            {
                // The other foot's ground from its pin or landing, set from the
                // ground with the rest height: a probe there misses once the
                // capsule has climbed 40 u past it (11-07: the cap skipped).
                // Against its own take-off too, at most two rises: two swings
                // capped on each other's landings climbed a tread each (11-07).
                const std::optional<double> stance = otherAt.GetZ() - restHeight;
                const double own = self.mFeet[side].mPin.GetZ() - restHeight;
                const JPH::Vec3 along = command / speed;
                const float toward = JPH::Vec3(otherAt - target).Dot(along) >= 0.0f ? 1.0f : -1.0f;
                const JPH::Vec3 step = along * (4.0f * toward);
                const float halfFoot = 11.0f * std::abs(forward.Dot(along)) + 5.0f * std::abs(left.Dot(along));
                const auto apart = [&](const JPH::RVec3& at) {
                    return sign * JPH::Vec3(at - otherAt).Dot(left) >= 1.2f * footWidth - 0.01f;
                };
                const JPH::RVec3 aimed = target;
                bool moved = false;
                // At most back to the other foot.
                const int most = std::min(64, static_cast<int>(std::abs(JPH::Vec3(otherAt - target).Dot(along)) / 4.0f) + 1);
                for (int k = 0; stance && k < most; ++k)
                {
                    // No ground found: further than the probe sees, back too.
                    const auto here = groundNear(target, physFeet[side]);
                    if (here && std::abs(*here - *stance) <= settings.mSideRise[0]
                        && std::abs(*here - own) <= 2.0f * settings.mSideRise[0])
                        break;
                    const JPH::RVec3 next = target + JPH::RVec3(step);
                    if (!apart(next))
                        break;
                    target = next;
                    moved = true;
                }
                if (moved)
                {
                    // The found spot is just past the tread's edge: the whole
                    // foot onto it.
                    const JPH::RVec3 next = target + JPH::RVec3(step * (halfFoot / 4.0f));
                    if (apart(next))
                        target = next;
                    self.mFeet[side].mTreadZ.reset();
                    if (trace)
                    {
                        std::ostringstream line;
                        line << std::fixed << std::setprecision(1) << "RAGDOLL_FOOTFALL_SIDE_RISE side=" << side
                             << " from=" << aimed.GetX() << "," << aimed.GetY() << " to=" << target.GetX() << ","
                             << target.GetY() << " stance_z=" << *stance;
                        trace(line.str());
                    }
                }
            }
            return target;
        }

        static JPH::Vec3 rotateHoriz(JPH::Vec3Arg v, float rad)
        {
            const float c = std::cos(rad);
            const float s = std::sin(rad);
            return JPH::Vec3(v.GetX() * c - v.GetY() * s, v.GetX() * s + v.GetY() * c, 0.0f);
        }

        // Exact constant-curvature circular-arc displacement of the pelvis over
        // `remaining` seconds under filtered heading turn rate `self.mYawRate`,
        // writing the predicted heading rotation `outTheta` (CCW rad).
        JPH::Vec3 predictPelvisArc(float remaining, float& outTheta) const
        {
            const float omega = self.mYawRate * (1.0f - sharpCut);
            outTheta = std::clamp(omega * remaining, -1.15f, 1.15f);
            if (std::abs(outTheta) > 0.02f && remaining > 1e-4f)
            {
                const float effOmega = outTheta / remaining;
                const JPH::Vec3 ccw(-command.GetY(), command.GetX(), 0.0f);
                return command * (std::sin(outTheta) / effOmega)
                    + ccw * ((1.0f - std::cos(outTheta)) / effOmega);
            }
            outTheta = 0.0f;
            return command * remaining;
        }

        JPH::RVec3 landingTarget(std::size_t side, float remaining)
        {
            // _STOP_LEAD: stopping, beside where the pelvis comes to rest.
            if (input.mStopping && settings.mStopLead > 0.0f)
            {
                JPH::RVec3 target = spot(side, physPelvis + JPH::RVec3(horizontal(pelvisVelocity) * settings.mStopLead));
                const auto& other = self.mFeet[1 - side];
                const JPH::RVec3 otherAt = other.mSwinging ? other.mTarget : other.mPin;
                const float sign = side == 0 ? 1.0f : -1.0f;
                const float across = sign * JPH::Vec3(target - otherAt).Dot(left);
                if (across < 1.2f * footWidth)
                    target += JPH::RVec3(left * (sign * (1.2f * footWidth - across)));
                target = keepAcrossHips(target, side, otherAt);
                const auto ground = groundNear(target, physFeet[side]);
                target.SetZ((ground ? *ground : actorZ) + restHeight);
                return target;
            }
            // Full crossover landing for off-axis running (blended smoothly over `crossover`
            // below instead of snapping at a 0.5 cliff).
            const auto computeCrossTarget = [&]() -> JPH::RVec3 {
                const JPH::RVec3 hipWorld = physWorld(legs[side]->mHip);
                JPH::Vec3 extra = horizontal(pelvisVelocity - command) * 0.10f;
                if (extra.Length() > 0.12f * legReach)
                    extra = extra.Normalized() * (0.12f * legReach);
                const float runFrac = smoothstep((speed - 140.0f) / 140.0f);
                const float reachShare = 0.18f + 0.12f * runFrac;
                const float shared = smoothstep((std::abs(acrossSigned) - 0.75f) / 0.2f);
                const float leadFore = 0.08f + 0.05f * runFrac;
                const float trailBack = -(0.12f + 0.08f * runFrac);
                JPH::RVec3 ct = JPH::RVec3(hipWorld.GetX(), hipWorld.GetY(), physPelvis.GetZ())
                    + JPH::RVec3(command * remaining + extra + travelDir * (reachShare * legReach)
                        + pelvisBoundedForward * ((side == strafeLead ? leadFore : trailBack) * legReach * shared));
                ct = onTread(ct, side);
                ct = sideRise(ct, side);
                const auto ground = groundNear(ct, physFeet[side]);
                ct.SetZ((ground ? *ground : actorZ) + restHeight);
                return ct;
            };
            if (crossover >= 0.99f && !self.mSettleCenter)
                return computeCrossTarget();
            JPH::Vec3 lead = command * (0.5f * duty * 2.0f * period);
            if (reference && referenceWeight > 0.0f && speed > 1e-3f)
            {
                float scale = 1.0f;
                if (settings.mLeadScale)
                {
                    const float tableCycle = reference->mSwingTime / std::max(0.2f, 1.0f - reference->mDuty);
                    const float tableStance = reference->mDuty * tableCycle;
                    scale = std::clamp(duty * 2.0f * period / std::max(tableStance, 0.05f), 0.5f, 2.5f);
                }
                lead += (command / speed * (reference->mLead * scale) - lead) * referenceWeight;
            }
            self.mDebug[0] = speed > 1e-3f ? lead.Dot(command) / speed : 0.0f;
            if (!captureOn)
            {
                const JPH::Vec3 excess = pelvisVelocity - command;
                const JPH::Vec3 along = speed > 1e-3f ? command / speed : forward;
                const JPH::Vec3 ahead = along * excess.Dot(along);
                lead += (ahead + (excess - ahead) * settings.mSideCorrection) * 0.12f;
            }
            self.mDebug[1] = speed > 1e-3f ? ((pelvisVelocity - command) * 0.12f).Dot(command) / speed : 0.0f;
            const float maxLeadAhead = speed > 360.0f
                ? std::min(0.66f * stepLength + 16.0f, (0.78f + 0.12f * highSpeed) * legReach)
                : (0.6f * stepLength + 10.0f);
            const float uphillLeadScale = 1.0f - 0.24f * uphillRun * (1.0f - sideShare);
            const float crouchLeadScale = input.mSneaking ? 0.52f : 1.0f;
            lead *= uphillLeadScale * crouchLeadScale;
            float leadCap = maxLeadAhead * uphillLeadScale;
            if (input.mSneaking)
                leadCap = std::min(leadCap, 0.36f * legReach);
            if (lead.Length() > leadCap)
                lead = lead.Normalized() * leadCap;
            // WALK-02: the landing goes where the surplus carries the weight
            // (the capture point), sideways too, up to a share of the leg.
            if (captureOn)
            {
                JPH::Vec3 surplus = self.mSurplus * (settings.mCapture[0] * captureTime);
                // During unhit forward running (e.g. landing off a ridge onto a cross-slope),
                // damp transient lateral surplus spikes so a foot never kicks 35+ u sideways.
                const bool mostlyForward = speed > 130.0f && std::abs(command.Dot(pelvisBoundedForward)) > 0.82f * speed
                    && sideShare < 0.25f;
                if (!input.mLoadPolicyActive && mostlyForward)
                {
                    const JPH::Vec3 cmdAxis = command / speed;
                    const JPH::Vec3 alongSurplus = cmdAxis * surplus.Dot(cmdAxis);
                    const JPH::Vec3 latSurplus = surplus - alongSurplus;
                    surplus = alongSurplus + latSurplus * 0.28f;
                }
                const float most = std::max(0.0f, settings.mCapture[2]) * legReach;
                if (surplus.Length() > most)
                    surplus = surplus.Normalized() * most;
                lead += surplus;
                self.mDebug[1] = speed > 1e-3f ? surplus.Dot(command) / speed : surplus.Length();
            }
            // An anchor settle lands about where the body should stand.
            const JPH::RVec3 base = self.mSettleCenter ? *self.mSettleCenter : physPelvis;
            const bool sharpPivot = sharpCut > 0.15f || pelvisForward.Dot(forward) < 0.8480481f;
            const float cutStrideScale = 1.0f - 0.28f * sharpCut;
            float arcTheta = 0.0f;
            const JPH::Vec3 arcDisp = sharpPivot ? (command * remaining) : predictPelvisArc(remaining, arcTheta);
            const JPH::Vec3 touchFwd = (!sharpPivot && std::abs(arcTheta) > 1e-3f)
                ? rotateHoriz(pelvisBoundedForward, arcTheta).NormalizedOr(pelvisBoundedForward)
                : pelvisBoundedForward;
            const JPH::Vec3 touchLeft(-touchFwd.GetY(), touchFwd.GetX(), 0.0f);
            const JPH::Vec3 rotatedLead
                = (!sharpPivot && std::abs(arcTheta) > 1e-3f) ? rotateHoriz(lead, arcTheta) : lead;
            // Path-driven sharp-cut plant brace (Kimodo 64/64 cut rule): while
            // momentum is still bending around the corner, let the outside foot
            // brace slightly outward away from the new heading without ever pushing
            // the inside foot across the pelvis midline.
            JPH::Vec3 cutOutwardBrace = JPH::Vec3::sZero();
            if (sharpCut > 0.15f && !self.mSettleCenter && self.mLaggedTravel && speed > 140.0f
                && pelvisForward.Dot(forward) > 0.50f)
            {
                const JPH::Vec3 curDir = command / speed;
                const JPH::Vec3 away = *self.mLaggedTravel - curDir * self.mLaggedTravel->Dot(curDir);
                const float sideSign = side == 0 ? 1.0f : -1.0f;
                if (away.LengthSq() > 0.02f)
                {
                    const JPH::Vec3 awayDir = away.Normalized();
                    const float ownSide = sideSign * awayDir.Dot(pelvisBoundedLeft);
                    if (ownSide > 0.15f)
                        cutOutwardBrace = awayDir * (0.14f * legReach * sharpCut * ownSide);
                }
            }
            const JPH::RVec3 touchPelvis = base + JPH::RVec3(arcDisp * cutStrideScale);
            const bool steadyCurve = !sharpPivot && (std::abs(arcTheta) > 0.04f || turnIntensity > 0.10f);
            const JPH::RVec3 curveCenter = (steadyCurve && !self.mSettleCenter)
                ? (touchPelvis + JPH::RVec3(curveBankOffset))
                : touchPelvis;
            const JPH::Vec3 extraTurnOffset = steadyCurve ? JPH::Vec3::sZero() : turnOffset;
            JPH::RVec3 target = spotFacing(
                side, curveCenter + JPH::RVec3(rotatedLead * cutStrideScale + extraTurnOffset + cutOutwardBrace), touchFwd);
            const auto& other = self.mFeet[1 - side];
            const JPH::RVec3 otherAt = other.mSwinging ? other.mTarget : other.mPin;
            const float sign = side == 0 ? 1.0f : -1.0f;
            // Biomechanical sideways step-and-gather: instead of flinging both feet
            // symmetrically along `command` (which slammed the trailing foot into the
            // no-cross guard and triggered turnCut chops or 200+ u splits), the lead
            // foot steps cleanly outward ahead of its hip while the trailing foot
            // gathers inward under its own hip behind the planted lead foot.
            if (sideShare > 0.05f && !self.mSettleCenter)
            {
                const JPH::Vec3 cmdFwd = pelvisBoundedForward * command.Dot(pelvisBoundedForward);
                const JPH::Vec3 leadFwd = pelvisBoundedForward * lead.Dot(pelvisBoundedForward);
                const float cmdLat = std::abs(command.Dot(strafeDir));
                const float bodyLat = std::max(0.0f, pelvisVelocity.Dot(strafeDir));
                const float effLatSpeed = 0.80f * cmdLat + 0.20f * std::min(bodyLat, cmdLat * 1.15f);
                const float sideStance = duty * 2.0f * period;
                JPH::RVec3 sideTarget = target;
                if (side == strafeLead)
                {
                    // Reach half a stance ahead of touchPelvis so the lead foot carries the
                    // pelvis upright through mid-stance instead of landing behind the hip.
                    const float leadReachOut = std::clamp(0.56f * effLatSpeed * sideStance + 6.0f, 11.5f, 23.5f);
                    const JPH::Vec3 disp = (cmdFwd * remaining + leadFwd) * cutStrideScale
                        + strafeDir * (effLatSpeed * remaining + leadReachOut) + turnOffset * 0.30f;
                    sideTarget = spot(side, base + JPH::RVec3(disp));
                    // Clamp lateral reach relative to where the hip WILL BE at touchdown,
                    // not where it stood at liftoff (clamping at liftoff stranded the lead foot
                    // 30+ u behind the moving pelvis).
                    const JPH::RVec3 touchHip = physWorld(legs[side]->mHip) + JPH::RVec3(arcDisp * cutStrideScale);
                    const JPH::Vec3 fromHipHoriz = horizontal(JPH::Vec3(sideTarget - touchHip));
                    const float maxSideReach = 0.54f * legReach;
                    if (fromHipHoriz.Length() > maxSideReach)
                        sideTarget = touchHip + JPH::RVec3(fromHipHoriz.Normalized() * maxSideReach);
                }
                else
                {
                    const float gatherLead = std::clamp(0.44f * effLatSpeed * sideStance + 4.0f, 8.0f, 17.5f);
                    const JPH::Vec3 disp = (cmdFwd * remaining + leadFwd) * cutStrideScale
                        + strafeDir * (effLatSpeed * remaining + gatherLead) + turnOffset * 0.25f;
                    sideTarget = spot(side, base + JPH::RVec3(disp));
                    const float gatherGap = std::max(1.22f * footWidth, 12.5f);
                    const float behindOther = JPH::Vec3(otherAt - sideTarget).Dot(strafeDir);
                    if (behindOther < gatherGap)
                        sideTarget -= JPH::RVec3(strafeDir * (gatherGap - behindOther));
                    // Never let an already-trailing lead foot shove the gather foot far behind
                    // where the pelvis will be at touchdown.
                    const float trailLag = JPH::Vec3(touchPelvis - sideTarget).Dot(strafeDir);
                    const float maxTrailLag = 0.35f * legReach;
                    if (trailLag > maxTrailLag)
                        sideTarget += JPH::RVec3(strafeDir * (trailLag - maxTrailLag));
                }
                target = target + (sideTarget - target) * sideShare;
            }
            // _HIP_RANGE (item 15): no further out to the side than the hip
            // swings the leg (abduction), measured from where the hip will be at touchdown.
            if (settings.mHipRange > 0.0f)
            {
                const JPH::RVec3 touchHip = physWorld(legs[side]->mHip) + JPH::RVec3(arcDisp * cutStrideScale);
                const float most = legReach * std::sin(std::min(settings.mHipRange, 80.0f) * sPi / 180.0f);
                const float out = sign * JPH::Vec3(target - touchHip).Dot(pelvisBoundedLeft);
                if (out > most)
                    target -= JPH::RVec3(pelvisBoundedLeft * (sign * (out - most)));
            }
            // Moderate lead-foot outward splay on steady diagonal walks so the
            // leading leg doesn't lunge wide while the trailing leg steps short.
            const bool diagTouchGuard = !sharpPivot && diagShare > 0.10f && sideShare < 0.70f;
            const bool diagWalkSmooth = diagTouchGuard && !steadyCurve && sideShare < 0.35f && crossover < 0.5f
                && speed < 210.0f;
            if (diagWalkSmooth && !self.mSettleCenter && side == strafeLead)
            {
                const float maxDiagLeadLat = std::max(footWidth + 13.0f, 21.0f);
                const float leadOut = sign * JPH::Vec3(target - touchPelvis).Dot(pelvisBoundedLeft);
                if (leadOut > maxDiagLeadLat)
                    target -= JPH::RVec3(pelvisBoundedLeft * (sign * (leadOut - maxDiagLeadLat)));
            }
            // Bound how far a stance foot stranded across the pelvis (after a sharp
            // cut, diagonal stride, OR cross-slope / post-landing lateral pelvis drift)
            // can push `target` outward, while leaving pure sideways strafes untouched.
            JPH::RVec3 guardOther = otherAt;
            const bool forwardDriftGuard = !sharpPivot && speed > 110.0f
                && std::abs(command.Dot(pelvisBoundedForward)) > 0.82f * speed && sideShare < 0.25f;
            const JPH::RVec3 refPelvis
                = steadyCurve ? curveCenter : ((forwardDriftGuard || diagTouchGuard) ? touchPelvis : physPelvis);
            const JPH::Vec3 refLeft = steadyCurve ? touchLeft : pelvisBoundedLeft;
            const float otherIntrusion = sign * JPH::Vec3(otherAt - refPelvis).Dot(refLeft);
            const float maxOtherIntrusion = diagWalkSmooth ? 2.0f : 4.0f;
            if ((sharpPivot || forwardDriftGuard || diagTouchGuard || steadyCurve) && otherIntrusion > maxOtherIntrusion)
                guardOther -= JPH::RVec3(refLeft * (sign * (otherIntrusion - maxOtherIntrusion)));
            const float across = sign * JPH::Vec3(target - guardOther).Dot(refLeft);
            float minGap = steadyCurve ? std::max(1.0f * footWidth, 9.5f) : (1.2f * footWidth);
            if (diagWalkSmooth)
            {
                // On steady diagonal walks the two feet are separated fore-and-aft along
                // forward, so a compact lateral clearance keeps legs uncrossed without
                // shoving the trailing foot far behind the pelvis.
                const float longSep = std::abs(JPH::Vec3(target - otherAt).Dot(pelvisBoundedForward));
                const float foreClear = smoothstep((longSep - 10.0f) / 16.0f);
                minGap = footWidth * (1.2f - 0.72f * foreClear);
            }
            self.mGuardHeld[side] = std::max(0.0f, minGap - across);
            if ((!steadyCurve && across < minGap) || (steadyCurve && speed < 480.0f && across < minGap))
                target += JPH::RVec3(refLeft * (sign * (minGap - across)));
            // On steady curved turns, sharp cuts, or steady diagonals, keep each
            // landing strictly on its own side of the pelvis midline so inside
            // strides never cross the hips.
            if (steadyCurve || sharpPivot || diagShare > 0.10f)
            {
                const JPH::Vec3 midLeft = sharpPivot ? pelvisLeft : refLeft;
                const float minPelvisSide = (steadyCurve || sharpPivot)
                    ? std::max(0.55f * footWidth, 4.5f)
                    : (diagWalkSmooth ? (0.10f * footWidth) : (0.30f * footWidth));
                const float pelvisAcross = sign * JPH::Vec3(target - refPelvis).Dot(midLeft);
                if (pelvisAcross < minPelvisSide)
                    target += JPH::RVec3(midLeft * (sign * (minPelvisSide - pelvisAcross)));
                if (sharpPivot)
                {
                    const float touchAcross = sign * JPH::Vec3(target - touchPelvis).Dot(midLeft);
                    if (touchAcross < minPelvisSide)
                        target += JPH::RVec3(midLeft * (sign * (minPelvisSide - touchAcross)));
                }
            }
            // Strafing, the tread shift runs along `left`: it must not undo
            // the gap above (it brought the feet together or crossed them).
            const JPH::RVec3 unsnapped = target;
            target = onTread(target, side);
            if (!steadyCurve && sign * JPH::Vec3(target - guardOther).Dot(refLeft) < minGap - 0.01f)
            {
                target = unsnapped;
                self.mFeet[side].mTreadZ.reset();
            }
            if (!steadyCurve)
                target = keepAcrossHips(target, side, guardOther);
            target = sideRise(target, side);
            if (!input.mLoadPolicyActive && !self.mSettleCenter && (forwardDriftGuard || steadyCurve)
                && sideShare < 0.25f)
            {
                const float maxRunLateral = footWidth + 8.0f;
                const float runOut = sign * JPH::Vec3(target - refPelvis).Dot(refLeft);
                if (runOut > maxRunLateral)
                    target -= JPH::RVec3(refLeft * (sign * (runOut - maxRunLateral)));
            }
            // Prevent extreme splits (76-86 u) during sharp forward<->backward
            // combat reversals where the trailing foot is stranded behind in the
            // old travel direction while surplus + command throw the swing foot
            // far out in the opposite direction. Active strictly during genuine
            // direction reversals at walk/combat speeds so normal walking,
            // strafing, and high-speed sprints keep their full stride geometry.
            if (!self.mSettleCenter && legReach > 1.0f && speed > 20.0f && speed < 240.0f)
            {
                const JPH::Vec3 cmdDir = command / speed;
                const bool laggedOpposite = self.mLaggedTravel && self.mLaggedTravel->Dot(cmdDir) < -0.20f;
                const float bodySpeed = pelvisVelocity.Length();
                const bool velOpposite = bodySpeed > 40.0f && pelvisVelocity.Dot(cmdDir) < -0.20f * bodySpeed;
                if (laggedOpposite || velOpposite)
                {
                    const float maxFromPelvis = std::clamp(0.52f * legReach, 26.0f, 34.0f);
                    const JPH::Vec3 fromPelvis = horizontal(JPH::Vec3(target - touchPelvis));
                    if (fromPelvis.Length() > maxFromPelvis && fromPelvis.Length() > 1e-3f)
                        target = touchPelvis + JPH::RVec3(fromPelvis.Normalized() * maxFromPelvis);
                    const float maxReversalSpan = std::clamp(0.84f * legReach, 54.0f, 62.0f);
                    const JPH::Vec3 footSpan = horizontal(JPH::Vec3(target - otherAt));
                    const float spanLen = footSpan.Length();
                    if (spanLen > maxReversalSpan && spanLen > 1e-3f)
                    {
                        target = otherAt + JPH::RVec3(footSpan * (maxReversalSpan / spanLen));
                        if (!steadyCurve)
                        {
                            const float postAcross = sign * JPH::Vec3(target - guardOther).Dot(refLeft);
                            if (postAcross < 1.2f * footWidth)
                                target += JPH::RVec3(refLeft * (sign * (1.2f * footWidth - postAcross)));
                        }
                    }
                }
            }
            const auto ground = groundNear(target, physFeet[side]);
            target.SetZ((ground ? *ground : actorZ) + restHeight);
            if (crossover > 0.01f && !self.mSettleCenter)
            {
                const JPH::RVec3 ct = computeCrossTarget();
                target = target + (ct - target) * crossover;
                const auto blendGround = groundNear(target, physFeet[side]);
                target.SetZ((blendGround ? *blendGround : actorZ) + restHeight);
            }
            return target;
        }

        JPH::RVec3 highSpeedTouchWorld(std::size_t side)
        {
            const JPH::RVec3 hipWorld = physWorld(legs[side]->mHip);
            const float sign = side == 0 ? 1.0f : -1.0f;
            JPH::RVec3 target;
            if (sideShare >= 0.45f)
            {
                const float reachOut = side == strafeLead ? (14.0f + 6.0f * highSpeed) : (5.0f + 3.0f * highSpeed);
                target = spot(side, physPelvis + JPH::RVec3(strafeDir * reachOut));
                if (side == strafeTrail)
                {
                    const auto& other = self.mFeet[1 - side];
                    const JPH::RVec3 otherAt = other.mSwinging ? other.mTarget : other.mPin;
                    const float gatherGap = std::max(1.30f * footWidth, 13.5f);
                    const float behindOther = JPH::Vec3(otherAt - target).Dot(strafeDir);
                    if (behindOther < gatherGap)
                        target -= JPH::RVec3(strafeDir * (gatherGap - behindOther));
                }
            }
            else
            {
                const float uphillScale = 1.0f - 0.24f * uphillRun * (1.0f - sideShare);
                const float cutScale = 1.0f - 0.28f * sharpCut;
                // Expand into genuine long athletic bounding strides above normal
                // running speed (> 360 u/s) while keeping lateral tracks cleanly
                // separated so high-speed boots never scissor across the midline.
                const float touchAhead = std::clamp(
                    (0.52f + 0.18f * highSpeed) * legReach * uphillScale * cutScale, 26.0f, 0.72f * legReach);
                const float hsHalfWidth = std::max(footWidth, 6.5f);
                const float trackLat = footWidth + (hsHalfWidth - footWidth) * highSpeed;
                target = physPelvis + JPH::RVec3(travelDir * touchAhead + pelvisBoundedLeft * (sign * trackLat));
                if (diagShare > 0.10f)
                {
                    const float pelvisAcross = sign * JPH::Vec3(target - physPelvis).Dot(pelvisBoundedLeft);
                    const float minPelvisSide = 0.30f * footWidth;
                    if (pelvisAcross < minPelvisSide)
                        target += JPH::RVec3(pelvisBoundedLeft * (sign * (minPelvisSide - pelvisAcross)));
                }
            }
            if (settings.mHipRange > 0.0f)
            {
                const float most = legReach * std::sin(std::min(settings.mHipRange, 80.0f) * sPi / 180.0f);
                const float out = sign * JPH::Vec3(target - hipWorld).Dot(pelvisBoundedLeft);
                if (out > most)
                    target -= JPH::RVec3(pelvisBoundedLeft * (sign * (out - most)));
            }
            const auto ground = groundNear(target, hipWorld);
            target.SetZ((ground ? *ground : actorZ) + restHeight);
            return target;
        }

        JPH::RVec3 fastSprintTouchWorld(std::size_t side)
        {
            const JPH::RVec3 hipWorld = physWorld(legs[side]->mHip);
            const float sign = side == 0 ? 1.0f : -1.0f;
            const float uphillScale = 1.0f - 0.24f * uphillRun * (1.0f - sideShare);
            const float cutScale = 1.0f - 0.28f * sharpCut;
            const float turnScale = 1.0f - 0.14f * turnIntensity;
            const float touchAhead = fastSprint.mTouchAhead * uphillScale * cutScale * turnScale;
            const float trackLat = std::max(footWidth, 6.5f);
            JPH::RVec3 target = physPelvis + JPH::RVec3(travelDir * touchAhead + pelvisBoundedLeft * (sign * trackLat));
            if (diagShare > 0.10f)
            {
                const float pelvisAcross = sign * JPH::Vec3(target - physPelvis).Dot(pelvisBoundedLeft);
                const float minPelvisSide = 0.30f * footWidth;
                if (pelvisAcross < minPelvisSide)
                    target += JPH::RVec3(pelvisBoundedLeft * (sign * (minPelvisSide - pelvisAcross)));
            }
            if (settings.mHipRange > 0.0f)
            {
                const float most = legReach * std::sin(std::min(settings.mHipRange, 80.0f) * sPi / 180.0f);
                const float out = sign * JPH::Vec3(target - hipWorld).Dot(pelvisBoundedLeft);
                if (out > most)
                    target -= JPH::RVec3(pelvisBoundedLeft * (sign * (out - most)));
            }
            const auto ground = groundNear(target, hipWorld);
            target.SetZ((ground ? *ground : actorZ) + restHeight);
            return target;
        }

        void scanStair(std::size_t side)
        {
            Foot& foot = self.mFeet[side];
            foot.mStair = false;
            foot.mStepDown = false;
            if (!stairOn)
                return;
            ++foot.mScans;
            JPH::Vec3 dir = horizontal(JPH::Vec3(foot.mTarget - foot.mPin));
            const float distance = dir.Length();
            if (distance < 4.0f)
                return;
            dir /= distance;
            const JPH::RVec3 footAt = foot.mPin;
            const int samples = std::clamp(static_cast<int>(std::ceil(distance / 4.0f)), 1, 20);
            const double minRiser = std::max(6.0, static_cast<double>(distance / static_cast<float>(samples)) * 1.12);
            const bool treadLikeNormals = !slopeOn || foot.mPinNormal.GetZ() > 0.92f || foot.mTargetNormal.GetZ() > 0.92f;
            std::optional<double> previous;
            bool riser = false;
            for (int k = 0; treadLikeNormals && k <= samples; ++k)
            {
                const auto g = groundNear(
                    foot.mPin + JPH::RVec3(dir * (distance * static_cast<float>(k) / static_cast<float>(samples))), footAt);
                if (!g)
                    continue;
                if (previous && std::abs(*g - *previous) > minRiser && std::abs(*g - *previous) <= 30.0)
                    riser = true;
                previous = g;
            }
            const auto pinGround = groundNear(foot.mPin, footAt);
            const auto targetGround = groundNear(foot.mTarget, footAt);
            foot.mStair = riser;
            foot.mStepDown = riser && pinGround && targetGround && *pinGround - *targetGround > 4.0
                && *pinGround - *targetGround <= 72.0;
            foot.mPinGround = pinGround ? *pinGround : foot.mPin.GetZ() - restHeight;
            foot.mLockedZ = foot.mTarget.GetZ();
            foot.mSwingDir = dir;
            if (trace && riser)
            {
                std::ostringstream line;
                line << std::fixed << std::setprecision(2) << "RAGDOLL_FOOTFALL_STAIR side=" << side
                     << " down=" << foot.mStepDown << " scan=" << foot.mScans << " upper="
                     << (pinGround ? *pinGround : 0.0) << " lower=" << (targetGround ? *targetGround : 0.0)
                     << " probe_miss=" << probeMisses;
                trace(line.str());
            }
        }

        JPH::Vec3 swingOffset(std::size_t /*side*/, float t, const std::array<std::array<float, 21>, 3>& path) const
        {
            const float x = std::clamp(t, 0.0f, 1.0f) * 20.0f;
            const std::size_t i = std::min<std::size_t>(static_cast<std::size_t>(x), 19);
            const auto at = [&](const std::array<float, 21>& c) { return c[i] + (c[i + 1] - c[i]) * (x - static_cast<float>(i)); };
            const float gain = 1.0f + (settings.mRunPathGain - 1.0f) * running;
            const float kick = at(path[0]) - path[0][0];
            const float along = path[0][0] + (kick < 0.0f ? kick * gain : kick);
            return travelDir * along; // the reference's sideways swing spread the legs
        }

        void startSwing(std::size_t side, float duration, bool gaitStep = false)
        {
            Foot& foot = self.mFeet[side];
            const bool turn = gaitStep && turnStep;
            if (turn)
            {
                const float minTurnDuration = settings.mTurnStep[2] * (1.0f - 0.40f * sideShare);
                duration = std::max(duration, minTurnDuration);
            }
            // Sprinting, a leg that leaves the floor while the other one is in the air
            // lands half a cycle after it: legs that swing together land together, and
            // then neither is under the body (the falls from 276 to 980 u/s, 12-17).
            const Foot& otherFoot = self.mFeet[1 - side];
            if (gaitStep && fastSprint.mBlend > 0.0f && fastSprint.mGroundedStance && otherFoot.mSwinging)
            {
                const float otherLeft = std::max(0.0f, 1.0f - otherFoot.mPhase) * otherFoot.mDuration;
                const float apart = std::min(otherLeft + fastSprint.mPeriod, 1.6f * duration);
                duration += std::max(0.0f, apart - duration) * fastSprint.mBlend;
            }
            foot.mSwinging = true;
            output.mSwingStarted[side] = true;
            foot.mPin = physFeet[side];
            {
                const JPH::RVec3 hipAtLift = physWorld(legs[side]->mHip);
                const JPH::Vec3 rawRel = horizontal(JPH::Vec3(physFeet[side] - hipAtLift));
                const float maxRearLift = fastSprint.mBlend > 0.0f
                    ? std::max(0.84f * legReach, 50.0f)
                    : (0.56f + 0.10f * highSpeed) * legReach;
                const float along = std::clamp(rawRel.Dot(travelDir), -maxRearLift, 0.24f * legReach);
                const float maxLat = 16.0f;
                const float across = std::clamp(rawRel.Dot(pelvisBoundedLeft), -maxLat, maxLat);
                foot.mLiftAlong = along;
                foot.mLiftAcross = across;
                foot.mLiftRel = travelDir * along + pelvisBoundedLeft * across;
            }
            foot.mPhase = 0.0f;
            foot.mDuration = duration;
            foot.mLift = liftHeight;
            foot.mLiftFloor = foot.mLiftFloorGoal = turn ? settings.mTurnStep[0] : 0.0f;
            if (turn && trace)
            {
                std::ostringstream line;
                line << std::fixed << std::setprecision(2) << "RAGDOLL_FOOTFALL_TURN_STEP start side=" << side
                     << " time=" << duration << " lift=" << foot.mLiftFloor << " gait_lift=" << liftHeight;
                trace(line.str());
            }
            foot.mLiftCurve.reset();
            foot.mProgressCurve.reset();
            if (reference && referenceWeight > 0.0f && self.mWalking)
            {
                std::array<float, 21> lift, progress;
                const float liftGain = 1.0f + (settings.mRunLiftGain - 1.0f) * running;
                const float tableBlend = referenceWeight * (1.0f - 0.85f * sideShare);
                for (std::size_t i = 0; i < lift.size(); ++i)
                {
                    const float t = static_cast<float>(i) / static_cast<float>(lift.size() - 1);
                    const float arc = liftHeight * std::sin(sPi * t);
                    const float ease = t * t * t * (10.0f + t * (-15.0f + 6.0f * t));
                    lift[i] = (arc + (reference->mLift[i] * referenceScales[1] - arc) * tableBlend) * liftGain;
                    if (settings.mLandTaper > 0.0f && t > 1.0f - settings.mLandTaper)
                        lift[i] *= smoothstep((1.0f - t) / settings.mLandTaper);
                    progress[i] = ease + (reference->mProgress[i] - ease) * tableBlend;
                }
                foot.mLiftCurve = lift;
                foot.mProgressCurve = progress;
            }
            foot.mTreadZ.reset();
            foot.mScans = 0;
            foot.mTarget = landingTarget(side, duration);
            foot.mWorldTarget = foot.mTarget;
            if (hsRelBlend > 0.0f && speed > 15.0f && !input.mStopping && !self.mSettleCenter)
            {
                const JPH::RVec3 hsTarget = highSpeedTouchWorld(side);
                foot.mTarget = foot.mWorldTarget + (hsTarget - foot.mWorldTarget) * hsRelBlend;
            }
            else if (fastSprint.mBlend > 0.0f && speed > 15.0f && !input.mStopping && !self.mSettleCenter)
            {
                const JPH::RVec3 sprintTarget = fastSprintTouchWorld(side);
                foot.mTarget = foot.mWorldTarget + (sprintTarget - foot.mWorldTarget) * fastSprint.mBlend;
            }
            foot.mTargetNormal = normalAt(foot.mTarget);
            foot.mTargetNormalAt = foot.mTarget;
            foot.mPathCurve.reset();
            const auto& legReference = side == 0 || !referenceMirror ? reference : referenceMirror;
            const bool climbTargetUp = foot.mTarget.GetZ() > foot.mPin.GetZ() + 6.0 || uphillRun > 0.25f;
            // The reference path carries every run up to the hip-relative swing.
            // It used to stop at 460 u/s, where that mode once began: above it
            // the planted foot slid at 0.3-0.5 of the body's speed for 0.1.
            if (settings.mFollowPath && sideShare < 0.45f && diagShare < 0.45f && hsRelBlend <= 0.0f && !climbTargetUp
                && turnIntensity < 0.30f && sharpCut < 0.20f
                && legReference && referenceWeight > 0.0f && self.mWalking && legReference->mHasPath)
            {
                foot.mPathCurve = legReference->mPath;
                const JPH::RVec3 hip = physWorld(legs[side]->mHip);
                foot.mPathStart = horizontal(JPH::Vec3(physFeet[side] - hip) - swingOffset(side, 0.0f, *foot.mPathCurve));
                const float pathMatch = settings.mPathMatch + (settings.mRunPathMatch - settings.mPathMatch) * running;
                if (trace)
                {
                    std::ostringstream line;
                    line << std::fixed << std::setprecision(3) << "RAGDOLL_FOOTFALL_PATH side=" << side
                         << " mismatch=" << foot.mPathStart.Length() << " along=" << foot.mPathStart.Dot(travelDir)
                         << " match=" << pathMatch << " kept=" << (foot.mPathStart.Length() <= pathMatch);
                    trace(line.str());
                }
                if (foot.mPathStart.Length() > pathMatch)
                    foot.mPathCurve.reset();
            }
            // A walking step down follows the planar finish, not the reference
            // path; while running forward downhill, keep the running swing path
            // so the gait doesn't collapse into a stiff walking goose-step.
            scanStair(side);
            if (foot.mStepDown && !(running > 0.35f && (speed <= 1.0f || forward.Dot(command / speed) > 0.5f)))
                foot.mPathCurve.reset();
        }

        JPH::RVec3 sideStairLanding(std::size_t side)
        {
            const Foot& foot = self.mFeet[side];
            const Foot& other = self.mFeet[1 - side];
            const float halfFoot = 5.0f;
            const float gap = 1.2f * footWidth + 2.0f;
            JPH::RVec3 target;
            if (side == sideLead)
            {
                const JPH::RVec3 from = foot.mPin;
                const auto base = groundNear(from, physFeet[side]);
                std::optional<float> edge, nextEdge;
                std::optional<double> level = base;
                for (int k = 1; level && k <= 20; ++k)
                {
                    const auto g = groundNear(from + JPH::RVec3(sideTravel * (4.0f * k)), physFeet[side]);
                    if (!g)
                        break;
                    if (std::abs(*g - *level) > 4.0)
                    {
                        (edge ? nextEdge : edge) = 4.0f * k - 2.0f;
                        if (nextEdge)
                            break;
                        level = g;
                    }
                }
                float along = 28.0f;
                if (edge)
                {
                    along = *edge + 2.0f * halfFoot + gap + 2.0f;
                    if (nextEdge)
                        along = std::min(along, *nextEdge - halfFoot - 2.0f);
                    along = std::max(along, *edge + halfFoot + 2.0f);
                }
                // Not ahead of the trailing foot by more than a leg can spread.
                target = from + JPH::RVec3(sideTravel * along);
            }
            else
            {
                // Beside the leading foot, a gap behind it, at its own spot
                // across the travel.
                const float apart = JPH::Vec3(other.mPin - foot.mPin).Dot(sideTravel);
                target = foot.mPin + JPH::RVec3(sideTravel * std::max(0.0f, apart - gap - 2.0f * halfFoot));
            }
            const auto ground = groundNear(target, physFeet[side]);
            target.SetZ((ground ? *ground : actorZ) + restHeight);
            return target;
        }

        float cushionEnvelope(float age) const
        {
            const float duration = settings.mCushion[1];
            return age >= 0.0f && age < duration ? std::sin(sPi * age / duration) : 0.0f;
        }

        void sampleVelocity(std::size_t body)
        {
            const JPH::Quat rotation = drive[body].mRotation;
            const auto previous = self.mPreviousRotation.find(body);
            JPH::Vec3 velocity = JPH::Vec3::sZero();
            if (previous != self.mPreviousRotation.end())
            {
                const JPH::Quat delta = (rotation * previous->second.Conjugated()).Normalized().EnsureWPositive();
                JPH::Vec3 axis;
                float angle = 0.0f;
                delta.GetAxisAngle(axis, angle);
                if (angle > 1e-5f)
                    velocity = axis * (angle / dt);
            }
            if (!moving && !self.mFeet[0].mSwinging && !self.mFeet[1].mSwinging)
                velocity = JPH::Vec3::sZero();
            output.mAngularVelocity[body] = velocity;
            self.mPreviousRotation[body] = rotation;
        }

        // ---- Sequential per-step phases ----

        bool prepareFrame()
        {
            output.mSwingStarted = { false, false };
            output.mMotorFootGoal = {};
            output.mMotorFootVelocity = { JPH::Vec3::sZero(), JPH::Vec3::sZero() };
            output.mTurnSpringBlend = 0.0f;
            output.mTurnSwingGoal = {};
            output.mTurnSwingVelocity = { JPH::Vec3::sZero(), JPH::Vec3::sZero() };
            output.mSwingPawFinish = { 1.0f, 1.0f };
            self.mPinned = { false, false };
            self.mSwinging = { false, false };
            output.mPinned = { false, false };
            output.mSwinging = { false, false };
            output.mSpringsChanged = { false, false };
            output.mAngularVelocity.clear();
            dt = input.mDt;
            const bool eligible = input.mEligible && input.mLegs[0] && input.mLegs[1] && input.mPhysicsPose
                && input.mGround && dt > 0.0f;
            legs = { input.mLegs[0] ? &*input.mLegs[0] : nullptr,
                input.mLegs[1] ? &*input.mLegs[1] : nullptr };
            pelvis = input.mPelvis;
            bool sized = eligible && pelvis < drive.size() && pelvis < input.mPhysicsPose->mBodyTransforms.size();
            for (const auto* leg : legs)
                sized = sized && leg && leg->mHip < drive.size() && leg->mKnee < drive.size() && leg->mFoot < drive.size()
                    && leg->mHip < input.mPhysicsPose->mBodyTransforms.size()
                    && leg->mFoot < input.mPhysicsPose->mBodyTransforms.size();
            const JPH::Vec3 upModelRaw = input.mFrame.modelVector(JPH::Vec3::sAxisZ());
            if (!sized || upModelRaw.IsNearZero())
            {
                self.reset(output);
                return false;
            }
            phys = &input.mPhysicsPose->mBodyTransforms;
            upModel = upModelRaw.Normalized();
            smoothing = 1.0f - std::exp(-dt * 2.0f * sPi * 10.0f);
            const JPH::Quat rawPhysToDrive
                = (drive[pelvis].mRotation * (*phys)[pelvis].mRotation.Conjugated()).Normalized().EnsureWPositive();
            self.mPhysToDrive = self.mPhysToDrive ? self.mPhysToDrive->SLERP(rawPhysToDrive, smoothing).Normalized() : rawPhysToDrive;
            physToDrive = *self.mPhysToDrive;
            physPelvis = physWorld(pelvis);
            physFeet = { physWorld(legs[0]->mFoot), physWorld(legs[1]->mFoot) };
            // _HIP_GAP: the physical hip line, left hip minus right (horizontal).
            hipLeft = JPH::Vec3(physWorld(legs[0]->mHip) - physWorld(legs[1]->mHip));
            hipLeft.SetZ(0.0f);
            hipLineKnown = hipLeft.LengthSq() > 1.0f;
            if (hipLineKnown)
                hipLeft = hipLeft.Normalized();
            // The clip's own foot placement around its pelvis.
            clipOffset = { JPH::Vec3::sZero(), JPH::Vec3::sZero() };
            if (input.mClipPose && pelvis < input.mClipPose->mBodyTransforms.size())
            {
                const auto& clip = input.mClipPose->mBodyTransforms;
                const JPH::RVec3 clipPelvis = frame.worldPosition(clip[pelvis].mTranslation);
                for (std::size_t side = 0; side < 2; ++side)
                    if (legs[side]->mFoot < clip.size())
                    {
                        clipOffset[side] = JPH::Vec3(frame.worldPosition(clip[legs[side]->mFoot].mTranslation) - clipPelvis);
                        clipOffset[side].SetZ(0.0f);
                    }
            }
            actorZ = input.mActorZ;
            yaw = input.mYaw;
            forward = JPH::Vec3(std::sin(yaw), std::cos(yaw), 0.0f);
            left = JPH::Vec3(-forward.GetY(), forward.GetX(), 0.0f);
            // If the drive animation itself rotates the pelvis significantly off
            // actor yaw (e.g. vanilla sheathed walkleft/walkright turning Bip01 +-90 deg
            // into travel, or OpenMW's turn-to-movement mLegsYawRadians turning +-45..90 deg),
            // align Footfall's leg frame with the actual hip line so strides, foot placement,
            // and knee bend stay anatomically aligned instead of twisting 90 deg into hip limits.
            {
                JPH::Vec3 driveHipLeft = JPH::Vec3(
                    frame.worldPosition(drive[legs[0]->mHip].mTranslation)
                    - frame.worldPosition(drive[legs[1]->mHip].mTranslation));
                driveHipLeft.SetZ(0.0f);
                if (driveHipLeft.LengthSq() > 1.0f)
                {
                    driveHipLeft = driveHipLeft.Normalized();
                    const JPH::Vec3 rawDriveFwd = driveHipLeft.Cross(JPH::Vec3::sAxisZ()).NormalizedOr(forward);
                    const float cosOff = std::clamp(rawDriveFwd.Dot(forward), -1.0f, 1.0f);
                    const float angOff = std::acos(cosOff);
                    const float startRad = input.mArmed ? (42.0f * sPi / 180.0f) : (26.0f * sPi / 180.0f);
                    const float fullRad = input.mArmed ? (62.0f * sPi / 180.0f) : (48.0f * sPi / 180.0f);
                    const float clipYawShare = smoothstep((angOff - startRad) / (fullRad - startRad));
                    if (clipYawShare > 1e-3f)
                    {
                        const float crossZ = forward.GetX() * rawDriveFwd.GetY() - forward.GetY() * rawDriveFwd.GetX();
                        const float signedAng = crossZ >= 0.0f ? angOff : -angOff;
                        forward = rotateHoriz(forward, signedAng * clipYawShare).NormalizedOr(forward);
                        left = JPH::Vec3(-forward.GetY(), forward.GetX(), 0.0f);
                    }
                }
            }
            command = horizontal(input.mCommandVelocity);
            speed = command.Length();
            pelvisVelocity = command;
            if (self.mPreviousPelvis)
                pelvisVelocity = horizontal(JPH::Vec3(physPelvis - *self.mPreviousPelvis)) / dt;
            self.mPreviousPelvis = physPelvis;
            // True rigid pelvis heading (unaffected by alternating thigh swing): on
            // gentle turns (<= 32 deg) pelvisBoundedForward == forward identically;
            // on instant 90-180 deg camera flicks while the physical pelvis turns at
            // ~240 deg/s, bound lateral stance orientation to within 32 deg of the
            // physical hips so left/right foot targets never flip across the midline.
            const JPH::Vec3 fwdModel = frame.modelVector(forward).NormalizedOr(JPH::Vec3::sAxisY());
            pelvisForward = frame.mInverseReferenceRotation.Conjugated() * (physToDrive.Conjugated() * fwdModel);
            pelvisForward.SetZ(0.0f);
            pelvisForward = pelvisForward.LengthSq() > 1e-4f ? pelvisForward.Normalized() : forward;
            pelvisLeft = JPH::Vec3(-pelvisForward.GetY(), pelvisForward.GetX(), 0.0f);
            pelvisBoundedForward = forward;
            {
                constexpr float maxPelvisYawLead = 32.0f * sPi / 180.0f;
                const float pelvisCos = std::clamp(pelvisForward.Dot(forward), -1.0f, 1.0f);
                if (speed >= 15.0f && pelvisCos < std::cos(maxPelvisYawLead))
                {
                    const float crossZ = pelvisForward.GetX() * forward.GetY() - pelvisForward.GetY() * forward.GetX();
                    float turnSign = crossZ >= 0.0f ? 1.0f : -1.0f;
                    if (std::abs(crossZ) < 1e-3f)
                        turnSign = command.Dot(pelvisLeft) >= 0.0f ? 1.0f : -1.0f;
                    const float c = std::cos(maxPelvisYawLead);
                    const float s = std::sin(maxPelvisYawLead) * turnSign;
                    pelvisBoundedForward = JPH::Vec3(pelvisForward.GetX() * c - pelvisForward.GetY() * s,
                        pelvisForward.GetX() * s + pelvisForward.GetY() * c, 0.0f)
                                               .NormalizedOr(forward);
                }
            }
            pelvisBoundedLeft = JPH::Vec3(-pelvisBoundedForward.GetY(), pelvisBoundedForward.GetX(), 0.0f);
            // Sharp running cut factor: 0 at walk speeds (<= 140 u/s), on straight
            // running, steady continuous curves up to 150 deg/s (lag <= 23 deg < 38 deg),
            // and sustained intentional strafes; ramps smoothly to 1 immediately when
            // facing or travel direction snaps > 38 deg while running so sharp cuts
            // never masquerade as sideways strafes or trigger cross-slope overrun lifts.
            pelvisSpeed = pelvisVelocity.Length();
            const float cutLagAlpha = 1.0f - std::exp(-dt / 0.16f);
            float facingLagCos = 1.0f;
            float travelLagCos = 1.0f;
            if (speed > 140.0f)
            {
                const JPH::Vec3 curTravel = command / speed;
                if (self.mLaggedForward)
                {
                    facingLagCos = std::clamp(self.mLaggedForward->Dot(forward), -1.0f, 1.0f);
                    *self.mLaggedForward
                        = (*self.mLaggedForward + (forward - *self.mLaggedForward) * cutLagAlpha).NormalizedOr(forward);
                }
                else
                    self.mLaggedForward = forward;
                if (self.mLaggedTravel)
                {
                    travelLagCos = std::clamp(self.mLaggedTravel->Dot(curTravel), -1.0f, 1.0f);
                    *self.mLaggedTravel
                        = (*self.mLaggedTravel + (curTravel - *self.mLaggedTravel) * cutLagAlpha).NormalizedOr(curTravel);
                }
                else
                    self.mLaggedTravel = curTravel;
            }
            else
            {
                self.mLaggedForward = forward;
                self.mLaggedTravel.reset();
            }
            const float velCos = (speed > 140.0f && pelvisSpeed > 140.0f)
                ? std::clamp(pelvisVelocity.Dot(command) / (pelvisSpeed * speed), -1.0f, 1.0f)
                : 1.0f;
            const float cutCos = std::min({ velCos, facingLagCos, travelLagCos });
            sharpCut = std::clamp((0.7880108f - cutCos) / (0.7880108f - (-0.25f)), 0.0f, 1.0f);
            self.mCutHold = sharpCut > 0.15f ? 0.28f : std::max(0.0f, self.mCutHold - dt);
            // Biomechanical lateral / strafe gait factor: strictly for predominantly
            // sideways movement (> 53 deg off forward/backward, |sin| > 0.80) so 45-deg
            // diagonal walking and running (|sin(45)| = 0.707) keep full forward-stride
            // cadence instead of doubling step count or crab-stepping.
            acrossSigned
                = speed > 15.0f ? std::clamp(command.Dot(pelvisBoundedLeft) / speed, -1.0f, 1.0f) : 0.0f;
            sideShare = settings.mSideGait > 0.0f
                ? smoothstep((std::abs(acrossSigned) - 0.80f) / 0.16f) * settings.mSideGait * (1.0f - 0.85f * sharpCut)
                : 0.0f;
            // The legs pass each other from _SIDE_WALK's speed up (0 = only in a run, over 200..260 u/s).
            // Not on stairs: there the leading foot takes a tread at a time (mSideRise, mSideStairs).
            if ((settings.mSideWalk[0] > 0.0f || settings.mSideWalk[2] > 0.0f) && speed > 15.0f && speed <= 260.0f
                && std::abs(acrossSigned) > 0.35f)
            {
                const JPH::Vec3 way = command / speed;
                bool riser = false;
                std::optional<double> before;
                for (int k = -4; k <= 12 && !riser; ++k)
                {
                    const auto g = groundAt(physPelvis + JPH::RVec3(way * (4.0f * static_cast<float>(k))), actorZ);
                    riser = g && before && std::abs(*g - *before) > 6.0 && std::abs(*g - *before) < 34.0;
                    before = g;
                }
                self.mSideWalkStairs = riser ? 0.5f : std::max(0.0f, self.mSideWalkStairs - dt);
            }
            else
                self.mSideWalkStairs = 0.0f;
            const bool sideWalkStairs = self.mSideWalkStairs > 0.0f;
            const bool crossWalk = settings.mSideWalk[0] > 0.0f && !sideWalkStairs;
            const float crossFrom = crossWalk ? settings.mSideWalk[0] : 200.0f;
            const float crossOver = crossWalk ? std::max(settings.mSideWalk[1], 1.0f) : 60.0f;
            crossover = input.mSneaking ? 0.0f
                                        : smoothstep((std::abs(acrossSigned) - 0.35f) / 0.25f) * smoothstep((speed - crossFrom) / crossOver)
                    * (1.0f - smoothstep(sharpCut / 0.3f)) * (1.0f - std::clamp(self.mCutHold / 0.1f, 0.0f, 1.0f));
            sideStride = input.mSneaking || sideWalkStairs ? 0.0f
                                         : smoothstep((std::abs(acrossSigned) - 0.35f) / 0.25f) * smoothstep((speed - 60.0f) / 40.0f)
                    * (1.0f - smoothstep(sharpCut / 0.3f)) * (1.0f - std::clamp(self.mCutHold / 0.1f, 0.0f, 1.0f));
            // Diagonal forward/backward locomotion (20..53 deg) when pelvis is reasonably
            // aligned with heading (allow up to ~42 deg bladed combat or hillside pelvis
            // twist so diagonal strides never drop out or get chopped short mid-swing).
            const bool pelvisAligned = pelvisForward.Dot(forward) >= 0.74f;
            diagShare = (speed > 15.0f && sharpCut < 0.20f && pelvisAligned)
                ? smoothstep((std::abs(acrossSigned) - 0.28f) / 0.30f) * (1.0f - sideShare)
                : 0.0f;
            strideForward = pelvisBoundedForward;
            if (diagShare > 0.01f && speed > 15.0f)
            {
                const float fwdSign = command.Dot(pelvisBoundedForward) >= -0.05f * speed ? 1.0f : -1.0f;
                const JPH::Vec3 hemiTravel = (command / speed) * fwdSign;
                strideForward = (pelvisBoundedForward * (1.0f - 0.48f * diagShare) + hemiTravel * (0.48f * diagShare))
                                    .NormalizedOr(pelvisBoundedForward);
            }
            strafeLead = acrossSigned >= 0.0f ? 0 : 1;
            strafeTrail = 1 - strafeLead;
            strafeSign = acrossSigned >= 0.0f ? 1.0f : -1.0f;
            strafeDir = pelvisBoundedLeft * strafeSign;
            // WALK-02 (mCapture): the surplus motion, filtered at 4 Hz (the
            // pelvis velocity is a one-step difference), and the capture time.
            captureOn = settings.mCapture[0] > 0.0f;
            captureTime = std::sqrt(
                std::clamp(static_cast<float>(physPelvis.GetZ() - actorZ), 40.0f, 100.0f) / (9.81f * sUnitsPerMetre));
            if (captureOn)
                self.mSurplus += (horizontal(pelvisVelocity - command) - self.mSurplus) * (1.0f - std::exp(-dt * 2.0f * sPi * 4.0f));
            legReach = legs[0]->mGeometry
                ? legs[0]->mGeometry->mUpperOffset.Length() + legs[0]->mGeometry->mLowerOffset.Length()
                : 72.0f;

            // Turning: track filtered heading angular velocity (CCW rad/s) for
            // curved-arc landing prediction, and a modest banking offset that
            // does not double-stack outward on top of curved predictions.
            turnOffset = JPH::Vec3::sZero();
            turnIntensity = 0.0f;
            {
                const auto& turn = settings.mTurn;
                JPH::Vec3 sideways = JPH::Vec3::sZero();
                float rawYawRate = 0.0f;
                if (self.mPreviousCommand && speed > 15.0f)
                {
                    const JPH::Vec3 acceleration = (command - *self.mPreviousCommand) / dt;
                    const JPH::Vec3 travel = command / speed;
                    sideways = acceleration - travel * acceleration.Dot(travel);
                    const float prevSpeed = self.mPreviousCommand->Length();
                    if (prevSpeed > 25.0f && speed > 25.0f)
                    {
                        const JPH::Vec3 prevDir = *self.mPreviousCommand / prevSpeed;
                        const float sinD = prevDir.GetX() * travel.GetY() - prevDir.GetY() * travel.GetX();
                        const float cosD = std::clamp(prevDir.Dot(travel), -1.0f, 1.0f);
                        const float dAngle = std::atan2(sinD, cosD);
                        // Ignore instantaneous large mouse/cut snaps (> 20 deg/frame) in the
                        // steady-curve rate estimator so sharp cuts aim straight along the new heading.
                        if (std::abs(dAngle) < 0.35f)
                            rawYawRate = std::clamp(dAngle / dt, -4.5f, 4.5f);
                    }
                }
                self.mPreviousCommand = command;
                const float yawAlpha = 1.0f - std::exp(-dt / 0.055f);
                self.mYawRate += (rawYawRate - self.mYawRate) * yawAlpha;
                if (speed < 25.0f)
                    self.mYawRate = 0.0f;
                turnIntensity = smoothstep((std::abs(self.mYawRate) * speed - 320.0f) / 420.0f);
                self.mTurnAcceleration += (sideways - self.mTurnAcceleration) * (1.0f - std::exp(-dt * 2.0f * sPi * 3.0f));
                const float gravity = 9.81f * sUnitsPerMetre;
                const float hipHeight = std::clamp(static_cast<float>(physPelvis.GetZ() - actorZ), 40.0f, 100.0f);
                turnOffset = -self.mTurnAcceleration * (turn[0] * hipHeight / gravity);
                if (turnOffset.Length() > turn[1])
                    turnOffset = turnOffset.Normalized() * turn[1];
                // On sharp running cuts (> 38 deg), pelvis momentum already carries
                // excess drift outward; attenuate the extra outward offset so landings
                // stay under the hips. Above 280 u/s, curved-arc prediction handles
                // turning geometry directly, so fade extra outward throw down cleanly.
                const float fastTurnFade = 1.0f - 0.80f * turnIntensity;
                turnOffset *= (1.0f - 0.85f * sharpCut) * (1.0f - 0.70f * sideShare) * fastTurnFade;
                // Steady-curve banking line (Kimodo 32-clip curve rule, capped for
                // OpenMW's upright kinematic root): shift both feet's landing line
                // outward under the inward-banked trunk so the inner foot runs on
                // the banked track without hyperextending the outer leg.
                curveBankOffset = JPH::Vec3::sZero();
                if (turnIntensity > 0.05f && sharpCut <= 0.15f && sideShare < 0.25f
                    && self.mTurnAcceleration.LengthSq() > 1.0f)
                {
                    const float latMag = self.mTurnAcceleration.Length();
                    const float rawBank = 0.32f * (latMag / gravity) * hipHeight;
                    const float bankMag = std::min(rawBank, 0.21f * legReach) * turnIntensity
                        * (1.0f - sharpCut) * (1.0f - sideShare);
                    curveBankOffset = -self.mTurnAcceleration.Normalized() * bankMag;
                }
            }

            // Standing: learn the foot height, the stance width and the foot's
            // orientation relative to the pelvis. Always read neutral foot
            // orientation from the unpolluted animation clip (not the physics-
            // blended drive pose) and only update when cleanly upright on flat
            // ground so a fall/getup/landing/sneak tiptoe angle can never poison
            // self.mFootRotation into a permanent running-on-toes feedback loop.
            if (speed < 10.0f && !self.mFeet[0].mSwinging && !self.mFeet[1].mSwinging)
            {
                const bool hasClip = input.mClipPose && input.mClipPose->mBodyTransforms.size() == drive.size();
                const auto& refPose = hasClip ? input.mClipPose->mBodyTransforms : drive;
                const bool cleanIdle = !input.mSneaking && input.mExtraCrouch < 3.0f && self.mDoubleSupport >= 0.20f;
                float width = 0.0f;
                for (std::size_t side = 0; side < 2; ++side)
                {
                    const auto groundNorm
                        = input.mGroundNormal ? input.mGroundNormal(physFeet[side], actorZ) : std::nullopt;
                    const bool flatGround = !groundNorm || groundNorm->GetZ() > 0.96f;
                    if (cleanIdle && flatGround)
                    {
                        if (const auto ground = groundAt(physFeet[side], actorZ))
                        {
                            const float height = static_cast<float>(physFeet[side].GetZ() - *ground);
                            if (height >= 3.5f && height <= 8.5f)
                                self.mRestHeight = self.mRestHeight ? *self.mRestHeight + (height - *self.mRestHeight) * 0.05f : height;
                        }
                    }
                    width += std::abs(JPH::Vec3(physFeet[side] - physPelvis).Dot(left)) * 0.5f;
                    if (!self.mFootRotation[side] || (cleanIdle && flatGround))
                    {
                        const JPH::Quat learned
                            = (footBase(refPose[pelvis].mRotation).Conjugated() * refPose[legs[side]->mFoot].mRotation)
                                  .Normalized();
                        self.mFootRotation[side]
                            = self.mFootRotation[side] ? self.mFootRotation[side]->SLERP(learned, 0.15f).Normalized() : learned;
                    }
                }
                width = std::clamp(width, 6.0f, 14.0f);
                self.mHalfWidth = self.mHalfWidth ? *self.mHalfWidth + (width - *self.mHalfWidth) * 0.05f : width;
            }
            restHeight = std::clamp(self.mRestHeight.value_or(6.5f), 3.5f, 8.5f);
            halfWidth = self.mHalfWidth.value_or(10.0f) * gait[2];

            // mTurnStep: a direction change opens the window.
            turnStep = false;
            if (settings.mTurnStep[0] > 0.0f)
            {
                const JPH::Vec3 lagged = self.mLaggedCommand.value_or(command);
                const float laggedSpeed = lagged.Length();
                const bool fromRest = laggedSpeed < 15.0f;
                const bool turned = !fromRest && lagged.Dot(command) < 0.866f * laggedSpeed * speed;
                const bool changed = speed > 30.0f && speed < 480.0f && (fromRest || turned);
                if (changed && self.mTurnStepLeft <= 0.0f && trace)
                {
                    std::ostringstream line;
                    line << std::fixed << std::setprecision(1) << "RAGDOLL_FOOTFALL_TURN_STEP change from_rest=" << fromRest
                         << " speed=" << speed << " was=" << laggedSpeed;
                    trace(line.str());
                }
                self.mTurnStepLeft = changed ? std::max(0.0f, settings.mTurnStep[1]) : std::max(0.0f, self.mTurnStepLeft - dt);
                self.mLaggedCommand = lagged + (command - lagged) * (1.0f - std::exp(-dt / 0.1f));
                turnStep = self.mTurnStepLeft > 0.0f && speed < 480.0f;
            }

            procedural = loadPolicy && settings.mLoadProceduralStride.has_value();
            strideScale = procedural ? *settings.mLoadProceduralStride : 1.0f;
            // Scale stride cap cleanly at boosted Speed (> 370 u/s) while keeping a
            // readable athletic cadence floor (~4.3-4.8 steps/s) instead of frantic
            // 7 steps/s micro-pumps; normal <= 370 u/s running is untouched.
            const float highSpeedExtra = std::clamp((speed - 370.0f) * 0.08f, 0.0f, 32.0f);
            stepLength = std::clamp(12.0f + gait[0] * speed * strideScale, 20.0f, std::max(20.0f, gait[3] + highSpeedExtra));
            const float minPeriod = speed > 370.0f
                ? std::clamp(0.26f * std::sqrt(370.0f / speed), 0.205f, 0.26f)
                : 0.26f;
            period = speed > 15.0f ? std::clamp(stepLength / speed, minPeriod, 0.6f) : 0.45f;
            liftHeight = std::clamp(5.0f + 0.05f * speed, 5.0f, 16.0f) * gait[1];
            if (std::isfinite(input.mMinimumSwingLift) && input.mMinimumSwingLift > 0.0f && input.mMinimumSwingLift <= 20.0f)
                liftHeight = std::max(liftHeight, input.mMinimumSwingLift);
            running = std::clamp((speed - 140.0f) / 90.0f, 0.0f, 1.0f);
            // The cadence reshaping is scaled by _HIGH_SPEED (off by default: the
            // run rows carry the cadence, FootfallSettings::mHighSpeedShaping) or
            // faded in over OPENMW_RAGDOLL_K2_FAST_RUN (default 620..760 u/s) so
            // 360-600 u/s runs stay untouched while very fast runs keep centred legs.
            const bool hasFastBand
                = settings.mFastRunShaping[0] > 0.0f && settings.mFastRunShaping[1] > settings.mFastRunShaping[0];
            // K2_FAST_SPRINT takes over once the body really moves at that speed.
            // From a walk straight to 980 u/s it fell in 3 of 6 starts: the legs
            // swung together and landed together (12-17). Until then, and while it
            // fades in, the fast run below carries the first strides.
            const float bodySpeed = horizontal(pelvisVelocity).Length();
            // Above mFastRunSprintTop the fast run below carries on alone: at 1,109 u/s
            // round bends the sprinter's legs whipped up behind the body and it fell in
            // up to 3 of 4 runs. Once sprinting, 40 u/s of slack keeps a speed near
            // the limit from going to and fro between the two.
            // Nor where the ground rises or falls steeply (over ~17 degrees, ledges): down
            // Balmora's hill at 860 u/s it fell in 3 of 5 runs, the fast run in 1 of 6.
            const float groundRate = self.mSprintGroundZ && dt > 0.0f
                ? static_cast<float>(actorZ - *self.mSprintGroundZ) / dt : 0.0f;
            self.mSprintGroundZ = actorZ;
            self.mSprintGroundRate += (groundRate - self.mSprintGroundRate) * (1.0f - std::exp(-dt / 0.06f));
            if (std::abs(self.mSprintGroundRate) > 0.3f * std::max(speed, 1.0f))
                self.mSprintLevelTime = 0.0f;
            else
                self.mSprintLevelTime += dt;
            const bool levelGround = self.mSprintLevelTime >= 0.33f;
            const float sprintTop = settings.mFastRunSprintTop + (self.mSprintReady > 0.0f ? 40.0f : 0.0f);
            if (settings.mFastRunSprint && hasFastBand && speed > settings.mFastRunShaping[0] && speed <= sprintTop
                && levelGround)
            {
                // It takes over at a good moment, a foot landed in front and the other
                // one well behind it, and quickly: half of each gait brought both
                // feet under the hips at once, and that fell too.
                bool apart = false;
                for (std::size_t side = 0; side < 2; ++side)
                {
                    const float ahead = horizontal(JPH::Vec3(physFeet[side] - physPelvis)).Dot(command) / speed;
                    const float other = horizontal(JPH::Vec3(physFeet[1 - side] - physPelvis)).Dot(command) / speed;
                    apart = apart || (!self.mFeet[side].mSwinging && ahead > 5.0f && ahead - other > 30.0f);
                }
                self.mSprintWait = bodySpeed > 0.9f * speed ? self.mSprintWait + dt : 0.0f;
                if (self.mSprintReady > 0.0f || (self.mSprintWait > 0.0f && apart) || self.mSprintWait > 0.6f)
                    self.mSprintReady = std::min(1.0f, self.mSprintReady + dt / 0.12f);
            }
            else
            {
                self.mSprintReady = std::max(0.0f, self.mSprintReady - dt / 0.12f);
                self.mSprintWait = 0.0f;
            }
            // Sideways the sprinter's gait fades out (fastSprintGait), so the earlier run keeps that share.
            const float sprintShare = settings.mFastRunSprint
                ? smoothstep(self.mSprintReady) * (1.0f - smoothstep((sideShare - 0.15f) / 0.30f))
                : 0.0f;
            const float fastBand = hasFastBand
                ? (1.0f - sprintShare) * smoothstep((speed - settings.mFastRunShaping[0])
                      / (settings.mFastRunShaping[1] - settings.mFastRunShaping[0]))
                : 0.0f;
            highSpeed = std::max(settings.mHighSpeedShaping * smoothstep((speed - 360.0f) / 220.0f), fastBand);
            // The hip-relative swing target comes in smoothly from
            // sHipRelativeRunSpeed, where a world-space landing spot can no
            // longer be reached in the swing. With _HIGH_SPEED, from 360 u/s;
            // with K2_FAST_RUN (and K2_FAST_SPRINT=0), faded in across its band;
            // with K2_FAST_SPRINT=1, grounded sprint owns 620..1350 u/s so pin
            // glide stays off until 1350 u/s.
            const float ownGlide = smoothstep((speed - sHipRelativeRunSpeed) / 130.0f);
            const float superGlide = (settings.mFastRunSprint && hasFastBand)
                ? ownGlide + (smoothstep((speed - 1350.0f) / 250.0f) - ownGlide) * sprintShare
                : ownGlide;
            hsRelBlend = std::max({ settings.mHighSpeedShaping * smoothstep((speed - 360.0f) / 100.0f), fastBand,
                superGlide });
            duty = 0.62f - 0.24f * running;

            travelDir = speed > 1.0f ? command / speed : forward;
            moving = speed > 15.0f;
            stairOn = settings.mStair[0] > 0.0f;
            probeFix = stairOn && settings.mStair[5] > 0.0f;
            slopeOn = settings.mSlope[0] > 0.0f && static_cast<bool>(input.mGroundNormal);
            return true;
        }

        void selectGaitParameters()
        {
            const FootfallGaitTable* gaitTable = procedural ? nullptr : input.mGaitTable;
            if (gaitTable && speed > 15.0f)
            {
                const bool armed = input.mArmed;
                // Sneaking walks the stealth reference (alpha 0.6 item 6, crouch) whenever available.
                const bool sneakStyle = input.mSneaking && gaitTable->has("walk_stealth");
                const std::string style = sneakStyle ? "walk_stealth"
                    : armed && gaitTable->has("walk_boxing")       ? "walk_boxing"
                                                                   : "walk";
                const float travelAngle = std::atan2(command.Dot(left), command.Dot(forward)) * 180.0f / sPi;
                forwardness = std::abs(std::cos(travelAngle * sPi / 180.0f));
                const auto& geometry = legs[0]->mGeometry;
                const float reach = geometry ? geometry->mUpperOffset.Length() + geometry->mLowerOffset.Length() : 72.0f;
                const float legMetres = reach / sUnitsPerMetre;
                const float speedMetres = speed / sUnitsPerMetre;
                const auto sampleAt = [&](float angle, float& runShare) -> std::optional<FootfallGaitSample> {
                    auto walk = gaitTable->sample(style, angle, speedMetres, legMetres, sUnitsPerMetre);
                    runShare = 0.0f;
                    if (!walk)
                        return walk;
                    const float walkMaximum = walk->mMaximumFroude;
                    if (walk->mFroude > walkMaximum)
                        walk->mSwingTime *= std::sqrt(walkMaximum / walk->mFroude);
                    if (!sneakStyle && gaitTable->has("run"))
                    {
                        if (const auto runSample = gaitTable->sample("run", angle, speedMetres, legMetres, sUnitsPerMetre))
                        {
                            auto run = *runSample;
                            // Past the direction's fastest run row the table's cadence stays
                            // that row's, and the planted foot would have to cover more ground
                            // than the leg reaches: every lift was then forced early by the
                            // behind-the-hip release (uneven left/right rhythm at Speed 75-100
                            // on the one-row table). Quicken the cycle in proportion to speed
                            // from there, so the stance distance stays the fastest row's, down
                            // to half its time. Forward the rows run to ~417 u/s; a direction
                            // with one row starts at it, or at ~4.1 m/s (~290 u/s) if slower.
                            constexpr float runQuickenStart = 4.08f;
                            const float fastestRow
                                = run.mFroude > 1e-4f ? speedMetres * run.mMaximumFroude / run.mFroude : speedMetres;
                            const float quickenStart = std::max(runQuickenStart, fastestRow);
                            if (speedMetres > quickenStart)
                            {
                                // mBound: the same stance time, with the cycle kept longer.
                                const float quicken = std::clamp(quickenStart / speedMetres, 0.5f, 1.0f);
                                const float ahead = std::clamp((std::cos(angle * sPi / 180.0f) - 0.5f) / 0.3f, 0.0f, 1.0f);
                                // From a start the first strides stay quick: the bound opens over
                                // the third to the eighth step (from standing straight into bounds
                                // one leg trailed the hips for two seconds, stride sim, 600 u/s).
                                const float opened = std::clamp(static_cast<float>(self.mStepsSinceStart - 2) / 6.0f, 0.0f, 1.0f);
                                // Cornering / sharp cuts shorten aerial bounds so feet plant more
                                // frequently and stay under the turning pelvis instead of floating
                                // 0.44 s across a 60-degree turn.
                                const float cornerAtten = 1.0f - 0.80f * std::max(turnIntensity, sharpCut);
                                const float bound = settings.mBound * ahead * opened * cornerAtten;
                                if (bound <= 0.0f)
                                    run.mSwingTime *= quicken;
                                else
                                {
                                    // The stance share stops falling at 0.12 (Kimodo's bounding
                                    // runs keep 0.18-0.23 at human speeds; under it the foot is planted
                                    // for three physics steps); from there the cycle shortens again.
                                    // At 0.15 the steps quickened from 690 u/s (2026-12-15).
                                    constexpr float boundDutyFloor = 0.12f;
                                    const float rowCycle = run.mSwingTime / std::max(0.2f, 1.0f - run.mDuty);
                                    const float dutyScale = std::max(
                                        std::pow(quicken, bound), std::min(1.0f, boundDutyFloor / std::max(run.mDuty, 1e-3f)));
                                    run.mDuty *= dutyScale;
                                    run.mSwingTime = rowCycle * quicken / dutyScale * (1.0f - run.mDuty);
                                }
                            }
                            // walk_boxing carries high-Froude rows (up to ~1.8 Fr), which
                            // previously kept walkMaximum above sprint speed and overwrote
                            // runShare back to 0 — trapping armed runners in a 50% duty
                            // walk shuffle. Transition armed runners into "run" at the same
                            // Froude band as normal walking (~0.77..1.02 Fr).
                            const float transitionStart = armed ? std::min(walkMaximum, 0.62f) : walkMaximum;
                            const float ramp = std::clamp((walk->mFroude - transitionStart - 0.15f) / 0.25f, 0.0f, 1.0f);
                            runShare = ramp * ramp * (3.0f - 2.0f * ramp);
                            if (runShare > 0.0f)
                                return FootfallGaitSample::mix(*walk, run, runShare);
                        }
                    }
                    else if (armed && !sneakStyle)
                    {
                        const float ramp = std::clamp((walk->mFroude - 0.6f) / 0.3f, 0.0f, 1.0f);
                        runShare = ramp * ramp * (3.0f - 2.0f * ramp);
                    }
                    return walk;
                };
                reference = sampleAt(travelAngle, runWeight);
                float mirrorRun = 0.0f;
                referenceMirror = sampleAt(-travelAngle, mirrorRun);
                if (reference)
                {
                    // Apply lateral swing-time shortening only past ~50 deg off forward/backward
                    // so 45-deg diagonal walks keep natural single-beat forward cadence.
                    const float sideways = std::clamp((std::sqrt(std::max(0.0f, 1.0f - forwardness * forwardness)) - 0.76f) / 0.24f, 0.0f, 1.0f);
                    reference->mSwingTime *= 1.0f - (1.0f - settings.mLateralTime) * sideways * (1.0f - crossover);
                    // Backward: shorter, quicker steps - a leg reaches less far
                    // behind the body than in front of it.
                    const float backward = std::max(0.0f, -std::cos(travelAngle * sPi / 180.0f));
                    reference->mSwingTime *= 1.0f - (1.0f - settings.mBackTime) * backward;
                }
                if (reference)
                    referenceWeight = 1.0f;
            }
            if (reference && referenceWeight > 0.0f)
            {
                const float cycle = reference->mSwingTime / std::max(0.2f, 1.0f - reference->mDuty);
                const float referenceDuty = std::max(
                    reference->mDuty, referenceScales[0] * (0.72f + 0.28f * forwardness) * (1.0f - runWeight));
                referenceSwing = (1.0f - referenceDuty) * cycle;
                const auto mix = [&](float procedural, float table) { return procedural + (table - procedural) * referenceWeight; };
                period = mix(period, 0.5f * cycle);
                duty = mix(duty, referenceDuty);
                stepLength = std::max(20.0f, speed * period);
            }
            fastSprint = settings.mFastRunSprint
                ? fastSprintGait(speed, period, duty, settings.mFastRunShaping, sideShare, legReach,
                      smoothstep(self.mSprintReady))
                : FastSprintGait{};
            if (fastSprint.mBlend > 0.0f)
            {
                // On rigs whose ankle sits below the 3.5 u idle floor (e.g. scenario_humanoid
                // at 2.5 u), let grounded fast sprint aim at the skeleton's actual foot height
                // instead of hovering 4 u above the floor at touchdown and during stance.
                if (input.mClipPose && legs[0]->mFoot < input.mClipPose->mBodyTransforms.size())
                {
                    const float clipFootZ
                        = static_cast<float>(frame.worldPosition(input.mClipPose->mBodyTransforms[legs[0]->mFoot].mTranslation).GetZ() - actorZ);
                    if (std::isfinite(clipFootZ) && clipFootZ >= 2.0f && clipFootZ < restHeight)
                        restHeight += (clipFootZ - restHeight) * fastSprint.mBlend;
                }
                period = fastSprint.mPeriod;
                duty = fastSprint.mDuty;
                if (referenceSwing > 0.0f)
                    referenceSwing = (1.0f - duty) * 2.0f * period;
                stepLength = std::max(20.0f, speed * period);
                hsRelBlend = std::max(hsRelBlend, fastSprint.mGlideBlend);
            }
            // Above normal human sprint speed (> 360 u/s, e.g. Speed 200 = 532 u/s,
            // Fortify Speed, Boots of Blinding Speed), drive long powerful bounding
            // strides at a readable Olympic-sprint cadence (~4.0-4.7 steps/s) with
            // solid push-off duty (~0.34) and high knee-drive lift so Jolt's leg
            // motors track full front-to-back extension instead of buzzing in mid-air.
            if (highSpeed > 0.0f && sideShare < 0.45f)
            {
                const float hsBlend = highSpeed * (1.0f - sideShare / 0.45f);
                const float extremeShare = smoothstep((speed - 650.0f) / 850.0f);
                const float targetPeriod = 0.242f - 0.082f * extremeShare; // ~0.242 s at Speed 200, 0.160 s at 1500+ u/s
                const float targetDuty = 0.385f - 0.135f * extremeShare;   // ~0.38 at Speed 200 (~27% flight), 0.25 at 1500+ u/s
                period += (std::min(period, targetPeriod) - period) * hsBlend;
                period = std::max(0.160f, period);
                duty += (targetDuty - duty) * hsBlend;
                duty = std::clamp(duty, 0.24f, 0.70f);
                if (referenceSwing > 0.0f)
                {
                    const float hsSwing = (1.0f - duty) * 2.0f * period;
                    referenceSwing += (hsSwing - referenceSwing) * hsBlend;
                }
                stepLength = std::max(stepLength, std::min(135.0f, speed * period * 0.90f));
                liftHeight = std::max(liftHeight, (16.0f + 11.0f * hsBlend) * gait[1]);
            }
            // Above sHipRelativeRunSpeed (Band 3: hip-relative superhuman glide),
            // stance is no longer limited by zero-slip ground reach, so smoothly
            // restore an athletic push-off duty (~0.26, ~7 ticks) from the 0.12
            // bound floor so feet visibly sweep full front-to-back arcs behind the hip.
            if (hsRelBlend > 0.0f && highSpeed <= 0.0f && sideShare < 0.45f)
            {
                const float band3 = hsRelBlend * (1.0f - sideShare / 0.45f);
                const float cycleNow = 2.0f * period;
                const float targetDuty = std::max(duty, 0.26f);
                duty += (targetDuty - duty) * band3;
                if (referenceSwing > 0.0f)
                    referenceSwing += ((1.0f - duty) * cycleNow - referenceSwing) * band3;
                liftHeight = std::max(liftHeight, 24.0f * gait[1]);
            }
            if (sideShare > 0.0f && speed > 15.0f)
            {
                // Sideways step-and-gather cannot pass one leg through the other, so
                // cadence must stay brisk and compact rather than using forward-stride
                // timing (which forced 200+ u leg spreads at high speed).
                const float sidePeriod = std::clamp((10.5f + 0.095f * speed) / std::max(speed, 40.0f), 0.145f, 0.23f);
                const float sideDuty = 0.52f - 0.10f * running;
                period += (sidePeriod - period) * (0.88f * sideShare) * (1.0f - crossover);
                duty += (sideDuty - duty) * (0.85f * sideShare) * (1.0f - crossover);
                stepLength = std::max(16.0f, speed * period);
                if (referenceSwing > 0.0f)
                {
                    const float sideSwing = std::clamp((1.0f - duty) * 2.0f * period, 0.15f, 0.24f);
                    referenceSwing += (sideSwing - referenceSwing) * (0.90f * sideShare) * (1.0f - crossover);
                }
                liftHeight = std::max(liftHeight, std::min(15.5f, 8.2f + 0.032f * speed) * sideShare);
            }
            // Straight sideways a leg reaches less far than ahead: a walk's cycle covers at most
            // mSideWalk[2] units, a fifth more diagonally (the table's covered 120 and more, and the hips sank to the feet
            // left behind). It lengthens with speed, so a run keeps its own strides.
            if (sideStride > 0.0f && settings.mSideWalk[2] > 0.0f)
            {
                const float travel = settings.mSideWalk[2] * (1.2f - 0.2f * std::min(sideShare, 1.0f))
                    + 0.9f * std::max(0.0f, speed - 138.0f);
                const float most = travel / (2.0f * std::max(speed, 40.0f));
                if (period > most)
                {
                    const float shorter = 1.0f - (1.0f - most / period) * sideStride;
                    period *= shorter;
                    referenceSwing *= shorter;
                    stepLength = std::max(16.0f, speed * period);
                }
            }
            // Stealth crouch walking: compact, controlled steps with clean ground
            // clearance (6..10.5 u lift) so feet visibly step instead of scuffing.
            if (input.mSneaking && speed > 15.0f)
            {
                period = std::clamp(period * 0.80f, 0.22f, 0.34f);
                duty = std::max(duty, 0.56f);
                stepLength = std::clamp(speed * period, 14.0f, 28.0f);
                liftHeight = std::clamp(liftHeight, 6.0f, 10.5f);
                if (referenceSwing > 0.0f)
                    referenceSwing = std::clamp((1.0f - duty) * 2.0f * period, 0.17f, 0.28f);
            }

            moveWidth = settings.mMoveWidth;
            const float effectiveMoveWidth
                = (input.mArmed && !input.mSneaking) ? std::max(moveWidth, 9.5f) : moveWidth;
            const float runNarrow = (input.mArmed && !input.mSneaking) ? 0.22f : 0.30f;
            footWidth = speed >= 15.0f ? std::min(halfWidth, effectiveMoveWidth * (1.0f - runNarrow * runWeight)) : halfWidth;
            float rawUphillRun = 0.0f;
            if (slopeOn && speed > 65.0f)
            {
                const JPH::Vec3 moveDir = command / speed;
                const JPH::Vec3 n0 = self.mReady ? self.mFeet[0].mPinNormal : normalAt(physFeet[0]);
                const JPH::Vec3 n1 = self.mReady ? self.mFeet[1].mPinNormal : normalAt(physFeet[1]);
                const JPH::Vec3 nHere = normalAt(JPH::RVec3(physPelvis.GetX(), physPelvis.GetY(), actorZ + restHeight));
                const float sin0 = std::clamp(-n0.Dot(moveDir), 0.0f, 0.85f);
                const float sin1 = std::clamp(-n1.Dot(moveDir), 0.0f, 0.85f);
                const float sinHere = std::clamp(-nHere.Dot(moveDir), 0.0f, 0.85f);
                const float uphillSin = std::max(sinHere, 0.5f * (sin0 + sin1));
                rawUphillRun = smoothstep((uphillSin - 0.14f) / 0.30f) * std::clamp((speed - 65.0f) / 135.0f, 0.0f, 1.0f);
            }
            // Smooth uphill-run entry and exit (~0.12 s) so stepping off the top
            // of stairs/ramps onto a flat deck never snaps period & lead in one frame.
            const float uphillAlpha = 1.0f - std::exp(-dt / 0.12f);
            self.mUphillRun += (rawUphillRun - self.mUphillRun) * uphillAlpha;
            uphillRun = self.mUphillRun;
            if (uphillRun > 0.0f && sideShare < 0.45f)
            {
                const float uBlend = uphillRun * (1.0f - sideShare / 0.45f);
                period *= 1.0f - 0.22f * uBlend;
                if (referenceSwing > 0.0f)
                    referenceSwing *= 1.0f - 0.22f * uBlend;
                stepLength = std::max(18.0f, speed * period);
            }
        }

        void advanceSwings()
        {
            if (!self.mReady)
            {
                for (std::size_t side = 0; side < 2; ++side)
                {
                    Foot& foot = self.mFeet[side];
                    foot = {};
                    const auto ground = groundAt(physFeet[side], actorZ);
                    foot.mPin = physFeet[side];
                    foot.mPin.SetZ((ground ? *ground : actorZ) + restHeight);
                    foot.mPinNormal = normalAt(foot.mPin);
                    foot.mPin.SetZ((ground ? *ground : actorZ) + restOn(foot.mPinNormal));
                }
                self.mReady = true;
                self.mDoubleSupport = 0.0f;
            }

            // Advance a swing; land it.
            anySwing = false;
            for (std::size_t side = 0; side < 2; ++side)
            {
                Foot& foot = self.mFeet[side];
                if (!foot.mSwinging)
                    continue;
                // mTurnStep: a walking swing still in its first half takes the arc.
                if (turnStep && self.mWalking && moving && foot.mLiftFloorGoal <= 0.0f && foot.mPhase < 0.5f && !foot.mTargetHeld)
                {
                    foot.mLiftFloorGoal = settings.mTurnStep[0];
                    if (trace)
                    {
                        std::ostringstream line;
                        line << std::fixed << std::setprecision(2) << "RAGDOLL_FOOTFALL_TURN_STEP flight side=" << side
                             << " phase=" << foot.mPhase << " time=" << foot.mDuration;
                        trace(line.str());
                    }
                }
                if (foot.mLiftFloor < foot.mLiftFloorGoal)
                    foot.mLiftFloor = std::min(foot.mLiftFloorGoal, foot.mLiftFloor + foot.mLiftFloorGoal * dt / 0.08f);
                foot.mPhase += dt / foot.mDuration;
                const float finish = planarFinishOf(foot);
                const float turnRetargetBoost
                    = (!foot.mStair && speed > 260.0f && sharpCut <= 0.15f) ? 0.17f * turnIntensity : 0.0f;
                const float baseRetargetUntil = (hsRelBlend >= 0.5f || fastSprint.mBlend >= 0.5f)
                    ? 10.0f
                    : std::min(0.92f, 0.75f + 0.19f * highSpeed + turnRetargetBoost);
                const float retargetUntil
                    = finish < 1.0f ? std::min(baseRetargetUntil, std::clamp(finish, 0.4f, 1.0f) - 0.15f) : baseRetargetUntil;
                const bool hsBlendOn
                    = hsRelBlend > 0.0f && moving && !input.mStopping && !self.mSettleCenter && !foot.mStepDown;
                const bool sprintBlendOn = !hsBlendOn && fastSprint.mBlend > 0.0f && moving && !input.mStopping
                    && !self.mSettleCenter && !foot.mStepDown;
                if (foot.mPhase < retargetUntil && !foot.mTargetHeld)
                {
                    const float remaining = std::max(0.0f, 1.0f - foot.mPhase) * foot.mDuration;
                    const JPH::RVec3 aimedWorld = moving ? landingTarget(side, remaining) : landingTarget(side, 0.0f);
                    JPH::RVec3 aimed = aimedWorld;
                    if (hsBlendOn)
                    {
                        const JPH::RVec3 hsTarget = highSpeedTouchWorld(side);
                        aimed = aimedWorld + (hsTarget - aimedWorld) * hsRelBlend;
                    }
                    else if (sprintBlendOn)
                    {
                        const JPH::RVec3 sprintTarget = fastSprintTouchWorld(side);
                        aimed = aimedWorld + (sprintTarget - aimedWorld) * fastSprint.mBlend;
                    }
                    const bool otherTread = std::abs(aimed.GetZ() - foot.mLockedZ) > 4.0;
                    // K2_STRIDE_SIDE_RISE's lock: a sideways swing keeps its tread.
                    // (Sideways by the swing's own way, pin to landing: the
                    // command can drop to nothing mid-swing.)
                    const JPH::Vec3 swingWay = horizontal(JPH::Vec3(foot.mTarget - foot.mPin));
                    const bool sideLock = settings.mSideRise[0] > 0.0f && settings.mSideRise[2] > 0.0f
                        && swingWay.Length() > 4.0f
                        && std::abs(swingWay.Dot(left)) >= settings.mSideRise[1] * swingWay.Length()
                        && foot.mPhase >= settings.mSideRise[2] && std::abs(aimed.GetZ() - foot.mTarget.GetZ()) > 4.0;
                    const bool forwardRunStair = running > 0.3f && (speed <= 1.0f || forward.Dot(command / speed) > 0.5f);
                    const bool uphillRunAdvance = forwardRunStair && !foot.mStepDown && aimed.GetZ() > foot.mLockedZ + 4.0;
                    const bool downhillRunAdvance = forwardRunStair && foot.mStepDown && aimed.GetZ() < foot.mLockedZ - 4.0
                        && foot.mLockedZ - aimed.GetZ() <= 40.0;
                    const float stairLockPhase = uphillRunAdvance ? std::max(settings.mStair[0], 0.58f)
                        : downhillRunAdvance                      ? std::max(settings.mStair[0], 0.52f)
                                                                  : settings.mStair[0];
                    if (sideLock)
                    {
                        if (trace)
                        {
                            std::ostringstream line;
                            line << std::fixed << std::setprecision(2) << "RAGDOLL_FOOTFALL_SIDE_LOCK side=" << side
                                 << " from_z=" << foot.mTarget.GetZ() << " to_z=" << aimed.GetZ() << " phase=" << foot.mPhase;
                            trace(line.str());
                        }
                    }
                    else if (foot.mStair && otherTread && foot.mPhase >= stairLockPhase)
                    {
                        // Locked: the landing keeps its tread (a re-aim on it is fine).
                        if (trace)
                        {
                            std::ostringstream line;
                            line << std::fixed << std::setprecision(2) << "RAGDOLL_FOOTFALL_STAIR lock_reject side=" << side
                                 << " from_z=" << foot.mLockedZ << " to_z=" << aimed.GetZ() << " phase=" << foot.mPhase;
                            trace(line.str());
                        }
                    }
                    else
                    {
                        foot.mWorldTarget = aimedWorld;
                        foot.mTarget = aimed;
                        if (uphillRunAdvance || downhillRunAdvance)
                            foot.mLockedZ = aimed.GetZ();
                        // Stride's turn: held back across the other foot, land soon.
                        const JPH::Vec3 swingDir = horizontal(JPH::Vec3(foot.mTarget - foot.mPin));
                        const bool turned = speed > 1e-3f && swingDir.Length() > 1.0f
                            && swingDir.Normalized().Dot(command / speed) < 0.7f;
                        // On sharp running cuts, release the straight-ahead reference
                        // path curve so the swinging leg arcs directly to its new plant
                        // target instead of skating parallel beside the stance leg.
                        if (foot.mPathCurve && moving && (sharpCut > 0.20f || turnIntensity > 0.30f || (turned && speed > 140.0f)))
                            foot.mPathCurve.reset();
                        // Only cut swing duration on actual heading/pelvis turns, never on steady
                        // aligned diagonal walking/running where the no-cross guard holds the inside
                        // foot on its own hip track (which previously chopped diagonal swings short
                        // and left NPCs/players leaning sideways).
                        const bool unalignedSpin = pelvisForward.Dot(forward) < 0.70f;
                        const bool steadyDiagonal = diagShare > 0.15f && !turnStep && sharpCut < 0.18f && !unalignedSpin;
                        if (settings.mTurnCut[0] > 0.0f && moving && !steadyDiagonal
                            && (turnStep || sharpCut > 0.15f || unalignedSpin) && turned
                            && self.mGuardHeld[side] > settings.mTurnCut[0] && remaining > settings.mTurnCut[1])
                        {
                            const float elapsed = foot.mPhase * foot.mDuration;
                            float cut = elapsed + std::max(0.02f, settings.mTurnCut[1]);
                            // mTurnStep: the swing keeps the time to make its lift.
                            const bool kept = turnStep && cut < std::min(foot.mDuration, settings.mTurnStep[2]);
                            if (kept)
                                cut = std::min(foot.mDuration, settings.mTurnStep[2]);
                            const bool shorter = cut < foot.mDuration - 1e-4f;
                            if (shorter)
                            {
                                foot.mDuration = cut;
                                foot.mPhase = elapsed / foot.mDuration;
                            }
                            if (trace && shorter)
                            {
                                std::ostringstream line;
                                line << std::fixed << std::setprecision(2) << "RAGDOLL_FOOTFALL_TURN_CUT side=" << side
                                     << " held=" << self.mGuardHeld[side] << " phase=" << foot.mPhase << " kept=" << kept
                                     << " time=" << foot.mDuration;
                                trace(line.str());
                            }
                        }
                        if (slopeOn && horizontal(JPH::Vec3(aimed - foot.mTargetNormalAt)).Length() > 4.0f)
                        {
                            foot.mTargetNormal = normalAt(aimed);
                            foot.mTargetNormalAt = aimed;
                        }
                        if (stairOn && otherTread && foot.mScans < 3)
                        {
                            const bool hadPath = foot.mPathCurve.has_value();
                            scanStair(side);
                            if (foot.mStepDown && hadPath)
                                foot.mPathCurve.reset();
                        }
                        else
                            foot.mLockedZ = aimed.GetZ();
                    }
                }
                else if (hsBlendOn && !foot.mTargetHeld)
                {
                    // Keep the hip-relative share of foot.mTarget tracking the pelvis
                    // past retargetUntil while foot.mWorldTarget stays frozen.
                    const JPH::RVec3 hsTarget = highSpeedTouchWorld(side);
                    foot.mTarget = foot.mWorldTarget + (hsTarget - foot.mWorldTarget) * hsRelBlend;
                    if (slopeOn && horizontal(JPH::Vec3(foot.mTarget - foot.mTargetNormalAt)).Length() > 4.0f)
                    {
                        foot.mTargetNormal = normalAt(foot.mTarget);
                        foot.mTargetNormalAt = foot.mTarget;
                    }
                }
                else if (sprintBlendOn && !foot.mTargetHeld)
                {
                    const JPH::RVec3 sprintTarget = fastSprintTouchWorld(side);
                    foot.mTarget = foot.mWorldTarget + (sprintTarget - foot.mWorldTarget) * fastSprint.mBlend;
                    if (slopeOn && horizontal(JPH::Vec3(foot.mTarget - foot.mTargetNormalAt)).Length() > 4.0f)
                    {
                        foot.mTargetNormal = normalAt(foot.mTarget);
                        foot.mTargetNormalAt = foot.mTarget;
                    }
                }
                const bool airborne = physFeet[side].GetZ() - foot.mTarget.GetZ() > 4.0f;
                const bool otherPlanted = !self.mFeet[1 - side].mSwinging;
                // _CONTACT_LAND (item 6): a foot that touches down once it stops
                // closing on its target lands then; one without contact may run
                // on past the phase end, up to `extra` seconds.
                const float gap = horizontal(JPH::Vec3(foot.mTarget - physFeet[side])).Length();
                // Balance V3 stage 3 passes its own (the pending command, read
                // before it is consumed below); unset, the tuning's.
                const std::array<float, 3>& contactLandSettings
                    = self.mCommand.mContactLand ? *self.mCommand.mContactLand : settings.mContactLand;
                const bool contactLand = contactLandSettings[0] > 0.0f && input.mFootContact.has_value();
                bool landNow = fastSprint.mBlend > 0.5f
                    ? (foot.mPhase >= 1.0f - 0.5f * dt / std::max(foot.mDuration, 0.05f))
                    : (foot.mPhase >= 1.0f);
                // Grounded fast sprint physical touchdown sync: plant immediately if
                // the sole strikes the floor in front of the hip during late paw-back
                // (avoiding pre-stance skating on low swing friction), and hold up to
                // 2 ticks past phase 1.0 if still descending so stance begins on ground.
                if (fastSprint.mBlend > 0.5f && input.mFootContact && moving && !foot.mTargetHeld)
                {
                    const bool touching = (*input.mFootContact)[side];
                    const float physAhead
                        = horizontal(JPH::Vec3(physFeet[side] - physWorld(legs[side]->mHip))).Dot(travelDir);
                    if (touching && foot.mPhase >= 0.94f && physAhead >= 0.28f * legReach)
                        landNow = true;
                    else if (landNow && !touching && foot.mPhase < 1.0f + 0.032f / std::max(foot.mDuration, 0.05f))
                        landNow = false;
                }
                float extra = settings.mAirHold;
                if (contactLand)
                {
                    const bool touching = (*input.mFootContact)[side];
                    const bool closing = self.mSwingGap[side] >= 0.0f && gap < self.mSwingGap[side] - 0.05f;
                    const float travel = horizontal(JPH::Vec3(foot.mTarget - foot.mPin)).Length();
                    const bool farEnough = gap <= (1.0f - std::clamp(contactLandSettings[2], 0.0f, 1.0f)) * travel;
                    const bool hsContactReady = (hsRelBlend <= 0.25f && fastSprint.mBlend <= 0.25f) || foot.mTargetHeld
                        || !moving
                        || (foot.mPhase >= 0.85f
                            && horizontal(JPH::Vec3(physFeet[side] - physWorld(legs[side]->mHip))).Dot(travelDir)
                                >= 0.20f * legReach);
                    if (touching && !closing && foot.mPhase >= contactLandSettings[0] && farEnough && hsContactReady)
                        landNow = true;
                    extra = std::max(0.0f, contactLandSettings[1]);
                    // Walking/running down stairs: never stall a finished step-down
                    // swing in mid-air for long while the torso moves ahead and
                    // drags the trailing foot behind on the upper step.
                    if (foot.mStepDown && speed > 90.0f)
                        extra = std::min(extra, 0.05f);
                    if (highSpeed > 0.0f)
                        extra *= (1.0f - 0.78f * highSpeed);
                    else if (fastSprint.mBlend > 0.0f)
                        extra *= (1.0f - 0.85f * fastSprint.mBlend);
                    // Past the end, only a foot still in the air waits.
                    if (landNow && !touching && foot.mPhase >= 1.0f && otherPlanted
                        && foot.mPhase < 1.0f + extra / foot.mDuration)
                    {
                        self.mSwingGap[side] = gap;
                        anySwing = true;
                        continue;
                    }
                }
                else if (foot.mPhase >= 1.0f && airborne && otherPlanted && foot.mPhase < 1.0f + extra / foot.mDuration)
                {
                    anySwing = true;
                    continue;
                }
                self.mSwingGap[side] = gap;
                if (landNow)
                {
                    self.mSwingGap[side] = -1.0f;
                    if (trace)
                    {
                        std::ostringstream line;
                        line << std::fixed << std::setprecision(1) << "RAGDOLL_FOOTFALL_LAND side=" << side
                             << " miss=" << gap << " phase=" << std::setprecision(2) << foot.mPhase
                             << " contact=" << (input.mFootContact ? static_cast<int>((*input.mFootContact)[side]) : -1)
                             << std::setprecision(1) << " speed=" << speed;
                        trace(line.str());
                    }
                    // _PHASE_LOCK (item 9): this landing's place in the cycle.
                    if (settings.mPhaseLock > 0.0f && self.mWalking && speed > 15.0f)
                    {
                        const float liftedAt = side == 0 ? 0.0f : 0.5f;
                        const float wanted = std::fmod(liftedAt + (1.0f - duty) + 2.0f, 1.0f);
                        float error = wanted - self.mClock;
                        error -= std::round(error);
                        const float before = self.mClock;
                        self.mClock = std::fmod(self.mClock + error * settings.mPhaseLock + 2.0f, 1.0f);
                        // A jump forward past the other foot's lift point makes it due.
                        const float otherAt = side == 0 ? 0.5f : 0.0f;
                        const float moved = error * settings.mPhaseLock;
                        const float toOther = std::fmod(otherAt - before + 2.0f, 1.0f);
                        if (moved > 0.0f && toOther > 0.0f && toOther <= moved)
                            self.mLiftDue[1 - side] = true;
                    }
                    foot.mSwinging = false;
                    foot.mTargetHeld = false;
                    foot.mStair = false;
                    foot.mStepDown = false;
                    JPH::RVec3 at = physFeet[side];
                    const JPH::RVec3 hipWorld = physWorld(legs[side]->mHip);
                    const bool footTouching = input.mFootContact && (*input.mFootContact)[side];
                    if (hsRelBlend > 0.05f && moving && !input.mStopping && !self.mSettleCenter)
                    {
                        const JPH::RVec3 freshTarget = highSpeedTouchWorld(side);
                        foot.mTarget = foot.mTarget + (freshTarget - foot.mTarget) * hsRelBlend;
                        const float alongHip = horizontal(JPH::Vec3(at - hipWorld)).Dot(travelDir);
                        const float targetAlong = horizontal(JPH::Vec3(foot.mTarget - hipWorld)).Dot(travelDir);
                        const float minTouchAhead = std::min(targetAlong, 0.22f * legReach);
                        if (alongHip < minTouchAhead)
                        {
                            JPH::Vec3 fix = horizontal(JPH::Vec3(foot.mTarget - at)) * hsRelBlend;
                            // Bound single-tick touchdown correction at normal/Speed-200 sprints
                            // so landing never visually pops, while allowing extreme >1500 u/s
                            // runs to recover cleanly from multi-G launches.
                            const float extremeShare = smoothstep((speed - 650.0f) / 850.0f);
                            const float fixCap = 14.0f + 28.0f * extremeShare;
                            const float fixLen = fix.Length();
                            if (fixLen > fixCap)
                                fix *= (fixCap / fixLen);
                            at = JPH::RVec3(at.GetX() + fix.GetX(), at.GetY() + fix.GetY(), at.GetZ());
                        }
                    }
                    else if (moving && speed > 35.0f && speed < 480.0f && fastSprint.mBlend <= 0.05f && !footTouching
                        && !foot.mStair && !foot.mStepDown && !input.mStopping && !self.mSettleCenter
                        && !foot.mTargetHeld && travelDir.LengthSq() > 0.5f)
                    {
                        // Never lock a timed-out airborne swing's pin far behind the hip:
                        // pull the landing anchor forward toward the hip/target so stance
                        // immediately grounds under the body instead of dragging behind.
                        const float alongHip = horizontal(JPH::Vec3(at - hipWorld)).Dot(travelDir);
                        const float targetAlong = horizontal(JPH::Vec3(foot.mTarget - hipWorld)).Dot(travelDir);
                        const float minFloorAhead = std::min(targetAlong, 6.0f);
                        if (alongHip < -4.0f && targetAlong > 2.0f)
                        {
                            const float needed = minFloorAhead - alongHip;
                            const JPH::Vec3 toTarget = horizontal(JPH::Vec3(foot.mTarget - at));
                            const float toLen = toTarget.Length();
                            if (toLen > 1e-3f)
                            {
                                const float shift = std::min({ needed, toLen, 28.0f });
                                at = JPH::RVec3(at.GetX() + toTarget.GetX() * (shift / toLen),
                                    at.GetY() + toTarget.GetY() * (shift / toLen), at.GetZ());
                            }
                        }
                    }
                    const auto ground
                        = groundNear(at, (hsRelBlend > 0.1f || fastSprint.mBlend > 0.1f) ? hipWorld : physFeet[side]);
                    at.SetZ((ground ? *ground : actorZ) + restHeight);
                    foot.mPinNormal = normalAt(at);
                    at.SetZ((ground ? *ground : actorZ) + restOn(foot.mPinNormal));
                    foot.mPin = at;
                    foot.mStanceKnee.reset();
                    foot.mStanceTime = 0.0f;
                    const auto& legReference = side == 0 || !referenceMirror ? reference : referenceMirror;
                    if (legReference && referenceWeight > 0.0f && self.mWalking && legReference->mHasPath)
                    {
                        foot.mStanceKnee = legReference->mStanceKnee;
                        foot.mStanceDuration = std::max(0.1f, duty * 2.0f * period);
                    }
                    self.mLastLanded = side;
                    self.mDoubleSupport = 0.0f;
                    self.mSinceLanding = 0.0f;
                }
                else
                    anySwing = true;
            }
        }

        void applyHelperCommandAndSideStairs()
        {
            helperCommand = self.mCommand;
            self.mCommand = {};
            if (helperCommand.mSwingNow && *helperCommand.mSwingNow < 2)
            {
                const std::size_t side = *helperCommand.mSwingNow;
                if (!self.mFeet[side].mSwinging && !self.mFeet[1 - side].mSwinging)
                {
                    startSwing(side, std::max(0.1f, helperCommand.mSwingTime));
                    if (trace)
                    {
                        std::ostringstream line;
                        line << std::fixed << std::setprecision(1) << "RAGDOLL_FOOTFALL_HELPER_SWING side=" << side
                             << " time=" << helperCommand.mSwingTime;
                        trace(line.str());
                    }
                    anySwing = true;
                }
            }
            for (std::size_t side = 0; side < 2; ++side)
                if (helperCommand.mLanding[side] && self.mFeet[side].mSwinging)
                {
                    JPH::RVec3 target = sideRise(onTread(*helperCommand.mLanding[side], side), side);
                    const auto ground = groundAt(target, actorZ);
                    target.SetZ((ground ? *ground : actorZ) + restHeight);
                    self.mFeet[side].mTarget = target;
                    self.mFeet[side].mWorldTarget = target;
                    self.mFeet[side].mTargetHeld = true;
                    self.mFeet[side].mTargetNormal = normalAt(target);
                    self.mFeet[side].mTargetNormalAt = target;
                    self.mFeet[side].mPathCurve.reset();
                }
            if (helperCommand.mHoldClock)
            {
                // No steps of Footfall's own; released, it starts over from the
                // current feet (the foot further behind the travel lifts first).
                self.mWalking = false;
                self.mLiftDue = { false, false };
                self.mDoubleSupport = 0.0f;
            }

            // K2_SIDE_STAIRS: slow side-stepping on stairs takes its own turns
            // (capped at <= 130 u/s so sprinting/combat-strafing over a street curb
            // never hijacks the run gait into tiny 28 u / 0.30s shuffles).
            sideStairs = false;
            sideLead = 0;
            sideTravel = JPH::Vec3::sZero();
            if (settings.mSideStairs[0] > 0.0f && !helperCommand.mHoldClock && speed > 15.0f && speed <= 130.0f
                && !input.mStopping && std::abs(command.Dot(left)) >= 0.5f * speed)
            {
                const float across = command.Dot(left);
                sideLead = across > 0.0f ? 0 : 1;
                sideTravel = left * (across > 0.0f ? 1.0f : -1.0f);
                const Foot& leadFoot = self.mFeet[sideLead];
                const JPH::RVec3 from = leadFoot.mSwinging ? leadFoot.mTarget : leadFoot.mPin;
                // Stairs have a riser: the ground steps 6-34 u between two probes
                // 4 u apart. A height difference alone is a slope too (11-23 play,
                // a guard circle-strafing on the Seyda Neen shore: 6 u over the 48 u
                // ahead, any slope past 7 degrees, read as a staircase; these 28 u
                // shuffles under a body carried at a run left its feet 150-190 u
                // behind the pelvis, off 75-125 - "his legs stay together and he
                // takes no steps").
                const auto riser = [&](const JPH::RVec3& start, JPH::Vec3Arg way, int samples) {
                    auto previous = groundNear(start, physFeet[sideLead]);
                    for (int k = 1; previous && k <= samples; ++k)
                    {
                        const auto g = groundNear(start + JPH::RVec3(way * static_cast<float>(k)), physFeet[sideLead]);
                        if (!g)
                            return false;
                        if (std::abs(*g - *previous) > 6.0 && std::abs(*g - *previous) < 34.0)
                            return true;
                        previous = g;
                    }
                    return false;
                };
                // The feet on two treads: a riser between them.
                bool stairs = false;
                if (!self.mFeet[0].mSwinging && !self.mFeet[1].mSwinging
                    && std::abs(self.mFeet[0].mPin.GetZ() - self.mFeet[1].mPin.GetZ()) > 6.0)
                {
                    const JPH::Vec3 between = horizontal(JPH::Vec3(self.mFeet[1].mPin - self.mFeet[0].mPin));
                    const int samples = std::clamp(static_cast<int>(std::ceil(between.Length() / 4.0f)), 1, 24);
                    stairs = riser(self.mFeet[0].mPin, between / static_cast<float>(samples), samples);
                }
                // Or one within 48 u along the travel of the leading foot.
                if (!stairs)
                    stairs = riser(from, sideTravel * 4.0f, 12);
                self.mSideStairsHold = stairs ? 0.5f : std::max(0.0f, self.mSideStairsHold - dt);
                sideStairs = self.mSideStairsHold > 0.0f;
            }
            else
                self.mSideStairsHold = 0.0f;
            if (!sideStairs)
                self.mSideStairNext = 2;
        }

        void stepGaitClock()
        {
            // Start the next steps from the gait clock.
            if (!helperCommand.mHoldClock)
            {
                const float cycle = 2.0f * period;
                // Superhuman long-stride glide: seamlessly engaged once high-speed
                // hip-relative mode is active and pelvis velocity exceeds what a single
                // full-length anatomical stance sweep (+maxAhead to -maxBehind over
                // stanceDur) can cover on stationary ground (~450-460 u/s). Zero glide
                // below that threshold; above it (e.g. Speed 200 = 532 u/s, 1100+ u/s),
                // smoothly carry the planted pin by the excess speed so the leg sweeps
                // its full front-to-back push-off arc without premature overrun snaps.
                if (moving && !input.mStopping && hsRelBlend > 0.0f && sideShare < 0.45f)
                {
                    // Use the real stance duration (not clamped high at 0.08 s) and exact
                    // full-stride sweep rate so planted feet sweep cleanly from +maxAhead
                    // all the way back to -maxBehind before lifting off at any speed
                    // (1100..15000+ u/s), rather than gliding too fast and lifting in front of hips.
                    const float realStanceDur = std::max(0.035f, duty * cycle);
                    const float maxBehind = (0.54f + 0.08f * std::max(highSpeed, hsRelBlend)) * legReach;
                    const float maxAhead = (0.54f + 0.12f * std::max(highSpeed, hsRelBlend)) * legReach;
                    const float maxZeroSlipSpeed = (0.94f * (maxAhead + maxBehind)) / realStanceDur;
                    const float actualAlong = std::max(0.0f, horizontal(pelvisVelocity).Dot(travelDir));
                    if (actualAlong > maxZeroSlipSpeed)
                    {
                        const float glideSpeed = (actualAlong - maxZeroSlipSpeed) * hsRelBlend;
                        const float minHsLat = std::max(0.55f * footWidth, 5.5f);
                        for (std::size_t side = 0; side < 2; ++side)
                        {
                            Foot& foot = self.mFeet[side];
                            if (foot.mSwinging)
                                continue;
                            const JPH::RVec3 hipWorld = physWorld(legs[side]->mHip);
                            if (foot.mStanceTime > 0.0f)
                                foot.mPin += JPH::RVec3(travelDir * (glideSpeed * dt));
                            const float along = horizontal(JPH::Vec3(foot.mPin - hipWorld)).Dot(travelDir);
                            if (along < -maxBehind)
                                foot.mPin += JPH::RVec3(travelDir * (-maxBehind - along));
                            else if (along > maxAhead)
                                foot.mPin -= JPH::RVec3(travelDir * (along - maxAhead));
                            const float sign = side == 0 ? 1.0f : -1.0f;
                            const float lat
                                = sign * horizontal(JPH::Vec3(foot.mPin - physPelvis)).Dot(pelvisBoundedLeft);
                            const float clampedLat = std::clamp(lat, minHsLat, std::max(minHsLat + 6.0f, footWidth + 10.0f));
                            if (std::abs(lat - clampedLat) > 0.5f)
                                foot.mPin += JPH::RVec3(pelvisBoundedLeft * (sign * (clampedLat - lat)));
                            const auto ground = groundNear(foot.mPin, hipWorld);
                            foot.mPin.SetZ((ground ? *ground : actorZ) + restHeight);
                            foot.mPinNormal = normalAt(foot.mPin);
                            foot.mPin.SetZ((ground ? *ground : actorZ) + restOn(foot.mPinNormal));
                        }
                    }
                }
                const float extremeShare = smoothstep((speed - 650.0f) / 850.0f);
                const float highSpeedMinSwing = speed > 370.0f ? (0.21f - 0.045f * extremeShare) : 0.20f;
                const float minSwingDur = highSpeedMinSwing * (1.0f - 0.22f * sideShare);
                float swingDuration = std::clamp((1.0f - duty) * cycle, minSwingDur, 0.45f);
                if (referenceSwing > 0.0f)
                    swingDuration += (std::clamp(referenceSwing, minSwingDur, 0.7f) - swingDuration) * referenceWeight;
                if (highSpeed > 0.0f && sideShare < 0.45f)
                {
                    const float hsBlend = highSpeed * (1.0f - sideShare / 0.45f);
                    const float hsTargetSwing = std::clamp((1.0f - duty) * cycle, minSwingDur, 0.36f);
                    swingDuration += (hsTargetSwing - swingDuration) * hsBlend;
                }
                const auto hipOverrun = [&](std::size_t side) {
                    const JPH::RVec3 hipWorld = physWorld(legs[side]->mHip);
                    const auto& geometry = legs[side]->mGeometry;
                    const float reach = geometry ? geometry->mUpperOffset.Length() + geometry->mLowerOffset.Length() : 72.0f;
                    const auto& plan = settings.mOverrunPlan;
                    const bool planned = plan[0] > 0.0f && speed > 15.0f;
                    const float runFactor = planned ? std::min(settings.mOverrunRun, std::max(plan[1], 1.08f)) : settings.mOverrunRun;
                    const float overrun = 1.08f + (runFactor - 1.08f) * running;
                    if (JPH::Vec3(self.mFeet[side].mPin - hipWorld).Length() > reach * overrun)
                        return true;
                    // Cross-slope / post-landing lateral overrun during steady forward running:
                    // during a sharp cut or curve, let a valid outward plant foot brace wide
                    // on its own side (Kimodo 64/64 cut rule), while still releasing any foot
                    // dragged inward across the pelvis midline (e.g. momentum drifting across
                    // an old-heading plant on an 850 u/s 90-deg cut).
                    const bool inCutWindow = sharpCut > 0.05f || self.mCutHold > 0.0f;
                    if (!sideStairs && speed > 110.0f && sideShare < 0.25f)
                    {
                        const float sideSign = side == 0 ? 1.0f : -1.0f;
                        const float ownSideFromHip
                            = sideSign * horizontal(JPH::Vec3(self.mFeet[side].mPin - hipWorld)).Dot(pelvisBoundedLeft);
                        if (!inCutWindow && turnIntensity < 0.10f && !turnStep
                            && std::abs(command.Dot(pelvisBoundedForward)) > 0.82f * speed
                            && std::abs(ownSideFromHip) > 21.0f)
                            return true;
                        if (inCutWindow && pelvisForward.Dot(forward) >= 0.70f && ownSideFromHip < -14.0f)
                            return true;
                    }
                    // Sideways gather release: never let the trailing foot drag to 3D leg
                    // extension (78 u) during walking/running strafes; gather it promptly
                    // once the hip travels 22-30 u past its plant.
                    if (!sideStairs && sideShare > 0.35f && side == strafeTrail)
                    {
                        const float trailBehindHip = -horizontal(JPH::Vec3(self.mFeet[side].mPin - hipWorld)).Dot(strafeDir);
                        if (trailBehindHip > 18.0f + 6.0f * running + (0.60f * legReach - 24.0f) * crossover)
                            return true;
                    }
                    // Airborne trailing-foot release: across walk/combat/run speeds, if a
                    // pinned foot has physically lost ground contact while trailing
                    // behind the hip, lift and swing it forward immediately instead of
                    // dragging it behind the pelvis in midair (fastSprint uses leftFloor).
                    if (!sideStairs && speed > 20.0f && speed < 480.0f && fastSprint.mBlend <= 0.05f && travelDir.LengthSq() > 0.5f
                        && input.mFootContact && !(*input.mFootContact)[side] && self.mFeet[side].mStanceTime > 0.06f)
                    {
                        const float pinBehind = -horizontal(JPH::Vec3(self.mFeet[side].mPin - hipWorld)).Dot(travelDir);
                        const float physBehind = -horizontal(JPH::Vec3(physFeet[side] - hipWorld)).Dot(travelDir);
                        if (std::max(pinBehind, physBehind) > 22.0f)
                            return true;
                    }
                    // Curb/ledge/climb split guard: while running/sprinting, release a planted foot
                    // pinned behind the hip across an elevation step (up OR down) or dragged
                    // past 38-44 u behind the hip so legs drive forward past center on climbs.
                    // During a sharp cut, let the bracing plant foot hold its stance (~0.15 s)
                    // instead of force-lifting as soon as the command turns.
                    if (!sideStairs && speed > 120.0f && travelDir.LengthSq() > 0.5f)
                    {
                        const JPH::Vec3 pinFromHip = horizontal(JPH::Vec3(self.mFeet[side].mPin - hipWorld));
                        const float pinBehind = -pinFromHip.Dot(travelDir);
                        const float physBehind = -horizontal(JPH::Vec3(physFeet[side] - hipWorld)).Dot(travelDir);
                        const float behindHip
                            = fastSprint.mGroundedStance ? std::min(pinBehind, physBehind) : pinBehind;
                        const float sideSign = side == 0 ? 1.0f : -1.0f;
                        const float ownSideNow
                            = sideSign * horizontal(JPH::Vec3(self.mFeet[side].mPin - physPelvis)).Dot(pelvisBoundedLeft);
                        const bool strandedAcross = ownSideNow < -6.0f;
                        const bool pelvisFacingCut = pelvisForward.Dot(forward) >= 0.70f;
                        const bool steepUphillLag = hipWorld.GetZ() - self.mFeet[side].mPin.GetZ() > 74.0;
                        // Hold a valid bracing plant foot on its own side through its
                        // stance (~0.14 s) once the pelvis faces into the cut, but never
                        // hold a foot stranded across the midline or behind a spinning pelvis.
                        const bool cutPlantHeld
                            = inCutWindow && pelvisFacingCut && !strandedAcross && self.mFeet[side].mStanceTime < 0.14f;
                        const float maxBehindHip = steepUphillLag          ? 36.0f
                            : (inCutWindow && pelvisFacingCut && !strandedAcross) ? (52.0f + 5.0f * highSpeed)
                            : fastSprint.mBlend > 0.0f                            ? (44.0f - 3.5f * fastSprint.mBlend)
                                                                                  : (44.0f + 5.0f * highSpeed);
                        if (!cutPlantHeld && behindHip > maxBehindHip)
                            return true;
                        // Sharp running cut: release a foot stranded across the pelvis or
                        // stretched obliquely from the hip once past its valid plant hold.
                        if (sharpCut > 0.15f && !cutPlantHeld && pinFromHip.Length() > 46.0f)
                            return true;
                        if (behindHip > 28.0f)
                        {
                            const JPH::RVec3 hipAt(hipWorld.GetX(), hipWorld.GetY(), self.mFeet[side].mPin.GetZ());
                            if (const auto hipGround = groundNear(hipAt, self.mFeet[side].mPin))
                                if (std::abs(self.mFeet[side].mPin.GetZ() - (*hipGround + restHeight)) > 14.0)
                                    return true;
                        }
                    }
                    if (!planned)
                        return false;
                    // _OVERRUN_PLAN (item 5): behind the hip along the travel by more
                    // than the stance's own travel past the landing lead, plus a share
                    // of the step.
                    const float behind = -horizontal(JPH::Vec3(self.mFeet[side].mPin - hipWorld)).Dot(travelDir);
                    const float stanceTravel = speed * duty * cycle;
                    const float expected = std::max(10.0f, stanceTravel - std::max(0.0f, self.mDebug[0]));
                    return behind > expected + plan[0] * stepLength;
                };
                // The stair trail (descending only): a planted foot left on a
                // higher step behind the hip, the leg past a share of its reach,
                // lifts (the strafe falls: the trailing foot stayed on the upper
                // step until the 3D overrun, the leg overstretched).
                const auto stairTrail = [&](std::size_t side) {
                    if (!stairOn || !(settings.mStair[3] > 0.0f) || self.mFeet[side].mSwinging)
                        return false;
                    const JPH::RVec3 hipWorld = physWorld(legs[side]->mHip);
                    const JPH::RVec3& pin = self.mFeet[side].mPin;
                    if (JPH::Vec3(pin - hipWorld).Dot(travelDir) > -10.0f)
                        return false;
                    const auto& geometry = legs[side]->mGeometry;
                    const float reach = geometry ? geometry->mUpperOffset.Length() + geometry->mLowerOffset.Length() : 72.0f;
                    if (JPH::Vec3(pin - hipWorld).Length() <= settings.mStair[3] * reach)
                        return false;
                    const auto pinGround = groundNear(pin, pin);
                    const JPH::RVec3 hipAt(hipWorld.GetX(), hipWorld.GetY(), pin.GetZ());
                    const auto hipGround = groundNear(hipAt, pin);
                    if (!pinGround || !hipGround || !(*pinGround > *hipGround + 4.0))
                        return false;
                    // A riser between (a downhill slope is not a stair).
                    const JPH::Vec3 toHip = horizontal(JPH::Vec3(hipAt - pin));
                    const int samples = std::clamp(static_cast<int>(std::ceil(toHip.Length() / 4.0f)), 1, 10);
                    std::optional<double> previous = pinGround;
                    for (int k = 1; k <= samples; ++k)
                    {
                        const auto g = groundNear(pin + JPH::RVec3(toHip * (static_cast<float>(k) / samples)), pin);
                        if (g && previous && *previous - *g > 6.0 && *previous - *g <= 30.0)
                            return true;
                        if (g)
                            previous = g;
                    }
                    return false;
                };
                if (moving)
                {
                    if (!self.mWalking)
                    {
                        const JPH::Vec3 travel = command.Normalized();
                        const float behind0 = JPH::Vec3(self.mFeet[0].mPin - physPelvis).Dot(travel);
                        const float behind1 = JPH::Vec3(self.mFeet[1].mPin - physPelvis).Dot(travel);
                        std::size_t first = behind0 <= behind1 ? 0 : 1;
                        // Leaving a stand sideways, step the LEAD foot outward first so the
                        // support polygon immediately opens into the travel instead of lifting
                        // the blocked trailing foot into the planted lead foot.
                        if (sideShare > 0.35f)
                        {
                            const float leadSpread
                                = horizontal(JPH::Vec3(self.mFeet[strafeLead].mPin - self.mFeet[strafeTrail].mPin)).Dot(strafeDir);
                            first = leadSpread > 30.0f ? strafeTrail : strafeLead;
                        }
                        self.mClock = first == 0 ? 0.999f : 0.499f;
                        self.mWalking = true;
                        self.mSettleCenter.reset();
                        self.mStanceForward.reset();
                        self.mSpotErrorTime = 0.0f;
                        self.mStillTime = 0.0f;
                        self.mStepsSinceStart = 0;
                    }
                    // WALK-02 (mCapture), the foot choice: with both feet
                    // down and the surplus carrying the weight more than the
                    // margin off course, the foot further from its landing steps
                    // now - the clock's foot or not - and the clock resyncs to it.
                    // A body lagging behind the command is no reason to step.
                    if (captureOn && self.mWalking && self.mStepsSinceStart > 0 && !self.mFeet[0].mSwinging && !self.mFeet[1].mSwinging
                        && self.mSinceLanding >= 0.05f)
                    {
                        const JPH::Vec3 along = command / speed;
                        JPH::Vec3 off = self.mSurplus * captureTime;
                        const float back = off.Dot(along);
                        if (back < 0.0f)
                            off -= along * back;
                        if (off.Length() > settings.mCapture[1])
                        {
                            std::array<float, 2> distance{};
                            for (std::size_t side = 0; side < 2; ++side)
                                distance[side]
                                    = horizontal(JPH::Vec3(landingTarget(side, swingDuration) - self.mFeet[side].mPin)).Length();
                            const std::size_t far = distance[1] > distance[0] ? 1 : 0;
                            const std::size_t clockFoot = self.mClock < 0.5f ? 1 : 0;
                            startSwing(far, swingDuration);
                            ++self.mStepsSinceStart;
                            self.mLiftDue = { false, false };
                            self.mClock = far == 0 ? 0.0f : 0.5f;
                            ++self.mCaptureSteps;
                            if (far != clockFoot)
                                ++self.mCaptureSwaps;
                            if (trace)
                            {
                                std::ostringstream line;
                                line << std::fixed << std::setprecision(1) << "RAGDOLL_FOOTFALL_CAPTURE side=" << far
                                     << " clock_foot=" << clockFoot << " off=" << off.Length() << " (" << off.GetX() << ","
                                     << off.GetY() << ") dist=" << distance[0] << "," << distance[1] << " speed=" << speed;
                                trace(line.str());
                            }
                        }
                    }
                    // K2_SIDE_STAIRS: the feet take turns, each once the other is down.
                    if (sideStairs && !self.mFeet[0].mSwinging && !self.mFeet[1].mSwinging
                        && self.mSinceLanding >= settings.mSideStairs[2])
                    {
                        const std::size_t next = self.mSideStairNext >= 2 ? sideLead : self.mSideStairNext;
                        startSwing(next, std::max(0.1f, settings.mSideStairs[1]));
                        ++self.mStepsSinceStart;
                        Foot& foot = self.mFeet[next];
                        foot.mTarget = sideStairLanding(next);
                        foot.mWorldTarget = foot.mTarget;
                        foot.mTargetHeld = true;
                        foot.mTargetNormal = normalAt(foot.mTarget);
                        foot.mTargetNormalAt = foot.mTarget;
                        foot.mPathCurve.reset();
                        self.mSideStairNext = 1 - next;
                        self.mLiftDue = { false, false };
                        if (trace)
                        {
                            std::ostringstream line;
                            line << std::fixed << std::setprecision(1) << "RAGDOLL_FOOTFALL_SIDE_STAIRS side=" << next
                                 << " lead=" << sideLead << " pin=" << foot.mPin.GetX() << "," << foot.mPin.GetY() << ","
                                 << foot.mPin.GetZ() << " target=" << foot.mTarget.GetX() << "," << foot.mTarget.GetY()
                                 << "," << foot.mTarget.GetZ();
                            trace(line.str());
                        }
                    }
                    const float previous = self.mClock;
                    self.mClock += std::max(0.0f, dt / cycle);
                    output.mGaitCycle = cycle;
                    output.mGaitClock = std::fmod(self.mClock, 1.0f);
                    output.mGaitDuty = duty;
                    // Stride's event timing (MOVE-01 4.3): at a walk (stance over
                    // half the cycle), after the first step, a foot lifts once the
                    // other has been down the gait's nominal double support, not
                    // when the clock crosses its lift point (the user's play,
                    // 11-08: "really good"). The clock follows the lifts.
                    const bool events = duty >= 0.5f && self.mStepsSinceStart > 0 && !sideStairs;
                    const float eventWait = std::max(0.02f, period - swingDuration);
                    // WALK-02: the foot whose turn it is lifts before the other's
                    // overrun step (a body carried sideways overran the left leg
                    // landing after landing and the right foot never stepped).
                    // When both feet are planted and neither is clock-due (e.g.
                    // after a landing or curb drop), lift the trailing foot first
                    // — or the opposite of self.mLastLanded if side-by-side — so the
                    // stride immediately separates into alternating left/right.
                    std::array<std::size_t, 2> order{ 0, 1 };
                    {
                        const auto due = [&](std::size_t side) {
                            const float at = side == 0 ? 1.0f : 0.5f;
                            return self.mLiftDue[side] || (previous < at && self.mClock >= at);
                        };
                        if (due(1) && !due(0))
                            order = { 1, 0 };
                        else if (!due(0) && !due(1) && !self.mFeet[0].mSwinging && !self.mFeet[1].mSwinging)
                        {
                            const float along0 = horizontal(JPH::Vec3(self.mFeet[0].mPin - physPelvis)).Dot(travelDir);
                            const float along1 = horizontal(JPH::Vec3(self.mFeet[1].mPin - physPelvis)).Dot(travelDir);
                            if (along1 < along0 - 4.0f || (std::abs(along1 - along0) <= 4.0f && self.mLastLanded == 0))
                                order = { 1, 0 };
                        }
                    }
                    for (std::size_t side = 0; side < 2; ++side)
                        self.mDragTime[side] = settings.mDragLift[0] > 0.0f && input.mFootSlip && !self.mFeet[side].mSwinging
                                && (*input.mFootSlip)[side] > settings.mDragLift[0]
                            ? self.mDragTime[side] + dt
                            : 0.0f;
                    // During a run (duty < 0.5), a flight phase is only valid once
                    // the other swinging foot is near its 180-degree opposite phase
                    // (~0.5 / (1 - duty)). Unrestricted overlap whenever duty < 0.5
                    // lets both feet lift on the same tick (e.g. off a curb) and
                    // locks the runner into a symmetric two-footed gallop.
                    const float minFlightPhase = std::clamp(
                        0.5f / std::max(0.55f, 1.0f - duty) - 0.12f - 0.14f * sideShare, 0.52f, 0.85f);
                    for (const std::size_t side : order)
                    {
                        if (sideStairs)
                            break;
                        const float liftAt = side == 0 ? 1.0f : 0.5f;
                        const bool crossed = previous < liftAt && self.mClock >= liftAt;
                        const Foot& other = self.mFeet[1 - side];
                        const bool otherDown = !other.mSwinging || (duty < 0.5f && other.mPhase >= minFlightPhase);
                        if (events)
                            self.mLiftDue[side] = !self.mFeet[side].mSwinging && !other.mSwinging && side != self.mLastLanded
                                && self.mSinceLanding >= eventWait;
                        else if (crossed && !self.mFeet[side].mSwinging)
                            self.mLiftDue[side] = true;
                        const bool trail = !self.mFeet[side].mSwinging && otherDown && !self.mLiftDue[side] && !hipOverrun(side)
                            && stairTrail(side);
                        const bool drag = settings.mDragLift[0] > 0.0f && self.mDragTime[side] >= settings.mDragLift[1]
                            && !other.mSwinging && self.mSinceLanding >= 0.1f;
                        // A sprinting foot that has left the floor behind the hip swings now,
                        // whatever the other leg does: at a sprint start both feet land almost
                        // together and the second one hung behind the body, still "planted",
                        // for 0.12 s (12-17).
                        const bool leftFloor = fastSprint.mBlend > 0.5f && fastSprint.mGroundedStance && input.mFootContact
                            && !(*input.mFootContact)[side] && !self.mFeet[side].mSwinging
                            && self.mFeet[side].mStanceTime > 0.03f
                            && horizontal(JPH::Vec3(physFeet[side] - physWorld(legs[side]->mHip))).Dot(travelDir) < -44.0f;
                        if (!self.mFeet[side].mSwinging
                            && (leftFloor
                                || (otherDown && (self.mLiftDue[side] || hipOverrun(side) || trail || drag))))
                        {
                            if (trace)
                            {
                                std::ostringstream line;
                                line << std::fixed << std::setprecision(3) << "RAGDOLL_FOOTFALL_LIFT side=" << side
                                     << " due=" << self.mLiftDue[side] << " crossed=" << crossed << " overrun=" << hipOverrun(side)
                                     << " trail=" << trail << " drag=" << drag
                                     << " clock=" << self.mClock << " cycle=" << cycle << " speed=" << speed;
                                trace(line.str());
                            }
                            // Stride's lead foot: sideways, the foot on the side of
                            // travel steps first.
                            std::size_t lifting = side;
                            // Alternate (FootfallCommand::mGaitAlternate): the foot that just landed
                            // overrunning, the other one down - the other steps first.
                            if (helperCommand.mGaitAlternate && !self.mLiftDue[side] && hipOverrun(side) && side == self.mLastLanded
                                && self.mSinceLanding < 0.8f && !other.mSwinging && !self.mFeet[1 - side].mSwinging)
                                lifting = 1 - side;
                            // On a sharp running cut with both feet down and a lagging pelvis
                            // (e.g. instant 135-deg flick at moderate speed), step the unblocked
                            // lead foot into the new heading first; during airborne high-speed
                            // cuts (single support / flight), keep plain left/right alternation.
                            if (sharpCut > 0.2f && speed > 140.0f && !other.mSwinging && !self.mFeet[1 - side].mSwinging)
                            {
                                const float cutAcross = command.Dot(pelvisBoundedLeft) / speed;
                                if (std::abs(cutAcross) > 0.35f)
                                {
                                    const std::size_t cutLead = cutAcross >= 0.0f ? 0 : 1;
                                    const float leadAhead
                                        = horizontal(JPH::Vec3(self.mFeet[cutLead].mPin - self.mFeet[1 - cutLead].mPin)).Dot(travelDir);
                                    if (lifting != cutLead && leadAhead < 22.0f)
                                        lifting = cutLead;
                                }
                            }
                            if (sideShare > 0.35f && crossover < 0.5f && !other.mSwinging && !self.mFeet[1 - side].mSwinging)
                            {
                                const float leadSpread
                                    = horizontal(JPH::Vec3(self.mFeet[strafeLead].mPin - self.mFeet[strafeTrail].mPin)).Dot(strafeDir);
                                const float trailBehindHip
                                    = -horizontal(JPH::Vec3(self.mFeet[strafeTrail].mPin - physWorld(legs[strafeTrail]->mHip)))
                                           .Dot(strafeDir);
                                if (lifting == strafeTrail && leadSpread < 22.0f && trailBehindHip < 18.0f)
                                    lifting = strafeLead;
                                else if (lifting == strafeLead && leadSpread > 36.0f)
                                    lifting = strafeTrail;
                            }
                            if (settings.mLeadFirst[0] > 0.0f && speed > 15.0f && !other.mSwinging)
                            {
                                const float across = command.Dot(left) / speed;
                                // The body moving that way too: not in a reversal,
                                // where the command turns before the momentum does.
                                const float moving = horizontal(pelvisVelocity).Dot(left) / speed;
                                if (std::abs(across) > settings.mLeadFirst[0] && moving * across > 0.0f
                                    && std::abs(moving) > 0.5f * settings.mLeadFirst[0])
                                {
                                    const std::size_t lead = across > 0.0f ? 0 : 1;
                                    const JPH::Vec3 travel = left * (across > 0.0f ? 1.0f : -1.0f);
                                    const float leadOut
                                        = JPH::Vec3(self.mFeet[lead].mPin - self.mFeet[1 - lead].mPin).Dot(travel);
                                    if (side != lead && leadOut < settings.mLeadFirst[1])
                                    {
                                        lifting = lead;
                                        if (trace)
                                            trace("RAGDOLL_FOOTFALL_LEAD_FIRST side=" + std::to_string(lead));
                                    }
                                }
                            }
                            const bool emergencyLift = !events && !self.mLiftDue[side] && (!other.mSwinging || duty < 0.32f);
                            const float firstStepScale = self.mStepsSinceStart == 0
                                ? (1.0f + (settings.mFirstStep - 1.0f) * (1.0f - 0.80f * sideShare))
                                : 1.0f;
                            startSwing(lifting, swingDuration * firstStepScale, true);
                            ++self.mStepsSinceStart;
                            self.mLiftDue[side] = false;
                            if (events || emergencyLift)
                            {
                                // Resync the running gait clock when an emergency/overrun lift
                                // fires so one sharp cut never leaves mClock phase-slipped behind
                                // the strides. When the other foot is already mid-swing, place
                                // mClock so the other foot lands and gets exactly `duty * cycle`
                                // of stance before its scheduled lift (never dragging 3x stance).
                                const float baseClock = lifting == 0 ? 0.0f : 0.5f;
                                if (!events && other.mSwinging)
                                {
                                    const float otherLiftAt = lifting == 0 ? 0.5f : 1.0f;
                                    const float otherRemainFrac
                                        = std::max(0.0f, 1.0f - other.mPhase) * other.mDuration / std::max(cycle, 0.05f);
                                    const float neededLead = std::clamp(otherRemainFrac + duty, 0.05f, 0.5f);
                                    self.mClock = std::clamp(otherLiftAt - neededLead, baseClock, otherLiftAt - 0.02f);
                                }
                                else
                                    self.mClock = baseClock;
                                if (emergencyLift)
                                    self.mLiftDue[1 - lifting] = false;
                            }
                            if (lifting != side)
                                break;
                        }
                    }
                    if (self.mClock >= 1.0f)
                        self.mClock -= 1.0f;
                }
                else
                {
                    const bool stopping = self.mWalking;
                    self.mWalking = false;
                    self.mLiftDue = { false, false };
                    for (auto& foot : self.mFeet)
                        foot.mStanceKnee.reset();
                    if (!anySwing)
                    {
                        self.mDoubleSupport += dt;
                        if (stopping)
                            self.mDoubleSupport = 1.0f;
                        std::optional<std::size_t> next;
                        const char* reason = "";
                        self.mSettleCenter.reset();
                        for (std::size_t side = 0; side < 2 && !next; ++side)
                            if (hipOverrun(side))
                            {
                                next = side;
                                reason = "overrun";
                            }
                        // Anchor settle (the game's applyFootfall, d9c2ae2aa7): a
                        // body resting off where it should stand, feet planted
                        // under the physical pelvis, steps toward the drive pelvis.
                        // The standing rules below (mStandTurn) are for a body at rest:
                        // still under 10 u/s for a second. Right after a stop on a
                        // slope the body sags and must step at once (the Balmora hill
                        // stop fell in 10 of 13 runs with them, 0 of 6 without).
                        // An attack's planted shift (mPlantedShift) is not the body
                        // leaving its stance: these rules read the body without it.
                        const JPH::RVec3 standPelvis = physPelvis - JPH::RVec3(horizontal(input.mPlantedShift));
                        const JPH::Vec3 standVelocity = horizontal(pelvisVelocity - input.mPlantedShiftVelocity);
                        self.mStillTime = standVelocity.Length() < 10.0f ? self.mStillTime + dt : 0.0f;
                        const bool calm = settings.mStandTurn[0] > 0.0f && self.mStillTime > 1.0f;
                        // Stride's standing rule (MOVE-01 4.2; the user's play, 11-08):
                        // at rest, no tidy-up step while the capture point stays
                        // within 2 u of the feet, unless the heading has turned.
                        bool balanced = false;
                        if (calm)
                        {
                            StrideStandInput stand;
                            stand.mState.mCenterOfMass = { static_cast<float>(standPelvis.GetX()),
                                static_cast<float>(standPelvis.GetY()) };
                            stand.mState.mVelocity = { standVelocity.GetX(), standVelocity.GetY() };
                            stand.mState.mHeight = std::max(20.0f,
                                static_cast<float>(physPelvis.GetZ() - std::min(self.mFeet[0].mPin.GetZ(), self.mFeet[1].mPin.GetZ())));
                            stand.mState.mGravity = UnitModel::GravityUnitsPerSecondSquared;
                            stand.mLeftFoot = { static_cast<float>(self.mFeet[0].mPin.GetX()),
                                static_cast<float>(self.mFeet[0].mPin.GetY()) };
                            stand.mRightFoot = { static_cast<float>(self.mFeet[1].mPin.GetX()),
                                static_cast<float>(self.mFeet[1].mPin.GetY()) };
                            stand.mMargin = 2.0f;
                            const std::optional<bool> needs = strideNeedsStep(stand);
                            balanced = needs && !*needs;
                        }
                        const auto& anchor = settings.mAnchorSettle;
                        if (!next && anchor[0] > 0.0f && self.mDoubleSupport > 0.15f && !helperCommand.mNoAnchorSettle && !balanced)
                        {
                            JPH::Vec3 offset
                                = horizontal(JPH::Vec3(frame.worldPosition(drive[pelvis].mTranslation) - physPelvis));
                            if (offset.Length() > anchor[0])
                            {
                                if (offset.Length() > anchor[1])
                                    offset = offset.Normalized() * anchor[1];
                                const JPH::RVec3 center = physPelvis + JPH::RVec3(offset);
                                float farthest = 0.0f;
                                for (std::size_t side = 0; side < 2; ++side)
                                {
                                    const float error
                                        = horizontal(JPH::Vec3(self.mFeet[side].mPin - spot(side, center))).Length();
                                    if (error > farthest)
                                    {
                                        farthest = error;
                                        next = side;
                                    }
                                }
                                // A foot already within a few units of its spot cannot
                                // close the offset: the anchor stepped 1-2 units every
                                // 0.45 s for as long as the body stood 9.8 units off
                                // (IDLE-01 unarmed after walk: 22 steps in 10 s, the
                                // offset unchanged - the "nonstop small steps").
                                if (next && settings.mStandTurn[0] > 0.0f && farthest < 4.0f)
                                    next.reset();
                                if (next)
                                {
                                    self.mSettleCenter = center;
                                    reason = "anchor";
                                }
                            }
                        }
                        // The feet's heading: kept through small turns, re-squared
                        // to the body's past the tolerance (mStandTurn).
                        const auto& standTurn = settings.mStandTurn;
                        JPH::Vec3 stanceForward = forward;
                        bool headingTurned = false;
                        if (!calm)
                            self.mStanceForward = forward;
                        else
                        {
                            if (!self.mStanceForward || stopping)
                                self.mStanceForward = forward;
                            const float turned = std::acos(std::clamp(self.mStanceForward->Dot(forward), -1.0f, 1.0f));
                            if (turned > standTurn[0] * 3.14159265f / 180.0f)
                            {
                                self.mStanceForward = forward;
                                headingTurned = true;
                            }
                            stanceForward = *self.mStanceForward;
                        }
                        bool spotError = false;
                        if (!next && self.mDoubleSupport > 0.15f && (!balanced || headingTurned))
                        {
                            float worst = 0.0f;
                            for (std::size_t side = 0; side < 2; ++side)
                            {
                                const float error = horizontal(
                                    JPH::Vec3(self.mFeet[side].mPin - spotFacing(side, standPelvis, stanceForward))).Length();
                                if (error > 12.0f && error > worst)
                                {
                                    worst = error;
                                    next = side;
                                    reason = "spot";
                                }
                            }
                            spotError = next.has_value();
                            // A passing sway is not a reason to step; a body still
                            // moving (a stop on a slope, a shove) steps at once (the
                            // Balmora hill stop fell 5 of 8 with the wait).
                            if (spotError && calm && self.mSpotErrorTime + dt < standTurn[1])
                                next.reset();
                        }
                        self.mSpotErrorTime = spotError ? self.mSpotErrorTime + dt : 0.0f;
                        // A settle that steps a foot back where its last settle came
                        // from (within 1.5 s) holds settling for 2 s: the anchor and
                        // spot rules stepped the same foot 12 units there and back
                        // every 0.45-0.7 s while the body hung 13 units off its
                        // anchor (IDLE-01 warhammer after walk: 17 steps); the anchor
                        // yield ends that offset meanwhile. Overrun steps always go.
                        self.mSettleClock += dt;
                        if (next && calm && std::string_view(reason) != "overrun")
                        {
                            const JPH::Vec3 move = horizontal(
                                JPH::Vec3(spot(*next, self.mSettleCenter ? *self.mSettleCenter : physPelvis) - self.mFeet[*next].mPin));
                            const auto& last = self.mLastSettle[*next];
                            if (self.mSettleClock - last.first < 1.5f
                                && move.Dot(last.second) < -0.5f * move.Length() * last.second.Length())
                                self.mSettleHoldUntil = self.mSettleClock + 2.0f;
                            if (self.mSettleClock < self.mSettleHoldUntil)
                            {
                                next.reset();
                                self.mSettleCenter.reset();
                            }
                            else
                                self.mLastSettle[*next] = { self.mSettleClock, move };
                        }
                        // Alternate settle steps (FootfallCommand::mSettleAlternate): not the foot that
                        // stepped under 0.8 s ago (a settle step, or the gait's last landing). An overrun
                        // settle goes to the other foot when that one is down, else as before; a spot or
                        // anchor settle goes to the other foot if it is off its spot too, else waits.
                        if (next && helperCommand.mSettleAlternate)
                        {
                            const bool recent = self.mSettleClock - self.mLastSettleAt[*next] < 0.8f
                                || (*next == self.mLastLanded && self.mSinceLanding < 0.8f);
                            if (recent)
                            {
                                const std::size_t other = 1 - *next;
                                const bool otherFree = !self.mFeet[other].mSwinging
                                    && self.mSettleClock - self.mLastSettleAt[other] >= 0.8f
                                    && !(other == self.mLastLanded && self.mSinceLanding < 0.8f);
                                if (std::string_view(reason) == "overrun")
                                {
                                    if (otherFree)
                                        next = other;
                                }
                                else
                                {
                                    const float otherError = horizontal(JPH::Vec3(
                                        self.mFeet[other].mPin - spotFacing(other, standPelvis, stanceForward))).Length();
                                    if (otherError > 6.0f && otherFree)
                                        next = other;
                                    else
                                    {
                                        next.reset();
                                        self.mSettleCenter.reset();
                                    }
                                }
                            }
                        }
                        if (next)
                        {
                            if (std::string_view(reason) != "overrun")
                                self.mLastSettleAt[*next] = self.mSettleClock;
                            // The step lands squared to the body.
                            self.mStanceForward = forward;
                            self.mSpotErrorTime = 0.0f;
                            startSwing(*next, 0.3f);
                            // Only the tidy-up step to the stance spot is capped; an overrun or
                            // anchor step must get the foot under the body (capping the overrun
                            // step felled the PGC viewer's agile catch).
                            if (settings.mSettleStepMax > 0.0f && !helperCommand.mFullSettle && std::string_view(reason) == "spot")
                            {
                                Foot& foot = self.mFeet[*next];
                                const JPH::Vec3 way = horizontal(JPH::Vec3(foot.mTarget - physFeet[*next]));
                                if (way.Length() > settings.mSettleStepMax)
                                {
                                    const JPH::Vec3 step = way * (settings.mSettleStepMax / way.Length());
                                    JPH::RVec3 target = physFeet[*next] + JPH::RVec3(step);
                                    target.SetZ(foot.mTarget.GetZ());
                                    foot.mTarget = target;
                                    foot.mWorldTarget = target;
                                    foot.mTargetHeld = true;
                                }
                            }
                            if (trace)
                            {
                                const JPH::Vec3 move = horizontal(JPH::Vec3(self.mFeet[*next].mTarget - physFeet[*next]));
                                const JPH::Vec3 anchorOffset
                                    = horizontal(JPH::Vec3(frame.worldPosition(drive[pelvis].mTranslation) - physPelvis));
                                std::ostringstream line;
                                line << std::fixed << std::setprecision(1) << "RAGDOLL_FOOTFALL_SETTLE side=" << *next
                                     << " reason=" << reason << " move=" << move.Length() << " (" << move.GetX() << ","
                                     << move.GetY() << ") anchor_offset=" << anchorOffset.Length() << " double="
                                     << self.mDoubleSupport;
                                trace(line.str());
                            }
                        }
                    }
                }
            }
        }

        void applyPelvisDropAndLegSprings()
        {
            {
                const auto& crouch = settings.mCrouch;
                float wanted = 0.0f;
                self.mSinceLanding += dt;
                if (moving)
                {
                    const float bob = 0.5f * (1.0f + std::cos(2.0f * sPi * 2.0f * self.mClock));
                    wanted = crouch[0] + (crouch[1] - crouch[0]) * running + crouch[2] * bob * (1.0f - fastSprint.mBlend);
                    if (reference && referenceWeight > 0.0f)
                    {
                        const float stepPhase = std::clamp(self.mSinceLanding / std::max(0.1f, period), 0.0f, 1.0f);
                        const float table = reference->mCrouch * referenceScales[2]
                            - reference->bob(stepPhase) * referenceScales[3] * (1.0f - fastSprint.mBlend);
                        wanted += (table - wanted) * referenceWeight;
                    }
                    // Slight athletic hip lower during sideways footwork and Speed 200
                    // long-stride bounding (faded back out above 650 u/s so extreme
                    // superhuman speeds keep crisp ground clearance).
                    const float extremeShare = smoothstep((speed - 650.0f) / 850.0f);
                    wanted += (2.4f + 1.4f * running) * sideShare;
                    wanted += 3.8f * highSpeed * (1.0f - sideShare) * (1.0f - extremeShare);
                    // Athletic sprint hip drop: keeps legs floor-reachable from +32..39
                    // ahead through -40..-45 push-off without excessive vertical bounce.
                    wanted += 4.0f * fastSprint.mBlend;
                    // Lower hips ~8-10% during sharp running cuts (Kimodo cut rule:
                    // drops COM for lateral braking reach without collapsing stance).
                    wanted += 6.5f * sharpCut * (1.0f - sideShare);
                }
                // Sneaking crouches: the stealth gait's own pelvis drop moving
                // (its measured crouch, not the scaled-off table crouch), kept
                // when stopping, never under the standing floor.
                if (input.mSneaking && settings.mSneak[0] > 0.0f)
                {
                    if (moving && reference && referenceWeight > 0.0f)
                        self.mSneakCrouch = reference->mCrouch * settings.mSneak[1];
                    wanted += std::max(self.mSneakCrouch, settings.mSneak[2]);
                }
                else
                    self.mSneakCrouch = 0.0f;
                if (std::isfinite(input.mExtraCrouch))
                    wanted += std::clamp(input.mExtraCrouch, 0.0f, 46.0f);
                if (curveBankOffset.LengthSq() > 1.0f)
                    wanted += 3.5f * std::clamp(curveBankOffset.Length() / (0.21f * legReach), 0.0f, 1.0f);
                // K2_DESCENT: down to the foothold ahead.
                if (settings.mDescent[0] > 0.0f && moving)
                {
                    float below = 0.0f;
                    for (std::size_t side = 0; side < 2; ++side)
                    {
                        const Foot& foot = self.mFeet[side];
                        const JPH::RVec3 at = foot.mSwinging ? foot.mTarget : foot.mPin;
                        if (horizontal(JPH::Vec3(at - physPelvis)).Dot(travelDir) <= 4.0f)
                            continue;
                        below = std::max(below, static_cast<float>(actorZ + restHeight - at.GetZ()));
                    }
                    // Keep pelvis descent drop moderate while walking (<= 18 u)
                    // and light while running (<= 10.5 u) so walking down stairs
                    // stays upright instead of collapsing the hips into a 30 u squat.
                    const float maxDescentDrop = std::min(settings.mDescent[0], 18.0f) * (1.0f - 0.42f * running);
                    wanted += std::clamp((below - settings.mDescent[2]) * settings.mDescent[1], 0.0f, maxDescentDrop);
                }
                const float dropRate = (input.mExtraCrouch > 26.0f && wanted > self.mPelvisDrop) ? 12.0f : 8.0f;
                self.mPelvisDrop += (wanted - self.mPelvisDrop) * std::clamp(dt * dropRate, 0.0f, 1.0f);
                if (moving && fastSprint.mBlend > 0.0f)
                {
                    // Spring-mass flight rise/sink: at ~6.0-6.6 Hz bounce frequency the 6 Hz
                    // vertical root spring lags ~130 deg (~0.18 cycle), so driving peak drop
                    // at mClock ~0.18 / 0.68 puts the physical pelvis trough cleanly through
                    // mid-stance (~0.36 / 0.86) and the flight apex cleanly in mid-flight.
                    const float targetFlightBob = 0.5f * fastSprint.mFlightBob
                        * std::cos(4.0f * sPi * (self.mClock - 0.22f)) * fastSprint.mBlend;
                    self.mSprintFlightBob += std::clamp(targetFlightBob - self.mSprintFlightBob, -80.0f * dt, 80.0f * dt);
                }
                else if (self.mSprintFlightBob != 0.0f)
                {
                    self.mSprintFlightBob *= std::max(0.0f, 1.0f - dt * 12.0f);
                    if (std::abs(self.mSprintFlightBob) < 1e-3f)
                        self.mSprintFlightBob = 0.0f;
                }
                self.mCushionDrop = moving ? settings.mCushion[0] * cushionEnvelope(self.mSinceLanding) : 0.0f;
            }

            // Swing and stance leg springs.
            for (std::size_t side = 0; side < 2; ++side)
            {
                const float sprintFade = fastSprint.mBlend;
                const float settleStart = 0.5f + 0.32f * highSpeed + 0.40f * sprintFade * (1.0f - highSpeed);
                const float settle = std::clamp(
                    (self.mFeet[side].mPhase - settleStart) / (0.3f - 0.14f * highSpeed - 0.18f * sprintFade * (1.0f - highSpeed)),
                    0.0f, 1.0f);
                const float ease = settle * settle * (3.0f - 2.0f * settle);
                // Speed-scaled swing damping: firmer at ~745 u/s (0.38->0.50x) to prevent
                // front-side shin whip/overshoot, crisper at 1000+ u/s (0.24->0.36x) to
                // beat lift-off inertia cleanly. Stance keeps authored stiffness + firmer
                // damping so touchdown absorbs load instead of pole-vaulting the pelvis.
                const float sprintSpeedU = smoothstep((speed - 740.0f) / 360.0f);
                // With native joint motor torque scaled by fastSprintMotorTorqueScale,
                // keep damping near ~0.24x authored (zeta ~1.4, critically/slightly
                // overdamped, tau ~18 ms) and crisp stiffness (~1.4-1.8x) so hip & knee
                // motors track both high-knee swing/paw-back and fast stance sweep
                // cleanly with zero overshoot or early peel-off.
                const float sprintDampTarget = 0.24f + 0.12f * smoothstep((self.mFeet[side].mPhase - 0.50f) / 0.24f);
                const float effSwingDamping = settings.mRunSwingDamping
                    + (sprintDampTarget - settings.mRunSwingDamping) * sprintFade;
                const float light = (effSwingDamping - 1.0f) * running * (1.0f - ease);
                const float window = running * (1.0f - ease);
                const float stanceDamping = 1.0f - 0.76f * sprintFade;
                const float scale = self.mFeet[side].mSwinging ? 1.0f + light : stanceDamping;
                const float extremeShare = smoothstep((speed - 650.0f) / 850.0f);
                const float fastBoundStiff
                    = smoothstep((speed - 560.0f) / 220.0f) * (1.0f - std::max(hsRelBlend, sprintFade)) * (1.0f - sideShare);
                const float hsStiffBoost
                    = (0.72f * highSpeed + 0.55f * fastBoundStiff + 0.65f * hsRelBlend
                          + (0.25f + 0.35f * sprintSpeedU) * sprintFade
                          + 0.30f * extremeShare * (1.0f - sprintFade))
                    * (1.0f - 0.30f * ease);
                const float stiff = self.mFeet[side].mSwinging
                    ? 1.0f + (settings.mRunSwingStiffness - 1.0f) * window + hsStiffBoost
                    : 1.0f;
                float kneeGive = 1.0f;
                if (!self.mFeet[side].mSwinging && moving && settings.mCushion[2] > 0.0f)
                    kneeGive = 1.0f - settings.mCushion[2] * cushionEnvelope(self.mFeet[side].mStanceTime);
                if (std::abs(scale - self.mLegDampingScale[side]) < 0.02f && std::abs(stiff - self.mLegStiffnessScale[side]) < 0.02f
                    && std::abs(kneeGive - self.mKneeGive[side]) < 0.02f)
                    continue;
                self.mLegDampingScale[side] = scale;
                self.mLegStiffnessScale[side] = stiff;
                self.mKneeGive[side] = kneeGive;
                output.mSprings[side] = { stiff, scale, kneeGive };
                output.mSpringsChanged[side] = true;
            }
        }

        void solveAndDriveLegs()
        {
            sampleVelocity(pelvis);
            // CROUCH-01: sneaking, the planted legs shorten to the clip's (its
            // longer leg, the one carrying it), at a person's pace both ways.
            if (settings.mCrouchLegs[0] > 0.0f && legs[0]->mGeometry)
            {
                const auto& geometry = *legs[0]->mGeometry;
                const float full = geometry.mUpperOffset.Length() + geometry.mLowerOffset.Length();
                float wanted = full;
                if (input.mSneaking && input.mClipPose)
                {
                    const auto& clip = input.mClipPose->mBodyTransforms;
                    float clipLeg = 0.0f;
                    for (std::size_t side = 0; side < 2; ++side)
                        if (legs[side]->mHip < clip.size() && legs[side]->mFoot < clip.size())
                            clipLeg = std::max(clipLeg,
                                (clip[legs[side]->mFoot].mTranslation - clip[legs[side]->mHip].mTranslation).Length());
                    if (clipLeg > 0.3f * full)
                        wanted = full - (full - std::min(clipLeg, full)) * std::min(settings.mCrouchLegs[0], 1.0f);
                }
                if (self.mCrouchLength < 0.0f)
                    self.mCrouchLength = full;
                const float rate = wanted < self.mCrouchLength ? settings.mCrouchLegs[1] : settings.mCrouchLegs[2];
                const float most = (rate > 0.0f ? rate : 1e4f) * dt * frame.mInverseUniformScale;
                self.mCrouchLength += std::clamp(wanted - self.mCrouchLength, -most, most);
            }
            else
                self.mCrouchLength = -1.0f;
            const bool crouchCap = self.mCrouchLength > 0.0f && legs[0]->mGeometry
                && self.mCrouchLength < legs[0]->mGeometry->mUpperOffset.Length() + legs[0]->mGeometry->mLowerOffset.Length() - 0.25f;
            float extend = 0.0f;
            {
                const auto& extendSetting = settings.mExtend;
                const auto& integralSetting = settings.mExtendIntegral;
                const JPH::RVec3 wanted = frame.worldPosition(drive[pelvis].mTranslation);
                // Measure real gravity sag past our own requested pelvis drop so
                // intentional crouches (sneak, combat stance, landing) do not wind up
                // leg extension and push planted feet through the floor.
                const float sag = static_cast<float>(wanted.GetZ() - physPelvis.GetZ()) - self.mPelvisDrop;
                self.mExtendIntegral = std::clamp(self.mExtendIntegral + integralSetting[0] * sag * dt, 0.0f, integralSetting[1]);
                // CROUCH-01: crouched, the body sits a little under the drive
                // pelvis by design and the integral wound up against it, pushing
                // planted feet into the floor wherever the cap did not bind (a
                // sideways clip's spread legs, a fresh landing) until one fell
                // through (3 of 15 sideways sneaks, both ankles at the floor for
                // 4 s). Without any extension the crouch walk sank 4-12 units
                // under the clip: the proportional part stays.
                if (crouchCap || input.mSneaking)
                    self.mExtendIntegral = 0.0f;
                extend = std::clamp(extendSetting[0] * sag + self.mExtendIntegral, 0.0f, extendSetting[1] + integralSetting[1]);
                extend *= (1.0f - 0.75f * fastSprint.mBlend);
            }
            for (std::size_t side = 0; side < 2; ++side)
            {
                const Foot& foot = self.mFeet[side];
                const FootfallLeg& leg = *legs[side];
                JPH::RVec3 goal = foot.mPin;
                JPH::Vec3 groundNormal = foot.mPinNormal; // mSlope: the ground the foot is tilted onto
                if (foot.mSwinging)
                {
                    const float t = std::clamp(foot.mPhase + settings.mLookAhead, 0.0f, 1.0f);
                    // Scoped recovery & fast-bound paw-back: finish horizontal travel
                    // slightly early (~phase 0.84 at 780+ u/s) so the last 3-4 ticks
                    // actively match the foot's ground-relative velocity to zero before touchdown.
                    // Fade out during sharp turns/cuts so turn arcs stay clean.
                    const float turnSuppress = 1.0f - std::clamp(std::max(turnIntensity, sharpCut) * 2.0f, 0.0f, 1.0f);
                    const float fastBoundPaw
                        = (moving && !foot.mTargetHeld && !foot.mStepDown && sideShare < 0.35f)
                        ? smoothstep((speed - 640.0f) / 260.0f) * (1.0f - std::max(hsRelBlend, fastSprint.mBlend)) * turnSuppress
                        : 0.0f;
                    const float pawFinish = 1.0f - 0.16f * fastBoundPaw;
                    output.mSwingPawFinish[side] = pawFinish;
                    const float finish = std::min(planarFinishOf(foot), pawFinish);
                    const float planar = finish < 1.0f ? std::clamp(t / std::clamp(finish, 0.4f, 1.0f), 0.0f, 1.0f) : t;
                    const auto sampleCurve = [](const std::array<float, 21>& curve, float phase) {
                        const float x = phase * 20.0f;
                        const std::size_t i = std::min<std::size_t>(static_cast<std::size_t>(x), 19);
                        return curve[i] + (curve[i + 1] - curve[i]) * (x - static_cast<float>(i));
                    };
                    const float baseEase = foot.mProgressCurve
                        ? sampleCurve(*foot.mProgressCurve, planar)
                        : planar * planar * planar * (10.0f + planar * (-15.0f + 6.0f * planar));
                    // At boosted speeds (> 360 u/s), drive the swinging leg briskly into
                    // front-side reach instead of lingering behind the fast-moving hip on a
                    // zero-end-velocity S-curve.
                    const float sprintEase = std::sin(0.5f * sPi * planar);
                    const float ease = baseEase + (sprintEase - baseEase) * (0.68f * highSpeed * (1.0f - sideShare));
                    float lift = foot.mLiftCurve ? sampleCurve(*foot.mLiftCurve, t) : foot.mLift * std::sin(sPi * t);
                    const float hsLiftShare = std::max(highSpeed, hsRelBlend);
                    if (hsLiftShare > 0.0f)
                    {
                        // Early-skewed heel-tuck / high knee-drive lift arc for long bounding strides.
                        const float liftU = std::pow(std::clamp(t, 0.0f, 1.0f), 1.0f - 0.18f * hsRelBlend);
                        const float hsLiftTarget = std::max(foot.mLift, (21.0f + 6.0f * hsRelBlend) * gait[1]);
                        lift = std::max(lift, hsLiftTarget * std::sin(sPi * liftU) * hsLiftShare);
                    }
                    float liftPhase = t;
                    const bool hsActive
                        = hsRelBlend > 0.0f && moving && !foot.mTargetHeld && !input.mStopping && !foot.mStepDown;
                    const bool sprintSwingActive = !hsActive && fastSprint.mBlend > 0.0f && moving && !foot.mTargetHeld
                        && !input.mStopping && !foot.mStepDown;
                    // Across the 360..460 u/s blend band foot.mTarget mixes world
                    // and hip-relative frames; keep the world-space swing goal and
                    // hip-relative swing goal in their own frames before blending.
                    const JPH::RVec3 worldTarget
                        = ((hsActive && hsRelBlend < 1.0f) || (sprintSwingActive && fastSprint.mBlend < 1.0f))
                        ? foot.mWorldTarget
                        : foot.mTarget;
                    goal = foot.mPin + (worldTarget - foot.mPin) * ease;
                    if (foot.mPathCurve)
                    {
                        const JPH::RVec3 hipWorld = physWorld(leg.mHip);
                        const float u = std::clamp(foot.mPhase + settings.mPathLead, 0.0f, 1.0f);
                        const float remaining = std::max(0.0f, 1.0f - foot.mPhase) * foot.mDuration;
                        const JPH::Vec3 hipNow = horizontal(JPH::Vec3(hipWorld));
                        float pathTheta = 0.0f;
                        const JPH::Vec3 pathArc = predictPelvisArc(remaining, pathTheta);
                        const JPH::Vec3 end = hipNow + pathArc + swingOffset(side, 1.0f, *foot.mPathCurve);
                        const JPH::Vec3 correction = horizontal(JPH::Vec3(worldTarget)) - end;
                        const JPH::Vec3 onPath = hipNow + swingOffset(side, u, *foot.mPathCurve)
                            + correction * smoothstep((u - 0.3f) / 0.7f) + foot.mPathStart * (1.0f - smoothstep(u / 0.4f));
                        const float settle = settings.mSettle;
                        float rest = settle > 0.0f ? smoothstep((u - (1.0f - settle)) / settle) : 0.0f;
                        if (fastBoundPaw > 0.0f)
                        {
                            const float pawRest = smoothstep((u - (pawFinish - 0.14f)) / 0.14f);
                            rest = std::max(rest, pawRest * fastBoundPaw);
                        }
                        const JPH::Vec3 at = onPath + (horizontal(JPH::Vec3(worldTarget)) - onPath) * rest;
                        goal = JPH::RVec3(at.GetX(), at.GetY(), goal.GetZ());
                        const float x = u * 20.0f;
                        const std::size_t i = std::min<std::size_t>(static_cast<std::size_t>(x), 19);
                        if (foot.mLiftCurve)
                        {
                            const auto& curve = *foot.mLiftCurve;
                            lift = curve[i] + (curve[i + 1] - curve[i]) * (x - static_cast<float>(i));
                        }
                        lift = std::max(lift, settings.mClearance * std::sin(sPi * u));
                        liftPhase = u;
                    }
                    if (hsActive)
                    {
                        const JPH::RVec3 hipNow = physWorld(leg.mHip);
                        const JPH::RVec3 hsTarget = highSpeedTouchWorld(side);
                        const JPH::Vec3 endRel = horizontal(JPH::Vec3(hsTarget - hipNow));
                        // Reconstruct lift-off offset in the current pelvis/travel frame so
                        // turning mid-swing at superhuman speeds rotates cleanly with the hips.
                        const JPH::Vec3 liftRelNow = travelDir * foot.mLiftAlong + pelvisBoundedLeft * foot.mLiftAcross;
                        // Smooth C1 bounding-sprint sweep with brisk front reach by u=0.80
                        // and active backward paw-back across u=0.82..1.0 so the foot lands
                        // already sweeping backward under the hip instead of skidding ahead.
                        const auto sprintSwingEase = [](float u) {
                            const float s = u * u * (3.0f - 2.0f * u);
                            const float drive = 0.24f * std::sin(sPi * u) * u;
                            return s + drive;
                        };
                        const auto sprintSwingRate = [](float u, float dur) {
                            const float safeDur = std::max(0.05f, dur);
                            const float ds = 6.0f * u * (1.0f - u);
                            const float ddrive
                                = 0.24f * (std::sin(sPi * u) + sPi * u * std::cos(sPi * u));
                            return (ds + ddrive) / safeDur;
                        };
                        const float hsU = std::clamp(planar, 0.0f, 1.0f);
                        const float hsEase = sprintSwingEase(hsU);
                        const JPH::Vec3 relNow = liftRelNow + (endRel - liftRelNow) * hsEase;
                        const JPH::RVec3 hsGoal(hipNow.GetX() + relNow.GetX(), hipNow.GetY() + relNow.GetY(), goal.GetZ());
                        goal = JPH::RVec3(goal.GetX() + (hsGoal.GetX() - goal.GetX()) * hsRelBlend,
                            goal.GetY() + (hsGoal.GetY() - goal.GetY()) * hsRelBlend, goal.GetZ());

                        // Analytical Galilean-invariant swing goal & velocity at current phase
                        // so PGC's swing spring tracks the hip-relative swing without headwind drag.
                        const float phaseU = std::clamp(foot.mPhase, 0.0f, 1.0f);
                        const float springEase = sprintSwingEase(phaseU);
                        const float springEaseRate = phaseU < 1.0f ? sprintSwingRate(phaseU, foot.mDuration) : 0.0f;
                        const JPH::Vec3 springRel = liftRelNow + (endRel - liftRelNow) * springEase;
                        output.mHighSpeedSwingGoal[side]
                            = JPH::RVec3(hipNow.GetX() + springRel.GetX(), hipNow.GetY() + springRel.GetY(), goal.GetZ());
                        output.mHighSpeedSwingRelativeVelocity[side] = (endRel - liftRelNow) * springEaseRate;
                    }
                    else if (sprintSwingActive)
                    {
                        const JPH::RVec3 hipNow = physWorld(leg.mHip);
                        const JPH::RVec3 sprintTarget = fastSprintTouchWorld(side);
                        const JPH::Vec3 endRel = horizontal(JPH::Vec3(sprintTarget - hipNow));
                        const float endAhead = endRel.Dot(travelDir);
                        const float endAcross = endRel.Dot(pelvisBoundedLeft);
                        const float pawScale
                            = (1.0f - 0.24f * uphillRun) * (1.0f - 0.45f * sharpCut) * (1.0f - 0.25f * turnIntensity);
                        const float pawBack = fastSprint.mPawBack * std::clamp(pawScale, 0.25f, 1.0f);
                        // Mild phase lead on IK so the physical foot finishes high-knee drive
                        // and paws down onto the floor cleanly at phase 1.00 without overshooting.
                        const float leadPhase = std::clamp(foot.mPhase + 0.05f, 0.0f, 1.0f);
                        const FastSprintSwingSample ikSample = fastSprintSwing(
                            leadPhase, foot.mLiftAlong, endAhead, pawBack, legReach, foot.mDuration);
                        const float latEase = smoothstep(leadPhase);
                        const float acrossNow = foot.mLiftAcross + (endAcross - foot.mLiftAcross) * latEase;
                        const JPH::Vec3 relNow = travelDir * ikSample.mAlong + pelvisBoundedLeft * acrossNow;
                        const JPH::RVec3 sprintGoal(
                            hipNow.GetX() + relNow.GetX(), hipNow.GetY() + relNow.GetY(), goal.GetZ());
                        const float sb = fastSprint.mBlend;
                        goal = JPH::RVec3(goal.GetX() + (sprintGoal.GetX() - goal.GetX()) * sb,
                            goal.GetY() + (sprintGoal.GetY() - goal.GetY()) * sb, goal.GetZ());
                        // Physical mid-swing toe-clearance floor: only while the physical
                        // foot is still passing under the hip (physAhead < 0.25 * legReach,
                        // phase 0.36..0.88), lift clear of the floor to stop boot stubbing;
                        // release completely once in front so paw-back drops cleanly to floor.
                        const float physAhead = horizontal(JPH::Vec3(physFeet[side] - hipNow)).Dot(travelDir);
                        const float clearUntil = 0.25f * legReach;
                        const float toeFloor = (foot.mPhase > 0.36f && foot.mPhase < 0.88f)
                            ? (0.26f * legReach) * smoothstep((foot.mPhase - 0.36f) / 0.08f)
                                * smoothstep((clearUntil - physAhead) / (0.18f * legReach))
                                * (1.0f - smoothstep((foot.mPhase - 0.72f) / 0.16f))
                            : 0.0f;
                        const float sprintLift = std::max(ikSample.mLift, toeFloor);
                        lift += (sprintLift - lift) * sb;
                        liftPhase = leadPhase;

                        const float phaseU = std::clamp(foot.mPhase, 0.0f, 1.0f);
                        const FastSprintSwingSample springSample
                            = fastSprintSwing(phaseU, foot.mLiftAlong, endAhead, pawBack, legReach, foot.mDuration);
                        const float springAcross = foot.mLiftAcross + (endAcross - foot.mLiftAcross) * smoothstep(phaseU);
                        const JPH::Vec3 springRel = travelDir * springSample.mAlong + pelvisBoundedLeft * springAcross;
                        output.mHighSpeedSwingGoal[side]
                            = JPH::RVec3(hipNow.GetX() + springRel.GetX(), hipNow.GetY() + springRel.GetY(), goal.GetZ());
                        output.mHighSpeedSwingRelativeVelocity[side] = travelDir * springSample.mAlongVelocity;
                    }
                    if (foot.mLiftFloor > 0.0f)
                        lift = std::max(lift, foot.mLiftFloor * std::sin(sPi * liftPhase));
                    // Mid-swing lateral shin clearance: only during active locomotion
                    // (never on idle settle or step-down), gently arc the swinging foot
                    // outward when passing close to the planted stance foot, and pass
                    // the gathering strafe ankle subtly forward past the support line.
                    if (moving && !foot.mStepDown)
                    {
                        if (sideShare > 0.25f)
                        {
                            const float pass = (side == strafeTrail ? 3.5f - 8.0f * crossover : -1.5f + 4.0f * crossover) * sideShare * std::sin(sPi * t);
                            goal += JPH::RVec3(pelvisBoundedForward * pass);
                        }
                        const JPH::RVec3 stance = physFeet[1 - side];
                        const float sign = side == 0 ? 1.0f : -1.0f;
                        // Keep the mid-swing foot trajectory from scissoring across the pelvis
                        // midline or planted stance leg during curves, sharp cuts, and diagonals.
                        const bool laggingLowSpeedPivot = pelvisForward.Dot(forward) < 0.8480481f && speed < 420.0f;
                        if (sideShare < 0.35f && crossover < 0.5f && !laggingLowSpeedPivot
                            && (diagShare > 0.05f || turnIntensity > 0.08f || sharpCut > 0.10f || speed > 360.0f))
                        {
                            const JPH::RVec3 swingRef = (turnIntensity > 0.08f && sharpCut <= 0.15f)
                                ? (physPelvis + JPH::RVec3(curveBankOffset))
                                : physPelvis;
                            const float pelvisSide = sign * JPH::Vec3(goal - swingRef).Dot(pelvisBoundedLeft);
                            const bool diagWalkSwing = diagShare > 0.05f && turnIntensity <= 0.08f && sharpCut <= 0.10f
                                && speed < 210.0f;
                            const float minMidline = (turnIntensity > 0.08f || sharpCut > 0.10f)
                                ? std::max(0.50f * footWidth, 4.5f)
                                : (diagWalkSwing ? (0.12f * footWidth) : (0.30f * footWidth));
                            if (pelvisSide < minMidline)
                                goal += JPH::RVec3(pelvisBoundedLeft * (sign * (minMidline - pelvisSide)));
                            const float longDist = std::abs(JPH::Vec3(goal - stance).Dot(pelvisBoundedForward));
                            if (diagShare > 0.05f || longDist < 32.0f)
                            {
                                const float swingAcross = sign * JPH::Vec3(goal - stance).Dot(pelvisBoundedLeft);
                                const float passWeight = 1.0f - smoothstep((longDist - 12.0f) / 18.0f);
                                const float minMidAcross = diagWalkSwing
                                    ? footWidth * (0.25f + 0.35f * passWeight)
                                    : (0.60f * footWidth);
                                if (swingAcross < minMidAcross)
                                    goal += JPH::RVec3(pelvisBoundedLeft * (sign * (minMidAcross - swingAcross)));
                            }
                            if (turnIntensity > 0.08f && sharpCut <= 0.15f)
                            {
                                const float maxTurnLat = footWidth + 11.0f;
                                const float latOut = sign * JPH::Vec3(goal - swingRef).Dot(pelvisBoundedLeft);
                                if (latOut > maxTurnLat)
                                    goal -= JPH::RVec3(pelvisBoundedLeft * (sign * (latOut - maxTurnLat)));
                            }
                        }
                        const float flatDist = horizontal(JPH::Vec3(goal - stance)).Length();
                        const float clearRadius = speed < 480.0f ? 14.0f : 11.0f;
                        if (flatDist < clearRadius)
                        {
                            const float arc = std::sin(sPi * t) * std::clamp((clearRadius - flatDist) / clearRadius, 0.0f, 1.0f);
                            const JPH::Vec3 outward = (side == 0) ? left : -left;
                            goal += JPH::RVec3(outward * ((speed < 480.0f ? 8.5f : 3.5f) * arc));
                            if (speed < 480.0f)
                                lift = std::max(lift, lift + 3.5f * arc);
                        }
                    }
                    // Publish the curved, midline-cleared swing goal for PGC's swing spring
                    // during high-speed turns/cuts so the spring follows the turn instead of
                    // pulling straight across the legs along a stale chord.
                    if (moving && sideShare < 0.35f && !foot.mTargetHeld && !foot.mStepDown)
                    {
                        const float turnBlend = speed > 240.0f ? std::max(turnIntensity, sharpCut) : 0.0f;
                        if (turnBlend > 0.01f)
                        {
                            output.mTurnSpringBlend = std::max(output.mTurnSpringBlend, turnBlend);
                            output.mTurnSwingGoal[side] = goal;
                            if (self.mPreviousTurnSwingGoal[side] && !output.mSwingStarted[side] && dt > 0.0f)
                            {
                                JPH::Vec3 v = horizontal(JPH::Vec3(goal - *self.mPreviousTurnSwingGoal[side])) / dt;
                                const float vCap = std::max(700.0f, speed * 2.2f);
                                if (v.Length() > vCap)
                                    v = v.Normalized() * vCap;
                                output.mTurnSwingVelocity[side] = v;
                            }
                            else
                                output.mTurnSwingVelocity[side] = pelvisVelocity;
                            self.mPreviousTurnSwingGoal[side] = goal;
                        }
                        else
                            self.mPreviousTurnSwingGoal[side].reset();
                    }
                    else
                        self.mPreviousTurnSwingGoal[side].reset();
                    const JPH::RVec3 probeRef
                        = (hsRelBlend > 0.1f || fastSprint.mBlend > 0.1f) ? physWorld(leg.mHip) : foot.mPin;
                    const auto ground = groundNear(goal, probeRef);
                    double groundZ = ground ? *ground : actorZ;
                    // Step up: act as a clearance FLOOR over discrete stair risers (and
                    // keep smooth uphill ramp swings at or above the pin-to-target chord)
                    // without stacking extra riser height underneath the full swing lift
                    // (which previously floated feet high over Balmora stone staircases).
                    std::optional<double> stepUpFloorZ;
                    if (settings.mStepUp > 0.0f && t > 0.08f)
                    {
                        const auto pinGround = groundNear(foot.mPin, probeRef);
                        const auto targetGround = groundNear(foot.mTarget, probeRef);
                        if (pinGround && targetGround && *targetGround > *pinGround + 2.0)
                        {
                            const double rise = *targetGround - *pinGround;
                            const double maxWallRise = running > 0.25f ? 92.0 : 48.0;
                            const double maxRise = running > 0.25f ? 68.0 : 28.0;
                            const double maxExtra = running > 0.25f ? 14.0 : 10.0;
                            if (rise <= maxWallRise)
                            {
                                const double chordZ = *pinGround + rise * static_cast<double>(ease);
                                groundZ = std::max(groundZ, chordZ);
                                // Discrete stair riser or sudden lip ahead: lift over the upper
                                // tread early and taper cleanly down onto it by t=0.95.
                                if (foot.mStair || (*targetGround - groundZ > 4.0))
                                {
                                    const double effRise = std::min(rise, maxRise);
                                    const float riseIn = smoothstep((t - 0.08f) / 0.36f);
                                    const float landOut = 1.0f - smoothstep((t - 0.72f) / 0.25f);
                                    const double extra = std::min(maxExtra, settings.mStepUp * effRise * std::sin(sPi * t));
                                    stepUpFloorZ = *targetGround + extra * static_cast<double>(riseIn * landOut);
                                }
                            }
                        }
                    }
                    // Step down: the sole stays over the highest ground under the
                    // foot's back (the nosing) plus a clearance, never above the
                    // step it left, until the release - a floor under the lift,
                    // not added to it (the reverted 2808791cab stacked both).
                    // WALK-02 slopes: the sole turns from the pin's ground to the
                    // landing's with the swing; uphill it lifts modestly higher so
                    // the toe clears without hoisting feet into hip-level floating.
                    if (slopeOn)
                    {
                        groundNormal = (foot.mPinNormal * (1.0f - ease) + foot.mTargetNormal * ease)
                                           .NormalizedOr(JPH::Vec3::sAxisZ());
                        if (foot.mTarget.GetZ() > foot.mPin.GetZ() + 2.0)
                        {
                            const float slopeLiftScale = std::min(
                                1.28f,
                                1.0f
                                    + settings.mSlope[2]
                                        * (1.0f - std::min(foot.mPinNormal.GetZ(), foot.mTargetNormal.GetZ())));
                            lift *= slopeLiftScale;
                        }
                    }
                    // _LIFT_LEFT (item 10): a foot still far from its landing clears
                    // the floor by a share of the way it has left.
                    if (settings.mLiftLeft[0] > 0.0f && foot.mPhase < 0.9f)
                    {
                        const float toGo = horizontal(JPH::Vec3(foot.mTarget - physFeet[side])).Length();
                        lift = std::max(lift, std::min(settings.mLiftLeft[1], settings.mLiftLeft[0] * toGo));
                    }
                    float raised = lift;
                    if (foot.mStepDown)
                    {
                        const JPH::Vec3 dir = foot.mSwingDir;
                        const float extent = 11.0f * std::abs(dir.Dot(forward)) + 5.0f * std::abs(dir.Dot(left));
                        if (const auto heel = groundNear(goal - JPH::RVec3(dir * extent), foot.mPin))
                        {
                            const float runShare = std::clamp((running - 0.25f) / 0.55f, 0.0f, 1.0f);
                            const double raise
                                = std::max(0.0, std::min(*heel, foot.mPinGround) + settings.mStair[4] - groundZ);
                            // Release the nosing hold earlier when running downhill
                            // so the lead foot drops cleanly onto the lower tread
                            // instead of hanging high out in front until phase 0.85.
                            const float releaseAt = settings.mStair[2] + (0.60f - settings.mStair[2]) * runShare;
                            const float hold = 1.0f - smoothstep((t - (releaseAt - 0.2f)) / 0.2f);
                            raised = std::max(lift, static_cast<float>(raise) * hold);
                        }
                    }
                    const double baseSwingZ = groundZ + restOn(groundNormal);
                    const JPH::RVec3 hipWorld = physWorld(leg.mHip);
                    const bool steepClimbStep = foot.mTarget.GetZ() > foot.mPin.GetZ() + 6.0 || uphillRun > 0.25f;
                    const double minClearanceAboveBase = steepClimbStep ? 4.5 : 4.0;
                    const double hipCeiling = hipWorld.GetZ() - (steepClimbStep ? 16.0 : 22.0);
                    const double maxSwingZ = std::max(baseSwingZ + minClearanceAboveBase, hipCeiling);
                    double wantedSwingZ = baseSwingZ + raised;
                    if (stepUpFloorZ)
                        wantedSwingZ = std::max(wantedSwingZ, *stepUpFloorZ + restOn(groundNormal));
                    goal.SetZ(std::min(wantedSwingZ, maxSwingZ));
                    const float startBlend = settings.mStartBlend * (1.0f - std::max(hsRelBlend, fastSprint.mBlend));
                    if (startBlend > 0.0f && foot.mPhase < startBlend)
                    {
                        const float b = std::clamp(foot.mPhase / startBlend, 0.0f, 1.0f);
                        goal = foot.mPin + (goal - foot.mPin) * (b * b * (3.0f - 2.0f * b));
                    }
                    if (leg.mGeometry && settings.mReach > 0.0f)
                    {
                        const float reach = settings.mReach * (leg.mGeometry->mUpperOffset.Length() + leg.mGeometry->mLowerOffset.Length());
                        const JPH::Vec3 fullOffset(goal - hipWorld);
                        if (steepClimbStep || sprintSwingActive)
                        {
                            const float max3D = (sprintSwingActive ? 0.985f : 0.97f) * reach;
                            const float len = fullOffset.Length();
                            if (len > max3D && len > 1e-4f)
                                goal = hipWorld + JPH::RVec3(fullOffset * (max3D / len));
                        }
                        else
                        {
                            const float dz = static_cast<float>(hipWorld.GetZ() - goal.GetZ());
                            const float across = std::sqrt(std::max(0.0f, reach * reach - dz * dz));
                            JPH::Vec3 offset = horizontal(fullOffset);
                            if (offset.Length() > across)
                            {
                                offset = offset.Normalized() * across;
                                goal = JPH::RVec3(hipWorld.GetX() + offset.GetX(), hipWorld.GetY() + offset.GetY(), goal.GetZ());
                            }
                        }
                    }
                }
                else
                    self.mFeet[side].mStanceTime += dt;
                // _MOTOR_LEAD (item 7): the swing goal where it will be when the
                // motors get there. Above 360 u/s, motor lead transitions smoothly
                // into Galilean-invariant hip-relative space (applied below on fromHip).
                const float worldLeadScale = foot.mSwinging ? (1.0f - std::max(hsRelBlend, fastSprint.mBlend)) : 1.0f;
                const float motorLead = (foot.mSwinging ? settings.mMotorLead[0] : settings.mMotorLead[1]) * worldLeadScale;
                const float maxMotorAhead = std::clamp(15.0f + (speed - 300.0f) * 0.11f, 15.0f, 52.0f);
                if (foot.mSwinging && motorLead > 0.0f && self.mPreviousGoal[side] && !output.mSwingStarted[side])
                {
                    JPH::Vec3 ahead = JPH::Vec3(goal - *self.mPreviousGoal[side]) * (motorLead / dt);
                    if (ahead.Length() > maxMotorAhead)
                        ahead = ahead.Normalized() * maxMotorAhead;
                    self.mPreviousGoal[side] = goal;
                    goal += JPH::RVec3(ahead);
                }
                else
                    self.mPreviousGoal[side] = foot.mSwinging ? std::optional<JPH::RVec3>(goal) : std::nullopt;
                self.mTraceGoal[side] = goal;
                const JPH::Vec3 goalModel = frame.modelPosition(goal);
                if (!std::isfinite(goalModel.GetX()) || !std::isfinite(goalModel.GetY()) || !std::isfinite(goalModel.GetZ()))
                    continue;
                if (self.mFootRotation[side])
                {
                    drive[leg.mFoot].mRotation = (footBase(drive[pelvis].mRotation) * *self.mFootRotation[side]).Normalized();
                    const JPH::Vec3 moveHoriz = speed > 15.0f ? (command / speed) : forward;
                    const float uphillSin
                        = slopeOn ? std::clamp(-groundNormal.Dot(moveHoriz), 0.0f, 0.85f) : 0.0f;
                    // WALK-02 slopes: the sole tilted onto the ground (a share of
                    // the slope, at most mSlope[1] degrees); uphill, blend toward
                    // full sole alignment (up to 38 deg) on planted stance & late
                    // landing only so feet plant flat on the hillside without
                    // hooking airborne trailing toes toward the shin mid-swing.
                    const float uphillStancePhase
                        = foot.mSwinging ? smoothstep((foot.mPhase - 0.72f) / 0.28f) : 1.0f;
                    if (slopeOn)
                    {
                        const float slope = std::acos(std::clamp(groundNormal.GetZ(), -1.0f, 1.0f));
                        const float uphillBlend = std::clamp(uphillSin * 1.65f, 0.0f, 1.0f) * uphillStancePhase;
                        const float maxSlopeDeg
                            = std::max(settings.mSlope[1], settings.mSlope[1] + (38.0f - settings.mSlope[1]) * uphillBlend);
                        const float baseShare = std::min(settings.mSlope[0], 1.0f);
                        const float slopeShare
                            = std::max(baseShare, baseShare + (0.94f - baseShare) * uphillBlend);
                        const float tilt = std::min(slope, maxSlopeDeg * sPi / 180.0f) * slopeShare;
                        const JPH::Vec3 axis = frame.modelVector(JPH::Vec3::sAxisZ().Cross(groundNormal));
                        if (tilt > 1e-3f && !axis.IsNearZero())
                            drive[leg.mFoot].mRotation
                                = (JPH::Quat::sRotation(axis.Normalized(), tilt) * drive[leg.mFoot].mRotation).Normalized();
                    }
                    const float along = speed > 1.0f ? command.Dot(forward) / speed : 0.0f;
                    const float fade = std::clamp((speed - 15.0f) / 45.0f, 0.0f, 1.0f);
                    float wanted = 0.0f;
                    if (settings.mFootPitch > 0.0f && self.mWalking && fade > 0.0f)
                    {
                        const bool swinging = foot.mSwinging;
                        const float rawStancePhase
                            = foot.mStanceDuration > 0.0f ? foot.mStanceTime / foot.mStanceDuration : 0.5f;
                        const float phase = swinging ? foot.mPhase : std::clamp(rawStancePhase, 0.0f, 1.0f);
                        const float walkPitch = footfallFootPitch(input.mArmed ? 2 : 0, swinging, phase);
                        const float runPitch = footfallFootPitch(1, swinging, phase);
                        wanted = (walkPitch + (runPitch - walkPitch) * running) * (swinging ? 1.0f : settings.mFootPitchStance)
                            * settings.mFootPitch * fade * along;
                        if (swinging)
                        {
                            wanted = std::clamp(wanted, -25.0f, 48.0f);
                            // Sprinter dorsiflexion ("toes up"): keep the swinging boot
                            // dorsiflexed through front-side drive so the toe clears the
                            // floor cleanly instead of stubbing at +48 deg plantarflexion.
                            if (fastSprint.mBlend > 0.0f)
                            {
                                const float sprintPitch = phase < 0.22f
                                    ? 18.0f * (1.0f - phase / 0.22f)
                                    : (-10.0f * (1.0f - smoothstep((phase - 0.85f) / 0.15f)));
                                wanted += (sprintPitch * settings.mFootPitch * fade * along - wanted) * fastSprint.mBlend;
                            }
                        }
                        else
                        {
                            // Keep planted feet naturally grounded (avoid extreme +60 deg
                            // tiptoe push-off, and flatten back to 0 if stance runs long).
                            const float overdueFade = rawStancePhase > 1.0f
                                ? std::clamp(1.0f - (rawStancePhase - 1.0f) / 0.35f, 0.0f, 1.0f)
                                : 1.0f;
                            wanted = std::clamp(wanted, -15.0f, 26.0f) * overdueFade;
                        }
                        // Suppress positive toe-down plantarflexion when planted or
                        // touching down uphill (uphillSin > 0) so feet land and push off
                        // flat on the slope while airborne swing legs keep natural extension.
                        if (uphillSin > 0.06f && uphillStancePhase > 0.01f)
                        {
                            if (wanted > 0.0f)
                                wanted *= std::clamp(1.0f - 1.55f * uphillSin * uphillStancePhase, 0.0f, 1.0f);
                            wanted -= 5.0f * uphillSin * uphillStancePhase * fade;
                        }
                        if (sideShare > 0.05f)
                        {
                            // Subtle ankle plantarflexion on push-off and dorsiflexion at
                            // mid-swing when strafing so feet articulate instead of skating flat.
                            const float sidePitch = swinging
                                ? (-5.5f * std::sin(sPi * phase) + 4.5f * (1.0f - phase))
                                : (6.5f * smoothstep((phase - 0.45f) / 0.55f));
                            wanted += sidePitch * sideShare * fade * (1.0f - std::abs(along));
                        }
                    }
                    float& degrees = self.mFootPitch[side];
                    degrees += std::clamp(wanted - degrees, -settings.mFootPitchRate * dt, settings.mFootPitchRate * dt);
                    if (std::abs(degrees) > 0.01f)
                    {
                        const JPH::Vec3 leftModel = frame.modelVector(left);
                        if (!leftModel.IsNearZero())
                            drive[leg.mFoot].mRotation
                                = (JPH::Quat::sRotation(leftModel.Normalized(), degrees * sPi / 180.0f) * drive[leg.mFoot].mRotation)
                                      .Normalized();
                    }
                    // Sideways toe turn-out + subtle ankle roll: open the lead foot (~14 deg)
                    // and gather foot (~4.5 deg) into the lateral travel direction, with a
                    // gentle swing/push-off ankle roll so boots don't skate like parallel skis.
                    float wantedSideYaw = 0.0f;
                    float wantedSideRoll = 0.0f;
                    if (self.mWalking && fade > 0.0f && sideShare > 0.02f)
                    {
                        const float baseTurnOut = (side == strafeLead ? 14.0f : 4.5f) * strafeSign;
                        wantedSideYaw = baseTurnOut * sideShare * fade;
                        if (foot.mSwinging)
                            wantedSideRoll = (side == strafeLead ? 5.0f : 3.5f) * std::sin(sPi * foot.mPhase) * sideShare * fade;
                        else if (side == strafeTrail && foot.mStanceDuration > 0.0f)
                        {
                            const float stPhase = std::clamp(foot.mStanceTime / foot.mStanceDuration, 0.0f, 1.2f);
                            wantedSideRoll = -4.0f * smoothstep((stPhase - 0.35f) / 0.65f) * sideShare * fade;
                        }
                    }
                    const float yawStep = 160.0f * dt;
                    const float rollStep = 140.0f * dt;
                    self.mFootSideYaw[side] += std::clamp(wantedSideYaw - self.mFootSideYaw[side], -yawStep, yawStep);
                    self.mFootSideRoll[side] += std::clamp(wantedSideRoll - self.mFootSideRoll[side], -rollStep, rollStep);
                    if (std::abs(self.mFootSideYaw[side]) > 0.02f)
                    {
                        drive[leg.mFoot].mRotation
                            = (JPH::Quat::sRotation(upModel, self.mFootSideYaw[side] * sPi / 180.0f) * drive[leg.mFoot].mRotation)
                                  .Normalized();
                    }
                    if (std::abs(self.mFootSideRoll[side]) > 0.02f)
                    {
                        const JPH::Vec3 strafeModel = frame.modelVector(strafeDir);
                        const JPH::Vec3 rollAxis = upModel.Cross(strafeModel);
                        if (!rollAxis.IsNearZero())
                            drive[leg.mFoot].mRotation
                                = (JPH::Quat::sRotation(rollAxis.Normalized(), self.mFootSideRoll[side] * sPi / 180.0f)
                                      * drive[leg.mFoot].mRotation)
                                      .Normalized();
                    }
                }
                auto& hipFiltered = self.mHip[side];
                hipFiltered = hipFiltered ? *hipFiltered + ((*phys)[leg.mHip].mTranslation - *hipFiltered) * smoothing
                                          : (*phys)[leg.mHip].mTranslation;
                const float relAnchorBlend = std::max(hsRelBlend, fastSprint.mBlend);
                const JPH::Vec3 hipAnchor
                    = *hipFiltered + ((*phys)[leg.mHip].mTranslation - *hipFiltered) * relAnchorBlend;
                JPH::Vec3 fromHip = goalModel - hipAnchor;
                if (foot.mSwinging && hsRelBlend > 0.0f)
                {
                    const float relLeadTime = std::max(settings.mMotorLead[0], 0.045f) * hsRelBlend;
                    if (relLeadTime > 0.0f && self.mPreviousRelGoal[side] && !output.mSwingStarted[side])
                    {
                        JPH::Vec3 relAhead = (fromHip - *self.mPreviousRelGoal[side]) * (relLeadTime / dt);
                        const float maxRelAhead = 22.0f;
                        if (relAhead.Length() > maxRelAhead)
                            relAhead = relAhead.Normalized() * maxRelAhead;
                        self.mPreviousRelGoal[side] = fromHip;
                        fromHip += relAhead;
                        if (leg.mGeometry && settings.mReach > 0.0f)
                        {
                            const float maxReach = 0.97f
                                * (leg.mGeometry->mUpperOffset.Length() + leg.mGeometry->mLowerOffset.Length());
                            if (fromHip.Length() > maxReach)
                                fromHip = fromHip.Normalized() * maxReach;
                        }
                    }
                    else
                        self.mPreviousRelGoal[side] = fromHip;
                }
                else
                    self.mPreviousRelGoal[side].reset();
                // _MOTOR_LEAD: from where the hip will be (clamped to maxMotorAhead so
                // boosted 500+ u/s runs never push swinging feet behind the hip).
                if (motorLead > 0.0f)
                {
                    JPH::Vec3 hipLeadWorld = horizontal(pelvisVelocity) * motorLead;
                    if (foot.mSwinging && hipLeadWorld.Length() > maxMotorAhead)
                        hipLeadWorld = hipLeadWorld.Normalized() * maxMotorAhead;
                    // On sloped terrain, include vertical hip ascent/descent in
                    // motor lead so uphill IK tracks the rising hip instead of
                    // folding the knee up by vz * motorLead (~14 u on 35 deg hills).
                    if (slopeOn && std::abs(pelvisVelocity.GetZ()) > 15.0f)
                        hipLeadWorld.SetZ(std::clamp(pelvisVelocity.GetZ() * motorLead, -14.0f, 20.0f));
                    fromHip -= frame.modelVector(hipLeadWorld);
                }
                if (!foot.mSwinging)
                    fromHip -= upModel * extend;
                const auto& geometry = leg.mGeometry;
                float stanceKneeScale = settings.mStanceKnee + (settings.mRunStanceKnee - settings.mStanceKnee) * running;
                if (input.mArmed && !input.mSneaking && settings.mArmedStanceKnee > 0.0f)
                    stanceKneeScale = std::max(stanceKneeScale, settings.mArmedStanceKnee);
                // Release stance-knee shortening on trailing push-off (level & uphill)
                // so a planted leg pushing off behind the pelvis extends down onto the
                // floor instead of folding up and yanking the boot off the ground.
                float pushOffRelease = 0.0f;
                if (!foot.mSwinging && moving && !input.mSneaking)
                {
                    const float behindHip = -horizontal(JPH::Vec3(foot.mPin - physPelvis)).Dot(travelDir);
                    const float levelRelease = (speed < 480.0f && fastSprint.mBlend <= 0.05f)
                        ? std::clamp((behindHip - 6.0f) / 18.0f, 0.0f, 1.0f)
                        : 0.0f;
                    const float uphillRelease
                        = uphillRun > 0.05f ? std::clamp((behindHip - 2.0f) / 16.0f, 0.0f, 1.0f) * uphillRun : 0.0f;
                    pushOffRelease = std::max(levelRelease, uphillRelease);
                    stanceKneeScale *= (1.0f - 0.85f * pushOffRelease);
                }
                // Never shorten a stance leg while its foot is off the floor: bending
                // the knee via Law of Cosines when the boot isn't in ground contact
                // physically pulls the pinned foot upward into folded-knee levitation.
                const double footAbovePin = physFeet[side].GetZ() - foot.mPin.GetZ();
                const bool stanceNoContact = !foot.mSwinging && speed < 480.0f && fastSprint.mBlend <= 0.05f
                    && ((input.mFootContact && !(*input.mFootContact)[side] && footAbovePin > 1.5)
                        || footAbovePin > 5.0);
                const bool footInAir = stanceNoContact
                    || (settings.mStanceKneeAir[0] > 0.0f && foot.mStanceTime >= settings.mStanceKneeAir[1]
                        && running > 0.5f && std::abs(foot.mPin.GetZ() - self.mFeet[1 - side].mPin.GetZ()) < 2.0
                        && footAbovePin > settings.mStanceKneeAir[0]);
                if (footInAir && trace)
                {
                    std::ostringstream line;
                    line << std::fixed << std::setprecision(2) << "RAGDOLL_FOOTFALL_KNEE_AIR side=" << side
                         << " t=" << foot.mStanceTime << " up=" << footAbovePin;
                    trace(line.str());
                }
                if (!foot.mSwinging && fastSprint.mBlend > 0.0f && moving)
                    stanceKneeScale *= (1.0f - 0.90f * fastSprint.mBlend);
                if (!foot.mSwinging && foot.mStanceKnee && geometry && moving && stanceKneeScale > 0.0f && !footInAir)
                {
                    const float phase = std::clamp(foot.mStanceTime / foot.mStanceDuration, 0.0f, 1.0f);
                    const float x = phase * 20.0f;
                    const std::size_t i = std::min<std::size_t>(static_cast<std::size_t>(x), 19);
                    const auto& curve = *foot.mStanceKnee;
                    float kneeDeg = (curve[i] + (curve[i + 1] - curve[i]) * (x - static_cast<float>(i))) * stanceKneeScale;
                    if (input.mSneaking)
                        kneeDeg = std::min(kneeDeg, 68.0f);
                    const float knee = kneeDeg * sPi / 180.0f;
                    const float a = geometry->mUpperOffset.Length();
                    const float b = geometry->mLowerOffset.Length();
                    const float length = std::sqrt(a * a + b * b + 2.0f * a * b * std::cos(knee));
                    if (fromHip.Length() > length)
                        fromHip = fromHip.Normalized() * length;
                }
                float extraKneeDeg = (std::isfinite(input.mExtraKnee) && input.mExtraKnee > 0.0f) ? input.mExtraKnee : 0.0f;
                if (pushOffRelease > 0.0f)
                    extraKneeDeg *= (1.0f - 0.85f * pushOffRelease);
                if (!foot.mSwinging && moving && sideShare > 0.05f && !input.mSneaking)
                {
                    const float stPhase = foot.mStanceDuration > 0.0f
                        ? std::clamp(foot.mStanceTime / foot.mStanceDuration, 0.0f, 1.0f)
                        : 0.5f;
                    const float sideKneeDeg = (16.0f + 6.0f * std::sin(sPi * stPhase) + 6.0f * running) * sideShare;
                    extraKneeDeg = std::max(extraKneeDeg, sideKneeDeg);
                }
                if (!foot.mSwinging && geometry && !footInAir && extraKneeDeg > 0.0f)
                {
                    const float maxKneeDeg = input.mSneaking ? 120.0f : (extraKneeDeg > 100.0f ? 116.0f : 100.0f);
                    const float knee = std::min(extraKneeDeg, maxKneeDeg) * sPi / 180.0f;
                    const float a = geometry->mUpperOffset.Length();
                    const float b = geometry->mLowerOffset.Length();
                    const float length = std::sqrt(a * a + b * b + 2.0f * a * b * std::cos(knee));
                    if (fromHip.Length() > length)
                        fromHip = fromHip.Normalized() * length;
                }
                if (crouchCap && !foot.mSwinging && !footInAir && fromHip.Length() > self.mCrouchLength)
                    fromHip = fromHip.Normalized() * self.mCrouchLength;
                const JPH::Vec3 hip = drive[leg.mHip].mTranslation;
                JPH::Vec3 held = fromHip;
                if (helperCommand.mStanceHoldsPelvis && !foot.mSwinging && !helperCommand.mPelvisLean.IsNearZero())
                {
                    // Legs posed for a pelvis turned by the lean: the leg vectors
                    // turn the other way in the pelvis frame.
                    const JPH::Vec3 axis = frame.modelVector(helperCommand.mPelvisLean);
                    const float angle = axis.Length();
                    if (angle > 1e-5f)
                        held = JPH::Quat::sRotation(axis / angle, -angle) * fromHip;
                }
                const JPH::Vec3 target
                    = hip + ((helperCommand.mStanceHoldsPelvis && !foot.mSwinging) ? held : physToDrive * fromHip);
                // Track each knee forward and slightly outward over the toes
                // (left leg = -right, right leg = +right) so wide combat stances
                // never cave inward into knock-knees, and turn knees outward into
                // lateral travel over the turned-out toes during strafes.
                const JPH::Vec3 rightWorld = strideForward.Cross(JPH::Vec3::sAxisZ()).NormalizedOr(JPH::Vec3::sAxisX());
                const float outwardSign = (side == 0) ? -1.0f : 1.0f;
                const float kneeOut = 0.06f + 0.10f * sharpCut;
                const float sideKneeTurn = (side == strafeLead ? 0.38f : 0.14f) * sideShare;
                const JPH::Vec3 kneeWorld
                    = (strideForward + rightWorld * (outwardSign * kneeOut) + strafeDir * sideKneeTurn)
                          .NormalizedOr(strideForward);
                const JPH::Vec3 facing = frame.modelVector(kneeWorld);
                TwoBoneLegTargetInput legInput;
                legInput.mHipBodyIndex = leg.mHip;
                legInput.mKneeBodyIndex = leg.mKnee;
                legInput.mFootBodyIndex = leg.mFoot;
                legInput.mTargetFootPosition = target;
                legInput.mPreferredBendDirection = facing.NormalizedOr(JPH::Vec3::sAxisY());
                legInput.mHingeGeometry = leg.mGeometry;
                if (!applyTwoBoneLegTarget(std::span<Transform>(drive), legInput))
                    continue;
                (foot.mSwinging ? self.mSwinging : self.mPinned)[side] = true;
                float feed = 1.0f;
                if (foot.mSwinging)
                {
                    const float hsOrSprint = std::max(highSpeed, 0.75f * fastSprint.mBlend);
                    const float lateStart = 0.5f + 0.30f * hsOrSprint;
                    const float late = std::clamp((foot.mPhase - lateStart) / (0.4f - 0.18f * hsOrSprint), 0.0f, 1.0f);
                    const float extremeShare = smoothstep((speed - 650.0f) / 850.0f);
                    const float baseFeed
                        = settings.mSwingFeedForward * (1.0f - 0.80f * fastSprint.mBlend) + 0.35f * highSpeed
                        + 0.25f * extremeShare * (1.0f - fastSprint.mBlend);
                    const float earlySprintSuppress
                        = 1.0f - fastSprint.mBlend * (1.0f - smoothstep((foot.mPhase - 0.18f) / 0.16f));
                    feed = baseFeed * earlySprintSuppress * (1.0f - late * late * (3.0f - 2.0f * late));
                }
                for (const std::size_t body : { leg.mHip, leg.mKnee, leg.mFoot })
                {
                    sampleVelocity(body);
                    output.mAngularVelocity[body] *= feed;
                }
            }
        }

        void applyTorsoLeanAndTrace()
        {
            // Torso lean toward a natural walk or run lean.
            {
                const auto& leanSetting = settings.mLean;
                float wanted = 0.0f;
                float wantedSideLean = 0.0f;
                float wantedSideTwist = 0.0f;
                const JPH::Vec3 upVec = frame.modelVector(JPH::Vec3::sAxisZ());
                const JPH::Vec3 fwdVec = frame.modelVector(forward);
                const JPH::Vec3 leftVec = frame.modelVector(left);
                // CROUCH-01: sneaking keeps the clip's hunch (the walk lean took
                // up to 10 deg off it).
                const bool keepHunch = input.mSneaking && settings.mCrouchLegs[0] > 0.0f && settings.mCrouchLegs[3] > 0.0f;
                const bool turnBankActive = moving && speed > 180.0f && sideShare < 0.35f
                    && (turnIntensity > 0.05f || sharpCut > 0.08f || std::abs(self.mTurnBank) > 0.1f);
                const bool leanable = moving && !keepHunch && !input.mSpine.empty()
                    && (leanSetting[0] != 0.0f || leanSetting[1] != 0.0f || sideShare > 0.05f || turnBankActive);
                float wantedTurnBank = 0.0f;
                if (leanable)
                {
                    const JPH::Vec3 torso = drive[input.mSpine.back()].mTranslation - drive[pelvis].mTranslation;
                    if (leanSetting[0] != 0.0f || leanSetting[1] != 0.0f)
                    {
                        const float pitch
                            = std::atan2(torso.Dot(fwdVec.Normalized()), torso.Dot(upVec.Normalized())) * 180.0f / sPi;
                        const float ahead = speed > 1e-3f ? command.Dot(forward) / speed : 1.0f;
                        float runLean = leanSetting[1];
                        if (fastSprint.mBlend > 0.0f && ahead > 0.2f)
                            runLean += (fastSprint.mLeanDegrees - runLean) * fastSprint.mBlend;
                        const float desired = runWeight * runLean
                            + (1.0f - runWeight) * leanSetting[0] * (ahead > 0.0f ? ahead : -0.6f * ahead);
                        const float leanCap = 10.0f + 16.0f * fastSprint.mBlend;
                        wanted = std::clamp(desired - pitch, -10.0f, leanCap);
                    }
                    if (sideShare > 0.05f)
                    {
                        // Keep the upper torso poised and upright over the hips during
                        // sideways steps (countering clip side-tilt at walk, leaning
                        // ~3 deg athletically into fast run-strafes, and subtly keeping
                        // shoulders squared to the camera/opponent).
                        const float currentLatTilt
                            = std::atan2(torso.Dot(leftVec.Normalized()), torso.Dot(upVec.Normalized())) * 180.0f / sPi;
                        const float stepSway = 1.2f * std::sin(2.0f * sPi * self.mClock);
                        const float desiredLatTilt
                            = ((3.2f * running + 0.8f * (1.0f - running)) * strafeSign + stepSway) * sideShare;
                        wantedSideLean = std::clamp(desiredLatTilt - currentLatTilt, -7.5f, 7.5f) * sideShare;
                        wantedSideTwist = (-4.0f * strafeSign + 2.0f * std::sin(2.0f * sPi * self.mClock)) * sideShare;
                    }
                    if (turnBankActive)
                    {
                        // Bank upper torso athletically into fast curves & sharp cuts
                        // (centripetal lean capped gently at 12 deg so head tilt stays poised).
                        const float gravity = 9.81f * sUnitsPerMetre;
                        const float latAccel = self.mTurnAcceleration.Dot(left);
                        const float bankDeg = std::atan2(latAccel, gravity) * (180.0f / sPi) * 0.72f;
                        const float bankWeight = std::clamp(std::max(turnIntensity, sharpCut), 0.0f, 1.0f) * (1.0f - sideShare);
                        wantedTurnBank = std::clamp(bankDeg, -25.0f, 25.0f) * bankWeight;
                    }
                }
                self.mLean += (wanted - self.mLean) * std::clamp(dt * 4.0f, 0.0f, 1.0f);
                self.mSideLean += (wantedSideLean - self.mSideLean) * std::clamp(dt * 6.0f, 0.0f, 1.0f);
                self.mSideTwist += (wantedSideTwist - self.mSideTwist) * std::clamp(dt * 6.0f, 0.0f, 1.0f);
                self.mTurnBank += (wantedTurnBank - self.mTurnBank) * std::clamp(dt * 7.0f, 0.0f, 1.0f);
                const float totalSideLean = self.mSideLean + self.mTurnBank;
                if (leanable && (std::abs(self.mLean) > 0.05f || std::abs(totalSideLean) > 0.05f || std::abs(self.mSideTwist) > 0.05f))
                {
                    bool valid = true;
                    for (std::size_t index : input.mSpine)
                        valid = valid && index < drive.size();
                    if (valid)
                    {
                        JPH::Quat full = JPH::Quat::sRotation(leftVec.Normalized(), self.mLean * sPi / 180.0f);
                        if (std::abs(totalSideLean) > 0.05f)
                        {
                            const JPH::Vec3 sideAxis = upVec.Normalized().Cross(leftVec.Normalized());
                            if (!sideAxis.IsNearZero())
                                full = (JPH::Quat::sRotation(sideAxis.Normalized(), totalSideLean * sPi / 180.0f) * full)
                                           .Normalized();
                        }
                        if (std::abs(self.mSideTwist) > 0.05f)
                            full = (JPH::Quat::sRotation(upVec.Normalized(), self.mSideTwist * sPi / 180.0f) * full).Normalized();
                        const JPH::Vec3 pivot = drive[input.mSpine.front()].mTranslation;
                        const std::size_t count = input.mSpine.size();
                        for (std::size_t k = 0; k < count; ++k)
                        {
                            const JPH::Quat q
                                = JPH::Quat::sIdentity().SLERP(full, static_cast<float>(k + 1) / static_cast<float>(count));
                            auto& transform = drive[input.mSpine[k]];
                            transform.mTranslation = pivot + q * (transform.mTranslation - pivot);
                            transform.mRotation = (q * transform.mRotation).Normalized();
                        }
                        for (const auto& [index, isHead] : input.mChestCarried)
                        {
                            if (!isHead || index >= drive.size())
                                continue;
                            auto& transform = drive[index];
                            transform.mTranslation = pivot + full * (transform.mTranslation - pivot);
                        }
                    }
                }
            }
            if (trace)
                for (std::size_t side = 0; side < 2; ++side)
                {
                    const auto& foot = self.mFeet[side];
                    std::ostringstream line;
                    line << std::fixed << std::setprecision(1) << "RAGDOLL_FOOTFALL side=" << side << " swing=" << foot.mSwinging
                         << " phase=" << foot.mPhase << " foot=" << physFeet[side].GetX() << "," << physFeet[side].GetY() << ","
                         << physFeet[side].GetZ() << " pin=" << foot.mPin.GetX() << "," << foot.mPin.GetY() << ","
                         << foot.mPin.GetZ() << " target=" << foot.mTarget.GetX() << "," << foot.mTarget.GetY() << ","
                         << foot.mTarget.GetZ() << " goal=" << self.mTraceGoal[side].GetX() << ","
                         << self.mTraceGoal[side].GetY() << "," << self.mTraceGoal[side].GetZ() << " pelvis=" << physPelvis.GetX()
                         << "," << physPelvis.GetY() << " speed=" << speed << " period=" << period << std::setprecision(2)
                         << " ref=" << referenceWeight << " duty=" << duty << " swingT=" << foot.mDuration
                         << " drop=" << self.mPelvisDrop << " lead=" << self.mDebug[0] << " vcorr=" << self.mDebug[1] << " width=" << self.mDebug[2]
                         << " yaw=" << input.mYaw << std::setprecision(3) << " clock=" << self.mClock
                         << std::setprecision(4) << " cmd="
                         << input.mCommandVelocity.GetX() << "," << input.mCommandVelocity.GetY();
                    trace(line.str());
                }
            if (settings.mObserveMotorFootGoal)
                for (std::size_t side = 0; side < 2; ++side)
                {
                    if (!self.mSwinging[side] && !self.mPinned[side])
                    {
                        self.mPreviousMotorFootGoal[side].reset();
                        continue;
                    }
                    const auto footIndex = legs[side]->mFoot;
                    const auto rotation = ((*phys)[pelvis].mRotation * drive[pelvis].mRotation.Conjugated()).Normalized();
                    const auto target = frame.worldPosition(
                        (*phys)[pelvis].mTranslation + rotation * (drive[footIndex].mTranslation - drive[pelvis].mTranslation));
                    output.mMotorFootGoal[side] = target;
                    if (self.mSwinging[side] && self.mPreviousMotorFootGoal[side] && !output.mSwingStarted[side] && dt > 0.0f)
                        output.mMotorFootVelocity[side] = JPH::Vec3(target - *self.mPreviousMotorFootGoal[side]) / dt;
                    if (self.mSwinging[side])
                        self.mPreviousMotorFootGoal[side] = target;
                    else
                        self.mPreviousMotorFootGoal[side].reset();
                }
            output.mPinned = self.mPinned;
            output.mSwinging = self.mSwinging;
            output.mHighSpeedRelativeBlend = hsRelBlend;
            output.mFastSprintBlend = fastSprint.mBlend;
            output.mGroundedFastSprint = fastSprint.mGroundedStance && fastSprint.mBlend > 0.5f;
            for (std::size_t side = 0; side < 2; ++side)
            {
                if (legs[side]->mKnee < phys->size() && legs[side]->mHip < phys->size())
                {
                    const JPH::Vec3 thighVec = JPH::Vec3(physWorld(legs[side]->mKnee) - physWorld(legs[side]->mHip));
                    output.mThighForwardRad[side] = std::atan2(thighVec.Dot(travelDir), -thighVec.GetZ());
                }
                else
                    output.mThighForwardRad[side] = 0.0f;
                output.mFastSprintTorqueScale[side]
                    = fastSprintMotorTorqueScale(speed, self.mSwinging[side], fastSprint.mBlend, legReach);
            }
        }
    };

    void FootfallController::step(const FootfallInput& input, RagdollPose& drivePose, FootfallOutput& output)
    {
        StepWork work(*this, input, drivePose, output);
        if (!work.prepareFrame())
            return;
        work.selectGaitParameters();
        work.advanceSwings();
        work.applyHelperCommandAndSideStairs();
        work.stepGaitClock();
        work.applyPelvisDropAndLegSprings();
        work.solveAndDriveLegs();
        work.applyTorsoLeanAndTrace();
    }
}
