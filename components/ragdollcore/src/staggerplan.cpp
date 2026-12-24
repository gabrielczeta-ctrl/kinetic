#include <ragdollcore/staggerplan.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace RagdollCore
{
    bool StaggerPlan::hardFlinch(const StaggerStart& start, const StaggerSettings& s)
    {
        return start.mTier == ReactionTier::Flinch && !start.mHeldBlock && s.mHardFlinchDv > 0.0f
            && start.mDv >= s.mHardFlinchDv;
    }

    bool StaggerPlan::gaitCarries(const StaggerStart& start, const StaggerSettings& s)
    {
        return s.mEnabled && start.mTier == ReactionTier::Flinch && !hardFlinch(start, s) && start.mDv >= s.mFlinchDv
            && s.mFlinchRunSpeed > 0.0f && start.mTravelSpeed > s.mFlinchRunSpeed;
    }

    int StaggerPlan::stepsFor(const StaggerStart& start, const StaggerSettings& s)
    {
        if (!s.mEnabled || !(start.mDv > 0.0f))
            return 0;
        int steps = 0;
        switch (start.mTier)
        {
            case ReactionTier::Absorb:
                return 0;
            case ReactionTier::Flinch:
                // A hard flinch steps like a stagger (round 2, item D).
                if (hardFlinch(start, s))
                {
                    steps = 2 + (start.mDv >= s.mStaggerDv[1] ? 1 : 0) + (start.mDv >= s.mStaggerDv[2] ? 1 : 0);
                    break;
                }
                if (gaitCarries(start, s))
                    return 0;
                return start.mDv >= s.mFlinchDv ? 1 : 0;
            case ReactionTier::Stagger:
            case ReactionTier::Down:
                steps = 2 + (start.mDv >= s.mStaggerDv[1] ? 1 : 0) + (start.mDv >= s.mStaggerDv[2] ? 1 : 0);
                break;
        }
        if (start.mDv >= s.mHeavyDv)
            ++steps;
        // A tired body staggers further; a skilled one recovers sooner.
        if (start.mFatigue < 0.3f)
            ++steps;
        if (start.mSkill > 0.7f)
            --steps;
        return std::clamp(steps, 1, 5);
    }

    int StaggerPlan::budgetFor(const StaggerStart& start, const StaggerSettings& s)
    {
        if (!s.mGiveUp || start.mAgility < 0.0f)
            return std::max(1, s.mStepBudget);
        int budget = std::min(2 + static_cast<int>(start.mAgility / 25.0f), std::max(2, s.mStepBudget));
        if (start.mFatigue < 0.3f)
            --budget;
        if (start.mHealth < 0.4f)
            --budget;
        return std::max(1, budget);
    }

    namespace
    {
        // Horizontal distance from p to the segment a-b.
        float segmentDistance(JPH::Vec3 p, JPH::Vec3 a, JPH::Vec3 b)
        {
            const JPH::Vec3 ab = b - a;
            const float l = ab.LengthSq();
            const float t = l > 1e-6f ? std::clamp((p - a).Dot(ab) / l, 0.0f, 1.0f) : 0.0f;
            return (p - (a + ab * t)).Length();
        }
        JPH::Vec3 flat(JPH::RVec3Arg v)
        {
            return JPH::Vec3(static_cast<float>(v.GetX()), static_cast<float>(v.GetY()), 0.0f);
        }
        // -1..1 from a seed and a salt (a 32-bit integer hash).
        float jitter(std::uint32_t seed, std::uint32_t salt)
        {
            std::uint32_t h = seed * 0x9E3779B1u + salt * 0x85EBCA77u;
            h ^= h >> 16;
            h *= 0x7FEB352Du;
            h ^= h >> 15;
            h *= 0x846CA68Bu;
            h ^= h >> 16;
            return static_cast<float>(h & 0xFFFFu) / 32767.5f - 1.0f;
        }
    }

    bool StaggerPlan::begin(const StaggerStart& start, const StaggerSettings& settings)
    {
        int steps = stepsFor(start, settings);
        // Chained only from a stagger or harder (or a chained plan already
        // running); the count is then only the budget, the capture point
        // decides.
        const bool heavy = start.mTier == ReactionTier::Stagger || start.mTier == ReactionTier::Down
            || hardFlinch(start, settings);
        StaggerSettings own = settings;
        own.mChain = settings.mChain && (heavy || (mActive && mSettings.mChain));
        if (steps > 0 && own.mChain)
            steps = budgetFor(start, own);
        if (steps <= 0)
            return false;
        // A blow during a chained stagger: a couple more steps, not a new budget.
        if (mActive && mSettings.mChain && own.mChain)
            steps = std::min(steps, mStepsLeft + std::max(0, own.mExtraSteps));
        if (!(mActive && settings.mNoRestart))
            mSettings = own;
        const float l = std::hypot(start.mDirection.GetX(), start.mDirection.GetY());
        const JPH::Vec3 direction = l > 1e-4f ? JPH::Vec3(start.mDirection.GetX() / l, start.mDirection.GetY() / l, 0.0f)
                                              : JPH::Vec3::sAxisY();
        const float length = std::clamp(start.mDv * settings.mStepPerDv, settings.mMinimumStep, settings.mMaximumStep);
        if (mActive && settings.mNoRestart)
        {
            // B4: the merged blow only lends its push; the steps, the way and
            // the clock run on (raise() acts on the poise debt).
            mTravelSpeed = std::max(mTravelSpeed, start.mTravelSpeed);
            mPushDv = std::max(mPushDv, start.mDv);
            return true;
        }
        if (mActive)
        {
            // A blow during a stagger: more steps, the new way.
            mStepsLeft = std::max(mStepsLeft, steps);
            // The time limit runs from now: only the steps still to take
            // count (the taken ones gave 0.45 s each to a single last step).
            mPlannedSteps = mStepsLeft;
            mStepLength = std::max(mStepLength, length);
            mDirection = (mDirection + direction).NormalizedOr(direction);
            mAge = 0.0f;
            mTravelSpeed = std::max(mTravelSpeed, start.mTravelSpeed);
            mPushDv = std::max(mPushDv, start.mDv);
            return true;
        }
        mTravelSpeed = start.mTravelSpeed;
        mPushDv = start.mDv;
        mRecoveryLeft = std::max(0, settings.mRecoverySteps);
        mRecoveryTaken = 0;
        mLastLead = 0.0f;
        mSeed = start.mSeed;
        mActive = true;
        mStepsLeft = steps;
        mPlannedSteps = steps;
        mStepsTaken = 0;
        mGaveUp = nullptr;
        mEndReason = nullptr;
        mDebtDown = false;
        mMaximumLean = 0.0f;
        mStepLength = length;
        mDirection = direction;
        mAge = 0.0f;
        mSinceLanding = 1.0f;
        mWasSwinging = false;
        mSideways = false;
        mLastFoot.reset();
        const float f = std::hypot(start.mFacing.GetX(), start.mFacing.GetY());
        mFacing = f > 1e-4f ? JPH::Vec3(start.mFacing.GetX() / f, start.mFacing.GetY() / f, 0.0f) : JPH::Vec3::sZero();
        return true;
    }

    bool StaggerPlan::raise(PoiseDebtAction action, const StaggerStart& start, const StaggerSettings& settings)
    {
        if (!mActive)
            return false;
        switch (action)
        {
            case PoiseDebtAction::Stagger:
            {
                StaggerSettings own = settings;
                own.mChain = settings.mChain;
                own.mNoRestart = mSettings.mNoRestart;
                StaggerStart harder = start;
                harder.mTier = ReactionTier::Stagger;
                const int budget = own.mChain ? budgetFor(harder, own) : std::max(1, stepsFor(harder, own));
                mSettings = own;
                mStepsLeft = std::max(mStepsLeft + 1, budget - mStepsTaken);
                mPlannedSteps = mStepsTaken + mStepsLeft;
                return true;
            }
            case PoiseDebtAction::AddStep:
                ++mStepsLeft;
                ++mPlannedSteps;
                return true;
            case PoiseDebtAction::Down:
                mDebtDown = true;
                mStepsLeft = 0;
                return true;
            default:
                return false;
        }
    }

    PoiseDebtResult mergePoiseDebt(
        float debt, float share, bool staggerPlan, bool underLimit, bool outOfSteps, const PoiseDebtSettings& settings)
    {
        PoiseDebtResult r;
        r.mDebt = std::max(0.0f, debt) + (std::isfinite(share) ? std::max(0.0f, share) : 0.0f);
        if (!(settings.mLine > 0.0f) || r.mDebt < settings.mLine)
            return r;
        const PoiseDebtAction action = !staggerPlan ? PoiseDebtAction::Stagger
            : underLimit                             ? PoiseDebtAction::AddStep
            : outOfSteps                             ? PoiseDebtAction::Down
                                                     : PoiseDebtAction::None;
        if (action == PoiseDebtAction::None)
            return r; // steps still to take at the limit: the debt waits
        r.mDebt -= settings.mLine;
        r.mAction = action;
        return r;
    }

    float decayPoiseDebt(float debt, float dt, bool settled, const PoiseDebtSettings& settings)
    {
        if (!settled || !(dt > 0.0f))
            return std::max(0.0f, debt);
        return std::max(0.0f, debt - std::max(0.0f, settings.mDecay) * dt);
    }

    void parseStaggerStepNeed(const char* text, StaggerSettings& settings)
    {
        if (text == nullptr)
            return;
        float values[2] = { 0.0f, settings.mNeedSpeed };
        const int read = std::sscanf(text, "%f,%f", &values[0], &values[1]);
        if (read < 1 || !std::isfinite(values[0]) || !(values[0] > 0.0f))
            return;
        settings.mNeedMargin = values[0];
        if (read >= 2 && std::isfinite(values[1]) && values[1] > 0.0f)
            settings.mNeedSpeed = values[1];
    }

    bool staggerStepNeeded(float captureOff, float speed, const StaggerSettings& settings)
    {
        if (!(settings.mNeedMargin > 0.0f))
            return true;
        return !(captureOff <= settings.mNeedMargin) || !(speed <= settings.mNeedSpeed);
    }

    const char* poiseDebtActionName(PoiseDebtAction action)
    {
        switch (action)
        {
            case PoiseDebtAction::Stagger: return "stagger";
            case PoiseDebtAction::AddStep: return "add_step";
            case PoiseDebtAction::Down: return "down";
            default: return "none";
        }
    }

    StaggerHoldSettings parseStaggerHold(const char* text)
    {
        StaggerHoldSettings settings;
        if (!text)
            return settings;
        float on = 0.0f, gap = 0.0f, flinch = 0.0f, arms = 0.0f;
        const int read = std::sscanf(text, "%f,%f,%f,%f", &on, &gap, &flinch, &arms);
        if (read < 1 || !std::isfinite(on) || on < 0.5f)
            return settings;
        settings.mOn = true;
        if (read >= 2 && std::isfinite(gap) && gap > 0.0f)
            settings.mGap = std::min(gap, 10.0f);
        if (read >= 3 && std::isfinite(flinch) && flinch > 0.0f)
            settings.mFlinchDv = std::min(flinch, 500.0f);
        settings.mArmsByDv = read >= 4 && std::isfinite(arms) && arms >= 0.5f;
        return settings;
    }

    StaggerGapAction staggerGapAction(
        float sinceLastStart, float& debt, float share, const StaggerHoldSettings& hold, const PoiseDebtSettings& poise)
    {
        if (!hold.mOn || !(hold.mGap > 0.0f) || !(sinceLastStart < hold.mGap))
            return StaggerGapAction::Start;
        debt += std::max(0.0f, std::isfinite(share) ? share : 0.0f);
        if (poise.mLine > 0.0f && debt >= poise.mLine)
        {
            debt = std::max(0.0f, debt - poise.mLine);
            return StaggerGapAction::StartRaised;
        }
        return StaggerGapAction::Absorb;
    }

    const char* staggerGapActionName(StaggerGapAction action)
    {
        switch (action)
        {
            case StaggerGapAction::Absorb:
                return "absorb";
            case StaggerGapAction::StartRaised:
                return "start_raised";
            default:
                return "start";
        }
    }

    float staggerArmScale(float dv, float flinchDv, float fullDv)
    {
        if (!(fullDv > flinchDv) || !std::isfinite(dv))
            return 1.0f;
        return std::clamp((dv - flinchDv) / (fullDv - flinchDv), 0.0f, 1.0f);
    }

    void StaggerPlan::reset()
    {
        mActive = false;
        mStepsLeft = 0;
        mStepsTaken = 0;
        mPosture = 0.0f;
        mCaptureOutside = false;
        mGaveUp = nullptr;
        mEndReason = nullptr;
        mDebtDown = false;
        mLastFoot.reset();
    }

    void StaggerPlan::stop()
    {
        const float posture = mPosture;
        reset();
        mPosture = posture;
    }

    void StaggerPlan::easeOut(float dt)
    {
        if (!mActive)
            mPosture = std::max(0.0f, mPosture - dt / 0.4f);
    }

    bool StaggerPlan::carry(float dt)
    {
        // The same ease as step(): in fast, out over 0.4 s.
        const float wanted = mActive ? 1.0f : 0.0f;
        mPosture += std::clamp(wanted - mPosture, -dt / 0.4f, dt / 0.08f);
        if (!mActive)
            return false;
        mAge += dt;
        if (mAge <= mSettings.mMaximumTime)
            return false;
        mEndReason = "timeout";
        mActive = false;
        mStepsLeft = 0;
        return true;
    }

    std::optional<StaggerStep> StaggerPlan::step(float dt, const std::array<StaggerFoot, 2>& feet,
        JPH::RVec3Arg centerOfMass, JPH::RVec3Arg capture, float speed)
    {
        // The posture eases in fast and out over 0.4 s.
        const float wanted = mActive ? 1.0f : 0.0f;
        mPosture += std::clamp(wanted - mPosture, -dt / 0.4f, dt / 0.08f);
        if (!mActive)
            return std::nullopt;
        mAge += dt;
        const bool swinging = feet[0].mSwinging || feet[1].mSwinging;
        if (mWasSwinging && !swinging)
            mSinceLanding = 0.0f;
        mSinceLanding += dt;
        mWasSwinging = swinging;
        // Done: the steps are spent and the last has landed, the body has
        // stopped, or it ran too long - 0.5 s + 0.45 s a step, at most the
        // maximum (a one-step plan whose step never landed held the walk
        // request for the whole 3 s while the capsule walked on and dragged
        // the body: push walk front 2000 settled in 3.05 s).
        const float limit = std::min(mSettings.mMaximumTime, 0.5f + 0.45f * static_cast<float>(mPlannedSteps + mRecoveryTaken));
        const JPH::Vec3 com = flat(centerOfMass), cap = flat(capture);
        const JPH::Vec3 left = flat(feet[0].mPosition), right = flat(feet[1].mPosition);
        // E: judged against the body's own travel - the share of the
        // velocity the actor asks for moves the capture point and the centre
        // of mass back (the capture point by its time constant plus the
        // trail, the centre of mass by the trail): only the disturbance counts.
        JPH::Vec3 capJudged = cap, comJudged = com;
        {
            const JPH::Vec3 toCap = cap - com;
            const float toCapLength = toCap.Length(), askedLength = mOwnAsked.Length();
            if (mSettings.mJudgeOwnTravel && speed > 1.0f && toCapLength > 1e-3f && askedLength > 1.0f)
            {
                const float captureTime = toCapLength / speed;
                const JPH::Vec3 dir = mOwnAsked / askedLength;
                const float own = std::clamp((toCap * (speed / toCapLength)).Dot(dir), 0.0f, askedLength);
                const float trail = std::max(0.0f, mSettings.mTrailTime);
                capJudged = cap - dir * (own * (captureTime + trail));
                comJudged = com - dir * (own * trail);
            }
        }
        const float captureOff = segmentDistance(capJudged, left, right);
        mCaptureOutside = captureOff > mSettings.mCaptureMargin;
        mCaptureDistance = captureOff;
        const float height = static_cast<float>(centerOfMass.GetZ())
            - 0.5f * static_cast<float>(feet[0].mPosition.GetZ() + feet[1].mPosition.GetZ());
        const float lean = height > 1.0f && !swinging ? segmentDistance(comJudged, left, right) / height : 0.0f;
        mMaximumLean = std::max(mMaximumLean, lean);
        // C: spent with the weight still going and within reach: a recovery
        // step past the budget (at most mRecoverySteps a plan).
        const bool spent = mStepsLeft <= 0 && mStepsTaken > 0 && !swinging && mSinceLanding > 0.12f
            && captureOff > mSettings.mGiveUpMargin;
        const bool reachable = captureOff <= mSettings.mMaximumReach * std::max(mSettings.mRecoveryReach, 0.0f);
        if (mSettings.mChain && spent && reachable && mRecoveryLeft > 0)
        {
            --mRecoveryLeft;
            ++mRecoveryTaken;
            mStepsLeft = 1;
        }
        // S4, the give-up: the steps ran out with the weight still going, or
        // the body leans too far outside its planted feet to be caught. C:
        // while the actor asks to move only past the recovery steps (or out
        // of reach), and the lean abort only past mMovingAbortRatio.
        if (mDebtDown && !swinging)
        {
            // B4: the poise debt took the last of the balance.
            mGaveUp = "debt";
            mDebtDown = false;
            mActive = false;
            mStepsLeft = 0;
            return std::nullopt;
        }
        const bool movingMayGiveUp = mHoldGiveUp && mSettings.mMovingGiveUp;
        if (mSettings.mChain && mSettings.mGiveUp && !swinging && (!mHoldGiveUp || movingMayGiveUp))
        {
            const char* cause = nullptr;
            if (mStepsLeft <= 0 && spent && lean > mSettings.mSpentLean)
                cause = "spent";
            else if (lean > (mHoldGiveUp ? std::max(mSettings.mAbortRatio, mSettings.mMovingAbortRatio) : mSettings.mAbortRatio))
                cause = "lean";
            if (cause)
            {
                mGaveUp = cause;
                mActive = false;
                mStepsLeft = 0;
                return std::nullopt;
            }
        }
        // Chained: caught once a step has landed and the capture point is
        // back between the feet.
        const bool caught = mSettings.mChain && mStepsTaken > 0 && !mCaptureOutside;
        if ((mStepsLeft <= 0 && !swinging && mSinceLanding > 0.12f) || mAge > limit
            || (mStepsTaken > 0 && !swinging && speed < 10.0f && mSinceLanding > 0.15f)
            || (caught && !swinging && mSinceLanding > 0.12f))
        {
            mActive = false;
            mStepsLeft = 0;
            return std::nullopt;
        }
        if (mStepsLeft <= 0 || swinging || mSinceLanding < 0.03f || caught)
            return std::nullopt;
        // RXN2_STEP_NEED: after the first step, none while the capture point is
        // near the feet and the body slow; 0.12 s after the landing the plan
        // ends as balanced.
        if (mStepsTaken > 0 && !staggerStepNeeded(captureOff, speed, mSettings))
        {
            if (mSinceLanding > 0.12f)
            {
                mEndReason = "balanced";
                mActive = false;
                mStepsLeft = 0;
            }
            return std::nullopt;
        }
        JPH::Vec3 toCapture = cap - com;
        // Chained steps go where the weight goes now, not where the blow
        // first pushed it.
        const JPH::Vec3 push = mSettings.mChain && toCapture.Length() > 5.0f ? toCapture.Normalized() : mDirection;
        // Where: short of the capture point (under-recovery), at least a
        // step's length on from the body along the push, kept a little to
        // the foot's own side (a crossing foot lands just past the line).
        float reach = std::max(toCapture.Dot(push) * mSettings.mUnderRecover, mStepLength * 0.6f);
        reach = std::min(reach, mStepLength * 1.4f);
        if (mSettings.mChain)
            reach = std::clamp(toCapture.Length() * mSettings.mChainRecover, mSettings.mMinimumStep, mSettings.mMaximumReach);
        // A travelling body (unchained plans): the landing leads by its own
        // travel over the swing, and the reach is the push's share of the
        // capture point only (the capture point lies ahead by the travel too).
        JPH::Vec3 lead = JPH::Vec3::sZero();
        const float toCaptureLength = toCapture.Length();
        if (mSettings.mChain && mSettings.mChainLead > 0.0f && speed > 1.0f && toCaptureLength > 1e-3f)
        {
            // B: the capture point moves with the body through the swing.
            lead = toCapture * (speed / toCaptureLength * mSettings.mSwingTime * mSettings.mChainLead);
        }
        else if (!mSettings.mChain && mSettings.mLead > 0.0f && mTravelSpeed > 0.0f && mTravelSpeed >= mSettings.mLeadTravel
            && speed > 1.0f && toCaptureLength > 1e-3f)
        {
            const JPH::Vec3 velocity = toCapture * (speed / toCaptureLength);
            const float pushed = std::clamp(velocity.Dot(push), 0.0f, mPushDv);
            lead = (velocity - push * pushed) * (mSettings.mSwingTime * mSettings.mLead);
            const float captureTime = toCaptureLength / speed;
            reach = std::clamp(pushed * captureTime * mSettings.mUnderRecover, mStepLength * 0.6f, mStepLength * 1.4f);
        }
        mLastLead = lead.Length();
        // The way the foot goes: along the push, or for a led step along
        // where it lands from the body.
        const JPH::Vec3 along = lead.IsNearZero() ? push : (lead + push * reach).NormalizedOr(push);
        // Which foot: the first step takes the foot behind along the push
        // (it steps past the other), or for a sideways push the foot on the
        // push's side (a side step); after that the feet alternate - for a
        // sideways push the other foot then crosses in front.
        const JPH::Vec3 across(-along.GetY(), along.GetX(), 0.0f);
        std::size_t foot;
        if (mLastFoot)
            foot = 1 - *mLastFoot;
        else
        {
            const JPH::Vec3 between(feet[1].mPosition - feet[0].mPosition);
            const float alongGap = between.Dot(along); // + : right foot is further along the push
            const float sideGap = std::abs(between.Dot(across));
            // A push across the facing is sideways: the leading foot
            // (further along the push) steps out first. Not the feet's
            // layout when the facing is known: a walking body's feet are a
            // stride apart fore-and-aft, and a push from the front read as
            // sideways crossed the legs on the second step.
            mSideways = mFacing.IsNearZero() ? std::abs(alongGap) > sideGap
                                             : std::abs(along.Dot(mFacing)) < 0.7071f;
            if (mSideways)
                foot = alongGap >= 0.0f ? 1 : 0;
            else
                foot = alongGap >= 0.0f ? 0 : 1;
        }
        // The foot's side of the line: from the body's facing (the left foot
        // is left of it) when known (A), else where the foot is now.
        const JPH::Vec3 own(JPH::Vec3(feet[foot].mPosition - centerOfMass));
        float side = own.Dot(across) >= 0.0f ? 1.0f : -1.0f;
        const bool stance = mSettings.mStanceHalfWidth > 0.0f;
        if (stance && !mFacing.IsNearZero())
        {
            const JPH::Vec3 facingRight(mFacing.GetY(), -mFacing.GetX(), 0.0f);
            const float footRight = foot == 1 ? 1.0f : -1.0f;
            const float onRight = facingRight.Dot(across);
            if (std::abs(onRight) > 0.2f)
                side = footRight * (onRight >= 0.0f ? 1.0f : -1.0f);
        }
        // Sideways, every second step crosses in front of the leading foot.
        const bool crossing = mSideways && mLastFoot.has_value() && mStepsTaken % 2 == 1;
        // Never the same twice: the reach and the swing by the seed, per step.
        const float variation = std::clamp(mSettings.mVariation, 0.0f, 0.4f);
        const auto salt = static_cast<std::uint32_t>(mStepsTaken) * 2u;
        if (variation > 0.0f)
            reach *= 1.0f + variation * jitter(mSeed, 11 + salt);
        const float width = stance ? mSettings.mStanceHalfWidth : 7.0f;
        JPH::Vec3 landing = com + lead + push * reach + across * (side * (crossing ? -2.0f : width));
        // A: never on the other foot - at least the clearance from it, out
        // along the way from it (a crossing step: past it).
        if (mSettings.mFootClearance > 0.0f)
        {
            const JPH::Vec3 other = flat(feet[1 - foot].mPosition);
            JPH::Vec3 away = landing - other;
            if (away.Length() < mSettings.mFootClearance)
            {
                if (away.Length() < 1.0f)
                    away = crossing ? along : across * side;
                landing = other + away.Normalized() * mSettings.mFootClearance;
            }
        }
        StaggerStep out;
        out.mFoot = foot;
        out.mLanding = JPH::RVec3(landing.GetX(), landing.GetY(), centerOfMass.GetZ());
        out.mSwingTime = mSettings.mSwingTime * (variation > 0.0f ? 1.0f + variation * jitter(mSeed, 12 + salt) : 1.0f);
        mLastFoot = foot;
        --mStepsLeft;
        ++mStepsTaken;
        mSinceLanding = 0.0f;
        mWasSwinging = true;
        return out;
    }
}
