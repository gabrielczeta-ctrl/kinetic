#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_STAGGERPLAN_H
#define OPENMW_COMPONENTS_RAGDOLLCORE_STAGGERPLAN_H

// PGC-03 B4-B7: the stagger. A blow big enough (by the reaction tier and the
// body's speed change) starts a planned run of short, rushed steps in the
// push direction that deliberately under-recover - each lands short of where
// the momentum would be caught, so the next one is needed - until the planned
// count is spent or the body has stopped. Lateral pushes step sideways (the
// leading foot out, the other crossing in front of it). A foot dragged along
// (a skid) starts a short plan too. While it runs the body's posture leans
// into the stagger (the torso leads, the arms fly out, the head drops) and
// the actor's walk request is held.
//
// Pure: no Jolt bodies or engine types.

#include <ragdollcore/reactioncontroller.hpp>

#include <Jolt/Jolt.h>
#include <Jolt/Math/Real.h>
#include <Jolt/Math/Vec3.h>

#include <array>
#include <cstdint>
#include <optional>

namespace RagdollCore
{
    struct StaggerSettings
    {
        bool mEnabled = false;
        float mFlinchDv = 25.0f; // a flinch this hard takes one step
        // ... unless the body is travelling faster than this under its own
        // request (StaggerStart::mTravelSpeed): the step is left to the gait.
        // The plan holds the gait's clock for its one step, which goes
        // 7-17 u along the blow, and the actor's capsule is not held: a guard
        // charging at 160-180 u/s into a light blow took that step backward
        // and waited while its body went on, its feet ~100 u behind the
        // capsule and the body pitched flat over them for half a second (user
        // 11-24: "a guard leaning forward", the plan's own lean 1.97 and 1.08;
        // an 11-23 session's log has the same, guards at 161 and 171 u/s with
        // lean 1.46 and 1.01). 0 = every flinch steps.
        // 150 -> 100 (11-24 night): with 150 the extreme leans went, but
        // one-step plans at 100-150 u/s still leaned 0.57 on average (14
        // plans), and a parried guard at 143 u/s tipped 60-70 degrees before
        // the root pulled it back (video 2:33). A walk is ~100 u/s and under.
        // OPENMW_RAGDOLL_FLINCH_RUN.
        float mFlinchRunSpeed = 100.0f;
        // A travelling body's step (unchained plans; chained ones aim at the
        // capture point already) leads by the body's own travel over the
        // swing time, times mLead, so the foot lands under where the weight
        // will be, not where it was: the step went 7-17 u along the blow from
        // the centre of mass of a body walking on at 100-150 u/s, which then
        // left its feet 30-40 u behind and planked over them (11-24 logs,
        // RAGDOLL_STAGGER_PLAN_END lean 0.57 at 100-150 u/s). The travel is
        // the velocity less the blow's own push along the step (at most its
        // dv), which still decides the reach. Only from a start travelling at
        // mLeadTravel or more under its own request: a standing body's step
        // is unchanged. OPENMW_RAGDOLL_STAGGER_LEAD = "share, travel" (0 = off).
        float mLead = 1.0f;
        float mLeadTravel = 30.0f;
        // Never the same twice (user 11-24 quality bar): each step's reach
        // and swing time vary by this share either way from the start's seed
        // (per actor and blow; deterministic), and the arms counterbalance
        // the lean: mArmsCounter rad swung back against it at full posture.
        // OPENMW_RAGDOLL_STAGGER_VARIATION = "share, arms counter" (0 = off).
        float mVariation = 0.0f;
        float mArmsCounter = 0.0f;

        // Round 2 (user's play 11-24 morning: "his right foot comes above his
        // left foot", "his feet come together"; nine plan ends with the feet
        // 7-21 u apart, 1:02.8 at 10.8 u with one foot 10 u up on the other).
        // A. Stance: a step lands mStanceHalfWidth to the foot's own side of
        // the line - its side taken from the body's facing, not from where
        // the foot happens to be (that flipped once a foot had crossed) -
        // and at least mFootClearance from the other foot; a sideways
        // crossing step still crosses but never lands on the other foot.
        // Was 7 u to the side by the foot's position, no clearance.
        // OPENMW_RAGDOLL_STAGGER_STANCE = "half width, clearance" (0 = was).
        float mStanceHalfWidth = 10.0f;
        float mFootClearance = 22.0f; // the report counts under 18 u as together: a margin for landing misses
        // B. Chained steps lead by the body's travel over the swing (item 6's
        // lead, for chained plans too): they aimed at the capture point as
        // it was when the foot lifted, and 54 of 59 guard plans took every
        // step and ended with it still outside. 0 = was.
        float mChainLead = 1.0f;
        // C. Spent and still falling: when the steps are spent with the
        // capture point still mGiveUpMargin outside and within reach
        // (mMaximumReach x mRecoveryReach), up to mRecoverySteps more steps;
        // past them (or out of reach) the balance is given up - also while
        // the actor asks to move when mMovingGiveUp (a fighting NPC always
        // asks: 0 give-ups in 167 plans, the root hauled it up instead). The
        // lean abort while moving needs mMovingAbortRatio (10-29: "falling too
        // much" - the bar stays high). OPENMW_RAGDOLL_STAGGER_RECOVER =
        // "steps, moving give-up, moving abort" (0,0 = was).
        int mRecoverySteps = 2;
        float mRecoveryReach = 1.2f;
        // Off by default (play 11-24 12:19, e90cb6a: 14 give-up falls in 5
        // minutes against 0 - a running body's capture point lies far ahead
        // because it runs, so a spent plan always gave up).
        bool mMovingGiveUp = false;
        float mMovingAbortRatio = 0.9f;
        // D. A hard flinch (tier flinch, dv from this) steps like a stagger
        // (a flinch of dv 76-129 took one step where a stagger of the same
        // dv takes four). OPENMW_RAGDOLL_STAGGER_HARD_FLINCH (0 = was).
        float mHardFlinchDv = 70.0f;
        // E. Balance judged against the body's own travel (play 11-24 12:19:
        // guards running up to 467 u/s ended every plan 70-170 u "outside",
        // so spent always gave up and "caught" was 28%). Caught, spent,
        // reachable and the lean use the disturbance alone: the velocity less
        // the actor's own asked travel (ownTravel; at most the body's speed
        // along it), with the feet allowed to trail a travelling body by
        // mTrailTime of that travel. The landing still aims at where the
        // weight really goes. OPENMW_RAGDOLL_STAGGER_OWN_TRAVEL = "on, trail
        // seconds" (0 = judge the whole velocity, as before).
        bool mJudgeOwnTravel = true;
        float mTrailTime = 0.2f;
        std::array<float, 3> mStaggerDv{ 0.0f, 70.0f, 110.0f }; // a stagger's 2nd/3rd/4th step from these dv (u/s)
        float mHeavyDv = 160.0f; // one more step (a stumble, up to 5)
        float mStepPerDv = 0.22f; // step length per dv (units per u/s)
        float mMinimumStep = 12.0f, mMaximumStep = 38.0f;
        float mSwingTime = 0.26f; // rushed swings
        float mUnderRecover = 0.7f; // each step lands this share of the way to the capture point
        float mLean = 0.3f, mArms = 1.1f, mHead = 0.35f; // posture at full (radians)
        float mMaximumTime = 3.0f;
        float mSkidSpeed = 0.0f; // a planted foot dragged faster than this starts a plan (0 = off)
        // STEP-01 S3, chained steps (off = the counted plan
        // above). After each landing, while the capture point is more than
        // mCaptureMargin outside the feet, another step goes toward it (this
        // share of the way, along the capture point, not the blow), up to
        // mMaximumReach from the body and mStepBudget steps in all; the plan
        // ends when the capture point is back between the feet.
        bool mChain = false;
        float mChainRecover = 0.9f;
        float mMaximumReach = 55.0f;
        float mCaptureMargin = 8.0f;
        int mStepBudget = 6;
        // STEP-01 S4, the step budget and the give-up (chained plans only).
        // The budget is 2 + Agility / 25 (at most mStepBudget), one fewer when
        // tired, one fewer when hurt. The balance is lost - the plan ends
        // given up and the body falls - when the budget is spent and the
        // last step has landed with the capture point still more than
        // mGiveUpMargin outside the feet, or when, both feet down, the centre
        // of mass is outside them by more than mAbortRatio x its height.
        // Play 10-29 (user: "falling too much ... too large distances"): only
        // a stagger or knock-down blow chains and can give up - a flinch keeps
        // its one counted step (flinches chained up to the budget and, with
        // the body walking on, gave up upright); "spent" also needs the weight
        // already this share of its height past the feet (a moving body's
        // capture point lies ahead by its own walking speed); a blow during a
        // chained stagger adds at most mExtraSteps.
        bool mGiveUp = false;
        float mGiveUpMargin = 15.0f;
        float mAbortRatio = 0.6f;
        float mSpentLean = 0.3f;
        int mExtraSteps = 2;
        // Round 4 B4, no restart: a blow merged into a running plan changes
        // nothing by itself (no new steps, no new direction, the clock runs
        // on); the caller raises the plan through raise() by the poise debt.
        bool mNoRestart = false;
        // Round 4, steps only while balance needs them (OPENMW_RAGDOLL_RXN2_STEP_NEED
        // = "margin, speed"; 0 = off): the first step goes as before; before the
        // second and later ones the plan asks whether the capture point is more
        // than mNeedMargin off the feet or the body moves faster than mNeedSpeed.
        // If neither, it takes no step and ends as balanced 0.12 s after the last
        // landing. Play 25 Nov: a stepping body's own speed kept the capture
        // point just past the 8 u margin, so stagger plans chained 3-4 steps.
        float mNeedMargin = 0.0f;
        float mNeedSpeed = 60.0f;
    };

    // "margin[, speed]" into the settings (null or 0 leaves it off).
    void parseStaggerStepNeed(const char* text, StaggerSettings& settings);
    // Whether another step is needed (always true when the rule is off).
    bool staggerStepNeeded(float captureOff, float speed, const StaggerSettings& settings);

    // Round 4 B4: the poise debt of blows that land while a reaction's plan
    // runs. Each adds its share (its dv over the stagger line); past `line`
    // the reaction goes up one tier and the line is paid off: a one-step
    // flinch becomes a stagger, a stagger adds a step while it is under its
    // step limit, and a stagger at its limit goes down. Once the body has
    // settled the debt decays at `decay` a second.
    // OPENMW_RAGDOLL_RXN2_POISE_DEBT = "line, decay" (0 = off).
    struct PoiseDebtSettings
    {
        float mLine = 0.0f;
        float mDecay = 0.5f;
    };
    enum class PoiseDebtAction
    {
        None,
        Stagger, // a flinch's plan becomes a chained stagger
        AddStep, // one more step
        Down, // no more steps: the balance is lost
    };
    struct PoiseDebtResult
    {
        float mDebt = 0.0f;
        PoiseDebtAction mAction = PoiseDebtAction::None;
    };
    // `underLimit`: the stagger may take another step; `outOfSteps`: it has
    // none left (only then does the debt take it down).
    PoiseDebtResult mergePoiseDebt(
        float debt, float share, bool staggerPlan, bool underLimit, bool outOfSteps, const PoiseDebtSettings& settings);
    float decayPoiseDebt(float debt, float dt, bool settled, const PoiseDebtSettings& settings);
    const char* poiseDebtActionName(PoiseDebtAction action);

    // Guard-movement fix, cause 2 (11-25 video review, play_1125_2326.log: 64
    // guard stagger plans in ~200 s, one every ~3 s per guard; each spread
    // both free arms 1.1 rad, and the capsule ran on while the plan's feet
    // stepped, so the body pitched flat). OPENMW_RAGDOLL_RXN2_HOLD_CAPSULE =
    // "on, gap s, flinch dv, arms by dv" (unset or 0 = as before):
    //  on: while a plan runs the AI does not move the actor and the capsule
    //      follows the stepping pelvis (BODY_LEADS' stagger follow);
    //  gap: a blow within this long of the last plan's start starts no new
    //      plan; it adds to the poise debt and only a debt past its line
    //      starts one (as a stagger);
    //  flinch dv: a fighting NPC's flinch threshold (the plan's mFlinchDv,
    //      25 by default): lighter blows play the reflex shape, no step;
    //  arms by dv: the plan's arm spread ramps from 0 at the flinch dv to
    //      full at the 2nd-step dv (70) instead of always full.
    struct StaggerHoldSettings
    {
        bool mOn = false;
        float mGap = 0.0f;
        float mFlinchDv = 0.0f; // 0 = keep the plan's own
        bool mArmsByDv = false;
    };
    StaggerHoldSettings parseStaggerHold(const char* text);

    enum class StaggerGapAction
    {
        Start, // as before
        Absorb, // inside the gap: the debt takes it, no plan
        StartRaised, // inside the gap, the debt past its line: a stagger
    };
    // `debt` is the poise debt (updated). `share` is the blow's debt share
    // (dv / 56, as mergePoiseDebt). Only for blows with no plan running.
    StaggerGapAction staggerGapAction(float sinceLastStart, float& debt, float share, const StaggerHoldSettings& hold,
        const PoiseDebtSettings& poise);
    const char* staggerGapActionName(StaggerGapAction action);

    // The plan's arm-spread scale for a blow of `dv` (arms by dv): 0 at
    // `flinchDv`, 1 from `fullDv`; 1 if the range is empty.
    float staggerArmScale(float dv, float flinchDv, float fullDv);

    struct StaggerStart
    {
        ReactionTier mTier = ReactionTier::Stagger;
        float mDv = 0.0f; // the body's horizontal speed change (u/s)
        JPH::Vec3 mDirection = JPH::Vec3::sAxisY(); // horizontal, where the blow pushes
        float mFatigue = 1.0f; // share of fatigue left (0..1)
        float mSkill = 0.5f; // 0..1
        // The body's facing (horizontal). It decides a sideways push; zero =
        // judge by the feet's layout alone.
        JPH::Vec3 mFacing = JPH::Vec3::sZero();
        float mAgility = -1.0f; // the attribute (0..100+); < 0 = the settings' budget
        float mHealth = 1.0f; // share of health left (0..1)
        // How fast the body travels under its own request (u/s): the lesser
        // of what the actor asks and what the body does, so a standing body
        // knocked fast by the blow itself is not travelling. 0 = not known.
        float mTravelSpeed = 0.0f;
        std::uint32_t mSeed = 0; // the actor's and this blow's (mVariation)
        // Round 4, RXN2_GUARD_TIER held: a held block (blocked, not beaten) is
        // never a hard flinch, so it plans at most a flinch's one step.
        bool mHeldBlock = false;
    };

    struct StaggerFoot
    {
        JPH::RVec3 mPosition;
        bool mSwinging = false;
        bool mContact = false;
    };

    struct StaggerStep
    {
        std::size_t mFoot = 0;
        JPH::RVec3 mLanding; // ground height to be filled by the caller
        float mSwingTime = 0.26f;
    };

    class StaggerPlan
    {
    public:
        // Steps a start asks for (0: none).
        static int stepsFor(const StaggerStart& start, const StaggerSettings& settings);
        // A flinch hard enough for its step, on a body running too fast for
        // the plan to take it (mFlinchRunSpeed): the gait carries on.
        static bool gaitCarries(const StaggerStart& start, const StaggerSettings& settings);
        // A chained plan's step budget.
        static int budgetFor(const StaggerStart& start, const StaggerSettings& settings);
        // A flinch hard enough to step like a stagger (mHardFlinchDv).
        static bool hardFlinch(const StaggerStart& start, const StaggerSettings& settings);
        // Starts (or extends) a plan; false when the blow asks for no steps.
        bool begin(const StaggerStart& start, const StaggerSettings& settings);
        bool active() const { return mActive; }
        int stepsLeft() const { return mStepsLeft; }
        int stepsTaken() const { return mStepsTaken; }
        const JPH::Vec3& direction() const { return mDirection; }
        // 0..1: how much of the stagger posture applies now.
        float posture() const { return mPosture; }
        // One fixed step: the next step to take, if both feet are down and
        // one is due. `centerOfMass`/`capture` horizontal (z ignored), `speed`
        // the body's horizontal speed.
        std::optional<StaggerStep> step(float dt, const std::array<StaggerFoot, 2>& feet, JPH::RVec3Arg centerOfMass,
            JPH::RVec3Arg capture, float speed);
        void reset();
        // Ends the plan but keeps its posture to ease out (easeOut), for a
        // rung that takes over (the stumble catch): reset() dropped the lean
        // and arms in one step.
        void stop();
        // B4: one tier up from the poise debt. Stagger: chained from now with
        // the start's budget less the steps taken (at least one more); AddStep:
        // one more step; Down: the plan gives up ("debt") at its next step and
        // the body falls as on a lost balance. False when
        // nothing changed (no plan, or the limit reached for AddStep).
        bool raise(PoiseDebtAction action, const StaggerStart& start, const StaggerSettings& settings);
        bool chained() const { return mSettings.mChain; }
        // The posture's ease out (0.4 s) while step() is not called.
        void easeOut(float dt);
        // Balance V3 stage 3: the balance controller takes the steps. The
        // plan only carries its posture (the reflex's lean and arms) and its
        // clock in place of step(): no step, no give-up, no STEP_NEED; it
        // ends by stop() (the controller's reaction end) or after
        // mMaximumTime. True when it ended on that time in this call.
        bool carry(float dt);
        // A step the controller issued while the plan runs (the arm shares
        // follow the steps taken).
        void noteStep() { if (mActive) ++mStepsTaken; }
        // Chained plans: the capture point is still outside the feet (it
        // needs a step) after the last landing.
        bool captureOutside() const { return mCaptureOutside; }
        // S4: the last plan ended in a lost balance (nullptr: it did not):
        // "spent" (budget gone, capture outside) or "lean".
        const char* gaveUp() const { return mGaveUp; }
        // RXN2_STEP_NEED: "balanced" when the last plan ended because no step was needed.
        const char* endReason() const { return mEndReason; }
        // No give-up this step: the actor is asking to move (walking, running,
        // an AI chasing). A moving body's weight leads its feet and its
        // capture point lies ahead by its own speed; read as a lost balance,
        // running into a frontal blow fell every time (balance suite 10-29).
        void holdGiveUp(bool hold) { mHoldGiveUp = hold; }
        // E: the actor's own asked travel this step (horizontal, u/s).
        void ownTravel(JPH::Vec3Arg asked) { mOwnAsked = JPH::Vec3(asked.GetX(), asked.GetY(), 0.0f); }
        // The capture point's distance outside the feet at the last step,
        // and the largest lean (centre of mass outside the planted feet over
        // its height) this plan saw.
        float captureDistance() const { return mCaptureDistance; }
        float maximumLean() const { return mMaximumLean; }
        // Recovery steps this plan took past its budget (mRecoverySteps).
        int recoveryStepsTaken() const { return mRecoveryTaken; }
        // How far the last step's landing led the body for its travel (u).
        float lastLead() const { return mLastLead; }

    private:
        std::uint32_t mSeed = 0;
        float mTravelSpeed = 0.0f;
        float mPushDv = 0.0f;
        float mLastLead = 0.0f;
        int mRecoveryLeft = 0;
        JPH::Vec3 mOwnAsked = JPH::Vec3::sZero();
        int mRecoveryTaken = 0;
        float mCaptureDistance = 0.0f;
        float mMaximumLean = 0.0f;
        bool mCaptureOutside = false;
        const char* mGaveUp = nullptr;
        const char* mEndReason = nullptr;
        bool mDebtDown = false; // B4: give up at the next step
        bool mHoldGiveUp = false;
        StaggerSettings mSettings;
        bool mActive = false;
        int mStepsLeft = 0;
        int mStepsTaken = 0;
        int mPlannedSteps = 0;
        float mStepLength = 20.0f;
        float mAge = 0.0f;
        float mSinceLanding = 1.0f;
        float mPosture = 0.0f;
        bool mWasSwinging = false;
        bool mSideways = false;
        std::optional<std::size_t> mLastFoot;
        JPH::Vec3 mDirection = JPH::Vec3::sAxisY();
        JPH::Vec3 mFacing = JPH::Vec3::sZero();
    };
}

#endif
