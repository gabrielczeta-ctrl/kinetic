#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_STUMBLECATCH_H
#define OPENMW_COMPONENTS_RAGDOLLCORE_STUMBLECATCH_H

// The stumble catch (item 4, 11-24 night): an outcome between "pulled back
// upright" and "the full fall". A body on its feet too far off balance for
// its steps goes down to a knee or a hand (or both), holds there, and pushes
// back up. Before it there were two outcomes only: the soft root held the
// body up until its torso was 60 degrees from vertical (roothold.hpp,
// mToppleUpDot 0.5) and then hauled it back upright in under half a second
// (video 11-24 2:33, a parried guard at 143 u/s tipped 60-70 degrees), or it
// fell; falls were rarely decided in fights (2-3 non-death falls against 142
// stagger plans). User 11-24: an off-balance body "should fall and try to
// catch itself" instead of snapping back; user 10-29: "falling too much".
// So the catch takes bodies that would be hauled back and bodies whose
// stagger gave up, and never makes a fall: during it the topple line is
// lowered (mHoldUpDot), so falls can only go down.
//
// The rule decides when (judgeStumbleCatch), what goes down (by the fall's
// direction against the facing, the severity and the weapon hand), the
// timing (fatigue, agility, weapon control) and the phases down / hold /
// push up (StumbleCatch). The engine applies it: the root's drop and hips
// offset, the knee, the hand (fall protection's arm brace).
//
// Pure: no Jolt bodies or engine types.

#include <Jolt/Jolt.h>
#include <Jolt/Math/Real.h>
#include <Jolt/Math/Vec3.h>

#include <cstdint>
#include <optional>

namespace RagdollCore
{
    struct StumbleCatchSettings
    {
        // OPENMW_RAGDOLL_STUMBLE_CATCH = "on, catch lean, fall lean, catch
        // up-dot, capture u, capture lean" (on 0 = off). Off by default (11-24 night: untested in play).
        bool mEnabled = false;
        // The lean (centre of mass outside the planted feet over its height,
        // StaggerPlan's measure) at which steps no longer hold the body, and
        // past which it is too far for a catch: the fall goes on. The plan's
        // own give-up comes at 0.6 (mAbortRatio).
        // R3 (11-25): 0.45 was reached by 1 of 25 stagger plans in the 18:30
        // fight (research falls.md 2: lean p75 0.23, p90 0.30, max 0.49).
        float mCatchLean = 0.30f;
        // Severity (knee, hand or both; depth; hold) is the lean over this,
        // kept where it was when the line came down.
        float mSeverityLean = 0.45f;
        float mFallLean = 1.1f;
        // Or the torso this far over (up-dot, ~41 degrees) while the body is
        // still powered and upright by the root: where it was hauled back.
        float mCatchUpDot = 0.75f;
        // Or the capture point this far outside the feet with no step left,
        // with the weight already this far out (a body walking on fast has
        // its capture point ahead and its weight over its feet: trial 2).
        // R3: 45 u / 0.25 was reached by none of the 25 (capture off max 26).
        float mCatchCapture = 25.0f;
        float mCaptureLean = 0.20f;
        // A torso already past the topple line, or an exhausted body: no
        // catch, the fall goes on.
        float mToppleUpDot = 0.5f;
        float mMinimumFatigue = 0.05f;
        // Both a knee and a hand from this severity (lean over mSeverityLean).
        float mBothSeverity = 1.6f;
        // A drawn weapon in a skilled hand stays up: from this weapon
        // control a catch that would put the weapon hand down takes the knee.
        float mGuardControl = 0.6f;
        // A hand alone cannot reach the ground from a standing height (R3
        // trial 12, 11-25 05:07: 6 hand catches, the hand bottomed out 27-45
        // u over the ground, the probe asking a 92-112 u drop against the
        // hand's 36). Off: a hand always comes with the knee, which brings
        // the shoulder down to where the arm reaches (research falls.md 3.3).
        bool mHandAlone = false;
        // The knee that goes down is the leg under the hips (its foot nearest
        // where the centre of mass will be), not the one behind along the
        // fall: on a body moving 60-100 u/s that was the trailing push-off
        // leg, stretched back, and its knee stayed 10-22 u up (R3 fights at
        // 358697c: 4 up of 14 in that band; research catch-misses.md).
        bool mKneeUnderHips = true;
        // Timing (s). Down: the drop; a hand alone is quicker.
        // R3: 0.3 (0.22-0.27 s with the variation) was quicker than the body
        // could follow: the pelvis lagged 0.25 s and the feet unloaded
        // (trials 5, 6; research falls.md 3.4).
        float mDownTime = 0.45f;
        float mHandDownShare = 0.8f;
        // Hold: the base, more when tired (x (1 - fatigue)) and the further
        // off balance (x (severity - 1), at most 1), less with weapon control
        // (x (1 - mControlHold x control)), longer when badly hurt.
        float mHoldTime = 0.45f; // R3 trial 1 (11-25 02:45): 0.3 held a skilled body 0.18 s, read as a bounce
        float mHoldTired = 0.8f;
        float mHoldSevere = 0.3f;
        float mControlHold = 0.4f;
        float mHurtHold = 1.3f; // health under 0.4
        // Push up: the base, plus a slow body's share (1 - agility / 100)
        // and a tired one's (1 - fatigue).
        float mPushTime = 0.4f;
        float mPushSlow = 0.4f;
        float mPushTired = 0.25f;
        // The pelvis drop at full depth (u) and the hips toward the fall.
        float mKneeDrop = 32.0f;
        float mHandDrop = 18.0f;
        float mHipsToward = 10.0f;
        // The topple line while a catch runs (a body on one knee leans
        // further than one on its feet): only when the torso goes past it
        // does the catch end in the fall.
        float mHoldUpDot = 0.25f;
        // The hand leaves the ground at this share of the push up.
        float mHandRelease = 0.4f;
        // No snap-back (user 11-24, quality bar: "never righted faster than a
        // person could right themselves"): the soft root's hold yields to
        // this share over the drop and stays there through the hold; it comes
        // back only with the push up, so the body is righted at the push
        // up's pace, never hauled.
        float mRootYield = 0.6f; // 0.4 sank the pelvis to 12 u against a 33 u target (trial 6)
        // A hand alone yields less (R3 trial 1, 11-25 02:45: at 0.6 a side
        // hand catch sank the pelvis to 18 u against an asked 39 u - the
        // trunk bent over the hand carries the weight forward of the feet).
        float mHandRootYield = 0.8f;
        // The standing leg(s) yield too (R3 trial 2, 11-25 02:54: a moving
        // guard's pelvis stopped at 47 u, 16 of a 36 u drop, the standing
        // leg carrying it, and the knee missed the ground by 25 u): their
        // torque goes to this share with the depth, back with the push up.
        float mStanceYield = 0.55f;
        // The posture at full depth (radians): the trunk leans into the
        // fall, the head stays up and away from the ground, the free arm
        // goes out opposite for balance.
        float mTrunkLean = 0.35f;
        float mHandTrunkLean = 0.9f; // more over a hand: it bends at the hips to reach (trial 5)
        float mHeadUp = 0.35f;
        float mFreeArmOut = 0.7f;
        // Never the same twice: timings and the hips' reach vary by this
        // share either way from a per-actor, per-catch seed
        // (deterministic); so does a straight fall's hand.
        float mVariation = 0.15f;

        // Lead's review 11-24 night (quality bar). Travel: the knee and hand
        // go where the body will be when they get down - its velocity over
        // the down time, times mLead (item 6's lead) - and the body leads,
        // the capsule following (a planted support behind a travelling body
        // planks it, as the stagger step did).
        float mLead = 1.0f;
        // At most this far (u): a body going down on a support slows, and a
        // hand sent 60-90 u ahead of a 150 u/s guard was out of the arm's
        // reach (R3 trial 7, 11-25 04:26: two hand catches missed with the
        // probed drop at 61 and 104 u against the hand's 36).
        float mMaxLead = 30.0f;
        // Where the supports go from that point (u): the knee a little ahead
        // along the fall and to its own side, the hand further out.
        float mKneeReach = 6.0f, mKneeSide = 8.0f;
        float mHandReach = 22.0f, mHandSide = 14.0f; // 32 was out of reach (trial 5)
        // Depth by how hard the balance went: a soft loss dips (mDipShare of
        // the way), a hard one goes fully down; full from mFullDepthSpeed
        // (the centre of mass's speed along the fall) or the both-supports
        // severity. Under mContactDepth it is a dip: the knee bends and the
        // hand reaches but neither has to land.
        float mDipShare = 0.35f;
        // R3 trial 4 (11-25 03:46, the fight, 12 catches): the 4 dips were
        // slow, soft losses (depth 0.47-0.69) the steps already hold - a bob,
        // not a catch - and they made up a third of the starts. Off: a soft
        // loss starts no catch. OPENMW_RAGDOLL_STUMBLE_CATCH_DIPS = 1 restores.
        bool mStartDips = false;
        float mFullDepthSpeed = 120.0f;
        float mContactDepth = 0.7f;
        // Down ends when the knee or hand is measured on the ground; past
        // mDownTimeout x the down time with no contact the catch missed: the
        // body rises again (outcome missed), it never decides a fall. Without
        // contact the drop goes on to mOvershoot x its depth.
        float mDownTimeout = 3.0f; // 2 missed by 0.04 s (trial 6, 11-24 04:44: the knee touched at 0.58 s of a 0.27 s drop)
        float mMinimumDownTimeout = 0.8f; // s (trial 5: a quick hand gave up at 0.43 s and touched at 0.8)
        float mOvershoot = 1.4f;
        // R3 (11-25 night), trial 6 read again: the pelvis lagged the drop by
        // 0.25 s (the legs held it up), the overshoot grew meanwhile to 1.4 x
        // the probed 44 u, and the root then drove the pelvis to 12 u - the
        // knee's thigh flat, the body sat on its heels. The overshoot grows
        // only while the measured pelvis keeps up (its drop at least
        // mFollowShare of the asked one), and with the ground probed only to
        // mProbedOvershoot (the probe already says where the ground is). A
        // pelvis that got there and waited mDepthWait s with nothing on the
        // ground has missed.
        float mFollowShare = 0.85f;
        float mProbedOvershoot = 1.15f;
        float mDepthWait = 0.35f;
        // The supporting arm bears load (fall protection's Impact): at the
        // contact its torque goes to mArmImpact x, easing back to 1 over
        // mArmAbsorb seconds while the elbow gives up to mElbowGive rad; it
        // straightens again with the push up.
        float mArmImpact = 1.6f;
        float mArmAbsorb = 0.15f;
        float mElbowGive = 0.6f;
        // A blow during the down or the hold: a body speed change under
        // mBreakDv (u/s; the stagger plan's second-step dv) holds it down
        // longer, up to mBlowHold s for one just under it (at most
        // mMaximumBlowHold in all); from mBreakDv the catch fails and the
        // fall goes on (with its protection). During the push up only a
        // breaking blow counts.
        float mBreakDv = 70.0f;
        // The engine's gate (R3 trial 2, 11-25 02:54, the Seyda Neen fight
        // with the catch on: 27 catches in 55 s, mostly guards charging -
        // "after a hit" counted any body 40 u/s off its request and a root
        // not at full strength; 2 of the 27 came within 0.6 s of a stagger
        // plan). A catch starts only during a stagger plan or within
        // mAfterPlan s of it, or shoved while standing (asking
        // under mShoveRequest u/s: the suites' raw pushes); and not within
        // mCooldown s of the last one ending.
        // OPENMW_RAGDOLL_STUMBLE_CATCH_GATE = "after plan s, shove request
        // u/s, cooldown s".
        // A vanilla knockdown roll that comes up "down" with damage under
        // this share of the knockdown threshold is a catch instead of a full
        // fall (lead 11-25 03:36: research falls.md 2 - the knockdowns were
        // the only non-death falls left at HEAD, a near-threshold blow
        // dropping a fighter for 6-10 s). 0 = every knockdown falls.
        // OPENMW_RAGDOLL_STUMBLE_CATCH_KNOCKDOWN = share. 1.6, not the 1.3
        // first proposed: the 8 knockdowns in the night's logs came at 1.08,
        // 1.16, 1.31, 1.31, 1.52, 1.58, 1.62, 1.70 x the threshold (trial 7's
        // four all over 1.3); 1.6 catches three in four and leaves the
        // hardest blows falling.
        float mKnockdownShare = 1.6f;
        float mAfterPlan = 1.0f;
        float mShoveRequest = 30.0f;
        float mCooldown = 3.0f;
        // No catch starts on a body moving between these speeds (u/s, along
        // its velocity; 0,0 = no band). Research catch-misses.md (R3, 11-25):
        // at 60-105 u/s 1 of 17 knees landed - the trailing push-off leg is
        // stretched back and the body travels 30-45 u during the drop; a body
        // that loses its balance at a run stumbles on a step or two, which
        // the stagger plan gives it. Fields 4-5 of _GATE.
        // On (R3 fights at 358697c and 22fab75, catch on: in the band 5 up
        // of 23, outside it 15 of 27).
        float mNoCatchLow = 60.0f;
        float mNoCatchHigh = 105.0f;
        float mBlowHold = 0.35f;
        float mMaximumBlowHold = 1.0f;
    };

    enum class StumbleSupport
    {
        Knee,
        Hand,
        KneeAndHand,
    };
    const char* stumbleSupportName(StumbleSupport support);

    enum class StumblePhase
    {
        None,
        Down,
        Hold,
        PushUp,
    };
    const char* stumblePhaseName(StumblePhase phase);

    struct StumbleCatchInput
    {
        bool mOnGround = true; // standing on its feet, powered, no fall decided
        // A blow is being recovered from (a hit stun, a balance episode, a
        // stagger plan, the root's strength not back): the lean, tilt and
        // capture causes only then - an attack's own lunge is no stumble.
        bool mAfterHit = true;
        // StaggerPlan's lean measure (0 while a foot swings), the capture
        // point's distance outside the feet, and whether a planned step can
        // still take the weight (a plan with steps left or one in the air).
        float mLean = 0.0f;
        float mCaptureOutside = 0.0f;
        bool mStepCanCatch = false;
        float mTorsoUpDot = 1.0f;
        bool mStaggerGaveUp = false; // the stagger plan gave up this step
        // Horizontal: where the weight goes (capture point - centre of
        // mass, or the torso's tilt), the facing; the feet for the knee.
        JPH::Vec3 mFallDirection = JPH::Vec3::sAxisY();
        JPH::Vec3 mFacing = JPH::Vec3::sAxisY();
        JPH::Vec3 mLeftFoot = JPH::Vec3(-8.0f, 0.0f, 0.0f);
        JPH::Vec3 mRightFoot = JPH::Vec3(8.0f, 0.0f, 0.0f);
        JPH::Vec3 mCenterOfMass = JPH::Vec3::sZero();
        JPH::Vec3 mVelocity = JPH::Vec3::sZero(); // the centre of mass's (horizontal used)
        float mFatigue = 1.0f; // share left, 0..1
        float mHealth = 1.0f; // share left, 0..1
        float mAgility = 50.0f; // the attribute
        float mWeaponControl = 0.5f; // 0..1
        bool mWeaponDrawn = false;
        bool mWeaponRight = true; // the weapon hand
        // The actor's and this catch's seed (e.g. a hash of the actor's id
        // and its catch count): the same seed gives the same catch.
        std::uint32_t mSeed = 0;
    };

    struct StumbleCatchChoice
    {
        StumbleSupport mSupport = StumbleSupport::Knee;
        // 0 = left, 1 = right: the knee's leg (the foot behind along the
        // fall) and the hand's arm (the fall's side, or the free hand).
        int mKneeSide = 0;
        int mHandSide = 0;
        JPH::Vec3 mDirection = JPH::Vec3::sAxisY(); // horizontal, normalised
        float mSeverity = 1.0f; // lean over the severity lean (>= 1)
        float mDown = 0.3f, mHold = 0.3f, mPushUp = 0.4f; // seconds
        float mReach = 1.0f; // the hips' reach toward the fall, a share of mHipsToward
        // How far down (mDipShare..1); a dip (under mContactDepth) needs no
        // contact.
        float mDepthScale = 1.0f;
        bool mNeedsContact = true;
        // Where the knee and the hand go (horizontal, world): from the
        // centre of mass at the start plus the travel lead.
        JPH::Vec3 mLead = JPH::Vec3::sZero();
        JPH::Vec3 mKneePoint = JPH::Vec3::sZero();
        JPH::Vec3 mHandPoint = JPH::Vec3::sZero();
        const char* mCause = "lean"; // "lean", "tilt", "capture" or "gave_up"
        bool hand() const { return mSupport != StumbleSupport::Knee; }
        bool knee() const { return mSupport != StumbleSupport::Hand; }
    };

    // The lean measure: the horizontal distance of the centre of mass
    // outside the segment between the feet, over its height above them.
    float stumbleLean(JPH::Vec3Arg centerOfMass, JPH::Vec3Arg left, JPH::Vec3Arg right);
    // The horizontal distance of a point outside that segment.
    float stumbleOutside(JPH::Vec3Arg point, JPH::Vec3Arg left, JPH::Vec3Arg right);

    // Whether to catch instead of stepping on or falling, and how.
    std::optional<StumbleCatchChoice> judgeStumbleCatch(const StumbleCatchInput& input, const StumbleCatchSettings& settings);

    struct StumbleCatchOutput
    {
        StumblePhase mPhase = StumblePhase::None;
        float mDepth = 0.0f; // 0..1, how far down
        float mDrop = 0.0f; // pelvis drop (u)
        JPH::Vec3 mHips = JPH::Vec3::sZero(); // hips offset toward the fall (u)
        bool mHandReach = false; // the hand braces for the ground
        bool mKneeDown = false; // the knee's leg folds to the ground
        float mToppleUpDot = 0.5f; // the topple line now
        float mRootStrength = 1.0f; // the share of the soft root's hold left (mRootYield..1)
        float mStanceStrength = 1.0f; // the standing legs' torque share (mStanceYield..1)
        float mTrunkLean = 0.0f; // radians toward mDirection
        float mHeadUp = 0.0f; // radians, chin up (away from the ground)
        float mFreeArmOut = 0.0f; // radians, the free arm out opposite the fall
        JPH::Vec3 mDirection = JPH::Vec3::sZero(); // the fall's, horizontal unit
        // The body leads and the capsule follows the pelvis (while active).
        bool mBodyLeads = false;
        // The supporting arm: its torque scale and the elbow's give (rad).
        float mArmStiffness = 1.0f;
        float mElbowBend = 0.0f;
        bool mEnded = false; // over this step: see mOutcome
        // "up" (pushed back up), "dip" (a dip ended), "fell" (no contact in
        // time, or a breaking blow): the caller decides the fall.
        const char* mOutcome = nullptr;
    };

    class StumbleCatch
    {
    public:
        // `groundDrop`: how far the pelvis must go down for the support to
        // reach the probed ground at its point (the engine's measure; slopes
        // and stairs), < 0 = not known (the settings' drop). Kept within
        // 0.4-1.8 x the settings' drop (a hand: up to 2 x).
        void begin(const StumbleCatchChoice& choice, const StumbleCatchSettings& settings, float groundDrop = -1.0f);
        // One step. `supportTouching`: the knee or hand is on the ground.
        // `pelvisDrop`: how far the pelvis has measurably gone down since the
        // catch began (u), < 0 = not measured (taken as keeping up).
        StumbleCatchOutput step(float dt, bool supportTouching, float pelvisDrop);
        StumbleCatchOutput step(float dt, bool supportTouching) { return step(dt, supportTouching, -1.0f); }
        // A blow's body speed change during the catch: true when it breaks
        // the catch (the next step ends it with outcome fell).
        bool blow(float dv);
        // A fall was decided (or the body was released): the catch is over.
        void abort();
        bool active() const { return mPhase != StumblePhase::None; }
        StumblePhase phase() const { return mPhase; }
        const StumbleCatchChoice& choice() const { return mChoice; }
        float time() const { return mTime; } // since the catch began
        bool touched() const { return mContactTime >= 0.0f; }
        float dropFull() const { return mDropFull; }

    private:
        StumbleCatchOutput finish(const char* outcome);
        StumbleCatchSettings mSettings;
        StumbleCatchChoice mChoice;
        StumblePhase mPhase = StumblePhase::None;
        float mPhaseTime = 0.0f;
        float mTime = 0.0f;
        float mDepth = 0.0f;
        float mPushFrom = 1.0f;
        float mDropFull = 32.0f;
        bool mProbed = false;
        float mAtDepth = 0.0f; // s the pelvis has waited at full depth
        float mContactTime = -1.0f; // since the first contact, < 0 before
        float mBlowHold = 0.0f;
        bool mBroken = false;
        bool mMissed = false;
    };
}

#endif
