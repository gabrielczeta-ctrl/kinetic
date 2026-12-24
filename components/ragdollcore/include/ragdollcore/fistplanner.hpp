#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_FISTPLANNER_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_FISTPLANNER_HPP

#include <ragdollcore/cutwheel.hpp>
#include <ragdollcore/fistcontrol.hpp>
#include <ragdollcore/fiststeer.hpp>
#include <ragdollcore/palmparry.hpp>

#include <array>
#include <cstdint>
#include <optional>
#include <string_view>

namespace RagdollCore
{
    // Symmetric two-hand bare-fist strike & stance planner for both player and
    // NPCs. Replaces the split WheelPlanner (right) + manual strikes.inl (left)
    // state machines so both hands share identical timing, skill/fatigue cadence
    // scaling, trajectory evaluation, stance combos, and Footfall lunge intent.
    // Pure: no engine types.

    enum class FistHandStage : std::uint8_t
    {
        Guard = 0,
        Wind = 1,
        Cut = 2,
        Hold = 3,
        Recover = 4,
    };

    struct UnarmedStringStep
    {
        FistHand mHand = FistHand::Left;
        const char* mLineName = "cross";
        PunchKind mKind = PunchKind::Straight;
        bool mIsJab = false;
        bool mIsFinisher = false;
        float mMinWind = 0.22f; // readable physical windup for NPC openers/combos
        float mPower = 0.0f;
    };

    struct UnarmedString
    {
        const char* mName = "jab_cross_hook";
        int mLength = 3;
        std::array<UnarmedStringStep, 4> mSteps{};
    };

    // Deterministic learnable multi-hand unarmed combo string per NPC stance.
    const UnarmedString& selectUnarmedString(
        UnarmedStance stance, std::uint32_t fighterKey, std::uint32_t exchangeIndex) noexcept;

    UnarmedStringStep unarmedStringStepAt(const UnarmedString& seq, int stepIndex) noexcept;

    // Priority bucket for a victim body under a bare-fist sweep: raised shield
    // or guarded weapon first, body second, lowered shield only if the body was
    // missed, and unguarded weapon or inactive held items in neither list.
    enum class FistSweepBucket : std::uint8_t
    {
        Skip = 0,
        Guard = 1,
        Body = 2,
        PassiveShield = 3,
    };

    struct FistSweepTargetPart
    {
        bool mIsWeapon = false;
        bool mWeaponActive = false;
        bool mIsShield = false;
        bool mShieldActive = false;
        bool mGuardActive = false;
        bool mGuardPassed = false;
    };

    FistSweepBucket classifyFistSweepTarget(const FistSweepTargetPart& part) noexcept;

    enum class FistMetKind : std::uint8_t
    {
        None = 0,
        Body = 1,
        Guard = 2,
        Shield = 3,
    };

    const char* fistMetKindName(FistMetKind kind) noexcept;

    // Probability (0..0.90) that an unarmed NPC commits a wound power punch
    // instead of a quick jab, from Hand-to-Hand skill (0..100), fatigue ratio
    // (0..1), and the string beat's role. Exhausted NPCs (< 0.20 fatigue) throw jabs.
    float npcPowerPunchChance(float h2hSkill, float fatigueRatio, const UnarmedStringStep& step) noexcept;

    // Builds either a quick jab or a wound power FistSteerPunch for an unarmed
    // NPC beat so it runs through the same startPunch path as the player's fists.
    FistSteerPunch chooseNpcFistPunch(
        const UnarmedStringStep& step, int comboBeat, float h2hSkill, float fatigueRatio, float draw01) noexcept;

    // Hand-to-Hand skill cadence multiplier:
    //   skill  0 -> 0.76x, skill 30 -> 1.00x (vanilla Morrowind H2H ~0.53 s/punch),
    //   skill 100 -> 2.00x (~0.26 s/punch rapid master boxing flurry).
    float fistSkillCadenceScale(float h2hSkill) noexcept;

    // Symmetrical per-punch timing for BOTH left and right hands, incorporating
    // jab-vs-cross rhythm, stance speed, Hand-to-Hand skill cadence (1x vanilla
    // at level 30, 2x at level 100), and fatigue.
    PunchTiming computeSymmetricFistTiming(PunchKind kind, bool isJab, bool isFinisher, float power, float control,
        float h2hSkill, float fatigueRatio, UnarmedStance stance, bool rapidCombo, float coilPrewound = 0.0f,
        float speedScale = 1.0f) noexcept;

    // Recommended minimum inter-punch combo gap (seconds) after launching a punch,
    // creating distinct "pop-CRACK-BOOM" jab -> cross -> hook -> finisher rhythm.
    float computeFistComboGap(PunchKind kind, bool isJab, bool isFinisher, float h2hSkill, float fatigueRatio,
        UnarmedStance stance, float speedScale = 1.0f) noexcept;

    struct FistPlannerInput
    {
        float mDt = 1.0f / 60.0f;
        bool mPlayer = false;
        bool mGuardActive = false;
        bool mTimedParryWindow = false;
        bool mShoveActive = false;
        bool mBlocked = false;
        bool mCrouched = false;
        UnarmedStance mStance = UnarmedStance::Boxing;
        float mSkill = 40.0f; // 0..100 Hand-to-Hand skill
        float mControl = 0.7f; // 0..1 overall combat control
        float mFatigue = 1.0f; // 0..1 current/max fatigue
        float mThroughShare = 0.35f; // hook/uppercut follow-through share
        float mSpeedScale = 1.0f; // from KineticCombatConfig [hand_to_hand].combo_speed_scale
        float mWoundMinCut = 0.14f; // minimum cut seconds on wound hooks/uppercuts
        std::array<JPH::Vec3, 2> mShoulder{ JPH::Vec3(-11.5f, 0.0f, 8.0f), JPH::Vec3(11.5f, 0.0f, 8.0f) };
        std::array<float, 2> mArmLength{ 34.0f, 34.0f };
        // Player steered punches & coil holds from FistSteer:
        std::optional<FistSteerHold> mLeftHold;
        std::optional<FistSteerHold> mRightHold;
        std::optional<FistSteerPunch> mLeftPunch;
        std::optional<FistSteerPunch> mRightPunch;
        // Active palm-parry override poses (left, right) when guarding + deflecting:
        std::array<std::optional<JPH::Vec3>, 2> mPalmHand;
        std::array<JPH::Vec3, 2> mPalmPole{ -JPH::Vec3::sAxisZ(), -JPH::Vec3::sAxisZ() };
        bool mPalmOverride = false;
        // NPC strike trigger: pulse true on rising edge of AI strike request.
        bool mNpcStrikePulse = false;
        std::uint32_t mNpcFighterKey = 0;
        float mNpcOpenerMinWind = 0.24f;
        float mNpcComboChance = 0.65f; // 0..1 probability of chaining beats 2 & 3
        // Jab-sets-up-the-cross synergy: true while a recent unblocked lead jab
        // has primed the follow-up rear cross / power punch for a speed & stagger pop.
        bool mJabPrimed = false;
        // Dynamic switch-hitter stance polarity: -1 = orthodox (left lead),
        // +1 = southpaw (right lead), 0 = square symmetric guard.
        float mStanceSign = -1.0f;
    };

    struct FistHandOutput
    {
        FistHandStage mStage = FistHandStage::Guard;
        JPH::Vec3 mHand = JPH::Vec3::sZero(); // chest-centre frame
        JPH::Vec3 mPole = -JPH::Vec3::sAxisZ();
        JPH::Vec3 mKnuckleDir = JPH::Vec3::sAxisY();
        float mStageProgress = 0.0f; // 0..1 within current stage
        float mTwistDegrees = 0.0f;
        float mPower = 0.0f;
        PunchKind mKind = PunchKind::Straight;
        std::size_t mLineIndex = 0;
        bool mIsJab = false;
        bool mIsFinisher = false;
        bool mJabFollowUp = false; // launched into a jab-primed setup window (+speed/+stagger!)
        bool mStriking = false; // live contact window
        bool mPeakCommitted = false; // mid-cut through extension hold
        bool mJustStartedCut = false; // rising edge for swish audio / fatigue / serial
        float mSwishSize = 0.6f;
        float mFatigueShare = 0.8f;
        std::uint64_t mSwingSerial = 0;
        int mComboBeat = 0;
    };

    struct FistPlannerOutput
    {
        std::array<FistHandOutput, 2> mHands{}; // 0 = Left, 1 = Right
        float mTrunkTwistRadians = 0.0f; // combined chest twist (+ right shoulder back)
        bool mAnyAttacking = false; // Wind, Cut, or Hold on either hand
        bool mAnyActive = false; // any non-Guard stage on either hand
        std::array<bool, 2> mHandBusy{ false, false }; // Wind, Cut, or Hold (not yet retracting)
        std::array<bool, 2> mBlocksOpposite{ false, false }; // Wind or early Cut (< 75%), allowing overlapping 1-2!
        bool mConsumedJabPrime = false; // true on the step a jab-primed follow-up launches
        // Footfall-coupled step-in lunge intent:
        int mLungeHand = -1; // -1 none, 0 left, 1 right
        bool mLungeInWind = false;
        bool mLungeInCut = false;
        float mLungeWindProgress = 0.0f;
        float mLungeCutProgress = 0.0f;
        float mLungePower = 0.0f; // 0..1 (higher for crosses/hooks/power/finishers)
        float mLungeSideBias = 0.0f; // -1..+1 slight lateral angle-off on hooks
        bool mLungeIsJab = false;
        // Bob/weave trigger when a new punch starts:
        bool mBobTriggered = false;
        int mBobBeat = 0;
        bool mBobPower = false;
        // Recommended combo gap after the most recent punch launched:
        float mLastComboGap = 0.28f;
    };

    class FistStrikePlanner
    {
    public:
        FistPlannerOutput step(const FistPlannerInput& input);

        // Interrupts any active punch on `hand` (or both when hand < 0),
        // e.g. when palm-deflected or guard-broken, and eases back to guard.
        void knockBack(int hand, const JPH::Vec3& offsetChest, bool endStroke = true);

        // Triggers a crisp 0.24 s outward open-palm deflect sweep on `side`
        // (0 = left, 1 = right) when a timed bare-hand parry lands.
        void triggerParryDeflect(int side);

        bool parryDeflectActive(std::size_t side) const noexcept
        {
            return side < 2 && mHands[side].mParrySweepTime > 0.0f;
        }

        void reset();

        FistHandStage stage(std::size_t side) const noexcept
        {
            return side < 2 ? mHands[side].mStage : FistHandStage::Guard;
        }
        bool busy(std::size_t side) const noexcept
        {
            if (side >= 2)
                return false;
            const auto s = mHands[side].mStage;
            return s == FistHandStage::Wind || s == FistHandStage::Cut || s == FistHandStage::Hold;
        }
        // True while this hand is still in Wind or early Cut (< 75%), preventing
        // the opposite hand from launching too early; once past 75% Cut/Hold/Recover,
        // the opposite hand can overlap its wind-up for a crisp "POP-CRACK!" 1-2!
        bool blocksOpposite(std::size_t side) const noexcept
        {
            if (side >= 2)
                return false;
            const auto& h = mHands[side];
            if (h.mStage == FistHandStage::Wind)
                return true;
            if (h.mStage == FistHandStage::Cut)
            {
                const float cut = std::max(1e-3f, h.mTiming.mCut);
                const float progress = (h.mTime - h.mTiming.mWind) / cut;
                return progress < 0.72f;
            }
            return false;
        }
        bool anyBusy() const noexcept { return busy(0) || busy(1); }
        std::uint64_t swingSerial(std::size_t side) const noexcept { return side < 2 ? mHands[side].mSerial : 0u; }
        float activePower(std::size_t side) const noexcept { return side < 2 ? mHands[side].mPower : 0.0f; }
        PunchKind activeKind(std::size_t side) const noexcept
        {
            return side < 2 ? mHands[side].mKind : PunchKind::Straight;
        }
        bool activeIsJab(std::size_t side) const noexcept { return side < 2 ? mHands[side].mIsJab : false; }
        bool activeIsFinisher(std::size_t side) const noexcept { return side < 2 ? mHands[side].mIsFinisher : false; }
        bool activeIsJabFollowUp(std::size_t side) const noexcept
        {
            return side < 2 ? mHands[side].mJabFollowUp : false;
        }
        float lastComboGap() const noexcept { return mLastComboGap; }

    private:
        struct HandState
        {
            FistHandStage mStage = FistHandStage::Guard;
            std::size_t mLineIndex = 0;
            PunchKind mKind = PunchKind::Straight;
            bool mIsJab = false;
            bool mIsFinisher = false;
            bool mJabFollowUp = false;
            bool mWound = false;
            bool mRapidCombo = true;
            float mPower = 0.0f;
            int mComboBeat = 0;
            PunchTiming mTiming{};
            float mTime = 0.0f;
            bool mCutStarted = false;
            std::optional<JPH::Vec3> mFrom;
            JPH::Vec3 mLastHand = JPH::Vec3::sZero();
            JPH::Vec3 mLastPole = -JPH::Vec3::sAxisZ();
            bool mHasLastPose = false;
            JPH::Vec3 mKnockOffset = JPH::Vec3::sZero();
            float mKnockTime = 0.0f;
            float mParrySweepTime = 0.0f; // > 0 while playing active outward palm-parry sweep
            std::uint64_t mSerial = 0;
        };

        void startPunch(std::size_t side, const FistSteerPunch& punch, const FistPlannerInput& input,
            bool isNpcOpener, float npcMinWind, FistPlannerOutput& output);

        static JPH::Vec3 guardHandChest(std::size_t side, UnarmedStance stance, const JPH::Vec3& shoulder,
            float armLength, bool tightShell, float stanceSign = -1.0f);
        static JPH::Vec3 guardPoleChest(std::size_t side, UnarmedStance stance, bool tightShell);

        std::array<HandState, 2> mHands{};
        float mLastComboGap = 0.28f;
        float mGuardRaiseTime = 0.0f;
        bool mWasGuarding = false;
        // NPC learnable multi-hand string state:
        std::uint32_t mNpcExchangeIndex = 0;
        int mNpcStringStep = 0;
        int mNpcChainRemaining = 0;
        float mNpcChainWait = 0.0f;
        std::uint32_t mNpcRng = 0x9E3779B9u;
    };
}

#endif
