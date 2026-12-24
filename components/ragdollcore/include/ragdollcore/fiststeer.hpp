#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_FISTSTEER_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_FISTSTEER_HPP

#include <ragdollcore/cutwheel.hpp>
#include <ragdollcore/fistcontrol.hpp>

#include <array>
#include <optional>

namespace RagdollCore
{
    // Weapon-parity bare-hand punch & Aim Wheel controller:
    //   - Quick LMB tap: fires crisp alternating 1-2-3-4 boxing combos with
    //     overlapping jab -> cross cadence (left jab -> right cross -> left hook
    //     -> heavy finisher), keeping camera look completely free.
    //   - LMB hold + mouse drag (360 deg Aim Wheel): pulls the matching hand out
    //     along the 8-sector boxing wheel (Right/Left Hook, Right/Left Overhand,
    //     Right/Left Long Cross, Right/Left/Center Uppercut or crouched Body Rip).
    //     Flicking back across against the draw throws the wound punch at full
    //     drawn power (and lets you keep holding LMB to chain another wind-up);
    //     gently releasing LMB cancels back to guard with zero punch (exact
    //     weapon Aim Wheel parity).
    //   - RMB is dedicated to Forearm Shell Guard / Timed Palm-Deflect / Shove.
    //
    // Frame: the cut wheel's (the chest centre, x right, y forward, z up).
    // The left hand runs the right's lines mirrored across the body.
    // Pure: no engine types.

    struct FistSteerSettings
    {
        float mRate = 24.0f; // 1/s: how fast the visual coil tracks the wheel drag
        float mChargeDraw = 10.0f; // extra draw along wind-up at full coil (u)
        float mChargeCoil = 0.50f; // trunk coil at full charge (radians)
        UnarmedStance mStance = UnarmedStance::Boxing;
        float mSingleTap = 0.15f; // s: legacy config compatibility
        float mSingleCharge = 0.27f; // s: legacy config compatibility
        float mComboReset = 0.90f; // s idle before combo resets to Beat 0 (lead jab)
        float mComboMinGap = 0.24f; // dynamic min s between combo beats (from planner)
        // Full weapon-parity Aim Wheel drag/flick parameters (raw mouse counts):
        float mDragCounts = 320.0f; // mouse travel to full 3-chevron wind-up
        float mMinFlickDraw = 0.22f; // min fraction of mDragCounts before a flick throws
        float mFlickCounts = 72.0f; // inward travel against draw to commit punch
        float mFlickSpeed = 1050.0f; // counts/s inward speed for fast snap-flick commit
        float mFlickWindow = 0.14f; // s window for flick inward travel
        float mSettleSpeed = 450.0f; // counts/s mouse speed below which re-wind unlocks
        float mSettleTime = 0.08f; // s quiet time after flick before winding next punch
        // When true (live 500 ms tap-vs-hold), releasing an undragged hold cancels
        // cleanly back to guard instead of throwing an accidental quick jab.
        bool mCancelUndraggedHold = false;
    };

    struct FistSteerPress
    {
        bool mHeld = false; // LMB held in Aim Wheel drag mode
        bool mTap = false; // quick LMB click pulse (1-2 combo beat)
        bool mBusy = false; // this hand is in Wind, Cut, or Hold (not yet retracting)
        bool mBlocksOpposite = false; // this hand is still in Wind or early Cut (< 75%), blocking opposite launch
        bool mCancel = false; // press ended by menu / focus loss: cancels drag cleanly
        float mHoldLead = 0.0f;
    };

    struct FistSteerInput
    {
        float mDt = 1.0f / 60.0f;
        FistSteerPress mLeft, mRight;
        // When true, mLeft (LMB) independently drives FistHand::Left and mRight (RMB)
        // independently drives FistHand::Right for both quick taps and 360-deg Aim Wheel
        // coils/flicks. When false, legacy single-button input on mRight alternates hands.
        bool mDualHandButtons = false;
        bool mBlocked = false; // guard, shove, or trapped arm: drops wheel drag & queue
        bool mCrouched = false; // sneaking: directs straights & down-wheel punches to the body
        float mMoveSide = 0.0f, mMoveForward = 0.0f; // -1..1: right, forward
        // Crosshair zone on foe (or pitch): 1 = head/high, 0 = chest/mid, -1 = body/low.
        int mAimZone = 0;
        // Mouse delta in raw counts (sensitivity 1) during Aim Wheel drag (x right, y up).
        float mDragRight = 0.0f;
        float mDragUp = 0.0f;
    };

    // Visual held-coil pose for a charging/winding fist (chest-centre frame).
    struct FistSteerHold
    {
        JPH::Vec3 mHand = JPH::Vec3::sZero();
        JPH::Vec3 mPole = -JPH::Vec3::sAxisZ();
        float mTwist = 0.0f; // chest turn, radians
        float mAngle = 0.0f, mAmount = 0.0f; // wheel angle & coil depth (0..1)
    };

    struct FistSteerPunch
    {
        FistHand mHand = FistHand::Right;
        std::size_t mLine = 0; // index into fistLines() (left mirrors it)
        PunchKind mKind = PunchKind::Straight;
        float mPower = 0.0f; // 0 quick punch .. 1 full power coil
        bool mWound = false; // thrown from an Aim Wheel wind-up flick
        float mCoilPrewound = 0.0f; // 0..1 actual visual shoulder coil achieved before flick
        bool mRapidCombo = false; // buffered tap combo beat
        bool mIsJab = false; // fast lead jab beat (dedicated jab curve, tight 1->2 gap)
        bool mIsFinisher = false; // 4th-beat combo finisher or heavy wheel haymaker
        int mComboBeat = 0; // 0..3 combo step index for bob/weave accents
        JPH::Vec3 mFrom = JPH::Vec3::sZero(); // coil release origin in chest frame
    };

    struct FistWheelSector
    {
        FistHand mHand = FistHand::Right;
        std::size_t mLine = 0;
        PunchKind mKind = PunchKind::Straight;
        float mHoldAngle = 0.0f; // canonical right-hand angle in fistLines()
    };

    // Maps any 360 deg Aim Wheel drag angle (radians, 0 = right, pi/2 = up)
    // to the natural boxing hand & punch line (legacy single-button mode).
    FistWheelSector fistWheelSector(float dragAngle, FistHand neutralHand, bool crouched);

    // Maps any 360 deg Aim Wheel drag angle (radians, 0 = right, pi/2 = up)
    // locked to a specific hand (LMB = Left, RMB = Right): pulling outside coils
    // a hook, up-outside a long cross, up an overhand, across-chest a backfist,
    // low-inside a body rip, and down an uppercut (or body rip when crouched).
    FistWheelSector fistWheelSectorForHand(float dragAngle, FistHand hand, bool crouched);

    struct FistSteerOutput
    {
        std::optional<FistSteerHold> mLeft, mRight;
        std::optional<FistSteerPunch> mLeftPunch, mRightPunch;
        // HUD charge bars (legacy fallback, -1 when using Aim Wheel reticle).
        std::array<float, 2> mCharge{ -1.0f, -1.0f };
        std::array<PunchKind, 2> mKind{ PunchKind::Straight, PunchKind::Straight };
        // Full weapon-parity Aim Wheel reticle telemetry:
        bool mWheelActive = false; // true while holding/dragging on the 360 deg Aim Wheel
        float mWheelX = 0.0f; // normalized -1..1 right
        float mWheelY = 0.0f; // normalized -1..1 up
        float mWheelAngle = 0.0f; // drag angle (radians, 0 = right, pi/2 = up)
        float mWheelDraw = 0.0f; // 0..1 draw fraction (chevron charge)
        FistHand mWheelHand = FistHand::Right;
        std::size_t mWheelLine = 0;
        PunchKind mWheelKind = PunchKind::Straight;
    };

    // The fist line's index a punch kind is thrown on (fistLines()).
    std::size_t fistLineIndex(PunchKind kind);
    // The punch kind of a fist line (its timing and its name in the log).
    PunchKind fistLineKind(const AttackLine& line);

    // Visual coil pose along the wind-up of the wheel at `angle` (right-hand sense),
    // lifted slightly out of guard at rest so charging reads immediately.
    FistSteerHold fistHoldPlace(FistHand hand, float angle, float amount);

    class FistSteer
    {
    public:
        FistSteerOutput step(const FistSteerInput& input, const FistSteerSettings& settings = {});
        bool holding(FistHand hand) const { return mWheelHeld && mCoilHand == hand; }
        bool wheelActive() const noexcept { return mWheelHeld; }
        int comboIndex() const noexcept { return mComboIndex; }
        void reset();

    private:
        int mComboIndex = 0;
        float mSinceComboPunch = 1.0e9f;
        FistHand mNextHand = FistHand::Left;
        FistHand mCoilHand = FistHand::Right;
        std::optional<FistHand> mWheelOwner;
        std::optional<FistHand> mLastThrownHand;
        bool mWasHeld = false;
        std::array<bool, 2> mWasHandHeld{ false, false };
        bool mWheelHeld = false;
        // 360 deg Aim Wheel drag state (mouse counts):
        float mWheelX = 0.0f;
        float mWheelY = 0.0f;
        float mPeakX = 0.0f;
        float mPeakY = 0.0f;
        float mPeakDraw = 0.0f;
        float mShownAmount = 0.0f;
        float mStrokeVX = 0.0f;
        float mStrokeVY = 0.0f;
        float mInwardTravel = 0.0f;
        float mInwardClock = 0.0f;
        bool mAwaitSettle = false;
        bool mWheelDragged = false;
        bool mWheelFlicked = false;
        float mSettleClock = 0.0f;
        float mSinceFlick = 0.0f;
        FistHand mNeutralHoldHand = FistHand::Right;
        std::optional<FistSteerPunch> mQueued;
        float mQueuedAge = 0.0f;
    };
}

#endif
