#include <ragdollcore/fiststeer.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace RagdollCore
{
    namespace
    {
        constexpr float sTau = 2.0f * std::numbers::pi_v<float>;
        // A press shows: the resting coiled fist lifts slightly out of guard.
        const JPH::Vec3 sReadyLift(0.0f, 4.0f, 1.0f);

        float wrap(float a)
        {
            a = std::fmod(a, sTau);
            return a < 0.0f ? a + sTau : a;
        }

        std::size_t findFistLine(std::string_view name)
        {
            const WheelLines& lines = fistLines();
            for (std::size_t i = 0; i < lines.size(); ++i)
                if (lines[i].mName == name)
                    return i;
            return 0;
        }

        void windAt(const AttackLine& line, float s, JPH::Vec3& hand, JPH::Vec3& pole, float& twistDegrees)
        {
            const auto& keys = line.mWind;
            if (keys.empty())
                return;
            s = std::clamp(s, 0.0f, 1.0f);
            std::size_t i = 0;
            while (i + 2 < keys.size() && s > keys[i + 1].mS)
                ++i;
            const ChamberKey& a = keys[i];
            const ChamberKey& b = keys[std::min(i + 1, keys.size() - 1)];
            const float t = std::clamp((s - a.mS) / std::max(1e-4f, b.mS - a.mS), 0.0f, 1.0f);
            hand = a.mHand + (b.mHand - a.mHand) * t;
            pole = (a.mPole + (b.mPole - a.mPole) * t).NormalizedOr(a.mPole);
            twistDegrees = a.mTwistDegrees + (b.mTwistDegrees - a.mTwistDegrees) * t;
        }
    }

    std::size_t fistLineIndex(PunchKind kind)
    {
        const std::string_view name = fistLineName(kind);
        const WheelLines& lines = fistLines();
        for (std::size_t i = 0; i < lines.size(); ++i)
            if (lines[i].mName == name)
                return i;
        return 0;
    }

    PunchKind fistLineKind(const AttackLine& line)
    {
        if (line.mName == "hook" || line.mName == "backfist" || line.mName == "overhand hook"
            || line.mName == "overhand")
            return PunchKind::Hook;
        if (line.mName == "uppercut")
            return PunchKind::Uppercut;
        if (line.mName == "body")
            return PunchKind::Body;
        return PunchKind::Straight;
    }

    FistWheelSector fistWheelSector(float dragAngle, FistHand neutralHand, bool crouched)
    {
        const WheelLines& lines = fistLines();
        const float a = wrap(std::isfinite(dragAngle) ? dragAngle : 0.0f);
        constexpr float eighth = sTau / 8.0f;
        const int sector = static_cast<int>(std::floor((a + 0.5f * eighth) / eighth)) % 8;

        const auto make = [&](FistHand hand, std::string_view name, PunchKind kind) -> FistWheelSector {
            const std::size_t idx = findFistLine(name);
            return { hand, idx, kind, lines[idx].angle() };
        };

        // Natural 360-deg boxing Aim Wheel (drag direction matches physical coil!):
        //   0 (Right,      0 deg): Right Hook       -> flick Left
        //   1 (Up-Right,  45 deg): Right Long Cross -> flick Down-Left
        //   2 (Up,        90 deg): Heavy Overhand   -> flick Down (neutralHand)
        //   3 (Up-Left,  135 deg): Left Long Cross  -> flick Down-Right
        //   4 (Left,     180 deg): Left Hook        -> flick Right
        //   5 (Down-Left,225 deg): Left Uppercut (or Body Rip when crouched) -> flick Up-Right
        //   6 (Down,     270 deg): Uppercut (or Body Rip when crouched)      -> flick Up
        //   7 (Down-Right,315 deg): Right Uppercut (or Body Rip when crouched)-> flick Up-Left
        const std::string_view lowLine = crouched ? "body" : "uppercut";
        const PunchKind lowKind = crouched ? PunchKind::Body : PunchKind::Uppercut;
        switch (sector)
        {
            case 0:
                return make(FistHand::Right, "hook", PunchKind::Hook);
            case 1:
                return make(FistHand::Right, "long cross", PunchKind::Straight);
            case 2:
                return make(neutralHand, "overhand", PunchKind::Hook);
            case 3:
                return make(FistHand::Left, "long cross", PunchKind::Straight);
            case 4:
                return make(FistHand::Left, "hook", PunchKind::Hook);
            case 5:
                return make(FistHand::Left, lowLine, lowKind);
            case 6:
                return make(neutralHand, lowLine, lowKind);
            case 7:
            default:
                return make(FistHand::Right, lowLine, lowKind);
        }
    }

    FistWheelSector fistWheelSectorForHand(float dragAngle, FistHand hand, bool crouched)
    {
        const WheelLines& lines = fistLines();
        const float raw = wrap(std::isfinite(dragAngle) ? dragAngle : 0.0f);
        // Mirror horizontally for the left hand so local angle 0 deg is always
        // pulling that hand wide to its outside (left for Left, right for Right)
        // and 180 deg is always pulling across the chest!
        const float local = (hand == FistHand::Left) ? wrap(std::numbers::pi_v<float> - raw) : raw;
        constexpr float eighth = sTau / 8.0f;
        const int sector = static_cast<int>(std::floor((local + 0.5f * eighth) / eighth)) % 8;

        const auto make = [&](std::string_view name, PunchKind kind) -> FistWheelSector {
            const std::size_t idx = findFistLine(name);
            return { hand, idx, kind, lines[idx].angle() };
        };

        const std::string_view lowLine = crouched ? "body" : "uppercut";
        const PunchKind lowKind = crouched ? PunchKind::Body : PunchKind::Uppercut;
        switch (sector)
        {
            case 0: // Outside (drag Left for LMB, Right for RMB): Wide Hook
                return make("hook", PunchKind::Hook);
            case 1: // Up-Outside: Long Cross power straight
                return make("long cross", PunchKind::Straight);
            case 2: // Straight Up: Heavy Overhand
                return make("overhand", PunchKind::Hook);
            case 3: // Up-Inside: High Overhand Hook
                return make("overhand hook", PunchKind::Hook);
            case 4: // Across-Chest (Inside): Whip Backfist
                return make("backfist", PunchKind::Hook);
            case 5: // Down-Inside: Compact Body Rip
                return make("body", PunchKind::Body);
            case 6: // Straight Down: Uppercut (or Body Rip crouched)
                return make(lowLine, lowKind);
            case 7: // Down-Outside: Scooping Uppercut (or Body Rip crouched)
            default:
                return make(lowLine, lowKind);
        }
    }

    FistSteerHold fistHoldPlace(FistHand hand, float angle, float amount)
    {
        FistSteerHold hold;
        hold.mAngle = wrap(std::isfinite(angle) ? angle : 0.0f);
        hold.mAmount = std::isfinite(amount) ? std::clamp(amount, 0.0f, 1.0f) : 0.0f;
        const WheelLines& lines = fistLines();
        const WheelSlot slot = wheelSlot(hold.mAngle);
        JPH::Vec3 handA = JPH::Vec3::sZero(), handB = JPH::Vec3::sZero();
        JPH::Vec3 poleA = -JPH::Vec3::sAxisZ(), poleB = -JPH::Vec3::sAxisZ();
        float twistA = 0.0f, twistB = 0.0f;
        windAt(lines[slot.mFirst], hold.mAmount, handA, poleA, twistA);
        windAt(lines[slot.mSecond], hold.mAmount, handB, poleB, twistB);
        hold.mHand = handA + (handB - handA) * slot.mWeight + sReadyLift * (1.0f - hold.mAmount);
        hold.mPole = (poleA + (poleB - poleA) * slot.mWeight).NormalizedOr(poleA);
        hold.mTwist = (twistA + (twistB - twistA) * slot.mWeight) * (sTau / 360.0f);
        if (hand == FistHand::Left)
        {
            hold.mHand = JPH::Vec3(-hold.mHand.GetX(), hold.mHand.GetY(), hold.mHand.GetZ());
            hold.mPole = JPH::Vec3(-hold.mPole.GetX(), hold.mPole.GetY(), hold.mPole.GetZ());
            hold.mTwist = -hold.mTwist;
        }
        return hold;
    }

    void FistSteer::reset()
    {
        mComboIndex = 0;
        mSinceComboPunch = 1.0e9f;
        mNextHand = FistHand::Left;
        mCoilHand = FistHand::Right;
        mWheelOwner.reset();
        mLastThrownHand.reset();
        mWasHeld = false;
        mWasHandHeld = { false, false };
        mWheelHeld = false;
        mWheelX = mWheelY = 0.0f;
        mPeakX = mPeakY = 0.0f;
        mPeakDraw = 0.0f;
        mShownAmount = 0.0f;
        mStrokeVX = mStrokeVY = 0.0f;
        mInwardTravel = 0.0f;
        mInwardClock = 0.0f;
        mAwaitSettle = false;
        mWheelDragged = false;
        mWheelFlicked = false;
        mSettleClock = 0.0f;
        mSinceFlick = 0.0f;
        mNeutralHoldHand = FistHand::Right;
        mQueued.reset();
        mQueuedAge = 0.0f;
    }

    FistSteerOutput FistSteer::step(const FistSteerInput& input, const FistSteerSettings& settings)
    {
        FistSteerOutput output;
        const float dt = std::isfinite(input.mDt) ? std::max(0.0f, input.mDt) : 0.0f;
        const bool dual = input.mDualHandButtons;

        const float dragCounts = std::max(60.0f, settings.mDragCounts);
        const float minFlickDraw = std::clamp(settings.mMinFlickDraw, 0.12f, 0.70f);
        const float flickCounts = std::max(25.0f, settings.mFlickCounts);
        const float flickSpeed = std::max(350.0f, settings.mFlickSpeed);
        const float flickWindow = std::max(0.05f, settings.mFlickWindow);
        const float settleSpeed = std::max(120.0f, settings.mSettleSpeed);
        const float settleTime = std::max(0.02f, settings.mSettleTime);

        const float dx = std::isfinite(input.mDragRight) ? input.mDragRight : 0.0f;
        const float dy = std::isfinite(input.mDragUp) ? input.mDragUp : 0.0f;

        mSinceComboPunch += dt;
        if (mSinceComboPunch > std::max(0.25f, settings.mComboReset))
            mComboIndex = 0;
        if (mSinceComboPunch > 5.0f)
        {
            mNextHand = FistHand::Left;
            mLastThrownHand.reset();
        }

        // Quick tap punch: in dual-hand mode, LMB throws Left and RMB throws Right;
        // in legacy single-button mode, LMB alternates Left <-> Right jabs.
        const auto makeComboPunchFor = [&](FistHand hand) -> FistSteerPunch {
            const int beat = mComboIndex % 4;
            FistSteerPunch p;
            p.mHand = hand;
            if (input.mCrouched)
            {
                p.mKind = PunchKind::Body;
                p.mLine = findFistLine("body");
                p.mIsJab = false;
            }
            else
            {
                p.mKind = PunchKind::Straight;
                p.mLine = findFistLine("cross");
                p.mIsJab = true;
            }
            p.mIsFinisher = false;
            p.mPower = 0.0f;
            p.mWound = false;
            p.mCoilPrewound = 0.0f;
            p.mRapidCombo = true;
            p.mComboBeat = beat;
            return p;
        };

        const auto resolveSector = [&](float dragAngle) -> FistWheelSector {
            if (dual && mWheelOwner)
                return fistWheelSectorForHand(dragAngle, *mWheelOwner, input.mCrouched);
            return fistWheelSector(dragAngle, mNeutralHoldHand, input.mCrouched);
        };

        const auto clearWheel = [&]() {
            mWheelHeld = false;
            mWheelOwner.reset();
            mWheelX = mWheelY = 0.0f;
            mPeakX = mPeakY = 0.0f;
            mPeakDraw = 0.0f;
            mShownAmount = 0.0f;
            mStrokeVX = mStrokeVY = 0.0f;
            mInwardTravel = 0.0f;
            mInwardClock = 0.0f;
            mAwaitSettle = false;
            mWheelDragged = false;
            mWheelFlicked = false;
            mSettleClock = 0.0f;
            mSinceFlick = 0.0f;
        };

        // Helper to compute live coiled hand pose from a wheel sector & amount.
        const auto buildHoldPose = [&](const FistWheelSector& sector, float amount) -> FistSteerHold {
            FistSteerHold hold = fistHoldPlace(sector.mHand, sector.mHoldAngle, amount);
            const float mirror = sector.mHand == FistHand::Left ? -1.0f : 1.0f;
            if (settings.mChargeDraw > 0.0f || settings.mChargeCoil != 0.0f)
            {
                JPH::Vec3 rest = sReadyLift;
                if (sector.mHand == FistHand::Left)
                    rest = JPH::Vec3(-rest.GetX(), rest.GetY(), rest.GetZ());
                const JPH::Vec3 along = fistHoldPlace(sector.mHand, sector.mHoldAngle, 1.0f).mHand
                    - (fistHoldPlace(sector.mHand, sector.mHoldAngle, 0.0f).mHand - rest);
                if (along.LengthSq() > 1.0f && std::isfinite(settings.mChargeDraw))
                    hold.mHand += along.Normalized() * (std::max(0.0f, settings.mChargeDraw) * hold.mAmount);
                if (std::isfinite(settings.mChargeCoil))
                    hold.mTwist += mirror * settings.mChargeCoil * hold.mAmount;
            }
            return hold;
        };

        // Determine active hold channel & cancel signal:
        //   - Dual-hand mode: mLeft (LMB) owns Left hand, mRight (RMB) owns Right hand.
        //   - Legacy mode: mRight owns both via single-button alternation.
        const bool anyCancel = dual ? (input.mLeft.mCancel || input.mRight.mCancel) : input.mRight.mCancel;
        bool activeHeld = false;
        std::optional<FistHand> activeOwner;
        if (dual)
        {
            const bool leftHeld = input.mLeft.mHeld && !input.mLeft.mTap && !input.mLeft.mCancel;
            const bool rightHeld = input.mRight.mHeld && !input.mRight.mTap && !input.mRight.mCancel;
            if (mWheelOwner == FistHand::Left && leftHeld)
                activeOwner = FistHand::Left;
            else if (mWheelOwner == FistHand::Right && rightHeld)
                activeOwner = FistHand::Right;
            else if (leftHeld && !mWasHandHeld[0])
                activeOwner = FistHand::Left;
            else if (rightHeld && !mWasHandHeld[1])
                activeOwner = FistHand::Right;
            else if (leftHeld)
                activeOwner = FistHand::Left;
            else if (rightHeld)
                activeOwner = FistHand::Right;
            activeHeld = activeOwner.has_value();
        }
        else
        {
            activeHeld = input.mRight.mHeld && !input.mRight.mTap && !input.mRight.mCancel;
        }

        std::optional<FistSteerPunch> thrown;
        if (input.mBlocked || anyCancel)
        {
            clearWheel();
            mQueued.reset();
        }
        else
        {
            // Explicit quick tap pulses: in dual-hand mode, LMB -> Left, RMB -> Right.
            const bool leftTapped = dual && input.mLeft.mTap;
            const bool rightTapped = input.mRight.mTap;
            if (leftTapped || rightTapped)
            {
                if (dual)
                {
                    if (leftTapped && rightTapped)
                    {
                        const FistHand first = (mLastThrownHand == FistHand::Left) ? FistHand::Right : FistHand::Left;
                        thrown = makeComboPunchFor(first);
                    }
                    else
                    {
                        thrown = makeComboPunchFor(leftTapped ? FistHand::Left : FistHand::Right);
                    }
                    // Only clear the wheel if the tapped hand was the one currently owning it.
                    if (!activeHeld || (mWheelOwner && mWheelOwner == thrown->mHand))
                        clearWheel();
                }
                else
                {
                    thrown = makeComboPunchFor(mNextHand);
                    clearWheel();
                }
            }
            // Full weapon-parity Aim Wheel: hold + drag winds up in any direction,
            // flicking back across throws the punch, gentle release after dragging cancels cleanly!
            else if (activeHeld)
            {
                const bool switchedOwner = dual && mWheelOwner.has_value() && activeOwner != mWheelOwner;
                if (!mWasHeld || switchedOwner)
                {
                    clearWheel();
                    mWheelHeld = true;
                    mWheelOwner = activeOwner;
                    mNeutralHoldHand = activeOwner.value_or(mNextHand);
                }
                else
                {
                    mWheelHeld = true;
                    if (dual)
                        mWheelOwner = activeOwner;
                }

                // Smoothly filtered mouse velocity (counts/s) for flick detection & settle.
                const float invDt = dt > 1e-4f ? (1.0f / dt) : 60.0f;
                const float instVX = dx * invDt;
                const float instVY = dy * invDt;
                const float alphaV = dt > 0.0f ? (1.0f - std::exp(-dt / 0.032f)) : 1.0f;
                mStrokeVX += (instVX - mStrokeVX) * alphaV;
                mStrokeVY += (instVY - mStrokeVY) * alphaV;
                const float speed = std::hypot(mStrokeVX, mStrokeVY);
                const float instSpeed = std::hypot(instVX, instVY);

                if (mAwaitSettle)
                {
                    mSinceFlick += dt;
                    if (std::max(speed, instSpeed) <= settleSpeed)
                        mSettleClock += dt;
                    else
                        mSettleClock = 0.0f;
                    // Unlock re-winding once follow-through quiets down (or after 0.24 s max).
                    if (mSettleClock >= settleTime || mSinceFlick >= 0.24f)
                    {
                        mAwaitSettle = false;
                        mSettleClock = 0.0f;
                        mSinceFlick = 0.0f;
                        mNeutralHoldHand = activeOwner.value_or(mNextHand);
                    }
                }
                else
                {
                    const float prevR = std::hypot(mWheelX, mWheelY);
                    const float prevDraw = std::clamp(prevR / dragCounts, 0.0f, 1.0f);

                    if (prevDraw >= minFlickDraw && prevR > 1.0f)
                    {
                        const float ex = mWheelX / prevR;
                        const float ey = mWheelY / prevR;
                        const float dr = dx * ex + dy * ey; // negative = flicking back toward target
                        const float tx = dx - ex * dr;
                        const float ty = dy - ey * dr;
                        const float tl = std::hypot(tx, ty);
                        const float inwardV = -(mStrokeVX * ex + mStrokeVY * ey);
                        const float instInwardV = -dr * invDt;
                        const bool fastInward = dr < 0.0f && tl <= 1.75f * (-dr)
                            && (std::max(inwardV, instInwardV) >= 520.0f || (-dr) >= 22.0f);

                        if (fastInward)
                        {
                            if (mInwardTravel <= 0.0f)
                                mInwardClock = 0.0f;
                            mInwardTravel += -dr;
                            mInwardClock += dt;

                            const bool committed = (mInwardClock <= flickWindow)
                                && (mInwardTravel >= flickCounts
                                    || (std::max(inwardV, instInwardV) >= flickSpeed
                                        && mInwardTravel >= 0.65f * flickCounts));
                            if (committed)
                            {
                                const float commitX = mPeakDraw > 0.0f ? mPeakX : mWheelX;
                                const float commitY = mPeakDraw > 0.0f ? mPeakY : mWheelY;
                                const float commitDraw = std::clamp(std::max(mPeakDraw, prevDraw), minFlickDraw, 1.0f);
                                const float commitAngle = wrap(std::atan2(commitY, commitX));
                                const FistWheelSector sector = resolveSector(commitAngle);
                                const FistSteerHold liveHold = buildHoldPose(sector, std::max(0.25f, mShownAmount));

                                FistSteerPunch p;
                                p.mHand = sector.mHand;
                                p.mLine = sector.mLine;
                                p.mKind = sector.mKind;
                                p.mPower = std::clamp(0.35f + 0.65f * commitDraw, 0.35f, 1.0f);
                                p.mWound = true;
                                p.mCoilPrewound = std::clamp(std::max(mShownAmount, commitDraw), 0.0f, 1.0f);
                                p.mRapidCombo = false;
                                p.mIsJab = false;
                                p.mIsFinisher = (commitDraw >= 0.72f);
                                p.mComboBeat = mComboIndex % 4;
                                p.mFrom = liveHold.mHand;
                                thrown = p;

                                // Reset wheel & wait briefly for follow-through settle so chained drags work cleanly!
                                mWheelX = mWheelY = 0.0f;
                                mPeakX = mPeakY = 0.0f;
                                mPeakDraw = 0.0f;
                                mShownAmount = 0.0f;
                                mInwardTravel = 0.0f;
                                mInwardClock = 0.0f;
                                mAwaitSettle = true;
                                mWheelFlicked = true;
                                mSettleClock = 0.0f;
                                mSinceFlick = 0.0f;
                            }
                            else if (mInwardClock > flickWindow)
                            {
                                // Slowed mid-retraction: treat as smooth re-aiming instead of a flick.
                                mInwardTravel = 0.0f;
                                mInwardClock = 0.0f;
                                mWheelX += dx;
                                mWheelY += dy;
                            }
                        }
                        else
                        {
                            // Moving outward, rotating around the wheel, or gently retracting to re-aim.
                            mInwardTravel = 0.0f;
                            mInwardClock = 0.0f;
                            mWheelX += dx;
                            mWheelY += dy;
                        }
                    }
                    else
                    {
                        mInwardTravel = 0.0f;
                        mInwardClock = 0.0f;
                        mWheelX += dx;
                        mWheelY += dy;
                    }

                    // Clamp wheel stance point inside the full wind-up circle and track peak draw.
                    const float newR = std::hypot(mWheelX, mWheelY);
                    if (newR > dragCounts)
                    {
                        const float s = dragCounts / newR;
                        mWheelX *= s;
                        mWheelY *= s;
                    }
                    const float clampedR = std::min(newR, dragCounts);
                    const float newDraw = std::clamp(clampedR / dragCounts, 0.0f, 1.0f);
                    if (newDraw >= minFlickDraw)
                        mWheelDragged = true;
                    if (mInwardTravel <= 0.0f)
                    {
                        mPeakX = mWheelX;
                        mPeakY = mWheelY;
                        mPeakDraw = newDraw;
                    }
                }
            }
            else if (mWasHeld)
            {
                // Releasing after an Aim Wheel hold cancels cleanly back to guard
                // when mCancelUndraggedHold is set (live 500 ms hold threshold) or
                // once a wheel sector was dragged/flicked.
                if (!settings.mCancelUndraggedHold && !mWheelDragged && !mWheelFlicked)
                    thrown = makeComboPunchFor(dual ? mWheelOwner.value_or(mNextHand) : mNextHand);
                clearWheel();
            }
        }
        mWasHeld = activeHeld && !input.mBlocked && !anyCancel;
        mWasHandHeld[0] = dual && input.mLeft.mHeld && !input.mLeft.mTap && !input.mBlocked && !input.mLeft.mCancel;
        mWasHandHeld[1] = dual && input.mRight.mHeld && !input.mRight.mTap && !input.mBlocked && !input.mRight.mCancel;

        if (thrown)
        {
            if (!mQueued || thrown->mWound || (dual && mQueued->mHand != thrown->mHand))
                mQueued = thrown;
            mQueuedAge = 0.0f;
        }
        else if (mQueued && (mQueuedAge += dt) > 0.60f)
            mQueued.reset();

        // Overlapping 1-2 boxing launch: never cancel the same hand mid-flight,
        // and allow the OPPOSITE hand to start winding up as soon as the active
        // hand passes peak cut (mBlocksOpposite == false) and the dynamic beat gap elapses!
        if (mQueued)
        {
            const FistHand queuedHand = mQueued->mHand;
            const bool sameBusy = (queuedHand == FistHand::Left) ? input.mLeft.mBusy : input.mRight.mBusy;
            const bool otherBlocking = (queuedHand == FistHand::Left)
                ? (input.mRight.mBlocksOpposite || (!mQueued->mRapidCombo && input.mRight.mBusy))
                : (input.mLeft.mBlocksOpposite || (!mQueued->mRapidCombo && input.mLeft.mBusy));
            const bool alternatingOpposite = dual && mLastThrownHand.has_value() && *mLastThrownHand != queuedHand;
            const float gapScale = alternatingOpposite ? 0.85f : 1.0f;
            const float minGap = mQueued->mWound ? 0.04f : std::max(0.04f, settings.mComboMinGap * gapScale);

            if (!sameBusy && !otherBlocking && mSinceComboPunch >= minGap)
            {
                if (queuedHand == FistHand::Left)
                    output.mLeftPunch = mQueued;
                else
                    output.mRightPunch = mQueued;
                mLastThrownHand = queuedHand;
                mNextHand = (queuedHand == FistHand::Left) ? FistHand::Right : FistHand::Left;
                if (mQueued->mRapidCombo)
                    mComboIndex = (mComboIndex + 1) % 4;
                else
                    mComboIndex = 0;
                mSinceComboPunch = 0.0f;
                mQueued.reset();
            }
        }

        // Visual shoulder-coil pose & full weapon-parity Aim Wheel HUD telemetry.
        const float r = std::hypot(mWheelX, mWheelY);
        const float draw = std::clamp(r / dragCounts, 0.0f, 1.0f);
        if (mWheelHeld && !mAwaitSettle && !input.mBlocked && !anyCancel)
        {
            output.mWheelActive = true;
            output.mWheelX = std::clamp(mWheelX / dragCounts, -1.0f, 1.0f);
            output.mWheelY = std::clamp(mWheelY / dragCounts, -1.0f, 1.0f);
            output.mWheelDraw = draw;
            if (dual && mWheelOwner)
                output.mWheelHand = *mWheelOwner;

            if (r > 6.0f)
            {
                const float angle = wrap(std::atan2(mWheelY, mWheelX));
                const FistWheelSector sector = resolveSector(angle);
                output.mWheelAngle = angle;
                output.mWheelHand = sector.mHand;
                output.mWheelLine = sector.mLine;
                output.mWheelKind = sector.mKind;

                const bool handBusy = (sector.mHand == FistHand::Left) ? input.mLeft.mBusy : input.mRight.mBusy;
                if (!handBusy)
                {
                    mCoilHand = sector.mHand;
                    const float targetAmt = std::clamp(0.14f + 0.86f * draw, 0.0f, 1.0f);
                    const float k = 1.0f - std::exp(-std::max(1.0f, settings.mRate) * dt);
                    mShownAmount += (targetAmt - mShownAmount) * k;
                    const FistSteerHold hold = buildHoldPose(sector, mShownAmount);
                    if (sector.mHand == FistHand::Left)
                        output.mLeft = hold;
                    else
                        output.mRight = hold;
                }
                else
                    mShownAmount = 0.0f;
            }
            else
            {
                mShownAmount *= std::exp(-14.0f * dt);
            }
        }
        else
        {
            mShownAmount = 0.0f;
        }

        return output;
    }
}
