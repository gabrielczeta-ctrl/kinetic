#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_TARGETLOCK_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_TARGETLOCK_HPP

#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

namespace RagdollCore
{
    // K2_TARGET_LOCK: soft auto-target lock and circular side-stepping around the locked actor.
    // Pure: no Jolt or engine types.

    inline constexpr float sTargetLockAcquireDistance = 1200.0f; // u
    inline constexpr float sTargetLockReleaseDistance = 1600.0f; // u
    inline constexpr float sTargetLockDeathRetargetDistance = 600.0f; // u
    inline constexpr float sTargetLockMaxAcquireAngleRad = 45.0f * (3.14159265358979323846f / 180.0f);
    inline constexpr float sTargetLockOutOfSightSeconds = 2.0f;
    inline constexpr float sTargetLockKnockdownSeconds = 1.0f;
    inline constexpr float sTargetLockFallHeightRelease = 120.0f; // u
    inline constexpr float sTargetLockMaxYawRateRad = 400.0f * (3.14159265358979323846f / 180.0f);
    inline constexpr float sTargetLockMaxPitchRateRad = 180.0f * (3.14159265358979323846f / 180.0f);
    inline constexpr float sTargetLockDeadZoneRad = 2.5f * (3.14159265358979323846f / 180.0f);
    inline constexpr float sTargetLockMaxLookAwayYawRad = 25.0f * (3.14159265358979323846f / 180.0f);
    inline constexpr float sTargetLockMaxLookAwayPitchRad = 20.0f * (3.14159265358979323846f / 180.0f);
    inline constexpr float sTargetLockPointSmoothTau = 0.09f; // s
    inline constexpr float sTargetLockLookAwayEaseTau = 0.35f; // s
    inline constexpr float sTargetLockLookAwayHoldSeconds = 0.08f; // s
    inline constexpr float sTargetLockYawOmega = 12.0f; // rad/s (critically damped)
    // Circling: the view turns along with the player's own way round the foe instead of trailing it (a lag of 8
    // degrees carried every sideways walk outward, 12-17). Slower turns, such as head sway, are left alone.
    inline constexpr float sTargetLockOrbitTau = 0.10f; // s
    inline constexpr float sTargetLockOrbitDeadRateRad = 8.0f * (3.14159265358979323846f / 180.0f); // rad/s
    inline constexpr float sTargetLockPitchOmega = 7.0f; // rad/s (gentle pitch)
    inline constexpr float sTargetLockFlickWindowTau = 0.06f; // s
    inline constexpr float sTargetLockFlickThresholdRad = 0.18f; // ~10.3 deg in ~60 ms
    inline constexpr float sTargetLockFlickCooldownSeconds = 0.28f; // s
    inline constexpr float sTargetLockFlickMaxAngleRad = 100.0f * (3.14159265358979323846f / 180.0f);
    inline constexpr float sTargetLockMaxPitchUpRad = 50.0f * (3.14159265358979323846f / 180.0f);
    inline constexpr float sTargetLockMaxPitchDownRad = 45.0f * (3.14159265358979323846f / 180.0f);

    struct TargetVec3
    {
        float mX = 0.0f;
        float mY = 0.0f;
        float mZ = 0.0f;
    };

    struct TargetLockView
    {
        TargetVec3 mEyePosition;
        // OpenMW actor Euler angles: yaw clockwise around +Z from +Y (rad), pitch positive looking down (rad).
        float mYaw = 0.0f;
        float mPitch = 0.0f;
    };

    struct TargetLockCandidate
    {
        std::uint64_t mId = 0;
        TargetVec3 mChestPosition;
        bool mAlive = true;
        bool mDownForGood = false;
        bool mHostileOrFighting = false;
        bool mFightingPlayer = false;
        bool mInSight = true;
    };

    enum class TargetLockReleaseReason : std::uint8_t
    {
        None = 0,
        Toggled,
        SwitchDisabled,
        TargetMissing,
        TargetDied,
        TargetDownForGood,
        OutOfSight,
        TooFar,
        MenuOpen,
        CastAtOther,
        Swimming,
        Falling,
        KnockedDown,
        CellChanged,
        Loaded,
    };

    std::string_view targetLockReleaseReasonName(TargetLockReleaseReason reason) noexcept;

    // Reads OPENMW_RAGDOLL_K2_TARGET_LOCK (registered default 1; 0 = disabled).
    bool targetLockEnabled();

    // How hard the lock holds the view (user 12-18: "make the lockon like 50% stronger"): the constants
    // above times or over OPENMW_RAGDOLL_TARGET_LOCK_STRENGTH (registered default 1.5; 1 = those constants).
    // The view turns to the target that much faster (spring and rate caps), the mouse can look away
    // that much less far, and the view comes back that much sooner.
    struct TargetLockTuning
    {
        float mStrength = 1.0f;
        float mYawOmega = sTargetLockYawOmega;
        float mPitchOmega = sTargetLockPitchOmega;
        float mMaxYawRateRad = sTargetLockMaxYawRateRad;
        float mMaxPitchRateRad = sTargetLockMaxPitchRateRad;
        float mMaxLookAwayYawRad = sTargetLockMaxLookAwayYawRad;
        float mMaxLookAwayPitchRad = sTargetLockMaxLookAwayPitchRad;
        float mLookAwayEaseTau = sTargetLockLookAwayEaseTau;
    };
    TargetLockTuning targetLockTuningFor(float strength) noexcept;
    const TargetLockTuning& targetLockTuning();

    // Wraps angle into (-pi, pi].
    float wrapTargetAngle(float radians) noexcept;

    // Picks the best initial lock target: alive, not down for good, in sight, within 1200 u,
    // within 45 deg of the view. Hostile or fighting the player first, else nearest to the crosshair.
    std::optional<std::size_t> chooseTargetLockCandidate(
        const TargetLockView& view, std::span<const TargetLockCandidate> candidates) noexcept;

    // Picks the nearest alive, visible actor fighting the player within 600 u after the locked target dies.
    std::optional<std::size_t> chooseDeathRetargetCandidate(
        std::uint64_t deadId, const TargetVec3& eyePosition, std::span<const TargetLockCandidate> candidates) noexcept;

    // Picks the next alive, visible target on `side` (+1 right, -1 left) from `currentTargetPos` within 1200 u.
    // Hostile/fighting actors take priority over non-hostile actors on that side; smallest angular offset wins.
    std::optional<std::size_t> chooseFlickTargetCandidate(std::uint64_t currentId, const TargetVec3& currentTargetPos,
        const TargetLockView& view, int side, std::span<const TargetLockCandidate> candidates) noexcept;

    // Turns a horizontal side-step direction inward by half the step's circular arc around `targetPos`
    // so the step ends on the target's flank at roughly the same distance. Back/forward steps stay straight.
    TargetVec3 orbitStepDirection(
        const TargetVec3& actorPos, const TargetVec3& targetPos, const TargetVec3& stepDir, float stepLength) noexcept;

    struct TargetLockStepInput
    {
        float mDt = 0.0f;
        bool mEnabled = true;
        bool mTargetExists = false;
        TargetVec3 mTargetChestPosition;
        bool mTargetDead = false;
        bool mTargetDownForGood = false;
        bool mTargetInSight = true;
        TargetLockView mView;
        float mFreeLookDeltaYaw = 0.0f; // rad (+ right), only when mouse/stick is free
        float mFreeLookDeltaPitch = 0.0f; // rad (+ down)
        bool mMenuOpen = false;
        bool mPlayerCastAtOther = false;
        bool mPlayerSwimming = false;
        bool mPlayerFalling = false;
        bool mPlayerKnockedDown = false;
        bool mCellChanged = false;
        bool mLoaded = false;
    };

    struct TargetLockStepOutput
    {
        bool mLocked = false;
        bool mReleased = false;
        TargetLockReleaseReason mReleaseReason = TargetLockReleaseReason::None;
        bool mWantDeathRetarget = false;
        int mFlickDirection = 0; // -1 left, 0 none, +1 right
        float mDeltaYaw = 0.0f; // rad to apply to player yaw
        float mDeltaPitch = 0.0f; // rad to apply to player pitch
        TargetVec3 mSmoothedTarget;
        float mDistance = 0.0f;
    };

    struct TargetLockSnapshot
    {
        bool mLocked = false;
        bool mEnabled = true;
        std::uint64_t mTargetId = 0;
        float mDistance = 0.0f;
        float mOutOfSightSeconds = 0.0f;
        float mLookAwayYaw = 0.0f;
        float mLookAwayPitch = 0.0f;
        TargetLockReleaseReason mLastReleaseReason = TargetLockReleaseReason::None;
    };

    class TargetLockController
    {
    public:
        void lock(std::uint64_t targetId, const TargetVec3& targetChest, bool preserveRates = false) noexcept;
        void release(TargetLockReleaseReason reason) noexcept;

        TargetLockStepOutput step(const TargetLockStepInput& input) noexcept;

        bool locked() const noexcept { return mLocked; }
        std::uint64_t targetId() const noexcept { return mTargetId; }
        TargetVec3 smoothedTarget() const noexcept { return mSmoothedTarget; }
        float outOfSightSeconds() const noexcept { return mOutOfSightSeconds; }
        float knockedDownSeconds() const noexcept { return mKnockedDownSeconds; }
        float lookAwayYaw() const noexcept { return mLookAwayYaw; }
        float lookAwayPitch() const noexcept { return mLookAwayPitch; }
        TargetLockReleaseReason lastReleaseReason() const noexcept { return mLastReleaseReason; }
        TargetLockSnapshot snapshot(bool enabled) const noexcept;

    private:
        bool mLocked = false;
        std::uint64_t mTargetId = 0;
        TargetVec3 mSmoothedTarget;
        float mDistance = 0.0f;
        float mYawRate = 0.0f;
        float mPitchRate = 0.0f;
        float mOrbitRate = 0.0f;
        std::optional<TargetVec3> mLastEye;
        float mLookAwayYaw = 0.0f;
        float mLookAwayPitch = 0.0f;
        float mLookAwayHold = 0.0f;
        float mOutOfSightSeconds = 0.0f;
        float mKnockedDownSeconds = 0.0f;
        float mFlickAccumYaw = 0.0f;
        float mFlickAccumPitch = 0.0f;
        float mFlickCooldown = 0.0f;
        TargetLockReleaseReason mLastReleaseReason = TargetLockReleaseReason::None;
    };
}

#endif
