#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_MOTIONTRACK_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_MOTIONTRACK_HPP

// clang-format off
#include <Jolt/Jolt.h>
#include <Jolt/Math/Quat.h>
#include <Jolt/Math/Real.h>
#include <Jolt/Math/Vec3.h>
// clang-format on

#include <ragdollcore/passiveragdoll.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace RagdollCore
{
    // Diffusion-distilled, rig-agnostic phase-indexed motor track format
    // (co-designed with tools/kimodo-gaits/extract_tracks.py).
    //
    // Conventions (matching OpenMW / StrideSim right-handed Z-up):
    //   +X = Right, +Y = Forward, +Z = Up.
    //   Lengths in source leg lengths; angles in radians; quaternions (x, y, z, w).
    //   Heading reference: facing at the track's upright end (`entry` for rolls/dodges/
    //   staggers, `exit` for get-ups).
    //   Hinge joints store positive anatomical flexion (0 = straight, +pi/2 = 90 deg bend),
    //   with optional per-key `pole` unit directions in the parent anatomical frame.
    //   Ball joints store unit bone direction in parent rigid anatomical frame + twist (rad),
    //   applied as R = shortestArc(bindDir, dir) * sRotation(bindDir, twist).
    //   Contacts are first-class windows with pelvis-relative points in heading frame;
    //   callers latch the world point when the window opens so IK wins inside the window.
    //
    // Pure: no engine types.

    enum class MotionHeadingRef : std::uint8_t
    {
        Entry = 0, // rolls, dodges, staggers, strikes
        Exit, // get-ups (body starts lying, upright facing is at exit)
    };

    enum class MotionProgressSignal : std::uint8_t
    {
        None = 0, // clock-driven only
        RollTheta, // unwrapped pelvis angle about roll axis / 2pi
        PelvisHeight, // pelvisZ / standingPelvisHeight
        Travel, // travel along entry heading / totalTravel
    };

    enum class MotionAbortResult : std::uint8_t
    {
        Fall = 0,
        Stand,
        Back,
    };

    enum class MotionBallJoint : std::uint8_t
    {
        Spine = 0, // pelvis -> chest direction in rigid pelvis anatomical frame
        Head, // chest -> head direction in rigid chest anatomical frame
        LeftThigh, // hip -> knee direction in rigid pelvis anatomical frame
        RightThigh, // hip -> knee direction in rigid pelvis anatomical frame
        LeftUpperArm, // shoulder -> elbow direction in rigid chest anatomical frame
        RightUpperArm, // shoulder -> elbow direction in rigid chest anatomical frame
        Count,
    };
    inline constexpr std::size_t sMotionBallJointCount = static_cast<std::size_t>(MotionBallJoint::Count);

    enum class MotionHingeJoint : std::uint8_t
    {
        LeftKnee = 0,
        RightKnee,
        LeftElbow,
        RightElbow,
        Count,
    };
    inline constexpr std::size_t sMotionHingeJointCount = static_cast<std::size_t>(MotionHingeJoint::Count);

    enum class MotionEffector : std::uint8_t
    {
        LeftHand = 0,
        RightHand,
        LeftFoot,
        RightFoot,
        LeftKnee,
        RightKnee,
        Hip,
        Shoulder,
        Count,
    };
    inline constexpr std::size_t sMotionEffectorCount = static_cast<std::size_t>(MotionEffector::Count);

    enum class MotionLimbChannel : std::uint8_t
    {
        LeftLeg = 0,
        RightLeg,
        LeftArm,
        RightArm,
        TrunkHead,
        Count,
    };
    inline constexpr std::size_t sMotionLimbChannelCount = static_cast<std::size_t>(MotionLimbChannel::Count);

    struct MotionTrackSample;
    // Both knees pulled up to the chest and the back rounded, by `weight`: a
    // roll that stays a ball where the clip opens a leg.
    void tuckRollLegsSample(MotionTrackSample& sample, float weight) noexcept;

    struct MotionBallSample
    {
        JPH::Vec3 mDirection = JPH::Vec3::sAxisZ();
        float mTwist = 0.0f;
    };

    struct MotionRootKey
    {
        float mS = 0.0f; // normalized monotonic phase [0..1]
        float mTime = 0.0f; // clip timestamp in seconds (preserves non-uniform whip cadence)
        float mPelvisZ = 1.0f; // pelvis height / source leg length
        float mTravelX = 0.0f; // right travel / leg length
        float mTravelY = 0.0f; // forward travel / leg length
        JPH::Quat mOrientation = JPH::Quat::sIdentity(); // rigid pelvis frame rel. to heading ref
    };

    struct MotionContactWindow
    {
        MotionEffector mEffector = MotionEffector::RightHand;
        float mStartS = 0.0f;
        float mEndS = 0.0f;
        // Pelvis-relative contact point in heading frame (+X right, +Y forward, +Z up), leg lengths.
        JPH::Vec3 mPelvisOffset = JPH::Vec3::sZero();
    };

    struct MotionActiveContact
    {
        MotionEffector mEffector = MotionEffector::RightHand;
        float mWeight = 0.0f; // [0..1] with smooth window fade-in/out
        float mWindowProgress = 0.0f; // [0..1] across [mStartS, mEndS]
        JPH::Vec3 mPelvisOffset = JPH::Vec3::sZero();
    };

    // Verification fixture exported by extract_tracks.py: expected unit bone
    // direction in the heading frame at phase mS.
    struct MotionExpectCheck
    {
        float mS = 0.0f;
        std::string mBone;
        JPH::Vec3 mDirection = JPH::Vec3::sAxisZ();
    };

    struct MotionTrackSample
    {
        float mS = 0.0f;
        float mTime = 0.0f;
        float mPhaseRate = 1.0f; // ds/dt from key timestamps (1/s)
        float mProgressAt = 0.0f; // expected normalized progress [0..1] at this phase
        float mPelvisZ = 1.0f; // leg lengths
        JPH::Vec3 mTravel = JPH::Vec3::sZero(); // (right, forward, 0) in leg lengths
        JPH::Quat mRootOrientation = JPH::Quat::sIdentity();
        std::array<MotionBallSample, sMotionBallJointCount> mBalls{};
        std::array<float, sMotionHingeJointCount> mHinges{}; // positive anatomical flexion (rad)
        std::array<std::optional<JPH::Vec3>, sMotionHingeJointCount> mPoles{}; // optional knee/elbow pole in parent frame
        std::array<float, sMotionLimbChannelCount> mMasks{ 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
        std::vector<MotionActiveContact> mActiveContacts;

        std::optional<MotionActiveContact> activeContact(MotionEffector effector) const noexcept;
    };

    enum class MotionStrikeStage : std::uint8_t
    {
        Guard = 0,
        Wind,
        Cut,
        Recover,
    };

    struct MotionTrack
    {
        std::string mName;
        MotionHeadingRef mHeading = MotionHeadingRef::Entry;
        float mDuration = 1.0f;
        MotionProgressSignal mProgress = MotionProgressSignal::None;
        // Maximum normalized phase fraction [0..1] by which `s` may lead the phase
        // inverted from measured progress (`phaseForProgress(measured)`).
        float mLeadCap = 0.20f;
        float mStallTimeout = 0.35f;
        MotionAbortResult mAbortResult = MotionAbortResult::Fall;
        // Optional Run 5 strike phase markers (extract_tracks.py):
        //   phase wind_peak <S>, phase cut_end <S>, strike_hand left|right
        std::optional<float> mWindPeakS;
        std::optional<float> mCutEndS;
        std::optional<std::uint8_t> mStrikeHand; // 0 = left, 1 = right
        std::vector<MotionRootKey> mRoot;
        std::vector<float> mProgressAt; // non-decreasing [0..1] per key (defaults to key.mS)
        std::array<std::vector<MotionBallSample>, sMotionBallJointCount> mBalls;
        std::array<std::vector<float>, sMotionHingeJointCount> mHinges;
        std::array<std::vector<JPH::Vec3>, sMotionHingeJointCount> mPoles;
        std::vector<std::array<float, sMotionLimbChannelCount>> mMasks;
        std::vector<MotionContactWindow> mContacts;
        std::vector<MotionExpectCheck> mExpects;

        bool valid() const noexcept;
        MotionTrackSample sample(float s) const;
        // Inverts the track's non-decreasing `mProgressAt` curve to map a measured
        // physical progress value [0..1] into the corresponding track phase `s` [0..1].
        float phaseForProgress(float measuredProgress) const noexcept;
        // Maps WheelPlanner stage + normalized stage progress [0..1] into the
        // track's normalized phase [0..1] via `mWindPeakS` and `mCutEndS`.
        float strikePhase(MotionStrikeStage stage, float stageProgress) const noexcept;
    };

    // Sagittal (+X <-> -X) mirror of a sampled pose (for mirrored 2H left cuts
    // or auto-flipping left-handed reference clips onto a right-handed fighter).
    MotionTrackSample mirrorMotionTrackSampleX(const MotionTrackSample& sample) noexcept;

    // Replaces armed arm(s) in a roll sample with a compact front-of-chest tuck
    // (derived from Kimodo `stance2hguard` / `stance1hshield`) and clears floor
    // hand contacts on those sides so rolling never wrenches weapon/shield arms
    // behind the back.
    void tuckRollArmedSample(MotionTrackSample& sample, bool tuckLeft, bool tuckRight,
        bool twoHanded, bool leftShield) noexcept;

    struct StrikeTrackSelection
    {
        const MotionTrack* mTrack = nullptr;
        bool mMirrorX = false;
    };

    class MotionTrackLibrary
    {
    public:
        static std::optional<MotionTrackLibrary> load(const std::filesystem::path& path);
        static std::optional<MotionTrackLibrary> parse(const std::string& text);
        // Built-in library distilled from clips3rp (tools/kimodo-gaits/out/round3rp/roll-profiles.txt)
        // for fallback when no external motion-tracks.cfg is present.
        static MotionTrackLibrary builtInDefaults();

        float sourceLegLength() const noexcept { return mSourceLegLength; }
        bool has(std::string_view name) const;
        const MotionTrack* find(std::string_view name) const;
        const std::map<std::string, MotionTrack, std::less<>>& tracks() const noexcept { return mTracks; }
        void insertOrReplace(MotionTrack track);
        std::size_t size() const noexcept { return mTracks.size(); }

    private:
        float mSourceLegLength = 0.855f;
        std::map<std::string, MotionTrack, std::less<>> mTracks;
    };

    // Selects the best matching melee strike overlay track for a WheelPlanner
    // cut line (preferring Run 5 keyed directional tracks, mirroring cut2hright
    // for 2H backhand/left cuts, and falling back to Round 4 tracks if absent).
    StrikeTrackSelection selectStrikeMotionTrack(const MotionTrackLibrary& lib, bool twoHanded,
        std::string_view lineName, bool wantRightHand = true) noexcept;

    // Selects a rising roll-counter strike track (`risecut1h` / `risecut2h`) for
    // counter-cuts initiated out of a combat roll or duck-slip. Returns empty for
    // descending lines (`chop`, `down-left`, `down-right`) so a rising trunk never
    // contradicts a downward blade, and mirrors when winding up on the left.
    StrikeTrackSelection selectRisingStrikeMotionTrack(const MotionTrackLibrary& lib, bool twoHanded,
        std::string_view lineName, bool wantRightHand = true) noexcept;

    // Monotonic progress-gated phase player generalizing droproll's lead/stall rules.
    struct MotionTrackPlayerInput
    {
        float mDt = 0.0f;
        // Measured normalized progress in [0..1] (e.g. theta / 2pi for RollTheta,
        // pelvisZ / standing for PelvisHeight, travel / totalTravel for Travel).
        float mMeasuredProgress = 0.0f;
        bool mHasMeasuredProgress = false;
        float mRateScale = 1.0f; // skill or speed multiplier
    };

    struct MotionTrackStep
    {
        float mS = 0.0f;
        bool mFinished = false;
        bool mStalled = false;
        MotionAbortResult mAbortResult = MotionAbortResult::Fall;
    };

    class MotionTrackPlayer
    {
    public:
        void start(const MotionTrack* track) noexcept;
        void reset() noexcept;
        bool active() const noexcept { return mTrack != nullptr && !mFinished && !mStalled; }
        float phase() const noexcept { return mS; }
        float elapsed() const noexcept { return mElapsed; }
        float stallTime() const noexcept { return mStallTime; }

        MotionTrackStep step(const MotionTrackPlayerInput& input) noexcept;

    private:
        const MotionTrack* mTrack = nullptr;
        float mS = 0.0f;
        float mElapsed = 0.0f;
        float mStallTime = 0.0f;
        float mLastMeasuredS = 0.0f;
        bool mFinished = false;
        bool mStalled = false;
    };

    // Builds an orthonormal right-handed anatomical frame (+X right, +Y forward, +Z up)
    // from a lateral right vector (e.g. right_hip - left_hip) and an upward axis.
    JPH::Quat buildAnatomicalFrame(JPH::Vec3Arg rightAxis, JPH::Vec3Arg upAxis) noexcept;

    // Orientation-aware fallen body classification for get-up selection.
    enum class FallenOrientation : std::uint8_t
    {
        Prone = 0, // face-down (chest forward points down)
        Supine, // face-up on back (chest forward points up)
        LeftSide, // lying on left side
        RightSide, // lying on right side
    };

    std::string_view fallenOrientationName(FallenOrientation orientation) noexcept;
    FallenOrientation classifyFallenOrientation(JPH::Vec3Arg chestForwardWorld, JPH::Vec3Arg chestRightWorld) noexcept;

    // Rig indices for pure-core MotionTrack pose retargeting onto a RagdollPose.
    struct MotionTrackRig
    {
        std::size_t mPelvis = 0;
        std::vector<std::size_t> mSpine; // ordered pelvis->chest (e.g. spine, spine1, spine2)
        std::optional<std::size_t> mNeck;
        std::optional<std::size_t> mHead;
        std::optional<std::size_t> mLeftClavicle;
        std::optional<std::size_t> mRightClavicle;
        struct LimbChain
        {
            std::size_t mUpper = 0;
            std::size_t mLower = 0;
            std::size_t mEnd = 0;
            std::optional<HingeLegGeometry> mHinge;
            // Calibrated standing bind geometry for singularity-free forward kinematics.
            bool mCalibrated = false;
            JPH::Vec3 mBindUpperLocal = JPH::Vec3(0.0f, 0.0f, -1.0f);
            JPH::Vec3 mBindLowerLocal = JPH::Vec3(0.0f, 0.0f, -1.0f);
            JPH::Quat mBindUpperRotInParent = JPH::Quat::sIdentity();
            JPH::Quat mBindLowerRotInUpper = JPH::Quat::sIdentity();
            JPH::Quat mBindEndRotInLower = JPH::Quat::sIdentity();
        };
        std::optional<LimbChain> mLeftLeg;
        std::optional<LimbChain> mRightLeg;
        std::optional<LimbChain> mLeftArm;
        std::optional<LimbChain> mRightArm;
        // Standing bind-pose rigid pelvis & chest anatomical frames in model space.
        JPH::Quat mBindPelvisFrame = JPH::Quat::sIdentity();
        JPH::Quat mBindChestFrame = JPH::Quat::sIdentity();
        JPH::Quat mBindPelvisBodyInFrame = JPH::Quat::sIdentity();
        // Standing bind-pose unit bone directions in each parent's rigid anatomical frame.
        std::array<JPH::Vec3, sMotionBallJointCount> mBindDirections{
            JPH::Vec3(0.0f, 0.0f, 1.0f),  // Spine (+Z up)
            JPH::Vec3(0.0f, 0.0f, 1.0f),  // Head (+Z up)
            JPH::Vec3(0.0f, 0.0f, -1.0f), // LeftThigh (-Z down)
            JPH::Vec3(0.0f, 0.0f, -1.0f), // RightThigh (-Z down)
            JPH::Vec3(0.0f, 0.0f, -1.0f), // LeftUpperArm (-Z down)
            JPH::Vec3(0.0f, 0.0f, -1.0f), // RightUpperArm (-Z down)
        };
    };

    // Calibrates bind anatomical frames & directions from a standing RagdollPose.
    void calibrateMotionTrackRig(MotionTrackRig& rig, const RagdollPose& standingPose) noexcept;

    // Applies sampled joint directions, poles, twists, and hinge flexions onto `drive`
    // according to channel weights (`channelMask` multiplies the track's own per-limb mask
    // so armed weapon/shield channels stay untouched when masked to 0).
    // Spine segments accumulate rotation cumulatively from pelvis to chest and carry
    // upper-body descendant translations and the chest frame before solving head/arms.
    // When `preserveHeadGaze` is true (standing combat stance/strike overlays), the neck
    // and head translate with the spine while keeping the live animation/head-tracking gaze
    // instead of stacking Kimodo's compensating head pitch/twist on top.
    bool applyMotionTrackToPose(RagdollPose& drive, const MotionTrackRig& rig, const MotionTrackSample& sample,
        const std::array<float, sMotionLimbChannelCount>& channelMask = { 1.0f, 1.0f, 1.0f, 1.0f, 1.0f },
        float blendWeight = 1.0f, bool preserveHeadGaze = false) noexcept;
}

#endif
