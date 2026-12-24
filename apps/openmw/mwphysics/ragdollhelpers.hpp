#ifndef OPENMW_MWPHYSICS_RAGDOLLHELPERS_HPP
#define OPENMW_MWPHYSICS_RAGDOLLHELPERS_HPP

// Internal shared ragdoll helper types, tuning accessors, and attachment builders
// for apps/openmw/mwphysics compilation units. Not included by physicssystem.hpp.

#include "physicssystem.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <osg/Matrix>
#include <osg/Quat>
#include <osg/Vec3f>

#include <Jolt/Jolt.h>
#include <Jolt/Math/Quat.h>
#include <Jolt/Math/Real.h>
#include <Jolt/Math/Vec3.h>
#include <Jolt/Physics/Body/Body.h>

#include <components/esm/refid.hpp>
#include <components/ragdollprofile/skeletonadapter.hpp>
#include <components/vfs/pathutil.hpp>

#include <ragdollcore/activebody.hpp>
#include <ragdollcore/anatomy.hpp>
#include <ragdollcore/blow.hpp>
#include <ragdollcore/builder.hpp>
#include <ragdollcore/combatstate.hpp>
#include <ragdollcore/contact.hpp>
#include <ragdollcore/creaturecombat.hpp>
#include <ragdollcore/cutwheel.hpp>
#include <ragdollcore/kineticconfig.hpp>
#include <ragdollcore/lifecycle.hpp>
#include <ragdollcore/lodge.hpp>
#include <ragdollcore/passiveragdoll.hpp>
#include <ragdollcore/profile.hpp>
#include <ragdollcore/recoverycontrol.hpp>
#include <ragdollcore/replay.hpp>
#include <ragdollcore/unitmodel.hpp>
#include <ragdollcore/weaponcontact.hpp>
#include <ragdollcore/weaponswing.hpp>
#include <ragdollcore/wound.hpp>

namespace osg
{
    class Node;
}

namespace VFS
{
    class Manager;
}

namespace SceneUtil
{
    class Skeleton;
}

namespace MWRender
{
    class Animation;
}

namespace MWPhysics
{
    class Actor;
    struct PassiveRagdollEntry;

    // If you take larger steps than 1 / 60th of a second you need to do multiple
    // collision steps to keep the simulation stable.
    inline constexpr int cCollisionSteps = 1;

    // Engine data files for active-body and gait-table loading.
    extern const VFS::Manager* gRagdollDataFiles;

    // Diagnostic override to force every get-up animation direction.
    extern std::optional<RagdollCore::RecoveryDirection> gForcedRecoveryDirection;

    bool reframeIdleOnly();

    struct SoftRootHitSettings
    {
        float mZeroAt = 5000.0f;
        float mRecoveryPerSecond = 1.2f;
        float mFloor = 0.15f;
        float mToppleUpDot = 0.5f;
        float mShoveSpeed = 160.0f;
        float mStumbleSeconds = 0.4f;
        float mStumbleThreshold = 0.35f;
        float mGetUpStrength = 0.8f;
    };

    float softRootInertiaSettings();

    using SoftRootYieldSettings = RagdollCore::SoftRootYieldConfig;

    const SoftRootYieldSettings& softRootYieldSettings();
    const RagdollCore::PassiveRagdoll::SoftRootSettings& softRootSettings();
    const RagdollCore::ActiveBodySettings& softRootHitSettings();

    std::string_view recoveryDirectionName(RagdollCore::RecoveryDirection direction);

    osg::Vec3f actorLookDirection(const MWWorld::ConstPtr& ptr);
    osg::Quat poweredActorRotation(const MWWorld::ConstPtr& ptr);
    osg::Quat limpActorRotation(const MWWorld::ConstPtr& ptr, const MWPhysics::Actor& actor);

    struct RagdollLegChain
    {
        std::size_t mHip = 0;
        std::size_t mKnee = 0;
        std::size_t mFoot = 0;
    };

    struct RagdollArmChain
    {
        std::size_t mFrame = 0;
        std::size_t mShoulder = 0;
        std::size_t mElbow = 0;
        std::size_t mHand = 0;
    };

    float k2PaceFloor();
    std::array<float, 3> k2WeaponBoxInertia();
    float k2TipSide();
    const std::array<float, 2>& k2SpearGrip();
    bool spearHandled(const ESM::RefId& type);
    float k2HeadDamp();
    bool k2BalanceSigil();
    RagdollCore::PacedWeaponKind pacedWeaponKind(const ESM::RefId& type);

    struct LiveWeaponAttachment
    {
        std::string mRecordId;
        std::size_t mHandBody = 0;
        std::size_t mWeaponBody = 0;
        JPH::Vec3 mCenterFromHand = JPH::Vec3::sZero();
        float mItemWeight = 0;
        float mItemSpeed = 1;
        float mPhysicalMass = 1;
        float mLength = RagdollCore::UnitModel::fromMeters(0.8f);
        std::uint32_t mVelocitySolverSteps = 40;
        std::uint64_t mContacts = 0;
        std::uint64_t mGroundContacts = 0;
        std::uint64_t mOtherRagdollContacts = 0;
        float mLinearBreakImpulse = 10000.0f;
        float mAngularBreakImpulse = 250000.0f;
        float mLastLinearImpulse = 0.0f;
        float mLastAngularImpulse = 0.0f;
        bool mAttached = true;
        bool mCallbackArmed = true;
        std::optional<PassiveRagdollWeaponReleaseReason> mReleaseReason;
        std::uint64_t mReleasedAtStep = 0;
        std::uint64_t mReleaseRequests = 0;
        std::uint64_t mReleaseCount = 0;
        JPH::Vec3 mBladeAxis = JPH::Vec3::sAxisY();
        osg::Vec3f mTipInMount;
        JPH::Vec3 mEdgeAxis = JPH::Vec3::sAxisX();
        JPH::Vec3 mFlatAxis = JPH::Vec3::sAxisZ();
        bool mUsesBladeSurface = false;
        RagdollCore::WoundProfile mWoundProfile;
        bool mTwoHanded = false;
        bool mShoulderRestStance = false;
        bool mWideSpearGrip = false;
        bool mWideStaffGrip = false;
        bool mHeavyAxeOrHammer = false;
        float mGripShift = 0.0f;
        float mPaceWeight = 0;
        float mCrossInertia = 0;
        bool mShortBlade = false;
        bool mRanged = false;
        std::optional<osg::Vec3f> mEnchantColor;
#ifdef OPENMW_RAGDOLL_DEV_API
        std::uint64_t mGeometryTraceId = 0;
#endif

        float tipDistanceFromHand() const { return mCenterFromHand.Dot(mBladeAxis) + 0.5f * mLength; }
    };

    struct LiveShieldAttachment
    {
        std::string mRecordId;
        std::size_t mForearmBody = 0;
        std::size_t mShieldBody = 0;
        JPH::Vec3 mCenterFromForearm = JPH::Vec3::sZero();
        JPH::Vec3 mHalfExtents = JPH::Vec3::sZero();
    };

    std::string equippedShieldId(const MWWorld::Ptr& ptr);
    osg::Node* liveShieldNode(MWRender::Animation* animation);

    struct LiveShieldBox
    {
        JPH::Vec3 mOffset = JPH::Vec3::sZero();
        JPH::Vec3 mHalfExtents = JPH::Vec3::sZero();
        // The mesh in slices, about mOffset; empty = the box itself.
        std::vector<std::vector<JPH::Vec3>> mPieces;
    };

    std::map<std::pair<const void*, std::string>, LiveShieldBox>& liveShieldBoxes();
    void clearShoulderStepRing(const void* entryPtr);

    std::optional<LiveShieldAttachment> appendLiveShield(RagdollCore::SkeletonDescriptor& skeleton,
        RagdollCore::RagdollProfile& profile, std::string recordId, float itemWeight,
        MWRender::Animation* animation, VFS::Path::NormalizedView actorModel, const void* actorKey,
        std::string_view actorId, std::uint64_t serial);

    std::string_view weaponReleaseReasonName(PassiveRagdollWeaponReleaseReason reason);

#ifdef OPENMW_RAGDOLL_DEV_API
    std::uint64_t traceWeaponGeometry(osg::Node& node, const osg::Matrix& parentToHand,
        std::string_view record, std::string_view model, float uniformScale, std::string_view source,
        std::vector<JPH::Vec3>* hullPoints);
#endif

    int swingRigVersion();

    std::optional<LiveWeaponAttachment> appendLiveTrainingWeapon(RagdollCore::SkeletonDescriptor& skeleton,
        RagdollCore::RagdollProfile& profile, RagdollCore::BuildOptions& options, std::string recordId,
        float itemWeight, float itemSpeed, float weaponReach, MWRender::Animation* actorAnimation);

    void setArmSwingMotors(RagdollCore::PassiveRagdoll& ragdoll, const RagdollCore::RagdollProfile& profile,
        const RagdollArmChain& arm, const RagdollCore::WeaponSwingProfile& swing, bool swinging,
        bool strengthenFrame = false);

    struct RagdollArmRequest
    {
        JPH::RVec3 mWorldTarget = JPH::RVec3::sZero();
        JPH::Vec3 mWorldBend = JPH::Vec3(0.0f, 0.0f, -1.0f);
        std::optional<JPH::Quat> mHandRotation;
        std::optional<std::array<JPH::Quat, 3>> mRotationBlendHistory;
        std::optional<JPH::Vec3> mSolvedElbowPosition;
        std::optional<JPH::Quat> mSolvedElbowRotation;
        JPH::Vec3 mHandAimOffset = JPH::Vec3::sZero();
        bool mWeaponSupport = false;
        std::optional<JPH::Vec3> mWeaponLocalOffset;
        JPH::Quat mWeaponLocalRotation = JPH::Quat::sIdentity();
        JPH::Vec3 mWeaponLocalBend = JPH::Vec3(0.0f, 0.0f, -1.0f);
        float mRequestedWeight = 1.0f;
        float mWeight = 0.0f;
        float mBlendRate = 6.0f;
        bool mReleasing = false;
        bool mBrace = false;
        float mReachError = 0.0f;
        float mReachWithoutShoulder = -1.0f;
        bool mApplied = false;
    };

    using ConnectSettings = RagdollCore::ConnectConfig;

    const ConnectSettings& connectSettings();
    const std::array<float, 4>& goreSettings();
    void spawnRagdollBlood(const MWWorld::Ptr& ptr, const osg::Vec3f& point, float scale);
    bool hitSoundsEnabled();
    bool guardHitSoundEnabled();
    RagdollCore::ContactWorkProfile contactWorkProfileFromEnvironment();
    float contactHitCooldownSeconds();
    float contactAxisEffectiveMass(const JPH::Body& first, const JPH::Body& second,
        JPH::RVec3Arg point, JPH::Vec3Arg normal);

    bool isLimbRegion(RagdollCore::AnatomicalRegion region) noexcept;
    float regionDamageScale(RagdollCore::AnatomicalRegion region) noexcept;
    const std::array<float, 3>& partialPaySettings();
    float regionReactionScale(RagdollCore::AnatomicalRegion region) noexcept;
    void spawnSparks(
        JPH::RVec3Arg point, JPH::Vec3Arg normal, float approach, const osg::Vec3f* tint = nullptr);
    RagdollCore::CreatureCombatProfile creatureCombatProfileFor(
        const MWWorld::ConstPtr& ptr, const osg::Vec3f* halfExtents = nullptr);
    RagdollCore::CreatureImpactSoundTier creatureMaterialSoundTier(RagdollCore::CreatureMaterial mat);
    void playCreatureMaterialSound(const MWWorld::Ptr& target, RagdollCore::CreatureImpactSoundTier tier,
        float volume, float pitch);
    float armorHardnessAt(const MWWorld::Ptr& victim, RagdollCore::AnatomicalRegion region);
    const std::array<float, 2>& impactBounceSetting();
    const std::array<float, 2>& hitStopSetting();
    const std::array<float, 2>& impactPushSetting();

    float k2LockoutShare();
    const RagdollCore::BlowPressSettings& k2BlowPress();
    const RagdollCore::PunchMassSettings& k2PunchMass();
    const RagdollCore::LodgeSettings& k2Lodge();
    const RagdollCore::PushKickSettings& k2PushKick();

    struct PassiveRagdollMotionHistory
    {
        SceneUtil::Skeleton* mSkeleton = nullptr;
        std::unique_ptr<RagdollProfile::SkeletonPoseBinding> mPoseBinding;
        RagdollCore::MotionPose mPreviousPose;
        std::vector<RagdollCore::BodyMotion> mLatestMotion;
    };

    struct PassiveRagdollReplayRecording
    {
        const MWWorld::LiveCellRefBase* mRef = nullptr;
        RagdollCore::Replay mReplay;
        std::optional<std::size_t> mMaximumFrames;
        std::int64_t mFirstFallingFrame = -1;
        bool mFailed = false;
    };

    void logRagdollIssues(const MWWorld::Ptr& ptr, std::string_view stage,
        const std::vector<RagdollProfile::SkeletonSnapshotIssue>& issues);
    void logRagdollIssues(
        const MWWorld::Ptr& ptr, std::string_view stage, const RagdollCore::ValidationResult& validation);
    std::optional<RagdollCore::MotionPose> makeMotionPose(
        const MWWorld::Ptr& ptr, const MWPhysics::Actor& actor, std::vector<RagdollCore::Transform> bodyTransforms);

    bool corpseTrace();
    RagdollCore::DeathMotion deathMotionSettings(const std::array<float, 2>& carryVelocity);
    float drawnOffPhysics(const PassiveRagdollEntry& entry, const RagdollCore::RagdollPose& pose,
        const RagdollCore::RagdollProfile* profile);
    float deathLimitSeconds();
    bool corpseFollow();
    void followCorpse(PassiveRagdollEntry& entry, Actor& actor, const JPH::BodyInterface& bodies);
}

#endif
