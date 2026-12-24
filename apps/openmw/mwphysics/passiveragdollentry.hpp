#ifndef OPENMW_MWPHYSICS_PASSIVERAGDOLLENTRY_HPP
#define OPENMW_MWPHYSICS_PASSIVERAGDOLLENTRY_HPP

// Per-actor powered/passive ragdoll entry declaration for apps/openmw/mwphysics.
// Method bodies are compiled separately in passiveragdollentry/*.cpp.
// Not included by physicssystem.hpp.

#include "ragdollhelpers.hpp"
#include "kineticcombatglue.hpp"
#include "ptrholder.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <osg/Quat>
#include <osg/Vec3f>

#include <Jolt/Jolt.h>
#include <Jolt/Math/Quat.h>
#include <Jolt/Math/Real.h>
#include <Jolt/Math/Vec3.h>
#include <Jolt/Physics/Body/BodyID.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/PhysicsSystem.h>

#include <components/esm/refid.hpp>
#include <components/ragdollprofile/skeletonadapter.hpp>
#include <components/sceneutil/skeleton.hpp>

#include <ragdollcore/activebody.hpp>
#include <ragdollcore/aithreat.hpp>
#include <ragdollcore/anatomy.hpp>
#include <ragdollcore/armarbiter.hpp>
#include <ragdollcore/armstrain.hpp>
#include <ragdollcore/armtarget.hpp>
#include <ragdollcore/balanceauthority.hpp>
#include <ragdollcore/balancecontacts.hpp>
#include <ragdollcore/balancecontroller.hpp>
#include <ragdollcore/balancehelper.hpp>
#include <ragdollcore/balancev3.hpp>
#include <ragdollcore/bladebind.hpp>
#include <ragdollcore/blow.hpp>
#include <ragdollcore/bodylease.hpp>
#include <ragdollcore/bodylifecycle.hpp>
#include <ragdollcore/calmhold.hpp>
#include <ragdollcore/capsulefollow.hpp>
#include <ragdollcore/combatconfig.hpp>
#include <ragdollcore/contact.hpp>
#include <ragdollcore/contactoutcome.hpp>
#include <ragdollcore/controller.hpp>
#include <ragdollcore/cutwheel.hpp>
#include <ragdollcore/droproll.hpp>
#include <ragdollcore/duelread.hpp>
#include <ragdollcore/endgamedeath.hpp>
#include <ragdollcore/fallprotect.hpp>
#include <ragdollcore/fallprotectpose.hpp>
#include <ragdollcore/fistcontrol.hpp>
#include <ragdollcore/fistplanner.hpp>
#include <ragdollcore/footfall.hpp>
#include <ragdollcore/handdrive.hpp>
#include <ragdollcore/hitreaction.hpp>
#include <ragdollcore/impactdamage.hpp>
#include <ragdollcore/footwork.hpp>
#include <ragdollcore/kickpath.hpp>
#include <ragdollcore/shovepath.hpp>
#include <ragdollcore/aerialstrike.hpp>
#include <ragdollcore/legstep.hpp>
#include <ragdollcore/lifecycle.hpp>
#include <ragdollcore/locomotionsteering.hpp>
#include <ragdollcore/lodge.hpp>
#include <ragdollcore/motiontrack.hpp>
#include <ragdollcore/npcshove.hpp>
#include <ragdollcore/palmparry.hpp>
#include <ragdollcore/passiveragdoll.hpp>
#include <ragdollcore/physicaldefense.hpp>
#include <ragdollcore/posecomposer.hpp>
#include <ragdollcore/reactioncontroller.hpp>
#include <ragdollcore/reactionshape.hpp>
#include <ragdollcore/recoverycontrol.hpp>
#include <ragdollcore/roothold.hpp>
#include <ragdollcore/rootstep.hpp>
#include <ragdollcore/rootstrength.hpp>
#include <ragdollcore/roottarget.hpp>
#include <ragdollcore/situation.hpp>
#include <ragdollcore/spellblow.hpp>
#include <ragdollcore/staggerplan.hpp>
#include <ragdollcore/stancefade.hpp>
#include <ragdollcore/steparbiter.hpp>
#include <ragdollcore/stepplanner.hpp>
#include <ragdollcore/stride.hpp>
#include <ragdollcore/strikecooldown.hpp>
#include <ragdollcore/stumblecatch.hpp>
#include <ragdollcore/supportgrip.hpp>
#include <ragdollcore/swingstats.hpp>
#include <ragdollcore/twoboneik.hpp>
#include <ragdollcore/uprightholder.hpp>
#include <ragdollcore/weaponalignment.hpp>
#include <ragdollcore/weaponcontact.hpp>
#include <ragdollcore/weaponstrings.hpp>
#include <ragdollcore/weaponswing.hpp>
#include <ragdollcore/wheeloutput.hpp>
#include <ragdollcore/wound.hpp>
#include <ragdollcore/woundheal.hpp>

#include "../mwmechanics/ragdollattackstate.hpp"

namespace MWSound
{
    class Sound;
}

namespace MWRender
{
    class JoltDebugDrawer;
}

namespace MWPhysics
{
    class Actor;

    struct PassiveRagdollEntry final : PtrHolder
    {

        // ==== contacts ====
        using SurfaceQuery = std::function<std::optional<std::pair<JPH::RVec3, JPH::Vec3>>(
            JPH::RVec3Arg, JPH::Vec3Arg, float)>;

        // Soft-root fighters: apart from hands and weapons, two different
        // powered bodies do not collide. Their capsules keep them a capsule-width
        // apart while the bodies are wider, so they always overlapped and each
        // balance spring shoved its body into the other (shaking, drift, falls).
        // Arms, hands and weapons still hit everything.
        std::vector<JPH::BodyID> mSoftRootCoreBodies; // sorted
                bool isSoftRootCoreBody(const JPH::BodyID& id) const;
        // A blade left embedded in another fighter when its swing is over
        // (a fast chop rotates through a torso within one step; LinearCast
        // sweeps only linear motion) passes out of the body instead of being
        // pinned there, where the solver's push-out read as a ~300 u/s strike
        // (FIX-08 longsword). OPENMW_RAGDOLL_EMBED_RELEASE_DEPTH, units; 0 = off.
        std::atomic<bool> mContactSwinging{ false };
        std::atomic<std::uint32_t> mContactWeaponBody{ JPH::BodyID::cInvalidBodyID };
        std::atomic<bool> mContactWeaponWideSpearGrip{ false };
        bool mSweepPrevValid = false;
        JPH::RVec3 mSweepPrevHand = JPH::RVec3::sZero();
        JPH::RVec3 mSweepPrevTip = JPH::RVec3::sZero();
        std::array<bool, 2> mSweepPrevFistValid{ false, false };
        std::array<JPH::RVec3, 2> mSweepPrevFistPos{ JPH::RVec3::sZero(), JPH::RVec3::sZero() };
        using WorldImpactMaterial = MWPhysics::WorldImpactMaterial;
        struct PendingWorldImpact
        {
            JPH::RVec3 mPoint = JPH::RVec3::sZero();
            JPH::Vec3 mNormal = JPH::Vec3::sAxisZ();
            float mApproach = 0.0f;
            WorldImpactMaterial mMaterial = WorldImpactMaterial::Stone;
            const MWWorld::LiveCellRefBase* mHitRef = nullptr;
            std::uint64_t mStep = 0;
        };
        std::mutex mWorldImpactMutex;
        std::optional<PendingWorldImpact> mPendingWorldImpact;
        std::uint64_t mLastWorldImpactStep = 0;
                std::optional<PendingWorldImpact> consumeWorldImpact();
        // Head-bonk world impact (e.g. sailing headfirst into a stone archway or low lintel).
        struct PendingHeadBonk
        {
            JPH::RVec3 mPoint = JPH::RVec3::sZero();
            JPH::Vec3 mNormal = JPH::Vec3::sAxisZ();
            float mApproach = 0.0f;
            std::uint64_t mStep = 0;
        };
        std::mutex mHeadBonkMutex;
        std::optional<PendingHeadBonk> mPendingHeadBonk;
        std::uint64_t mLastHeadBonkStep = 0;
                std::optional<PendingHeadBonk> consumeHeadBonk();
        // High-speed ragdoll landing impact backup when vanilla mFallHeight misses
        // a diagonal slope slam or re-jump (e.g. 1584 u/s hillside impact).
        struct PendingFallImpact
        {
            float mImpactSpeed = 0.0f;
            float mPreLandHealth = -1.0f;
            bool mStandRoll = false;
            std::uint64_t mStep = 0;
        };
        std::optional<PendingFallImpact> mPendingFallImpact;
        float mAirborneHealthSnapshot = -1.0f;
        std::uint64_t mLastFallImpactStep = 0;
        // The weapon body follows the equipped slot, not the draw state: a
        // sheathed weapon is invisible but stayed on the hand as a solid body
        // that could catch the walking legs (2026-09-24 play test: tripping,
        // crossed feet and a stuck gait only with the battle axe sheathed).
        // It touches nothing until drawn.
        std::atomic<bool> mContactWeaponSheathed{ false };
        // The guard held this step, for the blade contacts (CLASH-SLIDE).
        std::atomic<bool> mContactGuard{ false };
        // K2_LODGE: the bodies' user data of the fighter this weapon is in (0
        // none): its contacts with them pass through (onContactSettings).
        std::atomic<JPH::uint64> mContactLodgeVictim{ 0 };
        // A sheathed weapon also weighs (nearly) nothing: its full mass left
        // on the swinging hand twisted the upper spine +-22 degrees while
        // walking, against +-8.5 drawn (2026-09-24 play test Q1).
        std::optional<float> mWeaponDrawnMass;
        bool mWeaponMassSheathed = false;
                void updateSheathedWeaponMass(bool sheathed);
        // The weapon arm's springs are raised for the weapon's weight when the
        // rig is built (RAGDOLL_WEAPON_ARM_LOAD: a claymore's right arm up to
        // 1000-1240 Hz) and stayed so sheathed, where the weapon weighs 2%: the
        // stiff right arm followed the run clip's swing while the left lagged
        // (user 10-30 play: "one arm moves more than the other when running";
        // a sheathed warhammer swung the left hand 20 units, the right 31).
        // Sheathed, the right arm takes the left arm's springs; drawn, its own
        // again. OPENMW_RAGDOLL_SHEATHED_ARM=0 = off.
        bool mSheathedArmMirrored = false;
                void updateSheathedArmSprings(bool sheathed);
        // Ranged weapons (bows, crossbows, thrown) reach across the chest, over
        // the shoulder to the quiver, and fold the string elbow up to 2.69 rad
        // (154 deg) with up to 2.56 rad of humeral/wrist twist. Open clavicles,
        // shoulders, elbows, and wrists together while drawn on a kinematic root,
        // and arbitrate resting shoulder limits in one place so braces, falls,
        // or swing motor flushes never snap a ranged shoulder back to corpse cones.
        bool mRangedShouldersOpen = false;
                void restoreRestingShoulderLimits(const RagdollCore::RagdollProfile& profile, std::size_t side);
                void restoreRestingClavicleAndWristLimits(const RagdollCore::RagdollProfile& profile, std::size_t side);
                void restoreRestingElbowLimits(const RagdollCore::RagdollProfile& profile, std::size_t side);
                void updateRangedShoulderLimits();
                void publishContactState();
                void onContactSettings(const JPH::Body& selfBody, const JPH::Body& withBody,
            const JPH::ContactManifold& manifold, JPH::ContactSettings& ioSettings) override;

        // Body against body (user bookmark 15, 2026-09-30: "strength or some
        // other stat - endurance? - should define how much a ragdoll pushes
        // another when they come into contact"): in a contact with another
        // fighter's body each side's limbs weigh (Strength + Endurance) / 100,
        // 0.5..2, so the stronger body shoves and the weaker gives way.
        // OPENMW_RAGDOLL_BODY_PUSH_STATS=0 turns it off.
        std::atomic<float> mContactBodyWeight{ 1.0f };
                void onContactSettingsSided(const JPH::Body& selfBody, const JPH::Body& withBody,
            const JPH::ContactManifold& manifold, JPH::ContactSettings& ioSettings, bool selfIsFirst) override;

                bool onContactValidatePair(const JPH::Body& selfBody, const JPH::Body& withBody) override;

                explicit PassiveRagdollEntry(
            const MWWorld::Ptr& ptr, std::uint64_t serial, MWRender::JoltDebugDrawer* debugDrawer);

                void onContactAdded(const JPH::Body&, const JPH::ContactManifold& manifold, JPH::ContactSettings&) override;

                void onContactObserved(const JPH::Body& selfBody, const JPH::Body& withBody,
            const JPH::ContactManifold& manifold, bool firstBody, float friction) override;


        // BAL-01: diagnostic data only. Contact collection and cache publication
        // never move bodies, change motor targets or consume a control budget.
                static bool balanceTelemetryEnabled();

                static bool balanceAuthorityEnabled();


        // ==== balance ====
// PassiveRagdollEntry, part 2 of 12: balance measurement, intent, behaviours and play metrics.
                static bool balanceMeasurementEnabled();

        std::vector<RagdollCore::BalanceContactObservation> mBalanceContactObservations;
        std::array<bool, 2> mBalanceFootActiveBeforeUpdate{};
        std::array<bool, 2> mBalanceFootGeometryComplete{ true, true };
        std::optional<PassiveRagdollBalanceState> mBalanceSnapshot;
        std::uint64_t mBalanceIntentCaptureSerial = 0;
        PassiveRagdollBalanceIntentState mPendingBalanceIntent;
        PassiveRagdollBalanceIntentState mBalanceIntentBeforeUpdate;
        RagdollCore::BalanceSupportEpisodeAccumulator mBalanceEpisodes;
        RagdollCore::BalanceClosedSupportSegments mPendingInvalidatedBalanceSegments;
        RagdollCore::BalanceAuthorityProfile mBalanceAuthorityProfile;
        RagdollCore::BalanceAuthorityController mBalanceAuthority;
        RagdollCore::BalanceAuthorityStep mBalanceAuthorityStep;
        std::uint64_t mBalanceNextReceiptSerial = 1;
        std::string mBalanceAuthorityCorrection = "disabled";
        float mBalanceAppliedAuthority = 0;
        std::uint32_t mBalanceCorrectedLegMask = 0;
        struct BalanceFootAnchor
        {
            JPH::BodyID mSurfaceBody;
            JPH::RVec3 mSurfacePoint = JPH::RVec3::sZero();
            JPH::Vec3 mContactOffsetInFoot = JPH::Vec3::sZero();
        };
        std::array<std::optional<BalanceFootAnchor>, 2> mBalanceFootAnchors;
        std::uint64_t mBalanceLifecycleEpoch = 0;
        std::string mBalanceLastInvalidation = "created";
        // Diagnostic counters identify adapter observations, not render/clip
        // frames. One animation sample can legitimately feed several solves.
        std::uint64_t mBalanceAnimationSampleSerial = 0;
        std::optional<std::uint64_t> mBalanceAnimationSampleNextStep;
        std::array<std::optional<float>, 2> mBalanceAnimationAngles;
        std::string mBalanceAnimationAvailability = "not-observed";
        std::uint64_t mBalanceComposedPoseSerial = 0;
        std::optional<std::uint64_t> mBalanceComposedStep;
        std::array<std::optional<float>, 2> mBalanceComposedAngles;
        std::array<std::optional<JPH::RVec3>, 2> mBalanceComposedFeet;
        std::string mBalanceComposedSource = "none";
        std::array<PassiveRagdollBalanceKneeState, 2> mBalanceKneesBeforeUpdate;
        std::array<std::optional<JPH::RVec3>, 2> mBalanceReferenceFeetBeforeUpdate;

                void clearPendingBalanceIntent(std::string_view reason);

                void observeBalanceQueuedIntent(const osg::Vec3f& velocity,
            std::uint64_t nextPhysicsStep, unsigned renderFrame);

                void prepareBalanceIntent();

                static void traceBalanceIntent(const PassiveRagdollBalanceState& snapshot);
                void observeBalanceAnimationInput(bool evaluatedAnimation, bool sampledRecovery, std::uint64_t nextStep);

                bool driveBalanceObservedPose(const RagdollCore::RagdollPose& pose, std::string_view source,
            std::span<const std::size_t> disabled = {});

        // Called under mContactMutex while Jolt already owns both body locks.
                void observeBalanceContact(std::size_t bodyIndex, const JPH::Body& selfBody,
            const JPH::Body& surfaceBody, const JPH::ContactManifold& manifold,
            bool firstBody, float friction);

        // Immediately before Update, after every control/activation operation.
        // No callback does not prove no support for a sleeping foot. Do not
        // wake it for telemetry; retain that availability gap instead.
                void prepareBalanceStep(const JPH::PhysicsSystem& physics);

                static const char* balanceSegmentEndName(RagdollCore::BalanceSupportSegmentEnd end);

                void resetBalanceEpisodes(std::string_view reason);

                static void traceBalanceEpisodes(const PassiveRagdollBalanceState& snapshot);

                static void traceBalanceSnapshot(const PassiveRagdollBalanceState& snapshot);
                void invalidateBalanceSnapshot(std::string_view reason);

                static const char* balanceAvailability(RagdollCore::BalanceSupportAvailability value);

                void captureBalanceStep(const JPH::PhysicsSystem& physics,
            const RagdollCore::ActiveControllerProfile& profile, JPH::EPhysicsUpdateError updateError);

                static std::string_view balanceAuthorityStatusName(RagdollCore::BalanceAuthorityConsumeStatus status);

                void stepBalanceAuthority(std::uint64_t physicsStep, float duration);

                void observeBalanceDisturbance(
            std::uint64_t occurrencePhysicsStep, float magnitude, JPH::BodyID affectedBody);

        // Diagonal walking plays the forward clip while the character slides
        // sideways: the body dragged the pelvis across legs stepping straight
        // ahead and the physical feet crossed 22% of the time (play test
        // 2026-09-24 M7 "when walking diagonally sometimes the legs would
        // cross"). The legs turn toward the direction of travel (hips,
        // knees and feet about the pelvis, at most 45 degrees, smoothed);
        // the upper body keeps facing forward. Only within 80 degrees of
        // forward. OPENMW_RAGDOLL_LEG_TRAVEL_YAW = gain (0 off).
        // Swing footwork (alpha 0.4 item 2). The pelvis takes a share of the
        // chest's turn toward the weapon (the spine targets keep the full
        // turn, so the spine joints carry the rest), and a committed swing
        // or a click strike moves the weight forward along the facing: the
        // soft root's target leads the body by up to `shift` units, and
        // while it does, catch steps may run so the feet step in when the
        // weight passes them. OPENMW_RAGDOLL_SWING_HIPS="share,shift,in,out"
        // (share of the chest turn, units, ramp-in and release seconds;
        // 0,0 = off).
        float mSwingWeight = 0.0f;
        float mSwingHipTurn = 0.0f;
        float mLimpDip = 0.0f;
                bool swingFootworkActive() const;
                static const std::array<float, 5>& swingHipsSettings();
                std::pair<float, JPH::Vec3> swingHipsAndWeight(float duration);
        // THRUST-02 (user 10-31: "can we make it so the thrust is more evident?
        // ... thrusting with the claymore the sword doesnt travel that much"):
        // a thrust is driven by the body, not the arm alone (the longsword's
        // keys moved the hand 36 units; a two-hander's support hand holds the
        // weapon hand back). Through a thrust's late wind-up the weight goes
        // back and the trunk leans back a little (`draw back` of the drive);
        // through its cut the weight goes forward `units`, the trunk bends
        // forward `bend` rad and the weapon hand is asked `reach` units further
        // along the blade (the trunk carries the shoulder there; not fists or
        // daggers, which have SHORT_REACH). The drive eases in at 10/s and out
        // at 3/s; the player's thrusts only (NPC duels were tuned without it).
        // OPENMW_RAGDOLL_HSC_THRUST_LUNGE = "units, bend rad, reach
        // units, draw back share" (0 = off).
                static const std::array<float, 4>& thrustLungeSettings();
        // The thrust's drive (-draw back .. 1) as the body takes it, and the
        // route's wish this step.
        float mThrustDrive = 0.0f, mThrustDriveWant = 0.0f;
        // K2_THRUST_PLANT (settled): a standing thrust keeps its feet - the
        // thrust's own shift of the body (the weight back, then
        // HSC_THRUST_LUNGE's units forward) is given to Footfall and the
        // standing catch as a planted shift (FootfallInput::mPlantedShift),
        // which they take out of the body's place and speed before judging a
        // step. Without it they read the lunge as the body leaving its
        // stance and stepped after it.
        // The thrust's shift of the root this step (world) and its rate.
        JPH::Vec3 mPlantedShift = JPH::Vec3::sZero(), mPlantedShiftVelocity = JPH::Vec3::sZero();
        // TRAJ-01: the committed attack's cut, the commanded tip (world), for
        // the reticle; empty out of a committed attack.
        std::vector<JPH::RVec3> mHscPreview;
        // Where that cut meets the foe (K2_AIM_PREVIEW), world; hit or the closest pass.
        std::optional<JPH::RVec3> mHscMark;
        bool mHscMarkHit = false;
        float mHscMarkGap = 0.0f; // its depth into the body (negative) or the pass's gap
        float mFistShift = 0.0f;
        float mHscLungeShift = 0.0f;
        float mHscLungeGap = -1.0f; // the foe beyond the blade's sweet reach (units; -1 unknown)
        // OPENMW_RAGDOLL_HSC_LUNGE = "dagger, fists, other weapons" units the
        // weight goes forward into a wheel attack (0 = off).
                static const std::array<float, 3>& runBobSettings();
        std::optional<float> mRunBobMean; // the run clip pelvis height's running mean (RUN_BOB)
        float mRunBobShare = 0.0f;
        std::optional<float> mRunBobHeading; // the request's heading last step (RUN_BOB turn fade)
        float mRunBobTurnRate = 0.0f; // its smoothed turn rate, rad/s
                float hscLungeUnits() const;
        float mLegTravelYaw = 0.0f;
                void applyLegTravelYaw(RagdollCore::RagdollPose& drivePose, float duration);

        // Running back-kick: Morrowind's run clip kicks the trailing foot ~42
        // units behind the pelvis; since the stride matches the running speed
        // the physical legs reproduce it and it read as arcadey (play test
        // 2026-09-24 N1 "the legs are going back too far when running"). A
        // trailing foot target beyond 25 units behind the pelvis keeps only
        // this fraction of the excess. OPENMW_RAGDOLL_RUN_BACK_KICK (1 = off).
                void applyRunBackKick(RagdollCore::RagdollPose& drivePose);

        // Foot grounding: the clips assume flat ground. On stairs the
        // character controller steps up 16 units at a time, the clip's feet
        // hovered 10-25 units over the physical ones and the body was hauled
        // up with its legs trailing (play test 2026-09-24 M9: "on the stairs
        // the legs just didn't move and floated"). Each foot target is moved
        // by the height of the ground under it relative to the ground under
        // the character (probed straight down, smoothed, +-24 units).
        // OPENMW_RAGDOLL_FOOT_GROUNDING = gain (0 off).
        std::array<float, 2> mFootGroundOffset{ 0.0f, 0.0f };
        // Stance grounding: the run clip holds even its stance foot ~6
        // units higher than the walk (lowest target foot 13.6 vs 7.4 at the
        // same pelvis height). The unarmed body sagged to the floor anyway;
        // the stiffer armed body ran with its lowest foot 15 units up and
        // only brushed the floor ("a straightened leg hop thing when
        // running", 2026-09-24 P5). The clip's own resting foot height is
        // learned while standing; a moving stance foot held above it is
        // pulled down by the excess (lowest armed running foot median 15.4
        // -> 11.3, unarmed 5.2 -> 4.0, walking unchanged).
        // OPENMW_RAGDOLL_STANCE_GROUND = gain (0 off).
        std::optional<float> mFootRestHeight;
        // Jump tuck: Morrowind has no third-person jump clip, so the target
        // pose kept straight legs through the whole jump ("jumping has no
        // animation", 2026-09-24 play test Q4). While the character is off
        // the ground both feet are drawn up (knees fold) and let down again
        // as it falls. OPENMW_RAGDOLL_JUMP_TUCK = units (0 off).
        float mJumpTuck = 0.0f;
        std::array<float, 2> mStanceGroundOffset{ 0.0f, 0.0f };
                void applyFootGrounding(RagdollCore::RagdollPose& drivePose, float duration);

        // Swing clearance: a swinging foot that hangs lower than the clip
        // asks (measured: ~5 units of lift per step against 15, the right
        // foot scuffing the floor mid-swing, play test 2026-09-24 M1-M3)
        // gets its motor target raised by the deficit through leg IK, so the
        // knee folds more. The clip's swing is recognised by its foot being
        // above the other foot. OPENMW_RAGDOLL_SWING_CLEARANCE = gain (0 off).
                void applySwingClearance(RagdollCore::RagdollPose& drivePose);

        // Footfall: the legs' steps (ragdollcore/footfall.hpp, docs/ragdoll/STEPPING.md).
        unsigned mArmTraceTick = 0; // OPENMW_RAGDOLL_ARM_TRACE sampling
                static bool footfallEnabled();
        // OPENMW_RAGDOLL_FOOTFALL_GAITS names the table ("0" = none); by
        // default footfall-gaits.cfg next to OPENMW_RAGDOLL_SETTINGS.
                static const std::optional<RagdollCore::FootfallGaitTable>& footfallGaitTable();
        static const RagdollCore::MotionTrackLibrary& motionTrackLibrary();
        const RagdollCore::MotionTrackRig* ensureMotionTrackRig();
        void clearTrackLatchedContacts();
        void applyTrackHandContacts(RagdollCore::RagdollPose& drive, const RagdollCore::MotionTrackSample& sample,
            JPH::Vec3Arg headingForwardWorld, float legReachWorld, float blendWeight);
        std::optional<RagdollCore::FootfallController> mFootfallLibrary;
        RagdollCore::FootfallOutput mFootfallLibraryOutput;
        std::array<RagdollCore::FootfallLegSprings, 2> mFootfallLibrarySprings{};
        bool mFastSprintLimitsModified = false;
        std::array<bool, 2> mLastGroundedPinned{ false, false };
        std::array<bool, 2> mLastGroundedSwinging{ false, false };
        // The library Footfall drives the legs (the in-engine copy and the
        // FOOTFALL_SHADOW comparison modes were retired 11-01: they had not
        // run since 09-28, and two fixes written into them never ran).
                bool footfallLibraryDrives() const;
        // The playthrough's metrics (test review 10-30: the package records no
        // sessions, so its log carries the play report's running numbers):
        // every 60 s of running, one RAGDOLL_PLAY_METRICS line - running
        // steps, the share with no foot planted, flights of 0.25 s or more,
        // and landing reaches since the last line (play_metrics.py reads it).
        // OPENMW_RAGDOLL_PLAY_METRICS=0 = off.
        float mPlayRunTime = 0.0f, mPlayRunAir = 0.0f, mPlayFlight = 0.0f;
        int mPlayLongFlights = 0;
        unsigned mPlayReachesLogged = 0;
                void stepPlayMetrics(float duration);
        float mPlayMoveTime = 0.0f, mPlayMoveLegsLead = 0.0f, mPlayRunLegsLead = 0.0f;
        std::map<std::string, float> mPlayLeadShut;
                void logPlayMetrics();
                bool footfallPinnedAt(std::size_t side) const;
                bool footfallSwingingAt(std::size_t side) const;
        // Stance legs hold the pelvis outside bracing (PGC proposal 10-02, sim
        // pushes 15-27k: falls 49 -> 31 of 144 always on, slide +3..11 u;
        // catch-only 49 -> 40, no slide change). OPENMW_RAGDOLL_STANCE_HOLDS
        // = 0 off, 1 always, 2 while a catch runs or 1 s after a hit.
                bool stanceHoldsWanted() const;
        // PGC-03 C8, smart landing. OPENMW_RAGDOLL_SMART_LANDING = "release
        // speed u/s, crouch units per u/s of impact, most crouch units, crouch
        // seconds, stumble margin units" (unset = off: every landing faster
        // than the profile's 200 u/s released the root, and running off a
        // ledge or down a staircase fell 2/2). On: the root holds through
        // landings below the release speed, the body crouches by the impact
        // (pelvis and knees) and eases up, the run-out steps carry the
        // momentum, and a landing whose capture point lies `margin` past the
        // feet turns into a stagger plan.
        struct SmartLanding
        {
            bool mOn = false;
            float mRelease = 650.0f, mPerSpeed = 0.06f, mMaximum = 22.0f, mSeconds = 0.5f, mStumbleMargin = 25.0f;
        };
                static const SmartLanding& smartLanding();
        // PGC-03 C8b, the drop roll: a drop too hard to land on the feet (the
        // hard-landing release starts near a 745 u/s touchdown, ~440 u, and
        // fell) while travelling forward is rolled out over a shoulder - the
        // hands meet the ground, the root pitches the body over (measured,
        // never ahead of it by more than `lead`), the legs tuck, and the body
        // stands up running; above `back` it rolls onto the back and falls
        // there. A stall, a twist or a timeout falls where the body is.
        // OPENMW_RAGDOLL_DROP_ROLL = "from u/s (predicted touchdown speed),
        // forward u/s (faster: along the travel, slower: the facing), back
        // base u/s, back per Acrobatics, strength, support,
        // lead deg, radius u, timeout s, player only, shoulder line, head turn,
        // twist, run from u/s, run speed u/s"
        // (unset = off).
        // OPENMW_RAGDOLL_DROP_ROLL_TRACE=1 logs RAGDOLL_ROLL_STEP each step.
        struct DropRoll
        {
            bool mOn = false;
            float mFrom = 680.0f, mForward = 80.0f, mBackBase = 950.0f, mBackPerAcro = 3.0f, mStrength = 0.35f,
                  mSupport = 0.3f, mLeadDeg = 50.0f, mRadius = 24.0f, mTimeout = 1.4f;
            int mPlayerOnly = 1;
            // The shoulder line (tan of the axis's turn toward the travel: 0 =
            // straight over the head) and the head's turn away from it (rad).
            // 0.466/0.4 (25 deg): the head centre came down to 4-8 u off the
            // ground on every roll (DROP-01, 10-12).
            float mShoulder = 0.466f, mHeadTurn = 0.4f;
            // A twist: the torso's up this far along the roll axis for 0.25 s
            // (0.7 for 0.15 s aborted 1 in 3 rolls that would have stood).
            float mTwist = 0.85f;
            // The running tier (fields 14-15): a drop or jump landing at
            // `runFrom` u/s or more also rolls when the body left the ground
            // at `runSpeed` u/s or more along the facing - in play the drops
            // land at 230-470 u/s, under `from` (600) every time (10-12).
            float mRunFrom = 0.0f, mRunSpeed = 150.0f;
        };
                static const DropRoll& dropRollSettings();
        // ACRO-01 (docs/ragdoll/designs/ACRO-01-roll-and-get-up.md): the
        // drop roll and the get-up by Acrobatics. Skill q = Acrobatics x
        // Morrowind's fatigue term / 125 (0..1).
        // - outcome 1: a roll lands on the back when vanilla's landing would
        //   knock the actor down (fall damage at the height the touchdown
        //   speed implies above Acrobatics x fatigue term; at Acrobatics 10
        //   rested above ~545 u, 30 ~890 u, 50 ~1370 u) instead of
        //   DROP_ROLL's back base + per Acrobatics;
        // - the roll's turn rate cap from `rate low` to `rate high` rad/s
        //   (DROP_ROLL: 8 for all) and its carry-out steps only under a
        //   capture margin of -25 - 25 q (was -25);
        // - the tuck: each foot to `tuck fwd` of the leg in front of its hip
        //   and `tuck low..high` under it (knees to the chest; was the foot
        //   lifted 0.55 of the leg up the body and 0.1 forward),
        //   the trunk curl 0.6 + 0.3 q, chin 0.6 + 0.2 q, head turn
        //   x 0.7 + 0.6 q;
        // - the get-up clip at the Agility speed x `getup low..high`, after
        //   `lie low..high` s more on the ground (worldimp.cpp, recovery
        //   request below);
        // - the run carried through: rolling and in the first 0.3 s of the
        //   rise, the root leads the pelvis along the travel by what its
        //   speed lacks of `keep low..high` x the speed at the arming (0.15 s
        //   of it; 0 = no lead). In play a roll kept a median 31% (202 ->
        //   54 ... 432 -> 129 u/s, 9 rolls 10-31/11-01).
        // - `posture` 0 keeps DROP_ROLL's curl and head; `tuck mode` 0 keeps
        //   its tuck (the foot lifted 0.55 of the leg up the body, 0.1
        //   forward) - each roll part can be had alone: rate low = high = 8
        //   and keep 0,0 are DROP_ROLL's too.
        // OPENMW_RAGDOLL_ACRO_ROLL = "outcome, rate low, rate high, tuck low,
        // tuck high, tuck fwd, getup low, getup high, lie low, lie high,
        // keep low, keep high, posture, tuck mode" (unset or 0 = off).
        // Measured (11-01, play switches, DROP-01 acro 10/90 + the 120 ledge
        // run, 1 run off, 3-4 on): the outcome - Acrobatics 10 fails the
        // 500 and 800 towers 6/6 (off 0/6), 90 never; the get-up after a
        // fall - off lie 0.50 + rise 3.84 s (clip 0.45), Acrobatics 90 0.60 +
        // 2.75 (0.65), 10 1.25 + 4.16 (0.41), 0 re-falls in 14. The roll's
        // parts made it worse and are off by default: rate 6.5-8.5, hip
        // tuck 0.45/0.2/0.3, posture and keep 0.3-0.75 together stalled or
        // twisted Acrobatics 90's walk off 500 3/3 (off 1/1 slow) and the 800
        // run 1/3, and the hip fold rose only ~100 -> 115-136 deg; with them
        // off ("1,8,8,0.45,0.2,0.3,0.85,1.5,0.8,0,0,0,0,0") 6/6 stood,
        // leaving at 76-119 u/s as off.
        struct AcroRoll
        {
            bool mOn = false;
            float mOutcome = 1.0f, mRateLow = 8.0f, mRateHigh = 8.0f, mTuckLow = 0.45f, mTuckHigh = 0.2f,
                  mTuckForward = 0.3f, mGetUpLow = 0.85f, mGetUpHigh = 1.5f, mLieLow = 0.8f, mLieHigh = 0.0f,
                  mKeepLow = 0.0f, mKeepHigh = 0.0f, mPosture = 0.0f, mTuckMode = 0.0f;
        };
                static const AcroRoll& acroRollSettings();
        // Acrobatics x fatigue term / 125, 0..1 (0 for creatures).
                float acroSkill() const;
        // Parkour Framework: Khajiit & Argonian beast races unlock agile
        // movement mastery earlier (Acrobatics 75+ / Agility 70+); other races
        // unlock full master curl-rolls & wall-running at 100+ Acrobatics/Agility.
                bool beastParkourRace() const;
                float parkourRollMastery() const;
                float parkourWallMastery() const;
        // Morrowind's landing (CharacterController, getFallDamage): the fall
        // knocks the actor down when its damage exceeds Acrobatics x fatigue
        // term. Height from the touchdown speed (v^2 / 2g).
                float vanillaFallDamageAtSpeed(float touchdownSpeed) const;
                bool vanillaLandingKnocksDown(float touchdownSpeed) const;
                float vanillaKnockdownLandingSpeed() const;
                static bool dropRollTrace();
        // PGC-03 D10, slope stance (the user's "friction pose"): on steep
        // ground or while the capsule slides, the body crouches (centre of
        // mass down), leans into the slope, puts its arms out and its planted
        // feet grip harder; while sliding the body leads (the capsule follows).
        // OPENMW_RAGDOLL_SLOPE_STANCE = "start deg, full deg, crouch units,
        // lean rad, arms rad, grip x" (unset = off).
        struct SlopeStance
        {
            bool mOn = false;
            float mStart = 22.0f, mFull = 40.0f, mCrouch = 14.0f, mLean = 0.25f, mArms = 0.5f, mGrip = 1.8f;
        };
                static const SlopeStance& slopeStanceSettings();
        // PGC-03 D11, edge teeter: standing near an edge with the body drifting
        // toward it (no walk asked that way), the hips go back, the torso
        // leans away, the arms windmill; a body whose momentum would carry it
        // over steps back. OPENMW_RAGDOLL_EDGE_TEETER = "distance u, hips u,
        // lean rad, windmill rad, windmill Hz" (unset = off).
        struct EdgeTeeter
        {
            bool mOn = false;
            float mDistance = 45.0f, mHips = 8.0f, mLean = 0.3f, mWindmill = 1.3f, mHz = 2.2f;
        };
                static const EdgeTeeter& edgeTeeterSettings();
        RagdollCore::RagdollPose mArmAbsDrivePose; // ARMABS_TRACE: the last pose given to the motors
        std::string mArmAbsDriveSource;
        // ARMABS_TRACE: contacts on an arm's bodies (upper arm, forearm,
        // hand, shield) since the last trace line; one row per body pair.
        struct ArmAbsContact
        {
            int mBody = -1, mOtherBody = -1, mLayer = -1, mCount = 0;
            std::uint32_t mOtherId = 0;
            std::string mWith; // self / own (the actor's capsule) / the other actor's refid / static
            JPH::Vec3 mNormal = JPH::Vec3::sZero(); // pushes the arm body out, world
            float mDepth = 0.0f;
        };
        std::vector<ArmAbsContact> mArmAbsContacts; // guarded by mContactMutex
                static bool armAbsTraceOn();
        // OPENMW_RAGDOLL_ARM_SELF_NOCOLLIDE (test only, default 0): 1 = an arm
        // body (upper arm, forearm, hand, shield) collides with none of its
        // actor's other bodies; 2 = nor with the actor's own capsule.
                static int armSelfNoCollideTest();
        // The body index when the body is an arm's upper arm, forearm or
        // hand, or the shield.
                std::optional<std::size_t> armBodyIndex(const JPH::BodyID& id) const;
                void noteArmAbsContact(const JPH::Body& selfBody, const JPH::Body& withBody,
            const JPH::ContactManifold& manifold, bool firstBody);
        std::size_t mArmAbsDisabled = 0;
        float mSlopeStance = 0.0f; // 0..1
        JPH::Vec3 mSlopeDownhill = JPH::Vec3::sZero();
        float mHillClimbBlend = 0.0f; // 0..1 quadrupedal steep-hill scramble / climb
        float mHillClimbPhase = 0.0f;
        JPH::Vec3 mHillClimbDir = JPH::Vec3::sAxisY();
        float mTeeter = 0.0f; // 0..1
        float mTeeterPhase = 0.0f;
        bool mTeeterStepped = false;
        JPH::Vec3 mTeeterToward = JPH::Vec3::sAxisY(); // toward the edge
        unsigned mTeeterEpisodes = 0;
                void updateBalanceBehaviours(float dt);
        // The balance behaviours' posture over the reflex: the stagger, the
        // slope stance and the teeter (rotation vectors in the body frame).
        // Reaction extras (STEPPING audit 11-01, item 22; our own
        // numbers): a wounded body looks at the wound and a free
        // hand goes to it for `wound` s; lying hurt (health under `writhe` of
        // its base) it writhes - knees drawn up in turn, the trunk curling -
        // where the lying body is still powered; a long fall (airborne past
        // `flail` s in a real drop) flails - the free arms circle and the legs
        // pedal. OPENMW_RAGDOLL_REACTION_EXTRAS = "wound s, writhe health share,
        // flail s" (each 0 = off).
                static const std::array<float, 3>& reactionExtrasSettings();
        std::optional<std::size_t> mWoundBody;
        JPH::Vec3 mWoundLocal = JPH::Vec3::sZero(); // the wound in its body's frame
        float mWoundLeft = 0.0f, mExtrasClock = 0.0f, mWrithe = 0.0f, mFlail = 0.0f;
        float mWearyHurt = 0.0f, mWearyTired = 0.0f;
        float mWearyActiveScale = 1.0f;
        float mWoundLookBlend = 0.0f;
        std::optional<std::size_t> mWoundHand; // the arm reaching for it
        JPH::RVec3 mWoundWorld = JPH::RVec3::sZero();
                void noteWound(const RagdollCore::Blow& blow);
                void stepReactionExtras(float dt);
        // The wound hand's free arm. Balance V3 stage 2: the wound-hand weight of the
        // arm's holder (armarbiter; it runs before this step's claims, so the holder is
        // the owner the arm ended the last step with): a weapon hand does not leave its
        // weapon for the wound. Before (and stage < 2): the posture's free list.
                bool woundHandFree(std::size_t side) const;
                void reactionExtrasOverlay(RagdollCore::ReflexPose& reflex, const std::array<float, 2>& armFree) const;
                void balancePostureOverlay(RagdollCore::ReflexPose& reflex) const;
        float mLandingCrouch = 0.0f, mLandingCrouchPeak = 0.0f, mLandingCrouchAge = 0.0f;
                float landingCrouchNow() const;
                void stepLandingCrouch(float dt);
        // The drop roll's state (dropRollSettings; updateDropRoll runs it).
        // Armed: the touchdown is near and hard; Absorb: the first 0.12 s on
        // the ground, hands down; Roll: over the shoulder; Rise: back on the
        // feet, the root's hold eased back in.
        enum class RollPhase
        {
            None,
            Armed,
            Absorb,
            Roll,
            Rise
        };
        RollPhase mRollPhase = RollPhase::None;
        float mRollPhaseTime = 0.0f, mRollTotal = 0.0f;
        // theta: the pelvis's measured pitch about the roll axis since the
        // touchdown (unwrapped, rad); target: the root's, at most `lead` ahead.
        float mRollTheta = 0.0f, mRollThetaRawLast = 0.0f, mRollTarget = 0.0f, mRollRate = 0.0f;
        float mRollStallTime = 0.0f, mRollTwistTime = 0.0f;
        float mRollImpact = 0.0f, mRollPredicted = 0.0f, mRollRiseZ = 0.0f;
        float mRollTuck = 0.0f, mRollPosture = 0.0f; // 0..1 fades
        float mRollLastStrength = 1.0f; // the soft root's strength last step (trace)
        bool mRollToBack = false, mRollOwnsLanding = false, mRollBaseSet = false, mRollHandsReleased = false;
        RagdollCore::RollStyle mRollStyle = RagdollCore::RollStyle::ForwardDrop;
        bool mRollUkemi = false;
        bool mRollFromGround = false; // a dodge roll (beginDodgeRoll), not a drop's
        bool mRollFromGetUp = false; // K2_GETUP_REACT roll from late get-up or post-get-up
        bool mRollEntryZSet = false;
        double mRollEntryZ = 0.0;
        bool mRollLowSide = false; // a get-up roll below fullGetUpRollUnlocked: low, short, sideways
        float mPlayerGetUpRollWait = 0.0f; // s left of the player's dodge press during a get-up
        bool mRollTrackApplied = false;
        float mRollEntryYaw = 0.0f;
        RagdollCore::MotionTrackPlayer mRollTrackPlayer;
        RagdollCore::MotionTrackPlayer mGetUpTrackPlayer;
        const RagdollCore::MotionTrack* mActiveGetUpTrack = nullptr;
        float mGetUpTrackElapsed = 0.0f;
        const RagdollCore::MotionTrack* mHitReactionTrack = nullptr;
        float mHitReactionElapsed = 0.0f;
        float mHitReactionDuration = 0.0f;
        float mHitReactionWeight = 0.0f;
        const RagdollCore::MotionTrack* mLandTrack = nullptr;
        float mLandTrackElapsed = 0.0f;
        float mLandTrackDuration = 0.0f;
        float mFallBraceElapsed = 0.0f;
        float mJumpPeakAirSpeed = 0.0f;
        const RagdollCore::MotionTrack* mJumpTrack = nullptr;
        float mJumpTrackTime = 0.0f;
        float mJumpTrackSpan = 0.8f;
        bool mJumpTrackIsFlip = false;
        const RagdollCore::MotionTrack* mDodgeTrack = nullptr;
        float mDodgeTrackElapsed = 0.0f;
        float mDodgeTrackDuration = 0.0f;
        std::vector<RagdollCore::DeathLimit> mDeepFlexionCloseLimits;
        float mDeepFlexionCloseTime = 0.0f;
        std::optional<RagdollCore::MotionTrackRig> mMotionTrackRig;
        std::array<std::optional<JPH::RVec3>, RagdollCore::sMotionEffectorCount> mTrackLatchedContacts;
        std::array<bool, 2> mRollHands{ false, false }; // a hand the roll planted (brace)
        float mRollSide = 1.0f; // +1 over the right shoulder, -1 the left
        float mRollSkill = -1.0f; // ACRO-01 q at the arming (-1: ACRO_ROLL off)
        float mRollEntrySpeed = 0.0f; // horizontal u/s at the arming
        float mRollRiseTime = 0.5f; // Agility/Acrobatics scaled rise duration (s)
        float mRollAbsorbTime = 0.12f; // Agility/Acrobatics scaled absorb tuck duration (s)
        float mRollRateCap = 8.0f; // Agility/Acrobatics scaled angular rate cap (rad/s)
        float mRollRateScale = 1.0f; // Agility/Acrobatics scaled Kimodo roll speed multiplier
        float mRollSpeedKeep = 0.85f; // Entry horizontal speed preserved across roll
        float mRollTrackRateScale = 1.0f; // Kimodo track playback multiplier matching roll speed
        JPH::Vec3 mRollGroundTravel = JPH::Vec3::sZero(); // horizontal velocity, last supported step
        // The body's own up and forward in the model frame at the touchdown:
        // the roll's tuck pulls the feet in along these. (World up, as the
        // jump tuck has it, points away from the hips once the body is
        // upside down - the legs went up straight, a handspring, 10-13.)
        std::optional<JPH::Vec3> mRollModelUp, mRollModelForward;
        JPH::Vec3 mRollAxis = -JPH::Vec3::sAxisX(), mRollTravel = JPH::Vec3::sZero();
        JPH::Quat mRollBase = JPH::Quat::sIdentity();
        JPH::RVec3 mRollLand = JPH::RVec3::sZero();
        double mRollGround = 0.0;
        unsigned mRolls = 0, mRollStands = 0, mRollBacks = 0, mRollAborts = 0;

        // ==== rollanddodge ====
// PassiveRagdollEntry, part 3 of 12: the drop roll and the dodge.
                RagdollCore::RollAgilityTuning computeRollAgilityTuning(bool fromCrouch) const;
                void applyRollAgilityTuning(const RagdollCore::RollAgilityTuning& tuning);
                bool rollOwnsBody() const;
                bool rollOwnsLegs() const;
                bool rollLeads() const;
                static const std::array<float, 3>& rollRunOut();
                bool rollGivesKeysBack() const;
                bool rollHoldsWeaponArms() const;
                bool rollWeaponNoclip() const;
                bool armHoldsRollProtectedItem(std::size_t side) const;
        // A body vector's angle about the roll axis from straight up (positive
        // = pitched along the travel). atan2 of the vector, so a twist off
        // the axis does not drift it the way summed step rotations did.
                float rollTheta(JPH::Vec3Arg v) const;
                RagdollCore::DropRollState dropRollState() const;
                void storeDropRollState(const RagdollCore::DropRollState& r);
        bool mRollFrictionReduced = false;
        bool mDeepFlexionThighsOpen = false;
        float mRollPovPitch = 0.0f;
        float mRollPovRoll = 0.0f;
                void publishRollCameraPov(bool active) const;
                void setRollBodyFriction(bool low);
                void resetDropRoll(const char* why);
                bool tryUkemiBreakfall(const char* cause, const RagdollCore::BalanceVec2& direction);
        // The roll may run: the powered player (or, player only off, any
        // humanoid) upright on a held root, no hit, no mantle.
                bool dropRollCanRun(bool allowGetUpRoll = false, bool allowHitStun = false) const;
                bool npcCanCombatRoll() const;
                bool isInLateGetUpForReaction() const;
                bool finishGetUpForReaction(const char* why);
                bool isNpcLaneSafe(JPH::Vec3Arg travel, float distance, float halfWidth, bool checkWall,
                    const char* kind = nullptr) const;
                bool canGetUpRollAlong(JPH::Vec3Arg travel, bool allowAfterBlow) const;
                bool beginGetUpRoll(JPH::Vec3Arg travel, bool allowAfterBlow);
                bool fullGetUpRoll() const;
                static float npcRollLane(float speed, bool lowSide);
                bool beginPlayerGetUpRoll();
                std::pair<float, float> drawGetUpReactRolls();
                std::optional<JPH::Vec3> rollBodyUp(std::size_t body, JPH::Vec3Arg localUp) const;
        // Combat rolling in fighting: double-tap dodge detection, post-roll riposte
        // counter window, and NPC tactical combat-roll cooldown.
        float mSinceLastDodgeTap = 1e6f;
        float mRollCounterWindow = 0.0f;
        float mNpcCombatRollCooldown = 0.0f;
        bool mDodgeDoubleTap = false;
        // The touchdown speed from which the roll takes this landing: `from`,
        // or `runFrom` when the body left the ground running along the facing.
                float dropRollFrom() const;
                bool rollArmBusy(std::size_t side) const;
                bool playerForcesRoll() const;
        // Arms the roll for a touchdown `timeToTouchdown` s ahead at
        // `touchdownSpeed`: travelling forward along the facing, with a clear
        // flat lane from the landing on (180 u, no wall). When `forced` (player
        // holding Ctrl/Sneak in the air), bypasses low-Acrobatics auto-roll
        // gates and relaxes takeoff direction so the player can roll on demand.
                bool dropRollArm(float touchdownSpeed, float timeToTouchdown, bool forced = false);
                void beginDropRoll(float impact);
                void endDropRoll(const char* result, bool fall);
        // One physics step of the drop roll (after the fall grab).
                void updateDropRoll(float dt, const RagdollCore::ActiveControllerProfile& profile);
                void releaseRollHands();
                void plantRollHands(const RagdollCore::ActiveControllerProfile& profile);
        // The root during the roll: pitched about the roll axis to the
        // target from the yaw at the touchdown, lowered on the absorb, at the
        // pelvis's own height rolling (the ground carries the body), eased
        // back up to the standing height on the rise.
                void dropRollRootTarget(JPH::RVec3& position, JPH::Quat& rotation);
                void onSmartTouchdown(float impact);
                float footfallRootDrop() const;
                const std::unordered_map<std::size_t, JPH::Vec3>& footfallAngularVelocity() const;
                bool footfallDrivesLeg(std::size_t side) const;

        // Scoped recovery (PGC zero-falls research, PORT-SCOPED-RECOVERY-2026-10-03.md):
        // after a hit of at least 25 u/s (impulse / mass), a recovery episode
        // runs until the body is balanced for 0.3 s, the catch reports
        // recovered, it falls, or 3 s pass. While it runs: shorter quicker
        // steps without the reference gait (procedural stride 0.5), the swing
        // finishes its travel by half the swing (planar finish 0.5), PGC's
        // swing spring follows the leg motors' foot goal as an implicit
        // (stable) spring, and planted supported ankles are twice as stiff.
        // Offline: fresh pushes 18 -> 3 falls of 64, plain gait unchanged.
        // OPENMW_RAGDOLL_SCOPED_RECOVERY=1 (default 0).
                static bool scopedRecovery();
        // The pieces, for ablation: s procedural stride, p planar finish,
        // g the swing spring on the motors' foot goal (implicit), a stiff
        // ankles. OPENMW_RAGDOLL_SCOPED_PIECES (default "spga").
                static bool scopedPiece(char piece);
                static RagdollCore::FootfallSettings footfallLibrarySettings();
        bool mScopedEpisode = false;
        float mScopedTime = 0.0f, mScopedBalanced = 0.0f;
        bool mScopedCatchSeen = false;
        std::optional<std::uint64_t> mScopedStep;
        float mScopedDt = 0.0f;
        std::array<JPH::Vec3, 2> mScopedGoalVelocity{ JPH::Vec3::sZero(), JPH::Vec3::sZero() };
        std::array<bool, 2> mScopedAnkle{ false, false };
                void beginScopedRecoveryDv(float deltaV);
                void beginScopedRecovery(float impulse);
        // Once per physics step, from the Footfall input: whether the episode
        // still runs.
                bool updateScopedRecovery(float dt);
        // Planted, supported ankles twice as stiff during the episode.
                void applyScopedAnkles();
        // Anchor yield (synchronizePoweredRoot): time standing still off the
        // anchor, and whether the anchor is easing to the body.
        float mAnchorYieldTimer = 0.0f;
        float mStaggerSettle = 0.0f, mStaggerSettleTime = 0.0f, mStaggerSettling = 0.0f;
        bool mAnchorYielding = false;

        // Catch steps (roadmap step 3; offline hybrid/pgc-footfall b56f2ea4c3,
        // ccc6df9e39, d2e352e4be): the balance helper classifies the body from
        // its capture point and, when it calls for a step, holds Footfall's
        // clock and steps the foot whose plan catches best, with a planned
        // landing (a swing in flight is re-aimed once). The capture point uses
        // the body's velocity relative to the commanded one, so it answers
        // disturbances, not ordinary walking and running (offline walked at
        // 60 u/s; the game runs at 300+). Offline, level-2 walking pushes:
        // 0/24 falls (1/24 without), helper force -6%, recovery 0.64 ->
        // 0.54 s. OPENMW_RAGDOLL_CATCH_STEPS=1 (off by default until the game
        // table agrees); OPENMW_RAGDOLL_HELPER_TRACE logs each command.
        RagdollCore::BalanceStage mCatchStage = RagdollCore::BalanceStage::Ankle;
        float mCatchStageTime = 0.0f;
        float mCatchRecoveryTime = 0.0f;
        float mCatchHeld = 0.0f;
        bool mCatchRecovering = false;
        unsigned mCatchStepCount = 0;

        // PGC package (alpha 0.5; ragdollcore/recoverycontrol from the offline
        // hybrid/pgc-footfall line, design-pgc-balance-helper-2026-09-28.md):
        // OPENMW_RAGDOLL_PGC="A,B,D,H" - A root budget (the soft root's strength
        // capped at 0.15 standing, 0.3 moving, weight support and vertical
        // spring included), B catch steps standing (CatchStepController, stat
        // scaled), D swing-foot spring (foot force + opposite on the pelvis).
        // C is OPENMW_RAGDOLL_SOFT_ROOT_FOOTFALL_UNROUTE. H (with B) is the
        // hover decision (user bookmark 5: "this falling floating state ...
        // if not found, it should fall immediately"): a foot left hanging is
        // swung to a catch at once, a push no step can catch releases the
        // body to a fall, no hover lasts over 0.5 s, and the movement keys
        // steer the step. All off by default.
                static const std::array<bool, 4>& pgcKnobs();
        RagdollCore::CatchStepController mPgcCatch;
        RagdollCore::MovingCatchController mPgcMovingCatch;
        unsigned mPgcMovingTrails = 0;
        float mPgcHorizontalBudget = 1.0f;
        float mPgcSinceRecovery = 100.0f; // seconds since a get-up owned the root
        // K2_GETUP_REACT: one per-fall reaction state shared with the get-up shove.
        enum class GetUpReactState : std::uint8_t
        {
            None,
            Armed,
            Rolled,
            StruckBack,
            Shoved,
            Declined,
        };
        GetUpReactState mGetUpReactState = GetUpReactState::None;
        std::uint64_t mGetUpReactFallId = 0;
        std::uint64_t mGetUpReactRng = 0;
        bool mGetUpStrikePending = false;
        float mGetUpStrikeTimer = 0.0f;
        float mGetUpLastBlowAge = 10.0f;
        JPH::Vec3 mGetUpLastBlowDir = JPH::Vec3::sZero();
        bool mCancelRecoveryAnimation = false;
        // Player shove guard: no NPC shove while the player is down, getting
        // up, or less than 1 s back on their feet.
        float mSinceDownFinished = 100.0f;
        float mSpellKnockdownImmunity = 0.0f;
        bool mEvadeWasWinding = false;
        RagdollCore::WheelStage mEvadeLastWheelStage = RagdollCore::WheelStage::Guard;
        std::uint64_t mEvadeSwingSeq = 0;
        bool playerShoveProtected() const;
        // Unified NPC quick-run flurry cap (at most 3 blows counting both
        // tactics chains and wheel combos, then a >= 0.85 s gap).
        int mNpcFlurryBlows = 0;
        float mNpcSinceFlurryCut = 10.0f;
        float mNpcFlurryCooldown = 0.0f;
        void stepNpcFlurryTimers(float dt, bool inCut)
        {
            if (inCut)
                mNpcSinceFlurryCut = 0.0f;
            else
            {
                mNpcSinceFlurryCut = std::min(10.0f, mNpcSinceFlurryCut + dt);
                mNpcFlurryCooldown = std::max(0.0f, mNpcFlurryCooldown - dt);
                if (mNpcSinceFlurryCut >= 0.85f && mNpcFlurryCooldown <= 0.0f)
                    mNpcFlurryBlows = 0;
            }
        }
        void noteNpcFlurryCutStarted()
        {
            if (mNpcSinceFlurryCut >= 0.85f)
                mNpcFlurryBlows = 0;
            ++mNpcFlurryBlows;
            mNpcSinceFlurryCut = 0.0f;
            if (mNpcFlurryBlows >= 3)
                mNpcFlurryCooldown = 0.85f;
        }
        bool mWasFallingForRefall = false;
        bool mHadRecovery = false;
        std::vector<std::uint64_t> mRefallSteps; // the fixed steps of the last re-falls (K2_NPC_REFALL)
        // OPENMW_RAGDOLL_K2_FIRM_RISE: awning-trap prevention & bounded rescue.
        RagdollCore::FirmRiseState mFirmRise;
        bool mFirmRiseNewBlow = false;
        bool mFirmRiseFirmUpdated = false;
        const MWWorld::CellStore* mFirmRiseCell = nullptr;
        std::optional<JPH::RVec3> mFirmRiseRescueTarget;
        unsigned mFirmRiseRescueCount = 0;
        bool mStandingOnMovingSurface = false;
        const MWWorld::LiveCellRefBase* mFirmStandingOnRef = nullptr;
        osg::Vec3f mFirmStandingOnPos{ 0.0f, 0.0f, 0.0f };
        std::optional<std::uint64_t> mInvertedSlopeLogStep;
        static bool k2FirmRise();
        const char* invertedSlopeSourceTag();
        unsigned mPgcReleases = 0;
        // An "uncatchable" verdict releases the body only after this many
        // steps of the catch were tried (PGC 3bd04bdd0d: every fall from a
        // push 0.3-0.8 s after stopping a walk was the planner's pessimistic
        // release, offline 35/120 falls at once, 2/120 after 2 steps; the
        // user, bookmark 1: it "will only fall if it fails the backstep").
        // OPENMW_RAGDOLL_PGC_RELEASE_AFTER = steps (0 = at once, the old rule).
        // Default 2: STOPPUSH-01 x2 (12 pushes each) falls 12/24 -> 3/24.
                static int pgcReleaseAfterSteps();
                RagdollCore::CatchCapability pgcCapability() const;
        // OPENMW_RAGDOLL_PGC_TRACE=1 (10-09, PGC robustness): which PGC branch
        // ran (landing, moving, catch, hitcatch, brace) with the capture point
        // against the feet - at most every 0.1 s, and on every swing it
        // commands or release it decides.
                static bool pgcTraceEnabled();
        float mPgcTraceTime = 1000.0f;
                void pgcTrace(const char* branch, float dt, const RagdollCore::BalanceState& state,
            const std::array<RagdollCore::BalanceVec2, 2>& feet, const std::array<bool, 2>& supported, int stage,
            int steps, bool swingNow, bool release);
                float pgcRequestSpeed() const;
                static bool catchStepsEnabled();

        // Who takes each step (STEPPING audit 11-01, item 13): the balance
        // catches run in a declared order and the first that takes the step
        // owns it; each change of owner is logged with
        // OPENMW_RAGDOLL_STEP_TRACE (1 = the player, npc = NPCs).
        // OPENMW_RAGDOLL_STEP_ORDER = the five catches, highest first
        // (default "stuck,landing,moving,standing,stage", the old code order;
        // a stagger's give-up and plan always come first). A malformed order
        // keeps the default and logs once.
        // The dodge (STEPPING audit 11-01, item 17; the movement audit's item
        // 5, "missing entirely: a player dodge"): the dodge key (Left Alt) or
        // the AI asks for one; with the movement keys held it goes their way,
        // without them a step back. Standing or walking it is a committed step
        // - the leading foot steps `base + per Agility x Agility/100` units
        // (x the fatigue term) along it in a rushed swing, the other follows,
        // and for `burst` s the legs carry the body that way (the stance force
        // through the planted feet; the capsule follows). Running faster than
        // `roll speed` along the facing it is a dodge roll on the drop roll
        // (no drop needed). Each costs Morrowind's jump fatigue
        // (fFatigueJumpBase + encumbrance x fFatigueJumpMult); a body too tired
        // for it does not dodge. No invulnerability: a blade that meets the
        // body still hits.
        // OPENMW_RAGDOLL_DODGE = "on, base u, per Agility u, swing s, burst s,
        // roll speed u/s" (on 0 = off).
                static const std::array<float, 6>& dodgeSettings();
        bool mDodgeWanted = false;
        bool mDodgeForceRoll = false;
        float mDodgeBuffer = 0.0f;
        std::optional<JPH::Vec3> mDodgeWantedDirection;
        JPH::Vec3 mDodgeDirection = JPH::Vec3::sZero();
        float mDodgeTime = 0.0f, mDodgeLength = 0.0f;
        std::optional<std::size_t> mDodgeFollow; // the foot that follows once the lead lands
        unsigned mDodges = 0, mDodgeRolls = 0;
        // A dodge is asked for (the player's key, or the AI): `direction`
        // horizontal (world), or none = the movement keys (else back).
        // When `forceRoll` is true (Crouch held + E/Jump pressed), immediately
        // starts a controlled ground shoulder roll along the move/facing direction!
                void requestDodge(std::optional<JPH::Vec3> direction, bool forceRoll = false);
                float dodgeFatigueCost() const;
        // A flat-ground dodge / crouch roll along `travel` (entered at its
        // absorb phase, no jump/fall needed): false when the roll may not run
        // or the lane ahead is not clear and level.
                bool beginDodgeRoll(JPH::Vec3Arg travel, float speed, bool fromCrouch = false);
        // Fighting footwork (ragdollcore footwork.hpp): the step that goes with a cut or a parry.
        // Its velocity is added to what the legs are asked for; the hips turn with it.
        // OPENMW_RAGDOLL_FOOTWORK = "player, enemies" step size (0 = none, 1 = as designed).
                static const std::array<float, 2>& footworkSettings();
                RagdollCore::FootworkInput footworkInput();
                void beginFootwork(const RagdollCore::FootworkStep& step, const char* why, bool wonParry = false);
                void beginAttackStep();
                // `won`: a timed parry; a held block steps the player only the way of the keys.
                void beginParryStep(bool won);
                void stepFootwork(float dt);
                bool stepFootworkStep(const RagdollCore::FootfallInput& input);
                JPH::Vec3 footworkVelocityNow() const;
                JPH::Vec3 effectiveFootworkVelocity(JPH::Vec3Arg baseVelocity) const;
                std::optional<JPH::RVec3> footworkFoe() const;
        RagdollCore::FootworkStep mFootwork;
        float mFootworkElapsed = 0.0f, mFootworkCooldown = 0.0f;
        float mFootworkTurn = 0.0f, mFootworkTurnLeft = 0.0f; // rad, and s it is held
        float mFootworkTurnShown = 0.0f;
        bool mFootworkWonParry = false;
        bool mFootworkStepPending = false;
        std::optional<std::size_t> mFootworkFollow;
        JPH::Vec3 mFootworkStepDir = JPH::Vec3::sZero();
        float mFootworkStepLength = 0.0f;
        JPH::RVec3 mFootworkFrom = JPH::RVec3::sZero();
        std::uint64_t mFootworkDice = 0x9e3779b97f4a7c15ull;
        JPH::RVec3 mDodgeFrom = JPH::RVec3::sZero(); // the body where its dodge began (the pivot's)
        // One physics step of the dodge inside the catch steps: true while it
        // owns the feet.
                bool stepDodge(const RagdollCore::FootfallInput& input);
                static const RagdollCore::StepArbiter::Order& stepOrder();
        RagdollCore::StepArbiter mStepArbiter;
        const char* mStepWhy = "no step";
        // A balance behaviour's command to Footfall, noting what it asked for.
                void commandFootfall(const RagdollCore::FootfallCommand& command);
                void noteStepOwner(std::optional<RagdollCore::StepSource> source);
                const char* debugStepOwner() const;
        // KINETIC-2 phase 2 (PLAN.md): the legs' decisions through ragdollcore
        // stride - the balance catches, the step planner's aim, the legs lead,
        // the legs' health, the swing spring and the braced legs - on the
        // entry's own members copied in and out.
        // The catches' switches.
                static const RagdollCore::StrideCatchSettings& strideCatchSettings();
                RagdollCore::StrideCatchInput strideCatchInput(const RagdollCore::FootfallInput& input) const;
                RagdollCore::StrideCatchState strideCatchState() const;
                void storeStrideCatchState(const RagdollCore::StrideCatchState& s);
        // The balance catches ran (RagdollCore::stepLegs): their state, their
        // traces and a fall they decided. Their command follows through
        // commandFootfall.
                void catchStepsDecided(const RagdollCore::FootfallInput& input, const RagdollCore::StrideCatchResult& result,
            const RagdollCore::StrideCatchState& state);

        // ==== footfall ====
// PassiveRagdollEntry, part 4 of 12: the steps ahead of the catches, Footfall's inputs, legs lead and the swing spring.
        // The steps other areas take ahead of the balance catches, in their
        // order (STEP_ORDER, item 13): a stagger's give-up, a stagger plan, a
        // dodge, a kick (KICK-02). Unset: none of them took this step.
                std::optional<RagdollCore::StepSource> stepAheadOfCatches(const RagdollCore::FootfallInput& input);

        // This actor's legs are traced: OPENMW_RAGDOLL_FOOTFALL_TRACE = 1 the
        // player, "npc" the NPCs (RAMP-01), "all" both (MOVE-01 S1).
                bool footfallTraced() const;

        // The library's inputs.
        // The velocity the legs step for: the capsule's (running a landing
        // out at the body's speed made no difference to JUMP-01; removed 10-12).
        // Balance V3 stage 6: the request (STAGE4.md: from stage 4 the
        // capsule's velocity is the body's own, so a gait stepping for it
        // started only once the body had already moved - slow starts).
                JPH::Vec3 gaitCommandVelocity() const;
        // PGC-03 A2: the situation, read once per physics step for every
        // powered body (the ground fan under and ahead of the feet, the
        // support and capture point, edges, airborne, the capsule's slip).
        // Every balance behaviour reads mSituation. OPENMW_RAGDOLL_SITUATION_TRACE=1
        // logs it for the player twice a second.
        RagdollCore::SituationReader mSituationReader;
        RagdollCore::Situation mSituation;
        bool mSituationKnown = false;
        JPH::RVec3 mSituationCom = JPH::RVec3::sZero();
        JPH::Vec3 mSituationVelocity = JPH::Vec3::sZero();
        unsigned mSituationTraceStep = 0;
                void updateSituation(float dt, bool capsuleFresh = true);

                void footfallLibraryInput(RagdollCore::FootfallInput& input, const RagdollCore::RagdollPose& clipPose, float dt);

        // Shadow mode 2: the library's leg springs, applied over the adapter's
        // (which ran first on its own copy of the pose).
                void applyFootfallLibrarySprings();

        // MOVE-01 S3 (docs/ragdoll/designs/MOVE-01-movement-and-combat-controller.md):
        // on a step no balance behaviour owns, the step planner aims each
        // swing's landing from the whole body's momentum about the physical
        // stance foot (ALIP), through Footfall's command; Footfall still times
        // the steps. Offline (StrideSim) it walks and strafes without falls or
        // crossings; whether it walks better is the game's to show.
        // OPENMW_RAGDOLL_STRIDE_PLANNER = "on, reach u, minimum width u"
        // (on 0 = off).
                static const std::array<float, 3>& stridePlannerSettings();
        // The step planner's aim (off in play: STRIDE_PLANNER 0).
                RagdollCore::StrideAimInput strideAimInput(const RagdollCore::FootfallInput& input) const;

        // The legs lead.
                static const RagdollCore::StrideLeadSettings& strideLeadSettings();
        // Guard-movement fix, cause 3: OPENMW_RAGDOLL_LEGS_LEAD_COMBAT (ragdollcore
        // stride.hpp LegsLeadCombatSettings; unset = as before). 11-25 review:
        // guards' legs lead was on for 0.13 s at a time (132 spells, 70 under
        // the 0.1 s debounce), so in fights the capsule led and the body glided.
                static const RagdollCore::LegsLeadCombatSettings& legsLeadCombatSettings();
        // A fighting NPC (not the player, its AI in combat).
                bool fightingNpcNow() const;
                bool legsLeadCombatApplies() const;
        // LEGS_LEAD_COMBAT: the slope under the gentler standing foot (the
        // situation's own slope is the steeper one); the body's if none stands.
                float gentlerFootSlope() const;
        // Why the legs-lead gate was shut on the last step (nullptr = open);
        // PLAY_METRICS sums it over the time asked to move (logging only).
        mutable const char* mLeadShutReason = nullptr;
        // legStepSettings() with LEGS_LEAD_COMBAT's speed cap.
                static const RagdollCore::LegStepSettings& combatLegStepSettings();
                RagdollCore::StrideLeadInput strideLeadInput(
            const RagdollCore::FootfallInput& input, RagdollCore::RagdollTelemetry& telemetry) const;
        // The push on the upper body by mass (it translates, not tips), the
        // reaction on the planted feet.
                void applyStrideLeadForce(const RagdollCore::StanceForceOutput& force,
            const RagdollCore::RagdollTelemetry& telemetry,
            const std::array<std::optional<RagdollCore::BalanceVec2>, 2>& planted);
        // The legs' lead ran (RagdollCore::stepLegs): its state and its push.
                void legsLeadDecided(const RagdollCore::StrideLeadResult& r, const RagdollCore::StrideLeadInput& in,
            const RagdollCore::StrideLeadState& state, const RagdollCore::RagdollTelemetry& telemetry);
        float mLegs6Clock = 0.0f;
        bool mLegs6Carry = false; // stage 6: the legs carry the body this step (the root's assist ramps out)
        JPH::Vec3 mLastStrideLeadAccel = JPH::Vec3::sZero();

        // The legs' health.
                static const std::array<float, 2>& legsHealthSettings();
                RagdollCore::StrideHealthInput legsHealthInput(float dt) const;
                void legsHealthDecided(bool failing, const RagdollCore::StrideHealthState& state);

        // K2_UNEVEN (registry): slope, stairs or rough ground under the body,
        // held for a moment after (a staircase reads level between risers).
                static const std::array<float, 6>& unevenSettings();
        std::uint64_t mUnevenUntilStep = 0;
        float mGroundReach = 70.0f; // the ground ray's length this step (K2_GROUND_FOLLOW)
        float mPelvisSag = 0.0f; // the physical pelvis under the clip's, u (footfallLibraryInput)
                void updateUneven();
        std::uint64_t mLeadUnevenUntilStep = 0;
                bool groundUneven() const;
        // The legs-lead gate's uneven reading (LEGS_LEAD_COMBAT's lines for a
        // fighting NPC; the same as groundUneven() for everyone else).
                bool leadGroundUneven() const;
        // K2_CALM (registry, ragdollcore calmhold): a calm NPC's body held to
        // the animation, let go when bothered.
        RagdollCore::CalmHoldState mCalmState;
        RagdollCore::CalmHold mCalm;
        float mPelvisOff = 0.0f; // the physical pelvis off the clip's, horizontal u (footfallLibraryInput)
        float mPelvisOffX = 0.0f, mPelvisOffY = 0.0f;
        const char* mCalmWhy = "";
        // What bothers this body now (nullptr = nothing).
                const char* calmBother(bool recoveryOwns) const;
        // Seconds since the calm hold last let this body go (K2_REBUILD_QUIET).
        float mSinceCalmLetGo = 1000.0f;
        // Player post-disturbance cooldown: after combat/hit/fall/jump/draw,
        // stay fully physical for 1.5 s before easing back into calm walking;
        // simple run <-> walk transitions while unbothered blend promptly.
        float mPlayerDisturbedTimer = 0.0f;
        // Per-arm animation draw share (0..1) for unbothered free locomotion
        // arms and vanilla hand-to-hand stance/punches.
        std::array<float, 2> mFreeArmDraw{ 0.0f, 0.0f };
        // True-1P brawler hand-to-hand state: stance blend (for pitch/framing),
        // Active bare-hand counter-punch window (set by timed RMB deflect or Alt dodge-slip).
        float mH2hCounterWindow = 0.0f;
                bool isHandToHandDrawn() const;
                // True when hands are free to form a bare-hand forearm shell:
                // unarmed Weapon stance OR Spell stance (MAGIC-DESIGN.md Rule 9).
                bool canBareHandGuard() const;
                void updateCalm(bool recoveryOwns, float dt);
        // The legs' step runs in ragdollcore (legstep.hpp: who takes the step,
        // Footfall, what the legs push with - one order for the walking legs,
        // the braced legs and the offline StrideSim). This is the entry's side
        // of it: what each stage measures on this body and what it applies.
                static const RagdollCore::LegStepSettings& legStepSettings();
                bool applyFootfall(RagdollCore::RagdollPose& drivePose, const RagdollCore::RagdollPose& clipPose, float dt);

        // Legs that cannot settle (user 11-01: "go back to default if cant
        // move"; bookmarks 5-11, the right foot re-stepped every 0.6 s for
        // minutes while standing because the leg could not reach its target).
        // Standing still (requested and actual speed under 10 u/s, no hit or
        // scoped episode) for `grace` s, `steps` more steps mean the legs
        // fail: mLegsFailing asks the population for a rebuild where it
        // stands (a second failure within 20 s: 3 s on the default animation
        // first). A healthy stand settles in 0-2 steps inside the grace.
        // OPENMW_RAGDOLL_LEGS_HEALTH = "grace, steps" (0 = off).
        bool mLegsFailing = false;
        float mLegsStillTime = 0.0f;
        unsigned mLegsStillSteps = 0;
        // The legs set the speed (STEPPING audit 11-01, item 16; a
        // body-led model): walking on the ground, calm and held, the capsule follows the
        // body (as BODY_LEADS does in the air), the root's horizontal pull drops
        // to `root share`, and the body is pushed toward the movement request
        // by a friction-capped force through the planted feet (the stance
        // force's pair: the feet are pushed back as the body goes forward), at
        // most `friction share` x its weight, `damping` 1/s toward the request.
        // A body whose legs cannot keep up moves slower instead of being dragged.
        // OPENMW_RAGDOLL_LEGS_LEAD = "on, root share, friction share, damping"
        // (on 0 = off: the capsule leads, the root pulls).
                static const std::array<float, 4>& legsLeadSettings();
        bool mLegsLeading = false;
        bool mLegsPushing = false;
        unsigned mLegsLeadSteps = 0;
        void syncLowerLegSelfCollision(bool disable);
        bool mLowerLegSelfCollisionDisabled = false;
        const RagdollCore::PassiveRagdoll* mLowerLegCollisionRagdoll = nullptr;
        // MOVE-01 W4 (offline on the matched StrideSim, then the game): the
        // stance force split by each planted foot's measured load and capped
        // inside its grip (`margin` x friction x load), the capsule leading
        // while the body is off the asked velocity by more than `cruise` of it
        // (starts, stops, reversals stay immediate; the legs take over within
        // it and give back past twice it), and only up to `speed` u/s (the runs
        // fell). OPENMW_RAGDOLL_LEGS_LEAD_GRIP = "margin, cruise, speed"
        // (0 = LEGS_LEAD as before). In play since 11-03 with LEGS_LEAD
        // "1,0,0.45,10" (0.6, 0.25, 150): the fists course x2, the root's
        // sideways pull walking 0.40-0.42 -> 0.14-0.16 body weights, slip
        // 9.2-9.6 against 8.6-10.4 u/s, landing 1.6 u; the claymore run course
        // walking 0.35 -> 0.15-0.21, running slip 6-9 against 5-6; the ship
        // ramp, the armed running circle, the nine turn / stop / stairs
        // cases and the NPC duels (A02 x2, L01, X01) as before.
                static const std::array<float, 3>& legsLeadGripSettings();
        bool mLegsCruising = false;
        float mRootWalkSupport = 1.0f; // ROOT_WALK_SUPPORT, eased
        // PGC knob D: a spring pulls each swinging foot along its swing (the
        // opposite force on the pelvis, so the pair is internal). The feet as
        // the spring reads them; false = no spring this step (`force`: the
        // braced legs always have it).
                bool swingSpringInput(bool force, RagdollCore::StrideSpringInput& in);
                void applySwingSpringForces(const std::array<std::optional<RagdollCore::SwingSpringOutput>, 2>& out);
                bool applyBalanceLegCorrection(RagdollCore::RagdollPose& drivePose,
            const RagdollCore::RagdollPose& animationPose,
            const RagdollCore::ActiveControllerProfile& profile);

                void beginContactStep(std::uint64_t physicsStep, float duration);


        // ==== reactions ====
// PassiveRagdollEntry, part 5 of 12: event transfer, reactions, the stumble catch and the stagger plan.
        // PhysicsSystem::Update has joined every callback job before this is
        // called. This is the single game-thread transfer of event ownership.
                bool hasPhysicalFollowThrough() const;

                MWMechanics::RagdollAttackPhase contactAttackPhase() const;

                bool permitsNativeAttackContact(const RagdollCore::WeaponContactEvent& contact) const;

        // AI-02 item 1, measuring NPC accuracy (OPENMW_RAGDOLL_AI_AIM_TRACE=1,
        // logging only): an NPC cut on the wheel from its start to the
        // recovery (at most 0.8 s): the flat gap and azimuth to the foe's chest
        // at the start, the line, and the closest the blade (hand -> tip) came
        // to that chest. tools/body/analysis/npcaim.py pairs the BEGIN/END
        // lines with the contacts logged between them.
        bool mAiCutTracing = false, mAiCutArmed = true, mAiCutWinding = false;
        float mAiCutTime = 0.0f, mAiCutCutTime = 0.0f, mAiCutClosest = 0.0f;
        unsigned mAiCutCount = 0;
                float bladeDistance(JPH::RVec3Arg point) const;
                void traceAiCut(float dt);

        // GUARD-COVER: how far a contact point lies from what this body
        // guards with - its weapon (hand to tip), its shield, or with no
        // weapon its hands. Infinite when none is known.
                float guardCoverDistance(JPH::RVec3Arg point) const;

        // RXN-02 M2: what this body was doing when a blow landed.
                RagdollCore::BlowVictimState blowVictimState() const;

        // RXN-02 V2 (docs/ragdoll/designs/RXN-02-reaction-controller.md):
        // the reaction controller answers every blow - the struck chain's
        // give, the snap, the region reflexes, the interrupt, the bearings.
        // (M8 10-07: the only path; the user kept it after build 67.)
        // The controller's sizes, tunable without a build:
        // OPENMW_RAGDOLL_REACTION_V2_TUNE = "head away, trunk fold, trunk
        // turn, arm fling, knee bend (rad at a heavy blow), head snap, trunk
        // snap (rad/s), give floor heavy, reflex onset (s)" (empty fields keep
        // the defaults).
                static RagdollCore::ReactionSettings reactionSettingsV2();
        // Round 4, blocked hits: OPENMW_RAGDOLL_RXN2_GUARD_TIER = "beaten, held"
        // (unset or 0,0 = as today). Beaten 1: a beaten guard's tier is its
        // measured tier raised by one (2: the measured tier), not a forced
        // stagger; held 1: a held block plans at most one step (ragdollcore
        // beatenGuardTier, StaggerStart::mHeldBlock).
                static const RagdollCore::GuardTierSettings& guardTierSettings();
        // Round 4, blocked hits: OPENMW_RAGDOLL_RXN2_GUARD_FLING = cut, the share
        // of the struck arm's reflex fling a blocked blow loses (0 = as a body
        // hit's, 1 = none; ragdollcore guardFlingScale).
                static float guardFlingCut();
        // Round 4: OPENMW_RAGDOLL_RXN2_NO_STUMBLE_WALK = 1: while a stagger plan
        // runs, the blow's stumble walk (mSoftRootStumbleTime) is not handed to
        // the character controller and is cleared, so the capsule does not walk
        // with the push while the plan steps the feet (0 = as before).
                static bool noStumbleWalk();
        // Round 4 B1, arms by tier (bench 25 Nov: a light head blow, a flinch
        // with no plan, lifted the free arm 68 deg by the hands-to-face cover;
        // every plan, a one-step flinch's too, put both free arms out 63 deg).
        // On: the face is covered from a Stagger up, and the plan's arms-out
        // goes to the arm away from the fall on one step, both (unequal) on
        // more (ragdollcore staggerArmShares). OPENMW_RAGDOLL_RXN2_ARMS_TIER
        // (0 = as before).
        // Guard-movement fix, cause 2: OPENMW_RAGDOLL_RXN2_HOLD_CAPSULE =
        // "on, gap s, flinch dv, arms by dv" (staggerplan.hpp
        // StaggerHoldSettings; unset = as before). 11-25 review: 64 guard
        // plans in ~200 s, the capsule running on while the feet stepped.
                static const RagdollCore::StaggerHoldSettings& staggerHoldSettings();
        // The hold applies to fighting NPCs only (the player's own body and
        // calm NPCs keep today's plans).
                bool staggerHoldApplies() const;
        float mStaggerSincePlanStart = 1000.0f; // seconds since a stagger reaction last started
                static bool armsByTier();
                static float reactionVisibility();
                static const std::array<float, 5>& legGiveOutSettings();
        RagdollCore::ReactionController mReactionV2{ reactionSettingsV2() };
        std::uint64_t mReactionV2Tuning = 0; // tuning generation the settings were built at
        RagdollCore::ReactionStepOutput mReactionV2Step;
        // RXN2_PELVIS_HOLD (activebody.hpp): seconds since the last blow (-1 = none)
        // and the lowest root strength since, for its log line.
        float mPelvisHoldAge = -1.0f;
        float mPelvisHoldLowest = 1.0f;
        float mPelvisHoldLowestAt = 0.0f;
        // RAGDOLL_KNEEL (trace only, OPENMW_RAGDOLL_KNEEL_TRACE): how far the
        // body sinks in the 2.5 s after a blow (the 27 Nov play's "kneeling").
        // Height = the COM above the lower foot; one line per blow with the
        // start, the lowest and a 0.1 s series of height and root strength.
        float mKneelAge = -1.0f;
        float mKneelSample = 0.0f;
        float mKneelStart = 0.0f;
        float mKneelLowest = 0.0f;
        float mKneelLowestAt = 0.0f;
        float mKneelRootAtLowest = 1.0f;
        float mKneelDv = 0.0f;
        int mKneelStepsAtBlow = 0;
        const char* mKneelTier = "-";
        std::uint64_t mKneelBlow = 0;
        std::string mKneelHeights;
        std::string mKneelRoots;
                static bool kneelTraceOn();
        // The COM above the lower foot (0 when the feet are not known).
                float kneelHeight() const;
                void beginKneelTrace(std::uint64_t blow, RagdollCore::ReactionTier tier, float dv);
                void stepKneelTrace(float dt);
                static float pelvisHoldGain();
        // M1: the body's channel leases (the reaction's compliance first).
        RagdollCore::BodyLeaseTable mLeases;
        std::array<RagdollCore::LeaseId, RagdollCore::sBodyChannelCount> mReactionLeases{};
        std::array<RagdollCore::LeaseId, RagdollCore::sBodyChannelCount> mReflexLeases{};

                RagdollCore::ReactionVictim reactionVictimV2() const;

        // The body's facing (from the actor's yaw) and up, world space.
                JPH::Vec3 reactionForward() const;

        // A counted blow: `impulse` is what the strike gave the struck part
        // (world), `com` and `mass` the whole body's.
        // Stagger reflex posture (lean, head drop, arm counter-spread) owned
        // alongside Balance V3 reactions; replaces overlapping StaggerPlan steps.
                static const RagdollCore::StaggerSettings& staggerSettings();
        // How fast the body travels under its own request: the lesser of what
        // the actor asks and what the body does.
                float ownTravelSpeed() const;
        RagdollCore::StaggerPosture mStaggerPosture;
        unsigned mStaggerPlans = 0, mStaggerPlanSteps = 0;
        // Item 4 (11-24 night), the stumble catch (ragdollcore
        // stumblecatch.hpp): a body too far off balance for its steps goes
        // down to a knee or a hand, holds, and pushes back up, instead of
        // the root hauling it upright or the fall. Off by default.
        // OPENMW_RAGDOLL_STUMBLE_CATCH = "on, catch lean, fall lean, catch
        // up-dot"; _TIME = "down, hold, push up, root yield" (base seconds,
        // the root's share left while down); _POSE = "knee drop, hand drop,
        // hips, trunk lean"; _BLOW = "break dv, hold per blow" (a blow from
        // the break dv fells a catch, a lighter one keeps it down longer).
                static const RagdollCore::StumbleCatchSettings& stumbleCatchSettings();
        // Balance V3 stage 3 (RECOVERY-DESIGN S3-6): the catch is on for a
        // powered NPC as the controller's cannot-capture route only
        // (balancev3.inl balanceV3StumbleCatch); with the switch off no other
        // cause (lean, tilt, capture, a near-threshold knockdown) starts one.
                bool stumbleCatchV3Only() const;
                const RagdollCore::StumbleCatchSettings& stumbleCatchSettingsHere() const;
        // Criterion 3 (user 11-24 quality bar): this share of a blow on a
        // standing, powered body goes to the pelvis instead of the part hit,
        // so the whole body is carried into its catch steps instead of
        // folding at the waist. The momentum the reaction reads is the same.
        // OPENMW_RAGDOLL_BLOW_PELVIS_SHARE (0 = off; suggested 0.3).
                float blowPelvisShare(std::size_t struck) const;
        RagdollCore::StumbleCatch mStumbleCatch;
        RagdollCore::StumbleCatchOutput mStumbleOut;
        unsigned mStumbleCatches = 0;
        // The catch's leases (Balance): trunk, head, left arm, right arm,
        // left leg, right leg; sNoLease where it does not take the channel.
        std::array<RagdollCore::LeaseId, 6> mStumbleLeases{};
        // The fixed step the catch last ran on: a catch nobody steps any more
        // (the legs left Footfall) is over at once, and its leases lapse
        // (0.3 s, renewed each step).
        std::uint64_t mStumbleSteppedAt = 0;
        // No new catch for a second after one ends (a body still leaning
        // after its push up would go straight down again).
        float mStumbleCooldown = 0.0f;
        float mStumbleTraceTime = 0.0f;
        // A knockdown handed to the catch (knockdownCatch): its direction,
        // and how long it has waited for the catch's next step (0.2 s at
        // most, then the knockdown's fall after all).
        std::optional<JPH::Vec3> mKnockdownCatch;
        float mKnockdownCatchAge = 0.0f;
        // The pelvis's height when the catch began (R3: the catch's drop
        // grows past its depth only while the measured pelvis keeps up).
        std::optional<float> mStumblePelvisStart;
        // Where the supporting hand goes: the choice's hand point on the
        // probed ground (R3: aimed at, not a fixed lift - trial 5's hand
        // stayed at pelvis height the whole way down).
        std::optional<JPH::RVec3> mStumbleHandTarget;
                std::optional<float> stumblePelvisZ() const;
                bool stumbleCatching() const;
                float stumbleCatchDrop() const;
                JPH::Vec3 stumbleCatchHips() const;
        // The feet as the stagger plan and the catch read them.
                bool staggerFeet(const RagdollCore::FootfallInput& input, std::array<RagdollCore::StaggerFoot, 2>& feet) const;
                RagdollCore::StumbleCatchInput stumbleCatchInput(
            const std::array<RagdollCore::StaggerFoot, 2>& feet, bool gaveUp) const;
        // How far the pelvis must go down for the support to reach the
        // probed ground at its point (< 0: not known).
                float stumbleGroundDrop(const RagdollCore::FootfallInput& input, const RagdollCore::StumbleCatchChoice& c) const;
        // The knee or the hand on the ground: the physics' measured ground
        // contacts of the kneeling leg's thigh and shank, or the supporting
        // arm's hand and forearm (lead's review: not a height guess).
                bool stumbleSupportTouching(const RagdollCore::FootfallInput& input) const;
        // Something else has the body: jumping, mantling, rolling, in the
        // air or dead - no catch starts, a running one is over.
                bool stumbleCatchBlocked() const;
                void beginStumbleCatch(const RagdollCore::FootfallInput& input, const RagdollCore::StumbleCatchChoice& c,
            const RagdollCore::StumbleCatchInput& in);
                void releaseStumbleLeases();
        // Over: "up", "dip", "fell" (the catch failed: the fall goes on, with
        // its protection), "lost" (released, not powered), "fall_decided"
        // (a fall was decided elsewhere: decideFall ends the catch).
                void endStumbleCatch(const char* outcome);
        // A vanilla knockdown near its threshold (mKnockdownShare): true when
        // the catch takes it instead of the fall. The catch starts on its
        // next step, as a lost balance (gave_up: all the way down).
                bool knockdownCatch(float damage, float threshold, JPH::Vec3Arg along);
        // The handed knockdown could not become a catch: it falls.
                void knockdownCatchFalls();
        // A blow during the catch: true when the catch took it (no stagger
        // plan starts).
                bool stumbleCatchBlow(JPH::Vec3Arg comVelocityChange);
        // One step of the catch: true while it owns the feet (held planted
        // under a body that leads, no gait or catch step).
                bool stepStumbleCatch(const RagdollCore::FootfallInput& input);
        // The catch's pose (owner Balance, through its leases): the trunk
        // leans into the fall, the head stays up, the supporting arm reaches
        // out along the fall (its elbow giving under load), the free arm goes
        // out opposite, the kneeling leg folds.
                void applyStumbleCatchPose(RagdollCore::RagdollPose& pose);
        float mStaggerSincePlan = 1000.0f; // seconds since a stagger reaction last ran
        float mS5TraceTime = 0.0f;
        // S4: the last decided fall was a balance give-up; for 1.5 s after
        // it no reaction starts, no step is taken and the feet are not held.
        bool mStaggerGaveUp = false;
                bool staggerGaveUp() const;
        // S5, the slump: a body that gave up its balance loses the strength
        // to haul itself back over its feet. Without it the bracing legs
        // pulled the planted feet back under the hips and levered a body
        // falling backward (centre of mass 60 u behind the feet) upright
        // again within 0.6 s, the root already released (FALL-01, 10-29).
        // Leg and trunk torque drop to the switch's slump share for the
        // give-up window, then fade back.
        std::array<RagdollCore::LeaseId, 3> mSlumpLeases{};
                void slumpAfterGiveUp();
        // Starts a Balance V3 reaction + stagger reflex posture overlay.
                void beginStaggerReaction(RagdollCore::ReactionTier tier, JPH::Vec3Arg comVelocityChange, const char* cause,
            float travelSpeed = 0.0f, bool heldBlock = false);
        // The game's actor position (the capsule) and its smoothed horizontal
        // speed, for the stagger trace lines: whether the capsule walks during a reaction.
                std::string staggerCapsuleTrace() const;
        float mQueuedInputSpeed = 0.0f; // the actor's own movement input this frame, u/s
        JPH::Vec3 mQueuedInputVelocity = JPH::Vec3::sZero(); // and its direction (horizontal, u/s)

        // Round 4: the shape of each reaction in the play log, the bench's
        // measures (ragdollcore reactionshape.hpp): one RAGDOLL_RXN2_SHAPE
        // line per blow on a powered body, 0.7 s after it (cut short by a
        // newer blow). OPENMW_RAGDOLL_RXN2_SHAPE (on; 0 = no line).
        RagdollCore::ReactionShapeTrace mShapeTrace;
        std::uint64_t mShapeBlow = 0;
        std::string mShapeRegion;
        std::string mShapeTier;
        float mShapeDv = 0.0f;
        std::optional<int> mShapeIssued; // a stagger step issued since the last trace step
        std::uint64_t mShapePlanStep = 0; // the physics step the stagger plan last ran
                static bool shapeTraceOn();
                std::optional<RagdollCore::ShapeFrame> shapeFrame();
                void writeShapeLine(std::optional<float> cut);
                void beginShapeTrace(const RagdollCore::Blow& blow, RagdollCore::ReactionTier tier, float dv);
        // Once per physics step (stepReactionV2).
                void stepShapeTrace(float dt);
                RagdollCore::ReactionEvent onBlowV2(const RagdollCore::Blow& blow, JPH::Vec3Arg impulse, JPH::RVec3Arg com,
            float mass, float partMass, float kneeGive = -1.0f);

        // One fixed step of the controller. Returns the snaps to add (world
        // angular velocity: trunk, head); interrupts and the compliance
        // leases are handled here.
        std::uint64_t mLeaseTraceSteps = 0;
        std::uint64_t mReflexTraceSteps = 0;
        bool mRisePunishedThisFall = false;
                std::pair<JPH::Vec3, JPH::Vec3> stepReactionV2(float dt);

        // The reflex pose: additive offsets on the composed pose (in place
        // of applyWoundReactions), each a rotation at the base of a chain
        // carried by its descendants.
                void applyReflexPoseV2(RagdollCore::RagdollPose& pose);

        // The resolved channel compliance, before the Update (restored
        // after by restoreReactionMotors).
        // RXN-02 M1, compliance through the leases (OPENMW_RAGDOLL_LEASE_COMPLIANCE=1):
        // the gait route's leg torque scales (a wounded leg's limp, the swing
        // leg's boost) are Locomotion leases resolved in the one commit below,
        // with the reaction's, instead of absolute writes the reaction then
        // scaled. Same torques (both scale the limits symmetrically).
                static bool leaseCompliance();
        std::array<RagdollCore::LeaseId, 2> mLocomotionLegLeases{};
        // The trunk's and the neck's strength through a roll (filmed 12-16: at their standing strength the spine's
        // motors were at their limit from the first step to the last, and the body went over straight as a board).
        std::array<RagdollCore::LeaseId, 2> mRollTrunkLeases{};
                void setRollTrunkStrength(float scale);
        bool mLocomotionLegFresh = false; // set by the gait route since the last commit
        // This step's leg torque scales ([0] left); a lease lives one step
        // unless renewed, so a step without the gait route has none.
                void setLocomotionLegScales(float left, float right);

                void commitLeaseComplianceV2();

        // CONNECT-01: hand control strikes only in the cut and the trailing
        // window after it, not in the guard or the wind-up.
                bool hscStrikeOpen() const;
                std::vector<RagdollCore::WeaponContactEvent> consumeWeaponContacts(const JPH::PhysicsSystem& physics);

                bool initializeControllerObservation();

                void updateObservationAxesFromAnimation(float duration);

                const RagdollCore::RagdollPose& motorBasePose() const;


        // ==== poweredpose ====
// PassiveRagdollEntry, part 6 of 12: the powered target pose and the powered root.
                bool capturePoweredTarget(std::uint64_t nextPhysicsStep);

                bool captureLocomotionTarget(const Actor& actor, float frameDuration,
            std::uint64_t nextPhysicsStep, unsigned renderFrame);

                static const std::array<bool, 3>& bodyLeadsSettings();
        bool mBodyLeading = false;
        // The legs lead as the capsule follows it, debounced (round 2 item C,
        // ragdollcore roottarget.hpp debounceGate): the raw lead flipped every
        // 16-60 ms against a post and each flip swapped the capsule between
        // the body and the AI's push (play 11-24, video 1:08: "vibrating like
        // crazy"). OPENMW_RAGDOLL_LEAD_DEBOUNCE = "on s, off s" (0,0 = the raw
        // lead, as before).
        RagdollCore::GateDebounceState mLegsLeadDebounce;
        bool mLegsLeadCapsule = false;
        float mBlowTrack = 0.0f;
        unsigned mBlowTrackSteps = 0;
                bool bodyLeadsNow() const;
        // Round 4 B2 (synchronizePoweredRoot): "seconds, trunk release s".
                static const std::array<float, 2>& rxn2SettleSettings();
        float mStanceFollow = 0.0f, mStanceSlow = 0.0f, mStanceFollowMoved = 0.0f;
        // Balance V3 stage 4 (BALANCE-V3-DESIGN.md; root-causes.md part 2
        // section 3; controller-map.md (b), conflicts b-1..b-6): a powered
        // NPC's capsule is computed from its body (ragdollcore capsulefollow),
        // the only writer; the stumble walk, STAGGER_SETTLE's capsule side, the
        // stance follow, body leads and its debounce, the leashes, the anchor
        // yield, the stop carry and the AI's stagger hold are off for it, and
        // the root leads the pelvis by the desired velocity instead of pulling
        // it to the capsule (root.inl). The player only from stage 7, and
        // then by OPENMW_RAGDOLL_BAL7_CAPSULE: by default only while a balance
        // reaction runs (balancev3.inl balanceV7CapsuleFollows; STAGE7-PLAN.md
        // section 2: full stage 4 would make every start and stop the legs'
        // work, input lag under his camera).
                bool capsuleFollowsBodyActor() const;
        // CAPSULE4's numbers, or the player's copy (CAPSULE4_PLAYER).
                const RagdollCore::CapsuleFollowSettings& capsuleFollowSettingsHere() const;
        // ... and now: upright on a held root (falls, get-ups, rolls and
        // mantles keep their own capsule rules).
                bool capsuleFollowsBodyNow() const;
        float mCapsule4LogClock = 0.0f;
        float mCapsule4FightClock = 0.0f;
        // Stage 4's capsule: the support centre toward the whole-body centre
        // of mass (both from this step's telemetry), capped at the body's
        // speed plus CAPSULE4's margin. Returns the new reference (z = the
        // movement solver's).
                JPH::RVec3 capsuleFollowReference(const RagdollCore::RagdollTelemetry& telemetry,
            const osg::Vec3d& actorPosition, float dt);
        // The capsule's last part, shared by every rule: the mantle's place,
        // the poses rebased on the new reference, and the actor placed there
        // when a rule moved it (`place`) or a mantle holds it.
                bool placePoweredReference(Actor& actor, JPH::RVec3 newReference, bool place);
                bool synchronizePoweredRoot(Actor& actor, float dt = 0.0f,
            const RagdollCore::RagdollTelemetry* cachedTelemetry = nullptr);

                void updateControllerObservation(const RagdollCore::ActiveControllerProfile& profile, float duration,
            const JPH::PhysicsSystem& physics,
            const RagdollCore::RagdollTelemetry* cachedTelemetry = nullptr);

        RagdollCore::LocomotionSteeringProfile mSteeringProfile;
        // Blend from the walking end pose into standing after a stop.
        RagdollCore::StandingHandover mHandover;
        // Brief suppression of the locomotion request after a hit.
        RagdollCore::HitStunState mHitStun;
        // Powered AI melee strike: while the controller attacks, the swing
        // is driven toward the victim and the physical contact prices the hit.
        bool mAiStrikeActive = false;
        bool mAiStrikePending = false;
        float mAiStrikePendingTime = 0.0f;
        RagdollCore::ThreatStrikePlan mPendingStrikePlan;
        bool mNpcStrikeFullPower = false;
        bool mNpcLastStrikeGuarded = false;
        float mNpcLastGuardedAngle = -100.0f;
        float mNpcLastGuardedAge = 0.0f;
        bool mStrikeTrackActive = false;
        int mStrikeTrackLevel = 1;
        float mStrikeTrackRank = 0.0f;
        float mStrikeTrackGap = 0.0f;
        float mStrikeTrackAge = 0.0f;
        float mStrikeTrackPostCut = 0.0f;
        bool mStrikeTrackClicked = false;
        bool mStrikeTrackMadeCut = false;
        bool mStrikeTrackGuardedOnce = false;
        std::uint64_t mStrikeResultAttacks = 0;
        std::uint64_t mStrikeResultTouched = 0;
        std::uint64_t mStrikeResultGuarded = 0;
        std::uint64_t mStrikeResultInterrupted = 0;
        std::uint64_t mStrikeResultShort = 0;
        std::uint64_t mStrikeResultNotMade = 0;
        std::uint64_t mHeldBlowLogged = 0; // K2_HELD_NOT_BODY: the last log step
        float mNpcShoveSince = 1e9f; // SHOVE-02: s since this NPC last shoved
        std::uint64_t mNpcShoveRoll = 0x9e3779b97f4a7c15ull; // its dice
        bool mAiAttackIntent = false;
        // Hard blocks this body's blade struck (it staggered), for tests.
        std::uint64_t mBlockStaggerCount = 0;
        // 0..1: how hard the player's view should nod (takePlayerCameraKick).
        float mCameraKick = 0.0f;
        float mCameraRoll = 0.0f; // signed, -1..1: a taken blow tilts the view (CAMERA_KICK)
        // Weapon knock (user 10-07: "hitting a one handed weapon should push
        // it away"): a blow on the weapon or its arm eases the weapon drive
        // for a moment, so the weapon flies off line and is brought back.
        // OPENMW_RAGDOLL_WEAPON_KNOCK = "seconds at full, drive left" (0 = off).
        float mWeaponKnock = 0.0f;
        // Guard zones (user 10-07, right-click guard: "how do we set a
        // defensive stance to for example parry an overhead chop?"): mouse
        // counts accumulated while the guard is held pick where the blade
        // covers - high (an overhead chop), left, right, low or the middle.
        // The player's from the mouse (RMB_GUARD), an NPC's from the swing it
        // reads. Within `sGuardZoneDeadCounts` of the middle: the middle.
        float mGuardZoneX = 0.0f, mGuardZoneY = 0.0f;
        float mShieldSteerX = 0.0f, mShieldSteerY = 0.0f;
        float mShieldSmoothX = 0.0f, mShieldSmoothY = 0.0f;
        static constexpr float sGuardZoneDeadCounts = 150.0f;
        static constexpr float sGuardZoneMaxCounts = 600.0f;
        static constexpr float sShieldSteerMaxCounts = 420.0f;
        enum class GuardZone : std::uint8_t { Middle, High, Left, Right, Low };
                void moveGuardZone(float countsRight, float countsUp, bool reset);
                void stepShieldSteer(float dt, float shieldWeight, bool active);
                JPH::Vec3 activeGuardForward() const;
                GuardZone guardZone() const;

        // ==== hits ====
// PassiveRagdollEntry, part 7 of 12: guard, wounds, blows, daze and hit give.
                static const char* guardZoneName(GuardZone zone);
        float mLastBearings = 0.0f;
                static const std::array<float, 2>& weaponKnockSettings();
                void knockWeapon(float strength);
                float weaponKnockYield() const;
        // Fatigue (alpha 0.4 item 9, user 2026-09-30: "drag strokes cost
        // fatigue; tired bodies swing weaker"). mDragTravel: radians of plain
        // drag since the last charge. mSwingStats.mFatigue: current / base, set
        // on the game thread. Under half fatigue the swing's speed and the weapon
        // drive scale down linearly to OPENMW_RAGDOLL_TIRED_SWING at empty
        // (1 = off).
        float mDragTravel = 0.0f;
                float tiredSwingScale() const;
        // Blocking (alpha 0.4 item 6, user 2026-09-30: "an active guard that
        // stiffens your weapon"): while the guard is held and the weapon is
        // not striking, the weapon drive runs this many times faster (and its
        // caps as much higher), eased in and out over 0.1 s.
        // OPENMW_RAGDOLL_GUARD_STIFFNESS (1 = off).
        float mGuardStiffness = 1.0f;
        // Wounds (alpha 0.4 item 7, user 2026-09-30: "hurt arms swing weaker
        // and slower, hurt legs limp"). A limb's wound is its damage ledger
        // (upper arm + forearm + hand, or thigh + calf + foot) over 40, capped
        // at 1. The weapon arm (both arms on a two-handed grip, the worse one)
        // scales the swing's speed and the weapon drive by 1 - arm x wound; a
        // leg's motors by 1 - leg x wound, so its stance gives (a limp).
        // OPENMW_RAGDOLL_WOUNDS="arm,leg,dip" (0,0,0 = off; dip in units, see
        // swingHipsAndWeight).
                static const std::array<float, 3>& woundSettings();
                float limbWound(bool left, bool arm) const;
                float armWoundScale() const;
                float legWoundScale(bool left) const;
        // The nearest opponent weapon while guarding (updateGuardThreats).
        std::optional<JPH::RVec3> mGuardThreat;
        // That weapon's striking part and its velocity, world (the player's
        // block steers to it: K2_PARRY_STEER).
        std::optional<JPH::RVec3> mGuardStrike;
        JPH::Vec3 mGuardStrikeVelocity = JPH::Vec3::sZero();
        // FIST-08 (OPENMW_RAGDOLL_K2_PALM_PARRY, registry): the player's
        // bare-handed parry (ragdollcore palmparry). With mGuardStrike: the
        // foe's weapon hand and its stroke's stage (updateGuardThreats).
        JPH::RVec3 mGuardStrikeHand = JPH::RVec3::sZero();
        int mGuardStrikeStage = -1; // AttackStage as int, -1 = not on the wheel
        bool mGuardStrikeAi = false; // its AI strike runs
                static const RagdollCore::PalmParrySettings& palmParrySettings();
        RagdollCore::PalmParry mPalmParry;
        float mPalmSkill = 0.0f; // palmParrySkill, this step
        std::uint64_t mPalmParries = 0; // blows a palm deflected
        std::uint64_t mPalmDeflectStep = 0, mPalmLogStep = 0;
        // The palm parry has the guard: this body's hands are its own.
                bool palmParryUp() const;
        // K2_PARRY_STEER (settled, was a switch): units, 0 = off.
                static float parrySteerSetting();
        // The opponent in front for the attack wheel's aim (updateHscFoes):
        // its chest, world.
        std::optional<JPH::RVec3> mHscFoe;
        // ... its guard zone (GuardZone as int, -1 = no guard up) and its blade
        // from its chest in this body's frame (right, forward, up): AI-02 item 4.
        int mHscFoeGuardZone = -1;
        std::optional<JPH::Vec3> mHscFoeBlade;
        std::array<float, 2> mNpcRecentLines{ -100.0f, -100.0f };
                void stepGuardStiffness(float duration);
        // The last blade-on-blade clash this body handled (step, other body's serial).
        std::uint64_t mLastParryStep = 0;
        std::uint64_t mLastParryWith = 0;
        // CLASH-V2: a blade that slid off this guard or broke through it is
        // past it - for a moment its follow-through is not "covered" by the
        // guard it beat (GUARD_COVER). Who, and until which physics step.
        std::uint64_t mCoverPassedBy = 0;
        std::uint64_t mCoverPassedUntil = 0;
        // The player's own mouse-driven swing is a physical strike while the
        // fists are drawn and no physical weapon is attached. Out of stance
        // the same input only moves the free hand and no contact prices a blow.
        bool mPlayerStrikeActive = false;
        MWMechanics::RagdollAttackState mAnimationAttack;
        bool mAnimationAttackOwned = false;
        bool mAnimationPlaybackComplete = false;
        bool mAnimationAttackMotors = false;
        static constexpr float sAttackBrakingSeconds = 0.3f;
        float mAnimationAttackBraking = 0.0f;
        bool mWeaponSupportActive = false;
        std::vector<std::optional<bool>> mGraspCollisionPrevious;
#ifdef OPENMW_RAGDOLL_DEV_API
        unsigned mWeaponSelfTraceRows = 0;
#endif
        // Where the AI strike is aiming on the victim (torso, or the body the
        // aim ray passes closest to). The arm's world target is biased toward
        // it so prone or elevated victims can still be hit.
        std::optional<JPH::RVec3> mAiStrikeAimPoint;
        // The swing's stats (item 9, 2026-11-24: one record, filled once a
        // frame on the game thread): DMG-04's weapon control from skill,
        // 0.2..1 (1 = full), the weapon skill, fatigue and Strength. And
        // the clock of the aim wander control allows.
        RagdollCore::SwingStats mSwingStats;
        float mControlWanderTime = 0.0f;
        // Slow aim wander in -1..1 per axis: two incommensurate sines per axis,
        // phased by the body's serial so two fighters do not wander together.
                std::pair<float, float> controlWander() const;
        JPH::Vec3 mAiStrikeDirection = JPH::Vec3::sAxisY();
        // Alternating strokes: a horizontal slash across the victim and a
        // forward thrust. Each starts with a hard kick so the weapon arrives
        // with real speed instead of being pushed in gently.
        bool mAiHandTraceSeeded = false;
        JPH::RVec3 mAiLastAnimHand = JPH::RVec3::sZero();
        JPH::RVec3 mAiLastPhysHand = JPH::RVec3::sZero();
        float mAiAnimHandSpeed = 0.0f;
        float mAiPhysicalHandSpeed = 0.0f;
        // Diagnostics for the animation-following strike: the other hand's
        // animation speed and how far each physical hand trails its target.
        JPH::RVec3 mAiLastAnimOffHand = JPH::RVec3::sZero();
        float mAiAnimOffHandSpeed = 0.0f;
        float mAiHandTrackingError = 0.0f;
        float mAiOffHandTrackingError = 0.0f;
        // The non-striking arm also carries the strike motors while an AI
        // attack animation runs, so a left-handed blow in the clip is tracked.
        bool mAiStrikeOffArmMotorsActive = false;
        RagdollCore::CombatReactionLedger mCombatReactions;

        // The old hit bands (absorb/stagger/fall from impulse sums, a fall-band
        // hit releasing the root) were deleted 2026-10-09: PGC owns balance and
        // falls (decideFall, the topple rule). Logs keep the field's name.
                const char* hitBandName() const;

        // How well this body takes a blow, Morrowind's way: its knockdown rule
        // reads Agility and a tired actor goes down more easily. Guards fell to
        // every claymore hit ("they may want to be a bit tougher", play test
        // 2026-09-28): a chest hit of ~20 damage (~2800) took 55% of the
        // balance and the weakened body tipped over. Agility 40 = 1, clamped
        // 1-1.8: it only ever toughens (a fatigue term made the fresh test
        // character with a warhammer fall to the 3000 pushes; fatigue belongs
        // to the damage pass).
        // OPENMW_RAGDOLL_HIT_TOUGHNESS = 0 turns it off.
                float hitToughness() const;

        // When the last hit that could knock the body down landed (the legs
        // and pelvis): a fall right after it is a leg sweep (fall protection).
        std::uint64_t mLastLegHitStep = 0;
        bool mLegHit = false;
        JPH::Vec3 mLegBlowDirection = JPH::Vec3::sZero();
        // The direction of a blow that can knock the body down (callers of
        // registerHitReaction that know it).
                void noteKnockingBlow(JPH::Vec3Arg direction, bool regionCanKnockDown);
        // PGC owns balance and falls (10-08 PGC_FALLS, the only path since
        // 10-09): every blow reaches balance as what it did to the body
        // (registerBlowV2: no band, no soft-root dip), and a fall is decided by
        // PGC - a catch, bracing catch or landing with no capturing step left
        // (decideFall) - or by the topple rule.
        unsigned mFallsDecided = 0;
        // Magic (SPELL_SPOIL, spellblow.hpp): bumped by every blow or fall
        // that would spoil a cast in its wind-up; the character controller
        // compares it at the release with its value at the click.
        std::uint32_t mCastSpoils = 0;
        // The bearings stumble: the share of the helper's horizontal hold
        // taken away while the bearings window runs, full for its first
        // second, easing out over the rest (0 outside it or without
        // PGC_FALLS). OPENMW_RAGDOLL_BEARINGS_STUMBLE = share (0 = off).
                float bearingsStumble() const;
        float mFallDecidedTime = 1000.0f;
        float mControllerFallGrace = 0.0f;
        float mSeatDropTimer = 0.0f;
        bool mControllerFallPending = false;
        unsigned mCatchVetoes = 0; // catch releases refused for an upright, still body
        // No step can capture the body: it falls now. The helper lets go and
        // the root is released as by a topple (latched: no rehold for a
        // moment, so the decision is not hauled back up).
        // Physical deaths (STEPPING audit 11-01, item 20;
        // "dying on the feet -> collapse -> catch -> limp"): a
        // powered body killed upright stays powered while it dies - its fall
        // decided along the killing blow, the motors held weak by the hit stun
        // (`stun` impulse, renewed each step), fall protection catching it with
        // the arms - and goes limp once it lies (Fallen) or after `most`
        // seconds (PhysicsSystem::takeFinishedDeaths; World converts it).
        // Before: limp the instant the blow landed.
        // OPENMW_RAGDOLL_DEATH_PHYSICAL = "on, most s, stun" (on 0 = off).
                static const std::array<float, 3>& deathPhysicalSettings();
        bool mDying = false, mDyingDone = false;
        float mDyingTime = 0.0f;
        float mDeathMaxTime = 0.0f;
        RagdollCore::DeathPhase mDeathPhase = RagdollCore::DeathPhase::None;
        float mDeathToppleTime = 0.0f;
        float mDeathToppleClipStart = 0.0f;
        JPH::Vec3 mDeathBlowDirection = JPH::Vec3::sZero();
        std::optional<RagdollCore::RagdollPose> mDeathSinkBasePose;
        float mKneelExposedLeft = 0.0f;
        float mKneelExposedCooldown = 0.0f;
        std::optional<JPH::Vec3> mKneelCatchPending;
        RagdollCore::Blow mLastBlowReceived;
        std::optional<RagdollCore::FatalCollapsePlan> mFatalCollapsePlan;
        RagdollCore::CorpseToneState mCorpseTone;
        std::array<RagdollCore::LeaseId, 6> mDeathSlumpLeases{};
        RagdollCore::BodyLifecycleTracker mLifecycle;
                RagdollCore::BodyLifecycleInput buildBodyLifecycleInput() const;
                RagdollCore::BodyLifecycleTransition refreshBodyLifecycle(float dt = 0.0f);
                RagdollCore::BodyLifecyclePermissions currentBodyLifecycle() const;
        // Physical death through ragdollcore lifecycle.
                static RagdollCore::PhysicalDeathSettings k2DeathSettings();
                bool beginDying(const osg::Vec3f& direction, float healthDamage = 0.0f, bool hasActiveLodge = false);
                void stepDying(float dt);
                bool isDeathSinking() const;
                void enterDeathTopple(const char* reason);
                bool decideFall(const char* cause, const RagdollCore::BalanceVec2& direction);
        // Knockdowns (open since STEP-01: no single blow felled a standing
        // body, the 10-30 play had no blow falls at all). Physical hits skip
        // Morrowind's stagger roll (ignoreStagger); its knockdown half runs
        // here on the paid damage: damage >= Agility x fKnockDownMult and a
        // d100 >= Agility x iKnockDownOddsMult / 100 + iKnockDownOddsBase
        // (Agility 50: 30+ damage, 3 in 4) fells the body along the blow.
        // OPENMW_RAGDOLL_KNOCKDOWN = damage scale (0 = off, 1 = vanilla).
        // Only a blow that already staggers (catch steps) can fell: in the
        // duels the roll felled 17 of 97 blows, nearly all absorbed or
        // flinches (damage alone, a light push).
                void rollVanillaKnockdown(const RagdollCore::Blow& blow, RagdollCore::ReactionTier tier);
        // Stumble steps (10-09, PGC robustness; user 10-05: "the staggers slide
        // a lil bit too much ... I wish it would do more stepping"): a blow
        // asks the standing and bracing catches for one step per threshold of
        // the body's speed change it reaches (u/s), taken while the body still
        // moves faster than `speed` (CatchStepInput::mStumbleSteps), for at
        // most `window` seconds after the blow.
        // OPENMW_RAGDOLL_PGC_STUMBLE = "dv1,dv2,dv3,dv4,speed,window" (unset = off).
        struct StumbleSettings
        {
            std::array<float, 4> mThresholds{ 0.0f, 0.0f, 0.0f, 0.0f };
            float mSpeed = 20.0f, mWindow = 2.5f;
            bool mEnabled = false;
        };
                static const StumbleSettings& stumbleSettings();
        int mStumbleLeft = 0;
        float mStumbleAge = 0.0f;
        unsigned mStumbleSteps = 0;
                void beginStumble(float bodyDv);
                void stepStumble(float dt);
        // bodyDv: the blow's speed change of the whole body (u/s) when the
        // caller knows it (the contact path prices impulseMagnitude from it);
        // unset, impulseMagnitude is a raw impulse and dv = impulse / mass.
                void registerBlowV2(float impulseMagnitude, bool regionCanKnockDown, float bodyDv = -1.0f);
        // Old name kept for the clash branch's callers (dead under GUARD_BLOWS;
        // the clash redesign routes them): a blow like any other.
                void registerHitReaction(float impulseMagnitude, bool regionCanKnockDown);

        // Head blows daze (user bookmark 11, 2026-10-02: "head hits should ...
        // cause more stagger/stun, maybe even lower the softroot anchor"): the
        // knees give (the root target sinks), balance stays weak and the feet
        // slow while it lasts; a harder blow dazes longer.
        // OPENMW_RAGDOLL_HEAD_DAZE = "seconds per 2500 impulse, max seconds,
        // sink units, balance cap" (first 0 = off).
        struct DazeSettings
        {
            float mPerImpulse = 1.2f, mMaximum = 1.8f, mSink = 12.0f, mBalance = 1.0f;
        };
                static const DazeSettings& dazeSettings();
        float mDazeTime = 0.0f;
        float mDazeDrop = 0.0f;
        std::uint64_t mDazeCount = 0;
                void beginDaze(RagdollCore::AnatomicalRegion region, float reactionImpulse);
                void stepDaze(float duration);

                void decayHitReaction(float duration);

        // Development aid for localized limb damage. There is no injury
        // model yet (DMG-02 onward), so this is only a ledger of the damage
        // each anatomical region has taken on this body, drawn as a red tint
        // on the matching body parts: a hit shows at once and the part
        // saturates at sRegionDamageFullTint points. It resets with the
        // ragdoll and through the development interface.
        static constexpr std::size_t sRegionCount
            = static_cast<std::size_t>(RagdollCore::AnatomicalRegion::RightFoot) + 1;
        static constexpr float sRegionDamageFullTint = 40.0f;
        std::array<float, sRegionCount> mRegionDamage{};
        struct PendingWound
        {
            RagdollCore::WeaponContactEvent mContact;
            bool mClaimed = false;
            // The blow's local reaction impulse (0 until the strike is paid).
            float mLocalReaction = 0.0f;
            // Failed Morrowind hit roll: glance contact (no blood, wound mark,
            // weapon blood, or limb damage tint).
            bool mGlancingMiss = false;
        };
        std::map<std::uint64_t, PendingWound> mPendingWounds;
        std::array<RagdollCore::LocalWoundReaction, sRegionCount> mWoundReactions;
        std::array<JPH::Vec3, sRegionCount> mWoundAxes;
        std::array<std::size_t, sRegionCount> mWoundBodies{};
        std::uint64_t mWoundReceiptCount = 0;
        std::uint64_t mWoundMarkCount = 0;
        std::string mLastWoundKind = "none";
        std::string mLastWoundRegion = "unknown";
        float mLastWoundHealth = 0;
        float mLastWoundFatigue = 0;
        float mLocalReactionAngle = 0;

        struct ReactionMotorLimit
        {
            std::size_t mBody;
            JPH::Vec3 mMinimum, mMaximum;
        };
        std::vector<ReactionMotorLimit> mReactionMotorLimits;

        // Hit give (alpha 0.8, user: "hits landed should push the enemy
        // ragdoll in that spot more"): the struck part and the two joints
        // above it go soft for a moment so the blow's push shows (a standing
        // dummy's chest moved 1-4 units per landed blow, even a warhammer's),
        // then their strength comes back. Legs and pelvis stay strong (no
        // falls from it). OPENMW_RAGDOLL_HIT_GIVE = "softening,seconds"
        // at full force (0 = off).
        struct HitGive
        {
            std::size_t mBody;
            float mRemaining, mTotal, mSoft;
        };
        std::vector<HitGive> mHitGives;
        // Hit reactions (stage 7, video "still too spongy"; user 10-06: "the
        // main focus ... reacting to a hit"). [0] head snap (rad/s of spin at a
        // full push), [1] the push's lever cap on the chest and shoulders
        // (units; 10 before, so an off-centre blow barely turned the trunk),
        // [2] the interrupt: a blow of this many u/s of the body's mass
        // breaks its own wind-up or cut, [3] poise: seconds after an
        // interrupt in which no other blow interrupts (no stun-lock), [4] an
        // NPC hit in the head this hard (u/s) covers up - its guard up for
        // 0.6 s - if it is not attacking.
        // OPENMW_RAGDOLL_HIT_REACT = "head snap, lever, interrupt, poise,
        // cover" (0 = off for each).
                static const std::array<float, 5>& hitReactSettings();
        float mSinceInterrupt = 1e9f; // seconds since a blow broke this body's attack (poise)
        std::uint64_t mInterruptCount = 0; // diagnostics
        float mCoverTime = 0.0f; // an NPC covering up after a head blow (seconds left)
                static const std::array<float, 2>& hitGiveSetting();
                void beginHitGive(std::size_t struck, float force);
                void stepHitGives(float duration);

        // Multi-frame electrical convulsion for Shock spells: alternating ~15 Hz
        // micro-spasms across head, chest, and arms so electrocuted targets visibly
        // shudder and lock up on their feet instead of taking one giant spin jerk.
        float mShockConvulseTime = 0.0f;
        float mShockConvulseStrength = 0.0f;
        std::uint32_t mShockConvulseStep = 0;
        float mSpellHitRecoilTime = 0.0f;
        RagdollCore::ElementalMotorEffect mElementalEffect;
        RagdollCore::ElementalDrState mElementalDr;
        float mElementalTimeLeft = 0.0f;
        std::uint32_t mElementalStep = 0;
        bool mElementalSpringsModified = false;

                void beginSpellHitRecoil(float holdSeconds);

                void beginShockConvulsion(float duration, float strength);
                void beginElementalReaction(const RagdollCore::ElementalMotorEffect& effect);
                float elementalFootFrictionScale() const;
                void elementalSpringScales(float& freqScale, float& dampScale) const;

                void stepShockConvulsion(float dt, JPH::BodyInterface& bodies);

                void limitReactionMotors();

                void restoreReactionMotors();


                void addRegionDamage(RagdollCore::AnatomicalRegion region, float damage);

                void clearRegionDamage();
        bool mTintClearPending = false;
                void applyPendingTintClear();
        // K2_WOUND_HEAL (ragdollcore woundheal): the ledger follows the
        // actor's health. `share` of what is left heals; a region under 0.05
        // is whole again (and loses its debug tint).
        RagdollCore::WoundHealState mWoundHeal;
                void healRegionDamage(float share);

        // Bounded visible recoil: a hit shoves the kinematic root off its
        // animation path so it reads as a flinch or stumble instead of a
        // fall, and a spring-damper returns it to the clip. The hit sets a
        // velocity, never a position: a position step moved the infinite-mass
        // root several units in one tick (about 540 units/s), which yanked
        // every joint attached to it and read to the controller as a fall.
        JPH::Vec3 mKinematicRootReactionOffset = JPH::Vec3::sZero();
        JPH::Vec3 mKinematicRootReactionVelocity = JPH::Vec3::sZero();
        static constexpr float sKinematicRootReactionStiffness = 90.0f;
        static constexpr float sKinematicRootReactionDamping = 11.0f;
        JPH::Vec3 mImpactCounterbalanceDirection = JPH::Vec3::sZero();
        float mImpactCounterbalanceStrength = 0.0f;

        // STEP-01 (docs/ragdoll/designs/STEP-01-step-not-slide.md, 2026-10-27):
        // hits step instead of slide. OPENMW_RAGDOLL_STEP01 = "one shove, feet
        // hold, push scale, grip, chain, lift u, recover share, reach u,
        // budget" (unset = all off). One shove (S1): a blow
        // moves the body only by the physical push on the struck part (x push
        // scale); the whole-body shove and the capsule kick below are off.
        // Feet hold (S2): while staggering, a foot on the ground that Footfall
        // does not swing grips fully and is held where it landed by static
        // friction from the floor (up to grip x its share of the body weight)
        // until it lifts. Chain (S3): the stagger plan steps toward the
        // capture point after every landing until it is back between the
        // feet or the budget is spent (StaggerSettings::mChain), and its
        // swings lift the foot at least `lift` units. Give up (S4), three more
        // fields "give up, abort ratio, margin u": the budget becomes 2 +
        // Agility / 25 (at most `budget`, fewer when tired or hurt) and a plan
        // that runs out of steps with the capture point still `margin` outside
        // the feet, or leans past `abort ratio` x its height, decides a fall.
        // Slump (S5), field 13: leg and trunk torque share for the 1.5 s after
        // a give-up (1 = off); the feet hold lets go meanwhile.
        struct Step01
        {
            bool mOneShove = false, mFeetHold = false, mChain = false;
            float mPushScale = 1.0f, mGrip = 0.9f;
            float mLift = 12.0f, mRecover = 0.9f, mReach = 55.0f;
            int mBudget = 6;
            bool mGiveUp = false;
            float mAbort = 0.6f, mGiveUpMargin = 15.0f;
            float mSlump = 1.0f;
        };

        // ==== root ====
// PassiveRagdollEntry, part 8 of 12: STEP-01, heading, the soft root and updateKinematicRoot.
                static const Step01& step01Settings();
        std::array<std::optional<JPH::RVec3>, 2> mStepHoldPlant;
        unsigned mStepHoldReplants = 0;
                bool step01Staggering();
        // RXN2_NO_STUMBLE_WALK: the stumble walk the controller may play now
        // (0 while a plan runs with the switch on).
        // Balance V3 stage 4: never for a powered NPC (the walk moved the
        // capsule along the blow while the body went its own way, conflict b-3;
        // the capsule now follows the body). Also gates character.cpp's walk,
        // which reads this through getPassiveRagdollStumble.
                float stumbleWalkHanded() const;
        // Balance V3 stage 4, the root's horizontal target (updateKinematicRoot):
        // the lead ahead of the pelvis, kept between steps; unset while the
        // stage-4 rule does not hold (a fall, a get-up, a roll, a mantle, a
        // jump), so it restarts on the pelvis.
        std::optional<JPH::RVec3> mCapsule4Lead;
        JPH::Vec3 mCapsule4JumpFade = JPH::Vec3::sZero();
        float mCapsule6Carry = 0.0f; // stage 6: the legs' carry, eased (the root's lead x 1 - this)
                void stepCapsuleFollowRoot(JPH::RVec3& target, float duration);
        // RXN2_NO_STUMBLE_WALK: a plan running clears the stumble walk, so it
        // cannot resume after the plan ends. Each blow's walk is cleared (and
        // logged) once: the blow sets it before its plan begins, or during a
        // running plan; either way the next step's check clears it.
                void withholdStumbleWalk();
                void addKinematicRootReactionKick(const JPH::Vec3& direction, float impulseMagnitude);

                void applyImpactCounterbalance(RagdollCore::RagdollPose& pose);
        // Plan item 1.6 diagnostic: heading travel accumulated per fixed step.
        float mRequestHeadingTravel = 0.0f;
        float mCommandHeadingTravel = 0.0f;
        float mReferenceYawTravel = 0.0f;
        float mBasePoseTravel = 0.0f;
        float mReferenceHeightTravel = 0.0f;
        float mReferenceGroundTravel = 0.0f;
        std::optional<JPH::Vec3> mLastReferenceGround;
        std::vector<JPH::Quat> mLastBasePose;
        std::optional<float> mLastReferenceHeight;
        std::uint64_t mFixedSteps = 0;
        std::optional<float> mLastRequestHeading;
        std::optional<float> mLastCommandHeading;
        std::optional<float> mLastReferenceYaw;

                static void accumulateHeading(std::optional<float>& previous, float current, float& travel);
        struct Grab
        {
            std::size_t mBody = 0;
            JPH::RVec3 mAnchor = JPH::RVec3::sZero();
            float mMaxForce = 0.0f;
        };
        std::optional<Grab> mGrab;
        // K2_LODGE (ragdollcore lodge): this weapon in another fighter's body.
        // Forces only, each step (PhysicsSystem::stepLodges): no joint between
        // the two bodies, the victim is found again by its serial.
        struct Lodge
        {
            RagdollCore::LodgeKind mKind = RagdollCore::LodgeKind::None;
            std::uint64_t mVictimSerial = 0;
            std::size_t mVictimBody = 0;
            // In the struck body's frame (about its centre of mass): where
            // the weapon went in, and the way in.
            JPH::Vec3 mVictimPoint = JPH::Vec3::sZero();
            JPH::Vec3 mVictimAxis = JPH::Vec3::sAxisX();
            // In the weapon body's frame: the contact (a chop's pinned point).
            JPH::Vec3 mWeaponPoint = JPH::Vec3::sZero();
            float mDepthMax = 0.0f, mHold = 0.0f, mAge = 0.0f, mDepth = 0.0f, mDeepest = 0.0f;
            // Let go: the weapon only goes through the body until it is out.
            bool mClearing = false;
            float mClearAge = 0.0f;
        };
        std::optional<Lodge> mLodge;
        float mLodgeDriveYield = 1.0f; // the weapon drive's share while held (stepLodges)
        std::uint64_t mLodgeCount = 0;
        RagdollCore::LodgeKind mLastLodgeKind = RagdollCore::LodgeKind::None;
        RagdollCore::LodgeRelease mLastLodgeRelease = RagdollCore::LodgeRelease::Held;
        float mLastLodgeDeepest = 0.0f, mLastLodgeHeld = 0.0f;
        RagdollCore::SkeletonDescriptor mReplayCreationSkeleton;
        RagdollCore::BuildOptions mReplayCreationOptions;
        // BUILD_FRAMES: the skeleton's standing-pose key, and whether the
        // legs' and spine's frames came from it (false: the build pose).
        std::string mFrameKey;
        // Body index -> its bone's model rotation and position in that standing pose.
        std::map<std::size_t, JPH::Quat> mStandingBodyRotations;
        std::map<std::size_t, JPH::Vec3> mStandingBodyPositions;
        bool mFramesFromStanding = false;
        double mReframeSince = -1.0; // standing still since (steady clock s)
        RagdollCore::BodyMotion mReplayCreationMotion;
        std::vector<std::uint32_t> mReplayShapeIds;
        JPH::Quat mExperimentalReferenceRotation = JPH::Quat::sIdentity();
        float mExperimentalUniformScale = 1;

        std::unique_ptr<RagdollCore::PassiveRagdoll> mRagdoll;
        // Declared after the body owner: remove the external constraint first.
        std::unique_ptr<RagdollCore::SupportGrip> mSupportGrip;
        // GRIP-05 murder-stroke: the weapon hand's hold on the reversed blade
        // (the weapon's own grip joint is set aside meanwhile).
        std::unique_ptr<RagdollCore::SupportGrip> mReverseGrip;
        struct SupportGripFrame
        {
            RagdollCore::SupportGripRequest mRequest;
            float mScale = 1;
            JPH::Vec3 mOffset = JPH::Vec3::sZero();
            JPH::Vec3 mFinalOffset = JPH::Vec3::sZero();
            JPH::Quat mRotation = JPH::Quat::sIdentity();
            JPH::Vec3 mBend = JPH::Vec3::sZero();
            JPH::RefConst<JPH::Shape> mHandShape, mWeaponShape;
            bool mCandidateReady = false;
        };
        struct SupportGripGeometry
        {
            RagdollCore::SupportGripObservation mObservation;
            JPH::RVec3 mHandCenter, mWeaponCenter;
            float mReducedMass = 0;
        };
        std::optional<SupportGripFrame> mSupportGripFrame;
        std::optional<SupportGripGeometry> mSupportGripPreStep;
        PassiveRagdollWeaponState::SupportGripState mSupportGripTelemetry;
        bool mSupportGripEnabled = false;
        bool mSupportGripReadySample = false;
        // The support hand's relation to the weapon last seen in a ready pose
        // (weapon-local offset, rotation and elbow bend), per weapon record.
        struct SupportReadyRelation
        {
            std::string mRecordId;
            JPH::Vec3 mOffset;
            JPH::Quat mRotation;
            JPH::Vec3 mBend;
        };
        std::optional<SupportReadyRelation> mSupportReadyRelation;
        bool mSupportGripResetPending = false;
        bool mSupportGripScaleInvalidated = false;
        bool mSupportGripBroken = false;
        bool mSupportGripSawNotReady = false;
        float mSupportGripBrokenSeconds = 0.0f;
        float mSupportGripApproachSeconds = 0.0f;
        float mSupportGripDrawSettledSeconds = 0.0f;
        float mGripLineTraceSeconds = 0.0f; // GRIP_LINE_TRACE cadence
        std::unique_ptr<RagdollProfile::SkeletonPoseBinding> mPoseBinding;
        std::unique_ptr<RagdollCore::RagdollProfile> mRuntimeProfile;
        std::string mEquippedWeaponAtCreation;
        bool mBuiltReady = true; // built from the weapon's ready stance (or no weapon)
        std::optional<LiveWeaponAttachment> mWeapon;
        std::optional<LiveShieldAttachment> mShield;
        bool mWeaponStanceActive = false;
        bool mShieldStanceActive = false;
        // A drag went back past 100 degrees right; the guard after it
        // flares the elbow pole for mTipUnwindTimer seconds.
        bool mTipWoundBack = false;
        float mTipUnwindTimer = 0.0f;
        std::string mEquippedShieldAtCreation;

                void refreshStanceItemActivity();
                bool weaponActive() const noexcept;
                bool shieldActive() const noexcept;

                bool isDetachedWeaponBody(std::size_t body) const;
        // The held weapon's or shield's body.
                bool heldItemBody(std::size_t body) const;
        // Contacts K2_HELD_NOT_GROUND kept out of the ground contacts (under mContactMutex).
        std::uint64_t mHeldGroundContactsDropped = 0;
        std::size_t mPoseBindingBodyCount = 0;
        RagdollCore::RagdollPose mPreviousPhysicsPose;
        RagdollCore::RagdollPose mCurrentPhysicsPose;
        RagdollCore::RagdollPose mInterpolatedPhysicsPose;
        RagdollCore::RagdollPose mTransitionSourcePose;
        RagdollCore::RagdollPose mMotorTargetPose;
        std::uint64_t mAnimationInputSerial = 0;
        std::optional<RagdollCore::RagdollPose> mPreviousMotorTargetPose;
        std::optional<RagdollCore::RagdollPose> mLocomotionBasePose;
        std::optional<RagdollCore::RagdollPose> mRecoveryReferencePose;
        std::optional<std::vector<RagdollCore::Transform>> mSampledRecoveryTarget;
        unsigned mSampledRecoveryTraceCount = 0;
        std::optional<RagdollCore::RagdollPose> mStandingLegPose;
        RagdollCore::RagdollPose mRenderPose;
        std::vector<JPH::RVec3> mRenderDiagnosticWorldPositions;
        std::uint64_t mRenderDiagnosticPhysicsStep = 0;
        bool mCurrentPhysicsPoseCaptured = false;
        bool mRenderPosePrepared = false;
        float mRenderInterpolationFactor = 0.0f;
        float mModeTransitionElapsed = 0.0f;
        float mModeTransitionDuration = 0.0f;
        float mModeTransitionFactor = 0.0f;
        bool mInheritedAnimationMotion = false;
        bool mPowered = false;
        bool mMotorTargetCaptured = false;
        unsigned mPoweredTargetCaptureFailureCount = 0;
        bool mJointMotorsApplied = false;
        bool mUprightControlApplied = false;
        bool mAnimationAssistedActuation = false;
        // Kinematic-root route: the actor-local root offset and rotation
        // captured when the route takes ownership.
        std::optional<JPH::Vec3> mKinematicRootLocalOffset;
        std::optional<JPH::Quat> mKinematicRootLocalRotation;
        // Re-taking the root starts the mirror from the physical pelvis and
        // glides to the animation pelvis, so a recovery's first frame cannot
        // snap the body across the distance between the two.
        std::optional<JPH::Vec3> mKinematicRootAcquireOffset;
        std::optional<JPH::Quat> mKinematicRootAcquireRotation;
        float mKinematicRootAcquireBlend = 1.0f;
        // Support-seeking drop applied to the root target while no measured
        // foot support exists. The insertion pose and every new surface can
        // leave the body floating; lowering the root until the feet load is
        // the kinematic equivalent of settling under gravity.
        float mKinematicRootSupportDrop = 0.0f;
        std::optional<float> mKinematicRootLocalRise;
        // Actor vertical tracking for the hard-landing release.
        bool mKinematicRootHasLastZ = false;
        float mKinematicRootLastActorZ = 0.0f;
        bool mKinematicRootFalling = false;
        float mKinematicRootPeakFallSpeed = 0.0f;
        bool mKinematicRootLandingReleased = false;
        float mKinematicRootReleaseCooldown = 0.0f;
        // True while physics owns the root after a fall or knockdown; a
        // settled-standing confirmation is required before re-taking it.
        bool mKinematicRootPhysicsOwned = false;
        float mKinematicRootReacquireTimer = 0.0f;
        float mKinematicRootBracedTime = 0.0f;
        bool mSoftRootReheld = false;
        // Smoothed downward speed. A single fixed step can move the actor by a
        // whole stair rise, which must not look like a fall.
        float mKinematicRootSmoothedFallSpeed = 0.0f;
        // Smoothed actual horizontal actor velocity (world). The clip phase
        // and stride must follow where the actor really moves, not the request.
        JPH::Vec3 mKinematicRootActualVelocity = JPH::Vec3::sZero();
        JPH::Vec3 mStopHandoffPending = JPH::Vec3::sZero(); // a stop carry's capsule move, kept out of it
        JPH::Vec3 mLeashPullPending = JPH::Vec3::sZero(); // the feet leash's pulls, kept out of it (K2_LEASH_GAIT)
        float mStairTreads = 0.0f; // s: K2_STAIR_STRAFE's stairs, the same
        float mMoveScale = 1.0f; // the share of its speed the body asks for (World::poweredMoveScale)
        float mStopHandoffAge = 0.0f;
        bool mStopHandingOff = false;
        float mKinematicRootActualVerticalVelocity = 0.0f;
        bool mKinematicRootHasLastPosition = false;
        JPH::RVec3 mKinematicRootLastActorPosition = JPH::RVec3::sZero();
        // Jump anticipation: hold the requested jump for a short crouch, then
        // release it. The root dips by mJumpCrouch while the jump is buffered.
        float mJumpAnticipation = 0.0f;
        float mJumpCrouch = 0.0f;
        float mJumpChargeCoil = 0.0f;
        // s left of a small hop (Ctrl + Jump, about 0.9 s in the air): its held
        // Ctrl is not the held crouch that asks for a landing roll.
        float mSmallHopTime = 0.0f;
        float mSoftRootSupport = 1.0f;
        // Third-person camera: 0 = follow the animation head, 1 = the physical
        // head (see getPassiveRagdollCameraPosition).
        float mCameraPhysicalBlend = 1.0f;
        std::optional<JPH::RVec3> mSoftRootLastTarget; // balance target of the last step
        JPH::RVec3 mSoftRootPrevTarget = JPH::RVec3::sZero(); // the step before (camera interpolation)
        // K2_CAMERA_STEADY: the actor positions the last two steps' targets
        // were built from, and where the actor is drawn this frame.
        JPH::RVec3 mSoftRootLastActor = JPH::RVec3::sZero();
        JPH::RVec3 mSoftRootPrevActor = JPH::RVec3::sZero();
        bool mSoftRootActorKnown = false;
        std::optional<JPH::RVec3> mRenderActorDrawn;
        JPH::Vec3 mSoftRootKnockback = JPH::Vec3::sZero();
        JPH::Vec3 mStopAbsorb = JPH::Vec3::sZero(); // see OPENMW_RAGDOLL_STOP_ABSORB
        JPH::Vec3 mStopTravelDirection = JPH::Vec3::sZero();
        bool mStopAbsorbOpen = false;
        std::optional<JPH::RVec3> mStopAbsorbPrevious;
        // Stop carry (user 10-31: "the player model goes beyond the capsule,
        // so when the character stops running forward it slingshots back a
        // bit and it needs to take a step back"): stopping from a run the
        // pelvis coasted 10-19 units past the capsule; the absorb held 12 of
        // it ahead of the capsule, the root spring hauled the rest back, and
        // Footfall's anchor settle then stepped a foot back toward the
        // capsule (pelvis more than 8 units off its drive pose). Now the
        // capsule follows the pelvis forward while it coasts after a stop
        // (along the last travel, until the pelvis stops moving forward), so
        // the body ends standing on its capsule. Replaces the absorb.
        // OPENMW_RAGDOLL_STOP_CARRY = most units carried per stop (0 = off).
                static float stopCarryUnits();
        // A stop asked for: the queued travel below half the recent travel
        // speed - under any walk/run ratio (at most 0.57), so a run slowing
        // to a walk is no stop. It leads the measured capsule speed (smoothed;
        // stop probe: queued 160 while the capsule read 209 of 227). The
        // movement settings read 0 by the physics step, even running.
                bool stopAsked() const;
        float mStopTravelSpeed = 0.0f; // recent travel speed, decaying at 200 u/s^2
        bool mStopBraking = false; // the absorb is taking up a stop's coast
        float mStopCreepTime = 0.0f; // how long the pelvis has crept under 10 u/s in it
        // The absorb as the camera sees it (OPENMW_RAGDOLL_STOP_CAMERA), and
        // its offset from the balance target over the last two steps.
        JPH::Vec3 mCameraAbsorb = JPH::Vec3::sZero();
        JPH::Vec3 mCameraAbsorbVelocity = JPH::Vec3::sZero();
        JPH::Vec3 mCameraTargetOffset = JPH::Vec3::sZero();
        JPH::Vec3 mCameraTargetOffsetPrevious = JPH::Vec3::sZero();
        std::optional<osg::Vec3f> mCapsuleVelocity; // world, horizontal, last queued
        std::uint64_t mCapsuleStepSerial = 0;
        std::optional<JPH::RVec3> mSoftRootCapsulePrevious;
        std::optional<JPH::RVec3> mSoftRootFollower;
        JPH::Vec3 mSoftRootFollowerVelocity = JPH::Vec3::sZero();
        JPH::Vec3 mSoftRootStumbleDirection = JPH::Vec3::sZero();
        float mSoftRootStumbleTime = 0.0f;
        float mSoftRootStumbleBand = 0.0f; // the band of the blow that set it (log only)
        float mSoftRootStrength = 1.0f;
        float mPgcTiltTime = 0.0f, mPgcTiltShare = 0.0f, mPgcUprightTime = 0.0f; // the tilt hold (root budget)
        bool mPgcTiltHolding = false;
        float mGetUpElapsed = 0.0f; // seconds in the current get-up
        float mSoftRootToppleTime = 0.0f;
        float mSoftRootToppleLastUp = 1.0f;
        float mSoftRootTippedFor = 0.0f;
        bool mSoftRootToppled = false;
        // Phase C physical swimming state: smooth prone pitch + stroke clock + shoreline debounce.
        float mSwimBlend = 0.0f;
        float mSwimPitch = 0.0f;
        float mSwimPhase = 0.0f;
        float mSwimShoreDebounce = 0.0f;
        bool mSwimLatched = false;
                static bool verboseTelemetryEnabled();
                static bool physicalSwimEnabled();
                bool isPhysicalSwimming() const;
                bool hasSlowFall() const;
        // Toppled but still standing (seconds), and time since the root was
        // taken back from such a topple (its strength ramps in).
        float mSoftRootToppledStandTime = 0.0f;
        float mSoftRootReholdElapsed = 1000.0f;
        bool mJumpReleasePending = false;
        // Active body: seconds the body still rides with a jumping capsule.
        float mSoftRootJumpWindow = 0.0f;
        // Last Footfall eligibility the leg trace logged (RAGDOLL_FOOTFALL_ELIGIBLE).
        bool mFootfallTracedEligible = true;
        float mFootfallOffGroundTime = 0.0f;
        RagdollCore::ArmStepState mArmStep; // K2_ARM_STEP
        unsigned mArmStepTraced = 0;
        // Seconds left of a commanded jump's air time (JUMP_KEEPS_TRAVEL).
        float mJumpCommanded = 0.0f;
        // The capsule's launch velocity (world) queued this frame; the body
        // takes its excess at the next step (JUMP_BODY_LAUNCH).
        std::optional<JPH::Vec3> mJumpLaunch;
        // Seconds before the body may take another launch: the jump is queued
        // on every frame until the capsule leaves the ground (two frames, 24
        // ms apart, in ICARIAN-01), and the body took it twice.
        float mJumpLaunchHold = 0.0f;
        bool mJumpAirborne = false;
        // Plunging jump-attack state: tracks airborne fall speed into strike
        // momentum/damage and arms a heroic landing crouch instead of tripping
        // into cause=landing after an overhead leap attack.
        float mPlungeStrikeTimer = 0.0f;
        float mPlungeRecentLandTimer = 0.0f;
        float mPlungePeakFall = 0.0f;
                void notePlungeStrike();
                float plungeAttackBonus() const;
        float mRootLimpScale = 1.0f;
        // PGC landing controller (alpha 0.6, user bookmark 5: "can PGC be
        // trained to land after having air velocity?"; PGC 24d98d0456, offline
        // ledge drops 11/48 -> 0/48 falls): absorb (root floor by impact) and
        // a run-out of up to 3 steps at the carried speed.
        // OPENMW_RAGDOLL_PGC_LANDING=1 (0 = off). On: JUMP-01 x2 failures
        // 9 against 10 with the plain landing hold and 11 with neither.
        RagdollCore::LandingController mPgcLanding;
        bool mLandingTouchdown = false;
        float mLandingImpactSpeed = 0.0f;
        float mLedgeAirTime = 0.0f;
        float mStuckLeanTime = 0.0f;
        bool mStuckStepped = false;
        unsigned mStuckSteps = 0, mStuckFalls = 0;
        unsigned mLedgeDrops = 0;
        // Guard-movement fix, cause 4: OPENMW_RAGDOLL_COMBAT_GROUNDING (ragdollcore
        // activebody.hpp CombatGroundingSettings; unset = as before). 11-25
        // review: guards in the leap pose or hanging with legs dangling over
        // kerbs and canal edges (PLAY_METRICS air=0.18, long_flights=3/60 s).
                static const RagdollCore::CombatGroundingSettings& combatGroundingSettings();
                bool combatGroundingApplies() const;
        bool mLedgeDropCombat = false; // this ledge drop was a fighting NPC's (its jump pose scales)
        float mGroundReachTime = 0.0f; // capsule on the ground, no foot grounded, this long (s)
        float mGroundReachOffset = 0.0f; // COMBAT_GROUNDING's feet-down offset now (u, <= 0)
        float mLandingRootFloor = 0.0f;
        float mLandingTime = 0.0f;
        // Stride matching: a slow integral of the planted foot's slip adjusts
        // the played animation speed so the stance foot stays still relative to
        // the ground. 1.0 is the game's own speed scaling.
        float mKinematicRootStrideFactor = 1.0f;
        float mKinematicRootStrideApplied = 1.0f;
        // The capsule leash's last step (poweredpose.inl), for RAGDOLL_CAPSULE_JUMP.
        RagdollCore::CapsuleLeashInput mLeashLast;
        float mLeashLastShare = 0.0f;
        char mLeashLastWhy = '-'; // o physics owns, s stagger settles, l body leads, - none
        std::optional<JPH::Vec3> mKinematicRootLastClipOffset; // the clip's pelvis last held step
        // Diagnostic: animation-target foot velocities to compare with the
        // physical ones (clip asymmetry vs motor tracking).
        bool mKinematicTargetFeetSeeded = false;
        JPH::RVec3 mKinematicTargetLeftFoot = JPH::RVec3::sZero();
        JPH::RVec3 mKinematicTargetRightFoot = JPH::RVec3::sZero();
        // The clip's stance level (lower target foot above the actor, see
        // OPENMW_RAGDOLL_SOFT_ROOT_LIFT_UNROUTE).
        std::optional<float> mClipFootFloor;
        std::optional<float> mClipFootLowest;
        // How long the lift rule has left no foot grounded while one touches.
        float mLiftUnrouteNoneTimer = 0.0f;
        // Each clip foot's running minimum lift above the actor (left, right;
        // see OPENMW_RAGDOLL_STRIDE_STANCE_LIFT).
        std::array<std::optional<float>, 2> mStrideStanceFloor;
        // Horizontal world velocity of each animation target foot.
        JPH::Vec3 mKinematicTargetLeftVel = JPH::Vec3::sZero();
        JPH::Vec3 mKinematicTargetRightVel = JPH::Vec3::sZero();
        // Each target foot's velocity inside the clip (model space), sampled
        // when the clip pose changes and held between render frames, and the
        // ground speed derived from it. Drives the swing-foot friction.
        using TargetFootSample = RagdollCore::ClipFootSample;
        TargetFootSample mKinematicTargetLeftSample;
        TargetFootSample mKinematicTargetRightSample;
        bool mKinematicSwingFrictionApplied = false;
        // The root yaw actually followed last step (bounded by the profile's
        // yaw rate); empty while physics owns the root.
        std::optional<JPH::Quat> mKinematicRootFollowedRotation;

        // The soft root's strength, horizontal hold and weight support through
        // ragdollcore rootstrength. The settings are read here; the state is
        // the entry's own, copied in and out.
                static RagdollCore::RootStrengthSettings k2RootStrengthSettings();
                static RagdollCore::RootSupportSettings k2RootSupportSettings();
                RagdollCore::RootRollPhase rootRollPhase() const;
                RagdollCore::RootStrengthState rootStrengthState() const;
                void storeRootStrengthState(const RagdollCore::RootStrengthState& s);
        float mRightingLastTilt = -1.0f, mRightingShare = 1.0f; // the righting cap's state
        float mLegsLeadLevel = 0.0f; // the legs lead's eased level (rootstrength mLegsLeadEase)
        // The pelvis off the root's target last step, horizontal (the catch-up's
        // trail, rootstrength mCatchUp), and the hold the root applied.
        float mRootTrail = 0.0f;
        float mRootHorizontalApplied = 1.0f;
                RagdollCore::RootStrengthInput rootStrengthInput(bool recoveryOwns, float bodySpeed) const;
                RagdollCore::RootSupportInput rootSupportInput() const;
        // OPENMW_RAGDOLL_K2_ROOT_TRACE: the player's terms every 0.5 s.
                void traceRootStrength(const RagdollCore::RootStrength& r);

        // The soft root's topple, rehold and retake through ragdollcore
        // roothold, on the entry's own members copied in and out.
                static RagdollCore::RootHoldSettings k2RootHoldSettings();
                RagdollCore::RootHoldState rootHoldState() const;
                void storeRootHoldState(const RagdollCore::RootHoldState& s);
                RagdollCore::RootHoldInput rootHoldInput() const;
                float askedReloadUpDot() const;

        // The upright holder through ragdollcore uprightholder - the
        // controller's input, and (physicssystem.cpp) what of its output
        // reaches the body.
                static bool k2SoftRootUnweight();
                static bool k2HeldSpineFollow();
                static float k2HeldSpineUpright();

        // PLAY-01 architecture base. While the kinematic route owns a driven
        // body, the root follows the game actor exactly; every other body
        // stays dynamic and the limbs track the live animation. Any hit, loss
        // of drive or fall releases the root to dynamic motion carrying the
        // actor's velocity so the existing physical controller takes over.
        // The soft root's hold runs in ragdollcore (rootstep.hpp: the retake,
        // the strength, the topple, who owns the body - in their one order).
        // This is the entry's side of it: what each stage measures on this
        // body and what it applies.
                void rootRetakeDecided(const RagdollCore::RootRetake& retake, const RagdollCore::RootHoldState& hold);
                void measureRootHitRecovery(RagdollCore::RootHitRecovery& in);
        // What the body steps between the hit recovery and the strength, then
        // the strength's terms as they stand.
                void measureRootStrength(const RagdollCore::RootRetake& retake, float duration,
            RagdollCore::RootStrengthInput& in, RagdollCore::RootStrengthState& state);
                void rootStrengthDecided(const RagdollCore::RootStrength& root, const RagdollCore::RootStrengthState& rootState,
            bool recoveryOwns, float duration);
                void rootToppleDecided(const RagdollCore::ToppleEvents& events, const RagdollCore::RootHoldState& topple);
        // The unheld topple (ragdollcore lifecycle.hpp; the 11-24 rigid fall:
        // a guard rebuilt 0.7 s earlier went over stiff with its root let go,
        // and the topple rule, which reads only a held root, never saw it).
        // And the rebuild watch: RAGDOLL_REBUILD_WATCH, once per rebuilt body,
        // on the first of its root let go, its mode leaving Standing/Bracing,
        // its torso past 0.7 or `mRebuildWatch` seconds quiet, with the
        // hold's state - so the next play log names what a fresh body did.
        float mUnheldTippedFor = 0.0f;
        float mRebuildWatch = 0.0f; // seconds a rebuilt body is watched (set by the rebuild)
        float mRebuildAge = 0.0f;
        float mRebuildWaited = 0.0f; // seconds a wanted rig rebuild has been deferred (K2_REBUILD_QUIET)
        RagdollCore::RebuildWaitState mRebuildWait; // the same, from the first deferral (K2_REBUILD_WAIT_FIX)
        // Paralyze as a stiff fall (ragdollcore lifecycle, item 3; user
        // request 11-24): while the effect lasts the body falls as a statue -
        // the fall decided at once (the root lets go), the motors hold the
        // pose it had (physicssystem's actuation), no catch, no protection,
        // no get-up. When it ends the fallen and get-up path takes over.
        RagdollCore::ParalyzeStiffState mParalyzeState;
        RagdollCore::RagdollPose mParalyzePose;
        bool mParalyzePushPending = false;
        int mBuildWatchSteps = 0; // RAGDOLL_BUILD_WATCH lines written for this body
        // A powered, living body whose controller has not spoken (play 11-25
        // 08:54: Vodunius Nuccius lay limp for a minute while his AI walked
        // the capsule 740 u away; one build in about ninety began so, with
        // RAGDOLL_BUILD_WATCH mode=-1 and the root given to the physics at
        // its second step). OPENMW_RAGDOLL_CONTROLLER_SILENT =
        // "log steps, rebuild steps, rebuilds at most" (10, 30, 3; 0 = as
        // before): after the first, one RAGDOLL_CONTROLLER_SILENT line says
        // which way out the observation took; after the second the body is
        // built again (physicssystem), at most that many times an actor.
        // A fourth field is for trying this out: each body's axes fail that
        // many times before they may succeed (0 in play).
                static const std::array<float, 4>& controllerSilentSettings();
        const char* mObservationExit = "not_called"; // the observation's last early way out; null = it ran
        int mControllerSilentSteps = 0;
        int mObservationTestFails = 0;
        bool mControllerSilentRebuild = false; // asks physicssystem for a new body
        bool mRecoveryFromParalysis = false; // the last fall was a paralysis; its get-ups are no refalls
        bool mParalysisGetUpSeen = false;
        // Only a powered body is held stiff: one unpowered meanwhile (a test
        // disabling it, a failed control) is not driven by a stale state.
                bool paralyzeStiff() const;
                void stepParalyze(float dt);
                void stepLifecycleWatch(float dt);
        // ---- Where the held root goes (ragdollcore rootstep.hpp, stepRootTarget) ----
        // The rules' settings, each from its own tunable (roottarget.hpp says
        // what each rule is for).
                static RagdollCore::RootTargetSettings rootTargetSettings();
        // OPENMW_RAGDOLL_ROOT_TRACE: the player's root target, 4000 rows.
                void traceRootTarget([[maybe_unused]] JPH::RVec3Arg actorPosition, [[maybe_unused]] JPH::Vec3Arg localOffset,
            [[maybe_unused]] JPH::RVec3Arg groundedTarget);
        // The soft root's jump window, the ledge landing, the body launch and
        // the touchdown (stepRootTarget's stage 6).
                void stepRootJump(float duration);

        // The feet's grip against the floor (ragdollcore rootstep.hpp
        // stepFootGrip): the settings as this actor has them.
        // RAGDOLL_BODY_BLOCKED and RAGDOLL_CAPSULE_JUMP (round 2 item C, 11-24):
        // guards against a post, a rope fence and the silt strider's stairs
        // "vibrating like crazy" and "straight up teleporting", with nothing in
        // the log. BODY_BLOCKED: travel is asked and the pelvis does not follow
        // it for a moment (once a second at most): the asked speed, the
        // capsule's and the pelvis's speed along it, the pelvis off the root
        // target, the root's yield, the side contacts (normal within 60 deg of
        // horizontal; static or actor is not known here), whether the capsule
        // is held up too, and who leads. CAPSULE_JUMP: the capsule or the root
        // target moved more than a body width in one step (4 a second at most).
        // OPENMW_RAGDOLL_BODY_BLOCKED_LOG = "speed u/s, share, seconds, jump u,
        // against capsule" (speed 0 = off; "60,0.4,0.25,40,0" = the record as
        // it was: R3 Movement 11-25 judges it against the capsule's own travel,
        // 0.4 s, ragdollcore roottarget.hpp judgeBodyBlocked, and adds the
        // root's applied horizontal hold, catch-up, saturation and stride).
        struct BodyBlockedTrace
        {
            RagdollCore::BodyBlockedState mState;
            float mJumpSince = 1e9f;
            std::optional<JPH::RVec3> mPelvis;
            std::optional<JPH::RVec3> mTarget;
            JPH::Vec3 mPelvisVelocity = JPH::Vec3::sZero();
        };
        BodyBlockedTrace mBodyBlocked;
                void traceBodyBlocked(JPH::RVec3Arg actor, float dt);

        // RAGDOLL_WALK_LEAN (R3 Movement, 11-25; ragdollcore uprightholder.hpp
        // judgeWalkLean): a body on its feet leaning while it walks, with the
        // root's terms, so a play log says how often and how far.
        // OPENMW_RAGDOLL_WALK_LEAN_LOG = "degrees, seconds, speed" (0 = off).
        RagdollCore::WalkLeanState mWalkLean;
                void traceWalkLean(float dt);

                RagdollCore::FootGripStepSettings footGripStepSettings();

                void updateKinematicRoot(const RagdollCore::ActiveControllerProfile& profile, float duration,
            const JPH::PhysicsSystem& physics);
        std::vector<RagdollCore::GroundContact> mObservedGroundContacts;
        RagdollCore::RagdollPose mAdaptedMotorTargetPose;
        RagdollCore::RagdollPose mManualMotorPose;
        std::uint64_t mManualMotorPoseTick = 0;
        bool mManualMotorPoseApplied = false;
        std::vector<std::size_t> mManualDisabledMotors;
        bool mAdaptedMotorTargetCaptured = false;
        bool mJointSupportControlApplied = false;
        bool mJointSupportContact = false;
        float mJointSupportMotorUtilization = 0;
        float mJointMotorPeakUtilization = 0;
        // Per body, the last solved step's parent-joint motor utilization.
        std::vector<float> mJointMotorUtilizations;
        std::optional<RagdollCore::JointSupportOutput> mJointSupportControllerOutput;
        // Retain the first rejected operation until the existing safe rollback.
        // A zero line with failed synchronization identifies a render-path failure.
        std::uint_least32_t mPoweredControlFailureLine = 0;
                void failPoweredControl(std::uint_least32_t failureLine);
        bool mRecoveryRequested = false;
        bool mRecoveryInterrupted = false;
        bool mRecoveryAnimationStarted = false;
        bool mRecoveryAnimationFinished = false;
        bool mLastRecoveryAnimationFinishedInput = false;
        bool mRecoveryHandoverPending = false;
        std::optional<std::size_t> mLeftFootBodyIndex;
        std::optional<std::size_t> mRightFootBodyIndex;
        std::optional<std::size_t> mPelvisBodyIndex;
        std::optional<std::size_t> mTorsoBodyIndex;
        // Swing rig v2 pose synthesis: the spine bodies pelvis-up, and every
        // body carried by the chest (true = keeps its own orientation: the
        // neck and head stay on the target while the shoulders turn).
        std::vector<std::size_t> mSpineBodyIndices;
        std::vector<std::pair<std::size_t, bool>> mChestCarried;
        std::optional<std::size_t> mHeadBodyIndex;
        std::optional<RagdollLegChain> mLeftLeg;
        std::optional<RagdollLegChain> mRightLeg;
        std::optional<RagdollArmChain> mLeftArm;
        std::optional<RagdollArmChain> mRightArm;
        std::optional<RagdollArmRequest> mLeftArmTarget;
        std::optional<RagdollArmRequest> mRightArmTarget;

        // Animation feed-forward for the strike arms. The sampled pose only
        // changes when the render frame advances, so each body keeps the last
        // target rotation it saw, the time since it changed, and the world
        // angular velocity that change implied; the velocity is held while
        // the pose is unchanged and dropped once it has been stale for long.
        struct AnimationVelocitySample
        {
            JPH::Quat mRotation = JPH::Quat::sIdentity();
            JPH::Vec3 mAngularVelocity = JPH::Vec3::sZero();
            float mAge = 0.0f;
            // How long the pose took to change last time: the render interval.
            float mInterval = 0.0f;
            bool mSeeded = false;
        };
        std::unordered_map<std::size_t, AnimationVelocitySample> mAnimationVelocity;
        // The same sampling for the legs on the kinematic-root route. Kept
        // apart from the strike arms: those samples are dropped whenever no
        // strike is running, the legs follow the clip all the time.
        std::unordered_map<std::size_t, AnimationVelocitySample> mLegAnimationVelocity;

        // holdIntervals > 0: an unchanged pose keeps its velocity for that many
        // of its own update intervals instead of a fixed 0.1 s. At matching
        // render and physics rates 0.1 s is six steps of commanding a target
        // that has already stopped: measured on a longsword tap, the hand ran
        // 20 units past the end of the release and then 14 units inside the
        // animation's return toward the chest, with no motor saturated.
                static JPH::Vec3 sampleAngularVelocity(
            AnimationVelocitySample& sample, JPH::QuatArg rotation, float duration, float holdIntervals = 0.0f);

                std::optional<JPH::Vec3> animationAngularVelocity(std::size_t body, float duration,
            const RagdollCore::RagdollPose* finalPose = nullptr);


        // ==== armdrive ====
// PassiveRagdollEntry, part 9 of 12: leg feed-forward, the arms' and weapon's drive, fists and hand drive.
        // Leg feed-forward on the kinematic-root route. A position motor is a
        // damped spring toward a target that is assumed to stand still, so
        // behind a moving target it trails by about 2 * damping / frequency
        // of the target's speed: with the authored 8 Hz legs a swinging thigh
        // ran 12-13 degrees late and the foot 10-16 units behind its clip
        // (2026-09-18), landed short and scuffed. Feeding each joint the
        // clip's own relative angular velocity makes the damping act on the
        // tracking error instead of on the motion itself.
        //
        // The velocities are sampled in model space: the clip pose changes
        // once per render frame while the actor can turn on every fixed
        // step, and world-space sampling would book that turn as joint
        // motion and then divide a whole frame's pose change by one step.
                void applyLegFeedForward(float duration);

        // Bare-fist cut-wheel punches: feed the solved IK drivePose's model-space
        // joint angular velocities into both arms' shoulder, elbow, and wrist
        // motors so fast jabs, crosses, hooks, and uppercuts snap cleanly through
        // full reach instead of getting braked to ~50% travel by zero-velocity
        // position motor damping.
                void applyFistArmFeedForward(float duration, const RagdollCore::RagdollPose& drivePose);

        // While an AI strike follows the attack animation, feed the animation's
        // joint angular velocities into the strike arms' position motors, so
        // their damping tracks the moving target instead of braking the arm
        // toward rest every step (driveToPoseUsingMotors zeroes the target
        // velocity). The clavicle keeps its authored drive.
                void applyStrikeArmFeedForward(float duration, const RagdollCore::RagdollPose* finalPose = nullptr);

        // How the arms chase the player's native attack animation. The held
        // swing profile is sized for a mouse-dragged hand; an attack clip asks
        // for several times that hand speed over a few steps, so it gets its
        // own torque budget and spring for exactly as long as the clip runs.
        struct NativeAttackDrive
        {
            // Measured on a claymore tap (animation hand 440-1100 units/s):
            // the held-swing values (1, 35 Hz, 2.4, no feed-forward) peak the
            // hand at 300-380 units/s and the tip near 1100-1350, a shove;
            // these peak the hand at 530-600 and the tip near 1850. The
            // feed-forward and the lighter damping carry most of it: the
            // position motor otherwise brakes the arm toward rest each step.
            float mTorqueScale = 4.0f; // multiplies the swing profile's scale
            float mFrequency = 60.0f;
            float mDamping = 1.0f;
            bool mFeedForward = true;
            bool mStrengthenFrame = true;
        };
                static const NativeAttackDrive& nativeAttackDrive();
        // Off. Giving the support or guard arm's clavicle the swing budget
        // looked right while the weapon was still jammed (the clavicle sat
        // saturated), but once the arms worked it threw the trunk about: a
        // staff tap read 140-180 units/s of body speed and tipped the
        // controller into bracing, and taps were slower with it (warhammer
        // hand 352 against 508 units/s without). Kept as a dev switch.
                static bool supportFrameStrengthened();
        // On by default; OPENMW_RAGDOLL_SWING_WRIST=aim restores the old
        // aim-at-crosshair wrist target for A/B runs.
        // Squared hand error bought per squared unit of elbow travel: a
        // half-turn roll moves the elbow about 14 units, which must buy about
        // 7 units of reach before the solver takes it.
        static constexpr float sArmRollContinuityWeight = 0.25f;
        // A 90-degree forearm spin about a straight arm (1 - cos 45 = 0.29)
        // must likewise buy about 5 units of reach.
        static constexpr float sArmTwistContinuityWeight = 80.0f;
        // Anchor that twist to the measured forearm while dragging (see
        // ArmTargetInput). Measured 2026-09-22: fixes the flipped dagger drag
        // but made quick attacks jumpier, so clicks keep command continuity.
        static constexpr bool sArmTwistFollowsMeasured = true;
        // Price of the elbow's roll away from its preferred pole once the arm
        // is not in a held drag (see ArmTargetInput::mBendPreferenceWeight):
        // 1.0 against the 0.25 continuity price moves a 10-unit elbow radius
        // back by roughly a fifth of a unit a step.
        static constexpr float sArmReleasedBendWeight = 1.0f;
        // PLAY-04 weapon weight. Scale of the feed-forward torque that
        // carries the held weapon's weight through the swinging arm(s);
        // OPENMW_RAGDOLL_WEAPON_WEIGHT_COMP=0 disables it for A/B runs.
        // Fraction of the weapon arm's reach a two-handed drag may use, so
        // the support grip stays inside the other arm's reach.
        // OPENMW_RAGDOLL_TWO_HAND_REACH=1 restores the full reach for A/B.
        // Degrees above forward for a two-handed drag's guard wrist;
        // OPENMW_RAGDOLL_TWO_HAND_GUARD=-1 keeps the stance's own wrist angle.
                static float twoHandedGuardPitch();

                static float twoHandedReachFraction();

                static float weaponWeightCompensation();

        // The 2026-09-22 manual trace showed heavy weapons held at the stance's
        // shoulder rest while dragging: the command pointed the blade forward,
        // the physical blade stayed 110-150 degrees back, and the carrying
        // wrist used 1-20% of its torque. Jolt sizes each motor spring for its
        // own body pair, so the weapon's weight is carried by position error
        // alone. Add that weight as a load torque about each joint of the
        // swinging arm (split between both arms for a two-handed grip), after
        // the pose drive and any other load route. A rejected torque (the
        // joint already carries one this step) leaves the pose drive intact.
                void applyWeaponWeightCompensation(float duration);

        // PLAY-04 spec v0.2 weapon drive. The arm motors are springs sized for
        // their own body pair; a carried claymore divides their stiffness by
        // the carried inertia, and in the native gate suite the physical tip
        // trailed the commanded one by 40-150 units while the wrists sat
        // 26-60 degrees past their limits under the load. The weapon body is
        // now also pulled toward the pose the arm command implies (the
        // commanded weapon hand plus the grip offset) by a critically damped
        // wrench with gravity compensation, bounded so a wall, the floor or a
        // body still stops it. The root is kinematic while this runs: it is
        // the reaction body, and the ground carries what reaches it.
        // OPENMW_RAGDOLL_WEAPON_DRIVE: frequency in Hz (default 8), 0 = off;
        // _ACCEL maximum linear acceleration in g, _ALPHA maximum angular
        // acceleration in rad/s^2.
        // The low stance (aim item 2): its lowest aim (radians below level, at
        // most 1.3), the stance knee bend (degrees; the root also drops 0.3
        // units a degree) and the trunk's extra bend (radians) at the lowest
        // aim, and the aim below level where it begins.
        // OPENMW_RAGDOLL_HSC_LOW = "lowest aim, knee, bend, begins" (0 = off:
        // the aim stops 0.6 below level).
        // Feints (C3, build 59 bookmark 3: "for feints, player should have to
        // do the cutting motion then yank it back"): a cut dragged back into
        // its chamber costs `fatigue`; an NPC's block holds the line it was
        // raised against (no tracking the blade, so a feint draws it); an NPC
        // feints at `npc` chance at weapon skill 100 (by skill below),
        // pulling its cut back a third of the way and cutting on another line.
        // OPENMW_RAGDOLL_FEINT = "fatigue, npc chance" (0 = off).
        // Fists from the body (stage 5; punch biomechanics:
        // rear-leg drive and trunk turn carry about 75% of a measured punch,
        // the arm about 24%): a clip punch turns the hips and trunk into it -
        // the wind-up draws the punching shoulder back by a third of
        // `twist`, the release drives it `twist` past square - and shifts
        // the weight `forward` units onto the front foot.
        // OPENMW_RAGDOLL_FIST_POWER = "twist degrees, forward units" (0 = off).
                static const std::array<float, 2>& fistPowerSettings();
        float mFistTwist = 0.0f; // the clip punch's trunk turn (radians, + = right shoulder back)
        bool mFistDriving = false; // a clip punch's release: the weight goes forward
                static const std::array<float, 2>& feintSettings();
                static const std::array<float, 4>& hscLowStance();
                static float weaponDriveSetting(const char* name, float fallback);
                static float weaponDriveFrequency();
        struct BodyDriveHistory
        {
            std::optional<JPH::RVec3> mTarget;
            std::optional<JPH::Quat> mRotation;
        };
        // Who holds each arm this step (consolidation, 2026-10-03): every
        // writer of an arm request claims its arm here, so ownership is one
        // record (telemetry, tests) and a change of owner is seen in one
        // place, where the new target eases in from the old one
        // (applyArmTargets) instead of snapping.
        // The body arbiter (roadmap 2026-10-04, item 6) extends that record to
        // the whole body: legs (gait or balance), trunk, head and both arms
        // each have one owner a step, and the trunk's hand-over eases like the
        // arms' (applySwingBodyPose). Behaviours stay modular; the record is
        // where they meet.
        enum class ArmOwner
        {
            None,
            HandControl,
            Tip,
            NativeClip,
            FreeDrag,
            Support,
            Guard,
            Rest,
            Brace,
            Animation,
            Footfall,
            Balance,
            Reaction,
            Handoff
        };
        using BodyOwner = ArmOwner;
        enum BodyChannel : std::size_t { ChannelLegs, ChannelTrunk, ChannelHead, ChannelLeftArm, ChannelRightArm, ChannelCount };
        std::array<BodyOwner, ChannelCount> mBodyOwner{};
                bool armOverlayFree(std::size_t side) const;
                void claimBody(BodyChannel channel, BodyOwner owner);
                static const char* armOwnerName(ArmOwner owner);
        std::array<ArmOwner, 2> mArmOwner{ ArmOwner::None, ArmOwner::None }; // [0] left, [1] right
        struct ArmHandoff
        {
            ArmOwner mOwner = ArmOwner::None; // the owner applied last
            std::optional<JPH::RVec3> mTarget, mFrom; // last applied target; where an easing began
            std::optional<JPH::Quat> mRotation, mFromRotation;
            float mElapsed = 0.0f, mDuration = 0.2f;
        };
        std::array<ArmHandoff, 2> mArmHandoff;
        // The single motor layer for the arms (the body arbiter, 2026-10-04):
        // the controllers ask for an arm's swing motors (requestArmMotors) and
        // the layer sets them once a step (flushArmMotors, before the weapon
        // hold and the reactions, which adjust what it set). Sixteen places
        // used to write the motors directly, the last one winning; the last
        // request still wins, now in one place. OPENMW_RAGDOLL_MOTOR_LAYER=0 =
        // written at once.
        struct ArmMotorRequest
        {
            const RagdollCore::RagdollProfile* mProfile = nullptr;
            RagdollCore::WeaponSwingProfile mSwing;
            bool mSwinging = false, mStrengthen = false;
        };
        std::array<std::optional<ArmMotorRequest>, 2> mArmMotorRequests;
                void requestArmMotors(const RagdollCore::RagdollProfile& profile, const RagdollArmChain& arm,
            const RagdollCore::WeaponSwingProfile& swing, bool swinging, bool strengthen = false);
        const RagdollCore::RagdollProfile* mMotorLayerProfile = nullptr;
        bool mHeadHoldRaised = false;
                void flushArmMotors();
        // Balance V3 stage 2 (controller-map (d), conflicts 1-3; hit-reactions-causes 2):
        // one owner per arm per step, by priority. beginArmClaims runs before the
        // step's first claim (physicssystem.cpp, before stepReactionExtras): it keeps
        // the owner each arm ended the last step with (mArmOwnerLast) and clears both,
        // so the owner is this step's claim, not the last claimant ever. claimArm then
        // refuses a lower-priority claim over one made this step. The layers on top
        // ask armUse for their weight (one table, ragdollcore armarbiter).
        // At stage >= 1 RAGDOLL_ARM_OWNER logs an arm's owner when it changes and has
        // held 0.1 s (at most 60 lines a minute an actor).
        std::array<ArmOwner, 2> mArmOwnerLast{ ArmOwner::None, ArmOwner::None };
        RagdollCore::ArmOwnerTrace mArmOwnerTrace{ static_cast<int>(ArmOwner::None) };
                void beginArmClaims(float dt);
                static RagdollCore::ArmClaim armClaimOf(ArmOwner owner);
        // Stage 2: who holds the arm now - this step's claim, else (before any claim
        // this step reached it: the wound hand runs first, the slope and fall hands
        // before the guard) the owner it ended the last step with. One step old at
        // most, never the last claimant ever.
                ArmOwner armHolder(std::size_t side) const;
        // A weapon drawn in this hand (the right; Morrowind's left carries a shield).
                bool armWeaponInHand(std::size_t side) const;
                bool armShieldOn(std::size_t side) const;
        // Stage 2: the weight `use` may add to this arm (armarbiter's table).
                float armUse(RagdollCore::ArmUse use, std::size_t side, bool shield) const;
        // Stage 2: true when a claim of `owner` on this arm would be refused (a
        // higher-priority claim holds it this step). Lets a claimer that writes the
        // shared request before claiming stand aside first.
                bool armOutranked(std::size_t side, ArmOwner owner) const;
                void claimArm(const RagdollArmRequest& request, ArmOwner owner);

        // RXN-02 M1: the claims become leases. A channel has one claim lease
        // at a time, held a few steps past the last claim; the leases of
        // reactions, balance and protection sit above or beside it. A new
        // owner's claim releases the old one, which fades out over the
        // channel's hand-over time while the new one fades in (the composer
        // blends the old owner's last layer out); 0 = at once (the default,
        // today's hand-overs: the arms and trunk ease their own targets).
                static RagdollCore::BodyOwner leaseOwnerFor(ArmOwner owner);
        std::array<RagdollCore::LeaseId, RagdollCore::sBodyChannelCount> mClaimLeases{};
        std::array<std::optional<RagdollCore::BodyOwner>, RagdollCore::sBodyChannelCount> mClaimOwners{};
        // The leases always run (M8 10-07: V2 is the only reaction path).
        static constexpr bool leasesOn() { return true; }
        // Hand-over seconds per channel group (OPENMW_RAGDOLL_LEASE_FADE =
        // "legs,trunk,head,arms"; 0 = at once).
                static float leaseFade(RagdollCore::BodyChannel channel);
                void claimLease(RagdollCore::BodyChannel channel, ArmOwner owner);
                std::optional<RagdollCore::BodyOwner> claimedOwner(RagdollCore::BodyChannel channel) const;

        // M1 proper (item 2, 10-11): the leases compose the drive pose. The
        // pose writers still run in their order on the pose so far (they
        // build on one another), bracketed by gateBegin/gateEnd, which record
        // what each changed under its owner; composeEnd rebuilds every body
        // from the step's base with its channel's layers in lease priority
        // order (RagdollCore::PoseComposer). Writers in priority order with
        // claims only and no fades compose to the sequential pose exactly; a
        // lower-priority writer running late no longer wins, and released
        // owners fade out (LEASE_FADE). OPENMW_RAGDOLL_COMPOSER=0 keeps the
        // sequential pose (the record still runs, for the trace).
        RagdollCore::PoseComposer mComposer;
        std::vector<std::optional<RagdollCore::BodyChannel>> mComposerChannels;
        RagdollCore::PoseComposer::Result mComposerTotals;
        std::uint64_t mComposerSteps = 0;
        std::map<std::tuple<int, int, int>, std::uint64_t> mComposerInversions; // channel, sequential, composed
        std::uint64_t mGateBlocked = 0; // bodies the composition moved off the sequential pose
                static bool composerEnabled();
                void composeBegin(const RagdollCore::RagdollPose& pose);
                void composeEnd(RagdollCore::RagdollPose& pose);
                void gateBegin(const RagdollCore::RagdollPose& pose);
        // `owner` empty: the writer acts for whoever claims each channel.
        // Reaction writes are offsets (the reflex, the counterbalance).
                void gateEnd(RagdollCore::RagdollPose& pose, std::optional<RagdollCore::BodyOwner> owner);
        // [0] weapon, [1] left hand, [2] right hand (fists), [3] support hand.
        std::array<BodyDriveHistory, 4> mBodyDriveHistory;
        bool mWeaponDriveActive = false;
        std::string mLoggedInertiaWeapon;
        // NPCs held like the player (user 10-07 on build 68: "their weapon
        // still bounces too much and detaches from their left hand, whats the
        // difference between NPCs and the player model?"): on the attack wheel
        // (HSC_NPC, build 57) an NPC had no weapon drive (it was the player's
        // and the tip controller's), no left-hand grip on a two-hander
        // (NPC_SUPPORT off since ARMS-01 on the tip controller) and no
        // two-handed reach fit - its weapon hung on the arm joints and its left
        // hand floated. OPENMW_RAGDOLL_NPC_PARITY=1 gives NPCs all three.
                static bool npcParity();
                bool heldLikePlayer() const;
                bool weaponDriveEligible() const;
                bool fistDriveEligible() const;
        // One critically damped wrench toward a commanded body pose. `across`
        // and `along` are the body's inertia across and about `localAxis`.
        // Weapon momentum mode (roadmap step 4, opt-in): the blade's turn is
        // limited by what a wrist and grip can put into it - a torque over
        // the weapon's inertia about the hand - instead of one angular
        // acceleration for every weapon. A heavy blade then lags the mouse,
        // carries through past it and takes longer to stop; a dagger snaps.
        // OPENMW_RAGDOLL_WEAPON_MOMENTUM = torque as a multiple of the one
        // that gives an iron longsword today's 400 rad/s^2 (0 = off; 1 keeps
        // the longsword, slows the claymore and warhammer, frees the dagger
        // up to 2x).
                static float weaponMomentum();
        // Iron longsword (weight 20, carried 1.6 kg): its inertia about the
        // hand (RAGDOLL_WEAPON_INERTIA), kg units^2.
        static constexpr float sLongswordGripInertia = 1886.0f;
                bool driveBodyToward(const RagdollCore::RagdollTelemetry& telemetry, std::size_t index, JPH::RVec3Arg target,
            JPH::QuatArg targetRotation, BodyDriveHistory& history, JPH::Vec3Arg localAxis, float across, float along,
            float duration, float gripInertia = 0.0f);
        // Swing rig v2: the wrench a body needs, produced by the joints between
        // it and the torso instead of pushed on from outside. Each joint j
        // carries tau_j = (c - p_j) x F + T (c the body's centre of mass, p_j
        // the joint anchor) as an equal and opposite torque pair on its child
        // and parent, as a muscle would. In statics the chain then delivers F
        // and T at the body. The spine joints carry it too (the trunk braces
        // the swing): ending the chain at the torso let the reaction turn the
        // chest 34-47 degrees off its pose. The reaction ends in the kinematic
        // pelvis, and the ground. A rigidly attached body (the weapon on the
        // hand) is passed through to its first articulated joint.
                bool applyJointChainWrench(const RagdollCore::RagdollTelemetry& telemetry, std::size_t index,
            JPH::Vec3Arg force, JPH::Vec3Arg torque);
        // Posture under the tip controller (spec 9.1, G9): fast swings tilted
        // the torso 15-25 degrees through the arm motors. The trunk is held
        // toward its animation orientation by a bounded, critically damped
        // torque whose reaction, as for the weapon drive, is the kinematic
        // root. OPENMW_RAGDOLL_TORSO_HOLD: frequency in Hz (default 5), 0 off.
                void applyPlayerTorsoHold(const RagdollCore::RagdollTelemetry& telemetry);
        // The weapon drive's hand-over (the body arbiter, 2026-10-04): a drive
        // taking the weapon (a draw) ramps its acceleration in over 0.2 s, and
        // one letting go (a sheathe) fades the weapon's weight support out
        // over 0.2 s. Cut in one step, the claymore's hand jumped 1.55 at the
        // sheathe and the staff's 2.3-2.9 at the draw against a run p99 of
        // 1.4-1.6 (HANDOFF-01). OPENMW_RAGDOLL_WEAPON_DRIVE_RAMP=0 = off.
        float mWeaponDriveRamp = 0.0f;
        // KINETIC-2 phase 1, order step 4 (K2-WEAPON-phase1.md, "Hand drive
        // bench"): the weapon carried by the arm's own joints instead of the
        // spring that pulls the weapon body from outside. The grip goes to the
        // wheel's target by joint torques at the shoulder and elbow (their
        // motors let go), gravity on the arm and weapon cancelled joint by
        // joint, the elbow led toward the key's pole; the blade turned by the
        // wrist's own motor to the wheel's rotation (the nearer of its two
        // edges). Each torque a pair on the joint's two bodies: nothing from
        // outside. K2_HAND_DRIVE (settled, was a switch): 0 = the old
        // spring; above 0 = on, the arm joints' strength x that (1 = the
        // profile's, with the weapon's holding allowance). Only where the
        // wheel runs through the KINETIC-2 planner (K2_WEAPON) and a weapon
        // is held.
                static float k2HandDriveScale();
        // K2_EDGE_BITE (settled, was a switch): edge lead share,
        // armour stick seconds (contactoutcome, wound).
                static const std::array<float, 2>& k2EdgeBite();
        // OPENMW_RAGDOLL_K2_POINT_LEAD (registry, experiment): a thrusting
        // spear point's lead share and where its tip zone starts (wound).
                static const std::array<float, 2>& k2PointLead();
        // OPENMW_RAGDOLL_K2_FIST_STEER (registry, experiment): FIST-06's
        // steered fists - on, the mouse counts to the full wind-up, and
        // mode 4's swing (counts against the draw within 0.1 s; 0 = a wound
        // fist is thrown by letting go only).
                static const std::array<float, 4>& k2FistSteer();
        // OPENMW_RAGDOLL_K2_FIST_DRIVE (registry, experiment): a punching
        // fist's drive - Hz and the acceleration cap in g; 0 = the hands'.
                static const std::array<float, 2>& k2FistDrive();
        // OPENMW_RAGDOLL_K2_FIST_STANCE (registry, experiment): the fists'
        // stance on the move - the shoulders' line from square to the view
        // (degrees, negative = the left shoulder forward), the turn's share,
        // the share of the clip's side tilt taken out.
                static const std::array<float, 3>& k2FistStance();
        float mFistStanceBlend = 0.0f; // 0..1, eased in with the fists up
        float mWeaponStanceBlend = 0.0f; // 0..1, eased in for melee guard blading
        float mFistStanceTrim = 0.0f;
        std::uint64_t mFistStanceStep = 0;
        bool mFistHeldNow = false; // a fist is held charging this step
        // K2_FIST_CHARGE (settled, was a switch): a charged
        // fist's further draw (u), the trunk's coil (rad), and whether the
        // charge is the blow's strength.
                static const std::array<float, 3>& k2FistCharge();
        // The charge of each fist's last punch (left, right), 0..1.
        std::array<float, 2> mFistPower{ 0.0f, 0.0f };
        // Strength carried by this hand's punch (charge / combo finisher, 0..1).
                float fistStrikeStrength(std::uint32_t bodyIdentity) const;
        // OPENMW_RAGDOLL_K2_FIST_STEP (registry, experiment): the furthest a
        // punch's lunge carries the hips (u) and the chests' distance it
        // lunges to (u); the first 0 = off.
                static const std::array<float, 2>& k2FistStep();
        // OPENMW_RAGDOLL_NPC_FISTS (registry) = "jab, step" (R3 Fists 11-25):
        // an unarmed NPC throws FIST-02's jab-cross alternation and lunges
        // (K2_FIST_STEP) at a foe out of reach, as the player does. Unarmed
        // NPCs threw every punch with the right hand and never stepped in.
        // 0,0 = today (RagdollCore::NpcFistSettings).
                static const RagdollCore::NpcFistSettings& npcFists();
        // OPENMW_RAGDOLL_FIST_STEP_STEADY (registry): 1 = no K2_FIST_STEP lunge
        // while staggering or stunned (RagdollCore::fistLungeGap); 0 = as before.
                static bool fistStepSteady();
        // OPENMW_RAGDOLL_FIST_THROUGH (registry): the share of its chord a hook or
        // uppercut aims through its end (RagdollCore::fistLinePunchPose); 0 = today.
                static float fistThrough();
        // The step in: a punch is lunging at its foe, and the gap it began with (u).
        bool mFistStepping = false;
        float mFistStepGap = 0.0f;
        // K2_FIST_TRUE (settled, was a switch): reach (of the
        // arm's length), the strike's hold and return (s), the strike's time
        // (x the short weapons'); reach 0 = off.
                static const std::array<float, 4>& k2FistTrue();
        // The player's bare fists under K2_FIST_TRUE.
                bool fistsTrue() const;
        // K2_FIST_TRUE: a fist's commanded place, kept within the arm's reach
        // of its shoulder.
                JPH::RVec3 fistWithinReach(JPH::RVec3Arg target, const std::optional<RagdollArmChain>& arm) const;
        std::array<float, 2> mFistAimBlend{ 0.0f, 0.0f };
        std::array<float, 2> mFistHudCharge{ -1.0f, -1.0f };
        std::array<RagdollCore::PunchKind, 2> mFistHudKind{};
        bool mFistHudActive = false;
        // FIST-12: a fist is held winding up by the mouse - the reticle shows
        // the weapons' wind-up from its draw (to the right, up; 1 = full).
        bool mFistHudDrag = false;
        std::optional<std::array<float, 2>> mFistHudDraw;

        // One update per hand per step. The target stays on the camera ray
        // through the late strike, then eases back to the authored recovery.
                JPH::RVec3 aimFist(std::size_t side, JPH::RVec3Arg target, float cut, float duration);

        float mFistArmLength = 0.0f; // the arm's reach, units
                static const std::array<float, 3>& k2FistWound();
        // True when `index` is either bare fist actively driving a punch (symmetric!).
                bool fistPunchDriven(std::size_t index) const;
                bool fistRecoverDriven(std::size_t index) const;
        // K2_LEFT_PUNCH (settled, was a switch): the left punch's
        // share of its line's trunk turn, and whether its line follows the view.
                static const std::array<float, 2>& k2LeftPunch();
        // OPENMW_RAGDOLL_K2_WEAPON_PACE (registry, tunable): the weapon's
        // response, the player's and the NPCs'.
                static float k2WeaponResponse(bool player);
        // K2_DRIVE_RESPONSE (registry): a one-handed weapon's hand drive takes
        // the weapon's response (K2_WEAPON_PACE) up to this, the wheel's timing
        // all of it; a two-hander's second hand steadies its own.
                static float k2DriveResponse(bool player, bool oneHanded);
        std::optional<JPH::RVec3> mK2PreviousGrip;
        std::optional<JPH::Quat> mK2PreviousRotation;
        // The hand drive's last wrist torque and assist torque (HSC_TRACE).
        float mK2TraceWristTorque = 0.0f, mK2TraceAssistTorque = 0.0f, mK2TraceWristUtil = 0.0f;
        // The arm joints' strength (their motors' caps with the weapon's
        // allowance), read while the motors still hold it and kept for the
        // weapon: this drive sets the shoulder's and elbow's to 0.
        std::array<float, 3> mK2Strength{};
        std::size_t mK2StrengthWeapon = ~std::size_t(0);
                bool applyK2HandDrive(float duration);

                void applyPlayerWeaponDrive(float duration);
                static bool swingWristFollowsForearm();

        // PLAY-04 weapon roll. The roll of a held weapon about its own long
        // axis used to be integrated from history: a drag turned the edge into
        // every change of mouse direction, the first-person rest kept its own
        // previous roll, and a one-shot opposite-roll test read the current
        // arm. Circles wound the forearm (commanded weapon 84-165 degrees from
        // the first rest 1.4 s after release, native tangle witness), the rest
        // inherited it, and only a redraw read a fresh animation hand. The
        // roll is now a function of the blade direction: the edge lies in the
        // body's sagittal plane, as in a handshake grip. Turning it toward the
        // stroke (OPENMW_RAGDOLL_STROKE_ROLL degrees, default 0) follows the
        // mouse direction, which arrives in bursts: replayed 2026-09-23 drags
        // commanded >20 degree hand jumps on 12-21% of ticks at 45 and on 2%
        // at 0 (axe, claymore, warhammer).
                static float weaponStrokeRollLimit();
        // The edge direction the canonical roll gives a blade pointing along
        // `blade`, before its per-weapon sign. Continuous except for a blade
        // pointing sideways and back.
                static JPH::Vec3 canonicalWeaponEdge(JPH::Vec3Arg blade, JPH::Vec3Arg right, JPH::Vec3Arg up);
        // Which of the two sagittal edges this weapon's hold presents. Read
        // from the authored animation hand; kept while that reading is
        // ambiguous (edge near the lateral axis).
        float mCanonicalEdgeSign = 1.0f;
                void updateCanonicalEdgeSign(const RagdollCore::WeaponStrikeAxes& axes, JPH::Vec3Arg right, JPH::Vec3Arg up);
        // World hand rotation that points the long axis along `direction`
        // with the canonical roll, turned toward `stroke` (a world velocity).
                std::optional<JPH::Quat> canonicalWeaponHandRotation(const RagdollCore::WeaponStrikeAxes& axes,
            JPH::Vec3Arg direction, JPH::Vec3Arg right, JPH::Vec3Arg up, JPH::Vec3Arg stroke) const;
        // Bound how fast a drag may turn the commanded weapon. Mouse input
        // reaches the physics step in bursts (13-18% of ticks empty, p90 about
        // 227 counts), and near the tip-control pivot a small hand move swings
        // the blade direction a long way: the staff replay asked for 29
        // degrees in a tick. OPENMW_RAGDOLL_WRIST_SLEW, degrees per second.
                static float swingHandSlewRate();
        float mSwingHandSlewDuration = 1.0f / 60.0f;
                std::optional<JPH::Quat> slewSwingHandRotation(const std::optional<JPH::Quat>& wanted) const;

                RagdollCore::WeaponSwingProfile nativeAttackSwingProfile(const RagdollCore::WeaponSwingProfile& swing) const;
        // The mouse-driven swing (plan item 2.3d). One per actor rather than
        // one per arm: a body swings a weapon with the hand that holds it.
        // Whether each shoulder is currently opened past its authored cone
        // for a reach. Tracked so it is restored exactly once, when the arm
        // stops reaching, rather than rewritten every step.
        bool mLeftShoulderOpen = false;
        bool mRightShoulderOpen = false;
        RagdollCore::WeaponSwingState mSwing;
        // Monotonic within this actor lifetime. Zero means no swing has begun;
        // the event's active bit separates follow-through from resting contact.
        std::uint64_t mSwingIdentity = 0;
        std::optional<JPH::Vec3> mSwingRestOffset;
        std::optional<float> mWeaponFixtureYaw;
        bool mSwingArmIsRight = true;
        RagdollCore::WeaponSwingInput mSwingInput;
        JPH::Vec3 mSwingRight = JPH::Vec3::sAxisX();
        JPH::Vec3 mSwingForward = JPH::Vec3::sAxisY();
        JPH::Vec3 mSwingUp = JPH::Vec3::sAxisZ();
        bool mSwingInputActive = false;
        bool mSwingMotorsActive = false;
        bool mNativeStrikeInput = false;
        bool mNativeStrikeHeld = false;
        // A press seen by the next physics step even if released in between.
        bool mNativeStrikePressLatch = false;
        // Explicit quick-click tap (< 500 ms undragged) handled directly by WheelPlanner.
        bool mWeaponClickTapLatch = false;
        // The fixed step the arm solve runs at (for per-step elbow limits).
        float mArmStepDuration = 1.0f / 60.0f;
        bool mNativeThrust = false;
        bool mNextPunchRight = false;
        RagdollCore::PunchCycleState mPunchCycle;
        std::optional<JPH::Quat> mSwingHandRotation;
        // Tip control: while a tip-controlled drag is live, the world
        // direction from the chest pivot to the commanded tip.
        std::optional<JPH::Vec3> mTipDirection;
        std::uint64_t mPlayerPressCount = 0;
        float mClickExtensionRemaining = 0;
        bool mPlayerGuardMotors[2] = { false, false };
        unsigned mGuardTraceSteps[2] = { 0, 0 }; // GRIP_LINE_TRACE cadence of RAGDOLL_FP_GUARD
        // The player's reach drive. A mouse has two axes, so the hand used to
        // slide on a frontal plane at whatever depth it had when the attack
        // was pressed: the arm could only straighten by pointing sideways or
        // up, and every attack pivoted around a half-bent elbow. While the
        // attack is held the hand now rides a sphere around the shoulder at a
        // fraction of the arm's reach (the extension), chosen by the attack
        // type, and the sphere's axis points at what the player is aiming at
        // instead of straight ahead of the shoulder. The mouse still draws the
        // stroke across that sphere.
        //  - thrust (moving forward or back, and standing still where the
        //    weapon has no chop): a straight arm, and the hand is drawn onto
        //    the aim axis, so a plain click is a jab or a stab at the target;
        //  - slash and chop: a long arm swept by the mouse.
        // The basis below is the one the stroke is actually drawn in.
        JPH::Vec3 mSwingBasisRight = JPH::Vec3::sAxisX();
        JPH::Vec3 mSwingBasisForward = JPH::Vec3::sAxisY();
        JPH::Vec3 mSwingBasisUp = JPH::Vec3::sAxisZ();
        // Where the crosshair currently asks the weapon to go. It orients the
        // weapon and centres a thrust, but must never rewrite the frozen
        // stroke frame the mouse offset is accumulated in.
        JPH::Vec3 mSwingAimDirection = JPH::Vec3::sAxisY();
        bool mSwingAimValid = false;
        float mSwingExtension = 0.0f;
        std::string mPlayerAttackType;
        // What the player's crosshair rests on, in world space, and the point
        // chosen from it this step (PhysicsSystem::selectPlayerStrikeAim).
        std::optional<JPH::RVec3> mSwingAimRayOrigin;
        JPH::Vec3 mSwingAimRayDirection = JPH::Vec3::sAxisY();
        std::optional<JPH::RVec3> mPlayerStrikeAimPoint;
        std::optional<float> mPlayerStrikeAimDepth;

        // Vanilla picks the attack from the movement keys. The same rule read
        // from the body's own commanded velocity, limited to what the weapon
        // can do (a fist or a dagger has no chop).
                std::string_view choosePlayerAttackType() const;

        // The native attack's animation hand biased toward an aim point,
        // clamped to the arm's reach. Shared by the AI strike and the player's
        // own quick or charged attack so the blow lands where the attack is
        // pointed, not where the clip happens to swing.
                std::optional<JPH::RVec3> strikeAssistTarget(JPH::RVec3Arg aimPoint) const;

        struct TipControlFrame
        {
            JPH::RVec3 mPivot;
            float mScale = 1.0f;
            float mMinimumGrip = 0.0f;
        };

        // Which drags steer the weapon's tip rather than its grip:
        // OPENMW_RAGDOLL_TIP_CONTROL=0 off, 1 (default) two-handed grips,
        // 2 also one-handed long blades.
                static int tipControlMode();

        // For a long weapon the mouse should steer where the blade or head
        // is, not where the hand is: a grip that moves a little near the body
        // swings the tip through a large arc. The pivot is between the
        // shoulders for two hands (the weapon shoulder for one); the tip
        // sphere is the hand gesture sphere scaled by (reach + length) / reach.
        // The weapon's pivot sits this far under the shoulders (units): the
        // grip lies on the pivot-to-tip line, so a shoulder-high pivot put a
        // raised blade's hands at the shoulders or above - a guard with the
        // warhammer over the head, the "wrong and unnatural" arm positions
        // (2026-09-26). The Mixamo great sword guard holds the hands at the
        // waist, 0.75 arm lengths under the shoulders, the blade up from
        // there. OPENMW_RAGDOLL_TIP_PIVOT_DROP.
                static float tipPivotDrop();
                std::optional<TipControlFrame> tipControlFrame(JPH::RVec3Arg weaponShoulder) const;

        // Two-handed drag workspace. A sphere around the weapon shoulder put
        // the support grip at 121-134% of the other arm's reach, and a fixed
        // shrink (TWO_HAND_REACH=0.62) fixed the grip but left about 18 units
        // of side travel. Centre the workspace between the shoulders so the
        // hands cross the body both ways, then pull the target back only by
        // what keeps the support grip inside the other arm's reach, using the
        // measured hand-to-hand offset for where that grip will be.
                void fitTwoHandedWorkspace(JPH::RVec3& target, JPH::RVec3Arg weaponShoulder, bool recentre = true,
            std::optional<JPH::Vec3> predictedGripOffset = std::nullopt);

        // Impact feel (user 2026-09-29: "impacts more beefy... if the opponent
        // is armored, the weapon bounces back"). A clean blow holds this body's
        // weapon still for a moment (hit-stop, the weapon and hand only), then
        // the stored bounce throws it back.
        float mImpactFreeze = 0.0f;
        JPH::Vec3 mImpactBounce = JPH::Vec3::sZero();
        float mImpactHardness = 0.0f;
        // The weapon and hand's motion when the hit-stop began: a blow with
        // nothing to bounce off (flesh, cloth) carries on through with part
        // of it afterwards instead of stopping dead.
        bool mImpactHeld = false;
        std::array<JPH::Vec3, 4> mImpactMotion{};
        std::uint64_t mImpactCount = 0;
        // DUEL-AI-01 stage 1: what an opponent can see of this body's weapon -
        // how fast its tip (or the striking hand) moves, since when it has
        // been slow, and since its last bounce or clash.
        float mDuelTipSpeed = 0.0f;
        JPH::Vec3 mDuelBladeVelocity = JPH::Vec3::sZero(); // the weapon body's (or hand's), u/s
        float mDuelSinceFast = 1.0e9f;
        float mDuelSinceImpact = 1.0e9f;
        float mAiSinceParryWon = 1.0e9f; // AI-02 item 5: since this body's last parry won (knockaway)
        // The weapon's tip (hand + blade axis x reach) and its velocity,
        // differenced per frame (u/s): the timed parry reads the arrival from
        // it - the weapon body's linear velocity misses the swing's rotation.
        std::optional<JPH::RVec3> mDuelTipPoint;
        JPH::Vec3 mDuelTipVelocity = JPH::Vec3::sZero();
        float mRiposteGranted = 0.0f; // the AI decided a riposte (requestRagdollAiRiposte), s left
        float mFightThroughGranted = 0.0f; // K2_AI_STAGGER_CUT: the AI swings through a stagger, s left
        // K2_ARM_STRAIN (RagdollCore::ArmStrain): the weapon arm tired by the
        // clashes it parried - a weaker drive and guard, and spent, no guard.
        RagdollCore::ArmStrain mArmStrain;
        RagdollCore::BladeBindState mBladeBind;
                static const RagdollCore::ArmStrainSettings& armStrainSettings();
                float armStrength() const;
                void trackDuelMotion(float duration, JPH::BodyInterface& bodies);
        // Pose map drags (alpha 0.9, user 2026-10-02: drags "don't feel like a
        // smooth combat experience. I shouldn't have to worry about my
        // character's elbow or wrist positions"; "the wind up makes the sword
        // go around the back"). Per weapon class, a grid of upper-body poses
        // by the commanded tip's azimuth and elevation (degrees, actor frame):
        // the guard cells captured from the game where the old solve settles
        // cleanly (POSEMAP-01, tools/body/posemap.py), and authored wind-up
        // cells past the top and the sides (blade back over the head or
        // behind a shoulder, elbows up, chest turned away). A drag blends the
        // grip, blade direction, elbow pole and chest twist of the four
        // nearest cells, so the arms never search for a joint solution and
        // the blade can go round the back. Files: posemap-twohanded.cfg and
        // posemap-onehanded.cfg next to ragdoll.cfg.
        // OPENMW_RAGDOLL_POSE_MAP: on by default (0 = the old tip solve).
        struct PoseMapCell
        {
            float mAz = 0.0f, mEl = 0.0f;
            JPH::Vec3 mGrip = JPH::Vec3::sZero(), mBlade = JPH::Vec3::sAxisZ(), mPole = -JPH::Vec3::sAxisZ();
            float mTwist = 0.0f;
        };
        struct PoseMap
        {
            std::vector<float> mAz, mEl; // sorted grid lines
            std::vector<PoseMapCell> mCells; // mEl.size() x mAz.size(), row-major by elevation
            const PoseMapCell* cellAt(std::size_t a, std::size_t e) const { return &mCells[e * mAz.size() + a]; }
            // Bilinear over the grid (clamped at its edges); directions are
            // blended and renormalised.
            PoseMapCell sample(float az, float el) const
            {
                const auto bracket = [](const std::vector<float>& lines, float value, std::size_t& i, float& t) {
                    value = std::clamp(value, lines.front(), lines.back());
                    i = 0;
                    while (i + 2 < lines.size() && value > lines[i + 1])
                        ++i;
                    const float span = lines.size() > 1 ? lines[i + 1] - lines[i] : 1.0f;
                    t = lines.size() > 1 ? std::clamp((value - lines[i]) / span, 0.0f, 1.0f) : 0.0f;
                };
                std::size_t ai = 0, ei = 0;
                float ta = 0.0f, te = 0.0f;
                bracket(mAz, az, ai, ta);
                bracket(mEl, el, ei, te);
                const std::size_t a1 = std::min(ai + 1, mAz.size() - 1), e1 = std::min(ei + 1, mEl.size() - 1);
                const std::array<std::pair<const PoseMapCell*, float>, 4> corners{ {
                    { cellAt(ai, ei), (1.0f - ta) * (1.0f - te) }, { cellAt(a1, ei), ta * (1.0f - te) },
                    { cellAt(ai, e1), (1.0f - ta) * te }, { cellAt(a1, e1), ta * te } } };
                PoseMapCell result;
                result.mAz = az;
                result.mEl = el;
                result.mBlade = result.mPole = JPH::Vec3::sZero();
                for (const auto& [cell, weight] : corners)
                {
                    result.mGrip += cell->mGrip * weight;
                    result.mBlade += cell->mBlade * weight;
                    result.mPole += cell->mPole * weight;
                    result.mTwist += cell->mTwist * weight;
                }
                result.mBlade = result.mBlade.NormalizedOr(JPH::Vec3::sAxisZ());
                result.mPole = result.mPole.NormalizedOr(-JPH::Vec3::sAxisZ());
                return result;
            }
        };
                static std::optional<PoseMap> loadPoseMap(const std::string& name);
                static bool poseMapEnabled();
        // The map for the weapon in hand, or none (bare hands, daggers,
        // spears and staves keep the old solve for now).
                const PoseMap* activePoseMap(bool bare) const;
        float mPoseMapBlend = 0.0f; // 0 old solve .. 1 the map (eases over 0.15 s)
        // Hilt control (OPENMW_RAGDOLL_HILT, see stepPlayerTipControl): the
        // drag steers the hands' direction from the shoulders with a trackball.
        bool mHiltActive = false;
        float mHiltBlend = 0.0f;
        float mHiltWeight = 0.0f; // the hilt's share of the drive this step
        JPH::Quat mHiltRotation = JPH::Quat::sIdentity(); // body frame: x right, y forward, z up
        JPH::Vec3 mHiltPrevious = JPH::Vec3::sAxisY();
        float mHiltRate = 0.0f; // rad/s of the hands' direction, filtered
        float mHiltReach = 0.0f; // the hands' distance from the pivot, eased
        JPH::Vec3 mHiltStartBlade = JPH::Vec3::sAxisZ(); // body frame, at the drag's start
        float mHiltTravel = 0.0f; // radians the hands turned since the drag began
        JPH::Vec3 mHiltVelocity = JPH::Vec3::sZero(); // of the direction, body frame, filtered

        // Parry knock (user bookmark 20, 2026-10-02: "hitting a weapon should
        // push the character's hand in the attack direction"). The parrying
        // blade's goal is thrown along the attacking blade's travel by
        // `units` and comes back over a recovery that grows as skill falls;
        // the tip controller used to pull the parry straight back to the
        // guard (kicks of 0.3 x the bounce).
        // OPENMW_RAGDOLL_PARRY_KNOCK = "units at the reference kick, recovery s
        // at no skill, reference kick" (0 = off; PARRY-01 kicks run 30-330).
                static const std::array<float, 3>& parryKnockSettings();
        // CLASH-SLIDE (user 11-03 bookmark 5: "unless the player or the enemy
        // were parrying, the blade would provide minimum resistance, instead
        // of bouncing the weapons like a clash"). Blade on blade with no guard
        // held on either side is no clash: the contact has no friction or
        // bounce and the slower blade gives way (onContactSettingsSided), the
        // blades are nudged apart by `deflect` x weapon mass x approach
        // (capped at `cap`), and nothing else happens - no hit-stop, knock,
        // recoil, stagger or block fatigue; the stroke goes on. With a guard
        // held the clash is as before, and the guard's grip and wrist decide
        // how hard: two hands (x1.4), struck near the hilt (down to x0.5 at
        // the tip) and Strength and fatigue (clashArmFactor) against a
        // one-handed fresh average guard struck mid-blade, `grip` = how much
        // that counts (an exponent; the attack's bounce x it, the guard's
        // knock / it, 0.5-1.5).
        // OPENMW_RAGDOLL_CLASH_SLIDE = "on, yield, deflect, cap, grip"
        // (off in the code; play 1,4,0.15,150,1; on 0 = every blade contact
        // clashes, as before).
        struct ClashSlideSettings
        {
            bool mOn = false;
            float mYield = 4.0f, mDeflect = 0.15f, mCap = 150.0f, mGrip = 1.0f;
        };
                static const ClashSlideSettings& clashSlideSettings();
        unsigned mClashSlideCount = 0;

        std::optional<std::size_t> mFistImpactBody;
        float mFistImpactFreeze = 0.0f;
        JPH::Vec3 mFistImpactBounce = JPH::Vec3::sZero();
        bool mFistImpactHeld = false;
        JPH::Vec3 mFistImpactVel = JPH::Vec3::sZero();

                void beginFistImpact(std::size_t handBody, float freeze, JPH::Vec3Arg bounce, float hardness);

                void beginWeaponImpact(float freeze, JPH::Vec3Arg bounce, float hardness,
            std::optional<JPH::RVec3> point = std::nullopt);
        // Once per fixed step, before the drives: hold the weapon and hand
        // still while frozen, then release the bounce and start the recoil.
                static const std::array<float, 2>& weaponTorqueSettings();
        std::optional<JPH::RVec3> mImpactPoint;
        float mImpactTwistYield = 1.0f; // the weapon drive's share after a struck lever (C2)
                void stepWeaponImpact(float duration, JPH::BodyInterface& bodies);
        // Commanded weapon tip position (world), updated by HSC for telemetry/debug queries.
        JPH::RVec3 mTipDesiredTip = JPH::RVec3::sZero();
        struct TipFrame
        {
            JPH::RVec3 mPivot;
            JPH::Vec3 mRight, mForward, mUp;
            JPH::Vec3 direction(float az, float el) const
            {
                return mRight * (std::sin(az) * std::cos(el)) + mForward * (std::cos(az) * std::cos(el))
                    + mUp * std::sin(el);
            }
            std::pair<float, float> angles(JPH::Vec3Arg d) const
            {
                const JPH::Vec3 n = d.NormalizedOr(mForward);
                return { std::atan2(n.Dot(mRight), n.Dot(mForward)),
                    std::asin(std::clamp(n.Dot(mUp), -1.0f, 1.0f)) };
            }
        };
        // Two-handed and spear grips: both hands on the haft.
                bool narrowGrip() const;

        // ==== strikes ====
// PassiveRagdollEntry, part 10 of 12: the tip frame, clashes, grips, half-sword and jabs.
                TipFrame tipFrame() const;
        // Committed strokes since start; the game thread plays one swish per new one.
        // Blade-on-blade and blade-on-shield bounces this body's weapon made.
        unsigned mParryBounceCount = 0;
        unsigned mGlancingBlows = 0;
        unsigned mSelfStaggers = 0; // committed strokes that took the swinger's own balance
        // Death watch: the root body's position when the body died, and the step.
        std::optional<JPH::RVec3> mDeathWatchStart;
        std::uint64_t mDeathWatchStep = 0; // physical blows the hit roll turned aside
        int mDeathDragSteps = 0; // steps left of the corpse's slide drag (DEATH_DRAG)
        // K2_DEATH_LIMITS: the joints opened at the hand-off, closing to
        // their authored ranges, and the seconds since.
        std::vector<RagdollCore::DeathLimit> mDeathLimits;
        float mDeathLimitsTime = 0.0f;
        // Death watch, drawn: the actor's position at death, the drawn root
        // bone's first offset from its physics place and the largest change
        // of that offset since (units; the corpse dragged by its actor).
        std::optional<osg::Vec3f> mDeathWatchActorStart;
        std::optional<osg::Vec3f> mDeathDrawnOrigin;
        float mDeathDrawnOff = 0.0f;
        // The farthest any bone was drawn from its body in that watch (units, -1 = not measured).
        float mDeathBodyOff = -1.0f;
        JPH::Vec3 mRenderShift = JPH::Vec3::sZero(); // this frame's render pose shift (world, RENDER_REBASE)
        unsigned mCommitSwishRequests = 0;
        unsigned mCommitSwishPlayed = 0;
        // SND-01 swing voice (game thread): armed until the tip passes the
        // whoosh speed; the whoosh playing, its record, age and peak speed.
        bool mSwingVoiceArmed = true;
        MWSound::Sound* mSwingVoice = nullptr;
        ESM::RefId mSwingVoiceId;
        float mSwingVoiceAge = 1.0e9f;
        float mSwingVoicePeak = 0.0f;
        std::uint64_t mSwingVoiceSwing = ~std::uint64_t(0); // the swing that last whooshed
        std::uint64_t mLastHeadVoiceStep = 0;
        // 0..1: how big the stroke that last committed was (its mouse-driven
        // goal speed from the commit rate to twice it and more).
        float mCommitSwishSize = 1.0f;
        float mCommitFatigue = 1.0f; // the attack fatigue the last committed cut pays (HSC_CHAIN_FLOW)
        bool mFistClipLogged = false;
        // Arm reseat on draw (user 2026-09-28: "the wrist gets twisted, then it
        // won't come back even after wielding/unwielding multiple times",
        // claymore). The recording showed the support hand's forearm wound the
        // other way round: 30-110 degrees off its command for seconds, and after
        // a fresh draw 42 degrees off a correct command that the motor could not
        // unwind. Starting a draw puts both arms (upper arm, forearm, hand) at
        // the animation's arm pose about the physical chest, moving with it, and
        // carries the held weapon along with its hand. OPENMW_RAGDOLL_ARM_RESEAT=0
        // turns it off.
        // Put one arm (upper arm, forearm, hand) at a pose about the physical
        // collarbone, moving with it, and carry the held weapon rigidly along.
                void seatArmAtPose(const RagdollArmChain& arm, const RagdollCore::RagdollPose& pose);
        bool mReseatDrawn = false;
                void reseatArmsOnDraw();
        unsigned mArmReseatCount = 0;
        bool mClipPunchRight = true;
        bool mClipPunchSideLatched = false;
        std::array<float, 2> mClipPunchBase{}, mClipPunchGain{};

        // Hand control (HSC in the switches; user 2026-10-02:
        // "the joint limitations just don't allow free movement ... a rewrite
        // is best"). While the button is held the mouse moves the weapon hand:
        // either freely around the chest centre (azimuth/elevation, the blade
        // from a rule), or along the authored chamber path
        // (OPENMW_RAGDOLL_HSC_PATH=1, stepChamberPath). The arm solve places
        // the arm; the weapon drive holds the commanded grip and blade
        // (applyPlayerWeaponDrive) - the wrist motor alone could not hold a
        // blade. The chest turns with the hand. It holds the guard too.
        // One-handed weapons (2 = two-handed too). OPENMW_RAGDOLL_HSC = 1 on.
        // NPCs on hand control (user 10-05: "implement the attack wheel for
        // them as well"): their AI's native attacks start the wheel's clicks
        // (thrust, slash or chop, each spread over its lines), the arm, drive
        // and safety net as the player's. OPENMW_RAGDOLL_HSC_NPC=1.
                static bool halfSwordNpcs();
        // Who fights with a KINETIC body: NPCs, and (CREATURE-02 tier 1, user
        // 11-01) the armed bipedal creatures - skeletons, dremora, golden
        // saints and liches, 41 records on the human skeleton and animations
        // (biped and weapon flags). Vivec (biped, no inventory) and the
        // creatures on their own skeletons stay animated (tier 2, deferred).
        // OPENMW_RAGDOLL_CREATURE_BIPEDS = 0: NPCs only.
                static bool kineticHumanoid(const MWWorld::ConstPtr& ptr);
                static bool halfSwordDaggers();
        unsigned mNpcLineTurn = 0; // which of an attack type's lines comes next
                static int halfSwordMode();
        bool mHscActive = false;
        // The elbow's speed through a one-handed cut (units/s; K2_CUT_REACH's
        // second value), set each step by the K2 wheel; 0 = ARM_ELBOW_SPEED.
        float mK2CutElbowSpeed = 0.0f;
                static bool hscBlocks();
                static bool pelvisFrameActive();
        float mHscAz = 0.0f, mHscEl = 0.0f; // the hand around the chest centre, body frame (el past 90 = behind)
        JPH::RVec3 mHscGrip = JPH::RVec3::sZero(); // the weapon drive's goal while hand control drives
        std::optional<JPH::Quat> mHscWorldRotation;
        JPH::RVec3 mHscTip = JPH::RVec3::sZero(); // the commanded tip, for the swing's velocity
        JPH::Vec3 mHscBlade = JPH::Vec3::sZero(); // the commanded blade direction, world
        JPH::Vec3 mHscStartBlade = JPH::Vec3::sAxisZ(); // the blade at the press, body frame
        float mHscTravel = 0.0f; // radians the hand has moved since the press
        float mHscBladeEl = 0.0f; // the commanded blade's elevation, body frame (tests)
        bool mHscWasHeld = false;
        float mHscPressTravel = 0.0f; // the hand's travel at the current press
        float mHscCut = -1.0f; // seconds into a click's cut (< 0 none)
        bool mHscAttackIdle = true; // the native attack was idle last step
        std::optional<float> mHscCutReach; // the reach a cut or thrust asks for (arm lengths)
        float mHscReleased = 0.0f; // seconds since the button came up
        float mHscSinceInit = 0.0f; // seconds since it took the arm
        JPH::Vec3 mHscPrevious = JPH::Vec3::sAxisY();
        float mHscRate = 0.0f; // rad/s, filtered
        float mHscReach = 0.0f;
        float mHscTwist = 0.0f, mHscLean = 0.0f, mHscRoll = 0.0f;
        float mHscReturnTime = 0.4f; // the last return to the guard's length (s)
        // HUD-01 (user 10-30 bookmark: "can we make it so the reticle shows
        // the cooldown to attack again"): 1 = a new attack starts from the
        // guard now; after a cut it is 0 until the release hold ends, then
        // fills with the return to the guard.
        // The reticle's cooldown bar (HUD-01): 0 when a new attack cannot
        // start, 1 when it can. It showed the return to the guard (0 through
        // the cut and its hold, filling over the 0.4-0.6 s return), but with
        // weapon skill 50+ a press chains from any stage, so nothing waited on
        // it - and every block's end drew it too. Now it shows what a press
        // really waits for: a clash lockout or the bearings after a hit
        // (filling as it runs out), a reaction holding the weapon arm (empty),
        // and below skill 50 the cut and the return to the guard.
        // OPENMW_RAGDOLL_HUD_READY=0 = the return to the guard as before.
                static bool hudReadyGates();
        // A press waiting below skill 50 plays once the return to the guard is
        // this far along, the next wind-up blending in from there (user 10-31:
        // "current attack recovery time is too large"; RECOVER-01 longsword at
        // skill 20: 1.10 s between the cuts of two quick clicks, 0.53 s at 0.15).
        // OPENMW_RAGDOLL_HSC_WAIT_RETURN = share (1 = the whole return).
                static float hscWaitReturn();
        // GRIP-05 (user 10-31: "they give armour a real answer"): a long
        // blade's grips. Half-sword: the support hand on the blade `blade
        // share` of the way from the hand to the tip, every attack a thrust,
        // wound up and driven in `pace` times as long, the armour at the
        // struck slot counted `armour share`. OPENMW_RAGDOLL_GRIP_HALF = "on,
        // blade share, pace, armour share" (0 = off: the grip key does
        // nothing). The murder-stroke comes with its own switch.
                static const std::array<float, 4>& gripHalfSettings();
        // Murder-stroke (Mordschlag): the sword turned round, the weapon hand
        // on the blade `hand share` of the way from the hilt to the tip, the
        // support hand at `support share`, the hilt and pommel swung like a
        // hammer: blunt blows (no edge, a bruise), paid `blunt share` of the
        // weapon's own band. OPENMW_RAGDOLL_GRIP_MURDER = "on, hand share,
        // support share, blunt share" (0 = off: the key skips it).
                static const std::array<float, 4>& gripMurderSettings();
        enum class Grip
        {
            Normal,
            HalfSword,
            MurderStroke,
        };
        Grip mGrip = Grip::Normal;
        std::string mGripRecord; // the weapon the grip was taken on
                bool halfSwordGrip() const;
                bool murderStrokeGrip() const;
        // The reversed weapon in force: the normal grip's geometry (hand
        // frame), the weapon's relation to the hand before (to put it back)
        // and the hold point (model units from the hand along the blade).
        struct MurderReversal
        {
            JPH::Vec3 mCenterFromHand, mBladeAxis, mEdgeAxis;
            RagdollCore::WoundProfile mWound;
            JPH::Vec3 mRelativePosition; // world units, hand frame
            JPH::Quat mRelativeRotation;
            float mHold = 0.0f;
        };
        std::optional<MurderReversal> mMurder;
        JPH::Quat mMurderTurn = JPH::Quat::sIdentity(); // the weapon's turn in the hand while reversed
        bool mGripTurnShown = false; // the renderer was given the turn (getWeaponGripTurns)
        // The weapon-body-frame point of the normal grip's geometry `along`
        // model units from the weapon hand toward the tip (the weapon body's
        // frame is the hand's at the normal grip).
                JPH::Vec3 weaponPointAlongBlade(float along) const;
        // Where the weapon hand holds the weapon, in the weapon body's frame
        // (-mCenterFromHand at the normal grip; up the blade when reversed).
                JPH::Vec3 weaponHandPoint() const;
                float normalTipDistance() const;
        // The weapon leaves the hand (a release, a drop): its reversed hold
        // goes with it, the weapon's normal geometry back, no grip.
                void dropMurderGrip();
        // Puts the weapon in the hands reversed, or back, to match the grip.
        // Run with the physics step (the constraints change).
                void reconcileMurderGrip(JPH::PhysicsSystem& physics);
        // A long blade, drawn and held, under hand control: the grips apply.
                bool longBladeHeld() const;
        // Independent per-hand bare-fist input (LMB = left hand, RMB = right hand)
        // plus legacy single-button tap latch & unarmed stances.
        bool mFistTapLatch = false;
        std::array<bool, 2> mFistInputHeld{ false, false };
        std::array<bool, 2> mFistInputTap{ false, false };
        std::array<float, 2> mFistInputDragRight{ 0.0f, 0.0f };
        std::array<float, 2> mFistInputDragUp{ 0.0f, 0.0f };
        mutable bool mUnarmedStanceInit = false;
        mutable RagdollCore::UnarmedStance mUnarmedStance = RagdollCore::UnarmedStance::Boxing;
        float mFistBobTimer = 0.0f;
        float mFistBobLateral = 0.0f;
        float mFistForwardDip = 0.0f;
        // Jab-sets-up-the-cross synergy timer (s): armed when an unblocked lead
        // jab lands, priming the follow-up cross for +16% snap & +22% stagger!
        float mJabSetupWindow = 0.0f;

                void triggerFistBob(int beat, bool power = false);

                RagdollCore::UnarmedStance unarmedStance() const;

        // The grip key (GRIP-05): normal -> half-sword -> murder-stroke ->
        // normal for long blades; bare-handed player uses one unified grounded
        // stance (no G-key stance cycling).
                bool cycleGrip();
        // Back to the normal grip when the long blade is gone (sheathed,
        // dropped, another weapon) or hand control let go of it.
                void checkGrip();
        // Unified two-hand physical bare-fist planner (symmetric for player & NPCs).
        RagdollCore::FistSteer mFistSteer;
        RagdollCore::FistStrikePlanner mFistPlanner;
        RagdollCore::FistPlannerOutput mFistOut;
        RagdollCore::SwitchHitterStance mFistSwitchStance;
        RagdollCore::SwitchHitterOutput mFistSwitchOut;
        std::optional<JPH::RVec3> mFistCentre;
        std::optional<JPH::Vec3> mFistCentreOffset;
        JPH::Vec3 mFistRight = JPH::Vec3::sAxisX(), mFistForward = JPH::Vec3::sAxisY(), mFistUp = JPH::Vec3::sAxisZ();
        std::array<std::optional<JPH::RVec3>, 2> mFistWorldTarget;
        std::array<std::optional<JPH::Quat>, 2> mFistWorldRot;
        std::array<bool, 2> mFistDriveActive{ false, false };
        std::array<bool, 2> mFistRecoverActive{ false, false };
        float mRightPunchFatigue = 1.0f;
        std::uint64_t mJabCount = 0;
        std::uint64_t mLastLoggedJabContact = 0;
        std::array<std::uint64_t, 2> mFistSwingSerial{ 0, 0 };
        std::array<std::uint64_t, 2> mFistPaidSerial{ 0, 0 };
        std::array<std::uint64_t, 2> mFistPaidTarget{ 0, 0 };
        std::array<std::uint64_t, 2> mFistMetLoggedSerial{ 0, 0 };

                void logFistMet(std::size_t side, std::uint64_t serial, RagdollCore::FistMetKind kind,
                    const MWWorld::Ptr& victim = MWWorld::Ptr());

                bool bareFistPlannerActive() const noexcept;
                bool fistHandStriking(std::size_t side) const noexcept;
                bool fistHandPeakCommitted(std::size_t side) const noexcept;
                bool fistHandAttacking(std::size_t side) const noexcept;
                bool fistHandActive(std::size_t side) const noexcept;
                bool fistHandOpenForSweep(std::size_t side) const noexcept;
                bool anyFistAttacking() const noexcept;
                bool anyFistActive() const noexcept;
                float leftJabExtension() const noexcept;
        bool mHscChainsFree = true; // the weapon skill lets a press chain (50+)
        float mClashLockoutPeak = 0.0f; // the running lockout's length, for the bar
                float attackReadiness() const;
        float mHscAssistTwist = 0.0f, mHscAssistLean = 0.0f, mHscAssistRoll = 0.0f; // the torso helper's share (radians)
        float mHscDriveYield = 1.0f; // the weapon drive's share while the wrist is overstretched
        // The re-seat (user 2026-10-04, build 47 bookmarks: "in guard but the
        // wrist is backwards, sword pointing down", "I can't get it to normal";
        // "allow illegal angles to transition ... use the recover to return to
        // a plausible configuration"). When the physical hand stays far from
        // its grip goal or turned far from its commanded rotation, the wrists
        // open wide for a moment, the weapon drive steers the grip (not the
        // weapon's centre, which a flipped blade can satisfy with the hand
        // lifted 35 units) and the arm gets its full budget; then the limits
        // close again over 0.3 s. OPENMW_RAGDOLL_HSC_RESEAT=0 = off.
        float mImplausibleTime = 0.0f; // seconds the arm has been implausible
        float mReseatTime = 0.0f; // seconds of the re-seat left
        float mReseatEase = 0.0f; // 1 open, easing back to 0
        float mReseatCooldown = 0.0f;
        int mReseatCount = 0;
        bool mReseatTwisted = false; // the arms fight over the hilt (the left hand lets go)
        std::array<std::optional<RagdollCore::SwingTwistJointGeometry>, 2> mReseatWrist; // the limits to restore
                void setWristOpening(int side, float open);
                void stepReseat(float duration);
        // Ends a re-seat at once (hand control let go): the limits restored.
                void endReseat();
        // Attack lines (OPENMW_RAGDOLL_HSC_PATH=1). Design: "KINETIC: Weapon
        // Arm and Elbow Design" (2026-10-02). Build 30/31 had one path with
        // the chamber at the right shoulder, elbow out and up (user: still
        // wrong). The user picked chamber D: overhead, elbow high and forward,
        // blade hanging down the back (tennis racket drop, mace 360 backswing,
        // Meyer's Zornhut), then asked for side slashes and thrusts too.
        // Each attack is a loop: a wind-up route from the guard to its
        // chamber, then a cut route from the chamber through contact to the
        // follow-through (the chop comes over the head, not back down the
        // wind-up). The first drag from the guard picks the attack (up chop,
        // right forehand, left backhand, down thrust); dragging the other way
        // from the chamber cuts; reversing mid-cut retraces the cut. Every key
        // fixes the hand (chest-centre frame: x right, y forward, z up,
        // units), the blade, the elbow's bend direction and the chest's turn
        // together; between keys the hand and chest follow a Catmull-Rom curve
        // and the whole hand rotation is slerped. The edge faces the way the
        // blade moves toward the follow-through; a thrust and the guard name
        // their edge.
        // Hand control is the attack path (OPENMW_RAGDOLL_HSC_PATH is gone,
        // 2026-10-03: its free-hand mode was deleted).
                static bool chamberPathMode();
        struct ChamberKey
        {
            float mS; // along its route, 0..1
            JPH::Vec3 mHand, mBlade, mPole;
            float mTwistDegrees;
            JPH::Vec3 mEdge = JPH::Vec3::sZero(); // named edge facing (zero = from the motion)
        };
        struct AttackLine
        {
            const char* mName;
            float mDragRight, mDragUp; // the wind-up drag direction
            const char* mAttackType; // Morrowind's damage type for its hits
            std::vector<ChamberKey> mWind, mCut;
            float angle() const
            {
                const float t = std::atan2(mDragUp, mDragRight);
                return t < -1e-3f ? t + 2.0f * osg::PIf : t;
            }
        };
        // The fist's lines (user 10-11, FISTS-01 research): the same wheel,
        // punches instead of cuts, thrown with the right hand from a boxer's
        // guard at the chin. "Blade" = the knuckle line; the pole is the
        // elbow. Down = the straight (cross) to the head, up = the overhand,
        // right = the hook, left = the backfist, the low diagonals the
        // uppercut and the body shot, the high ones the long cross and the
        // overhand hook. Hand keys: x right, y forward, z up from the chest
        // centre (units; a forearm is about 25). The straights end past the
        // arm's reach on purpose: a punch is thrown through the target (the
        // solve clamps to the arm, the hand drive pulls the shoulder along;
        // FIST-01: ending at the surface, 2 of 3 clicks fell short).
                static const std::array<AttackLine, 8>& fistLines();
                static const std::array<AttackLine, 8>& attackLines();
        struct ChamberPose
        {
            JPH::Vec3 mHand, mPole;
            JPH::Quat mRotation; // hand rotation in the chest-centre frame
            float mTwist;
        };
        // The haft stays out of the body (user 10-30, spear and staff:
        // "holding it right now clips the bottom of the weapon through the
        // body"): the wheel's keys are a sword's, whose pommel ends at the
        // hand, so a staff or spear held by its middle ran its butt back
        // through the belly and thighs. Where the haft behind the hand passes
        // within `radius` of the body's upright axis (chest-centre frame, from
        // `top` down to `bottom`, `forward` units ahead of the centre), the
        // butt is turned out about the hand, away from the axis (to the right
        // when it runs straight through), until it clears.
        // OPENMW_RAGDOLL_HSC_HAFT_CLEAR = "on, radius, top, bottom, forward"
        // (on 0 = off; only weapons with more than 15 units behind the hand).
                static const std::array<float, 5>& haftClearSettings();
        // K2_HAFT_GRIP (registry): "share, speed u/s, minimum u" - the support
        // hand slides along a long haft (ragdollcore wheeloutput haftGripTarget).
                static const RagdollCore::HaftGripSettings& k2HaftGripSettings();
        // K2_POINT_AIM (registry): "cone deg, counts a radian, flick counts in 0.2 s" -
        // the player's held spear is carried point-forward and the
        // mouse moves the point (ragdollcore wheelplanner, WheelActor::mPointCone).
                static const std::array<float, 3>& k2PointAim();
        // K2_POINT_POSE (registry): "right, forward, up, twist deg, draw, reach,
        // grip" - the point guard's weapon hand (chest-centre frame), the
        // chest's turn, its thrust's draw back and reach, the rear hand's
        // distance behind the weapon hand.
                static const std::array<float, 7>& k2PointPose();
        // The long hafts (K2_HAFT_LINES, _CHOP, _NPC, _GUARD, _THRUST, settled):
        // a spear's or wide staff's swings are on the haft's own lines,
        // authored by both hands (ragdollcore cutwheel haftLines), for the
        // player and NPCs alike; its guard is its own, the butt beside the
        // support hip (HSC_HAFT_CLEAR does not turn it); a spear's chop is
        // wound up behind the back and its dragged thrust is side-on.
        // K2_HAFT_PIVOT (registry): share (ragdollcore wheeloutput pivotBetweenHands).
                static float k2HaftPivot();
        // K2_FOREARM_ROLL (registry): radians each way.
                static float k2ForearmRoll();
        float mHaftPivotShift = 0.0f; // the last step's pivot shift of the weapon hand (units, for traces)
        float mHaftClearTurn = 0.0f; // the last step's turn out (radians, for traces)
        std::uint64_t mDownStrikeLogged = 0; // DOWN_NO_STRIKE log throttle (physics step)
        std::string mHaftLogged;
                void keepHaftOutOfBody(ChamberPose& pose);
        enum class AttackStage { Guard, Wind, Cut, Recover };
        AttackStage mAttackStage = AttackStage::Guard;
        int mAttackLine = -1; // the nearer of the two lines in play (attackLines()), -1 none
        float mAttackAngle = 0.0f; // the wind-up drag's angle on the wheel, radians (0 right, pi/2 up)
        float mAttackCutAngle = 0.0f; // the angle the cut began at
        float mAttackWind = 0.0f, mAttackCut = 0.0f; // along the routes, 0..1
        float mAttackRecover = 0.0f; // seconds into the return to the guard
        // The route position shown (0..1 wind-up, 1..2 cut) and its rate:
        // the mouse's position eased by a critically damped spring.
        float mFlowU = 0.0f, mFlowV = 0.0f;
        // The stance circle (roadmap 2026-10-04): the held mouse's place,
        // counts (x right, y up), its filtered velocity (counts/s), and the
        // cut's stroke (unit, screen) with its counts since the cut began.
        float mStanceX = 0.0f, mStanceY = 0.0f, mStrokeVX = 0.0f, mStrokeVY = 0.0f;
        float mCutStrokeX = 0.0f, mCutStrokeY = -1.0f, mCutAccX = 0.0f, mCutAccY = 0.0f;
        bool mSnapCut = false;
        float mChainTime = 0.0f; // seconds since a chain began
        float mCutOverflow = 0.0f; // counts dragged on past the end of the follow-through
        float mInwardPending = 0.0f; // inward counts from deep not yet taken as a retraction or a cut
        bool mWaitRecover = false; // a press below the chain skill waits for the guard
        // Clash recoil on the attack wheel (user 10-05, build 57: "weapon
        // clashes should bounce more, with more force"). The wheel owns the
        // arm since build 36, and the tip controller's recoil and parry knock
        // (stepWeaponImpact, beginParryKnock) only move the tip controller's
        // command: a clashed cut drove on through its own bounce. Now a
        // clash throws the wheel's hand target by mHscKnock (world, units):
        // out in 0.07 s, back over mHscKnockRecovery. The attacker's stroke
        // ends (it returns to the guard from the thrown pose); the parrying
        // blade is only displaced. Diagnostics: mHscKnockCount.
        JPH::Vec3 mHscKnock = JPH::Vec3::sZero();
        float mHscKnockTime = -1.0f, mHscKnockRecovery = 0.0f;
        bool mHscKnockAbort = false, mHscKnockEnded = false;
        std::uint64_t mHscKnockCount = 0;
        std::optional<JPH::Vec3> mHscKnockHandStart; // diagnostics: the measured hand at the clash
        float mHscKnockMoved = 0.0f; // ...and its farthest travel along the knock since
        // CLASH-V2 `chain`: the stroke ends where the rebound leaves it as a
        // chain point (a held drag starts the next attack from there, Meyer's
        // square), and the hand recovers from the knock in half the time.
        bool mHscKnockChain = false;
                void beginHscKnock(JPH::Vec3Arg worldOffset, bool endStroke, bool chain = false);
        // The cut begins from where the weapon was (a cut along another line
        // than the wind-up's, a snap cut from a stance): blended into the
        // cut over its first quarter.
        std::optional<ChamberPose> mCutFrom;
        // Momentum carried into a chained attack: the last pose's hand
        // velocity (units/s) and spin (rad/s), body frame, decaying.
        // HSC_CHAIN_FLOW: the line of the attack a chain left (its cut's
        // angle on the wheel) and how much of its momentum was still there
        // (1 in the cut and its hold, fading through the return), whether
        // the new line is still to be read against it, and how much the new
        // attack goes on with the old one's motion (0-1).
        float mChainFlowGain = 0.0f;
        bool mPlayerRiposte = false; // HSC_RIPOSTE: this click answers a parry the player won
        std::optional<JPH::Vec3> mMeasuredHandBody; // the physical hand, chest-centre frame
        JPH::Vec3 mMeasuredHandVelocity = JPH::Vec3::sZero(); // its velocity, filtered (units/s)
        float mHscTwistLead = 0.0f; // the chest turn a moment ahead (the hips lead the chest)
        float mHscDrivePhase = 1.0f; // weapon drive stiffness: stiff in the cut, soft in the follow-through
        float mCutPlaneMiss = 0.0f; // diagnostics: the commanded tip's distance from the cut plane
        float mHscFoeAssist = 0.0f; // diagnostics: the foe assist's weight on the cut plane (0..1)
        // Steering in the cut (aim item 3): the cut's aim offset asked by the
        // mouse across the stroke, and the share given so far (radians, screen
        // right and up).
        float mHscSteerWantX = 0.0f, mHscSteerWantY = 0.0f, mHscSteerX = 0.0f, mHscSteerY = 0.0f;
        // The low stance (aim item 2): 0..1, how low the cut aims; the trunk
        // bend and the Footfall knee bend follow it.
        float mHscLow = 0.0f, mHscLowWant = 0.0f;
        float mHscRunCarryBlend = 0.0f;
        float mHscAimElevation = 0.0f; // the cut's aim (radians, up positive), for the low stance
        // The chest centre's offset from the pelvis in the body frame, learned
        // in the guard (the pelvis frame).
        std::optional<JPH::Vec3> mHscCentreOffset;
        // Chaining (Meyer's square): a press during an attack or its return
        // starts the next attack from where the weapon is.
        std::optional<ChamberPose> mChainFrom;
        // A click's attack, played by the controller (the project's one-click
        // attack): wind-up then cut at the weapon's own pace.
        bool mAutoAttack = false;
        std::optional<ChamberPose> mAttackRecoverFrom;
        std::optional<ChamberPose> mAttackLastPose;
        // Diagnostics: the route position (wind 0..1, cut 1..2).
        float mChamberS = 0.0f;
        // Diagnostics for the chamber path (tests, trace): the solved hand's
        // distance from its target and the solved hand rotation's angle from
        // the requested one (the arm solve's compromise), degrees.
        float mChamberHandError = -1.0f, mChamberWristError = -1.0f;
        // What the wheel swings (user 10-11: "use wheel for both dagger and
        // fists"): the held weapon, or the bare right fist. The attack path
        // reads the striker, not the weapon: a fist's "blade" is the line
        // from the wrist through the knuckles (hand-local), its tip the
        // knuckles' distance from the hand body.
        struct HscStriker
        {
            bool mFist = false;
            JPH::Vec3 mBladeAxis = JPH::Vec3::sAxisY();
            JPH::Vec3 mEdgeAxis = JPH::Vec3::sAxisX();
            JPH::Vec3 mLeftBladeAxis = JPH::Vec3::sAxisY();
            JPH::Vec3 mLeftEdgeAxis = JPH::Vec3::sAxisX();
            float mTip = 0.0f;
            float mWeight = 10.0f;
            bool mTwoHanded = false, mWideSpearGrip = false, mShortBlade = false, mShoulderRestStance = false;
            bool mWideStaffGrip = false, mHeavyAxeOrHammer = false;
            std::string mRecordId;
        };
        std::optional<HscStriker> mHscStriker;
        bool mHscFistStrike = false; // the wheel's fist is out (its hand strikes)
                const HscStriker& hscStriker() const;
        // Bare fists on the wheel (on in the code since build 83;
        // OPENMW_RAGDOLL_HSC_FISTS=0 = the clip punches and the tip controller).
                static bool halfSwordFists();
                bool shortStriker() const;
        // The skill of what the right hand strikes with: the weapon's own,
        // Hand-to-hand for bare fists (0 until 11-03, so fists never chained:
        // user "fix fists"), 0 for a lockpick or probe (no skill; getSkill
        // throws on it, which ended every frame early - TOOL-01).
                float strikerSkill() const;
        // A downed foe (HSC_DOWN_AIM): its chest under 45 units above the floor
        // the fighter stands on - lying or on its knees (a standing chest is
        // 90-100). Measured against the own chest instead, the stoop it causes
        // lifted the foe back over the line (DOWN-01).
        // OPENMW_RAGDOLL_HSC_DOWN_AIM = lowest aim at it, radians (1.3; 0 = off).
                static float downAimSetting();
                bool hscFoeDowned() const;
                static bool fistStaggerRelease();
        // A drawn bow, crossbow or thrown weapon is not a striker: its arms
        // play Morrowind's own draw, aim and shot, followed by the body. Its
        // body counted as a sword, so the wheel held an NPC archer's arm in a
        // guard and its bow clips never reached the arm (user 10-31: "an
        // enemy using a bow wasn't playing the correct animations"); the tip
        // controller, the AI guard and the AI strike took it the same way.
        // OPENMW_RAGDOLL_RANGED_CLIPS=0 = the old striker.
                bool rangedWeaponDrawn() const;
                std::optional<HscStriker> currentStriker() const;
                bool stepHalfSwordControl(float duration, const RagdollCore::WeaponSwingProfile& profile,
            const RagdollCore::RagdollProfile& rigProfile);

        // The cut wheel through ragdollcore's planner (wheelplanner, wheelaim,
        // wheeloutput; docs/ragdoll/designs/K2-WEAPON-phase1.md), on the hand
        // drive - the arm request, drive phase, trunk and contact fields
        // published where the rest of this file reads them.
        RagdollCore::WheelPlanner mWheel;
        RagdollCore::NpcGuardHold mWheelHold;

        // R3 order 3 (STRIKE_OPENER): the AI's latest strike opens an exchange
        // (requestRagdollAiStrike, at its start); its first click takes the
        // fighter's fixed line, no open-line draw, no feint and a readable
        // wind-up. The combo's clicks after it are follow-ups.
        bool mStrikeOpener = false;
        std::uint32_t mStrikeOpenerKey = 0;
        float mStrikeOpenerWind = 0.0f;
        // STRIKE_ALLY_ARC: the whole attack's clicks take this wheel line,
        // away from someone in the arc (< 0 none).
        float mStrikeAwayLine = -1.0f;
        // An unarmed NPC's exchange opens with its left jab (NPC_FISTS), which
        // takes the click before the line hook: the opener is then spent.
        std::uint64_t mStrikeOpenerJabs = 0;
        bool mStrikeClickOpener = false; // the last click was an opener
        RagdollCore::WeaponStringTracker mNpcWeaponStrings;

                RagdollCore::WeaponArchetype currentWeaponArchetype() const;

        // Phase 3 + Arcadey H2H: Footwork-coupled strike lunge velocity (horizontal u/s)
        // fed into Footfall and BAL3 during late wind-up and active cut so BOTH
        // heavy weapon cuts AND boxing punches step the lead foot cleanly into range!
                JPH::Vec3 currentStrikeLungeVelocity() const;

        // One line per NPC click: whether it opens, its line, and the read
        // (first motion to mid-cut) the foe has to parry it.
                void logNpcStrike(const RagdollCore::WheelEvents& events);
                float aiCombatSkill() const;
                float aiThreatRank() const;
                float aiThreatApex() const;
                float aiWeakFactor() const;
                void beginAiStrikeTrack(int level, float rank, float gap);
                void finishAiStrikeTrack(RagdollCore::StrikeOutcome outcome);
                void tickAiStrikeTrack(float dt);

        // The click's line (the intent stage, still here until NPCs move):
        // Morrowind's attack type or the movement keys for the player, the
        // turn and the open line for an NPC, the weapon's own rules, the
        // diagonal toward a foe off to one side.
                float wheelClickLine(JPH::RVec3Arg centre, const TipFrame& frame, bool nativeStarted, bool spearThrusts,
            bool spearSwings);


        // ==== armsupport ====
// PassiveRagdollEntry, part 11 of 12: symmetric physical fists, the swing wheel, the support grip and the first-person weapon.
                bool stepPhysicalFists(float duration, const RagdollCore::WeaponSwingProfile& profile,
            const RagdollCore::RagdollProfile& rigProfile, bool held, bool pressed, JPH::RVec3Arg centre,
            const TipFrame& frame, float armLength);

                bool stepK2Wheel(float duration, const RagdollCore::WeaponSwingProfile& profile,
            const RagdollCore::RagdollProfile& rigProfile, bool held, JPH::RVec3Arg centre, const TipFrame& frame,
            float armLength);

                void stepWeaponSwing(float duration, const RagdollCore::WeaponSwingProfile& profile,
            const RagdollCore::RagdollProfile& rigProfile);

        // Keep the held proxy clear of the forearms and support hand that form
        // the authored grasp. Exact mesh hulls eliminate the old staff/pelvis
        // false overlap without changing the rest of the owner's dynamics.
        // Preserve every other self/world/opponent pair and restore these exact
        // pair states when the physical grip releases.
                bool updateGraspCollisionFilters(bool support, bool restoreAll = false);

        // WPN-05 v4: one new geometric capture tolerance, in native world units.
        // Timing and speed are derived from the existing arm blend rate; all
        // impulse demand shares the existing primary grip's linear break budget.
        static constexpr float sSupportGripCaptureDistance = 1.0f;
        static constexpr std::uint32_t sKinematicRootPositionSolverSteps = 32;
        static constexpr std::uint32_t sWeaponGripSolverSteps = 128;

        // The support hand has the weapon grip's break budget to itself. It
        // used to get what the weapon hand left over, and a plain tap while
        // strafing (5039 against 4996 left) tore the second hand off a
        // claymore; losing the support hand to a swing is not a disarm.
                float supportGripImpulseBudget() const;

                void clearNativeSupportGrip(std::string_view reason);

                void clearWeaponSupportControl(const RagdollCore::WeaponSwingProfile& swing,
            const RagdollCore::RagdollProfile& profile);

                std::optional<SupportGripGeometry> sampleSupportGripGeometry(JPH::PhysicsSystem& physics) const;

                bool captureSupportGripFrame(JPH::PhysicsSystem& physics, float scale,
            JPH::Vec3Arg offset, JPH::Vec3Arg finalOffset,
            JPH::QuatArg rotation, JPH::Vec3Arg bend, bool candidateReady);

                void stepSupportGripAcquisition(JPH::PhysicsSystem& physics, float duration, std::uint64_t physicsStep,
            const RagdollCore::WeaponSwingProfile& swing, bool ready, bool hscGrip = false);

                bool advanceSupportGripAnchor(JPH::PhysicsSystem& physics, float duration,
            const RagdollCore::WeaponSwingProfile& swing);

                void observeSupportGripAfterStep(std::uint64_t physicsStep, const RagdollCore::WeaponSwingProfile& swing,
            const RagdollCore::RagdollProfile& profile);

                void updateWeaponSupport(JPH::PhysicsSystem& physics, float duration, std::uint64_t physicsStep,
            const RagdollCore::WeaponSwingProfile& swing,
            const RagdollCore::RagdollProfile& profile);

        // A drawn weapon is held with more than a corpse's arm. The support
        // arm and the guard already were; the weapon arm itself idled on its
        // authored torque budget, and a root that strafes or
        // backpedals at game speed accelerates at several g: measured on a
        // longsword, every start of movement toppled the upright blade through
        // a full 180 degrees over half a second with the wrist saturated, and
        // with the wrist budget alone raised it still swung 110-140 degrees
        // because the rest of the arm lagged. Held root only: a dynamic trunk
        // cannot carry that shoulder reaction.
        bool mFirstPersonWeaponRest = false;
                void updateFirstPersonWeaponRest(const RagdollCore::WeaponSwingProfile& swing);


        // Moving with a drawn weapon, the arms follow the clip's arm swing
        // and the weapon is carried low; the guard comes up when the player
        // stands, holds the attack button, presses the guard key or attacks.
        // The guard targets are fixed to the shoulder: both hands 17-20 units
        // ahead of it at its height, where the walk clip swings them 17-22
        // units below it. In the user's recording of 9c27d4e7ae ("why is he
        // lifting the arms forward? looks like a zombie") both hands were
        // ahead (>12) and no lower than 8 under the shoulder in 89-92% of
        // moving tip-guard ticks (dagger, longsword; claymore 71%, fists 88%)
        // against 0% of the clip's, and 1-9% sheathed.
        // Not in first person, where the guard hands are the view's weapon
        // rest. Drag mode (button held) is unchanged.
        // OPENMW_RAGDOLL_WALK_GUARD: 0 = carry (default), 1 = the guard stays
        // up while moving, 2 = the weapon carries (TIP_WALK_CARRY) and the
        // free hand holds a low ready guard instead of following the clip
        // (the user rated the armed duel 9/10 with the guard up).
                static int walkGuardMode();

                bool playerWalkCarry() const;

        // Moving, with hysteresis: strafe taps in a duel would otherwise
        // toggle the guard and the free arm's shoulder widening
        // (openReachingShoulders), which was measured to topple actors.
        // Engages after the requested horizontal speed has been above the
        // first value for the second (seconds), releases after it has been
        // below the third for the fourth.
        // OPENMW_RAGDOLL_WALK_CARRY_HYSTERESIS="20,0.15,5,0.2" (u/s, s, u/s, s).
                void stepPlayerWalkCarry(float duration);
        bool mWalkCarryMoving = false;
        float mWalkCarryTimer = 0.0f;
        float mWalkGuardBlend = 0.0f;

        // NPC off hand (user bookmark 7, 2026-10-02: "his arm is stuck behind
        // his back"). An NPC's free hand only followed the clip, and the
        // chest twist and lean of the tip controller swung it behind the
        // back: ARMS-01/PARRY-01 longsword sparring logged the off hand 10-29
        // units behind the chest 17 times in 45 s. A drawn weapon now holds
        // the free hand lightly ahead of the belly (the player's guard
        // holds it already). OPENMW_RAGDOLL_NPC_OFFHAND = "forward, up (arm
        // lengths from the shoulder), weight" (weight 0 = off).
        bool mNpcOffHandHeld = false;
        // A light (torch) carried in the left hand (TORCH-01): Morrowind's
        // torch clip holds that arm up and out, so no guard takes it (drawn,
        // the free-hand guard pulled the torch against the chest, user 10-31).
        // OPENMW_RAGDOLL_TORCH_GUARD=1 = the guard takes it as before.
                bool carriesTorch() const;

                void updateNpcOffHand(const RagdollCore::RagdollProfile& profile);

                void updatePlayerGuard(const RagdollCore::WeaponSwingProfile& swing,
            const RagdollCore::RagdollProfile& profile);


        // Advance both arm blends. Once per fixed step, never per pose, so a
        // frame that takes the reference route and one that takes the standing
        // route ramp at the same rate.
                void stepArmTargets(float duration, const RagdollCore::RagdollProfile& profile);

        // Arm joint trace (OPENMW_RAGDOLL_ARM_JOINT_TRACE): per drag, for each
        // arm joint and the chest, the p90 angle the limit cut off the request
        // ("clip") and the p90 angle the joint lags its target ("lag"),
        // logged when the drag ends (RAGDOLL_ARM_JOINTS).
        std::map<std::string, std::pair<std::vector<float>, std::vector<float>>> mArmJointSamples;

        // ==== balancev3 ====
// PassiveRagdollEntry, part 11b of 12: Balance V3's engine glue - the shadow controller's log (stage 1), the
// knockdown's catch step (stage 2) and the controller's reaction steps (stage 3).
        // Balance V3 (26 Nov 2026, build\overnight\bookmarks-1302\root-causes.md part 2):
        // one capture-point balance controller per powered body. Stage 1
        // (OPENMW_RAGDOLL_BALANCE_V3=1) runs it every physics step on the
        // step's situation and feet and only logs what it would do
        // (RAGDOLL_BAL3); nothing is driven by it. Stage 0: never called past
        // the first check.
        RagdollCore::BalanceController mBal3;
        RagdollCore::BalanceV3Reason mBal3Logged = RagdollCore::BalanceV3Reason::None; // the reason last logged
        RagdollCore::BalanceV3Reason mBal3Pending = RagdollCore::BalanceV3Reason::None; // a new reason, held how long
        int mBal3PendingSteps = 0;
        bool mBal3Running = false; // updated last step (a reset when it stops)
        float mBal3TickClock = 0.0f;
        float mBal3RateClock = 0.0f; // the rate cap's minute
        int mBal3RateLines = 0;
        int mBal3PlanSteps = 0; // the stagger plan's steps taken, as last seen
        bool mBal3PlanActive = false;
        RagdollCore::BalanceV3Input mBal3Input;

        // Stage 2, the knockdown's catch step (bookmarks 0:15 and 1:29.5): a
        // knockdown rolled on an upright body with a stagger plan running
        // waits here, root intact, until the plan's first step has landed or
        // 0.35 s have passed (rollVanillaKnockdown, hits.inl).
        struct PendingKnockdown
        {
            const char* mCause = "knockdown";
            RagdollCore::BalanceVec2 mDirection;
            float mWaited = 0.0f;
            int mStepsAtStart = 0; // the plan's steps taken when it was deferred
            bool mSwung = false; // a plan step was issued and a foot left the ground
            bool mLanded = false;
        };
        std::optional<PendingKnockdown> mKnockdownPending;

        // Stage 3, the controller owns the reaction steps (BALANCE-V3-DESIGN.md
        // stage 3; bookmarks 0:16.9, 0:26.6, 1:19.7, 1:21.9): its choice is
        // the step source ahead of the catches (stepAheadOfCatches) for every
        // step after a blow and every balance step at rest.
        RagdollCore::BalanceV3Reaction mBal3Reaction;
        bool mBal3HookRan = false; // the stage-3 hook updated the controller this step (before the legs)
        int mBal3Steps = 0; // steps the controller issued (since the build)
        std::optional<std::size_t> mBal3StepFoot; // the foot of its last step, until it lands
        RagdollCore::BalanceV3Reason mBal3StepReason = RagdollCore::BalanceV3Reason::None;
        JPH::RVec3 mBal3StepTarget = JPH::RVec3::sZero(); // its landing (as last aimed)
        JPH::RVec3 mBal3ReaimLogged = JPH::RVec3::sZero();
        float mBal3StepAge = 0.0f;
        float mBal3ReaimClock = 0.0f;
        bool mBal3StepSwung = false;
        bool mBal3WasSwinging = false;
        float mBal3SinceLanding = 1.0f;
        int mBal3CannotSteps = 0; // consecutive steps the controller found no capture
        float mBal3CannotTime = 0.0f; // ... and for how long (s): the give-up's hold
        float mBal3SevereLeanTime = 0.0f; // time stuck past -28 u margin without recovering
        bool mBal3Struck = false; // this reaction began with a blow, a knockdown or a plan (the fall route may end it)
        // BAL3_SETTLE and BAL3_STEP_SHAPE (17 Dec, balancecontroller.hpp; balancev3.cpp stepBalanceV3Steps).
        float mBal3PostureAge = -1.0f; // the stagger posture's age as last seen (-1 = none): a drop is a new stagger
        bool mBal3BlowSinceLanding = false; // a stagger began since the last landing: the settle beat does not hold
        bool mBal3FirstCatch = false; // a stagger began and no catch step was issued since: the next is its first
        int mBal3SettleHeld = 0; // physics steps the settle beat held a wanted step back since the last landing
        bool mBal3StepShaped = false; // the step in the air is a stagger's first catch step (its limits, its freeze)
        JPH::Vec3 mBal3StepPush = JPH::Vec3::sZero(); // ... and the push it is shaped along

        // RAGDOLL_BAL3: what the controller sees and would choose, beside what
        // the plan did. At most 200 lines per actor per minute (a fight logs
        // twice a second plus its changes and plan steps). Stage 3 adds the
        // capsule (stage 4 needs its gap to the body) and `extra` (the step
        // and re-aim events' reason).
                void logBalanceV3(const char* event, const char* extra = nullptr);

        // The controller's input from this step's situation (mSituationCom is
        // already the whole-body centre of mass from every body's mass,
        // updateSituation) and feet. False: no reading this step.
                bool balanceV3Input(RagdollCore::BalanceV3Input& in) const;

        // Stage 2: the deferred knockdown, once per physics step. Its first
        // catch step has landed, or 0.35 s passed, or the plan ended: the
        // fall is decided as before, the plan stopped, and a body still
        // upright slumps along the blow at once (1:29.5 stood rootless for
        // 1.2 s; the give-up path's slump, reactions.inl slumpAfterGiveUp).
        // Open (bench v3-s2*-kd, 26 Nov): after the catch step the slump makes
        // an upright body buckle, but it does not go down: about 2 s later the
        // topple rehold (TOPPLE_REHOLD, up > 0.7) stands it up again. Leasing
        // the legs to 25% or even 5% did not change that, so something other
        // than the leg motors (the pelvis anchor or the upright holder: not
        // yet traced) carries the body after the root is cut.
                void stepKnockdownPending(float dt);

        // Once per physics step, after the legs and the stagger plan have
        // run (physicssystem.cpp, before prepareBalanceStep): the shadow
        // controller (stage 1) and the deferred knockdown (stage 2).
                void stepBalanceV3(float dt);

        // ---- Stage 3: the controller owns the reaction steps -----------------

        // Stage 3 runs on powered NPCs; the player keeps today's steps until
        // stage 7 (BALANCE-V3-DESIGN.md: the player is migrated last;
        // STAGE7-PLAN.md: his own numbers, the early end while he walks,
        // repairs only when idle).
        // BAL3_TUNE feet_hold (field 38): planted feet held at their plant while V3 owns the steps.
                bool bal3FeetHold() const;
                bool balanceV3OwnsSteps() const;

        // ---- Stage 7: the player (STAGE7-PLAN.md) -----------------------------
        // The player's body under stage 3 (and, scoped, stage 4).
                bool balanceV7Player() const;
        bool mBal7Tuned = false; // the controller and reaction hold the player's numbers
        bool mBal3FullPhysTuned = false; // athletic full-physical tuning applied
        float mBal7Idle = 0.0f; // s with no movement input (repairs wait mIdleRepair)
        bool mBal7Asked = false; // asking to move this step (the early end, the log)
        // BAL3_TUNE asked_release (field 36): the request last asked, fading out over the release
        // once the keys (or the AI) let go, so the body's speed re-enters the capture point
        // gradually (the player's run came back in one step and he fell after one step).
        mutable JPH::Vec3 mBal3ReleaseVelocity = JPH::Vec3::sZero();
        mutable int mBal3ReleaseSteps = 0;
        mutable JPH::Vec3 mBal3BrakeVelocity = JPH::Vec3::sZero();
        mutable std::uint64_t mBal3BrakeAt = ~std::uint64_t(0);
        mutable std::uint64_t mBal3ReleaseAt = ~std::uint64_t(0);
                JPH::Vec3 balanceV3Asked() const;
        // The controller and the reaction copy their settings when built; the
        // player's are swapped in once (BAL3_PLAYER_TUNE over his defaults).
        // Under Full Physical mode, both NPCs and the player also get quicker,
        // tighter capture-step response so fighters step under lateral shoves
        // instead of riding a 35-45 deg lean over stuck feet.
                void tuneBalanceV7();
        // OPENMW_RAGDOLL_FULL_PHYSICAL: experimental fully-physical locomotion
        // prototype. Both player and NPCs run body-led capsules (BAL7_CAPSULE=2)
        // and ground-routed Stage 6 leg propulsion with stance-foot anchoring
        // and zero external pelvis tow while feet are planted.
                static bool fullPhysicalEnabled();
                // OPENMW_RAGDOLL_FIGHT_STANCE: NPC lean (rad), player lean, NPC crouch (u), NPC knee
                // (degrees), player crouch, player knee.
                static const std::array<float, 6>& fightStance();
                static float balanceV3ReleaseBrake();
        // OPENMW_RAGDOLL_BAL7_CAPSULE: the player's capsule at stage 7. 0 =
        // today's (the movement solver moves it from his keys); 1 (default) =
        // it follows his body while a balance reaction runs and while the
        // controller's step is in the air; 2 = always, as the NPCs'.
                static int balanceV7CapsuleMode();
                bool balanceV7CapsuleFollows() const;

        // ---- Stage 6: stance and footwork (root-causes part 2 section 6) ------
                bool balanceV6Footwork() const;
        // Stage 3+, an NPC outside stage 6's footwork, with BAL3_TUNE
        // npc_asked 1: its capture point and its reaction's settle are taken
        // relative to what its AI asks (balanceV3Input).
                bool balanceV3NpcAsked() const;
        // ... and fighting (a drawn weapon, its AI in combat): the bladed
        // stance (shield foot forward, knees bent) and step-and-drag.
                bool balanceV6Fighting() const;
        bool mBal6Shuffling = false; // step-and-drag (hysteresis on the asked speed)
        int mBal6Steps = 0;
        float mBal6RateClock = 0.0f;
        int mBal6RateLines = 0;

        // A blow landed (registerBlowV2): the reaction runs from here, whatever
        // its tier (no flinch line of dv 25 for steps: the capture point says
        // whether he steps).
                void noteBalanceV3Blow();

        // Stage 3, the knockdown dice (hits.inl rollVanillaKnockdown): a "down"
        // roll dips the legs' strength, so the reach shrinks for
        // mDipTime and a marginal body cannot capture its weight and goes down
        // physically (balanceV3CannotCapture) while an upright one steps. With
        // knockdown_falls 1 (the default) an upright body is still felled after
        // its catch step or the dip, as at stage 2 (stepKnockdownPending), so
        // the dice keep their falls; the fall now really goes down (the
        // upright push is off while it is decided: balanceV3FallLimp, and the
        // rehold waits 4 s). True: deferred (or dipped only).
                bool deferKnockdownV3(const JPH::Vec3& along);

        // The plan's end line for the bench (first plan end, the re-hit probe)
        // when the controller ends it: `end` = bal3 (the reaction is over),
        // timeout, or the cannot-capture fall.
                void logStaggerPlanEndV3(const char* end, const char* gaveUp = nullptr);

        // The reaction is over (BalanceV3Reaction::step): the plan, which
        // only carried the reflex's posture and clock, ends with it and eases
        // its posture out (stop keeps it).
                void finishBalanceV3Reaction(const char* end);

        // ---- Stage 3: a decided fall really falls (research recovery-q1, 26 Nov) ----
        // The open stage-2 fault: after decideFall cut the root an upright
        // body did not go down, and ~2 s later TOPPLE_REHOLD stood it up. What
        // held it was the upright controller's world-space pelvis force and
        // pelvis/spine torques (physicssystem.cpp composeUprightControl), still
        // applied because the mode stays Standing/Bracing; not the anchor, the
        // root strength or the leg motors (leasing the legs changed nothing).
        bool mBal3SlowRehold = false; // the decided fall is a knockdown or a cannot-capture one

        // A (RECOVERY-DESIGN S3-1): while a fall is decided and nothing
        // recovers it yet (no get-up, no blend back, no stumble catch, not a
        // paralysis), until the mode is Falling/Fallen or 2.5 s pass: no
        // upright push (physicssystem.cpp, both composeUprightControl calls).
                bool balanceV3FallLimp() const;

        // C: no rehold for a knockdown (or cannot-capture) fall before 4 s:
        // Morrowind's knockdown ends in the get-up (roothold.hpp mReholdAfter).
                void noteBalanceV3Fall(const char* cause);
                float balanceV3ReholdAfter() const;

        // B: tip the trunk along the fall (spine, neck, head, as the paralyze
        // push does), or a body whose catch step landed under it crumples
        // straight down onto its knees.
                void tipAlongFall(const RagdollCore::BalanceVec2& direction);

        // A fall or a lost body: no reaction, no step in the air of ours.
                void endBalanceV3Reaction();

        // ==== CANNOT CAPTURE (stage 3) ======================================
        // The controller finds no step, nor chain of mChainSteps steps, that
        // catches the weight during a reaction. First the stumble catch (a
        // knee and a hand along the capture direction, RECOVERY-DESIGN S3-6:
        // balanceV3StumbleCatch); if its judge refuses (too far gone, too
        // tired, moving 60-105 u/s where catches miss), today's fall along the
        // capture direction, as the plan's give-up did (decideFall, the
        // give-up hold that stops the steps, the slump, the tip along the
        // fall; with no upright push while it is decided: balanceV3FallLimp).
        // Keep this the one place that decides it.
                void balanceV3CannotCapture(const RagdollCore::FootfallInput& input);

        // S3-6: the stumble catch as the cannot-capture route. Its "gave up"
        // input (the controller has decided: no after-hit or lean lines) but
        // the 60-105 u/s refusal kept (catches at that speed missed half the
        // time, catch-misses.md); the fall direction is the capture point's.
        // True: the catch owns the feet from the next step (stepStumbleCatch
        // runs ahead of this controller); its "fell" outcome decides the fall.
                bool balanceV3StumbleCatch(const RagdollCore::FootfallInput& input, const RagdollCore::BalanceVec2& direction);

        // Stage 3, once per physics step ahead of the legs' catches (footfall.inl
        // stepAheadOfCatches, so before Footfall, from this step's input).
        // 0: not ours this step (walking under the actor's own input with no
        // reaction: the gait and its catches); 1: ours with nothing to
        // command (at rest and balanced: Footfall's tidy-up runs, the
        // standing, stage and stuck catches do not); 2: commanded (a step, a
        // re-aim or the held clock of a reaction).
        // What stands aside here: the stagger plan's own steps, STEP_NEED, its
        // recovery and give-up margins and the guard step caps (the plan only
        // carries posture and clock: StaggerPlan::carry); the standing, stage
        // and stuck catches and PGC_STUMBLE (no catch runs while this owns the
        // feet); poise debt (reactions.inl beginStaggerPlan).
                int stepBalanceV3Steps(const RagdollCore::FootfallInput& input);

        // ==== motionrecord ====

                void recordMotion(float dt);

        // ==== falls ====
// PassiveRagdollEntry, part 12 of 12: arm joint trace, fall catch and grab, the HUD daze, mantle, kick and settling.
                void traceArmJoints(const RagdollCore::RagdollProfile& profile);

        // Weapon arm range (user 2026-10-02: "the joint limitations just don't
        // allow free movement"). The authored arm limits are a corpse's: the
        // wrist bends 26/20 degrees and rolls 17 (the elbow is a hinge, so the
        // wrist carries all the forearm's roll - a real one rolls ~80), the
        // collarbone 14/11. While the tip controller drives a weapon they open
        // toward a living arm, and close again after. The arm solver clamps to
        // the live limits, so it opens with them.
        // OPENMW_RAGDOLL_ARM_RANGE = "wrist cone, wrist plane, wrist twist,
        // clavicle cone, clavicle plane" radians (first 0 = off).
        bool mWeaponArmRangeOpen = false;
        bool mForearmRollOpen = false; // K2_FOREARM_ROLL's wrist twist open
        bool mHscElbowOpen = false;
        std::optional<std::pair<float, float>> mHscElbowAuthored;
                void updateWeaponArmRange(const RagdollCore::RagdollProfile& profile);

        // A reaching arm gets a shoulder that can actually take it there. The
        // authored cone is sized for a corpse and cannot put a hand in front
        // of the chest or flat on the floor; widening it for everyone was
        // measured to topple a swinging actor and break the walker's stop,
        // because looser shoulders change the whole body's angular momentum.
        // So it is opened per arm, only while that arm has a target.
                void openReachingShoulders(const RagdollCore::RagdollProfile& profile);
                void openDeepFlexionThighs(const RagdollCore::RagdollProfile& profile, float dt);

        // Plant both hands while the body is on the ground and trying to
        // rise. The target is under the shoulder and a little outside it,
        // which is where a hand goes to press a body up, and it is aimed just
        // above the measured ground so the palm rests on the surface instead
        // of starting inside it.
        // Fall protection (user bookmark 9, 2026-10-02: "when characters fall
        // is there a way to make them try to stop the fall? losing balance and
        // going full ragdoll isn't the most natural"). Library
        // ragdollcore/fallprotect from the PGC line (hybrid 0bef73f7a8; offline
        // FALL-01 head landing 237 -> 162 u/s): while the root is released and
        // the body falls, the motors stay on with a protective pose instead of
        // switching off - the arms reach for the head's landing point with the
        // shoulder opened as for a swing, chin tucked on backward falls, spine
        // curled, knees and hips crumpling, soft springs that yield after the
        // first contact - and hand over limp once the body has settled.
        // On by default since FALL-01 (10-02, head speed at 12 u, limp ->
        // protected: side sweep 135 -> 135, back chest 391 -> 375, back sweep
        // 206-262 -> 210, forward throw 378 -> 378, forward sweep 267 -> 203;
        // side falls and forward throws stay limp by the game's policy).
        // OPENMW_RAGDOLL_FALL_PROTECT = 0 = motors off as before.
                static bool fallProtectEnabled();
        // CATCH-02 (2026-10-27; our own design):
        // OPENMW_RAGDOLL_FALL_CATCH2 = "probe aim, arm yield, tone speed u/s,
        // variation, contact tuck rad, probe length u, protect all" (unset =
        // all 0, the catch as before). Probe aim: each hand aims at the
        // surface a ray from its shoulder along its aim finds (walls, steps,
        // crates); arm yield 1: a hand that touches yields alone and only the
        // trunk, head or legs end the brace; protect all 1: side falls and
        // forward throws are protected too (the policy below leaves them limp).
        struct FallCatch2
        {
            float mProbeAim = 0.0f, mArmYield = 0.0f, mToneSpeed = 0.0f, mVariation = 0.0f, mContactTuck = 0.0f;
            float mProbeLength = 90.0f, mProtectAll = 0.0f;
        };
                static const FallCatch2& fallCatch2();
        RagdollCore::FallProtectController mFallProtect;
        RagdollCore::FallProtectCommand mFallProtectCommand;
        bool mFallProtectRunning = false;
        float mFallProtectFloor = 0.0f;
        bool mFallLegSwept = false;
        // The pose bent by the protection, captured at the fall's start: the
        // live animation pose moved under it (PGC: plank-like pivots).
        RagdollCore::RagdollPose mFallBasePose;
        std::array<bool, 2> mFallShoulderOpen{ false, false };
        std::uint64_t mFallProtectCount = 0;

                void restoreFallShoulder(const RagdollCore::RagdollProfile& profile, std::size_t side);

                void stopFallProtect(const RagdollCore::RagdollProfile& profile);

        // Drives the protective pose for this step; false = not falling (the
        // caller does what it did before: motors off or the get-up).
                bool stepFallProtect(float dt, const RagdollCore::RagdollProfile& profile, bool releasedStun = false);

        // Arm behind the back (user bookmark 7, 2026-10-02, claymore duel):
        // logs a hand that stays over 8 units behind the chest for 0.3 s,
        // with what holds it (RAGDOLL_ARM_BEHIND), once per episode.
        std::array<float, 2> mArmBehindTime{ 0.0f, 0.0f };
        std::uint64_t mArmBehindCount = 0;

        // The chest's level forward and the right shoulder, physical.
                std::optional<std::pair<JPH::Vec3, JPH::RVec3>> chestFrontAndShoulder() const;

        // The weapon arm out from behind the back (user bookmark 2026-10-31
        // hub session: "make sure the arm never gets stuck behind the back,
        // sometimes it gets stuck and the npc will try to hit with the sword
        // sticking out the left ribs"; the log: 18 episodes of the
        // longsword hand 8-31 units behind the chest, most while bracing
        // after a topple or a broken guard). Two ways in: the guard is built
        // in the root's frame, and a chest twisted off it put the guard
        // behind the chest (hand 40 units ahead of the facing, 19 behind
        // the chest); or a knock threw the hand back through the wide
        // hand-control shoulder and the guard pulled it forward through the
        // ribs. For NPCs, in the guard and the return to it: the guard is
        // kept `front` units ahead of the chest, and a hand caught behind
        // it for `seconds` is first led out to the side of its shoulder,
        // then back to the guard once it is ahead of the chest again; no
        // attack starts meanwhile (hscArmTrapped). Logs RAGDOLL_ARM_ROUTE.
        // OPENMW_RAGDOLL_ARM_ROUTE = "seconds, front" (seconds 0 = off).
                static const std::array<float, 2>& armRouteSettings();
        float mArmRouteBehind = 0.0f;
        bool mArmRouting = false;
        float mArmRouteTime = 0.0f;
        RagdollCore::SupportBehindTrapState mSupportBehindTrap;
                bool hscArmTrapped() const;
                void routeArmFromBehind(RagdollArmRequest& request, float duration);

                void watchArmsBehind(float dt);

                void updateBraceArms(const RagdollCore::ActiveControllerProfile& profile);

        // PGC-03 D12/D13/E15, support reach: a free hand braces on what is
        // near - on steep ground the hand goes down to the uphill slope
        // (third contact); sliding on very steep ground both hands brace and
        // the crouched body slides down under control (the crawl descent);
        // tipping toward a wall within reach, a hand catches it.
        // OPENMW_RAGDOLL_SUPPORT_REACH = "slope stance share for a hand, crawl
        // degrees, wall reach u, tipping margin u" (unset = off).
        struct SupportReach
        {
            bool mOn = false;
            float mStanceShare = 0.6f, mCrawl = 40.0f, mWall = 35.0f, mMargin = 10.0f;
        };
                static const SupportReach& supportReachSettings();
        // PGC-03 D13, a grab for the ledge just left: for the first `window`
        // seconds of a fall off an edge a free hand reaches for the top of
        // the edge the feet stood on (as far as the arm goes - a grab, not
        // a hang). OPENMW_RAGDOLL_FALL_GRAB = "window s" (unset = off).
                static float fallGrabWindow();
        std::optional<JPH::RVec3> mLastStandPoint; // the ground under the feet, last supported step
        bool mFallGrabbing = false;
        unsigned mFallGrabs = 0;
                void updateFallGrab(const RagdollCore::ActiveControllerProfile& profile);
        bool mCrawling = false;
        std::array<bool, 2> mHillHandPlanted{ false, false };
        std::array<JPH::RVec3, 2> mHillHandHold{ JPH::RVec3::sZero(), JPH::RVec3::sZero() };
        std::array<JPH::Vec3, 2> mHillHandNormal{ JPH::Vec3::sAxisZ(), JPH::Vec3::sAxisZ() };
        unsigned mSupportReaches = 0, mWallCatches = 0, mPersonCatches = 0;
        // The nearest other body within reach (set by the physics system each
        // step): a point on its chest facing this body, and that facing.
        std::optional<std::pair<JPH::RVec3, JPH::Vec3>> mPersonNear;
        // HUD-01 balance (user 10-29: "we need to add some sort of balance
        // visual"): how near the weight is to tipping, 0 (steady) to 1 (at
        // the edge), and which way in the actor's frame (x right, y forward).
        // The capture point (where a step would have to go to stop) from the
        // body's motion without its own walking - a walking body's capture
        // point leads its feet by its speed, which is not a loss of balance.
        // Comfortable within half the stance plus 10 u of the feet's middle,
        // tipping 35 u beyond that.
        // The capture point's offset from the feet's middle (world, flat) and
        // the feet's span.
                std::optional<std::pair<JPH::Vec3, float>> balanceOffset() const;
        // HUD-02 weight cue (user B21, 11-03: "the direction towards which
        // the weight is being shifted over, like the overall body vector, and
        // be under the crosshair"): the same capture point offset, always
        // (walking unscaled), in the actor's frame: { right u, forward u, the
        // tipping edge u (half the stance + 45, where hudBalance reads 1) };
        // all 0 in a jump or a real drop (the situation's airborne alone hid
        // it between a walk's strides, 41 frames in 8 s).
                std::array<float, 3> hudWeightShift() const;
        // K2_BALANCE_SIGIL: the stance as the balance sigil draws it
        // (RagdollCore::balanceSigil); unknown in a jump or a real drop.
                RagdollCore::BalanceSigil hudBalanceSigil() const;
        // The sigil's dazed sense: 1 while a blow's stun holds the body, 0.6
        // through a stagger, else 0.
                float hudDaze() const;
                std::array<float, 3> hudBalance() const;
        // SHOVE-01: while mShoveArms runs, the free hands go to the shoved
        // body's chest (mShoveAt: a point on it and its facing, kept current
        // by the physics system); the push itself lands when they arrive
        // (PhysicsSystem::shovePassiveRagdoll).
        float mShoveArms = 0.0f;
        // K2_SHOVE_ARMS (settled): the weapon hand thrusts too, the arm
        // guarding beside the weapon joins, and a shove at nobody still
        // throws the arms out (mShoveAhead: its facing).
        std::optional<JPH::Vec3> mShoveAhead;
        float mShoveCooldown = 0.0f;
        float mRamCooldown = 0.0f; // BODY_RAM: no second ram for or on this body until 0
        float mRollStrikeBuffer = 0.0f; // ROLL_STRIKE: seconds an attack asked for mid-roll is kept
        const void* mShoveTarget = nullptr;
        std::optional<std::pair<JPH::RVec3, JPH::Vec3>> mShoveAt;
        // SHOVE-03 (user 2026-12-13: "proper shield bashing and shoving"):
        // the shove and the shield bash are moves of the whole body, not a
        // brace's reach. The arms follow RagdollCore::shovePath
        // (shovepath.hpp) - the shove: both hands drawn in to the chest,
        // then extended together; the bash: the shield arm cocked back to
        // its shoulder with the elbow tucked, then punched straight at the
        // upper chest - while the trunk coils and uncoils and the pelvis goes
        // back and then forward with it (swingHipsAndWeight), and a foot
        // takes a short drive step commanded through Footfall into the
        // strike (stepShoveFootwork; the shield side's foot for a bash, the
        // one further back for a shove; only from a stand - a body already
        // walking keeps its own steps). The lunge starts with the strike,
        // and the push lands when a hand arrives with the strike under way,
        // at the strike's end at the latest (PhysicsSystem::stepPendingShoves).
        // Walls, slopes, crawling and getting up reach as before.
        // OPENMW_RAGDOLL_SHOVE_PATH = "on, bash wind-up s, bash strike s,
        // bash recover s, shove wind-up s, shove strike s, shove recover s"
        // (on in the code; on 0 = the brace's reach of before: the hands
        // straight to the chest, the lunge at once, the push when a hand
        // arrives or after OPENMW_RAGDOLL_SHOVE's `hands` s).
        struct ShovePathSettings
        {
            bool mOn = true;
            std::array<float, 3> mBash{ 0.16f, 0.12f, 0.3f };
            std::array<float, 3> mShove{ 0.12f, 0.14f, 0.28f };
        };
                static const ShovePathSettings& shovePathSettings();
        float mShoveTime = -1.0f; // s into the path; < 0: none (or the brace's reach)
        bool mShoveBash = false; // the path is the shield bash's
        float mShoveLunge = 0.0f; // s of lunge waiting for the strike
        // The drive step: 0 not asked, 1 asked of Footfall last step, 2 in
        // the air, 3 landed or not taken.
        int mShoveStep = 0;
        std::size_t mShoveStepSide = 0;
        float mShoveArmLength = 60.0f; // the shoving arm's length (u), for the pelvis' travel
        // The hands when the move began, from their shoulders in the path's frame.
        std::array<std::optional<RagdollCore::ShovePoint>, 2> mShoveStart;
                bool shovePathRuns() const { return mShoveTime >= 0.0f && mShoveArms > 0.0f; }
        // The path is in its wind-up (the strike has not begun).
                bool shovePathWindingUp() const;
        // The path's kind, times and arms as RagdollCore::shovePath reads them.
                RagdollCore::ShovePathInput shovePathTimes() const;
        // Starts the path (a bash with the shield up); its length in s.
                float beginShovePath();
                void endShovePath();
        // The path's line to the target (flat, unit): toward mShoveAt, or the facing.
                JPH::Vec3 shovePathForward() const;
        // The trunk's turn (rad, as mSwingHipTurn) and the pelvis' travel
        // toward the target (world, u) the path asks now; 0 outside one.
                std::pair<float, JPH::Vec3> shoveHipsAndDrive() const;
        // The arm's hand and elbow on the path now, for a hand at `hand`
        // driving at `aim` (world); `weight`: the request's share. None:
        // the path does not move this arm.
                std::optional<RagdollCore::BraceHandTarget> shovePathHandTarget(std::size_t side,
                    const RagdollArmChain& arm, JPH::RVec3Arg shoulder, JPH::RVec3Arg hand, JPH::RVec3Arg aim,
                    float& weight);
        // SHOVE-03, one physics step of the drive step, ahead of the catches
        // (stepAheadOfCatches): true while it commands Footfall.
                bool stepShoveFootwork(const RagdollCore::FootfallInput& input);
        // SPELL-TOUCH LIVE PALM: while active, the casting hand reaches out
        // toward the aimed target so touch magic physically connects.
        float mLivePalmTime = 0.0f;
        std::optional<std::pair<JPH::RVec3, JPH::Vec3>> mLivePalmAt;
        // The shoving hand nearest the chest it goes to (u; none: no shove).
                std::optional<float> shoveHandGap() const;
        std::array<bool, 2> mSupportReaching{ false, false };
                void updateSupportReach(const RagdollCore::ActiveControllerProfile& profile);

        // PGC-03 E14, the mantle: walking into a ledge between `low` and `high`
        // units above the ground (too high to step), the hands go to its top
        // (reach), the body is pulled up and over (the capsule rises on an
        // arc, up first then forward, the soft root riding it, the legs
        // tucked), then stands on the top. The walk request is held meanwhile.
        // OPENMW_RAGDOLL_MANTLE = "low u, high u, reach s, pull s, stand s"
        // (unset = off).
        struct MantleSettings
        {
            bool mOn = false;
            float mLow = 36.0f, mHigh = 110.0f, mReach = 0.25f, mPull = 0.6f, mStand = 0.3f;
        };
                static const MantleSettings& mantleSettings();
        // PGC-03 E15, crawling down a drop (the mantle in reverse): sneaking
        // toward a drop of `low`-`high` units, the body crouches at the edge
        // with both hands on it (reach), is lowered over and down while the
        // hands hold the edge (lower), and stands at the bottom - instead of
        // stepping off. Walking or running off still drops. The player only.
        // OPENMW_RAGDOLL_CRAWL_DOWN = "low u, high u, reach s, lower s, stand s"
        // (unset = off).
                static const MantleSettings& crawlDownSettings();
        enum class MantlePhase
        {
            None,
            Reach,
            Pull,
            Stand
        };
        bool mMantleDown = false; // crawling down rather than climbing up
        float mMantleReachTime = 0.25f, mMantlePullTime = 0.6f, mMantleStandTime = 0.3f;
        unsigned mCrawlDowns = 0;
        MantlePhase mMantlePhase = MantlePhase::None;
        float mMantleTime = 0.0f, mMantlePush = 0.0f;
        JPH::RVec3 mMantleEdge = JPH::RVec3::sZero(); // on the top surface, at the edge
        JPH::RVec3 mMantleStart = JPH::RVec3::sZero(); // the capsule at the start
        JPH::Vec3 mMantleDirection = JPH::Vec3::sAxisY();
        float mMantleTop = 0.0f;
        unsigned mMantles = 0;
        unsigned mFeetLeashSteps = 0;
        // TURN_LEASH: the request's last heading, and how long the leash still holds.
        std::optional<float> mTurnLeashHeading;
        float mTurnLeashTime = 0.0f;
        float mLeashUneven = 0.0f; // seconds left of "the capsule is climbing or descending"
                bool mantling() const;
                void updateMantle(float dt, const RagdollCore::ActiveControllerProfile& profile);
        // Where the capsule is during the pull: up first, then over the top.
                std::optional<JPH::RVec3> mantleCapsule() const;

        // Parkour Framework — Wall-Running & Wall-Kick (100+ Agility/Acrobatics,
        // or 70+ for Khajiit/Argonian). Probes left/right vertical walls while
        // airborne at sprint speed, glides along the wall tangent, and kicks off
        // diagonally away when jumping or leaving the wall.
        bool mWallRunActive = false;
        int mWallRunSide = 0; // -1 = left wall, +1 = right wall
        float mWallRunTime = 0.0f;
        float mWallRunMaxTime = 1.2f;
        float mWallRunCooldown = 0.0f;
        float mWallRunSpeed = 0.0f;
        JPH::Vec3 mWallRunNormal = JPH::Vec3::sZero();
        JPH::Vec3 mWallRunTangent = JPH::Vec3::sZero();
        JPH::RVec3 mWallRunPos = JPH::RVec3::sZero();
                bool wallRunning() const;
                std::optional<JPH::RVec3> wallRunCapsule() const;
                void updateWallRun(float dt);

                std::optional<float> projectRecoveryReference();

        // Get-up lunge (user bookmark 6, 2026-09-30: "when standing up ... one
        // leg should come forward to help lift up the character - currently he
        // stands up with both legs straightened"). Over the middle of the rise
        // (the pelvis between 35% and 85% of the leg's reach above the floor)
        // the lead leg's foot is set forward of the clip's by up to this share
        // of the leg, and the two-bone solve bends that knee forward: a foot
        // planted in front to push up from. OPENMW_RAGDOLL_GETUP_LUNGE =
        // share of the leg (0 = off). On at 0.45: the trace shows it shaping
        // ~1.3 s of the rise (pelvis 28-57 of a 70-unit leg); knockdown and
        // KNOCKRUN x2: 0 re-falls in 10 get-ups either way.
        unsigned mGetUpLungeSteps = 0;
        unsigned mLungeTraceStep = 0;
        // Jump tuck (user bookmark 5, 2026-09-30: "jumping looks like floaty
        // vanilla jumping, we need something better"): airborne in a jump the
        // feet draw up under the body (knees bend forward) and reach back down
        // as the fall speeds up, ready for the landing.
        // OPENMW_RAGDOLL_JUMP_TUCK = feet raised by this share of the leg (0 = off).
        // 0.3 (hooked into the locomotion drive branch, where jumps run):
        // JUMP-01 x2 knee bend in the air 51-53 -> 74-77 deg (high jump),
        // failures 4,4 -> 3,3.
        float mJumpAirTime = 0.0f;
        // JUMP_POSE (user B17, 11-03: "we just need better jump animations";
        // the even tuck folded both shins back under straight thighs, a
        // kneeling doll in the air): the tuck folds at the hips instead -
        // each foot goes toward a point `fwd` of the leg in front of its hip
        // and `drop` of it below (knees up and forward, as ACRO-01's roll
        // tuck). A jump that travels forward (60 u/s or more, within 60 deg
        // of the facing) leaps: the leg whose foot was ahead goes `lead` of
        // the leg further along the travel, the other stays long behind,
        // `trail` of the leg back and nearly straight. Both fade with the
        // tuck (the fall, the landing reach), so the feet come under the body
        // to land. OPENMW_RAGDOLL_JUMP_POSE = "fwd, drop, lead, trail"
        // (unset = off: the old tuck).
                static const std::array<float, 4>& jumpPoseSettings();
        int mJumpLeadLeg = -1; // 0 left, 1 right; -1 none yet this jump
        // PGC-03 C8, the legs reach for the ground: in the last `window`
        // seconds before the situation's predicted touchdown the jump tuck
        // lets go (it otherwise only fades with the fall speed, so a low jump
        // landed on tucked legs) and the feet reach ahead along the travel
        // by up to `forward` leg lengths, to land in front of the body.
        // OPENMW_RAGDOLL_LANDING_REACH = "window s, forward" (unset = off).
                static const std::array<float, 2>& landingReachSettings();
        // A jump or a real drop, not a step off a bump. The situation reads
        // airborne whenever no foot touches and the lowest is 6 u up or the
        // capsule left the ground: on rough ground (the dungeon, user 10-29:
        // "very hard to stay in a combat stance ... sudden slow downs") that
        // was true for moments all the time - the player's landing reach fired
        // 607 times in 7.7 min at touchdown speeds of 112-121 u/s, letting the
        // stance go, and the capsule followed the body after 0.1 s of it (the
        // slowdowns). A real drop: a jump, or 0.15 s up with a touchdown of
        // 200 u/s or more (a 32 u fall; a 40 u ledge lands at 224).
        // 260 u/s since 10-30 (a 54 u fall): the 10-30 play still reached for
        // landings 114 times in 10.7 min, 92 of them no jump - running flights
        // and bumps touching down at 200-225 u/s (median 223), the user's "legs
        // go crazy" and "steps ... suddenly overshoot". The air time stays
        // 0.15 s: at 0.25 s running off LEDGE-01's 120 u ledge fell 3 of 6
        // (0.15 s: 0 of 3, build 88 0 of 4).
        // OPENMW_RAGDOLL_REAL_DROP = "air s, touchdown u/s" (0,0 = the old
        // reading).
                bool inRealDrop() const;
                float landingReachNow() const;
        unsigned mLandingReaches = 0;
        bool mLandingReaching = false;
                void applyLandingReach(RagdollCore::RagdollPose& drive);
        bool mJumpTakeoffCaptured = false;
        bool mJumpSingleLegTakeoff = false;
        int mLastJumpLeadLeg = -1;
        float mJumpSinceLastLand = 10.0f;
        std::array<JPH::Vec3, 2> mJumpStartFootFromHip{ JPH::Vec3::sZero(), JPH::Vec3::sZero() };
        std::array<float, 2> mJumpStanceFwd{ 0.0f, 0.0f };
                void applyJumpTuck(RagdollCore::RagdollPose& drive, float dt);
        // Contralateral runner/jumper arm shaping on free 3rd-person and
        // 1st-person arms during jumps so Morrowind's 90-degree airplane-arm
        // jump clip never T-poses or extends an elbow across the 1st-person view.
                void applyJumpArms(RagdollCore::RagdollPose& drive);
        // Phase 3 physical swimming clock: Morrowind's swim* animation clips
        // already author horizontal prone kicks & arm strokes in the pitched
        // body frame; keep only the buoyant tread clock active here so world-Z
        // IK never fights the pitched swim skeleton or pulls arms behind the back.
                void applySwimPose(RagdollCore::RagdollPose& /*drive*/, float dt);
        // KICK-01 (user 11-03 bookmark 13: "lets make mouse button click to be
        // a kick :) with good pushback"; the middle button, user 11-03). The
        // kicking leg (the right; the left when the right is the one standing
        // under the body) is drawn up, driven out at the target's middle and
        // drawn back, over the pose Footfall wrote - nothing else of the
        // stepping changes, and only while a kick runs. Its hip and knee
        // springs are `stiffness` x Footfall's during the kick, and the leg's
        // muscles pull the foot to the same points (`drive` Hz, a spring on
        // the foot and shin with the pelvis pushed the other way, so the body's
        // momentum is unchanged; KICK-01: with the pose alone the foot rose
        // 18 u and never reached a body 62 u away). The blow lands when the
        // foot touches the target (PhysicsSystem::stepKicks).
        // KICK-02 (user 2026-12-13, kicking back in play): the whole body
        // takes part. The foot follows RagdollCore::kickPath (kickpath.hpp:
        // the weight over the standing foot, a high chamber, straight at the
        // aim, drawn back and set down), and Footfall is commanded for the
        // kick's time (stepKickFootwork): its clock held, the kicking foot a
        // swing of the kick's length that lands on a point a little ahead of
        // its hip, the standing leg holding the pelvis with the path's lean.
        // The kick waits for both feet to be down and the body to slow
        // (`plant` u/s, at most `wait` s) and the actor's own movement is
        // held meanwhile; a blow on the kicker ends it there.
        // OPENMW_RAGDOLL_KICK = "on, reach u, cone deg, chamber s, strike s,
        // recover s, push u/s, push kg, cooldown s, fatigue x attack,
        // stiffness, drive Hz, steady carry u/s, plant u/s, wait s" (off in
        // the code; on 0 = X does nothing; steady carry 0 = every victim is
        // thrown and felled as one off balance, the kick of 11-17).
        struct KickSettings
        {
            bool mOn = false;
            float mReach = 90.0f, mCone = 45.0f, mChamber = 0.14f, mStrike = 0.16f, mRecover = 0.3f;
            float mSpeed = 240.0f, mMass = 14.0f, mCooldown = 0.9f, mFatigue = 3.0f, mStiffness = 1.6f;
            float mDrive = 6.0f;
            float mSteadyCarry = 120.0f; // RagdollCore::PushKickSettings::mSteadyCarryCap
            float mPlantSpeed = 90.0f, mPlantWait = 0.6f;
        };
                static const KickSettings& kickSettings();
        // 12-22 (user: "it doesnt work half of the time": 35 kicks started, 6 landed, 7 more refused
        // for fatigue): a press waits for the body (a cooldown, a stun) instead of being lost, a
        // tired kick is weaker instead of none, a foe just out of the leg's reach is stepped up to,
        // and a body that will not plant kicks anyway.
        float mKickBuffer = 0.0f; // s left of a press that could not kick yet
        std::optional<bool> mKickBufferRight; // the leg it asked for (unset: the free one)
        float mKickPower = 1.0f; // under 1 when tired
        float mKickStepIn = 0.0f; // u the standing foot steps toward the foe first
        bool mKickSteppedIn = false;
        float mKickGap = 0.0f; // u to the target when the kick began; 0 none
        JPH::RVec3 mKickFrom = JPH::RVec3::sZero(); // the body as its step-in began
        float mKickTime = -1.0f; // s into the kick; < 0 none
        float mKickCooldown = 0.0f;
        bool mKickRight = true;
        bool mKickLanded = false;
        bool mKickSprings = false; // the kick leg's springs are raised
        const void* mKickTarget = nullptr; // LiveCellRefBase of the target, or none
        std::optional<JPH::RVec3> mKickAim; // world point the foot drives at
        float mKickFootSpeed = 0.0f; // the foot's peak speed in the strike (u/s)
        unsigned mKickCount = 0, mKickHitCount = 0;
        // KICK-02: the leg is up (Footfall swings it, or Footfall is not
        // stepping this body); until then the kick's clock waits at 0.
        bool mKickSwung = false;
        bool mKickSwingAsked = false; // Footfall was asked for the swing last step
        float mKickWait = 0.0f; // s waited for the feet and the body's speed
        float mKickFootworkAge = 0.0f; // s since stepKickFootwork ran
        float mKickCost = 0.0f; // the fatigue this kick cost
        std::optional<RagdollCore::KickPoint> mKickStart; // the foot when the leg took over (model units)
        // This step's point for the leg's muscles (applyKickLeg sets it,
        // PhysicsSystem's driveKickFoot pulls to it): the path's, in the
        // strike its end; model units from the hip.
        std::optional<RagdollCore::KickPoint> mKickFootPoint;
                bool kicking() const;
                bool kickStriking() const;
                const RagdollLegChain* kickLeg() const;
        // Back to Footfall's springs (as applyFootfallLibrarySprings sets them).
                void restoreKickSprings();
                void endKick();
        // The kick's durations as RagdollCore::kickPath reads them.
                RagdollCore::KickPathInput kickPathTimes() const;
        // KICK-02, one physics step of the kick's hold on the feet, ahead of
        // the catches (stepAheadOfCatches): true while it commands Footfall.
                bool stepKickFootwork(const RagdollCore::FootfallInput& input);
        // The leg's pose for the kick's time (PhysicsSystem::stepKicks keeps
        // the time and ends it).
                void applyKickLeg(RagdollCore::RagdollPose& drive);
        // AERIAL-01 (user 2026-12-13: "more agile/acrobatic aerial attacks";
        // ragdollcore aerialstrike.hpp). A strike wound up or cut in a jump
        // takes the legs and the trunk with it, over the jump's own pose:
        // the knees tuck and the trunk coils away in the wind-up, the trunk
        // turns into the cut and the legs are thrown against it, and a cut
        // coming down on the way down is the plunge (arched, then folded
        // over trailing legs). By Acrobatics: half the shape with none, all
        // of it at 125 x the fatigue term (acroSkill). The kick key in the
        // air is the flying kick: the leading leg at the target (or along
        // the travel), the other tucked, the trunk back; its blow is the
        // ground kick's, with the closing speed as the push kick's run-in.
        // All of it is gone `clear` s before the predicted touchdown, faded
        // over `fade` s before that, so the landing reach, the plunge's
        // crouch and the drop roll get the jump's own legs; a flying kick
        // ends there. The actor's facing is never turned: trunk and legs.
        // OPENMW_RAGDOLL_AERIAL = "on, amount, clear s, fade s, flying kick"
        // (on in the code; on 0 = all of this off, the jump pose and the
        // kick's refusal in the air as before; amount x the shape, 0-2;
        // flying kick 0 = the kick key does nothing in the air, as before).
        struct AerialSettings
        {
            bool mOn = true;
            float mAmount = 1.0f;
            float mClear = 0.25f, mFade = 0.15f;
            bool mFlyingKick = true;
            // A flying kick that has not landed keeps its leg out while the
            // flight lasts (RagdollCore::stepAerialKickTime).
            bool mKickHold = true;
        };
                static const AerialSettings& aerialSettings();
                RagdollCore::AerialFade aerialFade() const;
        // In a jump (or a drop off a ledge) on a held root, the situation
        // airborne: not a roll, a mantle, a wall run, a knockdown or a fall
        // as a ragdoll. Reads false with the switch off.
                bool aerialJumpNow() const;
        float mAerialPresence = 0.0f; // RagdollCore::stepAerialPresence
        RagdollCore::AerialRoute mAerialRoute;
        float mAerialAmount = 1.0f; // the strike's own share (a jab's less)
        // This step's shape and its weight as applied (the sample's, moved
        // at most 12.5 a second: a hold lost in one step eases out in 0.08 s).
        RagdollCore::AerialStrikeSample mAerialSample;
        float mAerialWeight = 0.0f;
        float mAerialKickPitch = 0.0f; // a flying kick's trunk pitch this step
        // This jump: the feet have been off the ground 0.1 s; a foot came
        // down (or onto something) after that - nothing more until it ends.
        bool mAerialFlown = false, mAerialSpent = false;
        bool mAerialLogged = false; // RAGDOLL_AERIAL_STRIKE was logged for this strike
        unsigned mAerialStrikes = 0;
        // Once a physics step, after the arm targets (the planners' stages)
        // and before the pose is composed.
                void stepAerialStrike(float dt);
        // The legs, over the jump tuck (the trunk goes in with the weapon's
        // chest turn, applySwingBodyPose).
                void applyAerialStrikeLegs(RagdollCore::RagdollPose& drive);
        bool mKickFlying = false; // this kick is a flying kick
                RagdollCore::AerialKickInput aerialKickInput() const; // its times, skill, fade and flight left
                bool flyingKickReady() const; // the kick key now throws one
                bool flyingKickHolds() const; // a running one still has the legs
                void applyFlyingKick(RagdollCore::RagdollPose& drive);
                void applyGetUpLunge(RagdollCore::RagdollPose& drive, float dt = 1.0f / 60.0f);

        // Write both requested arms into pose. A request whose target cannot
        // be expressed in the model frame is dropped rather than left to push
        // a stale point; an unreachable one is kept, because a brace aimed
        // past the floor is exactly how a brace is aimed.
        // Swing rig v2, pose synthesis step 1 (design section 2): the chest
        // turns and leans with the weapon. The turn is spread up the spine
        // (a third per body for three), the chest carries the shoulders, arms
        // and weapon, and the neck and head keep facing the target. Applied
        // before the arm targets, which re-solve from the moved shoulders.
        // The pose the arm solve measures the collarbone in. It solves the arm
        // about the base pose's collarbone and the result is driven from the
        // drive pose's: when the chest turn went into the drive pose alone,
        // the arm was solved about an unturned collarbone and driven from a
        // turned one, and the hand missed by the turn (CHAMBER-01 no-lag: the
        // chamber hand 10 units and the blade 34 degrees off, exact with no
        // turn). Hand control turns the base the same way.
        RagdollCore::RagdollPose mArmSolveBase;
        std::array<float, 4> mTrunkLast{}; // twist, lead twist, lean, roll last applied (the trunk's hand-over)
        float mTrunkTakeover = 1.0f; // seconds since hand control or the tip controller took the trunk
        // Hybrid Kimodo combat/stance/reactive/crouch body-overlay state.
        // Advanced strictly once per physics step in stepWeaponSwing (never in applySwingBodyPose).
        std::string mHscActiveLineName;
        float mHscRecoverElapsed = 0.0f;
        float mStanceTrackClock = 0.0f;
        static float k2StanceSteady();
        RagdollCore::StanceFade mStanceFade;
        float mRecordedStanceWeight = 0.0f;
        float mRecordedStanceTurnDeg = 0.0f;
        float mShieldBlockTrackTimer = 0.0f;
        // SHIELD_CLIPS (round 7 clips, 18 Dec): the clip a blow blocked on the shield plays on
        // the trunk, picked in reactions.cpp by the blow's line and force; the seconds left of
        // it and its whole length, how far into the clip it plays, its weight.
        const RagdollCore::MotionTrack* mShieldBraceTrack = nullptr;
        float mShieldBraceTimer = 0.0f;
        float mShieldBraceLength = 0.0f;
        float mShieldBraceWeight = 0.0f;
        float mParryRecoilTrackTimer = 0.0f;
        float mCastTrackTimer = 0.0f;
        float mCrouchDownTrackTimer = 0.0f;
        bool mWasCrouchedForTrack = false;
        bool mHscStrikeFromRoll = false;
        float mDuckSlipTimer = 0.0f;
        float mDuckSlipDuration = 0.52f;
        float mSinceGetUp = 1e6f;
        struct CombatOverlayChoice
        {
            const RagdollCore::MotionTrack* mTrack = nullptr;
            float mS = 0.0f;
            float mTrunkWeight = 0.0f;
            float mFreeLeftArmWeight = 0.0f;
            float mFreeRightArmWeight = 0.0f;
            bool mMirrorX = false;
            bool mIsStrike = false;
            bool mIsStance = false;
            float mStrikeShare = 0.0f; // the strike's own part of mTrunkWeight
            float mStanceShare = 0.0f; // the battle stance's, under a strike too (they hand over, never drop to 0)
        };
                CombatOverlayChoice resolveCombatMotionTrackOverlay() const;
                void applyCombatMotionTrackOverlay(RagdollCore::RagdollPose& pose, const CombatOverlayChoice& choice);
        // The overlay clip's hips: where its pelvis is against its guard. The overlay itself bends the spine only,
        // and a guard's weight shift and a cut's step-in are in the hips (filmed 12-16: the guard stood still).
        // World units; stepped once a physics step in swingHipsAndWeight, the drop goes to the legs' crouch.
        struct CombatOverlayHips
        {
            JPH::Vec3 mShift = JPH::Vec3::sZero(); // horizontal
            float mDrop = 0.0f; // down
            float mTurn = 0.0f; // radians, right positive (the battle stance's only: a strike's is the wheel's)
        };
        CombatOverlayHips mCombatHips;
        // World-space torso-up vector commanded by the active combat overlay
        // (strike bow or duck-slip weave) so the upright controller assists
        // intentional combat torso lean instead of wrestling the chest vertical.
        std::optional<JPH::Vec3> mCombatCommandedTorsoUp;
                void stepCombatOverlayHips(float duration);
        // How much of a strike clip the body gives: (trunk weight, share of the clip's hips), by the weight swung.
        // A dagger is the arm's; a two-hander is thrown with the whole body (filmed 12-16: at one weight for all,
        // 0.48, a warhammer's smash bent the trunk 7 degrees and the hips did not drop).
                std::pair<float, float> strikeCommitment() const;
                float strikeHeaviness() const; // 0 a shortsword, 1 a claymore and up
        // How well the feet hold the body for a big swing, 0-1 (from the capture margin; lost at once, won back slowly).
        float mStrikeFooting = 1.0f;
        float mStrikeSettled = 1.0f; // the same without the walking speed: 0 while the feet are busy with anything else
                const RagdollCore::RagdollPose& armSolveBase(const RagdollCore::RagdollPose& base);
                void applySwingBodyPose(RagdollCore::RagdollPose& pose);
                void applyArmTargets(RagdollCore::RagdollPose& pose, const RagdollCore::RagdollPose& base);

        // How far a wrist sits outside its own joint limits, degrees (-1 =
        // unknown): in the measured pose, or in the commanded one.
                float wristOutsideDegrees(const std::optional<RagdollArmChain>& arm, const RagdollCore::RagdollPose* command) const;
        // Dev diagnostic (OPENMW_RAGDOLL_WRIST_LIMIT_TRACE): how far each
        // measured wrist sits outside its own joint limits, in degrees.
                void traceWristLimits(const RagdollCore::RagdollPose& pose) const;

                void applyWeaponFixtureYaw(RagdollCore::RagdollPose& pose) const;
        std::optional<RagdollCore::SupportEstimate> mSupportEstimate;
        std::optional<RagdollCore::ActiveControllerInput> mControllerInput;
        std::optional<RagdollCore::ActiveControllerOutput> mControllerOutput;
        PassiveRagdollStepQuality mStepQuality;
        RagdollCore::SettledPelvisHeightTracker mPelvisHeightTracker;
        RagdollCore::SettledPelvisHeightOutput mPelvisHeightOutput;
        std::optional<RagdollCore::UprightControllerInput> mUprightControllerInput;
        std::optional<RagdollCore::UprightControllerOutput> mUprightControllerOutput;
        std::optional<RagdollCore::UprightControllerOutput> mAppliedUprightControllerOutput;
        bool mUprightUseJointSupport = false;
        bool mUprightLocomoting = false;
        bool mUprightRequireInternalAngular = false;
        RagdollCore::ActiveRagdollController mController;
        JPH::Vec3 mPelvisLocalUp = JPH::Vec3::sAxisZ();
        JPH::Vec3 mTorsoLocalUp = JPH::Vec3::sAxisZ();
        JPH::Vec3 mTorsoLocalForward = JPH::Vec3::sAxisY();
        JPH::Vec3 mPelvisLocalForward = JPH::Vec3::sAxisY();
        // The body was powered in a pose that does not stand (a death or
        // knockdown clip): the axes above follow the animation until it does.
        bool mObservationAxesFromAnimation = false;
        float mObservationUprightTime = 0.0f;
        // Signed angle from the heading gameplay still believes in to where
        // the physical pelvis is actually pointing, in radians. Near +-pi
        // means the visible body lies the opposite way round from the actor
        // that is about to play a get-up animation through it.
        float mHeadingError = 0.0f;
        JPH::Vec3 mTargetHorizontalVelocity = JPH::Vec3::sZero();
        // Gameplay request as queued by the actor; mTargetHorizontalVelocity
        // is the steering filter's command derived from it each fixed step.
        JPH::Vec3 mRawTargetHorizontalVelocity = JPH::Vec3::sZero();
        JPH::Vec3 mRawFacingRequest = JPH::Vec3::sZero();
        bool mLocomotionInterrupted = false;
        RagdollCore::LocomotionSteering mSteering;
        std::optional<JPH::RVec3> mSynchronizedActorPosition;
        std::optional<JPH::RVec3> mPreviousSynchronizedActorPosition;
        bool mPoweredReferencePlaced = false;
        bool mControllerObservationInitialized = false;
        std::vector<RagdollCore::GroundContactObservation> mStepContacts;
        std::mutex mContactMutex;
        RagdollCore::WeaponContactEventQueue mPendingWeaponContacts;
#ifdef OPENMW_RAGDOLL_DEV_API
        struct ContactWindowObservation
        {
            std::uint64_t mPhysicsStep = 0, mSwingIdentity = 0;
            std::uint64_t mActorSerial = 0, mLifecycleEpoch = 0;
            std::optional<std::uint32_t> mWeaponBodyIdentity;
            MWMechanics::RagdollAttackState mAttack;
            bool mNativeOwned = false, mOverflow = false;
            std::vector<RagdollCore::WeaponContactEvent> mContacts, mStrikes, mDispatches;
            std::vector<std::uint64_t> mPhysicalHitIds;
        };
        const bool mContactWindowAuditEnabled = [] {
            const char* flag = RagdollCore::tuningText("OPENMW_RAGDOLL_CONTACT_WINDOWS");
            return flag && std::string_view(flag) == "1";
        }();
        std::vector<ContactWindowObservation> mContactWindowObservations;
        std::uint64_t mContactWindowsEvictedCount = 0;
#endif
        RagdollCore::WeaponStrikeFilter mWeaponStrikeFilter;
        // DMG-01: deterministic one-strike selection for localized hits. All
        // qualifying observations for a target actor in the earliest step are
        // aggregated, so callback order cannot decide which body was hit.
        RagdollCore::LocalizedStrikeAggregator mLocalizedStrikes;
        bool mConnectConfigured = false;
        AttackStage mHscTraceStage = AttackStage::Guard; // HSC_TRACE: the stage last logged
        float mHscSinceCut = 1e9f; // seconds since hand control's last cut stage (CONNECT-01)
        bool mHscWasCut = false;
        // Capsule strikes (ALPHA 1.0 gate, CREATURE-01): the actors without a
        // powered body this cut has already struck.
        std::uint64_t mHscCutSerial = 0;
        std::uint64_t mCapsuleStruckSwing = 0;
        std::vector<const void*> mCapsuleStruck;
        // Gore (stage 6, OPENMW_RAGDOLL_GORE): blood bursts to spawn on the
        // main thread, and bleeding wounds (a body, a point on it, seconds
        // left, until the next drop, severity).
        struct BloodBurst
        {
            JPH::RVec3 mPoint;
            float mScale = 1.0f;
        };
        struct Bleed
        {
            std::size_t mBody = 0;
            JPH::Vec3 mLocalPoint = JPH::Vec3::sZero();
            float mRemaining = 0.0f, mNextDrop = 0.0f, mSeverity = 0.0f;
        };
        std::vector<BloodBurst> mPendingBlood;
        std::vector<Bleed> mBleeds;
        std::uint64_t mFeintCount = 0; // diagnostics
        std::optional<JPH::RVec3> mGuardThreatLatch; // an NPC block's held line (C3)
        RagdollCore::ContactDamageTracker mContactDamage{ contactWorkProfileFromEnvironment() };
        // WPN-07: one counted hit per target per cooldown window. Sits on top
        // of the swing/contact aggregation so a blow that keeps touching cannot
        // charge condition, skill or reactions more than once.
        RagdollCore::StrikeCooldown mStrikeCooldown;
        // Per-hand boxing cooldowns so fast 1-2 jab-cross-hook combos connect
        // cleanly instead of swallowing the off-hand follow-up punch.
        RagdollCore::StrikeCooldown mLeftFistCooldown;
        RagdollCore::StrikeCooldown mRightFistCooldown;
        std::uint64_t mLastFistHitStep = 0;
        std::uint64_t mLastFistHitTarget = 0;
        // CLASH-V2: blade-on-blade contacts are gated apart from blows.
        RagdollCore::StrikeCooldown mClashCooldown;
        std::map<std::uint64_t, std::pair<JPH::SubShapeIDPair, JPH::uint>> mStepWeaponResponses;
        std::vector<std::uint64_t> mWeaponContactVictimsStep;
        // Region of each ragdoll body, snapshotted when the body was built so
        // a contact callback never reads a mutable profile.
        std::vector<RagdollCore::AnatomicalRegion> mBodyRegions;
        std::optional<RagdollCore::WeaponContactEvent> mLastConsumedWeaponContact;
        std::optional<RagdollCore::WeaponContactEvent> mLastConsumedWeaponStrike;
        std::uint64_t mWeaponContactIdentity = 0;
        std::uint64_t mCurrentContactPhysicsStep = 0;
        float mContactStepDuration = 1.0f / 60.0f;
        std::uint64_t mConsumedWeaponContactCount = 0;
        std::uint64_t mConsumedWeaponStrikeCount = 0;
        std::uint64_t mConsumedWeaponDamageCount = 0;
        std::uint64_t mConsumedWeaponDefenseOutcomeCount = 0;
        std::uint64_t mConsumedWeaponCooldownSuppressedCount = 0;
        std::optional<RagdollCore::PhysicalDefenseResult> mLastPhysicalDefense;
        float mLastWeaponRedirectImpulse = 0.0f;
        bool mGuardActive = false;
        bool mSliceConfigured = false;
        // M7 clash table: seconds this body cannot start a cut or hold a
        // guard after losing a clash (knockaway, broken guard).
        float mClashLockout = 0.0f;
        std::uint64_t mGuardStartPhysicsStep = 0;
        // AI guard: the enemy swing already decided, when to raise, when to lower.
        std::uint64_t mAiGuardDecidedSwing = 0;
        float mAiGuardHoldFor = 0.0f; // AI-02 item 2: the AI's guard hold (requestRagdollAiGuard)
        // AI_PARRY: the attacker whose cut this guard waits for (compared with
        // this step's threat only, never dereferenced once it is not), and the
        // wait left.
        const PassiveRagdollEntry* mAiParryWait = nullptr;
        float mAiParryWaitLeft = 0.0f;
        const void* mAiGuardDecidedAttacker = nullptr;
        float mAiGuardRaiseIn = -1.0f;
        float mAiGuardLowerIn = -1.0f;
        float mAiGuardCooldown = 0.0f;
        // Blows taken lately (updateAiGuard's learning), decaying, and by the
        // attacker's wheel line (eighths of the wheel, attack angle).
        float mAiHitsTaken = 0.0f;
        std::array<float, 8> mAiLineHits{};
        JPH::Vec3 mGuardForward = JPH::Vec3::sAxisY();
        float mLastImpactFraction = 0.0f;
        float mLastAuthoredDamage = 0.0f;
        float mLastFinalDamage = 0.0f;
        bool mLastDamageBlocked = false;
        std::uint64_t mOtherRagdollContacts = 0;
        // Leg-against-leg self contacts since the last kinematic root update
        // (diagnostic for a swing leg held back by the stance leg).
        std::uint32_t mLegSelfContacts = 0;
        float mLegSelfContactDepth = 0.0f;
        float mHorizontalBodyWidth = 0;
        MWRender::JoltDebugDrawer* mDebugDrawer = nullptr;
        SurfaceQuery mSurfaceQuery;
        bool mSurfaceWaterWalk = false;
        struct GroundProbeCache
        {
            double mX = 0.0, mY = 0.0, mRef = 0.0;
            bool mValid = false;
            std::optional<std::pair<JPH::RVec3, JPH::Vec3>> mHit;
        };
        mutable GroundProbeCache mGroundProbeCache;
        RagdollCore::RagdollTelemetry mPostStepTelemetry;
        std::uint64_t mSerial;
    };
}

#endif
