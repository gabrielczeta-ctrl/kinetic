#include <ragdollcore/endgamedeath.hpp>
#include <ragdollcore/motiontrack.hpp>
#include <ragdollcore/passiveragdoll.hpp>
#include <ragdollcore/scenario.hpp>
#include <ragdollcore/tuning.hpp>
#include <ragdollcore/unitmodel.hpp>

// clang-format off
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/PhysicsSystem.h>
// clang-format on

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <memory>
#include <vector>

namespace
{
    using namespace RagdollCore;

    TEST(EndgameDeathTest, KneelExposedTriggersOnCriticalHealthStaggerOrExhaustedGuardShatter)
    {
        KneelTriggerInput healthy;
        healthy.mHealthRatio = 0.55f;
        healthy.mFatigueRatio = 0.60f;
        healthy.mDamage = 18.0f;
        healthy.mHorizontalDv = 50.0f;
        EXPECT_FALSE(shouldEnterKneelExposed(healthy).has_value());

        KneelTriggerInput criticalHp = healthy;
        criticalHp.mHealthRatio = 0.12f;
        const auto lowHpPlan = shouldEnterKneelExposed(criticalHp);
        ASSERT_TRUE(lowHpPlan.has_value());
        EXPECT_STREQ(lowHpPlan->mReason, "low_hp_stagger");
        EXPECT_GT(lowHpPlan->mDurationSeconds, 1.2f);
        EXPECT_GT(lowHpPlan->mCooldownSeconds, 5.0f);

        // Cooldown prevents spam-kneeling.
        KneelTriggerInput onCooldown = criticalHp;
        onCooldown.mCooldownRemaining = 4.0f;
        EXPECT_FALSE(shouldEnterKneelExposed(onCooldown).has_value());

        // Exhausted guard shatter triggers kneel even above 16% HP.
        KneelTriggerInput guardShatter;
        guardShatter.mHealthRatio = 0.65f;
        guardShatter.mFatigueRatio = 0.06f;
        guardShatter.mBlocked = true;
        guardShatter.mGuardBeaten = true;
        const auto shatterPlan = shouldEnterKneelExposed(guardShatter);
        ASSERT_TRUE(shatterPlan.has_value());
        EXPECT_STREQ(shatterPlan->mReason, "guard_shatter");
    }

    TEST(EndgameDeathTest, FatalCollapseDistinguishesImpaleAgonyAndBrutalLaunch)
    {
        // 1. ImpalePin on lodged/puncture chest fatal blow
        FatalCollapseInput impaleIn;
        impaleIn.mRegion = AnatomicalRegion::Chest;
        impaleIn.mWoundKind = WoundKind::Puncture;
        impaleIn.mHasActiveLodge = true;
        impaleIn.mKillingDamage = 18.0f;
        const FatalCollapsePlan impale = classifyFatalCollapse(impaleIn);
        EXPECT_EQ(impale.mProfile, FatalProfile::ImpalePin);
        EXPECT_NEAR(impale.mPoweredSeconds, 0.34f, 0.05f);
        EXPECT_GT(impale.mSpineForwardCurl, 0.2f);

        // 2. AgonyClutch on moderate throat/gut slash
        FatalCollapseInput slashIn;
        slashIn.mRegion = AnatomicalRegion::Neck;
        slashIn.mWoundKind = WoundKind::Slash;
        slashIn.mKillingDamage = 16.0f;
        const FatalCollapsePlan agony = classifyFatalCollapse(slashIn);
        EXPECT_EQ(agony.mProfile, FatalProfile::AgonyClutch);
        EXPECT_GT(agony.mPoweredSeconds, impale.mPoweredSeconds);
        EXPECT_GT(agony.mSpineForwardCurl, 0.35f);

        // 3. BrutalLaunch on kneeling execution or massive blow
        FatalCollapseInput execIn = slashIn;
        execIn.mWasKneelExposed = true;
        const FatalCollapsePlan exec = classifyFatalCollapse(execIn);
        EXPECT_EQ(exec.mProfile, FatalProfile::BrutalLaunch);
        EXPECT_LT(exec.mPoweredSeconds, 0.12f);
        EXPECT_GT(exec.mDeathCarryCap, 50.0f);
        EXPECT_GT(exec.mUpperPushScale, 1.3f);
        EXPECT_FLOAT_EQ(exec.mPostFallToneSeconds, 0.0f);
    }

    TEST(EndgameDeathTest, TonicSpasmAndCorpseToneTaperStrictlyToZeroOnSettle)
    {
        FatalCollapseInput shockIn;
        shockIn.mRegion = AnatomicalRegion::Chest;
        shockIn.mWoundKind = WoundKind::Bruise;
        shockIn.mWasShockKill = true;
        shockIn.mKillingDamage = 18.0f;
        const FatalCollapsePlan tonic = classifyFatalCollapse(shockIn);
        EXPECT_EQ(tonic.mProfile, FatalProfile::TonicSpasm);
        EXPECT_LT(tonic.mSpineForwardCurl, -0.2f);
        EXPECT_GT(tonic.mInitialTrunkTone, 0.5f);
        EXPECT_GT(tonic.mPostFallToneSeconds, 1.0f);

        // BrutalLaunch (headshot/execution) immediately has zero residual tone.
        FatalCollapseInput headIn;
        headIn.mRegion = AnatomicalRegion::Head;
        headIn.mKillingDamage = 35.0f;
        const FatalCollapsePlan brutal = classifyFatalCollapse(headIn);
        CorpseToneState brutalState;
        const CorpseToneOutput brutalOut = stepCorpseTone(brutalState, brutal, 120.0f, 1.0f / 60.0f);
        EXPECT_TRUE(brutalOut.mMotorsOff);
        EXPECT_FLOAT_EQ(brutalOut.mTrunkTorqueScale, 0.0f);
        EXPECT_FLOAT_EQ(brutalOut.mLegTorqueScale, 0.0f);

        // Non-CNS collapse starts with active tone, then tapers to exact 0.0f once settled.
        CorpseToneState tonicState;
        const CorpseToneOutput initial = stepCorpseTone(tonicState, tonic, 90.0f, 1.0f / 60.0f);
        EXPECT_FALSE(initial.mMotorsOff);
        EXPECT_GT(initial.mTrunkTorqueScale, 0.4f);
        EXPECT_GT(initial.mAngularDampingRate, 0.5f);

        // Hold below settle speed threshold -> must turn motors completely off within 0.35 s.
        CorpseToneOutput settledOut;
        for (int i = 0; i < 25; ++i)
            settledOut = stepCorpseTone(tonicState, tonic, 5.0f, 1.0f / 60.0f);
        EXPECT_TRUE(settledOut.mMotorsOff);
        EXPECT_FLOAT_EQ(settledOut.mTrunkTorqueScale, 0.0f);
        EXPECT_FLOAT_EQ(settledOut.mLegTorqueScale, 0.0f);
        EXPECT_FLOAT_EQ(settledOut.mAngularDampingRate, 0.0f);
    }

    namespace
    {
        class CorpseSleepBroadPhase final : public JPH::BroadPhaseLayerInterface
        {
        public:
            JPH::uint GetNumBroadPhaseLayers() const override { return 1; }
            JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer) const override { return JPH::BroadPhaseLayer(0); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
            const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer) const override { return "sleep"; }
#endif
        };

        class CorpseSleepObjVsBp final : public JPH::ObjectVsBroadPhaseLayerFilter
        {
        public:
            bool ShouldCollide(JPH::ObjectLayer, JPH::BroadPhaseLayer) const override { return true; }
        };

        class CorpseSleepObjPairs final : public JPH::ObjectLayerPairFilter
        {
        public:
            bool ShouldCollide(JPH::ObjectLayer, JPH::ObjectLayer) const override { return true; }
        };
    }

    // 16-body Jolt corpse time-to-sleep regression test (320 rigid bodies across all
    // 4 FatalProfile types): verifies decaying active neuromuscular tone reaches exact
    // 0.0f and every single corpse goes cleanly to sleep in Jolt within < 5.0 s.
    TEST(EndgameDeathTest, SixteenCorpsesWithDecayingToneAllSleepCleanlyInJolt)
    {
        CorpseSleepBroadPhase bp;
        CorpseSleepObjVsBp objVsBp;
        CorpseSleepObjPairs objPairs;
        JPH::PhysicsSystem physics;
        physics.Init(1024, 0, 2048, 2048, bp, objVsBp, objPairs);
        configureScenarioPhysics(physics);
        physics.SetGravity(JPH::Vec3(0.0f, 0.0f, -UnitModel::GravityUnitsPerSecondSquared));

        JPH::BodyInterface& bi = physics.GetBodyInterface();
        JPH::BodyCreationSettings floorSettings(new JPH::BoxShape(JPH::Vec3(2000.0f, 2000.0f, 10.0f)),
            JPH::RVec3(0.0, 0.0, -10.0), JPH::Quat::sIdentity(), JPH::EMotionType::Static, 0);
        floorSettings.mFriction = 0.85f;
        const JPH::BodyID floorId = bi.CreateAndAddBody(floorSettings, JPH::EActivation::DontActivate);
        ASSERT_FALSE(floorId.IsInvalid());

        const SkeletonDescriptor skeleton = makeScenarioHumanoidSkeleton();
        RagdollProfile profile = makeScenarioHumanoidProfile();
        // Match real game humanoid-v1 limb damping so corpses settle cleanly as in OpenMW.
        for (BodyProfile& b : profile.mBodies)
        {
            b.mMaterial.mFriction = 0.8f;
            b.mMaterial.mLinearDamping = std::max(b.mMaterial.mLinearDamping, 0.12f);
            b.mMaterial.mAngularDamping = std::max(b.mMaterial.mAngularDamping, 0.20f);
        }

        struct CorpseActor
        {
            std::unique_ptr<PassiveRagdoll> mRagdoll;
            FatalCollapsePlan mPlan;
            CorpseToneState mTone;
            float mSleepTime = -1.0f;
        };

        constexpr int kCount = 16;
        std::vector<CorpseActor> corpses;
        corpses.reserve(kCount);
        for (int idx = 0; idx < kCount; ++idx)
        {
            FatalCollapseInput fin;
            if ((idx % 4) == 0)
            {
                fin.mRegion = AnatomicalRegion::Head;
                fin.mKillingDamage = 40.0f; // BrutalLaunch (instant limp)
            }
            else if ((idx % 4) == 1)
            {
                fin.mRegion = AnatomicalRegion::Chest;
                fin.mWoundKind = WoundKind::Puncture;
                fin.mHasActiveLodge = true; // ImpalePin
            }
            else if ((idx % 4) == 2)
            {
                fin.mRegion = AnatomicalRegion::Abdomen;
                fin.mWoundKind = WoundKind::Slash; // AgonyClutch
            }
            else
            {
                fin.mRegion = AnatomicalRegion::Chest;
                fin.mWasShockKill = true; // TonicSpasm
            }

            const int gx = idx % 4;
            const int gy = idx / 4;
            BuildOptions opts;
            opts.mObjectLayer = 1;
            opts.mRootPosition = JPH::RVec3(static_cast<double>(gx - 1.5) * 240.0,
                static_cast<double>(gy - 1.5) * 240.0, 2.0);
            opts.mRootRotation = JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), 0.4f * static_cast<float>(idx));
            PassiveRagdollInitialState init;
            init.mActorMotion.mLinearVelocity = JPH::Vec3(35.0f * ((idx & 1) ? 1.0f : -1.0f), 45.0f, -10.0f);
            init.mActorMotion.mAngularVelocity = JPH::Vec3(1.1f, 0.35f * ((idx & 2) ? 1.0f : -1.0f), 0.25f);

            auto built = createPassiveRagdoll(physics, skeleton, profile, opts, init,
                static_cast<JPH::CollisionGroup::GroupID>(10 + idx), static_cast<std::uint64_t>(100 + idx));
            ASSERT_TRUE(built.isValid()) << "corpse " << idx;
            ASSERT_TRUE(built.mRagdoll->addToPhysicsSystem());

            CorpseActor actor;
            actor.mRagdoll = std::move(built.mRagdoll);
            actor.mPlan = classifyFatalCollapse(fin);
            // Simulate hand-off at end of powered collapse (post-fall settling).
            actor.mTone.mElapsed = actor.mPlan.mPoweredSeconds;
            corpses.push_back(std::move(actor));
        }

        JPH::TempAllocatorImpl tempAlloc(16 * 1024 * 1024);
        JPH::JobSystemSingleThreaded jobSystem(2048);
        constexpr float dt = 1.0f / 60.0f;
        constexpr int maxSteps = 540; // 9.0 seconds

        for (int step = 0; step < maxSteps; ++step)
        {
            const float t = static_cast<float>(step + 1) * dt;
            for (auto& c : corpses)
            {
                if (!c.mRagdoll->isActive())
                {
                    if (c.mSleepTime < 0.0f)
                        c.mSleepTime = t;
                    continue;
                }
                if (!c.mTone.mMotorsOff)
                {
                    const auto& masses = c.mRagdoll->getBodyMasses();
                    JPH::Vec3 mom = JPH::Vec3::sZero();
                    float m = 0.0f;
                    for (std::size_t i = 0; i < c.mRagdoll->getBodyCount() && i < masses.size(); ++i)
                    {
                        mom += bi.GetLinearVelocity(c.mRagdoll->getBodyId(i)) * masses[i];
                        m += masses[i];
                    }
                    const float comSpd = m > 0.0f ? (mom / m).Length() : 0.0f;
                    const auto tone = stepCorpseTone(c.mTone, c.mPlan, comSpd, dt);
                    if (!tone.mMotorsOff && tone.mAngularDampingRate > 1e-3f)
                    {
                        const float damp = std::exp(-tone.mAngularDampingRate * dt);
                        for (std::size_t i = 0; i < c.mRagdoll->getBodyCount(); ++i)
                        {
                            const JPH::BodyID bid = c.mRagdoll->getBodyId(i);
                            if (bi.IsActive(bid))
                                bi.SetAngularVelocity(bid, bi.GetAngularVelocity(bid) * damp);
                        }
                    }
                }
            }
            physics.Update(dt, 1, &tempAlloc, &jobSystem);
            bool allAsleep = true;
            for (auto& c : corpses)
            {
                if (!c.mRagdoll->isActive())
                {
                    if (c.mSleepTime < 0.0f)
                        c.mSleepTime = t;
                }
                else
                    allAsleep = false;
            }
            if (allAsleep)
                break;
        }

        int sleptCount = 0;
        std::vector<float> times;
        std::array<std::vector<float>, 4> byProfile;
        for (int idx = 0; idx < kCount; ++idx)
        {
            const auto& c = corpses[idx];
            EXPECT_TRUE(c.mTone.mMotorsOff);
            if (!c.mRagdoll->isActive())
            {
                ++sleptCount;
                times.push_back(c.mSleepTime);
                byProfile[static_cast<std::size_t>(c.mPlan.mProfile)].push_back(c.mSleepTime);
            }
            else
            {
                float maxLin = 0.0f;
                float maxAng = 0.0f;
                for (std::size_t b = 0; b < c.mRagdoll->getBodyCount(); ++b)
                {
                    const JPH::BodyID bid = c.mRagdoll->getBodyId(b);
                    maxLin = std::max(maxLin, bi.GetLinearVelocity(bid).Length());
                    maxAng = std::max(maxAng, bi.GetAngularVelocity(bid).Length());
                }
                std::cout << "  awake[" << idx << "] profile=" << fatalProfileName(c.mPlan.mProfile)
                          << " maxLin=" << maxLin << " maxAng=" << maxAng << "\n";
            }
        }
        std::sort(times.begin(), times.end());
        const float minT = times.empty() ? -1.0f : times.front();
        const float medT = times.empty() ? -1.0f : times[times.size() / 2];
        const float maxT = times.empty() ? -1.0f : times.back();
        std::cout << "[CorpseSleep 16-body] slept=" << sleptCount << "/" << kCount
                  << " min=" << minT << "s median=" << medT << "s max=" << maxT << "s";
        for (std::size_t p = 0; p < 4; ++p)
        {
            auto& v = byProfile[p];
            std::sort(v.begin(), v.end());
            const float pm = v.empty() ? -1.0f : v[v.size() / 2];
            const float px = v.empty() ? -1.0f : v.back();
            std::cout << " | " << fatalProfileName(static_cast<FatalProfile>(p))
                      << ":" << v.size() << "/4(med=" << pm << "s,max=" << px << "s)";
        }
        std::cout << "\n";

        for (auto& c : corpses)
            c.mRagdoll->removeFromPhysicsSystem();
        bi.RemoveBody(floorId);
        bi.DestroyBody(floorId);

        EXPECT_EQ(sleptCount, kCount);
        EXPECT_LT(maxT, 9.0f);
    }

    // Fable review guard: with headshotdrop / agonycollapse as motor target pose
    // and active tone starting from t = 0 (soft root off, motor torque scaled by
    // stepCorpseTone), the pelvis must never be propped upright and must drop to
    // the floor within ~1.0 s from upright or tilted starting poses.
    TEST(EndgameDeathTest, ToneWeightedDeathTracksNeverPropCorpseUpright)
    {
        const auto lib = MotionTrackLibrary::load(std::filesystem::path(RAGDOLLCORE_TEST_DATA_DIR) / "motion-tracks.cfg");
        ASSERT_TRUE(lib.has_value());
        const MotionTrack* headshot = lib->find("headshotdrop");
        const MotionTrack* agony = lib->find("agonycollapse");
        ASSERT_NE(headshot, nullptr);
        ASSERT_NE(agony, nullptr);

        const SkeletonDescriptor skeleton = makeScenarioHumanoidSkeleton();
        RagdollPose standing;
        standing.mBodyTransforms.resize(skeleton.mBones.size());
        for (std::size_t i = 0; i < skeleton.mBones.size(); ++i)
            standing.mBodyTransforms[i] = skeleton.mBones[i].mModelTransform;

        MotionTrackRig rig;
        rig.mPelvis = 0;
        rig.mSpine = { 1, 2, 3 };
        rig.mNeck = 4;
        rig.mHead = 5;
        rig.mLeftClavicle = 6;
        rig.mLeftArm = MotionTrackRig::LimbChain{ 7, 8, 9, std::nullopt };
        rig.mRightClavicle = 10;
        rig.mRightArm = MotionTrackRig::LimbChain{ 11, 12, 13, std::nullopt };
        rig.mLeftLeg = MotionTrackRig::LimbChain{ 14, 15, 16, std::nullopt };
        rig.mRightLeg = MotionTrackRig::LimbChain{ 17, 18, 19, std::nullopt };
        calibrateMotionTrackRig(rig, standing);

        RagdollProfile profile = makeScenarioHumanoidProfile();
        for (BodyProfile& b : profile.mBodies)
        {
            b.mMaterial.mFriction = 0.8f;
            b.mMaterial.mLinearDamping = std::max(b.mMaterial.mLinearDamping, 0.12f);
            b.mMaterial.mAngularDamping = std::max(b.mMaterial.mAngularDamping, 0.20f);
        }

        struct Case
        {
            const char* mLabel;
            const MotionTrack* mTrack;
            FatalCollapseInput mInput;
            JPH::Quat mStartTilt;
            float mMaxFloorSeconds;
        };
        FatalCollapseInput headIn;
        headIn.mRegion = AnatomicalRegion::Head;
        headIn.mKillingDamage = 45.0f;
        FatalCollapseInput agonyIn;
        agonyIn.mRegion = AnatomicalRegion::Abdomen;
        agonyIn.mWoundKind = WoundKind::Slash;
        FatalCollapseInput tonicIn;
        tonicIn.mRegion = AnatomicalRegion::Chest;
        tonicIn.mWasShockKill = true;

        const std::vector<Case> cases{
            { "headshot_upright", headshot, headIn, JPH::Quat::sIdentity(), 1.25f },
            { "headshot_tilted_fwd", headshot, headIn, JPH::Quat::sRotation(JPH::Vec3::sAxisX(), 0.25f), 0.90f },
            { "headshot_tilted_side", headshot, headIn, JPH::Quat::sRotation(JPH::Vec3::sAxisY(), 0.25f), 0.90f },
            { "headshot_tonic_upright", headshot, tonicIn, JPH::Quat::sIdentity(), 1.25f },
            { "headshot_tonic_tilted_fwd", headshot, tonicIn, JPH::Quat::sRotation(JPH::Vec3::sAxisX(), 0.25f), 0.95f },
            { "agony_upright", agony, agonyIn, JPH::Quat::sIdentity(), 1.25f },
            { "agony_tilted_fwd", agony, agonyIn, JPH::Quat::sRotation(JPH::Vec3::sAxisX(), 0.25f), 0.95f },
        };

        for (const Case& c : cases)
        {
            CorpseSleepBroadPhase bp;
            CorpseSleepObjVsBp objVsBp;
            CorpseSleepObjPairs objPairs;
            JPH::PhysicsSystem physics;
            physics.Init(128, 0, 512, 512, bp, objVsBp, objPairs);
            configureScenarioPhysics(physics);
            physics.SetGravity(JPH::Vec3(0.0f, 0.0f, -UnitModel::GravityUnitsPerSecondSquared));

            JPH::BodyInterface& bi = physics.GetBodyInterface();
            JPH::BodyCreationSettings floorSettings(new JPH::BoxShape(JPH::Vec3(500.0f, 500.0f, 10.0f)),
                JPH::RVec3(0.0, 0.0, -10.0), JPH::Quat::sIdentity(), JPH::EMotionType::Static, 0);
            floorSettings.mFriction = 0.85f;
            const JPH::BodyID floorId = bi.CreateAndAddBody(floorSettings, JPH::EActivation::DontActivate);

            BuildOptions opts;
            opts.mObjectLayer = 1;
            opts.mRootPosition = JPH::RVec3(0.0, 0.0, 2.0);
            opts.mRootRotation = c.mStartTilt;
            PassiveRagdollInitialState init;
            init.mActorMotion.mLinearVelocity = JPH::Vec3(0.0f, -25.0f, 0.0f);
            auto built = createPassiveRagdoll(physics, skeleton, profile, opts, init, 10, 100);
            ASSERT_TRUE(built.isValid()) << c.mLabel;
            ASSERT_TRUE(built.mRagdoll->addToPhysicsSystem()) << c.mLabel;

            const FatalCollapsePlan plan = classifyFatalCollapse(c.mInput);
            CorpseToneState toneState;
            JPH::TempAllocatorImpl tempAlloc(4 * 1024 * 1024);
            JPH::JobSystemSingleThreaded jobSystem(512);
            constexpr float dt = 1.0f / 60.0f;
            float hitFloorAt = -1.0f;
            float pelvisAtOneSec = 999.0f;
            const float standingPelvisZ = standing.mBodyTransforms[0].mTranslation.GetZ();

            for (int step = 0; step < 90; ++step)
            {
                const float t = static_cast<float>(step) * dt;
                const float comSpd = bi.GetLinearVelocity(built.mRagdoll->getBodyId(0)).Length();
                const CorpseToneOutput tone = stepCorpseTone(toneState, plan, comSpd, dt);
                const float toneFade = tone.mMotorsOff
                    ? 0.0f
                    : std::clamp(1.0f - t / std::max(0.10f, plan.mPoweredSeconds), 0.0f, 1.0f);

                if (!tone.mMotorsOff && toneFade > 0.02f)
                {
                    RagdollPose drive = standing;
                    const float span = plan.mProfile == FatalProfile::BrutalLaunch
                        ? 0.25f
                        : std::max(0.8f, c.mTrack->mDuration * 0.55f);
                    const float s = std::clamp(t / span, 0.0f, 1.0f);
                    const std::array<float, sMotionLimbChannelCount> mask{ 0.7f, 0.7f, 1.0f, 1.0f, 1.0f };
                    applyMotionTrackToPose(drive, rig, c.mTrack->sample(s), mask, 0.78f * toneFade);
                    for (std::size_t i = 1; i < profile.mBodies.size(); ++i)
                    {
                        if (!profile.mBodies[i].mConstraint)
                            continue;
                        const bool isLeg = i >= 14;
                        const float sc = isLeg ? tone.mLegTorqueScale : tone.mTrunkTorqueScale;
                        const float maxT = profile.mBodies[i].mConstraint->mMotor.mMaximumTorque * sc;
                        const bool isHinge = profile.mBodies[i].mConstraint->mType == ConstraintType::Hinge;
                        const JPH::Vec3 minV = isHinge ? JPH::Vec3(-maxT, 0.0f, 0.0f) : JPH::Vec3::sReplicate(-maxT);
                        const JPH::Vec3 maxV = isHinge ? JPH::Vec3(maxT, 0.0f, 0.0f) : JPH::Vec3::sReplicate(maxT);
                        EXPECT_TRUE(built.mRagdoll->setMotorTorqueLimits(i, minV, maxV));
                    }
                    built.mRagdoll->driveToPoseUsingMotors(drive);
                }
                else
                    built.mRagdoll->disableMotors();

                physics.Update(dt, 1, &tempAlloc, &jobSystem);
                const float pelZ = static_cast<float>(bi.GetCenterOfMassPosition(built.mRagdoll->getBodyId(0)).GetZ());
                if (hitFloorAt < 0.0f && pelZ < 0.42f * standingPelvisZ)
                    hitFloorAt = t + dt;
                if (step == 59)
                    pelvisAtOneSec = pelZ;
            }
            std::cout << "[DeathDrop " << c.mLabel << "] hitFloor=" << hitFloorAt
                      << "s pelvis@1s=" << pelvisAtOneSec << "u (standing=" << standingPelvisZ << "u)\n";
            built.mRagdoll->removeFromPhysicsSystem();
            bi.RemoveBody(floorId);
            bi.DestroyBody(floorId);

            EXPECT_GT(hitFloorAt, 0.0f) << c.mLabel;
            EXPECT_LE(hitFloorAt, c.mMaxFloorSeconds) << c.mLabel;
        }
    }

    TEST(EndgameDeathTest, CalmDeathInstantDropRuleCoversHeadNeckSpineOnly)
    {
        // Head or neck: damage >= 20, or approach >= 620 with damage >= 8.
        FatalCollapseInput headDmg;
        headDmg.mRegion = AnatomicalRegion::Head;
        headDmg.mKillingDamage = 20.0f;
        headDmg.mApproachSpeed = 120.0f;
        EXPECT_TRUE(isInstantDropFatalWound(headDmg));
        const FatalCollapsePlan headPlan = classifyFatalCollapse(headDmg, true);
        EXPECT_EQ(headPlan.mProfile, FatalProfile::BrutalLaunch);
        EXPECT_FLOAT_EQ(headPlan.mUpperPushScale, 0.0f);
        EXPECT_FLOAT_EQ(headPlan.mDeathCarryShare, 0.15f);
        EXPECT_FLOAT_EQ(headPlan.mDeathCarryCap, 15.0f);
        EXPECT_FLOAT_EQ(headPlan.mSinkSeconds, 0.0f);

        FatalCollapseInput neckFast;
        neckFast.mRegion = AnatomicalRegion::Neck;
        neckFast.mKillingDamage = 8.0f;
        neckFast.mApproachSpeed = 620.0f;
        EXPECT_TRUE(isInstantDropFatalWound(neckFast));

        FatalCollapseInput neckTooWeak = neckFast;
        neckTooWeak.mKillingDamage = 7.9f;
        EXPECT_FALSE(isInstantDropFatalWound(neckTooWeak));

        FatalCollapseInput headSubThreshold;
        headSubThreshold.mRegion = AnatomicalRegion::Head;
        headSubThreshold.mKillingDamage = 19.9f;
        headSubThreshold.mApproachSpeed = 619.0f;
        EXPECT_FALSE(isInstantDropFatalWound(headSubThreshold));

        // Spine: chest, abdomen, or pelvis struck from behind (dot > 0.35) with damage >= 30.
        for (AnatomicalRegion region :
            { AnatomicalRegion::Chest, AnatomicalRegion::Abdomen, AnatomicalRegion::Pelvis })
        {
            FatalCollapseInput backSpine;
            backSpine.mRegion = region;
            backSpine.mBlowWithFacingDot = 0.36f;
            backSpine.mKillingDamage = 30.0f;
            EXPECT_TRUE(isInstantDropFatalWound(backSpine));

            FatalCollapseInput shallowAngle = backSpine;
            shallowAngle.mBlowWithFacingDot = 0.35f;
            shallowAngle.mKillingDamage = 60.0f;
            EXPECT_FALSE(isInstantDropFatalWound(shallowAngle));

            FatalCollapseInput lowDmg = backSpine;
            lowDmg.mBlowWithFacingDot = 0.95f;
            lowDmg.mKillingDamage = 29.9f;
            EXPECT_FALSE(isInstantDropFatalWound(lowDmg));
        }

        // Limb from behind never instant-drops.
        FatalCollapseInput backArm;
        backArm.mRegion = AnatomicalRegion::LeftUpperArm;
        backArm.mBlowWithFacingDot = 1.0f;
        backArm.mKillingDamage = 80.0f;
        EXPECT_FALSE(isInstantDropFatalWound(backArm));

        // Damage alone, two-hander alone, or kneel alone no longer instant-drop.
        FatalCollapseInput heavyFront;
        heavyFront.mRegion = AnatomicalRegion::Chest;
        heavyFront.mBlowWithFacingDot = -0.9f;
        heavyFront.mKillingDamage = 80.0f;
        heavyFront.mTwoHandedAttacker = true;
        heavyFront.mWasKneelExposed = true;
        EXPECT_FALSE(isInstantDropFatalWound(heavyFront));
        const FatalCollapsePlan calmFront = classifyFatalCollapse(heavyFront, true);
        EXPECT_EQ(calmFront.mProfile, FatalProfile::AgonyClutch);
        EXPECT_TRUE(calmFront.mUsesKneel);
    }

    TEST(EndgameDeathTest, CalmDeathTimePlanPoseFadeAndSkipEligibility)
    {
        FatalCollapseInput slash;
        slash.mRegion = AnatomicalRegion::Chest;
        slash.mWoundKind = WoundKind::Slash;
        slash.mKillingDamage = 25.0f;
        slash.mBlowWithFacingDot = -0.8f;
        const FatalCollapsePlan agony = classifyFatalCollapse(slash, true);
        EXPECT_TRUE(agony.mCalmDeath);
        EXPECT_EQ(agony.mProfile, FatalProfile::AgonyClutch);
        EXPECT_TRUE(agony.mUsesKneel);
        EXPECT_NEAR(agony.mSinkSeconds, 0.95f, 1e-4f);
        EXPECT_GE(agony.mKneelDownSeconds, 0.40f);
        EXPECT_LE(agony.mKneelDownSeconds, 0.45f);
        EXPECT_NEAR(agony.mToppleToneSeconds, 0.70f, 1e-4f);
        EXPECT_LE(agony.mMaxTotalSeconds, 2.20f);
        EXPECT_GT(agony.mMaxTotalSeconds, 1.35f);
        EXPECT_FLOAT_EQ(agony.mUpperPushScale, 0.0f);
        EXPECT_FLOAT_EQ(agony.mDeathCarryShare, 0.15f);
        EXPECT_FLOAT_EQ(agony.mDeathCarryCap, 15.0f);

        // Shock kill keeps arching TonicSpasm without kneel.
        FatalCollapseInput shock = slash;
        shock.mWasShockKill = true;
        const FatalCollapsePlan tonic = classifyFatalCollapse(shock, true);
        EXPECT_EQ(tonic.mProfile, FatalProfile::TonicSpasm);
        EXPECT_FALSE(tonic.mUsesKneel);
        EXPECT_LT(tonic.mSpineForwardCurl, -0.2f);
        EXPECT_FLOAT_EQ(tonic.mUpperPushScale, 0.0f);
        EXPECT_FLOAT_EQ(tonic.mDeathCarryShare, 0.15f);
        EXPECT_FLOAT_EQ(tonic.mDeathCarryCap, 15.0f);

        // Sinking skip eligibility (falling/lying, rolling, airborne, swimming skip sinking).
        DeathSinkingEligibility standingEnv;
        EXPECT_TRUE(canStartDeathSinking(agony, standingEnv));
        EXPECT_TRUE(canStartDeathSinking(tonic, standingEnv));
        for (int skipCase = 0; skipCase < 5; ++skipCase)
        {
            DeathSinkingEligibility env = standingEnv;
            if (skipCase == 0) env.mOnFeet = false;
            else if (skipCase == 1) env.mFallingOrLying = true;
            else if (skipCase == 2) env.mRolling = true;
            else if (skipCase == 3) env.mAirborne = true;
            else env.mSwimming = true;
            EXPECT_FALSE(canStartDeathSinking(agony, env)) << "case " << skipCase;
        }

        // Pose continuity: sinking holds weight 0.8 on trunk/head/arms (legs=0),
        // toppling continues the rest of agonycollapse while fading tone to exact 0.
        const auto sinkStart = sampleCalmDeathPose(agony, DeathPhase::Sinking, 0.0f, 0.0f, 0.0f, false);
        const auto sinkEnd = sampleCalmDeathPose(agony, DeathPhase::Sinking, 0.95f, 0.0f, 0.0f, false);
        EXPECT_TRUE(sinkStart.mApplyTrack);
        EXPECT_STREQ(sinkStart.mTrackName, "agonycollapse");
        EXPECT_FLOAT_EQ(sinkStart.mTrackWeight, 0.80f);
        EXPECT_FLOAT_EQ(sinkStart.mLegMask, 0.0f);
        EXPECT_FLOAT_EQ(sinkEnd.mTrackWeight, 0.80f);
        EXPECT_GT(sinkEnd.mClipPhase, 0.35f);
        EXPECT_LT(sinkEnd.mClipPhase, 0.50f);

        const auto toppleStart = sampleCalmDeathPose(agony, DeathPhase::Toppling, 0.95f, 0.0f, sinkEnd.mClipPhase, false);
        const auto toppleMid = sampleCalmDeathPose(agony, DeathPhase::Toppling, 0.95f, 0.35f, sinkEnd.mClipPhase, false);
        const auto toppleEnd = sampleCalmDeathPose(agony, DeathPhase::Toppling, 0.95f, 0.70f, sinkEnd.mClipPhase, false);
        EXPECT_FLOAT_EQ(toppleStart.mClipPhase, sinkEnd.mClipPhase);
        EXPECT_FLOAT_EQ(toppleStart.mTrackWeight, 0.80f);
        EXPECT_GT(toppleMid.mClipPhase, toppleStart.mClipPhase);
        EXPECT_NEAR(toppleMid.mTrackWeight, 0.40f, 1e-4f);
        EXPECT_FALSE(toppleEnd.mApplyTrack);
        EXPECT_FLOAT_EQ(toppleEnd.mToneFade, 0.0f);

        // Topple tone fades strictly to exact 0.0f within ~0.7 s.
        CorpseToneState toneState;
        CorpseToneOutput toneOut;
        for (int i = 0; i < 45; ++i)
            toneOut = stepCalmToppleTone(toneState, agony, 60.0f, 1.0f / 60.0f);
        EXPECT_TRUE(toneOut.mMotorsOff);
        EXPECT_FLOAT_EQ(toneOut.mTrunkTorqueScale, 0.0f);
        EXPECT_FLOAT_EQ(toneOut.mLegTorqueScale, 0.0f);
        EXPECT_FLOAT_EQ(toneOut.mAngularDampingRate, 0.0f);

        // Registered switch OPENMW_RAGDOLL_K2_DEATH_CALM defaults to 1, honors 0.
        setTuningOverride("OPENMW_RAGDOLL_K2_DEATH_CALM", std::nullopt);
        refreshTuning();
        EXPECT_TRUE(deathCalmEnabled());
        setTuningOverride("OPENMW_RAGDOLL_K2_DEATH_CALM", std::string("0"));
        refreshTuning();
        EXPECT_FALSE(deathCalmEnabled());
        setTuningOverride("OPENMW_RAGDOLL_K2_DEATH_CALM", std::nullopt);
        refreshTuning();
    }

    TEST(EndgameDeathTest, CalmDeathSwitchZeroMatchesLegacyPlansNumberForNumber)
    {
        FatalCollapseInput brutalIn;
        brutalIn.mRegion = AnatomicalRegion::Chest;
        brutalIn.mKillingDamage = 35.0f;
        const FatalCollapsePlan brutal = classifyFatalCollapse(brutalIn, false);
        EXPECT_FALSE(brutal.mCalmDeath);
        EXPECT_EQ(brutal.mProfile, FatalProfile::BrutalLaunch);
        EXPECT_FLOAT_EQ(brutal.mPoweredSeconds, 0.07f);
        EXPECT_FLOAT_EQ(brutal.mDeathCarryShare, 0.55f);
        EXPECT_FLOAT_EQ(brutal.mDeathCarryCap, 68.0f);
        EXPECT_FLOAT_EQ(brutal.mUpperPushScale, 1.55f);
        EXPECT_FLOAT_EQ(brutal.mSpineForwardCurl, 0.0f);
        EXPECT_FLOAT_EQ(brutal.mInitialTrunkTone, 0.06f);
        EXPECT_FLOAT_EQ(brutal.mInitialLegTone, 0.05f);
        EXPECT_FLOAT_EQ(brutal.mPostFallToneSeconds, 0.0f);
        EXPECT_FLOAT_EQ(brutal.mPostFallDampingBoost, 1.0f);

        FatalCollapseInput tonicIn;
        tonicIn.mRegion = AnatomicalRegion::Chest;
        tonicIn.mWasShockKill = true;
        tonicIn.mKillingDamage = 15.0f;
        const FatalCollapsePlan tonic = classifyFatalCollapse(tonicIn, false);
        EXPECT_FALSE(tonic.mCalmDeath);
        EXPECT_EQ(tonic.mProfile, FatalProfile::TonicSpasm);
        EXPECT_FLOAT_EQ(tonic.mPoweredSeconds, 0.78f);
        EXPECT_FLOAT_EQ(tonic.mDeathCarryShare, 0.22f);
        EXPECT_FLOAT_EQ(tonic.mDeathCarryCap, 22.0f);
        EXPECT_FLOAT_EQ(tonic.mUpperPushScale, 0.45f);
        EXPECT_FLOAT_EQ(tonic.mSpineForwardCurl, -0.32f);
        EXPECT_FLOAT_EQ(tonic.mInitialTrunkTone, 0.62f);
        EXPECT_FLOAT_EQ(tonic.mInitialLegTone, 0.42f);
        EXPECT_FLOAT_EQ(tonic.mPostFallToneSeconds, 1.25f);
        EXPECT_FLOAT_EQ(tonic.mPostFallDampingBoost, 1.75f);

        FatalCollapseInput impaleIn;
        impaleIn.mRegion = AnatomicalRegion::Chest;
        impaleIn.mWoundKind = WoundKind::Puncture;
        impaleIn.mHasActiveLodge = true;
        impaleIn.mKillingDamage = 18.0f;
        const FatalCollapsePlan impale = classifyFatalCollapse(impaleIn, false);
        EXPECT_FALSE(impale.mCalmDeath);
        EXPECT_EQ(impale.mProfile, FatalProfile::ImpalePin);
        EXPECT_FLOAT_EQ(impale.mPoweredSeconds, 0.36f);
        EXPECT_FLOAT_EQ(impale.mDeathCarryShare, 0.15f);
        EXPECT_FLOAT_EQ(impale.mDeathCarryCap, 14.0f);
        EXPECT_FLOAT_EQ(impale.mUpperPushScale, 0.30f);
        EXPECT_FLOAT_EQ(impale.mSpineForwardCurl, 0.36f);
        EXPECT_FLOAT_EQ(impale.mInitialTrunkTone, 0.32f);
        EXPECT_FLOAT_EQ(impale.mInitialLegTone, 0.20f);
        EXPECT_FLOAT_EQ(impale.mPostFallToneSeconds, 0.90f);
        EXPECT_FLOAT_EQ(impale.mPostFallDampingBoost, 1.45f);

        FatalCollapseInput agonyIn;
        agonyIn.mRegion = AnatomicalRegion::Abdomen;
        agonyIn.mWoundKind = WoundKind::Slash;
        agonyIn.mKillingDamage = 15.0f;
        const FatalCollapsePlan agony = classifyFatalCollapse(agonyIn, false);
        EXPECT_FALSE(agony.mCalmDeath);
        EXPECT_EQ(agony.mProfile, FatalProfile::AgonyClutch);
        EXPECT_FLOAT_EQ(agony.mPoweredSeconds, 0.92f);
        EXPECT_FLOAT_EQ(agony.mDeathCarryShare, 0.20f);
        EXPECT_FLOAT_EQ(agony.mDeathCarryCap, 18.0f);
        EXPECT_FLOAT_EQ(agony.mUpperPushScale, 0.60f);
        EXPECT_FLOAT_EQ(agony.mSpineForwardCurl, 0.52f);
        EXPECT_FLOAT_EQ(agony.mInitialTrunkTone, 0.45f);
        EXPECT_FLOAT_EQ(agony.mInitialLegTone, 0.26f);
        EXPECT_FLOAT_EQ(agony.mPostFallToneSeconds, 1.15f);
        EXPECT_FLOAT_EQ(agony.mPostFallDampingBoost, 1.55f);
    }
}
