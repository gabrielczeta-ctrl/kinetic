// Fixed-step physics simulation orchestrator and per-stage ragdoll actuation,
// Jolt integration, strike/clash resolution, and diagnostics.

#include "ragdollentryincludes.hpp"

using namespace JPH;

namespace MWPhysics
{
    // OPENMW_RAGDOLL_SHOULDER_STEP_TRACE (log only, round 4 shoulder): each fixed
    // step, each shoulder's swing (clavicle body to upper arm body, deg) at
    // A = loop start (after the last step's post-step code), M = after the arm
    // layer and the reaction snaps, B = just before Jolt's Update, C = just after,
    // and P = the B pose advanced by the angular velocities Jolt leaves (its
    // position stage does not change velocities). P-B = velocity solve, C-P =
    // Jolt's position stage, M-A and B-M = our writers before the step,
    // A(next)-C = our writers after it. A 150-step ring per arm is printed when
    // the arm sticks (30 steps within 1 deg of its cone, motor > 30 deg off),
    // then every step for 60 steps.
    namespace
    {
        struct ShoulderStepRecord
        {
            std::uint64_t mStep = 0;
            float mA = -1, mM = -1, mB = -1, mP = -1, mC = -1, mRate = 0, mLimit = 0, mMotorZ = 0, mPoint = 0,
                  mClavicle = -1, mClavicleLimit = 0, mRateB = 0, mArmTorqueB = 0, mArmForceB = 0, mClTorqueB = 0;
            int mOwner = -1, mMode = -1, mKinematic = 0;
        };
        struct ShoulderStepRing
        {
            std::array<ShoulderStepRecord, 150> mRecords{};
            std::size_t mNext = 0;
            int mStuck = 0, mPrint = 0;
            JPH::Quat mParentB = JPH::Quat::sIdentity(), mChildB = JPH::Quat::sIdentity();
        };
        std::vector<std::pair<const void*, std::array<ShoulderStepRing, 2>>> sShoulderRings;
        std::uint64_t sShoulderStep = 0;

        float shoulderSwingDegrees(JPH::QuatArg q)
        {
            JPH::Quat swing, twist;
            q.Normalized().GetSwingTwist(swing, twist);
            return osg::RadiansToDegrees(2.0f * std::acos(std::min(1.0f, std::abs(swing.GetW()))));
        }

        void lockClavicles(PassiveRagdollEntry& e)
        {
            static const bool on = [] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_TEST_CLAVICLE_LOCK");
                return text && std::atoi(text) != 0;
            }();
            if (on && e.mPowered && e.mRagdoll)
                for (const auto* arm : { &e.mLeftArm, &e.mRightArm })
                    if (*arm)
                        e.mRagdoll->setSwingTwistJointLimits((*arm)->mFrame, 0.0f, 0.0f, 0.0f, 0.0f);
        }

        void probeShoulderStep(PassiveRagdollEntry& e, JPH::PhysicsSystem& physics, int phase, float dt)
        {
            static const bool on = RagdollCore::tuningText("OPENMW_RAGDOLL_SHOULDER_STEP_TRACE") != nullptr;
            if (!on || !e.mPowered || !e.mRagdoll)
                return;
            auto found = std::find_if(sShoulderRings.begin(), sShoulderRings.end(),
                [&](const auto& item) { return item.first == &e; });
            if (found == sShoulderRings.end())
                found = sShoulderRings.insert(sShoulderRings.end(), { &e, {} });
            JPH::BodyInterface& bodies = physics.GetBodyInterface();
            const auto log = [&](std::size_t side, const ShoulderStepRecord& r, const char* tag) {
                std::ostringstream line;
                line << std::fixed << std::setprecision(2) << "RAGDOLL_SHOULDER_STEP " << tag
                     << " actor=" << e.getPtr().getCellRef().getRefId() << " side=" << (side == 0 ? 'l' : 'r')
                     << " step=" << r.mStep << " A=" << r.mA << " M=" << r.mM << " B=" << r.mB << " P=" << r.mP
                     << " C=" << r.mC << " rate=" << r.mRate << " lim=" << r.mLimit << " mz=" << r.mMotorZ
                     << " pt=" << r.mPoint << " cl=" << r.mClavicle << " cllim=" << r.mClavicleLimit
                     << " own=" << r.mOwner << " mode=" << r.mMode << " kin=" << r.mKinematic << " rateB=" << r.mRateB
                     << " tqB=" << r.mArmTorqueB << " fB=" << r.mArmForceB << " cltqB=" << r.mClTorqueB;
                Log(Debug::Info) << line.str();
            };
            for (std::size_t side = 0; side < 2; ++side)
            {
                const auto& arm = side == 0 ? e.mLeftArm : e.mRightArm;
                const auto g = arm ? e.mRagdoll->getSwingTwistJointGeometry(arm->mShoulder) : std::nullopt;
                if (!g)
                    continue;
                const JPH::BodyID parent = e.mRagdoll->getBodyId(arm->mFrame), child = e.mRagdoll->getBodyId(arm->mShoulder);
                const auto swingOf = [&](JPH::QuatArg p, JPH::QuatArg c) {
                    return shoulderSwingDegrees((p * g->mParentFrame).Conjugated() * (c * g->mChildFrame));
                };
                const JPH::Quat rp = bodies.GetRotation(parent), rc = bodies.GetRotation(child);
                ShoulderStepRing& ring = found->second[side];
                ShoulderStepRecord& r = ring.mRecords[ring.mNext];
                if (phase == 0)
                {
                    r = ShoulderStepRecord{};
                    r.mStep = sShoulderStep;
                    r.mA = swingOf(rp, rc);
                    continue;
                }
                if (r.mStep != sShoulderStep)
                    continue;
                if (phase == 1)
                    r.mM = swingOf(rp, rc);
                else if (phase == 2)
                {
                    r.mB = swingOf(rp, rc);
                    ring.mParentB = rp;
                    ring.mChildB = rc;
                    // Velocities and accumulated forces our code leaves for this step.
                    r.mRateB = (bodies.GetAngularVelocity(child) - bodies.GetAngularVelocity(parent)).Length();
                    const auto accumulated = [&](JPH::BodyID id, bool torque) {
                        JPH::BodyLockRead lock(physics.GetBodyLockInterface(), id);
                        if (!lock.Succeeded() || lock.GetBody().GetMotionPropertiesUnchecked() == nullptr)
                            return 0.0f;
                        return torque ? lock.GetBody().GetAccumulatedTorque().Length()
                                      : lock.GetBody().GetAccumulatedForce().Length();
                    };
                    r.mArmTorqueB = accumulated(child, true);
                    r.mArmForceB = accumulated(child, false);
                    r.mClTorqueB = accumulated(parent, true);
                }
                if (phase != 3)
                    continue;
                const auto advance = [&](JPH::QuatArg q, JPH::BodyID id) {
                    const JPH::Vec3 w = bodies.GetAngularVelocity(id);
                    const float angle = w.Length() * dt;
                    return angle > 1e-7f ? (JPH::Quat::sRotation(w.Normalized(), angle) * q).Normalized() : JPH::Quat(q);
                };
                r.mC = swingOf(rp, rc);
                r.mP = swingOf(advance(ring.mParentB, parent), advance(ring.mChildB, child));
                r.mRate = (bodies.GetAngularVelocity(child) - bodies.GetAngularVelocity(parent)).Length();
                bool stuck = false;
                if (const auto m = e.mRagdoll->getMotorDebug(arm->mShoulder))
                {
                    r.mLimit = m->mSwingYLambda;
                    r.mMotorZ = m->mMotorLambda.GetZ();
                    stuck = m->mTargetError > osg::DegreesToRadians(30.0f)
                        && r.mC >= osg::RadiansToDegrees(std::min(g->mNormalHalfConeAngle, g->mPlaneHalfConeAngle)) - 1.0f;
                }
                if (const auto c = e.mRagdoll->getMotorDebug(arm->mFrame))
                {
                    r.mClavicle = shoulderSwingDegrees(c->mCurrentCS);
                    r.mClavicleLimit = c->mSwingYLambda;
                }
                RagdollCore::ConstraintImpulse impulse;
                if (e.mRagdoll->getConstraintImpulse(arm->mShoulder, impulse))
                    r.mPoint = impulse.mLinear;
                r.mOwner = static_cast<int>(e.mArmOwner[side]);
                r.mMode = e.mControllerOutput ? static_cast<int>(e.mControllerOutput->mMode) : -1;
                r.mKinematic = e.mRagdoll->isRootKinematic() ? 1 : 0;
                ring.mStuck = stuck ? ring.mStuck + 1 : 0;
                if (ring.mStuck == 30)
                {
                    for (std::size_t i = 1; i <= ring.mRecords.size(); ++i)
                        if (const auto& old = ring.mRecords[(ring.mNext + i) % ring.mRecords.size()]; old.mStep != 0)
                            log(side, old, "ring");
                    ring.mPrint = 60;
                }
                else if (ring.mPrint > 0)
                {
                    --ring.mPrint;
                    log(side, r, "now");
                }
                ring.mNext = (ring.mNext + 1) % ring.mRecords.size();
            }
        }
    }

    void clearShoulderStepRing(const void* entryPtr)
    {
        if (!entryPtr)
        {
            sShoulderRings.clear();
            return;
        }
        std::erase_if(sShoulderRings, [&](const auto& item) { return item.first == entryPtr; });
    }

    // OPENMW_RAGDOLL_ARMABS_TRACE (log only, round 4 shield arm): once a second
    // for every powered actor, each arm's absolute elevation in degrees above
    // the horizontal (upper arm to forearm body, forearm to hand body) in the
    // physics pose, the motor target and the render pose, with its owner.
    void PhysicsSystem::stepArmAbsTrace(float dt)
    {
        static const auto trace_tuned = RagdollCore::tuned<bool>(
            [] { return RagdollCore::tuningText("OPENMW_RAGDOLL_ARMABS_TRACE") != nullptr; });
        if (!trace_tuned.get())
            return;
        static float clock = 0.0f;
        clock += dt;
        if (clock < 1.0f)
            return;
        clock = 0.0f;
        for (auto& [ref, entryPtr] : mPassiveRagdolls)
        {
            PassiveRagdollEntry& e = *entryPtr;
            if (!e.mPowered || !e.mRagdoll)
                continue;
            const auto elev = [&](const RagdollCore::RagdollPose& pose, std::size_t a, std::size_t b) -> float {
                const auto p = e.mRagdoll->getWorldBodyPosition(pose, a);
                const auto q = e.mRagdoll->getWorldBodyPosition(pose, b);
                if (!p || !q)
                    return -999.0f;
                const JPH::Vec3 d(*q - *p);
                const float len = d.Length();
                return len > 1e-4f ? osg::RadiansToDegrees(std::asin(std::clamp(d.GetZ() / len, -1.0f, 1.0f)))
                                   : -999.0f;
            };
            const osg::Vec3f pos = e.getPtr().getRefData().getPosition().asVec3();
            std::ostringstream line;
            line << std::fixed << std::setprecision(0) << "RAGDOLL_ARMABS actor=" << e.getPtr().getCellRef().getRefId()
                 << " pos=" << pos.x() << ',' << pos.y() << ',' << pos.z();
            for (std::size_t side = 0; side < 2; ++side)
            {
                const auto& arm = side == 0 ? e.mLeftArm : e.mRightArm;
                const char* s = side == 0 ? "l" : "r";
                if (!arm)
                {
                    line << ' ' << s << "=none";
                    continue;
                }
                line << ' ' << s << "_up=" << elev(e.mCurrentPhysicsPose, arm->mShoulder, arm->mElbow)
                     << ' ' << s << "_fore=" << elev(e.mCurrentPhysicsPose, arm->mElbow, arm->mHand) << ' ' << s
                     << "_tup=" << elev(e.mMotorTargetPose, arm->mShoulder, arm->mElbow) << ' ' << s
                     << "_tfore=" << elev(e.mMotorTargetPose, arm->mElbow, arm->mHand) << ' ' << s
                     << "_rup=" << elev(e.mRenderPose, arm->mShoulder, arm->mElbow) << ' ' << s
                     << "_dup=" << elev(e.mArmAbsDrivePose, arm->mShoulder, arm->mElbow) << ' ' << s
                     << "_dfore=" << elev(e.mArmAbsDrivePose, arm->mElbow, arm->mHand) << ' ' << s
                     << "_own=" << e.armOwnerName(e.mArmOwner[side]) << ' ' << s << "_b=" << arm->mFrame << ','
                     << arm->mShoulder << ',' << arm->mElbow << ',' << arm->mHand;
                const auto swingTwist = [&](JPH::Quat q, const char* key) {
                    JPH::Quat swing, twist;
                    q.GetSwingTwist(swing, twist);
                    const float swingDeg = osg::RadiansToDegrees(2.0f * std::acos(std::min(1.0f, std::abs(swing.GetW()))));
                    const float sign = swing.GetW() < 0.0f ? -1.0f : 1.0f;
                    const float twistDeg = osg::RadiansToDegrees(2.0f * std::atan2(twist.GetX(), twist.GetW()));
                    line << ' ' << s << key << swingDeg << '/' << std::setprecision(2) << sign * swing.GetY() << '/'
                         << sign * swing.GetZ() << std::setprecision(0) << '/' << twistDeg;
                };
                if (const auto m = e.mRagdoll->getMotorDebug(arm->mShoulder))
                {
                    line << ' ' << s << "_motor=" << m->mMaximumTorque << '/' << m->mState << '/'
                         << osg::RadiansToDegrees(m->mTargetError);
                    // The constraint's own rotation and target (constraint
                    // space), the motor impulse (x=twist,y,z) and its cosine
                    // to the shortest way from the rotation to the target
                    // (+1 = toward the target), and the limit impulses
                    // twist/swingY/swingZ.
                    swingTwist(m->mCurrentCS, "_csq=");
                    swingTwist(m->mTargetCS, "_ctq=");
                    JPH::Quat diff = m->mCurrentCS.Conjugated() * m->mTargetCS;
                    if (diff.GetW() < 0.0f)
                        diff = -diff;
                    const JPH::Vec3 way = diff.GetXYZ();
                    const JPH::Vec3 lam = m->mMotorLambda;
                    const float cosine = way.Length() > 1e-6f && lam.Length() > 1e-6f
                        ? way.Normalized().Dot(lam.Normalized()) : 0.0f;
                    line << ' ' << s << "_mlam=" << lam.GetX() << ',' << lam.GetY() << ',' << lam.GetZ() << ' ' << s
                         << "_mcos=" << std::setprecision(2) << cosine << std::setprecision(0) << ' ' << s
                         << "_lim=" << m->mTwistLambda << ',' << m->mSwingYLambda << ',' << m->mSwingZLambda << ' ' << s
                         << "_wref=" << m->mWorldReference;
                }
                // The shoulder joint (clavicle frame to upper arm) as swing
                // and twist, in the physics pose and in the drive pose, and
                // its cone: swing deg/y/z/twist deg.
                if (const auto g = e.mRagdoll->getSwingTwistJointGeometry(arm->mShoulder))
                {
                    const auto joint = [&](const RagdollCore::RagdollPose& pose, const char* key) {
                        const auto p = e.mRagdoll->getWorldBodyRotation(pose, arm->mFrame);
                        const auto c = e.mRagdoll->getWorldBodyRotation(pose, arm->mShoulder);
                        if (!p || !c)
                            return;
                        const JPH::Quat q = ((*p * g->mParentFrame).Conjugated() * (*c * g->mChildFrame)).Normalized();
                        JPH::Quat swing, twist;
                        q.GetSwingTwist(swing, twist);
                        const float swingDeg = osg::RadiansToDegrees(2.0f * std::acos(std::min(1.0f, std::abs(swing.GetW()))));
                        const float sign = swing.GetW() < 0.0f ? -1.0f : 1.0f;
                        const float twistDeg
                            = osg::RadiansToDegrees(2.0f * std::atan2(twist.GetX(), twist.GetW()));
                        line << ' ' << s << key << swingDeg << '/' << std::setprecision(2) << sign * swing.GetY() << '/'
                             << sign * swing.GetZ() << std::setprecision(0) << '/' << twistDeg;
                    };
                    joint(e.mCurrentPhysicsPose, "_sh=");
                    joint(e.mArmAbsDrivePose, "_dsh=");
                    line << ' ' << s << "_cone=" << osg::RadiansToDegrees(g->mNormalHalfConeAngle) << '/'
                         << osg::RadiansToDegrees(g->mPlaneHalfConeAngle) << '/'
                         << osg::RadiansToDegrees(g->mTwistMinimum) << '/' << osg::RadiansToDegrees(g->mTwistMaximum);
                }
                // A raised arm the motor misses by over 30 deg: each arm
                // body's motion type/active/inverse mass/gravity factor/world
                // angular speed, and every enabled constraint on the arm's
                // bodies (subtype:body1-body2, x = not this actor's body).
                const auto m = e.mRagdoll->getMotorDebug(arm->mShoulder);
                if (m && m->mTargetError > osg::DegreesToRadians(30.0f)
                    && elev(e.mCurrentPhysicsPose, arm->mShoulder, arm->mElbow) > -30.0f)
                {
                    const std::size_t armBodies[] = { arm->mFrame, arm->mShoulder, arm->mElbow, arm->mHand };
                    const auto indexOf = [&](const JPH::Body* body) -> int {
                        if (!body)
                            return -2;
                        for (std::size_t i = 0; i < e.mRagdoll->getBodyCount(); ++i)
                            if (e.mRagdoll->getBodyId(i) == body->GetID())
                                return static_cast<int>(i);
                        return -1;
                    };
                    line << ' ' << s << "_bodies=";
                    for (const std::size_t b : armBodies)
                    {
                        const JPH::BodyID id = e.mRagdoll->getBodyId(b);
                        JPH::BodyLockRead lock(mPhysicsSystem.GetBodyLockInterface(), id);
                        if (!lock.Succeeded())
                            continue;
                        const JPH::Body& body = lock.GetBody();
                        const JPH::MotionProperties* mp = body.GetMotionPropertiesUnchecked();
                        line << b << ':' << static_cast<int>(body.GetMotionType()) << '/' << body.IsActive() << '/'
                             << std::setprecision(3) << (mp ? mp->GetInverseMassUnchecked() : 0.0f) << '/'
                             << (mp ? mp->GetGravityFactor() : 0.0f) << '/' << std::setprecision(2)
                             << body.GetAngularVelocity().Length() << std::setprecision(0) << ';';
                    }
                    line << ' ' << s << "_cons=";
                    for (const JPH::Ref<JPH::Constraint>& c : mPhysicsSystem.GetConstraints())
                    {
                        if (c->GetType() != JPH::EConstraintType::TwoBodyConstraint || !c->GetEnabled())
                            continue;
                        const auto* two = static_cast<const JPH::TwoBodyConstraint*>(c.GetPtr());
                        const int b1 = indexOf(two->GetBody1()), b2 = indexOf(two->GetBody2());
                        bool touches = false;
                        for (const std::size_t b : armBodies)
                            if (b != arm->mFrame
                                && (b1 == static_cast<int>(b) || b2 == static_cast<int>(b)))
                                touches = true;
                        if (!touches)
                            continue;
                        line << static_cast<int>(c->GetSubType()) << ':';
                        if (b1 >= 0) line << b1; else line << 'x';
                        line << '-';
                        if (b2 >= 0) line << b2; else line << 'x';
                        line << ';';
                    }
                }
            }
            line << " src=" << e.mArmAbsDriveSource << " dis=" << e.mArmAbsDisabled << std::setprecision(2)
                 << " slope=" << e.mSlopeStance << " teeter=" << e.mTeeter << " posture=" << e.mStaggerPosture.posture()
                 << std::setprecision(0) << " shield=" << e.mShield.has_value()
                 << " shield_b=" << (e.mShield ? static_cast<int>(e.mShield->mShieldBody) : -1) << " plan=" << e.mStaggerPosture.active()
                 << " hsc=" << e.mHscActive << " stage=" << static_cast<int>(e.mAttackStage)
                 << " atk=" << static_cast<int>(e.mAnimationAttack.mPhase)
                 << " trunk_own=" << e.armOwnerName(e.mBodyOwner[PassiveRagdollEntry::ChannelTrunk]);
            // Contacts on the arm bodies since the last line:
            // body>with[:otherBody]/layer/count/depth/normal (out of the arm).
            {
                std::scoped_lock lock(e.mContactMutex);
                line << " contacts=" << e.mArmAbsContacts.size();
                for (const auto& c : e.mArmAbsContacts)
                    line << ' ' << c.mBody << '>' << c.mWith << ':' << c.mOtherBody << '/' << c.mLayer << '/'
                         << c.mCount << '/' << std::setprecision(1) << c.mDepth << '/' << std::setprecision(2)
                         << c.mNormal.GetX() << ',' << c.mNormal.GetY() << ',' << c.mNormal.GetZ()
                         << std::setprecision(0);
                e.mArmAbsContacts.clear();
            }
            Log(Debug::Info) << line.str();
        }
    }


    void PhysicsSystem::traceStepDiagnostics(const char* phase, float dt, unsigned int frameNumber, unsigned joltSteps)
    {
#ifdef OPENMW_RAGDOLL_DEV_API
    // Bounded scalar diagnostics only. Distinguish the command consumed by
    // this step from the steering/controller result prepared after it.
    static const auto stepTrace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_STEP_TRACE") != nullptr; });
    static const auto& stepTrace = stepTrace_tuned.get();
    // Row budget per process. The historical 5400 covers ~40 s of one
    // walker; a play session records several runs, and a fall after
    // the budget cannot be rebuilt offline (2026-09-12). A numeric
    // value of the variable above 1 is the budget.
    static const auto stepTraceBudget_tuned = RagdollCore::tuned<unsigned>([] {
        const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_STEP_TRACE");
        const unsigned long parsed = text ? std::strtoul(text, nullptr, 10) : 0;
        return parsed > 1 ? static_cast<unsigned>(parsed) : 5400u;
    });
    static const auto& stepTraceBudget = stepTraceBudget_tuned.get();
    static unsigned stepTraceRows = 0;
        if (!stepTrace || stepTraceRows >= stepTraceBudget)
            return;
        for (const auto& [ref, entry] : mPassiveRagdolls)
        {
            if (!entry->mPowered || stepTraceRows >= stepTraceBudget)
                continue;
            ++stepTraceRows;
            const auto raw = entry->mRawTargetHorizontalVelocity;
            const auto filtered = entry->mTargetHorizontalVelocity;
            const auto facing = entry->mSteering.facing();
            const auto support = entry->mSupportEstimate;
            RagdollCore::RagdollTelemetry telemetry;
            const bool measured = entry->mRagdoll->captureTelemetry(telemetry) && telemetry.mTotalMass > 0;
            if (phase[0] == 'i' && entry->mFixedSteps == 0 && measured
                && RagdollCore::tuningText("OPENMW_RAGDOLL_REPLAY_POSE_TRACE"))
                for (std::size_t body = 0; body < telemetry.mBodies.size(); ++body)
                {
                    const auto& b = telemetry.mBodies[body];
                    Log(Debug::Info) << std::dec << std::setprecision(17)
                        << "RAGDOLL_REPLAY_INITIAL step=" << mJoltStepSerial << " body=" << body
                        << " body_id=" << entry->mRagdoll->getBodyId(body).GetIndexAndSequenceNumber()
                        << " player=" << (entry->getPtr() == MWMechanics::getPlayer())
                        << " position=" << b.mPosition.GetX() << ',' << b.mPosition.GetY() << ',' << b.mPosition.GetZ()
                        << " rotation=" << b.mRotation.GetX() << ',' << b.mRotation.GetY() << ',' << b.mRotation.GetZ() << ',' << b.mRotation.GetW()
                        << " velocity=" << b.mMotion.mLinearVelocity.GetX() << ',' << b.mMotion.mLinearVelocity.GetY() << ',' << b.mMotion.mLinearVelocity.GetZ()
                        << " angular_velocity=" << b.mMotion.mAngularVelocity.GetX() << ',' << b.mMotion.mAngularVelocity.GetY() << ',' << b.mMotion.mAngularVelocity.GetZ();
                }
            // Identify changes in the animation/reference input separately
            // from measured physics. This is not a hash of the final motor
            // command, which may also contain gait, arm and load corrections.
            std::uint64_t basePoseHash = 14695981039346656037ull;
            const auto hashScalar = [&](auto value) {
                for (const auto byte : std::bit_cast<std::array<std::uint8_t, sizeof(value)>>(value))
                {
                    basePoseHash ^= byte;
                    basePoseHash *= 1099511628211ull;
                }
            };
            for (const auto& transform : entry->motorBasePose().mBodyTransforms)
            {
                hashScalar(transform.mTranslation.GetX());
                hashScalar(transform.mTranslation.GetY());
                hashScalar(transform.mTranslation.GetZ());
                hashScalar(transform.mRotation.GetX());
                hashScalar(transform.mRotation.GetY());
                hashScalar(transform.mRotation.GetZ());
                hashScalar(transform.mRotation.GetW());
            }
            const auto rootPosition = entry->mRagdoll->getReferencePosition();
            const auto rootForward = entry->mRagdoll->getWorldVector(JPH::Vec3::sAxisY());
            const auto rootForwardValue = rootForward.value_or(JPH::Vec3::sZero());
            // Opt-in replay sidecar: capture the consumed reference, including
            // startup before Lua can begin recording. Animation channels alone
            // do not represent the frozen locomotion base used by this path.
            if (phase[0] == 'a' && RagdollCore::tuningText("OPENMW_RAGDOLL_REPLAY_POSE_TRACE"))
            {
                const auto& pose = entry->motorBasePose().mBodyTransforms;
                for (std::size_t body = 0; body < pose.size(); ++body)
                {
                    const auto& t = pose[body];
                    Log(Debug::Info) << std::dec << std::setprecision(17)
                        << "RAGDOLL_REPLAY_BASE step=" << mJoltStepSerial
                        << " player=" << (entry->getPtr() == MWMechanics::getPlayer())
                        << " body=" << body
                        << " position=" << t.mTranslation.GetX() << ',' << t.mTranslation.GetY() << ',' << t.mTranslation.GetZ()
                        << " rotation=" << t.mRotation.GetX() << ',' << t.mRotation.GetY() << ',' << t.mRotation.GetZ() << ',' << t.mRotation.GetW();
                }
            }
            JPH::Vec3 velocity = JPH::Vec3::sZero();
            if (measured)
                for (const auto& body : telemetry.mBodies)
                    velocity += body.mMotion.mLinearVelocity * (body.mMass / telemetry.mTotalMass);
            const auto load = [&](const std::optional<std::size_t>& foot) {
                return measured && foot ? 0.0 : -1.0;
            };
            const JPH::Vec3 requested = JPH::Vec3::sZero();
            const auto budgeted = entry->mJointSupportControllerOutput
                ? entry->mJointSupportControllerOutput->mAcceleration : JPH::Vec3::sZero();
            const auto hullDelta = entry->mJointSupportControllerOutput
                ? entry->mJointSupportControllerOutput->mHullProjectionDelta : std::nullopt;
            Log(Debug::Info) << std::dec << "RAGDOLL_STEP phase=" << phase << " integer_radix=10"
                << " actor=" << entry->getPtr().getCellRef().getRefId()
                << " player=" << (entry->getPtr() == MWMechanics::getPlayer())
                << " render=" << frameNumber << " step=" << mJoltStepSerial
                << " substep=" << joltSteps << " render_dt=" << dt << " physics_dt=" << mPhysicsDt
                << " backlog=" << mTimeAccumJolt
                << " raw=" << raw.GetX() << ',' << raw.GetY() << ',' << raw.GetZ()
                << " filtered=" << filtered.GetX() << ',' << filtered.GetY() << ',' << filtered.GetZ()
                << " facing=" << facing.GetX() << ',' << facing.GetY() << ',' << facing.GetZ()
                << " facing_request=" << entry->mRawFacingRequest.GetX() << ','
                << entry->mRawFacingRequest.GetY() << ',' << entry->mRawFacingRequest.GetZ()
                << " mode=" << (entry->mControllerOutput ? static_cast<int>(entry->mControllerOutput->mMode) : -1)
                << " reference_stage=0 reference_phase=0 reference_time=0"
                << " pelvis_height=" << (entry->mControllerInput ? entry->mControllerInput->mPelvisHeight : -1)
                << " placement_known=0 placement=0,0,0 coordinated_pose=0 feasibility_clamped=0"
                << " gait_profile_hash=0"
                << " left=" << (support ? static_cast<int>(support->mLeftFootSupported) : -1)
                << " right=" << (support ? static_cast<int>(support->mRightFootSupported) : -1)
                << " com_supported=" << (support ? static_cast<int>(support->mCenterOfMassSupported) : -1)
                << " motors=" << entry->mJointMotorsApplied
                << " joint_motor_peak_utilization=" << entry->mJointMotorPeakUtilization
                << " motor_stage=inactive upright_stage=inactive"
                << " measured=" << measured
                << " velocity=" << velocity.GetX() << ',' << velocity.GetY() << ',' << velocity.GetZ()
                << " left_load=" << load(entry->mLeftFootBodyIndex)
                << " right_load=" << load(entry->mRightFootBodyIndex)
                << " request_valid=0"
                << " base_pose_hash=" << basePoseHash
                << " root=" << rootPosition.GetX() << ',' << rootPosition.GetY() << ',' << rootPosition.GetZ()
                << " root_forward_valid=" << rootForward.has_value()
                << " root_forward=" << rootForwardValue.GetX() << ',' << rootForwardValue.GetY()
                << ',' << rootForwardValue.GetZ()
                << " requested_accel=" << requested.GetX() << ',' << requested.GetY() << ',' << requested.GetZ()
                << " support_valid=" << entry->mJointSupportControllerOutput.has_value()
                << " support_applied=" << entry->mJointSupportControlApplied
                << " animation_assisted=" << entry->mAnimationAssistedActuation
                // The removed animation-assisted routes' external pelvis
                // assist, heading reference and stance anchor columns stay
                // at their idle values so existing log readers still parse.
                << " external_assist=0 external_assist_saturated=0"
                << " external_assist_requested_force=0,0,0 external_assist_force=0,0,0"
                << " external_assist_requested_tilt_torque=0,0,0"
                << " external_assist_requested_yaw_torque=0,0,0 external_assist_torque=0,0,0"
                << " external_assist_torque_saturated=0 assisted_heading_known=0"
                << " coherent_reference_phase=0 coherent_stance=0 coherent_handoff_weight=0"
                << " coherent_translation_allowed=0 coherent_anchor_body=-1"
                << " coherent_position_anchor_known=0 coherent_position_anchor=0,0,0"
                << " coherent_position_error=0,0,0 coherent_position_correction=0,0,0"
                << " coherent_position_saturated=0 coherent_position_ik=0"
                << " physical_yaw=0 desired_yaw=0 assisted_reference_yaw=0"
                << " assisted_reference_yaw_rate=0 assisted_reference_yaw_acceleration=0"
                << " physical_yaw_rate=0"
                << " locomotion_interrupted=" << entry->mLocomotionInterrupted
                << " hull_known=" << hullDelta.has_value()
                << " hull_delta=" << (hullDelta ? hullDelta->GetX() : 0)
                << ',' << (hullDelta ? hullDelta->GetY() : 0)
                << " friction_limited=" << (entry->mJointSupportControllerOutput
                    && entry->mJointSupportControllerOutput->mFrictionLimited)
                << " budgeted_accel=" << budgeted.GetX() << ',' << budgeted.GetY() << ',' << budgeted.GetZ();
            // Same bounded trace window, after all command overrides and
            if (phase[0] == 'a' && entry->mFixedSteps < 16
                && RagdollCore::tuningText("OPENMW_RAGDOLL_REPLAY_POSE_TRACE"))
                for (std::size_t body = 1; body < entry->mRagdoll->getBodyCount(); ++body)
                {
                    RagdollCore::MotorTargetTelemetry motor;
                    if (!entry->mRagdoll->captureMotorTargetTelemetry(body, motor)) continue;
                    const auto q = motor.mTargetOrientation.value_or(JPH::Quat::sIdentity());
                    const auto v = motor.mTargetAngularVelocity;
                    Log(Debug::Info) << std::dec << std::setprecision(17)
                        << "RAGDOLL_STARTUP_COMMAND step=" << mJoltStepSerial << " body=" << body
                        << " target=" << q.GetX() << ',' << q.GetY() << ',' << q.GetZ() << ',' << q.GetW()
                        << " hinge=" << motor.mTargetHingeAngle.value_or(0)
                        << " velocity=" << v.GetX() << ',' << v.GetY() << ',' << v.GetZ()
                        << " stiffness_mode=" << motor.mSpring.mStiffnessMode
                        << " spring=" << motor.mSpring.mFrequencyOrStiffness << " damping=" << motor.mSpring.mDamping;
                }
            // Same bounded trace window, after all command overrides and
            // before Jolt Update. Identify joints by body, not by a role
            // which changes at touchdown. Angles are radians; quaternion
            // order is XYZW in the reported constraint/world target space.
            if (phase[0] == 'a' && entry->mLeftLeg && entry->mRightLeg)
                for (const auto* leg : { &*entry->mLeftLeg, &*entry->mRightLeg })
                    for (const auto body : { leg->mHip, leg->mKnee, leg->mFoot })
                    {
                        RagdollCore::MotorTargetTelemetry motor;
                        const bool valid = entry->mRagdoll->captureMotorTargetTelemetry(body, motor);
                        const auto current = motor.mCurrentOrientation.value_or(JPH::Quat::sIdentity());
                        const auto target = motor.mTargetOrientation.value_or(JPH::Quat::sIdentity());
                        std::optional<float> nativeClamp;
                        if (valid && !motor.mWorldOrientation && motor.mRequestedOrientation)
                            if (const auto geometry = entry->mRagdoll->getSwingTwistJointGeometry(body))
                            {
                                const auto requested = (geometry->mParentFrame * *motor.mRequestedOrientation
                                    * geometry->mChildFrame.Conjugated()).Normalized();
                                if (const auto limited = RagdollCore::clampSwingTwistJointOrientation(
                                        *geometry, JPH::Quat::sIdentity(), requested))
                                {
                                    const auto delta = (requested * limited->Conjugated()).Normalized();
                                    nativeClamp = 2 * std::atan2(delta.GetXYZ().Length(), std::abs(delta.GetW()));
                                }
                            }
                        Log(Debug::Info) << std::dec << "RAGDOLL_LEG_COMMAND integer_radix=10 actor=" << entry->getPtr().getCellRef().getRefId()
                            << " step=" << mJoltStepSerial << " body=" << body
                            << " valid=" << valid << " motors=" << entry->mJointMotorsApplied
                            << " stage=0 stance=0"
                            << " world=" << motor.mWorldOrientation
                            << " orientation_known=" << (motor.mCurrentOrientation && motor.mTargetOrientation)
                            << " current=" << current.GetX() << ',' << current.GetY() << ',' << current.GetZ() << ',' << current.GetW()
                            << " target=" << target.GetX() << ',' << target.GetY() << ',' << target.GetZ() << ',' << target.GetW()
                            // Reference-walker columns kept for trace readers.
                            << " load_torque_known=0 load_torque=0,0,0"
                            << " hinge_known=" << (motor.mCurrentHingeAngle && motor.mTargetHingeAngle)
                            << " hinge_current=" << motor.mCurrentHingeAngle.value_or(0)
                            << " hinge_target=" << motor.mTargetHingeAngle.value_or(0)
                            << " error=" << motor.mAngularError
                            // Submitted-to-final change may also include
                            // later overrides. It is not a limit-only metric.
                            << " target_adjustment=" << motor.mTargetClampDelta
                            << " native_limit_known=" << nativeClamp.has_value()
                            << " native_limit_clamp=" << nativeClamp.value_or(0)
                            << " stiffness_mode=" << motor.mSpring.mStiffnessMode
                            << " spring=" << motor.mSpring.mFrequencyOrStiffness
                            << " damping=" << motor.mSpring.mDamping;
                    }
        }
#else
        (void)phase;
        (void)dt;
        (void)frameNumber;
        (void)joltSteps;
#endif
    }

    void PhysicsSystem::stepPrePhysicsEntryActuation(
        const MWWorld::LiveCellRefBase* ref, PassiveRagdollEntry& entry, bool firstStepOfFrame)
    {
        if (entry.mCurrentPhysicsPoseCaptured)
        {
            entry.mPreviousPhysicsPose = entry.mCurrentPhysicsPose;
            entry.mPreviousSynchronizedActorPosition = entry.mSynchronizedActorPosition;
        }
        entry.beginContactStep(mJoltStepSerial, mPhysicsDt);
        // The actor's position is written once a rendered frame,
        // after the steps: new on the frame's first step only.
        entry.updateSituation(mPhysicsDt, firstStepOfFrame);
        entry.stepWeaponImpact(mPhysicsDt, mPhysicsSystem.GetBodyInterface());
        entry.trackDuelMotion(mPhysicsDt, mPhysicsSystem.GetBodyInterface());
        entry.stepDying(mPhysicsDt);
        entry.refreshBodyLifecycle(mPhysicsDt);
        entry.beginArmClaims(mPhysicsDt); // Balance V3: before the step's first arm claim (armdrive.cpp)
        entry.stepReactionExtras(mPhysicsDt);
        entry.mJointMotorsApplied = false;
        entry.mAppliedUprightControllerOutput.reset();
        entry.mUprightControlApplied = false;
        entry.mAnimationAssistedActuation = false;
        entry.mAdaptedMotorTargetCaptured = false;
        entry.mJointSupportControlApplied = false;
        entry.mJointSupportContact = false;
        entry.mJointSupportMotorUtilization = 0;
        entry.mJointMotorPeakUtilization = 0;
        if (entry.mGrab && entry.mGrab->mBody < entry.mRagdoll->getBodyCount())
        {
            // Manual grab: a spring-damper toward the anchor, full
            // force at 20 units of separation, capped at the grab
            // strength; the balance controller sees an external force.
            JPH::BodyInterface& bodyInterface = mPhysicsSystem.GetBodyInterface();
            const JPH::BodyID bodyId = entry.mRagdoll->getBodyId(entry.mGrab->mBody);
            const JPH::Vec3 offset(entry.mGrab->mAnchor - bodyInterface.GetCenterOfMassPosition(bodyId));
            const JPH::Vec3 velocity = bodyInterface.GetLinearVelocity(bodyId);
            const float stiffness = entry.mGrab->mMaxForce / 20.0f;
            JPH::Vec3 force = offset * stiffness - velocity * (stiffness * 0.05f);
            const float length = force.Length();
            if (length > entry.mGrab->mMaxForce)
                force *= entry.mGrab->mMaxForce / length;
            if (!force.IsNearZero())
                bodyInterface.AddForce(bodyId, force, JPH::EActivation::Activate);
        }
        if (entry.mPowered)
        {
            entry.refreshStanceItemActivity();
            if (entry.mRagdoll)
            {
                JPH::BodyInterface& itemBi = mPhysicsSystem.GetBodyInterface();
                const std::size_t rCount = entry.mRagdoll->getBodyCount();
                const bool rollNoclip = entry.rollWeaponNoclip();
                if (entry.mShield && entry.mShield->mShieldBody < rCount)
                {
                    const JPH::BodyID sid = entry.mRagdoll->getBodyId(entry.mShield->mShieldBody);
                    const JPH::ObjectLayer wantLayer
                        = (entry.shieldActive() && !rollNoclip) ? Layers::RAGDOLL : Layers::VISUAL_ONLY;
                    if (!sid.IsInvalid() && itemBi.GetObjectLayer(sid) != wantLayer)
                        itemBi.SetObjectLayer(sid, wantLayer);
                }
                if (entry.mWeapon && entry.mWeapon->mAttached && entry.mWeapon->mWeaponBody < rCount)
                {
                    const JPH::BodyID wid = entry.mRagdoll->getBodyId(entry.mWeapon->mWeaponBody);
                    const JPH::ObjectLayer wantLayer
                        = (entry.weaponActive() && !rollNoclip) ? Layers::RAGDOLL : Layers::VISUAL_ONLY;
                    if (!wid.IsInvalid() && itemBi.GetObjectLayer(wid) != wantLayer)
                        itemBi.SetObjectLayer(wid, wantLayer);
                }
                // Prevent fallen actors from tobogganing 1,000+ units endlessly
                // down hills before their get-up animation can trigger.
                if (!entry.mRagdoll->isRootKinematic() && entry.mControllerOutput
                    && (entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Falling
                        || entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Fallen)
                    && entry.mSituationKnown && !entry.mSituation.mAirborne
                    && entry.mSituation.mGroundUnderBody && entry.mSituation.mBodyAboveGround < 38.0f)
                {
                    const float hSpeed
                        = std::hypot(entry.mSituationVelocity.GetX(), entry.mSituationVelocity.GetY());
                    if (hSpeed > 28.0f)
                    {
                        const float keepLin = std::max(0.65f, 1.0f - 2.4f * mPhysicsDt);
                        const float keepAng = std::max(0.60f, 1.0f - 3.0f * mPhysicsDt);
                        for (std::size_t biIdx = 0; biIdx < rCount; ++biIdx)
                        {
                            if (entry.isDetachedWeaponBody(biIdx))
                                continue;
                            const JPH::BodyID bid = entry.mRagdoll->getBodyId(biIdx);
                            if (bid.IsInvalid() || !itemBi.IsActive(bid))
                                continue;
                            JPH::Vec3 lv = itemBi.GetLinearVelocity(bid);
                            lv.SetX(lv.GetX() * keepLin);
                            lv.SetY(lv.GetY() * keepLin);
                            itemBi.SetLinearAndAngularVelocity(
                                bid, lv, itemBi.GetAngularVelocity(bid) * keepAng);
                        }
                    }
                }
            }
            // A hit stun suspends the pose drive entirely: holding the
            // authored pose while the impulse plays out damps the
            // reaction into a slow lean, which reads as a delayed hit.
            // With the motors released the body takes the impulse at
            // once and the controller decides on the way out.
            // A hit stun keeps the drive for the absorbed and
            // staggering bands so the legs can step under the body;
            // only an expected knock-down releases the motors
            // entirely. The stagger band masks the upper body at the
            // drive call, so the reaction reads instantly.
            bool drive = !entry.mControllerOutput || entry.mControllerOutput->mDriveJointMotors;
            if (entry.mDying && entry.mFatalCollapsePlan && entry.mFatalCollapsePlan->mCalmDeath
                && entry.mDeathPhase == RagdollCore::DeathPhase::Toppling && !entry.mCorpseTone.mMotorsOff)
                drive = true;
             bool protectiveArmDrive = false;
            // A body that is falling, down or still getting up cannot
            // swing: the AI keeps driving attacks through the fall and
            // the animation hit path lands them from the floor.
            if (entry.mPowered && entry.mControllerOutput)
            {
                const auto mode = entry.mControllerOutput->mMode;
                // An animation-held (kinematic) root is not falling, even
                // when the controller mode transiently says so during an
                // attack; the protective arm mask is for dynamic falls.
                protectiveArmDrive = !entry.mRagdoll->isRootKinematic()
                    && RagdollCore::protectiveArmDriveEnabled(mode,
                    entry.mLeftArmTarget && entry.mLeftArmTarget->mBrace,
                    entry.mRightArmTarget && entry.mRightArmTarget->mBrace);
                if (protectiveArmDrive)
                    drive = true;
                if (mode == RagdollCore::ActiveControllerMode::Falling
                    || mode == RagdollCore::ActiveControllerMode::Fallen
                    || mode == RagdollCore::ActiveControllerMode::GettingUp
                    || mode == RagdollCore::ActiveControllerMode::BlendBack)
                {
                    auto& stats = entry.getPtr().getClass().getCreatureStats(entry.getPtr());
                    if (stats.getAttackingOrSpell())
                        stats.setAttackingOrSpell(false);
                }
            }
            // A fallen actor tries to get back up on its own. The
            // controller still decides when it can: it waits out its
            // own recovery delay and requires the body to have
            // settled, so this only removes the need for an external
            // request that nothing in ordinary gameplay issues.
            if (mPassiveRagdollProfile && mPassiveRagdollProfile->mActiveController.mAutomaticRecovery
                && entry.mPowered && !entry.mRecoveryRequested && entry.mControllerOutput
                && entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Fallen)
                entry.mRecoveryRequested = true;
            // Hold the get-up's own final pose through the settle
            // phase. The live animation returns to the idle clip the
            // moment the get-up completes, and driving that (while the
            // upright assist fights for the root) jerks the freshly
            // risen body back down before the recovery can latch.
            if (mPassiveRagdollProfile
                && mPassiveRagdollProfile->mActiveController.mLocomotionRoute
                    == RagdollCore::LocomotionRoute::KinematicRoot
                && entry.mControllerOutput && entry.mMotorTargetCaptured)
            {
                const auto mode = entry.mControllerOutput->mMode;
                if (mode == RagdollCore::ActiveControllerMode::GettingUp)
                    entry.mRecoveryReferencePose = entry.mMotorTargetPose;
                else if (mode != RagdollCore::ActiveControllerMode::BlendBack)
                    entry.mRecoveryReferencePose.reset();
            }
#ifdef OPENMW_RAGDOLL_DEV_API
            if (RagdollCore::tuningText("OPENMW_RAGDOLL_RECOVERY_TRACE"))
            {
                static unsigned recoveryTraceSamples = 0;
                if (recoveryTraceSamples < 20000)
                {
                    ++recoveryTraceSamples;
                    const auto recoveryDirection = entry.mControllerOutput
                            && entry.mControllerOutput->mRecoveryDirection
                        ? (*entry.mControllerOutput->mRecoveryDirection
                                == RagdollCore::RecoveryDirection::FaceUp
                            ? 1 : 0)
                        : -1;
                    Log(Debug::Info) << std::dec << std::setprecision(4)
                        << "RAGDOLL_RECOVERY step=" << mJoltStepSerial
                        << " serial=" << entry.mSerial
                        << " player=" << (entry.getPtr() == MWMechanics::getPlayer() ? 1 : 0)
                        << " actor=" << entry.getPtr().getCellRef().getRefId()
                        << " mode=" << (entry.mControllerOutput
                                ? static_cast<int>(entry.mControllerOutput->mMode) : -1)
                        << " mode_time=" << (entry.mControllerOutput
                                ? entry.mControllerOutput->mTimeInMode : 0.0f)
                        << " requested=" << entry.mRecoveryRequested
                        << " started=" << entry.mRecoveryAnimationStarted
                        << " finished=" << entry.mRecoveryAnimationFinished
                        << " handover=" << entry.mRecoveryHandoverPending
                        << " face_up=" << recoveryDirection
                        << " up=" << (entry.mControllerInput
                                ? entry.mControllerInput->mPelvisUpDot : -2.0f)
                        << " torso=" << (entry.mControllerInput
                                ? entry.mControllerInput->mTorsoUpDot : -2.0f)
                        << " com_speed=" << (entry.mControllerInput
                                ? entry.mControllerInput->mCenterOfMassVelocity.Length() : -1.0f)
                        << " feet=" << (entry.mSupportEstimate
                                ? static_cast<int>(entry.mSupportEstimate->mLeftFootSupported)
                                    + static_cast<int>(entry.mSupportEstimate->mRightFootSupported)
                                : -1)
                        << " upright=" << entry.mUprightControlApplied
                        << " have_upright=" << (entry.mUprightControllerOutput ? 1 : 0)
                        << " use_support=" << (entry.mUprightUseJointSupport ? 1 : 0)
                        << " root_kin=" << (entry.mRagdoll->isRootKinematic() ? 1 : 0)
                        << " drive=" << (entry.mControllerOutput
                                ? (entry.mControllerOutput->mDriveJointMotors ? 1 : 0)
                                : -1)
                        << " fault=" << entry.mPoweredControlFailureLine
                        << " pforce=" << (entry.mAppliedUprightControllerOutput
                                ? entry.mAppliedUprightControllerOutput->mPelvisForce.Length()
                                : -1.0f)
                        << " tup2=" << [&] {
                               if (entry.mTorsoBodyIndex)
                                   if (const auto rotation = entry.mRagdoll->getWorldBodyRotation(
                                           entry.mMotorTargetPose, *entry.mTorsoBodyIndex))
                                       return (*rotation * entry.mTorsoLocalUp).GetZ();
                               return 0.0f;
                           }();
                }
            }
#endif
            if (mPassiveRagdollProfile)
            {
                if (entry.getPtr() == MWMechanics::getPlayer())
                    updatePlayerStrikeAim(entry);
                entry.stepWeaponSwing(mPhysicsDt, mRagdollWeaponSwing,
                    entry.mRuntimeProfile ? *entry.mRuntimeProfile : *mPassiveRagdollProfile);
                entry.publishContactState();
            }
            // An AI strike follows the vanilla attack animation. The
            // striking arm keeps the animation's joint rotations that
            // are already in the drive pose (applyArmTargets leaves it
            // alone while the strike runs) instead of chasing a solved
            // hand position, and the swing motors give both arms the
            // authority to track the fast release. When the clip cannot
            // reach what the strike is aimed at - a prone victim below
            // the swing, an elevated one above it - the target is
            // biased toward the aim point, clamped to the arm's reach,
            // so the blow still arrives.
            if (entry.mAiStrikeActive && entry.mRightArm && entry.mRightArmTarget
                && entry.mAiStrikeAimPoint && entry.mCurrentPhysicsPoseCaptured)
            {
                if (const auto target = entry.strikeAssistTarget(*entry.mAiStrikeAimPoint))
                    entry.mRightArmTarget->mWorldTarget = *target;
            }
#ifdef OPENMW_RAGDOLL_DEV_API
            // Dev A/B: extra velocity solver iterations while an AI
            // strike follows the animation on a kinematic root, so a
            // stiff shoulder spring can drag the whole arm chain.
            if (const char* spec = RagdollCore::tuningText("OPENMW_RAGDOLL_STRIKE_SOLVER_STEPS"))
            {
                const bool wanted = entry.mAiStrikeActive && entry.mRagdoll->isRootKinematic();
                const std::uint32_t steps = wanted ? static_cast<std::uint32_t>(std::atoi(spec))
                                                   : (entry.mWeapon ? entry.mWeapon->mVelocitySolverSteps : 0u);
                entry.mRagdoll->setPoweredVelocitySolverSteps(steps);
            }
#endif
            if (mPassiveRagdollProfile && entry.mLeftArm)
            {
                // Only on the kinematic root: an opened shoulder changes
                // a dynamic body's angular momentum, which was measured
                // to topple the reference walker.
                const bool wanted = entry.mAiStrikeActive && entry.mSwingArmIsRight
                    && entry.mRagdoll->isRootKinematic();
                if (wanted != entry.mAiStrikeOffArmMotorsActive)
                {
                    const auto& rigProfile
                        = entry.mRuntimeProfile ? *entry.mRuntimeProfile : *mPassiveRagdollProfile;
                    entry.requestArmMotors(rigProfile, *entry.mLeftArm, mRagdollWeaponSwing, wanted, wanted);
                    entry.mAiStrikeOffArmMotorsActive = wanted;
                    if (!wanted)
                        entry.restoreRestingShoulderLimits(rigProfile, 0);
                }
            }
            if (mPassiveRagdollProfile)
            {
                entry.updateWeaponSupport(mPhysicsSystem, mPhysicsDt, mJoltStepSerial, mRagdollWeaponSwing,
                    entry.mRuntimeProfile ? *entry.mRuntimeProfile : *mPassiveRagdollProfile);
                entry.updateBraceArms(mPassiveRagdollProfile->mActiveController);
                entry.updateSupportReach(mPassiveRagdollProfile->mActiveController);
                entry.updateMantle(mPhysicsDt, mPassiveRagdollProfile->mActiveController);
                entry.updateWallRun(mPhysicsDt);
                entry.updateFallGrab(mPassiveRagdollProfile->mActiveController);
                entry.updateDropRoll(mPhysicsDt, mPassiveRagdollProfile->mActiveController);
                entry.watchArmsBehind(mPhysicsDt);
            }
            if (mPassiveRagdollProfile)
            {
                entry.updatePlayerGuard(mRagdollWeaponSwing,
                    entry.mRuntimeProfile ? *entry.mRuntimeProfile : *mPassiveRagdollProfile);
                entry.updateNpcOffHand(
                    entry.mRuntimeProfile ? *entry.mRuntimeProfile : *mPassiveRagdollProfile);
                entry.updateFirstPersonWeaponRest(mRagdollWeaponSwing);
                // The arms' motors, once (the motor layer).
                entry.flushArmMotors();
                entry.stepArmTargets(
                    mPhysicsDt, entry.mRuntimeProfile ? *entry.mRuntimeProfile : *mPassiveRagdollProfile);
                // AERIAL-01: a strike in a jump shapes the trunk and the
                // legs (from the planners' stages, just stepped).
                entry.stepAerialStrike(mPhysicsDt);
                // RXN-02 V2: the reaction controller's step; its snaps
                // on the trunk and the head (never past the head cap).
                {
                    const auto [trunkSnap, headSnap] = entry.stepReactionV2(mPhysicsDt);
                    JPH::BodyInterface& snapBodies = mPhysicsSystem.GetBodyInterface();
                    const auto snap = [&](std::optional<std::size_t> index, JPH::Vec3Arg add, float cap) {
                        if (!index || add.LengthSq() < 1e-8f || *index >= entry.mRagdoll->getBodyCount())
                            return;
                        const JPH::BodyID body = entry.mRagdoll->getBodyId(*index);
                        const JPH::Vec3 before = snapBodies.GetAngularVelocity(body);
                        JPH::Vec3 after = before + add;
                        if (after.Length() > cap)
                            after = before.Length() >= cap ? before : after * (cap / after.Length());
                        snapBodies.SetAngularVelocity(body, after);
                    };
                    snap(entry.mTorsoBodyIndex, trunkSnap, 12.0f);
                    snap(entry.mHeadBodyIndex, headSnap, entry.mReactionV2.settings().mHeadSpinCap);
                }
                probeShoulderStep(entry, mPhysicsSystem, 1, mPhysicsDt);
            }
            // Advance the standing hand-over blend once per fixed step;
            // it only runs while standing drives the motors.
            if (!drive
                || (entry.mControllerOutput
                    && (entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp
                        || entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::BlendBack)))
                entry.mHandover.reset();
            else
                entry.mHandover.step(mPhysicsDt, entry.mSteeringProfile);
            // Disable self-collision between the actor's own calves & boots while
            // actively standing/walking/running or rising (GettingUp / BlendBack)
            // so combat turns and get-ups never scissor-hook a swinging shin behind
            // the planted leg; restore on fall or death so corpses settle and sleep
            // cleanly with solid leg-on-leg contact.
            const bool aliveLocomotion = drive && entry.mPowered && entry.mControllerOutput
                && (RagdollCore::isDrivenControllerMode(entry.mControllerOutput->mMode)
                    || entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp
                    || entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::BlendBack)
                && !entry.getPtr().isEmpty() && entry.getPtr().getClass().isActor()
                && !entry.getPtr().getClass().getCreatureStats(entry.getPtr()).isDead();
            entry.syncLowerLegSelfCollision(aliveLocomotion);
            const bool animationKinematicRootRoute = mPassiveRagdollProfile
                && mPassiveRagdollProfile->mActiveController.mLocomotionRoute
                    == RagdollCore::LocomotionRoute::KinematicRoot;
            // A held root takes absorbed and staggering hits on its
            // feet: the limbs keep following the live animation, the
            // struck body takes the physical impulse, the root recoils,
            // and a stagger lets the arms and head go slack. Releasing
            // every motor for the length of the stun leaves a held body
            // hanging from its pelvis: it folds at the waist on every
            // landed blow.
            const bool heldRootReaction = animationKinematicRootRoute && entry.mLocomotionInterrupted
                && entry.mRagdoll->isRootKinematic();
            // Any other interruption (a released root, a Fall hit)
            // removes the pose motors so the impact controller can
            // decide whether the unassisted body braces or falls.
            // A falling body keeps its motors with a protective pose
            // (PassiveRagdollEntry::stepFallProtect, FALL_PROTECT).
            // Paralyze as a stiff fall (ragdollcore lifecycle, item 3):
            // the motors hold the pose the effect found it in; no fall
            // protection, no catch. The first step pushes the chest
            // and head so a body balanced on its feet still goes over.
            if (mPassiveRagdollProfile
                && entry.currentBodyLifecycle().mState == RagdollCore::BodyLifecycleState::ParalyzedStiff)
            {
                const auto& stiffProfile
                    = entry.mRuntimeProfile ? *entry.mRuntimeProfile : *mPassiveRagdollProfile;
                entry.stopFallProtect(stiffProfile);
                entry.mJointSupportControllerOutput.reset();
                entry.mRagdoll->beginActuationStep(false);
                entry.mRagdoll->driveToPoseUsingMotors(entry.mParalyzePose);
                if (entry.mParalyzePushPending)
                {
                    entry.mParalyzePushPending = false;
                    static const auto paralyze_tuned
                        = RagdollCore::tuned([] { return RagdollCore::paralyzeStiffSettings(); });
                    const JPH::Vec3 velocity = entry.mControllerInput
                        ? entry.mControllerInput->mCenterOfMassVelocity
                        : JPH::Vec3::sZero();
                    const JPH::Vec3 push = RagdollCore::paralyzePush(
                        entry.reactionForward(), velocity, paralyze_tuned.get().mPush);
                    std::vector<float> share(stiffProfile.mBodies.size(), 0.0f);
                    for (std::size_t i = 0; i < share.size(); ++i)
                    {
                        const std::string& name = stiffProfile.mBodies[i].mName;
                        if (name.find("spine") != std::string::npos || name == "neck" || name == "head")
                            share[i] = 1.0f;
                    }
                    entry.mRagdoll->addLinearVelocity(push, share);
                }
                return;
            }
            if (mPassiveRagdollProfile
                && entry.stepFallProtect(mPhysicsDt,
                    entry.mRuntimeProfile ? *entry.mRuntimeProfile : *mPassiveRagdollProfile,
                    animationKinematicRootRoute && entry.mLocomotionInterrupted && !heldRootReaction))
            {
                entry.mJointSupportControllerOutput.reset();
                return;
            }
            if (animationKinematicRootRoute && entry.mLocomotionInterrupted && !heldRootReaction)
            {
                entry.mJointSupportControllerOutput.reset();
                entry.mRagdoll->beginActuationStep(false);
                entry.mRagdoll->disableMotors();
                return;
            }
            const bool animationAssisted = mPassiveRagdollProfile && entry.mMotorTargetCaptured
                && entry.mControllerOutput
                && RagdollCore::animationRouteHasControl(
                    entry.mUprightControllerOutput.has_value(), entry.mRagdoll->isRootKinematic())
                && entry.mPelvisBodyIndex
                && RagdollCore::shouldUseAnimationAssistedActuation(
                    mPassiveRagdollProfile->mActiveController.mLocomotionRoute,
                    entry.mControllerOutput->mMode, drive,
                    entry.mLocomotionInterrupted && !heldRootReaction);
            if (animationAssisted)
            {
                // Kinematic-root route. Vanilla-faithful limbs: the
                // game's own walk, run and combat clips already match
                // its movement speed and the kinematic root follows
                // the actor, so the limbs follow the live animation
                // directly.
                const auto& activeProfile = mPassiveRagdollProfile->mActiveController;
                RagdollCore::RagdollPose animationTargetPose = entry.mMotorTargetPose;
                entry.mJointSupportControllerOutput.reset();
                entry.mRagdoll->beginActuationStep(protectiveArmDrive);
                RagdollCore::RagdollPose drivePose = animationTargetPose;
                if (!entry.mCurrentPhysicsPoseCaptured
                    || !RagdollCore::interpolateRagdollPoses(entry.mCurrentPhysicsPose,
                        animationTargetPose, activeProfile.mKinematicRootPoseTrackingBlend, drivePose))
                {
                    entry.failPoweredControl(__LINE__);
                    return;
                }
                // RXN-02 M1: each pose writer records its layer; the
                // leases compose them (composeEnd, before the drive).
                using Owner = RagdollCore::BodyOwner;
                const auto gated = [&](std::optional<Owner> owner, auto&& write) {
                    entry.gateBegin(drivePose);
                    write();
                    entry.gateEnd(drivePose, owner);
                };
                entry.composeBegin(drivePose);
                gated(std::nullopt, [&] { entry.applySwingBodyPose(drivePose); });
                gated(std::nullopt,
                    [&] { entry.applyArmTargets(drivePose, entry.armSolveBase(animationTargetPose)); });
                gated(std::nullopt, [&] { entry.applyWeaponFixtureYaw(drivePose); });
                gated(Owner::Balance,
                    [&] { entry.applyBalanceLegCorrection(drivePose, animationTargetPose, activeProfile); });
                gated(Owner::Locomotion, [&] {
                    entry.applyLegTravelYaw(drivePose, mPhysicsDt);
                    if (!entry.applyFootfall(drivePose, animationTargetPose, mPhysicsDt))
                    {
                        entry.applyRunBackKick(drivePose);
                        entry.applyFootGrounding(drivePose, mPhysicsDt);
                        entry.applySwingClearance(drivePose);
                    }
                    // The clip Footfall stepped from, every physics step,
                    // for StrideSim's playback (MOVE-01 W1).
                    // OPENMW_RAGDOLL_CLIP_DUMP=path (unset = off).
                    static const auto clipDumpPath_tuned = RagdollCore::tuned<std::string>([] {
                        const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CLIP_DUMP");
                        return text ? std::string(text) : std::string();
                    });
                    if (entry.getPtr() == MWMechanics::getPlayer() && !clipDumpPath_tuned.get().empty())
                    {
                        static std::ofstream clipOut(clipDumpPath_tuned.get());
                        clipOut << RagdollCore::clipTrackLine(
                                       std::hypot(entry.mRawTargetHorizontalVelocity.GetX(),
                                           entry.mRawTargetHorizontalVelocity.GetY()),
                                       animationTargetPose.mBodyTransforms)
                                << '\n';
                    }
                    // The player's body state every physics step, line for
                    // line with the clip dump, for StrideSim to start from
                    // (MOVE-01 W1, the replay bridge): the actor's origin and
                    // yaw and the body count, then per body its centre of
                    // mass, rotation (x y z w), linear and angular velocity,
                    // in body order. OPENMW_RAGDOLL_STATE_DUMP=path (unset = off).
                    static const auto stateDumpPath_tuned = RagdollCore::tuned<std::string>([] {
                        const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_STATE_DUMP");
                        return text ? std::string(text) : std::string();
                    });
                    if (entry.getPtr() == MWMechanics::getPlayer() && !stateDumpPath_tuned.get().empty())
                    {
                        static std::ofstream stateOut(stateDumpPath_tuned.get());
                            const auto& origin = entry.getPtr().getRefData().getPosition();
                            const JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
                            // Once: each body's mass and shape bounds (W1 parity).
                            static bool massesLogged = false;
                            if (!massesLogged)
                            {
                                massesLogged = true;
                                std::ostringstream masses;
                                masses << "RAGDOLL_BODY_MASSES";
                                const auto& mass = entry.mRagdoll->getBodyMasses();
                                for (std::size_t body = 0; body < entry.mRagdoll->getBodyCount(); ++body)
                                {
                                    const JPH::Vec3 size = bodies.GetShape(entry.mRagdoll->getBodyId(body))
                                                               ->GetLocalBounds()
                                                               .GetSize();
                                    masses << ' ' << body << ':' << (body < mass.size() ? mass[body] : -1.0f)
                                           << '/' << size.GetX() << 'x' << size.GetY() << 'x' << size.GetZ() << '/'
                                           << static_cast<int>(bodies.GetShape(entry.mRagdoll->getBodyId(body))->GetSubType());
                                }
                                Log(Debug::Info) << masses.str();
                            }
                            stateOut << std::setprecision(9) << origin.pos[0] << ' ' << origin.pos[1] << ' '
                                     << origin.pos[2] << ' ' << origin.rot[2] << ' '
                                     << entry.mRagdoll->getBodyCount();
                            for (std::size_t body = 0; body < entry.mRagdoll->getBodyCount(); ++body)
                            {
                                const JPH::BodyID id = entry.mRagdoll->getBodyId(body);
                                const JPH::RVec3 p = bodies.GetCenterOfMassPosition(id);
                                const JPH::Quat q = bodies.GetRotation(id);
                                const JPH::Vec3 v = bodies.GetLinearVelocity(id);
                                const JPH::Vec3 w = bodies.GetAngularVelocity(id);
                                stateOut << ' ' << p.GetX() << ' ' << p.GetY() << ' ' << p.GetZ() << ' '
                                         << q.GetX() << ' ' << q.GetY() << ' ' << q.GetZ() << ' ' << q.GetW()
                                         << ' ' << v.GetX() << ' ' << v.GetY() << ' ' << v.GetZ() << ' '
                                         << w.GetX() << ' ' << w.GetY() << ' ' << w.GetZ();
                            }
                            stateOut << '\n';
                        }
                    // Jump tuck, jump arms, and physical swim shaping in the locomotion branch.
                    entry.applyJumpTuck(drivePose, mPhysicsDt);
                    entry.applyAerialStrikeLegs(drivePose);
                    entry.applyJumpArms(drivePose);
                    entry.applySwimPose(drivePose, mPhysicsDt);
                    entry.applyLandingReach(drivePose);
                    entry.applyKickLeg(drivePose);
                });
                entry.mAdaptedMotorTargetPose = drivePose;
                entry.mAdaptedMotorTargetCaptured = true;
                std::vector<std::size_t> slackBodies;
                entry.gateBegin(drivePose);
                entry.applyReflexPoseV2(drivePose);
                entry.gateEnd(drivePose, RagdollCore::BodyOwner::Reaction);
                // Item 4: the stumble catch's pose, its own Balance layer
                // through its leases (faded in and out).
                entry.gateBegin(drivePose);
                entry.applyStumbleCatchPose(drivePose);
                entry.gateEnd(drivePose, RagdollCore::BodyOwner::Balance);
                entry.composeEnd(drivePose);
                entry.mJointMotorsApplied = entry.driveBalanceObservedPose(drivePose, "animation-drive", slackBodies);
                entry.mAnimationAssistedActuation = entry.mJointMotorsApplied;
                // Head stabilisation (user 10-07: "the enemies still wiggle
                // their heads ... too much, especially when running";
                // STEADY-02: head spin p90 5.5 rad/s running, 2.1 walking):
                // the head is driven to its pose's orientation in the world,
                // not relative to the bouncing chest (people hold the head
                // steady in space when running - the vestibulo-collic
                // reflex), as the feet are. The pose carries the reaction
                // reflex, so a blow still turns the head; snaps are added
                // as velocity on top. NPCs only. OPENMW_RAGDOLL_HEAD_STABILIZE=1.
                static const auto headStabilize_tuned = RagdollCore::tuned<bool>([] {
                    const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HEAD_STABILIZE");
                    return text && std::atoi(text) != 0;
                });
                static const auto& headStabilize = headStabilize_tuned.get();
                if (headStabilize && entry.mJointMotorsApplied && entry.mHeadBodyIndex
                    && entry.getPtr() != MWMechanics::getPlayer()
                    && std::find(slackBodies.begin(), slackBodies.end(), *entry.mHeadBodyIndex) == slackBodies.end())
                    if (const auto headTarget = entry.mRagdoll->getWorldBodyRotation(drivePose, *entry.mHeadBodyIndex))
                        entry.mRagdoll->driveMotorToWorldOrientation(*entry.mHeadBodyIndex, *headTarget, mPhysicsDt);
                // K2_HEAD_DAMP: the player's head, part held in the world.
                if (const float headDamp = k2HeadDamp();
                    entry.mJointMotorsApplied && entry.mHeadBodyIndex && entry.mTorsoBodyIndex
                    && entry.mCurrentPhysicsPoseCaptured && entry.getPtr() == MWMechanics::getPlayer()
                    && std::find(slackBodies.begin(), slackBodies.end(), *entry.mHeadBodyIndex) == slackBodies.end())
                {
                    const auto head = entry.mRagdoll->getWorldBodyRotation(drivePose, *entry.mHeadBodyIndex);
                    const auto torsoPose = entry.mRagdoll->getWorldBodyRotation(drivePose, *entry.mTorsoBodyIndex);
                    const auto torsoNow
                        = entry.mRagdoll->getWorldBodyRotation(entry.mCurrentPhysicsPose, *entry.mTorsoBodyIndex);
                    if (head && torsoPose && torsoNow)
                        entry.mRagdoll->driveMotorToWorldOrientation(*entry.mHeadBodyIndex,
                            RagdollCore::dampedHeadTarget(*head, *torsoPose, *torsoNow, headDamp), mPhysicsDt);
                }
                static const auto strikeJointFollow_tuned = RagdollCore::tuned<bool>(
                    [] { return RagdollCore::tuningText("OPENMW_RAGDOLL_STRIKE_JOINT_FOLLOW") != nullptr; });
                static const auto strikeNoFeedForward_tuned = RagdollCore::tuned<bool>(
                    [] { return RagdollCore::tuningText("OPENMW_RAGDOLL_STRIKE_NO_FEEDFORWARD") != nullptr; });
                const bool bareFistFeedForward
                    = entry.mJointMotorsApplied && entry.mHscActive && entry.hscStriker().mFist;
                if (bareFistFeedForward)
                    entry.applyFistArmFeedForward(mPhysicsDt, drivePose);
                else if (entry.mJointMotorsApplied && entry.mAiStrikeActive
                    && strikeJointFollow_tuned.get() && !strikeNoFeedForward_tuned.get())
                    entry.applyStrikeArmFeedForward(mPhysicsDt);
                else if (entry.mJointMotorsApplied && entry.mAnimationAttackMotors
                    && PassiveRagdollEntry::nativeAttackDrive().mFeedForward)
                    entry.applyStrikeArmFeedForward(mPhysicsDt, &drivePose);
                else if (!entry.mAiStrikeActive)
                    entry.mAnimationVelocity.clear();
                if (entry.mJointMotorsApplied && entry.mRagdoll->isRootKinematic())
                    entry.applyLegFeedForward(mPhysicsDt);
                else
                    entry.mLegAnimationVelocity.clear();
                if (!entry.mJointMotorsApplied)
                {
                    entry.failPoweredControl(__LINE__);
                    return;
                }
                entry.applyWeaponWeightCompensation(mPhysicsDt);
                entry.stepGuardStiffness(mPhysicsDt);
                entry.applyPlayerWeaponDrive(mPhysicsDt);
                // The architecture base declares the root external
                // while it is kinematic: the pose motors drive the
                // limbs and the actor owns the root transform. Pose
                // motors alone, however, lag a moving animation
                // badly enough that the torso pitches back tens of
                // degrees, so the upright controller's spine torque
                // stays applied with its reaction grounded in the
                // support feet. While the root is released (falling,
                // fallen, getting up, settling) the pelvis must be
                // driven again: every animation pose is relative to
                // it, so without pelvis drive the get-up clip
                // finishes while the body is still on the ground
                // and walking never resumes.
                entry.mUprightControlApplied = false;
                if (entry.mUprightControllerOutput && entry.mPelvisBodyIndex
                    && entry.mTorsoBodyIndex && entry.mLeftLeg && entry.mRightLeg)
                {
                    const auto reactions = RagdollCore::selectUprightReactionBodies(
                        entry.mUprightRequireInternalAngular,
                        entry.mSupportEstimate.value_or(RagdollCore::SupportEstimate{}),
                        { entry.mLeftLeg->mFoot, entry.mRightLeg->mFoot },
                        entry.mLeftLeg->mHip, entry.mRightLeg->mHip,
                        entry.mControllerOutput
                            && entry.mControllerOutput->mMode
                                == RagdollCore::ActiveControllerMode::BlendBack);
                    // The one rule (ragdollcore uprightholder): under
                    // the held root only the scaled spine torque.
                    // Balance V3 stage 3 (balancev3.inl balanceV3FallLimp):
                    // a decided fall not yet in a recovery gets none of
                    // the upright push either (it held knocked-down
                    // bodies standing; research recovery-q1).
                    const bool fallLimp = entry.balanceV3FallLimp();
                    const RagdollCore::UprightControllerOutput control
                        = RagdollCore::composeUprightControl(*entry.mUprightControllerOutput,
                            fallLimp || entry.mRagdoll->isRootKinematic(),
                            fallLimp ? 0.0f : PassiveRagdollEntry::k2HeldSpineUpright(),
                            !reactions.mHorizontal.empty(), !reactions.mVertical.empty());
                    entry.mUprightControlApplied = entry.mRagdoll->applyUprightControl(control,
                        *entry.mPelvisBodyIndex, *entry.mTorsoBodyIndex,
                        reactions.mVertical, reactions.mHorizontal, activeProfile,
                        reactions.mAngular,
                        entry.mUprightLocomoting,
                        reactions.mSecondaryAngular);
                    if (!entry.mUprightControlApplied)
                        entry.failPoweredControl(__LINE__);
                    else
                        entry.mAppliedUprightControllerOutput = control;
                }
                return;
            }
            const bool recoveringNow = entry.mControllerOutput
                && (entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp
                    || entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::BlendBack);
            const bool useJointSupport
                = drive && entry.mTargetHorizontalVelocity.IsNearZero() && !recoveringNow;
            entry.mUprightUseJointSupport = useJointSupport;
            entry.mUprightRequireInternalAngular = recoveringNow;
            entry.mUprightLocomoting = !recoveringNow && !entry.mTargetHorizontalVelocity.IsNearZero()
                && entry.mPelvisHeightOutput.mSettled;
            entry.mRagdoll->beginActuationStep(useJointSupport);
            if (drive && entry.mMotorTargetCaptured)
            {
                const RagdollCore::RagdollPose& basePose = entry.motorBasePose();
                RagdollCore::RagdollPose standingPose = basePose;
                if (entry.mStandingLegPose && entry.mPelvisBodyIndex && entry.mLeftLeg && entry.mRightLeg)
                {
                    const std::array<std::size_t, 6> legs{ entry.mLeftLeg->mHip, entry.mLeftLeg->mKnee,
                        entry.mLeftLeg->mFoot, entry.mRightLeg->mHip, entry.mRightLeg->mKnee,
                        entry.mRightLeg->mFoot };
                    if (!RagdollCore::applyMeasuredLegJointTargets(standingPose.mBodyTransforms,
                            entry.mStandingLegPose->mBodyTransforms, *entry.mPelvisBodyIndex, legs))
                    {
                        entry.failPoweredControl(__LINE__);
                        return;
                    }
                }
                RagdollCore::RagdollPose drivePose = standingPose;
                if (entry.mHandover.active()
                    && !entry.mHandover.blendPose(standingPose, entry.mSteeringProfile, drivePose))
                {
                    entry.failPoweredControl(__LINE__);
                    return;
                }
                if (mPassiveRagdollProfile && entry.mLeftLeg && entry.mRightLeg)
                {
                    const auto setLegTorqueScale = [&](const RagdollLegChain& leg, float scale) {
                        for (const std::size_t bodyIndex : { leg.mHip, leg.mKnee, leg.mFoot })
                        {
                            if (bodyIndex >= mPassiveRagdollProfile->mBodies.size()
                                || !mPassiveRagdollProfile->mBodies[bodyIndex].mConstraint
                                || !entry.mRagdoll->setMotorMaximumTorque(bodyIndex,
                                    mPassiveRagdollProfile->mBodies[bodyIndex]
                                            .mConstraint->mMotor.mMaximumTorque
                                        * scale))
                                return false;
                        }
                        return true;
                    };
                    const bool viaLeases = PassiveRagdollEntry::leaseCompliance();
                    std::array<float, 2> legScale{ entry.legWoundScale(true), entry.legWoundScale(false) };
                    const bool restored = setLegTorqueScale(*entry.mLeftLeg, viaLeases ? 1.0f : legScale[0])
                        && setLegTorqueScale(*entry.mRightLeg, viaLeases ? 1.0f : legScale[1]);
                    if (viaLeases && restored)
                        entry.setLocomotionLegScales(legScale[0], legScale[1]);
                    if (!restored)
                    {
                        entry.failPoweredControl(__LINE__);
                        return;
                    }
                }
                // The route a fallen or standing actor takes. Arms
                // are placed last so they win over the authored pose
                // without disturbing how it was assembled.
                using Owner = RagdollCore::BodyOwner;
                const auto gated = [&](std::optional<Owner> owner, auto&& write) {
                    entry.gateBegin(drivePose);
                    write();
                    entry.gateEnd(drivePose, owner);
                };
                entry.composeBegin(drivePose);
                gated(Owner::Protect, [&] {
                    entry.applyGetUpLunge(drivePose, mPhysicsDt);
                });
                gated(Owner::Locomotion, [&] {
                    entry.applyJumpTuck(drivePose, mPhysicsDt);
                    entry.applyAerialStrikeLegs(drivePose);
                    entry.applyLandingReach(drivePose);
                });
                gated(Owner::Reaction, [&] {
                    entry.applyImpactCounterbalance(drivePose);
                });
                // The chest's turn toward the weapon goes into the
                // spine targets before the arms are solved, so the arm
                // reaches from the turned shoulders (alpha 0.4 item 1).
                gated(std::nullopt, [&] { entry.applySwingBodyPose(drivePose); });
                gated(std::nullopt, [&] { entry.applyArmTargets(drivePose, entry.armSolveBase(basePose)); });
                gated(Owner::Locomotion, [&] { entry.applyJumpArms(drivePose); });
                gated(std::nullopt, [&] { entry.applyWeaponFixtureYaw(drivePose); });
                // Kinematic-root idle is intentionally owned by the
                // ordinary standing path rather than the animation-
                // assisted branch above. Apply the same Stage C leg
                // adapter after that path has composed its final pose,
                // using the authored target as the deviation baseline.
                const auto& balanceProfile = entry.mRuntimeProfile
                    ? entry.mRuntimeProfile->mActiveController
                    : mPassiveRagdollProfile->mActiveController;
                if (balanceProfile.mLocomotionRoute == RagdollCore::LocomotionRoute::KinematicRoot
                    && !entry.mJumpAirborne)
                    gated(Owner::Balance, [&] {
                        entry.applyBalanceLegCorrection(drivePose, entry.mMotorTargetPose, balanceProfile);
                    });
                std::vector<std::size_t> stunMaskedBodies;
                // Protective falling is an arm-only exception. The
                // controller output disables the ordinary pose drive;
                // do not re-enable the torso and legs merely because
                // a brace target exists. Mask every body except the
                // shoulder/elbow/hand chains that own a live brace.
                std::vector<std::size_t> protectiveMaskedBodies;
                if (protectiveArmDrive && entry.mRagdoll)
                {
                    std::array<bool, 3> leftArmBodies{ false, false, false };
                    std::array<bool, 3> rightArmBodies{ false, false, false };
                    if (entry.mLeftArmTarget && entry.mLeftArmTarget->mBrace && entry.mLeftArm)
                        leftArmBodies = { true, true, true };
                    if (entry.mRightArmTarget && entry.mRightArmTarget->mBrace && entry.mRightArm)
                        rightArmBodies = { true, true, true };
                    protectiveMaskedBodies.reserve(entry.mRagdoll->getBodyCount());
                    for (std::size_t body = 0; body < entry.mRagdoll->getBodyCount(); ++body)
                    {
                        // The pelvis root and released equipment have no
                        // joint motor; masking them rejects the whole drive.
                        if ((entry.mPelvisBodyIndex && body == *entry.mPelvisBodyIndex)
                            || entry.isDetachedWeaponBody(body))
                            continue;
                        const bool armBody = (entry.mLeftArm &&
                                (body == entry.mLeftArm->mShoulder || body == entry.mLeftArm->mElbow
                                    || body == entry.mLeftArm->mHand) && leftArmBodies[0])
                            || (entry.mRightArm &&
                                (body == entry.mRightArm->mShoulder || body == entry.mRightArm->mElbow
                                    || body == entry.mRightArm->mHand) && rightArmBodies[0]);
                        if (!armBody)
                            protectiveMaskedBodies.push_back(body);
                    }
                }
                const auto& motorMask = protectiveArmDrive ? protectiveMaskedBodies : stunMaskedBodies;
                entry.gateBegin(drivePose);
                entry.applyReflexPoseV2(drivePose);
                entry.gateEnd(drivePose, RagdollCore::BodyOwner::Reaction);
                // Item 4: the stumble catch's pose, its own Balance layer
                // through its leases (faded in and out).
                entry.gateBegin(drivePose);
                entry.applyStumbleCatchPose(drivePose);
                entry.gateEnd(drivePose, RagdollCore::BodyOwner::Balance);
                entry.composeEnd(drivePose);
                entry.mJointMotorsApplied = entry.driveBalanceObservedPose(drivePose, "standing-drive", motorMask);
                if (entry.mJointMotorsApplied && useJointSupport)
                {
                    bool applied = true;
                    for (std::size_t i = 1; i < entry.mRagdoll->getBodyCount(); ++i)
                    {
                        // Released equipment retains its physical body,
                        // but its disconnected joint is no longer a
                        // controlled actor motor.
                        if (entry.isDetachedWeaponBody(i))
                            continue;
                        // Stagger deliberately releases these joints.
                        // A load-drive request against their disabled
                        // motors fails and used to tear down the whole rig.
                        if (std::find(motorMask.begin(), motorMask.end(), i) != motorMask.end())
                            continue;
                        const auto torque = entry.mJointSupportControllerOutput
                            ? entry.mJointSupportControllerOutput->mJointTorques[i] : JPH::Vec3::sZero();
                        if (!entry.mRagdoll->driveMotorWithLoadTorque(i, torque, mPhysicsDt))
                        {
                            applied = false;
                            break;
                        }
                    }
                    entry.mJointSupportControlApplied = applied;
                    entry.mJointSupportContact = applied && entry.mJointSupportControllerOutput
                        && entry.mJointSupportControllerOutput->mSupported;
                    if (!applied)
                        entry.failPoweredControl(__LINE__);
                }
                if (entry.mJointMotorsApplied)
                {
                    if (entry.mHscActive && entry.hscStriker().mFist)
                        entry.applyFistArmFeedForward(mPhysicsDt, drivePose);
                    entry.applyWeaponWeightCompensation(mPhysicsDt);
                }
                entry.stepGuardStiffness(mPhysicsDt);
                entry.applyPlayerWeaponDrive(mPhysicsDt);
                if (!entry.mJointMotorsApplied)
                    entry.failPoweredControl(__LINE__);
            }
            else
                entry.mRagdoll->disableMotors();

            if (RagdollCore::tuningText("OPENMW_RAGDOLL_RECOVERY_TARGET_TRACE") && drive
                && entry.mControllerOutput && entry.mLeftLeg && entry.mRightLeg
                && (entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp
                    || entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::BlendBack)
                && mJoltStepSerial % 6 == 0)
            {
                static unsigned samples = 0;
                for (const auto& leg : { *entry.mLeftLeg, *entry.mRightLeg })
                    for (const auto body : { leg.mHip, leg.mKnee, leg.mFoot })
                    {
                        if (samples >= 900) break;
                        RagdollCore::MotorTargetTelemetry target;
                        if (!entry.mRagdoll->captureMotorTargetTelemetry(body, target)) continue;
                        float nativeClamp = -1;
                        if (!target.mWorldOrientation && target.mRequestedOrientation)
                            if (const auto geometry = entry.mRagdoll->getSwingTwistJointGeometry(body))
                            {
                                const auto requested = (geometry->mParentFrame * *target.mRequestedOrientation
                                    * geometry->mChildFrame.Conjugated()).Normalized();
                                if (const auto limited = RagdollCore::clampSwingTwistJointOrientation(
                                        *geometry, JPH::Quat::sIdentity(), requested))
                                {
                                    const auto delta = (requested * limited->Conjugated()).Normalized();
                                    nativeClamp = 2 * std::atan2(delta.GetXYZ().Length(), std::abs(delta.GetW()));
                                }
                            }
                        ++samples;
                        Log(Debug::Info) << "RAGDOLL_RECOVERY_TARGET step=" << mJoltStepSerial
                            << " body=" << body << " mode=" << controllerModeName(entry.mControllerOutput->mMode)
                            << " mode_time=" << entry.mControllerOutput->mTimeInMode
                            << " world=" << target.mWorldOrientation << " error=" << target.mAngularError
                            << " native_limit_clamp=" << nativeClamp
                            << " clamp=" << (target.mConstraintType == RagdollCore::ConstraintType::SwingTwist
                                ? target.mTargetClampDelta : -1.0f)
                            << " hinge_current=" << target.mCurrentHingeAngle.value_or(-99)
                            << " hinge_target=" << target.mTargetHingeAngle.value_or(-99)
                            << " frequency=" << target.mSpring.mFrequencyOrStiffness
                            << " pelvis_up=" << (entry.mControllerInput ? entry.mControllerInput->mPelvisUpDot : -2)
                            << " support_distance=" << (entry.mSupportEstimate ? entry.mSupportEstimate->mCenterOfMassDistance : -1);
                    }
            }

            // Joint support and external upright assistance are
            // mutually exclusive by contract; the live suite asserts
            // it ("joint support was combined with external upright
            // assistance"). A hip strategy therefore cannot be added
            // here - it has to become joint torque inside the support
            // solution. See the offline probe and its measurement in
            // docs/ragdoll/history/hip-strategy-2026-09-07.txt.
            // The kinematic-root route routes joint support nowhere
            // (its load blocks belong to other routes); while a
            // recovery has released the root, the upright controller
            // is the only pelvis drive the body gets, so it applies
            // even when the gait decision asks for joint support.
            const bool uprightAllowedByContract = !useJointSupport
                || (mPassiveRagdollProfile
                    && mPassiveRagdollProfile->mActiveController.mLocomotionRoute
                        == RagdollCore::LocomotionRoute::KinematicRoot
                    && entry.mRagdoll && !entry.mRagdoll->isRootKinematic());
            if (drive && entry.mUprightControllerOutput && entry.mPelvisBodyIndex && entry.mTorsoBodyIndex
                && mPassiveRagdollProfile && uprightAllowedByContract)
            {
                if (!entry.mLeftLeg || !entry.mRightLeg)
                {
                    entry.failPoweredControl(__LINE__);
                    return;
                }
                const auto reactions = RagdollCore::selectUprightReactionBodies(
                    entry.mUprightRequireInternalAngular,
                    entry.mSupportEstimate.value_or(RagdollCore::SupportEstimate{}),
                    { entry.mLeftLeg->mFoot, entry.mRightLeg->mFoot },
                    entry.mLeftLeg->mHip, entry.mRightLeg->mHip,
                    entry.mControllerOutput
                        && entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::BlendBack);
                const bool fallLimp = entry.balanceV3FallLimp();
                entry.mAppliedUprightControllerOutput
                    = RagdollCore::composeUprightControl(*entry.mUprightControllerOutput, fallLimp,
                        fallLimp ? 0.0f : 1.0f, !reactions.mHorizontal.empty(), !reactions.mVertical.empty());
                entry.mUprightControlApplied = entry.mRagdoll->applyUprightControl(
                    *entry.mAppliedUprightControllerOutput,
                    *entry.mPelvisBodyIndex, *entry.mTorsoBodyIndex,
                    reactions.mVertical, reactions.mHorizontal,
                    mPassiveRagdollProfile->mActiveController, reactions.mAngular,
                    entry.mUprightLocomoting, reactions.mSecondaryAngular);
                if (!entry.mUprightControlApplied)
                    entry.failPoweredControl(__LINE__);
#ifdef OPENMW_RAGDOLL_DEV_API
                if (RagdollCore::tuningText("OPENMW_RAGDOLL_RECOVERY_TRACE") && entry.mControllerOutput
                    && (entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp
                        || entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::BlendBack)
                    && mJoltStepSerial % 6 == 0)
                {
                    static unsigned applySamples = 0;
                    if (applySamples < 400)
                    {
                        ++applySamples;
                        Log(Debug::Info) << std::dec << std::setprecision(4)
                            << "RAGDOLL_RECOVERY_APPLY step=" << mJoltStepSerial
                            << " player=" << (entry.getPtr() == MWMechanics::getPlayer() ? 1 : 0)
                            << " mode=" << static_cast<int>(entry.mControllerOutput->mMode)
                            << " applied=" << entry.mUprightControlApplied
                            << " pforce=" << entry.mUprightControllerOutput->mPelvisForce.Length()
                            << " ptorque=" << entry.mUprightControllerOutput->mPelvisTorque.Length()
                            << " vertical_reactions=" << reactions.mVertical.size()
                            << " horizontal_reactions=" << reactions.mHorizontal.size();
                    }
                }
#endif
            }
        }
    }

    void PhysicsSystem::stepPrePhysicsPostApply()
    {
        for (auto& [_, entry] : mPassiveRagdolls)
        {
            // Balance V3 (OPENMW_RAGDOLL_BALANCE_V3): the shadow
            // controller's log and the deferred knockdown, after this
            // step's legs and stagger plan (balancev3.inl; stage 0: none).
            entry->stepBalanceV3(mPhysicsDt);
            // OPENMW_RAGDOLL_MOTION_RECORD: one CSV row per body per step (log-only).
            entry->recordMotion(mPhysicsDt);
            entry->prepareBalanceStep(mPhysicsSystem);
            entry->limitReactionMotors();
            entry->stepShockConvulsion(mPhysicsDt, mPhysicsSystem.GetBodyInterface());
            entry->commitLeaseComplianceV2();
            lockClavicles(*entry);
            probeShoulderStep(*entry, mPhysicsSystem, 2, mPhysicsDt);
            if (entry->mPowered && entry->mRagdoll && entry->mWeapon && entry->mWeapon->mAttached
                && entry->mWeapon->mHandBody < entry->mRagdoll->getBodyCount()
                && !entry->mContactWeaponSheathed.load(std::memory_order_relaxed))
            {
                JPH::BodyInterface& sweepBodies = mPhysicsSystem.GetBodyInterface();
                const JPH::BodyID handId = entry->mRagdoll->getBodyId(entry->mWeapon->mHandBody);
                const JPH::RVec3 handPos = sweepBodies.GetCenterOfMassPosition(handId);
                const JPH::Quat handTurn = sweepBodies.GetRotation(handId);
                const float reach = std::max(10.0f, entry->mWeapon->tipDistanceFromHand());
                const bool bulkySweep = entry->mWeapon->mWoundProfile.mClass == RagdollCore::WoundClass::Blunt
                    || entry->mWeapon->mWoundProfile.mClass == RagdollCore::WoundClass::Axe;
                const float sweepReach = bulkySweep ? (reach + 5.5f) : reach;
                const JPH::Vec3 blade
                    = (handTurn * entry->mWeapon->mBladeAxis).NormalizedOr(JPH::Vec3::sAxisY());
                entry->mSweepPrevHand = handPos;
                entry->mSweepPrevTip = handPos + JPH::RVec3(blade * sweepReach);
                entry->mSweepPrevValid = true;
            }
            else
                entry->mSweepPrevValid = false;
            if (entry->mPowered && entry->mRagdoll && (!entry->mWeapon || !entry->mWeapon->mAttached)
                && entry->isHandToHandDrawn())
            {
                JPH::BodyInterface& sweepBodies = mPhysicsSystem.GetBodyInterface();
                for (std::size_t side = 0; side < 2; ++side)
                {
                    const auto& arm = side == 0 ? entry->mLeftArm : entry->mRightArm;
                    if (arm && arm->mHand < entry->mRagdoll->getBodyCount())
                    {
                        entry->mSweepPrevFistPos[side]
                            = sweepBodies.GetCenterOfMassPosition(entry->mRagdoll->getBodyId(arm->mHand));
                        entry->mSweepPrevFistValid[side] = true;
                    }
                    else
                        entry->mSweepPrevFistValid[side] = false;
                }
            }
            else
                entry->mSweepPrevFistValid = { false, false };
        }
    }

    void PhysicsSystem::stepPostPhysicsWorldImpacts(PassiveRagdollEntry& entry)
    {
        if (const auto worldHit = entry.consumeWorldImpact();
            worldHit && worldHit->mStep >= entry.mLastWorldImpactStep + 10)
        {
            entry.mLastWorldImpactStep = worldHit->mStep;
            const MWWorld::Ptr actorPtr = entry.getPtr();
            if (!actorPtr.isEmpty())
            {
                using Mat = PassiveRagdollEntry::WorldImpactMaterial;
                static const ESM::RefId metalClang = ESM::RefId::stringRefId("Heavy Armor Hit");
                static const ESM::RefId stoneScrape = ESM::RefId::stringRefId("Medium Armor Hit");
                static const ESM::RefId woodThunk = ESM::RefId::stringRefId("Light Armor Hit");
                static const ESM::RefId clutterHit = ESM::RefId::stringRefId("Item Misc Down");
                const float vol = std::clamp(worldHit->mApproach / 450.0f, 0.30f, 0.92f);
                auto soundMgr = MWBase::Environment::get().getSoundManager();
                float recoilHardness = 0.60f;
                switch (worldHit->mMaterial)
                {
                    case Mat::Metal:
                        soundMgr->playSound3D(actorPtr, metalClang, vol, 1.30f);
                        spawnSparks(worldHit->mPoint, -worldHit->mNormal, worldHit->mApproach);
                        recoilHardness = 0.80f;
                        break;
                    case Mat::Wood:
                        soundMgr->playSound3D(actorPtr, woodThunk, vol, 0.72f);
                        recoilHardness = 0.35f;
                        break;
                    case Mat::Clutter:
                        soundMgr->playSound3D(actorPtr, clutterHit, std::min(1.0f, vol + 0.15f), 1.05f);
                        recoilHardness = 0.12f;
                        if (worldHit->mHitRef)
                        {
                            if (const auto objIt = mObjects.find(worldHit->mHitRef); objIt != mObjects.end())
                            {
                                const MWWorld::Ptr objPtr = objIt->second->getPtr();
                                if (!objPtr.isEmpty())
                                {
                                    const osg::Vec3f curPos = objPtr.getRefData().getPosition().asVec3();
                                    osg::Vec3f pushDir(-worldHit->mNormal.GetX(), -worldHit->mNormal.GetY(), 0.0f);
                                    if (pushDir.length2() < 1e-4f)
                                    {
                                        const osg::Vec3f aPos = actorPtr.getRefData().getPosition().asVec3();
                                        pushDir = osg::Vec3f(curPos.x() - aPos.x(), curPos.y() - aPos.y(), 0.0f);
                                    }
                                    if (pushDir.length2() > 1e-4f)
                                    {
                                        pushDir.normalize();
                                        const float knockDist
                                            = std::clamp(worldHit->mApproach * 0.09f, 16.0f, 44.0f);
                                        const osg::Vec3f liftStart = curPos + osg::Vec3f(0.0f, 0.0f, 6.0f);
                                        const osg::Vec3f wantEnd = liftStart + pushDir * knockDist;
                                        const int solidMask = MWPhysics::Layers::WORLD
                                            | MWPhysics::Layers::DOOR | MWPhysics::Layers::HEIGHTMAP;
                                        const auto origFloor = castRay(liftStart,
                                            curPos - osg::Vec3f(0.0f, 0.0f, 36.0f), { objPtr }, {},
                                            solidMask);
                                        const float baseOffset = origFloor.mHit
                                            ? std::clamp(curPos.z() - origFloor.mHitPos.z(), 0.0f, 16.0f)
                                            : 0.0f;
                                        osg::Vec3f dest = curPos + pushDir * knockDist;
                                        const auto wallHit = castRay(liftStart, wantEnd, { objPtr }, {},
                                            solidMask);
                                        if (wallHit.mHit)
                                            dest = curPos
                                                + pushDir * std::max(0.0f,
                                                    (wallHit.mHitPos - liftStart).length() - 6.0f);
                                        const auto floorHit = castRay(dest + osg::Vec3f(0.0f, 0.0f, 12.0f),
                                            dest - osg::Vec3f(0.0f, 0.0f, 180.0f), { objPtr }, {},
                                            solidMask);
                                        if (floorHit.mHit)
                                            dest.z() = floorHit.mHitPos.z() + baseOffset;
                                        MWBase::Environment::get().getWorld()->moveObject(
                                            objPtr, dest, false, false);
                                    }
                                }
                            }
                        }
                        break;
                    case Mat::Stone:
                    default:
                        soundMgr->playSound3D(actorPtr, stoneScrape, vol, 1.18f);
                        spawnSparks(worldHit->mPoint, -worldHit->mNormal, worldHit->mApproach * 0.55f);
                        recoilHardness = 0.65f;
                        break;
                }
                if (entry.mWeapon && entry.mWeapon->mAttached && worldHit->mMaterial != Mat::Clutter)
                {
                    const float recoil = std::clamp(worldHit->mApproach * 0.42f, 35.0f, 240.0f);
                    entry.beginWeaponImpact(0.022f, -worldHit->mNormal * recoil, recoilHardness,
                        worldHit->mPoint);
                }
            }
        }
        // Head-bonk damage: sailing head-first into a stone archway, ceiling,
        // or rock deals a light physical bonk + thud sound + hit flash.
        if (const auto headBonk = entry.consumeHeadBonk();
            headBonk && headBonk->mStep >= entry.mLastHeadBonkStep + 60)
        {
            entry.mLastHeadBonkStep = headBonk->mStep;
            const MWWorld::Ptr actorPtr = entry.getPtr();
            MWBase::World* world = MWBase::Environment::get().getWorld();
            if (!actorPtr.isEmpty() && actorPtr.getClass().isActor() && !world->isSwimming(actorPtr))
            {
                auto& actorStats = actorPtr.getClass().getCreatureStats(actorPtr);
                const bool isPlayer = actorPtr == MWMechanics::getPlayer();
                if (!actorStats.isDead() && (!isPlayer || !world->getGodModeState()))
                {
                    const float dmg = std::clamp((headBonk->mApproach - 240.0f) * 0.03f, 2.0f, 18.0f);
                    auto health = actorStats.getHealth();
                    health.setCurrent(health.getCurrent() - dmg);
                    actorStats.setHealth(health);
                    auto soundMgr = MWBase::Environment::get().getSoundManager();
                    static const ESM::RefId bonkThud = ESM::RefId::stringRefId("Light Armor Hit");
                    static const ESM::RefId healthDmg = ESM::RefId::stringRefId("Health Damage");
                    const float vol = std::clamp(headBonk->mApproach / 500.0f, 0.35f, 0.90f);
                    soundMgr->playSound3D(actorPtr, bonkThud, vol, 0.62f);
                    soundMgr->playSound3D(actorPtr, healthDmg, vol * 0.65f, 0.92f);
                    if (isPlayer)
                        MWBase::Environment::get().getWindowManager()->activateHitOverlay();
                    Log(Debug::Info) << "RAGDOLL_HEAD_BONK actor=" << actorPtr.getCellRef().getRefId()
                                     << " approach=" << headBonk->mApproach << " damage=" << dmg;
                }
            }
        }
        // High-speed ragdoll landing impact backup: when vanilla mFallHeight
        // misses a diagonal hillside slam or instant re-jump (e.g. 1584 u/s),
        // apply the missing impact damage (mitigated by Acrobatics & stand rolls).
        if (entry.mPendingFallImpact && entry.mFixedSteps >= entry.mPendingFallImpact->mStep + 2)
        {
            const auto fall = *entry.mPendingFallImpact;
            entry.mPendingFallImpact.reset();
            if (fall.mStep >= entry.mLastFallImpactStep + 45)
            {
                entry.mLastFallImpactStep = fall.mStep;
                const MWWorld::Ptr actorPtr = entry.getPtr();
                MWBase::World* world = MWBase::Environment::get().getWorld();
                if (!actorPtr.isEmpty() && actorPtr.getClass().isActor() && !world->isSwimming(actorPtr))
                {
                    auto& actorStats = actorPtr.getClass().getCreatureStats(actorPtr);
                    const bool isPlayer = actorPtr == MWMechanics::getPlayer();
                    if (!actorStats.isDead() && (!isPlayer || !world->getGodModeState()))
                    {
                        const bool hasSlowFallEffect
                            = actorStats.getMagicEffects()
                                  .getOrDefault(ESM::MagicEffect::SlowFall)
                                  .getMagnitude()
                            > 0.0f;
                        const bool standRolled = fall.mStandRoll && !(entry.mRollToBack);
                        const float effective = hasSlowFallEffect
                            ? 0.0f
                            : (standRolled ? fall.mImpactSpeed * 0.45f : fall.mImpactSpeed);
                        const float vanillaDmg = entry.vanillaFallDamageAtSpeed(effective);
                        if (vanillaDmg > 0.0f)
                        {
                            const float fatigueTerm = actorStats.getFatigueTerm();
                            const float wantDmg = vanillaDmg * (1.0f - 0.25f * fatigueTerm);
                            auto health = actorStats.getHealth();
                            const float alreadyLost = fall.mPreLandHealth > 0.0f
                                ? std::max(0.0f, fall.mPreLandHealth - health.getCurrent())
                                : 0.0f;
                            const float extraDmg = std::max(0.0f, wantDmg - alreadyLost);
                            if (extraDmg >= 1.0f)
                            {
                                health.setCurrent(health.getCurrent() - extraDmg);
                                actorStats.setHealth(health);
                                static const ESM::RefId healthDmg = ESM::RefId::stringRefId("Health Damage");
                                MWBase::Environment::get().getSoundManager()->playSound3D(
                                    actorPtr, healthDmg, 0.9f, 1.0f);
                                if (isPlayer)
                                    MWBase::Environment::get().getWindowManager()->activateHitOverlay();
                                Log(Debug::Info)
                                    << "RAGDOLL_FALL_IMPACT_DAMAGE actor=" << actorPtr.getCellRef().getRefId()
                                    << " speed=" << fall.mImpactSpeed << " effective=" << effective
                                    << " rolled=" << standRolled << " extra=" << extraDmg;
                            }
                        }
                    }
                }
            }
        }
    }

    void PhysicsSystem::stepPostPhysicsContactSeparation(PassiveRagdollEntry& entry)
    {
        for (const auto& pair : entry.mContactDamage.activePairs())
        {
            const auto target = std::find_if(mPassiveRagdolls.begin(), mPassiveRagdolls.end(),
                [&](const auto& candidate) { return candidate.second->mSerial == std::get<2>(pair); });
            bool near = false;
            if (target != mPassiveRagdolls.end() && target->second->mSerial == std::get<3>(pair))
            {
                JPH::TransformedShape weaponShape;
                {
                    JPH::BodyLockRead lock(mPhysicsSystem.GetBodyLockInterface(), JPH::BodyID(std::get<1>(pair)));
                    if (lock.Succeeded()) weaponShape = lock.GetBody().GetTransformedShape();
                }
                for (std::size_t body = 0; weaponShape.mShape && body < target->second->mRagdoll->getBodyCount(); ++body)
                {
                    JPH::TransformedShape targetShape;
                    {
                        JPH::BodyLockRead lock(mPhysicsSystem.GetBodyLockInterface(), target->second->mRagdoll->getBodyId(body));
                        if (lock.Succeeded()) targetShape = lock.GetBody().GetTransformedShape();
                    }
                    if (RagdollCore::contactShapesWithinDistance(weaponShape, targetShape,
                            entry.mContactDamage.profile().mSeparationDistance))
                    {
                        near = true;
                        break;
                    }
                }
            }
            if (!near) entry.mContactDamage.confirmSeparation(pair);
        }
    }

    void PhysicsSystem::stepPostPhysicsCorpseStrike(PassiveRagdollEntry& entry, PassiveRagdollEntry& corpse,
        const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim,
        const RagdollCore::WeaponContactEvent& strike, bool unarmedStrike)
    {
        if (!entry.mStrikeCooldown.allows(*strike.targetActorIdentity(), strike.physicsStep()))
            return;
        const float approach = std::max(0.0f, strike.relativeNormalSpeed());
        if (approach < 35.0f)
            return;
        entry.mStrikeCooldown.commit(*strike.targetActorIdentity(), strike.physicsStep());
        if (unarmedStrike)
        {
            const bool leftFist = entry.mLeftArm && entry.mRagdoll
                && entry.mRagdoll->getBodyId(entry.mLeftArm->mHand).GetIndexAndSequenceNumber()
                    == strike.weaponBodyIdentity();
            const std::size_t side = leftFist ? 0u : 1u;
            entry.logFistMet(side, entry.mFistSwingSerial[side], RagdollCore::FistMetKind::Body, victim);
        }
        const std::uint32_t struck = strike.targetBodyIndex();
        if (corpse.mRagdoll && struck < corpse.mRagdoll->getBodyCount())
        {
            JPH::Vec3 dir = strike.normal();
            if (dir.LengthSq() > 1e-6f)
                dir /= dir.Length();
            else
                dir = JPH::Vec3::sAxisY();
            const float mass = unarmedStrike ? 1.8f : (entry.mWeapon ? entry.mWeapon->mPhysicalMass : 1.5f);
            // Keep corpse hits weighty and grounded instead of launching
            // limp limbs across the street (was clamp 120..1400).
            const float impulseMag = std::clamp(mass * approach * 0.32f, 22.0f, 340.0f);
            const JPH::BodyID bodyId = corpse.mRagdoll->getBodyId(struck);
            auto& bi = mPhysicsSystem.GetBodyInterface();
            bi.ActivateBody(bodyId);
            bi.AddImpulse(bodyId, dir * impulseMag, strike.point());
            if (corpse.isDeathSinking() && impulseMag >= 140.0f)
                corpse.enterDeathTopple("blow");
            static const ESM::RefId fleshHit = ESM::RefId::stringRefId("Health Damage");
            static const ESM::RefId fistHit = ESM::RefId::stringRefId("Hand To Hand Hit");
            static const ESM::RefId heavyHit = ESM::RefId::stringRefId("Heavy Armor Hit");
            static const ESM::RefId medHit = ESM::RefId::stringRefId("Medium Armor Hit");
            static const ESM::RefId lightHit = ESM::RefId::stringRefId("Light Armor Hit");
            auto snd = MWBase::Environment::get().getSoundManager();
            snd->playSound3D(victim, unarmedStrike ? fistHit : fleshHit, 0.85f, 0.95f);
            if (!unarmedStrike && victim.getClass().hasInventoryStore(victim))
            {
                const auto& inv = victim.getClass().getInventoryStore(victim);
                const auto cuirass = inv.getSlot(MWWorld::InventoryStore::Slot_Cuirass);
                if (cuirass != inv.end() && cuirass->getType() == ESM::Armor::sRecordId)
                {
                    const auto armorSkill = cuirass->getClass().getEquipmentSkill(*cuirass);
                    const ESM::RefId& matSfx = armorSkill == ESM::Skill::HeavyArmor ? heavyHit
                        : armorSkill == ESM::Skill::MediumArmor ? medHit : lightHit;
                    snd->playSound3D(victim, matSfx, 0.75f, 1.0f);
                }
            }

            // Apply localized wounds, blood bursts, and blade blood on
            // corpse strikes (matching living hits, without combat stun/damage).
            const auto& woundSnap = strike.wound();
            const RagdollCore::WoundKind corpseKind = unarmedStrike
                ? RagdollCore::WoundKind::Bruise
                : (woundSnap.mKind != RagdollCore::WoundKind::None
                        ? woundSnap.mKind
                        : RagdollCore::WoundKind::Slash);
            const float severity = std::clamp(approach / 550.0f, 0.25f, 1.0f);
            const JPH::Quat bodyRot = bi.GetRotation(bodyId);
            const JPH::RVec3 hitPt = strike.point();
            const JPH::Vec3 hitNormal = -dir;
            JPH::Vec3 hitTangent = (woundSnap.mKind != RagdollCore::WoundKind::None)
                ? JPH::Vec3(bodyRot * woundSnap.mTargetLocalTangent)
                : hitNormal.Cross(JPH::Vec3::sAxisZ());
            if (hitTangent.LengthSq() < 1e-4f)
                hitTangent = hitNormal.Cross(JPH::Vec3::sAxisX());
            if (hitTangent.LengthSq() < 1e-4f)
                hitTangent = JPH::Vec3::sAxisZ();
            hitTangent = hitTangent.Normalized();
            if (goreSettings()[0] > 0.0f && corpseKind != RagdollCore::WoundKind::Bruise)
            {
                const int bursts = 1 + std::min(2, static_cast<int>(severity * 2.0f));
                for (int k = 0; k < bursts; ++k)
                    corpse.mPendingBlood.push_back({ hitPt + JPH::RVec3(hitNormal * (2.0f * k)),
                        goreSettings()[0] * (0.8f + 0.4f * severity) });
            }
            static const auto corpseWoundMarks_tuned = RagdollCore::tuned<bool>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_WOUND_MARKS");
                return !(text && std::atoi(text) == 0);
            });
            if (corpseWoundMarks_tuned.get())
            {
                if (auto* anim = MWBase::Environment::get().getWorld()->getAnimation(victim))
                {
                    if (anim->addLocalizedWound(RagdollCore::regionName(strike.region()),
                            static_cast<int>(corpseKind), Misc::Convert::toOsg(hitPt),
                            Misc::Convert::toOsg(hitNormal), Misc::Convert::toOsg(hitTangent),
                            severity))
                    {
                        ++corpse.mWoundMarkCount;
                        const int surface = anim->getLastWoundSurface();
                        if (!unarmedStrike && (surface == 0 || surface == 1)
                            && corpseKind != RagdollCore::WoundKind::Bruise
                            && entry.mWeapon && entry.mWeapon->mAttached
                            && entry.mWeapon->tipDistanceFromHand() > 1.0f)
                        {
                            if (auto* blade = MWBase::Environment::get().getWorld()->getAnimation(attacker))
                            {
                                const auto& weapon = *entry.mWeapon;
                                const JPH::BodyID wid = entry.mRagdoll->getBodyId(weapon.mWeaponBody);
                                const float originToTip = weapon.tipDistanceFromHand() - weapon.mGripShift;
                                const float along = ((bi.GetRotation(wid).Conjugated()
                                                             * JPH::Vec3(hitPt - bi.GetCenterOfMassPosition(wid))
                                                         + weapon.mCenterFromHand)
                                                            .Dot(weapon.mBladeAxis)
                                                        - weapon.mGripShift)
                                    / std::max(originToTip, 1.0f);
                                const float spread = 0.06f + 0.1f * severity;
                                const int bloodType = victim.getType() == ESM::REC_NPC_
                                    ? victim.get<ESM::NPC>()->mBase->mBloodType
                                    : victim.getType() == ESM::REC_CREA
                                        ? victim.get<ESM::Creature>()->mBase->mBloodType
                                        : 0;
                                if (std::isfinite(along) && originToTip > 1.0f)
                                    blade->addWeaponBlood(along - spread, along + spread,
                                        severity * (surface == 1 ? 0.5f : 1.0f), bloodType,
                                        weapon.mTipInMount);
                            }
                        }
                    }
                }
            }
        }
    }

    bool PhysicsSystem::resolveWeaponOrShieldClash(PassiveRagdollEntry& entry, PassiveRagdollEntry& defender,
        const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim,
        const RagdollCore::WeaponContactEvent& strike, bool unarmedStrike)
    {
        const std::uint32_t struck = strike.targetBodyIndex();
        const bool bladeOnBlade = !unarmedStrike && defender.weaponActive()
            && struck == defender.mWeapon->mWeaponBody;
        bool onShield = !bladeOnBlade && !unarmedStrike && defender.shieldActive()
            && struck == defender.mShield->mShieldBody;
        if (!onShield && !bladeOnBlade && !unarmedStrike && defender.mLeftArm
            && (struck == defender.mLeftArm->mHand || struck == defender.mLeftArm->mElbow)
            && victim.getClass().isActor()
            && victim.getClass().getCreatureStats(victim).getDrawState()
                == MWMechanics::DrawState::Weapon
            && victim.getClass().hasInventoryStore(victim))
        {
            MWWorld::InventoryStore& defenderInventory = victim.getClass().getInventoryStore(victim);
            const auto left = defenderInventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            onShield = left != defenderInventory.end() && left->getType() == ESM::Armor::sRecordId;
        }
        static const auto parryBounce_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            // 1.3, 3000 since 2026-09-30 (user: "the parries should make
            // the weapons bounce much more"); was 0.9, 1400.
            std::array<float, 2> value{ 1.3f, 3000.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_PARRY_BOUNCE"))
                std::sscanf(text, "%f,%f", &value[0], &value[1]);
            return value;
        });
        static const auto& parryBounce = parryBounce_tuned.get();
        if ((bladeOnBlade || onShield) && parryBounce[0] > 0.0f)
        {
            // Allies/co-combatants crowding the same target must
            // not clash-bounce, chip-damage, or stagger each other.
            if (MWMechanics::isFriendlyPhysicalContact(attacker, victim))
                return true;
            // CLASH-V2 (user 10-09: "it is very hard to hit when the
            // weapons clash, making fights too long"; chosen: "the
            // stronger blade decides, a clash makes an opening"):
            // a clash used to arm the attacker's BLOW cooldown on the
            // defender, so a cut that broke the guard, slid off it or
            // pushed through could not wound for 0.35 s - after a
            // won clash the next hit came a median 4.6 s later (play
            // 10-09). Clashes now have their own gate.
            // OPENMW_RAGDOLL_CLASH_V2=1 (0 = before).
            auto& clashGate = clashV2Enabled() ? entry.mClashCooldown : entry.mStrikeCooldown;
            if (!clashGate.allows(*strike.targetActorIdentity(), strike.physicsStep()))
                return true;
            clashGate.commit(*strike.targetActorIdentity(), strike.physicsStep());
            JPH::Vec3 normal = strike.normal();
            if (normal.LengthSq() > 1e-6f)
                normal /= normal.Length();
            const float approach = std::max(0.0f, strike.relativeNormalSpeed());
            const float weaponMass = entry.mWeapon ? entry.mWeapon->mPhysicalMass : 1.0f;
            const float impulse = std::clamp(weaponMass * approach * parryBounce[0], 0.0f, parryBounce[1]);
            const float freeze = approach >= hitStopSetting()[1] ? hitStopSetting()[0] : 0.0f;
            // Parry roles (alpha 0.4 item 5, user 2026-09-30: "the
            // slower weapon at the contact is the parry and bounces
            // little, the attacker's more; holding block shrinks it
            // further"). Each blade's speed at the contact point
            // decides: the faster is the attack (bounced at the
            // restitution), the slower the parry (bounced at
            // `parry` of it, x `block` while its owner guards). One
            // clash is also reported by both bodies in the same
            // step: it is handled once. Before, the reporting body
            // always took 0.9 and the other 0.8 - twice when both
            // reported. OPENMW_RAGDOLL_PARRY_ROLES="parry,block"
            // (0 = the old split).
            static const auto roles_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
                std::array<float, 2> value{ 0.3f, 0.5f };
                if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_PARRY_ROLES"))
                    std::sscanf(text, "%f,%f", &value[0], &value[1]);
                return value;
            });
            static const auto& roles = roles_tuned.get();
            JPH::BodyInterface& parryBodies = mPhysicsSystem.GetBodyInterface();
            const auto pointSpeed = [&](PassiveRagdollEntry& side) {
                if (!side.mWeapon || !side.mWeapon->mAttached)
                    return 0.0f;
                return parryBodies.GetPointVelocity(
                    side.mRagdoll->getBodyId(side.mWeapon->mWeaponBody), strike.point()).Length();
            };
            const float mySpeed = pointSpeed(entry);
            const float theirSpeed = bladeOnBlade ? pointSpeed(defender) : 0.0f;
            // CLASH-SLIDE: no guard held on either side - the
            // blades slide off each other with a small nudge
            // (PassiveRagdollEntry::clashSlideSettings).
            const auto& slide = PassiveRagdollEntry::clashSlideSettings();
            if (bladeOnBlade && slide.mOn && !entry.mGuardActive && !defender.mGuardActive)
            {
                if (defender.mLastParryStep == strike.physicsStep()
                    && defender.mLastParryWith == entry.mSerial)
                    return true; // the other side already handled this contact
                entry.mLastParryStep = strike.physicsStep();
                entry.mLastParryWith = defender.mSerial;
                const float theirMass = defender.mWeapon ? defender.mWeapon->mPhysicalMass : 1.0f;
                const bool committedVsPassive = approach >= 320.0f
                    && ((mySpeed >= 340.0f && mySpeed > 1.8f * std::max(theirSpeed, 1.0f))
                        || (theirSpeed >= 340.0f && theirSpeed > 1.8f * std::max(mySpeed, 1.0f)));
                const float nudgeScale = committedVsPassive ? 2.15f : 1.0f;
                const float nudge = std::clamp(
                    std::max(weaponMass, theirMass) * approach * slide.mDeflect * nudgeScale, 0.0f,
                    slide.mCap * nudgeScale);
                if (nudge > 0.0f)
                {
                    if (entry.mWeapon && entry.mWeapon->mAttached)
                        parryBodies.AddImpulse(entry.mRagdoll->getBodyId(entry.mWeapon->mWeaponBody),
                            -normal * nudge, strike.point());
                    if (defender.mWeapon && defender.mWeapon->mAttached)
                        parryBodies.AddImpulse(
                            defender.mRagdoll->getBodyId(defender.mWeapon->mWeaponBody),
                            normal * nudge, strike.point());
                }
                spawnSparks(strike.point(), strike.normal(), approach * (committedVsPassive ? 0.68f : 0.3f));
                static const ESM::RefId scrape = ESM::RefId::stringRefId("Heavy Armor Hit");
                {
                    MWBase::SoundManager* sm = MWBase::Environment::get().getSoundManager();
                    if (MWBase::Sound* s = sm->playSound3D(
                            victim, scrape, committedVsPassive ? 0.72f : 0.42f, committedVsPassive ? 1.06f : 1.16f))
                        sm->setSoundLowpass(s, 1.0f, 0.88f);
                }
                ++entry.mClashSlideCount;
                ++defender.mClashSlideCount;
                Log(Debug::Info) << "RAGDOLL_CLASH_SLIDE reporter=" << attacker.getCellRef().getRefId()
                                 << " other=" << victim.getCellRef().getRefId()
                                 << " approach=" << approach << " speed=" << mySpeed
                                 << " other_speed=" << theirSpeed << " nudge=" << nudge;
                {
                    static constexpr std::array<float, 2> clashOpen{ 16.0f, 0.32f };
                    const bool struckIsDefender = mySpeed >= theirSpeed;
                    PassiveRagdollEntry& struckEntry = struckIsDefender ? defender : entry;
                    PassiveRagdollEntry& strikerSide = struckIsDefender ? entry : defender;
                    JPH::Vec3 away = struckIsDefender ? normal : -normal;
                    away.SetZ(0.0f);
                    const JPH::Vec3 throwTo
                        = (away.NormalizedOr(JPH::Vec3::sZero()) + JPH::Vec3(0.0f, 0.0f, 1.0f))
                              .NormalizedOr(JPH::Vec3::sAxisZ())
                        * clashOpen[0];
                    struckEntry.mWheel.beginKnock(
                        throwTo, true, false, struckEntry.mSwingStats.mControl * struckEntry.armStrength());
                    struckEntry.mWheel.openGuard(clashOpen[1] * k2LockoutShare());
                    struckEntry.mParryRecoilTrackTimer = std::max(struckEntry.mParryRecoilTrackTimer, 0.38f);
                    // Bounce the attacker's weapon back tangibly and jar the passive
                    // weapon's holder for low shock damage when smashing an un-braced blade.
                    if (committedVsPassive)
                    {
                        const JPH::Vec3 bounceBack
                            = (-away.NormalizedOr(JPH::Vec3::sZero()) + JPH::Vec3(0.0f, 0.0f, 0.55f))
                                  .NormalizedOr(JPH::Vec3::sAxisZ())
                            * 7.5f;
                        strikerSide.mWheel.beginKnock(bounceBack, false, false,
                            strikerSide.mSwingStats.mControl * strikerSide.armStrength());
                        strikerSide.mParryRecoilTrackTimer = std::max(strikerSide.mParryRecoilTrackTimer, 0.34f);
                        if (strikerSide.getPtr() == MWMechanics::getPlayer())
                            strikerSide.mCameraKick = std::max(strikerSide.mCameraKick, 0.22f);
                        const MWWorld::Ptr struckPtr = struckEntry.getPtr();
                        if (!struckPtr.isEmpty() && struckPtr.getClass().isActor())
                        {
                            auto& sStats = struckPtr.getClass().getCreatureStats(struckPtr);
                            if (!sStats.isDead())
                            {
                                const float hitterMass = strikerSide.mWeapon ? strikerSide.mWeapon->mPhysicalMass : 1.0f;
                                const float chipHp = std::clamp(hitterMass * approach * 0.0048f, 1.5f, 6.5f);
                                auto hpDyn = sStats.getHealth();
                                if (hpDyn.getCurrent() > 1.5f)
                                {
                                    hpDyn.setCurrent(std::max(1.0f, hpDyn.getCurrent() - chipHp));
                                    sStats.setHealth(hpDyn);
                                }
                                auto ftDyn = sStats.getFatigue();
                                ftDyn.setCurrent(std::max(0.0f, ftDyn.getCurrent() - chipHp * 1.6f));
                                sStats.setFatigue(ftDyn);
                                if (struckEntry.mRightArm && struckEntry.mRagdoll
                                    && struckEntry.mRightArm->mElbow < struckEntry.mRagdoll->getBodyCount())
                                {
                                    RagdollCore::Blow jarBlow;
                                    jarBlow.mId = RagdollCore::nextBlowId();
                                    jarBlow.mPhysicsStep = strike.physicsStep();
                                    jarBlow.mVictim = struckEntry.mSerial;
                                    jarBlow.mKind = RagdollCore::BlowKind::Blunt;
                                    jarBlow.mRegion = RagdollCore::AnatomicalRegion::RightForearm;
                                    jarBlow.mBodyIndex = static_cast<std::uint32_t>(struckEntry.mRightArm->mElbow);
                                    jarBlow.mDirection = (struckIsDefender ? normal : -normal);
                                    jarBlow.mPoint = strike.point();
                                    jarBlow.mAttackerToVictim = away.NormalizedOr(JPH::Vec3::sAxisY());
                                    jarBlow.mApproachSpeed = approach * 0.48f;
                                    jarBlow.mCarriedMass = hitterMass;
                                    jarBlow.mDamage = chipHp;
                                    jarBlow.mReactionImpulse = chipHp * 3.5f;
                                    jarBlow.mVictimState = struckEntry.blowVictimState();
                                    applyBlowReaction(struckEntry, jarBlow);
                                }
                            }
                        }
                    }
                    Log(Debug::Info) << "RAGDOLL_K2_CLASH_OPEN struck="
                                     << struckEntry.getPtr().getCellRef().getRefId()
                                     << " units=" << clashOpen[0] << " open=" << clashOpen[1];
                }
                return true;
            }
            if (bladeOnBlade && roles[0] > 0.0f && defender.mLastParryStep == strike.physicsStep()
                && defender.mLastParryWith == entry.mSerial)
                return true; // the other side already handled this clash
            entry.mLastParryStep = strike.physicsStep();
            entry.mLastParryWith = defender.mSerial;
            float myImpulse = impulse, theirImpulse = impulse * 0.8f;
            float myHardness = std::min(1.0f, parryBounce[0]), theirHardness = myHardness * 0.6f;
            bool iAttack = true;
            const std::uint64_t shieldParryWindow = defender.getPtr() == MWMechanics::getPlayer()
                ? RagdollCore::sPlayerParryWindowSteps
                : RagdollCore::sParryWindowSteps;
            const bool activeShieldParry = onShield && defender.mGuardActive
                && strike.physicsStep() - defender.mGuardStartPhysicsStep <= shieldParryWindow;
            if (onShield && !activeShieldParry)
            {
                // Passive held shield: absorb/slide rather than trampoline-bouncing the blade.
                myImpulse *= 0.35f;
                myHardness *= 0.50f;
            }
            if (bladeOnBlade && roles[0] > 0.0f)
            {
                iAttack = mySpeed >= theirSpeed;
                const float theirMass = defender.mWeapon ? defender.mWeapon->mPhysicalMass : 1.0f;
                // The parry is struck by the attack's momentum, not its
                // own (user 2026-09-30: "a strong heavy wind up hammer
                // attack should be able to make a sword fly away"):
                // a hammer's weight on a light blade throws it far.
                const float attackMass = iAttack ? weaponMass : theirMass;
                const auto kick = [&](float mass, bool attacking, bool guarding) {
                    float share = parryBounce[0] * (attacking ? 1.0f : roles[0]);
                    if (!attacking && guarding)
                        share *= roles[1];
                    const float momentumMass = attacking ? mass : std::max(mass, attackMass);
                    return std::clamp(momentumMass * approach * share, 0.0f, parryBounce[1]);
                };
                myImpulse = kick(weaponMass, iAttack, entry.mGuardActive);
                theirImpulse = kick(theirMass, !iAttack, defender.mGuardActive);
                const float hard = std::min(1.0f, parryBounce[0]);
                myHardness = hard * (iAttack ? 1.0f : roles[0]);
                theirHardness = hard * (iAttack ? roles[0] : 1.0f);
            }
            // CLASH-SLIDE: a clash with a guard held - the
            // guard's grip and wrist decide how hard it is.
            if (bladeOnBlade && slide.mOn && slide.mGrip > 0.0f && roles[0] > 0.0f && defender.mWeapon
                && entry.mWeapon)
            {
                PassiveRagdollEntry& parrySide = iAttack ? defender : entry;
                float grip = parrySide.mWeapon->mTwoHanded ? 1.4f : 1.0f;
                if (parrySide.mWeapon->mHandBody < parrySide.mRagdoll->getBodyCount())
                    if (const auto hand = parrySide.mRagdoll->getWorldBodyPosition(
                            parrySide.mCurrentPhysicsPose, parrySide.mWeapon->mHandBody))
                    {
                        const float reach = std::max(10.0f, parrySide.mWeapon->tipDistanceFromHand());
                        grip *= 1.0f - 0.5f * std::clamp(
                            static_cast<float>((strike.point() - *hand).Length()) / reach, 0.0f, 1.0f);
                    }
                grip *= parrySide.armStrength(); // K2_ARM_STRAIN
                // 0.75: one hand, struck mid-blade, Strength 50, fresh.
                const float firm = std::clamp(
                    std::pow(grip * clashArmFactor(parrySide.mSwingStats, true) / 0.75f, slide.mGrip),
                    0.5f, 1.5f);
                (iAttack ? myImpulse : theirImpulse) *= firm;
                (iAttack ? theirImpulse : myImpulse) /= firm;
                Log(Debug::Info) << "RAGDOLL_CLASH_GRIP parry=" << parrySide.getPtr().getCellRef().getRefId()
                                 << " grip=" << grip << " firm=" << firm
                                 << " guard=" << parrySide.mGuardActive;
            }
            spawnSparks(strike.point(), strike.normal(), approach);
            if (entry.mWeapon && entry.mWeapon->mEnchantColor)
                spawnSparks(strike.point(), strike.normal(), std::clamp(approach * 0.55f, 200.0f, 460.0f),
                    &*entry.mWeapon->mEnchantColor);
            else if (defender.mWeapon && defender.mWeapon->mEnchantColor)
                spawnSparks(strike.point(), -strike.normal(), std::clamp(approach * 0.55f, 200.0f, 460.0f),
                    &*defender.mWeapon->mEnchantColor);
            // Weight in the clash (C1, build 59 bookmarks 10/13: a chop
            // with a giant claymore "should be slowed down by the staff
            // but it should at least do some damage"): the attack's
            // weight (x1.25 two-handed) against the parry's hold (its
            // weight, x1.4 two-handed, weaker the further from its
            // hands it is struck). At `threshold` times the hold or
            // more the attack pushes through: its own bounce and recoil
            // shrink by the ratio and its stroke goes on (slowed by the
            // contact itself), the parry is knocked up to `push` times
            // harder, and its bearer staggers by `stagger` per unit of
            // kick. OPENMW_RAGDOLL_CLASH_WEIGHT = "threshold, push,
            // stagger" (0 = off).
            float pushThrough = 1.0f;
            bool clashBrokeGuard = false; // the clash table broke (or took) the parry's guard
            std::optional<RagdollCore::ClashOutcome> clashOutcome;
            {
                static const auto clashWeight_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
                    std::array<float, 3> value{ 0.0f, 2.5f, 3.0f };
                    if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CLASH_WEIGHT"))
                        std::sscanf(text, "%f,%f,%f", &value[0], &value[1], &value[2]);
                    return value;
                });
                static const auto& clashWeight = clashWeight_tuned.get();
                if (bladeOnBlade && clashWeight[0] > 0.0f)
                {
                    PassiveRagdollEntry& attackSide = iAttack ? entry : defender;
                    PassiveRagdollEntry& parrySide = iAttack ? defender : entry;
                    const auto weight = [](const PassiveRagdollEntry& side) {
                        return side.mWeapon
                            ? side.mWeapon->mPhysicalMass * (side.mWeapon->mTwoHanded ? 1.25f : 1.0f)
                            : 1.0f;
                    };
                    float hold = parrySide.mWeapon
                        ? parrySide.mWeapon->mPhysicalMass * (parrySide.mWeapon->mTwoHanded ? 1.4f : 1.0f)
                        : 1.0f;
                    if (parrySide.mWeapon && parrySide.mWeapon->mAttached
                        && parrySide.mWeapon->mHandBody < parrySide.mRagdoll->getBodyCount())
                        if (const auto hand = parrySide.mRagdoll->getWorldBodyPosition(
                                parrySide.mCurrentPhysicsPose, parrySide.mWeapon->mHandBody))
                        {
                            const float reach = std::max(10.0f, parrySide.mWeapon->tipDistanceFromHand());
                            const float lever = std::clamp(
                                static_cast<float>((strike.point() - *hand).Length()) / reach, 0.0f, 1.0f);
                            hold *= 1.0f - 0.5f * lever;
                        }
                    const float ratio = weight(attackSide) / std::max(0.05f, hold);
                    if (std::isfinite(ratio) && ratio >= clashWeight[0])
                    {
                        pushThrough = ratio;
                        float& attackKick = iAttack ? myImpulse : theirImpulse;
                        float& parryKick = iAttack ? theirImpulse : myImpulse;
                        attackKick /= ratio;
                        parryKick *= std::min(ratio, std::max(1.0f, clashWeight[1]));
                        if (clashWeight[2] > 0.0f && !guardBlowsEnabled())
                            parrySide.registerHitReaction(std::min(parryKick * clashWeight[2], 1800.0f), false);
                        Log(Debug::Info) << "RAGDOLL_CLASH_WEIGHT attacker="
                                         << attackSide.getPtr().getCellRef().getRefId()
                                         << " parry=" << parrySide.getPtr().getCellRef().getRefId()
                                         << " ratio=" << ratio << " parry_kick=" << parryKick;
                    }
                }
            }
            // RXN-02 M7, the clash table (a physical clash
            // table): the attack's momentum against the guard's
            // firmness (its weight and lever, x a reference speed,
            // more when it moved into the blow) and the blades'
            // angle decide deflect, bounce, knockaway or a broken
            // guard. OPENMW_RAGDOLL_CONTACT_OUTCOME=1.
            static const auto clashTable_tuned = RagdollCore::tuned<bool>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CONTACT_OUTCOME");
                return text && std::atoi(text) != 0;
            });
            static const auto& clashTable = clashTable_tuned.get();
            if (clashTable && bladeOnBlade && roles[0] > 0.0f && defender.mWeapon && entry.mWeapon)
            {
                PassiveRagdollEntry& attackSide = iAttack ? entry : defender;
                PassiveRagdollEntry& parrySide = iAttack ? defender : entry;
                const float attackSpeed = iAttack ? mySpeed : theirSpeed;
                const float parrySpeed = iAttack ? theirSpeed : mySpeed;
                const float attackMass = attackSide.mWeapon->mPhysicalMass
                    * (attackSide.mWeapon->mTwoHanded ? 1.25f : 1.0f);
                float hold = parrySide.mWeapon->mPhysicalMass * (parrySide.mWeapon->mTwoHanded ? 1.4f : 1.0f);
                if (parrySide.mWeapon->mHandBody < parrySide.mRagdoll->getBodyCount())
                    if (const auto hand = parrySide.mRagdoll->getWorldBodyPosition(
                            parrySide.mCurrentPhysicsPose, parrySide.mWeapon->mHandBody))
                    {
                        const float reach = std::max(10.0f, parrySide.mWeapon->tipDistanceFromHand());
                        hold *= 1.0f - 0.5f * std::clamp(
                            static_cast<float>((strike.point() - *hand).Length()) / reach, 0.0f, 1.0f);
                    }
                const std::uint64_t parryWindow = parrySide.getPtr() == MWMechanics::getPlayer()
                    ? RagdollCore::sPlayerParryWindowSteps
                    : RagdollCore::sParryWindowSteps;
                const float activeSpeedFloor = parrySide.getPtr() == MWMechanics::getPlayer() ? 140.0f : 200.0f;
                const bool active = parrySpeed >= activeSpeedFloor
                    || (parrySide.mGuardActive
                        && strike.physicsStep() - parrySide.mGuardStartPhysicsStep <= parryWindow);
                const auto bladeOf = [](PassiveRagdollEntry& side) -> std::optional<JPH::Vec3> {
                    if (side.mWeapon->mHandBody >= side.mRagdoll->getBodyCount())
                        return std::nullopt;
                    const auto turn = side.mRagdoll->getWorldBodyRotation(
                        side.mCurrentPhysicsPose, side.mWeapon->mHandBody);
                    if (!turn)
                        return std::nullopt;
                    return (*turn * side.mWeapon->mBladeAxis).NormalizedOr(JPH::Vec3::sAxisZ());
                };
                const auto attackBlade = bladeOf(attackSide);
                const auto parryBlade = bladeOf(parrySide);
                RagdollCore::ClashInput input;
                input.mAttackMomentum = attackMass * attackSpeed;
                input.mGuardFirmness = hold * (350.0f + (active ? parrySpeed : 0.0f));
                if (clashV2Enabled())
                {
                    // The arms behind the blades: the attack by its
                    // bearer's Strength, the guard by Strength and how
                    // fresh it is (a tired guard wavers; every block
                    // costs vanilla block fatigue, below).
                    input.mAttackMomentum *= clashArmFactor(attackSide.mSwingStats, false);
                    input.mGuardFirmness *= clashArmFactor(parrySide.mSwingStats, true);
                }
                // K2_ARM_STRAIN: a guard held by a strained arm gives.
                input.mGuardFirmness *= parrySide.armStrength();
                input.mBladeAlignment
                    = attackBlade && parryBlade ? std::abs(attackBlade->Dot(*parryBlade)) : 0.0f;
                input.mActiveParry = active;
                const auto clash = RagdollCore::classifyClash(input);
                clashOutcome = clash.mOutcome;
                float& attackKick = iAttack ? myImpulse : theirImpulse;
                float& parryKick = iAttack ? theirImpulse : myImpulse;
                switch (clash.mOutcome)
                {
                    case RagdollCore::ClashOutcome::Deflect:
                        // It slides off along the guard: a small knock, the
                        // stroke goes on.
                        attackKick *= 0.3f;
                        pushThrough = std::max(pushThrough, 2.0f);
                        break;
                    case RagdollCore::ClashOutcome::Knockaway:
                    case RagdollCore::ClashOutcome::Disarm:
                        if (clash.mAttackerLockout > 0.0f || clash.mAttackerDisarmed)
                        {
                            attackKick *= 1.5f;
                            attackSide.mClashLockout = std::max(attackSide.mClashLockout,
                                std::max(clash.mAttackerLockout, 0.4f) * k2LockoutShare());
                            // AI-02 item 5: the parry won - a riposte window.
                            if (!clash.mDefenderDisarmed)
                            {
                                parrySide.mAiSinceParryWon = 0.0f;
                                parrySide.beginParryStep(true);
                            }
                        }
                        if (clash.mDefenderDisarmed)
                        {
                            clashBrokeGuard = true;
                            pushThrough = std::max(pushThrough, clash.mRatio);
                            parryKick *= 1.5f;
                            breakParryGuard(parrySide, 0.55f);
                        }
                        break;
                    case RagdollCore::ClashOutcome::BrokenGuard:
                        clashBrokeGuard = true;
                        pushThrough = std::max(pushThrough, clash.mRatio);
                        parryKick *= 1.5f;
                        breakParryGuard(parrySide, clash.mDefenderLockout);
                        break;
                    case RagdollCore::ClashOutcome::Bounce:
                        // Passive held blade/staff block absorbs rather than rubber-bouncing;
                        // timed active parries keep full crisp rebound + riposte window.
                        if (!active)
                            attackKick *= 0.38f;
                        // The blow stopped on the guard: a parry won
                        // too (AI-02 item 5; NPC guards rise 0.12 s
                        // after the read, so they almost never make
                        // the active parry a knockaway needs -
                        // RIPOSTE-01: 0 knockaways in 16 clashes).
                        if (!parrySide.blowVictimState().mAttacking)
                        {
                            parrySide.mAiSinceParryWon = 0.0f;
                            parrySide.beginParryStep(active);
                        }
                        break;
                }
                if (attackSide.getPtr() != MWMechanics::getPlayer())
                {
                    if (clash.mOutcome == RagdollCore::ClashOutcome::BrokenGuard)
                        attackSide.mStrikeTrackGuardedOnce = true;
                    else
                    {
                        attackSide.finishAiStrikeTrack(RagdollCore::StrikeOutcome::Guarded);
                        attackSide.mNpcLastStrikeGuarded = true;
                        attackSide.mNpcLastGuardedAngle = attackSide.mAttackCutAngle;
                        attackSide.mNpcLastGuardedAge = 0.0f;
                    }
                }
                // K2_ARM_STRAIN: the parrying arm takes the clash; spent,
                // its guard drops (and stays down while it is).
                if (const auto& strain = PassiveRagdollEntry::armStrainSettings(); strain.on())
                {
                    const bool player = parrySide.getPtr() == MWMechanics::getPlayer();
                    const float before = parrySide.armStrength();
                    const float fatigueStrain
                        = RagdollCore::fatigueStrainMultiplier(parrySide.mSwingStats.mFatigue);
                    const bool spentNow = parrySide.mArmStrain.takeClash(
                        clash.mRatio * fatigueStrain, player ? strain.mPlayer : 1.0f, strain);
                    if (spentNow)
                        parrySide.mGuardActive = false;
                    Log(Debug::Info) << "RAGDOLL_K2_ARM_STRAIN actor="
                                     << parrySide.getPtr().getCellRef().getRefId()
                                     << " ratio=" << clash.mRatio << " strain=" << parrySide.mArmStrain.strain()
                                     << " strength=" << before << "->" << parrySide.armStrength()
                                     << (spentNow ? " spent" : "");
                }
                // Phase 2 BladeBind: 80-195 ms grinding press & inward guard compression.
                {
                    RagdollCore::BladeBindInput bindIn;
                    bindIn.mAttackerMass = attackSide.mWeapon ? attackSide.mWeapon->mPhysicalMass : 1.5f;
                    bindIn.mDefenderMass = parrySide.mWeapon ? parrySide.mWeapon->mPhysicalMass : 1.2f;
                    bindIn.mApproachSpeed = approach;
                    bindIn.mDefenderArmStrength = parrySide.armStrength();
                    bindIn.mAttackerTwoHanded = attackSide.mWeapon && attackSide.mWeapon->mTwoHanded;
                    bindIn.mDefenderTwoHanded = parrySide.mWeapon && parrySide.mWeapon->mTwoHanded;
                    bindIn.mDefenderShield = onShield;
                    bindIn.mTimedParry = active;
                    bindIn.mAttackDirection = iAttack ? normal : -normal;
                    bindIn.mDefenderForward = parrySide.reactionForward();
                    const auto bindPlan = RagdollCore::planBladeBind(bindIn);
                    if (bindPlan.mActive)
                    {
                        parrySide.mBladeBind.begin(bindPlan);
                        if (bindPlan.mSparkIntensity >= 0.35f)
                            spawnSparks(strike.point(), strike.normal(),
                                std::clamp(approach * 0.85f, 280.0f, 750.0f));
                        Log(Debug::Info) << "RAGDOLL_BLADE_BIND defender="
                                         << parrySide.getPtr().getCellRef().getRefId()
                                         << " dur=" << bindPlan.mDuration
                                         << " comp=" << bindPlan.mCompressionUnits
                                         << " slide=" << bindPlan.mSlideSpeed;
                    }
                }
                Log(Debug::Info) << "RAGDOLL_CLASH attacker=" << attackSide.getPtr().getCellRef().getRefId()
                                 << " parry=" << parrySide.getPtr().getCellRef().getRefId()
                                 << " outcome=" << RagdollCore::clashOutcomeName(clash.mOutcome)
                                 << " ratio=" << clash.mRatio << " angle=" << input.mBladeAlignment
                                 << " active=" << active << " attack_speed=" << attackSpeed
                                 << " parry_speed=" << parrySpeed;
            }
            // Heavy 2H greatsword/hammer vs passive shield: guard-break and stagger
            // the shield bearer instead of bouncing harmlessly off a held rim.
            if (onShield && !activeShieldParry && entry.mWeapon && entry.mWeapon->mTwoHanded)
            {
                const float heavyMomentum = weaponMass * approach;
                if (heavyMomentum > 520.0f)
                {
                    clashBrokeGuard = true;
                    pushThrough = std::max(pushThrough, 1.6f);
                    defender.mGuardActive = false;
                    defender.mClashLockout = std::max(defender.mClashLockout, 0.55f);
                    theirImpulse = std::max(theirImpulse, std::min(heavyMomentum * 0.45f, 950.0f));
                }
            }
            if (onShield && entry.getPtr() != MWMechanics::getPlayer())
            {
                if (clashBrokeGuard)
                    entry.mStrikeTrackGuardedOnce = true;
                else
                {
                    entry.finishAiStrikeTrack(RagdollCore::StrikeOutcome::Guarded);
                    entry.mNpcLastStrikeGuarded = true;
                    entry.mNpcLastGuardedAngle = entry.mAttackCutAngle;
                    entry.mNpcLastGuardedAge = 0.0f;
                }
            }
            if (impulse > 0.0f && entry.mWeapon && entry.mWeapon->mAttached)
            {
                entry.beginWeaponImpact(freeze, -normal * myImpulse, myHardness, strike.point());
                if (bladeOnBlade)
                    defender.beginWeaponImpact(freeze, normal * theirImpulse, theirHardness, strike.point());
            }
            // The parry is knocked along the attack's travel
            // (PassiveRagdollEntry::beginParryKnock).
            JPH::Vec3 netParryTravel = JPH::Vec3::sZero();
            float netParryUnits = 0.0f;
            if (bladeOnBlade && roles[0] > 0.0f && PassiveRagdollEntry::parryKnockSettings()[0] > 0.0f)
            {
                PassiveRagdollEntry& attackSide = iAttack ? entry : defender;
                PassiveRagdollEntry& parrySide = iAttack ? defender : entry;
                JPH::Vec3 travel = attackSide.mWeapon && attackSide.mWeapon->mAttached
                    ? parryBodies.GetPointVelocity(
                        attackSide.mRagdoll->getBodyId(attackSide.mWeapon->mWeaponBody), strike.point())
                    : JPH::Vec3::sZero();
                if (travel.LengthSq() < 1.0f)
                    travel = iAttack ? normal : -normal;
                const float parryKick = iAttack ? theirImpulse : myImpulse;
                const float units = PassiveRagdollEntry::parryKnockSettings()[0]
                    * std::clamp(parryKick / std::max(1.0f, PassiveRagdollEntry::parryKnockSettings()[2]),
                        0.0f, 1.5f)
                    * (parrySide.mGuardActive ? roles[1] * 1.4f : 1.0f);
                // Parry-Push: when the player actively parries into an enemy's
                // blade, push the attacker's weapon & arm sideways along the
                // parry motion to open them up for a counter-strike!
                if (parrySide.getPtr() == MWMechanics::getPlayer() && parrySide.mGuardActive
                    && attackSide.mWeapon && attackSide.mWeapon->mAttached)
                {
                    JPH::Vec3 parryVel = parrySide.mWeapon && parrySide.mWeapon->mAttached
                        ? parryBodies.GetPointVelocity(
                            parrySide.mRagdoll->getBodyId(parrySide.mWeapon->mWeaponBody), strike.point())
                        : JPH::Vec3::sZero();
                    if (parryVel.LengthSq() < 25.0f)
                        parryVel = iAttack ? -normal : normal;
                    const float pSpeed = iAttack ? theirSpeed : mySpeed;
                    const JPH::Vec3 pushDir = parryVel.NormalizedOr(JPH::Vec3::sAxisX());
                    const float pushUnits = std::clamp(22.0f + pSpeed * 0.05f, 22.0f, 44.0f);
                    attackSide.mWheel.beginKnock(
                        pushDir * (pushUnits * 0.85f), true, false, attackSide.mSwingStats.mControl);
                    attackSide.mWheel.openGuard(0.45f);
                    attackSide.mClashLockout = std::max(attackSide.mClashLockout, 0.30f);
                }
                if (&parrySide == &defender)
                {
                    netParryTravel = travel;
                    netParryUnits = units;
                }
                Log(Debug::Info) << "RAGDOLL_PARRY_KNOCK parry=" << parrySide.getPtr().getCellRef().getRefId()
                                 << " units=" << units << " kick=" << parryKick
                                 << " guard=" << parrySide.mGuardActive;
                parrySide.mParryRecoilTrackTimer = std::max(parrySide.mParryRecoilTrackTimer, 0.38f);
                attackSide.mParryRecoilTrackTimer = std::max(attackSide.mParryRecoilTrackTimer, 0.34f);
                parrySide.beginParryStep(false);
            }
            // NET-02: sync blade/shield clash recoil, guard-break & parry knock back to remote defender.
            if (mGameplay->mNetActive && isNetPuppetEntry(defender) && impulse > 0.0f)
            {
                MWWorld::NetClash netClash;
                netClash.mPoint = { static_cast<float>(strike.point().GetX()),
                    static_cast<float>(strike.point().GetY()),
                    static_cast<float>(strike.point().GetZ()) };
                const JPH::Vec3 defImp = normal * theirImpulse;
                netClash.mImpulse = { defImp.GetX(), defImp.GetY(), defImp.GetZ() };
                netClash.mHardness = theirHardness;
                netClash.mFreeze = freeze;
                netClash.mLockout = defender.mClashLockout;
                netClash.mParryKnockDir
                    = { netParryTravel.GetX(), netParryTravel.GetY(), netParryTravel.GetZ() };
                netClash.mParryKnockUnits = netParryUnits;
                netClash.mStrainRatio = clashBrokeGuard ? 1.0f : std::clamp(theirImpulse / 400.0f, 0.1f, 0.8f);
                netClash.mGuardBroken = clashBrokeGuard;
                netClash.mBladeOnBlade = bladeOnBlade;
                queueNetClash(netClash);
            }
            // The attack wheel's recoil (PassiveRagdollEntry::beginHscKnock):
            // the attacking hand is thrown back between the way it came
            // and the bounce, its stroke spent; a parrying blade is
            // knocked along the attack's travel. Sized by the kicks
            // (play 10-05/06, 1346 clashes: attack kick median 388, p90
            // 1077; parry 149 / 518). OPENMW_RAGDOLL_HSC_CLASH_KNOCK =
            // "attack units, parry units, attack reference kick, parry
            // reference kick" (units at the reference, 0.4-1.6x of it;
            // 0 = off).
            {
                static const auto clashKnock_tuned = RagdollCore::tuned<std::array<float, 4>>([] {
                    std::array<float, 4> value{ 36.0f, 26.0f, 400.0f, 150.0f };
                    if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HSC_CLASH_KNOCK"))
                        std::sscanf(text, "%f,%f,%f,%f", &value[0], &value[1], &value[2], &value[3]);
                    return value;
                });
                static const auto& clashKnock = clashKnock_tuned.get();
                PassiveRagdollEntry& attackSide = (bladeOnBlade && !iAttack) ? defender : entry;
                const float attackKick = (bladeOnBlade && !iAttack) ? theirImpulse : myImpulse;
                const JPH::Vec3 bounceDir = &attackSide == &entry ? -normal : normal;
                JPH::Vec3 travel = attackSide.mWeapon && attackSide.mWeapon->mAttached
                    ? parryBodies.GetPointVelocity(
                        attackSide.mRagdoll->getBodyId(attackSide.mWeapon->mWeaponBody), strike.point())
                    : JPH::Vec3::sZero();
                const JPH::Vec3 travelDir = travel.NormalizedOr(-bounceDir);
                if (clashKnock[0] > 0.0f)
                {
                    float units = clashKnock[0]
                        * std::clamp(attackKick / std::max(1.0f, clashKnock[2]), 0.4f, 1.6f) / pushThrough;
                    if (onShield && !activeShieldParry)
                        units *= 0.45f;
                    // Pushing through, the stroke goes on (C1). CLASH-V2: an
                    // even bounce ends the stroke but keeps the chain - a
                    // held drag cuts on from the rebound, a short recovery.
                    const bool chain = clashV2Enabled() && pushThrough <= 1.0f
                        && clashOutcome != RagdollCore::ClashOutcome::Knockaway
                        && clashOutcome != RagdollCore::ClashOutcome::Disarm;
                    attackSide.beginHscKnock((bounceDir - travelDir).NormalizedOr(bounceDir) * units
                            * (chain ? 0.6f : 1.0f),
                        pushThrough <= 1.0f, chain);
                }
                if (bladeOnBlade && clashKnock[1] > 0.0f)
                {
                    PassiveRagdollEntry& parrySide = iAttack ? defender : entry;
                    const float parryKick = iAttack ? theirImpulse : myImpulse;
                    const float units = clashKnock[1]
                        * std::clamp(parryKick / std::max(1.0f, clashKnock[3]), 0.4f, 1.6f)
                        * (parrySide.mGuardActive ? roles[1] * 1.4f : 1.0f);
                    parrySide.beginHscKnock(travelDir * units, false);
                }
            }
            // A hard block staggers the attacker (alpha 0.4 item 8):
            // its blade stopped on a held guard or a shield, the
            // shock goes into its balance like a blow of its own
            // kick x OPENMW_RAGDOLL_BLOCK_STAGGER (0 = off).
            {
                static const auto stagger_tuned = RagdollCore::tuned<float>([] {
                    const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_BLOCK_STAGGER");
                    return text ? static_cast<float>(std::atof(text)) : 25.0f;
                });
                static const auto& stagger = stagger_tuned.get();
                PassiveRagdollEntry* striker = iAttack ? &entry : &defender;
                const PassiveRagdollEntry* blocker = iAttack ? &defender : &entry;
                const bool hardBlock = (onShield && blocker->mGuardActive) || (bladeOnBlade && blocker->mGuardActive);
                if (hardBlock)
                {
                    const float kick = iAttack ? myImpulse : theirImpulse;
                    // Capped: a heavy blade on a shield must not floor
                    // the attacker outright.
                    if (stagger > 0.0f && !guardBlowsEnabled())
                        striker->registerHitReaction(std::min(kick * stagger, 2500.0f), false);
                    ++striker->mBlockStaggerCount;
                    // The shield takes it too (user 10-05, build 57: "shields
                    // need balance (a stagger when hit?)"): the bearer is
                    // rocked by the blow at `stagger` per unit of kick
                    // (capped) and pays fatigue `base` + `per` per unit.
                    // OPENMW_RAGDOLL_SHIELD_COST = "stagger, cap, base, per"
                    // (0 = off).
                    static const auto shieldCost_tuned = RagdollCore::tuned<std::array<float, 4>>([] {
                        std::array<float, 4> value{ 6.0f, 1600.0f, 4.0f, 0.012f };
                        if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SHIELD_COST"))
                            std::sscanf(text, "%f,%f,%f,%f", &value[0], &value[1], &value[2], &value[3]);
                        return value;
                    });
                    static const auto& shieldCost = shieldCost_tuned.get();
                    if (onShield)
                    {
                        PassiveRagdollEntry* bearer = iAttack ? &defender : &entry;
                        bearer->mShieldBlockTrackTimer = std::max(bearer->mShieldBlockTrackTimer, 0.42f);
                        if (shieldCost[0] > 0.0f && !guardBlowsEnabled())
                            bearer->registerHitReaction(std::min(kick * shieldCost[0], shieldCost[1]), false);
                        const MWWorld::Ptr bearerPtr = bearer->getPtr();
                        if (!bearerPtr.isEmpty() && bearerPtr.getClass().isActor())
                        {
                            if (shieldCost[2] > 0.0f || shieldCost[3] > 0.0f)
                            {
                                auto& bearerStats = bearerPtr.getClass().getCreatureStats(bearerPtr);
                                MWMechanics::DynamicStat<float> fatigue = bearerStats.getFatigue();
                                const float heavyScale = (entry.mWeapon && entry.mWeapon->mTwoHanded) ? 1.5f : 1.0f;
                                fatigue.setCurrent(std::max(0.0f,
                                    fatigue.getCurrent() - (shieldCost[2] + shieldCost[3] * kick) * heavyScale));
                                bearerStats.setFatigue(fatigue);
                            }
                            // Wire Morrowind shield durability and Block skill XP
                            // on active physical shield blocks.
                            if (bearerPtr.getClass().hasInventoryStore(bearerPtr))
                            {
                                auto& inv = bearerPtr.getClass().getInventoryStore(bearerPtr);
                                const auto shieldSlot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                                if (shieldSlot != inv.end() && shieldSlot->getType() == ESM::Armor::sRecordId)
                                {
                                    int shieldHealth = shieldSlot->getClass().getItemHealth(*shieldSlot);
                                    const int wear = std::clamp(static_cast<int>(kick * 0.015f), 1, 12);
                                    shieldHealth -= std::min(shieldHealth, wear);
                                    shieldSlot->getCellRef().setCharge(shieldHealth);
                                    if (shieldHealth == 0)
                                        inv.unequipItem(*shieldSlot);
                                }
                            }
                            if (bearerPtr == MWMechanics::getPlayer())
                                bearerPtr.getClass().skillUsageSucceeded(
                                    bearerPtr, ESM::Skill::Block, ESM::Skill::Block_Success);
                        }
                        Log(Debug::Info) << "RAGDOLL_SHIELD_COST bearer=" << bearerPtr.getCellRef().getRefId()
                                         << " reaction=" << std::min(kick * shieldCost[0], shieldCost[1])
                                         << " fatigue=" << (shieldCost[2] + shieldCost[3] * kick);
                    }
                    Log(Debug::Info) << "RAGDOLL_BLOCK_STAGGER striker=" << striker->getPtr().getCellRef().getRefId()
                                     << " reaction=" << kick * stagger << " shield=" << onShield;
                }
            }
            if (guardBlowsEnabled())
            {
                PassiveRagdollEntry& attackSide = iAttack ? entry : defender;
                PassiveRagdollEntry& guardSide = iAttack ? defender : entry;
                const float attackSpeed = iAttack ? mySpeed : theirSpeed;
                const float attackMass = attackSide.mWeapon
                    ? attackSide.mWeapon->mPhysicalMass * (attackSide.mWeapon->mTwoHanded ? 1.25f : 1.0f)
                    : 1.0f;
                const float momentum = attackMass * std::max(attackSpeed, approach);
                JPH::Vec3 travel = attackSide.mWeapon && attackSide.mWeapon->mAttached
                    ? parryBodies.GetPointVelocity(
                        attackSide.mRagdoll->getBodyId(attackSide.mWeapon->mWeaponBody), strike.point())
                    : JPH::Vec3::sZero();
                travel.SetZ(travel.GetZ() * 0.3f);
                if (travel.LengthSq() < 1.0f)
                    travel = JPH::Vec3(guardSide.mRagdoll->getReferencePosition()
                        - attackSide.mRagdoll->getReferencePosition());
                bool blunt = false;
                {
                    const MWWorld::Ptr attackPtr = attackSide.getPtr();
                    if (attackPtr.getClass().hasInventoryStore(attackPtr))
                    {
                        auto& store = attackPtr.getClass().getInventoryStore(attackPtr);
                        const auto held = store.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                        blunt = held != store.end() && held->getType() == ESM::Weapon::sRecordId
                            && held->getClass().getEquipmentSkill(*held) == ESM::Skill::BluntWeapon;
                    }
                }
                // A shield is beaten by shieldGuardBeaten (half firmness
                // if hanging unraised); a blade guard when clash broke it.
                const bool beaten = onShield && !bladeOnBlade
                    ? shieldGuardBeaten(guardSide, momentum * (guardSide.mGuardActive ? 1.0f : 2.0f))
                    : clashBrokeGuard;
                applyGuardBlow(guardSide, attackSide, strike.point(), travel, momentum, onShield && !bladeOnBlade,
                    beaten, blunt, strike.physicsStep());
                // The striker feels a hard block in its own arms
                // (CLASH-V2: only when the guard won - not on a cut
                // that slid off it or pushed through).
                const bool guardWon = !clashV2Enabled() || !clashOutcome
                    || *clashOutcome == RagdollCore::ClashOutcome::Bounce
                    || *clashOutcome == RagdollCore::ClashOutcome::Knockaway;
                const bool hard = (onShield && guardSide.mGuardActive) || guardSide.mGuardActive;
                if (hard && !beaten && guardWon && (!clashV2Enabled() || pushThrough <= 1.0f))
                    applyGuardBlow(attackSide, guardSide, strike.point(), -travel, momentum * 0.4f, false, false,
                        false, strike.physicsStep());
            }
            Log(Debug::Info) << "RAGDOLL_PARRY_ROLES reporter=" << attacker.getCellRef().getRefId()
                             << " speed=" << mySpeed << " other_speed=" << theirSpeed
                             << " reporter_attacks=" << iAttack << " kick=" << myImpulse
                             << " other_kick=" << theirImpulse << " reporter_guard=" << entry.mGuardActive
                             << " other_guard=" << defender.mGuardActive << " blade=" << bladeOnBlade;
            // Mid-blade clash tip-cut: if a long weapon's inner half (<= 55% from hand)
            // clashes on a Bounce at high speed (> 450 u/s), allow the overhanging tip
            // a short 0.2s window to pivot past the guard and nick the target.
            bool midBladeTipLive = false;
            if (clashV2Enabled() && bladeOnBlade && clashOutcome == RagdollCore::ClashOutcome::Bounce)
            {
                PassiveRagdollEntry& attackSide = iAttack ? entry : defender;
                const float attackSpeed = iAttack ? mySpeed : theirSpeed;
                if (attackSpeed > 450.0f && attackSide.mWeapon && attackSide.mWeapon->mAttached
                    && attackSide.mWeapon->tipDistanceFromHand() > 45.0f)
                {
                    const auto handPos = attackSide.mRagdoll->getWorldBodyPosition(
                        attackSide.mCurrentPhysicsPose, attackSide.mWeapon->mHandBody);
                    if (handPos)
                    {
                        const float lever = static_cast<float>((strike.point() - *handPos).Length())
                            / std::max(attackSide.mWeapon->tipDistanceFromHand(), 1.0f);
                        if (lever < 0.55f)
                            midBladeTipLive = true;
                    }
                }
            }
            if (clashV2Enabled() && bladeOnBlade
                && (pushThrough > 1.0f || midBladeTipLive
                    || clashOutcome == RagdollCore::ClashOutcome::Deflect
                    || clashOutcome == RagdollCore::ClashOutcome::BrokenGuard))
            {
                PassiveRagdollEntry& attackSide = iAttack ? entry : defender;
                PassiveRagdollEntry& parrySide = iAttack ? defender : entry;
                parrySide.mCoverPassedBy = attackSide.mSerial;
                parrySide.mCoverPassedUntil = strike.physicsStep() + (midBladeTipLive ? 12 : 24);
            }
            // CLASH-V2: a blade that stopped or turned a blow pays
            // vanilla block fatigue (fFatigueBlockBase + encumbrance
            // x fFatigueBlockMult + the attacking weapon's weight x
            // attack strength x fWeaponFatigueBlockMult).
            if (clashV2Enabled() && bladeOnBlade && clashOutcome
                && *clashOutcome != RagdollCore::ClashOutcome::BrokenGuard)
            {
                PassiveRagdollEntry& attackSide = iAttack ? entry : defender;
                PassiveRagdollEntry& parrySide = iAttack ? defender : entry;
                const float attackSpeed = iAttack ? mySpeed : theirSpeed;
                payBlockFatigue(parrySide.getPtr(), attackSide.getPtr(),
                    std::clamp(attackSpeed / 1000.0f, 0.1f, 1.0f));
            }
            static const ESM::RefId clang = ESM::RefId::stringRefId("Heavy Armor Hit");
            static const ESM::RefId shieldHit = ESM::RefId::stringRefId("Medium Armor Hit");
            MWBase::Environment::get().getSoundManager()->playSound3D(
                victim, bladeOnBlade ? clang : shieldHit, 1.0f, bladeOnBlade ? 1.2f : 1.0f);
            if (attacker != victim && victim.getClass().isActor()
                && !victim.getClass().getCreatureStats(victim).isDead())
                MWBase::Environment::get().getMechanicsManager()->actorAttacked(victim, attacker);
            ++entry.mParryBounceCount;
            if (!bladeOnBlade && defender.mGuardActive)
                defender.beginParryStep(activeShieldParry);
            Log(Debug::Info) << "RAGDOLL_PARRY kind=" << (bladeOnBlade ? "blade" : "shield")
                             << " attacker=" << attacker.getCellRef().getRefId()
                             << " defender=" << victim.getCellRef().getRefId()
                             << " approach=" << strike.relativeNormalSpeed()
                             << " mass=" << strike.effectiveMass() << " impulse=" << impulse;
            return true;
        }
        return false;
    }

    void PhysicsSystem::resolveBodyStrikeContact(PassiveRagdollEntry& entry, PassiveRagdollEntry& victimEntry,
        const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim,
        const RagdollCore::WeaponContactEvent& strike, bool unarmedStrike)
    {
        // Filter friendly and non-combatant bystander contacts up front before
        // K2_HELD_NOT_BODY / guard-blow / actorAttacked paths can fire.
        if (MWMechanics::isFriendlyPhysicalContact(attacker, victim))
        {
            RagdollCore::PhysicalDefenseResult friendly;
            friendly.mDisposition = RagdollCore::PhysicalContactDisposition::Friendly;
            entry.mLastPhysicalDefense = friendly;
            entry.mLastWeaponRedirectImpulse = 0.0f;
            return;
        }
        MWWorld::InventoryStore& inventory = attacker.getClass().getInventoryStore(attacker);
        const auto equipped = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        JPH::Vec3 defenderForward = victimEntry.mGuardActive
            ? victimEntry.activeGuardForward() : JPH::Vec3::sAxisY();
        JPH::RVec3 defenderCenter = victimEntry.mRagdoll->getReferencePosition();
        if (victimEntry.mTorsoBodyIndex)
        {
            const JPH::BodyID torso
                = victimEntry.mRagdoll->getBodyId(*victimEntry.mTorsoBodyIndex);
            JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
            if (!victimEntry.mGuardActive)
                defenderForward = bodies.GetRotation(torso) * victimEntry.mTorsoLocalForward;
            defenderCenter = bodies.GetCenterOfMassPosition(torso);
        }
        defenderForward.SetZ(0.0f);
        if (defenderForward.LengthSq() > 1e-6f)
            defenderForward /= defenderForward.Length();
        JPH::Vec3 contactOffset(strike.point() - defenderCenter);
        contactOffset.SetZ(0.0f);
        JPH::Vec3 attackerOffset = Misc::Convert::toJolt<JPH::Vec3>(
            attacker.getRefData().getPosition().asVec3()
            - victim.getRefData().getPosition().asVec3());
        attackerOffset.SetZ(0.0f);
        float guardFacingAlignment = -1.0f;
        if (attackerOffset.LengthSq() > 1e-6f && defenderForward.LengthSq() > 1e-6f)
            guardFacingAlignment = attackerOffset.Normalized().Dot(defenderForward);

        // A raised guard covers only what it is in front of
        // (GUARD-COVER, build 63 play: 12 of 12 "no hit" bookmarks,
        // 22 of 151 cuts - the blade got past the guard to the
        // thigh, calf, neck or chest and the guard's timing window
        // still called it a block, no damage). On, a contact
        // counts as guarded only within `radius` units of the
        // defender's weapon (hand to tip), shield or bare hands;
        // blade on blade and shield hits are parries above.
        // OPENMW_RAGDOLL_GUARD_COVER = radius (0 = off).
        static const auto guardCoverRadius_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_GUARD_COVER");
            return text ? std::max(0.0f, static_cast<float>(std::atof(text))) : 0.0f;
        });
        static const auto& guardCoverRadius = guardCoverRadius_tuned.get();
        float guardCover = -1.0f;
        bool guardCovers = victimEntry.mGuardActive;
        // CLASH-V2: past the guard it just beat or slid off.
        if (clashV2Enabled() && victimEntry.mCoverPassedBy == entry.mSerial
            && strike.physicsStep() <= victimEntry.mCoverPassedUntil)
            guardCovers = false;
        if (guardCovers && guardCoverRadius > 0.0f)
        {
            guardCover = victimEntry.guardCoverDistance(strike.point());
            guardCovers = guardCover <= guardCoverRadius;
        }
        // Unified bare-hand palm-parry contact probe (for both
        // incoming weapons AND incoming punches, player & NPCs).
        RagdollCore::PalmContactResult palm;
        if (victimEntry.palmParryUp())
        {
            PassiveRagdollEntry& guardSide = victimEntry;
            RagdollCore::PalmContactInput palmInput;
            palmInput.mPhase = guardSide.mPalmParry.phase();
            palmInput.mLive = guardSide.mPalmParry.live();
            palmInput.mCommitted = guardSide.mPalmParry.committed();
            palmInput.mSkill = guardSide.mPalmSkill;
            const auto& arm = guardSide.mPalmParry.palm() == 0 ? guardSide.mLeftArm : guardSide.mRightArm;
            if (guardSide.mPalmParry.palm() >= 0 && arm)
            {
                const std::uint32_t struck = strike.targetBodyIndex();
                palmInput.mOnPalmArm
                    = struck == arm->mHand || struck == arm->mElbow || struck == arm->mShoulder;
                if (const auto hand
                    = guardSide.mRagdoll->getWorldBodyPosition(guardSide.mCurrentPhysicsPose, arm->mHand))
                    palmInput.mDistance = static_cast<float>((strike.point() - *hand).Length());
            }
            if (entry.mWeapon)
            {
                palmInput.mWeaponWeight = entry.mWeapon->mItemWeight;
                palmInput.mTwoHanded = entry.mWeapon->mTwoHanded;
            }
            palmInput.mSpeed = std::max(strike.damageSpeed(), strike.relativeNormalSpeed());
            palmInput.mCovered = guardCovers;
            palm = RagdollCore::resolvePalmContact(palmInput, PassiveRagdollEntry::palmParrySettings());
        }
        // Bare-handed defenders (unarmed or Spell stance, without a shield)
        // resolve defense through unified evaluateBareHandDefense below so there
        // is zero overlap with weapon/shield classifyPhysicalDefense.
        if (victimEntry.canBareHandGuard() && !victimEntry.mShield)
            guardCovers = false;
        const RagdollCore::PhysicalDefenseInput defenseInput{
            strike.valid(), MWMechanics::isFriendlyPhysicalContact(attacker, victim),
            guardCovers, strike.physicsStep(), victimEntry.mGuardStartPhysicsStep,
            strike.damageSpeed(), std::max(strike.damageSpeed(), strike.relativeSpeed()), guardFacingAlignment
        };
        // A held guard keeps blocking what it covers (10-08, NPCHIT-02:
        // the right-click guard held past 0.6 s let every blow off the
        // blade through as a hit, cover 15-23 units). Needs GUARD_COVER
        // (the cover is then by distance, not by time).
        // OPENMW_RAGDOLL_GUARD_HELD=1.
        static const auto defenseProfile_tuned = RagdollCore::tuned<RagdollCore::PhysicalDefenseProfile>([] {
            RagdollCore::PhysicalDefenseProfile value;
            value.mGlancingDamageScale = partialPaySettings()[0];
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_GUARD_HELD");
            value.mHeldGuardBlocks = guardCoverRadius_tuned.get() > 0.0f && text && std::atoi(text) != 0;
            return value;
        });
        static const auto& defenseProfile = defenseProfile_tuned.get();
        // A body that is falling, down or getting up does not
        // strike (user 10-30 bookmark: "when standing up hits
        // shouldnt connect" - an NPC getting up from a knockdown
        // cut the player's thigh and calf for 20 and 24 with its
        // flailing blade: held blades injure from contact alone).
        // OPENMW_RAGDOLL_DOWN_NO_STRIKE=0 = off.
        static const auto downNoStrike_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_DOWN_NO_STRIKE");
            return !(text && std::atoi(text) == 0);
        });
        if (downNoStrike_tuned.get() && entry.mControllerOutput)
        {
            using Mode = RagdollCore::ActiveControllerMode;
            const Mode mode = entry.mControllerOutput->mMode;
            if (mode == Mode::Falling || mode == Mode::Fallen || mode == Mode::GettingUp
                || mode == Mode::BlendBack)
            {
                // One line per attacker and second (play_metrics.py counts them).
                if (mJoltStepSerial - entry.mDownStrikeLogged >= 60)
                {
                    entry.mDownStrikeLogged = mJoltStepSerial;
                    Log(Debug::Info) << "RAGDOLL_DOWN_NO_STRIKE attacker=" << attacker.getCellRef().getRefId()
                                     << " victim=" << victim.getCellRef().getRefId()
                                     << " mode=" << static_cast<int>(mode);
                }
                return;
            }
        }
        // K2_HELD_NOT_BODY (registry): a blow on the victim's own
        // weapon or shield is a meeting of arms, not a wound (11-07
        // play: the guard's hand on the player's claymore, body 20,
        // region unknown, counted as a hit for 19.6 fatigue and
        // knocked the exhausted player out).
        // K2_HELD_NOT_BODY, settled.
        {
            const std::uint32_t struck = strike.targetBodyIndex();
            if ((victimEntry.mShield && !victimEntry.shieldActive()
                    && struck == victimEntry.mShield->mShieldBody)
                || (victimEntry.mWeapon && victimEntry.mWeapon->mAttached && !victimEntry.weaponActive()
                    && struck == victimEntry.mWeapon->mWeaponBody))
                return;
            const bool onWeapon = victimEntry.weaponActive()
                && victimEntry.mWeapon->tipDistanceFromHand() > 15.0f
                && struck == victimEntry.mWeapon->mWeaponBody;
            const bool onShield = victimEntry.shieldActive()
                && struck == victimEntry.mShield->mShieldBody;
            if (onWeapon || onShield)
            {
                if (attacker != MWMechanics::getPlayer())
                {
                    entry.finishAiStrikeTrack(RagdollCore::StrikeOutcome::Guarded);
                    entry.mNpcLastStrikeGuarded = true;
                    entry.mNpcLastGuardedAngle = entry.mAttackCutAngle;
                    entry.mNpcLastGuardedAge = 0.0f;
                }
                if (unarmedStrike && (onShield || (onWeapon && victimEntry.mGuardActive)))
                {
                    const bool heldLeftFist = entry.mLeftArm && entry.mRagdoll
                        && entry.mRagdoll->getBodyId(entry.mLeftArm->mHand).GetIndexAndSequenceNumber()
                            == strike.weaponBodyIdentity();
                    const std::size_t heldFistSide = heldLeftFist ? 0u : 1u;
                    const std::uint64_t heldFistSerial = entry.mFistSwingSerial[heldFistSide];
                    const bool alreadyStoppedThisSwing = heldFistSerial > 0
                        && entry.mFistPaidSerial[heldFistSide] == heldFistSerial
                        && entry.mFistPaidTarget[heldFistSide] == *strike.targetActorIdentity();
                    if (!alreadyStoppedThisSwing && heldFistSerial > 0)
                        entry.logFistMet(heldFistSide, heldFistSerial,
                            victimEntry.mGuardActive ? RagdollCore::FistMetKind::Guard
                                                     : RagdollCore::FistMetKind::Shield,
                            victim);
                    if (!alreadyStoppedThisSwing
                        && entry.mClashCooldown.allows(*strike.targetActorIdentity(), strike.physicsStep()))
                    {
                        entry.mClashCooldown.commit(*strike.targetActorIdentity(), strike.physicsStep());
                        auto& heldCooldown
                            = heldLeftFist ? entry.mLeftFistCooldown : entry.mRightFistCooldown;
                        heldCooldown.commit(*strike.targetActorIdentity(), strike.physicsStep());
                        entry.mLastFistHitStep = strike.physicsStep();
                        entry.mLastFistHitTarget = *strike.targetActorIdentity();
                        if (heldFistSerial > 0)
                        {
                            entry.mFistPaidSerial[heldFistSide] = heldFistSerial;
                            entry.mFistPaidTarget[heldFistSide] = *strike.targetActorIdentity();
                        }
                        static const ESM::RefId shieldThud = ESM::RefId::stringRefId("Medium Armor Hit");
                        static const ESM::RefId fistKnock = ESM::RefId::stringRefId("Hand To Hand Hit");
                        MWBase::Environment::get().getSoundManager()->playSound3D(victim,
                            onShield ? shieldThud : fistKnock, onShield ? 0.9f : 0.65f,
                            onShield ? 0.9f : 0.85f);
                        JPH::Vec3 normal = strike.normal();
                        if (normal.LengthSq() > 1e-6f)
                            normal /= normal.Length();
                        const float approach = std::max(0.0f, strike.relativeNormalSpeed());
                        if (entry.mRagdoll && approach > 30.0f)
                            mPhysicsSystem.GetBodyInterface().AddImpulse(
                                JPH::BodyID(strike.weaponBodyIdentity()),
                                -normal
                                    * std::min(onShield ? 45.0f : 25.0f,
                                        approach * (onShield ? 0.14f : 0.08f)),
                                strike.point());
                        if (onShield && guardBlowsEnabled())
                        {
                            const float shieldCharge
                                = std::clamp(entry.mFistPower[heldFistSide], 0.0f, 1.0f);
                            const bool shieldJab = entry.mFistPlanner.activeIsJab(heldFistSide);
                            const bool shieldFinisher = entry.mFistPlanner.activeIsFinisher(heldFistSide);
                            const float defFatigue = victim.getClass().isActor()
                                ? RagdollCore::fatigueRatio(
                                    victim.getClass().getCreatureStats(victim).getFatigue().getCurrent(),
                                    victim.getClass().getCreatureStats(victim).getFatigue().getModified())
                                : 1.0f;
                            const bool windedShieldBreak = defFatigue <= 0.08f
                                && (approach >= 220.0f || shieldCharge >= 0.30f || shieldFinisher);
                            const float shieldMomentum = windedShieldBreak
                                ? std::max(approach * 2.0f, 750.0f)
                                : (defFatigue > 0.20f && shieldJab && shieldCharge < 0.25f)
                                    ? approach * 0.75f
                                    : approach * 1.25f;
                            if (windedShieldBreak)
                            {
                                breakParryGuard(victimEntry, 0.85f);
                                victimEntry.mWheel.openGuard(0.85f);
                                static const ESM::RefId breakSound = ESM::RefId::stringRefId("Heavy Armor Hit");
                                MWBase::Environment::get().getSoundManager()->playSound3D(
                                    victim, breakSound, 1.0f, 0.78f);
                                Log(Debug::Info) << "RAGDOLL_WINDED_GUARD_BREAK actor="
                                                 << victim.getCellRef().getRefId()
                                                 << " from=" << attacker.getCellRef().getRefId()
                                                 << " shield=1 fatigue=" << defFatigue
                                                 << " speed=" << approach;
                            }
                            applyGuardBlow(victimEntry, entry, strike.point(), normal, shieldMomentum,
                                true, windedShieldBreak, true, strike.physicsStep());
                        }
                        if (attacker != victim && victim.getClass().isActor()
                            && !victim.getClass().getCreatureStats(victim).isDead())
                            MWBase::Environment::get().getMechanicsManager()->actorAttacked(
                                victim, attacker);
                    }
                    if (!alreadyStoppedThisSwing && heldFistSerial > 0)
                    {
                        entry.mFistPaidSerial[heldFistSide] = heldFistSerial;
                        entry.mFistPaidTarget[heldFistSide] = *strike.targetActorIdentity();
                    }
                }
                if (mJoltStepSerial - entry.mHeldBlowLogged >= 60)
                {
                    entry.mHeldBlowLogged = mJoltStepSerial;
                    Log(Debug::Info) << "RAGDOLL_HELD_NOT_BODY attacker=" << attacker.getCellRef().getRefId()
                                     << " victim=" << victim.getCellRef().getRefId()
                                     << " on=" << (onWeapon ? "weapon" : "shield")
                                     << " speed=" << strike.damageSpeed();
                }
                return;
            }
        }
        // The player's parry window is the wider one.
        RagdollCore::PhysicalDefenseProfile victimProfile = defenseProfile;
        if (victim == MWMechanics::getPlayer())
            victimProfile.mParryWindowSteps = RagdollCore::sPlayerParryWindowSteps;
        auto defense = RagdollCore::classifyPhysicalDefense(defenseInput, victimProfile);
        entry.mLastPhysicalDefense = defense;
        entry.mLastWeaponRedirectImpulse = 0.0f;
        if (!defense.emitsOutcome())
            return;
        Log(Debug::Info) << "RAGDOLL_DEFENSE outcome=" << RagdollCore::physicalDefenseOutcomeName(defense.mOutcome)
                         << " guard=" << victimEntry.mGuardActive << " cover=" << guardCover
                         << " facing=" << guardFacingAlignment
                         << " damage_speed=" << strike.damageSpeed() << " relative_speed=" << strike.relativeSpeed()
                         << " ai=" << entry.mAiStrikeActive
                         << " body=" << strike.targetBodyIndex() << " at=" << [&] {
                                std::ostringstream o;
                                o << std::fixed << std::setprecision(1);
                                if (victimEntry.mTorsoBodyIndex)
                                    if (const auto chest = victimEntry.mRagdoll->getWorldBodyPosition(
                                            victimEntry.mCurrentPhysicsPose, *victimEntry.mTorsoBodyIndex))
                                    {
                                        const JPH::Vec3 d(strike.point() - *chest);
                                        o << d.GetX() << "," << d.GetY() << "," << d.GetZ();
                                    }
                                return o.str();
                            }();
        ++entry.mConsumedWeaponDefenseOutcomeCount;
        if (defense.mOutcome == RagdollCore::PhysicalDefenseOutcome::Block
            || defense.mOutcome == RagdollCore::PhysicalDefenseOutcome::Parry)
        {
            if (attacker != MWMechanics::getPlayer())
            {
                entry.finishAiStrikeTrack(RagdollCore::StrikeOutcome::Guarded);
                entry.mNpcLastStrikeGuarded = true;
                entry.mNpcLastGuardedAngle = entry.mAttackCutAngle;
                entry.mNpcLastGuardedAge = 0.0f;
            }
            if (defense.mOutcome == RagdollCore::PhysicalDefenseOutcome::Parry && victim != MWMechanics::getPlayer()
                && victimEntry.aiThreatRank() > 0.0f)
            {
                victimEntry.mAiSinceParryWon = 0.0f;
                victimEntry.beginParryStep(true);
            }
        }
        // The struck NPC learns (updateAiGuard): a blow taken, by the
        // attacker's wheel line.
        if (defense.mOutcome == RagdollCore::PhysicalDefenseOutcome::Hit && victim != MWMechanics::getPlayer())
        {
            victimEntry.mAiHitsTaken += 1.0f;
            if (entry.mHscActive)
            {
                const int line = static_cast<int>(std::lround(entry.mAttackCutAngle / (osg::PIf * 0.25f))) & 7;
                victimEntry.mAiLineHits[static_cast<std::size_t>(line)] += 1.0f;
            }
        }
        // A supported blade may injure from the victim's relative motion.
        // Unsupported weapons retain their legacy intent gate; bare fists
        // already passed permitsNativeAttackContact above.
        if (!unarmedStrike && !RagdollCore::bladeSurfaceProfile(strike.weaponRecordId())
            && !entry.mAiStrikeActive && !entry.mPlayerStrikeActive && !entry.mSwing.mSwinging
            && !entry.anyFistAttacking()
            && !entry.hasPhysicalFollowThrough())
            return;

        // Coarse surface inference from the held mesh. Blades keep
        // the generic longest-axis frame; the authored shape
        // profiles add the axe and hammer heads, whose striking
        // part is a distal block rather than the whole length.
        float contactLocalY = 0.0f;
        float contactEdge = 0.0f;
        float contactFlat = 0.0f;
        float contactBluntScale = 1.0f;
        bool contactOnBlade = true;
        const auto shape = RagdollCore::weaponShapeProfile(strike.weaponRecordId());
        if (!unarmedStrike && !RagdollCore::bladeSurfaceProfile(strike.weaponRecordId())
            && entry.mWeapon && entry.mWeapon->mAttached
            && (entry.mWeapon->mUsesBladeSurface || entry.mWeapon->mHeavyAxeOrHammer || shape)
            && entry.mWeapon->mWeaponBody < entry.mRagdoll->getBodyCount())
        {
            const JPH::Vec3 strikeAxis = shape ? shape->mStrikeAxis : entry.mWeapon->mBladeAxis;
            const JPH::Vec3 edgeAxis = shape ? shape->mEdgeAxis : entry.mWeapon->mEdgeAxis;
            const JPH::Vec3 flatAxis
                = shape ? strikeAxis.Cross(edgeAxis).Normalized() : entry.mWeapon->mFlatAxis;
            JPH::BodyInterface& contactBodies = mPhysicsSystem.GetBodyInterface();
            const JPH::BodyID weaponId
                = entry.mRagdoll->getBodyId(entry.mWeapon->mWeaponBody);
            const JPH::RVec3 weaponCenter = contactBodies.GetCenterOfMassPosition(weaponId);
            const JPH::Quat weaponRotation = contactBodies.GetRotation(weaponId);
            const JPH::Vec3 contactLocal
                = weaponRotation.Conjugated() * JPH::Vec3(strike.point() - weaponCenter);
            JPH::Vec3 contactNormal = weaponRotation.Conjugated() * strike.normal();
            if (contactNormal.LengthSq() > 1e-8f)
                contactNormal = contactNormal.Normalized();
            contactLocalY = contactLocal.Dot(strikeAxis);
            contactEdge = std::abs(contactNormal.Dot(edgeAxis));
            contactFlat = std::abs(contactNormal.Dot(flatAxis));
            // Forward of the strike start the contact is blade or
            // head; behind it (haft, guard, butt) only smacks. A
            // thrust or heavy blunt head does not care how the shaft
            // is rolled, and a flat slap still bruises.
            const float handToContact
                = contactLocalY + entry.mWeapon->mCenterFromHand.Dot(entry.mWeapon->mBladeAxis);
            const float strikeStart = shape ? shape->mStrikeStart : entry.mWeapon->mWoundProfile.mStrikeStart;
            contactOnBlade = handToContact > strikeStart * entry.mWeapon->tipDistanceFromHand();
            const bool bluntHead = entry.mWeapon->mWoundProfile.mClass == RagdollCore::WoundClass::Blunt;
            if (!contactOnBlade)
                contactBluntScale = 0.5f;
            else if (bluntHead || std::abs(contactNormal.Dot(strikeAxis)) > 0.7f)
                contactBluntScale = 1.0f; // hammer head, stab, or head-first
            else if (contactEdge >= contactFlat)
                contactBluntScale = 1.0f; // edge cuts
            else
                contactBluntScale = 0.5f; // flat smack
        }
        const float effectiveDamageScale = defense.mDamageScale * contactBluntScale;

        if (defense.mRedirectScale > 0.0f && entry.mWeapon && entry.mWeapon->mAttached)
        {
            JPH::Vec3 normal = strike.normal();
            if (normal.LengthSq() > 1e-6f)
                normal /= normal.Length();
            JPH::Vec3 right = defenderForward.Cross(JPH::Vec3::sAxisZ());
            if (right.LengthSq() <= 1e-6f)
                right = JPH::Vec3::sAxisX();
            else
                right /= right.Length();
            const float side = contactOffset.Dot(right) < 0.0f ? -1.0f : 1.0f;
            const JPH::Vec3 outward = side * right;
            JPH::Vec3 redirectDirection
                = defense.mOutcome == RagdollCore::PhysicalDefenseOutcome::Parry
                ? outward * 0.8f - normal * 0.2f
                : outward * 0.2f - normal * 0.8f;
            if (redirectDirection.LengthSq() > 1e-6f)
                redirectDirection /= redirectDirection.Length();
            const float redirectImpulse = std::clamp(strike.effectiveMass()
                * strike.relativeNormalSpeed() * defense.mRedirectScale, 0.0f, 40.0f);
            if (redirectImpulse > 0.0f)
            {
                mPhysicsSystem.GetBodyInterface().AddImpulse(
                    entry.mRagdoll->getBodyId(entry.mWeapon->mWeaponBody),
                    redirectDirection * redirectImpulse, strike.point());
                entry.mLastWeaponRedirectImpulse = redirectImpulse;
            }
        }
        // WPN-07: one blow may keep touching for many steps and
        // several bodies. Once a target has counted a hit, hold the
        // RPG transaction (damage, condition, skill, reaction and
        // hit feedback) for the cooldown window. Bare fists use
        // independent per-hand cooldowns (0.22 s + 4-step cross-hand
        // guard) so fast 1-2 jab-cross combos connect every blow.
        const bool isLeftFist = unarmedStrike && entry.mLeftArm && entry.mRagdoll
            && entry.mRagdoll->getBodyId(entry.mLeftArm->mHand).GetIndexAndSequenceNumber()
                == strike.weaponBodyIdentity();
        const std::size_t fistSide = isLeftFist ? 0u : 1u;
        const std::uint64_t fistSerial = unarmedStrike ? entry.mFistSwingSerial[fistSide] : 0u;
        const bool fistNotSwinging = unarmedStrike && entry.bareFistPlannerActive()
            && (fistSerial == 0 || !entry.fistHandOpenForSweep(fistSide));
        const bool fistAlreadyPaidThisSwing = unarmedStrike && fistSerial > 0
            && entry.mFistPaidSerial[fistSide] == fistSerial
            && entry.mFistPaidTarget[fistSide] == *strike.targetActorIdentity();
        auto& activeStrikeCooldown = unarmedStrike
            ? (isLeftFist ? entry.mLeftFistCooldown : entry.mRightFistCooldown)
            : entry.mStrikeCooldown;
        const bool fistCrossBounce = unarmedStrike
            && entry.mLastFistHitTarget == *strike.targetActorIdentity()
            && strike.physicsStep() >= entry.mLastFistHitStep
            && strike.physicsStep() - entry.mLastFistHitStep < 4;
        if (!activeStrikeCooldown.allows(*strike.targetActorIdentity(), strike.physicsStep())
            || fistNotSwinging || fistCrossBounce || fistAlreadyPaidThisSwing)
        {
            ++entry.mConsumedWeaponCooldownSuppressedCount;
            return;
        }
        // Resolve target anatomical region before unified bare-hand
        // defense so low body punches cleanly bypass a high forearm shell.
        RagdollCore::AnatomicalRegion targetRegion = strike.region();
        if (targetRegion == RagdollCore::AnatomicalRegion::Unknown
            && strike.targetBodyIndex() != RagdollCore::WeaponContactEvent::sInvalidBodyIndex)
        {
            if (const RagdollCore::RagdollProfile* targetProfile = victimEntry.mRuntimeProfile
                    ? victimEntry.mRuntimeProfile.get()
                    : mPassiveRagdollProfile.get())
            {
                if (strike.targetBodyIndex() < targetProfile->mBodies.size())
                    targetRegion = RagdollCore::regionForBodyName(
                        targetProfile->mBodies[strike.targetBodyIndex()].mName);
            }
        }

        const float fistCharge
            = unarmedStrike ? std::clamp(entry.mFistPower[fistSide], 0.0f, 1.0f) : 0.0f;
        const bool fistIsJab = unarmedStrike && entry.mFistPlanner.activeIsJab(fistSide);
        const bool fistFinisher = unarmedStrike && entry.mFistPlanner.activeIsFinisher(fistSide);
        const bool fistJabFollowUp = unarmedStrike && entry.mFistPlanner.activeIsJabFollowUp(fistSide);
        const bool fistBodyPunch
            = unarmedStrike && entry.mFistPlanner.activeKind(fistSide) == RagdollCore::PunchKind::Body;

        // Unified bare-hand defense (replaces overlapping PalmParry +
        // evaluateH2hGuardDefense): timed deflect, held forearm shell
        // with arm strain / guard-break, body-shot bypass, and blade softening.
        RagdollCore::BareHandDefenseResult bareDef;
        if (victimEntry.mGuardActive && !victimEntry.mShield
            && victimEntry.canBareHandGuard())
        {
            BareHandDefenseQuery q;
            q.mIncomingUnarmed = unarmedStrike;
            q.mIncomingBodyShot = fistBodyPunch
                || targetRegion == RagdollCore::AnatomicalRegion::Abdomen
                || targetRegion == RagdollCore::AnatomicalRegion::Pelvis
                || RagdollCore::regionIsLeg(targetRegion);
            q.mIncomingHeavy = unarmedStrike
                ? (fistCharge >= 0.45f || fistFinisher)
                : (entry.mWeapon && entry.mWeapon->mTwoHanded);
            q.mIncomingSpeed = std::max(strike.damageSpeed(), strike.relativeNormalSpeed());
            q.mPalmOutcome = palm.mOutcome;
            q.mPalmDamageScale = palm.mDamageScale;
            q.mPalmKnock = palm.mKnock;
            q.mPalmOpen = palm.mOpen;
            if (entry.mWeapon)
            {
                q.mWeaponWeight = entry.mWeapon->mItemWeight;
                q.mTwoHanded = entry.mWeapon->mTwoHanded;
            }
            q.mContactPoint = Misc::Convert::toOsg(strike.point());
            const JPH::Vec3 right
                = defenderForward.Cross(JPH::Vec3::sAxisZ()).NormalizedOr(JPH::Vec3::sAxisX());
            const JPH::Vec3 outward = (contactOffset.Dot(right) < 0.0f ? -1.0f : 1.0f) * right;
            const JPH::Vec3 aside = (outward * 0.78f + JPH::Vec3(0.0f, 0.0f, 0.22f)).NormalizedOr(outward);
            q.mPushAsideDir = Misc::Convert::toOsg(aside);
            q.mPhysicsStep = strike.physicsStep();
            bareDef = evaluateBareHandDefense(victim, attacker, q);

            if (bareDef.mHandled && bareDef.mBlockedCleanly && bareDef.mDamageScale <= 0.0f)
            {
                if (attacker != MWMechanics::getPlayer())
                    entry.finishAiStrikeTrack(RagdollCore::StrikeOutcome::Guarded);
                activeStrikeCooldown.commit(*strike.targetActorIdentity(), strike.physicsStep());
                if (unarmedStrike)
                {
                    entry.mLastFistHitStep = strike.physicsStep();
                    entry.mLastFistHitTarget = *strike.targetActorIdentity();
                    if (fistSerial > 0)
                    {
                        entry.mFistPaidSerial[fistSide] = fistSerial;
                        entry.mFistPaidTarget[fistSide] = *strike.targetActorIdentity();
                        entry.logFistMet(fistSide, fistSerial, RagdollCore::FistMetKind::Guard, victim);
                    }
                }
                if (attacker != victim && victim.getClass().isActor()
                    && !victim.getClass().getCreatureStats(victim).isDead())
                    MWBase::Environment::get().getMechanicsManager()->actorAttacked(victim, attacker);
                return;
            }
        }
        if (defense.mOutcome == RagdollCore::PhysicalDefenseOutcome::Hit && attacker != MWMechanics::getPlayer())
        {
            entry.finishAiStrikeTrack(RagdollCore::StrikeOutcome::Touched);
            entry.mNpcLastStrikeGuarded = false;
        }
        // Alpha 1.0 skill parity: vanilla's hit roll, once per blow
        // per target. A failed roll is a glancing blow - the
        // contact stays physical (bounce, defense), nothing is paid,
        // and the blow's gate is armed so its other contacts do not
        // roll again. OPENMW_RAGDOLL_HIT_ROLL=1 (0 = off).
        // On (user: "softened roll"): duels 75 of 109 rolls bit.
        static const auto hitRoll_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HIT_ROLL");
            return !(text && std::atoi(text) == 0);
        });
        static const auto& hitRoll = hitRoll_tuned.get();
        // A failed roll still lands as a glancing blow paying this
        // share (build 61 bookmark 11: "enemy hits won't connect" -
        // the duel daedra's blade reached the player and its 35%
        // roll failed, so a visible contact paid nothing).
        // OPENMW_RAGDOLL_GLANCE_SHARE (0 = a failed roll pays nothing).
        static const auto glanceShare_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_GLANCE_SHARE");
            return text ? std::clamp(static_cast<float>(std::atof(text)), 0.0f, 1.0f) : 0.0f;
        });
        static const auto& glanceShare = glanceShare_tuned.get();
        float glanceScale = 1.0f;
        bool rollMissed = false;
        if (hitRoll)
        {
            float chance = 100.0f;
            const bool bites = MWMechanics::rollPhysicalHit(
                attacker, victim, unarmedStrike ? MWWorld::Ptr() : *equipped, &chance);
            static const auto rollTrace_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_DAMAGE_TRACE") != nullptr; });
            static const auto& rollTrace = rollTrace_tuned.get();
            if (rollTrace)
                Log(Debug::Info) << "RAGDOLL_HIT_ROLL attacker=" << attacker.getCellRef().getRefId()
                                 << " victim=" << victim.getCellRef().getRefId() << " chance=" << chance
                                 << " bites=" << bites;
            if (!bites)
            {
                ++entry.mGlancingBlows;
                if (glanceShare <= 0.0f)
                {
                    activeStrikeCooldown.commit(*strike.targetActorIdentity(), strike.physicsStep());
                    if (unarmedStrike && fistSerial > 0)
                    {
                        entry.mFistPaidSerial[fistSide] = fistSerial;
                        entry.mFistPaidTarget[fistSide] = *strike.targetActorIdentity();
                        const bool guarded = defense.mOutcome == RagdollCore::PhysicalDefenseOutcome::Block
                            || defense.mOutcome == RagdollCore::PhysicalDefenseOutcome::Parry;
                        entry.logFistMet(fistSide, fistSerial,
                            guarded ? RagdollCore::FistMetKind::Guard : RagdollCore::FistMetKind::Body, victim);
                    }
                    return;
                }
                // Only body contacts turn into a glance on a failed roll; a
                // genuine weapon/shield block or parry keeps its clash sound.
                if (defense.mOutcome == RagdollCore::PhysicalDefenseOutcome::Hit)
                {
                    rollMissed = true;
                    glanceScale = glanceShare;
                }
            }
        }
        // DMG-04: measured contacts pay their share of one blow (the
        // regional split of an impact, or a cut installment); the
        // legacy fraction stays a plain multiplier on the blow.
        const MWMechanics::PhysicalBlowShare blowShare = strike.hasMeasuredWork()
            ? MWMechanics::PhysicalBlowShare{ strike.damageShare(), strike.damageIsCut() }
            : MWMechanics::PhysicalBlowShare{};
        const float measuredWorkFraction = strike.hasMeasuredWork() ? strike.damageFraction() : -1.0f;
        const float regionImpact = regionDamageScale(targetRegion)
            * (strike.hasMeasuredWork() ? 1.0f : strike.damageFraction());
        const float regionReaction = regionReactionScale(targetRegion);
        const bool localizedWound = strike.wound().mKind != RagdollCore::WoundKind::None
            && targetRegion != RagdollCore::AnatomicalRegion::Unknown;
        // Every blow on a known body part is a hit receipt: the
        // reaction layer, limb damage and the local flinch read it.
        // Only blades with a surface profile have a wound kind (cut,
        // stab, bruise mark); the others (claymore, glass, daedric...)
        // used to get no receipt at all - 0 reactions in 70 blows on
        // hub opponents (play 2026-10-01). OPENMW_RAGDOLL_RECEIPT_ALL=0
        // = wound-kind blows only.
        static const auto receiptAll_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_RECEIPT_ALL");
            return !(text && std::atoi(text) == 0);
        });
        static const auto& receiptAll = receiptAll_tuned.get();
        const bool receipted = localizedWound
            || (receiptAll && targetRegion != RagdollCore::AnatomicalRegion::Unknown);
        static std::uint64_t nextPhysicalHitId = 0;
        const std::uint64_t physicalHitId = receipted ? ++nextPhysicalHitId : 0;
        if (receipted)
        {
            auto& pending = victimEntry.mPendingWounds;
            while (pending.size() >= 32)
                pending.erase(pending.begin());
            PassiveRagdollEntry::PendingWound pendingWound{ strike };
            pendingWound.mGlancingMiss = rollMissed;
            pending.emplace(physicalHitId, std::move(pendingWound));
        }
        // A bruise from an edged weapon is its flat or hilt (half
        // the blow); from a hammer, mace or staff the head is full
        // power while heavy 2H hammer hafts keep their 0.5x smack.
        // For spears, don't double-penalize deliberate sweeps (which
        // already use Morrowind's low Slash band); only a shaft hit
        // during a thrust pays the mid-shaft scale.
        const bool bluntWeapon = entry.mWeapon
            && entry.mWeapon->mWoundProfile.mClass == RagdollCore::WoundClass::Blunt;
        const bool isSpearWeapon = !unarmedStrike && entry.mWeapon
            && entry.mWeapon->mWoundProfile.mClass == RagdollCore::WoundClass::Spear;
        const bool isStaffWeapon = !unarmedStrike && !equipped->isEmpty()
            && equipped->getType() == ESM::Weapon::sRecordId
            && equipped->get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::BluntTwoWide;
        const bool isWarhammerWeapon = !unarmedStrike && !equipped->isEmpty()
            && equipped->getType() == ESM::Weapon::sRecordId
            && equipped->get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::BluntTwoClose;
        const bool spearThrustLine = isSpearWeapon
            && (entry.mPlayerAttackType == "thrust" || entry.mAnimationAttack.mAttackType == "thrust");
        if (localizedWound && !unarmedStrike && !bluntWeapon)
        {
            if (isSpearWeapon)
                contactBluntScale
                    = (strike.wound().mKind == RagdollCore::WoundKind::Bruise && spearThrustLine) ? 0.55f : 1.0f;
            else
                contactBluntScale = strike.wound().mKind == RagdollCore::WoundKind::Bruise ? 0.5f : 1.0f;
        }
        // GRIP-05 murder-stroke: the hilt and pommel are the hammer's
        // head, the whole blow (its wound profile is blunt already).
        const bool murderStroke = entry.murderStrokeGrip() && entry.mMurder.has_value();
        if (murderStroke)
            contactBluntScale = 1.0f;
        // RXN-02 M7: what the contact did - glance, bite, stop or
        // cleave - from its speeds, edge, carried mass and the
        // armour at the struck slot (no dice). A glance pays a
        // share; the outcome also sets the blade's response below.
        // OPENMW_RAGDOLL_CONTACT_OUTCOME=1 (0 = off).
        static const auto contactOutcomes_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CONTACT_OUTCOME");
            return text && std::atoi(text) != 0;
        });
        static const auto& contactOutcomes = contactOutcomes_tuned.get();
        // The mass the blow carries (kg): the weapon's - and under
        // K2_BLOW_PRESS the attacker's body riding with it, by how much
        // of the blade's closing speed is the body moving along the blow
        // (a jumping chop, a step into the cut).
        // K2_PUNCH_MASS: a punch carries the arm behind the fist, by
        // control (RagdollCore::punchCarriedMass; mass 0 = the fist's 1 kg).
        // Earned counter-punch triggers strictly on timed RMB palm-deflect or
        // Alt slip-dodge counter windows; catching an enemy mid-Wind or mid-Cut
        // (never during Recover!) grants a modest intercept bonus instead of a
        // free 1.45x + KO counter on every exchange.
        const auto& h2hCfg = RagdollCore::activeKineticCombatConfig();
        const bool victimHscSwinging = victimEntry.mHscActive
            && (victimEntry.mAttackStage == PassiveRagdollEntry::AttackStage::Wind
                || victimEntry.mAttackStage == PassiveRagdollEntry::AttackStage::Cut);
        const bool victimVanillaSwinging = !victimEntry.mHscActive
            && victim.getClass().getCreatureStats(victim).getAttackingOrSpell();
        const bool victimActiveSwing = victim.getClass().isActor()
            && (victimHscSwinging || victimVanillaSwinging || victimEntry.anyFistAttacking());
        const bool fistCounter = unarmedStrike && consumeH2hCounterBonus(attacker);
        const bool fistIntercept = unarmedStrike && !fistCounter && victimActiveSwing;
        const bool fistLightJab
            = unarmedStrike && fistIsJab && fistCharge < 0.20f && !fistCounter && !fistFinisher;
        const bool fistRapidNormal = unarmedStrike && !fistLightJab && fistCharge < 0.25f
            && !fistCounter && !fistFinisher && !fistJabFollowUp;
        const float fistMassFactor = fistLightJab ? 0.78f
            : fistRapidNormal ? 0.95f
                              : (1.0f + 0.45f * fistCharge + (fistFinisher ? 0.22f : 0.0f)
                                  + (fistCounter ? 0.32f : 0.0f) + (fistJabFollowUp ? 0.14f : 0.0f));
        float weaponCarriedMass = std::clamp((entry.mWeapon ? entry.mWeapon->mItemWeight : 0.0f) * 0.08f, 0.4f, 4.0f);
        if (isStaffWeapon)
            weaponCarriedMass = std::max(weaponCarriedMass, 1.45f);
        else if (isWarhammerWeapon)
            weaponCarriedMass = std::min(weaponCarriedMass, 3.2f);
        float blowMass = unarmedStrike
            ? RagdollCore::punchCarriedMass(1.0f, entry.mSwingStats.mControl, k2PunchMass())
                * RagdollCore::unarmedStanceProfile(entry.unarmedStance()).mMassScale * fistMassFactor
            : weaponCarriedMass;
        if (unarmedStrike)
            Log(Debug::Info) << "RAGDOLL_PUNCH_MASS attacker=" << attacker.getCellRef().getRefId()
                             << " victim=" << victim.getCellRef().getRefId()
                             << " control=" << entry.mSwingStats.mControl << " mass=" << blowMass
                             << " vn=" << strike.relativeNormalSpeed();
        if ((!unarmedStrike || k2PunchMass().mPress) && k2BlowPress().mOn && k2BlowPress().mBodyShare > 0.0f && entry.mRagdoll)
        {
            RagdollCore::RagdollMomentum momentum;
            JPH::Vec3 along = strike.normal();
            if (along.LengthSq() > 1e-6f && entry.mRagdoll->captureMomentum(momentum)
                && momentum.mTotalMass > 0.0f)
            {
                along /= along.Length();
                const float bodyAlong = (momentum.mLinearMomentum / momentum.mTotalMass).Dot(along);
                const float riding = RagdollCore::pressCarriedMass(blowMass, momentum.mTotalMass, bodyAlong,
                    std::max(strike.relativeNormalSpeed(), strike.damageSpeed()), k2BlowPress());
                if (riding > blowMass + 0.25f)
                    Log(Debug::Info) << "RAGDOLL_K2_BLOW_PRESS attacker=" << attacker.getCellRef().getRefId()
                                     << " weapon_mass=" << blowMass << " carried=" << riding
                                     << " body_along=" << bodyAlong << " approach="
                                     << strike.relativeNormalSpeed();
                blowMass = riding;
            }
        }
        // Plunging jump-attack bonus: falling momentum drives extra
        // body weight behind the strike, amplifies damage/knockback,
        // adds a meaty hit-stop crunch, and arms heroic landing absorption.
        const float plungeBonus = entry.plungeAttackBonus();
        if (plungeBonus > 0.05f)
        {
            blowMass *= (1.0f + 1.25f * plungeBonus);
            entry.notePlungeStrike();
        }
        std::optional<RagdollCore::BodyContactResult> bodyOutcome;
        if (rollMissed)
        {
            JPH::Vec3 contactNormal = strike.normal();
            if (contactNormal.LengthSq() > 1e-6f)
                contactNormal /= contactNormal.Length();
            const JPH::Vec3 relative = strike.wound().mRelativeVelocity;
            const float vt = (relative - contactNormal * relative.Dot(contactNormal)).Length();
            bodyOutcome = RagdollCore::makeMissedRollGlance(glanceScale, vt);
            Log(Debug::Info) << "RAGDOLL_CONTACT_OUTCOME attacker=" << attacker.getCellRef().getRefId()
                             << " victim=" << victim.getCellRef().getRefId()
                             << " region=" << RagdollCore::regionName(targetRegion)
                             << " outcome=glance reason=missed_roll scale=" << bodyOutcome->mDamageScale
                             << " vt=" << vt;
        }
        else if (contactOutcomes && defense.mOutcome == RagdollCore::PhysicalDefenseOutcome::Hit)
        {
            RagdollCore::BodyContactInput input;
            const bool bluntSkill = !unarmedStrike
                && equipped->getClass().getEquipmentSkill(*equipped) == ESM::Skill::BluntWeapon;
            input.mKind = unarmedStrike ? RagdollCore::BlowKind::Fist
                : murderStroke ? RagdollCore::BlowKind::Blunt
                : strike.wound().mKind == RagdollCore::WoundKind::Puncture ? RagdollCore::BlowKind::Point
                : bluntSkill ? RagdollCore::BlowKind::Blunt
                             : RagdollCore::BlowKind::Edge;
            JPH::Vec3 contactNormal = strike.normal();
            if (contactNormal.LengthSq() > 1e-6f)
                contactNormal /= contactNormal.Length();
            const JPH::Vec3 relative = strike.wound().mRelativeVelocity;
            // The effective speed (a slice's sliding share, a measured
            // cut's speed) drives the energy; a slice is not shallow.
            input.mNormalSpeed = std::max(0.0f, std::max(strike.relativeNormalSpeed(), strike.damageSpeed()));
            input.mTangentSpeed = strike.isSlice()
                ? 0.0f : (relative - contactNormal * relative.Dot(contactNormal)).Length();
            // The flat (a bruise from an edged weapon) meets the body square-on.
            input.mEdgeAlignment = strike.wound().mKind == RagdollCore::WoundKind::Bruise ? 0.2f : 1.0f;
            input.mEffectiveMass = blowMass;
            input.mHardness = armorHardnessAt(victim, targetRegion);
            // GRIP-05: a half-sword point is aimed at the gaps, so it
            // meets the armour at `armour share` of its hardness.
            if (input.mKind == RagdollCore::BlowKind::Point && entry.halfSwordGrip())
                input.mHardness *= PassiveRagdollEntry::gripHalfSettings()[3];
            input.mSoftPart = RagdollCore::regionIsArm(targetRegion) || RagdollCore::regionIsLeg(targetRegion)
                || targetRegion == RagdollCore::AnatomicalRegion::Neck;
            input.mAllowObliquePointOnSoft = (input.mKind == RagdollCore::BlowKind::Point);
            if (isStaffWeapon)
                input.mShallowRatioOverride = 0.24f;
            RagdollCore::BodyContactSettings contactSettings;
            contactSettings.mEdgeStick = PassiveRagdollEntry::k2EdgeBite()[1];
            bodyOutcome = RagdollCore::classifyBodyContact(input, contactSettings);
            Log(Debug::Info) << "RAGDOLL_CONTACT_OUTCOME attacker=" << attacker.getCellRef().getRefId()
                             << " victim=" << victim.getCellRef().getRefId()
                             << " region=" << RagdollCore::regionName(targetRegion)
                             << " outcome=" << RagdollCore::bodyContactOutcomeName(bodyOutcome->mOutcome)
                             << " energy=" << bodyOutcome->mEnergy << " cut=" << bodyOutcome->mCutEnergy
                             << " vn=" << input.mNormalSpeed << " vt=" << input.mTangentSpeed
                             << " hardness=" << input.mHardness << " hold=" << bodyOutcome->mHoldTime;
        }
        // A failed hit roll pays glanceShare (~0.30) cleanly without the
        // partial-pay floor or double-scaling; a normal contact glance pays
        // partialPaySettings()[1] with the partialPaySettings()[2] floor.
        const float baseDamageScale = (localizedWound ? defense.mDamageScale * contactBluntScale
                                                      : effectiveDamageScale)
            * (murderStroke ? PassiveRagdollEntry::gripMurderSettings()[3] : 1.0f)
            * (plungeBonus > 0.05f ? (1.0f + 0.60f * plungeBonus) : 1.0f);
        // (not what a palm turned: FIST-08, a deflected cut paid the floor, 15 a blow)
        const bool applyPartialFloor = defense.mOutcome == RagdollCore::PhysicalDefenseOutcome::Hit
            && bareDef.mOutcome != RagdollCore::BareHandDefenseOutcome::TimedDeflect;
        float woundDamageScale = RagdollCore::resolveBodyContactDamageScale(baseDamageScale, glanceScale, rollMissed,
            bodyOutcome ? std::optional(bodyOutcome->mOutcome) : std::nullopt,
            bodyOutcome ? bodyOutcome->mDamageScale : 1.0f, partialPaySettings()[1], partialPaySettings()[2],
            applyPartialFloor);
        if (unarmedStrike)
        {
            if (fistCounter)
                woundDamageScale *= h2hCfg.mFistCounterDamageMult;
            else if (fistIntercept)
                woundDamageScale *= 1.14f;
            if (fistJabFollowUp)
                woundDamageScale *= 1.10f;
            const bool victimStanding = !victim.getClass().isActor()
                || (!victim.getClass().getCreatureStats(victim).getKnockedDown()
                    && victim.getClass().getCreatureStats(victim).getMagicEffects()
                            .getOrDefault(ESM::MagicEffect::Paralyze)
                            .getMagnitude()
                        <= 0.0f);
            const float baseReg = std::max(0.1f, regionDamageScale(targetRegion));
            if (victimStanding)
            {
                if (isLimbRegion(targetRegion))
                {
                    // Standing arm/leg hits drain fatigue at an exact 0.30x
                    // (clean head & body shots remain the decisive targets).
                    woundDamageScale *= 0.30f / baseReg;
                }
                else
                {
                    // Normalize out generic weapon regionDamageScale so headshots
                    // don't double-multiply, and apply realistic armor/helmet
                    // padding against bare-knuckle fatigue drain.
                    float h2hRegion = 0.95f;
                    if (targetRegion == RagdollCore::AnatomicalRegion::Head
                        || targetRegion == RagdollCore::AnatomicalRegion::Neck)
                        h2hRegion = 1.20f;
                    else if (fistBodyPunch || targetRegion == RagdollCore::AnatomicalRegion::Abdomen)
                        h2hRegion = 1.08f;
                    const float fatigueArmorPad
                        = std::clamp(1.0f - 0.38f * armorHardnessAt(victim, targetRegion), 0.62f, 1.0f);
                    woundDamageScale *= (h2hRegion / baseReg) * fatigueArmorPad;
                }
            }
            else if (targetRegion == RagdollCore::AnatomicalRegion::Head
                || targetRegion == RagdollCore::AnatomicalRegion::Neck)
                woundDamageScale *= 1.20f / baseReg;
            else if (fistBodyPunch || targetRegion == RagdollCore::AnatomicalRegion::Abdomen)
                woundDamageScale *= 1.08f / baseReg;
        }
        MWMechanics::PhysicalBlowShare guardedBlowShare = blowShare;
        if (bareDef.mHandled)
        {
            woundDamageScale *= bareDef.mDamageScale;
            guardedBlowShare.mShare *= bareDef.mImpulseScale;
        }
        const auto contactPhase = entry.contactAttackPhase();
        const bool nativeRelease = contactPhase == MWMechanics::RagdollAttackPhase::Release
            || contactPhase == MWMechanics::RagdollAttackPhase::FollowThrough;
        const std::string& wheelAttackType = (attacker == MWMechanics::getPlayer() && !entry.mPlayerAttackType.empty())
            ? entry.mPlayerAttackType
            : entry.mAnimationAttack.mAttackType;
        const auto attackTypeCode = [](const std::string& name) -> int {
            if (name == "thrust")
                return ESM::Weapon::AT_Thrust;
            if (name == "chop")
                return ESM::Weapon::AT_Chop;
            if (name == "slash")
                return ESM::Weapon::AT_Slash;
            return -1;
        };
        int woundAttackType = -1;
        if (!unarmedStrike)
        {
            if (nativeRelease)
                woundAttackType = (entry.mAnimationAttack.mAttackType == "thrust" ? ESM::Weapon::AT_Thrust
                    : entry.mAnimationAttack.mAttackType == "slash" ? ESM::Weapon::AT_Slash
                                                                         : ESM::Weapon::AT_Chop);
            else if (localizedWound)
            {
                if (strike.wound().mKind == RagdollCore::WoundKind::Puncture || spearThrustLine)
                    woundAttackType = ESM::Weapon::AT_Thrust;
                else if (const int wheelCode = attackTypeCode(wheelAttackType); wheelCode >= 0)
                    woundAttackType = wheelCode;
                else
                    woundAttackType = ESM::Weapon::AT_Slash;
            }
        }
        const float fistStrengthCap = !unarmedStrike ? 1.0f
            : (fistCounter || fistFinisher) ? 1.0f
            : fistLightJab ? 0.34f
            : fistRapidNormal ? 0.54f
            : std::clamp(std::max(0.42f + 0.58f * fistCharge, fistJabFollowUp ? 0.72f : 0.0f), 0.42f, 1.0f);
        const float fistStrengthFloor = unarmedStrike
            ? std::clamp(std::max(entry.fistStrikeStrength(strike.weaponBodyIdentity()),
                             fistCounter ? 0.75f : 0.0f),
                0.0f, fistStrengthCap)
            : 0.0f;
        const float preHitFatigue = victim.getClass().isActor()
            ? victim.getClass().getCreatureStats(victim).getFatigue().getCurrent()
            : 0.0f;
        const auto damage = unarmedStrike
            ? MWMechanics::applyPhysicalHandStrike(attacker, victim,
                Misc::Convert::toOsg(strike.point()), strike.damageSpeed(), woundDamageScale,
                defense.mOutcome, regionImpact, physicalHitId, guardedBlowShare, fistStrengthFloor,
                fistStrengthCap, rollMissed)
            : MWMechanics::applyPhysicalWeaponStrike(attacker, victim, *equipped,
                Misc::Convert::toOsg(strike.point()), strike.damageSpeed(), woundDamageScale,
                defense.mOutcome, regionImpact, physicalHitId, woundAttackType, guardedBlowShare,
                nativeRelease ? std::optional(entry.mAnimationAttack.mStrength) : std::nullopt, rollMissed);
        if (!damage)
        {
            victimEntry.mPendingWounds.erase(physicalHitId);
#ifdef OPENMW_RAGDOLL_DEV_API
            if (RagdollCore::tuningText("OPENMW_RAGDOLL_AI_STRIKE_TRACE"))
            {
                static unsigned noDamageRows = 0;
                if (noDamageRows < 200)
                {
                    ++noDamageRows;
                    Log(Debug::Info) << "RAGDOLL_PHYSICAL_STRIKE attacker="
                        << attacker.getCellRef().getRefId() << " victim="
                        << victim.getCellRef().getRefId() << " applied=0";
                }
            }
#endif
            return;
        }
        // Winded/Rocked HP bleed-through & Power-Blow clean physical KO:
        //   - Normal punches drain standing foes down to 0 fatigue ("Winded/Rocked")
        //     without forcing an awkward auto-KO fall; once winded, every clean punch
        //     bleeds direct HP so you can box them down on their feet.
        //   - Power Blows (Aim Wheel charged punch, counter, jab-setup power follow-up,
        //     finisher, hard non-jab headshot, or crushing weapon blow) against a winded
        //     foe trigger an instant, clean physical ragdoll KO along the blow direction!
        if (!damage->mBlocked && damage->mFinalDamage > 0.0f && victim.getClass().isActor())
        {
            MWMechanics::CreatureStats& vStats = victim.getClass().getCreatureStats(victim);
            const bool playerGodMode = victim == MWMechanics::getPlayer()
                && MWBase::Environment::get().getWorld()->getGodModeState();
            const float maxFat = std::max(1.0f, vStats.getFatigue().getModified());
            const float predictedPostFat
                = unarmedStrike ? (preHitFatigue - damage->mFinalDamage) : preHitFatigue;
            const bool wasWinded = preHitFatigue <= std::max(8.0f, maxFat * 0.08f);
            const bool nowWinded = predictedPostFat <= std::max(4.0f, maxFat * 0.06f);

            if (unarmedStrike)
            {
                const bool isWerewolfAttacker = attacker.getClass().isNpc()
                    && attacker.getClass().getNpcStats(attacker).isWerewolf();
                const bool alreadyHealthBlow
                    = vStats.isParalyzed() || vStats.getKnockedDown() || isWerewolfAttacker;
                if (!alreadyHealthBlow && !playerGodMode && !vStats.isDead())
                {
                    const bool wasDeadBeforeBleed = vStats.isDead();
                    const float h2hSkill01 = attacker.getClass().isActor()
                        ? std::clamp(
                            attacker.getClass().getSkill(attacker, ESM::Skill::HandToHand) / 100.0f,
                            0.0f, 1.0f)
                        : 0.35f;
                    const bool beastClaws
                        = RagdollCore::unarmedStanceProfile(entry.unarmedStance()).mClawSlashes;
                    const float armorAtRegion = armorHardnessAt(victim, targetRegion);
                    const float armorMitigation = std::clamp(
                        1.0f - (beastClaws ? 0.55f : (nowWinded ? 0.58f : 0.80f)) * armorAtRegion,
                        nowWinded ? 0.25f : 0.12f, 1.0f);
                    const float baseShare = nowWinded
                        ? (beastClaws ? (0.38f + 0.12f * h2hSkill01) : (0.28f + 0.10f * h2hSkill01))
                        : (beastClaws ? (0.12f + 0.06f * h2hSkill01) : (0.04f + 0.03f * h2hSkill01));
                    const float powerBoost
                        = 1.0f + 0.30f * fistCharge + (fistCounter ? 0.20f : 0.0f);
                    const float bleedHp = damage->mFinalDamage * baseShare * armorMitigation * powerBoost;
                    if (bleedHp >= 0.25f)
                    {
                        MWMechanics::DynamicStat<float> hp = vStats.getHealth();
                        hp.setCurrent(std::max(0.0f, hp.getCurrent() - bleedHp));
                        vStats.setHealth(hp);
                        if (!rollMissed && nowWinded && bleedHp >= 1.5f)
                        {
                            static const ESM::RefId hpSound = ESM::RefId::stringRefId("Health Damage");
                            MWBase::Environment::get().getSoundManager()->playSound3D(
                                victim, hpSound, 0.85f, 0.96f);
                            if (victim == MWMechanics::getPlayer())
                                MWBase::Environment::get().getWindowManager()->activateHitOverlay();
                        }
                        if (!wasDeadBeforeBleed && vStats.isDead())
                        {
                            const osg::Vec3f killDir = victim.getRefData().getPosition().asVec3()
                                - attacker.getRefData().getPosition().asVec3();
                            recordKillingBlow(
                                victim, Misc::Convert::toOsg(strike.point()), killDir, bleedHp);
                            MWBase::Environment::get().getMechanicsManager()->actorKilled(victim, attacker);
                        }
                    }
                }
            }

            // Quarterstaff control identity (BluntTwoWide): vanilla HP damage
            // paired with crisp fatigue drain on clean unblocked hits so staves
            // wear opponents down while controlling range.
            if (isStaffWeapon && !rollMissed && !playerGodMode && !vStats.isDead())
            {
                const float staffFatDrain = RagdollCore::staffControlFatigueDrain(
                    damage->mAuthoredDamage, damage->mImpactFraction, regionImpact,
                    armorHardnessAt(victim, targetRegion));
                if (staffFatDrain > 0.1f)
                {
                    MWMechanics::DynamicStat<float> fat = vStats.getFatigue();
                    fat.setCurrent(std::max(0.0f, fat.getCurrent() - staffFatDrain), false);
                    vStats.setFatigue(fat);
                }
            }

            // Power-Blow Clean Physical KO against a winded standing opponent:
            const bool victimUpright = victimEntry.mPowered && !victimEntry.mSoftRootToppled
                && !victimEntry.mDying && !vStats.isDead() && !vStats.getKnockedDown()
                && victimEntry.mFallDecidedTime >= 1.2f
                && (!victimEntry.mControllerOutput
                    || RagdollCore::isDrivenControllerMode(victimEntry.mControllerOutput->mMode));
            bool triggerPowerKo = false;
            if (!rollMissed && victimUpright && !playerGodMode && !isLimbRegion(targetRegion))
            {
                if (unarmedStrike)
                {
                    const bool isPowerPunch = fistCharge >= 0.35f || fistCounter || fistFinisher
                        || (fistJabFollowUp && !fistIsJab);
                    const bool crushingDrainKo = predictedPostFat <= 0.0f
                        && (fistCharge >= 0.55f || fistCounter || fistFinisher);
                    triggerPowerKo = isPowerPunch && (wasWinded || crushingDrainKo);
                }
                else
                {
                    const bool vitalWeaponHit = targetRegion == RagdollCore::AnatomicalRegion::Head
                        || targetRegion == RagdollCore::AnatomicalRegion::Neck
                        || targetRegion == RagdollCore::AnatomicalRegion::Chest
                        || targetRegion == RagdollCore::AnatomicalRegion::Abdomen;
                    triggerPowerKo = wasWinded && vitalWeaponHit
                        && (damage->mFinalDamage >= 22.0f
                            || (isStaffWeapon && damage->mImpactFraction >= 0.70f));
                }
            }
            if (triggerPowerKo)
            {
                const float koCushion = std::clamp(h2hCfg.mFistKoFatigueCushion, 4.0f, 35.0f);
                MWMechanics::DynamicStat<float> fat = vStats.getFatigue();
                fat.setCurrent(-koCushion, true);
                vStats.setFatigue(fat);
                JPH::Vec3 koDir(strike.normal().GetX(), strike.normal().GetY(), 0.0f);
                if (koDir.LengthSq() < 0.09f)
                {
                    const osg::Vec3f delta = victim.getRefData().getPosition().asVec3()
                        - attacker.getRefData().getPosition().asVec3();
                    koDir = JPH::Vec3(delta.x(), delta.y(), 0.0f);
                }
                koDir = koDir.NormalizedOr(-victimEntry.reactionForward());
                if (victimEntry.decideFall("knockout", { koDir.GetX(), koDir.GetY() }))
                    victimEntry.mStaggerGaveUp = true;
                static const ESM::RefId koCrack = ESM::RefId::stringRefId("critical damage");
                MWBase::Environment::get().getSoundManager()->playSound3D(victim, koCrack, 1.0f, 0.84f);
                Log(Debug::Info) << "RAGDOLL_POWER_KO actor=" << victim.getCellRef().getRefId()
                                 << " kind=" << (unarmedStrike ? "fist" : "weapon")
                                 << " region=" << RagdollCore::regionName(targetRegion)
                                 << " pre_fat=" << preHitFatigue << " charge=" << fistCharge
                                 << " counter=" << fistCounter;
            }
        }
        if (localizedWound)
            if (const auto paid = victimEntry.mPendingWounds.find(physicalHitId);
                paid != victimEntry.mPendingWounds.end())
                paid->second.mLocalReaction = damage->mLocalReactionImpulse;
        // The blow landed and was paid for: arm the gate so its
        // remaining contact and cutting installments cannot charge
        // the RPG pipeline again.
        activeStrikeCooldown.commit(*strike.targetActorIdentity(), strike.physicsStep());
        if (unarmedStrike)
        {
            entry.mLastFistHitStep = strike.physicsStep();
            entry.mLastFistHitTarget = *strike.targetActorIdentity();
            if (fistSerial > 0)
            {
                entry.mFistPaidSerial[fistSide] = fistSerial;
                entry.mFistPaidTarget[fistSide] = *strike.targetActorIdentity();
                const bool guarded = damage->mBlocked
                    || defense.mOutcome == RagdollCore::PhysicalDefenseOutcome::Block
                    || defense.mOutcome == RagdollCore::PhysicalDefenseOutcome::Parry;
                entry.logFistMet(fistSide, fistSerial,
                    guarded ? RagdollCore::FistMetKind::Guard : RagdollCore::FistMetKind::Body, victim);
            }
            // Jab-sets-up-the-cross: landing a clean unblocked lead jab
            // primes the follow-up cross for a 0.60 s speed & stagger pop!
            if (fistIsJab && !damage->mBlocked && damage->mFinalDamage > 0.0f)
                entry.mJabSetupWindow = 0.60f;
        }
#ifdef OPENMW_RAGDOLL_DEV_API
        if (entry.mContactWindowAuditEnabled && !entry.mContactWindowObservations.empty())
        {
            auto& sample = entry.mContactWindowObservations.back();
            if (sample.mPhysicsStep != mJoltStepSerial || sample.mDispatches.size() == 64)
                sample.mOverflow = true;
            else
            {
                sample.mDispatches.push_back(strike);
                sample.mPhysicalHitIds.push_back(physicalHitId);
            }
        }
#endif
        ++entry.mConsumedWeaponDamageCount;
        // RXN-02 M2: the blow, once. Every reaction reads this record.
        RagdollCore::Blow blow;
        {
            blow.mId = RagdollCore::nextBlowId();
            blow.mPhysicsStep = strike.physicsStep();
            blow.mAttacker = entry.mSerial;
            blow.mVictim = victimEntry.mSerial;
            const bool bluntSkill = !unarmedStrike
                && equipped->getClass().getEquipmentSkill(*equipped) == ESM::Skill::BluntWeapon;
            blow.mKind = unarmedStrike ? RagdollCore::BlowKind::Fist
                : strike.wound().mKind == RagdollCore::WoundKind::Puncture ? RagdollCore::BlowKind::Point
                : bluntSkill ? RagdollCore::BlowKind::Blunt
                             : RagdollCore::BlowKind::Edge;
            blow.mRegion = targetRegion;
            blow.mBodyIndex = strike.targetBodyIndex();
            blow.mPoint = strike.point();
            const JPH::Vec3 normal = strike.normal();
            JPH::Vec3 effDir = normal.LengthSq() > 1e-6f ? normal.Normalized() : normal;
            const osg::Vec3f toVictim = victim.getRefData().getPosition().asVec3()
                - attacker.getRefData().getPosition().asVec3();
            blow.mAttackerToVictim = JPH::Vec3(toVictim.x(), toVictim.y(), 0.0f);
            const float rawNormal = std::max(0.0f, strike.relativeNormalSpeed());
            const JPH::Vec3 relVel = strike.wound().mRelativeVelocity;
            const JPH::Vec3 tangVel = relVel - effDir * relVel.Dot(effDir);
            const float tangSpeed = tangVel.Length();
            float effApproach = rawNormal;
            if (!damage->mBlocked && damage->mFinalDamage > 0.0f)
            {
                // Ensure close-quarters paid stops (vn <= 0) and high-speed tangential
                // pass/cleave slashes always carry real momentum into onBlowV2 & death collapse.
                const float paidFloor = std::max(0.45f * strike.damageSpeed(), 0.38f * tangSpeed);
                effApproach = std::max(rawNormal, paidFloor);
                if (unarmedStrike)
                {
                    // Light tap jabs snap crisply into Flinch without blasting
                    // foes out of sword range; charged Aim Wheel hooks, crosses,
                    // finishers, and earned counters carry full Stagger velocity.
                    const bool headHit = targetRegion == RagdollCore::AnatomicalRegion::Head
                        || targetRegion == RagdollCore::AnatomicalRegion::Neck;
                    if (fistLightJab)
                    {
                        const float jabFloor = headHit ? 275.0f : 255.0f;
                        const float jabCap = headHit ? 375.0f : 355.0f;
                        effApproach = std::clamp(std::max(effApproach, jabFloor), jabFloor, jabCap);
                    }
                    else if (fistRapidNormal)
                    {
                        const float rapidFloor = headHit ? 310.0f : 285.0f;
                        const float rapidCap = headHit ? 465.0f : 440.0f;
                        effApproach = std::clamp(std::max(effApproach, rapidFloor), rapidFloor, rapidCap);
                    }
                    else
                    {
                        const float regionSnap = headHit ? 1.12f : 1.0f;
                        const float fistFloor = (300.0f + 120.0f * fistCharge + (fistFinisher ? 70.0f : 0.0f)
                                                    + (fistCounter ? 95.0f : 0.0f)
                                                    + (fistJabFollowUp ? 55.0f : 0.0f))
                            * regionSnap;
                        effApproach = std::min(std::max(effApproach, fistFloor), 600.0f);
                    }
                }
                if (tangSpeed > 2.0f * rawNormal && tangSpeed > 250.0f)
                {
                    const JPH::Vec3 awayFlat = blow.mAttackerToVictim.NormalizedOr(effDir);
                    effDir = (tangVel.Normalized() * 0.58f + awayFlat * 0.42f).NormalizedOr(effDir);
                    if (victim.getClass().isActor() && victim.getClass().getCreatureStats(victim).isDead())
                        recordKillingBlow(victim, Misc::Convert::toOsg(strike.point()),
                            osg::Vec3f(effDir.GetX(), effDir.GetY(), effDir.GetZ()), damage->mFinalDamage);
                }
            }
            blow.mDirection = effDir;
            blow.mApproachSpeed = effApproach * (bareDef.mHandled ? bareDef.mImpulseScale : 1.0f);
            blow.mCarriedMass = blowMass;
            blow.mDamage = damage->mFinalDamage; // paid; a beaten guard pays a share
            // The region-scaled reaction impulse the banding reads.
            const float concussiveFistScale = unarmedStrike
                ? (fistLightJab ? 0.85f : 1.00f)
                    * (1.0f + 0.50f * fistCharge + (fistFinisher ? 0.25f : 0.0f)
                        + (fistCounter ? 0.35f : 0.0f) + (fistJabFollowUp ? 0.15f : 0.0f))
                    * ((targetRegion == RagdollCore::AnatomicalRegion::Head
                           || targetRegion == RagdollCore::AnatomicalRegion::Neck)
                            ? 1.18f
                            : (fistBodyPunch || targetRegion == RagdollCore::AnatomicalRegion::Abdomen)
                                ? 1.08f
                                : 1.0f)
                : 1.0f;
            blow.mReactionImpulse = damage->mReactionImpulse * regionReaction * concussiveFistScale
                * (plungeBonus > 0.05f ? (1.0f + 0.85f * plungeBonus) : 1.0f);
            if (plungeBonus > 0.05f)
                Log(Debug::Info) << "RAGDOLL_PLUNGE_STRIKE attacker=" << attacker.getCellRef().getRefId()
                                 << " victim=" << victim.getCellRef().getRefId()
                                 << " bonus=" << plungeBonus << " mass=" << blowMass
                                 << " damage=" << blow.mDamage << " impulse=" << blow.mReactionImpulse;
            blow.mBlocked = damage->mBlocked;
            blow.mParried = defense.mOutcome == RagdollCore::PhysicalDefenseOutcome::Parry;
            blow.mLocalizedWound = localizedWound && !rollMissed;
            blow.mReceipted = receipted;
            if (rollMissed)
            {
                blow.mApproachSpeed *= 0.40f;
                blow.mReactionImpulse *= glanceScale;
                blow.mTierCap = static_cast<std::int8_t>(RagdollCore::ReactionTier::Absorb);
            }
            blow.mVictimState = victimEntry.blowVictimState();
        }
        // Impact feel (user 2026-09-29: "if the hit connects, if the
        // opponent is armored, the weapon bounces back, and the enemy
        // reacts accordingly"). A clean blow holds the weapon still
        // for the hit-stop; armour, a guard or a blunt head then
        // throws it back; and the struck body part takes the weapon's
        // real momentum (carried mass x approach speed), so a head
        // snaps and a torso folds - the 1 kg weapon body itself
        // carried almost none of it.
        {
            const float approach = std::max(0.0f, strike.relativeNormalSpeed());
            JPH::Vec3 normal = strike.normal();
            if (normal.LengthSq() > 1e-6f)
                normal /= normal.Length();
            const float armor = armorHardnessAt(victim, targetRegion);
            float hardness = armor;
            if (damage->mBlocked || defense.mOutcome == RagdollCore::PhysicalDefenseOutcome::Parry)
                hardness = std::max(hardness, 0.7f);
            if (!unarmedStrike && equipped->getClass().getEquipmentSkill(*equipped) == ESM::Skill::BluntWeapon)
                hardness = std::min(1.0f, std::max(hardness * 1.25f, 0.25f));
            const auto& bounceSetting = impactBounceSetting();
            const float weaponMass = entry.mWeapon ? entry.mWeapon->mPhysicalMass : 1.0f;
            const float bounce = !(bounceSetting[0] > 0.0f)
                ? 0.0f
                : unarmedStrike
                    ? (hardness > 0.2f ? std::clamp(approach * 0.09f * hardness, 6.0f, 32.0f) : 0.0f)
                    : std::min(bounceSetting[1], weaponMass * approach * hardness * bounceSetting[0]);
            float freeze = approach >= hitStopSetting()[1] ? hitStopSetting()[0] : 0.0f;
            if (unarmedStrike)
            {
                freeze = approach >= 145.0f
                    ? std::clamp(0.015f + (approach - 145.0f) * 0.000025f, 0.015f, 0.025f)
                    : 0.0f;
                if (fistFinisher || fistCharge >= 0.45f)
                    freeze = std::max(freeze, 0.026f);
                if (fistJabFollowUp)
                    freeze = std::max(freeze, 0.024f);
                if (fistCounter)
                    freeze = std::max(freeze, 0.032f);
            }
            float recoil = bounce;
            // M7: the outcome is the hit-stop - a bite holds the
            // blade for its bite, a stop freezes and throws it back
            // (as before), a cleave and a glance go on.
            if (bodyOutcome && !unarmedStrike)
                switch (bodyOutcome->mOutcome)
                {
                    case RagdollCore::BodyContactOutcome::Bite:
                        freeze = bodyOutcome->mHoldTime;
                        recoil = 0.0f;
                        break;
                    case RagdollCore::BodyContactOutcome::Cleave:
                    case RagdollCore::BodyContactOutcome::Glance:
                        freeze = 0.0f;
                        recoil = 0.0f;
                        break;
                    case RagdollCore::BodyContactOutcome::Stop:
                        // K2_EDGE_BITE: an edge stuck in armour holds, no throw.
                        if (bodyOutcome->mHoldTime > 0.0f)
                        {
                            freeze = bodyOutcome->mHoldTime;
                            recoil = 0.0f;
                        }
                        break;
                }
            // K2_BLOW_PRESS: on flesh the blade presses on (no hit-stop,
            // no throw-back) and its contact drives the body away.
            // Keep crisp punch hit-stop & knuckle recoil for bare fists.
            if (bodyOutcome && !unarmedStrike && k2BlowPress().mOn)
            {
                const RagdollCore::ImpactHold held = RagdollCore::pressImpact(bodyOutcome->mOutcome,
                    hardness, bodyOutcome->mHoldTime, { freeze, recoil }, k2BlowPress());
                freeze = held.mFreeze;
                recoil = held.mRecoil;
            }
            // K2_LODGE: a paid point goes in and is pinned on its
            // line, a square edge lodges, a drawn or cleaving one
            // goes through and drags the part (ragdollcore lodge).
            if (bodyOutcome && !unarmedStrike && !murderStroke && !damage->mBlocked && entry.mWeapon
                && entry.mWeapon->mAttached && entry.mWeapon->mWeaponBody < entry.mRagdoll->getBodyCount()
                && victimEntry.mRagdoll && !isNetPuppetEntry(victimEntry)
                && strike.targetBodyIndex() < victimEntry.mRagdoll->getBodyCount()
                && normal.LengthSq() > 0.5f)
            {
                const JPH::Vec3 relative = strike.wound().mRelativeVelocity;
                const JPH::Vec3 sliding = relative - normal * relative.Dot(normal);
                RagdollCore::LodgeInput lodgeInput;
                lodgeInput.mKind = blow.mKind;
                lodgeInput.mOutcome = bodyOutcome->mOutcome;
                lodgeInput.mDamage = damage->mFinalDamage;
                lodgeInput.mHardness = armor;
                lodgeInput.mNormalSpeed = approach;
                lodgeInput.mTangentSpeed = sliding.Length();
                lodgeInput.mCarriedMass = blowMass;
                const RagdollCore::LodgePlan plan = RagdollCore::planLodge(lodgeInput, k2Lodge());
                if (plan.mKind != RagdollCore::LodgeKind::None)
                {
                    JPH::BodyInterface& lodgeBodies = mPhysicsSystem.GetBodyInterface();
                    const auto& weapon = *entry.mWeapon;
                    const JPH::BodyID weaponId = entry.mRagdoll->getBodyId(weapon.mWeaponBody);
                    const JPH::BodyID bodyId = victimEntry.mRagdoll->getBodyId(strike.targetBodyIndex());
                    const JPH::Quat weaponTurn = lodgeBodies.GetRotation(weaponId);
                    const JPH::Quat bodyTurn = lodgeBodies.GetRotation(bodyId);
                    const JPH::RVec3 weaponCentre = lodgeBodies.GetCenterOfMassPosition(weaponId);
                    JPH::RVec3 entryPoint = strike.point();
                    if (plan.mKind == RagdollCore::LodgeKind::Stab)
                    {
                        // On the blade's own line: the pin starts true.
                        const JPH::Vec3 blade = weaponTurn * weapon.mBladeAxis;
                        const JPH::RVec3 tip
                            = weaponCentre + weaponTurn * (weapon.mBladeAxis * (0.5f * weapon.mLength));
                        entryPoint = tip - blade * std::max(0.0f, JPH::Vec3(tip - entryPoint).Dot(blade));
                    }
                    endLodge(entry, "replaced");
                    PassiveRagdollEntry::Lodge lodge;
                    lodge.mKind = plan.mKind;
                    lodge.mVictimSerial = victimEntry.mSerial;
                    lodge.mVictimBody = strike.targetBodyIndex();
                    lodge.mVictimPoint = bodyTurn.Conjugated()
                        * JPH::Vec3(entryPoint - lodgeBodies.GetCenterOfMassPosition(bodyId));
                    lodge.mVictimAxis = bodyTurn.Conjugated() * normal;
                    lodge.mWeaponPoint = weaponTurn.Conjugated() * JPH::Vec3(strike.point() - weaponCentre);
                    lodge.mDepthMax = plan.mDepth;
                    lodge.mHold = plan.mHold;
                    entry.mLodge = lodge;
                    ++entry.mLodgeCount;
                    entry.mLastLodgeKind = plan.mKind;
                    entry.mLastLodgeRelease = RagdollCore::LodgeRelease::Held;
                    entry.mLastLodgeDeepest = entry.mLastLodgeHeld = 0.0f;
                    entry.mContactLodgeVictim.store(lodgeBodies.GetUserData(bodyId), std::memory_order_relaxed);
                    // A pass drags the part along the stroke, once.
                    if (plan.mDragImpulse > 0.0f && sliding.LengthSq() > 1.0f)
                        lodgeBodies.AddImpulse(bodyId, sliding.Normalized() * plan.mDragImpulse, strike.point());
                    // The lodge is the hold: no hit-stop, no throw-back.
                    freeze = recoil = 0.0f;
                    // A held weapon's stroke is spent: it comes back to
                    // the guard from in the body, as after a clash
                    // (LODGE-01 11-16: driven on, the follow-through swept
                    // the point 25-40 u off its line in 0.03-0.12 s).
                    if (plan.mKind != RagdollCore::LodgeKind::Pass)
                        entry.beginHscKnock(normal * 3.0f, true);
                    Log(Debug::Info) << "RAGDOLL_LODGE begin attacker=" << attacker.getCellRef().getRefId()
                                     << " victim=" << victim.getCellRef().getRefId() << " kind="
                                     << RagdollCore::lodgeKindName(plan.mKind) << " region="
                                     << RagdollCore::regionName(targetRegion) << " damage="
                                     << damage->mFinalDamage << " depth_max=" << plan.mDepth << " hold="
                                     << plan.mHold << " vn=" << approach << " vt=" << sliding.Length()
                                     << " drag=" << plan.mDragImpulse << " outcome="
                                     << RagdollCore::bodyContactOutcomeName(bodyOutcome->mOutcome);
                }
            }
            if (plungeBonus > 0.05f && defense.mOutcome == RagdollCore::PhysicalDefenseOutcome::Hit)
                freeze = std::max(freeze, 0.045f + 0.025f * plungeBonus);
            if (freeze > 0.0f || recoil > 0.0f)
            {
                if (unarmedStrike)
                {
                    const auto& handArm = isLeftFist ? entry.mLeftArm : entry.mRightArm;
                    if (handArm)
                        entry.beginFistImpact(handArm->mHand, freeze, -normal * recoil, hardness);
                }
                else
                    entry.beginWeaponImpact(freeze, -normal * recoil, hardness, strike.point());
            }
            // Medium or heavy armour is metal enough to spark.
            if (!unarmedStrike && armor >= 0.5f)
                spawnSparks(strike.point(), strike.normal(), approach);
            // Enchanted weapons emit a subtle elemental spark flicker on impact.
            if (!unarmedStrike && !rollMissed && entry.mWeapon && entry.mWeapon->mEnchantColor && !damage->mBlocked)
                spawnSparks(strike.point(), strike.normal(), std::clamp(approach * 0.65f, 240.0f, 520.0f),
                    &*entry.mWeapon->mEnchantColor);
            // GUARD_HIT_SOUND: a blade or punch stopped by a guarding arm
            // plays a crisp ring (blade) or muffled boxing thud (fist).
            if (guardHitSoundEnabled() && damage->mBlocked
                && !(damage->mFinalDamage > 0.0f))
            {
                const bool metal = !unarmedStrike && armor >= 0.5f;
                if (unarmedStrike)
                {
                    static const ESM::RefId fistBlock = ESM::RefId::stringRefId("Hand To Hand Hit");
                    MWBase::Environment::get().getSoundManager()->playSound3D(victim, fistBlock,
                        std::clamp(approach / 450.0f, 0.55f, 1.0f), 0.76f);
                }
                else
                {
                    static const ESM::RefId clang = ESM::RefId::stringRefId("Heavy Armor Hit");
                    static const ESM::RefId knock = ESM::RefId::stringRefId("Medium Armor Hit");
                    MWBase::SoundManager* sm = MWBase::Environment::get().getSoundManager();
                    if (MWBase::Sound* s = sm->playSound3D(victim, metal ? clang : knock,
                            std::clamp(approach / 600.0f, 0.48f, 0.95f), metal ? 1.04f : 0.96f))
                        sm->setSoundLowpass(s, 1.0f, metal ? 0.88f : 0.80f);
                }
                Log(Debug::Info) << "RAGDOLL_GUARD_HIT_SOUND victim=" << victim.getCellRef().getRefId()
                                 << " attacker=" << attacker.getCellRef().getRefId()
                                 << " metal=" << metal << " approach=" << approach;
            }
            // The struck body's reactions, through the one entry point.
            // NET-01: a puppet's body is in the remote game; the blow
            // goes there (the kick here still reads it as landed).
            const bool remoteVictim = isNetPuppetEntry(victimEntry);
            if (remoteVictim)
                queueNetBlow(blow);
            const float pushed = remoteVictim ? std::max(1.0f, blow.momentum())
                                              : applyBlowReaction(victimEntry, blow);
            // The player feels a blow land: a camera kick by
            // its damage (a clean cut on flesh kicked nothing).
            // V2: by what the blade did - a bite or a cleave by
            // its damage, a stop by the hardness it met (the
            // jar of a blade stopped by plate), a glance barely.
            // (Before build 67 this needed HIT_REACT's head snap
            // on as well as CAMERA_KICK, and never fired in play.)
            if (pushed > 0.0f && attacker == MWMechanics::getPlayer())
            {
                float kick = 0.0f;
                if (bodyOutcome)
                    switch (bodyOutcome->mOutcome)
                    {
                        case RagdollCore::BodyContactOutcome::Bite:
                        case RagdollCore::BodyContactOutcome::Cleave:
                            kick = std::clamp(blow.mDamage / 30.0f, 0.15f, 0.7f);
                            break;
                        case RagdollCore::BodyContactOutcome::Stop:
                            kick = std::clamp(0.3f + 0.5f * hardness, 0.3f, 0.8f);
                            break;
                        case RagdollCore::BodyContactOutcome::Glance:
                            kick = 0.1f;
                            break;
                    }
                else
                    kick = std::clamp(blow.mDamage / 30.0f, 0.15f, 0.7f);
                if (plungeBonus > 0.05f)
                    kick = std::max(kick, 0.55f + 0.35f * plungeBonus);
                entry.mCameraKick = std::max(entry.mCameraKick, kick);
            }
            // Hit sounds by weapon and surface (stage 6, build 61
            // bookmark 8: "slashes sound exactly the same as hammer
            // hits" - every blow on flesh played Morrowind's one
            // "Health Damage"). On armour the plate, mail or leather
            // rings (a blade higher, a hammer lower); on flesh a blade
            // cuts (higher, a deep cut also "critical damage"), a
            // hammer thuds, a point stabs, a fist smacks. The combat
            // script's own sound is muted for these blows.
            // OPENMW_RAGDOLL_HIT_SOUNDS=1 (off by default).
            if (hitSoundsEnabled() && damage && !damage->mBlocked)
            {
                LayeredHitAudioInput audioIn;
                audioIn.mUnarmedStrike = unarmedStrike;
                audioIn.mHeavyFist = unarmedStrike
                    && (fistCounter || fistFinisher || fistJabFollowUp || fistCharge >= 0.35f
                        || targetRegion == RagdollCore::AnatomicalRegion::Head);
                audioIn.mBlunt = !unarmedStrike
                    && equipped->getClass().getEquipmentSkill(*equipped) == ESM::Skill::BluntWeapon;
                audioIn.mPoint
                    = !unarmedStrike && strike.wound().mKind == RagdollCore::WoundKind::Puncture;
                audioIn.mArmor = armor;
                audioIn.mFinalDamage = damage->mFinalDamage;
                audioIn.mEffectiveApproach = approach;
                audioIn.mTargetRegion = targetRegion;
                audioIn.mBodyOutcome = bodyOutcome;
                audioIn.mMissedRollGlance = rollMissed;
                playLayeredPhysicalHitAudio(victim, audioIn);
            }
            // A blow to the head always cries out (user bookmark
            // 2026-10-31 hub session: "make sure a hurt sound effect
            // is played on headshots"; the "hit" voice was only
            // Morrowind's iVoiceHitOdds roll, the same for every
            // region). The roll in onHit, queued behind this, finds
            // the voice already playing and stays quiet.
            // OPENMW_RAGDOLL_HEAD_VOICE = 0 leaves it to the roll.
            static const auto headVoice_tuned = RagdollCore::tuned<bool>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HEAD_VOICE");
                return !text || std::atoi(text) != 0;
            });
            static const auto& headVoice = headVoice_tuned.get();
            const bool voicePainHit = targetRegion == RagdollCore::AnatomicalRegion::Head
                && damage && damage->mFinalDamage >= 18.0f;
            const bool voiceCooldownReady = victimEntry.mLastHeadVoiceStep == 0
                || mJoltStepSerial >= victimEntry.mLastHeadVoiceStep + 240;
            if (!rollMissed && headVoice && voicePainHit && voiceCooldownReady && damage
                && !damage->mBlocked && victim != MWMechanics::getPlayer() && victim.getClass().isNpc()
                && !victim.getClass().getCreatureStats(victim).isDead())
            {
                victimEntry.mLastHeadVoiceStep = mJoltStepSerial;
                const bool said = MWBase::Environment::get().getDialogueManager()->say(
                    victim, ESM::RefId::stringRefId("hit"));
                Log(Debug::Info) << "RAGDOLL_HEAD_VOICE victim=" << victim.getCellRef().getRefId()
                                 << " damage=" << damage->mFinalDamage << " said=" << said;
            }
            static const auto traceImpact_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_DAMAGE_TRACE") != nullptr; });
            static const auto& traceImpact = traceImpact_tuned.get();
            if (traceImpact)
                Log(Debug::Info) << std::dec << std::fixed << std::setprecision(1)
                                 << "RAGDOLL_IMPACT attacker=" << attacker.getCellRef().getRefId()
                                 << " victim=" << victim.getCellRef().getRefId()
                                 << " region=" << RagdollCore::regionName(targetRegion)
                                 << " armor=" << armor << " hardness=" << hardness
                                 << " approach=" << approach << " bounce=" << bounce
                                 << " freeze=" << freeze << " push=" << pushed
                                 << " blocked=" << damage->mBlocked;
        }
#ifdef OPENMW_RAGDOLL_DEV_API
        if (RagdollCore::tuningText("OPENMW_RAGDOLL_AI_STRIKE_TRACE"))
        {
            static unsigned damageRows = 0;
            if (damageRows < 200)
            {
                ++damageRows;
                Log(Debug::Info) << std::dec << std::setprecision(4)
                    << "RAGDOLL_PHYSICAL_STRIKE attacker="
                    << attacker.getCellRef().getRefId() << " victim="
                    << victim.getCellRef().getRefId() << " applied=1 final="
                    << damage->mFinalDamage << " blocked=" << damage->mBlocked
                    << " step=" << mJoltStepSerial << " victim_serial=" << victimEntry.mSerial
                    << " scale=" << defense.mDamageScale
                    << " work=" << measuredWorkFraction
                    << " speed=" << strike.damageSpeed()
                    << " approach=" << strike.relativeNormalSpeed()
                    << " mass=" << strike.effectiveMass()
                    << " blunt=" << contactBluntScale
                    << " blade=" << contactOnBlade
                    << " localy=" << contactLocalY
                    << " edge=" << contactEdge
                    << " flat=" << contactFlat
                    << " region=" << RagdollCore::regionName(targetRegion)
                    << " atk=" << attacker.getClass().getCreatureStats(attacker).getAttackType()
                    << " reaction=" << damage->mReactionImpulse
                    << " band="
                    << victimEntry.hitBandName()
                    << " ko=" << victim.getClass().getCreatureStats(victim).getKnockedDown();
            }
        }
#endif
        entry.mLastImpactFraction = damage->mImpactFraction;
        entry.mLastAuthoredDamage = damage->mAuthoredDamage;
        entry.mLastFinalDamage = damage->mFinalDamage;
        entry.mLastDamageBlocked = damage->mBlocked;
    }

    void PhysicsSystem::stepPostPhysicsEntryTelemetry(PassiveRagdollEntry& entry)
    {
        for (std::size_t side = 0; side < 2; ++side)
            if (entry.mFistSwingSerial[side] > 0 && entry.mFistMetLoggedSerial[side] != entry.mFistSwingSerial[side]
                && !entry.fistHandOpenForSweep(side))
                entry.logFistMet(side, entry.mFistSwingSerial[side], RagdollCore::FistMetKind::None);
        if (entry.mWeapon && entry.mWeapon->mAttached)
        {
            RagdollCore::ConstraintImpulse impulse;
            // GRIP-05 murder-stroke: the weapon's grip joint is set
            // aside; the reversed hold carries the load (both hands on
            // the blade: it does not break).
            if (entry.mMurder && entry.mReverseGrip && entry.mReverseGrip->attached())
            {
                const auto observed = entry.mReverseGrip->observe();
                entry.mWeapon->mLastLinearImpulse = observed ? observed->mImpulseOnSecond.Length() : 0.0f;
                entry.mWeapon->mLastAngularImpulse = 0.0f;
                if (mPassiveRagdollProfile)
                    entry.observeSupportGripAfterStep(mJoltStepSerial, mRagdollWeaponSwing,
                        entry.mRuntimeProfile ? *entry.mRuntimeProfile : *mPassiveRagdollProfile);
            }
            else if (entry.mRagdoll->getConstraintImpulse(entry.mWeapon->mWeaponBody, impulse))
            {
                entry.mWeapon->mLastLinearImpulse = impulse.mLinear;
                entry.mWeapon->mLastAngularImpulse = impulse.mAngular;
                if (mPassiveRagdollProfile)
                    entry.observeSupportGripAfterStep(mJoltStepSerial, mRagdollWeaponSwing,
                        entry.mRuntimeProfile ? *entry.mRuntimeProfile : *mPassiveRagdollProfile);
                if (impulse.mLinear > entry.mWeapon->mLinearBreakImpulse
                    || impulse.mAngular > entry.mWeapon->mAngularBreakImpulse)
                    releaseWeapon(entry, PassiveRagdollWeaponReleaseReason::Break);
            }
            else if (entry.mSupportGrip && entry.mSupportGrip->attached())
            {
                // No independent second budget when the primary load
                // cannot be measured; remove the link before rollback.
                entry.clearNativeSupportGrip("missing-primary-impulse");
                if (mPassiveRagdollProfile)
                    entry.clearWeaponSupportControl(mRagdollWeaponSwing,
                        entry.mRuntimeProfile ? *entry.mRuntimeProfile : *mPassiveRagdollProfile);
                entry.failPoweredControl(__LINE__);
            }
        }
        if (entry.mJointSupportControlApplied)
        {
            for (std::size_t i = 1; i < entry.mRagdoll->getBodyCount(); ++i)
            {
                JPH::Vec3 impulse;
                float utilization = 0;
                if (entry.isDetachedWeaponBody(i))
                    continue;
                const bool measured = entry.mRagdoll->getMotorAngularImpulse(i, mPhysicsDt, impulse, utilization);
                if (!measured)
                    entry.failPoweredControl(__LINE__);
                entry.mJointSupportMotorUtilization = std::max(entry.mJointSupportMotorUtilization, utilization);
            }
        }
        entry.mJointMotorUtilizations.assign(entry.mRagdoll->getBodyCount(), -1.0f);
        if (entry.mJointMotorsApplied)
            for (std::size_t i = 1; i < entry.mRagdoll->getBodyCount(); ++i)
            {
                if (entry.isDetachedWeaponBody(i))
                    continue;
                JPH::Vec3 impulse;
                float utilization = 0.0f;
                if (!entry.mRagdoll->getMotorAngularImpulse(i, mPhysicsDt, impulse, utilization))
                    entry.failPoweredControl(__LINE__);
                else
                {
                    entry.mJointMotorPeakUtilization
                        = std::max(entry.mJointMotorPeakUtilization, utilization);
                    entry.mJointMotorUtilizations[i] = utilization;
                }
            }
        // Capture one lock-free post-Update RagdollTelemetry snapshot on the main
        // simulation thread (valid only across the read-only synchronizePoweredRoot
        // -> updateControllerObservation window; never reused across substeps or
        // body-mutating impulse writers).
        const RagdollCore::RagdollTelemetry* postTelemetry
            = entry.mRagdoll->captureTelemetry(entry.mPostStepTelemetry, true) ? &entry.mPostStepTelemetry : nullptr;
        if (entry.mPowered)
        {
            const auto actor = mActors.find(entry.getPtr().mRef);
            if (actor == mActors.end() || !entry.synchronizePoweredRoot(*actor->second, mPhysicsDt, postTelemetry))
                entry.failPoweredControl(__LINE__);
        }
        else if (corpseFollow())
            if (const auto actor = mActors.find(entry.getPtr().mRef); actor != mActors.end())
                followCorpse(entry, *actor->second, mPhysicsSystem.GetBodyInterface());
        entry.mCurrentPhysicsPoseCaptured = entry.mRagdoll->captureModelPose(entry.mCurrentPhysicsPose);
        if (mPassiveRagdollProfile)
        {
            if (entry.mPowered)
            {
                bool onMoving = false;
                if (const auto actor = mActors.find(entry.getPtr().mRef); actor != mActors.end())
                {
                    const MWWorld::Ptr standingOn = actor->second->getStandingOnPtr();
                    if (!standingOn.isEmpty())
                    {
                        if (standingOn.getClass().isActor() || standingOn.getType() == ESM::REC_DOOR)
                            onMoving = true;
                        else if (const auto obj = mObjects.find(standingOn.mRef); obj == mObjects.end())
                            onMoving = true;
                        else if (obj->second->isAnimated())
                            onMoving = true;
                        else
                        {
                            const osg::Vec3f objPos = standingOn.getRefData().getPosition().asVec3();
                            if (entry.mFirmStandingOnRef == standingOn.mRef
                                && (objPos - entry.mFirmStandingOnPos).length2() > 0.01f)
                                onMoving = true;
                            entry.mFirmStandingOnRef = standingOn.mRef;
                            entry.mFirmStandingOnPos = objPos;
                        }
                    }
                    else
                        entry.mFirmStandingOnRef = nullptr;
                }
                entry.mStandingOnMovingSurface = onMoving;
            }
            entry.updateControllerObservation(
                mPassiveRagdollProfile->mActiveController, mPhysicsDt, mPhysicsSystem, postTelemetry);
            if (entry.mSupportGripEnabled && entry.mControllerOutput
                && !RagdollCore::isDrivenControllerMode(entry.mControllerOutput->mMode))
            {
                entry.clearNativeSupportGrip("physical-recovery");
                entry.clearWeaponSupportControl(mRagdollWeaponSwing,
                    entry.mRuntimeProfile ? *entry.mRuntimeProfile : *mPassiveRagdollProfile);
            }
            // Kinematic locomotion root: driven once per fixed step
            // after observation and before the solver, so the actor
            // transform for this step is the one the solver sees.
            entry.updateKinematicRoot(
                mPassiveRagdollProfile->mActiveController, mPhysicsDt, mPhysicsSystem);
        }
    }

    void PhysicsSystem::recordManualDiagnosticsFrame()
    {
        if (ManualDiagnostics::recorder().enabled())
        {
            const auto found = mPassiveRagdolls.find(MWMechanics::getPlayer().mRef);
            ManualDiagnostics::Frame frame;
            frame.tick = mJoltStepSerial;
            frame.dt = mPhysicsDt;
            if (found != mPassiveRagdolls.end())
            {
                const auto& entry = *found->second;
                frame.actor = entry.mSerial;
                frame.attack = entry.mSwingIdentity;
                frame.press = entry.mPlayerPressCount;
                frame.phase = static_cast<int>(entry.mAnimationAttack.mPhase);
                frame.held = entry.mSwingInput.mHeld;
                const auto add = [&](std::size_t body, const char* name, int parent) {
                    ManualDiagnostics::Body b;
                    b.name = name; b.parent = parent;
                    const auto pose = [&](const RagdollCore::RagdollPose& source,
                        osg::Vec3f& position, osg::Quat& rotation) {
                        const auto p = entry.mRagdoll->getWorldBodyPosition(source, body);
                        const auto q = entry.mRagdoll->getWorldBodyRotation(source, body);
                        if (!p || !q) return false;
                        position = Misc::Convert::toOsg(*p);
                        rotation = osg::Quat(q->GetX(), q->GetY(), q->GetZ(), q->GetW());
                        return true;
                    };
                    b.animationValid = pose(entry.mMotorTargetPose, b.animation, b.animationRotation);
                    b.commandValid = entry.mManualMotorPoseApplied && entry.mManualMotorPoseTick == mJoltStepSerial
                        && std::find(entry.mManualDisabledMotors.begin(), entry.mManualDisabledMotors.end(), body)
                            == entry.mManualDisabledMotors.end()
                        && pose(entry.mManualMotorPose, b.command, b.commandRotation);
                    b.physicalValid = entry.mCurrentPhysicsPoseCaptured
                        && pose(entry.mCurrentPhysicsPose, b.physical, b.physicalRotation);
                    if (body < entry.mJointMotorUtilizations.size()) b.utilization = entry.mJointMotorUtilizations[body];
                    frame.bodies.push_back(std::move(b));
                };
                if (entry.mTorsoBodyIndex) add(*entry.mTorsoBodyIndex, "torso", -1);
                const int torso = frame.bodies.empty() ? -1 : 0;
                {
                    std::ostringstream body;
                    body << std::fixed << std::setprecision(2);
                    if (entry.mControllerOutput)
                        body << "mode=" << static_cast<int>(entry.mControllerOutput->mMode)
                             << " t=" << entry.mControllerOutput->mTimeInMode;
                    if (entry.mRagdoll->getSoftRoot().mEnabled)
                    {
                        const auto& soft = entry.mRagdoll->getSoftRootTelemetry();
                        body << " sr=" << entry.mRagdoll->getSoftRootStrength() << " srF=" << soft.mForce.Length()
                             << " srH=" << std::hypot(soft.mForce.GetX(), soft.mForce.GetY())
                             << " srErr=" << soft.mPositionError << " srAng=" << soft.mAngleError
                             << " kin=" << entry.mRagdoll->isRootKinematic();
                    }
                    body << " pin=" << entry.footfallPinnedAt(0) << entry.footfallPinnedAt(1)
                         << " swing=" << entry.footfallSwingingAt(0) << entry.footfallSwingingAt(1)
                         << " yield=" << entry.mAnchorYielding;
                    frame.body = body.str();
                }
                {
                    const osg::Vec3f playerPosition
                        = MWMechanics::getPlayer().getRefData().getPosition().asVec3();
                    const PassiveRagdollEntry* nearest = nullptr;
                    float nearestDistance = 1500.0f;
                    for (const auto& [otherRef, other] : mPassiveRagdolls)
                    {
                        if (!other->mPowered || other.get() == &entry || other->getPtr().isEmpty())
                            continue;
                        const float distance
                            = (other->getPtr().getRefData().getPosition().asVec3() - playerPosition).length();
                        if (distance < nearestDistance)
                        {
                            nearestDistance = distance;
                            nearest = other.get();
                        }
                    }
                    if (nearest && nearest->mControllerOutput && nearest->mCurrentPhysicsPoseCaptured
                        && nearest->mPelvisBodyIndex)
                    {
                        std::ostringstream npc;
                        npc << std::fixed << std::setprecision(1) << "id=" << nearest->getPtr().getCellRef().getRefId()
                            << " mode=" << static_cast<int>(nearest->mControllerOutput->mMode)
                            << " t=" << nearest->mControllerOutput->mTimeInMode;
                        if (const auto pelvis = nearest->mRagdoll->getWorldBodyPosition(
                                nearest->mCurrentPhysicsPose, *nearest->mPelvisBodyIndex))
                            npc << " pelvis=" << pelvis->GetX() << ',' << pelvis->GetY() << ',' << pelvis->GetZ();
                        // Its capsule (user 11-09: the sling away from it).
                        {
                            const auto capsule = nearest->getPtr().getRefData().getPosition().asVec3();
                            npc << " cap=" << capsule.x() << ',' << capsule.y();
                        }
                        float deepest = -1.0e9f;
                        for (std::size_t i = 0; nearest->mSurfaceQuery
                             && i < nearest->mCurrentPhysicsPose.mBodyTransforms.size(); ++i)
                            if (const auto centre
                                = nearest->mRagdoll->getWorldBodyPosition(nearest->mCurrentPhysicsPose, i))
                                if (const auto hit = nearest->mSurfaceQuery(
                                        JPH::RVec3(centre->GetX(), centre->GetY(), centre->GetZ() + 80.0),
                                        -JPH::Vec3::sAxisZ(), 160.0f))
                                    deepest = std::max(deepest, static_cast<float>(hit->first.GetZ() - centre->GetZ()));
                        if (deepest > -1.0e8f)
                            npc << " sink=" << deepest;
                        // Its weapon tip, attack phase and AI strike (user
                        // 2026-09-29: "the opponent swinging the weapon
                        // wildly"; the rows had nothing of its weapon).
                        if (nearest->mWeapon && nearest->mWeapon->mAttached && nearest->mRightArm)
                        {
                            const auto hand = nearest->mRagdoll->getWorldBodyPosition(
                                nearest->mCurrentPhysicsPose, nearest->mRightArm->mHand);
                            const auto handRotation = nearest->mRagdoll->getWorldBodyRotation(
                                nearest->mCurrentPhysicsPose, nearest->mRightArm->mHand);
                            if (hand && handRotation)
                            {
                                const JPH::RVec3 tip = *hand
                                    + JPH::RVec3(*handRotation * nearest->mWeapon->mBladeAxis
                                        * std::max(nearest->mWeapon->tipDistanceFromHand(), 0.0f));
                                npc << " wtip=" << tip.GetX() << ',' << tip.GetY() << ',' << tip.GetZ();
                            }
                            npc << " atk=" << static_cast<int>(nearest->mAnimationAttack.mPhase)
                                << " strike=" << nearest->mAiStrikeActive;
                        }
                        // Its arms and what they were told (user bookmark
                        // 11-16, "my enemy has his arms all crossed up":
                        // the duelist's spear lay across its body for
                        // 12 s and the row had only the physical tip, so
                        // a trapped weapon could not be told from a wrong
                        // command): hands and elbows (physical), the
                        // commanded grip and blade line, the wheel's
                        // stage, who owns each arm, the support grip and
                        // the arm route.
                        {
                            const auto point = [&](const char* key, std::size_t body) {
                                if (const auto at
                                    = nearest->mRagdoll->getWorldBodyPosition(nearest->mCurrentPhysicsPose, body))
                                    npc << ' ' << key << '=' << at->GetX() << ',' << at->GetY() << ',' << at->GetZ();
                            };
                            if (nearest->mLeftArm)
                            {
                                point("lh", nearest->mLeftArm->mHand);
                                point("le", nearest->mLeftArm->mElbow);
                            }
                            if (nearest->mRightArm)
                            {
                                point("rh", nearest->mRightArm->mHand);
                                point("re", nearest->mRightArm->mElbow);
                            }
                            npc << " hsc=" << nearest->mHscActive
                                << " stage=" << static_cast<int>(nearest->mAttackStage)
                                << " own=" << static_cast<int>(nearest->mArmOwner[0])
                                << static_cast<int>(nearest->mArmOwner[1])
                                << " sup=" << nearest->mWeaponSupportActive << " route=" << nearest->mArmRouting;
                            if (nearest->mHscActive)
                                npc << " cgrip=" << nearest->mHscGrip.GetX() << ',' << nearest->mHscGrip.GetY() << ','
                                    << nearest->mHscGrip.GetZ() << " cblade=" << std::setprecision(2)
                                    << nearest->mHscBlade.GetX() << ',' << nearest->mHscBlade.GetY() << ','
                                    << nearest->mHscBlade.GetZ();
                        }
                        frame.npc = npc.str();
                    }
                }
                for (int side = 0; side < 2; ++side)
                {
                    const auto& arm = side == 0 ? entry.mLeftArm : entry.mRightArm;
                    const auto& request = side == 0 ? entry.mLeftArmTarget : entry.mRightArmTarget;
                    if (!arm) continue;
                    const int shoulder = static_cast<int>(frame.bodies.size());
                    add(arm->mShoulder, side == 0 ? "left_shoulder" : "right_shoulder", torso);
                    add(arm->mElbow, side == 0 ? "left_elbow" : "right_elbow", shoulder);
                    add(arm->mHand, side == 0 ? "left_hand" : "right_hand", shoulder + 1);
                    if (request && frame.bodies.back().physicalValid)
                    {
                        frame.targets[side] = Misc::Convert::toOsg(request->mWorldTarget);
                        frame.handError[side] = (frame.targets[side] - frame.bodies.back().physical).length();
                    }
                }
                if (entry.mWeapon && entry.mWeapon->mAttached)
                {
                    const auto& weapon = *entry.mWeapon;
                    frame.weapon = weapon.mRecordId;
                    frame.weaponAxis = Misc::Convert::toOsg(weapon.mBladeAxis);
                    frame.weaponLength = weapon.mLength;
                    add(weapon.mWeaponBody, "weapon", -1);
                    auto& b = frame.bodies.back();
                    // The weapon is carried by its grip constraint, not a
                    // driven arm joint. Its inherited animation-body slot
                    // is not the guided command. Show the primary hand's
                    // rigid-grip prediction and leave motor load unavailable.
                    b.utilization = -1;
                    b.animationValid = b.commandValid = false;
                    for (const auto& hand : frame.bodies)
                        if (hand.name == "right_hand")
                        {
                            b.animationValid = hand.animationValid;
                            b.commandValid = hand.commandValid;
                            b.animationRotation = hand.animationRotation;
                            b.commandRotation = hand.commandRotation;
                            b.animation = hand.animation + hand.animationRotation * Misc::Convert::toOsg(weapon.mCenterFromHand);
                            b.command = hand.command + hand.commandRotation * Misc::Convert::toOsg(weapon.mCenterFromHand);
                            break;
                        }
                    if (const auto hand = entry.mRagdoll->getWorldBodyPosition(entry.mCurrentPhysicsPose, weapon.mHandBody);
                        hand && b.physicalValid)
                        frame.grip[1] = (b.physical - b.physicalRotation * Misc::Convert::toOsg(weapon.mCenterFromHand)
                            - Misc::Convert::toOsg(*hand)).length();
                    if (entry.mSupportGripTelemetry.mAttached)
                        frame.grip[0] = entry.mSupportGripTelemetry.mAnchorSeparation;
                    // Tip: grip point plus the blade axis to its far end,
                    // for the physical weapon and the commanded hand.
                    const osg::Vec3f toTip = Misc::Convert::toOsg(weapon.mBladeAxis * weapon.tipDistanceFromHand());
                    const osg::Vec3f centre = Misc::Convert::toOsg(weapon.mCenterFromHand);
                    if (b.physicalValid)
                    {
                        frame.tip = b.physical + b.physicalRotation * (toTip - centre);
                        frame.tipValid = true;
                    }
                    for (const auto& hand : frame.bodies)
                        if (hand.name == "right_hand" && hand.commandValid)
                        {
                            frame.tipCommand = hand.command + hand.commandRotation * toTip;
                            frame.tipCommandValid = true;
                        }
                }
                // Wrist past its current constraint limit, degrees.
                if (entry.mCurrentPhysicsPoseCaptured)
                    for (int side = 0; side < 2; ++side)
                    {
                        const auto& arm = side == 0 ? entry.mLeftArm : entry.mRightArm;
                        const auto& pose = entry.mCurrentPhysicsPose.mBodyTransforms;
                        if (!arm || arm->mHand >= pose.size() || arm->mElbow >= pose.size())
                            continue;
                        const auto geometry = entry.mRagdoll->getSwingTwistJointGeometry(arm->mHand);
                        if (!geometry)
                            continue;
                        const JPH::Quat child = pose[arm->mHand].mRotation;
                        const auto clamped = RagdollCore::clampSwingTwistJointOrientation(
                            *geometry, pose[arm->mElbow].mRotation, child);
                        if (clamped)
                            frame.wristExcess[side] = osg::RadiansToDegrees(
                                2.0f * std::acos(std::clamp(std::abs(clamped->Dot(child)), 0.0f, 1.0f)));
                    }
                // Appended after the arms and weapon (tools index those by name).
                if (entry.mPelvisBodyIndex) add(*entry.mPelvisBodyIndex, "pelvis", -1);
                if (entry.mLeftLeg) add(entry.mLeftLeg->mFoot, "left_foot", -1);
                if (entry.mRightLeg) add(entry.mRightLeg->mFoot, "right_foot", -1);
                if (entry.mSwingAimRayOrigin)
                {
                    frame.eyeOrigin = Misc::Convert::toOsg(*entry.mSwingAimRayOrigin);
                    frame.eyeDirection = Misc::Convert::toOsg(entry.mSwingAimRayDirection);
                }
                if (entry.mPlayerStrikeAimPoint)
                {
                    frame.aimPoint = Misc::Convert::toOsg(*entry.mPlayerStrikeAimPoint);
                    frame.aimValid = true;
                }
            }
            {
                const MWWorld::Ptr player = MWMechanics::getPlayer();
                // (side, forward, running) as the controls ask; the
                // character controller clears the movement settings
                // before the physics step reads them.
                if (const auto* controls = MWBase::Environment::get().getLuaManager()->getActorControls(player))
                    frame.move = osg::Vec3f(controls->mSideMovement, controls->mMovement, controls->mRun ? 1.0f : 0.0f);
                frame.actorPosition = player.getRefData().getPosition().asVec3();
                frame.actorYaw = player.getRefData().getPosition().rot[2];
                frame.firstPerson = MWBase::Environment::get().getWorld()->isFirstPerson();
                frame.drawState = static_cast<int>(player.getClass().getCreatureStats(player).getDrawState());
            }
            if (found != mPassiveRagdolls.end())
            {
                frame.driveActive = found->second->mWeaponDriveActive;
                frame.tipMode = -1;
                const auto& support = found->second->mSupportGripTelemetry;
                frame.support = std::string(support.mState) + ':' + std::string(support.mReason)
                    + (found->second->mSupportGripEnabled ? ":on" : ":off")
                    + (found->second->mWeaponSupportActive ? ":arm" : "");
                // Hand control's view of the mouse (tools/body/mouse_view.py).
                const auto& e = *found->second;
                std::ostringstream hsc;
                hsc.imbue(std::locale::classic());
                hsc << std::setprecision(6);
                const auto vec = [&](const char* name, double x, double y, double z) {
                    hsc << ",\"" << name << "\":[" << x << ',' << y << ',' << z << ']';
                };
                hsc << "{\"on\":" << e.mHscActive << ",\"stage\":" << static_cast<int>(e.mAttackStage)
                    << ",\"line\":" << e.mAttackLine << ",\"ang\":" << e.mAttackAngle
                    << ",\"cut_ang\":" << e.mAttackCutAngle << ",\"sx\":" << e.mStanceX
                    << ",\"sy\":" << e.mStanceY << ",\"vx\":" << e.mStrokeVX << ",\"vy\":" << e.mStrokeVY
                    << ",\"wind\":" << e.mAttackWind << ",\"cut\":" << e.mAttackCut
                    << ",\"u\":" << e.mFlowU << ",\"uv\":" << e.mFlowV << ",\"s\":" << e.mChamberS
                    << ",\"stroke\":[" << e.mCutStrokeX << ',' << e.mCutStrokeY << ']'
                    << ",\"snap\":" << e.mSnapCut << ",\"chain\":" << e.mChainFrom.has_value()
                    << ",\"chain_t\":" << e.mChainTime << ",\"overflow\":" << e.mCutOverflow
                    << ",\"inward\":" << e.mInwardPending << ",\"wait\":" << e.mWaitRecover
                    << ",\"auto\":" << e.mAutoAttack << ",\"held\":" << e.mHscWasHeld
                    << ",\"recover\":" << e.mAttackRecover << ",\"drive_phase\":" << e.mHscDrivePhase
                    << ",\"plane_miss\":" << e.mCutPlaneMiss << ",\"foe\":" << e.mHscFoeAssist << ",\"hand_err\":" << e.mChamberHandError
                    << ",\"wrist_err\":" << e.mChamberWristError;
                vec("grip", e.mHscGrip.GetX(), e.mHscGrip.GetY(), e.mHscGrip.GetZ());
                vec("blade", e.mHscBlade.GetX(), e.mHscBlade.GetY(), e.mHscBlade.GetZ());
                if (e.mRightArmTarget)
                    vec("pole", e.mRightArmTarget->mWorldBend.GetX(), e.mRightArmTarget->mWorldBend.GetY(),
                        e.mRightArmTarget->mWorldBend.GetZ());
                // Build 48: what the arm has to work with (the limp arm in
                // play that tests never showed).
                hsc << ",\"yield\":" << e.mHscDriveYield << ",\"ramp\":" << e.mWeaponDriveRamp
                    << ",\"guard_k\":" << e.mGuardStiffness << ",\"wound\":" << e.armWoundScale()
                    << ",\"tired\":" << e.tiredSwingScale() << ",\"fatigue\":" << e.mSwingStats.mFatigue
                    << ",\"drive_on\":" << e.mWeaponDriveActive << ",\"implausible\":" << e.mImplausibleTime
                    << ",\"reseat\":" << e.mReseatEase << ",\"reseats\":" << e.mReseatCount
                    << ",\"elbow_open\":" << e.mHscElbowOpen;
                const auto motors = [&](const char* name, const auto& arm) {
                    if (!arm)
                        return;
                    hsc << ",\"" << name << "\":[";
                    bool first = true;
                    for (const std::size_t body : { arm->mFrame, arm->mShoulder, arm->mElbow, arm->mHand })
                    {
                        hsc << (first ? "" : ",");
                        first = false;
                        if (const auto m = e.mRagdoll->getMotorDebug(body))
                            hsc << '[' << m->mMaximumTorque << ',' << m->mFrequency << ',' << m->mDamping << ','
                                << m->mState << ',' << osg::RadiansToDegrees(m->mTargetError) << ']';
                        else
                            hsc << "null";
                    }
                    hsc << ']';
                };
                motors("motors_r", e.mRightArm);
                motors("motors_l", e.mLeftArm);
                if (e.mRightArm)
                {
                    if (const auto g = e.mRagdoll->getSwingTwistJointGeometry(e.mRightArm->mHand))
                        hsc << ",\"wrist_lim\":[" << osg::RadiansToDegrees(g->mNormalHalfConeAngle) << ','
                            << osg::RadiansToDegrees(g->mPlaneHalfConeAngle) << ','
                            << osg::RadiansToDegrees(g->mTwistMinimum) << ',' << osg::RadiansToDegrees(g->mTwistMaximum)
                            << ']';
                    if (const auto h = e.mRagdoll->getHingeJointLimits(e.mRightArm->mElbow))
                        hsc << ",\"elbow_lim\":[" << osg::RadiansToDegrees(h->first) << ','
                            << osg::RadiansToDegrees(h->second) << ']';
                    if (const auto g = e.mRagdoll->getSwingTwistJointGeometry(e.mRightArm->mShoulder))
                        hsc << ",\"shoulder_lim\":[" << osg::RadiansToDegrees(g->mNormalHalfConeAngle) << ','
                            << osg::RadiansToDegrees(g->mPlaneHalfConeAngle) << ','
                            << osg::RadiansToDegrees(g->mTwistMinimum) << ',' << osg::RadiansToDegrees(g->mTwistMaximum)
                            << ']';
                }
                hsc << ",\"own\":[\"" << e.armOwnerName(e.mBodyOwner[PassiveRagdollEntry::ChannelTrunk])
                    << "\",\"" << e.armOwnerName(e.mArmOwner[0]) << "\",\""
                    << e.armOwnerName(e.mArmOwner[1]) << "\"]}";
                frame.hsc = hsc.str();
            }
            ManualDiagnostics::recorder().frame(std::move(frame));
        }
    }

    void PhysicsSystem::stepSimulation(
        float dt, bool skipSimulation, osg::Timer_t frameStart, unsigned int frameNumber, osg::Stats& stats)
    {
        // We cannot modify shapes at runtime while there is a body query going on (such as actor collision)
        // so we must update all animated objects first when we are guaranteed to not be having any physics queries
        {
            std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
            mFrameDt = std::isfinite(dt) ? std::clamp(dt, 0.0f, 0.1f) : 0.0f;
            pollKineticCombatConfig(dt);
            // Live tuning (the KINETIC options page): queued switch changes
            // take effect here, where no physics reader runs.
            for (const std::string& name : RagdollCore::refreshTuning())
                Log(Debug::Info) << "KINETIC live " << name << " = "
                                 << (RagdollCore::tuningText(name) ? RagdollCore::tuningText(name) : "(default)");
            for (auto& [animatedObject, changed] : mAnimatedObjects)
            {
                if (animatedObject->animateCollisionShapes())
                {
                    assert(mObjects.find(animatedObject->getPtr().mRef) != mObjects.end());
                    changed = true;
                }
                else
                {
                    changed = false;
                }
            }
        }
        // Active live-palm touch spells connect as the reaching palm contacts a body,
        // right before flushSpellBlows() dispatches their physical reactions.
        stepLivePalmTouches(dt);
        stepLinkedDroppedWeapons(dt);
        stepWeaponProjectileDeflect(dt);
        // Spells that landed since the last step, one blow per body.
        flushSpellBlows();

        for (const MWWorld::LiveCellRefBase* ref : Object::consumeCollidedObjects())
        {
            if (const auto it = mObjects.find(ref); it != mObjects.end())
                it->second->resetCollisions();
        }

        mTimeAccum += dt;
        mTimeAccumJolt += dt;
        if (dt > 0.0f)
        {
            for (auto& [_, entry] : mPassiveRagdolls)
            {
                entry->mModeTransitionElapsed
                    = std::min(entry->mModeTransitionElapsed + dt, entry->mModeTransitionDuration);
            }
        }

        // Capture the gameplay-requested gait velocity before ActorFrameData
        // consumes the movement queue. All fixed Jolt steps in this rendered
        // frame then see the same deterministic target.
        for (auto& [ref, entry] : mPassiveRagdolls)
        {
            if (!entry->mPowered)
                continue;
            const auto actor = mActors.find(ref);
            if (actor == mActors.end())
            {
                entry->clearPendingBalanceIntent("actor-queue-unavailable");
                entry->failPoweredControl(__LINE__);
            }
            else if (!entry->captureLocomotionTarget(*actor->second, dt, mJoltStepSerial, frameNumber))
                entry->failPoweredControl(__LINE__);
#ifdef OPENMW_RAGDOLL_DEV_API
            else if (RagdollCore::tuningText("OPENMW_RAGDOLL_ANIMATION_INPUT_TRACE") && entry->mAnimationInputSerial <= 3600)
            {
                const auto raw = entry->mRawTargetHorizontalVelocity;
                Log(Debug::Info) << std::dec << std::setprecision(17)
                    << "RAGDOLL_ANIMATION_RAW schema=1 player=" << (entry->getPtr() == MWMechanics::getPlayer())
                    << " actor=" << entry->getPtr().getCellRef().getRefId()
                    << " serial=" << entry->mAnimationInputSerial << " next_step=" << mJoltStepSerial
                    << " previous_known=" << entry->mPreviousMotorTargetPose.has_value()
                    << " render=" << frameNumber << " raw=" << raw.GetX() << ',' << raw.GetY() << ',' << raw.GetZ()
                    << " interrupted=" << entry->mLocomotionInterrupted << " render_dt=" << dt;
            }
#endif
        }

        if (skipSimulation)
        {
            mTaskScheduler->resetSimulation(mActors);
            // A discard frame accompanies world/cell changes. Do not advance
            // dynamic Jolt bodies through stale geometry or catch this time up
            // on the following frame.
            mTimeAccumJolt = 0.0f;
        }
        else
        {
            std::vector<Simulation>& simulations = mSimulations[mSimulationsCounter++ % mSimulations.size()];
            prepareSimulation(mTimeAccum >= mPhysicsDt, simulations);

            // Runs world simulation for required steps, modifies mTimeAccum
            mTaskScheduler->applyQueuedMovements(mTimeAccum, simulations, frameStart, frameNumber, stats);
            // Always synchronize MovementSolver before updatePtrHolders() and
            // mPhysicsSystem.Update() so worker ray/shape casts and SetPosition
            // writes never race against main-thread Jolt mutations (even when
            // mPassiveRagdolls is empty).
            mTaskScheduler->syncSimulation();
        }

        // Synchronize/commit all transform updates for actors and objects
        updatePtrHolders();

        // Run dynamic body sim, broadphase updates etc. Drop excess backlog
        // rather than allowing a slow frame or crowded 8-16 ragdoll battle to
        // create a multi-second catch-up spiral on the next frame.
        const unsigned maxJoltStepsPerFrame = mPassiveRagdolls.size() >= 6 ? 3u : 4u;
        unsigned joltSteps = 0;
        while (!skipSimulation && mTimeAccumJolt >= mPhysicsDt && joltSteps < maxJoltStepsPerFrame)
        {
            ++joltSteps;
            mTimeAccumJolt -= mPhysicsDt;
            ++sShoulderStep;
            for (auto& [_, entry] : mPassiveRagdolls)
                probeShoulderStep(*entry, mPhysicsSystem, 0, mPhysicsDt);
#ifdef OPENMW_RAGDOLL_DEV_API
            traceStepDiagnostics("input", dt, frameNumber, joltSteps);
#endif
            stepPendingShoves(mPhysicsDt);
            stepBodyRams(mPhysicsDt);
            stepKicks(mPhysicsDt);
            stepArmAbsTrace(mPhysicsDt);
            stepDeathDrag(mPhysicsDt);
            stepDeathLimits(mPhysicsDt);
            stepLodges(mPhysicsDt);
            stepNetPuppet();

            // PGC-03 D13: the nearest other body within 70 units of each
            // powered one (last step's situations), for a hand to catch.
            for (auto& [ref, entry] : mPassiveRagdolls)
            {
                entry->mPersonNear.reset();
                if (!entry->mPowered || !entry->mSituationKnown)
                    continue;
                float nearest = 70.0f;
                for (auto& [otherRef, other] : mPassiveRagdolls)
                {
                    if (other.get() == entry.get() || !other->mSituationKnown)
                        continue;
                    const JPH::Vec3 d(other->mSituationCom - entry->mSituationCom);
                    const float flat = std::hypot(d.GetX(), d.GetY());
                    if (flat > 1.0f && flat < nearest && std::abs(d.GetZ()) < 60.0f)
                    {
                        nearest = flat;
                        const JPH::Vec3 facing(-d.GetX() / flat, -d.GetY() / flat, 0.0f);
                        entry->mPersonNear = std::make_pair(
                            other->mSituationCom + JPH::RVec3(facing * 14.0f) + JPH::RVec3(0.0, 0.0, 22.0), facing);
                    }
                }
            }

            // Stage 1: per-entry pre-physics actuation (gait, arms, balance, upright).
            // Precompute unarmedStance() and mSurfaceWaterWalk on the main thread once per
            // substep before Stage 3 so Jolt worker threads in contacts.cpp only read cached
            // stance values and mSurfaceQuery skips repeated WaterWalking magic-effect lookups.
            for (auto& [ref, entry] : mPassiveRagdolls)
            {
                (void)entry->unarmedStance();
                const MWWorld::Ptr actorPtr = entry->getPtr();
                entry->mSurfaceWaterWalk = !actorPtr.isEmpty() && actorPtr.getClass().isActor()
                    && actorPtr.getClass()
                           .getCreatureStats(actorPtr)
                           .getMagicEffects()
                           .getOrDefault(ESM::MagicEffect::WaterWalking)
                           .getMagnitude()
                        > 0.0f;
                stepPrePhysicsEntryActuation(ref, *entry, joltSteps == 1);
            }
#ifdef OPENMW_RAGDOLL_DEV_API
            traceStepDiagnostics("applied", dt, frameNumber, joltSteps);
#endif
            // Stage 2: post-apply finalize (Balance V3, motion record, reaction limits, sweep snapshots).
            stepPrePhysicsPostApply();

            // Stage 3: Jolt rigid-body integration step.
            const auto updateError
                = mPhysicsSystem.Update(mPhysicsDt, cCollisionSteps, mMemoryAllocator.get(), mPhysicsJobSystem.get());
            for (auto& [_, entry] : mPassiveRagdolls)
                probeShoulderStep(*entry, mPhysicsSystem, 3, mPhysicsDt);
            for (auto& [_, entry] : mPassiveRagdolls)
                entry->restoreReactionMotors();
            if (mPassiveRagdollProfile)
                for (auto& [_, entry] : mPassiveRagdolls)
                    entry->captureBalanceStep(mPhysicsSystem,
                        entry->mRuntimeProfile ? entry->mRuntimeProfile->mActiveController
                                               : mPassiveRagdollProfile->mActiveController, updateError);

            // Stage 4: post-physics impacts, weapon/fist strikes, clashes, and telemetry.
            // Snapshot keys and defer snipe promotions so On-Strike enchantments,
            // AoE spell blows, or teleports cannot invalidate iterators mid-loop.
            std::vector<const MWWorld::LiveCellRefBase*> stage4Refs;
            stage4Refs.reserve(mPassiveRagdolls.size());
            for (const auto& [ref, _] : mPassiveRagdolls)
                stage4Refs.push_back(ref);
            struct Stage4Guard
            {
                bool& mFlag;
                explicit Stage4Guard(bool& f)
                    : mFlag(f)
                {
                    mFlag = true;
                }
                ~Stage4Guard() { mFlag = false; }
            };
            {
                Stage4Guard guard(mInStage4Combat);
                for (const MWWorld::LiveCellRefBase* ref : stage4Refs)
                {
                    auto entryIt = mPassiveRagdolls.find(ref);
                    if (entryIt == mPassiveRagdolls.end())
                        continue;
                    PassiveRagdollEntry* entry = entryIt->second.get();
                    // NET-01: the puppet's weapon strikes in the remote game; here
                    // it only blocks and clashes.
                    const bool netPuppet = isNetPuppetEntry(*entry);
                    if (!netPuppet)
                    {
                        updateCreatureEvades(*entry);
                        strikeCapsuleActors(*entry);
                        // Re-validate entry after capsule strike (on-strike effects may remove/teleport).
                        entryIt = mPassiveRagdolls.find(ref);
                        if (entryIt == mPassiveRagdolls.end())
                            continue;
                        entry = entryIt->second.get();
                        sweepWeaponAgainstRagdolls(*entry);
                        sweepFistsAgainstRagdolls(*entry);
                    }
                    const auto strikes = entry->consumeWeaponContacts(mPhysicsSystem);
                    if (!netPuppet)
                        stepPostPhysicsWorldImpacts(*entry);
                    stepPostPhysicsContactSeparation(*entry);

                    for (const auto& strike : strikes)
                    {
                        entryIt = mPassiveRagdolls.find(ref);
                        if (entryIt == mPassiveRagdolls.end())
                            break;
                        entry = entryIt->second.get();
                        if (netPuppet || !strike.targetActorIdentity())
                            continue;
                        const auto target = std::find_if(mPassiveRagdolls.begin(), mPassiveRagdolls.end(),
                            [&](const auto& candidate) {
                                return candidate.second->mSerial == *strike.targetActorIdentity();
                            });
                        if (target == mPassiveRagdolls.end())
                            continue;
                        // DMG-01 stale-generation rejection: an event resolved
                        // against a body that no longer exists must not apply its
                        // region to the fresh body that inherited the actor.
                        if (!strike.matchesGeneration(target->second->mSerial))
                            continue;
                        MWWorld::Ptr attacker = entry->getPtr();
                        MWWorld::Ptr victim = target->second->getPtr();
                        if (attacker.isEmpty() || victim.isEmpty())
                            continue;
                        MWWorld::InventoryStore& inventory = attacker.getClass().getInventoryStore(attacker);
                        const auto equipped = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                        // An empty record is a bare-fist strike: there is no weapon
                        // to match, the physical fist contact itself is the blow.
                        const bool unarmedStrike = strike.weaponRecordId().empty();
                        if (!unarmedStrike
                            && (equipped == inventory.end()
                                || equipped->getCellRef().getRefId().serializeText() != strike.weaponRecordId()))
                            continue;

                        // Corpse strike: wake ragdoll, apply momentum, wounds & blood, skip living-combat rules.
                        if (!target->second->mPowered
                            || (victim.getClass().isActor() && victim.getClass().getCreatureStats(victim).isDead()))
                        {
                            stepPostPhysicsCorpseStrike(*entry, *target->second, attacker, victim, strike, unarmedStrike);
                            continue;
                        }

                        // Blade-on-blade / blade-on-shield parry & clash bounce.
                        if (resolveWeaponOrShieldClash(*entry, *target->second, attacker, victim, strike, unarmedStrike))
                            continue;

                        // Living body contact: defense classification, damage, wounds, and physical reaction.
                        resolveBodyStrikeContact(*entry, *target->second, attacker, victim, strike, unarmedStrike);
                    }

                    entryIt = mPassiveRagdolls.find(ref);
                    if (entryIt != mPassiveRagdolls.end())
                        stepPostPhysicsEntryTelemetry(*entryIt->second);
                }
            }
            if (!mDeferredSnipePromotions.empty())
            {
                auto deferred = std::move(mDeferredSnipePromotions);
                mDeferredSnipePromotions.clear();
                for (const auto& item : deferred)
                    queueSpellBlow(item.mTarget, item.mCaster, item.mFamily, item.mMagnitude);
            }

#ifdef OPENMW_RAGDOLL_DEV_API
            traceStepDiagnostics("observed", dt, frameNumber, joltSteps);
#endif
            recordPassiveRagdollReplayFrame();
            captureNetPlayerPose();
            recordManualDiagnosticsFrame();
            ++mJoltStepSerial;
        }
        if (joltSteps == maxJoltStepsPerFrame && mTimeAccumJolt >= mPhysicsDt)
            mTimeAccumJolt = std::fmod(mTimeAccumJolt, mPhysicsDt);

#ifdef JPH_PROFILE_ENABLED
        JPH_PROFILE_NEXTFRAME();
#endif
    }
}
