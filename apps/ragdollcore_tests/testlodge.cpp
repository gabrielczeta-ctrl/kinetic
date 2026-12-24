#include <ragdollcore/lodge.hpp>

#include <Jolt/Math/Quat.h>

#include <cmath>

#include <gtest/gtest.h>

namespace
{
    using namespace RagdollCore;

    LodgeSettings on()
    {
        LodgeSettings s;
        s.mStab = s.mChop = s.mPass = true;
        return s;
    }

    LodgeInput blow(BlowKind kind, BodyContactOutcome outcome, float damage, float vn, float vt, float hardness = 0.0f)
    {
        LodgeInput input;
        input.mKind = kind;
        input.mOutcome = outcome;
        input.mDamage = damage;
        input.mNormalSpeed = vn;
        input.mTangentSpeed = vt;
        input.mHardness = hardness;
        input.mCarriedMass = 1.6f;
        return input;
    }

    TEST(RagdollCoreLodge, offPlansNothing)
    {
        const LodgeSettings off;
        EXPECT_EQ(planLodge(blow(BlowKind::Point, BodyContactOutcome::Bite, 20, 600, 50), off).mKind, LodgeKind::None);
        EXPECT_EQ(planLodge(blow(BlowKind::Edge, BodyContactOutcome::Bite, 20, 600, 50), off).mKind, LodgeKind::None);
        EXPECT_EQ(planLodge(blow(BlowKind::Edge, BodyContactOutcome::Cleave, 20, 600, 900), off).mKind, LodgeKind::None);
    }

    TEST(RagdollCoreLodge, aPaidPointGoesInAsDeepAsItsDamage)
    {
        const auto poke = planLodge(blow(BlowKind::Point, BodyContactOutcome::Bite, 5, 400, 30), on());
        const auto thrust = planLodge(blow(BlowKind::Point, BodyContactOutcome::Bite, 25, 900, 30), on());
        const auto huge = planLodge(blow(BlowKind::Point, BodyContactOutcome::Bite, 200, 900, 30), on());
        EXPECT_EQ(poke.mKind, LodgeKind::Stab);
        EXPECT_FLOAT_EQ(poke.mDepth, 3.0f);
        EXPECT_FLOAT_EQ(thrust.mDepth, 15.0f);
        EXPECT_FLOAT_EQ(huge.mDepth, 20.0f);
        // Through armour that it paid through, too (a stop that hurt).
        EXPECT_EQ(planLodge(blow(BlowKind::Point, BodyContactOutcome::Stop, 8, 900, 30, 0.9f), on()).mKind,
            LodgeKind::Stab);
        // Nothing paid, or a skid: nothing.
        EXPECT_EQ(planLodge(blow(BlowKind::Point, BodyContactOutcome::Bite, 0, 900, 30), on()).mKind, LodgeKind::None);
        EXPECT_EQ(planLodge(blow(BlowKind::Point, BodyContactOutcome::Glance, 5, 100, 900), on()).mKind,
            LodgeKind::None);
    }

    TEST(RagdollCoreLodge, aSquareEdgeLodgesADrawnOnePasses)
    {
        const auto chop = planLodge(blow(BlowKind::Edge, BodyContactOutcome::Bite, 20, 800, 200), on());
        EXPECT_EQ(chop.mKind, LodgeKind::Chop);
        EXPECT_FLOAT_EQ(chop.mDepth, 5.0f);
        EXPECT_GT(chop.mHold, 0.0f);
        const auto drawn = planLodge(blow(BlowKind::Edge, BodyContactOutcome::Bite, 20, 300, 900), on());
        EXPECT_EQ(drawn.mKind, LodgeKind::Pass);
        EXPECT_FLOAT_EQ(drawn.mDragImpulse, 1.6f * 900.0f * 0.5f);
        const auto cleave = planLodge(blow(BlowKind::Edge, BodyContactOutcome::Cleave, 30, 1600, 300), on());
        EXPECT_EQ(cleave.mKind, LodgeKind::Pass);
        // The drag is capped.
        auto heavy = blow(BlowKind::Edge, BodyContactOutcome::Cleave, 30, 300, 2000);
        heavy.mCarriedMass = 8.0f;
        EXPECT_FLOAT_EQ(planLodge(heavy, on()).mDragImpulse, on().mPassDragCap);
    }

    TEST(RagdollCoreLodge, armourBluntAndStoppedEdgesKeepTheirOldWays)
    {
        EXPECT_EQ(planLodge(blow(BlowKind::Edge, BodyContactOutcome::Bite, 20, 800, 200, 0.6f), on()).mKind,
            LodgeKind::None);
        EXPECT_EQ(planLodge(blow(BlowKind::Edge, BodyContactOutcome::Stop, 20, 800, 200), on()).mKind, LodgeKind::None);
        EXPECT_EQ(planLodge(blow(BlowKind::Blunt, BodyContactOutcome::Stop, 20, 800, 200), on()).mKind,
            LodgeKind::None);
        EXPECT_EQ(planLodge(blow(BlowKind::Fist, BodyContactOutcome::Stop, 20, 800, 200), on()).mKind, LodgeKind::None);
    }

    LodgeStepInput pinned(JPH::Vec3 offset, JPH::Vec3 velocity, float age = 0.2f)
    {
        LodgeStepInput input;
        input.mOffset = offset;
        input.mAxis = JPH::Vec3::sAxisX();
        input.mRelativeVelocity = velocity;
        input.mEffectiveMass = 2.0f;
        input.mDepthMax = 10.0f;
        input.mAge = age;
        input.mHold = 1.5f;
        return input;
    }

    TEST(RagdollCoreLodge, thePinPullsBackOntoTheLineAndStopsSidewaysSpeed)
    {
        const auto step = stepLodge(pinned(JPH::Vec3(5, 2, 0), JPH::Vec3(0, 30, 0)), on());
        EXPECT_EQ(step.mRelease, LodgeRelease::Held);
        EXPECT_FLOAT_EQ(step.mDepth, 5.0f);
        EXPECT_FLOAT_EQ(step.mOffLine, 2.0f);
        EXPECT_LT(step.mImpulse.GetY(), 0.0f); // toward the line, against the speed
        EXPECT_FLOAT_EQ(step.mImpulse.GetX(), 0.0f); // at rest along it: no friction
        // On the line and still: nothing.
        EXPECT_TRUE(stepLodge(pinned(JPH::Vec3(5, 0, 0), JPH::Vec3::sZero()), on()).mImpulse.IsNearZero());
    }

    TEST(RagdollCoreLodge, frictionResistsSlidingAndGrowsWithDepth)
    {
        const auto shallow = stepLodge(pinned(JPH::Vec3(1, 0, 0), JPH::Vec3(-400, 0, 0)), on());
        const auto deep = stepLodge(pinned(JPH::Vec3(9, 0, 0), JPH::Vec3(-400, 0, 0)), on());
        EXPECT_GT(shallow.mImpulse.GetX(), 0.0f); // against the withdrawal
        EXPECT_GT(deep.mImpulse.GetX(), shallow.mImpulse.GetX());
        // Never more than stops the slide.
        const auto slow = stepLodge(pinned(JPH::Vec3(9, 0, 0), JPH::Vec3(-1, 0, 0)), on());
        EXPECT_FLOAT_EQ(slow.mImpulse.GetX(), 2.0f);
    }

    TEST(RagdollCoreLodge, itStopsAtTheDepthItEarned)
    {
        const auto past = stepLodge(pinned(JPH::Vec3(12, 0, 0), JPH::Vec3(300, 0, 0)), on());
        EXPECT_LT(past.mImpulse.GetX(), -2.0f * 300.0f + 1.0f); // the whole inward speed and some of the overshoot
    }

    TEST(RagdollCoreLodge, theForceIsCapped)
    {
        const auto step = stepLodge(pinned(JPH::Vec3(5, 11, 0), JPH::Vec3(0, 5000, 0)), on());
        EXPECT_NEAR(step.mImpulse.Length(), on().mPinForce / 60.0f, 0.5f);
    }

    TEST(RagdollCoreLodge, itLetsGoDrawnOutInTimeOrTorn)
    {
        EXPECT_EQ(stepLodge(pinned(JPH::Vec3(-2, 0, 0), JPH::Vec3::sZero()), on()).mRelease, LodgeRelease::Out);
        // Not in its first moments (it starts at the surface).
        EXPECT_EQ(stepLodge(pinned(JPH::Vec3(-2, 0, 0), JPH::Vec3::sZero(), 0.01f), on()).mRelease,
            LodgeRelease::Held);
        EXPECT_EQ(stepLodge(pinned(JPH::Vec3(5, 0, 0), JPH::Vec3::sZero(), 1.6f), on()).mRelease, LodgeRelease::Time);
        EXPECT_EQ(stepLodge(pinned(JPH::Vec3(5, 26, 0), JPH::Vec3::sZero()), on()).mRelease, LodgeRelease::Torn);
        auto broken = pinned(JPH::Vec3(5, 0, 0), JPH::Vec3::sZero());
        broken.mAxis = JPH::Vec3::sZero();
        EXPECT_EQ(stepLodge(broken, on()).mRelease, LodgeRelease::Torn);
    }

    // Two free rigid bodies as plain numbers: a light blade struck off its
    // centre, and a heavy struck body.
    struct PlainBody
    {
        JPH::Vec3 mPos = JPH::Vec3::sZero();
        JPH::Vec3 mVel = JPH::Vec3::sZero();
        JPH::Quat mRot = JPH::Quat::sIdentity();
        JPH::Vec3 mAngVel = JPH::Vec3::sZero();
        float mMass = 1.0f;
        JPH::Vec3 mInertia = JPH::Vec3(100.0f, 100.0f, 100.0f);
        JPH::Vec3 mLocalPoint = JPH::Vec3::sZero();

        JPH::Vec3 pointWorld() const { return mPos + mRot * mLocalPoint; }
        JPH::Vec3 pointVelocityAt(const JPH::Vec3& worldPoint) const
        {
            return mVel + mAngVel.Cross(worldPoint - mPos);
        }

        void applyImpulseAt(const JPH::Vec3& impulse, const JPH::Vec3& worldPoint)
        {
            mVel += impulse / mMass;
            const JPH::Vec3 lever = worldPoint - mPos;
            const JPH::Vec3 localTorque = mRot.Conjugated() * lever.Cross(impulse);
            const JPH::Vec3 localDelta(
                localTorque.GetX() / mInertia.GetX(),
                localTorque.GetY() / mInertia.GetY(),
                localTorque.GetZ() / mInertia.GetZ());
            mAngVel += mRot * localDelta;
        }

        float inversePointMass(const JPH::Vec3& worldPoint, const JPH::Vec3& unitDir) const
        {
            const JPH::Vec3 lever = worldPoint - mPos;
            const JPH::Vec3 localRxU = mRot.Conjugated() * lever.Cross(unitDir);
            return 1.0f / mMass
                + (localRxU.GetX() * localRxU.GetX()) / mInertia.GetX()
                + (localRxU.GetY() * localRxU.GetY()) / mInertia.GetY()
                + (localRxU.GetZ() * localRxU.GetZ()) / mInertia.GetZ();
        }

        void integrate(float dt)
        {
            mPos += mVel * dt;
            const float speed = mAngVel.Length();
            if (speed > 1e-6f)
                mRot = (JPH::Quat::sRotation(mAngVel / speed, speed * dt) * mRot).Normalized();
        }
    };

    float twoBodyPointMass(
        const PlainBody& a, const PlainBody& b, const JPH::Vec3& point, const JPH::Vec3& unitDir)
    {
        const float inv = a.inversePointMass(point, unitDir) + b.inversePointMass(point, unitDir);
        return inv > 0.0f ? 1.0f / inv : 0.0f;
    }

    PlainBody makeLightBlade()
    {
        // Longsword: 1.6 kg, 60 u long along Y (rod inertia m*L^2/12 = 480),
        // chop edge contact 20 u off its centre toward the tip.
        PlainBody blade;
        blade.mMass = 1.6f;
        blade.mInertia = JPH::Vec3(480.0f, 12.0f, 480.0f);
        blade.mLocalPoint = JPH::Vec3(0.0f, 20.0f, 0.0f);
        blade.mPos = JPH::Vec3(3.0f, -20.0f, 0.0f); // edge starts at (3, 0, 0): 3 u deep on +X
        return blade;
    }

    PlainBody makeHeavyBody()
    {
        // Victim torso: 15 kg, contact at local origin (0, 0, 0).
        PlainBody body;
        body.mMass = 15.0f;
        body.mInertia = JPH::Vec3(1500.0f, 1500.0f, 1500.0f);
        return body;
    }

    TEST(RagdollCoreLodge, todayFormulaOvershootsAndFlipsSignEveryStep)
    {
        const LodgeSettings s = on();
        constexpr float dt = 1.0f / 60.0f;
        PlainBody blade = makeLightBlade();
        PlainBody body = makeHeavyBody();
        // Small sideways speed across the blade flat (+Z) at contact.
        blade.mVel = JPH::Vec3(0.0f, 0.0f, 20.0f);

        const float weaponWithArm = blade.mMass + s.mArmMass; // 13.6 kg
        const float linearEffectiveMass = body.mMass * weaponWithArm / (body.mMass + weaponWithArm);
        const float truePointMass
            = twoBodyPointMass(blade, body, blade.pointWorld(), JPH::Vec3::sAxisZ());
        // True point mass is far smaller than today's reduced mass (0.656 vs 7.133 kg).
        EXPECT_NEAR(linearEffectiveMass, 7.133f, 0.01f);
        EXPECT_NEAR(truePointMass, 0.656f, 0.01f);

        int flips = 0;
        int stepsHeld = 0;
        const JPH::Vec3 startPoint = blade.pointWorld();
        float prevVz = blade.pointVelocityAt(startPoint).GetZ() - body.pointVelocityAt(startPoint).GetZ();
        for (int i = 0; i < 6; ++i)
        {
            const JPH::Vec3 edgePoint = blade.pointWorld();
            const JPH::Vec3 entryPoint = body.pointWorld();
            LodgeStepInput input;
            input.mOffset = edgePoint - entryPoint;
            input.mAxis = body.mRot * JPH::Vec3::sAxisX();
            input.mRelativeVelocity = blade.pointVelocityAt(edgePoint) - body.pointVelocityAt(edgePoint);
            input.mEffectiveMass = linearEffectiveMass;
            input.mDepthMax = 5.0f;
            input.mAge = i * dt;
            input.mHold = s.mChopHold;
            input.mDt = dt;

            const LodgeStep step = stepLodge(input, s);
            if (step.mRelease != LodgeRelease::Held)
                break;
            ++stepsHeld;
            blade.applyImpulseAt(step.mImpulse, edgePoint);
            body.applyImpulseAt(-step.mImpulse, edgePoint);
            blade.integrate(dt);
            body.integrate(dt);

            const JPH::Vec3 nextPoint = blade.pointWorld();
            const float vz = blade.pointVelocityAt(nextPoint).GetZ() - body.pointVelocityAt(nextPoint).GetZ();
            if (prevVz * vz < 0.0f)
                ++flips;
            prevVz = vz;
        }
        // Every held step flips the sign of the sideways speed before it tears out.
        EXPECT_GE(stepsHeld, 2);
        EXPECT_EQ(flips, stepsHeld);
    }

    float sidewaysPointMassFor(const PlainBody& blade, const PlainBody& body, const JPH::Vec3& point,
        const LodgeStepInput& input, const LodgeSettings& s)
    {
        const JPH::Vec3 axisDir = input.mAxis.Normalized();
        const float dt = input.mDt > 1e-5f ? input.mDt : 1.0f / 60.0f;
        const float pull = std::clamp(s.mPinPull, 0.0f, 1.0f);
        const JPH::Vec3 off = input.mOffset - axisDir * input.mOffset.Dot(axisDir);
        const JPH::Vec3 across = input.mRelativeVelocity - axisDir * input.mRelativeVelocity.Dot(axisDir);
        const JPH::Vec3 sidePush = off * (pull / dt) + across;
        float best = 0.0f;
        const auto consider = [&](const JPH::Vec3& v) {
            const float lenSq = v.LengthSq();
            if (lenSq > 1e-8f)
            {
                const float m = twoBodyPointMass(blade, body, point, v / std::sqrt(lenSq));
                if (m > 0.0f && (best <= 0.0f || m < best))
                    best = m;
            }
        };
        consider(sidePush);
        consider(across);
        consider(off);
        return best;
    }

    TEST(RagdollCoreLodge, pointMassCancelsSpeedAndFrictionWithoutOvershoot)
    {
        const LodgeSettings s = on();
        constexpr float dt = 1.0f / 60.0f;
        PlainBody blade = makeLightBlade();
        PlainBody body = makeHeavyBody();
        // Sideways speed (+Z) and slow withdrawal (-X) on the line (off = 0).
        blade.mVel = JPH::Vec3(-25.0f, 0.0f, 120.0f);

        const float linearEffectiveMass
            = body.mMass * (blade.mMass + s.mArmMass) / (body.mMass + blade.mMass + s.mArmMass);

        float maxOffLine = 0.0f;
        int signFlips = 0;
        const JPH::Vec3 startPoint = blade.pointWorld();
        float prevVz = blade.pointVelocityAt(startPoint).GetZ() - body.pointVelocityAt(startPoint).GetZ();
        for (int i = 0; i < 30; ++i)
        {
            const JPH::Vec3 edgePoint = blade.pointWorld();
            const JPH::Vec3 entryPoint = body.pointWorld();
            const JPH::Vec3 axis = body.mRot * JPH::Vec3::sAxisX();
            LodgeStepInput input;
            input.mOffset = edgePoint - entryPoint;
            input.mAxis = axis;
            input.mRelativeVelocity = blade.pointVelocityAt(edgePoint) - body.pointVelocityAt(edgePoint);
            input.mEffectiveMass = linearEffectiveMass;
            input.mAlongPointMass = twoBodyPointMass(blade, body, edgePoint, axis);
            input.mSidewaysPointMass = sidewaysPointMassFor(blade, body, edgePoint, input, s);
            input.mDepthMax = 5.0f;
            input.mAge = i * dt;
            input.mHold = s.mChopHold;
            input.mDt = dt;

            const LodgeStep step = stepLodge(input, s);
            ASSERT_EQ(step.mRelease, LodgeRelease::Held);
            maxOffLine = std::max(maxOffLine, step.mOffLine);

            blade.applyImpulseAt(step.mImpulse, edgePoint);
            body.applyImpulseAt(-step.mImpulse, edgePoint);
            const JPH::Vec3 postRel = blade.pointVelocityAt(edgePoint) - body.pointVelocityAt(edgePoint);
            if (i == 0)
            {
                // First step on the line: never more than cancels sideways or sliding speed.
                EXPECT_NEAR(postRel.GetZ(), 0.0f, 1e-3f);
                EXPECT_NEAR(postRel.Dot(axis), 0.0f, 1e-3f);
            }
            blade.integrate(dt);
            body.integrate(dt);

            const JPH::Vec3 nextPoint = blade.pointWorld();
            const float vz = (blade.pointVelocityAt(nextPoint) - body.pointVelocityAt(nextPoint)).GetZ();
            if (std::abs(prevVz) > 5.0f && std::abs(vz) > 5.0f && prevVz * vz < 0.0f)
                ++signFlips;
            prevVz = vz;
        }
        EXPECT_EQ(signFlips, 0);
        EXPECT_LT(maxOffLine, 1.0f);

        // Uses the smaller of mEffectiveMass and the point mass.
        auto smallEff = pinned(JPH::Vec3(5, 0, 0), JPH::Vec3(0, 100, 0));
        smallEff.mEffectiveMass = 0.4f;
        smallEff.mSidewaysPointMass = 2.0f;
        EXPECT_NEAR(stepLodge(smallEff, s).mImpulse.GetY(), -40.0f, 1e-3f);
    }

    TEST(RagdollCoreLodge, steadyArmPullStaysOnLineAndDepthStopHolds)
    {
        const LodgeSettings s = on();
        constexpr float dt = 1.0f / 60.0f;
        PlainBody blade = makeLightBlade();
        PlainBody body = makeHeavyBody();
        const float linearEffectiveMass
            = body.mMass * (blade.mMass + s.mArmMass) / (body.mMass + blade.mMass + s.mArmMass);

        // Steady arm pull sideways (+Z) and pushing inward (+X) against the
        // depth stop (mDepthMax = 5 u) for the full 0.5 s chop hold.
        const JPH::Vec3 steadyArmForce(2000.0f, 0.0f, 1500.0f);
        float maxOffLine = 0.0f;
        float maxDepth = 0.0f;
        int consecutiveFlips = 0;
        bool lastFlipped = false;
        float prevVz = 0.0f;

        for (int i = 0; i < 30; ++i)
        {
            const JPH::Vec3 edgePoint = blade.pointWorld();
            const JPH::Vec3 entryPoint = body.pointWorld();
            const JPH::Vec3 axis = body.mRot * JPH::Vec3::sAxisX();
            LodgeStepInput input;
            input.mOffset = edgePoint - entryPoint;
            input.mAxis = axis;
            input.mRelativeVelocity = blade.pointVelocityAt(edgePoint) - body.pointVelocityAt(edgePoint);
            input.mEffectiveMass = linearEffectiveMass;
            input.mAlongPointMass = twoBodyPointMass(blade, body, edgePoint, axis);
            input.mSidewaysPointMass = sidewaysPointMassFor(blade, body, edgePoint, input, s);
            input.mDepthMax = 5.0f;
            input.mAge = i * dt;
            input.mHold = s.mChopHold;
            input.mDt = dt;

            const LodgeStep step = stepLodge(input, s);
            ASSERT_EQ(step.mRelease, LodgeRelease::Held) << "released at step " << i;
            maxOffLine = std::max(maxOffLine, step.mOffLine);
            maxDepth = std::max(maxDepth, step.mDepth);

            blade.applyImpulseAt(step.mImpulse, edgePoint);
            body.applyImpulseAt(-step.mImpulse, edgePoint);
            // Apply steady arm pull on the blade during the step.
            blade.mVel += (steadyArmForce / blade.mMass) * dt;
            blade.integrate(dt);
            body.integrate(dt);

            const JPH::Vec3 nextPoint = blade.pointWorld();
            const float vz = (blade.pointVelocityAt(nextPoint) - body.pointVelocityAt(nextPoint)).GetZ();
            const bool flipped = i > 1 && prevVz * vz < -1.0f;
            if (flipped && lastFlipped)
                ++consecutiveFlips;
            lastFlipped = flipped;
            prevVz = vz;
        }
        // Unconstrained, 2000 kg u/s^2 on 1.6 kg moves > 150 u in 0.5 s;
        // the pin keeps it within 6 u of the line and the depth stop holds.
        EXPECT_LE(maxOffLine, 6.0f);
        EXPECT_GT(maxDepth, 5.0f);
        EXPECT_LE(maxDepth, 8.5f);
        EXPECT_EQ(consecutiveFlips, 0);
    }
}
