#include <ragdollcore/scenario.hpp>
#include <ragdollcore/tuning.hpp>
#include <ragdollcore/unitmodel.hpp>

// clang-format off
#include <Jolt/Jolt.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
// clang-format on

#include <cmath>
#include <cstdlib>
#include <string>
#include <unordered_map>

namespace RagdollCore
{
    namespace
    {
        struct BodyDefinition
        {
            const char* mName;
            const char* mParent;
            JPH::Vec3 mPosition;
        };

        BodyProfile makeBody(const std::string& name, const char* parent, float massFraction, std::uint32_t group)
        {
            BodyProfile body;
            body.mName = name;
            body.mBone = name;
            if (parent != nullptr)
                body.mParentBody = parent;
            body.mMassFraction = massFraction;
            body.mSelfCollisionGroup = group;
            return body;
        }

        ShapeProfile fittedCapsule(float radius, float halfHeight, const std::string& fitToBone)
        {
            ShapeProfile shape;
            shape.mType = ShapeType::Capsule;
            shape.mRadius = radius;
            shape.mHalfHeight = halfHeight;
            shape.mFitToBone = fitToBone;
            return shape;
        }

        ShapeProfile box(float x, float y, float z)
        {
            ShapeProfile shape;
            shape.mType = ShapeType::Box;
            shape.mHalfExtents = JPH::Vec3(x, y, z);
            return shape;
        }

        ShapeProfile sphere(float radius)
        {
            ShapeProfile shape;
            shape.mType = ShapeType::Sphere;
            shape.mRadius = radius;
            return shape;
        }

        ConstraintProfile swingTwist(float normalHalfCone, float planeHalfCone, float twistMin, float twistMax,
            float motorFrequency, float motorDamping, float motorTorque)
        {
            ConstraintProfile constraint;
            constraint.mType = ConstraintType::SwingTwist;
            constraint.mDeriveFrameFromSkeleton = true;
            constraint.mNormalHalfConeAngle = normalHalfCone;
            constraint.mPlaneHalfConeAngle = planeHalfCone;
            constraint.mTwistMinAngle = twistMin;
            constraint.mTwistMaxAngle = twistMax;
            constraint.mMotor.mFrequency = motorFrequency;
            constraint.mMotor.mDamping = motorDamping;
            constraint.mMotor.mMaximumTorque = motorTorque;
            return constraint;
        }

        ConstraintProfile hinge(
            float minAngle, float maxAngle, float motorFrequency, float motorDamping, float motorTorque)
        {
            ConstraintProfile constraint;
            constraint.mType = ConstraintType::Hinge;
            constraint.mDeriveFrameFromSkeleton = true;
            constraint.mHingeMinAngle = minAngle;
            constraint.mHingeMaxAngle = maxAngle;
            constraint.mMotor.mFrequency = motorFrequency;
            constraint.mMotor.mDamping = motorDamping;
            constraint.mMotor.mMaximumTorque = motorTorque;
            return constraint;
        }

        // Body order matches humanoid-v1.yaml. Positions are world units in
        // actor-root space; the character faces +Y with +X to its right.
        const BodyDefinition sHumanoidBodies[] = {
            { "pelvis", nullptr, JPH::Vec3(0.0f, 0.0f, 66.0f) },
            { "spine", "pelvis", JPH::Vec3(0.0f, 0.0f, 72.0f) },
            { "spine1", "spine", JPH::Vec3(0.0f, 0.0f, 82.0f) },
            { "spine2", "spine1", JPH::Vec3(0.0f, 0.0f, 92.0f) },
            { "neck", "spine2", JPH::Vec3(0.0f, 0.0f, 104.0f) },
            { "head", "neck", JPH::Vec3(0.0f, 0.0f, 112.0f) },
            { "left_clavicle", "spine2", JPH::Vec3(-5.0f, 0.0f, 100.0f) },
            { "left_upper_arm", "left_clavicle", JPH::Vec3(-17.0f, 0.0f, 100.0f) },
            { "left_forearm", "left_upper_arm", JPH::Vec3(-17.0f, 0.0f, 81.0f) },
            { "left_hand", "left_forearm", JPH::Vec3(-17.0f, 0.0f, 64.0f) },
            { "right_clavicle", "spine2", JPH::Vec3(5.0f, 0.0f, 100.0f) },
            { "right_upper_arm", "right_clavicle", JPH::Vec3(17.0f, 0.0f, 100.0f) },
            { "right_forearm", "right_upper_arm", JPH::Vec3(17.0f, 0.0f, 81.0f) },
            { "right_hand", "right_forearm", JPH::Vec3(17.0f, 0.0f, 64.0f) },
            { "left_thigh", "pelvis", JPH::Vec3(-8.0f, 0.0f, 62.0f) },
            { "left_calf", "left_thigh", JPH::Vec3(-8.0f, 0.0f, 33.0f) },
            { "left_foot", "left_calf", JPH::Vec3(-8.0f, 0.0f, 2.5f) },
            { "right_thigh", "pelvis", JPH::Vec3(8.0f, 0.0f, 62.0f) },
            { "right_calf", "right_thigh", JPH::Vec3(8.0f, 0.0f, 33.0f) },
            { "right_foot", "right_calf", JPH::Vec3(8.0f, 0.0f, 2.5f) },
        };
    }

    void configureScenarioPhysics(JPH::PhysicsSystem& physics, std::uint32_t velocitySteps)
    {
        JPH::PhysicsSettings settings = physics.GetPhysicsSettings();
        if (velocitySteps != 0)
            settings.mNumVelocitySteps = velocitySteps;
        constexpr float unitScale = UnitModel::UnitsPerMeter;
        constexpr float unitScaleSquared = unitScale * unitScale;
        settings.mSpeculativeContactDistance *= unitScale;
        settings.mPenetrationSlop *= unitScale;
        settings.mManifoldTolerance *= unitScale;
        settings.mMaxPenetrationDistance *= unitScale;
        settings.mBodyPairCacheMaxDeltaPositionSq *= unitScaleSquared;
        settings.mContactPointPreserveLambdaMaxDistSq *= unitScaleSquared;
        settings.mMinVelocityForRestitution *= unitScale;
        settings.mPointVelocitySleepThreshold *= unitScale;
        if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_PHYS_MANIFOLD"); !(text && std::atoi(text) != 0))
            settings.mUseManifoldReduction = false;
        if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_PHYS_ACTIVE_EDGES"); text && std::atoi(text) == 0)
            settings.mCheckActiveEdges = false;
        if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_PHYS_SLOP"))
        {
            const float slop = std::strtof(text, nullptr);
            if (std::isfinite(slop) && slop >= 0.0f)
                settings.mPenetrationSlop = slop;
        }
        physics.SetPhysicsSettings(settings);
    }

    SkeletonDescriptor makeScenarioHumanoidSkeleton()
    {
        SkeletonDescriptor skeleton;
        skeleton.mId = "scenario_humanoid";
        std::unordered_map<std::string, int> indices;
        for (const BodyDefinition& definition : sHumanoidBodies)
        {
            SkeletonBone bone;
            bone.mName = definition.mName;
            bone.mParent = definition.mParent == nullptr ? -1 : indices.at(definition.mParent);
            bone.mModelTransform.mTranslation = definition.mPosition;
            indices.emplace(bone.mName, static_cast<int>(skeleton.mBones.size()));
            skeleton.mBones.push_back(std::move(bone));
        }
        return skeleton;
    }

    RagdollProfile makeScenarioHumanoidProfile()
    {
        RagdollProfile profile;
        profile.mId = "scenario_humanoid_v1";

        BodyProfile pelvis = makeBody("pelvis", nullptr, 0.142f, 30);
        pelvis.mShape = box(8.0f, 11.0f, 7.0f);
        pelvis.mMaterial.mLinearDamping = 0.12f;
        pelvis.mMaterial.mAngularDamping = 0.18f;
        profile.mBodies.push_back(pelvis);

        BodyProfile spine = makeBody("spine", "pelvis", 0.100f, 30);
        spine.mShape = fittedCapsule(7.0f, 5.0f, "spine1");
        spine.mConstraint = swingTwist(0.22f, 0.18f, -0.14f, 0.14f, 5.0f, 1.0f, 343023.969f);
        profile.mBodies.push_back(spine);

        BodyProfile spine1 = makeBody("spine1", "spine", 0.100f, 30);
        spine1.mShape = fittedCapsule(7.5f, 5.5f, "spine2");
        spine1.mConstraint = swingTwist(0.20f, 0.18f, -0.14f, 0.14f, 5.0f, 1.0f, 277184.438f);
        profile.mBodies.push_back(spine1);

        BodyProfile spine2 = makeBody("spine2", "spine1", 0.100f, 30);
        spine2.mShape = fittedCapsule(8.0f, 6.0f, "neck");
        spine2.mConstraint = swingTwist(0.24f, 0.20f, -0.18f, 0.18f, 5.0f, 1.0f, 211344.906f);
        profile.mBodies.push_back(spine2);

        BodyProfile neck = makeBody("neck", "spine2", 0.015f, 0);
        neck.mShape = fittedCapsule(3.0f, 2.5f, "head");
        neck.mConstraint = swingTwist(0.35f, 0.30f, -0.35f, 0.35f, 4.0f, 1.0f, 26665.0098f);
        profile.mBodies.push_back(neck);

        BodyProfile head = makeBody("head", "neck", 0.066f, 0);
        head.mShape = sphere(7.0f);
        head.mConstraint = swingTwist(0.30f, 0.28f, -0.30f, 0.30f, 4.0f, 1.0f, 21727.0449f);
        profile.mBodies.push_back(head);

        const auto addArm = [&](const std::string& side, std::uint32_t group) {
            const std::string clavicleName = side + "_clavicle";
            const std::string upperArmName = side + "_upper_arm";
            const std::string forearmName = side + "_forearm";
            const std::string handName = side + "_hand";

            BodyProfile clavicle = makeBody(clavicleName, "spine2", 0.020f, group);
            clavicle.mShape = fittedCapsule(2.5f, 5.0f, upperArmName);
            clavicle.mConstraint = swingTwist(0.25f, 0.20f, -0.15f, 0.15f, 4.0f, 1.0f, 92175.3438f);
            profile.mBodies.push_back(clavicle);

            BodyProfile upperArm = makeBody(upperArmName, clavicleName.c_str(), 0.028f, group);
            upperArm.mShape = fittedCapsule(3.0f, 8.0f, forearmName);
            upperArm.mConstraint = swingTwist(0.85f, 0.75f, -0.65f, 0.65f, 4.0f, 1.0f, 49379.6484f);
            upperArm.mConstraint->mFrameAxisBone = forearmName;
            profile.mBodies.push_back(upperArm);

            BodyProfile forearm = makeBody(forearmName, upperArmName.c_str(), 0.016f, group);
            forearm.mShape = fittedCapsule(2.4f, 7.0f, handName);
            forearm.mConstraint = hinge(-0.15f, 2.0f, 4.0f, 1.0f, 14484.6973f);
            profile.mBodies.push_back(forearm);

            BodyProfile hand = makeBody(handName, forearmName.c_str(), 0.006f, group);
            hand.mShape = box(3.0f, 4.5f, 1.8f);
            hand.mConstraint = swingTwist(0.45f, 0.35f, -0.30f, 0.30f, 4.0f, 1.0f, 1975.18604f);
            profile.mBodies.push_back(hand);
        };
        addArm("left", 10);
        addArm("right", 11);

        const auto addLeg = [&](const std::string& side, std::uint32_t group) {
            const std::string thighName = side + "_thigh";
            const std::string calfName = side + "_calf";
            const std::string footName = side + "_foot";

            BodyProfile thigh = makeBody(thighName, "pelvis", 0.100f, group);
            thigh.mShape = fittedCapsule(4.5f, 10.5f, calfName);
            thigh.mConstraint = swingTwist(0.65f, 0.90f, -0.60f, 0.60f, 4.0f, 1.0f, 822994.125f);
            thigh.mConstraint->mFrameAxisBone = calfName;
            profile.mBodies.push_back(thigh);

            BodyProfile calf = makeBody(calfName, thighName.c_str(), 0.0465f, group);
            calf.mShape = fittedCapsule(3.5f, 10.0f, footName);
            calf.mConstraint = hinge(-2.1f, 0.12f, 4.0f, 1.0f, 822994.125f);
            profile.mBodies.push_back(calf);

            BodyProfile foot = makeBody(footName, calfName.c_str(), 0.022f, group);
            static const auto footPlanarScale_tuned = RagdollCore::tuned<float>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SCENARIO_FOOT_PLANAR_SCALE");
                if (!text)
                    return 1.0f;
                const float parsed = std::strtof(text, nullptr);
                return std::isfinite(parsed) && parsed >= 0.5f && parsed <= 2.0f ? parsed : 1.0f;
            });
            static const auto& footPlanarScale = footPlanarScale_tuned.get();
            foot.mShape = box(4.0f * footPlanarScale, 8.0f * footPlanarScale, 2.5f);
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_FOOT_CAPSULE"); text && std::atoi(text) != 0)
            {
                foot.mShape = ShapeProfile{};
                foot.mShape.mType = ShapeType::Capsule;
                foot.mShape.mRadius = 2.5f;
                foot.mShape.mHalfHeight = 8.0f * footPlanarScale - 2.5f;
            }
            static const auto ankleTorqueScale_tuned = RagdollCore::tuned<float>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SCENARIO_ANKLE_TORQUE_SCALE");
                if (!text)
                    return 1.0f;
                const float parsed = std::strtof(text, nullptr);
                return std::isfinite(parsed) && parsed >= 0.5f && parsed <= 3.0f ? parsed : 1.0f;
            });
            static const auto& ankleTorqueScale = ankleTorqueScale_tuned.get();
            foot.mConstraint = swingTwist(0.32f, 0.25f, -0.18f, 0.18f, 4.0f, 1.0f, 329197.656f * ankleTorqueScale);
            profile.mBodies.push_back(foot);
        };
        addLeg("left", 20);
        addLeg("right", 21);

        profile.mLandmarks.mPelvis = "pelvis";
        profile.mLandmarks.mSpine = { "spine", "spine1", "spine2" };
        profile.mLandmarks.mHead = "head";
        profile.mLandmarks.mLeftHand = "left_hand";
        profile.mLandmarks.mRightHand = "right_hand";
        profile.mLandmarks.mLeftFoot = "left_foot";
        profile.mLandmarks.mRightFoot = "right_foot";

        profile.mActiveController = ActiveControllerProfile{};
        profile.mActiveController.mLocomotionRoute = LocomotionRoute::KinematicRoot;
        profile.mActiveController.mLocomotionSupportGraceDuration = 0.30f;
        profile.mActiveController.mAnimationAssistStanceAnchorCompliance = 0.40f;
        profile.mActiveController.mCenterOfMassFrequency = 0.5f;
        profile.mActiveController.mGait.mSwingLegMotorTorqueScale = 1.0f;
        return profile;
    }
}
