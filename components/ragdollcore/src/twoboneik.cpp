#include <ragdollcore/twoboneik.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>

namespace RagdollCore
{
    namespace
    {
        bool isFinite(float value)
        {
            return std::isfinite(value);
        }

        bool isFinite(JPH::RVec3Arg value)
        {
            return std::isfinite(value.GetX()) && std::isfinite(value.GetY()) && std::isfinite(value.GetZ());
        }

        bool isFinite(JPH::Vec3Arg value)
        {
            return isFinite(value.GetX()) && isFinite(value.GetY()) && isFinite(value.GetZ());
        }

        bool isFinite(JPH::QuatArg value)
        {
            return isFinite(value.GetX()) && isFinite(value.GetY()) && isFinite(value.GetZ()) && isFinite(value.GetW());
        }
    }

    bool applyMeasuredLegJointTargets(std::span<Transform> target, std::span<const Transform> measured,
        std::size_t pelvis, std::span<const std::size_t> leg)
    {
        if (pelvis >= target.size() || pelvis >= measured.size() || leg.empty())
            return false;
        const auto valid = [](JPH::QuatArg rotation) { return isFinite(rotation) && rotation.IsNormalized(); };
        if (!valid(target[pelvis].mRotation) || !valid(measured[pelvis].mRotation))
            return false;
        for (std::size_t i = 0; i < leg.size(); ++i)
        {
            if (leg[i] == pelvis || leg[i] >= target.size() || leg[i] >= measured.size()
                || !valid(measured[leg[i]].mRotation))
                return false;
            for (std::size_t j = 0; j < i; ++j)
                if (leg[i] == leg[j])
                    return false;
        }
        const JPH::Quat delta = (target[pelvis].mRotation * measured[pelvis].mRotation.Conjugated()).Normalized();
        for (const std::size_t body : leg)
            target[body].mRotation = (delta * measured[body].mRotation).Normalized();
        return true;
    }

    bool applyTwoBoneLegTarget(std::span<Transform> pose, const TwoBoneLegTargetInput& input)
    {
        if (input.mHipBodyIndex >= pose.size() || input.mKneeBodyIndex >= pose.size()
            || input.mFootBodyIndex >= pose.size() || input.mHipBodyIndex == input.mKneeBodyIndex
            || input.mHipBodyIndex == input.mFootBodyIndex || input.mKneeBodyIndex == input.mFootBodyIndex
            || !isFinite(input.mTargetFootPosition) || !isFinite(input.mPreferredBendDirection))
            return false;

        const Transform& hip = pose[input.mHipBodyIndex];
        const Transform& knee = pose[input.mKneeBodyIndex];
        const Transform& foot = pose[input.mFootBodyIndex];
        if (!isFinite(hip.mTranslation) || !isFinite(knee.mTranslation) || !isFinite(foot.mTranslation)
            || !isFinite(hip.mRotation) || !hip.mRotation.IsNormalized() || !isFinite(knee.mRotation)
            || !knee.mRotation.IsNormalized() || !isFinite(foot.mRotation) || !foot.mRotation.IsNormalized())
            return false;

        HingeLegGeometry geometry;
        if (input.mHingeGeometry)
            geometry = *input.mHingeGeometry;
        else
        {
            const auto inverseHip = hip.mRotation.Conjugated();
            geometry.mUpperOffset = inverseHip * (knee.mTranslation - hip.mTranslation);
            geometry.mLowerOffset = inverseHip * (foot.mTranslation - knee.mTranslation);
            geometry.mLowerRotation = (inverseHip * knee.mRotation).Normalized();
            auto axis = geometry.mUpperOffset.Cross(geometry.mLowerOffset);
            if (axis.IsNearZero())
                axis = geometry.mUpperOffset.Cross(inverseHip * input.mPreferredBendDirection);
            if (axis.IsNearZero())
            {
                const auto reference = std::abs(geometry.mUpperOffset.NormalizedOr(JPH::Vec3::sAxisZ()).GetZ()) < 0.9f
                    ? JPH::Vec3::sAxisZ()
                    : JPH::Vec3::sAxisX();
                axis = geometry.mUpperOffset.Cross(reference);
            }
            if (axis.IsNearZero())
                return false;
            geometry.mHingeAxis = axis.Normalized();
            geometry.mMinimumAngle = -std::numbers::pi_v<float>;
            geometry.mMaximumAngle = std::numbers::pi_v<float>;
        }
        const auto& upper = geometry.mUpperOffset;
        const auto& lower = geometry.mLowerOffset;
        const auto& axis = geometry.mHingeAxis;
        if (!isFinite(upper) || !isFinite(lower) || upper.LengthSq() <= 1e-8f || lower.LengthSq() <= 1e-8f
            || !isFinite(axis) || !axis.IsNormalized() || !isFinite(geometry.mLowerRotation)
            || !geometry.mLowerRotation.IsNormalized() || !isFinite(geometry.mMinimumAngle)
            || !isFinite(geometry.mMaximumAngle) || geometry.mMinimumAngle > geometry.mMaximumAngle
            || geometry.mMaximumAngle - geometry.mMinimumAngle > 2.0f * std::numbers::pi_v<float>
            || geometry.mMinimumAngle < -2.0f * std::numbers::pi_v<float>
            || geometry.mMaximumAngle > 2.0f * std::numbers::pi_v<float>)
            return false;
        const auto target = input.mTargetFootPosition - hip.mTranslation;
        float distance = target.Length();
        if (!isFinite(distance) || distance <= 1e-4f)
            return false;
        const auto direction = target / distance;
        if (!input.mHingeGeometry)
            distance = std::clamp(distance, std::abs(upper.Length() - lower.Length()) + 1e-4f,
                upper.Length() + lower.Length() - 1e-4f);
        const auto upperPerpendicular = upper - axis * upper.Dot(axis);
        const auto lowerPerpendicular = lower - axis * lower.Dot(axis);
        const float amplitude = 2.0f * upperPerpendicular.Length() * lowerPerpendicular.Length();
        if (amplitude <= 1e-8f)
            return false;
        const float base = upper.LengthSq() + lower.LengthSq() + 2.0f * upper.Dot(axis) * lower.Dot(axis);
        const float reference = std::atan2(axis.Dot(upperPerpendicular.Cross(lowerPerpendicular)),
            upperPerpendicular.Dot(lowerPerpendicular));
        const float opening = std::acos(std::clamp((distance * distance - base) / amplitude, -1.0f, 1.0f));
        float angle = geometry.mMinimumAngle;
        float bestError = std::numeric_limits<float>::max();
        const auto consider = [&](float candidate) {
            candidate = std::clamp(candidate, geometry.mMinimumAngle, geometry.mMaximumAngle);
            const float error = std::abs(base + amplitude * std::cos(reference + candidate) - distance * distance);
            if (error < bestError - 1e-5f || (std::abs(error - bestError) <= 1e-5f && std::abs(candidate) < std::abs(angle)))
            {
                bestError = error;
                angle = candidate;
            }
        };
        consider(geometry.mMaximumAngle);
        consider(geometry.mMinimumAngle);
        for (const float sign : { -1.0f, 1.0f })
            for (const int turn : { -1, 0, 1 })
                consider(sign * opening - reference + turn * (2.0f * std::numbers::pi_v<float>));
        const auto flexion = JPH::Quat::sRotation(axis, angle);
        const auto reach = upper + flexion * lower;
        if (reach.IsNearZero())
            return false;
        auto rotation = (JPH::Quat::sFromTo((hip.mRotation * reach).Normalized(), direction)
            * hip.mRotation).Normalized();
        auto kneeDirection = rotation * upper;
        kneeDirection -= direction * kneeDirection.Dot(direction);
        auto bend = input.mPreferredBendDirection - direction * input.mPreferredBendDirection.Dot(direction);
        if (input.mHingeGeometry)
        {
            kneeDirection = rotation * axis;
            kneeDirection -= direction * kneeDirection.Dot(direction);
            bend = direction.Cross(input.mPreferredBendDirection);
            if (kneeDirection.Dot(bend) < 0)
                bend = -bend;
        }
        if (!kneeDirection.IsNearZero() && !bend.IsNearZero())
        {
            kneeDirection = kneeDirection.Normalized();
            bend = bend.Normalized();
            const float twist = std::atan2(direction.Dot(kneeDirection.Cross(bend)), kneeDirection.Dot(bend));
            rotation = (JPH::Quat::sRotation(direction, twist) * rotation).Normalized();
        }
        const auto kneeRotation = (rotation * flexion * geometry.mLowerRotation).Normalized();
        const auto kneePosition = hip.mTranslation + rotation * upper;
        const auto footPosition = kneePosition + rotation * (flexion * lower);
        if (!isFinite(rotation) || !isFinite(kneeRotation) || !isFinite(kneePosition) || !isFinite(footPosition))
            return false;
        pose[input.mHipBodyIndex].mRotation = rotation;
        pose[input.mKneeBodyIndex].mRotation = kneeRotation;
        pose[input.mKneeBodyIndex].mTranslation = kneePosition;
        pose[input.mFootBodyIndex].mTranslation = footPosition;
        return true;
    }

    std::optional<LegFrameTargetOutput> resolveLegFrameTarget(const LegFrameTargetInput& input)
    {
        const auto validTransform = [](const Transform& transform) {
            return isFinite(transform.mTranslation) && isFinite(transform.mRotation)
                && transform.mRotation.IsNormalized();
        };
        if (!validTransform(input.mBasePelvis) || !validTransform(input.mBaseHip)
            || !validTransform(input.mMeasuredPelvis) || !validTransform(input.mMeasuredHip)
            || !isFinite(input.mTargetFootPosition) || !isFinite(input.mPreferredBendDirection))
            return std::nullopt;

        LegFrameTargetOutput result;
        result.mPelvisRotationDelta
            = (input.mMeasuredPelvis.mRotation * input.mBasePelvis.mRotation.Conjugated()).Normalized();
        const JPH::Quat inverseDelta = result.mPelvisRotationDelta.Conjugated();
        const JPH::Vec3 offset = input.mTargetFootPosition - input.mMeasuredHip.mTranslation;
        result.mTargetFootPosition = input.mBaseHip.mTranslation + inverseDelta * offset;
        result.mPreferredBendDirection = inverseDelta * input.mPreferredBendDirection;
        if (!isFinite(result.mPelvisRotationDelta) || !result.mPelvisRotationDelta.IsNormalized()
            || !isFinite(result.mTargetFootPosition) || !isFinite(result.mPreferredBendDirection))
            return std::nullopt;
        return result;
    }

    std::optional<JPH::Quat> calculateLevelFootTarget(const LevelFootTargetInput& input)
    {
        if (!isFinite(input.mBaseFootRotation) || !input.mBaseFootRotation.IsNormalized()
            || !isFinite(input.mTargetCalfRotation) || !input.mTargetCalfRotation.IsNormalized()
            || !isFinite(input.mMeasuredCalfRotation) || !input.mMeasuredCalfRotation.IsNormalized()
            || !isFinite(input.mPelvisRotationDelta) || !input.mPelvisRotationDelta.IsNormalized())
            return std::nullopt;

        JPH::Vec3 forward = input.mPelvisRotationDelta * JPH::Vec3::sAxisY();
        forward.SetZ(0.0f);
        JPH::Quat yaw = JPH::Quat::sIdentity();
        const float forwardLengthSquared = forward.LengthSq();
        if (isFinite(forwardLengthSquared) && forwardLengthSquared > 1e-6f)
            yaw = JPH::Quat::sFromTo(JPH::Vec3::sAxisY(), forward / std::sqrt(forwardLengthSquared));

        const JPH::Quat result
            = (input.mTargetCalfRotation * input.mMeasuredCalfRotation.Conjugated() * yaw * input.mBaseFootRotation)
                  .Normalized();
        if (!isFinite(result) || !result.IsNormalized())
            return std::nullopt;
        return result;
    }

    std::optional<RagdollPose> projectLegPosture(std::span<const Transform> pose, std::size_t pelvis,
        const LegJointLimits& left, const LegJointLimits& right)
    {
        std::array indices{ pelvis, left.mHip, left.mKnee, left.mFoot, right.mHip, right.mKnee, right.mFoot };
        std::sort(indices.begin(), indices.end());
        if (indices.back() >= pose.size() || std::adjacent_find(indices.begin(), indices.end()) != indices.end())
            return std::nullopt;
        for (const auto& transform : pose)
            if (!isFinite(transform.mTranslation) || !isFinite(transform.mRotation) || !transform.mRotation.IsNormalized())
                return std::nullopt;
        RagdollPose result;
        result.mBodyTransforms.assign(pose.begin(), pose.end());
        for (const auto& leg : { left, right })
        {
            if (!leg.mHingeGeometry || !leg.mHipGeometry || !leg.mAnkleGeometry)
                return std::nullopt;
            const auto& geometry = *leg.mHingeGeometry;
            const float pi = std::numbers::pi_v<float>;
            if (!isFinite(geometry.mUpperOffset) || !isFinite(geometry.mLowerOffset)
                || geometry.mUpperOffset.IsNearZero() || geometry.mLowerOffset.IsNearZero()
                || !isFinite(geometry.mLowerRotation) || !geometry.mLowerRotation.IsNormalized()
                || !isFinite(geometry.mHingeAxis) || !geometry.mHingeAxis.IsNormalized()
                || !isFinite(geometry.mMinimumAngle) || !isFinite(geometry.mMaximumAngle)
                || geometry.mMinimumAngle > geometry.mMaximumAngle
                || geometry.mMaximumAngle - geometry.mMinimumAngle > 2 * pi
                || geometry.mMinimumAngle < -2 * pi || geometry.mMaximumAngle > 2 * pi)
                return std::nullopt;
            const auto hip = clampSwingTwistJointOrientation(
                *leg.mHipGeometry, pose[pelvis].mRotation, pose[leg.mHip].mRotation);
            if (!hip)
                return std::nullopt;
            const auto desiredKnee = (pose[leg.mHip].mRotation.Conjugated() * pose[leg.mKnee].mRotation).Normalized();
            const auto flexion = (desiredKnee * geometry.mLowerRotation.Conjugated()).Normalized();
            float unconstrained = 2 * std::atan2(flexion.GetXYZ().Dot(geometry.mHingeAxis), flexion.GetW());
            unconstrained = std::remainder(unconstrained, 2 * pi);
            float angle = geometry.mMinimumAngle;
            float best = -1.0f;
            const auto consider = [&](float candidate) {
                candidate = std::clamp(candidate, geometry.mMinimumAngle, geometry.mMaximumAngle);
                const auto rotation = JPH::Quat::sRotation(geometry.mHingeAxis, candidate) * geometry.mLowerRotation;
                const float alignment = std::abs(rotation.Dot(desiredKnee));
                if (alignment > best)
                {
                    angle = candidate;
                    best = alignment;
                }
            };
            consider(geometry.mMinimumAngle);
            consider(geometry.mMaximumAngle);
            for (const int turn : { -1, 0, 1 })
                consider(unconstrained + turn * 2 * pi);
            const auto knee
                = (*hip * JPH::Quat::sRotation(geometry.mHingeAxis, angle) * geometry.mLowerRotation).Normalized();
            const auto desiredAnkle
                = (pose[leg.mKnee].mRotation.Conjugated() * pose[leg.mFoot].mRotation).Normalized();
            const auto foot
                = clampSwingTwistJointOrientation(*leg.mAnkleGeometry, knee, (knee * desiredAnkle).Normalized());
            if (!foot)
                return std::nullopt;
            auto& output = result.mBodyTransforms;
            output[leg.mHip].mRotation = *hip;
            output[leg.mKnee] = { pose[leg.mHip].mTranslation + *hip * geometry.mUpperOffset, knee };
            output[leg.mFoot] = { output[leg.mKnee].mTranslation
                + knee * geometry.mLowerRotation.Conjugated() * geometry.mLowerOffset, *foot };
        }
        for (const auto& transform : result.mBodyTransforms)
            if (!isFinite(transform.mTranslation) || !isFinite(transform.mRotation) || !transform.mRotation.IsNormalized())
                return std::nullopt;
        return result;
    }

    std::optional<JointSupportOutput> calculateStandingJointSupport(const RagdollTelemetry& telemetry,
        std::span<const GroundContact> contacts, FootBodyIndices feet, float gravity, float friction,
        const ActiveControllerProfile& profile, const std::optional<SupportMotionReference>& motion)
    {
        if (!isFinite(telemetry.mTotalMass) || telemetry.mTotalMass <= 0
            || !isFinite(profile.mCenterOfMassFrequency) || profile.mCenterOfMassFrequency < 0
            || !isFinite(profile.mCenterOfMassDamping) || profile.mCenterOfMassDamping < 0
            || (motion && (!isFinite(motion->mPosition) || !isFinite(motion->mVelocity) || !isFinite(motion->mAcceleration))))
            return std::nullopt;
        std::vector<GroundContact> selectedContacts;
        if (motion && motion->mSupportFoot)
        {
            if (*motion->mSupportFoot != feet.mLeft && *motion->mSupportFoot != feet.mRight)
                return std::nullopt;
            for (const auto& contact : contacts)
                if (contact.mBodyIndex == *motion->mSupportFoot)
                    selectedContacts.push_back(contact);
            contacts = selectedContacts;
        }
        const auto support = estimateFootSupport(telemetry.mCenterOfMass, contacts, feet, profile);
        if (!support)
            return std::nullopt;
        std::vector<SupportJointBody> bodies;
        JPH::Vec3 velocity = JPH::Vec3::sZero();
        for (const auto& body : telemetry.mBodies)
        {
            bodies.push_back({ -1, body.mCenterOfMass, body.mPosition, body.mMass });
            velocity += body.mMotion.mLinearVelocity * (body.mMass / telemetry.mTotalMass);
        }
        for (const auto& joint : telemetry.mConstraints)
        {
            if (joint.mChildBodyIndex == 0 || joint.mChildBodyIndex >= bodies.size()
                || joint.mParentBodyIndex >= joint.mChildBodyIndex
                || bodies[joint.mChildBodyIndex].mParent != -1)
                return std::nullopt;
            bodies[joint.mChildBodyIndex].mParent = static_cast<int>(joint.mParentBodyIndex);
            bodies[joint.mChildBodyIndex].mJointPosition = joint.mPosition;
        }
        auto offset = JPH::Vec3(telemetry.mCenterOfMass - (motion ? motion->mPosition : support->mCenter));
        offset.SetZ(0);
        if (motion)
            velocity -= motion->mVelocity;
        velocity.SetZ(0);
        const float omega = 2.0f * JPH::JPH_PI * profile.mCenterOfMassFrequency;
        JointSupportInput input;
        input.mBodies = bodies;
        input.mContacts = contacts;
        input.mFeet = feet;
        input.mGravity = gravity;
        input.mFriction = support->mFriction.value_or(friction);
        input.mRequestedAcceleration = -offset * (omega * omega)
            - velocity * (2.0f * omega * profile.mCenterOfMassDamping);
        if (motion)
            input.mRequestedAcceleration += JPH::Vec3(motion->mAcceleration.GetX(), motion->mAcceleration.GetY(), 0);
        return calculateJointSupportControl(input, profile);
    }

    UprightReactionBodies selectUprightReactionBodies(bool requireInternalAngularReaction,
        const SupportEstimate& support, FootBodyIndices feet, std::size_t leftHip, std::size_t rightHip,
        bool settlingRecovery)
    {
        UprightReactionBodies result;
        if (support.mLeftFootSupported)
            result.mVertical.push_back(feet.mLeft);
        if (support.mRightFootSupported)
            result.mVertical.push_back(feet.mRight);
        result.mHorizontal = result.mVertical;
        if (requireInternalAngularReaction)
        {
            if (settlingRecovery && support.hasSupport())
            {
                result.mAngular = support.mLeftFootSupported ? feet.mLeft : feet.mRight;
                if (support.mLeftFootSupported && support.mRightFootSupported)
                    result.mSecondaryAngular = feet.mRight;
            }
            else
            {
                result.mAngular = support.mRightFootSupported && !support.mLeftFootSupported ? rightHip : leftHip;
                if (support.mLeftFootSupported && support.mRightFootSupported)
                    result.mSecondaryAngular = rightHip;
            }
        }
        return result;
    }

    void configureStandingSupportBudget(bool locomoting, bool correctTranslation,
        std::span<const GroundContact> contacts, FootBodyIndices feet, UprightControllerInput& upright)
    {
        upright.mLimitToSupportFriction = locomoting && correctTranslation;
        upright.mSupportContactPoints.clear();
        for (const GroundContact& contact : contacts)
        {
            const bool foot = contact.mBodyIndex == feet.mLeft || contact.mBodyIndex == feet.mRight;
            if (foot && contact.hasSupport())
                upright.mSupportContactPoints.push_back(contact.mPosition);
        }
        upright.mLimitToSupportMoment = upright.mLimitToSupportFriction
            && upright.mCenterOfMassHeight > 1e-5f && !upright.mSupportContactPoints.empty();
    }
}
