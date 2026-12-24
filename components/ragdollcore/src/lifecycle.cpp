#include <ragdollcore/lifecycle.hpp>

#include <ragdollcore/tuning.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string_view>
#include <vector>

namespace RagdollCore
{
    DeathCarry deathCarry(std::span<const JPH::Vec3> partVelocities, const DeathCarrySettings& settings)
    {
        DeathCarry carry;
        JPH::Vec3 common = JPH::Vec3::sZero();
        for (const JPH::Vec3& v : partVelocities)
            common += v;
        if (!partVelocities.empty())
            common /= static_cast<float>(partVelocities.size());
        carry.mUncapped = common;
        if (settings.mCap > 0.0f && common.Length() > settings.mCap)
            common = common.Normalized() * settings.mCap;
        carry.mCommon = common;
        carry.mPartBase = settings.mTrueCap ? carry.mUncapped : common;
        carry.mShare = settings.mShare;
        return carry;
    }

    DeathMotion deathMotion(const DeathMotion& old, std::span<const float, 3> momentum)
    {
        if (!(momentum[0] > 0.0f))
            return old;
        DeathMotion motion = old;
        motion.mCarry.mShare = std::min(momentum[0], 1.0f);
        motion.mCarry.mCap = std::max(momentum[1], 0.0f);
        motion.mCarry.mTrueCap = true;
        motion.mDragRate = std::max(momentum[2], 0.0f);
        return motion;
    }

    CorpseBuild corpseBuild(bool setting, bool carried, bool livingKnown, float blendSeconds)
    {
        CorpseBuild build;
        build.mLivingFrames = setting && carried && livingKnown;
        build.mBlendSeconds = setting && carried ? 0.0f : blendSeconds;
        return build;
    }

    namespace
    {
        // Past where the joint is, so it starts inside and not on its limit.
        constexpr float sDeathRangeMargin = 0.03f;

        float swingAngle(const JointAt& at)
        {
            return 2.0f * std::asin(std::min(1.0f, std::hypot(at.mSwingY, at.mSwingZ)));
        }
    }

    float jointExcess(const JointRange& range, const JointAt& at)
    {
        if (range.mHinge)
            return std::max({ 0.0f, range.mHingeMin - at.mHinge, at.mHinge - range.mHingeMax });
        float excess = std::max({ 0.0f, range.mTwistMin - at.mTwist, at.mTwist - range.mTwistMax });
        const float length = std::hypot(at.mSwingY, at.mSwingZ);
        if (length > 1e-6f)
        {
            // The ellipse's radius toward where the swing is. A locked axis
            // counts as a degree wide, so the noise on it reads as inside.
            const auto axis = [](float halfCone) {
                return std::max(0.01f, std::sin(0.5f * std::clamp(halfCone, 0.0f, JPH::JPH_PI)));
            };
            const float planeAxis = axis(range.mPlaneHalfCone);
            const float normalAxis = axis(range.mNormalHalfCone);
            const float radius
                = 1.0f / std::hypot(at.mSwingY / length / planeAxis, at.mSwingZ / length / normalAxis);
            excess = std::max(excess, swingAngle(at) - 2.0f * std::asin(std::min(1.0f, radius)));
        }
        return excess;
    }

    JointRange deathRangeOpened(const JointRange& authored, const JointAt& at)
    {
        JointRange opened = authored;
        if (authored.mHinge)
        {
            opened.mHingeMin = std::max(-JPH::JPH_PI, std::min(authored.mHingeMin, at.mHinge - sDeathRangeMargin));
            opened.mHingeMax = std::min(JPH::JPH_PI, std::max(authored.mHingeMax, at.mHinge + sDeathRangeMargin));
            return opened;
        }
        opened.mTwistMin = std::max(-JPH::JPH_PI, std::min(authored.mTwistMin, at.mTwist - sDeathRangeMargin));
        opened.mTwistMax = std::min(JPH::JPH_PI, std::max(authored.mTwistMax, at.mTwist + sDeathRangeMargin));
        // Both half cones as wide as the swing: the ellipse then holds it
        // whichever way it points.
        if (jointExcess({ false, authored.mNormalHalfCone, authored.mPlaneHalfCone, -JPH::JPH_PI, JPH::JPH_PI }, at)
            > 0.0f)
        {
            const float cone = std::min(JPH::JPH_PI, swingAngle(at) + sDeathRangeMargin);
            opened.mNormalHalfCone = std::max(authored.mNormalHalfCone, cone);
            opened.mPlaneHalfCone = std::max(authored.mPlaneHalfCone, cone);
        }
        return opened;
    }

    JointRange deathRangeEased(const JointRange& authored, const JointRange& opened, float progress)
    {
        const float t = std::clamp(progress, 0.0f, 1.0f);
        const auto ease = [t](float from, float to) { return from + (to - from) * t; };
        JointRange range = authored;
        range.mNormalHalfCone = ease(opened.mNormalHalfCone, authored.mNormalHalfCone);
        range.mPlaneHalfCone = ease(opened.mPlaneHalfCone, authored.mPlaneHalfCone);
        range.mTwistMin = ease(opened.mTwistMin, authored.mTwistMin);
        range.mTwistMax = ease(opened.mTwistMax, authored.mTwistMax);
        range.mHingeMin = ease(opened.mHingeMin, authored.mHingeMin);
        range.mHingeMax = ease(opened.mHingeMax, authored.mHingeMax);
        return range;
    }

    int deathDragSteps(float rate, float seconds, float dt)
    {
        return rate > 0.0f && dt > 0.0f ? static_cast<int>(seconds / dt) : 0;
    }

    JPH::Vec3 deathDragDrain(JPH::Vec3Arg meanVelocity, float rate, float dt)
    {
        const float keep = std::exp(-std::max(0.0f, rate) * dt);
        JPH::Vec3 drain = meanVelocity * (1.0f - keep);
        drain.SetZ(0.0f);
        return drain;
    }

    std::optional<JPH::RVec3> corpseFollowTarget(JPH::RVec3Arg root, JPH::RVec3Arg reference,
        std::optional<JPH::Real> floorZ, JPH::RVec3Arg actor)
    {
        JPH::RVec3 next(root.GetX(), root.GetY(), std::min(reference.GetZ(), root.GetZ()));
        if (floorZ)
            next.SetZ(*floorZ);
        // The actor's position is compared in floats, as the engine keeps it.
        const JPH::Vec3 nextActor(static_cast<float>(next.GetX()), static_cast<float>(next.GetY()),
            static_cast<float>(next.GetZ()));
        const JPH::Vec3 actorF(
            static_cast<float>(actor.GetX()), static_cast<float>(actor.GetY()), static_cast<float>(actor.GetZ()));
        if (JPH::Vec3(next - reference).LengthSq() < 0.25f * 0.25f && (actorF - nextActor).LengthSq() < 0.25f * 0.25f)
            return std::nullopt;
        return next;
    }

    std::optional<CorpseLoadPose> corpseLoadPose(float yaw, JPH::RVec3Arg actor, JPH::RVec3Arg root, JPH::Real floorZ)
    {
        // Only a body still standing: one already low was laid by its own pose.
        if (!(root.GetZ() - floorZ > 30.0))
            return std::nullopt;
        // Turned about its right axis so the up axis points back: on its back,
        // the chest up. Turned about the pelvis set down over the actor:
        // CORPSE_FOLLOW saved the actor under the lying pelvis, so that is
        // where the corpse lay (turned about the floor point the pelvis landed
        // its own height behind, and every load moved the corpse again).
        const JPH::Vec3 forward(std::sin(yaw), std::cos(yaw), 0.0f);
        CorpseLoadPose pose;
        pose.mTurn = JPH::Quat::sRotation(JPH::Vec3::sAxisZ().Cross(-forward).Normalized(), 0.5f * JPH::JPH_PI);
        pose.mPivot = JPH::RVec3(actor.GetX(), actor.GetY(), floorZ + 8.0);
        return pose;
    }

    BuildFrames buildFrames(const RagdollProfile& profile, const RagdollProfile& runtimeProfile,
        const SkeletonDescriptor& skeleton, bool onGroundStill)
    {
        const auto findBone = [&](const std::string& name) -> const Transform* {
            for (const auto& bone : skeleton.mBones)
                if (bone.mName == name)
                    return &bone.mModelTransform;
            return nullptr;
        };
        const auto boneOfBody = [&](const std::string& bodyName) -> std::string {
            for (const auto& body : runtimeProfile.mBodies)
                if (body.mName == bodyName)
                    return body.mBone;
            return {};
        };
        const auto parentOfBody = [&](const std::string& bodyName) -> std::string {
            for (const auto& body : runtimeProfile.mBodies)
                if (body.mName == bodyName && body.mParentBody)
                    return *body.mParentBody;
            return {};
        };
        const LandmarkProfile& landmarks = profile.mLandmarks;
        std::vector<std::string> frameBodies{ landmarks.mPelvis };
        frameBodies.insert(frameBodies.end(), landmarks.mSpine.begin(), landmarks.mSpine.end());
        if (landmarks.mHead)
            frameBodies.push_back(*landmarks.mHead);
        for (const auto& footName : { landmarks.mLeftFoot, landmarks.mRightFoot })
            if (footName)
            {
                const std::string calf = parentOfBody(*footName);
                frameBodies.insert(frameBodies.end(), { *footName, calf, parentOfBody(calf) });
            }
        // K2_LEFT_ARM_FRAMES + right arm: derive both arms' joint constraint
        // frames from the neutral standing pose when available so equipping a
        // weapon while drawn never bakes a raised ready-stance shoulder/elbow/
        // wrist cone onto the right arm.
        for (const auto& handName : { landmarks.mLeftHand, landmarks.mRightHand })
            if (handName)
                for (std::string body = *handName; !body.empty() && body != landmarks.mSpine.back();
                     body = parentOfBody(body))
                    frameBodies.push_back(body);
        BuildFrames result;
        result.mFrames.mId = skeleton.mId;
        result.mKey = skeleton.mId;
        for (const auto& bone : skeleton.mBones)
            result.mKey += ";" + bone.mName;
        for (const auto& footName : { landmarks.mLeftFoot, landmarks.mRightFoot })
            if (footName)
            {
                const std::string calf = parentOfBody(*footName);
                const Transform* a = findBone(boneOfBody(parentOfBody(calf)));
                const Transform* b = findBone(boneOfBody(calf));
                const Transform* c = findBone(boneOfBody(*footName));
                if (a && b && c)
                    result.mKey += ":" + std::to_string(std::lround((b->mTranslation - a->mTranslation).Length()))
                        + "," + std::to_string(std::lround((c->mTranslation - b->mTranslation).Length()));
            }
        for (const auto& bone : skeleton.mBones)
            for (const std::string& body : frameBodies)
                if (!body.empty() && boneOfBody(body) == bone.mName)
                {
                    result.mFrames.mBones.push_back(bone);
                    result.mFrames.mBones.back().mParent = -1;
                    break;
                }
        const auto modelBone = [&](const std::optional<std::string>& body) -> const Transform* {
            return body ? findBone(boneOfBody(*body)) : nullptr;
        };
        const Transform* pelvis = findBone(boneOfBody(landmarks.mPelvis));
        const Transform* left = modelBone(landmarks.mLeftFoot);
        const Transform* right = modelBone(landmarks.mRightFoot);
        const Transform* chest = landmarks.mSpine.empty() ? nullptr : findBone(boneOfBody(landmarks.mSpine.back()));
        result.mStanding = pelvis && left && right && chest && onGroundStill;
        if (result.mStanding)
        {
            const auto flat = [](JPH::Vec3Arg a, JPH::Vec3Arg b) {
                return std::hypot(a.GetX() - b.GetX(), a.GetY() - b.GetY());
            };
            result.mStanding = flat(left->mTranslation, pelvis->mTranslation) < 15.0f
                && flat(right->mTranslation, pelvis->mTranslation) < 15.0f
                && std::abs(left->mTranslation.GetZ() - right->mTranslation.GetZ()) < 4.0f
                && flat(chest->mTranslation, pelvis->mTranslation) < 8.0f;
        }
        return result;
    }

    bool rebuildForRig(const RebuildInput& in)
    {
        return (in.mRigChanged || in.mUnready || in.mRegrip) && !in.mBusy && in.mStanding && in.mRootKinematic;
    }

    RebuildQuietSettings rebuildQuietSettings()
    {
        RebuildQuietSettings settings;
        if (const char* text = tuningText("OPENMW_RAGDOLL_REBUILD_QUIET"))
        {
            float calm = settings.mAfterCalm, cap = settings.mRigCap;
            const int read = std::sscanf(text, "%f,%f", &calm, &cap);
            if (read >= 1 && !(calm > 0.0f))
                settings.mOn = false;
            else
            {
                if (read >= 1 && std::isfinite(calm))
                    settings.mAfterCalm = calm;
                if (read >= 2 && std::isfinite(cap))
                    settings.mRigCap = std::max(0.0f, cap);
            }
        }
        return settings;
    }

    const char* rebuildDeferral(const RebuildInput& in, const RebuildQuietSettings& settings)
    {
        if (!settings.mOn)
            return nullptr;
        if (in.mRigChanged && in.mWaited >= settings.mRigCap)
            return nullptr;
        if (in.mStaggering)
            return "stagger";
        if (in.mOffBalance)
            return "balance";
        if (in.mSinceCalmLetGo < settings.mAfterCalm)
            return "calm";
        return nullptr;
    }

    bool rebuildForRig(const RebuildInput& in, const RebuildQuietSettings& settings)
    {
        return rebuildForRig(in) && rebuildDeferral(in, settings) == nullptr;
    }

    void stepRebuildWait(RebuildWaitState& state, bool pending, bool deferred, float dt)
    {
        if (!pending)
        {
            state = RebuildWaitState{};
            return;
        }
        if (deferred)
            state.mDeferred = true;
        if (state.mDeferred)
            state.mWaited += std::max(dt, 0.0f);
    }

    bool rebuildWaitFix()
    {
        const char* text = tuningText("OPENMW_RAGDOLL_REBUILD_WAIT_FIX");
        return !text || std::atoi(text) != 0;
    }

    float rebuildKeepsMotionCap()
    {
        const char* text = tuningText("OPENMW_RAGDOLL_REBUILD_KEEPS_MOTION");
        if (!text)
            return 1000.0f;
        const float value = static_cast<float>(std::atof(text));
        return std::isfinite(value) ? std::max(0.0f, value) : 0.0f;
    }

    JPH::Vec3 rebuildVelocityChange(JPH::Vec3Arg oldBody, JPH::Vec3Arg newBody, float cap)
    {
        if (!(cap > 0.0f) || oldBody.IsNaN() || newBody.IsNaN())
            return JPH::Vec3::sZero();
        JPH::Vec3 change = oldBody - newBody;
        const float length = change.Length();
        if (length > cap)
            change *= cap / length;
        return change;
    }

    bool rebuiltReady(bool readyNow, bool trusted, bool rigChanged, bool wasDeferred, bool fix)
    {
        if (trusted)
            return true;
        if (fix && rigChanged && wasDeferred)
            return false;
        return readyNow;
    }

    bool needsReadyRebuild(bool handControl, bool readyNow, bool builtReady, bool hasWeapon)
    {
        return handControl && readyNow && !builtReady && hasWeapon;
    }

    bool reseatNeedsSupportRelease(bool twoHandWeapon, float wristErrorDegrees, float handErrorUnits)
    {
        const float wristLimit = twoHandWeapon ? 135.0f : 90.0f;
        const float handLimit = twoHandWeapon ? 34.0f : 20.0f;
        return (std::isfinite(wristErrorDegrees) && wristErrorDegrees > wristLimit)
            || (std::isfinite(handErrorUnits) && handErrorUnits > handLimit);
    }

    bool reseatTwistCleared(float elapsedSeconds, float wristErrorDegrees, float handErrorUnits)
    {
        return std::isfinite(elapsedSeconds) && elapsedSeconds >= 0.12f
            && std::isfinite(wristErrorDegrees) && wristErrorDegrees >= 0.0f && wristErrorDegrees < 45.0f
            && std::isfinite(handErrorUnits) && handErrorUnits >= 0.0f && handErrorUnits < 18.0f;
    }

    SupportBehindTrapDecision stepSupportBehindTrap(
        const SupportBehindTrapInput& input, SupportBehindTrapState& state, float dt)
    {
        SupportBehindTrapDecision out;
        if (!input.mTwoHandWeapon || !(dt >= 0.0f) || !std::isfinite(dt))
        {
            state = {};
            return out;
        }
        const float leftDepth = std::isfinite(input.mLeftHandDepth) ? input.mLeftHandDepth : 0.0f;
        const float rightDepth = std::isfinite(input.mRightHandDepth) ? input.mRightHandDepth : 0.0f;
        const float pointDepth = std::isfinite(input.mSupportPointDepth) ? input.mSupportPointDepth : 0.0f;

        const bool leftBehind = leftDepth < -6.0f;
        const bool rightBehind = rightDepth < -6.0f;
        const bool pointBehind = pointDepth < -6.0f;
        const bool leftDeep = leftDepth < -8.0f;
        const bool rightDeep = rightDepth < -10.0f;

        const auto advanceTimer = [dt](float& timer, bool condition) {
            if (condition)
                timer += dt;
            else if (timer > 0.0f)
                timer = 0.0f;
            else
                timer = std::min(0.0f, timer + dt);
        };
        advanceTimer(state.mLeftBehindTime, leftBehind);
        advanceTimer(state.mRightBehindTime, rightBehind);
        advanceTimer(state.mPointBehindTime, pointBehind);
        advanceTimer(state.mBothBehindTime, leftBehind && rightBehind);

        const float activeLeftLimit = input.mWideGrip ? 0.18f : 0.25f;
        const bool reseatBehind = input.mReseatActive
            && (leftDepth < -5.0f || rightDepth < -5.0f || pointDepth < -5.0f);
        const bool restingTrapped = input.mResting
            && (state.mLeftBehindTime >= 0.15f || state.mRightBehindTime >= 0.15f
                || state.mPointBehindTime >= 0.15f
                || (leftDepth < -10.0f && state.mLeftBehindTime >= 0.05f));
        const bool activeTrapped = !input.mResting
            && (state.mBothBehindTime >= 0.12f
                || (leftDeep && state.mLeftBehindTime >= activeLeftLimit)
                || (rightDeep && state.mRightBehindTime >= 0.25f));
        const bool releaseNow = input.mRightArmRouting || reseatBehind || restingTrapped || activeTrapped;

        if (!state.mLeftRouting && leftBehind && state.mLeftBehindTime >= 0.0f
            && (releaseNow || state.mLeftBehindTime >= 0.15f
                || (!input.mSupportAttached && input.mResting && state.mLeftBehindTime >= 0.08f)))
        {
            state.mLeftRouting = true;
            state.mLeftRouteTime = 0.0f;
        }
        else if (state.mLeftRouting && leftDepth >= 4.0f)
        {
            state.mLeftRouting = false;
            state.mLeftRouteTime = 0.0f;
        }
        else if (state.mLeftRouting && state.mLeftRouteTime > 2.5f)
        {
            // Pinned against a wall or body: pause routing briefly and retry later.
            state.mLeftRouting = false;
            state.mLeftRouteTime = 0.0f;
            state.mLeftBehindTime = -1.5f;
        }
        if (state.mLeftRouting)
            state.mLeftRouteTime += dt;

        out.mRouteLeftArm = state.mLeftRouting;
        out.mReleaseGrip = releaseNow || state.mLeftRouting;
        out.mBlockAcquire = out.mReleaseGrip
            || (!input.mSupportAttached && (leftDepth < -2.0f || pointDepth < -2.0f || rightDepth < -6.0f));
        return out;
    }

    ParalyzeStiffSettings paralyzeStiffSettings()
    {
        ParalyzeStiffSettings settings;
        if (const char* text = tuningText("OPENMW_RAGDOLL_PARALYZE_STIFF"))
        {
            float on = 1.0f, push = settings.mPush;
            const int read = std::sscanf(text, "%f,%f", &on, &push);
            settings.mOn = read >= 1 && on != 0.0f;
            if (read >= 2 && std::isfinite(push))
                settings.mPush = std::max(0.0f, push);
        }
        return settings;
    }

    ParalyzeStiffStep stepParalyzeStiff(
        const ParalyzeStiffInput& in, const ParalyzeStiffSettings& settings, ParalyzeStiffState& state, float dt)
    {
        ParalyzeStiffStep out;
        const bool wanted = settings.mOn && in.mParalyzed && in.mPowered && !in.mDying;
        if (wanted && !state.mStiff)
        {
            state.mStiff = true;
            state.mTime = 0.0f;
            out.mBegan = true;
        }
        else if (!wanted && state.mStiff)
        {
            state.mStiff = false;
            out.mEnded = true;
        }
        if (state.mStiff)
            state.mTime += dt;
        out.mStiff = state.mStiff;
        return out;
    }

    JPH::Vec3 paralyzePush(JPH::Vec3Arg facing, JPH::Vec3Arg velocity, float push)
    {
        const JPH::Vec3 moving(velocity.GetX(), velocity.GetY(), 0.0f);
        JPH::Vec3 along;
        if (moving.Length() > 20.0f)
            along = moving.Normalized();
        else
        {
            const JPH::Vec3 flat(facing.GetX(), facing.GetY(), 0.0f);
            along = flat.Length() > 1e-4f ? -flat.Normalized() : JPH::Vec3(0.0f, -1.0f, 0.0f);
        }
        return along * std::max(0.0f, push);
    }

    UnheldToppleSettings unheldToppleSettings()
    {
        UnheldToppleSettings settings;
        if (const char* text = tuningText("OPENMW_RAGDOLL_UNHELD_TOPPLE"))
        {
            float up = settings.mUpDot, seconds = settings.mSeconds;
            const int read = std::sscanf(text, "%f,%f", &up, &seconds);
            if (read >= 1 && up == 0.0f)
                settings.mSeconds = 0.0f;
            else
            {
                if (read >= 1 && std::isfinite(up))
                    settings.mUpDot = std::clamp(up, -1.0f, 1.0f);
                if (read >= 2 && std::isfinite(seconds))
                    settings.mSeconds = std::max(0.0f, seconds);
            }
        }
        return settings;
    }

    bool stepUnheldTopple(
        const UnheldToppleInput& in, const UnheldToppleSettings& settings, float& tippedFor, float dt)
    {
        using Mode = ActiveControllerMode;
        const bool driven = in.mMode
            && (*in.mMode == Mode::Standing || *in.mMode == Mode::Bracing || *in.mMode == Mode::Stumbling);
        const bool unheld = settings.mSeconds > 0.0f && in.mPowered && !in.mRootKinematic && driven && in.mKnown
            && !in.mRecoveryOwns && !in.mRollOwns && !in.mDying && !in.mAirborne && in.mSinceFallDecided >= settings.mAfterDecided;
        if (!unheld || !(in.mTorsoUpDot < settings.mUpDot))
        {
            tippedFor = 0.0f;
            return false;
        }
        tippedFor += dt;
        if (tippedFor < settings.mSeconds)
            return false;
        tippedFor = 0.0f;
        return true;
    }

    bool regripAfterRelease(const RegripInput& in, float delay)
    {
        return delay > 0.0f && in.mReleased && in.mBroke && in.mStillEquipped && in.mSinceRelease >= delay;
    }

    bool rebuildKeepsHeight(bool setting, bool heightLearned)
    {
        return setting && heightLearned;
    }

    bool beginPhysicalDeath(PhysicalDeathState& state, const PhysicalDeathSettings& settings, bool powered,
        std::optional<ActiveControllerMode> mode)
    {
        using M = ActiveControllerMode;
        if (!settings.mOn || !powered || state.mDying || !mode
            || !(*mode == M::Standing || *mode == M::Bracing || *mode == M::Stumbling))
            return false;
        state.mDying = true;
        state.mDone = false;
        state.mTime = 0.0f;
        return true;
    }

    bool stepPhysicalDeath(
        PhysicalDeathState& state, const PhysicalDeathSettings& settings, bool lying, bool powered, float dt)
    {
        if (!state.mDying || state.mDone)
            return false;
        state.mTime += dt;
        if (lying || state.mTime >= std::max(0.2f, settings.mMost) || !powered)
        {
            state.mDone = true;
            return true;
        }
        return false;
    }
}
