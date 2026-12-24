#include <ragdollcore/wheelaim.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace RagdollCore
{
    namespace
    {
        constexpr float sDegree = std::numbers::pi_v<float> / 180.0f;
        // The game's values (play-2026-11-03-7).
        constexpr float sAssistFull = 20.0f * sDegree; // HSC_AIM_ASSIST
        constexpr float sAssistFade = 35.0f * sDegree;
        constexpr float sAssistClick = 1.0f;
        constexpr float sLowStance = 0.9f; // HSC_LOW[0]: the lowest aim
        constexpr float sLowStart = 0.2f; // HSC_LOW[3]
        constexpr float sDownAim = 1.3f; // HSC_DOWN_AIM
        constexpr float sHighAim = 1.22f; // ~70 deg upward elevation ceiling (flyers, tall foes, overhead terrain)
        constexpr float sHighStart = 0.18f;
        constexpr float sAimReach = 35.0f; // HSC_AIM_REACH (extended further on steep high/low cuts below)
        constexpr float sAimReachSteepExtra = 8.0f;
        constexpr float sAimHold = 0.2f; // HSC_AIM_HOLD
        constexpr float sShortReachPast = 5.0f; // HSC_SHORT_REACH
        constexpr float sShortReachMost = 25.0f;
        constexpr float sThrustReach = 6.0f; // HSC_THRUST_LUNGE[2]
        constexpr float sThrustDrawBack = 0.35f; // HSC_THRUST_LUNGE[3]

        float smoothStep(float x)
        {
            x = std::clamp(x, 0.0f, 1.0f);
            return x * x * (3.0f - 2.0f * x);
        }

        void finish(WheelAim& aim, float angle)
        {
            const float ca = std::cos(aim.mAzimuth), sa = std::sin(aim.mAzimuth);
            const float ce = std::cos(aim.mElevation), se = std::sin(aim.mElevation);
            aim.mDirection = JPH::Vec3(sa * ce, ca * ce, se);
            // Spanned by the aim and the stroke (the wind-up's opposite).
            const float sx = -std::cos(angle), sy = -std::sin(angle);
            const JPH::Vec3 screenRight(ca, -sa, 0.0f);
            const JPH::Vec3 screenUp(-sa * se, -ca * se, ce);
            const JPH::Vec3 stroke = screenRight * sx + screenUp * sy;
            aim.mPlaneNormal = stroke.Cross(aim.mDirection).NormalizedOr(JPH::Vec3::sAxisX());
        }
    }

    WheelAim solveWheelAim(const WheelAimInput& input, float angle, float tip)
    {
        WheelAim aim;
        aim.mPlayer = input.mPlayer;
        aim.mThrustness = std::clamp((-std::sin(angle) - 0.85f) / 0.15f, 0.0f, 1.0f);
        float elevation = -std::clamp(input.mLookPitch, -0.6f, 0.6f);
        aim.mLowest = std::min(sLowStance, 1.3f);
        aim.mFloor = (input.mFoeDowned && input.mCrouched) ? 1.38f
            : (input.mFoeDowned || input.mCrouched)        ? std::max(aim.mLowest, sDownAim)
                                                           : aim.mLowest;
        float baseAzimuth = 0.0f;
        // Player crosshair ray: zero auto-aim deflection. In 1st person, lock
        // the aim direction and plane anchor directly to the camera eye ray so
        // every slash, chop, diagonal, and thrust slices straight through the
        // crosshair at all depths.
        if (input.mPlayer && input.mRayOrigin && input.mRayDirection)
        {
            const JPH::Vec3 ray = input.mRayDirection->NormalizedOr(JPH::Vec3::sAxisY());
            const JPH::Vec3 up = JPH::Vec3::sAxisZ();
            const JPH::Vec3 flatRay = ray - up * ray.Dot(up);
            const float flatRayLen = flatRay.Length();
            const float rayPitch = std::atan2(ray.GetZ(), std::max(flatRayLen, 1e-4f));
            const float rayAzimuth = flatRayLen > 1e-3f ? std::atan2(ray.GetX(), ray.GetY()) : 0.0f;
            float sweet = 35.0f + 0.55f * tip;
            if (input.mPointReach > sweet)
                sweet += (input.mPointReach - sweet) * aim.mThrustness;
            if (input.mFirstPerson)
            {
                aim.mFirstPerson = true;
                aim.mEyeOffset = *input.mRayOrigin;
                baseAzimuth = std::clamp(rayAzimuth, -1.2f, 1.2f);
                elevation = std::clamp(rayPitch, -aim.mFloor, sHighAim);
                const bool steepLow = input.mFoeDowned || elevation < -0.45f;
                const float lowDist = input.mFoe ? std::min(input.mFoe->Length(), sweet + 45.0f) : (sweet + 25.0f);
                if (aim.mThrustness > 0.0f)
                    aim.mDistance = steepLow ? std::max(sweet, lowDist) : sweet;
                else
                    aim.mDistance = steepLow ? lowDist : 0.0f;
            }
            else
            {
                const JPH::Vec3 axis = flatRay.NormalizedOr(JPH::Vec3::sAxisY()) * sweet;
                // In 3rd-person view, pitching upward clips the orbital camera against
                // terrain below the chest (origin.z < 0), which would put the sweet-spot
                // projection near/below chest height even when staring into the sky.
                JPH::Vec3 origin = *input.mRayOrigin;
                if (ray.GetZ() > 0.05f && origin.GetZ() < 12.0f)
                    origin.SetZ(12.0f);
                const JPH::Vec3 toAxis = axis - origin;
                float depth = toAxis.Dot(ray);
                if (flatRay.LengthSq() > 0.01f)
                    depth = std::min((toAxis - up * toAxis.Dot(up)).Dot(flatRay) / flatRay.LengthSq(), 2.0f * toAxis.Length());
                const JPH::Vec3 local = origin + ray * std::max(depth, 30.0f);
                const float flat = std::hypot(local.GetX(), local.GetY());
                if (local.GetY() > 1.0f && flat > 1.0f)
                {
                    const float azimuth = std::atan2(local.GetX(), local.GetY());
                    float pitch = std::atan2(local.GetZ(), flat);
                    if (ray.GetZ() > 0.05f)
                        pitch = std::max(pitch, rayPitch);
                    if (std::isfinite(azimuth) && std::isfinite(pitch))
                    {
                        baseAzimuth = std::clamp(azimuth, -0.8f, 0.8f);
                        elevation = std::clamp(pitch, -aim.mFloor, sHighAim);
                        aim.mDistance = local.Length();
                    }
                }
                else
                {
                    baseAzimuth = std::clamp(rayAzimuth, -0.8f, 0.8f);
                    elevation = std::clamp(rayPitch, -aim.mFloor, sHighAim);
                    aim.mDistance = sweet + 15.0f;
                }
            }
        }
        // Foe distance for lunge step-in (both player & NPC), while angular
        // foe-assist is strictly NPC-only (zero player auto-aim).
        float azimuthOut = baseAzimuth;
        if (input.mFoe)
        {
            const JPH::Vec3 foe = *input.mFoe;
            const float flat = std::hypot(foe.GetX(), foe.GetY());
            const float reachDist
                = (input.mPlayer && input.mFoeDowned && foe.GetZ() < -35.0f) ? foe.Length() : flat;
            aim.mLungeGap = reachDist - (input.mArmLength + 0.6f * tip + 12.0f);
            if (!input.mPlayer)
            {
                const float defaultReach = std::max(tip + 40.0f, input.mArmLength + tip + 30.0f);
                const float reach = input.mAssistReach > 0.0f ? input.mAssistReach : defaultReach;
                if (input.mFoeDowned && flat <= 1.0f && foe.GetZ() < -5.0f)
                {
                    aim.mFoeAssist = 1.0f;
                    azimuthOut = baseAzimuth;
                    elevation = -aim.mFloor;
                    aim.mDistance = std::abs(foe.GetZ());
                }
                else if (flat > 1.0f && flat < reach)
                {
                    const float azimuth = std::atan2(foe.GetX(), foe.GetY());
                    const bool closeDowned = input.mFoeDowned && flat < 70.0f;
                    const float assistFull = (closeDowned ? 65.0f : 45.0f) * sDegree;
                    const float assistFade = (closeDowned ? 95.0f : 70.0f) * sDegree;
                    aim.mFoeAssist = std::clamp(
                        (assistFade - std::abs(azimuth - baseAzimuth)) / (assistFade - assistFull), 0.0f, 1.0f);
                    azimuthOut = baseAzimuth + (azimuth - baseAzimuth) * aim.mFoeAssist;
                    const float foePitch = std::clamp(std::atan2(foe.GetZ(), flat), -aim.mFloor, sHighAim);
                    elevation += (foePitch - elevation) * aim.mFoeAssist;
                    if (aim.mFoeAssist > 0.0f)
                        aim.mDistance = foe.Length();
                }
                if (!std::isfinite(azimuthOut) || !std::isfinite(elevation) || !std::isfinite(aim.mFoeAssist))
                {
                    azimuthOut = aim.mFoeAssist = 0.0f;
                    elevation = -std::clamp(input.mLookPitch, -0.6f, 0.6f);
                }
            }
        }
        aim.mAzimuth = azimuthOut;
        aim.mElevation = elevation;
        finish(aim, angle);
        return aim;
    }

    void steerWheelAim(WheelAim& aim, float angle, float steerX, float steerY, bool autoAttack)
    {
        const float azCap = aim.mFirstPerson ? 1.2f : 0.8f;
        aim.mAzimuth = std::clamp(aim.mAzimuth + steerX, -azCap, azCap);
        aim.mElevation = std::clamp(aim.mElevation + steerY, -aim.mFloor, sHighAim);
        // Low aims bend forward into the low stance; high aims lift the chest.
        // Player clicks as well as drags follow the crosshair plane.
        const float span = std::max(0.05f, aim.mLowest - sLowStart);
        const bool aimActive = aim.mPlayer || !autoAttack || aim.mFoeAssist > 0.0f;
        const bool planed = aimActive && aim.mThrustness < 1.0f;
        // Both downward chops and downward thrusts stoop into the low stance
        // so short blades and long weapons alike can reach a prone target.
        aim.mLowWant = aimActive ? smoothStep((-aim.mElevation - sLowStart) / span) : 0.0f;
        aim.mHighWant = planed ? smoothStep((aim.mElevation - sHighStart) / 0.75f) : 0.0f;
        finish(aim, angle);
    }

    float planeWeight(const WheelAim& aim, float angle, bool autoAttack, float u, bool asCut, bool asWind, float fadeLag)
    {
        if (aim.mThrustness >= 1.0f || (!aim.mPlayer && autoAttack && aim.mFoeAssist <= 0.0f))
            return 0.0f;
        const float share
            = (1.0f - aim.mThrustness) * (!aim.mPlayer && autoAttack ? aim.mFoeAssist * sAssistClick : 1.0f);
        // Low chambers stay out of it during wind-up; their cuts seat into the
        // aimed plane over the cut's first fifth, and hold the plane cleanly
        // across the viewport before easing out at the end of follow-through.
        const float low = std::clamp((std::sin(angle) + 0.3f) / 0.6f, 0.0f, 1.0f);
        if (asCut && u >= 1.0f)
        {
            const float cu = u - 1.0f;
            const float fadeFrom = 0.84f + 0.03f * aim.mFoeAssist;
            const float lag = std::isfinite(fadeLag) ? std::clamp(fadeLag, 0.0f, 1.0f) : 0.0f;
            return share * (low + (1.0f - low) * smoothStep(cu / 0.20f))
                * (1.0f - smoothStep((cu - lag - fadeFrom) / 0.11f));
        }
        if (asWind)
            return share * smoothStep((u - 0.5f) / 0.5f) * low;
        return 0.0f;
    }

    void putInPlane(ChamberPose& pose, const WheelAim& aim, float weight, const JPH::Vec3& bladeAxis, float tip)
    {
        if (weight <= 0.0f)
            return;
        const float origY = pose.mHand.GetY();
        const float origZ = pose.mHand.GetZ();
        const float steepDown = (aim.mPlayer && aim.mFirstPerson)
            ? smoothStep((-aim.mElevation - 0.82f) / 0.28f)
            : 0.0f;
        const float eyeKeep = 1.0f - steepDown;
        const float eyeShare = aim.mFirstPerson ? weight * eyeKeep : 0.0f;
        // 1. Spherical 3D aim rotation: carry the authored chest-space stroke
        //    (hand, blade orientation, and elbow pole) from +Y onto
        //    (mAzimuth, mElevation) without foreshortening forward arm reach.
        if (std::isfinite(aim.mAzimuth) && std::isfinite(aim.mElevation)
            && (std::abs(aim.mAzimuth) > 1e-4f || std::abs(aim.mElevation) > 1e-4f))
        {
            float handPitchShare = 1.0f;
            if (!aim.mFirstPerson && aim.mElevation > 0.0f && origY < 12.0f)
                handPitchShare = 0.35f + 0.65f * smoothStep((origY + 4.0f) / 16.0f);
            const JPH::Quat handTurn
                = (JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), -aim.mAzimuth * weight)
                    * JPH::Quat::sRotation(JPH::Vec3::sAxisX(), aim.mElevation * weight * handPitchShare))
                      .Normalized();
            const JPH::Quat rotTurn = (JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), -aim.mAzimuth * weight)
                * JPH::Quat::sRotation(JPH::Vec3::sAxisX(), aim.mElevation * weight))
                                          .Normalized();
            pose.mHand = handTurn * pose.mHand;
            if (!aim.mFirstPerson && aim.mElevation > 0.0f && origY < 8.0f && pose.mHand.GetZ() < origZ)
                pose.mHand.SetZ(origZ);
            pose.mRotation = (rotTurn * pose.mRotation).Normalized();
            pose.mPole = (rotTurn * pose.mPole).NormalizedOr(pose.mPole);
        }
        // 2. Seat hand and blade onto the stroke plane. In 1st person, center
        //    all swing arcs around the eye sightline (grip 6.5 u below the eye
        //    so gauntlets/crossguard stay below the reticle) and cant the blade
        //    so the striking sweet-spot (0.75 * tip) lies directly on the exact
        //    eye-crosshair plane (P - eye) . normal == 0 across the entire sweep.
        const JPH::Vec3 normal = aim.mPlaneNormal;
        JPH::Vec3 planeAnchor = JPH::Vec3::sZero();
        if (eyeShare > 0.0f)
        {
            const float ca = std::cos(aim.mAzimuth), sa = std::sin(aim.mAzimuth);
            const float ce = std::cos(aim.mElevation), se = std::sin(aim.mElevation);
            const JPH::Vec3 screenUp(-sa * se, -ca * se, ce);
            const JPH::Vec3 handOrigin = aim.mEyeOffset - screenUp * 8.0f - aim.mDirection * 2.0f;
            pose.mHand += handOrigin * eyeShare;
            planeAnchor = (aim.mEyeOffset - screenUp * 6.5f) * eyeShare;
        }
        const JPH::Vec3 blade = (pose.mRotation * bladeAxis).NormalizedOr(JPH::Vec3::sAxisY());
        // Keep the blade locked onto the plane across the full slash (including
        // late follow-through where authored keys drop to -0.65), while leaving
        // chambers nearly perpendicular to the plane (> 70 deg) unflipped.
        const float across = std::abs(normal.Dot(blade));
        const float bladeAlign = smoothStep((0.94f - across) / 0.18f);
        const float bladeWeight = weight * bladeAlign;
        JPH::Vec3 targetBlade = (blade - normal * (normal.Dot(blade) * bladeWeight)).NormalizedOr(blade);
        pose.mHand -= normal * (normal.Dot(pose.mHand - planeAnchor) * weight);
        if (eyeShare > 1e-3f && tip > 5.0f && bladeWeight > 1e-3f)
        {
            const float eyePlaneGap = normal.Dot(aim.mEyeOffset * eyeShare - pose.mHand);
            const float sinCant = std::clamp(eyePlaneGap / std::max(0.75f * tip, 18.0f), -0.36f, 0.36f) * bladeAlign;
            const float cosCant = std::sqrt(std::max(0.0f, 1.0f - sinCant * sinCant));
            targetBlade = (targetBlade * cosCant + normal * sinCant).NormalizedOr(targetBlade);
        }
        pose.mRotation = (JPH::Quat::sFromTo(blade, targetBlade) * pose.mRotation).Normalized();
        if (aim.mDistance > 0.0f)
        {
            const JPH::Vec3 tipAt = pose.mHand + targetBlade * tip;
            const float along = tipAt.Dot(aim.mDirection);
            float align = smoothStep((tipAt.NormalizedOr(JPH::Vec3::sAxisY()).Dot(aim.mDirection) - 0.5f) / 0.4f);
            if (aim.mPlayer && aim.mElevation < -0.70f)
                align = std::max(align, smoothStep((-aim.mElevation - 0.70f) / 0.30f));
            const float steep = std::clamp((std::abs(aim.mElevation) - 0.25f) / 0.65f, 0.0f, 1.0f);
            const float steepExtra = aim.mElevation < -0.35f ? 22.0f : sAimReachSteepExtra;
            const float maxReach = sAimReach + steepExtra * steep;
            const float out = std::clamp(aim.mDistance - along, 0.0f, maxReach) * align * weight;
            if (std::isfinite(out))
                pose.mHand += aim.mDirection * out;
        }
    }

    void turnThrust(ChamberPose& pose, const WheelAim& aim, float share)
    {
        if (!(share > 0.0f) || !std::isfinite(aim.mAzimuth) || !std::isfinite(aim.mElevation))
            return;
        const JPH::Quat turn = (JPH::Quat::sRotation(JPH::Vec3::sAxisZ(), -aim.mAzimuth * share)
            * JPH::Quat::sRotation(JPH::Vec3::sAxisX(), aim.mElevation * share))
                                   .Normalized();
        pose.mHand = turn * pose.mHand;
        if (aim.mFirstPerson)
        {
            const float ca = std::cos(aim.mAzimuth), sa = std::sin(aim.mAzimuth);
            const float ce = std::cos(aim.mElevation), se = std::sin(aim.mElevation);
            const JPH::Vec3 screenUp(-sa * se, -ca * se, ce);
            pose.mHand += (aim.mEyeOffset - screenUp * 9.5f) * std::min(share, 1.0f);
        }
        pose.mRotation = (turn * pose.mRotation).Normalized();
        pose.mPole = (turn * pose.mPole).NormalizedOr(pose.mPole);
    }

    void reachShort(ChamberPose& pose, const WheelAim& aim, float shownU, float tip)
    {
        if (!(aim.mDistance > 0.0f) || !(aim.mThrustness > 0.0f))
            return;
        const float share = aim.mThrustness * smoothStep((shownU - 1.3f) / 0.5f);
        const float tipAlong = pose.mHand.Dot(aim.mDirection) + tip;
        const float maxOut = aim.mElevation < -0.45f ? (sAimReach + 16.0f) : sShortReachMost;
        const float out = std::clamp(aim.mDistance + sShortReachPast - tipAlong, 0.0f, maxOut) * share;
        if (std::isfinite(out))
            pose.mHand += aim.mDirection * out;
    }

    float thrustDrive(const WheelAim& aim, bool player, float u, bool asCut)
    {
        if (aim.mThrustness <= 0.0f || !player)
            return 0.0f;
        if (asCut)
            return aim.mThrustness * smoothStep((u - 1.0f) / 0.5f);
        return -aim.mThrustness * sThrustDrawBack * smoothStep((u - 0.5f) / 0.5f);
    }

    void reachThrust(ChamberPose& pose, float drive, const JPH::Vec3& bladeAxis, bool shortStriker)
    {
        if (drive <= 0.0f || shortStriker)
            return;
        const JPH::Vec3 along = (pose.mRotation * bladeAxis).NormalizedOr(JPH::Vec3::sAxisY());
        pose.mHand += along * (sThrustReach * drive);
    }

    void pointThrust(ChamberPose& pose, const WheelAim& aim, float share, const JPH::Vec3& bladeAxis, float tip)
    {
        if (!(share > 0.0f) || !(tip > 1.0f))
            return;
        const JPH::Vec3 rayOrigin = aim.mFirstPerson ? aim.mEyeOffset * std::min(share, 1.0f) : JPH::Vec3::sZero();
        const JPH::Vec3 blade = (pose.mRotation * bladeAxis).NormalizedOr(JPH::Vec3::sAxisY());
        const float tipDepth = (pose.mHand + blade * tip - rayOrigin).Dot(aim.mDirection);
        if (!std::isfinite(tipDepth) || tipDepth < 0.5f * tip)
            return;
        const JPH::Vec3 handRel = pose.mHand - rayOrigin;
        const float handAlong = handRel.Dot(aim.mDirection);
        const JPH::Vec3 perp = handRel - aim.mDirection * handAlong;
        const float alongTip = std::sqrt(std::max(0.25f * tip * tip, tip * tip - perp.LengthSq()));
        const float depth = handAlong + alongTip;
        if (!std::isfinite(depth) || depth < 0.5f * tip)
            return;
        const JPH::Vec3 wanted = (rayOrigin + aim.mDirection * depth - pose.mHand).NormalizedOr(blade);
        JPH::Vec3 axis;
        float angle = 0.0f;
        JPH::Quat::sFromTo(blade, wanted).GetAxisAngle(axis, angle);
        angle = std::min(angle, 45.0f * sDegree) * std::min(share, 1.0f);
        if (!(angle > 1e-5f) || !std::isfinite(angle))
            return;
        pose.mRotation = (JPH::Quat::sRotation(axis, angle) * pose.mRotation).Normalized();
    }

    void fitTwoHandedWheelPose(ChamberPose& pose, const std::optional<JPH::Vec3>& rightShoulder, float rightArmLength,
        const std::optional<JPH::Vec3>& leftShoulder, float leftArmLength,
        const std::optional<JPH::Vec3>& supportFromHand, const WheelAim* aim, float planeWeight,
        const JPH::Vec3& bladeAxis, float tip)
    {
        const bool hasRight = rightShoulder.has_value() && std::isfinite(rightArmLength) && rightArmLength > 1.0f;
        const bool hasLeft = leftShoulder.has_value() && supportFromHand.has_value() && std::isfinite(leftArmLength)
            && leftArmLength > 1.0f;
        if (!hasRight && !hasLeft)
            return;

        constexpr float sReachMargin = 0.94f;
        const float rLimit = hasRight ? sReachMargin * rightArmLength : 0.0f;
        const float lLimit = hasLeft ? sReachMargin * leftArmLength : 0.0f;
        const bool inCutPlane = aim && planeWeight > 1e-3f && aim->mThrustness < 0.99f
            && aim->mPlaneNormal.LengthSq() > 0.5f;
        const JPH::Vec3 normal = inCutPlane ? aim->mPlaneNormal.Normalized() : JPH::Vec3::sAxisX();

        auto clampSpheres = [&](JPH::Vec3 hand, const JPH::Vec3& supOffset) {
            // Prefer keeping `hand` in its current stroke plane when the plane
            // slices comfortably through the shoulder reach spheres.
            if (inCutPlane)
            {
                for (int pass = 0; pass < 3; ++pass)
                {
                    if (hasLeft)
                    {
                        const JPH::Vec3 cL = *leftShoulder - supOffset;
                        const float h = (hand - cL).Dot(normal);
                        if (std::abs(h) < lLimit * 0.96f)
                        {
                            const float r2d = std::sqrt(std::max(0.0f, lLimit * lLimit - h * h));
                            const JPH::Vec3 c2d = cL + normal * h;
                            JPH::Vec3 d = hand - c2d;
                            d -= normal * d.Dot(normal);
                            const float len = d.Length();
                            if (len > r2d && len > 1e-5f)
                                hand = c2d + d * (r2d / len);
                        }
                    }
                    if (hasRight)
                    {
                        const JPH::Vec3 cR = *rightShoulder;
                        const float h = (hand - cR).Dot(normal);
                        if (std::abs(h) < rLimit * 0.96f)
                        {
                            const float r2d = std::sqrt(std::max(0.0f, rLimit * rLimit - h * h));
                            const JPH::Vec3 c2d = cR + normal * h;
                            JPH::Vec3 d = hand - c2d;
                            d -= normal * d.Dot(normal);
                            const float len = d.Length();
                            if (len > r2d && len > 1e-5f)
                                hand = c2d + d * (r2d / len);
                        }
                    }
                }
            }
            // Exact 3D projection onto B(cL, lLimit) \cap B(cR, rLimit).
            // Check each single sphere first; if projected onto one still lies
            // outside the other, project analytically onto their intersection
            // circle (or the nearest point on B(cR, rLimit) if disjoint).
            if (hasLeft && !hasRight)
            {
                const JPH::Vec3 cL = *leftShoulder - supOffset;
                const JPH::Vec3 d = hand - cL;
                const float len = d.Length();
                if (len > lLimit && len > 1e-5f)
                    hand = cL + d * (lLimit / len);
                return hand;
            }
            if (hasRight && !hasLeft)
            {
                const JPH::Vec3 d = hand - *rightShoulder;
                const float len = d.Length();
                if (len > rLimit && len > 1e-5f)
                    hand = *rightShoulder + d * (rLimit / len);
                return hand;
            }
            const JPH::Vec3 cR = *rightShoulder;
            const JPH::Vec3 cL = *leftShoulder - supOffset;
            const float dR0 = (hand - cR).Length();
            const float dL0 = (hand - cL).Length();
            if (dR0 <= rLimit && dL0 <= lLimit)
                return hand;
            if (dL0 > lLimit && dL0 > 1e-5f)
            {
                const JPH::Vec3 pL = cL + (hand - cL) * (lLimit / dL0);
                if ((pL - cR).Length() <= rLimit + 1e-5f)
                    return pL;
            }
            if (dR0 > rLimit && dR0 > 1e-5f)
            {
                const JPH::Vec3 pR = cR + (hand - cR) * (rLimit / dR0);
                if ((pR - cL).Length() <= lLimit + 1e-5f)
                    return pR;
            }
            const JPH::Vec3 axis = cL - cR;
            const float dist = axis.Length();
            if (dist < 1e-5f)
            {
                const float rMin = std::min(rLimit, lLimit);
                const JPH::Vec3 d = hand - cR;
                const float len = d.Length();
                return len > rMin && len > 1e-5f ? cR + d * (rMin / len) : hand;
            }
            const JPH::Vec3 dir = axis / dist;
            if (dist >= rLimit + lLimit)
                return cR + dir * rLimit;
            if (dist + lLimit <= rLimit)
            {
                const JPH::Vec3 d = hand - cL;
                const float len = d.Length();
                return len > 1e-5f ? cL + d * (lLimit / len) : cL;
            }
            if (dist + rLimit <= lLimit)
            {
                const JPH::Vec3 d = hand - cR;
                const float len = d.Length();
                return len > 1e-5f ? cR + d * (rLimit / len) : cR;
            }
            const float x = (dist * dist + rLimit * rLimit - lLimit * lLimit) / (2.0f * dist);
            const float rho = std::sqrt(std::max(0.0f, rLimit * rLimit - x * x));
            const JPH::Vec3 center = cR + dir * x;
            JPH::Vec3 perp = (hand - center) - dir * (hand - center).Dot(dir);
            if (perp.LengthSq() < 1e-8f)
            {
                const JPH::Vec3 ref = std::abs(dir.GetZ()) < 0.9f ? JPH::Vec3::sAxisZ() : JPH::Vec3::sAxisY();
                perp = dir.Cross(ref);
            }
            return center + perp.NormalizedOr(JPH::Vec3::sAxisY()) * rho;
        };

        const int outerPasses = hasLeft ? 3 : 1;
        for (int iter = 0; iter < outerPasses; ++iter)
        {
            const JPH::Vec3 supOffset = hasLeft ? (pose.mRotation * *supportFromHand) : JPH::Vec3::sZero();
            const JPH::Vec3 clamped = clampSpheres(pose.mHand, supOffset);
            const bool moved = (clamped - pose.mHand).LengthSq() > 1e-6f;
            pose.mHand = clamped;
            if (!moved)
                break;

            // If 3D reach clamping pulled a 1st-person slash/chop off its plane
            // anchor, re-cant the blade so the striking sweet-spot (0.75 * tip)
            // still slices directly through the eye-crosshair plane.
            const float eyeKeep = (aim && aim->mPlayer && aim->mFirstPerson)
                ? 1.0f - smoothStep((-aim->mElevation - 0.82f) / 0.28f)
                : 1.0f;
            if (inCutPlane && aim->mFirstPerson && eyeKeep > 1e-3f && tip > 5.0f)
            {
                const float eyeShare = std::clamp(planeWeight, 0.0f, 1.0f);
                const JPH::Vec3 blade = (pose.mRotation * bladeAxis).NormalizedOr(JPH::Vec3::sAxisY());
                const float across = std::abs(normal.Dot(blade));
                const float bladeAlign = smoothStep((0.94f - across) / 0.18f);
                const float bladeWeight = eyeShare * bladeAlign;
                if (bladeWeight > 1e-3f)
                {
                    JPH::Vec3 inPlane = (blade - normal * (normal.Dot(blade) * bladeWeight)).NormalizedOr(blade);
                    const float eyePlaneGap = normal.Dot(aim->mEyeOffset * (eyeShare * eyeKeep) - pose.mHand);
                    const float sinCant
                        = std::clamp(eyePlaneGap / std::max(0.75f * tip, 18.0f), -0.58f, 0.58f) * bladeAlign * eyeKeep;
                    const float cosCant = std::sqrt(std::max(0.0f, 1.0f - sinCant * sinCant));
                    const JPH::Vec3 targetBlade = (inPlane * cosCant + normal * sinCant).NormalizedOr(inPlane);
                    pose.mRotation = (JPH::Quat::sFromTo(blade, targetBlade) * pose.mRotation).Normalized();
                }
            }
        }
        if (hasLeft)
        {
            const JPH::Vec3 supOffset = pose.mRotation * *supportFromHand;
            pose.mHand = clampSpheres(pose.mHand, supOffset);
        }
    }

    void clearWeaponFromShield(ChamberPose& pose, const JPH::Vec3& bladeAxis, const ShieldClearanceInput& input)
    {
        const float halfW = std::clamp(input.mShieldHalfWidth, 6.0f, 18.0f);
        const float halfH = std::clamp(input.mShieldHalfHeight, 8.0f, 28.0f);
        const float depth = std::clamp(input.mShieldDepth, 5.0f, 14.0f);
        const float shieldRightX = input.mShieldCenter.GetX() + halfW;
        const float shieldFrontY = input.mShieldCenter.GetY() + depth;
        const float zDelta = pose.mHand.GetZ() - input.mShieldCenter.GetZ();
        const bool inVerticalBand = std::abs(zDelta) < halfH + 5.0f;
        const float minRestRightX = std::max(input.mShieldGuarding ? 3.0f : 0.0f, shieldRightX + 3.0f);
        const float minCutRightX = std::max(-2.0f, input.mShieldCenter.GetX() + 0.45f * halfW + 4.0f);

        if (inVerticalBand)
        {
            const float xLimit = input.mCutting ? minCutRightX : minRestRightX;
            const float xOverlap = (shieldRightX + 3.0f) - pose.mHand.GetX();
            const float yOverlap = (shieldFrontY + 4.0f) - pose.mHand.GetY();
            if (xOverlap > 0.0f && yOverlap > 0.0f)
            {
                if (input.mCutting)
                {
                    // Active right-to-left slash: keep the hilt cleanly in front of
                    // the shield face while limiting cross-chest depth past midline.
                    if (pose.mHand.GetX() < xLimit)
                        pose.mHand.SetX(xLimit);
                    pose.mHand.SetY(std::max(pose.mHand.GetY(), shieldFrontY + 4.0f));
                }
                else
                {
                    // Guard / wind / recover: keep the right hand to the right of
                    // the shield pocket instead of clipping through its boss.
                    pose.mHand.SetX(std::max(pose.mHand.GetX(), minRestRightX));
                    if (yOverlap > 6.0f)
                        pose.mHand.SetY(pose.mHand.GetY() + 0.35f * (yOverlap - 6.0f));
                }
            }
            else if (!input.mCutting && pose.mHand.GetX() < xLimit && pose.mHand.GetY() < shieldFrontY + 8.0f)
            {
                pose.mHand.SetX(xLimit);
            }
        }

        // Keep the weapon blade from pointing backward-left straight through the shield.
        if (pose.mHand.GetX() < shieldRightX + 10.0f && std::abs(zDelta) < halfH + 10.0f)
        {
            const JPH::Vec3 blade = (pose.mRotation * bladeAxis).NormalizedOr(JPH::Vec3::sAxisY());
            if (blade.GetX() < -0.22f && blade.GetY() < 0.50f)
            {
                const float pushFwd = std::clamp((0.55f - blade.GetY()) / 0.55f, 0.0f, 1.0f);
                JPH::Vec3 targetBlade(blade.GetX() * (1.0f - 0.55f * pushFwd),
                    std::max(blade.GetY(), 0.55f), blade.GetZ() + 0.20f * pushFwd);
                targetBlade = targetBlade.NormalizedOr(JPH::Vec3::sAxisY());
                JPH::Vec3 axis;
                float angle = 0.0f;
                JPH::Quat::sFromTo(blade, targetBlade).GetAxisAngle(axis, angle);
                if (angle > 1e-4f && std::isfinite(angle))
                    pose.mRotation = (JPH::Quat::sRotation(axis, angle) * pose.mRotation).Normalized();
            }
        }

        if (input.mRightShoulder && std::isfinite(input.mRightArmLength) && input.mRightArmLength > 1.0f)
        {
            const float maxReach = 0.94f * input.mRightArmLength;
            const JPH::Vec3 fromShoulder = pose.mHand - *input.mRightShoulder;
            const float len = fromShoulder.Length();
            if (len > maxReach && len > 1e-4f)
                pose.mHand = *input.mRightShoulder + fromShoulder * (maxReach / len);
        }
    }
}
