#include <ragdollcore/motiontrack.hpp>

#include <ragdollcore/twoboneik.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

namespace RagdollCore
{
    namespace
    {
        constexpr float sPi = 3.14159265358979323846f;
        constexpr float sDegToRad = sPi / 180.0f;

        float smooth01(float x) noexcept
        {
            const float u = std::clamp(x, 0.0f, 1.0f);
            return u * u * (3.0f - 2.0f * u);
        }

        std::string trim(std::string_view sv)
        {
            const std::size_t hash = sv.find('#');
            if (hash != std::string_view::npos)
                sv = sv.substr(0, hash);
            const std::size_t first = sv.find_first_not_of(" \t\r\n");
            if (first == std::string_view::npos)
                return {};
            const std::size_t last = sv.find_last_not_of(" \t\r\n");
            return std::string(sv.substr(first, last - first + 1));
        }

        std::optional<MotionHeadingRef> parseHeadingRef(std::string_view token) noexcept
        {
            if (token == "entry")
                return MotionHeadingRef::Entry;
            if (token == "exit")
                return MotionHeadingRef::Exit;
            return std::nullopt;
        }

        std::optional<MotionProgressSignal> parseProgressSignal(std::string_view token) noexcept
        {
            if (token == "none")
                return MotionProgressSignal::None;
            if (token == "roll_theta")
                return MotionProgressSignal::RollTheta;
            if (token == "pelvis_height")
                return MotionProgressSignal::PelvisHeight;
            if (token == "travel")
                return MotionProgressSignal::Travel;
            return std::nullopt;
        }

        std::optional<MotionAbortResult> parseAbortResult(std::string_view token) noexcept
        {
            if (token == "fall")
                return MotionAbortResult::Fall;
            if (token == "stand")
                return MotionAbortResult::Stand;
            if (token == "back")
                return MotionAbortResult::Back;
            return std::nullopt;
        }

        std::optional<MotionBallJoint> parseBallJoint(std::string_view token) noexcept
        {
            if (token == "spine")
                return MotionBallJoint::Spine;
            if (token == "head")
                return MotionBallJoint::Head;
            if (token == "left_thigh")
                return MotionBallJoint::LeftThigh;
            if (token == "right_thigh")
                return MotionBallJoint::RightThigh;
            if (token == "left_upper_arm")
                return MotionBallJoint::LeftUpperArm;
            if (token == "right_upper_arm")
                return MotionBallJoint::RightUpperArm;
            return std::nullopt;
        }

        std::optional<MotionHingeJoint> parseHingeJoint(std::string_view token) noexcept
        {
            if (token == "left_knee")
                return MotionHingeJoint::LeftKnee;
            if (token == "right_knee")
                return MotionHingeJoint::RightKnee;
            if (token == "left_elbow")
                return MotionHingeJoint::LeftElbow;
            if (token == "right_elbow")
                return MotionHingeJoint::RightElbow;
            return std::nullopt;
        }

        std::optional<MotionEffector> parseEffector(std::string_view token) noexcept
        {
            if (token == "left_hand")
                return MotionEffector::LeftHand;
            if (token == "right_hand")
                return MotionEffector::RightHand;
            if (token == "left_foot")
                return MotionEffector::LeftFoot;
            if (token == "right_foot")
                return MotionEffector::RightFoot;
            if (token == "left_knee")
                return MotionEffector::LeftKnee;
            if (token == "right_knee")
                return MotionEffector::RightKnee;
            if (token == "hip")
                return MotionEffector::Hip;
            if (token == "shoulder")
                return MotionEffector::Shoulder;
            return std::nullopt;
        }

        JPH::Quat shortestArc(JPH::Vec3Arg from, JPH::Vec3Arg to) noexcept
        {
            const JPH::Vec3 a = from.NormalizedOr(JPH::Vec3::sAxisZ());
            const JPH::Vec3 b = to.NormalizedOr(JPH::Vec3::sAxisZ());
            const float dot = std::clamp(a.Dot(b), -1.0f, 1.0f);
            if (dot > 0.99999f)
                return JPH::Quat::sIdentity();
            if (dot < -0.99999f)
            {
                JPH::Vec3 ortho = a.Cross(JPH::Vec3::sAxisX());
                if (ortho.LengthSq() < 1e-5f)
                    ortho = a.Cross(JPH::Vec3::sAxisY());
                return JPH::Quat::sRotation(ortho.Normalized(), sPi);
            }
            const JPH::Vec3 axis = a.Cross(b);
            return JPH::Quat(axis.GetX(), axis.GetY(), axis.GetZ(), 1.0f + dot).Normalized();
        }

        // Swing-twist rotation matching extract_tracks.py convention:
        // R = shortestArc(bindDir, dir) * sRotation(bindDir, twist).
        JPH::Quat ballSwingTwist(JPH::Vec3Arg bindDir, JPH::Vec3Arg targetDir, float twist) noexcept
        {
            const JPH::Vec3 b = bindDir.NormalizedOr(JPH::Vec3::sAxisZ());
            const JPH::Vec3 t = targetDir.NormalizedOr(b);
            const JPH::Quat swing = shortestArc(b, t);
            if (std::abs(twist) < 1e-5f)
                return swing;
            return (swing * JPH::Quat::sRotation(b, twist)).Normalized();
        }

        // Helper for building fallback Kimodo roll tracks from roll-profiles.txt medians.
        // Note right-handed Z-up (+X right, +Y forward, +Z up):
        //   forward pitch (+Z -> +Y) is positive rotation about -X;
        //   backward pitch (+Z -> -Y) is positive rotation about +X.
        MotionTrack makeBuiltInRollTrack(std::string name, float duration, float handStartDeg, float handEndDeg,
            float footDownDeg, const std::array<float, 9>& times, const std::array<float, 9>& hipsUp,
            const std::array<float, 9>& kneeDeg, const std::array<float, 9>& travel, JPH::Vec3Arg rollAxisLocal,
            bool sideRoll, bool backRoll)
        {
            MotionTrack track;
            track.mName = std::move(name);
            track.mHeading = MotionHeadingRef::Entry;
            track.mDuration = duration;
            track.mProgress = MotionProgressSignal::RollTheta;
            track.mLeadCap = 50.0f / 360.0f;
            track.mStallTimeout = 0.35f;
            track.mAbortResult = MotionAbortResult::Fall;

            const JPH::Vec3 axis = rollAxisLocal.NormalizedOr(-JPH::Vec3::sAxisX());
            track.mRoot.reserve(9);
            track.mProgressAt.reserve(9);
            track.mMasks.reserve(9);
            for (std::size_t j = 0; j < sMotionBallJointCount; ++j)
                track.mBalls[j].reserve(9);
            for (std::size_t j = 0; j < sMotionHingeJointCount; ++j)
            {
                track.mHinges[j].reserve(9);
                track.mPoles[j].reserve(9);
            }

            for (std::size_t i = 0; i < 9; ++i)
            {
                const float s = static_cast<float>(i) / 8.0f;
                const float theta = s * 2.0f * sPi;
                MotionRootKey rk;
                rk.mS = s;
                rk.mTime = times[i];
                rk.mPelvisZ = hipsUp[i];
                rk.mTravelX = sideRoll ? (rollAxisLocal.GetY() < 0.0f ? -travel[i] : travel[i]) : 0.0f;
                rk.mTravelY = sideRoll ? 0.0f : (backRoll ? -travel[i] : travel[i]);
                JPH::Quat q = JPH::Quat::sRotation(axis, theta).Normalized();
                if (!track.mRoot.empty() && q.Dot(track.mRoot.back().mOrientation) < 0.0f)
                    q = -q;
                rk.mOrientation = q;
                track.mRoot.push_back(rk);
                track.mProgressAt.push_back(s);

                const float tuck = std::sin(sPi * s);
                const float spinePitch = (backRoll ? 0.72f : 0.92f) * tuck;
                const JPH::Vec3 spineDir(0.0f, std::sin(spinePitch), std::cos(spinePitch));
                const float headPitch = (backRoll ? 0.65f : 0.55f) * tuck;
                const JPH::Vec3 headDir(0.0f, std::sin(headPitch), std::cos(headPitch));
                track.mBalls[static_cast<std::size_t>(MotionBallJoint::Spine)].push_back({ spineDir.Normalized(), 0.0f });
                track.mBalls[static_cast<std::size_t>(MotionBallJoint::Head)].push_back({ headDir.Normalized(), 0.0f });

                const float hipFlexDeg = 35.0f + 68.0f * tuck;
                const float lungeWindow = smooth01((s * 360.0f - (footDownDeg - 25.0f)) / 45.0f);
                const float leadHipRad = (hipFlexDeg + 18.0f * lungeWindow) * sDegToRad;
                const float trailHipRad = (hipFlexDeg - 16.0f * lungeWindow) * sDegToRad;
                const JPH::Vec3 lThigh(0.0f, std::sin(leadHipRad), -std::cos(leadHipRad));
                const JPH::Vec3 rThigh(0.0f, std::sin(trailHipRad), -std::cos(trailHipRad));
                track.mBalls[static_cast<std::size_t>(MotionBallJoint::LeftThigh)].push_back({ lThigh.Normalized(), 0.0f });
                track.mBalls[static_cast<std::size_t>(MotionBallJoint::RightThigh)].push_back({ rThigh.Normalized(), 0.0f });
                // Singularity-free knee poles rotated with thigh flexion (never flipping at 90 deg).
                track.mPoles[static_cast<std::size_t>(MotionHingeJoint::LeftKnee)].push_back(
                    JPH::Vec3(0.0f, std::cos(leadHipRad), std::sin(leadHipRad)).Normalized());
                track.mPoles[static_cast<std::size_t>(MotionHingeJoint::RightKnee)].push_back(
                    JPH::Vec3(0.0f, std::cos(trailHipRad), std::sin(trailHipRad)).Normalized());

                const float armReach = smooth01((s * 360.0f - (handStartDeg - 25.0f)) / 35.0f)
                    * (1.0f - smooth01((s * 360.0f - handEndDeg) / 35.0f));
                const JPH::Vec3 lArm = JPH::Vec3(-0.22f, 0.45f + 0.45f * armReach, -0.75f + 0.20f * armReach).Normalized();
                const JPH::Vec3 rArm = JPH::Vec3(0.22f, 0.45f + 0.45f * armReach, -0.75f + 0.20f * armReach).Normalized();
                track.mBalls[static_cast<std::size_t>(MotionBallJoint::LeftUpperArm)].push_back({ lArm, 0.0f });
                track.mBalls[static_cast<std::size_t>(MotionBallJoint::RightUpperArm)].push_back({ rArm, 0.0f });
                track.mPoles[static_cast<std::size_t>(MotionHingeJoint::LeftElbow)].push_back(
                    (shortestArc(-JPH::Vec3::sAxisZ(), lArm) * (-JPH::Vec3::sAxisY())).Normalized());
                track.mPoles[static_cast<std::size_t>(MotionHingeJoint::RightElbow)].push_back(
                    (shortestArc(-JPH::Vec3::sAxisZ(), rArm) * (-JPH::Vec3::sAxisY())).Normalized());

                const float baseKneeRad = std::clamp(kneeDeg[i], 5.0f, 145.0f) * sDegToRad;
                track.mHinges[static_cast<std::size_t>(MotionHingeJoint::LeftKnee)].push_back(
                    std::clamp(baseKneeRad - 0.22f * lungeWindow, 0.08f, 2.05f));
                track.mHinges[static_cast<std::size_t>(MotionHingeJoint::RightKnee)].push_back(
                    std::clamp(baseKneeRad + 0.12f * lungeWindow, 0.08f, 2.05f));
                const float elbowRad = (0.55f + 0.50f * (1.0f - armReach)) * (0.65f + 0.35f * tuck);
                track.mHinges[static_cast<std::size_t>(MotionHingeJoint::LeftElbow)].push_back(elbowRad);
                track.mHinges[static_cast<std::size_t>(MotionHingeJoint::RightElbow)].push_back(elbowRad);

                track.mMasks.push_back({ 1.0f, 1.0f, 0.85f, 0.85f, 1.0f });
            }

            const float hStart = std::clamp(handStartDeg / 360.0f, 0.0f, 0.95f);
            const float hEnd = std::clamp(handEndDeg / 360.0f, hStart + 0.05f, 1.0f);
            const float fStart = std::clamp(footDownDeg / 360.0f, 0.55f, 0.96f);
            const float yDir = backRoll ? -1.0f : 1.0f;
            track.mContacts.push_back({ MotionEffector::RightHand, hStart, hEnd,
                JPH::Vec3(0.18f, 0.36f * yDir, -0.22f) });
            track.mContacts.push_back({ MotionEffector::LeftHand, std::min(hStart + 0.04f, hEnd - 0.04f), hEnd,
                JPH::Vec3(-0.18f, 0.28f * yDir, -0.22f) });
            track.mContacts.push_back({ MotionEffector::RightFoot, fStart, 1.0f,
                JPH::Vec3(0.14f, 0.30f * yDir, -0.35f) });
            return track;
        }

        MotionTrack makeBuiltInGetUpTrack(std::string name, bool supine)
        {
            MotionTrack track;
            track.mName = std::move(name);
            track.mHeading = MotionHeadingRef::Exit;
            track.mDuration = supine ? 1.45f : 1.30f;
            track.mProgress = MotionProgressSignal::PelvisHeight;
            track.mLeadCap = 0.25f;
            track.mStallTimeout = 0.60f;
            track.mAbortResult = MotionAbortResult::Stand;

            constexpr std::size_t n = 9;
            const std::array<float, n> heights = supine
                ? std::array<float, n>{ 0.14f, 0.16f, 0.22f, 0.34f, 0.52f, 0.70f, 0.84f, 0.94f, 1.00f }
                : std::array<float, n>{ 0.14f, 0.22f, 0.35f, 0.48f, 0.62f, 0.76f, 0.88f, 0.96f, 1.00f };
            for (std::size_t i = 0; i < n; ++i)
            {
                const float s = static_cast<float>(i) / 8.0f;
                MotionRootKey rk;
                rk.mS = s;
                rk.mTime = s * track.mDuration;
                rk.mPelvisZ = heights[i];
                rk.mTravelY = 0.22f * s;
                // Supine pitches backward (+X -> -Y -> -Z); prone pitches forward (-X -> +Y -> -Z).
                const float pitch = supine ? (0.5f * sPi * (1.0f - smooth01(s / 0.65f)))
                                           : (-0.5f * sPi * (1.0f - smooth01(s / 0.60f)));
                rk.mOrientation = JPH::Quat::sRotation(JPH::Vec3::sAxisX(), pitch).Normalized();
                track.mRoot.push_back(rk);
                track.mProgressAt.push_back(heights[i]);

                const float mid = std::sin(sPi * s);
                const float spineLean = supine ? (0.55f * mid) : (0.35f * (1.0f - s));
                track.mBalls[static_cast<std::size_t>(MotionBallJoint::Spine)].push_back(
                    { JPH::Vec3(0.0f, std::sin(spineLean), std::cos(spineLean)).Normalized(), 0.0f });
                track.mBalls[static_cast<std::size_t>(MotionBallJoint::Head)].push_back(
                    { JPH::Vec3(0.0f, 0.25f * mid, 0.97f).Normalized(), 0.0f });

                const float leadHip = (1.15f * mid) * (1.0f - 0.3f * s);
                const float trailHip = (supine ? 0.65f : 0.85f) * mid;
                track.mBalls[static_cast<std::size_t>(MotionBallJoint::RightThigh)].push_back(
                    { JPH::Vec3(0.08f, std::sin(leadHip), -std::cos(leadHip)).Normalized(), 0.0f });
                track.mBalls[static_cast<std::size_t>(MotionBallJoint::LeftThigh)].push_back(
                    { JPH::Vec3(-0.08f, std::sin(trailHip) * (supine ? 0.6f : -0.35f), -std::cos(trailHip)).Normalized(), 0.0f });
                track.mPoles[static_cast<std::size_t>(MotionHingeJoint::RightKnee)].push_back(
                    JPH::Vec3(0.0f, std::cos(leadHip), std::sin(leadHip)).Normalized());
                track.mPoles[static_cast<std::size_t>(MotionHingeJoint::LeftKnee)].push_back(
                    JPH::Vec3(0.0f, std::cos(trailHip), std::sin(trailHip)).Normalized());

                const float brace = 1.0f - smooth01((s - 0.10f) / 0.55f);
                const JPH::Vec3 lArm = JPH::Vec3(-0.30f, supine ? -0.35f * brace : 0.45f * brace, -0.82f).Normalized();
                const JPH::Vec3 rArm = JPH::Vec3(0.25f, 0.30f * brace, -0.88f).Normalized();
                track.mBalls[static_cast<std::size_t>(MotionBallJoint::LeftUpperArm)].push_back({ lArm, 0.0f });
                track.mBalls[static_cast<std::size_t>(MotionBallJoint::RightUpperArm)].push_back({ rArm, 0.0f });
                track.mPoles[static_cast<std::size_t>(MotionHingeJoint::LeftElbow)].push_back(
                    (shortestArc(-JPH::Vec3::sAxisZ(), lArm) * (-JPH::Vec3::sAxisY())).Normalized());
                track.mPoles[static_cast<std::size_t>(MotionHingeJoint::RightElbow)].push_back(
                    (shortestArc(-JPH::Vec3::sAxisZ(), rArm) * (-JPH::Vec3::sAxisY())).Normalized());

                track.mHinges[static_cast<std::size_t>(MotionHingeJoint::RightKnee)].push_back(1.45f * mid + 0.15f);
                track.mHinges[static_cast<std::size_t>(MotionHingeJoint::LeftKnee)].push_back(1.65f * mid + 0.15f);
                track.mHinges[static_cast<std::size_t>(MotionHingeJoint::LeftElbow)].push_back(0.55f + 0.55f * (1.0f - brace));
                track.mHinges[static_cast<std::size_t>(MotionHingeJoint::RightElbow)].push_back(0.55f + 0.55f * (1.0f - brace));
                track.mMasks.push_back({ 1.0f, 1.0f, 0.90f, 0.50f, 1.0f });
            }

            if (supine)
            {
                track.mContacts.push_back({ MotionEffector::LeftHand, 0.08f, 0.55f, JPH::Vec3(-0.28f, -0.22f, -0.15f) });
                track.mContacts.push_back({ MotionEffector::RightFoot, 0.30f, 1.00f, JPH::Vec3(0.16f, 0.32f, -0.38f) });
            }
            else
            {
                track.mContacts.push_back({ MotionEffector::LeftHand, 0.05f, 0.52f, JPH::Vec3(-0.22f, 0.25f, -0.18f) });
                track.mContacts.push_back({ MotionEffector::RightHand, 0.05f, 0.45f, JPH::Vec3(0.22f, 0.25f, -0.18f) });
                track.mContacts.push_back({ MotionEffector::RightFoot, 0.38f, 1.00f, JPH::Vec3(0.16f, 0.36f, -0.40f) });
            }
            return track;
        }
    }

    std::optional<MotionActiveContact> MotionTrackSample::activeContact(MotionEffector effector) const noexcept
    {
        for (const auto& c : mActiveContacts)
            if (c.mEffector == effector)
                return c;
        return std::nullopt;
    }

    bool MotionTrack::valid() const noexcept
    {
        if (mName.empty() || !(mDuration > 0.0f) || mRoot.size() < 2)
            return false;
        const std::size_t n = mRoot.size();
        if (!mProgressAt.empty() && mProgressAt.size() != n)
            return false;
        for (std::size_t j = 0; j < sMotionBallJointCount; ++j)
            if (!mBalls[j].empty() && mBalls[j].size() != n)
                return false;
        for (std::size_t j = 0; j < sMotionHingeJointCount; ++j)
        {
            if (!mHinges[j].empty() && mHinges[j].size() != n)
                return false;
            if (!mPoles[j].empty() && mPoles[j].size() != n)
                return false;
        }
        if (!mMasks.empty() && mMasks.size() != n)
            return false;
        return true;
    }

    float MotionTrack::phaseForProgress(float measuredProgress) const noexcept
    {
        const float p = std::clamp(std::isfinite(measuredProgress) ? measuredProgress : 0.0f, 0.0f, 1.0f);
        if (mRoot.size() < 2 || mProgressAt.size() != mRoot.size())
            return p;
        if (p <= mProgressAt.front())
            return mRoot.front().mS;
        if (p >= mProgressAt.back())
            return mRoot.back().mS;
        for (std::size_t i = 0; i + 1 < mProgressAt.size(); ++i)
        {
            const float p0 = mProgressAt[i];
            const float p1 = mProgressAt[i + 1];
            if (p <= p1)
            {
                const float span = p1 - p0;
                const float frac = span > 1e-5f ? std::clamp((p - p0) / span, 0.0f, 1.0f) : 0.0f;
                return mRoot[i].mS + (mRoot[i + 1].mS - mRoot[i].mS) * frac;
            }
        }
        return mRoot.back().mS;
    }

    float MotionTrack::strikePhase(MotionStrikeStage stage, float stageProgress) const noexcept
    {
        const float u = std::clamp(std::isfinite(stageProgress) ? stageProgress : 0.0f, 0.0f, 1.0f);
        const float windPeak = std::clamp(mWindPeakS.value_or(0.35f), 0.08f, 0.80f);
        const float cutEnd = std::clamp(mCutEndS.value_or(0.68f), windPeak + 0.08f, 0.96f);
        switch (stage)
        {
            case MotionStrikeStage::Guard:
                return 0.0f;
            case MotionStrikeStage::Wind:
                return u * windPeak;
            case MotionStrikeStage::Cut:
                return windPeak + u * (cutEnd - windPeak);
            case MotionStrikeStage::Recover:
                return cutEnd + u * (1.0f - cutEnd);
        }
        return 0.0f;
    }

    MotionTrackSample mirrorMotionTrackSampleX(const MotionTrackSample& sample) noexcept
    {
        MotionTrackSample out = sample;
        const auto mirrorVec = [](JPH::Vec3Arg v) { return JPH::Vec3(-v.GetX(), v.GetY(), v.GetZ()); };
        out.mTravel = mirrorVec(sample.mTravel);
        // Reflecting across YZ flips Y (roll) and Z (yaw) rotation components, keeping X (pitch).
        out.mRootOrientation = JPH::Quat(sample.mRootOrientation.GetX(), -sample.mRootOrientation.GetY(),
            -sample.mRootOrientation.GetZ(), sample.mRootOrientation.GetW())
                                   .Normalized();
        for (std::size_t j = 0; j < sMotionBallJointCount; ++j)
        {
            out.mBalls[j].mDirection = mirrorVec(sample.mBalls[j].mDirection);
            out.mBalls[j].mTwist = -sample.mBalls[j].mTwist;
        }
        std::swap(out.mBalls[static_cast<std::size_t>(MotionBallJoint::LeftThigh)],
            out.mBalls[static_cast<std::size_t>(MotionBallJoint::RightThigh)]);
        std::swap(out.mBalls[static_cast<std::size_t>(MotionBallJoint::LeftUpperArm)],
            out.mBalls[static_cast<std::size_t>(MotionBallJoint::RightUpperArm)]);

        std::swap(out.mHinges[static_cast<std::size_t>(MotionHingeJoint::LeftKnee)],
            out.mHinges[static_cast<std::size_t>(MotionHingeJoint::RightKnee)]);
        std::swap(out.mHinges[static_cast<std::size_t>(MotionHingeJoint::LeftElbow)],
            out.mHinges[static_cast<std::size_t>(MotionHingeJoint::RightElbow)]);

        for (std::size_t j = 0; j < sMotionHingeJointCount; ++j)
            if (out.mPoles[j])
                out.mPoles[j] = mirrorVec(*out.mPoles[j]);
        std::swap(out.mPoles[static_cast<std::size_t>(MotionHingeJoint::LeftKnee)],
            out.mPoles[static_cast<std::size_t>(MotionHingeJoint::RightKnee)]);
        std::swap(out.mPoles[static_cast<std::size_t>(MotionHingeJoint::LeftElbow)],
            out.mPoles[static_cast<std::size_t>(MotionHingeJoint::RightElbow)]);

        std::swap(out.mMasks[static_cast<std::size_t>(MotionLimbChannel::LeftLeg)],
            out.mMasks[static_cast<std::size_t>(MotionLimbChannel::RightLeg)]);
        std::swap(out.mMasks[static_cast<std::size_t>(MotionLimbChannel::LeftArm)],
            out.mMasks[static_cast<std::size_t>(MotionLimbChannel::RightArm)]);

        for (auto& c : out.mActiveContacts)
        {
            c.mPelvisOffset = mirrorVec(c.mPelvisOffset);
            switch (c.mEffector)
            {
                case MotionEffector::LeftHand: c.mEffector = MotionEffector::RightHand; break;
                case MotionEffector::RightHand: c.mEffector = MotionEffector::LeftHand; break;
                case MotionEffector::LeftFoot: c.mEffector = MotionEffector::RightFoot; break;
                case MotionEffector::RightFoot: c.mEffector = MotionEffector::LeftFoot; break;
                case MotionEffector::LeftKnee: c.mEffector = MotionEffector::RightKnee; break;
                case MotionEffector::RightKnee: c.mEffector = MotionEffector::LeftKnee; break;
                default: break;
            }
        }
        return out;
    }

    StrikeTrackSelection selectStrikeMotionTrack(
        const MotionTrackLibrary& lib, bool twoHanded, std::string_view lineName, bool wantRightHand) noexcept
    {
        const auto pick
            = [&](std::string_view primary, bool mirrorPrimary, std::string_view fallback, bool useClipStrikeHand = true) {
                  StrikeTrackSelection out;
                  bool usedPrimary = false;
                  if (const MotionTrack* t = lib.find(primary))
                  {
                      out.mTrack = t;
                      out.mMirrorX = mirrorPrimary;
                      usedPrimary = true;
                  }
                  else if (const MotionTrack* fb = lib.find(fallback))
                  {
                      out.mTrack = fb;
                      out.mMirrorX = false;
                  }
                  if (out.mTrack && out.mTrack->mStrikeHand && (!usedPrimary || useClipStrikeHand))
                  {
                      const bool clipRight = (*out.mTrack->mStrikeHand == 1);
                      if (clipRight != wantRightHand)
                          out.mMirrorX = !out.mMirrorX;
                  }
                  return out;
              };

        const bool isLeftCut = (lineName == "backhand" || lineName == "up-left" || lineName == "down-left");
        const bool isChop = (lineName == "chop");
        const bool isThrust = (lineName == "thrust");

        if (twoHanded)
        {
            if (isChop)
                return pick("cut2hchop", false, "heavycleave");
            if (isThrust)
                return pick("cut2hthrust", false, "spearlunge");
            if (isLeftCut)
            {
                // `cut2hleft` is already X-mirrored from `cut2hright` (so its extractor `strike_hand`
                // reads `left`); do not let `mStrikeHand` double-mirror it back onto the right side.
                if (lib.has("cut2hleft"))
                    return pick("cut2hleft", !wantRightHand, "heavycleave", false);
                return pick("cut2hright", true, "heavycleave");
            }
            return pick("cut2hright", false, "heavycleave");
        }
        if (isChop)
            return pick("cut1hchop", false, "swordcombo3");
        if (isThrust)
            return pick("cut1hthrust", false, "spearlunge");
        if (isLeftCut)
            return pick("cut1hleft", false, "swordcombo3");
        return pick("cut1hright", false, "swordcombo3");
    }

    void tuckRollLegsSample(MotionTrackSample& sample, float weight) noexcept
    {
        const float w = std::clamp(weight, 0.0f, 1.0f);
        const auto toward = [&](MotionBallJoint joint, JPH::Vec3Arg wanted) {
            MotionBallSample& ball = sample.mBalls[static_cast<std::size_t>(joint)];
            const JPH::Vec3 to = wanted.Normalized();
            ball.mDirection = (ball.mDirection * (1.0f - w) + to * w).NormalizedOr(to);
            ball.mTwist *= 1.0f - w;
        };
        toward(MotionBallJoint::LeftThigh, JPH::Vec3(-0.16f, 0.95f, 0.28f));
        toward(MotionBallJoint::RightThigh, JPH::Vec3(0.16f, 0.95f, 0.28f));
        toward(MotionBallJoint::Spine, JPH::Vec3(0.0f, 0.42f, 0.91f));
        for (const MotionHingeJoint knee : { MotionHingeJoint::LeftKnee, MotionHingeJoint::RightKnee })
        {
            float& bend = sample.mHinges[static_cast<std::size_t>(knee)];
            bend += (std::max(bend, 2.2f) - bend) * w;
            if (w > 0.5f) // the clip's knee pole belongs to the clip's thigh
                sample.mPoles[static_cast<std::size_t>(knee)].reset();
        }
    }

    void tuckRollArmedSample(MotionTrackSample& sample, bool tuckLeft, bool tuckRight,
        bool twoHanded, bool leftShield) noexcept
    {
        if (tuckRight)
        {
            const std::size_t ball = static_cast<std::size_t>(MotionBallJoint::RightUpperArm);
            const std::size_t hinge = static_cast<std::size_t>(MotionHingeJoint::RightElbow);
            if (twoHanded)
            {
                sample.mBalls[ball] = { JPH::Vec3(0.14f, 0.56f, -0.82f).Normalized(), -0.25f };
                sample.mHinges[hinge] = 1.65f;
                sample.mPoles[hinge] = JPH::Vec3(0.30f, -0.82f, -0.48f).Normalized();
            }
            else
            {
                sample.mBalls[ball] = { JPH::Vec3(0.32f, 0.46f, -0.83f).Normalized(), 0.15f };
                sample.mHinges[hinge] = 1.70f;
                sample.mPoles[hinge] = JPH::Vec3(0.15f, -0.86f, -0.48f).Normalized();
            }
            sample.mActiveContacts.erase(
                std::remove_if(sample.mActiveContacts.begin(), sample.mActiveContacts.end(),
                    [](const MotionActiveContact& c) { return c.mEffector == MotionEffector::RightHand; }),
                sample.mActiveContacts.end());
        }
        if (tuckLeft)
        {
            const std::size_t ball = static_cast<std::size_t>(MotionBallJoint::LeftUpperArm);
            const std::size_t hinge = static_cast<std::size_t>(MotionHingeJoint::LeftElbow);
            if (twoHanded)
            {
                sample.mBalls[ball] = { JPH::Vec3(-0.20f, 0.48f, -0.85f).Normalized(), 0.45f };
                sample.mHinges[hinge] = 1.58f;
                sample.mPoles[hinge] = JPH::Vec3(-0.55f, -0.80f, -0.24f).Normalized();
            }
            else if (leftShield)
            {
                sample.mBalls[ball] = { JPH::Vec3(-0.38f, 0.52f, -0.76f).Normalized(), -0.15f };
                sample.mHinges[hinge] = 1.95f;
                sample.mPoles[hinge] = JPH::Vec3(-0.10f, -0.84f, -0.53f).Normalized();
            }
            else
            {
                sample.mBalls[ball] = { JPH::Vec3(-0.32f, 0.46f, -0.83f).Normalized(), -0.15f };
                sample.mHinges[hinge] = 1.70f;
                sample.mPoles[hinge] = JPH::Vec3(-0.15f, -0.86f, -0.48f).Normalized();
            }
            sample.mActiveContacts.erase(
                std::remove_if(sample.mActiveContacts.begin(), sample.mActiveContacts.end(),
                    [](const MotionActiveContact& c) { return c.mEffector == MotionEffector::LeftHand; }),
                sample.mActiveContacts.end());
        }
    }

    StrikeTrackSelection selectRisingStrikeMotionTrack(
        const MotionTrackLibrary& lib, bool twoHanded, std::string_view lineName, bool wantRightHand) noexcept
    {
        StrikeTrackSelection out;
        // Descending cuts must keep the standard clip so a rising trunk never fights a falling blade.
        if (lineName == "chop" || lineName == "down-left" || lineName == "down-right")
            return out;
        const MotionTrack* track = lib.find(twoHanded ? "risecut2h" : "risecut1h");
        if (!track)
            track = lib.find(twoHanded ? "risecut1h" : "risecut2h");
        if (!track)
            return out;
        out.mTrack = track;
        const bool windsLeft = (lineName == "backhand" || lineName == "up-left" || lineName == "left");
        out.mMirrorX = windsLeft;
        if (track->mStrikeHand)
        {
            const bool clipRight = (*track->mStrikeHand == 1);
            if (clipRight != wantRightHand)
                out.mMirrorX = !out.mMirrorX;
        }
        return out;
    }

    MotionTrackSample MotionTrack::sample(float s) const
    {
        MotionTrackSample out;
        if (mRoot.empty())
            return out;
        s = std::clamp(std::isfinite(s) ? s : 0.0f, 0.0f, 1.0f);
        out.mS = s;

        std::size_t i0 = 0;
        std::size_t i1 = 0;
        float alpha = 0.0f;
        if (mRoot.size() >= 2)
        {
            i1 = mRoot.size() - 1;
            for (std::size_t i = 0; i + 1 < mRoot.size(); ++i)
            {
                if (s <= mRoot[i + 1].mS || i + 2 == mRoot.size())
                {
                    i0 = i;
                    i1 = i + 1;
                    const float span = std::max(1e-5f, mRoot[i1].mS - mRoot[i0].mS);
                    alpha = std::clamp((s - mRoot[i0].mS) / span, 0.0f, 1.0f);
                    break;
                }
            }
        }

        const MotionRootKey& a = mRoot[i0];
        const MotionRootKey& b = mRoot[i1];
        out.mTime = a.mTime + (b.mTime - a.mTime) * alpha;
        const float dtSeg = b.mTime - a.mTime;
        const float dsSeg = b.mS - a.mS;
        out.mPhaseRate = (dtSeg > 1e-4f && dsSeg > 1e-5f)
            ? std::clamp(dsSeg / dtSeg, 0.1f / std::max(0.1f, mDuration), 8.0f / std::max(0.1f, mDuration))
            : (1.0f / std::max(0.1f, mDuration));
        out.mProgressAt = (mProgressAt.size() == mRoot.size())
            ? (mProgressAt[i0] + (mProgressAt[i1] - mProgressAt[i0]) * alpha)
            : s;
        out.mPelvisZ = a.mPelvisZ + (b.mPelvisZ - a.mPelvisZ) * alpha;
        out.mTravel = JPH::Vec3(a.mTravelX + (b.mTravelX - a.mTravelX) * alpha,
            a.mTravelY + (b.mTravelY - a.mTravelY) * alpha, 0.0f);
        JPH::Quat qb = b.mOrientation;
        if (a.mOrientation.Dot(qb) < 0.0f)
            qb = -qb;
        out.mRootOrientation = a.mOrientation.SLERP(qb, alpha).Normalized();

        for (std::size_t j = 0; j < sMotionBallJointCount; ++j)
        {
            if (mBalls[j].size() == mRoot.size())
            {
                const MotionBallSample& ba = mBalls[j][i0];
                const MotionBallSample& bb = mBalls[j][i1];
                const JPH::Vec3 dir = (ba.mDirection * (1.0f - alpha) + bb.mDirection * alpha)
                                          .NormalizedOr(ba.mDirection);
                out.mBalls[j] = { dir, ba.mTwist + (bb.mTwist - ba.mTwist) * alpha };
            }
        }
        for (std::size_t j = 0; j < sMotionHingeJointCount; ++j)
        {
            if (mHinges[j].size() == mRoot.size())
                out.mHinges[j] = mHinges[j][i0] + (mHinges[j][i1] - mHinges[j][i0]) * alpha;
            if (mPoles[j].size() == mRoot.size())
                out.mPoles[j]
                    = (mPoles[j][i0] * (1.0f - alpha) + mPoles[j][i1] * alpha).NormalizedOr(mPoles[j][i0]);
        }
        if (mMasks.size() == mRoot.size())
        {
            for (std::size_t c = 0; c < sMotionLimbChannelCount; ++c)
                out.mMasks[c] = mMasks[i0][c] + (mMasks[i1][c] - mMasks[i0][c]) * alpha;
        }

        for (const auto& win : mContacts)
        {
            if (win.mEndS <= win.mStartS)
                continue;
            const float margin = std::min(0.04f, 0.20f * (win.mEndS - win.mStartS));
            if (s < win.mStartS - margin || s > win.mEndS + margin)
                continue;
            float w = 1.0f;
            if (margin > 1e-4f)
            {
                if (s < win.mStartS + margin)
                    w = std::min(w, smooth01((s - (win.mStartS - margin)) / (2.0f * margin)));
                if (s > win.mEndS - margin)
                    w = std::min(w, smooth01(((win.mEndS + margin) - s) / (2.0f * margin)));
            }
            if (w > 1e-3f)
            {
                const float prog = std::clamp((s - win.mStartS) / (win.mEndS - win.mStartS), 0.0f, 1.0f);
                out.mActiveContacts.push_back({ win.mEffector, w, prog, win.mPelvisOffset });
            }
        }
        return out;
    }

    std::optional<MotionTrackLibrary> MotionTrackLibrary::load(const std::filesystem::path& path)
    {
        std::ifstream file(path);
        if (!file.is_open())
            return std::nullopt;
        std::ostringstream buffer;
        buffer << file.rdbuf();
        return parse(buffer.str());
    }

    std::optional<MotionTrackLibrary> MotionTrackLibrary::parse(const std::string& text)
    {
        MotionTrackLibrary lib;
        std::istringstream in(text);
        std::string raw;
        std::optional<MotionTrack> current;
        auto flush = [&]() {
            if (current && current->valid())
                lib.insertOrReplace(std::move(*current));
            current.reset();
        };

        while (std::getline(in, raw))
        {
            const std::string line = trim(raw);
            if (line.empty())
                continue;
            if (line.front() == '[' && line.back() == ']')
            {
                flush();
                std::istringstream hdr(line.substr(1, line.size() - 2));
                std::string kind, name;
                hdr >> kind >> name;
                if (kind == "track" && !name.empty())
                {
                    current.emplace();
                    current->mName = name;
                }
                continue;
            }
            std::istringstream ls(line);
            std::string key;
            ls >> key;
            if (key == "source_leg")
            {
                float leg = 0.0f;
                if (ls >> leg && std::isfinite(leg) && leg > 0.1f)
                    lib.mSourceLegLength = leg;
                continue;
            }
            if (!current)
                continue;
            if (key == "heading")
            {
                std::string tok;
                if (ls >> tok)
                    if (const auto h = parseHeadingRef(tok))
                        current->mHeading = *h;
            }
            else if (key == "duration")
            {
                float v = 0.0f;
                if (ls >> v && std::isfinite(v) && v > 0.0f)
                    current->mDuration = v;
            }
            else if (key == "progress")
            {
                std::string tok;
                if (ls >> tok)
                    if (const auto sig = parseProgressSignal(tok))
                        current->mProgress = *sig;
            }
            else if (key == "lead_cap")
            {
                float v = 0.0f;
                if (ls >> v && std::isfinite(v) && v >= 0.0f)
                    current->mLeadCap = v;
            }
            else if (key == "stall_timeout")
            {
                float v = 0.0f;
                if (ls >> v && std::isfinite(v) && v > 0.0f)
                    current->mStallTimeout = v;
            }
            else if (key == "abort_result")
            {
                std::string tok;
                if (ls >> tok)
                    if (const auto r = parseAbortResult(tok))
                        current->mAbortResult = *r;
            }
            else if (key == "root")
            {
                MotionRootKey rk;
                float qx = 0.0f, qy = 0.0f, qz = 0.0f, qw = 1.0f;
                if (ls >> rk.mS >> rk.mTime >> rk.mPelvisZ >> rk.mTravelX >> rk.mTravelY >> qx >> qy >> qz >> qw)
                {
                    rk.mOrientation = JPH::Quat(qx, qy, qz, qw).Normalized();
                    current->mRoot.push_back(rk);
                }
            }
            else if (key == "progress_at")
            {
                float v = 0.0f;
                if (ls >> v && std::isfinite(v))
                {
                    const float clamped = std::clamp(v, 0.0f, 1.0f);
                    const float mono = current->mProgressAt.empty()
                        ? clamped
                        : std::max(current->mProgressAt.back(), clamped);
                    current->mProgressAt.push_back(mono);
                }
            }
            else if (key == "ball")
            {
                std::string jointName;
                float dx = 0.0f, dy = 0.0f, dz = 1.0f, twist = 0.0f;
                if (ls >> jointName >> dx >> dy >> dz >> twist)
                    if (const auto j = parseBallJoint(jointName))
                        current->mBalls[static_cast<std::size_t>(*j)].push_back(
                            { JPH::Vec3(dx, dy, dz).NormalizedOr(JPH::Vec3::sAxisZ()), twist });
            }
            else if (key == "hinge")
            {
                std::string jointName;
                float angle = 0.0f;
                if (ls >> jointName >> angle)
                    if (const auto j = parseHingeJoint(jointName))
                        current->mHinges[static_cast<std::size_t>(*j)].push_back(angle);
            }
            else if (key == "pole")
            {
                std::string jointName;
                float px = 0.0f, py = 1.0f, pz = 0.0f;
                if (ls >> jointName >> px >> py >> pz)
                    if (const auto j = parseHingeJoint(jointName))
                        current->mPoles[static_cast<std::size_t>(*j)].push_back(
                            JPH::Vec3(px, py, pz).NormalizedOr(JPH::Vec3::sAxisY()));
            }
            else if (key == "mask")
            {
                std::array<float, sMotionLimbChannelCount> m{ 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
                if (ls >> m[0] >> m[1] >> m[2] >> m[3] >> m[4])
                {
                    for (float& v : m)
                        v = std::clamp(v, 0.0f, 1.0f);
                    current->mMasks.push_back(m);
                }
            }
            else if (key == "contact")
            {
                std::string effName;
                MotionContactWindow win;
                float rx = 0.0f, ry = 0.0f, rz = 0.0f;
                if (ls >> effName >> win.mStartS >> win.mEndS >> rx >> ry >> rz)
                    if (const auto eff = parseEffector(effName))
                    {
                        win.mEffector = *eff;
                        win.mPelvisOffset = JPH::Vec3(rx, ry, rz);
                        current->mContacts.push_back(win);
                    }
            }
            else if (key == "phase")
            {
                std::string marker;
                float val = 0.0f;
                if (ls >> marker >> val && std::isfinite(val))
                {
                    const float clamped = std::clamp(val, 0.0f, 1.0f);
                    if (marker == "wind_peak")
                        current->mWindPeakS = clamped;
                    else if (marker == "cut_end")
                        current->mCutEndS = clamped;
                }
            }
            else if (key == "strike_hand")
            {
                std::string side;
                if (ls >> side)
                {
                    if (side == "left")
                        current->mStrikeHand = 0;
                    else if (side == "right")
                        current->mStrikeHand = 1;
                }
            }
            else if (key == "expect")
            {
                MotionExpectCheck ex;
                float dx = 0.0f, dy = 0.0f, dz = 1.0f;
                if (ls >> ex.mS >> ex.mBone >> dx >> dy >> dz)
                {
                    ex.mDirection = JPH::Vec3(dx, dy, dz).NormalizedOr(JPH::Vec3::sAxisZ());
                    current->mExpects.push_back(std::move(ex));
                }
            }
        }
        flush();
        if (lib.mTracks.empty())
            return std::nullopt;
        return lib;
    }

    MotionTrackLibrary MotionTrackLibrary::builtInDefaults()
    {
        MotionTrackLibrary lib;
        lib.mSourceLegLength = 0.855f;
        // Fallback medians from tools/kimodo-gaits/out/round3rp/roll-profiles.txt (RP-v1.2),
        // with right-handed Z-up roll axes verified against RP-v1.2 clips (-X forward, +X backward).
        lib.insertOrReplace(makeBuiltInRollTrack("rollcombat", 1.50f, 97.0f, 354.0f, 295.0f,
            { 0.00f, 0.40f, 0.58f, 0.75f, 0.87f, 0.98f, 1.10f, 1.25f, 1.50f },
            { 1.04f, 0.88f, 0.78f, 0.71f, 0.46f, 0.23f, 0.11f, 0.15f, 0.31f },
            { 35.0f, 76.0f, 73.0f, 41.0f, 74.0f, 85.0f, 94.0f, 100.0f, 126.0f },
            { 0.00f, 0.26f, 0.69f, 1.34f, 1.79f, 2.14f, 2.42f, 2.59f, 2.88f },
            JPH::Vec3(-0.98f, 0.04f, -0.18f), false, false));

        lib.insertOrReplace(makeBuiltInRollTrack("rollrun", 1.63f, 164.0f, 339.0f, 322.0f,
            { 0.00f, 0.37f, 0.57f, 0.73f, 0.87f, 0.97f, 1.10f, 1.27f, 1.63f },
            { 1.01f, 0.87f, 0.94f, 0.96f, 0.64f, 0.36f, 0.13f, 0.15f, 0.36f },
            { 56.0f, 88.0f, 58.0f, 37.0f, 61.0f, 70.0f, 98.0f, 108.0f, 118.0f },
            { 0.00f, 1.47f, 2.34f, 3.19f, 3.90f, 4.38f, 4.71f, 5.04f, 5.40f },
            JPH::Vec3(-0.98f, 0.04f, -0.18f), false, false));

        lib.insertOrReplace(makeBuiltInRollTrack("rolldrop", 1.43f, 67.0f, 266.0f, 286.0f,
            { 0.00f, 0.28f, 0.43f, 0.58f, 0.70f, 0.83f, 1.02f, 1.20f, 1.43f },
            { 1.15f, 0.89f, 0.82f, 0.64f, 0.43f, 0.16f, 0.06f, 0.15f, 0.33f },
            { 40.0f, 92.0f, 88.0f, 65.0f, 67.0f, 84.0f, 94.0f, 124.0f, 123.0f },
            { 0.00f, 0.57f, 1.33f, 2.03f, 2.47f, 2.81f, 3.10f, 3.57f, 4.20f },
            JPH::Vec3(-1.00f, -0.01f, -0.02f), false, false));

        lib.insertOrReplace(makeBuiltInRollTrack("rollleft", 1.85f, 47.0f, 321.0f, 264.0f,
            { 0.00f, 0.45f, 0.58f, 0.73f, 0.87f, 1.02f, 1.22f, 1.50f, 1.85f },
            { 0.81f, 0.39f, 0.26f, 0.20f, 0.20f, 0.18f, 0.24f, 0.39f, 0.62f },
            { 91.0f, 105.0f, 93.0f, 91.0f, 98.0f, 106.0f, 96.0f, 108.0f, 115.0f },
            { 0.00f, 0.60f, 1.00f, 1.32f, 1.51f, 1.73f, 1.99f, 2.40f, 2.93f },
            JPH::Vec3(-0.01f, -0.98f, -0.21f), true, false));

        lib.insertOrReplace(makeBuiltInRollTrack("rollright", 1.90f, 66.0f, 342.0f, 295.0f,
            { 0.00f, 0.55f, 0.72f, 0.83f, 0.93f, 1.05f, 1.18f, 1.40f, 1.90f },
            { 0.98f, 0.57f, 0.42f, 0.19f, 0.11f, 0.14f, 0.19f, 0.33f, 0.57f },
            { 51.0f, 93.0f, 82.0f, 87.0f, 98.0f, 101.0f, 91.0f, 104.0f, 115.0f },
            { 0.00f, 0.50f, 0.96f, 1.32f, 1.51f, 1.68f, 1.93f, 2.34f, 2.93f },
            JPH::Vec3(-0.27f, 0.91f, 0.31f), true, false));

        lib.insertOrReplace(makeBuiltInRollTrack("rollback", 1.62f, 133.0f, 328.0f, 348.0f,
            { 0.00f, 0.22f, 0.37f, 0.53f, 0.75f, 0.97f, 1.17f, 1.43f, 1.62f },
            { 0.65f, 0.24f, 0.11f, 0.15f, 0.37f, 0.55f, 0.56f, 0.47f, 0.60f },
            { 106.0f, 128.0f, 115.0f, 94.0f, 55.0f, 59.0f, 101.0f, 145.0f, 110.0f },
            { 0.00f, 0.17f, 0.34f, 0.51f, 0.71f, 1.05f, 1.53f, 1.94f, 2.08f },
            JPH::Vec3(1.00f, 0.00f, 0.03f), false, true));

        lib.insertOrReplace(makeBuiltInGetUpTrack("getupfront", false));
        lib.insertOrReplace(makeBuiltInGetUpTrack("getupback", true));
        return lib;
    }

    bool MotionTrackLibrary::has(std::string_view name) const
    {
        return mTracks.find(name) != mTracks.end();
    }

    const MotionTrack* MotionTrackLibrary::find(std::string_view name) const
    {
        const auto it = mTracks.find(name);
        return it == mTracks.end() ? nullptr : &it->second;
    }

    void MotionTrackLibrary::insertOrReplace(MotionTrack track)
    {
        if (!track.valid())
            return;
        std::string key = track.mName;
        mTracks.insert_or_assign(std::move(key), std::move(track));
    }

    void MotionTrackPlayer::start(const MotionTrack* track) noexcept
    {
        mTrack = (track && track->valid()) ? track : nullptr;
        mS = 0.0f;
        mElapsed = 0.0f;
        mStallTime = 0.0f;
        mLastMeasuredS = 0.0f;
        mFinished = false;
        mStalled = false;
    }

    void MotionTrackPlayer::reset() noexcept
    {
        mTrack = nullptr;
        mS = 0.0f;
        mElapsed = 0.0f;
        mStallTime = 0.0f;
        mLastMeasuredS = 0.0f;
        mFinished = false;
        mStalled = false;
    }

    MotionTrackStep MotionTrackPlayer::step(const MotionTrackPlayerInput& input) noexcept
    {
        MotionTrackStep out;
        if (!mTrack || mFinished || mStalled || !(input.mDt > 0.0f))
        {
            out.mS = mS;
            out.mFinished = mFinished;
            out.mStalled = mStalled;
            if (mTrack)
                out.mAbortResult = mTrack->mAbortResult;
            return out;
        }
        mElapsed += input.mDt;
        const MotionTrackSample cur = mTrack->sample(mS);
        const float rateScale = std::clamp(std::isfinite(input.mRateScale) ? input.mRateScale : 1.0f, 0.25f, 3.0f);
        float nextS = mS + cur.mPhaseRate * rateScale * input.mDt;

        if (mTrack->mProgress != MotionProgressSignal::None && input.mHasMeasuredProgress
            && std::isfinite(input.mMeasuredProgress))
        {
            // Invert the track's own non-decreasing progress_at curve so measured
            // physical progress (angle/height/travel) is compared in phase space `s`.
            const float measuredS = mTrack->phaseForProgress(input.mMeasuredProgress);
            const float leadCap = std::max(0.05f, mTrack->mLeadCap);
            const float capped = std::clamp(nextS, measuredS, measuredS + leadCap);
            const float progressRateS = (measuredS - mLastMeasuredS) / input.mDt;
            const bool holdingAtCap = nextS > measuredS + leadCap - 1e-4f && measuredS < 0.90f && progressRateS < 0.08f;
            mStallTime = holdingAtCap ? (mStallTime + input.mDt) : 0.0f;
            mLastMeasuredS = measuredS;
            nextS = std::max(mS, capped);
        }
        else
            mStallTime = 0.0f;

        mS = std::clamp(nextS, 0.0f, 1.0f);
        if (mStallTime >= mTrack->mStallTimeout)
            mStalled = true;
        else if (mS >= 1.0f - 1e-4f)
            mFinished = true;

        out.mS = mS;
        out.mFinished = mFinished;
        out.mStalled = mStalled;
        out.mAbortResult = mTrack->mAbortResult;
        return out;
    }

    JPH::Quat buildAnatomicalFrame(JPH::Vec3Arg rightAxis, JPH::Vec3Arg upAxis) noexcept
    {
        const JPH::Vec3 z = upAxis.NormalizedOr(JPH::Vec3::sZero());
        const JPH::Vec3 x0 = rightAxis.NormalizedOr(JPH::Vec3::sZero());
        if (z.IsNearZero() || x0.IsNearZero())
            return JPH::Quat::sIdentity();
        const JPH::Vec3 y = z.Cross(x0).NormalizedOr(JPH::Vec3::sZero());
        if (y.IsNearZero())
            return JPH::Quat::sIdentity();
        const JPH::Vec3 x = y.Cross(z).Normalized();
        const JPH::Mat44 basis(JPH::Vec4(x, 0.0f), JPH::Vec4(y, 0.0f), JPH::Vec4(z, 0.0f), JPH::Vec4(0, 0, 0, 1));
        return basis.GetQuaternion().Normalized();
    }

    std::string_view fallenOrientationName(FallenOrientation orientation) noexcept
    {
        switch (orientation)
        {
            case FallenOrientation::Prone: return "prone";
            case FallenOrientation::Supine: return "supine";
            case FallenOrientation::LeftSide: return "left_side";
            case FallenOrientation::RightSide: return "right_side";
        }
        return "prone";
    }

    FallenOrientation classifyFallenOrientation(JPH::Vec3Arg chestForwardWorld, JPH::Vec3Arg chestRightWorld) noexcept
    {
        const JPH::Vec3 fwd = chestForwardWorld.NormalizedOr(JPH::Vec3::sAxisY());
        const JPH::Vec3 right = chestRightWorld.NormalizedOr(JPH::Vec3::sAxisX());
        if (fwd.GetZ() > 0.42f)
            return FallenOrientation::Supine;
        if (fwd.GetZ() < -0.42f)
            return FallenOrientation::Prone;
        return right.GetZ() < 0.0f ? FallenOrientation::RightSide : FallenOrientation::LeftSide;
    }

    void calibrateMotionTrackRig(MotionTrackRig& rig, const RagdollPose& standingPose) noexcept
    {
        const auto& tf = standingPose.mBodyTransforms;
        if (rig.mPelvis >= tf.size())
            return;
        const JPH::Vec3 pelPos = tf[rig.mPelvis].mTranslation;
        JPH::Vec3 pelRight = JPH::Vec3::sAxisX();
        if (rig.mLeftLeg && rig.mRightLeg && rig.mLeftLeg->mUpper < tf.size() && rig.mRightLeg->mUpper < tf.size())
            pelRight = tf[rig.mRightLeg->mUpper].mTranslation - tf[rig.mLeftLeg->mUpper].mTranslation;
        JPH::Vec3 pelUp = JPH::Vec3::sAxisZ();
        if (!rig.mSpine.empty() && rig.mSpine.back() < tf.size())
            pelUp = tf[rig.mSpine.back()].mTranslation - pelPos;
        rig.mBindPelvisFrame = buildAnatomicalFrame(pelRight, pelUp);

        JPH::Vec3 chestRight = pelRight;
        if (rig.mLeftArm && rig.mRightArm && rig.mLeftArm->mUpper < tf.size() && rig.mRightArm->mUpper < tf.size())
            chestRight = tf[rig.mRightArm->mUpper].mTranslation - tf[rig.mLeftArm->mUpper].mTranslation;
        JPH::Vec3 chestUp = pelUp;
        if (!rig.mSpine.empty() && rig.mSpine.back() < tf.size() && rig.mHead && *rig.mHead < tf.size())
            chestUp = tf[*rig.mHead].mTranslation - tf[rig.mSpine.back()].mTranslation;
        rig.mBindChestFrame = buildAnatomicalFrame(chestRight, chestUp);

        const JPH::Quat invPel = rig.mBindPelvisFrame.Conjugated();
        const JPH::Quat invChest = rig.mBindChestFrame.Conjugated();
        rig.mBindPelvisBodyInFrame = (invPel * tf[rig.mPelvis].mRotation).Normalized();
        if (!rig.mSpine.empty() && rig.mSpine.back() < tf.size())
            rig.mBindDirections[static_cast<std::size_t>(MotionBallJoint::Spine)]
                = (invPel * (tf[rig.mSpine.back()].mTranslation - pelPos)).NormalizedOr(JPH::Vec3::sAxisZ());
        if (!rig.mSpine.empty() && rig.mSpine.back() < tf.size() && rig.mHead && *rig.mHead < tf.size())
            rig.mBindDirections[static_cast<std::size_t>(MotionBallJoint::Head)]
                = (invChest * (tf[*rig.mHead].mTranslation - tf[rig.mSpine.back()].mTranslation))
                      .NormalizedOr(JPH::Vec3::sAxisZ());

        const auto calibrateLimb = [&](std::optional<MotionTrackRig::LimbChain>& limb, MotionBallJoint joint,
                                       const JPH::Quat& invParent) {
            if (!limb || std::max({ limb->mUpper, limb->mLower, limb->mEnd }) >= tf.size())
                return;
            const auto& u = tf[limb->mUpper];
            const auto& l = tf[limb->mLower];
            const auto& e = tf[limb->mEnd];
            rig.mBindDirections[static_cast<std::size_t>(joint)]
                = (invParent * (l.mTranslation - u.mTranslation)).NormalizedOr(-JPH::Vec3::sAxisZ());
            limb->mBindUpperLocal = u.mRotation.Conjugated() * (l.mTranslation - u.mTranslation);
            limb->mBindLowerLocal = l.mRotation.Conjugated() * (e.mTranslation - l.mTranslation);
            limb->mBindUpperRotInParent = (invParent * u.mRotation).Normalized();
            limb->mBindLowerRotInUpper = (u.mRotation.Conjugated() * l.mRotation).Normalized();
            limb->mBindEndRotInLower = (l.mRotation.Conjugated() * e.mRotation).Normalized();
            limb->mCalibrated = limb->mBindUpperLocal.LengthSq() > 1e-6f && limb->mBindLowerLocal.LengthSq() > 1e-6f;
        };
        calibrateLimb(rig.mLeftLeg, MotionBallJoint::LeftThigh, invPel);
        calibrateLimb(rig.mRightLeg, MotionBallJoint::RightThigh, invPel);
        calibrateLimb(rig.mLeftArm, MotionBallJoint::LeftUpperArm, invChest);
        calibrateLimb(rig.mRightArm, MotionBallJoint::RightUpperArm, invChest);
    }

    namespace
    {
        // Builds an orthonormal basis whose +X is primaryDir, +Y is pole orthogonalized
        // against primaryDir, and +Z is primaryDir x pole (the hinge axis).
        JPH::Quat buildLimbBasis(JPH::Vec3Arg primaryDir, JPH::Vec3Arg poleHint) noexcept
        {
            const JPH::Vec3 u = primaryDir.NormalizedOr(-JPH::Vec3::sAxisZ());
            JPH::Vec3 p = poleHint - u * poleHint.Dot(u);
            if (p.LengthSq() < 1e-5f)
            {
                const JPH::Vec3 fallback = std::abs(u.GetY()) < 0.9f ? JPH::Vec3::sAxisY() : JPH::Vec3::sAxisX();
                p = fallback - u * fallback.Dot(u);
            }
            p = p.NormalizedOr(JPH::Vec3::sAxisY());
            const JPH::Vec3 h = u.Cross(p).Normalized();
            const JPH::Mat44 m(JPH::Vec4(u, 0.0f), JPH::Vec4(p, 0.0f), JPH::Vec4(h, 0.0f), JPH::Vec4(0, 0, 0, 1));
            return m.GetQuaternion().Normalized();
        }
    }

    bool applyMotionTrackToPose(RagdollPose& drive, const MotionTrackRig& rig, const MotionTrackSample& sample,
        const std::array<float, sMotionLimbChannelCount>& channelMask, float blendWeight,
        bool preserveHeadGaze) noexcept
    {
        auto& tf = drive.mBodyTransforms;
        const float wGlobal = std::clamp(blendWeight, 0.0f, 1.0f);
        if (wGlobal <= 1e-4f || rig.mPelvis >= tf.size())
            return false;
        bool updated = false;

        const auto effWeight = [&](MotionLimbChannel ch) {
            const std::size_t idx = static_cast<std::size_t>(ch);
            return std::clamp(wGlobal * channelMask[idx] * sample.mMasks[idx], 0.0f, 1.0f);
        };

        // Follow the drive pose's actual pelvis orientation so the track works whether
        // the pelvis is upright or tilted.
        const JPH::Quat pelFrame = (tf[rig.mPelvis].mRotation * rig.mBindPelvisBodyInFrame.Conjugated()).Normalized();
        const JPH::Quat chestInPelvisBind = (rig.mBindPelvisFrame.Conjugated() * rig.mBindChestFrame).Normalized();
        JPH::Quat chestFrame = (pelFrame * chestInPelvisBind).Normalized();

        // Collect upper-body descendants above the top of the spine so rotating
        // each spine segment carries neck, head, clavicles, and arms cleanly.
        std::vector<std::size_t> upperCarried;
        auto pushBody = [&](std::optional<std::size_t> idx) {
            if (idx && *idx < tf.size())
                upperCarried.push_back(*idx);
        };
        auto pushLimb = [&](const std::optional<MotionTrackRig::LimbChain>& limb) {
            if (!limb)
                return;
            for (std::size_t idx : { limb->mUpper, limb->mLower, limb->mEnd })
                if (idx < tf.size())
                    upperCarried.push_back(idx);
        };
        pushBody(rig.mNeck);
        pushBody(rig.mHead);
        pushBody(rig.mLeftClavicle);
        pushBody(rig.mRightClavicle);
        pushLimb(rig.mLeftArm);
        pushLimb(rig.mRightArm);

        auto rotateAround = [&](JPH::Vec3Arg pivot, JPH::QuatArg q, std::size_t body) {
            tf[body].mTranslation = pivot + q * (tf[body].mTranslation - pivot);
            tf[body].mRotation = (q * tf[body].mRotation).Normalized();
        };

        // 1. Spine: accumulate incremental segment rotations 1/N .. N/N from pelvis to chest
        //    so the chest reaches the full requested bend/twist and carries the upper body.
        const float wTrunk = effWeight(MotionLimbChannel::TrunkHead);
        if (wTrunk > 1e-3f && !rig.mSpine.empty())
        {
            const std::optional<JPH::Quat> origNeckRot
                = (preserveHeadGaze && rig.mNeck && *rig.mNeck < tf.size())
                ? std::optional<JPH::Quat>(tf[*rig.mNeck].mRotation)
                : std::nullopt;
            const std::optional<JPH::Quat> origHeadRot
                = (preserveHeadGaze && rig.mHead && *rig.mHead < tf.size())
                ? std::optional<JPH::Quat>(tf[*rig.mHead].mRotation)
                : std::nullopt;
            const auto& spSample = sample.mBalls[static_cast<std::size_t>(MotionBallJoint::Spine)];
            const JPH::Vec3 bindDir = rig.mBindDirections[static_cast<std::size_t>(MotionBallJoint::Spine)];
            const JPH::Quat deltaLocal = ballSwingTwist(bindDir, spSample.mDirection, spSample.mTwist);
            // Bring chestFrame from its bind alignment to pelFrame * deltaLocal.
            const JPH::Quat targetChestFrame = (pelFrame * deltaLocal).Normalized();
            const JPH::Quat fullDelta
                = JPH::Quat::sIdentity().SLERP((targetChestFrame * chestFrame.Conjugated()).Normalized(), wTrunk).Normalized();
            const std::size_t nSpine = rig.mSpine.size();
            const JPH::Quat stepRot
                = JPH::Quat::sIdentity().SLERP(fullDelta, 1.0f / static_cast<float>(nSpine)).Normalized();
            for (std::size_t k = 0; k < nSpine; ++k)
            {
                const std::size_t seg = rig.mSpine[k];
                if (seg >= tf.size())
                    continue;
                const JPH::Vec3 pivot = tf[seg].mTranslation;
                tf[seg].mRotation = (stepRot * tf[seg].mRotation).Normalized();
                for (std::size_t d = k + 1; d < nSpine; ++d)
                    if (rig.mSpine[d] < tf.size())
                        rotateAround(pivot, stepRot, rig.mSpine[d]);
                for (std::size_t child : upperCarried)
                    rotateAround(pivot, stepRot, child);
                updated = true;
            }
            // Rotate the chest anatomical frame by the full accumulated spine rotation
            // so head and arm targets are solved in the bent chest's actual frame.
            chestFrame = (fullDelta * chestFrame).Normalized();

            if (preserveHeadGaze)
            {
                // Keep standing combat fighters looking naturally at their target
                // (their incoming animation + head-tracking gaze) instead of stacking
                // Kimodo's backward-compensating head pitch/twist on top of an upright torso.
                if (origNeckRot)
                    tf[*rig.mNeck].mRotation = origNeckRot->SLERP(tf[*rig.mNeck].mRotation, 0.45f).Normalized();
                if (origHeadRot)
                    tf[*rig.mHead].mRotation = origHeadRot->SLERP(tf[*rig.mHead].mRotation, 0.15f).Normalized();
            }
            else if (rig.mHead && *rig.mHead < tf.size())
            {
                const auto& hdSample = sample.mBalls[static_cast<std::size_t>(MotionBallJoint::Head)];
                const JPH::Vec3 hdBind = rig.mBindDirections[static_cast<std::size_t>(MotionBallJoint::Head)];
                const JPH::Quat hdLocal = ballSwingTwist(hdBind, hdSample.mDirection, hdSample.mTwist);
                const JPH::Quat hdModel = (chestFrame * hdLocal * chestFrame.Conjugated()).Normalized();
                const JPH::Quat hdFull = JPH::Quat::sIdentity().SLERP(hdModel, wTrunk).Normalized();
                if (rig.mNeck && *rig.mNeck < tf.size())
                {
                    const JPH::Quat nkRot = JPH::Quat::sIdentity().SLERP(hdFull, 0.4f).Normalized();
                    const JPH::Vec3 nkPivot = tf[*rig.mNeck].mTranslation;
                    tf[*rig.mNeck].mRotation = (nkRot * tf[*rig.mNeck].mRotation).Normalized();
                    rotateAround(nkPivot, nkRot, *rig.mHead);
                    const JPH::Quat remRot = (hdFull * nkRot.Conjugated()).Normalized();
                    tf[*rig.mHead].mRotation = (remRot * tf[*rig.mHead].mRotation).Normalized();
                }
                else
                    tf[*rig.mHead].mRotation = (hdFull * tf[*rig.mHead].mRotation).Normalized();
                updated = true;
            }
        }

        // 2. Two-bone limb retargeting via singularity-free forward kinematics from
        //    upper-limb direction + pole (or twist-carried bind pole) + hinge flexion.
        //    Handles 0..170 deg deep knee/elbow flexion cleanly even when shin > thigh.
        const auto applyLimb = [&](const std::optional<MotionTrackRig::LimbChain>& limb, MotionBallJoint ball,
                                   MotionHingeJoint hinge, MotionLimbChannel ch, const JPH::Quat& parentFrame,
                                   bool isLeg) {
            const float w = effWeight(ch);
            if (!limb || w <= 1e-3f || std::max({ limb->mUpper, limb->mLower, limb->mEnd }) >= tf.size())
                return;
            const auto& bs = sample.mBalls[static_cast<std::size_t>(ball)];
            const float flex = std::clamp(sample.mHinges[static_cast<std::size_t>(hinge)], 0.0f, 2.95f);
            const JPH::Vec3 bindDir = rig.mBindDirections[static_cast<std::size_t>(ball)];
            const JPH::Vec3 bindPole = isLeg ? JPH::Vec3::sAxisY() : -JPH::Vec3::sAxisY();

            // Prefer explicit pole direction exported from the clip; otherwise rotate the
            // anatomical bind pole (+Y forward for knees, -Y back for elbows) with the upper
            // bone's full swing-twist rotation so it never flips past 90 deg flexion.
            JPH::Vec3 poleLocal;
            if (const auto& explicitPole = sample.mPoles[static_cast<std::size_t>(hinge)])
                poleLocal = *explicitPole;
            else
                poleLocal = ballSwingTwist(bindDir, bs.mDirection, bs.mTwist) * bindPole;

            const JPH::Vec3 dirModel = (parentFrame * bs.mDirection).NormalizedOr(-JPH::Vec3::sAxisZ());
            const JPH::Vec3 poleModel = (parentFrame * poleLocal).NormalizedOr(JPH::Vec3::sAxisY());
            JPH::Vec3 inPlane = poleModel - dirModel * poleModel.Dot(dirModel);
            if (inPlane.LengthSq() < 1e-5f)
            {
                const JPH::Vec3 fallback = parentFrame * JPH::Vec3::sAxisZ();
                inPlane = fallback - dirModel * fallback.Dot(dirModel);
            }
            inPlane = inPlane.NormalizedOr(JPH::Vec3::sAxisY());
            const JPH::Vec3 hingeAxis = dirModel.Cross(inPlane).Normalized();

            if (limb->mCalibrated)
            {
                const JPH::Quat bindBasis = buildLimbBasis(bindDir, bindPole);
                const JPH::Quat targetBasis = buildLimbBasis(bs.mDirection, poleLocal);
                const JPH::Quat deltaLocal = (targetBasis * bindBasis.Conjugated()).Normalized();
                const JPH::Quat targetUpperRot
                    = (parentFrame * deltaLocal * limb->mBindUpperRotInParent).Normalized();

                // Carry lower bone with upper, straighten any slight bind-pose bend, then
                // apply the exact target hinge flexion around hingeAxis:
                // sRotation(dir x pole, -flex) * dir = dir * cos(flex) - pole * sin(flex).
                const JPH::Quat carriedLowerRot = (targetUpperRot * limb->mBindLowerRotInUpper).Normalized();
                const JPH::Vec3 carriedLowerDir = (carriedLowerRot * limb->mBindLowerLocal).NormalizedOr(dirModel);
                const JPH::Quat straightAlign = shortestArc(carriedLowerDir, dirModel);
                const JPH::Quat hingeRot = JPH::Quat::sRotation(hingeAxis, -flex);
                const JPH::Quat targetLowerRot = (hingeRot * straightAlign * carriedLowerRot).Normalized();
                const JPH::Quat targetEndRot = (targetLowerRot * limb->mBindEndRotInLower).Normalized();

                const auto slerpShort = [](JPH::QuatArg a, JPH::QuatArg b, float t) {
                    JPH::Quat bb = b;
                    if (a.Dot(bb) < 0.0f)
                        bb = -bb;
                    return a.SLERP(bb, t).Normalized();
                };
                tf[limb->mUpper].mRotation = slerpShort(tf[limb->mUpper].mRotation, targetUpperRot, w);
                tf[limb->mLower].mTranslation
                    = tf[limb->mUpper].mTranslation + tf[limb->mUpper].mRotation * limb->mBindUpperLocal;
                tf[limb->mLower].mRotation = slerpShort(tf[limb->mLower].mRotation, targetLowerRot, w);
                tf[limb->mEnd].mTranslation
                    = tf[limb->mLower].mTranslation + tf[limb->mLower].mRotation * limb->mBindLowerLocal;
                tf[limb->mEnd].mRotation = slerpShort(tf[limb->mEnd].mRotation, targetEndRot, w);
                updated = true;
                return;
            }

            // Fallback when caller did not call calibrateMotionTrackRig: 2-bone IK.
            const JPH::Vec3 upperPos = tf[limb->mUpper].mTranslation;
            const float L1 = limb->mHinge
                ? limb->mHinge->mUpperOffset.Length()
                : (tf[limb->mLower].mTranslation - upperPos).Length();
            const float L2 = limb->mHinge
                ? limb->mHinge->mLowerOffset.Length()
                : (tf[limb->mEnd].mTranslation - tf[limb->mLower].mTranslation).Length();
            if (!(L1 > 1e-3f) || !(L2 > 1e-3f))
                return;
            const JPH::Vec3 lowerDir = (dirModel * std::cos(flex) - inPlane * std::sin(flex)).Normalized();
            const JPH::Vec3 goalEnd = upperPos + dirModel * L1 + lowerDir * L2;
            const JPH::Vec3 blendedEnd = tf[limb->mEnd].mTranslation + (goalEnd - tf[limb->mEnd].mTranslation) * w;

            TwoBoneLegTargetInput ik;
            ik.mHipBodyIndex = limb->mUpper;
            ik.mKneeBodyIndex = limb->mLower;
            ik.mFootBodyIndex = limb->mEnd;
            ik.mTargetFootPosition = blendedEnd;
            ik.mPreferredBendDirection = inPlane;
            ik.mHingeGeometry = limb->mHinge;
            if (applyTwoBoneLegTarget(std::span<Transform>(tf), ik))
                updated = true;
        };

        applyLimb(rig.mLeftLeg, MotionBallJoint::LeftThigh, MotionHingeJoint::LeftKnee, MotionLimbChannel::LeftLeg,
            pelFrame, true);
        applyLimb(rig.mRightLeg, MotionBallJoint::RightThigh, MotionHingeJoint::RightKnee, MotionLimbChannel::RightLeg,
            pelFrame, true);
        applyLimb(rig.mLeftArm, MotionBallJoint::LeftUpperArm, MotionHingeJoint::LeftElbow, MotionLimbChannel::LeftArm,
            chestFrame, false);
        applyLimb(rig.mRightArm, MotionBallJoint::RightUpperArm, MotionHingeJoint::RightElbow, MotionLimbChannel::RightArm,
            chestFrame, false);

        return updated;
    }
}
