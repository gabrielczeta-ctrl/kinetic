// PassiveRagdollEntry: motionrecord implementation.
#include "../ragdollentryincludes.hpp"

namespace MWPhysics
{
// PassiveRagdollEntry, part 11c of 12: the motion recorder (log-only).
    // OPENMW_RAGDOLL_MOTION_RECORD (27 Nov, docs\ragdoll\MOVEMENT-TARGET.html): every
    // physics step, one CSV row per body (name and reference number) - pelvis, head, centre of mass, both feet with
    // their contact, both shins, the capsule, the speed asked and the reaction state -
    // so the movement scorecard can be measured at frame resolution and set beside the
    // motion-capture references (tools\body\analysis\motion_metrics.py). The value is a
    // .csv path, or a folder (1 = the working folder) that gets motion_YYYYMMDD_HHMMSS.csv.
    // It never changes behaviour.
    struct MotionRecordFile
    {
        std::ofstream mOut;
        double mLocalOffset = 0.0; // local time minus UTC, s
        bool mTried = false;
    };


        MotionRecordFile& motionRecordFile()
    {
        static MotionRecordFile file;
        if (file.mTried)
            return file;
        file.mTried = true;
        const char* value = RagdollCore::tuningText("OPENMW_RAGDOLL_MOTION_RECORD");
        if (value == nullptr || *value == '\0' || std::string_view(value) == "0")
            return file;
        const std::time_t now = std::time(nullptr);
        std::tm local{};
        std::tm utc{};
#ifdef _WIN32
        localtime_s(&local, &now);
        gmtime_s(&utc, &now);
#else
        localtime_r(&now, &local);
        gmtime_r(&now, &utc);
#endif
        utc.tm_isdst = local.tm_isdst;
        file.mLocalOffset = std::difftime(std::mktime(&local), std::mktime(&utc));
        std::filesystem::path path(value);
        if (path.extension() != ".csv")
        {
            if (std::string_view(value) == "1")
                path = ".";
            char name[64];
            std::strftime(name, sizeof(name), "motion_%Y%m%d_%H%M%S.csv", &local);
            path /= name;
        }
        file.mOut.open(path);
        if (!file.mOut)
        {
            Log(Debug::Warning) << "RAGDOLL_MOTION_RECORD could not open " << path.string();
            return file;
        }
        file.mOut << std::fixed;
        file.mOut << "sod,actor,id,dt,pelvis_x,pelvis_y,pelvis_z,head_x,head_y,head_z,com_x,com_y,com_z,"
                     "l_x,l_y,l_z,l_contact,l_pinned,l_swing,r_x,r_y,r_z,r_contact,r_pinned,r_swing,"
                     "lshin_z,rshin_z,capsule_x,capsule_y,capsule_z,yaw,asked_x,asked_y,root,powered,toppled,"
                     "plan,reaction,stumble,l_clipv,r_clipv,l_held,r_held,stride,draw,"
                     "speed,stance,turn,chest_yaw,hand_x,hand_y,hand_z,tip_x,tip_y,tip_z,"
                     "l_want_x,l_want_y,l_want_z,r_want_x,r_want_y,r_want_z\n";
        Log(Debug::Info) << "RAGDOLL_MOTION_RECORD file=" << path.string();
        return file;
    }


        void PassiveRagdollEntry::recordMotion(float dt)
    {
        static const auto on_tuned = RagdollCore::tuned<bool>([] {
            const char* value = RagdollCore::tuningText("OPENMW_RAGDOLL_MOTION_RECORD");
            return value != nullptr && *value != '\0' && std::string_view(value) != "0";
        });
        if (!on_tuned.get() || !mRagdoll || !mCurrentPhysicsPoseCaptured || !mLeftLeg || !mRightLeg)
            return;
        MotionRecordFile& file = motionRecordFile();
        if (!file.mOut)
            return;
        const auto at = [&](std::optional<std::size_t> body) {
            return body ? mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, *body) : std::nullopt;
        };
        const auto pelvis = at(mPelvisBodyIndex);
        const auto head = at(mHeadBodyIndex);
        const auto left = at(mLeftLeg->mFoot);
        const auto right = at(mRightLeg->mFoot);
        const auto leftShin = at(mLeftLeg->mKnee);
        const auto rightShin = at(mRightLeg->mKnee);
        if (!pelvis || !left || !right)
            return;
        const double epoch
            = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
        const double sod = std::fmod(epoch + file.mLocalOffset, 86400.0);
        auto& out = file.mOut;
        const auto xyz = [&](const std::optional<JPH::RVec3>& p) {
            if (p)
                out << ',' << std::setprecision(1) << p->GetX() << ',' << p->GetY() << ',' << p->GetZ();
            else
                out << ",,,";
        };
        const auto foot = [&](std::size_t side, const std::optional<JPH::RVec3>& p) {
            xyz(p);
            const bool contact = mSupportEstimate
                && (side == 0 ? mSupportEstimate->mLeftFootSupported : mSupportEstimate->mRightFootSupported);
            const bool swing = mFootfallLibrary && mFootfallLibrary->feet()[side].mSwinging;
            out << ',' << (contact ? 1 : 0) << ',' << (footfallPinnedAt(side) ? 1 : 0) << ',' << (swing ? 1 : 0);
        };
        const auto& refPos = getPtr().getRefData().getPosition();
        const osg::Vec3f capsule = refPos.asVec3();
        // id: the reference's own number (content file : index), unique where names repeat
        // (Seyda Neen has five "Imperial Guard"s).
        const auto refNum = getPtr().getCellRef().getRefNum();
        out << std::setprecision(3) << sod << ',' << getPtr().getCellRef().getRefId() << ','
            << refNum.mContentFile << ':' << refNum.mIndex << ',' << std::setprecision(4) << dt;
        xyz(pelvis);
        xyz(head);
        xyz(std::optional<JPH::RVec3>(mSituationCom));
        foot(0, left);
        foot(1, right);
        out << ',' << std::setprecision(1) << (leftShin ? leftShin->GetZ() : 0.0) << ','
            << (rightShin ? rightShin->GetZ() : 0.0) << ',' << capsule.x() << ',' << capsule.y() << ','
            << capsule.z() << ',' << std::setprecision(4) << refPos.rot[2] << ',' << std::setprecision(1)
            << mRawTargetHorizontalVelocity.GetX() << ',' << mRawTargetHorizontalVelocity.GetY() << ','
            << std::setprecision(3) << mSoftRootStrength << ',' << (mPowered ? 1 : 0) << ','
            << (mSoftRootToppled ? 1 : 0) << ',' << (mStaggerPosture.active() ? 1 : 0) << ','
            << (mBal3Reaction.running() ? 1 : 0) << ',' << (mStumbleCatch.active() ? 1 : 0) << ','
            // the walk clip's feet over the ground (u/s; -1 unsampled) and the feet hold's plants
            << std::setprecision(1)
            << (mKinematicTargetLeftSample.mSeeded ? mKinematicTargetLeftSample.mGroundSpeed : -1.0f) << ','
            << (mKinematicTargetRightSample.mSeeded ? mKinematicTargetRightSample.mGroundSpeed : -1.0f) << ','
            << (mStepHoldPlant[0] ? 1 : 0) << ',' << (mStepHoldPlant[1] ? 1 : 0) << ','
            << std::setprecision(3) << mKinematicRootStrideApplied << ',' // the walk clip's playback factor
            // K2_CALM: the share of the drawn pose that is the game's animation (1 = a calm NPC
            // drawn as the animation itself: its physical feet are not what is seen)
            << (mPowered ? mCalm.mDraw : 0.0f);
        const float horizSpeed = std::hypot(mSituationVelocity.GetX(), mSituationVelocity.GetY());
        std::optional<float> chestYawDeg;
        if (mTorsoBodyIndex && mControllerObservationInitialized)
        {
            if (const auto chestRot = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, *mTorsoBodyIndex))
            {
                JPH::Vec3 chestFwd = *chestRot * mTorsoLocalForward;
                chestFwd.SetZ(0.0f);
                if (chestFwd.LengthSq() > 1e-6f)
                {
                    const float yaw = refPos.rot[2];
                    const JPH::Vec3 actorFwd(std::sin(yaw), std::cos(yaw), 0.0f);
                    const JPH::Vec3 actorRight(std::cos(yaw), -std::sin(yaw), 0.0f);
                    const float rad = std::atan2(chestFwd.Dot(actorRight), chestFwd.Dot(actorFwd));
                    if (std::isfinite(rad))
                        chestYawDeg = osg::RadiansToDegrees(rad);
                }
            }
        }
        std::optional<JPH::RVec3> weaponHand;
        std::optional<JPH::RVec3> weaponTip;
        if (mWeapon && mWeapon->mAttached && !mContactWeaponSheathed.load(std::memory_order_relaxed))
        {
            weaponHand = mRagdoll->getWorldBodyPosition(mCurrentPhysicsPose, mWeapon->mHandBody);
            const auto handRot = mRagdoll->getWorldBodyRotation(mCurrentPhysicsPose, mWeapon->mHandBody);
            if (weaponHand && handRot)
            {
                const JPH::Vec3 blade = (*handRot * mWeapon->mBladeAxis).NormalizedOr(JPH::Vec3::sAxisY());
                weaponTip = *weaponHand
                    + JPH::RVec3(blade * std::max(mWeapon->tipDistanceFromHand(), 0.0f));
            }
        }
        out << ',' << std::setprecision(1) << horizSpeed << ',' << std::setprecision(3) << mRecordedStanceWeight
            << ',' << std::setprecision(2) << mRecordedStanceTurnDeg << ',';
        if (chestYawDeg)
            out << std::setprecision(2) << *chestYawDeg;
        xyz(weaponHand);
        xyz(weaponTip);
        // Where the walk wants each foot: a planted foot's spot, a swinging foot's landing
        // (film of 20 Dec 14:06: a foot held as planted hung 18-40 u off the ground behind a
        // body that had run ahead of it; the trace had only where the foot was).
        for (std::size_t side = 0; side < 2; ++side)
        {
            std::optional<JPH::RVec3> want;
            if (mFootfallLibrary)
            {
                const auto& foot = mFootfallLibrary->feet()[side];
                want = foot.mSwinging ? foot.mTarget : foot.mPin;
            }
            xyz(want);
        }
        out << '\n';
    }

}
