#include "camera.hpp"
#include <ragdollcore/tuning.hpp>

#include <osg/Camera>

#include <components/misc/mathutil.hpp>
#include <components/sceneutil/nodecallback.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/windowmanager.hpp"
#include "../mwbase/world.hpp"

#include "../mwworld/cellstore.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/ptr.hpp"
#include "../mwworld/refdata.hpp"

#include <components/esm3/loadcell.hpp>

#include "../mwmechanics/creaturestats.hpp"
#include "../mwmechanics/movement.hpp"

#include "../mwphysics/raycasting.hpp"

#include "npcanimation.hpp"

#include <cstdlib>

namespace
{

    class UpdateRenderCameraCallback : public SceneUtil::NodeCallback<UpdateRenderCameraCallback, osg::Camera*>
    {
    public:
        UpdateRenderCameraCallback(MWRender::Camera* cam)
            : mCamera(cam)
        {
        }

        void operator()(osg::Camera* cam, osg::NodeVisitor* nv)
        {
            // traverse first to update animations, in case the camera is attached to an animated node
            traverse(cam, nv);

            mCamera->updateCamera(cam);
        }

    private:
        MWRender::Camera* mCamera;
    };

}

namespace MWRender
{

    Camera::Camera(osg::Camera* camera)
        : mHeightScale(1.f)
        , mCollisionType(
              (MWPhysics::CollisionMask_Default & ~MWPhysics::Layers::ACTOR) | MWPhysics::Layers::CAMERA_ONLY)
        , mCamera(camera)
        , mAnimation(nullptr)
        , mFirstPersonView(true)
        , mMode(Mode::FirstPerson)
        , mVanityAllowed(true)
        , mDeferredRotationAllowed(true)
        , mProcessViewChange(false)
        , mHeight(124.f)
        , mPitch(0.f)
        , mYaw(0.f)
        , mRoll(0.f)
        , mCameraDistance(0.f)
        , mPreferredCameraDistance(0.f)
        , mFocalPointCurrentOffset(osg::Vec2d())
        , mFocalPointTargetOffset(osg::Vec2d())
        , mFocalPointTransitionSpeedCoef(1.f)
        , mSkipFocalPointTransition(true)
        , mPreviousTransitionInfluence(0.f)
        , mShowCrosshair(false)
        , mDeferredRotation(osg::Vec3f())
        , mDeferredRotationDisabled(false)
    {
        mUpdateCallback = new UpdateRenderCameraCallback(this);
        mCamera->addUpdateCallback(mUpdateCallback);
    }

    Camera::~Camera()
    {
        mCamera->removeUpdateCallback(mUpdateCallback);
    }

    osg::Vec3d Camera::calculateTrackedPosition() const
    {
        if (mMode != Mode::FirstPerson && !mTrackingPtr.isEmpty())
        {
            osg::Vec3f ragdollPosition;
            if (MWBase::Environment::get().getWorld()->getActorRagdollCameraPosition(
                    MWWorld::ConstPtr(mTrackingPtr), ragdollPosition))
                return osg::Vec3d(ragdollPosition);
        }
        if (!mTrackingNode)
            return osg::Vec3d();
        osg::NodePathList nodepaths = mTrackingNode->getParentalNodePaths();
        if (nodepaths.empty())
            return osg::Vec3d();
        osg::Matrix worldMat = osg::computeLocalToWorld(nodepaths[0]);
        osg::Vec3d res = worldMat.getTrans();
        if (mMode != Mode::FirstPerson)
        {
            const bool swimming = !mTrackingPtr.isEmpty()
                && MWBase::Environment::get().getWorld()->isSwimming(MWWorld::ConstPtr(mTrackingPtr));
            res.z() += mHeight * mHeightScale * (swimming ? 0.55f : 1.0f);
        }
        return res;
    }

    osg::Vec3d Camera::getFocalPointOffset() const
    {
        osg::Vec3d offset;
        offset.x() = mFocalPointCurrentOffset.x() * cos(mYaw);
        offset.y() = mFocalPointCurrentOffset.x() * sin(mYaw);
        offset.z() = mFocalPointCurrentOffset.y();
        return offset;
    }

    void Camera::updateCamera(osg::Camera* cam)
    {
        osg::Quat orient = getOrient();
        osg::Vec3d forward = orient * osg::Vec3d(0, 1, 0);
        osg::Vec3d up = orient * osg::Vec3d(0, 0, 1);

        osg::Vec3d pos = mPosition;
        if (mMode == Mode::FirstPerson)
        {
            // It is a hack. Camera position depends on neck animation.
            // Animations are updated in OSG cull traversal and in order to avoid 1 frame delay we
            // recalculate the position here. Note that it becomes different from mPosition that
            // is used in other parts of the code.
            // TODO: detach camera from OSG animation and get rid of this hack.
            // The stable view does not ride the neck: mPosition stands.
            if (!mStableMode)
            {
                osg::Vec3d recalculatedTrackedPosition = calculateTrackedPosition();
                pos = calculateFirstPersonPosition(recalculatedTrackedPosition);
            }
        }
        cam->setViewMatrixAsLookAt(pos, pos + forward, up);
        mViewMatrix = cam->getViewMatrix();
        if (mAnimation && mMode == Mode::FirstPerson)
        {
            mAnimation->updateArmFade(mViewMatrix);
            mAnimation->updateTumbleFade(mViewMatrix, mStableMode.has_value());
        }
        mProjectionMatrix = cam->getProjectionMatrix();
    }

    void Camera::update(float duration, bool paused)
    {
        mLockPitch = mLockYaw = false;
        if (mQueuedMode && mAnimation->upperBodyReady())
            setMode(*mQueuedMode);
        if (mProcessViewChange)
            processViewChange();

        // only show the crosshair in game mode
        MWBase::WindowManager* wm = MWBase::Environment::get().getWindowManager();
        wm->showCrosshair(!wm->isGuiMode() && mShowCrosshair);

        if (!paused)
        {
            mLastUpdateDuration = std::clamp(duration, 0.001f, 0.1f);
            updateFocalPointOffset(duration);
            mKick *= std::exp(-14.0f * duration);
            mRollKick *= std::exp(-10.0f * duration);
        }
        updatePosition();
    }

    namespace
    {
        // First person on a powered body (user 2026-10-01: "move the player
        // camera a liiitle bit forwards and limit it so it cannot look down
        // the neck"): the eye sits OPENMW_RAGDOLL_FP_FORWARD units ahead of the
        // head bone along the view (default 5) and looks down at most
        // OPENMW_RAGDOLL_FP_PITCH_DOWN degrees (default 65; vanilla ~90).
        float poweredFirstPersonSetting(const char* name, float fallback)
        {
            const char* text = RagdollCore::tuningText(name);
            const float value = text ? static_cast<float>(std::atof(text)) : fallback;
            return std::isfinite(value) ? value : fallback;
        }

        // The lowest first-person pitch, radians below level.
        float poweredPitchDown()
        {
            static const auto down_tuned = RagdollCore::tuned<float>([] { return osg::DegreesToRadians(
                std::clamp(poweredFirstPersonSetting("OPENMW_RAGDOLL_FP_PITCH_DOWN", 65.0f), 10.0f, 89.9f)); });
            return down_tuned.get();
        }

        // The player's choice (settings page, installer): a view that does not
        // shake with the body. OPENMW_RAGDOLL_K2_STABLE_CAMERA, default off.
        bool stableCamera()
        {
            static const auto tuned = RagdollCore::tuned<bool>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_K2_STABLE_CAMERA");
                return text && std::atoi(text) != 0;
            });
            return tuned.get();
        }

        bool poweredFirstPerson(const MWWorld::Ptr& tracked)
        {
            return !tracked.isEmpty()
                && MWBase::Environment::get().getWorld()->isActorPoweredRagdoll(MWWorld::ConstPtr(tracked));
        }
    }

    osg::Vec3d Camera::calculateFirstPersonPosition(const osg::Vec3d& trackedPosition) const
    {
        osg::Vec3d res = trackedPosition;
        osg::Vec2f firstPersonOffset(mFirstPersonOffset.x(), mFirstPersonOffset.y());
        if (poweredFirstPerson(mTrackingPtr))
        {
            static const auto forward_tuned = RagdollCore::tuned<float>([] { return poweredFirstPersonSetting("OPENMW_RAGDOLL_FP_FORWARD", 5.0f); });
            static const auto& forward = forward_tuned.get();
            firstPersonOffset.y() += forward;
            // FPBODY-01 (10-31, user: looking down "I see it from inside,
            // it's transparent"): at a wide field of view (83) the bottom of
            // the screen looks back down the collar into the torso. Looking
            // down slides the eye forward over the chest, up to
            // OPENMW_RAGDOLL_FP_DOWN_FORWARD units at the lowest pitch
            // (default 8; 0 = off; 14 drops the chest out of view).
            static const auto downForward_tuned = RagdollCore::tuned<float>(
                [] { return poweredFirstPersonSetting("OPENMW_RAGDOLL_FP_DOWN_FORWARD", 9.5f); });
            const float down = std::clamp(-mPitch / poweredPitchDown(), 0.0f, 1.20f);
            firstPersonOffset.y() += downForward_tuned.get() * down;
        }
        osg::Vec2f horizontalOffset = Misc::rotateVec2f(firstPersonOffset, mYaw);
        res.x() += horizontalOffset.x();
        res.y() += horizontalOffset.y();
        res.z() += mFirstPersonOffset.z();
        return res;
    }

    osg::Vec3d Camera::stabilise(const osg::Vec3d& tracked)
    {
        // The view rides the capsule, which moves smoothly, instead of the
        // physical head: strides, blows and swings no longer shake it. The
        // head's offset is followed slowly, and quickly once it is far off (a
        // crouch, a fall), so the view still goes where the body goes.
        const auto& position = mTrackingPtr.getRefData().getPosition();
        const double heading = -static_cast<double>(position.rot[2]);
        const double c = std::cos(heading), s = std::sin(heading);
        osg::Vec3d base(position.pos[0], position.pos[1], position.pos[2]);
        const double dt = static_cast<double>(mLastUpdateDuration);
        const osg::Vec3d world = tracked - base;
        const osg::Vec3d local(world.x() * c + world.y() * s, -world.x() * s + world.y() * c, world.z());
        if (mStableMode != mMode || std::abs(base.z() - mStableBaseZ) > 96.0)
        {
            mStableMode = mMode;
            mStableOffset = local;
            mStableBaseZ = base.z();
        }
        const osg::Vec3d off = local - mStableOffset;
        const double rate = 2.5 + 10.0 * std::clamp((off.length() - 8.0) / 24.0, 0.0, 1.0);
        mStableOffset += off * (1.0 - std::exp(-rate * dt));
        // Third person has room for a small lag on stairs, but never while airborne/jumping
        // (high-Acrobatics/Speed leaps would trail vz / 14 = 60-150 u behind and snap at 96 u).
        const bool onGround = MWBase::Environment::get().getWorld()->isOnGround(mTrackingPtr);
        mStableBaseZ = (mMode == Mode::FirstPerson || !onGround)
            ? base.z()
            : mStableBaseZ + (base.z() - mStableBaseZ) * (1.0 - std::exp(-14.0 * dt));
        return osg::Vec3d(base.x() + mStableOffset.x() * c - mStableOffset.y() * s,
            base.y() + mStableOffset.x() * s + mStableOffset.y() * c, mStableBaseZ + mStableOffset.z());
    }

    void Camera::updatePosition()
    {
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const bool isSwimming = !mTrackingPtr.isEmpty() && world->isSwimming(MWWorld::ConstPtr(mTrackingPtr));
        const osg::Vec3d rawTracked = calculateTrackedPosition();
        if (stableCamera() && mMode != Mode::Static && !mTrackingPtr.isEmpty())
        {
            mHasSmoothedRagdollOffset = false;
            mTrackedPosition = stabilise(rawTracked);
        }
        else if (mStableMode.reset(); mMode != Mode::FirstPerson && mMode != Mode::Static && !mTrackingPtr.isEmpty())
        {
            // Smooth ONLY the ragdoll offset relative to the actor's drawn position,
            // never raw world coordinates: removes 60 Hz Jolt micro-vibration while
            // guaranteeing zero velocity-dependent camera lag during high-Speed or
            // high-Acrobatics/Jump-spell launches (even at 2000+ u/s).
            osg::Vec3d actorBase;
            bool hasActorBase = false;
            if (mTrackingNode)
            {
                const osg::NodePathList nodepaths = mTrackingNode->getParentalNodePaths();
                if (!nodepaths.empty())
                {
                    actorBase = osg::computeLocalToWorld(nodepaths[0]).getTrans();
                    hasActorBase = true;
                }
            }
            if (!hasActorBase)
            {
                const auto& pos = mTrackingPtr.getRefData().getPosition().pos;
                actorBase = osg::Vec3d(pos[0], pos[1], pos[2]);
            }
            const osg::Vec3d rawOffset = rawTracked - actorBase;
            const double jumpSq = (rawOffset - mSmoothedRagdollOffset).length2();
            if (!mHasSmoothedRagdollOffset || jumpSq > 300.0 * 300.0)
            {
                mSmoothedRagdollOffset = rawOffset;
                mHasSmoothedRagdollOffset = true;
            }
            else
            {
                const double dt = static_cast<double>(mLastUpdateDuration);
                const bool airborne = !isSwimming && !world->isOnGround(mTrackingPtr);
                const double rateXY = (isSwimming || airborne) ? 36.0 : 24.0;
                const double rateZ = (isSwimming || airborne) ? 32.0 : 18.0;
                const double alphaXY = 1.0 - std::exp(-rateXY * dt);
                const double alphaZ = 1.0 - std::exp(-rateZ * dt);
                mSmoothedRagdollOffset.x() += (rawOffset.x() - mSmoothedRagdollOffset.x()) * alphaXY;
                mSmoothedRagdollOffset.y() += (rawOffset.y() - mSmoothedRagdollOffset.y()) * alphaXY;
                mSmoothedRagdollOffset.z() += (rawOffset.z() - mSmoothedRagdollOffset.z()) * alphaZ;
            }
            mTrackedPosition = actorBase + mSmoothedRagdollOffset;
        }
        else
        {
            mHasSmoothedRagdollOffset = false;
            mTrackedPosition = rawTracked;
        }
        if (mMode == Mode::Static)
            return;
        const bool isExterior
            = !mTrackingPtr.isEmpty() && mTrackingPtr.isInCell() && mTrackingPtr.getCell()->isExterior();
        const ESM::RefId worldspace
            = isExterior ? mTrackingPtr.getCell()->getCell()->getWorldSpace() : ESM::RefId();
        const auto terrainClampZ = [&](const osg::Vec3d& pos, double clearance) -> double {
            if (!isExterior)
                return pos.z();
            const float tz
                = world->getTerrainHeightAt(osg::Vec3f(static_cast<float>(pos.x()), static_cast<float>(pos.y()), 0.f),
                    worldspace);
            return std::isfinite(tz) ? std::max(pos.z(), static_cast<double>(tz) + clearance) : pos.z();
        };

        if (mMode == Mode::FirstPerson)
        {
            mPosition = calculateFirstPersonPosition(mTrackedPosition);
            // Prevent 1st-person ground/slope faceplants from clipping beneath exterior terrain.
            mPosition.z() = terrainClampZ(mPosition, 8.0);
            mCameraDistance = 0;
            return;
        }

        constexpr float cameraObstacleLimit = 5.0f;
        constexpr float focalObstacleLimit = 10.f;

        const auto* rayCasting = world->getRayCasting();
        const double actorBaseZ = !mTrackingPtr.isEmpty()
            ? static_cast<double>(mTrackingPtr.getRefData().getPosition().pos[2])
            : mTrackedPosition.z();

        // Adjust focal point to prevent clipping.
        osg::Vec3d focalOffset = getFocalPointOffset();
        osg::Vec3d focal = mTrackedPosition + focalOffset;
        focalOffset.z() += 10.f; // Needed to avoid camera clipping through the ceiling because
                                 // character's head can be a bit higher than the collision area.
        double offsetLen = focalOffset.length();
        if (offsetLen > 0)
        {
            MWPhysics::RayCastingResult result
                = rayCasting->castSphere(focal - focalOffset, focal, focalObstacleLimit, mCollisionType);
            if (result.mHit)
            {
                double adjustmentCoef
                    = -(result.mHitPos + result.mHitNormal * focalObstacleLimit - focal).length() / offsetLen;
                focal += focalOffset * std::max(-1.0, adjustmentCoef);
            }
        }

        // Prevent the 3rd-person focal point from dipping beneath exterior terrain or
        // static floors (courtyards, bridges, town plazas) during ragdoll tumbles/get-ups.
        // Skip overhead static-floor lifting while swimming underwater so piers,
        // docks, or sloped shorelines never trap the camera on the water surface.
        focal.z() = terrainClampZ(focal, isSwimming ? 10.0 : 18.0);
        if (!isSwimming)
        {
            // Start the floor probe from at least the actor capsule's upper body so even
            // if the ragdoll pelvis dipped under a static courtyard floor (e.g. Fort
            // Pelagiad), the ray still originates above the floor surface.
            const double safeTopZ = std::min(std::max(focal.z() + 64.0, actorBaseZ + 72.0), focal.z() + 260.0);
            const osg::Vec3f probeTop(
                static_cast<float>(focal.x()), static_cast<float>(focal.y()), static_cast<float>(safeTopZ));
            const osg::Vec3f probeBot(static_cast<float>(focal.x()), static_cast<float>(focal.y()),
                static_cast<float>(focal.z()) - 24.0f);
            const MWPhysics::RayCastingResult floorHit = rayCasting->castRay(
                probeTop, probeBot, std::vector<MWWorld::ConstPtr>{ mTrackingPtr }, {}, mCollisionType);
            if (floorHit.mHit && floorHit.mHitNormal.z() > 0.35f)
            {
                const double minFocalZ = static_cast<double>(floorHit.mHitPos.z()) + 16.0;
                if (focal.z() < minFocalZ)
                    focal.z() = minFocalZ;
            }
        }

        // Adjust camera distance.
        mCameraDistance = mPreferredCameraDistance;
        osg::Quat orient
            = osg::Quat(mPitch + mExtraPitch, osg::Vec3d(1, 0, 0)) * osg::Quat(mYaw + mExtraYaw, osg::Vec3d(0, 0, 1));
        osg::Vec3d offset = orient * osg::Vec3d(0.f, -mCameraDistance, 0.f);
        MWPhysics::RayCastingResult result
            = rayCasting->castSphere(focal, focal + offset, cameraObstacleLimit, mCollisionType);
        if (result.mHit)
        {
            mCameraDistance = (result.mHitPos + result.mHitNormal * cameraObstacleLimit - focal).length();
            offset = orient * osg::Vec3d(0.f, -mCameraDistance, 0.f);
        }

        // When walls compress the 3rd-person arm very close to the actor (< 36 u),
        // lift slightly above the helmet/shoulder so the camera doesn't clip inside the torso.
        osg::Vec3d finalPos = focal + offset;
        if (mCameraDistance < 36.f && mPreferredCameraDistance > 40.f)
            finalPos.z() += static_cast<double>(36.f - mCameraDistance) * 0.45;

        // Final underground / terrain + static floor clamp so the camera can NEVER drop
        // beneath exterior terrain, town foundations, or fort courtyard floors.
        finalPos.z() = terrainClampZ(finalPos, isSwimming ? 10.0 : 14.0);
        if (!isSwimming)
        {
            // Keep the downward probe ceiling-safe by checking whether a lifted probe
            // origin above finalPos is unobstructed from focal.
            double camTopZ = std::max(finalPos.z(), focal.z()) + 72.0;
            const osg::Vec3f focalF(static_cast<float>(focal.x()), static_cast<float>(focal.y()),
                static_cast<float>(focal.z()));
            const osg::Vec3f liftTarget(static_cast<float>(finalPos.x()), static_cast<float>(finalPos.y()),
                static_cast<float>(camTopZ));
            const MWPhysics::RayCastingResult ceilCheck = rayCasting->castRay(
                focalF, liftTarget, std::vector<MWWorld::ConstPtr>{ mTrackingPtr }, {}, mCollisionType);
            if (ceilCheck.mHit)
                camTopZ = std::max(finalPos.z() + 8.0, static_cast<double>(ceilCheck.mHitPos.z()) - 6.0);

            const osg::Vec3f camTop(
                static_cast<float>(finalPos.x()), static_cast<float>(finalPos.y()), static_cast<float>(camTopZ));
            const osg::Vec3f camBot(static_cast<float>(finalPos.x()), static_cast<float>(finalPos.y()),
                static_cast<float>(finalPos.z()) - 20.0f);
            const MWPhysics::RayCastingResult groundHit = rayCasting->castRay(
                camTop, camBot, std::vector<MWWorld::ConstPtr>{ mTrackingPtr }, {}, mCollisionType);
            if (groundHit.mHit && groundHit.mHitNormal.z() > 0.35f)
            {
                const double minCamZ = static_cast<double>(groundHit.mHitPos.z()) + 12.0;
                if (finalPos.z() < minCamZ && (isExterior || focal.z() >= static_cast<double>(groundHit.mHitPos.z()) - 12.0))
                    finalPos.z() = minCamZ;
            }
        }
        // Re-assert exterior terrain floor after any static-floor adjustment.
        finalPos.z() = terrainClampZ(finalPos, isSwimming ? 10.0 : 14.0);

        mPosition = finalPos;
    }

    osg::Quat Camera::getOrient() const
    {
        double rollPovPitch = 0.0;
        double rollPovRoll = 0.0;
        static const auto rollCameraPov_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_ROLL_CAMERA_POV");
            return !text || std::atoi(text) != 0;
        });
        const bool stable = stableCamera() && mMode != Mode::Static;
        if (rollCameraPov_tuned.get() && !stable && mMode != Mode::Static)
        {
            const auto pov = RagdollCore::getRollCameraPov();
            if (pov.mActive)
            {
                if (mMode == Mode::FirstPerson)
                {
                    rollPovPitch = static_cast<double>(pov.mPitch);
                    rollPovRoll = static_cast<double>(pov.mRoll);
                }
                else
                {
                    // In 3rd-person, apply a dynamic shoulder-wheel bank and subtle
                    // forward pitch tilt so the character stays cleanly framed.
                    rollPovPitch = -0.18 * std::sin(static_cast<double>(-pov.mPitch));
                    rollPovRoll = static_cast<double>(pov.mRoll) * 0.75;
                }
            }
        }
        const float kick = stable ? 0.0f : mKick, rollKick = stable ? 0.0f : mRollKick;
        return osg::Quat(mRoll + mExtraRoll + rollKick + rollPovRoll, osg::Vec3d(0, 1, 0))
            * osg::Quat(mPitch + mExtraPitch + kick + rollPovPitch, osg::Vec3d(1, 0, 0))
            * osg::Quat(mYaw + mExtraYaw, osg::Vec3d(0, 0, 1));
    }

    void Camera::setMode(Mode newMode, bool force)
    {
        if (mMode == newMode)
        {
            mQueuedMode = std::nullopt;
            return;
        }
        Mode oldMode = mMode;
        if (!force && (newMode == Mode::FirstPerson || oldMode == Mode::FirstPerson) && mAnimation
            && !mAnimation->upperBodyReady())
        {
            // Changing the view will stop all playing animations, so if we are playing
            // anything important, queue the view change for later
            mQueuedMode = newMode;
            return;
        }
        mMode = newMode;
        mQueuedMode = std::nullopt;
        if (newMode == Mode::FirstPerson)
            mFirstPersonView = true;
        else if (newMode == Mode::ThirdPerson)
            mFirstPersonView = false;
        calculateDeferredRotation();
        if (oldMode == Mode::FirstPerson || newMode == Mode::FirstPerson)
        {
            instantTransition();
            mProcessViewChange = true;
        }
    }

    void Camera::setFocalPointTargetOffset(const osg::Vec2d& v)
    {
        mFocalPointTargetOffset = v;
        mPreviousTransitionSpeed = mFocalPointTransitionSpeed;
        mPreviousTransitionInfluence = 1.0f;
    }

    void Camera::updateFocalPointOffset(float duration)
    {
        if (duration <= 0)
            return;

        if (mSkipFocalPointTransition)
        {
            mSkipFocalPointTransition = false;
            mPreviousExtraOffset = osg::Vec2d();
            mPreviousTransitionInfluence = 0.f;
            mFocalPointCurrentOffset = mFocalPointTargetOffset;
        }

        osg::Vec2d oldOffset = mFocalPointCurrentOffset;

        if (mPreviousTransitionInfluence > 0)
        {
            mFocalPointCurrentOffset -= mPreviousExtraOffset;
            mPreviousExtraOffset
                = mPreviousExtraOffset / mPreviousTransitionInfluence + mPreviousTransitionSpeed * duration;
            mPreviousTransitionInfluence
                = std::max(0.f, mPreviousTransitionInfluence - duration * mFocalPointTransitionSpeedCoef);
            mPreviousExtraOffset *= mPreviousTransitionInfluence;
            mFocalPointCurrentOffset += mPreviousExtraOffset;
        }

        osg::Vec2d delta = mFocalPointTargetOffset - mFocalPointCurrentOffset;
        if (delta.length2() > 0)
        {
            double coef = duration * (1.0 + 5.0 / delta.length()) * mFocalPointTransitionSpeedCoef
                * (1.0f - mPreviousTransitionInfluence);
            mFocalPointCurrentOffset += delta * std::min(coef, 1.0);
        }
        else
        {
            mPreviousExtraOffset = osg::Vec2d();
            mPreviousTransitionInfluence = 0.f;
        }

        mFocalPointTransitionSpeed = (mFocalPointCurrentOffset - oldOffset) / duration;
    }

    void Camera::toggleViewMode(bool force)
    {
        setMode(mFirstPersonView ? Mode::ThirdPerson : Mode::FirstPerson, force);
    }

    bool Camera::toggleVanityMode(bool enable)
    {
        if (!enable)
            setMode(mFirstPersonView ? Mode::FirstPerson : Mode::ThirdPerson, false);
        else if (mVanityAllowed)
            setMode(Mode::Vanity, false);
        return (mMode == Mode::Vanity) == enable;
    }

    void Camera::setSneakOffset(float offset)
    {
        mAnimation->setFirstPersonOffset(osg::Vec3f(0, 0, -offset));
    }

    void Camera::setYaw(float angle, bool force)
    {
        if (!mLockYaw || force)
            mYaw = static_cast<float>(Misc::normalizeAngle(angle));
        if (force)
            mLockYaw = true;
    }

    void Camera::setPitch(float angle, bool force)
    {
        const float epsilon = 0.000001f;
        float limit = static_cast<float>(osg::PI_2) - epsilon;
        float lowest = -limit;
        // Positive pitch looks up: a powered body's first-person view stops
        // short of looking straight down into its own neck.
        if (mMode == Mode::FirstPerson && poweredFirstPerson(mTrackingPtr))
        {
            const bool sneaking = !mTrackingPtr.isEmpty() && mTrackingPtr.getClass().isActor()
                && mTrackingPtr.getClass().getCreatureStats(mTrackingPtr).getStance(
                    MWMechanics::CreatureStats::Stance_Sneak);
            lowest = -std::max(poweredPitchDown(), sneaking ? osg::DegreesToRadians(76.0f) : 0.0f);
        }
        if (!mLockPitch || force)
            mPitch = std::clamp(angle, lowest, limit);
        if (force)
            mLockPitch = true;
    }

    void Camera::setStaticPosition(const osg::Vec3d& pos)
    {
        if (mMode != Mode::Static)
            throw std::runtime_error("setStaticPosition can be used only if camera is in Static mode");
        mPosition = pos;
    }

    void Camera::setAnimation(NpcAnimation* anim)
    {
        mAnimation = anim;
        mProcessViewChange = true;
    }

    void Camera::processViewChange()
    {
        if (mTrackingPtr.isEmpty())
            return;
        if (mMode == Mode::FirstPerson)
        {
            mAnimation->setViewMode(NpcAnimation::VM_FirstPerson);
            mTrackingNode = mAnimation->getNode("Camera");
            if (!mTrackingNode)
                mTrackingNode = mAnimation->getNode("Head");
            mHeightScale = 1.f;
        }
        else
        {
            mAnimation->setViewMode(NpcAnimation::VM_Normal);
            SceneUtil::PositionAttitudeTransform* transform = mTrackingPtr.getRefData().getBaseNode();
            mTrackingNode = transform;
            if (transform)
                mHeightScale = transform->getScale().z();
            else
                mHeightScale = 1.f;
        }
        mProcessViewChange = false;
    }

    void Camera::applyDeferredPreviewRotationToPlayer(float dt)
    {
        if (mMode != Mode::ThirdPerson || mTrackingPtr.isEmpty())
            return;

        osg::Vec3f rot = mDeferredRotation;
        float delta = rot.normalize();
        delta = std::min(delta, (delta + 1.f) * 3 * dt);
        rot *= delta;
        mDeferredRotation -= rot;

        if (mDeferredRotationDisabled)
        {
            mDeferredRotationDisabled = delta > 0.0001;
            rotateCameraToTrackingPtr();
            return;
        }

        auto& movement = mTrackingPtr.getClass().getMovementSettings(mTrackingPtr);
        movement.mRotation[0] += rot.x();
        movement.mRotation[1] += rot.y();
        movement.mRotation[2] += rot.z();
        if (std::abs(mDeferredRotation.z()) > 0.0001)
        {
            float s = std::sin(mDeferredRotation.z());
            float c = std::cos(mDeferredRotation.z());
            float x = movement.mPosition[0];
            float y = movement.mPosition[1];
            movement.mPosition[0] = x * c + y * s;
            movement.mPosition[1] = x * -s + y * c;
        }
    }

    void Camera::rotateCameraToTrackingPtr()
    {
        if (mMode == Mode::Static || mTrackingPtr.isEmpty())
            return;
        setPitch(-mTrackingPtr.getRefData().getPosition().rot[0] - mDeferredRotation.x());
        setYaw(-mTrackingPtr.getRefData().getPosition().rot[2] - mDeferredRotation.z());
    }

    void Camera::instantTransition()
    {
        mSkipFocalPointTransition = true;
        mDeferredRotationDisabled = false;
        mDeferredRotation = osg::Vec3f();
        rotateCameraToTrackingPtr();
    }

    void Camera::calculateDeferredRotation()
    {
        if (mMode == Mode::Static)
        {
            mDeferredRotation = osg::Vec3f();
            return;
        }
        MWWorld::Ptr ptr = mTrackingPtr;
        if (mMode == Mode::Preview || mMode == Mode::Vanity || ptr.isEmpty())
            return;
        if (mFirstPersonView)
        {
            instantTransition();
            return;
        }

        mDeferredRotation.x()
            = static_cast<float>(Misc::normalizeAngle(-ptr.getRefData().getPosition().rot[0] - mPitch));
        mDeferredRotation.z() = static_cast<float>(Misc::normalizeAngle(-ptr.getRefData().getPosition().rot[2] - mYaw));
        if (!mDeferredRotationAllowed)
            mDeferredRotationDisabled = true;
    }

}
