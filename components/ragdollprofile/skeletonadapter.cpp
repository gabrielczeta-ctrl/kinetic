#include "skeletonadapter.hpp"
#include <ragdollcore/tuning.hpp>

#include <components/misc/strings/lower.hpp>
#include <components/nifosg/matrixtransform.hpp>
#include <components/sceneutil/riggeometry.hpp>
#include <components/sceneutil/skeleton.hpp>
#include <components/sceneutil/keyframe.hpp>

#include <osg/MatrixTransform>
#include <osg/NodeCallback>
#include <osg/NodeVisitor>
#include <osg/Transform>
#include <osg/observer_ptr>

#include <cmath>
#include <cstddef>
#include <mutex>
#include <string_view>
#include <cstdlib>
#include <unordered_map>
#include <unordered_set>
#include <optional>
#include <utility>

namespace RagdollProfile
{
    namespace
    {
        RagdollCore::Transform toCoreTransform(const osg::Matrixf& matrix);
        bool isFinite(const RagdollCore::Transform& transform);
        osg::ref_ptr<osg::MatrixTransform> copyTransformOnly(const osg::MatrixTransform& node)
        {
            osg::ref_ptr<osg::MatrixTransform> result;
            if (const auto* nif = dynamic_cast<const NifOsg::MatrixTransform*>(&node))
            {
                auto copy = osg::ref_ptr<NifOsg::MatrixTransform>(new NifOsg::MatrixTransform);
                copy->setRotation(nif->mRotationScale);
                copy->setScale(nif->mScale);
                copy->setTranslation(nif->getMatrix().getTrans());
                result = copy;
            }
            else
                result = new osg::MatrixTransform(node.getMatrix());
            result->setReferenceFrame(node.getReferenceFrame());
            result->setName(node.getName());
            return result;
        }
    }

    struct SkeletonPoseBinding::Impl
    {
        struct BoundNode
        {
            osg::observer_ptr<osg::MatrixTransform> mNode;
            std::vector<osg::observer_ptr<osg::Node>> mParentPath;

            bool makeParentPath(osg::NodePath& result) const
            {
                osg::NodePath path;
                path.reserve(mParentPath.size());
                for (const osg::observer_ptr<osg::Node>& parent : mParentPath)
                {
                    if (!parent.valid())
                        return false;
                    path.push_back(parent.get());
                }
                result = std::move(path);
                return true;
            }

            bool makeNodePath(osg::NodePath& result) const
            {
                if (!mNode.valid() || !makeParentPath(result))
                    return false;
                result.push_back(mNode.get());
                return true;
            }
        };

        // Mirror-average a left/right transform pair across the model's x=0
        // plane (x -> -x, quaternion (x,-y,-z,w)) so both sides become the
        // same laterally symmetric pose. Used by OPENMW_RAGDOLL_SYMMETRIC_LEGS
        // for the creation skeleton and for every sampled animation target.
        // Mirror-average the TRANSLATIONS of a left/right pair across the
        // model's x=0 plane. Rotations are left alone: Morrowind's mirrored
        // rig bones do not share axis conventions, so a mirrored quaternion
        // is wrong for the skin (the first build averaged rotations too and
        // the leg meshes floated apart on screen). Positions alone carry the
        // stance geometry the walker's joint zero and base pose need; on the
        // captured game body positions-only passes strafe R/L at 38.5, 45
        // and 60 and the forward walk (context-symP, 2026-09-11).
        static void mirrorAveragePair(RagdollCore::Transform& left, RagdollCore::Transform& right)
        {
            const JPH::Vec3 lt = left.mTranslation;
            const JPH::Vec3 rt = right.mTranslation;
            const JPH::Vec3 average(0.5f * (lt.GetX() - rt.GetX()), 0.5f * (lt.GetY() + rt.GetY()), 0.5f * (lt.GetZ() + rt.GetZ()));
            left.mTranslation = average;
            right.mTranslation = JPH::Vec3(-average.GetX(), average.GetY(), average.GetZ());
        }

        struct State
        {
            // Body index pairs (left, right) whose sampled targets are
            // mirror-averaged (OPENMW_RAGDOLL_SYMMETRIC_LEGS); empty otherwise.
            std::vector<std::pair<std::size_t, std::size_t>> mMirrorPairs;

            bool capturePose(std::vector<RagdollCore::Transform>& pose, bool normalizeTargets = true) const
            {
                std::vector<RagdollCore::Transform> captured;
                captured.reserve(mNodes.size());
                for (const BoundNode& bound : mNodes)
                {
                    osg::NodePath path;
                    if (!bound.makeNodePath(path))
                        return false;
                    captured.push_back(toCoreTransform(osg::computeLocalToWorld(path)));
                    if (!isFinite(captured.back()))
                        return false;
                }
                if (normalizeTargets)
                    for (const auto& [left, right] : mMirrorPairs)
                        if (left < captured.size() && right < captured.size())
                            mirrorAveragePair(captured[left], captured[right]);
                pose = std::move(captured);
                return true;
            }

            bool applyPose(std::span<const RagdollCore::Transform> pose)
            {
                if (pose.size() != mNodes.size())
                    return false;
                std::vector<osg::NodePath> parentPaths(mNodes.size());
                for (std::size_t i = 0; i < mNodes.size(); ++i)
                {
                    if (!mNodes[i].mNode.valid() || !mNodes[i].makeParentPath(parentPaths[i]))
                        return false;
                }
                for (std::size_t i = 0; i < pose.size(); ++i)
                {
                    osg::MatrixTransform* node = mNodes[i].mNode.get();
                    const RagdollCore::Transform& transform = pose[i];
                    osg::Matrixf model;
                    model.makeRotate(osg::Quat(transform.mRotation.GetX(), transform.mRotation.GetY(),
                        transform.mRotation.GetZ(), transform.mRotation.GetW()));
                    model.setTrans(osg::Vec3f(
                        transform.mTranslation.GetX(), transform.mTranslation.GetY(), transform.mTranslation.GetZ()));

                    const osg::Matrixf parentModel = osg::computeLocalToWorld(parentPaths[i]);
                    const osg::Matrixf local = model * osg::Matrixf::inverse(parentModel);
                    osg::Matrixf orthoLocal = local;
                    for (int row = 0; row < 3; ++row)
                    {
                        osg::Vec3f r(orthoLocal(row, 0), orthoLocal(row, 1), orthoLocal(row, 2));
                        const float len = r.length();
                        if (len > 1e-6f && std::abs(len - 1.0f) > 1e-4f)
                        {
                            r /= len;
                            orthoLocal(row, 0) = r.x();
                            orthoLocal(row, 1) = r.y();
                            orthoLocal(row, 2) = r.z();
                        }
                    }
                    osg::Quat localRot = orthoLocal.getRotate();
                    if (localRot.length2() > 1e-8)
                        localRot /= std::sqrt(localRot.length2());
                    if (auto* nifNode = dynamic_cast<NifOsg::MatrixTransform*>(node))
                    {
                        nifNode->setRotation(localRot);
                        nifNode->setTranslation(local.getTrans());
                    }
                    else
                    {
                        const osg::Vec3f scale = node->getMatrix().getScale();
                        osg::Matrixf applied = osg::Matrixf::scale(scale) * osg::Matrixf::rotate(localRot);
                        applied.setTrans(local.getTrans());
                        node->setMatrix(applied);
                    }
                }
                // RigGeometry caches skeleton-space bone matrices by traversal
                // number. The ragdoll override runs after animation traversal,
                // so node matrices alone are not enough: without invalidating
                // this cache, skinned body parts render from the animation pose
                // while rigid attachments follow the physics pose.
                if (mSkeleton.valid())
                    mSkeleton->markDirty();
                return true;
            }

            // The physics pose, or with an animation share (K2_CALM_DRAW) its
            // blend toward the animation pose just evaluated; the whole
            // share leaves the animation on the nodes. Per-body shares blend
            // in parent-relative local space and re-attach to drawn[parent] so
            // free running arms stay glued to the physical leaning torso.
            // False = nothing written.
            bool applyDrawnPose()
            {
                const float globalShare = mAnimationShare;
                bool anyBodyShare = false;
                if (mBodyAnimationShares.size() == mPose.size() && mParents.size() == mPose.size())
                {
                    for (float s : mBodyAnimationShares)
                    {
                        if (s > 0.0f)
                        {
                            anyBodyShare = true;
                            break;
                        }
                    }
                }
                bool anyPostRot = false;
                if (mBodyPostRotations.size() == mPose.size())
                {
                    for (const JPH::Quat& q : mBodyPostRotations)
                    {
                        if (!q.IsClose(JPH::Quat::sIdentity(), 1e-5f))
                        {
                            anyPostRot = true;
                            break;
                        }
                    }
                }
                if ((!(globalShare > 0.0f) && !anyBodyShare && !anyPostRot) || mAnimationPose.size() != mPose.size())
                    return applyPose(mPose);
                if (globalShare >= 1.0f && !anyPostRot)
                    return false;
                const auto smooth = [](float s) {
                    const float c = std::clamp(s, 0.0f, 1.0f);
                    return c * c * (3.0f - 2.0f * c);
                };
                const float globalWeight = smooth(globalShare);
                std::vector<RagdollCore::Transform> drawn(mPose.size());
                for (std::size_t i = 0; i < mPose.size(); ++i)
                {
                    const float bodyShare = anyBodyShare ? mBodyAnimationShares[i] : 0.0f;
                    const int parent = (anyBodyShare || anyPostRot) && i < mParents.size() ? mParents[i] : -1;
                    const bool parentHasPostRot = anyPostRot && parent >= 0
                        && static_cast<std::size_t>(parent) < mBodyPostRotations.size();
                    if ((bodyShare > globalShare || parentHasPostRot) && parent >= 0
                        && static_cast<std::size_t>(parent) < i)
                    {
                        const float effectiveShare = std::max(globalShare, bodyShare);
                        const float weight = smooth(effectiveShare);
                        const auto& physParent = mPose[parent];
                        const auto& animParent = mAnimationPose[parent];
                        const JPH::Quat physParentInv = physParent.mRotation.Conjugated();
                        const JPH::Quat animParentInv = animParent.mRotation.Conjugated();
                        const JPH::Quat physLocalRot = (physParentInv * mPose[i].mRotation).Normalized();
                        const JPH::Quat animLocalRot = (animParentInv * mAnimationPose[i].mRotation).Normalized();
                        const JPH::Vec3 physLocalPos
                            = physParentInv * (mPose[i].mTranslation - physParent.mTranslation);
                        const JPH::Vec3 animLocalPos
                            = animParentInv * (mAnimationPose[i].mTranslation - animParent.mTranslation);
                        const JPH::Quat blendedLocalRot = physLocalRot.SLERP(animLocalRot, weight).Normalized();
                        const JPH::Vec3 blendedLocalPos = physLocalPos + (animLocalPos - physLocalPos) * weight;
                        drawn[i].mRotation = (drawn[parent].mRotation * blendedLocalRot).Normalized();
                        drawn[i].mTranslation = drawn[parent].mTranslation + drawn[parent].mRotation * blendedLocalPos;
                    }
                    else
                    {
                        drawn[i].mTranslation = mPose[i].mTranslation
                            + (mAnimationPose[i].mTranslation - mPose[i].mTranslation) * globalWeight;
                        drawn[i].mRotation
                            = mPose[i].mRotation.SLERP(mAnimationPose[i].mRotation, globalWeight).Normalized();
                    }
                    if (anyPostRot && !mBodyPostRotations[i].IsClose(JPH::Quat::sIdentity(), 1e-5f))
                        drawn[i].mRotation = (mBodyPostRotations[i] * drawn[i].mRotation).Normalized();
                }
                return applyPose(drawn);
            }

            float mAnimationShare = 0.0f;
            std::vector<int> mParents;
            std::vector<float> mBodyAnimationShares;
            std::vector<JPH::Quat> mBodyPostRotations;
            std::mutex mMutex;
            osg::observer_ptr<SceneUtil::Skeleton> mSkeleton;
            std::vector<BoundNode> mNodes;
            // Initial local transforms supply channels absent from a clip.
            // They must not follow later physics overrides on live nodes.
            std::unordered_map<const osg::Node*, osg::ref_ptr<const osg::MatrixTransform>> mSamplingBase;
            std::vector<RagdollCore::Transform> mPose;
            std::vector<RagdollCore::Transform> mAnimationPose;
        };

        // Skinned meshes take their culling bounds from the bones during the
        // update traversal, which is the animation pose here: the physics
        // pose is written after it. In third person the two poses overlap and
        // nobody notices. In first person they do not: the vanilla one-handed
        // stance parks the left hand below the view, so the hand mesh kept
        // bounds down there and was culled while the physical hand was in
        // plain sight (sleeve and wrist are rigid parts and stayed visible).
        class RefreshRigBounds final : public osg::NodeVisitor
        {
        public:
            explicit RefreshRigBounds(unsigned int traversalNumber)
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
            {
                setTraversalNumber(traversalNumber);
            }

            void apply(osg::Drawable& drawable) override
            {
                if (auto* rig = dynamic_cast<SceneUtil::RigGeometry*>(&drawable))
                    rig->refreshBounds(*this);
            }
        };

        class ApplyPoseCallback final : public osg::NodeCallback
        {
        public:
            explicit ApplyPoseCallback(std::weak_ptr<State> state)
                : mState(std::move(state))
            {
            }

            void operator()(osg::Node* node, osg::NodeVisitor* visitor) override
            {
                if (const std::shared_ptr<State> state = mState.lock())
                {
                    std::scoped_lock lock(state->mMutex);
                    if (!state->mAnimationPose.empty())
                        state->applyPose(state->mAnimationPose);
                }
                traverse(node, visitor);
                if (const std::shared_ptr<State> state = mState.lock())
                {
                    std::scoped_lock lock(state->mMutex);
                    std::vector<RagdollCore::Transform> animationPose;
                    // Raw capture: the live animation pose is applied back to
                    // the nodes when the physics override is off and is the
                    // motor target for live-animation routes. Symmetric-leg
                    // normalization would average left/right strides together
                    // (both feet to the same fore-aft position), turning the
                    // walk into a skate. It remains opt-in for sampled targets.
                    if (state->capturePose(animationPose, false))
                        state->mAnimationPose = std::move(animationPose);
                    if (state->applyDrawnPose())
                    {
                        RefreshRigBounds refresh(visitor->getTraversalNumber());
                        node->accept(refresh);
                    }
                }
            }

        private:
            std::weak_ptr<State> mState;
        };

        ~Impl()
        {
            if (mState)
            {
                std::scoped_lock lock(mState->mMutex);
                if (!mState->mAnimationPose.empty())
                    mState->applyPose(mState->mAnimationPose);
            }
            if (mSkeleton.valid() && mCallback.valid())
                mSkeleton->removeUpdateCallback(mCallback);
        }

        std::shared_ptr<State> mState = std::make_shared<State>();
        osg::observer_ptr<SceneUtil::Skeleton> mSkeleton;
        osg::ref_ptr<ApplyPoseCallback> mCallback;
    };

    namespace
    {
        struct NodeRecord
        {
            osg::MatrixTransform* mNode = nullptr;
            osg::NodePath mPath;
            osg::Matrixf mModelTransform;
        };

        class CollectNamedTransforms : public osg::NodeVisitor
        {
        public:
            CollectNamedTransforms()
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
            {
            }

            void apply(osg::MatrixTransform& node) override
            {
                if (!node.getName().empty())
                {
                    const std::size_t index = mNodes.size();
                    mByName[Misc::StringUtils::lowerCase(node.getName())].push_back(index);
                    mNodes.push_back({ &node, getNodePath(), osg::computeLocalToWorld(getNodePath()) });
                }
                traverse(node);
            }

            std::vector<NodeRecord> mNodes;
            std::unordered_map<std::string, std::vector<std::size_t>> mByName;
        };

        void addIssue(SkeletonSnapshotResult& result, std::string path, std::string message,
            std::optional<RagdollCore::ValidationCode> code = std::nullopt)
        {
            result.mIssues.push_back({ std::move(path), std::move(message), code });
        }

        std::vector<std::string> candidateNames(
            const RagdollCore::RagdollProfile& profile, std::string_view canonical)
        {
            std::vector<std::string> result{ std::string(canonical) };
            const std::string lowerCanonical = Misc::StringUtils::lowerCase(canonical);
            for (const RagdollCore::BoneAliases& aliases : profile.mBoneAliases)
            {
                if (Misc::StringUtils::lowerCase(aliases.mCanonical) != lowerCanonical)
                    continue;
                result.insert(result.end(), aliases.mAliases.begin(), aliases.mAliases.end());
            }
            return result;
        }

        RagdollCore::Transform toCoreTransform(const osg::Matrixf& matrix)
        {
            const osg::Vec3f translation = matrix.getTrans();
            const osg::Quat rotation = matrix.getRotate();
            return { JPH::Vec3(translation.x(), translation.y(), translation.z()),
                JPH::Quat(static_cast<float>(rotation.x()), static_cast<float>(rotation.y()),
                    static_cast<float>(rotation.z()), static_cast<float>(rotation.w())) };
        }

        bool isFinite(const RagdollCore::Transform& transform)
        {
            const JPH::Vec3 translation = transform.mTranslation;
            const JPH::Quat rotation = transform.mRotation;
            return std::isfinite(translation.GetX()) && std::isfinite(translation.GetY())
                && std::isfinite(translation.GetZ()) && std::isfinite(rotation.GetX()) && std::isfinite(rotation.GetY())
                && std::isfinite(rotation.GetZ()) && std::isfinite(rotation.GetW()) && rotation.IsNormalized(1e-3f);
        }
    }

    SkeletonPoseBinding::SkeletonPoseBinding(std::unique_ptr<Impl> impl)
        : mImpl(std::move(impl))
    {
    }

    SkeletonPoseBinding::~SkeletonPoseBinding() = default;
    SkeletonPoseBinding::SkeletonPoseBinding(SkeletonPoseBinding&&) noexcept = default;
    SkeletonPoseBinding& SkeletonPoseBinding::operator=(SkeletonPoseBinding&&) noexcept = default;

    bool SkeletonPoseBinding::applyPose(std::span<const RagdollCore::Transform> pose)
    {
        if (mImpl == nullptr || !mImpl->mSkeleton.valid())
            return false;
        std::scoped_lock lock(mImpl->mState->mMutex);
        if (pose.size() != mImpl->mState->mNodes.size())
            return false;
        for (std::size_t i = 0; i < pose.size(); ++i)
        {
            if (!mImpl->mState->mNodes[i].mNode.valid() || !isFinite(pose[i]))
                return false;
        }
        if (mImpl->mState->mAnimationPose.empty())
            mImpl->mState->capturePose(mImpl->mState->mAnimationPose);
        mImpl->mState->mPose.assign(pose.begin(), pose.end());
        if ((!(mImpl->mState->mAnimationShare >= 1.0f) || !mImpl->mState->mBodyPostRotations.empty())
            && !mImpl->mState->applyDrawnPose())
            return false;
        if (!mImpl->mCallback.valid())
        {
            mImpl->mCallback = new SkeletonPoseBinding::Impl::ApplyPoseCallback(mImpl->mState);
            mImpl->mSkeleton->addUpdateCallback(mImpl->mCallback);
        }
        return true;
    }

    bool SkeletonPoseBinding::capturePose(std::vector<RagdollCore::Transform>& pose) const
    {
        if (mImpl == nullptr || !mImpl->mSkeleton.valid())
            return false;
        std::scoped_lock lock(mImpl->mState->mMutex);
        return mImpl->mState->capturePose(pose);
    }

    bool SkeletonPoseBinding::captureEvaluatedPose(std::vector<RagdollCore::Transform>& pose) const
    {
        if (mImpl == nullptr || !mImpl->mSkeleton.valid())
            return false;
        std::scoped_lock lock(mImpl->mState->mMutex);
        return mImpl->mState->capturePose(pose, false);
    }

    void SkeletonPoseBinding::setAnimationShare(float share)
    {
        if (mImpl == nullptr)
            return;
        std::scoped_lock lock(mImpl->mState->mMutex);
        mImpl->mState->mAnimationShare = share;
    }

    void SkeletonPoseBinding::setBodyAnimationShares(std::span<const float> shares)
    {
        if (mImpl == nullptr)
            return;
        std::scoped_lock lock(mImpl->mState->mMutex);
        if (shares.empty())
            mImpl->mState->mBodyAnimationShares.clear();
        else
            mImpl->mState->mBodyAnimationShares.assign(shares.begin(), shares.end());
    }

    void SkeletonPoseBinding::setBodyPostRotations(std::span<const JPH::Quat> rotations)
    {
        if (mImpl == nullptr)
            return;
        std::scoped_lock lock(mImpl->mState->mMutex);
        if (rotations.empty())
            mImpl->mState->mBodyPostRotations.clear();
        else
            mImpl->mState->mBodyPostRotations.assign(rotations.begin(), rotations.end());
    }

    bool SkeletonPoseBinding::captureAnimationPose(std::vector<RagdollCore::Transform>& pose) const
    {
        if (mImpl == nullptr || !mImpl->mSkeleton.valid())
            return false;
        std::scoped_lock lock(mImpl->mState->mMutex);
        if (mImpl->mState->mAnimationPose.size() != mImpl->mState->mNodes.size())
            return false;
        pose = mImpl->mState->mAnimationPose;
        return true;
    }

    bool SkeletonPoseBinding::sampleAnimationPose(const SceneUtil::KeyframeHolder& source, float time,
        std::vector<RagdollCore::Transform>& pose, std::string_view accumulationBone, JPH::Vec3 accumulationAxes) const
    {
        if (!mImpl || !mImpl->mSkeleton.valid() || !std::isfinite(time)
            || !std::isfinite(accumulationAxes.GetX()) || !std::isfinite(accumulationAxes.GetY())
            || !std::isfinite(accumulationAxes.GetZ()))
            return false;
        const auto accumulationName = Misc::StringUtils::lowerCase(accumulationBone);
        bool accumulationFound = accumulationName.empty();
        struct SampleTime final : SceneUtil::ControllerSource
        {
            float mTime;
            explicit SampleTime(float time) : mTime(time) {}
            float getValue(osg::NodeVisitor*) override { return mTime; }
        };
        const auto clock = std::make_shared<SampleTime>(time);
        std::unordered_map<std::string, const SceneUtil::KeyframeController*> controllers;
        for (const auto& [name, controller] : source.mKeyframeControllers)
            if (!controller || !controllers.emplace(Misc::StringUtils::lowerCase(name), controller.get()).second)
                return false;
        std::scoped_lock lock(mImpl->mState->mMutex);
        std::unordered_map<const osg::Node*, osg::ref_ptr<osg::MatrixTransform>> sampledNodes;
        std::vector<RagdollCore::Transform> sampled;
        for (const auto& bound : mImpl->mState->mNodes)
        {
            osg::NodePath path;
            if (!bound.makeNodePath(path))
                return false;
            for (auto*& node : path)
            {
                const auto base = mImpl->mState->mSamplingBase.find(node);
                if (base == mImpl->mState->mSamplingBase.end())
                {
                    if (node->asTransform())
                        return false;
                    continue;
                }
                auto [it, inserted] = sampledNodes.try_emplace(node);
                if (inserted)
                {
                    // Build a transform with no children, parents or callbacks.
                    // Cloning a Group would temporarily attach shared children
                    // to the clone and thereby mutate the original graph.
                    auto& isolated = it->second;
                    isolated = copyTransformOnly(*base->second);
                    const auto found = controllers.find(Misc::StringUtils::lowerCase(base->second->getName()));
                    if (found != controllers.end())
                    {
                        auto controller = osg::ref_ptr<SceneUtil::KeyframeController>(
                            osg::clone(found->second, osg::CopyOp::SHALLOW_COPY));
                        if (!controller)
                            return false;
                        controller->setSource(clock);
                        const auto transform = controller->getCurrentTransformation(nullptr);
                        if (auto* nif = dynamic_cast<NifOsg::MatrixTransform*>(isolated.get()))
                        {
                            if (transform.mRotation) nif->setRotation(*transform.mRotation);
                            if (transform.mTranslation) nif->setTranslation(*transform.mTranslation);
                            if (transform.mScale) nif->setScale(*transform.mScale);
                        }
                        else
                        {
                            const auto& baseMatrix = base->second->getMatrix();
                            const auto scale = transform.mScale ? osg::Vec3f(*transform.mScale, *transform.mScale,
                                *transform.mScale) : osg::Vec3f(baseMatrix.getScale());
                            osg::Matrixf local = osg::Matrixf::scale(scale)
                                * osg::Matrixf::rotate(transform.mRotation.value_or(baseMatrix.getRotate()));
                            local.setTrans(transform.mTranslation.value_or(baseMatrix.getTrans()));
                            isolated->setMatrix(local);
                        }
                    }
                    if (!accumulationName.empty()
                        && Misc::StringUtils::lowerCase(base->second->getName()) == accumulationName)
                    {
                        // Match Animation's ResetAccumRootCallback: remove
                        // accumulated local translation before parent transforms.
                        accumulationFound = true;
                        auto matrix = isolated->getMatrix();
                        auto translation = matrix.getTrans();
                        if (accumulationAxes.GetX() != 0) translation.x() = 0;
                        if (accumulationAxes.GetY() != 0) translation.y() = 0;
                        if (accumulationAxes.GetZ() != 0) translation.z() = 0;
                        if (auto* nif = dynamic_cast<NifOsg::MatrixTransform*>(isolated.get()))
                            nif->setTranslation(translation);
                        else
                        {
                            matrix.setTrans(translation);
                            isolated->setMatrix(matrix);
                        }
                    }
                }
                node = it->second.get();
            }
            sampled.push_back(toCoreTransform(osg::computeLocalToWorld(path)));
            if (!isFinite(sampled.back()))
                return false;
        }
        if (!accumulationFound)
            return false;
        pose = std::move(sampled);
        return true;
    }

    AnimationCycleSample SkeletonPoseBinding::sampleAnimationCycle(const SceneUtil::KeyframeHolder& source,
        std::string_view group, std::string_view accumulationBone, JPH::Vec3 accumulationAxes,
        std::size_t sampleCount) const
    {
        AnimationCycleSample result;
        if (sampleCount < 2 || sampleCount > 4096 || group.empty() || accumulationBone.empty())
        {
            result.mError = "Invalid cycle sample count, group or accumulation bone";
            return result;
        }
        const std::string prefix = std::string(group) + ": ";
        std::optional<float> start, stop, loopStart, loopStop;
        for (const auto& [time, key] : source.mTextKeys)
        {
            if (key == prefix + "start") start = time;
            else if (key == prefix + "stop") stop = time;
            else if (key == prefix + "loop start") loopStart = time;
            else if (key == prefix + "loop stop") loopStop = time;
        }
        start = loopStart ? loopStart : start;
        stop = loopStop ? loopStop : stop;
        if (!start || !stop || !std::isfinite(*start) || !std::isfinite(*stop) || *stop <= *start)
        {
            result.mError = "Animation source has no finite complete cycle interval";
            return result;
        }
        result.mStartTime = *start;
        result.mEndTime = *stop;
        for (std::size_t i = 0; i <= sampleCount; ++i)
        {
            const float time = i == sampleCount ? *stop
                : *start + (*stop - *start) * (static_cast<float>(i) / static_cast<float>(sampleCount));
            std::vector<RagdollCore::Transform> pose;
            if (!sampleAnimationPose(source, time, pose, accumulationBone, accumulationAxes))
            {
                result.mError = "Animation source returned invalid transforms";
                result.mFrames.clear();
                return result;
            }
            if (i != sampleCount)
                result.mFrames.push_back(std::move(pose));
            else
                for (std::size_t body = 0; body < pose.size(); ++body)
                {
                    const auto& first = result.mFrames.front()[body];
                    result.mMaximumSeamTranslation = std::max(result.mMaximumSeamTranslation,
                        (pose[body].mTranslation - first.mTranslation).Length());
                    result.mMinimumSeamRotationDot = std::min(result.mMinimumSeamRotationDot,
                        std::abs(pose[body].mRotation.Dot(first.mRotation)));
                }
        }
        if (result.mMaximumSeamTranslation >= 0.05f || result.mMinimumSeamRotationDot <= 0.99999f)
        {
            result.mError = "Animation cycle seam exceeds the existing translation/rotation bounds";
            result.mFrames.clear();
        }
        return result;
    }

    SkeletonSnapshotResult snapshotSkeleton(
        const RagdollCore::RagdollProfile& profile, SceneUtil::Skeleton& skeleton)
    {
        SkeletonSnapshotResult result;
        CollectNamedTransforms collector;
        skeleton.accept(collector);

        std::vector<const NodeRecord*> resolved(profile.mBodies.size(), nullptr);
        std::unordered_map<const osg::Node*, std::size_t> nodeToBody;
        for (std::size_t bodyIndex = 0; bodyIndex < profile.mBodies.size(); ++bodyIndex)
        {
            const RagdollCore::BodyProfile& body = profile.mBodies[bodyIndex];
            const std::string path = "profile.bodies[" + std::to_string(bodyIndex) + "].bone";
            std::unordered_set<std::size_t> matches;
            for (const std::string& candidate : candidateNames(profile, body.mBone))
            {
                const auto found = collector.mByName.find(Misc::StringUtils::lowerCase(candidate));
                if (found != collector.mByName.end())
                    matches.insert(found->second.begin(), found->second.end());
            }

            if (matches.empty())
            {
                addIssue(result, path, "No skeleton node matches bone '" + body.mBone + "' or its aliases.");
                continue;
            }
            std::size_t resolvedIndex = *matches.begin();
            if (matches.size() != 1)
            {
                // Assembled actors can contain a skin/attachment transform named
                // "head" or "neck" below the corresponding Bip01 rig bone.
                // Prefer the unique shallowest match, which is the transform the
                // skeleton itself uses; equally shallow duplicates remain unsafe.
                std::size_t shallowestDepth = collector.mNodes[resolvedIndex].mPath.size();
                bool shallowestIsAmbiguous = false;
                for (const std::size_t match : matches)
                {
                    const std::size_t depth = collector.mNodes[match].mPath.size();
                    if (depth < shallowestDepth)
                    {
                        resolvedIndex = match;
                        shallowestDepth = depth;
                        shallowestIsAmbiguous = false;
                    }
                    else if (match != resolvedIndex && depth == shallowestDepth)
                        shallowestIsAmbiguous = true;
                }
                if (shallowestIsAmbiguous)
                {
                    addIssue(result, path,
                        "Bone '" + body.mBone + "' resolves to multiple skeleton nodes; the binding is ambiguous.");
                    continue;
                }
            }

            const NodeRecord& record = collector.mNodes[resolvedIndex];
            const auto [existing, inserted] = nodeToBody.emplace(record.mNode, bodyIndex);
            if (!inserted)
            {
                addIssue(result, path, "The resolved skeleton node is already bound to body index "
                        + std::to_string(existing->second) + ".");
                continue;
            }
            resolved[bodyIndex] = &record;
        }

        if (!result.mIssues.empty())
            return result;

        RagdollCore::SkeletonDescriptor snapshot;
        snapshot.mId = skeleton.getName().empty() ? profile.mId + ":skeleton" : skeleton.getName();
        snapshot.mBones.reserve(resolved.size());
        for (std::size_t bodyIndex = 0; bodyIndex < resolved.size(); ++bodyIndex)
        {
            const NodeRecord& record = *resolved[bodyIndex];
            int parent = -1;
            for (auto it = record.mPath.rbegin() + 1; it != record.mPath.rend(); ++it)
            {
                const auto found = nodeToBody.find(*it);
                if (found != nodeToBody.end())
                {
                    parent = static_cast<int>(found->second);
                    break;
                }
            }
            snapshot.mBones.push_back(
                { profile.mBodies[bodyIndex].mBone, parent, toCoreTransform(record.mModelTransform) });
        }

        // ENV-GATED (default off, 2026-09-11, strafe-native-input): the
        // snapshot is the pose the actor happens to be animated in when the
        // ragdoll is created. For a standing NPC that is the idle clip,
        // whose stance is staggered (right foot 4.8 units farther out and
        // 4.5 ahead in the captured strafe fall). The builder derives the
        // hip/knee/ankle constraint frames from these transforms, so the
        // walker's joint zero is that staggered stance; on the captured
        // body the authored right strafe falls (step 176-228) and the left
        // passes, exactly the native pattern, and mirror-averaging the two
        // legs passes both. OPENMW_RAGDOLL_SYMMETRIC_LEGS=1 replaces each
        // left_/right_ leg bone pair by the mirror average of the two
        // (x -> -x, quaternion (x,-y,-z,w)) so the creation skeleton is
        // laterally symmetric whatever clip is playing.
        // Default ON since 2026-09-11 (stage 1 accepted by the user with it); OPENMW_RAGDOLL_SYMMETRIC_LEGS=0 restores the raw snapshot.
        //
        // Not on the kinematic-root route (2026-09-18). The average moves
        // each leg bone origin toward its mirror twin while the rotations stay
        // raw, so the rigid thigh and calf meshes no longer end where the next
        // bone is drawn. On the idle clip that is a couple of units; on a body
        // created in a weapon stance or mid-stride the feet are 20 and more
        // units apart fore-aft and the knees and ankles visibly come apart,
        // for the life of the ragdoll, because the joint anchors are built
        // from the same averaged positions. The dynamic walker needed the
        // symmetric joint zero to balance; a held root follows the live
        // animation and does not, and a death ragdoll never did.
        // OPENMW_RAGDOLL_SYMMETRIC_LEGS=1 still forces it for A/B runs.
        static const auto symmetricLegsOverride_tuned = RagdollCore::tuned<int>([] {
            const char* t = RagdollCore::tuningText("OPENMW_RAGDOLL_SYMMETRIC_LEGS");
            return t ? (std::atoi(t) == 0 ? 0 : 1) : -1;
        });
        static const auto& symmetricLegsOverride = symmetricLegsOverride_tuned.get();
        const bool symmetricLegs = symmetricLegsOverride >= 0
            ? symmetricLegsOverride == 1
            : profile.mActiveController.mLocomotionRoute != RagdollCore::LocomotionRoute::KinematicRoot;
        if (symmetricLegs)
        {
            const auto find = [&](const std::string& name) -> RagdollCore::SkeletonBone* {
                for (RagdollCore::SkeletonBone& bone : snapshot.mBones)
                    if (Misc::StringUtils::lowerCase(bone.mName) == name)
                        return &bone;
                return nullptr;
            };
            for (const char* part : { "thigh", "calf", "foot" })
            {
                RagdollCore::SkeletonBone* left = find(std::string("left_") + part);
                RagdollCore::SkeletonBone* right = find(std::string("right_") + part);
                if (!left || !right)
                    continue;
                SkeletonPoseBinding::Impl::mirrorAveragePair(left->mModelTransform, right->mModelTransform);
            }
        }
        result.mSkeleton = std::move(snapshot);
        const RagdollCore::ValidationResult validation = RagdollCore::validateProfile(profile, *result.mSkeleton);
        for (const RagdollCore::ValidationIssue& issue : validation.mIssues)
            addIssue(result, issue.mPath, issue.mMessage, issue.mCode);
        if (!result.mIssues.empty())
            return result;

        auto binding = std::make_unique<SkeletonPoseBinding::Impl>();
        binding->mState->mSkeleton = &skeleton;
        binding->mState->mNodes.reserve(resolved.size());
        binding->mState->mParents.reserve(resolved.size());
        for (std::size_t bodyIndex = 0; bodyIndex < resolved.size(); ++bodyIndex)
        {
            const NodeRecord* record = resolved[bodyIndex];
            for (const auto* node : record->mPath)
                if (const auto* matrix = dynamic_cast<const osg::MatrixTransform*>(node))
                    if (!binding->mState->mSamplingBase.contains(node))
                        binding->mState->mSamplingBase.emplace(node, copyTransformOnly(*matrix));
            osg::NodePath parentPath = record->mPath;
            parentPath.pop_back();
            SkeletonPoseBinding::Impl::BoundNode bound;
            bound.mNode = record->mNode;
            bound.mParentPath.reserve(parentPath.size());
            for (osg::Node* parent : parentPath)
                bound.mParentPath.emplace_back(parent);
            binding->mState->mNodes.push_back(std::move(bound));
            binding->mState->mParents.push_back(result.mSkeleton->mBones[bodyIndex].mParent);
        }
        if (symmetricLegs)
        {
            // The creation legs are symmetric now; the targets sampled from
            // the animated skeleton must be too, or the walker's base pose
            // (taken from the targets) disagrees with its joint zero. The
            // captured strafe fall with symmetric creation legs alone ran
            // away sideways (replay probe OPENMW_RAGDOLL_REPLAY_SYMMETRIC_
            // TARGETS: no fall once the targets were symmetrized as well).
            for (const char* part : { "thigh", "calf", "foot" })
            {
                std::optional<std::size_t> left, right;
                for (std::size_t bodyIndex = 0; bodyIndex < profile.mBodies.size(); ++bodyIndex)
                {
                    const std::string bone = Misc::StringUtils::lowerCase(profile.mBodies[bodyIndex].mBone);
                    if (bone == std::string("left_") + part)
                        left = bodyIndex;
                    if (bone == std::string("right_") + part)
                        right = bodyIndex;
                }
                if (left && right)
                    binding->mState->mMirrorPairs.emplace_back(*left, *right);
            }
        }
        binding->mSkeleton = &skeleton;
        result.mPoseBinding = std::unique_ptr<SkeletonPoseBinding>(new SkeletonPoseBinding(std::move(binding)));
        return result;
    }

    GenericCreatureRagdollResult buildGenericCreatureRagdoll(const RagdollCore::RagdollProfile& templateProfile,
        SceneUtil::Skeleton& skeleton, std::string_view creatureId, float boundingRadius, float halfHeight)
    {
        GenericCreatureRagdollResult out;
        CollectNamedTransforms collector;
        skeleton.accept(collector);

        if (collector.mNodes.empty())
        {
            addIssue(out.mSnapshot, "creature.skeleton", "Creature skeleton has no named transform nodes.");
            return out;
        }

        const auto isIgnoredHelperNode = [](const std::string& lowerName) -> bool {
            if (lowerName.empty())
                return true;
            static constexpr std::string_view kSkip[] = {
                "scene root", "bounding box", "collision", "attach", "emitter", "particle", "light", "camera",
                "shadow", "weapon", "shield", "quiver", "arrow", "effect", "magic", "fx", "sound", "tri ",
                "rootcollision", "nonaccum",
            };
            for (const std::string_view token : kSkip)
                if (lowerName.find(token) != std::string::npos)
                    return true;
            return false;
        };

        // Filter valid finite transform candidates and map node pointers -> candidate index.
        std::vector<std::size_t> validIndices;
        std::unordered_map<const osg::Node*, std::size_t> ptrToCand;
        validIndices.reserve(collector.mNodes.size());
        for (std::size_t i = 0; i < collector.mNodes.size(); ++i)
        {
            const NodeRecord& rec = collector.mNodes[i];
            if (!rec.mNode)
                continue;
            const RagdollCore::Transform tr = toCoreTransform(rec.mModelTransform);
            if (!isFinite(tr))
                continue;
            const std::string lower = Misc::StringUtils::lowerCase(rec.mNode->getName());
            if (isIgnoredHelperNode(lower))
                continue;
            ptrToCand.emplace(rec.mNode, validIndices.size());
            validIndices.push_back(i);
        }

        if (validIndices.empty())
        {
            addIssue(out.mSnapshot, "creature.skeleton", "No usable skeletal bone nodes found in creature NIF.");
            return out;
        }

        const std::size_t nCand = validIndices.size();
        std::vector<int> candParent(nCand, -1);
        std::vector<std::vector<std::size_t>> candChildren(nCand);
        std::vector<RagdollCore::Transform> candTransforms(nCand);
        for (std::size_t ci = 0; ci < nCand; ++ci)
        {
            const NodeRecord& rec = collector.mNodes[validIndices[ci]];
            candTransforms[ci] = toCoreTransform(rec.mModelTransform);
            for (auto it = rec.mPath.rbegin() + 1; it != rec.mPath.rend(); ++it)
            {
                const auto found = ptrToCand.find(*it);
                if (found != ptrToCand.end())
                {
                    candParent[ci] = static_cast<int>(found->second);
                    candChildren[found->second].push_back(ci);
                    break;
                }
            }
        }

        // Count descendants per candidate so we pick the main skeletal root rather than an orphan prop bone.
        std::vector<std::size_t> subtreeSize(nCand, 1);
        for (std::size_t ci = nCand; ci-- > 0;)
        {
            if (candParent[ci] >= 0)
                subtreeSize[static_cast<std::size_t>(candParent[ci])] += subtreeSize[ci];
        }

        const auto rootPriority = [](const std::string& lowerName) -> int {
            if (lowerName.find("pelvis") != std::string::npos)
                return 6;
            if (lowerName.find("root bone") != std::string::npos || lowerName == "root")
                return 5;
            if (lowerName.find("body") != std::string::npos || lowerName.find("torso") != std::string::npos)
                return 4;
            if (lowerName.find("spine") != std::string::npos || lowerName.find("chest") != std::string::npos
                || lowerName.find("abdomen") != std::string::npos)
                return 3;
            if (lowerName.find("bip01") != std::string::npos)
                return 2;
            return 1;
        };

        std::size_t rootCand = 0;
        int bestScore = -1;
        for (std::size_t ci = 0; ci < nCand; ++ci)
        {
            if (candParent[ci] >= 0)
                continue;
            const std::string lower = Misc::StringUtils::lowerCase(collector.mNodes[validIndices[ci]].mNode->getName());
            const int score = static_cast<int>(subtreeSize[ci]) * 10 + rootPriority(lower);
            if (score > bestScore)
            {
                bestScore = score;
                rootCand = ci;
            }
        }

        // Descend through degenerate single-child wrapper bones that sit at the exact same position as their child.
        while (candChildren[rootCand].size() == 1)
        {
            const std::size_t onlyChild = candChildren[rootCand][0];
            const JPH::Vec3 diff = candTransforms[onlyChild].mTranslation - candTransforms[rootCand].mTranslation;
            if (diff.LengthSq() < 1.0f && subtreeSize[onlyChild] >= 1)
                rootCand = onlyChild;
            else
                break;
        }

        const float safeRadius = std::clamp(std::isfinite(boundingRadius) ? boundingRadius : 24.0f, 6.0f, 80.0f);
        const float safeHalfH = std::clamp(std::isfinite(halfHeight) ? halfHeight : 24.0f, 6.0f, 80.0f);
        const float minSpacing = std::clamp(safeRadius * 0.14f, 2.5f, 9.0f);
        constexpr std::size_t kMaxCreatureBodies = 16;

        // BFS from rootCand, keeping well-spaced structural bones so parent always precedes child.
        struct SelectedBone
        {
            std::size_t mCandIndex = 0;
            int mSelectedParent = -1;
        };
        std::vector<SelectedBone> selected;
        selected.reserve(kMaxCreatureBodies);
        selected.push_back({ rootCand, -1 });

        struct QueueEntry
        {
            std::size_t mCand = 0;
            int mNearestSelectedAncestor = 0;
        };
        std::vector<QueueEntry> queue;
        for (const std::size_t child : candChildren[rootCand])
            queue.push_back({ child, 0 });

        for (std::size_t q = 0; q < queue.size() && selected.size() < kMaxCreatureBodies; ++q)
        {
            const std::size_t ci = queue[q].mCand;
            const int ancSel = queue[q].mNearestSelectedAncestor;
            const JPH::Vec3 ancPos = candTransforms[selected[static_cast<std::size_t>(ancSel)].mCandIndex].mTranslation;
            const JPH::Vec3 myPos = candTransforms[ci].mTranslation;
            const float dist = (myPos - ancPos).Length();

            int nextAncestor = ancSel;
            if (dist >= minSpacing)
            {
                // Avoid duplicate coincident bones already selected under the same parent
                bool tooCloseToSibling = false;
                for (std::size_t s = 0; s < selected.size(); ++s)
                {
                    if ((candTransforms[selected[s].mCandIndex].mTranslation - myPos).Length() < minSpacing * 0.65f)
                    {
                        tooCloseToSibling = true;
                        break;
                    }
                }
                if (!tooCloseToSibling)
                {
                    nextAncestor = static_cast<int>(selected.size());
                    selected.push_back({ ci, ancSel });
                }
            }
            for (const std::size_t child : candChildren[ci])
                queue.push_back({ child, nextAncestor });
        }

        // Build RagdollProfile + SkeletonDescriptor + SkeletonPoseBinding from selected bones.
        auto generated = std::make_unique<RagdollCore::RagdollProfile>();
        generated->mSchemaVersion = RagdollCore::CurrentProfileSchemaVersion;
        generated->mId = std::string("generic_creature_") + std::string(creatureId);
        generated->mImpactResponse = templateProfile.mImpactResponse;
        generated->mMotionTransfer = templateProfile.mMotionTransfer;
        generated->mPoseTransition = templateProfile.mPoseTransition;
        generated->mActiveController = templateProfile.mActiveController;

        const std::size_t bodyCount = selected.size();
        std::vector<std::optional<std::size_t>> primaryChild(bodyCount, std::nullopt);
        for (std::size_t i = 1; i < bodyCount; ++i)
        {
            const std::size_t p = static_cast<std::size_t>(selected[i].mSelectedParent);
            if (!primaryChild[p])
                primaryChild[p] = i;
        }

        // Compute well-conditioned mass fractions: give the main root torso/bell
        // ~50%+ of total mass and taper multi-link appendage chains (e.g. Netch
        // tentacles, tails) by depth so Jolt's constraint solver never suffers
        // light-root / heavy-tip stretching or Gauss-Seidel explosion.
        std::vector<int> chainDepth(bodyCount, 0);
        for (std::size_t i = 1; i < bodyCount; ++i)
        {
            const int p = selected[i].mSelectedParent;
            chainDepth[i] = (p >= 0 && static_cast<std::size_t>(p) < i) ? (chainDepth[static_cast<std::size_t>(p)] + 1) : 1;
        }
        std::vector<float> weights(bodyCount, 1.0f);
        float weightSum = 0.0f;
        for (std::size_t i = 0; i < bodyCount; ++i)
        {
            if (i == 0)
                weights[i] = 9.0f;
            else
            {
                const float depthDecay = std::pow(0.56f, static_cast<float>(std::max(0, chainDepth[i] - 1)));
                weights[i] = std::max(0.14f, (primaryChild[i].has_value() ? 0.95f : 0.45f) * depthDecay);
            }
            weightSum += weights[i];
        }
        float normalizedSum = 0.0f;
        for (std::size_t i = 1; i < bodyCount; ++i)
        {
            weights[i] /= weightSum;
            normalizedSum += weights[i];
        }
        weights[0] = std::max(0.10f, 1.0f - normalizedSum);

        const float rootR = std::clamp(safeRadius * 0.44f, 4.0f, 24.0f);
        const float rootZ = std::clamp(safeHalfH * 0.34f, 3.5f, 18.0f);

        RagdollCore::SkeletonDescriptor snapshot;
        snapshot.mId = skeleton.getName().empty() ? generated->mId + ":skeleton" : skeleton.getName();
        snapshot.mBones.reserve(bodyCount);
        generated->mBodies.reserve(bodyCount);

        for (std::size_t i = 0; i < bodyCount; ++i)
        {
            const std::string bodyName = "body_" + std::to_string(i);
            const std::size_t ci = selected[i].mCandIndex;
            const int parentSel = selected[i].mSelectedParent;

            snapshot.mBones.push_back({ bodyName, parentSel, candTransforms[ci] });

            RagdollCore::BodyProfile body;
            body.mName = bodyName;
            body.mBone = bodyName;
            if (parentSel >= 0)
                body.mParentBody = "body_" + std::to_string(parentSel);
            body.mMassFraction = weights[i];
            body.mSelfCollisionGroup = 10; // disable internal self-collisions on arbitrary creature NIFs
            body.mMaterial.mFriction = 0.88f;
            body.mMaterial.mRestitution = 0.0f;
            body.mMaterial.mLinearDamping = i == 0 ? 0.35f : 0.65f;
            body.mMaterial.mAngularDamping = i == 0 ? 0.55f : 0.95f;

            if (i == 0)
            {
                body.mShape.mType = RagdollCore::ShapeType::Box;
                body.mShape.mHalfExtents = JPH::Vec3(rootR, rootR, rootZ);
            }
            else if (primaryChild[i].has_value())
            {
                const std::size_t childIdx = *primaryChild[i];
                const float span = (candTransforms[selected[childIdx].mCandIndex].mTranslation
                    - candTransforms[ci].mTranslation).Length();
                const float capR = std::clamp(span * 0.26f, 2.0f, std::max(2.5f, rootR * 0.72f));
                body.mShape.mType = RagdollCore::ShapeType::Capsule;
                body.mShape.mRadius = capR;
                body.mShape.mHalfHeight = std::max(0.5f, span * 0.5f - capR);
                body.mShape.mFitToBone = "body_" + std::to_string(childIdx);
            }
            else
            {
                const float parentDist = parentSel >= 0
                    ? (candTransforms[ci].mTranslation
                        - candTransforms[selected[static_cast<std::size_t>(parentSel)].mCandIndex].mTranslation)
                          .Length()
                    : rootR;
                body.mShape.mType = RagdollCore::ShapeType::Sphere;
                body.mShape.mRadius = std::clamp(parentDist * 0.25f, 2.0f, std::max(2.5f, rootR * 0.65f));
            }

            if (parentSel >= 0)
            {
                RagdollCore::ConstraintProfile c;
                c.mType = RagdollCore::ConstraintType::SwingTwist;
                c.mDeriveFrameFromSkeleton = true;
                c.mNormalHalfConeAngle = 0.46f;
                c.mPlaneHalfConeAngle = 0.46f;
                c.mTwistMinAngle = -0.22f;
                c.mTwistMaxAngle = 0.22f;
                c.mMaxFrictionTorque = 280.0f;
                c.mMotor.mFrequency = 0.0f;
                c.mMotor.mDamping = 0.0f;
                c.mMotor.mMaximumTorque = 0.0f;
                body.mConstraint = c;
            }
            generated->mBodies.push_back(std::move(body));
        }

        generated->mLandmarks.mPelvis = "body_0";

        const RagdollCore::ValidationResult validation = RagdollCore::validateProfile(*generated, snapshot);
        for (const RagdollCore::ValidationIssue& issue : validation.mIssues)
            addIssue(out.mSnapshot, issue.mPath, issue.mMessage, issue.mCode);
        if (!out.mSnapshot.mIssues.empty())
            return out;

        auto binding = std::make_unique<SkeletonPoseBinding::Impl>();
        binding->mState->mSkeleton = &skeleton;
        binding->mState->mNodes.reserve(bodyCount);
        binding->mState->mParents.reserve(bodyCount);
        for (const SelectedBone& sel : selected)
        {
            const NodeRecord& record = collector.mNodes[validIndices[sel.mCandIndex]];
            for (const auto* node : record.mPath)
                if (const auto* matrix = dynamic_cast<const osg::MatrixTransform*>(node))
                    if (!binding->mState->mSamplingBase.contains(node))
                        binding->mState->mSamplingBase.emplace(node, copyTransformOnly(*matrix));
            osg::NodePath parentPath = record.mPath;
            parentPath.pop_back();
            SkeletonPoseBinding::Impl::BoundNode bound;
            bound.mNode = record.mNode;
            bound.mParentPath.reserve(parentPath.size());
            for (osg::Node* parent : parentPath)
                bound.mParentPath.emplace_back(parent);
            binding->mState->mNodes.push_back(std::move(bound));
            binding->mState->mParents.push_back(sel.mSelectedParent);
        }
        binding->mSkeleton = &skeleton;
        out.mSnapshot.mSkeleton = std::move(snapshot);
        out.mSnapshot.mPoseBinding = std::unique_ptr<SkeletonPoseBinding>(new SkeletonPoseBinding(std::move(binding)));
        out.mProfile = std::move(generated);
        return out;
    }
}
