#ifndef OPENMW_MWRENDER_EFFECTMANAGER_H
#define OPENMW_MWRENDER_EFFECTMANAGER_H

#include <memory>
#include <map>
#include <vector>

#include <osg/Vec3f>

#include <osg/ref_ptr>

#include <components/vfs/pathutil.hpp>

namespace osg
{
    class Group;
    class Vec3f;
    class PositionAttitudeTransform;
    class Geometry;
    class Node;
}

namespace Resource
{
    class ResourceSystem;
}

namespace MWRender
{
    class EffectAnimationTime;

    // Note: effects attached to another object should be managed by MWRender::Animation::addEffect.
    // This class manages "free" effects, i.e. attached to a dedicated scene node in the world.
    class EffectManager
    {
    public:
        EffectManager(osg::ref_ptr<osg::Group> parent, Resource::ResourceSystem* resourceSystem);
        EffectManager(const EffectManager&) = delete;
        ~EffectManager();

        /// Add an effect. When it's finished playing, it will be removed automatically.
        void addEffect(VFS::Path::NormalizedView model, std::string_view textureOverride,
            const osg::Vec3f& worldPosition, float scale, bool isMagicVFX = true, bool useAmbientLight = true,
            std::string_view effectId = {}, bool loop = false);

        void removeEffect(std::string_view effectId);

        /// A burst of bright streaks (metal sparks or subtle tinted magic sparks):
        /// thrown off around normal, falling under gravity.
        void addSparks(const osg::Vec3f& worldPosition, const osg::Vec3f& normal, float strength,
            const osg::Vec3f* tint = nullptr);

        /// TRAIL-01 (user 10-29: "a visible subtle whoosh at the tip of the
        /// weapon so the player knows the range"): this frame's blades, the
        /// last part of each held weapon (base) to its tip, world space. A
        /// faint ribbon trails a blade while its tip moves fast; a blade not
        /// given for a frame fades out. Enchanted blades add a subtle colored
        /// shimmer, trail tint, and delicate drifting magic motes.
        struct WeaponBlade
        {
            const void* mKey = nullptr;
            osg::Vec3f mBase, mTip;
            bool mEnchanted = false;
            osg::Vec3f mEnchantColor{ 1.0f, 1.0f, 1.0f };
        };
        void setWeaponBlades(const std::vector<WeaponBlade>& blades);

        void update(float dt);

        /// Remove all effects
        void clear();

    private:
        struct Effect
        {
            std::string mEffectId;
            float mMaxControllerLength;
            bool mLoop;
            std::shared_ptr<EffectAnimationTime> mAnimTime;
            osg::ref_ptr<osg::PositionAttitudeTransform> mTransform;
        };

        std::vector<Effect> mEffects;

        struct SparkParticle
        {
            osg::Vec3f mPosition;
            osg::Vec3f mVelocity;
            float mAge = 0.0f;
            float mLifetime = 0.25f;
            bool mHasTint = false;
            osg::Vec3f mTint{ 1.0f, 1.0f, 1.0f };
            float mGravityScale = 1.0f;
            float mStreakSeconds = 0.035f;
        };
        static constexpr std::size_t sMaxSparks = 512;
        std::vector<SparkParticle> mSparkParticles;
        osg::ref_ptr<osg::Node> mSparkNode;
        osg::ref_ptr<osg::Geometry> mSparkGeometry;
        bool mSparkPoolDirty = false;
        void ensureSparkPool();
        void addMagicMote(const osg::Vec3f& worldPosition, const osg::Vec3f& tint, float speedScale);
        void updateSparks(float dt);

        struct TrailSample
        {
            osg::Vec3f mBase, mTip;
            float mAge = 0.0f;
            float mStrength = 0.0f; // 0..1 by the tip's speed when it was taken
        };
        struct WeaponTrail
        {
            osg::ref_ptr<osg::Node> mNode;
            osg::ref_ptr<osg::Geometry> mGeometry;
            std::vector<TrailSample> mSamples; // newest first
            bool mSeen = false;
            bool mEnchanted = false;
            bool mLastEmpty = true;
            osg::Vec3f mEnchantColor{ 1.0f, 1.0f, 1.0f };
            float mMoteAccum = 0.0f;
            float mPulsePhase = 0.0f;
        };
        std::map<const void*, WeaponTrail> mTrails;
        std::vector<WeaponBlade> mPendingBlades;
        void updateTrails(float dt);

        osg::ref_ptr<osg::Group> mParentNode;
        Resource::ResourceSystem* mResourceSystem;
    };

}

#endif
