#include "effectmanager.hpp"

#include <osg/BlendFunc>
#include <osg/Depth>
#include <osg/Geode>
#include <osg/Geometry>
#include <osg/LineWidth>
#include <osg/PositionAttitudeTransform>

#include <components/misc/rng.hpp>
#include <ragdollcore/tuning.hpp>
#include <components/sceneutil/depth.hpp>
#include <components/sceneutil/material.hpp>

#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>

#include <components/sceneutil/controller.hpp>

#include "animation.hpp"
#include "util.hpp"
#include "vismask.hpp"

#include <algorithm>

namespace MWRender
{

    EffectManager::EffectManager(osg::ref_ptr<osg::Group> parent, Resource::ResourceSystem* resourceSystem)
        : mParentNode(std::move(parent))
        , mResourceSystem(resourceSystem)
    {
    }

    EffectManager::~EffectManager()
    {
        clear();
    }

    void EffectManager::addEffect(VFS::Path::NormalizedView model, std::string_view textureOverride,
        const osg::Vec3f& worldPosition, float scale, bool isMagicVFX, bool useAmbientLight, std::string_view effectId,
        bool loop)
    {
        osg::ref_ptr<osg::Node> node = mResourceSystem->getSceneManager()->getInstance(model);

        node->setNodeMask(Mask_Effect);

        Effect effect;
        effect.mAnimTime = std::make_shared<EffectAnimationTime>();
        effect.mLoop = loop;
        effect.mEffectId = effectId;

        SceneUtil::FindMaxControllerLengthVisitor findMaxLengthVisitor;
        node->accept(findMaxLengthVisitor);
        effect.mMaxControllerLength = findMaxLengthVisitor.getMaxLength();

        osg::ref_ptr<osg::PositionAttitudeTransform> trans = new osg::PositionAttitudeTransform;
        trans->setPosition(worldPosition);
        trans->setScale(osg::Vec3f(scale, scale, scale));
        trans->addChild(node);

        effect.mTransform = trans;

        SceneUtil::AssignControllerSourcesVisitor assignVisitor(effect.mAnimTime);
        node->accept(assignVisitor);

        if (isMagicVFX)
            overrideFirstRootTexture(VFS::Path::toNormalized(textureOverride), mResourceSystem, *node);
        else
            overrideTexture(VFS::Path::toNormalized(textureOverride), mResourceSystem, *node);

        mParentNode->addChild(trans);

        if (useAmbientLight)
        {
            // Morrowind has a white ambient light attached to the root VFX node of the scenegraph
            SceneUtil::configureSunAmbientOverride(osg::Vec4f(1, 1, 1, 1), node->getOrCreateStateSet());
        }

        mResourceSystem->getSceneManager()->setUpNormalsRTForStateSet(node->getOrCreateStateSet(), false);

        mEffects.push_back(std::move(effect));
    }

    void EffectManager::removeEffect(std::string_view effectId)
    {
        mEffects.erase(std::remove_if(mEffects.begin(), mEffects.end(),
                           [effectId, this](Effect& effect) {
                               if (effectId == effect.mEffectId)
                               {
                                   mParentNode->removeChild(effect.mTransform);
                                   return true;
                               }

                               return false;
                           }),
            mEffects.end());
    }

    void EffectManager::ensureSparkPool()
    {
        if (mSparkGeometry)
            return;
        mSparkGeometry = new osg::Geometry;
        mSparkGeometry->setDataVariance(osg::Object::DYNAMIC);
        mSparkGeometry->setUseDisplayList(false);
        mSparkGeometry->setUseVertexBufferObjects(true);
        osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
        osg::ref_ptr<osg::Vec4Array> colors = new osg::Vec4Array;
        vertices->reserve(sMaxSparks * 2);
        colors->reserve(sMaxSparks * 2);
        mSparkGeometry->setVertexArray(vertices);
        mSparkGeometry->setColorArray(colors, osg::Array::BIND_PER_VERTEX);
        mSparkGeometry->addPrimitiveSet(new osg::DrawArrays(GL_LINES, 0, 0));
        mSparkGeometry->setCullingActive(false);
        osg::StateSet* state = mSparkGeometry->getOrCreateStateSet();
        state->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::PROTECTED);
        state->setMode(GL_BLEND, osg::StateAttribute::ON);
        state->setAttributeAndModes(new osg::BlendFunc(GL_SRC_ALPHA, GL_ONE));
        // Reversed depth aware (a plain osg::Depth LESS hid every spark), no write.
        state->setAttributeAndModes(new SceneUtil::AutoDepth(osg::Depth::LESS, 0.0, 1.0, false));
        osg::ref_ptr<SceneUtil::Material> material = new SceneUtil::Material;
        material->setVertexColorMode(SceneUtil::VertexColorModes::AmbientAndDiffuse);
        material->setStateSet(state);
        state->setAttributeAndModes(new osg::LineWidth(2.0f));
        state->setRenderingHint(osg::StateSet::TRANSPARENT_BIN);
        osg::ref_ptr<osg::Geode> geode = new osg::Geode;
        geode->addDrawable(mSparkGeometry);
        geode->setNodeMask(Mask_Effect);
        mSparkNode = geode;
        // Build the debug shader once for the shared spark pool instead of per burst.
        mResourceSystem->getSceneManager()->recreateShaders(geode, "debug");
        mParentNode->addChild(geode);
    }

    void EffectManager::addSparks(
        const osg::Vec3f& worldPosition, const osg::Vec3f& normal, float strength, const osg::Vec3f* tint)
    {
        osg::Vec3f n = normal;
        if (n.length2() < 1e-6f)
            n = osg::Vec3f(0.0f, 0.0f, 1.0f);
        else
            n.normalize();
        osg::Vec3f a = n ^ (std::abs(n.z()) < 0.9f ? osg::Vec3f(0.0f, 0.0f, 1.0f) : osg::Vec3f(1.0f, 0.0f, 0.0f));
        a.normalize();
        const osg::Vec3f b = n ^ a;
        strength = std::clamp(strength, 0.0f, 1.0f);
        ensureSparkPool();
        // 2026-10-01 (screenshots): thin pale streaks were easy to miss on a
        // light floor - more of them, longer tails, a saturated orange tail,
        // and a starburst flash (very fast, very short-lived) at the impact.
        // Enchanted hits use a subtler, lighter magic spark count.
        const int flash = tint != nullptr ? 5 : 8;
        const int count = flash + (tint != nullptr ? 9 : 16) + static_cast<int>((tint != nullptr ? 14.0f : 26.0f) * strength);
        const bool hasTint = tint != nullptr;
        const osg::Vec3f tintColor = hasTint ? *tint : osg::Vec3f(1.0f, 1.0f, 1.0f);
        if (mSparkParticles.size() + static_cast<std::size_t>(count) > sMaxSparks)
        {
            const std::size_t drop = std::min(mSparkParticles.size(),
                mSparkParticles.size() + static_cast<std::size_t>(count) - sMaxSparks);
            mSparkParticles.erase(mSparkParticles.begin(), mSparkParticles.begin() + static_cast<std::ptrdiff_t>(drop));
        }
        for (int i = 0; i < count; ++i)
        {
            SparkParticle p;
            p.mPosition = worldPosition;
            p.mHasTint = hasTint;
            p.mTint = tintColor;
            p.mGravityScale = hasTint ? 0.40f : 1.0f;
            p.mStreakSeconds = hasTint ? 0.030f : 0.035f;
            if (i < flash)
            {
                const float angle = 6.2831853f * (i + Misc::Rng::rollClosedProbability() * 0.5f) / flash;
                osg::Vec3f dir = n * 0.35f + a * std::cos(angle) + b * std::sin(angle);
                dir.normalize();
                p.mVelocity = dir * (900.0f + 300.0f * strength);
                p.mLifetime = 0.06f;
            }
            else
            {
                // Thrown in a wide cone off the surface, mostly sideways.
                const float spread = 1.4f * Misc::Rng::rollClosedProbability();
                const float angle = 6.2831853f * Misc::Rng::rollClosedProbability();
                osg::Vec3f dir = n * std::cos(spread) + (a * std::cos(angle) + b * std::sin(angle)) * std::sin(spread);
                dir.normalize();
                const float speed = (180.0f + 320.0f * Misc::Rng::rollClosedProbability()) * (0.6f + 0.6f * strength);
                p.mVelocity = dir * speed;
                p.mLifetime = 0.15f + 0.3f * Misc::Rng::rollClosedProbability();
            }
            mSparkParticles.push_back(p);
        }
        mSparkPoolDirty = true;
    }

    void EffectManager::addMagicMote(const osg::Vec3f& worldPosition, const osg::Vec3f& tint, float speedScale)
    {
        ensureSparkPool();
        constexpr int count = 2;
        if (mSparkParticles.size() + count > sMaxSparks)
        {
            const std::size_t drop = std::min(mSparkParticles.size(), mSparkParticles.size() + count - sMaxSparks);
            mSparkParticles.erase(mSparkParticles.begin(), mSparkParticles.begin() + static_cast<std::ptrdiff_t>(drop));
        }
        for (int i = 0; i < count; ++i)
        {
            const float angle = 6.2831853f * Misc::Rng::rollClosedProbability();
            const float up = 0.45f + 0.55f * Misc::Rng::rollClosedProbability();
            osg::Vec3f dir(std::cos(angle) * 0.65f, std::sin(angle) * 0.65f, up);
            dir.normalize();
            const float speed = (14.0f + 22.0f * Misc::Rng::rollClosedProbability()) * speedScale;
            SparkParticle p;
            p.mPosition = worldPosition;
            p.mVelocity = dir * speed;
            p.mLifetime = 0.24f + 0.22f * Misc::Rng::rollClosedProbability();
            p.mHasTint = true;
            p.mTint = tint;
            p.mGravityScale = -0.08f; // subtle buoyant magical drift
            p.mStreakSeconds = 0.045f;
            mSparkParticles.push_back(p);
        }
        mSparkPoolDirty = true;
    }

    namespace
    {
        // OPENMW_RAGDOLL_TIP_TRAIL = "on, speed u/s, full speed u/s, seconds,
        // alpha, glint": the ribbon shows above `speed` (tip), full at
        // `full speed`, each sample fading over `seconds`; `alpha` its
        // strongest; `glint` a tiny mark on a slow tip (0 = none).
        struct TrailSettings
        {
            bool mOn = true;
            float mSpeed = 250.0f, mFullSpeed = 900.0f, mSeconds = 0.15f, mAlpha = 0.28f, mGlint = 0.0f;
        };
        const TrailSettings& trailSettings()
        {
            static const auto value_tuned = RagdollCore::tuned<TrailSettings>([] {
                TrailSettings value;
                if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_TIP_TRAIL"))
                {
                    float on = 1.0f;
                    std::sscanf(text, "%f,%f,%f,%f,%f,%f", &on, &value.mSpeed, &value.mFullSpeed, &value.mSeconds,
                        &value.mAlpha, &value.mGlint);
                    value.mOn = on > 0.0f;
                }
                return value;
            });
            return value_tuned.get();
        }
    }

    void EffectManager::setWeaponBlades(const std::vector<WeaponBlade>& blades)
    {
        mPendingBlades = blades;
    }

    void EffectManager::updateTrails(float dt)
    {
        const TrailSettings& s = trailSettings();
        for (auto& [key, trail] : mTrails)
            trail.mSeen = false;
        if (s.mOn && dt > 0.0f)
            for (const WeaponBlade& blade : mPendingBlades)
            {
                WeaponTrail& trail = mTrails[blade.mKey];
                trail.mSeen = true;
                if (!trail.mGeometry)
                {
                    trail.mGeometry = new osg::Geometry;
                    trail.mGeometry->setDataVariance(osg::Object::DYNAMIC);
                    trail.mGeometry->setUseDisplayList(false);
                    trail.mGeometry->setUseVertexBufferObjects(true);
                    trail.mGeometry->setVertexArray(new osg::Vec3Array);
                    trail.mGeometry->setColorArray(new osg::Vec4Array, osg::Array::BIND_PER_VERTEX);
                    trail.mGeometry->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLE_STRIP, 0, 0));
                    trail.mGeometry->addPrimitiveSet(new osg::DrawArrays(GL_LINES, 0, 0));
                    trail.mGeometry->setCullingActive(false);
                    osg::StateSet* state = trail.mGeometry->getOrCreateStateSet();
                    state->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::PROTECTED);
                    state->setMode(GL_CULL_FACE, osg::StateAttribute::OFF | osg::StateAttribute::PROTECTED);
                    state->setMode(GL_BLEND, osg::StateAttribute::ON);
                    // Additive, as the sparks: a pale shimmer, never a dark band.
                    state->setAttributeAndModes(new osg::BlendFunc(GL_SRC_ALPHA, GL_ONE));
                    state->setAttributeAndModes(new SceneUtil::AutoDepth(osg::Depth::LESS, 0.0, 1.0, false));
                    osg::ref_ptr<SceneUtil::Material> material = new SceneUtil::Material;
                    material->setVertexColorMode(SceneUtil::VertexColorModes::AmbientAndDiffuse);
                    material->setStateSet(state);
                    state->setAttributeAndModes(new osg::LineWidth(1.5f));
                    state->setRenderingHint(osg::StateSet::TRANSPARENT_BIN);
                    osg::ref_ptr<osg::Geode> geode = new osg::Geode;
                    geode->addDrawable(trail.mGeometry);
                    geode->setNodeMask(Mask_Effect);
                    trail.mNode = geode;
                    mResourceSystem->getSceneManager()->recreateShaders(geode, "debug");
                    mParentNode->addChild(geode);
                }
                // The tip's speed since the last frame decides how much shows.
                float speed = 0.0f;
                if (!trail.mSamples.empty())
                    speed = (blade.mTip - trail.mSamples.front().mTip).length() / dt;
                const float k = std::clamp((speed - s.mSpeed) / std::max(1.0f, s.mFullSpeed - s.mSpeed), 0.0f, 1.0f);
                trail.mSamples.insert(trail.mSamples.begin(), TrailSample{ blade.mBase, blade.mTip, 0.0f, k });
                trail.mEnchanted = blade.mEnchanted;
                trail.mEnchantColor = blade.mEnchantColor;
            }
        mPendingBlades.clear();
        for (auto it = mTrails.begin(); it != mTrails.end();)
        {
            WeaponTrail& trail = it->second;
            for (TrailSample& sample : trail.mSamples)
                sample.mAge += dt;
            // The newest sample stays (the next frame's speed is measured from it).
            while (trail.mSamples.size() > 1 && trail.mSamples.back().mAge > s.mSeconds)
                trail.mSamples.pop_back();
            if (!trail.mSeen && (trail.mSamples.empty() || trail.mSamples.front().mAge > s.mSeconds))
            {
                mParentNode->removeChild(trail.mNode);
                it = mTrails.erase(it);
                continue;
            }
            auto* vertices = static_cast<osg::Vec3Array*>(trail.mGeometry->getVertexArray());
            auto* colors = static_cast<osg::Vec4Array*>(trail.mGeometry->getColorArray());
            vertices->clear();
            colors->clear();
            // The ribbon: base and tip of each sample, brightest at the tip
            // and newest, gone by `seconds` old.
            const osg::Vec3f baseRgb = trail.mEnchanted
                ? osg::Vec3f(0.35f + 0.65f * trail.mEnchantColor.x(), 0.35f + 0.65f * trail.mEnchantColor.y(),
                      0.35f + 0.65f * trail.mEnchantColor.z())
                : osg::Vec3f(0.85f, 0.88f, 0.92f);
            const osg::Vec3f tipRgb = trail.mEnchanted
                ? osg::Vec3f(0.45f + 0.55f * trail.mEnchantColor.x(), 0.45f + 0.55f * trail.mEnchantColor.y(),
                      0.45f + 0.55f * trail.mEnchantColor.z())
                : osg::Vec3f(0.95f, 0.96f, 1.0f);
            const float alphaScale = trail.mEnchanted ? std::min(0.42f, s.mAlpha * 1.28f) : s.mAlpha;
            for (const TrailSample& sample : trail.mSamples)
            {
                const float fade = std::clamp(1.0f - sample.mAge / s.mSeconds, 0.0f, 1.0f);
                const float a = alphaScale * sample.mStrength * fade * fade;
                vertices->push_back(sample.mBase);
                colors->push_back(osg::Vec4f(baseRgb, 0.0f));
                vertices->push_back(sample.mTip);
                colors->push_back(osg::Vec4f(tipRgb, a));
            }
            const auto ribbon = static_cast<GLsizei>(vertices->size());
            // The glint: a tiny cross on a slow tip only when explicitly enabled via tuning
            // (never force a crosshair onto enchanted weapons).
            GLsizei glint = 0;
            const float effectiveGlint = s.mGlint;
            if (trail.mSeen && effectiveGlint > 0.0f && !trail.mSamples.empty())
            {
                const TrailSample& now = trail.mSamples.front();
                const float a = effectiveGlint * (1.0f - now.mStrength);
                if (a > 0.01f)
                {
                    osg::Vec3f along = now.mTip - now.mBase;
                    along.normalize();
                    osg::Vec3f side = along ^ osg::Vec3f(0, 0, 1);
                    if (side.length2() < 1e-4f)
                        side = along ^ osg::Vec3f(1, 0, 0);
                    side.normalize();
                    const osg::Vec3f up = along ^ side;
                    const osg::Vec3f glintRgb(1.0f, 0.93f, 0.75f);
                    const float span = 1.5f;
                    for (const osg::Vec3f& d : { side, up })
                    {
                        vertices->push_back(now.mTip - d * span);
                        colors->push_back(osg::Vec4f(glintRgb, a));
                        vertices->push_back(now.mTip + d * span);
                        colors->push_back(osg::Vec4f(glintRgb, a));
                    }
                    glint = 4;
                }
            }
            const bool isEmptyNow = ribbon < 4 && glint == 0;
            if (!isEmptyNow || !trail.mLastEmpty)
            {
                static_cast<osg::DrawArrays*>(trail.mGeometry->getPrimitiveSet(0))->setCount(ribbon >= 4 ? ribbon : 0);
                auto* lines = static_cast<osg::DrawArrays*>(trail.mGeometry->getPrimitiveSet(1));
                lines->setFirst(ribbon);
                lines->setCount(glint);
                vertices->dirty();
                colors->dirty();
                trail.mGeometry->dirtyBound();
                trail.mLastEmpty = isEmptyNow;
            }
            ++it;
        }
    }

    void EffectManager::updateSparks(float dt)
    {
        if (!mSparkGeometry)
            return;
        if (mSparkParticles.empty() && !mSparkPoolDirty)
            return;
        auto* vertices = static_cast<osg::Vec3Array*>(mSparkGeometry->getVertexArray());
        auto* colors = static_cast<osg::Vec4Array*>(mSparkGeometry->getColorArray());
        vertices->clear();
        colors->clear();
        std::size_t write = 0;
        for (std::size_t i = 0; i < mSparkParticles.size(); ++i)
        {
            SparkParticle& p = mSparkParticles[i];
            p.mAge += dt;
            if (p.mAge >= p.mLifetime)
                continue;
            p.mVelocity.z() -= 627.0f * p.mGravityScale * dt; // Morrowind gravity, units/s^2
            p.mVelocity *= std::max(0.0f, 1.0f - 1.5f * dt);
            p.mPosition += p.mVelocity * dt;
            const float life = std::clamp(1.0f - p.mAge / p.mLifetime, 0.0f, 1.0f);
            // A streak: the spark's last few milliseconds of travel.
            vertices->push_back(p.mPosition);
            vertices->push_back(p.mPosition - p.mVelocity * p.mStreakSeconds);
            if (p.mHasTint)
            {
                const osg::Vec3f head(0.55f + 0.45f * p.mTint.x(), 0.55f + 0.45f * p.mTint.y(),
                    0.55f + 0.45f * p.mTint.z());
                colors->push_back(osg::Vec4f(head, 0.85f * life));
                colors->push_back(osg::Vec4f(p.mTint, 0.50f * life));
            }
            else
            {
                colors->push_back(osg::Vec4f(1.0f, 0.9f * (0.7f + 0.3f * life), 0.5f * life, life));
                colors->push_back(osg::Vec4f(1.0f, 0.35f + 0.3f * life, 0.0f, 0.6f * life));
            }
            if (write != i)
                mSparkParticles[write] = p;
            ++write;
        }
        mSparkParticles.resize(write);
        static_cast<osg::DrawArrays*>(mSparkGeometry->getPrimitiveSet(0))
            ->setCount(static_cast<GLsizei>(vertices->size()));
        vertices->dirty();
        colors->dirty();
        mSparkGeometry->dirtyBound();
        mSparkPoolDirty = !mSparkParticles.empty();
    }

    void EffectManager::update(float dt)
    {
        updateSparks(dt);
        updateTrails(dt);
        mEffects.erase(std::remove_if(mEffects.begin(), mEffects.end(),
                           [dt, this](Effect& effect) {
                               bool remove = false;
                               effect.mAnimTime->addTime(dt);
                               if (effect.mAnimTime->getTime() >= effect.mMaxControllerLength)
                               {
                                   if (effect.mLoop)
                                   {
                                       float remainder = effect.mAnimTime->getTime() - effect.mMaxControllerLength;
                                       effect.mAnimTime->resetTime(remainder);
                                   }
                                   else
                                   {
                                       mParentNode->removeChild(effect.mTransform);
                                       remove = true;
                                   }
                               }

                               return remove;
                           }),
            mEffects.end());
    }

    void EffectManager::clear()
    {
        if (mSparkNode)
            mParentNode->removeChild(mSparkNode);
        mSparkNode = nullptr;
        mSparkGeometry = nullptr;
        mSparkParticles.clear();
        mSparkPoolDirty = false;
        for (const auto& [_, trail] : mTrails)
            if (trail.mNode)
                mParentNode->removeChild(trail.mNode);
        mTrails.clear();
        mPendingBlades.clear();
        for (const auto& effect : mEffects)
        {
            mParentNode->removeChild(effect.mTransform);
        }
        mEffects.clear();
    }

}
