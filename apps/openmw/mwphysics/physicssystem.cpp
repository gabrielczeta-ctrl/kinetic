#include "ragdollentryincludes.hpp"
#include <components/vfs/recursivedirectoryiterator.hpp>
#include <ragdollcore/creaturecombat.hpp>
#include <sstream>

using namespace JPH;

// Callback for traces
static void TraceImpl(const char* inFMT, ...)
{
    // Format the message
    va_list list;
    va_start(list, inFMT);
    char buffer[1024];
    vsnprintf(buffer, sizeof(buffer), inFMT, list);
    va_end(list);

    Log(Debug::Info) << "Jolt Trace: " << buffer;
}

#ifdef JPH_ENABLE_ASSERTS

// Callback for Jolt asserts
static bool AssertFailedImpl(const char* inExpression, const char* inMessage, const char* inFile, uint inLine)
{
    Log(Debug::Error) << "Jolt Assert: " << inFile << ":" << inLine << ": (" << inExpression << ") "
                      << (inMessage != nullptr ? inMessage : "");

    // Prevent breakpoint, better to log than exit/crash in debug mode usually
    // Jolt has a tendancy to complain about alot of things even if they work fine
    return true;
}

#endif

namespace
{
    void simCollideBodyVsBody(const JPH::Body& inBody1, const JPH::Body& inBody2,
        JPH::Mat44Arg inCenterOfMassTransform1, JPH::Mat44Arg inCenterOfMassTransform2,
        JPH::CollideShapeSettings& ioCollideShapeSettings, JPH::CollideShapeCollector& ioCollector,
        const JPH::ShapeFilter& inShapeFilter)
    {
        // Sensors only need overlap information, so a single deepest hit is enough.
        if (inBody1.IsSensor() || inBody2.IsSensor())
        {
            JPH::ClosestHitCollisionCollector<JPH::CollideShapeCollector> closestHitCollector;
            JPH::PhysicsSystem::sDefaultSimCollideBodyVsBody(inBody1, inBody2, inCenterOfMassTransform1,
                inCenterOfMassTransform2, ioCollideShapeSettings, closestHitCollector, inShapeFilter);
            if (closestHitCollector.HadHit())
                ioCollector.AddHit(closestHitCollector.mHit);
            return;
        }

        JPH::PhysicsSystem::sDefaultSimCollideBodyVsBody(inBody1, inBody2, inCenterOfMassTransform1,
            inCenterOfMassTransform2, ioCollideShapeSettings, ioCollector, inShapeFilter);
    }

    constexpr std::array<JPH::ObjectLayer, 12> sRaycastObjectLayers = { MWPhysics::Layers::WORLD,
        MWPhysics::Layers::DOOR, MWPhysics::Layers::ACTOR, MWPhysics::Layers::HEIGHTMAP, MWPhysics::Layers::PROJECTILE,
        MWPhysics::Layers::WATER, MWPhysics::Layers::CAMERA_ONLY, MWPhysics::Layers::VISUAL_ONLY,
        MWPhysics::Layers::DYNAMIC_WORLD, MWPhysics::Layers::DEBRIS, MWPhysics::Layers::SENSOR,
        MWPhysics::Layers::POWERED_ACTOR };

    int getQueryObjectMask(int mask, int group)
    {
        int result = 0;
        MWPhysics::JoltObjectLayerPairFilter layerPairFilter;

        for (const JPH::ObjectLayer objectLayer : sRaycastObjectLayers)
        {
            if ((mask & static_cast<int>(objectLayer)) == 0)
                continue;

            if (group != 0xff)
            {
                bool groupMatches = false;
                for (const JPH::ObjectLayer queryLayer : sRaycastObjectLayers)
                {
                    if ((group & static_cast<int>(queryLayer)) == 0)
                        continue;
                    if (layerPairFilter.ShouldCollide(queryLayer, objectLayer))
                    {
                        groupMatches = true;
                        break;
                    }
                }

                if (!groupMatches)
                    continue;
            }

            result |= static_cast<int>(objectLayer);
        }

        return result;
    }

    std::uint32_t getQueryBroadPhaseMask(int objectMask, const MWPhysics::JoltBPLayerInterface& bpLayerInterface)
    {
        std::uint32_t result = 0;
        for (const JPH::ObjectLayer objectLayer : sRaycastObjectLayers)
        {
            if ((objectMask & static_cast<int>(objectLayer)) == 0)
                continue;
            const JPH::BroadPhaseLayer broadphaseLayer = bpLayerInterface.GetBroadPhaseLayer(objectLayer);
            const auto broadPhaseLayerIndex = static_cast<std::uint32_t>(broadphaseLayer.GetValue());
            if (broadPhaseLayerIndex < 32)
                result |= 1u << broadPhaseLayerIndex;
        }

        return result;
    }

    void handleJump(const MWWorld::Ptr& ptr)
    {
        if (!ptr.getClass().isActor())
            return;
        if (ptr.getClass().getMovementSettings(ptr).mPosition[2] == 0)
            return;
        const bool isPlayer = (ptr == MWMechanics::getPlayer());
        // Advance acrobatics and set flag for GetPCJumping
        if (isPlayer)
        {
            ptr.getClass().skillUsageSucceeded(ptr, ESM::Skill::Acrobatics, ESM::Skill::Acrobatics_Jump);
            MWBase::Environment::get().getWorld()->getPlayer().setJumping(true);
        }

        // Decrease fatigue
        if (!isPlayer || !MWBase::Environment::get().getWorld()->getGodModeState())
        {
            const MWWorld::Store<ESM::GameSetting>& gmst
                = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();
            const float fFatigueJumpBase = gmst.find("fFatigueJumpBase")->mValue.getFloat();
            const float fFatigueJumpMult = gmst.find("fFatigueJumpMult")->mValue.getFloat();
            const float normalizedEncumbrance = std::min(1.f, ptr.getClass().getNormalizedEncumbrance(ptr));
            const float fatigueDecrease = fFatigueJumpBase + normalizedEncumbrance * fFatigueJumpMult;
            MWMechanics::DynamicStat<float> fatigue = ptr.getClass().getCreatureStats(ptr).getFatigue();
            fatigue.setCurrent(fatigue.getCurrent() - fatigueDecrease);
            ptr.getClass().getCreatureStats(ptr).setFatigue(fatigue);
        }
        ptr.getClass().getMovementSettings(ptr).mPosition[2] = 0;
    }

}


namespace MWPhysics
{
    // This is the max amount of rigid bodies that you can add to the physics system
    static const unsigned int cMaxBodies = 65536;

    // This determines how many mutexes to allocate to protect rigid bodies from concurrent access. Set it to 0 for the
    // default settings.
    static const unsigned int cNumBodyMutexes = 0;

    // This is the max amount of body pairs that can be queued at any time (the broad phase will detect overlapping
    // body pairs based on their bounding boxes and will insert them into a queue for the narrowphase). If you make this
    // buffer too small the queue will fill up and the broad phase jobs will start to do narrow phase work. This is
    // slightly less efficient.
    static const unsigned int cMaxBodyPairs = 65536;

    // This is the maximum size of the contact constraint buffer. If more contacts (collisions between bodies) are
    // detected than this number then these contacts will be ignored and bodies will start interpenetrating / fall
    // through the world.
    static const unsigned int cMaxContactConstraints = 10240;

    namespace
    {
        LockingPolicy detectLockingPolicy()
        {
            if (Settings::physics().mAsyncNumThreads < 1)
                return LockingPolicy::NoLocks;

            return LockingPolicy::AllowSharedLocks;
        }

        unsigned getNumThreads(LockingPolicy lockingPolicy)
        {
            switch (lockingPolicy)
            {
                case LockingPolicy::NoLocks:
                    return 0;
                case LockingPolicy::AllowSharedLocks:
                {
                    const int configuredThreads = Settings::physics().mAsyncNumThreads;
                    const unsigned requested = configuredThreads > 0 ? static_cast<unsigned>(configuredThreads) : 0u;
                    return std::min(requested, std::thread::hardware_concurrency());
                }
            }

            throw std::runtime_error("Unsupported LockingPolicy: "
                + std::to_string(static_cast<std::underlying_type_t<LockingPolicy>>(lockingPolicy)));
        }
    }

    namespace
    {
        std::filesystem::path& defaultRagdollDirStorage()
        {
            static std::filesystem::path dir;
            return dir;
        }
    }

    void PhysicsSystem::setDefaultRagdollDir(const std::filesystem::path& dir)
    {
        defaultRagdollDirStorage() = dir;
    }

    const std::filesystem::path& PhysicsSystem::defaultRagdollDir()
    {
        return defaultRagdollDirStorage();
    }

    std::filesystem::path PhysicsSystem::resolveRagdollDirectory()
    {
        if (const char* path = RagdollCore::tuningText("OPENMW_RAGDOLL_SETTINGS");
            path != nullptr && *path != '\0' && std::string_view(path) != "0")
            return std::filesystem::path(path).parent_path();
        return defaultRagdollDir();
    }

    // One settings file for the ragdoll (plan phase 1): OPENMW_RAGDOLL_SETTINGS
    // names a file of "OPENMW_RAGDOLL_X = value" lines ('#' comments). Each
    // entry becomes that environment variable unless it is already set, so
    // every existing knob reads it and an explicit variable still wins. Runs
    // before any setting is first read.
    void PhysicsSystem::loadRagdollSettingsFile()
    {
        const auto load = [](const std::filesystem::path& path, bool required) {
            std::ifstream file(path);
            if (!file)
            {
                if (required)
                    Log(Debug::Warning) << "Ragdoll settings file not found: " << path;
                return;
            }
            std::string line;
            int applied = 0;
            while (std::getline(file, line))
            {
                const auto comment = line.find('#');
                if (comment != std::string::npos)
                    line.erase(comment);
                const auto equals = line.find('=');
                if (equals == std::string::npos)
                    continue;
                const auto trim = [](std::string text) {
                    const auto first = text.find_first_not_of(" \t\r");
                    const auto last = text.find_last_not_of(" \t\r");
                    return first == std::string::npos ? std::string() : text.substr(first, last - first + 1);
                };
                const std::string key = trim(line.substr(0, equals));
                const std::string value = trim(line.substr(equals + 1));
                if (key.rfind("OPENMW_RAGDOLL_", 0) != 0 || std::getenv(key.c_str()) != nullptr)
                    continue;
#ifdef _WIN32
                _putenv_s(key.c_str(), value.c_str());
#else
                setenv(key.c_str(), value.c_str(), 0);
#endif
                ++applied;
            }
            Log(Debug::Info) << "Ragdoll settings: " << applied << " values from " << path;
        };
        // The in-game options page's switches first (KINETIC menu), so they
        // win over the settings file; an environment variable wins over both.
        if (const auto switches = MWLua::kineticSwitchesPath(); !switches.empty())
            load(switches, false);
        const char* path = RagdollCore::tuningText("OPENMW_RAGDOLL_SETTINGS");
        if (path != nullptr && *path != '\0')
        {
            if (std::string_view(path) != "0")
                load(std::filesystem::path(path), true);
        }
        else if (!defaultRagdollDir().empty())
        {
            std::error_code ec;
            const std::filesystem::path candidate = defaultRagdollDir() / "ragdoll.cfg";
            if (std::filesystem::is_regular_file(candidate, ec))
                load(candidate, false);
        }
        // The values the game plays with fill whatever is still unset, so a
        // run without a launcher or settings file plays the released game
        // (RagdollCore::playDefaults). The scripted tests skip them with
        // OPENMW_RAGDOLL_PLAY_DEFAULTS=0 and keep the code's own fallbacks.
        if (const char* play = std::getenv("OPENMW_RAGDOLL_PLAY_DEFAULTS"); play == nullptr || std::atoi(play) != 0)
        {
            int applied = 0;
            for (const RagdollCore::PlayDefault& entry : RagdollCore::playDefaults())
            {
                const std::string key(entry.mName);
                if (std::getenv(key.c_str()) != nullptr)
                    continue;
                const std::string value(entry.mValue);
#ifdef _WIN32
                _putenv_s(key.c_str(), value.c_str());
#else
                setenv(key.c_str(), value.c_str(), 0);
#endif
                ++applied;
            }
            Log(Debug::Info) << "Ragdoll settings: " << applied << " of " << RagdollCore::playDefaults().size()
                             << " play defaults";
        }
        // The options page's sliders win over all of it (applied at once).
        MWLua::loadKineticTuning();
        RagdollCore::refreshTuning();
        // A list switch with the wrong number of fields (RagdollCore::tuningList).
        RagdollCore::setTuningWarningSink([](const std::string& message) { Log(Debug::Warning) << message; });
    }

    void PhysicsSystem::loadRagdollCreatureConfigs() const
    {
        RagdollCore::clearCustomCreatureProfileRules();
        std::size_t totalFiles = 0;
        std::size_t totalRules = 0;

        auto loadText = [&](std::string_view text, std::string_view label) {
            auto parsed = RagdollCore::parseCreatureProfileConfig(text, label);
            for (const std::string& warning : parsed.mWarnings)
                Log(Debug::Warning) << "KINETIC creature config: " << warning;
            if (!parsed.mRules.empty())
            {
                ++totalFiles;
                totalRules += parsed.mRules.size();
                RagdollCore::appendCustomCreatureProfileRules(std::move(parsed.mRules));
            }
        };

        auto loadDiskFile = [&](const std::filesystem::path& filePath) {
            std::ifstream in(filePath, std::ios::binary);
            if (!in)
                return;
            std::ostringstream ss;
            ss << in.rdbuf();
            loadText(ss.str(), filePath.filename().string());
        };

        auto hasCfgExtension = [](std::string_view name) {
            if (name.size() < 4)
                return false;
            std::string ext(name.substr(name.size() - 4));
            for (char& ch : ext)
                ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
            return ext == ".cfg";
        };

        std::error_code ec;
        const std::filesystem::path ragdollDir = resolveRagdollDirectory();
        const std::filesystem::path localDir = ragdollDir.empty() ? std::filesystem::path{} : (ragdollDir / "creatures");
        std::vector<std::filesystem::path> localOverrides;
        if (!localDir.empty() && std::filesystem::is_directory(localDir, ec))
        {
            std::filesystem::path basePack;
            for (const auto& entry : std::filesystem::directory_iterator(localDir, ec))
            {
                if (!entry.is_regular_file(ec))
                    continue;
                const std::string fname = entry.path().filename().string();
                if (!hasCfgExtension(fname))
                    continue;
                std::string low = fname;
                for (char& ch : low)
                    ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
                if (low == "tamriel_data.cfg")
                    basePack = entry.path();
                else
                    localOverrides.push_back(entry.path());
            }
            if (!basePack.empty())
                loadDiskFile(basePack);
            std::sort(localOverrides.begin(), localOverrides.end());
        }

        // VFS packs (`<ModData>/ragdoll/creatures/*.cfg`): mods override base pack
        // and extend KINETIC in standard OpenMW load/alphabetical order.
        if (mResourceSystem && mResourceSystem->getVFS())
        {
            const VFS::Manager* vfs = mResourceSystem->getVFS();
            std::vector<VFS::Path::Normalized> vfsFiles;
            for (const VFS::Path::Normalized& path : vfs->getRecursiveDirectoryIterator("ragdoll/creatures"))
            {
                if (hasCfgExtension(path.value()))
                    vfsFiles.push_back(path);
            }
            std::sort(vfsFiles.begin(), vfsFiles.end());
            for (const VFS::Path::Normalized& path : vfsFiles)
            {
                try
                {
                    if (Files::IStreamPtr stream = vfs->find(path))
                    {
                        std::ostringstream ss;
                        ss << stream->rdbuf();
                        loadText(ss.str(), path.value());
                    }
                }
                catch (const std::exception& e)
                {
                    Log(Debug::Warning) << "KINETIC creature config failed to read VFS file " << path << ": "
                                        << e.what();
                }
            }
        }

        // Local user overrides in `<KINETIC>/ragdoll/creatures/*.cfg` take top priority.
        for (const std::filesystem::path& path : localOverrides)
            loadDiskFile(path);

        if (totalFiles > 0)
            Log(Debug::Info) << "KINETIC: loaded " << totalRules << " creature combat profile(s) from " << totalFiles
                             << " config file(s)";
    }

    PhysicsSystem* PhysicsSystem::sActiveInstance = nullptr;

    PhysicsSystem::PhysicsSystem(Resource::ResourceSystem* resourceSystem, osg::ref_ptr<osg::Group> parentNode)
        : mShapeManager(std::make_unique<Resource::PhysicsShapeManager>(resourceSystem->getVFS(),
              resourceSystem->getSceneManager(), resourceSystem->getNifFileManager(),
              Settings::cells().mCacheExpiryDelay))
        , mResourceSystem(resourceSystem)
        , mGameplay(std::make_unique<KineticGameplayState>())
        , mDebugDrawEnabled(false)
        , mTimeAccum(0.0f)
        , mProjectileId(0)
        , mWaterHeight(0)
        , mWaterEnabled(false)
        , mParentNode(std::move(parentNode))
        , mPhysicsDt(1.f / 60.f)
    {
        sActiveInstance = this;
        gRagdollDataFiles = resourceSystem->getVFS();
        loadRagdollSettingsFile();
        loadRagdollCreatureConfigs();
        mResourceSystem->addResourceManager(mShapeManager.get());

        // Register allocation hook and callbacks
        JPH::RegisterDefaultAllocator();
        JPH::Trace = TraceImpl;
        JPH_IF_ENABLE_ASSERTS(JPH::AssertFailed = AssertFailedImpl;)

        // Create a factory
        JPH::Factory::sInstance = new JPH::Factory();

        // Register all Jolt physics types
        JPH::RegisterTypes();

        // Mark this as main thread for profiling
        JPH_PROFILE_START("Main");

        // Check if a user decided to override a physics system FPS
        if (const char* env = getenv("OPENMW_PHYSICS_FPS"))
        {
            if (const auto physFramerate = Misc::StringUtils::toNumeric<float>(env);
                physFramerate.has_value() && *physFramerate > 0)
            {
                mPhysicsDt = 1.f / *physFramerate;
                Log(Debug::Warning) << "Warning: using custom physics framerate (" << *physFramerate << " FPS).";
            }
        }

        // We need a temp allocator for temporary allocations during the physics update.
        // Pre-allocate 25 MB with malloc fallback so crowded brawls never hit a hard OOM abort.
        mMemoryAllocator = std::make_unique<JPH::TempAllocatorImplWithMallocFallback>(25 * 1024 * 1024);

        // Now we can create the actual physics system.
        mPhysicsSystem.Init(cMaxBodies, cNumBodyMutexes, cMaxBodyPairs, cMaxContactConstraints, mBPLayerInterface,
            mObjectVsBPLayerFilter, mObjectVsObjectLayerFilter);
        mPhysicsSystem.SetSimShapeFilter(nullptr);
        mPhysicsSystem.SetSimCollideBodyVsBody(simCollideBodyVsBody);
        mPhysicsSystem.SetContactListener(&mContactListener);

        // The Jolt port keeps simulation coordinates in OpenMW world units,
        // while Jolt's default length and linear-velocity tolerances are
        // specified in metres. Scale every dimensional PhysicsSettings value
        // once at the engine boundary; angular and time values remain unchanged.
        JPH::PhysicsSettings physicsSettings = mPhysicsSystem.GetPhysicsSettings();
        constexpr float unitScale = Constants::UnitsPerMeter;
        constexpr float unitScaleSquared = unitScale * unitScale;
        physicsSettings.mSpeculativeContactDistance *= unitScale;
        physicsSettings.mPenetrationSlop *= unitScale;
        physicsSettings.mManifoldTolerance *= unitScale;
        physicsSettings.mMaxPenetrationDistance *= unitScale;
        physicsSettings.mBodyPairCacheMaxDeltaPositionSq *= unitScaleSquared;
        physicsSettings.mContactPointPreserveLambdaMaxDistSq *= unitScaleSquared;
        physicsSettings.mMinVelocityForRestitution *= unitScale;
        physicsSettings.mPointVelocitySleepThreshold *= unitScale;
        // ENV-GATED (default unchanged, 2026-09-11, strafe-native-input):
        // Jolt's manifold reduction merges the per-triangle manifolds of a
        // foot straddling a coplanar floor edge into one reduced manifold
        // that loses the foot's far corners; the walker then loads that
        // foot wrongly and its weight transfer stalls. Offline grid-3 at
        // 60 Hz on a mesh floor: 45% falls with reduction, 23% without
        // (tiled floor 60% -> 22%); the box floor is unaffected (2%).
        // Default OFF since 2026-09-11 (tiled floor 25.7% -> 1.7% falls offline on the game body); OPENMW_RAGDOLL_PHYS_MANIFOLD=1 restores Jolt's default.
        if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_PHYS_MANIFOLD"); !(text && std::atoi(text) != 0))
            physicsSettings.mUseManifoldReduction = false;
#ifdef OPENMW_RAGDOLL_DEV_API
        // Match the offline velocity-step experiment without changing a
        // production default or the fixed timestep. Log achieved settings so
        // native evidence identifies the actual solver budget.
        if (const char* env = std::getenv("OPENMW_JOLT_VELOCITY_STEPS"))
        {
            const auto steps = Misc::StringUtils::toNumeric<unsigned>(env);
            if (steps && *steps >= 1 && *steps <= 64)
                physicsSettings.mNumVelocitySteps = *steps;
            else
                Log(Debug::Warning) << "Ignoring invalid OPENMW_JOLT_VELOCITY_STEPS (expected 1..64).";
        }
        Log(Debug::Info) << "Jolt solver budget: velocity=" << physicsSettings.mNumVelocitySteps
                         << " position=" << physicsSettings.mNumPositionSteps;
#endif
        // Test only (round 4 shoulder): 0 = no position correction anywhere.
        if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_TEST_BAUMGARTE"))
            physicsSettings.mBaumgarte = std::clamp(static_cast<float>(std::atof(text)), 0.0f, 1.0f);
        mPhysicsSystem.SetPhysicsSettings(physicsSettings);

        // OpenMW is Z-up and GravityConst is a positive magnitude. Jolt expects
        // the signed acceleration vector, so gravity must point toward -Z.
        mPhysicsSystem.SetGravity(JPH::Vec3(0, 0, -Constants::GravityConst * Constants::UnitsPerMeter));

        // Debug helper
        mJoltDebugDrawer = std::make_unique<MWRender::JoltDebugDrawer>(mParentNode, &mPhysicsSystem, mDebugDrawEnabled);

        // Detect number of wanted async threads; if 0 use single threaded job system.
        // Decouple Jolt's internal narrowphase/island worker pool from OpenMW's
        // default `async num threads = 1` so multi-ragdoll brawls scale across cores.
        unsigned numThreads = getNumThreads(detectLockingPolicy());
        if (numThreads > 0)
        {
            const unsigned hw = std::thread::hardware_concurrency();
            const unsigned autoWorkers = hw > 2 ? std::clamp(hw - 2, 2u, 4u) : 2u;
            const unsigned joltWorkers = std::max(numThreads, autoWorkers);
            mPhysicsJobSystem
                = std::make_unique<JPH::JobSystemThreadPool>(cMaxPhysicsJobs, cMaxPhysicsBarriers, joltWorkers);
        }
        else
        {
            mPhysicsJobSystem = std::make_unique<JPH::JobSystemSingleThreaded>(cMaxPhysicsJobs);
        }

        // Create a job scheduler responsible for simulating the game world (actors etc)
        mTaskScheduler = std::make_unique<PhysicsTaskScheduler>(
            mPhysicsDt, &mPhysicsSystem, mJoltDebugDrawer.get(), mPhysicsJobSystem.get());
    }

    PhysicsSystem::~PhysicsSystem()
    {
        if (sActiveInstance == this)
            sActiveInstance = nullptr;
        Log(Debug::Info) << "Destroying physics system...";

        mResourceSystem->removeResourceManager(mShapeManager.get());
        mWaterInstance.reset();
        mTaskScheduler->releaseSharedStates();
        mHeightFields.clear();
        mObjects.clear();
        for (auto& [_, entry] : mPassiveRagdolls)
            entry->invalidateBalanceSnapshot("physics-world-cleared");
        mPassiveRagdolls.clear();
        mPassiveRagdollMotionHistory.clear();
        mPassiveRagdollReplays.clear();
        mPendingRagdollImpacts.clear();
        mPreparedRagdollWeapons.clear();
        mSwimSuspended.clear();
        mControllerSilentRebuilds.clear();
        mStuckWatch.clear();
        mStuckSuspended.clear();
        mLegsHealthRebuilt.clear();
        mFirmSpots.clear();
        mPinnedBodies.clear();
        mSnipePromoted.clear();
        mWeaponDrawnFor.clear();
        mFailedPoweredSkeletons.clear();
        mDeferredSnipePromotions.clear();
        liveShieldBoxes().clear();
        clearShoulderStepRing(nullptr);
        RagdollCore::setRollCameraPov(0.0f, 0.0f, false);
        mGameplay->clear();
        mActors.clear();
        mProjectiles.clear();
        mPhysicalProjectileIds.clear();

        // Pre-emptive end jobs system
        mPhysicsJobSystem.reset();

        // Unregisters all types with the factory and cleans up the defaults
        UnregisterTypes();

        // Destroy the factory
        delete Factory::sInstance;
        Factory::sInstance = nullptr;

        // Signal to end profiling
        JPH_PROFILE_END();
    }

    Resource::PhysicsShapeManager* PhysicsSystem::getShapeManager()
    {
        return mShapeManager.get();
    }

    bool PhysicsSystem::toggleDebugRendering()
    {
        mDebugDrawEnabled = !mDebugDrawEnabled;

        mJoltDebugDrawer->setDebugMode(mDebugDrawEnabled);
        return mDebugDrawEnabled;
    }

    void PhysicsSystem::markAsNonSolid(const MWWorld::ConstPtr& ptr)
    {
        ObjectMap::iterator found = mObjects.find(ptr.mRef);
        if (found == mObjects.end())
            return;

        found->second->setSolid(false);
    }

    bool PhysicsSystem::isOnSolidGround(const MWWorld::Ptr& actor) const
    {
        const Actor* physactor = getActor(actor);
        if (!physactor || !physactor->getOnGround() || !physactor->getCollisionMode())
            return false;

        const auto obj = physactor->getStandingOnPtr();
        if (obj.isEmpty())
            return true; // assume standing on terrain (which is a non-object, so not collision tracked)

        ObjectMap::const_iterator foundObj = mObjects.find(obj.mRef);
        if (foundObj == mObjects.end())
            return false;

        if (!foundObj->second->isSolid())
            return false;

        return true;
    }

    RayCastingResult PhysicsSystem::castRay(const osg::Vec3f& from, const osg::Vec3f& to,
        const std::vector<MWWorld::ConstPtr>& ignore, const std::vector<MWWorld::Ptr>& targets, int mask,
        int group) const
    {
        if (from == to)
        {
            RayCastingResult result;
            result.mHit = false;
            return result;
        }

        JoltTargetBodiesFilter bodyFilter;

        for (const auto& ptr : ignore)
        {
            if (!ptr.isEmpty())
            {
                const Actor* actor = getActor(ptr);
                if (actor)
                    bodyFilter.IgnoreBody(actor->getPhysicsBody());
                else
                {
                    const Object* object = getObject(ptr);
                    if (object)
                        bodyFilter.IgnoreBody(object->getPhysicsBody());
                }
            }
        }

        if (!targets.empty())
        {
            for (const MWWorld::Ptr& target : targets)
            {
                const Actor* actor = getActor(target);
                if (actor)
                    bodyFilter.PushTarget(actor->getPhysicsBody());
            }
        }

        JPH::RVec3 rayOrigin = Misc::Convert::toJolt<JPH::RVec3>(from);
        auto diff = to - from;
        JPH::RRayCast ray(rayOrigin, Misc::Convert::toJolt<JPH::Vec3>(diff));

        const int queryObjectMask = getQueryObjectMask(mask, group);
        if (queryObjectMask == 0)
        {
            RayCastingResult result;
            result.mHit = false;
            return result;
        }

        const std::uint32_t queryBroadPhaseMask = getQueryBroadPhaseMask(queryObjectMask, mBPLayerInterface);
        if (queryBroadPhaseMask == 0)
        {
            RayCastingResult result;
            result.mHit = false;
            return result;
        }
        MaskedBroadPhaseLayerFilter broadphaseLayerFilter(queryBroadPhaseMask);
        MaskedObjectLayerFilter objectLayerFilter(queryObjectMask);

        // Cast ray and return closest hit
        JPH::RayCastResult ioHit;
        const bool didRayHit = mPhysicsSystem.GetNarrowPhaseQuery().CastRay(
            ray, ioHit, broadphaseLayerFilter, objectLayerFilter, bodyFilter);

        RayCastingResult result;
        result.mHit = didRayHit;
        if (result.mHit)
        {
            auto outPosition = ray.GetPointOnRay(ioHit.mFraction);
            result.mHitPos = Misc::Convert::toOsg(outPosition);
            JPH::BodyLockRead lock(mPhysicsSystem.GetBodyLockInterface(), ioHit.mBodyID);
            if (lock.Succeeded())
            {
                const JPH::Body& hitBody = lock.GetBody();
                result.mHitNormal
                    = Misc::Convert::toOsg(hitBody.GetWorldSpaceSurfaceNormal(ioHit.mSubShapeID2, outPosition));

                PtrHolder* ptrHolder = Misc::Convert::toPointerFromUserData<PtrHolder>(hitBody.GetUserData());
                if (ptrHolder)
                    result.mHitObject = ptrHolder->getPtr();
            }
        }
        return result;
    }

    std::optional<std::pair<JPH::RVec3, JPH::Vec3>> PhysicsSystem::castSurfaceRay(
        JPH::RVec3Arg origin, JPH::Vec3Arg direction, float distance, bool terrain, bool waterWalk) const
    {
        if (!std::isfinite(distance) || !(distance > 0.0f))
            return std::nullopt;
        const int mask = MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR
            | (terrain ? MWPhysics::Layers::HEIGHTMAP : 0)
            | (waterWalk ? MWPhysics::Layers::WATER : 0);
        const std::size_t key = (terrain ? 1u : 0u) | (waterWalk ? 2u : 0u);
        static const std::array<int, 4> objectMasks = {
            getQueryObjectMask(MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR, 0xff),
            getQueryObjectMask(MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR | MWPhysics::Layers::HEIGHTMAP, 0xff),
            getQueryObjectMask(MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR | MWPhysics::Layers::WATER, 0xff),
            getQueryObjectMask(MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR | MWPhysics::Layers::HEIGHTMAP
                    | MWPhysics::Layers::WATER,
                0xff),
        };
        const int queryObjectMask = objectMasks[key];
        if (queryObjectMask == 0)
            return std::nullopt;
        const std::uint32_t queryBroadPhaseMask = getQueryBroadPhaseMask(mask, mBPLayerInterface);
        if (queryBroadPhaseMask == 0)
            return std::nullopt;
        const JPH::RRayCast ray(origin, direction * distance);
        MaskedBroadPhaseLayerFilter broadphaseLayerFilter(queryBroadPhaseMask);
        MaskedObjectLayerFilter objectLayerFilter(queryObjectMask);
        JPH::RayCastResult ioHit;
        if (!mPhysicsSystem.GetNarrowPhaseQuery().CastRay(ray, ioHit, broadphaseLayerFilter, objectLayerFilter))
            return std::nullopt;
        const JPH::RVec3 hitPos = ray.GetPointOnRay(ioHit.mFraction);
        JPH::Vec3 normal = JPH::Vec3::sZero();
        {
            JPH::BodyLockRead lock(mPhysicsSystem.GetBodyLockInterface(), ioHit.mBodyID);
            if (!lock.Succeeded())
                return std::nullopt;
            normal = lock.GetBody().GetWorldSpaceSurfaceNormal(ioHit.mSubShapeID2, hitPos);
        }
        if (hitPos.IsNaN() || normal.IsNaN())
            return std::nullopt;
        return std::make_pair(hitPos, normal);
    }

    bool PhysicsSystem::isGroundLaneSafe(const MWWorld::ConstPtr& ptr, const osg::Vec3f& startPos,
        const osg::Vec3f& travelDir, float distance, float halfWidth, bool checkWall) const
    {
        if (ptr.isEmpty() || !(distance > 0.0f))
            return false;
        JPH::Vec3 travel(travelDir.x(), travelDir.y(), 0.0f);
        if (travel.LengthSq() < 1e-4f)
            return false;
        travel = travel.Normalized();
        const JPH::Vec3 side(-travel.GetY(), travel.GetX(), 0.0f);
        const MWBase::World* world = MWBase::Environment::get().getWorld();
        const bool waterWalk = world != nullptr && world->isWalkingOnWater(ptr);
        const bool checkWater = world != nullptr && ptr.isInCell() && !waterWalk;
        const JPH::RVec3 start(startPos.x(), startPos.y(), startPos.z() + 40.0f);
        const auto down = castSurfaceRay(start, -JPH::Vec3::sAxisZ(), 200.0f, true, waterWalk);
        if (!down)
            return false;
        const double ground = down->first.GetZ();
        const auto probeWalkable = [&](const JPH::RVec3& point, double refZ) -> std::optional<double> {
            const auto hit = castSurfaceRay(
                JPH::RVec3(point.GetX(), point.GetY(), refZ + 40.0), -JPH::Vec3::sAxisZ(), 90.0f, true, waterWalk);
            if (!hit || hit->second.GetZ() < 0.80f)
                return std::nullopt;
            const double hitZ = hit->first.GetZ();
            if (std::abs(hitZ - refZ) > 22.0 || (ground - hitZ) > 36.0)
                return std::nullopt;
            if (checkWater
                && world->isUnderwater(ptr.getCell(),
                    osg::Vec3f(static_cast<float>(hit->first.GetX()), static_cast<float>(hit->first.GetY()),
                        static_cast<float>(hitZ) + 12.0f)))
                return std::nullopt;
            return hitZ;
        };
        const JPH::RVec3 startXY(startPos.x(), startPos.y(), ground);
        double prevZ = ground;
        float prevAhead = 0.0f;
        const float stepSize = 36.0f;
        for (float ahead = stepSize; ; ahead = std::min(distance, ahead + stepSize))
        {
            const JPH::RVec3 base = startXY + JPH::RVec3(travel * ahead);
            if (checkWall)
            {
                const float seg = ahead - prevAhead;
                const JPH::RVec3 rayStart = startXY + JPH::RVec3(travel * prevAhead)
                    + JPH::RVec3(0.0, 0.0, (prevZ - ground) + 28.0);
                if (const auto wall = castSurfaceRay(rayStart, travel, seg + 6.0f, true, waterWalk);
                    wall && std::abs(wall->second.GetZ()) < 0.5f)
                    return false;
            }
            const auto centerZ = probeWalkable(base, prevZ);
            if (!centerZ)
                return false;
            if (halfWidth > 1.0f)
            {
                if (!probeWalkable(base + JPH::RVec3(side * halfWidth), *centerZ)
                    || !probeWalkable(base - JPH::RVec3(side * halfWidth), *centerZ))
                    return false;
            }
            prevZ = *centerZ;
            prevAhead = ahead;
            if (ahead >= distance - 1e-3f)
                break;
        }
        return true;
    }

    RayCastingResult PhysicsSystem::castSphere(
        const osg::Vec3f& from, const osg::Vec3f& to, float radius, int mask, int group) const
    {
        JPH::SphereShape sphere(radius);
        sphere.SetEmbedded();

        JPH::RMat44 transFrom = JPH::RMat44::sIdentity();
        transFrom.SetTranslation(Misc::Convert::toJolt<JPH::RVec3>(from));

        JPH::ShapeCastSettings settings;
        settings.mUseShrunkenShapeAndConvexRadius = true;
        settings.mBackFaceModeTriangles = JPH::EBackFaceMode::IgnoreBackFaces;
        settings.mBackFaceModeConvex = JPH::EBackFaceMode::IgnoreBackFaces;

        JPH::Vec3 scale = JPH::Vec3::sReplicate(1.0f);
        JPH::RShapeCast shapeCast(&sphere, scale, transFrom, Misc::Convert::toJolt<JPH::Vec3>(to - from));

        const int queryObjectMask = getQueryObjectMask(mask, group);
        if (queryObjectMask == 0)
        {
            RayCastingResult result;
            result.mHit = false;
            return result;
        }

        const std::uint32_t queryBroadPhaseMask = getQueryBroadPhaseMask(queryObjectMask, mBPLayerInterface);
        if (queryBroadPhaseMask == 0)
        {
            RayCastingResult result;
            result.mHit = false;
            return result;
        }
        MaskedBroadPhaseLayerFilter broadphaseLayerFilter(queryBroadPhaseMask);
        MaskedObjectLayerFilter objectLayerFilter(queryObjectMask);

        ClosestConvexResultCallback callback(transFrom.GetTranslation());
        mPhysicsSystem.GetNarrowPhaseQuery().CastShape(
            shapeCast, settings, transFrom.GetTranslation(), callback, broadphaseLayerFilter, objectLayerFilter);

        RayCastingResult result;
        result.mHit = callback.hasHit();
        if (result.mHit)
        {
            result.mHitPos = callback.mHitPointWorld;
            result.mHitNormal = Misc::Convert::toOsg(callback.mHitNormalWorld);
            if (auto* ptrHolder = static_cast<PtrHolder*>(mTaskScheduler->getUserPointer(callback.mHitCollisionObject)))
                result.mHitObject = ptrHolder->getPtr();
        }
        return result;
    }

    bool PhysicsSystem::getLineOfSight(const MWWorld::ConstPtr& actor1, const MWWorld::ConstPtr& actor2) const
    {
        if (actor1 == actor2)
            return true;

        const auto it1 = mActors.find(actor1.mRef);
        const auto it2 = mActors.find(actor2.mRef);
        if (it1 == mActors.end() || it2 == mActors.end())
            return false;

        return mTaskScheduler->getLineOfSight(it1->second, it2->second);
    }

    bool PhysicsSystem::isOnGround(const MWWorld::Ptr& actor)
    {
        Actor* physactor = getActor(actor);
        return physactor && physactor->getOnGround() && physactor->getCollisionMode();
    }

    bool PhysicsSystem::canMoveToWaterSurface(const MWWorld::ConstPtr& actor, const float waterlevel)
    {
        const auto* physactor = getActor(actor);
        return physactor && physactor->canMoveToWaterSurface(waterlevel, &mPhysicsSystem);
    }

    osg::Vec3f PhysicsSystem::getHalfExtents(const MWWorld::ConstPtr& actor) const
    {
        const Actor* physactor = getActor(actor);
        if (physactor)
            return physactor->getHalfExtents();
        else
            return osg::Vec3f();
    }

    osg::Vec3f PhysicsSystem::getOriginalHalfExtents(const MWWorld::ConstPtr& actor) const
    {
        if (const Actor* physactor = getActor(actor))
            return physactor->getOriginalHalfExtents();
        else
            return osg::Vec3f();
    }

    osg::Vec3f PhysicsSystem::getRenderingHalfExtents(const MWWorld::ConstPtr& actor) const
    {
        const Actor* physactor = getActor(actor);
        if (physactor)
            return physactor->getRenderingHalfExtents();
        else
            return osg::Vec3f();
    }

    osg::BoundingBox PhysicsSystem::getBoundingBox(const MWWorld::ConstPtr& object) const
    {
        const Object* physobject = getObject(object);
        if (!physobject)
            return osg::BoundingBox();

        JPH::BodyID bodyId = physobject->getPhysicsBody();
        if (bodyId.IsInvalid())
            return osg::BoundingBox();

        JPH::BodyLockRead lock(mPhysicsSystem.GetBodyLockInterface(), bodyId);
        if (!lock.Succeeded())
            return osg::BoundingBox();

        const JPH::Body& body = lock.GetBody();

        // Get body world space translation + shape local space bound
        osg::Vec3f translation = Misc::Convert::toOsg(body.GetCenterOfMassTransform().GetTranslation());
        JPH::AABox bounds = body.GetShape()->GetLocalBounds();

        // Convert local space bounds to world space
        osg::Vec3f min = osg::Vec3f(bounds.mMin.GetX(), bounds.mMin.GetY(), bounds.mMin.GetZ()) + translation;
        osg::Vec3f max = osg::Vec3f(bounds.mMax.GetX(), bounds.mMax.GetY(), bounds.mMax.GetZ()) + translation;

        return osg::BoundingBox(min, max);
    }

    osg::Vec3f PhysicsSystem::getCollisionObjectPosition(const MWWorld::ConstPtr& actor) const
    {
        const Actor* physactor = getActor(actor);
        if (physactor)
            return physactor->getCollisionObjectPosition();
        else
            return osg::Vec3f();
    }

    std::vector<ContactPoint> PhysicsSystem::getCollisionsPoints(
        const MWWorld::ConstPtr& ptr, int collisionGroup, int collisionMask) const
    {
        JPH::BodyID me;

        auto found = mObjects.find(ptr.mRef);
        if (found != mObjects.end())
            me = found->second->getPhysicsBody();
        else
            return {};

        if (me.IsInvalid())
            return {};

        JPH::ShapeRefC shape;
        JPH::RMat44 transform;

        // Scoped lock so we can read then discard
        {
            JPH::BodyLockRead lock(mPhysicsSystem.GetBodyLockInterface(), me);
            if (!lock.Succeeded())
                return {};

            const JPH::Body& body = lock.GetBody();
            transform = body.GetCenterOfMassTransform();
            shape = body.GetShape();
        }

        // This sets layer filters to avoid collisions with static geometry in those cases, and allows with
        // actors->actors etc if needed this is important to prevent Jolt comlaining that two triangle mesh shapes
        // cannot collide
        const JPH::ObjectLayer collisionLayer = static_cast<JPH::ObjectLayer>(
            std::clamp(collisionGroup, 0, static_cast<int>(std::numeric_limits<JPH::ObjectLayer>::max())));
        JPH::DefaultBroadPhaseLayerFilter broadphaseLayerFilter
            = mPhysicsSystem.GetDefaultBroadPhaseLayerFilter(collisionLayer);
        MaskedObjectLayerFilter objectLayerFilter(collisionMask);

        JPH::CollideShapeSettings settings;
        settings.mActiveEdgeMode = JPH::EActiveEdgeMode::CollideWithAll;
        settings.mBackFaceMode = JPH::EBackFaceMode::IgnoreBackFaces;
        settings.mCollectFacesMode = JPH::ECollectFacesMode::NoFaces;

        // WARNING: you cannot collide mesh->mesh shapes in Jolt, so this should filter to avoid that (only collide with
        // actors etc)
        auto scale = JPH::Vec3::sReplicate(1.0f);
        ContactTestResultCallback resultCallback(&mPhysicsSystem, me);
        mPhysicsSystem.GetNarrowPhaseQuery().CollideShape(shape, scale, transform, settings, JPH::RVec3::sZero(),
            resultCallback, broadphaseLayerFilter, objectLayerFilter);
        return resultCallback.mResult;
    }

    std::vector<MWWorld::Ptr> PhysicsSystem::getCollisions(
        const MWWorld::ConstPtr& ptr, int collisionGroup, int collisionMask) const
    {
        std::vector<MWWorld::Ptr> actors;
        for (auto& [actor, point, normal] : getCollisionsPoints(ptr, collisionGroup, collisionMask))
            actors.emplace_back(actor);
        return actors;
    }

    osg::Vec3f PhysicsSystem::traceDown(const MWWorld::Ptr& ptr, const osg::Vec3f& position, float maxHeight)
    {
        ActorMap::iterator found = mActors.find(ptr.mRef);
        if (found == mActors.end())
            return ptr.getRefData().getPosition().asVec3();
        return MovementSolver::traceDown(ptr, position, found->second.get(), &mPhysicsSystem, maxHeight);
    }

    void PhysicsSystem::optimize()
    {
        mPhysicsSystem.OptimizeBroadPhase();
    }

    void PhysicsSystem::addHeightField(
        const float* heights, int x, int y, int size, int verts, float minH, float maxH, const osg::Object* holdObject)
    {
        mHeightFields[std::make_pair(x, y)]
            = std::make_unique<HeightField>(heights, x, y, size, verts, minH, maxH, holdObject, mTaskScheduler.get());
    }

    void PhysicsSystem::removeHeightField(int x, int y)
    {
        HeightFieldMap::iterator heightfield = mHeightFields.find(std::make_pair(x, y));
        if (heightfield != mHeightFields.end())
            mHeightFields.erase(heightfield);
    }

    const HeightField* PhysicsSystem::getHeightField(int x, int y) const
    {
        const auto heightField = mHeightFields.find(std::make_pair(x, y));
        if (heightField == mHeightFields.end())
            return nullptr;
        return heightField->second.get();
    }

    void PhysicsSystem::addObject(
        const MWWorld::Ptr& ptr, VFS::Path::NormalizedView mesh, osg::Quat rotation, int collisionType)
    {
        if (ptr.mRef->mData.mPhysicsPostponed)
            return;

        VFS::Path::Normalized animationMesh(mesh);
        if (ptr.getClass().useAnim())
            animationMesh = Misc::ResourceHelpers::correctActorModelPath(mesh, mResourceSystem->getVFS());
        osg::ref_ptr<Resource::PhysicsShapeInstance> shapeInstance = mShapeManager->getInstance(animationMesh);
        if (!shapeInstance || !shapeInstance->mCollisionShape)
        {
            return;
        }

        assert(!getObject(ptr));

        // Override collision type based on shape content.
        switch (shapeInstance->mVisualCollisionType)
        {
            case Resource::VisualCollisionType::None:
                break;
            case Resource::VisualCollisionType::Default:
                collisionType = Layers::VISUAL_ONLY;
                break;
            case Resource::VisualCollisionType::Camera:
                collisionType = Layers::CAMERA_ONLY;
                break;
        }

        auto obj = std::make_shared<Object>(ptr, shapeInstance, rotation, collisionType, mTaskScheduler.get());
        mObjects.emplace(ptr.mRef, obj);

        if (obj->isAnimated())
            mAnimatedObjects.emplace(obj.get(), false);
    }

    void PhysicsSystem::remove(const MWWorld::Ptr& ptr)
    {
        unlinkDroppedWeaponOnRemove(ptr);
        mPendingRagdollImpacts.erase(ptr.mRef);
        mPreparedRagdollWeapons.erase(ptr.mRef);
        mPassiveRagdollMotionHistory.erase(ptr.mRef);
        mPassiveRagdollReplays.erase(ptr.mRef);
        mSwimSuspended.erase(ptr.mRef);
        mControllerSilentRebuilds.erase(ptr.mRef);
        mStuckWatch.erase(ptr.mRef);
        mStuckSuspended.erase(ptr.mRef);
        mLegsHealthRebuilt.erase(ptr.mRef);
        mFirmSpots.erase(ptr.mRef);
        mPinnedBodies.erase(ptr.mRef);
        mSnipePromoted.erase(ptr.mRef);
        mWeaponDrawnFor.erase(ptr.mRef);
        mFailedPoweredSkeletons.erase(ptr.mRef);
        std::erase_if(liveShieldBoxes(), [&](const auto& kv) { return kv.first.first == ptr.mRef; });
        mGameplay->eraseRef(ptr.mRef);
        // Movement jobs keep only raw user-data pointers for objects hit by a
        // sweep. Keep PtrHolder instances alive until every shared movement
        // visitor has finished using those copied pointers.
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        if (mPassiveRagdolls.contains(ptr.mRef))
            erasePassiveRagdoll(ptr.mRef);
        for (auto& [_, entry] : mPassiveRagdolls)
        {
            if (entry->mShoveTarget == ptr.mRef)
            {
                entry->mShoveTarget = nullptr;
                entry->mShoveAt.reset();
            }
            if (entry->mKickTarget == ptr.mRef)
            {
                entry->mKickTarget = nullptr;
                entry->mKickAim.reset();
            }
        }
        if (auto foundObject = mObjects.find(ptr.mRef); foundObject != mObjects.end())
        {
            mAnimatedObjects.erase(foundObject->second.get());

            mObjects.erase(foundObject);
        }
        else if (auto foundActor = mActors.find(ptr.mRef); foundActor != mActors.end())
        {
            mActors.erase(foundActor);
        }
    }

    void PhysicsSystem::removeProjectile(const int projectileId)
    {
        mPhysicalProjectileIds.erase(projectileId);
        ProjectileMap::iterator foundProjectile = mProjectiles.find(projectileId);
        if (foundProjectile != mProjectiles.end())
            mProjectiles.erase(foundProjectile);
    }

    void PhysicsSystem::updatePtr(const MWWorld::Ptr& old, const MWWorld::Ptr& updated)
    {
        if (auto foundObject = mObjects.find(old.mRef); foundObject != mObjects.end())
            foundObject->second->updatePtr(updated);
        else if (auto foundActor = mActors.find(old.mRef); foundActor != mActors.end())
            foundActor->second->updatePtr(updated);

        if (auto foundRagdoll = mPassiveRagdolls.find(old.mRef); foundRagdoll != mPassiveRagdolls.end())
        {
            foundRagdoll->second->updatePtr(updated);
            foundRagdoll->second->invalidateBalanceSnapshot("actor-pointer-update");
        }

        for (auto& [_, actor] : mActors)
        {
            if (actor->getStandingOnPtr() == old)
                actor->setStandingOnPtr(updated);
        }

        for (auto& [_, projectile] : mProjectiles)
        {
            if (projectile->getCaster() == old)
                projectile->setCaster(updated);
        }
    }

    Actor* PhysicsSystem::getActor(const MWWorld::Ptr& ptr)
    {
        ActorMap::iterator found = mActors.find(ptr.mRef);
        if (found != mActors.end())
            return found->second.get();
        return nullptr;
    }

    const Actor* PhysicsSystem::getActor(const MWWorld::ConstPtr& ptr) const
    {
        ActorMap::const_iterator found = mActors.find(ptr.mRef);
        if (found != mActors.end())
            return found->second.get();
        return nullptr;
    }

    const Object* PhysicsSystem::getObject(const MWWorld::ConstPtr& ptr) const
    {
        ObjectMap::const_iterator found = mObjects.find(ptr.mRef);
        if (found != mObjects.end())
            return found->second.get();
        return nullptr;
    }

    Projectile* PhysicsSystem::getProjectile(int projectileId) const
    {
        ProjectileMap::const_iterator found = mProjectiles.find(projectileId);
        if (found != mProjectiles.end())
            return found->second.get();
        return nullptr;
    }

    void PhysicsSystem::updateScale(const MWWorld::Ptr& ptr)
    {
        if (const auto ragdoll = mPassiveRagdolls.find(ptr.mRef); ragdoll != mPassiveRagdolls.end())
            ragdoll->second->invalidateBalanceSnapshot("actor-scale-update");
        if (auto foundObject = mObjects.find(ptr.mRef); foundObject != mObjects.end())
        {
            float scale = ptr.getCellRef().getScale();
            foundObject->second->setScale(scale);
        }
        else if (auto foundActor = mActors.find(ptr.mRef); foundActor != mActors.end())
        {
            const float referenceScale = ptr.getCellRef().getScale();
            osg::Vec3f adjustedScale(referenceScale, referenceScale, referenceScale);
            ptr.getClass().adjustScale(ptr, adjustedScale, false);
            const bool physicalScaleChanged = adjustedScale != foundActor->second->getScale();
            {
                std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
                if (const auto entry = mPassiveRagdolls.find(ptr.mRef); entry != mPassiveRagdolls.end()
                    && entry->second->mSupportGripEnabled && physicalScaleChanged)
                {
                    entry->second->clearNativeSupportGrip("scale-changed");
                    // The persistent ragdoll is not resized by Actor::updateScale.
                    // Wait for its normal rebuild before accepting COM anchors.
                    // Camera rebuilds reapply the same scale; they must not
                    // invalidate an unchanged physical rig.
                    entry->second->mSupportGripScaleInvalidated = true;
                }
            }
            foundActor->second->updateScale();
        }
    }

    void PhysicsSystem::updateRotation(const MWWorld::Ptr& ptr, osg::Quat rotate)
    {
        if (auto foundObject = mObjects.find(ptr.mRef); foundObject != mObjects.end())
        {
            foundObject->second->setRotation(rotate);
        }
        else if (auto foundActor = mActors.find(ptr.mRef); foundActor != mActors.end())
        {
            if (!foundActor->second->isRotationallyInvariant())
            {
                foundActor->second->setRotation(rotate);
            }
        }
    }

    void PhysicsSystem::updatePosition(const MWWorld::Ptr& ptr)
    {
        if (const auto ragdoll = mPassiveRagdolls.find(ptr.mRef); ragdoll != mPassiveRagdolls.end())
        {
            ragdoll->second->invalidateBalanceSnapshot("actor-position-update");
            // A teleport (door, coc, script) moved the actor but not its
            // powered body, which stayed at the old place and dragged the
            // actor back: through a door into an interior the player landed
            // at the exterior's XY at the interior's height and fell into the
            // void every frame (play 2026-10-01, "can't go into interior
            // cells"). Far from its body, the actor drops the body now and is
            // powered again half a second after it stands at the new place
            // (the swim fallback's resume).
            auto& entry = *ragdoll->second;
            if (entry.mPowered && entry.mRagdoll && entry.mRagdoll->getBodyCount() > 0)
            {
                const osg::Vec3f body = Misc::Convert::toOsg(
                    mPhysicsSystem.GetBodyInterface().GetCenterOfMassPosition(entry.mRagdoll->getBodyId(0)));
                const osg::Vec3f actor = ptr.getRefData().getPosition().asVec3();
                const float distance = osg::Vec2f(body.x() - actor.x(), body.y() - actor.y()).length();
                // 150 (500 until 12-17): a script that moved someone two to
                // seven metres saw them dragged back by their body (FIX-08's
                // target never left its spawn point).
                if (distance > 150.0f || std::abs(body.z() - actor.z()) > 300.0f)
                {
                    Log(Debug::Info) << "RAGDOLL_TELEPORT actor=" << ptr.getCellRef().getRefId()
                                     << " distance=" << distance << " repower=1";
                    removePassiveRagdoll(ptr);
                    mSwimSuspended[ptr.mRef] = -1.0;
                    if (const auto found = mActors.find(ptr.mRef); found != mActors.end())
                        found->second->enableCollisionBody(true);
                }
            }
        }
        if (auto foundObject = mObjects.find(ptr.mRef); foundObject != mObjects.end())
        {
            foundObject->second->updatePosition();
        }
        else if (auto foundActor = mActors.find(ptr.mRef); foundActor != mActors.end())
        {
            foundActor->second->updatePosition();
        }
    }


    void PhysicsSystem::addActor(const MWWorld::Ptr& ptr, VFS::Path::NormalizedView mesh)
    {
        VFS::Path::Normalized animationMesh
            = Misc::ResourceHelpers::correctActorModelPath(mesh, mResourceSystem->getVFS());
        osg::ref_ptr<const Resource::PhysicsShape> shape = mShapeManager->getShape(animationMesh);

        // Try to get shape from basic model as fallback for creatures
        if (!ptr.getClass().isNpc() && shape && shape->mCollisionBox.mExtents.length2() == 0)
        {
            if (animationMesh != mesh)
            {
                shape = mShapeManager->getShape(mesh);
            }
        }

        if (!shape)
            return;

        // check if Actor should spawn above water
        const MWMechanics::MagicEffects& effects = ptr.getClass().getCreatureStats(ptr).getMagicEffects();
        const bool canWaterWalk = effects.getOrDefault(ESM::MagicEffect::WaterWalking).getMagnitude() > 0;

        auto actor = std::make_shared<Actor>(
            ptr, shape, mTaskScheduler.get(), canWaterWalk, Settings::game().mActorCollisionShapeType);

        mActors.emplace(ptr.mRef, std::move(actor));
    }


    int PhysicsSystem::addProjectile(
        const MWWorld::Ptr& caster, const osg::Vec3f& position, VFS::Path::NormalizedView mesh, bool computeRadius)
    {
        osg::ref_ptr<Resource::PhysicsShapeInstance> shapeInstance = mShapeManager->getInstance(mesh);
        assert(shapeInstance);
        float radius = computeRadius ? shapeInstance->mCollisionBox.mExtents.length() / 2.f : 1.f;

        mProjectileId++;

        auto projectile = std::make_shared<Projectile>(caster, position, radius, mTaskScheduler.get(), this);
        mProjectiles.emplace(mProjectileId, std::move(projectile));
        // ProjectileManager passes computeRadius=false for physical projectiles
        // (arrows, bolts, thrown weapons) and true for magic bolts.
        if (!computeRadius)
            mPhysicalProjectileIds.insert(mProjectileId);

        return mProjectileId;
    }

    void PhysicsSystem::setCaster(int projectileId, const MWWorld::Ptr& caster)
    {
        const auto foundProjectile = mProjectiles.find(projectileId);
        assert(foundProjectile != mProjectiles.end());
        auto* projectile = foundProjectile->second.get();

        projectile->setCaster(caster);
    }

    bool PhysicsSystem::toggleCollisionMode()
    {
        ActorMap::iterator found = mActors.find(MWMechanics::getPlayer().mRef);
        if (found != mActors.end())
        {
            bool cmode = found->second->getCollisionMode();
            cmode = !cmode;
            found->second->enableCollisionMode(cmode);
            // NB: Collision body isn't disabled for vanilla TCL compatibility
            return cmode;
        }

        return false;
    }


    void PhysicsSystem::queueObjectMovement(const MWWorld::Ptr& ptr, const osg::Vec3f& velocity)
    {
        ActorMap::iterator found = mActors.find(ptr.mRef);
        if (found == mActors.end())
            return;
        osg::Vec3f total = velocity;
        // A corpse carries its actor; the death clip does not (CORPSE_FOLLOW).
        if (const auto ragdoll = mPassiveRagdolls.find(ptr.mRef);
            ragdoll != mPassiveRagdolls.end() && !ragdoll->second->mPowered && corpseFollow())
            total = osg::Vec3f();
        if (const auto ragdoll = mPassiveRagdolls.find(ptr.mRef); ragdoll != mPassiveRagdolls.end()
            && ragdoll->second->mRagdoll && ragdoll->second->mRagdoll->getSoftRoot().mEnabled
            && ragdoll->second->mRagdoll->isRootKinematic())
        {
            PassiveRagdollEntry& entry = *ragdoll->second;
            // Swimming and levitating use OpenMW's native 3D MovementSolver
            // directly (pitch + yaw + vertical travel); never apply 2D ground
            // momentum clamping, stumble knockback, or downed crawl caps here.
            if (MWBase::World* moveWorld = MWBase::Environment::get().getWorld();
                moveWorld != nullptr && (moveWorld->isSwimming(ptr) || moveWorld->isFlying(ptr)))
            {
                entry.mCapsuleVelocity.reset();
                entry.mCapsuleStepSerial = mJoltStepSerial;
                found->second->setVelocity(total);
                return;
            }
            // The solver rotates this actor-local velocity by the actor's yaw.
            const osg::Quat yaw(ptr.getRefData().getPosition().rot[2], osg::Vec3f(0, 0, -1));
            osg::Vec3f world = yaw * total;
            // Getting up is a crawl (user 2026-09-28: "when standing up movement
            // speed should be fixed to some very slow amount - so it's like the
            // player is crawling trying to get up"): the movement input is scaled
            // while getting up and blending back. OPENMW_RAGDOLL_GETUP_MOVE =
            // share of the speed (1 = unchanged).
            static const auto getUpMove_tuned = RagdollCore::tuned<float>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_GETUP_MOVE");
                const float value = text ? static_cast<float>(std::atof(text)) : 0.15f;
                return std::isfinite(value) ? std::clamp(value, 0.0f, 1.0f) : 0.15f;
            });
            static const auto& getUpMove = getUpMove_tuned.get();
            const bool downedMode = entry.mControllerOutput
                && (entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Falling
                    || entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Fallen
                    || entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp);
            if (entry.mControllerOutput
                && (entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp
                    || entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::BlendBack))
            {
                world.x() *= getUpMove;
                world.y() *= getUpMove;
            }
            const JPH::Vec3 knockback = entry.mSoftRootKnockback;
            world += osg::Vec3f(knockback.GetX(), knockback.GetY(), 0.0f);
            // Suppress capsule jump launches while a drop-roll owns the body or
            // while fallen/getting up: otherwise a jump pressed mid-roll launches
            // the capsule alone (300-460 u up with Jump spells) while the ragdoll
            // ignores mJumpLaunch, then cranes the standing body straight up into
            // the sky when the roll ends.
            if (total.z() > 0.0f && (entry.rollOwnsBody() || downedMode))
            {
                total.z() = 0.0f;
                world.z() = 0.0f;
                entry.mJumpLaunch.reset();
            }
            // Jump launch (user 11-01: the Scroll of Icarian Flight, Fortify
            // Acrobatics 1000, "only move a little forward"): Morrowind's
            // running jump launches as fast forward as up (~2700 u/s each
            // with that scroll); the momentum bound below cut the forward
            // part to the run speed and the flight carried 640 units, not
            // vanilla's ~20000. A launch faster than the capsule already moves
            // by more than a margin passes unbounded into the jump's inertia;
            // the walking velocity the bound follows stays the one before the
            // jump. Ordinary launches (~200 u/s, ~460 at Acrobatics 100) are
            // bounded as before, also while a run is still speeding up.
            // OPENMW_RAGDOLL_JUMP_LAUNCH_KEEPS = margin u/s (0 = off).
            static const auto launchMargin_tuned = RagdollCore::tuned<float>(
                [] { return PassiveRagdollEntry::weaponDriveSetting("OPENMW_RAGDOLL_JUMP_LAUNCH_KEEPS", 300.0f); });
            const float launchMargin = launchMargin_tuned.get();
            const bool launch = total.z() > 0.0f && found->second->getOnGround()
                && !MWBase::Environment::get().getWorld()->isFlying(ptr)
                && !MWBase::Environment::get().getWorld()->isSwimming(ptr);
            if (launch)
                entry.mJumpLaunch = JPH::Vec3(world.x(), world.y(), world.z());
            const float launchSpeed = std::hypot(world.x(), world.y());
            const float walkSpeed
                = entry.mCapsuleVelocity ? std::hypot(entry.mCapsuleVelocity->x(), entry.mCapsuleVelocity->y()) : 0.0f;
            if (launch && launchMargin > 0.0f && launchSpeed > walkSpeed + launchMargin)
            {
                entry.mCapsuleStepSerial = mJoltStepSerial;
                found->second->setVelocity(yaw.inverse() * world);
                return;
            }
            // Physical momentum: bound how fast the capsule's horizontal
            // velocity may change, over the fixed steps since the last call.
            // K2_MOVE_ACCEL (roottarget.hpp): the bound from the actor's Speed.
            static const auto moveAccel_tuned = RagdollCore::tuned([] { return RagdollCore::moveAccelSettings(); });
            const RagdollCore::MoveAccelSettings& moveAccel = moveAccel_tuned.get();
            float limit = entry.mRagdoll->getSoftRoot().mBody.mCapsuleAcceleration;
            if (moveAccel.mLow > 0.0f)
                limit = RagdollCore::moveAcceleration(moveAccel, limit,
                    ptr.getClass().getCreatureStats(ptr).getAttribute(ESM::Attribute::Speed).getModified());
            const float elapsed = static_cast<float>(mJoltStepSerial - entry.mCapsuleStepSerial) * mPhysicsDt;
            entry.mCapsuleStepSerial = mJoltStepSerial;
            if (limit > 0.0f && entry.mCapsuleVelocity && elapsed > 0.0f && elapsed < 0.25f)
            {
                osg::Vec3f change(world.x() - entry.mCapsuleVelocity->x(), world.y() - entry.mCapsuleVelocity->y(), 0.0f);
                const float maximum = limit * elapsed;
                if (change.length() > maximum)
                {
                    change *= maximum / change.length();
                    world.x() = entry.mCapsuleVelocity->x() + change.x();
                    world.y() = entry.mCapsuleVelocity->y() + change.y();
                }
            }
            entry.mCapsuleVelocity = osg::Vec3f(world.x(), world.y(), 0.0f);
            total = yaw.inverse() * world;
        }
        found->second->setVelocity(total);
    }

    void PhysicsSystem::updateAnimatedCollisionShape(const MWWorld::Ptr& ptr)
    {
        auto foundObject = mObjects.find(ptr.mRef);
        if (foundObject == mObjects.end())
            return;

        Object* object = foundObject->second.get();
        auto animatedObject = mAnimatedObjects.find(object);
        if (animatedObject == mAnimatedObjects.end())
            return;

        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        animatedObject->second = object->animateCollisionShapes();
    }

    void PhysicsSystem::clearQueuedMovement()
    {
        for (const auto& [_, actor] : mActors)
        {
            actor->setVelocity(osg::Vec3f());
            actor->setInertialForce(osg::Vec3f());
        }
    }

    void PhysicsSystem::prepareSimulation(bool willSimulate, std::vector<Simulation>& simulations)
    {
        assert(simulations.empty());
        simulations.reserve(mActors.size() + mProjectiles.size());
        const MWBase::World* world = MWBase::Environment::get().getWorld();
        for (const auto& [ref, physicActor] : mActors)
        {
            if (!physicActor->isActive())
                continue;

            auto ptr = physicActor->getPtr();
            if (!ptr.getClass().isMobile(ptr))
                continue;
            float waterlevel = -std::numeric_limits<float>::max();
            const MWWorld::CellStore* cell = ptr.getCell();
            if (cell->getCell()->hasWater())
                waterlevel = cell->getWaterLevel();

            const auto& stats = ptr.getClass().getCreatureStats(ptr);
            const MWMechanics::MagicEffects& effects = stats.getMagicEffects();

            bool waterCollision = false;
            if (cell->getCell()->hasWater() && effects.getOrDefault(ESM::MagicEffect::WaterWalking).getMagnitude() > 0)
            {
                if (physicActor->getCollisionMode()
                    || !world->isUnderwater(ptr.getCell(), ptr.getRefData().getPosition().asVec3()))
                    waterCollision = true;
            }

            physicActor->setCanWaterWalk(waterCollision);

            // Slow fall reduces fall speed by a factor of (effect magnitude / 200)
            const float slowFall
                = 1.f - std::clamp(effects.getOrDefault(ESM::MagicEffect::SlowFall).getMagnitude() * 0.005f, 0.f, 1.f);
            const bool isPlayer = ptr == world->getPlayerConstPtr();
            const bool godmode = isPlayer && world->getGodModeState();
            const bool inert = stats.isDead()
                || (!godmode && stats.getMagicEffects().getOrDefault(ESM::MagicEffect::Paralyze).getModifier() > 0);

            simulations.emplace_back(ActorSimulation{
                physicActor, ActorFrameData{ *physicActor, inert, waterCollision, slowFall, waterlevel, isPlayer } });

            // Powered kinematic bodies buffer a requested jump through a short
            // crouch: hold the movement request while the ragdoll dips, then
            // release it so the takeoff follows the anticipation.
            if (willSimulate && mPassiveRagdollProfile
                && mPassiveRagdollProfile->mActiveController.mLocomotionRoute
                    == RagdollCore::LocomotionRoute::KinematicRoot)
            {
                const auto ragdollEntry = mPassiveRagdolls.find(ptr.mRef);
                if (ragdollEntry != mPassiveRagdolls.end() && ragdollEntry->second->mPowered)
                {
                    auto& entry = *ragdollEntry->second;
                    auto& movement = ptr.getClass().getMovementSettings(ptr);
                    // A body that is getting up must not walk at the same
                    // time: the locomotion request drags the actor (and the
                    // animation-owned root) out from under the get-up clip,
                    // the rise fails and the body falls again. Hold every
                    // movement channel until the recovery hands back to
                    // standing.
                    if (entry.mControllerOutput
                        && (entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp
                            || entry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::BlendBack))
                    {
                        movement.mPosition[0] = movement.mPosition[1] = movement.mPosition[2] = 0.0f;
                        handleJump(ptr);
                        continue;
                    }
                    // The active body does not buffer the jump into a crouch:
                    // the capsule launched at once regardless, the crouch pulled
                    // the body's target 14 units down while the capsule rose,
                    // and the body stayed on the floor then was flung up late
                    // (play test 2026-09-24 M8 "jumping has no animation").
                    if (entry.mRagdoll->getSoftRoot().mEnabled)
                    {
                        entry.mJumpAnticipation = 0.0f;
                        entry.mJumpReleasePending = false;
                        if (movement.mPosition[2] != 0 && (entry.mSoftRootJumpWindow <= 0.0f || physicActor->getOnGround()))
                        {
                            entry.mSoftRootJumpWindow = 0.8f;
                            entry.mJumpCommanded = 1.2f;
                        }
                    }
                    else if (entry.mJumpAnticipation > 0.0f)
                        movement.mPosition[2] = 0;
                    else if (entry.mJumpReleasePending)
                    {
                        movement.mPosition[2] = 1;
                        entry.mJumpReleasePending = false;
                    }
                    else if (movement.mPosition[2] != 0 && entry.mJumpCrouch <= 0.0f
                        && !entry.mRagdoll->getSoftRoot().mEnabled)
                    {
                        entry.mJumpAnticipation
                            = mPassiveRagdollProfile->mActiveController.mKinematicRootJumpAnticipation;
                        movement.mPosition[2] = 0;
                    }
                }
            }

            // if the simulation will run, a jump request will be fulfilled. Update mechanics accordingly.
            if (willSimulate)
                handleJump(ptr);
        }
    }


    void PhysicsSystem::updatePtrHolders()
    {
        for (auto& [_, object] : mObjects)
            object->commitPositionChange();
    }

    void PhysicsSystem::moveActors()
    {
        auto* player = getActor(MWMechanics::getPlayer());
        const auto world = MWBase::Environment::get().getWorld();
        const auto rootPosition = [this](const Actor& actor) -> osg::Vec3f {
            const auto ragdoll = mPassiveRagdolls.find(actor.getPtr().mRef);
            if (ragdoll != mPassiveRagdolls.end() && ragdoll->second->mPowered
                && ragdoll->second->mRagdoll
                // Only a released root owns the position. While the root is
                // kinematic the actor's own movement (player input or AI)
                // owns it; publishing the ragdoll reference instead pinned
                // every powered NPC in place, because the reference is taken
                // from the actor and the loop never advanced.
                && !ragdoll->second->mRagdoll->isRootKinematic())
            {
                // The rendered model pose is rebased to this reference. The
                // ordinary movement scheduler can still publish a cached root
                // on frames without a Jolt step; using it would translate the
                // whole skeleton back toward its pre-fall position.
                return Misc::Convert::toOsg(ragdoll->second->mRagdoll->getReferencePosition());
            }
            return actor.getSimulationPosition();
        };

        // copy new ptr position in temporary vector. player is handled separately as its movement might change active
        // cell.
        mActorsPositions.clear();
        if (!mActors.empty())
            mActorsPositions.reserve(mActors.size() - 1);
        for (const auto& [ptr, physicActor] : mActors)
        {
            if (physicActor.get() == player)
                continue;
            mActorsPositions.emplace_back(physicActor->getPtr(), rootPosition(*physicActor));
        }

        for (const auto& [ptr, pos] : mActorsPositions)
            world->moveObject(ptr, pos, false, false);

        if (player != nullptr)
            world->moveObject(player->getPtr(), rootPosition(*player), false, false);
    }

    namespace
    {
        // Reference loops (tools-workspace/mixamo/reference_loops.py): in-place
        // joint tracks in the character frame (x right, y forward, z up,
        // metres, floor at 0), the left lift frame lined up with Footfall's
        // clock 0.
        struct ReferenceLoop
        {
            int mFrames = 0;
            float mFps = 30.0f, mLeg = 0.9f;
            int mLiftFrame = 0;
            std::vector<std::array<osg::Vec3f, 18>> mPoses;
        };

        const std::map<std::string, ReferenceLoop>& referenceLoops()
        {
            static const auto loops_tuned = RagdollCore::tuned<std::map<std::string, ReferenceLoop>>([] {
                std::map<std::string, ReferenceLoop> result;
                const std::filesystem::path ragdollDir = PhysicsSystem::resolveRagdollDirectory();
                if (ragdollDir.empty())
                    return result;
                std::ifstream in(ragdollDir / "reference-loops.txt");
                std::string text;
                ReferenceLoop* current = nullptr;
                int remaining = 0;
                while (std::getline(in, text))
                {
                    if (text.empty() || text[0] == '#')
                        continue;
                    std::istringstream row(text);
                    if (text.rfind("clip ", 0) == 0)
                    {
                        std::string word, key;
                        ReferenceLoop loop;
                        row >> word >> key >> loop.mFrames >> loop.mFps >> loop.mLeg >> loop.mLiftFrame;
                        current = &(result[key] = loop);
                        remaining = loop.mFrames;
                        continue;
                    }
                    if (!current || remaining <= 0)
                        continue;
                    std::array<osg::Vec3f, 18> pose;
                    for (auto& joint : pose)
                        row >> joint.x() >> joint.y() >> joint.z();
                    current->mPoses.push_back(pose);
                    --remaining;
                }
                return result;
            });
            static const auto& loops = loops_tuned.get();
            return loops;
        }

        template <class Line>
        void drawReferenceGhost(const PassiveRagdollEntry& entry, const MWWorld::Ptr& ptr, Line&& line)
        {
            if (!entry.mRagdoll || !entry.mLeftLeg || !entry.mRightLeg)
                return;
            const auto& loops = referenceLoops();
            const ESM::Position& position = ptr.getRefData().getPosition();
            const float yaw = position.rot[2];
            const osg::Vec3f forward(std::sin(yaw), std::cos(yaw), 0.0f);
            const osg::Vec3f right(std::cos(yaw), -std::sin(yaw), 0.0f);
            const osg::Vec3f up(0.0f, 0.0f, 1.0f);
            const JPH::Vec3 velocity = entry.mTargetHorizontalVelocity;
            const osg::Vec3f move(velocity.GetX(), velocity.GetY(), 0.0f);
            const float speed = move.length();
            // Which loop: walk or run, direction against the facing, armed or not.
            const float along = move * forward, across = move * right;
            std::string direction = "fwd";
            bool reversed = false;
            if (speed > 15.0f)
            {
                const float angle = std::atan2(across, along) * 180.0f / osg::PIf;
                if (std::abs(angle) > 135.0f)
                    direction = "back";
                else if (angle > 45.0f)
                    direction = "right";
                else if (angle < -45.0f)
                    direction = "left";
            }
            const bool armed = ptr.getClass().getCreatureStats(ptr).getDrawState() == MWMechanics::DrawState::Weapon
                && entry.mWeapon && entry.mWeapon->mAttached;
            const std::string gait = speed > 170.0f ? "run" : "walk";
            std::string key = std::string(armed ? "armed" : "") + gait + "_" + direction;
            if (!loops.count(key))
                key = gait + "_" + direction;
            if (!loops.count(key) && direction == "back")
            {
                key = gait + "_fwd";
                reversed = true;
            }
            if (!loops.count(key))
                key = "walk_fwd";
            const auto found = loops.find(key);
            if (found == loops.end() || found->second.mPoses.empty())
                return;
            const ReferenceLoop& loop = found->second;
            // Scale to the player's leg (hip to ankle).
            const auto geometry = entry.mRagdoll->getHingeLegGeometry(
                entry.mLeftLeg->mHip, entry.mLeftLeg->mKnee, entry.mLeftLeg->mFoot);
            const float legUnits = geometry ? geometry->mUpperOffset.Length() + geometry->mLowerOffset.Length() : 72.0f;
            const float scale = legUnits / std::max(loop.mLeg, 0.1f);
            // Phase: Footfall's clock while stepping (0 = left lift), else the loop's own time.
            static float freeTime = 0.0f;
            freeTime += 1.0f / 60.0f;
            float phase = entry.mFootfallLibrary && entry.mFootfallLibrary->walking()
                ? entry.mFootfallLibrary->clock()
                : std::fmod(freeTime * loop.mFps / loop.mFrames, 1.0f);
            if (reversed)
                phase = 1.0f - phase;
            float frame = loop.mLiftFrame + phase * loop.mFrames;
            frame = std::fmod(frame, static_cast<float>(loop.mFrames));
            const int a = static_cast<int>(frame) % loop.mFrames;
            const int b = (a + 1) % loop.mFrames;
            const float t = frame - std::floor(frame);
            const osg::Vec3f floor(position.pos[0], position.pos[1], position.pos[2]);
            std::array<osg::Vec3f, 18> world;
            for (std::size_t j = 0; j < world.size(); ++j)
            {
                const osg::Vec3f p = loop.mPoses[a][j] * (1.0f - t) + loop.mPoses[b][j] * t;
                world[j] = floor + (right * p.x() + forward * p.y() + up * p.z()) * scale;
            }
            const osg::Vec4f white(1, 1, 1, 1), leftTint(0.75f, 0.85f, 1, 1);
            static const std::array<std::array<int, 2>, 17> bones{ { { 0, 1 }, { 1, 2 }, { 2, 3 }, { 0, 4 },
                { 4, 5 }, { 5, 6 }, { 6, 7 }, { 0, 8 }, { 8, 9 }, { 9, 10 }, { 10, 11 }, { 1, 12 }, { 12, 13 },
                { 13, 14 }, { 1, 15 }, { 15, 16 }, { 16, 17 } } };
            for (const auto& bone : bones)
            {
                const bool left = (bone[1] >= 4 && bone[1] <= 7) || (bone[1] >= 12 && bone[1] <= 14);
                line(world[bone[0]], world[bone[1]], left ? leftTint : white);
            }
            // The physical legs, green, over it.
            const osg::Vec4f green(0.2f, 1, 0.3f, 1);
            if (entry.mPelvisBodyIndex)
                for (const auto* leg : { &*entry.mLeftLeg, &*entry.mRightLeg })
                {
                    std::optional<osg::Vec3f> previous;
                    for (const std::size_t body : { *entry.mPelvisBodyIndex, leg->mHip, leg->mKnee, leg->mFoot })
                    {
                        const auto at = entry.mRagdoll->getWorldBodyPosition(entry.mCurrentPhysicsPose, body);
                        if (!at)
                            break;
                        const osg::Vec3f p = Misc::Convert::toOsg(*at);
                        if (previous)
                            line(*previous, p, green);
                        previous = p;
                    }
                }
        }

        // The vanilla animation pose (the captured motor target; the legs'
        // stepping targets live in a separate drive pose) as a white stick
        // figure, left side tinted, and the physical body in green over it.
        template <class Line>
        void drawVanillaSkeleton(const PassiveRagdollEntry& entry, Line&& line)
        {
            if (!entry.mRagdoll || !entry.mRuntimeProfile)
                return;
            const auto& bodies = entry.mRuntimeProfile->mBodies;
            std::map<std::string, std::size_t> index;
            for (std::size_t i = 0; i < bodies.size(); ++i)
                index[bodies[i].mName] = i;
            const osg::Vec4f white(1, 1, 1, 1), leftTint(0.75f, 0.85f, 1, 1), green(0.2f, 1, 0.3f, 1);
            const auto at = [&](const RagdollCore::RagdollPose& pose, std::size_t body) -> std::optional<osg::Vec3f> {
                const auto p = entry.mRagdoll->getWorldBodyPosition(pose, body);
                if (!p)
                    return std::nullopt;
                return Misc::Convert::toOsg(*p);
            };
            for (std::size_t i = 0; i < bodies.size(); ++i)
            {
                if (!bodies[i].mParentBody)
                    continue;
                const auto parent = index.find(*bodies[i].mParentBody);
                if (parent == index.end())
                    continue;
                const bool left = bodies[i].mName.rfind("left_", 0) == 0;
                if (entry.mMotorTargetCaptured)
                    if (const auto a = at(entry.mMotorTargetPose, parent->second))
                        if (const auto b = at(entry.mMotorTargetPose, i))
                            line(*a, *b, left ? leftTint : white);
                if (entry.mCurrentPhysicsPoseCaptured)
                    if (const auto a = at(entry.mCurrentPhysicsPose, parent->second))
                        if (const auto b = at(entry.mCurrentPhysicsPose, i))
                            line(*a, *b, green);
            }
        }
    }

    void PhysicsSystem::debugDraw()
    {
        if (ManualDiagnostics::recorder().enabled())
        {
            const auto status = ManualDiagnostics::recorder().status();
            std::vector<MWRender::JoltDebugDrawer::ObservationLine> lines;
            const auto& frame = status.frame;
            const auto line = [&](const osg::Vec3f& a, const osg::Vec3f& b, const osg::Vec4f& color) {
                lines.push_back({ a, b, color });
            };
            const osg::Vec4f cyan(0, 0.85f, 1, 1), purple(0.85f, 0.35f, 1, 1), yellow(1, 1, 0, 1);
            // Modes 1 ("vanilla") and 2 ("targets"): the whole vanilla pose as
            // lines with the physical body over it, drawn like the reference
            // (user 2026-09-27/28: "the first V press to have the vanilla
            // morrowind animation as lines"; the recorder's frame has the torso
            // and arms only, which left the legs out).
            if (status.mode == 1 || status.mode == 2)
            {
                const MWWorld::Ptr playerPtr = MWMechanics::getPlayer();
                if (!playerPtr.isEmpty())
                    if (const auto found = mPassiveRagdolls.find(playerPtr.mRef); found != mPassiveRagdolls.end())
                        drawVanillaSkeleton(*found->second, line);
            }
            if (status.mode > 1)
                for (const auto& body : frame.bodies)
                {
                    const osg::Vec4f physical = body.utilization < 0 ? osg::Vec4f(0.5f, 0.5f, 0.5f, 1)
                        : osg::Vec4f(std::clamp(body.utilization, 0.0f, 1.0f),
                            1 - std::clamp(body.utilization, 0.0f, 1.0f), 0.15f, 1);
                    if (body.parent >= 0 && static_cast<std::size_t>(body.parent) < frame.bodies.size())
                    {
                        const auto& parent = frame.bodies[body.parent];
                        if (body.animationValid && parent.animationValid) line(parent.animation, body.animation, cyan);
                        if (body.commandValid && parent.commandValid) line(parent.command, body.command, purple);
                        if (body.physicalValid && parent.physicalValid) line(parent.physical, body.physical, physical);
                    }
                    if (body.name == "weapon")
                    {
                        const auto axis = frame.weaponAxis * (0.5f * frame.weaponLength);
                        if (body.animationValid) line(body.animation - body.animationRotation * axis,
                            body.animation + body.animationRotation * axis, cyan);
                        if (body.commandValid) line(body.command - body.commandRotation * axis,
                            body.command + body.commandRotation * axis, purple);
                        if (body.physicalValid) line(body.physical - body.physicalRotation * axis,
                            body.physical + body.physicalRotation * axis, physical);
                    }
                    if (status.mode == 2 && (body.name == "left_hand" || body.name == "right_hand"))
                    {
                        const int side = body.name == "left_hand" ? 0 : 1;
                        if (frame.handError[side] >= 0)
                        {
                            const auto p = frame.targets[side];
                            if (body.physicalValid) line(body.physical, p, yellow);
                            for (int axis = 0; axis < 3; ++axis)
                            {
                                osg::Vec3f offset; offset[axis] = 2;
                                line(p - offset, p + offset, yellow);
                            }
                        }
                    }
                }
            // Mode 3, "reference": the downloaded loop the legs follow, as a
            // white stick figure standing where the player stands, scaled to
            // its legs and stepping on Footfall's clock, with the physical legs
            // in green over it (user 2026-09-27: "put them as reference in the
            // game like some sort of loop ... so I can compare"). Loops from
            // tools-workspace/mixamo/reference_loops.py, next to the settings.
            if (status.mode == 3)
            {
                const MWWorld::Ptr playerPtr = MWMechanics::getPlayer();
                if (!playerPtr.isEmpty())
                    if (const auto found = mPassiveRagdolls.find(playerPtr.mRef); found != mPassiveRagdolls.end())
                        drawReferenceGhost(*found->second, playerPtr, line);
            }
            // Aim marker (aiming review 2026-09-30), any mode, weapon drawn:
            // an orange cross where a click aims the blade's sweet spot - the
            // crosshair at the depth of what it is on (a target out of reach
            // is swapped for the crosshair at the sweet spot's reach).
            // OPENMW_RAGDOLL_AIM_MARKER=1.
            static const auto aimMarker_tuned = RagdollCore::tuned<bool>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_AIM_MARKER");
                return text && std::atoi(text) != 0;
            });
            static const auto& aimMarker = aimMarker_tuned.get();
            if (aimMarker && frame.aimValid && frame.drawState == 1)
            {
                const osg::Vec4f orange(1, 0.55f, 0.1f, 1);
                for (int axis = 0; axis < 3; ++axis)
                {
                    osg::Vec3f offset;
                    offset[axis] = 4;
                    line(frame.aimPoint - offset, frame.aimPoint + offset, orange);
                }
            }
            mJoltDebugDrawer->setObservationLines(lines);
        }
        if (mDebugDrawEnabled)
        {
            std::vector<std::pair<osg::Vec3f, osg::Vec3f>> targetLines;
            for (const auto& [_, entry] : mPassiveRagdolls)
            {
                if (!entry->mCurrentPhysicsPoseCaptured)
                    continue;
                const std::size_t bodyCount = entry->mRagdoll->getBodyCount();
                for (std::size_t i = 0; i < bodyCount; ++i)
                {
                    const auto target = entry->mRagdoll->getWorldBodyPosition(entry->mTransitionSourcePose, i);
                    const auto physics = entry->mRagdoll->getWorldBodyPosition(entry->mCurrentPhysicsPose, i);
                    if (target && physics)
                        targetLines.emplace_back(Misc::Convert::toOsg(*target), Misc::Convert::toOsg(*physics));
                }
            }
            mJoltDebugDrawer->setRagdollTargetLines(std::move(targetLines));
            mTaskScheduler->debugDraw();
        }
    }

    bool PhysicsSystem::isActorStandingOn(const MWWorld::Ptr& actor, const MWWorld::ConstPtr& object) const
    {
        const auto physActor = mActors.find(actor.mRef);
        if (physActor != mActors.end())
            return physActor->second->getStandingOnPtr() == object;
        return false;
    }

    void PhysicsSystem::getActorsStandingOn(const MWWorld::ConstPtr& object, std::vector<MWWorld::Ptr>& out) const
    {
        for (const auto& [_, actor] : mActors)
        {
            if (actor->getStandingOnPtr() == object)
                out.emplace_back(actor->getPtr());
        }
    }

    bool PhysicsSystem::isObjectCollidingWith(const MWWorld::ConstPtr& object, ScriptedCollisionType type) const
    {
        auto found = mObjects.find(object.mRef);
        if (found != mObjects.end())
            return found->second->collidedWith(type);
        return false;
    }

    void PhysicsSystem::getActorsCollidingWith(const MWWorld::ConstPtr& object, std::vector<MWWorld::Ptr>& out) const
    {
        std::vector<MWWorld::Ptr> collisions
            = getCollisions(object, Layers::WORLD, Layers::ACTOR | Layers::POWERED_ACTOR);
        out.insert(out.end(), collisions.begin(), collisions.end());
    }

    void PhysicsSystem::disableWater()
    {
        if (mWaterEnabled)
        {
            mWaterEnabled = false;
            updateWater();
        }
    }

    void PhysicsSystem::enableWater(float height)
    {
        if (!mWaterEnabled || mWaterHeight != height)
        {
            mWaterEnabled = true;
            mWaterHeight = height;
            updateWater();
        }
    }

    void PhysicsSystem::setWaterHeight(float height)
    {
        if (mWaterHeight != height)
        {
            mWaterHeight = height;
            updateWater();
        }
    }

    void PhysicsSystem::updateWater()
    {
        if (!mWaterEnabled)
        {
            mWaterInstance.reset();
            return;
        }

        mWaterInstance = std::make_unique<MWWater>(mTaskScheduler.get(), mWaterHeight);
    }

    bool PhysicsSystem::isAreaOccupiedByOtherActor(const osg::Vec3f& position, const float radius,
        std::span<const MWWorld::ConstPtr> ignore, std::vector<MWWorld::Ptr>* occupyingActors) const
    {
        // Build list of ignored body IDs from theire actor ptrs
        std::vector<JPH::BodyID> ignoredObjects;
        ignoredObjects.reserve(ignore.size());
        for (const auto& v : ignore)
            if (const auto it = mActors.find(v.mRef); it != mActors.end())
                ignoredObjects.push_back(it->second->getPhysicsBody());
        std::sort(ignoredObjects.begin(), ignoredObjects.end());
        ignoredObjects.erase(std::unique(ignoredObjects.begin(), ignoredObjects.end()), ignoredObjects.end());

        // Define a tiny private class here as its not used anywhere else
        class AreaActorCollector : public JPH::CollideShapeBodyCollector
        {
        public:
            AreaActorCollector(const JPH::PhysicsSystem* inSystem, std::vector<JPH::BodyID>* ignoredBodies,
                std::vector<MWWorld::Ptr>* occupiedResult)
                : mSystem(inSystem)
                , mIgnoredBodies(ignoredBodies)
                , mOccupiedResult(occupiedResult)
            {
            }

            virtual void AddHit(const JPH::BodyID& inBodyID) override
            {
                // Check if we should ignore this body
                if (std::binary_search(mIgnoredBodies->begin(), mIgnoredBodies->end(), inBodyID))
                    return;

                // Bool-only callers need to know just if any actor occupies the area.
                if (mOccupiedResult == nullptr)
                {
                    mHasHit = true;
                    ForceEarlyOut();
                    return;
                }

                // If an output array is specified, get body ptrholder
                if (mOccupiedResult)
                {
                    JPH::BodyLockRead lock(mSystem->GetBodyLockInterface(), inBodyID);
                    if (lock.Succeeded())
                    {
                        const JPH::Body& body = lock.GetBody();
                        if (PtrHolder* holder = Misc::Convert::toPointerFromUserData<PtrHolder>(body.GetUserData()))
                            mOccupiedResult->push_back(holder->getPtr());
                    }
                }

                mHasHit = true;
            }

            bool hasHit() { return mHasHit; }

        private:
            const JPH::PhysicsSystem* mSystem;
            std::vector<JPH::BodyID>* mIgnoredBodies;
            std::vector<MWWorld::Ptr>* mOccupiedResult;
            bool mHasHit = false;
        };

        // Setup collector and collide body AABBs by the input sphere
        AreaActorCollector collector(&mPhysicsSystem, &ignoredObjects, occupyingActors);
        JPH::DefaultBroadPhaseLayerFilter broadphaseLayerFilter
            = mPhysicsSystem.GetDefaultBroadPhaseLayerFilter(Layers::ACTOR | Layers::POWERED_ACTOR);
        mPhysicsSystem.GetBroadPhaseQuery().CollideSphere(Misc::Convert::toJolt<JPH::Vec3>(position), radius, collector,
            broadphaseLayerFilter, JPH::SpecifiedObjectLayerFilter(Layers::ACTOR | Layers::POWERED_ACTOR));

        return collector.hasHit();
    }

    void PhysicsSystem::reportStats(unsigned int frameNumber, osg::Stats& stats) const
    {
        stats.setAttribute(frameNumber, "Physics Actors", static_cast<double>(mActors.size()));
        stats.setAttribute(frameNumber, "Physics Objects", static_cast<double>(mObjects.size()));
        stats.setAttribute(frameNumber, "Physics Projectiles", static_cast<double>(mProjectiles.size()));
        stats.setAttribute(frameNumber, "Physics HeightFields", static_cast<double>(mHeightFields.size()));
    }

    void PhysicsSystem::reportCollision(const osg::Vec3f& position, const osg::Vec3f& normal)
    {
        if (mDebugDrawEnabled)
            mJoltDebugDrawer->addCollision(position, normal);
    }

    const JPH::BodyLockInterfaceLocking& PhysicsSystem::getBodyLockInterface() const
    {
        return mPhysicsSystem.GetBodyLockInterface();
    }

    const JPH::BodyInterface& PhysicsSystem::getBodyInterface() const
    {
        return mPhysicsSystem.GetBodyInterface();
    }

    ActorFrameData::ActorFrameData(
        Actor& actor, bool inert, bool waterCollision, float slowFall, float waterlevel, bool isPlayer)
        : mPosition()
        , mIsOnGround(actor.getOnGround())
        , mIsOnSlope(actor.getOnSlope())
        , mWalkingOnWater(false)
        , mInert(inert)
        , mPhysicsBody(actor.getPhysicsBody())
        , mSwimLevel(waterlevel
              - (actor.getRenderingHalfExtents().z() * 2
                  * MWBase::Environment::get()
                      .getESMStore()
                      ->get<ESM::GameSetting>()
                      .find("fSwimHeightScale")
                      ->mValue.getFloat()))
        , mSlowFall(slowFall)
        , mRotation()
        , mMovement(actor.velocity())
        , mWaterlevel(waterlevel)
        , mHalfExtentsZ(actor.getHalfExtents().z())
        , mOldHeight(0)
        , mStuckFrames(0)
        , mFlying(MWBase::Environment::get().getWorld()->isFlying(actor.getPtr()))
        , mWasOnGround(actor.getOnGround())
        , mIsAquatic(actor.getPtr().getClass().isPureWaterCreature(actor.getPtr()))
        , mWaterCollision(waterCollision)
        , mSkipCollisionDetection(!actor.getCollisionMode())
        , mIsPlayer(isPlayer)
        , mCollisionMask(actor.getCollisionMask())
    {
    }

    WorldFrameData::WorldFrameData()
        : mIsInStorm(MWBase::Environment::get().getWorld()->isInStorm())
        , mStormDirection(MWBase::Environment::get().getWorld()->getStormDirection())
    {
    }

    LOSRequest::LOSRequest(const std::weak_ptr<Actor>& a1, const std::weak_ptr<Actor>& a2)
        : mResult(false)
        , mStale(false)
        , mAge(0)
    {
        // we use raw actor pointer pair to uniquely identify request
        // sort the pointer value in ascending order to not duplicate equivalent requests, eg. getLOS(A, B) and
        // getLOS(B, A)
        auto* raw1 = a1.lock().get();
        auto* raw2 = a2.lock().get();
        assert(raw1 != raw2);
        if (raw1 < raw2)
        {
            mActors = { a1, a2 };
            mRawActors = { raw1, raw2 };
        }
        else
        {
            mActors = { a2, a1 };
            mRawActors = { raw2, raw1 };
        }
    }

    bool operator==(const LOSRequest& lhs, const LOSRequest& rhs) noexcept
    {
        return lhs.mRawActors == rhs.mRawActors;
    }
}
