#include "ragdollentryincludes.hpp"

#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>

#include <components/sceneutil/visitor.hpp>

namespace MWPhysics
{
    // BUILD_FRAMES' reframe waits until the body is out of its fight (no
    // swing, press, AI strike or guard). OPENMW_RAGDOLL_REFRAME_IDLE=0 = as before.
    bool reframeIdleOnly()
    {
        return RagdollCore::diagnosticsConfig().mReframeIdleOnly;
    }

    // Soft root (wobbly body) settings. Temporary environment switches for
    // tuning; they move into the ragdoll settings file once tuned.
    //   OPENMW_RAGDOLL_SOFT_ROOT=1
    //   OPENMW_RAGDOLL_SOFT_ROOT_HZ=horizontal,vertical,yaw,tilt
    //   OPENMW_RAGDOLL_SOFT_ROOT_CAP=horizontal,up,down,yawTorque,tiltTorque (x body weight)
    //   OPENMW_RAGDOLL_SOFT_ROOT_ZETA=damping ratio
    //   OPENMW_RAGDOLL_SOFT_ROOT_WEIGHT=gravity support (x body weight)
    //   OPENMW_RAGDOLL_SOFT_ROOT_RADIUS=gyration radius (units)
    //   OPENMW_RAGDOLL_SOFT_ROOT_HIT=zeroAt,recoveryPerSecond,floor,toppleUpDot
    //   OPENMW_RAGDOLL_SOFT_ROOT_INERTIA=maximum target acceleration (u/s^2, 0 = off)
    float softRootInertiaSettings()
    {
        return RagdollCore::locomotionTuningConfig().mSoftRootInertia;
    }

    //   OPENMW_RAGDOLL_SOFT_ROOT_YIELD=deadZone,gain,maximumSpeed
    const SoftRootYieldSettings& softRootYieldSettings()
    {
        return RagdollCore::locomotionTuningConfig().mSoftRootYield;
    }

    // The engine's data files, for the active body settings below.
    const VFS::Manager* gRagdollDataFiles = nullptr;

    // Active body (soft root) settings: OPENMW_RAGDOLL_SOFT_ROOT=1 enables it;
    // OPENMW_RAGDOLL_ACTIVE_BODY names the settings file (key = value lines,
    // see files/data/ragdoll/active-body.cfg). Read once at startup.
    // Without that path the game's own data file ragdoll/active-body.cfg is
    // read, as the profile is (W1, 11-03: only the launcher named the file, so
    // every scripted test ran the code's root - damping 1 against 2, no ground
    // routing against 0.8, no pelvis anchor - while the player's game ran the
    // file's). The same for footfall-gaits.cfg (passiveragdollentry.inl).
    // OPENMW_RAGDOLL_DATA_FILES=1 (unset = the code's values, no gait table).
    const RagdollCore::PassiveRagdoll::SoftRootSettings& softRootSettings()
    {
        static const auto settings_tuned = RagdollCore::tuned<RagdollCore::PassiveRagdoll::SoftRootSettings>([] {
            RagdollCore::PassiveRagdoll::SoftRootSettings s;
            const auto& loco = RagdollCore::locomotionTuningConfig();
            s.mEnabled = loco.mSoftRootEnabled;
            if (const char* path = RagdollCore::tuningText("OPENMW_RAGDOLL_ACTIVE_BODY"))
            {
                for (const std::string& problem : s.mBody.load(path))
                    Log(Debug::Warning) << "Active body settings: " << problem;
                Log(Debug::Info) << "Active body settings loaded from " << path;
            }
            else if (const std::filesystem::path ragdollDir = PhysicsSystem::resolveRagdollDirectory(); !ragdollDir.empty())
            {
                std::error_code ec;
                const std::filesystem::path candidate = ragdollDir / "active-body.cfg";
                if (std::filesystem::is_regular_file(candidate, ec))
                {
                    std::ifstream stream(candidate);
                    for (const std::string& problem : s.mBody.load(stream, "ragdoll/active-body.cfg"))
                        Log(Debug::Warning) << "Active body settings: " << problem;
                    Log(Debug::Info) << "Active body settings loaded from " << candidate;
                }
                else if (loco.mUseDataFiles && gRagdollDataFiles
                         && gRagdollDataFiles->exists(VFS::Path::NormalizedView("ragdoll/active-body.cfg")))
                {
                    Files::IStreamPtr stream
                        = gRagdollDataFiles->get(VFS::Path::NormalizedView("ragdoll/active-body.cfg"));
                    for (const std::string& problem : s.mBody.load(*stream, "ragdoll/active-body.cfg"))
                        Log(Debug::Warning) << "Active body settings: " << problem;
                    Log(Debug::Info) << "Active body settings loaded from the data files (ragdoll/active-body.cfg)";
                }
            }
            else if (loco.mUseDataFiles && gRagdollDataFiles
                     && gRagdollDataFiles->exists(VFS::Path::NormalizedView("ragdoll/active-body.cfg")))
            {
                Files::IStreamPtr stream = gRagdollDataFiles->get(VFS::Path::NormalizedView("ragdoll/active-body.cfg"));
                for (const std::string& problem : s.mBody.load(*stream, "ragdoll/active-body.cfg"))
                    Log(Debug::Warning) << "Active body settings: " << problem;
                Log(Debug::Info) << "Active body settings loaded from the data files (ragdoll/active-body.cfg)";
            }
            return s;
        });
        return settings_tuned.get();
    }

    const RagdollCore::ActiveBodySettings& softRootHitSettings()
    {
        return softRootSettings().mBody;
    }
    std::string_view recoveryDirectionName(RagdollCore::RecoveryDirection direction)
    {
        switch (direction)
        {
            case RagdollCore::RecoveryDirection::FaceUp:
                return "face_up";
            case RagdollCore::RecoveryDirection::FaceDown:
                return "face_down";
        }
        return "unknown";
    }

    // Diagnostic: force every get-up to use one animation, so the two can be
    // compared on the same fall instead of whichever the noise picked.
    std::optional<RagdollCore::RecoveryDirection> gForcedRecoveryDirection;

    // The direction an actor is facing in the world, in the same convention
    // the player steering already uses.
    osg::Vec3f actorLookDirection(const MWWorld::ConstPtr& ptr)
    {
        const float yaw = ptr.getRefData().getPosition().rot[2];
        const osg::Vec3f look = osg::Quat(yaw, osg::Vec3(0, 0, -1)) * osg::Vec3f(0, 1, 0);
        return look.valid() ? look : osg::Vec3f(0, 1, 0);
    }

    osg::Quat poweredActorRotation(const MWWorld::ConstPtr& ptr)
    {
        // Capsule rotation may stay identity: Actor deliberately skips its
        // updates for rotationally invariant collision shapes. A ragdoll is
        // not rotationally invariant and must use the visible actor's frame.
        if (const auto* node = ptr.getRefData().getBaseNode())
            return node->getAttitude();
        return osg::Quat(ptr.getRefData().getPosition().rot[2], osg::Vec3f(0, 0, -1));
    }

    // K2_CORPSE_FRAME (settled, was a switch): the frame a limp body is
    // built and drawn in turns with the visible actor, as a powered one's
    // does. It took the capsule's rotation, which stays identity for every
    // actor with a rotationally invariant shape (all the humanoids): bodies
    // carried over from a living body at their true places were drawn turned
    // by the actor's facing about the actor - a body facing south was drawn
    // turned half round the moment it went limp (user 11-17: "it almost looks
    // like it rotates 180 upon change") - and a corpse built from the
    // skeleton's pose stood in the physics turned the other way, so the walls
    // and slopes it met were not the ones it was drawn at.
    osg::Quat limpActorRotation(const MWWorld::ConstPtr& ptr, const MWPhysics::Actor& /*actor*/)
    {
        return poweredActorRotation(ptr);
    }


    // Shoulder to hand, plus the clavicle that carries it. The clavicle plays
    // the part the pelvis plays for a leg: it is the frame the arm is solved
    // relative to, not a body the solver writes.

    // K2_PACE_FLOOR (registry): the share of the iron weapon's weight a
    // weapon is paced at least at (ragdollcore cutwheel pacedWeaponWeight).
    float k2PaceFloor()
    {
        // K2_PACE_FLOOR, settled (was a switch, "1").
        static constexpr float valueSettled = 1.0f;
        return valueSettled;
    }

    // K2_WEAPON_BOX_INERTIA (registry): a weapon hull turns like its box
    // (ragdollcore ShapeProfile::mBoundsInertia).
    // "on, roll floor share, hafts".
    std::array<float, 3> k2WeaponBoxInertia()
    {
        // K2_WEAPON_BOX_INERTIA, settled (was a switch, "1,0.036,1").
        static constexpr std::array<float, 3> valueSettled{ 1.0f, 0.036f, 1.0f };
        return valueSettled;
    }

    // K2_TIP_SIDE (registry): within this share of the half length the mesh
    // centre no longer picks the tip's side (ragdollcore weaponTipSign).
    float k2TipSide()
    {
        // K2_TIP_SIDE, settled (was a switch, "0.2").
        static constexpr float valueSettled = 0.2f;
        return valueSettled;
    }

    // K2_SPEAR_GRIP (registry): "units, point" - a spear is held that far
    // nearer its butt than the animation holds it, its point at most `point`
    // ahead of the hand.
    const std::array<float, 2>& k2SpearGrip()
    {
        // K2_SPEAR_GRIP, settled (was a switch, "24,80").
        static constexpr std::array<float, 2> valueSettled{ 24.0f, 80.0f };
        return valueSettled;
    }

    // The weapon types whose grip, lines, guard and thrust are the spear's
    // (K2_STAFF_AS_SPEAR, settled: a staff is held and driven as a spear;
    // its record keeps its own numbers and its blows stay blunt).
    bool spearHandled(const ESM::RefId& type)
    {
        return type == ESM::WeaponType::SpearTwoWide
            || type == ESM::WeaponType::BluntTwoWide;
    }

    // K2_HEAD_DAMP (registry): the player's head, share held in the world.
    float k2HeadDamp()
    {
        // K2_HEAD_DAMP, settled (was a switch, "0.5").
        static constexpr float valueSettled = 0.5f;
        return valueSettled;
    }


    // K2_BALANCE_SIGIL (registry): the balance sigil's stance data.
    bool k2BalanceSigil()
    {
        return RagdollCore::diagnosticsConfig().mBalanceSigil;
    }

    RagdollCore::PacedWeaponKind pacedWeaponKind(const ESM::RefId& type)
    {
        using Kind = RagdollCore::PacedWeaponKind;
        if (type == ESM::WeaponType::ShortBladeOneHand)
            return Kind::ShortBlade;
        if (type == ESM::WeaponType::LongBladeOneHand)
            return Kind::LongBlade;
        if (type == ESM::WeaponType::LongBladeTwoHand)
            return Kind::LongBladeTwoHand;
        if (type == ESM::WeaponType::BluntOneHand)
            return Kind::BluntOneHand;
        if (type == ESM::WeaponType::BluntTwoClose)
            return Kind::BluntTwoClose;
        if (type == ESM::WeaponType::BluntTwoWide)
            return Kind::BluntTwoWide;
        if (type == ESM::WeaponType::SpearTwoWide)
            return Kind::Spear;
        if (type == ESM::WeaponType::AxeOneHand)
            return Kind::AxeOneHand;
        if (type == ESM::WeaponType::AxeTwoHand)
            return Kind::AxeTwoHand;
        return Kind::Other;
    }


    // A carried shield (Alpha 1.0 "shields"): its own box body, fixed to the
    // left forearm where the mesh straps on, sized from the shield mesh. It
    // used to be only a rule (a blow on the left hand or forearm of an actor
    // carrying a shield counted as a shield block), so a blow that met the
    // shield plate but not the arm went through to the body.

    // The shield record carried left, or empty; a powered rig is rebuilt
    // when it no longer matches the one it was created with.
    std::string equippedShieldId(const MWWorld::Ptr& ptr)
    {
        if (!ptr.getClass().hasInventoryStore(ptr))
            return {};
        MWWorld::InventoryStore& inventory = ptr.getClass().getInventoryStore(ptr);
        const auto left = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        if (left == inventory.end() || left->getType() != ESM::Armor::sRecordId)
            return {};
        return left->getCellRef().getRefId().serializeText();
    }

    // The carried shield's mesh: an NPC's, or an armed creature's (CREATURE-02).
    osg::Node* liveShieldNode(MWRender::Animation* animation)
    {
        if (auto* npc = dynamic_cast<MWRender::NpcAnimation*>(animation))
            return npc->getShieldNode();
        if (auto* creature = dynamic_cast<MWRender::CreatureWeaponAnimation*>(animation))
            return creature->getShieldNode();
        return nullptr;
    }

    // Balance V3 stage 2 (bookmark 0:03, the shield arm held out): the
    // shield's box as measured at an actor's first build, per actor and
    // shield record. A weapon-draw rebuild mid-run measured it from the
    // live posed scene graph, 1.5-2x too thick (half-thickness 12.7-17.4
    // against 8.1 at the rig build), and the fat box pushed the shield arm
    // out from the trunk. Kept at every stage; reused at stage 2 only.
    std::map<std::pair<const void*, std::string>, LiveShieldBox>& liveShieldBoxes()
    {
        static std::map<std::pair<const void*, std::string>, LiveShieldBox> boxes;
        return boxes;
    }

    namespace
    {
        // The shield's bone in the forearm's frame as the skeleton is
        // authored. The bone hangs from the hand, the shield body from the
        // forearm: measured from the live pose, whatever the wrist was doing
        // at the build was baked in (the player's bonemold shield 16 to 33
        // thick over 78 builds, an NPC's 16).
        std::optional<osg::Matrix> authoredShieldMount(Resource::ResourceSystem* resources,
            VFS::Path::NormalizedView actorModel, const std::string& mountName, const std::string& forearmName)
        {
            if (resources == nullptr || actorModel.value().empty())
                return std::nullopt;
            try
            {
                const osg::ref_ptr<const osg::Node> model = resources->getSceneManager()->getTemplate(actorModel);
                const auto place = [&](const std::string& name) -> std::optional<osg::Matrix> {
                    SceneUtil::FindByNameVisitor find(name);
                    const_cast<osg::Node*>(model.get())->accept(find);
                    if (find.mFoundNode == nullptr)
                        return std::nullopt;
                    const auto paths = find.mFoundNode->getParentalNodePaths(const_cast<osg::Node*>(model.get()));
                    if (paths.size() != 1)
                        return std::nullopt;
                    return osg::computeLocalToWorld(paths.front());
                };
                const auto mount = place(mountName);
                const auto forearm = place(forearmName);
                if (!mount || !forearm)
                    return std::nullopt;
                return *mount * osg::Matrix::inverse(*forearm);
            }
            catch (const std::exception& error)
            {
                Log(Debug::Warning) << "Shield mount unavailable in " << actorModel << ": " << error.what();
                return std::nullopt;
            }
        }

        // The mesh's triangles, about `centre`, as pieces Jolt accepts: eight
        // slices along the shield's longest side, else one hull, else none
        // (the box is used).
        std::vector<std::vector<JPH::Vec3>> shieldPieces(
            std::vector<JPH::Vec3> triangles, JPH::Vec3Arg centre, JPH::Vec3Arg halfExtents)
        {
            if (triangles.empty())
                return {};
            for (JPH::Vec3& point : triangles)
                point -= centre;
            const unsigned axis = static_cast<unsigned>(halfExtents.GetHighestComponentIndex());
            for (const unsigned slices : { 8u, 1u })
            {
                auto pieces = RagdollCore::sliceTriangles(triangles, axis, slices);
                const bool usable = !pieces.empty()
                    && std::all_of(pieces.begin(), pieces.end(), [](const std::vector<JPH::Vec3>& piece) {
                           JPH::Array<JPH::Vec3> points;
                           points.reserve(piece.size());
                           for (const JPH::Vec3& point : piece)
                               points.push_back(point);
                           return !JPH::ConvexHullShapeSettings(points, JPH::cDefaultConvexRadius).Create().HasError();
                       });
                if (usable)
                    return pieces;
            }
            return {};
        }
    }

    // `actorKey`: the actor (its cell ref) the box cache is kept for;
    // `actorId`, `serial`: for the log (the serial the new rig gets).
    std::optional<LiveShieldAttachment> appendLiveShield(RagdollCore::SkeletonDescriptor& skeleton,
        RagdollCore::RagdollProfile& profile, std::string recordId, float itemWeight,
        MWRender::Animation* animation, VFS::Path::NormalizedView actorModel, const void* actorKey,
        std::string_view actorId, std::uint64_t serial)
    {
        using namespace RagdollCore;
        if (!profile.mLandmarks.mLeftHand || animation == nullptr)
            return std::nullopt;
        const auto findBody = [&](std::string_view name) -> std::optional<std::size_t> {
            const auto found = std::find_if(profile.mBodies.begin(), profile.mBodies.end(),
                [&](const BodyProfile& body) { return body.mName == name; });
            if (found == profile.mBodies.end())
                return std::nullopt;
            return static_cast<std::size_t>(std::distance(profile.mBodies.begin(), found));
        };
        const auto hand = findBody(*profile.mLandmarks.mLeftHand);
        if (!hand || !profile.mBodies[*hand].mParentBody)
            return std::nullopt;
        const auto forearm = findBody(*profile.mBodies[*hand].mParentBody);
        if (!forearm)
            return std::nullopt;
        const auto forearmBone = std::find_if(skeleton.mBones.begin(), skeleton.mBones.end(),
            [&](const SkeletonBone& bone) { return bone.mName == profile.mBodies[*forearm].mBone; });
        if (forearmBone == skeleton.mBones.end())
            return std::nullopt;
        osg::Node* shieldNode = liveShieldNode(animation);
        const osg::Node* forearmNode = animation->getNode(forearmBone->mName);
        if (!forearmNode)
            for (const auto& aliases : profile.mBoneAliases)
                if (aliases.mCanonical == forearmBone->mName)
                    for (const auto& alias : aliases.mAliases)
                        if ((forearmNode = animation->getNode(alias)))
                            break;
        if (!shieldNode || !forearmNode)
        {
            Log(Debug::Info) << "RAGDOLL_SHIELD_MESH record=" << recordId << " shield_node=" << (shieldNode != nullptr)
                             << " forearm_node=" << (forearmNode != nullptr);
            return std::nullopt;
        }
        const auto shieldPaths = shieldNode->getParentalNodePaths(animation->getObjectRoot());
        const auto forearmPaths = forearmNode->getParentalNodePaths(animation->getObjectRoot());
        if (shieldPaths.size() != 1 || forearmPaths.size() != 1)
            return std::nullopt;
        auto parentPath = shieldPaths.front();
        parentPath.pop_back(); // the visitor applies the shield node's own transform
        osg::Matrix toForearm = osg::computeLocalToWorld(parentPath)
            * osg::Matrix::inverse(osg::computeLocalToWorld(forearmPaths.front()));
        Resource::ResourceSystem* resources = nullptr;
        if (auto* npc = dynamic_cast<MWRender::NpcAnimation*>(animation))
            resources = npc->getResourceSystem();
        else if (auto* creature = dynamic_cast<MWRender::CreatureWeaponAnimation*>(animation))
            resources = creature->getResourceSystem();
        const auto authored = parentPath.empty()
            ? std::nullopt
            : authoredShieldMount(resources, actorModel, parentPath.back()->getName(), forearmNode->getName());
        // How far the live wrist was from the authored one, for the log.
        float wristTurn = -1.0f;
        if (authored)
        {
            const osg::Quat turn = toForearm.getRotate() * authored->getRotate().inverse();
            wristTurn = osg::RadiansToDegrees(
                2.0f * std::acos(std::min(1.0f, static_cast<float>(std::abs(turn.w())))));
            toForearm = *authored;
        }
        osg::ComputeBoundsVisitor visitor;
        visitor.setNodeMaskOverride(~0u);
        visitor.pushMatrix(toForearm);
        shieldNode->accept(visitor);
        const osg::BoundingBox& bounds = visitor.getBoundingBox();
        const osg::Vec3f size = bounds._max - bounds._min;
        auto& boxes = liveShieldBoxes();
        const auto cached = boxes.find({ actorKey, recordId });
        const bool kept = RagdollCore::balanceV3At(2) && cached != boxes.end();
        JPH::Vec3 offset = JPH::Vec3::sZero();
        JPH::Vec3 halfExtents = JPH::Vec3::sZero();
        std::vector<std::vector<JPH::Vec3>> pieces;
        if (kept)
        {
            // Stage 2: the first build's box, whatever this pose measures.
            offset = cached->second.mOffset;
            halfExtents = cached->second.mHalfExtents;
            pieces = cached->second.mPieces;
        }
        else
        {
            if (!bounds.valid() || !size.valid() || size.length() < 5.0f
                || size.length() >= UnitModel::fromMeters(3.0f))
            {
                Log(Debug::Info) << "RAGDOLL_SHIELD_BOUNDS record=" << recordId << " rejected size=" << size.x()
                                 << ',' << size.y() << ',' << size.z();
                return std::nullopt;
            }
            offset = Misc::Convert::toJolt<JPH::Vec3>(bounds.center());
            halfExtents = JPH::Vec3(
                std::max(size.x() * 0.5f, 1.0f), std::max(size.y() * 0.5f, 1.0f), std::max(size.z() * 0.5f, 1.0f));
#ifdef OPENMW_RAGDOLL_DEV_API
            std::vector<JPH::Vec3> triangles;
            traceWeaponGeometry(*shieldNode, toForearm, recordId, {}, 1.0f, "shield", &triangles);
            pieces = shieldPieces(std::move(triangles), offset, halfExtents);
#endif
            if (cached == boxes.end())
                boxes.emplace(std::make_pair(actorKey, recordId), LiveShieldBox{ offset, halfExtents, pieces });
        }

        // Weighs what the record says, at the weapon scale (0.08 kg per unit:
        // a 15-unit iron shield is 1.2 kg), taken from the body's 75 kg.
        constexpr float actorMass = 75.0f;
        const float shieldMass = std::clamp(itemWeight * 0.14f, 0.9f, 4.8f);
        float bodyFractions = 0.0f;
        for (const auto& body : profile.mBodies)
            bodyFractions += body.mMassFraction;
        const float share = shieldMass / (actorMass + shieldMass);
        for (auto& body : profile.mBodies)
            body.mMassFraction *= 1.0f - share;

        SkeletonBone bone;
        bone.mName = "equipped_shield";
        bone.mParent = static_cast<int>(std::distance(skeleton.mBones.begin(), forearmBone));
        bone.mModelTransform = forearmBone->mModelTransform;
        bone.mModelTransform.mTranslation += bone.mModelTransform.mRotation * offset;
        skeleton.mBones.push_back(bone);

        BodyProfile shield;
        shield.mName = shield.mBone = bone.mName;
        shield.mParentBody = profile.mBodies[*forearm].mName;
        shield.mMassFraction = share * bodyFractions;
        shield.mShape.mType = ShapeType::Box;
        shield.mShape.mHalfExtents = halfExtents;
        const std::size_t pieceCount = pieces.size();
        if (!pieces.empty())
        {
            // The arm still carries the box's inertia; only what is hit changes.
            shield.mShape.mType = ShapeType::ConvexPieces;
            shield.mShape.mPieces = std::move(pieces);
            shield.mShape.mBoundsInertia = true;
        }
        // No self-contact with the wearer's own arm (same group) or own torso/legs
        // (disabled in builder.cpp); enemies, projectiles, and the world still hit it.
        shield.mSelfCollisionGroup = profile.mBodies[*forearm].mSelfCollisionGroup;
        shield.mConstraint = ConstraintProfile{};
        shield.mConstraint->mChildAnchor = -offset;
        shield.mConstraint->mNormalHalfConeAngle = 0;
        shield.mConstraint->mPlaneHalfConeAngle = 0;
        shield.mConstraint->mTwistMinAngle = 0;
        shield.mConstraint->mTwistMaxAngle = 0;
        shield.mConstraint->mMotor.mMaximumTorque = 0;
        profile.mBodies.push_back(shield);

        // The left arm carries the plate: holding torque for its weight at
        // each joint's lever, as the weapon arm gets for its weapon.
        const float lever = offset.Length() / UnitModel::UnitsPerMeter;
        std::optional<std::size_t> link = forearm;
        for (const float radius : { lever, lever + 0.28f, lever + 0.4f })
        {
            if (!link)
                break;
            auto& body = profile.mBodies[*link];
            if (body.mConstraint)
                body.mConstraint->mMotor.mMaximumTorque += shieldMass
                    * (UnitModel::GravityMetersPerSecondSquared * radius + 40.0f * radius * radius)
                    * UnitModel::UnitsPerMeter * UnitModel::UnitsPerMeter;
            link = body.mParentBody ? findBody(*body.mParentBody) : std::nullopt;
        }
        Log(Debug::Info) << "RAGDOLL_SHIELD_PROXY actor=" << actorId << " serial=" << serial
                         << " kept=" << (kept ? 1 : 0) << " record=" << recordId << " mass=" << shieldMass
                         << " center=" << offset.GetX() << ',' << offset.GetY() << ',' << offset.GetZ()
                         << " half_extents=" << halfExtents.GetX() << ',' << halfExtents.GetY() << ','
                         << halfExtents.GetZ() << " pieces=" << pieceCount << " wrist_turn=" << wristTurn;
        return LiveShieldAttachment{ std::move(recordId), *forearm, profile.mBodies.size() - 1, offset, halfExtents };
    }

    std::string_view weaponReleaseReasonName(PassiveRagdollWeaponReleaseReason reason)
    {
        switch (reason)
        {
            case PassiveRagdollWeaponReleaseReason::Break: return "break";
            case PassiveRagdollWeaponReleaseReason::Drop: return "drop";
            case PassiveRagdollWeaponReleaseReason::Unequip: return "unequip";
            case PassiveRagdollWeaponReleaseReason::Death: return "death";
            case PassiveRagdollWeaponReleaseReason::Cleanup: return "cleanup";
        }
        return "unknown";
    }


#ifdef OPENMW_RAGDOLL_DEV_API
    // Read-only dump of the same drawable path used by ComputeBoundsVisitor.
    // Actual triangles are included because scene optimization can bake NIF
    // transforms into vertices. The collector supplies diagnostics and the
    // opt-in mesh-derived collision hull in the same hand-local frame.
    struct WeaponGeometryTriangleTrace
    {
        std::uint64_t mId = 0;
        std::size_t mDrawable = 0;
        std::size_t* mTriangleCount = nullptr;
        std::vector<JPH::Vec3>* mHullPoints = nullptr;
        osg::Matrix mToHand;

        void operator()(const osg::Vec3& a, const osg::Vec3& b, const osg::Vec3& c, bool = false)
        {
            const std::size_t triangle = (*mTriangleCount)++;
            if (mHullPoints && triangle < 16384)
                for (const osg::Vec3& point : { a, b, c })
                {
                    const osg::Vec3d hand = osg::Vec3d(point) * mToHand;
                    mHullPoints->emplace_back(hand.x(), hand.y(), hand.z());
                }
            if (mId == 0 || triangle >= 4096)
                return;
            std::ostringstream row;
            row << std::dec << std::setprecision(17)
                << "RAGDOLL_WEAPON_GEOMETRY_TRIANGLE schema=1 geometry_id=" << mId
                << " drawable=" << mDrawable << " triangle=" << triangle;
            std::size_t index = 0;
            for (const osg::Vec3& point : { a, b, c })
            {
                const osg::Vec3d hand = osg::Vec3d(point) * mToHand;
                row << " local" << index << '=' << point.x() << ',' << point.y() << ',' << point.z()
                    << " hand" << index << '=' << hand.x() << ',' << hand.y() << ',' << hand.z();
                ++index;
            }
            Log(Debug::Info) << row.str();
        }
    };

    class WeaponGeometryTraceVisitor final : public osg::NodeVisitor
    {
    public:
        WeaponGeometryTraceVisitor(std::uint64_t id, const osg::Matrix& parentToHand,
            std::vector<JPH::Vec3>* hullPoints)
            : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
            , mId(id)
            , mParentToHand(parentToHand)
            , mHullPoints(hullPoints)
        {
            setNodeMaskOverride(~0u);
        }

        void apply(osg::Drawable& drawable) override
        {
            const std::size_t index = mDrawables++;
            // OSG row-vector convention: drawable local -> visited root parent -> hand.
            const osg::Matrix toHand = osg::computeLocalToWorld(getNodePath()) * mParentToHand;
            std::ostringstream row;
            row << std::dec << std::setprecision(17)
                << "RAGDOLL_WEAPON_GEOMETRY_DRAWABLE schema=1 geometry_id=" << mId
                << " drawable=" << index << " name=" << std::quoted(drawable.getName())
                << " matrix_order=row_major_row_vector local_to_hand=";
            for (unsigned r = 0; r < 4; ++r)
                for (unsigned c = 0; c < 4; ++c)
                    row << (r == 0 && c == 0 ? "" : ",") << toHand(r, c);
            if (mId != 0)
                Log(Debug::Info) << row.str();
            osg::TriangleFunctor<WeaponGeometryTriangleTrace> triangles;
            triangles.mId = mId;
            triangles.mDrawable = index;
            triangles.mTriangleCount = &mTriangles;
            triangles.mHullPoints = mHullPoints;
            triangles.mToHand = toHand;
            const std::size_t firstTriangle = mTriangles;
            drawable.accept(triangles);
            if (mTriangles == firstTriangle && drawable.getBoundingBox().valid())
                ++mUncapturedDrawables;
        }

        std::uint64_t mId;
        osg::Matrix mParentToHand;
        std::vector<JPH::Vec3>* mHullPoints;
        std::size_t mDrawables = 0;
        std::size_t mTriangles = 0;
        std::size_t mUncapturedDrawables = 0;
    };

    std::uint64_t traceWeaponGeometry(osg::Node& node, const osg::Matrix& parentToHand,
        std::string_view record, std::string_view model, float uniformScale, std::string_view source,
        std::vector<JPH::Vec3>* hullPoints)
    {
        const bool trace = RagdollCore::tuningText("OPENMW_RAGDOLL_WEAPON_GEOMETRY_TRACE") != nullptr;
        if (!trace && !hullPoints)
            return 0;
        // Actor/mesh creation already runs on the game thread. Sequence belongs
        // only to this diagnostic and never changes an actor identity.
        static std::uint64_t nextId = 1;
        const std::uint64_t id = trace ? nextId++ : 0;
        if (trace) Log(Debug::Info) << std::dec << std::setprecision(17)
            << "RAGDOLL_WEAPON_GEOMETRY_BEGIN schema=1 geometry_id=" << id
            << " record=" << std::quoted(std::string(record))
            << " model=" << std::quoted(std::string(model)) << " source=" << source
            << " uniform_scale=" << uniformScale << " triangle_cap=4096";
        WeaponGeometryTraceVisitor visitor(id, parentToHand, hullPoints);
        node.accept(visitor);
        if (hullPoints && (visitor.mTriangles > 16384 || visitor.mUncapturedDrawables != 0))
        {
            hullPoints->clear();
            Log(Debug::Warning) << "Weapon hull capture rejected: oversized or incomplete triangle geometry for " << record;
        }
        if (trace) Log(Debug::Info) << std::dec << "RAGDOLL_WEAPON_GEOMETRY_END schema=1 geometry_id=" << id
            << " drawables=" << visitor.mDrawables << " triangles=" << visitor.mTriangles
            << " uncaptured_drawables=" << visitor.mUncapturedDrawables
            << " emitted=" << std::min<std::size_t>(visitor.mTriangles, 4096)
            << " truncated=" << (visitor.mTriangles > 4096);
        return id;
    }
#endif

    // OPENMW_RAGDOLL_SWING_RIG: 1 = the tip-controller stack (candidate 37),
    // 2 = swing rig v2 (docs/ragdoll/designs/PLAY-04-swing-rig-v2.md).
    int swingRigVersion()
    {
        return RagdollCore::weaponRigConfig().mSwingRigVersion;
    }

    std::optional<LiveWeaponAttachment> appendLiveTrainingWeapon(RagdollCore::SkeletonDescriptor& skeleton,
        RagdollCore::RagdollProfile& profile, RagdollCore::BuildOptions& options, std::string recordId,
        float itemWeight, float itemSpeed, float weaponReach, MWRender::Animation* actorAnimation)
    {
        // An NPC's or an armed creature's animation (CREATURE-02): both carry
        // the weapon mesh.
        osg::Node* liveWeapon = nullptr;
        Resource::ResourceSystem* resources = nullptr;
        if (auto* npc = dynamic_cast<MWRender::NpcAnimation*>(actorAnimation))
        {
            liveWeapon = npc->getWeaponNode();
            resources = npc->getResourceSystem();
        }
        else if (auto* creature = dynamic_cast<MWRender::CreatureWeaponAnimation*>(actorAnimation))
        {
            liveWeapon = creature->getWeaponNode();
            resources = creature->getResourceSystem();
        }
        const bool animation = resources != nullptr;
        using namespace RagdollCore;
        if (!profile.mLandmarks.mRightHand)
            return std::nullopt;
        const auto findBody = [&](std::string_view name) -> std::optional<std::size_t> {
            const auto found = std::find_if(profile.mBodies.begin(), profile.mBodies.end(),
                [&](const BodyProfile& body) { return body.mName == name; });
            if (found == profile.mBodies.end())
                return std::nullopt;
            return static_cast<std::size_t>(std::distance(profile.mBodies.begin(), found));
        };
        const auto hand = findBody(*profile.mLandmarks.mRightHand);
        if (!hand || *hand >= skeleton.mBones.size())
            return std::nullopt;
        const auto handBone = std::find_if(skeleton.mBones.begin(), skeleton.mBones.end(),
            [&](const SkeletonBone& bone) { return bone.mName == profile.mBodies[*hand].mBone; });
        if (handBone == skeleton.mBones.end())
            return std::nullopt;

        constexpr float actorMass = 75.0f;
        // Swing rig v2 (docs/ragdoll/designs/PLAY-04-swing-rig-v2.md): the
        // weapon weighs what its record says, OPENMW_RAGDOLL_WEAPON_MASS_SCALE
        // kg per weight unit (default 0.08: dagger 0.4, longsword 1.6, claymore
        // 2.2, warhammer 2.6). At 0.12 the long blades' wrists were pushed
        // 20-26 degrees past their limits. Before, every weapon was 1 kg and
        // weight existed only as a limit on the swing command.
        const auto& weaponRig = RagdollCore::weaponRigConfig();
        const float massScale = weaponRig.mWeaponMassScale;
        const float weaponMass = weaponRig.mSwingRigVersion >= 2 ? std::clamp(itemWeight * massScale, 0.4f, 4.0f) : 1.0f;
        const float totalMass = actorMass + weaponMass;
        // Reach is a gameplay multiplier, not a mesh dimension. Retain the
        // old bounded approximation only when no equipped mesh is available.
        const float fallbackLength = UnitModel::fromMeters(std::clamp(weaponReach, 0.3f, 1.6f));
        JPH::Vec3 halfExtents(UnitModel::fromMeters(0.02f), fallbackLength * 0.5f,
            UnitModel::fromMeters(0.01f));
        JPH::Vec3 offset(0, fallbackLength * 0.44f, 0);
        bool meshBounds = false;
        bool templateBounds = false;
        osg::Matrix mountToHand; // the measured mesh's bone frame into the hand's
#ifdef OPENMW_RAGDOLL_DEV_API
        std::uint64_t geometryTraceId = 0;
        const char* hullOption = RagdollCore::tuningText("OPENMW_RAGDOLL_WEAPON_HULL");
        const bool useHull = !hullOption || std::string_view(hullOption) != "0";
        std::vector<JPH::Vec3> hullPoints;
#endif
        const auto* record = MWBase::Environment::get().getESMStore()->get<ESM::Weapon>().search(
            ESM::RefId::deserializeText(recordId));
        const auto useBounds = [&](const osg::BoundingBox& bounds) {
            const osg::Vec3f size = bounds._max - bounds._min;
            if (!bounds.valid() || !bounds.center().valid() || !size.valid()
                || size.y() <= 0.1f || size.length() >= UnitModel::fromMeters(8.0f))
                return false;
            offset = Misc::Convert::toJolt<JPH::Vec3>(bounds.center());
            halfExtents = JPH::Vec3(std::max(size.x() * 0.5f, 0.1f),
                size.y() * 0.5f, std::max(size.z() * 0.5f, 0.1f));
            return true;
        };
        if (animation)
        {
            osg::Node* weaponNode = liveWeapon;
            const osg::Node* handNode = actorAnimation->getNode(handBone->mName);
            if (!handNode)
                for (const auto& aliases : profile.mBoneAliases)
                    if (aliases.mCanonical == handBone->mName)
                        for (const auto& alias : aliases.mAliases)
                            if ((handNode = actorAnimation->getNode(alias)))
                                break;
            if (weaponNode && handNode)
            {
                const auto weaponPaths = weaponNode->getParentalNodePaths(actorAnimation->getObjectRoot());
                const auto handPaths = handNode->getParentalNodePaths(actorAnimation->getObjectRoot());
                Log(Debug::Info) << "RAGDOLL_WEAPON_MESH record=" << recordId
                                << " weapon_paths=" << weaponPaths.size() << " hand_paths=" << handPaths.size();
                if (weaponPaths.size() == 1 && handPaths.size() == 1)
                {
                    auto parentPath = weaponPaths.front();
                    parentPath.pop_back(); // the visitor applies weaponNode's transform
                    // The renderer's own wrapper (a reversed or shifted grip
                    // as drawn) is not the weapon's authored place.
                    while (!parentPath.empty() && parentPath.back()->getName() == "KINETIC grip turn")
                        parentPath.pop_back();
                    osg::Matrix toHand = osg::computeLocalToWorld(parentPath)
                        * osg::Matrix::inverse(osg::computeLocalToWorld(handPaths.front()));
                    osg::ComputeBoundsVisitor visitor;
                    visitor.setNodeMaskOverride(~0u);
                    visitor.pushMatrix(toHand);
                    weaponNode->accept(visitor);
                    const auto& bounds = visitor.getBoundingBox();
                    const osg::Vec3f size = bounds._max - bounds._min;
                    Log(Debug::Info) << "RAGDOLL_WEAPON_BOUNDS record=" << recordId << " valid=" << bounds.valid()
                                    << " size=" << size.x() << ',' << size.y() << ',' << size.z();
                    meshBounds = useBounds(bounds);
                    mountToHand = toHand;
#ifdef OPENMW_RAGDOLL_DEV_API
                    if (meshBounds)
                        geometryTraceId = traceWeaponGeometry(*weaponNode, toHand, recordId,
                            record ? std::string_view(record->mModel.getNormalized().value()) : std::string_view(),
                            options.mUniformScale, "mesh", useHull ? &hullPoints : nullptr);
#endif
                }
            }
            else
                Log(Debug::Info) << "RAGDOLL_WEAPON_MESH record=" << recordId
                                << " weapon_node=" << (weaponNode != nullptr) << " hand_node=" << (handNode != nullptr);
            // Population activation can precede the draw-animation's mesh
            // attachment. Measure a private instance using the same attachment
            // routine (including BoneOffset), without changing the live scene.
            if (!meshBounds && handNode && record && !record->mModel.getNormalized().empty())
            {
                const std::string& mountName = MWMechanics::getWeaponType(record->mData.mType)->mAttachBone;
                const osg::Node* mount = actorAnimation->getNode(mountName);
                if (!mount) mount = actorAnimation->getNode("Weapon Bone");
                if (mount)
                {
                    const auto mountPaths = mount->getParentalNodePaths(actorAnimation->getObjectRoot());
                    const auto handPaths = handNode->getParentalNodePaths(actorAnimation->getObjectRoot());
                    if (mountPaths.size() == 1 && handPaths.size() == 1)
                    {
                        try
                        {
                            osg::ref_ptr<osg::Group> root = new osg::Group;
                            osg::ref_ptr<osg::MatrixTransform> attachment = new osg::MatrixTransform;
                            attachment->setName(mount->getName());
                            attachment->setMatrix(osg::computeLocalToWorld(mountPaths.front())
                                * osg::Matrix::inverse(osg::computeLocalToWorld(handPaths.front())));
                            root->addChild(attachment);
                            auto* sceneManager = resources->getSceneManager();
                            const auto mesh = sceneManager->getTemplate(
                                Misc::ResourceHelpers::correctMeshPath(record->mModel.getNormalized()));
                            SceneUtil::attach(mesh, root, mountName, attachment, sceneManager);
                            osg::ComputeBoundsVisitor visitor;
                            visitor.setNodeMaskOverride(~0u);
                            root->accept(visitor);
                            meshBounds = templateBounds = useBounds(visitor.getBoundingBox());
                            mountToHand = attachment->getMatrix();
#ifdef OPENMW_RAGDOLL_DEV_API
                            if (meshBounds)
                                geometryTraceId = traceWeaponGeometry(*root, osg::Matrix::identity(), recordId,
                                    record->mModel.getNormalized().value(), options.mUniformScale, "mesh_template",
                                    useHull ? &hullPoints : nullptr);
#endif
                        }
                        catch (const std::exception& error)
                        {
                            Log(Debug::Warning) << "Weapon mesh bounds unavailable for " << recordId << ": " << error.what();
                        }
                    }
                }
            }
        }
        std::array<unsigned, 3> axes{ 0, 1, 2 };
        std::stable_sort(axes.begin(), axes.end(), [&](unsigned a, unsigned b) { return halfExtents[a] > halfExtents[b]; });
        const auto axisVector = [](unsigned axis) {
            return axis == 0 ? JPH::Vec3::sAxisX() : axis == 1 ? JPH::Vec3::sAxisY() : JPH::Vec3::sAxisZ();
        };
        const JPH::Vec3 bladeAxis
            = axisVector(axes[0]) * RagdollCore::weaponTipSign(offset[axes[0]], halfExtents[axes[0]], k2TipSide());
        const float weaponLength = halfExtents[axes[0]] * 2 / UnitModel::UnitsPerMeter;
        const float weaponWidth = halfExtents[axes[1]] * 2 / UnitModel::UnitsPerMeter;
        const float gripToCenter = offset.Length() / UnitModel::UnitsPerMeter;
        Log(Debug::Info) << "RAGDOLL_WEAPON_PROXY record=" << recordId
                        << " source=" << (templateBounds ? "mesh_template" : meshBounds ? "mesh" : "reach_fallback")
                        << " length=" << UnitModel::fromMeters(weaponLength) << " long_axis=" << axes[0]
                        << " tip_sign=" << bladeAxis[axes[0]]
                        << " center=" << offset.GetX() << ',' << offset.GetY() << ',' << offset.GetZ()
                        << " half_extents=" << halfExtents.GetX() << ',' << halfExtents.GetY() << ','
                        << halfExtents.GetZ();
        for (auto& body : profile.mBodies)
            body.mMassFraction *= actorMass / totalMass;

        // K2_SPEAR_GRIP: the spear moved through the hand toward its point,
        // the support hand's place (21 behind) and a hand's width kept on the
        // haft. The mesh's points stay about the measured centre.
        const JPH::Vec3 meshCentre = offset;
        float gripShift = 0.0f;
        if (record && spearHandled(record->mData.mType))
        {
            const float butt = halfExtents[axes[0]] - offset.Dot(bladeAxis);
            const float point = halfExtents[axes[0]] + offset.Dot(bladeAxis);
            gripShift = std::clamp(std::min(k2SpearGrip()[0], k2SpearGrip()[1] - point), 0.0f, std::max(0.0f, butt - 28.0f));
            offset += bladeAxis * gripShift;
            Log(Debug::Info) << "RAGDOLL_WEAPON_GRIP record=" << recordId << " shift=" << gripShift
                            << " butt_behind_hand=" << butt - gripShift;
        }

        SkeletonBone bone;
        bone.mName = "equipped_weapon";
        bone.mParent = static_cast<int>(std::distance(skeleton.mBones.begin(), handBone));
        bone.mModelTransform = skeleton.mBones[bone.mParent].mModelTransform;
        bone.mModelTransform.mTranslation += bone.mModelTransform.mRotation * offset;
        skeleton.mBones.push_back(bone);

        BodyProfile weapon;
        weapon.mName = weapon.mBone = bone.mName;
        weapon.mParentBody = profile.mBodies[*hand].mName;
        weapon.mMassFraction = weaponMass / totalMass;
        weapon.mShape.mType = ShapeType::Box;
        weapon.mShape.mHalfExtents = halfExtents;
#ifdef OPENMW_RAGDOLL_DEV_API
        if (useHull)
        {
            if (!meshBounds || hullPoints.empty())
            {
                Log(Debug::Warning) << "Weapon hull creation rejected: no complete mesh geometry for " << recordId;
                return std::nullopt;
            }
            // Same body origin and grip anchors. Exact mesh points replace
            // empty AABB volume; shape-derived inertia keeps the original mass.
            weapon.mShape.mType = ShapeType::ConvexHull;
            // A haft (spear, staff) only with the switch's third value: without
            // the roll floor an iron spear's chop bent the wrist 21-24 deg past
            // its limit (0 with the hull's own, FLOW-01 2 runs each).
            weapon.mShape.mBoundsInertia = true;
            weapon.mShape.mRollInertiaFloor = k2WeaponBoxInertia()[1];
            weapon.mShape.mPoints.reserve(hullPoints.size());
            for (const auto& point : hullPoints)
                weapon.mShape.mPoints.push_back(point - meshCentre);
            Log(Debug::Info) << "RAGDOLL_WEAPON_HULL record=" << std::quoted(recordId)
                            << " points=" << hullPoints.size() << " geometry_id=" << geometryTraceId;
        }
#endif
        weapon.mConstraint = ConstraintProfile{};
        weapon.mConstraint->mChildAnchor = -offset;
        weapon.mConstraint->mNormalHalfConeAngle = 0;
        weapon.mConstraint->mPlaneHalfConeAngle = 0;
        weapon.mConstraint->mTwistMinAngle = 0;
        weapon.mConstraint->mTwistMaxAngle = 0;
        weapon.mConstraint->mMotor.mMaximumTorque = 0;
        profile.mBodies.push_back(weapon);

        std::array<std::size_t, 4> arm{};
        arm.back() = *hand;
        for (std::size_t slot = arm.size() - 1; slot > 0; --slot)
        {
            const auto& child = profile.mBodies[arm[slot]];
            if (!child.mParentBody)
                return std::nullopt;
            const auto parent = findBody(*child.mParentBody);
            if (!parent)
                return std::nullopt;
            arm[slot - 1] = *parent;
        }
        const float inertia = weaponMass * (weaponLength * weaponLength + weaponWidth * weaponWidth) / 12.0f;
        const std::array<float, 4> radii{ 1.0f, 0.9f, 0.6f, gripToCenter };
        // 8 rad/s^2 left the wrist and upper arm saturated just holding a
        // claymore at its ready stance; 40 holds it at under 0.8 utilization.
        float holdAcceleration = 40.0f;
        // Stiffness of the weapon arm's holding springs over the authored,
        // inertia-compensated value (frequency multiplier).
        float holdSpring = 1.0f;
#ifdef OPENMW_RAGDOLL_DEV_API
        holdSpring = RagdollCore::tuningPositiveFloat("OPENMW_RAGDOLL_WEAPON_HOLD_SPRING", holdSpring);
        holdAcceleration = RagdollCore::tuningPositiveFloat("OPENMW_RAGDOLL_WEAPON_HOLD_ACCEL", holdAcceleration);
#endif
        for (std::size_t i = 0; i < arm.size(); ++i)
        {
            auto& constraint = profile.mBodies[arm[i]].mConstraint;
            if (!constraint)
                return std::nullopt;
            const float radius = radii[i];
            const float allowance = weaponMass * UnitModel::GravityMetersPerSecondSquared * radius
                + (inertia + weaponMass * radius * radius) * holdAcceleration;
            constraint->mMotor.mMaximumTorque += allowance * UnitModel::UnitsPerMeter * UnitModel::UnitsPerMeter;
        }

        // The authored wrist (cone 0.45/0.35, twist 0.30 rad) is a corpse's:
        // it is centred on whatever pose the body was built from, and the
        // original weapon stances cock the wrist 90 degrees and more from a
        // relaxed hand. Measured at the claymore ready stance, the forearm
        // followed the animation within 9 degrees while the hand sat 115
        // degrees from it, its motor saturated against the limit, the blade
        // level instead of upright, and the support hand sent to a grip point
        // defined on that misplaced blade. A hand that holds a weapon gets the
        // wrist range its stances use; both hands for a two-handed weapon.
        {
            float normalCone = 2.0f, planeCone = 2.0f, twist = 1.6f;
#ifdef OPENMW_RAGDOLL_DEV_API
            if (const char* spec = RagdollCore::tuningText("OPENMW_RAGDOLL_WEAPON_WRIST"))
            {
                float a = 0, b = 0, c = 0;
                if (std::sscanf(spec, "%f,%f,%f", &a, &b, &c) == 3 && a > 0 && b > 0 && c > 0)
                    normalCone = a, planeCone = b, twist = c;
            }
#endif
            const auto* weaponType = record ? MWMechanics::getWeaponType(record->mData.mType) : nullptr;
            const bool bothHands = weaponType && weaponType->mWeaponClass == ESM::WeaponType::Melee
                && (weaponType->mFlags & ESM::WeaponType::TwoHanded);
            const auto openWrist = [&](std::optional<std::size_t> body) {
                if (!body || !profile.mBodies[*body].mConstraint)
                    return;
                auto& wrist = *profile.mBodies[*body].mConstraint;
                wrist.mNormalHalfConeAngle = std::max(wrist.mNormalHalfConeAngle, normalCone);
                wrist.mPlaneHalfConeAngle = std::max(wrist.mPlaneHalfConeAngle, planeCone);
                wrist.mTwistMinAngle = std::min(wrist.mTwistMinAngle, -twist);
                wrist.mTwistMaxAngle = std::max(wrist.mTwistMaxAngle, twist);
            };
            // The clavicle too (authored cone 0.25/0.20, twist 0.15): at the
            // longsword and claymore ready stances it sat 34 degrees from the
            // animation with the spine within 9, and carried the whole arm
            // chain round with it. The shoulder itself was tried and made no
            // difference to any measurement, so it keeps its authored cone.
            // Half cone in radians; zero keeps the authored clavicle. A light
            // body between a compliant trunk and a strongly driven arm: opened
            // to 0.8 it fixed the stance and then swung 74 degrees off while
            // an attack was being braked.
            const float clavicleCone = weaponRig.mWeaponClavicleCone;
            const auto openClavicle = [&](std::optional<std::size_t> body) {
                for (int level = 0; level < 3 && body; ++level)
                    body = profile.mBodies[*body].mParentBody ? findBody(*profile.mBodies[*body].mParentBody)
                                                              : std::nullopt;
                if (!body || !profile.mBodies[*body].mConstraint)
                    return;
                auto& clavicle = *profile.mBodies[*body].mConstraint;
                clavicle.mNormalHalfConeAngle = std::max(clavicle.mNormalHalfConeAngle, clavicleCone);
                clavicle.mPlaneHalfConeAngle = std::max(clavicle.mPlaneHalfConeAngle, clavicleCone);
                clavicle.mTwistMinAngle = std::min(clavicle.mTwistMinAngle, -0.8f * clavicleCone);
                clavicle.mTwistMaxAngle = std::max(clavicle.mTwistMaxAngle, 0.8f * clavicleCone);
            };
            const bool clavicleOpened = clavicleCone > 0.0f;
            openWrist(hand);
            if (clavicleOpened)
                openClavicle(hand);
            if (bothHands && profile.mLandmarks.mLeftHand)
            {
                openWrist(findBody(*profile.mLandmarks.mLeftHand));
                if (clavicleOpened)
                    openClavicle(findBody(*profile.mLandmarks.mLeftHand));
            }
        }

        options.mTotalMass = totalMass;
        const auto built = buildRagdollSettings(skeleton, profile, options);
        if (!built.isValid())
            return std::nullopt;
        float builtCrossInertia = 0.0f;
        {
            const auto& part = built.mSettings->mParts[profile.mBodies.size() - 1];
            const auto mass = part.GetMassProperties();
            builtCrossInertia = 0.5f * (mass.mInertia(axes[1], axes[1]) + mass.mInertia(axes[2], axes[2]));
            const JPH::Vec3 com = part.GetShape()->GetCenterOfMass();
            const auto& I = mass.mInertia;
            Log(Debug::Info) << "RAGDOLL_WEAPON_MASS record=" << recordId << " mass=" << mass.mMass
                             << " com=" << com.GetX() << ',' << com.GetY() << ',' << com.GetZ() << " inertia="
                             << I(0, 0) << ',' << I(1, 1) << ',' << I(2, 2) << " off=" << I(0, 1) << ','
                             << I(0, 2) << ',' << I(1, 2)
                             << " box_across=" << weaponMass * weaponLength * weaponLength / 12.0f;
        }
        const auto& parts = built.mSettings->mParts;
        for (const std::size_t joint : arm)
        {
            const auto pivot = parts[joint].mPosition;
            JPH::Mat44 subtreeInertia = JPH::Mat44::sZero();
            for (std::size_t body = 0; body < parts.size(); ++body)
            {
                int ancestor = static_cast<int>(body);
                while (ancestor >= 0 && ancestor != static_cast<int>(joint))
                    ancestor = skeleton.mBones[ancestor].mParent;
                if (ancestor < 0)
                    continue;
                auto mass = parts[body].GetMassProperties();
                mass.Rotate(JPH::Mat44::sRotation(parts[body].mRotation));
                mass.Translate(JPH::Vec3(
                    parts[body].mPosition + parts[body].mRotation * parts[body].GetShape()->GetCenterOfMass() - pivot));
                subtreeInertia += mass.mInertia;
            }
            const auto worldInertia = [&](std::size_t body) {
                auto mass = parts[body].GetMassProperties();
                mass.Rotate(JPH::Mat44::sRotation(parts[body].mRotation));
                return mass.mInertia;
            };
            const int parent = skeleton.mBones[joint].mParent;
            if (parent < 0)
                return std::nullopt;
            const JPH::Mat44 inverse
                = worldInertia(joint).Inversed3x3() + worldInertia(static_cast<std::size_t>(parent)).Inversed3x3();
            // About the world vertical, so it depends on the pose the body is
            // built from: the weapon arm is built from the ready stance
            // (samplePassiveRagdollMotion), where the tuning was measured.
            const float ratio = subtreeInertia.Multiply3x3(JPH::Vec3::sAxisZ()).GetZ()
                * inverse.Multiply3x3(JPH::Vec3::sAxisZ()).GetZ();
            if (!(ratio > 0) || !std::isfinite(ratio))
                return std::nullopt;
            auto& motor = profile.mBodies[joint].mConstraint->mMotor;
            motor.mFrequency *= std::sqrt(ratio) * holdSpring;
            motor.mDamping *= std::sqrt(ratio);
            // Only a two-handed grip carries the factor into the swing drive:
            // the second hand closes the loop and steadies the stiffer wrist
            // (without it a claymore still flipped 170-180 degrees in drags
            // and after an attack). A single arm rang with any of it: after a
            // longsword tap the hand kept 400-1000 units/s for half a second,
            // against 12-22 steps to settle with none.
            const auto* loadType = record ? MWMechanics::getWeaponType(record->mData.mType) : nullptr;
            // A one-handed weapon keeps it at the wrist alone: in a dragged
            // swing the flat spring there let the blade droop and trail below
            // the hand, which is the joint that decides where a blade points.
            const bool oneHandedWrist = weaponRig.mOneHandWristLoad;
            const bool twoHandedLoad = loadType && loadType->mWeaponClass == ESM::WeaponType::Melee
                && (loadType->mFlags & ESM::WeaponType::TwoHanded);
            if (twoHandedLoad || (oneHandedWrist && joint == *hand))
                motor.mLoadScale = std::sqrt(ratio);
            Log(Debug::Info) << "RAGDOLL_WEAPON_ARM_LOAD record=" << recordId << " body=" << profile.mBodies[joint].mName
                            << " load_scale=" << motor.mLoadScale << " frequency=" << motor.mFrequency;
        }
        LiveWeaponAttachment attached{ recordId, *hand, profile.mBodies.size() - 1, offset, itemWeight,
            itemSpeed, weaponMass, UnitModel::fromMeters(weaponLength), 40 };
#ifdef OPENMW_RAGDOLL_DEV_API
        attached.mGeometryTraceId = geometryTraceId;
#endif
        attached.mBladeAxis = bladeAxis;
        if (osg::Matrix handToMount; meshBounds && handToMount.invert(mountToHand))
        {
            attached.mTipInMount = osg::Matrix::transform3x3(Misc::Convert::toOsg(bladeAxis), handToMount);
            attached.mTipInMount.normalize();
        }
        attached.mGripShift = gripShift;
        attached.mCrossInertia = builtCrossInertia;
        attached.mEdgeAxis = axisVector(axes[1]);
        attached.mFlatAxis = axisVector(axes[2]);
        if (record)
        {
            attached.mUsesBladeSurface = record->mData.mType == ESM::WeaponType::ShortBladeOneHand
                || record->mData.mType == ESM::WeaponType::LongBladeOneHand
                || record->mData.mType == ESM::WeaponType::LongBladeTwoHand;
            const auto* type = MWMechanics::getWeaponType(record->mData.mType);
            attached.mTwoHanded = type->mWeaponClass == ESM::WeaponType::Melee
                && (type->mFlags & ESM::WeaponType::TwoHanded);
            attached.mShoulderRestStance = attached.mTwoHanded
                && (record->mData.mType == ESM::WeaponType::LongBladeTwoHand
                    || record->mData.mType == ESM::WeaponType::BluntTwoClose
                    || record->mData.mType == ESM::WeaponType::AxeTwoHand);
            // K2_STAFF_AS_SPEAR: a staff takes every spear path from here on
            // (mWideSpearGrip is what the hand control reads); its pace
            // weight and wound profile below stay the staff's.
            attached.mWideSpearGrip = spearHandled(record->mData.mType);
            attached.mWideStaffGrip = record->mData.mType == ESM::WeaponType::BluntTwoWide
                && !attached.mWideSpearGrip;
            attached.mHeavyAxeOrHammer = record->mData.mType == ESM::WeaponType::AxeTwoHand
                || record->mData.mType == ESM::WeaponType::BluntTwoClose;
            attached.mShortBlade = record->mData.mType == ESM::WeaponType::ShortBladeOneHand;
            attached.mRanged = type->mWeaponClass != ESM::WeaponType::Melee;
            attached.mPaceWeight = RagdollCore::pacedWeaponWeight(
                itemWeight, pacedWeaponKind(record->mData.mType), k2PaceFloor());
            using WoundClass = RagdollCore::WoundClass;
            const auto& weaponType = record->mData.mType;
            if (weaponType == ESM::WeaponType::ShortBladeOneHand || weaponType == ESM::WeaponType::LongBladeOneHand
                || weaponType == ESM::WeaponType::LongBladeTwoHand)
                attached.mWoundProfile = { WoundClass::Blade, 0.10f, 0.85f };
            // The head is the outer third of the haft.
            else if (weaponType == ESM::WeaponType::AxeOneHand || weaponType == ESM::WeaponType::AxeTwoHand)
                attached.mWoundProfile = { WoundClass::Axe, 0.65f, 0.95f };
            else if (weaponType == ESM::WeaponType::SpearTwoWide)
                attached.mWoundProfile = { WoundClass::Spear, 0.10f, 0.85f };
            else if (weaponType == ESM::WeaponType::BluntTwoClose)
                attached.mWoundProfile = { WoundClass::Blunt, 0.60f, 1.0f };
            else if (weaponType == ESM::WeaponType::BluntTwoWide)
                attached.mWoundProfile = { WoundClass::Blunt, 0.20f, 1.0f };
            else if (weaponType == ESM::WeaponType::BluntOneHand)
                attached.mWoundProfile = { WoundClass::Blunt, 0.25f, 1.0f };
            // The two measured stock blades keep their authored bands.
            if (const auto authored = RagdollCore::bladeSurfaceProfile(attached.mRecordId))
                attached.mWoundProfile = { WoundClass::Blade, authored->mBladeStart, authored->mTipStart };
            // Resolve subtle enchantment color for visual blade motes, tinted swing
            // trail, and impact sparks when the weapon carries an enchantment.
            if (!record->mEnchant.empty())
            {
                const MWWorld::ESMStore& store = *MWBase::Environment::get().getESMStore();
                const ESM::MagicEffect* primaryEffect = nullptr;
                if (const ESM::Enchantment* ench = store.get<ESM::Enchantment>().search(record->mEnchant);
                    ench && !ench->mEffects.mList.empty())
                    primaryEffect
                        = store.get<ESM::MagicEffect>().search(ench->mEffects.mList.front().mData.mEffectID);
                osg::Vec3f color(0.55f, 0.68f, 1.00f);
                if (primaryEffect)
                {
                    const ESM::RefId& effId = primaryEffect->mId;
                    if (effId == ESM::MagicEffect::FireDamage)
                        color.set(1.00f, 0.44f, 0.12f);
                    else if (effId == ESM::MagicEffect::FrostDamage)
                        color.set(0.36f, 0.78f, 1.00f);
                    else if (effId == ESM::MagicEffect::ShockDamage)
                        color.set(0.48f, 0.62f, 1.00f);
                    else if (effId == ESM::MagicEffect::Poison)
                        color.set(0.30f, 0.92f, 0.38f);
                    else
                    {
                        const osg::Vec4f effColor = primaryEffect->getColor();
                        const float peak = std::max({ effColor.r(), effColor.g(), effColor.b() });
                        if (peak >= 0.25f)
                            color.set(effColor.r() / peak, effColor.g() / peak, effColor.b() / peak);
                        else
                        {
                            const ESM::RefId& school = primaryEffect->mData.mSchool;
                            if (school == ESM::Skill::Destruction)
                                color.set(1.00f, 0.38f, 0.14f);
                            else if (school == ESM::Skill::Restoration)
                                color.set(1.00f, 0.90f, 0.45f);
                            else if (school == ESM::Skill::Alteration)
                                color.set(0.30f, 0.92f, 0.56f);
                            else if (school == ESM::Skill::Illusion)
                                color.set(0.88f, 0.38f, 1.00f);
                            else if (school == ESM::Skill::Mysticism)
                                color.set(0.66f, 0.36f, 1.00f);
                            else if (school == ESM::Skill::Conjuration)
                                color.set(0.42f, 0.54f, 1.00f);
                        }
                    }
                }
                attached.mEnchantColor = color;
            }
        }
        return attached;
    }

    // Raise an arm's motor limits for the duration of a swing, or put them
    // back. Never leaves them raised: an arm left stiff after the swing would
    // fight the balance controller for the rest of the actor's life.
    void setArmSwingMotors(RagdollCore::PassiveRagdoll& ragdoll, const RagdollCore::RagdollProfile& profile,
        const RagdollArmChain& arm, const RagdollCore::WeaponSwingProfile& swing, bool swinging,
        bool strengthenFrame)
    {
        for (const std::size_t body : { arm.mFrame, arm.mShoulder, arm.mElbow, arm.mHand })
        {
            if (body >= profile.mBodies.size() || !profile.mBodies[body].mConstraint)
                continue;
            const auto& motor = profile.mBodies[body].mConstraint->mMotor;
            // The carrying clavicle follows the arm's spring response, but
            // retains its authored torque budget and angular limits: on a
            // dynamic root the shoulder reaction has to be held by the trunk.
            // With a kinematic root the trunk is anchored, so an attack that
            // follows the animation can give the clavicle the same budget;
            // otherwise the shoulder's reaction spins the light clavicle
            // instead of moving the arm.
            const float scale = swinging && (body != arm.mFrame || strengthenFrame)
                ? std::max(swing.mMotorTorqueScale, 1.0f)
                : 1.0f;
            ragdoll.setMotorMaximumTorque(body, motor.mMaximumTorque * scale);
            if (swinging)
            {
                float frequency = swing.mSpringFrequency;
                float damping = swing.mSpringDamping;
#ifdef OPENMW_RAGDOLL_DEV_API
                // Dev A/B of the strike spring: OPENMW_RAGDOLL_STRIKE_SPRING="hz,damping".
                if (strengthenFrame)
                    if (const char* spec = RagdollCore::tuningText("OPENMW_RAGDOLL_STRIKE_SPRING"))
                    {
                        float f = 0.0f, d = 0.0f;
                        if (std::sscanf(spec, "%f,%f", &f, &d) == 2 && f > 0.0f && d > 0.0f)
                        {
                            frequency = f;
                            damping = d;
                        }
                    }
#endif
                // The swing spring is stated for the arm it moves. On a joint
                // that carries a weapon Jolt would size it for the bare pair:
                // a flat 35 Hz at the wrist of a longsword behaved like 1-2
                // Hz, softer than the idle motor it replaced, and the blade
                // swung 150 degrees out after every attack without any motor
                // saturating. With load factor s the effective frequency is
                // f/s and the effective damping ratio is zeta/s (0.07 at a
                // claymore wrist). Restoring the full stiffness (f*s) with the
                // swing's torque budget rang violently, the idle hand moving
                // at 850 units/s, and sqrt(s) with critical damping still rang
                // on a single arm. A quarter power of s and an effective
                // damping ratio of 0.3 is what the two-handed grips settle
                // with (8-16 steps after an attack, no flips).
                const auto& weaponRig = RagdollCore::weaponRigConfig();
                const float load = std::max(motor.mLoadScale, 1.0f);
                if (load > 1.0f)
                {
                    frequency *= std::pow(load, weaponRig.mSwingLoadExponent);
                    damping = std::max(damping, weaponRig.mSwingLoadDamping * load);
                }
                ragdoll.setMotorSpring(body, frequency, damping);
            }
            else
                ragdoll.setMotorSpring(body, motor.mFrequency, motor.mDamping);
            // The shoulder alone. Its authored cone is what stops a hand
            // reaching in front of the chest, and widening it for everyone
            // was measured to topple a swinging actor, shorten the brace and
            // break the stop, because looser shoulders change the body's
            // angular momentum everywhere. Held open only while swinging.
            if (body != arm.mShoulder)
                continue;
            const auto& constraint = *profile.mBodies[body].mConstraint;
            if (swinging)
                ragdoll.setSwingTwistJointLimits(body, swing.mShoulderNormalHalfCone, swing.mShoulderPlaneHalfCone,
                    -swing.mShoulderTwistLimit, swing.mShoulderTwistLimit);
            else
                ragdoll.setSwingTwistJointLimits(body, constraint.mNormalHalfConeAngle,
                    constraint.mPlaneHalfConeAngle, constraint.mTwistMinAngle, constraint.mTwistMaxAngle);
        }
    }

    // A standing request to put one hand somewhere. Everything the arms are
    // wanted for - bracing on the way up, guarding, reaching - is this plus a
    // rule for where the point goes, so the weight ramp and the world-to-model
    // conversion are written once here rather than per behaviour.

    // Development builds may override the prototype contact work profile
    // for calibration runs: "minimum impact J,full impact J,minimum cut
    // units/s,full cut units/s". Anything malformed keeps the defaults.
    // CONNECT-01 (build 61 bookmarks: 12 of 20 "didn't connect"; the
    // recording showed 75-200 eligible blade contacts in such cuts and no
    // strike): a hand control swing identity was a button press, so a chain
    // of cuts in one hold struck a foe once; any touch at 1 u/s - the blade
    // resting on the foe in the guard or brushing it in the wind-up - spent
    // that one strike, or for the longsword the contact episode's one impact;
    // and the earliest contact won over the real blow a few steps later.
    // On: every cut is its own swing and re-arms the episodes; only the cut
    // and `trailing` seconds after it (the physical blade trails the command
    // by 115-230 units) can strike; the strike is the strongest contact over
    // `window` steps from the first; a contact must approach at `approach`
    // u/s; a later impact `topUp` times the energy already paid in an
    // episode pays the difference.
    // `windCloses` 1: a new wind-up shuts the last cut's trailing window
    // (CONNECT-02, 10-07: a two-hander holds its cut stage 1 s after the
    // release, so the next press's backswing struck the foe 50 ms into the
    // wind-up - a full-price blow and a hit-stop mid wind-up, on most
    // point-blank backhands).
    // OPENMW_RAGDOLL_CONNECT = "window steps, approach, trailing s, top-up,
    // windCloses" (0 = off).
    const ConnectSettings& connectSettings()
    {
        return RagdollCore::combatTuningConfig().mConnect;
    }

    // Gore (stage 6, build 59 bookmark 9 "nastier cuts? bleeding?", build 61
    // bookmark 8 "more gruesome"): a cut or stab bursts `burst` x (1-3, by
    // severity) of Morrowind's blood effects at the wound, and from
    // `bleedFrom` severity up keeps bleeding for `seconds` x severity (3-9 s),
    // dropping blood every 0.5 s and taking `health` per second (never below
    // 1). OPENMW_RAGDOLL_GORE = "burst, bleed from, seconds, health" (0 = off).
    const std::array<float, 4>& goreSettings()
    {
        return RagdollCore::combatTuningConfig().mGore;
    }

    void spawnRagdollBlood(const MWWorld::Ptr& ptr, const osg::Vec3f& point, float scale)
    {
        const auto& settings = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();
        static unsigned variant = 0;
        const ESM::GameSetting* model
            = settings.search("Blood_Model_" + std::to_string(variant++ % 3));
        if (!model || model->mValue.getString().empty())
            return;
        int bloodType = 0;
        if (ptr.getType() == ESM::REC_NPC_)
            bloodType = ptr.get<ESM::NPC>()->mBase->mBloodType;
        else if (ptr.getType() == ESM::REC_CREA)
            bloodType = ptr.get<ESM::Creature>()->mBase->mBloodType;
        const ESM::GameSetting* texture = settings.search("Blood_Texture_" + std::to_string(bloodType));
        if (!texture || texture->mValue.getString().empty())
            texture = settings.search("Blood_Texture_0");
        const VFS::Path::Normalized path("meshes/" + model->mValue.getString());
        MWBase::Environment::get().getWorld()->spawnEffect(
            path, texture ? texture->mValue.getString() : std::string(), point, scale, false, false);
    }

    bool hitSoundsEnabled()
    {
        return RagdollCore::combatTuningConfig().mHitSounds;
    }

    // OPENMW_RAGDOLL_GUARD_HIT_SOUND: a parried or blocked weapon hit on a body
    // rings (it paid no damage, so no hit sound played). 0 = off.
    bool guardHitSoundEnabled()
    {
        return RagdollCore::combatTuningConfig().mGuardHitSound;
    }

    RagdollCore::ContactWorkProfile contactWorkProfileFromEnvironment()
    {
        RagdollCore::ContactWorkProfile profile;
        profile.mTopUpFactor = connectSettings().mTopUp;
#ifdef OPENMW_RAGDOLL_DEV_API
        if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CONTACT_WORK_PROFILE"))
        {
            std::istringstream stream(text);
            RagdollCore::ContactWorkProfile parsed;
            char comma = 0;
            if (stream >> parsed.mMinimumImpactEnergy >> comma >> parsed.mFullImpactEnergy >> comma
                >> parsed.mMinimumCutSpeed >> comma >> parsed.mFullCutSpeed)
            {
                parsed.mTopUpFactor = profile.mTopUpFactor;
                profile = parsed;
            }
        }
#endif
        return profile;
    }

    // WPN-07: seconds a counted hit on one target is held before the same
    // attacker may charge condition, skill progress or a hit reaction again.
    // Contact chatter, several victim bodies and cutting installments all
    // belong to the same blow; without the gate one swing can wear a weapon
    // and grant skill many times. Dev A/B: seconds, 0 disables.
    float contactHitCooldownSeconds()
    {
        static const auto seconds_tuned = RagdollCore::tuned<float>([] {
#ifdef OPENMW_RAGDOLL_DEV_API
            return std::min(
                RagdollCore::tuningNonNegativeFloat("OPENMW_RAGDOLL_HIT_COOLDOWN",
                    RagdollCore::StrikeCooldown::sDefaultCooldownSeconds),
                5.0f);
#else
            return RagdollCore::StrikeCooldown::sDefaultCooldownSeconds;
#endif
        });
        return seconds_tuned.get();
    }

    float contactAxisEffectiveMass(const JPH::Body& first, const JPH::Body& second,
        JPH::RVec3Arg point, JPH::Vec3Arg normal)
    {
        const auto inverseContribution = [&](const JPH::Body& body) {
            if (!body.IsDynamic())
                return 0.0f;
            const JPH::MotionProperties* motion = body.GetMotionPropertiesUnchecked();
            if (motion == nullptr)
                return 0.0f;
            const JPH::Vec3 lever(point - body.GetCenterOfMassPosition());
            const JPH::Vec3 leverCrossNormal = lever.Cross(normal);
            return motion->GetInverseMass()
                + body.GetInverseInertia().Multiply3x3(leverCrossNormal).Dot(leverCrossNormal);
        };
        const float inverseMass = inverseContribution(first) + inverseContribution(second);
        return std::isfinite(inverseMass) && inverseMass > 0.0f ? 1.0f / inverseMass : 0.0f;
    }

    // Hit-region tuning. Flatter than a full anatomical model on purpose:
    // skill should still matter more than location, but a head blow reads
    // heavier than a forearm graze and the legs are what can drop a body.
    // User bookmark 11 (2026-10-02): "hits in arms and legs should do
    // less damage, more the closer the hit was to the chest; head hits a
    // bit more damage and more stagger". OPENMW_RAGDOLL_REGION_DAMAGE=1 =
    // the older flat table (head 1.25 ... hands 0.7).
    // User 10-29: "squeeze everything so it's closer to 1, maybe 1.2"
    // (the clash and guard already stop many blows): the 10-02 table
    // mapped linearly from 0.4-1.5 onto 1.0-1.2, the order kept - hands
    // 1.0, head 1.2. On the 10-29 Ashinabi run the player's 53 blows
    // would have dealt x1.13. OPENMW_RAGDOLL_REGION_DAMAGE = 1 the old
    // flat table, 2 the 10-02 table.
    bool isLimbRegion(RagdollCore::AnatomicalRegion region) noexcept
    {
        using R = RagdollCore::AnatomicalRegion;
        switch (region)
        {
            case R::LeftUpperArm:
            case R::RightUpperArm:
            case R::LeftForearm:
            case R::RightForearm:
            case R::LeftHand:
            case R::RightHand:
            case R::LeftThigh:
            case R::RightThigh:
            case R::LeftCalf:
            case R::RightCalf:
            case R::LeftFoot:
            case R::RightFoot:
                return true;
            default:
                return false;
        }
    }

    float regionDamageScale(RagdollCore::AnatomicalRegion region) noexcept
    {
        const int table = RagdollCore::combatTuningConfig().mRegionDamageTable;
        using R = RagdollCore::AnatomicalRegion;
        if (table == 0)
            switch (region)
            {
                case R::Head: return 1.2f;
                case R::Neck: return 1.18f;
                case R::Chest: return 1.15f;
                case R::Abdomen: return 1.13f;
                case R::Pelvis: return 1.11f;
                case R::LeftClavicle:
                case R::RightClavicle: return 1.08f;
                case R::LeftUpperArm:
                case R::RightUpperArm:
                case R::LeftThigh:
                case R::RightThigh: return 1.05f;
                case R::LeftCalf:
                case R::RightCalf: return 1.03f;
                case R::LeftForearm:
                case R::RightForearm: return 1.02f;
                case R::LeftHand:
                case R::RightHand:
                case R::LeftFoot:
                case R::RightFoot: return 1.0f;
                case R::Unknown: return 1.0f;
            }
        const bool steep = table != 1;
        switch (region)
        {
            case R::Head: return steep ? 1.5f : 1.25f;
            case R::Neck: return steep ? 1.4f : 1.2f;
            case R::Chest: return steep ? 1.2f : 1.1f;
            case R::Abdomen: return steep ? 1.1f : 1.0f;
            case R::Pelvis: return 1.0f;
            case R::LeftClavicle:
            case R::RightClavicle: return 0.85f;
            case R::LeftUpperArm:
            case R::RightUpperArm: return steep ? 0.65f : 0.8f;
            case R::LeftForearm:
            case R::RightForearm: return steep ? 0.5f : 0.75f;
            case R::LeftHand:
            case R::RightHand: return steep ? 0.4f : 0.7f;
            case R::LeftThigh:
            case R::RightThigh: return steep ? 0.7f : 0.75f;
            case R::LeftCalf:
            case R::RightCalf: return steep ? 0.55f : 0.7f;
            case R::LeftFoot:
            case R::RightFoot: return steep ? 0.45f : 0.7f;
            case R::Unknown: return 1.0f;
        }
        return 1.0f;
    }

    // How much a partial blow pays (user 10-29: "lets let partial cuts pay
    // a larger share"; fights took 9-20 landed blows, 40-100 s, against
    // vanilla's ~5-8): a glancing approach (the blade meets the body at a
    // shallow angle, was 0.25), a contact glance (it skids or nicks off,
    // was 0.3), and the floor of a landed blow's whole partial scale (they
    // multiplied down to 0.04-0.075). Blocks and parries are untouched; the
    // failed roll's share is OPENMW_RAGDOLL_GLANCE_SHARE (launcher).
    // OPENMW_RAGDOLL_PARTIAL_PAY = "glancing, contact glance, floor"
    // (0.25,0.3,0 = before 10-29; 0.5,0.5,0.3 = before 10-30, when the user
    // asked that "all hits tend to 100%": now 0.75,0.75,0.6).
    const std::array<float, 3>& partialPaySettings()
    {
        return RagdollCore::combatTuningConfig().mPartialPay;
    }

    float regionReactionScale(RagdollCore::AnatomicalRegion region) noexcept
    {
        switch (region)
        {
            case RagdollCore::AnatomicalRegion::Head: return 1.5f;
            case RagdollCore::AnatomicalRegion::Neck: return 1.4f;
            case RagdollCore::AnatomicalRegion::Chest: return 1.15f;
            case RagdollCore::AnatomicalRegion::Abdomen: return 1.1f;
            case RagdollCore::AnatomicalRegion::Pelvis: return 1.25f;
            case RagdollCore::AnatomicalRegion::LeftClavicle:
            case RagdollCore::AnatomicalRegion::RightClavicle: return 0.9f;
            case RagdollCore::AnatomicalRegion::LeftUpperArm:
            case RagdollCore::AnatomicalRegion::RightUpperArm: return 0.9f;
            case RagdollCore::AnatomicalRegion::LeftForearm:
            case RagdollCore::AnatomicalRegion::RightForearm: return 0.85f;
            case RagdollCore::AnatomicalRegion::LeftHand:
            case RagdollCore::AnatomicalRegion::RightHand: return 0.8f;
            case RagdollCore::AnatomicalRegion::LeftThigh:
            case RagdollCore::AnatomicalRegion::RightThigh: return 1.1f;
            case RagdollCore::AnatomicalRegion::LeftCalf:
            case RagdollCore::AnatomicalRegion::RightCalf: return 1.0f;
            case RagdollCore::AnatomicalRegion::LeftFoot:
            case RagdollCore::AnatomicalRegion::RightFoot: return 0.95f;
            case RagdollCore::AnatomicalRegion::Unknown: return 1.0f;
        }
        return 1.0f;
    }

    // How hard the armour worn over a struck region is, as the share of
    // the blade's approach speed it throws back (restitution): heavy 0.8,
    // medium 0.55, light 0.3, cloth or skin 0.
    // Sparks where metal meets metal (user 2026-09-30: "add sparks when
    // metals connect"): bright streaks thrown off the struck surface,
    // sized by the approach speed. OPENMW_RAGDOLL_SPARKS=0 = off.
    void spawnSparks(
        JPH::RVec3Arg point, JPH::Vec3Arg normal, float approach, const osg::Vec3f* tint)
    {
        if (!RagdollCore::combatTuningConfig().mSparks || approach < 120.0f)
            return;
        // A burst of bright streaks off the struck surface (user 2026-09-30:
        // the blood-burst puffs with a spark texture "look like smoke").
        // Strength by approach speed: 120 u/s a few sparks, 900+ a shower.
        const float strength = std::clamp((approach - 120.0f) / 780.0f, 0.0f, 1.0f);
        MWBase::Environment::get().getWorld()->spawnSparks(
            osg::Vec3f(static_cast<float>(point.GetX()), static_cast<float>(point.GetY()), static_cast<float>(point.GetZ())),
            osg::Vec3f(normal.GetX(), normal.GetY(), normal.GetZ()), strength, tint);
    }

    RagdollCore::CreatureCombatProfile creatureCombatProfileFor(
        const MWWorld::ConstPtr& ptr, const osg::Vec3f* halfExtents)
    {
        if (ptr.isEmpty() || ptr.getType() != ESM::REC_CREA)
            return {};
        const ESM::Creature* base = ptr.get<ESM::Creature>()->mBase;
        if (!base)
            return {};
        const float radius = halfExtents ? std::max(halfExtents->x(), halfExtents->y()) : 24.0f;
        const bool flies = (base->mFlags & ESM::Creature::Flies) != 0;
        const std::string modelText = base->mModel.getOriginal();
        return RagdollCore::classifyCreatureProfile(base->mId.serializeText(), modelText, base->mData.mType,
            base->mBloodType, flies, radius, base->mData.mLevel);
    }

    RagdollCore::CreatureImpactSoundTier creatureMaterialSoundTier(RagdollCore::CreatureMaterial mat)
    {
        switch (mat)
        {
            case RagdollCore::CreatureMaterial::Metal:
                return RagdollCore::CreatureImpactSoundTier::Metal;
            case RagdollCore::CreatureMaterial::Stone:
            case RagdollCore::CreatureMaterial::Hide:
                return RagdollCore::CreatureImpactSoundTier::StoneOrHide;
            case RagdollCore::CreatureMaterial::Chitin:
            case RagdollCore::CreatureMaterial::Bone:
                return RagdollCore::CreatureImpactSoundTier::ChitinOrBone;
            case RagdollCore::CreatureMaterial::Flesh:
            case RagdollCore::CreatureMaterial::Ethereal:
            default:
                return RagdollCore::CreatureImpactSoundTier::Flesh;
        }
    }

    void playCreatureMaterialSound(const MWWorld::Ptr& target, RagdollCore::CreatureImpactSoundTier tier,
        float volume, float pitch)
    {
        if (target.isEmpty())
            return;
        auto sndMgr = MWBase::Environment::get().getSoundManager();
        static const ESM::RefId heavyHit = ESM::RefId::stringRefId("Heavy Armor Hit");
        static const ESM::RefId mediumHit = ESM::RefId::stringRefId("Medium Armor Hit");
        static const ESM::RefId lightHit = ESM::RefId::stringRefId("Light Armor Hit");
        switch (tier)
        {
            case RagdollCore::CreatureImpactSoundTier::Metal:
                sndMgr->playSound3D(target, heavyHit, volume, pitch);
                break;
            case RagdollCore::CreatureImpactSoundTier::StoneOrHide:
                sndMgr->playSound3D(target, mediumHit, volume, pitch);
                break;
            case RagdollCore::CreatureImpactSoundTier::ChitinOrBone:
                sndMgr->playSound3D(target, lightHit, volume, pitch);
                break;
            case RagdollCore::CreatureImpactSoundTier::Flesh:
            default:
                break;
        }
    }

    float armorHardnessAt(const MWWorld::Ptr& victim, RagdollCore::AnatomicalRegion region)
    {
        using Region = RagdollCore::AnatomicalRegion;
        if (victim.isEmpty())
            return 0.0f;
        const auto naturalCreatureHardness = [&]() -> float {
            if (victim.getType() != ESM::REC_CREA)
                return 0.0f;
            return creatureCombatProfileFor(victim).mBaseHardness;
        };
        if (!victim.getClass().hasInventoryStore(victim))
            return naturalCreatureHardness();
        int slot = -1;
        switch (region)
        {
            case Region::Head:
            case Region::Neck: slot = MWWorld::InventoryStore::Slot_Helmet; break;
            case Region::Chest:
            case Region::Abdomen: slot = MWWorld::InventoryStore::Slot_Cuirass; break;
            case Region::Pelvis:
            case Region::LeftThigh:
            case Region::RightThigh:
            case Region::LeftCalf:
            case Region::RightCalf: slot = MWWorld::InventoryStore::Slot_Greaves; break;
            case Region::LeftClavicle:
            case Region::LeftUpperArm: slot = MWWorld::InventoryStore::Slot_LeftPauldron; break;
            case Region::RightClavicle:
            case Region::RightUpperArm: slot = MWWorld::InventoryStore::Slot_RightPauldron; break;
            case Region::LeftForearm:
            case Region::LeftHand: slot = MWWorld::InventoryStore::Slot_LeftGauntlet; break;
            case Region::RightForearm:
            case Region::RightHand: slot = MWWorld::InventoryStore::Slot_RightGauntlet; break;
            case Region::LeftFoot:
            case Region::RightFoot: slot = MWWorld::InventoryStore::Slot_Boots; break;
            case Region::Unknown: return naturalCreatureHardness();
        }
        MWWorld::InventoryStore& inventory = victim.getClass().getInventoryStore(victim);
        const auto item = inventory.getSlot(slot);
        if (item == inventory.end() || item->getType() != ESM::Armor::sRecordId)
            return naturalCreatureHardness();
        const ESM::RefId skill = item->getClass().getEquipmentSkill(*item);
        if (skill == ESM::Skill::HeavyArmor)
            return 0.8f;
        if (skill == ESM::Skill::MediumArmor)
            return 0.55f;
        return 0.3f;
    }

    // Impact feel (user 2026-09-29). OPENMW_RAGDOLL_IMPACT_BOUNCE =
    // "scale,cap": a landed blow throws the weapon back at hardness x scale
    // of its approach speed (weapon body mass x speed, capped); 0 = off.
    // OPENMW_RAGDOLL_HITSTOP = "seconds,min speed": a blow at least that
    // fast holds the weapon (both, blade on blade) still that long.
    // OPENMW_RAGDOLL_IMPACT_PUSH = "scale,max body speed": the struck body
    // part takes the weapon's carried mass x approach speed x scale, at
    // most that change of speed; 0 = off.
    const std::array<float, 2>& impactBounceSetting()
    {
        return RagdollCore::combatTuningConfig().mImpactBounce;
    }
    const std::array<float, 2>& hitStopSetting()
    {
        return RagdollCore::combatTuningConfig().mHitStop;
    }
    const std::array<float, 2>& impactPushSetting()
    {
        return RagdollCore::combatTuningConfig().mImpactPush;
    }

    // OPENMW_RAGDOLL_K2_LOCKOUT (registry): the share every attack/guard
    // lockout is written at (clash knockaway, broken guard, disarm, the
    // bearings after a hit, K2_CLASH_OPEN's open guard); 1 = as before.
    float k2LockoutShare()
    {
        return RagdollCore::combatTuningConfig().mLockoutShare;
    }

    // K2_BLOW_PRESS (settled, was a switch) = "on, body share, mass cap kg"
    // (RagdollCore::BlowPressSettings; 0 = off).
    const RagdollCore::BlowPressSettings& k2BlowPress()
    {
        // K2_BLOW_PRESS, settled (was a switch, "1,0.15,8").
        static const RagdollCore::BlowPressSettings valueSettled = [] {
            RagdollCore::BlowPressSettings value;
            value.mOn = true;
            value.mBodyShare = 0.15f;
            value.mMassCap = 8.0f;
            return value;
        }();
        return valueSettled;
    }

    // OPENMW_RAGDOLL_K2_PUNCH_MASS (registry) = "kg, low-control share, press"
    // (RagdollCore::PunchMassSettings; kg 0 = the fist's 1 kg, today's).
    const RagdollCore::PunchMassSettings& k2PunchMass()
    {
        return RagdollCore::combatTuningConfig().mPunchMass;
    }

    // OPENMW_RAGDOLL_K2_LODGE (registry) = "stab, chop, pass" (each 1 or 0;
    // RagdollCore::LodgeSettings; 0,0,0 = off).
    const RagdollCore::LodgeSettings& k2Lodge()
    {
        return RagdollCore::combatTuningConfig().mLodge;
    }

// K2_PUSH_KICK (settled, was a switch) = "on, body share at Hand-to-hand 0,
    // added at 100, Strength cap, carry share, carry cap u/s, recoil share,
    // felling carry u/s"
    // (RagdollCore::PushKickSettings; 0 = KICK-01's push). The steady
    // victim's carry cap (KICK-02) is OPENMW_RAGDOLL_KICK's 13th value, set
    // where the kick lands (PhysicsSystem::stepKicks).
    const RagdollCore::PushKickSettings& k2PushKick()
    {
        // K2_PUSH_KICK, settled (was a switch, "1,0.1,0.25,4,2.5,320,0.2,200").
        static const RagdollCore::PushKickSettings valueSettled = [] {
            RagdollCore::PushKickSettings value;
            value.mOn = true;
            value.mBodyBase = 0.1f;
            value.mBodySkill = 0.25f;
            value.mStrengthCap = 4.0f;
            value.mCarry = 2.5f;
            value.mCarryCap = 320.0f;
            value.mRecoil = 0.2f;
            value.mFell = 200.0f;
            return value;
        }();
        return valueSettled;
    }


    void logRagdollIssues(const MWWorld::Ptr& ptr, std::string_view stage,
        const std::vector<RagdollProfile::SkeletonSnapshotIssue>& issues)
    {
        for (const auto& issue : issues)
            Log(Debug::Warning) << "Passive ragdoll " << stage << " failed for " << ptr.getCellRef().getRefId()
                                << " at " << issue.mPath << ": " << issue.mMessage;
    }

    void logRagdollIssues(
        const MWWorld::Ptr& ptr, std::string_view stage, const RagdollCore::ValidationResult& validation)
    {
        for (const auto& issue : validation.mIssues)
            Log(Debug::Warning) << "Passive ragdoll " << stage << " failed for " << ptr.getCellRef().getRefId()
                                << " at " << issue.mPath << ": " << issue.mMessage;
    }

    std::optional<RagdollCore::MotionPose> makeMotionPose(
        const MWWorld::Ptr& ptr, const MWPhysics::Actor& actor, std::vector<RagdollCore::Transform> bodyTransforms)
    {
        const osg::Vec3f position = ptr.getRefData().getPosition().asVec3();
        const osg::Vec3f scale = actor.getScale();
        if (!position.valid() || !scale.valid() || scale.x() <= 0.0f || scale.y() <= 0.0f || scale.z() <= 0.0f
            || std::abs(scale.x() - scale.y()) > 1e-3f || std::abs(scale.x() - scale.z()) > 1e-3f)
            return std::nullopt;

        RagdollCore::MotionPose result;
        result.mRootTransform.mTranslation = Misc::Convert::toJolt<JPH::Vec3>(position);
        result.mRootTransform.mRotation = Misc::Convert::toJolt(limpActorRotation(ptr, actor));
        result.mUniformScale = scale.x();
        result.mBodyTransforms = std::move(bodyTransforms);
        return result;
    }

    // Corpse motion (user 11-03: "the corpses move"): RAGDOLL_CORPSE_BUILD at
    // every limp build (deaths and cell loads) and RAGDOLL_CORPSE_TRACE every
    // 0.5 s of a corpse's first 12 s: where its root body and its actor are,
    // how fast it still moves and how far it is drawn off its physics.
    // OPENMW_RAGDOLL_CORPSE_TRACE=1 (unset = off).
    bool corpseTrace()
    {
        return RagdollCore::diagnosticsConfig().mCorpseTrace;
    }

    // The carry and the drag a death uses (ragdollcore lifecycle deathMotion):
    // - OPENMW_RAGDOLL_DEATH_CARRY_TRUE_CAP=1 (unset = off): the parts keep
    //   their share of motion off the body's own mean, not off the capped
    //   common velocity, which leaked the whole-body motion past the cap
    //   (corpse motion, 11-03: 15 + 0.15 x 185 = 43 u/s at a 200 u/s death);
    // - OPENMW_RAGDOLL_DEATH_DRAG = "rate, seconds" (3, 2.5; 0 = off): the
    //   corpse's common horizontal velocity drained at `rate` per second
    //   (10-30 play: the pelvis slid a median 32 u, 86 at p90, in the first
    //   1.5 s dead);
    // - K2_DEATH_MOMENTUM (settled, was a switch) replaces both with the
    //   body's real motion.
    // `carryVelocity` is DEATH_CARRY_VELOCITY's "share, cap".
    RagdollCore::DeathMotion deathMotionSettings(const std::array<float, 2>& carryVelocity)
    {
        const auto& loco = RagdollCore::locomotionTuningConfig();
        // K2_DEATH_MOMENTUM, settled (was a switch, "1,0,0").
        static constexpr std::array<float, 3> momentumSettled{ 1.0f, 0.0f, 0.0f };
        RagdollCore::DeathMotion old;
        old.mCarry = { carryVelocity[0], carryVelocity[1], loco.mDeathCarryTrueCap };
        old.mDragRate = loco.mDeathDrag[0];
        old.mDragSeconds = loco.mDeathDrag[1];
        return RagdollCore::deathMotion(old, momentumSettled);
    }

    // How far a body is drawn from its physics: the largest distance, over
    // its bodies, between a body's bone where the scene graph draws it and
    // where `pose` puts it (units; -1 = no bone found). The root bone alone
    // cannot show a corpse drawn turned about its actor, which lies under it.
    float drawnOffPhysics(const PassiveRagdollEntry& entry, const RagdollCore::RagdollPose& pose,
        const RagdollCore::RagdollProfile* profile)
    {
        MWRender::Animation* animation = MWBase::Environment::get().getWorld()->getAnimation(entry.getPtr());
        if (!animation || !profile || !entry.mRagdoll)
            return -1.0f;
        float worst = -1.0f;
        const std::size_t count
            = std::min({ entry.mRagdoll->getBodyCount(), profile->mBodies.size(), pose.mBodyTransforms.size() });
        for (std::size_t i = 0; i < count; ++i)
        {
            const osg::Node* bone = animation->getNode(profile->mBodies[i].mBone);
            const auto placed = entry.mRagdoll->getWorldBodyPosition(pose, i);
            if (!bone || !placed || bone->getParentalNodePaths().empty())
                continue;
            const osg::Vec3f drawn = osg::computeLocalToWorld(bone->getParentalNodePaths().front()).getTrans();
            worst = std::max(
                worst, (drawn - Misc::Convert::toOsg(*placed - JPH::RVec3(entry.mRenderShift))).length());
        }
        return worst;
    }

    // K2_DEATH_LIMITS (settled, was a switch): the seconds a corpse's
    // opened joints take to close, 0 = off.
    float deathLimitSeconds()
    {
        // K2_DEATH_LIMITS, settled (was a switch, "0.5").
        static constexpr float secondsSettled = 0.5f;
        return secondsSettled;
    }

    // A corpse carries its actor (user 10-31: "on death the npc bodies should
    // be released into a ragdoll, right now they do some movement and drags
    // the ragdoll around"): a corpse is drawn under its actor's scene node,
    // relative to where the actor stood when it died, and the death clip's
    // root motion went on moving the actor, so the drawn body slid with it
    // while its physics bodies lay still. The death watch never saw it: it
    // measures the physics pelvis. Now the actor takes no animation movement
    // (queueObjectMovement) and follows the corpse each step: over the floor
    // under its root body, the reference and poses rebased so the body is
    // drawn where it lies; looting and saves find it there too.
    // OPENMW_RAGDOLL_CORPSE_FOLLOW=0 = the old corpse.
    bool corpseFollow()
    {
        return RagdollCore::locomotionTuningConfig().mCorpseFollow;
    }

    void followCorpse(PassiveRagdollEntry& entry, Actor& actor, const JPH::BodyInterface& bodies)
    {
        if (entry.mPowered || !entry.mRagdoll || entry.mRagdoll->getBodyCount() == 0)
            return;
        const JPH::RVec3 root = bodies.GetCenterOfMassPosition(entry.mRagdoll->getBodyId(0));
        const JPH::RVec3 reference = entry.mRagdoll->getReferencePosition();
        std::optional<JPH::Real> floorZ;
        if (entry.mSurfaceQuery)
            if (const auto floor = entry.mSurfaceQuery(root + JPH::RVec3(0.0, 0.0, 10.0), -JPH::Vec3::sAxisZ(), 200.0f))
                floorZ = floor->first.GetZ();
        const osg::Vec3f actorAt = actor.getPhysicsPosition();
        const std::optional<JPH::RVec3> followed = RagdollCore::corpseFollowTarget(
            root, reference, floorZ, JPH::RVec3(actorAt.x(), actorAt.y(), actorAt.z()));
        if (!followed)
            return;
        const JPH::RVec3 next = *followed;
        const osg::Vec3f nextActor(static_cast<float>(next.GetX()), static_cast<float>(next.GetY()),
            static_cast<float>(next.GetZ()));
        const JPH::Quat rotation = entry.mExperimentalReferenceRotation;
        RagdollCore::RagdollPose previous = entry.mPreviousPhysicsPose;
        RagdollCore::RagdollPose current = entry.mCurrentPhysicsPose;
        RagdollCore::RagdollPose source = entry.mTransitionSourcePose;
        if ((!previous.mBodyTransforms.empty() && !entry.mRagdoll->rebaseModelPose(previous, next, rotation))
            || (entry.mCurrentPhysicsPoseCaptured && !entry.mRagdoll->rebaseModelPose(current, next, rotation))
            || (!source.mBodyTransforms.empty() && !entry.mRagdoll->rebaseModelPose(source, next, rotation))
            || !entry.mRagdoll->setReferenceTransform(next, rotation))
            return;
        entry.mPreviousPhysicsPose = std::move(previous);
        entry.mCurrentPhysicsPose = std::move(current);
        entry.mTransitionSourcePose = std::move(source);
        actor.setPoweredRagdollPosition(nextActor);
        const osg::Vec3f synchronized = actor.getPhysicsPosition();
        entry.mSynchronizedActorPosition = JPH::RVec3(synchronized.x(), synchronized.y(), synchronized.z());
    }
}
