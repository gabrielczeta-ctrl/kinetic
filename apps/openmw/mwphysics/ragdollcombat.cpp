// Ragdoll combat resolution: wounds, AI duels & strike planning, lodges,
// bare-hand defense, shoves, kicks, projectile impacts, and combat reactions.

#include "ragdollentryincludes.hpp"

using namespace JPH;

namespace MWPhysics
{
#ifdef OPENMW_RAGDOLL_DEV_API
    std::uint64_t PhysicsSystem::stageWoundReceipt(const MWWorld::Ptr& ptr, std::string_view body, int kind,
        const osg::Vec3f& point, const osg::Vec3f& normal, const MWWorld::Ptr& attacker, float weaponAlong)
    {
        // Native diagnostic seam: exercise the real Lua receipt, renderer and
        // controller without claiming the fixture is a measured weapon hit.
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || kind < 1 || kind > 3 || !point.valid()
            || !normal.valid() || normal.length2() < 0.5f)
            return 0;
        auto& entry = *found->second;
        const auto region = RagdollCore::regionForBodyName(body);
        if (region == RagdollCore::AnatomicalRegion::Unknown)
            return 0;
        const auto bodyIt = std::find(entry.mBodyRegions.begin(), entry.mBodyRegions.end(), region);
        if (bodyIt == entry.mBodyRegions.end())
            return 0;
        const auto index = static_cast<std::uint32_t>(bodyIt - entry.mBodyRegions.begin());
        auto& bodies = mPhysicsSystem.GetBodyInterface();
        const auto bodyId = entry.mRagdoll->getBodyId(index);
        const auto inverse = bodies.GetRotation(bodyId).Conjugated();
        RagdollCore::WoundContactSnapshot wound;
        wound.mKind = static_cast<RagdollCore::WoundKind>(kind);
        wound.mTargetLocalPoint = inverse * JPH::Vec3(Misc::Convert::toJolt<JPH::RVec3>(point)
            - bodies.GetCenterOfMassPosition(bodyId));
        wound.mTargetLocalNormal = inverse * Misc::Convert::toJolt<JPH::Vec3>(normal);
        wound.mTargetLocalTangent = inverse * JPH::Vec3::sAxisX();
        static std::uint64_t nextTestId = std::uint64_t{1} << 48;
        const auto id = ++nextTestId;
        while (entry.mPendingWounds.size() >= 32)
            entry.mPendingWounds.erase(entry.mPendingWounds.begin());
        // The attacker's side of the contact, when one is named: a point on
        // its weapon (the receipt reads the blood's place from it).
        std::uint64_t attackerIdentity = entry.mSerial + 1;
        JPH::RVec3 contactPoint = Misc::Convert::toJolt<JPH::RVec3>(point);
        if (const auto striker = attacker.isEmpty() ? mPassiveRagdolls.end() : mPassiveRagdolls.find(attacker.mRef);
            striker != mPassiveRagdolls.end() && striker->second->mWeapon && striker->second->mWeapon->mAttached)
        {
            const auto& weapon = *striker->second->mWeapon;
            const JPH::BodyID weaponId = striker->second->mRagdoll->getBodyId(weapon.mWeaponBody);
            attackerIdentity = striker->second->mSerial;
            contactPoint = bodies.GetCenterOfMassPosition(weaponId)
                + bodies.GetRotation(weaponId)
                    * (weapon.mBladeAxis * (weaponAlong * weapon.tipDistanceFromHand()) - weapon.mCenterFromHand);
        }
        entry.mPendingWounds.emplace(id, PassiveRagdollEntry::PendingWound{ RagdollCore::WeaponContactEvent(
            id, attackerIdentity, entry.mSerial, "diagnostic", 0, bodyId.GetIndexAndSequenceNumber(),
            mJoltStepSerial, id, true, contactPoint,
            -Misc::Convert::toJolt<JPH::Vec3>(normal), 1, 1, 1, index, region, entry.mSerial, wound) });
        return id;
    }
#endif

    bool PhysicsSystem::beginPhysicalHitReceipt(const MWWorld::Ptr& ptr, std::uint64_t id)
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return false;
        auto& entry = *found->second;
        const auto pending = entry.mPendingWounds.find(id);
        if (pending == entry.mPendingWounds.end() || pending->second.mClaimed)
            return false;
        if (!pending->second.mContact.matchesGeneration(entry.mSerial)
            || mJoltStepSerial - pending->second.mContact.physicsStep() > 300)
        {
            entry.mPendingWounds.erase(pending);
            return false;
        }
        pending->second.mClaimed = true;
        return true;
    }

    void PhysicsSystem::finishPhysicalHitReceipt(
        const MWWorld::Ptr& ptr, std::uint64_t id, float health, float fatigue)
    {
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return;
        auto& entry = *found->second;
        const auto pending = entry.mPendingWounds.find(id);
        if (pending == entry.mPendingWounds.end() || !pending->second.mClaimed)
            return;
        const bool glancingMiss = pending->second.mGlancingMiss;
        const auto contact = pending->second.mContact;
        entry.mPendingWounds.erase(pending);
        if (glancingMiss)
            return;
        const auto& wound = contact.wound();
        // A blow without a wound kind (no blade surface profile) is priced by
        // its health damage alone, like a slash: it still hurts and reacts.
        const bool woundKind = wound.mKind != RagdollCore::WoundKind::None;
        const float severity = woundKind ? RagdollCore::woundSeverity(wound.mKind, health, fatigue)
            : RagdollCore::woundSeverity(RagdollCore::WoundKind::Slash, health, 0.0f);
        ++entry.mWoundReceiptCount;
        entry.mLastWoundHealth = health;
        entry.mLastWoundFatigue = fatigue;
        entry.mLastWoundKind = RagdollCore::woundKindName(wound.mKind);
        entry.mLastWoundRegion = RagdollCore::regionName(contact.region());
        if (severity <= 0 || contact.targetBodyIndex() >= entry.mRagdoll->getBodyCount())
            return;

        auto& bodies = mPhysicsSystem.GetBodyInterface();
        const auto bodyId = entry.mRagdoll->getBodyId(contact.targetBodyIndex());
        const JPH::Quat rotation = bodies.GetRotation(bodyId);
        const JPH::RVec3 point = bodies.GetCenterOfMassPosition(bodyId) + rotation * wound.mTargetLocalPoint;
        // Without a wound snapshot the contact's own normal (world space).
        const JPH::Vec3 normal = woundKind ? JPH::Vec3(rotation * wound.mTargetLocalNormal) : -contact.normal();
        const JPH::Vec3 tangent = rotation * wound.mTargetLocalTangent;
        // Gore (stage 6): a burst at a cut or stab, a bleed from a deep one,
        // and a smaller split-skin blood spray on crushing blunt blows.
        // Queued: the receipt may come from the Lua thread, and effects are
        // scene changes (spawned in updatePassiveRagdolls).
        const bool crushingBlunt
            = wound.mKind == RagdollCore::WoundKind::Bruise && health >= 8.0f && severity >= 0.60f;
        if (goreSettings()[0] > 0.0f && woundKind
            && (wound.mKind != RagdollCore::WoundKind::Bruise || crushingBlunt))
        {
            const int bursts = crushingBlunt
                ? (severity >= 0.90f ? 2 : 1)
                : 1 + std::min(2, static_cast<int>(severity * 2.0f));
            const float bluntScale = crushingBlunt ? 0.70f : 1.0f;
            for (int k = 0; k < bursts; ++k)
                entry.mPendingBlood.push_back({ point + JPH::RVec3(normal * (2.0f * k)),
                    goreSettings()[0] * bluntScale * (0.8f + 0.4f * std::min(1.0f, severity)) });
            if (!crushingBlunt && severity >= goreSettings()[1] && entry.mBleeds.size() < 6)
                entry.mBleeds.push_back({ contact.targetBodyIndex(), wound.mTargetLocalPoint,
                    goreSettings()[2] * std::min(1.5f, severity), 0.2f, severity });
        }
        // OPENMW_RAGDOLL_WOUND_MARKS=0: no marks drawn (diagnostics, 10-06:
        // a hub reset crash in RigGeometry::cull, see PLAN.md).
        static const auto woundMarks_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_WOUND_MARKS");
            return !(text && std::atoi(text) == 0);
        });
        static const auto& woundMarks = woundMarks_tuned.get();
        if (!woundKind || !woundMarks)
            ; // no mark: the renderer needs a cut, stab or bruise
        else if (auto* animation = MWBase::Environment::get().getWorld()->getAnimation(ptr))
            if (animation->addLocalizedWound(RagdollCore::regionName(contact.region()),
                    static_cast<int>(wound.mKind), Misc::Convert::toOsg(point),
                    Misc::Convert::toOsg(normal), Misc::Convert::toOsg(tangent), severity))
            {
                ++entry.mWoundMarkCount;
                // NET-02: sync wounds taken by the local player onto the remote opponent's puppet.
                if (mGameplay->mNetActive && ptr == MWMechanics::getPlayer())
                {
                    MWWorld::NetWound netWound;
                    netWound.mRegion = static_cast<std::uint8_t>(contact.region());
                    netWound.mWoundKind = static_cast<std::uint8_t>(wound.mKind);
                    netWound.mPoint = { static_cast<float>(point.GetX()), static_cast<float>(point.GetY()),
                        static_cast<float>(point.GetZ()) };
                    netWound.mNormal = { normal.GetX(), normal.GetY(), normal.GetZ() };
                    netWound.mTangent = { tangent.GetX(), tangent.GetY(), tangent.GetZ() };
                    netWound.mSeverity = severity;
                    netWound.mBloodAmount = (goreSettings()[0] > 0.0f
                            && (wound.mKind != RagdollCore::WoundKind::Bruise || crushingBlunt))
                        ? goreSettings()[0] * (crushingBlunt ? 0.70f : 1.0f)
                            * (0.8f + 0.4f * std::min(1.0f, severity))
                        : 0.0f;
                    queueNetWound(netWound);
                }
                // WOUNDFX FX4 (level 4): the blade that cut flesh or cloth
                // carries the blood where it went in (the pose at the receipt),
                // 0 .. 1 from where the animation holds the mesh to its tip:
                // the renderer's measure, so K2_SPEAR_GRIP's shift of the hand
                // is taken out and it is told which way the tip is
                // (BLADE-BLOOD-01: the renderer took the end further from the
                // grip for the tip - a steel spear's butt, 72 against 65, and
                // either end of an iron spear, 53.1 both ways).
                const int surface = animation->getLastWoundSurface(); // 0 skin, 1 cloth, 2 armour
                float bloodAlong = std::numeric_limits<float>::quiet_NaN();
                bool bloodQueued = false;
                const auto attacker = std::find_if(mPassiveRagdolls.begin(), mPassiveRagdolls.end(),
                    [&](const auto& c) { return c.second->mSerial == contact.attackerActorIdentity(); });
                // A stab that hurt through armour leaves a little on the very
                // point (user 11-16: "only a little bit of blood"); other
                // hits on armour leave none.
                const bool throughArmour
                    = surface == 2 && wound.mKind == RagdollCore::WoundKind::Puncture && health > 0.0f;
                const bool bloodyBlunt = crushingBlunt && severity >= 0.65f;
                if (((surface == 0 || surface == 1)
                            ? (wound.mKind != RagdollCore::WoundKind::Bruise || bloodyBlunt)
                            : throughArmour)
                    && attacker != mPassiveRagdolls.end() && attacker->second->mWeapon
                    && attacker->second->mWeapon->mAttached && attacker->second->mWeapon->tipDistanceFromHand() > 1.0f)
                    if (auto* blade = MWBase::Environment::get().getWorld()->getAnimation(attacker->second->getPtr()))
                    {
                        const auto& weapon = *attacker->second->mWeapon;
                        const JPH::BodyID id = attacker->second->mRagdoll->getBodyId(weapon.mWeaponBody);
                        const float originToTip = weapon.tipDistanceFromHand() - weapon.mGripShift;
                        const float along = ((bodies.GetRotation(id).Conjugated()
                                                     * JPH::Vec3(contact.point() - bodies.GetCenterOfMassPosition(id))
                                                 + weapon.mCenterFromHand)
                                                    .Dot(weapon.mBladeAxis)
                                                - weapon.mGripShift)
                            / std::max(originToTip, 1.0f);
                        const float spread = 0.06f + 0.1f * std::min(severity, 1.0f);
                        const int bloodType = ptr.getType() == ESM::REC_NPC_ ? ptr.get<ESM::NPC>()->mBase->mBloodType
                            : ptr.getType() == ESM::REC_CREA ? ptr.get<ESM::Creature>()->mBase->mBloodType
                                                              : 0;
                        const bool puncture = wound.mKind == RagdollCore::WoundKind::Puncture;
                        bloodAlong = along;
                        // A stab bloodies the point whatever the pose at the
                        // receipt says (a point already drawn back reads past 1).
                        if (std::isfinite(along) && originToTip > 1.0f)
                            bloodQueued = blade->addWeaponBlood(
                                throughArmour ? 1.0f - spread
                                    : puncture ? std::min(along - spread, 1.0f - 2.0f * spread)
                                               : along - spread,
                                puncture ? 1.0f : along + spread,
                                std::min(severity, 1.0f) * (throughArmour ? 0.25f : surface == 1 ? 0.5f : 1.0f),
                                bloodType,
                                weapon.mTipInMount);
                    }
                // Why a hit did or did not bloody the weapon (BLADE-BLOOD-01:
                // the 11-16 spear bookmark's log could not say).
                Log(Debug::Info) << "RAGDOLL_WEAPON_BLOOD victim=" << ptr.getCellRef().getRefId() << " kind="
                                 << RagdollCore::woundKindName(wound.mKind) << " surface=" << surface
                                 << " attacker_weapon="
                                 << (attacker != mPassiveRagdolls.end() && attacker->second->mWeapon
                                         && attacker->second->mWeapon->mAttached)
                                 << " along=" << bloodAlong << " queued=" << bloodQueued;
            }

        // A pose flinch is local, and does not feed generic whole-body stun.
        const auto index = static_cast<std::size_t>(contact.region());
        const auto body = contact.targetBodyIndex();
        if (index > 0 && index < entry.mWoundReactions.size()
            && body < entry.mCurrentPhysicsPose.mBodyTransforms.size())
        {
            const auto& pose = entry.mCurrentPhysicsPose.mBodyTransforms;
            const int parent = entry.mReplayCreationSkeleton.mBones[body].mParent;
            const JPH::Vec3 lever = parent >= 0
                ? pose[body].mTranslation - pose[parent].mTranslation : JPH::Vec3::sAxisZ();
            const auto push = entry.mRagdoll->getModelVector(-normal);
            JPH::Vec3 axis = push ? lever.Cross(*push) : JPH::Vec3::sZero();
            if (axis.LengthSq() < 1e-4f)
                axis = pose[body].mRotation * JPH::Vec3::sAxisX();
            entry.mWoundAxes[index] = pose[body].mRotation.Conjugated() * axis.Normalized();
            entry.mWoundBodies[index] = body;
            // A small resolved hit still needs a readable withdrawal. The
            // square-root response curve preserves the regional angle caps
            // and existing motor budgets without amplifying actual damage.
            entry.mWoundReactions[index].begin(std::sqrt(severity));
        }
        entry.addRegionDamage(contact.region(), health + fatigue);
        Log(Debug::Info) << "RAGDOLL_WOUND_RECEIPT id=" << id << " actor=" << ptr.getCellRef().getRefId()
            << " kind=" << entry.mLastWoundKind << " region=" << entry.mLastWoundRegion
            << " health=" << health << " fatigue=" << fatigue << " marks=" << entry.mWoundMarkCount;
    }

    // RXN-02 M2: everything one counted blow does to the struck body, in one
    // place, read from the blow record (the strike loop and the scripted
    // test blow both come here). Returns the push given to the struck part.
    // Guard blows (user 10-07: "a good hit to the weapon/shield pushes away
    // correspondingly. A good hit with the hammer vs a shield should push back
    // and cause stagger"): a blow that lands on a weapon or a shield is a blow
    // like any other - through the one entry point, struck on the arm that
    // holds it, its push on the braced trunk - instead of the old band
    // impulses. Blocked: at most a flinch, unless the guard was beaten.
    // OPENMW_RAGDOLL_GUARD_BLOWS=1 (with REACTION_V2).
    // CROWD (user 10-09: "better AI when fighting multiple enemies, they start
    // overlapping each other because they grab the same path"; chosen: all
    // attack, spaced). OPENMW_RAGDOLL_CROWD=1.
    bool PhysicsSystem::crowdEnabled()
    {
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CROWD");
            return text && std::atoi(text) != 0;
        });
        static const auto& enabled = enabled_tuned.get();
        return enabled;
    }

    // CLASH-V2 (user 10-09): see the clash branch in the strike loop.
    bool PhysicsSystem::clashV2Enabled()
    {
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CLASH_V2");
            return text && std::atoi(text) != 0;
        });
        static const auto& enabled = enabled_tuned.get();
        return enabled;
    }

    // The arm behind a blade in a clash: Strength / 50 (0.6-1.5); a guard also
    // by how fresh it is (0.5 + 0.5 x fatigue share).
    float PhysicsSystem::clashArmFactor(const RagdollCore::SwingStats& swing, bool guard)
    {
        // OPENMW_RAGDOLL_CLASH_ARM = how much Strength counts (an exponent on
        // the Strength factor, 1 = fully, 0.5 = its square root).
        static const auto armWeight_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CLASH_ARM");
            return text ? std::clamp(static_cast<float>(std::atof(text)), 0.0f, 2.0f) : 1.0f;
        });
        static const auto& armWeight = armWeight_tuned.get();
        float factor = std::pow(RagdollCore::strengthFactor(swing.mStrength), armWeight);
        if (guard)
            factor *= RagdollCore::clashGuardFreshness(swing.mFatigue);
        else
            factor *= 0.72f + 0.28f * RagdollCore::fatigueCadenceScale(swing.mFatigue);
        return factor;
    }

    // Vanilla's block fatigue (MWMechanics::blockMeleeAttack), for a blade
    // that stopped or turned a blow.
    void PhysicsSystem::payBlockFatigue(const MWWorld::Ptr& blocker, const MWWorld::Ptr& attacker, float attackStrength)
    {
        if (blocker.isEmpty() || !blocker.getClass().isActor())
            return;
        const auto& gmst = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();
        static const float base = gmst.find("fFatigueBlockBase")->mValue.getFloat();
        static const float mult = gmst.find("fFatigueBlockMult")->mValue.getFloat();
        static const float weaponMult = gmst.find("fWeaponFatigueBlockMult")->mValue.getFloat();
        float loss = base + std::min(1.0f, blocker.getClass().getNormalizedEncumbrance(blocker)) * mult;
        if (!attacker.isEmpty() && attacker.getClass().hasInventoryStore(attacker))
        {
            auto& store = attacker.getClass().getInventoryStore(attacker);
            const auto held = store.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            if (held != store.end())
                loss += held->getClass().getWeight(*held) * attackStrength * weaponMult;
        }
        auto& stats = blocker.getClass().getCreatureStats(blocker);
        MWMechanics::DynamicStat<float> fatigue = stats.getFatigue();
        fatigue.setCurrent(fatigue.getCurrent() - loss, false);
        stats.setFatigue(fatigue);
        Log(Debug::Info) << "RAGDOLL_BLOCK_FATIGUE blocker=" << blocker.getCellRef().getRefId() << " loss=" << loss
                         << " left=" << fatigue.getCurrent();
    }

    bool PhysicsSystem::guardBlowsEnabled()
    {
        static const auto on_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_GUARD_BLOWS");
            return text && std::atoi(text) != 0;
        });
        static const auto& on = on_tuned.get();
        return on;
    }

    float PhysicsSystem::applyGuardBlow(PassiveRagdollEntry& side, const PassiveRagdollEntry& other,
        JPH::RVec3Arg point, JPH::Vec3Arg direction, float momentum, bool shield, bool beaten, bool blunt,
        std::uint64_t physicsStep)
    {
        if (!guardBlowsEnabled() || !side.mRagdoll || !side.mTorsoBodyIndex || !(momentum > 0.0f)
            || !std::isfinite(momentum))
            return 0.0f;
        RagdollCore::Blow blow;
        blow.mId = RagdollCore::nextBlowId();
        blow.mPhysicsStep = physicsStep;
        blow.mAttacker = other.mSerial;
        blow.mVictim = side.mSerial;
        blow.mKind = blunt ? RagdollCore::BlowKind::Blunt : RagdollCore::BlowKind::Edge;
        blow.mRegion = shield ? RagdollCore::AnatomicalRegion::LeftForearm : RagdollCore::AnatomicalRegion::RightForearm;
        blow.mBodyIndex = static_cast<std::uint32_t>(*side.mTorsoBodyIndex);
        blow.mPoint = point;
        // Round 4, OPENMW_RAGDOLL_RXN2_GUARD_PUSH = "held share, side share"
        // (0 = as before): a held block pushes the trunk with its share of the
        // momentum (the braced arm takes the rest); a beaten guard is pushed
        // toward the defender's own right (user: "pushed to his right"). The
        // bands, tier and dv read the push applied.
        static const auto guardPush_tuned = RagdollCore::tuned<RagdollCore::GuardPushSettings>(
            [] { return RagdollCore::parseGuardPush(RagdollCore::tuningText("OPENMW_RAGDOLL_RXN2_GUARD_PUSH")); });
        const RagdollCore::GuardPushSettings& guardPush = guardPush_tuned.get();
        JPH::Vec3 travel = direction;
        float pushMomentum = momentum;
        // Balance V3 stage 5 (root-causes.md part 2 section 4, "a blocked blow is the
        // same impulse on the shield or weapon arm"): no held share, no turn to the
        // right; the blow lands on the guard arm's forearm and the push passes the
        // braced arm's share on to the trunk (applyBlowReaction, impulsereaction.hpp).
        const bool push5 = RagdollCore::balanceV3At(5);
        if (push5)
            for (std::size_t i = 0; i < side.mBodyRegions.size() && i < side.mRagdoll->getBodyCount(); ++i)
                if (side.mBodyRegions[i] == blow.mRegion)
                {
                    blow.mBodyIndex = static_cast<std::uint32_t>(i);
                    break;
                }
        if (guardPush.on() && !push5)
        {
            const JPH::Vec3 forward = side.reactionForward();
            const JPH::Vec3 right = forward.Cross(JPH::Vec3::sAxisZ());
            travel = RagdollCore::guardPushDirection(direction, right, beaten, guardPush);
            pushMomentum = RagdollCore::guardPushMomentum(momentum, beaten, guardPush);
            const JPH::Vec3 from = direction.NormalizedOr(JPH::Vec3::sZero());
            const JPH::Vec3 to = travel.NormalizedOr(JPH::Vec3::sZero());
            Log(Debug::Info) << "RAGDOLL_GUARD_PUSH actor=" << side.getPtr().getCellRef().getRefId()
                             << " beaten=" << beaten << " momentum=" << momentum << "->" << pushMomentum
                             << " turn_deg="
                             << std::acos(std::clamp(from.Dot(to), -1.0f, 1.0f)) * 180.0f / JPH::JPH_PI
                             << " right_share=" << to.Dot(right.NormalizedOr(JPH::Vec3::sZero()));
        }
        const JPH::Vec3 apart(side.mRagdoll->getReferencePosition() - other.mRagdoll->getReferencePosition());
        const JPH::Vec3 apartFlat
            = JPH::Vec3(apart.GetX(), apart.GetY(), 0.0f).NormalizedOr(-side.reactionForward());
        JPH::Vec3 pushDir = travel.IsNearZero() ? apartFlat : travel.Normalized();
        if (beaten)
        {
            // BM1 (30.2 s): a shattered parry must drive the defender decisively
            // backwards away from the attacker (instead of 96% sideways) so they
            // have to step back and rebalance while their weapon is knocked back.
            pushDir = (apartFlat * 0.72f + pushDir * 0.28f).NormalizedOr(apartFlat);
        }
        blow.mDirection = pushDir;
        blow.mAttackerToVictim = JPH::Vec3(apart.GetX(), apart.GetY(), 0.0f);
        blow.mApproachSpeed = pushMomentum;
        blow.mCarriedMass = 1.0f;
        blow.mBodyCarry = beaten
            ? (push5 ? std::clamp(momentum * 0.014f, 18.0f, 44.0f) : std::clamp(momentum * 0.024f, 32.0f, 68.0f))
            : (!push5 && momentum >= 1350.0f ? std::clamp((momentum - 1200.0f) * 0.014f, 0.0f, 24.0f) : 0.0f);
        blow.mBlocked = true;
        blow.mGuardBeaten = beaten;
        blow.mVictimState = side.blowVictimState();
        const float pushed = applyBlowReaction(side, blow);
        if (!shield)
        {
            side.knockWeapon(beaten ? 1.0f : std::clamp(momentum / 2200.0f, 0.0f, 1.0f));
            if (beaten)
            {
                side.mWheel.openGuard(0.70f);
                side.beginHscKnock(pushDir * 6.0f, true);
                if (side.mWeapon && side.mWeapon->mAttached && side.mWeapon->mWeaponBody < side.mRagdoll->getBodyCount())
                {
                    const JPH::Vec3 right = side.reactionForward().Cross(JPH::Vec3::sAxisZ()).NormalizedOr(JPH::Vec3::sAxisX());
                    const JPH::Vec3 bladeBlast = (apartFlat * 0.65f + right * 0.55f + JPH::Vec3(0.0f, 0.0f, 0.20f)).Normalized();
                    mPhysicsSystem.GetBodyInterface().AddImpulse(side.mRagdoll->getBodyId(side.mWeapon->mWeaponBody),
                        bladeBlast * std::clamp(momentum * 0.018f, 12.0f, 38.0f));
                }
            }
        }
        if (!beaten)
            side.beginParryStep(false);
        Log(Debug::Info) << "RAGDOLL_GUARD_BLOW actor=" << side.getPtr().getCellRef().getRefId()
                         << " from=" << other.getPtr().getCellRef().getRefId() << " shield=" << shield
                         << " momentum=" << momentum << " beaten=" << beaten << " blunt=" << blunt << " pushed=" << pushed;
        return pushed;
    }

    bool PhysicsSystem::shieldGuardBeaten(const PassiveRagdollEntry& side, float momentum)
    {
        // A shield holds about a strapped arm's worth (1050 kg u/s: a solid
        // longsword cut) when the bearer is fresh and of middling strength;
        // tired or weak it holds less, and a winded (<= 8% fatigue) defender's
        // guard shatters cleanly under pressure.
        const float firmness
            = 1050.0f * RagdollCore::shieldFirmnessScale(side.mSwingStats.mFatigue, side.mSwingStats.mStrength);
        const float windedScale = side.mSwingStats.mFatigue <= 0.08f ? 0.55f : 1.0f;
        return momentum > 1.2f * firmness * windedScale;
    }

    void PhysicsSystem::breakParryGuard(PassiveRagdollEntry& side, float lockout)
    {
        // The clash broke (or took) the parry's guard: it drops and stays
        // down for the lockout.
        side.mGuardActive = false;
        side.mClashLockout = std::max(side.mClashLockout, lockout * k2LockoutShare());
    }

    bool PhysicsSystem::applyTestGuardBlow(const MWWorld::ConstPtr& victimPtr, const MWWorld::ConstPtr& attackerPtr,
        bool shield, std::optional<bool> beaten, const osg::Vec3f& direction, float momentum, bool blunt)
    {
        if (!direction.valid() || direction.length2() <= 1e-6f || !std::isfinite(momentum) || momentum <= 0.0f)
            return false;
        const auto victimFound = mPassiveRagdolls.find(victimPtr.mRef);
        const auto attackerFound = mPassiveRagdolls.find(attackerPtr.mRef);
        if (victimFound == mPassiveRagdolls.end() || attackerFound == mPassiveRagdolls.end())
            return false;
        PassiveRagdollEntry& victim = *victimFound->second;
        const PassiveRagdollEntry& attacker = *attackerFound->second;
        if (!victim.mRagdoll || !attacker.mRagdoll)
            return false;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        // The point: the shield's or the guarding blade's centre, else the forearm.
        std::optional<std::size_t> body;
        if (shield && victim.mShield && victim.mShield->mShieldBody < victim.mRagdoll->getBodyCount())
            body = victim.mShield->mShieldBody;
        else if (!shield && victim.mWeapon && victim.mWeapon->mAttached
            && victim.mWeapon->mWeaponBody < victim.mRagdoll->getBodyCount())
            body = victim.mWeapon->mWeaponBody;
        else if (const RagdollCore::RagdollProfile* profile
                 = victim.mRuntimeProfile ? victim.mRuntimeProfile.get() : mPassiveRagdollProfile.get())
            for (std::size_t i = 0; i < profile->mBodies.size(); ++i)
                if (profile->mBodies[i].mName == (shield ? "left_forearm" : "right_forearm"))
                    body = i;
        if (!body || *body >= victim.mRagdoll->getBodyCount())
            return false;
        const JPH::RVec3 point
            = mPhysicsSystem.GetBodyInterface().GetCenterOfMassPosition(victim.mRagdoll->getBodyId(*body));
        // The weapon's travel, not steeply up (as the clash passes it).
        JPH::Vec3 travel = Misc::Convert::toJolt<JPH::Vec3>(direction);
        travel.SetZ(travel.GetZ() * 0.3f);
        // Beaten: a shield by the game's rule unless given; a blade as the
        // clash table's broken guard (guard dropped, locked out).
        const bool isBeaten = beaten ? *beaten : shield && shieldGuardBeaten(victim, momentum);
        if (isBeaten && !shield)
            breakParryGuard(victim, RagdollCore::ClashSettings{}.mBrokenGuardLockout);
        Log(Debug::Info) << "RAGDOLL_TEST_GUARD_BLOW victim=" << victimPtr.getCellRef().getRefId()
                         << " attacker=" << attackerPtr.getCellRef().getRefId() << " shield=" << shield
                         << " beaten=" << isBeaten << " given=" << beaten.has_value() << " momentum=" << momentum
                         << " guard=" << victim.mGuardActive;
        applyGuardBlow(victim, attacker, point, travel, momentum, shield, isBeaten, blunt, mJoltStepSerial);
        return true;
    }

    float PhysicsSystem::applyBlowReaction(PassiveRagdollEntry& victim, const RagdollCore::Blow& blow)
    {
        // NET-01: the puppet's parts are kinematic and replay the remote body;
        // that body takes its reactions in its own game.
        if (isNetPuppetEntry(victim))
            return 0.0f;
        const bool canKnockDown = RagdollCore::regionCanKnockDown(blow.mRegion);
        // A physical contact is a hit like any other: its region-scaled
        // reaction impulse goes to the victim's banding so it flinches,
        // staggers or falls by where it was struck, and the kinematic root is
        // pushed a bounded few units so the reaction reads on screen. Every
        // blow, also the ones that leave a wound mark: only unmarked blows
        // shoved the body, so the two profiled blades never did, and since
        // every weapon marks (2026-10-02) no blow would have (user: "hits
        // landed should push the enemy more"). The weapon-class share
        // (HIT_PUSH) still keeps swords from throwing people.
        // OPENMW_RAGDOLL_HIT_REACT_ALL=0 = unmarked only.
        static const auto reactAll_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HIT_REACT_ALL");
            return !(text && std::atoi(text) == 0);
        });
        static const auto& reactAll = reactAll_tuned.get();
        // The struck part takes the blow's real momentum (carried mass x
        // approach speed), so a head snaps and a torso folds - the 1 kg
        // weapon body itself carried almost none of it.
        // V2 (RXN-02 M4/M5): the blow's real momentum with a modest scale,
        // the struck part's speed change capped where a body part can go
        // (a straight punch moves the head ~4 m/s): the give, the snap and
        // the reflex make it read, not a x4 shove that folds the spine.
        // OPENMW_RAGDOLL_REACTION_V2_PUSH = "scale, part speed cap u/s".
        static const auto pushV2_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> value{ 1.5f, 560.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_REACTION_V2_PUSH"))
                std::sscanf(text, "%f,%f", &value[0], &value[1]);
            // Visibility (REACTION_V2_VIS) pushes harder too.
            value[0] *= PassiveRagdollEntry::reactionVisibility();
            value[1] *= PassiveRagdollEntry::reactionVisibility();
            return value;
        });
        static const auto& pushV2 = pushV2_tuned.get();
        const auto& push = pushV2;
        const auto& masses = victim.mRagdoll->getBodyMasses();
        const bool pushable = push[0] > 0.0f && blow.mBodyIndex < masses.size();
        // STEP-01 S1: the struck part's push is the only one, x the scale.
        const auto& step01 = PassiveRagdollEntry::step01Settings();
        const float stepScale = step01.mOneShove ? std::max(0.0f, step01.mPushScale) : 1.0f;
        float bodyMass = 0.0f;
        for (std::size_t i = 0; i < masses.size(); ++i)
            if (!victim.isDetachedWeaponBody(i))
                bodyMass += masses[i];
        // The push follows the weapon's travel, but not steeply up: a rising
        // cut pushed the struck part upward (up to 1360 u/s with the play
        // visibility) and lifted the whole body off its feet (user 10-29:
        // "some hits make the enemies just bounce up"). The upward part is
        // capped at `lift` (the sine of the steepest angle, 0.25 = 14 deg) and
        // the rest goes along the ground; straight up, along the line from the
        // attacker. Down is untouched. OPENMW_RAGDOLL_HIT_LIFT (1 = off).
        static const auto hitLift_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_HIT_LIFT");
            return text ? std::clamp(static_cast<float>(std::atof(text)), 0.0f, 1.0f) : 0.25f;
        });
        JPH::Vec3 normal = blow.mDirection;
        if (const float lift = hitLift_tuned.get(); normal.GetZ() > lift)
        {
            JPH::Vec3 flat(normal.GetX(), normal.GetY(), 0.0f);
            if (flat.Length() < 0.3f)
                flat = JPH::Vec3(blow.mAttackerToVictim.GetX(), blow.mAttackerToVictim.GetY(), 0.0f);
            flat = flat.NormalizedOr(JPH::Vec3::sZero());
            if (!flat.IsNearZero())
                normal = flat * std::sqrt(1.0f - lift * lift) + JPH::Vec3(0.0f, 0.0f, lift);
        }
        // Balance V3 stage 5 (root-causes.md 2:01.4: "the part cap decides most
        // blows, so the push is fixed by where you hit, not how hard"): no part
        // cap. The struck limb passes on to the trunk the share its brace allows
        // (a held guard on a strong arm most, a loose hand little); the blow meets
        // the effective mass that gives and delivers a plastic collision's impulse
        // x the same visibility scale. A downward part is not pushed into the
        // floor: it bends the knees (the controller's knee give).
        const bool push5 = RagdollCore::balanceV3At(5) && pushable;
        RagdollCore::ImpulsePush impulse5;
        float brace5 = 0.0f;
        float transfer5 = 0.0f;
        float fistStaggerBandBoost = 1.0f;
        if (push5)
        {
            RagdollCore::ImpulseBrace brace;
            brace.mBlocked = blow.mBlocked || blow.mParried;
            brace.mGuardBeaten = blow.mGuardBeaten;
            brace.mGuarding = blow.mVictimState.mGuarding;
            brace.mAttacking = blow.mVictimState.mAttacking;
            brace.mShield = victim.shieldActive();
            brace.mArmStrength = (victim.mArmStrain.spent() ? 0.4f : 1.0f)
                * (0.6f + 0.4f * std::clamp(victim.mSwingStats.mFatigue, 0.0f, 1.0f));
            brace5 = RagdollCore::impulseBrace(blow.mRegion, brace);
            transfer5 = RagdollCore::chainTransfer(blow.mRegion, brace5);
            // OPENMW_RAGDOLL_PUSH5_KNEE = "dv u/s, slope": the whole-body knee (impulsereaction.hpp).
            static const auto push5_tuned = RagdollCore::tuned<RagdollCore::ImpulseReactionSettings>([] {
                RagdollCore::ImpulseReactionSettings settings;
                settings.mBodyKneeDv = 95.0f;
                settings.mBodyKneeSlope = 0.18f;
                if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_PUSH5_KNEE"))
                    std::sscanf(text, "%f,%f", &settings.mBodyKneeDv, &settings.mBodyKneeSlope);
                return settings;
            });
            RagdollCore::ImpulseReactionSettings push5Settings = push5_tuned.get();
            float fistPushScale = 1.0f;
            if (blow.mKind == RagdollCore::BlowKind::Fist)
            {
                const bool cleanFist = !blow.mBlocked && !blow.mParried;
                const bool limbHit = isLimbRegion(blow.mRegion);
                // Natural bare-hand impulse response: light jabs (~2.2 kg) produce
                // crisp flinches without launching foes out of sword range or
                // stunlocking committed swings, while charged Aim Wheel power punches
                // and earned counters (~3.8-4.6 kg) carry real 1-2 step stagger push.
                if (limbHit)
                {
                    fistPushScale = cleanFist ? 0.90f : 0.78f;
                    transfer5 = std::min(transfer5, 0.26f);
                }
                else
                {
                    fistPushScale = cleanFist ? 1.05f : 0.85f;
                }
            }
            impulse5 = RagdollCore::impulsePush(blow.momentum(), blow.mCarriedMass, push[0] * stepScale * fistPushScale,
                masses[blow.mBodyIndex], bodyMass, transfer5, normal, push5Settings);
            if (!impulse5.mDirection.IsNearZero())
                normal = impulse5.mDirection;
        }
        const float partCapMass = blow.mRegion == RagdollCore::AnatomicalRegion::Neck
            ? std::max(masses[blow.mBodyIndex], 4.8f)
            : masses[blow.mBodyIndex];
        const float pushed = push5 ? impulse5.mApplied
            : pushable
            ? std::max(0.0f, stepScale * std::min(push[0] * blow.momentum(), partCapMass * push[1])) : 0.0f;
        // The balance bands read the blow: priced from its damage (the
        // reaction impulse), or under V2 from what it did to the body's
        // momentum - its speed change (u/s) x K, so the bands follow the
        // physics (K 22: the stagger band at 0.8 m/s, the controller's
        // stagger tier). OPENMW_RAGDOLL_REACTION_V2_BALANCE = K (0 = damage).
        static const auto balanceK_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_REACTION_V2_BALANCE");
            return text ? std::max(0.0f, static_cast<float>(std::atof(text))) : 0.0f;
        });
        static const auto& balanceK = balanceK_tuned.get();
        // A push that throws the whole body (Blow::mBodyCarry) counts in full.
        const float carry = std::isfinite(blow.mBodyCarry) ? std::max(0.0f, blow.mBodyCarry) : 0.0f;
        const float bandImpulse = (balanceK > 0.0f && bodyMass > 0.0f
            ? (pushed / bodyMass + carry) * balanceK : blow.mReactionImpulse) * fistStaggerBandBoost;
        // A physical contact is a hit like any other: its reaction impulse
        // goes to the victim's banding so it flinches, staggers or falls by
        // where it was struck, and the kinematic root is pushed a bounded few
        // units so the reaction reads on screen. Every blow, also the ones
        // that leave a wound mark: only unmarked blows shoved the body, so
        // the two profiled blades never did, and since every weapon marks
        // (2026-10-02) no blow would have (user: "hits landed should push the
        // enemy more"). The weapon-class share (HIT_PUSH) still keeps swords
        // from throwing people. OPENMW_RAGDOLL_HIT_REACT_ALL=0 = unmarked only.
        if (!blow.mLocalizedWound || reactAll)
        {
            victim.registerBlowV2(bandImpulse, canKnockDown,
                balanceK > 0.0f && bodyMass > 0.0f ? pushed / bodyMass + carry : -1.0f);
            victim.noteKnockingBlow(blow.mDirection, canKnockDown);
            if (!blow.mBlocked)
                victim.beginDaze(blow.mRegion, blow.mReactionImpulse);
            // A receipted blow adds its limb damage on receipt.
            if (!blow.mBlocked && !blow.mReceipted)
                victim.addRegionDamage(blow.mRegion, blow.mDamage);
            victim.addKinematicRootReactionKick(blow.mAttackerToVictim, bandImpulse);
        }
        // Stage 5: a straight-down chop pushes nothing but still bends the knees.
        if (!(pushed > 0.0f) && !(push5 && impulse5.mKneeGive > 0.0f))
            return 0.0f;
        JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
        const JPH::BodyID struck = victim.mRagdoll->getBodyId(blow.mBodyIndex);
        const JPH::RVec3 centre = bodies.GetCenterOfMassPosition(struck);
        JPH::Vec3 lever(blow.mPoint - centre);
        // Hit reactions (stage 7): a longer lever on the chest and shoulders
        // turns the trunk off a blow off its centre line.
        const auto& react = PassiveRagdollEntry::hitReactSettings();
        const bool trunk = blow.mRegion == RagdollCore::AnatomicalRegion::Chest
            || blow.mRegion == RagdollCore::AnatomicalRegion::LeftClavicle
            || blow.mRegion == RagdollCore::AnatomicalRegion::RightClavicle;
        const float leverCap = trunk ? std::max(10.0f, react[1]) : 10.0f;
        if (lever.Length() > leverCap)
            lever *= leverCap / lever.Length();
        // Criterion 3: a share of a standing body's blow to the pelvis
        // (PassiveRagdollEntry::blowPelvisShare; off by default).
        const float pelvisShare = victim.blowPelvisShare(blow.mBodyIndex);
        // Stage 5: a limb, the head or the neck keeps its own share at the
        // contact; the share it passes on lands on the trunk (the chest for the
        // arms and head, the pelvis for the legs) at the trunk's side of the
        // blow, the trunk's lever. A trunk blow is all on the struck part.
        std::optional<std::size_t> trunk5;
        if (push5 && impulse5.mTransferred > 0.0f)
        {
            const auto region = blow.mRegion;
            const bool trunkRegion = region == RagdollCore::AnatomicalRegion::Chest
                || region == RagdollCore::AnatomicalRegion::Abdomen || region == RagdollCore::AnatomicalRegion::Pelvis
                || region == RagdollCore::AnatomicalRegion::LeftClavicle
                || region == RagdollCore::AnatomicalRegion::RightClavicle
                || region == RagdollCore::AnatomicalRegion::Unknown;
            const bool leg = region >= RagdollCore::AnatomicalRegion::LeftThigh
                && region <= RagdollCore::AnatomicalRegion::RightFoot;
            if (!trunkRegion)
                trunk5 = leg ? victim.mPelvisBodyIndex : victim.mTorsoBodyIndex;
            if (trunk5 && (*trunk5 == blow.mBodyIndex || *trunk5 >= victim.mRagdoll->getBodyCount()))
                trunk5.reset();
        }
        const float localPush = trunk5 ? impulse5.mLocal : pushed;
        bodies.AddImpulse(struck, normal * (localPush * (1.0f - pelvisShare)), centre + lever);
        if (pelvisShare > 0.0f)
            bodies.AddImpulse(victim.mRagdoll->getBodyId(*victim.mPelvisBodyIndex), normal * (localPush * pelvisShare));
        if (trunk5)
        {
            const JPH::BodyID trunkBody = victim.mRagdoll->getBodyId(*trunk5);
            const JPH::RVec3 trunkCentre = bodies.GetCenterOfMassPosition(trunkBody);
            JPH::Vec3 trunkLever(blow.mPoint - trunkCentre);
            const float trunkCap = std::max(10.0f, react[1]);
            if (trunkLever.Length() > trunkCap)
                trunkLever *= trunkCap / trunkLever.Length();
            // Split upper-body transferred impulse 65% chest / 35% pelvis so heavy
            // head and weapon-arm blows translate the center of mass into a clean
            // balance step instead of levering the upper torso like a plank.
            const bool splitToPelvis = victim.mPelvisBodyIndex && *trunk5 != *victim.mPelvisBodyIndex
                && *victim.mPelvisBodyIndex < victim.mRagdoll->getBodyCount();
            const float chestShare = splitToPelvis ? 0.65f : 1.0f;
            bodies.AddImpulse(trunkBody, normal * (impulse5.mTransferred * chestShare), trunkCentre + trunkLever);
            if (splitToPelvis)
                bodies.AddImpulse(victim.mRagdoll->getBodyId(*victim.mPelvisBodyIndex),
                    normal * (impulse5.mTransferred * (1.0f - chestShare)));
        }
        JPH::Vec3 carried = JPH::Vec3::sZero();
        if (carry > 0.0f)
        {
            // Along the ground from the attacker, a little up so the feet come free.
            const JPH::Vec3 flat = JPH::Vec3(blow.mAttackerToVictim.GetX(), blow.mAttackerToVictim.GetY(), 0.0f)
                                       .NormalizedOr(JPH::Vec3(normal.GetX(), normal.GetY(), 0.0f).NormalizedOr(normal));
            carried = (flat + JPH::Vec3(0.0f, 0.0f, 0.12f)).Normalized() * carry;
            for (std::size_t i = 0; i < masses.size() && i < victim.mRagdoll->getBodyCount(); ++i)
                if (!victim.isDetachedWeaponBody(i))
                    bodies.AddLinearVelocity(victim.mRagdoll->getBodyId(i),
                        carried
                            * RagdollCore::bodyCarryShare(i < victim.mBodyRegions.size()
                                    ? victim.mBodyRegions[i]
                                    : RagdollCore::AnatomicalRegion::Unknown));
        }
        {
            // V2: the reaction controller reads what the push did to the
            // body's momentum; it gives the struck chain, snaps, reflexes
            // and interrupts (the head snap, the give and the interrupt
            // below are the old path's).
            JPH::RVec3 weighted = JPH::RVec3::sZero();
            for (std::size_t i = 0; i < masses.size(); ++i)
                if (!victim.isDetachedWeaponBody(i))
                    weighted += bodies.GetCenterOfMassPosition(victim.mRagdoll->getBodyId(i)) * masses[i];
            const JPH::RVec3 com = bodyMass > 0.0f ? weighted / bodyMass : centre;
            // Stage 5: the struck part moves as its effective mass (its dv is
            // the impulse over it), and the knee give rides along.
            const auto reaction = victim.onBlowV2(blow, normal * pushed + carried * bodyMass, com, bodyMass,
                push5 ? impulse5.mEffectiveMass : masses[blow.mBodyIndex], push5 ? impulse5.mKneeGive : -1.0f);
            if (push5)
                Log(Debug::Info) << "RAGDOLL_PUSH5 actor=" << victim.getPtr().getCellRef().getRefId()
                                 << " serial=" << victim.mSerial << " blow=" << blow.mId
                                 << " part=" << RagdollCore::regionName(blow.mRegion) << " blocked=" << blow.mBlocked
                                 << " momentum=" << blow.momentum() << " m_eff=" << impulse5.mEffectiveMass
                                 << " dv=" << (bodyMass > 0.0f ? pushed / bodyMass : 0.0f)
                                 << " part_dv=" << impulse5.mImpulse / std::max(1e-3f, impulse5.mEffectiveMass)
                                 << " transfer=" << transfer5 << " brace=" << brace5 << " severity=" << reaction.mSeverity
                                 << " tier=" << RagdollCore::reactionTierName(reaction.mTier)
                                 << " vertical=" << impulse5.mDownDv << " knee=" << impulse5.mKneeGive;
            victim.rollVanillaKnockdown(blow, reaction.mTier);
            // Magic (SPELL_SPOIL): a blow that throws the body off its feet
            // spoils a cast in its wind-up (the controller reads the count).
            static const auto castSettings_tuned = RagdollCore::tuned([] { return RagdollCore::spellCastSettings(); });
            if (RagdollCore::spellCastSpoiled(reaction.mTier, reaction.mBalanceSeverity, false, castSettings_tuned.get()))
                ++victim.mCastSpoils;
            // A blow on the weapon arm knocks the weapon off line (WEAPON_KNOCK).
            const bool weaponArm = blow.mRegion == RagdollCore::AnatomicalRegion::RightHand
                || blow.mRegion == RagdollCore::AnatomicalRegion::RightForearm
                || blow.mRegion == RagdollCore::AnatomicalRegion::RightUpperArm;
            if (weaponArm && !blow.mBlocked && victim.mWeapon && victim.mWeapon->mAttached)
            {
                // Stage 5: the arm's own share knocks the weapon, not what the trunk took.
                const float knockPush = trunk5 ? impulse5.mLocal : pushed;
                const float strength = knockPush / std::max(1.0f, masses[blow.mBodyIndex] * push[1]);
                victim.knockWeapon(strength);
                if (PassiveRagdollEntry::weaponKnockSettings()[0] > 0.0f
                    && victim.mWeapon->mWeaponBody < victim.mRagdoll->getBodyCount())
                    bodies.AddImpulse(victim.mRagdoll->getBodyId(victim.mWeapon->mWeaponBody), normal * (0.5f * knockPush));
            }
        }
        // An NPC hit hard in the head covers up.
        if (react[4] > 0.0f && blow.mRegion == RagdollCore::AnatomicalRegion::Head
            && victim.getPtr() != MWMechanics::getPlayer() && blow.mApproachSpeed >= react[4] && victim.mHscActive
            && victim.mAttackStage != PassiveRagdollEntry::AttackStage::Wind
            && victim.mAttackStage != PassiveRagdollEntry::AttackStage::Cut && !victim.mGuardActive
            && !victim.mArmStrain.spent())
        {
            victim.mGuardActive = true;
            victim.mGuardStartPhysicsStep = mJoltStepSerial;
            victim.mAiGuardLowerIn = 0.6f;
            victim.mAiGuardRaiseIn = -1.0f;
            victim.mCoverTime = 0.6f;
        }
        return pushed;
    }

    void PhysicsSystem::recordKillingBlow(
        const MWWorld::Ptr& ptr, const osg::Vec3f& worldPoint, const osg::Vec3f& direction, float healthDamage)
    {
        if (!worldPoint.valid() || !direction.valid() || direction.length2() <= 1e-6f || !std::isfinite(healthDamage)
            || healthDamage <= 0.0f)
            return;
        mPendingRagdollImpacts.insert_or_assign(ptr.mRef, PendingRagdollImpact{ worldPoint, direction, healthDamage });
    }


    void PhysicsSystem::updateAutoDuel()
    {
        static const auto enabled_tuned = RagdollCore::tuned<bool>([] { return RagdollCore::tuningText("OPENMW_RAGDOLL_AUTO_DUEL") != nullptr; });
        static const auto& enabled = enabled_tuned.get();
        if (!enabled)
            return;
        // Dev harness: keep a fight running without console input. Every two
        // seconds the two nearest living powered NPCs that are not already
        // fighting each other are paired up; when one dies the next pair takes
        // over, so the range keeps producing duels to the death.
        static std::uint32_t frameCounter = 0;
        if (++frameCounter % 120 != 0)
            return;
        const MWWorld::Ptr player = MWMechanics::getPlayer();
        if (player.isEmpty())
            return;
        const osg::Vec3f playerPosition = player.getRefData().getPosition().asVec3();
        std::vector<const PassiveRagdollEntry*> fighters;
        for (const auto& [ref, entry] : mPassiveRagdolls)
        {
            const MWWorld::Ptr& ptr = entry->getPtr();
            if (!entry->mPowered || ptr.isEmpty() || ptr == player || !ptr.getClass().isActor()
                || ptr.getClass().getCreatureStats(ptr).isDead())
                continue;
            const float distance = (ptr.getRefData().getPosition().asVec3() - playerPosition).length();
            if (distance > 3000.0f)
                continue;
            fighters.push_back(entry.get());
        }
        if (fighters.size() < 2)
            return;
        std::sort(fighters.begin(), fighters.end(),
            [&](const PassiveRagdollEntry* left, const PassiveRagdollEntry* right) {
                return (left->getPtr().getRefData().getPosition().asVec3() - playerPosition).length2()
                    < (right->getPtr().getRefData().getPosition().asVec3() - playerPosition).length2();
            });
        const MWWorld::Ptr first = fighters[0]->getPtr();
        const MWWorld::Ptr second = fighters[1]->getPtr();
        const MWMechanics::CreatureStats& firstStats = first.getClass().getCreatureStats(first);
        const MWMechanics::CreatureStats& secondStats = second.getClass().getCreatureStats(second);
        // Harness puppets disable their own AI; a duel needs it back or the
        // combat package is added and then never acted on.
        const auto enableAi = [](const MWWorld::Ptr& ptr) {
            if (auto* controls = MWBase::Environment::get().getLuaManager()->getActorControls(ptr))
            {
                controls->mDisableAI = false;
                controls->mChanged = true;
            }
        };
        enableAi(first);
        enableAi(second);
        const bool firstInCombat = firstStats.getAiSequence().isInCombat(second);
        const bool secondInCombat = secondStats.getAiSequence().isInCombat(first);
        if (!firstInCombat)
            MWBase::Environment::get().getMechanicsManager()->startCombat(first, second, nullptr);
        if (!secondInCombat)
            MWBase::Environment::get().getMechanicsManager()->startCombat(second, first, nullptr);
        if (RagdollCore::tuningText("OPENMW_RAGDOLL_DUEL_TRACE") != nullptr)
        {
            static unsigned duelTraceRows = 0;
            if (duelTraceRows < 200)
            {
                ++duelTraceRows;
                Log(Debug::Info) << "RAGDOLL_AUTO_DUEL first=" << first.getCellRef().getRefId()
                    << " second=" << second.getCellRef().getRefId()
                    << " alreadyFighting=" << (firstInCombat && secondInCombat);
            }
        }
    }

    void PhysicsSystem::updatePlayerStrikeAim(PassiveRagdollEntry& entry)
    {
        entry.mPlayerStrikeAimPoint.reset();
        static const auto aimAssistEnabled_tuned = RagdollCore::tuned<bool>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_PLAYER_AIM_ASSIST");
            return !(text && std::atoi(text) == 0);
        });
        static const auto& aimAssistEnabled = aimAssistEnabled_tuned.get();
        // Both strike routes need the point: the physical drag while it is
        // held, and the native quick/charged attack from wind-up to return.
        const bool nativeAttack
            = entry.mAnimationAttack.mPhase != MWMechanics::RagdollAttackPhase::Idle;
        const bool dragStrike = entry.mSwingInputActive && entry.mSwingInput.mHeld;
        if (!aimAssistEnabled || (!dragStrike && !nativeAttack)
            || !entry.mCurrentPhysicsPoseCaptured || entry.mAiStrikeActive)
        {
            entry.mPlayerStrikeAimDepth.reset();
            return;
        }
        const auto& arm = entry.mSwingArmIsRight ? entry.mRightArm : entry.mLeftArm;
        if (!arm)
            return;
        const auto shoulder = entry.mRagdoll->getWorldBodyPosition(entry.mCurrentPhysicsPose, arm->mShoulder);
        const auto geometry = entry.mRagdoll->getHingeLegGeometry(arm->mShoulder, arm->mElbow, arm->mHand);
        const auto reach = geometry ? RagdollCore::hingeChainReachRange(*geometry) : std::nullopt;
        const auto worldUnit = entry.mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
        if (!shoulder || !reach || !worldUnit)
            return;
        float strikeRange = reach->second * worldUnit->Length();
        if (entry.mWeapon && entry.mWeapon->mAttached)
            strikeRange += std::max(0.0f, entry.mWeapon->tipDistanceFromHand());
        // Engage a little before the blow can land, so closing in on an
        // opponent already turns the stroke toward it.
        const float assistRange = strikeRange + 40.0f;
        // How far from the crosshair ray a body part may be and still be
        // what the player is looking at, and the cone the fallback accepts.
        constexpr float rayTolerance = 16.0f;
        constexpr float fallbackConeCosine = 0.80f;
        // The facing is where the player is looking now. A native attack does
        // not run the drag path that normally refreshes mSwingForward, so the
        // camera ray is the live source; the stored forward is the fallback.
        JPH::Vec3 facing = entry.mSwingForward;
        {
            JPH::Vec3 flat = entry.mSwingAimRayDirection;
            flat.SetZ(0.0f);
            if (flat.LengthSq() > 1e-6f)
                facing = flat.Normalized();
        }

        std::optional<JPH::RVec3> rayChoice;
        std::string_view rayRegion = "none";
        float rayScore = rayTolerance;
        std::optional<JPH::RVec3> coneChoice;
        float coneScore = fallbackConeCosine;
        const auto consider = [&](JPH::RVec3Arg point, bool torso, std::string_view region) {
            const JPH::Vec3 offset(point - *shoulder);
            const float distance = offset.Length();
            if (distance < 1e-3f || distance > assistRange || offset.Dot(facing) < 0.35f * distance)
                return;
            if (entry.mSwingAimRayOrigin)
            {
                const JPH::Vec3 fromEye(point - *entry.mSwingAimRayOrigin);
                const float along = fromEye.Dot(entry.mSwingAimRayDirection);
                if (along > 0.0f)
                {
                    const float miss = (fromEye - entry.mSwingAimRayDirection * along).Length();
                    if (miss < rayScore)
                    {
                        rayScore = miss;
                        rayChoice = point;
                        rayRegion = region;
                    }
                }
            }
            if (torso)
            {
                JPH::Vec3 flat(offset.GetX(), offset.GetY(), 0.0f);
                const float flatLength = flat.Length();
                const float cosine = flatLength > 1e-3f ? flat.Dot(facing) / flatLength : 0.0f;
                if (cosine > coneScore)
                {
                    coneScore = cosine;
                    coneChoice = point;
                }
            }
        };

        const MWWorld::Ptr self = entry.getPtr();
        for (const auto& [_, other] : mPassiveRagdolls)
        {
            if (other.get() == &entry || !other->mCurrentPhysicsPoseCaptured)
                continue;
            const MWWorld::Ptr actor = other->getPtr();
            if (actor.isEmpty() || !actor.getClass().isActor()
                || actor.getClass().getCreatureStats(actor).isDead())
                continue;
            const std::size_t bodies = std::min(other->mRagdoll->getBodyCount(), other->mBodyRegions.size());
            for (std::size_t body = 0; body < bodies; ++body)
            {
                if (other->mBodyRegions[body] == RagdollCore::AnatomicalRegion::Unknown)
                    continue;
                if (const auto position = other->mRagdoll->getWorldBodyPosition(other->mCurrentPhysicsPose, body))
                    consider(*position, other->mTorsoBodyIndex && body == *other->mTorsoBodyIndex,
                        RagdollCore::regionName(other->mBodyRegions[body]));
            }
        }
        // Actors without a physical body: aim at the middle of the capsule.
        for (const auto& [ref, actor] : mActors)
        {
            if (!actor || mPassiveRagdolls.contains(ref))
                continue;
            const MWWorld::Ptr ptr = actor->getPtr();
            if (ptr.isEmpty() || ptr == self || !ptr.getClass().isActor()
                || ptr.getClass().getCreatureStats(ptr).isDead())
                continue;
            consider(Misc::Convert::toJolt<JPH::RVec3>(actor->getCollisionObjectPosition()), true, "capsule");
        }
        entry.mPlayerStrikeAimPoint = rayChoice;
        if (entry.mWeapon && entry.mWeapon->mAttached && entry.mSwingAimRayOrigin)
        {
            // Acquire depth once per gesture, not a new limb centre each
            // physics step. Moving arms crossing a stationary crosshair used
            // to displace the target by 10-20 units in a single step. Keep the
            // point on the actual eye ray; camera movement still aims it.
            if (!entry.mPlayerStrikeAimDepth)
            {
                const JPH::Vec3 fromEye((rayChoice ? *rayChoice : *shoulder)
                    - *entry.mSwingAimRayOrigin);
                entry.mPlayerStrikeAimDepth = std::max(1.0f,
                    fromEye.Dot(entry.mSwingAimRayDirection) + (rayChoice ? 0.0f : strikeRange));
            }
            entry.mPlayerStrikeAimPoint = *entry.mSwingAimRayOrigin
                + entry.mSwingAimRayDirection * *entry.mPlayerStrikeAimDepth;
        }
        if (!entry.mSwingAimRayOrigin)
            entry.mPlayerStrikeAimPoint = coneChoice;
        else if (!entry.mPlayerStrikeAimPoint && nativeAttack)
        {
            // A quick attack also follows the crosshair in empty space. The
            // old no-target path fell back to the clip's low fixed arc, while
            // the broad torso cone could redirect a deliberate near miss.
            // Place an aim point one strike reach beyond this shoulder's
            // projection onto the actual eye ray; IK still limits the hand.
            const JPH::Vec3 fromEye(*shoulder - *entry.mSwingAimRayOrigin);
            const float distance = std::max(1.0f, fromEye.Dot(entry.mSwingAimRayDirection) + strikeRange);
            entry.mPlayerStrikeAimPoint = *entry.mSwingAimRayOrigin + entry.mSwingAimRayDirection * distance;
        }
        if (RagdollCore::tuningText("OPENMW_RAGDOLL_ARM_TOOL_CAPTURE") && entry.mPlayerStrikeAimPoint)
        {
            static unsigned aimRows = 0;
            if (aimRows++ < 256)
            {
                const auto vector = [](auto point) {
                    std::ostringstream text;
                    text << std::setprecision(9) << point.GetX() << ',' << point.GetY() << ',' << point.GetZ();
                    return text.str();
                };
                Log(Debug::Info) << "ARM_AIM_TARGET step=" << entry.mCurrentContactPhysicsStep
                    << " phase=" << static_cast<unsigned>(entry.mAnimationAttack.mPhase)
                    << " identity=" << entry.mSwingIdentity << " held=" << entry.mSwingInput.mHeld
                    << " region=" << rayRegion << " point=" << vector(*entry.mPlayerStrikeAimPoint)
                    << " shoulder=" << vector(*shoulder) << " ray=" << vector(entry.mSwingAimRayDirection);
            }
        }
    }

    void PhysicsSystem::updateAiGuard(PassiveRagdollEntry& entry, const MWWorld::Ptr& actor)
    {
        static const auto scale_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_AI_GUARD");
            return text ? static_cast<float>(std::atof(text)) : 1.0f;
        });
        static const auto& scale = scale_tuned.get();
        if (scale <= 0.0f)
            return;
        const MWMechanics::CreatureStats& stats = actor.getClass().getCreatureStats(actor);
        const bool hasMeleeWeapon = ((entry.mWeapon && entry.mWeapon->mAttached) || entry.mShield
            || entry.isHandToHandDrawn())
            && !entry.rangedWeaponDrawn();
        const float threatRank = entry.aiThreatRank();
        const float threatApex = entry.aiThreatApex();
        const bool wheelAttacking = entry.mHscActive
            && (entry.mAttackStage == PassiveRagdollEntry::AttackStage::Wind
                || entry.mAttackStage == PassiveRagdollEntry::AttackStage::Cut);
        const bool able = hasMeleeWeapon
            && entry.mCurrentPhysicsPoseCaptured
            && stats.getDrawState() == MWMechanics::DrawState::Weapon && !stats.getAttackingOrSpell()
            && entry.mAnimationAttack.mPhase == MWMechanics::RagdollAttackPhase::Idle && entry.mControllerOutput
            && RagdollCore::isDrivenControllerMode(entry.mControllerOutput->mMode)
            && !entry.mAiStrikePending
            && !(threatRank > 0.0f && wheelAttacking);
        // AI-02 item 6: the guard's zone from the incoming blade (duelread.hpp),
        // read when the guard is decided and, by a skilled defender, again as
        // it rises (a feint fools the rest). Error by guard skill (Block,
        // Agility, Luck, fatigue). OPENMW_RAGDOLL_AI_READ = "error deg at
        // guard skill 0, at 1, re-read above skill" (unset = off: the middle).
        static const auto read_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
            // Unset or "0" = off; missing fields take the start values (review 10-08).
            std::array<float, 3> value{ -1.0f, 10.0f, 0.6f };
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_AI_READ");
            if (text && std::string_view(text) != "0")
            {
                value[0] = 50.0f;
                std::sscanf(text, "%f,%f,%f", &value[0], &value[1], &value[2]);
            }
            return value;
        });
        static const auto& read = read_tuned.get();
        const auto guardSkill = [&] {
            const bool unarmedActor = !entry.mWeapon || !entry.mWeapon->mAttached;
            float baseSkill = actor.getClass().getSkill(
                actor, unarmedActor ? ESM::Skill::HandToHand : ESM::Skill::Block);
            if (threatRank > 0.0f && !unarmedActor && !entry.mShield && actor.getClass().hasInventoryStore(actor))
                baseSkill = std::max(baseSkill, 0.5f * (baseSkill + entry.strikerSkill()));
            const float agility = stats.getAttribute(ESM::Attribute::Agility).getModified();
            const float luck = stats.getAttribute(ESM::Attribute::Luck).getModified();
            const float stanceBias
                = unarmedActor ? RagdollCore::unarmedStanceProfile(entry.unarmedStance()).mGuardBias : 1.0f;
            return std::clamp(
                (baseSkill + agility / 5.0f + luck / 10.0f) * stats.getFatigueTerm() * stanceBias / 100.0f, 0.0f, 1.0f);
        };
        const auto threatGuardFor = [&](float baseChance, float lineHits) {
            RagdollCore::ThreatGuardInput gi;
            gi.mRank = threatRank;
            gi.mApex = threatApex;
            gi.mBaseChance = baseChance;
            gi.mLineHits = lineHits;
            gi.mHasShield = entry.shieldActive();
            gi.mBlockSkill = actor.getClass().getSkill(actor, ESM::Skill::Block);
            gi.mWeaponSkill = entry.aiCombatSkill();
            return RagdollCore::threatGuardAdjust(gi);
        };
        // Returns the incoming blade's (or punching fist's) arrival (s, -1 = not read or slow).
        const auto readZone = [&](const PassiveRagdollEntry& attacker, std::uint64_t hash, const char* when,
                                  float errorScale = 1.0f) -> float {
            if (!(read[0] >= 0.0f) || !entry.mTorsoBodyIndex || !attacker.mCurrentPhysicsPoseCaptured
                || !attacker.mRagdoll)
                return -1.0f;
            std::optional<std::size_t> strikeBody;
            if (attacker.mWeapon && attacker.mWeapon->mAttached)
                strikeBody = attacker.mWeapon->mWeaponBody;
            else if (attacker.fistHandAttacking(0) && attacker.mLeftArm)
                strikeBody = attacker.mLeftArm->mHand;
            else if (attacker.fistHandAttacking(1) && attacker.mRightArm)
                strikeBody = attacker.mRightArm->mHand;
            else if (attacker.mRightArm)
                strikeBody = attacker.mRightArm->mHand;
            if (!strikeBody || *strikeBody >= attacker.mRagdoll->getBodyCount())
                return -1.0f;
            const auto chest = entry.mRagdoll->getWorldBodyPosition(entry.mCurrentPhysicsPose, *entry.mTorsoBodyIndex);
            const auto blade = attacker.mRagdoll->getWorldBodyPosition(attacker.mCurrentPhysicsPose, *strikeBody);
            if (!chest || !blade)
                return -1.0f;
            const float yaw = actor.getRefData().getPosition().rot[2];
            const JPH::Vec3 forward(std::sin(yaw), std::cos(yaw), 0.0f), right(std::cos(yaw), -std::sin(yaw), 0.0f);
            const JPH::Vec3 at(*blade - *chest);
            const JPH::Vec3& v = attacker.mDuelBladeVelocity;
            const float skill = guardSkill();
            RagdollCore::GuardReadInput in;
            in.mX = at.Dot(right);
            in.mY = at.Dot(forward);
            in.mZ = at.GetZ();
            in.mVX = v.Dot(right);
            in.mVY = v.Dot(forward);
            in.mVZ = v.GetZ();
            in.mErrorDegrees = (read[0] + (read[1] - read[0]) * skill) * errorScale;
            in.mDraw = static_cast<float>((hash >> 23) % 2001) / 1000.0f - 1.0f;
            float arrival = -1.0f;
            const RagdollCore::GuardRead zone = RagdollCore::readGuardZone(in);
            // The arrival from the tip and its true velocity (rotation
            // included), not the weapon body's centre (review 10-08).
            if (attacker.mDuelTipPoint)
            {
                const JPH::Vec3 tipAt(*attacker.mDuelTipPoint - *chest);
                const JPH::Vec3& tv = attacker.mDuelTipVelocity;
                RagdollCore::GuardReadInput tipIn;
                tipIn.mX = tipAt.Dot(right);
                tipIn.mY = tipAt.Dot(forward);
                tipIn.mZ = tipAt.GetZ();
                tipIn.mVX = tv.Dot(right);
                tipIn.mVY = tv.Dot(forward);
                tipIn.mVZ = tv.GetZ();
                RagdollCore::readGuardZone(tipIn, &arrival);
            }
            constexpr float counts = 400.0f;
            switch (zone)
            {
                case RagdollCore::GuardRead::High: entry.moveGuardZone(0.0f, counts, true); break;
                case RagdollCore::GuardRead::Low: entry.moveGuardZone(0.0f, -counts, true); break;
                case RagdollCore::GuardRead::Left: entry.moveGuardZone(-counts, 0.0f, true); break;
                case RagdollCore::GuardRead::Right: entry.moveGuardZone(counts, 0.0f, true); break;
                default: entry.moveGuardZone(0.0f, 0.0f, true); break;
            }
            static const auto trace_tuned = RagdollCore::tuned<bool>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_AI_TRACE");
                return text && std::string_view(text) != "0";
            });
            static const auto& trace = trace_tuned.get();
            if (trace)
                Log(Debug::Info) << "RAGDOLL_AI2 actor=" << actor.getCellRef().getRefId() << " what=read when=" << when
                                 << " zone=" << RagdollCore::guardReadName(zone)
                                 << " line=" << (attacker.mHscActive ? osg::RadiansToDegrees(attacker.mAttackAngle) : -1.0f)
                                 << " blade=" << in.mX << "," << in.mY << "," << in.mZ << " speed=" << v.Length()
                                 << " skill=" << skill << " err=" << in.mErrorDegrees * in.mDraw;
            return arrival;
        };
        // OPENMW_RAGDOLL_AI_PARRY = "guard skill above, lead s" (unset = off).
        static const auto parry_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> value{ 2.0f, 0.06f };
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_AI_PARRY");
            if (text && std::string_view(text) != "0")
            {
                value[0] = 0.6f;
                std::sscanf(text, "%f,%f", &value[0], &value[1]);
            }
            return value;
        });
        static const auto& parry = parry_tuned.get();
        entry.mAiGuardCooldown = std::max(0.0f, entry.mAiGuardCooldown - mPhysicsDt);
        const float guardCooldown = threatRank > 0.0f ? threatGuardFor(0.0f, 0.0f).mCooldown : 0.38f;
        const auto lower = [&] {
            if (entry.mGuardActive)
                entry.mAiGuardCooldown = std::max(entry.mAiGuardCooldown, guardCooldown);
            entry.mGuardActive = false;
            entry.mAiParryWait = nullptr;
            entry.mAiGuardRaiseIn = entry.mAiGuardLowerIn = -1.0f;
            if (read[0] >= 0.0f)
                entry.moveGuardZone(0.0f, 0.0f, true);
        };
        if (!able)
        {
            entry.mAiGuardHoldFor = 0.0f;
            entry.mAiParryWait = nullptr;
            if (entry.mAiGuardRaiseIn >= 0.0f || entry.mAiGuardLowerIn >= 0.0f)
                lower();
            return;
        }
        // The nearest combat target that is swinging at us.
        std::vector<MWWorld::Ptr> targets;
        stats.getAiSequence().getCombatTargets(targets);
        const osg::Vec3f self = actor.getRefData().getPosition().asVec3();
        const PassiveRagdollEntry* threat = nullptr;
        osg::Vec3f toThreat;
        for (const MWWorld::Ptr& target : targets)
        {
            const auto found = target.isEmpty() ? mPassiveRagdolls.end() : mPassiveRagdolls.find(target.mRef);
            if (found == mPassiveRagdolls.end())
                continue;
            const PassiveRagdollEntry& other = *found->second;
            bool swinging = other.mSwing.mSwinging
                || other.mAnimationAttack.mPhase != MWMechanics::RagdollAttackPhase::Idle
                || other.anyFistAttacking();
            // A steady NPC (OPENMW_RAGDOLL_NPC_STEADY) guards against a real
            // attack on the wheel - past half its wind-up, or its cut - not a
            // held button: holding the mouse in the guard raised the NPC's
            // block again and again (build 61 bookmarks 9-10).
            static const auto steadyGuard_tuned = RagdollCore::tuned<bool>([] {
                const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_NPC_STEADY");
                return text && std::atof(text) > 0.0;
            });
            static const auto& steadyGuard = steadyGuard_tuned.get();
            if (steadyGuard && other.mHscActive)
            {
                float windNotice = 0.5f;
                if (threatRank > 0.0f)
                {
                    const int line = static_cast<int>(std::lround(other.mAttackAngle / (osg::PIf * 0.25f))) & 7;
                    windNotice = threatGuardFor(0.0f, entry.mAiLineHits[static_cast<std::size_t>(line)]).mWindNotice;
                }
                swinging = other.mAttackStage == PassiveRagdollEntry::AttackStage::Cut
                    || (other.mAttackStage == PassiveRagdollEntry::AttackStage::Wind && other.mAttackWind >= windNotice)
                    || other.anyFistAttacking();
            }
            const osg::Vec3f offset = target.getRefData().getPosition().asVec3() - self;
            float threatRadius = 170.0f;
            if (threatRank > 0.0f)
            {
                const float otherTip
                    = (other.mWeapon && other.mWeapon->mAttached) ? other.mWeapon->tipDistanceFromHand() : 28.0f;
                threatRadius = std::clamp(otherTip + 62.0f, 108.0f, 170.0f);
            }
            if (swinging && offset.length() < threatRadius)
            {
                threat = &other;
                toThreat = offset;
                break;
            }
        }
        // Learning (user 10-05, build 57: "after repeated hits of one kind,
        // guard that side, block or dodge"; play 10-05/06: 15 guarded of 1227
        // contacts at the duelists' low Block): each blow taken lately adds
        // `hit` to the chance, each lately taken on the incoming swing's wheel
        // line `line` more, up to `cap`; the memory halves every `half` s.
        // OPENMW_RAGDOLL_AI_GUARD_LEARN = "hit, line, cap, half" (0 = off).
        static const auto learn_tuned = RagdollCore::tuned<std::array<float, 4>>([] {
            std::array<float, 4> value{ 0.12f, 0.2f, 0.85f, 6.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_AI_GUARD_LEARN"))
                std::sscanf(text, "%f,%f,%f,%f", &value[0], &value[1], &value[2], &value[3]);
            return value;
        });
        static const auto& learn = learn_tuned.get();
        {
            const float keep = learn[3] > 0.0f ? std::exp2(-mPhysicsDt / learn[3]) : 0.0f;
            entry.mAiHitsTaken *= keep;
            for (float& value : entry.mAiLineHits)
                value *= keep;
        }
        if (threat && (threat != entry.mAiGuardDecidedAttacker || threat->mSwingIdentity != entry.mAiGuardDecidedSwing))
        {
            // Decide once per enemy swing: chance from Block (or HandToHand * stance guard bias when unarmed).
            entry.mAiGuardDecidedAttacker = threat;
            entry.mAiGuardDecidedSwing = threat->mSwingIdentity;
            const bool unarmedActor = !entry.mWeapon || !entry.mWeapon->mAttached;
            const float skill = unarmedActor
                ? actor.getClass().getSkill(actor, ESM::Skill::HandToHand)
                    * RagdollCore::unarmedStanceProfile(entry.unarmedStance()).mGuardBias
                : actor.getClass().getSkill(actor, ESM::Skill::Block);
            float learned = learn[0] * entry.mAiHitsTaken;
            float lineHits = 0.0f;
            if (threat->mHscActive)
            {
                const int line = static_cast<int>(std::lround(threat->mAttackAngle / (osg::PIf * 0.25f))) & 7;
                lineHits = entry.mAiLineHits[static_cast<std::size_t>(line)];
                learned += learn[1] * lineHits;
            }
            const float baseChance = std::max(std::clamp(scale * skill / 100.0f, 0.0f, 0.9f),
                std::min(learn[2], scale * skill / 100.0f + learned));
            const RagdollCore::ThreatGuardAdjust guardAdj = threatGuardFor(baseChance, lineHits);
            const float chance = threatRank > 0.0f ? guardAdj.mChance : baseChance;
            if (RagdollCore::tuningText("OPENMW_RAGDOLL_AI_GUARD_TRACE"))
                Log(Debug::Info) << "RAGDOLL_AI_GUARD actor=" << actor.getCellRef().getRefId() << " chance=" << chance
                                 << " learned=" << learned << " hits=" << entry.mAiHitsTaken;
            const std::uint64_t hash = (entry.mSerial * 0x9E3779B97F4A7C15ull) ^ (threat->mSwingIdentity * 0xBF58476D1CE4E5B9ull);
            const float roll = static_cast<float>((hash >> 11) % 10000) / 10000.0f;
            if (roll < chance && !entry.mGuardActive)
            {
                const bool skilledParry = parry[0] <= 1.0f && guardSkill() > parry[0];
                if (skilledParry || entry.mAiGuardCooldown <= 0.0f)
                {
                    entry.mAiGuardRaiseIn = threatRank > 0.0f ? guardAdj.mRaiseDelay : 0.12f;
                    readZone(*threat, hash, "decide", guardAdj.mReadErrorScale);
                    // AI-02 timed parry: a skilled guard holds its raise back from
                    // the wind-up to the cut and rises just before the blade
                    // arrives (the active parry window is 9 steps), so its block
                    // can knock the blow away and open a riposte. Raised 0.12 s
                    // after the read, NPC guards never made one (RIPOSTE-01: 0
                    // knockaways; deciding in the wind-up the blade has no arrival
                    // yet, so the first version never fired).
                    if (skilledParry)
                    {
                        entry.mAiGuardRaiseIn = -1.0f;
                        entry.mAiParryWait = threat;
                        entry.mAiParryWaitLeft = 1.2f;
                    }
                }
            }
        }
        // The timed parry's wait (AI_PARRY): the cut starts (or the blade
        // flies) -> rise at its arrival less the lead; the swing gone or the
        // wait over -> rise now.
        if (entry.mAiParryWait)
        {
            entry.mAiParryWaitLeft -= mPhysicsDt;
            const PassiveRagdollEntry* attacker = entry.mAiParryWait;
            if (threat != attacker)
                entry.mAiParryWait = nullptr; // the swing is gone: nothing to meet (review 10-08)
            else if (entry.mAiParryWaitLeft <= 0.0f)
            {
                entry.mAiParryWait = nullptr;
                if (!entry.mGuardActive)
                    entry.mAiGuardRaiseIn = 0.0f;
            }
            else if ((attacker->mHscActive && attacker->mAttackStage == PassiveRagdollEntry::AttackStage::Cut)
                || attacker->mDuelTipSpeed > 300.0f)
            {
                // Read each step until the tip gives an arrival, then rise
                // that long less the lead (or at once if it is closer).
                const float arrival
                    = readZone(*attacker, entry.mAiGuardDecidedSwing * 0x94D049BB133111EBull, "parry");
                if (arrival > 0.0f || entry.mAiParryWaitLeft < 0.3f)
                {
                    entry.mAiParryWait = nullptr;
                    entry.mAiGuardRaiseIn = arrival > 0.0f ? std::max(0.0f, arrival - parry[1]) : 0.0f;
                    if (RagdollCore::tuningText("OPENMW_RAGDOLL_AI_TRACE"))
                        Log(Debug::Info) << "RAGDOLL_AI2 actor=" << actor.getCellRef().getRefId()
                                         << " what=parry arrival=" << arrival << " raise=" << entry.mAiGuardRaiseIn;
                }
            }
        }
        // The AI's own hold (a backpedal from a charge): up, and kept up - but
        // never into its own attack on the wheel (review 10-08).
        if (entry.mHscActive && entry.mAttackStage != PassiveRagdollEntry::AttackStage::Guard)
            entry.mAiGuardHoldFor = 0.0f;
        if (entry.mAiGuardHoldFor > 0.0f)
        {
            entry.mAiGuardHoldFor -= mPhysicsDt;
            if (!entry.mGuardActive && entry.mAiGuardRaiseIn < 0.0f && entry.mAiGuardCooldown <= 0.0f)
                entry.mAiGuardRaiseIn = 0.12f;
            else if (entry.mGuardActive)
                entry.mAiGuardLowerIn = std::max(entry.mAiGuardLowerIn, 0.3f);
        }
        if (entry.mAiGuardRaiseIn >= 0.0f)
        {
            entry.mAiGuardRaiseIn -= mPhysicsDt;
            if (entry.mAiGuardRaiseIn < 0.0f && entry.mClashLockout <= 0.0f && !entry.mArmStrain.spent())
            {
                if (threat && read[0] >= 0.0f && guardSkill() > read[2])
                    readZone(*threat, entry.mAiGuardDecidedSwing * 0x94D049BB133111EBull, "raise");
                JPH::Vec3 forward(toThreat.x(), toThreat.y(), 0.0f);
                if (!threat || forward.LengthSq() <= 1e-6f)
                    forward = JPH::Vec3(std::sin(actor.getRefData().getPosition().rot[2]),
                        std::cos(actor.getRefData().getPosition().rot[2]), 0.0f);
                entry.mGuardForward = forward.Normalized();
                entry.mGuardStartPhysicsStep = mJoltStepSerial;
                entry.mGuardActive = true;
                entry.mAiGuardLowerIn = 0.6f;
            }
        }
        else if (entry.mAiGuardLowerIn >= 0.0f)
        {
            if (threatRank > 0.0f && entry.mGuardActive && entry.mAiSinceParryWon < 0.25f)
                entry.mAiGuardLowerIn = std::min(entry.mAiGuardLowerIn, 0.06f);
            else if (threatRank > 0.0f && entry.mGuardActive && !threat && entry.mAiGuardHoldFor <= 0.0f)
                entry.mAiGuardLowerIn = std::min(entry.mAiGuardLowerIn, 0.12f - 0.06f * threatRank);
            entry.mAiGuardLowerIn -= mPhysicsDt;
            if (entry.mAiGuardLowerIn < 0.0f)
                lower();
        }
    }

    // Active guard (alpha 0.4 item 6): a guarding body on the tip controller
    // turns its blade toward the nearest armed opponent's weapon, so the
    // guard meets the blow instead of holding one fixed high block (GUARD-01:
    // about 2 of 7 claymore strikes met the fixed guard).
    void PhysicsSystem::updateGuardThreats()
    {
        for (auto& [ref, entryPtr] : mPassiveRagdolls)
        {
            PassiveRagdollEntry& entry = *entryPtr;
            entry.mGuardThreat.reset();
            entry.mGuardStrike.reset();
            entry.mGuardStrikeStage = -1;
            entry.mGuardStrikeAi = false;
            // An NPC's block holds the line it was raised against (C3,
            // OPENMW_RAGDOLL_FEINT): a feint draws it, the real cut comes past.
            const bool latching = PassiveRagdollEntry::feintSettings()[0] > 0.0f && entry.mHscActive
                && entry.getPtr() != MWMechanics::getPlayer();
            if (!entry.mGuardActive || !latching)
                entry.mGuardThreatLatch.reset();
            if (latching && entry.mGuardActive && entry.mGuardThreatLatch)
            {
                entry.mGuardThreat = entry.mGuardThreatLatch;
                continue;
            }
            // The incoming blade (or bare-handed fist), for the attack path's
            // block and bare-hand palm-parry for both player and unarmed NPCs.
            if (!entry.mHscActive || !entry.mGuardActive || !entry.mPowered
                || !entry.mCurrentPhysicsPoseCaptured || !entry.mTorsoBodyIndex)
                continue;
            const auto chest = entry.mRagdoll->getWorldBodyPosition(entry.mCurrentPhysicsPose, *entry.mTorsoBodyIndex);
            if (!chest)
                continue;
            float best = 250.0f;
            const PassiveRagdollEntry* nearest = nullptr;
            std::optional<std::size_t> nearestFistBody;
            for (auto& [otherRef, otherPtr] : mPassiveRagdolls)
            {
                const PassiveRagdollEntry& other = *otherPtr;
                if (&other == &entry || !other.mPowered || !other.mCurrentPhysicsPoseCaptured)
                    continue;
                if (other.mWeapon && other.mWeapon->mAttached)
                {
                    const auto blade = other.mRagdoll->getWorldBodyPosition(other.mCurrentPhysicsPose, other.mWeapon->mWeaponBody);
                    if (!blade)
                        continue;
                    const float distance = static_cast<float>(JPH::Vec3(*blade - *chest).Length());
                    if (distance < best)
                    {
                        best = distance;
                        entry.mGuardThreat = *blade;
                        nearest = &other;
                        nearestFistBody.reset();
                    }
                }
                else if (other.anyFistAttacking())
                {
                    // Pick whichever punching fist is closer to the defender's chest.
                    for (std::size_t side = 0; side < 2; ++side)
                    {
                        if (!other.fistHandAttacking(side))
                            continue;
                        const auto& arm = side == 0 ? other.mLeftArm : other.mRightArm;
                        if (!arm || arm->mHand >= other.mRagdoll->getBodyCount())
                            continue;
                        const auto fistPos = other.mRagdoll->getWorldBodyPosition(other.mCurrentPhysicsPose, arm->mHand);
                        if (!fistPos)
                            continue;
                        const float distance = static_cast<float>(JPH::Vec3(*fistPos - *chest).Length());
                        if (distance < best)
                        {
                            best = distance;
                            entry.mGuardThreat = *fistPos;
                            nearest = &other;
                            nearestFistBody = arm->mHand;
                        }
                    }
                }
            }
            // K2_PARRY_STEER & unified bare-hand palm-parry: track the incoming
            // weapon's striking point OR punching fist (for both player and
            // bare-handed guarding NPCs!).
            const bool wantsStrikeTrack = entry.getPtr() == MWMechanics::getPlayer() || entry.bareFistPlannerActive();
            if (nearest && wantsStrikeTrack)
            {
                JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
                if (nearestFistBody && *nearestFistBody < nearest->mRagdoll->getBodyCount())
                {
                    const JPH::BodyID fistId = nearest->mRagdoll->getBodyId(*nearestFistBody);
                    const JPH::RVec3 strike = bodies.GetCenterOfMassPosition(fistId);
                    const JPH::Vec3 velocity = bodies.GetLinearVelocity(fistId);
                    if (!strike.IsNaN() && !velocity.IsNaN())
                    {
                        entry.mGuardStrike = strike;
                        entry.mGuardStrikeVelocity = velocity;
                        // Setting mGuardStrikeHand == mGuardStrike signals a fist threat to PalmParry.
                        entry.mGuardStrikeHand = strike;
                        entry.mGuardStrikeStage = static_cast<int>(nearest->mAttackStage);
                        entry.mGuardStrikeAi = nearest->mAiStrikeActive || nearest->anyFistAttacking();
                    }
                }
                else if (nearest->mWeapon && nearest->mWeapon->mAttached
                    && nearest->mWeapon->mHandBody < nearest->mRagdoll->getBodyCount()
                    && nearest->mWeapon->mWeaponBody < nearest->mRagdoll->getBodyCount())
                {
                    const JPH::BodyID hand = nearest->mRagdoll->getBodyId(nearest->mWeapon->mHandBody);
                    const JPH::BodyID weapon = nearest->mRagdoll->getBodyId(nearest->mWeapon->mWeaponBody);
                    const JPH::Vec3 blade
                        = (bodies.GetRotation(hand) * nearest->mWeapon->mBladeAxis).NormalizedOr(JPH::Vec3::sAxisY());
                    const JPH::RVec3 strike = bodies.GetCenterOfMassPosition(hand)
                        + JPH::RVec3(blade * (0.7f * std::max(10.0f, nearest->mWeapon->tipDistanceFromHand())));
                    const JPH::Vec3 velocity = bodies.GetPointVelocity(weapon, strike);
                    if (!strike.IsNaN() && !velocity.IsNaN())
                    {
                        entry.mGuardStrike = strike;
                        entry.mGuardStrikeVelocity = velocity;
                        // FIST-08 (K2_PALM_PARRY): the weapon hand, and its stroke.
                        entry.mGuardStrikeHand = bodies.GetCenterOfMassPosition(hand);
                        entry.mGuardStrikeStage = nearest->mHscActive ? static_cast<int>(nearest->mAttackStage) : -1;
                        entry.mGuardStrikeAi = nearest->mAiStrikeActive;
                    }
                }
            }
            // K2_GUARD_THREAT: the line is latched once the blade has left
            // the middle (above the head, below the belt or wide of a
            // shoulder): raised as a cut starts, the guard latched the
            // attacker's resting blade at chest height and stayed in the
            // middle while the chop climbed to its chamber (CLASH-02 11-05).
            // K2_GUARD_THREAT, settled.
            bool committed = true;
            if (entry.mGuardThreat)
            {
                const float yaw = entry.getPtr().getRefData().getPosition().rot[2];
                const JPH::Vec3 d(*entry.mGuardThreat - *chest);
                const float lateral = d.GetX() * std::cos(yaw) - d.GetY() * std::sin(yaw);
                committed = d.GetZ() > 14.0f || d.GetZ() < -16.0f || std::abs(lateral) > 14.0f;
            }
            if (latching && entry.mGuardThreat && committed)
                entry.mGuardThreatLatch = entry.mGuardThreat;
        }
    }

    // Capsule strikes (CREATURE-01 + Phase C): sweeps the physical weapon (or
    // bare striking fists) against every unpowered actor's collision capsule,
    // applying creature material hardness, directional armor zones, active
    // natural deflections (carapace/pincers/claws/brass guard), weapon bounce,
    // sparks, material audio, physical knockback/stagger, and killing-blow
    // momentum for universal creature death ragdolls.
    // OPENMW_RAGDOLL_CAPSULE_STRIKE = speed (0 = off).
    void PhysicsSystem::strikeCapsuleActors(PassiveRagdollEntry& entry)
    {
        static const auto minimumSpeed_tuned = RagdollCore::tuned<float>([] {
            const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_CAPSULE_STRIKE");
            return text ? static_cast<float>(std::atof(text)) : 0.0f;
        });
        static const auto& minimumSpeed = minimumSpeed_tuned.get();
        if (!(minimumSpeed > 0.0f) || !entry.mPowered || !entry.mCurrentPhysicsPoseCaptured || !entry.mRagdoll)
            return;

        const bool armed = entry.mWeapon && entry.mWeapon->mAttached
            && entry.mWeapon->mWeaponBody < entry.mRagdoll->getBodyCount()
            && entry.mWeapon->mHandBody < entry.mRagdoll->getBodyCount();
        const bool bareFists = !armed && entry.isHandToHandDrawn();
        if (!armed && !bareFists)
            return;
        const bool leftFistOpen = bareFists && entry.fistHandOpenForSweep(0);
        const bool rightFistOpen = bareFists && entry.fistHandOpenForSweep(1);
        const bool strikeOpen = armed
            ? (entry.mHscActive ? entry.hscStrikeOpen() : (entry.mSwing.mSwinging || entry.hasPhysicalFollowThrough()))
            : (leftFistOpen || rightFistOpen);
        if (!strikeOpen)
            return;
        if (armed && entry.mClashLockout > 0.0f)
            return;

        const std::uint64_t strikeKey = armed
            ? (entry.mHscActive ? ((entry.mHscCutSerial << 2) | 1ull) : ((entry.mSwingIdentity << 2) | 2ull))
            : (((entry.mSwingIdentity + entry.mJabCount) << 2) | 3ull);
        if (entry.mCapsuleStruckSwing != strikeKey)
        {
            entry.mCapsuleStruckSwing = strikeKey;
            entry.mCapsuleStruck.clear();
        }
        const MWWorld::Ptr attacker = entry.getPtr();
        if (attacker.isEmpty() || !attacker.getClass().isActor())
            return;
        MWWorld::Ptr weaponItem;
        if (armed)
        {
            if (!attacker.getClass().hasInventoryStore(attacker))
                return;
            MWWorld::InventoryStore& inventory = attacker.getClass().getInventoryStore(attacker);
            const auto equipped = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            if (equipped == inventory.end() || equipped->getType() != ESM::Weapon::sRecordId)
                return;
            weaponItem = *equipped;
        }
        else if (attacker.getClass().getCreatureStats(attacker).getDrawState() != MWMechanics::DrawState::Weapon)
            return;

        JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
        JPH::RVec3 segStart = JPH::RVec3::sZero();
        JPH::Vec3 bladeDir = JPH::Vec3::sAxisY();
        JPH::Vec3 edgeDir = JPH::Vec3::sAxisX();
        bool usesBladeSurface = false;
        float reach = 14.0f;
        JPH::BodyID strikerBody;
        JPH::Vec3 strikerVel = JPH::Vec3::sZero();

        std::size_t strikerHandBody = entry.mRightArm ? entry.mRightArm->mHand : 0;
        if (armed)
        {
            const JPH::BodyID hand = entry.mRagdoll->getBodyId(entry.mWeapon->mHandBody);
            strikerHandBody = entry.mWeapon->mHandBody;
            strikerBody = entry.mRagdoll->getBodyId(entry.mWeapon->mWeaponBody);
            segStart = bodies.GetCenterOfMassPosition(hand);
            const JPH::Quat handTurn = bodies.GetRotation(hand);
            const JPH::Quat wepTurn = bodies.GetRotation(strikerBody);
            reach = std::max(10.0f, entry.mWeapon->tipDistanceFromHand());
            bladeDir = (handTurn * entry.mWeapon->mBladeAxis).NormalizedOr(JPH::Vec3::sAxisY());
            const auto shape = RagdollCore::weaponShapeProfile(entry.mWeapon->mRecordId);
            const JPH::Vec3 localEdge = shape ? shape->mEdgeAxis : entry.mWeapon->mEdgeAxis;
            edgeDir = ((shape ? wepTurn : handTurn) * localEdge).NormalizedOr(JPH::Vec3::sAxisX());
            usesBladeSurface = entry.mWeapon->mUsesBladeSurface
                || entry.mWeapon->mWoundProfile.mClass == RagdollCore::WoundClass::Blade
                || entry.mWeapon->mWoundProfile.mClass == RagdollCore::WoundClass::Axe;
            const JPH::RVec3 tip = segStart + JPH::RVec3(bladeDir * reach);
            strikerVel = bodies.GetPointVelocity(strikerBody, tip);
            if (!(strikerVel.Length() >= minimumSpeed))
                return;
        }
        else
        {
            // Unarmed fist sweep against capsules: pick the faster actively striking hand.
            float bestSpeed = 0.0f;
            const auto checkHand = [&](const std::optional<RagdollArmChain>& arm, bool open) {
                if (!open || !arm || arm->mHand >= entry.mRagdoll->getBodyCount())
                    return;
                const JPH::BodyID handId = entry.mRagdoll->getBodyId(arm->mHand);
                const JPH::RVec3 pos = bodies.GetCenterOfMassPosition(handId);
                const JPH::Vec3 vel = bodies.GetLinearVelocity(handId);
                const float spd = vel.Length();
                if (spd > bestSpeed)
                {
                    bestSpeed = spd;
                    strikerBody = handId;
                    strikerHandBody = arm->mHand;
                    segStart = pos;
                    strikerVel = vel;
                    bladeDir = spd > 1e-3f ? (vel / spd) : JPH::Vec3::sAxisY();
                    reach = 22.0f;
                }
            };
            checkHand(entry.mRightArm, rightFistOpen);
            checkHand(entry.mLeftArm, leftFistOpen);
            if (!(bestSpeed >= std::max(90.0f, minimumSpeed * 0.55f)))
                return;
        }

        const double now = std::chrono::duration<double>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        const float carriedMass = armed
            ? std::clamp((entry.mWeapon ? entry.mWeapon->mItemWeight : 0.0f) * 0.08f, 0.55f, 4.5f)
            : RagdollCore::punchCarriedMass(1.0f, entry.mSwingStats.mControl, k2PunchMass());

        for (const auto& [ref, actor] : mActors)
        {
            if (!actor)
                continue;
            const auto powered = mPassiveRagdolls.find(ref);
            if (powered != mPassiveRagdolls.end() && powered->second->mPowered)
                continue;
            const MWWorld::Ptr victim = actor->getPtr();
            if (victim.isEmpty() || victim == attacker || !victim.getClass().isActor()
                || victim.getClass().getCreatureStats(victim).isDead())
                continue;
            if (MWMechanics::isFriendlyPhysicalContact(attacker, victim))
                continue;
            if (std::find(entry.mCapsuleStruck.begin(), entry.mCapsuleStruck.end(), ref) != entry.mCapsuleStruck.end())
                continue;

            const osg::Vec3f centre = actor->getCollisionObjectPosition();
            const osg::Vec3f half = actor->getHalfExtents();
            const float radius = std::max(half.x(), half.y()) + (armed ? 2.0f : 11.0f);
            const float bottom = centre.z() - half.z() + std::min(half.z(), std::max(half.x(), half.y()));
            const float top = centre.z() + half.z() - std::min(half.z(), std::max(half.x(), half.y()));
            float best = 1e9f;
            JPH::RVec3 at = segStart + JPH::RVec3(bladeDir * reach);
            const int sampleStart = armed ? 2 : 0;
            const int sampleEnd = armed ? 10 : 5;
            for (int k = sampleStart; k <= sampleEnd; ++k)
            {
                const float frac = armed ? (static_cast<float>(k) / 10.0f) : (static_cast<float>(k) / 5.0f);
                const JPH::RVec3 p = segStart + JPH::RVec3(bladeDir * (reach * frac));
                const float z = std::clamp(static_cast<float>(p.GetZ()), bottom, std::max(bottom, top));
                const float d = std::hypot(static_cast<float>(p.GetX()) - centre.x(),
                    static_cast<float>(p.GetY()) - centre.y(), static_cast<float>(p.GetZ()) - z);
                if (d < best)
                {
                    best = d;
                    at = p;
                }
            }
            if (best > radius)
                continue;

            entry.mCapsuleStruck.push_back(ref);
            if (!armed)
            {
                const std::size_t side = (entry.mLeftArm && strikerHandBody == entry.mLeftArm->mHand) ? 0u : 1u;
                entry.logFistMet(side, entry.mFistSwingSerial[side], RagdollCore::FistMetKind::Body, victim);
            }
            const JPH::Vec3 hitVel = armed ? bodies.GetPointVelocity(strikerBody, at) : strikerVel;
            const float speed = hitVel.Length();
            if (!(speed > 1.0f))
                continue;
            const JPH::Vec3 travel = hitVel / speed;
            const osg::Vec3f hitPosOsg = Misc::Convert::toOsg(at);

            if (victim.getType() != ESM::REC_CREA)
            {
                // Unpowered humanoid NPC fallback
                const auto damage = armed
                    ? MWMechanics::applyPhysicalWeaponStrike(attacker, victim, weaponItem, hitPosOsg, speed, 1.0f,
                        RagdollCore::PhysicalDefenseOutcome::Hit)
                    : MWMechanics::applyPhysicalHandStrike(attacker, victim, hitPosOsg, speed, 1.0f,
                        RagdollCore::PhysicalDefenseOutcome::Hit);
                Log(Debug::Info) << "RAGDOLL_CAPSULE_STRIKE attacker=" << attacker.getCellRef().getRefId()
                                 << " victim=" << victim.getCellRef().getRefId() << " speed=" << speed
                                 << " damage=" << (damage ? damage->mFinalDamage : -1.0f);
                continue;
            }

            // Phase C creature material, natural deflection, recoil, and knockback evaluation.
            const RagdollCore::CreatureCombatProfile profile = creatureCombatProfileFor(victim, &half);
            auto& defState = mGameplay->mCreatureDefenseStates[ref];
            auto& victimStats = victim.getClass().getCreatureStats(victim);

            osg::Vec3f victimForward(0.0f, 1.0f, 0.0f);
            if (const auto* baseNode = victim.getRefData().getBaseNode())
                victimForward = baseNode->getAttitude() * osg::Vec3f(0.0f, 1.0f, 0.0f);
            else
            {
                const float rotZ = victim.getRefData().getPosition().rot[2];
                victimForward = osg::Vec3f(std::sin(rotZ), std::cos(rotZ), 0.0f);
            }
            victimForward.z() = 0.0f;
            if (victimForward.length2() > 1e-4f)
                victimForward.normalize();

            osg::Vec3f toAttacker = attacker.getRefData().getPosition().asVec3() - victim.getRefData().getPosition().asVec3();
            toAttacker.z() = 0.0f;
            if (toAttacker.length2() > 1e-4f)
                toAttacker.normalize();
            const float frontDot = victimForward * toAttacker;

            // Compute closing normal vs sliding tangent against the cylinder surface.
            JPH::Vec3 surfaceNormal(static_cast<float>(at.GetX()) - centre.x(),
                static_cast<float>(at.GetY()) - centre.y(), 0.0f);
            if (surfaceNormal.LengthSq() > 1e-4f)
                surfaceNormal = surfaceNormal.Normalized();
            else
                surfaceNormal = -travel;
            const float closingSpeed = std::max(speed * 0.45f, -hitVel.Dot(surfaceNormal));
            const float tangentSpeed = (hitVel - surfaceNormal * hitVel.Dot(surfaceNormal)).Length();
            const float heightFrac = std::clamp(
                (static_cast<float>(at.GetZ()) - (centre.z() - half.z())) / std::max(1.0f, 2.0f * half.z()),
                0.0f, 1.0f);

            RagdollCore::CreatureStrikeInput strikeIn;
            strikeIn.mProfile = profile;
            if (!armed)
                strikeIn.mKind = RagdollCore::BlowKind::Fist;
            else
            {
                const ESM::RefId skill = weaponItem.getClass().getEquipmentSkill(weaponItem);
                const std::string_view atkType = attacker.getClass().getCreatureStats(attacker).getAttackType();
                if (skill == ESM::Skill::BluntWeapon)
                    strikeIn.mKind = RagdollCore::BlowKind::Blunt;
                else if (skill == ESM::Skill::Spear || atkType == "thrust")
                    strikeIn.mKind = RagdollCore::BlowKind::Point;
                else
                    strikeIn.mKind = RagdollCore::BlowKind::Edge;
                strikeIn.mIsSilverOrMagic = !MWMechanics::isNormalWeapon(weaponItem);
            }
            strikeIn.mNormalSpeed = closingSpeed;
            strikeIn.mTangentSpeed = tangentSpeed;
            strikeIn.mCarriedMass = carriedMass;
            if (armed && strikeIn.mKind == RagdollCore::BlowKind::Edge && usesBladeSurface)
            {
                const float edgeLead = std::hypot(
                    std::abs(travel.Dot(edgeDir)), 0.35f * std::abs(surfaceNormal.Dot(edgeDir)));
                strikeIn.mEdgeAlignment = std::clamp(0.25f + 0.85f * edgeLead, 0.25f, 1.0f);
            }
            else
            {
                strikeIn.mEdgeAlignment = 1.0f;
            }
            strikeIn.mHitHeightFraction = heightFrac;
            strikeIn.mFrontDot = frontDot;
            strikeIn.mAttackFromAbove = travel.GetZ() < -0.35f;
            strikeIn.mCreatureAttacking = victimStats.getAttackingOrSpell();
            strikeIn.mCreatureStaggered = victimStats.getHitRecovery() || victimStats.getKnockedDown();
            strikeIn.mCreatureDeflectReady = (now - defState.mLastDeflectTime) >= profile.mDeflectCooldown
                && !strikeIn.mCreatureStaggered && victimStats.getAiSequence().isInCombat();

            const RagdollCore::CreatureStrikeResult res = RagdollCore::evaluateCreatureStrike(strikeIn);

            if (res.mDeflected)
                defState.mLastDeflectTime = now;

            // Physical feedback on the attacker's weapon / fist (bounce, hit-stop, clash lockout)
            if (armed && (res.mWeaponFreeze > 0.0f || res.mWeaponRecoil > 0.0f))
                entry.beginWeaponImpact(res.mWeaponFreeze, -travel * res.mWeaponRecoil, res.mEffectiveHardness, at);
            else if (!armed && (res.mWeaponFreeze > 0.0f || res.mWeaponRecoil > 0.0f))
                entry.beginFistImpact(strikerHandBody, res.mWeaponFreeze, -travel * res.mWeaponRecoil, res.mEffectiveHardness);

            if (armed && res.mAttackerLockout > 0.0f)
            {
                const float lockout = res.mDeflected
                    ? res.mAttackerLockout
                    : (res.mAttackerLockout * k2LockoutShare());
                entry.mClashLockout = std::max(entry.mClashLockout, lockout);
            }
            if (armed && res.mDeflected)
                entry.beginHscKnock(-travel * 6.0f, true);

            if (res.mShockFeedback && attacker == MWMechanics::getPlayer())
            {
                entry.mCameraKick = std::max(entry.mCameraKick, armed ? 0.55f : 0.30f);
                if (armed)
                    spawnSparks(at, surfaceNormal, std::max(520.0f, speed));
            }
            if (armed && res.mSpawnSparks)
                spawnSparks(at, surfaceNormal, std::max(260.0f, speed));
            if (armed && entry.mWeapon && entry.mWeapon->mEnchantColor)
                spawnSparks(at, surfaceNormal, std::clamp(speed * 0.65f, 240.0f, 520.0f), &*entry.mWeapon->mEnchantColor);

            const float sndVol = std::clamp(speed / 420.0f, 0.35f, 1.0f);
            playCreatureMaterialSound(victim, res.mSoundTier, sndVol, res.mSoundPitch);

            // Apply RPG damage first so we know whether the blow was fatal: a dying
            // creature ragdoll inherits the actor's inertial velocity AND receives
            // recordKillingBlow, which previously double-launched corpses across the map!
            std::optional<MWMechanics::PhysicalWeaponDamageResult> damage;
            if (res.mDamageScale > 0.01f)
            {
                const float clampedScale = std::clamp(res.mDamageScale, 0.05f, 1.0f);
                const float regionScale = res.mGuardBroken ? 1.15f : 1.0f;
                const auto defOutcome = res.mDeflected
                    ? RagdollCore::PhysicalDefenseOutcome::Block
                    : RagdollCore::PhysicalDefenseOutcome::Hit;
                damage = armed
                    ? MWMechanics::applyPhysicalWeaponStrike(attacker, victim, weaponItem, hitPosOsg, speed,
                        clampedScale, defOutcome, regionScale)
                    : MWMechanics::applyPhysicalHandStrike(attacker, victim, hitPosOsg, speed, clampedScale,
                        defOutcome, regionScale);
                if (damage && damage->mFinalDamage > 0.0f)
                {
                    osg::Vec3f blowDir(travel.GetX(), travel.GetY(), std::clamp(travel.GetZ(), -0.15f, 0.15f));
                    if (blowDir.length2() > 1e-4f)
                        blowDir.normalize();
                    const float massDamp = std::clamp(50.0f / std::max(30.0f, profile.mMassKg), 0.25f, 0.65f);
                    const float fatalBlowDamage = std::min(damage->mFinalDamage * massDamp, 18.0f);
                    recordKillingBlow(victim, hitPosOsg, blowDir, fatalBlowDamage);
                }
            }

            // Push creature back physically & stagger if impulse overcame poise.
            osg::Vec3f knockDir = -toAttacker;
            if (knockDir.length2() < 1e-4f)
                knockDir = osg::Vec3f(travel.GetX(), travel.GetY(), 0.0f);
            knockDir.z() = 0.0f;
            if (knockDir.length2() > 1e-4f)
                knockDir.normalize();
            const bool killedCreature = victimStats.isDead();
            if (res.mKnockbackSpeed > 1.0f)
            {
                const float kbShare = killedCreature ? 0.28f : 1.0f;
                osg::Vec3f force = actor->getInertialForce();
                force.x() += knockDir.x() * (res.mKnockbackSpeed * kbShare);
                force.y() += knockDir.y() * (res.mKnockbackSpeed * kbShare);
                if (!killedCreature)
                    force.z() += res.mKnockbackLift;
                actor->setInertialForce(force);
            }
            if (res.mStaggersCreature && !killedCreature)
                victimStats.setHitRecovery(true);

            if (res.mDeflected)
            {
                Log(Debug::Info) << "RAGDOLL_CREATURE_DEFLECT attacker=" << attacker.getCellRef().getRefId()
                                 << " victim=" << victim.getCellRef().getRefId()
                                 << " mat=" << RagdollCore::creatureMaterialName(profile.mMaterial)
                                 << " style=" << RagdollCore::creatureDefenseStyleName(profile.mDefense)
                                 << " speed=" << speed << " recoil=" << res.mWeaponRecoil
                                 << " lockout=" << res.mAttackerLockout;
                if (armed)
                    break;
            }
            else
            {
                Log(Debug::Info) << "RAGDOLL_CREATURE_STRIKE attacker=" << attacker.getCellRef().getRefId()
                                 << " victim=" << victim.getCellRef().getRefId()
                                 << " mat=" << RagdollCore::creatureMaterialName(profile.mMaterial)
                                 << " outcome=" << RagdollCore::bodyContactOutcomeName(res.mContact.mOutcome)
                                 << " armored=" << res.mHitArmoredZone << " guard_broken=" << res.mGuardBroken
                                 << " stagger=" << res.mStaggersCreature << " kb=" << res.mKnockbackSpeed
                                 << " speed=" << speed
                                 << " damage=" << (damage ? damage->mFinalDamage : 0.0f);
            }
        }
    }

    // Reactive agile evasion & aerial weave for light/agile/flying creatures
    // when the player winds up or commits a melee strike in front of them.
    void PhysicsSystem::updateCreatureEvades(PassiveRagdollEntry& entry)
    {
        if (!entry.mPowered || !entry.mRagdoll)
            return;
        const MWWorld::Ptr attacker = entry.getPtr();
        if (attacker.isEmpty() || attacker != MWMechanics::getPlayer())
            return;
        const bool windingOrSwinging = entry.mSwingInput.mHeld || entry.mSwing.mSwinging
            || (entry.mHscActive && entry.hscStrikeOpen());
        const RagdollCore::WheelStage wheelStage
            = entry.mHscActive ? entry.mWheel.stage() : RagdollCore::WheelStage::Guard;
        if (!windingOrSwinging)
        {
            entry.mEvadeWasWinding = false;
            entry.mEvadeLastWheelStage = wheelStage;
            return;
        }
        const bool newWheelWind
            = entry.mHscActive && wheelStage == RagdollCore::WheelStage::Wind
            && entry.mEvadeLastWheelStage != RagdollCore::WheelStage::Wind;
        if (!entry.mEvadeWasWinding || newWheelWind || entry.mEvadeSwingSeq == 0)
            ++entry.mEvadeSwingSeq;
        entry.mEvadeWasWinding = true;
        entry.mEvadeLastWheelStage = wheelStage;
        const std::uint64_t currentSwingId = entry.mEvadeSwingSeq;

        const osg::Vec3f attackerPos = attacker.getRefData().getPosition().asVec3();
        const double now = std::chrono::duration<double>(
            std::chrono::steady_clock::now().time_since_epoch()).count();

        for (const auto& [ref, actor] : mActors)
        {
            if (!actor)
                continue;
            const auto powered = mPassiveRagdolls.find(ref);
            if (powered != mPassiveRagdolls.end() && powered->second->mPowered)
                continue;
            const MWWorld::Ptr creature = actor->getPtr();
            if (creature.isEmpty() || creature.getType() != ESM::REC_CREA)
                continue;
            const auto& stats = creature.getClass().getCreatureStats(creature);
            if (stats.isDead() || !stats.getAiSequence().isInCombat(attacker))
                continue;

            const osg::Vec3f cPos = creature.getRefData().getPosition().asVec3();
            osg::Vec3f toAttacker = attackerPos - cPos;
            const float dist = std::hypot(toAttacker.x(), toAttacker.y());
            if (dist < 24.0f || dist > 165.0f)
                continue;
            toAttacker.z() = 0.0f;
            toAttacker.normalize();

            osg::Vec3f cFwd(0.0f, 1.0f, 0.0f);
            if (const auto* baseNode = creature.getRefData().getBaseNode())
                cFwd = baseNode->getAttitude() * osg::Vec3f(0.0f, 1.0f, 0.0f);
            cFwd.z() = 0.0f;
            if (cFwd.length2() > 1e-4f)
                cFwd.normalize();

            const osg::Vec3f half = actor->getHalfExtents();
            const RagdollCore::CreatureCombatProfile profile = creatureCombatProfileFor(creature, &half);
            auto& defState = mGameplay->mCreatureDefenseStates[ref];
            const int creatureLevel = stats.getLevel();
            if (creatureLevel <= 5 && defState.mLastEvadeSwingId == currentSwingId)
                continue;

            RagdollCore::CreatureEvadeInput evIn;
            evIn.mProfile = profile;
            evIn.mDistance = dist;
            evIn.mFrontDot = cFwd * toAttacker;
            evIn.mAttackerWindingOrSwinging = true;
            evIn.mEvadeReady = (now - defState.mLastEvadeTime) >= profile.mEvadeCooldown;
            evIn.mCreatureStaggered = stats.getHitRecovery() || stats.getKnockedDown();
            evIn.mCreatureAttacking = stats.getAttackingOrSpell();
            evIn.mCreatureLevel = creatureLevel;
            evIn.mEvadedPreviousSwing = defState.mEvadedLastSwing;
            if (creatureLevel <= 5)
            {
                defState.mLastEvadeSwingId = currentSwingId;
                ++defState.mEvadeSwingsSeen;
                evIn.mSwingRoll = static_cast<std::uint32_t>(defState.mEvadeSwingsSeen)
                    ^ static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(ref) >> 4);
            }

            const RagdollCore::CreatureEvadeResult ev = RagdollCore::evaluateCreatureEvade(evIn);
            if (creatureLevel <= 5)
                defState.mEvadedLastSwing = ev.mShouldEvade;
            if (!ev.mShouldEvade)
                continue;

            const MWBase::World* evadeWorld = MWBase::Environment::get().getWorld();
            const bool flyingEvade = profile.mDefense == RagdollCore::CreatureDefenseStyle::AerialSwoop
                || (evadeWorld != nullptr && evadeWorld->isFlying(creature));
            int chosenSide = -defState.mEvadeSide;
            osg::Vec3f evadeVec;
            bool evadeSafe = true;
            if (!flyingEvade)
            {
                const float halfW = std::clamp(std::max(half.x(), half.y()), 14.0f, 28.0f);
                const auto checkDir = [&](int sideSign, osg::Vec3f& outVec) -> bool {
                    const osg::Vec3f lat(-toAttacker.y() * static_cast<float>(sideSign),
                        toAttacker.x() * static_cast<float>(sideSign), 0.0f);
                    outVec = osg::Vec3f(-toAttacker.x() * ev.mBackSpeed + lat.x() * ev.mLateralSpeed,
                        -toAttacker.y() * ev.mBackSpeed + lat.y() * ev.mLateralSpeed, 0.0f);
                    const float spd = outVec.length();
                    if (spd < 1.0f)
                        return false;
                    const float probeDist = std::clamp(spd * 0.55f + 38.0f, 95.0f, 165.0f);
                    return isGroundLaneSafe(creature, cPos, outVec / spd, probeDist, halfW, true);
                };
                if (!checkDir(chosenSide, evadeVec))
                {
                    if (checkDir(-chosenSide, evadeVec))
                        chosenSide = -chosenSide;
                    else
                        evadeSafe = false;
                }
            }
            else
            {
                const osg::Vec3f lat(-toAttacker.y() * static_cast<float>(chosenSide),
                    toAttacker.x() * static_cast<float>(chosenSide), 0.0f);
                evadeVec = osg::Vec3f(-toAttacker.x() * ev.mBackSpeed + lat.x() * ev.mLateralSpeed,
                    -toAttacker.y() * ev.mBackSpeed + lat.y() * ev.mLateralSpeed, 0.0f);
            }
            if (!evadeSafe)
            {
                defState.mLastEvadeTime = now - std::max(0.0, static_cast<double>(profile.mEvadeCooldown) - 0.8);
                Log(Debug::Info) << "RAGDOLL_LEDGE_REFUSED kind=creature_evade creature="
                                 << creature.getCellRef().getRefId() << " dist=" << dist;
                continue;
            }

            defState.mLastEvadeTime = now;
            defState.mEvadeSide = chosenSide;
            osg::Vec3f force = actor->getInertialForce();
            force.x() += evadeVec.x();
            force.y() += evadeVec.y();
            force.z() += ev.mUpSpeed;
            actor->setInertialForce(force);

            Log(Debug::Info) << "RAGDOLL_CREATURE_EVADE creature=" << creature.getCellRef().getRefId()
                             << " style=" << RagdollCore::creatureDefenseStyleName(profile.mDefense)
                             << " dist=" << dist << " back=" << ev.mBackSpeed << " lat=" << ev.mLateralSpeed;
        }
    }

    // Bidirectional physical blocking & active parrying of unpowered creature
    // melee attacks (claw, bite, charge, Centurion hammer) by a powered actor.
    PhysicsSystem::PhysicalCreatureBlockOutcome PhysicsSystem::evaluatePhysicalCreatureBlock(
        const MWWorld::Ptr& attacker, const MWWorld::Ptr& defender, float attackStrength, float rawDamage)
    {
        PhysicalCreatureBlockOutcome out;
        if (attacker.isEmpty() || defender.isEmpty() || attacker.getType() != ESM::REC_CREA)
            return out;
        const auto foundDef = mPassiveRagdolls.find(defender.mRef);
        if (foundDef == mPassiveRagdolls.end() || !foundDef->second->mPowered || foundDef->second->mDying)
            return out;

        PassiveRagdollEntry& defEntry = *foundDef->second;
        auto& defStats = defender.getClass().getCreatureStats(defender);
        const bool stunned = defStats.getKnockedDown() || defStats.getHitRecovery() || defStats.isParalyzed()
            || (defEntry.mControllerOutput
                && (defEntry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Falling
                    || defEntry.mControllerOutput->mMode == RagdollCore::ActiveControllerMode::Fallen));

        if (!defEntry.mGuardActive || stunned)
            return out;

        const bool hasShield = defEntry.shieldActive();
        const bool hasWeapon = defEntry.weaponActive();
        const bool unarmedGuard = !hasShield && !hasWeapon
            && defStats.getDrawState() == MWMechanics::DrawState::Weapon;
        if (!hasShield && !hasWeapon && !unarmedGuard)
            return out;

        osg::Vec3f defFwd(0.0f, 1.0f, 0.0f);
        if (const auto* baseNode = defender.getRefData().getBaseNode())
            defFwd = baseNode->getAttitude() * osg::Vec3f(0.0f, 1.0f, 0.0f);
        defFwd.z() = 0.0f;
        if (defFwd.length2() > 1e-4f)
            defFwd.normalize();

        osg::Vec3f toAttacker = attacker.getRefData().getPosition().asVec3() - defender.getRefData().getPosition().asVec3();
        toAttacker.z() = 0.0f;
        if (toAttacker.length2() > 1e-4f)
            toAttacker.normalize();
        const float facingDot = defFwd * toAttacker;
        if (facingDot < 0.25f)
            return out;

        osg::Vec3f atkHalf(24.0f, 24.0f, 24.0f);
        const auto atkActorIt = mActors.find(attacker.mRef);
        if (atkActorIt != mActors.end() && atkActorIt->second)
            atkHalf = atkActorIt->second->getHalfExtents();
        const RagdollCore::CreatureCombatProfile creatureProfile = creatureCombatProfileFor(attacker, &atkHalf);

        float itemWeight = unarmedGuard ? 3.5f : 8.0f;
        float blockSkill = unarmedGuard
            ? static_cast<float>(defender.getClass().getSkill(defender, ESM::Skill::HandToHand))
            : static_cast<float>(defender.getClass().getSkill(defender, ESM::Skill::Block));
        if (defender.getClass().hasInventoryStore(defender))
        {
            auto& inv = defender.getClass().getInventoryStore(defender);
            if (hasShield)
            {
                const auto shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                if (shield != inv.end())
                    itemWeight = shield->getClass().getWeight(*shield);
            }
            else if (hasWeapon)
            {
                const auto wep = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                if (wep != inv.end())
                {
                    itemWeight = wep->getClass().getWeight(*wep);
                    blockSkill = std::max(blockSkill,
                        static_cast<float>(defender.getClass().getSkill(defender, wep->getClass().getEquipmentSkill(*wep))));
                }
            }
        }

        const std::uint64_t parryWindow = defender == MWMechanics::getPlayer()
            ? RagdollCore::sPlayerParryWindowSteps
            : RagdollCore::sParryWindowSteps;
        const bool activeParry = (mJoltStepSerial >= defEntry.mGuardStartPhysicsStep
            && (mJoltStepSerial - defEntry.mGuardStartPhysicsStep) <= parryWindow);

        RagdollCore::PlayerVsCreatureBlockInput in;
        in.mCreature = creatureProfile;
        in.mAttackStrength = attackStrength;
        in.mRawDamage = rawDamage;
        in.mGuardActive = true;
        in.mActiveParryWindow = activeParry;
        in.mHasShield = hasShield;
        in.mHasWeapon = hasWeapon;
        in.mUnarmedGuard = unarmedGuard;
        in.mTwoHandedWeapon = hasWeapon && defEntry.mWeapon->mTwoHanded;
        in.mGuardItemWeight = itemWeight;
        in.mFacingDot = facingDot;
        in.mBlockSkill = blockSkill;
        in.mFatigueRatio = defEntry.mSwingStats.mFatigue;
        in.mPlayerKnockedDownOrStunned = stunned;

        const RagdollCore::PlayerVsCreatureBlockResult res = RagdollCore::evaluatePlayerVsCreatureBlock(in);
        if (res.mOutcome == RagdollCore::PlayerCreatureBlockOutcome::Unblocked)
            return out;

        out.mHandled = true;
        out.mBlocked = (res.mOutcome == RagdollCore::PlayerCreatureBlockOutcome::Blocked
            || res.mOutcome == RagdollCore::PlayerCreatureBlockOutcome::Parried);
        out.mParried = (res.mOutcome == RagdollCore::PlayerCreatureBlockOutcome::Parried);
        out.mDamageMultiplier = res.mDamageMultiplier;

        if (out.mBlocked)
            defEntry.beginParryStep(out.mParried);
        // Apply physical clash feedback onto defender's weapon/shield, arm strain & fatigue
        const JPH::Vec3 pushBack(-toAttacker.x(), -toAttacker.y(), 0.12f);
        const JPH::RVec3 sparkPos = Misc::Convert::toJolt<JPH::RVec3>(
            defender.getRefData().getPosition().asVec3() + toAttacker * 28.0f + osg::Vec3f(0.0f, 0.0f, 65.0f));
        if (hasWeapon)
            defEntry.beginWeaponImpact(0.045f, pushBack * res.mAttackerWeaponRecoil,
                res.mOutcome == RagdollCore::PlayerCreatureBlockOutcome::GuardBroken ? 0.9f : 0.65f, sparkPos);
        else if (unarmedGuard && defEntry.mRightArm)
            defEntry.beginFistImpact(defEntry.mRightArm->mHand, 0.035f,
                pushBack * (res.mAttackerWeaponRecoil * 0.65f), 0.50f);
        if (const auto& strain = PassiveRagdollEntry::armStrainSettings(); strain.on())
        {
            const bool player = defender == MWMechanics::getPlayer();
            const float fatigueStrain = RagdollCore::fatigueStrainMultiplier(defEntry.mSwingStats.mFatigue);
            if (defEntry.mArmStrain.takeClash(
                    res.mArmStrainRatio * fatigueStrain, player ? strain.mPlayer : 1.0f, strain))
                defEntry.mGuardActive = false;
        }
        if (res.mBreaksPlayerGuard)
            defEntry.mGuardActive = false;
        if (defender == MWMechanics::getPlayer())
            defEntry.mCameraKick = std::max(defEntry.mCameraKick, out.mParried ? 0.35f : 0.60f);

        // Fatigue & Block / Hand-to-Hand skill reward
        {
            const auto& gmst = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();
            static const float fFatigueBlockBase = gmst.find("fFatigueBlockBase")->mValue.getFloat();
            static const float fFatigueBlockMult = gmst.find("fFatigueBlockMult")->mValue.getFloat();
            const float enc = std::min(1.0f, defender.getClass().getNormalizedEncumbrance(defender));
            const float fatigueLoss = (fFatigueBlockBase + enc * fFatigueBlockMult)
                * (out.mParried ? 0.6f : 1.0f);
            MWMechanics::DynamicStat<float> fatigue = defStats.getFatigue();
            fatigue.setCurrent(fatigue.getCurrent() - fatigueLoss, false);
            defStats.setFatigue(fatigue);
            defStats.setBlock(true);
            if (defender == MWMechanics::getPlayer() && out.mBlocked)
            {
                if (unarmedGuard)
                {
                    if (out.mParried)
                        defender.getClass().skillUsageSucceeded(
                            defender, ESM::Skill::HandToHand, ESM::Skill::Weapon_SuccessfulHit);
                }
                else
                {
                    defender.getClass().skillUsageSucceeded(defender, ESM::Skill::Block, ESM::Skill::Block_Success);
                }
            }
        }

        // Sparks & material sound
        if (res.mSpawnSparks)
            spawnSparks(sparkPos, JPH::Vec3(toAttacker.x(), toAttacker.y(), 0.2f), out.mParried ? 620.0f : 380.0f);
        playCreatureMaterialSound(defender, res.mSoundTier, out.mParried ? 1.0f : 0.85f, res.mSoundPitch);

        // Recoil & stagger back onto the attacking creature!
        if (atkActorIt != mActors.end() && atkActorIt->second && res.mCreatureRecoilSpeed > 1.0f)
        {
            osg::Vec3f force = atkActorIt->second->getInertialForce();
            force.x() += toAttacker.x() * res.mCreatureRecoilSpeed;
            force.y() += toAttacker.y() * res.mCreatureRecoilSpeed;
            force.z() += out.mParried ? 35.0f : 12.0f;
            atkActorIt->second->setInertialForce(force);
        }
        if (res.mStaggersCreature)
            attacker.getClass().getCreatureStats(attacker).setHitRecovery(true);

        Log(Debug::Info) << "RAGDOLL_CREATURE_PARRY attacker=" << attacker.getCellRef().getRefId()
                         << " defender=" << defender.getCellRef().getRefId()
                         << " outcome=" << RagdollCore::playerCreatureBlockOutcomeName(res.mOutcome)
                         << " active_parry=" << activeParry << " shield=" << hasShield
                         << " dmg_mult=" << res.mDamageMultiplier << " stagger=" << res.mStaggersCreature
                         << " recoil=" << res.mCreatureRecoilSpeed;
        return out;
    }

    // Anti-tunneling swept-blade fallback: Jolt's LinearCast only sweeps linear
    // translation, so a fast blade rotating 30-70 u/step (1,800-4,400 u/s) can
    // rotate straight through a 14 u head or torso between 60 Hz steps with zero
    // contact manifold generated. When a live blade sweeps >= 12 u in one step
    // without Jolt reporting any weapon contact against a nearby living fighter,
    // sub-sample 5 interpolated blade slices against Jolt's exact TransformedShapes
    // (checking shield & weapon first so blocks/parries are never bypassed) and
    // publish a standard WeaponContactEvent into the normal damage/parry pipeline.
    void PhysicsSystem::sweepWeaponAgainstRagdolls(PassiveRagdollEntry& entry)
    {
        if (!entry.mSweepPrevValid || !entry.mPowered || !entry.mRagdoll || !entry.mWeapon
            || !entry.mWeapon->mAttached || !entry.mWeapon->mCallbackArmed
            || entry.mContactWeaponSheathed.load(std::memory_order_relaxed))
            return;
        if (!(entry.mSwing.mSwinging || entry.hasPhysicalFollowThrough()))
            return;
        if (entry.mHscActive && !entry.hscStrikeOpen())
            return;
        if (entry.mWeapon->mHandBody >= entry.mRagdoll->getBodyCount()
            || entry.mWeapon->mWeaponBody >= entry.mRagdoll->getBodyCount())
            return;
        JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
        const JPH::BodyID handId = entry.mRagdoll->getBodyId(entry.mWeapon->mHandBody);
        const JPH::BodyID weaponId = entry.mRagdoll->getBodyId(entry.mWeapon->mWeaponBody);
        const JPH::RVec3 currHand = bodies.GetCenterOfMassPosition(handId);
        const JPH::Quat currTurn = bodies.GetRotation(handId);
        const float reach = std::max(10.0f, entry.mWeapon->tipDistanceFromHand());
        const bool bulkyHead = entry.mWeapon->mWoundProfile.mClass == RagdollCore::WoundClass::Blunt
            || entry.mWeapon->mWoundProfile.mClass == RagdollCore::WoundClass::Axe;
        const float sweepReach = bulkyHead ? (reach + 5.5f) : reach;
        const JPH::Vec3 currBlade = (currTurn * entry.mWeapon->mBladeAxis).NormalizedOr(JPH::Vec3::sAxisY());
        const JPH::RVec3 currTip = currHand + JPH::RVec3(currBlade * sweepReach);
        const float minTipDisp = reach < 44.0f ? 5.5f : 7.5f;
        const float tipDisp = static_cast<float>((currTip - entry.mSweepPrevTip).Length());
        if (tipDisp < minTipDisp)
            return;
        const float maxRangeSq = (reach + 100.0f) * (reach + 100.0f);
        const auto& lockInterface = mPhysicsSystem.GetBodyLockInterface();
        constexpr std::array<float, 5> slices{ 0.16f, 0.33f, 0.50f, 0.67f, 0.84f };
        for (auto& [_, victimPtr] : mPassiveRagdolls)
        {
            if (!victimPtr || victimPtr.get() == &entry)
                continue;
            PassiveRagdollEntry& victim = *victimPtr;
            if (!victim.mRagdoll || victim.getPtr().isEmpty())
                continue;
            const MWWorld::Ptr vPtr = victim.getPtr();
            if (MWMechanics::isFriendlyPhysicalContact(entry.getPtr(), vPtr))
                continue;
            if (std::find(entry.mWeaponContactVictimsStep.begin(), entry.mWeaponContactVictimsStep.end(),
                    victim.mSerial) != entry.mWeaponContactVictimsStep.end())
                continue;
            if (!entry.mStrikeCooldown.allows(victim.mSerial, mJoltStepSerial))
                continue;
            const JPH::RVec3 victimRef = victim.mRagdoll->getReferencePosition();
            float minDistSq = static_cast<float>((victimRef - currHand).LengthSq());
            if (victim.mPelvisBodyIndex && *victim.mPelvisBodyIndex < victim.mRagdoll->getBodyCount())
            {
                const JPH::RVec3 pelvisPos
                    = bodies.GetCenterOfMassPosition(victim.mRagdoll->getBodyId(*victim.mPelvisBodyIndex));
                minDistSq = std::min(minDistSq, static_cast<float>((pelvisPos - currHand).LengthSq()));
            }
            if (minDistSq > maxRangeSq)
                continue;

            const std::size_t bodyCount = victim.mRagdoll->getBodyCount();
            const std::optional<std::size_t> shieldBody
                = victim.shieldActive() && victim.mShield->mShieldBody < bodyCount
                ? std::optional(victim.mShield->mShieldBody)
                : std::nullopt;
            const std::optional<std::size_t> victimWeaponBody
                = victim.weaponActive() && victim.mWeapon->mWeaponBody < bodyCount
                ? std::optional(victim.mWeapon->mWeaponBody)
                : std::nullopt;
            const bool guardPassed = victim.mCoverPassedBy == entry.mSerial
                && mJoltStepSerial <= victim.mCoverPassedUntil;
            const bool clashAllowed = !guardPassed
                && entry.mClashCooldown.allows(victim.mSerial, mJoltStepSerial);

            struct ShapeSample
            {
                std::size_t mIndex;
                JPH::BodyID mId;
                JPH::TransformedShape mShape;
            };
            std::vector<ShapeSample> guardShapes;
            std::vector<ShapeSample> passiveShieldShapes;
            std::vector<ShapeSample> bodyShapes;
            guardShapes.reserve(2);
            passiveShieldShapes.reserve(1);
            bodyShapes.reserve(bodyCount);
            for (std::size_t i = 0; i < bodyCount; ++i)
            {
                if ((victim.mShield && i == victim.mShield->mShieldBody && !victim.shieldActive())
                    || (victim.mWeapon && victim.mWeapon->mAttached && i == victim.mWeapon->mWeaponBody
                        && !victim.weaponActive()))
                    continue;
                const JPH::BodyID id = victim.mRagdoll->getBodyId(i);
                JPH::BodyLockRead lock(lockInterface, id);
                if (!lock.Succeeded())
                    continue;
                const JPH::TransformedShape ts = lock.GetBody().GetTransformedShape();
                if (!ts.mShape)
                    continue;
                if (shieldBody && i == *shieldBody)
                {
                    if (clashAllowed)
                    {
                        if (victim.mGuardActive)
                            guardShapes.push_back({ i, id, ts });
                        else
                            passiveShieldShapes.push_back({ i, id, ts });
                    }
                }
                else if (victimWeaponBody && i == *victimWeaponBody)
                {
                    if (clashAllowed)
                        guardShapes.push_back({ i, id, ts });
                }
                else
                    bodyShapes.push_back({ i, id, ts });
            }

            bool foundHit = false;
            std::size_t hitBodyIndex = 0;
            JPH::BodyID hitBodyId;
            JPH::RVec3 hitPoint = JPH::RVec3::sZero();
            float hitAlong = 0.5f;

            for (const float s : slices)
            {
                const JPH::RVec3 handS = entry.mSweepPrevHand + (currHand - entry.mSweepPrevHand) * s;
                const JPH::RVec3 tipS = entry.mSweepPrevTip + (currTip - entry.mSweepPrevTip) * s;
                const JPH::RVec3 segStart = handS + (tipS - handS) * 0.12f;
                const JPH::Vec3 segVec(tipS - segStart);
                if (segVec.LengthSq() < 1e-4f)
                    continue;
                const JPH::RRayCast ray(segStart, segVec);

                float bestFrac = 1.01f;
                // Priority 1: raised shields and live defender weapons (only when a clash
                // is actually eligible, so beaten/cooldown shields never shadow the body).
                for (const auto& sample : guardShapes)
                {
                    JPH::RayCastResult hit;
                    if (sample.mShape.CastRay(ray, hit) && hit.mFraction >= 0.0f && hit.mFraction < bestFrac)
                    {
                        bestFrac = hit.mFraction;
                        hitBodyIndex = sample.mIndex;
                        hitBodyId = sample.mId;
                        foundHit = true;
                    }
                }
                if (!foundHit)
                {
                    // Priority 2: anatomical body capsules (5-ray cluster for bulky heads,
                    // narrow 3-ray blade-width cross for swords/polearms so fast slashes
                    // across shoulders and necks never miss between thin hairline rays).
                    const float offsetScale = bulkyHead ? 5.2f : 2.4f;
                    const JPH::Vec3 orthoA = segVec.GetNormalizedPerpendicular() * offsetScale;
                    const JPH::Vec3 orthoB = segVec.Normalized().Cross(orthoA);
                    const std::array<JPH::Vec3, 5> headOffsets{ JPH::Vec3::sZero(), orthoA, -orthoA, orthoB, -orthoB };
                    const std::size_t nOffsets = bulkyHead ? 5u : 3u;
                    for (std::size_t oi = 0; oi < nOffsets && !foundHit; ++oi)
                    {
                        const JPH::RRayCast bodyRay(segStart + JPH::RVec3(headOffsets[oi] * 0.35f),
                            segVec + headOffsets[oi] * 0.65f);
                        for (const auto& sample : bodyShapes)
                        {
                            JPH::RayCastResult hit;
                            if (sample.mShape.CastRay(bodyRay, hit) && hit.mFraction >= 0.0f && hit.mFraction < bestFrac)
                            {
                                bestFrac = hit.mFraction;
                                hitBodyIndex = sample.mIndex;
                                hitBodyId = sample.mId;
                                foundHit = true;
                            }
                        }
                    }
                }
                if (!foundHit && !passiveShieldShapes.empty())
                {
                    // Priority 3: unraised shield hanging at the defender's side only if
                    // the swept blade did not connect with the body itself.
                    for (const auto& sample : passiveShieldShapes)
                    {
                        JPH::RayCastResult hit;
                        if (sample.mShape.CastRay(ray, hit) && hit.mFraction >= 0.0f && hit.mFraction < bestFrac)
                        {
                            bestFrac = hit.mFraction;
                            hitBodyIndex = sample.mIndex;
                            hitBodyId = sample.mId;
                            foundHit = true;
                        }
                    }
                }
                if (foundHit)
                {
                    hitPoint = segStart + JPH::RVec3(segVec * bestFrac);
                    hitAlong = 0.12f + 0.88f * bestFrac;
                    break;
                }
            }
            if (!foundHit)
                continue;

            const JPH::RVec3 prevPt = entry.mSweepPrevHand + (entry.mSweepPrevTip - entry.mSweepPrevHand) * hitAlong;
            const JPH::RVec3 currPt = currHand + (currTip - currHand) * hitAlong;
            const JPH::Vec3 bladeVel = JPH::Vec3(currPt - prevPt) / std::max(1e-4f, mPhysicsDt);
            const JPH::Vec3 victimVel = bodies.GetPointVelocity(hitBodyId, hitPoint);
            const JPH::Vec3 relVel = bladeVel - victimVel;
            const float speed = relVel.Length();
            if (speed < 80.0f)
                continue;
            const JPH::Vec3 normal = relVel / speed;
            const RagdollCore::AnatomicalRegion region = hitBodyIndex < victim.mBodyRegions.size()
                ? victim.mBodyRegions[hitBodyIndex]
                : RagdollCore::AnatomicalRegion::Unknown;
            RagdollCore::WoundContactSnapshot wound;
            const auto woundClass = entry.mWeapon->mWoundProfile.mClass;
            if (woundClass == RagdollCore::WoundClass::Blunt)
                wound.mKind = RagdollCore::WoundKind::Bruise;
            else if (woundClass == RagdollCore::WoundClass::Spear)
            {
                const float bladeSpeed = bladeVel.Length();
                const bool forwardShaft = bladeSpeed > 1e-3f && bladeVel.Dot(currBlade) >= 0.35f * bladeSpeed;
                const bool thrustIntent
                    = entry.mPlayerAttackType == "thrust" || entry.mAnimationAttack.mAttackType == "thrust";
                wound.mKind = (hitAlong >= 0.65f && (forwardShaft || thrustIntent))
                    ? RagdollCore::WoundKind::Puncture
                    : RagdollCore::WoundKind::Bruise;
            }
            else
                wound.mKind = RagdollCore::WoundKind::Slash;
            const JPH::Quat targetInv = bodies.GetRotation(hitBodyId).Conjugated();
            const JPH::RVec3 targetCom = bodies.GetCenterOfMassPosition(hitBodyId);
            JPH::Vec3 tangent = relVel - normal * relVel.Dot(normal);
            if (tangent.LengthSq() < 1e-4f)
                tangent = normal.Cross(JPH::Vec3::sAxisZ());
            if (tangent.LengthSq() < 1e-4f)
                tangent = JPH::Vec3::sAxisX();
            wound.mTargetLocalPoint = targetInv * JPH::Vec3(hitPoint - targetCom);
            wound.mTargetLocalNormal = targetInv * -normal;
            wound.mTargetLocalTangent = targetInv * tangent.Normalized();
            wound.mRelativeVelocity = relVel;

            const float effMass = std::clamp(entry.mWeapon->mPhysicalMass * 0.85f, 0.12f, 3.0f);
            const auto contactId = ++entry.mWeaponContactIdentity;
            entry.mPendingWeaponContacts.publish(RagdollCore::WeaponContactEvent(contactId, entry.mSerial,
                std::optional(victim.mSerial), entry.mWeapon->mRecordId, weaponId.GetIndexAndSequenceNumber(),
                hitBodyId.GetIndexAndSequenceNumber(), entry.mCurrentContactPhysicsStep, entry.mSwingIdentity, true,
                hitPoint, normal, speed, speed, effMass, static_cast<std::uint32_t>(hitBodyIndex), region,
                victim.mSerial, wound));
            entry.mWeaponContactVictimsStep.push_back(victim.mSerial);
            Log(Debug::Info) << "RAGDOLL_SWEPT_HIT attacker=" << entry.getPtr().getCellRef().getRefId()
                             << " victim=" << vPtr.getCellRef().getRefId() << " body=" << hitBodyIndex
                             << " region=" << RagdollCore::regionName(region) << " speed=" << speed
                             << " tip_disp=" << tipDisp;
        }
    }

    // Swept knuckle anti-tunneling for physical bare-hand combat: when a striking
    // left or right fist moves fast across a physics step without Jolt reporting a
    // discrete small-hand contact, sweep a 5-ray knuckle cluster from previous to
    // current knuckle position (checking shield & weapon first, then body capsules)
    // and publish a standard unarmed WeaponContactEvent.
    void PhysicsSystem::sweepFistsAgainstRagdolls(PassiveRagdollEntry& entry)
    {
        if (!entry.mPowered || !entry.mRagdoll || (entry.mWeapon && entry.mWeapon->mAttached)
            || !entry.isHandToHandDrawn() || entry.mGuardActive)
            return;

        const bool leftOpen = entry.mLeftArm && entry.fistHandOpenForSweep(0);
        const bool rightOpen = entry.mRightArm && entry.fistHandOpenForSweep(1);
        if (!leftOpen && !rightOpen)
            return;

        JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
        const auto& lockInterface = mPhysicsSystem.GetBodyLockInterface();
        const bool beastClaws = RagdollCore::unarmedStanceProfile(entry.unarmedStance()).mClawSlashes;

        for (std::size_t side = 0; side < 2; ++side)
        {
            const bool open = side == 0 ? leftOpen : rightOpen;
            const auto& arm = side == 0 ? entry.mLeftArm : entry.mRightArm;
            if (!open || !entry.mSweepPrevFistValid[side] || !arm || arm->mHand >= entry.mRagdoll->getBodyCount())
                continue;

            const JPH::BodyID handId = entry.mRagdoll->getBodyId(arm->mHand);
            const JPH::BodyID shoulderId = entry.mRagdoll->getBodyId(arm->mShoulder);
            const JPH::RVec3 currHand = bodies.GetCenterOfMassPosition(handId);
            const JPH::RVec3 shoulderPos = bodies.GetCenterOfMassPosition(shoulderId);
            const JPH::RVec3 prevHand = entry.mSweepPrevFistPos[side];
            const JPH::Vec3 dispVec(currHand - prevHand);
            const float handDisp = dispVec.Length();
            const JPH::Vec3 linVel = bodies.GetLinearVelocity(handId);
            const JPH::Vec3 fromShoulder(currHand - shoulderPos);
            const float extension = fromShoulder.Length();
            const bool peakCommitted = entry.fistHandPeakCommitted(side);
            const float instSpeed = std::max({ handDisp / std::max(1e-4f, mPhysicsDt), linVel.Length(),
                (peakCommitted && extension >= 16.0f) ? 265.0f : 0.0f });
            if (handDisp < 1.0f && instSpeed < 95.0f)
                continue;

            const float actorYaw = entry.getPtr().getRefData().getPosition().rot[2];
            const JPH::Vec3 actorFwd(std::sin(actorYaw), std::cos(actorYaw), 0.0f);
            const JPH::Vec3 aimDir
                = (entry.getPtr() == MWMechanics::getPlayer() && entry.mSwingAimRayDirection.LengthSq() > 1e-6f)
                ? entry.mSwingAimRayDirection.Normalized()
                : fromShoulder.NormalizedOr(actorFwd);
            const JPH::Vec3 motionDir = handDisp > 1.0f ? (dispVec / handDisp) : linVel.NormalizedOr(aimDir);
            const JPH::Vec3 dir = (aimDir * 0.65f + motionDir * 0.35f).NormalizedOr(aimDir);
            const bool attackerCrouched = !entry.getPtr().isEmpty() && entry.getPtr().getClass().isActor()
                && entry.getPtr().getClass().getCreatureStats(entry.getPtr()).getStance(
                    MWMechanics::CreatureStats::Stance_Sneak);
            const bool groundPound = attackerCrouched && aimDir.GetZ() < -0.30f;
            const float radCardinal = groundPound ? 10.0f : 8.5f;
            const float radDiag = groundPound ? 7.2f : 6.0f;
            const float lookahead = groundPound ? 22.0f : 16.0f;
            // Generous 9-ray knuckle sphere cluster (extended slightly during crouched
            // downward ground-and-pound so punches connect cleanly with prone targets).
            JPH::Vec3 orthoA = dir.Cross(JPH::Vec3::sAxisZ());
            if (orthoA.LengthSq() < 1e-4f)
                orthoA = dir.Cross(JPH::Vec3::sAxisX());
            orthoA = orthoA.NormalizedOr(JPH::Vec3::sAxisX());
            const JPH::Vec3 orthoB = dir.Cross(orthoA).NormalizedOr(JPH::Vec3::sAxisZ());
            const std::array<JPH::Vec3, 9> offsets{
                JPH::Vec3::sZero(),
                orthoA * radCardinal,
                -orthoA * radCardinal,
                orthoB * radCardinal,
                -orthoB * radCardinal,
                (orthoA + orthoB) * radDiag,
                (orthoA - orthoB) * radDiag,
                (-orthoA + orthoB) * radDiag,
                (-orthoA - orthoB) * radDiag,
            };
            const JPH::RVec3 segBase = prevHand - JPH::RVec3(dir * 4.5f);
            const JPH::Vec3 segVec = JPH::Vec3(currHand - segBase) + dir * lookahead;
            if (segVec.LengthSq() < 1.0f)
                continue;

            auto& handCooldown = side == 0 ? entry.mLeftFistCooldown : entry.mRightFistCooldown;
            const std::uint64_t swingSerial = entry.mFistSwingSerial[side];
            if (swingSerial == 0)
                continue;
            constexpr float maxRangeSq = 160.0f * 160.0f;

            for (auto& [_, victimPtr] : mPassiveRagdolls)
            {
                if (!victimPtr || victimPtr.get() == &entry)
                    continue;
                PassiveRagdollEntry& victim = *victimPtr;
                if (!victim.mRagdoll || victim.getPtr().isEmpty())
                    continue;
                if (MWMechanics::isFriendlyPhysicalContact(entry.getPtr(), victim.getPtr()))
                    continue;
                if (std::find(entry.mWeaponContactVictimsStep.begin(), entry.mWeaponContactVictimsStep.end(),
                        victim.mSerial)
                    != entry.mWeaponContactVictimsStep.end())
                    continue;
                // Strictly one hit per punch swing serial per target (prevents long
                // punches from re-hitting once the short per-hand cooldown elapses).
                if (entry.mFistPaidSerial[side] == swingSerial && entry.mFistPaidTarget[side] == victim.mSerial)
                    continue;
                if (!handCooldown.allows(victim.mSerial, mJoltStepSerial))
                    continue;
                // Check physical pelvis distance in addition to reference position so
                // knocked-down ragdolls that tumbled away from their capsule stay hittable!
                const JPH::RVec3 victimRef = victim.mRagdoll->getReferencePosition();
                float minDistSq = static_cast<float>((victimRef - currHand).LengthSq());
                if (victim.mPelvisBodyIndex && *victim.mPelvisBodyIndex < victim.mRagdoll->getBodyCount())
                {
                    const JPH::RVec3 pelvisPos
                        = bodies.GetCenterOfMassPosition(victim.mRagdoll->getBodyId(*victim.mPelvisBodyIndex));
                    minDistSq = std::min(minDistSq, static_cast<float>((pelvisPos - currHand).LengthSq()));
                }
                if (minDistSq > maxRangeSq)
                    continue;

                const std::size_t bodyCount = victim.mRagdoll->getBodyCount();
                const bool guardPassed = victim.mCoverPassedBy == entry.mSerial
                    && mJoltStepSerial <= victim.mCoverPassedUntil;

                struct ShapeSample
                {
                    std::size_t mIndex;
                    JPH::BodyID mId;
                    JPH::TransformedShape mShape;
                };
                std::vector<ShapeSample> guardShapes;
                std::vector<ShapeSample> passiveShieldShapes;
                std::vector<ShapeSample> bodyShapes;
                guardShapes.reserve(2);
                passiveShieldShapes.reserve(1);
                bodyShapes.reserve(bodyCount);
                for (std::size_t i = 0; i < bodyCount; ++i)
                {
                    RagdollCore::FistSweepTargetPart part;
                    part.mIsWeapon = victim.mWeapon && i == victim.mWeapon->mWeaponBody;
                    part.mWeaponActive = victim.weaponActive();
                    part.mIsShield = victim.mShield && i == victim.mShield->mShieldBody;
                    part.mShieldActive = victim.shieldActive();
                    part.mGuardActive = victim.mGuardActive;
                    part.mGuardPassed = guardPassed;
                    const RagdollCore::FistSweepBucket bucket = RagdollCore::classifyFistSweepTarget(part);
                    if (bucket == RagdollCore::FistSweepBucket::Skip)
                        continue;
                    const JPH::BodyID id = victim.mRagdoll->getBodyId(i);
                    JPH::BodyLockRead lock(lockInterface, id);
                    if (!lock.Succeeded())
                        continue;
                    const JPH::TransformedShape ts = lock.GetBody().GetTransformedShape();
                    if (!ts.mShape)
                        continue;
                    if (bucket == RagdollCore::FistSweepBucket::Guard)
                        guardShapes.push_back({ i, id, ts });
                    else if (bucket == RagdollCore::FistSweepBucket::PassiveShield)
                        passiveShieldShapes.push_back({ i, id, ts });
                    else
                        bodyShapes.push_back({ i, id, ts });
                }

                bool foundHit = false;
                std::size_t hitBodyIndex = 0;
                JPH::BodyID hitBodyId;
                JPH::RVec3 hitPoint = JPH::RVec3::sZero();
                float bestFrac = 1.01f;

                const auto castBucket = [&](const std::vector<ShapeSample>& shapes) {
                    if (shapes.empty())
                        return;
                    for (const JPH::Vec3& off : offsets)
                    {
                        const JPH::RRayCast ray(segBase + JPH::RVec3(off), segVec);
                        for (const auto& sample : shapes)
                        {
                            JPH::RayCastResult hit;
                            if (sample.mShape.CastRay(ray, hit) && hit.mFraction >= 0.0f && hit.mFraction < bestFrac)
                            {
                                bestFrac = hit.mFraction;
                                hitBodyIndex = sample.mIndex;
                                hitBodyId = sample.mId;
                                hitPoint = segBase + JPH::RVec3(off + segVec * hit.mFraction);
                                foundHit = true;
                            }
                        }
                        if (foundHit && off.IsNearZero())
                            break;
                    }
                };
                // Priority 1: raised shields and guarded weapons.
                castBucket(guardShapes);
                // Priority 2: anatomical body capsules.
                if (!foundHit)
                    castBucket(bodyShapes);
                // Priority 3: lowered shield only after every knuckle ray missed the body.
                if (!foundHit)
                    castBucket(passiveShieldShapes);
                if (!foundHit)
                    continue;

                const JPH::Vec3 victimVel = bodies.GetPointVelocity(hitBodyId, hitPoint);
                const JPH::Vec3 relVel = dir * instSpeed - victimVel;
                const float speed = std::max(instSpeed, relVel.Length());
                if (speed < 95.0f)
                    continue;
                const JPH::Vec3 normal = relVel.LengthSq() > 1e-4f ? relVel.Normalized() : dir;
                const RagdollCore::AnatomicalRegion region = hitBodyIndex < victim.mBodyRegions.size()
                    ? victim.mBodyRegions[hitBodyIndex]
                    : RagdollCore::AnatomicalRegion::Unknown;

                RagdollCore::WoundContactSnapshot wound;
                wound.mKind = beastClaws ? RagdollCore::WoundKind::Slash : RagdollCore::WoundKind::Bruise;
                const JPH::Quat targetInv = bodies.GetRotation(hitBodyId).Conjugated();
                const JPH::RVec3 targetCom = bodies.GetCenterOfMassPosition(hitBodyId);
                JPH::Vec3 tangent = relVel - normal * relVel.Dot(normal);
                if (tangent.LengthSq() < 1e-4f)
                    tangent = normal.Cross(JPH::Vec3::sAxisZ());
                if (tangent.LengthSq() < 1e-4f)
                    tangent = JPH::Vec3::sAxisX();
                wound.mTargetLocalPoint = targetInv * JPH::Vec3(hitPoint - targetCom);
                wound.mTargetLocalNormal = targetInv * -normal;
                wound.mTargetLocalTangent = targetInv * tangent.Normalized();
                wound.mRelativeVelocity = relVel;

                const auto contactId = ++entry.mWeaponContactIdentity;
                entry.mPendingWeaponContacts.publish(RagdollCore::WeaponContactEvent(contactId, entry.mSerial,
                    std::optional(victim.mSerial), std::string{}, handId.GetIndexAndSequenceNumber(),
                    hitBodyId.GetIndexAndSequenceNumber(), entry.mCurrentContactPhysicsStep, entry.mSwingIdentity, true,
                    hitPoint, normal, speed, speed, 1.8f, static_cast<std::uint32_t>(hitBodyIndex), region,
                    victim.mSerial, wound));
                entry.mWeaponContactVictimsStep.push_back(victim.mSerial);
                Log(Debug::Info) << "RAGDOLL_SWEPT_FIST attacker=" << entry.getPtr().getCellRef().getRefId()
                                 << " victim=" << victim.getPtr().getCellRef().getRefId()
                                 << " hand=" << (side == 0 ? "left" : "right")
                                 << " region=" << RagdollCore::regionName(region) << " speed=" << speed
                                 << " disp=" << handDisp;
            }
        }
    }

    // The attack wheel's foe (roadmap 10-05, whiffs): for a body on hand
    // control, the nearest living powered body in front (within 200 units and
    // 60 deg of its facing, nearer and more central first). Its chest is what a
    // committed cut bends toward (stepHalfSwordControl, the cut plane).
    void PhysicsSystem::updateHscFoes()
    {
        for (auto& [ref, entryPtr] : mPassiveRagdolls)
        {
            PassiveRagdollEntry& entry = *entryPtr;
            entry.mHscFoe.reset();
            entry.mHscFoeGuardZone = -1;
            entry.mHscFoeBlade.reset();
            if (!entry.mHscActive || !entry.mPowered || !entry.mCurrentPhysicsPoseCaptured || !entry.mTorsoBodyIndex)
                continue;
            const auto chest = entry.mRagdoll->getWorldBodyPosition(entry.mCurrentPhysicsPose, *entry.mTorsoBodyIndex);
            const auto finite = [](JPH::RVec3Arg v) {
                return std::isfinite(v.GetX()) && std::isfinite(v.GetY()) && std::isfinite(v.GetZ());
            };
            if (!chest || !finite(*chest))
                continue;
            const float yaw = entry.getPtr().getRefData().getPosition().rot[2];
            const JPH::Vec3 facing(std::sin(yaw), std::cos(yaw), 0.0f);
            const MWWorld::Ptr self = entry.getPtr();
            const bool selfIsPlayer = self == MWMechanics::getPlayer();
            float best = std::numeric_limits<float>::max();
            for (auto& [otherRef, otherPtr] : mPassiveRagdolls)
            {
                const PassiveRagdollEntry& other = *otherPtr;
                // Keep living downed/unpowered ragdolls visible to both player
                // and NPC foe-aim so downward strikes stoop and reach cleanly
                // onto knocked-down or paralyzed targets on the ground.
                if (&other == &entry || !other.mCurrentPhysicsPoseCaptured || !other.mTorsoBodyIndex)
                    continue;
                const MWWorld::Ptr otherPtrRef = other.getPtr();
                if (otherPtrRef.isEmpty() || !otherPtrRef.getClass().isActor()
                    || otherPtrRef.getClass().getCreatureStats(otherPtrRef).isDead())
                    continue;
                // CROWD (user 10-09, groups): an NPC aims, turns and picks its
                // line only at someone it fights - an ally in front of it was
                // its "foe" in a crowd. The player keeps any body in front.
                if (crowdEnabled() && !selfIsPlayer && self.getClass().isActor()
                    && !self.getClass().getCreatureStats(self).getAiSequence().isInCombat(otherPtrRef))
                    continue;
                const auto otherChest
                    = other.mRagdoll->getWorldBodyPosition(other.mCurrentPhysicsPose, *other.mTorsoBodyIndex);
                // A body being placed (a duelist spawned at a hub reset) can
                // report a non-finite point: never aim at it (a NaN height went
                // through the cut plane into the arm's targets).
                if (!otherChest || !finite(*otherChest))
                    continue;
                const JPH::Vec3 delta(*otherChest - *chest);
                JPH::Vec3 flat = delta;
                flat.SetZ(0.0f);
                const float distance = flat.Length();
                const float selfThreatRank = !selfIsPlayer ? entry.aiThreatRank() : 0.0f;
                const float maxFoeDist = 200.0f + 260.0f * selfThreatRank;
                if (distance > maxFoeDist || delta.Length() > maxFoeDist + 15.0f)
                    continue;
                const float alignment = distance > 1.0f ? flat.Dot(facing) / distance : 1.0f;
                const bool overhead = delta.GetZ() > 25.0f && distance < 50.0f;
                const bool underfoot = delta.GetZ() < -25.0f && distance < 65.0f;
                if (alignment < ((overhead || underfoot) ? -0.15f : (distance < 85.0f ? 0.25f : 0.5f)))
                    continue;
                const float score = std::max(distance, 10.0f) * (2.0f - alignment);
                if (score < best)
                {
                    best = score;
                    entry.mHscFoe = *otherChest;
                    // AI_LEAD (user 10-09: "the enemies should have a much
                    // better hit rate on the player"): an NPC cuts where its foe
                    // will be when the blade arrives - the foe's ground velocity
                    // times the time left (`wind` seconds before the cut,
                    // `cut` in it). A strafe at a walk moved the target 50-100
                    // units in the 0.4-0.7 s from decision to contact.
                    // OPENMW_RAGDOLL_AI_LEAD = "wind, cut" seconds (0 = off).
                    static const auto aiLead_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
                        std::array<float, 2> value{ 0.0f, 0.0f };
                        if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_AI_LEAD"))
                            std::sscanf(text, "%f,%f", &value[0], &value[1]);
                        return value;
                    });
                    static const auto& aiLead = aiLead_tuned.get();
                    if ((aiLead[0] > 0.0f || aiLead[1] > 0.0f) && !selfIsPlayer && other.mPowered)
                    {
                        JPH::Vec3 velocity = mPhysicsSystem.GetBodyInterface().GetLinearVelocity(
                            other.mRagdoll->getBodyId(*other.mTorsoBodyIndex));
                        velocity.SetZ(0.0f);
                        const float maxLeadSpeed = 400.0f + 900.0f * selfThreatRank;
                        if (velocity.Length() > maxLeadSpeed)
                            velocity = velocity.Normalized() * maxLeadSpeed;
                        const bool cutting = entry.mAttackStage == decltype(entry.mAttackStage)::Cut;
                        entry.mHscFoe = *otherChest + JPH::RVec3(velocity * (cutting ? aiLead[1] : aiLead[0]));
                    }
                    else if (!selfIsPlayer && other.mPowered)
                    {
                        if (selfThreatRank > 0.0f)
                        {
                            JPH::Vec3 velocity = mPhysicsSystem.GetBodyInterface().GetLinearVelocity(
                                other.mRagdoll->getBodyId(*other.mTorsoBodyIndex));
                            velocity.SetZ(0.0f);
                            const float speed = velocity.Length();
                            const float maxTrackSpeed = 360.0f + 940.0f * selfThreatRank;
                            if (speed > maxTrackSpeed)
                                velocity *= (maxTrackSpeed / speed);
                            const bool inWind = entry.mAttackStage == decltype(entry.mAttackStage)::Wind;
                            const bool inCut = entry.mAttackStage == decltype(entry.mAttackStage)::Cut;
                            const auto& pace = entry.mWheel.lastPace();
                            float leadSec = RagdollCore::threatAimLeadSeconds(selfThreatRank, inWind,
                                entry.mAttackWind, inCut, entry.mAttackCut, pace.mWind, pace.mChamberHold, pace.mCut);
                            const float closingVel = distance > 1.0f ? (-velocity.Dot(flat) / distance) : 0.0f;
                            if (closingVel > 50.0f)
                                leadSec = std::min(leadSec, std::max(0.0f, (distance - 38.0f) / closingVel));
                            JPH::Vec3 offset = velocity * leadSec;
                            const float offLen = offset.Length();
                            const float maxOff = 110.0f + 260.0f * selfThreatRank;
                            if (offLen > maxOff)
                                offset *= (maxOff / offLen);
                            entry.mHscFoe = *otherChest + JPH::RVec3(offset);
                        }
                    }
                    // AI-02 item 4: what the foe guards with - its guard zone
                    // and its blade, from its chest in this body's frame.
                    entry.mHscFoeGuardZone = other.mGuardActive ? static_cast<int>(other.guardZone()) : -1;
                    entry.mHscFoeBlade.reset();
                    if (other.mWeapon && other.mWeapon->mAttached)
                        if (const auto blade
                            = other.mRagdoll->getWorldBodyPosition(other.mCurrentPhysicsPose, other.mWeapon->mWeaponBody))
                        {
                            const JPH::Vec3 rel(*blade - *otherChest);
                            const JPH::Vec3 right(std::cos(yaw), -std::sin(yaw), 0.0f);
                            entry.mHscFoeBlade = JPH::Vec3(rel.Dot(right), rel.Dot(facing), rel.GetZ());
                        }
                }
            }
            // Non-ragdoll creatures (rats, mudcrabs, nix-hounds, cliff racers,
            // scamps, alits, constructs): include their collision-body centre so
            // low beasts get full downward floor/stoop/lunge reach and airborne
            // flyers get upward reach and HUD hit-marks.
            for (const auto& [actorRef, actorObj] : mActors)
            {
                if (!actorObj || mPassiveRagdolls.contains(actorRef))
                    continue;
                const MWWorld::Ptr otherPtrRef = actorObj->getPtr();
                if (otherPtrRef.isEmpty() || otherPtrRef == self || !otherPtrRef.getClass().isActor()
                    || otherPtrRef.getClass().getCreatureStats(otherPtrRef).isDead())
                    continue;
                if (crowdEnabled() && !selfIsPlayer && self.getClass().isActor()
                    && !self.getClass().getCreatureStats(self).getAiSequence().isInCombat(otherPtrRef))
                    continue;
                const JPH::RVec3 creatureCentre = Misc::Convert::toJolt<JPH::RVec3>(actorObj->getCollisionObjectPosition());
                if (!finite(creatureCentre))
                    continue;
                const JPH::Vec3 delta(creatureCentre - *chest);
                JPH::Vec3 flat = delta;
                flat.SetZ(0.0f);
                const float distance = flat.Length();
                if (distance > 200.0f || delta.Length() > 215.0f)
                    continue;
                const float alignment = distance > 1.0f ? flat.Dot(facing) / distance : 1.0f;
                const bool overhead = delta.GetZ() > 25.0f && distance < 55.0f;
                if (alignment < (overhead ? -0.15f : (distance < 85.0f ? 0.25f : 0.5f)))
                    continue;
                const float score = std::max(distance, 10.0f) * (2.0f - alignment);
                if (score < best)
                {
                    best = score;
                    entry.mHscFoe = creatureCentre;
                    entry.mHscFoeGuardZone = -1;
                    entry.mHscFoeBlade.reset();
                }
            }
        }
    }


    void PhysicsSystem::endLodge(PassiveRagdollEntry& entry, const char* reason)
    {
        if (!entry.mLodge)
            return;
        Log(Debug::Info) << "RAGDOLL_LODGE end attacker=" << entry.getPtr().getCellRef().getRefId()
                         << " kind=" << RagdollCore::lodgeKindName(entry.mLodge->mKind) << " reason=" << reason
                         << " held=" << entry.mLastLodgeHeld << " deepest=" << entry.mLastLodgeDeepest
                         << " age=" << entry.mLodge->mAge + entry.mLodge->mClearAge;
        entry.mLodge.reset();
        entry.mLodgeDriveYield = 1.0f;
        entry.mContactLodgeVictim.store(0, std::memory_order_relaxed);
    }

    void PhysicsSystem::stepLodges(float dt)
    {
        const RagdollCore::LodgeSettings& settings = k2Lodge();
        static const auto steady_tuned = RagdollCore::tuned<bool>([] {
            return RagdollCore::tuningBool("OPENMW_RAGDOLL_K2_LODGE_STEADY", true);
        });
        const bool steady = steady_tuned.get();
        JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
        for (auto& [_, entryPtr] : mPassiveRagdolls)
        {
            PassiveRagdollEntry& entry = *entryPtr;
            if (!entry.mLodge)
                continue;
            auto& lodge = *entry.mLodge;
            const auto victim = std::find_if(mPassiveRagdolls.begin(), mPassiveRagdolls.end(),
                [&](const auto& candidate) { return candidate.second->mSerial == lodge.mVictimSerial; });
            if (!entry.mRagdoll || !entry.mWeapon || !entry.mWeapon->mAttached
                || entry.mWeapon->mWeaponBody >= entry.mRagdoll->getBodyCount() || victim == mPassiveRagdolls.end()
                || !victim->second->mRagdoll || lodge.mVictimBody >= victim->second->mRagdoll->getBodyCount())
            {
                endLodge(entry, "gone");
                continue;
            }
            const auto& weapon = *entry.mWeapon;
            const JPH::BodyID weaponId = entry.mRagdoll->getBodyId(weapon.mWeaponBody);
            const JPH::BodyID bodyId = victim->second->mRagdoll->getBodyId(lodge.mVictimBody);
            const JPH::Quat weaponTurn = bodies.GetRotation(weaponId);
            const JPH::Quat bodyTurn = bodies.GetRotation(bodyId);
            const JPH::RVec3 weaponCentre = bodies.GetCenterOfMassPosition(weaponId);
            const JPH::RVec3 entryPoint = bodies.GetCenterOfMassPosition(bodyId) + bodyTurn * lodge.mVictimPoint;
            // A stab is held on the blade's line (from the tip toward the
            // grip); a chop and a pass are measured on the way they went in.
            const bool stab = lodge.mKind == RagdollCore::LodgeKind::Stab;
            const JPH::Vec3 blade = weaponTurn * weapon.mBladeAxis;
            // The blade's own line runs through the weapon body's centre (the
            // hand's origin sits 6-8 u beside it).
            const JPH::RVec3 tip = weaponCentre + weaponTurn * (weapon.mBladeAxis * (0.5f * weapon.mLength));
            const JPH::RVec3 edgePoint = weaponCentre + weaponTurn * lodge.mWeaponPoint;
            const JPH::RVec3 point = stab ? entryPoint : edgePoint;
            RagdollCore::LodgeStepInput input;
            input.mOffset = stab ? JPH::Vec3(entryPoint - tip) : JPH::Vec3(edgePoint - entryPoint);
            input.mAxis = stab ? -blade : bodyTurn * lodge.mVictimAxis;
            const JPH::Vec3 weaponSpeed = bodies.GetPointVelocity(weaponId, point);
            const JPH::Vec3 bodySpeed = bodies.GetPointVelocity(bodyId, point);
            input.mRelativeVelocity = stab ? bodySpeed - weaponSpeed : weaponSpeed - bodySpeed;
            // The weapon is the arm's: its mass and some of the arm behind it.
            const auto& masses = victim->second->mRagdoll->getBodyMasses();
            const float bodyMass = lodge.mVictimBody < masses.size() ? std::max(0.5f, masses[lodge.mVictimBody]) : 5.0f;
            const float weaponMass = std::max(0.4f, weapon.mPhysicalMass) + std::max(0.0f, settings.mArmMass);
            input.mEffectiveMass = bodyMass * weaponMass / (bodyMass + weaponMass);
            input.mDepthMax = lodge.mDepthMax;
            input.mAge = lodge.mAge;
            input.mHold = lodge.mHold;
            input.mDt = dt;
            entry.mLodgeDriveYield = lodge.mClearing || lodge.mKind == RagdollCore::LodgeKind::Pass
                ? 1.0f : std::clamp(settings.mDriveYield, 0.05f, 1.0f);
            if (lodge.mClearing || lodge.mKind == RagdollCore::LodgeKind::Pass)
            {
                // No hold: the weapon goes through until it is out, or the
                // time is up (a blade still in a body then is the embed rule's).
                const float depth = input.mOffset.Dot(input.mAxis);
                (lodge.mClearing ? lodge.mClearAge : lodge.mAge) += dt;
                if (!lodge.mClearing && lodge.mAge >= lodge.mHold)
                    lodge.mClearing = true;
                else if (lodge.mClearing && (depth < -1.5f || lodge.mClearAge >= settings.mClearTime))
                    endLodge(entry, depth < -1.5f ? "clear" : "clear_time");
                continue;
            }
            if (steady && weaponId != bodyId && input.mAxis.LengthSq() > 1e-6f)
            {
                const std::array<JPH::BodyID, 2> pair{ weaponId, bodyId };
                JPH::BodyLockMultiRead lock(mPhysicsSystem.GetBodyLockInterface(), pair.data(), 2);
                const JPH::Body* weaponBody = lock.GetBody(0);
                const JPH::Body* victimBody = lock.GetBody(1);
                if (weaponBody != nullptr && victimBody != nullptr)
                {
                    const JPH::Vec3 axisDir = input.mAxis.Normalized();
                    input.mAlongPointMass = contactAxisEffectiveMass(*weaponBody, *victimBody, point, axisDir);
                    const float safeDt = dt > 1e-5f ? dt : 1.0f / 60.0f;
                    const float pull = std::clamp(settings.mPinPull, 0.0f, 1.0f);
                    const JPH::Vec3 off = input.mOffset - axisDir * input.mOffset.Dot(axisDir);
                    const JPH::Vec3 across
                        = input.mRelativeVelocity - axisDir * input.mRelativeVelocity.Dot(axisDir);
                    const JPH::Vec3 sidePush = off * (pull / safeDt) + across;
                    float sidePointMass = 0.0f;
                    const auto considerDirection = [&](const JPH::Vec3& v) {
                        const float lenSq = v.LengthSq();
                        if (lenSq > 1e-8f)
                        {
                            const float m = contactAxisEffectiveMass(
                                *weaponBody, *victimBody, point, v / std::sqrt(lenSq));
                            if (m > 0.0f && (sidePointMass <= 0.0f || m < sidePointMass))
                                sidePointMass = m;
                        }
                    };
                    considerDirection(sidePush);
                    considerDirection(across);
                    considerDirection(off);
                    input.mSidewaysPointMass = sidePointMass;
                }
            }
            const RagdollCore::LodgeStep step = RagdollCore::stepLodge(input, settings);
            lodge.mAge += dt;
            lodge.mDepth = step.mDepth;
            lodge.mDeepest = std::max(lodge.mDeepest, step.mDepth);
            entry.mLastLodgeDeepest = lodge.mDeepest;
            entry.mLastLodgeHeld = lodge.mAge;
            if (step.mRelease != RagdollCore::LodgeRelease::Held)
            {
                entry.mLastLodgeRelease = step.mRelease;
                Log(Debug::Info) << "RAGDOLL_LODGE release attacker=" << entry.getPtr().getCellRef().getRefId()
                                 << " kind=" << RagdollCore::lodgeKindName(lodge.mKind) << " reason="
                                 << RagdollCore::lodgeReleaseName(step.mRelease) << " held=" << lodge.mAge
                                 << " depth=" << step.mDepth << " deepest=" << lodge.mDeepest << " off_line="
                                 << step.mOffLine;
                entry.mLodgeDriveYield = 1.0f;
                if (step.mRelease == RagdollCore::LodgeRelease::Out)
                    endLodge(entry, "out");
                else
                    lodge.mClearing = true;
                continue;
            }
            if (!step.mImpulse.IsNearZero())
            {
                bodies.AddImpulse(stab ? bodyId : weaponId, step.mImpulse, point);
                bodies.AddImpulse(stab ? weaponId : bodyId, -step.mImpulse, point);
            }
        }
    }


    namespace
    {
        // SND-01 stage 1: the swing's whoosh follows the blade (user 11-01:
        // "only add sounds if they fit with the Morrowind sound design"). One
        // Morrowind swish per acceleration of the weapon's tip (the striking
        // hand bare-handed), measured against the body so running carries no
        // whoosh: it starts when the tip passes `on` x the weapon's full-swing
        // speed, follows the tip speed (volume and pitch, full at `top` x it)
        // while it plays and re-arms below `off` x it. SwishS for fists and
        // short blades, SwishL for two-handers, SwishM (Weapon Swish's file)
        // the rest; heavier weapons lower. It replaces the swish at a cut's
        // start and the one Morrowind's attack clip played at its release.
        // OPENMW_RAGDOLL_SWING_VOICE = "on,off,top" shares (unset or 0 = off:
        // the old swishes). Measured 11-01 (CLICK-02, CUT-01, CONNECT-01,
        // FIST-01): blows peak at 2-3x (dagger, fists) to 10-13x (claymore);
        // 1.8,0.7,4 gave one whoosh per blow, none running armed.
        std::array<float, 3> swingVoiceSettings()
        {
            static const auto settings_tuned = RagdollCore::tuned<std::array<float, 3>>([] {
                std::array<float, 3> value{ 0.0f, 0.7f, 4.0f };
                if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SWING_VOICE"))
                    std::sscanf(text, "%f,%f,%f", &value[0], &value[1], &value[2]);
                for (float& v : value)
                    if (!std::isfinite(v))
                        v = 0.0f;
                value[1] = std::clamp(value[1], 0.0f, value[0]);
                value[2] = std::max(value[2], value[0] + 0.1f);
                return value;
            });
            return settings_tuned.get();
        }

        bool swingVoiceEnabled()
        {
            return swingVoiceSettings()[0] > 0.0f;
        }

        void updateSwingVoice(PassiveRagdollEntry& entry, const MWWorld::Ptr& actor, float dt, JPH::BodyInterface& bodies)
        {
            MWBase::SoundManager& sounds = *MWBase::Environment::get().getSoundManager();
            entry.mSwingVoiceAge += dt;
            // The sound object is the sound manager's: touch it only while it plays.
            if (entry.mSwingVoice && (actor.isEmpty() || !sounds.getSoundPlaying(actor, entry.mSwingVoiceId)))
                entry.mSwingVoice = nullptr;
            if (actor.isEmpty() || !actor.getClass().isActor() || !entry.mPowered || !entry.mRagdoll
                || entry.mRagdoll->getBodyCount() == 0 || entry.rangedWeaponDrawn()
                || actor.getClass().getCreatureStats(actor).getDrawState() != MWMechanics::DrawState::Weapon)
            {
                entry.mSwingVoiceArmed = true;
                entry.mSwingVoicePeak = 0.0f;
                return;
            }
            MWWorld::Ptr weapon;
            if (actor.getClass().hasInventoryStore(actor))
            {
                MWWorld::InventoryStore& inventory = actor.getClass().getInventoryStore(actor);
                const auto equipped = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                if (equipped != inventory.end() && equipped->getType() == ESM::Weapon::sRecordId)
                    weapon = *equipped;
            }
            const float weight = weapon.isEmpty() ? 0.0f : weapon.getClass().getWeight(weapon);
            const float full = RagdollCore::swingQualityProfile(weight).mFullSpeed;
            // The tip against the body: the blade's travel less the root's,
            // plus its spin (trackDuelMotion's tip speed less the blade's).
            const float travel = entry.mDuelBladeVelocity.Length();
            const JPH::Vec3 root = bodies.GetLinearVelocity(entry.mRagdoll->getBodyId(0));
            const float speed = (entry.mDuelBladeVelocity - root).Length() + std::max(0.0f, entry.mDuelTipSpeed - travel);
            const auto settings = swingVoiceSettings();
            const float on = settings[0] * full;
            const float off = settings[1] * full;
            const float top = settings[2] * full;
            const float size = std::clamp((speed - on) / (top - on), 0.0f, 1.0f);
            const float heavy = std::clamp(1.15f - weight / 100.0f, 0.85f, 1.15f);
            const float gain = 0.45f + 0.55f * size;
            const float pitch = heavy * (0.85f + 0.45f * size);
            if (speed > off)
                entry.mSwingVoicePeak = std::max(entry.mSwingVoicePeak, speed);
            // Only a blow whooshes: the wheel's cut, a committed drag or a
            // punch. Wind-ups, returns and guard moves reached 1.3-2.7x full
            // and whooshed as often as the cuts (combat cases, 11-01); cuts
            // peak at 3-13x. A body off the wheel (vanilla attack clips) goes
            // by speed alone. One whoosh per swing: a claymore's long cut
            // wobbled across the threshold and whooshed 2-4 times (CLICK-02
            // claymore 33 whooshes, the longsword 9).
            const bool swung = entry.mHscActive && !entry.anyFistAttacking()
                && entry.mSwingVoiceSwing == entry.mSwingIdentity;
            const bool blow = !swung
                && (!entry.mHscActive || entry.mAttackStage == PassiveRagdollEntry::AttackStage::Cut
                    || entry.anyFistAttacking());
            if (entry.mSwingVoiceArmed && blow && speed > on && entry.mSwingVoiceAge > 0.12f)
            {
                static const ESM::RefId small = ESM::RefId::stringRefId("SwishS");
                static const ESM::RefId medium = ESM::RefId::stringRefId("SwishM");
                static const ESM::RefId large = ESM::RefId::stringRefId("SwishL");
                const ESM::RefId* id = &medium;
                if (weapon.isEmpty())
                    id = &small;
                else
                {
                    const ESM::RefId& type = weapon.get<ESM::Weapon>()->mBase->mData.mType;
                    if (type == ESM::WeaponType::ShortBladeOneHand)
                        id = &small;
                    else if (const ESM::WeaponType* info = MWMechanics::getWeaponType(type);
                             info && (info->mFlags & ESM::WeaponType::TwoHanded))
                        id = &large;
                }
                entry.mSwingVoice = sounds.playSound3D(actor, *id, gain, pitch);
                entry.mSwingVoiceId = *id;
                entry.mSwingVoiceSwing = entry.mSwingIdentity;
                entry.mSwingVoiceAge = 0.0f;
                entry.mSwingVoiceArmed = false;
            }
            else if (entry.mSwingVoice && entry.mSwingVoiceAge < 0.3f)
            {
                entry.mSwingVoice->setVolume(gain);
                entry.mSwingVoice->setPitch(pitch);
            }
            if (speed < off && entry.mSwingVoicePeak > 0.0f)
            {
                const bool didWhoosh = !entry.mSwingVoiceArmed;
                if (didWhoosh || PassiveRagdollEntry::verboseTelemetryEnabled())
                {
                    // One line per whoosh (or every motion past `off` when verbose telemetry is enabled).
                    Log(Debug::Info) << "RAGDOLL_SWING_VOICE actor=" << actor.getCellRef().getRefId()
                                     << " peak=" << entry.mSwingVoicePeak << " full=" << full << " on=" << on
                                     << " whoosh=" << didWhoosh << " hsc=" << entry.mHscActive;
                }
                entry.mSwingVoicePeak = 0.0f;
                entry.mSwingVoiceArmed = true;
            }
        }
    }

    void PhysicsSystem::updatePoweredAiStrikes()
    {
        updateGuardThreats();
        updateHscFoes();
        const MWWorld::Ptr player = MWMechanics::getPlayer();
        for (auto& [_, entry] : mPassiveRagdolls)
        {
            const MWWorld::Ptr attacker = entry->getPtr();
            // How far a body slid in its first 1.5 s dead (the dying shuffle).
            if (entry->mDeathWatchStart && entry->mRagdoll && entry->mRagdoll->getBodyCount() > 0
                && mJoltStepSerial - entry->mDeathWatchStep >= 90)
            {
                const JPH::RVec3 now
                    = mPhysicsSystem.GetBodyInterface().GetCenterOfMassPosition(entry->mRagdoll->getBodyId(0));
                JPH::Vec3 moved(now - *entry->mDeathWatchStart);
                const float vertical = moved.GetZ();
                moved.SetZ(0.0f);
                // Sunk (10-30 bookmark: "the npc body clipped through the floor
                // on death"): the deepest body centre under the collision
                // surface straight above it (units; negative = above it).
                float under = -1.0e9f;
                if (entry->mSurfaceQuery)
                    for (std::size_t i = 0; i < entry->mRagdoll->getBodyCount(); ++i)
                    {
                        const JPH::RVec3 centre
                            = mPhysicsSystem.GetBodyInterface().GetCenterOfMassPosition(entry->mRagdoll->getBodyId(i));
                        if (const auto hit = entry->mSurfaceQuery(
                                centre + JPH::RVec3(0.0, 0.0, 80.0), -JPH::Vec3::sAxisZ(), 160.0f))
                            under = std::max(under, static_cast<float>(hit->first.GetZ() - centre.GetZ()));
                    }
                Log(Debug::Info) << "RAGDOLL_DEATH_SLIDE actor=" << (attacker.isEmpty() ? std::string("?") : attacker.getCellRef().getRefId().serializeText())
                                 << " horizontal=" << moved.Length() << " vertical=" << vertical << " under=" << under;
                entry->mDeathWatchStart.reset();
            }
            // The first 4 s dead, drawn: the largest drag of the drawn body off
            // its physics place, and how far the actor moved (CORPSE_FOLLOW).
            if (entry->mDeathWatchActorStart && mJoltStepSerial - entry->mDeathWatchStep >= 240)
            {
                const float actorMoved = attacker.isEmpty() ? 0.0f
                    : (attacker.getRefData().getPosition().asVec3() - *entry->mDeathWatchActorStart).length();
                Log(Debug::Info) << "RAGDOLL_DEATH_DRAWN actor="
                                 << (attacker.isEmpty() ? std::string("?") : attacker.getCellRef().getRefId().serializeText())
                                 << " drawn_off=" << entry->mDeathDrawnOff << " body_off=" << entry->mDeathBodyOff
                                 << " actor_moved=" << actorMoved
                                 << " follow=" << corpseFollow();
                entry->mDeathWatchActorStart.reset();
            }
            // RAGDOLL_CORPSE_TRACE (corpseTrace): a corpse every 0.5 s for its
            // first 12 s limp. moved = the root body's horizontal travel since
            // the last line; actor_off = the actor (looting, saves) off the
            // root, horizontal; ref/phys/sim = the ragdoll reference, the
            // actor's physics and interpolated positions off the actor's own;
            // drawn_shift = the drawn pelvis's drift off its physics place
            // since the first line (what DEATH_DRAWN measures for 4 s).
            if (corpseTrace() && !entry->mPowered && entry->mRagdoll && entry->mRagdoll->getBodyCount() > 0
                && !attacker.isEmpty() && !isNetPuppetEntry(*entry))
            {
                struct CorpseSample
                {
                    std::uint64_t mFirstStep = 0, mLastStep = 0;
                    JPH::RVec3 mLastRoot;
                    std::optional<osg::Vec3f> mFirstOffset;
                };
                static std::map<std::uint64_t, CorpseSample> samples; // by entry serial
                const JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
                const JPH::RVec3 root = bodies.GetCenterOfMassPosition(entry->mRagdoll->getBodyId(0));
                auto [sample, fresh] = samples.try_emplace(entry->mSerial);
                if (fresh)
                    sample->second = CorpseSample{ mJoltStepSerial, mJoltStepSerial, root, std::nullopt };
                const std::uint64_t age = mJoltStepSerial - sample->second.mFirstStep;
                if (age <= 720 && (fresh || mJoltStepSerial - sample->second.mLastStep >= 30))
                {
                    float speed = 0.0f;
                    for (std::size_t i = 0; i < entry->mRagdoll->getBodyCount(); ++i)
                        speed = std::max(speed, bodies.GetLinearVelocity(entry->mRagdoll->getBodyId(i)).Length());
                    JPH::Vec3 moved(root - sample->second.mLastRoot);
                    moved.SetZ(0.0f);
                    const osg::Vec3f placed = attacker.getRefData().getPosition().asVec3();
                    const osg::Vec3f rootOsg = Misc::Convert::toOsg(root);
                    const float actorOff = std::hypot(placed.x() - rootOsg.x(), placed.y() - rootOsg.y());
                    const float refOff = (Misc::Convert::toOsg(entry->mRagdoll->getReferencePosition()) - placed).length();
                    float physOff = -1.0f, simOff = -1.0f;
                    if (const auto actor = mActors.find(attacker.mRef); actor != mActors.end())
                    {
                        physOff = (actor->second->getPhysicsPosition() - placed).length();
                        simOff = (actor->second->getInterpolatedPosition() - placed).length();
                    }
                    float drawnShift = -1.0f;
                    MWRender::Animation* animation = MWBase::Environment::get().getWorld()->getAnimation(attacker);
                    const osg::Node* rootBone = animation ? animation->getNode("bip01 pelvis") : nullptr;
                    const auto physical = entry->mRenderPosePrepared
                        ? entry->mRagdoll->getWorldBodyPosition(entry->mRenderPose, 0)
                        : std::nullopt;
                    if (rootBone && physical && !rootBone->getParentalNodePaths().empty())
                    {
                        const osg::Vec3f drawn
                            = osg::computeLocalToWorld(rootBone->getParentalNodePaths().front()).getTrans();
                        const osg::Vec3f offset
                            = drawn - Misc::Convert::toOsg(*physical - JPH::RVec3(entry->mRenderShift));
                        if (!sample->second.mFirstOffset)
                            sample->second.mFirstOffset = offset;
                        drawnShift = (offset - *sample->second.mFirstOffset).length();
                    }
                    Log(Debug::Info) << "RAGDOLL_CORPSE_TRACE actor=" << attacker.getCellRef().getRefId().serializeText()
                                     << " serial=" << entry->mSerial << " t=" << age * mPhysicsDt << " root="
                                     << root.GetX() << "," << root.GetY() << "," << root.GetZ()
                                     << " moved=" << moved.Length() << " speed_max=" << speed
                                     << " active=" << entry->mRagdoll->isActive() << " actor_off=" << actorOff
                                     << " ref=" << refOff << " phys=" << physOff << " sim=" << simOff
                                     << " drawn_shift=" << drawnShift << " drag_steps=" << entry->mDeathDragSteps
                                     << " follow=" << corpseFollow();
                    sample->second.mLastStep = mJoltStepSerial;
                    sample->second.mLastRoot = root;
                }
            }
            // DMG-04: skill as weapon control, for everyone who swings (the
            // player's tip controller included).
            if (entry->mPowered && !attacker.isEmpty() && attacker.getClass().isActor())
            {
                MWWorld::Ptr weapon;
                if (attacker.getClass().hasInventoryStore(attacker))
                {
                    MWWorld::InventoryStore& inventory = attacker.getClass().getInventoryStore(attacker);
                    const auto equipped = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                    if (equipped != inventory.end() && equipped->getType() == ESM::Weapon::sRecordId)
                        weapon = *equipped;
                }
                entry->mSwingStats.mControl = MWMechanics::physicalWeaponControl(attacker, weapon);
                entry->mControlWanderTime += mPhysicsDt;
            }
            // Fatigue for the swing (alpha 0.4 item 9): the ratio the tip
            // controller scales by, and the plain drags' cost - each half
            // circle of drag OPENMW_RAGDOLL_DRAG_FATIGUE of an attack's
            // fatigue (0 = off; committed strokes and clicks pay a full attack).
            if (!attacker.isEmpty() && attacker.getClass().isActor())
            {
                // Item 9: the rest of the swing's stats, once a frame (control above).
                const auto& attackerStats = attacker.getClass().getCreatureStats(attacker);
                const auto& fatigue = attackerStats.getFatigue();
                entry->mSwingStats.mFatigue = RagdollCore::fatigueRatio(fatigue.getCurrent(), fatigue.getModified());
                entry->mSwingStats.mStrength = attackerStats.getAttribute(ESM::Attribute::Strength).getModified();
                if (attacker.getClass().hasInventoryStore(attacker))
                    entry->mSwingStats.mSkill = entry->strikerSkill();
                static const auto dragCost_tuned = RagdollCore::tuned<float>([] {
                    const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_DRAG_FATIGUE");
                    return text ? static_cast<float>(std::atof(text)) : 0.7f;
                });
                static const auto& dragCost = dragCost_tuned.get();
                if (dragCost > 0.0f && entry->mDragTravel >= osg::PIf)
                {
                    MWWorld::Ptr weapon;
                    if (attacker.getClass().hasInventoryStore(attacker))
                    {
                        MWWorld::InventoryStore& inventory = attacker.getClass().getInventoryStore(attacker);
                        const auto equipped = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                        if (equipped != inventory.end() && equipped->getType() == ESM::Weapon::sRecordId)
                            weapon = *equipped;
                    }
                    const float before = attacker.getClass().getCreatureStats(attacker).getFatigue().getCurrent();
                    MWMechanics::applyFatigueLoss(attacker, weapon, dragCost * entry->mDragTravel / osg::PIf);
                    Log(Debug::Info) << "RAGDOLL_DRAG_FATIGUE actor=" << attacker.getCellRef().getRefId()
                                     << " travel=" << entry->mDragTravel << " fatigue=" << before << "->"
                                     << attacker.getClass().getCreatureStats(attacker).getFatigue().getCurrent();
                    entry->mDragTravel = 0.0f;
                }
            }
            // A committed swing whooshes like a vanilla attack.
            if (entry->mCommitSwishPlayed != entry->mCommitSwishRequests)
            {
                entry->mCommitSwishPlayed = entry->mCommitSwishRequests;
                if (!attacker.isEmpty() && attacker.getClass().isActor())
                {
                    // The whoosh follows the swing's size (user 2026-09-28): a
                    // bigger, faster stroke is louder and higher.
                    static const ESM::RefId weaponSwish = ESM::RefId::stringRefId("Weapon Swish");
                    const float size = std::clamp(entry->mCommitSwishSize, 0.0f, 1.0f);
                    if (!swingVoiceEnabled()) // SND-01: the swing voice whooshes instead
                        MWBase::Environment::get().getSoundManager()->playSound3D(
                            attacker, weaponSwish, 0.45f + 0.55f * size, 0.85f + 0.45f * size);
                    // A committed stroke is an attack: it costs a full attack's
                    // fatigue, like a click (slow positioning drags cost none).
                    MWWorld::Ptr weapon;
                    if (attacker.getClass().hasInventoryStore(attacker))
                    {
                        MWWorld::InventoryStore& inventory = attacker.getClass().getInventoryStore(attacker);
                        const auto equipped = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                        if (equipped != inventory.end() && equipped->getType() == ESM::Weapon::sRecordId)
                            weapon = *equipped;
                    }
                    // A chain that flowed pays less (HSC_CHAIN_FLOW; 1 otherwise).
                    MWMechanics::applyFatigueLoss(attacker, weapon, std::clamp(entry->mCommitFatigue, 0.2f, 1.0f));
                    // Bare-hand boxing exertion: vanilla applyFatigueLoss only charges
                    // weapon weight, so unarmed punches otherwise cost a flat ~2 fatigue
                    // regardless of jab vs full haymaker. Deduct physical boxing stamina
                    // scaled by mCommitFatigue (0.50 jab .. 2.60 full charge) and eased
                    // up to 25% by Hand-to-Hand skill, clamped >= 0 (never self-KOs).
                    if (weapon.isEmpty() && entry->isHandToHandDrawn())
                    {
                        const bool godmode = attacker == MWMechanics::getPlayer()
                            && MWBase::Environment::get().getWorld()->getGodModeState();
                        if (!godmode)
                        {
                            auto& aStats = attacker.getClass().getCreatureStats(attacker);
                            const float h2h01 = std::clamp(
                                attacker.getClass().getSkill(attacker, ESM::Skill::HandToHand) / 100.0f, 0.0f, 1.0f);
                            const float skillEase = 1.0f - 0.25f * h2h01;
                            const float extraExertion
                                = std::clamp(entry->mCommitFatigue, 0.40f, 2.80f) * 4.8f * skillEase;
                            MWMechanics::DynamicStat<float> fat = aStats.getFatigue();
                            fat.setCurrent(std::max(0.0f, fat.getCurrent() - extraExertion));
                            aStats.setFatigue(fat);
                        }
                    }
                }
            }
            if (swingVoiceEnabled())
                updateSwingVoice(*entry, attacker, mPhysicsDt, mPhysicsSystem.GetBodyInterface());
            const bool hasAttachedWeapon = entry->mWeapon && entry->mWeapon->mAttached;
            const bool unarmedHumanoidNpc = !hasAttachedWeapon && attacker.getClass().isNpc()
                && PassiveRagdollEntry::halfSwordFists()
                && (entry->isHandToHandDrawn() || entry->mAiGuardRaiseIn >= 0.0f || entry->mAiGuardLowerIn >= 0.0f);
            if (!entry->mPowered || attacker.isEmpty() || attacker == player || !attacker.getClass().isActor()
                || !entry->mRightArm || (!hasAttachedWeapon && !unarmedHumanoidNpc) || entry->rangedWeaponDrawn())
            {
                if (attacker != player && entry->mStrikeTrackActive)
                    entry->tickAiStrikeTrack(mFrameDt);
                entry->mAiStrikeActive = false;
                entry->mAiStrikePending = false;
                entry->mAiStrikeAimPoint.reset();
                continue;
            }
            entry->tickAiStrikeTrack(mFrameDt);
            if (entry->mAiStrikePending)
            {
                entry->mAiStrikePendingTime += mFrameDt; // real time, at any frame rate
                const bool inAttackStage = entry->mHscActive
                    && (entry->mAttackStage == PassiveRagdollEntry::AttackStage::Wind
                        || entry->mAttackStage == PassiveRagdollEntry::AttackStage::Cut);
                if (inAttackStage || entry->mAiStrikePendingTime > 0.45f)
                    entry->mAiStrikePending = false;
            }
            // Scripted puppets (the harness disables their AI) keep their
            // authored attacks: driving a physical swing for them changes how
            // the scripted scenarios balance and is not wanted there.
            if (const auto* controls = MWBase::Environment::get().getLuaManager()->getActorControls(attacker);
                controls && controls->mDisableAI != 0)
            {
                if (!entry->mAiStrikeActive)
                    continue;
                entry->mAiStrikeActive = false;
                entry->mAiStrikeAimPoint.reset();
            }
            const MWMechanics::CreatureStats& stats = attacker.getClass().getCreatureStats(attacker);
            updateAiGuard(*entry, attacker);
            if (!hasAttachedWeapon && !entry->isHandToHandDrawn())
            {
                entry->mAiStrikeActive = false;
                entry->mAiStrikeAimPoint.reset();
                continue;
            }
            // Vanilla hand speed: how fast the live attack animation moves the
            // hand. The physical arm should be driven at the same speed.
            if (entry->mRightArm && entry->mCurrentPhysicsPoseCaptured)
            {
                if (const auto animHand = entry->mRagdoll->getWorldBodyPosition(
                        entry->mMotorTargetPose, entry->mRightArm->mHand);
                    animHand && entry->mAiHandTraceSeeded && mPhysicsDt > 0.0f)
                {
                    entry->mAiAnimHandSpeed
                        = static_cast<float>((*animHand - entry->mAiLastAnimHand).Length()) / mPhysicsDt;
                    entry->mAiLastAnimHand = *animHand;
                }
                else if (animHand)
                {
                    entry->mAiLastAnimHand = *animHand;
                    entry->mAiHandTraceSeeded = true;
                }
                if (const auto physHand = entry->mRagdoll->getWorldBodyPosition(
                        entry->mCurrentPhysicsPose, entry->mRightArm->mHand))
                {
                    if (entry->mAiHandTraceSeeded && mPhysicsDt > 0.0f)
                        entry->mAiPhysicalHandSpeed
                            = static_cast<float>((*physHand - entry->mAiLastPhysHand).Length()) / mPhysicsDt;
                    entry->mAiLastPhysHand = *physHand;
                    if (const auto animHand = entry->mRagdoll->getWorldBodyPosition(
                            entry->mMotorTargetPose, entry->mRightArm->mHand))
                        entry->mAiHandTrackingError = static_cast<float>((*physHand - *animHand).Length());
                }
                if (entry->mLeftArm)
                {
                    const auto animOffHand = entry->mRagdoll->getWorldBodyPosition(
                        entry->mMotorTargetPose, entry->mLeftArm->mHand);
                    const auto physOffHand = entry->mRagdoll->getWorldBodyPosition(
                        entry->mCurrentPhysicsPose, entry->mLeftArm->mHand);
                    if (animOffHand && mPhysicsDt > 0.0f)
                    {
                        entry->mAiAnimOffHandSpeed = static_cast<float>(
                            (*animOffHand - entry->mAiLastAnimOffHand).Length()) / mPhysicsDt;
                        entry->mAiLastAnimOffHand = *animOffHand;
                    }
                    if (animOffHand && physOffHand)
                        entry->mAiOffHandTrackingError
                            = static_cast<float>((*physOffHand - *animOffHand).Length());
                }
            }
            // The strike window is the whole attack animation. The attack
            // input only covers the wind-up; the hand travels fastest in the
            // release and follow-through, and the arm has to keep its strike
            // authority through those or the punch never happens.
            const bool attackAnimation
                = MWBase::Environment::get().getMechanicsManager()->isAttackAnimationActive(attacker);
            // The NPC's own attack, for the tip controller (OPENMW_RAGDOLL_TIP_NPC):
            // the animation attack state is only published for the player, so
            // NPC tip strikes never launched (alpha 0.4 item 3).
            entry->mAiAttackIntent = stats.getAttackingOrSpell() || attackAnimation;
            std::optional<JPH::Vec3> strikeDirection;
            std::optional<JPH::RVec3> strikeAim;
            [[maybe_unused]] const PassiveRagdollEntry* nearestTarget = nullptr;
            [[maybe_unused]] float nearestTargetDistance = -1.0f;
            if ((stats.getAttackingOrSpell() || attackAnimation || entry->mAiStrikePending)
                && entry->mCurrentPhysicsPoseCaptured)
            {
                const auto shoulder = entry->mRagdoll->getWorldBodyPosition(
                    entry->mCurrentPhysicsPose, entry->mRightArm->mShoulder);
                if (shoulder)
                {
                    std::vector<MWWorld::Ptr> targets;
                    stats.getAiSequence().getCombatTargets(targets);
                    float bestDistance = std::numeric_limits<float>::max();
                    for (const MWWorld::Ptr& target : targets)
                    {
                        if (target.isEmpty() || target == attacker)
                            continue;
                        // Aim at the torso when it is a powered body, so a
                        // downed opponent is struck from above.
                        JPH::RVec3 aim
                            = Misc::Convert::toJolt<JPH::RVec3>(target.getRefData().getPosition().asVec3());
                        if (const auto foundTarget = mPassiveRagdolls.find(target.mRef);
                            foundTarget != mPassiveRagdolls.end()
                            && foundTarget->second->mTorsoBodyIndex
                            && foundTarget->second->mCurrentPhysicsPoseCaptured)
                        {
                            if (const auto torso = foundTarget->second->mRagdoll->getWorldBodyPosition(
                                    foundTarget->second->mCurrentPhysicsPose,
                                    *foundTarget->second->mTorsoBodyIndex))
                                aim = *torso;
                        }
                        const JPH::Vec3 offset = JPH::Vec3(aim - *shoulder);
                        const float distance = offset.Length();
                        if (distance > 1e-4f && distance < bestDistance)
                        {
                            bestDistance = distance;
                            strikeDirection = offset / distance;
                            strikeAim = aim;
                            const auto nearestEntry = mPassiveRagdolls.find(target.mRef);
                            if (nearestEntry != mPassiveRagdolls.end())
                                nearestTarget = nearestEntry->second.get();
                            nearestTargetDistance = distance;
                        }
                    }
                    if (bestDistance > 150.0f)
                        strikeDirection.reset();
                    if (strikeDirection)
                    {
                        // DMG-04: a less skilled fighter's aim wanders up to
                        // 40 units off the target at no control.
                        const auto [wanderSide, wanderUp] = entry->controlWander();
                        const float wander = RagdollCore::controlMissing(entry->mSwingStats.mControl) * 40.0f;
                        const JPH::Vec3 side = strikeDirection->Cross(JPH::Vec3::sAxisZ()).NormalizedOr(JPH::Vec3::sAxisX());
                        entry->mAiStrikeAimPoint = *strikeAim
                            + JPH::RVec3(side * (wander * wanderSide) + JPH::Vec3::sAxisZ() * (wander * wanderUp));
                    }
                    else
                        entry->mAiStrikeAimPoint.reset();                }
            }
#ifdef OPENMW_RAGDOLL_DEV_API
            if (RagdollCore::tuningText("OPENMW_RAGDOLL_AI_STRIKE_TRACE"))
            {
                static unsigned strikeTraceRows = 0;
                if (strikeTraceRows < 4000)
                {
                    ++strikeTraceRows;
                    Log(Debug::Info) << std::dec << std::setprecision(4)
                        << "RAGDOLL_AI_STRIKE attacker=" << attacker.getCellRef().getRefId()
                        << " attacking=" << stats.getAttackingOrSpell()
                        << " dir=" << (strikeDirection.has_value() ? 1 : 0)
                        << " active=" << entry->mAiStrikeActive
                        << " swinging=" << entry->mSwing.mSwinging
                        << " swing_speed=" << entry->mSwing.mVelocity.Length()
                        << " contacts=" << entry->mConsumedWeaponContactCount
                        << " strikes=" << entry->mConsumedWeaponStrikeCount
                        << " tgt_dist=" << nearestTargetDistance
                        << " anim_hand=" << entry->mAiAnimHandSpeed
                        << " phys_hand=" << entry->mAiPhysicalHandSpeed
                        << " hand_err=" << entry->mAiHandTrackingError
                        << " anim_lhand=" << entry->mAiAnimOffHandSpeed
                        << " lhand_err=" << entry->mAiOffHandTrackingError
                        << " attack_anim=" << attackAnimation
                        << " drive_vs_anim=" << [&] {
                               // How far the pose actually handed to the motors
                               // sits from the animation hand, and from the
                               // physical hand.
                               if (!entry->mAdaptedMotorTargetCaptured || !entry->mRightArm)
                                   return std::string("na");
                               const auto drive = entry->mRagdoll->getWorldBodyPosition(
                                   entry->mAdaptedMotorTargetPose, entry->mRightArm->mHand);
                               const auto anim = entry->mRagdoll->getWorldBodyPosition(
                                   entry->mMotorTargetPose, entry->mRightArm->mHand);
                               const auto phys = entry->mRagdoll->getWorldBodyPosition(
                                   entry->mCurrentPhysicsPose, entry->mRightArm->mHand);
                               if (!drive || !anim || !phys)
                                   return std::string("na");
                               std::ostringstream out;
                               out << JPH::Vec3(*drive - *anim).Length() << "/phys" << JPH::Vec3(*drive - *phys).Length();
                               return out.str();
                           }()
                        << " sh=" << [&] {
                               // error/clamp/frequency/damping/utilization per joint,
                               // from the previous step's drive.
                               std::ostringstream out;
                               const auto joint = [&](std::size_t body) {
                                   RagdollCore::MotorTargetTelemetry t;
                                   if (entry->mRagdoll->captureMotorTargetTelemetry(body, t))
                                   {
                                       out << t.mAngularError << '/' << t.mTargetClampDelta << '/'
                                           << t.mSpring.mFrequencyOrStiffness << '/' << t.mSpring.mDamping
                                           << "/w" << t.mTargetAngularVelocity.Length() << "/a"
                                           << (entry->mAnimationVelocity.count(body)
                                                   ? entry->mAnimationVelocity[body].mAngularVelocity.Length()
                                                   : -1.0f);
                                       if (t.mCurrentHingeAngle && t.mTargetHingeAngle)
                                           out << "/h" << *t.mCurrentHingeAngle << ':' << *t.mTargetHingeAngle << ':'
                                               << t.mHingeMinimum.value_or(0.0f) << ':' << t.mHingeMaximum.value_or(0.0f);
                                   }
                                   else
                                       out << "na";
                                   JPH::Vec3 impulse;
                                   float utilization = 0.0f;
                                   if (entry->mRagdoll->getMotorAngularImpulse(body, mPhysicsDt, impulse, utilization))
                                       out << "/u" << utilization;
                               };
                               joint(entry->mRightArm->mShoulder);
                               out << " fr=";
                               joint(entry->mRightArm->mFrame);
                               out << " el=";
                               joint(entry->mRightArm->mElbow);
                               out << " hd=";
                               joint(entry->mRightArm->mHand);
                               return out.str();
                           }()
                        << " swing_speed=" << entry->mSwing.mVelocity.Length()
                        << " reach_error=" << (entry->mRightArmTarget
                                ? entry->mRightArmTarget->mReachError : -1.0f)
                        << " target_d=" << (entry->mRightArmTarget
                                ? entry->mRightArmTarget->mReachWithoutShoulder : -1.0f);
                    if (nearestTarget && entry->mRightArm && nearestTarget->mTorsoBodyIndex
                        && entry->mCurrentPhysicsPoseCaptured && nearestTarget->mCurrentPhysicsPoseCaptured)
                    {
                        const auto hand = entry->mRagdoll->getWorldBodyPosition(
                            entry->mCurrentPhysicsPose, entry->mRightArm->mHand);
                        const auto torso = nearestTarget->mRagdoll->getWorldBodyPosition(
                            nearestTarget->mCurrentPhysicsPose, *nearestTarget->mTorsoBodyIndex);
                        if (hand && torso)
                            Log(Debug::Info) << "RAGDOLL_AI_STRIKE_HAND hand_torso="
                                << JPH::Vec3(*torso - *hand).Length();
                    }
                }
            }
#endif
            const bool hscClickPulse = entry->mHscActive;
            if (strikeDirection)
            {
                entry->mAiStrikeDirection = *strikeDirection;
                // The swing input moves the hand along the basis's "up" axis
                // (the second input axis), so the strike direction is passed
                // there and the first stroke pushes the hand out to the arm's
                // reach along it.
                const JPH::Vec3 lateral = strikeDirection->Cross(JPH::Vec3::sAxisZ());
                const JPH::Vec3 right
                    = lateral.LengthSq() > 1e-6f ? lateral.Normalized() : JPH::Vec3::sAxisX();
                const JPH::Vec3 forward = right.Cross(*strikeDirection).Normalized();
                // For HSC wheel NPCs, pulse held=true on the rising edge only so
                // WheelPlanner clicks into its physical windup on the next step
                // instead of sitting at Guard until Morrowind's clip finishes.
                // Under K2_THREAT (rank > 0), keep toggling a clean press->release
                // once the wheel reaches Guard so a busy recovery/guard never drops
                // the click into not_made.
                bool driveHeld = hscClickPulse ? !entry->mAiStrikeActive : true;
                if (hscClickPulse && entry->mAiStrikePending)
                {
                    // From the recovery too, the weapon's way back from a guard
                    // included: a fighter of skill 50 goes straight on into the
                    // cut, as the player does, and a lesser one's click waits
                    // for the guard by itself (it held for 0.43 s, 12-17).
                    if (entry->mWheel.stage() == RagdollCore::WheelStage::Guard
                        || entry->mWheel.stage() == RagdollCore::WheelStage::Recover)
                    {
                        if (!entry->mShield)
                            entry->mGuardActive = false;
                        // The press lasts until a physics step has seen it, and so does the
                        // release: above 60 frames a second the wheel saw one unbroken hold
                        // and never the click (12-17: at 120, a third of a strong enemy's
                        // attacks were not made).
                        driveHeld = entry->mSwingInput.mHeld ? entry->mNativeStrikePressLatch : !entry->mHscWasHeld;
                    }
                    else
                        driveHeld = false;
                }
                if (!driveRagdollWeaponSwing(attacker, true, Misc::Convert::toOsg(right),
                        Misc::Convert::toOsg(forward), Misc::Convert::toOsg(*strikeDirection),
                        0.0f, 0.0f, driveHeld, mPhysicsDt)
                    && !hscClickPulse)
                {
                    entry->mAiStrikeActive = false;
                    entry->mAiStrikeAimPoint.reset();
                }
                else
                    entry->mAiStrikeActive = true;
            }
            else if (entry->mAiStrikeActive && attackAnimation)
            {
                // The victim left the aiming range mid-swing. The attack
                // animation is still running, so the arm keeps following it
                // with the strike armed along the last direction.
                const JPH::Vec3 lateral = entry->mAiStrikeDirection.Cross(JPH::Vec3::sAxisZ());
                const JPH::Vec3 right
                    = lateral.LengthSq() > 1e-6f ? lateral.Normalized() : JPH::Vec3::sAxisX();
                const JPH::Vec3 forward = right.Cross(entry->mAiStrikeDirection).Normalized();
                const bool driveHeld = !hscClickPulse;
                if (!driveRagdollWeaponSwing(attacker, true, Misc::Convert::toOsg(right),
                        Misc::Convert::toOsg(forward), Misc::Convert::toOsg(entry->mAiStrikeDirection),
                        0.0f, 0.0f, driveHeld, mPhysicsDt)
                    && !hscClickPulse)
                {
                    entry->mAiStrikeActive = false;
                    entry->mAiStrikeAimPoint.reset();
                }
            }
            else if (entry->mAiStrikeActive)
            {
                const JPH::Vec3 lateral = entry->mAiStrikeDirection.Cross(JPH::Vec3::sAxisZ());
                const JPH::Vec3 right
                    = lateral.LengthSq() > 1e-6f ? lateral.Normalized() : JPH::Vec3::sAxisX();
                const JPH::Vec3 forward = right.Cross(entry->mAiStrikeDirection).Normalized();
                driveRagdollWeaponSwing(attacker, true, Misc::Convert::toOsg(right),
                    Misc::Convert::toOsg(forward), Misc::Convert::toOsg(entry->mAiStrikeDirection),
                    0.0f, 0.0f, false, mPhysicsDt);
                entry->mAiStrikeActive = false;
                entry->mAiStrikeAimPoint.reset();
            }
        }
    }

    // SHOVE-02 (K2_NPC_SHOVE, registry): an NPC fighting the player shoves
    // it (ragdollcore npcshove). Main thread: it reads the AI's combat.
    void PhysicsSystem::updateNpcShoves()
    {
        // K2_NPC_SHOVE, settled (was a switch, "1,0.35,0.12,4,0.3": on, with
        // NpcShoveSettings' own rates, cooldown and fatigue floor).
        static const std::optional<RagdollCore::NpcShoveSettings> settings = [] {
            RagdollCore::NpcShoveSettings value;
            value.mGuardRate = 0.25f;
            value.mCloseRate = 0.08f;
            value.mCooldown = 5.0f;
            value.mMinFatigue = 0.3f;
            return value;
        }();
        static auto last = std::chrono::steady_clock::now();
        const auto now = std::chrono::steady_clock::now();
        const float elapsed = std::clamp(std::chrono::duration<float>(now - last).count(), 0.0f, 0.25f);
        last = now;
        if (!(elapsed > 0.0f))
            return;
        const MWWorld::Ptr player = MWMechanics::getPlayer();
        if (player.isEmpty())
            return;
        std::vector<MWWorld::Ptr> shovers;
        {
            std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
            const auto foe = mPassiveRagdolls.find(player.mRef);
            if (foe == mPassiveRagdolls.end() || !foe->second->mPowered || !foe->second->mSituationKnown)
                return;
            // No shoves (including the get-up defensive shove) at a player who
            // is down, getting up, or less than 1 s back on their feet.
            if (foe->second->playerShoveProtected())
                return;
            for (auto& [ref, entry] : mPassiveRagdolls)
            {
                entry->mNpcShoveSince += elapsed;
                if (ref == player.mRef || !entry->mPowered || !entry->mSituationKnown)
                    continue;
                const MWWorld::Ptr ptr = entry->getPtr();
                if (ptr.isEmpty() || (!ptr.getClass().isNpc() && !entry->mLeftArm && !entry->mRightArm))
                    continue;
                auto& stats = ptr.getClass().getCreatureStats(ptr);
                if (stats.isDead() || !stats.getAiSequence().isInCombat(player))
                    continue;
                const float levelRank = std::clamp((static_cast<float>(stats.getLevel()) - 5.0f) / 25.0f, 0.0f, 1.0f);
                const bool hasShield = entry->shieldActive();
                RagdollCore::NpcShoveSettings actorSettings = *settings;
                actorSettings.mGuardRate *= (1.0f + 0.50f * levelRank) * (hasShield ? 1.15f : 1.0f);
                actorSettings.mCloseRate *= (1.0f + 0.60f * levelRank) * (hasShield ? 1.15f : 1.0f);
                actorSettings.mCooldown *= (1.0f - 0.30f * levelRank);
                actorSettings.mMinFatigue = std::max(0.20f, actorSettings.mMinFatigue - 0.08f * levelRank);
                if (hasShield && levelRank > 0.25f)
                {
                    actorSettings.mReach += 8.0f * levelRank;
                    actorSettings.mClose += 8.0f * levelRank;
                }
                const JPH::Vec3 d(foe->second->mSituationCom - entry->mSituationCom);
                const float flat = std::hypot(d.GetX(), d.GetY());
                const JPH::Vec3 facing = entry->reactionForward();
                RagdollCore::NpcShoveInput input;
                input.mDistance = flat;
                input.mFacing = flat > 1.0f ? (d.GetX() * facing.GetX() + d.GetY() * facing.GetY()) / flat : 0.0f;
                input.mFoeGuarding = foe->second->mGuardActive;
                input.mAttacking = entry->mAiStrikeActive || entry->mShoveArms > 0.0f;
                input.mFatigue = stats.getFatigue().getRatio();
                input.mStrength = stats.getAttribute(ESM::Attribute::Strength).getModified();
                input.mSinceLast = entry->mNpcShoveSince;
                // Get-up defensive shove: if an NPC just rose from a fall while
                // the player is crowding/attacking them, charge and shove them back
                // to reclaim space instead of eating free hits.
                // K2_GETUP_REACT: for NPCs, this counts as the same one reaction per fall
                // as get-up roll / strike-back (never both a shove and a roll or blow).
                const bool reactManaged = RagdollCore::getUpReactEnabled() && ptr.getClass().isNpc();
                const bool inGetUpShoveWindow = entry->mPgcSinceRecovery > 0.0f && entry->mPgcSinceRecovery < 1.25f;
                const bool getUpReactAlreadySpent = reactManaged && inGetUpShoveWindow
                    && entry->mGetUpReactState != PassiveRagdollEntry::GetUpReactState::Armed
                    && entry->mGetUpReactState != PassiveRagdollEntry::GetUpReactState::None;
                const bool justGotUp = inGetUpShoveWindow && flat < 80.0f && input.mFacing > 0.35f
                    && (!reactManaged || entry->mGetUpReactState == PassiveRagdollEntry::GetUpReactState::Armed);
                if (justGotUp && !input.mAttacking && input.mFatigue >= 0.15f)
                {
                    input.mSinceLast = std::max(input.mSinceLast, actorSettings.mCooldown);
                    input.mFoeGuarding = true;
                }
                input.mDt = elapsed;
                entry->mNpcShoveRoll = entry->mNpcShoveRoll * 6364136223846793005ull + 1442695040888963407ull
                    + entry->mSerial;
                input.mRoll = static_cast<float>((entry->mNpcShoveRoll >> 40) & 0xffffff) / 16777216.0f;
                bool wantShove = !getUpReactAlreadySpent && RagdollCore::npcShouldShove(input, actorSettings);
                if (!wantShove && !getUpReactAlreadySpent && entry->mNpcLastStrikeGuarded && foe->second->mGuardActive
                    && !input.mAttacking)
                {
                    const float threatRank = entry->aiThreatRank();
                    if (threatRank > 0.0f)
                    {
                        RagdollCore::ThreatGuardCounterInput ci;
                        ci.mRank = threatRank;
                        ci.mFoeGuarding = true;
                        ci.mFoeGuardZone = static_cast<int>(foe->second->guardZone());
                        ci.mLastStrikeGuarded = true;
                        ci.mLastGuardedAngle = entry->mNpcLastGuardedAngle;
                        ci.mPlannedAngle = entry->mNpcLastGuardedAngle;
                        ci.mDistance = flat;
                        ci.mFatigue = input.mFatigue;
                        ci.mSinceShove = entry->mNpcShoveSince;
                        ci.mRoll = input.mRoll;
                        if (RagdollCore::threatCounterRaisedGuard(ci).mAction
                            == RagdollCore::ThreatGuardCounter::Shove)
                        {
                            wantShove = true;
                            entry->mNpcLastStrikeGuarded = false;
                        }
                    }
                }
                if (wantShove)
                {
                    entry->mNpcShoveSince = 0.0f;
                    if (reactManaged && inGetUpShoveWindow
                        && entry->mGetUpReactState == PassiveRagdollEntry::GetUpReactState::Armed)
                    {
                        entry->mGetUpReactState = PassiveRagdollEntry::GetUpReactState::Shoved;
                        Log(Debug::Info) << "RAGDOLL_GETUP_REACT actor=" << ptr.getCellRef().getRefId()
                                         << " action=shove trigger=shove stage=standing"
                                         << " level=" << stats.getLevel() << " fatigue=" << input.mFatigue
                                         << " dist=" << static_cast<int>(flat);
                    }
                    shovers.push_back(ptr);
                    Log(Debug::Info) << "RAGDOLL_NPC_SHOVE actor=" << ptr.getCellRef().getRefId()
                                     << " level=" << stats.getLevel() << " shield=" << hasShield
                                     << " distance=" << flat << " guarding=" << input.mFoeGuarding
                                     << " fatigue=" << input.mFatigue;
                }
            }
        }
        for (const MWWorld::Ptr& ptr : shovers)
            shovePassiveRagdoll(ptr);
    }


    RagdollCore::BareHandDefenseResult PhysicsSystem::evaluateBareHandDefense(
        const MWWorld::ConstPtr& victim, const MWWorld::ConstPtr& attacker, const BareHandDefenseQuery& query)
    {
        RagdollCore::BareHandDefenseResult res;
        const auto found = mPassiveRagdolls.find(victim.mRef);
        if (found == mPassiveRagdolls.end())
            return res;
        PassiveRagdollEntry& entry = *found->second;
        if (!entry.mPowered || !entry.mGuardActive || entry.mShield || !entry.canBareHandGuard())
            return res;

        float facingDot = 1.0f;
        osg::Vec3f awayDir(0.0f, 1.0f, 0.0f);
        if (!attacker.isEmpty())
        {
            const osg::Vec3f vPos = victim.getRefData().getPosition().asVec3();
            const osg::Vec3f aPos = attacker.getRefData().getPosition().asVec3();
            osg::Vec2f toAttacker(aPos.x() - vPos.x(), aPos.y() - vPos.y());
            if (toAttacker.length2() > 1e-4f)
            {
                toAttacker.normalize();
                const float yaw = victim.getRefData().getPosition().rot[2];
                const osg::Vec2f fwd(std::sin(yaw), std::cos(yaw));
                facingDot = fwd * toAttacker;
                awayDir = osg::Vec3f(toAttacker.x(), toAttacker.y(), 0.12f);
                awayDir.normalize();
            }
        }

        const std::uint64_t step = query.mPhysicsStep > 0 ? query.mPhysicsStep : mJoltStepSerial;
        const bool timedWindow = step >= entry.mGuardStartPhysicsStep
            && (step - entry.mGuardStartPhysicsStep) <= 18;
        const MWWorld::Ptr victimPtr = entry.getPtr();
        float h2hSkill01 = 0.35f;
        float fatigueRatio = 1.0f;
        if (!victimPtr.isEmpty() && victimPtr.getClass().isActor())
        {
            h2hSkill01 = std::clamp(
                victimPtr.getClass().getSkill(victimPtr, ESM::Skill::HandToHand) / 100.0f, 0.0f, 1.0f);
            fatigueRatio = std::clamp(
                victimPtr.getClass().getCreatureStats(victimPtr).getFatigue().getRatio(), 0.0f, 1.0f);
        }

        RagdollCore::BareHandDefenseInput in;
        in.mGuardActive = entry.mGuardActive;
        in.mTimedWindow = timedWindow;
        in.mPalmOutcome = query.mPalmOutcome;
        in.mPalmDamageScale = query.mPalmDamageScale;
        in.mPalmKnock = query.mPalmKnock;
        in.mPalmOpen = query.mPalmOpen;
        in.mFacingDot = facingDot;
        in.mIncomingUnarmed = query.mIncomingUnarmed;
        in.mIncomingBodyShot = query.mIncomingBodyShot;
        in.mIncomingHeavy = query.mIncomingHeavy;
        in.mIncomingSpeed = query.mIncomingSpeed;
        in.mH2hSkill01 = h2hSkill01;
        in.mStancePalmBonus = RagdollCore::unarmedStanceProfile(entry.unarmedStance()).mPalmParryBonus;
        in.mFatigueRatio = fatigueRatio;
        in.mCurrentStrain = entry.mArmStrain.strain();
        in.mWeaponWeight = query.mWeaponWeight;
        in.mTwoHanded = query.mTwoHanded;

        res = RagdollCore::resolveBareHandDefense(in);
        if (!res.mHandled)
            return res;

        const bool victimIsPlayer = !victimPtr.isEmpty() && victimPtr == MWMechanics::getPlayer();
        MWWorld::Ptr attackerPtr;
        PassiveRagdollEntry* attEntry = nullptr;
        if (!attacker.isEmpty())
        {
            if (const auto attFound = mPassiveRagdolls.find(attacker.mRef); attFound != mPassiveRagdolls.end())
            {
                attEntry = attFound->second.get();
                attackerPtr = attEntry->getPtr();
            }
        }

        // Accumulate arm strain on held shell blocks & guard-breaking impacts
        // (for both NPCs and player so holding RMB endlessly against heavy blows cracks the shell).
        if (res.mStrainCost > 0.0f)
        {
            const auto& strainCfg = PassiveRagdollEntry::armStrainSettings();
            if (strainCfg.on())
            {
                const float ratio = res.mStrainCost / std::max(0.05f, strainCfg.mPerClash);
                const float share = victimIsPlayer ? std::max(0.75f, strainCfg.mPlayer) : 1.0f;
                const bool spentNow = entry.mArmStrain.takeClash(ratio, share, strainCfg);
                if (spentNow)
                    res.mBreaksGuard = true;
            }
        }

        MWBase::SoundManager* soundMgr = MWBase::Environment::get().getSoundManager();
        if (res.mOutcome == RagdollCore::BareHandDefenseOutcome::TimedDeflect)
        {
            if (step == 0 || step >= entry.mPalmDeflectStep + 6)
            {
                entry.mPalmDeflectStep = step;
                ++entry.mPalmParries;
                entry.mPalmParry.met();
                int parrySide = entry.mPalmParry.palm();
                if (parrySide < 0 && query.mPushAsideDir)
                {
                    const float yaw = victim.getRefData().getPosition().rot[2];
                    const osg::Vec3f vRight(std::cos(yaw), -std::sin(yaw), 0.0f);
                    parrySide = ((*query.mPushAsideDir) * vRight) < 0.0f ? 0 : 1;
                }
                entry.mFistPlanner.triggerParryDeflect(parrySide >= 0 ? parrySide : 0);
            }
            entry.mH2hCounterWindow = std::max(entry.mH2hCounterWindow, res.mCounterWindow);
            if (!victimPtr.isEmpty() && !attackerPtr.isEmpty())
                payBlockFatigue(victimPtr, attackerPtr, std::clamp(query.mIncomingSpeed / 1000.0f, 0.1f, 0.7f));
            if (res.mAwardH2hXp && victimIsPlayer)
                victimPtr.getClass().skillUsageSucceeded(
                    victimPtr, ESM::Skill::HandToHand, ESM::Skill::Weapon_SuccessfulHit);
            if (soundMgr)
            {
                static const ESM::RefId slapSound = ESM::RefId::stringRefId("Hand To Hand Hit 2");
                soundMgr->playSound3D(victim, slapSound, 0.96f, 1.25f);
                if (!query.mIncomingUnarmed && !attacker.isEmpty())
                {
                    static const ESM::RefId steelClink = ESM::RefId::stringRefId("Light Armor Hit");
                    soundMgr->playSound3D(attacker, steelClink, 0.55f, 1.28f);
                }
            }
            if (attEntry)
            {
                attEntry->mClashLockout = std::max(attEntry->mClashLockout, res.mAttackerLockout);
                attEntry->mClashLockoutPeak = std::max(attEntry->mClashLockoutPeak, res.mAttackerLockout);
                const JPH::Vec3 aside = query.mPushAsideDir
                    ? Misc::Convert::toJolt<JPH::Vec3>(*query.mPushAsideDir).NormalizedOr(JPH::Vec3::sAxisX())
                    : JPH::Vec3(awayDir.x(), awayDir.y(), 0.20f).NormalizedOr(JPH::Vec3::sAxisY());
                attEntry->beginHscKnock(aside * res.mWeaponKnock, true);
                if (!query.mIncomingUnarmed && attEntry->mWeapon && attEntry->mWeapon->mAttached
                    && attEntry->mRagdoll && attEntry->mWeapon->mWeaponBody < attEntry->mRagdoll->getBodyCount())
                {
                    JPH::BodyInterface& bi = mPhysicsSystem.GetBodyInterface();
                    const JPH::BodyID wid = attEntry->mRagdoll->getBodyId(attEntry->mWeapon->mWeaponBody);
                    if (bi.GetMotionType(wid) == JPH::EMotionType::Dynamic)
                        bi.AddLinearVelocity(wid, aside * 260.0f);
                }
                if (res.mAttackerPushImpulse > 0.0f && !attacker.isEmpty())
                {
                    const osg::Vec3f aPos = attacker.getRefData().getPosition().asVec3();
                    applyCombatReactionAtPoint(attacker, nextCombatReactionId(), awayDir * res.mAttackerPushImpulse,
                        query.mContactPoint.value_or(aPos + osg::Vec3f(0.0f, 0.0f, 55.0f)));
                }
            }
        }
        else if (res.mBreaksGuard || res.mOutcome == RagdollCore::BareHandDefenseOutcome::GuardBreak)
        {
            entry.mGuardActive = false;
            entry.mClashLockout = std::max(entry.mClashLockout, 0.45f);
            entry.mClashLockoutPeak = std::max(entry.mClashLockoutPeak, 0.45f);
            if (!victimPtr.isEmpty() && !attackerPtr.isEmpty())
                payBlockFatigue(victimPtr, attackerPtr, 0.85f);
            if (soundMgr)
            {
                static const ESM::RefId breakSound = ESM::RefId::stringRefId("Hand To Hand Hit 2");
                soundMgr->playSound3D(victim, breakSound, 0.95f, 0.72f);
            }
        }
        else if (res.mOutcome == RagdollCore::BareHandDefenseOutcome::ShellBlock)
        {
            if (!victimPtr.isEmpty() && !attackerPtr.isEmpty())
                payBlockFatigue(victimPtr, attackerPtr, 0.35f);
            if (soundMgr)
            {
                static const ESM::RefId shellSound = ESM::RefId::stringRefId("Hand To Hand Hit");
                soundMgr->playSound3D(victim, shellSound, 0.85f, 0.78f);
            }
            // Subtle damped forearm recoil so blocked punches feel weighty.
            if (entry.mRagdoll && entry.mTorsoBodyIndex && *entry.mTorsoBodyIndex < entry.mRagdoll->getBodyCount())
            {
                JPH::BodyInterface& bi = mPhysicsSystem.GetBodyInterface();
                const JPH::BodyID tid = entry.mRagdoll->getBodyId(*entry.mTorsoBodyIndex);
                if (bi.GetMotionType(tid) == JPH::EMotionType::Dynamic)
                    bi.AddLinearVelocity(tid, JPH::Vec3(-awayDir.x(), -awayDir.y(), 0.0f) * 28.0f);
            }
        }

        Log(Debug::Info) << "RAGDOLL_BARE_DEFENSE victim=" << victim.getCellRef().getRefId()
                         << " attacker=" << (attacker.isEmpty() ? std::string("none") : attacker.getCellRef().getRefId().serializeText())
                         << " outcome=" << RagdollCore::bareHandDefenseOutcomeName(res.mOutcome)
                         << " unarmed=" << query.mIncomingUnarmed << " body=" << query.mIncomingBodyShot
                         << " heavy=" << query.mIncomingHeavy << " dmg_scale=" << res.mDamageScale
                         << " strain=" << entry.mArmStrain.strain() << " breaks=" << res.mBreaksGuard;
        return res;
    }

    bool PhysicsSystem::consumeH2hCounterBonus(const MWWorld::ConstPtr& attacker)
    {
        const auto found = mPassiveRagdolls.find(attacker.mRef);
        if (found == mPassiveRagdolls.end())
            return false;
        if (found->second->mH2hCounterWindow > 0.0f)
        {
            found->second->mH2hCounterWindow = 0.0f;
            return true;
        }
        return false;
    }


    // REACT-02: a blow delivered by a test straight to the reaction entry
    // point (applyBlowReaction), as if `mass` units of weapon struck the
    // named body at `speed` u/s along `direction` and paid `damage`; the
    // reaction impulse is priced the way combat.cpp prices a weapon blow
    // (damage x reaction per damage x the region's reaction scale).
    namespace
    {
        // SHOVE-01 (user 10-29: a shove on a double right click; then "make
        // shove push much less, make the force depend on how many times the
        // player clicked the RMB quickly ... drive the player forward a bit and
        // take a stamina hit, make all of these scale with stats").
        // OPENMW_RAGDOLL_SHOVE = "on, reach u, cone deg, speed u/s, mass kg,
        // hands s, cooldown s, fatigue, lunge s, power per click, extra clicks":
        // the body shoved is the nearest one whose centre of mass is within
        // `reach` (flat) and `cone` of the facing; the push is a blow on its
        // chest of `speed` x `mass` x Strength / 50 (0.6-1.4) x (1 + `power
        // per click` for each rapid right click after the double click, up to
        // `extra clicks`), x 0.6 into a raised guard. It lands when a hand
        // gets to the chest (not before 0.15 s, so the clicks count), at most
        // `hands` s after. The shover lunges forward (its own walk) for `lunge`
        // x (0.6 + Agility / 100) s (0.15-0.5), 0.08 s more a click; it costs
        // `fatigue` x (1.4 - Endurance / 100) (0.6-1.4), again for each click.
        // SHOVE-03 (OPENMW_RAGDOLL_SHOVE_PATH, on in the code; see
        // PassiveRagdollEntry::ShovePathSettings): the shove and the shield
        // bash are a wind-up, a strike and a recover (RagdollCore::shovePath).
        // The lunge then starts with the strike, and the push lands when a
        // hand gets to the chest with the strike under way, at the strike's
        // end at the latest (`hands` is not read). Its first value 0 = all of
        // the above as written: the hands straight to the chest.
        struct ShoveSettings
        {
            bool mOn = true;
            float mReach = 90.0f, mCone = 62.0f, mSpeed = 95.0f, mMass = 9.5f;
            float mHands = 0.35f, mCooldown = 0.8f, mFatigue = 10.0f;
            float mLunge = 0.25f, mPowerPerClick = 0.20f;
            int mExtraClicks = 1;
        };
        const ShoveSettings& shoveSettings()
        {
            static const auto value_tuned = RagdollCore::tuned<ShoveSettings>([] {
                ShoveSettings value;
                if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_SHOVE"))
                {
                    float on = 1.0f, extra = 1.0f;
                    std::sscanf(text, "%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f", &on, &value.mReach, &value.mCone,
                        &value.mSpeed, &value.mMass, &value.mHands, &value.mCooldown, &value.mFatigue, &value.mLunge,
                        &value.mPowerPerClick, &extra);
                    value.mOn = on > 0.0f;
                    value.mExtraClicks = std::clamp(static_cast<int>(extra), 0, 5);
                }
                return value;
            });
            return value_tuned.get();
        }

        std::optional<std::uint32_t> chestBody(const PassiveRagdollEntry& entry)
        {
            for (std::size_t i = 0; i < entry.mBodyRegions.size(); ++i)
                if (entry.mBodyRegions[i] == RagdollCore::AnatomicalRegion::Chest && !entry.isDetachedWeaponBody(i)
                    && i < entry.mRagdoll->getBodyCount())
                    return static_cast<std::uint32_t>(i);
            return std::nullopt;
        }
    }

    bool PhysicsSystem::shovePassiveRagdoll(const MWWorld::ConstPtr& ptr)
    {
        const ShoveSettings& s = shoveSettings();
        if (!s.mOn)
            return false;
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return false;
        PassiveRagdollEntry& entry = *found->second;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        const MWWorld::Ptr actor = entry.getPtr();
        auto& stats = actor.getClass().getCreatureStats(actor);
        const auto attribute = [&](ESM::RefId id) { return stats.getAttribute(id).getModified(); };
        // The stamina a push costs: less with Endurance.
        const float cost = s.mFatigue * std::clamp(1.4f - attribute(ESM::Attribute::Endurance) / 100.0f, 0.6f, 1.4f);
        const auto spend = [&] {
            if (!(cost > 0.0f))
                return;
            auto fatigue = stats.getFatigue();
            fatigue.setCurrent(fatigue.getCurrent() - cost);
            stats.setFatigue(fatigue);
        };
        // A rapid click while the hands are on their way: more power.
        for (PendingShove& pending : mGameplay->mPendingShoves)
            if (pending.mShover == ptr.mRef)
            {
                if (pending.mExtraClicks >= s.mExtraClicks)
                    return true;
                ++pending.mExtraClicks;
                spend();
                // (SHOVE-03: a lunge still waiting for the strike grows instead.)
                (entry.mShoveLunge > 0.0f ? entry.mShoveLunge : entry.mSoftRootStumbleTime) += 0.08f;
                Log(Debug::Info) << "RAGDOLL_SHOVE_POWER actor=" << ptr.getCellRef().getRefId()
                                 << " clicks=" << pending.mExtraClicks << " power="
                                 << 1.0f + s.mPowerPerClick * static_cast<float>(pending.mExtraClicks);
                return true;
            }
        if (!entry.mPowered || !entry.mSituationKnown || entry.mShoveCooldown > 0.0f || entry.mShoveArms > 0.0f)
            return false;
        const JPH::Vec3 facing = entry.reactionForward();
        const float cone = std::cos(s.mCone * 3.14159265f / 180.0f);
        const MWWorld::LiveCellRefBase* best = nullptr;
        // A runner's hands land where the run has carried them (the push lands about
        // 0.27 s after the click): the reach leads by 0.2 s of the shover's own speed
        // along its facing, at most 90 u (SHOVE-RUN: a shove asked 86 u out at 294 u/s
        // found nobody in reach).
        const float runLead = std::clamp(
            0.2f * (entry.mSituationVelocity.GetX() * facing.GetX() + entry.mSituationVelocity.GetY() * facing.GetY()),
            0.0f, 90.0f);
        float nearest = s.mReach + runLead;
        for (const auto& [ref, other] : mPassiveRagdolls)
        {
            if (other.get() == &entry || !other->mPowered || !other->mSituationKnown)
                continue;
            const MWWorld::Ptr otherPtr = other->getPtr();
            if (otherPtr.isEmpty() || !otherPtr.getClass().isActor()
                || otherPtr.getClass().getCreatureStats(otherPtr).isDead())
                continue;
            if (actor != MWMechanics::getPlayer() && MWMechanics::isFriendlyPhysicalContact(actor, otherPtr))
                continue;
            if (actor != MWMechanics::getPlayer() && other->playerShoveProtected())
                continue;
            const JPH::Vec3 d(other->mSituationCom - entry.mSituationCom);
            const float flat = std::hypot(d.GetX(), d.GetY());
            if (flat < 1.0f || flat > nearest || std::abs(d.GetZ()) > 60.0f
                || (d.GetX() * facing.GetX() + d.GetY() * facing.GetY()) / flat < cone)
                continue;
            nearest = flat;
            best = ref;
        }
        // Also target living non-ragdoll creatures (or unpowered actors) within bash/shove reach.
        for (const auto& [ref, otherActor] : mActors)
        {
            if (!otherActor || ref == ptr.mRef)
                continue;
            if (const auto ragIt = mPassiveRagdolls.find(ref);
                ragIt != mPassiveRagdolls.end() && ragIt->second && ragIt->second->mPowered)
                continue;
            const MWWorld::Ptr otherPtr = otherActor->getPtr();
            if (otherPtr.isEmpty() || !otherPtr.getClass().isActor()
                || otherPtr.getClass().getCreatureStats(otherPtr).isDead())
                continue;
            if (actor != MWMechanics::getPlayer() && MWMechanics::isFriendlyPhysicalContact(actor, otherPtr))
                continue;
            const osg::Vec3f centre = otherActor->getCollisionObjectPosition();
            const osg::Vec3f half = otherActor->getHalfExtents();
            const float bodyRadius = std::clamp(std::max(half.x(), half.y()) * 0.65f, 0.0f, 55.0f);
            const JPH::Vec3 d(Misc::Convert::toJolt<JPH::RVec3>(centre) - entry.mSituationCom);
            const float flat = std::hypot(d.GetX(), d.GetY());
            const float effDist = std::max(1.0f, flat - bodyRadius);
            if (flat < 1.0f || effDist > nearest || std::abs(d.GetZ()) > std::max(65.0f, half.z() + 35.0f)
                || (d.GetX() * facing.GetX() + d.GetY() * facing.GetY()) / flat < cone)
                continue;
            nearest = effDist;
            best = ref;
        }
        if (!best)
        {
            Log(Debug::Info) << "RAGDOLL_SHOVE actor=" << ptr.getCellRef().getRefId() << " target=- (nobody in reach)";
            // High-risk / high-reward shove whiff: overcommitting into empty air
            // spends stamina, lunges you forward off-balance, and briefly opens guard.
            spend();
            entry.mSoftRootStumbleDirection = facing;
            entry.mSoftRootStumbleTime = std::max(entry.mSoftRootStumbleTime,
                std::clamp(s.mLunge * 1.45f * (1.25f - attribute(ESM::Attribute::Agility) / 200.0f), 0.26f, 0.55f));
            entry.mGuardActive = false;
            entry.mWheel.openGuard(0.42f);
            entry.mClashLockout = std::max(entry.mClashLockout, 0.35f);
            if (actor == MWMechanics::getPlayer())
                entry.mCameraKick = std::max(entry.mCameraKick, 0.28f);
            if (entry.mRagdoll)
            {
                auto& bi = mPhysicsSystem.GetBodyInterface();
                const JPH::Vec3 overextend = JPH::Vec3(facing.GetX() * 42.0f, facing.GetY() * 42.0f, -6.0f);
                for (std::size_t biIdx = 0; biIdx < entry.mRagdoll->getBodyCount() && biIdx < entry.mBodyRegions.size(); ++biIdx)
                {
                    if (entry.mBodyRegions[biIdx] == RagdollCore::AnatomicalRegion::Chest
                        || entry.mBodyRegions[biIdx] == RagdollCore::AnatomicalRegion::Head)
                    {
                        const JPH::BodyID bid = entry.mRagdoll->getBodyId(biIdx);
                        bi.ActivateBody(bid);
                        bi.AddLinearVelocity(bid, overextend);
                    }
                }
            }
            entry.mShoveArms = s.mHands + 0.35f;
            // SHOVE-03: the same move at the air.
            if (PassiveRagdollEntry::shovePathSettings().mOn)
                entry.mShoveArms = entry.beginShovePath();
            entry.mShoveCooldown = s.mCooldown + 0.25f;
            entry.mShoveTarget = nullptr;
            entry.mShoveAt.reset();
            entry.mShoveAhead = facing;
            return true;
        }
        entry.mShoveAhead.reset();
        const float strength = RagdollCore::shoveStrengthFactor(entry.mSwingStats.mStrength);
        spend();
        // The lunge: the shover's own walk carries it forward (the stumble
        // path a shoved body steps with), longer with Agility.
        // SHOVE-03: on the path the lunge waits for the strike
        // (stepPendingShoves starts it at the wind-up's end).
        const bool shovePath = PassiveRagdollEntry::shovePathSettings().mOn;
        const float lunge = s.mLunge > 0.0f
            ? std::clamp(s.mLunge * (0.6f + attribute(ESM::Attribute::Agility) / 100.0f), 0.15f, 0.5f)
            : 0.0f;
        if (lunge > 0.0f && !shovePath)
        {
            entry.mSoftRootStumbleDirection = entry.reactionForward();
            entry.mSoftRootStumbleTime = std::max(entry.mSoftRootStumbleTime, lunge);
        }
        entry.mShoveArms = s.mHands + 0.3f;
        entry.mShoveCooldown = s.mCooldown;
        entry.mShoveTarget = best;
        entry.mShoveAt.reset();
        // The latest the push lands, and (the path) the earliest a hand's
        // arrival counts: the end of the strike, and the strike under way.
        float lands = s.mHands, earliest = -1.0f;
        if (shovePath)
        {
            entry.mShoveArms = entry.beginShovePath();
            entry.mShoveLunge = lunge;
            const RagdollCore::ShovePathInput path = entry.shovePathTimes();
            lands = RagdollCore::shovePathStrikeEnd(path);
            earliest = RagdollCore::shovePathContactFrom(path);
        }
        float closingAtStart = 0.0f;
        if (const auto bestRag = mPassiveRagdolls.find(best); bestRag != mPassiveRagdolls.end() && bestRag->second)
        {
            const JPH::Vec3 to(bestRag->second->mSituationCom - entry.mSituationCom);
            const float flatTo = std::hypot(to.GetX(), to.GetY());
            if (flatTo > 1.0f)
                closingAtStart = (entry.mSituationVelocity - bestRag->second->mSituationVelocity)
                                     .Dot(JPH::Vec3(to.GetX() / flatTo, to.GetY() / flatTo, 0.0f));
        }
        mGameplay->mPendingShoves.push_back({ ptr.mRef, best, lands, strength, 0, lands, earliest, closingAtStart });
        std::string targetId = "-";
        if (const auto ragIt = mPassiveRagdolls.find(best); ragIt != mPassiveRagdolls.end() && ragIt->second)
            targetId = ragIt->second->getPtr().getCellRef().getRefId().serializeText();
        else if (const auto actIt = mActors.find(best);
                 actIt != mActors.end() && actIt->second && !actIt->second->getPtr().isEmpty())
            targetId = actIt->second->getPtr().getCellRef().getRefId().serializeText();
        Log(Debug::Info) << "RAGDOLL_SHOVE actor=" << ptr.getCellRef().getRefId() << " target=" << targetId
                         << " distance=" << nearest << " strength=" << strength;
        return true;
    }


    void PhysicsSystem::stepPendingShoves(float dt)
    {
        // The shoving hands follow the chest they go to.
        for (auto& [ref, entry] : mPassiveRagdolls)
        {
            entry->mShoveCooldown = std::max(0.0f, entry->mShoveCooldown - dt);
            if (entry->mShoveArms <= 0.0f)
            {
                if (entry->mShoveTime >= 0.0f)
                    entry->endShovePath();
                continue;
            }
            entry->mShoveArms = std::max(0.0f, entry->mShoveArms - dt);
            // SHOVE-03: the path's clock, and its lunge from the strike on
            // (the shover's own walk, as the brace reach's at the click).
            if (entry->mShoveTime >= 0.0f)
            {
                if (entry->mShoveArms <= 0.0f)
                    entry->endShovePath();
                else
                {
                    entry->mShoveTime += dt;
                    if (entry->mShoveLunge > 0.0f && entry->mShoveTime >= entry->shovePathTimes().mWindUp)
                    {
                        entry->mSoftRootStumbleDirection = entry->reactionForward();
                        entry->mSoftRootStumbleTime = std::max(entry->mSoftRootStumbleTime, entry->mShoveLunge);
                        entry->mShoveLunge = 0.0f;
                    }
                }
            }
            const auto target
                = mPassiveRagdolls.find(static_cast<const MWWorld::LiveCellRefBase*>(entry->mShoveTarget));
            // A shove at nobody: the hands go to chest height ahead.
            if (entry->mShoveArms > 0.0f && entry->mShoveAhead && entry->mSituationKnown)
            {
                entry->mShoveAt = std::make_pair(
                    entry->mSituationCom + JPH::RVec3(*entry->mShoveAhead * 60.0f) + JPH::RVec3(0.0, 0.0, 22.0),
                    -*entry->mShoveAhead);
                continue;
            }
            if (entry->mShoveArms <= 0.0f || !entry->mSituationKnown)
            {
                entry->mShoveAt.reset();
                entry->mShoveAhead.reset();
                continue;
            }
            if (target == mPassiveRagdolls.end() || !target->second->mSituationKnown)
            {
                const auto actIt = mActors.find(static_cast<const MWWorld::LiveCellRefBase*>(entry->mShoveTarget));
                if (actIt != mActors.end() && actIt->second && !actIt->second->getPtr().isEmpty())
                {
                    const osg::Vec3f centre = actIt->second->getCollisionObjectPosition();
                    const osg::Vec3f half = actIt->second->getHalfExtents();
                    const JPH::RVec3 targetCom = Misc::Convert::toJolt<JPH::RVec3>(centre);
                    const JPH::Vec3 d(targetCom - entry->mSituationCom);
                    const float flat = std::hypot(d.GetX(), d.GetY());
                    if (flat >= 1.0f)
                    {
                        const JPH::Vec3 toward(-d.GetX() / flat, -d.GetY() / flat, 0.0f);
                        const float frontOffset = std::min(30.0f, std::max(half.x(), half.y()) * 0.65f);
                        const float zOffset = std::clamp(half.z() * 0.25f, -18.0f, 22.0f);
                        entry->mShoveAt = std::make_pair(
                            targetCom + JPH::RVec3(toward * frontOffset) + JPH::RVec3(0.0, 0.0, zOffset), toward);
                        continue;
                    }
                }
                entry->mShoveAt.reset();
                entry->mShoveAhead.reset();
                continue;
            }
            const JPH::Vec3 d(target->second->mSituationCom - entry->mSituationCom);
            const float flat = std::hypot(d.GetX(), d.GetY());
            if (flat < 1.0f)
                continue;
            const JPH::Vec3 toward(-d.GetX() / flat, -d.GetY() / flat, 0.0f);
            // (SHOVE-03: the bash's path drives the shield at the upper
            // chest, a little higher than the hands push.)
            const bool bashPath = entry->shovePathRuns() && entry->mShoveBash;
            entry->mShoveAt = std::make_pair(
                target->second->mSituationCom + JPH::RVec3(toward * 14.0f)
                    + (bashPath ? JPH::RVec3(0.0, 0.0, 30.0) : JPH::RVec3(0.0, 0.0, 22.0)),
                toward);
        }
        const ShoveSettings& s = shoveSettings();
        for (auto it = mGameplay->mPendingShoves.begin(); it != mGameplay->mPendingShoves.end();)
        {
            it->mLeft -= dt;
            const auto shover = mPassiveRagdolls.find(it->mShover);
            if (shover == mPassiveRagdolls.end())
            {
                it = mGameplay->mPendingShoves.erase(it);
                continue;
            }
            const auto target = mPassiveRagdolls.find(it->mTarget);
            if (target == mPassiveRagdolls.end() || !target->second->mPowered)
            {
                const auto actIt = mActors.find(it->mTarget);
                if (actIt == mActors.end() || !actIt->second)
                {
                    it = mGameplay->mPendingShoves.erase(it);
                    continue;
                }
                const std::optional<float> cHandGap = shover->second->shoveHandGap();
                if (it->mLeft > 0.0f
                    && !(cHandGap && *cHandGap < 18.0f
                        && it->mTotal - it->mLeft >= (it->mEarliest >= 0.0f ? it->mEarliest : 0.12f)))
                {
                    ++it;
                    continue;
                }
                const PendingShove shove = *it;
                it = mGameplay->mPendingShoves.erase(it);
                PassiveRagdollEntry& from = *shover->second;
                Actor* victimActor = actIt->second.get();
                const MWWorld::Ptr fromPtr = from.getPtr();
                const MWWorld::Ptr victimPtr = victimActor->getPtr();
                if (victimPtr.isEmpty() || !victimPtr.getClass().isActor()
                    || victimPtr.getClass().getCreatureStats(victimPtr).isDead())
                    continue;
                if (fromPtr != MWMechanics::getPlayer() && MWMechanics::isFriendlyPhysicalContact(fromPtr, victimPtr))
                    continue;
                const osg::Vec3f centre = victimActor->getCollisionObjectPosition();
                const osg::Vec3f half = victimActor->getHalfExtents();
                const float bodyRadius = std::clamp(std::max(half.x(), half.y()) * 0.65f, 0.0f, 55.0f);
                const JPH::Vec3 d(Misc::Convert::toJolt<JPH::RVec3>(centre) - from.mSituationCom);
                const float flat = std::hypot(d.GetX(), d.GetY());
                const float effDist = std::max(1.0f, flat - bodyRadius);
                if (flat < 1.0f || effDist > s.mReach + 24.0f)
                {
                    Log(Debug::Info) << "RAGDOLL_SHOVE_MISS actor=" << fromPtr.getCellRef().getRefId()
                                     << " distance=" << effDist;
                    continue;
                }
                const bool shieldBash = from.shieldActive();
                const float power = 1.0f + s.mPowerPerClick * static_cast<float>(shove.mExtraClicks);
                const RagdollCore::CreatureCombatProfile profile = creatureCombatProfileFor(victimPtr, &half);
                float shoverStr = 50.0f;
                if (!fromPtr.isEmpty() && fromPtr.getClass().isActor())
                    shoverStr = fromPtr.getClass().getCreatureStats(fromPtr).getAttribute(ESM::Attribute::Strength).getModified();
                const float strScale = std::clamp(shoverStr / 55.0f, 0.70f, 1.40f);
                const float rawPush = (shieldBash ? 185.0f : 140.0f) * shove.mStrength * power * strScale;
                const float massScale = std::clamp(75.0f / std::max(28.0f, profile.mMassKg), 0.18f, 1.45f);
                const float pushed = rawPush * massScale;
                const osg::Vec3f pushDir(d.GetX() / flat, d.GetY() / flat, 0.0f);
                osg::Vec3f force = victimActor->getInertialForce();
                force.x() += pushDir.x() * pushed;
                force.y() += pushDir.y() * pushed;
                force.z() += (shieldBash ? 28.0f : 14.0f) * std::min(1.0f, massScale);
                victimActor->setInertialForce(force);

                auto& vStats = victimPtr.getClass().getCreatureStats(victimPtr);
                const float poiseLoad = rawPush * (shieldBash ? 1.15f : 0.85f);
                const bool staggered = (!profile.mHasHyperArmorAttack || shieldBash || !vStats.getAttackingOrSpell())
                    && poiseLoad >= profile.mPoiseThreshold * 0.60f;
                if (staggered)
                    vStats.setHitRecovery(true);

                const osg::Vec3f hitPosOsg = centre - pushDir * std::min(half.x(), 20.0f);
                bool bowEnchant = false;
                if (!fromPtr.isEmpty() && fromPtr.getClass().isActor()
                    && fromPtr.getClass().hasInventoryStore(fromPtr)
                    && fromPtr.getClass().getCreatureStats(fromPtr).getDrawState() == MWMechanics::DrawState::Weapon)
                {
                    auto& inventory = fromPtr.getClass().getInventoryStore(fromPtr);
                    const auto slot = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                    if (slot != inventory.end() && slot->getType() == ESM::Weapon::sRecordId)
                    {
                        const auto wtype = slot->get<ESM::Weapon>()->mBase->mData.mType;
                        if (wtype == ESM::WeaponType::MarksmanBow || wtype == ESM::WeaponType::MarksmanCrossbow)
                            bowEnchant = MWMechanics::applyOnStrikeEnchantment(fromPtr, victimPtr, *slot, hitPosOsg);
                    }
                }
                if (shieldBash)
                {
                    static const ESM::RefId bashSound = ESM::RefId::stringRefId("Medium Armor Hit");
                    MWBase::Environment::get().getSoundManager()->playSound3D(victimPtr, bashSound, 1.0f, 0.85f);
                    if (fromPtr == MWMechanics::getPlayer())
                        fromPtr.getClass().skillUsageSucceeded(fromPtr, ESM::Skill::Block, ESM::Skill::Block_Success);
                    if (profile.mMaterial == RagdollCore::CreatureMaterial::Metal
                        || profile.mMaterial == RagdollCore::CreatureMaterial::Stone
                        || profile.mMaterial == RagdollCore::CreatureMaterial::Chitin)
                    {
                        spawnSparks(Misc::Convert::toJolt<JPH::RVec3>(hitPosOsg),
                            JPH::Vec3(-pushDir.x(), -pushDir.y(), 0.2f), 340.0f);
                    }
                }
                playCreatureMaterialSound(
                    victimPtr, creatureMaterialSoundTier(profile.mMaterial), shieldBash ? 0.85f : 0.65f, 0.95f);
                if (!fromPtr.isEmpty() && !vStats.getAiSequence().isInCombat(fromPtr))
                    MWBase::Environment::get().getMechanicsManager()->startCombat(victimPtr, fromPtr, nullptr);
                Log(Debug::Info) << "RAGDOLL_SHOVE_HIT actor=" << fromPtr.getCellRef().getRefId()
                                 << " victim=" << victimPtr.getCellRef().getRefId() << " distance=" << effDist
                                 << " speed=" << rawPush << " guard=0"
                                 << " shield_bash=" << shieldBash << " bow_enchant=" << bowEnchant
                                 << " pushed=" << pushed << " clicks=" << shove.mExtraClicks
                                 << " hand_gap=" << cHandGap.value_or(-1.0f)
                                 << " after=" << shove.mTotal - shove.mLeft;
                continue;
            }
            // The push lands as a hand gets to the chest (or when the time is up).
            // (SHOVE-03: on the path, not before its strike is under way,
            // and at the strike's end at the latest.)
            const std::optional<float> handGap = shover->second->shoveHandGap();
            if (it->mLeft > 0.0f
                && !(handGap && *handGap < 14.0f
                    && it->mTotal - it->mLeft >= (it->mEarliest >= 0.0f ? it->mEarliest : 0.15f)))
            {
                ++it;
                continue;
            }
            const PendingShove shove = *it;
            it = mGameplay->mPendingShoves.erase(it);
            PassiveRagdollEntry& from = *shover->second;
            PassiveRagdollEntry& victim = *target->second;
            if (from.getPtr() != MWMechanics::getPlayer()
                && MWMechanics::isFriendlyPhysicalContact(from.getPtr(), victim.getPtr()))
                continue;
            const JPH::Vec3 d(victim.mSituationCom - from.mSituationCom);
            const float flat = std::hypot(d.GetX(), d.GetY());
            const auto chest = chestBody(victim);
            // Out of reach by the time the hands get there (it stepped away).
            if (flat < 1.0f || flat > s.mReach + 20.0f || !victim.mPowered || !chest)
            {
                Log(Debug::Info) << "RAGDOLL_SHOVE_MISS actor=" << from.getPtr().getCellRef().getRefId()
                                 << " distance=" << flat;
                continue;
            }
            // Flat along the line between the bodies, a little up.
            const JPH::Vec3 direction = JPH::Vec3(d.GetX() / flat, d.GetY() / flat, 0.15f).Normalized();
            RagdollCore::Blow blow;
            blow.mId = RagdollCore::nextBlowId();
            blow.mPhysicsStep = mJoltStepSerial;
            blow.mVictim = victim.mSerial;
            // No weapon: a push of the hands, no wound.
            blow.mKind = RagdollCore::BlowKind::Scripted;
            blow.mRegion = RagdollCore::AnatomicalRegion::Chest;
            blow.mBodyIndex = *chest;
            blow.mDirection = direction;
            const JPH::RVec3 centre
                = mPhysicsSystem.GetBodyInterface().GetCenterOfMassPosition(victim.mRagdoll->getBodyId(*chest));
            blow.mPoint = centre - JPH::RVec3(direction * 6.0f);
            blow.mAttackerToVictim = JPH::Vec3(direction.GetX(), direction.GetY(), 0.0f).Normalized();
            // A raised guard takes some of it on the arms. Shoving and shield-bashing
            // create spacing and open a held guard briefly without knocking fighters flat.
            const bool shieldBash = from.shieldActive();
            const float power = 1.0f + std::min(s.mPowerPerClick * static_cast<float>(shove.mExtraClicks), 0.25f);
            const float bashSpeedScale = shieldBash ? 1.08f : 1.0f;
            float shieldBodyMass = 1.5f;
            if (shieldBash && from.mRagdoll && from.mShield->mShieldBody < from.mRagdoll->getBodyMasses().size())
                shieldBodyMass = from.mRagdoll->getBodyMasses()[from.mShield->mShieldBody];
            const float bashExtraMass = shieldBash
                ? std::clamp(shieldBodyMass * 1.1f, 0.8f, 2.2f)
                : 0.0f;
            float shoverStr = 50.0f;
            float victimStr = 50.0f;
            float victimFatigue = 1.0f;
            const MWWorld::Ptr fromPtr = from.getPtr();
            const MWWorld::Ptr victimPtr = victim.getPtr();
            if (!fromPtr.isEmpty() && fromPtr.getClass().isActor())
                shoverStr = fromPtr.getClass().getCreatureStats(fromPtr).getAttribute(ESM::Attribute::Strength).getModified();
            if (!victimPtr.isEmpty() && victimPtr.getClass().isActor())
            {
                const auto& vStats = victimPtr.getClass().getCreatureStats(victimPtr);
                victimStr = vStats.getAttribute(ESM::Attribute::Strength).getModified();
                victimFatigue = std::clamp(vStats.getFatigue().getRatio(), 0.0f, 1.0f);
            }
            const float strRatio = std::clamp(shoverStr / std::max(35.0f, victimStr), 0.72f, 1.25f);
            const float fatigueVuln = 0.85f + 0.25f * (1.0f - victimFatigue);
            const float baseEase = shove.mExtraClicks > 0 ? 0.92f : 0.84f;
            const float resistScale = std::clamp(strRatio * fatigueVuln, 0.70f, 1.25f);
            const float strengthFactor = std::clamp(shove.mStrength, 0.85f, 1.15f);
            // The shover's run adds a modest push boost without launching standing foes.
            const float closing = std::max(shove.mClosingAtStart,
                (from.mSituationVelocity - victim.mSituationVelocity)
                    .Dot(JPH::Vec3(d.GetX() / flat, d.GetY() / flat, 0.0f)));
            const float runIn = std::min(0.35f * RagdollCore::shoveRunIn(closing), 45.0f);
            const float rawApproach = s.mSpeed * baseEase * bashSpeedScale * strengthFactor * power * resistScale
                    * (victim.mGuardActive ? 0.62f : 1.0f)
                + runIn;
            blow.mApproachSpeed = std::min(rawApproach, shieldBash ? 135.0f : 115.0f);
            blow.mCarriedMass = s.mMass + bashExtraMass;
            blow.mDamage = 0.0f;
            blow.mReactionImpulse = 0.0f;
            blow.mVictimState = victim.blowVictimState();
            const float pushed = applyBlowReaction(victim, blow);
            // Subtle asymmetric push-back wave across the victim's upper body & arms
            // so shoves feel physical and staggered without flipping torsos to the floor.
            if (victim.mRagdoll)
            {
                auto& bi = mPhysicsSystem.GetBodyInterface();
                const JPH::Vec3 flatPush(d.GetX() / flat, d.GetY() / flat, 0.0f);
                const JPH::Vec3 victimFwd = victim.reactionForward();
                const JPH::Vec3 victimRight = JPH::Vec3(victimFwd.GetY(), -victimFwd.GetX(), 0.0f)
                                                  .NormalizedOr(JPH::Vec3::sAxisX());
                const float angleSide = std::clamp((-flatPush).Dot(victimRight), -1.0f, 1.0f);
                const float shoveJitter
                    = (static_cast<float>((blow.mId * 2654435761u) & 0xffu) / 255.0f - 0.5f) * 0.70f;
                const float shoulderBias = std::clamp(angleSide + shoveJitter, -1.0f, 1.0f);
                const JPH::Vec3 flatDir
                    = JPH::Vec3(flatPush.GetX() + victimRight.GetX() * (shoulderBias * 0.20f),
                        flatPush.GetY() + victimRight.GetY() * (shoulderBias * 0.20f), 0.03f)
                          .Normalized();
                BareHandDefenseQuery shoveDefQuery;
                shoveDefQuery.mIncomingUnarmed = !shieldBash;
                shoveDefQuery.mIncomingHeavy = shove.mExtraClicks >= 1 || shieldBash;
                shoveDefQuery.mIncomingSpeed = blow.mApproachSpeed;
                const auto bareDef = evaluateBareHandDefense(victim.getPtr(), from.getPtr(), shoveDefQuery);
                const bool bareGuarded = bareDef.mHandled && !bareDef.mBreaksGuard;
                const float shoveScale = bareDef.mOutcome == RagdollCore::BareHandDefenseOutcome::TimedDeflect ? 0.20f
                    : bareGuarded                                                                               ? 0.48f
                                                                                                                : 1.0f;
                const auto getUpGrace = RagdollCore::evaluatePostGetUpShoveGrace(victim.mSinceGetUp);
                const float broadDv = std::clamp(blow.mApproachSpeed * (shieldBash ? 0.08f : 0.06f), 4.0f, 14.0f)
                    * std::clamp(strRatio, 0.70f, 1.20f) * shoveScale * getUpGrace.mPushScale;
                const std::size_t vCount = victim.mRagdoll->getBodyCount();
                for (std::size_t biIdx = 0; biIdx < vCount && biIdx < victim.mBodyRegions.size(); ++biIdx)
                {
                    const auto reg = victim.mBodyRegions[biIdx];
                    const bool upperOrArm = reg == RagdollCore::AnatomicalRegion::Chest
                        || reg == RagdollCore::AnatomicalRegion::Abdomen
                        || reg == RagdollCore::AnatomicalRegion::LeftUpperArm
                        || reg == RagdollCore::AnatomicalRegion::LeftForearm
                        || reg == RagdollCore::AnatomicalRegion::RightUpperArm
                        || reg == RagdollCore::AnatomicalRegion::RightForearm;
                    if (!upperOrArm)
                        continue;
                    const JPH::BodyID bid = victim.mRagdoll->getBodyId(biIdx);
                    bi.ActivateBody(bid);
                    float regionWeight = 0.80f;
                    if (reg == RagdollCore::AnatomicalRegion::LeftUpperArm
                        || reg == RagdollCore::AnatomicalRegion::LeftForearm)
                        regionWeight = (reg == RagdollCore::AnatomicalRegion::LeftForearm ? 1.10f : 0.90f)
                            * (1.0f - 0.35f * shoulderBias);
                    else if (reg == RagdollCore::AnatomicalRegion::RightUpperArm
                        || reg == RagdollCore::AnatomicalRegion::RightForearm)
                        regionWeight = (reg == RagdollCore::AnatomicalRegion::RightForearm ? 1.10f : 0.90f)
                            * (1.0f + 0.35f * shoulderBias);
                    if (reg == RagdollCore::AnatomicalRegion::Chest)
                        bi.AddLinearAndAngularVelocity(bid, flatDir * (broadDv * regionWeight),
                            JPH::Vec3(0.0f, 0.0f,
                                -shoulderBias * (shieldBash ? 2.2f : 1.6f) * std::clamp(strRatio, 0.7f, 1.2f)));
                    else
                        bi.AddLinearVelocity(bid, flatDir * (broadDv * regionWeight));
                }
                // Shoves push back and briefly open a held guard without knocking fighters down.
                if (blow.mApproachSpeed > 65.0f || shove.mExtraClicks >= 1 || shieldBash)
                {
                    victim.mGuardActive = false;
                    victim.mClashLockout = std::max(victim.mClashLockout, 0.38f);
                    if (shieldBash && !bareGuarded && from.shovePathRuns())
                        victim.mWheel.openGuard(0.35f);
                }
            }
            // Splash 65% of the shove to any other close opponent inside the arc.
            {
                const JPH::Vec3 shoverForward = JPH::Vec3(d.GetX() / flat, d.GetY() / flat, 0.0f);
                for (auto& [otherRef, otherEntry] : mPassiveRagdolls)
                {
                    if (!otherEntry || otherEntry.get() == &from || otherEntry.get() == &victim
                        || !otherEntry->mPowered || !otherEntry->mSituationKnown || !otherEntry->mRagdoll)
                        continue;
                    if (fromPtr != MWMechanics::getPlayer()
                        && MWMechanics::isFriendlyPhysicalContact(fromPtr, otherEntry->getPtr()))
                        continue;
                    const JPH::Vec3 od(otherEntry->mSituationCom - from.mSituationCom);
                    const float oFlat = std::hypot(od.GetX(), od.GetY());
                    if (oFlat < 1.0f || oFlat > s.mReach + 12.0f)
                        continue;
                    const JPH::Vec3 oDir(od.GetX() / oFlat, od.GetY() / oFlat, 0.0f);
                    if (oDir.Dot(shoverForward) < 0.57f) // ~55 deg cone
                        continue;
                    if (const auto oChest = chestBody(*otherEntry))
                    {
                        RagdollCore::Blow splash = blow;
                        splash.mId = RagdollCore::nextBlowId();
                        splash.mVictim = otherEntry->mSerial;
                        splash.mBodyIndex = *oChest;
                        splash.mDirection = JPH::Vec3(oDir.GetX(), oDir.GetY(), 0.14f).Normalized();
                        splash.mAttackerToVictim = oDir;
                        splash.mApproachSpeed *= 0.65f;
                        splash.mVictimState = otherEntry->blowVictimState();
                        applyBlowReaction(*otherEntry, splash);
                    }
                }
            }
            // A drawn bow or crossbow lays its on-strike enchantment on with
            // the push (user 12-04: "make it so its applied on bow shove"):
            // an arrow carries only its own enchantment, so the shove is the
            // one way the launcher's ever lands. Charge is spent as on a blow.
            bool bowEnchant = false;
            if (!fromPtr.isEmpty() && !victimPtr.isEmpty() && fromPtr.getClass().isActor()
                && fromPtr.getClass().hasInventoryStore(fromPtr)
                && fromPtr.getClass().getCreatureStats(fromPtr).getDrawState() == MWMechanics::DrawState::Weapon)
            {
                auto& inventory = fromPtr.getClass().getInventoryStore(fromPtr);
                const auto slot = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                if (slot != inventory.end() && slot->getType() == ESM::Weapon::sRecordId)
                {
                    const auto wtype = slot->get<ESM::Weapon>()->mBase->mData.mType;
                    if (wtype == ESM::WeaponType::MarksmanBow || wtype == ESM::WeaponType::MarksmanCrossbow)
                        bowEnchant = MWMechanics::applyOnStrikeEnchantment(
                            fromPtr, victimPtr, *slot, Misc::Convert::toOsg(blow.mPoint));
                }
            }
            if (shieldBash)
            {
                static const ESM::RefId bashSound = ESM::RefId::stringRefId("Medium Armor Hit");
                MWBase::Environment::get().getSoundManager()->playSound3D(victim.getPtr(), bashSound, 1.0f, 0.85f);
                const MWWorld::Ptr shoverPtr = from.getPtr();
                if (shoverPtr == MWMechanics::getPlayer())
                    shoverPtr.getClass().skillUsageSucceeded(shoverPtr, ESM::Skill::Block, ESM::Skill::Block_Success);
            }
            Log(Debug::Info) << "RAGDOLL_SHOVE_HIT actor=" << from.getPtr().getCellRef().getRefId()
                             << " victim=" << victim.getPtr().getCellRef().getRefId() << " distance=" << flat
                             << " speed=" << blow.mApproachSpeed << " run_in=" << runIn << " closing=" << closing
                             << " guard=" << victim.mGuardActive << " shield_bash=" << shieldBash << " bow_enchant=" << bowEnchant
                             << " pushed=" << pushed << " clicks=" << shove.mExtraClicks << " hand_gap=" << handGap.value_or(-1.0f)
                             << " after=" << shove.mTotal - shove.mLeft << " path=" << from.shovePathRuns();
        }
    }

    void PhysicsSystem::stepBodyRams(float dt)
    {
        // BODY_RAM "trigger,knock" (u/s closing speed; 0 = no rule, as before).
        static const auto ram_tuned = RagdollCore::tuned<std::array<float, 2>>([] {
            std::array<float, 2> value{ 0.0f, 700.0f };
            if (const char* text = RagdollCore::tuningText("OPENMW_RAGDOLL_BODY_RAM"))
                std::sscanf(text, "%f,%f", &value[0], &value[1]);
            return value;
        });
        const auto& ram = ram_tuned.get();
        for (auto& [ref, entry] : mPassiveRagdolls)
            entry->mRamCooldown = std::max(0.0f, entry->mRamCooldown - dt);
        if (!(ram[0] > 0.0f))
            return;
        const auto able = [](const PassiveRagdollEntry& e) {
            return e.mSituationKnown && e.mRagdoll && e.mRamCooldown <= 0.0f && !e.getPtr().isEmpty();
        };
        for (auto& [rammerRef, rammerEntry] : mPassiveRagdolls)
        {
            PassiveRagdollEntry& from = *rammerEntry;
            // A roll passes by; a body with no speed rams nobody.
            if (!able(from) || from.mRollPhase != PassiveRagdollEntry::RollPhase::None
                || from.mSituationVelocity.LengthSq() < ram[0] * ram[0] * 0.25f)
                continue;
            for (auto& [victimRef, victimEntry] : mPassiveRagdolls)
            {
                PassiveRagdollEntry& victim = *victimEntry;
                if (&victim == &from || !able(victim) || !victim.mPowered || victim.mSoftRootToppled
                    || victim.mRollPhase != PassiveRagdollEntry::RollPhase::None || isNetPuppetEntry(victim))
                    continue;
                if (from.getPtr() != MWMechanics::getPlayer()
                    && MWMechanics::isFriendlyPhysicalContact(from.getPtr(), victim.getPtr()))
                    continue;
                const JPH::Vec3 d(victim.mSituationCom - from.mSituationCom);
                const float flat = std::hypot(d.GetX(), d.GetY());
                if (flat < 1.0f || flat > 62.0f)
                    continue;
                const JPH::Vec3 line(d.GetX() / flat, d.GetY() / flat, 0.0f);
                // The faster of the two along the line is the one that rams.
                if (from.mSituationVelocity.Dot(line) < -victim.mSituationVelocity.Dot(line))
                    continue;
                RagdollCore::BodyRamInput in;
                in.mClosing = (from.mSituationVelocity - victim.mSituationVelocity).Dot(line);
                in.mFlatDistance = flat;
                in.mHeightGap = d.GetZ();
                float mass = 0.0f;
                for (const float part : from.mRagdoll->getBodyMasses())
                    mass += part;
                in.mRammerMass = mass;
                in.mVictimGuards = victim.mGuardActive;
                in.mVictimFreshlyUp = !RagdollCore::evaluatePostGetUpShoveGrace(victim.mSinceGetUp).mAllowKnockdown;
                in.mTrigger = ram[0];
                in.mKnock = ram[1];
                const RagdollCore::BodyRam hit = RagdollCore::evaluateBodyRam(in);
                const auto chest = chestBody(victim);
                if (!hit.mHits || !chest)
                    continue;
                const auto blowOn = [&](PassiveRagdollEntry& struck, std::uint32_t body, const JPH::Vec3& along,
                                        float speed, float carry) {
                    RagdollCore::Blow blow;
                    blow.mId = RagdollCore::nextBlowId();
                    blow.mPhysicsStep = mJoltStepSerial;
                    blow.mVictim = struck.mSerial;
                    blow.mKind = RagdollCore::BlowKind::Scripted; // a body, no wound
                    blow.mRegion = RagdollCore::AnatomicalRegion::Chest;
                    blow.mBodyIndex = body;
                    blow.mDirection = JPH::Vec3(along.GetX(), along.GetY(), 0.1f).Normalized();
                    const JPH::RVec3 centre
                        = mPhysicsSystem.GetBodyInterface().GetCenterOfMassPosition(struck.mRagdoll->getBodyId(body));
                    blow.mPoint = centre - JPH::RVec3(blow.mDirection * 6.0f);
                    blow.mAttackerToVictim = along;
                    blow.mApproachSpeed = speed;
                    blow.mCarriedMass = hit.mMass;
                    blow.mBodyCarry = carry;
                    blow.mDamage = 0.0f;
                    blow.mReactionImpulse = 0.0f;
                    blow.mVictimState = struck.blowVictimState();
                    return applyBlowReaction(struck, blow);
                };
                const float pushed = blowOn(victim, *chest, line, hit.mSpeed, hit.mCarry);
                if (hit.mFalls && !victim.mSoftRootToppled)
                    victim.decideFall("ram", { line.GetX(), line.GetY() });
                else if (hit.mSpeed > 80.0f)
                {
                    // As a hard shove: the guard is knocked open for a moment.
                    victim.mGuardActive = false;
                    victim.mClashLockout = std::max(victim.mClashLockout, 0.45f);
                }
                // What the rammer takes back (a body on its feet; a thrown one just lands).
                if (from.mPowered && !from.mSoftRootToppled)
                    if (const auto own = chestBody(from))
                        blowOn(from, *own, -line, hit.mSpeed * hit.mBack, 0.0f);
                from.mRamCooldown = victim.mRamCooldown = 0.8f;
                Log(Debug::Info) << "RAGDOLL_RAM actor=" << from.getPtr().getCellRef().getRefId()
                                 << " victim=" << victim.getPtr().getCellRef().getRefId() << " closing=" << in.mClosing
                                 << " distance=" << flat << " speed=" << hit.mSpeed << " mass=" << hit.mMass
                                 << " carry=" << hit.mCarry << " guard=" << in.mVictimGuards
                                 << " fresh=" << in.mVictimFreshlyUp << " fell=" << hit.mFalls << " pushed=" << pushed
                                 << " rammer_powered=" << from.mPowered;
                break;
            }
        }
    }

    bool PhysicsSystem::tryRagdollShieldBlockProjectile(const MWWorld::ConstPtr& victim,
        const MWWorld::ConstPtr& attacker, const osg::Vec3f& hitPos, float damage)
    {
        const auto found = mPassiveRagdolls.find(victim.mRef);
        if (found == mPassiveRagdolls.end())
            return false;
        PassiveRagdollEntry& entry = *found->second;
        if (!entry.mPowered || !entry.mRagdoll)
            return false;
        const JPH::RVec3 hit = Misc::Convert::toJolt<JPH::RVec3>(hitPos);
        auto& bi = mPhysicsSystem.GetBodyInterface();

        // 1) Guarding with a shield intercepts projectiles near the shield face.
        if (entry.shieldActive() && entry.mGuardActive)
        {
            const JPH::BodyID shieldId = entry.mRagdoll->getBodyId(entry.mShield->mShieldBody);
            if (!shieldId.IsInvalid())
            {
                const JPH::RVec3 shieldCom = bi.GetCenterOfMassPosition(shieldId);
                const float dist = static_cast<float>((hit - shieldCom).Length());
                JPH::Vec3 travel = JPH::Vec3::sZero();
                if (!attacker.isEmpty())
                    travel = JPH::Vec3(hit - Misc::Convert::toJolt<JPH::RVec3>(attacker.getRefData().getPosition().asVec3()));
                JPH::Vec3 flatTravel(travel.GetX(), travel.GetY(), 0.0f);
                flatTravel = flatTravel.NormalizedOr(entry.reactionForward() * -1.0f);
                const bool fromFront = flatTravel.Dot(entry.reactionForward()) < -0.20f;
                if (dist <= 24.0f && fromFront)
                {
                    const MWWorld::Ptr blocker = entry.getPtr();
                    if (!blocker.isEmpty() && blocker.getClass().isActor())
                    {
                        ESM::RefId sound = ESM::RefId::stringRefId("Medium Armor Hit");
                        if (blocker.getClass().hasInventoryStore(blocker))
                        {
                            auto& inv = blocker.getClass().getInventoryStore(blocker);
                            const auto shieldSlot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                            if (shieldSlot != inv.end() && shieldSlot->getType() == ESM::Armor::sRecordId)
                            {
                                const ESM::RefId skill = shieldSlot->getClass().getEquipmentSkill(*shieldSlot);
                                if (skill == ESM::Skill::LightArmor)
                                    sound = ESM::RefId::stringRefId("Light Armor Hit");
                                else if (skill == ESM::Skill::HeavyArmor)
                                    sound = ESM::RefId::stringRefId("Heavy Armor Hit");
                                int shieldHealth = shieldSlot->getClass().getItemHealth(*shieldSlot);
                                const int wear = std::max(1, static_cast<int>(damage * 0.5f));
                                shieldHealth -= std::min(shieldHealth, wear);
                                shieldSlot->getCellRef().setCharge(shieldHealth);
                                if (shieldHealth == 0)
                                    inv.unequipItem(*shieldSlot);
                            }
                        }
                        MWBase::Environment::get().getSoundManager()->playSound3D(blocker, sound, 1.0f, 1.1f);
                        auto& stats = blocker.getClass().getCreatureStats(blocker);
                        auto fatigue = stats.getFatigue();
                        fatigue.setCurrent(std::max(0.0f, fatigue.getCurrent() - std::clamp(3.0f + damage * 0.25f, 3.0f, 15.0f)));
                        stats.setFatigue(fatigue);
                        if (blocker == MWMechanics::getPlayer())
                            blocker.getClass().skillUsageSucceeded(blocker, ESM::Skill::Block, ESM::Skill::Block_Success);
                    }
                    JPH::Vec3 travel = JPH::Vec3::sZero();
                    if (!attacker.isEmpty())
                        travel = JPH::Vec3(hit - Misc::Convert::toJolt<JPH::RVec3>(attacker.getRefData().getPosition().asVec3()));
                    travel.SetZ(travel.GetZ() * 0.25f);
                    travel = travel.NormalizedOr(entry.reactionForward() * -1.0f);
                    spawnSparks(shieldCom, -travel, 420.0f);
                    RagdollCore::Blow blow;
                    blow.mId = RagdollCore::nextBlowId();
                    blow.mPhysicsStep = mJoltStepSerial;
                    blow.mVictim = entry.mSerial;
                    blow.mKind = RagdollCore::BlowKind::Point;
                    blow.mRegion = RagdollCore::AnatomicalRegion::LeftForearm;
                    blow.mBodyIndex = static_cast<std::uint32_t>(entry.mShield->mForearmBody);
                    blow.mDirection = travel;
                    blow.mPoint = shieldCom;
                    blow.mAttackerToVictim = JPH::Vec3(travel.GetX(), travel.GetY(), 0.0f).NormalizedOr(JPH::Vec3::sAxisY());
                    blow.mApproachSpeed = std::clamp(120.0f + damage * 8.0f, 120.0f, 450.0f);
                    blow.mCarriedMass = 1.0f;
                    blow.mBlocked = true;
                    blow.mTierCap = static_cast<std::int8_t>(RagdollCore::ReactionTier::Flinch);
                    blow.mVictimState = entry.blowVictimState();
                    applyBlowReaction(entry, blow);
                    entry.mShieldBlockTrackTimer = std::max(entry.mShieldBlockTrackTimer, 0.36f);
                    Log(Debug::Info) << "RAGDOLL_SHIELD_PROJECTILE_BLOCK blocker=" << blocker.getCellRef().getRefId()
                                     << " dist=" << dist << " damage=" << damage;
                    return true;
                }
            }
        }

        // 2) Active melee weapon swing deflects physical arrows & bolts close-in:
        // strictly along the outer striking blade/head (never the hilt, hands, or forearms),
        // only during the live mid-cut stroke at high blade speed from the front.
        const MWWorld::Ptr blockerPtr = entry.getPtr();
        const bool weaponDrawn = !blockerPtr.isEmpty() && blockerPtr.getClass().isActor()
            && blockerPtr.getClass().getCreatureStats(blockerPtr).getDrawState() == MWMechanics::DrawState::Weapon;
        if (weaponDrawn && entry.mWeapon && entry.mWeapon->mAttached && entry.mWeapon->tipDistanceFromHand() > 10.0f)
        {
            const JPH::BodyID wid = entry.mRagdoll->getBodyId(entry.mWeapon->mWeaponBody);
            if (!wid.IsInvalid())
            {
                const JPH::RVec3 wPos = bi.GetCenterOfMassPosition(wid);
                const JPH::Quat wRot = bi.GetRotation(wid);
                const JPH::Vec3 axis = (wRot * entry.mWeapon->mBladeAxis).NormalizedOr(JPH::Vec3::sAxisY());
                const float gripToTip = std::max(10.0f, entry.mWeapon->tipDistanceFromHand());
                const JPH::RVec3 gripWorld = wPos - JPH::RVec3(wRot * entry.mWeapon->mCenterFromHand);
                // Start strictly ahead of the grip + crossguard (at least 10 u / 28% past right hand).
                float startAlong = std::min(gripToTip * 0.75f, std::max(10.0f, 0.28f * gripToTip));
                // Reject hits near either physical hand or forearm, and push blade start past any
                // forward support grip (two-handers, polearms, half-sword).
                bool hitHandOrArm = false;
                for (const auto* armChain : { &entry.mRightArm, &entry.mLeftArm })
                {
                    if (!*armChain)
                        continue;
                    const JPH::BodyID hid = entry.mRagdoll->getBodyId((*armChain)->mHand);
                    if (!hid.IsInvalid())
                    {
                        const JPH::RVec3 hPos = bi.GetCenterOfMassPosition(hid);
                        if (static_cast<float>((hit - hPos).Length()) <= 10.0f)
                            hitHandOrArm = true;
                        const float handAlong = JPH::Vec3(hPos - gripWorld).Dot(axis);
                        if (handAlong > 0.0f && handAlong + 8.5f < gripToTip * 0.85f)
                            startAlong = std::max(startAlong, handAlong + 8.5f);
                    }
                    const JPH::BodyID eid = entry.mRagdoll->getBodyId((*armChain)->mElbow);
                    if (!eid.IsInvalid())
                    {
                        const JPH::RVec3 ePos = bi.GetCenterOfMassPosition(eid);
                        if (static_cast<float>((hit - ePos).Length()) <= 8.5f)
                            hitHandOrArm = true;
                    }
                }
                const JPH::RVec3 segA = gripWorld + JPH::RVec3(axis * startAlong);
                const JPH::RVec3 segB = gripWorld + JPH::RVec3(axis * gripToTip);
                const float tipSpeed = bi.GetPointVelocity(wid, segB).Length();
                const bool activeCutNow = entry.mHscActive
                    ? (entry.mAttackStage == PassiveRagdollEntry::AttackStage::Cut
                          && entry.mAttackCut >= 0.08f && entry.mAttackCut <= 0.86f)
                    : (entry.mSwing.mSwinging || entry.mAiStrikeActive);
                const bool swinging = !hitHandOrArm && activeCutNow && tipSpeed >= 440.0f;
                if (swinging)
                {
                    const JPH::Vec3 ab = JPH::Vec3(segB - segA);
                    const float abLenSq = std::max(1e-4f, ab.LengthSq());
                    const float t = std::clamp(JPH::Vec3(hit - segA).Dot(ab) / abLenSq, 0.0f, 1.0f);
                    const JPH::RVec3 closest = segA + ab * t;
                    const float dist = static_cast<float>((hit - closest).Length());
                    const float bladePointSpeed = bi.GetPointVelocity(wid, closest).Length();
                    JPH::Vec3 travel = JPH::Vec3::sZero();
                    if (!attacker.isEmpty())
                        travel = JPH::Vec3(hit - Misc::Convert::toJolt<JPH::RVec3>(attacker.getRefData().getPosition().asVec3()));
                    travel = travel.NormalizedOr(entry.reactionForward() * -1.0f);
                    const JPH::Vec3 flatDir = JPH::Vec3(travel.GetX(), travel.GetY(), 0.0f).NormalizedOr(travel);
                    const bool frontalParry = flatDir.Dot(entry.reactionForward()) < -0.35f;
                    if (dist <= 8.5f && bladePointSpeed >= 260.0f && frontalParry)
                    {
                        const MWWorld::Ptr blocker = entry.getPtr();
                        spawnSparks(closest, -travel, 680.0f);
                        bi.AddImpulse(wid, travel * std::clamp(70.0f + damage * 4.0f, 70.0f, 180.0f), closest);
                        if (!blocker.isEmpty() && blocker.getClass().isActor())
                        {
                            static const ESM::RefId clang = ESM::RefId::stringRefId("Heavy Armor Hit");
                            MWBase::Environment::get().getSoundManager()->playSound3D(blocker, clang, 0.95f, 1.48f);
                            auto& stats = blocker.getClass().getCreatureStats(blocker);
                            auto fatigue = stats.getFatigue();
                            fatigue.setCurrent(std::max(0.0f, fatigue.getCurrent() - std::clamp(2.5f + damage * 0.15f, 2.5f, 10.0f)));
                            stats.setFatigue(fatigue);
                        }
                        Log(Debug::Info) << "RAGDOLL_BLADE_PROJECTILE_PARRY blocker=" << blocker.getCellRef().getRefId()
                                         << " dist=" << dist << " tip_speed=" << tipSpeed << " damage=" << damage;
                        return true;
                    }
                }
            }
        }

        return false;
    }

    void PhysicsSystem::applyRagdollProjectileBlow(const MWWorld::ConstPtr& victim,
        const MWWorld::ConstPtr& attacker, const osg::Vec3f& hitPos, float damage)
    {
        PassiveRagdollEntry* entryPtr = ensureSnipeRagdoll(victim);
        if (!entryPtr)
        {
            if (!victim.isEmpty() && victim.getType() == ESM::REC_CREA)
            {
                const auto actIt = mActors.find(victim.mRef);
                if (actIt != mActors.end() && actIt->second)
                {
                    const MWWorld::Ptr victimPtr = actIt->second->getPtr();
                    if (!victimPtr.isEmpty() && victimPtr.getClass().isActor())
                    {
                        auto& vStats = victimPtr.getClass().getCreatureStats(victimPtr);
                        if (!vStats.isDead())
                        {
                            const osg::Vec3f centre = actIt->second->getCollisionObjectPosition();
                            const osg::Vec3f half = actIt->second->getHalfExtents();
                            const RagdollCore::CreatureCombatProfile profile = creatureCombatProfileFor(victimPtr, &half);
                            const JPH::RVec3 hit = Misc::Convert::toJolt<JPH::RVec3>(hitPos);
                            JPH::Vec3 travel = JPH::Vec3::sZero();
                            if (!attacker.isEmpty())
                                travel = JPH::Vec3(hit - Misc::Convert::toJolt<JPH::RVec3>(attacker.getRefData().getPosition().asVec3()));
                            JPH::Vec3 flatTravel(travel.GetX(), travel.GetY(), 0.0f);
                            flatTravel = flatTravel.NormalizedOr(JPH::Vec3::sAxisY());

                            const float heightFrac = std::clamp(
                                (hitPos.z() - (centre.z() - half.z())) / std::max(1.0f, 2.0f * half.z()), 0.0f, 1.0f);
                            const bool hardSurface = profile.mMaterial == RagdollCore::CreatureMaterial::Metal
                                || profile.mMaterial == RagdollCore::CreatureMaterial::Stone
                                || (profile.mMaterial == RagdollCore::CreatureMaterial::Chitin && heightFrac >= 0.42f);
                            if (hardSurface)
                            {
                                spawnSparks(hit, -flatTravel, std::clamp(260.0f + damage * 8.0f, 260.0f, 520.0f));
                            }
                            playCreatureMaterialSound(victimPtr, creatureMaterialSoundTier(profile.mMaterial),
                                std::clamp(0.45f + damage * 0.015f, 0.45f, 0.95f), 1.04f);

                            const float massScale = std::clamp(65.0f / std::max(22.0f, profile.mMassKg), 0.20f, 1.40f);
                            const float kbSpeed = std::clamp(52.0f + damage * 4.2f, 52.0f, 210.0f) * massScale;
                            osg::Vec3f force = actIt->second->getInertialForce();
                            force.x() += flatTravel.GetX() * kbSpeed;
                            force.y() += flatTravel.GetY() * kbSpeed;
                            if (profile.mDefense == RagdollCore::CreatureDefenseStyle::AerialSwoop)
                                force.z() -= std::clamp(55.0f + damage * 2.5f, 55.0f, 130.0f);
                            else
                                force.z() += 14.0f * std::min(1.0f, massScale);
                            actIt->second->setInertialForce(force);

                            const bool staggered = (!profile.mHasHyperArmorAttack || !vStats.getAttackingOrSpell())
                                && (55.0f + damage * 14.0f) >= profile.mPoiseThreshold;
                            if (staggered)
                                vStats.setHitRecovery(true);

                            Log(Debug::Info) << "RAGDOLL_CREATURE_PROJECTILE victim=" << victimPtr.getCellRef().getRefId()
                                             << " mat=" << RagdollCore::creatureMaterialName(profile.mMaterial)
                                             << " dmg=" << damage << " kb=" << kbSpeed << " stagger=" << staggered;
                        }
                    }
                }
            }
            return;
        }
        PassiveRagdollEntry& entry = *entryPtr;
        if (!entry.mRagdoll || !entry.mRagdoll->isAdded())
            return;
        const JPH::RVec3 hit = Misc::Convert::toJolt<JPH::RVec3>(hitPos);
        JPH::Vec3 travel = JPH::Vec3::sZero();
        if (!attacker.isEmpty())
            travel = JPH::Vec3(hit - Misc::Convert::toJolt<JPH::RVec3>(attacker.getRefData().getPosition().asVec3()));
        travel.SetZ(travel.GetZ() * 0.2f);
        travel = travel.NormalizedOr(JPH::Vec3::sAxisY());
        std::size_t bestBody = 0;
        float bestDistSq = 1e18f;
        const auto& bodies = mPhysicsSystem.GetBodyInterface();
        for (std::size_t i = 0; i < entry.mRagdoll->getBodyCount(); ++i)
        {
            if (entry.isDetachedWeaponBody(i))
                continue;
            const float dSq = static_cast<float>((bodies.GetCenterOfMassPosition(entry.mRagdoll->getBodyId(i)) - hit).LengthSq());
            if (dSq < bestDistSq)
            {
                bestDistSq = dSq;
                bestBody = i;
            }
        }
        if (!entry.mPowered)
        {
            // Corpse / dead body hit by arrow: impart crisp physical impulse.
            mPhysicsSystem.GetBodyInterface().AddImpulse(
                entry.mRagdoll->getBodyId(bestBody), travel * std::clamp(180.0f + damage * 14.0f, 180.0f, 900.0f), hit);
            return;
        }
        RagdollCore::Blow blow;
        blow.mId = RagdollCore::nextBlowId();
        blow.mPhysicsStep = mJoltStepSerial;
        blow.mVictim = entry.mSerial;
        blow.mKind = RagdollCore::BlowKind::Point;
        blow.mRegion = bestBody < entry.mBodyRegions.size()
            ? entry.mBodyRegions[bestBody]
            : RagdollCore::AnatomicalRegion::Chest;
        blow.mBodyIndex = static_cast<std::uint32_t>(bestBody);
        blow.mDirection = travel;
        blow.mPoint = hit;
        blow.mAttackerToVictim = JPH::Vec3(travel.GetX(), travel.GetY(), 0.0f).NormalizedOr(JPH::Vec3::sAxisY());
        const bool headShot = blow.mRegion == RagdollCore::AnatomicalRegion::Head
            || blow.mRegion == RagdollCore::AnatomicalRegion::Neck;
        const bool legShot = blow.mRegion == RagdollCore::AnatomicalRegion::LeftThigh
            || blow.mRegion == RagdollCore::AnatomicalRegion::LeftCalf
            || blow.mRegion == RagdollCore::AnatomicalRegion::RightThigh
            || blow.mRegion == RagdollCore::AnatomicalRegion::RightCalf;
        blow.mApproachSpeed = std::clamp((220.0f + damage * 12.0f) * (headShot ? 1.35f : 1.0f), 220.0f, 920.0f);
        blow.mCarriedMass = headShot ? 1.25f : 1.0f;
        blow.mDamage = damage;
        blow.mTierCap = static_cast<std::int8_t>(RagdollCore::ReactionTier::Stagger);
        if (legShot)
        {
            entry.mLastLegHitStep = entry.mFixedSteps;
            entry.mLegHit = true;
        }
        blow.mVictimState = entry.blowVictimState();
        applyBlowReaction(entry, blow);
    }

    // How far past its reach a kick looks for a foe to step up to (between the bodies, u).
    static constexpr float sKickStepIn = 26.0f;

    // KICK-01 (PassiveRagdollEntry::kickSettings): the target is the nearest
    // powered body within `reach` (flat, between the centres of mass) and
    // `cone` of the facing; with nobody there the leg kicks the air. A kick
    // costs Morrowind's attack fatigue (fFatigueAttackBase + encumbrance x
    // fFatigueAttackMult) x `fatigue`.
    // KICK-02: no kick out of a stun or a stagger; the leg comes up once the feet are planted (stepKicks).
    bool PhysicsSystem::kickPassiveRagdoll(const MWWorld::ConstPtr& ptr, std::optional<bool> right)
    {
        const auto& k = PassiveRagdollEntry::kickSettings();
        if (!k.mOn)
            return false;
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return false;
        PassiveRagdollEntry& entry = *found->second;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        if (startKick(entry, right))
            return true;
        // It waits for the body (stepKicks).
        entry.mKickBuffer = 0.4f;
        entry.mKickBufferRight = right;
        return false;
    }

    bool PhysicsSystem::startKick(PassiveRagdollEntry& entry, std::optional<bool> right)
    {
        const auto& k = PassiveRagdollEntry::kickSettings();
        const MWWorld::Ptr actor = entry.getPtr();
        // AERIAL-01: in a jump with flight enough left the kick is the
        // flying kick (PassiveRagdollEntry::flyingKickReady; false with
        // OPENMW_RAGDOLL_AERIAL off: no kick in the air, as before).
        if (actor.isEmpty() || !actor.getClass().isActor() || !entry.mPowered || !entry.mSituationKnown
            || (entry.mSituation.mAirborne && !entry.flyingKickReady()) || entry.kicking()
            || entry.mKickCooldown > 0.0f || !entry.mLeftLeg || !entry.mRightLeg || !entry.mCurrentPhysicsPoseCaptured)
            return false;
        const bool flying = entry.mSituation.mAirborne;
        auto& stats = actor.getClass().getCreatureStats(actor);
        if (stats.getKnockedDown() || stats.isParalyzed() || stats.isDead())
            return false;
        if (entry.mHitStun.active() || entry.mStaggerPosture.active())
            return false;
        const MWWorld::Store<ESM::GameSetting>& gmst = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();
        const float cost = k.mFatigue
            * (gmst.find("fFatigueAttackBase")->mValue.getFloat()
                + actor.getClass().getNormalizedEncumbrance(actor) * gmst.find("fFatigueAttackMult")->mValue.getFloat());
        const bool pays = cost > 0.0f
            && !(actor == MWMechanics::getPlayer() && MWBase::Environment::get().getWorld()->getGodModeState());
        // Tired: a weak kick, down to under half (it was no kick at all, with nothing to show for the press).
        const float power = pays ? std::clamp(stats.getFatigue().getCurrent() / cost, 0.45f, 1.0f) : 1.0f;
        const JPH::Vec3 facing = entry.reactionForward();
        const float cone = std::cos(k.mCone * 3.14159265f / 180.0f);
        const MWWorld::LiveCellRefBase* best = nullptr;
        float nearest = k.mReach + sKickStepIn;
        // AERIAL-01: a flying kick closes on its target through the chamber
        // and the strike - that much further, and from higher above it.
        float above = 0.0f;
        if (flying)
        {
            const RagdollCore::AerialKickInput fly = entry.aerialKickInput();
            nearest += std::hypot(entry.mSituationVelocity.GetX(), entry.mSituationVelocity.GetY())
                * (fly.mChamber + fly.mStrike);
            above = 50.0f;
        }
        for (const auto& [ref, other] : mPassiveRagdolls)
        {
            if (other.get() == &entry || !other->mPowered || !other->mSituationKnown)
                continue;
            const MWWorld::Ptr otherPtr = other->getPtr();
            if (otherPtr.isEmpty() || !otherPtr.getClass().isActor()
                || otherPtr.getClass().getCreatureStats(otherPtr).isDead())
                continue;
            if (actor != MWMechanics::getPlayer() && MWMechanics::isFriendlyPhysicalContact(actor, otherPtr))
                continue;
            const JPH::Vec3 d(other->mSituationCom - entry.mSituationCom);
            const float flat = std::hypot(d.GetX(), d.GetY());
            if (flat < 1.0f || flat > nearest || std::abs(d.GetZ()) > 60.0f + above
                || (d.GetX() * facing.GetX() + d.GetY() * facing.GetY()) / flat < cone)
                continue;
            nearest = flat;
            best = ref;
        }
        // Also target living non-ragdoll creatures (or unpowered actors) within bash/shove reach.
        for (const auto& [ref, otherActor] : mActors)
        {
            if (!otherActor || ref == actor.mRef)
                continue;
            if (const auto ragIt = mPassiveRagdolls.find(ref);
                ragIt != mPassiveRagdolls.end() && ragIt->second && ragIt->second->mPowered)
                continue;
            const MWWorld::Ptr otherPtr = otherActor->getPtr();
            if (otherPtr.isEmpty() || !otherPtr.getClass().isActor()
                || otherPtr.getClass().getCreatureStats(otherPtr).isDead())
                continue;
            if (actor != MWMechanics::getPlayer() && MWMechanics::isFriendlyPhysicalContact(actor, otherPtr))
                continue;
            const osg::Vec3f centre = otherActor->getCollisionObjectPosition();
            const osg::Vec3f half = otherActor->getHalfExtents();
            const float bodyRadius = std::clamp(std::max(half.x(), half.y()) * 0.65f, 0.0f, 55.0f);
            const JPH::Vec3 d(Misc::Convert::toJolt<JPH::RVec3>(centre) - entry.mSituationCom);
            const float flat = std::hypot(d.GetX(), d.GetY());
            const float effDist = std::max(1.0f, flat - bodyRadius);
            if (flat < 1.0f || effDist > nearest || std::abs(d.GetZ()) > std::max(65.0f, half.z() + 35.0f) + above
                || (d.GetX() * facing.GetX() + d.GetY() * facing.GetY()) / flat < cone)
                continue;
            nearest = effDist;
            best = ref;
        }
        // The free leg kicks: the right, unless the right foot is the one
        // under the body (nearer the centre of mass by 8 u or more).
        const auto footGap = [&](const RagdollLegChain& leg) {
            const auto foot = entry.mRagdoll->getWorldBodyPosition(entry.mCurrentPhysicsPose, leg.mFoot);
            if (!foot)
                return 0.0f;
            const JPH::Vec3 d(*foot - entry.mSituationCom);
            return std::hypot(d.GetX(), d.GetY());
        };
        entry.mKickRight = !(footGap(*entry.mRightLeg) + 8.0f < footGap(*entry.mLeftLeg));
        // A foot already in the air is the free one: picking the planted leg
        // waits for the other to land first (up to the plant wait, then no kick).
        if (entry.mFootfallLibrary)
        {
            const auto& kickFeet = entry.mFootfallLibrary->feet();
            if (kickFeet[0].mSwinging != kickFeet[1].mSwinging)
                entry.mKickRight = kickFeet[1].mSwinging;
        }
        if (right)
            entry.mKickRight = *right;
        // AERIAL-01: in the air the jump's leading leg kicks (the right
        // when neither leads).
        if (flying && !right)
            entry.mKickRight = entry.mJumpLeadLeg != 0;
        if (pays)
        {
            auto fatigue = stats.getFatigue();
            fatigue.setCurrent(std::max(std::min(0.0f, fatigue.getCurrent()), fatigue.getCurrent() - cost));
            stats.setFatigue(fatigue);
        }
        entry.endKick(); // nothing of an earlier kick is left
        entry.mKickTime = 0.0f;
        entry.mKickBuffer = 0.0f;
        entry.mKickPower = power;
        // The leg lands from about 74 u between the bodies; the rest is stepped (capped short of their shins).
        entry.mKickStepIn = best && !flying ? std::clamp(nearest - 74.0f, 0.0f, 36.0f) : 0.0f;
        entry.mKickSteppedIn = false;
        entry.mKickGap = best && !flying ? std::max(1.0f, nearest) : 0.0f;
        entry.mKickLanded = false;
        entry.mKickFootSpeed = 0.0f;
        entry.mKickTarget = best;
        entry.mKickAim.reset();
        entry.mKickFootworkAge = 0.0f;
        entry.mKickCost = pays ? cost : 0.0f;
        entry.mKickCooldown = k.mCooldown;
        // AERIAL-01: the flying kick's leg is up at once (no feet to plant).
        entry.mKickFlying = flying;
        entry.mKickSwung = flying;
        // K2_CALM: a kick is thrown from the physical legs, at once (as a
        // blow breaks the hold, PassiveRagdollEntry::registerBlowV2).
        RagdollCore::breakCalmHold(entry.mCalmState);
        entry.mCalm = {};
        entry.mCalm.mDraw = entry.mCalmState.mDraw;
        // Clear any lingering idle BAL3 repair step so BAL3 does not steal the kicking leg.
        if (!entry.mBal3Reaction.running())
            entry.mBal3StepFoot.reset();
        ++entry.mKickCount;
        std::string kickTargetId = "-";
        if (best)
        {
            if (const auto ragIt = mPassiveRagdolls.find(best); ragIt != mPassiveRagdolls.end() && ragIt->second)
                kickTargetId = ragIt->second->getPtr().getCellRef().getRefId().serializeText();
            else if (const auto actIt = mActors.find(best);
                     actIt != mActors.end() && actIt->second && !actIt->second->getPtr().isEmpty())
                kickTargetId = actIt->second->getPtr().getCellRef().getRefId().serializeText();
        }
        Log(Debug::Info) << "RAGDOLL_KICK actor=" << actor.getCellRef().getRefId() << " target=" << kickTargetId
                         << " distance=" << (best ? nearest : -1.0f) << " leg=" << (entry.mKickRight ? "right" : "left")
                         << " fatigue=" << cost << " flying=" << flying << " power=" << power
                         << " step_in=" << entry.mKickStepIn << " asked=" << (right ? (*right ? "right" : "left") : "-");
        return true;
    }

    // KICK-01: the kick's clock, its aim (the target's middle, followed) and
    // the blow - when the kicking foot touches a body of the target in the
    // strike: Morrowind's hand-to-hand damage at the foot's speed (fatigue
    // damage, Hand-to-hand skill, as a fist), and a push of `push u/s` x
    // `push kg` x Strength / 50 (0.6-1.4) x the foot's speed / 350 (0.5-1.25),
    // x 0.8 into a raised guard, through the blow reactions (stagger plan,
    // catch steps, knockdown odds).
    // KICK-01: the leg's muscles - a spring pulling the foot (and half as
    // much the shin) to the kick's point for its time (the chamber, then the
    // aim), with gravity carried, and the pelvis pushed back by the same.
    // KICK-02: the point is the kick path's for this step, in the strike its
    // end (PassiveRagdollEntry::applyKickLeg, RagdollCore::kickPath).
    static void driveKickFoot(JPH::PhysicsSystem& physics, PassiveRagdollEntry& entry, const RagdollLegChain& leg)
    {
        const auto& k = PassiveRagdollEntry::kickSettings();
        // This kick's times (AERIAL-01: a flying kick's are its own).
        const RagdollCore::KickPathInput times = entry.kickPathTimes();
        if (!(k.mDrive > 0.0f) || !entry.mPelvisBodyIndex || entry.mKickTime >= times.mChamber + times.mStrike
            || !entry.mCurrentPhysicsPoseCaptured || !entry.mKickFootPoint)
            return;
        JPH::BodyInterface& bodies = physics.GetBodyInterface();
        const auto geometry = entry.mRagdoll->getHingeLegGeometry(leg.mHip, leg.mKnee, leg.mFoot);
        const auto hip = entry.mRagdoll->getWorldBodyPosition(entry.mCurrentPhysicsPose, leg.mHip);
        if (!geometry || !hip)
            return;
        const auto unit = entry.mRagdoll->getWorldVector(JPH::Vec3::sAxisX());
        const float scale = unit && unit->Length() > 0.0f ? unit->Length() : 1.0f;
        const float yaw = entry.getPtr().getRefData().getPosition().rot[2];
        const JPH::Vec3 forward(std::sin(yaw), std::cos(yaw), 0.0f);
        const JPH::Vec3 right(std::cos(yaw), -std::sin(yaw), 0.0f);
        const JPH::Vec3 up = JPH::Vec3::sAxisZ();
        // The hip joint is at the thigh's top; the thigh body's centre is
        // half a thigh lower.
        const JPH::RVec3 joint = *hip + JPH::RVec3(up * (0.5f * geometry->mUpperOffset.Length() * scale));
        const RagdollCore::KickPoint& at = *entry.mKickFootPoint;
        const JPH::RVec3 goal
            = joint + JPH::RVec3((forward * at.mForward + right * at.mSide + up * at.mUp) * scale);
        const auto& masses = entry.mRagdoll->getBodyMasses();
        const JPH::BodyID pelvis = entry.mRagdoll->getBodyId(*entry.mPelvisBodyIndex);
        const JPH::Vec3 base = bodies.GetLinearVelocity(pelvis);
        const float omega = 2.0f * 3.14159265f * k.mDrive;
        const JPH::Vec3 gravity = physics.GetGravity();
        JPH::Vec3 total = JPH::Vec3::sZero();
        for (const auto& [body, share] : { std::pair{ leg.mFoot, 1.0f }, std::pair{ leg.mKnee, 0.5f } })
        {
            if (body >= masses.size())
                continue;
            const JPH::BodyID id = entry.mRagdoll->getBodyId(body);
            const JPH::Vec3 error(goal - bodies.GetCenterOfMassPosition(id));
            const JPH::Vec3 velocity = bodies.GetLinearVelocity(id) - base;
            const float mass = masses[body] * share;
            JPH::Vec3 force = mass * (omega * omega * error - 1.4f * omega * velocity) - masses[body] * share * gravity;
            // At most 40 body weights of the part (a hard kick, not a launch).
            const float cap = 40.0f * masses[body] * gravity.Length();
            if (force.Length() > cap)
                force *= cap / force.Length();
            bodies.AddForce(id, force);
            total += force;
        }
        bodies.AddForce(pelvis, -total);
    }


    void PhysicsSystem::stepKicks(float dt)
    {
        const auto& k = PassiveRagdollEntry::kickSettings();
        JPH::BodyInterface& bodies = mPhysicsSystem.GetBodyInterface();
        for (auto& [ref, entryPtr] : mPassiveRagdolls)
        {
            PassiveRagdollEntry& entry = *entryPtr;
            entry.mKickCooldown = std::max(0.0f, entry.mKickCooldown - dt);
            if (entry.mKickBuffer > 0.0f)
            {
                const MWWorld::Ptr kicker = entry.getPtr();
                const bool incapacitated = !entry.mPowered || entry.mDying || entry.mSoftRootToppled
                    || entry.mHitStun.active() || entry.rollOwnsBody() || kicker.isEmpty() || !kicker.getClass().isActor()
                    || kicker.getClass().getCreatureStats(kicker).isDead()
                    || kicker.getClass().getCreatureStats(kicker).getKnockedDown();
                if (incapacitated)
                    entry.mKickBuffer = 0.0f;
                else
                {
                    entry.mKickBuffer = std::max(0.0f, entry.mKickBuffer - dt);
                    if (!entry.kicking())
                        startKick(entry, entry.mKickBufferRight);
                }
            }
            if (!entry.kicking())
                continue;
            const RagdollLegChain* leg = entry.kickLeg();
            // This kick's times (AERIAL-01: a flying kick's are its own).
            const RagdollCore::KickPathInput times = entry.kickPathTimes();
            // KICK-02: a blow on the kicker (or a stagger of any cause) ends
            // the kick where it is - the leg is let go (Footfall and the
            // balance steps set it down), the cooldown runs from now, and a
            // blow costs the kick's fatigue again.
            if (entry.mPowered && (entry.mHitStun.active() || entry.mStaggerPosture.active()))
            {
                const MWWorld::Ptr kicker = entry.getPtr();
                const bool blow = entry.mHitStun.active();
                if (!blow)
                    entry.mKickCost = 0.0f;
                if (entry.mKickCost > 0.0f && !kicker.isEmpty() && kicker.getClass().isActor())
                {
                    auto& kickerStats = kicker.getClass().getCreatureStats(kicker);
                    auto fatigue = kickerStats.getFatigue();
                    fatigue.setCurrent(fatigue.getCurrent() - entry.mKickCost);
                    kickerStats.setFatigue(fatigue);
                }
                Log(Debug::Info) << "RAGDOLL_KICK_END actor=" << kicker.getCellRef().getRefId()
                                 << " reason=" << (blow ? "struck" : "stagger") << " at=" << entry.mKickTime
                                 << " up=" << entry.mKickSwung
                                 << " landed=" << entry.mKickLanded << " fatigue=" << entry.mKickCost;
                entry.mKickCooldown = std::max(entry.mKickCooldown, k.mCooldown);
                entry.endKick();
                continue;
            }
            // AERIAL-01: a flying kick ends with its flight - the legs are
            // the landing's from the fade's clear time before the touchdown
            // (PassiveRagdollEntry::flyingKickHolds).
            if (entry.mKickFlying && !entry.flyingKickHolds())
            {
                Log(Debug::Info) << "RAGDOLL_KICK_END actor=" << entry.getPtr().getCellRef().getRefId()
                                 << " reason=touchdown at=" << entry.mKickTime << " landed=" << entry.mKickLanded
                                 << " jump=" << entry.mJumpAirborne << " airborne="
                                 << (entry.mSituationKnown && entry.mSituation.mAirborne)
                                 << " touchdown_in="
                                 << (entry.mSituationKnown ? entry.mSituation.mTimeToTouchdown : -1.0f);
                entry.endKick();
                continue;
            }
            // KICK-02: the clock waits until the leg is up - Footfall swings
            // it once both feet are down and the body has slowed
            // (PassiveRagdollEntry::stepKickFootwork). At most `wait` s.
            // Where Footfall is not stepping the body (held,
            // braced, off) the leg kicks over the pose alone, as KICK-01.
            entry.mKickFootworkAge += dt;
            if (!entry.mKickSwung && entry.mPowered && leg)
            {
                if (entry.mKickFootworkAge > 0.1f)
                    entry.mKickSwung = true;
                else
                {
                    entry.mKickWait += dt;
                    if (entry.mKickWait <= k.mPlantWait)
                        continue;
                    // Unplanted: the leg kicks over the pose alone.
                    entry.mKickSwung = true;
                }
            }
            // AERIAL-01: a flying kick that has not landed keeps its leg out
            // while the flight lasts (flyingKickHolds, above, ends it).
            entry.mKickTime = entry.mKickFlying
                ? RagdollCore::stepAerialKickTime(entry.aerialKickInput(), entry.mKickTime, dt, entry.mKickLanded,
                      PassiveRagdollEntry::aerialSettings().mKickHold)
                : entry.mKickTime + dt;
            if (entry.mKickTime >= times.mChamber + times.mStrike + times.mRecover || !entry.mPowered || !leg
                || leg->mFoot >= entry.mRagdoll->getBodyCount())
            {
                Log(Debug::Info) << "RAGDOLL_KICK_END actor=" << entry.getPtr().getCellRef().getRefId()
                                 << " landed=" << entry.mKickLanded << " foot_speed=" << entry.mKickFootSpeed;
                entry.endKick();
                continue;
            }
            // Dynamically acquire or refresh a target in front during chamber/strike so kicks
            // started slightly out of range or while turning into an enemy still track and connect.
            if (!entry.mKickTarget
                || (mPassiveRagdolls.find(static_cast<const MWWorld::LiveCellRefBase*>(entry.mKickTarget))
                        == mPassiveRagdolls.end()
                    && mActors.find(static_cast<const MWWorld::LiveCellRefBase*>(entry.mKickTarget)) == mActors.end()))
            {
                const JPH::Vec3 facing = entry.reactionForward();
                const float cone = std::cos(k.mCone * 3.14159265f / 180.0f);
                float nearest = k.mReach + sKickStepIn;
                const MWWorld::LiveCellRefBase* dynBest = nullptr;
                for (const auto& [otherRef, other] : mPassiveRagdolls)
                {
                    if (other.get() == &entry || !other->mPowered || !other->mSituationKnown)
                        continue;
                    const MWWorld::Ptr oPtr = other->getPtr();
                    if (oPtr.isEmpty() || !oPtr.getClass().isActor()
                        || oPtr.getClass().getCreatureStats(oPtr).isDead())
                        continue;
                    if (entry.getPtr() != MWMechanics::getPlayer()
                        && MWMechanics::isFriendlyPhysicalContact(entry.getPtr(), oPtr))
                        continue;
                    const JPH::Vec3 d(other->mSituationCom - entry.mSituationCom);
                    const float flat = std::hypot(d.GetX(), d.GetY());
                    if (flat < 1.0f || flat > nearest || std::abs(d.GetZ()) > 65.0f
                        || (d.GetX() * facing.GetX() + d.GetY() * facing.GetY()) / flat < cone)
                        continue;
                    nearest = flat;
                    dynBest = otherRef;
                }
                if (dynBest)
                    entry.mKickTarget = dynBest;
            }
            const auto target = mPassiveRagdolls.find(static_cast<const MWWorld::LiveCellRefBase*>(entry.mKickTarget));
            const JPH::BodyID footId = entry.mRagdoll->getBodyId(leg->mFoot);
            const JPH::Vec3 footVelocity = bodies.GetLinearVelocity(footId);
            if (!entry.mKickLanded && entry.kickStriking())
                entry.mKickFootSpeed = std::max(entry.mKickFootSpeed, footVelocity.Length());
            if (target == mPassiveRagdolls.end() || !target->second->mPowered || !target->second->mRagdoll)
            {
                const auto actIt = mActors.find(static_cast<const MWWorld::LiveCellRefBase*>(entry.mKickTarget));
                if (actIt != mActors.end() && actIt->second && !actIt->second->getPtr().isEmpty()
                    && !actIt->second->getPtr().getClass().getCreatureStats(actIt->second->getPtr()).isDead())
                {
                    Actor* victimActor = actIt->second.get();
                    const MWWorld::Ptr victimPtr = victimActor->getPtr();
                    const osg::Vec3f centre = victimActor->getCollisionObjectPosition();
                    const osg::Vec3f half = victimActor->getHalfExtents();
                    entry.mKickAim = Misc::Convert::toJolt<JPH::RVec3>(centre);
                    driveKickFoot(mPhysicsSystem, entry, *leg);
                    if (!entry.mKickLanded && entry.kickStriking())
                    {
                        const JPH::RVec3 footPos = bodies.GetCenterOfMassPosition(footId);
                        const float radius = std::max(half.x(), half.y()) + 10.0f;
                        const float bottom = centre.z() - half.z();
                        const float top = centre.z() + half.z();
                        const float clampedZ = std::clamp(static_cast<float>(footPos.GetZ()), bottom, std::max(bottom, top));
                        const float dist = std::hypot(static_cast<float>(footPos.GetX()) - centre.x(),
                            static_cast<float>(footPos.GetY()) - centre.y(),
                            static_cast<float>(footPos.GetZ()) - clampedZ);
                        if (dist <= radius)
                        {
                            const MWWorld::Ptr kicker = entry.getPtr();
                            if (kicker != MWMechanics::getPlayer()
                                && MWMechanics::isFriendlyPhysicalContact(kicker, victimPtr))
                                continue;
                            entry.mKickLanded = true;
                            entry.mKickTime = std::max(entry.mKickTime, times.mChamber + times.mStrike);
                            const float footSpeed = std::max(140.0f, entry.mKickFootSpeed);
                            MWMechanics::applyPhysicalHandStrike(kicker, victimPtr, Misc::Convert::toOsg(footPos),
                                footSpeed, entry.mKickPower, RagdollCore::PhysicalDefenseOutcome::Hit);
                            const RagdollCore::CreatureCombatProfile profile = creatureCombatProfileFor(victimPtr, &half);
                            const JPH::Vec3 d(Misc::Convert::toJolt<JPH::RVec3>(centre) - entry.mSituationCom);
                            const float flat = std::max(1.0f, std::hypot(d.GetX(), d.GetY()));
                            const float str = !kicker.isEmpty() && kicker.getClass().isActor()
                                ? kicker.getClass().getCreatureStats(kicker).getAttribute(ESM::Attribute::Strength).getModified()
                                : 50.0f;
                            const float rawPush = 220.0f * entry.mKickPower * std::clamp(str / 50.0f, 0.7f, 1.45f)
                                * std::clamp(footSpeed / 320.0f, 0.65f, 1.30f);
                            const float massScale = std::clamp(75.0f / std::max(25.0f, profile.mMassKg), 0.20f, 1.50f);
                            osg::Vec3f force = victimActor->getInertialForce();
                            force.x() += (d.GetX() / flat) * (rawPush * massScale);
                            force.y() += (d.GetY() / flat) * (rawPush * massScale);
                            force.z() += 24.0f * std::min(1.0f, massScale);
                            victimActor->setInertialForce(force);
                            auto& vStats = victimPtr.getClass().getCreatureStats(victimPtr);
                            if ((!profile.mHasHyperArmorAttack || !vStats.getAttackingOrSpell())
                                && rawPush >= profile.mPoiseThreshold * 0.58f)
                                vStats.setHitRecovery(true);
                            playCreatureMaterialSound(
                                victimPtr, creatureMaterialSoundTier(profile.mMaterial), 0.80f, 0.96f);
                        }
                    }
                    continue;
                }
                entry.mKickAim.reset();
                driveKickFoot(mPhysicsSystem, entry, *leg);
                continue;
            }
            PassiveRagdollEntry& victim = *target->second;
            // The aim: the abdomen (else the pelvis or chest).
            std::optional<std::uint32_t> aimBody;
            for (const auto region : { RagdollCore::AnatomicalRegion::Abdomen, RagdollCore::AnatomicalRegion::Pelvis,
                     RagdollCore::AnatomicalRegion::Chest })
            {
                for (std::size_t i = 0; i < victim.mBodyRegions.size() && !aimBody; ++i)
                    if (victim.mBodyRegions[i] == region && !victim.isDetachedWeaponBody(i)
                        && i < victim.mRagdoll->getBodyCount())
                        aimBody = static_cast<std::uint32_t>(i);
                if (aimBody)
                    break;
            }
            if (aimBody)
                entry.mKickAim = bodies.GetCenterOfMassPosition(victim.mRagdoll->getBodyId(*aimBody));
            driveKickFoot(mPhysicsSystem, entry, *leg);
            if (entry.mKickLanded || !entry.kickStriking())
                continue;
            // Touching: the kicking foot or shin within 6 u of one of the target's bodies.
            std::array<JPH::TransformedShape, 2> kickShapes;
            std::size_t kickShapeCount = 0;
            for (const std::size_t kBody : { leg->mFoot, leg->mKnee })
            {
                if (kBody >= entry.mRagdoll->getBodyCount())
                    continue;
                JPH::BodyLockRead lock(mPhysicsSystem.GetBodyLockInterface(), entry.mRagdoll->getBodyId(kBody));
                if (lock.Succeeded() && lock.GetBody().GetTransformedShape().mShape)
                    kickShapes[kickShapeCount++] = lock.GetBody().GetTransformedShape();
            }
            std::optional<std::uint32_t> struck;
            for (std::size_t body = 0; kickShapeCount > 0 && body < victim.mRagdoll->getBodyCount(); ++body)
            {
                if (victim.isDetachedWeaponBody(body))
                    continue;
                JPH::TransformedShape targetShape;
                {
                    JPH::BodyLockRead lock(mPhysicsSystem.GetBodyLockInterface(), victim.mRagdoll->getBodyId(body));
                    if (lock.Succeeded())
                        targetShape = lock.GetBody().GetTransformedShape();
                }
                if (!targetShape.mShape)
                    continue;
                for (std::size_t ks = 0; ks < kickShapeCount; ++ks)
                    if (RagdollCore::contactShapesWithinDistance(kickShapes[ks], targetShape, 6.0f))
                    {
                        struck = static_cast<std::uint32_t>(body);
                        break;
                    }
                if (struck)
                    break;
            }
            if (!struck)
                continue;
            const MWWorld::Ptr kicker = entry.getPtr();
            const MWWorld::Ptr victimPtr = victim.getPtr();
            if (kicker != MWMechanics::getPlayer() && MWMechanics::isFriendlyPhysicalContact(kicker, victimPtr))
                continue;
            entry.mKickLanded = true;
            // The leg comes back from here.
            entry.mKickTime = std::max(entry.mKickTime, times.mChamber + times.mStrike);
            const JPH::RVec3 point = bodies.GetCenterOfMassPosition(footId);
            const JPH::Vec3 relative = footVelocity - bodies.GetLinearVelocity(victim.mRagdoll->getBodyId(*struck));
            const float footSpeed = std::max(entry.mKickFootSpeed, relative.Length());
            const auto region
                = *struck < victim.mBodyRegions.size() ? victim.mBodyRegions[*struck] : RagdollCore::AnatomicalRegion::Abdomen;
            // KICK-02 (user 11-17 "it is OP"): a victim steady on its feet is
            // shoved back `steady carry` at most and stays up; only one
            // already off balance is thrown and felled. Read before this
            // kick's own damage and reaction reach it.
            RagdollCore::KickVictimBalance balance;
            balance.mStaggered = victim.mHitStun.active() || victim.mStaggerPosture.active();
            balance.mAirborne = victim.mJumpAirborne || (victim.mSituationKnown && victim.mSituation.mAirborne);
            balance.mOneLegged = victim.kicking() && victim.mKickSwung;
            if (victim.mFootfallLibrary)
            {
                const auto& victimFeet = victim.mFootfallLibrary->feet();
                balance.mStepping = victimFeet[0].mSwinging || victimFeet[1].mSwinging;
            }
            if (victim.mSituationKnown)
                balance.mSpeed
                    = JPH::Vec3(victim.mSituationVelocity.GetX(), victim.mSituationVelocity.GetY(), 0.0f).Length();
            {
                const auto& victimFatigue = victimPtr.getClass().getCreatureStats(victimPtr).getFatigue();
                if (victimFatigue.getModified() > 0.0f)
                    balance.mFatigue = victimFatigue.getCurrent() / victimFatigue.getModified();
            }
            const auto damage = MWMechanics::applyPhysicalHandStrike(kicker, victimPtr, Misc::Convert::toOsg(point),
                footSpeed, entry.mKickPower, RagdollCore::PhysicalDefenseOutcome::Hit);
            const JPH::Vec3 d(victim.mSituationCom - entry.mSituationCom);
            const float flat = std::max(1.0f, std::hypot(d.GetX(), d.GetY()));
            const JPH::Vec3 direction = JPH::Vec3(d.GetX() / flat, d.GetY() / flat, 0.1f).Normalized();
            const auto& kickerStats = kicker.getClass().getCreatureStats(kicker);
            // K2_PUSH_KICK: Strength, the body behind the sole, the run-in.
            RagdollCore::PushKickInput kickIn;
            kickIn.mStrength = kickerStats.getAttribute(ESM::Attribute::Strength).getModified();
            kickIn.mHandToHand = kicker.getClass().getSkill(kicker, ESM::Skill::HandToHand);
            {
                RagdollCore::RagdollMomentum momentum;
                if (entry.mRagdoll && entry.mRagdoll->captureMomentum(momentum) && momentum.mTotalMass > 0.0f)
                {
                    kickIn.mKickerMass = momentum.mTotalMass;
                    kickIn.mKickerAlong = (momentum.mLinearMomentum / momentum.mTotalMass)
                                              .Dot(JPH::Vec3(direction.GetX(), direction.GetY(), 0.0f));
                    // AERIAL-01: a flying kick's run-in is the closing
                    // speed - the victim's own speed along the kick taken
                    // off (a foe running in meets it harder, one backing
                    // away softer).
                    if (entry.mKickFlying && victim.mSituationKnown)
                        kickIn.mKickerAlong -= JPH::Vec3(victim.mSituationVelocity.GetX(),
                            victim.mSituationVelocity.GetY(), 0.0f)
                                                   .Dot(JPH::Vec3(direction.GetX(), direction.GetY(), 0.0f));
                }
            }
            kickIn.mFootSpeed = footSpeed;
            kickIn.mLegMass = k.mMass;
            kickIn.mBaseSpeed = k.mSpeed * entry.mKickPower;
            kickIn.mGuarded = victim.mGuardActive;
            {
                float victimMass = 0.0f;
                const auto& victimMasses = victim.mRagdoll->getBodyMasses();
                for (std::size_t i = 0; i < victimMasses.size(); ++i)
                    if (!victim.isDetachedWeaponBody(i))
                        victimMass += victimMasses[i];
                if (victimMass > 0.0f)
                    kickIn.mVictimMass = victimMass;
            }
            kickIn.mVictimOffBalance = RagdollCore::kickFindsOffBalance(balance);
            RagdollCore::PushKickSettings pushSettings = k2PushKick();
            pushSettings.mSteadyCarryCap = k.mSteadyCarry;
            const RagdollCore::PushKick kickPush = RagdollCore::pushKick(kickIn, pushSettings);
            RagdollCore::Blow blow;
            blow.mId = RagdollCore::nextBlowId();
            blow.mPhysicsStep = mJoltStepSerial;
            blow.mAttacker = entry.mSerial;
            blow.mVictim = victim.mSerial;
            blow.mKind = RagdollCore::BlowKind::Fist;
            blow.mRegion = region;
            blow.mBodyIndex = *struck;
            blow.mDirection = direction;
            blow.mPoint = point;
            blow.mAttackerToVictim = JPH::Vec3(direction.GetX(), direction.GetY(), 0.0f).Normalized();
            blow.mApproachSpeed = kickPush.mSpeed;
            blow.mCarriedMass = kickPush.mMass;
            blow.mBodyCarry = kickPush.mCarry;
            blow.mDamage = damage ? damage->mFinalDamage : 0.0f;
            blow.mReactionImpulse = 0.0f;
            blow.mVictimState = victim.blowVictimState();
            const float pushed = applyBlowReaction(victim, blow);
            // A kick this heavy puts its victim on the ground, along the kick.
            if (kickPush.mFells && victim.mPowered && !victim.mSoftRootToppled && victim.mFallDecidedTime >= 1.5f
                && !victimPtr.getClass().getCreatureStats(victimPtr).isDead())
                victim.decideFall("kick", { blow.mAttackerToVictim.GetX(), blow.mAttackerToVictim.GetY() });
            // The kicker pays for a heavy kick with its own balance: its body
            // takes the recoil, back along the kick (user 11-03: "the drawback
            // of kicking is that it will unbalance you").
            if (kickPush.mRecoil > 0.0f)
                for (std::size_t i = 0; i < entry.mRagdoll->getBodyCount(); ++i)
                    if (!entry.isDetachedWeaponBody(i))
                        bodies.AddLinearVelocity(entry.mRagdoll->getBodyId(i), -blow.mAttackerToVictim * kickPush.mRecoil);
            ++entry.mKickHitCount;
            if (kicker == MWMechanics::getPlayer())
                entry.mCameraKick = std::max(entry.mCameraKick, 0.3f);
            Log(Debug::Info) << "RAGDOLL_KICK_HIT actor=" << kicker.getCellRef().getRefId()
                             << " victim=" << victimPtr.getCellRef().getRefId()
                             << " region=" << static_cast<int>(region) << " foot_speed=" << footSpeed
                             << " push=" << blow.mApproachSpeed << " mass=" << blow.mCarriedMass
                             << " pushed=" << pushed << " carry=" << kickPush.mCarry << " recoil=" << kickPush.mRecoil << " fells=" << kickPush.mFells
                             << " off_balance=" << kickIn.mVictimOffBalance << " staggered=" << balance.mStaggered
                             << " airborne=" << balance.mAirborne << " stepping=" << balance.mStepping
                             << " speed=" << balance.mSpeed << " fatigue_share=" << balance.mFatigue
                             << " damage=" << blow.mDamage << " guard=" << victim.mGuardActive
                             << " at=" << entry.mKickTime;
        }
    }

    bool PhysicsSystem::applyTestBlow(const MWWorld::ConstPtr& ptr, std::string_view bodyName,
        const osg::Vec3f& direction, float speed, float mass, float damage)
    {
        if (!direction.valid() || direction.length2() <= 1e-6f || !std::isfinite(speed) || speed < 0.0f
            || !std::isfinite(mass) || mass < 0.0f || !std::isfinite(damage) || damage < 0.0f)
            return false;
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return false;
        PassiveRagdollEntry& entry = *found->second;
        const RagdollCore::RagdollProfile* profile
            = entry.mRuntimeProfile ? entry.mRuntimeProfile.get() : mPassiveRagdollProfile.get();
        if (!profile)
            return false;
        std::optional<std::uint32_t> body;
        for (std::size_t i = 0; i < profile->mBodies.size(); ++i)
            if (profile->mBodies[i].mName == bodyName)
                body = static_cast<std::uint32_t>(i);
        if (!body || *body >= entry.mRagdoll->getBodyCount())
            return false;
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        osg::Vec3f unit = direction;
        unit.normalize();
        RagdollCore::Blow blow;
        blow.mId = RagdollCore::nextBlowId();
        blow.mPhysicsStep = mJoltStepSerial;
        blow.mVictim = entry.mSerial;
        blow.mKind = RagdollCore::BlowKind::Scripted;
        blow.mRegion = RagdollCore::regionForBodyName(bodyName);
        blow.mBodyIndex = *body;
        blow.mDirection = Misc::Convert::toJolt<JPH::Vec3>(unit);
        // The surface facing the blow: a few units back from the centre.
        const JPH::RVec3 centre = mPhysicsSystem.GetBodyInterface().GetCenterOfMassPosition(
            entry.mRagdoll->getBodyId(*body));
        blow.mPoint = centre - JPH::RVec3(blow.mDirection * 6.0f);
        blow.mAttackerToVictim = JPH::Vec3(blow.mDirection.GetX(), blow.mDirection.GetY(), 0.0f);
        blow.mApproachSpeed = speed;
        blow.mCarriedMass = mass;
        blow.mDamage = damage;
        blow.mReactionImpulse
            = damage * MWMechanics::getPhysicalReactionPerDamage() * regionReactionScale(blow.mRegion);
        blow.mVictimState = entry.blowVictimState();
        const float pushed = applyBlowReaction(entry, blow);
        Log(Debug::Info) << "RAGDOLL_TEST_BLOW victim=" << ptr.getCellRef().getRefId() << " body=" << bodyName
                         << " region=" << RagdollCore::regionName(blow.mRegion) << " speed=" << speed
                         << " mass=" << mass << " damage=" << damage << " reaction=" << blow.mReactionImpulse
                         << " pushed=" << pushed;
        return true;
    }


    bool PhysicsSystem::applyPassiveRagdollImpulseAtPoint(
        const MWWorld::ConstPtr& ptr, const osg::Vec3f& impulse, const osg::Vec3f& worldPoint)
    {
        if (!impulse.valid() || !worldPoint.valid())
            return false;
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end())
            return false;

        // A qualifying hit interrupts the victim's own movement for a moment.
        // During recovery the same measured impulse also releases the recovery
        // motors so a later request starts from the body's new physical state.
        // The reaction itself is registered below, once the struck body (and
        // therefore the hit region) is known.
        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        JPH::BodyInterface& bodyInterface = mPhysicsSystem.GetBodyInterface();
        if (!found->second->mRisePunishedThisFall && impulse.length() >= 2600.0f
            && found->second->mControllerOutput
            && (found->second->mControllerOutput->mMode == RagdollCore::ActiveControllerMode::GettingUp
                || found->second->mControllerOutput->mMode == RagdollCore::ActiveControllerMode::BlendBack))
        {
            found->second->mRecoveryInterrupted = true;
            found->second->mRisePunishedThisFall = true;
        }
        const JPH::RVec3 point = Misc::Convert::toJolt<JPH::RVec3>(worldPoint);
        std::optional<JPH::BodyID> nearest;
        std::size_t nearestIndex = 0;
        JPH::RVec3 nearestCenter = JPH::RVec3::sZero();
        float nearestDistanceSq = std::numeric_limits<float>::max();
        for (std::size_t i = 0; i < found->second->mRagdoll->getBodyCount(); ++i)
        {
            const JPH::BodyID bodyId = found->second->mRagdoll->getBodyId(i);
            const JPH::RVec3 center = bodyInterface.GetCenterOfMassPosition(bodyId);
            const float distanceSq = static_cast<float>((center - point).LengthSq());
            if (distanceSq < nearestDistanceSq)
            {
                nearestDistanceSq = distanceSq;
                nearest = bodyId;
                nearestIndex = i;
                nearestCenter = center;
            }
        }
        if (!nearest)
            return false;
        // Register the hit against the region that was actually struck: the
        // same scaling and tier caps the physical contact path uses, so an
        // animation punch to the head flinches and one to the shin can drop.
        {
            RagdollCore::AnatomicalRegion region = RagdollCore::AnatomicalRegion::Unknown;
            if (mPassiveRagdollProfile && nearestIndex < mPassiveRagdollProfile->mBodies.size())
                region = RagdollCore::regionForBodyName(
                    mPassiveRagdollProfile->mBodies[nearestIndex].mName);
            const float reactionImpulse = impulse.length() * regionReactionScale(region);
            found->second->registerBlowV2(reactionImpulse, RagdollCore::regionCanKnockDown(region));
            found->second->noteKnockingBlow(
                JPH::Vec3(impulse.x(), impulse.y(), impulse.z()), RagdollCore::regionCanKnockDown(region));
            found->second->beginDaze(region, reactionImpulse);
            // The animation hit path only carries its impulse; price the
            // ledger entry with the same impulse-per-damage the physical
            // strikes use, so both paths tint alike.
            if (const float perDamage = MWMechanics::getPhysicalReactionPerDamage(); perDamage > 0.0f)
                found->second->addRegionDamage(region, impulse.length() / perDamage);
            found->second->addKinematicRootReactionKick(
                JPH::Vec3(impulse.x(), impulse.y(), 0.0f), reactionImpulse);
        }
        // The contact sample can sit on a plane in front of the actor; limit
        // the lever arm so the impulse cannot spin a small body absurdly.
        constexpr float maximumLeverArm = 10.0f;
        JPH::Vec3 lever = JPH::Vec3(point - nearestCenter);
        const float leverLength = lever.Length();
        if (leverLength > maximumLeverArm)
            lever *= maximumLeverArm / leverLength;
        bodyInterface.AddImpulse(*nearest, Misc::Convert::toJolt<JPH::Vec3>(impulse), nearestCenter + lever);
        found->second->observeBalanceDisturbance(mJoltStepSerial, impulse.length(), *nearest);
        if (mPassiveRagdollReplays.contains(ptr.mRef))
        {
            const auto appliedPoint = nearestCenter + lever;
            Log(Debug::Info) << std::dec << std::setprecision(17)
                << "RAGDOLL_REPLAY_COMBAT_IMPULSE schema=1 integer_radix=10"
                << " player=" << (ptr == MWMechanics::getPlayer()) << " next_step=" << mJoltStepSerial
                << " body=" << nearestIndex << " impulse=" << impulse.x() << ',' << impulse.y() << ',' << impulse.z()
                << " point=" << appliedPoint.GetX() << ',' << appliedPoint.GetY() << ',' << appliedPoint.GetZ()
                << " requested_point=" << worldPoint.x() << ',' << worldPoint.y() << ',' << worldPoint.z()
                << " stun_remaining=" << found->second->mHitStun.mRemaining;
        }
        return true;
    }

    std::uint64_t PhysicsSystem::nextCombatReactionId()
    {
        if (mNextCombatReactionSerial == 0)
            mNextCombatReactionSerial = 1;
        return mNextCombatReactionSerial++;
    }

    bool PhysicsSystem::applyCombatReactionAtPoint(const MWWorld::ConstPtr& ptr, std::uint64_t reactionId,
        const osg::Vec3f& impulse, const osg::Vec3f& worldPoint)
    {
        if (!impulse.valid() || !worldPoint.valid())
            return false;
        const auto found = mPassiveRagdolls.find(ptr.mRef);
        if (found == mPassiveRagdolls.end() || !found->second->mPowered || !found->second->mControllerOutput)
            return false;
        auto preview = found->second->mHitStun;
        preview.begin(impulse.length(), found->second->mSteeringProfile);
        const RagdollCore::CombatReactionCommand command{
            reactionId,
            { worldPoint.x(), worldPoint.y(), worldPoint.z() },
            { impulse.x(), impulse.y(), impulse.z() },
            preview.mRemaining,
        };
        if (!found->second->mCombatReactions.accept(
                command, found->second->mControllerOutput->mMode, mJoltStepSerial))
            return false;
        return applyPassiveRagdollImpulseAtPoint(ptr, impulse, worldPoint);
    }

}
