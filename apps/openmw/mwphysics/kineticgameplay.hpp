#ifndef OPENMW_MWPHYSICS_KINETICGAMEPLAY_HPP
#define OPENMW_MWPHYSICS_KINETICGAMEPLAY_HPP

// Non-physics gameplay state owned by PhysicsSystem via std::unique_ptr:
// magic spell contact notes & pending blows, live-palm touch spell windows,
// linked dropped corpse weapons, creature defense cooldowns, pending shoves,
// and multiplayer duel net-puppet queues. Not included by physicssystem.hpp.

#include <algorithm>
#include <cstdint>
#include <deque>
#include <string>
#include <unordered_map>
#include <vector>

#include <osg/Vec3f>

#include <components/esm/refid.hpp>
#include <ragdollcore/spellblow.hpp>

#include "../mwworld/kineticnet.hpp"
#include "../mwworld/ptr.hpp"

namespace MWPhysics
{
    struct SpellContactNote
    {
        osg::Vec3f mPoint;
        osg::Vec3f mTravel;
        std::uint64_t mContactStep = 0; // 0 = none
        bool mIsBolt = true;
        osg::Vec3f mCentre;
        float mRadius = 0.0f;
        std::uint64_t mBurstStep = 0; // 0 = none
    };

    struct PendingSpellBlow
    {
        const MWWorld::LiveCellRefBase* mTarget = nullptr;
        std::string mCaster; // for the log
        osg::Vec3f mFromCaster; // caster to target, when no contact was noted
        RagdollCore::SpellBlowShape mShape;
        float mMagnitude = 0.0f;
        float mFalloff = 1.0f;
    };

    struct LivePalmTouch
    {
        const MWWorld::LiveCellRefBase* mCaster = nullptr;
        ESM::RefId mSpellId; // spell RefId or enchanted item RefId
        float mTimeLeft = 0.0f;
        float mDuration = 0.65f;
        bool mIsEnchantment = false;
        std::string mSourceName;
        ESM::RefId mEnchantmentId;
        ESM::RefNum mItem;
    };

    // Bidirectional link between a dead actor's physically dropped weapon on the
    // ground and the copy kept in its corpse inventory (no lost loot, no dupes).
    struct LinkedDroppedWeapon
    {
        const MWWorld::LiveCellRefBase* mCorpseRef = nullptr;
        const MWWorld::LiveCellRefBase* mWorldItemRef = nullptr;
        ESM::RefNum mCorpseRefNum;
        ESM::RefNum mWorldItemRefNum;
        ESM::RefId mRecordId;
        int mInitialInvCount = 0;
        bool mDeletingWorld = false;
    };

    struct CreatureDefenseState
    {
        double mLastDeflectTime = -10.0;
        double mLastEvadeTime = -10.0;
        int mEvadeSide = 1;
        std::uint64_t mLastEvadeSwingId = 0;
        bool mEvadedLastSwing = false;
        std::uint32_t mEvadeSwingsSeen = 0;
    };

    // SHOVE-01: pushes waiting for the hands to arrive.
    struct PendingShove
    {
        const MWWorld::LiveCellRefBase* mShover = nullptr;
        const MWWorld::LiveCellRefBase* mTarget = nullptr;
        float mLeft = 0.0f;
        float mStrength = 1.0f;
        int mExtraClicks = 0; // rapid right clicks after the double click
        float mTotal = 0.0f; // mLeft at the start: the latest the push lands (s)
        // SHOVE-03: s from the start before a hand's arrival counts as the
        // push (the path's strike under way); < 0: the brace reach's own
        // (0.15 s on a body, 0.12 s on a creature).
        float mEarliest = -1.0f;
        // The shover's closing speed on the target as the shove began, u/s
        // (shoveRunIn): by the time the hands land a runner is against the
        // target and carrying it, and the closing speed read then is near 0
        // (SHOVE-RUN-01: 16.8 at a 610 u/s sprint).
        float mClosingAtStart = 0.0f;
    };

    struct KineticGameplayState
    {
        // Multiplayer duel net-puppet state & queues
        const MWWorld::LiveCellRefBase* mNetPuppetRef = nullptr;
        std::uint64_t mNetPuppetSerial = 0;
        bool mNetActive = false;
        std::deque<MWWorld::NetPose> mNetPuppetPoses;
        double mNetPlayback = -1;
        bool mNetBodyCountWarned = false;
        std::vector<MWWorld::NetBlow> mNetBlowsIn;
        std::vector<MWWorld::NetPose> mNetPlayerPoses;
        std::vector<MWWorld::NetBlow> mNetBlowsOut;
        std::vector<MWWorld::NetClash> mNetClashesIn;
        std::vector<MWWorld::NetClash> mNetClashesOut;
        std::vector<MWWorld::NetWound> mNetWoundsIn;
        std::vector<MWWorld::NetWound> mNetWoundsOut;

        // Magic on the body (MAGIC-DESIGN.md)
        std::unordered_map<const MWWorld::LiveCellRefBase*, SpellContactNote> mSpellContacts;
        std::vector<PendingSpellBlow> mPendingSpellBlows;
        std::vector<LivePalmTouch> mLivePalmTouches;

        // Linked dropped corpse weapons & creature defense cooldowns
        std::unordered_map<const MWWorld::LiveCellRefBase*, CreatureDefenseState> mCreatureDefenseStates;
        std::vector<LinkedDroppedWeapon> mLinkedDroppedWeapons;
        std::vector<ESM::RefNum> mDeferredLinkedDropDeletes;
        float mLinkedDropCheckAccum = 0.0f;

        // Pending shoves
        std::vector<PendingShove> mPendingShoves;
        // Gradual post-get-up Second Wind fatigue buildup remaining per actor
        std::unordered_map<const MWWorld::LiveCellRefBase*, float> mSecondWindRemaining;

        void clear()
        {
            mCreatureDefenseStates.clear();
            mLinkedDroppedWeapons.clear();
            mDeferredLinkedDropDeletes.clear();
            mLinkedDropCheckAccum = 0.0f;
            mSpellContacts.clear();
            mPendingSpellBlows.clear();
            mLivePalmTouches.clear();
            mPendingShoves.clear();
            mSecondWindRemaining.clear();
        }

        void eraseRef(const MWWorld::LiveCellRefBase* ref)
        {
            mCreatureDefenseStates.erase(ref);
            mSpellContacts.erase(ref);
            mSecondWindRemaining.erase(ref);
            std::erase_if(mPendingSpellBlows,
                [&](const PendingSpellBlow& blow) { return blow.mTarget == ref; });
            std::erase_if(mLivePalmTouches,
                [&](const LivePalmTouch& touch) { return touch.mCaster == ref; });
            std::erase_if(mPendingShoves,
                [&](const PendingShove& shove) { return shove.mShover == ref || shove.mTarget == ref; });
        }
    };
}

#endif
