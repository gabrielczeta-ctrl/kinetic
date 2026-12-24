#ifndef GAME_MWMECHANICS_AICOMBAT_H
#define GAME_MWMECHANICS_AICOMBAT_H

#include "aitemporarybase.hpp"
#include "aitimer.hpp"
#include "movement.hpp"
#include "typedaipackage.hpp"

#include "../mwworld/cellstore.hpp" // for Doors

#include <components/esm3/loadpgrd.hpp>
#include <ragdollcore/aithreat.hpp>
#include <ragdollcore/crowdroom.hpp>
#include <ragdollcore/dueltactics.hpp>
#include <ragdollcore/spellblow.hpp>

namespace ESM
{
    namespace AiSequence
    {
        struct AiCombat;
    }
}

namespace MWMechanics
{
    class Action;

    /// \brief This class holds the variables AiCombat needs which are deleted if the package becomes inactive.
    struct AiCombatStorage : AiTemporaryBase
    {
        float mAttackCooldown;
        AiReactionTimer mReaction;
        float mTimerCombatMove;
        bool mReadyToAttack;
        bool mShouldApproach{ true };
        bool mAttack;
        float mAttackRange;
        bool mCombatMove;
        bool mRotateMove;
        const MWWorld::CellStore* mCell;
        std::unique_ptr<Action> mCurrentAction;
        float mActionCooldown;
        float mStrength;
        bool mForceNoShortcut;
        ESM::Position mShortcutFailPos;
        MWMechanics::Movement mMovement;

        enum FleeState
        {
            FleeState_None,
            FleeState_Idle,
            FleeState_RunBlindly,
            FleeState_RunToDestination
        };
        FleeState mFleeState;
        bool mLOS;
        float mUpdateLOSTimer;
        float mFleeBlindRunTimer;
        ESM::Pathgrid::Point mFleeDest;

        bool mUseCustomDestination;
        osg::Vec3f mCustomDestination;

        // DUEL-AI-01 stage 1: a powered melee fighter's tactics.
        RagdollCore::DuelTacticsState mDuel;
        bool mDuelActive = false;
        bool mDuelCornered = false; // last logged mCornered state (logged once per change)
        bool mDuelDodgeLogged = false; // the current dodge has been logged
        std::string_view mDuelNowLogged; // the immediate attack (press, back cut, stagger cut) logged
        float mDuelSinceDown = 1.0e9f; // seconds since this fighter was last down
        bool mDuelRun = false;
        // R3 order 3 (STRIKE_OPENER): this fighter's strikes in their
        // exchange; the duel marks a strike that answers the foe (a riposte,
        // a press, a back or stagger cut) as a follow-up.
        RagdollCore::StrikeExchangeState mExchange;
        std::uint32_t mOpenerCycle = 0;
        RagdollCore::StrikeRole mStrikeRole = RagdollCore::StrikeRole::Free;
        bool mStrikeReply = false;
        // STRIKE_ALLY_ARC: the nearest someone else in this fighter's strike
        // arc this frame, and how long its strike has waited for them.
        RagdollCore::AllyInArc mAllyArc;
        float mAllyWait = 0.0f;
        // AI-02 item 2 (OPENMW_RAGDOLL_AI_THREAT): the target's last position,
        // differenced per frame into its own speed toward this fighter
        // (smoothed), and the guard the tactics want up (a backpedal).
        osg::Vec3f mDuelTargetLast;
        bool mDuelTargetLastValid = false;
        const void* mDuelTargetRef = nullptr; // whose position mDuelTargetLast is
        float mDuelWheelTime = 0.0f; // seconds the wheel has been in wind-up/cut
        int mDuelPrevWheelStage = 0;
        float mDuelClosing = 0.0f;
        // K2_AI_ARRIVE: its own position, differenced into its speed toward the target.
        osg::Vec3f mDuelSelfLast;
        bool mDuelSelfLastValid = false;
        float mDuelSelfClosing = 0.0f;
        bool mDuelGuardWanted = false;
        // AI-02 item 1a (OPENMW_RAGDOLL_AI_AIM): seconds in its wheel's recover stage.
        float mDuelWheelRecover = 0.0f;
        // CROWD up stairs (OPENMW_RAGDOLL_DUEL_PATH): near the target but
        // following the path, not duelling.
        RagdollCore::DuelPathState mDuelPath;
        // CROWD variety (OPENMW_RAGDOLL_CROWD_VARIETY): this engagement's
        // temper, drawn again each time a duel begins.
        bool mCrowdTempered = false;
        RagdollCore::CrowdTemper mCrowdTemper;
        // MAGIC-DESIGN.md Rule 11 (OPENMW_RAGDOLL_SPELL_AI): ranged NPC caster spacing/weave.
        RagdollCore::CasterTacticsState mCasterTactics;
        // K2_THREAT: target velocity lead, opening snapshot and full-wind cadence.
        osg::Vec3f mDuelTargetVel{};
        float mDuelGap = 0.0f;
        float mDuelThreatRank = 0.0f;
        float mDuelThreatApex = 0.0f;
        float mDuelWeakFactor = 0.0f;
        bool mDuelOppRecovering = false;
        bool mDuelOppOffBalance = false;
        bool mDuelOppTired = false;
        bool mDuelOppGuardBroken = false;
        bool mDuelOppDowned = false;
        bool mDuelLastRiposte = false;
        int mThreatConsecutiveFull = 0;
        // Direct-chase progress watchdog: if direct pursuit without a Detour path
        // fails to close by >= 30 u within 2.0 s, pause direct chase for 6.0 s
        // so vanilla no-path flight decides.
        bool mDirectChaseActive = false;
        float mDirectChaseBestDist = 1.0e9f;
        float mDirectChaseStallTime = 0.0f;
        float mDirectChaseCooldown = 0.0f;

        AiCombatStorage();

        void startCombatMove(bool isDistantCombat, float distToTarget, float rangeAttack, const MWWorld::Ptr& actor,
            const MWWorld::Ptr& target);
        void updateCombatMove(float duration);
        void stopCombatMove();
        void updateAttack(const MWWorld::Ptr& actor, CharacterController& characterController,
            const ESM::Weapon* weapon, bool distantCombat, float duration);
        void stopAttack();

        void startFleeing();
        void stopFleeing();
        bool isFleeing() const;
    };

    /// \brief Causes the actor to fight another actor
    class AiCombat final : public TypedAiPackage<AiCombat>
    {
    public:
        /// Constructor
        /** \param actor Actor to fight **/
        explicit AiCombat(const MWWorld::Ptr& actor);

        explicit AiCombat(const ESM::AiSequence::AiCombat* combat);

        void init();

        bool execute(const MWWorld::Ptr& actor, CharacterController& characterController, AiState& state,
            float duration) override;

        static constexpr AiPackageTypeId getTypeId() { return AiPackageTypeId::Combat; }

        static constexpr Options makeDefaultOptions()
        {
            AiPackage::Options options;
            options.mPriority = 1;
            options.mCanCancel = false;
            options.mShouldCancelPreviousAi = false;
            return options;
        }

        void writeState(ESM::AiSequence::AiSequence& sequence) const override;

    private:
        /// Returns true if combat should end
        bool attack(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, AiCombatStorage& storage,
            CharacterController& characterController);

        void updateLOS(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, float duration, AiCombatStorage& storage);

        void updateFleeing(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, float duration,
            MWWorld::MovementDirectionFlags supportedMovementDirections, AiCombatStorage& storage);

        /// Transfer desired movement (from AiCombatStorage) to Actor
        void updateActorsMovement(
            const MWWorld::Ptr& actor, const MWWorld::Ptr& target, float duration, AiCombatStorage& storage);
        void rotateActorOnAxis(const MWWorld::Ptr& actor, int axis, float duration,
            MWMechanics::Movement& actorMovementSettings, AiCombatStorage& storage);
    };

}

#endif
