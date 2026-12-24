#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_LEGSTEP_HPP
#define OPENMW_COMPONENTS_RAGDOLLCORE_LEGSTEP_HPP

#include <ragdollcore/footfall.hpp>
#include <ragdollcore/steparbiter.hpp>
#include <ragdollcore/stride.hpp>

#include <array>
#include <optional>

namespace RagdollCore
{
    // One physics step of the legs, in one place.
    //
    // Footfall (footfall.hpp) times and executes the steps and Stride
    // (stride.hpp) makes the decisions around it. Each of those is a pure
    // function, but the order they run in was written out three times: in the
    // game's walking legs, in the game's braced legs and in the offline
    // StrideSim. The unit tests covered the parts and nothing covered the
    // order, so the copies could drift apart. stepLegs() is that order:
    //
    //   1. who takes this step
    //      walking: another area's step (a stagger's give-up, a stagger plan,
    //               a dodge), else the balance catches; then the owner is
    //               noted and the step planner aims the landings
    //      braced:  the brace's posture and catch, or its fall (no step)
    //      held:    nobody - the legs are the animation's
    //   2. Footfall's step on the drive pose
    //   3. what the legs push with
    //      braced:  the stance force, the swing spring
    //      walking: the swing spring, the legs' lead, the legs' health
    //      held:    the legs' lead only
    //
    // The caller is a LegStepPort: it measures the body when a stage asks and
    // applies what the stage decided. A stage whose measure returns false does
    // not run. Measurements are asked for at the point of use, not up front,
    // because an earlier stage's decision (a fall) changes what a later one
    // reads.
    //
    // Pure: no engine types.

    enum class LegStepMode
    {
        Walking, // on the held root: the gait, the catches, the lead
        Held, // a calm body's legs follow the animation (K2_CALM)
        Braced, // the root released, the legs alone carry the body (PGC_BRACE)
    };

    struct LegStepSettings
    {
        StrideCatchSettings mCatch;
        StrideLeadSettings mLead;
        // OPENMW_RAGDOLL_LEGS_HEALTH = "grace, steps" (grace 0 = off).
        std::array<float, 2> mHealth{ 1.5f, 4.0f };
        StrideBraceSettings mBrace;
    };

    class LegStepPort
    {
    public:
        virtual ~LegStepPort() = default;

        // ---- 1. Who takes this step: walking ---------------------------------

        // A step another area takes ahead of the balance catches. It commands
        // Footfall itself and returns who it was; unset = nobody.
        virtual std::optional<StepSource> stepAhead(const FootfallInput& /*input*/) { return std::nullopt; }
        // The body as the balance catches read it, and their state.
        virtual bool measureCatches(const FootfallInput& /*input*/, StrideCatchInput& /*in*/, StrideCatchState& /*state*/)
        {
            return false;
        }
        // The catches ran: keep `state`, trace, and release the body on a
        // fall. Their command is given to command() after this returns.
        virtual void catchesDecided(
            const FootfallInput& /*input*/, const StrideCatchResult& /*result*/, const StrideCatchState& /*state*/)
        {
        }
        // Who took this step (unset: Footfall's own gait). Once per step.
        virtual void stepOwner(std::optional<StepSource> /*source*/) {}
        // The body as the step planner reads it (asked after stepOwner).
        virtual bool measureAim(const FootfallInput& /*input*/, StrideAimInput& /*in*/) { return false; }
        // A catch's or the planner's command for this step.
        virtual void command(FootfallController& footfall, const FootfallCommand& command) { footfall.command(command); }

        // ---- 1. Who takes this step: braced ----------------------------------

        // The braced body, the brace's state and the body's mass; false when
        // the rig cannot be read (no step this time).
        virtual bool measureBrace(const FootfallInput& /*input*/, StrideBraceInput& /*in*/, StrideBraceState& /*state*/,
            float& /*totalMass*/)
        {
            return false;
        }
        // The brace ran: keep `state`, trace, and release the body on a fall
        // (Footfall does not step then).
        virtual void braceDecided(
            const FootfallInput& /*input*/, const StrideBraceResult& /*result*/, const StrideBraceState& /*state*/)
        {
        }

        // ---- 2. Footfall -----------------------------------------------------

        // Asked after the decisions above, just before Footfall steps.
        virtual bool fullSettle() { return false; }
        virtual bool stanceHolds() { return false; }
        // Footfall stepped: apply its leg springs (and, unless `held`, what
        // else rides on its output).
        virtual void footfallStepped(const FootfallOutput& /*output*/, bool /*held*/) {}

        // ---- 3. What the legs push with --------------------------------------

        // Braced: the stance force on the upper body and the planted feet.
        virtual void applyBraceStance(const StanceForceOutput& /*force*/, const StrideBraceInput& /*in*/,
            const std::array<FootfallController::Foot, 2>& /*feetAfterStep*/)
        {
        }
        // The swinging feet as the swing spring reads them, and the filtered
        // goal velocities it keeps between steps.
        virtual bool measureSwingSpring(
            bool /*braced*/, StrideSpringInput& /*in*/, std::array<JPH::Vec3, 2>& /*goalVelocity*/)
        {
            return false;
        }
        virtual void applySwingSpring(const std::array<std::optional<SwingSpringOutput>, 2>& /*springs*/,
            const std::array<JPH::Vec3, 2>& /*goalVelocity*/)
        {
        }
        // The legs' lead: the body, the planted feet and the lead's state.
        virtual bool measureLead(const FootfallInput& /*input*/, StrideLeadInput& /*in*/, StrideLeadState& /*state*/)
        {
            return false;
        }
        virtual void leadDecided(
            const StrideLeadResult& /*result*/, const StrideLeadInput& /*in*/, const StrideLeadState& /*state*/)
        {
        }
        // Held legs: nothing counts against their health this step.
        virtual void legsHeld() {}
        // The legs' health: what it counts, and its state.
        virtual bool measureHealth(const FootfallInput& /*input*/, StrideHealthInput& /*in*/, StrideHealthState& /*state*/)
        {
            return false;
        }
        virtual void healthDecided(bool /*failing*/, const StrideHealthState& /*state*/) {}
    };

    struct LegStepResult
    {
        // Footfall stepped (false: a brace that could not be read, or fell).
        bool mStepped = false;
        // Braced: the brace let the body fall this step.
        bool mFell = false;
        // Walking: who took the step (unset: Footfall's own gait).
        std::optional<StepSource> mSource;
        // Walking: the legs were found failing on this step.
        bool mLegsFailing = false;
    };

    // `output` is cleared before Footfall steps (a port reading it in stage 1
    // sees the last step's).
    LegStepResult stepLegs(LegStepPort& port, FootfallController& footfall, const LegStepSettings& settings,
        LegStepMode mode, const FootfallInput& input, RagdollPose& drivePose, FootfallOutput& output);
}

#endif
