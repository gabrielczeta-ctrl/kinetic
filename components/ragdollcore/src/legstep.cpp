#include <ragdollcore/legstep.hpp>

namespace RagdollCore
{
    LegStepResult stepLegs(LegStepPort& port, FootfallController& footfall, const LegStepSettings& settings,
        LegStepMode mode, const FootfallInput& input, RagdollPose& drivePose, FootfallOutput& output)
    {
        LegStepResult result;
        const bool braced = mode == LegStepMode::Braced;
        const bool held = mode == LegStepMode::Held;

        // ---- 1. Who takes this step ------------------------------------------
        StrideBraceInput braceInput;
        StrideBraceResult brace;
        float braceMass = 0.0f;
        if (braced)
        {
            StrideBraceState state;
            if (!port.measureBrace(input, braceInput, state, braceMass))
                return result;
            brace = stepStrideBrace(braceInput, settings.mBrace, state);
            port.braceDecided(input, brace, state);
            if (brace.mFall)
            {
                result.mFell = true;
                return result;
            }
            if (brace.mCommand)
                footfall.command(*brace.mCommand);
        }
        else if (!held)
        {
            std::optional<StepSource> source = port.stepAhead(input);
            if (!source)
            {
                StrideCatchInput catchInput;
                StrideCatchState state;
                if (port.measureCatches(input, catchInput, state))
                {
                    const StrideCatchResult catches = stepStrideCatches(catchInput, settings.mCatch, state);
                    port.catchesDecided(input, catches, state);
                    if (catches.mCommand)
                        port.command(footfall, *catches.mCommand);
                    source = catches.mSource;
                }
            }
            port.stepOwner(source);
            result.mSource = source;
            StrideAimInput aim;
            if (port.measureAim(input, aim))
                if (const std::optional<FootfallCommand> command = aimStrideLandings(aim))
                    port.command(footfall, *command);
        }

        // ---- 2. Footfall -----------------------------------------------------
        output = {};
        footfall.setFullSettle(port.fullSettle());
        if (!braced)
            footfall.setStanceHolds(port.stanceHolds());
        footfall.step(input, drivePose, output);
        result.mStepped = true;
        port.footfallStepped(output, held);

        // ---- 3. What the legs push with --------------------------------------
        if (braced)
        {
            const auto& feet = footfall.feet();
            if (const std::optional<StanceForceOutput> force
                = strideBraceStance(brace.mBody, braceInput.mFeetCom, braceInput.mSupported, feet, braceMass))
                port.applyBraceStance(*force, braceInput, feet);
        }
        if (!held)
        {
            StrideSpringInput spring;
            std::array<JPH::Vec3, 2> goalVelocity{ JPH::Vec3::sZero(), JPH::Vec3::sZero() };
            if (port.measureSwingSpring(braced, spring, goalVelocity))
            {
                const auto springs = stepStrideSwingSpring(spring, goalVelocity);
                port.applySwingSpring(springs, goalVelocity);
            }
        }
        if (braced)
            return result;
        {
            StrideLeadInput lead;
            StrideLeadState state;
            if (port.measureLead(input, lead, state))
            {
                const StrideLeadResult led = stepStrideLead(lead, settings.mLead, state);
                port.leadDecided(led, lead, state);
            }
        }
        if (held)
        {
            port.legsHeld();
            return result;
        }
        {
            StrideHealthInput health;
            StrideHealthState state;
            if (port.measureHealth(input, health, state))
            {
                result.mLegsFailing = stepStrideHealth(health, settings.mHealth, state);
                port.healthDecided(result.mLegsFailing, state);
            }
        }
        return result;
    }
}
