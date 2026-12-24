#ifndef OPENMW_COMPONENTS_RAGDOLLCORE_SCENARIO_H
#define OPENMW_COMPONENTS_RAGDOLLCORE_SCENARIO_H

#include <ragdollcore/profile.hpp>

#include <cstdint>

namespace JPH
{
    class PhysicsSystem;
}

namespace RagdollCore
{
    // Applies OpenMW world-unit scaling (70 u/m) to Jolt's physics solver
    // settings for headless simulation harnesses (StrideSim, DuelScenario, ArmSim).
    void configureScenarioPhysics(JPH::PhysicsSystem& physics, std::uint32_t velocitySteps = 0);

    // Code-defined humanoid skeleton and profile matching files/data/ragdoll/humanoid-v1.yaml
    // (enforced by RagdollProfileScenarioFixtureTest).
    SkeletonDescriptor makeScenarioHumanoidSkeleton();
    RagdollProfile makeScenarioHumanoidProfile();
}

#endif
