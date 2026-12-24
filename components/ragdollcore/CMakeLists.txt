set(RAGDOLLCORE_SOURCES
    src/activebody.cpp
    src/footfall.cpp
    src/footfallgait.cpp
    src/armtarget.cpp
    src/balanceauthority.cpp
    src/balancehelper.cpp
    src/balancemetrics.cpp
    src/balancecontacts.cpp
    src/balanceepisodes.cpp
    src/behavior.cpp
    src/bladebind.cpp
    src/blow.cpp
    src/bodylifecycle.cpp
    src/bodylease.cpp
    src/contactoutcome.cpp
    src/jumpcharge.cpp
    src/kickpath.cpp
    src/footwork.cpp
    src/shovepath.cpp
    src/aerialstrike.cpp
    src/aithreat.cpp
    src/lodge.cpp
    src/reactioncontroller.cpp
    src/armstrain.cpp
    src/reactionshape.cpp
    src/builder.cpp
    src/combatconfig.cpp
    src/combatstate.cpp
    src/contact.cpp
    src/creaturecombat.cpp
    src/controller.cpp
    src/dueltactics.cpp
    src/endgamedeath.cpp
    src/recoverycontrol.cpp
    src/fallprotect.cpp
    src/locomotionsteering.cpp
    src/twoboneik.cpp
    src/impactdamage.cpp
    src/swingstats.cpp
    src/legstep.cpp
    src/passiveragdoll.cpp
    src/posecomposer.cpp
    src/physicaldefense.cpp
    src/profile.cpp
    src/replay.cpp
    src/situation.cpp
    src/staggerplan.cpp
    src/balancecontroller.cpp
    src/impulsereaction.cpp
    src/stumblecatch.cpp
    src/spellblow.cpp
    src/cutwheel.cpp
    src/fistcontrol.cpp
    src/fistplanner.cpp
    src/fiststeer.cpp
    src/palmparry.cpp
    src/npcshove.cpp
    src/crowdroom.cpp
    src/handdrive.cpp
    src/npcpopulation.cpp
    src/droproll.cpp
    src/motiontrack.cpp
    src/fallprotectpose.cpp
    src/kineticconfig.cpp
    src/lifecycle.cpp
    src/calmhold.cpp
    src/roothold.cpp
    src/rootstep.cpp
    src/rootstrength.cpp
    src/roottarget.cpp
    src/uprightholder.cpp
    src/playdefaults.cpp
    src/steparbiter.cpp
    src/armarbiter.cpp
    src/capsulefollow.cpp
    src/stride.cpp
    src/stepplanner.cpp
    src/runtimeprofile.cpp
    src/swingtrajectory.cpp
    src/switchregistry.cpp
    src/targetlock.cpp
    src/tuning.cpp
    src/supportgrip.cpp
    src/strikecooldown.cpp
    src/weaponcontact.cpp
    src/weaponalignment.cpp
    src/weaponstrings.cpp
    src/weaponswing.cpp
    src/wheelaim.cpp
    src/wheeloutput.cpp
    src/wheelplanner.cpp
    src/woundheal.cpp
)

set(RAGDOLLCORE_HEADERS
    include/ragdollcore/anatomicalhinge.hpp
    include/ragdollcore/tuning.hpp
    include/ragdollcore/anatomy.hpp
    include/ragdollcore/activebody.hpp
    include/ragdollcore/footfall.hpp
    include/ragdollcore/footfallgait.hpp
    include/ragdollcore/armtarget.hpp
    include/ragdollcore/balanceauthority.hpp
    include/ragdollcore/balancehelper.hpp
    include/ragdollcore/balancemetrics.hpp
    include/ragdollcore/balancev3.hpp
    include/ragdollcore/balancecontroller.hpp
    include/ragdollcore/impulsereaction.hpp
    include/ragdollcore/balancecontacts.hpp
    include/ragdollcore/balanceepisodes.hpp
    include/ragdollcore/behavior.hpp
    include/ragdollcore/bladebind.hpp
    include/ragdollcore/blow.hpp
    include/ragdollcore/bodylifecycle.hpp
    include/ragdollcore/bodylease.hpp
    include/ragdollcore/contactoutcome.hpp
    include/ragdollcore/jumpcharge.hpp
    include/ragdollcore/kickpath.hpp
    include/ragdollcore/footwork.hpp
    include/ragdollcore/shovepath.hpp
    include/ragdollcore/aerialstrike.hpp
    include/ragdollcore/aithreat.hpp
    include/ragdollcore/lodge.hpp
    include/ragdollcore/reactioncontroller.hpp
    include/ragdollcore/armstrain.hpp
    include/ragdollcore/reactionshape.hpp
    include/ragdollcore/builder.hpp
    include/ragdollcore/combatconfig.hpp
    include/ragdollcore/combatstate.hpp
    include/ragdollcore/combatturn.hpp
    include/ragdollcore/contact.hpp
    include/ragdollcore/creaturecombat.hpp
    include/ragdollcore/controller.hpp
    include/ragdollcore/dueltactics.hpp
    include/ragdollcore/duelread.hpp
    include/ragdollcore/endgamedeath.hpp
    include/ragdollcore/recoverycontrol.hpp
    include/ragdollcore/fallprotect.hpp
    include/ragdollcore/locomotionsteering.hpp
    include/ragdollcore/twoboneik.hpp
    include/ragdollcore/hitreaction.hpp
    include/ragdollcore/impactdamage.hpp
    include/ragdollcore/swingstats.hpp
    include/ragdollcore/legstep.hpp
    include/ragdollcore/passiveragdoll.hpp
    include/ragdollcore/posecomposer.hpp
    include/ragdollcore/physicaldefense.hpp
    include/ragdollcore/profile.hpp
    include/ragdollcore/reactioncontract.hpp
    include/ragdollcore/replay.hpp
    include/ragdollcore/situation.hpp
    include/ragdollcore/staggerplan.hpp
    include/ragdollcore/stancefade.hpp
    include/ragdollcore/stumblecatch.hpp
    include/ragdollcore/spellblow.hpp
    include/ragdollcore/cutwheel.hpp
    include/ragdollcore/fistcontrol.hpp
    include/ragdollcore/fistplanner.hpp
    include/ragdollcore/fiststeer.hpp
    include/ragdollcore/palmparry.hpp
    include/ragdollcore/npcshove.hpp
    include/ragdollcore/crowdroom.hpp
    include/ragdollcore/handdrive.hpp
    include/ragdollcore/npcpopulation.hpp
    include/ragdollcore/droproll.hpp
    include/ragdollcore/strayshot.hpp
    include/ragdollcore/motiontrack.hpp
    include/ragdollcore/fallprotectpose.hpp
    include/ragdollcore/kineticconfig.hpp
    include/ragdollcore/lifecycle.hpp
    include/ragdollcore/calmhold.hpp
    include/ragdollcore/roothold.hpp
    include/ragdollcore/rootstep.hpp
    include/ragdollcore/rootstrength.hpp
    include/ragdollcore/roottarget.hpp
    include/ragdollcore/uprightholder.hpp
    include/ragdollcore/playdefaults.hpp
    include/ragdollcore/steparbiter.hpp
    include/ragdollcore/armarbiter.hpp
    include/ragdollcore/capsulefollow.hpp
    include/ragdollcore/stride.hpp
    include/ragdollcore/stepplanner.hpp
    include/ragdollcore/runtimeprofile.hpp
    include/ragdollcore/swingtrajectory.hpp
    include/ragdollcore/switchregistry.hpp
    include/ragdollcore/targetlock.hpp
    include/ragdollcore/supportgrip.hpp
    include/ragdollcore/strikecooldown.hpp
    include/ragdollcore/unitmodel.hpp
    include/ragdollcore/weaponcontact.hpp
    include/ragdollcore/weaponalignment.hpp
    include/ragdollcore/weaponstrings.hpp
    include/ragdollcore/wound.hpp
    include/ragdollcore/woundheal.hpp
    include/ragdollcore/weaponswing.hpp
    include/ragdollcore/wheelaim.hpp
    include/ragdollcore/wheeloutput.hpp
    include/ragdollcore/wheelplanner.hpp
)

# Offline simulation, scenario, and benchmark harnesses used only by tests and
# offline training tools; openmw.exe links only runtime ragdollcore.
set(RAGDOLLCORE_SIM_SOURCES
    src/armsim.cpp
    src/duelscenario.cpp
    src/haftfit.cpp
    src/limbclearance.cpp
    src/reactionauthority.cpp
    src/reactionmechanics.cpp
    src/reactionpipeline.cpp
    src/scenario.cpp
    src/stridesim.cpp
    src/strideswing.cpp
)

set(RAGDOLLCORE_SIM_HEADERS
    include/ragdollcore/armsim.hpp
    include/ragdollcore/duelscenario.hpp
    include/ragdollcore/haftfit.hpp
    include/ragdollcore/limbclearance.hpp
    include/ragdollcore/reactionauthority.hpp
    include/ragdollcore/reactionmechanics.hpp
    include/ragdollcore/reactionpipeline.hpp
    include/ragdollcore/scenario.hpp
    include/ragdollcore/stridesim.hpp
    include/ragdollcore/strideswing.hpp
)

# Keep the controller boundary enforceable even when a developer accidentally
# has broad include directories in their local build.
foreach(source IN LISTS RAGDOLLCORE_SOURCES RAGDOLLCORE_HEADERS RAGDOLLCORE_SIM_SOURCES RAGDOLLCORE_SIM_HEADERS)
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/${source}" contents)
    if(contents MATCHES "#[ \t]*include[ \t]*[<\"](osg|components/|apps/)"
        OR contents MATCHES "MWWorld::|VFS::|MyGUI::|sol::")
        message(FATAL_ERROR "components/ragdollcore architecture violation in ${source}")
    endif()
endforeach()

add_library(ragdollcore STATIC ${RAGDOLLCORE_SOURCES} ${RAGDOLLCORE_HEADERS})
# These numerical routines rely on finite checks and residual-controlled double
# arithmetic. Scope the floating-point mode to them; native Jolt code retains
# its existing configuration and solver behavior.
if (MSVC)
    set_source_files_properties(src/behavior.cpp src/reactionauthority.cpp src/reactionpipeline.cpp src/reactionmechanics.cpp src/balanceauthority.cpp src/balancemetrics.cpp src/balancecontacts.cpp src/balanceepisodes.cpp src/supportgrip.cpp
        PROPERTIES COMPILE_OPTIONS "/fp:precise")
else()
    set_source_files_properties(src/behavior.cpp src/reactionauthority.cpp src/reactionpipeline.cpp src/reactionmechanics.cpp src/balanceauthority.cpp src/balancemetrics.cpp src/balancecontacts.cpp src/balanceepisodes.cpp src/supportgrip.cpp
        PROPERTIES COMPILE_OPTIONS "-fno-fast-math")
endif()
target_compile_features(ragdollcore PUBLIC cxx_std_20)
target_include_directories(ragdollcore PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(ragdollcore PUBLIC Jolt)
source_group(TREE "${CMAKE_CURRENT_SOURCE_DIR}" FILES ${RAGDOLLCORE_SOURCES} ${RAGDOLLCORE_HEADERS})

add_library(ragdollcore_sim STATIC ${RAGDOLLCORE_SIM_SOURCES} ${RAGDOLLCORE_SIM_HEADERS})
target_compile_features(ragdollcore_sim PUBLIC cxx_std_20)
target_link_libraries(ragdollcore_sim PUBLIC ragdollcore)
source_group(TREE "${CMAKE_CURRENT_SOURCE_DIR}" FILES ${RAGDOLLCORE_SIM_SOURCES} ${RAGDOLLCORE_SIM_HEADERS})
