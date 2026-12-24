openmw_add_executable(ragdollcore-tests
    main.cpp
    testactivebody.cpp
    testaithreat.cpp
    testfootfall.cpp
    testfootfallgait.cpp
    testanatomicalhinge.cpp
    testarmtarget.cpp
    testbalanceauthority.cpp
    testbalancehelper.cpp
    testbalancemetrics.cpp
    testbalancecontacts.cpp
    testbalanceepisodes.cpp
    testbehavior.cpp
    testbladebind.cpp
    testbodylifecycle.cpp
    testbodylease.cpp
    testposecomposer.cpp
    testsituation.cpp
    teststaggerplan.cpp
    teststancefade.cpp
    testbalancecontroller.cpp
    testimpulsereaction.cpp
    teststumblecatch.cpp
    testspellblow.cpp
    teststrayshot.cpp
    testnpcpopulation.cpp
    testkinetic2phase34.cpp
    testkinetic2phase34b.cpp
    testmotiontrack.cpp
    testkinetic2stride.cpp
    testkineticconfig.cpp
    testplaydefaults.cpp
    teststeparbiter.cpp
    testarmarbiter.cpp
    testcapsulefollow.cpp
    teststepplanner.cpp
    testswitchregistry.cpp
    testtargetlock.cpp
    teststridesim.cpp
    testwheelaim.cpp
    testwheeloutput.cpp
    testwheelplanner.cpp
    testcontactoutcome.cpp
    testjumpcharge.cpp
    testkickpath.cpp
    testfootwork.cpp
    testshovepath.cpp
    testaerialstrike.cpp
    testcreaturecombat.cpp
    testlodge.cpp
    testcutwheel.cpp
    testhaftfit.cpp
    testfistcontrol.cpp
    testfistplanner.cpp
    testfiststeer.cpp
    testpalmparry.cpp
    testnpcshove.cpp
    testcrowdroom.cpp
    testhanddrive.cpp
    testreactioncontroller.cpp
    testbuilder.cpp
    testcombatconfig.cpp
    testcombatstate.cpp
    testcombatturn.cpp
    testcontactreduction.cpp
    testcontroller.cpp
    testduelscenario.cpp
    testhitreaction.cpp
    testlocomotionsteering.cpp
    testtwoboneik.cpp
    testimpactdamage.cpp
    testswingstats.cpp
    testlegstep.cpp
    testrootstep.cpp
    testlimbclearance.cpp
    testlocalizedinjury.cpp
    testpassiveragdoll.cpp
    testphysicaldefense.cpp
    testdueltactics.cpp
    testarmstrain.cpp
    testreactionshape.cpp
    testduelread.cpp
    testendgamedeath.cpp
    testrecoverycontrol.cpp
    teststrideswing.cpp
    testfallprotect.cpp
    testprofile.cpp
    testreactionmechanics.cpp
    testreactionpipeline.cpp
    testreplay.cpp
    teststrikecooldown.cpp
    testswingtrajectory.cpp
    testsupportgrip.cpp
    testunitmodel.cpp
    testtuning.cpp
    testweaponcontact.cpp
    testweaponalignment.cpp
    testweaponstrings.cpp
    testwound.cpp
    testwoundheal.cpp
    testweaponswing.cpp
)

target_link_libraries(ragdollcore-tests
    GTest::GTest
    ragdollcore_sim
)

# The shipped ragdoll data (the gait table sanity test reads it).
target_compile_definitions(ragdollcore-tests PRIVATE
    RAGDOLLCORE_TEST_DATA_DIR="${CMAKE_SOURCE_DIR}/files/data/ragdoll")

# These tests intentionally exercise unavailable/invalid floating-point input.
if (MSVC)
    set_source_files_properties(testbehavior.cpp testreactionpipeline.cpp testreactionmechanics.cpp testanatomicalhinge.cpp testbalanceauthority.cpp testbalancecontacts.cpp testbalanceepisodes.cpp testsupportgrip.cpp
        PROPERTIES COMPILE_OPTIONS "/fp:precise")
else()
    set_source_files_properties(testbehavior.cpp testreactionpipeline.cpp testreactionmechanics.cpp testanatomicalhinge.cpp testbalanceauthority.cpp testbalancecontacts.cpp testbalanceepisodes.cpp testsupportgrip.cpp
        PROPERTIES COMPILE_OPTIONS "-fno-fast-math")
endif()

add_test(NAME ragdollcore-tests COMMAND ragdollcore-tests --gtest_brief=1)


if (WIN32)
    target_sources(ragdollcore-tests PRIVATE ${CMAKE_SOURCE_DIR}/files/windows/other-apps.manifest)
endif()

# The MOVE-01 training pilot (offline only): StrideSim's walking course and
# the get-up trainer (trainer.cpp).
openmw_add_executable(ragdollcore-trainer trainer.cpp)
# The course loads the game's authored profile (components/ragdollprofile).
target_link_libraries(ragdollcore-trainer ragdollcore_sim components)
