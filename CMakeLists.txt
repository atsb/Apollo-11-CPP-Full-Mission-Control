cmake_minimum_required(VERSION 3.21)
project(ApolloGuidanceConsole VERSION 0.4 LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(APOLLO_BUILD_GUI "Build the SDL3 guidance console" ON)
# APOLLO_WEB_PORT_V1
if(EMSCRIPTEN)
    set(APOLLO_DATA_DIR "" CACHE PATH "Directory containing host-generated AGC fixed memory images")
    foreach(image Comanche055.bin Luminary099.bin)
        if(NOT EXISTS "${APOLLO_DATA_DIR}/${image}")
            message(FATAL_ERROR "Missing ${image}; build the native apollo_data target first")
        endif()
    endforeach()
    add_compile_options(-fexceptions)
    add_custom_target(apollo_data DEPENDS
        "${APOLLO_DATA_DIR}/Comanche055.bin"
        "${APOLLO_DATA_DIR}/Luminary099.bin")
else()
    set(APOLLO_DATA_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated-data")
    add_executable(apollo_fixed_images src/ToolFixedMemoryImages.cpp)
    add_custom_command(OUTPUT "${APOLLO_DATA_DIR}/Comanche055.bin" "${APOLLO_DATA_DIR}/Luminary099.bin"
        COMMAND $<TARGET_FILE:apollo_fixed_images> "${APOLLO_DATA_DIR}"
        DEPENDS apollo_fixed_images VERBATIM)
    add_custom_target(apollo_data ALL DEPENDS "${APOLLO_DATA_DIR}/Comanche055.bin" "${APOLLO_DATA_DIR}/Luminary099.bin")
    add_executable(nassp_erasable src/ToolNasspErasable.cpp)
endif()

set(flight_sources
    src/FlightCoreAssert.cpp
    src/FlightCoreChannels.cpp
    src/FlightCoreConstants.cpp
    src/FlightCoreCounters.cpp
    src/FlightCoreDisplayErasables.cpp
    src/FlightCoreDivide.cpp
    src/FlightCoreEcadr.cpp
    src/FlightCoreErasable.cpp
    src/FlightCoreInterpScalar.cpp
    src/FlightCoreInterpTrig.cpp
    src/FlightCoreInterpVector.cpp
    src/FlightCoreInterpVectorWords.cpp
    src/FlightCoreInterpWords.cpp
    src/FlightCoreMpac.cpp
    src/FlightCorePadLoads.cpp
    src/FlightCoreRestartDelays.cpp
    src/FlightCoreShift.cpp
    src/FlightCoreSpTrig.cpp
    src/FlightCoreState.cpp
    src/FlightCoreVecDiv.cpp
    src/FlightCoreWord.cpp
    src/FlightCsmAlignmentFineAlign.cpp
    src/FlightCsmAlignmentImuOrientationDetermination.cpp
    src/FlightCsmAlignmentImuRealign.cpp
    src/FlightCsmBurnsEarthOrbitInsertion.cpp
    src/FlightCsmBurnsExternalDeltaV.cpp
    src/FlightCsmBurnsReturnToEarthConic.cpp
    src/FlightCsmBurnsReturnToEarthPrecision.cpp
    src/FlightCsmBurnsReturnToEarthProgram.cpp
    src/FlightCsmBurnsReturnToEarthVelocity.cpp
    src/FlightCsmBurnsServicer.cpp
    src/FlightCsmBurnsSpsBurn.cpp
    src/FlightCsmBurnsSpsClock.cpp
    src/FlightCsmBurnsSpsIgnition.cpp
    src/FlightCsmBurnsSpsSteer.cpp
    src/FlightCsmDapMysubs.cpp
    src/FlightCsmDapRcsAttitude.cpp
    src/FlightCsmDapRcsDapdata.cpp
    src/FlightCsmDapRcsExec.cpp
    src/FlightCsmDapRcsFilter.cpp
    src/FlightCsmDapRcsJetSelect.cpp
    src/FlightCsmDapRcsManual.cpp
    src/FlightCsmDapRcsNeedles.cpp
    src/FlightCsmDapRcsT5rupt.cpp
    src/FlightCsmDapState.cpp
    src/FlightCsmDapTvcDaps.cpp
    src/FlightCsmDapTvcExec.cpp
    src/FlightCsmDapTvcInit.cpp
    src/FlightCsmDapTvcMassprop.cpp
    src/FlightCsmDapTvcRestarts.cpp
    src/FlightCsmDapTvcRolldap.cpp
    src/FlightCsmDapTvcStroke.cpp
    src/FlightCsmEntryCmBodyAttitude.cpp
    src/FlightCsmEntryDap.cpp
    src/FlightCsmEntryEntryFinalPhase.cpp
    src/FlightCsmEntryEntryGuidance.cpp
    src/FlightCsmEntryEntryHuntest.cpp
    src/FlightCsmEntryEntryInitialRoll.cpp
    src/FlightCsmEntryEntryTargeting.cpp
    src/FlightCsmEntryEntryUpcontrol.cpp
    src/FlightCsmEntryLexicon.cpp
    src/FlightCsmEntryPrograms.cpp
    src/FlightCsmNavigationCislunarNavigation.cpp
    src/FlightCsmNavigationLandmarkNavigation.cpp
    src/FlightCsmNavigationNavigation.cpp
    src/FlightCsmNavigationOrbitalNavigation.cpp
    src/FlightCsmNavigationTpiSearch.cpp
    src/FlightCsmNavigationTrackingAttitude.cpp
    src/FlightCsmNavigationTrackingData.cpp
    src/FlightCsmOpticsAutoOpticsPositioning.cpp
    src/FlightCsmOpticsSBandAntenna.cpp
    src/FlightCsmOpticsSightingMark.cpp
    src/FlightCsmOpticsSxtmark.cpp
    src/FlightCsmPrelaunchAlign.cpp
    src/FlightCsmPrelaunchGyrocompass.cpp
    src/FlightCsmPrelaunchVerify.cpp
    src/FlightErasableMapAddressMap.cpp
    src/FlightErasableMapAddressMapFields.cpp
    src/FlightExecAlarm.cpp
    src/FlightExecChangeProgramCsm.cpp
    src/FlightExecChangeProgramIdle.cpp
    src/FlightExecChangeProgramLm.cpp
    src/FlightExecChangeProgramSequence.cpp
    src/FlightExecDispatch.cpp
    src/FlightExecExecutive.cpp
    src/FlightExecFreshStart.cpp
    src/FlightExecInterrupts.cpp
    src/FlightExecModecadr.cpp
    src/FlightExecNouns.cpp
    src/FlightExecPhaseTable.cpp
    src/FlightExecRestartTables.cpp
    src/FlightExecRestarts.cpp
    src/FlightExecWaitlist.cpp
    src/FlightGuidanceBurnSteering.cpp
    src/FlightGuidanceExternalDeltaV.cpp
    src/FlightGuidanceServicerCommon.cpp
    src/FlightGuidanceState.cpp
    src/FlightImuAlignment.cpp
    src/FlightImuAttitudeManeuver.cpp
    src/FlightImuCduTrig.cpp
    src/FlightImuCompensation.cpp
    src/FlightImuGyro.cpp
    src/FlightImuManeuver.cpp
    src/FlightImuManeuverCalc.cpp
    src/FlightImuMode.cpp
    src/FlightImuVflags.cpp
    src/FlightImuVflagsCsm.cpp
    src/FlightImuVflagsLm.cpp
    src/FlightIoDskyDisplayInterface.cpp
    src/FlightIoDskyNounsData.cpp
    src/FlightIoDskyNounsScales.cpp
    src/FlightIoDskyNounsTablesCsm.cpp
    src/FlightIoDskyNounsTablesLm.cpp
    src/FlightIoDskyPinballDisplay.cpp
    src/FlightIoDskyPinballKeys.cpp
    src/FlightIoDskyPinballLoad.cpp
    src/FlightIoDskyPinballMonitor.cpp
    src/FlightIoDskyPinballNvsub.cpp
    src/FlightIoDskyPinballScale.cpp
    src/FlightIoDskyPinballSfin.cpp
    src/FlightIoDskyPinballState.cpp
    src/FlightIoDskyPinballVerbs.cpp
    src/FlightIoServiceInterbank.cpp
    src/FlightIoServiceRtbOps.cpp
    src/FlightIoServiceSelfCheck.cpp
    src/FlightIoServiceService.cpp
    src/FlightIoServiceT4rupt.cpp
    src/FlightIoServiceT4ruptCsm.cpp
    src/FlightIoServiceT4ruptLm.cpp
    src/FlightIoTelemetryDownTelemetry.cpp
    src/FlightIoTelemetryDownlinkListsCsm.cpp
    src/FlightIoTelemetryDownlinkListsLm.cpp
    src/FlightIoVerbsExtendedVerbs.cpp
    src/FlightIoVerbsExtendedVerbsCsm.cpp
    src/FlightIoVerbsExtendedVerbsLm.cpp
    src/FlightIoVerbsExtendedVerbsLmRadar.cpp
    src/FlightIoVerbsUplinkUpdate.cpp
    src/FlightLmAgsInitialization.cpp
    src/FlightLmAlignmentAutoOpticsPositioning.cpp
    src/FlightLmAlignmentFineAlign.cpp
    src/FlightLmAlignmentImuOrientationDetermination.cpp
    src/FlightLmAlignmentImuRealign.cpp
    src/FlightLmAlignmentLunarSurfaceAlign.cpp
    src/FlightLmAlignmentLunarSurfaceGravity.cpp
    src/FlightLmAlignmentLunarSurfaceSighting.cpp
    src/FlightLmAscent.cpp
    src/FlightLmBurnsDpsBurn.cpp
    src/FlightLmBurnsDpsBurnRasteer.cpp
    src/FlightLmBurnsIgnitionBurnbaby.cpp
    src/FlightLmBurnsIgnitionClock.cpp
    src/FlightLmBurnsServicerAverageG.cpp
    src/FlightLmBurnsServicerLandingRadar.cpp
    src/FlightLmDapAccont.cpp
    src/FlightLmDapAccs.cpp
    src/FlightLmDapArith.cpp
    src/FlightLmDapGts.cpp
    src/FlightLmDapInterface.cpp
    src/FlightLmDapRcsDapidler.cpp
    src/FlightLmDapRcsNeedles.cpp
    src/FlightLmDapRcsPaxis.cpp
    src/FlightLmDapRcsPmanual.cpp
    src/FlightLmDapRcsQraxis.cpp
    src/FlightLmDapRcsQrjets.cpp
    src/FlightLmDapRcsQrmanual.cpp
    src/FlightLmDapRcsRate.cpp
    src/FlightLmDapRcsRcsmon.cpp
    src/FlightLmDapRcsSpsrcs.cpp
    src/FlightLmDapRcsT6rupt.cpp
    src/FlightLmDapRcsTjetlaw.cpp
    src/FlightLmDapState.cpp
    src/FlightLmLandingAborts.cpp
    src/FlightLmLandingDisplays.cpp
    src/FlightLmLandingFindcduw.cpp
    src/FlightLmLandingGuidance.cpp
    src/FlightLmLandingLunarLanding.cpp
    src/FlightLmLandingState.cpp
    src/FlightLmLandingThrottle.cpp
    src/FlightLmNavigationMeasurementUpdate.cpp
    src/FlightLmNavigationNavigation.cpp
    src/FlightLmNavigationTrackingAttitude.cpp
    src/FlightLmNavigationTrackingData.cpp
    src/FlightLmOpticsAotmark.cpp
    src/FlightLmOpticsLemGeometry.cpp
    src/FlightLmOpticsSBandAntenna.cpp
    src/FlightLmRadarAcquisition.cpp
    src/FlightLmRadarDesignate.cpp
    src/FlightLmRadarLeadin.cpp
    src/FlightLmRadarModing.cpp
    src/FlightLmRadarPoweredFlightDesignate.cpp
    src/FlightLmRadarRead.cpp
    src/FlightLmRendezvousFinalAttitude.cpp
    src/FlightLmSystemsTestDriftFilter.cpp
    src/FlightLmSystemsTestImuPerformanceTest.cpp
    src/FlightLmSystemsTestJobEntries.cpp
    src/FlightLmSystemsTestTestErasables.cpp
    src/FlightNavAuxiliaryEphemerides.cpp
    src/FlightNavAuxiliaryFreeFall.cpp
    src/FlightNavAuxiliaryLatlong.cpp
    src/FlightNavAuxiliaryMeasurement.cpp
    src/FlightNavAuxiliaryPlanetary.cpp
    src/FlightNavAuxiliaryStarTables.cpp
    src/FlightNavAuxiliaryUtil.cpp
    src/FlightNavConicApsides.cpp
    src/FlightNavConicCommon.cpp
    src/FlightNavConicGeom.cpp
    src/FlightNavConicKepler.cpp
    src/FlightNavConicLambert.cpp
    src/FlightNavConicTimeradius.cpp
    src/FlightNavConicTimetheta.cpp
    src/FlightNavConicUniversal.cpp
    src/FlightNavIntegrationFlagsCsm.cpp
    src/FlightNavIntegrationInit.cpp
    src/FlightNavIntegrationJobs.cpp
    src/FlightNavIntegrationOrbitalIntegration.cpp
    src/FlightNavIntegrationSetitctrLm.cpp
    src/FlightNavIntegrationSvdwn.cpp
    src/FlightProgramsAlignmentCommon.cpp
    src/FlightProgramsAlignmentGeometryCsm.cpp
    src/FlightProgramsAlignmentImuRealign.cpp
    src/FlightProgramsAlignmentLocsam.cpp
    src/FlightProgramsAlignmentOrientation.cpp
    src/FlightProgramsAlignmentPlanet.cpp
    src/FlightProgramsAlignmentSightingDataAndGyroTorquing.cpp
    src/FlightProgramsAlignmentWordForms.cpp
    src/FlightProgramsDisplaysDisplay.cpp
    src/FlightProgramsDisplaysOrbitParameterDisplay.cpp
    src/FlightProgramsDisplaysOutOfPlaneDisplay.cpp
    src/FlightProgramsDisplaysRendezvousParameterDisplay.cpp
    src/FlightProgramsNavigationFlagsCsm.cpp
    src/FlightProgramsNavigationFlagsLm.cpp
    src/FlightProgramsNavigationGroundTrackDetermination.cpp
    src/FlightProgramsNavigationNounData.cpp
    src/FlightProgramsNavigationRendezvousErasables.cpp
    src/FlightProgramsNavigationRendezvousSubroutines.cpp
    src/FlightProgramsNavigationStateVectorUpdate.cpp
    src/FlightProgramsNavigationWMatrixMonitor.cpp
    src/FlightProgramsTargetingCsi.cpp
    src/FlightProgramsTargetingCsiCdhTargeting.cpp
    src/FlightProgramsTargetingInitvel.cpp
    src/FlightProgramsTargetingLambertAimpointGuidanceLm.cpp
    src/FlightProgramsTargetingStableOrbit.cpp
    src/FlightProgramsTargetingTargetDeltaV.cpp
    src/FlightProgramsTargetingTpi.cpp
    src/FlightProgramsTargetingTpiTpmTargeting.cpp
    src/FlightSimChannels.cpp
    src/FlightSimClock.cpp
    src/FlightSimCounters.cpp
    src/FlightSimPad.cpp
    src/FlightSimRope.cpp
)
add_library(flight_core STATIC ${flight_sources})
target_include_directories(flight_core PUBLIC includes)
if(MSVC)
    target_compile_definitions(flight_core PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX)
else()
    target_compile_options(flight_core PRIVATE -pedantic-errors)
endif()
add_library(rope_core STATIC src/RopeAgcEngine.cpp src/RopeAgcEngineInit.cpp src/RopeRfopen.cpp src/RopeRopeComputer.cpp src/RopeNasspSnapshot.cpp)
target_include_directories(rope_core PUBLIC includes)
if(WIN32)
    target_compile_definitions(rope_core PRIVATE WIN32 NOMINMAX _CRT_SECURE_NO_WARNINGS)
else()
    target_compile_definitions(rope_core PRIVATE unix)
    target_compile_options(rope_core PRIVATE -pedantic-errors)
endif()
add_library(console_core src/Flight.cpp src/Dsky.cpp src/Ephemeris.cpp src/Spacecraft.cpp)
target_include_directories(console_core PUBLIC includes)
target_link_libraries(console_core PUBLIC flight_core rope_core)
add_dependencies(console_core apollo_data)
if(APOLLO_BUILD_GUI)
    if(EMSCRIPTEN)
        add_executable(ApolloConsole src/Main.cpp)
        target_link_libraries(ApolloConsole PRIVATE console_core)
        target_compile_options(ApolloConsole PRIVATE --use-port=sdl3)
        target_link_options(ApolloConsole PRIVATE
            --use-port=sdl3
            -fexceptions
            -sALLOW_MEMORY_GROWTH=1
            -sSTACK_SIZE=4194304
            -sFORCE_FILESYSTEM=1
            -sEXPORTED_RUNTIME_METHODS=FS,ccall
            "SHELL:--preload-file \"${APOLLO_DATA_DIR}@/data\""
            "SHELL:--shell-file \"${CMAKE_CURRENT_SOURCE_DIR}/web/Shell.html\""
        )
        set_target_properties(ApolloConsole PROPERTIES
            OUTPUT_NAME index
            SUFFIX ".html"
            RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/site")
        set_property(TARGET ApolloConsole APPEND PROPERTY LINK_DEPENDS
            "${CMAKE_CURRENT_SOURCE_DIR}/web/Shell.html"
            "${APOLLO_DATA_DIR}/Comanche055.bin"
            "${APOLLO_DATA_DIR}/Luminary099.bin")
    else()
        find_package(SDL3 CONFIG REQUIRED)
        add_executable(ApolloConsole src/Main.cpp)
        target_link_libraries(ApolloConsole PRIVATE console_core SDL3::SDL3)
        add_custom_command(TARGET ApolloConsole POST_BUILD COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${APOLLO_DATA_DIR}" "$<TARGET_FILE_DIR:ApolloConsole>/data")
    endif()
endif()
