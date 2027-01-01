# mdlcompiler - the single portable executable.

add_executable(mdlcompiler
    main.cpp rename.cpp
    # source files: readers and the edits made to what they hold
    source/dmxloader.cpp source/dmxvalidate.cpp source/fbxloader.cpp source/smdloader.cpp
    source/meshedit.cpp source/simplify.cpp source/skeletonedit.cpp source/rigbake.cpp
    # compile stage
    compile/compile.cpp
    compile/bonetable.cpp compile/bindpose.cpp compile/realign.cpp
    compile/procedural.cpp compile/jigglechains.cpp compile/softchain.cpp compile/triggerfit.cpp
    compile/attachments.cpp compile/skinning.cpp compile/lods.cpp compile/outputmeshes.cpp compile/flex.cpp
    compile/animation.cpp compile/ikrules.cpp compile/sequences.cpp compile/animcompress.cpp
    compile/physics.cpp compile/firstpersonlegs.cpp compile/firstpersontorso.cpp
    # output files
    write/writefiles.cpp write/mdlbuffer.cpp write/writemdl.cpp write/writeanim.cpp
    write/writevvd.cpp write/writevtx.cpp write/writephy.cpp
    # shared by the .qc and .mdlasm loaders
    script/applyanim.cpp script/applybones.cpp script/applymodel.cpp script/applyphysics.cpp
    script/finish.cpp script/sourcefiles.cpp script/dmxrig.cpp script/facemarkup.cpp script/flexreg.cpp
    # .qc
    qc/qcloader.cpp qc/qcpreprocess.cpp qc/qcsettings.cpp
    qc/qcmodel.cpp qc/qcmeshedit.cpp qc/qcmaterials.cpp qc/qcbones.cpp qc/qcflex.cpp
    qc/qcanimation.cpp qc/qcsequence.cpp qc/qcphysics.cpp
    # .mdlasm
    mdlasm/mdlasmanim.cpp mdlasm/mdlasmcheck.cpp mdlasm/mdlasmflex.cpp mdlasm/mdlasmload.cpp
    mdlasm/mdlasmprefab.cpp)
target_include_directories(mdlcompiler PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

# Each tool owns its own version; there is no project-wide one.
set(TOOL_VERSION 1.114.1)
string(REPLACE "." "," TOOL_VERSION_COMMA "${TOOL_VERSION}")
target_compile_definitions(mdlcompiler PRIVATE PULSEMODEL_VERSION="${TOOL_VERSION}")

# App icon plus Explorer's Details tab (description, product name/version, copyright).
if(WIN32)
    configure_file(version.rc.in "${CMAKE_CURRENT_BINARY_DIR}/version.rc" @ONLY)
    target_sources(mdlcompiler PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/version.rc"
                                       "${CMAKE_SOURCE_DIR}/utf8.manifest")
endif()
# pulse_vhacd is named directly (not just via pulse_phys) because the compile
# stage calls the decomposition API for PhysicsShapeFromRender.
find_package(Threads REQUIRED)
target_link_libraries(mdlcompiler PRIVATE pulse_api pulse_libs pulse_dmx pulse_math pulse_meshopt
                                          pulse_phys pulse_vhacd pulse_ufbx pulse_mdlasm pulse_settings Threads::Threads)
