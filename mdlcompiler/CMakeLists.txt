# mdlcompiler - the single portable executable.

add_executable(mdlcompiler
    main.cpp rename.cpp
    # source files: readers and the edits made to what they hold
    source/dmxloader.cpp source/dmxvalidate.cpp source/fbxloader.cpp source/smdloader.cpp
    source/meshedit.cpp source/simplify.cpp source/skeletonedit.cpp
    # compile stage
    compile/compile.cpp compile/jigglechains.cpp compile/triggerfit.cpp
    # output files
    write/writemdl.cpp write/writevtx.cpp write/writephy.cpp
    # shared by the .qc and .mdlasm loaders
    script/applyanim.cpp script/applybones.cpp script/applymodel.cpp script/applyphysics.cpp
    script/finish.cpp script/sourcefiles.cpp script/dmxrig.cpp script/facemarkup.cpp script/flexreg.cpp
    # .qc
    qc/qcloader.cpp
    # .mdlasm
    mdlasm/mdlasmanim.cpp mdlasm/mdlasmfile.cpp mdlasm/mdlasmflex.cpp mdlasm/mdlasmload.cpp
    mdlasm/mdlasmprefab.cpp mdlasm/mdlasmread.cpp)
target_include_directories(mdlcompiler PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

# Each tool owns its own version; there is no project-wide one.
set(TOOL_VERSION 1.89.4)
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
                                          pulse_phys pulse_vhacd pulse_ufbx pulse_zstd Threads::Threads)
