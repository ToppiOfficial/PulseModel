# mdldecompiler - .mdl -> .qc, reusing libs/format and libs/math.

# Reading a .mdl and writing its meshes and clips; l4d_animswap and vmd2valvebiped link it too.
# Each executable defines RecordOutput (apioutput.h).
add_library(pulse_decompile STATIC
    read/mdlread.cpp
    assets/dmxwrite.cpp assets/animwrite.cpp assets/flexrig.cpp)
target_include_directories(pulse_decompile PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(pulse_decompile PUBLIC pulse_libs pulse_math pulse_dmx)

add_executable(mdldecompiler main.cpp apianimation.cpp goldsrc.cpp
    qc/qcwritemodel.cpp qc/qcwritebones.cpp qc/qcwritephysics.cpp qc/qcwriteflex.cpp qc/qcwriteanim.cpp)
# Each tool owns its own version; there is no project-wide one.
set(TOOL_VERSION 0.23.0)
string(REPLACE "." "," TOOL_VERSION_COMMA "${TOOL_VERSION}")
target_compile_definitions(mdldecompiler PRIVATE PULSEMODEL_VERSION="${TOOL_VERSION}")

# App icon plus Explorer's Details tab (description, product name/version, copyright).
if(WIN32)
    configure_file(version.rc.in "${CMAKE_CURRENT_BINARY_DIR}/version.rc" @ONLY)
    target_sources(mdldecompiler PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/version.rc"
                                         "${CMAKE_SOURCE_DIR}/utf8.manifest")
endif()
target_link_libraries(mdldecompiler PRIVATE pulse_decompile pulse_api)
