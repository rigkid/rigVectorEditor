file(READ "${CMAKE_CURRENT_LIST_DIR}/pack.json" PACK_JSON)
string(JSON PACK_NAME GET "${PACK_JSON}" name)

if(NOT TARGET rigPlotComponent)
	if(DEFINED RIGKIT_ROOT AND NOT RIGKIT_ROOT STREQUAL "")
		set(_dep "${RIGKIT_ROOT}/packs/rigPlotComponent")
	else()
		set(_dep "${CMAKE_SOURCE_DIR}/packs/rigPlotComponent")
	endif()
	if(EXISTS "${_dep}/CMakeLists.txt")
		add_subdirectory("${_dep}" "${CMAKE_BINARY_DIR}/packs/rigPlotComponent")
	endif()
endif()

if(NOT TARGET rigComponent)
	if(DEFINED RIGKIT_ROOT AND NOT RIGKIT_ROOT STREQUAL "")
		set(_rigComponent_dir "${RIGKIT_ROOT}/packs/rigComponent")
	else()
		set(_rigComponent_dir "${CMAKE_SOURCE_DIR}/packs/rigComponent")
	endif()
	if(EXISTS "${_rigComponent_dir}/CMakeLists.txt")
		add_subdirectory("${_rigComponent_dir}" "${CMAKE_BINARY_DIR}/packs/rigComponent")
	endif()
endif()

if(NOT TARGET rigTrueType)
	if(DEFINED RIGKIT_ROOT AND NOT RIGKIT_ROOT STREQUAL "")
		set(_tt "${RIGKIT_ROOT}/packs/rigTrueType")
	else()
		set(_tt "${CMAKE_SOURCE_DIR}/packs/rigTrueType")
	endif()
	if(EXISTS "${_tt}/CMakeLists.txt")
		add_subdirectory("${_tt}" "${CMAKE_BINARY_DIR}/packs/rigTrueType")
	endif()
endif()

set(_CLIPPER_SRC
	${CMAKE_CURRENT_LIST_DIR}/third_party/Clipper2/src/clipper.engine.cpp
	${CMAKE_CURRENT_LIST_DIR}/third_party/Clipper2/src/clipper.offset.cpp
	${CMAKE_CURRENT_LIST_DIR}/third_party/Clipper2/src/clipper.rectclip.cpp
)

add_library(${PACK_NAME} STATIC
	src/rigVectorEditor.cpp
	src/rigVectorEditor.h
	src/CPathEditSelection.h
	src/PathEditOps.cpp
	src/PathEditOps.h
	src/PathFitOps.cpp
	src/PathFitOps.h
	src/PathTools.cpp
	src/PathTools.h
	src/SelectionBounds.cpp
	src/SelectionBounds.h
	src/TextOutlineOps.cpp
	src/TextOutlineOps.h
	src/PathBooleanOps.cpp
	src/PathBooleanOps.h
	src/PathOffsetOps.cpp
	src/PathOffsetOps.h
	src/SoftMaskOps.cpp
	src/SoftMaskOps.h
	src/PathFillRegions.cpp
	src/PathFillRegions.h
	src/VectorMeshCache.cpp
	src/VectorMeshCache.h
	src/DocMeshes.cpp
	src/DocMeshes.h
	${_CLIPPER_SRC}
)

if(EXISTS "${CMAKE_CURRENT_LIST_DIR}/src/PathAlignOps.cpp")
	target_sources(${PACK_NAME} PRIVATE src/PathAlignOps.cpp src/PathAlignOps.h)
endif()

target_link_libraries(${PACK_NAME} PUBLIC rigkit)
if(TARGET rigPlotComponent)
	target_link_libraries(${PACK_NAME} PUBLIC rigPlotComponent)
endif()
if(TARGET rigComponent)
	target_link_libraries(${PACK_NAME} PUBLIC rigComponent)
endif()
if(TARGET rigTrueType)
	target_link_libraries(${PACK_NAME} PUBLIC rigTrueType)
endif()
target_include_directories(${PACK_NAME} PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/src>
)
target_compile_definitions(${PACK_NAME} PUBLIC RIGKIT_HAS_RIGVECTOREDITOR=1)
# Clipper2 / earcut stay pack-private (no core header exposure).
target_include_directories(${PACK_NAME} PRIVATE
	${CMAKE_CURRENT_LIST_DIR}/third_party/Clipper2/include
	${CMAKE_CURRENT_LIST_DIR}/third_party/earcut
)

if(EXISTS "${CMAKE_CURRENT_LIST_DIR}/tools/bezier_edit_smoke.cpp")
	add_executable(bezier_edit_smoke "${CMAKE_CURRENT_LIST_DIR}/tools/bezier_edit_smoke.cpp")
	target_link_libraries(bezier_edit_smoke PRIVATE ${PACK_NAME})
endif()

if(EXISTS "${CMAKE_CURRENT_LIST_DIR}/tools/text_outline_smoke.cpp")
	add_executable(text_outline_smoke "${CMAKE_CURRENT_LIST_DIR}/tools/text_outline_smoke.cpp")
	target_link_libraries(text_outline_smoke PRIVATE ${PACK_NAME})
	set(_TEXT_SMOKE_FONT "${CMAKE_CURRENT_LIST_DIR}/../rigImGui/fonts/Roboto-Regular.ttf")
	file(TO_CMAKE_PATH "${_TEXT_SMOKE_FONT}" _TEXT_SMOKE_FONT)
	target_compile_definitions(text_outline_smoke PRIVATE
		"RIGKIT_TEXT_SMOKE_FONT=\"${_TEXT_SMOKE_FONT}\""
	)
endif()

if(EXISTS "${CMAKE_CURRENT_LIST_DIR}/tools/path_boolean_smoke.cpp")
	add_executable(path_boolean_smoke "${CMAKE_CURRENT_LIST_DIR}/tools/path_boolean_smoke.cpp")
	target_link_libraries(path_boolean_smoke PRIVATE ${PACK_NAME})
endif()

if(EXISTS "${CMAKE_CURRENT_LIST_DIR}/tools/path_align_smoke.cpp")
	add_executable(path_align_smoke "${CMAKE_CURRENT_LIST_DIR}/tools/path_align_smoke.cpp")
	target_link_libraries(path_align_smoke PRIVATE ${PACK_NAME})
endif()

if(EXISTS "${CMAKE_CURRENT_LIST_DIR}/tools/path_offset_smoke.cpp")
	add_executable(path_offset_smoke "${CMAKE_CURRENT_LIST_DIR}/tools/path_offset_smoke.cpp")
	target_link_libraries(path_offset_smoke PRIVATE ${PACK_NAME})
endif()

if(EXISTS "${CMAKE_CURRENT_LIST_DIR}/tools/path_tools_smoke.cpp")
	add_executable(path_tools_smoke "${CMAKE_CURRENT_LIST_DIR}/tools/path_tools_smoke.cpp")
	target_link_libraries(path_tools_smoke PRIVATE ${PACK_NAME})
endif()

message(STATUS "Configured pack: ${PACK_NAME} (vector path edit + text + Pathfinder)")
