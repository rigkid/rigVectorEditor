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

set(_CLIPPER_SRC
	${CMAKE_CURRENT_LIST_DIR}/third_party/Clipper2/src/clipper.engine.cpp
	${CMAKE_CURRENT_LIST_DIR}/third_party/Clipper2/src/clipper.offset.cpp
	${CMAKE_CURRENT_LIST_DIR}/third_party/Clipper2/src/clipper.rectclip.cpp
)

add_library(${PACK_NAME} STATIC
	src/rigVectorEditor.cpp
	src/rigVectorEditor.h
	src/PathEditOps.cpp
	src/PathEditOps.h
	src/TextOutlineOps.cpp
	src/TextOutlineOps.h
	src/PathBooleanOps.cpp
	src/PathBooleanOps.h
	src/SoftMaskOps.cpp
	src/SoftMaskOps.h
	src/PathFillRegions.cpp
	src/PathFillRegions.h
	${_CLIPPER_SRC}
)
target_link_libraries(${PACK_NAME} PUBLIC rigkit)
if(TARGET rigPlotComponent)
	target_link_libraries(${PACK_NAME} PUBLIC rigPlotComponent)
endif()
target_include_directories(${PACK_NAME} PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/src>
)
# Clipper2 / stb / earcut stay pack-private (no core header exposure).
target_include_directories(${PACK_NAME} PRIVATE
	${CMAKE_CURRENT_LIST_DIR}/third_party/Clipper2/include
	${CMAKE_CURRENT_LIST_DIR}/third_party/stb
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

message(STATUS "Configured pack: ${PACK_NAME} (vector path edit + text + Pathfinder)")
