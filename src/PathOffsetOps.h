#pragma once

#include <vector>
#include <glm/glm.hpp>

namespace rigkit {
namespace pathEdit {

/**
 * @brief Inset closed rings by @p deltaMm (positive = inward), Clipper2 underneath.
 * @details Rings are first normalized with a union under the given fill rule, so
 * winding order and hole nesting do not matter on input. Handles topology changes:
 * the result may be empty (shape consumed), or more rings than the input (splits).
 * Corners are joined round, which suits pen toolpaths.
 * @param rings Closed polygons (last point need not repeat the first).
 * @param deltaMm Inset distance in ring units; negative values outset.
 * @param evenOdd Fill rule for normalization; false = non-zero.
 * @return Offset rings; outer boundaries and holes as separate closed polygons.
 */
std::vector<std::vector<glm::vec2>> insetPolygons(const std::vector<std::vector<glm::vec2>>& rings,
												  float deltaMm, bool evenOdd);

} // namespace pathEdit
} // namespace rigkit
