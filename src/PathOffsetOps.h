#pragma once

#include <vector>
#include <glm/glm.hpp>

#include "CPaths.h"

namespace rigkit {
namespace pathEdit {

/** @brief Corner join when offsetting closed rings (Clipper2 underneath). */
enum class JoinStyle : int {
	Round = 0,
	Miter = 1,
	Bevel = 2
};

/**
 * @brief Inset closed rings by @p deltaMm (positive = inward), Clipper2 underneath.
 * @details Rings are first normalized with a union under the given fill rule, so
 * winding order and hole nesting do not matter on input. Handles topology changes:
 * the result may be empty (shape consumed), or more rings than the input (splits).
 * Default join is Round, which suits pen toolpaths.
 * @param rings Closed polygons (last point need not repeat the first).
 * @param deltaMm Inset distance in ring units; negative values outset.
 * @param evenOdd Fill rule for normalization; false = non-zero.
 * @param arcTolMm Chord error for round joins and simplify. 0 keeps a coarse
 *        heuristic (10% of |delta|, floor 0.05 mm) so one-off offsets stay
 *        cheap. Fill generation passes the document flatten tolerance.
 * @param join Corner join; Round is the historic default.
 * @param miterLimit Clipper miter limit (used when @p join is Miter).
 * @return Offset rings; outer boundaries and holes as separate closed polygons.
 */
std::vector<std::vector<glm::vec2>> insetPolygons(const std::vector<std::vector<glm::vec2>>& rings,
												  float deltaMm, bool evenOdd,
												  float arcTolMm = 0.f,
												  JoinStyle join = JoinStyle::Round,
												  float miterLimit = 2.f);

/**
 * @brief Flatten one path and offset it (positive @p offsetMm = outward).
 * @details Dialog / Illustrator convention is opposite insetPolygons.
 */
std::vector<std::vector<glm::vec2>> offsetPathRings(const ecs::CPath& path, bool evenOdd,
													float offsetMm, JoinStyle join,
													float miterLimit, float flattenTolMm);

/**
 * @brief Offset selected path indices; appends result paths with inherited paint.
 * @details Flattens through Clipper2 at @p flattenTolMm, then fits LineTo/CubicTo
 * so the editor keeps curves. Positive @p offsetMm is outward.
 * When @p keepOriginal is false, source paths are deleted after a successful write.
 * @return New path indices (empty when nothing was written).
 */
std::vector<int> applyPathOffset(ecs::CPaths& bag, const std::vector<int>& indices, float offsetMm,
								 JoinStyle join, float miterLimit, float flattenTolMm,
								 bool keepOriginal);

} // namespace pathEdit
} // namespace rigkit
