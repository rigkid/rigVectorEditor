#pragma once

#include <vector>
#include "CPaths.h"

namespace rigkit {
namespace pathEdit {

/**
 * @brief Pathfinder-style boolean (Clipper2).
 * @details Shape Modes use subject = first (or last for MinusBack) and clip =
 * the rest. Pathfinders decompose or filter faces across all selected paths.
 */
enum class PathBooleanOp : int {
	Unite = 0,
	MinusFront = 1, ///< First selected minus the rest
	Intersect = 2,
	Exclude = 3,   ///< Xor
	MinusBack = 4, ///< Last selected minus the rest
	Divide = 5,	   ///< All subdivided closed pieces from mutual cuts
	Trim = 6,	   ///< Drop pieces hidden under more-front selection peers
	Merge = 7,	   ///< Trim, then unite remaining pieces
	Crop = 8,	   ///< Keep pieces of lower paths inside the topmost (last)
	Outline = 9	   ///< Non-overlapping faces of the arrangement
};

/**
 * @brief Boolean over selected path indices; replaces operands with result paths.
 * @details Flattens curves to Clipper2 to closed LineTo + Close paths.
 * Paint inherits from the first operand (or last for MinusBack / Crop mask).
 * Requires @p indices.size() >= 2.
 * @return true when at least one result path was written.
 */
bool applyPathBoolean(ecs::CPaths& bag, const std::vector<int>& indices, PathBooleanOp op,
					  float flattenTolMm = 0.25f);

} // namespace pathEdit
} // namespace rigkit
