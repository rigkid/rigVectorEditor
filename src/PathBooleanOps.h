#pragma once

#include <vector>
#include "CPaths.h"

namespace rigkit {
namespace pathEdit {

/** @brief Pathfinder-style boolean (Clipper2 EvenOdd, ReplaceSelection). */
enum class PathBooleanOp : int {
	Unite = 0,
	MinusFront = 1, ///< First selected minus the rest
	Intersect = 2,
	Exclude = 3		///< Xor
};

/**
 * @brief Boolean over selected path indices; replaces operands with result polylines.
 * @details Flattens curves → Clipper2 PathsD → closed LineTo + Close paths.
 * Paint inherits from the first operand. Requires @p indices.size() >= 2.
 * @return true when at least one result path was written.
 */
bool applyPathBoolean(ecs::CPaths& bag, const std::vector<int>& indices, PathBooleanOp op,
					  float flattenTolMm = 0.25f);

} // namespace pathEdit
} // namespace rigkit
