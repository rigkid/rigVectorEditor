#pragma once

#include <cstddef>
#include <glm/glm.hpp>
#include <string>

#include "CPaths.h"
#include "CTexts.h"
#include "PathBounds.h"

namespace rigkit {
namespace pathEdit {

/**
 * @brief Convert UTF-8 text to filled outline paths via stb_truetype.
 * @param fontPath TrueType / OpenType file.
 * @param sizeMm Em height in millimetres (document units).
 * @param utf8 Text to convert (ASCII + common Latin for v1).
 * @param baselineMm Origin of the baseline (left of first glyph).
 * @param out Appends one compound path per glyph (counters stay holes).
 * @return Number of paths appended, or 0 on failure.
 */
int makeTextOutlines(const std::string& fontPath, float sizeMm, const std::string& utf8,
					 const glm::vec2& baselineMm, ecs::CPaths& out);

/**
 * @brief Shape a live TextItem into filled compound outline paths.
 * @return Number of glyph paths appended.
 */
int shapeText(const std::string& fontPath, const ecs::TextItem& item, ecs::CPaths& out);

/**
 * @brief Axis-aligned bounds of a text run (ascender/descender + advance).
 * @details Empty utf8 still returns a caret-sized box for hit-testing.
 */
plot::PathBounds measureText(const std::string& fontPath, const ecs::TextItem& item);

/**
 * @brief Horizontal advance from baseline origin to @p caretByte (UTF-8 byte index).
 */
float caretAdvanceMm(const std::string& fontPath, const ecs::TextItem& item, size_t caretByte);

} // namespace pathEdit
} // namespace rigkit
