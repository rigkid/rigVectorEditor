#include "TextOutlineOps.h"

#include "Face.h"
#include "PathEditOps.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace rigkit {
namespace pathEdit {
namespace {

glm::vec2 quadToCubicC1(const glm::vec2& p0, const glm::vec2& q) {
	return p0 + (2.f / 3.f) * (q - p0);
}

glm::vec2 quadToCubicC2(const glm::vec2& p1, const glm::vec2& q) {
	return p1 + (2.f / 3.f) * (q - p1);
}

/**
 * @brief Append one compound path for a glyph (outer + hole contours in one CPath).
 * @details Contours keep font winding; later Move vertices append Close+MoveTo
 * into the same path so NonZero fill can resolve counters.
 * @return 1 when a path was appended, else 0.
 */
int appendGlyphContours(ecs::CPaths& out, const std::vector<typeface::GlyphVertex>& verts,
						const glm::vec2& origin, const glm::vec4& fill) {
	if (verts.empty()) {
		return 0;
	}

	int pathIndex = -1;
	glm::vec2 cur{};

	auto closeContour = [&]() {
		if (pathIndex < 0) {
			return;
		}
		auto& cmds = out.paths[static_cast<size_t>(pathIndex)].commands;
		if (!cmds.empty() && cmds.back().type != ecs::CPath::Cmd::Close) {
			cmds.push_back({ecs::CPath::Cmd::Close, {}, {}, {}});
		}
	};

	for (const auto& v : verts) {
		const glm::vec2 p = origin + v.p;
		if (v.kind == typeface::VertexKind::Move) {
			if (pathIndex < 0) {
				pathIndex = beginPath(out, p);
				if (pathIndex >= 0) {
					setPathFilled(out, pathIndex, true);
					setPathStroked(out, pathIndex, false);
					setPathFillColor(out, pathIndex, fill);
				}
			} else {
				closeContour();
				auto& cmds = out.paths[static_cast<size_t>(pathIndex)].commands;
				cmds.push_back({ecs::CPath::Cmd::MoveTo, p, {}, {}});
			}
			cur = p;
		} else if (v.kind == typeface::VertexKind::Line) {
			if (pathIndex >= 0) {
				appendLineTo(out, pathIndex, p);
			}
			cur = p;
		} else if (v.kind == typeface::VertexKind::Quad) {
			// Quad: control c1, end p to cubic for CPath
			const glm::vec2 q = origin + v.c1;
			if (pathIndex >= 0) {
				appendCubicTo(out, pathIndex, quadToCubicC1(cur, q), quadToCubicC2(p, q), p);
			}
			cur = p;
		} else {
			if (pathIndex >= 0) {
				appendCubicTo(out, pathIndex, origin + v.c1, origin + v.c2, p);
			}
			cur = p;
		}
	}
	closeContour();
	return pathIndex >= 0 ? 1 : 0;
}

float runAdvance(const typeface::Face& face, const ecs::TextItem& item, size_t byteLimit) {
	float advance = 0.f;
	const char* p = item.text.c_str();
	const char* end = p + std::min(byteLimit, item.text.size());
	int prevCode = 0;
	while (p < end) {
		const int code = typeface::nextUtf8(p, end);
		if (code <= 0) {
			break;
		}
		if (prevCode) {
			advance += typeface::kernCodepoints(face, prevCode, code, item.size);
		}
		advance += typeface::advanceCodepoint(face, code, item.size);
		prevCode = code;
	}
	return advance;
}

} // namespace

int makeTextOutlines(const std::string& fontPath, float size, const std::string& utf8,
					 const glm::vec2& baseline, ecs::CPaths& out) {
	ecs::TextItem item;
	item.text = utf8;
	item.size = size;
	item.baseline = baseline;
	item.rgba = {0.f, 0.f, 0.f, 1.f};
	return shapeText(fontPath, item, out);
}

int shapeText(const std::string& fontPath, const ecs::TextItem& item, ecs::CPaths& out) {
	if (fontPath.empty() || item.text.empty() || item.size <= 0.f) {
		return 0;
	}
	typeface::Face face;
	if (!typeface::loadFaceFile(fontPath, face)) {
		return 0;
	}

	const float scale = typeface::scaleForPixelHeight(face, item.size);
	float penX = item.baseline.x;
	const float penY = item.baseline.y;
	int total = 0;
	const char* p = item.text.c_str();
	const char* end = p + item.text.size();
	int prevCode = 0;
	std::vector<typeface::GlyphVertex> verts;
	while (p < end) {
		const int code = typeface::nextUtf8(p, end);
		if (code <= 0) {
			break;
		}
		if (prevCode) {
			penX += typeface::kernCodepoints(face, prevCode, code, item.size);
		}
		if (typeface::glyphIndex(face, code) != 0 &&
			typeface::glyphOutline(face, code, scale, verts)) {
			total += appendGlyphContours(out, verts, {penX, penY}, item.rgba);
		}
		penX += typeface::advanceCodepoint(face, code, item.size);
		prevCode = code;
	}
	return total;
}

plot::PathBounds measureText(const std::string& fontPath, const ecs::TextItem& item) {
	plot::PathBounds b;
	if (fontPath.empty() || item.size <= 0.f) {
		return b;
	}
	typeface::Face face;
	if (!typeface::loadFaceFile(fontPath, face)) {
		return b;
	}

	float ascent = 0.f;
	float descent = 0.f;
	if (!typeface::faceVMetrics(face, item.size, ascent, descent)) {
		return b;
	}
	const float advance = runAdvance(face, item, item.text.size());

	// Empty string: caret-sized box so click-to-place stays hittable.
	const float width = std::max(advance, item.size * 0.15f);
	const float top = item.baseline.y - ascent;
	const float bottom = item.baseline.y - descent;
	b.minX = item.baseline.x;
	b.maxX = item.baseline.x + width;
	b.minY = std::min(top, bottom);
	b.maxY = std::max(top, bottom);
	b.empty = false;
	return b;
}

float caretAdvanceMm(const std::string& fontPath, const ecs::TextItem& item, size_t caretByte) {
	if (fontPath.empty() || item.size <= 0.f || caretByte == 0) {
		return 0.f;
	}
	typeface::Face face;
	if (!typeface::loadFaceFile(fontPath, face)) {
		return 0.f;
	}
	return runAdvance(face, item, caretByte);
}

} // namespace pathEdit
} // namespace rigkit
