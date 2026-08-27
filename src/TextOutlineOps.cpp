#include "TextOutlineOps.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <vector>

#define STB_TRUETYPE_IMPLEMENTATION
#define STBTT_STATIC
#include "stb_truetype.h"
#include "PathEditOps.h"

namespace rigkit {
namespace pathEdit {
namespace {

glm::vec2 quadToCubicC1(const glm::vec2& p0, const glm::vec2& q) {
	return p0 + (2.f / 3.f) * (q - p0);
}

glm::vec2 quadToCubicC2(const glm::vec2& p1, const glm::vec2& q) {
	return p1 + (2.f / 3.f) * (q - p1);
}

bool loadFontFile(const std::string& path, std::vector<unsigned char>& out) {
	std::ifstream f(path, std::ios::binary | std::ios::ate);
	if (!f) {
		return false;
	}
	const auto sz = f.tellg();
	if (sz <= 0) {
		return false;
	}
	out.resize(static_cast<size_t>(sz));
	f.seekg(0);
	f.read(reinterpret_cast<char*>(out.data()), sz);
	return static_cast<bool>(f);
}

int decodeUtf8(const char*& p, const char* end) {
	if (p >= end) {
		return 0;
	}
	const unsigned char c0 = static_cast<unsigned char>(*p++);
	if (c0 < 0x80) {
		return c0;
	}
	if ((c0 & 0xE0) == 0xC0 && p < end) {
		const unsigned char c1 = static_cast<unsigned char>(*p++);
		return ((c0 & 0x1F) << 6) | (c1 & 0x3F);
	}
	if ((c0 & 0xF0) == 0xE0 && p + 1 < end) {
		const unsigned char c1 = static_cast<unsigned char>(*p++);
		const unsigned char c2 = static_cast<unsigned char>(*p++);
		return ((c0 & 0x0F) << 12) | ((c1 & 0x3F) << 6) | (c2 & 0x3F);
	}
	if ((c0 & 0xF8) == 0xF0 && p + 2 < end) {
		const unsigned char c1 = static_cast<unsigned char>(*p++);
		const unsigned char c2 = static_cast<unsigned char>(*p++);
		const unsigned char c3 = static_cast<unsigned char>(*p++);
		return ((c0 & 0x07) << 18) | ((c1 & 0x3F) << 12) | ((c2 & 0x3F) << 6) | (c3 & 0x3F);
	}
	return 0;
}

/**
 * @brief Append one compound path for a glyph (outer + hole contours in one CPath).
 * @details Contours keep stb_truetype winding; later STBTT_vmove appends Close+MoveTo
 * into the same path so NonZero fill can resolve counters.
 * @return 1 when a path was appended, else 0.
 */
int appendGlyphContours(ecs::CPaths& out, stbtt_fontinfo& font, int glyph, float scale,
						const glm::vec2& origin, const glm::vec4& fill) {
	stbtt_vertex* verts = nullptr;
	const int n = stbtt_GetGlyphShape(&font, glyph, &verts);
	if (n <= 0 || !verts) {
		if (verts) {
			stbtt_FreeShape(&font, verts);
		}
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

	for (int i = 0; i < n; ++i) {
		const stbtt_vertex& v = verts[i];
		const glm::vec2 p{origin.x + static_cast<float>(v.x) * scale,
						  origin.y - static_cast<float>(v.y) * scale};
		if (v.type == STBTT_vmove) {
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
		} else if (v.type == STBTT_vline) {
			if (pathIndex >= 0) {
				appendLineTo(out, pathIndex, p);
			}
			cur = p;
		} else if (v.type == STBTT_vcurve) {
			// Quad: control (cx,cy), end (x,y) to cubic for CPath
			const glm::vec2 q{origin.x + static_cast<float>(v.cx) * scale,
							  origin.y - static_cast<float>(v.cy) * scale};
			if (pathIndex >= 0) {
				appendCubicTo(out, pathIndex, quadToCubicC1(cur, q), quadToCubicC2(p, q), p);
			}
			cur = p;
		}
	}
	closeContour();
	stbtt_FreeShape(&font, verts);
	return pathIndex >= 0 ? 1 : 0;
}

} // namespace

int makeTextOutlines(const std::string& fontPath, float sizeMm, const std::string& utf8,
					 const glm::vec2& baselineMm, ecs::CPaths& out) {
	ecs::TextItem item;
	item.text = utf8;
	item.sizeMm = sizeMm;
	item.baselineMm = baselineMm;
	item.rgba = {0.f, 0.f, 0.f, 1.f};
	return shapeText(fontPath, item, out);
}

int shapeText(const std::string& fontPath, const ecs::TextItem& item, ecs::CPaths& out) {
	if (fontPath.empty() || item.text.empty() || item.sizeMm <= 0.f) {
		return 0;
	}
	std::vector<unsigned char> bytes;
	if (!loadFontFile(fontPath, bytes)) {
		return 0;
	}
	stbtt_fontinfo font{};
	if (!stbtt_InitFont(&font, bytes.data(), stbtt_GetFontOffsetForIndex(bytes.data(), 0))) {
		return 0;
	}

	const float scale = stbtt_ScaleForPixelHeight(&font, item.sizeMm);
	float penX = item.baselineMm.x;
	const float penY = item.baselineMm.y;
	int total = 0;
	const char* p = item.text.c_str();
	const char* end = p + item.text.size();
	int prevCode = 0;
	while (p < end) {
		const int code = decodeUtf8(p, end);
		if (code <= 0) {
			break;
		}
		if (prevCode) {
			penX +=
				scale * static_cast<float>(stbtt_GetCodepointKernAdvance(&font, prevCode, code));
		}
		const int glyph = stbtt_FindGlyphIndex(&font, code);
		int adv = 0, lsb = 0;
		stbtt_GetGlyphHMetrics(&font, glyph, &adv, &lsb);
		(void)lsb;
		if (glyph != 0) {
			total += appendGlyphContours(out, font, glyph, scale, {penX, penY}, item.rgba);
		}
		penX += scale * static_cast<float>(adv);
		prevCode = code;
	}
	return total;
}

plot::PathBounds measureText(const std::string& fontPath, const ecs::TextItem& item) {
	plot::PathBounds b;
	if (fontPath.empty() || item.sizeMm <= 0.f) {
		return b;
	}
	std::vector<unsigned char> bytes;
	if (!loadFontFile(fontPath, bytes)) {
		return b;
	}
	stbtt_fontinfo font{};
	if (!stbtt_InitFont(&font, bytes.data(), stbtt_GetFontOffsetForIndex(bytes.data(), 0))) {
		return b;
	}

	const float scale = stbtt_ScaleForPixelHeight(&font, item.sizeMm);
	int ascent = 0, descent = 0, lineGap = 0;
	stbtt_GetFontVMetrics(&font, &ascent, &descent, &lineGap);
	(void)lineGap;

	float advance = 0.f;
	const char* p = item.text.c_str();
	const char* end = p + item.text.size();
	int prevCode = 0;
	while (p < end) {
		const int code = decodeUtf8(p, end);
		if (code <= 0) {
			break;
		}
		if (prevCode) {
			advance +=
				scale * static_cast<float>(stbtt_GetCodepointKernAdvance(&font, prevCode, code));
		}
		const int glyph = stbtt_FindGlyphIndex(&font, code);
		int adv = 0, lsb = 0;
		stbtt_GetGlyphHMetrics(&font, glyph, &adv, &lsb);
		(void)lsb;
		advance += scale * static_cast<float>(adv);
		prevCode = code;
	}

	// Empty string: caret-sized box so click-to-place stays hittable.
	const float width = std::max(advance, item.sizeMm * 0.15f);
	const float top = item.baselineMm.y - static_cast<float>(ascent) * scale;
	const float bottom = item.baselineMm.y - static_cast<float>(descent) * scale;
	b.minX = item.baselineMm.x;
	b.maxX = item.baselineMm.x + width;
	b.minY = std::min(top, bottom);
	b.maxY = std::max(top, bottom);
	b.empty = false;
	return b;
}

float caretAdvanceMm(const std::string& fontPath, const ecs::TextItem& item, size_t caretByte) {
	if (fontPath.empty() || item.sizeMm <= 0.f || caretByte == 0) {
		return 0.f;
	}
	std::vector<unsigned char> bytes;
	if (!loadFontFile(fontPath, bytes)) {
		return 0.f;
	}
	stbtt_fontinfo font{};
	if (!stbtt_InitFont(&font, bytes.data(), stbtt_GetFontOffsetForIndex(bytes.data(), 0))) {
		return 0.f;
	}
	const float scale = stbtt_ScaleForPixelHeight(&font, item.sizeMm);
	float advance = 0.f;
	const char* p = item.text.c_str();
	const char* end = p + std::min(caretByte, item.text.size());
	int prevCode = 0;
	while (p < end) {
		const int code = decodeUtf8(p, end);
		if (code <= 0) {
			break;
		}
		if (prevCode) {
			advance +=
				scale * static_cast<float>(stbtt_GetCodepointKernAdvance(&font, prevCode, code));
		}
		const int glyph = stbtt_FindGlyphIndex(&font, code);
		int adv = 0, lsb = 0;
		stbtt_GetGlyphHMetrics(&font, glyph, &adv, &lsb);
		(void)lsb;
		advance += scale * static_cast<float>(adv);
		prevCode = code;
	}
	return advance;
}

} // namespace pathEdit
} // namespace rigkit
