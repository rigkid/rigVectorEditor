#include "VectorMeshCache.h"

#include "PathFlatten.h"

#include <cstring>

namespace rigkit {
namespace pathEdit {
namespace {

constexpr uint64_t kFnvOffset = 14695981039346656037ull;
constexpr uint64_t kFnvPrime = 1099511628211ull;

inline void hashBytes(uint64_t& h, const void* data, size_t n) {
	const auto* p = static_cast<const uint8_t*>(data);
	for (size_t i = 0; i < n; ++i) {
		h ^= static_cast<uint64_t>(p[i]);
		h *= kFnvPrime;
	}
}

inline void hashU32(uint64_t& h, uint32_t v) {
	hashBytes(h, &v, sizeof(v));
}

inline void hashU64(uint64_t& h, uint64_t v) {
	hashBytes(h, &v, sizeof(v));
}

inline void hashFloat(uint64_t& h, float v) {
	if (v == 0.f) {
		v = 0.f;
	}
	uint32_t bits = 0;
	std::memcpy(&bits, &v, sizeof(bits));
	hashU32(h, bits);
}

inline void hashVec2(uint64_t& h, const glm::vec2& v) {
	hashFloat(h, v.x);
	hashFloat(h, v.y);
}

} // namespace

uint64_t VectorMeshCache::hashPathGeometry(const ecs::CPath& path, float tolMm) {
	uint64_t h = kFnvOffset;
	hashFloat(h, tolMm);
	hashU64(h, static_cast<uint64_t>(path.commands.size()));
	for (const auto& c : path.commands) {
		hashU32(h, static_cast<uint32_t>(c.type));
		switch (c.type) {
		case ecs::CPath::Cmd::MoveTo:
		case ecs::CPath::Cmd::LineTo:
			hashVec2(h, c.p);
			break;
		case ecs::CPath::Cmd::QuadTo:
			hashVec2(h, c.c1);
			hashVec2(h, c.p);
			break;
		case ecs::CPath::Cmd::CubicTo:
			hashVec2(h, c.c1);
			hashVec2(h, c.c2);
			hashVec2(h, c.p);
			break;
		case ecs::CPath::Cmd::Close:
			break;
		}
	}
	return h;
}

uint64_t VectorMeshCache::hashStrokeStyle(uint64_t geomHash, const StrokeStyle& st) {
	uint64_t h = geomHash;
	hashFloat(h, st.widthMm);
	hashU32(h, static_cast<uint32_t>(st.cap));
	hashU32(h, static_cast<uint32_t>(st.join));
	hashFloat(h, st.miterLimit);
	hashFloat(h, st.dashOffsetMm);
	hashU64(h, static_cast<uint64_t>(st.dash.size()));
	for (float d : st.dash) {
		hashFloat(h, d);
	}
	return h;
}

uint64_t VectorMeshCache::hashDash(uint64_t geomHash, const std::vector<float>& dash,
								   float dashOffsetMm) {
	uint64_t h = geomHash;
	hashFloat(h, dashOffsetMm);
	hashU64(h, static_cast<uint64_t>(dash.size()));
	for (float d : dash) {
		hashFloat(h, d);
	}
	return h;
}

uint64_t VectorMeshCache::hashClippedFill(uint64_t geomHash, float x, float y, float w, float h,
										  PathFillRule rule) {
	uint64_t key = geomHash;
	hashFloat(key, x);
	hashFloat(key, y);
	hashFloat(key, w);
	hashFloat(key, h);
	hashU32(key, static_cast<uint32_t>(rule) + 41u);
	return key;
}

void VectorMeshCache::clear() {
	m_contours.clear();
	m_fills.clear();
	m_clippedFills.clear();
	m_strokes.clear();
	m_dashes.clear();
}

void VectorMeshCache::pruneUnused() {
	auto pruneMap = [gen = m_frameGen](auto& map) {
		for (auto it = map.begin(); it != map.end();) {
			if (it->second.lastGen != gen) {
				it = map.erase(it);
			} else {
				++it;
			}
		}
	};
	pruneMap(m_contours);
	pruneMap(m_fills);
	pruneMap(m_clippedFills);
	pruneMap(m_strokes);
	pruneMap(m_dashes);
}

const std::vector<std::vector<glm::vec2>>& VectorMeshCache::contours(const ecs::CPath& path,
																	 uint64_t geomHash,
																	 float tolMm) {
	auto it = m_contours.find(geomHash);
	if (it != m_contours.end()) {
		it->second.lastGen = m_frameGen;
		return it->second.contours;
	}
	auto& entry = m_contours[geomHash];
	entry.lastGen = m_frameGen;
	entry.contours = path::flattenPathContours(path, tolMm);
	return entry.contours;
}

const FillMesh& VectorMeshCache::fillMesh(const ecs::CPath& path, uint64_t geomHash, float tolMm,
										  PathFillRule rule) {
	uint64_t key = geomHash;
	hashU32(key, static_cast<uint32_t>(rule) + 17u);
	auto it = m_fills.find(key);
	if (it != m_fills.end()) {
		it->second.lastGen = m_frameGen;
		return it->second.mesh;
	}
	auto& entry = m_fills[key];
	entry.lastGen = m_frameGen;
	entry.mesh = pathEdit::fillMesh(path, tolMm, rule);
	return entry.mesh;
}

const FillMesh& VectorMeshCache::fillMeshClipped(const ecs::CPath& path, uint64_t clipHash, float x,
												 float y, float w, float h, float tolMm,
												 PathFillRule rule) {
	auto it = m_clippedFills.find(clipHash);
	if (it != m_clippedFills.end()) {
		it->second.lastGen = m_frameGen;
		return it->second.mesh;
	}
	auto& entry = m_clippedFills[clipHash];
	entry.lastGen = m_frameGen;
	entry.mesh = pathEdit::fillMeshClippedToRect(path, x, y, w, h, tolMm, rule);
	return entry.mesh;
}

const FillMesh& VectorMeshCache::strokeMesh(const ecs::CPath& path, uint64_t strokeHash,
											const StrokeStyle& style, float tolMm) {
	auto it = m_strokes.find(strokeHash);
	if (it != m_strokes.end()) {
		it->second.lastGen = m_frameGen;
		return it->second.mesh;
	}
	auto& entry = m_strokes[strokeHash];
	entry.lastGen = m_frameGen;
	entry.mesh = pathEdit::strokeMesh(path, style, tolMm);
	return entry.mesh;
}

const std::vector<std::vector<glm::vec2>>& VectorMeshCache::dashContours(
	const std::vector<std::vector<glm::vec2>>& srcContours, uint64_t dashHash,
	const std::vector<float>& dash, float dashOffsetMm) {
	auto it = m_dashes.find(dashHash);
	if (it != m_dashes.end()) {
		it->second.lastGen = m_frameGen;
		return it->second.contours;
	}
	auto& entry = m_dashes[dashHash];
	entry.lastGen = m_frameGen;
	entry.contours = pathEdit::dashContours(srcContours, dash, dashOffsetMm);
	return entry.contours;
}

} // namespace pathEdit
} // namespace rigkit
