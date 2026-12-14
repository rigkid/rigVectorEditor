#pragma once

#include <glm/glm.hpp>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include "CPath.h"
#include "PathFillRegions.h"

namespace rigkit {
namespace pathEdit {

/**
 * @brief Content-hash cache for flattened contours, Clipper2/earcut fill meshes,
 * stroke meshes, and dashed polylines over @ref ecs::CPath.
 * @details Pure CPU geometry (zero GL, zero ImGui). Call @ref beginFrame before a
 * render pass and @ref pruneUnused after so deleted paths free automatically; call
 * @ref clear on document switch.
 */
class VectorMeshCache {
  public:
	static uint64_t hashPathGeometry(const ecs::CPath& path, float tolMm);
	static uint64_t hashStrokeStyle(uint64_t geomHash, const StrokeStyle& style);
	static uint64_t hashDash(uint64_t geomHash, const std::vector<float>& dash, float dashOffsetMm);
	/** @brief Content hash for @ref fillMeshClipped (geom + clip rect + rule). */
	static uint64_t hashClippedFill(uint64_t geomHash, float x, float y, float w, float h,
									PathFillRule rule);

	void beginFrame() { ++m_frameGen; }
	void pruneUnused();
	void clear();

	const std::vector<std::vector<glm::vec2>>& contours(const ecs::CPath& path, uint64_t geomHash,
														float tolMm);
	const FillMesh& fillMesh(const ecs::CPath& path, uint64_t geomHash, float tolMm,
							 PathFillRule rule);
	const FillMesh& fillMeshClipped(const ecs::CPath& path, uint64_t clipHash, float x, float y,
									float w, float h, float tolMm,
									PathFillRule rule = PathFillRule::NonZero);
	const FillMesh& strokeMesh(const ecs::CPath& path, uint64_t strokeHash,
							   const StrokeStyle& style, float tolMm);
	const std::vector<std::vector<glm::vec2>>& dashContours(
		const std::vector<std::vector<glm::vec2>>& srcContours, uint64_t dashHash,
		const std::vector<float>& dash, float dashOffsetMm);

  private:
	struct ContoursEntry {
		uint64_t lastGen = 0;
		std::vector<std::vector<glm::vec2>> contours;
	};

	struct MeshEntry {
		uint64_t lastGen = 0;
		FillMesh mesh;
	};

	uint64_t m_frameGen = 0;
	std::unordered_map<uint64_t, ContoursEntry> m_contours;
	std::unordered_map<uint64_t, MeshEntry> m_fills;
	std::unordered_map<uint64_t, MeshEntry> m_clippedFills;
	std::unordered_map<uint64_t, MeshEntry> m_strokes;
	std::unordered_map<uint64_t, ContoursEntry> m_dashes;
};

} // namespace pathEdit
} // namespace rigkit
