#pragma once

#include <string>

#include "ParsedPathDoc.h"
#include "ecs/MEcs.h"

namespace rigkit {
namespace pathEdit {

/**
 * @brief Bake a vector doc into presentable mesh entities.
 * @details One root group with one child per drawable piece, all plain
 * `CTransform` + `CMesh` + `CDrawStyle` — the normal rigSystems present path
 * draws them; this pack adds no system. Per path, in document paint order:
 * the filled interior (earcut triangles via fillMesh), a thin boundary fringe
 * that hides raw triangle edges, then flattened stroke segments.
 * Gradient paints resolve to an average solid — good enough for preview;
 * true gradient fills stay with the editor packs.
 * @param scale Document-unit multiplier baked into positions and stroke
 * widths. Compute it from the doc bounds and your target size, then place the
 * result by writing the root's `CTransform`.
 * @return Root group entity; children carry `CRelationship` to it.
 */
entt::entity makeDocMeshes(MEcs& ecs, const plot::ParsedPathDoc& doc, float scale = 1.f,
						   const std::string& name = "doc");

} // namespace pathEdit
} // namespace rigkit
