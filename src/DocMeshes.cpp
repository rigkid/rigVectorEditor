#include "DocMeshes.h"

#include "CPaintLibrary.h"
#include "CPaths.h"
#include "PathFillRegions.h"
#include "PathFlatten.h"
#include "rig/create.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

namespace rigkit {
namespace pathEdit {
namespace {

/// Flatten tolerance in document units - curve facets stay under a pixel at
/// typical fit scales.
constexpr float kFlattenTol = 0.08f;
/// Boundary fringe width in output pixels - hides raw triangle edges the same
/// way the editor artboard does.
constexpr float kFringeWidth = 1.2f;

/// Gradients resolve to an average solid - preview fidelity, not paint fidelity.
glm::vec4 samplePaint(const ecs::CPaintLibrary& lib, int32_t idx, const glm::vec4& solid) {
	if (idx < 0 || idx >= static_cast<int32_t>(lib.gradients.size())) {
		return solid;
	}
	const auto& stops = lib.gradients[static_cast<size_t>(idx)].stops;
	if (stops.empty()) {
		return solid;
	}
	if (stops.size() == 1) {
		return stops.front().rgba;
	}
	return 0.5f * (stops.front().rgba + stops.back().rgba);
}

glm::vec4 fillColor(const ecs::CPaths& bag, size_t i, const ecs::CPaintLibrary& paints,
					const glm::vec4& layerColor) {
	const glm::vec4 solid = i < bag.pathColors.size() ? bag.pathColors[i] : layerColor;
	return samplePaint(paints, bag.fillPaint(i), solid);
}

glm::vec4 strokeColor(const ecs::CPaths& bag, size_t i, const ecs::CPaintLibrary& paints) {
	const glm::vec4 solid =
		i < bag.pathStrokeColors.size() ? bag.pathStrokeColors[i] : glm::vec4{0.f, 0.f, 0.f, 1.f};
	return samplePaint(paints, bag.strokePaint(i), solid);
}

bool firstLast(const ecs::CPath& path, glm::vec2& first, glm::vec2& last) {
	bool any = false;
	for (const auto& cmd : path.commands) {
		if (cmd.type == ecs::CPath::Cmd::Close) {
			continue;
		}
		if (!any) {
			first = cmd.p;
			any = true;
		}
		last = cmd.p;
	}
	return any;
}

bool isClosed(const ecs::CPath& path) {
	for (const auto& cmd : path.commands) {
		if (cmd.type == ecs::CPath::Cmd::Close) {
			return true;
		}
	}
	return false;
}

/// Open fills whose endpoints nearly touch are treated as closed; truly open
/// ones are skipped so they do not become bbox slabs.
bool fillable(const ecs::CPath& path, float flattenTol) {
	glm::vec2 first, last;
	if (!firstLast(path, first, last)) {
		return false;
	}
	if (isClosed(path)) {
		return true;
	}
	float minX = first.x, maxX = first.x, minY = first.y, maxY = first.y;
	for (const auto& cmd : path.commands) {
		if (cmd.type == ecs::CPath::Cmd::Close) {
			continue;
		}
		minX = std::min(minX, cmd.p.x);
		maxX = std::max(maxX, cmd.p.x);
		minY = std::min(minY, cmd.p.y);
		maxY = std::max(maxY, cmd.p.y);
	}
	const float span = std::max(maxX - minX, maxY - minY);
	const float gap = glm::length(last - first);
	return gap <= std::max(flattenTol * 4.f, 0.04f * std::max(span, 1.f));
}

ecs::CPath withClose(const ecs::CPath& path) {
	if (isClosed(path)) {
		return path;
	}
	auto out = path;
	out.commands.push_back({ecs::CPath::Cmd::Close, {}, {}, {}});
	return out;
}

void parentIfMade(MEcs& reg, entt::entity child, entt::entity root) {
	if (child != entt::null) {
		rig::parentTo(reg, child, root);
	}
}

/// Fill triangles straight into a CMesh - no rig::makeMesh, because its
/// meshFinishFaces pass welds coplanar triangles into one n-gon face and
/// re-fans it, which floods the counters (holes) of compound paths. The
/// earcut output must stay exactly as authored.
entt::entity makeFillMesh(MEcs& reg, std::vector<glm::vec3> positions,
						  std::vector<uint32_t> indices, const glm::vec4& col,
						  const std::string& name) {
	auto e = reg.createEntity(name);
	reg.addComponent<ecs::CTransform>(e, ecs::CTransform{});
	ecs::CMesh mesh;
	mesh.mode = ecs::CMesh::Mode::Triangles;
	mesh.positions = std::move(positions);
	mesh.indices = std::move(indices);
	reg.addComponent<ecs::CMesh>(e, std::move(mesh));
	reg.addComponent<ecs::CDrawStyle>(e, rig::fill(col.r, col.g, col.b, col.a));
	return e;
}

/// Segment-pair line mesh, or entt::null when there is nothing to draw.
entt::entity makeLines(MEcs& reg, std::vector<glm::vec3> segments, const glm::vec4& col,
					   float width, const std::string& name) {
	if (segments.size() < 2) {
		return entt::null;
	}
	return rig::makeMesh(reg, std::move(segments), {}, ecs::CMesh::Mode::Lines,
						 rig::stroke(col.r, col.g, col.b, col.a, width), name);
}

} // namespace

entt::entity makeDocMeshes(MEcs& reg, const plot::ParsedPathDoc& doc, float scale,
						   const std::string& name) {
	auto root = rig::makeGroup(reg, {0.f, 0.f, 0.f}, name);

	// The CMesh present view walks entities in reverse creation order, so
	// create back to front: last document path first, and per path stroke,
	// fringe, fill. On screen that paints fill, then fringe, then stroke per
	// path, front paths over back ones - document paint order.
	for (size_t li = doc.layers.size(); li-- > 0;) {
		const auto& layer = doc.layers[li];
		const auto& bag = layer.paths;
		for (size_t i = bag.paths.size(); i-- > 0;) {
			const auto& path = bag.paths[i];

			if (bag.isStroked(i)) {
				const glm::vec4 col = strokeColor(bag, i, doc.paints);
				if (col.a > 1e-3f) {
					const float width = std::max(1.f, bag.strokeWidth(i) * scale);
					std::vector<glm::vec3> segments;
					for (const auto& poly : plot::flattenPathContours(path, kFlattenTol)) {
						for (size_t p = 1; p < poly.size(); ++p) {
							segments.emplace_back(poly[p - 1].x * scale, poly[p - 1].y * scale,
												  0.f);
							segments.emplace_back(poly[p].x * scale, poly[p].y * scale, 0.f);
						}
					}
					parentIfMade(reg,
								 makeLines(reg, std::move(segments), col, width, name + "-stroke"),
								 root);
				}
			}

			if (bag.isFilled(i) && fillable(path, kFlattenTol)) {
				const glm::vec4 col = fillColor(bag, i, doc.paints, layer.layerColor);
				if (col.a > 1e-3f) {
					const auto rule =
						bag.isEvenOdd(i) ? PathFillRule::EvenOdd : PathFillRule::NonZero;
					const FillMesh mesh = fillMesh(withClose(path), kFlattenTol, rule);

					std::vector<glm::vec3> fringe;
					for (const auto& ring : mesh.rings) {
						for (size_t p = 0; p < ring.size(); ++p) {
							const auto& a = ring[p];
							const auto& b = ring[(p + 1) % ring.size()];
							fringe.emplace_back(a.x * scale, a.y * scale, 0.f);
							fringe.emplace_back(b.x * scale, b.y * scale, 0.f);
						}
					}
					parentIfMade(
						reg, makeLines(reg, std::move(fringe), col, kFringeWidth, name + "-fringe"),
						root);

					std::vector<uint32_t> indices;
					indices.reserve(mesh.indices.size());
					for (size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
						const auto ia = mesh.vertices[mesh.indices[t]];
						const auto ib = mesh.vertices[mesh.indices[t + 1]];
						const auto ic = mesh.vertices[mesh.indices[t + 2]];
						const float area2 =
							(ib.x - ia.x) * (ic.y - ia.y) - (ic.x - ia.x) * (ib.y - ia.y);
						// Earcut slivers are invisible; skipping them keeps the
						// vertex stream lean.
						if (std::fabs(area2) < 1e-5f) {
							continue;
						}
						indices.push_back(mesh.indices[t]);
						indices.push_back(mesh.indices[t + 1]);
						indices.push_back(mesh.indices[t + 2]);
					}
					if (!indices.empty()) {
						std::vector<glm::vec3> positions;
						positions.reserve(mesh.vertices.size());
						for (const auto& v : mesh.vertices) {
							positions.emplace_back(v.x * scale, v.y * scale, 0.f);
						}
						parentIfMade(reg,
									 makeFillMesh(reg, std::move(positions), std::move(indices),
												  col, name + "-fill"),
									 root);
					}
				}
			}
		}
	}
	return root;
}

} // namespace pathEdit
} // namespace rigkit
