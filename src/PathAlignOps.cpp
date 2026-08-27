#include "PathAlignOps.h"

#include "PathBounds.h"
#include "PathEditOps.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace rigkit {
namespace pathEdit {
namespace {

struct Item {
	int layerIndex = -1;
	int pathIndex = -1;
	ecs::CPaths* bag = nullptr;
	plot::PathBounds b{};
};

bool collectBag(ecs::CPaths& bag, const std::vector<int>& indices, float tol,
				std::vector<Item>& out) {
	out.clear();
	for (int idx : indices) {
		if (idx < 0 || idx >= static_cast<int>(bag.paths.size())) {
			return false;
		}
		Item it;
		it.pathIndex = idx;
		it.bag = &bag;
		it.b = plot::boundsOfPath(bag.paths[static_cast<size_t>(idx)], tol);
		if (it.b.empty) {
			return false;
		}
		out.push_back(it);
	}
	return !out.empty();
}

bool collectRefs(MEcs& ecs, const std::vector<entt::entity>& layers,
				 const std::vector<ecs::PathSelRef>& refs, float tol, std::vector<Item>& out) {
	out.clear();
	for (const auto& r : refs) {
		if (!r.valid() || r.layerIndex < 0 || r.layerIndex >= static_cast<int>(layers.size())) {
			return false;
		}
		const entt::entity e = layers[static_cast<size_t>(r.layerIndex)];
		if (!ecs.hasComponent<ecs::CPaths>(e)) {
			return false;
		}
		auto& bag = ecs.getComponent<ecs::CPaths>(e);
		if (r.pathIndex < 0 || r.pathIndex >= static_cast<int>(bag.paths.size())) {
			return false;
		}
		Item it;
		it.layerIndex = r.layerIndex;
		it.pathIndex = r.pathIndex;
		it.bag = &bag;
		it.b = plot::boundsOfPath(bag.paths[static_cast<size_t>(r.pathIndex)], tol);
		if (it.b.empty) {
			return false;
		}
		out.push_back(it);
	}
	return !out.empty();
}

bool runAlign(std::vector<Item>& items, PathAlignOp op, const AlignFrame& frame) {
	bool moved = false;
	auto translate = [&](Item& it, float dx, float dy) {
		if (!it.bag || (std::abs(dx) < 1e-6f && std::abs(dy) < 1e-6f)) {
			return;
		}
		if (translatePath(*it.bag, it.pathIndex, {dx, dy})) {
			moved = true;
			it.b.minX += dx;
			it.b.maxX += dx;
			it.b.minY += dy;
			it.b.maxY += dy;
		}
	};

	switch (op) {
	case PathAlignOp::Left:
		for (auto& it : items) {
			translate(it, frame.minX - it.b.minX, 0.f);
		}
		break;
	case PathAlignOp::Right:
		for (auto& it : items) {
			translate(it, frame.maxX - it.b.maxX, 0.f);
		}
		break;
	case PathAlignOp::Top:
		for (auto& it : items) {
			translate(it, 0.f, frame.minY - it.b.minY);
		}
		break;
	case PathAlignOp::Bottom:
		for (auto& it : items) {
			translate(it, 0.f, frame.maxY - it.b.maxY);
		}
		break;
	case PathAlignOp::HCenter: {
		const float cx = 0.5f * (frame.minX + frame.maxX);
		for (auto& it : items) {
			translate(it, cx - 0.5f * (it.b.minX + it.b.maxX), 0.f);
		}
		break;
	}
	case PathAlignOp::VCenter: {
		const float cy = 0.5f * (frame.minY + frame.maxY);
		for (auto& it : items) {
			translate(it, 0.f, cy - 0.5f * (it.b.minY + it.b.maxY));
		}
		break;
	}
	case PathAlignOp::DistributeH: {
		if (items.size() < 3) {
			return false;
		}
		std::sort(items.begin(), items.end(),
				  [](const Item& a, const Item& b) { return a.b.minX < b.b.minX; });
		// Span is the align frame (selection union or artboard).
		const float left = frame.minX;
		const float right = frame.maxX;
		float totalW = 0.f;
		for (const auto& it : items) {
			totalW += it.b.maxX - it.b.minX;
		}
		const float gap = (right - left - totalW) / static_cast<float>(items.size() - 1);
		float cursor = left;
		for (auto& it : items) {
			const float w = it.b.maxX - it.b.minX;
			translate(it, cursor - it.b.minX, 0.f);
			cursor += w + gap;
		}
		break;
	}
	case PathAlignOp::DistributeV: {
		if (items.size() < 3) {
			return false;
		}
		std::sort(items.begin(), items.end(),
				  [](const Item& a, const Item& b) { return a.b.minY < b.b.minY; });
		const float top = frame.minY;
		const float bottom = frame.maxY;
		float totalH = 0.f;
		for (const auto& it : items) {
			totalH += it.b.maxY - it.b.minY;
		}
		const float gap = (bottom - top - totalH) / static_cast<float>(items.size() - 1);
		float cursor = top;
		for (auto& it : items) {
			const float h = it.b.maxY - it.b.minY;
			translate(it, 0.f, cursor - it.b.minY);
			cursor += h + gap;
		}
		break;
	}
	}
	return moved;
}

} // namespace

bool applyPathAlign(ecs::CPaths& bag, const std::vector<int>& indices, PathAlignOp op,
					const AlignFrame& frame, float flattenTolMm) {
	std::vector<Item> items;
	if (!collectBag(bag, indices, flattenTolMm, items)) {
		return false;
	}
	return runAlign(items, op, frame);
}

bool applyPathAlignRefs(MEcs& ecs, const std::vector<entt::entity>& layers,
						const std::vector<ecs::PathSelRef>& refs, PathAlignOp op,
						const AlignFrame& frame, float flattenTolMm) {
	std::vector<Item> items;
	if (!collectRefs(ecs, layers, refs, flattenTolMm, items)) {
		return false;
	}
	return runAlign(items, op, frame);
}

} // namespace pathEdit
} // namespace rigkit
