#include "CPaths.h"
#include "PathFillRegions.h"
#include "TextOutlineOps.h"

#include <cstdio>

#ifndef RIGKIT_TEXT_SMOKE_FONT
#define RIGKIT_TEXT_SMOKE_FONT ""
#endif

int main() {
	const char* font = RIGKIT_TEXT_SMOKE_FONT;
	if (!font || !*font) {
		std::printf("text_outline_smoke FAIL no font path\n");
		return 1;
	}

	rigkit::ecs::CPaths bag;
	const int n = rigkit::pathEdit::makeTextOutlines(font, 24.f, "Ag", {0.f, 40.f}, bag);
	// One compound path per glyph - "Ag" = 2 paths (not one path per contour).
	if (n != 2 || bag.paths.size() != 2) {
		std::printf("text_outline_smoke FAIL outlines n=%d paths=%zu (want 2 glyphs) font=%s\n", n,
					bag.paths.size(), font);
		return 1;
	}

	int filled = 0;
	size_t cmds = 0;
	int multiMove = 0;
	for (size_t i = 0; i < bag.paths.size(); ++i) {
		cmds += bag.paths[i].commands.size();
		if (bag.isFilled(i)) {
			++filled;
		}
		int moves = 0;
		for (const auto& c : bag.paths[i].commands) {
			if (c.type == rigkit::ecs::CPath::Cmd::MoveTo) {
				++moves;
			}
		}
		if (moves >= 2) {
			++multiMove;
		}
	}
	if (filled != 2 || cmds < 8) {
		std::printf("text_outline_smoke FAIL filled=%d cmds=%zu\n", filled, cmds);
		return 1;
	}
	// A and/or g should carry a counter as a second MoveTo subpath.
	if (multiMove < 1) {
		std::printf("text_outline_smoke FAIL no compound glyph (counters missing)\n");
		return 1;
	}

	// Explicit winding: outer CCW square, hole CW - NonZero must leave the hole empty.
	{
		using Cmd = rigkit::ecs::CPath::Cmd;
		rigkit::ecs::CPath donut;
		donut.commands.push_back({Cmd::MoveTo, {0.f, 0.f}, {}, {}});
		donut.commands.push_back({Cmd::LineTo, {40.f, 0.f}, {}, {}});
		donut.commands.push_back({Cmd::LineTo, {40.f, 40.f}, {}, {}});
		donut.commands.push_back({Cmd::LineTo, {0.f, 40.f}, {}, {}});
		donut.commands.push_back({Cmd::Close, {}, {}, {}});
		donut.commands.push_back({Cmd::MoveTo, {10.f, 10.f}, {}, {}});
		donut.commands.push_back({Cmd::LineTo, {10.f, 30.f}, {}, {}});
		donut.commands.push_back({Cmd::LineTo, {30.f, 30.f}, {}, {}});
		donut.commands.push_back({Cmd::LineTo, {30.f, 10.f}, {}, {}});
		donut.commands.push_back({Cmd::Close, {}, {}, {}});
		const auto regs =
			rigkit::pathEdit::fillRegions(donut, 0.5f, rigkit::pathEdit::PathFillRule::NonZero);
		if (regs.size() != 1) {
			std::printf("text_outline_smoke FAIL donut NonZero regions=%zu (want 1 outer)\n",
						regs.size());
			return 1;
		}

		// The paint mesh must keep the counter open: no triangle may cover the
		// hole center, while a point on the rim must be covered.
		const auto mesh =
			rigkit::pathEdit::fillMesh(donut, 0.5f, rigkit::pathEdit::PathFillRule::NonZero);
		if (mesh.empty()) {
			std::printf("text_outline_smoke FAIL donut fillMesh empty\n");
			return 1;
		}
		auto covered = [&mesh](glm::vec2 pt) {
			for (size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
				const glm::vec2 a = mesh.vertices[mesh.indices[t]];
				const glm::vec2 b = mesh.vertices[mesh.indices[t + 1]];
				const glm::vec2 c = mesh.vertices[mesh.indices[t + 2]];
				const float d1 = (pt.x - b.x) * (a.y - b.y) - (a.x - b.x) * (pt.y - b.y);
				const float d2 = (pt.x - c.x) * (b.y - c.y) - (b.x - c.x) * (pt.y - c.y);
				const float d3 = (pt.x - a.x) * (c.y - a.y) - (c.x - a.x) * (pt.y - a.y);
				const bool hasNeg = (d1 < 0) || (d2 < 0) || (d3 < 0);
				const bool hasPos = (d1 > 0) || (d2 > 0) || (d3 > 0);
				if (!(hasNeg && hasPos)) {
					return true;
				}
			}
			return false;
		};
		if (covered({20.f, 20.f})) {
			std::printf("text_outline_smoke FAIL donut hole center is painted (counter filled)\n");
			return 1;
		}
		if (!covered({5.f, 20.f})) {
			std::printf("text_outline_smoke FAIL donut rim not painted\n");
			return 1;
		}
	}

	// EvenOdd: both rings wound the same way - NonZero fills solid, EvenOdd
	// must still open the hole (this is what fill-rule="evenodd" relies on).
	{
		using Cmd = rigkit::ecs::CPath::Cmd;
		rigkit::ecs::CPath donut;
		donut.commands.push_back({Cmd::MoveTo, {0.f, 0.f}, {}, {}});
		donut.commands.push_back({Cmd::LineTo, {40.f, 0.f}, {}, {}});
		donut.commands.push_back({Cmd::LineTo, {40.f, 40.f}, {}, {}});
		donut.commands.push_back({Cmd::LineTo, {0.f, 40.f}, {}, {}});
		donut.commands.push_back({Cmd::Close, {}, {}, {}});
		donut.commands.push_back({Cmd::MoveTo, {10.f, 10.f}, {}, {}});
		donut.commands.push_back({Cmd::LineTo, {30.f, 10.f}, {}, {}});
		donut.commands.push_back({Cmd::LineTo, {30.f, 30.f}, {}, {}});
		donut.commands.push_back({Cmd::LineTo, {10.f, 30.f}, {}, {}});
		donut.commands.push_back({Cmd::Close, {}, {}, {}});
		const auto mesh =
			rigkit::pathEdit::fillMesh(donut, 0.5f, rigkit::pathEdit::PathFillRule::EvenOdd);
		if (mesh.empty()) {
			std::printf("text_outline_smoke FAIL evenodd fillMesh empty\n");
			return 1;
		}
		auto covered = [&mesh](glm::vec2 pt) {
			for (size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
				const glm::vec2 a = mesh.vertices[mesh.indices[t]];
				const glm::vec2 b = mesh.vertices[mesh.indices[t + 1]];
				const glm::vec2 c = mesh.vertices[mesh.indices[t + 2]];
				const float d1 = (pt.x - b.x) * (a.y - b.y) - (a.x - b.x) * (pt.y - b.y);
				const float d2 = (pt.x - c.x) * (b.y - c.y) - (b.x - c.x) * (pt.y - c.y);
				const float d3 = (pt.x - a.x) * (c.y - a.y) - (c.x - a.x) * (pt.y - a.y);
				const bool hasNeg = (d1 < 0) || (d2 < 0) || (d3 < 0);
				const bool hasPos = (d1 > 0) || (d2 > 0) || (d3 > 0);
				if (!(hasNeg && hasPos)) {
					return true;
				}
			}
			return false;
		};
		if (covered({20.f, 20.f})) {
			std::printf("text_outline_smoke FAIL evenodd hole center painted\n");
			return 1;
		}
		if (!covered({5.f, 20.f})) {
			std::printf("text_outline_smoke FAIL evenodd rim not painted\n");
			return 1;
		}
	}

	rigkit::ecs::TextItem item;
	item.text = "Ag";
	item.sizeMm = 24.f;
	item.baselineMm = {10.f, 50.f};
	const auto bounds = rigkit::pathEdit::measureText(font, item);
	if (bounds.empty || bounds.maxX <= bounds.minX) {
		std::printf("text_outline_smoke FAIL measureText\n");
		return 1;
	}

	std::printf("text_outline_smoke OK paths=%zu filled=%d multiMove=%d cmds=%zu\n",
				bag.paths.size(), filled, multiMove, cmds);
	return 0;
}
