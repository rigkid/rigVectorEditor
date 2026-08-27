#include "CPaths.h"
#include "PathEditOps.h"

#include <cmath>
#include <cstdio>

int main() {
	using Cmd = rigkit::ecs::CPath::Cmd;
	rigkit::ecs::CPaths bag;
	rigkit::ecs::CPath path;
	path.commands.push_back({Cmd::MoveTo, {0.f, 0.f}, {}, {}});
	path.commands.push_back({Cmd::LineTo, {30.f, 0.f}, {}, {}});
	path.commands.push_back(
		{Cmd::CubicTo, {60.f, 20.f}, {40.f, 0.f}, {50.f, 20.f}});
	bag.paths.push_back(std::move(path));

	int pi = -1;
	int ci = -1;
	rigkit::ecs::PathEditPart part = rigkit::ecs::PathEditPart::None;
	if (!rigkit::pathEdit::pickHit(bag, {50.f, 20.f}, 2.f, pi, ci, part) ||
		part != rigkit::ecs::PathEditPart::Control2) {
		std::printf("bezier_edit_smoke FAIL pickHit control2\n");
		return 1;
	}

	if (!rigkit::pathEdit::moveHit(bag, pi, ci, part, {0.f, 5.f}, false)) {
		std::printf("bezier_edit_smoke FAIL moveHit\n");
		return 1;
	}
	if (bag.paths[0].commands[2].c2.y < 24.9f) {
		std::printf("bezier_edit_smoke FAIL control moved\n");
		return 1;
	}

	if (!rigkit::pathEdit::setEndpointSmooth(bag, 0, 1)) {
		std::printf("bezier_edit_smoke FAIL smooth\n");
		return 1;
	}
	if (bag.paths[0].commands[1].type != Cmd::CubicTo) {
		std::printf("bezier_edit_smoke FAIL line->cubic\n");
		return 1;
	}

	if (!rigkit::pathEdit::setEndpointCorner(bag, 0, 1)) {
		std::printf("bezier_edit_smoke FAIL corner\n");
		return 1;
	}
	if (bag.paths[0].commands[1].type != Cmd::LineTo) {
		std::printf("bezier_edit_smoke FAIL cubic->line\n");
		return 1;
	}

	const int inserted = rigkit::pathEdit::insertOnSegment(bag, 0, 1, 0.5f);
	if (inserted < 0 || bag.paths[0].commands.size() != 4) {
		std::printf("bezier_edit_smoke FAIL insert size=%zu\n",
					bag.paths[0].commands.size());
		return 1;
	}

	if (!rigkit::pathEdit::deleteCommand(bag, 0, inserted)) {
		std::printf("bezier_edit_smoke FAIL delete\n");
		return 1;
	}
	if (bag.paths[0].commands.size() != 3) {
		std::printf("bezier_edit_smoke FAIL after delete size=%zu\n",
					bag.paths[0].commands.size());
		return 1;
	}

	const int drawn = rigkit::pathEdit::beginPath(bag, {0.f, 40.f});
	if (drawn < 0 || !rigkit::pathEdit::appendLineTo(bag, drawn, {20.f, 40.f}) ||
		!rigkit::pathEdit::appendLineTo(bag, drawn, {20.f, 60.f}) ||
		!rigkit::pathEdit::closePath(bag, drawn)) {
		std::printf("bezier_edit_smoke FAIL pen draw\n");
		return 1;
	}
	if (bag.paths[static_cast<size_t>(drawn)].commands.back().type != Cmd::Close) {
		std::printf("bezier_edit_smoke FAIL close\n");
		return 1;
	}

	rigkit::ecs::CPaintLibrary lib;
	const int g = rigkit::pathEdit::addLinearGradient(lib, "G", {1, 0, 0, 1}, {0, 0, 1, 1}, 90.f);
	if (g != 0 ||
		!rigkit::pathEdit::setPathFillColor(bag, drawn, {0.2f, 0.8f, 0.3f, 1.f}) ||
		!rigkit::pathEdit::setPathFillPaint(bag, drawn, g) ||
		bag.fillPaint(static_cast<size_t>(drawn)) != g) {
		std::printf("bezier_edit_smoke FAIL paint assign\n");
		return 1;
	}

	// scalePath about origin: unit square to 2x in X about (0,0)
	{
		rigkit::ecs::CPaths scaleBag;
		rigkit::ecs::CPath sq;
		sq.commands.push_back({Cmd::MoveTo, {0.f, 0.f}, {}, {}});
		sq.commands.push_back({Cmd::LineTo, {10.f, 0.f}, {}, {}});
		sq.commands.push_back({Cmd::LineTo, {10.f, 10.f}, {}, {}});
		sq.commands.push_back({Cmd::LineTo, {0.f, 10.f}, {}, {}});
		sq.commands.push_back({Cmd::Close, {}, {}, {}});
		scaleBag.paths.push_back(std::move(sq));
		if (!rigkit::pathEdit::scalePath(scaleBag, 0, {0.f, 0.f}, 2.f, 1.f)) {
			std::printf("bezier_edit_smoke FAIL scalePath\n");
			return 1;
		}
		if (std::abs(scaleBag.paths[0].commands[1].p.x - 20.f) > 1e-3f ||
			std::abs(scaleBag.paths[0].commands[2].p.y - 10.f) > 1e-3f) {
			std::printf("bezier_edit_smoke FAIL scalePath verts\n");
			return 1;
		}
	}

	// rotatePath 90° CCW about origin: (10,0) to (0,10)
	{
		rigkit::ecs::CPaths rotBag;
		rigkit::ecs::CPath line;
		line.commands.push_back({Cmd::MoveTo, {0.f, 0.f}, {}, {}});
		line.commands.push_back({Cmd::LineTo, {10.f, 0.f}, {}, {}});
		line.commands.push_back(
			{Cmd::CubicTo, {20.f, 0.f}, {12.f, 0.f}, {18.f, 0.f}});
		rotBag.paths.push_back(std::move(line));
		constexpr float kHalfPi = 1.57079632679f;
		if (!rigkit::pathEdit::rotatePath(rotBag, 0, {0.f, 0.f}, kHalfPi)) {
			std::printf("bezier_edit_smoke FAIL rotatePath\n");
			return 1;
		}
		const auto& cmds = rotBag.paths[0].commands;
		if (std::abs(cmds[1].p.x) > 1e-3f || std::abs(cmds[1].p.y - 10.f) > 1e-3f ||
			std::abs(cmds[2].c1.x) > 1e-3f || std::abs(cmds[2].c1.y - 12.f) > 1e-3f ||
			std::abs(cmds[2].p.x) > 1e-3f || std::abs(cmds[2].p.y - 20.f) > 1e-3f) {
			std::printf("bezier_edit_smoke FAIL rotatePath verts\n");
			return 1;
		}
	}

	std::printf("bezier_edit_smoke OK cmds=%zu paths=%zu paints=%zu\n",
				bag.paths[0].commands.size(), bag.paths.size(), lib.gradients.size());
	return 0;
}
