#include "CPaths.h"
#include "PathEditOps.h"
#include "PathEllipticArc.h"
#include "PathFillRegions.h"
#include "PathFitOps.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

int main() {
	using Cmd = rigkit::ecs::CPath::Cmd;
	rigkit::ecs::CPaths bag;
	rigkit::ecs::CPath path;
	path.commands.push_back({Cmd::MoveTo, {0.f, 0.f}, {}, {}});
	path.commands.push_back({Cmd::LineTo, {30.f, 0.f}, {}, {}});
	path.commands.push_back({Cmd::CubicTo, {60.f, 20.f}, {40.f, 0.f}, {50.f, 20.f}});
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

	// c1 belongs to the previous anchor, not to c2's anchor: on an open end
	// a mirrored c2 drag has no partner and must leave c1 untouched.
	if (!rigkit::pathEdit::moveHit(bag, pi, ci, part, {0.f, 5.f}, true)) {
		std::printf("bezier_edit_smoke FAIL moveHit mirror\n");
		return 1;
	}
	if (std::abs(bag.paths[0].commands[2].c1.x - 40.f) > 1e-3f ||
		std::abs(bag.paths[0].commands[2].c1.y) > 1e-3f) {
		std::printf("bezier_edit_smoke FAIL mirror touched previous-anchor handle\n");
		return 1;
	}

	// Smooth / corner act on the ANCHOR: this segment's c2 and the next
	// segment's c1. The next segment's c2 belongs to the next anchor and must
	// never move (the double-click bug).
	const glm::vec2 nextAnchorHandle = bag.paths[0].commands[2].c2;
	if (!rigkit::pathEdit::setEndpointSmooth(bag, 0, 1)) {
		std::printf("bezier_edit_smoke FAIL smooth\n");
		return 1;
	}
	if (bag.paths[0].commands[1].type != Cmd::CubicTo) {
		std::printf("bezier_edit_smoke FAIL line->cubic\n");
		return 1;
	}
	{
		// Handles collinear through the anchor (30,0).
		const auto& in = bag.paths[0].commands[1];
		const auto& out = bag.paths[0].commands[2];
		const glm::vec2 vIn = in.p - in.c2;
		const glm::vec2 vOut = out.c1 - in.p;
		const float cross = vIn.x * vOut.y - vIn.y * vOut.x;
		if (std::abs(cross) > 1e-3f || glm::length(vIn) < 1e-3f || glm::length(vOut) < 1e-3f) {
			std::printf("bezier_edit_smoke FAIL smooth collinear cross=%f\n", cross);
			return 1;
		}
		if (glm::length(out.c2 - nextAnchorHandle) > 1e-6f) {
			std::printf("bezier_edit_smoke FAIL smooth touched next anchor handle\n");
			return 1;
		}
	}

	if (!rigkit::pathEdit::setEndpointCorner(bag, 0, 1)) {
		std::printf("bezier_edit_smoke FAIL corner\n");
		return 1;
	}
	{
		const auto& in = bag.paths[0].commands[1];
		const auto& out = bag.paths[0].commands[2];
		if (glm::length(in.c2 - in.p) > 1e-6f || glm::length(out.c1 - in.p) > 1e-6f) {
			std::printf("bezier_edit_smoke FAIL corner retract\n");
			return 1;
		}
		if (glm::length(out.c2 - nextAnchorHandle) > 1e-6f) {
			std::printf("bezier_edit_smoke FAIL corner touched next anchor handle\n");
			return 1;
		}
	}

	const int inserted = rigkit::pathEdit::insertOnSegment(bag, 0, 1, 0.5f);
	if (inserted < 0 || bag.paths[0].commands.size() != 4) {
		std::printf("bezier_edit_smoke FAIL insert size=%zu\n", bag.paths[0].commands.size());
		return 1;
	}

	if (!rigkit::pathEdit::deleteCommand(bag, 0, inserted)) {
		std::printf("bezier_edit_smoke FAIL delete\n");
		return 1;
	}
	if (bag.paths[0].commands.size() != 3) {
		std::printf("bezier_edit_smoke FAIL after delete size=%zu\n", bag.paths[0].commands.size());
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
	if (g != 0 || !rigkit::pathEdit::setPathFillColor(bag, drawn, {0.2f, 0.8f, 0.3f, 1.f}) ||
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
		line.commands.push_back({Cmd::CubicTo, {20.f, 0.f}, {12.f, 0.f}, {18.f, 0.f}});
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

	// Smooth mirror pairs handles across the shared anchor of two segments,
	// wrapping across Close on closed contours. The partner rotates to stay
	// collinear but keeps its own length (Illustrator smooth drag).
	{
		rigkit::ecs::CPaths ring;
		rigkit::ecs::CPath loop;
		loop.commands.push_back({Cmd::MoveTo, {0.f, 0.f}, {}, {}});
		loop.commands.push_back({Cmd::CubicTo, {30.f, 0.f}, {0.f, -10.f}, {30.f, -10.f}});
		loop.commands.push_back({Cmd::CubicTo, {0.f, 0.f}, {30.f, 10.f}, {0.f, 10.f}});
		loop.commands.push_back({Cmd::Close, {}, {}, {}});
		ring.paths.push_back(std::move(loop));

		// Drag incoming handle (c2) at anchor (30,0) to (40,0): next segment's
		// c1 (length 10) rotates opposite to (20,0).
		if (!rigkit::pathEdit::moveHit(ring, 0, 1, rigkit::ecs::PathEditPart::Control2,
									   {10.f, 10.f}, true)) {
			std::printf("bezier_edit_smoke FAIL mirror c2\n");
			return 1;
		}
		const auto& c2Cmd = ring.paths[0].commands[2];
		if (std::abs(c2Cmd.c1.x - 20.f) > 1e-3f || std::abs(c2Cmd.c1.y) > 1e-3f) {
			std::printf("bezier_edit_smoke FAIL mirror c2 partner (%f,%f)\n", c2Cmd.c1.x,
						c2Cmd.c1.y);
			return 1;
		}

		// Drag outgoing handle (c1) at anchor (0,0) to (10,0): partner wraps
		// across Close to the last segment's c2 (length 10), landing at (-10,0).
		if (!rigkit::pathEdit::moveHit(ring, 0, 1, rigkit::ecs::PathEditPart::Control1,
									   {10.f, 10.f}, true)) {
			std::printf("bezier_edit_smoke FAIL mirror c1\n");
			return 1;
		}
		const auto& wrapCmd = ring.paths[0].commands[2];
		if (std::abs(wrapCmd.c2.x + 10.f) > 1e-3f || std::abs(wrapCmd.c2.y) > 1e-3f) {
			std::printf("bezier_edit_smoke FAIL mirror c1 wrap partner (%f,%f)\n", wrapCmd.c2.x,
						wrapCmd.c2.y);
			return 1;
		}
	}

	// Anchor drag carries the handles attached to that anchor: this segment's
	// c2 (incoming) and the next segment's c1 (outgoing) - never c.c1, which
	// hangs off the previous anchor.
	{
		rigkit::ecs::CPaths open;
		rigkit::ecs::CPath twoSeg;
		twoSeg.commands.push_back({Cmd::MoveTo, {0.f, 0.f}, {}, {}});
		twoSeg.commands.push_back({Cmd::CubicTo, {30.f, 10.f}, {10.f, 0.f}, {20.f, 10.f}});
		twoSeg.commands.push_back({Cmd::CubicTo, {60.f, 10.f}, {40.f, 20.f}, {50.f, 10.f}});
		open.paths.push_back(std::move(twoSeg));
		if (!rigkit::pathEdit::moveHit(open, 0, 1, rigkit::ecs::PathEditPart::Endpoint,
									   {0.f, 5.f})) {
			std::printf("bezier_edit_smoke FAIL anchor move\n");
			return 1;
		}
		const auto& seg1 = open.paths[0].commands[1];
		const auto& seg2 = open.paths[0].commands[2];
		if (std::abs(seg1.p.y - 15.f) > 1e-3f || std::abs(seg1.c2.y - 15.f) > 1e-3f ||
			std::abs(seg2.c1.y - 25.f) > 1e-3f) {
			std::printf("bezier_edit_smoke FAIL anchor handles (%f,%f,%f)\n", seg1.p.y, seg1.c2.y,
						seg2.c1.y);
			return 1;
		}
		if (std::abs(seg1.c1.y) > 1e-3f || std::abs(seg2.c2.y - 10.f) > 1e-3f) {
			std::printf("bezier_edit_smoke FAIL anchor moved foreign handle (%f,%f)\n", seg1.c1.y,
						seg2.c2.y);
			return 1;
		}
	}

	// Closed contour: the shared anchor is stored twice (MoveTo + last
	// endpoint). Dragging either twin moves both, plus both attached handles.
	{
		rigkit::ecs::CPaths ring2;
		rigkit::ecs::CPath loop2;
		loop2.commands.push_back({Cmd::MoveTo, {0.f, 0.f}, {}, {}});
		loop2.commands.push_back({Cmd::CubicTo, {30.f, 0.f}, {10.f, -10.f}, {20.f, -10.f}});
		loop2.commands.push_back({Cmd::CubicTo, {0.f, 0.f}, {20.f, 10.f}, {10.f, 10.f}});
		loop2.commands.push_back({Cmd::Close, {}, {}, {}});
		ring2.paths.push_back(std::move(loop2));

		// Drag the MoveTo twin.
		if (!rigkit::pathEdit::moveHit(ring2, 0, 0, rigkit::ecs::PathEditPart::Endpoint,
									   {5.f, 0.f})) {
			std::printf("bezier_edit_smoke FAIL closed anchor move (MoveTo)\n");
			return 1;
		}
		{
			const auto& m = ring2.paths[0].commands[0];
			const auto& first = ring2.paths[0].commands[1];
			const auto& last = ring2.paths[0].commands[2];
			if (std::abs(m.p.x - 5.f) > 1e-3f || std::abs(last.p.x - 5.f) > 1e-3f ||
				std::abs(first.c1.x - 15.f) > 1e-3f || std::abs(last.c2.x - 15.f) > 1e-3f) {
				std::printf("bezier_edit_smoke FAIL closed anchor twins (%f,%f,%f,%f)\n", m.p.x,
							last.p.x, first.c1.x, last.c2.x);
				return 1;
			}
			if (std::abs(first.c2.x - 20.f) > 1e-3f || std::abs(last.c1.x - 20.f) > 1e-3f) {
				std::printf("bezier_edit_smoke FAIL closed anchor foreign handle\n");
				return 1;
			}
		}

		// Drag the last-endpoint twin; the MoveTo must follow.
		if (!rigkit::pathEdit::moveHit(ring2, 0, 2, rigkit::ecs::PathEditPart::Endpoint,
									   {0.f, 7.f})) {
			std::printf("bezier_edit_smoke FAIL closed anchor move (last)\n");
			return 1;
		}
		{
			const auto& m = ring2.paths[0].commands[0];
			const auto& first = ring2.paths[0].commands[1];
			const auto& last = ring2.paths[0].commands[2];
			if (std::abs(m.p.y - 7.f) > 1e-3f || std::abs(last.p.y - 7.f) > 1e-3f ||
				std::abs(last.c2.y - 17.f) > 1e-3f || std::abs(first.c1.y + 3.f) > 1e-3f) {
				std::printf("bezier_edit_smoke FAIL closed anchor twins back (%f,%f,%f,%f)\n",
							m.p.y, last.p.y, last.c2.y, first.c1.y);
				return 1;
			}
		}
	}

	// Non-uniform scale of an ArcTo: the ellipse must follow the transform.
	// A circular semicircle scaled x2 in Y becomes a half-ellipse with the
	// major axis on Y (radii 20/10, x-rotation 90) - not a wide one on X.
	{
		rigkit::ecs::CPaths arcBag;
		rigkit::ecs::CPath half;
		half.commands.push_back({Cmd::MoveTo, {0.f, 0.f}, {}, {}});
		half.commands.push_back(rigkit::path::makeArcTo({20.f, 0.f}, 10.f, 10.f, 0.f, false, true));
		arcBag.paths.push_back(std::move(half));
		if (!rigkit::pathEdit::scalePath(arcBag, 0, {0.f, 0.f}, 1.f, 2.f)) {
			std::printf("bezier_edit_smoke FAIL arc scale\n");
			return 1;
		}
		const auto& a = arcBag.paths[0].commands[1];
		const float rMajor = std::max(a.radii.x, a.radii.y);
		const float rMinor = std::min(a.radii.x, a.radii.y);
		if (std::abs(rMajor - 20.f) > 1e-2f || std::abs(rMinor - 10.f) > 1e-2f) {
			std::printf("bezier_edit_smoke FAIL arc scale radii (%f,%f)\n", a.radii.x, a.radii.y);
			return 1;
		}
		// Major axis must lie on Y: flattened midpoint of the sweep sits at
		// (10, +-20), not (10, +-10).
		std::vector<glm::vec2> pts;
		rigkit::path::flatten(rigkit::path::fromCommand({0.f, 0.f}, a), 0.05f, pts);
		float maxAbsY = 0.f;
		for (const auto& p : pts) {
			maxAbsY = std::max(maxAbsY, std::abs(p.y));
		}
		if (std::abs(maxAbsY - 20.f) > 0.2f) {
			std::printf("bezier_edit_smoke FAIL arc scale orientation maxY=%f rot=%f\n", maxAbsY,
						a.xRotDeg);
			return 1;
		}
	}

	// Shift snap: a dragged handle locks to the nearest 45-degree ray from its
	// anchor, keeping its length.
	{
		rigkit::ecs::CPaths snapBag;
		rigkit::ecs::CPath seg;
		seg.commands.push_back({Cmd::MoveTo, {0.f, 0.f}, {}, {}});
		seg.commands.push_back({Cmd::CubicTo, {30.f, 0.f}, {10.f, 0.f}, {20.f, 10.f}});
		snapBag.paths.push_back(std::move(seg));
		if (!rigkit::pathEdit::moveHit(snapBag, 0, 1, rigkit::ecs::PathEditPart::Control2,
									   {0.f, -4.f}, false, true)) {
			std::printf("bezier_edit_smoke FAIL snap move\n");
			return 1;
		}
		// Pre-snap c2 = (20,6); v = c2 - p = (-10,6) at ~149deg snaps to 135deg
		// with length sqrt(136).
		const auto& c2s = snapBag.paths[0].commands[1].c2;
		if (std::abs(c2s.x - 21.75379f) > 1e-3f || std::abs(c2s.y - 8.24621f) > 1e-3f) {
			std::printf("bezier_edit_smoke FAIL snap 45 (%f,%f)\n", c2s.x, c2s.y);
			return 1;
		}
	}

	// strokeMesh: an open 10mm line at width 2 becomes a 10x2 band; a closed
	// square ring keeps a transparent middle (two boundary rings).
	{
		rigkit::ecs::CPath line;
		line.commands.push_back({Cmd::MoveTo, {0.f, 0.f}, {}, {}});
		line.commands.push_back({Cmd::LineTo, {10.f, 0.f}, {}, {}});
		const auto band = rigkit::pathEdit::strokeMesh(line, 2.f, 0.1f);
		if (band.empty()) {
			std::printf("bezier_edit_smoke FAIL strokeMesh open empty\n");
			return 1;
		}
		glm::vec2 mn{1e9f, 1e9f};
		glm::vec2 mx{-1e9f, -1e9f};
		for (const auto& v : band.vertices) {
			mn = glm::min(mn, v);
			mx = glm::max(mx, v);
		}
		if (std::abs(mn.x - 0.f) > 0.05f || std::abs(mx.x - 10.f) > 0.05f ||
			std::abs(mn.y + 1.f) > 0.05f || std::abs(mx.y - 1.f) > 0.05f) {
			std::printf("bezier_edit_smoke FAIL strokeMesh band bounds (%f,%f)-(%f,%f)\n", mn.x,
						mn.y, mx.x, mx.y);
			return 1;
		}

		rigkit::ecs::CPath square;
		square.commands.push_back({Cmd::MoveTo, {0.f, 0.f}, {}, {}});
		square.commands.push_back({Cmd::LineTo, {20.f, 0.f}, {}, {}});
		square.commands.push_back({Cmd::LineTo, {20.f, 20.f}, {}, {}});
		square.commands.push_back({Cmd::LineTo, {0.f, 20.f}, {}, {}});
		square.commands.push_back({Cmd::Close, {}, {}, {}});
		const auto ring = rigkit::pathEdit::strokeMesh(square, 2.f, 0.1f);
		if (ring.empty() || ring.rings.size() < 2) {
			std::printf("bezier_edit_smoke FAIL strokeMesh ring rings=%zu\n", ring.rings.size());
			return 1;
		}
	}

	// duplicatePath: copy keeps geometry and per-path style at a new index.
	{
		rigkit::ecs::CPaths dupBag;
		rigkit::ecs::CPath p0;
		p0.commands.push_back({Cmd::MoveTo, {0.f, 0.f}, {}, {}});
		p0.commands.push_back({Cmd::LineTo, {5.f, 5.f}, {}, {}});
		dupBag.paths.push_back(std::move(p0));
		rigkit::pathEdit::setPathFillColor(dupBag, 0, {1.f, 0.f, 0.f, 1.f});
		rigkit::pathEdit::setPathStrokeWidth(dupBag, 0, 3.f);
		const int neu = rigkit::pathEdit::duplicatePath(dupBag, 0);
		if (neu != 1 || dupBag.paths.size() != 2 ||
			dupBag.paths[1].commands.size() != dupBag.paths[0].commands.size() ||
			!dupBag.isFilled(1) || std::abs(dupBag.pathColors[1].r - 1.f) > 1e-6f ||
			std::abs(dupBag.strokeWidth(1, 0.f) - 3.f) > 1e-6f) {
			std::printf("bezier_edit_smoke FAIL duplicatePath\n");
			return 1;
		}
	}

	// pickHit includeStamps=false must skip stamp paths (edges and filled interiors).
	{
		rigkit::ecs::CPaths stampBag;
		rigkit::ecs::CPath die;
		die.commands.push_back({Cmd::MoveTo, {0.f, 0.f}, {}, {}});
		die.commands.push_back({Cmd::LineTo, {10.f, 0.f}, {}, {}});
		die.commands.push_back({Cmd::LineTo, {10.f, 10.f}, {}, {}});
		die.commands.push_back({Cmd::LineTo, {0.f, 10.f}, {}, {}});
		die.commands.push_back({Cmd::Close, {}, {}, {}});
		stampBag.paths.push_back(std::move(die));
		stampBag.pathFilled.push_back(1);
		stampBag.pathStampStep.push_back(0);

		int spi = -1;
		int sci = -1;
		rigkit::ecs::PathEditPart spart = rigkit::ecs::PathEditPart::None;
		if (rigkit::pathEdit::pickHit(stampBag, {5.f, 5.f}, 2.f, spi, sci, spart, false, false)) {
			std::printf("bezier_edit_smoke FAIL hidden stamp interior hit\n");
			return 1;
		}
		if (rigkit::pathEdit::pickHit(stampBag, {0.f, 0.f}, 2.f, spi, sci, spart, false, false)) {
			std::printf("bezier_edit_smoke FAIL hidden stamp vertex hit\n");
			return 1;
		}
		if (!rigkit::pathEdit::pickHit(stampBag, {5.f, 5.f}, 2.f, spi, sci, spart, false, true) ||
			spi != 0) {
			std::printf("bezier_edit_smoke FAIL visible stamp hit\n");
			return 1;
		}
	}

	// joinConnectedPaths + promote faceted circle (12 exploded LINE segments, mixed
	// order/direction).
	{
		rigkit::ecs::CPaths joinBag;
		constexpr int kSides = 12;
		constexpr float kR = 10.f;
		constexpr float kTwoPi = 6.28318530718f;
		for (int i = 0; i < kSides; ++i) {
			const float a0 = static_cast<float>(i) * kTwoPi / static_cast<float>(kSides);
			const float a1 = static_cast<float>(i + 1) * kTwoPi / static_cast<float>(kSides);
			const glm::vec2 p0{20.f + kR * std::cos(a0), 20.f + kR * std::sin(a0)};
			const glm::vec2 p1{20.f + kR * std::cos(a1), 20.f + kR * std::sin(a1)};
			rigkit::ecs::CPath seg;
			// Reverse odd segments so join must flip directions cleanly.
			if (i % 2 == 1) {
				seg.commands.push_back({Cmd::MoveTo, p1, {}, {}});
				seg.commands.push_back({Cmd::LineTo, p0, {}, {}});
			} else {
				seg.commands.push_back({Cmd::MoveTo, p0, {}, {}});
				seg.commands.push_back({Cmd::LineTo, p1, {}, {}});
			}
			joinBag.paths.push_back(std::move(seg));
		}
		const auto jres = rigkit::pathEdit::joinConnectedPaths(joinBag, {}, 0.02f);
		if (joinBag.paths.size() != 1 || jres.joinedCount != kSides - 1 || jres.closedCount != 1 ||
			jres.survivingIndices.size() != 1 || jres.survivingIndices[0] != 0) {
			std::printf("bezier_edit_smoke FAIL joinConnectedPaths paths=%zu joined=%d closed=%d\n",
						joinBag.paths.size(), jres.joinedCount, jres.closedCount);
			return 1;
		}
		rigkit::pathEdit::CurveFitOptions fitOpts;
		fitOpts.tolMm = 0.05f;
		fitOpts.preferArcs = true;
		const rigkit::ecs::CPath promoted =
			rigkit::pathEdit::fitPathToCurves(joinBag.paths[0], fitOpts);
		int arcCount = 0;
		for (const auto& c : promoted.commands) {
			if (c.type == Cmd::ArcTo) {
				++arcCount;
			}
		}
		if (arcCount != 2) {
			std::printf("bezier_edit_smoke FAIL promote circle arcs=%d cmds=%zu\n", arcCount,
						promoted.commands.size());
			return 1;
		}
	}

	{
		// StrokeStyle: butt vs square vs round caps, miter vs bevel/round joins, and dashContours.
		rigkit::ecs::CPath seg;
		seg.commands.push_back({Cmd::MoveTo, {0.f, 0.f}, {}, {}});
		seg.commands.push_back({Cmd::LineTo, {100.f, 0.f}, {}, {}});

		auto meshExtentX = [](const rigkit::pathEdit::FillMesh& m) {
			float mn = 1e9f;
			float mx = -1e9f;
			for (const auto& v : m.vertices) {
				if (v.x < mn)
					mn = v.x;
				if (v.x > mx)
					mx = v.x;
			}
			return mx - mn;
		};

		rigkit::pathEdit::StrokeStyle butt;
		butt.widthMm = 10.f;
		butt.cap = 0;
		const auto mButt = rigkit::pathEdit::strokeMesh(seg, butt, 0.25f);
		rigkit::pathEdit::StrokeStyle sq = butt;
		sq.cap = 1;
		const auto mSquare = rigkit::pathEdit::strokeMesh(seg, sq, 0.25f);
		rigkit::pathEdit::StrokeStyle rnd = butt;
		rnd.cap = 2;
		const auto mRound = rigkit::pathEdit::strokeMesh(seg, rnd, 0.25f);
		if (mButt.empty() || mSquare.empty() || mRound.empty() ||
			std::fabs(meshExtentX(mButt) - 100.f) > 0.5f ||
			std::fabs(meshExtentX(mSquare) - 110.f) > 0.5f ||
			std::fabs(meshExtentX(mRound) - 110.f) > 0.5f ||
			mRound.vertices.size() <= mSquare.vertices.size()) {
			std::printf("bezier_edit_smoke FAIL stroke caps butt=%.1f sq=%.1f rnd=%.1f\n",
						meshExtentX(mButt), meshExtentX(mSquare), meshExtentX(mRound));
			return 1;
		}

		// Dash splitting: 100mm line with [10, 10] -> 5 separate dashes.
		const auto dashed =
			rigkit::pathEdit::dashContours({{{0.f, 0.f}, {100.f, 0.f}}}, {10.f, 10.f}, 0.f);
		if (dashed.size() != 5) {
			std::printf("bezier_edit_smoke FAIL dashContours count=%zu\n", dashed.size());
			return 1;
		}
		rigkit::pathEdit::StrokeStyle dStyle = butt;
		dStyle.dash = {10.f, 10.f};
		const auto mDash = rigkit::pathEdit::strokeMesh(seg, dStyle, 0.25f);
		if (mDash.rings.size() != 5) {
			std::printf("bezier_edit_smoke FAIL dashed strokeMesh rings=%zu\n", mDash.rings.size());
			return 1;
		}

		// PathEditOps stroke setters & parallel erase alignment.
		rigkit::ecs::CPaths sBag;
		sBag.paths.push_back(seg);
		sBag.paths.push_back(seg);
		rigkit::pathEdit::setPathStrokeCap(sBag, 1, 2);
		rigkit::pathEdit::setPathStrokeJoin(sBag, 1, 1);
		rigkit::pathEdit::setPathMiterLimit(sBag, 1, 8.f);
		rigkit::pathEdit::setPathDash(sBag, 1, {6.f, 3.f}, 1.5f);
		rigkit::pathEdit::deletePath(sBag, 0);
		if (sBag.paths.size() != 1 || sBag.strokeCap(0) != 2 || sBag.strokeJoin(0) != 1 ||
			std::fabs(sBag.miterLimit(0) - 8.f) > 1e-4f || !sBag.isDashed(0) ||
			std::fabs(sBag.dashOffset(0) - 1.5f) > 1e-4f) {
			std::printf("bezier_edit_smoke FAIL stroke setters/eraseParallel\n");
			return 1;
		}
	}

	std::printf("bezier_edit_smoke OK cmds=%zu paths=%zu paints=%zu\n",
				bag.paths[0].commands.size(), bag.paths.size(), lib.gradients.size());
	return 0;
}
