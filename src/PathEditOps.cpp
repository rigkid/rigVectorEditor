#include "PathEditOps.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
#include "PathEllipticArc.h"

namespace rigkit {
namespace pathEdit {
namespace {

void translateCommand(ecs::CPath::Command& c, const glm::vec2& delta) {
	if (c.type == ecs::CPath::Cmd::Close) {
		return;
	}
	c.p += delta;
	if (c.type == ecs::CPath::Cmd::CubicTo || c.type == ecs::CPath::Cmd::QuadTo) {
		c.c1 += delta;
	}
	if (c.type == ecs::CPath::Cmd::CubicTo) {
		c.c2 += delta;
	}
}

void eraseParallel(ecs::CPaths& bag, size_t index) {
	auto eraseAt = [index](auto& vec) {
		if (index < vec.size()) {
			vec.erase(vec.begin() + static_cast<std::ptrdiff_t>(index));
		}
	};
	eraseAt(bag.pathColors);
	eraseAt(bag.pathFilled);
	eraseAt(bag.pathStroked);
	eraseAt(bag.pathStrokeColors);
	eraseAt(bag.pathStrokeWidths);
	eraseAt(bag.pathFillPaint);
	eraseAt(bag.pathStrokePaint);
	eraseAt(bag.pathZOffsets);
	eraseAt(bag.pathTravel);
	eraseAt(bag.pathFillRule);
}

bool validPath(const ecs::CPaths& bag, int pathIndex) {
	return pathIndex >= 0 && pathIndex < static_cast<int>(bag.paths.size());
}

bool validCmd(const ecs::CPath& path, int commandIndex) {
	return commandIndex >= 0 && commandIndex < static_cast<int>(path.commands.size());
}

glm::vec2 prevEndpoint(const ecs::CPath& path, int commandIndex) {
	for (int i = commandIndex - 1; i >= 0; --i) {
		const auto& c = path.commands[static_cast<size_t>(i)];
		if (c.type != ecs::CPath::Cmd::Close) {
			return c.p;
		}
	}
	return {};
}

float dist2(const glm::vec2& a, const glm::vec2& b) {
	const float dx = a.x - b.x;
	const float dy = a.y - b.y;
	return dx * dx + dy * dy;
}

glm::vec2 cubicAt(const glm::vec2& p0, const glm::vec2& c1, const glm::vec2& c2,
				  const glm::vec2& p1, float t) {
	const float u = 1.f - t;
	return u * u * u * p0 + 3.f * u * u * t * c1 + 3.f * u * t * t * c2 + t * t * t * p1;
}

void splitCubic(const glm::vec2& p0, const glm::vec2& c1, const glm::vec2& c2, const glm::vec2& p1,
				float t, glm::vec2& a1, glm::vec2& a2, glm::vec2& mid, glm::vec2& b1,
				glm::vec2& b2) {
	const glm::vec2 p01 = glm::mix(p0, c1, t);
	const glm::vec2 p12 = glm::mix(c1, c2, t);
	const glm::vec2 p23 = glm::mix(c2, p1, t);
	a1 = p01;
	const glm::vec2 p012 = glm::mix(p01, p12, t);
	const glm::vec2 p123 = glm::mix(p12, p23, t);
	a2 = p012;
	mid = glm::mix(p012, p123, t);
	b1 = p123;
	b2 = p23;
}

float distToSegment2(const glm::vec2& p, const glm::vec2& a, const glm::vec2& b, float& outT) {
	const glm::vec2 ab = b - a;
	const float len2 = glm::dot(ab, ab);
	if (len2 < 1e-12f) {
		outT = 0.f;
		return dist2(p, a);
	}
	outT = std::clamp(glm::dot(p - a, ab) / len2, 0.f, 1.f);
	return dist2(p, a + ab * outT);
}

float distToCubic2(const glm::vec2& p, const glm::vec2& p0, const glm::vec2& c1,
				   const glm::vec2& c2, const glm::vec2& p1, float& outT) {
	float best = dist2(p, p0);
	outT = 0.f;
	constexpr int kSteps = 16;
	for (int i = 1; i <= kSteps; ++i) {
		const float t = static_cast<float>(i) / static_cast<float>(kSteps);
		const float d = dist2(p, cubicAt(p0, c1, c2, p1, t));
		if (d < best) {
			best = d;
			outT = t;
		}
	}
	return best;
}

float distToArc2(const glm::vec2& p, const glm::vec2& start, const ecs::CPath::Command& cmd,
				 float& outT) {
	std::vector<glm::vec2> pts;
	pts.push_back(start);
	path::flatten(path::fromCommand(start, cmd), 0.35f, pts);
	float best = dist2(p, start);
	outT = 0.f;
	const float n = pts.size() > 1 ? static_cast<float>(pts.size() - 1) : 1.f;
	for (size_t i = 1; i < pts.size(); ++i) {
		float tSeg = 0.f;
		const float d = distToSegment2(p, pts[i - 1], pts[i], tSeg);
		if (d < best) {
			best = d;
			outT = (static_cast<float>(i - 1) + tSeg) / n;
		}
	}
	return best;
}

} // namespace

bool translatePath(ecs::CPaths& bag, int pathIndex, const glm::vec2& delta) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	if (delta.x == 0.f && delta.y == 0.f) {
		return true;
	}
	for (auto& c : bag.paths[static_cast<size_t>(pathIndex)].commands) {
		translateCommand(c, delta);
	}
	return true;
}

bool scalePath(ecs::CPaths& bag, int pathIndex, const glm::vec2& originMm, float sx, float sy) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	if (sx == 1.f && sy == 1.f) {
		return true;
	}
	auto scalePt = [&](glm::vec2& p) {
		p.x = originMm.x + (p.x - originMm.x) * sx;
		p.y = originMm.y + (p.y - originMm.y) * sy;
	};
	for (auto& c : bag.paths[static_cast<size_t>(pathIndex)].commands) {
		if (c.type == ecs::CPath::Cmd::Close) {
			continue;
		}
		scalePt(c.p);
		if (c.type == ecs::CPath::Cmd::CubicTo || c.type == ecs::CPath::Cmd::QuadTo) {
			scalePt(c.c1);
		}
		if (c.type == ecs::CPath::Cmd::CubicTo) {
			scalePt(c.c2);
		}
		if (c.type == ecs::CPath::Cmd::ArcTo) {
			path::applyLinear(c, sx, 0.f, 0.f, sy);
		}
	}
	return true;
}

bool rotatePath(ecs::CPaths& bag, int pathIndex, const glm::vec2& originMm, float radians) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	if (radians == 0.f) {
		return true;
	}
	const float c = std::cos(radians);
	const float s = std::sin(radians);
	auto rotatePt = [&](glm::vec2& p) {
		const float dx = p.x - originMm.x;
		const float dy = p.y - originMm.y;
		p.x = originMm.x + dx * c - dy * s;
		p.y = originMm.y + dx * s + dy * c;
	};
	for (auto& cmd : bag.paths[static_cast<size_t>(pathIndex)].commands) {
		if (cmd.type == ecs::CPath::Cmd::Close) {
			continue;
		}
		rotatePt(cmd.p);
		if (cmd.type == ecs::CPath::Cmd::CubicTo || cmd.type == ecs::CPath::Cmd::QuadTo) {
			rotatePt(cmd.c1);
		}
		if (cmd.type == ecs::CPath::Cmd::CubicTo) {
			rotatePt(cmd.c2);
		}
		if (cmd.type == ecs::CPath::Cmd::ArcTo) {
			path::applyLinear(cmd, c, s, -s, c);
		}
	}
	return true;
}

bool deletePath(ecs::CPaths& bag, int pathIndex) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	const size_t index = static_cast<size_t>(pathIndex);
	bag.paths.erase(bag.paths.begin() + static_cast<std::ptrdiff_t>(index));
	eraseParallel(bag, index);
	return true;
}

bool nudgeCommand(ecs::CPaths& bag, int pathIndex, int commandIndex, const glm::vec2& delta) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	auto& cmds = bag.paths[static_cast<size_t>(pathIndex)].commands;
	if (!validCmd(bag.paths[static_cast<size_t>(pathIndex)], commandIndex)) {
		return false;
	}
	translateCommand(cmds[static_cast<size_t>(commandIndex)], delta);
	return true;
}

void clearPaths(ecs::CPaths& bag) {
	bag.clear();
}

int pickNearest(const ecs::CPaths& bag, const glm::vec2& mm, float maxDistMm,
				int* outCommandIndex) {
	int bestPath = -1;
	int bestCmd = -1;
	float bestD2 = maxDistMm * maxDistMm;
	for (int pi = 0; pi < static_cast<int>(bag.paths.size()); ++pi) {
		const auto& cmds = bag.paths[static_cast<size_t>(pi)].commands;
		for (int ci = 0; ci < static_cast<int>(cmds.size()); ++ci) {
			const auto& c = cmds[static_cast<size_t>(ci)];
			if (c.type == ecs::CPath::Cmd::Close) {
				continue;
			}
			const float d2 = dist2(c.p, mm);
			if (d2 <= bestD2) {
				bestD2 = d2;
				bestPath = pi;
				bestCmd = ci;
			}
		}
	}
	if (outCommandIndex) {
		*outCommandIndex = bestCmd;
	}
	return bestPath;
}

bool pickHit(const ecs::CPaths& bag, const glm::vec2& mm, float maxDistMm, int& outPath,
			 int& outCommand, ecs::PathEditPart& outPart, bool includeTravels) {
	outPath = -1;
	outCommand = -1;
	outPart = ecs::PathEditPart::None;
	const float maxD2 = maxDistMm * maxDistMm;
	float bestD2 = maxD2;

	auto consider = [&](int pi, int ci, ecs::PathEditPart part, float d2) {
		if (d2 <= bestD2) {
			bestD2 = d2;
			outPath = pi;
			outCommand = ci;
			outPart = part;
		}
	};

	// Pass 1: points (endpoints and controls) win over segments.
	for (int pi = 0; pi < static_cast<int>(bag.paths.size()); ++pi) {
		if (!includeTravels && bag.isTravel(static_cast<size_t>(pi))) {
			continue;
		}
		const auto& cmds = bag.paths[static_cast<size_t>(pi)].commands;
		for (int ci = 0; ci < static_cast<int>(cmds.size()); ++ci) {
			const auto& c = cmds[static_cast<size_t>(ci)];
			if (c.type == ecs::CPath::Cmd::Close) {
				continue;
			}
			consider(pi, ci, ecs::PathEditPart::Endpoint, dist2(c.p, mm));
			if (c.type == ecs::CPath::Cmd::CubicTo || c.type == ecs::CPath::Cmd::QuadTo) {
				consider(pi, ci, ecs::PathEditPart::Control1, dist2(c.c1, mm));
			}
			if (c.type == ecs::CPath::Cmd::CubicTo) {
				consider(pi, ci, ecs::PathEditPart::Control2, dist2(c.c2, mm));
			}
		}
	}
	if (outPart != ecs::PathEditPart::None) {
		return true;
	}

	// Pass 2: segments.
	bestD2 = maxD2;
	for (int pi = 0; pi < static_cast<int>(bag.paths.size()); ++pi) {
		if (!includeTravels && bag.isTravel(static_cast<size_t>(pi))) {
			continue;
		}
		const auto& path = bag.paths[static_cast<size_t>(pi)];
		const auto& cmds = path.commands;
		for (int ci = 0; ci < static_cast<int>(cmds.size()); ++ci) {
			const auto& c = cmds[static_cast<size_t>(ci)];
			if (c.type == ecs::CPath::Cmd::MoveTo || c.type == ecs::CPath::Cmd::Close) {
				continue;
			}
			const glm::vec2 p0 = prevEndpoint(path, ci);
			float t = 0.f;
			float d2 = maxD2 + 1.f;
			if (c.type == ecs::CPath::Cmd::LineTo) {
				d2 = distToSegment2(mm, p0, c.p, t);
			} else if (c.type == ecs::CPath::Cmd::CubicTo) {
				d2 = distToCubic2(mm, p0, c.c1, c.c2, c.p, t);
			} else if (c.type == ecs::CPath::Cmd::QuadTo) {
				const glm::vec2 c1 = p0 + (2.f / 3.f) * (c.c1 - p0);
				const glm::vec2 c2 = c.p + (2.f / 3.f) * (c.c1 - c.p);
				d2 = distToCubic2(mm, p0, c1, c2, c.p, t);
			} else if (c.type == ecs::CPath::Cmd::ArcTo) {
				d2 = distToArc2(mm, p0, c, t);
			}
			if (d2 <= bestD2) {
				bestD2 = d2;
				outPath = pi;
				outCommand = ci;
				outPart = ecs::PathEditPart::Segment;
			}
		}
	}
	return outPart != ecs::PathEditPart::None;
}

bool moveHit(ecs::CPaths& bag, int pathIndex, int commandIndex, ecs::PathEditPart part,
			 const glm::vec2& delta, bool mirrorHandles) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	if (delta.x == 0.f && delta.y == 0.f) {
		return true;
	}
	auto& path = bag.paths[static_cast<size_t>(pathIndex)];
	if (!validCmd(path, commandIndex)) {
		return false;
	}
	auto& c = path.commands[static_cast<size_t>(commandIndex)];
	if (c.type == ecs::CPath::Cmd::Close) {
		return false;
	}

	if (part == ecs::PathEditPart::Endpoint || part == ecs::PathEditPart::None ||
		part == ecs::PathEditPart::Segment) {
		translateCommand(c, delta);
		return true;
	}
	if (part == ecs::PathEditPart::Control1) {
		if (c.type != ecs::CPath::Cmd::CubicTo && c.type != ecs::CPath::Cmd::QuadTo) {
			return false;
		}
		c.c1 += delta;
		if (mirrorHandles && c.type == ecs::CPath::Cmd::CubicTo) {
			c.c2 = c.p - (c.c1 - c.p);
		}
		return true;
	}
	if (part == ecs::PathEditPart::Control2) {
		if (c.type != ecs::CPath::Cmd::CubicTo) {
			return false;
		}
		c.c2 += delta;
		if (mirrorHandles) {
			c.c1 = c.p - (c.c2 - c.p);
		}
		return true;
	}
	return false;
}

bool setEndpointSmooth(ecs::CPaths& bag, int pathIndex, int commandIndex) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	auto& path = bag.paths[static_cast<size_t>(pathIndex)];
	if (!validCmd(path, commandIndex)) {
		return false;
	}
	auto& c = path.commands[static_cast<size_t>(commandIndex)];
	if (c.type == ecs::CPath::Cmd::Close || c.type == ecs::CPath::Cmd::MoveTo) {
		return false;
	}
	if (c.type == ecs::CPath::Cmd::CubicTo) {
		return true;
	}
	if (c.type == ecs::CPath::Cmd::ArcTo) {
		ecs::CPath cubics;
		path::appendCubics(path::fromCommand(prevEndpoint(path, commandIndex), c), cubics);
		if (cubics.commands.empty()) {
			return false;
		}
		path.commands.erase(path.commands.begin() + static_cast<std::ptrdiff_t>(commandIndex));
		path.commands.insert(path.commands.begin() + static_cast<std::ptrdiff_t>(commandIndex),
							 cubics.commands.begin(), cubics.commands.end());
		return true;
	}
	const glm::vec2 p0 = prevEndpoint(path, commandIndex);
	const glm::vec2 p1 = c.p;
	c.type = ecs::CPath::Cmd::CubicTo;
	c.c1 = glm::mix(p0, p1, 1.f / 3.f);
	c.c2 = glm::mix(p0, p1, 2.f / 3.f);
	return true;
}

bool setEndpointCorner(ecs::CPaths& bag, int pathIndex, int commandIndex) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	auto& path = bag.paths[static_cast<size_t>(pathIndex)];
	if (!validCmd(path, commandIndex)) {
		return false;
	}
	auto& c = path.commands[static_cast<size_t>(commandIndex)];
	if (c.type != ecs::CPath::Cmd::CubicTo && c.type != ecs::CPath::Cmd::QuadTo &&
		c.type != ecs::CPath::Cmd::ArcTo) {
		return c.type == ecs::CPath::Cmd::LineTo;
	}
	c.type = ecs::CPath::Cmd::LineTo;
	c.c1 = {};
	c.c2 = {};
	c.radii = {};
	c.xRotDeg = 0.f;
	c.largeArc = false;
	c.sweep = false;
	return true;
}

bool toggleEndpointSmooth(ecs::CPaths& bag, int pathIndex, int commandIndex) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	auto& path = bag.paths[static_cast<size_t>(pathIndex)];
	if (!validCmd(path, commandIndex)) {
		return false;
	}
	const auto type = path.commands[static_cast<size_t>(commandIndex)].type;
	if (type == ecs::CPath::Cmd::CubicTo || type == ecs::CPath::Cmd::QuadTo) {
		return setEndpointCorner(bag, pathIndex, commandIndex);
	}
	return setEndpointSmooth(bag, pathIndex, commandIndex);
}

int insertOnSegment(ecs::CPaths& bag, int pathIndex, int commandIndex, float t) {
	if (!validPath(bag, pathIndex)) {
		return -1;
	}
	auto& path = bag.paths[static_cast<size_t>(pathIndex)];
	if (!validCmd(path, commandIndex)) {
		return -1;
	}
	auto& c = path.commands[static_cast<size_t>(commandIndex)];
	if (c.type == ecs::CPath::Cmd::MoveTo || c.type == ecs::CPath::Cmd::Close) {
		return -1;
	}
	t = std::clamp(t, 0.05f, 0.95f);
	const glm::vec2 p0 = prevEndpoint(path, commandIndex);

	ecs::CPath::Command left;
	ecs::CPath::Command right = c;

	if (c.type == ecs::CPath::Cmd::LineTo) {
		const glm::vec2 mid = glm::mix(p0, c.p, t);
		left.type = ecs::CPath::Cmd::LineTo;
		left.p = mid;
		right.type = ecs::CPath::Cmd::LineTo;
		right.p = c.p;
	} else if (c.type == ecs::CPath::Cmd::CubicTo) {
		glm::vec2 a1, a2, mid, b1, b2;
		splitCubic(p0, c.c1, c.c2, c.p, t, a1, a2, mid, b1, b2);
		left.type = ecs::CPath::Cmd::CubicTo;
		left.p = mid;
		left.c1 = a1;
		left.c2 = a2;
		right.type = ecs::CPath::Cmd::CubicTo;
		right.p = c.p;
		right.c1 = b1;
		right.c2 = b2;
	} else if (c.type == ecs::CPath::Cmd::QuadTo) {
		const glm::vec2 c1 = p0 + (2.f / 3.f) * (c.c1 - p0);
		const glm::vec2 c2 = c.p + (2.f / 3.f) * (c.c1 - c.p);
		glm::vec2 a1, a2, mid, b1, b2;
		splitCubic(p0, c1, c2, c.p, t, a1, a2, mid, b1, b2);
		left.type = ecs::CPath::Cmd::CubicTo;
		left.p = mid;
		left.c1 = a1;
		left.c2 = a2;
		right.type = ecs::CPath::Cmd::CubicTo;
		right.p = c.p;
		right.c1 = b1;
		right.c2 = b2;
	} else if (c.type == ecs::CPath::Cmd::ArcTo) {
		path::EllipticArc a0, a1;
		if (!path::split(path::fromCommand(p0, c), t, a0, a1)) {
			return -1;
		}
		left = path::makeArcTo(a0.end, a0.rx, a0.ry, a0.xRotDeg, a0.largeArc, a0.sweep);
		right = path::makeArcTo(a1.end, a1.rx, a1.ry, a1.xRotDeg, a1.largeArc, a1.sweep);
	} else {
		return -1;
	}

	path.commands[static_cast<size_t>(commandIndex)] = right;
	path.commands.insert(path.commands.begin() + static_cast<std::ptrdiff_t>(commandIndex), left);

	// Keep pathZOffsets aligned: insert an interpolated depth at the new anchor.
	const size_t pi = static_cast<size_t>(pathIndex);
	if (pi < bag.pathZOffsets.size() && !bag.pathZOffsets[pi].empty()) {
		auto& z = bag.pathZOffsets[pi];
		size_t anchor = 0;
		for (int i = 0; i < commandIndex; ++i) {
			if (path.commands[static_cast<size_t>(i)].type != ecs::CPath::Cmd::Close) {
				++anchor;
			}
		}
		// After insert, `left` is at `commandIndex` (anchor), `right` at anchor+1.
		// Prev endpoint depth is at anchor-1 when present.
		float zPrev = 0.f;
		float zNext = 0.f;
		if (anchor < z.size()) {
			zNext = z[anchor];
		} else if (!z.empty()) {
			zNext = z.back();
		}
		if (anchor > 0 && anchor - 1 < z.size()) {
			zPrev = z[anchor - 1];
		} else {
			zPrev = zNext;
		}
		const float zMid = zPrev + (zNext - zPrev) * t;
		if (anchor <= z.size()) {
			z.insert(z.begin() + static_cast<std::ptrdiff_t>(anchor), zMid);
		}
	}

	return commandIndex;
}

bool deleteCommand(ecs::CPaths& bag, int pathIndex, int commandIndex) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	auto& path = bag.paths[static_cast<size_t>(pathIndex)];
	if (!validCmd(path, commandIndex)) {
		return false;
	}
	const auto type = path.commands[static_cast<size_t>(commandIndex)].type;
	if (type == ecs::CPath::Cmd::MoveTo) {
		// Keep at least one MoveTo; deleting it removes the whole subpath start.
		int moveCount = 0;
		for (const auto& c : path.commands) {
			if (c.type == ecs::CPath::Cmd::MoveTo) {
				++moveCount;
			}
		}
		if (moveCount <= 1 && path.commands.size() > 1) {
			return false;
		}
	}
	if (path.commands.size() <= 1) {
		return deletePath(bag, pathIndex);
	}

	// Drop the matching pathZOffsets entry (one per non-Close command).
	const size_t pi = static_cast<size_t>(pathIndex);
	if (pi < bag.pathZOffsets.size() && !bag.pathZOffsets[pi].empty() &&
		type != ecs::CPath::Cmd::Close) {
		size_t anchor = 0;
		for (int i = 0; i < commandIndex; ++i) {
			if (path.commands[static_cast<size_t>(i)].type != ecs::CPath::Cmd::Close) {
				++anchor;
			}
		}
		auto& z = bag.pathZOffsets[pi];
		if (anchor < z.size()) {
			z.erase(z.begin() + static_cast<std::ptrdiff_t>(anchor));
		}
	}

	path.commands.erase(path.commands.begin() + static_cast<std::ptrdiff_t>(commandIndex));
	return true;
}

void ensurePaintSlot(ecs::CPaths& bag, size_t index) {
	// Grow only - never clobber existing fill/stroke (Properties calls this every frame).
	if (bag.pathFilled.size() <= index) {
		bag.pathFilled.resize(index + 1, 0);
	}
	if (bag.pathStroked.size() <= index) {
		bag.pathStroked.resize(index + 1, 1);
	}
	if (bag.pathColors.size() <= index) {
		bag.pathColors.resize(index + 1, glm::vec4{0.f, 0.f, 0.f, 1.f});
	}
	if (bag.pathStrokeColors.size() <= index) {
		bag.pathStrokeColors.resize(index + 1, glm::vec4{0.f, 0.f, 0.f, 1.f});
	}
	if (bag.pathStrokeWidths.size() <= index) {
		bag.pathStrokeWidths.resize(index + 1, 1.f);
	}
	if (bag.pathFillPaint.size() <= index) {
		bag.pathFillPaint.resize(index + 1, ecs::kPaintSolid);
	}
	if (bag.pathStrokePaint.size() <= index) {
		bag.pathStrokePaint.resize(index + 1, ecs::kPaintSolid);
	}
}

int beginPath(ecs::CPaths& bag, const glm::vec2& mm) {
	ecs::CPath path;
	path.commands.push_back({ecs::CPath::Cmd::MoveTo, mm, {}, {}});
	const int index = static_cast<int>(bag.paths.size());
	bag.paths.push_back(std::move(path));
	ensurePaintSlot(bag, static_cast<size_t>(index));
	return index;
}

bool appendLineTo(ecs::CPaths& bag, int pathIndex, const glm::vec2& mm) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	auto& cmds = bag.paths[static_cast<size_t>(pathIndex)].commands;
	if (cmds.empty() || cmds.back().type == ecs::CPath::Cmd::Close) {
		return false;
	}
	cmds.push_back({ecs::CPath::Cmd::LineTo, mm, {}, {}});
	return true;
}

bool appendCubicTo(ecs::CPaths& bag, int pathIndex, const glm::vec2& c1, const glm::vec2& c2,
				   const glm::vec2& end) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	auto& cmds = bag.paths[static_cast<size_t>(pathIndex)].commands;
	if (cmds.empty() || cmds.back().type == ecs::CPath::Cmd::Close) {
		return false;
	}
	cmds.push_back({ecs::CPath::Cmd::CubicTo, end, c1, c2});
	return true;
}

bool pathStartPoint(const ecs::CPaths& bag, int pathIndex, glm::vec2& out) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	for (const auto& c : bag.paths[static_cast<size_t>(pathIndex)].commands) {
		if (c.type == ecs::CPath::Cmd::MoveTo) {
			out = c.p;
			return true;
		}
	}
	return false;
}

bool closePath(ecs::CPaths& bag, int pathIndex) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	auto& cmds = bag.paths[static_cast<size_t>(pathIndex)].commands;
	if (cmds.size() < 2) {
		return false;
	}
	if (cmds.back().type == ecs::CPath::Cmd::Close) {
		return true;
	}
	cmds.push_back({ecs::CPath::Cmd::Close, {}, {}, {}});
	return true;
}

bool ensurePathPaintSlots(ecs::CPaths& bag, int pathIndex) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	ensurePaintSlot(bag, static_cast<size_t>(pathIndex));
	return true;
}

bool setPathFilled(ecs::CPaths& bag, int pathIndex, bool filled) {
	if (!ensurePathPaintSlots(bag, pathIndex)) {
		return false;
	}
	bag.pathFilled[static_cast<size_t>(pathIndex)] = filled ? 1 : 0;
	return true;
}

bool setPathStroked(ecs::CPaths& bag, int pathIndex, bool stroked) {
	if (!ensurePathPaintSlots(bag, pathIndex)) {
		return false;
	}
	bag.pathStroked[static_cast<size_t>(pathIndex)] = stroked ? 1 : 0;
	return true;
}

bool setPathFillColor(ecs::CPaths& bag, int pathIndex, const glm::vec4& rgba) {
	if (!ensurePathPaintSlots(bag, pathIndex)) {
		return false;
	}
	const size_t i = static_cast<size_t>(pathIndex);
	bag.pathColors[i] = rgba;
	bag.pathFillPaint[i] = ecs::kPaintSolid;
	bag.pathFilled[i] = 1;
	return true;
}

bool setPathStrokeColor(ecs::CPaths& bag, int pathIndex, const glm::vec4& rgba) {
	if (!ensurePathPaintSlots(bag, pathIndex)) {
		return false;
	}
	const size_t i = static_cast<size_t>(pathIndex);
	bag.pathStrokeColors[i] = rgba;
	bag.pathStrokePaint[i] = ecs::kPaintSolid;
	bag.pathStroked[i] = 1;
	return true;
}

bool setPathStrokeWidth(ecs::CPaths& bag, int pathIndex, float widthMm) {
	if (!ensurePathPaintSlots(bag, pathIndex)) {
		return false;
	}
	bag.pathStrokeWidths[static_cast<size_t>(pathIndex)] = std::max(0.f, widthMm);
	return true;
}

namespace {

size_t nonCloseAnchorCount(const ecs::CPath& path) {
	size_t n = 0;
	for (const auto& c : path.commands) {
		if (c.type != ecs::CPath::Cmd::Close) {
			++n;
		}
	}
	return n;
}

size_t commandToAnchor(const ecs::CPath& path, int commandIndex) {
	size_t anchor = 0;
	for (int i = 0; i < commandIndex; ++i) {
		if (path.commands[static_cast<size_t>(i)].type != ecs::CPath::Cmd::Close) {
			++anchor;
		}
	}
	return anchor;
}

void ensureDepthSlot(ecs::CPaths& bag, size_t pathIndex) {
	if (bag.pathZOffsets.size() <= pathIndex) {
		bag.pathZOffsets.resize(pathIndex + 1);
	}
}

} // namespace

bool setPathDepth(ecs::CPaths& bag, int pathIndex, float depthMm) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	const size_t pi = static_cast<size_t>(pathIndex);
	ensureDepthSlot(bag, pi);
	const size_t n = nonCloseAnchorCount(bag.paths[pi]);
	if (n == 0 || std::abs(depthMm) <= 1e-6f) {
		bag.pathZOffsets[pi].clear();
		return true;
	}
	bag.pathZOffsets[pi].assign(n, depthMm);
	return true;
}

bool setAnchorDepth(ecs::CPaths& bag, int pathIndex, int commandIndex, float depthMm) {
	if (!validPath(bag, pathIndex)) {
		return false;
	}
	const auto& path = bag.paths[static_cast<size_t>(pathIndex)];
	if (!validCmd(path, commandIndex)) {
		return false;
	}
	if (path.commands[static_cast<size_t>(commandIndex)].type == ecs::CPath::Cmd::Close) {
		return false;
	}
	const size_t pi = static_cast<size_t>(pathIndex);
	ensureDepthSlot(bag, pi);
	auto& z = bag.pathZOffsets[pi];
	const size_t n = nonCloseAnchorCount(path);
	if (z.size() < n) {
		z.resize(n, 0.f);
	}
	const size_t anchor = commandToAnchor(path, commandIndex);
	if (anchor >= z.size()) {
		return false;
	}
	z[anchor] = depthMm;
	bool allZero = true;
	for (float v : z) {
		if (std::abs(v) > 1e-6f) {
			allZero = false;
			break;
		}
	}
	if (allZero) {
		z.clear();
	}
	return true;
}

float anchorDepth(const ecs::CPaths& bag, int pathIndex, int commandIndex) {
	if (!validPath(bag, pathIndex)) {
		return 0.f;
	}
	const auto& path = bag.paths[static_cast<size_t>(pathIndex)];
	if (!validCmd(path, commandIndex)) {
		return 0.f;
	}
	if (path.commands[static_cast<size_t>(commandIndex)].type == ecs::CPath::Cmd::Close) {
		return 0.f;
	}
	const size_t pi = static_cast<size_t>(pathIndex);
	if (pi >= bag.pathZOffsets.size() || bag.pathZOffsets[pi].empty()) {
		return 0.f;
	}
	const size_t anchor = commandToAnchor(path, commandIndex);
	const auto& z = bag.pathZOffsets[pi];
	return anchor < z.size() ? z[anchor] : 0.f;
}

bool setPathFillPaint(ecs::CPaths& bag, int pathIndex, int32_t paintIndex) {
	if (!ensurePathPaintSlots(bag, pathIndex)) {
		return false;
	}
	const size_t i = static_cast<size_t>(pathIndex);
	bag.pathFillPaint[i] = paintIndex;
	if (paintIndex != ecs::kPaintSolid) {
		bag.pathFilled[i] = 1;
	}
	return true;
}

bool setPathStrokePaint(ecs::CPaths& bag, int pathIndex, int32_t paintIndex) {
	if (!ensurePathPaintSlots(bag, pathIndex)) {
		return false;
	}
	const size_t i = static_cast<size_t>(pathIndex);
	bag.pathStrokePaint[i] = paintIndex;
	if (paintIndex != ecs::kPaintSolid) {
		bag.pathStroked[i] = 1;
	}
	return true;
}

int addLinearGradient(ecs::CPaintLibrary& lib, const std::string& name, const glm::vec4& a,
					  const glm::vec4& b, float angleDeg) {
	ecs::CGradient g;
	g.name = name.empty() ? "Linear" : name;
	g.kind = ecs::CGradient::Kind::Linear;
	g.angle = angleDeg;
	g.stops.push_back({0.f, a, 1.f});
	g.stops.push_back({1.f, b, 1.f});
	const int idx = static_cast<int>(lib.gradients.size());
	lib.gradients.push_back(std::move(g));
	return idx;
}

int addRadialGradient(ecs::CPaintLibrary& lib, const std::string& name, const glm::vec4& a,
					  const glm::vec4& b) {
	ecs::CGradient g;
	g.name = name.empty() ? "Radial" : name;
	g.kind = ecs::CGradient::Kind::Radial;
	g.center = {0.5f, 0.5f};
	g.outerRadius = 1.f;
	g.stops.push_back({0.f, a, 1.f});
	g.stops.push_back({1.f, b, 1.f});
	const int idx = static_cast<int>(lib.gradients.size());
	lib.gradients.push_back(std::move(g));
	return idx;
}

} // namespace pathEdit
} // namespace rigkit
