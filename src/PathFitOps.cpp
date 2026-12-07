#include "PathFitOps.h"

#include <algorithm>
#include <cmath>
#include <vector>
#include "PathEllipticArc.h"
#include "PathFlatten.h"

namespace rigkit {
namespace pathEdit {
namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kDegToRad = kPi / 180.f;
constexpr float kRadToDeg = 180.f / kPi;
constexpr int kMaxFitDepth = 8;
constexpr int kMaxReparamIters = 4;
constexpr float kMinSeg = 1e-5f;

glm::vec2 safeNorm(const glm::vec2& v) {
	const float len = glm::length(v);
	if (len < kMinSeg) {
		return {0.f, 0.f};
	}
	return v / len;
}

float signedTurnRad(const glm::vec2& a, const glm::vec2& b, const glm::vec2& c) {
	const glm::vec2 u = safeNorm(b - a);
	const glm::vec2 v = safeNorm(c - b);
	if (glm::length(u) < 0.5f || glm::length(v) < 0.5f) {
		return 0.f;
	}
	const float cross = u.x * v.y - u.y * v.x;
	const float dot = std::clamp(glm::dot(u, v), -1.f, 1.f);
	return std::atan2(cross, dot);
}

std::vector<glm::vec2> cleanPoints(const std::vector<glm::vec2>& raw, bool closed) {
	std::vector<glm::vec2> out;
	out.reserve(raw.size());
	for (const auto& p : raw) {
		if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
			continue;
		}
		if (!out.empty() && glm::length(p - out.back()) < kMinSeg) {
			continue;
		}
		out.push_back(p);
	}
	if (closed && out.size() >= 2 && glm::length(out.front() - out.back()) < kMinSeg) {
		out.pop_back();
	}
	return out;
}

bool collinearSpan(const std::vector<glm::vec2>& pts, int first, int last, float tol) {
	const glm::vec2 a = pts[static_cast<size_t>(first)];
	const glm::vec2 b = pts[static_cast<size_t>(last)];
	const glm::vec2 ab = b - a;
	const float abLen = glm::length(ab);
	if (abLen < kMinSeg) {
		return true;
	}
	const glm::vec2 dir = ab / abLen;
	for (int i = first + 1; i < last; ++i) {
		const glm::vec2 d = pts[static_cast<size_t>(i)] - a;
		const float lat = std::abs(d.x * dir.y - d.y * dir.x);
		if (lat > tol) {
			return false;
		}
		const float along = glm::dot(d, dir);
		if (along < -tol || along > abLen + tol) {
			return false;
		}
	}
	return true;
}

/// Collapse runs of strictly collinear segments so dense straight edges become one segment.
std::vector<glm::vec2> collapseCollinear(const std::vector<glm::vec2>& pts, bool closed,
										 float tol) {
	const int n = static_cast<int>(pts.size());
	if (n < 3) {
		return pts;
	}
	const float strictTol = std::min(tol * 0.15f, 0.01f);
	constexpr float kStraightRad = 0.005f; // ~0.29 deg

	std::vector<glm::vec2> out;
	out.reserve(pts.size());
	out.push_back(pts[0]);

	int anchor = 0;
	int i = 1;
	const int limit = closed ? n : n - 1;
	while (i < limit) {
		const glm::vec2& pPrev = pts[static_cast<size_t>(i - 1)];
		const glm::vec2& pCur = pts[static_cast<size_t>(i)];
		const glm::vec2& pNext = pts[static_cast<size_t>(i % n == n - 1 ? 0 : i + 1)];
		const float turn = std::abs(signedTurnRad(pPrev, pCur, pNext));
		if (turn < kStraightRad && (i + 1 < n) && collinearSpan(pts, anchor, i + 1, strictTol)) {
			++i;
			continue;
		}
		out.push_back(pCur);
		anchor = i;
		++i;
	}
	if (!closed) {
		out.push_back(pts.back());
	}
	return out;
}

bool isCorner(const glm::vec2& prev, const glm::vec2& cur, const glm::vec2& next, float cornerCos) {
	const glm::vec2 a = safeNorm(cur - prev);
	const glm::vec2 b = safeNorm(next - cur);
	if (glm::length(a) < 0.5f || glm::length(b) < 0.5f) {
		return false;
	}
	return glm::dot(a, b) < cornerCos;
}

/**
 * @brief Centered Kasa algebraic circle fit with strict relative + absolute tolerance.
 * @details Subtracting the point mean before forming the 3x3 normal matrix keeps
 * precision when geometry sits far from the world origin.
 */
bool fitCircleCentered(const std::vector<glm::vec2>& pts, int first, int last, float maxAbsErr,
					   float maxRelErr, glm::vec2& center, float& radius) {
	const int count = last - first + 1;
	if (count < 4) {
		return false;
	}
	double mx = 0.0;
	double my = 0.0;
	for (int i = first; i <= last; ++i) {
		mx += static_cast<double>(pts[static_cast<size_t>(i)].x);
		my += static_cast<double>(pts[static_cast<size_t>(i)].y);
	}
	const double n = static_cast<double>(count);
	mx /= n;
	my /= n;

	double sumX = 0.0;
	double sumY = 0.0;
	double sumX2 = 0.0;
	double sumY2 = 0.0;
	double sumXY = 0.0;
	double sumX3 = 0.0;
	double sumY3 = 0.0;
	double sumX2Y = 0.0;
	double sumXY2 = 0.0;
	for (int i = first; i <= last; ++i) {
		const double x = static_cast<double>(pts[static_cast<size_t>(i)].x) - mx;
		const double y = static_cast<double>(pts[static_cast<size_t>(i)].y) - my;
		const double x2 = x * x;
		const double y2 = y * y;
		sumX += x;
		sumY += y;
		sumX2 += x2;
		sumY2 += y2;
		sumXY += x * y;
		sumX3 += x2 * x;
		sumY3 += y2 * y;
		sumX2Y += x2 * y;
		sumXY2 += x * y2;
	}

	const double det = sumX2 * (sumY2 * n - sumY * sumY) - sumXY * (sumXY * n - sumY * sumX) +
					   sumX * (sumXY * sumY - sumY2 * sumX);
	if (std::abs(det) < 1e-12) {
		return false;
	}
	const double b1 = -(sumX3 + sumXY2);
	const double b2 = -(sumX2Y + sumY3);
	const double b3 = -(sumX2 + sumY2);
	const double detD = b1 * (sumY2 * n - sumY * sumY) - sumXY * (b2 * n - sumY * b3) +
						sumX * (b2 * sumY - sumY2 * b3);
	const double detE = sumX2 * (b2 * n - sumY * b3) - b1 * (sumXY * n - sumY * sumX) +
						sumX * (sumXY * b3 - b2 * sumX);
	const double detF = sumX2 * (sumY2 * b3 - b2 * sumY) - sumXY * (sumXY * b3 - b2 * sumX) +
						b1 * (sumXY * sumY - sumY2 * sumX);

	const double dcx = -0.5 * (detD / det);
	const double dcy = -0.5 * (detE / det);
	const double r2 = dcx * dcx + dcy * dcy - (detF / det);
	if (!(r2 > 1e-8) || !std::isfinite(r2)) {
		return false;
	}
	const double r = std::sqrt(r2);
	if (r <= 1e-4 || !std::isfinite(r)) {
		return false;
	}
	const double cx = mx + dcx;
	const double cy = my + dcy;

	const double allowErr =
		std::min(static_cast<double>(maxAbsErr), r * static_cast<double>(maxRelErr));
	for (int i = first; i <= last; ++i) {
		const double dx = static_cast<double>(pts[static_cast<size_t>(i)].x) - cx;
		const double dy = static_cast<double>(pts[static_cast<size_t>(i)].y) - cy;
		const double err = std::abs(std::sqrt(dx * dx + dy * dy) - r);
		if (err > allowErr) {
			return false;
		}
	}

	center = {static_cast<float>(cx), static_cast<float>(cy)};
	radius = static_cast<float>(r);
	return true;
}

float wrapDeg(float d) {
	while (d > 180.f) {
		d -= 360.f;
	}
	while (d <= -180.f) {
		d += 360.f;
	}
	return d;
}

bool tryFitCircularArc(const std::vector<glm::vec2>& pts, int first, int last, float tolMm,
					   glm::vec2& center, float& radius, float& sweepDeg) {
	const int count = last - first + 1;
	if (count < 4) {
		return false;
	}
	// Reject sharp interior corners and sign reversals before fitting.
	constexpr float kMaxStepRad = 45.f * kDegToRad;
	constexpr float kReverseNoiseRad = 2.f * kDegToRad;
	float sign = 0.f;
	for (int i = first + 1; i < last; ++i) {
		const float turn =
			signedTurnRad(pts[static_cast<size_t>(i - 1)], pts[static_cast<size_t>(i)],
						  pts[static_cast<size_t>(i + 1)]);
		if (std::abs(turn) > kMaxStepRad) {
			return false;
		}
		if (std::abs(turn) > kReverseNoiseRad) {
			if (sign == 0.f) {
				sign = turn > 0.f ? 1.f : -1.f;
			} else if (turn * sign < 0.f) {
				return false;
			}
		}
	}
	if (sign == 0.f) {
		return false;
	}

	if (!fitCircleCentered(pts, first, last, std::max(tolMm, 1e-3f), 0.02f, center, radius)) {
		return false;
	}

	const glm::vec2 pStart = pts[static_cast<size_t>(first)];
	const glm::vec2 pEnd = pts[static_cast<size_t>(last)];
	const float chord = glm::distance(pStart, pEnd);
	if (chord <= 1e-4f || radius > 50.f * chord) {
		return false;
	}

	float maxChordErr = 0.f;
	const glm::vec2 dir = (pEnd - pStart) / chord;
	for (int i = first + 1; i < last; ++i) {
		const glm::vec2 w = pts[static_cast<size_t>(i)] - pStart;
		const float lat = std::abs(w.x * dir.y - w.y * dir.x);
		maxChordErr = std::max(maxChordErr, lat);
	}
	if (maxChordErr < std::max(tolMm * 0.5f, 0.015f * chord)) {
		return false;
	}

	// Verify monotonic angular progression with bounded per-chord step (<= 45 deg).
	float totalSweep = 0.f;
	float prevAngle = std::atan2(pStart.y - center.y, pStart.x - center.x) * kRadToDeg;
	for (int i = first + 1; i <= last; ++i) {
		const glm::vec2& p = pts[static_cast<size_t>(i)];
		const float a = std::atan2(p.y - center.y, p.x - center.x) * kRadToDeg;
		const float step = wrapDeg(a - prevAngle);
		if (step * sign <= 0.f || std::abs(step) > 45.f) {
			return false;
		}
		totalSweep += step;
		prevAngle = a;
	}
	if (std::abs(totalSweep) < 8.f || std::abs(totalSweep) > 350.f) {
		return false;
	}
	sweepDeg = totalSweep;
	return true;
}

glm::vec2 bezier(const glm::vec2& p0, const glm::vec2& p1, const glm::vec2& p2, const glm::vec2& p3,
				 float t) {
	const float u = 1.f - t;
	return ((p0 * u + p1 * 3.f * t) * u + p2 * 3.f * t * t) * u + p3 * t * t * t;
}

glm::vec2 bezierDeriv(const glm::vec2& p0, const glm::vec2& p1, const glm::vec2& p2,
					  const glm::vec2& p3, float t) {
	const float u = 1.f - t;
	return (p1 - p0) * 3.f * u * u + (p2 - p1) * 6.f * u * t + (p3 - p2) * 3.f * t * t;
}

glm::vec2 bezierDeriv2(const glm::vec2& p0, const glm::vec2& p1, const glm::vec2& p2,
					   const glm::vec2& p3, float t) {
	return (p2 - p1 * 2.f + p0) * 6.f * (1.f - t) + (p3 - p2 * 2.f + p1) * 6.f * t;
}

std::vector<float> chordParams(const std::vector<glm::vec2>& pts, int first, int last) {
	std::vector<float> u;
	const int n = last - first + 1;
	u.resize(static_cast<size_t>(n), 0.f);
	float total = 0.f;
	for (int i = 1; i < n; ++i) {
		total += glm::length(pts[static_cast<size_t>(first + i)] -
							 pts[static_cast<size_t>(first + i - 1)]);
		u[static_cast<size_t>(i)] = total;
	}
	if (total < kMinSeg) {
		for (int i = 0; i < n; ++i) {
			u[static_cast<size_t>(i)] =
				n == 1 ? 0.f : static_cast<float>(i) / static_cast<float>(n - 1);
		}
		return u;
	}
	for (float& v : u) {
		v /= total;
	}
	return u;
}

void reparameterize(const std::vector<glm::vec2>& pts, int first, int last, std::vector<float>& u,
					const glm::vec2& p0, const glm::vec2& p1, const glm::vec2& p2,
					const glm::vec2& p3) {
	const int n = last - first + 1;
	for (int i = 0; i < n; ++i) {
		float t = u[static_cast<size_t>(i)];
		const glm::vec2 q = bezier(p0, p1, p2, p3, t);
		const glm::vec2 d1 = bezierDeriv(p0, p1, p2, p3, t);
		const glm::vec2 d2 = bezierDeriv2(p0, p1, p2, p3, t);
		const glm::vec2 diff = q - pts[static_cast<size_t>(first + i)];
		const float num = glm::dot(diff, d1);
		const float den = glm::dot(d1, d1) + glm::dot(diff, d2);
		if (std::abs(den) > 1e-8f) {
			t -= num / den;
		}
		u[static_cast<size_t>(i)] = std::clamp(t, 0.f, 1.f);
	}
}

bool generateCubic(const std::vector<glm::vec2>& pts, int first, int last,
				   const std::vector<float>& u, const glm::vec2& tHat1, const glm::vec2& tHat2,
				   glm::vec2& outC1, glm::vec2& outC2) {
	const glm::vec2 p0 = pts[static_cast<size_t>(first)];
	const glm::vec2 p3 = pts[static_cast<size_t>(last)];
	const int n = last - first + 1;
	double c11 = 0.0, c12 = 0.0, c22 = 0.0, x1 = 0.0, x2 = 0.0;
	for (int i = 0; i < n; ++i) {
		const float t = u[static_cast<size_t>(i)];
		const float omt = 1.f - t;
		const float b0 = omt * omt * omt;
		const float b1 = 3.f * t * omt * omt;
		const float b2 = 3.f * t * t * omt;
		const float b3 = t * t * t;
		const glm::vec2 a1 = tHat1 * b1;
		const glm::vec2 a2 = tHat2 * b2;
		c11 += static_cast<double>(glm::dot(a1, a1));
		c12 += static_cast<double>(glm::dot(a1, a2));
		c22 += static_cast<double>(glm::dot(a2, a2));
		const glm::vec2 tmp =
			pts[static_cast<size_t>(first + i)] - (p0 * (b0 + b1) + p3 * (b2 + b3));
		x1 += static_cast<double>(glm::dot(tmp, a1));
		x2 += static_cast<double>(glm::dot(tmp, a2));
	}
	const double det = c11 * c22 - c12 * c12;
	float alpha1 = 0.f;
	float alpha2 = 0.f;
	if (std::abs(det) > 1e-12) {
		alpha1 = static_cast<float>((c22 * x1 - c12 * x2) / det);
		alpha2 = static_cast<float>((c11 * x2 - c12 * x1) / det);
	}
	const float chord = glm::length(p3 - p0);
	const float minAlpha = chord * 1e-3f;
	if (!(alpha1 > minAlpha) || !(alpha2 > minAlpha) || alpha1 > chord * 4.f ||
		alpha2 > chord * 4.f) {
		const float fall = std::max(chord / 3.f, 0.01f);
		alpha1 = fall;
		alpha2 = fall;
	}
	outC1 = p0 + tHat1 * alpha1;
	outC2 = p3 + tHat2 * alpha2;
	return true;
}

void maxError(const std::vector<glm::vec2>& pts, int first, int last, const std::vector<float>& u,
			  const glm::vec2& p0, const glm::vec2& c1, const glm::vec2& c2, const glm::vec2& p3,
			  float& outErr, int& outSplit) {
	outErr = 0.f;
	outSplit = (first + last) / 2;
	for (int i = first + 1; i < last; ++i) {
		const glm::vec2 q = bezier(p0, c1, c2, p3, u[static_cast<size_t>(i - first)]);
		const float e = glm::length(q - pts[static_cast<size_t>(i)]);
		if (e > outErr) {
			outErr = e;
			outSplit = i;
		}
	}
}

glm::vec2 tangentAt(const std::vector<glm::vec2>& pts, int i, int first, int last) {
	if (i <= first) {
		return safeNorm(pts[static_cast<size_t>(first + 1)] - pts[static_cast<size_t>(first)]);
	}
	if (i >= last) {
		return safeNorm(pts[static_cast<size_t>(last)] - pts[static_cast<size_t>(last - 1)]);
	}
	return safeNorm(pts[static_cast<size_t>(i + 1)] - pts[static_cast<size_t>(i - 1)]);
}

void appendSpan(ecs::CPath& path, const std::vector<glm::vec2>& pts, int first, int last,
				const glm::vec2& tHat1, const glm::vec2& tHat2, float tol, bool preferArcs,
				int depth) {
	if (last <= first) {
		return;
	}
	if (last == first + 1 || collinearSpan(pts, first, last, tol)) {
		path.commands.push_back({ecs::CPath::Cmd::LineTo, pts[static_cast<size_t>(last)], {}, {}});
		return;
	}

	if (preferArcs) {
		glm::vec2 center{};
		float radius = 0.f;
		float sweepDeg = 0.f;
		if (tryFitCircularArc(pts, first, last, tol, center, radius, sweepDeg)) {
			path.commands.push_back(path::makeArcTo(pts[static_cast<size_t>(last)], radius, radius,
													0.f, std::abs(sweepDeg) > 180.f,
													sweepDeg > 0.f));
			return;
		}
	}

	std::vector<float> u = chordParams(pts, first, last);
	glm::vec2 c1{};
	glm::vec2 c2{};
	const glm::vec2 p0 = pts[static_cast<size_t>(first)];
	const glm::vec2 p3 = pts[static_cast<size_t>(last)];
	generateCubic(pts, first, last, u, tHat1, tHat2, c1, c2);

	float err = 0.f;
	int split = (first + last) / 2;
	maxError(pts, first, last, u, p0, c1, c2, p3, err, split);
	if (err <= tol) {
		path.commands.push_back({ecs::CPath::Cmd::CubicTo, p3, c1, c2});
		return;
	}

	if (err < tol * 4.f) {
		for (int iter = 0; iter < kMaxReparamIters; ++iter) {
			reparameterize(pts, first, last, u, p0, c1, c2, p3);
			generateCubic(pts, first, last, u, tHat1, tHat2, c1, c2);
			maxError(pts, first, last, u, p0, c1, c2, p3, err, split);
			if (err <= tol) {
				path.commands.push_back({ecs::CPath::Cmd::CubicTo, p3, c1, c2});
				return;
			}
		}
	}

	if (depth >= kMaxFitDepth || split <= first || split >= last) {
		path.commands.push_back({ecs::CPath::Cmd::CubicTo, p3, c1, c2});
		return;
	}
	const glm::vec2 tMid = tangentAt(pts, split, first, last);
	const glm::vec2 tUse = glm::length(tMid) > 0.5f ? tMid : tHat1;
	// tHat2 points inward (backward from split), so negate tUse for the left half.
	appendSpan(path, pts, first, split, tHat1, -tUse, tol, preferArcs, depth + 1);
	appendSpan(path, pts, split, last, tUse, tHat2, tol, preferArcs, depth + 1);
}

/// Merge adjacent collinear LineTo commands within tol while keeping MoveTo/Close intact.
void mergeCollinearLines(ecs::CPath& path, float tol) {
	using Cmd = ecs::CPath::Cmd;
	if (path.commands.size() < 3) {
		return;
	}
	std::vector<ecs::CPath::Command> out;
	out.reserve(path.commands.size());
	glm::vec2 lineOrigin{};
	bool haveLineOrigin = false;
	for (const auto& cmd : path.commands) {
		if (cmd.type == Cmd::LineTo && haveLineOrigin && !out.empty() &&
			out.back().type == Cmd::LineTo) {
			const glm::vec2 a = lineOrigin;
			const glm::vec2 mid = out.back().p;
			const glm::vec2 b = cmd.p;
			const glm::vec2 ab = b - a;
			const float abLen = glm::length(ab);
			if (abLen > kMinSeg) {
				const glm::vec2 dir = ab / abLen;
				const glm::vec2 d = mid - a;
				const float lat = std::abs(d.x * dir.y - d.y * dir.x);
				const float along = glm::dot(d, dir);
				if (lat <= tol && along >= -tol && along <= abLen + tol) {
					out.back().p = b;
					continue;
				}
			}
		}
		if (cmd.type == Cmd::MoveTo || cmd.type == Cmd::CubicTo || cmd.type == Cmd::QuadTo ||
			cmd.type == Cmd::ArcTo) {
			lineOrigin = cmd.p;
			haveLineOrigin = true;
		} else if (cmd.type == Cmd::LineTo) {
			if (!out.empty() && out.back().type != Cmd::Close) {
				lineOrigin = out.back().p;
				haveLineOrigin = true;
			}
		} else {
			haveLineOrigin = false;
		}
		out.push_back(cmd);
	}
	path.commands = std::move(out);
}

void appendPolylineFitted(ecs::CPath& path, const std::vector<glm::vec2>& raw, bool closed,
						  const CurveFitOptions& opts, bool emitMove) {
	const float tol = std::max(0.002f, opts.tolMm);
	const float cornerCos = std::cos(std::clamp(opts.cornerAngleDeg, 5.f, 175.f) * kDegToRad);
	auto pts = cleanPoints(raw, closed);
	if (pts.size() < 2) {
		return;
	}
	if (closed && pts.size() < 3) {
		if (emitMove) {
			path.commands.push_back({ecs::CPath::Cmd::MoveTo, pts[0], {}, {}});
		}
		path.commands.push_back({ecs::CPath::Cmd::LineTo, pts[1], {}, {}});
		path.commands.push_back({ecs::CPath::Cmd::Close, {}, {}, {}});
		return;
	}
	pts = collapseCollinear(pts, closed, tol);
	const int n = static_cast<int>(pts.size());
	if (n < 2) {
		return;
	}

	// Whole faceted circle (e.g. 8..64-gon): promote directly to two exact 180-deg
	// circular arcs before corner splitting (8-gons have 45-deg turns > cornerAngleDeg).
	if (closed && opts.preferArcs && n >= 8) {
		glm::vec2 center{};
		float radius = 0.f;
		if (fitCircleCentered(pts, 0, n - 1, std::max(tol, 1e-3f), 0.02f, center, radius)) {
			float sumLen = 0.f;
			for (int i = 0; i < n; ++i) {
				sumLen += glm::distance(pts[static_cast<size_t>(i)],
										pts[static_cast<size_t>((i + 1) % n)]);
			}
			const float meanLen = sumLen / static_cast<float>(n);
			bool even = meanLen > 1e-4f;
			for (int i = 0; even && i < n; ++i) {
				const float d = glm::distance(pts[static_cast<size_t>(i)],
											  pts[static_cast<size_t>((i + 1) % n)]);
				if (std::abs(d - meanLen) / meanLen > 0.25f) {
					even = false;
				}
			}
			if (even) {
				float totalSweep = 0.f;
				float sign = 0.f;
				float prevAngle = std::atan2(pts[0].y - center.y, pts[0].x - center.x) * kRadToDeg;
				bool mono = true;
				for (int i = 1; i <= n; ++i) {
					const glm::vec2& p = pts[static_cast<size_t>(i % n)];
					const float a = std::atan2(p.y - center.y, p.x - center.x) * kRadToDeg;
					const float step = wrapDeg(a - prevAngle);
					if (std::abs(step) < 1e-3f || std::abs(step) > 60.f) {
						mono = false;
						break;
					}
					if (sign == 0.f) {
						sign = step > 0.f ? 1.f : -1.f;
					} else if (step * sign <= 0.f) {
						mono = false;
						break;
					}
					totalSweep += step;
					prevAngle = a;
				}
				if (mono && std::abs(totalSweep) >= 350.f && std::abs(totalSweep) <= 370.f) {
					const glm::vec2 radial = safeNorm(pts[0] - center) * radius;
					const glm::vec2 pStart = center + radial;
					const glm::vec2 pOpp = center - radial;
					const bool sweep = totalSweep > 0.f;
					if (emitMove) {
						path.commands.push_back({ecs::CPath::Cmd::MoveTo, pStart, {}, {}});
					}
					path.commands.push_back(
						path::makeArcTo(pOpp, radius, radius, 0.f, false, sweep));
					path.commands.push_back(
						path::makeArcTo(pStart, radius, radius, 0.f, false, sweep));
					path.commands.push_back({ecs::CPath::Cmd::Close, {}, {}, {}});
					return;
				}
			}
		}
	}

	// For closed rings, rotate so index 0 sits at a sharp corner or the longest edge
	// - never in the middle of a smooth curve.
	if (closed && n >= 3) {
		int startIdx = -1;
		for (int i = 0; i < n; ++i) {
			const glm::vec2 prev = pts[static_cast<size_t>((i + n - 1) % n)];
			const glm::vec2 next = pts[static_cast<size_t>((i + 1) % n)];
			if (isCorner(prev, pts[static_cast<size_t>(i)], next, cornerCos)) {
				startIdx = i;
				break;
			}
		}
		if (startIdx < 0) {
			float bestLen = -1.f;
			for (int i = 0; i < n; ++i) {
				const float d = glm::length(pts[static_cast<size_t>((i + 1) % n)] -
											pts[static_cast<size_t>(i)]);
				if (d > bestLen) {
					bestLen = d;
					startIdx = i;
				}
			}
		}
		if (startIdx > 0) {
			std::rotate(pts.begin(), pts.begin() + startIdx, pts.end());
		}
		pts.push_back(pts.front());
	}

	const int w = static_cast<int>(pts.size());
	std::vector<int> knots;
	knots.push_back(0);

	constexpr float kStraightJumpRatio = 3.5f;
	float prevRunSign = 0.f;
	for (int i = 1; i + 1 < w; ++i) {
		const glm::vec2& a = pts[static_cast<size_t>(i - 1)];
		const glm::vec2& b = pts[static_cast<size_t>(i)];
		const glm::vec2& c = pts[static_cast<size_t>(i + 1)];
		const float lenPrev = glm::length(b - a);
		const float lenNext = glm::length(c - b);
		const bool corner = isCorner(a, b, c, cornerCos);
		const bool lengthJump =
			(lenPrev > kMinSeg && lenNext > kMinSeg) &&
			(lenPrev > lenNext * kStraightJumpRatio || lenNext > lenPrev * kStraightJumpRatio);
		bool inflection = false;
		if (opts.preferArcs) {
			const float turn = signedTurnRad(a, b, c);
			if (std::abs(turn) > 2.f * kDegToRad) {
				const float s = turn > 0.f ? 1.f : -1.f;
				if (prevRunSign != 0.f && s != prevRunSign) {
					inflection = true;
				}
				prevRunSign = s;
			}
		}
		if (corner || lengthJump || inflection) {
			knots.push_back(i);
			if (corner) {
				prevRunSign = 0.f;
			}
		}
	}
	if (closed && knots.size() == 1 && w >= 4) {
		// Smooth closed loop with no corners or straight edges: split opposite index 0.
		int far = 1;
		float best = -1.f;
		for (int i = 1; i + 1 < w; ++i) {
			const float d = glm::length(pts[static_cast<size_t>(i)] - pts[0]);
			if (d > best) {
				best = d;
				far = i;
			}
		}
		knots.push_back(far);
	}
	knots.push_back(w - 1);

	if (emitMove) {
		path.commands.push_back({ecs::CPath::Cmd::MoveTo, pts[0], {}, {}});
	}
	for (size_t k = 0; k + 1 < knots.size(); ++k) {
		const int a = knots[k];
		const int b = knots[k + 1];
		if (b <= a) {
			continue;
		}
		const glm::vec2 t0 =
			safeNorm(pts[static_cast<size_t>(a + 1)] - pts[static_cast<size_t>(a)]);
		const glm::vec2 t1 =
			safeNorm(pts[static_cast<size_t>(b - 1)] - pts[static_cast<size_t>(b)]);
		appendSpan(path, pts, a, b, t0, t1, tol, opts.preferArcs, 0);
	}
	if (closed) {
		path.commands.push_back({ecs::CPath::Cmd::Close, {}, {}, {}});
	}
}

} // namespace

ecs::CPath fitRingsToPath(const std::vector<std::vector<glm::vec2>>& rings, float tolMm) {
	ecs::CPath path;
	CurveFitOptions opts;
	opts.tolMm = std::max(0.01f, tolMm);
	opts.cornerAngleDeg = 32.f;
	opts.preferArcs = false;
	for (const auto& ring : rings) {
		appendPolylineFitted(path, ring, true, opts, true);
	}
	mergeCollinearLines(path, opts.tolMm * 0.25f);
	return path;
}

ecs::CPath fitPolylineToPath(const std::vector<glm::vec2>& points, bool closed,
							 const CurveFitOptions& opts) {
	ecs::CPath path;
	appendPolylineFitted(path, points, closed, opts, true);
	mergeCollinearLines(path, std::max(0.002f, opts.tolMm) * 0.25f);
	return path;
}

ecs::CPath fitPathToCurves(const ecs::CPath& src, const CurveFitOptions& opts) {
	using Cmd = ecs::CPath::Cmd;
	if (src.commands.empty()) {
		return {};
	}
	if (opts.refitExistingCurves) {
		ecs::CPath out;
		const float flatTol = std::min(std::max(0.002f, opts.tolMm) * 0.25f, 0.05f);
		// Walk per-contour so we preserve each subpath's closed flag.
		ecs::CPath sub;
		bool subClosed = false;
		auto flushSub = [&] {
			if (sub.commands.size() < 2) {
				sub.commands.clear();
				subClosed = false;
				return;
			}
			const auto contours = path::flattenPathContours(sub, flatTol);
			for (const auto& c : contours) {
				appendPolylineFitted(out, c, subClosed, opts, true);
			}
			sub.commands.clear();
			subClosed = false;
		};
		for (const auto& cmd : src.commands) {
			if (cmd.type == Cmd::MoveTo && !sub.commands.empty()) {
				flushSub();
			}
			if (cmd.type == Cmd::Close) {
				subClosed = true;
			}
			sub.commands.push_back(cmd);
		}
		flushSub();
		mergeCollinearLines(out, std::max(0.002f, opts.tolMm) * 0.25f);
		return out;
	}

	// Preserve existing curves; fit each contiguous LineTo run (and pure closed polylines).
	ecs::CPath out;
	std::vector<glm::vec2> run;
	bool runStartsContour = false;
	bool haveCur = false;
	glm::vec2 cur{0.f, 0.f};
	glm::vec2 contourStart{0.f, 0.f};

	auto flushRun = [&](bool closeRing) {
		if (run.size() < 2) {
			if (runStartsContour && run.size() == 1) {
				out.commands.push_back({Cmd::MoveTo, run[0], {}, {}});
			}
			if (closeRing) {
				out.commands.push_back({Cmd::Close, {}, {}, {}});
			}
			run.clear();
			runStartsContour = false;
			return;
		}
		const bool pureClosed = closeRing && runStartsContour;
		if (pureClosed) {
			appendPolylineFitted(out, run, true, opts, true);
		} else {
			appendPolylineFitted(out, run, false, opts, runStartsContour);
			if (closeRing) {
				out.commands.push_back({Cmd::Close, {}, {}, {}});
			}
		}
		run.clear();
		runStartsContour = false;
	};

	for (const auto& cmd : src.commands) {
		switch (cmd.type) {
		case Cmd::MoveTo:
			flushRun(false);
			cur = cmd.p;
			contourStart = cmd.p;
			haveCur = true;
			run.push_back(cur);
			runStartsContour = true;
			break;
		case Cmd::LineTo:
			if (!haveCur) {
				cur = cmd.p;
				contourStart = cmd.p;
				haveCur = true;
				run.push_back(cur);
				runStartsContour = true;
			} else {
				if (run.empty()) {
					run.push_back(cur);
					runStartsContour = false;
				}
				run.push_back(cmd.p);
				cur = cmd.p;
			}
			break;
		case Cmd::CubicTo:
		case Cmd::QuadTo:
		case Cmd::ArcTo:
			flushRun(false);
			out.commands.push_back(cmd);
			cur = cmd.p;
			haveCur = true;
			break;
		case Cmd::Close:
			if (haveCur) {
				if (runStartsContour && run.size() >= 2) {
					flushRun(true);
				} else {
					flushRun(false);
					out.commands.push_back(cmd);
				}
				cur = contourStart;
			}
			break;
		}
	}
	flushRun(false);
	mergeCollinearLines(out, std::max(0.002f, opts.tolMm) * 0.25f);
	return out;
}

} // namespace pathEdit
} // namespace rigkit
