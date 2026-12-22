/*
BodySlide and Outfit Studio
See the included LICENSE file
*/
#include "AdaptiveShrinkwrap.h"
#include <algorithm>
#include <cmath>
#include <utility>

namespace AdaptiveShrinkwrap {
namespace {
bool Finite(const Vector3& p) {
	return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

Status CheckPoints(const Points& p) {
	for (size_t i = 0; i < p.size(); ++i)
		if (!Finite(p[i]))
			return {Error::Nonfinite, i};
	return {};
}

Status CheckSurface(const Surface& s) {
	if (s.vertices.empty() || s.faces.empty())
		return {Error::MissingSurface};
	for (size_t i = 0; i < s.faces.size(); ++i) {
		auto t = s.faces[i];
		if (std::max({t.p1, t.p2, t.p3}) >= s.vertices.size())
			return {Error::Facet, i};
	}
	return CheckPoints(s.vertices);
}
// Rows convert model differences to a right-handed frame. Ordered winding
// determines the normal even after reflection. Scale only the barycentric base.
Error Frame(const Surface& s, const Binding& b, Matrix3& frame, Vector3& base) {
	auto t = s.faces[b.facet];
	auto a = s.vertices[t.p1], p = s.vertices[t.p2], q = s.vertices[t.p3];
	auto x = p - a, y = q - a;
	float scale = std::max({x.length(), y.length(), (p - q).length()});
	if (!std::isfinite(scale))
		return Error::Nonfinite;
	if (scale <= 0)
		return Error::Degenerate;
	x = x / scale;
	auto z = x.cross(y / scale);
	if (z.length() <= 1e-6f)
		return Error::Degenerate;
	x = x / x.length();
	z = z / z.length();
	frame = Matrix3(x, z.cross(x), z);
	base = a * b.bary.x + p * b.bary.y + q * b.bary.z;
	return Finite(base) && Finite(frame[1]) ? Error::None : Error::Nonfinite;
}
} // namespace
Status Attachments::Bind(const Surface& s, const Points& target, const std::vector<MeshAnalysis::SurfacePoint>& hits) {
	if (auto status = CheckSurface(s); !status)
		return status;
	if (target.empty() || target.size() != hits.size())
		return {Error::Count};
	std::vector<Binding> next;
	next.reserve(target.size());
	for (size_t i = 0; i < hits.size(); ++i) {
		auto h = hits[i];
		if (h.triangle < 0 || size_t(h.triangle) >= s.faces.size())
			return {Error::Facet, i};
		Binding b{size_t(h.triangle), {h.u, h.v, h.w}, {}, {}};
		if (!Finite(target[i]) || !Finite(b.bary))
			return {Error::Nonfinite, i};
		if (std::min({h.u, h.v, h.w}) < 0 || std::max({h.u, h.v, h.w}) > 1 || std::abs(h.u + h.v + h.w - 1) > 1e-5f)
			return {Error::Barycentric, i};
		Vector3 base;
		auto error = Frame(s, b, b.restFrame, base);
		if (error != Error::None)
			return {error, i};
		b.offset = b.restFrame * (target[i] - base);
		if (!Finite(b.offset))
			return {Error::Nonfinite, i};
		next.push_back(b);
	}
	original = s;
	samples = target;
	bindings = std::move(next);
	return {};
}

Status Attachments::BindClosest(const Surface& s, const Points& target, float radius) {
	if (auto status = CheckSurface(s); !status)
		return status;
	if (auto status = CheckPoints(target); !status)
		return status;
	if (!std::isfinite(radius) || radius <= 0)
		return {Error::Configuration};
	// ClosestSurfacePoints uses a two-facet leaf minimum. A singleton
	// otherwise leaves the legacy root empty. Both entries identify facet 0.
	if (s.faces.size() == 1) {
		auto hits = MeshAnalysis::ClosestSurfacePoints(s.vertices, {s.faces.front(), s.faces.front()}, target, radius);
		for (auto& h : hits)
			if (h.triangle == 1)
				h.triangle = 0;
		return Bind(s, target, hits);
	}
	return Bind(s, target, MeshAnalysis::ClosestSurfacePoints(s.vertices, s.faces, target, radius));
}

Status Attachments::Follow(const Surface& s, Points& result, Mode mode) const {
	if (&result == &s.vertices)
		return {Error::Configuration};
	if (bindings.empty())
		return {Error::Unbound};
	if (auto status = CheckSurface(s); !status)
		return status;
	if (s.key != original.key || s.vertices.size() != original.vertices.size() || s.faces.size() != original.faces.size())
		return {Error::Topology};
	for (size_t i = 0; i < s.faces.size(); ++i) {
		auto a = s.faces[i], b = original.faces[i];
		if (a.p1 != b.p1 || a.p2 != b.p2 || a.p3 != b.p3)
			return {Error::Topology, i};
	}
	result.resize(bindings.size());
	for (size_t i = 0; i < bindings.size(); ++i) {
		const auto& b = bindings[i];
		Matrix3 frame;
		Vector3 base;
		auto error = Frame(s, b, frame, base);
		if (error != Error::None)
			return {error, i};
		result[i] = mode == Mode::Snap ? base : base + frame.Transpose() * b.offset;
		if (!Finite(result[i]))
			return {Error::Nonfinite, i};
	}
	return {};
}

Status Attachments::Rigid(const Surface& current, MeshAnalysis::SimilarityTransform& transform) const {
	Points goals;
	if (auto status = Follow(current, goals); !status)
		return status;
	if (goals.size() < 3)
		return {Error::Count};
	auto fit = MeshAnalysis::BestFitTransform(samples, goals, nullptr, false);
	for (size_t i = 0; i < samples.size(); ++i)
		if (!Finite(fit.Apply(samples[i])))
			return {Error::Nonfinite, i};
	transform = fit;
	return {};
}

Status Blend(Points& guide, const Points& goals, const std::vector<float>& weights) {
	if (guide.size() != goals.size() || guide.size() != weights.size())
		return {Error::Count};
	for (size_t i = 0; i < guide.size(); ++i) {
		float w = weights[i];
		if (!(w >= 0 && w <= 1))
			return {Error::Weight, i};
		if (w == 1)
			guide[i] = goals[i];
		else if (w > 0)
			guide[i] = guide[i] * (1 - w) + goals[i] * w;
		if (!Finite(guide[i]))
			return {Error::Nonfinite, i};
	}
	return {};
}

Status Lattice::ResetGrid(const Grid& g, const Points& rest) {
	if (!Finite(g.center) || !Finite(g.dimensions) || !std::isfinite(g.falloff) || g.falloff <= 0)
		return {Error::Configuration};
	if (auto status = CheckPoints(rest); !status)
		return status;
	size_t total = 1;
	auto n = g.count;
	Vector3 cells;
	for (int i = 0; i < 3; ++i) {
		if (n[i] < 2 || n[i] > 256 || g.dimensions[i] < 1e-12f)
			return {Error::Configuration};
		total *= n[i];
		cells[i] = float(n[i] - 1);
		for (int j = 0; j <= i; ++j)
			if (!(std::abs(g.rotation[i].dot(g.rotation[j]) - (i == j ? 1.f : 0.f)) < 1e-5f))
				return {Error::Configuration};
	}
	if (total > 1048576 || g.rotation.Determinant() < 0)
		return {Error::Configuration};
	Lattice next;
	next.grid = g;
	next.target = rest;
	next.original.reserve(total);
	auto half = g.dimensions * .5f;
	for (int w = 0; w < n[2]; ++w)
		for (int v = 0; v < n[1]; ++v)
			for (int u = 0; u < n[0]; ++u)
				next.original.push_back(Vector3(float(u), float(v), float(w)).ComponentDivide(cells).ComponentMultiply(g.dimensions) - half);
	next.ResetEdits();
	for (int k = 0; k < 8; ++k)
		next.corners[k] = next.Index(k & 1, (k >> 1) & 1, k >> 2);
	next.cache.reserve(rest.size());
	for (const auto& point : rest) {
		auto p = g.rotation.Transpose() * (point - g.center);
		if (!Finite(p))
			return {Error::Nonfinite, next.cache.size()};
		Vector3 boundary, f;
		int cell[3];
		for (int i = 0; i < 3; ++i) {
			boundary[i] = std::clamp(p[i], -half[i], half[i]);
			float t = std::clamp((boundary[i] / g.dimensions[i] + .5f) * cells[i], 0.f, cells[i]);
			cell[i] = std::min(int(t), n[i] - 2);
			f[i] = t - cell[i];
		}
		// Clamp the evaluation point to the box and fade by exterior Euclidean distance.
		auto d = p - boundary;
		float t = std::min(1.f, std::hypot(d.x, d.y, d.z) / g.falloff);
		float influence = (1 - t) * (1 - t) * (1 + 2 * t);
		Sample sample{next.Index(cell[0], cell[1], cell[2]), {}};
		for (int k = 0; k < 8; ++k)
			sample.weights[k] = influence * ((k & 1) ? f.x : 1 - f.x) * ((k & 2) ? f.y : 1 - f.y) * ((k & 4) ? f.z : 1 - f.z);
		next.cache.push_back(sample);
	}
	*this = std::move(next);
	return {};
}

Status Lattice::SetControls(const Points& positions) {
	if (positions.size() != original.size() || positions.empty())
		return {Error::Count};
	if (auto status = CheckPoints(positions); !status)
		return status;
	controls = positions;
	return {};
}

Status Lattice::Edit(const std::vector<size_t>& selected, const Vector3& translation, const Matrix3& linear, const Vector3& pivot) {
	auto edit = [&](size_t i) { return pivot + linear * (controls[i] - pivot) + translation; };
	std::vector<Vector3> changes;
	changes.reserve(selected.size());
	for (auto i : selected) {
		if (i >= controls.size())
			return {Error::Count, i};
		changes.push_back(edit(i));
		if (!Finite(changes.back()))
			return {Error::Nonfinite, i};
	}
	for (size_t i = 0; i < selected.size(); ++i)
		controls[selected[i]] = changes[i];
	return {};
}

Status Lattice::Evaluate(Points& result, float strength) const {
	if (original.empty() || !(strength >= 0 && strength <= 1))
		return {Error::Configuration};
	result.resize(target.size());
	for (size_t i = 0; i < cache.size(); ++i) {
		const auto& s = cache[i];
		Vector3 delta;
		for (int k = 0; k < 8; ++k) {
			size_t j = s.first + corners[k];
			if (s.weights[k] > 0 && strength > 0)
				delta += (controls[j] - original[j]) * s.weights[k];
		}
		result[i] = target[i] + grid.rotation * (delta * strength);
		if (!Finite(result[i]))
			return {Error::Nonfinite, i};
	}
	return {};
}

Diagnostics Lattice::Inspect() const {
	Diagnostics report;
	if (original.empty())
		return report;
	auto n = grid.count;
	auto step = grid.dimensions.ComponentDivide(Vector3(float(n[0] - 1), float(n[1] - 1), float(n[2] - 1)));
	for (int w = 0; w < n[2] - 1; ++w)
		for (int v = 0; v < n[1] - 1; ++v)
			for (int u = 0; u < n[0] - 1; ++u) {
				size_t first = Index(u, v, w);
				bool collapsed = false, inverted = false, extreme = false, nonfinite = false;
				// Each derivative at the center is the mean of four parallel edge derivatives.
				// Sampling corners and center cannot certify injectivity between them.
				for (int sample = 0; sample <= 8; ++sample) {
					Matrix3 jac;
					for (int axis = 0; axis < 3; ++axis) {
						int bit = 1 << axis;
						auto edge = [&](int k) { return (controls[first + corners[k | bit]] - controls[first + corners[k]]) / step[axis]; };
						if (sample < 8)
							jac[axis] = edge(sample & ~bit);
						else {
							jac[axis] = {};
							for (int k = 0; k < 8; ++k)
								if (!(k & bit))
									jac[axis] += edge(k) * .25f;
						}
						extreme |= jac[axis].length() > 10;
					}
					float det = jac.Determinant();
					nonfinite |= !std::isfinite(det);
					collapsed |= std::abs(det) <= 1e-6f;
					inverted |= det < 0;
				}
				report.collapsed += collapsed;
				report.inverted += inverted;
				report.extreme += extreme;
				report.nonfinite += nonfinite;
			}
	return report;
}
} // namespace AdaptiveShrinkwrap
