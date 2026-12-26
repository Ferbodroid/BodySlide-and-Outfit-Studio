/*
BodySlide and Outfit Studio
See the included LICENSE file
*/
#include "SectionPath.h"
#include <algorithm>
#include <cmath>
#include <utility>

namespace AdaptiveShrinkwrap {
namespace {
bool Valid(const Vector3& p) {
	return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}
bool Unit(Vector3& p) {
	float length = p.length();
	if (!(length > 0) || !std::isfinite(length))
		return false;
	p = p / length;
	return true;
}
bool Transverse(Vector3& w, const Vector3& t) {
	if (!Unit(w))
		return false;
	w -= t * t.dot(w);
	return w.length() > 1e-5f && Unit(w);
}
bool Tangent(const Points& path, size_t i, Vector3& t) {
	auto a = i ? path[i] - path[i - 1] : path[1] - path[0];
	auto b = i + 1 < path.size() ? path[i + 1] - path[i] : a;
	if (!Unit(a) || !Unit(b))
		return false;
	t = a + b;
	return t.length() > 1e-4f && Unit(t);
}
// Shortest rotation taking a to b. A half turn has no unique axis.
bool Transport(Vector3& w, const Vector3& a, const Vector3& b) {
	float d = 1 + a.dot(b);
	if (d <= 1e-6f)
		return false;
	auto v = a.cross(b);
	w += v.cross(w) + v.cross(v.cross(w)) / d;
	return Transverse(w, b);
}
float Angle(const Vector3& a, const Vector3& b, const Vector3& t) {
	return std::atan2(t.dot(a.cross(b)), a.dot(b));
}
Vector3 Roll(const Vector3& w, const Vector3& t, float angle) {
	return w * std::cos(angle) + t.cross(w) * std::sin(angle);
}
float TwiceArea(const Points& points, const nifly::Triangle& f) {
	return (points[f.p2] - points[f.p1]).cross(points[f.p3] - points[f.p1]).length();
}
bool InRange(const nifly::Triangle& f, size_t n) {
	return std::max({f.p1, f.p2, f.p3}) < n;
}
} // namespace

Status ProjectionSurface::Reset(Surface surface) {
	if (surface.vertices.empty() || surface.faces.empty() || surface.faces.size() > UINT32_MAX)
		return {Error::MissingSurface};
	for (size_t i = 0; i < surface.vertices.size(); ++i)
		if (!Valid(surface.vertices[i]))
			return {Error::Nonfinite, i};
	for (size_t i = 0; i < surface.faces.size(); ++i) {
		auto f = surface.faces[i];
		if (!InRange(f, surface.vertices.size()))
			return {Error::Facet, i};
		auto& v = surface.vertices;
		auto n = (v[f.p2] - v[f.p1]).cross(v[f.p3] - v[f.p1]);
		if (!Unit(n))
			return {Error::Degenerate, i};
	}
	// Build against the incoming buffers. Vector swaps keep the BVH pointers valid.
	auto count = uint32_t(surface.faces.size());
	auto replacement = std::make_unique<AABBTree>(surface.vertices.data(), surface.faces.data(), count, 100, std::min(count, 2u));
	std::vector<AABBTriangleDistanceData> data;
	AABBTree::BuildTriangleDistanceData(surface.vertices.data(), surface.faces.data(), count, data);
	std::swap(mesh, surface);
	tree.swap(replacement);
	distances.swap(data);
	return {};
}
bool ProjectionSurface::Closest(Vector3 p, float radius, Vector3& point, Vector3& normal) const {
	uint32_t id = 0;
	if (!tree->ClosestFacetInSphere(p, radius, id, &point, &distances))
		return false;
	normal = distances[id].edge12.cross(distances[id].edge13);
	return Valid(point) && Unit(normal);
}

Status SectionPath::Prepare(const Points& rest, Faces faces, std::vector<Section> sections) {
	if (sections.size() < 2 || rest.empty())
		return {Error::Count};
	for (size_t i = 0; i < faces.size(); ++i)
		if (!InRange(faces[i], rest.size()))
			return {Error::Facet, i};
	SectionPath next;
	next.triangles = std::move(faces);
	next.restArea.reserve(next.triangles.size());
	for (auto f : next.triangles) {
		float area = TwiceArea(rest, f);
		if (!std::isfinite(area))
			return {Error::Nonfinite, next.restArea.size()};
		next.restArea.push_back(area);
	}
	next.local.resize(rest.size());
	next.stations.resize(sections.size());
	std::vector<size_t> owner(rest.size(), sections.size());
	Vector3 previous;
	for (size_t i = 0; i < sections.size(); ++i) {
		auto& s = sections[i];
		if (s.members.empty())
			return {Error::Membership, i};
		Vector3 center;
		for (auto j : s.members) {
			if (j >= rest.size() || owner[j] != sections.size())
				return {Error::Membership, i};
			if (!Valid(rest[j]))
				return {Error::Nonfinite, j};
			owner[j] = i;
			center += rest[j] / float(s.members.size());
		}
		if (!Valid(center) || (i && center == previous))
			return {Error::Path, i};
		previous = center;
		for (auto j : {s.contact, s.left, s.right})
			if (j >= rest.size() || owner[j] != i)
				return {Error::Membership, i};
		next.path.push_back(rest[s.contact]);
	}
	for (size_t j = 0; j < rest.size(); ++j)
		if (owner[j] == sections.size())
			return {Error::Membership, j};
	for (size_t i = 0; i < sections.size(); ++i) {
		auto& s = sections[i];
		Vector3 t, w = rest[s.right] - rest[s.left];
		if (!Tangent(next.path, i, t) || !Transverse(w, t))
			return {Error::Path, i};
		Matrix3 frame(t, w, t.cross(w));
		for (auto j : s.members) {
			next.local[j] = frame * (rest[j] - next.path[i]);
			if (!Valid(next.local[j]))
				return {Error::Nonfinite, j};
		}
		auto& station = next.stations[i];
		if (i)
			station.spacing = next.path[i].DistanceTo(next.path[i - 1]);
		station.section = std::move(s);
	}
	*this = std::move(next);
	return {};
}

static Status ValidateProjection(const PathOptions& o) {
	if (o.direction > Direction::Nearest || o.direction < Direction::None || o.ray.side < AABBTree::RaySide::TwoSided || o.ray.side > AABBTree::RaySide::Back
		|| o.ray.direction < AABBTree::RayDirection::Positive || o.ray.direction > AABBTree::RayDirection::Both)
		return {Error::Configuration};
	if (o.direction == Direction::Lattice) {
		for (int i = 0; i < 3; ++i)
			for (int j = 0; j <= i; ++j)
				if (!(std::abs(o.cageRotation[i].dot(o.cageRotation[j]) - (i == j ? 1.f : 0.f)) < 1e-5f))
					return {Error::Configuration};
		if (o.cageRotation.Determinant() < 0)
			return {Error::Configuration};
	}
	if (!(std::isfinite(o.offset) && o.ray.minDistance >= 0 && o.ray.maxDistance >= o.ray.minDistance
		  && std::isfinite(o.ray.maxDistance)))
		return {Error::Configuration};
	return {};
}

Status ProjectionSurface::ProjectVertices(const Points& source, const Points& normals, const std::vector<float>& mask, const PathOptions& o, Points& result) const {
	if (!tree)
		return {Error::MissingSurface};
	if ((!mask.empty() && mask.size() != source.size()) || (o.direction == Direction::SourceNormal && normals.size() != source.size()))
		return {Error::Count};
	if (auto status = ValidateProjection(o); !status)
		return status;
	if (o.direction == Direction::None || ((o.direction == Direction::Model || o.direction == Direction::Lattice) && (!Valid(o.axis) || o.axis.IsZero())))
		return {Error::Configuration};

	Points projected = source;
	for (size_t i = 0; i < source.size(); ++i) {
		if (!Valid(source[i]))
			return {Error::Nonfinite, i};
		float m = mask.empty() ? 0 : mask[i];
		if (!(m >= 0 && m <= 1))
			return {Error::Weight, i};
		if (m == 1)
			continue;
		// An isolated vertex or opposing incident faces have no cast direction.
		// Treat this vertex as a miss without discarding the other shapes.
		if (o.direction == Direction::SourceNormal && normals[i].IsZero())
			continue;
		Vector3 normal;
		auto status = Project(projected[i], normal, o, normals, i);
		if (status.error == Error::Miss)
			continue;
		if (!status)
			return status;
		if (m > 0)
			projected[i] = projected[i] * (1 - m) + source[i] * m;
	}
	result.swap(projected);
	return {};
}

Status ProjectionSurface::Project(Vector3& position, Vector3& normal, const PathOptions& o, const Points& normals, size_t i) const {
	Vector3 point, d = o.axis;
	if (o.direction == Direction::ReferenceNormal || o.direction == Direction::Nearest) {
		if (!Closest(position, float(std::min(double(std::numeric_limits<float>::max()), o.ray.maxDistance)), point, normal))
			return {Error::Miss, i};
		d = normal;
	}
	if (o.direction == Direction::Nearest) {
		auto delta = position - point;
		float distance = delta.length();
		if (!std::isfinite(distance) || distance > o.ray.maxDistance || distance < o.ray.minDistance || (o.ray.side == AABBTree::RaySide::Front && delta.dot(d) < 0)
			|| (o.ray.side == AABBTree::RaySide::Back && delta.dot(d) > 0))
			return {Error::Miss, i};
	}
	else {
		if (o.direction == Direction::Lattice)
			d = o.cageRotation * d;
		if (o.direction == Direction::SourceNormal)
			d = normals[i];
		if (!Valid(d) || d.IsZero())
			return {Error::Configuration, i};
		auto hit = tree->NearestRayHit(position, d, o.ray);
		if (!hit)
			return {Error::Miss, i};
		point = hit->point;
		normal = hit->normal;
	}
	position = point + normal * o.offset;
	return Valid(position) ? Status{} : Status{Error::Nonfinite, i};
}

Status SectionPath::Relax(const PathOptions& o, PathReport& r) {
	// A distant pin can put the entire height change into a single tiny edge.
	// Spread large jumps over free stations before local length sweeps.
	if (o.iterations)
		for (int sign : {1, -1}) {
			for (size_t anchor = 0; anchor < path.size(); ++anchor) {
				if (stations[anchor].weight != 1)
					continue;
				if ((sign < 0 && anchor == 0) || (sign > 0 && anchor + 1 == path.size()))
					continue;
				auto first = anchor + sign;
				if (stations[first].weight == 1)
					continue;
				auto edge = path[anchor] - path[first];
				float length = edge.length(), spacing = stations[std::max(anchor, first)].spacing;
				if (!std::isfinite(length))
					return {Error::Nonfinite, anchor};
				if (length <= 2 * spacing)
					continue;
				Vector3 forward;
				if (first + sign < path.size())
					forward = path[first + sign] - path[first];
				auto shift = Unit(forward) ? edge + forward * spacing : edge * (1 - spacing / length);
				float distance = 0;
				for (size_t i = first; i < path.size() && stations[i].weight < 1; i += sign) {
					distance += stations[std::max(i, i - sign)].spacing;
					if (distance >= 4 * length)
						break;

					path[i] += shift * ((1 - distance / (4 * length)) * (1 - stations[i].weight));
				}
			}
		}
	// With one fixed end, finish each sweep pair moving away from it.
	bool startBackward = stations.front().weight == 1 && stations.back().weight != 1;
	bool fixed = std::all_of(stations.begin(), stations.end(), [](const Station& s) { return s.weight == 1; });
	for (unsigned pass = 0;; ++pass) {
		float length = 0, rest = 0;
		r.maxStretch = 0;
		for (size_t i = 1; i < path.size(); ++i) {
			float d = path[i].DistanceTo(path[i - 1]), spacing = stations[i].spacing;
			if (!(d > 0) || !std::isfinite(d))
				return {Error::Path, i};
			length += d;
			rest += spacing;
			r.maxStretch = std::max(r.maxStretch, std::abs(d / spacing - 1));
		}
		r.strain = length / rest - 1;
		if (!std::isfinite(r.strain) || !std::isfinite(r.maxStretch))
			return {Error::Nonfinite};
		r.iterations = pass;
		if (fixed || pass == o.iterations || r.maxStretch <= o.strainTolerance)
			return {};
		// Alternate sweep direction. A weak tether retains the projected guide.
		for (size_t i = 0; i < path.size(); ++i) {
			// Do not pull a tapered pin transition back into the original jump.
			if (stations[i].weight == 1)
				continue;
			auto delta = stations[i].goal - path[i];
			float spacing = stations[std::max(i, size_t(1))].spacing;
			// Cap the pull near a pin and let it decay beyond one rest spacing.
			float ratio = spacing / std::max(spacing, delta.length());
			path[i] += delta * (.02f * ratio * ratio);
		}
		for (size_t j = 1; j < path.size(); ++j) {
			size_t i = (pass % 2 != startBackward) ? path.size() - j : j;
			auto edge = path[i] - path[i - 1];
			float a = 1 - stations[i - 1].weight, b = 1 - stations[i].weight;
			if (a + b == 0)
				continue;
			float d = edge.length();
			if (!(d > 0))
				return {Error::Path, i};
			auto correction = edge * ((1 - stations[i].spacing / d) / (a + b));
			if (a > 0)
				path[i - 1] += correction * a;
			if (b > 0)
				path[i] -= correction * b;
		}
	}
}

void SectionPath::Inspect(const ProjectionSurface& body, const PathOptions& o, PathReport& r) const {
	auto sample = [&](Vector3 p) {
		Vector3 q, n;
		if (!body.Closest(p, o.radius, q, n)) {
			++r.ambiguous;
			return;
		}
		auto delta = p - q;
		float gap = delta.dot(n);
		if (!std::isfinite(gap) || gap * gap < .25f * delta.dot(delta)) {
			++r.ambiguous;
			return;
		}
		r.minGap = std::min(r.minGap, gap);
		if (gap < -o.distanceTolerance)
			++r.penetrations;
		else if (std::abs(gap) <= o.distanceTolerance)
			++r.contacts;
		else
			++r.clear;
	};
	for (auto p : scratch)
		sample(p);
	for (auto f : triangles)
		sample((scratch[f.p1] + scratch[f.p2] + scratch[f.p3]) / 3.f);
}

Status SectionPath::Evaluate(const Points& guide,
							 const Points& goals,
							 const std::vector<float>& weights,
							 const ProjectionSurface* body,
							 const Points& normals,
							 const PathOptions& o,
							 Points& result,
							 PathReport& report) {
	if (stations.empty() || guide.size() != local.size() || (!weights.empty() && (weights.size() != guide.size() || goals.size() != guide.size()))
		|| (o.direction == Direction::SourceNormal && normals.size() != stations.size()))
		return {Error::Count};
	if (auto status = ValidateProjection(o); !status)
		return status;
	if ((o.direction != Direction::None || o.clearance) && (!body || !body->tree))
		return {Error::MissingSurface};
	if (!(o.strainTolerance > 0 && std::isfinite(o.strainTolerance) && o.distanceTolerance > 0 && std::isfinite(o.distanceTolerance) && o.alignment >= 0 && o.alignment <= 1
		  && o.twist >= 0 && o.twist <= 1 && o.radius > 0 && std::isfinite(o.radius))
		|| o.iterations > 1024)
		return {Error::Configuration};
	auto weight = [&](size_t j) { return weights.empty() ? 0.f : weights[j]; };
	for (size_t j = 0; j < guide.size(); ++j) {
		float w = weight(j);
		if (!(w >= 0 && w <= 1))
			return {Error::Weight, j};
		if (!Valid(guide[j]) || (w > 0 && !Valid(goals[j])))
			return {Error::Nonfinite, j};
	}
	auto guided = [&](size_t j) {
		float w = weight(j);
		return w == 0 ? guide[j] : w == 1 ? goals[j] : guide[j] * (1 - w) + goals[j] * w;
	};
	PathReport r;
	for (size_t i = 0; i < stations.size(); ++i) {
		auto& s = stations[i];
		auto j = s.section.contact;
		s.weight = weight(j);

		path[i] = guide[j];
		s.normal = {};
		if (s.weight == 1)
			path[i] = goals[j];
		else if (o.direction != Direction::None) {
			if (auto status = body->Project(path[i], s.normal, o, normals, i); !status)
				return status;
			if (s.weight > 0)
				path[i] = path[i] * (1 - s.weight) + goals[j] * s.weight;
		}
		else
			path[i] = guided(j);
		if (!Valid(path[i]))
			return {Error::Nonfinite, i};
		s.goal = path[i];
	}
	if (auto status = Relax(o, r); !status)
		return status;
	scratch.resize(local.size());
	Vector3 previousGuide, previousWidth;
	for (size_t i = 0; i < stations.size(); ++i) {
		auto& s = stations[i];
		const auto& section = s.section;
		auto& t = s.tangent;
		auto landmark = [&](size_t j) { return weight(j) == 1 ? goals[j] : guide[j]; };
		Vector3 w;
		if (!Tangent(path, i, t) || (i && t.dot(stations[i - 1].tangent) <= -0.999999f))
			return {Error::Path, i};
		if (!i || o.twist > 0) {
			w = landmark(section.right) - landmark(section.left);
			if (!Transverse(w, t))
				return {Error::Path, i};
			s.width = w;
		}
		if (i && o.twist != 1) {
			auto& prev = stations[i - 1];
			s.width = previousWidth;
			if (!Transport(s.width, prev.tangent, t) || (o.twist > 0 && !Transport(previousGuide, prev.tangent, t)))
				return {Error::Path, i};
			if (o.twist > 0 && o.twist < 1 && previousGuide.dot(w) < -.999999f)
				return {Error::Path, i};
			if (o.twist > 0)
				s.width = Roll(s.width, t, Angle(previousGuide, w, t) * o.twist);
		}
		previousGuide = w;
		previousWidth = s.width;
		if (o.alignment > 0 && s.weight < 1) {
			auto n = s.normal;
			if (!Transverse(n, t) || n.dot(t.cross(s.width)) < -.95f)
				++r.orientationConflicts;
			else
				s.width = Roll(s.width, t, Angle(t.cross(s.width), n, t) * o.alignment);
		}
		if (!Transverse(s.width, t))
			return {Error::Path, i};
		if (i && s.width.dot(stations[i - 1].width) < 0)
			++r.orientationConflicts;
		Matrix3 frame = Matrix3(t, s.width, t.cross(s.width)).Transpose();
		r.goalError = std::max(r.goalError, path[i].DistanceTo(s.goal));
		for (auto j : section.members) {
			auto p = path[i] + frame * local[j];
			float influence = weight(j);
			if (influence == 1) {
				r.shapeConflict = std::max(r.shapeConflict, p.DistanceTo(goals[j]));
				p = goals[j];
			}
			else if (influence > 0 && j != section.contact) {
				r.shapeConflict = std::max(r.shapeConflict, p.DistanceTo(goals[j]) * influence);
				p = p * (1 - influence) + goals[j] * influence;
			}
			if (!Valid(p))
				return {Error::Nonfinite, j};
			scratch[j] = p;
		}
	}
	if (!std::isfinite(r.goalError) || !std::isfinite(r.shapeConflict))
		return {Error::Nonfinite};
	// A preserved section can still collapse the strip connecting it to its neighbor.
	for (size_t i = 0; i < triangles.size(); ++i) {
		float area = TwiceArea(scratch, triangles[i]);
		if (!std::isfinite(area))
			return {Error::Nonfinite, i};
		if (area <= restArea[i] * .01f || area >= restArea[i] * 100)
			++r.distortedFaces;
	}
	r.clearanceChecked = o.clearance;
	if (o.clearance)
		Inspect(*body, o, r);
	r.unresolved = r.distortedFaces || r.maxStretch > o.strainTolerance || r.goalError > o.distanceTolerance || r.shapeConflict > o.distanceTolerance || r.penetrations
				   || r.ambiguous || r.orientationConflicts;
	result.swap(scratch);
	report = r;
	return {};
}
} // namespace AdaptiveShrinkwrap
