/*
BodySlide and Outfit Studio
See the included LICENSE file
*/
#include "ShrinkwrapSession.h"
#include "Mesh.h"
#include "UndoState.h"
#include <algorithm>
#include <cmath>

namespace AdaptiveShrinkwrap {
Surface ReadMesh(const Mesh& mesh, uint64_t key) {
	Surface s;
	s.key = key;
	if (mesh.nTris <= 0 || mesh.nVerts <= 0)
		return s;
	s.faces.assign(mesh.tris.get(), mesh.tris.get() + mesh.nTris);
	s.vertices.reserve(mesh.nVerts);
	for (int i = 0; i < mesh.nVerts; ++i)
		s.vertices.push_back(mesh.xformMeshToModel.ApplyTransform(mesh.verts[i]));
	return s;
}

Surface ReadReference(const Mesh& mesh, uint64_t key) {
	auto s = ReadMesh(mesh, key);
	// A zero-area face has no projection normal. Drop it only from the
	// temporary query geometry, retaining vertex IDs and all valid winding.
	auto& faces = s.faces;
	faces.erase(std::remove_if(faces.begin(),
							   faces.end(),
							   [&](const nifly::Triangle& f) { return std::max({f.p1, f.p2, f.p3}) < s.vertices.size() && f.trinormal(s.vertices) == Vector3{}; }),
				faces.end());
	return s;
}

bool Session::Changes(const Mesh& mesh, const Faces& faces, UndoStateShape& change) const {
	auto current = ReadMesh(mesh, 1);
	if (current.vertices != cage.Rest() || current.faces != faces || Result().size() != current.vertices.size())
		return false;
	change.shapeName = mesh.shapeName;
	for (int i = 0; i < mesh.nVerts; ++i) {
		auto p = Local(i, mesh.verts[i], mesh.xformModelToMesh);
		if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
			return false;
		if (p != mesh.verts[i]) {
			change.pointStartState[i] = mesh.verts[i];
			change.pointEndState[i] = p;
		}
	}
	return true;
}

Status Session::Place(const Grid& placement, const Points& rest) {
	if (!cage.Rest().empty() && &rest != &cage.Rest() && rest != cage.Rest())
		return {Error::Configuration};
	if (auto status = cage.ResetGrid(placement, rest); !status)
		return status;
	grid = placement;
	sections.clear();
	path = {};
	normals.clear();
	result = cage.Rest();
	return {};
}

Status Session::Bind(Region& region, const Surface& reference, float distance) {
	Points points;
	for (auto i : region.indices) {
		if (i >= cage.Rest().size())
			return {Error::Membership, i};
		points.push_back(cage.Rest()[i]);
	}
	return region.binding.BindClosest(reference, points, distance);
}

Status Session::Slice(const Faces& faces, int length, int depth, int sign, int count) {
	const auto& rest = cage.Rest();
	if (length < 0 || length > 2 || depth < 0 || depth > 2 || depth == length || (sign != 1 && sign != -1) || count < 2 || size_t(count) > rest.size())
		return {Error::Configuration};
	const int width = 3 - length - depth;
	auto local = [&](size_t i) { return grid.rotation.Transpose() * (rest[i] - grid.center); };
	float lo = local(0)[length], hi = lo;
	for (size_t i = 1; i < rest.size(); ++i) {
		float x = local(i)[length];
		lo = std::min(lo, x);
		hi = std::max(hi, x);
	}
	if (!(hi > lo) || !std::isfinite(hi - lo))
		return {Error::Path};
	std::vector<Section> rows(count);
	for (size_t i = 0; i < rest.size(); ++i) {
		float t = (local(i)[length] - lo) / (hi - lo);
		rows[std::min(count - 1, int(t * count))].members.push_back(i);
	}
	Points source(count);
	for (auto& row : rows) {
		if (row.members.size() < 2)
			return {Error::Membership};
		auto bounds = std::minmax_element(row.members.begin(), row.members.end(), [&](size_t a, size_t b) { return local(a)[width] < local(b)[width]; });
		row.left = *bounds.first;
		row.right = *bounds.second;
		float mid = (local(row.left)[width] + local(row.right)[width]) * .5f;
		// Pick a central vertex on the requested contact side. Break ties by
		// transverse position, so alternating triangle order cannot flip sides.
		auto score = [&](size_t i) {
			auto p = local(i);
			return std::make_pair(std::abs(p[width] - mid) - sign * p[depth], p[width]);
		};
		row.contact = *std::min_element(row.members.begin(), row.members.end(), [&](size_t a, size_t b) { return score(a) < score(b); });
	}
	if (auto status = path.Prepare(rest, faces, rows); !status)
		return status;
	std::vector<int> contacts(rest.size(), -1);
	for (size_t i = 0; i < rows.size(); ++i)
		contacts[rows[i].contact] = int(i);
	for (auto f : faces) {
		auto n = f.trinormal(rest.data());
		for (auto j : {f.p1, f.p2, f.p3})
			if (contacts[j] >= 0)
				source[contacts[j]] += n;
	}
	for (auto& n : source)
		if (!n.IsZero())
			n.Normalize();
	normals.swap(source);
	sections.swap(rows);
	return {};
}

Status Session::Evaluate(Preview preview, float strength, const Surface& reference, const ProjectionSurface* body, PathOptions options) {
	if (auto status = cage.Evaluate(guide, strength); !status)
		return status;
	if (preview == Preview::Cage) {
		result.swap(guide);
		return {};
	}
	weights.assign(guide.size(), 0);
	goals.resize(guide.size());
	for (auto& region : regions) {
		if (region.weight == 0)
			continue;
		if (region.indices.size() != region.binding.Rest().size())
			return {Error::Count};
		if (region.rigid) {
			MeshAnalysis::SimilarityTransform fit;
			if (auto status = region.binding.Rigid(reference, fit); !status)
				return status;
			samples.clear();
			for (auto p : region.binding.Rest())
				samples.push_back(fit.Apply(p));
		}
		else if (auto status = region.binding.Follow(reference, samples, region.mode); !status)
			return status;
		for (size_t k = 0; k < samples.size(); ++k) {
			size_t i = region.indices[k];
			if (i >= weights.size() || weights[i] != 0)
				return {Error::Membership, i};
			weights[i] = region.weight;
			goals[i] = samples[k];
		}
	}
	if (preview == Preview::Sections) {
		options.cageRotation = grid.rotation;
		return path.Evaluate(guide, goals, weights, body, normals, options, result, report);
	}
	if (auto status = Blend(guide, goals, weights); !status)
		return status;
	result.swap(guide);
	return {};
}
} // namespace AdaptiveShrinkwrap
