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
	if (mesh.nTris <= 0 || mesh.nVerts <= 0 || !mesh.tris || !mesh.verts)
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

static bool MeshChanges(const Mesh& mesh, const Faces& faces, const Points& source, const Points& result, UndoStateShape& change) {
	auto current = ReadMesh(mesh, 1);
	if (current.vertices != source || current.faces != faces || result.size() != source.size())
		return false;
	change.shapeName = mesh.shapeName;
	for (int i = 0; i < mesh.nVerts; ++i) {
		// Transform only the displacement so untouched local coordinates stay exact.
		auto p = mesh.verts[i] + mesh.xformModelToMesh.ApplyTransformToDiff(result[i] - source[i]);
		if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
			return false;
		if (p != mesh.verts[i]) {
			change.pointStartState[i] = mesh.verts[i];
			change.pointEndState[i] = p;
		}
	}
	return true;
}

bool ProjectionBatch::Add(const Mesh& mesh) {
	if (std::any_of(targets.begin(), targets.end(), [&](const Target& t) { return t.name == mesh.shapeName; }))
		return false;
	if (!mesh.verts || !mesh.tris || mesh.nVerts <= 0 || mesh.nTris <= 0)
		return false;
	Target target;
	target.name = mesh.shapeName;
	target.source = ReadMesh(mesh, 1);
	const auto& points = target.source.vertices;
	target.normals.resize(points.size());
	for (auto f : target.source.faces) {
		if (std::max({f.p1, f.p2, f.p3}) >= points.size())
			return false;
		auto n = f.trinormal(points.data());
		for (auto i : {f.p1, f.p2, f.p3})
			target.normals[i] += n;
	}
	for (auto& n : target.normals)
		if (!n.IsZero())
			n.Normalize();
	if (mesh.mask)
		target.mask.assign(mesh.mask.get(), mesh.mask.get() + mesh.nVerts);
	targets.push_back(std::move(target));
	results.clear();
	return true;
}

Status ProjectionBatch::Project(const ProjectionSurface& body, const PathOptions& options, float influence, bool preserveShape) {
	if (!(influence >= 0 && influence <= 1))
		return {Error::Weight};
	std::vector<Points> next(targets.size());
	for (size_t i = 0; i < targets.size(); ++i) {
		const auto& t = targets[i];
		if (preserveShape) {
			if (influence != 1)
				return {Error::Configuration};
			if (auto status = body.ProjectStrap(t.source, t.mask, options, next[i]); !status)
				return status;
			continue;
		}
		if (auto status = body.ProjectVertices(t.source.vertices, t.normals, t.mask, options, next[i]); !status)
			return status;
		if (influence < 1) {
			for (size_t j = 0; j < next[i].size(); ++j) {
				const auto& p = t.source.vertices[j];
				next[i][j] = p + (next[i][j] - p) * influence;
			}
		}
	}
	results.swap(next);
	return {};
}

bool ProjectionBatch::Changes(const std::vector<Mesh*>& meshes, std::vector<UndoStateShape>& changes) const {
	if (meshes.size() != targets.size() || results.size() != targets.size())
		return false;
	std::vector<UndoStateShape> next;
	for (size_t i = 0; i < targets.size(); ++i) {
		const auto& t = targets[i];
		auto mesh = meshes[i];
		if (!mesh || mesh->shapeName != t.name || !MeshChanges(*mesh, t.source.faces, t.source.vertices, results[i], next.emplace_back()))
			return false;
		if (next.back().pointStartState.empty())
			next.pop_back();
	}
	changes.swap(next);
	return true;
}

bool Session::Changes(const Mesh& mesh, const Faces& faces, UndoStateShape& change) const {
	return MeshChanges(mesh, faces, cage.Rest(), Result(), change);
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

Status Session::Evaluate(Preview preview, float strength, const Surface& reference, const ProjectionSurface* body, PathOptions options,
						 const std::vector<float>& mask) {
	if (!mask.empty() && mask.size() != cage.Rest().size())
		return {Error::Count};
	for (size_t i = 0; i < mask.size(); ++i)
		if (!(mask[i] >= 0 && mask[i] <= 1))
			return {Error::Weight, i};
	// Mask the complete displacement, even when attachments or the path move
	// a vertex independently of the cage. Always start from the captured rest pose.
	auto publish = [&]() -> Status {
		if (!mask.empty())
			return Blend(result, cage.Rest(), mask);
		return {};
	};
	if (auto status = cage.Evaluate(guide, strength); !status)
		return status;
	if (preview == Preview::Cage) {
		result.swap(guide);
		return publish();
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
		if (auto status = path.Evaluate(guide, goals, weights, body, normals, options, result, report); !status)
			return status;
		return publish();
	}
	if (auto status = Blend(guide, goals, weights); !status)
		return status;
	result.swap(guide);
	return publish();
}
} // namespace AdaptiveShrinkwrap
