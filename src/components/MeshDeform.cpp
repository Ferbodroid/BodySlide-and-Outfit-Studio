/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#include "MeshDeform.h"
#include "MeshDeformInternal.h"

#include <algorithm>

using namespace nifly;

namespace MeshDeform {

namespace detail {
Topology BuildTopology(const std::vector<Vector3>& verts, const std::vector<Triangle>& tris, float weldDistance, const MeshAnalysis::WeldGroups* welds) {
	Topology topology;
	const size_t count = verts.size();
	topology.neighbors.resize(count);
	for (auto& tri : tris) {
		if (!ValidTriangle(tri, count))
			continue;
		const int corners[3] = {tri.p1, tri.p2, tri.p3};
		for (int a = 0; a < 3; a++)
			for (int b = 0; b < 3; b++)
				if (a != b)
					topology.neighbors[corners[a]].push_back(corners[b]);
	}

	// Sorted, so the sums of the smoothing don't depend on the order of the triangles
	for (auto& list : topology.neighbors) {
		std::sort(list.begin(), list.end());
		list.erase(std::unique(list.begin(), list.end()), list.end());
	}

	topology.welds = welds ? *welds : MeshAnalysis::CoincidentGroups(verts, weldDistance);
	topology.weldOf.assign(count, -1);
	for (size_t g = 0; g < topology.welds.size(); g++)
		for (int v : topology.welds[g])
			topology.weldOf[v] = static_cast<int>(g);
	return topology;
}
} // namespace detail

using namespace detail;

UntangleResult UntangleFlips(const std::vector<Vector3>& before,
							 std::vector<Vector3>& after,
							 const std::vector<Triangle>& tris,
							 const std::vector<float>* freedom,
							 const UntangleOptions& options) {
	UntangleResult result;
	const size_t count = before.size();
	if (count == 0 || after.size() != count)
		return result;

	std::vector<size_t> flipped = MeshAnalysis::FlippedTriangles(before, after, tris);
	result.flippedBefore = result.flippedAfter = flipped.size();
	if (flipped.empty())
		return result;

	const Topology topology = BuildTopology(before, tris, options.weldDistance);
	auto freedomOf = [freedom](size_t i) { return freedom && i < freedom->size() ? std::clamp((*freedom)[i], 0.0f, 1.0f) : 1.0f; };
	const float strength = std::clamp(options.strength, 0.01f, 1.0f);
	const int iterations = std::max(options.iterations, 1);

	std::vector<Vector3> change(count);
	for (size_t i = 0; i < count; i++)
		change[i] = after[i] - before[i];

	std::vector<Vector3> current = after;
	std::vector<Vector3> best = after;
	size_t bestCount = flipped.size();

	// A locked seam copy pins its entire group in every repair ring.
	std::vector<bool> locked(count);
	if (freedom) {
		for (size_t i = 0; i < count; ++i)
			locked[i] = freedomOf(i) <= 0;
		for (const auto& seam : topology.welds)
			if (std::any_of(seam.begin(), seam.end(), [&](int i) { return locked[i]; }))
				for (int i : seam)
					locked[i] = true;
	}

	for (int ring = 1; ring <= std::max(options.maxRings, 1) && !flipped.empty(); ring++) {
		// The corners of the flipped triangles and the rings of neighbors around them, with their seam copies
		std::vector<char> inRegion(count, 0);
		std::vector<int> layer;
		auto add = [&](int v) {
			if (inRegion[v])
				return;
			const int group = topology.weldOf[v];
			if (group < 0) {
				inRegion[v] = 1;
				layer.push_back(v);
				return;
			}
			for (int copy : topology.welds[group]) {
				inRegion[copy] = 1;
				layer.push_back(copy);
			}
		};
		for (size_t t : flipped) {
			add(tris[t].p1);
			add(tris[t].p2);
			add(tris[t].p3);
		}
		for (int r = 0; r < ring; r++) {
			std::vector<int> previous;
			previous.swap(layer);
			for (int v : previous)
				for (int neighbor : topology.neighbors[v])
					add(neighbor);
		}

		std::vector<int> region;
		for (size_t i = 0; i < count; i++)
			if (inRegion[i] && !locked[i])
				region.push_back(static_cast<int>(i));
		if (region.empty())
			break;

		// The change of the region relaxes towards the average of its neighbors, the vertices around it hold it in place
		std::vector<Vector3> next = change;
		for (int it = 0; it < iterations; it++) {
			for (int v : region) {
				const auto& neighbors = topology.neighbors[v];
				if (neighbors.empty())
					continue;
				Vector3 average;
				for (int neighbor : neighbors)
					average += change[neighbor];
				average /= static_cast<float>(neighbors.size());
				next[v] = change[v] + (average - change[v]) * (strength * freedomOf(v));
			}
			AverageWelds(topology, region, next);
			for (int v : region)
				change[v] = next[v];

			// Stop as soon as nothing is flipped, so the fix changes no more than it has to
			if ((it + 1) % 10 == 0 || it + 1 == iterations) {
				for (int v : region)
					current[v] = before[v] + change[v];
				if (MeshAnalysis::CountFlippedTriangles(before, current, tris) == 0)
					break;
			}
		}

		for (int v : region)
			current[v] = before[v] + change[v];
		flipped = MeshAnalysis::FlippedTriangles(before, current, tris);
		if (flipped.size() < bestCount) {
			bestCount = flipped.size();
			best = current;
			result.rings = ring;
		}
	}

	if (bestCount >= result.flippedBefore)
		return result;

	for (size_t i = 0; i < count; i++) {
		const float move = best[i].DistanceTo(after[i]);
		if (move > 1e-6f) {
			result.movedVertices++;
			result.maxMove = std::max(result.maxMove, move);
		}
	}
	after = best;
	result.flippedAfter = bestCount;
	return result;
}

std::vector<Vector3> FollowDeltas(const std::vector<Vector3>& bodyVerts,
								  const std::vector<Triangle>& bodyTris,
								  const std::vector<Vector3>& bodyDeltas,
								  const std::vector<Vector3>& points,
								  const std::vector<Triangle>& pointTris,
								  float radius) {
	std::vector<Vector3> deltas(points.size());
	if (bodyVerts.empty() || bodyDeltas.size() != bodyVerts.size() || radius <= 0.0f)
		return deltas;

	std::vector<MeshAnalysis::SurfacePoint> closest = MeshAnalysis::ClosestSurfacePoints(bodyVerts, bodyTris, points, radius);
	for (size_t p = 0; p < points.size(); p++) {
		const MeshAnalysis::SurfacePoint& hit = closest[p];
		if (hit.triangle < 0 || static_cast<size_t>(hit.triangle) >= bodyTris.size())
			continue;
		const Triangle& tri = bodyTris[hit.triangle];
		if (!ValidTriangle(tri, bodyVerts.size()))
			continue;

		// Full motion up to three quarters of the radius from the body, fading out to none at the radius
		const float t = std::clamp((hit.distance - radius * 0.75f) / (radius * 0.25f), 0.0f, 1.0f);
		const float fade = 1.0f - t * t * (3.0f - 2.0f * t);
		deltas[p] = (bodyDeltas[tri.p1] * hit.u + bodyDeltas[tri.p2] * hit.v + bodyDeltas[tri.p3] * hit.w) * fade;
	}

	// Smoothed over the points' own mesh, so a piece that sits partly on the body and partly away from it, like a cup
	// that tents over the breast, moves as a whole instead of crumpling
	if (!pointTris.empty()) {
		const Topology topology = BuildTopology(points, pointTris, 1e-4f);
		std::vector<int> all(points.size());
		for (size_t i = 0; i < points.size(); i++)
			all[i] = static_cast<int>(i);
		std::vector<Vector3> next = deltas;
		for (int pass = 0; pass < 2; pass++) {
			for (size_t v = 0; v < points.size(); v++) {
				const auto& neighbors = topology.neighbors[v];
				if (neighbors.empty())
					continue;
				Vector3 average;
				for (int neighbor : neighbors)
					average += deltas[neighbor];
				average /= static_cast<float>(neighbors.size());
				next[v] = deltas[v] + (average - deltas[v]) * 0.5f;
			}
			AverageWelds(topology, all, next);
			deltas = next;
		}
	}

	Clearance(bodyVerts, bodyTris, bodyDeltas, radius).Restore(points, deltas, false);
	return deltas;
}

} // namespace MeshDeform
