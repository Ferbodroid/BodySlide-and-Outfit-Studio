/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#include "MeshDeform.h"
#include "ClippingFixer.h"
#include "utils/ParallelFor.h"
#include "utils/TriangleQuery.h"
#include "MeshAnalysis.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cfloat>
#include <cmath>
#include <functional>
#include <initializer_list>
#include <queue>
#include <unordered_map>
#include <unordered_set>

using namespace nifly;

namespace MeshDeform {

namespace {

bool ValidTriangle(const Triangle& tri, size_t count) {
	return tri.p1 < count && tri.p2 < count && tri.p3 < count;
}

// Neighbors of each vertex along the triangle edges, and the copies of vertices along split seams
struct Topology {
	std::vector<std::vector<int>> neighbors;
	std::vector<std::vector<int>> welds;
	std::vector<int> weldOf; // Index into welds, or -1
};

Topology BuildTopology(const std::vector<Vector3>& verts, const std::vector<Triangle>& tris, float weldDistance, const MeshAnalysis::WeldGroups* welds = nullptr) {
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

// Gives the copies of each seam vertex in the list their average, so seams don't open
template<typename T>
void AverageWelds(const Topology& topology, const std::vector<int>& vertices, std::vector<T>& values) {
	std::vector<char> done(topology.welds.size(), 0);
	for (int v : vertices) {
		const int group = topology.weldOf[v];
		if (group < 0 || done[group])
			continue;
		done[group] = 1;

		T sum = T();
		for (int copy : topology.welds[group])
			sum = sum + values[copy];
		const T average = sum * (1.0f / static_cast<float>(topology.welds[group].size()));
		for (int copy : topology.welds[group])
			values[copy] = average;
	}
}

// Vertices within a radius, by a grid of cells as large as the radius
class PointGrid {
public:
	PointGrid(const std::vector<Vector3>& inPoints, float inCell)
		: points(inPoints)
		, cell(std::max(inCell, 1e-4f)) {
		for (size_t i = 0; i < points.size(); i++)
			cells[Key(Cell(points[i].x), Cell(points[i].y), Cell(points[i].z))].push_back(static_cast<int>(i));
	}

	template<typename Visit>
	void ForEachWithin(const Vector3& p, float radius, Visit&& visit) const {
		const float radiusSq = radius * radius;
		const int64_t cx = Cell(p.x), cy = Cell(p.y), cz = Cell(p.z);
		const int64_t reach = static_cast<int64_t>(std::ceil(radius / cell));
		for (int64_t x = cx - reach; x <= cx + reach; x++)
			for (int64_t y = cy - reach; y <= cy + reach; y++)
				for (int64_t z = cz - reach; z <= cz + reach; z++) {
					auto it = cells.find(Key(x, y, z));
					if (it == cells.end())
						continue;
					for (int i : it->second) {
						const float distSq = p.DistanceSquaredTo(points[i]);
						if (distSq <= radiusSq)
							visit(i, std::sqrt(distSq));
					}
				}
	}

private:
	int64_t Cell(float value) const { return static_cast<int64_t>(std::floor(value / cell)); }
	static uint64_t Key(int64_t x, int64_t y, int64_t z) {
		return (static_cast<uint64_t>(x & 0x1FFFFF) << 42) | (static_cast<uint64_t>(y & 0x1FFFFF) << 21) | static_cast<uint64_t>(z & 0x1FFFFF);
	}

	const std::vector<Vector3>& points;
	float cell;
	std::unordered_map<uint64_t, std::vector<int>> cells;
};

} // namespace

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

static constexpr float MinContactOffset = 0.002f;

static float ContactDepth(float depth, float u) {
	return depth * (1.0f - std::exp(-u * u));
}

// Keep the continuous contact profile until the caller applies its pressure response.
static ContactMorph ComputeContactField(const std::vector<Vector3>& bodyVerts,
                                        const std::vector<Triangle>& bodyTris,
                                        const std::vector<Vector3>& coverVerts,
                                        const std::vector<Triangle>& coverTris,
                                        std::vector<Vector3>& normals,
                                        const ContactMorphOptions& options, float normalSign,
                                        const ContactSampling& sampling) {
	ContactMorph morph;
	auto* midpointSeeds = sampling.midpointSeeds;
	auto* origins = sampling.origins;
	const bool straps = sampling.thinFaces && sampling.thinFaces->size() == coverTris.size();
	std::vector<ContactOrigin> localOrigins;
	if (straps && !origins)
		origins = &localOrigins;
	if (midpointSeeds)
		midpointSeeds->clear();
	const size_t count = bodyVerts.size();
	if (origins)
		origins->assign(count, ContactOrigin{});
	morph.offsets.assign(count, 0.0f);
	morph.edgeDistance.assign(count, -FLT_MAX);
	if (count == 0 || coverVerts.empty() || coverTris.empty())
		return morph;

	const Topology topology = BuildTopology(bodyVerts, bodyTris, options.weldDistance, sampling.welds);
	std::vector<int> all(count);
	for (size_t i = 0; i < count; i++)
		all[i] = static_cast<int>(i);

	for (const Triangle& t : coverTris)
		if (!ValidTriangle(t, coverVerts.size()))
			return morph;

	// The direction the body moves in: its outward normals, smoothed so a small bump like a nipple moves back as a
	// whole instead of spreading out along its own normals
	normals = ClippingFixer::OutwardVertexNormals(bodyVerts, bodyTris, normalSign);
	AverageWelds(topology, all, normals);
	std::vector<Vector3> smoothed = normals;
	for (int pass = 0; pass < 10; pass++) {
		for (size_t v = 0; v < count; v++) {
			Vector3 sum = normals[v];
			for (int neighbor : topology.neighbors[v])
				sum += normals[neighbor];
			smoothed[v] = sum / static_cast<float>(topology.neighbors[v].size() + 1);
		}
		AverageWelds(topology, all, smoothed);
		normals.swap(smoothed);
	}
	for (auto& normal : normals)
		normal.Normalize();

	// Under the cover: close to its surface, which includes a margin of contactDistance around its edge where the
	// body barely moves, or with the cover right in front of it where the cover tents over the body, e.g. a cup
	// around the nipple. Copies of a seam vertex are covered together.
	const float contact = std::max(options.contactDistance, 1e-4f);
	const float tentReach = std::max(options.tentDistance, contact);
	// Use one tree for the contact distance, the clearance for bulges and Shrinkwrap's ray query.
	const float reachToCover = std::max(tentReach, contact + options.bulge);
	TriangleQuery tree(coverVerts, coverTris);
	AABBTree::RayOptions ray;
	ray.maxDistance = tentReach;
	std::vector<float> distanceToCover(count, FLT_MAX);
	std::vector<unsigned char> covered(count);
	ParallelFor(count, 256, [&](size_t begin, size_t end) {
		for (size_t i = begin; i < end; i++) {
			Vector3 point = bodyVerts[i], closest;
			uint32_t facet = 0;
			if (!tree.Closest(point, reachToCover, facet, closest))
				continue;
			const float gap = point.DistanceTo(closest);
			distanceToCover[i] = gap;
			if (gap > contact) {
				if (gap > tentReach)
					continue;
				const auto hit = tree.NearestRayHit(point, normals[i], ray);
				if (!hit)
					continue;
				facet = hit->facet;
			}
			covered[i] = 1;
			if (origins)
				(*origins)[i] = {static_cast<int>(facet), static_cast<int>(i)};
		}
	});
	for (const auto& group : topology.welds) {
		auto hit = std::find_if(group.begin(), group.end(), [&](int i) { return covered[i]; });
		if (hit == group.end())
			continue;
		for (int i : group) {
			if (origins && !covered[i])
				(*origins)[i] = (*origins)[*hit];
			covered[i] = 1;
		}
	}
	morph.covered = std::count(covered.begin(), covered.end(), 1);
	// A narrow strap can miss both ends of an edge even if another piece
	// has coarse contact. Test the samples subdivision will actually add.
	if (midpointSeeds) {
		midpointSeeds->assign(count, false);
		// Covered endpoints outside the cage cannot seed a patch. Their
		// shared midpoint may still have contact inside the cage.
		std::vector<unsigned char> clipped;
		if (sampling.inside) {
			clipped = covered;
			for (size_t i = 0; i < count; ++i)
				if (covered[i] && !sampling.inside(bodyVerts[i]))
					clipped[i] = 0;
		}
		const auto& seeded = sampling.inside ? clipped : covered;
		for (size_t i = 0; i < count; ++i) {
			if (seeded[i])
				continue;
			for (int j : topology.neighbors[i]) {
				if (static_cast<size_t>(j) <= i || seeded[j])
					continue;
				const auto mid = (bodyVerts[i] + bodyVerts[j]) * .5f;
				Vector3 closest;
				uint32_t facet = 0;
				if (!tree.Closest(mid, tentReach, facet, closest))
					continue;
				auto normal = normals[i] + normals[j];
				normal.Normalize();
				if ((!sampling.inside || sampling.inside(mid)) && (mid.DistanceTo(closest) <= contact || tree.NearestRayHit(mid, normal, ray)))
					(*midpointSeeds)[i] = (*midpointSeeds)[j] = true;
			}
		}
	}
	if (morph.covered == 0)
		return morph;

	// Distance along the surface to the edge of the covered area, which crosses the edges between covered and free
	// vertices halfway. Seam copies are neighbors at no distance.
	const float depthWidth = std::max(options.depthWidth, 1e-3f);
	const float bulgeWidth = std::max(options.bulgeWidth, 1e-3f);
	const float reach = std::max(depthWidth * 3.0f, bulgeWidth * 5.0f);
	std::vector<float> distance(count, FLT_MAX);
	using Entry = std::pair<float, int>;
	std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
	for (size_t a = 0; a < count; a++)
		for (int b : topology.neighbors[a])
			if (covered[a] != covered[b]) {
				const float half = bodyVerts[a].DistanceTo(bodyVerts[b]) * 0.5f;
				if (half < distance[a]) {
					distance[a] = half;
					if (origins && !covered[a])
						(*origins)[a] = (*origins)[b];
					queue.push({half, static_cast<int>(a)});
				}
			}
	// The first copy popped has the shortest distance for the whole seam.
	std::vector<bool> visitedSeam(topology.welds.size());
	while (!queue.empty()) {
		const float dist = queue.top().first;
		const int v = queue.top().second;
		queue.pop();
		if (dist > distance[v] || dist > reach)
			continue;

		auto relax = [&](int to, float length) {
			const float next = dist + length;
			if (next < distance[to]) {
				distance[to] = next;
				if (origins && !covered[to])
					(*origins)[to] = (*origins)[v];
				queue.push({next, to});
			}
		};
		for (int neighbor : topology.neighbors[v])
			relax(neighbor, bodyVerts[v].DistanceTo(bodyVerts[neighbor]));
		const int group = topology.weldOf[v];
		if (group >= 0 && !visitedSeam[group]) {
			visitedSeam[group] = true;
			for (int copy : topology.welds[group])
				relax(copy, 0.0f);
		}
	}

	// Sinks in under the cover, reaching the full depth inside
	for (size_t i = 0; i < count; i++) {
		const bool under = covered[i] != 0;
		const float dist = distance[i];
		morph.edgeDistance[i] = dist == FLT_MAX ? (under ? FLT_MAX : -FLT_MAX) : (under ? dist : -dist);
		if (under) {
			const float u = dist == FLT_MAX ? FLT_MAX : dist / depthWidth;
			morph.offsets[i] = u == FLT_MAX ? -options.depth : -ContactDepth(options.depth, u);
		}
	}

	// Swells out past the edge, as much as the covered body next to it sank: a thin strap that barely presses in
	// pushes little out
	if (options.depth > 0.0f && (options.bulge != 0.0f || straps)) {
		std::vector<int> coveredList;
		std::vector<Vector3> coveredVerts;
		for (size_t i = 0; i < count; i++)
			if (covered[i] != 0) {
				coveredList.push_back(static_cast<int>(i));
				coveredVerts.push_back(bodyVerts[i]);
			}
		// Far enough in to reach the depth the covered area has, not only its shallow edge
		const float nearRadius = (depthWidth + bulgeWidth) * 2.0f;
		const PointGrid grid(coveredVerts, nearRadius);
		// Estimate the local half-width from the deepest nearby contact.
		// A broad panel has deep neighbors even at its rim. A strap does not.
		std::vector<float> widths;
		if (straps) {
			widths.resize(count, depthWidth);
			for (int i : coveredList) {
				if (distance[i] >= depthWidth || !(*sampling.thinFaces)[(*origins)[i].face])
					continue;
				float width = distance[i];
				grid.ForEachWithin(bodyVerts[i], depthWidth, [&](int c, float) {
					width = std::max(width, distance[coveredList[c]]);
				});
				widths[i] = std::min(width, depthWidth);
			}
		}
		if (options.bulge != 0.0f) {
			// Workers read only covered offsets and write only uncovered offsets.
			ParallelForDynamic(count, 2048, 256, [&](size_t begin, size_t end) {
				for (size_t i = begin; i < end; i++) {
					if (covered[i] != 0 || distance[i] == FLT_MAX)
						continue;
					float sank = 0.0f;
					// Limit the strap's swell to its own contact width, so a
					// nearby panel cannot push the groove back out during smoothing.
					const float width = straps ? widths[(*origins)[i].sample] : depthWidth;
					if (width < depthWidth)
						sank = ContactDepth(options.depth, width / depthWidth);
					else
						grid.ForEachWithin(bodyVerts[i], nearRadius, [&](int c, float) { sank = std::max(sank, -morph.offsets[coveredList[c]]); });
					const float x = distance[i] / bulgeWidth;
					morph.offsets[i] = options.bulge * std::min(sank / options.depth, 1.0f) * x * x * std::exp(2.0f * (1.0f - x));
				}
			});
		}
		// Apply the same quarter-width profile as the lower cup after
		// computing the swell, fading it out as the contact gets wider.
		if (straps) {
			for (int i : coveredList) {
				if (widths[i] >= depthWidth)
					continue;
				const float u = 4 * distance[i] / depthWidth;
				const float target = -ContactDepth(options.depth, u);
				morph.offsets[i] += (target - morph.offsets[i]) * (1.0f - widths[i] / depthWidth);
			}
		}
	}

	// Smoothed over the surface, which rounds the turn at the edge
	std::vector<float> next = morph.offsets;
	for (int pass = 0; pass < options.smoothing; pass++) {
		for (size_t v = 0; v < count; v++) {
			const auto& neighbors = topology.neighbors[v];
			if (neighbors.empty())
				continue;
			float average = 0.0f;
			for (int neighbor : neighbors)
				average += morph.offsets[neighbor];
			average /= static_cast<float>(neighbors.size());
			next[v] = morph.offsets[v] + (average - morph.offsets[v]) * 0.5f;
		}
		AverageWelds(topology, all, next);
		morph.offsets = next;
	}

	// The swell only rises as far as the cover leaves room: none right next to it, where the cover's edge flares away
	// from the body and the body would push through between its vertices, all of it where the cover is far
	if (options.bulge > 0.0f) {
		for (size_t i = 0; i < count; i++)
			if (morph.offsets[i] > 0.0f && distanceToCover[i] <= contact + options.bulge)
				morph.offsets[i] = std::min(morph.offsets[i], std::max(distanceToCover[i] - contact, 0.0f));
	}

	return morph;
}

ContactMorph MakeContactMorph(const std::vector<Vector3>& bodyVerts,
							  const std::vector<Triangle>& bodyTris,
							  const std::vector<Vector3>& coverVerts,
							  const std::vector<Triangle>& coverTris,
							  const std::vector<float>* freedom,
							  const ContactMorphOptions& options, float normalSign,
							  const ContactSampling& sampling) {
	std::vector<Vector3> normals;
	auto morph = ComputeContactField(bodyVerts, bodyTris, coverVerts, coverTris, normals, options, normalSign, sampling);
	const size_t count = bodyVerts.size();
	morph.deltas.resize(count);
	if (!morph.covered)
		return morph;

	for (size_t i = 0; i < count; i++) {
		if (freedom && i < freedom->size())
			morph.offsets[i] *= std::clamp((*freedom)[i], 0.0f, 1.0f);
		// The faint tails of the smoothing far away aren't worth keeping as slider data
		if (std::fabs(morph.offsets[i]) < MinContactOffset)
			morph.offsets[i] = 0.0f;

		morph.deltas[i] = normals[i] * morph.offsets[i];
		morph.maxDepth = std::max(morph.maxDepth, -morph.offsets[i]);
		morph.maxBulge = std::max(morph.maxBulge, morph.offsets[i]);
	}
	return morph;
}

namespace {
// Six times the barycentric area per vertex. The common scale cancels
// in weighted averages and preserves the sampling kernel's existing weights.
std::vector<float> AreaWeights(const std::vector<Vector3>& verts, const std::vector<Triangle>& triangles) {
    std::vector<float> area(verts.size());
    for (const auto& t : triangles) {
        if (!ValidTriangle(t, verts.size()))
            continue;
        const float share = (verts[t.p2] - verts[t.p1]).cross(verts[t.p3] - verts[t.p1]).length();
        for (uint16_t i : {t.p1, t.p2, t.p3})
            area[i] += share;
    }
    return area;
}

float SmoothStep(float value) {
    const float t = std::clamp(value, 0.0f, 1.0f);
    return t * t * (3 - 2 * t);
}

std::string SegmentName(std::string bone) {
    std::transform(bone.begin(), bone.end(), bone.begin(), [](unsigned char c) { return std::tolower(c); });
    if (bone.compare(0, 4, "npc ") == 0)
        bone.erase(0, 4);
    return bone;
}

struct BreastRegion {
    std::vector<float> weights;
    size_t tip = 0;
    float radius = 0.0f;

    // Use the dense patch to locate the neighborhood, then find its outermost
    // point along the average surface normal. Do this only on the rest mesh.
    bool Locate(const std::vector<Vector3>& rest, const std::vector<float>& area, const std::vector<Vector3>& normals) {
        Vector3 center;
        float total = 0.0f, surface = 0.0f;
        for (size_t i = 0; i < weights.size(); i++) {
            if (weights[i] <= 0.1f || area[i] <= 1e-8f)
                continue;
            surface += area[i];
            center += rest[i] / area[i];
            total += 1.0f / area[i];
        }
        if (total <= 0.0f)
            return false;
        center /= total;
        radius = std::sqrt(surface / (6.0f * 6.28318530718f)); // Equivalent hemisphere
        Vector3 axis;
        for (size_t i = 0; i < weights.size(); i++)
            if (weights[i] > 0.1f && rest[i].DistanceTo(center) < 0.2f * radius)
                axis += normals[i] * area[i];

        // On a coarse or uniformly spaced mesh use the nearest weighted vertex.
        axis.Normalize();
        float best = -FLT_MAX;
        for (size_t i = 0; i < weights.size(); i++) {
            if (weights[i] <= 0.1f || area[i] <= 0.0f)
                continue;
            const Vector3 p = rest[i] - center;
            const float distance = p.length();
            const float score = distance < 0.1f * radius && !axis.IsZero(true) ? p.dot(axis) : -distance;
            if (score > best) {
                best = score;
                tip = i;
            }
        }
        // Taper into the chest wall, retaining a soft boundary at blended bones.
        for (size_t i = 0; i < weights.size(); i++) {
            const float distance = rest[i].DistanceTo(rest[tip]) / radius;
            weights[i] = SmoothStep(weights[i] * 2) * SmoothStep((1.35f - distance) / 0.75f);
        }
        return true;
    }
};
} // namespace

static bool ValidSurface(const ContactSurface& patch, size_t count) {
    if (patch.points.size() != patch.parents.size() || patch.triangles.empty())
        return false;
    for (auto edge : patch.parents)
        if (edge.p1 >= count || edge.p2 >= count)
            return false;
    for (const auto& t : patch.triangles)
        if (!ValidTriangle(t, patch.points.size()))
            return false;
    return true;
}

std::vector<Vector3> BreastDeltas(const std::vector<Vector3>& restBody,
                                  const std::vector<Vector3>& body,
                                  const std::vector<Triangle>& triangles,
                                  const MeshAnalysis::BoneWeightMap& weights,
                                  const std::vector<Vector3>& cover,
                                  const std::vector<Triangle>& coverTris,
                                  const ContactMorphOptions& options,
                                  const ContactSurface* patch,
                                  const Vector3& up,
                                  const ContactSampling& sampling) {
    if (patch && sampling.midpointSeeds)
        return {};
    auto* midpointSeeds = sampling.midpointSeeds;
    if (midpointSeeds)
        midpointSeeds->clear();
    if (patch && !ValidSurface(*patch, body.size()))
        return {};
    if (restBody.size() != body.size() || body.empty() || triangles.empty() || weights.empty())
        return {};
    for (const auto* points : {&restBody, &body, &cover})
        for (const auto& point : *points)
            if (!std::isfinite(point.length2()))
                return {};
    for (const auto& t : triangles)
        if (!ValidTriangle(t, body.size()))
            return {};
    std::array<BreastRegion, 2> sides;
    for (const auto& [name, values] : weights) {
        if (!values)
            continue;
        const std::string bone = SegmentName(name);
        if (bone.compare(0, 8, "l breast") != 0 && bone.compare(0, 8, "r breast") != 0)
            continue;
        auto& sums = sides[bone[0] == 'r'].weights;
        sums.resize(body.size());
        for (const auto& [id, value] : *values)
            if (id < body.size() && std::isfinite(value) && value > 0.0f)
                sums[id] += value;
    }
    if (sides[0].weights.empty() && sides[1].weights.empty())
        return {};

    const auto restArea = AreaWeights(restBody, triangles);
    const auto area = AreaWeights(body, triangles);
    // Keep falloff widths proportional to the breast size in the active preset.
    // Surface area changes with the square of the linear scale.
    float original = 0, current = 0;
    for (const auto& side : sides)
        for (size_t i = 0; i < side.weights.size(); i++) {
            original += restArea[i] * side.weights[i];
            current += area[i] * side.weights[i];
        }
    if (original <= 0 || current <= 0)
        return {};
    const float scale = std::clamp(std::sqrt(current / original), 0.5f, 2.0f);

    // Resolve narrow cup edges before the common body/follower smoothing pass.
    auto contact = options;
    contact.depthWidth *= 0.5f * scale;
    contact.bulgeWidth *= scale;
    contact.smoothing = 0;
    const auto& points = patch ? patch->points : body;
    const auto& faces = patch ? patch->triangles : triangles;
    std::vector<Vector3> contactNormals;
    const auto morph = ComputeContactField(points, faces, cover, coverTris, contactNormals, contact, patch ? patch->normalSign : 0.f, sampling);
    if (midpointSeeds)
        for (size_t i = 0; i < midpointSeeds->size(); ++i)
            if ((sides[0].weights.empty() || !sides[0].weights[i]) && (sides[1].weights.empty() || !sides[1].weights[i]))
                (*midpointSeeds)[i] = false;
    if (!morph.covered)
        return {};

    const auto fineArea = patch ? AreaWeights(points, faces) : std::vector<float>{};
    const auto& sampleArea = patch ? fineArea : area;
    std::vector<float> offsets(points.size());
    const auto restNormals = ClippingFixer::OutwardVertexNormals(restBody, triangles);
    const auto normals = ClippingFixer::OutwardVertexNormals(body, triangles);
    std::vector<Vector3> result;
    for (auto& side : sides) {
        if (!side.Locate(restBody, restArea, restNormals))
            continue;

        float surface = 0, covered = 0;
        Vector3 direction;
        for (size_t i = 0; i < body.size(); i++) {
            const float a = area[i] * side.weights[i];
            surface += a;
            if (restBody[i].DistanceTo(restBody[side.tip]) < 0.18f * side.radius)
                direction += normals[i] * a;
        }
        // Integrate contact on the patch, keeping the full anatomical area
        // and the direction of the tip independent of where the patch ends.
        auto weight = [&](size_t i) {
            if (!patch)
                return side.weights[i];
            const auto [a, b] = patch->parents[i];
            return .5f * (side.weights[a] + side.weights[b]);
        };
        for (size_t i = 0; i < points.size(); ++i)
            if (morph.edgeDistance[i] > 0)
                covered += sampleArea[i] * weight(i);
        if (surface <= 0 || covered <= 0)
            continue;
        direction.Normalize();
        const float press = std::clamp(surface / (3 * covered), 0.4f, 1.35f);
        // A narrow band carries more load at its edge than a full cup.
        // Fade this correction out between half and three-quarter coverage.
        const float strap = SmoothStep((0.75f - covered / surface) / 0.25f);
        auto restPoint = [&](size_t i) {
            return patch ? (restBody[patch->parents[i].p1] + restBody[patch->parents[i].p2]) * .5f : restBody[i];
        };

        // Unsupported straps displace less tissue. Do not redistribute a
        // suppressed bulge or extra local strap depth across the whole cup.
        float loss = 0, gain = 0;
        for (size_t i = 0; i < points.size(); i++) {
            offsets[i] = 0;
            const float tissue = weight(i);
            float offset = morph.offsets[i];
            if (tissue == 0 || offset == 0)
                continue;
            const float raw = offset * tissue;
            if (raw > 0)
                gain += sampleArea[i] * raw;
            if (strap > 0) {
                const float height = (restPoint(i) - restBody[side.tip]).dot(up) / side.radius;
                float supported;
                if (offset < 0 && height < 0 && -offset < options.depth) {
                    // Reach full depth over a quarter of the normal width on
                    // the underside. Blend depths directly, even for tiny contacts.
                    const float u = 4 * morph.edgeDistance[i] / std::max(contact.depthWidth, 1e-3f);
                    const float narrow = -ContactDepth(options.depth, u);
                    supported = offset + SmoothStep(-height / 0.5f) * (narrow - offset);
                }
                else if (offset < 0)
                    supported = offset * SmoothStep((0.8f - height) / 0.45f);
                else
                    supported = offset * tissue * SmoothStep((0.65f - height) / 0.45f);
                offset += strap * (supported - offset);
            }
            offset *= tissue * (offset < 0 ? press : 1.f);
            if (std::fabs(offset) < MinContactOffset)
                continue;
            offsets[i] = offset;
            if (offset < 0)
                loss += sampleArea[i] * std::min(-offset, -raw * press);
        }
        if (loss <= 0)
            continue;
        const float budget = loss * 0.75f * options.bulge / ContactMorphOptions().bulge;
        const float swell = gain > 0 ? std::min(1.0f, budget / gain) : 0.0f;
        // Keep fine detail moving along one direction near the tip.
        result.resize(points.size());
        for (size_t i = 0; i < points.size(); i++) {
            const float offset = offsets[i] > 0 ? offsets[i] * swell : offsets[i];
            if (std::fabs(offset) < MinContactOffset)
                continue;
            const float distance = restPoint(i).DistanceTo(restBody[side.tip]) / side.radius;
            const float blend = direction.IsZero(true) ? 0.0f : SmoothStep((0.25f - distance) / 0.12f);
            result[i] += (contactNormals[i] * (1 - blend) + direction * blend) * offset;
        }
    }
    return result;
}

namespace {
struct LimbWeights {
    std::vector<float> upper, lower;
};

// Group twist and auxiliary bones with the same segment, keeping opposite sides separate.
std::array<LimbWeights, 4> LimbGroups(const MeshAnalysis::BoneWeightMap& weights, size_t count) {
    std::array<LimbWeights, 4> groups;
    for (const auto& [name, values] : weights) {
        if (!values)
            continue;
        const std::string bone = SegmentName(name);
        if (bone.size() < 3 || (bone[0] != 'l' && bone[0] != 'r') || bone[1] != ' ')
            continue;
        const size_t side = bone[0] == 'l' ? 0 : 1;
        auto segment = [&](const char* text) { return bone.find(text, 2) != std::string::npos; };
        const bool arm = segment("upperarm") || segment("forearm");
        if (!arm && !segment("thigh") && !segment("calf"))
            continue;
        auto& group = groups[side + (arm ? 0 : 2)];
        auto& sums = segment(arm ? "upperarm" : "thigh") ? group.upper : group.lower;
        sums.resize(count);
        for (auto [id, weight] : *values)
            if (id < count)
                sums[id] += weight;
    }
    return groups;
}

struct LimbFrame {
    Vector3 center, axis, x, y;
    float radius = 0.0f;

    // Power iteration on the covariance, starting at the elbow or knee end so the
    // positive direction always points toward the shoulder or hip.
    bool Fit(const std::vector<Vector3>& verts, const LimbWeights& weights) {
        if (weights.upper.empty() || weights.lower.empty())
            return false;
        std::vector<Vector3> points;
        Vector3 distal;
        size_t count = 0;
        for (size_t i = 0; i < verts.size(); i++) {
            if (weights.upper[i] > 0.1f) {
                points.push_back(verts[i]);
                center += verts[i];
            }
            if (weights.lower[i] > 0.5f) {
                distal += verts[i];
                count++;
            }
        }
        if (points.size() < 3 || !count)
            return false;
        center /= points.size();
        axis = center - distal / count;
        for (auto& point : points)
            point -= center;
        for (int pass = 0; pass < 8; pass++) {
            Vector3 next;
            for (const auto& p : points)
                next += p * p.dot(axis);
            if (next.IsZero(true))
                return false;
            next.Normalize();
            axis = next;
        }
        x = axis.cross(std::abs(axis.z) < 0.9f ? Vector3(0, 0, 1) : Vector3(1, 0, 0));
        x.Normalize();
        y = axis.cross(x);
        std::vector<float> radii;
        for (const auto& p : points)
            radii.push_back(axis.cross(p).length());
        auto mid = radii.begin() + radii.size() / 2;
        std::nth_element(radii.begin(), mid, radii.end());
        radius = *mid;
        return radius > 1e-5f;
    }
};
} // namespace

std::vector<Vector3> CuffDeltas(const std::vector<Vector3>& restBody,
                               const std::vector<Vector3>& body,
                               const std::vector<Triangle>& triangles,
                               const MeshAnalysis::BoneWeightMap& weights,
                               const std::vector<Vector3>& restCover,
                               const std::vector<Vector3>& cover,
                               const ContactMorphOptions& options,
                               std::vector<bool>* limb,
                               const ContactSurface* patch,
                               bool thinStrap) {
    if (patch && !ValidSurface(*patch, body.size()))
        return {};
    if (restBody.size() != body.size() || restCover.size() != cover.size() || cover.empty() || triangles.empty() || weights.empty())
        return {};
    for (const auto* points : {&restBody, &body, &restCover, &cover})
        for (const auto& p : *points)
            if (!std::isfinite(p.length2()))
                return {};
    for (const auto& t : triangles)
        if (!ValidTriangle(t, body.size()))
            return {};

    const float reach = std::max(options.contactDistance, options.tentDistance);
    const auto rest = MeshAnalysis::ClosestSurfacePoints(restBody, triangles, restCover, reach);
    const auto active = MeshAnalysis::ClosestSurfacePoints(body, triangles, cover, options.contactDistance);
    const auto& points = patch ? patch->points : body;
    if (limb)
        limb->resize(points.size());
    std::vector<float> offsets(points.size());
    bool found = false;
    for (const auto& group : LimbGroups(weights, body.size())) {
        LimbFrame frame;
        if (!frame.Fit(restBody, group))
            continue;

        // Follow a sloping rim, including a folded or closed hem with no open mesh edge.
        constexpr int sectors = 16;
        auto angle = [&](const Vector3& p) {
            return (std::atan2(p.dot(frame.y), p.dot(frame.x)) / 6.28318530718f + 1.0f) * sectors;
        };
        auto onLimb = [&](const MeshAnalysis::SurfacePoint& hit) {
            if (hit.triangle < 0)
                return false;
            const auto& t = triangles[hit.triangle];
            return group.upper[t.p1] * hit.u + group.upper[t.p2] * hit.v + group.upper[t.p3] * hit.w > 0.1f;
        };
        std::array<float, sectors> rim, bottom;
        bottom.fill(FLT_MAX);
        rim.fill(-FLT_MAX);
        for (size_t i = 0; i < rest.size(); i++) {
            if (!onLimb(rest[i]))
                continue;
            const Vector3 p = restCover[i] - frame.center;
            const int sector = static_cast<int>(angle(p)) % sectors;
            const float height = p.dot(frame.axis);
            rim[sector] = std::max(rim[sector], height);
            if (thinStrap)
                bottom[sector] = std::min(bottom[sector], height);
        }
        bool complete = true;
        for (int s = 0; s < sectors; s++)
            if (rim[s] == -FLT_MAX || std::abs(rim[s] - rim[(s + 1) % sectors]) > frame.radius)
                complete = false;
        if (!complete)
            continue;

        // A weight boundary inside a long garment is not a hem. Check for fabric
        // continuing past it as well as contact on the current preset.
        std::array<bool, sectors> close{}, beyond{};
        for (size_t i = 0; i < cover.size(); i++) {
            const Vector3 p = restCover[i] - frame.center;
            const int s = static_cast<int>(angle(p)) % sectors;
            const float past = (p.dot(frame.axis) - rim[s]) / frame.radius;
            if (std::abs(past) < 0.5f && onLimb(active[i]))
                close[s] = true;
            if (past > 0.25f && past < 1.5f && frame.axis.cross(p).length() < 1.75f * frame.radius)
                beyond[s] = true;
        }
        if (std::count(close.begin(), close.end(), true) < sectors * 3 / 4 || std::count(beyond.begin(), beyond.end(), true) > sectors / 2)
            continue;

        // Two smooth lobes in units of local radius. Positive distance is inside
        // the garment. The free side swells toward the shoulder or hip only.
        auto lobe = [](float distance, float width) {
            const float t = std::max(0.0f, 1.0f - std::abs(distance) / std::max(width, 1e-4f));
            return t * t * (3.0f - 2.0f * t);
        };
        const ContactMorphOptions defaults;
        for (size_t i = 0; i < points.size(); i++) {
            // The arm also paints part of the ribs near the armpit. Require
            // majority influence from this segment, including its twist bones.
            const auto [u, v] = patch ? patch->parents[i] : Edge(i, i);
            if (group.upper[u] + group.upper[v] < 1.f)
                continue;
            if (limb)
                (*limb)[i] = true;
            const Vector3 p = (restBody[u] + restBody[v]) * .5f - frame.center;
            const float a = angle(p) - 0.5f;
            const int s = static_cast<int>(a);
            const float f = a - s;
            const float height = rim[s % sectors] * (1 - f) + rim[(s + 1) % sectors] * f;
            const float d = (height - p.dot(frame.axis)) / frame.radius;
            // A narrow band can end before the normal pressure peak. Keep
            // the groove between the rims without moving it on long sleeves.
            float peak = 0.3f;
            if (thinStrap) {
                const float low = bottom[s % sectors] * (1 - f) + bottom[(s + 1) % sectors] * f;
                peak = std::min(peak, (height - low) * .5f / frame.radius);
            }
            const float sink = lobe(d - peak, 0.5f * options.depthWidth / defaults.depthWidth);
            const float swell = lobe(d + 0.5f, 0.6f * options.bulgeWidth / defaults.bulgeWidth);
            const float offset = frame.radius * (0.12f * options.bulge / defaults.bulge * swell - 0.18f * options.depth / defaults.depth * sink);
            if (std::abs(offset) > std::abs(offsets[i]))
                offsets[i] = offset;
            if (offset < 0.0f)
                found = true;
        }
    }
    if (!found)
        return {};
    auto deltas = ClippingFixer::OutwardVertexNormals(points, patch ? patch->triangles : triangles, patch ? patch->normalSign : 0.f);
    for (size_t i = 0; i < points.size(); i++)
        deltas[i] *= offsets[i];
    return deltas;
}

struct ContactSampler::Data {
    float radius;
    std::vector<float> area;
    PointGrid grid;

    Data(const std::vector<Vector3>& body, const std::vector<Triangle>& tris, float r)
        : radius(r), area(AreaWeights(body, tris)), grid(body, r) {}
};

ContactSampler::ContactSampler(const std::vector<Vector3>& body, const std::vector<Triangle>& tris, float radius)
    : data(std::make_unique<Data>(body, tris, radius)) {}

ContactSampler::~ContactSampler() = default;

std::vector<Vector3> ContactSampler::Sample(const std::vector<Vector3>& deltas, const std::vector<Vector3>& points,
                                            const std::vector<BulgeSample>& bulge, std::vector<Vector3>* smoothNormals) const {
    const auto radius = data->radius;
    const auto& area = data->area;
    const auto& grid = data->grid;
    // Use the same neighborhood and weights for optional patch clearance normals.
    const bool smooth = smoothNormals && smoothNormals->size() == area.size();
    std::vector<Vector3> filtered(smooth ? points.size() : 0);
    const bool adjust = !bulge.empty() && bulge.size() == area.size();
    std::vector<Vector3> result(points.size());
    if (area.size() != deltas.size() || radius <= 0.0f)
        return result;

    ParallelForDynamic(points.size(), 1024, 128, [&](size_t begin, size_t end) {
        for (size_t i = begin; i < end; i++) {
            Vector3 sum;
            float weight = 0.0f;
            float closest = radius;
            Vector3 normal, normalSum;
            float outward = 0, scaled = 0;
            grid.ForEachWithin(points[i], radius, [&](int j, float distance) {
                // Compact Wendland C2 kernel
                const float s = 1.0f - distance / radius;
                const float w = area[j] * s * s * s * s * (5.0f - 4.0f * s);
                if (w > 0.0f) {
                    sum += deltas[j] * w;
                    if (smooth)
                        normalSum += (*smoothNormals)[j] * w;
                    weight += w;
                    closest = std::min(closest, distance);
                    if (adjust) {
                        normal += bulge[j].normal * w;
                        const float contribution = std::max(0.0f, deltas[j].dot(bulge[j].normal)) * w;
                        outward += contribution;
                        scaled += contribution * bulge[j].scale;
                    }
                }
            });
            if (weight > 0.0f) {
                // Scale after smoothing. A nearby bulge must not change the depth of the groove.
                if (outward > 0 && sum.dot(normal) > 0)
                    sum *= scaled / outward;
                // Fade out at the limit of support, even when only one sample remains.
                const float f = std::min(1.0f, 4.0f * (1.0f - closest / radius));
                const float fade = f * f * (3.0f - 2.0f * f);
                result[i] = (sum / weight) * fade;
                if (smooth)
                    filtered[i] = (normalSum / weight) * fade;
            }
        }
    });
    if (smooth)
        smoothNormals->swap(filtered);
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

std::vector<Vector3> PatchLift(const std::vector<Vector3>& body,
                               const std::vector<Triangle>& triangles,
                               std::vector<Vector3> normals,
                               const std::vector<Vector3>& deltas,
                               const std::vector<float>& support,
                               float width, float fade, float clearance, const MeshAnalysis::WeldGroups& welds) {
    const size_t count = body.size();
    if (normals.size() != count || deltas.size() != count || support.size() != count || width <= 0 || fade <= 0)
        return {};

    const auto topology = BuildTopology(body, triangles, 0, &welds);
    std::vector<int> active;
    for (size_t i = 0; i < count; ++i)
        if (support[i] > 0)
            active.push_back(static_cast<int>(i));
    AverageWelds(topology, active, normals);
    std::vector<float> depth(count);
    std::vector<int> seeds;
    for (int i : active) {
        normals[i].Normalize();
        const float inward = -deltas[i].dot(normals[i]);
        // The incoming depth already includes lattice falloff. Fade the extra clearance too.
        const float required = inward + clearance * support[i];
        if (inward > 1e-5f && required > 0) {
            depth[i] = required;
            seeds.push_back(i);
        }
    }
    if (seeds.empty())
        return {};

    // Follow edges across UV seams, never across the gap to a nearby limb.
    // Process deeper dents first. A shallower source with less remaining reach
    // cannot improve any point already reached by a stronger one.
    std::sort(seeds.begin(), seeds.end(), [&](int a, int b) { return depth[a] > depth[b]; });
    std::vector<float> distance(count, FLT_MAX), height(count);
    // Reuse edge lengths across seeds. A shorter route can requeue a
    // vertex, so no heap or per-seed reset of the distance array is needed.
    std::vector<std::vector<std::pair<int, float>>> edges(count);
    for (int i : active) {
        edges[i].reserve(topology.neighbors[i].size());
        for (int j : topology.neighbors[i])
            if (support[j] > 0)
                edges[i].emplace_back(j, body[i].DistanceTo(body[j]));
    }
    // Each active copy can reach all others via one zero-length hub.
    for (const auto& seam : topology.welds) {
        int hub = -1;
        for (int i : seam) {
            if (support[i] <= 0)
                continue;
            if (hub < 0)
                hub = i;
            else {
                edges[hub].emplace_back(i, 0.f);
                edges[i].emplace_back(hub, 0.f);
            }
        }
    }
    std::vector<int> queue;
    std::vector<char> queued(count);
    auto propagate = [&](float reach, float peak) {
        for (size_t head = 0; head < queue.size(); ++head) {
            const int i = queue[head];
            queued[i] = false;
            const float d = distance[i];
            if (peak > 0)
                height[i] = std::max(height[i], peak * SmoothStep((reach - d) / fade));
            for (const auto& [j, length] : edges[i]) {
                const float next = d + length;
                if (next >= reach || next >= distance[j])
                    continue;
                distance[j] = next;
                if (!queued[j]) {
                    queued[j] = true;
                    queue.push_back(j);
                }
            }
        }
        queue.clear();
    };
    for (int seed : seeds) {
        if (distance[seed] == 0)
            continue;
        distance[seed] = 0;
        queue.push_back(seed);
        propagate(width + fade, depth[seed]);
    }

    // Fade to fixed edges and masks over a surface distance. Counting
    // neighbor rings makes the transition shorter on subdivided skin.
    for (int i : active) {
        distance[i] = fade;
        for (int j : topology.neighbors[i])
            if (support[j] <= 0)
                distance[i] = std::min(distance[i], body[i].DistanceTo(body[j]));
        if (distance[i] < fade) {
            queue.push_back(i);
            queued[i] = true;
        }
    }
    propagate(fade, 0);

    // Even at the rim, cover the actual dent and its clearance.
    std::vector<Vector3> lift(count);
    for (int i : active)
        lift[i] = normals[i] * std::max(depth[i], height[i] * support[i] * SmoothStep(distance[i] / fade));
    return lift;
}

struct Clearance::Data {
    std::vector<Vector3> moved;
    ClippingFixer::DistanceSurface before, after;

    Data(const std::vector<Vector3>& body, const std::vector<Triangle>& tris, std::vector<Vector3> morphed, float sign)
        : moved(std::move(morphed)), before(body, tris, sign), after(moved, tris, sign) {}
};

Clearance::Clearance(const std::vector<Vector3>& body, const std::vector<Triangle>& tris,
                     const std::vector<Vector3>& deltas, float r, float normalSign) : radius(r) {
    if (body.empty() || tris.empty() || deltas.size() != body.size() || radius <= 0)
        return;
    auto moved = body;
    for (size_t i = 0; i < moved.size(); ++i)
        moved[i] += deltas[i];
    data = std::make_unique<Data>(body, tris, std::move(moved), normalSign);
}

Clearance::~Clearance() = default;

void Clearance::FitCuff(const std::vector<Vector3>& points, const std::vector<Triangle>& tris, std::vector<Vector3>& deltas) const {
    if (points.size() != deltas.size() || points.size() > UINT16_MAX || radius <= 0.0f)
        return;

    // A coarse sleeve may cross the limb between vertices. Sample its moving
    // edges and faces too, sharing each correction among the moving corners.
    struct Sample {
        std::array<uint16_t, 3> corners{};
        int moving = 0;
        int count = 0;
    };
    std::vector<Sample> samples;
    std::vector<Vector3> positions;
    auto sample = [&](std::initializer_list<uint16_t> indices) {
        Sample s;
        Vector3 p;
        for (auto v : indices) {
            p += points[v];
            if (!deltas[v].IsZero(true))
                s.corners[s.moving++] = v;
        }
        if (!s.moving)
            return;
        s.count = static_cast<int>(indices.size());
        samples.push_back(s);
        positions.push_back(p / static_cast<float>(s.count));
    };
    for (size_t i = 0; i < points.size(); i++)
        sample({static_cast<uint16_t>(i)});
    // Both faces of a shared edge need the same midpoint correction.
    std::unordered_set<Edge> sampled;
    auto edge = [&](uint16_t i, uint16_t j) {
        if (deltas[i].IsZero(true) && deltas[j].IsZero(true))
            return;
        if (sampled.emplace(std::min(i, j), std::max(i, j)).second)
            sample({i, j});
    };
    for (const auto& t : tris) {
        if (!ValidTriangle(t, points.size()))
            return;
        sample({t.p1, t.p2, t.p3});
        edge(t.p1, t.p2);
        edge(t.p2, t.p3);
        edge(t.p3, t.p1);
    }
    if (samples.empty())
        return;

    std::vector<Vector3> motion(samples.size());
    for (size_t i = 0; i < samples.size(); i++) {
        const auto& s = samples[i];
        for (int j = 0; j < s.moving; j++)
            motion[i] += deltas[s.corners[j]];
        motion[i] /= static_cast<float>(s.count);
    }
    auto fitted = motion;
    Restore(positions, fitted, true);
    if (fitted == motion)
        return;
    PointGrid grid(points, radius);
    std::vector<Vector3> push(points.size());
    for (size_t i = 0; i < samples.size(); i++) {
        const auto& s = samples[i];
        const Vector3 correction = (fitted[i] - motion[i]) * (static_cast<float>(s.count) / s.moving);
        for (int j = 0; j < s.moving; j++) {
            auto& best = push[s.corners[j]];
            if (correction.length2() > best.length2())
                best = correction;
        }
    }
    // Carry the strongest correction across nearby layers with a linear
    // falloff. Summing corrections would overinflate densely meshed hems.
    for (size_t i = 0; i < points.size(); i++) {
        if (deltas[i].IsZero(true))
            continue;
        Vector3 best = push[i];
        grid.ForEachWithin(points[i], radius, [&](int j, float distance) {
            const auto candidate = push[j] * (1.0f - distance / radius);
            if (candidate.length2() > best.length2())
                best = candidate;
        });
        // Leave some margin for curvature between samples.
        deltas[i] += best * 1.1f;
    }
}

void Clearance::Restore(const std::vector<Vector3>& points, std::vector<Vector3>& deltas, bool penetrationOnly) const {
	if (!data || points.size() != deltas.size())
		return;
	const auto gapBefore = data->before.Measure(points, radius);
	std::vector<Vector3> normals;
	for (int pass = 0; pass < 3; pass++) {
		std::vector<Vector3> moved = points;
		for (size_t p = 0; p < points.size(); p++)
			moved[p] += deltas[p];
		const auto gapAfter = data->after.Measure(moved, radius, &normals);

		bool pushed = false;
		for (size_t p = 0; p < points.size(); p++) {
			if (gapBefore[p] == FLT_MAX || gapAfter[p] == FLT_MAX || deltas[p].IsZero(true))
				continue;
			// Leave a small tolerance on the outside when correcting a crossing.
			if (penetrationOnly && gapAfter[p] >= 0.0f)
				continue;
			const float goal = penetrationOnly && gapBefore[p] >= 0.0f ? 1e-3f : gapBefore[p];
			const float lost = goal - gapAfter[p];
			if (lost <= 1e-3f)
				continue;
			deltas[p] += normals[p] * lost;
			pushed = true;
		}
		if (!pushed)
			break;
	}
}

} // namespace MeshDeform
