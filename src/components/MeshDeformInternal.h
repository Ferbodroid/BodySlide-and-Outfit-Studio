/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#pragma once

#include "MeshAnalysis.h"

namespace MeshDeform::detail {

inline bool ValidTriangle(const nifly::Triangle& tri, size_t count) {
	return tri.p1 < count && tri.p2 < count && tri.p3 < count;
}

// Neighbors of each vertex along the triangle edges, and the copies of vertices along split seams
struct Topology {
	std::vector<std::vector<int>> neighbors;
	std::vector<std::vector<int>> welds;
	std::vector<int> weldOf; // Index into welds, or -1
};

Topology BuildTopology(const std::vector<nifly::Vector3>& verts, const std::vector<nifly::Triangle>& tris, float weldDistance, const MeshAnalysis::WeldGroups* welds = nullptr);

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

} // namespace MeshDeform::detail
