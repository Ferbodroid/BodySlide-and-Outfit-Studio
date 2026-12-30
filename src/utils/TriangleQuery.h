/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#pragma once

#include "AABBTree.h"

// A read-only search over borrowed, validated vertex and face buffers.
// Keep the buffers alive and stationary for the lifetime of the query.
class TriangleQuery {
public:
	TriangleQuery(const std::vector<nifly::Vector3>& vertices, const std::vector<nifly::Triangle>& faces)
		: tree(const_cast<nifly::Vector3*>(vertices.data()), const_cast<nifly::Triangle*>(faces.data()),
			   static_cast<uint32_t>(faces.size()), 100, faces.size() == 1 ? 1 : 2) {
		AABBTree::BuildTriangleDistanceData(vertices.data(), faces.data(), static_cast<uint32_t>(faces.size()), data);
	}

	TriangleQuery(const TriangleQuery&) = delete;
	TriangleQuery& operator=(const TriangleQuery&) = delete;

	bool Closest(nifly::Vector3 point, float radius, uint32_t& facet, nifly::Vector3& closest) {
		return tree.ClosestFacetInSphere(point, radius, facet, &closest, &data);
	}

	nifly::Vector3 FaceNormal(uint32_t facet) const {
		return data[facet].edge12.cross(data[facet].edge13);
	}

	auto NearestRayHit(const nifly::Vector3& origin, const nifly::Vector3& direction, const AABBTree::RayOptions& options) const {
		return tree.NearestRayHit(origin, direction, options);
	}

private:
	AABBTree tree;
	std::vector<AABBTriangleDistanceData> data;
};
