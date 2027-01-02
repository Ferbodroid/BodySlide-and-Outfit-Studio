/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#pragma once

#include "Object3d.hpp"

#include <cmath>
#include <vector>

namespace MeshDeformTest {
using nifly::Triangle;
using nifly::Vector3;

constexpr float Pi = 3.14159265358979f;

// Flat grid in the XY plane with (n + 1) x (n + 1) vertices spaced by step
inline void MakeGrid(int n, float step, std::vector<Vector3>& verts, std::vector<Triangle>& tris) {
	verts.clear();
	tris.clear();
	for (int y = 0; y <= n; y++)
		for (int x = 0; x <= n; x++)
			verts.emplace_back(x * step, y * step, 0.0f);

	for (int y = 0; y < n; y++) {
		for (int x = 0; x < n; x++) {
			uint16_t i = static_cast<uint16_t>(y * (n + 1) + x);
			uint16_t right = i + 1;
			uint16_t up = static_cast<uint16_t>(i + n + 1);
			tris.emplace_back(i, right, up);
			tris.emplace_back(right, static_cast<uint16_t>(up + 1), up);
		}
	}
}

// Sphere around the origin with rings of segments vertices between the poles, normals pointing outwards
inline void MakeSphere(float radius, int rings, int segments, std::vector<Vector3>& verts, std::vector<Triangle>& tris) {
	verts.clear();
	tris.clear();
	verts.emplace_back(0.0f, 0.0f, radius);
	for (int r = 1; r < rings; r++) {
		float theta = Pi * r / rings;
		for (int s = 0; s < segments; s++) {
			float phi = 2.0f * Pi * s / segments;
			verts.emplace_back(radius * std::sin(theta) * std::cos(phi), radius * std::sin(theta) * std::sin(phi), radius * std::cos(theta));
		}
	}
	const uint16_t south = static_cast<uint16_t>(verts.size());
	verts.emplace_back(0.0f, 0.0f, -radius);

	auto ring = [segments](int r, int s) { return static_cast<uint16_t>(1 + (r - 1) * segments + (s % segments)); };
	for (int s = 0; s < segments; s++) {
		tris.emplace_back(0, ring(1, s), ring(1, s + 1));
		for (int r = 1; r < rings - 1; r++) {
			tris.emplace_back(ring(r, s), ring(r + 1, s), ring(r + 1, s + 1));
			tris.emplace_back(ring(r, s), ring(r + 1, s + 1), ring(r, s + 1));
		}
		tris.emplace_back(south, ring(rings - 1, s + 1), ring(rings - 1, s));
	}
}
} // namespace MeshDeformTest
