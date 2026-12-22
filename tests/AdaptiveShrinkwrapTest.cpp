/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#include "components/AdaptiveShrinkwrap.h"
#include "components/SurfaceFit.h"
#include "utils/AABBTree.h"
#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cmath>
#include <iostream>
#include <string>

namespace {
using namespace nifly;
using Points = std::vector<Vector3>;
using Faces = std::vector<Triangle>;

// Stage1-fixture.json arrays embedded for identical CTest and VS working directories.
// Nine rings of eight points, contact at index 1, then two cap centers.

const Points body = {
	{-5.0f, -2, -1.25f},   {-5.0f, 2, -1.25f},	 {-4.5f, -2, -1.0125f}, {-4.5f, 2, -1.0125f},  {-4.0f, -2, -0.8f},	  {-4.0f, 2, -0.8f},	{-3.5f, -2, -0.6125f},
	{-3.5f, 2, -0.6125f},  {-3.0f, -2, -0.45f},	 {-3.0f, 2, -0.45f},	{-2.5f, -2, -0.3125f}, {-2.5f, 2, -0.3125f},  {-2.0f, -2, -0.2f},	{-2.0f, 2, -0.2f},
	{-1.5f, -2, -0.1125f}, {-1.5f, 2, -0.1125f}, {-1.0f, -2, -0.05f},	{-1.0f, 2, -0.05f},	   {-0.5f, -2, -0.0125f}, {-0.5f, 2, -0.0125f}, {0.0f, -2, -0.0f},
	{0.0f, 2, -0.0f},	   {0.5f, -2, -0.0125f}, {0.5f, 2, -0.0125f},	{1.0f, -2, -0.05f},	   {1.0f, 2, -0.05f},	  {1.5f, -2, -0.1125f}, {1.5f, 2, -0.1125f},
	{2.0f, -2, -0.2f},	   {2.0f, 2, -0.2f},	 {2.5f, -2, -0.3125f},	{2.5f, 2, -0.3125f},   {3.0f, -2, -0.45f},	  {3.0f, 2, -0.45f},	{3.5f, -2, -0.6125f},
	{3.5f, 2, -0.6125f},   {4.0f, -2, -0.8f},	 {4.0f, 2, -0.8f},		{4.5f, -2, -1.0125f},  {4.5f, 2, -1.0125f},	  {5.0f, -2, -1.25f},	{5.0f, 2, -1.25f},
};
const Faces bodyFaces = {
	{0, 2, 1},	  {1, 2, 3},	{2, 4, 3},	  {3, 4, 5},	{4, 6, 5},	  {5, 6, 7},	{6, 8, 7},	  {7, 8, 9},	{8, 10, 9},	  {9, 10, 11},
	{10, 12, 11}, {11, 12, 13}, {12, 14, 13}, {13, 14, 15}, {14, 16, 15}, {15, 16, 17}, {16, 18, 17}, {17, 18, 19}, {18, 20, 19}, {19, 20, 21},
	{20, 22, 21}, {21, 22, 23}, {22, 24, 23}, {23, 24, 25}, {24, 26, 25}, {25, 26, 27}, {26, 28, 27}, {27, 28, 29}, {28, 30, 29}, {29, 30, 31},
	{30, 32, 31}, {31, 32, 33}, {32, 34, 33}, {33, 34, 35}, {34, 36, 35}, {35, 36, 37}, {36, 38, 37}, {37, 38, 39}, {38, 40, 39}, {39, 40, 41},
};
const Points rest = {
	{-4, -1, 0.6799999999999999f},
	{-4, 0, 0.6799999999999999f},
	{-4, 1, 0.6799999999999999f},
	{-4, 1, 0.8799999999999999f},
	{-4, 0.2f, 0.8799999999999999f},
	{-4, 0, 0.98f},
	{-4, -0.2f, 0.8799999999999999f},
	{-4, -1, 0.8799999999999999f},
	{-3, -1, 0.8200000000000001f},
	{-3, 0, 0.8200000000000001f},
	{-3, 1, 0.8200000000000001f},
	{-3, 1, 1.02f},
	{-3, 0.2f, 1.02f},
	{-3, 0, 1.12f},
	{-3, -0.2f, 1.02f},
	{-3, -1, 1.02f},
	{-2, -1, 0.92f},
	{-2, 0, 0.92f},
	{-2, 1, 0.92f},
	{-2, 1, 1.12f},
	{-2, 0.2f, 1.12f},
	{-2, 0, 1.22f},
	{-2, -0.2f, 1.12f},
	{-2, -1, 1.12f},
	{-1, -1, 0.98f},
	{-1, 0, 0.98f},
	{-1, 1, 0.98f},
	{-1, 1, 1.18f},
	{-1, 0.2f, 1.18f},
	{-1, 0, 1.28f},
	{-1, -0.2f, 1.18f},
	{-1, -1, 1.18f},
	{0, -1, 1.0f},
	{0, 0, 1.0f},
	{0, 1, 1.0f},
	{0, 1, 1.2f},
	{0, 0.2f, 1.2f},
	{0, 0, 1.3f},
	{0, -0.2f, 1.2f},
	{0, -1, 1.2f},
	{1, -1, 0.98f},
	{1, 0, 0.98f},
	{1, 1, 0.98f},
	{1, 1, 1.18f},
	{1, 0.2f, 1.18f},
	{1, 0, 1.28f},
	{1, -0.2f, 1.18f},
	{1, -1, 1.18f},
	{2, -1, 0.92f},
	{2, 0, 0.92f},
	{2, 1, 0.92f},
	{2, 1, 1.12f},
	{2, 0.2f, 1.12f},
	{2, 0, 1.22f},
	{2, -0.2f, 1.12f},
	{2, -1, 1.12f},
	{3, -1, 0.8200000000000001f},
	{3, 0, 0.8200000000000001f},
	{3, 1, 0.8200000000000001f},
	{3, 1, 1.02f},
	{3, 0.2f, 1.02f},
	{3, 0, 1.12f},
	{3, -0.2f, 1.02f},
	{3, -1, 1.02f},
	{4, -1, 0.6799999999999999f},
	{4, 0, 0.6799999999999999f},
	{4, 1, 0.6799999999999999f},
	{4, 1, 0.8799999999999999f},
	{4, 0.2f, 0.8799999999999999f},
	{4, 0, 0.98f},
	{4, -0.2f, 0.8799999999999999f},
	{4, -1, 0.8799999999999999f},
	{-4, 0, 0.7799999999999999f},
	{4, 0, 0.7799999999999999f},
};
const Faces restFaces = {
	{0, 1, 8},	  {1, 9, 8},	{1, 2, 9},	  {2, 10, 9},	{2, 3, 10},	  {3, 11, 10},	{3, 4, 11},	  {4, 12, 11},	{4, 5, 12},	  {5, 13, 12},	{5, 6, 13},	  {6, 14, 13},
	{6, 7, 14},	  {7, 15, 14},	{7, 0, 15},	  {0, 8, 15},	{8, 9, 16},	  {9, 17, 16},	{9, 10, 17},  {10, 18, 17}, {10, 11, 18}, {11, 19, 18}, {11, 12, 19}, {12, 20, 19},
	{12, 13, 20}, {13, 21, 20}, {13, 14, 21}, {14, 22, 21}, {14, 15, 22}, {15, 23, 22}, {15, 8, 23},  {8, 16, 23},	{16, 17, 24}, {17, 25, 24}, {17, 18, 25}, {18, 26, 25},
	{18, 19, 26}, {19, 27, 26}, {19, 20, 27}, {20, 28, 27}, {20, 21, 28}, {21, 29, 28}, {21, 22, 29}, {22, 30, 29}, {22, 23, 30}, {23, 31, 30}, {23, 16, 31}, {16, 24, 31},
	{24, 25, 32}, {25, 33, 32}, {25, 26, 33}, {26, 34, 33}, {26, 27, 34}, {27, 35, 34}, {27, 28, 35}, {28, 36, 35}, {28, 29, 36}, {29, 37, 36}, {29, 30, 37}, {30, 38, 37},
	{30, 31, 38}, {31, 39, 38}, {31, 24, 39}, {24, 32, 39}, {32, 33, 40}, {33, 41, 40}, {33, 34, 41}, {34, 42, 41}, {34, 35, 42}, {35, 43, 42}, {35, 36, 43}, {36, 44, 43},
	{36, 37, 44}, {37, 45, 44}, {37, 38, 45}, {38, 46, 45}, {38, 39, 46}, {39, 47, 46}, {39, 32, 47}, {32, 40, 47}, {40, 41, 48}, {41, 49, 48}, {41, 42, 49}, {42, 50, 49},
	{42, 43, 50}, {43, 51, 50}, {43, 44, 51}, {44, 52, 51}, {44, 45, 52}, {45, 53, 52}, {45, 46, 53}, {46, 54, 53}, {46, 47, 54}, {47, 55, 54}, {47, 40, 55}, {40, 48, 55},
	{48, 49, 56}, {49, 57, 56}, {49, 50, 57}, {50, 58, 57}, {50, 51, 58}, {51, 59, 58}, {51, 52, 59}, {52, 60, 59}, {52, 53, 60}, {53, 61, 60}, {53, 54, 61}, {54, 62, 61},
	{54, 55, 62}, {55, 63, 62}, {55, 48, 63}, {48, 56, 63}, {56, 57, 64}, {57, 65, 64}, {57, 58, 65}, {58, 66, 65}, {58, 59, 66}, {59, 67, 66}, {59, 60, 67}, {60, 68, 67},
	{60, 61, 68}, {61, 69, 68}, {61, 62, 69}, {62, 70, 69}, {62, 63, 70}, {63, 71, 70}, {63, 56, 71}, {56, 64, 71}, {1, 0, 72},	  {2, 1, 72},	{3, 2, 72},	  {4, 3, 72},
	{5, 4, 72},	  {6, 5, 72},	{7, 6, 72},	  {0, 7, 72},	{73, 64, 65}, {73, 65, 66}, {73, 66, 67}, {73, 67, 68}, {73, 68, 69}, {73, 69, 70}, {73, 70, 71}, {73, 71, 64},
};

constexpr float gap = .05f;
float PathLength(const Points& p) {
	float length = 0;
	for (int i = 9; i <= 65; i += 8)
		length += p[i].DistanceTo(p[i - 8]);
	return length;
}
struct Frame {
	Vector3 contact, up;
	Vector3 Apply(int ring, int index) const {
		auto delta = rest[index] - rest[ring * 8 + 1];
		// The cylindrical bend has constant transverse Y. Transport about Y has zero twist.
		return contact + Vector3{0, delta.y, 0} + up * delta.z;
	}
};

void Measure(const Points& points, const SurfaceFit::SurfaceQuery& surface, const std::array<Frame, 9>& frames, int pins, int method) {
	REQUIRE(points.size() == rest.size());
	float width = 0, thick = 0, ridge = 0, contact = 0, drift = 0, minGap = 1e6f;
	for (int i = 0; i < 9; i++) {
		auto p = points.data() + 8 * i;
		width = std::max(width, std::abs(p[0].DistanceTo(p[2]) / 2 - 1));
		thick = std::max(thick, std::abs((p[0].DistanceTo(p[7]) + p[2].DistanceTo(p[3])) / .4f - 1));
		ridge = std::max(ridge, std::abs((p[5] - (p[4] + p[6]) * .5f).dot(frames[i].up) / .1f - 1));
		contact = std::max(contact, p[1].DistanceTo(frames[i].contact));
		if (i == 0 || (i == 8 && pins == 2))
			for (int j = 0; j < 8; j++)
				drift = std::max(drift, p[j].DistanceTo(frames[i].Apply(i, 8 * i + j)));
	}
	for (auto& p : points) {
		auto h = surface.Closest(p, 3);
		REQUIRE(h.found);
		minGap = std::min(minGap, (p - h.point).dot(h.normal));
	}
	int collapsed = 0, inverted = 0;
	for (auto t : restFaces) {
		auto normal = [&](const Points& p) { return (p[t.p2] - p[t.p1]).cross(p[t.p3] - p[t.p1]); };
		auto n = normal(points);
		if (n.length() <= 1e-6f * normal(rest).length())
			collapsed++;
		else if (n.dot(normal(rest)) < 0)
			inverted++;
	}
	std::cout << " width thickness ridge (%) " << 100 * width << " " << 100 * thick << " " << 100 * ridge << " contactMax drift pathRatio minGap collapsed inverted " << contact
			  << " " << drift << " " << PathLength(points) / PathLength(rest) << " " << minGap << " " << collapsed << " " << inverted << '\n';
	if (method == 3) {
		REQUIRE(width <= .005f);
		REQUIRE(thick <= .005f);
		REQUIRE(ridge <= .005f);
		REQUIRE(contact < 1e-5f);
		REQUIRE(collapsed == 0);
		REQUIRE(inverted == 0);
	}
	// SurfaceFit uses finite lock weights in clipping passes. Report its raw drift.
	if (method == 0 || method == 3)
		REQUIRE(drift < 1e-5f);
	if (method == 0)
		REQUIRE(collapsed > 0);
}
} // namespace

TEST_CASE("Thick strap comparison with one and two attached ends", "[shrinkwrap]") {
	using Clock = std::chrono::steady_clock;
	auto vertices = body;
	auto faces = bodyFaces;
	AABBTree tree(vertices.data(), faces.data(), uint32_t(faces.size()), 100, 2);
	auto normals = SurfaceFit::VertexNormals(body, bodyFaces, .0001f);
	SurfaceFit::SurfaceQuery surface(body, bodyFaces, normals);
	auto project = [&](Vector3 p) {
		AABBTree::RayOptions options;
		options.maxDistance = 3;
		auto hit = tree.NearestRayHit(p, {0, 0, -1}, options);
		REQUIRE(hit);
		Vector3 up{};
		for (int j = 0; j < 3; j++)
			up += normals[faces[hit->facet][j]] * float(hit->bary[j]);
		up.Normalize();
		return Frame{hit->point + up * gap, up};
	};
	std::array<Frame, 9> frames;
	for (int i = 0; i < 9; i++)
		frames[i] = project(rest[8 * i + 1]);
	for (int pins : {1, 2}) {
		Points input = rest;
		SurfaceFit::Options opts;
		opts.gap = gap;
		opts.maxDistance = 3;
		opts.minGap = .02f;
		opts.minNormalAgreement = 0;
		opts.lock.resize(input.size());
		auto ringOf = [](int j) { return j < 72 ? j / 8 : (j - 72) * 8; };
		for (int j = 0; j < 74; j++) {
			int ring = ringOf(j);
			if (ring == 0 || (pins == 2 && ring == 8)) {
				input[j] = frames[ring].Apply(ring, j);
				opts.lock[j] = 1;
			}
		}
		for (int method = 0; method < 4; method++) {
			auto start = Clock::now();
			auto output = input;
			SurfaceFit::Result fit;
			if (method == 0) {
				for (int j = 0; j < 74; j++)
					if (!opts.lock[j])
						output[j] = project(rest[j]).contact;
			}
			else if (method == 3) {
				auto path = frames;
				for (int i = 1; i <= (pins == 2 ? 7 : 8); i++)
					path[i] = project(rest[8 * i + 1]);
				for (int j = 0; j < 74; j++)
					if (!opts.lock[j])
						output[j] = path[ringOf(j)].Apply(ringOf(j), j);
			}
			else {
				opts.reliefSmoothing = method == 1 ? 0 : 3;
				fit = SurfaceFit::Fit(input, restFaces, body, bodyFaces, opts);
				output = fit.positions;
			}
			auto us = std::chrono::duration<double, std::micro>(Clock::now() - start).count();
			std::cout << "pins " << pins << " method " << method << " us " << us;
			if (method == 1 || method == 2)
				std::cout << " fit " << fit.pulled << " " << fit.followed << " " << fit.meanGapError << " " << fit.maxGapError << " " << fit.insideBefore << " " << fit.insideAfter
						  << " " << fit.pokeBefore << " " << fit.pokeAfter << " " << fit.flipped << " " << fit.meanMove << " " << fit.maxMove << " " << fit.meanStrain << " "
						  << fit.maxStrain << " " << fit.strainedEdges << " " << fit.relaxed;
			Measure(output, surface, frames, pins, method);
		}
	}
}

TEST_CASE("Attachment and cage on the original thick strap", "[shrinkwrap][lattice]") {
	using namespace AdaptiveShrinkwrap;
	using Clock = std::chrono::steady_clock;
	Surface garment{42, {{-6, -3, 0}, {6, -3, 0}, {6, 3, 0}, {-6, 3, 0}}, {{0, 1, 2}, {0, 2, 3}}};
	Attachments attachments;
	REQUIRE(attachments.BindClosest(garment, rest, 3));
	Grid grid;
	grid.count = {3, 2, 2};
	grid.center = {0, 0, 1};
	grid.dimensions = {8, 2, 2};
	Lattice cage;
	REQUIRE(cage.ResetGrid(grid, rest));
	for (char scenario : std::string("ABCDE")) {
		CAPTURE(scenario);
		auto current = garment;
		cage.ResetEdits();
		std::vector<float> weights(rest.size(), 0);
		for (size_t i = 0; i < rest.size(); ++i)
			if (rest[i].x == -4 || (scenario >= 'C' && rest[i].x == 4))
				weights[i] = 1;
		auto move = [](Vector3 v) { return Vector3(1.1f * v.x + .2f * v.y + 1, 2 - v.z, 3 + v.y); };
		if (scenario == 'B')
			for (auto& v : current.vertices)
				v = move(v);
		if (scenario == 'D') {
			float c = std::cos(.6f), s = std::sin(.6f);
			REQUIRE(cage.Edit({1, 4, 7, 10}, {}, Matrix3(1, 0, 0, 0, c, -s, 0, s, c)));
		}
		else if (scenario == 'E') {
			REQUIRE(cage.Edit({2, 5, 8, 11}, {-4, 0, 0}));
			REQUIRE(cage.Inspect().collapsed == 1);
			REQUIRE(cage.Edit({2, 5, 8, 11}, {-1, 0, 0}));
		}
		else {
			REQUIRE(cage.Edit({1, 4, 7, 10}, {0, 0, .7f}));
			REQUIRE(cage.Edit({2, 5, 8, 11}, {0, 0, .4f}));
		}
		auto diag = cage.Inspect();
		REQUIRE(diag.inverted == size_t(scenario == 'E'));
		Points goals, out, snap;
		REQUIRE(attachments.Follow(current, snap, Mode::Snap));
		auto evaluate = [&] { return cage.Evaluate(out) && attachments.Follow(current, goals) && Blend(out, goals, weights); };
		REQUIRE(evaluate());
		auto first = out;
		auto start = Clock::now();
		for (int i = 0; i < 100; ++i)
			if (!evaluate())
				FAIL("Invalid preview");
		auto us = std::chrono::duration<double, std::micro>(Clock::now() - start).count() / 100;
		float position = 0, offset = 0, drift = 0, width = 0, thick = 0, repeat = 0;
		for (size_t i = 0; i < rest.size(); ++i) {
			repeat = std::max(repeat, out[i].DistanceTo(first[i]));
			if (!weights[i])
				continue;
			auto expected = scenario == 'B' ? move(rest[i]) : rest[i];
			position = std::max(position, out[i].DistanceTo(expected));
			offset = std::max(offset, std::abs(out[i].DistanceTo(snap[i]) - rest[i].z));
			drift = std::max(drift, out[i].DistanceTo(goals[i]));
		}
		for (size_t i = 0; i < 72; i += 8) {
			width = std::max(width, std::abs(out[i].DistanceTo(out[i + 2]) / 2 - 1));
			thick = std::max(thick, std::abs((out[i].DistanceTo(out[i + 7]) + out[i + 2].DistanceTo(out[i + 3])) / .4f - 1));
		}
		float strain = PathLength(out) / PathLength(rest) - 1;
		if (scenario == 'D')
			REQUIRE(out[32].DistanceTo(rest[32]) > .4f);
		if (scenario == 'A')
			REQUIRE(std::abs(out[64].z - rest[64].z - .4f) < 1e-5f);
		if (scenario == 'C')
			REQUIRE(std::abs(out[33].z - rest[33].z - .7f) < 1e-5f);
		cage.ResetEdits();
		REQUIRE(cage.Evaluate(out));
		float reset = 0;
		for (size_t i = 0; i < out.size(); ++i)
			reset = std::max(reset, out[i].DistanceTo(rest[i]));
		std::cout << "strap " << scenario << " " << position << " " << offset << " " << drift << " " << repeat << " " << reset << " " << 100 * width << " " << 100 * thick << " "
				  << 100 * strain << " " << diag.inverted << " " << us << '\n';
		REQUIRE(position < 1e-5f);
		REQUIRE(offset < 1e-5f);
		REQUIRE(drift == 0);
		REQUIRE(repeat == 0);
		REQUIRE(reset == 0);
	}
}
