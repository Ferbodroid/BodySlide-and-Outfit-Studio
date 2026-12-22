/*
BodySlide and Outfit Studio
See the included LICENSE file
*/
#include "components/AdaptiveShrinkwrap.h"
#include "utils/AABBTree.h"
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cmath>
#include <iostream>

namespace {
using namespace AdaptiveShrinkwrap;
const Matrix3 turn(1, 0, 0, 0, 0, -1, 0, 1, 0);
const Vector3 shift(2, 3, 4);
const Surface plane{7, {{0, 0, 0}, {2, 0, 0}, {0, 2, 0}}, {{0, 1, 2}}};
const float invalid = std::numeric_limits<float>::quiet_NaN();

TEST_CASE("Ordered surface samples follow a moving reference in model space", "[attachment]") {
	nifly::MatTransform garment, target;
	garment.translation = {4, 0, 0};
	target.rotation = turn;
	target.scale = 2;
	Surface ref = plane;
	for (auto& v : ref.vertices)
		v = garment.ApplyTransform(v);
	Points p{target.ApplyTransform({2.25f, .5f, -.25f}), {5, 0, 1}, {4, 1, 1}, {4, 0, 1}}, out;
	Attachments a;
	REQUIRE(a.BindClosest(ref, p, 3));
	REQUIRE(a.Follow(ref, out, Mode::Snap));
	REQUIRE(out[0].DistanceTo({4.5f, .5f, 0}) < 1e-6f);
	for (auto& v : ref.vertices)
		v = turn * v + shift;
	REQUIRE(a.Follow(ref, out));
	MeshAnalysis::SimilarityTransform fit;
	REQUIRE(a.Rigid(ref, fit));
	for (size_t i = 0; i < p.size(); ++i) {
		REQUIRE(out[i].DistanceTo(turn * p[i] + shift) < 1e-5f);
		REQUIRE(fit.Apply(p[i]).DistanceTo(out[i]) < 1e-5f);
	}
	REQUIRE(fit.scale == 1);
	ref.vertices = {{0, 0, 0}, {4, 0, 0}, {2, 6, 0}};
	REQUIRE(a.Follow(ref, out));
	REQUIRE(out[0].DistanceTo({1.5f, 1.5f, 1}) < 1e-5f);
	ref.vertices[1].x = -4;
	REQUIRE(a.Follow(ref, out));
	REQUIRE(out[0].DistanceTo({-.5f, 1.5f, -1}) < 1e-5f);
}

TEST_CASE("Directional attachment checks identity and never repairs invalid samples", "[attachment]") {
	Surface s = plane;
	Points p{{.5f, .5f, 2}}, out;
	AABBTree tree(s.vertices.data(), s.faces.data(), 1, 8, 2);
	auto hit = tree.NearestRayHit(p[0], {0, 0, -1}, {});
	REQUIRE(hit.has_value());
	MeshAnalysis::SurfacePoint h{int(hit->facet), float(hit->bary[0]), float(hit->bary[1]), float(hit->bary[2]), 0};
	REQUIRE(h.u == .5f);
	REQUIRE(h.v == .25f);
	Attachments a;
	REQUIRE(a.Bind(s, p, {h}));
	h.u = -1;
	REQUIRE(a.Bind(s, p, {h}).error == Error::Barycentric);
	h.triangle = 2;
	REQUIRE(a.Bind(s, p, {h}).error == Error::Facet);
	REQUIRE(a.Follow({}, out).error == Error::MissingSurface);
	s.key++;
	REQUIRE(a.Follow(s, out).error == Error::Topology);
	s = plane;
	std::swap(s.faces[0].p1, s.faces[0].p2);
	REQUIRE(a.Follow(s, out).error == Error::Topology);
	s = plane;
	s.vertices[2] = {1, 1e-8f, 0};
	REQUIRE(a.Follow(s, out).error == Error::Degenerate);
	s.vertices[2] = {};
	REQUIRE(a.Follow(s, out).error == Error::Degenerate);
	s.vertices[2].z = invalid;
	REQUIRE(a.Follow(s, out).error == Error::Nonfinite);
	REQUIRE(a.Follow(s, s.vertices).error == Error::Configuration);
	REQUIRE(a.Follow(plane, out));
	REQUIRE(out == p);
}

TEST_CASE("Trilinear basis, boundaries, reset and explicit grid replacement", "[lattice]") {
	Lattice l;
	Grid g;
	Points p{{-.5f, 0, .5f}, {1, 1, 1}, {1.5f, 0, 0}, {2, 0, 0}, {1.00001f, 0, 0}, {1, 0, 0}}, out;
	REQUIRE(l.ResetGrid(g, p));
	REQUIRE(l.Evaluate(out));
	REQUIRE(out == p);
	float sum = 0;
	for (int i = 0; i < 8; ++i) {
		l.ResetEdits();
		REQUIRE(l.Edit({size_t(i)}, {1, 0, 0}));
		REQUIRE(l.Evaluate(out));
		float weight = out[0].x - p[0].x;
		REQUIRE(weight == ((i & 1) ? .25f : .75f) * .5f * ((i & 4) ? .75f : .25f));
		sum += weight;
		REQUIRE(out[1].x == (i == 7 ? 2.f : 1.f));
	}
	REQUIRE(sum == 1);
	l.ResetEdits();
	REQUIRE(l.Edit({0, 1, 2, 3, 4, 5, 6, 7}, shift));
	REQUIRE(l.Evaluate(out, 0));
	REQUIRE(out == p);
	REQUIRE(l.Evaluate(out));
	REQUIRE(out[0] == p[0] + shift);
	REQUIRE(out[2] == p[2] + shift * .5f);
	REQUIRE(out[3] == p[3]);
	REQUIRE(out[4].DistanceTo(out[5]) < 2e-5f);
	auto copy = out;
	REQUIRE(l.Evaluate(out));
	REQUIRE(out == copy);
	REQUIRE(l.Rest() == p);
	g.count[0] = 1;
	REQUIRE_FALSE(l.ResetGrid(g, p));
	g.count = {3, 4, 5};
	g.dimensions.z = 0;
	REQUIRE_FALSE(l.ResetGrid(g, p));
	REQUIRE_FALSE(l.SetControls({}));
	REQUIRE_FALSE(l.Edit({0, 8}, shift));
	REQUIRE_FALSE(l.Edit({0}, {invalid, 0, 0}));
	REQUIRE(l.Evaluate(out));
	REQUIRE(out == copy);
	l.ResetEdits();
	REQUIRE(l.Evaluate(out));
	REQUIRE(out == p);
	g.dimensions = {4, 6, 8};
	g.center = shift;
	g.rotation = turn;
	REQUIRE(l.ResetGrid(g, {shift, shift + turn * Vector3(1, 0, 0)}));
	REQUIRE(l.Controls().size() == 60);
	REQUIRE(l.Evaluate(out));
	REQUIRE(out[0] == shift);
	std::vector<size_t> layer;
	for (int w = 0; w < 5; ++w)
		for (int v = 0; v < 4; ++v)
			layer.push_back(l.Index(1, v, w));
	REQUIRE(l.Edit(layer, {0, 1, 0}));
	REQUIRE(l.Evaluate(out));
	REQUIRE(out[0] == shift + Vector3(0, 0, 1));
	REQUIRE(out[1] == shift + Vector3(1, 0, .5f));
}

TEST_CASE("Hard and partial constraints combine from rest", "[lattice][attachment]") {
	Attachments a;
	Points p{{0, 0, 1}, {.5f, 0, 1}, {0, .5f, 1}}, out, goals;
	REQUIRE(a.BindClosest(plane, p, 3));
	auto moved = plane;
	for (auto& v : moved.vertices)
		v += shift;
	REQUIRE(a.Follow(moved, goals));
	Lattice l;
	for (float center : {0.f, .25f}) {
		Grid g;
		g.center.x = center;
		REQUIRE(l.ResetGrid(g, p));
		REQUIRE(l.Edit({0, 1, 2, 3, 4, 5, 6, 7}, {0, 0, 2}));
		for (int i = 0; i < 2; ++i) {
			REQUIRE(l.Evaluate(out));
			REQUIRE(Blend(out, goals, {1, .25f, 0}));
			REQUIRE(out[0] == p[0] + shift);
			REQUIRE(out[1] == p[1] + shift * .25f + Vector3(0, 0, 1.5f));
			REQUIRE(out[2] == p[2] + Vector3(0, 0, 2));
		}
		REQUIRE(Blend(out, goals, {invalid, 0, 0}).error == Error::Weight);
	}
}
} // namespace

TEST_CASE("Lattice limits, continuity and sampled Jacobian warnings", "[lattice]") {
	using namespace AdaptiveShrinkwrap;
	Lattice cage;
	Grid g;
	g.count = {3, 2, 2};
	Points out;
	float eps = 1e-5f;
	REQUIRE(cage.ResetGrid(g, {{-eps, 0, 0}, {0, 0, 0}, {eps, 0, 0}}));
	REQUIRE(cage.Edit({1, 4, 7, 10}, {0, 0, 1}));
	REQUIRE(cage.Evaluate(out));
	float boundary = std::max(std::abs(out[0].z - out[1].z), std::abs(out[2].z - out[1].z));
	float error = std::abs(out[0].z - (1 - eps));
	std::cout << "boundary delta " << boundary << " interpolation error " << error << '\n';
	REQUIRE(boundary < 2 * eps);
	REQUIRE(error < 1e-6f);
	REQUIRE(cage.Inspect().inverted == 0);
	REQUIRE(cage.Edit({2, 5, 8, 11}, {20, 0, 0}));
	REQUIRE(cage.Inspect().extreme == 1);
	auto positions = cage.Controls();
	positions[0].x = std::numeric_limits<float>::max();
	positions[1].x = -positions[0].x;
	REQUIRE(cage.SetControls(positions));
	REQUIRE(cage.Inspect().nonfinite > 0);
	g.rotation[0].x = 2;
	REQUIRE_FALSE(cage.ResetGrid(g, out));
}

TEST_CASE("Measure Stage 2 preparation and repeated updates", "[.benchmark]") {
	using namespace AdaptiveShrinkwrap;
	using Clock = std::chrono::steady_clock;
	auto time = [](int repeats, auto fn) {
		auto start = Clock::now();
		for (int i = 0; i < repeats; ++i)
			if (!fn())
				FAIL("Evaluation failed");
		return std::chrono::duration<double, std::micro>(Clock::now() - start).count() / repeats;
	};
	Surface ref{1, {{-1, -1, 0}, {1, -1, 0}, {1, 1, 0}, {-1, 1, 0}}, {{0, 1, 2}, {0, 2, 3}}};
	for (int n : {1000, 10000, 50000, 100000}) {
		Points p(n), out;
		for (int i = 0; i < n; ++i)
			p[i] = {float(i % 317) / 160 - 1, float(i / 317) / 160 - 1, float(i % 13) / 15};
		Attachments a;
		auto bind = time(1, [&] { return a.BindClosest(ref, p, 2); });
		auto moved = ref;
		moved.vertices[2].z = .2f;
		out.reserve(n);
		auto follow = time(20, [&] { return a.Follow(moved, out); });
		for (int k : {2, 5, 10}) {
			Lattice cage;
			Grid g;
			g.count = {k, k, k};
			auto prepare = time(1, [&] { return cage.ResetGrid(g, p); });
			REQUIRE(cage.Edit({0}, {.02f, .02f, .02f}));
			auto evaluate = time(20, [&] { return cage.Evaluate(out); });
			auto inspect = time(20, [&] { return !cage.Inspect().inverted; });
			std::cout << "perf " << n << " " << k << " " << bind << " " << follow << " " << prepare << " " << evaluate << " " << inspect << '\n';
		}
	}
}
