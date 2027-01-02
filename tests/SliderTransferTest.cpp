#include "components/SliderTransfer.h"
#include "components/StarfieldSpace.h"
#include "components/TransferPreset.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>
#ifdef _WIN32
#include <share.h>
#endif

using nifly::Triangle;
using nifly::Vector3;

TEST_CASE("Slider transfer pins the chosen vertex and preserves rigid offsets", "[MeshAnalysis][Transfer]") {
	using namespace MeshAnalysis;
	std::vector<Vector3> body{{3, 4, 0}, {4, 4, 0}, {3, 5, 0}};
	std::vector<Triangle> surface{{0, 1, 2}};
	std::vector<Vector3> delta{{1, 2, 3}, {0, 3, 3}, {0, 1, 3}};
	std::vector<Vector3> target{{3, 4, 0}, {5, 4, 0}};
	std::vector<Vector3> out;
	std::vector<TransferFit> fits;
	REQUIRE(TransferRigidSlider(body, surface, delta, {0}, target, {}, TransferMode::Anchored, out, fits));
	REQUIRE((out[0] - delta[0]).length() < 1e-5f);
	REQUIRE((out[1] - Vector3(-1, 4, 3)).length() < 1e-5f);
	REQUIRE(fits[0].rms < 1e-5);
	delta = {{}, {1, 0, 0}, {}};
	REQUIRE(TransferRigidSlider(body, surface, delta, {0}, target, {}, TransferMode::Anchored, out, fits));
	REQUIRE(out[1].length() < 1e-5f);
	REQUIRE(TransferRigidSlider(body, surface, delta, {0}, target, {}, TransferMode::Centroid, out, fits));
	REQUIRE(out[1].length() > 0.1f);
	REQUIRE_FALSE(TransferRigidSlider(body, {}, delta, {0}, target, {}, TransferMode::Anchored, out, fits));
	REQUIRE_FALSE(TransferRigidSlider(body, surface, delta, {-1}, target, {}, TransferMode::Move, out, fits));
}

TEST_CASE("Two anchors move whole pieces even across the bisector", "[MeshAnalysis][Transfer]") {
	using namespace MeshAnalysis;
	std::vector<Vector3> body{{-2, 0, 0}, {2, 0, 0}}, delta{{-1, 1, 0}, {1, 1, 0}};
	std::vector<Vector3> target{{-3, 0, 0}, {-2, 1, 0}, {0.2f, 0, 0}, {2, 0, 0}, {3, 0, 0}, {3, 1, 0}};
	std::vector<Vector3> out;
	std::vector<TransferFit> fits;
	REQUIRE(TransferRigidSlider(body, {}, delta, {0, 1}, target, {{0, 1, 2}, {3, 4, 5}}, TransferMode::Move, out, fits));
	for (size_t i = 0; i < target.size(); i++)
		REQUIRE((out[i] - delta[i / 3]).length() < 1e-6f);
	REQUIRE_FALSE(TransferRigidSlider(body, {}, delta, {0, 1}, target, {{0, 1, 2}, {3, 4, 5}, {1, 2, 3}}, TransferMode::Move, out, fits));
}

TEST_CASE("Automatic anchors and manual master transfer work across unrelated topology", "[MeshAnalysis][Transfer]") {
	using namespace MeshAnalysis;
	std::vector<Vector3> master{{-3, 0, 0}, {-2, 1, 0}, {-2, 0, 0}, {2, 0, 0}, {3, 0, 0}, {2, 1, 0}};
	std::vector<Triangle> tris{{0, 1, 2}, {3, 4, 5}};
	std::vector<Vector3> target{{-2, 0, 0}, {2, 0, 0}};
	auto anchors = DetectTransferAnchors(master, target, true);
	REQUIRE(anchors.size() == 2);
	CHECK(anchors[0] == 2);
	CHECK(anchors[1] == 3);
	CHECK(DetectTransferAnchors(master, {target[0]}, true).empty());
	CHECK(TransferTopology(6, tris) != TransferTopology(7, tris));
	CHECK(TransferTopology(6, tris) != TransferTopology(6, {{0, 2, 1}, {3, 4, 5}}));
	std::vector<Vector3> deltas;
	for (auto v : master)
		deltas.emplace_back(v.x < 0 ? -1.f : 1.f, 1.6f, -0.35f);
	std::vector<RigidMotion> motions;
	REQUIRE(FitTransfer(master, tris, deltas, anchors, TransferMode::Move, true, motions));
	CHECK((motions[0].Delta(target[0]) - deltas[0]).length() < 1e-5f);
	CHECK((motions[1].Delta(target[1]) - deltas[3]).length() < 1e-5f);
	for (size_t i = 0; i < master.size(); i++)
		deltas[i] = Vector3(-master[i].y, master[i].x, 2) - master[i];
	REQUIRE(FitTransfer(master, tris, deltas, {0}, TransferMode::Centroid, true, motions));
	CHECK((motions[0].Delta({5, 1, 0}) - Vector3(-6, 4, 2)).length() < 1e-5f);
}

TEST_CASE("Transfer preserves a stationary side and rejects invalid geometry", "[MeshAnalysis][Transfer]") {
	using namespace MeshAnalysis;
	std::vector<Vector3> source{{-2, 0, 0}, {2, 0, 0}, {3, 0, 0}, {2, 1, 0}};
	std::vector<Vector3> movement{{}, {0, 1, 0}, {0, 1, 0}, {0, 1, 0}};
	std::vector<RigidMotion> fit;
	REQUIRE(FitTransfer(source, {{1, 2, 3}}, movement, {0, 1}, TransferMode::Centroid, true, fit));
	CHECK(fit[0].Delta({-3, 2, 1}).IsZero());
	CHECK((fit[1].Delta({3, 2, 1}) - Vector3(0, 1, 0)).IsZero(true));
	CHECK_FALSE(FitTransfer(source, {}, movement, {0, 0}, TransferMode::Move, false, fit));
	movement[0].x = NAN;
	CHECK_FALSE(FitTransfer(source, {}, movement, {0}, TransferMode::Move, false, fit));
	std::vector<size_t> groups;
	CHECK_FALSE(AssignTransferParts(movement, {}, {source[0], source[1]}, groups));
}

TEST_CASE("Fit review compares residual with source motion for both source types", "[MeshAnalysis][Transfer]") {
	using namespace MeshAnalysis;
	std::vector<Vector3> points{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
	std::vector<RigidMotion> fit;
	for (bool master : {false, true}) {
		REQUIRE(FitTransfer(points, {{0, 1, 2}}, {{0, 1, 0}, {0, 1, 0}, {0, 1, 0}}, {0}, TransferMode::Move, master, fit));
		CHECK_FALSE(fit[0].fit.NeedsReview());
		REQUIRE(FitTransfer(points, {{0, 1, 2}}, {{0, 1, 0}, {0, -1, 0}, {0, 1, 0}}, {0}, TransferMode::Move, master, fit));
		CHECK(fit[0].fit.NeedsReview());
	}
}

TEST_CASE("Transfer presets round-trip their settings", "[Transfer]") {
	using namespace MeshAnalysis;
	TransferPreset original{"3BA", true, 2, true, true, {"Breasts", "Name with spaces"}, 18213110940439118376ull, {18061, 18076}};
	auto decoded = TransferPreset::Decode(original.Encode());
	REQUIRE(decoded);
	CHECK(decoded->Encode() == original.Encode());
	CHECK(decoded->topology == original.topology);
	CHECK(decoded->anchors == original.anchors);
	// A master has no centroid fit.
	original.reference = false;
	CHECK_FALSE(TransferPreset::Decode(original.Encode()));
	CHECK_FALSE(TransferPreset::Decode("{}"));
	CHECK_FALSE(TransferPreset::Decode("{"));
	CHECK_FALSE(TransferPreset::Decode("ST1 18213110940439118376 18061 18076"));
}

TEST_CASE("Anchor presets reject changed topology and invalid vertex lists", "[MeshAnalysis][Transfer]") {
	using namespace MeshAnalysis;
	std::vector<Triangle> tris{{0, 1, 2}};
	TransferPreset preset;
	preset.topology = TransferTopology(3, tris);
	preset.anchors = {2, 0};
	CHECK(preset.AnchorsFor(3, tris) == std::vector<int>({2, 0}));
	CHECK(preset.AnchorsFor(3, {{0, 2, 1}}).empty());
	CHECK(preset.AnchorsFor(4, tris).empty());
	preset.anchors = {3};
	CHECK(preset.AnchorsFor(3, tris).empty());
}

TEST_CASE("Slider Transfer replaces presets without losing previous data on failure", "[Transfer]") {
	using MeshAnalysis::TransferPreset;
	namespace fs = std::filesystem;
	const auto dir = fs::temp_directory_path() / ("bsos-transfer-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
	REQUIRE(fs::create_directory(dir));
	const auto path = dir / "test.stanchors";
	auto read = [&]() {
		std::ifstream input(path, std::ios::binary);
		return std::string(std::istreambuf_iterator<char>(input), {});
	};
	TransferPreset preset{"3BA", true, 2, true, true, {"Breasts"}, 123, {45}};
	for (int i = 0; i < 10; ++i) {
		preset.anchors = {45 + i};
		REQUIRE(TransferPreset::Save(path, preset.Encode()));
		auto loaded = TransferPreset::Decode(read());
		REQUIRE(loaded);
		CHECK(loaded->Encode() == preset.Encode());
	}
	CHECK_FALSE(TransferPreset::Save(path, "{"));
	CHECK(read() == preset.Encode());
	// A file cannot replace a directory. Check cleanup after a failed rename.
	CHECK_FALSE(TransferPreset::Save(dir, preset.Encode()));
#ifdef _WIN32
	FILE* locked = _wfsopen(path.c_str(), L"rb", _SH_DENYRW);
	REQUIRE(locked);
	TransferPreset other = preset;
	other.anchors = {99};
	const bool saved = TransferPreset::Save(path, other.Encode());
	std::fclose(locked);
	CHECK_FALSE(saved);
#endif
	CHECK(read() == preset.Encode());
	CHECK(fs::remove(path));
	CHECK(fs::remove(dir));
}

TEST_CASE("A moving group cannot hide a stationary replacement on the same shape", "[Transfer]") {
	using namespace MeshAnalysis;
	const std::vector<Vector3> points{{-2, 0, 0}, {-1, 0, 0}, {2, 0, 0}};
	const std::vector<Vector3> prior{{0, 2, 0}, {}, {}};
	std::vector<RigidMotion> motions(2);
	motions[1].movement = {0, 1, 0};
	double rms;
	std::vector<size_t> cleared;
	std::unordered_map<uint16_t, Vector3> changes;
	CHECK_FALSE(TransferChanges(points, {0, 0, 1}, motions, {}, prior, false, rms, cleared));
	REQUIRE(TransferChanges(points, {0, 0, 1}, motions, {}, prior, true, rms, cleared));
	CHECK(cleared == std::vector<size_t>{0});
	REQUIRE(TransferChanges(points, {0, 0, 1}, motions, {}, prior, true, rms, cleared, &changes));
	CHECK(cleared == std::vector<size_t>{0});
	CHECK(changes.at(0).y == -2);
	CHECK(changes.at(2).y == 1);
	REQUIRE(TransferChanges(points, {0, 0, 1}, motions, {}, {{}, {}, {}}, true, rms, cleared));
	CHECK(cleared.empty());
}

TEST_CASE("Centroid fitting follows the patch mean while anchored fitting pins the vertex", "[Transfer]") {
	using namespace MeshAnalysis;
	std::vector<Vector3> points{{3, 4, 0}, {4, 4, 0}, {3, 5, 0}};
	const std::vector<Vector3> delta{{}, {1, 0, 0}, {}};
	const auto center = (points[0] + points[1] + points[2]) / 3.f;
	std::vector<RigidMotion> motions;
	REQUIRE(FitTransfer(points, {{0, 1, 2}}, delta, {0}, TransferMode::Centroid, false, motions));
	CHECK(motions[0].Delta(center).DistanceTo({1.f / 3, 0, 0}) < 1e-5f);
	CHECK(motions[0].fit.samples == 3);
	REQUIRE(FitTransfer(points, {{0, 1, 2}}, delta, {0}, TransferMode::Anchored, false, motions));
	CHECK(motions[0].Delta(points[0]).IsZero(true));
}

TEST_CASE("Auto pairs need both sides and use editor placement for skinned Starfield meshes", "[Transfer]") {
	using namespace MeshAnalysis;
	const std::vector<Vector3> points{{-2, 0, 0}, {}, {2, 0, 0}};
	CHECK(DetectTransferAnchors(points, {{}, {2, 0, 0}}, true).empty());
	CHECK(DetectTransferAnchors({{}, {2, 0, 0}}, points, true).empty());
	CHECK(DetectTransferAnchors(points, {{-0.2f, 0, 0}, {0.2f, 0, 0}}, true) == std::vector<int>{0, 2});
	CHECK(DetectTransferAnchors(points, {{}}, false) == std::vector<int>{1});
	nifly::MatTransform skin;
	skin.translation = {1, 0, 0};
	const auto placed = ShapeToGlobalForConform(skin, true, true).ApplyTransform({});
	CHECK(DetectTransferAnchors({{1, 0, 0}, {70, 0, 0}}, {placed}, false) == std::vector<int>{1});
}

TEST_CASE("Preset anchors and topology must be valid values", "[Transfer]") {
	using namespace MeshAnalysis;
	TransferPreset preset{"Body", true, 0, false, false, {}, 123, {3, 5}};
	const auto data = nlohmann::json::parse(preset.Encode());
	REQUIRE(TransferPreset::Decode(data.dump()));
	auto rejects = [&](const char* key, const nlohmann::json& value) {
		auto changed = data;
		changed[key] = value;
		return !TransferPreset::Decode(changed.dump());
	};
	CHECK(rejects("anchors", nlohmann::json::array()));
	CHECK(rejects("anchors", nlohmann::json::array({3, 3})));
	CHECK(rejects("anchors", nlohmann::json::array({1, 2, 3})));
	CHECK(rejects("anchors", nlohmann::json::array({-1})));
	CHECK(rejects("anchors", nlohmann::json::array({3.5})));
	CHECK(rejects("anchors", nlohmann::json::array({"3"})));
	CHECK(rejects("anchors", nlohmann::json::array({65536})));
	CHECK(rejects("topology", 123));
	CHECK(rejects("topology", "-1"));
	CHECK(rejects("topology", "12a"));
	CHECK(rejects("topology", "99999999999999999999"));
	CHECK(rejects("version", 2));
	CHECK(rejects("mode", 3));
	CHECK(rejects("sliders", nlohmann::json::array({1})));
}

TEST_CASE("A transfer reuses topology but chooses a fresh patch per slider", "[MeshAnalysis][Transfer]") {
	using namespace MeshAnalysis;
	const std::vector<Vector3> points{{1, 0, 0}, {2, 0, 0}, {1, 1, 0}, {2, 1, 0}};
	const std::vector<Triangle> surface{{0, 1, 2}, {1, 3, 2}};
	TransferSource source(points, surface, {0}, false);
	std::vector<RigidMotion> motions;
	// Collapse the first ring onto the X axis. The next ring is still usable.
	std::vector<Vector3> delta(points.size());
	delta[2] = {0, -1, 0};
	REQUIRE(source.Fit(delta, TransferMode::Anchored, motions));
	CHECK(motions.front().fit.samples == 3);
	CHECK(motions.front().fit.NeedsReview());
	delta[3] = {0, -1, 0};
	CHECK_FALSE(source.Fit(delta, TransferMode::Anchored, motions));

	// A quarter turn about (1,0,0) needs just the first ring.
	delta = {{}, {-1, 1, 0}, {-1, -1, 0}, {0, 12, 0}};
	REQUIRE(source.Fit(delta, TransferMode::Anchored, motions));
	const auto& motion = motions.front();
	CHECK(motion.fit.samples == 2);
	CHECK_FALSE(motion.fit.NeedsReview());
	const Vector3 rest{3, 0, 0};
	const auto end = rest + motion.Delta(rest);
	CHECK(end.DistanceTo({1, 2, 0}) < 1e-5f);
	CHECK(end.DistanceTo(points[0]) == Catch::Approx(2));
	CHECK((rest + motion.Delta(rest) * 0.5f).DistanceTo(points[0]) == Catch::Approx(std::sqrt(2.f)));

	// Receiver-local offsets must not include the receiver's own translation.
	nifly::MatTransform receiver;
	receiver.translation = {3, 0, 0};
	receiver.rotation = nifly::Matrix3(0, 1, 0, -1, 0, 0, 0, 0, 1);
	receiver.scale = 0.5f;
	const std::vector<Vector3> target{rest, {5, 0, 0}};
	REQUIRE(receiver.ApplyTransform({0, 4, 0}) == target[1]);
	std::unordered_map<uint16_t, Vector3> changes;
	std::vector<size_t> cleared;
	double rms;
	REQUIRE(TransferChanges(target, {0, 0}, motions, receiver.InverseTransform(), {{}, {}}, false, rms, cleared, &changes));
	const auto p = receiver.ApplyTransform(changes.at(0));
	const auto q = receiver.ApplyTransform(Vector3(0, 4, 0) + changes.at(1));
	CHECK(p.DistanceTo({1, 2, 0}) < 1e-5f);
	CHECK(q.DistanceTo({1, 4, 0}) < 1e-5f);
	CHECK(p.DistanceTo(q) == Catch::Approx(2));

	// A stretch should raise a warning without scaling the accessory.
	delta = {{}, {1, 0, 0}, {0, 1, 0}, {}};
	REQUIRE(source.Fit(delta, TransferMode::Anchored, motions));
	CHECK(motions.front().fit.NeedsReview());
	CHECK(motions.front().Delta(rest).IsZero(true));
}

TEST_CASE("Master groups retain separate corrections across sliders", "[MeshAnalysis][Transfer]") {
	using namespace MeshAnalysis;
	const std::vector<Vector3> points{{-2, 0, 0}, {-1, 0, 0}, {-2, 1, 0}, {2, 0, 0}, {1, 0, 0}, {2, 1, 0}};
	const std::vector<Triangle> surface{{0, 1, 2}, {3, 4, 5}};
	TransferSource master(points, surface, {0, 3}, true);
	std::vector<RigidMotion> motions;
	std::vector<Vector3> delta(points.size());
	for (int k : {0, 1}) {
		std::fill(delta.begin(), delta.end(), Vector3());
		std::fill_n(delta.begin() + k * 3, 3, Vector3(0, 2, 0));
		REQUIRE(master.Fit(delta, TransferMode::Centroid, motions));
		REQUIRE(motions.size() == 2);
		CHECK(motions[k].Delta({4, 1, 0}).DistanceTo({0, 2, 0}) < 1e-5f);
		CHECK(motions[1 - k].Delta({4, 1, 0}).IsZero());
	}
	CHECK_FALSE(FitTransfer({{1, 0, 0}, {1, 0, 0}}, {}, {{}, {0, 2, 0}}, {0, 1}, TransferMode::Move, false, motions));
}

TEST_CASE("Uniform transfer scaling is optional and preserves the fitted pivot", "[MeshAnalysis][Transfer]") {
	using namespace MeshAnalysis;
	const std::vector<Vector3> points{{4, 2, 1}, {5, 2, 1}, {4, 3, 1}};
	const std::vector<Triangle> triangles{{0, 1, 2}};
	for (bool master : {false, true}) {
		TransferSource rigid(points, triangles, {0}, master);
		TransferSource scaled(points, triangles, {0}, master, true);
		for (float factor : {0.5f, 2.0f}) {
			// Rotate 90 degrees around Z, scale and translate.
			const std::vector<Vector3> delta{{1, 2, 0}, {0, 2 + factor, 0}, {1 - factor, 1, 0}};
			std::vector<RigidMotion> motions;
			for (auto mode : {TransferMode::Anchored, TransferMode::Centroid}) {
				REQUIRE(rigid.Fit(delta, mode, motions));
				CHECK(motions.front().turn.scale == 1.0);
				REQUIRE(scaled.Fit(delta, mode, motions));
				REQUIRE(motions.size() == 1);
				CHECK(motions.front().turn.scale == Catch::Approx(factor));
				CHECK(motions.front().fit.rms < 1e-5);
				CHECK(motions.front().Delta(points[0]).DistanceTo(delta[0]) < 1e-5f);
				CHECK(motions.front().Delta({4, 2, 3}).DistanceTo({1, 2, 2 * factor - 2}) < 1e-5f);
			}
			REQUIRE(scaled.Fit(delta, TransferMode::Move, motions));
			CHECK(motions.front().turn.scale == 1.0);
		}
	}
}

TEST_CASE("Preset scaling needs a mode that rotates", "[Transfer]") {
	using namespace MeshAnalysis;
	TransferPreset preset{"Body", true, 1, true, false, {"Size"}, 123, {0}};
	auto decoded = TransferPreset::Decode(preset.Encode());
	REQUIRE(decoded);
	CHECK(decoded->allowScale);
	auto data = nlohmann::json::parse(preset.Encode());
	data["allowScale"] = "false";
	CHECK_FALSE(TransferPreset::Decode(data.dump()));
	data.erase("allowScale");
	CHECK_FALSE(TransferPreset::Decode(data.dump()));
	preset.mode = 0;
	decoded = TransferPreset::Decode(preset.Encode());
	REQUIRE(decoded);
	CHECK_FALSE(decoded->allowScale);
}
