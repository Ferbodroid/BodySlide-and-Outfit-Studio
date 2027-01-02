#include "OutfitProjectFixture.h"
#include "components/UndoHistory.h"

#include <catch2/catch_approx.hpp>

#include <algorithm>
#include <cmath>

using namespace ProjectTest;

TEST_CASE("Rest-space slider undo and redo work without a viewport mesh", "[OutfitProject][Transfer]") {
	ProjectFixture f;
	UndoStateProject step;
	const Vector3 movement(1, -2, 3);
	REQUIRE(f.ops.ChangeSliderDeltas(f.skirt, "Grow", {{0, movement}}, step).ok);
	f.host.meshes.clear();
	std::vector<Vector3> data;
	f.ops.ApplyShapeEdits(step, true);
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Grow", data).ok);
	REQUIRE_FALSE(data.empty());
	CHECK(data.front().IsZero(true));
	f.ops.ApplyShapeEdits(step, false);
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Grow", data).ok);
	CHECK((data.front() - movement).IsZero(true));
}

TEST_CASE("Transfer analysis and application agree without a dialog", "[OutfitProject][Transfer]") {
	SavedProjectFixture f;
	SliderTransferTarget target;
	target.shape = f.skirt;
	std::vector<Vector3> source;
	nifly::MatTransform sourceTransform, targetTransform;
	REQUIRE(f.ops.GetTransferGeometry(f.body, source, sourceTransform));
	REQUIRE(f.ops.GetTransferGeometry(f.skirt, target.points, targetTransform));
	target.toLocal = targetTransform.InverseTransform();
	target.groups.resize(target.points.size(), 0);
	SliderTransferBatch batch;
	batch.name = "Grow";
	const std::vector<Triangle> surface;
	MeshAnalysis::TransferSource geometry(source, surface, {0}, false);
	REQUIRE(f.ops.PlanSliderTransfer(f.body, geometry, sourceTransform, MeshAnalysis::TransferMode::Move, {target}, false, batch) == TransferStatus::Ready);
	REQUIRE(batch.targets.size() == 1);
	CHECK(batch.targets.front().clearedGroups.empty());
	SliderTransferBatch::Match match{};
	std::unordered_map<uint16_t, Vector3> changes;
	REQUIRE(f.ops.CalculateSliderTransfer(batch, target, false, match, &changes));
	CHECK(match.rms == Catch::Approx(batch.targets.front().rms));
	CHECK(changes.size() == target.points.size());
	std::vector<Vector3> before, after;
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, batch.name, before).ok);
	UndoStateProject undo;
	REQUIRE(f.ops.ApplySliderTransfer(batch, {target}, false, undo).ok);
	REQUIRE(undo.usss.size() == 1);
	CHECK_FALSE(f.ops.CalculateSliderTransfer(batch, target, false, match));
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, batch.name, after).ok);
	auto holds = [&](const std::vector<Vector3>& expected) {
		std::vector<Vector3> now;
		if (!f.ops.GetSliderDeltas(f.skirt, batch.name, now).ok || now.size() != expected.size())
			return false;
		for (size_t i = 0; i < now.size(); ++i)
			if (!(now[i] - expected[i]).IsZero(true))
				return false;
		return true;
	};
	f.ops.ApplyShapeEdits(undo, true);
	CHECK(holds(before));
	f.ops.ApplyShapeEdits(undo, false);
	CHECK(holds(after));
	SECTION("An identical transfer remains a no-op after saving and reopening") {
		REQUIRE(f.Save().empty());
		NonInteractiveHost host;
		OutfitProject copy{f.skeleton, &host, false};
		REQUIRE(copy.LoadFromSliderSet((f.projectFolder.path / "SliderSets" / "A.osp").u8string(), "A") == 0);
		ProjectOperations reopened(copy, f.editor);
		target.shape = copy.GetWorkNif()->FindBlockByName<NiShape>("Skirt");
		REQUIRE(target.shape);
		CHECK_FALSE(reopened.CalculateSliderTransfer(batch, target, true, match, &changes));
		CHECK(changes.empty());
	}
	SECTION("Sharing the receiver with another shape prevents the write") {
		f.project.activeSet.AddShapeTarget("Body", f.project.ShapeToTarget("Skirt"));
		CHECK_FALSE(f.ops.ValidateTransferWrites({batch}, {target}).ok);
	}
	SECTION("A converted toggle no longer accepts position edits") {
		size_t index;
		REQUIRE(f.project.SliderIndexFromName(batch.name, index));
		f.project.SetSliderToggle(index, true);
		CHECK_FALSE(f.ops.ValidateTransferWrites({batch}, {target}).ok);
	}
	SECTION("A morph changed since the analysis is not written") {
		f.ops.ApplyShapeEdits(undo, true);
		REQUIRE(f.ops.SetSliderDeltas(f.skirt, batch.name, {{0, {0, 0, 1}}}, false).ok);
		UndoStateProject again;
		CHECK_FALSE(f.ops.ApplySliderTransfer(batch, {target}, false, again).ok);
		CHECK(again.usss.empty());
	}
}

TEST_CASE("Split NIF targets share anchor coverage and undo stationary replacement", "[OutfitProject][Transfer]") {
	using namespace MeshAnalysis;
	ProjectFixture f;
	REQUIRE(f.project.ImportNIF(WriteGridNif(f.folder.path, "Right.nif", "Right", 2, 0), false) == 0);
	auto* nif = f.project.GetWorkNif();
	auto* right = nif->FindBlockByName<NiShape>("Right");
	REQUIRE(right);
	std::vector<Vector3> leftPoints, rightPoints;
	REQUIRE(nif->GetVertsForShape(f.skirt, leftPoints));
	REQUIRE(nif->GetVertsForShape(right, rightPoints));
	for (auto& v : leftPoints)
		v.x -= 12;
	nif->SetVertsForShape(f.skirt, leftPoints);
	f.host.BuildMeshes();
	std::vector<Triangle> leftTris, rightTris;
	f.skirt->GetTriangles(leftTris);
	right->GetTriangles(rightTris);
	std::vector<Vector3> pivots{{-7, 5, 0}, {5, 5, 0}};
	std::vector<size_t> counts(2), leftGroups, rightGroups;
	REQUIRE(AssignTransferParts(leftPoints, leftTris, pivots, leftGroups, &counts));
	CHECK(counts[1] == 0);
	REQUIRE(AssignTransferParts(rightPoints, rightTris, pivots, rightGroups, &counts));
	CHECK(counts[0] == leftPoints.size());
	CHECK(counts[1] == rightPoints.size());
	std::vector<RigidMotion> motions;
	REQUIRE(FitTransfer(pivots, {}, {{0, 1, 0}, {}}, {0, 1}, TransferMode::Move, false, motions));
	REQUIRE(f.ops.SetSliderDeltas(right, "Grow", {{0, {0, 0, 2}}}, false).ok);
	std::vector<Vector3> leftOld, rightOld;
	REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Grow", leftOld).ok);
	REQUIRE(f.ops.GetSliderDeltas(right, "Grow", rightOld).ok);
	std::unordered_map<uint16_t, Vector3> changes;
	double rms;
	std::vector<size_t> clearedGroups;
	UndoStateProject step;
	REQUIRE(TransferChanges(leftPoints, leftGroups, motions, {}, leftOld, false, rms, clearedGroups, &changes));
	CHECK(clearedGroups.empty());
	REQUIRE(f.ops.ChangeSliderDeltas(f.skirt, "Grow", changes, step).ok);
	CHECK_FALSE(TransferChanges(rightPoints, rightGroups, motions, {}, rightOld, false, rms, clearedGroups, &changes));
	CHECK(changes.empty());
	REQUIRE(TransferChanges(rightPoints, rightGroups, motions, {}, rightOld, true, rms, clearedGroups, &changes));
	CHECK(clearedGroups == std::vector<size_t>{1});
	REQUIRE(f.ops.ChangeSliderDeltas(right, "Grow", changes, step).ok);
	REQUIRE(step.usss.size() == 2);
	auto verify = [&](bool applied) {
		std::vector<Vector3> leftNow, rightNow;
		REQUIRE(f.ops.GetSliderDeltas(f.skirt, "Grow", leftNow).ok);
		REQUIRE(f.ops.GetSliderDeltas(right, "Grow", rightNow).ok);
		for (size_t i = 0; i < leftNow.size(); i++)
			CHECK((leftNow[i] - (applied ? Vector3(0, 1, 0) : leftOld[i])).IsZero(true));
		for (size_t i = 0; i < rightNow.size(); i++)
			CHECK((rightNow[i] - (applied ? Vector3() : rightOld[i])).IsZero(true));
		if (applied)
			CHECK_FALSE(TransferChanges(rightPoints, rightGroups, motions, {}, rightNow, true, rms, clearedGroups));
	};
	verify(true);
	f.ops.ApplyShapeEdits(step, true);
	verify(false);
	f.ops.ApplyShapeEdits(step, false);
	verify(true);
}

TEST_CASE("Slider transfer rejects colliding storage before the first write", "[OutfitProject][Transfer]") {
	ProjectFixture f;
	f.project.AddEmptySlider("2Grow");
	REQUIRE(f.project.ImportNIF(WriteGridNif(f.folder.path, "Skirt2.nif", "Skirt2", 2, 0), false) == 0);
	SliderTransferTarget left, right;
	left.shape = f.skirt;
	right.shape = f.project.GetWorkNif()->FindBlockByName<NiShape>("Skirt2");
	REQUIRE(right.shape);
	SliderTransferBatch a, b;
	a.name = "2Grow";
	a.targets.push_back({0, 0, {}});
	b.name = "Grow";
	b.targets.push_back({1, 0, {}});
	REQUIRE(f.ops.ValidateTransferWrites({a}, {left, right}).ok);
	REQUIRE(f.ops.ValidateTransferWrites({b}, {left, right}).ok);
	CHECK_FALSE(f.ops.ValidateTransferWrites({a, b}, {left, right}).ok);
	REQUIRE(f.ops.SetSliderDeltas(left.shape, a.name, {{0, {0, 1, 0}}}, false).ok);
	CHECK_FALSE(f.ops.ValidateTransferWrites({b}, {left, right}).ok);
}

TEST_CASE("Slider Transfer writes one undo step per slider across 10 receivers and 41 sliders", "[OutfitProject][Transfer]") {
	ProjectFixture f;
	std::vector<SliderTransferTarget> targets(10);
	for (int k = 0; k < 10; ++k) {
		const auto name = "Receive" + std::to_string(k);
		REQUIRE(f.project.ImportNIF(WriteGridNif(f.folder.path, name + ".nif", name, 140, 0.2f + k), false) == 0);
		auto& target = targets[k];
		target.shape = f.project.GetWorkNif()->FindBlockByName<NiShape>(name);
		nifly::MatTransform transform;
		REQUIRE(f.ops.GetTransferGeometry(target.shape, target.points, transform));
		target.toLocal = transform.InverseTransform();
		target.groups.resize(target.points.size());
	}

	std::vector<SliderTransferBatch> plan(41);
	for (int i = 0; i < 41; ++i) {
		auto& batch = plan[i];
		batch.name = "Lift" + std::to_string(i);
		f.project.AddEmptySlider(batch.name);
		batch.motions.resize(1);
		batch.motions[0].movement = {0, 2, 0};
		for (int j = 0; j < 10; ++j) {
			SliderTransferBatch::Match match{};
			match.index = j;
			REQUIRE(f.ops.CalculateSliderTransfer(batch, targets[j], false, match));
			batch.targets.push_back(match);
		}
	}
	REQUIRE(f.ops.ValidateTransferWrites(plan, targets).ok);

	UndoHistory history;
	for (auto& batch : plan) {
		auto undo = std::make_unique<UndoStateProject>();
		REQUIRE(f.ops.ApplySliderTransfer(batch, targets, false, *undo).ok);
		CHECK(undo->usss.size() == targets.size());
		history.PushState(std::move(undo));
	}

	auto moved = [&](size_t slider, size_t target) {
		std::vector<Vector3> data;
		return f.ops.GetSliderDeltas(targets[target].shape, plan[slider].name, data).ok && !data.empty() && !data[0].IsZero(true);
	};
	for (bool undo : {true, false}) {
		int count = 0;
		while (undo ? history.CanUndo() : history.CanRedo()) {
			auto* state = undo ? history.GetCurState() : history.GetNextState();
			REQUIRE(state);
			f.ops.ApplyShapeEdits(*state, undo);
			if (undo)
				history.BackStepHistory();
			else
				history.ForwardStepHistory();
			++count;
		}
		CHECK(count == 40);
		// The first slider fell out of the 40 step history and stays.
		for (size_t j = 0; j < targets.size(); ++j) {
			CAPTURE(undo, j);
			CHECK(moved(0, j));
			CHECK(moved(1, j) == !undo);
			CHECK(moved(40, j) == !undo);
		}
	}
}
