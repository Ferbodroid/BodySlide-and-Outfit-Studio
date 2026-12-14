#include "components/PoseData.h"
#include "components/TransferPreset.h"
#include <fstream>
#include "components/RefTemplates.h"
#include "mcp/OutfitStudioMcp.h"
#include "mcp/McpSnapshots.h"
#include "outfitstudio/OutfitStudioSession.h"
#include "project/AutomationRunner.h"
#include "project/OutfitProject.h"
#include "project/ProjectOperations.h"
#include "project/StudioSession.h"
#include "render/ViewState.h"
#include "utils/ConfigurationManager.h"
#include "utils/MainThreadDispatcher.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <httplib.h>
#include <future>

#include <algorithm>
#include <filesystem>
#include <cmath>
#include <set>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <vector>

using nlohmann::json;
using nifly::NifFile;
using nifly::NiShape;
using nifly::Triangle;
using nifly::Vector2;
using nifly::Vector3;

namespace {
// Folder of its own for each test, so test processes running at the same time don't share files
struct TempFolder {
	std::filesystem::path path;

	TempFolder() {
		std::random_device random;
		path = std::filesystem::temp_directory_path() / ("BSOSTests-" + std::to_string(random()));
		std::filesystem::create_directories(path);
	}

	~TempFolder() {
		std::error_code error;
		std::filesystem::remove_all(path, error);
	}
};

struct TargetGameScope {
	int previous = 0;

	explicit TargetGameScope(TargetGame game) {
		previous = Config.GetIntValue("TargetGame");
		Config.SetValue("TargetGame", static_cast<int>(game));
	}

	~TargetGameScope() { Config.SetValue("TargetGame", previous); }
};

// Flat grid at height z, (n + 1) x (n + 1) vertices spanning 0 to 10, saved as a NIF with one shape
std::string WriteGridNif(const std::filesystem::path& dir, const std::string& fileName, const std::string& shapeName, int n, float z, float offsetX = 0.0f) {
	std::vector<Vector3> verts;
	std::vector<Triangle> tris;
	std::vector<Vector2> uvs;
	for (int y = 0; y <= n; y++)
		for (int x = 0; x <= n; x++) {
			verts.emplace_back(offsetX + x * 10.0f / n, y * 10.0f / n, z);
			uvs.emplace_back(static_cast<float>(x) / n, static_cast<float>(y) / n);
		}
	for (int y = 0; y < n; y++)
		for (int x = 0; x < n; x++) {
			uint16_t i = static_cast<uint16_t>(y * (n + 1) + x);
			tris.emplace_back(i, static_cast<uint16_t>(i + 1), static_cast<uint16_t>(i + n + 1));
			tris.emplace_back(static_cast<uint16_t>(i + 1), static_cast<uint16_t>(i + n + 2), static_cast<uint16_t>(i + n + 1));
		}

	NifFile nif;
	nif.Create(nifly::NiVersion::getSSE());
	nif.CreateShapeFromData(shapeName, &verts, &tris, &uvs);

	auto path = dir / fileName;
	REQUIRE(nif.Save(path) == 0);
	return path.string();
}

// Unattended host with a CPU mesh per shape, the way the window keeps its GL meshes
class MeshHost : public SwitchableHost {
public:
	OutfitProject* project = nullptr;
	std::map<std::string, std::unique_ptr<Mesh>> meshes;

	std::function<void()> onMeshRead;

	MeshHost() { SetInteractive(false); }

	Mesh* GetShapeMesh(const std::string& shapeName) override {
		if (onMeshRead)
			onMeshRead();
		auto it = meshes.find(shapeName);
		return it != meshes.end() ? it->second.get() : nullptr;
	}

	void BuildMeshes() {
		meshes.clear();
		for (auto& name : project->GetWorkNif()->GetShapeNames())
			meshes[name] = Mesh::CreateFromShape(project->GetWorkNif(), name);
	}
};

// A session without a window or a view: what the MCP tools and the automation runner need to run headless
class TestSession : public IStudioSession {
public:
	AnimSkeleton skeleton;
	MeshHost host;
	OutfitProject project{skeleton, &host, false};
	EditorState editor;
	PoseDataCollection poses;
	std::vector<RefTemplate> refTemplates;
	MainThreadDispatcher dispatcher{[] {}};
	std::vector<std::string> selectedShapes;
	bool pendingChanges = false;
	int progressDepth = 0;
	PivotAnchorState pivotAnchorState;
	std::string busy;
	bool failRefresh = false;
	bool failEditor = false;
	std::function<void()> onNextEditor;

	TestSession() { host.project = &project; }

	OutfitProject* GetProject() override { return &project; }
	EditorState& Editor() override {
		if (onNextEditor) {
			auto callback = std::move(onNextEditor);
			onNextEditor = nullptr;
			callback();
		}
		if (failEditor)
			throw std::runtime_error("Editor unavailable");
		return editor;
	}
	SwitchableHost& Host() override { return host; }
	PoseDataCollection& Poses() override { return poses; }
	AnimSkeleton& Skeleton() override { return skeleton; }
	const std::vector<RefTemplate>& GetRefTemplates() override { return refTemplates; }
	void UpdateReferenceTemplates() override {}

	bool HasPendingChanges() override { return pendingChanges; }
	void SetPendingChanges(bool pending = true) override { pendingChanges = pending; }
	void UpdateTitle() override {}

	MainThreadDispatcher& Dispatcher() override { return dispatcher; }
	std::string GetBusyReason() override { return busy; }
	bool InProgress() override { return progressDepth > 0; }
	void StartProgress(const std::string&) override { progressDepth++; }
	void EndAllProgress() override { progressDepth = 0; }
	void SetProgressListener(std::function<void(int, const std::string&)>) override {}

	bool LoadProject(const std::string&, const std::string& = "") override { return false; }
	void ResetProject() override {}
	bool LoadMeshFromArchive(const std::string&, const std::string&, bool) override { return false; }
	int ImportOBJWithDialog(const std::string&) override { return 1; }
#ifdef USE_FBXSDK
	int ImportFBXWithDialog(const std::string&) override { return 1; }
#endif
	void RefreshArchiveBrowser() override {}
	void RetryMissingTextures() override {}

	NiShape* GetActiveShape() override { return nullptr; }
	std::vector<std::string> GetSelectedShapeNames() override { return selectedShapes; }
	bool SelectShapes(const std::vector<std::string>& shapeNames) override {
		selectedShapes = shapeNames;
		return true;
	}
	void SetBaseShape() override {}
	void UpdateShapeReference(NiShape*, NiShape*) override {}
	void RefreshGUIFromProj(bool = true, bool = true) override { host.BuildMeshes(); }
	void MeshFromProj(NiShape*, bool = false) override { host.BuildMeshes(); }
	void MeshesFromProj(bool = false) override { host.BuildMeshes(); }
	void RefreshSegmentTree() override {}
	void RefreshPartitionTree() override {}

	void CreateSetSliders() override {}
	std::string NewSlider(const std::string& suggestedName = "", bool = false) override { return suggestedName; }
	void SetSliderValue(size_t index, int val) override { project.SliderValue(index) = val / 100.0f; }
	void SetSliderValue(const std::string& name, int val) override { project.SliderValue(name) = val / 100.0f; }
	void ApplySliders(bool = true) override {}
	void EnterSliderEdit(const std::string& = "") override {}
	void ExitSliderEdit() override {}

	void GetNormalizeBones(std::vector<std::string>*, std::vector<std::string>*) override {}
	void RefreshGUIWeightColors() override {}
	void UpdateAnimationGUI() override {}
	void UpdateBones() override {}
	void PoseToGUI() override {}
	std::string SaveCurrentPose(const std::string&) override { return "No poses without a window"; }
	std::string SaveCurrentPoseFile(const std::string&) override { return "No poses without a window"; }
	void PoseToMesh() override {}

	Mesh* GetMesh(const std::string& shapeName) override { return host.GetShapeMesh(shapeName); }
	void RenameMesh(const std::string& shapeName, const std::string& newShapeName) override {
		auto it = host.meshes.find(shapeName);
		if (it == host.meshes.end())
			return;
		auto mesh = std::move(it->second);
		host.meshes.erase(it);
		mesh->shapeName = newShapeName;
		host.meshes[newShapeName] = std::move(mesh);
	}
	void GetShapeMask(std::unordered_map<uint16_t, float>& mask, const std::string& shapeName) override {
		if (Mesh* m = GetMesh(shapeName))
			for (int i = 0; i < m->nVerts; i++)
				if (m->mask[i] != 0.0f)
					mask[i] = m->mask[i];
	}
	void GetShapeUnmasked(std::unordered_map<uint16_t, float>& mask, const std::string& shapeName) override {
		if (Mesh* m = GetMesh(shapeName))
			for (int i = 0; i < m->nVerts; i++)
				if (m->mask[i] == 0.0f)
					mask[i] = m->mask[i];
	}
	void SetShapeMask(std::unordered_map<uint16_t, float>& mask, const std::string& shapeName) override {
		if (Mesh* m = GetMesh(shapeName))
			for (int i = 0; i < m->nVerts; i++)
				m->mask[i] = mask.count(i) ? mask[i] : 0.0f;
	}
	void InvertMaskTris(std::unordered_map<uint16_t, float>&, const std::string&) override {}
	std::unordered_map<std::string, std::vector<float>> StashMasks() override { return {}; }
	void UnstashMasks(const std::unordered_map<std::string, std::vector<float>>&) override {}
	void ApplyMaskChanges(const std::vector<Mesh*>& meshes, const std::function<std::unordered_map<int, float>(Mesh&)>& changesForMesh) override {
		for (Mesh* m : meshes)
			for (auto& change : changesForMesh(*m))
				m->mask[change.first] = change.second;
	}
	void FillVertexColors() override {}

	void ApplyUndoState(UndoStateProject* step, bool undo, bool = true) override {
		REQUIRE(step);
		REQUIRE(step->undoType == UndoType::VertexPosition);
		for (auto& change : step->usss) {
			auto* mesh = GetMesh(change.shapeName);
			REQUIRE(mesh);
			for (const auto& [vertex, point] : (undo ? change.pointStartState : change.pointEndState))
				mesh->verts[vertex] = point;
			if (step->sliderName.empty()) {
				auto* shape = project.GetWorkNif()->FindBlockByName<NiShape>(change.shapeName);
				REQUIRE(shape);
				project.UpdateShapeFromMesh(shape, mesh);
			}
		}
		if (!step->sliderName.empty())
			ProjectOperations(project, editor).ApplyShapeEdits(*step, undo);
	}
	void ActiveShapesUpdated(UndoStateProject*, bool = false) override {}
	bool UndoStroke() override {
		auto* step = editor.undoHistory.GetCurState();
		if (!step)
			return false;
		ApplyUndoState(step, true);
		return editor.undoHistory.BackStepHistory();
	}
	bool RedoStroke() override {
		if (!editor.undoHistory.CanRedo())
			return false;
		editor.undoHistory.ForwardStepHistory();
		ApplyUndoState(editor.undoHistory.GetCurState(), false);
		return true;
	}
	void UpdateUndoTools() override {}
	void RestoreEditSnapshot(const EditSnapshot& snapshot) override {
		editor.undoHistory.ClearHistory();
		ProjectOperations ops(project, editor);
		ApplyRefresh(ops.RestoreSnapshot(snapshot));
		ops.RestoreMasks(snapshot);
	}
	void ApplyRefresh(RefreshFlags flags) override {
		if (failRefresh)
			throw std::runtime_error("Refresh interrupted");
		if (HasRefresh(flags, RefreshFlags::ShapeList) || HasRefresh(flags, RefreshFlags::Meshes))
			host.BuildMeshes();
	}
	bool GetSegmentMode() override { return false; }

	GLSurface* View() override { return nullptr; }
	void Render() override {}
	bool RenderViewImage(int, int, wxImage&) override { return false; }
	ViewState GetViewState() override { return {}; }
	void SetViewState(const ViewState&) override {}
	bool GetShapeDisplayMode(const std::string&, ShapeDisplayMode&) override { return false; }
	bool SetShapeDisplayMode(const std::string&, ShapeDisplayMode) override { return false; }
	bool FrameShapes(const std::vector<std::string>&) override { return false; }
	bool FrameVertices(const std::string&, const std::vector<int>&) override { return false; }
	bool FrameBone(const std::string&, float = 0.1f) override { return false; }
	bool IsOverlayShown(ViewOverlay) override { return false; }
	void ShowOverlay(ViewOverlay, bool) override {}

	PivotAnchorState GetPivotAnchorState() override { return pivotAnchorState; }
	bool SetPivotAnchorState(const PivotAnchorState& state, std::string& outError) override {
		if (state.captureActive || state.editingActive || state.physicsActive) {
			outError = "Anchor capture is read-only.";
			return false;
		}
		if (state.selectedIndex < -1 || state.selectedIndex >= static_cast<int>(state.anchors.size())
			|| (state.anchors.empty() && state.selectedIndex != -1)) {
			outError = "Selected anchor is out of range.";
			return false;
		}
		std::set<std::pair<std::string, int>> seen;
		for (const auto& anchor : state.anchors) {
			Mesh* mesh = GetMesh(anchor.shapeName);
			if (!mesh || anchor.vertexIndex < 0 || anchor.vertexIndex >= mesh->nVerts
				|| !std::isfinite(anchor.radius) || anchor.radius < 0.0f || anchor.radius > 1000.0f
				|| !seen.emplace(anchor.shapeName, anchor.vertexIndex).second) {
				outError = "Invalid pivot anchor.";
				return false;
			}
		}
		if (!std::isfinite(state.markerTransparency) || state.markerTransparency < 0.0f || state.markerTransparency > 1.0f) {
			outError = "Invalid marker transparency.";
			return false;
		}
		pivotAnchorState = state;
		return true;
	}
};

// A session with a body grid as the reference, with a "Grow" slider, and a skirt grid above it
struct SessionFixture {
	TargetGameScope targetGame{SKYRIMSE};
	TempFolder folder;
	TestSession session;

	SessionFixture() {
		OutfitProject& project = session.project;
		REQUIRE(project.LoadReferenceNif(WriteGridNif(folder.path, "Body.nif", "Body", 10, 0.0f), "Body") == 0);
		REQUIRE(project.ImportNIF(WriteGridNif(folder.path, "Skirt.nif", "Skirt", 6, 0.5f), false) == 0);

		NiShape* body = project.GetWorkNif()->FindBlockByName<NiShape>("Body");
		REQUIRE(body);
		project.AddEmptySlider("Grow");
		TargetDataDiffs grow;
		for (uint16_t i = 0; i < body->GetNumVertices(); i++)
			grow[i] = Vector3(0.0f, 0.0f, 1.0f);
		project.SetSliderFromDiff("Grow", body, grow);

		session.host.BuildMeshes();
	}

	bool HasShape(const std::string& name) { return session.project.GetWorkNif()->FindBlockByName<NiShape>(name) != nullptr; }
};
} // namespace

TEST_CASE("Automation steps run on a session without a window", "[StudioSession]") {
	SessionFixture f;
	AutomationRunner runner(f.session);
	runner.SetHeadless(true);
	runner.BeginRun({});

	AutomationStep rename;
	rename.type = AutomationStepType::RenameShape;
	rename.renameOldName = "Skirt";
	rename.renameNewName = "Dress";
	REQUIRE(runner.RunStep(rename) == 0);
	CHECK(f.HasShape("Dress"));
	CHECK_FALSE(f.HasShape("Skirt"));
	CHECK(f.session.GetMesh("Dress"));

	AutomationStep deleteSlider;
	deleteSlider.type = AutomationStepType::DeleteSlider;
	deleteSlider.deleteSliderNames = {"Grow"};
	REQUIRE(runner.RunStep(deleteSlider) == 0);
	CHECK(f.session.project.SliderCount() == 0);
}

TEST_CASE("MCP tools run on a session without a window", "[StudioSession]") {
	SessionFixture f;
	OutfitStudioMcp mcp(f.session);

	McpToolResult status = mcp.CallTool("get_status", json::object());
	REQUIRE_FALSE(status.isError);
	CHECK(status.data["outfitShapes"] == json::array({"Skirt"}));
	CHECK(status.data["reference"]["shape"] == "Body");
	CHECK(status.data["sliderCount"] == 1);

	CHECK(mcp.CallTool("no_such_tool", json::object()).isError);
	CHECK(mcp.CallTool("rename_shape", {{"shape", "Missing"}, {"newName", "Dress"}}).isError);

	// A tool the window can't undo takes an automatic snapshot first, which brings the shape back
	McpToolResult rename = mcp.CallTool("rename_shape", {{"shape", "Skirt"}, {"newName", "Dress"}});
	REQUIRE_FALSE(rename.isError);
	CHECK(f.HasShape("Dress"));
	CHECK(f.session.GetMesh("Dress"));
	REQUIRE(rename.data["autoSnapshot"].is_string());

	McpToolResult restore = mcp.CallTool("snapshot_restore", {{"name", rename.data["autoSnapshot"]}});
	REQUIRE_FALSE(restore.isError);
	CHECK(f.HasShape("Skirt"));
	CHECK_FALSE(f.HasShape("Dress"));
	CHECK(f.session.GetMesh("Skirt"));
}


TEST_CASE("MCP reads and sets anchored gizmo state", "[StudioSession][MCP][Anchors]") {
	SessionFixture f;
	OutfitStudioMcp mcp(f.session);

	McpToolResult initial = mcp.CallTool("get_pivot_anchors", json::object());
	REQUIRE_FALSE(initial.isError);
	CHECK(initial.data["anchors"].empty());
	CHECK(initial.data["captureActive"] == false);
	CHECK(initial.data["markerTransparency"] == 0.5f);

	McpToolResult set = mcp.CallTool("set_pivot_anchor_state", {
		{"anchors", json::array({json{{"shape", "Body"}, {"vertex", 60}, {"radius", 0.75}}})},
		{"selected", 0},
		{"individualOrigins", true},
		{"normalOrientation", true},
		{"showOriginAxes", true},
		{"gizmoXMirror", true},
		{"markerTransparency", 0.25}
	});
	REQUIRE_FALSE(set.isError);
	CHECK(set.data["anchors"].size() == 1);
	CHECK(set.data["anchors"][0]["shape"] == "Body");
	CHECK(set.data["anchors"][0]["vertex"] == 60);
	CHECK(set.data["anchors"][0]["radius"] == 0.75f);
	CHECK(set.data["selected"] == 0);
	CHECK(set.data["individualOrigins"] == true);
	CHECK(set.data["normalOrientation"] == true);
	CHECK(set.data["showOriginAxes"] == true);
	CHECK(set.data["gizmoXMirror"] == true);
	CHECK(set.data["markerTransparency"] == 0.25f);

	McpToolResult partial = mcp.CallTool("set_pivot_anchor_state", {{"markerTransparency", 0.5}});
	REQUIRE_FALSE(partial.isError);
	CHECK(partial.data["anchors"].size() == 1);
	CHECK(partial.data["selected"] == 0);
	CHECK(partial.data["individualOrigins"] == true);
	CHECK(partial.data["normalOrientation"] == true);
	CHECK(partial.data["markerTransparency"] == 0.5f);

	CHECK(partial.data["showOriginAxes"] == true);
	CHECK(partial.data["gizmoXMirror"] == true);
	CHECK(partial.data["anchors"] == set.data["anchors"]);
	for (const auto& invalid : std::vector<json>{
			{{"selected", 1}}, {{"selected", 4294967296ULL}}, {{"markerTransparency", 1.00000001}},
			{{"anchors", {{{"shape", "Body"}, {"vertex", 4294967296ULL}}}}},
			{{"anchors", {{{"shape", "Body"}, {"vertex", 60}, {"radius", -1}}}}},
			{{"anchors", {{{"shape", "Body"}, {"vertex", 60}, {"radius", 1000.000001}}}}},
			{{"anchors", {{{"shape", "Body"}, {"vertex", 60}, {"raduis", 1}}}}}})
		CHECK(mcp.CallTool("set_pivot_anchor_state", invalid).isError);
	CHECK(mcp.CallTool("get_pivot_anchors", json::object()).data == partial.data);
	auto shared = mcp.CallTool("set_pivot_anchor_state", {{"individualOrigins", false}});
	REQUIRE_FALSE(shared.isError);
	CHECK(shared.data["selected"] == 0);
	CHECK(shared.data["individualOrigins"] == false);
	auto replaced = mcp.CallTool("set_pivot_anchor_state", {{"anchors", set.data.at("anchors")}});
	REQUIRE_FALSE(replaced.isError);
	CHECK(replaced.data.at("selected") == -1);
	CHECK(replaced.data.at("normalOrientation") == true);

	f.session.pivotAnchorState.captureActive = true;
	CHECK(mcp.CallTool("set_pivot_anchor_state", {{"markerTransparency", 0.75}}).isError);
	f.session.pivotAnchorState.captureActive = false;

	McpToolResult invalid = mcp.CallTool("set_pivot_anchor_state", {
		{"anchors", json::array({json{{"shape", "Body"}, {"vertex", 999999}}})}
	});
	CHECK(invalid.isError);
	CHECK(mcp.CallTool("get_pivot_anchors", json::object()).data["anchors"].size() == 1);

	McpToolResult clear = mcp.CallTool("set_pivot_anchor_state", {{"anchors", json::array()}});
	REQUIRE_FALSE(clear.isError);
	CHECK(clear.data["anchors"].empty());
	CHECK(clear.data["selected"] == -1);
}


TEST_CASE("MCP analyzes and applies slider transfer with an approved plan", "[StudioSession][MCP][Transfer]") {
	SessionFixture f;
	OutfitStudioMcp mcp(f.session);

	McpToolResult anchors = mcp.CallTool("set_pivot_anchor_state", {
		{"anchors", json::array({json{{"shape", "Body"}, {"vertex", 60}}})}
	});
	REQUIRE_FALSE(anchors.isError);

	json args = {
		{"source", "Body"},
		{"targets", {"Skirt"}},
		{"sliders", {"Grow"}},
		{"mode", "move"}
	};
	McpToolResult preview = mcp.CallTool("analyze_slider_transfer", args);
	REQUIRE_FALSE(preview.isError);
	CHECK(preview.data["plannedSliders"] == 1);
	CHECK(preview.data["targetChanges"] == 1);
	CHECK(preview.data["requiresRiskConfirmation"] == false);
	REQUIRE(preview.data["planFingerprint"].is_string());

	NiShape* skirt = f.session.project.GetWorkNif()->FindBlockByName<NiShape>("Skirt");
	REQUIRE(skirt);
	ProjectOperations ops(f.session.project, f.session.editor);
	std::vector<Vector3> before;
	REQUIRE(ops.GetSliderDeltas(skirt, "Grow", before).ok);
	CHECK(std::all_of(before.begin(), before.end(), [](const Vector3& v) { return v.IsZero(true); }));

	args["planFingerprint"] = preview.data["planFingerprint"];
	args["confirm"] = true;
	McpToolResult applied = mcp.CallTool("apply_slider_transfer", args);
	REQUIRE_FALSE(applied.isError);
	CHECK(applied.data["completed"] == true);
	CHECK(applied.data["appliedSliders"] == 1);
	CHECK(applied.data["appliedTargets"] == 1);
	REQUIRE(applied.data["autoSnapshot"].is_string());
	CHECK(f.session.editor.undoHistory.CanUndo());

	std::vector<Vector3> after;
	REQUIRE(ops.GetSliderDeltas(skirt, "Grow", after).ok);
	REQUIRE(after.size() == skirt->GetNumVertices());
	for (const auto& delta : after)
		CHECK(delta.DistanceTo(Vector3(0.0f, 0.0f, 1.0f)) < 0.001f);
}

TEST_CASE("MCP refuses to apply a stale slider transfer analysis", "[StudioSession][MCP][Transfer]") {
	SessionFixture f;
	OutfitStudioMcp mcp(f.session);
	json args = {
		{"source", "Body"},
		{"targets", {"Skirt"}},
		{"anchors", {60}},
		{"sliders", {"Grow"}},
		{"mode", "move"}
	};
	McpToolResult preview = mcp.CallTool("analyze_slider_transfer", args);
	REQUIRE_FALSE(preview.isError);
	REQUIRE(preview.data["planFingerprint"].is_string());

	NiShape* body = f.session.project.GetWorkNif()->FindBlockByName<NiShape>("Body");
	NiShape* skirt = f.session.project.GetWorkNif()->FindBlockByName<NiShape>("Skirt");
	REQUIRE(body);
	REQUIRE(skirt);
	TargetDataDiffs changed;
	for (uint16_t i = 0; i < body->GetNumVertices(); ++i)
		changed[i] = Vector3(0.0f, 0.0f, 2.0f);
	f.session.project.SetSliderFromDiff("Grow", body, changed);

	args["planFingerprint"] = preview.data["planFingerprint"];
	args["confirm"] = true;
	McpToolResult stale = mcp.CallTool("apply_slider_transfer", args);
	CHECK(stale.isError);

	ProjectOperations ops(f.session.project, f.session.editor);
	std::vector<Vector3> targetDeltas;
	REQUIRE(ops.GetSliderDeltas(skirt, "Grow", targetDeltas).ok);
	CHECK(std::all_of(targetDeltas.begin(), targetDeltas.end(), [](const Vector3& v) { return v.IsZero(true); }));
	CHECK_FALSE(f.session.editor.undoHistory.CanUndo());
}

TEST_CASE("MCP auto-detects one slider transfer anchor", "[StudioSession][MCP][Transfer]") {
	SessionFixture f;
	OutfitStudioMcp mcp(f.session);

	McpToolResult preview = mcp.CallTool("analyze_slider_transfer", {
		{"source", "Body"},
		{"targets", {"Skirt"}},
		{"sliders", {"Grow"}},
		{"autoAnchors", "one"},
		{"mode", "move"}
	});
	REQUIRE_FALSE(preview.isError);
	CHECK(preview.data["anchors"].size() == 1);
	CHECK(preview.data["plannedSliders"] == 1);
	CHECK(preview.data["targetChanges"] == 1);
}

TEST_CASE("MCP reports protected target morphs instead of stationary sliders", "[StudioSession][MCP][Transfer]") {
	SessionFixture f;
	OutfitStudioMcp mcp(f.session);
	NiShape* skirt = f.session.project.GetWorkNif()->FindBlockByName<NiShape>("Skirt");
	REQUIRE(skirt);

	TargetDataDiffs existing;
	for (uint16_t i = 0; i < skirt->GetNumVertices(); ++i)
		existing[i] = Vector3(0.0f, 0.0f, 0.5f);
	f.session.project.SetSliderFromDiff("Grow", skirt, existing);

	McpToolResult preview = mcp.CallTool("analyze_slider_transfer", {
		{"source", "Body"},
		{"targets", {"Skirt"}},
		{"anchors", {60}},
		{"sliders", {"Grow"}},
		{"mode", "move"}
	});
	REQUIRE_FALSE(preview.isError);
	CHECK(preview.data["stationarySliders"].empty());
	CHECK(preview.data["noWritableTargets"] == json::array({"Grow"}));
	CHECK(preview.data["skippedTargetChanges"] == 1);
	REQUIRE(preview.data["skippedTargets"].size() == 1);
	CHECK(preview.data["skippedTargets"][0]["shape"] == "Skirt");
	CHECK(preview.data["skippedTargets"][0]["reason"] == "existing_morph_protected");
	CHECK(preview.data["plannedSliders"] == 0);
}

TEST_CASE("MCP requires risk approval when replacing target morphs", "[StudioSession][MCP][Transfer]") {
	SessionFixture f;
	OutfitStudioMcp mcp(f.session);
	NiShape* skirt = f.session.project.GetWorkNif()->FindBlockByName<NiShape>("Skirt");
	REQUIRE(skirt);

	TargetDataDiffs existing;
	for (uint16_t i = 0; i < skirt->GetNumVertices(); ++i)
		existing[i] = Vector3(0.0f, 0.0f, 0.5f);
	f.session.project.SetSliderFromDiff("Grow", skirt, existing);

	json args = {
		{"source", "Body"},
		{"targets", {"Skirt"}},
		{"anchors", {60}},
		{"sliders", {"Grow"}},
		{"mode", "move"},
		{"replace", true}
	};
	McpToolResult preview = mcp.CallTool("analyze_slider_transfer", args);
	REQUIRE_FALSE(preview.isError);
	CHECK(preview.data["requiresRiskConfirmation"] == true);
	REQUIRE(preview.data["planFingerprint"].is_string());

	args["planFingerprint"] = preview.data["planFingerprint"];
	args["confirm"] = true;
	McpToolResult denied = mcp.CallTool("apply_slider_transfer", args);
	CHECK(denied.isError);
	CHECK_FALSE((denied.data.is_object() && denied.data.contains("autoSnapshot")));

	args["confirmRisks"] = true;
	McpToolResult applied = mcp.CallTool("apply_slider_transfer", args);
	REQUIRE_FALSE(applied.isError);
	CHECK(applied.data["completed"] == true);
	CHECK(applied.data["partial"] == false);
	CHECK(applied.data["changed"] == true);
	CHECK(applied.data["localizedTargets"] == 0);
	REQUIRE(applied.data["autoSnapshot"].is_string());

	ProjectOperations ops(f.session.project, f.session.editor);
	std::vector<Vector3> after;
	REQUIRE(ops.GetSliderDeltas(skirt, "Grow", after).ok);
	CHECK(std::all_of(after.begin(), after.end(), [](const Vector3& v) {
		return v.DistanceTo(Vector3(0.0f, 0.0f, 1.0f)) < 0.001f;
	}));

	McpToolResult restore = mcp.CallTool("snapshot_restore", {{"name", applied.data["autoSnapshot"]}});
	REQUIRE_FALSE(restore.isError);
	NiShape* restoredSkirt = f.session.project.GetWorkNif()->FindBlockByName<NiShape>("Skirt");
	REQUIRE(restoredSkirt);
	std::vector<Vector3> restored;
	REQUIRE(ops.GetSliderDeltas(restoredSkirt, "Grow", restored).ok);
	CHECK(std::all_of(restored.begin(), restored.end(), [](const Vector3& v) {
		return v.DistanceTo(Vector3(0.0f, 0.0f, 0.5f)) < 0.001f;
	}));
}

TEST_CASE("Transfer approvals bind the selected anchors and leave rejected calls checkpoint-free", "[MCP][Transfer]") {
	SessionFixture f;
	OutfitStudioMcp mcp(f.session);
	json args = {{"source", "Body"}, {"targets", {"Skirt"}}, {"sliders", {"Grow"}}, {"autoAnchors", "pair"}};
	auto failed = mcp.CallTool("analyze_slider_transfer", args);
	REQUIRE(failed.isError);
	CHECK(failed.data.at("error").get<std::string>().find("X = 0") != std::string::npos);
	args["autoAnchors"] = "one";
	auto preview = mcp.CallTool("analyze_slider_transfer", args);
	REQUIRE_FALSE(preview.isError);
	args["planFingerprint"] = preview.data.at("planFingerprint");
	CHECK(mcp.CallTool("apply_slider_transfer", args).isError);
	args["confirm"] = true;
	args["confirmRisks"] = "false";
	CHECK(mcp.CallTool("apply_slider_transfer", args).isError);
	args.erase("confirmRisks");
	for (bool* busy : {&f.session.pivotAnchorState.captureActive, &f.session.pivotAnchorState.editingActive,
					   &f.session.pivotAnchorState.physicsActive}) {
		*busy = true;
		CHECK(mcp.CallTool("apply_slider_transfer", args).isError);
		*busy = false;
	}
	args.erase("autoAnchors");
	args["anchors"] = preview.data.at("anchors");
	CHECK(mcp.CallTool("apply_slider_transfer", args).isError);
	args["anchors"] = {4294967296ULL};
	args.erase("confirm");
	args.erase("planFingerprint");
	CHECK(mcp.CallTool("analyze_slider_transfer", args).isError);
	CHECK(mcp.Snapshots().Names().empty());
	CHECK_FALSE(f.session.editor.undoHistory.CanUndo());
}

TEST_CASE("Transfer localizes only an approved link and restores its data and ownership", "[MCP][Transfer]") {
	SessionFixture f;
	OutfitStudioMcp mcp(f.session);
	auto& project = f.session.project;
	auto* skirt = mcp.Shape("Skirt");
	project.activeSet.AddShapeTarget("Skirt", "Clothing");
	project.SetSliderFromDiff("Grow", skirt, {{0, Vector3(0, 0, 0.5f)}});
	auto* file = project.activeSet["Grow"].GetDataFile("ClothingGrow");
	REQUIRE(file);
	file->bLocal = false;
	file->bInherited = true;
	file->fileName = "Original.osd/ClothingGrow";
	project.activeSet.SetTargetDataFolders("Clothing", {"Shared"});
	json args = {{"source", "Body"}, {"targets", {"Skirt"}}, {"sliders", {"Grow"}}, {"anchors", {60}}};
	auto skipped = mcp.CallTool("analyze_slider_transfer", args);
	REQUIRE_FALSE(skipped.isError);
	CHECK(skipped.data["skippedTargets"].at(0)["reason"] == "linked_morph_protected");
	args["replace"] = true;
	auto preview = mcp.CallTool("analyze_slider_transfer", args);
	REQUIRE_FALSE(preview.isError);
	REQUIRE(preview.data["linkedMorphsToLocalize"] == 1);
	json apply = args;
	apply["planFingerprint"] = preview.data.at("planFingerprint");
	apply["confirm"] = true;
	apply["confirmRisks"] = true;
	file->fileName = "Relink.osd/ClothingGrow";
	CHECK(mcp.CallTool("apply_slider_transfer", apply).isError);
	CHECK(mcp.Snapshots().Names().empty());
	file->fileName = "Original.osd/ClothingGrow";
	auto written = mcp.CallTool("apply_slider_transfer", apply);
	REQUIRE_FALSE(written.isError);
	CHECK(written.data["localizedTargets"] == 1);
	CHECK_FALSE(project.SliderDataIsExternal("Grow", skirt));
	REQUIRE(mcp.Snapshots().Automatic().size() == 1);
	auto repeat = mcp.CallTool("analyze_slider_transfer", args);
	REQUIRE_FALSE(repeat.isError);
	CHECK(repeat.data["targetChanges"] == 0);
	CHECK(repeat.data["skippedTargets"].at(0)["reason"] == "no_writable_change");
	apply["planFingerprint"] = repeat.data.at("planFingerprint");
	CHECK(mcp.CallTool("apply_slider_transfer", apply).isError);
	CHECK(mcp.Snapshots().Automatic().size() == 1);
	auto* undo = f.session.editor.undoHistory.GetCurState();
	REQUIRE(undo);
	REQUIRE(undo->usss.size() == 1);
	CHECK(mcp.Ops().TransferStateMatches(undo->usss.front(), "Grow", true));
	REQUIRE_FALSE(mcp.CallTool("snapshot_restore", {{"name", written.data.at("autoSnapshot")}}).isError);
	CHECK_FALSE(f.session.editor.undoHistory.CanUndo());
	skirt = mcp.Shape("Skirt");
	CHECK(project.GetBaseShape() == mcp.Shape("Body"));
	CHECK(project.SliderDataIsExternal("Grow", skirt));
	CHECK(project.activeSet.ShapeToTarget("Skirt") == "Clothing");
	CHECK(project.activeSet.GetShapeDataFolders("Skirt") == std::vector<std::string>{"Shared"});
	file = project.activeSet["Grow"].GetDataFile("ClothingGrow");
	REQUIRE(file);
	CHECK(file->bInherited);
	CHECK_FALSE(file->bLocal);
	CHECK(file->fileName == "Original.osd/ClothingGrow");
	std::vector<Vector3> restored;
	REQUIRE(mcp.Ops().GetSliderDeltas(skirt, "Grow", restored).ok);
	CHECK(restored.at(0).DistanceTo(Vector3(0, 0, 0.5f)) < 0.001f);
	CHECK(restored.at(1).IsZero());
}

TEST_CASE("Transfer failures retain recovery data and report actual writes", "[MCP][Transfer]") {
	SessionFixture f;
	OutfitStudioMcp mcp(f.session);
	json args = {{"source", "Body"}, {"targets", {"Skirt"}}, {"sliders", {"Grow"}}, {"anchors", {60}}};
	auto preview = mcp.CallTool("analyze_slider_transfer", args);
	REQUIRE_FALSE(preview.isError);
	args["planFingerprint"] = preview.data.at("planFingerprint");
	args["confirm"] = true;
	SECTION("Failed mask capture preserves even the oldest checkpoint") {
		for (size_t i = 0; i < McpSnapshotStore::MaxAutomatic; ++i)
			mcp.Snapshots().SaveAutomatic(mcp, "fixture");
		const auto before = mcp.Snapshots().Names();
		f.session.host.onMeshRead = [] { throw std::runtime_error("Mask capture failed"); };
		auto failed = mcp.CallTool("apply_slider_transfer", args);
		REQUIRE(failed.isError);
		CHECK(failed.data.at("error").get<std::string>().find("Mask capture failed") != std::string::npos);
		CHECK(mcp.Snapshots().Names() == before);
		CHECK_FALSE(f.session.editor.undoHistory.CanUndo());
		CHECK_FALSE(f.session.pendingChanges);
	}
	SECTION("Editor unavailable immediately after capture") {
		f.session.host.onMeshRead = [&] { f.session.failEditor = true; };
		auto failed = mcp.CallTool("apply_slider_transfer", args);
		f.session.failEditor = false;
		REQUIRE(failed.isError);
		CHECK(failed.data.at("changed") == false);
		CHECK(failed.data.at("partial") == false);
		CHECK(failed.data.at("completed") == false);
		CHECK_FALSE(f.session.editor.undoHistory.CanUndo());
	}
	SECTION("Target changes during capture invalidate approval with or without replacement") {
		const bool replace = GENERATE(false, true);
		if (replace) {
			args["replace"] = true;
			args["confirmRisks"] = true;
			auto replacement = mcp.CallTool("analyze_slider_transfer", {{"source", "Body"}, {"targets", {"Skirt"}},
				{"sliders", {"Grow"}}, {"anchors", {60}}, {"replace", true}});
			REQUIRE_FALSE(replacement.isError);
			args["planFingerprint"] = replacement.data.at("planFingerprint");
		}
		// Inject an intervening edit while the checkpoint reads mesh masks.
		auto* skirt = mcp.Shape("Skirt");
		f.session.host.onMeshRead = [&] {
			f.session.project.SetSliderFromDiff("Grow", skirt, {{0, Vector3(0, 0, 0.25f)}});
		};
		auto failed = mcp.CallTool("apply_slider_transfer", args);
		f.session.host.onMeshRead = nullptr;
		REQUIRE(failed.isError);
		CHECK(failed.data.at("changed") == false);
		CHECK(failed.data.at("partial") == false);
		CHECK(failed.data.at("completed") == false);
		CHECK(failed.data.at("appliedTargets") == 0);
		std::vector<Vector3> current;
		REQUIRE(mcp.Ops().GetSliderDeltas(skirt, "Grow", current).ok);
		CHECK(current.at(0).DistanceTo(Vector3(0, 0, 0.25f)) < 0.0001f);
		CHECK_FALSE(f.session.editor.undoHistory.CanUndo());
		REQUIRE_FALSE(mcp.CallTool("snapshot_restore", {{"name", failed.data.at("autoSnapshot")}}).isError);
	}
	SECTION("An interrupted mutation leaves changed data without a returned undo step") {
		auto* skirt = mcp.Shape("Skirt");
		f.session.host.onMeshRead = [&] {
			// Simulate a lower-level write followed by an exception after checkpoint capture.
			f.session.onNextEditor = [&] {
				f.session.project.SetSliderFromDiff("Grow", skirt, {{0, Vector3(0, 0, 0.5f)}});
				throw std::runtime_error("Interrupted mutation");
			};
		};
		auto failed = mcp.CallTool("apply_slider_transfer", args);
		f.session.host.onMeshRead = nullptr;
		REQUIRE(failed.isError);
		CHECK(failed.data.at("changed") == true);
		CHECK(failed.data.at("partial") == true);
		CHECK(failed.data.at("completed") == false);
		CHECK(failed.data.at("appliedTargets") == 0);
		CHECK(f.session.pendingChanges);
		REQUIRE_FALSE(mcp.CallTool("snapshot_restore", {{"name", failed.data.at("autoSnapshot")}}).isError);
	}
	SECTION("Refresh fails after the write") {
		f.session.failRefresh = true;
		auto failed = mcp.CallTool("apply_slider_transfer", args);
		f.session.failRefresh = false;
		REQUIRE(failed.isError);
		CHECK(failed.data.at("changed") == true);
		CHECK(failed.data.at("partial") == true);
		CHECK(failed.data.at("completed") == false);
		CHECK(failed.data.at("appliedTargets") == 1);
		CHECK(f.session.pendingChanges);
		REQUIRE_FALSE(mcp.CallTool("snapshot_restore", {{"name", failed.data.at("autoSnapshot")}}).isError);
	}
	std::vector<Vector3> deltas;
	REQUIRE(mcp.Ops().GetSliderDeltas(mcp.Shape("Skirt"), "Grow", deltas).ok);
	CHECK(std::all_of(deltas.begin(), deltas.end(), [](const Vector3& d) { return d.IsZero(); }));
}

TEST_CASE("Automatic pair assigns both sides across shapes and reports stationary sliders separately", "[MCP][Transfer]") {
	SessionFixture f;
	OutfitStudioMcp mcp(f.session);
	auto& project = f.session.project;
	REQUIRE(project.ImportNIF(WriteGridNif(f.folder.path, "Left.nif", "Left", 4, 0.5f, -10), false) == 0);
	auto* body = mcp.Shape("Body");
	std::vector<Vector3> vertices;
	REQUIRE(project.GetWorkNif()->GetVertsForShape(body, vertices));
	TargetDataDiffs grow;
	for (uint16_t i = 0; i < vertices.size(); ++i) {
		vertices[i].x -= 5;
		grow[i] = Vector3(0, 0, vertices[i].x < 0 ? 2.0f : 1.0f);
	}
	project.GetWorkNif()->SetVertsForShape(body, vertices);
	project.SetSliderFromDiff("Grow", body, grow);
	project.AddEmptySlider("Still");
	f.session.host.BuildMeshes();
	json args = {{"source", "Body"}, {"targets", {"Skirt", "Left"}}, {"sliders", {"Grow", "Still"}}, {"autoAnchors", "pair"}};
	auto preview = mcp.CallTool("analyze_slider_transfer", args);
	REQUIRE_FALSE(preview.isError);
	REQUIRE(preview.data["anchors"].size() == 2);
	CHECK(vertices.at(preview.data["anchors"][0].get<size_t>()).x < 0);
	CHECK(vertices.at(preview.data["anchors"][1].get<size_t>()).x > 0);
	CHECK(preview.data["stationarySliders"] == json::array({"Still"}));
	CHECK(preview.data["targetChanges"] == 2);
	args["planFingerprint"] = preview.data.at("planFingerprint");
	args["confirm"] = true;
	args["confirmRisks"] = true;
	auto applied = mcp.CallTool("apply_slider_transfer", args);
	REQUIRE_FALSE(applied.isError);
	CHECK(applied.data["appliedSliders"] == 1);
	CHECK(applied.data["appliedTargets"] == 2);
	for (const char* shape : {"Skirt", "Left"}) {
		std::vector<Vector3> deltas;
		REQUIRE(mcp.Ops().GetSliderDeltas(mcp.Shape(shape), "Grow", deltas).ok);
		const Vector3 expected(0, 0, std::string(shape) == "Left" ? 2.0f : 1.0f);
		for (const auto& delta : deltas)
			CHECK(delta.DistanceTo(expected) < 0.001f);
	}
}

TEST_CASE("Native modal dialogs block the session until the last dialog closes", "[MCP][StudioSession]") {
	StudioModalTracker tracker;
	CHECK_FALSE(tracker.Active());
	REQUIRE(wxModalDialogHook::CallEnter(nullptr) == wxID_NONE);
	CHECK(tracker.Active());
	REQUIRE(wxModalDialogHook::CallEnter(nullptr) == wxID_NONE);
	wxModalDialogHook::CallExit(nullptr);
	CHECK(tracker.Active());
	wxModalDialogHook::CallExit(nullptr);
	CHECK_FALSE(tracker.Active());
}

TEST_CASE("Outfit Studio exposes anchor and transfer tools over loopback HTTP", "[MCP][StudioSession][Transfer]") {
	SessionFixture f;
	OutfitStudioMcp mcp(f.session);
	std::string error;
	REQUIRE(mcp.Start(0, "", error));
	const auto url = mcp.GetUrl();
	httplib::Client client(url.substr(0, url.rfind('/')));
	client.set_read_timeout(10, 0);
	httplib::Headers headers;
	int id = 0;
	auto request = [&](const std::string& method, const json& params) {
		json message = {{"jsonrpc", "2.0"}, {"id", ++id}, {"method", method}, {"params", params}};
		// The worker waits for the same dispatcher that the window normally pumps.
		auto pending = std::async(std::launch::async, [&] {
			return client.Post("/mcp", headers, message.dump(), "application/json");
		});
		while (pending.wait_for(std::chrono::milliseconds(2)) != std::future_status::ready)
			f.session.dispatcher.ProcessPending();
		auto response = pending.get();
		REQUIRE(response);
		REQUIRE(response->status == 200);
		if (method == "initialize")
			headers.emplace("Mcp-Session-Id", response->get_header_value("Mcp-Session-Id"));
		auto reply = json::parse(response->body);
		REQUIRE(reply.at("id") == id);
		return reply.at("result");
	};
	request("initialize", json::object());
	json tools;
	const auto listing = request("tools/list", json::object());
	for (const auto& tool : listing.at("tools"))
		tools[tool.at("name").get<std::string>()] = tool;
	CHECK(tools.at("get_pivot_anchors")["annotations"]["readOnlyHint"] == true);
	CHECK(tools.at("set_pivot_anchor_state")["inputSchema"]["properties"]["anchors"]["items"]["additionalProperties"] == false);
	CHECK(tools.at("analyze_slider_transfer")["annotations"]["readOnlyHint"] == true);
	auto& apply = tools.at("apply_slider_transfer");
	CHECK(apply["annotations"]["destructiveHint"] == true);
	CHECK(apply["inputSchema"]["required"] == json::array({"source", "targets", "sliders", "planFingerprint", "confirm"}));
	CHECK(apply["inputSchema"]["properties"]["confirmRisks"]["type"] == "boolean");
	auto call = [&](const std::string& name, const json& args, bool expectError = false) {
		auto result = request("tools/call", {{"name", name}, {"arguments", args}});
		REQUIRE(result.at("isError") == expectError);
		CHECK(json::parse(result.at("content").at(0).at("text").get<std::string>()) == result.at("structuredContent"));
		return result.at("structuredContent");
	};
	call("set_pivot_anchor_state", {{"anchors", {{{"shape", "Body"}, {"vertex", 60}}}}});
	json args = {{"source", "Body"}, {"targets", {"Skirt"}}, {"sliders", {"Grow"}}};
	auto preview = call("analyze_slider_transfer", args);
	args["planFingerprint"] = preview.at("planFingerprint");
	args["confirm"] = true;
	f.session.busy = "A brush stroke is in progress.";
	CHECK(call("apply_slider_transfer", args, true).contains("error"));
	f.session.busy.clear();
	CHECK(mcp.Snapshots().Names().empty());
	auto written = call("apply_slider_transfer", args);
	CHECK(written.at("completed") == true);
	CHECK(call("apply_slider_transfer", args, true).contains("error"));
	CHECK(mcp.Snapshots().Automatic().size() == 1);
	call("snapshot_restore", {{"name", written.at("autoSnapshot")}});
}

TEST_CASE("Receiver rollback may leave a new data record until snapshot restore", "[MCP][Transfer]") {
	SessionFixture f;
	OutfitStudioMcp mcp(f.session);
	auto ops = mcp.Ops();
	auto* skirt = mcp.Shape("Skirt");
	const json args = {{"source", "Body"}, {"targets", {"Skirt"}}, {"sliders", {"Grow"}}, {"anchors", {60}}};
	auto fingerprint = [&]() {
		auto analysis = mcp.CallTool("analyze_slider_transfer", args);
		REQUIRE_FALSE(analysis.isError);
		return analysis.data.at("planFingerprint").get<std::string>();
	};
	const auto original = fingerprint();
	const auto snapshot = mcp.Snapshots().SaveAutomatic(mcp, "apply_slider_transfer");
	std::vector<Vector3> before;
	REQUIRE(ops.GetSliderDeltas(skirt, "Grow", before).ok);
	UndoStateProject step;
	REQUIRE(ops.ChangeSliderDeltas(skirt, "Grow", {{0, Vector3(0, 0, 1)}}, step).ok);
	REQUIRE(step.usss.size() == 1);
	auto& receiver = step.usss.front();
	receiver.SetTransferBaseline(before);
	REQUIRE(ops.SetSliderDeltas(skirt, "Grow", {{0, Vector3(0, 0, 2)}}, false).ok);
	REQUIRE_FALSE(ops.TransferStateMatches(receiver, "Grow", true));
	REQUIRE(ops.RestoreTransfer(skirt, receiver, "Grow"));
	REQUIRE(ops.TransferStateMatches(receiver, "Grow", false));
	CHECK_FALSE(f.session.project.activeSet["Grow"].TargetDataName("Skirt").empty());
	CHECK(fingerprint() != original);
	REQUIRE_FALSE(mcp.CallTool("snapshot_restore", {{"name", snapshot}}).isError);
	CHECK(f.session.project.activeSet["Grow"].TargetDataName("Skirt").empty());
	CHECK(fingerprint() == original);
}

TEST_CASE("Shared transfer checks every receiver before the first write", "[StudioSession][Transfer][MCP]") {
	SessionFixture f;
	ProjectOperations ops(f.session.project, f.session.editor);
	auto* nif = f.session.project.GetWorkNif();
	auto* source = nif->FindBlockByName<NiShape>("Body");
	SliderTransferTarget target;
	target.shape = nif->FindBlockByName<NiShape>("Skirt");
	REQUIRE(source);
	REQUIRE(target.shape);
	std::vector<Vector3> body;
	nifly::MatTransform fromSource, fromTarget;
	REQUIRE(ops.GetTransferGeometry(source, body, fromSource));
	REQUIRE(ops.GetTransferGeometry(target.shape, target.points, fromTarget));
	target.toLocal = fromTarget.InverseTransform();
	target.groups.assign(target.points.size(), 0);
	std::vector<Triangle> surface;
	source->GetTriangles(surface);
	std::vector<int> anchors{60};
	MeshAnalysis::TransferSource geometry(body, surface, anchors, false, false);
	SliderTransferBatch batch;
	batch.name = "Grow";
	std::vector<SliderTransferTarget> targets{target};
	REQUIRE(ops.PlanSliderTransfer(source, geometry, fromSource, MeshAnalysis::TransferMode::Move, targets, false, batch) == TransferStatus::Ready);
	REQUIRE(batch.targets.size() == 1);

	SliderTransferResult result;
	batch.targets.push_back({1, 0, {}});
	ops.ApplySliderTransfer({batch}, targets, false, result);
	CHECK_FALSE(result.failure.empty());
	CHECK_FALSE(result.writeAttempted);
	CHECK_FALSE(f.session.editor.undoHistory.CanUndo());

	batch.targets.pop_back();
	ops.ApplySliderTransfer({batch}, targets, false, result);
	REQUIRE(result.failure.empty());
	CHECK(result.appliedTargets == 1);
	CHECK(f.session.editor.undoHistory.CanUndo());
	std::vector<Vector3> after;
	REQUIRE(ops.GetSliderDeltas(target.shape, "Grow", after).ok);
	REQUIRE(after.size() == target.points.size());
	for (const auto& delta : after)
		CHECK(delta.DistanceTo(Vector3(0, 0, 1)) < 0.001f);
}

TEST_CASE("MCP anchored transforms use committed live origins and stage one undo step", "[MCP][Anchors]") {
	SessionFixture f;
	OutfitStudioMcp mcp(f.session);
	json args = {{"shapes", {"Skirt"}}, {"operation", "move"}, {"axis", "x"}, {"value", 0.25}};
	CHECK(mcp.CallTool("transform_anchored", args).isError);
	auto set = mcp.CallTool("set_pivot_anchor_state", {
		{"anchors", {{{"shape", "Body"}, {"vertex", 60}, {"radius", 0.1}}}},
		{"individualOrigins", false}, {"normalOrientation", false}, {"gizmoXMirror", false}
	});
	REQUIRE_FALSE(set.isError);
	CHECK(set.data.at("physicsActive") == false);
	CHECK(set.data.at("editingActive") == false);
	auto& state = f.session.pivotAnchorState;
	state.physicsActive = true;
	CHECK(mcp.CallTool("get_pivot_anchors", json::object()).data.at("physicsActive") == true);
	CHECK(mcp.CallTool("transform_anchored", args).isError);
	state.physicsActive = false;
	CHECK_FALSE(f.session.editor.undoHistory.CanUndo());
	auto* skirt = mcp.Shape("Skirt");
	auto firstVertex = [&]() {
		std::vector<Vector3> verts;
		REQUIRE(f.session.project.GetWorkNif()->GetVertsForShape(skirt, verts));
		return verts.at(0);
	};
	const auto before = firstVertex();
	SECTION("Slider edits round trip through project morph data") {
		f.session.editor.bEditSlider = true;
		f.session.editor.activeSlider = "Grow";
		f.session.SetSliderValue(std::string("Grow"), 50);
		REQUIRE_FALSE(mcp.CallTool("transform_anchored", args).isError);
		auto read = [&]() {
			std::vector<Vector3> deltas;
			REQUIRE(mcp.Ops().GetSliderDeltas(skirt, "Grow", deltas).ok);
			return deltas.at(0);
		};
		CHECK(read().DistanceTo(Vector3(-5, 0, 0)) < 0.0001f);
		REQUIRE(f.session.UndoStroke());
		CHECK(read().IsZero(true));
		REQUIRE(f.session.RedoStroke());
		CHECK(read().DistanceTo(Vector3(-5, 0, 0)) < 0.0001f);
		CHECK(firstVertex().DistanceTo(before) < 0.0001f);
	}
	SECTION("Only omitted receivers use the selection") {
		f.session.selectedShapes = {"Skirt"};
		args["shapes"] = json::array();
		CHECK(mcp.CallTool("transform_anchored", args).isError);
		CHECK_FALSE(f.session.editor.undoHistory.CanUndo());
		CHECK(firstVertex().DistanceTo(before) < 0.0001f);
		args.erase("shapes");
		REQUIRE_FALSE(mcp.CallTool("transform_anchored", args).isError);
		CHECK((firstVertex() - before).DistanceTo(Vector3(-2.5f, 0, 0)) < 0.0001f);
	}
	SECTION("Shared move") {
		auto moved = mcp.CallTool("transform_anchored", args);
		REQUIRE_FALSE(moved.isError);
		CHECK(moved.data.at("changedVertices") == 49);
		const auto after = firstVertex();
		CHECK((after - before).DistanceTo(Vector3(-2.5f, 0, 0)) < 0.0001f);
		REQUIRE(f.session.UndoStroke());
		CHECK(firstVertex().DistanceTo(before) < 0.0001f);
		REQUIRE(f.session.RedoStroke());
		CHECK(firstVertex().DistanceTo(after) < 0.0001f);
		auto* undo = f.session.editor.undoHistory.GetCurState();
		REQUIRE(undo);
		REQUIRE(undo->usss.size() == 1);
		auto& step = undo->usss.front();
		CHECK((step.pointEndState.at(0) - step.pointStartState.at(0)).DistanceTo(Vector3(0.25f, 0, 0)) < 0.0001f);
	}
	SECTION("Only the center vertex is inside the individual radius") {
		state.individualOrigins = true;
		auto moved = mcp.CallTool("transform_anchored", args);
		REQUIRE_FALSE(moved.isError);
		CHECK(moved.data.at("changedVertices") == 1);
	}
	SECTION("Overlapping individual radii assign each vertex once") {
		state.individualOrigins = true;
		state.anchors[0].radius = 2.0f;
		auto second = state.anchors.front();
		second.vertexIndex = 61;
		state.anchors.push_back(second);
		REQUIRE_FALSE(mcp.CallTool("transform_anchored", args).isError);
		CHECK((firstVertex() - before).DistanceTo(Vector3(-2.5f, 0, 0)) < 0.0001f);
	}
	SECTION("Normal-aligned mirrored movement is symmetric") {
		state.normalOrientation = true;
		state.gizmoXMirror = true;
		REQUIRE_FALSE(mcp.CallTool("transform_anchored", args).isError);
		auto* undo = f.session.editor.undoHistory.GetCurState();
		REQUIRE(undo);
		const auto& step = undo->usss.at(0);
		const auto left = step.pointEndState.at(0) - step.pointStartState.at(0);
		const auto right = step.pointEndState.at(6) - step.pointStartState.at(6);
		CHECK(std::fabs(left.x) > 0.2f);
		CHECK(std::fabs(left.x + right.x) < 0.0001f);
	}
	SECTION("Rotation and uniform scaling keep the pivot fixed") {
		args["operation"] = "rotate";
		args["axis"] = "y";
		args["value"] = 90;
		REQUIRE_FALSE(mcp.CallTool("transform_anchored", args).isError);
		const auto rotated = firstVertex();
		CHECK(rotated.DistanceTo(before) > 1.0f);
		REQUIRE(f.session.UndoStroke());
		CHECK(firstVertex().DistanceTo(before) < 0.0001f);
		REQUIRE(f.session.RedoStroke());
		CHECK(firstVertex().DistanceTo(rotated) < 0.0001f);
		args["operation"] = "scale";
		args["axis"] = "uniform";
		args["value"] = 2;
		REQUIRE_FALSE(mcp.CallTool("transform_anchored", args).isError);
		auto* undo = f.session.editor.undoHistory.GetCurState();
		REQUIRE(undo);
		auto& step = undo->usss.at(0);
		const auto center = f.session.GetMesh("Body")->verts[60];
		CHECK(std::fabs(step.pointEndState.at(0).DistanceTo(center) - 2 * step.pointStartState.at(0).DistanceTo(center)) < 0.0001f);
	}
}

TEST_CASE("MCP transfer presets round trip without changing morphs or carrying approval", "[MCP][Transfer]") {
	SessionFixture f;
	OutfitStudioMcp mcp(f.session);
	const auto path = (f.folder.path / "setup.stanchors").string();
	json args = {{"source", "Body"}, {"targets", {"Skirt"}}, {"sliders", {"Grow"}}, {"anchors", {60}},
	             {"mode", "anchored"}, {"allowScale", true}, {"path", path}};
	REQUIRE_FALSE(mcp.CallTool("save_slider_transfer_preset", args).isError);
	CHECK(mcp.CallTool("save_slider_transfer_preset", args).isError);
	auto loaded = mcp.CallTool("load_slider_transfer_preset", {{"path", path}, {"targets", {"Skirt"}}});
	REQUIRE_FALSE(loaded.isError);
	auto input = loaded.data.at("arguments");
	CHECK(input.at("anchors") == json::array({60}));
	CHECK(input.at("mode") == "anchored");
	CHECK(input.at("allowScale") == true);
	CHECK_FALSE(input.contains("confirm"));
	CHECK_FALSE(mcp.CallTool("analyze_slider_transfer", input).isError);
	CHECK(mcp.CallTool("apply_slider_transfer", input).isError);
	CHECK_FALSE(f.session.editor.undoHistory.CanUndo());
	CHECK(mcp.Snapshots().Names().empty());
	args["path"] = (f.folder.path / "unrelated.txt").string();
	CHECK(mcp.CallTool("save_slider_transfer_preset", args).isError);
}

TEST_CASE("Transfer presets can be saved and inspected independently of receivers", "[MCP][Transfer]") {
	SessionFixture f;
	OutfitStudioMcp mcp(f.session);
	auto path = f.folder.path / "anchors.STANCHORS";
	json args = {{"source", "Body"}, {"anchors", {60}}, {"path", path.string()}};
	REQUIRE_FALSE(mcp.CallTool("save_slider_transfer_preset", args).isError);
	auto read = mcp.CallTool("load_slider_transfer_preset", {{"path", path.string()}});
	REQUIRE_FALSE(read.isError);
	CHECK(read.data.at("analysis").is_null());
	CHECK(read.data.at("arguments").at("sliders").empty());
	CHECK_FALSE(read.data.at("arguments").contains("targets"));
	args["overwrite"] = true;
	args["sliders"] = {"Grow"};
	REQUIRE_FALSE(mcp.CallTool("save_slider_transfer_preset", args).isError);
	auto* body = mcp.Shape("Body");
	std::vector<Triangle> triangles;
	body->GetTriangles(triangles);
	const auto legacy = "ST1 " + std::to_string(MeshAnalysis::TransferTopology(body->GetNumVertices(), triangles)) + " 60";
	SECTION("Legacy anchors require the source and accept explicit sliders") {
		REQUIRE(MeshAnalysis::TransferPreset::Save(path, legacy));
		CHECK(mcp.CallTool("load_slider_transfer_preset", {{"path", path.string()}}).isError);
		auto loaded = mcp.CallTool("load_slider_transfer_preset", {
			{"path", path.string()}, {"source", "Body"}, {"sliders", {"Grow"}}, {"targets", {"Skirt"}}
		});
		REQUIRE_FALSE(loaded.isError);
		CHECK(loaded.data.at("analysis").at("plannedSliders") == 1);
		CHECK(mcp.CallTool("load_slider_transfer_preset", {{"path", path.string()}, {"source", "Skirt"}}).isError);
	}
	SECTION("Unavailable sliders are reported without losing valid sliders") {
		MeshAnalysis::TransferPreset preset;
		preset.source = "Body";
		preset.reference = true;
		preset.anchors = legacy;
		preset.sliders = {"Grow", "Missing"};
		REQUIRE(MeshAnalysis::TransferPreset::Save(path, preset.Encode()));
		auto loaded = mcp.CallTool("load_slider_transfer_preset", {{"path", path.string()}, {"targets", {"Skirt"}}});
		REQUIRE_FALSE(loaded.isError);
		CHECK(loaded.data.at("unavailableSliders") == json::array({"Missing"}));
		CHECK(loaded.data.at("arguments").at("sliders") == json::array({"Grow"}));
		CHECK(loaded.data.at("analysis").at("plannedSliders") == 1);
	}
	SECTION("Malformed files are rejected") {
		std::ofstream(path, std::ios::binary) << "ST2 {";
		CHECK(mcp.CallTool("load_slider_transfer_preset", {{"path", path.string()}}).isError);
	}
	CHECK_FALSE(f.session.editor.undoHistory.CanUndo());
	CHECK(mcp.Snapshots().Names().empty());
}

TEST_CASE("Anchored scaling uses one model pivot across different mesh transforms", "[MCP][Anchors]") {
	SessionFixture f;
	OutfitStudioMcp mcp(f.session);
	auto& project = f.session.project;
	REQUIRE(project.ImportNIF(WriteGridNif(f.folder.path, "Trim.nif", "Trim", 4, 1), false) == 0);
	f.session.host.BuildMeshes();
	auto* skirt = f.session.GetMesh("Skirt");
	auto* trim = f.session.GetMesh("Trim");
	auto* body = f.session.GetMesh("Body");
	REQUIRE(skirt);
	REQUIRE(trim);
	REQUIRE(body);
	trim->SetXformMeshToModel(nifly::MatTransform{Vector3(2, -1, 3), nifly::Matrix3(0,-1,0, 1,0,0, 0,0,1), 2.0f});
	const auto pivot = body->TransformPosMeshToModel(body->verts[60]);
	auto first = [](Mesh* mesh) { return mesh->TransformPosMeshToModel(mesh->verts[0]); };
	const auto a = first(skirt);
	const auto b = first(trim);
	const auto set = mcp.CallTool("set_pivot_anchor_state", {
		{"anchors", {{{"shape", "Body"}, {"vertex", 60}}}}, {"individualOrigins", false},
		{"normalOrientation", false}, {"gizmoXMirror", false}
	});
	REQUIRE_FALSE(set.isError);
	const auto applied = mcp.CallTool("transform_anchored", {
		{"shapes", {"Skirt", "Trim"}}, {"operation", "scale"}, {"axis", "uniform"}, {"value", 1.5}
	});
	REQUIRE_FALSE(applied.isError);
	auto check = [&](float factor) {
		CHECK(first(skirt).DistanceTo(pivot + (a - pivot) * factor) < 0.0001f);
		CHECK(first(trim).DistanceTo(pivot + (b - pivot) * factor) < 0.0001f);
	};
	check(1.5f);
	REQUIRE(f.session.UndoStroke());
	check(1.0f);
	REQUIRE(f.session.RedoStroke());
	check(1.5f);
}

TEST_CASE("A stopped transfer keeps the first receiver undoable and the second protected", "[MCP][Transfer]") {
	SessionFixture f;
	OutfitStudioMcp mcp(f.session);
	auto& project = f.session.project;
	REQUIRE(project.ImportNIF(WriteGridNif(f.folder.path, "Trim.nif", "Trim", 4, 1), false) == 0);
	f.session.host.BuildMeshes();
	auto ops = mcp.Ops();
	auto* source = mcp.Shape("Body");
	std::vector<Vector3> body;
	nifly::MatTransform toGlobal;
	REQUIRE(ops.GetTransferGeometry(source, body, toGlobal));
	std::vector<Triangle> surface;
	source->GetTriangles(surface);
	MeshAnalysis::TransferSource geometry(body, surface, {60}, false, false);
	std::vector<SliderTransferTarget> targets(2);
	targets[0].shape = mcp.Shape("Skirt");
	targets[1].shape = mcp.Shape("Trim");
	for (auto& target : targets) {
		nifly::MatTransform transform;
		REQUIRE(ops.GetTransferGeometry(target.shape, target.points, transform));
		target.toLocal = transform.InverseTransform();
		target.groups.assign(target.points.size(), 0);
	}
	SliderTransferBatch batch;
	batch.name = "Grow";
	REQUIRE(ops.PlanSliderTransfer(source, geometry, toGlobal, MeshAnalysis::TransferMode::Move, targets, false, batch) == TransferStatus::Ready);
	REQUIRE(batch.targets.size() == 2);
	// The second receiver gained a morph after planning. Recalculation must stop there.
	project.SetSliderFromDiff("Grow", targets[1].shape, {{0, Vector3(0, 0, 0.25f)}});
	SliderTransferResult result;
	ops.ApplySliderTransfer({batch}, targets, false, result);
	REQUIRE_FALSE(result.failure.empty());
	CHECK(result.appliedTargets == 1);
	CHECK(result.appliedSliders == 1);
	CHECK(result.projectChanged);
	auto* step = f.session.editor.undoHistory.GetCurState();
	REQUIRE(step);
	REQUIRE(step->usss.size() == 1);
	CHECK(step->usss.front().shapeName == "Skirt");
	auto check = [&](float z) {
		std::vector<Vector3> data;
		REQUIRE(ops.GetSliderDeltas(targets[0].shape, "Grow", data).ok);
		CHECK(data.at(0).DistanceTo(Vector3(0, 0, z)) < 0.0001f);
		REQUIRE(ops.GetSliderDeltas(targets[1].shape, "Grow", data).ok);
		CHECK(data.at(0).DistanceTo(Vector3(0, 0, 0.25f)) < 0.0001f);
	};
	check(1.0f);
	REQUIRE(f.session.UndoStroke());
	check(0.0f);
	REQUIRE(f.session.RedoStroke());
	check(1.0f);
}
