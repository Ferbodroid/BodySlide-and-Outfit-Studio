/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#include "OutfitStudioMcp.h"
#include "McpSnapshots.h"
#include "McpHelpers.h"
#include "components/MeshAnalysis.h"
#include "components/UndoHistory.h"
#include "project/ProjectOperations.h"
#include "project/StudioSession.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <limits>
#include <set>
#include <sstream>
#include <utility>

using nlohmann::json;
using namespace nifly;

namespace {

class TransferFingerprint {
	std::uint64_t value = 14695981039346656037ull;

	void AddBytes(const void* data, size_t size) {
		const auto* bytes = static_cast<const unsigned char*>(data);
		for (size_t i = 0; i < size; ++i) {
			value ^= bytes[i];
			value *= 1099511628211ull;
		}
	}

public:
	void AddUInt64(std::uint64_t v) { AddBytes(&v, sizeof(v)); }
	void AddBool(bool v) { AddUInt64(v ? 1 : 0); }
	void AddString(const std::string& v) {
		AddUInt64(v.size());
		AddBytes(v.data(), v.size());
	}
	void AddFloat(float v) {
		std::uint32_t bits = 0;
		std::memcpy(&bits, &v, sizeof(bits));
		AddBytes(&bits, sizeof(bits));
	}
	void AddVector(const Vector3& v) {
		AddFloat(v.x);
		AddFloat(v.y);
		AddFloat(v.z);
	}
	void AddVectors(const std::vector<Vector3>& values) {
		AddUInt64(values.size());
		for (const auto& v : values)
			AddVector(v);
	}
	void AddTransform(const MatTransform& transform) {
		AddVector(transform.ApplyTransformToDiff(Vector3(1.0f, 0.0f, 0.0f)));
		AddVector(transform.ApplyTransformToDiff(Vector3(0.0f, 1.0f, 0.0f)));
		AddVector(transform.ApplyTransformToDiff(Vector3(0.0f, 0.0f, 1.0f)));
	}
	std::string ToString() const {
		std::ostringstream out;
		out << std::hex << std::setfill('0') << std::setw(16) << value;
		return out.str();
	}
};

struct TransferPlan {
	NiShape* source = nullptr;
	std::string sourceName;
	std::vector<SliderTransferTarget> targets;
	std::vector<SliderTransferBatch> batches;
	std::vector<std::string> sliders;
	bool replace = false;
	std::string fingerprint;
	json report;
	size_t changedTargets = 0;
	size_t clearing = 0;
	size_t external = 0;
	size_t skipped = 0;
	bool requiresRiskConfirmation = false;
};

json TransferInputSchema(bool apply) {
	json properties = {
		{"source", McpProp("string", "Source shape: the reference or a master outfit shape")},
		{"targets", McpStringList("Receiving outfit shapes. Must not include the source or reference shape.")},
		{"sliders", McpStringList("Position sliders to transfer; zap, UV, clamp and toggle sliders are not supported")},
		{"anchors", McpIntList("One or two source vertex indices. If omitted, uses the committed viewport anchors on source, unless autoAnchors is given.")},
		{"autoAnchors", {{"type", "string"}, {"enum", {"one", "pair"}}, {"description", "Automatically find one source anchor or a left/right pair from the combined target geometry. Cannot be combined with anchors."}}},
		{"mode", {{"type", "string"}, {"enum", {"move", "anchored", "centroid"}}, {"description", "Reference source: move, rotate around the anchor, or rotate around the patch centroid. A master source uses centroid rotation for either rotation mode."}}},
		{"allowScale", McpProp("boolean", "Allow uniform scale as well as movement/rotation. Default false.")},
		{"replace", McpProp("boolean", "Replace existing target morphs instead of protecting them. Default false.")}
	};
	std::vector<std::string> required = {"source", "targets", "sliders"};
	if (apply) {
		properties["planFingerprint"] = McpProp("string", "Fingerprint returned by analyze_slider_transfer for the exact plan being approved");
		properties["confirm"] = McpProp("boolean", "Must be true to write the analyzed transfer");
		properties["confirmRisks"] = McpProp("boolean", "Must be true if the analysis reports fit warnings, replacement, cleared movement, linked data localization or more than 40 undo steps");
		required.push_back("planFingerprint");
		required.push_back("confirm");
	}
	for (const char* list : {"targets", "sliders", "anchors"}) {
		properties[list]["minItems"] = 1;
		properties[list]["uniqueItems"] = true;
	}
	properties["anchors"]["maxItems"] = 2;
	properties["anchors"]["items"]["minimum"] = 0;
	json schema = McpSchema(properties, required);
	schema["additionalProperties"] = false;
	schema["not"] = {{"required", {"anchors", "autoAnchors"}}};
	return schema;
}

TransferPlan BuildTransferPlan(OutfitStudioMcp& mcp, const json& args) {
	OutfitProject& project = mcp.Project();
	IStudioSession& session = mcp.Session();
	ProjectOperations ops = mcp.Ops();

	TransferPlan plan;
	plan.sourceName = McpArgs::String(args, "source");
	plan.source = mcp.Shape(plan.sourceName);
	NiShape* reference = project.GetBaseShape();
	for (const char* list : {"targets", "sliders"})
		if (!args.contains(list) || !args[list].is_array())
			McpArgs::Wrong(list, "an array of strings");
	const std::vector<std::string> targetNames = McpArgs::Strings(args, "targets");
	plan.sliders = McpArgs::Strings(args, "sliders");
	plan.replace = McpArgs::Bool(args, "replace", false);
	const bool allowScale = McpArgs::Bool(args, "allowScale", false);
	const std::string modeName = McpArgs::String(args, "mode", "move");

	if (targetNames.empty())
		throw McpToolError("Name at least one receiving shape in targets.");
	if (plan.sliders.empty())
		throw McpToolError("Choose at least one position slider in sliders.");

	std::set<std::string> uniqueTargets;
	std::vector<Vector3> allTargetPoints;
	for (const auto& name : targetNames) {
		if (!uniqueTargets.insert(name).second)
			throw McpToolError("Target '" + name + "' is listed more than once.");
		NiShape* shape = mcp.Shape(name);
		if (shape == plan.source)
			throw McpToolError("The source shape can't also be a receiving target.");
		if (project.IsBaseShape(shape))
			throw McpToolError("The reference shape can't receive a slider transfer.");
		SliderTransferTarget target;
		target.shape = shape;
		MatTransform targetToGlobal;
		if (!ops.GetTransferGeometry(shape, target.points, targetToGlobal) || target.points.empty())
			throw McpToolError("Could not read transfer geometry for target '" + name + "'.");
		target.toLocal = targetToGlobal.InverseTransform();
		allTargetPoints.insert(allTargetPoints.end(), target.points.begin(), target.points.end());
		plan.targets.push_back(std::move(target));
	}

	std::vector<Vector3> body;
	MatTransform toGlobal;
	if (!ops.GetTransferGeometry(plan.source, body, toGlobal) || body.empty())
		throw McpToolError("Could not read transfer geometry for source '" + plan.sourceName + "'.");
	std::vector<Triangle> surface;
	plan.source->GetTriangles(surface);
	if (surface.empty())
		throw McpToolError("The source shape has no surface triangles.");

	std::vector<int> anchors;
	const bool hasAnchors = McpArgs::Has(args, "anchors");
	const bool hasAutoAnchors = McpArgs::Has(args, "autoAnchors");
	if (hasAnchors && hasAutoAnchors)
		throw McpToolError("Use anchors or autoAnchors, not both.");
	if (hasAnchors) {
		if (!args["anchors"].is_array())
			McpArgs::Wrong("anchors", "an array of vertex indices");
		for (const auto& item : args["anchors"])
			anchors.push_back(McpArgs::Index(item, "anchors"));
	}
	else if (hasAutoAnchors) {
		const std::string automatic = McpArgs::String(args, "autoAnchors");
		if (automatic != "one" && automatic != "pair")
			throw McpToolError("autoAnchors must be 'one' or 'pair'.");
		anchors = MeshAnalysis::DetectTransferAnchors(body, allTargetPoints, automatic == "pair");
		if (anchors.empty()) {
			if (automatic == "pair")
				throw McpToolError("Could not detect a left/right anchor pair across X = 0. Try autoAnchors='one' or pass explicit anchors.");
			throw McpToolError("Could not detect a source anchor from the target geometry. Pass an explicit anchors value.");
		}
	}
	else {
		const PivotAnchorState state = session.GetPivotAnchorState();
		if (state.captureActive)
			throw McpToolError("Finish or cancel viewport anchor picking before analyzing a transfer.");
		if (state.anchors.empty())
			throw McpToolError("Give anchors or set one or two committed viewport anchors on the source shape.");
		for (const auto& anchor : state.anchors) {
			if (anchor.shapeName != plan.sourceName)
				throw McpToolError("All committed viewport anchors must belong to the selected source shape. Pass anchors explicitly or reset the viewport anchors.");
			anchors.push_back(anchor.vertexIndex);
		}
	}

	if (anchors.empty() || anchors.size() > 2)
		throw McpToolError("Slider Transfer needs exactly one or two source anchors.");
	std::set<int> uniqueAnchors;
	std::vector<Vector3> pivots;
	for (int vertex : anchors) {
		if (vertex < 0 || static_cast<size_t>(vertex) >= body.size())
			throw McpToolError("Source anchor vertex " + std::to_string(vertex) + " doesn't exist.");
		if (!uniqueAnchors.insert(vertex).second)
			throw McpToolError("Source anchor vertices must be distinct.");
		pivots.push_back(body[vertex]);
	}
	if (pivots.size() == 2 && (pivots[0] - pivots[1]).IsZero())
		throw McpToolError("The two source anchors occupy the same position. Choose distinct vertices or use one anchor.");

	std::vector<size_t> coverage(pivots.size());
	for (auto& target : plan.targets) {
		std::vector<Triangle> triangles;
		target.shape->GetTriangles(triangles);
		if (!MeshAnalysis::AssignTransferParts(target.points, triangles, pivots, target.groups, &coverage))
			throw McpToolError("Invalid target or anchor geometry on '" + target.shape->name.get() + "'.");
	}
	if (std::find(coverage.begin(), coverage.end(), 0) != coverage.end())
		throw McpToolError("Each anchor needs at least one receiving piece across the target selection. Select both sides or use one anchor.");

	MeshAnalysis::TransferMode requestedMode;
	if (modeName == "move")
		requestedMode = MeshAnalysis::TransferMode::Move;
	else if (modeName == "anchored")
		requestedMode = MeshAnalysis::TransferMode::Anchored;
	else if (modeName == "centroid")
		requestedMode = MeshAnalysis::TransferMode::Centroid;
	else
		throw McpToolError("mode must be 'move', 'anchored' or 'centroid'.");
	if (allowScale && requestedMode == MeshAnalysis::TransferMode::Move)
		throw McpToolError("Uniform scaling is available only with a rotation mode.");
	const auto fitMode = plan.source == reference || requestedMode == MeshAnalysis::TransferMode::Move
		? requestedMode : MeshAnalysis::TransferMode::Centroid;

	std::set<std::string> uniqueSliders;
	for (const auto& name : plan.sliders) {
		if (!uniqueSliders.insert(name).second)
			throw McpToolError("Slider '" + name + "' is listed more than once.");
		size_t index = 0;
		if (!project.SliderIndexFromName(name, index))
			throw McpToolError("There is no slider '" + name + "'. list_sliders lists them.");
		if (project.SliderZap(index) || project.SliderUV(index) || project.SliderClamp(index) || project.SliderToggle(index))
			throw McpToolError("'" + name + "' isn't a position slider and can't be transferred.");
	}

	MeshAnalysis::TransferSource geometry(body, surface, anchors, plan.source != reference, allowScale);
	std::vector<std::string> stationary;
	std::vector<std::string> fitFailures;
	std::vector<std::string> noWritableTargets;
	json warnings = json::array();
	json sliderReports = json::array();
	json skippedTargets = json::array();

	for (const auto& name : plan.sliders) {
		SliderTransferBatch batch;
		batch.name = name;
		const auto status = ops.PlanSliderTransfer(plan.source, geometry, toGlobal, fitMode, plan.targets, plan.replace, batch);
		if (status == TransferStatus::ReadError)
			throw McpToolError("Could not read source morph for slider '" + name + "'.");
		if (status == TransferStatus::Stationary) {
			stationary.push_back(name);
			continue;
		}
		if (status == TransferStatus::FitError) {
			fitFailures.push_back(name);
			continue;
		}

		std::set<size_t> writableTargets;
		for (const auto& match : batch.targets)
			writableTargets.insert(match.index);
		for (size_t i = 0; i < plan.targets.size(); ++i) {
			if (writableTargets.count(i))
				continue;
			const auto& target = plan.targets[i];
			json skipped = {{"slider", name}, {"shape", target.shape->name.get()}};
			if (!plan.replace && project.SliderDataIsExternal(name, target.shape)) {
				skipped["reason"] = "linked_morph_protected";
			}
			else {
				std::vector<Vector3> previous;
				const OpResult read = ops.GetSliderDeltas(target.shape, name, previous);
				if (!read.ok) {
					skipped["reason"] = "target_morph_unavailable";
					skipped["detail"] = read.error;
				}
				else if (!plan.replace && std::any_of(previous.begin(), previous.end(), [](const Vector3& d) { return !d.IsZero(); })) {
					skipped["reason"] = "existing_morph_protected";
				}
				else {
					skipped["reason"] = "no_writable_change";
				}
			}
			skippedTargets.push_back(std::move(skipped));
		}
		if (batch.targets.empty()) {
			noWritableTargets.push_back(name);
			continue;
		}

		json motions = json::array();
		double worstRatio = 0.0;
		for (size_t i = 0; i < batch.motions.size(); ++i) {
			const auto& motion = batch.motions[i];
			motions.push_back({
				{"anchor", anchors[i]},
				{"samples", motion.fit.samples},
				{"rms", motion.fit.rms},
				{"maximum", motion.fit.maximum},
				{"motionRms", motion.fit.motionRms},
				{"uniformScale", motion.turn.scale}
			});
			if (motion.fit.NeedsReview()) {
				const double ratio = motion.fit.motionRms > 0.0 ? motion.fit.rms / motion.fit.motionRms
					: std::numeric_limits<double>::infinity();
				worstRatio = std::max(worstRatio, ratio);
			}
		}
		json matches = json::array();
		for (const auto& match : batch.targets) {
			const auto& target = plan.targets.at(match.index);
			json cleared = json::array();
			for (size_t group : match.clearedGroups)
				cleared.push_back(group < anchors.size() ? anchors[group] : -1);
			matches.push_back({
				{"shape", target.shape->name.get()},
				{"rmsChange", match.rms},
				{"clearedAnchorGroups", cleared}
			});
			plan.clearing += match.clearedGroups.size();
			plan.changedTargets++;
			if (project.SliderDataIsExternal(name, target.shape))
				plan.external++;
		}
		if (batch.needsReview)
			warnings.push_back({
				{"slider", name},
				{"worstRelativeRms", std::isfinite(worstRatio) ? json(worstRatio) : json("infinite")}
			});
		sliderReports.push_back({
			{"slider", name},
			{"needsReview", batch.needsReview},
			{"fits", motions},
			{"targets", matches}
		});
		plan.batches.push_back(std::move(batch));
	}

	if (!plan.batches.empty()) {
		const auto validation = ops.ValidateTransferWrites(plan.batches, plan.targets);
		if (!validation.ok)
			throw McpToolError(validation.error);
	}
	plan.skipped = plan.sliders.size() * plan.targets.size() - plan.changedTargets;

	std::vector<std::string> riskReasons;
	if (!warnings.empty())
		riskReasons.push_back("high fitting error");
	if (plan.clearing)
		riskReasons.push_back("existing movement will be cleared in stationary anchor groups");
	if (plan.external)
		riskReasons.push_back("linked slider data will become local copies");
	if (plan.batches.size() > 40)
		riskReasons.push_back("only the last 40 slider changes can be undone");
	if (plan.replace)
		riskReasons.push_back("replace existing target morphs is enabled");
	plan.requiresRiskConfirmation = !riskReasons.empty();

	// The fingerprint covers the project instance, rest geometry/topology, transforms, slider morphs,
	// target data ownership and all transfer options. Apply recomputes it before writing anything.
	TransferFingerprint fingerprint;
	fingerprint.AddUInt64(project.GetInstanceId());
	fingerprint.AddString(plan.sourceName);
	fingerprint.AddBool(plan.source == reference);
	fingerprint.AddUInt64(static_cast<std::uint64_t>(fitMode));
	fingerprint.AddUInt64(body.size());
	fingerprint.AddUInt64(MeshAnalysis::TransferTopology(body.size(), surface));
	fingerprint.AddVectors(body);
	fingerprint.AddTransform(toGlobal);
	fingerprint.AddUInt64(anchors.size());
	for (int vertex : anchors)
		fingerprint.AddUInt64(static_cast<std::uint64_t>(vertex));
	fingerprint.AddString(hasAutoAnchors ? McpArgs::String(args, "autoAnchors") : (hasAnchors ? "explicit" : "viewport"));
	fingerprint.AddString(modeName);
	fingerprint.AddBool(allowScale);
	fingerprint.AddBool(plan.replace);
	fingerprint.AddUInt64(plan.targets.size());
	for (const auto& target : plan.targets) {
		const std::string name = target.shape->name.get();
		fingerprint.AddString(name);
		const auto folders = project.activeSet.GetShapeDataFolders(name);
		fingerprint.AddUInt64(folders.size());
		for (const auto& folder : folders)
			fingerprint.AddString(folder);
		fingerprint.AddUInt64(target.points.size());
		std::vector<Triangle> triangles;
		target.shape->GetTriangles(triangles);
		fingerprint.AddUInt64(MeshAnalysis::TransferTopology(target.points.size(), triangles));
		fingerprint.AddVectors(target.points);
		fingerprint.AddTransform(target.toLocal);
	}
	fingerprint.AddUInt64(plan.sliders.size());
	for (const auto& name : plan.sliders) {
		size_t index = 0;
		project.SliderIndexFromName(name, index);
		fingerprint.AddString(name);
		fingerprint.AddUInt64(index);
		std::vector<Vector3> deltas;
		if (!ops.GetSliderDeltas(plan.source, name, deltas).ok)
			throw McpToolError("Could not fingerprint source morph for slider '" + name + "'.");
		fingerprint.AddVectors(deltas);
		for (const auto& target : plan.targets) {
			std::vector<Vector3> previous;
			if (!ops.GetSliderDeltas(target.shape, name, previous).ok)
				throw McpToolError("Could not fingerprint target morph for slider '" + name + "' on '" + target.shape->name.get() + "'.");
			fingerprint.AddVectors(previous);
			fingerprint.AddBool(project.SliderDataIsExternal(name, target.shape));
			// Slider aliases are keyed by morph target, which can differ from the shape.
			// A relink can change what will be localized without changing any deltas.
			const std::string& shapeName = target.shape->name.get();
			auto key = project.activeSet.ShapeToTarget(shapeName);
			if (key.empty())
				key = shapeName;
			fingerprint.AddString(key);
			auto& slider = project.activeSet[index];
			const auto alias = slider.TargetDataName(key);
			fingerprint.AddString(alias);
			if (auto* file = slider.GetDataFile(alias)) {
				fingerprint.AddString(file->fileName);
				fingerprint.AddBool(file->bLocal);
				fingerprint.AddBool(file->bInherited);
			}
		}
	}
	plan.fingerprint = fingerprint.ToString();

	json targetList = json::array();
	for (const auto& target : plan.targets)
		targetList.push_back(target.shape->name.get());
	plan.report = {
		{"source", plan.sourceName},
		{"targets", targetList},
		{"anchors", anchors},
		{"mode", modeName},
		{"effectiveMode", fitMode == MeshAnalysis::TransferMode::Move ? "move"
			: fitMode == MeshAnalysis::TransferMode::Anchored ? "anchored" : "centroid"},
		{"allowScale", allowScale},
		{"replace", plan.replace},
		{"requestedSliders", plan.sliders.size()},
		{"plannedSliders", plan.batches.size()},
		{"targetChanges", plan.changedTargets},
		{"skippedTargetChanges", plan.skipped},
		{"clearedAnchorGroups", plan.clearing},
		{"linkedMorphsToLocalize", plan.external},
		{"stationarySliders", stationary},
		{"fitFailures", fitFailures},
		{"noWritableTargets", noWritableTargets},
		{"skippedTargets", skippedTargets},
		{"warnings", warnings},
		{"sliders", sliderReports},
		{"requiresRiskConfirmation", plan.requiresRiskConfirmation},
		{"riskReasons", riskReasons},
		{"planFingerprint", plan.fingerprint}
	};
	return plan;
}

struct TransferStatusReport {
	size_t appliedTargets = 0;
	size_t appliedSliders = 0;
	size_t localizedTargets = 0;
	bool projectChanged = false;
	bool writeAttempted = false;
	std::string failure;

	McpToolResult Result(const TransferPlan& plan) const {
		McpToolResult result;
		result.data = {
			{"planFingerprint", plan.fingerprint},
			{"appliedSliders", appliedSliders},
			{"appliedTargets", appliedTargets},
			{"localizedTargets", localizedTargets},
			{"changed", projectChanged},
			{"completed", failure.empty()},
			{"partial", !failure.empty() && projectChanged}
		};
		if (!failure.empty()) {
			result.isError = true;
			result.data["error"] = failure;
			result.data["failure"] = failure;
		}
		return result;
	}
};

void ApplyTransferPlan(OutfitStudioMcp& mcp, const json& args, TransferPlan& plan, TransferStatusReport& status) {
	IStudioSession& session = mcp.Session();
	OutfitProject& project = mcp.Project();
	ProjectOperations ops = mcp.Ops();
	RefreshFlags refresh = RefreshFlags::None;
	for (auto& batch : plan.batches) {
		auto undo = std::make_unique<UndoStateProject>();
		for (const auto& match : batch.targets) {
			auto& target = plan.targets.at(match.index);
			std::unordered_map<uint16_t, Vector3> changes;
			std::vector<Vector3> before;
			SliderTransferBatch::Match current{match.index, 0, {}};
			if (!ops.CalculateSliderTransfer(batch, target, plan.replace, current, &changes, &before)
				|| current.clearedGroups != match.clearedGroups) {
				status.failure = "Target data changed after analysis. Analyze the transfer again.";
				break;
			}
			status.writeAttempted = true;
			if (project.SliderDataIsExternal(batch.name, target.shape) && plan.replace) {
				if (project.EnsureSliderDataLocal(batch.name, target.shape).empty()) {
					status.failure = "Could not make linked slider data local.";
					break;
				}
				status.localizedTargets++;
				status.projectChanged = true;
				refresh |= RefreshFlags::SliderData;
			}

			const size_t previousCount = undo->usss.size();
			const OpResult changed = ops.ChangeSliderDeltas(target.shape, batch.name, changes, *undo);
			if (!changed.ok) {
				status.failure = changed.error;
				break;
			}
			if (undo->usss.size() == previousCount)
				continue;

			const bool previouslyChanged = status.projectChanged;
			status.projectChanged = true;
			auto& state = undo->usss.back();
			state.SetTransferBaseline(std::move(before));
			if (!ops.TransferStateMatches(state, batch.name, true)) {
				const bool restored = ops.RestoreTransfer(target.shape, state, batch.name);
				undo->usss.pop_back(); // Never replay an unverified write.
				if (restored) {
					// RestoreTransfer verifies deltas only. A first write can leave a new data
					// record even when every delta returned to zero. Recheck only on failure.
					status.projectChanged = previouslyChanged || BuildTransferPlan(mcp, args).fingerprint != plan.fingerprint;
					status.failure = "Could not verify the target slider data. The current receiver's deltas were restored.";
					if (status.projectChanged)
						status.failure += " Project changes remain. Use snapshot_restore with autoSnapshot to recover the original state.";
				}
				else {
					status.failure = "Could not verify the target slider data, and automatic restoration failed. Do not save until the receiver has been inspected.";
				}
				if (status.projectChanged)
					refresh |= changed.refresh;
				break;
			}
			refresh |= changed.refresh;
			status.appliedTargets++;
		}
		if (!undo->usss.empty()) {
			session.Editor().undoHistory.PushState(std::move(undo));
			status.appliedSliders++;
		}
		if (!status.failure.empty())
			break;
	}

	if (status.projectChanged)
		session.SetPendingChanges();
	session.ApplyRefresh(refresh);
	session.UpdateUndoTools();
}

} // namespace

void AddTransferTools(OutfitStudioMcp& mcp) {
	McpTool analyze;
	analyze.name = "analyze_slider_transfer";
	analyze.description =
		"Plans the same whole-piece Slider Transfer as the dialog, without changing project data. "
		"Give a reference or master source, explicit receiving shapes and position sliders. Anchors can be "
		"source vertex indices, auto-detected as one or a left/right pair, or omitted to use the committed "
		"viewport anchors on the source. Returns fit errors, target changes, replacement/clearing risks and "
		"a planFingerprint. Pass that fingerprint to apply_slider_transfer; any relevant project change invalidates it.";
	analyze.inputSchema = TransferInputSchema(false);
	analyze.readOnly = true;
	analyze.handler = [&mcp, properties = analyze.inputSchema["properties"]](const json& args) {
		McpArgs::CheckFields(args, properties);
		TransferPlan plan = BuildTransferPlan(mcp, args);
		McpToolResult result;
		result.data = plan.report;
		return result;
	};
	mcp.AddTool(std::move(analyze));

	McpTool apply;
	apply.name = "apply_slider_transfer";
	apply.description =
		"Applies the exact plan returned by analyze_slider_transfer. Repeat the same source, targets, sliders, "
		"anchors or autoAnchors, mode, allowScale and replace arguments, and pass its planFingerprint. Rebuilds "
		"the plan and refuses if its fingerprint changed. Requires confirm=true and, when the analysis reports any risk reason, "
		"confirmRisks=true. Refuses during anchor editing or physics preview. Each changed slider is one undo step. "
		"Undo does not restore links. A mandatory in-memory snapshot is saved before writing, even for undoable changes. "
		"Use snapshot_restore with autoSnapshot to recover links and deltas. Restoring clears undo history and viewport anchors.";
	apply.inputSchema = TransferInputSchema(true);
	apply.handler = [&mcp, properties = apply.inputSchema["properties"]](const json& args) {
		McpArgs::CheckFields(args, properties);
		const auto state = mcp.Session().GetPivotAnchorState();
		if (state.captureActive || state.editingActive || state.physicsActive)
			throw McpToolError("Finish anchor editing and stop physics preview before applying a transfer.");
		const bool confirm = McpArgs::Bool(args, "confirm", false);
		const bool confirmRisks = McpArgs::Bool(args, "confirmRisks", false);
		TransferPlan plan = BuildTransferPlan(mcp, args);
		const std::string expected = McpArgs::String(args, "planFingerprint");
		if (expected != plan.fingerprint)
			throw McpToolError("The project geometry or slider data changed after analysis. Run analyze_slider_transfer again.");
		if (!confirm)
			throw McpToolError("Set confirm=true only after reviewing the analysis.");
		if (plan.requiresRiskConfirmation && !confirmRisks)
			throw McpToolError("The analysis reports risks. Review riskReasons and set confirmRisks=true only if you accept them.");
		if (plan.batches.empty())
			throw McpToolError("The analysis contains no writable slider changes.");

		std::string snapshotName;
		try {
			snapshotName = mcp.Snapshots().SaveAutomatic(mcp, "apply_slider_transfer");
		}
		catch (const std::exception& error) {
			throw McpToolError("Could not create the automatic snapshot; no changes were made. " + std::string(error.what()));
		}
		if (snapshotName.empty())
			throw McpToolError("Could not create the automatic snapshot; no changes were made.");

		TransferStatusReport status;
		try {
			ApplyTransferPlan(mcp, args, plan, status);
		}
		catch (const std::exception& error) {
			status.failure = std::string("Transfer interrupted: ") + error.what();
			// A mutator may throw after changing a receiver but before returning its undo step.
			if (!status.projectChanged) {
				try {
					status.projectChanged = BuildTransferPlan(mcp, args).fingerprint != plan.fingerprint;
				}
				catch (const std::exception&) {
					// Keep the original error and checkpoint if the project cannot be inspected.
					status.projectChanged = status.writeAttempted;
					if (status.writeAttempted)
						status.failure += " Could not verify the project. Restore autoSnapshot before saving.";
				}
			}
			if (status.projectChanged)
				mcp.Session().SetPendingChanges();
		}
		auto result = status.Result(plan);
		result.data["autoSnapshot"] = snapshotName;
		return result;
	};
	mcp.AddTool(std::move(apply));
}
