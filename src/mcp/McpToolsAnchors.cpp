/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#include "OutfitStudioMcp.h"
#include "McpHelpers.h"
#include "project/StudioSession.h"
#include "project/EditorState.h"

#include "components/TweakBrush.h"
#include "components/UndoHistory.h"
#include <cmath>
#include <set>
#include <utility>

using nlohmann::json;
using namespace nifly;

namespace {

json PivotAnchorStateToJson(const PivotAnchorState& state) {
	json anchors = json::array();
	for (const auto& anchor : state.anchors)
		anchors.push_back({
			{"shape", anchor.shapeName},
			{"vertex", anchor.vertexIndex},
			{"radius", anchor.radius}
		});

	return {
		{"anchors", anchors},
		{"selected", state.selectedIndex},
		{"individualOrigins", state.individualOrigins},
		{"normalOrientation", state.normalOrientation},
		{"showOriginAxes", state.showOriginAxes},
		{"gizmoXMirror", state.gizmoXMirror},
		{"markerTransparency", state.markerTransparency},
		{"captureActive", state.captureActive},
		{"editingActive", state.editingActive},
		{"physicsActive", state.physicsActive}
	};
}

McpToolResult TransformAnchored(OutfitStudioMcp& mcp, const json& args) {
	auto& session = mcp.Session();
	const auto state = session.GetPivotAnchorState();
	if (state.captureActive || state.editingActive || state.physicsActive || state.anchors.empty())
		throw McpToolError("Commit pivot anchors and finish editing or physics preview first.");
	mcp.CheckPositionEdit();
	if (args.contains("shapes") && (!args["shapes"].is_array() || args["shapes"].empty()))
		throw McpToolError("Give a nonempty shapes array or omit it to use the selection.");
	const auto shapes = mcp.Shapes(args, "shapes", McpArgs::Bool(args, "allowReference", false));
	const auto op = McpArgs::String(args, "operation");
	const auto axis = McpArgs::String(args, "axis");
	const float value = static_cast<float>(McpArgs::Number(args, "value"));
	if (!std::isfinite(value) || (axis != "x" && axis != "y" && axis != "z" && !(op == "scale" && axis == "uniform")))
		throw McpToolError("Use a finite value and x, y, z or uniform (scale only).");
	const Vector3 direction(axis == "x", axis == "y", axis == "z");
	Matrix4 transform;
	if (op == "move")
		transform.Translate(direction * value);
	else if (op == "rotate")
		transform.PushRotate(value * DEG2RAD, direction);
	else if (op == "scale" && value >= 0.01f)
		transform.PushScale(axis == "x" || axis == "uniform" ? value : 1.0f,
		                    axis == "y" || axis == "uniform" ? value : 1.0f,
		                    axis == "z" || axis == "uniform" ? value : 1.0f);
	else
		throw McpToolError("Choose move, rotate or scale (factor at least 0.01).");

	std::vector<MeshVertexAnchorRef> refs;
	std::vector<TweakBrushInfluenceOrigin> origins;
	Vector3 sum, center;
	for (const auto& anchor : state.anchors) {
		auto* mesh = ShapeMesh(mcp, mcp.Shape(anchor.shapeName));
		const int index = anchor.vertexIndex;
		if (index < 0 || index >= mesh->nVerts)
			throw McpToolError("The committed anchor no longer exists.");
		refs.push_back({mesh, index});
		GizmoFrame frame;
		if (state.normalOrientation) {
			const auto normal = mesh->TransformDirMeshToModel(mesh->LiveVertexNormal(index));
			frame = FrameFromNormal(normal);
			if (normal.length() > EPSILON)
				sum += frame.z;
		}
		origins.push_back({mesh->TransformPosMeshToModel(mesh->verts[index]), anchor.radius, frame});
	}
	if (!CalculateMeshVertexAnchorCentroid(refs, center))
		throw McpToolError("Cannot resolve the committed pivot.");
	const size_t active = static_cast<size_t>(state.selectedIndex);
	const auto frame = sum.length() > EPSILON ? FrameFromNormal(sum) : origins[active < origins.size() ? active : 0].frame;
	const bool fromRight = McpArgs::Bool(args, "fromRight", true);
	TB_XForm brush;
	if (state.individualOrigins) {
		brush.setMirror(state.gizmoXMirror);
		brush.SetFrame(frame, state.normalOrientation);
		if (!brush.ConfigureIndividualOrigins(origins, state.selectedIndex))
			throw McpToolError("Individual Origins requires a positive anchor radius.");
		brush.PrepareRegions(fromRight);
	}

	auto& editor = session.Editor();
	auto undo = std::make_unique<UndoStateProject>();
	undo->undoType = UndoType::VertexPosition;
	if (editor.bEditSlider) {
		undo->sliderName = editor.activeSlider;
		undo->sliderscale = mcp.Project().SliderValue(editor.activeSlider);
	}
	size_t changed = 0;
	std::set<NiShape*> seen;
	for (auto* shape : shapes) {
		if (!seen.insert(shape).second)
			throw McpToolError("Give each receiver only once.");
		if (editor.bEditSlider && mcp.Project().SliderDataIsExternal(editor.activeSlider, shape))
			throw McpToolError("Make linked slider data local before transforming it.");
		auto* mesh = ShapeMesh(mcp, shape);
		if (mesh->nVerts != shape->GetNumVertices())
			throw McpToolError("The viewport mesh is stale.");
		UndoStateShape step;
		step.shapeName = shape->name.get();
		for (int i = 0; i < mesh->nVerts; ++i) {
			const auto start = mesh->verts[i];
			const auto point = mesh->TransformPosMeshToModel(start);
			const auto target = state.individualOrigins ? brush.TransformIndividualPoint(point, transform)
				: TransformOriginPoint(point, center, frame, transform, state.normalOrientation, false, state.gizmoXMirror, center.x, fromRight);
			const auto diff = mesh->TransformDiffModelToMesh(target - point) * (mesh->mask ? 1.0f - mesh->mask[i] : 1.0f);
			if (!std::isfinite((start + diff).length2()) || !std::isfinite(diff.length2()))
				throw McpToolError("The transform exceeds the coordinate range.");
			if (diff.IsZero(true))
				continue;
			step.pointStartState[i] = start;
			step.pointEndState[i] = start + diff;
		}
		if (!step.pointEndState.empty()) {
			changed += step.pointEndState.size();
			undo->usss.push_back(std::move(step));
		}
	}
	if (!changed)
		throw McpToolError("No vertices changed. Check the masks, radii and transform.");
	auto* step = editor.undoHistory.PushState(std::move(undo));
	session.ApplyUndoState(step, false);
	session.UpdateUndoTools();
	McpToolResult result;
	result.data = {{"changedVertices", changed}, {"individualOrigins", state.individualOrigins}};
	return result;
}

} // namespace

void AddPivotAnchorTools(OutfitStudioMcp& mcp) {
	IStudioSession* session = &mcp.Session();

	McpTool get;
	get.name = "get_pivot_anchors";
	get.description =
		"Returns the committed pivot anchors of the viewport's anchored transform gizmo and its settings. "
		"Each anchor is a shape name, vertex index and influence radius. captureActive is true while the user "
		"is picking anchors; in that case the returned list is the last committed set.";
	get.readOnly = true;
	get.handler = [session](const json&) {
		McpToolResult result;
		result.data = PivotAnchorStateToJson(session->GetPivotAnchorState());
		return result;
	};
	mcp.AddTool(std::move(get));

	McpTool set;
	set.name = "set_pivot_anchor_state";
	set.description =
		"Sets committed pivot anchors directly by shape name and vertex index, without mouse picking. "
		"An empty anchors array clears them. Each anchor can include a radius (default 0). "
		"Optional settings change Individual Origins, normal-aligned axes, local origin axes visibility, "
		"gizmo X Mirror and marker transparency. Replacing anchors clears selection unless selected is supplied. "
		"Other omitted settings stay unchanged. Individual Origins needs a positive radius on at least one "
		"anchor before a transform can start. Refuses while viewport anchor "
		"picking, animation playback or physics preview pumping is active. selected is the zero-based anchor "
		"index, or -1 for none.";
	const json anchorSchema = {
		{"type", "object"},
		{"properties", {
			{"shape", McpProp("string", "Exact shape name in the open project")},
			{"vertex", McpProp("integer", "Zero-based vertex index on that shape")},
			{"radius", McpProp("number", "Influence radius in viewport model units (1 = 10 NIF units), from 0 to 1000; default 0")}
		}},
		{"required", {"shape", "vertex"}},
		{"additionalProperties", false}
	};
	set.inputSchema = McpSchema({
		{"anchors", {{"type", "array"}, {"items", anchorSchema}, {"description", "New committed anchors. Empty clears all."}}},
		{"selected", McpProp("integer", "Selected anchor index, or -1 for none")},
		{"individualOrigins", McpProp("boolean", "Use an independent transform origin for each anchor")},
		{"normalOrientation", McpProp("boolean", "Align the gizmo axes to anchor surface normals")},
		{"showOriginAxes", McpProp("boolean", "Show local axes at the pivot anchors")},
		{"gizmoXMirror", McpProp("boolean", "Mirror gizmo transforms across the model X plane")},
		{"markerTransparency", McpProp("number", "Anchor marker transparency from 0 (opaque) to 1 (transparent)")}
	});
	set.inputSchema["additionalProperties"] = false;
	set.inputSchema["minProperties"] = 1;
	auto& properties = set.inputSchema["properties"];
	properties["markerTransparency"].update({{"minimum", 0}, {"maximum", 1}});
	properties["selected"]["minimum"] = -1;
	auto& fields = properties["anchors"]["items"]["properties"];
	fields["vertex"]["minimum"] = 0;
	fields["radius"].update({{"minimum", 0}, {"maximum", 1000}});
	set.handler = [session, properties](const json& args) {
		McpArgs::CheckFields(args, properties);
		if (args.empty())
			throw McpToolError("Give anchors or at least one setting to change.");

		PivotAnchorState state = session->GetPivotAnchorState();
		if (const json* anchors = McpArgs::Find(args, "anchors")) {
			if (!anchors->is_array())
				McpArgs::Wrong("anchors", "an array of anchor objects");
			state.anchors.clear();
			for (const auto& item : *anchors) {
				if (!item.is_object() || !item.contains("shape") || !item["shape"].is_string()
					|| !item.contains("vertex") || !item["vertex"].is_number_integer())
					McpArgs::Wrong("anchors", "an array of objects with shape and vertex");
				McpArgs::CheckFields(item, properties["anchors"]["items"]["properties"]);
				PivotAnchorInfo anchor;
				anchor.shapeName = item["shape"].get<std::string>();
				anchor.vertexIndex = McpArgs::Index(item["vertex"], "vertex");
				if (item.contains("radius")) {
					if (!item["radius"].is_number())
						McpArgs::Wrong("anchors", "anchor objects with a numeric radius");
					const double radius = item["radius"].get<double>();
					if (!(radius >= 0 && radius <= 1000))
						McpArgs::Wrong("radius", "between 0 and 1000");
					anchor.radius = static_cast<float>(radius);
				}
				state.anchors.push_back(std::move(anchor));
			}
			if (!McpArgs::Has(args, "selected"))
				state.selectedIndex = -1;
		}
		if (McpArgs::Has(args, "selected"))
			state.selectedIndex = McpArgs::Index(args["selected"], "selected", -1);
		if (McpArgs::Has(args, "individualOrigins"))
			state.individualOrigins = McpArgs::Bool(args, "individualOrigins", state.individualOrigins);
		if (McpArgs::Has(args, "normalOrientation"))
			state.normalOrientation = McpArgs::Bool(args, "normalOrientation", state.normalOrientation);
		if (McpArgs::Has(args, "showOriginAxes"))
			state.showOriginAxes = McpArgs::Bool(args, "showOriginAxes", state.showOriginAxes);
		if (McpArgs::Has(args, "gizmoXMirror"))
			state.gizmoXMirror = McpArgs::Bool(args, "gizmoXMirror", state.gizmoXMirror);
		if (McpArgs::Has(args, "markerTransparency")) {
			const double transparency = McpArgs::Number(args, "markerTransparency");
			if (!(transparency >= 0 && transparency <= 1))
				McpArgs::Wrong("markerTransparency", "between 0 and 1");
			state.markerTransparency = static_cast<float>(transparency);
		}

		std::string error;
		if (!session->SetPivotAnchorState(state, error))
			throw McpToolError(error.empty() ? "The viewport rejected the pivot anchor state." : error);

		McpToolResult result;
		result.data = PivotAnchorStateToJson(session->GetPivotAnchorState());
		return result;
	};
	mcp.AddTool(std::move(set));

	McpTool transform;
	transform.name = "transform_anchored";
	transform.description = "Apply one gizmo operation using committed anchors, current normals, radii, X mirror and masks. "
		"Axes and move distances use viewport model space (1 unit = 10 NIF units), rotation uses degrees and scale uses factors. "
		"Uses the active slider in edit mode. One undo step.";
	transform.inputSchema = McpSchema({
		{"shapes", McpStringList("Nonempty receiver list. Omit to use the current selection.")},
		{"operation", {{"type", "string"}, {"enum", {"move", "rotate", "scale"}}}},
		{"axis", {{"type", "string"}, {"enum", {"x", "y", "z", "uniform"}}}},
		{"value", McpProp("number", "Distance, angle or scale factor. Uniform is scale only.")},
		{"fromRight", McpProp("boolean", "Mirror from positive model X by default. A selected off-plane individual origin takes precedence.")},
		{"allowReference", McpProp("boolean", "Explicitly allow changing the reference shape.")}
	}, {"operation", "axis", "value"});
	transform.inputSchema["properties"]["shapes"]["minItems"] = 1;
	transform.handler = [&mcp, fields = transform.inputSchema["properties"]](const json& args) {
		McpArgs::CheckFields(args, fields);
		return TransformAnchored(mcp, args);
	};
	mcp.AddTool(std::move(transform));
}
