/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

// Viewport: pivot anchor capture, marker updates and individual origin selection

#include "AnimationPlayer.h"
#include "GLPanel.h"
#include "OutfitStudioFrame.h"
#include "PhysicsPreview.h"
#include "components/Mesh.h"
#include "components/OriginTransform.h"

#include <algorithm>
#include <cmath>
#include <limits>

using namespace nifly;

void wxGLPanel::UpdateOriginFrames() {
	if (isTransforming)
		return;
	gizmoFrame = {};
	anchorFrames.clear();
	const auto& anchors = pivotAnchorCaptureActive ? pendingPivotAnchors : attachedPivotAnchors;
	if ((!normalOrientation && !showOriginAxes) || nodesMode || bonesMode || anchors.empty())
		return;
	Vector3 sum;
	for (const auto& anchor : anchors) {
		Mesh* mesh = gls.GetMesh(anchor.shapeName);
		Vector3 normal;
		if (mesh)
			normal = mesh->TransformDirMeshToModel(mesh->LiveVertexNormal(anchor.vertexIndex));
		anchorFrames.push_back(FrameFromNormal(normal));
		if (normal.length() > EPSILON)
			sum += anchorFrames.back().z;
	}
	if (normalOrientation) {
		size_t active = selectedPivotAnchorIndex >= 0 ? selectedPivotAnchorIndex : 0;
		if (individualOrigins && (active >= anchors.size() || anchors[active].radius <= EPSILON)) {
			active = 0;
			while (active < anchors.size() && anchors[active].radius <= EPSILON)
				++active;
			if (active == anchors.size())
				return;
		}
		gizmoFrame = individualOrigins || sum.length() <= EPSILON ? anchorFrames.at(active < anchors.size() ? active : 0) : FrameFromNormal(sum);
	}
}

bool wxGLPanel::ResolvePivotAnchorCenter(const std::vector<PivotAnchor>& anchors, Vector3& center) {
	std::vector<MeshVertexAnchorRef> resolvedAnchors;
	resolvedAnchors.reserve(anchors.size());

	// Keep all markers available for editing when no radius has been set yet.
	const bool activeOnly = individualOrigins && std::any_of(anchors.begin(), anchors.end(), [](const PivotAnchor& anchor) { return anchor.radius > EPSILON; });
	for (const auto& anchor : anchors)
		if (!activeOnly || anchor.radius > EPSILON)
			resolvedAnchors.push_back({gls.GetMesh(anchor.shapeName), anchor.vertexIndex});

	return CalculateMeshVertexAnchorCentroid(resolvedAnchors, center);
}

bool wxGLPanel::ResolveAttachedPivotCenter(Vector3& center) {
	return ResolvePivotAnchorCenter(attachedPivotAnchors, center);
}

void wxGLPanel::ClearAttachedPivotMarkers() {
	for (size_t i = 0; i < attachedPivotMarkerCount; ++i) {
		for (int axis = 0; axis < 3; ++axis)
			gls.DeleteOverlay("OriginAxis" + std::to_string(axis) + "_" + std::to_string(i));
		gls.DeleteOverlay("AttachedPivotAnchor_" + std::to_string(i));
		gls.DeleteOverlay("AttachedPivotAnchorRadius_" + std::to_string(i));
	}
	attachedPivotMarkerCount = 0;
	gls.DeleteOverlay("AttachedPivotCenter");
}

void wxGLPanel::UpdateAttachedPivotMarkers(const Vector3& center) {
	UpdateOriginFrames();
	const auto& anchors = pivotAnchorCaptureActive ? pendingPivotAnchors : attachedPivotAnchors;
	// Keep newly picked vertices visible until capture ends, even with hidden markers.
	const float markerAlpha = std::max(pivotAnchorCaptureActive ? 0.35f : 0.0f, 1.0f - pivotMarkerTransparency);
	for (size_t i = 0; i < anchors.size(); ++i) {
		Mesh* mesh = gls.GetMesh(anchors[i].shapeName);
		if (!mesh || anchors[i].vertexIndex < 0 || anchors[i].vertexIndex >= mesh->nVerts)
			continue;

		const Vector3 pos = mesh->TransformPosMeshToModel(mesh->verts[anchors[i].vertexIndex]);
		Vector3 normal(0.0f, 0.0f, 1.0f);
		if (mesh->norms) {
			normal = mesh->TransformDirMeshToModel(mesh->norms[anchors[i].vertexIndex]);
			const float normalLength = normal.length();
			if (normalLength > EPSILON)
				normal /= normalLength;
			else
				normal = Vector3(0.0f, 0.0f, 1.0f);
		}

		const bool selected = activeTool == ToolID::OriginRadius && static_cast<int>(i) == selectedPivotAnchorIndex;
		Mesh* marker = gls.AddVis3dSphere(pos, 0.035f, selected ? Vector3(0.65f, 1.0f, 0.8f) : Vector3(0.2f, 0.85f, 1.0f), "AttachedPivotAnchor_" + std::to_string(i));
		if (marker) {
			marker->prop.alpha = markerAlpha;
			// The radius tool picks markers in screen space. Keep the marker
			// from intercepting an overlapping transform handle.
			marker->bvh.reset();
		}

		if (showOriginAxes && i < anchorFrames.size()) {
			const auto& frame = anchorFrames[i];
			const Vector3 colors[] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
			for (int axis = 0; axis < 3; ++axis) {
				auto* line = gls.AddVisSeg(pos, pos + frame.ToModel(colors[axis]) * 0.2f, "OriginAxis" + std::to_string(axis) + "_" + std::to_string(i));
				if (line) {
					line->color = colors[axis];
					line->prop.alpha = markerAlpha;
				}
			}
		}
		const std::string radiusName = "AttachedPivotAnchorRadius_" + std::to_string(i);
		if (individualOrigins && anchors[i].radius > EPSILON) {
			const float ringThickness = std::max(0.004f, anchors[i].radius * 0.015f);
			Mesh* radiusRing = gls.AddVis3dRing(pos, normal, anchors[i].radius, ringThickness, Vector3(0.2f, 0.85f, 1.0f), radiusName);
			if (radiusRing) {
				radiusRing->prop.alpha = markerAlpha;
				radiusRing->bvh.reset();
			}
		}
		else {
			gls.DeleteOverlay(radiusName);
		}
		attachedPivotMarkerCount = i + 1;
	}

	Mesh* centerMarker = gls.AddVis3dSphere(center, 0.075f, Vector3(1.0f, 0.65f, 0.1f), "AttachedPivotCenter");
	if (centerMarker) {
		centerMarker->prop.alpha = markerAlpha;
		centerMarker->bvh.reset();
	}
}

void wxGLPanel::UpdateAttachedPivot() {
	if (attachedPivotAnchors.empty() && pendingPivotAnchors.empty() && !attachedPivotMarkerCount)
		return;

	attachedPivotDirty = true;
	gls.RenderOneFrame();
}

void wxGLPanel::RefreshAttachedPivot() {
	// Physics frames skip it; StopPump's ApplyPose catches up.
	if (!attachedPivotDirty || (os && os->physicsPreview && os->physicsPreview->IsPumping()))
		return;

	attachedPivotDirty = false;
	ClearAttachedPivotMarkers();

	Vector3 center;
	if (pivotAnchorCaptureActive) {
		if (!pendingPivotAnchors.empty() && ResolvePivotAnchorCenter(pendingPivotAnchors, center))
			UpdateAttachedPivotMarkers(center);
	}
	else if (ResolveAttachedPivotCenter(center)) {
		UpdateAttachedPivotMarkers(center);
		if (transformMode && !isTransforming)
			ShowTransformTool(true, false);
	}
	else if (!attachedPivotAnchors.empty()) {
		// Changes tool states and closes popups, so not while a frame is being drawn.
		CallAfter([this]() { InvalidateAttachedPivot(); });
	}
}

void wxGLPanel::SetIndividualOrigins(bool enabled) {
	individualOrigins = enabled;
	os->UpdatePivotAnchorTools(pivotAnchorCaptureActive, !pivotAnchorCaptureActive && HasPivotAnchors());
	isSelectingPivotAnchor = false;
	isAdjustingPivotAnchorRadius = false;
	selectedPivotAnchorIndex = -1;
	os->CloseBrushSettings();
	UpdateAttachedPivot();
}

void wxGLPanel::SelectOrigin(int index) {
	if (index >= 0 && index < static_cast<int>(attachedPivotAnchors.size())) {
		selectedPivotAnchorIndex = index;
		UpdateAttachedPivot();
	}
}

void wxGLPanel::SetSelectedPivotAnchorRadius(float radius) {
	if (pivotAnchorCaptureActive || selectedPivotAnchorIndex < 0 || selectedPivotAnchorIndex >= static_cast<int>(attachedPivotAnchors.size()) || !std::isfinite(radius))
		return;

	const float newRadius = std::clamp(radius, 0.0f, 1000.0f);
	attachedPivotAnchors[selectedPivotAnchorIndex].radius = newRadius;
	UpdateAttachedPivot();
}

void wxGLPanel::SetPivotMarkerTransparency(float transparency) {
	pivotMarkerTransparency = std::clamp(transparency, 0.0f, 1.0f);
	UpdateAttachedPivot();
}

bool wxGLPanel::StartPivotAnchorInteraction(const wxPoint& screenPos) {
	if (!individualOrigins || pivotAnchorCaptureActive || attachedPivotAnchors.empty() || !os
		|| (os->currentTabButton != os->meshTabButton && os->currentTabButton != os->lightsTabButton))
		return false;

	Vector3 ray, eye;
	gls.GetPickRay(screenPos.x, screenPos.y, nullptr, ray, eye);
	float bestDistance = std::numeric_limits<float>::max();
	int bestIndex = -1;
	bool hitRadius = false;
	Vector3 bestPosition;
	Vector3 bestNormal(0.0f, 0.0f, 1.0f);

	for (size_t i = 0; i < attachedPivotAnchors.size(); ++i) {
		const PivotAnchor& anchor = attachedPivotAnchors[i];
		Mesh* mesh = gls.GetMesh(anchor.shapeName);
		if (!mesh || anchor.vertexIndex < 0 || anchor.vertexIndex >= mesh->nVerts)
			continue;

		const Vector3 position = mesh->TransformPosMeshToModel(mesh->verts[anchor.vertexIndex]);
		Vector3 normal(0.0f, 0.0f, 1.0f);
		if (mesh->norms) {
			normal = mesh->TransformDirMeshToModel(mesh->norms[anchor.vertexIndex]);
			const float normalLength = normal.length();
			if (normalLength > EPSILON)
				normal /= normalLength;
			else
				normal = Vector3(0.0f, 0.0f, 1.0f);
		}

		float markerX = 0.0f;
		float markerY = 0.0f;
		if (!gls.ProjectPointToViewport(position, markerX, markerY))
			continue;

		const float markerDistance = std::hypot(static_cast<float>(screenPos.x) - markerX, static_cast<float>(screenPos.y) - markerY);
		const float depth = (position - eye).dot(ray);
		const bool onSphere = depth >= 0 && (eye + ray * depth).DistanceTo(position) <= 0.035f;
		if ((onSphere || markerDistance <= FromDIP(12)) && (hitRadius || markerDistance < bestDistance)) {
			bestDistance = markerDistance;
			bestIndex = static_cast<int>(i);
			hitRadius = false;
			bestPosition = position;
			bestNormal = normal;
		}

		if (anchor.radius <= EPSILON)
			continue;

		const Vector3 reference = std::fabs(normal.z) < 0.9f ? Vector3(0.0f, 0.0f, 1.0f) : Vector3(0.0f, 1.0f, 0.0f);
		Vector3 tangent = normal.cross(reference);
		const float tangentLength = tangent.length();
		if (tangentLength <= EPSILON)
			continue;
		tangent /= tangentLength;
		Vector3 bitangent = normal.cross(tangent);
		const float bitangentLength = bitangent.length();
		if (bitangentLength <= EPSILON)
			continue;
		bitangent /= bitangentLength;

		float ringDistance = std::numeric_limits<float>::max();
		Vector2 previous;
		bool projected = false;
		for (int sample = 0; sample <= 48; ++sample) {
			const float angle = 6.2831853071795864769f * static_cast<float>(sample) / 48.0f;
			const Vector3 ringPoint = position + tangent * (std::cos(angle) * anchor.radius) + bitangent * (std::sin(angle) * anchor.radius);
			float ringX = 0.0f;
			float ringY = 0.0f;
			if (!gls.ProjectPointToViewport(ringPoint, ringX, ringY)) {
				projected = false;
				continue;
			}
			const Vector2 current(ringX, ringY);
			if (projected)
				ringDistance = std::min(ringDistance, OriginSegmentDistance(Vector2(float(screenPos.x), float(screenPos.y)), previous, current));
			previous = current;
			projected = true;
		}

		if ((bestIndex < 0 || hitRadius) && ringDistance <= FromDIP(7) && ringDistance < bestDistance) {
			bestDistance = ringDistance;
			bestIndex = static_cast<int>(i);
			hitRadius = true;
			bestPosition = position;
			bestNormal = normal;
		}
	}

	if (bestIndex < 0)
		return false;

	SelectOrigin(bestIndex);

	if (hitRadius) {
		pivotAnchorRadiusDragOrigin = bestPosition;
		pivotAnchorRadiusDragNormal = bestNormal;
		pivotAnchorRadiusDragPlaneDist = bestPosition.dot(bestNormal);
		isAdjustingPivotAnchorRadius = true;
		UpdatePivotAnchorRadius(screenPos);
	}
	else {
		isSelectingPivotAnchor = true;
	}
	return true;
}

void wxGLPanel::UpdatePivotAnchorRadius(const wxPoint& screenPos) {
	if (!isAdjustingPivotAnchorRadius || selectedPivotAnchorIndex < 0 || selectedPivotAnchorIndex >= static_cast<int>(attachedPivotAnchors.size()))
		return;

	Vector3 point;
	if (!gls.CollidePlane(screenPos.x, screenPos.y, point, pivotAnchorRadiusDragNormal, pivotAnchorRadiusDragPlaneDist))
		return;

	SetSelectedPivotAnchorRadius(pivotAnchorRadiusDragOrigin.DistanceTo(point));
}

void wxGLPanel::EndPivotAnchorRadiusDrag() {
	isAdjustingPivotAnchorRadius = false;
}

void wxGLPanel::MarkAttachedPivotDirty(const std::string& shapeName) {
	auto referencesShape = [&shapeName](const std::vector<PivotAnchor>& anchors) {
		return std::any_of(anchors.begin(), anchors.end(), [&shapeName](const PivotAnchor& anchor) { return anchor.shapeName == shapeName; });
	};

	if (!referencesShape(attachedPivotAnchors) && !referencesShape(pendingPivotAnchors))
		return;

	attachedPivotDirty = true;
}

void wxGLPanel::InvalidateAttachedPivot() {
	ClearAttachedPivot();
	if (transformMode && !isTransforming)
		ShowTransformTool();
	else
		gls.RenderOneFrame();
}

void wxGLPanel::ClearAttachedPivot() {
	ClearAttachedPivotMarkers();
	attachedPivotAnchors.clear();
	pendingPivotAnchors.clear();
	pivotAnchorCaptureActive = false;
	isCapturingPivotAnchor = false;
	isSelectingPivotAnchor = false;
	isAdjustingPivotAnchorRadius = false;
	selectedPivotAnchorIndex = -1;
	attachedPivotDirty = false;
	if (os) {
		os->UpdatePivotAnchorTools(false, false);
		os->CloseBrushSettings();
	}
}

void wxGLPanel::InvalidatePivotAnchorsForShape(const std::string& shapeName) {
	auto referencesShape = [&shapeName](const std::vector<PivotAnchor>& anchors) {
		return std::any_of(anchors.begin(), anchors.end(), [&shapeName](const PivotAnchor& anchor) { return anchor.shapeName == shapeName; });
	};

	if (referencesShape(attachedPivotAnchors) || referencesShape(pendingPivotAnchors))
		InvalidateAttachedPivot();
}

void wxGLPanel::ClearPivotAnchors() {
	InvalidateAttachedPivot();
}

void wxGLPanel::CancelPivotAnchorCapture() {
	if (!pivotAnchorCaptureActive)
		return;
	pivotAnchorCaptureActive = false;
	pendingPivotAnchors.clear();
	selectedPivotAnchorIndex = pivotSelectionBeforeCapture;
	UpdateAttachedPivot();
	if (os) {
		os->UpdatePivotAnchorTools(false, !attachedPivotAnchors.empty());
		os->CloseBrushSettings();
	}
}

void wxGLPanel::BeginPivotAnchorCapture() {
	if (pivotAnchorCaptureActive || !os || (os->animation && os->animation->IsPlaying()) || (os->physicsPreview && os->physicsPreview->IsPumping()))
		return;
	pivotSelectionBeforeCapture = selectedPivotAnchorIndex;
	pendingPivotAnchors = attachedPivotAnchors;
	pivotAnchorCaptureActive = true;
	selectedPivotAnchorIndex = -1;
	os->CloseBrushSettings();
	os->UpdatePivotAnchorTools(true, false);
	SetFocus();
	UpdateAttachedPivot();
}

bool wxGLPanel::CapturePivotAnchor(const wxPoint& screenPos) {
	if (!pivotAnchorCaptureActive || !os || (os->animation && os->animation->IsPlaying()) || (os->physicsPreview && os->physicsPreview->IsPumping()))
		return false;

	GLSurface::CursorHitResult hit;
	if (!gls.UpdateCursor(screenPos.x, screenPos.y, true, &hit) || !hit.hitMesh || hit.hoverPoint < 0)
		return false;

	auto it = std::find_if(pendingPivotAnchors.begin(), pendingPivotAnchors.end(), [&hit](const PivotAnchor& anchor) {
		return anchor.shapeName == hit.hitMeshName && anchor.vertexIndex == hit.hoverPoint;
	});
	if (it == pendingPivotAnchors.end())
		pendingPivotAnchors.push_back({hit.hitMeshName, hit.hoverPoint});
	else
		pendingPivotAnchors.erase(it);

	UpdateAttachedPivot();
	return true;
}

void wxGLPanel::CommitPivotAnchorCapture() {
	if (!pivotAnchorCaptureActive)
		return;
	if (pendingPivotAnchors.empty()) {
		ClearPivotAnchors();
		return;
	}
	attachedPivotAnchors = pendingPivotAnchors;
	pendingPivotAnchors.clear();
	pivotAnchorCaptureActive = false;
	selectedPivotAnchorIndex = -1;
	UpdateAttachedPivot();
	if (os)
		os->UpdatePivotAnchorTools(false, !attachedPivotAnchors.empty());
}
