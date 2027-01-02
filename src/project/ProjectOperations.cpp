/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#include "ProjectOperations.h"
#include "NifUtil.hpp"
#include "components/ClippingFixer.h"
#include "components/MaskOps.h"
#include "components/MaskTransfer.h"
#include "components/StarfieldSpace.h"
#include "components/WeightNorm.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <cfloat>
#include <limits>
#include <optional>
#include <unordered_set>
#include <wx/filename.h>
#include <wx/log.h>

using namespace nifly;

namespace {
// Moves each rigid part out of the body as a whole where the slider makes it sink in, along the direction the
// distance to the body grows fastest at its deepest vertex, until the part keeps the clearance (or the distance it
// had with all sliders at 0, when that's less). deltas are the rigid deltas of the slider.
void KeepPartsOutside(const std::vector<Vector3>& verts,
					  const std::vector<int>& parts,
					  const std::vector<float>& influence,
					  const std::vector<Vector3>& restBody,
					  const std::vector<Vector3>& sliderBody,
					  const std::vector<Triangle>& bodyTris,
					  float clearance,
					  std::vector<Vector3>& deltas) {
	int partCount = 0;
	for (int p : parts)
		partCount = std::max(partCount, p + 1);
	if (partCount == 0 || restBody.empty() || sliderBody.empty() || bodyTris.empty())
		return;

	// Only fully rigid vertices tell where a part is, partly masked ones blend into the cloth
	std::vector<size_t> members;
	for (size_t v = 0; v < verts.size() && v < parts.size() && v < influence.size(); v++)
		if (parts[v] >= 0 && influence[v] >= 0.999f)
			members.push_back(v);
	if (members.empty())
		return;

	constexpr float searchRadius = 5.0f;
	std::vector<Vector3> points(members.size());
	for (size_t i = 0; i < members.size(); i++)
		points[i] = verts[members[i]];
	std::vector<float> restDistances = ClippingFixer::SignedDistancesToBody(restBody, bodyTris, points, searchRadius);

	std::vector<float> goal(partCount, clearance);
	for (size_t i = 0; i < members.size(); i++)
		if (restDistances[i] != FLT_MAX)
			goal[parts[members[i]]] = std::min(goal[parts[members[i]]], restDistances[i]);

	constexpr float probe = 0.05f;
	constexpr float margin = 0.005f;
	std::vector<Vector3> offset(partCount);
	for (int iteration = 0; iteration < 4; iteration++) {
		for (size_t i = 0; i < members.size(); i++)
			points[i] = verts[members[i]] + deltas[members[i]] + offset[parts[members[i]]];
		std::vector<float> distances = ClippingFixer::SignedDistancesToBody(sliderBody, bodyTris, points, searchRadius);

		// How far each part is short of its goal, at its deepest vertex
		std::vector<float> need(partCount, 0.0f);
		std::vector<int> deepest(partCount, -1);
		for (size_t i = 0; i < members.size(); i++) {
			if (distances[i] == FLT_MAX)
				continue;
			const int p = parts[members[i]];
			const float short_ = goal[p] - distances[i];
			if (short_ > need[p] + 1e-5f) {
				need[p] = short_;
				deepest[p] = static_cast<int>(i);
			}
		}

		// Which way is out: how the distance changes around the deepest vertex
		std::vector<Vector3> probes;
		std::vector<int> probeParts;
		for (int p = 0; p < partCount; p++) {
			if (deepest[p] < 0)
				continue;
			const Vector3 at = points[deepest[p]];
			probes.push_back(at);
			probes.push_back(at + Vector3(probe, 0.0f, 0.0f));
			probes.push_back(at + Vector3(0.0f, probe, 0.0f));
			probes.push_back(at + Vector3(0.0f, 0.0f, probe));
			probeParts.push_back(p);
		}
		if (probes.empty())
			break;

		std::vector<float> probeDistances = ClippingFixer::SignedDistancesToBody(sliderBody, bodyTris, probes, searchRadius);
		for (size_t k = 0; k < probeParts.size(); k++) {
			const float* d = &probeDistances[k * 4];
			if (d[0] == FLT_MAX || d[1] == FLT_MAX || d[2] == FLT_MAX || d[3] == FLT_MAX)
				continue;
			Vector3 outward(d[1] - d[0], d[2] - d[0], d[3] - d[0]);
			if (outward.IsZero(true))
				continue;
			outward.Normalize();
			const int p = probeParts[k];
			offset[p] += outward * (need[p] + margin);
		}
	}

	for (size_t v = 0; v < deltas.size() && v < parts.size() && v < influence.size(); v++)
		if (parts[v] >= 0 && influence[v] > 0.0f)
			deltas[v] += offset[parts[v]] * influence[v];
}

// Masks the connected parts of a shape that are weighted at least 0.99 to one of the bones on every vertex, so
// a weight copy leaves them as they are. Parts that are masked already in part are left alone.
void MaskRigidParts(OutfitProject& project,
					NiShape* shape,
					const std::vector<std::string>& bones,
					std::unordered_map<uint16_t, float>& mask,
					std::vector<std::pair<size_t, std::string>>& outParts) {
	constexpr float rigidWeight = 0.99f;

	std::vector<Vector3> verts;
	project.GetWorkNif()->GetVertsForShape(shape, verts);
	std::vector<Triangle> tris;
	shape->GetTriangles(tris);
	int partCount = 0;
	const std::vector<int> parts = MeshAnalysis::ConnectedParts(verts, tris, 0.001f, nullptr, &partCount);
	if (partCount == 0)
		return;

	// The bone each part is on, -1 while none is found yet and -2 when it isn't rigid
	std::vector<int> partBone(partCount, -1);
	std::vector<size_t> partSize(partCount, 0);
	std::vector<bool> partMasked(partCount, false);
	std::vector<const std::unordered_map<uint16_t, float>*> weights;
	for (auto& bone : bones)
		weights.push_back(project.GetWorkAnim()->GetWeightsPtr(shape->name.get(), bone));

	for (size_t v = 0; v < verts.size() && v < parts.size(); v++) {
		const int p = parts[v];
		if (p < 0)
			continue;
		partSize[p]++;
		auto m = mask.find(static_cast<uint16_t>(v));
		if (m != mask.end() && m->second > 0.0f)
			partMasked[p] = true;
		if (partBone[p] == -2)
			continue;

		int on = -2;
		for (size_t b = 0; b < weights.size(); b++) {
			if (!weights[b])
				continue;
			auto w = weights[b]->find(static_cast<uint16_t>(v));
			if (w != weights[b]->end() && w->second >= rigidWeight) {
				on = static_cast<int>(b);
				break;
			}
		}
		partBone[p] = partBone[p] == -1 || partBone[p] == on ? on : -2;
	}

	for (int p = 0; p < partCount; p++) {
		if (partBone[p] < 0 || partMasked[p])
			continue;
		for (size_t v = 0; v < parts.size(); v++)
			if (parts[v] == p)
				mask[static_cast<uint16_t>(v)] = 1.0f;
		outParts.emplace_back(partSize[p], bones[partBone[p]]);
	}
}
} // namespace

RefreshFlags ProjectOperations::ApplyShapeEdits(UndoStateProject& usp, bool bIsUndo) {
	RefreshFlags refresh = RefreshFlags::PendingChanges;

	if (!usp.sliderName.empty()) {
		float sliderscale = 1 / usp.sliderscale;
		for (auto& uss : usp.usss) {
			// Rest-space slider edits belong to the project even when no viewport mesh exists.
			auto shape = project.GetWorkNif()->FindBlockByName<NiShape>(uss.shapeName);
			if (!shape)
				continue;

			if (!uss.restDiffs.empty()) {
				// Pose-independent undo/redo: use stored rest-space NIF diffs
				std::unordered_map<uint16_t, Vector3> morphDiff;
				for (auto& rd : uss.restDiffs) {
					Vector3 nifDiff = rd.second;
					if (bIsUndo)
						nifDiff *= -1.0f;
					morphDiff[static_cast<uint16_t>(rd.first)] = Mesh::TransformDiffNifToMesh(nifDiff);
				}
				project.UpdateMorphResult(shape, usp.sliderName, morphDiff);
			}
			else {
				std::unordered_map<uint16_t, Vector3> strokeDiff;

				for (auto& ps : uss.pointStartState) {
					auto pe = uss.pointEndState.find(ps.first);
					if (pe == uss.pointEndState.end())
						continue;
					if (bIsUndo)
						strokeDiff[ps.first] = (ps.second - pe->second) * sliderscale;
					else
						strokeDiff[ps.first] = (pe->second - ps.second) * sliderscale;
				}

				if (project.bPose)
					project.UndoPoseDiffs(shape, strokeDiff);

				// Store rest-space NIF diffs for future undo/redo
				for (auto& sd : strokeDiff)
					uss.restDiffs[sd.first] = Mesh::TransformDiffMeshToNif(sd.second);

				project.UpdateMorphResult(shape, usp.sliderName, strokeDiff);
			}
		}

		refresh |= RefreshFlags::SliderData;
	}
	else {
		if (usp.undoType == UndoType::Weight) {
			for (auto& uss : usp.usss) {
				// Headless automation has no viewport mesh, but still applies weight edits.
				if (!project.GetWorkNif()->FindBlockByName<NiShape>(uss.shapeName))
					continue;

				for (auto& bw : uss.boneWeights) {
					if (bw.weights.empty())
						continue;
					project.GetWorkAnim()->AddShapeBone(uss.shapeName, bw.boneName, bw.skinToBone);
					auto weights = project.GetWorkAnim()->GetWeightsPtr(uss.shapeName, bw.boneName);
					if (!weights)
						continue;
					for (auto& p : bw.weights) {
						float val = bIsUndo ? p.second.startVal : p.second.endVal;
						if (val == 0.0f)
							weights->erase(p.first);
						else
							(*weights)[p.first] = val;
					}

					// A bone the edit brought to the shape goes again with it, or when the edit left it without weights
					if (bw.addedBone && weights->empty())
						project.GetWorkAnim()->RemoveShapeBone(uss.shapeName, bw.boneName);
				}
				// Weights change the posed positions
				if (project.bPose)
					project.GetHost().UpdateShapeMesh(uss.shapeName);
			}
		}
		else if (usp.undoType == UndoType::Color) {
			for (auto& uss : usp.usss) {
				Mesh* m = GetMesh(uss.shapeName);
				if (!m)
					continue;

				auto colorPtr = project.GetWorkNif()->GetColorsForShape(m->shapeName);
				if (!colorPtr || colorPtr->empty())
					continue;

				std::vector<Color4> vcolors = (*colorPtr);

				if (bIsUndo) {
					for (auto& p : uss.pointStartState) {
						vcolors[p.first].r = p.second.x;
						vcolors[p.first].g = p.second.y;
						vcolors[p.first].b = p.second.z;
					}
				}
				else {
					for (auto& p : uss.pointEndState) {
						vcolors[p.first].r = p.second.x;
						vcolors[p.first].g = p.second.y;
						vcolors[p.first].b = p.second.z;
					}
				}

				project.GetWorkNif()->SetColorsForShape(m->shapeName, vcolors);
			}
		}
		else if (usp.undoType == UndoType::Alpha) {
			for (auto& uss : usp.usss) {
				Mesh* m = GetMesh(uss.shapeName);
				if (!m)
					continue;

				auto colorPtr = project.GetWorkNif()->GetColorsForShape(m->shapeName);
				if (!colorPtr || colorPtr->empty())
					continue;

				std::vector<Color4> vcolors = (*colorPtr);

				if (bIsUndo) {
					for (auto& p : uss.pointStartState)
						vcolors[p.first].a = p.second.x;
				}
				else {
					for (auto& p : uss.pointEndState)
						vcolors[p.first].a = p.second.x;
				}

				project.GetWorkNif()->SetColorsForShape(m->shapeName, vcolors);
			}
		}
	}

	return refresh;
}

void ProjectOperations::GetNormalizeBones(std::vector<std::string>* normBones, std::vector<std::string>* notNormBones) {
	std::vector<std::string> activeBones;
	project.GetActiveBones(activeBones);

	for (auto& boneName : activeBones) {
		if (editor.lastNormalizeBones.find(boneName) != editor.lastNormalizeBones.end()) {
			if (normBones)
				normBones->push_back(boneName);
		}
		else {
			if (notNormBones)
				notNormBones->push_back(boneName);
		}
	}
}

static MatTransform ConformTransform(OutfitProject& project, NiShape* shape) {
    auto transform = project.GetWorkAnim()->GetTransformShapeToGlobal(shape);
    return ShapeToGlobalForConform(transform, shape->IsSkinned(), project.GetWorkNif()->GetHeader().GetVersion().IsSF());
}

bool ProjectOperations::GetTransferGeometry(NiShape* shape, std::vector<Vector3>& points, MatTransform& toGlobal) {
	points.clear();
	auto* nif = project.GetWorkNif();
	if (!shape || !nif->GetVertsForShape(shape, points) || points.empty() || points.size() != shape->GetNumVertices()) {
		points.clear();
		return false;
	}
	toGlobal = ConformTransform(project, shape);
	for (auto& point : points)
		point = toGlobal.ApplyTransform(point);
	return true;
}

OpResult ProjectOperations::ValidateTransferWrites(const std::vector<SliderTransferBatch>& plan, const std::vector<SliderTransferTarget>& targets) {
	// Automorph indexes both the alias and the stored data by string. Different
	// pairs such as Ring + 2Size and Ring2 + Size can resolve to the same key.
	// Recheck target ownership on Apply and replay too. An imported shape
	// can begin sharing the same morph target after the transfer was made.
	auto targetName = [&](NiShape* shape) {
		const auto& name = shape->name.get();
		auto target = project.activeSet.ShapeToTarget(name);
		return target.empty() ? name : target;
	};
	std::map<std::string, size_t> usage;
	for (auto* shape : project.GetWorkNif()->GetShapes())
		++usage[targetName(shape)];

	using Owner = std::pair<std::string, std::string>;
	std::map<std::string, Owner> aliases, storage;
	for (const auto& batch : plan) {
		size_t index;
		if (!project.SliderIndexFromName(batch.name, index) || project.SliderUV(index) || project.SliderZap(index) || project.SliderClamp(index) || project.SliderToggle(index))
			return OpResult::Fail("Invalid position slider: " + batch.name);
		for (const auto& match : batch.targets) {
			if (match.index >= targets.size())
				return OpResult::Fail("Invalid transfer target.");
			auto* shape = targets[match.index].shape;
			if (!shape || project.IsBaseShape(shape))
				return OpResult::Fail("Invalid transfer shape.");
			const auto target = targetName(shape);
			if (usage[target] != 1)
				return OpResult::Fail("Transfer requires a unique morph target: " + target);
			const Owner owner{target, batch.name};
			const auto alias = target + batch.name;
			auto key = project.activeSet[index].TargetDataName(target);
			if (key.empty())
				key = alias;
			if (aliases.emplace(alias, owner).first->second != owner || storage.emplace(key, owner).first->second != owner
				|| project.morpher.ResultDataName(target, batch.name) != key || !project.morpher.CanWriteResult(key, target))
				return OpResult::Fail("Conflicting slider data name: " + key);
		}
	}
	for (size_t i = 0; i < project.SliderCount(); ++i) {
		const auto& slider = project.activeSet[i];
		for (const auto& file : slider.dataFiles) {
			const Owner owner{file.targetName, slider.name};
			auto alias = aliases.find(file.targetName + slider.name);
			auto key = storage.find(file.dataName);
			if ((alias != aliases.end() && alias->second != owner) || (key != storage.end() && key->second != owner))
				return OpResult::Fail("Transfer would conflict with existing slider data: " + file.dataName);
		}
	}
	return {};
}

bool ProjectOperations::CalculateSliderTransfer(const SliderTransferBatch& batch,
												const SliderTransferTarget& target,
												bool replace,
												SliderTransferBatch::Match& match,
												std::unordered_map<uint16_t, Vector3>* changes) {
	if (!target.shape || (!replace && project.SliderDataIsExternal(batch.name, target.shape)))
		return false;
	std::vector<Vector3> previous;
	if (!GetSliderDeltas(target.shape, batch.name, previous).ok)
		return false;
	return MeshAnalysis::TransferChanges(target.points, target.groups, batch.motions, target.toLocal, previous, replace, match.rms, match.clearedGroups, changes);
}

OpResult ProjectOperations::ApplySliderTransfer(const SliderTransferBatch& batch, const std::vector<SliderTransferTarget>& targets, bool replace, UndoStateProject& usp) {
	OpResult result;
	// Targets written before a failure stay written and in the undo step, so the refresh is kept.
	auto fail = [&result](const std::string& message) {
		OpResult failed = OpResult::Fail(message);
		failed.refresh = result.refresh;
		return failed;
	};

	for (const auto& match : batch.targets) {
		if (match.index >= targets.size() || !targets[match.index].shape)
			return fail("Invalid transfer target.");

		// Recalculate: the morph may have changed since the analysis.
		const auto& target = targets[match.index];
		const std::string shapeName = target.shape->name.get();
		SliderTransferBatch::Match current{match.index, 0, {}};
		std::unordered_map<uint16_t, Vector3> changes;
		if (!CalculateSliderTransfer(batch, target, replace, current, &changes) || current.clearedGroups != match.clearedGroups)
			return fail("The morph of '" + batch.name + "' on '" + shapeName + "' changed since the analysis.");

		if (project.SliderDataIsExternal(batch.name, target.shape) && project.EnsureSliderDataLocal(batch.name, target.shape).empty())
			return fail("Could not make the linked data of '" + batch.name + "' on '" + shapeName + "' local.");

		OpResult changed = ChangeSliderDeltas(target.shape, batch.name, changes, usp);
		if (!changed.ok)
			return fail(changed.error);
		result.refresh |= changed.refresh;
	}
	return result;
}

TransferStatus ProjectOperations::PlanSliderTransfer(NiShape* source,
													 MeshAnalysis::TransferSource& geometry,
													 const MatTransform& toGlobal,
													 MeshAnalysis::TransferMode mode,
													 const std::vector<SliderTransferTarget>& targets,
													 bool replace,
													 SliderTransferBatch& batch) {
	batch.targets.clear();
	batch.motions.clear();
	batch.needsReview = false;
	std::vector<Vector3> delta;
	if (!GetSliderDeltas(source, batch.name, delta).ok)
		return TransferStatus::ReadError;
	for (auto& d : delta)
		d = toGlobal.ApplyTransformToDiff(d);
	if (std::all_of(delta.begin(), delta.end(), [](const Vector3& d) { return d.IsZero(true); }))
		return TransferStatus::Stationary;
	if (!geometry.Fit(delta, mode, batch.motions))
		return TransferStatus::FitError;
	batch.needsReview = std::any_of(batch.motions.begin(), batch.motions.end(), [](const MeshAnalysis::RigidMotion& m) { return m.fit.NeedsReview(); });
	for (size_t j = 0; j < targets.size(); ++j) {
		SliderTransferBatch::Match match{j, 0, {}};
		if (CalculateSliderTransfer(batch, targets[j], replace, match))
			batch.targets.push_back(std::move(match));
	}
	return TransferStatus::Ready;
}

OpResult ProjectOperations::ChangeSliderDeltas(NiShape* shape, const std::string& sliderName, const std::unordered_map<uint16_t, Vector3>& changes, UndoStateProject& usp) {
	if (!shape)
		return OpResult::Fail("Shape doesn't exist.");
	if (project.IsBaseShape(shape))
		return OpResult::Fail("The morphs of the reference shape aren't changed this way.");
	if (!project.ValidSlider(sliderName))
		return OpResult::Fail("Slider '" + sliderName + "' doesn't exist.");
	if (!usp.sliderName.empty() && usp.sliderName != sliderName)
		return OpResult::Fail("Changes of different sliders can't be one undo step.");

	OpResult result;
	if (changes.empty())
		return result;

	const uint16_t vertexCount = shape->GetNumVertices();
	TargetDataDiffs updates;
	UndoStateShape uss;
	uss.shapeName = shape->name.get();
	for (auto& change : changes) {
		if (change.first >= vertexCount)
			return OpResult::Fail("Vertex " + std::to_string(change.first) + " doesn't exist.");
		if (change.second.IsZero(true))
			continue;

		// Rest-space diffs, which undo applies the same way whatever the slider value and pose
		uss.restDiffs[change.first] = change.second;
		updates[change.first] = Mesh::TransformDiffNifToMesh(change.second);
	}

	if (updates.empty())
		return result;

	project.UpdateMorphResult(shape, sliderName, updates);

	usp.undoType = UndoType::VertexPosition;
	usp.sliderName = sliderName;
	usp.sliderscale = 1.0f;
	usp.usss.push_back(std::move(uss));

	result.refresh = RefreshFlags::PendingChanges | RefreshFlags::SliderData | RefreshFlags::Meshes;
	return result;
}

OpResult ProjectOperations::RigidifySlider(const std::vector<NiShape*>& shapes, const std::string& sliderName, const RigidifyOptions& options, UndoStateProject& usp, size_t* outParts) {
	size_t sliderIndex = 0;
	if (!project.SliderIndexFromName(sliderName, sliderIndex))
		return OpResult::Fail("Slider '" + sliderName + "' doesn't exist.");
	if (project.SliderZap(sliderIndex) || project.SliderUV(sliderIndex))
		return OpResult::Fail("Slider '" + sliderName + "' is a zap or UV slider, it has no morph to rigidify.");

	// The reference with all sliders at 0 and with only this slider, to keep the parts outside it
	NiShape* refShape = project.GetBaseShape();
	const bool keepOutside = options.clearance >= 0.0f && refShape;
	std::vector<Vector3> restBody, sliderBody;
	std::vector<Triangle> bodyTris;
	if (keepOutside) {
		std::vector<float> savedValues;
		for (size_t i = 0; i < project.SliderCount(); i++) {
			savedValues.push_back(project.SliderValue(i));
			project.SliderValue(i) = 0.0f;
		}
		project.GetMorphedVerts(refShape, restBody);
		project.SliderValue(sliderIndex) = 1.0f;
		project.GetMorphedVerts(refShape, sliderBody);
		for (size_t i = 0; i < savedValues.size(); i++)
			project.SliderValue(i) = savedValues[i];
		refShape->GetTriangles(bodyTris);
	}

	OpResult result;
	size_t partCount = 0;
	for (NiShape* shape : shapes) {
		if (!shape)
			continue;
		if (project.IsBaseShape(shape))
			return OpResult::Fail("The reference shape isn't rigidified.");

		std::vector<Vector3> deltas;
		OpResult got = GetSliderDeltas(shape, sliderName, deltas);
		if (!got.ok)
			return got;

		std::vector<Vector3> verts;
		project.GetWorkNif()->GetVertsForShape(shape, verts);
		std::vector<Triangle> tris;
		shape->GetTriangles(tris);
		if (verts.size() != deltas.size())
			continue;

		// Masked vertices keep their deltas, partly masked ones blend
		std::vector<float> influence = MaskOps::FixWeights(GetMesh(shape->name.get()));
		if (influence.size() != verts.size())
			influence.assign(verts.size(), 1.0f);

		std::vector<bool> include(verts.size());
		for (size_t v = 0; v < verts.size(); v++)
			include[v] = influence[v] > 0.0f;

		std::vector<int> parts(verts.size(), -1);
		if (options.perPart) {
			int count = 0;
			parts = MeshAnalysis::ConnectedParts(verts, tris, options.weldDistance, &include, &count);

			if (options.maxPartVertices > 0 || options.maxPartLength > 0.0f) {
				std::vector<int> sizes(count, 0);
				std::vector<Vector3> lows(count, Vector3(FLT_MAX, FLT_MAX, FLT_MAX)), highs(count, Vector3(-FLT_MAX, -FLT_MAX, -FLT_MAX));
				for (size_t v = 0; v < verts.size(); v++) {
					int p = parts[v];
					if (p < 0)
						continue;
					sizes[p]++;
					lows[p] = Vector3(std::min(lows[p].x, verts[v].x), std::min(lows[p].y, verts[v].y), std::min(lows[p].z, verts[v].z));
					highs[p] = Vector3(std::max(highs[p].x, verts[v].x), std::max(highs[p].y, verts[v].y), std::max(highs[p].z, verts[v].z));
				}

				std::vector<bool> bending(count, false);
				for (int p = 0; p < count; p++) {
					Vector3 extent = highs[p] - lows[p];
					float length = std::max({extent.x, extent.y, extent.z});
					bending[p] = (options.maxPartVertices > 0 && sizes[p] > options.maxPartVertices) || (options.maxPartLength > 0.0f && length > options.maxPartLength);
					if (bending[p] && options.outBendingParts)
						(*options.outBendingParts)++;
				}
				for (auto& p : parts)
					if (p >= 0 && bending[p])
						p = -1;
				count -= static_cast<int>(std::count(bending.begin(), bending.end(), true));
			}
			partCount += count;
		}
		else {
			bool any = false;
			for (size_t v = 0; v < verts.size(); v++) {
				if (include[v]) {
					parts[v] = 0;
					any = true;
				}
			}
			partCount += any ? 1 : 0;
		}

		std::vector<Vector3> rigid = MeshAnalysis::RigidifyDeltas(verts, deltas, parts, influence, options.allowScale);
		if (keepOutside)
			KeepPartsOutside(verts, parts, influence, restBody, sliderBody, bodyTris, options.clearance, rigid);

		std::unordered_map<uint16_t, Vector3> changes;
		for (size_t v = 0; v < verts.size(); v++) {
			Vector3 change = rigid[v] - deltas[v];
			if (!change.IsZero(true))
				changes[static_cast<uint16_t>(v)] = change;
		}

		OpResult changed = ChangeSliderDeltas(shape, sliderName, changes, usp);
		result.refresh |= changed.refresh;
		if (!changed.ok) {
			changed.refresh = result.refresh;
			return changed;
		}
	}

	if (outParts)
		*outParts = partCount;
	return result;
}

OpResult ProjectOperations::PrepareAdaptiveRefine(const std::vector<NiShape*>& shapes,
												  const AdaptiveRefineOptions& options,
												  UndoStateProject& usp,
												  std::vector<AdaptiveRefineShape>* outShapes) {
	NifFile* nif = project.GetWorkNif();
	if (!nif)
		return OpResult::Fail("No project is loaded.");

	const bool needsBody = options.select.clipping || options.select.bodyDetail > 0.0f;
	NiShape* bodyShape = options.body ? options.body : project.GetBaseShape();
	if (needsBody && !bodyShape)
		return OpResult::Fail("No reference shape is loaded to measure clipping against.");

	std::vector<Vector3> bodyVerts;
	std::vector<Triangle> bodyTris;
	if (needsBody) {
		project.GetLiveVerts(bodyShape, bodyVerts);
		if (options.bodyTriangles.empty())
			bodyShape->GetTriangles(bodyTris);
		else
			bodyTris = options.bodyTriangles;
	}
	MeshRefine::BodySurface body;
	if (needsBody) {
		body.verts = &bodyVerts;
		body.tris = &bodyTris;
	}

	constexpr size_t maxVerts = std::numeric_limits<uint16_t>::max();
	size_t maxTris = nif->GetTriangleLimit();

	auto edgeKey = [](int a, int b) {
		if (a > b)
			std::swap(a, b);
		return (static_cast<uint32_t>(a) << 16) | static_cast<uint32_t>(b);
	};

	usp.undoType = UndoType::Mesh;
	OpResult result;
	for (NiShape* shape : shapes) {
		if (!shape)
			continue;

		const std::string name = shape->name.get();
		if (needsBody && shape == bodyShape)
			return OpResult::Fail("'" + name + "' can't be measured against itself.");

		Mesh* m = GetMesh(name);
		if (!m)
			return OpResult::Fail("The shape '" + name + "' has no mesh.");
		if (!m->bGotWeldVerts)
			m->CalcWeldVerts();

		std::vector<Vector3> verts;
		project.GetLiveVerts(shape, verts);
		if (static_cast<int>(verts.size()) != m->nVerts)
			return OpResult::Fail("The shape '" + name + "' doesn't match its mesh.");

		std::vector<Triangle> tris;
		shape->GetTriangles(tris);

		std::vector<int> weldIndex(verts.size());
		std::vector<bool> include(verts.size(), true);
		for (size_t v = 0; v < verts.size(); v++) {
			weldIndex[v] = Mesh::LeastWeldedVertexIndex(m->weldVerts, static_cast<int>(v));
			include[v] = !m->mask || m->mask[v] < 1.0f;
		}

		std::vector<bool> excluded;
		auto ex = options.excluded.find(name);
		if (ex != options.excluded.end() && ex->second.size() == verts.size())
			excluded = ex->second;

		AdaptiveRefineShape info;
		info.shapeName = name;
		info.selection = MeshRefine::SelectEdges(verts, tris, weldIndex, include, excluded, body, options.select);

		std::unordered_set<uint32_t> split;
		for (auto& edge : info.selection.edges)
			split.insert(edgeKey(edge.p1, edge.p2));
		auto splitEdge = [&](const Edge& e) { return split.count(edgeKey(weldIndex[e.p1], weldIndex[e.p2])) > 0; };

		// Every copy of the chosen edges, from the triangles that have them
		std::vector<bool> pincs(verts.size(), false);
		std::set<std::pair<uint16_t, uint16_t>> copies;
		for (auto& tri : tris) {
			for (int i = 0; i < 3; i++) {
				Edge e = tri.GetEdge(i);
				if (e.p1 >= verts.size() || e.p2 >= verts.size() || !splitEdge(e))
					continue;
				pincs[e.p1] = true;
				pincs[e.p2] = true;
				copies.emplace(std::min(e.p1, e.p2), std::max(e.p1, e.p2));
			}
		}
		for (auto& c : copies)
			info.edges.emplace_back(c.first, c.second);

		if (!split.empty()) {
			UndoStateShape uss;
			uss.shapeName = name;
			std::vector<Edge> badEdges;
			if (!project.PrepareRefineMesh(shape, uss, pincs, m->weldVerts, options.noCurveOffset, &badEdges, splitEdge))
				return OpResult::Fail("'" + name + "' has " + std::to_string(std::max<size_t>(badEdges.size(), 1))
									  + " edges with triangles of the same orientation on both sides. Fix the orientations before refining.");

			info.newVertices = uss.addVerts.size();
			info.newTriangles = uss.addTris.size() - uss.delTris.size();
			if (shape->GetNumVertices() + info.newVertices > maxVerts || shape->GetNumTriangles() + info.newTriangles > maxTris)
				return OpResult::Fail("Refining '" + name + "' would go over the vertex or triangle limit of the NIF. Limit the edges or refine a smaller area.");

			usp.usss.push_back(std::move(uss));
		}

		if (outShapes)
			outShapes->push_back(std::move(info));
	}

	if (!usp.usss.empty())
		result.refresh = RefreshFlags::PendingChanges | RefreshFlags::Meshes;
	return result;
}

// Makes the weights of each vertex a weight copy changed add up to 1, in the copy's undo state. The copy's own
// normalizer only lowers weights that add up to more, so vertices it left short are scaled up here by the same
// normalizer with every copied bone open to it. Bones outside the copy stay locked, like masked vertices.
static void NormalizeCopiedWeights(AnimInfo& workAnim, const std::string& shapeName, const std::vector<std::string>& boneList, const std::unordered_map<uint16_t, float>& mask, UndoStateShape& uss) {
	std::vector<std::string> lockedBones;
	for (auto& bone : workAnim.shapeBones[shapeName])
		if (std::find(boneList.begin(), boneList.end(), bone) == boneList.end())
			lockedBones.push_back(bone);

	std::set<uint16_t> changed;
	for (auto& bw : uss.boneWeights)
		for (auto& w : bw.weights)
			changed.insert(w.first);

	BoneWeightAutoNormalizer nzer;
	nzer.SetUp(&uss, &workAnim, shapeName, boneList, lockedBones, 0, false);
	for (uint16_t v : changed) {
		auto masked = mask.find(v);
		if (masked != mask.end() && masked->second > 0.0f)
			continue;
		nzer.GrabOneVertexStartingWeights(v);
		nzer.AdjustWeights(v);
	}
}

OpResult ProjectOperations::CopyBoneWeights(const std::vector<NiShape*>& shapes,
											const BoneWeightCopyOptions& options,
											UndoStateProject& usp,
											std::map<std::string, BoneWeightCopyReport>* outReport) {
	NiShape* baseShape = project.GetBaseShape();
	if (!baseShape)
		return OpResult::Fail("No reference shape is loaded.");

	IProjectHost& host = project.GetHost();
	AnimInfo& workAnim = *project.GetWorkAnim();
	usp.undoType = UndoType::Weight;

	std::vector<std::string> baseBones;
	if (!options.selectedBones.empty())
		baseBones = options.selectedBones;
	else
		baseBones = workAnim.shapeBones[baseShape->name.get()];

	std::sort(baseBones.begin(), baseBones.end());

	int nCopyBones = static_cast<int>(baseBones.size());
	std::vector<std::string> lockedBones;
	bool bSpreadWeight = false;

	// When copying a subset of bones, compute normalization info
	if (!options.selectedBones.empty()) {
		std::unordered_set<std::string> selBones{baseBones.begin(), baseBones.end()};
		std::vector<std::string> normBones, notNormBones;
		GetNormalizeBones(&normBones, &notNormBones);

		for (auto& bone : normBones)
			if (!selBones.count(bone))
				baseBones.push_back(bone);

		bSpreadWeight = static_cast<int>(baseBones.size()) > nCopyBones;

		if (bSpreadWeight) {
			for (auto& bone : notNormBones)
				if (!selBones.count(bone))
					lockedBones.push_back(bone);
		}
		else {
			for (auto& bone : notNormBones)
				if (!selBones.count(bone))
					baseBones.push_back(bone);
		}
	}

	OpResult result;
	const int inc = shapes.empty() ? 0 : 100 / static_cast<int>(shapes.size()) - 1;

	for (size_t i = 0; i < shapes.size(); i++) {
		NiShape* shape = shapes[i];
		if (project.IsBaseShape(shape)) {
			wxLogWarning("Shape '%s' is the reference shape, its weights are not copied.", shape->name.get());
			continue;
		}

		const std::string shapeName = shape->name.get();
		const std::vector<std::string> bonesBefore = workAnim.shapeBones[shapeName];
		auto hadBone = [&bonesBefore](const std::string& bone) { return std::find(bonesBefore.begin(), bonesBefore.end(), bone) != bonesBefore.end(); };
		BoneWeightCopyReport report;

		// The bones copied to this shape, without those it may not get
		std::vector<std::string> copied(baseBones.begin(), baseBones.begin() + nCopyBones);
		if (options.mayAddBone) {
			auto blocked = std::remove_if(copied.begin(), copied.end(), [&](const std::string& bone) { return !hadBone(bone) && !options.mayAddBone(shapeName, bone); });
			report.notAdded.assign(blocked, copied.end());
			copied.erase(blocked, copied.end());
		}
		if (copied.empty()) {
			wxLogWarning("No bones are left to copy to '%s'.", shapeName);
			if (outReport)
				(*outReport)[shapeName] = std::move(report);
			continue;
		}

		wxLogMessage("Copying bone weights to '%s'...", shapeName);
		host.StartSubProgress(static_cast<int>(i) * inc, static_cast<int>(i) * inc + inc);

		if (options.copySkinTransform) {
			MatTransform globalToBaseShape = workAnim.GetTransformGlobalToShape(baseShape);
			MatTransform globalToShape = workAnim.GetTransformGlobalToShape(shape);

			if (options.transformGeometry && !globalToBaseShape.IsNearlyEqualTo(globalToShape)) {
				MatTransform shapeToBaseShape = globalToBaseShape.ComposeTransforms(globalToShape.InverseTransform());
				project.ApplyTransformToShapeGeometry(shape, shapeToBaseShape);
			}

			workAnim.SetTransformGlobalToShape(shape, globalToBaseShape);
			result.refresh |= RefreshFlags::ShapeList;
		}

		usp.usss.resize(usp.usss.size() + 1);
		usp.usss.back().shapeName = shapeName;

		std::unordered_map<uint16_t, float> mask;
		if (Mesh* m = GetMesh(shapeName))
			mask = MaskOps::GetMasked(*m);

		if (options.keepRigidParts)
			MaskRigidParts(project, shape, copied, mask, report.rigidParts);

		std::vector<std::string> mergedBones = copied;
		std::vector<std::string> shapeLockedBones = lockedBones;
		bool shapeSpreadWeight = bSpreadWeight;

		if (options.keepOtherBones) {
			// Bones of the shape that the reference doesn't have keep their weights. Reference bones left out of the
			// copy (excluded ones) are normalized with the copied bones as before.
			const std::vector<std::string>& referenceBones = workAnim.shapeBones[baseShape->name.get()];
			shapeLockedBones.clear();
			shapeSpreadWeight = false;
			for (auto& bone : bonesBefore) {
				if (std::find(copied.begin(), copied.end(), bone) != copied.end())
					continue;
				if (std::find(referenceBones.begin(), referenceBones.end(), bone) != referenceBones.end()) {
					mergedBones.push_back(bone);
					continue;
				}
				shapeLockedBones.push_back(bone);
				auto weights = workAnim.GetWeightsPtr(shapeName, bone);
				if (weights && !weights->empty())
					report.keptBones.push_back(bone);
			}
		}
		else {
			mergedBones.insert(mergedBones.end(), baseBones.begin() + nCopyBones, baseBones.end());

			// For full copy, also add shape-specific bones not already in baseBones
			if (options.selectedBones.empty()) {
				for (auto& b : bonesBefore)
					if (!std::binary_search(baseBones.begin(), baseBones.end(), b))
						mergedBones.push_back(b);
			}
		}

		project.CopyBoneWeights(shape,
								options.proximityRadius,
								options.maxResults,
								mask,
								mergedBones,
								static_cast<int>(copied.size()),
								shapeLockedBones,
								usp.usss.back(),
								shapeSpreadWeight);
		if (options.normalize)
			NormalizeCopiedWeights(workAnim, shapeName, mergedBones, mask, usp.usss.back());
		if (outReport)
			(*outReport)[shapeName] = std::move(report);
		for (auto& bw : usp.usss.back().boneWeights)
			bw.addedBone = std::find(bonesBefore.begin(), bonesBefore.end(), bw.boneName) == bonesBefore.end();
		host.EndProgress();
	}

	if (!usp.usss.empty())
		result.refresh |= ApplyShapeEdits(usp, false);

	project.morpher.ClearProximityCache();
	workAnim.CleanupBones();
	result.refresh |= RefreshFlags::Anim;
	return result;
}

OpResult ProjectOperations::NormalizeWeights(const std::vector<NiShape*>& shapes, UndoStateProject& usp, size_t* outChangedVertices) {
	AnimInfo& workAnim = *project.GetWorkAnim();
	usp.undoType = UndoType::Weight;

	OpResult result;
	size_t changedVertices = 0;
	for (NiShape* shape : shapes) {
		const std::string shapeName = shape->name.get();
		auto shapeBones = workAnim.shapeBones.find(shapeName);
		if (shapeBones == workAnim.shapeBones.end() || shapeBones->second.empty())
			continue;

		const size_t limit = project.GetBonesPerVertexLimit(shape);
		std::vector<float> influence = MaskOps::FixWeights(GetMesh(shapeName));

		// The weights of each vertex, by bone index
		std::vector<std::vector<std::pair<float, size_t>>> vertexWeights(shape->GetNumVertices());
		const std::vector<std::string>& bones = shapeBones->second;
		for (size_t bi = 0; bi < bones.size(); bi++) {
			auto weights = workAnim.GetWeightsPtr(shapeName, bones[bi]);
			if (!weights)
				continue;
			for (auto& w : *weights)
				if (w.first < vertexWeights.size() && w.second > 0.0f)
					vertexWeights[w.first].emplace_back(w.second, bi);
		}

		UndoStateShape uss;
		uss.shapeName = shapeName;
		uss.boneWeights.resize(bones.size());
		for (size_t bi = 0; bi < bones.size(); bi++)
			uss.boneWeights[bi].boneName = bones[bi];

		for (size_t v = 0; v < vertexWeights.size(); v++) {
			auto& weights = vertexWeights[v];
			if (weights.empty() || (v < influence.size() && influence[v] <= 0.0f))
				continue;

			// Keep the largest weights
			std::sort(weights.begin(), weights.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
			float sum = 0.0f;
			for (size_t i = 0; i < weights.size() && i < limit; i++)
				sum += weights[i].first;

			bool changed = false;
			for (size_t i = 0; i < weights.size(); i++) {
				float goal = i < limit ? weights[i].first / sum : 0.0f;
				if (std::fabs(goal - weights[i].first) < 1e-6f)
					continue;

				auto& bw = uss.boneWeights[weights[i].second].weights[static_cast<uint16_t>(v)];
				bw.startVal = weights[i].first;
				bw.endVal = goal;
				changed = true;
			}

			if (changed)
				changedVertices++;
		}

		uss.boneWeights.erase(std::remove_if(uss.boneWeights.begin(), uss.boneWeights.end(), [](const UndoStateBoneWeights& bw) { return bw.weights.empty(); }),
							  uss.boneWeights.end());
		if (!uss.boneWeights.empty())
			usp.usss.push_back(std::move(uss));
	}

	if (!usp.usss.empty()) {
		result.refresh |= ApplyShapeEdits(usp, false);
		result.refresh |= RefreshFlags::WeightDisplay;
	}

	if (outChangedVertices)
		*outChangedVertices = changedVertices;
	return result;
}

RefreshFlags ProjectOperations::ZeroSliders() {
	if (project.AllSlidersZero())
		return RefreshFlags::None;

	for (size_t s = 0; s < project.SliderCount(); s++) {
		if (project.SliderClamp(s))
			continue;

		project.SliderValue(s) = 0.0f;
	}

	return RefreshFlags::SliderValues | RefreshFlags::Meshes;
}

std::map<std::string, float> ProjectOperations::GetPresetValues(PresetCollection& presets, const std::string& preset, bool high) {
	std::map<std::string, float> values;
	for (size_t i = 0; i < project.SliderCount(); i++) {
		if (project.SliderClamp(i))
			continue;

		const std::string name = project.GetSliderName(i);
		float value = 0.0f;
		bool found = high ? presets.GetBigPreset(preset, name, value) : presets.GetSmallPreset(preset, name, value);

		if (!found) {
			// Zaps without a value in the preset are cleared so they don't show up as protruding shapes
			if (project.SliderZap(i)) {
				values[name] = 0.0f;
				continue;
			}

			// Sliders without a value in the preset fall back to their default for the chosen weight
			value = project.SliderDefault(i, high) / 100.0f;
		}

		if (project.SliderInvert(i))
			value = 1.0f - value;

		values[name] = value;
	}

	return values;
}

OpResult ProjectOperations::SetSliderValues(const std::map<std::string, float>& values) {
	for (auto& value : values)
		if (!project.ValidSlider(value.first))
			return OpResult::Fail("Slider '" + value.first + "' doesn't exist.");

	for (auto& value : values)
		project.SliderValue(value.first) = value.second;

	OpResult result;
	result.refresh = RefreshFlags::SliderValues | RefreshFlags::Meshes;
	return result;
}

OpResult ProjectOperations::SetSlidersChecked(const std::map<std::string, bool>& checked) {
	for (auto& check : checked) {
		if (!project.ValidSlider(check.first))
			return OpResult::Fail("Slider '" + check.first + "' doesn't exist.");
		if (!check.second && editor.bEditSlider && check.first == editor.activeSlider)
			return OpResult::Fail("Slider '" + check.first + "' is in edit mode, which keeps it checked.");
	}

	for (auto& check : checked)
		project.SliderShow(check.first) = check.second;

	OpResult result;
	result.refresh = RefreshFlags::SliderValues | RefreshFlags::Meshes;
	return result;
}

// Sink the idle patch just below the reference to avoid depth fighting.
static constexpr float SqueezePatchInset = 0.01f;

// The cage limits the reach of contact, including the free skin beside a band.
// Where it cuts several surfaces, let each connected accessory pick the surface
// closest to most of its vertices. Two bracelets in one shape can pick different arms.
static std::vector<float> SqueezeInfluence(const SqueezeLattice& cage,
                                           const std::vector<Vector3>& body, const std::vector<Triangle>& bodyTris,
                                           const std::vector<Vector3>& cover, const std::vector<Triangle>& coverTris,
                                           const MeshDeform::ContactMorphOptions& options, std::vector<bool>* seeds, bool subdivided) {
    std::vector<float> weights(body.size());
    std::vector<bool> inside(body.size());
    for (size_t i = 0; i < body.size(); i++) {
        weights[i] = cage.Influence(body[i]);
        // Midpoint contact is already clipped to the cage. Include its
        // parents for limb selection without extending the actual falloff.
        inside[i] = weights[i] > 0 || (seeds && i < seeds->size() && (*seeds)[i]);
    }
    // ConnectedParts requires whole faces. A narrow cage can contain a
    // single row of new edges, so complete those faces for connectivity only.
    if (subdivided) {
        for (const auto& t : bodyTris)
            if ((weights[t.p1] > 0) + (weights[t.p2] > 0) + (weights[t.p3] > 0) == 2)
                inside[t.p1] = inside[t.p2] = inside[t.p3] = true;
    }
    int count = 0;
    const auto parts = MeshAnalysis::ConnectedParts(body, bodyTris, options.weldDistance, &inside, &count);
    if (count <= 1)
        return weights;

    int pieces = 0;
    const auto accessory = MeshAnalysis::ConnectedParts(cover, coverTris, options.weldDistance, nullptr, &pieces);
    const auto hits = MeshAnalysis::ClosestSurfacePoints(body, bodyTris, cover, std::max(options.contactDistance, options.tentDistance));
    // A single connected outfit can span both legs. Vote independently on each side.
    std::vector<std::map<int, int>> votes(cage.mirrorX ? 2 * pieces : pieces);
    for (size_t i = 0; i < hits.size(); i++) {
        if (hits[i].triangle < 0 || cage.Influence(cover[i]) <= 0)
            continue;
        const bool opposite = cage.mirrorX && cage.normal.dot(cover[i]) < cage.plane;
        auto& piece = votes[accessory[i] + (opposite ? pieces : 0)];
        const auto& t = bodyTris[hits[i].triangle];
        for (auto v : {t.p1, t.p2, t.p3})
            if (parts[v] >= 0)
                ++piece[parts[v]];
    }
    std::vector<bool> keep(count);
    for (const auto& piece : votes) {
        if (!piece.empty()) {
            auto best = std::max_element(piece.begin(), piece.end(), [](const auto& a, const auto& b) { return a.second < b.second; });
            keep[best->first] = true;
        }
    }
    for (size_t i = 0; i < body.size(); i++)
        if (parts[i] < 0 || !keep[parts[i]]) {
            weights[i] = 0;
            if (seeds && !seeds->empty())
                (*seeds)[i] = false;
        }
    return weights;
}

bool SqueezePatch::Overlaps(const std::vector<bool>& covered) const {
    // A narrow strap can move only the new midpoint of a body edge.
    for (size_t i = 0; i < parents.size(); ++i) {
        const auto [a, b] = parents[i];
        if (((a < covered.size() && covered[a]) || (b < covered.size() && covered[b]))
            && ((i < heat.size() && heat[i] != 0) || (i < deltas.size() && !deltas[i].IsZero())))
            return true;
    }
    return false;
}

static std::vector<Vector3> PatchNormals(const std::vector<Vector3>& verts, const std::vector<Triangle>& tris, float normalSign = 0,
                                         const MeshAnalysis::WeldGroups* welds = nullptr) {
    // Give both sides of a split UV seam the same direction for the inset and midpoint correction.
    auto normals = ClippingFixer::OutwardVertexNormals(verts, tris, normalSign);
    const auto groups = welds ? MeshAnalysis::WeldGroups{} : MeshAnalysis::CoincidentGroups(verts, 1e-4f);
    for (const auto& seam : welds ? *welds : groups) {
        Vector3 normal;
        for (int i : seam)
            normal += normals[i];
        normal.Normalize();
        for (int i : seam)
            normals[i] = normal;
    }
    return normals;
}

// Classify outward samples by the nearby fabric, so tilted bands and separate
// accessories need no common center. A cuff has just one exposed rim.
static std::vector<MeshDeform::BulgeSample> SqueezeBulges(const std::vector<Vector3>& body, const std::vector<Vector3>& normals,
                                                         const std::vector<Vector3>& source, const std::vector<Vector3>& cover,
                                                         const std::vector<Triangle>& tris, const Vector3& up,
                                                         const MeshDeform::ContactMorphOptions& options) {
    std::vector<MeshDeform::BulgeSample> bulge(body.size());
    std::vector<Vector3> points;
    std::vector<size_t> indices;
    for (size_t i = 0; i < body.size(); ++i) {
        bulge[i].normal = normals[i];
        if (source[i].dot(normals[i]) <= 0)
            continue;
        if (tris.empty() || options.upperBulge == options.lowerBulge)
            bulge[i].scale = options.upperBulge;
        else {
            points.push_back(body[i]);
            indices.push_back(i);
        }
    }
    const auto hits = MeshAnalysis::ClosestSurfacePoints(cover, tris, points, std::sqrt(FLT_MAX));
    for (size_t j = 0; j < hits.size(); ++j) {
        const auto& h = hits[j];
        if (h.triangle < 0)
            continue;
        const auto& t = tris[h.triangle];
        const auto rim = cover[t.p1] * h.u + cover[t.p2] * h.v + cover[t.p3] * h.w;
        // Blend at a vertical edge where neither side is clearly above the other.
        const float height = up.dot(points[j] - rim);
        const float upper = std::clamp(.5f + 2 * height / std::max(h.distance, 1e-4f), 0.f, 1.f);
        bulge[indices[j]].scale = upper * options.upperBulge + (1 - upper) * options.lowerBulge;
    }
    return bulge;
}

static Edge PatchEdge(uint16_t a, uint16_t b) {
    return a < b ? Edge(a, b) : Edge(b, a);
}

// Crop before splitting so the temporary contact mesh also fits 16-bit indices
// on a dense reference. Leave UV seam copies as separate vertices.
static bool BuildPatchSurface(SqueezePatch& patch, const std::vector<Triangle>& tris, size_t triangleLimit) {
    std::vector<uint16_t> local(patch.keep.size());
    for (size_t i = 0; i < patch.keep.size(); ++i)
        if (patch.keep[i]) {
            local[i] = static_cast<uint16_t>(patch.parents.size());
            patch.parents.emplace_back(i, i);
        }

    std::unordered_map<Edge, uint16_t> mids;
    auto midpoint = [&](uint16_t a, uint16_t b) {
        const auto key = PatchEdge(a, b);
        auto [it, added] = mids.emplace(key, static_cast<uint16_t>(patch.parents.size()));
        if (added)
            patch.parents.push_back(key);
        return it->second;
    };
    for (const auto& t : tris) {
        const auto a = t.p1, b = t.p2, c = t.p3;
        if (!patch.keep[a] || !patch.keep[b] || !patch.keep[c])
            continue;
        const auto ab = midpoint(a, b), bc = midpoint(b, c), ca = midpoint(c, a);
        if (patch.parents.size() > NifFile::GetVertexLimit() || patch.triangles.size() + 4 > triangleLimit)
            return false;
        patch.triangles.emplace_back(local[a], ab, ca);
        patch.triangles.emplace_back(local[b], bc, ab);
        patch.triangles.emplace_back(local[c], ca, bc);
        patch.triangles.emplace_back(ab, bc, ca);
    }
    return !patch.triangles.empty();
}

// Use the coarse field only to find the footprint. Keep a stationary rim
// and, for cuffs, some overlap under the garment on the compressed side.
static bool CropSqueezePatch(SqueezePatch& patch, const std::vector<Vector3>& body, const std::vector<Triangle>& tris,
                             const std::vector<Vector3>& source, const std::vector<bool>& limb,
                             const std::vector<float>& influence, const std::vector<float>& mask,
                             float radius, const MeshAnalysis::WeldGroups& welds, size_t triangleLimit) {
    auto& keep = patch.keep;
    keep.resize(body.size());
    const auto boundary = MeshAnalysis::NearOpenEdges(body, tris, 0, welds);
    const auto motion = MeshDeform::ContactSampler(body, tris, radius).Sample(source, body);
    const auto normals = limb.empty() ? std::vector<Vector3>{} : PatchNormals(body, tris, 0, &welds);
    for (size_t i = 0; i < body.size(); ++i)
        keep[i] = !boundary[i] && (mask.empty() || mask[i] > 0) && (limb.empty() || limb[i])
                  && (keep[i] || ((influence.empty() || influence[i] > 0) && !motion[i].IsZero(true)));
    for (int ring = 0; ring < (limb.empty() ? 1 : 3); ++ring) {
        auto seeds = keep;
        if (ring > 0)
            for (size_t i = 0; i < seeds.size(); ++i)
                seeds[i] = seeds[i] && limb[i] && (ring == 1 || source[i].dot(normals[i]) < 0);
        for (const auto& t : tris) {
            if (std::max({t.p1, t.p2, t.p3}) >= keep.size())
                return false;
            if (seeds[t.p1] || seeds[t.p2] || seeds[t.p3])
                keep[t.p1] = keep[t.p2] = keep[t.p3] = true;
        }
    }
    return BuildPatchSurface(patch, tris, triangleLimit);
}

// Threshold the solved, masked movement before lift or body clearance. Keep
// a ring of whole reference faces so even a midpoint-only groove has a rim.
static std::vector<size_t> TrimSqueezePatch(SqueezePatch& patch, const std::vector<Triangle>& tris,
                                             const std::vector<Vector3>& motion, const std::vector<float>& freedom,
                                             const MeshAnalysis::WeldGroups& welds, float cutoff, bool compensate) {
    std::vector<bool> seeds(patch.keep.size());
    for (size_t i = 0; i < motion.size(); ++i) {
        if ((motion[i] * freedom[i]).length2() < cutoff * cutoff)
            continue;
        const auto [a, b] = patch.parents[i];
        seeds[a] = seeds[b] = true;
    }
    // Lift can extend past the groove. Leave a second ring for it to
    // taper to the fixed border, including across split UV seams.
    std::vector<bool> keep(seeds.size());
    for (int ring = 0; ring < (compensate ? 2 : 1); ++ring) {
        if (ring)
            seeds = keep;
        for (const auto& seam : welds)
            if (std::any_of(seam.begin(), seam.end(), [&](int i) { return seeds[i]; }))
                for (int i : seam)
                    seeds[i] = true;
        for (const auto& t : tris)
            if (patch.keep[t.p1] && patch.keep[t.p2] && patch.keep[t.p3] && (seeds[t.p1] || seeds[t.p2] || seeds[t.p3]))
                keep[t.p1] = keep[t.p2] = keep[t.p3] = true;
    }

    // Each of the four children references all three original corners
    // through its parents. Delete the entire family or keep all four.
    auto retained = [&](uint16_t i) {
        const auto [a, b] = patch.parents[i];
        return keep[a] && keep[b];
    };
    auto& faces = patch.triangles;
    faces.erase(std::remove_if(faces.begin(), faces.end(), [&](const Triangle& t) {
        return !retained(t.p1) || !retained(t.p2) || !retained(t.p3);
    }), faces.end());
    patch.keep.swap(keep);

    // An edge can lose both its faces even when both endpoints survive.
    std::vector<bool> used(motion.size());
    for (const auto& t : faces)
        used[t.p1] = used[t.p2] = used[t.p3] = true;
    std::vector<size_t> removed;
    for (size_t i = 0; i < used.size(); ++i)
        if (!used[i])
            removed.push_back(i);
    return removed;
}

// At a fixed rim a coarse edge has only one movable endpoint to clear
// its squeezed midpoint. Ease the first two half-edges when the required
// inward step is too large for the available edge length.
static void EaseSqueezeRim(const std::vector<Vector3>& points, const std::vector<Triangle>& faces,
                           const MeshAnalysis::WeldGroups& welds, const std::vector<bool>& border,
                           const std::vector<Vector3>& motion, float gap, bool taperLift, std::vector<float>& freedom) {
    std::vector<float> fade(points.size(), 1.f);
    for (size_t i = 0; i < points.size(); ++i)
        if (border[i])
            fade[i] = 0;
    // Two reference rings give four subdivided steps. Fade the combined
    // motion so that both the groove and its lift meet the body smoothly.
    const int steps = taperLift ? 4 : 2;
    for (int pass = 0; pass < steps; ++pass) {
        auto next = fade;
        auto edge = [&](int a, int b) {
            if (fade[a] == fade[b])
                return;
            float change = 1.f / steps;
            if (!taperLift) {
                const float step = gap + std::max(motion[a].length(), motion[b].length());
                change = points[a].DistanceTo(points[b]) / (2 * step);
            }
            next[a] = std::min(next[a], fade[b] + change);
            next[b] = std::min(next[b], fade[a] + change);
        };
        for (const auto& t : faces) {
            edge(t.p1, t.p2);
            edge(t.p2, t.p3);
            edge(t.p3, t.p1);
        }
        for (const auto& seam : welds) {
            float weight = 1;
            for (int i : seam)
                weight = std::min(weight, next[i]);
            for (int i : seam)
                next[i] = weight;
        }
        fade.swap(next);
    }
    for (size_t i = 0; i < freedom.size(); ++i) {
        const float t = fade[i];
        freedom[i] *= taperLift ? t * t * (3 - 2 * t) : t;
    }
}

// The body has no midpoint vertices. An inward curve between two samples
// must clear the whole coarse edge, including when one end is stationary.
static OpResult RecessSqueezeBody(SqueezePatch& patch, const std::vector<Vector3>& body, const std::vector<Triangle>& tris,
                                  const std::vector<float>& response, const std::vector<Vector3>& normals,
                                  const MeshDeform::ContactMorphOptions& options, SqueezeArea area,
                                  const MeshAnalysis::WeldGroups& welds, const std::vector<float>& freedom) {
    std::vector<size_t> local(body.size());
    std::vector<float> recess(body.size());
    for (size_t i = 0; i < patch.parents.size(); ++i) {
        const auto [a, b] = patch.parents[i];
        if (a == b) {
            local[a] = i;
            continue;
        }
        if (!response[i])
            continue;
        const auto u = local[a], v = local[b];
        const float detail = (patch.deltas[i] - (patch.deltas[u] + patch.deltas[v]) * .5f).dot(normals[i]);
        if (detail >= 0)
            continue;
        // A lattice can press a midpoint harder than either endpoint, even
        // when both lie outside the cage. Only the underlying body needs
        // clearance there. Keep masked vertices and the patch rim locked.
        const bool between = area == SqueezeArea::Lattice && response[i] > .5f * (response[u] + response[v]);
        const auto& movable = between ? freedom : response;
        if (!movable[u] && !movable[v])
            continue;
        float depth = -detail;
        if (between) {
            const auto target = patch.positions[i] - (body[a] + body[b]) * .5f + patch.deltas[i];
            depth = options.bodyGap * response[i] - target.dot(normals[i]);
            if (depth <= 0)
                continue;
            // Subtract the clearance already supplied by the endpoints.
            for (auto j : {u, v}) {
                if (!movable[j])
                    continue;
                const auto end = patch.positions[j] - body[patch.parents[j].p1] + patch.deltas[j];
                depth -= .5f * (options.bodyGap * response[j] - end.dot(normals[j])) * normals[j].dot(normals[i]);
            }
        }
        if (!movable[u] || !movable[v])
            depth *= 2;
        for (auto j : {u, v})
            if (movable[j])
                recess[patch.parents[j].p1] = std::max(recess[patch.parents[j].p1], depth / std::max(.5f, normals[j].dot(normals[i])));
    }
    for (const auto& seam : welds) {
        float depth = 0;
        for (int i : seam)
            depth = std::max(depth, recess[i]);
        for (int i : seam)
            recess[i] = depth;
    }
    auto moved = body;
    for (size_t i = 0; i < body.size(); ++i) {
        if (!patch.keep[i])
            continue;
        const auto j = local[i];
        const auto& delta = patch.deltas[j];
        if (!response[j] && !(area == SqueezeArea::Lattice && freedom[j] && recess[i] > 0))
            continue;
        if (!recess[i] && delta.IsZero())
            continue;
        const auto& normal = normals[j];
        // Only the extra gap fades. The patch's fixed inset can point in a
        // different direction from the smoothed normal near the breast tip.
        const auto target = patch.positions[j] - body[i] + delta;
        const float gap = options.bodyGap * response[j] + recess[i];
        const float required = gap - target.dot(normal);
        if (required <= 0)
            continue;
        auto movement = area == SqueezeArea::Breasts && delta.dot(normal) < 0 ? target - normal * gap : normal * -required;
        movement.clampEpsilon();
        if (!movement.IsZero()) {
            patch.bodyDiffs.emplace(i, movement);
            moved[i] += movement;
        }
    }
    if (MeshAnalysis::CountFlippedTriangles(body, moved, tris))
        return OpResult::Fail("The body gap flips reference triangles. Reduce the gap or squeeze depth.");
    return {};
}

struct SqueezeSource {
    MatTransform transform;
    std::vector<Vector3> local, vertices;
    std::vector<Triangle> triangles;
    std::vector<float> weights;
};

struct SqueezeFace {
    size_t shape, triangle;
};

// A bulge inherits its pressing edge's weight, even beyond contact distance.
// Sample the intact pressing islands so a lock within a strap survives
// smoothing. A separate masked decoration must not mask the skin below it.
static std::vector<float> SqueezeFreedom(const std::vector<SqueezeSource>& sources, const std::vector<Vector3>& points,
                                        const std::vector<SqueezeFace>& faces, const std::vector<MeshDeform::ContactOrigin>& origins,
                                        float reach, float weldDistance) {
    std::vector<float> freedom(points.size(), 1.f), transferred;
    std::vector<bool> matched;
    for (size_t j = 0; j < sources.size(); ++j) {
        const auto& source = sources[j];
        if (source.weights.empty())
            continue;
        // With whole pieces masked, contact filtering already did all the work.
        const auto& weights = source.weights;
        if (std::all_of(source.triangles.begin(), source.triangles.end(), [&](const Triangle& t) {
                const float w = weights[t.p1];
                return (w == 0 || w == 1) && weights[t.p2] == w && weights[t.p3] == w;
            }))
            continue;
        int count = 0;
        const auto parts = MeshAnalysis::ConnectedParts(source.vertices, source.triangles, weldDistance, nullptr, &count);
        std::vector<bool> pressing(count);
        for (const auto& face : faces)
            if (face.shape == j)
                pressing[parts[source.triangles[face.triangle].p1]] = true;
        std::vector<Triangle> surface;
        for (const auto& t : source.triangles)
            if (pressing[parts[t.p1]])
                surface.push_back(t);
        if (surface.empty())
            continue;
        MaskTransfer::CopyMask(source.vertices, surface, source.weights, points, reach, transferred, matched);
        for (size_t i = 0; i < origins.size(); ++i) {
            const auto& origin = origins[i];
            if (origin.face < 0 || faces[origin.face].shape != j)
                continue;
            if (matched[i] && !transferred[i])
                freedom[i] = 0;
            else if (matched[origin.sample])
                freedom[i] = transferred[origin.sample];
        }
    }
    return freedom;
}

// Filter the pressure source before fitting a lattice, finding a cuff or
// testing contact. Keep the follower mesh and its indices intact.
static bool SqueezeSurface(const SqueezeSource& source, std::vector<Vector3>& points, std::vector<Triangle>& faces,
                           std::vector<Vector3>& rest, SqueezeArea area, const MeshDeform::ContactMorphOptions& options,
                           std::vector<bool>& selected, size_t shape, std::vector<SqueezeFace>& originals) {
    const auto& verts = source.vertices;
    const auto& tris = source.triangles;
    const auto& weights = source.weights;
    // A mask boundary must not create an artificial open edge.
    std::vector<bool> rim;
    if (area == SqueezeArea::OpenEdges)
        rim = MeshAnalysis::NearOpenEdges(verts, tris, 2 * options.depthWidth, options.weldDistance);

    std::vector<Vector3> restPoints;
    std::vector<int> indices(verts.size(), -1);
    std::unordered_map<Edge, uint16_t> midpoints;
    auto vertex = [&](uint16_t v) {
        if (indices[v] < 0) {
            indices[v] = static_cast<int>(points.size());
            points.push_back(verts[v]);
            if (!rest.empty())
                restPoints.push_back(rest[v]);
        }
        return static_cast<uint16_t>(indices[v]);
    };
    auto midpoint = [&](uint16_t a, uint16_t b) {
        auto [it, added] = midpoints.emplace(PatchEdge(a, b), static_cast<uint16_t>(points.size()));
        if (added)
            points.push_back((verts[a] + verts[b]) * .5f);
        return it->second;
    };
    auto unmasked = [&](uint16_t v) { return weights.empty() || weights[v] > 0; };
    selected.resize(tris.size());
    for (size_t i = 0; i < tris.size(); ++i) {
        const auto& t = tris[i];
        if (std::max({t.p1, t.p2, t.p3}) >= verts.size())
            return false;
        if (!rim.empty() && !rim[t.p1] && !rim[t.p2] && !rim[t.p3])
            continue;
        if (area == SqueezeArea::Cuffs) {
            // Find the true rim on the complete sleeve. Removing a masked
            // arc would break the ring or make the cut look like a new hem.
            selected[i] = unmasked(t.p1) || unmasked(t.p2) || unmasked(t.p3);
            for (auto v : {t.p1, t.p2, t.p3})
                vertex(v);
            continue;
        }
        if (area != SqueezeArea::Unmasked && (!unmasked(t.p1) || !unmasked(t.p2) || !unmasked(t.p3)))
            continue;
        // Use complete free faces for automatic detection. Unmasked area
        // also supports a single free vertex by cutting mixed edges in
        // half, so the masked corners themselves never supply contact.
        uint16_t polygon[4];
        int count = 0;
        auto previous = t.p3;
        for (auto v : {t.p1, t.p2, t.p3}) {
            if (area == SqueezeArea::Unmasked && unmasked(previous) != unmasked(v))
                polygon[count++] = midpoint(previous, v);
            if (unmasked(v))
                polygon[count++] = vertex(v);
            previous = v;
        }
        if (points.size() > UINT16_MAX)
            return false;
        if (count < 3)
            continue;
        faces.emplace_back(polygon[0], polygon[1], polygon[2]);
        originals.push_back({shape, i});
        if (count == 4) {
            faces.emplace_back(polygon[0], polygon[2], polygon[3]);
            originals.push_back({shape, i});
        }
    }
    if (area == SqueezeArea::Cuffs && std::none_of(selected.begin(), selected.end(), [](bool used) { return used; }))
        points.clear();
    rest = std::move(restPoints);
    return true;
}

OpResult ProjectOperations::PrepareSqueeze(const std::vector<NiShape*>& covers,
                                          const std::vector<NiShape*>& followers,
                                          const MeshDeform::ContactMorphOptions& options,
                                          float radius,
                                          UndoStateProject& state,
                                          SqueezeArea area,
                                          SqueezePatch* skinPatch,
                                          SqueezeLattice* lattice,
                                          const std::vector<NiShape*>& thinStraps) {
    NiShape* body = project.GetBaseShape();
    state = {};
    if (lattice)
        lattice->grid.dimensions = {};
    if (skinPatch)
        *skinPatch = {};
    if (!body || covers.empty())
        return OpResult::Fail("Set a reference and select at least one shape that presses into it.");
    if (project.bPose)
        return OpResult::Fail("Clear the preview pose before making a squeeze slider.");

    // Solve in the reference's NIF coordinates. A skin or node transform can differ on each piece.
    const auto bodyToGlobal = ConformTransform(project, body);
    if (std::fabs(bodyToGlobal.scale) < 1e-8f)
        return OpResult::Fail("The reference has zero scale.");
    const Vector3 up = bodyToGlobal.rotation[2] * (bodyToGlobal.scale < 0 ? -1.f : 1.f);
    const auto globalToBody = bodyToGlobal.InverseTransform();
    auto toBody = [&](NiShape* shape) {
        return globalToBody.ComposeTransforms(ConformTransform(project, shape));
    };
    std::vector<Vector3> bodyVerts, coverVerts;
    std::vector<Triangle> bodyTris, coverTris;
    project.GetMorphedVerts(body, bodyVerts);
    body->GetTriangles(bodyTris);
    std::vector<Vector3> restBody, sourceDeltas;
    struct Cuff {
        size_t index;
        std::vector<Vector3> rest, active;
    };
    std::vector<Cuff> cuffs;
    std::vector<SqueezeSource> sources(covers.size());
    std::vector<SqueezeFace> originals;
    std::vector<bool> thinFaces;
    auto thin = [&](NiShape* shape) {
        return std::find(thinStraps.begin(), thinStraps.end(), shape) != thinStraps.end();
    };
    auto load = [&](NiShape* shape, SqueezeSource& source) {
        project.GetMorphedVerts(shape, source.local);
        auto* mesh = GetMesh(shape->name.get());
        if (!mesh || static_cast<size_t>(mesh->nVerts) != source.local.size())
            return false;
        source.transform = toBody(shape);
        source.vertices.reserve(source.local.size());
        for (const auto& v : source.local)
            source.vertices.push_back(source.transform.ApplyTransform(v));
        shape->GetTriangles(source.triangles);
        source.weights = MaskOps::FixWeights(mesh);
        return true;
    };
    std::vector<bool> limb;
    MeshAnalysis::BoneWeightMap bones;
    if (area == SqueezeArea::Cuffs || area == SqueezeArea::Breasts) {
        project.GetWorkNif()->GetVertsForShape(body, restBody);
        auto* anim = project.GetWorkAnim();
        const auto it = anim->shapeBones.find(body->name.get());
        if (it != anim->shapeBones.end())
            for (const auto& name : it->second)
                bones[name] = anim->GetWeightsPtr(body->name.get(), name);
    }
    for (size_t j = 0; j < covers.size(); ++j) {
        NiShape* shape = covers[j];
        if (!shape || shape == body)
            return OpResult::Fail("The reference can't press into itself.");
        auto& source = sources[j];
        if (!load(shape, source))
            return OpResult::Fail("Missing or outdated mesh for " + shape->name.get());
        std::vector<Vector3> verts;
        std::vector<Triangle> tris;
        std::vector<Vector3> rest;
        if (area == SqueezeArea::Cuffs) {
            project.GetWorkNif()->GetVertsForShape(shape, rest);
            if (rest.size() != source.vertices.size())
                return OpResult::Fail("Missing rest mesh for " + shape->name.get());
        }
        std::vector<bool> selected;
        if (!SqueezeSurface(source, verts, tris, rest, area, options, selected, j, originals))
            return OpResult::Fail("Invalid triangles or more than 65535 pressure vertices on " + shape->name.get());
        if (skinPatch)
            skinPatch->pressingFaces.push_back(std::move(selected));
        if (verts.empty())
            continue;
        if (area == SqueezeArea::Cuffs) {
            for (auto& v : rest)
                v = source.transform.ApplyTransform(v);
            cuffs.push_back({j, std::move(rest), std::move(verts)});
        }
        else if (!MeshAnalysis::AppendSurface(verts, tris, coverVerts, coverTris))
            return OpResult::Fail("More than 65535 vertices in the pressing surfaces.");
        else if (!thinStraps.empty())
            thinFaces.resize(coverTris.size(), thin(shape));
    }
    if (coverTris.empty() && cuffs.empty())
        return OpResult::Fail(area == SqueezeArea::OpenEdges ? "No unmasked open edges. Check the masks or use Whole surface."
                                                              : "No pressure area. Unmask a pressing surface on at least one shape.");

    SqueezeLattice defaults;
    auto& cage = lattice ? *lattice : defaults;
    auto* reference = GetMesh(body->name.get());
    if (!reference || static_cast<size_t>(reference->nVerts) != bodyVerts.size())
        return OpResult::Fail("Missing or outdated mesh for " + body->name.get());
    auto bodyWeights = MaskOps::FixWeights(reference);
    std::vector<float> influence;
    if (area == SqueezeArea::Lattice) {
        if (!std::isfinite(cage.expansion) || cage.expansion < 0 || !std::isfinite(cage.falloff) || cage.falloff <= 0)
            return OpResult::Fail("Select a pressing surface and a positive lattice falloff.");
        for (const auto& t : bodyTris)
            if (std::max({t.p1, t.p2, t.p3}) >= bodyVerts.size())
                return OpResult::Fail("Invalid triangle in the reference.");
        // Fold only the bounds. Contact and masks stay on their original side.
        AdaptiveShrinkwrap::Grid grid;
        if (cage.mirrorX) {
            // World X = scale * dot(rotation[0], point) + translation.x.
            cage.normal = bodyToGlobal.rotation[0];
            cage.plane = -bodyToGlobal.translation.x / bodyToGlobal.scale;
            auto folded = coverVerts;
            for (auto& p : folded)
                if (cage.normal.dot(p) < cage.plane)
                    p = cage.Reflect(p);
            grid = AdaptiveShrinkwrap::FitGrid(folded);
        }
        else
            grid = AdaptiveShrinkwrap::FitGrid(coverVerts);
        grid.center += cage.offset;
        grid.falloff = cage.falloff;
        for (int k = 0; k < 3; k++) {
            grid.dimensions[k] = (grid.dimensions[k] + 2 * cage.expansion) * cage.scale[k];
            if (!std::isfinite(grid.center[k]) || !std::isfinite(grid.dimensions[k]) || grid.dimensions[k] <= 0 || !std::isfinite(cage.degrees[k]))
                return OpResult::Fail("Invalid squeeze lattice size or placement.");
        }
        grid.SetRotationDegrees(cage.degrees);
        cage.grid = grid;
    }
    // The unpatched path evaluates this once, on the full reference. With
    // a patch the first pass selects faces only. Re-evaluate pressure at
    // every sample of the cropped mesh, including its inherited vertices.
    // A local crop may be concave even when the full reference is convex.
    const float normalSign = skinPatch ? ClippingFixer::OutwardSign(bodyVerts, bodyTris) : 0.f;
    std::vector<float> pressureWeights;
    const bool masked = std::any_of(sources.begin(), sources.end(), [](const auto& s) { return !s.weights.empty(); });
    std::vector<MeshDeform::ContactOrigin> origins;
    // The body and its subdivided patch each have one fixed set of
    // vertex positions for the entire solve. Reuse their seam groups.
    MeshAnalysis::WeldGroups bodyWelds, patchWelds;
    if (skinPatch || !bodyWeights.empty())
        bodyWelds = MeshAnalysis::CoincidentGroups(bodyVerts, options.weldDistance);
    // UV copies must move together. Honor the strongest mask before
    // selecting the patch and interpolating its midpoint weights.
    if (!bodyWeights.empty()) {
        for (const auto& seam : bodyWelds) {
            float weight = 1.f;
            for (int i : seam)
                weight = std::min(weight, bodyWeights[i]);
            for (int i : seam)
                bodyWeights[i] = weight;
        }
    }
    auto pressure = [&](const MeshDeform::ContactSurface* patch, const std::vector<float>& mask) -> OpResult {
        auto* seeds = skinPatch && !patch ? &skinPatch->keep : nullptr;
        MeshDeform::ContactSampling sampling;
        if (skinPatch || !bodyWeights.empty())
            sampling.welds = patch ? &patchWelds : &bodyWelds;
        sampling.midpointSeeds = seeds;
        if (!thinFaces.empty())
            sampling.thinFaces = &thinFaces;
        sampling.origins = !seeds && (skinPatch || masked) ? &origins : nullptr;
        if (seeds && area == SqueezeArea::Lattice)
            sampling.inside = [&](const Vector3& p) { return cage.Influence(p) > 0; };
        const auto& points = patch ? patch->points : bodyVerts;
        const auto& faces = patch ? patch->triangles : bodyTris;
        if (area == SqueezeArea::Cuffs) {
            sourceDeltas.assign(points.size(), Vector3());
            limb.assign(points.size(), false);
            pressureWeights.assign(points.size(), 0.f);
            for (const auto& piece : cuffs) {
                const auto& source = sources[piece.index];
                std::vector<bool> region;
                const auto cuff = MeshDeform::CuffDeltas(restBody, bodyVerts, bodyTris, bones, piece.rest, piece.active, options, &region, patch, thin(covers[piece.index]));
                if (cuff.empty())
                    return OpResult::Fail("No close-fitting upper arm or thigh cuff on " + covers[piece.index]->name.get() + ". Check the reference weights or use Unmasked area.");
                std::vector<float> freedom;
                if (!source.weights.empty()) {
                    // Include exposed skin beyond the rim. Keep each sleeve's
                    // selection separate until its own pressure is masked.
                    std::vector<Vector3> samples;
                    for (size_t i = 0; i < points.size(); ++i)
                        if (region[i])
                            samples.push_back(points[i]);
                    std::vector<bool> matched;
                    MaskTransfer::CopyMask(source.vertices, source.triangles, source.weights, samples, std::sqrt(FLT_MAX), freedom, matched);
                }
                size_t sample = 0;
                for (size_t i = 0; i < cuff.size(); i++) {
                    if (!region[i])
                        continue;
                    const float weight = freedom.empty() ? 1.f : freedom[sample++];
                    if (!weight)
                        continue;
                    limb[i] = true;
                    if (cuff[i].length2() * weight * weight >= sourceDeltas[i].length2() * pressureWeights[i] * pressureWeights[i]) {
                        sourceDeltas[i] = cuff[i];
                        pressureWeights[i] = weight;
                    }
                }
            }
        }
        else if (area == SqueezeArea::Breasts) {
            sourceDeltas = MeshDeform::BreastDeltas(restBody, bodyVerts, bodyTris, bones, coverVerts, coverTris, options, patch, up, sampling);
            if (sourceDeltas.empty())
                return OpResult::Fail("No contact with a breast region. Check the reference breast weights and the selected shapes.");
        }
        else {
            auto morph = MeshDeform::MakeContactMorph(points, faces, coverVerts, coverTris, nullptr, options, normalSign, sampling);
            if (area == SqueezeArea::Lattice)
                influence = SqueezeInfluence(cage, points, faces, coverVerts, coverTris, options, seeds, patch != nullptr);
            if (!morph.covered)
                return OpResult::Fail("No contact found. Check the pressing shapes or increase the contact distance.");
            if (area == SqueezeArea::Lattice) {
                bool contact = false;
                for (size_t i = 0; i < influence.size(); i++) {
                    if (influence[i] <= 0 || (!mask.empty() && !mask[i]))
                        morph.deltas[i] = {};
                    else if (morph.edgeDistance[i] >= 0)
                        contact = true;
                }
                if (!contact)
                    return OpResult::Fail("No unmasked contact inside the lattice. Check the masks or adjust the cage.");
            }
            sourceDeltas = std::move(morph.deltas);
        }
        return {};
    };
    auto result = pressure(nullptr, bodyWeights);
    if (!result.ok && (!skinPatch || std::none_of(skinPatch->keep.begin(), skinPatch->keep.end(), [](bool seed) { return seed; })))
        return result;

    const bool compensate = skinPatch && options.compensatePatch;
    MeshDeform::UntangleOptions repair;
    repair.weldDistance = options.weldDistance;
    // A lifted fold can span several fine rings. Expand only while
    // inverted triangles remain, keeping the rim and masks locked.
    if (compensate)
        repair.maxRings = 16;
    const bool thinPatch = skinPatch && std::any_of(thinFaces.begin(), thinFaces.end(), [](bool strap) { return strap; });
    UndoStateProject edit;
    auto addShape = [&](NiShape* shape, const std::vector<Vector3>& verts, const std::vector<Triangle>& tris, std::vector<Vector3>& deltas) {
        UndoStateShape change;
        change.shapeName = shape->name.get();
        std::vector<Vector3> moved = verts;
        for (size_t i = 0; i < verts.size(); i++) {
            if (shape == body && !bodyWeights.empty())
                deltas[i] *= bodyWeights[i];
            if (skinPatch)
                deltas[i].clampEpsilon();
            if (!deltas[i].IsZero(true)) {
                change.restDiffs[static_cast<int>(i)] = deltas[i];
                moved[i] += deltas[i];
            }
        }
        auto flips = MeshAnalysis::CountFlippedTriangles(verts, moved, tris);
        if (flips && compensate) {
            // A steep lift can fold a follower. Keep stationary vertices locked.
            std::vector<float> movable(verts.size());
            for (const auto& entry : change.restDiffs)
                movable[entry.first] = 1;
            MeshDeform::UntangleFlips(verts, moved, tris, &movable, repair);
            for (auto& [i, delta] : change.restDiffs) {
                const auto before = verts[i] + delta;
                if (moved[i].x == before.x && moved[i].y == before.y && moved[i].z == before.z)
                    continue;
                delta = moved[i] - verts[i];
                delta.clampEpsilon();
                moved[i] = verts[i] + delta;
            }
            flips = MeshAnalysis::CountFlippedTriangles(verts, moved, tris);
        }
        if (flips)
            return OpResult::Fail("Squeeze flips triangles on " + change.shapeName + ". Reduce depth or bulge, or increase the smoothing radius.");
        if (!change.restDiffs.empty())
            edit.usss.push_back(std::move(change));
        return OpResult{};
    };

    const bool isCuff = area == SqueezeArea::Cuffs;
    const bool adjust = options.upperBulge != 1 || (!isCuff && options.lowerBulge != 1);
    const bool affectBody = skinPatch && options.affectBody;
    if ((affectBody && (!std::isfinite(options.bodyGap) || options.bodyGap < 0)) ||
        (compensate && !std::isfinite(options.extraLift)))
        return OpResult::Fail("Invalid skin patch offset.");
    if (skinPatch && (!std::isfinite(options.patchCutoff) || options.patchCutoff < 0))
        return OpResult::Fail("Invalid skin patch movement threshold.");
    std::vector<Vector3> fine;
    std::vector<float> freedom;
    std::vector<bool> border;
    auto lockRim = [&](const SqueezePatch& patch) {
        border = MeshAnalysis::NearOpenEdges(fine, patch.triangles, 0, patchWelds);
        for (size_t i = 0; i < fine.size(); ++i)
            if (border[i])
                freedom[i] = 0;
    };
    if (skinPatch) {
        auto& patch = *skinPatch;
        if (!CropSqueezePatch(patch, bodyVerts, bodyTris, sourceDeltas, limb, influence, bodyWeights, radius, bodyWelds, project.GetWorkNif()->GetTriangleLimit()))
            return OpResult::Fail("The subdivided patch is empty or exceeds the NIF limits. Check the mask or select a smaller area.");
        if (restBody.empty())
            project.GetWorkNif()->GetVertsForShape(body, restBody);
        if (restBody.size() != bodyVerts.size())
            return OpResult::Fail("Missing rest mesh for the reference.");
        const auto inset = PatchNormals(restBody, bodyTris, 0, options.weldDistance == 1e-4f && restBody == bodyVerts ? &bodyWelds : nullptr);
        for (const auto& [a, b] : patch.parents) {
            fine.push_back((bodyVerts[a] + bodyVerts[b]) * .5f);
            patch.positions.push_back(fine.back() - (inset[a] + inset[b]) * (.5f * SqueezePatchInset));
            freedom.push_back(bodyWeights.empty() ? 1.f : (bodyWeights[a] + bodyWeights[b]) * .5f);
        }
        patchWelds = MeshAnalysis::CoincidentGroups(fine, options.weldDistance);
        lockRim(patch);
        const MeshDeform::ContactSurface surface{fine, patch.triangles, patch.parents, normalSign};
        result = pressure(&surface, freedom);
        if (!result.ok)
            return result;
    }
    const auto& surface = skinPatch ? fine : bodyVerts;
    const auto& faces = skinPatch ? skinPatch->triangles : bodyTris;
    if (!isCuff && masked)
        pressureWeights = SqueezeFreedom(sources, surface, originals, origins, std::max(options.contactDistance, options.tentDistance), options.weldDistance);
    for (size_t i = 0; i < pressureWeights.size(); ++i)
        if (!pressureWeights[i]) {
            sourceDeltas[i] = {};
            if (skinPatch)
                freedom[i] = 0;
        }
    const auto& mask = skinPatch ? freedom : bodyWeights;
    std::vector<Vector3> normals;
    if (skinPatch || adjust)
        normals = PatchNormals(surface, faces, normalSign, skinPatch && options.weldDistance == 1e-4f ? &patchWelds : nullptr);
    std::vector<MeshDeform::BulgeSample> bulge;
    if (adjust) {
        if (!std::isfinite(options.upperBulge) || !std::isfinite(options.lowerBulge) || options.upperBulge < 0 || options.lowerBulge < 0)
            return OpResult::Fail("Invalid bulge multiplier.");
        bulge = SqueezeBulges(surface, normals, sourceDeltas, coverVerts, coverTris, up, options);
    }
    // A garment can cross a tight fold whose two sides have opposing
    // normals. Transfer lift and clearance along the smoothed contact direction.
    const bool smooth = (compensate && !isCuff) || (affectBody && (area == SqueezeArea::Breasts || thinPatch));
    auto smoothNormals = smooth ? normals : std::vector<Vector3>{};
    const MeshDeform::ContactSampler sampler(surface, faces, radius);
    auto motion = sampler.Sample(sourceDeltas, surface, bulge, smooth ? &smoothNormals : nullptr);
    for (size_t i = 0; i < pressureWeights.size(); ++i)
        motion[i] *= pressureWeights[i];
    for (size_t i = 0; i < influence.size(); ++i)
        motion[i] *= influence[i];

    std::vector<size_t> removed;
    std::vector<Vector3> lift;
    if (!skinPatch) {
        result = addShape(body, bodyVerts, bodyTris, motion);
        if (!result.ok)
            return result;
        if (edit.usss.empty())
            return OpResult::Fail("No reference vertices moved. Check the mask and depth.");
    }
    else {
        auto& patch = *skinPatch;
        if (options.patchCutoff > 0) {
            removed = TrimSqueezePatch(patch, bodyTris, motion, freedom, bodyWelds, options.patchCutoff, compensate);
            if (faces.empty())
                return OpResult::Fail("No skin patch reaches the movement threshold. Lower it or disable Trim skin patch.");
            if (!removed.empty()) {
                for (size_t i : removed)
                    freedom[i] = 0;
                lockRim(patch);
            }
        }
        if ((compensate && !removed.empty()) || (affectBody && !compensate && thinPatch))
            EaseSqueezeRim(surface, faces, patchWelds, border, motion, SqueezePatchInset + options.bodyGap, compensate, freedom);
        for (size_t i = 0; i < origins.size(); ++i) {
            if (!freedom[i] || origins[i].sample != static_cast<int>(i) || sourceDeltas[i].IsZero())
                continue;
            const auto& face = originals[origins[i].face];
            patch.pressingFaces[face.shape][face.triangle] = true;
        }
        patch.pressure.resize(bodyVerts.size());
        patch.heat.resize(surface.size());
        std::vector<float> response(surface.size());
        for (size_t i = 0; i < surface.size(); ++i) {
            if (freedom[i] && (limb.empty() || limb[i]))
                response[i] = (influence.empty() ? 1.f : influence[i]) * (pressureWeights.empty() ? 1.f : pressureWeights[i]);
            patch.heat[i] = motion[i].dot(normals[i]) * freedom[i];
        }
        if (smooth) {
            // Move fine detail together instead of pulling it apart at the tip.
            normals = std::move(smoothNormals);
            for (auto& normal : normals)
                normal.Normalize();
        }
        if (compensate) {
            // Keep the groove and bulge together. Use half the smoothing
            // radius for the transition without extending the lift's reach.
            const float width = options.depthWidth + options.bulgeWidth + .5f * radius;
            const float fade = std::max(radius, 2 * options.bulgeWidth) + .5f * radius;
            lift = MeshDeform::PatchLift(surface, faces, normals, motion, response, width, fade,
                                         2 * SqueezePatchInset + options.extraLift, patchWelds);
        }

        auto active = patch.positions;
        for (size_t i = 0; i < surface.size(); ++i) {
            if (!lift.empty()) {
                motion[i] += lift[i];
                lift[i] *= freedom[i];
            }
            response[i] *= freedom[i];
            motion[i] *= freedom[i];
            motion[i].clampEpsilon();
            active[i] += motion[i];
        }
        // A groove can fold small triangles at a locked rim even without
        // compensation. Transfer just the local repair along with any lift.
        const auto fixedPatch = MeshDeform::UntangleFlips(patch.positions, active, faces, &response, repair);
        if (fixedPatch.flippedAfter)
            return OpResult::Fail("Squeeze flips subdivided skin triangles. Reduce depth or bulge, or increase the smoothing radius.");
        if (fixedPatch.flippedBefore) {
            if (lift.empty())
                lift.resize(surface.size());
            for (size_t i = 0; i < surface.size(); ++i) {
                const auto before = patch.positions[i] + motion[i];
                if (active[i].x == before.x && active[i].y == before.y && active[i].z == before.z)
                    continue;
                auto fixed = active[i] - patch.positions[i];
                fixed.clampEpsilon();
                lift[i] += fixed - motion[i];
                motion[i] = fixed;
                active[i] = patch.positions[i] + fixed;
            }
            if (MeshAnalysis::CountFlippedTriangles(patch.positions, active, faces))
                return OpResult::Fail("The corrected skin patch still folds. Reduce depth or bulge, or increase the smoothing radius.");
        }

        // The preview uses the fine mesh. Keep its original indices as a
        // reference proxy for the heatmap.
        auto& proxy = edit.usss.emplace_back();
        proxy.shapeName = body->name.get();
        bool moved = false;
        for (size_t i = 0; i < surface.size(); ++i) {
            moved |= !motion[i].IsZero();
            const auto [a, b] = patch.parents[i];
            if (a == b) {
                patch.pressure[a] = patch.heat[i];
                if (!motion[i].IsZero())
                    proxy.restDiffs[a] = motion[i];
            }
        }
        if (!moved)
            return OpResult::Fail("No skin patch vertices moved. Check the mask and depth.");
        patch.deltas = std::move(motion);
        if (affectBody) {
            result = RecessSqueezeBody(patch, bodyVerts, bodyTris, response, normals, options, area, bodyWelds, freedom);
            if (!result.ok)
                return result;
        }
    }
    const auto& surfaceDeltas = skinPatch ? skinPatch->deltas : motion;
    for (size_t i = 0; i < mask.size(); ++i)
        sourceDeltas[i] *= mask[i];
    std::vector<Vector3> weighted;
    std::optional<MeshDeform::Clearance> clearance;
    std::unordered_set<NiShape*> seen;
    for (NiShape* shape : followers) {
        if (!seen.insert(shape).second)
            continue;
        if (!shape || shape == body)
            return OpResult::Fail("The reference can't follow itself.");
        const auto it = std::find(covers.begin(), covers.end(), shape);
        const bool pressing = it != covers.end();
        SqueezeSource follower;
        if (!pressing && !load(shape, follower))
            return OpResult::Fail("Missing or outdated mesh for " + shape->name.get());
        const auto& source = pressing ? sources[it - covers.begin()] : follower;
        const auto& points = source.vertices;
        const auto& weights = source.weights;
        if (std::fabs(source.transform.scale) < 1e-8f)
            return OpResult::Fail("Can't move a shape with zero scale: " + shape->name.get());
        const MatTransform inverse = source.transform.InverseTransform();
        // Pressing shapes have their own mask. Separate followers inherit pressure once.
        if (!pressing && !pressureWeights.empty() && weighted.empty()) {
            weighted = sourceDeltas;
            for (size_t i = 0; i < weighted.size(); ++i)
                weighted[i] *= pressureWeights[i];
        }
        const auto& field = pressing || weighted.empty() ? sourceDeltas : weighted;
        auto deltas = sampler.Sample(field, points, bulge);
        // Apply follower masks before clearance and before transferring a
        // compensated lift, which already includes the pressing mask.
        for (size_t i = 0; i < weights.size(); ++i)
            deltas[i] *= weights[i];
        if (area == SqueezeArea::Lattice)
            for (size_t i = 0; i < points.size(); i++)
                deltas[i] *= cage.Influence(points[i]);
        if (!lift.empty()) {
            // Transfer the same lift in reference space, before converting back
            // to each garment's coordinates. Do not smooth or mask it twice.
            const float reach = std::max({radius, options.contactDistance, options.tentDistance});
            const auto hits = MeshAnalysis::ClosestSurfacePoints(surface, faces, points, reach);
            for (size_t i = 0; i < hits.size(); ++i) {
                const auto& h = hits[i];
                if (h.triangle < 0)
                    continue;
                const auto& t = faces[h.triangle];
                float fade = std::min(1.0f, 4 * (1 - h.distance / reach));
                if (!influence.empty()) {
                    // The source already fades. Limit a follower farther outside without fading twice.
                    const float weight = influence[t.p1] * h.u + influence[t.p2] * h.v + influence[t.p3] * h.w;
                    if (weight <= 0)
                        continue;
                    fade *= std::min(1.f, cage.Influence(points[i]) / weight);
                }
                if (!weights.empty()) {
                    float inherited = 1.f;
                    if (pressing && !pressureWeights.empty())
                        inherited = pressureWeights[t.p1] * h.u + pressureWeights[t.p2] * h.v + pressureWeights[t.p3] * h.w;
                    if (!weights[i] || inherited <= 0)
                        continue;
                    fade *= std::min(1.f, weights[i] / inherited);
                }
                deltas[i] += (lift[t.p1] * h.u + lift[t.p2] * h.v + lift[t.p3] * h.w) * fade;
            }
        }
        const bool checkFaces = isCuff || (pressing && thin(shape));
        if (checkFaces || skinPatch || area == SqueezeArea::Breasts) {
            if (!clearance)
                clearance.emplace(surface, faces, surfaceDeltas, radius, normalSign);
            if (checkFaces)
                clearance->FitCuff(points, source.triangles, deltas);
            else
                clearance->Restore(points, deltas, true);
        }
        for (Vector3& delta : deltas)
            delta = inverse.ApplyTransformToDiff(delta);
        result = addShape(shape, source.local, source.triangles, deltas);
        if (!result.ok)
            return result;
    }

    // The contact sampler and follower fields share the original indices.
    // Compact only the final preview/slider data once all followers are done.
    if (!removed.empty()) {
        auto& patch = *skinPatch;
        ApplyMapToTriangles(patch.triangles, GenerateIndexCollapseMap(removed, patch.parents.size()));
        EraseVectorIndices(patch.parents, removed);
        EraseVectorIndices(patch.positions, removed);
        EraseVectorIndices(patch.deltas, removed);
        EraseVectorIndices(patch.heat, removed);
    }
    state = std::move(edit);
    return {};
}

// Reuse mesh refinement for UVs, bones and every existing slider. Its edge
// iteration order can differ from the contact mesh, so match by source edge.
static bool RefineSqueezePatch(OutfitProject& project, NiShape* patch, std::vector<float>& mask, const SqueezePatch& plan) {
    auto mesh = Mesh::CreateFromShape(project.GetWorkNif(), patch->name.get());
    const size_t originalCount = patch->GetNumVertices();
    if (!mesh || !originalCount || originalCount > plan.parents.size() || plan.triangles.size() != 4ull * patch->GetNumTriangles())
        return false;
    mesh->CalcWeldVerts();
    std::vector<bool> all(patch->GetNumVertices(), true);
    UndoStateShape refine;
    // Flat midpoints stay below the idle body as its sliders change.
    std::vector<Edge> parents;
    if (!project.PrepareRefineMesh(patch, refine, all, mesh->weldVerts, true, nullptr, {}, &parents, &plan.triangles)
        || parents.size() + originalCount != plan.parents.size() || refine.addTris.size() != plan.triangles.size())
        return false;

    std::unordered_map<Edge, uint16_t> index;
    for (size_t i = originalCount; i < plan.parents.size(); ++i)
        index.emplace(plan.parents[i], static_cast<uint16_t>(i));
    for (size_t i = 0; i < parents.size(); ++i) {
        const auto [a, b] = parents[i];
        const auto it = index.find(PatchEdge(plan.parents[a].p1, plan.parents[b].p1));
        if (it == index.end())
            return false;
        refine.addVerts[i].index = it->second;
    }
    std::sort(refine.addVerts.begin(), refine.addVerts.end(), [](const auto& a, const auto& b) { return a.index < b.index; });

    // Two valid endpoints can have more distinct bones together than the
    // game allows at their midpoint. Leave original body weights alone.
    const size_t limit = project.GetBonesPerVertexLimit(patch);
    for (auto& v : refine.addVerts) {
        if (v.weights.size() <= limit)
            continue;
        std::vector<float> weights;
        for (const auto& bone : v.weights)
            weights.push_back(bone.w);
        MeshAnalysis::LimitWeights(weights, static_cast<int>(limit), 0.0f);
        for (size_t i = 0; i < weights.size(); i++)
            v.weights[i].w = weights[i];
        v.weights.erase(std::remove_if(v.weights.begin(), v.weights.end(), [](const auto& bone) { return bone.w == 0; }), v.weights.end());
    }
    project.ApplyShapeMeshUndo(patch, mask, refine, false);

    return true;
}

OpResult ProjectOperations::CreateSqueezePatch(UndoStateProject& state, const SqueezePatch& plan, const std::string& sliderName, const std::vector<NiShape*>& covers) {
    NiShape* body = project.GetBaseShape();
    if (!body || state.usss.empty() || state.usss.front().shapeName != body->name.get() || covers.empty())
        return OpResult::Fail("Prepare a skin patch on the current reference first.");

    auto* nif = project.GetWorkNif();
    const std::string name = sliderName + " Skin";
    if (sliderName.empty() || project.ValidSlider(sliderName) || project.IsValidShape(name)
        || project.TargetToShape(name) != name || project.ShapeToTarget(name) != name)
        return OpResult::Fail("Choose a unique name for the slider and its skin patch.");

    std::vector<Triangle> tris;
    body->GetTriangles(tris);
    std::vector<Vector3> verts;
    nif->GetVertsForShape(body, verts);
    if (plan.keep.size() != verts.size() || plan.pressingFaces.size() != covers.size())
        return OpResult::Fail("Prepare the skin patch again on the current reference.");
    std::unordered_map<uint16_t, float> remove;
    for (size_t i = 0; i < verts.size(); i++)
        if (!plan.keep[i])
            remove.emplace(i, 1.0f);
    if (plan.deltas.empty() || remove.empty())
        return OpResult::Fail("No local patch found. Select a smaller pressure area.");

    // A glove or stocking usually occupies a different slot from the body.
    // Only adopt a slot if the pressing pieces agree on it.
    NiVector<BSDismemberSkinInstance::PartitionInfo> slot;
    for (size_t j = 0; j < covers.size(); ++j) {
        const auto& selected = plan.pressingFaces[j];
        NiVector<BSDismemberSkinInstance::PartitionInfo> parts;
        std::vector<int> assignments;
        if (!nif->GetShapePartitions(covers[j], parts, assignments))
            continue;
        for (size_t i = 0; i < selected.size() && i < assignments.size(); ++i) {
            if (!selected[i] || assignments[i] < 0 || static_cast<size_t>(assignments[i]) >= parts.size())
                continue;
            auto& part = parts[assignments[i]];
            if (slot.empty())
                slot.push_back(part);
            else if (slot[0].partID != part.partID)
                return OpResult::Fail("Select pressing shapes with a single partition for each skin patch.");
        }
    }

    NiShape* patch = project.DuplicateShape(body, name);
    if (!patch)
        return OpResult::Fail("Could not duplicate the reference.");
    UndoStateShape trim;
    if (project.PrepareDeleteVerts(patch, remove, trim)) {
        project.DeleteShape(patch);
        return OpResult::Fail("The patch would contain no triangles.");
    }

    const auto normals = PatchNormals(verts, tris);
    for (size_t i = 0; i < verts.size(); i++)
        verts[i] -= normals[i] * SqueezePatchInset;
    nif->SetVertsForShape(patch, verts);
    std::vector<float> mask;
    project.ApplyShapeMeshUndo(patch, mask, trim, false);
    if (!RefineSqueezePatch(project, patch, mask, plan)) {
        project.DeleteShape(patch);
        return OpResult::Fail("Could not subdivide the skin patch. Check the reference for non-manifold or misoriented edges.");
    }

    // A reference edit needs its own base diff set before ApplyShapeEdits.
    if (plan.bodyDiffs.empty())
        project.activeSet.CreateSlider(sliderName);
    else
        project.AddEmptySlider(sliderName);
    TargetDataDiffs diff;
    for (size_t i = 0; i < plan.deltas.size(); ++i)
        if (!plan.deltas[i].IsZero())
            diff.emplace(i, plan.deltas[i]);
    project.SetSliderFromDiff(sliderName, patch, diff);
    project.SliderValue(sliderName) = 1.0f;
    if (!slot.empty())
        nif->SetShapePartitions(patch, slot, std::vector<int>(patch->GetNumTriangles(), 0));
    // DuplicateShape copied the NIF shader and texture set. Keep any resolved
    // material or editor texture override from the reference as well.
    auto inherit = [&](auto& cache) {
        auto it = cache.find(body->name.get());
        if (it != cache.end())
            cache.insert_or_assign(name, it->second);
    };
    if (!project.shapeTextures.count(body->name.get()))
        project.SetTextures(patch);
    inherit(project.shapeTextures);
    inherit(project.shapeMaterialFiles);
    inherit(project.shapeSFMaterials);

    // Replace the patch preview with the optional reference edit for redo.
    if (plan.bodyDiffs.empty())
        state.usss.erase(state.usss.begin());
    else
        state.usss.front().restDiffs = plan.bodyDiffs;
    state.sliderName = sliderName;
    state.undoType = UndoType::SqueezePatch;
    ApplyShapeEdits(state, false);
    project.CaptureShapeDeleteState(patch, state.deletedShapes.emplace_back());
    return {};
}

void ProjectOperations::ApplySqueezePatch(UndoStateProject& state, bool undo) {
    if (state.undoType != UndoType::SqueezePatch || state.deletedShapes.size() != 1)
        return;
    auto& backup = state.deletedShapes.front();
    if (undo) {
        auto* patch = project.GetWorkNif()->FindBlockByName<NiShape>(backup.shapeName);
        if (!patch || project.IsBaseShape(patch) || !project.ValidSlider(state.sliderName))
            return;
        // DeleteShape keeps morph data for undo. We have our own backup and
        // may create a different patch with the same name after undo.
        for (size_t i = 0; i < project.SliderCount(); i++)
            if (auto* diff = project.GetDiffSet(project.activeSet[i], patch))
                diff->clear();
        project.DeleteSlider(state.sliderName);
        project.DeleteShape(patch);
    }
    else if (!project.ValidSlider(state.sliderName) && !project.IsValidShape(backup.shapeName)) {
        if (auto* patch = project.RestoreDeletedShape(backup)) {
            auto* body = project.GetBaseShape();
            if (body && !state.usss.empty() && state.usss.front().shapeName == body->name.get())
                project.AddEmptySlider(state.sliderName);
            else
                project.activeSet.CreateSlider(state.sliderName);
            project.EnsureSliderDataLocal(state.sliderName, patch);
            ApplyShapeEdits(state, false);
            project.SliderValue(state.sliderName) = 1.0f;
        }
    }
}

OpResult ProjectOperations::ConformSliders(const std::vector<NiShape*>& shapes, const ConformOptions& options) {
	if (!project.GetBaseShape())
		return OpResult::Fail("No reference shape is loaded.");

	IProjectHost& host = project.GetHost();

	OpResult result;
	result.refresh = ZeroSliders();

	project.InitConform();

	const int inc = shapes.empty() ? 0 : 100 / static_cast<int>(shapes.size()) - 1;
	for (size_t i = 0; i < shapes.size(); i++) {
		NiShape* shape = shapes[i];
		if (project.IsBaseShape(shape))
			continue;

		std::string shapeName = shape->name.get();
		wxLogMessage("Conforming '%s'...", shapeName);
		host.UpdateProgress(static_cast<int>(i) * inc, _("Conforming: ") + shapeName);
		host.StartSubProgress(static_cast<int>(i) * inc, static_cast<int>(i) * inc + inc);

		if (Mesh* m = GetMesh(shapeName))
			project.morpher.CopyMeshMask(m, shapeName);

		project.ConformShape(shape, options);
		host.EndProgress();
	}

	project.morpher.ClearProximityCache();
	project.morpher.UnlinkRefDiffData();

	result.refresh |= RefreshFlags::SliderData | RefreshFlags::PendingChanges;
	return result;
}

OpResult ProjectOperations::FixClipping(const std::vector<NiShape*>& shapes, ClippingFixMode mode, float strength, const std::vector<std::string>& sliderNames) {
	NiShape* refShape = project.GetBaseShape();
	if (!refShape)
		return OpResult::Fail("No reference shape is set.");

	ClippingFixOptions options;
	options.strength = std::max(0.0f, std::min(1.0f, strength));
	options.fixPokeThrough = true;

	OpResult result;
	if (options.strength <= 0.0f) {
		wxLogWarning("Fix clipping: strength is 0, nothing to do.");
		return result;
	}

	// How much of the fix each vertex takes: none where masked, all where unmasked, and a blend
	// on a soft mask border
	auto fixWeights = [&](NiShape* shape) { return MaskOps::FixWeights(GetMesh(shape->name.get())); };

	if (mode == ClippingFixMode::Shapes) {
		// Fix the base geometry of the shapes, with no sliders applied
		std::vector<Vector3> bodyVerts;
		std::vector<Triangle> bodyTris;
		project.GetWorkNif()->GetVertsForShape(refShape, bodyVerts);
		refShape->GetTriangles(bodyTris);

		for (auto* shape : shapes) {
			if (project.IsBaseShape(shape))
				continue;

			if (!ClippingFixer::IsEligibleForFix(*project.GetWorkNif(), shape))
				continue;

			std::vector<Vector3> outfitVerts;
			project.GetWorkNif()->GetVertsForShape(shape, outfitVerts);

			std::vector<Triangle> outfitTris;
			shape->GetTriangles(outfitTris);

			std::vector<Vector3> fixedVerts = outfitVerts;
			ClippingFixer::FixClipping(bodyVerts, bodyTris, fixedVerts, outfitTris, options);

			std::vector<float> weights = fixWeights(shape);
			for (size_t i = 0; i < weights.size() && i < fixedVerts.size(); i++)
				fixedVerts[i] = outfitVerts[i] + (fixedVerts[i] - outfitVerts[i]) * weights[i];

			bool changed = false;
			for (size_t i = 0; i < outfitVerts.size(); i++) {
				if (!(fixedVerts[i] - outfitVerts[i]).IsZero(true)) {
					changed = true;
					break;
				}
			}

			if (changed) {
				wxLogMessage("Fix clipping: fixed the base geometry of '%s'.", shape->name.get());
				project.GetWorkNif()->SetVertsForShape(shape, fixedVerts);
				result.refresh |= RefreshFlags::Meshes | RefreshFlags::PendingChanges;
			}
		}

		return result;
	}

	// Sliders mode: fix the clipping of each slider on its own
	std::vector<size_t> sliderIndices;
	if (sliderNames.empty()) {
		for (size_t i = 0; i < project.SliderCount(); i++) {
			if (project.activeSet[i].bZap || project.activeSet[i].bUV)
				continue;
			sliderIndices.push_back(i);
		}
	}
	else {
		for (const auto& name : sliderNames) {
			size_t idx;
			if (!project.SliderIndexFromName(name, idx))
				return OpResult::Fail("Slider '" + name + "' doesn't exist.");
			sliderIndices.push_back(idx);
		}
	}

	for (size_t si : sliderIndices) {
		std::string sliderName = project.GetSliderName(si);
		wxLogMessage("Fix clipping: processing slider '%s'...", sliderName);

		for (auto* shape : shapes) {
			if (project.IsBaseShape(shape))
				continue;

			TargetDataDiffs* diffSet = project.GetDiffSet(project.activeSet[si], shape);
			if (!diffSet || diffSet->empty())
				continue;

			std::vector<float> weights = fixWeights(shape);
			std::unordered_set<uint16_t> allowed;
			for (size_t i = 0; i < weights.size(); i++)
				if (weights[i] > 0.0f)
					allowed.insert(static_cast<uint16_t>(i));

			if (!weights.empty() && allowed.empty())
				continue;

			// Applies only this slider while calculating, other slider values don't matter
			TargetDataDiffs morphDiffs;
			project.CalcSliderClippingCorrection(shape, sliderName, options.strength, morphDiffs, weights.empty() ? nullptr : &allowed);

			for (auto& diff : morphDiffs)
				if (diff.first < weights.size())
					diff.second *= weights[diff.first];

			if (!morphDiffs.empty()) {
				wxLogMessage("Fix clipping: updated %zu vertices of '%s' for slider '%s'.", morphDiffs.size(), shape->name.get(), sliderName);
				project.UpdateMorphResult(shape, sliderName, morphDiffs);
				result.refresh |= RefreshFlags::Meshes | RefreshFlags::SliderData | RefreshFlags::PendingChanges;
			}
		}
	}

	return result;
}

OpResult ProjectOperations::FixClippingCombination(const std::vector<NiShape*>& shapes,
													 const std::map<std::string, float>& values,
													 const std::vector<std::string>& receivers,
													 float strength,
													 size_t* outChanged) {
	NiShape* refShape = project.GetBaseShape();
	if (!refShape)
		return OpResult::Fail("No reference shape is set.");
	if (values.empty())
		return OpResult::Fail("The combination has no slider values.");

	for (auto& value : values)
		if (!project.ValidSlider(value.first))
			return OpResult::Fail("Slider '" + value.first + "' doesn't exist.");

	// The sliders taking the fix: they need a value in the combination to divide by
	std::vector<std::string> targets = receivers;
	if (targets.empty()) {
		for (auto& value : values) {
			size_t index = 0;
			project.SliderIndexFromName(value.first, index);
			if (value.second != 0.0f && !project.SliderZap(index) && !project.SliderUV(index))
				targets.push_back(value.first);
		}
	}
	for (auto& target : targets) {
		size_t index = 0;
		if (!project.SliderIndexFromName(target, index))
			return OpResult::Fail("Slider '" + target + "' doesn't exist.");
		if (project.SliderZap(index) || project.SliderUV(index))
			return OpResult::Fail("Slider '" + target + "' is a zap or UV slider, it has no morph to take the fix.");
		auto value = values.find(target);
		if (value == values.end() || value->second == 0.0f)
			return OpResult::Fail("Slider '" + target + "' needs a value other than 0 in the combination to take a part of the fix.");
	}
	if (targets.empty())
		return OpResult::Fail("No slider of the combination can take the fix.");

	ClippingFixOptions options;
	options.strength = std::clamp(strength, 0.0f, 1.0f);
	options.fixPokeThrough = true;

	OpResult result;
	if (options.strength <= 0.0f)
		return result;

	// Measured unposed with only the combination, like the sliders mode measures each slider on its own
	std::vector<float> savedValues;
	for (size_t i = 0; i < project.SliderCount(); i++) {
		savedValues.push_back(project.SliderValue(i));
		project.SliderValue(i) = 0.0f;
	}
	// Zaps hide vertices rather than move them, so they stay off
	for (auto& value : values) {
		size_t index = 0;
		project.SliderIndexFromName(value.first, index);
		if (!project.SliderZap(index))
			project.SliderValue(value.first) = value.second;
	}

	std::vector<Vector3> bodyVerts;
	std::vector<Triangle> bodyTris;
	project.GetMorphedVerts(refShape, bodyVerts);
	refShape->GetTriangles(bodyTris);

	size_t changed = 0;
	for (auto* shape : shapes) {
		if (project.IsBaseShape(shape) || !ClippingFixer::IsEligibleForFix(*project.GetWorkNif(), shape))
			continue;

		std::vector<Vector3> live;
		project.GetMorphedVerts(shape, live);
		std::vector<Triangle> tris;
		shape->GetTriangles(tris);

		std::vector<Vector3> fixed = live;
		ClippingFixer::FixClipping(bodyVerts, bodyTris, fixed, tris, options);
		std::vector<float> weights = MaskOps::FixWeights(GetMesh(shape->name.get()));

		std::map<std::string, std::vector<Vector3>> deltas;
		for (auto& target : targets)
			GetSliderDeltas(shape, target, deltas[target]);

		std::map<std::string, TargetDataDiffs> updates;
		for (size_t v = 0; v < live.size() && v < fixed.size(); v++) {
			Vector3 correction = fixed[v] - live[v];
			if (v < weights.size())
				correction *= weights[v];
			if (correction.IsZero(true))
				continue;

			// Each slider takes the part of the push that matches how much it moves the vertex
			std::map<std::string, float> share;
			float sum = 0.0f;
			for (auto& target : targets) {
				float s = std::fabs(values.at(target)) * (v < deltas[target].size() ? deltas[target][v].length() : 0.0f);
				share[target] = s;
				sum += s;
			}
			if (sum <= 1e-6f) {
				// None of them moves it, so the slider with the largest value takes it all
				auto largest = std::max_element(targets.begin(), targets.end(), [&](const auto& a, const auto& b) { return std::fabs(values.at(a)) < std::fabs(values.at(b)); });
				share[*largest] = 1.0f;
				sum = 1.0f;
			}

			for (auto& target : targets) {
				if (share[target] <= 0.0f)
					continue;
				// A slider set low in the combination would need its morph changed many times over to take its part,
				// which shows as a spike when it's set high on its own: it takes at most twice its part
				const float value = values.at(target);
				const float divisor = std::copysign(std::max(std::fabs(value), 0.5f), value);
				Vector3 part = correction * (share[target] / sum) / divisor;
				updates[target][static_cast<uint16_t>(v)] = Mesh::TransformDiffNifToMesh(part);
			}
			changed++;
		}

		for (auto& update : updates) {
			if (update.second.empty())
				continue;
			wxLogMessage("Fix clipping: updated %zu vertices of '%s' for slider '%s' in the combination.", update.second.size(), shape->name.get(), update.first);
			project.UpdateMorphResult(shape, update.first, update.second);
			result.refresh |= RefreshFlags::Meshes | RefreshFlags::SliderData | RefreshFlags::PendingChanges;
		}
	}

	for (size_t i = 0; i < savedValues.size() && i < project.SliderCount(); i++)
		project.SliderValue(i) = savedValues[i];

	if (outChanged)
		*outChanged = changed;
	return result;
}

OpResult ProjectOperations::GetSliderDeltas(NiShape* shape, const std::string& sliderName, std::vector<Vector3>& outDeltas) {
	if (!shape)
		return OpResult::Fail("Shape doesn't exist.");
	if (!project.ValidSlider(sliderName))
		return OpResult::Fail("Slider '" + sliderName + "' doesn't exist.");

	outDeltas.assign(shape->GetNumVertices(), Vector3());
	project.GetSliderDiff(shape, sliderName, outDeltas);
	return OpResult();
}

OpResult ProjectOperations::SetSliderDeltas(NiShape* shape, const std::string& sliderName, const std::unordered_map<uint16_t, Vector3>& deltas, bool add) {
	std::vector<Vector3> current;
	OpResult result = GetSliderDeltas(shape, sliderName, current);
	if (!result.ok)
		return result;

	std::unordered_map<uint16_t, Vector3> updates;
	for (auto& delta : deltas) {
		if (delta.first >= current.size())
			return OpResult::Fail("Vertex " + std::to_string(delta.first) + " doesn't exist.");

		Vector3 change = add ? delta.second : delta.second - current[delta.first];
		if (!change.IsZero(true))
			updates[delta.first] = Mesh::TransformDiffNifToMesh(change);
	}

	if (updates.empty())
		return result;

	project.UpdateMorphResult(shape, sliderName, updates);
	result.refresh = RefreshFlags::Meshes | RefreshFlags::SliderData | RefreshFlags::PendingChanges;
	return result;
}

OpResult ProjectOperations::ScaleSliderDeltas(NiShape* shape, const std::string& sliderName, float factor) {
	if (!shape)
		return OpResult::Fail("Shape doesn't exist.");
	if (!project.ValidSlider(sliderName))
		return OpResult::Fail("Slider '" + sliderName + "' doesn't exist.");

	// Masked vertices keep their deltas, partly masked ones a share. UV morphs are scaled as a whole.
	size_t sliderIndex = 0;
	project.SliderIndexFromName(sliderName, sliderIndex);
	std::vector<float> weights = project.SliderUV(sliderIndex) ? std::vector<float>() : MaskOps::FixWeights(GetMesh(shape->name.get()));
	if (weights.empty())
		project.ScaleMorphResult(shape, sliderName, factor);
	else {
		std::vector<Vector3> deltas;
		GetSliderDeltas(shape, sliderName, deltas);
		TargetDataDiffs updates;
		for (size_t i = 0; i < deltas.size() && i < weights.size(); i++) {
			Vector3 change = deltas[i] * ((factor - 1.0f) * weights[i]);
			if (!change.IsZero(true))
				updates[static_cast<uint16_t>(i)] = Mesh::TransformDiffNifToMesh(change);
		}
		if (!updates.empty())
			project.UpdateMorphResult(shape, sliderName, updates);
	}

	OpResult result;
	result.refresh = RefreshFlags::Meshes | RefreshFlags::SliderData | RefreshFlags::PendingChanges;
	return result;
}

OpResult ProjectOperations::SmoothSliderDeltas(NiShape* shape, const std::string& sliderName, int iterations, float strength) {
	if (!shape)
		return OpResult::Fail("Shape doesn't exist.");
	if (project.IsBaseShape(shape))
		return OpResult::Fail("The morphs of the reference shape can't be smoothed.");
	if (!project.ValidSlider(sliderName))
		return OpResult::Fail("Slider '" + sliderName + "' doesn't exist.");

	OpResult result;
	if (!project.SmoothSliderDiff(shape, sliderName, iterations, strength))
		return result;
	result.refresh = RefreshFlags::Meshes | RefreshFlags::SliderData | RefreshFlags::PendingChanges;
	return result;
}

std::unique_ptr<EditSnapshot> ProjectOperations::CaptureSnapshot() {
	auto snapshot = std::make_unique<EditSnapshot>();
	snapshot->project = project.CaptureSnapshot();

	for (auto& shapeName : project.GetWorkNif()->GetShapeNames())
		if (Mesh* m = GetMesh(shapeName))
			snapshot->masks[shapeName] = MaskOps::GetMask(*m);

	return snapshot;
}

RefreshFlags ProjectOperations::RestoreSnapshot(const EditSnapshot& snapshot) {
	if (!snapshot.project)
		return RefreshFlags::None;

	project.RestoreSnapshot(*snapshot.project);

	// Slider edit mode refers to a slider that might not exist anymore
	editor.activeSlider.clear();
	editor.bEditSlider = false;

	return RefreshFlags::ShapeList | RefreshFlags::SliderSet | RefreshFlags::SliderValues | RefreshFlags::Meshes | RefreshFlags::SliderData
		| RefreshFlags::Anim | RefreshFlags::PendingChanges;
}

void ProjectOperations::RestoreMasks(const EditSnapshot& snapshot) {
	for (auto& mask : snapshot.masks)
		if (Mesh* m = GetMesh(mask.first))
			MaskOps::SetMask(*m, mask.second);
}

RefreshFlags ProjectOperations::SetPreviewPose(const PoseData& pose) {
	pose.ApplyToSkeleton(project.GetSkeleton());
	project.bPose = true;
	return RefreshFlags::Pose | RefreshFlags::Meshes;
}

RefreshFlags ProjectOperations::ClearPreviewPose() {
	project.bPose = false;
	return RefreshFlags::Pose | RefreshFlags::Meshes;
}

void ProjectOperations::ResetPose() {
	std::vector<std::string> bones;
	project.GetSkeleton().GetBoneNames(bones);

	for (const std::string& boneName : bones) {
		AnimBone* bone = project.GetSkeleton().GetBonePtr(boneName);
		if (!bone || bone->IsUnposed())
			continue;

		bone->poseRotVec = Vector3(0.0f, 0.0f, 0.0f);
		bone->poseTranVec = Vector3(0.0f, 0.0f, 0.0f);
		bone->poseScale = 1.0f;
		bone->UpdatePoseTransform();
	}
}

WeightBrushBones ProjectOperations::GetWeightBrushBones(const std::string& xMirrorBone) {
	WeightBrushBones bones;

	std::vector<std::string> normBones, notNormBones;
	GetNormalizeBones(&normBones, &notNormBones);

	const std::string& activeBone = editor.activeBone;
	bones.boneNames.push_back(activeBone);

	if (!xMirrorBone.empty()) {
		bones.boneNames.push_back(xMirrorBone);
		bones.xMirrorBone = true;
	}

	for (auto& bone : normBones) {
		if (bone != activeBone && bone != xMirrorBone) {
			bones.boneNames.push_back(bone);
			bones.spreadWeight = true;
		}
	}

	for (auto& bone : notNormBones) {
		if (bone == activeBone || bone == xMirrorBone)
			continue;

		if (bones.spreadWeight)
			bones.lockedBoneNames.push_back(bone);
		else
			bones.boneNames.push_back(bone);
	}

	return bones;
}

void ProjectOperations::UpdateShapeFromMesh(NiShape* shape) {
	if (Mesh* m = GetMesh(shape->name.get())) {
		project.UpdateShapeFromMesh(shape, m);
		return;
	}

	// Without a mesh, bake the live (slider-applied) vertices into the shape instead
	std::vector<Vector3> liveVerts;
	project.GetLiveVerts(shape, liveVerts);
	if (!liveVerts.empty())
		project.GetWorkNif()->SetVertsForShape(shape, liveVerts);
}

OpResult ProjectOperations::AnalyzeSlider(NiShape* shape, const std::string& sliderName, MeshAnalysis::MorphStats& outStats) {
	std::vector<Vector3> deltas;
	OpResult result = GetSliderDeltas(shape, sliderName, deltas);
	if (!result.ok)
		return result;

	std::vector<Triangle> tris;
	shape->GetTriangles(tris);
	outStats = MeshAnalysis::AnalyzeMorph(tris, deltas);
	return result;
}

OpResult ProjectOperations::AnalyzeClipping(NiShape* shape, MeshAnalysis::PenetrationStats& outStats, float nearDistance) {
	NiShape* baseShape = project.GetBaseShape();
	if (!baseShape)
		return OpResult::Fail("No reference shape is loaded.");
	if (!shape || shape == baseShape)
		return OpResult::Fail("Choose a shape other than the reference.");

	std::vector<Vector3> bodyVerts, outfitVerts;
	project.GetLiveVerts(baseShape, bodyVerts);
	project.GetLiveVerts(shape, outfitVerts);

	std::vector<Triangle> bodyTris;
	baseShape->GetTriangles(bodyTris);

	outStats = MeshAnalysis::AnalyzePenetration(outfitVerts, bodyVerts, bodyTris, nearDistance);
	return OpResult();
}

OpResult ProjectOperations::AnalyzeWeights(NiShape* shape, MeshAnalysis::WeightStats& outStats, int influenceLimit) {
	if (!shape)
		return OpResult::Fail("Shape doesn't exist.");

	AnimInfo& workAnim = *project.GetWorkAnim();
	std::string shapeName = shape->name.get();

	std::vector<const std::unordered_map<uint16_t, float>*> boneWeights;
	auto shapeBones = workAnim.shapeBones.find(shapeName);
	if (shapeBones != workAnim.shapeBones.end())
		for (auto& bone : shapeBones->second)
			boneWeights.push_back(workAnim.GetWeightsPtr(shapeName, bone));

	outStats = MeshAnalysis::AnalyzeWeights(shape->GetNumVertices(), boneWeights, influenceLimit);
	return OpResult();
}

void ProjectOperations::FillWeightColors(const std::string& bone, const std::vector<NiShape*>& shapes) {
	auto fillFromBone = [&](NiShape* shape) {
		Mesh* m = GetMesh(shape->name.get());
		if (!m)
			return;

		m->WeightFill(0.0f);
		if (auto weights = project.GetWorkAnim()->GetWeightsPtr(shape->name.get(), bone))
			for (auto& bw : *weights)
				m->weight[bw.first] = bw.second;

		m->QueueUpdate(Mesh::UpdateType::Weight);
	};

	for (auto& s : project.GetWorkNif()->GetShapes()) {
		if (Mesh* m = GetMesh(s->name.get())) {
			m->WeightFill(0.0f);
			m->QueueUpdate(Mesh::UpdateType::Weight);
		}
	}

	if (bone.empty())
		return;

	for (auto* shape : shapes)
		if (!project.IsBaseShape(shape))
			fillFromBone(shape);

	// The weights of the reference are always shown, for comparison
	if (NiShape* baseShape = project.GetBaseShape())
		fillFromBone(baseShape);
}

OpResult ProjectOperations::LoadReference(const ReferenceSource& source, std::vector<std::string>* outAddOnSliders) {
	if (source.file.empty())
		return OpResult::Fail("No reference file was given.");

	wxString ext = wxFileName(wxString::FromUTF8(source.file)).GetExt().Lower();

	int err = 0;
	if (ext == "nif")
		err = project.LoadReferenceNif(source.file, source.shape, source.mergeSliders, source.mergeZaps);
	else if (!source.set.empty())
		err = project.LoadReference(source.file, source.set, source.shape, source.mergeSliders, source.mergeZaps, source.appendNewSliders);
	else
		err = project.LoadReferenceTemplate(source.file, source.set, source.shape, source.loadAll, source.mergeSliders, source.mergeZaps, source.appendNewSliders);

	if (err)
		return OpResult::Fail("Loading the reference failed with error " + std::to_string(err) + ".");

	if (source.loadAddOns && ext != "nif") {
		std::vector<std::string> addOnSliders = LoadReferenceAddOns();
		if (outAddOnSliders)
			*outAddOnSliders = std::move(addOnSliders);
	}

	project.SetTextures();

	OpResult result;
	result.refresh = RefreshFlags::ShapeList | RefreshFlags::SliderSet | RefreshFlags::SliderValues | RefreshFlags::Meshes | RefreshFlags::Anim
		| RefreshFlags::PendingChanges;
	return result;
}

std::vector<std::string> ProjectOperations::LoadReferenceAddOns() {
	std::vector<std::string> addOnSliders = project.LoadReferenceAddOns();

	// An add-on of an outfit conforms only the new sliders, the others are its base project's
	if (!addOnSliders.empty() && project.activeSet.IsAddOn())
		for (size_t i = 0; i < project.SliderCount(); i++)
			project.SliderShow(i) = std::find(addOnSliders.begin(), addOnSliders.end(), project.GetSliderName(i)) != addOnSliders.end();

	return addOnSliders;
}

OpResult ProjectOperations::AddProject(const std::string& file, const std::string& set, bool appendNewSliders) {
	int err = project.AddFromSliderSet(file, set, false, appendNewSliders);
	if (err)
		return OpResult::Fail("Adding the project failed with error " + std::to_string(err) + ".");

	project.SetTextures();

	OpResult result;
	result.refresh = RefreshFlags::ShapeList | RefreshFlags::SliderSet | RefreshFlags::SliderValues | RefreshFlags::Meshes | RefreshFlags::Anim
		| RefreshFlags::PendingChanges;
	return result;
}

OpResult ProjectOperations::SaveProject(const SaveProjectOptions& options) {
	if (options.sliderSetFile.empty() || options.outputFileName.empty())
		return OpResult::Fail("A slider set file and an output file name are needed to save.");

	if (!options.sfMorphTargetShape.empty() && !project.GetWorkNif()->FindBlockByName<NiShape>(options.sfMorphTargetShape))
		wxLogWarning("Starfield morph target shape '%s' not found in the project.", options.sfMorphTargetShape);

	std::string error = project.Save(wxFileName(wxString::FromUTF8(options.sliderSetFile)),
									 wxString::FromUTF8(options.displayName),
									 wxString::FromUTF8(options.shapeDataFolder),
									 wxString::FromUTF8(options.shapeDataFile),
									 wxString::FromUTF8(options.outputDataPath),
									 wxString::FromUTF8(options.outputFileName),
									 options.genWeights,
									 options.copyReference,
									 project.bPreventMorphFile,
									 project.bKeepZappedShapes,
									 wxString::FromUTF8(options.sfMorphPath),
									 wxString::FromUTF8(options.sfMorphTargetShape));

	if (!error.empty())
		return OpResult::Fail(error);

	return OpResult();
}

OpResult ProjectOperations::ExportFile(const std::string& fileName, const ExportOptions& options) {
	wxString ext = wxFileName(wxString::FromUTF8(fileName)).GetExt().Lower();

	std::vector<NiShape*> shapes;
	for (auto* s : project.GetWorkNif()->GetShapes()) {
		if (!options.shapes.empty()) {
			if (std::find(options.shapes.begin(), options.shapes.end(), s->name.get()) != options.shapes.end())
				shapes.push_back(s);
		}
		else if (options.withReference || !project.IsBaseShape(s))
			shapes.push_back(s);
	}

	if (shapes.size() < options.shapes.size())
		return OpResult::Fail("Some of the shapes to export don't exist.");

	const wxString folder = wxFileName(wxString::FromUTF8(fileName)).GetPath();
	if (!folder.empty() && !wxFileName::DirExists(folder) && !wxFileName::Mkdir(folder, wxS_DIR_DEFAULT, wxPATH_MKDIR_FULL))
		return OpResult::Fail("The folder '" + std::string(folder.ToUTF8().data()) + "' couldn't be created.");

	int err = 0;
	if (ext == "nif" && !options.shapes.empty()) {
		// Like Export Selected Shapes in the window
		err = project.ExportShapeNIF(fileName, options.shapes);
	}
	else if (ext == "nif") {
		// Writes the live mesh positions and normals, the same as the window
		std::vector<Mesh*> shapeMeshes;
		for (auto* s : shapes)
			if (Mesh* m = GetMesh(s->name.get()))
				shapeMeshes.push_back(m);

		err = project.ExportNIF(fileName, shapeMeshes, options.withReference);
	}
	else if (ext == "obj")
		err = project.ExportOBJ(fileName, shapes, options.global);
	else if (ext == "fbx") {
#ifdef USE_FBXSDK
		err = project.ExportFBX(fileName, shapes, options.global);
#else
		return OpResult::Fail("FBX export isn't available in this build.");
#endif
	}
	else if (ext == "osd")
		err = project.SaveSliderData(fileName) ? 0 : 1;
	else if (ext == "tri" && options.headTri) {
		if (shapes.size() != 1)
			return OpResult::Fail("A head TRI file is written for one shape.");
		err = project.WriteHeadTRI(shapes.front(), fileName) ? 0 : 1;
	}
	else if (ext == "tri")
		err = project.WriteMorphTRI(fileName) ? 0 : 1;
	else
		return OpResult::Fail("Files with the extension '" + std::string(ext.ToUTF8().data()) + "' can't be exported.");

	if (err)
		return OpResult::Fail("Exporting '" + fileName + "' failed with error " + std::to_string(err) + ".");

	return OpResult();
}

OpResult ProjectOperations::ShowHeatmap(NiShape* shape, const std::vector<float>& values, float minValue, float maxValue) {
	if (!shape)
		return OpResult::Fail("Shape doesn't exist.");

	Mesh* m = GetMesh(shape->name.get());
	if (!m || !m->vcolors)
		return OpResult::Fail("The shape has no mesh to color.");
	if (static_cast<int>(values.size()) != m->nVerts)
		return OpResult::Fail("There has to be one value per vertex.");

	const float range = maxValue - minValue;
	for (int i = 0; i < m->nVerts; i++) {
		if (values[i] == FLT_MAX)
			m->vcolors[i] = Vector3(0.5f, 0.5f, 0.5f);
		else
			m->vcolors[i] = MeshAnalysis::HeatmapColor(range > 0.0f ? (values[i] - minValue) / range : 0.0f);

		if (m->valpha)
			m->valpha[i] = 1.0f;
	}

	m->overrideVertexColors = true;
	m->QueueUpdate(Mesh::UpdateType::VertexColors);
	m->QueueUpdate(Mesh::UpdateType::VertexAlpha);

	OpResult result;
	result.refresh = RefreshFlags::Shaders;
	return result;
}

namespace {
// A project loaded next to the open one, unattended. Both share the skeleton, so it isn't loaded again, the bones in it
// stay where they are, and the ones this project uses are released at the end.
struct SecondProject {
	OutfitProject project;

	explicit SecondProject(AnimSkeleton& skeleton)
		: project(skeleton, nullptr, false) {
		project.GetWorkAnim()->keepKnownBones = true;
	}
	~SecondProject() { project.GetWorkAnim()->Clear(); }
};
} // namespace

OpResult ProjectOperations::CompareToProject(const std::string& file,
											 const std::string& set,
											 const std::map<std::string, std::string>& shapeMap,
											 ProjectComparison& outComparison) {
	outComparison = ProjectComparison();

	SecondProject second(project.GetSkeleton());
	OutfitProject& other = second.project;

	// A project from another BodySlide folder has its ShapeData next to its SliderSets
	std::string shapeDataPath;
	wxFileName fileName(wxString::FromUTF8(file));
	if (fileName.GetDirCount() > 0 && fileName.GetDirs().Last().IsSameAs("SliderSets", false)) {
		fileName.RemoveLastDir();
		fileName.AppendDir("ShapeData");
		shapeDataPath = fileName.GetPath().ToUTF8().data();
	}

	if (int err = other.LoadFromSliderSet(file, set, nullptr, shapeDataPath))
		return OpResult::Fail("Loading '" + set + "' from '" + file + "' failed with error " + std::to_string(err) + ".");

	std::set<std::string> sliderNames;
	for (size_t i = 0; i < project.SliderCount(); i++)
		if (!project.SliderUV(i))
			sliderNames.insert(project.GetSliderName(i));
	for (size_t i = 0; i < other.SliderCount(); i++)
		if (!other.SliderUV(i))
			sliderNames.insert(other.GetSliderName(i));

	for (auto* shape : project.GetWorkNif()->GetShapes()) {
		if (project.IsBaseShape(shape))
			continue;

		std::string shapeName = shape->name.get();
		auto mapped = shapeMap.find(shapeName);
		std::string otherName = mapped != shapeMap.end() ? mapped->second : shapeName;

		NiShape* otherShape = other.GetWorkNif()->FindBlockByName<NiShape>(otherName);
		if (!otherShape) {
			outComparison.skippedShapes.emplace_back(shapeName, "no shape '" + otherName + "' in the other project");
			continue;
		}

		const size_t vertexCount = shape->GetNumVertices();
		if (otherShape->GetNumVertices() != vertexCount) {
			outComparison.skippedShapes.emplace_back(shapeName, "different vertex count");
			continue;
		}

		for (auto& sliderName : sliderNames) {
			std::vector<Vector3> here(vertexCount), there(vertexCount);
			bool hasHere = project.ValidSlider(sliderName);
			bool hasThere = other.ValidSlider(sliderName);
			if (hasHere)
				project.GetSliderDiff(shape, sliderName, here);
			if (hasThere)
				other.GetSliderDiff(otherShape, sliderName, there);

			ProjectComparison::SliderDifference difference;
			difference.shape = shapeName;
			difference.slider = sliderName;
			difference.onlyHere = !hasThere;
			difference.onlyThere = !hasHere;
			difference.deltas = MeshAnalysis::CompareDeltas(here, there);
			outComparison.sliders.push_back(difference);
		}

		AnimInfo& hereAnim = *project.GetWorkAnim();
		AnimInfo& thereAnim = *other.GetWorkAnim();
		std::set<std::string> bones;
		if (auto it = hereAnim.shapeBones.find(shapeName); it != hereAnim.shapeBones.end())
			bones.insert(it->second.begin(), it->second.end());
		if (auto it = thereAnim.shapeBones.find(otherName); it != thereAnim.shapeBones.end())
			bones.insert(it->second.begin(), it->second.end());

		for (auto& bone : bones) {
			auto hereWeights = hereAnim.GetWeightsPtr(shapeName, bone);
			auto thereWeights = thereAnim.GetWeightsPtr(otherName, bone);

			std::set<uint16_t> vertices;
			if (hereWeights)
				for (auto& w : *hereWeights)
					vertices.insert(w.first);
			if (thereWeights)
				for (auto& w : *thereWeights)
					vertices.insert(w.first);

			if (vertices.empty())
				continue;

			auto weightOf = [](const std::unordered_map<uint16_t, float>* weights, uint16_t v) {
				if (!weights)
					return 0.0f;
				auto it = weights->find(v);
				return it != weights->end() ? it->second : 0.0f;
			};

			ProjectComparison::WeightDifference difference;
			difference.shape = shapeName;
			difference.bone = bone;
			difference.vertices = vertices.size();

			double sum = 0.0;
			for (uint16_t v : vertices) {
				float error = std::fabs(weightOf(hereWeights, v) - weightOf(thereWeights, v));
				sum += error;
				difference.maxError = std::max(difference.maxError, error);
			}
			difference.meanError = static_cast<float>(sum / static_cast<double>(vertices.size()));
			outComparison.weights.push_back(difference);
		}
	}

	return OpResult();
}

ZapSource ProjectOperations::CaptureZaps(OutfitProject& fromProject, NiShape* shape, const std::vector<std::string>& sliderNames) {
	ZapSource source;
	if (!shape)
		return source;

	source.shapeName = shape->name.get();
	fromProject.GetWorkNif()->GetVertsForShape(shape, source.verts);
	shape->GetTriangles(source.tris);

	for (size_t i = 0; i < fromProject.SliderCount(); i++) {
		SliderData& slider = fromProject.activeSet[i];
		if (!slider.bZap)
			continue;
		if (!sliderNames.empty() && std::find(sliderNames.begin(), sliderNames.end(), slider.name) == sliderNames.end())
			continue;

		ZapSource::Zap zap;
		zap.zapped = fromProject.GetZappedVertices(shape, slider.name);
		if (std::find(zap.zapped.begin(), zap.zapped.end(), true) == zap.zapped.end())
			continue;

		zap.defSmallValue = slider.defSmallValue;
		zap.defBigValue = slider.defBigValue;
		zap.hidden = slider.bHidden;
		source.zaps[slider.name] = std::move(zap);
	}

	return source;
}

OpResult ProjectOperations::CaptureZapsFromProject(const std::string& file,
												   const std::string& set,
												   const std::string& shapeName,
												   const std::vector<std::string>& sliderNames,
												   ZapSource& outSource) {
	SecondProject second(project.GetSkeleton());
	OutfitProject& other = second.project;

	std::string shapeDataPath;
	wxFileName fileName(wxString::FromUTF8(file));
	if (fileName.GetDirCount() > 0 && fileName.GetDirs().Last().IsSameAs("SliderSets", false)) {
		fileName.RemoveLastDir();
		fileName.AppendDir("ShapeData");
		shapeDataPath = fileName.GetPath().ToUTF8().data();
	}

	if (int err = other.LoadFromSliderSet(file, set, nullptr, shapeDataPath))
		return OpResult::Fail("Loading '" + set + "' from '" + file + "' failed with error " + std::to_string(err) + ".");

	NiShape* shape = other.GetWorkNif()->FindBlockByName<NiShape>(shapeName);
	if (!shape)
		shape = other.GetWorkNif()->FindBlockByName<NiShape>(other.activeSet.TargetToShape(shapeName));
	if (!shape)
		return OpResult::Fail("'" + set + "' has no shape or target '" + shapeName + "'.");

	for (auto& name : sliderNames) {
		size_t index = 0;
		if (!other.SliderIndexFromName(name, index) || !other.SliderZap(index))
			return OpResult::Fail("'" + set + "' has no zap slider '" + name + "'.");
	}

	outSource = CaptureZaps(other, shape, sliderNames);
	return OpResult();
}

OpResult ProjectOperations::ApplyZaps(const ZapSource& source, NiShape* target, float maxDistance, std::vector<ZapTransfer>& outTransfers) {
	outTransfers.clear();
	if (!target)
		return OpResult::Fail("Shape doesn't exist.");

	OpResult result;
	if (source.zaps.empty())
		return result;

	std::vector<Vector3> verts;
	project.GetWorkNif()->GetVertsForShape(target, verts);
	auto closest = MeshAnalysis::ClosestSurfacePoints(source.verts, source.tris, verts, maxDistance);

	// The source vertex each target vertex takes its zaps from: the corner of the closest triangle nearest to it
	std::vector<int> nearest(verts.size(), -1);
	for (size_t v = 0; v < verts.size(); v++) {
		const MeshAnalysis::SurfacePoint& sp = closest[v];
		if (sp.triangle < 0)
			continue;

		const Triangle& t = source.tris[sp.triangle];
		if (sp.u >= sp.v && sp.u >= sp.w)
			nearest[v] = t.p1;
		else if (sp.v >= sp.w)
			nearest[v] = t.p2;
		else
			nearest[v] = t.p3;
	}

	for (auto& zap : source.zaps) {
		ZapTransfer transfer;
		transfer.slider = zap.first;
		transfer.sourceZapped = static_cast<size_t>(std::count(zap.second.zapped.begin(), zap.second.zapped.end(), true));

		size_t index = 0;
		if (!project.SliderIndexFromName(zap.first, index)) {
			index = project.activeSet.CreateSlider(zap.first);
			project.activeSet[index].bZap = true;
			project.activeSet[index].defSmallValue = zap.second.defSmallValue;
			project.activeSet[index].defBigValue = zap.second.defBigValue;
			project.activeSet[index].bHidden = zap.second.hidden;
			transfer.created = true;
			result.refresh |= RefreshFlags::SliderSet;
		}
		else if (!project.SliderZap(index))
			return OpResult::Fail("Slider '" + zap.first + "' isn't a zap slider here.");

		std::vector<bool> zapped(verts.size(), false);
		for (size_t v = 0; v < verts.size(); v++) {
			if (nearest[v] >= 0 && static_cast<size_t>(nearest[v]) < zap.second.zapped.size() && zap.second.zapped[nearest[v]]) {
				zapped[v] = true;
				transfer.zapped++;
			}
		}

		project.SetZappedVertices(target, zap.first, zapped);
		outTransfers.push_back(transfer);
	}

	result.refresh |= RefreshFlags::SliderData | RefreshFlags::Meshes | RefreshFlags::PendingChanges;
	return result;
}
