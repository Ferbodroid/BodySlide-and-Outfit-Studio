/*
BodySlide and Outfit Studio
See the included LICENSE file
*/

#include "SliderTransfer.h"

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <set>

using namespace nifly;

namespace MeshAnalysis {

namespace {
// A planar fan is sufficient. Reject collapsed and nearly collinear fans.
bool HasArea(const std::vector<Vector3>& points, const Vector3& origin = {}) {
	Vector3 longest;
	for (const auto& point : points) {
		const auto offset = point - origin;
		if (offset.length2() > longest.length2())
			longest = offset;
	}
	const float limit = longest.length2() * 0.001f;
	for (const auto& point : points)
		if (longest.cross(point - origin).length() > limit)
			return true;
	return false;
}
} // namespace

std::vector<int> DetectTransferAnchors(const std::vector<Vector3>& source, const std::vector<Vector3>& target, bool paired) {
	std::vector<int> anchors;
	for (int side = 0; side < (paired ? 2 : 1); side++) {
		auto onSide = [paired, side](const Vector3& v) { return !paired || (side == 0 ? v.x < -EPSILON : v.x > EPSILON); };
		Vector3 mean;
		size_t count = 0;
		for (auto& v : target)
			if (onSide(v)) {
				mean += v;
				count++;
			}
		if (!count)
			return {};
		mean /= static_cast<float>(count);
		float best = FLT_MAX;
		int id = -1;
		for (size_t i = 0; i < source.size(); i++) {
			if (!onSide(source[i]))
				continue;
			float distance = (source[i] - mean).length2();
			if (distance < best) {
				best = distance;
				id = static_cast<int>(i);
			}
		}
		if (id < 0)
			return {};
		anchors.push_back(id);
	}
	return anchors;
}

bool AssignTransferParts(const std::vector<Vector3>& target,
						 const std::vector<Triangle>& triangles,
						 const std::vector<Vector3>& pivots,
						 std::vector<size_t>& owner,
						 std::vector<size_t>* selectionCounts) {
	// Welding hashes positions into signed integer cells of width 0.0001.
	auto invalid = [](const Vector3& p) { return !(std::abs(p.x) < 9e14f && std::abs(p.y) < 9e14f && std::abs(p.z) < 9e14f); };
	if (target.empty() || pivots.empty() || pivots.size() > 2 || std::any_of(target.begin(), target.end(), invalid) || std::any_of(pivots.begin(), pivots.end(), invalid))
		return false;
	owner.assign(target.size(), 0);
	if (pivots.size() == 2) {
		int count = 0;
		auto parts = ConnectedParts(target, triangles, 0.0001f, nullptr, &count);
		std::vector<Vector3> sums(count);
		std::vector<int> sizes(count);
		for (size_t i = 0; i < target.size(); i++) {
			sums[parts[i]] += target[i];
			sizes[parts[i]]++;
		}
		const auto mid = (pivots[0] + pivots[1]) * 0.5f;
		const auto axis = pivots[1] - pivots[0];
		for (size_t i = 0; i < target.size(); i++) {
			int k = parts[i];
			owner[i] = (sums[k] - mid * static_cast<float>(sizes[k])).dot(axis) > 0 ? 1 : 0;
		}
	}
	// Keep connectivity local to each NIF shape. Only coverage spans the selection.
	if (selectionCounts) {
		if (selectionCounts->size() != pivots.size())
			return false;
		for (size_t group : owner)
			++(*selectionCounts)[group];
		return true;
	}
	return pivots.size() == 1 || (std::find(owner.begin(), owner.end(), 0) != owner.end() && std::find(owner.begin(), owner.end(), 1) != owner.end());
}

Vector3 RigidMotion::Delta(const Vector3& point) const {
	const auto offset = point - pivot;
	return movement + (turn.Apply(offset) - offset);
}

bool TransferChanges(const std::vector<Vector3>& points,
					 const std::vector<size_t>& groups,
					 const std::vector<RigidMotion>& motions,
					 const MatTransform& toLocal,
					 const std::vector<Vector3>& previous,
					 bool replace,
					 double& rms,
					 std::vector<size_t>& clearedGroups,
					 std::unordered_map<uint16_t, Vector3>* changes) {
	rms = 0;
	clearedGroups.clear();
	if (changes)
		changes->clear();
	if (points.empty() || points.size() > UINT16_MAX || groups.size() != points.size() || previous.size() != points.size())
		return false;
	if (motions.empty() || motions.size() > 2)
		return false;
	std::array<bool, 2> moved{}, changed{};
	std::unordered_map<uint16_t, Vector3> pending;
	double sum = 0;
	for (size_t i = 0; i < points.size(); i++) {
		if (groups[i] >= motions.size() || (!replace && !previous[i].IsZero()))
			return false;
		auto delta = toLocal.ApplyTransformToDiff(motions[groups[i]].Delta(points[i]));
		auto diff = delta - previous[i];
		if (!std::isfinite(diff.length2()))
			return false;
		moved[groups[i]] |= !delta.IsZero(true);
		if (!diff.IsZero(true)) {
			changed[groups[i]] = true;
			if (changes)
				pending.emplace(static_cast<uint16_t>(i), diff);
		}
		sum += diff.length2();
	}
	rms = std::sqrt(sum / points.size());
	for (size_t k = 0; k < motions.size(); ++k)
		if (changed[k] && !moved[k])
			clearedGroups.push_back(k);
	if (changes)
		changes->swap(pending);
	return changed[0] || changed[1];
}

bool FitTransfer(const std::vector<Vector3>& body,
				 const std::vector<Triangle>& surface,
				 const std::vector<Vector3>& delta,
				 const std::vector<int>& anchors,
				 TransferMode mode,
				 bool master,
				 std::vector<RigidMotion>& motions) {
	return TransferSource(body, surface, anchors, master).Fit(delta, mode, motions);
}

bool TransferSource::Fit(const std::vector<Vector3>& delta, TransferMode mode, std::vector<RigidMotion>& motions) {
	motions.clear();
	if (delta.size() != body.size() || std::any_of(delta.begin(), delta.end(), [](const Vector3& v) { return !std::isfinite(v.length2()); }))
		return false;

	// Stationary sliders skip Fit entirely, so prepare only on the first moving one.
	if (neighbors.empty() && groups.empty()) {
		if (anchors.empty() || anchors.size() > 2 || std::any_of(body.begin(), body.end(), [](const Vector3& v) { return !std::isfinite(v.length2()); }))
			return false;
		std::vector<Vector3> pivots;
		for (int a : anchors) {
			if (a < 0 || static_cast<size_t>(a) >= body.size())
				return false;
			pivots.push_back(body[a]);
		}
		if (pivots.size() == 2 && (pivots[0] - pivots[1]).IsZero())
			return false;
		if (master) {
			std::vector<size_t> owners;
			if (!AssignTransferParts(body, surface, pivots, owners))
				return false;
			groups.swap(owners);
		}
		else
			neighbors = Neighbors(body.size(), surface);
	}

	if (master) {
		// A manual master describes one whole rigid movement per side, including artistic offsets.
		for (size_t k = 0; k < anchors.size(); k++) {
			RigidMotion motion;
			std::vector<Vector3> from, to;
			bool stationary = true;
			double sum[3]{};
			for (size_t i = 0; i < body.size(); i++) {
				if (groups[i] != k)
					continue;
				from.push_back(body[i]);
				to.push_back(body[i] + delta[i]);
				stationary &= delta[i].IsZero();
				sum[0] += delta[i].x;
				sum[1] += delta[i].y;
				sum[2] += delta[i].z;
			}
			motion.fit.samples = from.size();
			if (mode == TransferMode::Move || stationary) {
				motion.movement = Vector3(float(sum[0] / from.size()), float(sum[1] / from.size()), float(sum[2] / from.size()));
			}
			else {
				if (!HasArea(from, from.front()) || !HasArea(to, to.front()))
					return false;
				motion.turn = BestFitTransform(from, to, nullptr, allowScale);
				motion.pivot = body[anchors[k]];
				motion.movement = motion.turn.Apply(motion.pivot) - motion.pivot;
				motion.turn.translation = Vector3();
			}
			for (size_t i = 0; i < from.size(); i++) {
				double error = (from[i] + motion.Delta(from[i]) - to[i]).length();
				if (!std::isfinite(error))
					return false;
				motion.fit.motionRms += (to[i] - from[i]).length2();
				motion.fit.rms += error * error;
				motion.fit.maximum = std::max(motion.fit.maximum, error);
			}
			motion.fit.motionRms = std::sqrt(motion.fit.motionRms / from.size());
			motion.fit.rms = std::sqrt(motion.fit.rms / from.size());
			motions.push_back(motion);
		}
		return true;
	}

	for (int a : anchors) {
		std::set<int> patch{a};
		std::vector<int> frontier{a};
		std::vector<Vector3> from, to;
		bool stationary = delta[a].IsZero();
		for (int ring = 1;; ring++) {
			std::vector<int> next;
			for (int v : frontier)
				for (int n : neighbors[v])
					if (patch.insert(n).second) {
						next.push_back(n);
						stationary &= delta[n].IsZero();
						from.push_back(body[n] - body[a]);
						to.push_back((body[n] - body[a]) + (delta[n] - delta[a]));
					}
			if (mode == TransferMode::Move || (HasArea(from) && HasArea(to)))
				break;
			if (next.empty() || ring >= 3)
				return false;
			frontier.swap(next);
		}

		SimilarityTransform fit;
		const size_t count = from.size();
		if (mode != TransferMode::Move && !stationary) {
			from.emplace_back();
			to.emplace_back();
			// Opposite pairs force both centroids to zero without changing the anchored objective.
			if (mode == TransferMode::Anchored)
				for (size_t i = 0; i < count; i++) {
					from.push_back(from[i] * -1.0f);
					to.push_back(to[i] * -1.0f);
				}
			fit = BestFitTransform(from, to, nullptr, allowScale);
			if (mode == TransferMode::Anchored)
				fit.translation = Vector3();
		}
		TransferFit stats;
		// The centroid fit includes the anchor sample and its translation residual.
		stats.samples = mode == TransferMode::Centroid && !stationary ? count + 1 : count;
		for (size_t i = 0; i < stats.samples; i++) {
			double error = (fit.Apply(from[i]) - to[i]).length();
			if (!std::isfinite(error))
				return false;
			stats.motionRms += (to[i] - from[i] + delta[a]).length2();
			stats.rms += error * error;
			stats.maximum = std::max(stats.maximum, error);
		}
		if (stats.samples) {
			stats.rms = std::sqrt(stats.rms / stats.samples);
			stats.motionRms = std::sqrt(stats.motionRms / stats.samples);
		}
		const auto movement = delta[a] + fit.translation;
		fit.translation = Vector3();
		motions.push_back({body[a], movement, fit, stats});
	}
	return true;
}

bool TransferRigidSlider(const std::vector<Vector3>& body,
						 const std::vector<Triangle>& surface,
						 const std::vector<Vector3>& delta,
						 const std::vector<int>& anchors,
						 const std::vector<Vector3>& target,
						 const std::vector<Triangle>& triangles,
						 TransferMode mode,
						 std::vector<Vector3>& desired,
						 std::vector<TransferFit>& fits) {
	desired.clear();
	fits.clear();
	std::vector<RigidMotion> motions;
	if (!FitTransfer(body, surface, delta, anchors, mode, false, motions))
		return false;
	std::vector<Vector3> pivots;
	for (auto& motion : motions) {
		pivots.push_back(motion.pivot);
		fits.push_back(motion.fit);
	}
	std::vector<size_t> owner;
	if (!AssignTransferParts(target, triangles, pivots, owner))
		return false;
	for (size_t i = 0; i < target.size(); i++) {
		size_t k = owner[i];
		Vector3 d = motions[k].Delta(target[i]);
		if (!std::isfinite(d.length()))
			return false;
		desired.push_back(d);
		fits[k].assigned++;
	}
	return fits.size() == 1 || (fits[0].assigned && fits[1].assigned);
}
} // namespace MeshAnalysis
