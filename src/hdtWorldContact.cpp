#include "hdtWorldContact.h"

#include "hdtConvertNi.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <utility>
#include <vector>

namespace hdt
{
	namespace
	{
		constexpr int kMaxPicksPerFrame = 96;
		constexpr float kMaxSystemDistance = 2000.0f;
		constexpr float kPlaneMaxAge = 0.35f;
		constexpr float kReprobeBase = 0.20f;
		constexpr float kReprobeSpread = 0.10f;
		constexpr float kFixedPlaneMaxAge = 30.0f;
		constexpr float kFixedReprobeBase = 1.0f;
		constexpr float kFixedReprobeSpread = 0.5f;
		constexpr float kFixedPlaneLateralReach = 48.0f;
		constexpr float kProximityReach = 8.0f;
		constexpr float kProximityBase = 2.0f;
		constexpr int kProximityRays = 6;
		constexpr float kSamePlaneDot = 0.98f;
		constexpr float kSamePlaneOffset = 1.5f;
		constexpr float kSharePlaneReach = 40.0f;
		constexpr float kSegmentMovingInterval = 0.4f;
		constexpr float kSegmentIdleInterval = 3.0f;
		constexpr float kSegmentJitter = 0.3f;
		constexpr float kSegmentMinMotion = 0.5f;
		constexpr float kSegmentMaxLength = 200.0f;
		constexpr float kMinMotion = 0.14f;
		constexpr float kRecoverMinDistance = 6.0f;
		constexpr float kMaxMotion = 200.0f;
		constexpr float kFloorLift = 30.0f;
		constexpr float kFloorDrop = 300.0f;
		constexpr float kFloorMinNormalZ = 0.5f;
		constexpr int kMaxSkippedHits = 8;
		constexpr float kProbeEpsilon = 0.0001f;
		constexpr std::size_t kMaxCachedVisibility = 64;
		constexpr float kPlaneReach = 300.0f;
		constexpr float kRestSlack = 4.0f;
		// hkpAllRayHitCollector keeps this many hits inline; a result of this size may have been cut off.
		constexpr std::int32_t kCollectorCapacity = 8;

		bool isSolidLayer(RE::COL_LAYER layer)
		{
			using L = RE::COL_LAYER;
			switch (layer) {
			case L::kStatic:
			case L::kAnimStatic:
			case L::kTransparent:
			case L::kClutter:
			case L::kWeapon:
			case L::kTrees:
			case L::kProps:
			case L::kTerrain:
			case L::kTrap:
			case L::kGround:
			case L::kDebrisSmall:
			case L::kDebrisLarge:
			case L::kTransparentSmall:
			case L::kTransparentSmallAnim:
				return true;
			default:
				return false;
			}
		}

		bool isSolidRoot(const RE::hkpCollidable& root)
		{
			const auto& filter = root.broadPhaseHandle.collisionFilterInfo;
			return root.broadPhaseHandle.type == static_cast<int>(RE::hkpWorldObject::BroadPhaseType::kEntity) &&
			       !(filter.filter & RE::CFilter::Flags::kNoCollision) &&
			       isSolidLayer(static_cast<RE::COL_LAYER>(filter.filter & RE::CFilter::Flags::kLayerMask));
		}

		using VisibilityCache = std::vector<std::pair<const RE::hkpCollidable*, bool>>;

		bool isVisibleSolid(const RE::hkpCollidable& root, VisibilityCache& cache)
		{
			for (const auto& entry : cache) {
				if (entry.first == &root) {
					return entry.second;
				}
			}
			bool visible = true;
			auto* ref = RE::TESHavokUtilities::FindCollidableRef(root);
			for (auto* node = ref ? ref->Get3D() : nullptr; node; node = node->parent) {
				if (node->GetAppCulled()) {
					visible = false;
					break;
				}
			}
			if (cache.size() < kMaxCachedVisibility) {
				cache.emplace_back(&root, visible);
			}
			return visible;
		}

		struct Hit
		{
			btVector3 point;
			btVector3 normal;
			bool fixed = false;
			bool leaving = false;
		};

		bool isFixedBody(const RE::hkpCollidable& root)
		{
			const auto* entity = root.GetOwner<RE::hkpEntity>();
			return entity && entity->motion.type.get() == RE::hkpMotion::MotionType::kFixed;
		}

		bool castSolid(RE::bhkWorld& world, const btVector3& from, const btVector3& to, VisibilityCache& visibility, int& picks, Hit& out)
		{
			const float havokScale = RE::bhkWorld::GetWorldScale();
			const btVector3 delta = to - from;
			const float length = delta.length();
			if (length < kProbeEpsilon) {
				return false;
			}
			const float epsilon = std::clamp(kProbeEpsilon / length, 0.000001f, 0.001f);
			float offset = 0.0f;
			for (int pass = 0; pass < kMaxSkippedHits; ++pass) {
				RE::bhkPickData pick{};
				RE::hkpAllRayHitCollector collector;
				pick.allRayHitCollector = &collector;
				pick.rayOutput.Reset();
				const btVector3 start = from + delta * offset;
				pick.rayInput.from = RE::hkVector4(convertBt(start * havokScale));
				pick.rayInput.to = RE::hkVector4(convertBt(to * havokScale));
				pick.ray = pick.rayInput.to - pick.rayInput.from;
				pick.rayInput.enableShapeCollectionFilter = true;
				pick.rayInput.filterInfo.SetCollisionLayer(RE::COL_LAYER::kClutter);
				--picks;
				world.PickObject(pick);

				const std::int32_t found = collector.hits.size();
				std::array<const RE::hkpWorldRayCastOutput*, kCollectorCapacity> order{};
				std::int32_t count = 0;
				for (std::int32_t i = 0; i < found && count < kCollectorCapacity; ++i) {
					if (collector.hits[i].HasHit()) {
						order[count++] = &collector.hits[i];
					}
				}
				std::sort(order.begin(), order.begin() + count, [](const auto* a, const auto* b) { return a->hitFraction < b->hitFraction; });
				float farthest = offset;
				for (std::int32_t i = 0; i < count; ++i) {
					const auto& entry = *order[i];
					const float hit = offset + (1.0f - offset) * entry.hitFraction;
					farthest = std::max(farthest, hit);
					if (!isSolidRoot(*entry.rootCollidable) || !isVisibleSolid(*entry.rootCollidable, visibility)) {
						continue;
					}
					alignas(16) float values[4];
					_mm_store_ps(values, entry.normal.quad);
					btVector3 normal(values[0], values[1], values[2]);
					if (normal.length2() < 0.5f) {
						return false;
					}
					normal.normalize();
					out.leaving = normal.dot(delta) > 0.0f;
					if (out.leaving) {
						normal = -normal;
					}
					out.point = from + delta * hit;
					out.normal = normal;
					out.fixed = isFixedBody(*entry.rootCollidable);
					return true;
				}
				if (found < kCollectorCapacity) {
					return false;
				}
				offset = std::max(farthest + epsilon, offset + epsilon);
				if (offset >= 1.0f) {
					break;
				}
			}
			return false;
		}

		bool restBehind(const SkinnedMeshBone* bone, const btVector3& point, const btVector3& normal)
		{
			return bone->m_worldContactRestKnown && normal.dot(bone->m_worldContactRest - point) < -kRestSlack;
		}

		bool samePlane(const SkinnedMeshBone::WorldPlane& plane, const btVector3& point, const btVector3& normal)
		{
			return plane.valid && plane.normal.dot(normal) > kSamePlaneDot && std::abs(normal.dot(point - plane.point)) < kSamePlaneOffset;
		}

		void setPlane(SkinnedMeshBone::WorldPlane& plane, const btVector3& point, const btVector3& normal, bool fixed)
		{
			plane.point = point;
			plane.normal = normal;
			plane.fixed = fixed;
			plane.age = 0.0f;
			plane.valid = true;
		}

		void adoptPlane(SkinnedMeshBone& bone, const btVector3& point, const btVector3& normal, bool fixed)
		{
			if (samePlane(bone.m_worldPlane, point, normal)) {
				setPlane(bone.m_worldPlane, point, normal, fixed);
				return;
			}
			for (auto& extra : bone.m_worldExtraPlanes) {
				if (samePlane(extra, point, normal)) {
					setPlane(extra, point, normal, fixed);
					return;
				}
			}
			if (bone.m_worldPlane.valid) {
				for (int i = SkinnedMeshBone::kExtraWorldPlanes - 1; i > 0; --i) {
					bone.m_worldExtraPlanes[i] = bone.m_worldExtraPlanes[i - 1];
				}
				bone.m_worldExtraPlanes[0] = bone.m_worldPlane;
			}
			setPlane(bone.m_worldPlane, point, normal, fixed);
		}

		void sharePlane(SkinnedMeshBone& bone, const btVector3& point, const btVector3& normal)
		{
			if (samePlane(bone.m_worldPlane, point, normal)) {
				return;
			}
			for (auto& extra : bone.m_worldExtraPlanes) {
				if (samePlane(extra, point, normal)) {
					extra.age = 0.0f;
					return;
				}
			}
			for (int i = SkinnedMeshBone::kExtraWorldPlanes - 1; i > 0; --i) {
				bone.m_worldExtraPlanes[i] = bone.m_worldExtraPlanes[i - 1];
			}
			setPlane(bone.m_worldExtraPlanes[0], point, normal, true);
		}

		void offerToNeighbours(const std::vector<SkinnedMeshBone*>& bones, const SkinnedMeshBone* finder, const btVector3& point, const btVector3& normal)
		{
			for (auto* other : bones) {
				if (other == finder || !other->m_worldContactEnabled || other->m_rig.isStaticOrKinematicObject() || !other->m_worldContactRestKnown) {
					continue;
				}
				if ((other->m_rig.getWorldTransform().getOrigin() - point).length2() > kSharePlaneReach * kSharePlaneReach || restBehind(other, point, normal)) {
					continue;
				}
				sharePlane(*other, point, normal);
			}
		}

		bool planeStale(const SkinnedMeshBone* bone, const SkinnedMeshBone::WorldPlane& plane, const btVector3& position)
		{
			const btVector3 offset = position - plane.point;
			const float along = offset.dot(plane.normal);
			return plane.age > (plane.fixed ? kFixedPlaneMaxAge : kPlaneMaxAge) || restBehind(bone, plane.point, plane.normal) ||
			       offset.length2() > kPlaneReach * kPlaneReach ||
			       (plane.fixed && (offset - plane.normal * along).length2() > kFixedPlaneLateralReach * kFixedPlaneLateralReach);
		}

		float reprobeDelay(const SkinnedMeshBone* bone)
		{
			const auto hash = std::hash<const SkinnedMeshBone*>{}(bone);
			const float jitter = static_cast<float>(hash % 101) / 100.0f;
			return bone->m_worldPlane.fixed ? kFixedReprobeBase + kFixedReprobeSpread * jitter : kReprobeBase + kReprobeSpread * jitter;
		}

		bool recoverFromRest(RE::bhkWorld& world, const SkinnedMeshBone* bone, const btVector3& position, VisibilityCache& visibility, int& picks, Hit& out)
		{
			if (picks <= 0 || !bone->m_worldContactRestKnown ||
				(position - bone->m_worldContactRest).length2() < kRecoverMinDistance * kRecoverMinDistance) {
				return false;
			}
			return castSolid(world, bone->m_worldContactRest, position, visibility, picks, out) && !out.leaving &&
			       out.normal.dot(position - out.point) < 0.0f;
		}

		bool probeNeighbourhood(RE::bhkWorld& world, const SkinnedMeshBone* bone, const btVector3& position, VisibilityCache& visibility, int& picks, Hit& best)
		{
			static const btVector3 axes[kProximityRays] = { { 1, 0, 0 }, { -1, 0, 0 }, { 0, 1, 0 }, { 0, -1, 0 }, { 0, 0, 1 }, { 0, 0, -1 } };
			float bestDistance = kProximityReach + 1.0f;
			bool any = false;
			for (const auto& axis : axes) {
				Hit hit;
				if (!castSolid(world, position, position + axis * kProximityReach, visibility, picks, hit) || restBehind(bone, hit.point, hit.normal)) {
					continue;
				}
				const float distance = (hit.point - position).length();
				if (distance < bestDistance) {
					bestDistance = distance;
					best = hit;
					any = true;
				}
			}
			return any;
		}
	}

	void WorldContactSampler::update(float timeStep, const std::vector<RE::BSTSmartPointer<SkinnedMeshSystem>>& systems)
	{
		static std::size_t cursor = 0;
		static VisibilityCache visibility;
		static std::vector<SkinnedMeshBone*> bones;
		visibility.clear();
		bones.clear();
		for (auto& system : systems) {
			for (auto* bone : system->worldContactBones()) {
				bones.push_back(bone);
			}
		}
		if (bones.empty()) {
			return;
		}

		const auto* player = RE::PlayerCharacter::GetSingleton();
		const auto* cell = player ? player->GetParentCell() : nullptr;
		auto* world = cell ? cell->GetbhkWorld() : nullptr;
		if (!world) {
			for (auto* bone : bones) {
				bone->clearWorldPlanes();
				bone->m_worldContactSeen = false;
			}
			for (auto& system : systems) {
				for (auto& segment : system->worldContactSegments()) {
					segment.plane.valid = false;
					segment.seen = false;
				}
			}
			return;
		}
		const btVector3 playerPosition(player->GetPosition().x, player->GetPosition().y, player->GetPosition().z);

		int budget = kMaxPicksPerFrame;
		const std::size_t count = bones.size();
		const std::size_t first = cursor % count;
		std::size_t next = first + 1;
		bool starved = false;
		for (std::size_t i = 0; i < count; ++i) {
			auto* bone = bones[(first + i) % count];
			auto& plane = bone->m_worldPlane;
			plane.age += timeStep;
			const btVector3 position = bone->m_rig.getWorldTransform().getOrigin();
			if (plane.valid && planeStale(bone, plane, position)) {
				plane.valid = false;
			}
			for (auto& extra : bone->m_worldExtraPlanes) {
				extra.age += timeStep;
				if (extra.valid && planeStale(bone, extra, position)) {
					extra.valid = false;
				}
			}
			if ((position - playerPosition).length2() > kMaxSystemDistance * kMaxSystemDistance) {
				bone->clearWorldPlanes();
				bone->m_worldContactSeen = false;
				continue;
			}
			if (!bone->m_worldContactSeen) {
				bone->m_worldContactPrevious = position;
				bone->m_worldContactRest = position;
				bone->m_worldContactRestKnown = true;
				bone->m_worldContactSeen = true;
				continue;
			}
			if (!bone->m_worldContactEnabled) {
				bone->clearWorldPlanes();
				continue;
			}
			if (bone->m_rig.isStaticOrKinematicObject()) {
				continue;
			}

			const btVector3 motion = position - bone->m_worldContactPrevious;
			const float margin = bone->m_worldContactMargin;
			btVector3 from, to;
			bool entryOnly = false;
			if (plane.valid) {
				if (plane.age < reprobeDelay(bone)) {
					continue;
				}
				from = plane.point + plane.normal * (margin + 1.0f);
				to = plane.point - plane.normal * (margin + 1.0f);
			} else if (bone->m_worldContact == SkinnedMeshBone::WorldContact::Floor) {
				from = position + btVector3(0, 0, kFloorLift);
				to = position - btVector3(0, 0, kFloorDrop);
			} else {
				const float distance2 = motion.length2();
				if (distance2 > kMaxMotion * kMaxMotion) {
					bone->m_worldContactPrevious = position;
					continue;
				}
				if (distance2 < kMinMotion * kMinMotion) {
					if (plane.age < kProximityBase + reprobeDelay(bone)) {
						continue;
					}
					if (budget < kProximityRays) {
						if (!starved) {
							starved = true;
							next = first + i;
						}
						continue;
					}
					Hit neighbour;
					plane.age = 0.0f;
					if (recoverFromRest(*world, bone, position, visibility, budget, neighbour) ||
						probeNeighbourhood(*world, bone, position, visibility, budget, neighbour)) {
						adoptPlane(*bone, neighbour.point, neighbour.normal, neighbour.fixed);
						if (neighbour.fixed) {
							offerToNeighbours(bones, bone, neighbour.point, neighbour.normal);
						}
					}
					continue;
				}
				from = bone->m_worldContactPrevious;
				to = position + motion.normalized() * margin;
				entryOnly = true;
			}

			if (budget <= 0) {
				if (!starved) {
					starved = true;
					next = first + i;
				}
				continue;
			}
			bone->m_worldContactPrevious = position;
			Hit hit;
			const bool found = castSolid(*world, from, to, visibility, budget, hit) &&
			                   !restBehind(bone, hit.point, hit.normal) && (!entryOnly || hit.normal.dot(motion) <= 0.0f) &&
			                   (bone->m_worldContact != SkinnedMeshBone::WorldContact::Floor || hit.normal.z() >= kFloorMinNormalZ);
			if (found) {
				adoptPlane(*bone, hit.point, hit.normal, hit.fixed);
				if (hit.fixed) {
					offerToNeighbours(bones, bone, hit.point, hit.normal);
				}
			} else {
				plane.valid = false;
				Hit recovered;
				if (bone->m_worldContact == SkinnedMeshBone::WorldContact::Surface &&
					recoverFromRest(*world, bone, position, visibility, budget, recovered)) {
					adoptPlane(*bone, recovered.point, recovered.normal, recovered.fixed);
					if (recovered.fixed) {
						offerToNeighbours(bones, bone, recovered.point, recovered.normal);
					}
				}
			}
		}
		cursor = next;

		static std::size_t segmentCursor = 0;
		static std::vector<SkinnedMeshSystem::ContactSegment*> segments;
		segments.clear();
		for (auto& system : systems) {
			for (auto& segment : system->worldContactSegments()) {
				segments.push_back(&segment);
			}
		}
		const std::size_t segmentCount = segments.size();
		std::size_t segmentNext = segmentCount ? segmentCursor % segmentCount : 0;
		bool segmentStarved = false;
		for (std::size_t i = 0; i < segmentCount; ++i) {
			auto& segment = *segments[(segmentCursor + i) % segmentCount];
			auto& plane = segment.plane;
			segment.sinceCast += timeStep;
			plane.age += timeStep;
			const btVector3 a = segment.boneA->m_rig.getWorldTransform().getOrigin();
			const btVector3 b = segment.boneB->m_rig.getWorldTransform().getOrigin();
			if (plane.valid && plane.age > (plane.fixed ? kFixedPlaneMaxAge : kPlaneMaxAge)) {
				plane.valid = false;
			}
			const bool bothFixed = segment.boneA->m_rig.isStaticOrKinematicObject() && segment.boneB->m_rig.isStaticOrKinematicObject();
			if (!segment.boneA->m_worldContactEnabled || !segment.boneB->m_worldContactEnabled || bothFixed ||
				((a + b) * 0.5f - playerPosition).length2() > kMaxSystemDistance * kMaxSystemDistance) {
				plane.valid = false;
				segment.seen = false;
				continue;
			}
			if (!segment.seen) {
				segment.previousA = a;
				segment.previousB = b;
				segment.seen = true;
				continue;
			}
			const btVector3 along = b - a;
			const float length = along.length();
			if (length < kProbeEpsilon || length > kSegmentMaxLength) {
				plane.valid = false;
				continue;
			}
			const bool moving = (a - segment.previousA).length() + (b - segment.previousB).length() > kSegmentMinMotion;
			const float jitter = kSegmentJitter * static_cast<float>(std::hash<const void*>{}(&segment) % 101) / 100.0f;
			if (segment.sinceCast < (moving ? kSegmentMovingInterval : kSegmentIdleInterval) + jitter) {
				continue;
			}
			if (budget <= 0) {
				if (!segmentStarved) {
					segmentStarved = true;
					segmentNext = segmentCursor + i;
				}
				continue;
			}
			segment.sinceCast = 0.0f;
			segment.previousA = a;
			segment.previousB = b;
			Hit hit;
			const btVector3 rest = (segment.boneA->m_worldContactRest + segment.boneB->m_worldContactRest) * 0.5f;
			const bool restKnown = segment.boneA->m_worldContactRestKnown && segment.boneB->m_worldContactRestKnown;
			if (castSolid(*world, a, b, visibility, budget, hit) && !(restKnown && hit.normal.dot(rest - hit.point) < -kRestSlack)) {
				plane.point = hit.point;
				plane.normal = hit.normal;
				plane.fixed = hit.fixed;
				plane.age = 0.0f;
				plane.valid = true;
				segment.t = std::clamp(along.dot(hit.point - a) / (length * length), 0.0f, 1.0f);
			} else {
				plane.valid = false;
			}
		}
		segmentCursor = segmentNext;
	}

	void WorldContactSampler::reset(const std::vector<RE::BSTSmartPointer<SkinnedMeshSystem>>& systems)
	{
		for (auto& system : systems) {
			for (auto* bone : system->worldContactBones()) {
				bone->clearWorldPlanes();
				bone->m_worldContactSeen = false;
				bone->m_worldContactRestKnown = false;
			}
			for (auto& segment : system->worldContactSegments()) {
				segment.plane.valid = false;
				segment.seen = false;
			}
		}
	}
}
