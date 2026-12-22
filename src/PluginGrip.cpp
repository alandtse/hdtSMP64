#include "PluginGrip.h"

#include "hdtConvertNi.h"
#include "hdtSkyrimBone.h"
#include "hdtSkyrimPhysicsWorld.h"
#include "hdtSkyrimSystem.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <unordered_map>

namespace hdt
{
	namespace
	{
		constexpr float kDefaultStiffness = 400.0f;
		constexpr float kDefaultMaxPull = 8000.0f;
		constexpr float kMaxStepTime = 0.05f;
		constexpr float kSlipDistance = 30.0f;
		constexpr std::uint32_t kReleaseAfterSteps = 3;
		constexpr std::uint32_t kSlotBits = 8;

		btVector3 toBt(const Vec3& v)
		{
			return btVector3(v.x, v.y, v.z);
		}

		Vec3 fromBt(const btVector3& v)
		{
			return Vec3{ v.x(), v.y(), v.z() };
		}

		bool finite(const Vec3& v)
		{
			return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
		}

		SkyrimSystem* findSystem(const std::vector<RE::BSTSmartPointer<SkinnedMeshSystem>>& systems, std::uint64_t id)
		{
			for (auto& system : systems) {
				auto* skyrim = dynamic_cast<SkyrimSystem*>(system.get());
				if (skyrim && skyrim->m_gripKind && skyrim->m_gripId == id) {
					return skyrim;
				}
			}
			return nullptr;
		}

		void buildChains(SkyrimSystem& system)
		{
			auto& bones = system.getBones();
			if (system.m_gripBones.size() == bones.size()) {
				return;
			}
			std::unordered_map<const RE::NiNode*, int> byNode;
			byNode.reserve(bones.size());
			for (std::size_t i = 0; i < bones.size(); ++i) {
				byNode.emplace(static_cast<SkyrimBone*>(bones[i].get())->m_node.get(), static_cast<int>(i));
			}
			system.m_gripBones.assign(bones.size(), {});
			for (std::size_t i = 0; i < bones.size(); ++i) {
				auto& chain = system.m_gripBones[i];
				const RE::NiNode* node = static_cast<SkyrimBone*>(bones[i].get())->m_node.get();
				float length = node ? node->local.translate.Length() : 0.0f;
				const RE::NiNode* above = node ? node->parent : nullptr;
				while (above && !byNode.contains(above)) {
					length += above->local.translate.Length();
					above = above->parent;
				}
				chain.parent = above ? byNode.at(above) : -1;
				if (chain.parent < 0 || chain.parent >= static_cast<int>(i)) {
					chain.parent = -1;
					continue;
				}
				chain.restLength = system.m_gripBones[chain.parent].restLength + length;
				const bool parentPinned = bones[chain.parent]->m_rig.isStaticOrKinematicObject();
				chain.root = parentPinned ? chain.parent : system.m_gripBones[chain.parent].root;
				chain.top = parentPinned ? static_cast<int>(i) : system.m_gripBones[chain.parent].top;
			}
		}

		float distanceToSegment(const btVector3& point, const btVector3& a, const btVector3& b)
		{
			const btVector3 ab = b - a;
			const float length2 = ab.length2();
			const float t = length2 > 1e-8f ? std::clamp((point - a).dot(ab) / length2, 0.0f, 1.0f) : 0.0f;
			return (point - (a + ab * t)).length();
		}
	}

	GripService& GripService::instance()
	{
		static GripService service;
		return service;
	}

	GripService::Hold* GripService::find(std::uint32_t handle)
	{
		const std::uint32_t slot = (handle & ((1u << kSlotBits) - 1)) - 1;
		if (handle == 0 || slot >= kSlots) {
			return nullptr;
		}
		auto& hold = m_holds[slot];
		return hold.used && hold.serial == (handle >> kSlotBits) ? &hold : nullptr;
	}

	std::uint32_t GripService::queryStrands(const Vec3& center, float radius, StrandSegment* out, std::uint32_t capacity)
	{
		if (!finite(center) || !(radius > 0.0f) || !std::isfinite(radius)) {
			return 0;
		}
		auto* world = SkyrimPhysicsWorld::get();
		auto lock = world->lockSimulation();
		struct Found
		{
			float distance;
			StrandSegment segment;
		};
		std::vector<Found> found;
		const btVector3 point = toBt(center);
		for (auto& entry : world->systems()) {
			auto* system = dynamic_cast<SkyrimSystem*>(entry.get());
			if (!system || !system->m_gripKind) {
				continue;
			}
			buildChains(*system);
			auto& bones = system->getBones();
			for (std::size_t i = 0; i < bones.size(); ++i) {
				const auto& chain = system->m_gripBones[i];
				auto& bone = bones[i];
				const bool plugin = *system->m_gripKind == MeshKind::Prop;
				const bool chained = chain.parent >= 0 && chain.root >= 0;
				// Cloth rigs often hang every bone straight off the prop root, so a plugin bone outside a chain is listed too.
				if ((!chained && !plugin) || bone->m_rig.isStaticOrKinematicObject()) {
					continue;
				}
				const btVector3 end = bone->m_rig.getWorldTransform().getOrigin();
				const btVector3 start = chained ? bones[chain.parent]->m_rig.getWorldTransform().getOrigin() : end;
				const float distance = distanceToSegment(point, start, end);
				if (distance > radius) {
					continue;
				}
				Found f;
				f.distance = distance;
				f.segment.system = system->m_gripId;
				f.segment.generation = 1;
				f.segment.bone = static_cast<std::uint32_t>(i);
				f.segment.strand = static_cast<std::uint32_t>(chained ? chain.top : i);
				f.segment.kind = plugin ? StrandKind::Plugin : *system->m_gripKind == MeshKind::HeadPart ? StrandKind::HeadPart :
				                                                                                           StrandKind::Armor;
				f.segment.start = fromBt(start);
				f.segment.end = fromBt(end);
				f.segment.root = fromBt(end);
				if (chained) {
					const float rootRest = system->m_gripBones[chain.root].restLength;
					f.segment.restLengthStart = std::max(0.0f, system->m_gripBones[chain.parent].restLength - rootRest);
					f.segment.restLengthEnd = std::max(0.0f, chain.restLength - rootRest);
					f.segment.root = fromBt(bones[chain.root]->m_rig.getWorldTransform().getOrigin());
				}
				found.push_back(f);
			}
		}
		std::sort(found.begin(), found.end(), [](const Found& a, const Found& b) { return a.distance < b.distance; });
		if (out && capacity > 0 && out->size >= sizeof(StrandSegment)) {
			const std::uint32_t stride = out->size;
			auto* cursor = reinterpret_cast<std::byte*>(out);
			for (std::uint32_t i = 0; i < capacity && i < found.size(); ++i, cursor += stride) {
				found[i].segment.size = stride;
				std::memcpy(cursor, &found[i].segment, sizeof(StrandSegment));
			}
		}
		return static_cast<std::uint32_t>(found.size());
	}

	StrandHoldState GripService::beginHold(const StrandHold& hold)
	{
		StrandHoldState refused;
		if (hold.size < sizeof(StrandHold) || hold.hand > 1 || !finite(hold.local) || !finite(hold.target) || !std::isfinite(hold.stiffness) ||
			!std::isfinite(hold.maxPull) || hold.stiffness < 0.0f || hold.maxPull < 0.0f) {
			return refused;
		}
		auto* world = SkyrimPhysicsWorld::get();
		auto lock = world->lockSimulation();
		auto* system = findSystem(world->systems(), hold.system);
		if (!system || hold.bone >= system->getBones().size() || system->getBones()[hold.bone]->m_rig.isStaticOrKinematicObject()) {
			return refused;
		}
		Hold* slot = nullptr;
		std::uint32_t used = 0;
		for (auto& existing : m_holds) {
			if (!existing.used || existing.request.hand != hold.hand) {
				continue;
			}
			++used;
			if (existing.request.system == hold.system && existing.request.bone == hold.bone) {
				slot = &existing;
			}
		}
		if (!slot) {
			if (used >= kHoldsPerHand) {
				return refused;
			}
			for (auto& candidate : m_holds) {
				if (!candidate.used) {
					slot = &candidate;
					break;
				}
			}
			if (!slot) {
				return refused;
			}
			slot->used = true;
			slot->serial = ++m_serial & 0xFFFFFF;
		}
		slot->request = hold;
		slot->missedSteps = 0;
		slot->state = StrandHoldState{};
		slot->state.handle = (slot->serial << kSlotBits) | static_cast<std::uint32_t>(slot - m_holds.data() + 1);
		return slot->state;
	}

	StrandHoldState GripService::updateHold(std::uint32_t handle, const Vec3& target)
	{
		auto lock = SkyrimPhysicsWorld::get()->lockSimulation();
		Hold* hold = find(handle);
		if (!hold || !finite(target)) {
			return StrandHoldState{};
		}
		hold->request.target = target;
		hold->missedSteps = 0;
		return hold->state;
	}

	void GripService::endHold(std::uint32_t handle)
	{
		auto lock = SkyrimPhysicsWorld::get()->lockSimulation();
		if (Hold* hold = find(handle)) {
			hold->used = false;
		}
	}

	StrandHoldState GripService::getHoldState(std::uint32_t handle)
	{
		auto lock = SkyrimPhysicsWorld::get()->lockSimulation();
		Hold* hold = find(handle);
		return hold ? hold->state : StrandHoldState{};
	}

	void GripService::endAllHolds()
	{
		auto lock = SkyrimPhysicsWorld::get()->lockSimulation();
		clear();
	}

	void GripService::clear()
	{
		for (auto& hold : m_holds) {
			hold.used = false;
		}
	}

	void GripService::update(float timeStep, const std::vector<RE::BSTSmartPointer<SkinnedMeshSystem>>& systems)
	{
		const float dt = std::clamp(timeStep, 0.0f, kMaxStepTime);
		for (auto& hold : m_holds) {
			if (!hold.used) {
				continue;
			}
			auto* system = findSystem(systems, hold.request.system);
			if (!system || hold.request.bone >= system->getBones().size() || ++hold.missedSteps > kReleaseAfterSteps) {
				hold.used = false;
				continue;
			}
			auto& body = system->getBones()[hold.request.bone]->m_rig;
			if (body.isStaticOrKinematicObject() || body.getInvMass() <= 0.0f) {
				hold.used = false;
				continue;
			}
			const float stiffness = hold.request.stiffness > 0.0f ? hold.request.stiffness : kDefaultStiffness;
			const float maxPull = hold.request.maxPull > 0.0f ? hold.request.maxPull : kDefaultMaxPull;
			const btTransform transform = body.getWorldTransform();
			const btVector3 held = transform * toBt(hold.request.local);
			const btVector3 error = toBt(hold.request.target) - held;
			btVector3 acceleration = error * stiffness;
			const float magnitude = acceleration.length();
			const bool limited = magnitude > maxPull;
			if (limited) {
				acceleration *= maxPull / magnitude;
			}
			// The pull is critically damped and applied implicitly, so a stiff hold at a low frame rate does not oscillate.
			const float damping = 2.0f * std::sqrt(stiffness);
			const btVector3 velocity = (body.getLinearVelocity() + acceleration * dt) / (1.0f + damping * dt);
			body.setLinearVelocity(velocity);
			body.setInterpolationLinearVelocity(velocity);
			hold.state.tension = error.length();
			hold.state.pulled = std::min(1.0f, magnitude / maxPull);
			hold.state.slipped = limited || hold.state.tension > kSlipDistance;
			hold.state.heldWorld = fromBt(held);
		}
	}
}
