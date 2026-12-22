#include "PluginSystem.h"

#include "ExternalOwner.h"
#include "PluginInterfaceImpl.h"
#include "hdtConvertNi.h"
#include "hdtDefaultBBP.h"
#include "hdtSkyrimPhysicsWorld.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <unordered_map>
#include <unordered_set>

namespace hdt
{
	namespace
	{
		class PropClaimContext final : public IMeshClaimContext
		{
		public:
			PropClaimContext(RE::NiNode* root, const char* file) :
				m_root(root), m_file(file) {}

			MeshKind getKind() const override { return MeshKind::Prop; }
			const char* getPhysicsFile() const override { return m_file; }
			RE::Actor* getActor() const override { return nullptr; }
			RE::NiNode* getSkeleton() const override { return m_root; }
			RE::NiAVObject* getModel() const override { return m_root; }
			const char* getMergedBoneName(const char*) const override { return nullptr; }

		private:
			RE::NiNode* m_root;
			const char* m_file;
		};

		btVector3 toBt(const Vec3& v)
		{
			return { v.x, v.y, v.z };
		}

		bool finite(const Vec3& v)
		{
			return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
		}

		constexpr int kMaxSolverIterations = 64;

		Vec3 toVec3(const btVector3& v)
		{
			return { v.x(), v.y(), v.z() };
		}

		void zeroMotion(btRigidBody& body)
		{
			static const btVector3 zero(0, 0, 0);
			body.clearForces();
			body.setLinearVelocity(zero);
			body.setAngularVelocity(zero);
			body.setInterpolationLinearVelocity(zero);
			body.setInterpolationAngularVelocity(zero);
		}
	}

	PluginSystem::PluginSystem(RE::NiPointer<RE::NiNode> root, std::string physicsFile, bool offerToOwners, std::uint64_t gripFlags) :
		m_root(std::move(root)), m_physicsFile(std::move(physicsFile)), m_offerToOwners(offerToOwners), m_gripFlags(gripFlags)
	{}

	bool PluginSystem::build()
	{
		DefaultBBP::PhysicsFile_t file;
		if (!m_physicsFile.empty()) {
			file.first = m_physicsFile;
		} else {
			file = DefaultBBP::instance()->scanBBP(m_root.get());
		}
		if (file.first.empty()) {
			return false;
		}
		m_physicsFile = file.first;

		if (m_offerToOwners) {
			const PropClaimContext context(m_root.get(), m_physicsFile.c_str());
			m_claim = ExternalOwnerRegistry::instance().tryClaim(context);
		}
		if (m_claim) {
			return true;
		}

		m_system = SkyrimSystemCreator().createOrUpdateSystem(m_root.get(), m_root.get(), &file, {}, nullptr);
		if (!m_system) {
			return false;
		}

		const auto addSpring = [this](BoneScaleConstraint* c) {
			if (auto* spring = dynamic_cast<StiffSpringConstraint*>(c)) {
				spring->m_scaleA = spring->m_boneA->m_currentTransform.getScale();
				spring->m_scaleB = spring->m_boneB->m_currentTransform.getScale();
				m_springs.push_back(spring);
			}
		};
		for (auto& c : m_system->getConstraints()) {
			addSpring(c.get());
		}
		for (auto& group : m_system->getConstraintGroups()) {
			for (auto& c : group->m_constraints) {
				addSpring(c.get());
			}
		}
		m_system->m_capsuleCollisions = true;
		if (m_gripFlags & kGripBones) {
			m_system->m_gripKind = MeshKind::Prop;
		}
		m_pinned.assign(m_system->getBones().size(), 0);
		m_massScale.assign(m_system->getBones().size(), 1.0f);
		setSimulated(true);
		return true;
	}

	void PluginSystem::teardown()
	{
		setSimulated(false);
		restoreSeparation();
		m_separationDirty = false;
		m_separationState = MeshSeparationState::None;
		if (m_claim) {
			m_claim->release();
			m_claim.reset();
		}
		m_system = nullptr;
		m_springs.clear();
		m_pinned.clear();
		m_massScale.clear();
	}

	void PluginSystem::destroy()
	{
		g_pluginInterface.forgetPluginSystem(this);
		teardown();
		delete this;
	}

	void PluginSystem::setSimulated(bool simulated)
	{
		if (!m_system || simulated == m_simulated) {
			return;
		}
		m_simulated = simulated;
		if (simulated) {
			SkyrimPhysicsWorld::get()->addSkinnedMeshSystem(m_system.get());
		} else {
			SkyrimPhysicsWorld::get()->removeSkinnedMeshSystem(m_system.get());
		}
		g_pluginInterface.countSimulatedSystem(simulated ? 1 : -1);
	}

	bool PluginSystem::reoffer()
	{
		if (!m_offerToOwners) {
			return false;
		}
		teardown();
		return build();
	}

	SkyrimBone* PluginSystem::bone(std::uint32_t index) const
	{
		if (!m_system) {
			return nullptr;
		}
		const auto& bones = m_system->getBones();
		return index < bones.size() ? static_cast<SkyrimBone*>(bones[index].get()) : nullptr;
	}

	std::uint32_t PluginSystem::boneCount() const
	{
		return m_system ? static_cast<std::uint32_t>(m_system->getBones().size()) : 0;
	}

	const char* PluginSystem::boneName(std::uint32_t index) const
	{
		auto* b = bone(index);
		return b ? b->m_name.c_str() : nullptr;
	}

	std::int32_t PluginSystem::findBone(const char* name) const
	{
		return m_system && name ? m_system->findBoneIdx(RE::BSFixedString(name)) : -1;
	}

	RE::NiNode* PluginSystem::boneNode(std::uint32_t index) const
	{
		auto* b = bone(index);
		return b ? b->m_node.get() : nullptr;
	}

	void PluginSystem::getBoneTransform(std::uint32_t index, RE::NiTransform& out) const
	{
		if (auto* b = bone(index)) {
			out = convertBt(b->m_currentTransform);
		}
	}

	float PluginSystem::getBoneScale(std::uint32_t index) const
	{
		auto* b = bone(index);
		return b ? b->m_currentTransform.getScale() : 0.0f;
	}

	void PluginSystem::pinBone(std::uint32_t index)
	{
		auto* b = bone(index);
		if (!b) {
			return;
		}
		m_pinned[index] = 1;
		b->m_pinTarget.reset();
		if (b->m_rig.isStaticOrKinematicObject()) {
			return;
		}
		m_system->m_gripBones.clear();  // the grip chains start below pinned bones
		b->m_rig.setCollisionFlags(b->m_rig.getCollisionFlags() | btCollisionObject::CF_KINEMATIC_OBJECT);
		zeroMotion(b->m_rig);
		SkyrimPhysicsWorld::get()->updateConstraintsForBone(b);
	}

	void PluginSystem::pinBoneToNode(std::uint32_t index, RE::NiAVObject* anchor)
	{
		pinBone(index);
		if (auto* b = bone(index)) {
			b->m_pinTarget.reset(anchor);
		}
	}

	void PluginSystem::unpinBone(std::uint32_t index)
	{
		auto* b = bone(index);
		if (!b || !m_pinned[index]) {
			return;
		}
		m_pinned[index] = 0;
		b->m_pinTarget.reset();
		if (b->m_rig.getInvMass() <= 0.0f) {
			return;
		}
		m_system->m_gripBones.clear();  // the grip chains start below pinned bones
		b->m_rig.setCollisionFlags(b->m_rig.getCollisionFlags() & ~btCollisionObject::CF_KINEMATIC_OBJECT);
		zeroMotion(b->m_rig);
		SkyrimPhysicsWorld::get()->updateConstraintsForBone(b);
	}

	bool PluginSystem::isBonePinned(std::uint32_t index) const
	{
		return bone(index) && m_pinned[index];
	}

	bool PluginSystem::isBoneKinematic(std::uint32_t index) const
	{
		auto* b = bone(index);
		return b && b->m_rig.isStaticOrKinematicObject();
	}

	bool PluginSystem::getBodyState(std::uint32_t index, BodyState& out) const
	{
		auto* b = bone(index);
		if (!b) {
			return false;
		}
		const auto& transform = b->m_rig.getWorldTransform();
		const auto rotation = transform.getRotation();
		out.position = toVec3(transform.getOrigin());
		out.rotation = { rotation.x(), rotation.y(), rotation.z(), rotation.w() };
		out.linearVelocity = toVec3(b->m_rig.getLinearVelocity());
		out.angularVelocity = toVec3(b->m_rig.getAngularVelocity());
		return true;
	}

	void PluginSystem::setBodyState(std::uint32_t index, const BodyState& state)
	{
		auto* b = bone(index);
		const btQuaternion rotation(state.rotation.x, state.rotation.y, state.rotation.z, state.rotation.w);
		if (!b || !finite(state.position) || !finite(state.linearVelocity) || !finite(state.angularVelocity) ||
			!std::isfinite(rotation.length2()) || rotation.length2() < 1e-12f) {
			return;
		}
		const btTransform transform(btQuaternion(state.rotation.x, state.rotation.y, state.rotation.z, state.rotation.w).normalized(), toBt(state.position));
		b->m_rig.setWorldTransform(transform);
		b->m_rig.setInterpolationWorldTransform(transform);
		b->m_rig.setLinearVelocity(toBt(state.linearVelocity));
		b->m_rig.setAngularVelocity(toBt(state.angularVelocity));
		b->m_rig.setInterpolationLinearVelocity(toBt(state.linearVelocity));
		b->m_rig.setInterpolationAngularVelocity(toBt(state.angularVelocity));
	}

	float PluginSystem::getInverseMass(std::uint32_t index) const
	{
		auto* b = bone(index);
		return b && !b->m_rig.isStaticOrKinematicObject() ? b->m_rig.getInvMass() : 0.0f;
	}

	void PluginSystem::setMassScale(std::uint32_t index, float scale)
	{
		auto* b = bone(index);
		if (!b || !std::isfinite(scale) || scale <= 0.0f || b->m_rig.isStaticOrKinematicObject() || b->m_rig.getInvMass() <= 0.0f) {
			return;
		}
		const float clamped = std::clamp(scale, 0.01f, 100.0f);
		const float ratio = clamped / m_massScale[index];
		const btVector3 invInertia = b->m_rig.getInvInertiaDiagLocal();
		const btVector3 inertia(
			invInertia.x() > 0.0f ? 1.0f / invInertia.x() : 0.0f,
			invInertia.y() > 0.0f ? 1.0f / invInertia.y() : 0.0f,
			invInertia.z() > 0.0f ? 1.0f / invInertia.z() : 0.0f);
		b->m_rig.setMassProps(ratio / b->m_rig.getInvMass(), inertia * ratio);
		b->m_rig.updateInertiaTensor();
		m_massScale[index] = clamped;
	}

	void PluginSystem::applyCentralImpulse(std::uint32_t index, const Vec3& impulse)
	{
		if (auto* b = bone(index); b && finite(impulse)) {
			b->m_rig.applyCentralImpulse(toBt(impulse));
		}
	}

	void PluginSystem::setWorldContactEnabled(std::uint32_t index, bool enabled)
	{
		if (auto* b = bone(index)) {
			b->m_worldContactEnabled = enabled;
			if (!enabled) {
				b->clearWorldPlanes();
			}
		}
	}

	void PluginSystem::applyForceField(const ForceField& field)
	{
		if (field.size < sizeof(ForceField) || !m_system || !(field.radius > 0.0f) || !std::isfinite(field.radius) ||
			!std::isfinite(field.impulse) || !finite(field.center) || !finite(field.axis) || !std::isfinite(field.length) ||
			field.length < 0.0f || !std::isfinite(field.falloffPower) || !std::isfinite(field.maxSpeedDelta) ||
			!std::isfinite(field.maxSpeedAlongPush)) {
			return;
		}
		const btVector3 center = toBt(field.center);
		btVector3 axis = toBt(field.axis);
		const bool needsAxis = field.shape != ForceFieldShape::Radial;
		if (needsAxis && axis.length2() < 1e-12f) {
			return;
		}
		axis.safeNormalize();
		const btVector3 segmentEnd = center + axis * field.length;

		struct Hit
		{
			btRigidBody* rig;
			btVector3 direction;
			float weight;
		};
		std::vector<Hit> hits;
		hits.reserve(m_system->getBones().size());
		float totalWeight = 0.0f;
		for (auto& b : m_system->getBones()) {
			btRigidBody& rig = b->m_rig;
			if (rig.isStaticOrKinematicObject() || rig.getInvMass() <= 0.0f) {
				continue;
			}
			const btVector3 pos = rig.getWorldTransform().getOrigin();
			btVector3 toBone = pos - center;
			float distance;
			btVector3 direction = axis;
			switch (field.shape) {
			case ForceFieldShape::Capsule:
				{
					const btVector3 segment = segmentEnd - center;
					const float len2 = segment.length2();
					const float t = len2 > 0.0f ? std::clamp(toBone.dot(segment) / len2, 0.0f, 1.0f) : 0.0f;
					distance = (pos - (center + segment * t)).length();
					break;
				}
			case ForceFieldShape::Vortex:
				distance = toBone.length();
				direction = axis.cross(toBone);
				break;
			case ForceFieldShape::Radial:
				distance = toBone.length();
				direction = toBone;
				break;
			default:
				distance = toBone.length();
				break;
			}
			if (distance >= field.radius || direction.length2() < 1e-12f) {
				continue;
			}
			direction.normalize();
			const float falloff = 1.0f - distance / field.radius;
			const float power = std::max(field.falloffPower, 0.0f);
			const float weight = power == 1.0f ? falloff : power == 2.0f ? falloff * falloff :
			                                                               std::pow(falloff, power);
			hits.push_back({ &rig, direction, weight });
			totalWeight += weight;
		}
		if (hits.empty() || totalWeight <= 0.0f) {
			return;
		}
		for (const auto& h : hits) {
			const float share = field.normalize ? h.weight / totalWeight : h.weight;
			float deltaSpeed = field.impulse * share * h.rig->getInvMass();
			const float sign = deltaSpeed < 0.0f ? -1.0f : 1.0f;
			float magnitude = std::fabs(deltaSpeed);
			if (field.maxSpeedDelta > 0.0f) {
				magnitude = std::min(magnitude, field.maxSpeedDelta);
			}
			if (field.maxSpeedAlongPush > 0.0f) {
				const float along = h.rig->getLinearVelocity().dot(h.direction * sign);
				magnitude = std::clamp(field.maxSpeedAlongPush - along, 0.0f, magnitude);
			}
			h.rig->setLinearVelocity(h.rig->getLinearVelocity() + h.direction * (sign * magnitude));
			h.rig->activate();
		}
	}

	void PluginSystem::applyCentralForce(std::uint32_t index, const Vec3& force)
	{
		if (auto* b = bone(index); b && finite(force)) {
			b->m_rig.applyCentralForce(toBt(force));
		}
	}

	void PluginSystem::setAngularFactor(std::uint32_t index, const Vec3& factor)
	{
		if (auto* b = bone(index); b && finite(factor)) {
			b->m_rig.setAngularFactor(toBt(factor));
		}
	}

	bool PluginSystem::getWindVelocity(std::uint32_t index, Vec3& out) const
	{
		auto* b = bone(index);
		if (!b) {
			return false;
		}
		out = toVec3(SkyrimPhysicsWorld::get()->windVelocity() * (b->m_windFactor * m_system->m_windFactor));
		return true;
	}

	void PluginSystem::setWindFactor(std::uint32_t index, float factor)
	{
		if (auto* b = bone(index); b && std::isfinite(factor)) {
			b->m_windFactor = std::max(factor, 0.0f);
		}
	}

	bool PluginSystem::getWindForce(std::uint32_t index, Vec3& out) const
	{
		auto* b = bone(index);
		if (!b) {
			return false;
		}
		out = toVec3(b->m_windForce);
		return true;
	}

	std::int32_t PluginSystem::indexOf(const SkinnedMeshBone* bone) const
	{
		const auto& bones = m_system->getBones();
		for (std::size_t i = 0; i < bones.size(); ++i) {
			if (bones[i].get() == bone) {
				return static_cast<std::int32_t>(i);
			}
		}
		return -1;
	}

	bool PluginSystem::getSpring(std::uint32_t index, SpringInfo& out) const
	{
		if (index >= m_springs.size()) {
			return false;
		}
		const auto* s = m_springs[index];
		const auto a = indexOf(s->m_boneA);
		const auto b = indexOf(s->m_boneB);
		if (a < 0 || b < 0) {
			return false;
		}
		out.boneA = static_cast<std::uint32_t>(a);
		out.boneB = static_cast<std::uint32_t>(b);
		out.minDistance = s->m_minDistance;
		out.maxDistance = s->m_maxDistance;
		return true;
	}

	void PluginSystem::setSpringOptions(std::uint32_t index, const SpringOptions& options)
	{
		if (index >= m_springs.size() || options.size < sizeof(SpringOptions)) {
			return;
		}
		auto* s = m_springs[index];
		s->m_correctiveLimit = options.limitMode == SpringLimitMode::Corrective;
		s->m_hardLimit = options.limitMode == SpringLimitMode::Hard;
		m_system->markHardLimitsDirty();
		s->setOverrideNumSolverIterations(options.solverIterations > 0 ? std::min(options.solverIterations, kMaxSolverIterations) : -1);
	}

	void PluginSystem::breakSpring(std::uint32_t index)
	{
		if (index >= m_springs.size() || m_springs[index]->m_broken) {
			return;
		}
		m_springs[index]->m_broken = true;
		m_system->markHardLimitsDirty();
		if (m_separationOptions.enabled) {
			m_separationDirty = true;
			m_separationState = MeshSeparationState::Pending;
		}
	}

	bool PluginSystem::isSpringBroken(std::uint32_t index) const
	{
		return index < m_springs.size() && m_springs[index]->m_broken;
	}

	void PluginSystem::setMeshSeparation(const MeshSeparationOptions& options)
	{
		if (options.size < sizeof(options.size)) {
			return;
		}
		MeshSeparationOptions accepted;
		std::memcpy(&accepted, &options, std::min<std::size_t>(options.size, sizeof(MeshSeparationOptions)));
		accepted.size = sizeof(MeshSeparationOptions);
		accepted.threshold = std::clamp(accepted.threshold, 0.0f, 1.0f);
		accepted.noise = std::clamp(accepted.noise, 0.0f, 1.0f);
		m_separationOptions = accepted;
		if (m_separationOptions.enabled) {
			m_separationDirty = true;
			m_separationState = MeshSeparationState::Pending;
			return;
		}
		if (!m_separated.empty()) {
			restoreSeparation();
		}
		m_separationDirty = false;
		m_separationState = MeshSeparationState::None;
	}

	void PluginSystem::restoreSeparation()
	{
		std::vector<RE::NiPointer<RE::NiSkinPartition>> retired;
		for (auto& record : m_separated) {
			meshsep::restoreShape(record, retired);
		}
		m_separated.clear();
		retire(retired);
	}

	void PluginSystem::retire(std::vector<RE::NiPointer<RE::NiSkinPartition>>& partitions)
	{
		for (auto& partition : partitions) {
			m_retired.push_back({ std::move(partition), 4 });
		}
	}

	void PluginSystem::updateSeparation()
	{
		for (auto it = m_retired.begin(); it != m_retired.end();) {
			if (--it->framesRemaining <= 0) {
				it = m_retired.erase(it);
			} else {
				++it;
			}
		}
		if (!m_separationDirty) {
			return;
		}
		m_separationDirty = false;
		if (!m_separationOptions.enabled) {
			m_separationState = MeshSeparationState::None;
			return;
		}
		if (!m_system || isOwned()) {
			m_separationState = MeshSeparationState::Failed;
			return;
		}
		meshsep::Options options;
		options.threshold = m_separationOptions.threshold;
		options.noise = m_separationOptions.noise;
		options.seed = m_separationOptions.seed;
		options.smoothing = m_separationOptions.smoothing;
		options.splitWeights = m_separationOptions.splitWeights;
		const auto results = analyzeSeparation(options);
		if (results.empty()) {
			m_separationState = MeshSeparationState::Failed;
			return;
		}
		bool applied = false;
		bool failed = false;
		std::vector<RE::NiPointer<RE::NiSkinPartition>> retired;
		for (const auto& result : results) {
			if (!result.swappable) {
				continue;
			}
			if (!result.shape) {
				failed = true;
				continue;
			}
			meshsep::AppliedShape* record = nullptr;
			for (auto& existing : m_separated) {
				if (existing.shape.get() == result.shape) {
					record = &existing;
					break;
				}
			}
			if (record) {
				if (meshsep::applyToShape(*result.shape, result, *record, retired)) {
					applied = true;
				} else {
					failed = true;
				}
			} else {
				meshsep::AppliedShape created;
				if (meshsep::applyToShape(*result.shape, result, created, retired)) {
					m_separated.push_back(std::move(created));
					applied = true;
				} else {
					failed = true;
				}
			}
		}
		retire(retired);
		if (failed) {
			logger::warn("Mesh separation failed for one or more shapes");
		}
		m_separationState = failed || !applied ? MeshSeparationState::Failed : MeshSeparationState::Applied;
	}

	std::vector<meshsep::ShapeResult> PluginSystem::analyzeSeparation(const meshsep::Options& options) const
	{
		if (!m_system) {
			return {};
		}
		const auto& bones = m_system->getBones();
		std::unordered_map<const SkinnedMeshBone*, int> indexByBone;
		std::vector<int> parent(bones.size());
		for (std::size_t i = 0; i < bones.size(); ++i) {
			indexByBone[bones[i].get()] = static_cast<int>(i);
			parent[i] = static_cast<int>(i);
		}
		const auto find = [&parent](int i) {
			while (parent[i] != i) {
				parent[i] = parent[parent[i]];
				i = parent[i];
			}
			return i;
		};
		for (const auto* spring : m_springs) {
			const auto a = indexByBone.find(spring->m_boneA);
			const auto b = indexByBone.find(spring->m_boneB);
			if (!spring->m_broken && a != indexByBone.end() && b != indexByBone.end()) {
				parent[find(a->second)] = find(b->second);
			}
		}
		std::unordered_map<RE::BSFixedString, int> componentByName;
		std::unordered_map<RE::BSFixedString, int> boneByName;
		for (std::size_t i = 0; i < bones.size(); ++i) {
			componentByName[bones[i]->m_name] = find(static_cast<int>(i));
			boneByName[bones[i]->m_name] = static_cast<int>(i);
		}
		std::unordered_map<const RE::BSTriShape*, RE::NiSkinPartition*> originals;
		for (const auto& record : m_separated) {
			if (record.shape && record.original) {
				originals[record.shape.get()] = record.original.get();
			}
		}
		meshsep::Options local = options;
		std::unordered_set<std::uint64_t> brokenPairs;
		for (const auto* spring : m_springs) {
			const auto a = indexByBone.find(spring->m_boneA);
			const auto b = indexByBone.find(spring->m_boneB);
			if (spring->m_broken && a != indexByBone.end() && b != indexByBone.end()) {
				brokenPairs.insert(meshsep::pairKey(a->second, b->second));
			}
		}
		local.brokenPairs = &brokenPairs;
		local.boneIndex = [&boneByName](const RE::BSFixedString& name) {
			const auto found = boneByName.find(name);
			return found == boneByName.end() ? -1 : found->second;
		};
		return meshsep::analyze(
			m_root.get(), [&componentByName](const RE::BSFixedString& name) {
				const auto found = componentByName.find(name);
				return found == componentByName.end() ? -1 : found->second; },
			local,
			[&originals](RE::BSTriShape* shape) -> const RE::NiSkinPartition* {
				const auto found = originals.find(shape);
				return found == originals.end() ? nullptr : found->second;
			});
	}

	PluginSystem* createPluginSystem(RE::NiNode* root, const SystemOptions& options)
	{
		if (!root || options.size < sizeof(options.size)) {
			return nullptr;
		}

		SystemOptions accepted;
		std::memcpy(&accepted, &options, std::min<std::size_t>(options.size, sizeof(SystemOptions)));

		std::string file;
		if (options.size >= offsetof(SystemOptions, physicsFile) + sizeof(accepted.physicsFile) && accepted.physicsFile) {
			file = accepted.physicsFile;
		}
		const bool offer = options.size >= offsetof(SystemOptions, offerToOwners) + sizeof(accepted.offerToOwners) && accepted.offerToOwners;

		auto* result = new PluginSystem(RE::NiPointer<RE::NiNode>(root), std::move(file), offer, accepted.gripFlags);
		if (!result->build()) {
			result->destroy();
			return nullptr;
		}
		return result;
	}
}
