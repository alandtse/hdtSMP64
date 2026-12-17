#include "hdtSkinnedMeshSystem.h"

#include "Profiling.h"
#include "hdtBoneScaleConstraint.h"
#include "hdtSkinnedMeshBody.h"
#include "hdtSkinnedMeshShape.h"
#include "hdtStiffSpringConstraint.h"

namespace hdt
{
	void SkinnedMeshSystem::readTransform(float timeStep)
	{
		if (this->block_resetting)
			return;

		HDT_ZONE("hdtSMP64::ReadTransform");

		for (const auto& bone : m_bones) {
			bone->readTransform(timeStep);
		}

		for (auto i : m_constraints) {
			i->scaleConstraint();
		}

		for (auto i : m_constraintGroups) {
			i->scaleConstraint();
		}
	}

	void SkinnedMeshSystem::writeTransform()
	{
		HDT_ZONE("hdtSMP64::WriteTransform");

		for (size_t i = 0; i < m_bones.size(); ++i) {
			if (m_bones[i]->m_rig.isKinematicObject()) {
				continue;
			}

			m_bones[i]->writeTransform();
		}
	}

	const std::vector<SkinnedMeshBone*>& SkinnedMeshSystem::worldContactBones()
	{
		if (m_contactBonesDirty) {
			m_contactBonesDirty = false;
			m_contactBones.clear();
			for (auto& bone : m_bones) {
				if (bone->m_worldContact != SkinnedMeshBone::WorldContact::None) {
					m_contactBones.push_back(bone.get());
				}
			}
		}
		return m_contactBones;
	}

	std::vector<SkinnedMeshSystem::ContactSegment>& SkinnedMeshSystem::worldContactSegments()
	{
		rebuildSpringLists();
		if (m_contactSegmentsDirty) {
			m_contactSegmentsDirty = false;
			m_contactSegments.clear();
			for (auto* spring : m_springs) {
				auto* a = spring->m_boneA;
				auto* b = spring->m_boneB;
				if (!spring->m_broken && a && b && a != b && a->m_worldContact == SkinnedMeshBone::WorldContact::Surface &&
					b->m_worldContact == SkinnedMeshBone::WorldContact::Surface) {
					ContactSegment segment;
					segment.boneA = a;
					segment.boneB = b;
					m_contactSegments.push_back(segment);
				}
			}
		}
		return m_contactSegments;
	}

	void SkinnedMeshSystem::projectWorldContacts(const btVector3& frameOffset)
	{
		constexpr float kMaxEndPush = 64.0f;
		const auto project = [&](SkinnedMeshBone& bone, const SkinnedMeshBone::WorldPlane& plane, bool end = false) {
			btRigidBody& body = bone.m_rig;
			if (!plane.valid || body.isStaticOrKinematicObject()) {
				return;
			}
			btTransform transform = body.getWorldTransform();
			float margin = bone.m_worldContactMargin;
			if (bone.m_worldContactRestKnown) {
				const float restClearance = plane.normal.dot(bone.m_worldContactRest - plane.point);
				if (end && restClearance < 0.0f) {
					return;
				}
				margin = std::min(margin, std::max(0.0f, restClearance));
			}
			const float penetration = margin - plane.normal.dot(transform.getOrigin() + frameOffset - plane.point);
			if (end && penetration > kMaxEndPush) {
				return;
			}
			btVector3 velocity = body.getLinearVelocity();
			const float normalSpeed = velocity.dot(plane.normal);
			if (penetration > 0.0f) {
				transform.setOrigin(transform.getOrigin() + plane.normal * penetration);
				body.setWorldTransform(transform);
				body.setInterpolationWorldTransform(transform);
			}
			if (penetration >= 0.0f && normalSpeed < 0.0f) {
				velocity -= plane.normal * normalSpeed;
				body.setLinearVelocity(velocity);
				body.setInterpolationLinearVelocity(velocity);
			}
		};

		for (auto* bone : worldContactBones()) {
			if (!bone->m_worldContactEnabled) {
				continue;
			}
			btRigidBody& body = bone->m_rig;
			if (body.isStaticOrKinematicObject()) {
				continue;
			}
			project(*bone, bone->m_worldPlane);
			for (const auto& plane : bone->m_worldExtraPlanes) {
				project(*bone, plane);
			}
		}

		for (auto& segment : m_contactSegments) {
			const auto& plane = segment.plane;
			if (!plane.valid || !segment.boneA->m_worldContactEnabled || !segment.boneB->m_worldContactEnabled) {
				continue;
			}
			project(*segment.boneA, plane, true);
			project(*segment.boneB, plane, true);
			btRigidBody& bodyA = segment.boneA->m_rig;
			btRigidBody& bodyB = segment.boneB->m_rig;
			const float inverseMassA = bodyA.isStaticOrKinematicObject() ? 0.0f : bodyA.getInvMass();
			const float inverseMassB = bodyB.isStaticOrKinematicObject() ? 0.0f : bodyB.getInvMass();
			const float weightA = 1.0f - segment.t;
			const float weightB = segment.t;
			const float denominator = weightA * weightA * inverseMassA + weightB * weightB * inverseMassB;
			if (denominator <= 0.0f) {
				continue;
			}
			btTransform transformA = bodyA.getWorldTransform();
			btTransform transformB = bodyB.getWorldTransform();
			const btVector3 point = (transformA.getOrigin() + frameOffset) * weightA + (transformB.getOrigin() + frameOffset) * weightB;
			float margin = std::min(segment.boneA->m_worldContactMargin, segment.boneB->m_worldContactMargin);
			if (segment.boneA->m_worldContactRestKnown && segment.boneB->m_worldContactRestKnown) {
				const btVector3 restPoint = segment.boneA->m_worldContactRest * weightA + segment.boneB->m_worldContactRest * weightB;
				margin = std::min(margin, std::max(0.0f, plane.normal.dot(restPoint - plane.point)));
			}
			const float penetration = margin - plane.normal.dot(point - plane.point);
			if (penetration > 0.0f) {
				transformA.setOrigin(transformA.getOrigin() + plane.normal * (penetration * weightA * inverseMassA / denominator));
				transformB.setOrigin(transformB.getOrigin() + plane.normal * (penetration * weightB * inverseMassB / denominator));
				bodyA.setWorldTransform(transformA);
				bodyA.setInterpolationWorldTransform(transformA);
				bodyB.setWorldTransform(transformB);
				bodyB.setInterpolationWorldTransform(transformB);
			}
			const float normalSpeed = plane.normal.dot(bodyA.getLinearVelocity() * weightA + bodyB.getLinearVelocity() * weightB);
			if (penetration >= 0.0f && normalSpeed < 0.0f) {
				const btVector3 change = plane.normal * (-normalSpeed / denominator);
				const btVector3 velocityA = bodyA.getLinearVelocity() + change * (weightA * inverseMassA);
				const btVector3 velocityB = bodyB.getLinearVelocity() + change * (weightB * inverseMassB);
				bodyA.setLinearVelocity(velocityA);
				bodyA.setInterpolationLinearVelocity(velocityA);
				bodyB.setLinearVelocity(velocityB);
				bodyB.setInterpolationLinearVelocity(velocityB);
			}
		}
	}

	void SkinnedMeshSystem::rebuildSpringLists()
	{
		if (!m_hardLimitsDirty) {
			return;
		}
		m_hardLimitsDirty = false;
		m_contactBonesDirty = true;
		m_contactSegmentsDirty = true;
		m_hardSprings.clear();
		m_springs.clear();
		const auto add = [this](BoneScaleConstraint* c) {
			if (auto* spring = dynamic_cast<StiffSpringConstraint*>(c)) {
				m_springs.push_back(spring);
				if (spring->m_hardLimit && !spring->m_broken) {
					m_hardSprings.push_back(spring);
				}
			}
		};
		for (auto& c : m_constraints) {
			add(c.get());
		}
		for (auto& group : m_constraintGroups) {
			for (auto& c : group->m_constraints) {
				add(c.get());
			}
		}
	}

	const std::vector<StiffSpringConstraint*>& SkinnedMeshSystem::springs()
	{
		rebuildSpringLists();
		return m_springs;
	}

	void SkinnedMeshSystem::projectHardLimits()
	{
		constexpr int kPasses = 6;
		constexpr float kSlack = 1.015f;

		rebuildSpringLists();
		for (int pass = 0; pass < kPasses; ++pass) {
			bool moved = false;
			for (size_t i = 0; i < m_hardSprings.size(); ++i) {
				auto* spring = m_hardSprings[pass % 2 ? m_hardSprings.size() - 1 - i : i];
				if (spring->isEnabled()) {
					moved |= spring->projectMaxLength(spring->m_maxDistance * kSlack);
				}
			}
			if (!moved) {
				break;
			}
		}
	}

	void SkinnedMeshSystem::internalUpdate()
	{
		HDT_ZONE("hdtSMP64::SystemInternalUpdate");

		for (auto& i : m_bones)
			i->internalUpdate();

		for (auto& i : m_meshes)
			i->updateBoundingSphereAabb();
	}

	void SkinnedMeshSystem::gather(std::vector<SkinnedMeshBody*>& bodies, std::vector<SkinnedMeshShape*>& shapes)
	{
		for (auto& i : m_meshes) {
			bodies.push_back(i.get());
			shapes.push_back(i->m_shape.get());
			auto triShape = dynamic_cast<PerTriangleShape*>(i->m_shape.get());

			if (triShape) {
				shapes.push_back(triShape->m_verticesCollision.get());
			}
		}
	}
}
