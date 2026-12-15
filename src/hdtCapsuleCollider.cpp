#include "hdtCapsuleCollider.h"

#include "hdtSkyrimPhysicsWorld.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>

namespace hdt
{
	namespace
	{
		constexpr std::size_t kMaxCapsules = 64;
		constexpr int kMaxSweepSamples = 8;
		constexpr float kMinStepTime = 0.0001f;
		constexpr float kMinScale = 0.0001f;
		// A node that moves farther than this in one step was teleported (a load, a fast travel): it left nothing to sweep.
		constexpr float kTeleportDistance = 500.0f;

		bool finite(const Vec3& v)
		{
			return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
		}

		btVector3 toBt(const Vec3& v)
		{
			return btVector3(v.x, v.y, v.z);
		}

		btVector3 closestSegmentSegment(const btVector3& p1, const btVector3& q1, const btVector3& p2, const btVector3& q2, float& s, float& t)
		{
			const btVector3 d1 = q1 - p1;
			const btVector3 d2 = q2 - p2;
			const btVector3 r = p1 - p2;
			const float a = d1.length2();
			const float e = d2.length2();
			const float f = d2.dot(r);
			constexpr float kEpsilon = 1e-8f;
			if (a <= kEpsilon && e <= kEpsilon) {
				s = t = 0.0f;
			} else if (a <= kEpsilon) {
				s = 0.0f;
				t = std::clamp(f / e, 0.0f, 1.0f);
			} else {
				const float c = d1.dot(r);
				if (e <= kEpsilon) {
					t = 0.0f;
					s = std::clamp(-c / a, 0.0f, 1.0f);
				} else {
					const float b = d1.dot(d2);
					const float denom = a * e - b * b;
					s = denom > kEpsilon ? std::clamp((b * f - c * e) / denom, 0.0f, 1.0f) : 0.0f;
					t = (b * s + f) / e;
					if (t < 0.0f) {
						t = 0.0f;
						s = std::clamp(-c / a, 0.0f, 1.0f);
					} else if (t > 1.0f) {
						t = 1.0f;
						s = std::clamp((b - c) / a, 0.0f, 1.0f);
					}
				}
			}
			return p1 + d1 * s;
		}
	}

	CapsuleColliders& CapsuleColliders::instance()
	{
		static CapsuleColliders colliders;
		return colliders;
	}

	std::uint32_t CapsuleColliders::add(const CapsuleColliderDesc& callerDesc)
	{
		constexpr std::size_t kRequiredSize = offsetof(CapsuleColliderDesc, radius) + sizeof(float);
		if (callerDesc.size < kRequiredSize) {
			return 0;
		}
		CapsuleColliderDesc desc{};
		std::memcpy(&desc, &callerDesc, std::min<std::size_t>(callerDesc.size, sizeof(CapsuleColliderDesc)));
		if (!desc.node || !finite(desc.a) || !finite(desc.b) || !std::isfinite(desc.radius) || desc.radius <= 0.0f) {
			return 0;
		}
		auto lock = SkyrimPhysicsWorld::get()->lockSimulation();
		if (m_capsules.size() >= kMaxCapsules) {
			return 0;
		}
		Capsule capsule;
		capsule.handle = m_nextHandle++;
		capsule.node.reset(desc.node);
		capsule.localA = toBt(desc.a);
		capsule.localB = toBt(desc.b);
		capsule.radius = desc.radius;
		capsule.sweep = desc.sweep;
		m_capsules.push_back(std::move(capsule));
		return m_capsules.back().handle;
	}

	void CapsuleColliders::set(std::uint32_t handle, const Vec3& a, const Vec3& b, float radius)
	{
		if (!finite(a) || !finite(b) || !std::isfinite(radius) || radius <= 0.0f) {
			return;
		}
		auto lock = SkyrimPhysicsWorld::get()->lockSimulation();
		for (auto& capsule : m_capsules) {
			if (capsule.handle == handle) {
				capsule.localA = toBt(a);
				capsule.localB = toBt(b);
				capsule.radius = radius;
				capsule.placed = false;
				return;
			}
		}
	}

	void CapsuleColliders::remove(std::uint32_t handle)
	{
		auto lock = SkyrimPhysicsWorld::get()->lockSimulation();
		std::erase_if(m_capsules, [handle](const Capsule& c) { return c.handle == handle; });
	}

	std::uint32_t CapsuleColliders::count() const
	{
		return static_cast<std::uint32_t>(m_capsules.size());
	}

	void CapsuleColliders::clear()
	{
		auto lock = SkyrimPhysicsWorld::get()->lockSimulation();
		m_capsules.clear();
	}

	void CapsuleColliders::update(float timeStep)
	{
		const float inverseStep = 1.0f / std::max(timeStep, kMinStepTime);
		for (auto& capsule : m_capsules) {
			const auto& world = capsule.node->world;
			if (!(world.scale > kMinScale) || !std::isfinite(world.scale)) {
				capsule.placed = false;
				continue;
			}
			const auto place = [&](const btVector3& local) {
				const RE::NiPoint3 p = world.rotate * (RE::NiPoint3(local.x(), local.y(), local.z()) * world.scale) + world.translate;
				return btVector3(p.x, p.y, p.z);
			};
			const btVector3 a = place(capsule.localA);
			const btVector3 b = place(capsule.localB);
			if (!std::isfinite(a.length2()) || !std::isfinite(b.length2())) {
				capsule.placed = false;
				continue;
			}
			capsule.worldRadius = capsule.radius * world.scale;
			if (capsule.placed && std::max((a - capsule.a).length2(), (b - capsule.b).length2()) > kTeleportDistance * kTeleportDistance) {
				capsule.placed = false;
			}
			if (capsule.placed) {
				capsule.previousA = capsule.a;
				capsule.previousB = capsule.b;
				capsule.velocityA = (a - capsule.a) * inverseStep;
				capsule.velocityB = (b - capsule.b) * inverseStep;
			} else {
				capsule.previousA = a;
				capsule.previousB = b;
				capsule.velocityA.setZero();
				capsule.velocityB.setZero();
				capsule.placed = true;
			}
			capsule.a = a;
			capsule.b = b;

			if (capsule.sweep) {
				const float motion = std::max((a - capsule.previousA).length(), (b - capsule.previousB).length());
				capsule.samples = std::clamp(static_cast<int>(std::ceil(motion / capsule.worldRadius)), 1, kMaxSweepSamples);
				capsule.boundCenter = (a + b + capsule.previousA + capsule.previousB) * 0.25f;
				const float extent2 = std::max({ (a - capsule.boundCenter).length2(), (b - capsule.boundCenter).length2(),
					(capsule.previousA - capsule.boundCenter).length2(), (capsule.previousB - capsule.boundCenter).length2() });
				capsule.boundRadius = std::sqrt(extent2) + capsule.worldRadius;
			} else {
				capsule.samples = 1;
				capsule.boundCenter = (a + b) * 0.5f;
				capsule.boundRadius = (b - a).length() * 0.5f + capsule.worldRadius;
			}
		}
	}

	void CapsuleColliders::project(SkinnedMeshSystem& system, const btVector3& frameOffset) const
	{
		auto& bones = system.getBones();
		if (m_capsules.empty() || bones.empty()) {
			return;
		}
		btVector3 center(0, 0, 0);
		for (auto& bone : bones) {
			center += bone->m_rig.getWorldTransform().getOrigin();
		}
		center = center / static_cast<float>(bones.size()) + frameOffset;
		float systemRadius2 = 0.0f;
		for (auto& bone : bones) {
			systemRadius2 = std::max(systemRadius2, (bone->m_rig.getWorldTransform().getOrigin() + frameOffset - center).length2());
		}
		const float systemRadius = std::sqrt(systemRadius2);
		const auto& springs = system.springs();

		for (const auto& capsule : m_capsules) {
			if (!capsule.placed) {
				continue;
			}
			const float reach = capsule.boundRadius + systemRadius;
			if ((center - capsule.boundCenter).length2() > reach * reach) {
				continue;
			}
			const float radius2 = capsule.worldRadius * capsule.worldRadius;
			for (int sample = 1; sample <= capsule.samples; ++sample) {
				const float k = static_cast<float>(sample) / static_cast<float>(capsule.samples);
				const btVector3 a = capsule.previousA.lerp(capsule.a, k);
				const btVector3 b = capsule.previousB.lerp(capsule.b, k);
				const auto push = [&](SkinnedMeshBone& boneA, SkinnedMeshBone* boneB) {
					btRigidBody& bodyA = boneA.m_rig;
					btRigidBody* bodyB = boneB ? &boneB->m_rig : nullptr;
					if (bodyA.isStaticOrKinematicObject() && (!bodyB || bodyB->isStaticOrKinematicObject())) {
						return;
					}
					const btVector3 pa = bodyA.getWorldTransform().getOrigin() + frameOffset;
					const btVector3 pb = bodyB ? bodyB->getWorldTransform().getOrigin() + frameOffset : pa;
					float s = 0.0f;
					float u = 0.0f;
					const btVector3 onCapsule = closestSegmentSegment(a, b, pa, pb, s, u);
					const btVector3 onSpring = pa + (pb - pa) * u;
					btVector3 away = onSpring - onCapsule;
					const float distance2 = away.length2();
					if (distance2 >= radius2) {
						return;
					}
					const float distance = std::sqrt(distance2);
					away = distance > 1e-4f ? away / distance : btVector3(0, 0, 1);
					const float weightA = bodyA.isStaticOrKinematicObject() ? 0.0f : 1.0f - u;
					const float weightB = !bodyB || bodyB->isStaticOrKinematicObject() ? 0.0f : u;
					const float share = weightA * (1.0f - u) + weightB * u;
					if (share < 1e-4f) {
						return;
					}
					const float depth = capsule.worldRadius - distance;
					const btVector3 velocityAtSpring = capsule.velocityA.lerp(capsule.velocityB, s);
					const auto move = [&](btRigidBody& body, float weight) {
						if (weight <= 0.0f) {
							return;
						}
						btTransform transform = body.getWorldTransform();
						transform.setOrigin(transform.getOrigin() + away * (depth * weight / share));
						body.setWorldTransform(transform);
						body.setInterpolationWorldTransform(transform);
					};
					const btVector3 springVelocity = bodyA.getLinearVelocity() * (1.0f - u) + (bodyB ? bodyB->getLinearVelocity() * u : btVector3(0, 0, 0));
					const float inward = (springVelocity - velocityAtSpring).dot(away);
					const auto slow = [&](btRigidBody& body, float weight) {
						if (weight <= 0.0f || inward >= 0.0f) {
							return;
						}
						const btVector3 velocity = body.getLinearVelocity() - away * (inward * weight / share);
						body.setLinearVelocity(velocity);
						body.setInterpolationLinearVelocity(velocity);
					};
					move(bodyA, weightA);
					slow(bodyA, weightA);
					if (bodyB) {
						move(*bodyB, weightB);
						slow(*bodyB, weightB);
					}
				};
				for (auto& bone : bones) {
					push(*bone, nullptr);
				}
				for (auto* spring : springs) {
					push(*spring->m_boneA, spring->m_boneB);
				}
			}
		}
	}
}
