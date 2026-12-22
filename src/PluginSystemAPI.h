#pragma once

#include <cstddef>
#include <cstdint>

namespace RE
{
	class NiNode;
	class NiAVObject;
	class NiTransform;
}

namespace hdt
{
	struct Vec3
	{
		float x{ 0.0f };
		float y{ 0.0f };
		float z{ 0.0f };
	};

	struct Quat
	{
		float x{ 0.0f };
		float y{ 0.0f };
		float z{ 0.0f };
		float w{ 1.0f };
	};

	// @brief A bone's rigid body in game units: positions are the same world space as scene node translations, with no
	// scale or origin offset, and speeds are game units per second. hdtSMP64 recentres the bodies only inside a step, so
	// it never shows between steps, where plugins read and write.
	struct BodyState
	{
		Vec3 position;
		Quat rotation;
		Vec3 linearVelocity;
		Vec3 angularVelocity;
	};

	enum class ForceFieldShape : std::uint8_t
	{
		// Pushes away from center along the line from center to the bone (a negative impulse pulls in).
		Radial,
		// Pushes along axis; the distance to center only sets the falloff.
		Directional,
		// Pushes around axis through center, counter-clockwise seen from the tip of axis.
		Vortex,
		// Pushes along axis; the distance is to the segment from center to center + axis * length.
		Capsule,
	};

	// @brief An impulse spread over one system's moving bones by distance, in the game units of BodyState.
	struct ForceField
	{
		std::uint32_t size{ sizeof(ForceField) };
		ForceFieldShape shape{ ForceFieldShape::Radial };
		Vec3 center;
		// Unit vector for Directional, Vortex and Capsule; normalised here, ignored for Radial.
		Vec3 axis;
		// Capsule only: segment length.
		float length{ 0.0f };
		// A bone at this distance or farther gets nothing. Must be positive.
		float radius{ 1.0f };
		// A bone at distance d gets (1 - d / radius) ^ falloffPower, so 1 is linear and 2 is quadratic.
		float falloffPower{ 2.0f };
		// Total impulse (mass times speed change) for the system, or per bone at weight 1 when normalize is false.
		float impulse{ 0.0f };
		// When true the total is split between bones in proportion to their weight, so coverage does not change it.
		bool normalize{ true };
		// When above zero, no bone's speed changes by more than this from one call.
		float maxSpeedDelta{ 0.0f };
		// When above zero, a bone is not pushed beyond this speed along its push direction.
		float maxSpeedAlongPush{ 0.0f };
	};

	// @brief How a spring answers when its distance leaves [min, max]. Only a CPU-simulated system honours it.
	enum class SpringLimitMode : std::uint8_t
	{
		// hdtSMP64's own behaviour for an XML spring.
		Default,
		// The spring drives its bones back into [min, max].
		Corrective,
		// After each step the bones are moved back inside the maximum distance, whatever the solver left, and the speed
		// that would pull them apart again is removed. Use it for a length that must not stretch, such as fabric.
		Hard
	};

	struct SpringInfo
	{
		std::uint32_t boneA{ 0 };
		std::uint32_t boneB{ 0 };
		float minDistance{ 0.0f };
		float maxDistance{ 0.0f };
	};

	struct SpringOptions
	{
		// Set to sizeof(SpringOptions). Lets later versions append fields.
		std::uint32_t size{ sizeof(SpringOptions) };
		SpringLimitMode limitMode{ SpringLimitMode::Default };
		// Solver iterations for this spring, at most 64; 0 or less uses the world default. Applied on every call.
		std::int32_t solverIterations{ 0 };
	};

	struct MeshSeparationOptions
	{
		// Set to sizeof(MeshSeparationOptions). Lets later versions append fields.
		std::uint32_t size{ sizeof(MeshSeparationOptions) };
		// Off by default. When on, torn cloth is drawn as separate pieces.
		bool enabled{ false };
		float threshold{ 0.5f };
		float noise{ 0.1f };
		std::uint32_t seed{ 0 };
		// Smoothing passes over the tear edge: each pass moves a vertex to the piece most of its neighbours are in. 0 leaves the
		// ragged edge; a few passes (1 to 4) give a cleaner cut. At most 16.
		std::uint32_t smoothing{ 0 };
		// Also give each torn shape its own vertex copy in which a vertex keeps only the bone weights of the piece it is in, so
		// cloth near the tear is not dragged across the gap by bones on the other side. Costs one vertex buffer per torn shape; set
		// false to keep the shared vertex buffer.
		bool splitWeights{ true };
	};

	enum class MeshSeparationState : std::uint32_t
	{
		None,
		Pending,
		Applied,
		Failed,
	};

	// Bits of SystemOptions::gripFlags.
	inline constexpr std::uint64_t kGripBones = 1ull << 0;  // IGripService lists and holds this system's moving bones

	struct SystemOptions
	{
		// Set to sizeof(SystemOptions). A smaller size from an older header is accepted; later fields keep their default.
		std::uint32_t size{ sizeof(SystemOptions) };
		// Physics file to use; null or empty scans the root with hdtSMP64's own rules.
		const char* physicsFile{ nullptr };
		// Offer the system to registered IMeshOwners as MeshKind::Prop (for example GPU SMP) before building it on the
		// CPU. An owner only sees it if it opted in with PluginInterface::setMeshOwnerKinds. When an owner claims it the
		// handle isOwned(): it has no bones or springs and the owner simulates it.
		bool offerToOwners{ false };
		// kGrip* bits; unknown bits are ignored. 0 keeps IGripService away. Has no effect on a system an owner claimed.
		// 64 bits wide so that it starts past the padding of the struct without it, which a smaller size leaves unset.
		std::uint64_t gripFlags{ 0 };
	};
	static_assert(offsetof(SystemOptions, gripFlags) == 24);

	// @brief One physics system a plugin created with PluginInterface::createSystem. Bone and spring indices stay valid
	// until destroy or reoffer. An out-of-range index does nothing and returns false or zero.
	//
	// Where each call may be made:
	// - Mutating calls (pinBone, unpinBone, setBodyState, setMassScale, applyCentralImpulse, applyForceField, setAngularFactor,
	//   setWindFactor, setSpringOptions, breakSpring, setMeshSeparation, setWorldContactEnabled): from a PluginBeforeWriteEvent listener, where the change reaches this frame's nodes, or from
	//   PluginShutdownEvent. Not from PreStepEvent or PostStepEvent, which run on the simulation thread.
	// - applyCentralForce: from a PreStepEvent listener (it accumulates until the end of that step) or
	//   PluginBeforeWriteEvent.
	// - Reads (bone queries, getBodyState, getInverseMass, getWindVelocity, getWindForce, getSpring, isBonePinned,
	//   isBoneKinematic, isSpringBroken, getMeshSeparationState): also from PostStepEvent and PluginFrameSyncEvent listeners. Not from a PluginFrameEvent
	//   listener, where the step may still be running.
	// - The frame calls and the capsule collider calls never go in a PluginBeforeWriteEvent listener: they take the lock
	//   that event already holds.
	// - Frame calls (destroy, setSimulated, reoffer): from a PluginFrameEvent listener on the main thread. They may block
	//   until a running step finishes.
	// Never call any of them from IMeshOwner::claim or IMeshClaim::release.
	class IPluginSystem
	{
	public:
		// @brief Removes the system from the world and frees it; the pointer is invalid afterwards. Call it
		// from the PluginShutdownEvent listener at the latest: handles left at shutdown are destroyed by hdtSMP64.
		virtual void destroy() = 0;

		// @brief True when an owner claimed the system. Every count below is then 0.
		virtual bool isOwned() const = 0;

		// @brief Takes the system out of the simulation (false) or puts it back (true). A system nobody
		// simulates keeps its bones and springs. hdtSMP64 keeps stepping with no actor skeleton only while a plugin system
		// is simulated and not owned. Does nothing for an owned system.
		virtual void setSimulated(bool simulated) = 0;

		// @brief Releases the current claim or CPU system and offers the prop to the owners again, falling
		// back to a CPU system. Use it after PluginInterface::setMeshOwnerKinds or an owner change. Bone and spring
		// indices change, pins and other per-bone state are lost, and the system is simulated again afterwards. Needs
		// SystemOptions::offerToOwners; returns false and changes nothing without it. If the rebuild fails it also returns
		// false, and the system is then empty until destroyed.
		virtual bool reoffer() = 0;

		virtual std::uint32_t boneCount() const = 0;
		// @brief Valid until destroy or reoffer.
		virtual const char* boneName(std::uint32_t index) const = 0;
		// @brief Index of the bone with this name, or -1.
		virtual std::int32_t findBone(const char* name) const = 0;
		// @brief The bone's scene node, or null. The system keeps the prop root alive until destroy.
		virtual RE::NiNode* boneNode(std::uint32_t index) const = 0;

		// @brief The bone's current game-space transform as hdtSMP64 holds it, including scale.
		virtual void getBoneTransform(std::uint32_t index, RE::NiTransform& out) const = 0;
		virtual float getBoneScale(std::uint32_t index) const = 0;

		// @brief Makes the bone kinematic: it stops simulating and follows its scene node. Keeps its mass,
		// clears its forces and velocities, and refreshes the constraints that join it.
		virtual void pinBone(std::uint32_t index) = 0;
		// @brief Like pinBone, but the bone follows anchor (a scene node the system keeps alive until unpinBone or destroy)
		// instead of its own node. A null anchor is the same as pinBone.
		virtual void pinBoneToNode(std::uint32_t index, RE::NiAVObject* anchor) = 0;
		// @brief Makes a pinned bone dynamic again. Does nothing for a bone the XML gave zero mass.
		virtual void unpinBone(std::uint32_t index) = 0;
		// @brief True after pinBone and before unpinBone.
		virtual bool isBonePinned(std::uint32_t index) const = 0;
		// @brief True for any bone that does not simulate: pinned, or zero mass in the XML.
		virtual bool isBoneKinematic(std::uint32_t index) const = 0;

		// @brief Reads the body.
		virtual bool getBodyState(std::uint32_t index, BodyState& out) const = 0;
		// @brief Teleports the body: sets its transform and velocities and the interpolation copies. It does
		// not survive a loading screen: the simulation re-reads the node transforms when it resumes.
		virtual void setBodyState(std::uint32_t index, const BodyState& state) = 0;
		// @brief 0 for a kinematic bone.
		virtual float getInverseMass(std::uint32_t index) const = 0;
		// @brief Scales the bone's mass and inertia to scale times the mass it was created with (1 restores it). It is
		// absolute, so repeating a call does not compound. Ignored for a non-finite or non-positive scale, and for a
		// kinematic bone; the scale is clamped to [0.01, 100]. Call it from a PluginBeforeWriteEvent listener, including
		// the first one after createSystem.
		virtual void setMassScale(std::uint32_t index, float scale) = 0;
		// @brief In game units, at the body's centre of mass.
		virtual void applyCentralImpulse(std::uint32_t index, const Vec3& impulse) = 0;
		// @brief Applies a ForceField to this system's bones that are not pinned or kinematic, as one central impulse each.
		// Same context as applyCentralImpulse. Does nothing for a field with no positive radius or a smaller size.
		virtual void applyForceField(const ForceField& field) = 0;
		// @brief Accumulates until the end of the step; apply it in PreStepEvent.
		virtual void applyCentralForce(std::uint32_t index, const Vec3& force) = 0;
		// @brief Per-axis scale on the torque the body takes; (0,0,0) stops it rotating.
		virtual void setAngularFactor(std::uint32_t index, const Vec3& factor) = 0;

		// @brief The ambient wind at the bone in game units: hdtSMP64's wind vector scaled by
		// the bone's and system's wind factors, without gusts. The source (sky wind or another provider) is not part of
		// the contract.
		virtual bool getWindVelocity(std::uint32_t index, Vec3& out) const = 0;
		// @brief Scales the wind on this bone: 0 none, 1 default.
		virtual void setWindFactor(std::uint32_t index, float factor) = 0;
		// @brief The linear force hdtSMP64's latest wind pass applied to the bone (torque excluded; zero when
		// the pass did not run or skipped the bone). It describes the pass before the step, so a PreStepEvent listener
		// sees a one-step lag. How hdtSMP64 computes it may change; do not rely on the value beyond that. False only for
		// an out-of-range index.
		virtual bool getWindForce(std::uint32_t index, Vec3& out) const = 0;

		virtual std::uint32_t springCount() const = 0;
		// @brief False for an out-of-range index or a spring whose bones are not in this system.
		virtual bool getSpring(std::uint32_t index, SpringInfo& out) const = 0;
		// @brief Replaces the spring's options.
		virtual void setSpringOptions(std::uint32_t index, const SpringOptions& options) = 0;

		// @brief Switches the bone's <world-contact> on or off; it is on unless the XML gave the bone none. Use it to
		// stop a bone that is cut away from keeping a wall out. Same context as pinBone.
		virtual void setWorldContactEnabled(std::uint32_t index, bool enabled) = 0;

		// @brief Tears the spring: it stops pulling, its limits stop acting and no contact segment is made along it. Permanent
		// for this system; recreate the system to restore it. The index stays valid. Call it from a PluginBeforeWriteEvent listener.
		virtual void breakSpring(std::uint32_t index) = 0;
		virtual bool isSpringBroken(std::uint32_t index) const = 0;

		// @brief Turns automatic mesh separation on or off and sets its parameters. While enabled, after any breakSpring the
		// system's skinned meshes are redrawn as separate pieces at the next frame. The original mesh data is never changed,
		// other copies of the same NIF are unaffected, and a mesh that cannot be separated is left as it was and the state
		// becomes Failed. Turning it off restores the original. Call it from a PluginBeforeWriteEvent listener.
		virtual void setMeshSeparation(const MeshSeparationOptions& options) = 0;
		// @brief None before use and after turning separation off; Pending after setMeshSeparation or a breakSpring while
		// enabled, until the next frame's update; Applied when the meshes are drawn as separate pieces; Failed when a mesh
		// could not be separated.
		virtual MeshSeparationState getMeshSeparationState() const = 0;

	protected:
		~IPluginSystem() = default;
	};
}
