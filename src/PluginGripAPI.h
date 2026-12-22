#pragma once

#include "PluginSystemAPI.h"

#include <cstdint>

// Lets one grip layer, such as a VR hand mod, take hold of the hair and armor strands hdtSMP64 simulates, and of the bones of
// plugin systems built with kGripBones. hdtSMP64 reports where strands are and holds points of them where the caller says;
// picking, hand tracking and any VR input stay with the caller.
// Every call is made on the main thread, from a PluginFrameEvent listener, and blocks until a running step finishes.
namespace hdt
{
	enum class StrandKind : std::uint8_t
	{
		Armor,
		HeadPart,
		Plugin  // a plugin system; expect new values after this one
	};

	// A stretch of strand: the part between a bone and the bone above it. A plugin system's bone with no pinned bone above it
	// is a point: start, end and root are the bone and the rest lengths are 0.
	struct StrandSegment
	{
		std::uint32_t size = sizeof(StrandSegment);
		std::uint64_t system = 0;
		std::uint32_t generation = 0;  // reserved; a rebuilt system gets a new id, so a stale id is refused
		std::uint32_t bone = 0;        // the bone at the end of the segment
		std::uint32_t strand = 0;      // equal for every segment of one chain below a pinned bone, stable while the system lives
		StrandKind kind = StrandKind::Armor;
		Vec3 start;  // live world positions
		Vec3 end;
		float restLengthStart = 0.0f;  // length of the chain from its root to each end at rest, game units
		float restLengthEnd = 0.0f;
		Vec3 root;  // live world position of the pinned bone the chain hangs from
	};

	// Where a hold wants a point of a bone and how hard it pulls. One hold per system, bone and hand.
	struct StrandHold
	{
		std::uint32_t size = sizeof(StrandHold);
		std::uint64_t system = 0;
		std::uint32_t generation = 0;
		std::uint32_t bone = 0;
		std::uint8_t hand = 0;   // 0 left, 1 right
		Vec3 local;              // held point in the bone's own frame
		Vec3 target;             // where the hand wants it, world space
		float stiffness = 0.0f;  // acceleration per unit of distance, 1/s^2, the same for every mass; 0 uses the default
		float maxPull = 0.0f;    // largest acceleration, game units/s^2; 0 uses the default
	};

	struct StrandHoldState
	{
		std::uint32_t size = sizeof(StrandHoldState);
		std::uint32_t handle = 0;  // 0: refused or no longer held
		float tension = 0.0f;      // distance of the held point from its target, game units, as the last step left it
		float pulled = 0.0f;       // share of maxPull in use, 0 to 1
		bool slipped = false;      // the pull is at its limit, or the point is far from its target
		Vec3 heldWorld;            // where the held point is now
	};

	class IGripService
	{
	public:
		// @brief Writes the strand segments of hdtSMP64-simulated hair, armor and kGripBones plugin systems that lie within radius of
		// center, nearest first, and returns how many there are; at most capacity are written. out is stepped by out[0].size, so a
		// caller built against another version of StrandSegment stays safe. Systems a mesh owner claimed are not listed.
		virtual std::uint32_t queryStrands(const Vec3& center, float radius, StrandSegment* out, std::uint32_t capacity) = 0;
		// @brief Starts or moves a hold; at most 12 per hand. handle is 0 when refused (stale system, a bone that is not simulated, hand full).
		virtual StrandHoldState beginHold(const StrandHold& hold) = 0;
		// @brief Moves a hold's target; call every frame. A hold not updated for 3 stepped frames is released. A released or dead hold returns handle 0.
		virtual StrandHoldState updateHold(std::uint32_t handle, const Vec3& target) = 0;
		virtual void endHold(std::uint32_t handle) = 0;
		virtual StrandHoldState getHoldState(std::uint32_t handle) = 0;
		// @brief Releases every hold. hdtSMP64 does it too on a world reset or when a system is rebuilt.
		virtual void endAllHolds() = 0;
	};
}
