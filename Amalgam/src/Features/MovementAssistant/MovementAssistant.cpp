#include "MovementAssistant.h"

#include "../EnginePrediction/EnginePrediction.h"
#include "../MovementDetections/MovementDetections.h"
#include "../../SDK/Helpers/Draw/Draw.h"
#include "../../SDK/Helpers/TraceFilters/TraceFilters.h"

#include <cmath>

void CMovementAssistant::Reset()
{
	m_snapshotIndex = 0;
	m_lastInAir = false;
	m_prevVz = 0.f;
	m_groundTicks = 0;
	m_chainCount = 0;
	m_ebDetected = false;
	m_ebLockTicks = 0;
	m_esDetected = false;
	m_esDetectedPublic = false;
	m_esTickCount = 0;
	m_psDetected = false;
	m_pixelTickCount = 0;

	for (int i = 0; i < MAX_SNAPSHOTS; i++)
	{
		m_snapshots[i] = {};
	}
}

void CMovementAssistant::SaveSnapshot(CTFPlayer* pLocal, int tick)
{
	if (tick < 0 || tick >= MAX_SNAPSHOTS)
		return;

	int idx = tick % MAX_SNAPSHOTS;
	auto& snap = m_snapshots[idx];

	snap.origin = pLocal->m_vecOrigin();
	snap.velocity = pLocal->m_vecVelocity();
	snap.viewangles = G::CurrentUserCmd->viewangles;
	snap.flags = pLocal->m_fFlags();
	snap.moveType = pLocal->m_MoveType();
	snap.ducked = pLocal->m_bDucked();
	snap.onGround = pLocal->IsOnGround();
	snap.simTime = pLocal->m_flSimulationTime();
	snap.tickBase = pLocal->m_nTickBase();
}

bool CMovementAssistant::RestoreSnapshot(CTFPlayer* pLocal, int tick)
{
	if (tick < 0 || tick >= MAX_SNAPSHOTS)
		return false;

	int idx = tick % MAX_SNAPSHOTS;
	auto& snap = m_snapshots[idx];

	if (snap.simTime <= 0.f)
		return false;

	pLocal->m_vecOrigin() = snap.origin;
	pLocal->m_vecVelocity() = snap.velocity;
	pLocal->m_fFlags() = snap.flags;
	pLocal->m_MoveType() = snap.moveType;
	pLocal->m_flSimulationTime() = snap.simTime;
	pLocal->m_nTickBase() = snap.tickBase;

	return true;
}

PredSnapshot_t* CMovementAssistant::GetSnapshot(int tick)
{
	if (tick < 0 || tick >= MAX_SNAPSHOTS)
		return nullptr;

	int idx = tick % MAX_SNAPSHOTS;
	if (m_snapshots[idx].simTime <= 0.f)
		return nullptr;

	return &m_snapshots[idx];
}

bool CMovementAssistant::TraceHull(CTFPlayer* pLocal, const Vec3& start, const Vec3& end, const Vec3& mins, const Vec3& maxs, trace_t& trace)
{
	Ray_t ray;
	ray.Init(start, end, mins, maxs);

	CTraceFilterWorldAndPropsOnly filter;
	filter.pSkip = pLocal;
	I::EngineTrace->TraceRay(ray, MASK_PLAYERSOLID, &filter, &trace);

	return trace.DidHit();
}

bool CMovementAssistant::IsStandable(const trace_t& trace)
{
	if (!trace.DidHit())
		return false;

	// Check if the surface is standable (not too steep)
	Vec3 normal = trace.plane.normal;
	return normal.z >= 0.7f; // ~45 degrees
}

void CMovementAssistant::DetectEdgeBug(CTFPlayer* pLocal, CUserCmd* pCmd)
{
	const bool onGround = pLocal->IsOnGround();
	const float vz = pLocal->m_vecVelocity().z;

	// Edge bug detection
	if (!onGround && m_lastInAir && m_prevVz < -100.f && fabsf(vz) < 10.f && !(pCmd->buttons & IN_JUMP))
	{
		// Check if we're near an edge
		Vec3 start = pLocal->m_vecOrigin();
		Vec3 end = start;
		end.z -= 20.f; // Check slightly below

		Vec3 mins = pLocal->m_vecMins();
		Vec3 maxs = pLocal->m_vecMaxs();

		trace_t trace;
		if (TraceHull(pLocal, start, end, mins, maxs, trace) && IsStandable(trace))
		{
			m_ebDetected = true;
			m_ebLockTicks = 5; // Lock for 5 ticks
			m_ebVelocityBackup = pLocal->m_vecVelocity();
			m_ebFlagsBackup = pLocal->m_fFlags();

			// Assistance: Adjust movement to maintain the edgebug
			// Reduce horizontal movement to stay on the edge
			pCmd->forwardmove *= 0.3f;
			pCmd->sidemove *= 0.3f;

			// Hold duck if we're going fast
			if (m_ebVelocityBackup.Length2D() > 300.f)
			{
				pCmd->buttons |= IN_DUCK;
			}
		}
	}
}

void CMovementAssistant::DetectEdgeSurf(CTFPlayer* pLocal, CUserCmd* pCmd)
{
	const bool onGround = pLocal->IsOnGround();
	const float speed = pLocal->m_vecVelocity().Length2D();
	const float vz = pLocal->m_vecVelocity().z;

	// Edge surf detection
	if (!onGround && fabsf(vz) < 15.f && speed > 50.f && !(pCmd->buttons & IN_JUMP))
	{
		m_esTickCount++;

		if (m_esTickCount >= 2)
		{
			m_esDetected = true;
			m_esDetectedPublic = true;

			// Assistance: Adjust view to maintain surface contact
			// Slight downward pitch to maintain pin
			pCmd->viewangles.x = std::clamp(pCmd->viewangles.x + 1.f, -89.f, 89.f);

			// Maintain horizontal speed but reduce vertical drift
			Vec3 vel = pLocal->m_vecVelocity();
			vel.z *= 0.5f;
			pLocal->m_vecVelocity() = vel;
		}
	}
	else
	{
		m_esTickCount = 0;
		m_esDetected = false;
		m_esDetectedPublic = false;
	}
}

void CMovementAssistant::DetectPixelSurf(CTFPlayer* pLocal, CUserCmd* pCmd)
{
	const bool onGround = pLocal->IsOnGround();
	const float vz = pLocal->m_vecVelocity().z;

	// Pixel surf detection (tighter tolerances)
	if (!onGround && m_lastInAir && fabsf(vz) < 5.f && fabsf(m_prevVz - vz) < 2.f)
	{
		m_pixelTickCount++;

		if (m_pixelTickCount >= 3)
		{
			m_psDetected = true;

			// Assistance: Very precise movement adjustments
			// Minimize all movement to maintain the precise pin
			pCmd->forwardmove *= 0.1f;
			pCmd->sidemove *= 0.1f;

			// Keep view perfectly level
			pCmd->viewangles.x = 0.f;
		}
	}
	else
	{
		m_pixelTickCount = 0;
	}
}

void CMovementAssistant::CreateMove(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd)
{
	if (!pLocal || !pCmd)
		return;

	// Save snapshot for potential replay
	SaveSnapshot(pLocal, pLocal->m_nTickBase());

	const bool onGround = pLocal->IsOnGround();
	const float vz = pLocal->m_vecVelocity().z;

	// Update chain tracking
	m_groundTicks = onGround ? m_groundTicks + 1 : 0;
	if (m_chainCount && (m_groundTicks >= 2 || (onGround && (pCmd->buttons & IN_JUMP))))
	{
		m_chainCount = 0;
	}

	// Run detections with assistance
	DetectEdgeBug(pLocal, pCmd);
	DetectEdgeSurf(pLocal, pCmd);
	DetectPixelSurf(pLocal, pCmd);

	// Update previous state
	m_prevVz = vz;
	m_lastInAir = !onGround;

	// Decrement lock ticks
	if (m_ebLockTicks > 0)
	{
		m_ebLockTicks--;
		if (m_ebLockTicks == 0)
		{
			m_ebDetected = false;
		}
	}

	// Reset pixel surf detection
	m_psDetected = false;
}
