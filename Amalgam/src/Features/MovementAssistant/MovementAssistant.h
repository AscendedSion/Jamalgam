#pragma once
#include "../../SDK/SDK.h"

// Prediction snapshot for state restoration
struct PredSnapshot_t
{
	Vec3 origin;
	Vec3 velocity;
	Vec3 viewangles;
	int flags;
	int moveType;
	bool ducked;
	bool onGround;
	float simTime;
	int tickBase;
};

// Command for replay
struct ReplayCmd_t
{
	Vec3 viewangles;
	float forwardmove;
	float sidemove;
	int buttons;
	Vec3 origin;
};

// Plan for edgebug/edgesurf
struct AssistPlan_t
{
	std::vector<ReplayCmd_t> commands;
	int ticks;
	bool valid;
	Vec3 endOrigin;
	bool ducked;
};

class CMovementAssistant
{
private:
	// Snapshot system
	static constexpr int MAX_SNAPSHOTS = 256;
	PredSnapshot_t m_snapshots[MAX_SNAPSHOTS];
	int m_snapshotIndex = 0;

	// Detection state
	bool m_lastInAir = false;
	float m_prevVz = 0.f;
	int m_groundTicks = 0;
	int m_chainCount = 0;

	// Edgebug state
	int m_ebLockTicks = 0;
	Vec3 m_ebVelocityBackup;
	int m_ebFlagsBackup;

	// Edgesurf state
	bool m_esDetected = false;
	int m_esTickCount = 0;

	// Pixel surf state
	int m_pixelTickCount = 0;

public:
	// Detection state (public for MovementDetections access)
	bool m_ebDetected = false;
	bool m_esDetectedPublic = false;
	bool m_psDetected = false;

private:
	// Helper functions
	void SaveSnapshot(CTFPlayer* pLocal, int tick);
	bool RestoreSnapshot(CTFPlayer* pLocal, int tick);
	PredSnapshot_t* GetSnapshot(int tick);

	void DetectEdgeBug(CTFPlayer* pLocal, CUserCmd* pCmd);
	void DetectEdgeSurf(CTFPlayer* pLocal, CUserCmd* pCmd);
	void DetectPixelSurf(CTFPlayer* pLocal, CUserCmd* pCmd);

	bool TraceHull(CTFPlayer* pLocal, const Vec3& start, const Vec3& end, const Vec3& mins, const Vec3& maxs, trace_t& trace);
	bool IsStandable(const trace_t& trace);

public:
	void CreateMove(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd);
	void Reset();
};

ADD_FEATURE(CMovementAssistant, MovementAssistant);
