#include "MovementSimulation.h"

#include "../../EnginePrediction/EnginePrediction.h"
#include "StrafeMath.h"

#include <algorithm>
#include <cmath>
#include <deque>
#include <numeric>
#include <vector>

// default cl_forwardspeed/cl_sidespeed value, used to represent the movement inputs of players whose real inputs aren't networked
static constexpr float MOVE_INPUT_SPEED = 450.f;
// maximum number of ticks of movement history used to measure the current strafe phase
static constexpr int STRAFE_PHASE_WINDOW = 33;
// maximum direction change of a single movement sample, degrees
static constexpr float STRAFE_MAX_SAMPLE_YAW = 45.f;
// minimum turn rate that is considered a strafe, degrees per tick
static constexpr float STRAFE_MIN_YAW = 0.36f;
// maximum turn rate applied for a single strafe phase, degrees per tick
static constexpr float STRAFE_MAX_YAW = 15.f;
// maximum number of ticks a strafe phase is extrapolated for when its period couldn't be measured
static constexpr int STRAFE_UNKNOWN_PERIOD_TICKS = 8;
// maximum number of stored records inspected when measuring the current strafe phase
static constexpr int STRAFE_PHASE_RECORDS = 66;
// turn rate below which a movement sample carries no direction when a strafe is split into phases, degrees per tick (UNCALIBRATED)
static constexpr float STRAFE_SIGN_DEADBAND = 0.18f;
// number of consecutive ground samples that are compared against the deceleration friction alone causes (UNCALIBRATED)
static constexpr int COAST_PAIRS = 3;

void CMovementSimulation::Store(MoveStorage& tMoveStorage)
{
	auto pMap = tMoveStorage.m_pPlayer->GetPredDescMap();
	if (!pMap)
		return;

	size_t iSize = tMoveStorage.m_pPlayer->GetIntermediateDataSize();
	tMoveStorage.m_pData = reinterpret_cast<byte*>(I::MemAlloc->Alloc(iSize));

	CPredictionCopy copy = { PC_NETWORKED_ONLY, tMoveStorage.m_pData, PC_DATA_PACKED, tMoveStorage.m_pPlayer, PC_DATA_NORMAL };
	copy.TransferData("MovementSimulationStore", tMoveStorage.m_pPlayer->entindex(), pMap);
}

void CMovementSimulation::Reset(MoveStorage& tMoveStorage)
{
	if (tMoveStorage.m_pData)
	{
		auto pMap = tMoveStorage.m_pPlayer->GetPredDescMap();
		if (!pMap)
			return;

		CPredictionCopy copy = { PC_NETWORKED_ONLY, tMoveStorage.m_pPlayer, PC_DATA_NORMAL, tMoveStorage.m_pData, PC_DATA_PACKED };
		copy.TransferData("MovementSimulationReset", tMoveStorage.m_pPlayer->entindex(), pMap);

		I::MemAlloc->Free(tMoveStorage.m_pData);
		tMoveStorage.m_pData = nullptr;
	}
}

static inline int GetMoveMode(CTFPlayer* pPlayer)
{
	if (pPlayer->IsSwimming())
		return MoveEnum::Swim;

	if (pPlayer->IsOnGround())
		return MoveEnum::Ground;

	return MoveEnum::Air;
}

static inline void HandleMovement(CTFPlayer* pPlayer, MoveData* pLastRecord, MoveData& tCurRecord, std::deque<MoveData>& vRecords)
{
	bool bLocal = pPlayer->entindex() == I::EngineClient->GetLocalPlayer();

	if (pLastRecord && !pPlayer->IsDormant())
	{
		/*
		if (tRecord.m_iMode != pLastRecord->m_iMode)
		{
			pLastRecord = nullptr;
			vRecords.clear();
		}
		else */
		{	// does this eat up fps? i can't tell currently
			CGameTrace trace = {};
			CTraceFilterWorldAndPropsOnly filter = {};
			filter.pSkip = pPlayer;

			SDK::TraceHull(pLastRecord->m_vOrigin, pLastRecord->m_vOrigin + pLastRecord->m_vVelocity * TICK_INTERVAL, pPlayer->m_vecMins() + PLAYER_ORIGIN_COMPRESSION, pPlayer->m_vecMaxs() - PLAYER_ORIGIN_COMPRESSION, pPlayer->SolidMask(), &filter, &trace);
			if (trace.DidHit() && trace.plane.normal.z < 0.707f)
			{
				pLastRecord = nullptr;
				vRecords.resize(1);
			}
		}
	}

	if (pPlayer->InCond(TF_COND_SHIELD_CHARGE))
	{
		G::DummyCmd.forwardmove = 520.f;
		G::DummyCmd.sidemove = 0.f;
		SDK::FixMovement(&G::DummyCmd, bLocal ? G::CurrentUserCmd->viewangles : pPlayer->GetEyeAngles(), {});
		tCurRecord.m_vDirection.x = G::DummyCmd.forwardmove;
		tCurRecord.m_vDirection.y = -G::DummyCmd.sidemove;
		return;
	}

	tCurRecord.m_bInputDirection = bLocal;
	switch (tCurRecord.m_iMode)
	{
	case MoveEnum::Ground:
		if (!bLocal)
			break;
		else if (Vars::Misc::Movement::AutoStrafe.Value || Vars::Misc::Movement::Bunnyhop.Value && G::OriginalCmd.buttons & IN_JUMP)
			tCurRecord.m_vDirection = tCurRecord.m_vVelocity.Normalized2D() * 520.f, tCurRecord.m_bInputDirection = false;
		break;
	case MoveEnum::Air:
		if (!bLocal)
			break;
		else if (Vars::Misc::Movement::AutoStrafe.Value || tCurRecord.m_vDirection.To2D().IsZero() || pLastRecord && tCurRecord.m_vVelocity.To2D() == pLastRecord->m_vVelocity.To2D())
			tCurRecord.m_vDirection = tCurRecord.m_vVelocity.Normalized2D() * 520.f, tCurRecord.m_bInputDirection = false;
		break;
	case MoveEnum::Swim:
		if (!bLocal)
			tCurRecord.m_vDirection = tCurRecord.m_vVelocity.Normalized() * 520.f, tCurRecord.m_bInputDirection = false;
	}
}

void CMovementSimulation::Store()
{
	if (I::EngineClient->IsPlayingDemo())
		return;

	for (auto pEntity : H::Entities.GetGroup(EntityEnum::PlayerAll))
	{
		auto pPlayer = pEntity->As<CTFPlayer>();
		auto& vRecords = m_mRecords[pPlayer->entindex()];
		if (!pPlayer->IsAlive() || pPlayer->IsAGhost() || pPlayer->m_vecVelocity().IsZero())
		{
			vRecords.clear();
			continue;
		}
		else if (pPlayer->entindex() == I::EngineClient->GetLocalPlayer() || !H::Entities.GetDeltaTime(pPlayer->entindex()) && !pPlayer->IsDormant())
			continue;

		Vec3 vVelocity = pPlayer->m_vecVelocity();
		Vec3 vOrigin = pPlayer->m_vecOrigin();
		// the real input of a networked player is unknown, so keep the direction implied by their velocity but
		// represent the input with a consistent move speed instead of the (arbitrary) current speed
		Vec3 vDirection = vVelocity.Normalized2D() * MOVE_INPUT_SPEED;

		MoveData* pLastRecord = !vRecords.empty() ? &vRecords.front() : nullptr;
		vRecords.emplace_front(
			vDirection,
			pPlayer->m_flSimulationTime(),
			GetMoveMode(pPlayer),
			vVelocity,
			vOrigin
		);
		MoveData& tCurRecord = vRecords.front();
		if (vRecords.size() > 66)
			vRecords.pop_back();

		HandleMovement(pPlayer, pLastRecord, tCurRecord, vRecords);
	}

	for (auto pEntity : H::Entities.GetGroup(EntityEnum::PlayerAll))
	{
		auto pPlayer = pEntity->As<CTFPlayer>();
		auto& vSimTimes = m_mSimTimes[pPlayer->entindex()];
		if (pEntity->entindex() == I::EngineClient->GetLocalPlayer() || !pPlayer->IsAlive() || pPlayer->IsAGhost() || pPlayer->IsDormant())
		{
			vSimTimes.clear();
			continue;
		}

		float flDeltaTime = H::Entities.GetDeltaTime(pPlayer->entindex());
		if (!flDeltaTime)
			continue;

		vSimTimes.push_front(flDeltaTime);
		if (vSimTimes.size() > Vars::Aimbot::Projectile::DeltaCount.Value)
			vSimTimes.pop_back();
	}
}

void CMovementSimulation::StorePlayer(CTFPlayer* pPlayer, CMoveData& tMoveData, float flTime)
{
	auto& vRecords = m_mRecords[pPlayer->entindex()];
	if (!pPlayer->IsAlive() || pPlayer->IsAGhost() || pPlayer->IsDormant() || pPlayer->m_vecVelocity().IsZero())
	{
		vRecords.clear();
		return;
	}

	Vec3 vVelocity = tMoveData.m_vecVelocity;
	Vec3 vOrigin = tMoveData.m_vecAbsOrigin;
	Vec3 vDirection = Math::RotatePoint({ tMoveData.m_flForwardMove, -tMoveData.m_flSideMove, tMoveData.m_flUpMove }, {}, { 0, tMoveData.m_vecViewAngles.y, 0 });

	MoveData* pLastRecord = !vRecords.empty() ? &vRecords.front() : nullptr;
	vRecords.emplace_front(
		vDirection,
		flTime,
		GetMoveMode(pPlayer),
		vVelocity,
		vOrigin
	);
	MoveData& tCurRecord = vRecords.front();
	if (vRecords.size() > 66)
		vRecords.pop_back();

	HandleMovement(pPlayer, pLastRecord, tCurRecord, vRecords);
}

// 2D speed of a record as a fraction of the class max speed, used to weigh how reliable its heading is
static inline float GetSpeedFraction(MoveData& tRecord, float flMaxSpeed)
{
	return flMaxSpeed > 0.f ? tRecord.m_vVelocity.Length2D() / flMaxSpeed : 1.f;
}

// the player slides to a stop on the ground (friction is the only thing slowing them), so they aren't holding a movement input
static bool DetectCoasting(const std::deque<MoveData>& vRecords, float flMaxSpeed)
{
	// without the real server values the expected friction loss is unknown, so the check stays off instead of guessing them
	static auto sv_friction = H::ConVars.FindVar("sv_friction");
	static auto sv_stopspeed = H::ConVars.FindVar("sv_stopspeed");
	if (!sv_friction || !sv_stopspeed || flMaxSpeed <= 0.f)
		return false;

	std::vector<StrafeMath::SpeedSample> vSamples;
	for (size_t i = 0; i < vRecords.size() && vSamples.size() <= size_t(COAST_PAIRS); i++)
	{
		const auto& tRecord = vRecords[i];
		if (tRecord.m_iMode != MoveEnum::Ground)
			return false;

		int iTicks = 0;
		if (i)
		{
			const auto& tNewer = vRecords[i - 1];
			if (tNewer.m_flSimTime <= tRecord.m_flSimTime)
				return false; // duplicate records mean the player went dormant
			iTicks = std::max(TIME_TO_TICKS(tNewer.m_flSimTime - tRecord.m_flSimTime), 1);
		}
		vSamples.push_back({ tRecord.m_vVelocity.Length2D(), iTicks });
	}
	return StrafeMath::IsCoasting(vSamples, sv_friction->GetFloat(), sv_stopspeed->GetFloat(), TICK_INTERVAL, flMaxSpeed, COAST_PAIRS);
}

// the player has been chaining jumps, landing for only a tick or two between long airborne stretches
static bool DetectBunnyHop(const std::deque<MoveData>& vRecords)
{
	std::vector<StrafeMath::ModeSample> vSamples;
	vSamples.reserve(vRecords.size());
	for (size_t i = 0; i < vRecords.size(); i++)
	{
		const auto& tRecord = vRecords[i];
		int iTicks = 0;
		if (i)
		{
			const auto& tNewer = vRecords[i - 1];
			if (tNewer.m_flSimTime <= tRecord.m_flSimTime)
				break; // duplicate records mean the player went dormant
			iTicks = std::max(TIME_TO_TICKS(tNewer.m_flSimTime - tRecord.m_flSimTime), 1);
		}

		StrafeMath::MoveState eState = StrafeMath::MoveState::Other;
		if (tRecord.m_iMode == MoveEnum::Ground)
			eState = StrafeMath::MoveState::Ground;
		else if (tRecord.m_iMode == MoveEnum::Air)
			eState = StrafeMath::MoveState::Air;
		vSamples.push_back({ eState, iTicks });
	}
	return StrafeMath::IsBunnyHopping(vSamples);
}

// translates the measured strafe into the inputs and the starting view of the simulation, only meaningful while airborne
static void ApplyStrafeInputs(MoveStorage& tMoveStorage, const std::deque<MoveData>& vRecords)
{
	tMoveStorage.m_iInputSign = 0;
	if (tMoveStorage.m_bDirectMove)
		return;

	const bool bPredictStrafe = tMoveStorage.m_flAverageYaw || tMoveStorage.m_flStrafeYaw;
	if (!bPredictStrafe)
	{
		tMoveStorage.m_MoveData.m_flForwardMove = tMoveStorage.m_MoveData.m_flSideMove = 0.f;
		return;
	}
	if (vRecords.empty())
		return;

	const auto& tRecord = vRecords.front();
	Vec3 vDirection = tRecord.m_vVelocity;
	if (vDirection.IsZero())
		return;

	const float flYaw = tMoveStorage.m_flAverageYaw ? tMoveStorage.m_flAverageYaw : tMoveStorage.m_flStrafeYaw;
	if (tRecord.m_bInputDirection)
	{	// fix inputs for turning
		int iSign = sign(flYaw);
		float flForward = tMoveStorage.m_MoveData.m_flForwardMove, flSide = tMoveStorage.m_MoveData.m_flSideMove;
		tMoveStorage.m_MoveData.m_flForwardMove = -flSide * iSign, tMoveStorage.m_MoveData.m_flSideMove = flForward * iSign;
		tMoveStorage.m_iInputSign = iSign; // keep the input direction stable through predicted direction changes
	}
	else if (tMoveStorage.m_pPlayer->entindex() != I::EngineClient->GetLocalPlayer() && !tMoveStorage.m_pPlayer->InCond(TF_COND_SHIELD_CHARGE)
		&& !(!tMoveStorage.m_flAverageYaw && tMoveStorage.m_iStrafeHalfPeriod > 0 && tMoveStorage.m_iStrafeRemaining <= 0)) // a phase that reverses on the very first tick has no lag in its current direction
	{	// the simulated view starts on the velocity heading, a strafing player's view is behind it. Without this the first
		// ticks over-turn and the whole predicted path stays rotated by that angle
		const float flLag = StrafeMath::GetAirStrafeStartLag(tMoveStorage.m_MoveData.m_vecVelocity.Length2D(), flYaw);
		tMoveStorage.m_MoveData.m_vecViewAngles.y -= sign(flYaw) * flLag;
	}
}

bool CMovementSimulation::Initialize(CBaseEntity* pEntity, MoveStorage& tMoveStorage, bool bHitchance, bool bStrafe, bool bPredict)
{
	if (!pEntity || !pEntity->IsPlayer() || !pEntity->As<CTFPlayer>()->IsAlive())
	{
		tMoveStorage.m_bInitFailed = tMoveStorage.m_bFailed = true;
		return false;
	}

	auto pPlayer = pEntity->As<CTFPlayer>();
	tMoveStorage.m_pPlayer = pPlayer;
	const bool bLocal = pPlayer->entindex() == I::EngineClient->GetLocalPlayer();

	// store vars
	m_bOldInPrediction = I::Prediction->m_bInPrediction;
	m_bOldFirstTimePredicted = I::Prediction->m_bFirstTimePredicted;
	m_flOldFrametime = I::GlobalVars->frametime;

	// store restore data
	Store(tMoveStorage);

	// the hacks that make it work
	I::MoveHelper->SetHost(pPlayer);
	pPlayer->m_pCurrentCommand() = &G::DummyCmd;
	pPlayer->m_nPlayerState() = TF_STATE_ACTIVE;
	if (pPlayer->m_MoveType() == MOVETYPE_NONE || pPlayer->m_MoveType() == MOVETYPE_OBSERVER)
		pPlayer->m_MoveType() = MOVETYPE_WALK;

	// the newest networked velocity, kept so it can replace the averaged one when the history shows a turn or a slow down
	Vec3 vNewestVelocity = pPlayer->m_vecVelocity();
	bool bAveraged = false;
	if (auto pAvgVelocity = H::Entities.GetAvgVelocity(pPlayer->entindex()))
	{
		pPlayer->m_vecVelocity() = *pAvgVelocity; // only use average velocity here
		bAveraged = true;
	}
	// Clamp velocity to prevent overprediction - ensure it doesn't exceed realistic max speed
	auto ClampVelocity = [&](Vec3& vVelocity)
		{
			float flMaxSpeed = SDK::MaxSpeed(pPlayer, true, false);
			float flCurrentSpeed = vVelocity.Length2D();
			if (flCurrentSpeed > flMaxSpeed * 1.5f) // Allow some headroom for strafing peaks
			{
				float flScale = (flMaxSpeed * 1.5f) / flCurrentSpeed;
				vVelocity.x *= flScale;
				vVelocity.y *= flScale;
			}
		};
	if (bAveraged)
		ClampVelocity(pPlayer->m_vecVelocity());

	pPlayer->m_bDucked() = pPlayer->IsDucking() && !pPlayer->IsDormant();
	pPlayer->m_fFlags() &= ~FL_DUCKING; // breaks origin's z if FL_DUCKING is not removed
	pPlayer->m_flDucktime() = 0.f;
	pPlayer->m_flDuckJumpTime() = 0.f;
	pPlayer->m_bDucking() = false;
	pPlayer->m_bInDuckJump() = false;

	if (!bLocal)
	{
		pPlayer->m_vecBaseVelocity() = Vec3(); // residual basevelocity causes issues
		if (pPlayer->IsOnGround() && !pPlayer->IsDormant())
		{
			pPlayer->m_vecVelocity().z = std::min(pPlayer->m_vecVelocity().z, 0.f); // step fix
			vNewestVelocity.z = std::min(vNewestVelocity.z, 0.f);
		}
		else
			pPlayer->m_hGroundEntity() = nullptr; // fix for velocity.z being set to 0 even if in air

		if (!pPlayer->IsDormant() && DetectBunnyHop(m_mRecords[pPlayer->entindex()]))
			tMoveStorage.m_bBunnyHop = true;
	}
	else if (Vars::Misc::Movement::Bunnyhop.Value && G::OriginalCmd.buttons & IN_JUMP)
		tMoveStorage.m_bBunnyHop = true;

	// setup move data
	SetupMoveData(tMoveStorage);
	if (CheckStuck(tMoveStorage))
	{
		tMoveStorage.m_bFailed = true;
		return true;
	}

	// calculate strafe if desired
	if (!StrafePrediction(tMoveStorage, bStrafe, bHitchance))
	{
		tMoveStorage.m_bFailed = true;
		return false;
	}

	// a grounded player that is only sliding to a stop isn't holding an input, the simulation would accelerate them again otherwise
	const bool bCoast = !bLocal && tMoveStorage.m_bDirectMove && pPlayer->IsOnGround() && !pPlayer->IsSwimming() && !pPlayer->IsDormant() && !pPlayer->InCond(TF_COND_SHIELD_CHARGE)
		&& DetectCoasting(m_mRecords[pPlayer->entindex()], tMoveStorage.m_MoveData.m_flMaxSpeed);
	if (bCoast)
		tMoveStorage.m_MoveData.m_flForwardMove = tMoveStorage.m_MoveData.m_flSideMove = 0.f;

	// the averaged velocity trails behind a heading that is turning or a speed that is dropping, and the strafe and coast
	// models extrapolate from the newest sample, so start from the newest velocity instead
	if (bAveraged && (tMoveStorage.m_flAverageYaw || tMoveStorage.m_flStrafeYaw || bCoast))
	{
		ClampVelocity(vNewestVelocity);
		pPlayer->m_vecVelocity() = vNewestVelocity;

		SetupMoveData(tMoveStorage);
		ApplyStrafeInputs(tMoveStorage, m_mRecords[pPlayer->entindex()]);
		if (bCoast)
			tMoveStorage.m_MoveData.m_flForwardMove = tMoveStorage.m_MoveData.m_flSideMove = 0.f;
	}

	tMoveStorage.m_vPath = { tMoveStorage.m_MoveData.m_vecAbsOrigin };
	if (bPredict)
	{
		for (int i = 0; i < H::Entities.GetChoke(pPlayer->entindex()); i++)
			RunTick(tMoveStorage);
	}

	return true;
}

void CMovementSimulation::SetupMoveData(MoveStorage& tMoveStorage)
{
	tMoveStorage.m_MoveData.m_bFirstRunOfFunctions = false;
	tMoveStorage.m_MoveData.m_bGameCodeMovedPlayer = false;
	tMoveStorage.m_MoveData.m_nPlayerHandle = tMoveStorage.m_pPlayer->As<IHandleEntity>()->GetRefEHandle();

	tMoveStorage.m_MoveData.m_vecAbsOrigin = tMoveStorage.m_pPlayer->m_vecOrigin();
	tMoveStorage.m_MoveData.m_vecVelocity = tMoveStorage.m_pPlayer->m_vecVelocity();
	tMoveStorage.m_MoveData.m_flMaxSpeed = SDK::MaxSpeed(tMoveStorage.m_pPlayer);
	tMoveStorage.m_MoveData.m_flClientMaxSpeed = tMoveStorage.m_MoveData.m_flMaxSpeed;

	if (!tMoveStorage.m_MoveData.m_vecVelocity.To2D().IsZero())
	{
		int iIndex = tMoveStorage.m_pPlayer->entindex();
		if (iIndex == I::EngineClient->GetLocalPlayer() && G::CurrentUserCmd)
			tMoveStorage.m_MoveData.m_vecViewAngles = G::CurrentUserCmd->viewangles;
		else
		{
			if (!tMoveStorage.m_pPlayer->InCond(TF_COND_SHIELD_CHARGE))
				tMoveStorage.m_MoveData.m_vecViewAngles = { 0.f, Math::VectorAngles(tMoveStorage.m_MoveData.m_vecVelocity).y, 0.f };
			else
				tMoveStorage.m_MoveData.m_vecViewAngles = H::Entities.GetEyeAngles(iIndex);
		}

		const auto& vRecords = m_mRecords[iIndex];
		if (!vRecords.empty())
		{
			auto& tRecord = vRecords.front();
			if (!tRecord.m_vDirection.IsZero())
			{
				G::DummyCmd.forwardmove = tRecord.m_vDirection.x;
				G::DummyCmd.sidemove = -tRecord.m_vDirection.y;
				G::DummyCmd.upmove = tRecord.m_vDirection.z;
				SDK::FixMovement(&G::DummyCmd, {}, tMoveStorage.m_MoveData.m_vecViewAngles);
				tMoveStorage.m_MoveData.m_flForwardMove = G::DummyCmd.forwardmove;
				tMoveStorage.m_MoveData.m_flSideMove = G::DummyCmd.sidemove;
				tMoveStorage.m_MoveData.m_flUpMove = G::DummyCmd.upmove;
			}
		}
	}

	tMoveStorage.m_MoveData.m_vecAngles = tMoveStorage.m_MoveData.m_vecOldAngles = tMoveStorage.m_MoveData.m_vecViewAngles;
	if (auto pConstraintEntity = tMoveStorage.m_pPlayer->m_hConstraintEntity().Get())
		tMoveStorage.m_MoveData.m_vecConstraintCenter = pConstraintEntity->GetAbsOrigin();
	else
		tMoveStorage.m_MoveData.m_vecConstraintCenter = tMoveStorage.m_pPlayer->m_vecConstraintCenter();
	tMoveStorage.m_MoveData.m_flConstraintRadius = tMoveStorage.m_pPlayer->m_flConstraintRadius();
	tMoveStorage.m_MoveData.m_flConstraintWidth = tMoveStorage.m_pPlayer->m_flConstraintWidth();
	tMoveStorage.m_MoveData.m_flConstraintSpeedFactor = tMoveStorage.m_pPlayer->m_flConstraintSpeedFactor();

	tMoveStorage.m_flPredictedDelta = GetPredictedDelta(tMoveStorage.m_pPlayer);
	tMoveStorage.m_flSimTime = tMoveStorage.m_pPlayer->m_flSimulationTime();
	tMoveStorage.m_flPredictedSimTime = tMoveStorage.m_flSimTime + tMoveStorage.m_flPredictedDelta;
	tMoveStorage.m_vPredictedOrigin = tMoveStorage.m_MoveData.m_vecAbsOrigin;
	tMoveStorage.m_bDirectMove = tMoveStorage.m_pPlayer->IsOnGround() || tMoveStorage.m_pPlayer->IsSwimming();
}

bool CMovementSimulation::CheckStuck(MoveStorage& tMoveStorage)
{
	I::GameMovement->player = I::GameMovement->m_pTFPlayer = tMoveStorage.m_pPlayer, I::GameMovement->mv = &tMoveStorage.m_MoveData;
	SetBounds(tMoveStorage.m_pPlayer);
	bool bReturn = I::GameMovement->CheckStuck();
	RestoreBounds(tMoveStorage.m_pPlayer);
	return bReturn;
}

static inline float GetFrictionScale(float flVelocityXY, float flTurn, float flVelocityZ, float flMin = 50.f, float flMax = 150.f)
{
	if (0.f >= flVelocityZ || flVelocityZ > 250.f)
		return 1.f;

	static auto sv_airaccelerate = H::ConVars.FindVar("sv_airaccelerate");
	float flScale = std::max(sv_airaccelerate ? sv_airaccelerate->GetFloat() : 1.f, 1.f);
	flMin *= flScale, flMax *= flScale;

	// entity friction will be 0.25f if velocity is between 0.f and 250.f
	return Math::RemapVal(fabsf(flVelocityXY * flTurn), flMin, flMax, 1.f, 0.25f);
}

//#define VISUALIZE_RECORDS
#ifdef VISUALIZE_RECORDS
static inline void VisualizeRecords(MoveData& tRecord1, MoveData& tRecord2, Color_t tColor, float flStraightFuzzyValue)
{
	static int iStaticTickcount = I::GlobalVars->tickcount;
	if (I::GlobalVars->tickcount != iStaticTickcount)
	{
		G::LineStorage.clear();
		iStaticTickcount = I::GlobalVars->tickcount;
	}

	const float flYaw1 = Math::VectorAngles(tRecord1.m_vDirection).y, flYaw2 = Math::VectorAngles(tRecord2.m_vDirection).y;
	const float flTime1 = tRecord1.m_flSimTime, flTime2 = tRecord2.m_flSimTime;
	const int iTicks = std::max(TIME_TO_TICKS(flTime1 - flTime2), 1);
	const float flYaw = Math::NormalizeAngle(flYaw1 - flYaw2);
	const bool bStraight = fabsf(flYaw) * tRecord1.m_vVelocity.Length2D() * iTicks < flStraightFuzzyValue; // dumb way to get straight bool

	G::LineStorage.emplace_back(std::pair<Vec3, Vec3>(tRecord1.m_vOrigin, tRecord2.m_vOrigin), I::GlobalVars->curtime + 5.f, tColor);
	G::LineStorage.emplace_back(std::pair<Vec3, Vec3>(tRecord1.m_vOrigin, tRecord1.m_vOrigin + Vec3(0, 0, 5)), I::GlobalVars->curtime + 5.f, tColor);
	if (!bStraight && flYaw)
	{
		Vec3 vVelocity = tRecord1.m_vVelocity.Normalized2D() * 5;
		vVelocity = Math::RotatePoint(vVelocity, {}, { 0, flYaw > 0 ? 90.f : -90.f, 0 });
		if (Vars::Aimbot::Projectile::MovesimFrictionFlags.Value & Vars::Aimbot::Projectile::MovesimFrictionFlagsEnum::CalculateIncrease && tRecord1.m_iMode == MoveEnum::Air)
			vVelocity /= GetFrictionScale(tRecord1.m_vVelocity.Length2D(), flYaw, tRecord1.m_vVelocity.z + SDK::GetGravity() * TICK_INTERVAL, 0.f, 56.f);
		G::LineStorage.emplace_back(std::pair<Vec3, Vec3>(tRecord1.m_vOrigin, tRecord1.m_vOrigin + vVelocity), I::GlobalVars->curtime + 5.f, tColor);
	}
}
#endif

struct YawDiffState
{
	int m_iChanges = 0;
	int m_iStartTick = 0;
	int m_iLastSign = 0;
	bool m_bLastZero = false;
};

// direction change of a single movement sample, normalized to its stored tick count by the caller
static inline float GetStrafeYaw(MoveData& tRecord1, MoveData& tRecord2, float flMaxSpeed, int& iTicks)
{
	const float flYaw1 = Math::VectorAngles(tRecord1.m_vDirection).y, flYaw2 = Math::VectorAngles(tRecord2.m_vDirection).y;
	iTicks = std::max(TIME_TO_TICKS(tRecord1.m_flSimTime - tRecord2.m_flSimTime), 1);

	float flYaw = Math::NormalizeAngle(flYaw1 - flYaw2);
	if (flMaxSpeed && tRecord1.m_iMode != MoveEnum::Air)
		flYaw *= std::clamp(tRecord1.m_vVelocity.Length2D() / flMaxSpeed, 0.f, 1.f);
	if (Vars::Aimbot::Projectile::MovesimFrictionFlags.Value & Vars::Aimbot::Projectile::MovesimFrictionFlagsEnum::CalculateIncrease && tRecord1.m_iMode == MoveEnum::Air)
		flYaw /= GetFrictionScale(tRecord1.m_vVelocity.Length2D(), flYaw, tRecord1.m_vVelocity.z + SDK::GetGravity() * TICK_INTERVAL, 0.f, 56.f);
	return flYaw;
}

static inline bool GetYawDifference(MoveData& tRecord1, MoveData& tRecord2, bool bStart, float flYaw, int iTicks, float flStraightFuzzyValue, YawDiffState& tState, int iMaxChanges = 0, int iMaxChangeTime = 0)
{
	if (fabsf(flYaw) > STRAFE_MAX_SAMPLE_YAW)
		return false;

	const int iLastSign = tState.m_iLastSign;
	const bool bLastZero = tState.m_bLastZero;
	const int iCurrSign = tState.m_iLastSign = flYaw ? sign(flYaw) : tState.m_iLastSign;
	const bool bCurrZero = tState.m_bLastZero = !flYaw;

	const bool bChanged = iCurrSign != iLastSign || bCurrZero && bLastZero;
	const bool bStraight = fabsf(flYaw) * tRecord1.m_vVelocity.Length2D() * iTicks < flStraightFuzzyValue; // dumb way to get straight bool

	if (bStart)
	{
		tState.m_iChanges = 0, tState.m_iStartTick = TIME_TO_TICKS(tRecord1.m_flSimTime);
		if (bStraight && ++tState.m_iChanges > iMaxChanges)
			return false;
		return true;
	}
	else
	{
		if ((bChanged || bStraight) && ++tState.m_iChanges > iMaxChanges)
			return false;
		return tState.m_iChanges && tState.m_iStartTick - TIME_TO_TICKS(tRecord2.m_flSimTime) > iMaxChangeTime ? false : true;
	}
}

void CMovementSimulation::GetAverageYaw(MoveStorage& tMoveStorage, int iSamples)
{
	auto pPlayer = tMoveStorage.m_pPlayer;
	bool bLocal = pPlayer->entindex() == I::EngineClient->GetLocalPlayer();
	auto& vRecords = m_mRecords[pPlayer->entindex()];

	// prediction state is rebuilt from the current movement history every time
	tMoveStorage.m_flAverageYaw = 0.f;
	tMoveStorage.m_flStrafeYaw = 0.f;
	tMoveStorage.m_iStrafeHalfPeriod = tMoveStorage.m_iStrafeRemaining = 0;
	tMoveStorage.m_iInputSign = 0;

	if (vRecords.empty())
		return;

	bool bGround = tMoveStorage.m_bDirectMove; int iMinimumStrafes = 4;
	float flMaxSpeed = SDK::MaxSpeed(tMoveStorage.m_pPlayer, false, true);
	float flLowMinimumDistance = bGround ? Vars::Aimbot::Projectile::GroundLowMinimumDistance.Value : Vars::Aimbot::Projectile::AirLowMinimumDistance.Value;
	float flLowMinimumSamples = bGround ? Vars::Aimbot::Projectile::GroundLowMinimumSamples.Value : Vars::Aimbot::Projectile::AirLowMinimumSamples.Value;
	float flHighMinimumDistance = bGround ? Vars::Aimbot::Projectile::GroundHighMinimumDistance.Value : Vars::Aimbot::Projectile::AirHighMinimumDistance.Value;
	float flHighMinimumSamples = bGround ? Vars::Aimbot::Projectile::GroundHighMinimumSamples.Value : Vars::Aimbot::Projectile::AirHighMinimumSamples.Value;

	// heading of the consistent strafe window, newest record first. The heading is unwrapped and relative to the newest record,
	// so the turn rate is the slope of this series instead of only the difference between its two ends
	std::vector<StrafeMath::HeadingSample> vHeading;
	vHeading.push_back({ 0.f, 0.f, StrafeMath::GetSampleWeight(0.f, GetSpeedFraction(vRecords.front(), flMaxSpeed)) });
	float flHeading = 0.f; int iTicks = 0, iSkips = 0; int iMinimum = flLowMinimumSamples;
	YawDiffState tYawState = {};
	iSamples = std::min(iSamples, int(vRecords.size()));
	size_t i = 1; for (; i < iSamples; i++)
	{
		auto& tRecord1 = vRecords[i - 1];
		auto& tRecord2 = vRecords[i];
		if (tRecord1.m_iMode != tRecord2.m_iMode)
		{
			iSkips++;
			continue;
		}
		if (tRecord1.m_flSimTime <= tRecord2.m_flSimTime)
			break; // duplicate records mean the player went dormant, their movement history is unusable

		bGround = tRecord1.m_iMode != MoveEnum::Air;
		float flStraightFuzzyValue = bGround ? Vars::Aimbot::Projectile::GroundStraightFuzzyValue.Value : Vars::Aimbot::Projectile::AirStraightFuzzyValue.Value;
		int iMaxChanges = bLocal ? 0 : bGround ? Vars::Aimbot::Projectile::GroundMaxChanges.Value : Vars::Aimbot::Projectile::AirMaxChanges.Value;
		int iMaxChangeTime = bLocal ? 0 : bGround ? Vars::Aimbot::Projectile::GroundMaxChangeTime.Value : Vars::Aimbot::Projectile::AirMaxChangeTime.Value;
		iMinimumStrafes = 4 + iMaxChanges;
#ifdef VISUALIZE_RECORDS
		VisualizeRecords(tRecord1, tRecord2, { 255, 0, 0 }, flStraightFuzzyValue);
#endif

		int iSampleTicks = 0;
		float flYaw = GetStrafeYaw(tRecord1, tRecord2, flMaxSpeed, iSampleTicks);
		bool bResult = GetYawDifference(tRecord1, tRecord2, !iTicks, flYaw, iSampleTicks, flStraightFuzzyValue, tYawState, iMaxChanges, iMaxChangeTime);
		SDK::Output("GetYawDifference", std::format("{} ({}): {}, {}", i, iTicks, flYaw, bResult).c_str(), { 50, 127, 75 }, Vars::Debug::Logging.Value);
		if (!bResult)
			break;

		iTicks += iSampleTicks;
		flHeading -= flYaw; // the older record pointed this far behind the newer one
		vHeading.push_back({ float(iTicks), flHeading, StrafeMath::GetSampleWeight(float(iTicks), GetSpeedFraction(tRecord2, flMaxSpeed)) });
	}
#ifdef VISUALIZE_RECORDS
	size_t i2 = i; for (; i2 < iSamples; i2++)
	{
		auto& tRecord1 = vRecords[i2 - 1];
		auto& tRecord2 = vRecords[i2];

		float flStraightFuzzyValue = bGround ? Vars::Aimbot::Projectile::GroundStraightFuzzyValue.Value : Vars::Aimbot::Projectile::AirStraightFuzzyValue.Value;
		VisualizeRecords(tRecord1, tRecord2, { 0, 0, 0 }, flStraightFuzzyValue);
	}
	/*
	for (; i2 < vRecords.size(); i2++)
	{
		auto& tRecord1 = vRecords[i2 - 1];
		auto& tRecord2 = vRecords[i2];

		float flStraightFuzzyValue = bGround ? Vars::Aimbot::Projectile::GroundStraightFuzzyValue.Value : Vars::Aimbot::Projectile::AirStraightFuzzyValue.Value;
		VisualizeRecords(tRecord1, tRecord2, { 0, 0, 0, 100 }, flStraightFuzzyValue);
	}
	*/
#endif

	float flAverageYaw = 0.f;
	bool bAverage = false;
	if (i > size_t(iMinimumStrafes + iSkips)) // valid strafes not high enough
	{
		if (!bLocal)
		{
			float flDistance = 0.f;
			if (auto pLocal = H::Entities.GetLocal())
				flDistance = pLocal->m_vecOrigin().DistTo(tMoveStorage.m_pPlayer->m_vecOrigin());
			iMinimum = flDistance < flLowMinimumDistance ? flLowMinimumSamples : Math::RemapVal(flDistance, flLowMinimumDistance, flHighMinimumDistance, flLowMinimumSamples + 1, flHighMinimumSamples);
		}

		float flRate = 0.f;
		if (StrafeMath::FitHeadingRate(vHeading, flRate))
		{	// fewer observed ticks than the minimum pull the rate towards zero, the further away the target the more samples it needs
			flAverageYaw = flRate * float(iTicks) / float(std::max({ iTicks, iMinimum, 1 }));
			if (fabsf(flAverageYaw) >= STRAFE_MIN_YAW)
				bAverage = true;
		}
	}

	// a player that keeps changing their strafe direction never accumulates a meaningful average yaw, so also
	// measure the newest uninterrupted phase and the period at which the direction reverses
	std::vector<StrafeMath::PhaseSample> vPhaseSamples;
	{
		int iScannedTicks = 0;
		const int iPhaseRecords = std::min(int(vRecords.size()), STRAFE_PHASE_RECORDS);
		for (int j = 1; j < iPhaseRecords && iScannedTicks < STRAFE_PHASE_WINDOW; j++)
		{
			auto& tRecord1 = vRecords[j - 1];
			auto& tRecord2 = vRecords[j];
			if (tRecord1.m_iMode != tRecord2.m_iMode || tRecord1.m_flSimTime <= tRecord2.m_flSimTime)
				break;

			int iSampleTicks = 0;
			float flYaw = GetStrafeYaw(tRecord1, tRecord2, flMaxSpeed, iSampleTicks);
			if (fabsf(flYaw) > STRAFE_MAX_SAMPLE_YAW)
				break;

			vPhaseSamples.push_back({ flYaw, iSampleTicks });
			iScannedTicks += iSampleTicks;
		}
	}
	const StrafeMath::PhaseResult tPhase = StrafeMath::AnalyzePhases(vPhaseSamples, STRAFE_SIGN_DEADBAND, STRAFE_PHASE_WINDOW);

	// phase prediction only applies to strafing in the air, where the input direction rotates along with the view
	const float flPhaseRate = tPhase.m_flRate;
	bool bPhase = !tMoveStorage.m_bDirectMove && tPhase.m_iCurrentSamples >= 2 && tPhase.m_iChanges && fabsf(flPhaseRate) >= STRAFE_MIN_YAW;
	if (bPhase && !tPhase.m_iHalfPeriod && tPhase.m_iCurrentTicks > STRAFE_PHASE_WINDOW / 2)
		bPhase = false;	// a long standing phase without a measured period can't be extrapolated safely
	if (bPhase && bAverage && tPhase.m_bStale)
		bPhase = false;	// a settled consistent turn is better described by the average yaw

	bool bUsePhase = bPhase;
	if (bPhase && bAverage && tPhase.m_iChanges < 2)
	{	// a single direction change shouldn't override a stable average unless the new phase has settled
		bUsePhase = sign(flAverageYaw) != sign(flPhaseRate) && tPhase.m_iCurrentSamples >= 3;
	}

	if (bUsePhase)
	{
		tMoveStorage.m_flStrafeYaw = std::clamp(flPhaseRate, -STRAFE_MAX_YAW, STRAFE_MAX_YAW);
		tMoveStorage.m_iStrafeHalfPeriod = tPhase.m_iHalfPeriod;
		tMoveStorage.m_iStrafeRemaining = tPhase.m_iHalfPeriod
			? std::max(tPhase.m_iHalfPeriod - tPhase.m_iCurrentTicks, 0)
			: std::clamp(tPhase.m_iCurrentTicks, 1, STRAFE_UNKNOWN_PERIOD_TICKS);
		SDK::Output("MovementSimulation", std::format("flStrafeYaw calculated to {} from {} ({} period, {} changes, {} ticks left){}", tMoveStorage.m_flStrafeYaw, tPhase.m_iCurrentTicks, tPhase.m_iHalfPeriod, tPhase.m_iChanges, tMoveStorage.m_iStrafeRemaining, bLocal ? " (local)" : "").c_str(), { 100, 255, 150 }, Vars::Debug::Logging.Value);
	}
	else if (bAverage)
	{
		tMoveStorage.m_flAverageYaw = flAverageYaw;
		SDK::Output("MovementSimulation", std::format("flAverageYaw calculated to {} from {} ({}){}", flAverageYaw, iTicks, iMinimum, bLocal ? " (local)" : "").c_str(), { 100, 255, 150 }, Vars::Debug::Logging.Value);
	}
}

bool CMovementSimulation::StrafePrediction(MoveStorage& tMoveStorage, bool bStrafe, bool bHitchance)
{
	tMoveStorage.m_iInputSign = 0;
	if (bStrafe && Vars::Aimbot::Projectile::StrafePrediction.Value & (tMoveStorage.m_bDirectMove ? Vars::Aimbot::Projectile::StrafePredictionEnum::Ground : Vars::Aimbot::Projectile::StrafePredictionEnum::Air))
	{
		int iStrafeSamples = tMoveStorage.m_bDirectMove
			? Vars::Aimbot::Projectile::GroundSamples.Value
			: Vars::Aimbot::Projectile::AirSamples.Value;
		iStrafeSamples = std::max(iStrafeSamples, 1); // the chunk maths below divides by it

		GetAverageYaw(tMoveStorage, iStrafeSamples);

		// really hope this doesn't work like shit
		if (bHitchance && !tMoveStorage.m_pPlayer->m_vecVelocity().IsZero() && Vars::Aimbot::Projectile::HitChance.Value)
		{
			const auto& vRecords = m_mRecords[tMoveStorage.m_pPlayer->entindex()];
			const auto iSamples = vRecords.size();

			const size_t iPairs = iSamples > 1 ? iSamples - 1 : 0;
			const float flChunks = std::max(float((iPairs + iStrafeSamples - 1) / iStrafeSamples), 1.f);
			float flCurrentChance = 1.f, flAverageYaw = 0.f, flAverageAbsYaw = 0.f; int iChunkPairs = 0;
			for (size_t i = 0; i < iSamples; i++)
			{
				if (i + 1 >= iSamples)
					break;

				const auto& pRecord1 = vRecords[i], & pRecord2 = vRecords[i + 1];
				if (pRecord1.m_flSimTime > pRecord2.m_flSimTime) // duplicate records carry no direction change
				{
					const float flYaw1 = Math::VectorAngles(pRecord1.m_vDirection).y, flYaw2 = Math::VectorAngles(pRecord2.m_vDirection).y;
					const float flTime1 = pRecord1.m_flSimTime, flTime2 = pRecord2.m_flSimTime;
					const int iTicks = std::max(TIME_TO_TICKS(flTime1 - flTime2), 1);

					const float flYaw = Math::NormalizeAngle(flYaw1 - flYaw2) / iTicks;
					flAverageYaw += flYaw;
					flAverageAbsYaw += fabsf(flYaw);
					iChunkPairs++;
				}

				if ((i + 1) % iStrafeSamples == 0 || i + 2 >= iSamples)
				{
					if (iChunkPairs)
					{
						flAverageYaw /= iChunkPairs;
						flAverageAbsYaw /= iChunkPairs;
						// an alternating strafe has no net chunk yaw, so compare the turn magnitude instead of the signed average
						const bool bConsistent = tMoveStorage.m_flStrafeYaw
							? fabsf(flAverageAbsYaw - fabsf(tMoveStorage.m_flStrafeYaw)) <= std::max(0.5f, fabsf(tMoveStorage.m_flStrafeYaw) * 0.5f)
							: fabsf(tMoveStorage.m_flAverageYaw - flAverageYaw) <= 0.5f;
						if (!bConsistent)
							flCurrentChance -= 1.f / flChunks;
					}
					flAverageYaw = flAverageAbsYaw = 0.f, iChunkPairs = 0;
				}
			}

			if (flCurrentChance < Vars::Aimbot::Projectile::HitChance.Value / 100)
			{
				SDK::Output("MovementSimulation", std::format("Hitchance ({}% < {}%)", flCurrentChance * 100, Vars::Aimbot::Projectile::HitChance.Value).c_str(), { 80, 200, 120 }, Vars::Debug::Logging.Value);
				return false;
			}
		}
	}

	ApplyStrafeInputs(tMoveStorage, m_mRecords[tMoveStorage.m_pPlayer->entindex()]);
	return true;
}

bool CMovementSimulation::SetDuck(MoveStorage& tMoveStorage, bool bDuck) // this only touches origin, bounds
{
	if (bDuck == tMoveStorage.m_pPlayer->m_bDucked())
		return true;

	auto pGameRules = I::TFGameRules();
	auto pViewVectors = pGameRules ? pGameRules->GetViewVectors() : nullptr;
	float flScale = tMoveStorage.m_pPlayer->m_flModelScale();

	if (!tMoveStorage.m_pPlayer->IsOnGround())
	{
		Vec3 vHullMins = (pViewVectors ? pViewVectors->m_vHullMin : Vec3(-24, -24, 0)) * flScale;
		Vec3 vHullMaxs = (pViewVectors ? pViewVectors->m_vHullMax : Vec3(24, 24, 82)) * flScale;
		Vec3 vDuckHullMins = (pViewVectors ? pViewVectors->m_vDuckHullMin : Vec3(-24, -24, 0)) * flScale;
		Vec3 vDuckHullMaxs = (pViewVectors ? pViewVectors->m_vDuckHullMax : Vec3(24, 24, 62)) * flScale;

		if (bDuck)
			tMoveStorage.m_MoveData.m_vecAbsOrigin += (vHullMaxs - vHullMins) - (vDuckHullMaxs - vDuckHullMins);
		else
		{
			Vec3 vOrigin = tMoveStorage.m_MoveData.m_vecAbsOrigin - ((vHullMaxs - vHullMins) - (vDuckHullMaxs - vDuckHullMins));

			CGameTrace trace = {};
			CTraceFilterWorldAndPropsOnly filter = {};
			SDK::TraceHull(vOrigin, vOrigin, vHullMins, vHullMaxs, tMoveStorage.m_pPlayer->SolidMask(), &filter, &trace);
			if (trace.DidHit())
				return false;

			tMoveStorage.m_MoveData.m_vecAbsOrigin = vOrigin;
		}
	}
	tMoveStorage.m_pPlayer->m_bDucked() = bDuck;

	return true;
}

void CMovementSimulation::SetBounds(CTFPlayer* pPlayer)
{
	if (pPlayer->entindex() == I::EngineClient->GetLocalPlayer())
		return;

	// fixes issues with origin compression
	if (auto pGameRules = I::TFGameRules())
	{
		if (auto pViewVectors = pGameRules->GetViewVectors())
		{
			pViewVectors->m_vHullMin = Vec3(-24, -24, 0) + PLAYER_ORIGIN_COMPRESSION;
			pViewVectors->m_vHullMax = Vec3(24, 24, 82) - PLAYER_ORIGIN_COMPRESSION;
			pViewVectors->m_vDuckHullMin = Vec3(-24, -24, 0) + PLAYER_ORIGIN_COMPRESSION;
			pViewVectors->m_vDuckHullMax = Vec3(24, 24, 62) - PLAYER_ORIGIN_COMPRESSION;
		}
	}
}

void CMovementSimulation::RestoreBounds(CTFPlayer* pPlayer)
{
	if (pPlayer->entindex() == I::EngineClient->GetLocalPlayer())
		return;

	if (auto pGameRules = I::TFGameRules())
	{
		if (auto pViewVectors = pGameRules->GetViewVectors())
		{
			pViewVectors->m_vHullMin = Vec3(-24, -24, 0);
			pViewVectors->m_vHullMax = Vec3(24, 24, 82);
			pViewVectors->m_vDuckHullMin = Vec3(-24, -24, 0);
			pViewVectors->m_vDuckHullMax = Vec3(24, 24, 62);
		}
	}
}

static inline void SetVelocityInputs(MoveStorage& tMoveStorage)
{
	Vec3 vDirection = tMoveStorage.m_MoveData.m_vecVelocity.Normalized2D() * 520.f;
	G::DummyCmd.forwardmove = vDirection.x, G::DummyCmd.sidemove = -vDirection.y;
	SDK::FixMovement(&G::DummyCmd, {}, tMoveStorage.m_MoveData.m_vecViewAngles);
	tMoveStorage.m_MoveData.m_flForwardMove = G::DummyCmd.forwardmove, tMoveStorage.m_MoveData.m_flSideMove = G::DummyCmd.sidemove;
}

void CMovementSimulation::RunTick(MoveStorage& tMoveStorage, bool bPath, RunTickCallback* pCallback)
{
	if (tMoveStorage.m_bFailed || !tMoveStorage.m_pPlayer || !tMoveStorage.m_pPlayer->IsPlayer())
		return;

	// make sure frametime and prediction vars are right
	I::Prediction->m_bInPrediction = true;
	I::Prediction->m_bFirstTimePredicted = false;
	I::GlobalVars->frametime = I::Prediction->m_bEnginePaused ? 0.f : TICK_INTERVAL;
	SetBounds(tMoveStorage.m_pPlayer);

	if (tMoveStorage.m_pPlayer->InCond(TF_COND_SHIELD_CHARGE))
	{
		static auto tf_demoman_charge_drain_time = H::ConVars.FindVar("tf_demoman_charge_drain_time");

		float flDrainTime = SDK::AttribHookValue(tf_demoman_charge_drain_time->GetFloat(), "mod_charge_time", tMoveStorage.m_pPlayer);
		tMoveStorage.m_pPlayer->m_flChargeMeter() -= TICK_INTERVAL * 100.f / flDrainTime;

		if (tMoveStorage.m_pPlayer->m_flChargeMeter() <= 0.f)
		{
			tMoveStorage.m_pPlayer->RemoveCond(TF_COND_SHIELD_CHARGE);
			tMoveStorage.m_MoveData.m_flMaxSpeed = tMoveStorage.m_MoveData.m_flClientMaxSpeed = SDK::MaxSpeed(tMoveStorage.m_pPlayer);
			tMoveStorage.m_pPlayer->m_flMaxspeed() = tMoveStorage.m_MoveData.m_flMaxSpeed;
		}
	}

	// pick the turn rate for this tick, alternating strafes reverse it every half period
	float flAppliedYaw = tMoveStorage.m_flAverageYaw, flCorrection = 0.f;
	if (!flAppliedYaw && tMoveStorage.m_flStrafeYaw)
	{
		if (tMoveStorage.m_iStrafeHalfPeriod > 0)
		{
			if (tMoveStorage.m_iStrafeRemaining <= 0)
			{
				tMoveStorage.m_flStrafeYaw *= -1;
				tMoveStorage.m_iStrafeRemaining = tMoveStorage.m_iStrafeHalfPeriod;
			}
			tMoveStorage.m_iStrafeRemaining--;
		}
		else if (--tMoveStorage.m_iStrafeRemaining < 0)
			tMoveStorage.m_flStrafeYaw = 0.f, tMoveStorage.m_iStrafeRemaining = 0; // observed phase is over, stop turning rather than guessing a reversal
		flAppliedYaw = tMoveStorage.m_flStrafeYaw;
	}

	if (flAppliedYaw || tMoveStorage.m_iInputSign)
	{
		float flMult = 1.f;
		if (!tMoveStorage.m_bDirectMove && !tMoveStorage.m_pPlayer->InCond(TF_COND_SHIELD_CHARGE))
		{
			// the inputs of a player with a known input direction are rotated alongside the view, so the
			// correction keeps using the sign they were rotated by instead of following the predicted phase
			const int iSign = tMoveStorage.m_iInputSign ? tMoveStorage.m_iInputSign : sign(flAppliedYaw);
			flCorrection = 90.f * iSign;
			if (flAppliedYaw && Vars::Aimbot::Projectile::MovesimFrictionFlags.Value & Vars::Aimbot::Projectile::MovesimFrictionFlagsEnum::RunReduce)
				flMult = GetFrictionScale(tMoveStorage.m_MoveData.m_vecVelocity.Length2D(), flAppliedYaw, tMoveStorage.m_MoveData.m_vecVelocity.z + SDK::GetGravity() * TICK_INTERVAL);
		}
		tMoveStorage.m_MoveData.m_vecViewAngles.y += flAppliedYaw * flMult + flCorrection;
	}

	float flOldSpeed = tMoveStorage.m_MoveData.m_flClientMaxSpeed;
	if (tMoveStorage.m_pPlayer->m_bDucked() && tMoveStorage.m_pPlayer->IsOnGround() && !tMoveStorage.m_pPlayer->IsSwimming())
		tMoveStorage.m_MoveData.m_flClientMaxSpeed /= 3;

	if (tMoveStorage.m_bBunnyHop && tMoveStorage.m_pPlayer->IsOnGround() && !tMoveStorage.m_pPlayer->m_bDucked())
	{
		tMoveStorage.m_MoveData.m_nOldButtons = 0;
		tMoveStorage.m_MoveData.m_nButtons |= IN_JUMP;
	}

	I::GameMovement->ProcessMovement(tMoveStorage.m_pPlayer, &tMoveStorage.m_MoveData);
	if (pCallback)
		(*pCallback)(tMoveStorage.m_MoveData);

	tMoveStorage.m_MoveData.m_flClientMaxSpeed = flOldSpeed;

	tMoveStorage.m_flSimTime = ROUND_TO_TICKS(tMoveStorage.m_flSimTime + TICK_INTERVAL);
	tMoveStorage.m_bPredictNetworked = TIME_TO_TICKS(tMoveStorage.m_flSimTime) >= TIME_TO_TICKS(tMoveStorage.m_flPredictedSimTime);
	if (tMoveStorage.m_bPredictNetworked)
	{
		tMoveStorage.m_vPredictedOrigin = tMoveStorage.m_MoveData.m_vecAbsOrigin;
		tMoveStorage.m_flPredictedSimTime += tMoveStorage.m_flPredictedDelta;
	}
	bool bLastbDirectMove = tMoveStorage.m_bDirectMove;
	tMoveStorage.m_bDirectMove = tMoveStorage.m_pPlayer->IsOnGround() || tMoveStorage.m_pPlayer->IsSwimming();

	if (flCorrection)
		tMoveStorage.m_MoveData.m_vecViewAngles.y -= flCorrection;

	if (tMoveStorage.m_bDirectMove && !bLastbDirectMove)
	{
		if (tMoveStorage.m_iInputSign)
		{	// the input rotation used to model strafing is only applied while airborne, undo it so the
			// landed movement keeps pointing along the predicted direction
			const float flForward = tMoveStorage.m_MoveData.m_flForwardMove, flSide = tMoveStorage.m_MoveData.m_flSideMove;
			tMoveStorage.m_MoveData.m_flForwardMove = flSide * tMoveStorage.m_iInputSign, tMoveStorage.m_MoveData.m_flSideMove = -flForward * tMoveStorage.m_iInputSign;
			tMoveStorage.m_iInputSign = 0;
		}
		if (tMoveStorage.m_flAverageYaw)
			tMoveStorage.m_flAverageYaw *= -1;
		else if (tMoveStorage.m_flStrafeYaw)
		{	// an alternating air strafe doesn't carry over to the ground, resume with the landed velocity instead
			tMoveStorage.m_flStrafeYaw = 0.f;
			tMoveStorage.m_iStrafeHalfPeriod = tMoveStorage.m_iStrafeRemaining = 0;
			if (tMoveStorage.m_MoveData.m_vecVelocity.Length2D() > tMoveStorage.m_MoveData.m_flMaxSpeed * 0.015f)
				SetVelocityInputs(tMoveStorage);
		}
		else if (!tMoveStorage.m_MoveData.m_flForwardMove && !tMoveStorage.m_MoveData.m_flSideMove
			&& tMoveStorage.m_MoveData.m_vecVelocity.Length2D() > tMoveStorage.m_MoveData.m_flMaxSpeed * 0.015f)
			SetVelocityInputs(tMoveStorage);
	}

	RestoreBounds(tMoveStorage.m_pPlayer);

	if (bPath)
		tMoveStorage.m_vPath.push_back(tMoveStorage.m_MoveData.m_vecAbsOrigin);
}

void CMovementSimulation::RunTick(MoveStorage& tMoveStorage, bool bPath, RunTickCallback fCallback)
{
	RunTick(tMoveStorage, bPath, &fCallback);
}

void CMovementSimulation::Restore(MoveStorage& tMoveStorage)
{
	if (tMoveStorage.m_bInitFailed || !tMoveStorage.m_pPlayer)
		return;

	I::MoveHelper->SetHost(nullptr);
	tMoveStorage.m_pPlayer->m_pCurrentCommand() = nullptr;

	Reset(tMoveStorage);

	I::Prediction->m_bInPrediction = m_bOldInPrediction;
	I::Prediction->m_bFirstTimePredicted = m_bOldFirstTimePredicted;
	I::GlobalVars->frametime = m_flOldFrametime;
}

float CMovementSimulation::GetPredictedDelta(CBaseEntity* pEntity)
{
	auto& vSimTimes = m_mSimTimes[pEntity->entindex()];
	if (!vSimTimes.empty())
	{
		switch (Vars::Aimbot::Projectile::DeltaMode.Value)
		{
		case 0: return std::reduce(vSimTimes.begin(), vSimTimes.end()) / vSimTimes.size();
		case 1: return *std::max_element(vSimTimes.begin(), vSimTimes.end());
		}
	}
	return TICK_INTERVAL;
}
