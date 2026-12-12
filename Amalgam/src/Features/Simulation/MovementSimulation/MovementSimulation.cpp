#include "MovementSimulation.h"
#include "StrafeMath.h"

#include "../../EnginePrediction/EnginePrediction.h"
#include <numeric>

// default cl_forwardspeed/cl_sidespeed value, used to represent the movement inputs of players whose real inputs aren't networked
static constexpr float MOVE_INPUT_SPEED = 450.f;
// a grounded target slower than this fraction of their max speed is walking to a stop (very often at a ledge), not running
static constexpr float MOVE_STOP_SPEED_FRACTION = 0.2f;
// how long a measured turn is extrapolated: at least / at most this many ticks, and for this many after a direction flip
static constexpr int TURN_MIN_TICKS = 12;
static constexpr int TURN_MAX_TICKS = 66;
static constexpr int TURN_REVERSAL_TICKS = 8;
// a turn that lasted the whole history window may continue for up to this many degrees
static constexpr float TURN_MAX_TOTAL_UNBROKEN = 360.f;
// the start heading is only re-aimed at the newest record when the two disagree by less than this, degrees
static constexpr float START_HEADING_MAX_FIX = 45.f;
// fraction of the fastest turn the air physics allows that the airborne turn rate is limited to
static constexpr float AIR_TURN_PHYSICS_MARGIN = 1.f;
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
		// the real input of a networked player is unknown. A grounded target uses the speed they are actually moving at, so
		// one that is slowing down (stopping or turning at the edge of a platform) is not accelerated back up to their old
		// speed. Airborne players keep the old full speed input: air acceleration is capped by the game's 30 unit wish speed
		// anyway, and the input magnitude only matters for very slow players.
		Vec3 vDirection = GetMoveMode(pPlayer) == MoveEnum::Ground ? vVelocity.To2D() : vVelocity.Normalized2D() * MOVE_INPUT_SPEED;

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

// a grounded target that is losing speed is stopping, braking or turning away, not holding the movement key they
// held a moment ago, which is what makes the simulation carry them past the edge of a platform. Records are ordered
// newest first. Networked origins are quantized, so the newest few moves are averaged before they are compared.
static bool IsGroundBraking(const std::deque<MoveData>& vRecords)
{
	static constexpr size_t SAMPLES = 3;
	if (vRecords.size() < SAMPLES * 2 + 1)
		return false; // not enough history to establish a trend

	float flRecent = 0.f, flOlder = 0.f;
	for (size_t i = 0; i < SAMPLES * 2; i++)
	{
		const MoveData& tNewer = vRecords[i], & tOlder = vRecords[i + 1];
		if (tNewer.m_iMode != MoveEnum::Ground || tOlder.m_iMode != MoveEnum::Ground)
			return false;

		if (tNewer.m_flSimTime <= tOlder.m_flSimTime)
			return false; // duplicate records mean the player went dormant, their movement history is unusable

		const int iTicks = std::max(TIME_TO_TICKS(tNewer.m_flSimTime - tOlder.m_flSimTime), 1);
		const float flSpeed = (tNewer.m_vOrigin - tOlder.m_vOrigin).Length2D() / TICKS_TO_TIME(iTicks);
		if (i < SAMPLES)
			flRecent += flSpeed;
		else
			flOlder += flSpeed;
	}
	flRecent /= SAMPLES, flOlder /= SAMPLES;

	// a braking player loses speed every tick, a steady one only jitters by the origin compression amount
	return flRecent < flOlder - std::max(flOlder * 0.1f, 15.f);
}

// airborne players routinely move faster than their class max speed (rocket jumps, sticky or blast jumps), so the speed
// clamp has to allow at least the speed that was recently observed instead of cutting a launched player down to a fraction
// of their real speed. Samples are ordered newest first.
static float GetAirSpeedCap(const std::deque<MoveData>& vRecords, float flFallback)
{
	std::vector<float> vSpeeds;
	for (const auto& tRecord : vRecords)
	{
		if (int(vSpeeds.size()) >= StrafeMath::AIR_SPEED_RECORDS)
			break;
		vSpeeds.push_back(tRecord.m_vVelocity.Length2D());
	}

	// the second highest sample ignores a single spiked sample but still allows a player that was really launched fast
	const float flObserved = StrafeMath::RobustPeakSpeed(vSpeeds);
	return flObserved > 0.f ? std::max(flFallback, flObserved * StrafeMath::AIR_SPEED_HEADROOM) : flFallback;
}

// The friction scale is a matched pair: "Calculate increase" scales the measured turn up, "Run reduce" scales the applied
// turn back down. Using only one of them biases every airborne turn: "Run reduce" alone (the default) cut the applied turn
// by up to 75% while a player was rising, without the measurement ever having been scaled up, so jumping strafers were
// always under-turned. The game's own movement code already applies the real surface friction during the simulation.
static inline bool UseFrictionScale()
{
	const int iFlags = Vars::Aimbot::Projectile::MovesimFrictionFlags.Value;
	return (iFlags & Vars::Aimbot::Projectile::MovesimFrictionFlagsEnum::RunReduce)
		&& (iFlags & Vars::Aimbot::Projectile::MovesimFrictionFlagsEnum::CalculateIncrease);
}

// the player strafes with air physics: airborne, or a bunny hopper whose ground touches last a single tick
static inline bool IsAirStrafing(const MoveStorage& tMoveStorage)
{
	return !tMoveStorage.m_bDirectMove || tMoveStorage.m_bPredictedBunnyHop;
}

static bool DetectBunnyHop(const std::deque<MoveData>& vRecords)
{
	std::vector<StrafeMath::ModeSample> vModes;
	for (size_t i = 0; i < vRecords.size(); i++)
	{
		int iTicks = 0;
		if (i)
		{
			if (vRecords[i - 1].m_flSimTime <= vRecords[i].m_flSimTime)
				break;
			iTicks = std::max(TIME_TO_TICKS(vRecords[i - 1].m_flSimTime - vRecords[i].m_flSimTime), 1);
		}
		const auto eState = vRecords[i].m_iMode == MoveEnum::Ground ? StrafeMath::MoveState::Ground
			: vRecords[i].m_iMode == MoveEnum::Air ? StrafeMath::MoveState::Air : StrafeMath::MoveState::Other;
		vModes.push_back({ eState, iTicks });
	}
	return StrafeMath::IsBunnyHopping(vModes);
}

static inline float GetTurnRate(const MoveStorage& tMoveStorage)
{
	return tMoveStorage.m_flAverageYaw ? tMoveStorage.m_flAverageYaw : tMoveStorage.m_flStrafeYaw;
}

// stop predicting any turn, the player continues in a straight line from here
static inline void EndTurn(MoveStorage& tMoveStorage)
{
	tMoveStorage.m_flAverageYaw = tMoveStorage.m_flStrafeYaw = 0.f;
	tMoveStorage.m_iTurnTicks = tMoveStorage.m_iStrafeHalfPeriod = tMoveStorage.m_iStrafeRemaining = 0;
	if (!tMoveStorage.m_bDirectMove)
	{	// same as a player whose turn was never predicted: no air input. A rotated strafe input left behind would keep
		// turning the simulated player through the air acceleration alone
		tMoveStorage.m_MoveData.m_flForwardMove = tMoveStorage.m_MoveData.m_flSideMove = 0.f;
		tMoveStorage.m_iInputSign = 0;
	}
}

static inline void RotateYaw2D(Vec3& vVector, float flDegrees)
{
	const float flRad = flDegrees * StrafeMath::kDegToRad, flCos = cosf(flRad), flSin = sinf(flRad);
	const float flX = vVector.x * flCos - vVector.y * flSin, flY = vVector.x * flSin + vVector.y * flCos;
	vVector.x = flX, vVector.y = flY;
}

// Heading history of a player, newest first. A networked player's heading is measured from their origins over at least
// HEADING_BASELINE_TICKS ticks: the velocity of a single update jitters by several degrees (the logs show headings flicking
// +8.5 / -8.5 degrees on consecutive updates), which was read as strafe reversals and as a wrong start heading.
// The local player's records hold the real input direction, which turns with the view without any noise.
static std::vector<StrafeMath::TrackPoint> GetHeadingTrack(const std::deque<MoveData>& vRecords, bool bLocal)
{
	std::vector<StrafeMath::TrackPoint> vTrack;
	if (bLocal)
	{
		int iTicksAgo = 0;
		for (size_t i = 0; i < vRecords.size(); i++)
		{
			if (i)
			{
				if (vRecords[i - 1].m_flSimTime <= vRecords[i].m_flSimTime)
					break;
				iTicksAgo += std::max(TIME_TO_TICKS(vRecords[i - 1].m_flSimTime - vRecords[i].m_flSimTime), 1);
			}
			if (vRecords[i].m_vDirection.To2D().IsZero())
				break;
			vTrack.push_back({ i, float(iTicksAgo), Math::VectorAngles(vRecords[i].m_vDirection).y });
		}
		return vTrack;
	}

	std::vector<StrafeMath::PositionSample> vPositions;
	for (size_t i = 0; i < vRecords.size(); i++)
	{
		int iTicks = 0;
		if (i)
		{
			if (vRecords[i - 1].m_flSimTime <= vRecords[i].m_flSimTime)
				break; // duplicate records mean the player went dormant, their movement history is unusable
			iTicks = std::max(TIME_TO_TICKS(vRecords[i - 1].m_flSimTime - vRecords[i].m_flSimTime), 1);
		}
		vPositions.push_back({ vRecords[i].m_vOrigin.x, vRecords[i].m_vOrigin.y, iTicks });
	}
	return StrafeMath::BuildHeadingTrack(vPositions);
}

// Aims the start of a predicted turn. Without this the predicted path is rotated against reality by a constant angle that
// grows with the turn rate, the cause of the turns that were under- or over-predicted even with a correct turn rate:
//  1. The averaged velocity is a chord over several updates, so a turning player's start heading lagged behind their real
//     heading (under-turn). The heading is re-aimed at the newest measured heading advanced to the present by the turn.
//  2. Airborne, the velocity runs ahead of the strafing view; starting the view on the velocity over-turned by that lead.
//  3. Grounded, the velocity trails the wish direction; starting the wish direction on the velocity under-turned by that lag.
static void AlignTurnStart(MoveStorage& tMoveStorage, const std::deque<MoveData>& vRecords)
{
	auto pPlayer = tMoveStorage.m_pPlayer;
	auto& tMoveData = tMoveStorage.m_MoveData;
	if (pPlayer->entindex() == I::EngineClient->GetLocalPlayer() || pPlayer->InCond(TF_COND_SHIELD_CHARGE) || pPlayer->IsSwimming())
		return;

	float flRate = GetTurnRate(tMoveStorage);
	const float flSpeed = tMoveData.m_vecVelocity.Length2D();
	if (!flRate || !(flSpeed > 1.f) || vRecords.empty())
		return;

	static auto sv_airaccelerate = H::ConVars.FindVar("sv_airaccelerate");
	StrafeMath::AirParams tAir;
	tAir.m_flAccelerate = sv_airaccelerate ? sv_airaccelerate->GetFloat() : 10.f;
	tAir.m_flMaxSpeed = tMoveData.m_flMaxSpeed;
	tAir.m_flWishSpeed = MOVE_INPUT_SPEED;
	tAir.m_flInterval = TICK_INTERVAL;

	const bool bAir = IsAirStrafing(tMoveStorage);
	if (bAir && tAir.m_flMaxSpeed > 1.f && tAir.m_flAccelerate > 0.f)
	{	// a rate the air physics cannot follow makes the simulated view outrun the velocity and brake the player.
		// The limit comes from the full air acceleration model: the old atan(30 / speed) limit was about a third too low and
		// cut every fast circle strafe (3.4 degrees per tick at 600 u/s became 2.7)
		const float flMaxTurn = StrafeMath::GetAirMaxTurnFull(flSpeed, tAir) * AIR_TURN_PHYSICS_MARGIN;
		if (fabsf(flRate) > flMaxTurn)
		{
			flRate = std::copysign(flMaxTurn, flRate);
			(tMoveStorage.m_flAverageYaw ? tMoveStorage.m_flAverageYaw : tMoveStorage.m_flStrafeYaw) = flRate;
		}
	}

	// 1. current heading: the newest measured heading (stamped at the middle of its baseline) advanced to now by the turn
	const auto vTrack = GetHeadingTrack(vRecords, false);
	if (!vTrack.empty())
	{
		const float flHeading = vTrack.front().m_flHeading + flRate * vTrack.front().m_flTicksAgo;
		const float flFix = Math::NormalizeAngle(flHeading - Math::VectorAngles(tMoveData.m_vecVelocity).y);
		if (fabsf(flFix) <= START_HEADING_MAX_FIX)
		{
			RotateYaw2D(tMoveData.m_vecVelocity, flFix);
			tMoveData.m_vecViewAngles.y = Math::VectorAngles(tMoveData.m_vecVelocity).y;
		}
	}

	// the networked player's real input is unknown, it is represented as forward along the view (the strafe correction in
	// RunTick turns it sideways in the air). Leftover side input from aiming the old inputs at another heading is dropped.
	const float flInput = sqrtf(tMoveData.m_flForwardMove * tMoveData.m_flForwardMove + tMoveData.m_flSideMove * tMoveData.m_flSideMove);
	if (!(flInput > 0.f) || tMoveStorage.m_iInputSign)
		return;
	tMoveData.m_flForwardMove = flInput, tMoveData.m_flSideMove = 0.f;

	// 2. / 3. the view the first tick uses is this one rotated by the rate, see RunTick
	const float flSign = flRate > 0.f ? 1.f : -1.f;
	float flOffset = 0.f;
	if (bAir)
	{	// the strafe input sits 90 degrees from the view (see RunTick), it has to sit at the steady state wish angle from the velocity
		if (tAir.m_flMaxSpeed > 1.f && tAir.m_flAccelerate > 0.f)
			flOffset = flSign * (StrafeMath::GetAirWishAngle(flSpeed, flRate, tAir) - 90.f - fabsf(flRate));
	}
	else
	{
		static auto sv_accelerate = H::ConVars.FindVar("sv_accelerate");
		static auto sv_friction = H::ConVars.FindVar("sv_friction");
		static auto sv_stopspeed = H::ConVars.FindVar("sv_stopspeed");

		StrafeMath::GroundParams tParams;
		tParams.m_flAccelerate = sv_accelerate ? sv_accelerate->GetFloat() : 10.f;
		tParams.m_flFriction = sv_friction ? sv_friction->GetFloat() : 4.f;
		tParams.m_flStopSpeed = sv_stopspeed ? sv_stopspeed->GetFloat() : 100.f;
		tParams.m_flMaxSpeed = tMoveData.m_flMaxSpeed * (pPlayer->m_bDucked() ? 1.f / 3.f : 1.f);
		tParams.m_flInterval = TICK_INTERVAL;
		if (tParams.m_flFriction > 0.f && tParams.m_flMaxSpeed > 1.f)
			flOffset = flSign * (StrafeMath::GetGroundStrafeLead(flSpeed, flInput, flRate, tParams) - fabsf(flRate));
	}
	tMoveData.m_vecViewAngles.y += flOffset;
	SDK::Output("MovementSimulation", std::format("turn start: rate {}, view offset {}", flRate, flOffset).c_str(), { 100, 255, 150 }, Vars::Debug::Logging.Value);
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

	if (auto pAvgVelocity = H::Entities.GetAvgVelocity(pPlayer->entindex()))
	{
		pPlayer->m_vecVelocity() = *pAvgVelocity; // only use average velocity here
		// Clamp velocity to prevent overprediction - ensure it doesn't exceed realistic max speed
		float flMaxSpeed = SDK::MaxSpeed(pPlayer, true, false) * 1.5f; // Allow some headroom for strafing peaks
		// a launched player moves far faster than their class max speed while airborne, clamping them to it simulates the
		// whole flight at a fraction of their real speed and underpredicts every rocket/sticky jump
		if (GetMoveMode(pPlayer) != MoveEnum::Ground)
			flMaxSpeed = GetAirSpeedCap(m_mRecords[pPlayer->entindex()], flMaxSpeed);
		const float flCurrentSpeed = pPlayer->m_vecVelocity().Length2D();
		if (flMaxSpeed > 0.f && flCurrentSpeed > flMaxSpeed)
		{
			const float flScale = flMaxSpeed / flCurrentSpeed;
			pPlayer->m_vecVelocity().x *= flScale;
			pPlayer->m_vecVelocity().y *= flScale;
		}
	}

	pPlayer->m_bDucked() = pPlayer->IsDucking() && !pPlayer->IsDormant();
	pPlayer->m_fFlags() &= ~FL_DUCKING; // breaks origin's z if FL_DUCKING is not removed
	pPlayer->m_flDucktime() = 0.f;
	pPlayer->m_flDuckJumpTime() = 0.f;
	pPlayer->m_bDucking() = false;
	pPlayer->m_bInDuckJump() = false;

	if (pPlayer->entindex() != I::EngineClient->GetLocalPlayer())
	{
		pPlayer->m_vecBaseVelocity() = Vec3(); // residual basevelocity causes issues
		if (pPlayer->IsOnGround() && !pPlayer->IsDormant())
			pPlayer->m_vecVelocity().z = std::min(pPlayer->m_vecVelocity().z, 0.f); // step fix
		else
			pPlayer->m_hGroundEntity() = nullptr; // fix for velocity.z being set to 0 even if in air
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

	// a networked bunny hopper touches the ground for a tick between long jumps. Simulating that touch as running (ground
	// physics, friction, the turn ended by the landing) stopped every predicted circle strafe at the first hop.
	if (pPlayer->entindex() != I::EngineClient->GetLocalPlayer() && !pPlayer->IsSwimming() && DetectBunnyHop(m_mRecords[pPlayer->entindex()]))
		tMoveStorage.m_bPredictedBunnyHop = tMoveStorage.m_bBunnyHop = true;

	// calculate strafe if desired
	if (!StrafePrediction(tMoveStorage, bStrafe, bHitchance))
	{
		tMoveStorage.m_bFailed = true;
		return false;
	}

	// a grounded target that is slowing to a stop or nearly stationary (very often at the edge of a platform) is not
	// going to keep running along the speed they had a moment ago. Removing the input lets friction carry on the
	// slow down instead of the simulation driving them past the ledge at their old speed
	const bool bLocal = pPlayer->entindex() == I::EngineClient->GetLocalPlayer();
	if (!bLocal && tMoveStorage.m_bDirectMove && !tMoveStorage.m_bPredictedBunnyHop && !pPlayer->IsSwimming() && !pPlayer->InCond(TF_COND_SHIELD_CHARGE))
	{
		const float flSpeed = tMoveStorage.m_MoveData.m_vecVelocity.Length2D();
		const bool bStopping = tMoveStorage.m_MoveData.m_flMaxSpeed > 0.f && flSpeed < tMoveStorage.m_MoveData.m_flMaxSpeed * MOVE_STOP_SPEED_FRACTION;
		if (bStopping || IsGroundBraking(m_mRecords[pPlayer->entindex()]))
			tMoveStorage.m_MoveData.m_flForwardMove = tMoveStorage.m_MoveData.m_flSideMove = 0.f;
	}

	AlignTurnStart(tMoveStorage, m_mRecords[pPlayer->entindex()]);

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

// Turn of the sample between track points k - 1 and k measured as the local slope over at least HEADING_BASELINE_TICKS ticks.
// Neighbouring track points still differ by a few degrees of noise, which made the per sample checks of GetYawDifference
// (direction changes, straight samples) end the history window after a handful of samples. Only those checks use this,
// the heading that is fitted is accumulated from the exact differences.
static inline float GetTrackSlopeYaw(const std::vector<StrafeMath::TrackPoint>& vTrack, size_t k, int iTicks)
{
	size_t iNewer = k - 1, iOlder = k;
	while (vTrack[iOlder].m_flTicksAgo - vTrack[iNewer].m_flTicksAgo < float(StrafeMath::HEADING_BASELINE_TICKS))
	{
		if (iOlder + 1 < vTrack.size())
			iOlder++;
		else if (iNewer > 0)
			iNewer--;
		else
			break;
	}
	const float flSpan = std::max(vTrack[iOlder].m_flTicksAgo - vTrack[iNewer].m_flTicksAgo, 1.f);
	return Math::NormalizeAngle(vTrack[iNewer].m_flHeading - vTrack[iOlder].m_flHeading) / flSpan * float(iTicks);
}

// direction change between two points of the heading track, and the ticks between them
static inline float GetTrackYaw(const std::vector<StrafeMath::TrackPoint>& vTrack, size_t k, const MoveData& tNewer, int& iTicks)
{
	iTicks = std::max(int(vTrack[k].m_flTicksAgo - vTrack[k - 1].m_flTicksAgo + 0.5f), 1);
	float flYaw = Math::NormalizeAngle(vTrack[k - 1].m_flHeading - vTrack[k].m_flHeading);
	if (UseFrictionScale() && tNewer.m_iMode == MoveEnum::Air)
		flYaw /= GetFrictionScale(tNewer.m_vVelocity.Length2D(), flYaw, tNewer.m_vVelocity.z + SDK::GetGravity() * TICK_INTERVAL, 0.f, 56.f);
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
	tMoveStorage.m_iTurnTicks = 0;
	tMoveStorage.m_flStrafeYaw = 0.f;
	tMoveStorage.m_iStrafeHalfPeriod = tMoveStorage.m_iStrafeRemaining = 0;
	tMoveStorage.m_iInputSign = 0;

	const auto vTrack = GetHeadingTrack(vRecords, bLocal);
	if (vTrack.size() < 2)
		return;

	bool bGround = tMoveStorage.m_bDirectMove; int iMinimumStrafes = 4;
	float flMaxSpeed = SDK::MaxSpeed(tMoveStorage.m_pPlayer, false, true);
	auto SpeedFraction = [&](size_t k) { return flMaxSpeed > 0.f ? vRecords[vTrack[k].m_iSample].m_vVelocity.Length2D() / flMaxSpeed : 1.f; };
	const float flNewestAge = vTrack.front().m_flTicksAgo; // the newest heading is measured this many ticks in the past

	// consistent turn: heading over time of the newest uninterrupted run of samples, heading 0 = newest track point
	std::vector<StrafeMath::HeadingSample> vHeadings;
	vHeadings.push_back({ 0.f, 0.f, StrafeMath::GetSampleWeight(0.f, SpeedFraction(0)) });
	float flHeading = 0.f;

	int iTicks = 0, iSkips = 0;
	YawDiffState tYawState = {};
	const size_t iPairs = std::min(size_t(std::max(iSamples, 2)), vTrack.size());
	size_t i = 1; for (; i < iPairs; i++)
	{
		auto& tRecord1 = vRecords[vTrack[i - 1].m_iSample];
		auto& tRecord2 = vRecords[vTrack[i].m_iSample];
		const float flTicksAgo = vTrack[i].m_flTicksAgo - flNewestAge;

		int iSampleTicks = 0;
		float flYaw = GetTrackYaw(vTrack, i, tRecord1, iSampleTicks);
		if (tRecord1.m_iMode != tRecord2.m_iMode)
		{	// the heading is still the heading across a landing or a jump, it only doesn't count as a strafe sample
			if (fabsf(flYaw) > STRAFE_MAX_SAMPLE_YAW)
				break;
			flHeading -= flYaw;
			vHeadings.push_back({ flTicksAgo, flHeading, StrafeMath::GetSampleWeight(flTicksAgo, SpeedFraction(i)) });
			iSkips++;
			continue;
		}

		bGround = tRecord1.m_iMode != MoveEnum::Air;
		float flStraightFuzzyValue = bGround ? Vars::Aimbot::Projectile::GroundStraightFuzzyValue.Value : Vars::Aimbot::Projectile::AirStraightFuzzyValue.Value;
		int iMaxChanges = bLocal ? 0 : bGround ? Vars::Aimbot::Projectile::GroundMaxChanges.Value : Vars::Aimbot::Projectile::AirMaxChanges.Value;
		int iMaxChangeTime = bLocal ? 0 : bGround ? Vars::Aimbot::Projectile::GroundMaxChangeTime.Value : Vars::Aimbot::Projectile::AirMaxChangeTime.Value;
		iMinimumStrafes = 4 + iMaxChanges;
#ifdef VISUALIZE_RECORDS
		VisualizeRecords(tRecord1, tRecord2, { 255, 0, 0 }, flStraightFuzzyValue);
#endif

		const float flSlopeYaw = GetTrackSlopeYaw(vTrack, i, iSampleTicks);
		bool bResult = GetYawDifference(tRecord1, tRecord2, !iTicks, flSlopeYaw, iSampleTicks, flStraightFuzzyValue, tYawState, iMaxChanges, iMaxChangeTime);
		SDK::Output("GetYawDifference", std::format("{} ({}): {} (sample {}), {}", i, iTicks, flSlopeYaw, flYaw, bResult).c_str(), { 50, 127, 75 }, Vars::Debug::Logging.Value);
		if (!bResult)
			break;

		flHeading -= flYaw;
		vHeadings.push_back({ flTicksAgo, flHeading, StrafeMath::GetSampleWeight(flTicksAgo, SpeedFraction(i)) });
		iTicks += iSampleTicks;
	}

	// The rate is a least squares fit through every sample, and EstimateTurn decides from the recent samples whether the turn
	// is holding, fading, reversing or over and for how many ticks it continues (never more than 180 degrees in total).
	// The newest heading is already flNewestAge ticks old, that part of the turn is spent before the simulation starts.
	// A turn that never broke inside the whole sample window has lasted longer than the history shows (a circle strafe): it is
	// extrapolated for the maximum time and up to a full circle, instead of only as long as the visible window (about 33 ticks,
	// after which every circle strafe used to be predicted to run straight).
	const bool bUnbroken = i >= iPairs && iPairs >= size_t(std::max(iSamples, 2));
	float flAverageYaw = 0.f; int iTurnTicks = 0;
	if (i > size_t(iMinimumStrafes + iSkips)) // valid strafes not high enough
	{
		const auto tTurn = StrafeMath::EstimateTurn(vHeadings, STRAFE_MIN_YAW, bUnbroken ? TURN_MAX_TICKS : TURN_MIN_TICKS, TURN_MAX_TICKS, TURN_REVERSAL_TICKS,
			bUnbroken ? TURN_MAX_TOTAL_UNBROKEN : StrafeMath::TURN_MAX_TOTAL);
		const int iRemaining = tTurn.m_iTicks - int(flNewestAge + 0.5f);
		if (iRemaining > 0 && fabsf(tTurn.m_flRate) >= STRAFE_MIN_YAW)
			flAverageYaw = std::clamp(tTurn.m_flRate, -STRAFE_MAX_YAW, STRAFE_MAX_YAW), iTurnTicks = iRemaining;
	}
	const bool bAverage = flAverageYaw != 0.f;

	// alternating strafes: direction reversals of the heading, counted only once the heading has swung back by
	// PHASE_HYSTERESIS degrees, so heading jitter is not mistaken for a strafe
	std::vector<StrafeMath::HeadingSample> vPhaseHeadings;
	{
		const int iMode = vRecords[vTrack.front().m_iSample].m_iMode;
		float flPhaseHeading = 0.f;
		vPhaseHeadings.push_back({ 0.f, 0.f, 1.f });
		for (size_t k = 1; k < vTrack.size(); k++)
		{
			const float flTicksAgo = vTrack[k].m_flTicksAgo - flNewestAge;
			if (flTicksAgo > float(STRAFE_PHASE_WINDOW) || vRecords[vTrack[k].m_iSample].m_iMode != iMode)
				break;
			int iSampleTicks = 0;
			const float flYaw = GetTrackYaw(vTrack, k, vRecords[vTrack[k - 1].m_iSample], iSampleTicks);
			if (fabsf(flYaw) > STRAFE_MAX_SAMPLE_YAW)
				break;
			flPhaseHeading -= flYaw;
			vPhaseHeadings.push_back({ flTicksAgo, flPhaseHeading, 1.f });
		}
	}
	const auto tPhases = StrafeMath::AnalyzeHeadingPhases(vPhaseHeadings, StrafeMath::PHASE_HYSTERESIS, float(STRAFE_PHASE_WINDOW));
	const int iHalfPeriod = tPhases.m_iHalfPeriod, iChangeCount = tPhases.m_iChanges;
	const int iPhaseTicks = tPhases.m_iCurrentTicks + int(flNewestAge + 0.5f); // up to now, not up to the newest heading
	const float flPhaseRate = tPhases.m_flRate;

	// phase prediction only applies to strafing in the air, where the input direction rotates along with the view
	bool bPhase = IsAirStrafing(tMoveStorage) && tPhases.m_iCurrentSamples >= 2 && iChangeCount && fabsf(flPhaseRate) >= STRAFE_MIN_YAW;
	if (bPhase && !iHalfPeriod && iPhaseTicks > STRAFE_PHASE_WINDOW / 2)
		bPhase = false;	// a long standing phase without a measured period can't be extrapolated safely
	if (bPhase && bAverage && tPhases.m_bStale)
		bPhase = false;	// a settled consistent turn is better described by the average yaw

	bool bUsePhase = bPhase;
	if (bPhase && bAverage && iChangeCount < 2)
	{	// a single direction change shouldn't override a stable average unless the new phase has settled
		bUsePhase = sign(flAverageYaw) != sign(flPhaseRate) && tPhases.m_iCurrentSamples >= 3;
	}

	if (bUsePhase)
	{
		tMoveStorage.m_flStrafeYaw = std::clamp(flPhaseRate, -STRAFE_MAX_YAW, STRAFE_MAX_YAW);
		tMoveStorage.m_iStrafeHalfPeriod = iHalfPeriod;
		tMoveStorage.m_iStrafeRemaining = iHalfPeriod
			? std::max(iHalfPeriod - iPhaseTicks, 0)
			: std::clamp(iPhaseTicks, 1, STRAFE_UNKNOWN_PERIOD_TICKS);
		SDK::Output("MovementSimulation", std::format("flStrafeYaw calculated to {} from {} ({} period, {} changes, {} ticks left){}", tMoveStorage.m_flStrafeYaw, iPhaseTicks, iHalfPeriod, iChangeCount, tMoveStorage.m_iStrafeRemaining, bLocal ? " (local)" : "").c_str(), { 100, 255, 150 }, Vars::Debug::Logging.Value);
	}
	else if (bAverage)
	{
		tMoveStorage.m_flAverageYaw = flAverageYaw;
		tMoveStorage.m_iTurnTicks = iTurnTicks;
		SDK::Output("MovementSimulation", std::format("flAverageYaw calculated to {} for {} ticks from {} ticks of history{}{}", flAverageYaw, iTurnTicks, iTicks, bUnbroken ? " (unbroken)" : "", bLocal ? " (local)" : "").c_str(), { 100, 255, 150 }, Vars::Debug::Logging.Value);
	}
}

bool CMovementSimulation::StrafePrediction(MoveStorage& tMoveStorage, bool bStrafe, bool bHitchance)
{
	tMoveStorage.m_iInputSign = 0;
	if (bStrafe && Vars::Aimbot::Projectile::StrafePrediction.Value & (!IsAirStrafing(tMoveStorage) ? Vars::Aimbot::Projectile::StrafePredictionEnum::Ground : Vars::Aimbot::Projectile::StrafePredictionEnum::Air))
	{
		const int iStrafeSamples = !IsAirStrafing(tMoveStorage)
			? Vars::Aimbot::Projectile::GroundSamples.Value
			: Vars::Aimbot::Projectile::AirSamples.Value;

		GetAverageYaw(tMoveStorage, iStrafeSamples);

		// really hope this doesn't work like shit
		if (bHitchance && !tMoveStorage.m_pPlayer->m_vecVelocity().IsZero() && Vars::Aimbot::Projectile::HitChance.Value)
		{
			// measured on the same steady heading track as the prediction, per update jitter used to fail consistent players
			const auto vTrack = GetHeadingTrack(m_mRecords[tMoveStorage.m_pPlayer->entindex()], tMoveStorage.m_pPlayer->entindex() == I::EngineClient->GetLocalPlayer());
			const size_t iPairs = vTrack.size() > 1 ? vTrack.size() - 1 : 0;
			const float flChunks = std::max(float((iPairs + iStrafeSamples - 1) / iStrafeSamples), 1.f);
			float flCurrentChance = 1.f, flAverageYaw = 0.f, flAverageAbsYaw = 0.f; int iChunkPairs = 0;
			for (size_t k = 1; k <= iPairs; k++)
			{
				const int iTicks = std::max(int(vTrack[k].m_flTicksAgo - vTrack[k - 1].m_flTicksAgo + 0.5f), 1);
				const float flYaw = Math::NormalizeAngle(vTrack[k - 1].m_flHeading - vTrack[k].m_flHeading) / iTicks;
				flAverageYaw += flYaw;
				flAverageAbsYaw += fabsf(flYaw);
				iChunkPairs++;

				if (k % iStrafeSamples == 0 || k == iPairs)
				{
					flAverageYaw /= iChunkPairs;
					flAverageAbsYaw /= iChunkPairs;
					// an alternating strafe has no net chunk yaw, so compare the turn magnitude instead of the signed average
					const bool bConsistent = tMoveStorage.m_flStrafeYaw
						? fabsf(flAverageAbsYaw - fabsf(tMoveStorage.m_flStrafeYaw)) <= std::max(0.5f, fabsf(tMoveStorage.m_flStrafeYaw) * 0.5f)
						: fabsf(tMoveStorage.m_flAverageYaw - flAverageYaw) <= 0.5f;
					if (!bConsistent)
						flCurrentChance -= 1.f / flChunks;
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

	const bool bPredictStrafe = tMoveStorage.m_flAverageYaw || tMoveStorage.m_flStrafeYaw;
	if (!tMoveStorage.m_bDirectMove)
	{
		if (!bPredictStrafe)
			tMoveStorage.m_MoveData.m_flForwardMove = tMoveStorage.m_MoveData.m_flSideMove = 0.f;
		else
		{
			const auto& vRecords = m_mRecords[tMoveStorage.m_pPlayer->entindex()];
			if (!vRecords.empty())
			{
				auto& tRecord = vRecords.front();
				Vec3 vDirection = tRecord.m_vVelocity;
				if (!vDirection.IsZero() && tRecord.m_bInputDirection)
				{	// fix inputs for turning
					int iSign = sign(tMoveStorage.m_flAverageYaw ? tMoveStorage.m_flAverageYaw : tMoveStorage.m_flStrafeYaw);
					float flForward = tMoveStorage.m_MoveData.m_flForwardMove, flSide = tMoveStorage.m_MoveData.m_flSideMove;
					tMoveStorage.m_MoveData.m_flForwardMove = -flSide * iSign, tMoveStorage.m_MoveData.m_flSideMove = flForward * iSign;
					tMoveStorage.m_iInputSign = iSign; // keep the input direction stable through predicted direction changes
				}
			}
		}
	}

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
	if (tMoveStorage.m_flAverageYaw && --tMoveStorage.m_iTurnTicks < 0)
		EndTurn(tMoveStorage); // the measured turn has run its estimated course, continue straight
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
			EndTurn(tMoveStorage); // observed phase is over, stop turning rather than guessing a reversal
		flAppliedYaw = tMoveStorage.m_flStrafeYaw;
	}

	if (flAppliedYaw || tMoveStorage.m_iInputSign)
	{
		float flMult = 1.f;
		if (IsAirStrafing(tMoveStorage) && !tMoveStorage.m_pPlayer->InCond(TF_COND_SHIELD_CHARGE))
		{
			// the inputs of a player with a known input direction are rotated alongside the view, so the
			// correction keeps using the sign they were rotated by instead of following the predicted phase
			const int iSign = tMoveStorage.m_iInputSign ? tMoveStorage.m_iInputSign : sign(flAppliedYaw);
			flCorrection = 90.f * iSign;
			if (flAppliedYaw && UseFrictionScale())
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
		// an air strafe doesn't carry over to the ground, resume along the landed velocity instead. The average turn used to
		// be negated on landing, which sent every landing player curving back the opposite way.
		// A bunny hopper jumps again on the next tick and keeps strafing, their turn and inputs are left alone.
		if (!tMoveStorage.m_bPredictedBunnyHop)
		{
			const bool bTurning = tMoveStorage.m_flAverageYaw || tMoveStorage.m_flStrafeYaw;
			if (bTurning)
				EndTurn(tMoveStorage);
			if ((bTurning || !tMoveStorage.m_MoveData.m_flForwardMove && !tMoveStorage.m_MoveData.m_flSideMove)
				&& tMoveStorage.m_MoveData.m_vecVelocity.Length2D() > tMoveStorage.m_MoveData.m_flMaxSpeed * 0.015f)
				SetVelocityInputs(tMoveStorage);
		}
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