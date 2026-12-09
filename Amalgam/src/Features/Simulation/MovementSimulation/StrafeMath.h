#pragma once
// Pure movement-history math used by MovementSimulation.cpp.
// Standard headers only, no game types, so it can be built and checked without the game (see StrafeMathTest.cpp).
// Every constant marked UNCALIBRATED is a starting value that has never been tuned against real TF2 data.

#include <algorithm>
#include <cmath>
#include <vector>

namespace StrafeMath
{
	inline constexpr float kPi = 3.14159265358979323846f;
	inline constexpr float kDegToRad = kPi / 180.f;
	inline constexpr float kRadToDeg = 180.f / kPi;

	// Heading fit

	// UNCALIBRATED: a sample this many ticks older than the newest one counts half as much
	inline constexpr float HEADING_RECENCY_HALF_LIFE = 16.f;
	// UNCALIBRATED: speed (as a fraction of the class max speed) from which a heading sample counts fully;
	// the heading of a slow player is dominated by noise and collisions
	inline constexpr float HEADING_FULL_WEIGHT_SPEED = 0.5f;
	inline constexpr float HEADING_MIN_SPEED_WEIGHT = 0.05f;

	struct HeadingSample
	{
		float m_flTicksAgo = 0.f;	// ticks between this sample and the newest one
		float m_flHeading = 0.f;	// unwrapped heading relative to the newest sample, degrees (+ = turned left)
		float m_flWeight = 1.f;
	};

	inline float GetSampleWeight(float flTicksAgo, float flSpeedFraction)
	{
		const float flRecency = std::exp2(-std::max(flTicksAgo, 0.f) / HEADING_RECENCY_HALF_LIFE);
		const float flSpeed = std::clamp(flSpeedFraction / HEADING_FULL_WEIGHT_SPEED, HEADING_MIN_SPEED_WEIGHT, 1.f);
		return flRecency * flSpeed;
	}

	// weighted least squares slope of heading over time, degrees per tick, positive = turning left
	// unlike the sum of per-sample direction changes (which only depends on the first and the last sample) this uses every sample
	inline bool FitHeadingRate(const std::vector<HeadingSample>& vSamples, float& flRate)
	{
		flRate = 0.f;
		if (vSamples.size() < 2)
			return false;

		double dWeight = 0., dX = 0., dY = 0.;
		for (const auto& tSample : vSamples)
		{
			const double dW = std::max(double(tSample.m_flWeight), 0.);
			dWeight += dW;
			dX += dW * -double(tSample.m_flTicksAgo);
			dY += dW * double(tSample.m_flHeading);
		}
		if (!(dWeight > 1e-9))
			return false;

		const double dMeanX = dX / dWeight, dMeanY = dY / dWeight;
		double dSxx = 0., dSxy = 0.;
		for (const auto& tSample : vSamples)
		{
			const double dW = std::max(double(tSample.m_flWeight), 0.);
			const double dDX = -double(tSample.m_flTicksAgo) - dMeanX, dDY = double(tSample.m_flHeading) - dMeanY;
			dSxx += dW * dDX * dDX;
			dSxy += dW * dDX * dDY;
		}
		if (!(dSxx > 1e-9))
			return false;

		flRate = float(dSxy / dSxx);
		return std::isfinite(flRate);
	}

	// Air strafe view lag

	// ASSUMPTION, NOT FROM YOUR DUMPS: Source's CGameMovement::AirAccelerate limits the wish speed used for its "addspeed" test to this value.
	// Verify it on your build before trusting GetAirStrafeLead (recipe in the status notes of the reply).
	inline constexpr float AIR_WISHSPEED_CAP = 30.f;
	// UNCALIBRATED: the lag is never applied beyond this many degrees
	inline constexpr float AIR_LEAD_MAX = 20.f;

	// A player who holds a strafe key while turning their view does not keep the accelerating direction exactly 90 degrees
	// away from the velocity: in steady state the velocity runs ahead of the view that is used for the tick by the returned angle
	// (degrees, always >= 0). Steady state of the addspeed test: speed * cos(angle to wishdir) = cap - (what is needed to turn flYawRate per tick).
	inline float GetAirStrafeLead(float flSpeed, float flYawRate)
	{
		if (!(flSpeed > AIR_WISHSPEED_CAP))
			return 0.f;

		const float flRatio = AIR_WISHSPEED_CAP / flSpeed - std::fabs(flYawRate) * kDegToRad;
		if (!(flRatio > 0.f))
			return 0.f;

		return std::min(std::asin(std::min(flRatio, 1.f)) * kRadToDeg, AIR_LEAD_MAX);
	}

	// How far behind the velocity heading the simulated view has to start (degrees, always >= 0, apply it against the turn direction).
	// The simulation rotates the view by the turn rate BEFORE it runs a tick, so the view that tick uses is the start view plus one turn.
	// Starting on the velocity heading makes the first ticks over-turn by about this angle and leaves the whole prediction rotated by it.
	inline float GetAirStrafeStartLag(float flSpeed, float flYawRate)
	{
		if (!(flSpeed > AIR_WISHSPEED_CAP))
			return 0.f;

		// the physics cannot turn the velocity faster than this per tick, a faster measured rate is not a view rotation
		const float flMaxTurn = std::atan(AIR_WISHSPEED_CAP / flSpeed) * kRadToDeg;
		return GetAirStrafeLead(flSpeed, flYawRate) + std::min(std::fabs(flYawRate), flMaxTurn);
	}

	// Strafe phases (alternating strafes)

	struct PhaseSample
	{
		float m_flYaw = 0.f;	// direction change over this sample, degrees
		int m_iTicks = 1;		// ticks the sample covers
	};

	struct PhaseResult
	{
		int m_iChanges = 0;			// direction reversals found inside the window
		int m_iCurrentTicks = 0;	// ticks the newest (still running) phase has lasted
		int m_iCurrentSamples = 0;
		int m_iHalfPeriod = 0;		// ticks between two reversals, 0 when it could not be measured or the alternation stopped
		float m_flRate = 0.f;		// signed degrees per tick of the newest phase
		bool m_bStale = false;		// the newest phase lasts much longer than the measured half period
	};

	// Samples are ordered newest first. A phase is a run of samples that turn the same way; samples whose turn rate is below
	// flSignDeadband carry no direction and stay in the phase that is running.
	// The newest phase is still running and the oldest one is cut off by the window, so only the phases in between give a half period.
	inline PhaseResult AnalyzePhases(const std::vector<PhaseSample>& vSamples, float flSignDeadband, int iWindowTicks, int iMinHalfPeriod = 2)
	{
		struct Phase
		{
			int m_iSign = 0;
			int m_iTicks = 0;
			int m_iSamples = 0;
			float m_flYaw = 0.f;
		};

		PhaseResult tResult;
		std::vector<Phase> vPhases(1);
		int iScanned = 0;
		for (const auto& tSample : vSamples)
		{
			if (iScanned >= iWindowTicks)
				break;

			const int iTicks = std::max(tSample.m_iTicks, 1);
			const float flRate = tSample.m_flYaw / float(iTicks);
			const int iSign = std::fabs(flRate) >= flSignDeadband ? (flRate > 0.f ? 1 : -1) : 0;
			if (iSign && vPhases.back().m_iSign && iSign != vPhases.back().m_iSign)
				vPhases.emplace_back();

			Phase& tPhase = vPhases.back();
			if (iSign && !tPhase.m_iSign)
				tPhase.m_iSign = iSign;
			tPhase.m_iTicks += iTicks;
			tPhase.m_iSamples++;
			tPhase.m_flYaw += tSample.m_flYaw;
			iScanned += iTicks;
		}

		const int iPhases = int(vPhases.size());
		if (!vPhases[0].m_iSign)
			return tResult;

		tResult.m_iChanges = iPhases - 1;
		tResult.m_iCurrentTicks = vPhases[0].m_iTicks;
		tResult.m_iCurrentSamples = vPhases[0].m_iSamples;

		// turn rate: everything but the cut off oldest phase, the newest phase counts for what it has shown so far
		{
			const int iUsed = std::max(iPhases - 1, 1);
			float flYaw = 0.f; int iTicks = 0;
			for (int i = 0; i < iUsed; i++)
				flYaw += std::fabs(vPhases[i].m_flYaw), iTicks += vPhases[i].m_iTicks;
			if (iTicks > 0)
				tResult.m_flRate = float(vPhases[0].m_iSign) * flYaw / float(iTicks);
		}

		// half period: median length of the complete phases, rejected when they are too irregular to extrapolate
		std::vector<int> vLengths;
		for (int i = 1; i + 1 < iPhases; i++)
			vLengths.push_back(vPhases[i].m_iTicks);

		int iHalfPeriod = 0;
		if (!vLengths.empty())
		{
			std::sort(vLengths.begin(), vLengths.end());
			const size_t iCount = vLengths.size();
			const float flMedian = iCount % 2 ? float(vLengths[iCount / 2]) : 0.5f * float(vLengths[iCount / 2 - 1] + vLengths[iCount / 2]);
			const int iMedian = int(flMedian + 0.5f);
			const float flTolerance = float(std::max(iMedian / 2, 2));

			bool bRegular = true;
			for (int iLength : vLengths)
				bRegular = bRegular && std::fabs(float(iLength) - flMedian) <= flTolerance;
			if (bRegular && iMedian >= iMinHalfPeriod && iMedian <= iWindowTicks)
				iHalfPeriod = iMedian;
		}

		// the player stayed in this direction well beyond the measured period, their alternation has stopped
		// (the margin tolerates natural half period jitter)
		if (iHalfPeriod && tResult.m_iCurrentTicks > iHalfPeriod + std::max(iHalfPeriod / 2, 2))
			iHalfPeriod = 0, tResult.m_bStale = true;

		tResult.m_iHalfPeriod = iHalfPeriod;
		return tResult;
	}

	// Ground coasting (no movement input, only friction slows the player)

	// UNCALIBRATED: the observed speed loss must be within this range of the loss friction alone causes.
	// Holding the opposite direction (an A/D reversal) loses several times more, holding the direction loses nothing.
	inline constexpr float COAST_MIN_DECAY_RATIO = 0.6f;
	inline constexpr float COAST_MAX_DECAY_RATIO = 1.6f;
	// speeds above max speed are decayed by friction even with input held, so they say nothing about the input
	inline constexpr float COAST_SPEED_MARGIN = 1.02f;

	struct SpeedSample
	{
		float m_flSpeed = 0.f;		// 2D speed
		int m_iTicksFromNewer = 0;	// ticks between this sample and the next newer one (0 for the newest sample)
	};

	// speed after friction alone (CGameMovement::Friction without edge friction), flFriction = sv_friction, flStopSpeed = sv_stopspeed
	inline float CoastSpeed(float flSpeed, int iTicks, float flFriction, float flStopSpeed, float flTickInterval)
	{
		for (int i = 0; i < iTicks && flSpeed > 0.f; i++)
		{
			const float flControl = std::max(flSpeed, flStopSpeed);
			flSpeed = std::max(flSpeed - flControl * flFriction * flTickInterval, 0.f);
		}
		return flSpeed;
	}

	// samples are ordered newest first
	inline bool IsCoasting(const std::vector<SpeedSample>& vSamples, float flFriction, float flStopSpeed, float flTickInterval, float flMaxSpeed, int iPairs)
	{
		if (iPairs < 1 || int(vSamples.size()) < iPairs + 1 || !(flMaxSpeed > 0.f) || !(flFriction > 0.f) || !(flTickInterval > 0.f))
			return false;

		for (int i = 0; i <= iPairs; i++)
		{
			if (!(vSamples[i].m_flSpeed > 0.f) || vSamples[i].m_flSpeed > flMaxSpeed * COAST_SPEED_MARGIN)
				return false;
		}

		for (int i = 1; i <= iPairs; i++)
		{
			const float flNewer = vSamples[i - 1].m_flSpeed, flOlder = vSamples[i].m_flSpeed;
			const int iTicks = std::max(vSamples[i].m_iTicksFromNewer, 1);

			const float flExpectedLoss = flOlder - CoastSpeed(flOlder, iTicks, flFriction, flStopSpeed, flTickInterval);
			const float flObservedLoss = flOlder - flNewer;
			if (!(flExpectedLoss > 0.f) || flObservedLoss < flExpectedLoss * COAST_MIN_DECAY_RATIO || flObservedLoss > flExpectedLoss * COAST_MAX_DECAY_RATIO)
				return false;
		}
		return true;
	}

	// Bunnyhop detection

	// UNCALIBRATED: a ground contact that lasted at most this many ticks counts as a bunnyhop touch
	inline constexpr int BHOP_MAX_GROUND_TICKS = 3;
	// UNCALIBRATED: the airtime before the touch must be at least this long, which separates hops from stairs and bumpy ground
	inline constexpr int BHOP_MIN_AIR_TICKS = 12;
	inline constexpr int BHOP_MIN_TOUCHES = 1;

	enum class MoveState { Ground, Air, Other };

	struct ModeSample
	{
		MoveState m_eState = MoveState::Other;
		int m_iTicksFromNewer = 0;	// ticks between this sample and the next newer one (0 for the newest sample)
	};

	// samples are ordered newest first
	inline bool IsBunnyHopping(const std::vector<ModeSample>& vSamples, int iMaxGroundTicks = BHOP_MAX_GROUND_TICKS, int iMinAirTicks = BHOP_MIN_AIR_TICKS, int iMinTouches = BHOP_MIN_TOUCHES)
	{
		const int iCount = int(vSamples.size());
		if (iCount < 3)
			return false;

		std::vector<int> vTicksAgo(iCount, 0);
		for (int i = 1; i < iCount; i++)
			vTicksAgo[i] = vTicksAgo[i - 1] + std::max(vSamples[i].m_iTicksFromNewer, 1);

		struct Run
		{
			MoveState m_eState;
			int m_iFirst;
			int m_iLast;
		};
		std::vector<Run> vRuns;
		for (int i = 0; i < iCount; i++)
		{
			if (vRuns.empty() || vRuns.back().m_eState != vSamples[i].m_eState)
				vRuns.push_back({ vSamples[i].m_eState, i, i });
			else
				vRuns.back().m_iLast = i;
		}
		if (vRuns.size() < 3)
			return false;

		// ticks from the newest sample of the run to the first sample of the next older run (a lower bound for the oldest run)
		auto Span = [&](const Run& tRun)
			{
				const int iEnd = tRun.m_iLast + 1 < iCount ? vTicksAgo[tRun.m_iLast + 1] : vTicksAgo[tRun.m_iLast];
				return iEnd - vTicksAgo[tRun.m_iFirst];
			};

		// right now the player has to be in the air, or have only just touched the ground
		const Run& tNewest = vRuns.front();
		if (tNewest.m_eState == MoveState::Other || (tNewest.m_eState == MoveState::Ground && Span(tNewest) > iMaxGroundTicks))
			return false;

		int iTouches = 0;
		for (size_t i = 1; i + 1 < vRuns.size(); i++)
		{
			if (vRuns[i].m_eState != MoveState::Ground || Span(vRuns[i]) > iMaxGroundTicks)
				continue;
			if (vRuns[i - 1].m_eState != MoveState::Air || vRuns[i + 1].m_eState != MoveState::Air)
				continue;
			if (Span(vRuns[i + 1]) < iMinAirTicks)
				continue;
			iTouches++;
		}
		return iTouches >= iMinTouches;
	}
}
