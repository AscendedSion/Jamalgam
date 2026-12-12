#pragma once
// Pure movement-history and movement-physics math used by MovementSimulation.cpp.
// Standard headers only, no game types, so it can be built and checked without the game (see StrafeMathTest.cpp).
// Every constant marked UNCALIBRATED is a starting value that has never been tuned against real TF2 data.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <vector>

namespace StrafeMath
{
	inline constexpr float kPi = 3.14159265358979323846f;
	inline constexpr float kDegToRad = kPi / 180.f;
	inline constexpr float kRadToDeg = 180.f / kPi;

	// ------------------------------------------------------------------------------------------------
	// Heading fit
	// ------------------------------------------------------------------------------------------------

	// UNCALIBRATED: a sample this many ticks older than the newest one counts half as much, 0 = every sample counts the same.
	// Off by default: weighting towards the newest samples follows a turn that is still ramping up and makes the prediction over-turn.
	inline constexpr float HEADING_RECENCY_HALF_LIFE = 0.f;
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

	inline float GetSampleWeight(float flTicksAgo, float flSpeedFraction, float flHalfLife = HEADING_RECENCY_HALF_LIFE)
	{
		const float flRecency = flHalfLife > 0.f ? std::exp2(-std::max(flTicksAgo, 0.f) / flHalfLife) : 1.f;
		const float flSpeed = std::clamp(flSpeedFraction / HEADING_FULL_WEIGHT_SPEED, HEADING_MIN_SPEED_WEIGHT, 1.f);
		return flRecency * flSpeed;
	}

	// weighted least squares line through heading over time: slope in degrees per tick (positive = turning left) and the weighted mean of the
	// time axis (negative ticks, 0 = newest sample). Unlike the sum of per-sample direction changes, which only depends on the first and the
	// last sample, this uses every sample.
	inline bool FitHeadingLine(const HeadingSample* pSamples, size_t nCount, float& flSlope, float& flMeanX)
	{
		flSlope = flMeanX = 0.f;
		if (!pSamples || nCount < 2)
			return false;

		double dWeight = 0., dX = 0., dY = 0.;
		for (size_t i = 0; i < nCount; i++)
		{
			const double dW = std::max(double(pSamples[i].m_flWeight), 0.);
			dWeight += dW;
			dX += dW * -double(pSamples[i].m_flTicksAgo);
			dY += dW * double(pSamples[i].m_flHeading);
		}
		if (!(dWeight > 1e-9))
			return false;

		const double dMeanX = dX / dWeight, dMeanY = dY / dWeight;
		double dSxx = 0., dSxy = 0.;
		for (size_t i = 0; i < nCount; i++)
		{
			const double dW = std::max(double(pSamples[i].m_flWeight), 0.);
			const double dDX = -double(pSamples[i].m_flTicksAgo) - dMeanX, dDY = double(pSamples[i].m_flHeading) - dMeanY;
			dSxx += dW * dDX * dDX;
			dSxy += dW * dDX * dDY;
		}
		if (!(dSxx > 1e-9))
			return false;

		flSlope = float(dSxy / dSxx);
		flMeanX = float(dMeanX);
		return std::isfinite(flSlope);
	}

	inline bool FitHeadingRate(const std::vector<HeadingSample>& vSamples, float& flRate)
	{
		float flMeanX = 0.f;
		return FitHeadingLine(vSamples.data(), vSamples.size(), flRate, flMeanX);
	}

	// ------------------------------------------------------------------------------------------------
	// How long a measured turn lasts
	// ------------------------------------------------------------------------------------------------

	// UNCALIBRATED: a recent turn rate below this fraction of the window rate means the turn is fading
	inline constexpr float TURN_DECAY_RATIO = 0.85f;
	inline constexpr int TURN_RECENT_MIN_SAMPLES = 4;
	// UNCALIBRATED: span of the newest samples that decides whether a turn is tightening, ticks
	inline constexpr float TURN_LATEST_SPAN = 3.f;
	// UNCALIBRATED: no turn is predicted to continue for more than this many degrees in total
	inline constexpr float TURN_MAX_TOTAL = 180.f;

	struct TurnEstimate
	{
		float m_flRate = 0.f;	// degrees per tick, 0 = the turn is over
		int m_iTicks = 0;		// ticks the turn lasts from now on
	};

	// Extrapolating the average rate of the whole window forever is wrong for a turn that is ending: the player finishes the turn and runs
	// straight, the simulation keeps circling. This compares the recent rate with the window rate:
	//  - recent rate gone               -> the turn is over, no turn
	//  - recent rate has the other sign -> direction flipped, the recent rate for iReversalTicks
	//  - recent rate similar            -> the window rate for as long as it has been observed (clamped to iMinTicks..iMaxTicks)
	//  - recent rate smaller            -> exponential fade: the recent rate for tau ticks, tau from the drop between the window centre and
	//                                      now, which equals the remaining turn angle of the exponential
	inline TurnEstimate EstimateTurn(const std::vector<HeadingSample>& vSamples, float flMinRate, int iMinTicks, int iMaxTicks, int iReversalTicks, float flMaxTotal = TURN_MAX_TOTAL)
	{
		TurnEstimate tResult;
		if (vSamples.size() < 2)
			return tResult;

		float flWindowRate = 0.f, flWindowMeanX = 0.f;
		if (!FitHeadingLine(vSamples.data(), vSamples.size(), flWindowRate, flWindowMeanX) || !(std::fabs(flWindowRate) > 0.f))
			return tResult;

		auto Finish = [&](float flRate, int iTicks)
			{
				iTicks = std::max(iTicks, 1);
				if (std::fabs(flRate) * float(iTicks) > flMaxTotal)
					iTicks = std::max(int(flMaxTotal / std::fabs(flRate)), 1);
				tResult.m_flRate = flRate;
				tResult.m_iTicks = iTicks;
				return tResult;
			};

		const float flSpan = vSamples.back().m_flTicksAgo;
		const int iSustain = std::clamp(int(flSpan + 0.5f), iMinTicks, iMaxTicks);

		const float flRecentSpan = std::clamp(flSpan / 3.f, 4.f, 10.f);
		size_t nRecent = 0;
		while (nRecent < vSamples.size() && vSamples[nRecent].m_flTicksAgo <= flRecentSpan)
			nRecent++;
		nRecent = std::max(nRecent, size_t(TURN_RECENT_MIN_SAMPLES));
		if (nRecent >= vSamples.size())
			return Finish(flWindowRate, iSustain); // not enough older history to see a trend

		float flRecentRate = 0.f, flRecentMeanX = 0.f;
		if (!FitHeadingLine(vSamples.data(), nRecent, flRecentRate, flRecentMeanX))
			return Finish(flWindowRate, iSustain);

		// tightening: the newest ticks turn clearly harder than the window in the same direction (a player resuming or
		// sharpening a circle strafe). The window rate here used to be kept, which diluted the turn with the softer older part.
		{
			size_t nLatest = 0;
			while (nLatest < vSamples.size() && vSamples[nLatest].m_flTicksAgo <= TURN_LATEST_SPAN)
				nLatest++;
			nLatest = std::max(nLatest, size_t(TURN_RECENT_MIN_SAMPLES));
			float flLatestRate = 0.f, flLatestMeanX = 0.f;
			if (nLatest < vSamples.size() && FitHeadingLine(vSamples.data(), nLatest, flLatestRate, flLatestMeanX)
				&& flLatestRate * flWindowRate > 0.f && std::fabs(flLatestRate) * TURN_DECAY_RATIO >= std::fabs(flWindowRate)
				&& std::fabs(flLatestRate) >= std::fabs(flRecentRate))
				return Finish(flLatestRate, iSustain);
		}

		if (std::fabs(flRecentRate) < flMinRate)
			return tResult; // the turn is over
		if (flRecentRate * flWindowRate < 0.f)
			return Finish(flRecentRate, iReversalTicks);

		const float flRatio = std::fabs(flRecentRate) / std::fabs(flWindowRate);
		if (flRatio >= TURN_DECAY_RATIO)
			return Finish(flWindowRate, iSustain);

		const float flDeltaTicks = std::max(flRecentMeanX - flWindowMeanX, 1.f);
		const float flTau = flDeltaTicks / std::log(1.f / flRatio);
		return Finish(flRecentRate, std::clamp(int(flTau + 0.5f), 2, iMaxTicks));
	}

	// ------------------------------------------------------------------------------------------------
	// Speed limit of airborne players
	// ------------------------------------------------------------------------------------------------

	// UNCALIBRATED: records looked at, and the headroom above the observed speed
	inline constexpr int AIR_SPEED_RECORDS = 4;
	inline constexpr float AIR_SPEED_HEADROOM = 1.1f;

	// second highest of the given speeds (the highest if there is only one): one spiked sample can't raise it, but a player that was just
	// blasted, whose newest two or more records are fast, can
	inline float RobustPeakSpeed(std::vector<float> vSpeeds)
	{
		if (vSpeeds.empty())
			return 0.f;
		std::sort(vSpeeds.begin(), vSpeeds.end(), std::greater<float>());
		return vSpeeds.size() > 1 ? vSpeeds[1] : vSpeeds[0];
	}

	// ------------------------------------------------------------------------------------------------
	// Air strafe view lag
	// ------------------------------------------------------------------------------------------------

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

	// the physics cannot turn an airborne velocity faster than this per tick (degrees). A measured turn above it is not
	// a strafe, and rotating the simulated view faster than the velocity can follow swings the wish direction behind
	// the player, which brakes the simulated player to a crawl (large underprediction of the distance travelled).
	inline float GetAirMaxTurn(float flSpeed)
	{
		if (!(flSpeed > AIR_WISHSPEED_CAP))
			return 180.f;
		return std::atan(AIR_WISHSPEED_CAP / flSpeed) * kRadToDeg;
	}

	// ------------------------------------------------------------------------------------------------
	// Air turn, full model
	// ------------------------------------------------------------------------------------------------

	// sv_airaccelerate, the class max speed, the wish speed of the input (clamped to the max speed), the air speed cap, the tick
	struct AirParams
	{
		float m_flAccelerate = 10.f;
		float m_flMaxSpeed = 300.f;
		float m_flWishSpeed = 450.f;
		float m_flCap = AIR_WISHSPEED_CAP;
		float m_flInterval = 0.015f;
	};

	// One tick of CGameMovement::AirAccelerate for a 2D velocity (flSpeed, 0) and a wish direction flAngle degrees to the left of it.
	// Returns the heading change in degrees. The 30 unit cap only limits the "addspeed" test: once the wish direction points
	// slightly behind perpendicular, addspeed grows past 30 and the full accelerate * wishspeed * frametime (36-45 units) is added.
	// That is how circle strafers turn well past atan(30 / speed): GetAirMaxTurn cut a 3.4 degree per tick strafe at 600 u/s to 2.7.
	inline float AirTickTurn(float flSpeed, float flAngle, const AirParams& p, float* pNewSpeed = nullptr)
	{
		const float flWishSpeed = std::min(p.m_flWishSpeed, p.m_flMaxSpeed);
		const float flWishSpd = std::min(flWishSpeed, p.m_flCap);
		const float flRad = flAngle * kDegToRad;
		const float flWishX = std::cos(flRad), flWishY = std::sin(flRad);
		float flX = flSpeed, flY = 0.f;
		const float flAdd = flWishSpd - flSpeed * flWishX;
		if (flAdd > 0.f)
		{
			const float flAccel = std::min(p.m_flAccelerate * flWishSpeed * p.m_flInterval, flAdd);
			flX += flAccel * flWishX, flY += flAccel * flWishY;
		}
		if (pNewSpeed)
			*pNewSpeed = std::hypot(flX, flY);
		return std::atan2(flY, flX) * kRadToDeg;
	}

	// fastest heading change per tick the air physics allows at this speed, degrees
	inline float GetAirMaxTurnFull(float flSpeed, const AirParams& p)
	{
		float flBest = 0.f;
		for (float flAngle = 0.f; flAngle <= 180.f; flAngle += 0.5f)
			flBest = std::max(flBest, AirTickTurn(flSpeed, flAngle, p));
		return flBest;
	}

	// Angle between the velocity and the wish direction (degrees, towards the turn) that turns the velocity flRate degrees per tick.
	// Below 90 the velocity runs ahead of the strafe direction, above 90 the strafe direction has to point slightly backwards.
	// A rate beyond the physics gets the angle of the fastest turn.
	inline float GetAirWishAngle(float flSpeed, float flRate, const AirParams& p)
	{
		const float flAbs = std::fabs(flRate);
		if (!(flSpeed > 1.f) || !(p.m_flInterval > 0.f))
			return 90.f;

		float flPrevious = 0.f, flBest = 90.f, flBestTurn = -1.f;
		for (float flAngle = 1.f; flAngle <= 180.f; flAngle += 1.f)
		{
			const float flTurn = AirTickTurn(flSpeed, flAngle, p);
			if (flTurn >= flAbs)
			{
				float flLo = flPrevious, flHi = flAngle;
				for (int i = 0; i < 24; i++)
				{
					const float flMid = 0.5f * (flLo + flHi);
					if (AirTickTurn(flSpeed, flMid, p) >= flAbs) flHi = flMid; else flLo = flMid;
				}
				return 0.5f * (flLo + flHi);
			}
			if (flTurn > flBestTurn)
				flBestTurn = flTurn, flBest = flAngle;
			flPrevious = flAngle;
		}
		return flBest;
	}

	// ------------------------------------------------------------------------------------------------
	// Ground turn lead
	// ------------------------------------------------------------------------------------------------

	// Source ground movement constants (sv_accelerate, sv_friction, sv_stopspeed, the class max speed, the tick interval)
	struct GroundParams
	{
		float m_flAccelerate = 10.f;
		float m_flFriction = 4.f;
		float m_flStopSpeed = 100.f;
		float m_flMaxSpeed = 300.f;
		float m_flInterval = 0.015f;
	};

	// the lead is never larger than this many degrees
	inline constexpr float GROUND_LEAD_MAX = 90.f;

	// One tick of CGameMovement ground movement (Friction, then Accelerate, then the max speed clamp) for a 2D velocity
	// (flSpeed, 0) and a wish direction flAngle degrees to the left of it. Returns the heading change of the velocity in degrees.
	inline float GroundTickTurn(float flSpeed, float flWishSpeed, float flAngle, const GroundParams& p, float* pNewSpeed = nullptr)
	{
		float flX = flSpeed, flY = 0.f;
		if (flSpeed > 0.1f)
		{
			const float flControl = std::max(flSpeed, p.m_flStopSpeed);
			flX = std::max(flSpeed - flControl * p.m_flFriction * p.m_flInterval, 0.f);
		}

		const float flWish = std::min(flWishSpeed, p.m_flMaxSpeed);
		const float flRad = flAngle * kDegToRad;
		const float flWishX = std::cos(flRad), flWishY = std::sin(flRad);
		const float flAdd = flWish - (flX * flWishX + flY * flWishY);
		if (flAdd > 0.f)
		{
			const float flAccel = std::min(p.m_flAccelerate * p.m_flInterval * flWish, flAdd);
			flX += flAccel * flWishX, flY += flAccel * flWishY;
		}

		const float flLength = std::hypot(flX, flY);
		if (flLength > p.m_flMaxSpeed && flLength > 0.f)
			flX *= p.m_flMaxSpeed / flLength, flY *= p.m_flMaxSpeed / flLength;
		if (pNewSpeed)
			*pNewSpeed = std::min(flLength, p.m_flMaxSpeed);
		return std::atan2(flY, flX) * kRadToDeg;
	}

	// A grounded player that turns does not run where they are pointing: friction and the acceleration limit make the
	// velocity trail the wish direction. To turn the velocity flYawRate degrees per tick the wish direction has to lead it
	// by the returned angle (degrees, always >= 0, apply it in the turn direction). Starting the simulated wish direction on
	// the velocity heading instead leaves the whole predicted path rotated backwards by about this angle: an under-turn.
	inline float GetGroundStrafeLead(float flSpeed, float flWishSpeed, float flYawRate, const GroundParams& p)
	{
		const float flRate = std::fabs(flYawRate);
		if (!(flSpeed > 1.f) || !(flWishSpeed > 1.f) || !(flRate > 0.f) || !(p.m_flInterval > 0.f) || !(p.m_flMaxSpeed > 1.f))
			return 0.f;
		// above max speed the clamp, not the turn, decides the one tick result, and friction brings the player down to max
		// speed within a few ticks anyway: the steady state lead is the one at max speed
		flSpeed = std::min(flSpeed, p.m_flMaxSpeed);
		flWishSpeed = std::min(flWishSpeed, p.m_flMaxSpeed);

		// first scan step whose one tick turn reaches the rate, then bisect inside that step
		float flPrevious = 0.f, flBest = 0.f, flBestTurn = 0.f;
		for (float flAngle = 1.f; flAngle <= GROUND_LEAD_MAX; flAngle += 1.f)
		{
			const float flTurn = GroundTickTurn(flSpeed, flWishSpeed, flAngle, p);
			if (flTurn >= flRate)
			{
				float flLo = flPrevious, flHi = flAngle;
				for (int i = 0; i < 24; i++)
				{
					const float flMid = 0.5f * (flLo + flHi);
					if (GroundTickTurn(flSpeed, flWishSpeed, flMid, p) >= flRate) flHi = flMid; else flLo = flMid;
				}
				return 0.5f * (flLo + flHi);
			}
			if (flTurn > flBestTurn)
				flBestTurn = flTurn, flBest = flAngle;
			flPrevious = flAngle;
		}
		return flBest; // the physics cannot turn that fast, the lead that turns the most
	}

	// ------------------------------------------------------------------------------------------------
	// Strafe phases (alternating strafes)
	// ------------------------------------------------------------------------------------------------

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

	// UNCALIBRATED: a strafe reversal only counts once the heading has swung back this many degrees from its extreme.
	// Heading jitter (a sample flicking a few degrees one way and straight back) never reaches it, a real A/D strafe does.
	inline constexpr float PHASE_HYSTERESIS = 8.f;
	inline constexpr int PHASE_MIN_HALF_PERIOD = 4;

	// Same result as AnalyzePhases, but from the heading track (newest first, unwrapped, m_flTicksAgo ascending) with hysteresis:
	// a direction reversal is a turning point of the heading that it has moved away from by at least flHysteresis degrees.
	// The rate is the NET turn of the phases per tick, so noise that flicks back and forth adds nothing to it (summing the
	// absolute per sample turns, as AnalyzePhases does, turned pure jitter into a several degree per tick strafe).
	inline PhaseResult AnalyzeHeadingPhases(const std::vector<HeadingSample>& vSamples, float flHysteresis, float flWindowTicks, int iMinHalfPeriod = PHASE_MIN_HALF_PERIOD)
	{
		PhaseResult tResult;
		size_t nCount = 0;
		while (nCount < vSamples.size() && vSamples[nCount].m_flTicksAgo <= flWindowTicks)
			nCount++;
		if (nCount < 3)
			return tResult;

		struct Pivot { float m_flTime; float m_flHeading; size_t m_iIndex; };
		std::vector<Pivot> vPivots;	// oldest first
		int iDirection = 0;
		// walk oldest -> newest
		size_t iFirst = nCount - 1;
		float flMax = vSamples[iFirst].m_flHeading, flMin = flMax;
		size_t iMax = iFirst, iMin = iFirst;
		float flExtreme = flMax; size_t iExtreme = iFirst;
		for (size_t n = nCount - 1; n-- > 0;)
		{
			const float flHeading = vSamples[n].m_flHeading;
			if (!iDirection)
			{
				if (flHeading > flMax) flMax = flHeading, iMax = n;
				if (flHeading < flMin) flMin = flHeading, iMin = n;
				if (flHeading - flMin >= flHysteresis && iMin != n)
				{
					vPivots.push_back({ vSamples[iMin].m_flTicksAgo, flMin, iMin });
					iDirection = 1, flExtreme = flHeading, iExtreme = n;
				}
				else if (flMax - flHeading >= flHysteresis && iMax != n)
				{
					vPivots.push_back({ vSamples[iMax].m_flTicksAgo, flMax, iMax });
					iDirection = -1, flExtreme = flHeading, iExtreme = n;
				}
				continue;
			}

			if (float(iDirection) * (flHeading - flExtreme) > 0.f)
				flExtreme = flHeading, iExtreme = n;
			else if (float(iDirection) * (flExtreme - flHeading) >= flHysteresis)
			{
				vPivots.push_back({ vSamples[iExtreme].m_flTicksAgo, flExtreme, iExtreme });
				iDirection = -iDirection, flExtreme = flHeading, iExtreme = n;
			}
		}
		if (!iDirection || vPivots.empty())
			return tResult;	// no turn of at least the hysteresis inside the window

		const Pivot& tLast = vPivots.back();
		tResult.m_iChanges = int(vPivots.size()) - 1;	// the first pivot only starts the oldest (cut off) phase
		tResult.m_iCurrentTicks = std::max(int(tLast.m_flTime - vSamples[0].m_flTicksAgo + 0.5f), 1);
		tResult.m_iCurrentSamples = int(tLast.m_iIndex);

		// rate: net turn of the complete phases plus the running one, signed by the running phase
		float flTurn = std::fabs(vSamples[0].m_flHeading - tLast.m_flHeading), flTicks = tLast.m_flTime - vSamples[0].m_flTicksAgo;
		std::vector<int> vLengths;
		for (size_t k = 1; k + 1 < vPivots.size(); k++)
		{
			const float flLength = vPivots[k].m_flTime - vPivots[k + 1].m_flTime;
			flTurn += std::fabs(vPivots[k + 1].m_flHeading - vPivots[k].m_flHeading), flTicks += flLength;
			vLengths.push_back(std::max(int(flLength + 0.5f), 1));
		}
		if (flTicks > 0.f)
			tResult.m_flRate = float(iDirection) * flTurn / flTicks;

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
			if (bRegular && iMedian >= iMinHalfPeriod && float(iMedian) <= flWindowTicks)
				iHalfPeriod = iMedian;
		}
		if (iHalfPeriod && tResult.m_iCurrentTicks > iHalfPeriod + std::max(iHalfPeriod / 2, 2))
			iHalfPeriod = 0, tResult.m_bStale = true;

		tResult.m_iHalfPeriod = iHalfPeriod;
		return tResult;
	}

	// ------------------------------------------------------------------------------------------------
	// Heading from positions
	// ------------------------------------------------------------------------------------------------

	// UNCALIBRATED: a heading is measured over at least / at most this many ticks of movement
	inline constexpr int HEADING_BASELINE_TICKS = 3;
	inline constexpr int HEADING_BASELINE_MAX_TICKS = 8;

	struct PositionSample
	{
		float m_flX = 0.f, m_flY = 0.f;
		int m_iTicksFromNewer = 0;	// ticks between this sample and the next newer one (0 for the newest sample)
	};

	struct TrackPoint
	{
		size_t m_iSample = 0;		// position sample the heading was measured from (the newer end)
		float m_flTicksAgo = 0.f;	// midpoint of the measurement, ticks before the newest position
		float m_flHeading = 0.f;	// degrees, NOT unwrapped
	};

	// The heading of every sample measured from its displacement over the shortest span of at least iBaseTicks, stamped at the
	// midpoint of that span (the chord of an arc points along the arc at its midpoint, so a steady turn is measured exactly).
	// A single network update covers 1-2 ticks, over which origin quantization and uneven update spacing move the heading
	// by several degrees: the velocity of one update is far too noisy to measure a turn rate or a start heading from.
	// Samples newest first; the track stops where no older sample gives a long enough span.
	inline std::vector<TrackPoint> BuildHeadingTrack(const std::vector<PositionSample>& vSamples, int iBaseTicks = HEADING_BASELINE_TICKS, int iMaxTicks = HEADING_BASELINE_MAX_TICKS)
	{
		std::vector<TrackPoint> vTrack;
		const size_t nCount = vSamples.size();
		std::vector<int> vTicksAgo(nCount, 0);
		for (size_t i = 1; i < nCount; i++)
			vTicksAgo[i] = vTicksAgo[i - 1] + std::max(vSamples[i].m_iTicksFromNewer, 1);

		for (size_t i = 0; i < nCount; i++)
		{
			size_t j = i + 1;
			while (j < nCount && vTicksAgo[j] - vTicksAgo[i] < iBaseTicks)
				j++;
			if (j >= nCount)
				break;
			const int iSpan = vTicksAgo[j] - vTicksAgo[i];
			if (iSpan > iMaxTicks)
				break;	// a gap in the history, older headings would not be comparable

			const float flX = vSamples[i].m_flX - vSamples[j].m_flX, flY = vSamples[i].m_flY - vSamples[j].m_flY;
			if (!(std::hypot(flX, flY) > std::max(0.5f * float(iSpan), 1.f)))
				break;	// barely moving, the direction is meaningless
			vTrack.push_back({ i, float(vTicksAgo[i]) + 0.5f * float(iSpan), std::atan2(flY, flX) * kRadToDeg });
		}
		return vTrack;
	}

	// ------------------------------------------------------------------------------------------------
	// Ground coasting (no movement input, only friction slows the player)
	// ------------------------------------------------------------------------------------------------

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

	// ------------------------------------------------------------------------------------------------
	// Bunnyhop detection
	// ------------------------------------------------------------------------------------------------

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
