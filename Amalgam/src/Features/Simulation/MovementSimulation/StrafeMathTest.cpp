// Standalone checks for StrafeMath.h.
// The air strafe checks use a model of Source's CGameMovement::AirAccelerate that is written from memory of the Source SDK.
// They prove that GetAirStrafeLead is consistent with that model, not that your build uses the same constants.

#include "StrafeMath.h"

#include <cstdio>
#include <cstdlib>
#include <random>

static int g_iFailures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { g_iFailures++; std::printf("FAIL line %d: %s | ", __LINE__, #cond); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

struct AirModel
{
	double m_flAccel = 10.;			// sv_airaccelerate
	double m_flMaxSpeed = 300.;		// class max speed, forward input 450 is clamped to this
	double m_flDt = 0.015;
	double m_flCap = 30.;
};

struct Vec2d { double x, y; };

// advances one tick: the view yaw (degrees) is rotated by flYawRate first, forward input only, wishdir = view + 90 * iSide
static Vec2d AirTick(const AirModel& m, Vec2d v, double& flViewYaw, double flYawRate, int iSide)
{
	flViewYaw += flYawRate;
	const double flWish = (flViewYaw + 90. * iSide) * StrafeMath::kDegToRad;
	const Vec2d vWish{ std::cos(flWish), std::sin(flWish) };

	const double flWishSpeed = m.m_flMaxSpeed;
	const double flWishSpd = std::min(flWishSpeed, m.m_flCap);
	const double flCurrent = v.x * vWish.x + v.y * vWish.y;
	const double flAdd = flWishSpd - flCurrent;
	if (flAdd > 0.)
	{
		const double flAccelSpeed = std::min(m.m_flAccel * flWishSpeed * m.m_flDt, flAdd);
		v.x += flAccelSpeed * vWish.x, v.y += flAccelSpeed * vWish.y;
	}
	return v;
}

static double Heading(Vec2d v) { return std::atan2(v.y, v.x) * StrafeMath::kRadToDeg; }

// heading error after iTicks relative to a velocity that turns exactly flRate per tick
static double HeadingError(double flSpeed, double flRate, double flStartView, int iTicks)
{
	AirModel m;
	Vec2d v{ flSpeed, 0. };
	double flView = flStartView;
	for (int i = 0; i < iTicks; i++)
		v = AirTick(m, v, flView, flRate, 1);
	return Heading(v) - flRate * iTicks;
}

// steady state view lag found by bisection on the model itself (independent of the closed form)
static double ExactLag(double flSpeed, double flRate)
{
	// lag L: view = velocity heading - L. Find L whose one tick heading change equals flRate.
	AirModel m;
	auto TickTurn = [&](double flLag)
		{
			Vec2d v{ flSpeed, 0. };
			double flView = -flLag;
			v = AirTick(m, v, flView, 0., 1);	// view already sits at its post-rotation value
			return Heading(v);
		};
	// the turn is monotonically decreasing in the lag between 0 and asin(cap / speed)
	double flLo = 0., flHi = std::asin(std::min(m.m_flCap / flSpeed, 1.)) * StrafeMath::kRadToDeg;
	if (TickTurn(flLo) <= flRate)
		return 0.;	// the physics cannot turn faster than the requested rate, no lag
	for (int i = 0; i < 60; i++)
	{
		const double flMid = 0.5 * (flLo + flHi);
		if (TickTurn(flMid) > flRate) flLo = flMid; else flHi = flMid;
	}
	return 0.5 * (flLo + flHi);
}

int main()
{
	std::mt19937 gen(12345);
	std::normal_distribution<float> noise(0.f, 0.15f);

	// fit heading rate against noisy samples, compare to the two end samples
	{
		std::vector<StrafeMath::HeadingSample> v;
		const float flRate = 2.4f;
		for (int i = 0; i < 25; i++)
			v.push_back({ float(i), -flRate * float(i) + noise(gen), StrafeMath::GetSampleWeight(float(i), 1.f) });
		float flFit = 0.f;
		CHECK(StrafeMath::FitHeadingRate(v, flFit), "fit failed");
		CHECK(std::fabs(flFit - flRate) < 0.08f, "fitted %f expected %f", flFit, flRate);

		// the telescoping estimate the old code effectively used: only the two end samples matter
		const float flEndpoints = (v.front().m_flHeading - v.back().m_flHeading) / v.back().m_flTicksAgo;
		std::printf("noisy strafe 2.4/tick: fit %.3f, endpoints %.3f\n", flFit, flEndpoints);
	}
	{
		// turn rate that grows towards the present: recency weighting must lean towards the recent rate
		std::vector<StrafeMath::HeadingSample> v;
		float flHeading = 0.f;
		for (int i = 0; i < 30; i++)
		{
			const float flRateAtSample = 1.f + 3.f * float(30 - i) / 30.f;	// 4.0 now, 1.0 thirty ticks ago
			v.push_back({ float(i), flHeading, StrafeMath::GetSampleWeight(float(i), 1.f) });
			flHeading -= flRateAtSample;
		}
		float flWeighted = 0.f, flFlat = 0.f;
		CHECK(StrafeMath::FitHeadingRate(v, flWeighted), "weighted fit failed");
		for (auto& s : v) s.m_flWeight = 1.f;
		CHECK(StrafeMath::FitHeadingRate(v, flFlat), "flat fit failed");
		CHECK(flWeighted > flFlat, "recency weighting did not lean to the newest rate: %f vs %f", flWeighted, flFlat);
		std::printf("accelerating turn (now 4.0): recency weighted %.3f, flat %.3f\n", flWeighted, flFlat);
	}
	{
		std::vector<StrafeMath::HeadingSample> one{ { 0.f, 0.f, 1.f } };
		float flRate = 1.f;
		CHECK(!StrafeMath::FitHeadingRate(one, flRate) && flRate == 0.f, "single sample must fail");
		std::vector<StrafeMath::HeadingSample> same{ { 3.f, 0.f, 1.f },{ 3.f, 5.f, 1.f } };
		CHECK(!StrafeMath::FitHeadingRate(same, flRate), "zero time span must fail");
	}

	// estimator variance: flat weights vs the two end samples
	{
		std::normal_distribution<float> n2(0.f, 0.15f);
		double dSumFit = 0., dSumFit2 = 0., dSumEnd = 0., dSumEnd2 = 0.;
		const int iRuns = 4000;
		for (int r = 0; r < iRuns; r++)
		{
			std::vector<StrafeMath::HeadingSample> v;
			for (int i = 0; i < 25; i++)
				v.push_back({ float(i), -2.4f * float(i) + n2(gen), 1.f });
			float flFit = 0.f;
			StrafeMath::FitHeadingRate(v, flFit);
			const float flEnd = (v.front().m_flHeading - v.back().m_flHeading) / v.back().m_flTicksAgo;
			dSumFit += flFit, dSumFit2 += double(flFit) * flFit, dSumEnd += flEnd, dSumEnd2 += double(flEnd) * flEnd;
		}
		const double dStdFit = std::sqrt(dSumFit2 / iRuns - (dSumFit / iRuns) * (dSumFit / iRuns));
		const double dStdEnd = std::sqrt(dSumEnd2 / iRuns - (dSumEnd / iRuns) * (dSumEnd / iRuns));
		std::printf("rate estimate std over %d runs of 25 noisy samples: fit %.4f, end samples %.4f (ratio %.2f)\n", iRuns, dStdFit, dStdEnd, dStdEnd / dStdFit);
		CHECK(dStdFit < dStdEnd, "fit should be less noisy than the end samples");
	}

	// GetAirStrafeLead against the air model
	{
		double flWorstClosedForm = 0.;
		for (double flSpeed : { 150., 250., 340., 480., 600., 900. })
		{
			for (double flRate : { 0.0, 0.5, 1.0, 2.0, 3.5 })
			{
				const double flExact = ExactLag(flSpeed, flRate);
				const double flClosed = StrafeMath::GetAirStrafeLead(float(flSpeed), float(flRate));
				flWorstClosedForm = std::max(flWorstClosedForm, std::fabs(flExact - flClosed));
				if (flSpeed == 340. && (flRate == 0.5 || flRate == 2.0))
					std::printf("lead speed %.0f rate %.1f: exact %.3f closed form %.3f\n", flSpeed, flRate, flExact, flClosed);
			}
		}
		CHECK(flWorstClosedForm < 1.0, "closed form deviates %.3f degrees from the model", flWorstClosedForm);
		std::printf("worst closed form deviation over the grid: %.3f degrees\n", flWorstClosedForm);
	}
	{
		// the point of the lag: starting the view on the velocity heading over-turns by about the lag, starting behind it does not
		for (double flSpeed : { 250., 340., 520. })
		{
			const double flRate = 2.0;
			const double flLead = StrafeMath::GetAirStrafeStartLag(float(flSpeed), float(flRate));
			const double flErrNaive = HeadingError(flSpeed, flRate, 0., 40);
			const double flErrLead = HeadingError(flSpeed, flRate, -flLead, 40);
			std::printf("speed %.0f rate %.1f: heading error after 40 ticks, naive %.2f deg, with lead %.2f deg\n", flSpeed, flRate, flErrNaive, flErrLead);
			CHECK(std::fabs(flErrLead) < 1.0, "lead start still off by %.3f", flErrLead);
			CHECK(std::fabs(flErrNaive) > 1.5 * std::fabs(flErrLead) + 0.5, "naive start was not clearly worse: %.3f vs %.3f", flErrNaive, flErrLead);
		}
		CHECK(StrafeMath::GetAirStrafeLead(20.f, 1.f) == 0.f && StrafeMath::GetAirStrafeStartLag(20.f, 1.f) == 0.f, "no lag at or below the cap");
		CHECK(StrafeMath::GetAirStrafeStartLag(340.f, 40.f) < 6.f + StrafeMath::AIR_LEAD_MAX, "a rate beyond physics must not blow up the start lag");
		CHECK(StrafeMath::GetAirStrafeLead(340.f, 6.f) == 0.f, "no lag when the turn exceeds what physics allows");
		CHECK(StrafeMath::GetAirStrafeLead(31.f, 0.f) <= StrafeMath::AIR_LEAD_MAX, "lag must stay bounded");
	}

	// AnalyzePhases
	{
		// newest first: 3 ticks into a left turn, then complete right/left phases of 6 ticks, then a truncated right phase
		auto Build = [](std::initializer_list<std::pair<int, float>> phases)
			{
				std::vector<StrafeMath::PhaseSample> v;
				for (auto& [iTicks, flRate] : phases)
					for (int i = 0; i < iTicks; i++)
						v.push_back({ flRate, 1 });
				return v;
			};

		auto vSamples = Build({ { 3, 2.5f },{ 6, -2.5f },{ 6, 2.5f },{ 4, -2.5f } });
		auto tResult = StrafeMath::AnalyzePhases(vSamples, 0.18f, 33);
		CHECK(tResult.m_iChanges == 3, "changes %d", tResult.m_iChanges);
		CHECK(tResult.m_iHalfPeriod == 6, "half period %d", tResult.m_iHalfPeriod);
		CHECK(tResult.m_iCurrentTicks == 3 && tResult.m_iCurrentSamples == 3, "current %d/%d", tResult.m_iCurrentTicks, tResult.m_iCurrentSamples);
		CHECK(std::fabs(tResult.m_flRate - 2.5f) < 1e-4f, "rate %f", tResult.m_flRate);
		CHECK(!tResult.m_bStale, "must not be stale");

		// the same strafe, newest phase is the right turn: sign follows the newest phase
		auto vRight = Build({ { 2, -2.f },{ 5, 2.f },{ 5, -2.f },{ 3, 2.f } });
		auto tRight = StrafeMath::AnalyzePhases(vRight, 0.18f, 33);
		CHECK(tRight.m_flRate < 0.f && tRight.m_iHalfPeriod == 5, "right rate %f half period %d", tRight.m_flRate, tRight.m_iHalfPeriod);

		// the alternation stopped: the newest phase is far longer than the half period
		auto vStale = Build({ { 14, 2.5f },{ 6, -2.5f },{ 6, 2.5f },{ 4, -2.5f } });
		auto tStale = StrafeMath::AnalyzePhases(vStale, 0.18f, 33);
		CHECK(tStale.m_bStale && tStale.m_iHalfPeriod == 0, "stale %d half period %d", tStale.m_bStale, tStale.m_iHalfPeriod);

		// irregular phase lengths cannot be extrapolated
		auto vIrregular = Build({ { 3, 2.5f },{ 2, -2.5f },{ 11, 2.5f },{ 4, -2.5f } });
		auto tIrregular = StrafeMath::AnalyzePhases(vIrregular, 0.18f, 33);
		CHECK(tIrregular.m_iChanges == 3 && tIrregular.m_iHalfPeriod == 0, "irregular half period %d", tIrregular.m_iHalfPeriod);

		// a consistent turn has no reversal
		auto vSteady = Build({ { 20, 1.5f } });
		auto tSteady = StrafeMath::AnalyzePhases(vSteady, 0.18f, 33);
		CHECK(tSteady.m_iChanges == 0 && tSteady.m_iHalfPeriod == 0, "steady changes %d", tSteady.m_iChanges);

		// samples inside the dead band neither start a phase nor reverse one
		std::vector<StrafeMath::PhaseSample> vNoise;
		for (int i = 0; i < 10; i++) vNoise.push_back({ (i % 2 ? 0.1f : -0.1f), 1 });
		for (int i = 0; i < 10; i++) vNoise.push_back({ 2.f, 1 });
		auto tNoise = StrafeMath::AnalyzePhases(vNoise, 0.18f, 33);
		CHECK(tNoise.m_iChanges == 0 && tNoise.m_iCurrentTicks == 20, "noise changes %d ticks %d", tNoise.m_iChanges, tNoise.m_iCurrentTicks);

		// all neutral
		std::vector<StrafeMath::PhaseSample> vNeutral(8, { 0.f, 1 });
		auto tNeutral = StrafeMath::AnalyzePhases(vNeutral, 0.18f, 33);
		CHECK(tNeutral.m_iChanges == 0 && tNeutral.m_flRate == 0.f, "neutral rate %f", tNeutral.m_flRate);

		// a choked record covering several ticks is one sample
		std::vector<StrafeMath::PhaseSample> vChoke{ { 6.f, 3 },{ -9.f, 3 },{ 9.f, 3 },{ -9.f, 3 } };
		auto tChoke = StrafeMath::AnalyzePhases(vChoke, 0.18f, 33);
		CHECK(tChoke.m_iChanges == 3 && tChoke.m_iHalfPeriod == 3 && std::fabs(tChoke.m_flRate - 24.f / 9.f) < 1e-4f, "choke half period %d rate %f", tChoke.m_iHalfPeriod, tChoke.m_flRate);

		std::printf("phases: half period %d, rate %.2f, current %d ticks\n", tResult.m_iHalfPeriod, tResult.m_flRate, tResult.m_iCurrentTicks);
	}

	// IsCoasting
	{
		const float flFriction = 4.f, flStop = 100.f, flDt = 0.015f, flMax = 300.f;

		auto BuildSpeeds = [&](float flStart, int iSamples, auto Next)
			{
				std::vector<StrafeMath::SpeedSample> v(iSamples);
				// built oldest -> newest, stored newest first
				float flSpeed = flStart;
				for (int i = iSamples - 1; i >= 0; i--)
				{
					v[i] = { flSpeed, i == iSamples - 1 ? 1 : 1 };
					flSpeed = Next(flSpeed);
				}
				v[0].m_iTicksFromNewer = 0;
				return v;
			};

		auto Coast = [&](float s) { return StrafeMath::CoastSpeed(s, 1, flFriction, flStop, flDt); };
		auto vCoast = BuildSpeeds(280.f, 5, Coast);
		CHECK(StrafeMath::IsCoasting(vCoast, flFriction, flStop, flDt, flMax, 3), "friction only deceleration must coast");

		auto vHeld = BuildSpeeds(299.f, 5, [](float s) { return s; });
		CHECK(!StrafeMath::IsCoasting(vHeld, flFriction, flStop, flDt, flMax, 3), "held input must not coast");

		// A/D reversal: friction plus opposing acceleration, a loss several times larger than friction alone
		auto vReverse = BuildSpeeds(290.f, 5, [&](float s) { return std::max(s - (s * flFriction * flDt + 45.f), 5.f); });
		CHECK(!StrafeMath::IsCoasting(vReverse, flFriction, flStop, flDt, flMax, 3), "an input reversal must not coast");

		// above max speed friction decays the player even with the input held
		auto vOver = BuildSpeeds(500.f, 5, Coast);
		CHECK(!StrafeMath::IsCoasting(vOver, flFriction, flStop, flDt, flMax, 3), "over max speed says nothing about the input");

		// slow end of a stop, below stopspeed friction removes a constant amount
		auto vSlow = BuildSpeeds(90.f, 5, Coast);
		CHECK(StrafeMath::IsCoasting(vSlow, flFriction, flStop, flDt, flMax, 3), "stop speed region must coast");

		// choked history: one record covers 3 ticks of friction
		std::vector<StrafeMath::SpeedSample> vChoke(4);
		float flS = 250.f;
		for (int i = 3; i >= 0; i--)
		{
			vChoke[i] = { flS, i == 0 ? 0 : 3 };
			flS = StrafeMath::CoastSpeed(flS, 3, flFriction, flStop, flDt);
		}
		CHECK(StrafeMath::IsCoasting(vChoke, flFriction, flStop, flDt, flMax, 3), "choked coast must be recognised");

		CHECK(!StrafeMath::IsCoasting(vCoast, 0.f, flStop, flDt, flMax, 3), "missing friction must disable the check");
		CHECK(!StrafeMath::IsCoasting(vCoast, flFriction, flStop, flDt, flMax, 9), "not enough samples");
	}

	// IsBunnyHopping
	{
		using S = StrafeMath::MoveState;
		auto Build = [](std::initializer_list<std::pair<S, int>> runs)
			{
				std::vector<StrafeMath::ModeSample> v;
				for (auto& [eState, iCount] : runs)
					for (int i = 0; i < iCount; i++)
						v.push_back({ eState, v.empty() ? 0 : 1 });
				return v;
			};

		CHECK(StrafeMath::IsBunnyHopping(Build({ { S::Air, 8 },{ S::Ground, 1 },{ S::Air, 30 } })), "hop with a one tick touch");
		CHECK(StrafeMath::IsBunnyHopping(Build({ { S::Air, 8 },{ S::Ground, 3 },{ S::Air, 30 } })), "hop with a three sample touch (span 3)");
		CHECK(!StrafeMath::IsBunnyHopping(Build({ { S::Air, 8 },{ S::Ground, 6 },{ S::Air, 30 } })), "landing and standing for a while is not a hop");
		CHECK(!StrafeMath::IsBunnyHopping(Build({ { S::Air, 8 },{ S::Ground, 1 },{ S::Air, 4 } })), "stairs: the air run before the touch is too short");
		CHECK(!StrafeMath::IsBunnyHopping(Build({ { S::Ground, 20 } })), "grounded player");
		CHECK(!StrafeMath::IsBunnyHopping(Build({ { S::Ground, 9 },{ S::Air, 30 },{ S::Ground, 1 },{ S::Air, 20 } })), "currently standing for a while after hopping");
		CHECK(StrafeMath::IsBunnyHopping(Build({ { S::Ground, 1 },{ S::Air, 30 },{ S::Ground, 1 },{ S::Air, 25 } })), "just touched down, previous touch was short");
		CHECK(!StrafeMath::IsBunnyHopping(Build({ { S::Air, 8 },{ S::Other, 1 },{ S::Air, 30 } })), "swimming in between is not a touch");
		CHECK(!StrafeMath::IsBunnyHopping(Build({ { S::Air, 3 } })), "too little history");

		// choked: records 2 ticks apart, the touch record spans 2 ticks
		std::vector<StrafeMath::ModeSample> vChoke{ { S::Air, 0 },{ S::Air, 2 },{ S::Ground, 2 },{ S::Air, 2 },{ S::Air, 6 },{ S::Air, 6 },{ S::Air, 6 } };
		CHECK(StrafeMath::IsBunnyHopping(vChoke), "choked hop");
	}

	if (g_iFailures)
	{
		std::printf("%d check(s) FAILED\n", g_iFailures);
		return 1;
	}
	std::printf("all checks passed\n");
	return 0;
}
