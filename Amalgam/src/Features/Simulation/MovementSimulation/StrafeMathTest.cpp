// Standalone checks for StrafeMath.h. Build: g++ -std=c++20 -O1 -Wall -Wextra StrafeMathTest.cpp -o StrafeMathTest
// (MSVC: cl /std:c++20 /EHsc /W4 StrafeMathTest.cpp)
//
// The air strafe checks use a model of Source's CGameMovement::AirAccelerate that is written from memory of the Source SDK.
// They prove that GetAirStrafeLead is consistent with that model, not that your build uses the same constants.

#include "StrafeMath.h"

#include <cstdio>
#include <cstdlib>
#include <random>

static int g_iFailures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { g_iFailures++; std::printf("FAIL line %d: %s | ", __LINE__, #cond); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

// ---- model of Source air movement (heading only, flat ground) ----------------------------------------------------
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
	return std::remainder(Heading(v) - flRate * iTicks, 360.);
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

	// ---- FitHeadingRate ---------------------------------------------------------------------------------------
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
			v.push_back({ float(i), flHeading, StrafeMath::GetSampleWeight(float(i), 1.f, 16.f) });
			flHeading -= flRateAtSample;
		}
		float flWeighted = 0.f, flFlat = 0.f;
		CHECK(StrafeMath::FitHeadingRate(v, flWeighted), "weighted fit failed");
		for (auto& s : v) s.m_flWeight = 1.f;
		CHECK(StrafeMath::FitHeadingRate(v, flFlat), "flat fit failed");
		CHECK(flWeighted > flFlat, "recency weighting did not lean to the newest rate: %f vs %f", flWeighted, flFlat);
		CHECK(StrafeMath::GetSampleWeight(20.f, 1.f) == 1.f, "recency weighting must be off by default");
		std::printf("accelerating turn (now 4.0): recency weighted %.3f, flat %.3f\n", flWeighted, flFlat);
	}
	{
		std::vector<StrafeMath::HeadingSample> one{ { 0.f, 0.f, 1.f } };
		float flRate = 1.f;
		CHECK(!StrafeMath::FitHeadingRate(one, flRate) && flRate == 0.f, "single sample must fail");
		std::vector<StrafeMath::HeadingSample> same{ { 3.f, 0.f, 1.f },{ 3.f, 5.f, 1.f } };
		CHECK(!StrafeMath::FitHeadingRate(same, flRate), "zero time span must fail");
	}

	// ---- estimator variance: flat weights vs the two end samples -----------------------------------------------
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

	// ---- GetAirStrafeLead against the air model ------------------------------------------------------------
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

	// ---- full air model: circle strafes beyond atan(30 / speed) ------------------------------------------------
	{
		StrafeMath::AirParams p;	// matches AirModel: accelerate 10, max speed 300, cap 30
		for (double flSpeed : { 350., 600., 800. })
		{
			const double flMax = StrafeMath::GetAirMaxTurnFull(float(flSpeed), p);
			const double flOldMax = StrafeMath::GetAirMaxTurn(float(flSpeed));
			std::printf("air speed %.0f: max turn full model %.2f, old cap only %.2f\n", flSpeed, flMax, flOldMax);
			CHECK(flMax > flOldMax * 1.2, "the full model must allow faster turns than the cap alone");
			for (double flFrac : { 0.3, 0.7, 0.95 })
			{
				const double flRate = flMax * flFrac;
				const double flAngle = StrafeMath::GetAirWishAngle(float(flSpeed), float(flRate), p);
				// the simulation: view rotated by the rate before the tick, wish = view + 90
				const double flStart = flAngle - 90. - flRate;
				const double flErrNew = HeadingError(flSpeed, flRate, flStart, 30);
				const double flErrOld = HeadingError(flSpeed, flRate, -StrafeMath::GetAirStrafeStartLag(float(flSpeed), float(flRate)), 30);
				std::printf("  rate %.2f: wish angle %.1f, heading error after 30 ticks %.2f deg (old start %.2f deg)\n", flRate, flAngle, flErrNew, flErrOld);
				CHECK(std::fabs(flErrNew) < 2.0, "air start off by %f at speed %f rate %f", flErrNew, flSpeed, flRate);
			}
		}
	}

	// ---- GetGroundStrafeLead against a multi tick ground model ------------------------------------------------
	{
		// the simulation rotates the view by the rate before each tick, forward input only, input magnitude = observed speed
		auto GroundHeadingError = [](double flSpeed, double flRate, double flStartView, int iTicks, double* pEndSpeed)
			{
				StrafeMath::GroundParams p;
				double vx = flSpeed, vy = 0., flView = flStartView;
				for (int i = 0; i < iTicks; i++)
				{
					flView += flRate;
					const double flHeading = std::atan2(vy, vx) * StrafeMath::kRadToDeg;
					const double flSpd = std::hypot(vx, vy);
					float flNewSpeed = 0.f;
					const double flTurn = StrafeMath::GroundTickTurn(float(flSpd), float(flSpeed), float(flView - flHeading), p, &flNewSpeed);
					const double flNew = (flHeading + flTurn) * StrafeMath::kDegToRad;
					vx = flNewSpeed * std::cos(flNew), vy = flNewSpeed * std::sin(flNew);
				}
				if (pEndSpeed) *pEndSpeed = std::hypot(vx, vy);
				return std::atan2(vy, vx) * StrafeMath::kRadToDeg - flRate * iTicks;
			};

		StrafeMath::GroundParams p;
		CHECK(std::fabs(StrafeMath::GroundTickTurn(300.f, 300.f, 0.f, p)) < 1e-4f, "no lead, no turn");
		CHECK(StrafeMath::GetGroundStrafeLead(300.f, 300.f, 0.f, p) == 0.f, "no turn, no lead");
		CHECK(StrafeMath::GetGroundStrafeLead(450.f, 450.f, 1.5f, p) == StrafeMath::GetGroundStrafeLead(300.f, 300.f, 1.5f, p), "over max speed uses the max speed lead");
		for (double flSpeed : { 180., 240., 300. })
		{
			for (double flRate : { 0.5, 1.5, 3.0 })
			{
				const double flLead = StrafeMath::GetGroundStrafeLead(float(flSpeed), float(flSpeed), float(flRate), p);
				double flSpeedNaive = 0., flSpeedLead = 0.;
				const double flErrNaive = GroundHeadingError(flSpeed, flRate, 0., 30, &flSpeedNaive);
				const double flErrLead = GroundHeadingError(flSpeed, flRate, flLead - flRate, 30, &flSpeedLead);
				std::printf("ground speed %.0f rate %.1f: lead %.2f, heading error after 30 ticks naive %.2f deg, with lead %.2f deg (end speed %.0f / %.0f)\n",
					flSpeed, flRate, flLead, flErrNaive, flErrLead, flSpeedNaive, flSpeedLead);
				CHECK(flLead > 0. && flLead <= StrafeMath::GROUND_LEAD_MAX, "lead %f", flLead);
				CHECK(std::fabs(flErrLead) < std::fabs(flErrNaive) * 0.5 + 0.5, "lead did not help: %f vs %f", flErrLead, flErrNaive);
				CHECK(flErrNaive < 0., "naive start must under-turn: %f", flErrNaive);
			}
		}
		CHECK(StrafeMath::GetGroundStrafeLead(300.f, 300.f, 1.f, p) < StrafeMath::GetGroundStrafeLead(300.f, 300.f, 2.f, p), "lead grows with the rate");
		CHECK(StrafeMath::GetAirMaxTurn(340.f) > 4.9f && StrafeMath::GetAirMaxTurn(340.f) < 5.1f, "air max turn %f", StrafeMath::GetAirMaxTurn(340.f));
	}

	// ---- AnalyzePhases ---------------------------------------------------------------------------------------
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

	// ---- AnalyzeHeadingPhases ----------------------------------------------------------------------------------
	{
		// newest first per sample turns -> unwrapped heading track
		auto Track = [](const std::vector<std::pair<float, int>>& vYaws)
			{
				std::vector<StrafeMath::HeadingSample> v{ { 0.f, 0.f, 1.f } };
				float flHeading = 0.f, flTicks = 0.f;
				for (auto& [flYaw, iTicks] : vYaws)
				{
					flHeading -= flYaw, flTicks += float(iTicks);
					v.push_back({ flTicks, flHeading, 1.f });
				}
				return v;
			};
		auto Rates = [](std::initializer_list<std::pair<int, float>> phases)
			{
				std::vector<std::pair<float, int>> v;
				for (auto& [iTicks, flRate] : phases)
					for (int i = 0; i < iTicks; i++)
						v.push_back({ flRate, 1 });
				return v;
			};

		// clean A/D air strafe: 3 ticks into a left phase, then 8 tick phases
		auto tClean = StrafeMath::AnalyzeHeadingPhases(Track(Rates({ { 3, 3.f },{ 8, -3.f },{ 8, 3.f },{ 8, -3.f },{ 5, 3.f } })), StrafeMath::PHASE_HYSTERESIS, 33.f);
		std::printf("heading phases clean: changes %d half %d rate %.2f current %d\n", tClean.m_iChanges, tClean.m_iHalfPeriod, tClean.m_flRate, tClean.m_iCurrentTicks);
		CHECK(tClean.m_iChanges == 4 && tClean.m_iHalfPeriod == 8 && tClean.m_flRate > 2.5f && tClean.m_flRate < 3.5f && tClean.m_iCurrentTicks == 3, "clean strafe");

		// the same strafe with per sample jitter of +-4 degrees that flicks straight back
		auto vNoisy = Rates({ { 3, 3.f },{ 8, -3.f },{ 8, 3.f },{ 8, -3.f },{ 5, 3.f } });
		for (size_t i = 0; i < vNoisy.size(); i++)
			vNoisy[i].first += (i % 2 ? 4.f : -4.f);
		auto tNoisy = StrafeMath::AnalyzeHeadingPhases(Track(vNoisy), StrafeMath::PHASE_HYSTERESIS, 33.f);
		std::printf("heading phases noisy: changes %d half %d rate %.2f\n", tNoisy.m_iChanges, tNoisy.m_iHalfPeriod, tNoisy.m_flRate);
		CHECK(tNoisy.m_iChanges == 3 && std::abs(tNoisy.m_iHalfPeriod - 8) <= 1 && std::fabs(tNoisy.m_flRate) < 4.f, "noisy strafe");

		// fixture: airborne target from the console log, per update turns newest first with their tick counts. The old phase
		// analysis found 17-19 direction changes in it and predicted a 3.8-4.6 degree per tick strafe; it is jitter on a slow turn.
		const std::vector<std::pair<float, int>> vLog = { { 8.511772f, 1 },{ -5.1944275f, 1 },{ 5.1944275f, 1 },{ 8.198069f, 1 },{ 5.3118954f, 1 },{ -6.651232f, 1 },
			{ 6.651232f, 1 },{ -2.96867f, 1 },{ 5.2265472f, 2 },{ 3.999897f, 2 },{ -6.776455f, 1 },{ 9.901569f, 1 },{ -3.1251144f, 2 },{ 6.4005203f, 1 },{ -6.69199f, 1 },
			{ 6.69199f, 1 },{ -6.69199f, 1 },{ 5.524681f, 1 },{ 3.99197f, 1 },{ 2.8725586f, 2 },{ -5.743061f, 1 },{ 2.9048462f, 1 },{ 3.027935f, 2 },{ -2.9921684f, 1 },
			{ -4.1574135f, 2 },{ 8.458401f, 1 } };
		auto tLog = StrafeMath::AnalyzeHeadingPhases(Track(vLog), StrafeMath::PHASE_HYSTERESIS, 33.f);
		std::printf("log jitter fixture: changes %d half %d rate %.2f\n", tLog.m_iChanges, tLog.m_iHalfPeriod, tLog.m_flRate);
		CHECK(tLog.m_iChanges <= 1 && tLog.m_iHalfPeriod == 0, "log jitter must not be an alternating strafe: %d changes", tLog.m_iChanges);
		float flLogFit = 0.f;
		StrafeMath::FitHeadingRate(Track(vLog), flLogFit);
		std::printf("log jitter fixture: fitted turn %.2f deg/tick\n", flLogFit);

		// pure jitter around a straight line
		std::vector<std::pair<float, int>> vJitter;
		for (int i = 0; i < 30; i++) vJitter.push_back({ i % 2 ? 6.7f : -6.7f, 1 });
		auto tJitter = StrafeMath::AnalyzeHeadingPhases(Track(vJitter), StrafeMath::PHASE_HYSTERESIS, 33.f);
		CHECK(tJitter.m_iChanges == 0 && tJitter.m_flRate == 0.f, "jitter changes %d rate %f", tJitter.m_iChanges, tJitter.m_flRate);
	}

	// ---- BuildHeadingTrack -------------------------------------------------------------------------------------
	{
		// a 300 u/s player on a steady 2 deg/tick turn, updates 1 or 2 ticks apart, origins quantized to 1/8 unit plus a
		// random half unit error (a stand-in for whatever makes the per update velocity jitter in the logs)
		std::mt19937 g2(7);
		std::uniform_real_distribution<float> err(-0.5f, 0.5f);
		const float flRate = 2.f, flStep = 300.f * 0.015f;
		std::vector<StrafeMath::PositionSample> vOldestFirst;
		std::vector<float> vTrueHeading; std::vector<int> vTicks;
		float x = 0.f, y = 0.f, h = 0.f; int iTick = 0;
		for (int u = 0; u < 30; u++)
		{
			const int iTicks = u % 3 == 2 ? 2 : 1;
			for (int t = 0; t < iTicks; t++)
			{
				x += flStep * std::cos((h + flRate * 0.5f) * StrafeMath::kDegToRad), y += flStep * std::sin((h + flRate * 0.5f) * StrafeMath::kDegToRad);
				h += flRate, iTick++;
			}
			vOldestFirst.push_back({ std::round((x + err(g2)) * 8.f) / 8.f, std::round((y + err(g2)) * 8.f) / 8.f, iTicks });
			vTrueHeading.push_back(h);
		}
		// newest first, m_iTicksFromNewer of each sample = ticks to the next newer one
		std::vector<StrafeMath::PositionSample> v(vOldestFirst.rbegin(), vOldestFirst.rend());
		const std::vector<StrafeMath::PositionSample> vSpans = v;
		for (size_t i = 0; i + 1 < v.size(); i++) v[i + 1].m_iTicksFromNewer = vSpans[i].m_iTicksFromNewer;
		v[0].m_iTicksFromNewer = 0;
		auto vTrack = StrafeMath::BuildHeadingTrack(v);
		CHECK(vTrack.size() > 20, "track %zu", vTrack.size());

		// per update chord headings, the old measurement
		double dWorstChord = 0., dWorstTrack = 0.;
		std::vector<StrafeMath::HeadingSample> vFit;
		for (size_t i = 0; i < vTrack.size(); i++)
		{
			const float flTrue = vTrueHeading.back() - flRate * vTrack[i].m_flTicksAgo;
			dWorstTrack = std::max(dWorstTrack, std::fabs(double(std::remainder(vTrack[i].m_flHeading - flTrue, 360.f))));
			vFit.push_back({ vTrack[i].m_flTicksAgo, vTrack[i].m_flHeading - vTrack[0].m_flHeading, 1.f });
		}
		for (size_t i = 0; i + 1 < v.size(); i++)
		{
			const int iSpan = v[i + 1].m_iTicksFromNewer;
			const float flChord = std::atan2(v[i].m_flY - v[i + 1].m_flY, v[i].m_flX - v[i + 1].m_flX) * StrafeMath::kRadToDeg;
			const float flMid = vTrueHeading[vTrueHeading.size() - 1 - i] - flRate * 0.5f * float(iSpan);
			dWorstChord = std::max(dWorstChord, std::fabs(double(std::remainder(flChord - flMid, 360.f))));
		}
		float flFit = 0.f;
		StrafeMath::FitHeadingRate(vFit, flFit);
		std::printf("heading track: worst error per update chord %.2f deg, baseline track %.2f deg, fitted rate %.3f (true %.1f)\n", dWorstChord, dWorstTrack, flFit, flRate);
		CHECK(dWorstTrack < dWorstChord * 0.6, "track not steadier than the chord");
		CHECK(std::fabs(flFit - flRate) < 0.15f, "track rate %f", flFit);
	}

	// ---- IsCoasting ------------------------------------------------------------------------------------------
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

	// ---- IsBunnyHopping --------------------------------------------------------------------------------------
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


	// ---- EstimateTurn ----------------------------------------------------------------------------------------
	{
		// newest first direction changes per tick, as printed by GetYawDifference, converted into the heading series the fit works on
		auto FromYaws = [](const std::vector<float>& vYaws)
			{
				std::vector<StrafeMath::HeadingSample> v;
				float flHeading = 0.f;
				v.push_back({ 0.f, 0.f, 1.f });
				for (size_t i = 0; i < vYaws.size(); i++)
				{
					flHeading -= vYaws[i];
					v.push_back({ float(i + 1), flHeading, 1.f });
				}
				return v;
			};

		// fixture: the ground target from the console log whose window average was 4.46 degrees per tick while the newest samples were 1.8
		const std::vector<float> vFading = { 1.7899055f, 1.8325225f, 2.5574348f, 4.3765855f, 3.8506393f, 3.9420273f, 5.901398f, 4.228256f, 10.2046175f, 5.14481f,
			8.91178f, 8.574282f, 9.519412f, 8.789104f, 5.673059f, 2.4601853f, 5.8207397f, 2.243201f, 7.8533325f, 4.0856323f, 1.7744505f };
		auto vHeading = FromYaws(vFading);
		float flWindow = 0.f;
		CHECK(StrafeMath::FitHeadingRate(vHeading, flWindow), "fit failed");
		auto tFading = StrafeMath::EstimateTurn(vHeading, 0.36f, 12, 40, 8);
		const float flOldTotal = flWindow * 59.f;						// what the simulation used to turn over the 59 ticks of that prediction
		const float flNewTotal = tFading.m_flRate * float(tFading.m_iTicks);
		std::printf("fading turn fixture: window rate %.2f, new rate %.2f for %d ticks, turned over 59 ticks: old %.0f deg, new %.0f deg\n", flWindow, tFading.m_flRate, tFading.m_iTicks, flOldTotal, flNewTotal);
		CHECK(tFading.m_iTicks > 0 && tFading.m_flRate > 0.f && tFading.m_flRate < flWindow, "fading turn must give a smaller finite turn");
		CHECK(flNewTotal < 0.5f * flOldTotal, "fading turn must predict far less total turning (%f vs %f)", flNewTotal, flOldTotal);

		// exponential fade with a known time constant, newest rate first
		for (float flTau : { 4.f, 8.f, 14.f })
		{
			// rate k ticks ago = rate now * exp(k / tau): the oldest samples are the strongest turn
			std::vector<float> vNewestFirst;
			const float flNow = 1.6f;
			for (int k = 0; k < 24; k++)
				vNewestFirst.push_back(flNow * std::exp(float(k) / flTau));
			auto tEst = StrafeMath::EstimateTurn(FromYaws(vNewestFirst), 0.36f, 12, 40, 8);
			// true remaining turn of the exponential from now on = rate_now * tau
			const float flTruth = flNow * flTau;
			const float flGot = tEst.m_flRate * float(tEst.m_iTicks);
			std::printf("fade tau %.0f: remaining turn true %.1f deg, estimated %.1f deg (%.2f/tick for %d ticks)\n", flTau, flTruth, flGot, tEst.m_flRate, tEst.m_iTicks);
			CHECK(tEst.m_iTicks > 0 && std::fabs(flGot - flTruth) < 0.6f * flTruth + 3.f, "fade remaining turn off: %f vs %f", flGot, flTruth);
		}

		// steady turn: rate similar, runs for as long as it has been observed
		std::vector<float> vSteady(23, -3.6f);
		auto tSteady = StrafeMath::EstimateTurn(FromYaws(vSteady), 0.36f, 12, 40, 8);
		CHECK(tSteady.m_iTicks == 23 && std::fabs(tSteady.m_flRate + 3.6f) < 1e-3f, "steady turn %f for %d ticks", tSteady.m_flRate, tSteady.m_iTicks);

		// turn finished: strong turn long ago, nothing now
		std::vector<float> vOver = { 0.f, 0.f, 0.1f, 0.f, 0.f, 0.1f, 3.f, 5.f, 6.f, 6.f, 5.f, 4.f, 4.f, 3.f, 3.f, 2.f };
		auto tOver = StrafeMath::EstimateTurn(FromYaws(vOver), 0.36f, 12, 40, 8);
		CHECK(tOver.m_iTicks == 0 && tOver.m_flRate == 0.f, "finished turn must give no turn, got %f for %d", tOver.m_flRate, tOver.m_iTicks);

		// direction flipped recently
		std::vector<float> vFlip = { -3.f, -3.f, -3.f, -3.f, -3.f, 3.f, 3.f, 3.f, 3.f, 3.f, 3.f, 3.f, 3.f, 3.f, 3.f, 3.f };
		auto tFlip = StrafeMath::EstimateTurn(FromYaws(vFlip), 0.36f, 12, 40, 8);
		CHECK(tFlip.m_flRate < 0.f && tFlip.m_iTicks == 8, "flip must follow the new direction for the reversal ticks, got %f for %d", tFlip.m_flRate, tFlip.m_iTicks);

		// fixture: circle strafer from the console log that eased off to ~0.9 deg/tick and is turning 3.6 again now. The window
		// rate (-1.39) was used for 64 ticks; the newest rate has to win. Smoothed per tick turns, newest first.
		{
			const std::vector<float> vTightening = { -3.6955338f, -3.5915604f, -3.405103f, -2.7494354f, -1.9083074f, -1.1650568f, -0.86749774f, -0.95953625f,
				-0.8438492f, -0.9826584f, -0.8639552f, -1.0094452f, -0.8622284f, -0.9222285f, -0.94595844f, -0.8879649f, -0.85379535f, -0.83573407f, -1.0066223f,
				-0.96138257f, -0.88065594f, -0.8356883f, -0.8767955f, -1.2963613f, -1.8434473f, -2.7680206f, -3.2299397f, -3.5973384f, -3.625018f, -3.6759236f,
				-3.5357869f, -3.4651234f };
			auto tTight = StrafeMath::EstimateTurn(FromYaws(vTightening), 0.36f, 66, 66, 8, 360.f);
			std::printf("tightening turn fixture: rate %.2f for %d ticks\n", tTight.m_flRate, tTight.m_iTicks);
			CHECK(tTight.m_flRate < -2.8f && tTight.m_iTicks > 0, "tightening turn must use the newest rate, got %f", tTight.m_flRate);
		}

		// never more than the total turn limit
		std::vector<float> vFast(30, 12.f);
		auto tFast = StrafeMath::EstimateTurn(FromYaws(vFast), 0.36f, 12, 40, 8);
		CHECK(std::fabs(tFast.m_flRate) * float(tFast.m_iTicks) <= StrafeMath::TURN_MAX_TOTAL + 1e-3f, "total turn limit: %f", std::fabs(tFast.m_flRate) * float(tFast.m_iTicks));

		// too little history for a trend
		std::vector<float> vShort(4, 2.f);
		auto tShort = StrafeMath::EstimateTurn(FromYaws(vShort), 0.36f, 12, 40, 8);
		CHECK(tShort.m_iTicks == 12, "short history is held for the minimum ticks, got %d", tShort.m_iTicks);
	}

	// ---- RobustPeakSpeed --------------------------------------------------------------------------------------
	{
		CHECK(StrafeMath::RobustPeakSpeed({}) == 0.f, "empty");
		CHECK(StrafeMath::RobustPeakSpeed({ 300.f }) == 300.f, "single");
		CHECK(StrafeMath::RobustPeakSpeed({ 250.f, 900.f, 240.f, 245.f }) == 250.f, "one spike must not raise the limit");
		CHECK(StrafeMath::RobustPeakSpeed({ 820.f, 760.f, 300.f, 240.f }) == 760.f, "a blasted player keeps its speed");
	}

	if (g_iFailures)
	{
		std::printf("%d check(s) FAILED\n", g_iFailures);
		return 1;
	}
	std::printf("all checks passed\n");
	return 0;
}
