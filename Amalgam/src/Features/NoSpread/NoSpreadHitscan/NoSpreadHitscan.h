#pragma once
#include "../../../SDK/SDK.h"

namespace DebugJitter
{
	inline double g_dLastRTT = 0.0;
	inline double g_dJitter = 0.0;
}

constexpr int SAMPLE_RECORDS = 8;
constexpr int MAX_BULLETS = 16;
constexpr size_t WINDOW_SIZE = 128;
constexpr size_t WINDOW_TRIM = 16;
constexpr size_t WINDOW_MINIMUM = SAMPLE_RECORDS * 2;
constexpr size_t MAX_CANDIDATES = 32;
constexpr double KERNEL_WIDTH = 3.4641016;
constexpr size_t ACK_RING = 64;
constexpr size_t ACK_RECENT = 8;
constexpr int SPREAD_SEEDS = 256;

// Packet tracking structures
struct sent_packet_t
{
	int m_sequence = -1;
	int m_command = 0;
	double m_time = 0.0;
	bool m_movement = false;
	bool m_acked = false;
};

struct perf_record_t
{
	double m_time = 0.0;
	int m_num_cmds = 0;
	int m_dropped = 0;
};

struct seed_candidate_t
{
	int m_seed = 0;
	float m_weight = 0.0f;
};

struct spread_table_t
{
	Vec2 m_offset[SPREAD_SEEDS + MAX_BULLETS] = {};
	bool m_filled = false;
};

struct acked_packet_t
{
	int m_command = 0;
	int m_tick = 0;
	double m_time = 0.0;
};

enum class seed_phase_t
{
	empty,
	acquiring,
	tracking,
	uncertain,
};

class CNoSpreadHitscan
{
public:
	void PrePredict();
	void CreateMove();
	void Clear();
	void Reset();
	void OnPacket(INetChannel* channel);
	void Request();

	float PreLastFire() const { return m_pre_last_fire; }
	size_t Candidates(int delay, seed_candidate_t* out) const;
	bool FixedSpread() const;
	float WeaponSpread(float base) const;

	static float AxisRoll(float xx, float yy, float xy, float target);
	static void FreeRolls(const Vec3& sent, float& low, float& high);
	static float NearestFreeRoll(float wanted, const Vec3& sent);
	static bool RollsFreely(const Vec3& sent);

	const spread_table_t& SpreadTable() const;

	int Seed() const { return m_iSeed; }
	int& Seed() { return m_iSeed; }

	bool Synced() const;
	bool UsesClockSeed() const;
	bool ShouldSync() const;   // <-- was missing

	void Paint() const;

	// Compatibility methods for existing Jamalgam interface
	bool ShouldRun(CTFWeaponBase* pWeapon = nullptr);
	int GetSeedLegacy(CUserCmd* pCmd);
	float CalcMantissaStep(float flV);
	std::string GetFormat(int iServerTime);
	void AskForPlayerPerf();
	bool ParsePlayerPerf(const std::string& sMsg);
	void Run(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd);
	void Draw(CTFPlayer* pLocal);

	// Existing variables for compatibility
	float Spread = 0.f;
	float m_flMantissaStep = 0.f;
	bool m_bWaitingForPlayerPerf = false;
	int m_bSynced = 0;
	double m_dRequestTime = 0.0;
	float m_flServerTime = 0.f;
	double m_dTimeDelta = 0.0;
	double m_dLastPerfTime = 0.0;
	std::deque<double> m_vTimeDeltas = {};
	std::deque<double> m_vRTTs = {};
	double m_dMinRTT = 0.0;
	double m_dRTTSigma = 0.0;
	bool m_bHasEstimate = false;

private:
	void UpdateAcks(INetChannel* channel);
	void Sample(const perf_record_t* records, int count);
	int Pair(const perf_record_t* records, int count, int newest, double* raws) const;
	void PushOffset(double offset);
	void Estimate();
	bool ShouldRun() const;
	double TickSeconds(int tick) const;
	double StampFor(int tick) const;
	const acked_packet_t* Acked(int command) const;
	void Remember(int command, int tick, double time);
	size_t ArrivalVotes(int delay, int* ticks, float* votes) const;
	void Apply(float spread, int bullets, float first_variance, const seed_candidate_t* candidates,
		size_t count);
	float PatternRoll(float (*offsets_x)[MAX_BULLETS], float (*offsets_y)[MAX_BULLETS],
		const seed_candidate_t* candidates, size_t count, int bullets) const;

	double m_window[WINDOW_SIZE] = {};
	size_t m_window_count = 0;
	size_t m_window_next = 0;
	double m_offset = 0.0;
	double m_sigma = 0.0;
	double m_grid = 0.0;
	double m_request_time = 0.0;
	double m_newest_sample = 0.0;
	double m_sample_time = 0.0;
	float m_step = 0.0f;
	perf_record_t m_responses[SAMPLE_RECORDS] = {};
	int m_response_count = 0;
	bool m_response_pending = false;
	double m_moved[SAMPLE_RECORDS] = {};
	int m_moved_count = 0;
	float m_pre_last_fire = 0.0f;
	int m_rejected = 0;
	int m_request_command = 0;
	acked_packet_t m_acks[ACK_RING] = {};
	size_t m_ack_count = 0;
	size_t m_ack_next = 0;
	int m_ack_command = -1;
	int m_last_ack = -1;
	int m_last_tick = -1;
	int m_tick_base = -1;
	bool m_pending = false;
	seed_phase_t m_phase = seed_phase_t::empty;
	int m_iSeed = 0;
	float m_confidence = 0.0f;   // <-- was missing
};

// Packet history (public for hook access)
inline sent_packet_t g_nospread_sent_packets[256] = {};
inline size_t g_nospread_sent_next = 0;
inline int g_nospread_last_sequence = -1;
inline int g_nospread_last_command = 0;

ADD_FEATURE(CNoSpreadHitscan, NoSpreadHitscan);