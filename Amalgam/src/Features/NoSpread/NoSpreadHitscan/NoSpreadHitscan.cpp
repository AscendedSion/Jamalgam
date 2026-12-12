#include "NoSpreadHitscan.h"

#include "../../Ticks/Ticks.h"
#include "../../AntiCheatCompatibility/AntiCheatCompatibility.h"
#include "../../Debug/Debug.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <limits>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>

namespace
{
	constexpr float PI = 3.14159265358979323846f;
	constexpr float epsilon = 0.0001f;

	// Float32 ULP calculation
	float Float32ULP(float value)
	{
		if (!(value > 0.0f))
			return 0.0f;

		union
		{
			float f;
			unsigned int u;
		} bits{ value };

		bits.u = (bits.u & 0x7F800000u) - (23u << 23);
		return bits.f;
	}

	// Helper for roll calculation
	float NearestRoll(float wanted, float low, float high)
	{
		if (wanted >= low && wanted <= high)
			return wanted;

		const float down = wanted > high ? wanted - high : wanted + 180.0f - high;
		const float up = wanted < low ? low - wanted : low + 180.0f - wanted;
		return down <= up ? high : low;
	}

	bool LaunchAngles(const Vec3& vForward, float flScale, float flX, float flY, Vec3& vAngles)
	{
		Vec3 vRight, vUp;
		Math::AngleVectors(vForward, &vRight, &vUp);

		Vec3 vDir = (vForward + vRight * flX + vUp * flY) * flScale;
		if (!vDir.Normalize())
			return false;

		vAngles = Math::VectorAngles(vDir);
		return true;
	}

	bool LaunchRolled(const Vec3& forward, float x, float y, float roll, const Vec3& punch, Vec3& sent)
	{
		const float c = cosf(Math::Deg2Rad(roll));
		const float s = sinf(Math::Deg2Rad(roll));
		if (!LaunchAngles(forward, 1.0f, x * c + y * s, y * c - x * s, sent))
			return false;

		sent -= punch;
		sent.z = roll - punch.z;
		return true;
	}

	static spread_table_t s_spread = {};
}

void CNoSpreadHitscan::Clear()
{
	m_window_count = 0;
	m_window_next = 0;
	m_offset = 0.0;
	m_sigma = 0.0;
	m_grid = 0.0;
	m_request_time = 0.0;
	m_newest_sample = 0.0;
	m_response_pending = false;
	m_moved_count = 0;
	m_rejected = 0;
	m_sample_time = 0.0;
	m_step = 0.0f;
	m_request_command = 0;
	m_ack_count = 0;
	m_ack_next = 0;
	m_ack_command = -1;
	m_last_ack = -1;
	m_last_tick = -1;
	m_tick_base = -1;
	m_pending = false;
	m_phase = seed_phase_t::empty;
	m_iSeed = 0;
}

void CNoSpreadHitscan::Reset()
{
	Clear();

	// Reset old variables for compatibility
	m_bWaitingForPlayerPerf = false;
	m_flServerTime = 0.f;
	m_vTimeDeltas.clear();
	m_vRTTs.clear();
	m_dTimeDelta = 0.0;
	m_dLastPerfTime = 0.0;
	m_dMinRTT = 0.0;
	m_dRTTSigma = 0.0;
	m_bHasEstimate = false;
	m_iSeed = 0;
	m_flMantissaStep = 0.f;
	m_bSynced = false;

	// Reset global packet history
	for (sent_packet_t& packet : g_nospread_sent_packets)
		packet = sent_packet_t{};
	g_nospread_sent_next = 0;
	g_nospread_last_sequence = -1;
	g_nospread_last_command = 0;
}

void CNoSpreadHitscan::PrePredict()
{
	if (!Vars::Aimbot::General::NoSpread.Value && m_phase != seed_phase_t::empty)
		Clear();

	m_pre_last_fire = G::Attacking == 1 && G::PrimaryWeaponType == EWeaponType::HITSCAN ?
		(I::GlobalVars->curtime - 0.1f) : 0.0f;
}

void CNoSpreadHitscan::Request()
{
	if (!I::ClientState->m_NetChannel || !ShouldRun() || !UsesClockSeed())
		return;

	const double now = SDK::PlatFloatTime();

	// A lost response must not stall sampling forever
	if (m_bWaitingForPlayerPerf && now - m_dRequestTime < 2.0)
		return;

	// Dynamic cadence based on sync state
	const double base = Synced() && m_rejected == 0 ? 0.79 : 0.37;
	const double period = base + static_cast<double>(I::ClientState->lastoutgoingcommand % 16) * 0.011;
	if (now - m_request_time < period)
		return;

	// Ask for only our own newest records so the reply fits in one TextMsg (the server splits
	// replies at ~200 chars and prints newest first). The server runs this reliable string
	// command before it reads the clc_Move in the same datagram, so the newest record it returns
	// belongs to the last packet already sent: lastoutgoingcommand.
	I::ClientState->SendStringCmd(std::format("playerperf {} {}", I::EngineClient->GetLocalPlayer(), SAMPLE_RECORDS).c_str());
	m_bWaitingForPlayerPerf = true;
	m_dRequestTime = m_request_time = now;
	m_pending = true;
	m_request_command = I::ClientState->lastoutgoingcommand;
}

void CNoSpreadHitscan::OnPacket(INetChannel* channel)
{
	if (!Vars::Aimbot::General::NoSpread.Value)
	{
		if (m_last_ack >= 0 || m_pending)
			Clear();
		return;
	}

	UpdateAcks(channel);

	if (m_response_pending)
	{
		m_response_pending = false;
		Sample(m_responses, m_response_count);
	}
}

void CNoSpreadHitscan::UpdateAcks(INetChannel* channel)
{
	const int tick = I::ClientState->m_ClockDriftMgr.m_nServerTick;

	int outSeq, inSeq, outSeqAck;
	channel->GetSequenceData(outSeq, inSeq, outSeqAck);
	int ack = outSeqAck;

	if (tick < m_last_tick || ack < m_last_ack)
		Clear();

	if (m_last_ack < 0)
	{
		m_last_ack = ack;
		m_last_tick = tick;
		return;
	}

	if (ack <= m_last_ack)
		return;

	// Find the newest sent packet the server has acknowledged. Packets past the ack have not been
	// processed yet, and pairing them with this tick would corrupt the offset samples.
	const sent_packet_t* newest = nullptr;
	for (const sent_packet_t& packet : g_nospread_sent_packets)
	{
		if (packet.m_sequence >= 0 && packet.m_sequence <= ack && packet.m_movement && packet.m_command > m_ack_command && packet.m_time > 0.0)
		{
			if (!newest || packet.m_command > newest->m_command)
				newest = &packet;
		}
	}

	m_last_ack = ack;
	m_last_tick = tick;

	if (!newest || newest->m_command <= m_ack_command || newest->m_time <= 0.0)
		return;

	if (m_tick_base < 0)
		m_tick_base = tick;

	Remember(newest->m_command, tick, newest->m_time);
	m_ack_command = newest->m_command;
}

void CNoSpreadHitscan::Remember(int command, int tick, double time)
{
	m_acks[m_ack_next] = { command, tick, time };
	m_ack_next = (m_ack_next + 1) % ACK_RING;

	if (m_ack_count < ACK_RING)
		++m_ack_count;
}

const acked_packet_t* CNoSpreadHitscan::Acked(int command) const
{
	for (size_t index = 0; index < m_ack_count; ++index)
	{
		if (m_acks[index].m_command == command)
			return &m_acks[index];
	}
	return nullptr;
}

void CNoSpreadHitscan::Sample(const perf_record_t* records, int count)
{
	m_newest_sample = records[0].m_time;
	m_step = Float32ULP(static_cast<float>(records[0].m_time * 1000.0));
	m_pending = false;
	m_grid = static_cast<double>(Float32ULP(static_cast<float>(records[0].m_time)));

	double raws[SAMPLE_RECORDS] = {};
	const int paired = Pair(records, count, m_request_command, raws);

	if (!paired)
		return;

	// Sort samples
	double sorted[SAMPLE_RECORDS] = {};
	for (int index = 0; index < paired; ++index)
	{
		int slot = index;
		while (slot > 0 && sorted[slot - 1] > raws[index])
		{
			sorted[slot] = sorted[slot - 1];
			--slot;
		}
		sorted[slot] = raws[index];
	}

	const bool estimated = m_phase == seed_phase_t::tracking || m_phase == seed_phase_t::uncertain;
	const double bound = (m_grid + static_cast<double>(TICK_INTERVAL)) * 0.5;
	const double median = sorted[paired / 2];
	const double reference = estimated ? m_offset : median;

	bool moved = estimated && median - sorted[0] <= bound && sorted[paired - 1] - median <= bound &&
		(sorted[0] > m_offset || sorted[paired - 1] < m_offset);

	// Check for offset step
	for (int slip = 1; moved && slip <= m_ack_command - m_request_command; ++slip)
	{
		double repaired[SAMPLE_RECORDS] = {};
		const int repaired_count = Pair(records, count, m_request_command + slip, repaired);

		double low = repaired[0];
		double high = repaired[0];
		for (int index = 1; index < repaired_count; ++index)
		{
			low = std::min(low, repaired[index]);
			high = std::max(high, repaired[index]);
		}

		if (repaired_count && low <= m_offset && high >= m_offset)
		{
			moved = false;
			break;
		}
	}

	const double before = m_moved[m_moved_count / 2];
	const bool confirmed = moved && m_moved_count && (before - m_offset) * (median - m_offset) > 0.0 &&
		before - median <= bound && median - before <= bound;

	if (confirmed)
	{
		m_window_count = 0;
		m_window_next = 0;

		for (int index = 0; index < m_moved_count; ++index)
			PushOffset(m_moved[index]);

		for (int index = 0; index < paired; ++index)
			PushOffset(sorted[index]);

		m_moved_count = 0;
		m_rejected = 0;
		m_sample_time = SDK::PlatFloatTime();
		Estimate();
		return;
	}

	m_moved_count = moved ? paired : 0;
	for (int index = 0; index < m_moved_count; ++index)
		m_moved[index] = sorted[index];

	int admitted = 0;
	for (int index = 0; index < paired; ++index)
	{
		if (raws[index] - reference > bound || raws[index] - reference < -bound)
			continue;

		PushOffset(raws[index]);
		++admitted;
	}

	if (!admitted)
	{
		if (estimated && ++m_rejected >= 6)
		{
			m_window_count = 0;
			m_window_next = 0;
			m_rejected = 0;
			m_phase = seed_phase_t::acquiring;
		}
		return;
	}

	m_rejected = 0;
	m_sample_time = SDK::PlatFloatTime();
	Estimate();
}

int CNoSpreadHitscan::Pair(const perf_record_t* records, int count, int newest, double* raws) const
{
	int paired = 0;
	int command = newest;

	for (int index = 0; index < count && records[index].m_num_cmds >= 1; ++index)
	{
		if (const acked_packet_t* entry = Acked(command))
			raws[paired++] = records[index].m_time - TickSeconds(entry->m_tick);

		command -= records[index].m_num_cmds;
	}

	return paired;
}

void CNoSpreadHitscan::PushOffset(double offset)
{
	m_window[m_window_next] = offset;
	m_window_next = (m_window_next + 1) % WINDOW_SIZE;

	if (m_window_count < WINDOW_SIZE)
		++m_window_count;
}

void CNoSpreadHitscan::Estimate()
{
	m_phase = seed_phase_t::uncertain;

	const size_t count = m_window_count;

	if (count < WINDOW_MINIMUM)
	{
		m_phase = seed_phase_t::acquiring;
		return;
	}

	double sorted[WINDOW_SIZE] = {};
	for (size_t index = 0; index < count; ++index)
		sorted[index] = m_window[index];

	for (size_t index = 1; index < count; ++index)
	{
		const double key = sorted[index];
		size_t slot = index;

		while (slot > 0 && sorted[slot - 1] > key)
		{
			sorted[slot] = sorted[slot - 1];
			--slot;
		}
		sorted[slot] = key;
	}

	// Trim and average
	const size_t trim = count * WINDOW_TRIM / WINDOW_SIZE;
	const size_t kept = count - trim * 2;

	double total = 0.0;
	for (size_t index = trim; index < count - trim; ++index)
		total += sorted[index];

	m_offset = total / static_cast<double>(kept);

	// Calculate sigma
	double variance = 0.0;
	for (size_t index = trim; index < count - trim; ++index)
	{
		const double deviation = (sorted[index] - m_offset) * 1000.0;
		variance += deviation * deviation;
	}
	variance /= static_cast<double>(kept);

	const double fraction = static_cast<double>(kept) / static_cast<double>(count);
	const double grid = m_grid * 1000.0;
	const double quantisation = grid * grid / 12.0;

	m_sigma = sqrtf(static_cast<float>(std::max(variance / (fraction * fraction) - quantisation, 0.0)));

	// Mean error from quantization
	const double mean_error = grid / sqrt(static_cast<double>(12 * kept));
	m_sigma = sqrt(m_sigma * m_sigma + mean_error * mean_error + 0.25 / static_cast<double>(kept));

	m_phase = m_step > 0.0f && m_ack_count > 0 &&
		m_sigma * KERNEL_WIDTH < static_cast<double>(m_step) * 2.0
		? seed_phase_t::tracking : seed_phase_t::uncertain;
}

double CNoSpreadHitscan::TickSeconds(int tick) const
{
	return static_cast<double>(TICK_INTERVAL) * static_cast<double>(tick - m_tick_base);
}

double CNoSpreadHitscan::StampFor(int tick) const
{
	return m_offset + TickSeconds(tick);
}

size_t CNoSpreadHitscan::ArrivalVotes(int delay, int* ticks, float* votes) const
{
	const double now = SDK::PlatFloatTime();
	const size_t recent = std::min(m_ack_count, ACK_RECENT);
	size_t distinct = 0;
	size_t used = 0;

	for (size_t back = 1; back <= recent; ++back)
	{
		const auto& entry = m_acks[(m_ack_next + ACK_RING - back) % ACK_RING];
		const double age = now - entry.m_time;
		if (age < 0.0 || age > 1.0)
			continue;

		const int tick = entry.m_tick + TIME_TO_TICKS(age) + delay;
		size_t slot = 0;
		while (slot < distinct && ticks[slot] != tick)
			++slot;
		if (slot == distinct)
			ticks[distinct++] = tick;
		votes[slot] += 1.0f;
		++used;
	}

	for (size_t slot = 0; slot < distinct; ++slot)
		votes[slot] /= static_cast<float>(used);

	return distinct;
}

bool CNoSpreadHitscan::ShouldRun() const
{
	if (!G::CurrentUserCmd || !H::Entities.GetWeapon())
		return false;

	if (!(G::CurrentUserCmd->buttons & IN_ATTACK))
		return false;

	return Synced() || !UsesClockSeed();
}

bool CNoSpreadHitscan::UsesClockSeed() const
{
	static auto sv_usercmd_custom_random_seed = H::ConVars.FindVar("sv_usercmd_custom_random_seed");
	return sv_usercmd_custom_random_seed && sv_usercmd_custom_random_seed->GetBool();
}

bool CNoSpreadHitscan::FixedSpread() const
{
	CTFWeaponBase* weapon = H::Entities.GetWeapon();
	if (!weapon)
		return false;

	static auto tf_use_fixed_weaponspreads = H::ConVars.FindVar("tf_use_fixed_weaponspreads");
	bool fixed = tf_use_fixed_weaponspreads && tf_use_fixed_weaponspreads->GetBool();

	// Check for fixed_shot_pattern attribute
	// Jamalgam doesn't have full attribute system, skip for now

	return fixed;
}

bool CNoSpreadHitscan::Synced() const
{
	return m_phase == seed_phase_t::tracking &&
		SDK::PlatFloatTime() - m_sample_time < 5.0;
}

const spread_table_t& CNoSpreadHitscan::SpreadTable() const
{
	if (!s_spread.m_filled)
	{
		for (int seed = 0; seed < SPREAD_SEEDS + MAX_BULLETS; ++seed)
		{
			SDK::RandomSeed(seed);
			Vec2& offset = s_spread.m_offset[seed];
			offset.x = SDK::RandomFloat(-0.5f, 0.5f) + SDK::RandomFloat(-0.5f, 0.5f);
			offset.y = SDK::RandomFloat(-0.5f, 0.5f) + SDK::RandomFloat(-0.5f, 0.5f);
		}
		s_spread.m_filled = true;
	}
	return s_spread;
}

size_t CNoSpreadHitscan::Candidates(int delay, seed_candidate_t* out) const
{
	if (!UsesClockSeed())
	{
		out[0] = { G::CurrentUserCmd->random_seed & 255, 1.0f };
		return 1;
	}

	if (!Synced())
		return 0;

	int ticks[ACK_RECENT] = {};
	float votes[ACK_RECENT] = {};
	const size_t distinct = ArrivalVotes(delay, ticks, votes);

	if (distinct == 0)
		return 0;

	const double age = SDK::PlatFloatTime() - m_sample_time;
	const double half = m_sigma * KERNEL_WIDTH * 0.5 + std::max(age, 0.0) * 0.2;

	constexpr int reach = static_cast<int>(MAX_CANDIDATES / 2);
	constexpr size_t capacity = MAX_CANDIDATES * 2;

	size_t count = 0;

	for (size_t slot = 0; slot < distinct; ++slot)
	{
		const double centre = StampFor(ticks[slot]) * 1000.0;

		union
		{
			float f;
			int i;
		} cell{ static_cast<float>(centre) };

		for (int index = -reach; index <= reach; ++index)
		{
			union
			{
				float f;
				int i;
			} below{}, at{}, above{};

			below.i = cell.i + index - 1;
			at.i = cell.i + index;
			above.i = cell.i + index + 1;

			const double low = (static_cast<double>(below.f) + static_cast<double>(at.f)) * 0.5;
			const double high = (static_cast<double>(at.f) + static_cast<double>(above.f)) * 0.5;

			float share = 0.0f;

			if (half > 0.0)
			{
				const double overlap = std::min(high, centre + half) - std::max(low, centre - half);
				if (overlap <= 0.0)
					continue;
				share = static_cast<float>(overlap / (half * 2.0));
			}
			else if (centre >= low && centre < high)
			{
				share = 1.0f;
			}
			else
			{
				continue;
			}

			const int seed = at.i & 255;
			size_t existing = 0;

			while (existing < count && out[existing].m_seed != seed)
				++existing;

			if (existing < count)
			{
				out[existing].m_weight += share * votes[slot];
			}
			else if (count < capacity)
			{
				out[count++] = { seed, share * votes[slot] };
			}
			else
			{
				return 0;
			}
		}
	}

	float mass = 0.0f;
	for (size_t index = 0; index < count; ++index)
		mass += out[index].m_weight;

	return mass >= 0.999f ? count : 0;
}

float CNoSpreadHitscan::WeaponSpread(float base) const
{
	CTFWeaponBase* weapon = H::Entities.GetWeapon();
	if (!weapon)
		return base;

	float spread = base;

	// Precision rune reduces spread
	CTFPlayer* local = H::Entities.GetLocal();
	if (local && local->InCond(TF_COND_RUNE_PRECISION))
	{
		const bool minigun = weapon->GetWeaponID() == TF_WEAPON_MINIGUN;
		spread *= minigun ? 0.4f : 0.1f;
	}

	// Minigun spin-up spread modifier
	if (weapon->GetWeaponID() == TF_WEAPON_MINIGUN)
	{
		const float now = I::GlobalVars->curtime;
		float firing = 0.0f, windup = 0.0f;

		// Approximate minigun spin state
		const float spin = std::clamp(std::max(windup - 0.75f, firing), 0.0f, 1.0f);
		spread *= 1.5f - spin * 0.5f;
	}

	// Revolver accuracy during headshot charge
	if (weapon->GetWeaponID() == TF_WEAPON_REVOLVER)
	{
		// Would need CanHeadshot() check
	}

	return spread;
}

float CNoSpreadHitscan::AxisRoll(float xx, float yy, float xy, float target)
{
	if (xx + yy <= epsilon)
		return 0.0f;

	const float roll = Math::Rad2Deg(0.5f * atan2f(2.0f * xy, xx - yy) - target);
	return roll <= -90.0f ? roll + 180.0f : roll;
}

void CNoSpreadHitscan::FreeRolls(const Vec3& sent, float& low, float& high)
{
	low = -90.0f;
	high = 90.0f;

	if (!G::CurrentUserCmd)
		return;

	Vec3 view = {};
	I::EngineClient->GetViewAngles(view);

	const float view_yaw = Math::Deg2Rad(view.y);
	const float wish_x = G::CurrentUserCmd->forwardmove * cosf(view_yaw) + G::CurrentUserCmd->sidemove * sinf(view_yaw);
	const float wish_y = G::CurrentUserCmd->forwardmove * sinf(view_yaw) - G::CurrentUserCmd->sidemove * cosf(view_yaw);

	const float yaw = Math::Deg2Rad(sent.y);
	const float along = wish_x * cosf(yaw) + wish_y * sinf(yaw);
	const float across = wish_x * sinf(yaw) - wish_y * cosf(yaw);
	const float lean = across * sinf(Math::Deg2Rad(sent.x));

	if (lean == 0.0f)
		return;

	const float edge = Math::Rad2Deg(atanf(-along / lean));
	low = std::min(edge, 0.0f);
	high = std::max(edge, 0.0f);
}

float CNoSpreadHitscan::NearestFreeRoll(float wanted, const Vec3& sent)
{
	float low, high;
	FreeRolls(sent, low, high);
	return NearestRoll(wanted, low, high);
}

bool CNoSpreadHitscan::RollsFreely(const Vec3& sent)
{
	float low, high;
	FreeRolls(sent, low, high);
	return sent.z >= low && sent.z <= high;
}

float CNoSpreadHitscan::PatternRoll(float (*offsets_x)[MAX_BULLETS], float (*offsets_y)[MAX_BULLETS],
	const seed_candidate_t* candidates, size_t count, int bullets) const
{
	float total = 0.0f;
	float mean_x = 0.0f;
	float mean_y = 0.0f;

	for (size_t candidate = 0; candidate < count; ++candidate)
	{
		for (int index = 0; index < bullets; ++index)
		{
			total += candidates[candidate].m_weight;
			mean_x += candidates[candidate].m_weight * offsets_x[candidate][index];
			mean_y += candidates[candidate].m_weight * offsets_y[candidate][index];
		}
	}

	if (total <= 0.0f)
		return 0.0f;

	mean_x /= total;
	mean_y /= total;

	float xx = 0.0f, yy = 0.0f, xy = 0.0f;

	for (size_t candidate = 0; candidate < count; ++candidate)
	{
		for (int index = 0; index < bullets; ++index)
		{
			const float dx = offsets_x[candidate][index] - mean_x;
			const float dy = offsets_y[candidate][index] - mean_y;
			xx += candidates[candidate].m_weight * dx * dx;
			yy += candidates[candidate].m_weight * dy * dy;
			xy += candidates[candidate].m_weight * dx * dy;
		}
	}

	return AxisRoll(xx, yy, xy, PI * 0.5f);
}

void CNoSpreadHitscan::Apply(float spread, int bullets, float first_variance, const seed_candidate_t* candidates,
	size_t count)
{
	Vec3 forward = {};
	CTFPlayer* local = H::Entities.GetLocal();
	if (!local)
		return;

	const Vec3 punch = local->m_vecPunchAngle();
	const Vec3 firing_angles = G::CurrentUserCmd->viewangles + punch;
	Math::AngleVectors(firing_angles, &forward);
	const spread_table_t& table = SpreadTable();

	float offsets_x[MAX_CANDIDATES * 2][MAX_BULLETS] = {};
	float offsets_y[MAX_CANDIDATES * 2][MAX_BULLETS] = {};
	size_t top = 0;

	for (size_t candidate = 0; candidate < count; ++candidate)
	{
		for (int index = 0; index < bullets; ++index)
		{
			const float variance = index == 0 ? first_variance : 0.5f;
			if (variance == 0.5f)
			{
				const Vec2& offset = table.m_offset[candidates[candidate].m_seed + index];
				offsets_x[candidate][index] = offset.x;
				offsets_y[candidate][index] = offset.y;
				continue;
			}

			SDK::RandomSeed(candidates[candidate].m_seed + index);
			offsets_x[candidate][index] = SDK::RandomFloat(-variance, variance) +
				SDK::RandomFloat(-variance, variance);
			offsets_y[candidate][index] = SDK::RandomFloat(-variance, variance) +
				SDK::RandomFloat(-variance, variance);
		}

		if (candidates[candidate].m_weight > candidates[top].m_weight)
			top = candidate;
	}

	const float wanted = PatternRoll(offsets_x, offsets_y, candidates, count, bullets);

	float anchor_x = 0.0f, anchor_y = 0.0f;
	for (int index = 0; index < bullets; ++index)
	{
		anchor_x += offsets_x[top][index];
		anchor_y += offsets_y[top][index];
	}

	anchor_x /= static_cast<float>(bullets);
	anchor_y /= static_cast<float>(bullets);

	// Find common seeds
	int common_first = 1, common_last = 0;
	if (count > 1 && bullets > 1 && first_variance == 0.5f)
	{
		common_first = candidates[0].m_seed;
		common_last = candidates[0].m_seed + bullets - 1;
		for (size_t candidate = 1; candidate < count; ++candidate)
		{
			common_first = std::max(common_first, candidates[candidate].m_seed);
			common_last = std::min(common_last, candidates[candidate].m_seed + bullets - 1);
		}
	}

	// Iterative refinement
	for (int round = 0; round < 2; ++round)
	{
		float mean_x = 0.0f, mean_y = 0.0f, total = 0.0f;

		for (size_t candidate = 0; candidate < count; ++candidate)
		{
			int chosen = 0;
			float closest = FLT_MAX;

			for (int index = 0; index < bullets; ++index)
			{
				const int pellet_seed = candidates[candidate].m_seed + index;
				if (common_first <= common_last && (pellet_seed < common_first || pellet_seed > common_last))
					continue;

				const float dx = offsets_x[candidate][index] - anchor_x;
				const float dy = offsets_y[candidate][index] - anchor_y;
				const float distance = dx * dx + dy * dy;

				if (distance < closest)
				{
					closest = distance;
					chosen = index;
				}
			}

			const float weight = candidates[candidate].m_weight;
			mean_x += offsets_x[candidate][chosen] * weight;
			mean_y += offsets_y[candidate][chosen] * weight;
			total += weight;
		}

		if (total <= 0.0f)
			return;

		anchor_x = mean_x / total;
		anchor_y = mean_y / total;
	}

	if (firing_angles.z != 0.0f)
		return;

	Vec3 corrected = {};
	float roll = wanted;
	for (int pass = 0; roll != 0.0f; ++pass)
	{
		if (pass == 3 || !LaunchRolled(forward, anchor_x * spread, anchor_y * spread, roll, punch, corrected))
		{
			roll = 0.0f;
			break;
		}

		if (RollsFreely(corrected))
			break;

		roll = NearestFreeRoll(wanted - punch.z, corrected) + punch.z;
	}

	if (roll == 0.0f && !LaunchRolled(forward, anchor_x * spread, anchor_y * spread, 0.0f, punch, corrected))
		return;

	if (corrected.x < -89.0f || corrected.x > 89.0f)
		return;

	const float sent_roll = corrected.z;
	Math::ClampAngles(corrected);
	corrected.z = sent_roll;
	G::CurrentUserCmd->viewangles = corrected;
}

void CNoSpreadHitscan::CreateMove()
{
	if (!Vars::Aimbot::General::NoSpread.Value)
	{
		if (m_phase != seed_phase_t::empty || m_pending)
			Clear();
		return;
	}

	// GetWeaponSpread is a CTFWeaponBaseGun virtual, not a CTFWeaponBase virtual.
	// Calling it on a melee/non-gun weapon indexes past that weapon's vtable and
	// jumps into garbage, so bail out before any spread-only logic runs. The type
	// can still be stale for a tick after a weapon switch, hence the added check
	// on the actual weapon below.
	if (G::PrimaryWeaponType != EWeaponType::HITSCAN)
	{
		if (m_phase != seed_phase_t::empty || m_pending)
			Clear();
		return;
	}

	PrePredict();

	if (!ShouldRun())
		return;

	CTFWeaponBase* weapon = H::Entities.GetWeapon();
	if (!weapon)
		return;

	const float stock_spread = SDK::GetStockWeaponSpread(weapon);
	if (stock_spread <= 0.0f)
		return;

	const int base_bullets = weapon->GetBulletsPerShot();
	if (base_bullets < 1)
		return;

	const int bullets = std::min(base_bullets, MAX_BULLETS);

	const float spread = WeaponSpread(stock_spread);

	if (bullets < 1 || spread <= 0.0f)
		return;

	// A fixed pattern is not seeded at all
	if (base_bullets > 1 && (weapon->GetDamageType() & DMG_BUCKSHOT) != 0 && FixedSpread())
		return;

	const int remaining = F::Ticks.GetTicks();

	seed_candidate_t candidates[MAX_CANDIDATES * 2] = {};
	const size_t count = Candidates(remaining, candidates);

	if (count == 0)
		return;

	// Find top weighted candidate
	size_t top = 0;
	for (size_t index = 1; index < count; ++index)
	{
		if (candidates[index].m_weight > candidates[top].m_weight)
			top = index;
	}

	m_iSeed = candidates[top].m_seed;

	const float since_fire = I::GlobalVars->curtime - m_pre_last_fire;
	const bool bonus = since_fire > (bullets > 1 ? 0.25f : 1.25f);

	float first_variance = 0.5f;

	if (bonus)
	{
		// Attribute hook for mult_spread_scale_first_shot
		// Jamalgam doesn't have full attribute system, use 0.5f
		first_variance = 0.5f;
	}

	if (first_variance == 0.0f)
		return;

	Apply(spread, bullets, first_variance, candidates, count);
}

void CNoSpreadHitscan::Paint() const
{
	if (!Vars::Aimbot::General::NoSpread.Value)
		return;

	if (!I::EngineClient->IsInGame() || !I::EngineClient->IsConnected())
		return;

	const auto& font = H::Fonts.GetFont(FONT_INDICATORS);
	const int x = Vars::Menu::SeedPredictionDisplay.Value.x;
	const int y = Vars::Menu::SeedPredictionDisplay.Value.y;
	const int lineHeight = font.m_nTall + 2;

	int yPos = y;

	// Phase status
	const char* phaseStr = "Empty";
	Color_t phaseColor = { 150, 150, 150, 255 };

	switch (m_phase)
	{
	case seed_phase_t::empty:
		phaseStr = "Empty";
		phaseColor = { 150, 150, 150, 255 };
		break;
	case seed_phase_t::acquiring:
		phaseStr = "Acquiring";
		phaseColor = { 255, 200, 0, 255 };
		break;
	case seed_phase_t::tracking:
		phaseStr = "Tracking";
		phaseColor = { 0, 255, 100, 255 };
		break;
	case seed_phase_t::uncertain:
		phaseStr = "Uncertain";
		phaseColor = { 255, 100, 100, 255 };
		break;
	}

	H::Draw.StringOutlined(font, x, yPos, phaseColor, Vars::Menu::Theme::Background.Value, ALIGN_TOPLEFT,
		std::format("Phase: {}", phaseStr).c_str());
	yPos += lineHeight;

	// Step (mantissa step)
	H::Draw.StringOutlined(font, x, yPos, { 200, 200, 255, 255 }, Vars::Menu::Theme::Background.Value, ALIGN_TOPLEFT,
		std::format("Step: {:.6f}", m_step).c_str());
	yPos += lineHeight;

	// Synced status
	if (Synced())
	{
		const double uptime = SDK::PlatFloatTime() - m_sample_time;
		H::Draw.StringOutlined(font, x, yPos, { 0, 255, 150, 255 }, Vars::Menu::Theme::Background.Value, ALIGN_TOPLEFT,
			std::format("Uptime: {:.1f}s", uptime).c_str());
		yPos += lineHeight;
	}

	// RTT info
	if (m_vRTTs.size() > 0)
	{
		const double avgRTT = std::accumulate(m_vRTTs.begin(), m_vRTTs.end(), 0.0) / m_vRTTs.size();
		H::Draw.StringOutlined(font, x, yPos, { 150, 255, 200, 255 }, Vars::Menu::Theme::Background.Value, ALIGN_TOPLEFT,
			std::format("RTT: {:.1f}ms", avgRTT * 1000.0).c_str());
		yPos += lineHeight;

		if (DebugJitter::g_dLastRTT > 0.0)
		{
			H::Draw.StringOutlined(font, x, yPos, { 255, 150, 200, 255 }, Vars::Menu::Theme::Background.Value, ALIGN_TOPLEFT,
				std::format("Jitter: {:.1f}ms", DebugJitter::g_dJitter * 1000.0).c_str());
			yPos += lineHeight;
		}
	}

	// Window count
	H::Draw.StringOutlined(font, x, yPos, { 180, 180, 180, 255 }, Vars::Menu::Theme::Background.Value, ALIGN_TOPLEFT,
		std::format("Samples: {}/{}", m_window_count, WINDOW_MINIMUM).c_str());
}

// Compatibility methods for existing Jamalgam interface
bool CNoSpreadHitscan::ShouldRun(CTFWeaponBase* pWeapon)
{
	if (pWeapon
		? G::PrimaryWeaponType != EWeaponType::HITSCAN || SDK::GetStockWeaponSpread(pWeapon) <= 0.f
		: !Vars::Aimbot::General::NoSpread.Value || !I::EngineClient->IsInGame())
		return false;

	if (F::AntiCheatCompatibility.Active())
		return false;

	return true;
}

int CNoSpreadHitscan::GetSeedLegacy(CUserCmd* pCmd)
{
	static auto sv_usercmd_custom_random_seed = H::ConVars.FindVar("sv_usercmd_custom_random_seed");
	if (!sv_usercmd_custom_random_seed || !sv_usercmd_custom_random_seed->GetBool())
		return pCmd->random_seed & 255;

	const double dNow = SDK::PlatFloatTime();

	double dServerSeconds;
	if (m_flServerTime > 0.f && m_dLastPerfTime > 0.0)
		dServerSeconds = m_flServerTime + (dNow - m_dLastPerfTime) + m_dTimeDelta;
	else
		dServerSeconds = dNow + m_dTimeDelta;

	double dServerMs = dServerSeconds * 1000.0;

	if (m_flMantissaStep > 1.f)
		dServerMs = std::round(dServerMs / m_flMantissaStep) * m_flMantissaStep;

	const float flTime = float(dServerMs);
	return *reinterpret_cast<const int*>((const char*)&flTime) & 255;
}

float CNoSpreadHitscan::CalcMantissaStep(float flV)
{
	const float flNextValue = std::nextafter(flV, std::numeric_limits<float>::infinity());
	const float flStepMs = (flNextValue - flV) * 1000.f;

	if (!(flStepMs > 0.f) || !std::isfinite(flStepMs))
		return 1.f;

	return std::exp2(std::ceil(std::log2(flStepMs)));
}

std::string CNoSpreadHitscan::GetFormat(int iServerTime)
{
	const int iDays = iServerTime / 86400;
	const int iHours = iServerTime / 3600 % 24;
	const int iMinutes = iServerTime / 60 % 60;
	const int iSeconds = iServerTime % 60;

	if (iDays)
		return std::format("{}d {}h", iDays, iHours);
	else if (iHours)
		return std::format("{}h {}m", iHours, iMinutes);
	else
		return std::format("{}m {}s", iMinutes, iSeconds);
}

void CNoSpreadHitscan::AskForPlayerPerf()
{
	if (!ShouldRun())
		return Clear();

	if (G::Choking)
		return;

	static Timer tTimer = {};
	static float flJitter = 0.f;

	const float flInterval = m_bWaitingForPlayerPerf
		? Vars::Aimbot::General::NoSpreadBackupInterval.Value
		: Vars::Aimbot::General::NoSpreadInterval.Value;

	if (tTimer.Run(flInterval + flJitter))
	{
		flJitter = (float)std::rand() / (float)RAND_MAX * (flInterval * 0.30f) - (flInterval * 0.15f);
		I::ClientState->SendStringCmd("playerperf");
		m_bWaitingForPlayerPerf = true;
		m_dRequestTime = SDK::PlatFloatTime();
	}
}

bool CNoSpreadHitscan::ParsePlayerPerf(const std::string& sMsg)
{
	if (!ShouldRun())
		return false;

	std::vector<std::string> vTokens;
	vTokens.reserve(8);
	{
		std::istringstream iss(sMsg);
		std::string tok;
		while (iss >> tok)
			vTokens.push_back(std::move(tok));
	}

	if (vTokens.size() < 3)
		return false;

	float flNewServerTime = 0.f;
	{
		size_t uPos = 0;
		try { flNewServerTime = std::stof(vTokens[0], &uPos); }
		catch (...) { return false; }
		if (uPos != vTokens[0].size())
			return false;
	}

	m_bWaitingForPlayerPerf = false;

	const double dReceiveTime = SDK::PlatFloatTime();
	const double dCurrentRTT = dReceiveTime - m_dRequestTime;

	if (dCurrentRTT <= 0.0 || dCurrentRTT > 2.0)
		return false;

	if (flNewServerTime < m_flServerTime)
		return true;

	if (DebugJitter::g_dLastRTT > 0.0)
		DebugJitter::g_dJitter = std::abs(dCurrentRTT - DebugJitter::g_dLastRTT);
	DebugJitter::g_dLastRTT = dCurrentRTT;

	const bool bLoopback = SDK::IsLoopback();
	m_flServerTime = flNewServerTime;
	m_dLastPerfTime = dReceiveTime;

	// Populate perf_record_t for new algorithm
	m_response_count = std::min(SAMPLE_RECORDS, (int)vTokens.size() / 3);
	for (int i = 0; i < m_response_count; ++i)
	{
		size_t pos = 0;
		try
		{
			m_responses[i].m_time = std::stod(vTokens[i * 3], &pos);
			m_responses[i].m_num_cmds = std::stoi(vTokens[i * 3 + 1], &pos);
			m_responses[i].m_dropped = std::stoi(vTokens[i * 3 + 2], &pos);
		}
		catch (...) { m_response_count = i; break; }
	}
	m_response_pending = true;

	if (bLoopback)
	{
		m_dTimeDelta = 0.0;
		m_dMinRTT = 0.0;
		m_dRTTSigma = 0.0;
		m_bHasEstimate = true;
	}
	else
	{
		const double dServerTimeAtReceive = flNewServerTime + dCurrentRTT * 0.5;
		const double dSampleDelta = dServerTimeAtReceive - dReceiveTime;

		if (m_dMinRTT <= 0.0 || dCurrentRTT < m_dMinRTT)
			m_dMinRTT = dCurrentRTT;

		m_vTimeDeltas.push_back(dSampleDelta);
		m_vRTTs.push_back(dCurrentRTT);

		const size_t uWindow = (size_t)std::max(1, Vars::Aimbot::General::NoSpreadAverage.Value);
		while (m_vTimeDeltas.size() > uWindow) m_vTimeDeltas.pop_front();
		while (m_vRTTs.size() > uWindow) m_vRTTs.pop_front();

		std::vector<double> vSorted(m_vTimeDeltas.begin(), m_vTimeDeltas.end());
		std::sort(vSorted.begin(), vSorted.end());
		const double dMedian = vSorted[vSorted.size() / 2];

		std::vector<double> vAbsDev;
		vAbsDev.reserve(vSorted.size());
		for (double d : vSorted)
			vAbsDev.push_back(std::abs(d - dMedian));
		std::sort(vAbsDev.begin(), vAbsDev.end());
		const double dMAD = vAbsDev[vAbsDev.size() / 2];

		const double dRejectBand = std::max(0.002, dMAD * 3.0);

		double dWSum = 0.0, dWAccum = 0.0;
		for (size_t i = 0; i < m_vTimeDeltas.size(); ++i)
		{
			const double dDelta = m_vTimeDeltas[i];
			if (std::abs(dDelta - dMedian) > dRejectBand)
				continue;

			const double dRTT = m_vRTTs[i];
			const double dW = 1.0 / (dRTT * dRTT);
			dWSum += dW;
			dWAccum += dW * dDelta;
		}
		m_dTimeDelta = (dWSum > 0.0) ? (dWAccum / dWSum) : dMedian;

		if (m_vRTTs.size() >= 2)
		{
			const double dMeanRTT = std::accumulate(m_vRTTs.begin(), m_vRTTs.end(), 0.0) / (double)m_vRTTs.size();
			double dVar = 0.0;
			for (double r : m_vRTTs)
				dVar += (r - dMeanRTT) * (r - dMeanRTT);
			dVar /= (double)(m_vRTTs.size() - 1);
			m_dRTTSigma = std::sqrt(dVar);
		}
		else
		{
			m_dRTTSigma = 0.0;
		}

		m_bHasEstimate = true;
	}

	m_dTimeDelta += TICKS_TO_TIME(Vars::Aimbot::General::NoSpreadOffset.Value);

	const float flMantissaStep = CalcMantissaStep(m_flServerTime);
	m_bSynced = (flMantissaStep >= 1.f) || bLoopback;

	if (flMantissaStep > m_flMantissaStep && (m_bSynced || !m_flMantissaStep))
		m_flMantissaStep = flMantissaStep;

	return true;
}

void CNoSpreadHitscan::Run(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd)
{
	CreateMove();
}

void CNoSpreadHitscan::Draw(CTFPlayer* pLocal)
{
	Paint();
}
