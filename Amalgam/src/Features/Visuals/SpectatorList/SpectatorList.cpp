#include "SpectatorList.h"

#include "../../Players/PlayerUtils.h"
#include "../../Spectate/Spectate.h"

bool CSpectatorList::GetSpectators(CTFPlayer* pTarget)
{
	m_vSpectators.clear();

	auto pResource = H::Entities.GetResource();
	if (!pResource)
		return false;

	int iTarget = pTarget->entindex();
	for (int n = 1; n <= I::EngineClient->GetMaxClients(); n++)
	{
		auto pPlayer = I::ClientEntityList->GetClientEntity(n)->As<CTFPlayer>();
		bool bLocal = n == I::EngineClient->GetLocalPlayer();

		if (pResource->m_bValid(n) && !pResource->IsFakePlayer(n)
			&& pResource->m_iTeam(I::EngineClient->GetLocalPlayer()) != TEAM_SPECTATOR && pResource->m_iTeam(n) == TEAM_SPECTATOR)
		{
			m_vSpectators.emplace_back(F::PlayerUtils.GetPlayerName(n, pResource->GetName(n)), "possible", -1.f, false, n);
			continue;
		}

		if (pTarget->entindex() == n || pResource->IsFakePlayer(n)
			|| !pPlayer || !pPlayer->IsPlayer() || pPlayer->IsAlive()
			|| pTarget->IsDormant() != pPlayer->IsDormant()
			|| pResource->m_iTeam(iTarget) != pResource->m_iTeam(n))
		{
			if (m_mRespawnCache.contains(n))
				m_mRespawnCache.erase(n);
			continue;
		}

		int iObserverTarget = !pPlayer->IsDormant() ? pPlayer->m_hObserverTarget().GetEntryIndex() : iTarget;
		int iObserverMode = pPlayer->m_iObserverMode();
		if (bLocal && F::Spectate.HasTarget())
		{
			iObserverTarget = F::Spectate.m_hOriginalTarget.GetEntryIndex();
			iObserverMode = F::Spectate.m_iOriginalMode;
		}
		if (iObserverTarget != iTarget || bLocal && !I::EngineClient->IsPlayingDemo() && !F::Spectate.HasTarget())
		{
			if (m_mRespawnCache.contains(n))
				m_mRespawnCache.erase(n);
			continue;
		}

		const char* sMode = "possible";
		if (!pPlayer->IsDormant())
		{
			switch (iObserverMode)
			{
			case OBS_MODE_FIRSTPERSON: sMode = "1st"; break;
			case OBS_MODE_THIRDPERSON: sMode = "3rd"; break;
			default: continue;
			}
		}

		float flRespawnTime = 0.f, flRespawnIn = -1.f;
		bool bRespawnTimeIncreased = false;
		if (pPlayer->IsInValidTeam())
		{
			flRespawnTime = pResource->m_flNextRespawnTime(n);
			flRespawnIn = std::max(floorf(flRespawnTime - TICKS_TO_TIME(I::ClientState->m_ClockDriftMgr.m_nServerTick)), 0.f);
			if (!m_mRespawnCache.contains(n))
				m_mRespawnCache[n] = flRespawnTime;
			else if (m_mRespawnCache[n] + 0.5f < flRespawnTime)
				bRespawnTimeIncreased = true;
		}

		m_vSpectators.emplace_back(F::PlayerUtils.GetPlayerName(n, pResource->GetName(n)), sMode, flRespawnIn, bRespawnTimeIncreased, n);
	}

	return !m_vSpectators.empty();
}

void CSpectatorList::Draw(CTFPlayer* pLocal)
{
	if (!(Vars::Menu::Indicators.Value & Vars::Menu::IndicatorsEnum::Spectators))
	{
		m_mRespawnCache.clear();
		return;
	}

	auto pTarget = pLocal;
	switch (pLocal->m_iObserverMode())
	{
	case OBS_MODE_FIRSTPERSON:
	case OBS_MODE_THIRDPERSON:
		pTarget = pLocal->m_hObserverTarget()->As<CTFPlayer>();
	}
	if (!pTarget || !pTarget->IsPlayer() || !GetSpectators(pTarget))
		return;

	int x = Vars::Menu::SpectatorsDisplay.Value.x;
	int y = Vars::Menu::SpectatorsDisplay.Value.y + 8;
	const auto& fFont = H::Fonts.GetFont(FONT_INDICATORS);
	const int nPadX = int(H::Draw.Scale(8, Scale_Round));
	const int nPadY = int(H::Draw.Scale(4, Scale_Round));
	const int nRowTall = fFont.m_nTall + int(H::Draw.Scale(4, Scale_Round));
	const int nTitleTall = fFont.m_nTall + int(H::Draw.Scale(1, Scale_Round));

	const char* sTitle = "spectators";
	const Vec2 vTitleSize = H::Draw.GetTextSize(sTitle, fFont);
	int nWidth = int(vTitleSize.x);
	for (auto& tSpectator : m_vSpectators)
		nWidth = std::max(nWidth, int(H::Draw.GetTextSize(tSpectator.m_sName.c_str(), fFont).x));
	nWidth = std::max(nWidth + nPadX * 2, int(H::Draw.Scale(100, Scale_Round)));

	const int nBodyTall = nPadY * 2 + nRowTall * int(m_vSpectators.size());
	const int nHeight = nTitleTall + nBodyTall;

	x -= nWidth / 2;
	y += int(H::Draw.Scale(8, Scale_Round));
	x = std::clamp(x, 0, std::max(H::Draw.m_nScreenW - nWidth, 0));
	y = std::clamp(y, 0, std::max(H::Draw.m_nScreenH - nHeight, 0));

	H::Draw.FillRect(x, y + nTitleTall, nWidth, nBodyTall, Color_t(35, 35, 35, 255));
	H::Draw.FillRect(x, y, nWidth, nTitleTall, Color_t(0, 0, 0, 180));
	H::Draw.LineRect(x - 1, y - 1, nWidth + 2, nHeight + 2, Color_t(0, 0, 0, 255));

	H::Draw.StringOutlined(fFont, x + nPadX, y + (nTitleTall - int(vTitleSize.y)) / 2,
		Vars::Menu::Theme::Active.Value, Color_t(0, 0, 0, 255), ALIGN_TOPLEFT, sTitle);

	int nTextY = y + nTitleTall + nPadY;
	for (auto& tSpectator : m_vSpectators)
	{
		Color_t tColor = Vars::Menu::Theme::Active.Value;
		if (H::Entities.IsFriend(tSpectator.m_iIndex))
			tColor = F::PlayerUtils.m_vTags[F::PlayerUtils.TagToIndex(FRIEND_TAG)].m_tColor;
		else if (H::Entities.InParty(tSpectator.m_iIndex))
			tColor = F::PlayerUtils.m_vTags[F::PlayerUtils.TagToIndex(PARTY_TAG)].m_tColor;
		else if (tSpectator.m_bRespawnTimeIncreased)
			tColor = F::PlayerUtils.m_vTags[F::PlayerUtils.TagToIndex(CHEATER_TAG)].m_tColor;
		else if (FNV1A::Hash32(tSpectator.m_sMode) == FNV1A::Hash32Const("1st"))
			tColor = tColor.Lerp({ 255, 150, 0, 255 }, 0.5f);

		H::Draw.StringOutlined(fFont, x + nPadX, nTextY, tColor, Color_t(0, 0, 0, 255), ALIGN_TOPLEFT, tSpectator.m_sName.c_str());
		nTextY += nRowTall;
	}
}