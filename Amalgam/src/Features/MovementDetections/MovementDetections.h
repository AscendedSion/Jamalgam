#pragma once
#include "../../SDK/SDK.h"

enum class MovementTrick
{
	None,
	EdgeBug,
	EdgeSurf,
	PixelSurf
};

struct ToastNotification
{
	std::string message;
	Color_t color;
	float expireTime;
	Vec2 position;
};

class CMovementDetections
{
private:
	MovementTrick m_lastTrick = MovementTrick::None;
	int m_chainCount = 0;
	float m_lastDetectionTime = 0.f;
	int m_groundTicks = 0;
	float m_prevVz = 0.f;
	bool m_prevInAir = false;

	std::vector<ToastNotification> m_toasts;

	void DetectEdgeBug(CTFPlayer* pLocal, CUserCmd* pCmd);
	void DetectEdgeSurf(CTFPlayer* pLocal, CUserCmd* pCmd);
	void DetectPixelSurf(CTFPlayer* pLocal, CUserCmd* pCmd);
	void AddToast(const std::string& message, Color_t color);
	void UpdateToasts();
	void RenderToasts();

public:
	void CreateMove(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd);
	void Draw(CTFPlayer* pLocal);
	void Reset();
};

ADD_FEATURE(CMovementDetections, MovementDetections);
