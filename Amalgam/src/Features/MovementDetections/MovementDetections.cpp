#include "MovementDetections.h"

#include "../Ticks/Ticks.h"
#include "../EnginePrediction/EnginePrediction.h"
#include "../MovementAssistant/MovementAssistant.h"
#include "../../SDK/Helpers/Draw/Draw.h"

#include <cmath>
#include <deque>
#include <sstream>

void CMovementDetections::Reset()
{
	m_lastTrick = MovementTrick::None;
	m_chainCount = 0;
	m_lastDetectionTime = 0.f;
	m_groundTicks = 0;
	m_prevVz = 0.f;
	m_prevInAir = false;
	m_toasts.clear();
}

void CMovementDetections::AddToast(const std::string& message, Color_t color)
{
	ToastNotification toast;
	toast.message = message;
	toast.color = color;
	toast.expireTime = I::GlobalVars->curtime + 3.0f;
	toast.position = { static_cast<float>(H::Draw.m_nScreenW) / 2.0f, static_cast<float>(H::Draw.m_nScreenH) / 2.0f + 100.0f };
	m_toasts.push_back(toast);
}

void CMovementDetections::UpdateToasts()
{
	// Remove expired toasts
	auto it = std::remove_if(m_toasts.begin(), m_toasts.end(),
		[this](const ToastNotification& toast) {
			return I::GlobalVars->curtime > toast.expireTime;
		});
	m_toasts.erase(it, m_toasts.end());

	// Animate toast positions
	for (auto& toast : m_toasts)
	{
		float elapsed = toast.expireTime - I::GlobalVars->curtime;
		if (elapsed < 0.5f)
		{
			// Fade out animation
			toast.color.a = static_cast<uint8_t>(toast.color.a * (elapsed / 0.5f));
		}
	}
}

void CMovementDetections::RenderToasts()
{
	if (m_toasts.empty())
		return;

	const auto& font = H::Fonts.GetFont(FONT_ESP);
	float yOffset = 0.f;

	for (const auto& toast : m_toasts)
	{
		Vec2 textSize = H::Draw.GetTextSize(toast.message.c_str(), font);

		H::Draw.StringOutlined(font, toast.position.x, toast.position.y + yOffset, toast.color, { 0, 0, 0, toast.color.a }, ALIGN_CENTER, toast.message.c_str());

		yOffset += textSize.y + 15;
	}
}

void CMovementDetections::DetectEdgeBug(CTFPlayer* pLocal, CUserCmd* pCmd)
{
	// Let MovementAssistant handle the detection and assistance
	// We just check if it detected an edgebug this tick
	if (F::MovementAssistant.m_ebDetected)
	{
		m_lastTrick = MovementTrick::EdgeBug;
		m_chainCount++;
		m_lastDetectionTime = I::GlobalVars->curtime;

		std::string message;
		if (m_chainCount > 1)
		{
			std::ostringstream oss;
			oss << "Edgebug x" << m_chainCount;
			message = oss.str();
		}
		else
		{
			message = "Edgebugged";
		}
		AddToast(message, { 100, 200, 255, 255 });
	}
}

void CMovementDetections::DetectEdgeSurf(CTFPlayer* pLocal, CUserCmd* pCmd)
{
	
}

void CMovementDetections::DetectPixelSurf(CTFPlayer* pLocal, CUserCmd* pCmd)
{
	// Let MovementAssistant handle detection
	if (F::MovementAssistant.m_psDetected)
	{
		m_lastTrick = MovementTrick::PixelSurf;
		m_chainCount++;
		m_lastDetectionTime = I::GlobalVars->curtime;

		std::string message;
		if (m_chainCount > 1)
		{
			std::ostringstream oss;
			oss << "Pixelsurf x" << m_chainCount;
			message = oss.str();
		}
		else
		{
			message = "Pixelsurfed";
		}
		AddToast(message, { 255, 255, 100, 255 });
	}
}

void CMovementDetections::CreateMove(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd)
{
	if (!pLocal || !pCmd)
		return;

	const bool onGround = pLocal->IsOnGround();

	// Chain ends on 2 ground ticks or a jump
	m_groundTicks = onGround ? m_groundTicks + 1 : 0;
	if (m_chainCount && (m_groundTicks >= 2 || (onGround && (pCmd->buttons & IN_JUMP))))
	{
		m_chainCount = 0;
	}

	// Run detections (MovementAssistant handles the actual detection logic)
	DetectEdgeBug(pLocal, pCmd);
	DetectEdgeSurf(pLocal, pCmd);
	DetectPixelSurf(pLocal, pCmd);

	// Update previous state
	m_prevInAir = !onGround;
}

void CMovementDetections::Draw(CTFPlayer* pLocal)
{
	UpdateToasts();
	RenderToasts();
}
