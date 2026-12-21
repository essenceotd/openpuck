#include "gamepad_util.h"
#include "triton.h"
#include "config.h"
#include "haptics.h"
#include "bonds.h"

PsImuFrame psImuFromSteam(const PuckInput &in)
{
	PsImuFrame out = { in.gx, in.gz, (int16_t)(-in.gy),
			   in.ax, in.az, (int16_t)(-in.ay) };
	return out;
}

static bool g_psPadClickDown[NSLOT] = {};
static unsigned long g_psPadClickReplyMs[NSLOT] = {};

void psPadClickEdge(uint8_t slot, bool pressed)
{
	if (slot >= NSLOT)
		return;
	const unsigned long replyMs = g_connReplyMs[slot];
	const bool linkUp = hapticLinkUp(slot);
	if (!linkUp ||
	    (g_psPadClickReplyMs[slot] && replyMs &&
	     (unsigned long)(replyMs - g_psPadClickReplyMs[slot]) >= 300u))
		g_psPadClickDown[slot] = false;
	if (replyMs)
		g_psPadClickReplyMs[slot] = replyMs;
	if (!linkUp)
		return;
	bool rising = pressed && !g_psPadClickDown[slot];
	g_psPadClickDown[slot] = pressed;
	if (!rising || !g_padHaptics || haptic82Blocked(slot))
		return;
	static const uint8_t click[3] = { 0x01, 0x01, 0xF7 };
	relayEnqueue(0x82, click, sizeof click, true, slot);
}

void psNeutralCalib(uint8_t *buf)
{
	// Payload offsets = kernel buf[] index minus 1. buf[0..5] gyro bias stays zero (caller memset). Symmetric
	// ranges -> non-zero divisors on the host.
	le16(buf + 6, 2844);
	le16(buf + 8, -2844); // gyro pitch +/-
	le16(buf + 10, 2844);
	le16(buf + 12, -2844); // gyro yaw +/-
	le16(buf + 14, 2844);
	le16(buf + 16, -2844); // gyro roll +/-
	le16(buf + 18, 2844);
	le16(buf + 20, 2844); // gyro speed +/- (sum != 0)
	le16(buf + 22, 8192);
	le16(buf + 24, -8192); // accel X +/-
	le16(buf + 26, 8192);
	le16(buf + 28, -8192); // accel Y +/-
	le16(buf + 30, 8192);
	le16(buf + 32, -8192); // accel Z +/-
}

uint8_t swStick(int16_t v, bool invert)
{
	int32_t a = 0x80 + (invert ? -((int32_t)v >> 8) : ((int32_t)v >> 8));
	if (a < 0)
		a = 0;
	if (a > 255)
		a = 255;
	return (uint8_t)a;
}

// Pick whichever of the two sources is deflected further from center, keeping its sign. -32768 has no
// positive twin in int16, so clamp its magnitude to 32767 before comparing -- otherwise the negation
// overflows and a full-left stick would lose to anything.
static inline int16_t strongerAxis(int16_t a, int16_t b)
{
	int32_t ma = (a == -32768) ? 32767 : (a < 0 ? -(int32_t)a : (int32_t)a);
	int32_t mb = (b == -32768) ? 32767 : (b < 0 ? -(int32_t)b : (int32_t)b);
	return (ma >= mb) ? a : b;
}

void padStickBlend(uint32_t b, int16_t lpx, int16_t lpy, int16_t rpx,
		   int16_t rpy, int16_t *lx, int16_t *ly, int16_t *rx,
		   int16_t *ry)
{
	// pad index 0 = left pad, 1 = right pad; both share the same s16, center-0 coordinate space as the sticks
	const int16_t px[2] = { lpx, rpx };
	const int16_t py[2] = { lpy, rpy };
	const bool touch[2] = { (b & TB_LPADT) != 0, (b & TB_RPADT) != 0 };
	for (int pad = 0; pad < 2; pad++) {
		int16_t *sx, *sy;
		if (g_padStick[pad] == PS_LEFT) {
			sx = lx;
			sy = ly;
		} else if (g_padStick[pad] == PS_RIGHT) {
			sx = rx;
			sy = ry;
		} else
			continue;
		// An untouched pad contributes NOTHING rather than forcing center, so the physical
		// stick keeps working while the pad is idle. (No touch means no pad value that could
		// get stuck on the axis after a release.)
		if (!touch[pad])
			continue;
		// Both sources live: send whichever is pushed further, per axis, sign preserved.
		*sx = strongerAxis(*sx, px[pad]);
		*sy = strongerAxis(*sy, py[pad]);
	}
}

// Pad coords are s16 centered on 0 (+y = up, same as the sticks). A press this close to the middle is
// ambiguous between all four directions, so it is its own zone instead.
#define PAD_DPAD_DEADZONE 12288
// Soft-press thresholds in pad-pressure units (a firm press reads ~6000). Measured from native Steam's
// click haptics: it fires on the way up at ~2100 and on the way down at ~1200, so the gap is hysteresis.
#define PAD_PRESS_ON 2100
#define PAD_PRESS_OFF 1200

// Button code -> TB_* for a pad zone. The panel labels codes 9 and 10 as the Select side (Back / Minus /
// Create) and the Start side (Start / Plus / Options). TB_MENU and TB_VIEW are named backwards in triton.h
// (TB_MENU is Select, TB_VIEW is Start), so those two are mapped here to match the labels the user sees.
static uint32_t padZoneButton(uint8_t code)
{
	if (code == 9)
		return TB_MENU;
	if (code == 10)
		return TB_VIEW;
	return tritonFromCode(code);
}

uint8_t padPressUpdate(PadPress &st, bool hwClick, bool touched, int16_t x,
		       int16_t y, int16_t pressure, bool *edge)
{
	bool pressed = hwClick ||
		       (touched &&
			pressure >= (st.down ? PAD_PRESS_OFF : PAD_PRESS_ON));
	st.down = pressed;
	if (!pressed) {
		*edge = st.latch != 0;
		st.latch = 0;
		return 0;
	}
	*edge = false;
	if (!st.latch) {
		int32_t ax = x < 0 ? -(int32_t)x : x;
		int32_t ay = y < 0 ? -(int32_t)y : y;
		uint8_t zone =
			(ax < PAD_DPAD_DEADZONE && ay < PAD_DPAD_DEADZONE) ?
				PZ_CENTER :
			(ay >= ax) ? (y > 0 ? PZ_UP : PZ_DOWN) :
				     (x < 0 ? PZ_LEFT : PZ_RIGHT);
		st.latch = (uint8_t)(1 + zone);
		*edge = true;
	}
	return st.latch;
}

uint32_t padDpadApply(uint8_t slot, uint32_t b, int16_t lpx, int16_t lpy,
		      int16_t rpx, int16_t rpy, int16_t lpress, int16_t rpress)
{
	static const uint32_t CLICK[2] = { TB_LPADC, TB_RPADC };
	static const uint32_t TOUCH[2] = { TB_LPADT, TB_RPADT };
	static PadPress st[NSLOT][2] = {};
	const int16_t px[2] = { lpx, rpx };
	const int16_t py[2] = { lpy, rpy };
	const int16_t pr[2] = { lpress, rpress };

	if (slot >= NSLOT)
		return b;
	for (int pad = 0; pad < 2; pad++) {
		if (!g_padDpad[pad])
			continue;
		bool edge;
		uint8_t latch = padPressUpdate(st[slot][pad],
					       (b & CLICK[pad]) != 0,
					       (b & TOUCH[pad]) != 0, px[pad],
					       py[pad], pr[pad], &edge);
		b &= ~CLICK[pad];
		if (edge)
			padClickHaptic(slot, (uint8_t)pad);
		if (latch)
			b |= padZoneButton(g_padMap[pad][latch - 1]);
	}
	return b;
}

void slotSticks(uint8_t slot, int16_t *lx, int16_t *ly, int16_t *rx,
		int16_t *ry)
{
	const PuckInput &in = g_in[slot];
	*lx = in.lx;
	*ly = in.ly;
	*rx = in.rx;
	*ry = in.ry;
	padStickBlend(in.buttons, in.lpx, in.lpy, in.rpx, in.rpy, lx, ly, rx,
		      ry);
}

// Map Steam trackpad s16 coords into a 0..max axis (centered touch -> mid-range).
uint16_t padNormU16(int16_t v, uint16_t maxv)
{
	int32_t t = ((int32_t)v + 32768);
	if (t < 0)
		t = 0;
	if (t > 65535)
		t = 65535;
	return (uint16_t)((t * (int32_t)maxv) / 65535);
}
uint16_t touchHalfX(int16_t v, bool rightHalf)
{
	uint16_t halfMax = TOUCH_PAD_W / 2 - 1;
	uint16_t x = padNormU16(v, halfMax);
	return rightHalf ? (uint16_t)(TOUCH_PAD_W / 2 + x) : x;
}
uint16_t touchYInv(int16_t v, uint16_t height)
{
	uint16_t maxy = height - 1;
	return (uint16_t)(maxy - padNormU16(v, maxy));
}
void touchPackPoint(uint8_t *base, int finger, bool touch, uint16_t x,
		    uint16_t y)
{
	uint8_t *f = base + finger * 4;
	if (!touch) {
		f[0] = 0x80;
		f[1] = 0;
		f[2] = 0;
		f[3] = 0;
		return;
	}
	f[0] = (uint8_t)(finger & 0x7F);
	f[1] = (uint8_t)(x & 0xFF);
	f[2] = (uint8_t)(((x >> 8) & 0x0F) | ((y & 0x0F) << 4));
	f[3] = (uint8_t)((y >> 4) & 0xFF);
}
void touchPackPads(uint8_t *pts, bool lTouch, bool rTouch, uint16_t lx,
		   uint16_t ly, uint16_t rx, uint16_t ry)
{
	touchPackPoint(pts, 0, false, 0, 0);
	touchPackPoint(pts, 1, false, 0, 0);
	if (lTouch && rTouch) {
		touchPackPoint(pts, 0, true, lx, ly);
		touchPackPoint(pts, 1, true, rx, ry);
	} else if (lTouch) {
		touchPackPoint(pts, 0, true, lx, ly);
	} else if (rTouch) {
		touchPackPoint(pts, 0, true, rx, ry);
	}
}

struct TouchContactState {
	bool down;
	uint8_t id;
	uint8_t source;
	uint16_t x;
	uint16_t y;
};

static TouchContactState g_touchState[NSLOT][2] = {};

static void touchPackStatefulPoint(uint8_t stateSlot, uint8_t *base, int finger,
				   bool touch, uint8_t source, uint16_t x,
				   uint16_t y)
{
	if (stateSlot >= NSLOT || finger < 0 || finger > 1) {
		touchPackPoint(base, finger, touch, x, y);
		return;
	}
	TouchContactState &st = g_touchState[stateSlot][finger];
	if (touch) {
		if (!st.down || st.source != source) {
			st.id = (uint8_t)((st.id + 1u) & 0x7Fu);
			st.source = source;
		}
		st.down = true;
		st.x = x;
		st.y = y;
	} else if (st.down) {
		st.down = false;
	}
	uint8_t *f = base + finger * 4;
	f[0] = (uint8_t)(st.id | (st.down ? 0x00u : 0x80u));
	f[1] = (uint8_t)(st.x & 0xFF);
	f[2] = (uint8_t)(((st.x >> 8) & 0x0F) | ((st.y & 0x0F) << 4));
	f[3] = (uint8_t)((st.y >> 4) & 0xFF);
}

void touchPackPadsStateful(uint8_t stateSlot, uint8_t *pts, bool lTouch,
			   bool rTouch, uint16_t lx, uint16_t ly, uint16_t rx,
			   uint16_t ry)
{
	if (lTouch && rTouch) {
		touchPackStatefulPoint(stateSlot, pts, 0, true, 1, lx, ly);
		touchPackStatefulPoint(stateSlot, pts, 1, true, 2, rx, ry);
	} else if (lTouch) {
		touchPackStatefulPoint(stateSlot, pts, 0, true, 1, lx, ly);
		touchPackStatefulPoint(stateSlot, pts, 1, false, 0, 0, 0);
	} else if (rTouch) {
		touchPackStatefulPoint(stateSlot, pts, 0, true, 2, rx, ry);
		touchPackStatefulPoint(stateSlot, pts, 1, false, 0, 0, 0);
	} else {
		touchPackStatefulPoint(stateSlot, pts, 0, false, 0, 0, 0);
		touchPackStatefulPoint(stateSlot, pts, 1, false, 0, 0, 0);
	}
}

void steamPadsToTouch(uint32_t b, uint16_t touchH, int16_t lpx, int16_t lpy,
		      int16_t rpx, int16_t rpy, uint16_t *lx, uint16_t *ly,
		      uint16_t *rx, uint16_t *ry)
{
	bool lt = (b & TB_LPADT) || (b & TB_LPADC),
	     rt = (b & TB_RPADT) || (b & TB_RPADC);
	*lx = touchHalfX(lpx, false);
	*ly = touchYInv(lpy, touchH);
	*rx = touchHalfX(rpx, true);
	*ry = touchYInv(rpy, touchH);
	if (lt && !(b & TB_LPADT)) {
		*lx = TOUCH_PAD_W / 4;
		*ly = touchH / 2;
	}
	if (rt && !(b & TB_RPADT)) {
		*rx = TOUCH_PAD_W / 4 * 3;
		*ry = touchH / 2;
	}
}

// Map g_back[] paddle code -> Steam button flags (same codes as codeToXB / codeToSwitch).
static void psOrBackCode(uint32_t *b, uint8_t c)
{
	switch (c) {
	case 1:
		*b |= TB_A;
		break;
	case 2:
		*b |= TB_B;
		break;
	case 3:
		*b |= TB_X;
		break;
	case 4:
		*b |= TB_Y;
		break;
	case 5:
		*b |= TB_LB;
		break;
	case 6:
		*b |= TB_RB;
		break;
	case 7:
		*b |= TB_L3;
		break;
	case 8:
		*b |= TB_R3;
		break;
	case 9:
		*b |= TB_VIEW;
		break;
	case 10:
		*b |= TB_MENU;
		break;
	case 11:
		*b |= TB_STEAM;
		break;
	case 12:
		*b |= TB_DUP;
		break;
	case 13:
		*b |= TB_DDN;
		break;
	case 14:
		*b |= TB_DLF;
		break;
	case 15:
		*b |= TB_DRT;
		break;
	case 16:
		*b |= TB_TOUCH;
		break;
	case 17:
		*b |= TB_MUTE;
		break;
	case 19:
		*b |= TB_L2; // left trigger (L2)
		break;
	case 20:
		*b |= TB_R2; // right trigger (R2)
		break;
	default:
		break;
	}
}
uint32_t psButtonsFromSteam(uint32_t raw)
{
	uint32_t b = raw;
	if (g_qamMap && (b & TB_QAM)) {
		b &= ~(uint32_t)TB_QAM;
		psOrBackCode(&b, g_qamMap);
	}
	if ((b & CHORD_BACK4) == CHORD_BACK4)
		b &= ~(uint32_t)(TB_A | TB_B | TB_X | TB_Y | TB_DUP | TB_DDN |
				 TB_DLF | TB_DRT);
	if (b & TB_L4)
		psOrBackCode(&b, g_back[0]);
	if (b & TB_R4)
		psOrBackCode(&b, g_back[1]);
	if (b & TB_L5)
		psOrBackCode(&b, g_back[2]);
	if (b & TB_R5)
		psOrBackCode(&b, g_back[3]);
	return b;
}
// DualSense / DS4 buttons[1]: L1..R3, Create(Share), Options(Start). The analog trigger values come from
// the per-slot `g_in[slot]` (pass lt/rt explicitly so a single shoulder byte never leaks across slots).
uint8_t psShouldersByte(uint32_t b, uint8_t lt, uint8_t rt)
{
	return ((b & TB_LB) ? 0x01 : 0) | ((b & TB_RB) ? 0x02 : 0) |
	       ((lt > SW_TRIG_ON || (b & 0x8000000u)) ? 0x04 : 0) |
	       ((rt > SW_TRIG_ON || (b & 0x800000u)) ? 0x08 : 0) |
	       // 0x10 = Create/Share, 0x20 = Options; TB_MENU/TB_VIEW are the
	       // Select/Start-side buttons respectively (see triton.h)
	       ((b & TB_MENU) ? 0x10 : 0) | ((b & TB_VIEW) ? 0x20 : 0) |
	       ((b & TB_L3) ? 0x40 : 0) | ((b & TB_R3) ? 0x80 : 0);
}
uint8_t psHatNibble(uint32_t b)
{
	bool u = b & TB_DUP, d = b & TB_DDN, l = b & TB_DLF, r = b & TB_DRT;
	if (u && r)
		return 1;
	if (r && d)
		return 3;
	if (d && l)
		return 5;
	if (l && u)
		return 7;
	if (u)
		return 0;
	if (r)
		return 2;
	if (d)
		return 4;
	if (l)
		return 6;
	return 8;
}
uint8_t psFaceNibble(uint32_t b)
{
	uint8_t f = 0;
	if (g_abSwap) {
		if (b & TB_A)
			f |= 0x40;
		if (b & TB_B)
			f |= 0x20;
		if (b & TB_X)
			f |= 0x80;
		if (b & TB_Y)
			f |= 0x10;
	} else {
		if (b & TB_A)
			f |= 0x20;
		if (b & TB_B)
			f |= 0x40;
		if (b & TB_X)
			f |= 0x10;
		if (b & TB_Y)
			f |= 0x80;
	}
	return f;
}
