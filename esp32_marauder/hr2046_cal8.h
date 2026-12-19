// 8-point piecewise-linear HR2046 bit-bang touch calibration (320x480)
#pragma once
#include <Preferences.h>
#include <math.h>

#ifndef HR2046_CS
  #define HR2046_CS  21
#endif
#ifndef HR2046_CLK
  #define HR2046_CLK 47
#endif
#ifndef HR2046_DIN
  #define HR2046_DIN 48
#endif
#ifndef HR2046_DO
  #define HR2046_DO  38
#endif

#define HR2046_Z_MIN   35
#define HR2046_Z_MAX 2000
#define HR2046_CAL_VER  2
#define HR2046_CAL_M   25

struct HR2046Cal8 {
  bool valid = false;
  bool swapXY = false;
  int32_t margin = HR2046_CAL_M;
  int32_t w = 320;
  int32_t h = 480;
  int32_t ty[4] = {25, 168, 312, 455};
  int32_t hL[4] = {60, 60, 60, 60};
  int32_t hR[4] = {1935, 1935, 1935, 1935};
  int32_t vR[4] = {1915, 1285, 655, 25};
};

static HR2046Cal8 hr2046Cal;

static uint16_t hr2046Transfer(uint8_t cmd) {
  for (int i = 7; i >= 0; i--) {
    digitalWrite(HR2046_DIN, (cmd >> i) & 1);
    digitalWrite(HR2046_CLK, HIGH);
    delayMicroseconds(2);
    digitalWrite(HR2046_CLK, LOW);
    delayMicroseconds(2);
  }
  digitalWrite(HR2046_DIN, LOW);

  uint16_t val = 0;
  for (int i = 0; i < 12; i++) {
    val <<= 1;
    digitalWrite(HR2046_CLK, HIGH);
    delayMicroseconds(2);
    if (digitalRead(HR2046_DO)) val |= 1;
    digitalWrite(HR2046_CLK, LOW);
    delayMicroseconds(2);
  }
  for (int i = 0; i < 4; i++) {
    digitalWrite(HR2046_CLK, HIGH);
    delayMicroseconds(2);
    digitalWrite(HR2046_CLK, LOW);
    delayMicroseconds(2);
  }
  return val;
}

static void hr2046Begin() {
  pinMode(HR2046_CS, OUTPUT);  digitalWrite(HR2046_CS, HIGH);
  pinMode(HR2046_CLK, OUTPUT); digitalWrite(HR2046_CLK, LOW);
  pinMode(HR2046_DIN, OUTPUT); digitalWrite(HR2046_DIN, LOW);
  pinMode(HR2046_DO, INPUT);
}

static bool hr2046ReadRaw(int &rawX, int &rawY, int *outZ = nullptr) {
  digitalWrite(HR2046_CS, LOW);
  delayMicroseconds(5);

  int z1 = hr2046Transfer(0xB1);
  if (z1 < HR2046_Z_MIN || z1 > HR2046_Z_MAX) {
    digitalWrite(HR2046_CS, HIGH);
    return false;
  }

  long sumX = 0, sumY = 0;
  constexpr int SAMPLES = 4;
  for (int i = 0; i < SAMPLES; i++) {
    sumX += hr2046Transfer(0xD0);
    sumY += hr2046Transfer(0x90);
  }
  hr2046Transfer(0x00);
  digitalWrite(HR2046_CS, HIGH);

  int rx = sumX / SAMPLES;
  int ry = sumY / SAMPLES;
  if (rx < 15 || ry < 15 || rx > 2040 || ry > 2040) return false;

  rawX = rx;
  rawY = ry;
  if (outZ) *outZ = z1;
  return true;
}

static bool hr2046Read(TFT_eSPI &disp, uint16_t *screenX, uint16_t *screenY) {
  int rawX = 0, rawY = 0;
  if (!hr2046ReadRaw(rawX, rawY)) return false;

  int W = disp.width();
  int H = disp.height();
  int maxW = max(1, W - 1);
  int maxH = max(1, H - 1);

  int srcX = hr2046Cal.swapXY ? rawY : rawX;
  int srcY = hr2046Cal.swapXY ? rawX : rawY;

  // Piecewise-linear vertical band selection (works for increasing or decreasing raw Y)
  bool vInc = (hr2046Cal.vR[3] > hr2046Cal.vR[0]);
  int seg = 0;
  if (vInc) {
    if (srcY <= hr2046Cal.vR[1]) seg = 0;
    else if (srcY <= hr2046Cal.vR[2]) seg = 1;
    else seg = 2;
  } else {
    if (srcY >= hr2046Cal.vR[1]) seg = 0;
    else if (srcY >= hr2046Cal.vR[2]) seg = 1;
    else seg = 2;
  }

  float dv = (float)(hr2046Cal.vR[seg + 1] - hr2046Cal.vR[seg]);
  if (fabsf(dv) < 10.0f) {
    dv = (float)(hr2046Cal.vR[3] - hr2046Cal.vR[0]);
    if (fabsf(dv) < 10.0f) return false;
    float tAll = (float)(srcY - hr2046Cal.vR[0]) / dv;
    float syAll = hr2046Cal.ty[0] + tAll * (float)(hr2046Cal.ty[3] - hr2046Cal.ty[0]);
    float xL = (float)hr2046Cal.hL[0];
    float xR = (float)hr2046Cal.hR[0];
    if (fabsf(xR - xL) < 10.0f) return false;
    float tx = (float)(srcX - xL) / (xR - xL);
    float sxAll = hr2046Cal.margin + tx * (float)(hr2046Cal.w - 2 * hr2046Cal.margin);
    *screenX = (uint16_t)constrain((int)lroundf(sxAll), 0, maxW);
    *screenY = (uint16_t)constrain((int)lroundf(syAll), 0, maxH);
    return true;
  }

  float t = (float)(srcY - hr2046Cal.vR[seg]) / dv;
  float sy = hr2046Cal.ty[seg] + t * (float)(hr2046Cal.ty[seg + 1] - hr2046Cal.ty[seg]);

  // Clamp tSeg inside the band so edge extrapolation doesn't skew X
  float tSeg = t;
  if (tSeg < 0.0f) tSeg = 0.0f;
  if (tSeg > 1.0f) tSeg = 1.0f;

  float xL = hr2046Cal.hL[seg] + tSeg * (float)(hr2046Cal.hL[seg + 1] - hr2046Cal.hL[seg]);
  float xR = hr2046Cal.hR[seg] + tSeg * (float)(hr2046Cal.hR[seg + 1] - hr2046Cal.hR[seg]);
  if (fabsf(xR - xL) < 10.0f) return false;

  float tx = (float)(srcX - xL) / (xR - xL);
  float sx = hr2046Cal.margin + tx * (float)(hr2046Cal.w - 2 * hr2046Cal.margin);

  *screenX = (uint16_t)constrain((int)lroundf(sx), 0, maxW);
  *screenY = (uint16_t)constrain((int)lroundf(sy), 0, maxH);
  return true;
}

static bool hr2046LoadCal() {
  Preferences p;
  p.begin("hr2046_m", true);
  int ver = p.getInt("ver", 0);
  bool ok = (ver == HR2046_CAL_VER) && p.getBool("ok", false);
  if (ok) {
    hr2046Cal.valid = true;
    hr2046Cal.swapXY = p.getBool("swap", false);
    hr2046Cal.margin = p.getInt("m", HR2046_CAL_M);
    hr2046Cal.w = p.getInt("w", 320);
    hr2046Cal.h = p.getInt("h", 480);
    if (p.getBytesLength("ty") == sizeof(hr2046Cal.ty)) p.getBytes("ty", hr2046Cal.ty, sizeof(hr2046Cal.ty));
    if (p.getBytesLength("hL") == sizeof(hr2046Cal.hL)) p.getBytes("hL", hr2046Cal.hL, sizeof(hr2046Cal.hL));
    if (p.getBytesLength("hR") == sizeof(hr2046Cal.hR)) p.getBytes("hR", hr2046Cal.hR, sizeof(hr2046Cal.hR));
    if (p.getBytesLength("vR") == sizeof(hr2046Cal.vR)) p.getBytes("vR", hr2046Cal.vR, sizeof(hr2046Cal.vR));
  }
  p.end();
  return ok;
}

static void hr2046SaveCal() {
  Preferences p;
  p.begin("hr2046_m", false);
  p.putInt("ver", HR2046_CAL_VER);
  p.putBool("ok", true);
  p.putBool("swap", hr2046Cal.swapXY);
  p.putInt("m", hr2046Cal.margin);
  p.putInt("w", hr2046Cal.w);
  p.putInt("h", hr2046Cal.h);
  p.putBytes("ty", hr2046Cal.ty, sizeof(hr2046Cal.ty));
  p.putBytes("hL", hr2046Cal.hL, sizeof(hr2046Cal.hL));
  p.putBytes("hR", hr2046Cal.hR, sizeof(hr2046Cal.hR));
  p.putBytes("vR", hr2046Cal.vR, sizeof(hr2046Cal.vR));
  p.end();
}

static void hr2046DrawCross(TFT_eSPI &disp, int x, int y, uint16_t color) {
  disp.drawCircle(x, y, 13, color);
  disp.drawCircle(x, y, 8, color);
  disp.fillCircle(x, y, 2, color);
  disp.drawLine(x - 19, y, x + 19, y, color);
  disp.drawLine(x, y - 19, x, y + 19, color);
}

static void hr2046RunCal(TFT_eSPI &disp) {
  const int W = disp.width();
  const int H = disp.height();
  const int M = HR2046_CAL_M;
  const int y0 = M;
  const int y3 = H - M;
  const int y1 = y0 + (y3 - y0) / 3;
  const int y2 = y0 + (2 * (y3 - y0)) / 3;

  const int tx[8] = {M, W - M, M, W - M, M, W - M, M, W - M};
  const int ty[8] = {y0, y0, y1, y1, y2, y2, y3, y3};
  const char *labels[8] = {
    "1/8 TOP-LEFT",
    "2/8 TOP-RIGHT",
    "3/8 MID-UP LEFT",
    "4/8 MID-UP RIGHT",
    "5/8 MID-DN LEFT",
    "6/8 MID-DN RIGHT",
    "7/8 BOT-LEFT",
    "8/8 BOT-RIGHT"
  };

  int rawPX[8] = {0}, rawPY[8] = {0};

  for (int i = 0; i < 8; i++) {
    disp.fillScreen(TFT_BLACK);
    disp.setFreeFont(NULL);
    disp.setTextColor(TFT_WHITE, TFT_BLACK);
    disp.setTextSize(2);
    disp.drawCentreString("8-POINT TOUCH CAL", W / 2, H / 2 - 24, 1);
    disp.setTextColor(TFT_YELLOW, TFT_BLACK);
    disp.drawCentreString(labels[i], W / 2, H / 2 + 4, 1);
    disp.setTextSize(1);
    disp.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    disp.drawCentreString("Hold stylus on red target", W / 2, H / 2 + 30, 1);

    // Draw faint dots for already completed points
    for (int j = 0; j < i; j++) {
      disp.fillCircle(tx[j], ty[j], 3, TFT_DARKGREEN);
    }
    hr2046DrawCross(disp, tx[i], ty[i], TFT_RED);

    int rx = 0, ry = 0, z1 = 0;
    while (hr2046ReadRaw(rx, ry, &z1)) delay(20);

    // Discard first 2 unstable bounce samples, then average 8 clean samples
    int discard = 0;
    long sumX = 0, sumY = 0;
    int got = 0;
    while (got < 8) {
      if (hr2046ReadRaw(rx, ry, &z1)) {
        if (discard < 2) {
          discard++;
          delay(20);
        } else {
          sumX += rx;
          sumY += ry;
          got++;
          delay(25);
        }
      } else {
        discard = 0;
        sumX = 0;
        sumY = 0;
        got = 0;
        delay(15);
      }
    }

    rawPX[i] = sumX / got;
    rawPY[i] = sumY / got;
    hr2046DrawCross(disp, tx[i], ty[i], TFT_GREEN);
    while (hr2046ReadRaw(rx, ry, &z1)) delay(20);
    delay(180);
  }

  // Robustly detect axis swap across all 4 left-right pairs
  long dxSum = 0, dySum = 0;
  for (int r = 0; r < 4; r++) {
    dxSum += abs(rawPX[2 * r + 1] - rawPX[2 * r]);
    dySum += abs(rawPY[2 * r + 1] - rawPY[2 * r]);
  }
  hr2046Cal.swapXY = (dySum > dxSum);
  hr2046Cal.margin = M;
  hr2046Cal.w = W;
  hr2046Cal.h = H;
  hr2046Cal.ty[0] = y0;
  hr2046Cal.ty[1] = y1;
  hr2046Cal.ty[2] = y2;
  hr2046Cal.ty[3] = y3;

  for (int r = 0; r < 4; r++) {
    int iL = 2 * r;
    int iR = 2 * r + 1;
    if (hr2046Cal.swapXY) {
      hr2046Cal.hL[r] = rawPY[iL];
      hr2046Cal.hR[r] = rawPY[iR];
      hr2046Cal.vR[r] = (rawPX[iL] + rawPX[iR]) / 2;
    } else {
      hr2046Cal.hL[r] = rawPX[iL];
      hr2046Cal.hR[r] = rawPX[iR];
      hr2046Cal.vR[r] = (rawPY[iL] + rawPY[iR]) / 2;
    }
  }

  hr2046Cal.valid = true;
  hr2046SaveCal();

  disp.fillScreen(TFT_BLACK);
  disp.setFreeFont(NULL);
  disp.setTextColor(TFT_GREEN, TFT_BLACK);
  disp.setTextSize(2);
  disp.drawCentreString("8-PT CAL SAVED!", W / 2, H / 2 - 10, 1);
  delay(700);
}
