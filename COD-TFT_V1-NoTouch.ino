/*
 * ESP32 + RD-03D (24 GHz) + ILI9341 240x320 (v2 - bez dotyku, rezim AUTO)
 *
 * - RD-03D: UART 256000 8N1, frame AA FF 03 00 [3 x 8 B] 55 CC (30 B)
 * - Radar sa kresli ako vysec +-60 st., senzor je dole v strede
 * - Rezimy: predvolene AUTO (plynula hysteréza), pripadne cez Serial:
 *     'a' = AUTO, '1' = 2m, '2' = 4m, '3' = 6m, '4' = 8m
 *     'c' = CSV log zap/vyp, 'm' = odoslat multi-target prikaz
 * - Staticke ciele: drzime "ghost" posledne polohy HOLD_MS
 *
 * Diakritika sa v bitmapovych fontoch TFT_eSPI nezobrazi -> ASCII texty.
 */
#include <Arduino.h>
#include <TFT_eSPI.h>
#include <math.h>

// ======================= KONFIGURACIA =======================
#define DEBUG_RAW         0   // 1 = vypis surovych 30B ramcov na Serial
#define RADAR_AUTO_MULTI  1   // posla prikaz "multi-target" po starte / po obnoveni signalu

static constexpr int      RADAR_RX_PIN = 16;   // ESP32 RX2 <- RD-03D TX
static constexpr int      RADAR_TX_PIN = 17;   // ESP32 TX2 -> RD-03D RX
static constexpr uint32_t RADAR_BAUD   = 256000;

static constexpr float    SENSOR_MAX_M       = 8.0f;
static constexpr float    FOV_HALF_DEG       = 60.0f;
#define MIRROR_X 0   // 1 = zrkadlovo podla X
static constexpr uint32_t HOLD_MS            = 3000;   // ako dlho drzat "ghost" po strate ciela
static constexpr uint32_t SIGNAL_TIMEOUT_MS  = 3000;
static constexpr float    GATE_LIVE_MM       = 1200.f; // max. vzdialenost pre priradenie k aktivnemu tracku
static constexpr float    GATE_GHOST_MM      = 900.f;  // ... k ghostu
static constexpr float    TAU_POS_S          = 0.08f;  // casova konstanta filtra polohy [s]
static constexpr float    TAU_VEL_S          = 0.25f;  // casova konstanta filtra rychlosti [s]
static constexpr float    ARROW_ON_MMS       = 300.f;  // sipka smeru sa zapne nad 0.30 m/s
static constexpr float    ARROW_OFF_MMS      = 150.f;  // ... vypne pod 0.15 m/s (hysterezia)
static constexpr uint32_t FRAME_MS           = 33;     // ~30 FPS vykreslovanie

// Layout (landscape 320x240)
static constexpr int   SCR_W = 320, SCR_H = 240, BAR_H = 44;
static constexpr int   SPR_W = SCR_W, SPR_H = SCR_H - BAR_H;   // 320x196
static constexpr int   OX = SPR_W / 2, OY = SPR_H - 3;         // poloha senzora v sprite
static constexpr float R_PX = 188.f;                           // polomer radaru v px

static constexpr int      MAX_TARGETS   = 3;
static constexpr int      TRAIL_N       = 24;     // dlzka cesticky (bodov)
static constexpr uint32_t TRAIL_STEP_MS = 150;    // odstup bodov (~3.6 s historie)

// Farba kazdeho ciela (T1 cervena, T2 modra, T3 purpurova)
static const uint8_t TCOL[MAX_TARGETS][3] = {
  {255,  60,  60},
  { 70, 140, 255},
  {255,  70, 220}
};

// ======================= DATOVE STRUKTURY =======================
struct RawTarget {
  int16_t  x, y, speed;
  uint16_t res;
  bool     valid;
};

struct Track {
  bool     active = false;   // live alebo ghost
  bool     live   = false;   // aktualne hlaseny radarom
  bool     arrow  = false;   // sipka smeru (s hysterezou)
  float    x = 0, y = 0;     // filtrovana poloha [mm]
  float    dx = 0, dy = 0;   // zobrazovana poloha [mm]
  float    vx = 0, vy = 0;   // rychlost [mm/s]
  uint32_t lastSeen = 0, lastUpdate = 0, lastTrail = 0;
  float    tx[TRAIL_N] = {0}, ty[TRAIL_N] = {0};
  uint8_t  th = 0, tn = 0;
};

// ======================= GLOBALY =======================
TFT_eSPI    tft;
TFT_eSprite spr(&tft);

static Track tracks[MAX_TARGETS];

static const uint8_t HDR[4]        = {0xAA, 0xFF, 0x03, 0x00};
static const uint8_t CMD_MULTI[12] = {0xFD,0xFC,0xFB,0xFA,0x02,0x00,0x90,0x00,0x04,0x03,0x02,0x01};

static uint8_t  rxBuf[30];
static uint8_t  rxIdx = 0;
static uint32_t framesOk = 0, framesBad = 0, lastFrameMs = 0;
static bool     signalOk = false;
static bool     csvLog   = false;

// Range stav - predvolene AUTO
static const float FIXED_M[4]   = {2.f, 4.f, 6.f, 8.f};
static const float AUTO_STEPS[] = {1.f, 2.f, 3.f, 4.f, 5.f, 6.f, 8.f};
static bool     autoMode     = true;
static uint8_t  fixedIdx     = 1;
static float    rangeTargetM = 4.f, rangeDispM = 4.f;
static uint32_t shrinkSince  = 0, noTargetSince = 0;
static bool     barDirty     = true;

// ======================= POMOCNE FUNKCIE =======================
static inline uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

static inline float deg2rad(float d) {
  return d * 0.01745329252f;
}

static uint16_t colT(int i, float f) {
  f = fminf(fmaxf(f, 0.f), 1.f);
  return rgb((uint8_t)(TCOL[i][0] * f), (uint8_t)(TCOL[i][1] * f), (uint8_t)(TCOL[i][2] * f));
}

static uint16_t colTL(int i) {
  return rgb((uint8_t)(TCOL[i][0] + (255 - TCOL[i][0]) * 0.55f),
             (uint8_t)(TCOL[i][1] + (255 - TCOL[i][1]) * 0.55f),
             (uint8_t)(TCOL[i][2] + (255 - TCOL[i][2]) * 0.55f));
}

// ======================= RADAR =======================
static int16_t signMag(uint8_t lo, uint8_t hi) {
  uint16_t r = lo | (hi << 8);
  int16_t  m = r & 0x7FFF;
  return (r & 0x8000) ? m : -m;
}

static void spawnTrackIdx(int slot, const RawTarget& r, uint32_t now) {
  Track& k = tracks[slot];
  k.x = k.dx = r.x;
  k.y = k.dy = r.y;
  k.vx = k.vy = 0;
  k.tn = 0;
  k.th = 0;
  k.lastTrail = 0;
  k.active = true;
  k.live = true;
  k.arrow = false;
  k.lastSeen = k.lastUpdate = now;
}

static void updateTrackIdx(int slot, const RawTarget& r, uint32_t now) {
  Track& k = tracks[slot];
  float dt = (now - k.lastUpdate) / 1000.f;
  if (dt < 0.02f) dt = 0.02f;
  if (dt > 0.5f)  dt = 0.5f;
  float px = k.x, py = k.y;
  float a = 1.f - expf(-dt / TAU_POS_S);
  k.x += a * (r.x - k.x);
  k.y += a * (r.y - k.y);
  if (k.live) {
    float b = 1.f - expf(-dt / TAU_VEL_S);
    k.vx += b * ((k.x - px) / dt - k.vx);
    k.vy += b * ((k.y - py) / dt - k.vy);
  } else {
    k.vx = k.vy = 0;
    k.arrow = false;
  }
  k.live = true;
  k.lastSeen = k.lastUpdate = now;
}

static void onFrame(const RawTarget* t, uint32_t now) {
  int  inIdx[MAX_TARGETS], nIn = 0;
  for (int i = 0; i < MAX_TARGETS; i++) if (t[i].valid) inIdx[nIn++] = i;
  bool tUsed[MAX_TARGETS] = {false, false, false};
  bool kUsed[MAX_TARGETS] = {false, false, false};

  for (;;) {
    float best = 1e9f; int bk = -1, bj = -1;
    for (int k = 0; k < MAX_TARGETS; k++) {
      if (!tracks[k].active || kUsed[k]) continue;
      float gate = tracks[k].live ? GATE_LIVE_MM : GATE_GHOST_MM;
      for (int j = 0; j < nIn; j++) {
        if (tUsed[j]) continue;
        float d = hypotf(t[inIdx[j]].x - tracks[k].x, t[inIdx[j]].y - tracks[k].y);
        if (d < gate && d < best) { best = d; bk = k; bj = j; }
      }
    }
    if (bk < 0) break;
    kUsed[bk] = true; tUsed[bj] = true;
    updateTrackIdx(bk, t[inIdx[bj]], now);
  }

  for (int j = 0; j < nIn; j++) {
    if (tUsed[j]) continue;
    int slot = -1;
    for (int k = 0; k < MAX_TARGETS; k++) if (!tracks[k].active) { slot = k; break; }
    if (slot < 0) {
      uint32_t oldest = 0xFFFFFFFFu;
      for (int k = 0; k < MAX_TARGETS; k++)
        if (!tracks[k].live && tracks[k].lastSeen < oldest) { oldest = tracks[k].lastSeen; slot = k; }
    }
    if (slot < 0) continue;
    spawnTrackIdx(slot, t[inIdx[j]], now);
    kUsed[slot] = true;
  }

  for (int k = 0; k < MAX_TARGETS; k++)
    if (!kUsed[k]) { tracks[k].live = false; tracks[k].vx = tracks[k].vy = 0; }
}

static void radarDecode(const uint8_t* f) {
  RawTarget t[MAX_TARGETS];
  for (int i = 0; i < MAX_TARGETS; i++) {
    const uint8_t* p = f + 4 + i * 8;
    uint16_t rx = p[0] | (p[1] << 8), ry = p[2] | (p[3] << 8);
    uint16_t rs = p[4] | (p[5] << 8), rr = p[6] | (p[7] << 8);
#if MIRROR_X
    t[i].x = -signMag(p[0], p[1]);
#else
    t[i].x = signMag(p[0], p[1]);
#endif
    t[i].y = signMag(p[2], p[3]);
    t[i].speed = signMag(p[4], p[5]);
    t[i].res = rr;
    bool empty = (rx | ry | rs | rr) == 0;
    t[i].valid = !empty && t[i].y > 0 && t[i].y <= 9000 && abs(t[i].x) <= 9000;
  }
#if DEBUG_RAW
  for (int i = 0; i < 30; i++) Serial.printf("%02X ", f[i]);
  Serial.println();
#endif
  uint32_t nowMs = millis();
  if (csvLog) {
    for (int i = 0; i < MAX_TARGETS; i++)
      if (t[i].valid)
        Serial.printf("%lu,%d,%d,%d,%d,%u\n", (unsigned long)nowMs, i + 1,
                      t[i].x, t[i].y, t[i].speed, (unsigned)t[i].res);
  }
  framesOk++;
  lastFrameMs = nowMs;
  onFrame(t, nowMs);
}

static void radarFeed(uint8_t b) {
  if (rxIdx < 4) {
    if (b == HDR[rxIdx])      rxBuf[rxIdx++] = b;
    else if (b == HDR[0])   { rxBuf[0] = b; rxIdx = 1; }
    else                      rxIdx = 0;
    return;
  }
  rxBuf[rxIdx++] = b;
  if (rxIdx >= 30) {
    rxIdx = 0;
    if (rxBuf[28] == 0x55 && rxBuf[29] == 0xCC) {
      radarDecode(rxBuf);
    } else {
      framesBad++;
      uint8_t tmp[29];
      memcpy(tmp, rxBuf + 1, 29);
      for (int i = 0; i < 29; i++) {
        if (tmp[i] == 0xAA) { for (int j = i; j < 29; j++) radarFeed(tmp[j]); break; }
      }
    }
  }
}

static void radarSendMulti() {
  Serial2.write(CMD_MULTI, sizeof(CMD_MULTI));
  Serial2.flush();
}

// ======================= TRACKER / RANGE =======================
static void updateTracks(uint32_t now, float dt) {
  float f = 1.f - expf(-dt / 0.07f);
  for (int i = 0; i < MAX_TARGETS; i++) {
    Track& k = tracks[i];
    if (!k.active) continue;
    if (!signalOk) k.live = false;
    float sp = hypotf(k.vx, k.vy);
    if (!k.live)                k.arrow = false;
    else if (k.arrow)           { if (sp < ARROW_OFF_MMS) k.arrow = false; }
    else if (sp > ARROW_ON_MMS) k.arrow = true;
    k.dx += (k.x - k.dx) * f;
    k.dy += (k.y - k.dy) * f;
    if (k.live && now - k.lastTrail > TRAIL_STEP_MS) {
      k.lastTrail = now;
      k.tx[k.th] = k.dx; k.ty[k.th] = k.dy;
      k.th = (k.th + 1) % TRAIL_N;
      if (k.tn < TRAIL_N) k.tn++;
    }
    if (!k.live && now - k.lastSeen > HOLD_MS) { k.active = false; k.tn = 0; }
  }
}

static void updateRange(uint32_t now, float dt) {
  if (!autoMode) {
    rangeTargetM = FIXED_M[fixedIdx];
  } else {
    float far = 0; bool any = false;
    for (int i = 0; i < MAX_TARGETS; i++) {
      if (!tracks[i].active) continue;
      any = true;
      far = fmaxf(far, hypotf(tracks[i].dx, tracks[i].dy) / 1000.f);
    }
    float desired = rangeTargetM;
    if (any) {
      noTargetSince = 0;
      float need = far * 1.2f + 0.2f;
      desired = AUTO_STEPS[sizeof(AUTO_STEPS) / sizeof(float) - 1];
      for (float s : AUTO_STEPS) if (s >= need) { desired = s; break; }
    } else {
      if (!noTargetSince) noTargetSince = now;
      if (now - noTargetSince > 8000) desired = 4.f;
    }
    if (desired > rangeTargetM) {
      rangeTargetM = desired;
      shrinkSince = 0;
    } else if (desired < rangeTargetM) {
      if (!shrinkSince) shrinkSince = now;
      else if (now - shrinkSince > 2500) { rangeTargetM = desired; shrinkSince = 0; }
    } else {
      shrinkSince = 0;
    }
  }
  if (rangeTargetM > SENSOR_MAX_M) rangeTargetM = SENSOR_MAX_M;
  rangeDispM += (rangeTargetM - rangeDispM) * (1.f - expf(-dt / 0.15f));
}

// ======================= KRESLENIE =======================
static void secPt(float aDeg, float rad, int& x, int& y) {
  float a = deg2rad(aDeg);
  x = OX + (int)lroundf(sinf(a) * rad);
  y = OY - (int)lroundf(cosf(a) * rad);
}

static void fillSector(float a0, float a1, float rad, uint16_t col) {
  int n = (int)ceilf(fabsf(a1 - a0) / 4.f);
  if (n < 1) n = 1;
  float st = (a1 - a0) / n;
  for (int i = 0; i < n; i++) {
    int x1, y1, x2, y2;
    secPt(a0 + st * i, rad, x1, y1);
    secPt(a0 + st * (i + 1), rad, x2, y2);
    spr.fillTriangle(OX, OY, x1, y1, x2, y2, col);
  }
}

static void drawArc(float rad, uint16_t col) {
  int px, py, qx, qy;
  secPt(-FOV_HALF_DEG, rad, px, py);
  for (int i = 1; i <= 30; i++) {
    secPt(-FOV_HALF_DEG + i * (2 * FOV_HALF_DEG / 30.f), rad, qx, qy);
    spr.drawLine(px, py, qx, qy, col);
    px = qx; py = qy;
  }
}

static void drawBackground(float rng, uint32_t now) {
  spr.fillSprite(TFT_BLACK);
  fillSector(-FOV_HALF_DEG, FOV_HALF_DEG, R_PX + 1, rgb(0, 14, 4));

  const float period = 2600.f;
  float ph  = (now % (uint32_t)(2 * period)) / period;
  float pos = ph <= 1.f ? ph : 2.f - ph;
  float dir = ph <= 1.f ? 1.f : -1.f;
  float a   = -FOV_HALF_DEG + 2 * FOV_HALF_DEG * pos;
  const int N = 14;
  for (int k = N - 1; k >= 0; k--) {
    float a0 = fminf(fmaxf(a - dir * k * 2.f,       -FOV_HALF_DEG), FOV_HALF_DEG);
    float a1 = fminf(fmaxf(a - dir * (k + 1) * 2.f, -FOV_HALF_DEG), FOV_HALF_DEG);
    if (a0 == a1) continue;
    fillSector(a0, a1, R_PX, rgb(0, 70 * (N - k) / N, 10));
  }
  int sx, sy; secPt(a, R_PX, sx, sy);
  spr.drawLine(OX, OY, sx, sy, rgb(0, 255, 80));

  float step = rng <= 2.5f ? 0.5f : (rng <= 5.f ? 1.f : 2.f);
  spr.setTextDatum(TL_DATUM);
  spr.setTextColor(rgb(0, 150, 60));
  char buf[12];
  for (float m = step; m <= rng + 0.001f; m += step) {
    float rad = m / rng * R_PX;
    drawArc(rad, rgb(0, 70, 25));
    snprintf(buf, sizeof(buf), step < 1.f ? "%.1fm" : "%.0fm", m);
    spr.drawString(buf, OX + 3, OY - (int)rad + 1, 1);
  }
  for (int ang = -30; ang <= 30; ang += 30) {
    int ex, ey; secPt(ang, R_PX, ex, ey);
    spr.drawLine(OX, OY, ex, ey, rgb(0, 45, 15));
  }
  int lx, ly, rx, ry;
  secPt(-FOV_HALF_DEG, R_PX, lx, ly); secPt(FOV_HALF_DEG, R_PX, rx, ry);
  spr.drawLine(OX, OY, lx, ly, rgb(0, 140, 50));
  spr.drawLine(OX, OY, rx, ry, rgb(0, 140, 50));
  drawArc(R_PX, rgb(0, 140, 50));
  spr.fillTriangle(OX, OY - 9, OX - 6, OY, OX + 6, OY, rgb(235, 235, 235));
}

static void markerPosIdx(int idx, float rng, int& px, int& py, bool& clamp, float& dist) {
  const Track& k = tracks[idx];
  const float s = R_PX / rng;
  float xm = k.dx / 1000.f, ym = k.dy / 1000.f;
  float r = hypotf(xm, ym);
  clamp = r > rng;
  dist = r;
  if (clamp && r > 0) { xm *= rng / r; ym *= rng / r; }
  px = OX + (int)lroundf(xm * s);
  py = OY - (int)lroundf(ym * s);
}

static void drawTargets(float rng, uint32_t now) {
  const float s = R_PX / rng;
  char lb[16];

  for (int i = 0; i < MAX_TARGETS; i++) {
    Track& k = tracks[i];
    if (!k.active || k.tn == 0) continue;
    float hold = k.live ? 1.f : 1.f - (float)(now - k.lastSeen) / HOLD_MS;
    if (hold < 0) hold = 0;
    bool havePrev = false; int qx = 0, qy = 0;
    for (uint8_t j = 0; j < k.tn; j++) {
      uint8_t idx = (k.th + TRAIL_N - k.tn + j) % TRAIL_N;
      float mx = k.tx[idx] / 1000.f, my = k.ty[idx] / 1000.f;
      if (hypotf(mx, my) > rng) { havePrev = false; continue; }
      int px = OX + (int)lroundf(mx * s), py = OY - (int)lroundf(my * s);
      uint16_t c = colT(i, (0.12f + 0.68f * (j + 1) / k.tn) * hold);
      if (havePrev) spr.drawLine(qx, qy, px, py, c);
      spr.fillCircle(px, py, 1, c);
      qx = px; qy = py; havePrev = true;
    }
    if (havePrev && k.live) {
      int px, py; bool cl; float d;
      markerPosIdx(i, rng, px, py, cl, d);
      if (!cl) spr.drawLine(qx, qy, px, py, colT(i, 0.8f));
    }
  }

  for (int i = 0; i < MAX_TARGETS; i++) {
    Track& k = tracks[i];
    if (!k.active) continue;
    bool  live = k.live;
    float hold = live ? 1.f : 1.f - (float)(now - k.lastSeen) / HOLD_MS;
    if (hold < 0) hold = 0;

    int px, py; bool clamp; float dist;
    markerPosIdx(i, rng, px, py, clamp, dist);

    if (live && !clamp) {
      float ph = (now % 1000) / 1000.f;
      spr.drawCircle(px, py, 5 + (int)(ph * 9), colT(i, 0.5f * (1.f - ph)));
      spr.fillCircle(px, py, 4, colT(i, 1.f));
      spr.drawCircle(px, py, 5, colTL(i));
      float sp = hypotf(k.vx, k.vy);
      if (k.arrow && sp > 1.f) {
        float len = 10.f + fminf(12.f, sp / 300.f);
        int ax = px + (int)(k.vx / sp * len), ay = py - (int)(k.vy / sp * len);
        spr.drawLine(px, py, ax, ay, colTL(i));
        spr.fillCircle(ax, ay, 2, colTL(i));
      }
    } else if (live) {
      spr.drawCircle(px, py, 5, colT(i, 1.f));
      spr.drawCircle(px, py, 3, colT(i, 1.f));
    } else {
      spr.drawCircle(px, py, 5, colT(i, hold));
      spr.drawCircle(px, py, 6, colT(i, hold * 0.4f));
    }
    snprintf(lb, sizeof(lb), "%d %.1fm", i + 1, dist);
    spr.setTextDatum(TL_DATUM);
    spr.setTextColor(live ? colTL(i) : colT(i, 0.7f));
    spr.drawString(lb, px + 8, py - 4, 1);
  }
}

static void drawHud(uint32_t now, int fps, float radarHz) {
  (void)now;
  char b[24];
  spr.setTextDatum(TL_DATUM);
  spr.setTextColor(rgb(0, 200, 80));
  snprintf(b, sizeof(b), "RNG %.1fm", rangeDispM);
  spr.drawString(b, 2, SPR_H - 34, 1);
  spr.drawString(autoMode ? "MODE AUTO" : "MODE MAN", 2, SPR_H - 24, 1);
  snprintf(b, sizeof(b), "%dfps %.0fHz", fps, radarHz);
  spr.drawString(b, 2, SPR_H - 14, 1);
  if (csvLog) { spr.setTextColor(rgb(255, 60, 60)); spr.drawString("REC", 2, 2, 1); }

  int line = 0;
  for (int i = 0; i < MAX_TARGETS; i++) {
    Track& k = tracks[i];
    if (!k.active) continue;
    int bearing = (int)lroundf(atan2f(k.dx, k.dy) * 57.2957795f);
    snprintf(b, sizeof(b), "T%d %.1fm %+d%s", i + 1, hypotf(k.dx, k.dy) / 1000.f,
             bearing, k.live ? "" : "~");
    spr.setTextColor(k.live ? colTL(i) : colT(i, 0.7f));
    spr.setTextDatum(TR_DATUM);
    spr.drawString(b, SPR_W - 2, SPR_H - 34 + line * 10, 1);
    line++;
  }
  if (!signalOk) {
    spr.setTextDatum(MC_DATUM);
    spr.setTextColor(rgb(255, 160, 0));
    spr.drawString("NO RADAR DATA", OX, OY - 90, 2);
    spr.setTextColor(rgb(180, 110, 0));
    spr.drawString("check TX/RX, 5V, 256000 baud", OX, OY - 70, 1);
  }
}

static void drawHeader() {
  tft.fillRect(0, 0, SCR_W, BAR_H, TFT_BLACK);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(rgb(0, 220, 90), TFT_BLACK);
  tft.drawString(autoMode ? "RADAR v2  [AUTO]" : "RADAR v2  [MAN]", 10, BAR_H / 2, 2);
  tft.drawFastHLine(0, BAR_H - 1, SCR_W, rgb(0, 70, 25));
  barDirty = false;
}

// ======================= SETUP / LOOP =======================
void setup() {
  Serial.begin(115200);

  tft.init();
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);

  spr.setColorDepth(8);
  if (!spr.createSprite(SPR_W, SPR_H)) {
    tft.setTextColor(TFT_RED);
    tft.drawString("Sprite alloc FAILED", 10, 100, 2);
    Serial.printf("Sprite alloc failed, max block=%u\n", ESP.getMaxAllocHeap());
    while (true) delay(1000);
  }
  Serial.printf("Sprite OK, free heap=%u, max block=%u\n", ESP.getFreeHeap(), ESP.getMaxAllocHeap());

  Serial2.setRxBufferSize(1024);
  Serial2.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);

  autoMode = true;
  rangeTargetM = rangeDispM = 4.f;
  drawHeader();
}

void loop() {
  static uint32_t lastDraw = 0, lastStat = 0, lastCmd = 0;
  static uint32_t lastOk = 0, fpsCount = 0;
  static int      fps = 0;
  static float    radarHz = 0;
  static bool     prevSig = false, bootSent = false;

  uint32_t now = millis();

  while (Serial2.available()) radarFeed((uint8_t)Serial2.read());

  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == 'c') {
      csvLog = !csvLog;
      Serial.println(csvLog ? "t_ms,slot,x_mm,y_mm,speed_cms,res_mm" : "# csv off");
    } else if (c == 'm') {
      radarSendMulti();
      Serial.println("# multi-target cmd sent");
    } else if (c == 'a' || c == 'A') {
      autoMode = true; shrinkSince = 0; barDirty = true;
      Serial.println("# mode AUTO");
    } else if (c >= '1' && c <= '4') {
      autoMode = false; fixedIdx = (uint8_t)(c - '1'); barDirty = true;
      Serial.printf("# mode MAN %.0fm\n", FIXED_M[fixedIdx]);
    }
  }

  signalOk = lastFrameMs != 0 && (now - lastFrameMs) < SIGNAL_TIMEOUT_MS;

#if RADAR_AUTO_MULTI
  if (!bootSent && now > 1200) { radarSendMulti(); bootSent = true; lastCmd = now; }
  if (signalOk && !prevSig && bootSent) { radarSendMulti(); lastCmd = now; }
  if (!signalOk && now - lastCmd > 5000) { radarSendMulti(); lastCmd = now; }
#endif
  prevSig = signalOk;

  if (now - lastDraw >= FRAME_MS) {
    float dt = (now - lastDraw) / 1000.f;
    if (dt > 0.2f) dt = 0.2f;
    lastDraw = now;

    updateTracks(now, dt);
    updateRange(now, dt);
    if (barDirty) drawHeader();

    drawBackground(rangeDispM, now);
    drawTargets(rangeDispM, now);
    drawHud(now, fps, radarHz);
    spr.pushSprite(0, BAR_H);
    fpsCount++;
  }

  if (now - lastStat >= 2000) {
    float dt = (now - lastStat) / 1000.f;
    fps = (int)lroundf(fpsCount / dt);
    radarHz = (framesOk - lastOk) / dt;
    if (!csvLog) {
      Serial.printf("[radar] ok=%lu bad=%lu %.1fHz signal=%d fps=%d range=%.1fm heap=%u\n",
                    (unsigned long)framesOk, (unsigned long)framesBad, radarHz, signalOk, fps,
                    rangeDispM, ESP.getFreeHeap());
    }
    lastOk = framesOk; fpsCount = 0; lastStat = now;
  }
}
