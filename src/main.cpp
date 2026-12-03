// Lava lamp a schermo intero per Sunton ESP32-4827S043C
// (ESP32-S3 N16R8, 4.3" 480x272 RGB, touch GT911), montato in verticale (272x480 logici).
//
// Touch:
//   tocco breve        -> cambia palette colori
//   pressione lunga    -> ruota l'immagine di 180 gradi
// Le scelte vengono salvate in NVS.
//
// Resa:
//   - colori a 8 bit per canale convertiti in RGB565 con dithering Bayer 4x4
//     il cui schema si sposta a ogni frame (dithering temporale, niente bande)
//   - all'accensione la cera e' tutta sul fondo e la lampada si scalda in ~40 s
//   - dinamica ricavata da un video di una Mathmos Astro: colonne che salgono dal fondo
//     e si staccano in gocce, gocce che si accumulano schiacciate in alto e poi ridiscendono

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>
#include "esp_lcd_panel_rgb.h"
#include "esp_lcd_panel_ops.h"
#include "freertos/semphr.h"

// ---------------------------------------------------------------- hardware
static const int PW = 480, PH = 272;            // pannello fisico (landscape)
static const int LW = 272, LH = 480;            // coordinate logiche (portrait)
static const int PIN_BL = 2;
static const int TP_SDA = 19, TP_SCL = 20, TP_RST = 38;

// ---------------------------------------------------------------- griglie a meta' risoluzione
static const int GW = LW / 2 + 1;               // 137
static const int GH = LH / 2 + 1;               // 241
static uint16_t *grid;                          // campo f * 4096

// ---------------------------------------------------------------- palette
struct RGBf { float r, g, b; };
struct Pal { RGBf waxEdge, waxCore; };
static const Pal PALS[] = {
  {{0.85f, 0.08f, 0.02f}, {1.00f, 0.38f, 0.06f}},   // rossa
  {{0.70f, 0.10f, 0.65f}, {1.00f, 0.45f, 0.90f}},   // viola
  {{0.85f, 0.75f, 0.05f}, {1.00f, 1.00f, 0.45f}},   // gialla
  {{1.00f, 0.38f, 0.00f}, {1.00f, 0.78f, 0.20f}},   // arancio
  {{1.00f, 0.18f, 0.45f}, {1.00f, 0.62f, 0.78f}},   // rosa
};
static const int NPAL = sizeof(PALS) / sizeof(PALS[0]);

// LUT [fascia di 8 righe][campo*100] -> colore 8 bit/canale impacchettato con margine:
// R in bit 21.., G in bit 10.., B in bit 0.. (R,B 0..248, G 0..252, cosi' il dither non trabocca)
static const int NBAND = LH / 8;                // 60
static uint32_t lut[NBAND][256];
static uint32_t dith[4][4];                     // soglie Bayer gia' impacchettate

// ---------------------------------------------------------------- stato
static esp_lcd_panel_handle_t panel;
static uint16_t *fbs[3];
static int cur = 0;
static SemaphoreHandle_t vsyncSem, goSem, doneSem;
static uint16_t *volatile renderFb;
static volatile int ditherOx, ditherOy;
static Preferences prefs;
static int palIdx = 0;
static bool flip = false;
static volatile bool needLut = true;

// Gocce libere
struct Blob {
  bool on;
  float x, y, vx, vy;
  float r0;          // raggio "a riposo"
  float r2, sy;      // valori usati dal campo (con respiro, allungamento, schiacciamento)
  float temp, hk;    // temperatura 0..1, velocita' di raffreddamento
  float phase;
};
static const int MAXBLOB = 20;
static Blob blobs[MAXBLOB];

// Colonne che salgono dal deposito sul fondo: uno stelo con una testa tonda in cima.
// La testa si stacca e diventa una goccia libera, oppure (a volte) la colonna ricade.
enum PlumeState { P_RISE, P_DRAIN, P_COLLAPSE };
struct Plume {
  bool on;
  PlumeState st;
  float x0, amp, phase;          // base e ondeggiamento dello stelo
  float top;                     // y della cima dello stelo (= centro della testa)
  float v;                       // velocita' di salita della testa
  float headR, headTarget;       // raggio della testa
  float stemR;                   // raggio dello stelo
  float len;                     // altezza a cui la testa si stacca (o ricade)
  bool willCollapse;
};
static const int MAXPLUME = 3;
static Plume plumes[MAXPLUME];

static uint32_t bootMs;
static const uint32_t WARMUP_MS = 40000;
// Velocita' globale: 1.0 = come nel video di riferimento (Mathmos Astro); 0.5 = meta'.
static const float SPEED = 1.0f;
static const float POOL_Y = LH - 12;           // superficie del deposito di cera

// ---------------------------------------------------------------- utilita'
static inline float frand(float a, float b) { return a + (b - a) * (esp_random() / 4294967295.0f); }
static inline float clamp01(float x) { return x < 0 ? 0 : (x > 1 ? 1 : x); }
static inline float sstep(float a, float b, float x) { x = clamp01((x - a) / (b - a)); return x * x * (3 - 2 * x); }
static inline RGBf mix(RGBf a, RGBf b, float t) { return {a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t}; }
static inline RGBf mul(RGBf a, float k) { return {a.r * k, a.g * k, a.b * k}; }

static inline uint32_t packWide(RGBf c) {
  uint32_t r = (uint32_t)(clamp01(c.r) * 248 + 0.5f);
  uint32_t g = (uint32_t)(clamp01(c.g) * 252 + 0.5f);
  uint32_t b = (uint32_t)(clamp01(c.b) * 248 + 0.5f);
  return (r << 21) | (g << 10) | b;
}

// ---------------------------------------------------------------- colori
static RGBf shade(const Pal &p, float f, float t) {
  float light = 0.55f + 0.6f * t;                        // la lampadina e' in basso
  RGBf wax = mul(mix(p.waxEdge, p.waxCore, sstep(1.0f, 1.9f, f)), light);
  float g = sstep(0.6f, 1.0f, f);                        // bagliore stretto attorno alla cera
  RGBf glow = mul(p.waxEdge, g * g * 0.35f * light);
  return mix(glow, wax, sstep(0.92f, 1.08f, f));         // bordo antialiasato
}

static void buildLut() {
  const Pal &p = PALS[palIdx];
  for (int b = 0; b < NBAND; b++) {
    float t = (b + 0.5f) / NBAND;
    for (int q = 0; q < 256; q++) lut[b][q] = packWide(shade(p, q / 100.0f, t));
  }
}

static void buildDither() {
  static const uint8_t bayer[4][4] = {{0, 8, 2, 10}, {12, 4, 14, 6}, {3, 11, 1, 9}, {15, 7, 13, 5}};
  for (int y = 0; y < 4; y++)
    for (int x = 0; x < 4; x++) {
      uint32_t v = bayer[y][x];
      uint32_t vg = bayer[(y + 2) & 3][(x + 1) & 3];       // G sfasato rispetto a R/B
      dith[y][x] = ((v >> 1) << 21) | ((vg >> 2) << 10) | (v >> 1);
    }
}

// ---------------------------------------------------------------- simulazione
static int freeCount() {
  int n = 0;
  for (int i = 0; i < MAXBLOB; i++) n += blobs[i].on;
  return n;
}
static int plumeCount() {
  int n = 0;
  for (int i = 0; i < MAXPLUME; i++) n += plumes[i].on;
  return n;
}

static void initBlobs() {
  // all'accensione tutta la cera e' nel deposito sul fondo
  for (int i = 0; i < MAXBLOB; i++) blobs[i].on = false;
  for (int i = 0; i < MAXPLUME; i++) plumes[i].on = false;
}

static Blob *newBlob(float x, float y, float r, float vy, float temp) {
  for (int i = 0; i < MAXBLOB; i++) {
    Blob &b = blobs[i];
    if (b.on) continue;
    b.on = true;
    b.x = x; b.y = y; b.vx = frand(-0.3f, 0.3f); b.vy = vy;
    b.r0 = r; b.r2 = r * r; b.sy = 1;
    b.temp = temp;
    b.hk = frand(0.7f, 1.3f);
    b.phase = frand(0, 6.28f);
    return &b;
  }
  return nullptr;
}

static inline float stemX(const Plume &p, float y) {
  float h = POOL_Y - y;                          // altezza sopra il deposito
  float k = clamp01(h / 200.0f);
  return p.x0 + p.amp * k * sinf(h * 0.025f + p.phase);
}

static void spawnPlume() {
  for (int i = 0; i < MAXPLUME; i++) {
    Plume &p = plumes[i];
    if (p.on) continue;
    p.on = true;
    p.st = P_RISE;
    p.x0 = frand(LW * 0.22f, LW * 0.78f);
    // non troppo vicina a un'altra colonna
    for (int j = 0; j < MAXPLUME; j++)
      if (j != i && plumes[j].on && fabsf(plumes[j].x0 - p.x0) < 50) p.x0 = LW - p.x0;
    p.amp = frand(4, 16);
    p.phase = frand(0, 6.28f);
    p.top = POOL_Y;
    p.v = 0.2f;
    p.stemR = frand(5.5f, 8.5f);
    p.headR = p.stemR + 2;
    p.headTarget = frand(14, 30);
    p.willCollapse = frand(0, 1) < 0.2f;
    p.len = p.willCollapse ? frand(50, 110) : frand(120, 300);
    return;
  }
}

static void updatePlumes(float dt, float heat) {
  // nuove colonne: piu' spesso quando la lampada e' calda e ci sono poche gocce
  int nf = freeCount(), np = plumeCount();
  if (heat > 0.3f && np < 2 && nf < 13 && frand(0, 1) < 0.008f * dt * heat) spawnPlume();

  for (int i = 0; i < MAXPLUME; i++) {
    Plume &p = plumes[i];
    if (!p.on) continue;
    switch (p.st) {
      case P_RISE:
        p.v += 0.02f * dt;
        if (p.v > 1.7f) p.v = 1.7f;
        p.top -= p.v * dt;
        p.headR += (p.headTarget - p.headR) * 0.02f * dt;
        if (POOL_Y - p.top > p.len) {
          if (p.willCollapse) {
            p.st = P_COLLAPSE;
          } else {
            // la testa si stacca e diventa una goccia libera e calda
            float hx = stemX(p, p.top);
            newBlob(hx, p.top, p.headR, -p.v * 0.9f, frand(0.85f, 1.0f));
            // a volte dallo strozzamento resta una gocciolina
            if (frand(0, 1) < 0.5f)
              newBlob(hx, p.top + p.headR * 0.9f, frand(4.5f, 8.0f), -p.v * 0.6f, 0.75f);
            p.st = P_DRAIN;
          }
        }
        break;
      case P_DRAIN:                               // lo stelo rimasto rientra nel deposito
        p.top += 2.2f * dt;
        p.stemR *= 1 - 0.01f * dt;
        if (p.top >= POOL_Y - 2) p.on = false;
        break;
      case P_COLLAPSE:                            // la colonna non ce la fa e ricade
        p.v -= 0.03f * dt;
        if (p.v < -1.2f) p.v = -1.2f;
        p.top -= p.v * dt;
        p.headR *= 1 - 0.006f * dt;
        if (p.top >= POOL_Y - 2) p.on = false;
        break;
    }
  }
}

static void updateBlobs(float dt, uint32_t now) {
  dt *= SPEED;
  float heat = sstep(0, 1, (now - bootMs) / (float)WARMUP_MS);   // la lampadina si scalda
  updatePlumes(dt, heat);

  for (int i = 0; i < MAXBLOB; i++) {
    Blob &b = blobs[i];
    if (!b.on) continue;
    // in alto si raffredda piu' in fretta, ma le gocce ci restano a lungo
    b.temp -= (b.y < 110 ? 0.0011f : 0.0006f) * dt * b.hk;
    b.temp = clamp01(b.temp);

    b.vy += -(b.temp - 0.5f) * 0.09f * dt;               // galleggiamento
    b.vy *= 1 - 0.035f * dt;
    if (b.vy > 2.2f) b.vy = 2.2f;
    if (b.vy < -2.2f) b.vy = -2.2f;
    b.vx += frand(-1, 1) * 0.03f * dt + (LW / 2 - b.x) * 0.0002f * dt;
    b.vx *= 1 - 0.04f * dt;
    b.x += b.vx * dt;
    b.y += b.vy * dt;

    float m = b.r0 * 0.6f;
    if (b.x < m)      { b.x = m;      b.vx = fabsf(b.vx) * 0.5f; }
    if (b.x > LW - m) { b.x = LW - m; b.vx = -fabsf(b.vx) * 0.5f; }

    // contro la sommita' la goccia si ferma e si schiaccia
    bool atTop = b.y < b.r0 * 1.05f;
    float ymin = b.r0 * 0.7f;
    if (b.y < ymin) { b.y = ymin; if (b.vy < 0) b.vy = 0; }

    // tornata sul fondo, la cera rientra nel deposito
    if (b.y > POOL_Y - b.r0 * 0.3f && b.vy >= 0) {
      b.y = fminf(b.y, (float)LH);
      b.r0 -= 0.35f * dt;
      if (b.r0 < 3) { b.on = false; continue; }
    }

    // allungata quando si muove, schiacciata quando e' ferma in alto
    float syT = atTop ? 1.4f : 1.0f / (1.0f + fminf(fabsf(b.vy), 1.5f) * 0.35f);
    b.sy += (syT - b.sy) * fminf(1.0f, 0.08f * dt);
  }

  // gocce vicine si spingono un poco, cosi' in alto si dispongono una accanto all'altra
  for (int i = 0; i < MAXBLOB; i++) {
    if (!blobs[i].on) continue;
    for (int j = i + 1; j < MAXBLOB; j++) {
      if (!blobs[j].on) continue;
      Blob &a = blobs[i], &c = blobs[j];
      float dx = c.x - a.x, dy = c.y - a.y;
      float d = sqrtf(dx * dx + dy * dy) + 0.01f;
      float ov = 0.8f * (a.r0 + c.r0) - d;
      if (ov <= 0) continue;
      float k = ov * 0.012f * dt / d;
      a.x -= dx * k; a.y -= dy * k * 0.5f;
      c.x += dx * k; c.y += dy * k * 0.5f;
    }
  }

  for (int i = 0; i < MAXBLOB; i++) {
    Blob &b = blobs[i];
    if (!b.on) continue;
    float r = b.r0 * (1 + 0.05f * sinf(now * 0.0011f + b.phase));
    b.r2 = r * r * b.sy;
  }
}

// Campo "metaball" con nucleo a supporto compatto: w*(1 - d^2/R^2)^2, R = KR*r.
static const float KR = 2.2f;
static const float KW = 1.0f / ((1 - 1 / (KR * KR)) * (1 - 1 / (KR * KR)));
static const int POOL_ROWS = 40;                // righe di griglia (80 px) vicino al fondo

static inline void addKernel(uint16_t *cell, float d2, float invR2, float w) {
  float q = 1.0f - d2 * invR2;
  if (q <= 0) return;
  int v = *cell + (int)(w * q * q);
  *cell = v > 65535 ? 65535 : v;
}

static void addBlob(float bx, float by, float r2, float sy) {
  float rh = sqrtf(r2);
  float R = KR * rh, invR2 = 1.0f / (R * R);
  float Ry = R / sy;
  int gx0 = (int)floorf((bx - R) * 0.5f), gx1 = (int)ceilf((bx + R) * 0.5f);
  int gy0 = (int)floorf((by - Ry) * 0.5f), gy1 = (int)ceilf((by + Ry) * 0.5f);
  if (gx0 < 0) gx0 = 0;
  if (gx1 > GW - 1) gx1 = GW - 1;
  if (gy0 < 0) gy0 = 0;
  if (gy1 > GH - 1) gy1 = GH - 1;
  float w = KW * 4096.0f;
  for (int gy = gy0; gy <= gy1; gy++) {
    float dy = (gy * 2 - by) * sy;
    float dy2 = dy * dy;
    uint16_t *row = grid + gy * GW;
    for (int gx = gx0; gx <= gx1; gx++) {
      float dx = gx * 2 - bx;
      addKernel(row + gx, dx * dx + dy2, invR2, w);
    }
  }
}

// stelo: tubo verticale ondeggiante dal deposito fino a p.top, piu' largo alla base
static void addStem(const Plume &p) {
  float maxR = KR * p.stemR * 1.3f;
  int gy0 = (int)floorf((p.top - maxR) * 0.5f);
  if (gy0 < 0) gy0 = 0;
  float h = POOL_Y - p.top;
  if (h < 1) h = 1;
  float w = KW * 4096.0f;
  for (int gy = gy0; gy < GH; gy++) {
    float y = gy * 2;
    float t = clamp01((POOL_Y - y) / h);         // 0 alla base, 1 in cima
    float r = p.stemR * (1.3f - 0.5f * t);
    float R = KR * r, invR2 = 1.0f / (R * R);
    float dyc = y < p.top ? p.top - y : 0;       // estremita' superiore arrotondata
    float dy2 = dyc * dyc;
    if (dy2 >= R * R) continue;
    float cx = stemX(p, y < p.top ? p.top : y);
    int gx0 = (int)floorf((cx - R) * 0.5f), gx1 = (int)ceilf((cx + R) * 0.5f);
    if (gx0 < 0) gx0 = 0;
    if (gx1 > GW - 1) gx1 = GW - 1;
    uint16_t *row = grid + gy * GW;
    for (int gx = gx0; gx <= gx1; gx++) {
      float dx = gx * 2 - cx;
      addKernel(row + gx, dx * dx + dy2, invR2, w);
    }
  }
}

static void computeField(uint32_t now) {
  memset(grid, 0, GW * GH * sizeof(uint16_t));

  // strato di cera depositato sul fondo, leggermente ondulato
  float tt = now * 0.0007f;
  static float wave[GW];
  for (int gx = 0; gx < GW; gx++) {
    float x = gx * 2;
    wave[gx] = 3.0f * sinf(x * 0.05f + tt) + 2.0f * sinf(x * 0.11f - tt * 1.7f);
  }
  for (int gy = GH - POOL_ROWS; gy < GH; gy++) {
    int y = gy * 2;
    uint16_t *row = grid + gy * GW;
    for (int gx = 0; gx < GW; gx++) {
      float pd = LH + 8 - y + wave[gx];
      if (pd < 4) pd = 4;
      int v = (int)(324.0f * 4096.0f / (pd * pd));
      row[gx] = v > 65535 ? 65535 : v;
    }
  }

  for (int i = 0; i < MAXPLUME; i++) {
    const Plume &p = plumes[i];
    if (!p.on) continue;
    addStem(p);
    if (p.st != P_DRAIN) {
      float sy = 1.0f / (1.0f + fminf(fabsf(p.v), 1.5f) * 0.25f);
      addBlob(stemX(p, p.top), p.top, p.headR * p.headR * sy, sy);
    }
  }
  for (int i = 0; i < MAXBLOB; i++) {
    const Blob &b = blobs[i];
    if (b.on) addBlob(b.x, b.y, b.r2, b.sy);
  }
}

// Valore della griglia sulla colonna logica lx (media orizzontale se lx e' dispari)
static inline uint32_t colG(const uint16_t *p, int fx) {
  return fx ? ((uint32_t)p[0] + p[1]) >> 1 : p[0];
}
static inline uint32_t to565(uint32_t c, uint32_t d) {
  c += d;
  return ((c >> 13) & 0xF800) | ((c >> 7) & 0x07E0) | ((c >> 3) & 0x001F);
}
static inline uint32_t toQ(uint32_t v) {
  uint32_t q = (v * 100) >> 12;
  return q > 255 ? 255 : q;
}

// Disegna le righe fisiche [py0, py1). Ogni riga fisica e' una colonna logica:
// i pixel si elaborano a coppie (riga logica pari = valore di griglia, dispari = media
// con la successiva) e si scrivono a 32 bit.
static void renderRows(uint16_t *fb, int py0, int py1, int ox, int oy) {
  for (int py = py0; py < py1; py++) {
    int lx = flip ? py : PH - 1 - py;
    int gx = lx >> 1, fx = lx & 1;
    const uint32_t *D = dith[(py + oy) & 3];
    uint32_t *row32 = (uint32_t *)(fb + py * PW);
    const uint16_t *gp = grid + gx;
    uint32_t A = colG(gp, fx);
    for (int ly = 0; ly < LH; ly += 2, gp += GW) {
      uint32_t B = colG(gp + GW, fx);
      const uint32_t *lr = lut[ly >> 3];
      uint32_t c0 = lr[toQ(A)], c1 = lr[toQ((A + B) >> 1)];
      if (!flip) {               // px = ly, ly+1
        row32[ly >> 1] = to565(c0, D[(ly + ox) & 3]) | (to565(c1, D[(ly + 1 + ox) & 3]) << 16);
      } else {                   // px = 479-ly (c0), 478-ly (c1)
        int p1 = PW - 2 - ly;
        row32[p1 >> 1] = to565(c1, D[(p1 + ox) & 3]) | (to565(c0, D[(p1 + 1 + ox) & 3]) << 16);
      }
      A = B;
    }
  }
}

// il secondo core disegna la prima meta' dello schermo
static void renderWorker(void *) {
  for (;;) {
    xSemaphoreTake(goSem, portMAX_DELAY);
    renderRows(renderFb, 0, PH / 2, ditherOx, ditherOy);
    xSemaphoreGive(doneSem);
  }
}

// ---------------------------------------------------------------- touch GT911
static uint8_t gtAddr = 0;
static bool gtTouched = false;

static bool gtRead(uint16_t reg, uint8_t *d, uint8_t n) {
  Wire.beginTransmission(gtAddr);
  Wire.write(reg >> 8); Wire.write(reg & 0xFF);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(gtAddr, n) != n) return false;
  for (int i = 0; i < n; i++) d[i] = Wire.read();
  return true;
}
static void gtWrite8(uint16_t reg, uint8_t v) {
  Wire.beginTransmission(gtAddr);
  Wire.write(reg >> 8); Wire.write(reg & 0xFF); Wire.write(v);
  Wire.endTransmission();
}
static void touchInit() {
  pinMode(TP_RST, OUTPUT);
  digitalWrite(TP_RST, LOW); delay(10);
  digitalWrite(TP_RST, HIGH); delay(60);
  Wire.begin(TP_SDA, TP_SCL, 400000);
  const uint8_t addrs[] = {0x5D, 0x14};
  for (uint8_t a : addrs) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { gtAddr = a; break; }
  }
  Serial.printf("GT911: %s (0x%02X)\n", gtAddr ? "trovato" : "NON trovato", gtAddr);
}
static void touchPoll() {
  if (!gtAddr) return;
  uint8_t s;
  if (!gtRead(0x814E, &s, 1)) return;
  if (s & 0x80) {
    gtTouched = (s & 0x0F) > 0;
    gtWrite8(0x814E, 0);
  }
}

static void handleTouch(uint32_t now) {
  static uint32_t lastPoll = 0, downAt = 0;
  static bool wasDown = false, longDone = false;
  if (now - lastPoll < 25) return;
  lastPoll = now;
  touchPoll();
  if (gtTouched && !wasDown) { downAt = now; longDone = false; }
  if (gtTouched && !longDone && now - downAt > 1200) {             // pressione lunga
    longDone = true;
    flip = !flip;
    prefs.putBool("flip", flip);
    Serial.printf("Orientamento: %s\n", flip ? "ruotato" : "normale");
  }
  if (!gtTouched && wasDown && !longDone && now - downAt > 30) {   // tocco breve
    palIdx = (palIdx + 1) % NPAL;
    prefs.putUChar("pal", palIdx);
    needLut = true;
    Serial.printf("Palette %d\n", palIdx);
  }
  wasDown = gtTouched;
}

// ---------------------------------------------------------------- display
static bool IRAM_ATTR onVsync(esp_lcd_panel_handle_t, const esp_lcd_rgb_panel_event_data_t *, void *) {
  BaseType_t woken = pdFALSE;
  xSemaphoreGiveFromISR(vsyncSem, &woken);
  return woken == pdTRUE;
}

static void lcdInit() {
  esp_lcd_rgb_panel_config_t cfg = {};
  cfg.clk_src = LCD_CLK_SRC_DEFAULT;
  cfg.timings.pclk_hz = 8000000;
  cfg.timings.h_res = PW;
  cfg.timings.v_res = PH;
  cfg.timings.hsync_pulse_width = 4;
  cfg.timings.hsync_back_porch = 43;
  cfg.timings.hsync_front_porch = 8;
  cfg.timings.vsync_pulse_width = 4;
  cfg.timings.vsync_back_porch = 12;
  cfg.timings.vsync_front_porch = 8;
  cfg.timings.flags.pclk_active_neg = 1;
  cfg.data_width = 16;
  cfg.bits_per_pixel = 16;
  cfg.num_fbs = 3;                               // triplo buffer: niente attesa del vsync
  cfg.bounce_buffer_size_px = PW * 8;
  cfg.dma_burst_size = 64;
  cfg.hsync_gpio_num = 39;
  cfg.vsync_gpio_num = 41;
  cfg.de_gpio_num = 40;
  cfg.pclk_gpio_num = 42;
  cfg.disp_gpio_num = -1;
  const int data[16] = {8, 3, 46, 9, 1,          // B0-B4
                        5, 6, 7, 15, 16, 4,      // G0-G5
                        45, 48, 47, 21, 14};     // R0-R4
  for (int i = 0; i < 16; i++) cfg.data_gpio_nums[i] = data[i];
  cfg.flags.fb_in_psram = 1;

  ESP_ERROR_CHECK(esp_lcd_new_rgb_panel(&cfg, &panel));
  esp_lcd_rgb_panel_event_callbacks_t cbs = {};
  cbs.on_vsync = onVsync;
  ESP_ERROR_CHECK(esp_lcd_rgb_panel_register_event_callbacks(panel, &cbs, nullptr));
  ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
  ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
  void *a, *b, *c;
  ESP_ERROR_CHECK(esp_lcd_rgb_panel_get_frame_buffer(panel, 3, &a, &b, &c));
  fbs[0] = (uint16_t *)a;
  fbs[1] = (uint16_t *)b;
  fbs[2] = (uint16_t *)c;
  for (int i = 0; i < 3; i++) memset(fbs[i], 0, PW * PH * 2);
}

// ---------------------------------------------------------------- main
void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println("\nLava lamp CYD 4.3\" - avvio");

  prefs.begin("lava", false);
  palIdx = prefs.getUChar("pal", 0) % NPAL;
  flip = prefs.getBool("flip", false);

  vsyncSem = xSemaphoreCreateBinary();
  goSem = xSemaphoreCreateBinary();
  doneSem = xSemaphoreCreateBinary();
  grid = (uint16_t *)heap_caps_malloc(GW * GH * sizeof(uint16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!grid) {
    Serial.println("ERRORE: memoria interna insufficiente");
    for (;;) delay(1000);
  }
  buildDither();
  bootMs = millis();
  initBlobs();
  lcdInit();
  touchInit();
  xTaskCreatePinnedToCore(renderWorker, "render", 4096, nullptr, 5, nullptr, 0);

  pinMode(PIN_BL, OUTPUT);
  digitalWrite(PIN_BL, HIGH);
  Serial.printf("Heap libero %u, PSRAM libera %u\n", ESP.getFreeHeap(), ESP.getFreePsram());
}

void loop() {
  static uint32_t last = millis(), fpsT = millis(), frameNo = 0;
  static int frames = 0;
  static uint32_t tF = 0, tR = 0, tW = 0;
  uint32_t now = millis();
  float dt = (now - last) / 28.0f;
  if (dt < 0.2f) dt = 0.2f;
  if (dt > 3.0f) dt = 3.0f;
  last = now;

  handleTouch(now);
  if (needLut) { buildLut(); needLut = false; }

  uint32_t t0 = micros();
  updateBlobs(dt, now);
  computeField(now);
  uint32_t t1 = micros();

  // dithering temporale: lo schema Bayer si sposta di 2 px in un ciclo di 4 frame
  static const uint8_t OX[4] = {0, 2, 0, 2}, OY[4] = {0, 2, 2, 0};
  int ox = OX[frameNo & 3], oy = OY[frameNo & 3];
  frameNo++;

  // Triplo buffer a rotazione: il buffer su cui si disegna e' stato inviato due frame fa,
  // quindi non e' piu' visualizzato (il pannello cambia buffer a ogni vsync, ogni 20 ms).
  cur = (cur + 1) % 3;
  uint16_t *back = fbs[cur];
  renderFb = back;
  ditherOx = ox;
  ditherOy = oy;
  xSemaphoreGive(goSem);                       // core 0: righe 0..135
  renderRows(back, PH / 2, PH, ox, oy);        // core 1: righe 136..271
  xSemaphoreTake(doneSem, portMAX_DELAY);
  uint32_t t2 = micros();
  esp_lcd_panel_draw_bitmap(panel, 0, 0, PW, PH, back);
  uint32_t t3 = micros();
  tF += t1 - t0; tR += t2 - t1; tW += t3 - t2;

  frames++;
  if (now - fpsT >= 5000) {
    Serial.printf("fps %.1f  (sim+campo %lu us, render %lu us, attesa %lu us)  calore %.0f%%  gocce %d  colonne %d\n",
                  frames * 1000.0f / (now - fpsT), tF / frames, tR / frames, tW / frames,
                  100 * sstep(0, 1, (now - bootMs) / (float)WARMUP_MS), freeCount(), plumeCount());
    tF = tR = tW = 0;
    frames = 0;
    fpsT = now;
  }
}
