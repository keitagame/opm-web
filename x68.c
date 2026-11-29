// =====================================================================
//  X68000 VGM コア (YM2151 + MSM6258) — WebAssembly 版
//  元の JS 実装 (index.html) の忠実な移植。演算はすべて double で行う。
//  AudioWorklet 内から x68_render(n) を呼んで 128 フレームずつ合成する。
// =====================================================================
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define EXPORT(n) __attribute__((export_name(n)))

// ---------------------------------------------------------------------
//  定数・テーブル
// ---------------------------------------------------------------------
#define FM_OS 2                     // FM のオーバーサンプリング倍率
#define FM_LOWPASS_HZ 14000.0
#define FM_SHELF_HZ 4500.0
#define FM_SHELF_DB (-4.0)
#define SIN_N 4096
#define FM_GAIN (1.8 / 32768)
#define MSM_GAIN (1.8 / 32768)
#define MSM_FIFO 1024

enum { EG_ATT = 0, EG_DEC = 1, EG_SUS = 2, EG_REL = 3 };

static const double OPM_PMS_CENTS[8] = {0, 5, 10, 20, 50, 100, 400, 700};
static const double OPM_DT2_CENTS[4] = {0, 600, 781, 950};
static const int OP_ORDER[4] = {0, 2, 1, 3};
static const int MSM_INDEX_SHIFT[8] = {-1, -1, -1, -1, 2, 4, 6, 8};
static const int MSM_DIVIDERS[4] = {1024, 768, 512, 512};

static double SIN_TAB[SIN_N + 1];
static double ENV_AMP[0x400];
static double FB_SCALE[8];
static int DETUNE_TABLE[32][4];
static uint32_t EG_INC[64];
static int16_t MSM_DIFF[49 * 16];
static double AMP_K, DECLICK_K, OPM_BASE_INC;
static double BUTTER8_Q[4];
static int tables_ready = 0;

static uint32_t rng_state = 0x12345678u;
static inline uint32_t rnd32(void) {
  uint32_t x = rng_state;
  x ^= x << 13; x ^= x >> 17; x ^= x << 5;
  return rng_state = x;
}

static void init_tables(void) {
  if (tables_ready) return;
  tables_ready = 1;
  static const int c1[32] = {0,0,0,0,1,1,1,1,1,1,1,1,2,2,2,2,2,3,3,3,4,4,4,5,5,6,6,7,8,8,8,8};
  static const int c2[32] = {1,1,1,1,2,2,2,2,2,3,3,3,4,4,4,5,5,6,6,7,8,8,9,10,11,12,13,14,16,16,16,16};
  static const int c3[32] = {2,2,2,2,2,3,3,3,4,4,4,5,5,6,6,7,8,8,9,10,11,12,13,14,16,17,19,20,22,22,22,22};
  for (int k = 0; k < 32; k++) {
    DETUNE_TABLE[k][0] = 0; DETUNE_TABLE[k][1] = c1[k];
    DETUNE_TABLE[k][2] = c2[k]; DETUNE_TABLE[k][3] = c3[k];
  }
  int n = 0;
  EG_INC[n++] = 0x00000000; EG_INC[n++] = 0x00000000; EG_INC[n++] = 0x10101010; EG_INC[n++] = 0x10101010;
  EG_INC[n++] = 0x10101010; EG_INC[n++] = 0x10101010; EG_INC[n++] = 0x11101110; EG_INC[n++] = 0x11101110;
  for (int i = 0; i < 10; i++) {
    EG_INC[n++] = 0x10101010; EG_INC[n++] = 0x10111010; EG_INC[n++] = 0x11101110; EG_INC[n++] = 0x11111110;
  }
  EG_INC[n++] = 0x11111111; EG_INC[n++] = 0x21112111; EG_INC[n++] = 0x21212121; EG_INC[n++] = 0x22212221;
  EG_INC[n++] = 0x22222222; EG_INC[n++] = 0x42224222; EG_INC[n++] = 0x42424242; EG_INC[n++] = 0x44424442;
  EG_INC[n++] = 0x44444444; EG_INC[n++] = 0x84448444; EG_INC[n++] = 0x84848484; EG_INC[n++] = 0x88848884;
  EG_INC[n++] = 0x88888888; EG_INC[n++] = 0x88888888; EG_INC[n++] = 0x88888888; EG_INC[n++] = 0x88888888;

  for (int i = 0; i <= SIN_N; i++) SIN_TAB[i] = sin((2 * M_PI * i) / SIN_N);
  for (int e = 0; e < 0x400; e++) ENV_AMP[e] = 8176 * pow(2, -(double)e / 64);
  ENV_AMP[0x3ff] = 0;
  FB_SCALE[0] = 0;
  for (int f = 1; f < 8; f++) FB_SCALE[f] = pow(2, f - 10);

  AMP_K = 1 - exp(-1 / (0.00025 * 62500 * FM_OS));
  DECLICK_K = exp(-1 / (0.0012 * 62500 * FM_OS));
  OPM_BASE_INC = 440.0 * 64 * 1048576 / 3579545;

  for (int k = 1; k <= 4; k++) BUTTER8_Q[k - 1] = 1 / (2 * sin(((2 * k - 1) * M_PI) / 16));

  for (int st = 0; st < 49; st++) {
    int sv = (int)floor(16 * pow(1.1, st));
    for (int nb = 0; nb < 16; nb++) {
      int d = (sv >> 3) + ((nb & 1) ? (sv >> 2) : 0) + ((nb & 2) ? (sv >> 1) : 0) + ((nb & 4) ? sv : 0);
      MSM_DIFF[st * 16 + nb] = (int16_t)((nb & 8) ? -d : d);
    }
  }
}

static inline double softClip(double x) {
  const double T = 6000, M = 8191;
  if (x > T) return T + (M - T) * tanh((x - T) / (M - T));
  if (x < -T) return -T - (M - T) * tanh((-x - T) / (M - T));
  return x;
}

static inline double cubic(double a, double b, double c, double d, double t) {
  return 0.5 * ((2 * b) + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t * t + (3 * b - a - 3 * c + d) * t * t * t);
}

// 非正規化数による速度低下を避ける
static inline double flush(double x) { return (x < 1e-30 && x > -1e-30) ? 0.0 : x; }

// ---------------------------------------------------------------------
//  Biquad / 8次バターワース
// ---------------------------------------------------------------------
typedef struct { double b0, b1, b2, a1, a2, z1, z2; } Biquad;

static void bq_init(Biquad* f) { memset(f, 0, sizeof *f); f->b0 = 1; }

static void bq_lowpass(Biquad* f, double fs, double fc, double q) {
  double w0 = 2 * M_PI * fc / fs, cs = cos(w0), al = sin(w0) / (2 * q);
  double a0 = 1 + al;
  f->b0 = (1 - cs) / 2 / a0; f->b1 = (1 - cs) / a0; f->b2 = f->b0;
  f->a1 = -2 * cs / a0; f->a2 = (1 - al) / a0;
}

static void bq_highshelf(Biquad* f, double fs, double fc, double db) {
  double A = pow(10, db / 40), w0 = 2 * M_PI * fc / fs;
  double cs = cos(w0), sn = sin(w0);
  double beta = 2 * sqrt(A) * (sn / 2) * M_SQRT2;
  double a0 = (A + 1) - (A - 1) * cs + beta;
  f->b0 = A * ((A + 1) + (A - 1) * cs + beta) / a0;
  f->b1 = -2 * A * ((A - 1) + (A + 1) * cs) / a0;
  f->b2 = A * ((A + 1) + (A - 1) * cs - beta) / a0;
  f->a1 = 2 * ((A - 1) - (A + 1) * cs) / a0;
  f->a2 = ((A + 1) - (A - 1) * cs - beta) / a0;
}

static inline double bq_process(Biquad* f, double x) {
  double y = f->b0 * x + f->z1;
  f->z1 = flush(f->b1 * x - f->a1 * y + f->z2);
  f->z2 = flush(f->b2 * x - f->a2 * y);
  return y;
}

typedef struct { Biquad s[4]; Biquad shelf; int useShelf; } OutFilter;

static void of_design(OutFilter* o, double fs, double fcLow, double shelfHz, double shelfDb) {
  for (int i = 0; i < 4; i++) { bq_init(&o->s[i]); bq_lowpass(&o->s[i], fs, fcLow, BUTTER8_Q[3 - i]); }
  bq_init(&o->shelf);
  o->useShelf = (shelfDb != 0) && shelfHz > 0 && shelfHz < fs / 2;
  if (o->useShelf) bq_highshelf(&o->shelf, fs, shelfHz, shelfDb);
}

static inline double of_process(OutFilter* o, double x) {
  x = bq_process(&o->s[3], bq_process(&o->s[2], bq_process(&o->s[1], bq_process(&o->s[0], x))));
  return o->useShelf ? bq_process(&o->shelf, x) : x;
}

// ---------------------------------------------------------------------
//  OPM オペレータ / チャンネル
// ---------------------------------------------------------------------
typedef struct {
  double phase, phaseInc, phaseStep;
  int kc, ksr;
  double pmMul;
  int mul2, det, tl, ks, ar, dr, sr, rr, sl, am, ssg, ssgInv, state, att, keyOn;
  double amp;
  int kc7, kf, dt2;
  double baseInc;
  int noise, noiseBit;
} Op;

static void op_init(Op* o) {
  memset(o, 0, sizeof *o);
  o->pmMul = 1; o->mul2 = 1; o->tl = 127; o->rr = 15;
  o->state = EG_REL; o->att = 0x3ff; o->noiseBit = 1;
}

static void op_recalc(Op* o) {
  double inc = o->baseInc;
  if (o->pmMul != 1) inc *= o->pmMul;
  int mag = o->det & 3;
  if (mag) {
    int d = DETUNE_TABLE[o->kc][mag];
    inc += (o->det & 4) ? -d : d;
  }
  if (inc < 0) inc = 0;
  o->phaseInc = inc * o->mul2 * 0.5;
  o->phaseStep = o->phaseInc / FM_OS;
}

static void op_updateKsr(Op* o) {
  o->ksr = o->kc >> (3 - o->ks);
  op_recalc(o);
}

static void op_calcBase(Op* o) {
  int n = o->kc7 & 15;
  int s = n - (n >> 2);
  double semi = (((o->kc7 >> 4) & 7) - 4) * 12 + (s - 8) + o->kf / 64.0;
  o->baseInc = OPM_BASE_INC * pow(2, semi / 12 + OPM_DT2_CENTS[o->dt2] / 1200);
  op_recalc(o);
}

static void op_setPitch(Op* o, int kc7, int kf) {
  o->kc7 = kc7; o->kf = kf;
  o->kc = (kc7 >> 2) & 31;
  op_calcBase(o);
  op_updateKsr(o);
}

static void op_setDt2(Op* o, int v) { o->dt2 = v; op_calcBase(o); }

static int op_rate(const Op* o, int state) {
  int base;
  switch (state) {
    case EG_ATT: base = o->ar * 2; break;
    case EG_DEC: base = o->dr * 2; break;
    case EG_SUS: base = o->sr * 2; break;
    default: base = o->rr * 4 + 2; break;
  }
  if (base == 0) return 0;
  int r = base + o->ksr;
  return r > 63 ? 63 : r;
}

static void op_setKey(Op* o, int on) {
  if (on == o->keyOn) return;
  o->keyOn = on;
  if (on) {
    o->phase = 0;
    o->state = EG_ATT;
    o->ssgInv = ((o->ssg & 8) && (o->ssg & 4)) ? 1 : 0;
    if (op_rate(o, EG_ATT) >= 62) { o->att = 0; o->state = EG_DEC; }
  } else if (o->state != EG_REL) {
    o->state = EG_REL;
    if ((o->ssg & 8) && o->ssgInv) o->att = (0x200 - o->att) & 0x3ff;
    o->ssgInv = 0;
  }
}

static void op_clockSsg(Op* o) {
  if (!(o->ssg & 8) || o->att < 0x200) return;
  int mode = o->ssg & 7;
  if (mode & 1) {
    o->ssgInv = ((((mode >> 2) ^ (mode >> 1)) & 1) == 1) ? 1 : 0;
    if (o->state != EG_ATT) o->att = o->ssgInv ? 0x200 : 0x3ff;
  } else {
    if (mode & 2) o->ssgInv = !o->ssgInv;
    else o->phase = 0;
    if (o->state != EG_ATT) {
      if (op_rate(o, EG_ATT) < 62) o->state = EG_ATT;
      else { o->att = 0; o->state = EG_DEC; }
    }
  }
}

static void op_clockEnv(Op* o, int cnt) {
  if (o->state < EG_REL) op_clockSsg(o);

  if (o->state == EG_ATT && o->att == 0) o->state = EG_DEC;
  if (o->state == EG_DEC) {
    int sl = o->sl == 15 ? 0x3e0 : (o->sl << 5);
    if (o->att >= sl) o->state = EG_SUS;
  }

  int rate = op_rate(o, o->state);
  if (rate == 0) return;
  int sh = rate >> 2;
  int idx;
  if (sh <= 11) {
    int s = 11 - sh;
    if (cnt & ((1 << s) - 1)) return;
    idx = (cnt >> s) & 7;
  } else {
    idx = cnt & 7;
  }
  int inc = (int)((EG_INC[rate] >> (idx * 4)) & 15);
  if (inc == 0) return;

  if (o->state == EG_ATT) {
    if (rate < 62) o->att += ((~o->att) * inc) >> 4;
  } else {
    if (!(o->ssg & 8)) o->att += inc;
    else if (o->att < 0x200) o->att += 4 * inc;
    if (o->att >= 0x400) o->att = 0x3ff;
  }
  if (o->att < 0) o->att = 0;
}

static inline double op_calc(Op* o, double mod, int am) {
  int e = o->att;
  if (o->noise) {
    if (o->am) e += am;
    e += o->tl << 3;
    if (e > 0x3ff) e = 0x3ff;
    double tg = ENV_AMP[e];
    o->amp += (tg - o->amp) * AMP_K;
    return o->noiseBit ? o->amp : -o->amp;
  }
  if ((o->ssg & 8) && o->ssgInv) e = (0x200 - e) & 0x3ff;
  if (o->am) e += am;
  e += o->tl << 3;
  if (e > 0x3ff) e = 0x3ff;
  double t = o->phase * (SIN_N / 1048576.0) + mod * (SIN_N / 1024.0) + 65536;
  int i = (int)t;
  double f = t - i;
  int k = i & (SIN_N - 1);
  double a = SIN_TAB[k];
  double tg = ENV_AMP[e];
  o->amp += (tg - o->amp) * AMP_K;
  if (tg == 0 && o->amp < 1e-3) o->amp = 0;
  return (a + (SIN_TAB[k + 1] - a) * f) * o->amp;
}

typedef struct {
  Op ops[4];
  int algorithm, feedback, panLeft, panRight;
  double fb0, fb1, lastOut, dcOff;
  int dcPend;
  int amsReg, pmsReg, kc, kf;
} Ch;

static void ch_init(Ch* c) {
  memset(c, 0, sizeof *c);
  for (int i = 0; i < 4; i++) op_init(&c->ops[i]);
  c->panLeft = 1; c->panRight = 1;
}

static double ch_render(Ch* c, int am) {
  Op *o1 = &c->ops[0], *o2 = &c->ops[1], *o3 = &c->ops[2], *o4 = &c->ops[3];

  if (o1->att >= 0x3ff && o2->att >= 0x3ff && o3->att >= 0x3ff && o4->att >= 0x3ff &&
      o1->state == EG_REL && o2->state == EG_REL && o3->state == EG_REL && o4->state == EG_REL &&
      !((o1->ssg | o2->ssg | o3->ssg | o4->ssg) & 8)) {
    c->fb0 = c->fb1 = 0;
    c->lastOut = 0; c->dcOff = 0;
    return 0;
  }

  double fbMod = c->feedback ? (c->fb0 + c->fb1) * FB_SCALE[c->feedback] : 0;
  double v1 = op_calc(o1, fbMod, am);
  c->fb0 = c->fb1;
  c->fb1 = v1;

  double out, v2, v3;
  switch (c->algorithm) {
    case 0:
      v2 = op_calc(o2, v1 * 0.5, am);
      v3 = op_calc(o3, v2 * 0.5, am);
      out = op_calc(o4, v3 * 0.5, am);
      break;
    case 1:
      v2 = op_calc(o2, 0, am);
      v3 = op_calc(o3, (v1 + v2) * 0.5, am);
      out = op_calc(o4, v3 * 0.5, am);
      break;
    case 2:
      v2 = op_calc(o2, 0, am);
      v3 = op_calc(o3, v2 * 0.5, am);
      out = op_calc(o4, (v1 + v3) * 0.5, am);
      break;
    case 3:
      v2 = op_calc(o2, v1 * 0.5, am);
      v3 = op_calc(o3, 0, am);
      out = op_calc(o4, (v2 + v3) * 0.5, am);
      break;
    case 4:
      v2 = op_calc(o2, v1 * 0.5, am);
      v3 = op_calc(o3, 0, am);
      out = v2 + op_calc(o4, v3 * 0.5, am);
      break;
    case 5: {
      double m = v1 * 0.5;
      double a2 = op_calc(o2, m, am);
      double a3 = op_calc(o3, m, am);
      double a4 = op_calc(o4, m, am);
      out = a2 + a3 + a4;
      break;
    }
    case 6: {
      v2 = op_calc(o2, v1 * 0.5, am);
      double a3 = op_calc(o3, 0, am);
      double a4 = op_calc(o4, 0, am);
      out = v2 + a3 + a4;
      break;
    }
    default: {
      double a2 = op_calc(o2, 0, am);
      double a3 = op_calc(o3, 0, am);
      double a4 = op_calc(o4, 0, am);
      out = v1 + a2 + a3 + a4;
      break;
    }
  }

  double p;
  p = o1->phase + o1->phaseStep; o1->phase = p >= 1048576 ? p - 1048576 : p;
  p = o2->phase + o2->phaseStep; o2->phase = p >= 1048576 ? p - 1048576 : p;
  p = o3->phase + o3->phaseStep; o3->phase = p >= 1048576 ? p - 1048576 : p;
  p = o4->phase + o4->phaseStep; o4->phase = p >= 1048576 ? p - 1048576 : p;

  if (c->dcPend) { c->dcPend = 0; c->dcOff = c->lastOut - out; }
  if (c->dcOff != 0) {
    out += c->dcOff; c->dcOff *= DECLICK_K;
    if (c->dcOff < 1e-2 && c->dcOff > -1e-2) c->dcOff = 0;
  }
  c->lastOut = out;
  if (out > 6000 || out < -6000) out = softClip(out);
  return out;
}

// ---------------------------------------------------------------------
//  YM2151
// ---------------------------------------------------------------------
typedef struct {
  double outRate, clock;
  Ch channels[8];
  double levels[8];
  double tapSum[8], tapOut[8];
  int tapFmCnt;
  double fmRate, fmHiStep;
  int egSub, egCnt, osSub;
  int lfoTimer, lfoOverflow, lfoAdd, lfoCounter, lfoWave, pmd, amd, lfa;
  double lfp;
  int noiseEn;
  double noiseStep, noiseAcc;
  int noiseRng;
  double fmL, fmR, fmAcc, fmPrevL, fmPrevR, fmCurL, fmCurR;
  OutFilter fmFiltL, fmFiltR;
  double dcCoef, dcL, dcR, prevL, prevR;
} OPM;

static void opm_updatePm(OPM* m) {
  double x = m->lfp / 128;
  for (int c = 0; c < 8; c++) {
    Ch* ch = &m->channels[c];
    double mul = ch->pmsReg ? pow(2, (x * OPM_PMS_CENTS[ch->pmsReg]) / 1200) : 1;
    for (int k = 0; k < 4; k++) {
      Op* op = &ch->ops[k];
      if (op->pmMul != mul) { op->pmMul = mul; op_recalc(op); }
    }
  }
}

static void opm_lfoUpdate(OPM* m) {
  int p = (m->lfoCounter >> 4) & 0xff;
  int am, pm;
  switch (m->lfoWave) {
    case 0: am = 255 - p; pm = p < 128 ? p : p - 256; break;
    case 1: am = p < 128 ? 255 : 0; pm = p < 128 ? 127 : -128; break;
    case 2:
      am = p < 128 ? p << 1 : (255 - p) << 1;
      pm = p < 64 ? p * 2 : p < 192 ? (128 - p) * 2 : (p - 256) * 2;
      if (pm > 127) pm = 127; else if (pm < -128) pm = -128;
      break;
    default:
      am = (int)(rnd32() & 255);
      pm = (int)(rnd32() & 255) - 128;
      break;
  }
  m->lfa = (am * m->amd) >> 7;
  m->lfp = (double)(pm * m->pmd) / 127;
  opm_updatePm(m);
}

static void opm_init(OPM* m, double outRate, double clock) {
  memset(m, 0, sizeof *m);
  m->outRate = outRate;
  m->clock = clock ? clock : 3579545;
  for (int i = 0; i < 8; i++) ch_init(&m->channels[i]);
  for (int i = 0; i < 8; i++) { m->channels[i].amsReg = 0; }
  m->fmRate = m->clock / 64;
  m->fmHiStep = (m->fmRate * FM_OS) / outRate;
  m->lfoOverflow = 1 << 18;
  m->lfoAdd = 16;
  m->noiseRng = 0x1ffff;
  double nyq = outRate / 2, fmFs = m->fmRate * FM_OS;
  double fc = FM_LOWPASS_HZ < nyq * 0.9 ? FM_LOWPASS_HZ : nyq * 0.9;
  of_design(&m->fmFiltL, fmFs, fc, FM_SHELF_HZ, FM_SHELF_DB);
  of_design(&m->fmFiltR, fmFs, fc, FM_SHELF_HZ, FM_SHELF_DB);
  m->dcCoef = pow(0.9995, 44100 / outRate);
  opm_lfoUpdate(m);
}

static void opm_applyPitch(Ch* ch) {
  for (int i = 0; i < 4; i++) op_setPitch(&ch->ops[i], ch->kc, ch->kf);
}

static void opm_write(OPM* m, int addr, int data) {
  addr &= 0xff; data &= 0xff;
  if (addr < 0x20) {
    switch (addr) {
      case 0x01:
        if (data & 2) { m->lfoCounter = 0; m->lfoTimer = 0; opm_lfoUpdate(m); }
        break;
      case 0x08: {
        Op* ops = m->channels[data & 7].ops;
        for (int k = 0; k < 4; k++) op_setKey(&ops[OP_ORDER[k]], (data & (8 << k)) != 0);
        if (data & 0x78) m->channels[data & 7].dcPend = 1;
        break;
      }
      case 0x0f:
        m->noiseEn = (data & 0x80) != 0;
        m->noiseStep = 2.0 / (32 - (data & 0x1f));
        m->channels[7].ops[3].noise = m->noiseEn;
        break;
      case 0x18:
        m->lfoOverflow = 1 << (18 - (data >> 4));
        m->lfoAdd = 16 + (data & 15);
        break;
      case 0x19:
        if (data & 0x80) m->pmd = data & 0x7f; else m->amd = data & 0x7f;
        opm_lfoUpdate(m);
        break;
      case 0x1b:
        m->lfoWave = data & 3;
        opm_lfoUpdate(m);
        break;
    }
    return;
  }

  Ch* ch = &m->channels[addr & 7];
  if (addr < 0x40) {
    switch (addr & 0xf8) {
      case 0x20:
        ch->panRight = (data & 0x80) != 0;
        ch->panLeft = (data & 0x40) != 0;
        ch->feedback = (data >> 3) & 7;
        ch->algorithm = data & 7;
        break;
      case 0x28: ch->kc = data & 0x7f; opm_applyPitch(ch); break;
      case 0x30: ch->kf = data >> 2; opm_applyPitch(ch); break;
      case 0x38:
        ch->pmsReg = (data >> 4) & 7;
        ch->amsReg = data & 3;
        opm_updatePm(m);
        break;
    }
    return;
  }

  Op* op = &ch->ops[OP_ORDER[(addr >> 3) & 3]];
  switch (addr & 0xe0) {
    case 0x40:
      op->det = (data >> 4) & 7;
      op->mul2 = (data & 0x0f) ? (data & 0x0f) * 2 : 1;
      op_recalc(op);
      break;
    case 0x60: op->tl = data & 0x7f; break;
    case 0x80:
      op->ks = (data >> 6) & 3;
      op->ar = data & 0x1f;
      op_updateKsr(op);
      break;
    case 0xa0:
      op->am = (data >> 7) & 1;
      op->dr = data & 0x1f;
      break;
    case 0xc0:
      op->sr = data & 0x1f;
      op_setDt2(op, (data >> 6) & 3);
      break;
    case 0xe0:
      op->sl = (data >> 4) & 0x0f;
      op->rr = data & 0x0f;
      break;
  }
}

static void opm_nativeTick(OPM* m) {
  if (m->pmd | m->amd) {
    if (++m->lfoTimer >= m->lfoOverflow) {
      m->lfoTimer -= m->lfoOverflow;
      m->lfoCounter = (m->lfoCounter + m->lfoAdd) & 0xfff;
      opm_lfoUpdate(m);
    }
  }
  if (++m->egSub >= 3) {
    m->egSub = 0;
    m->egCnt = (m->egCnt + 1) & 0xfffff;
    int cnt = m->egCnt;
    for (int i = 0; i < 8; i++) {
      Op* o = m->channels[i].ops;
      op_clockEnv(&o[0], cnt); op_clockEnv(&o[1], cnt); op_clockEnv(&o[2], cnt); op_clockEnv(&o[3], cnt);
    }
  }
  if (m->noiseEn) {
    m->noiseAcc += m->noiseStep;
    while (m->noiseAcc >= 1) {
      m->noiseAcc -= 1;
      int r = m->noiseRng;
      m->noiseRng = (r >> 1) | ((((r ^ (r >> 3)) & 1) ^ 1) << 16);
    }
    m->channels[7].ops[3].noiseBit = m->noiseRng & 1;
  }
}

static void opm_genFMHi(OPM* m) {
  if (++m->osSub >= FM_OS) { m->osSub = 0; opm_nativeTick(m); }
  double l = 0, r = 0;
  int lfa = m->lfa;
  for (int i = 0; i < 8; i++) {
    Ch* ch = &m->channels[i];
    double s = ch_render(ch, ch->amsReg ? (lfa << (ch->amsReg - 1)) : 0);
    m->tapSum[i] += s;
    double a = s < 0 ? -s : s;
    m->levels[i] = a > m->levels[i] ? a : m->levels[i] * 0.99998;
    if (ch->panLeft) l += s;
    if (ch->panRight) r += s;
  }
  m->fmL = l;
  m->fmR = r;
  m->tapFmCnt++;
}

static void opm_render(OPM* m, double* outL, double* outR) {
  m->fmAcc += m->fmHiStep;
  while (m->fmAcc >= 1) {
    m->fmAcc -= 1;
    opm_genFMHi(m);
    m->fmPrevL = m->fmCurL; m->fmPrevR = m->fmCurR;
    m->fmCurL = of_process(&m->fmFiltL, m->fmL);
    m->fmCurR = of_process(&m->fmFiltR, m->fmR);
  }
  if (m->tapFmCnt > 0) {
    double k = FM_GAIN / m->tapFmCnt;
    for (int i = 0; i < 8; i++) { m->tapOut[i] = m->tapSum[i] * k; m->tapSum[i] = 0; }
    m->tapFmCnt = 0;
  }
  double ft = m->fmAcc;
  double mixL = (m->fmPrevL + (m->fmCurL - m->fmPrevL) * ft) * FM_GAIN;
  double mixR = (m->fmPrevR + (m->fmCurR - m->fmPrevR) * ft) * FM_GAIN;
  double k = m->dcCoef;
  double oL = mixL - m->prevL + k * m->dcL;
  double oR = mixR - m->prevR + k * m->dcR;
  m->prevL = mixL; m->prevR = mixR;
  m->dcL = flush(oL); m->dcR = flush(oR);
  *outL = oL; *outR = oR;
}

// ---------------------------------------------------------------------
//  MSM6258
// ---------------------------------------------------------------------
typedef struct {
  double outRate;
  uint32_t clock;
  int divIdx, out12;
  uint8_t clockBytes[4];
  uint8_t fifo[MSM_FIFO];
  int fRead, fWrite, fCount;
  int mute, playing;
  int signal, stepIdx, shift;
  int panL, panR;
  double h0, h1, h2, h3, acc, dac;
  Biquad filtL[2], filtR[2];
  double dcCoef, dcL, dcR, dprevL, dprevR;
  double level, tapOut;
  double chipRate, step;
} MSM;

static void msm_updateRate(MSM* m) {
  m->chipRate = (double)m->clock / MSM_DIVIDERS[m->divIdx];
  m->step = m->chipRate / m->outRate;
  double a = m->chipRate * 0.45, b = m->outRate * 0.45;
  double fc = a < b ? a : b;
  static const double qs[2] = {0.5412, 1.3066};
  for (int i = 0; i < 2; i++) {
    bq_lowpass(&m->filtL[i], m->outRate, fc, qs[i]);
    bq_lowpass(&m->filtR[i], m->outRate, fc, qs[i]);
  }
}

static void msm_init(MSM* m, double outRate, uint32_t clock, int flags) {
  memset(m, 0, sizeof *m);
  m->outRate = outRate;
  m->clock = clock ? clock : 8000000u;
  m->divIdx = flags & 3;
  m->out12 = (flags & 8) != 0;
  m->clockBytes[0] = m->clock & 255; m->clockBytes[1] = (m->clock >> 8) & 255;
  m->clockBytes[2] = (m->clock >> 16) & 255; m->clockBytes[3] = (m->clock >> 24) & 255;
  m->signal = -2;
  m->panL = 1; m->panR = 1;
  for (int i = 0; i < 2; i++) { bq_init(&m->filtL[i]); bq_init(&m->filtR[i]); }
  m->dcCoef = pow(0.9995, 44100 / outRate);
  msm_updateRate(m);
}

static void msm_write(MSM* m, int addr, int data) {
  data &= 0xff;
  switch (addr & 0x7f) {
    case 0x00:
      if (data & 1) m->playing = 0;
      else if (data & 2) {
        if (!m->playing) { m->playing = 1; m->signal = -2; m->stepIdx = 0; m->shift = 0; }
      }
      break;
    case 0x01:
      if (!m->mute && m->fCount < MSM_FIFO) {
        m->fifo[m->fWrite] = (uint8_t)data;
        m->fWrite = (m->fWrite + 1) & (MSM_FIFO - 1);
        m->fCount++;
      }
      break;
    case 0x02:
      m->panL = !(data & 1);
      m->panR = !(data & 2);
      break;
    case 0x08:
      m->divIdx = data & 3;
      msm_updateRate(m);
      break;
    case 0x09: case 0x0a: case 0x0b: case 0x0c: {
      m->clockBytes[(addr & 0x7f) - 9] = (uint8_t)data;
      if ((addr & 0x7f) == 0x0c) {
        uint32_t c = (uint32_t)m->clockBytes[0] | ((uint32_t)m->clockBytes[1] << 8) |
                     ((uint32_t)m->clockBytes[2] << 16) | ((uint32_t)m->clockBytes[3] << 24);
        if (c) { m->clock = c; msm_updateRate(m); }
      }
      break;
    }
    default: break;
  }
}

static double msm_tick(MSM* m) {
  if (!m->playing) {
    m->dac *= 0.85;
    if (m->dac < 1 && m->dac > -1) m->dac = 0;
    return m->dac;
  }
  if (m->fCount > 0) {
    int nib = (m->fifo[m->fRead] >> m->shift) & 15;
    m->shift ^= 4;
    if (m->shift == 0) { m->fRead = (m->fRead + 1) & (MSM_FIFO - 1); m->fCount--; }
    int sg = m->signal + MSM_DIFF[m->stepIdx * 16 + nib];
    m->signal = sg > 2047 ? 2047 : sg < -2048 ? -2048 : sg;
    int st = m->stepIdx + MSM_INDEX_SHIFT[nib & 7];
    m->stepIdx = st > 48 ? 48 : st < 0 ? 0 : st;
  }
  m->dac = m->out12 ? (double)(m->signal * 16) : (double)((m->signal & ~3) * 16);
  return m->dac;
}

static void msm_render(MSM* m, double* outL, double* outR) {
  m->acc += m->step;
  while (m->acc >= 1) {
    m->acc -= 1;
    m->h0 = m->h1; m->h1 = m->h2; m->h2 = m->h3;
    m->h3 = msm_tick(m);
  }
  double v = cubic(m->h0, m->h1, m->h2, m->h3, m->acc);
  m->tapOut = v * MSM_GAIN;
  double a = v < 0 ? -v : v;
  double lv = a / 32768;
  m->level = lv > m->level ? lv : m->level * 0.99998;

  double l = m->panL ? v : 0, r = m->panR ? v : 0;
  l = bq_process(&m->filtL[1], bq_process(&m->filtL[0], l)) * MSM_GAIN;
  r = bq_process(&m->filtR[1], bq_process(&m->filtR[0], r)) * MSM_GAIN;
  double k = m->dcCoef;
  double oL = l - m->dprevL + k * m->dcL;
  double oR = r - m->dprevR + k * m->dcR;
  m->dprevL = l; m->dprevR = r;
  m->dcL = flush(oL); m->dcR = flush(oR);
  *outL = oL; *outR = oR;
}

// ---------------------------------------------------------------------
//  プレイヤー
// ---------------------------------------------------------------------
#define MAX_BLOCK 4096
#define TAP_ROWS 10                 // 0..8: チャンネル別 (FM1-8, ADPCM) / 9: 最終ミックス

static struct {
  int loaded, has2151, hasMsm;
  OPM opm; MSM msm;
  double outRate, vgmPerOut;
  double* ev_t; uint8_t *ev_type, *ev_addr, *ev_data; int ev_n;
  int ev_idx;
  double cur, total, loopOffset;
  int playing, ended, loopEnabled, loops;
  double fadeG;
  int tapCount;
  // 2151 / msm の初期化パラメータ (stop/seek 用)
  double clk2151; uint32_t clkMsm; int msmFlags;
} P;

static float OUT_L[MAX_BLOCK], OUT_R[MAX_BLOCK];
static float TAPBUF[TAP_ROWS][MAX_BLOCK];
static double LEVELS[9];

EXPORT("x68_init") void x68_init(void) { init_tables(); }

// ---- イベントバッファ ----
EXPORT("x68_ev_alloc") int x68_ev_alloc(int n) {
  free(P.ev_t); free(P.ev_type); free(P.ev_addr); free(P.ev_data);
  P.ev_t = (double*)malloc((size_t)n * sizeof(double) + 8);
  P.ev_type = (uint8_t*)malloc((size_t)n + 8);
  P.ev_addr = (uint8_t*)malloc((size_t)n + 8);
  P.ev_data = (uint8_t*)malloc((size_t)n + 8);
  P.ev_n = (P.ev_t && P.ev_type && P.ev_addr && P.ev_data) ? n : 0;
  return P.ev_n == n;
}
EXPORT("x68_ev_t") double* x68_ev_t(void) { return P.ev_t; }
EXPORT("x68_ev_type") uint8_t* x68_ev_type(void) { return P.ev_type; }
EXPORT("x68_ev_addr") uint8_t* x68_ev_addr(void) { return P.ev_addr; }
EXPORT("x68_ev_data") uint8_t* x68_ev_data(void) { return P.ev_data; }

static void create_chips(void) {
  P.has2151 = P.clk2151 > 0;
  P.hasMsm = P.clkMsm > 0;
  if (P.has2151) opm_init(&P.opm, P.outRate, P.clk2151);
  if (P.hasMsm) msm_init(&P.msm, P.outRate, P.clkMsm, P.msmFlags);
  P.tapCount = (P.has2151 ? 8 : 0) + (P.hasMsm ? 1 : 0);
}

// ev_alloc 後にイベントを書き込んでから呼ぶ
EXPORT("x68_load") void x68_load(double outRate, double clk2151, double clkMsm, int msmFlags,
                                 double total, double loopOffset) {
  init_tables();
  P.outRate = outRate;
  P.vgmPerOut = 44100.0 / outRate;
  P.clk2151 = clk2151; P.clkMsm = (uint32_t)clkMsm; P.msmFlags = msmFlags;
  P.total = total; P.loopOffset = loopOffset;
  P.ev_idx = 0; P.cur = 0;
  P.playing = 0; P.ended = 0; P.loopEnabled = 1; P.loops = 0; P.fadeG = 0;
  create_chips();
  memset(LEVELS, 0, sizeof LEVELS);
  P.loaded = 1;
}

EXPORT("x68_play") void x68_play(void) { P.playing = 1; }
EXPORT("x68_pause") void x68_pause(void) { P.playing = 0; }
EXPORT("x68_set_loop") void x68_set_loop(int on) { P.loopEnabled = on; }
EXPORT("x68_stop") void x68_stop(void) {
  P.playing = 0; P.cur = 0; P.ev_idx = 0; create_chips();
}

static inline void dispatch(int i) {
  if (P.ev_type[i] == 0) { if (P.has2151) opm_write(&P.opm, P.ev_addr[i], P.ev_data[i]); }
  else if (P.ev_type[i] == 1) { if (P.hasMsm) msm_write(&P.msm, P.ev_addr[i], P.ev_data[i]); }
}

EXPORT("x68_seek") void x68_seek(double target) {
  create_chips();
  if (P.hasMsm) P.msm.mute = 1;
  int i = 0;
  while (i < P.ev_n && P.ev_t[i] <= target) { dispatch(i); i++; }
  if (P.hasMsm) P.msm.mute = 0;
  P.ev_idx = i;
  P.cur = target;
}

static inline void render_chips(double* l, double* r) {
  double a = 0, b = 0, x, y;
  if (P.has2151) { opm_render(&P.opm, &x, &y); a += x; b += y; }
  if (P.hasMsm) { msm_render(&P.msm, &x, &y); a += x; b += y; }
  *l = a; *r = b;
}

// 到達したイベントを反映 → チップ合成 → 時間を進める。終端なら 0 を返す
static int render_one_out(double* l, double* r) {
  int guard = 0;
  while (P.ev_idx < P.ev_n && P.ev_t[P.ev_idx] <= P.cur) {
    int i = P.ev_idx;
    if (P.ev_type[i] == 2) {
      if (P.loopEnabled && P.loopOffset >= 0 && guard++ < 4) {
        P.cur = P.loopOffset;
        int lo = 0, hi = P.ev_n;                      // 最初の t >= loopOffset
        while (lo < hi) { int mid = (lo + hi) >> 1; if (P.ev_t[mid] < P.loopOffset) lo = mid + 1; else hi = mid; }
        P.ev_idx = lo;
        P.loops++;
        continue;
      }
      P.ended = 1; P.playing = 0;
      return 0;
    }
    dispatch(i);
    P.ev_idx++;
    guard = 0;
  }
  render_chips(l, r);
  P.cur += P.vgmPerOut;
  return 1;
}

static inline double softOut(double x) {
  const double T = 0.85;
  if (x > T) return T + (1 - T) * tanh((x - T) / (1 - T));
  if (x < -T) return -T - (1 - T) * tanh((-x - T) / (1 - T));
  return x;
}

// n フレーム合成。チャンネル別タップは「実際に出力したフレーム」だけ前詰めで書く。戻り値: タップ数
EXPORT("x68_render") int x68_render(int n) {
  if (n > MAX_BLOCK) n = MAX_BLOCK;
  int tc = 0;
  if (!P.loaded) {
    for (int i = 0; i < n; i++) { OUT_L[i] = 0; OUT_R[i] = 0; }
    return 0;
  }
  for (int i = 0; i < n; i++) {
    int live = P.playing && !P.ended;
    P.fadeG += ((live ? 1 : 0) - P.fadeG) * 0.0015;
    if (!live && P.fadeG < 1e-4) { P.fadeG = 0; OUT_L[i] = 0; OUT_R[i] = 0; continue; }
    double l, r;
    if (live) {
      if (!render_one_out(&l, &r)) { OUT_L[i] = 0; OUT_R[i] = 0; continue; }
    } else {
      render_chips(&l, &r);
    }
    double g = P.fadeG;
    float ol = (float)softOut(l * g), orr = (float)softOut(r * g);
    OUT_L[i] = ol; OUT_R[i] = orr;
    int row = 0;
    if (P.has2151) for (int k = 0; k < 8; k++) TAPBUF[row++][tc] = (float)P.opm.tapOut[k];
    if (P.hasMsm) TAPBUF[row++][tc] = (float)P.msm.tapOut;
    TAPBUF[9][tc] = (float)(((double)ol + (double)orr) * 0.5);
    tc++;
  }
  // レベルメータ用
  if (P.has2151) for (int k = 0; k < 8; k++) LEVELS[k] = P.opm.levels[k];
  if (P.hasMsm) LEVELS[8] = P.msm.level;
  return tc;
}

EXPORT("x68_out_l") float* x68_out_l(void) { return OUT_L; }
EXPORT("x68_out_r") float* x68_out_r(void) { return OUT_R; }
EXPORT("x68_tap") float* x68_tap(void) { return &TAPBUF[0][0]; }
EXPORT("x68_levels") double* x68_levels(void) { return LEVELS; }
EXPORT("x68_tap_channels") int x68_tap_channels(void) { return P.tapCount; }
EXPORT("x68_cur") double x68_cur(void) { return P.cur; }
EXPORT("x68_flags") int x68_flags(void) { return (P.playing ? 1 : 0) | (P.ended ? 2 : 0); }
EXPORT("x68_loops") int x68_loops(void) { return P.loops; }
EXPORT("x68_max_block") int x68_max_block(void) { return MAX_BLOCK; }
