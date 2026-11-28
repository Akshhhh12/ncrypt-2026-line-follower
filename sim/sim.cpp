// Software-in-the-loop simulator for the line follower.
//
// Compiles one of the real sketches (FW_KIND 0 = Original, 1 = Safe,
// 2 = Competition) against a mock Arduino API whose clock, pins, ADC and
// motor driver are backed by a model of the robot: differential drive,
// N20 motors with deadband and lag, TB6612 drive/brake/coast modes, an
// RLS-08-like array 15 cm ahead of the axle (15 mm pitch, TCRT5000 blur,
// 5 V outputs clipped by the 3.1 V ADC, digital-only A8, optional LED on
// GPIO2), ADC noise, and hand-held calibration sweeps.
//
// Usage: sim_<fw>.exe --track N [--width 0.02] [--seed S | --nominal]
//                     [--cmd "set kp 0.03"]... [--traj file.csv] [--verbose]
// Prints one JSON line with the result.

#include "Arduino.h"
#include "Preferences.h"

#include <algorithm>
#include <functional>
#include <random>
#include <stdexcept>
#include <vector>

SimSerial Serial;

namespace sim {

struct Pt {
  double x, y;
};

struct Params {
  double L = 0.150, W = 0.120, D = 0.034, pitch = 0.015;
  double vbat = 7.9, vdead = 0.6, loadFactor = 0.85, tau = 0.045, amax = 6.0, mismatch = 1.0;
  double sigma = 0.0035, a8Thresh = 1.6, a2Clamp = 0.0, adcNoise = 12.0;
  double vWhite[8], vBlack[8];
  double lineW = 0.020;
};

struct Track {
  std::string name;
  std::vector<std::vector<Pt>> strokes;
  std::vector<Pt> path;
  std::vector<double> s;
};

struct Turtle {
  Track &t;
  Pt p{0, 0};
  double h = 0;
  bool pen = true;
  explicit Turtle(Track &tr) : t(tr) {
    t.strokes.push_back({p});
    t.path.push_back(p);
  }
  void add(Pt q) {
    t.path.push_back(q);
    if (pen) t.strokes.back().push_back(q);
    p = q;
  }
  void fwd(double len) {
    int n = (int)std::ceil(len / 0.002);
    Pt a = p;
    for (int k = 1; k <= n; k++) add({a.x + len * k / n * std::cos(h), a.y + len * k / n * std::sin(h)});
  }
  void arc(double R, double deg) {
    double sweep = deg * M_PI / 180.0;
    int n = (int)std::ceil(std::fabs(sweep) * R / 0.002);
    double h0 = h;
    if (sweep > 0) {
      Pt c{p.x - R * std::sin(h0), p.y + R * std::cos(h0)};
      for (int k = 1; k <= n; k++) {
        double f = h0 + sweep * k / n;
        add({c.x + R * std::sin(f), c.y - R * std::cos(f)});
      }
    } else {
      Pt c{p.x + R * std::sin(h0), p.y - R * std::cos(h0)};
      for (int k = 1; k <= n; k++) {
        double f = h0 + sweep * k / n;
        add({c.x - R * std::sin(f), c.y + R * std::cos(f)});
      }
    }
    h = h0 + sweep;
  }
  void corner(double deg) { h += deg * M_PI / 180.0; }
  void penUp() { pen = false; }
  void penDown() {
    pen = true;
    t.strokes.push_back({p});
  }
  void gap(double len) {
    penUp();
    fwd(len);
    penDown();
  }
};

static Track buildTrack(int id) {
  Track t;
  Turtle u(t);
  switch (id) {
    case 0:
      t.name = "curves";
      u.fwd(0.6); u.arc(0.30, 90); u.fwd(0.3); u.arc(0.30, -90); u.fwd(0.3);
      u.arc(0.20, 180); u.fwd(0.5); u.arc(0.25, -120); u.fwd(0.4);
      break;
    case 1:
      t.name = "corners90";
      u.fwd(0.8); u.corner(90); u.fwd(0.6); u.corner(90); u.fwd(0.4); u.corner(-90); u.fwd(0.4);
      u.corner(-90); u.fwd(0.7); u.corner(-90); u.fwd(0.5); u.corner(90); u.fwd(0.5);
      break;
    case 2:
      t.name = "zigzag";
      u.fwd(0.6); u.corner(90); u.fwd(0.25); u.corner(-90); u.fwd(0.25); u.corner(90); u.fwd(0.25);
      u.corner(-90); u.fwd(0.25); u.corner(-90); u.fwd(0.25); u.corner(90); u.fwd(0.5);
      break;
    case 3:
      t.name = "acute";
      u.fwd(0.7); u.corner(135); u.fwd(0.5); u.corner(-135); u.fwd(0.6);
      break;
    case 4:
      t.name = "gaps";
      u.fwd(0.6); u.gap(0.05); u.fwd(0.4); u.gap(0.10); u.fwd(0.4); u.arc(0.5, 20);
      u.penUp(); u.arc(0.5, 8); u.penDown(); u.arc(0.5, 20); u.fwd(0.5);
      break;
    case 5:
      t.name = "figure8";
      u.fwd(0.6); u.arc(0.3, 270); u.fwd(0.6); u.arc(0.3, -270); u.fwd(0.25);
      break;
    case 6:
      t.name = "scurves";
      u.fwd(0.4); u.arc(0.15, 90); u.arc(0.15, -180); u.arc(0.15, 180); u.arc(0.15, -90); u.fwd(0.4);
      break;
    case 7:
    default:
      t.name = "mixed";
      u.fwd(0.5); u.arc(0.25, 90); u.fwd(0.25); u.corner(-90); u.fwd(0.35); u.arc(0.2, -90);
      u.fwd(0.3); u.corner(90); u.fwd(0.2); u.gap(0.05); u.fwd(0.3); u.corner(135); u.fwd(0.35);
      u.arc(0.3, -100); u.fwd(0.4);
      break;
  }
  t.s.resize(t.path.size());
  t.s[0] = 0;
  for (size_t i = 1; i < t.path.size(); i++) {
    t.s[i] = t.s[i - 1] + std::hypot(t.path[i].x - t.path[i - 1].x, t.path[i].y - t.path[i - 1].y);
  }
  return t;
}

// ---------------- distance grid over the black tape ----------------
struct Seg {
  Pt a, b;
};
static std::vector<Seg> segs;
static std::vector<std::vector<int>> grid;
static double gx0, gy0, gcell = 0.02;
static int gnx, gny;
static double gmargin;

static void buildGrid(const Track &t, double margin) {
  gmargin = margin;
  double minx = 1e9, miny = 1e9, maxx = -1e9, maxy = -1e9;
  segs.clear();
  for (auto &st : t.strokes) {
    for (size_t i = 1; i < st.size(); i++) segs.push_back({st[i - 1], st[i]});
    for (auto &q : st) {
      minx = std::min(minx, q.x); miny = std::min(miny, q.y);
      maxx = std::max(maxx, q.x); maxy = std::max(maxy, q.y);
    }
  }
  gx0 = minx - 1.0; gy0 = miny - 1.0;
  gnx = (int)((maxx - minx + 2.0) / gcell) + 1;
  gny = (int)((maxy - miny + 2.0) / gcell) + 1;
  grid.assign((size_t)gnx * gny, {});
  for (int k = 0; k < (int)segs.size(); k++) {
    const Seg &s = segs[k];
    int x0 = (int)((std::min(s.a.x, s.b.x) - margin - gx0) / gcell);
    int x1 = (int)((std::max(s.a.x, s.b.x) + margin - gx0) / gcell);
    int y0 = (int)((std::min(s.a.y, s.b.y) - margin - gy0) / gcell);
    int y1 = (int)((std::max(s.a.y, s.b.y) + margin - gy0) / gcell);
    for (int ix = std::max(0, x0); ix <= std::min(gnx - 1, x1); ix++)
      for (int iy = std::max(0, y0); iy <= std::min(gny - 1, y1); iy++) grid[(size_t)ix * gny + iy].push_back(k);
  }
}

static double segDist(Pt p, const Seg &s) {
  double dx = s.b.x - s.a.x, dy = s.b.y - s.a.y;
  double l2 = dx * dx + dy * dy;
  double u = l2 > 0 ? ((p.x - s.a.x) * dx + (p.y - s.a.y) * dy) / l2 : 0;
  u = std::max(0.0, std::min(1.0, u));
  return std::hypot(p.x - (s.a.x + u * dx), p.y - (s.a.y + u * dy));
}

static double nearestTape(Pt p) {
  int ix = (int)((p.x - gx0) / gcell), iy = (int)((p.y - gy0) / gcell);
  if (ix < 0 || iy < 0 || ix >= gnx || iy >= gny) return 1e9;
  double best = 1e9;
  for (int k : grid[(size_t)ix * gny + iy]) best = std::min(best, segDist(p, segs[k]));
  return best;
}

// ---------------- world state ----------------
static Params P;
static Track T;
static std::mt19937 rng(1);
static std::normal_distribution<double> gauss(0.0, 1.0);

static uint64_t nowUs = 0, physUs = 0;
static const uint64_t PHYS_DT_US = 250;
static int pinLevel[40];
static int pwmDuty[40];
static bool a8State = false;
static bool button = false;
static int adcCostUs = 25;      // per analogRead (ADC2 +10 us)
static int deadChannel = -1;    // channel stuck at the white level (broken wire / bad sensor)

static double x = 0, y = 0, th = 0, vL = 0, vR = 0;
static double kvL = 0, kvR = 0;
static bool handMode = true;
static std::function<void(double, double &, double &, double &)> handPose;

static Pt startPose{0, 0};
static double startHeading = 0;
static Pt whitePos{0, 0};

// run bookkeeping
struct Result {
  bool ok = false;
  double runTime = 0, progress = 0, maxOff = 0;
  std::string reason = "sim end";
  int pivots = 0;
};
static Result R;
static bool runStarted = false;
static double runStartS = 0;
static size_t pathIdx = 0;
static double stoppedSince = -1;
static double maxRunS = 60;
static int fwKind = 2;
struct SimDone {};

static FILE *traj = nullptr;
static double lastTrajS = -1;
static std::function<int()> fwState;
static std::function<void(double)> fwDebug;   // --debug: called when the firmware state changes
static bool debugOn = false;
static int lastDbgState = -99;

static double Phi(double z) { return 0.5 * std::erfc(-z / std::sqrt(2.0)); }

static Pt sensorPos(int i) {
  double lat = (3.5 - i) * P.pitch;   // + = left of the robot
  double bx = x + P.L * std::cos(th), by = y + P.L * std::sin(th);
  return {bx - lat * std::sin(th), by + lat * std::cos(th)};
}

static double coverage(Pt p) {
  double d = nearestTape(p);
  if (d > 0.5) return 0;
  double hw = P.lineW / 2;
  return Phi((hw - d) / P.sigma) - Phi((-hw - d) / P.sigma);
}

static bool lifted = false;      // robot picked up: no reflection, every sensor reads "black"

static double sensorVolt(int i) {
  if (lifted) return P.vBlack[i];
  if (i == deadChannel) return P.vWhite[i];
  double c = coverage(sensorPos(i));
  double v = P.vWhite[i] + (P.vBlack[i] - P.vWhite[i]) * c;
  if (i == 6 && P.a2Clamp > 0 && v > P.a2Clamp) v = P.a2Clamp + (v - P.a2Clamp) * 0.15;
  return v;
}

static int chanOfPin(int pin) {
  static const int pins[8] = {22, 33, 32, 34, 35, 12, 2, 15};
  for (int i = 0; i < 8; i++)
    if (pins[i] == pin) return i;
  return -1;
}

// TB6612 channel -> voltage across the motor (+ = robot forward)
static double motorVolt(int in1, int in2, int pwmPin, int &mode) {
  if (!pinLevel[23]) { mode = 2; return 0; }            // STBY low: outputs off (coast)
  int a = pinLevel[in1], b = pinLevel[in2];
  if (a == b) { mode = a ? 1 : 2; return 0; }           // H/H short brake, L/L stop (coast)
  mode = 0;
  double duty = pwmDuty[pwmPin] >= 255 ? 1.0 : pwmDuty[pwmPin] / 256.0;
  double sign = (a == 0 && b == 1) ? 1.0 : -1.0;        // motors are mounted reversed
  return sign * duty * P.vbat;
}

static void wheel(double &v, double V, int mode, double kv, double dt) {
  double target = 0, tau = P.tau;
  if (mode == 2) tau = P.tau * 4;
  else if (mode == 1) tau = P.tau * 0.6;
  else {
    double a = std::fabs(V) - P.vdead;
    target = a > 0 ? std::copysign(a * kv, V) : 0;
  }
  double acc = (target - v) / tau;
  acc = std::max(-P.amax, std::min(P.amax, acc));
  v += acc * dt;
}

static void scenario(double t);

static void step(double dt) {
  double t = physUs * 1e-6;
  if (handMode) {
    handPose(t, x, y, th);
    vL = vR = 0;
  } else {
    int mA, mB;
    double VA = motorVolt(26, 27, 25, mA);
    double VB = motorVolt(18, 19, 14, mB);
    wheel(vL, VA, mA, kvL, dt);
    wheel(vR, VB, mB, kvR, dt);
    double v = 0.5 * (vL + vR), w = (vR - vL) / P.W;
    x += v * std::cos(th + 0.5 * w * dt) * dt;
    y += v * std::sin(th + 0.5 * w * dt) * dt;
    th += w * dt;
  }
  scenario(t);
}

static void advance(uint64_t us) {
  nowUs += us;
  while (physUs + PHYS_DT_US <= nowUs) {
    physUs += PHYS_DT_US;
    step(PHYS_DT_US * 1e-6);
  }
}

// ---------------- scenario scripts ----------------
static std::vector<std::string> commands;
static bool setupDone = false;
static bool cmdsSent = false;

static void placeAtStart(double, double &px, double &py, double &pth) {
  px = startPose.x; py = startPose.y; pth = startHeading;
}

static void sweepPose(double t, double t0, double &px, double &py, double &pth) {
  double off = 0.08 * std::sin(2 * M_PI * (t - t0) / 1.6);
  px = startPose.x - off * std::sin(startHeading);
  py = startPose.y + off * std::cos(startHeading);
  pth = startHeading;
}

static std::vector<std::string> postCmds;   // sent after the run ends (e.g. "dump")
static bool postPhase = false;
static double postUntil = 0;
// safety-event tests: lift the robot / hold BOOT at a run time, then watch
static double liftAt = -1, pressAt = -1, pressFor = 0, observeS = 0;
static double haltAt = -1;
static int restarts = 0;
static bool stbyWasLow = false;

static void finish(bool ok, const std::string &why, double t) {
  R.ok = ok;
  R.reason = why;
  R.runTime = t - runStartS;
  if (!postCmds.empty()) {
    postPhase = true;
    postUntil = t + 30;
    handMode = true;
    button = false;
    for (auto &c : postCmds) Serial.in += c + "\n";
    return;
  }
  throw SimDone{};
}

static std::string lastStopReason() {
  const std::string &o = Serial.out;
  const char *keys[] = {"stop reason: ", "STOPPED: "};
  size_t best = std::string::npos;
  std::string why;
  for (const char *k : keys) {
    size_t p = o.rfind(k);
    if (p != std::string::npos && (best == std::string::npos || p > best)) {
      best = p;
      size_t e = o.find_first_of("\r\n", p);
      why = o.substr(p + strlen(k), e == std::string::npos ? std::string::npos : e - p - strlen(k));
    }
  }
  return why.empty() ? "stopped" : why;
}

static void scenario(double t) {
  if (postPhase) {
    button = false;
    if (t > postUntil) throw SimDone{};
    return;
  }
  // safety-event test mode: no track scoring, just watch the motor driver
  if (runStarted && (liftAt >= 0 || pressAt >= 0)) {
    double rt = t - runStartS;
    if (liftAt >= 0 && rt >= liftAt) {
      lifted = true;
      handMode = true;    // in the air: wheels spin, robot does not move
    }
    button = pressAt >= 0 && rt >= pressAt && rt < pressAt + pressFor;
    // stopped = driver disabled, or (Original/Safe style) both PWM outputs at zero,
    // for at least 100 ms after the event; any drive after that is a restart
    double trigger = liftAt >= 0 ? liftAt : pressAt;
    static double quietSince = -1;
    bool driving = pinLevel[23] && (pwmDuty[25] > 0 || pwmDuty[14] > 0);
    if (rt >= trigger) {
      if (!driving) {
        if (quietSince < 0) quietSince = rt;
        if (haltAt < 0 && rt - quietSince >= 0.1) {
          haltAt = quietSince;
          stbyWasLow = true;
        }
      } else {
        quietSince = -1;
        if (stbyWasLow) {
          restarts++;
          stbyWasLow = false;
        }
      }
    }
    if (rt > trigger + observeS) {
      R.reason = haltAt < 0 ? "NEVER STOPPED" : (restarts ? "RESTARTED BY ITSELF" : "stopped and stayed stopped");
      R.runTime = haltAt < 0 ? -1 : haltAt - trigger;   // reaction time
      R.ok = haltAt >= 0 && restarts == 0;
      throw SimDone{};
    }
    return;
  }
  // ----- before the run: calibration by hand, then place and start -----
  if (fwKind == 2) {
    button = (t >= 0.5 && t < 1.8) || (t >= 8.5 && t < 8.65);
    if (t < 1.8) handPose = [](double, double &px, double &py, double &pth) {
      px = whitePos.x; py = whitePos.y; pth = startHeading;
    };
    else if (t < 7.5) handPose = [](double tt, double &px, double &py, double &pth) { sweepPose(tt, 1.8, px, py, pth); };
    else if (t < 8.0) handPose = placeAtStart;
    else handMode = false;
    if (!cmdsSent && t >= 7.6) {
      for (auto &c : commands) Serial.in += c + "\n";
      cmdsSent = true;
    }
    if (!runStarted && t > 8.65 && pinLevel[23]) {
      runStarted = true;
      runStartS = t;
    }
  } else {
    if (t < 3.0) handPose = [](double, double &px, double &py, double &pth) {
      px = whitePos.x; py = whitePos.y; pth = startHeading;
    };
    else if (t < 11.0) handPose = [](double tt, double &px, double &py, double &pth) { sweepPose(tt, 3.0, px, py, pth); };
    else handPose = placeAtStart;
    if (setupDone && !runStarted) {
      handMode = false;
      runStarted = true;
      runStartS = t;
    }
  }
  if (!runStarted) {
    if (t > 40) finish(false, "never started", t);
    return;
  }

  // ----- during the run: progress, deviation, stop detection -----
  double rt = t - runStartS;
  if (physUs % 2000 == 0) {
    size_t lo = pathIdx > 150 ? pathIdx - 150 : 0;
    size_t hi = std::min(T.path.size() - 1, pathIdx + 400);
    double best = 1e9;
    size_t bi = pathIdx;
    for (size_t i = lo; i <= hi; i++) {
      double d = std::hypot(T.path[i].x - x, T.path[i].y - y);
      if (d < best) { best = d; bi = i; }
    }
    pathIdx = bi;
    R.progress = T.s[pathIdx] / T.s.back();
    R.maxOff = std::max(R.maxOff, best);
    if (debugOn && fwState && fwDebug && fwState() != lastDbgState) {
      lastDbgState = fwState();
      fprintf(stderr, "[%.3f s  x=%.3f y=%.3f th=%.0f deg] ", rt, x, y, th * 180 / M_PI);
      fwDebug(rt);
    }
    if (traj && t - lastTrajS >= 0.005) {
      lastTrajS = t;
      Pt b = sensorPos(0), c = sensorPos(7);
      fprintf(traj, "%.4f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%d\n", rt, x, y, th, b.x, b.y, c.x, c.y, vL, vR,
              fwState ? fwState() : -1);
    }
    // finished once the sensor bar (L ahead of the axle) has reached the end of the tape
    if (T.s.back() - T.s[pathIdx] < P.L + 0.03) finish(true, "finished", t);
    if (best > 0.20) finish(false, "off track", t);
  }
  bool idle;
  if (fwKind == 2) idle = !pinLevel[23];
  else idle = pwmDuty[25] == 0 && pwmDuty[14] == 0 && std::fabs(vL) + std::fabs(vR) < 0.01;
  if (idle) {
    if (stoppedSince < 0) stoppedSince = t;
    if (t - stoppedSince > (fwKind == 2 ? 0.4 : 1.5)) finish(false, "stopped: " + lastStopReason(), t);
  } else {
    stoppedSince = -1;
  }
  if (rt > maxRunS) finish(false, "time limit", t);
}

static void randomise(bool nominal, bool harsh) {
  std::uniform_real_distribution<double> U(0, 1);
  auto u = [&](double a, double b) { return nominal ? 0.5 * (a + b) : a + (b - a) * U(rng); };
  P.L = u(0.140, 0.160);
  P.W = u(0.100, 0.150);
  P.D = u(0.032, 0.044);
  P.vbat = harsh ? u(7.0, 8.4) : u(7.4, 8.3);
  P.vdead = u(0.4, 0.9);
  P.loadFactor = u(0.75, 0.92);
  P.tau = harsh ? u(0.030, 0.090) : u(0.030, 0.070);
  P.amax = harsh ? u(2.5, 8.0) : u(4.0, 8.0);
  P.mismatch = harsh ? u(0.90, 1.10) : u(0.97, 1.03);
  P.sigma = harsh ? u(0.0025, 0.0060) : u(0.0025, 0.0045);
  P.a8Thresh = harsh ? u(1.0, 2.4) : u(1.3, 1.9);
  P.adcNoise = harsh ? u(5, 60) : u(5, 25);
  P.a2Clamp = nominal ? 0.0 : (U(rng) < 0.5 ? 0.0 : u(harsh ? 1.2 : 2.2, 3.0));
  for (int i = 0; i < 8; i++) {
    P.vWhite[i] = harsh ? u(0.2, 1.4) : u(0.3, 0.9);
    P.vBlack[i] = u(4.3, 4.9);
  }
  if (harsh) {
    adcCostUs = (int)u(25, 80);
    if (U(rng) < 0.25) deadChannel = (int)(U(rng) * 8) % 8;
  }
  double kv = 600.0 / (6.0 - P.vdead) * P.loadFactor / 60.0 * M_PI * P.D;   // m/s per volt
  kvL = kv;
  // right motor slightly weaker so that 100/106 drives straight (your measurement)
  double v100 = 100 / 256.0 * 7.9 - P.vdead, v106 = 106 / 256.0 * 7.9 - P.vdead;
  kvR = kv * v100 / v106 * P.mismatch;
}

}  // namespace sim

// ---------------- Arduino API backed by the model ----------------
void pinMode(uint8_t, uint8_t) { sim::advance(1); }
void digitalWrite(uint8_t pin, uint8_t val) {
  sim::advance(1);
  sim::pinLevel[pin] = val ? 1 : 0;
}
int digitalRead(uint8_t pin) {
  sim::advance(1);
  if (pin == 0) return sim::button ? LOW : HIGH;
  int ch = sim::chanOfPin(pin);
  if (ch == 0) {
    double v = sim::sensorVolt(0);
    if (v > sim::P.a8Thresh + 0.05) sim::a8State = true;
    else if (v < sim::P.a8Thresh - 0.05) sim::a8State = false;
    return sim::a8State ? HIGH : LOW;
  }
  if (ch > 0) return sim::sensorVolt(ch) > 1.6 ? HIGH : LOW;
  return sim::pinLevel[pin];
}
uint16_t analogRead(uint8_t pin) {
  int ch = sim::chanOfPin(pin);
  bool adc2 = pin == 2 || pin == 12 || pin == 15;
  sim::advance(sim::adcCostUs + (adc2 ? 10 : 0));
  if (ch <= 0) return 0;   // GPIO22 has no ADC
  double v = sim::sensorVolt(ch);
  double raw = (v - 0.12) / (3.10 - 0.12) * 4095.0 + sim::P.adcNoise * sim::gauss(sim::rng);
  return (uint16_t)std::max(0.0, std::min(4095.0, std::round(raw)));
}
void analogWrite(uint8_t pin, int value) {
  sim::advance(3);
  sim::pwmDuty[pin] = std::max(0, std::min(255, value));
}
void analogReadResolution(uint8_t) {}
unsigned long micros() {
  sim::advance(1);
  return (unsigned long)(uint32_t)sim::nowUs;
}
unsigned long millis() {
  sim::advance(1);
  return (unsigned long)(uint32_t)(sim::nowUs / 1000);
}
void delay(uint32_t ms) { sim::advance((uint64_t)ms * 1000); }
void delayMicroseconds(uint32_t us) { sim::advance(us); }
size_t SimSerial::write(const char *s) {
  sim::advance(10);
  out += s;
  if (out.size() > 200000) out.erase(0, 100000);
  if (echo) fputs(s, stderr);
  return strlen(s);
}

// ---------------- the firmware under test ----------------
#if FW_KIND == 0
#include "../LFR_Original/LFR_Original.ino"
static const char *FW_NAME = "original";
#elif FW_KIND == 1
#include "../LFR_Safe/LFR_Safe.ino"
static const char *FW_NAME = "safe";
#elif FW_KIND == 3
#include "../LFR_Simple90/LFR_Simple90.ino"
static const char *FW_NAME = "simple90";
#else
#include "../LFR_Competition/LFR_Competition.ino"
static const char *FW_NAME = "competition";
#endif

static std::string jsonEscape(const std::string &s) {
  std::string o;
  for (char c : s) {
    if (c == '"' || c == '\\') o += '\\';
    if (c >= 32) o += c;
  }
  return o;
}

int main(int argc, char **argv) {
  int trackId = 1;
  unsigned seed = 1;
  bool nominal = false, harsh = false;
  const char *trajPath = nullptr;
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    auto next = [&]() { return i + 1 < argc ? argv[++i] : ""; };
    if (a == "--track") trackId = atoi(next());
    else if (a == "--width") sim::P.lineW = atof(next());
    else if (a == "--seed") seed = (unsigned)atoi(next());
    else if (a == "--nominal") nominal = true;
    else if (a == "--cmd") sim::commands.push_back(next());
    else if (a == "--post") sim::postCmds.push_back(next());
    else if (a == "--traj") trajPath = next();
    else if (a == "--maxrun") sim::maxRunS = atof(next());
    else if (a == "--verbose") Serial.echo = true;
    else if (a == "--debug") sim::debugOn = true;
    else if (a == "--harsh") harsh = true;
    else if (a == "--lift") { sim::liftAt = atof(next()); sim::observeS = 6; }
    else if (a == "--press") { sim::pressAt = atof(next()); sim::pressFor = atof(next()); sim::observeS = 8; }
  }
  double lineW = sim::P.lineW;
  sim::fwKind = FW_KIND == 2 ? 2 : 0;
  sim::rng.seed(seed);
  sim::randomise(nominal, harsh);
  sim::P.lineW = lineW;
  for (int i = 1; i < argc - 1; i++)
    if (std::string(argv[i]) == "--nose") sim::P.L = atof(argv[i + 1]);   // axle -> sensor row
  sim::T = sim::buildTrack(trackId);
  sim::buildGrid(sim::T, 0.06);
  sim::startPose = {0, 0};
  sim::startHeading = 0;
  // a spot well away from the tape for the "all white" part of calibration
  for (int k = 0; k < 40; k++) {
    sim::Pt c{-0.6, 0.15 * k};
    if (sim::nearestTape({c.x + 0.15, c.y}) > 0.15) {
      sim::whitePos = c;
      break;
    }
  }
  sim::handPose = sim::placeAtStart;
  if (trajPath) {
    sim::traj = fopen(trajPath, "w");
    fprintf(sim::traj, "t,x,y,th,lx,ly,rx,ry,vl,vr,state\n");
  }
#if FW_KIND == 2
  sim::fwState = []() { return (int)state; };
#elif FW_KIND == 1
  // map the safe sketch's modes onto the competition state numbers used by plot.py
  sim::fwState = []() {
    static const int m[] = {3, 6, 5, 8};
    return m[(int)mode];
  };
  sim::fwDebug = [](double) {
    static const char *names[] = {"FOLLOW", "GAP", "TURN", "STOPPED"};
    fprintf(stderr, "%s turnSide=%d edgeSide=%d edgeAge=%lu lastError=%.0f s=[", names[(int)mode], turnSide, edgeSide,
            millis() - edgeTime, lastError);
    for (int i = 0; i < 8; i++) fprintf(stderr, "%d ", sensorStrength[i]);
    fprintf(stderr, "]\n");
  };
#endif
#if FW_KIND == 2
  sim::fwDebug = [](double) {
    fprintf(stderr, "%s turnSide=%d latch=%d latchAge=%lu lastSeenErr=%ld base=%.0f\n", STATE_NAME[state], turnSide,
            latchSide, millis() - latchMs, (long)lastSeenErr, base);
  };
#endif
  try {
    setup();
    sim::setupDone = true;
    for (;;) loop();
  } catch (sim::SimDone &) {
  }
  if (sim::traj) fclose(sim::traj);
  printf("{\"fw\":\"%s\",\"track\":\"%s\",\"width\":%.3f,\"seed\":%u,\"ok\":%d,\"t\":%.3f,\"prog\":%.3f,"
         "\"maxOff\":%.3f,\"reason\":\"%s\",\"L\":%.3f,\"W\":%.3f,\"D\":%.4f,\"vbat\":%.2f,\"tau\":%.3f,"
         "\"a2\":%.2f,\"mis\":%.3f,\"adcus\":%d,\"dead\":%d}\n",
         FW_NAME, sim::T.name.c_str(), sim::P.lineW, seed, sim::R.ok ? 1 : 0, sim::R.runTime, sim::R.progress,
         sim::R.maxOff, jsonEscape(sim::R.reason).c_str(), sim::P.L, sim::P.W, sim::P.D, sim::P.vbat, sim::P.tau,
         sim::P.a2Clamp, sim::P.mismatch, sim::adcCostUs, sim::deadChannel);
  return 0;
}
