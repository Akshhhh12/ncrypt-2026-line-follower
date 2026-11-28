# nCrypt 2026 line follower — firmware package

| Folder | What it is | When to use it |
|---|---|---|
| `LFR_Competition/` | The new competition firmware | **Use this first** |
| `LFR_Safe/` | Your original code + line-loss recovery + stop button | If the competition firmware misbehaves and you can't fix it in ~10 min |
| `LFR_Original/` | Your original code, unchanged | Instant revert to exactly what you had |
| `sim/` | Simulator that runs the real `.ino` files against a model of your robot | Optional; this is how everything below was tested |
| `docs/` | Simulator plots | Reference |

All three sketches compile for **ESP32 Dev Module** with your installed Arduino IDE 1.8.19 + ESP32 core 3.1.3. They compile with all warnings on and produce zero warnings.
Wiring, both motor reversals, the TB6612 drive logic, the PWM frequency (1 kHz, same as `analogWrite` before) and your **100/106** straight-line trim are all preserved.

---

## 0. Read this before uploading (hardware facts that can bite tomorrow)

1. **Power on and upload with the sensor bar over WHITE.**
   - A3 is on **GPIO12**, a boot strapping pin. If it reads high (black, or no reflection when the robot is lifted) at reset, the ESP32 picks 1.8 V flash and won't boot.
   - A2 is on **GPIO2**. If it is high during upload, the upload fails ("Failed to connect" / "wrong boot mode").
   - Fix in both cases: put the robot on white, press EN/RST, then retry.
2. **Your sensor runs on 5 V, so its analog outputs can go above 3.3 V over black.** That is outside the ESP32 spec. It has worked so far (the sensor's pull-up resistors limit the current), so don't rewire tonight. If you have a multimeter, measure one A-pin over black; anything up to about 3.6 V is fine.
3. **Wi-Fi and Bluetooth must stay off.** GPIO12, 2 and 15 are ADC2 pins, and ADC2 reads silently return 0 ("white") when Wi-Fi is on. None of the sketches start them.
4. **Rules (nCrypt brochure, slide 17):**
   - Line 1.5–2.5 cm wide; track has sharp turns, curves, intersections and loops.
   - Robot max 25×25×25 cm; battery ≤ 12 V.
   - 2 runs, best time counts, 3 minutes max per run.
   - Crossing, T-junction and finish-zone rules are **not** published, so check the nCrypt Discord tonight. See `junctionTurn` and `allBlackStopMs` below.

---

## 1. Technical evaluation of the original code

Ranked by how much each weakness costs on a competition track. "Sim" means the simulator, run on 40 randomly varied versions of your robot.

| # | Weakness | Consequence |
|---|---|---|
| 1 | **Line lost → motors stop**, and `lastError` is reset to 0 | Every 90° corner, acute angle, gap or overshoot ends the run. Sim: **7 of 120** runs survive a track with 90° corners, **0 of 120** for zig-zag, acute and mixed tracks. Overall success **46.5%**. |
| 2 | No memory of *where* the line went | Even with recovery added, it wouldn't know which way to turn. |
| 3 | Wheel speed clamped to 0..165 (no reverse) | Tightest turn is a pivot around one stopped wheel, too wide for sharp corners at speed. |
| 4 | Weighted average over **all** sensors | A side branch, crossing or second line pulls the position sideways, causing wobble at junctions and wrong steering at acute angles. |
| 5 | Loop timing = `delay(5)` + read time + occasional Serial prints, ~185 Hz | The D term is "per loop", not per millisecond, so gain changes whenever the loop timing changes. |
| 6 | Calibration: white = 2 s average at power-on, black = single max sample, not saved | Wrong if any sensor isn't on white at power-on; one noise spike sets "black"; an 8 s sweep is needed at every power-up, then it auto-starts after 4 s with no way to stop it. |
| 7 | One fixed speed | No slowing for corners, no speed-up on straights. |
| 8 | No stop button, no lift detection, no run time limit | Picking it up leaves the wheels spinning at speed. |

A8 (GPIO22, digital-only) and A2 (GPIO2, which may have an on-board LED loading it) are handled in software: per-channel validity check, digital polarity detection, and estimation if an interior channel is dead.

---

## 2. What the competition firmware does, and why

```
 IDLE ──tap BOOT──► ARMED (0.8 s) ──► FOLLOW ◄─────────────── line found ───────────────┐
  ▲  ◄─hold BOOT 1 s─► CAL (5 s sweep)   │ line lost                                       │
  │                                      ├─ corner/fork seen just before, or line left ───► BRAKE ─► TURN (pivot) ─► UNWIND ┘
  │                                      │   through an edge                                         │ timeout 0.9 s
  │                                      └─ line vanished while centred (gap) ─► GAP (straight 250 ms) ─► SEARCH (L,R,back)
  └── HALT ◄── BOOT pressed / all black 0.3 s (lifted or finish box) / search failed / recovery > 2.5 s / 180 s limit
```

- **1 kHz fixed-rate control loop** (was ~185 Hz). Derivative is per millisecond with a light low-pass, so tuning doesn't depend on loop timing.
- **Sensor pipeline.**
  - Each channel gets its own white/black levels from a 5 s hand sweep (min and max of 2-read averages).
  - The ends are trimmed (5% / 10%) so real black reliably reads 1000.
  - Calibration is **saved in flash**: calibrate once at the venue, then just tap BOOT for each run.
  - A channel that never switches is ignored, and you're told which one. A dead interior channel is estimated from its neighbours.
- **Line position = "sticky" 3-sensor centroid.** It takes the black sensor closest to where the line was and its two neighbours, so a side branch, crossing or a second nearby line doesn't drag the steering.
- **Track feature detection** (15 mm sensor pitch, so a normal 15–25 mm line covers at most 2–3 sensors):
  - `BRANCH-L/R` is a black run of 4+ sensors touching one edge: a 90° corner or side branch.
  - `CROSS` is 7+ black: a crossing, a T, the finish box, or the robot lifted.
  - `FORK-L/R` is two separate lines: a Y or the vertex of an acute angle.
- **Corner memory.**
  - The *first* side indication is remembered for 450 ms. It is never flipped by the ambiguous blob where two lines merge; the simulator found that flip on acute angles and wide tape.
  - A crossing clears it, so the robot goes straight through crossings.
- **When the line disappears**, the robot decides why:
  1. A corner or fork was seen just before → pivot that way.
  2. The line left through an edge → pivot that way.
  3. Otherwise it's a gap → drive straight for 250 ms, then do a short bounded search (left, right, back).
- **Pivot sequence.**
  - Short-brake (longer when faster), then spin in place.
  - Hand back to steering once the line is within 2 sensors of centre.
  - Then a **25 ms counter-rotation ("unwind")**. Your sensors sit **15 cm ahead of the axle**, so any leftover spin swings the sensor bar right past the line; the simulator showed this causing U-turns on sluggish or fast robots.
  - If it still overshoots, each re-pivot is slower, so the back-and-forth dies out.
- **Speed.**
  - Cruise speed; boost after the line has been centred for 200 ms.
  - Slow-down proportional to the steering error, and corner speed whenever a corner or crossing is near.
  - Slow-down is instant; speed-up is ramped.
  - The inner wheel may reverse (down to −60) for tight curves.
- **Safety: every motion is bounded.**
  - Pivot timeout 0.9 s; search about 1.2 s; total recovery budget 2.5 s.
  - All-black for 0.3 s stops it (lifted or finish box); there is a 180 s run limit.
  - A BOOT press stops it within 0.03 s, and that press can never re-arm or start calibration.
  - The motor driver is disabled (STBY low) whenever it's not running. It **never restarts by itself**: boot or brown-out lands in IDLE.
  - Hard PWM cap is 200/255, about 6.6 V on a full 2S pack, for your 6 V motors (your old cap was 165).
- **Flight recorder.** The last 10 s of every run (state, position, speeds, sensor pattern every 4 ms) stay in RAM. After a run, plug in USB and type `dump`.
- **Serial tuning without re-uploading:** `set kp 0.035`, then `save`. If you later change defaults in the code and upload, the code values win automatically.

### Things deliberately NOT done
- **PWM frequency left at 1 kHz.** A higher frequency is quieter but changes the motors' speed-vs-PWM curve, which would invalidate your 100/106 measurement the night before.
- **No white-on-black (inverted) section handling.** The rules don't mention it, and it can mis-trigger at crossings.
- **No battery-voltage compensation.** No pin is wired to the battery.
- **No encoder-based speed profiling.** You have no encoders.

---

## 3. What was validated without your robot, and what wasn't

**Compile:** all 3 sketches, ESP32 Dev Module, core 3.1.3, `-Wall`: 0 errors, 0 warnings.
- Competition: 25% flash, 18% RAM (40 KB is the run log).
- Safe: 24% flash, 6% RAM.

**Simulator (software-in-the-loop).** The *actual `.ino` files* are compiled on the PC against a fake Arduino layer driven by a physics model:
- Robot: differential drive, 15 cm sensor nose, 15 mm pitch.
- Motors: N20 with deadband, lag and right/left mismatch; TB6612 drive/brake/coast modes.
- Sensors: 5 V outputs clipped by the 3.1 V ADC, A8 digital threshold, optional LED load on GPIO2, ADC noise.
- Calibration: the hand sweep is simulated too.
- Tracks: curves, 90° corners, zig-zag 90°s 25 cm apart, 45° acute turns, gaps of 5 and 10 cm, a figure-8 crossing, tight S-curves, and a mixed track. Each in line widths 15/20/25 mm.

Results on 40 fresh random robot variants that were never used for tuning (960 runs per firmware):

| | Original | Safe | Competition |
|---|---|---|---|
| Normal variation | 46.5% | 97.9% | **99.9%** |
| Harsh variation (±10% motor mismatch, 7.0–8.4 V, slow motors, slow ADC, low traction), all sensors working | — | 93.2% | **99.4%** |
| Harsh, with one dead sensor channel | — | 75% | **94%** |
| Median run time, normal | — | slower | **10–25% faster than Safe** |

Safety tests in the simulator:
- Lifted mid-run: stops in 0.30 s.
- BOOT held for 0.1 / 0.6 / 1.5 / 3 s mid-run: stops in 0.03 s and stays stopped every time.

**The simulator cannot tell you:**
- your exact best speed;
- tyre side-slip;
- the caster/skid behaviour;
- real lighting;
- your real motor curve;
- how the real nCrypt track is drawn.

It validates the *logic* and compares versions. **Real-world testing below is required.**

Plots: `docs/original_corners90.png` (stops at the first corner) vs `docs/competition_corners90.png`, `competition_acute.png`, `competition_mixed.png`, `competition_figure8.png`. Bar colours: blue = following, orange = pivot, green = gap.

---

## 4. Test procedure for tonight (about 45 minutes)

Open Serial Monitor at **115200** with line ending **Newline**. Commands only work while the robot is stopped.

1. **Upload `LFR_Competition`** with the bar over white. The monitor prints the banner and `Calibration: NONE`.
2. **Wheel directions (1 min).** Lift the robot and type `motors`. Each wheel should spin forward then backward, one at a time, in the order left fwd → right fwd → left back → right back. **If any is wrong, stop:** something differs from your original code; use `LFR_Safe`/`LFR_Original` and tell me.
3. **Calibrate (1 min).**
   - Put the robot on the line. Hold **BOOT ~1 s**, release, then slide the robot left/right across the line for 5 s so every sensor crosses it several times.
   - The robot wiggles: 1 wiggle = OK, 2 = runs but a sensor is ignored, 3 = failed.
   - The monitor shows a table. Every row should be `OK`, with ranges in the thousands. A2 (GPIO2) may be smaller; above 300 is OK.
4. **Sensor check (2 min).** Type `sens` and slide the robot slowly across the line.
   - `pos` should go from about 0 (line under the leftmost sensor) to 7000 (rightmost) smoothly.
   - With tape across the bar you should see `CROSS`; a corner shows `BRANCH-L`/`-R`.
   - Any key stops.
5. **First slow run (5 min).** Type `set baseCruise 100` and `set baseBoost 110` (not saved). Tap BOOT and take your hand away.
   - It should follow a straight and a gentle curve smoothly.
   - **If it immediately steers away from the line, stop it (tap BOOT)** and send me `dump` output.
6. **Default speed + features (15 min).** Type `defaults`. Test on tape:
   - a 90° left and right corner;
   - an acute turn;
   - a crossing;
   - a 5 cm gap;
   - the end of the line (it should search briefly and stop).

   After each run type `stats`. If something failed, type `dump`: the last lines show the state (`FOLLOW/BRAKE/TURN/UNWIND/GAP/SEARCH`), position, wheel PWMs and the sensor pattern at the failure.
7. **Pivot timeout (2 min).**
   - Type `pivot 400` and note the angle it turns.
   - Set `turnTimeoutMs` to the time for about 200° (e.g. 120° in 400 ms gives `set turnTimeoutMs 670`), then `save`.
   - This keeps a missed corner from turning all the way round onto the line it came from.
8. **Speed ladder (15 min).** Raise speed in steps, running the full test loop each time:

   | Step | baseCruise | baseBoost | baseCorner |
   |---|---|---|---|
   | slow | 100 | 120 | 80 |
   | default | 120 | 155 | 85 |
   | race | 135 | 175 | 90 |
   | fast | 150 | 190 | 95 |

   Stop at the first step that fails anything twice, go **one step back**, and type `save`. Leave margin: the competition track and lighting differ.
9. **At the venue:** recalibrate on their track (hold BOOT, sweep). Use a charged battery; speed drops about 12% from 8.4 V to 7.4 V.

---

## 5. Tuning guide (symptom → change)

Change one thing at a time with `set <name> <value>`, test, then `save` when happy. `show` lists everything.

| You see | Change |
|---|---|
| Weaves/oscillates on straights | `kp` −20% (0.030 → 0.024), or `kd` +30% |
| Lazy in curves, drifts to the outside before correcting | `kp` +20% (→ 0.036) |
| Motors buzz/jitter while following | `kd` −30% |
| Runs wide on gentle curves at speed | `slowGain` 0.45 → 0.6 |
| **Overshoots 90° corners** (spins past, comes back) | `unwindMs` 25 → 40; `turnPwm` 80 → 70; `brakeMs` 30 → 50 |
| Pivots, then loses the line again on exit | `turnExitErr` 2000 → 2500 (hand over earlier) or `baseCorner` −10 |
| Too slow through corners | `turnPwm` +10, `baseCorner` +10 |
| Turns the wrong way at a corner | Run `sens` over that corner: the `BRANCH`/`FORK` side shown must match the corner. Check that A8/A1 are `OK`. Send me the `dump`. |
| Stops at a crossing ("all black") | `allBlackStopMs` 300 → 500 (only if it crosses slowly) |
| Stops after a gap | `gapMs` 250 → 400 |
| Rules say turn at a T-junction | `junctionTurn -1` (left) or `1` (right); default `0` goes straight then searches left first |
| Stops at the finish box too late / not at all | finish box needs all sensors black for `allBlackStopMs`; lower it if the box is short |
| Pulls to one side on long straights | `rightScale` 1.06 → 1.04 or 1.08 (your 100/106 trim, as a ratio) |
| "recovery took too long" | It is pivoting repeatedly. Lower speed one step and check `dump`. |

---

## 6. Fallback plan

1. Competition firmware problem you can't fix fast → upload **`LFR_Safe`**. The flow is identical to your old code: power on → 2 s white → 8 s sweep → runs 4 s later.
   - New: BOOT stops it and BOOT again restarts after 1 s.
   - It turns toward the side the line left instead of stopping; if the line really ends (or a gap is longer than ~12 cm) it stops, like your original.
   - Sim: about 96% vs your original's 46.5%.
2. Anything still wrong → upload **`LFR_Original`**: your exact code.

---

## 7. Serial commands (competition firmware)

`help`, `show`, `set <name> <value>`, `save`, `defaults`, `cal`, `calshow`, `run`, `sens`, `raw`, `stats`, `dump`, `motors`, `pivot <ms>`.

## 8. Later upgrades (not for tomorrow)

- Battery divider into a free ADC1 pin (GPIO36/39) for speed compensation.
- Wheel encoders for speed profiling.
- Move A3 off GPIO12 and A2 off GPIO2 (strapping pins), or power the array at 3.3 V.
- 20 kHz PWM for quieter motors (re-measure 100/106 afterwards).
- Shorter sensor nose for crisper 90° corners.
