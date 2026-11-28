# Quick start — how to use the robot

## 1. Upload (once)

1. Arduino IDE: open `LFR_Competition/LFR_Competition.ino`.
2. Set Board to **ESP32 Dev Module**, then click **Upload**.
3. **Keep the sensor bar over WHITE paper while uploading and while switching on.** If the sensors see black at that moment, the ESP32 may not boot or the upload may fail. If that happens, put it on white and press EN/RST.

## 2. The BOOT button does everything

| You do | Robot does |
|---|---|
| **Hold BOOT ~1 s, then let go** | Starts calibration. Slide the robot left and right across the line for 5 s. Keep it **on the floor**, don't lift it. |
| …then it wiggles | **1 wiggle** = OK. **2** = OK, but one sensor is ignored (check its wire). **3** = failed, do it again. |
| **Tap BOOT** (robot on the line) | Starts 0.8 s later. Take your hand away. |
| **Tap BOOT while it runs** | Stops immediately. |

- Calibration is **saved**, so it survives switching off. You only redo it on a new track or under new lighting, so **redo it at the venue**.
- The robot stops by itself if you pick it up, if the line really ends, or after 3 minutes.

## 3. First test (10 minutes)

1. Calibrate (hold BOOT, sweep 5 s, 1 wiggle).
2. Put it on a straight line and tap BOOT. It should follow smoothly.
3. Try a left 90° corner, a right 90° corner, and a crossing (+).
4. If anything looks wrong, tap BOOT to stop.

## 4. Changing settings with the laptop (optional)

1. Open Arduino Serial Monitor at **115200** baud, set to **Newline**.
2. Type commands while the robot is stopped.
3. After a change you like, type **`save`**, or it is lost when you switch off.

| Command | Meaning |
|---|---|
| `show` | list all settings |
| `set baseCruise 135` | change a setting (use a dot for decimals: `0.03`) |
| `save` | keep the settings after power off |
| `stats` | summary of the last run (and why it stopped) |
| `dump` | full log of the last 10 s, useful to show someone what went wrong |
| `sens` | live sensor view; slide over the line to check sensors (press a key to exit) |
| `motors` | wheel test; **lift the robot first** |

**Speed:** go up one step at a time and test the corners each time. If it starts making mistakes, go back one step and `save`.

| Step | Commands |
|---|---|
| **default** (like your old code) | `set baseCruise 100` `set baseBoost 115` |
| a bit faster | `set baseCruise 115` `set baseBoost 140` |
| faster (also `set kp 0.026` `set maxReverse 30`) | `set baseCruise 130` `set baseBoost 160` |
| fastest | `set baseCruise 145` `set baseBoost 180` |

**Common fixes:**

| Problem | Type this |
|---|---|
| Wobbles left/right on straights | `set kp 0.024` |
| Turns too late in curves | `set kp 0.036` |
| Spins past 90° corners | `set unwindMs 40` then `set turnPwm 70` |
| Stops at a crossing | `set allBlackStopMs 500` |
| Stops at a gap in the line | `set gapMs 400` |
| Rules say "turn left/right at a T" | `set junctionTurn -1` (left) or `set junctionTurn 1` (right) |
| Drifts to one side on straights | `set rightScale 1.04` or `set rightScale 1.08` |

## 5. If something goes badly wrong

1. Can't fix it in 10 minutes? Upload **`LFR_Safe/LFR_Safe.ino`**. It works like your old code: switch on, white for 2 s, sweep for 8 s, it starts. It also turns at corners instead of stopping, and BOOT = stop / start again.
2. Still bad? Upload **`LFR_Original/LFR_Original.ino`**, your exact old code.

## 6. Competition-day checklist

- [ ] Battery fully charged (speed drops as it drains)
- [ ] Switch on with the sensors over white
- [ ] Recalibrate on **their** track
- [ ] Do one practice run before your official run
- [ ] Don't change code at the venue. If you re-upload, your `save`d settings may reset, so type them again.
- [ ] Ask the organisers: what to do at T-junctions? Is there a finish box?
