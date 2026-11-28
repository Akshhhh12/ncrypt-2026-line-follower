# nCrypt 2026 Line Follower 🥉

ESP32 line-following robot that won **3rd place in the Line Follower event at nCrypt 2026** (DPS Sushant Lok, Gurugram, October 2026).

I built, wired and tuned the robot myself and iterated on the firmware on a real track the night before the competition.

## Hardware

| Part | Details |
|---|---|
| Controller | ESP32 Dev Module |
| Motor driver | TB6612FNG |
| Motors | 2× N20 6 V, 600 RPM |
| Sensors | SmartElex 8-channel IR array |
| Power | 2S LiPo, 850 mAh |
| Straight-line trim | Left 100 / Right 106 (measured on track) |

## What's in here

| Folder | What it is |
|---|---|
| `LFR_Original/` | My original PD line follower: weighted sensor position with a PD controller. Followed S-curves well but overshot 90° corners. |
| `LFR_Simple90/`, `LFR_Simple90_Slow/` | Versions with a dedicated 90° corner routine; the slow one trades speed for reliability. |
| `LFR_Safe/` | Original logic plus line-loss recovery and a stop button. |
| `LFR_Competition/` | A full state-machine firmware (1 kHz loop, corner and gap handling, calibration mode). |
| `sim/` | A PC simulator that runs the real `.ino` sketches against a model of the robot, for testing tracks with 90° corners, acute angles and figure-8s. |
| `docs/` | Simulator plots and detailed firmware notes. |

## What I learned

- **Simulation isn't the track.** The most advanced firmware looked best in the simulator but drove in circles on the real robot. The simpler code with a proper 90° fix, tuned on the track, is what worked.
- **Real-world tuning matters:** motor trim, speed on straights, and overshoot on sharp corners all had to be fixed by testing, not by theory.
- **ESP32 gotchas:** boot-strapping pins (GPIO12 and GPIO2) on the sensor bar, and ADC2 pins that stop working when Wi-Fi is on.

## How it was built

I designed, built, wired, calibrated and tested the robot. The improved firmware variants, the simulator and the notes in `docs/` were developed with AI coding assistance (Claude Code), with me testing every version on the physical robot and deciding what to run.

## Running it

Arduino IDE with the ESP32 core, board **ESP32 Dev Module**. See [`QUICK_START.md`](QUICK_START.md).
