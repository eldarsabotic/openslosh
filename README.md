# OpenSlosh

Printable slosh dampers for liquid tanks, featuring the **X-cell**. This is the release of my research project: print files, rig firmware and measurement data.

Author: Eldar Sabotic

## Results in short

Seven cartridges were tested on one evening in a cylindrical water tank (inner radius 97 mm, water depth 82 mm) on a shaking rig that I built myself.

* The X-cell weighs 100 g. Its average wave was 15 to 27 % lower than with the five other lattices, which weigh 206 to 306 g.
* Ring baffles of the same weight were better around the main resonance: 16 % lower than the X-cell.
* At the second resonance the X-cell was better: 22 % lower than the ring baffles, in one run each.

## Read this first

* Lab scale only: a small tank with water. Nothing here was tested in a real propellant tank.
* Few repeats. Only the X-cell was measured twice in the main test.
* The laser sensors were not calibrated on a moving surface. Comparisons between cartridges are more reliable than the absolute gains.

## What is in here

| Folder | Content | Licence |
|---|---|---|
| `print_files` | `xcell_cartridge.stl` and `ring_baffle_segment_print_7x.stl`, units mm | CERN-OHL-P-2.0 |
| `firmware` | `rig_excite` (Arduino Uno with CNC Shield V3, three stepper motors) and `slosh_logger` (ESP32 with two VL53L1X and one MPU6050) | Apache-2.0 |
| `data` | results, gain curves, list of runs and the raw logs of 26 December 2026 | CC BY 4.0 |

The full licence texts are in `LICENSES`.

## Print

Both parts were printed in PETG on a Bambu Lab P2S with a 0.4 mm nozzle and a 0.2 mm layer height, without supports.

* X-cell cartridge: outer diameter 187.5 mm, inner diameter 120 mm, height 103 mm. The thin vertical ribs on both edges hold sheets that would otherwise start in the air.
* Ring baffles: print the segment seven times and stack the parts.

## Data

* `results_main_test.csv`: the values of Table 2 in the paper.
* `gain_curves_main_test.csv`: gain at every frequency step, 3.5 mm shaking. Steps with water drops on a sensor are left out (X-cell run 2 at 3.40 Hz, Gyroid at 3.35 and 3.40 Hz).
* `gain_curves_extra_test.csv`: 3.20 to 4.00 Hz, 3 mm shaking. The ring set ends at 3.75 Hz, because water splashed onto a sensor.
* `runs.csv`: what each raw file is.
* `raw_measurements_2026-12-26.zip`: the complete runs. Files ending in `_uno.txt` are the messages of the motor controller. Runs that were stopped early are not included.

Columns of the raw files: time in ms, acceleration on three axes in g, distance measured by the left and the right laser in mm, a mark for each new laser reading, and the time since the last sync signal in microseconds.

Gain is the wave amplitude (half of the difference between the right and the left sensor, 40 mm from the centre) divided by the measured amplitude of the platform. The first 10 s of each 20 s step are ignored. From 21:00 on, every cartridge was fixed to the tank wall with tape.

The simulation code is not part of this release.

## Use of AI

The AI assistant Claude (Anthropic) was used for the code of the rig, the simulations and the data analysis, for the research and concept of the X-cell, and for writing this README.
