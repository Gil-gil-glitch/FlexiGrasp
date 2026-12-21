# FlexiGrasp

Tactile sensing for a two-finger gripper. Two FlexiTac pads (GD510 film, 16x32 taxels each, one per
finger) are read over USB serial by a ROS 2 node that publishes each pad as a topic, and a live
viewer shows both pads side by side. It runs on its own for now and is meant to be merged into the
Open Manipulator X6 workspace later.

```
src/flexigrasp_msgs/   TactileFrame message (raw values, baseline-subtracted values, contact features)
src/flexigrasp/        flexigrasp_node (serial -> topics), flexigrasp_gui (live view), launch, config
analysis/              Jupyter notebooks, one per test, and the bag reader they share (see Analysis)
```

## One-time setup

```bash
sudo apt install python3-serial python3-tk python3-matplotlib python3-numpy
sudo usermod -aG dialout $USER        # then log out and back in
```

## Build

```bash
cd ~/FlexiGrasp
rm -rf build install log              # only if you built before without --symlink-install
colcon build --symlink-install
source install/setup.bash             # in every new terminal
```

## Run

Left pad on `/dev/ttyUSB0`, right pad on `/dev/ttyUSB1` (change in `src/flexigrasp/config/flexigrasp.yaml`).

```bash
ros2 launch flexigrasp flexigrasp.launch.py              # node + live viewer
ros2 launch flexigrasp flexigrasp.launch.py demo:=true   # simulated pads, no hardware
ros2 launch flexigrasp flexigrasp.launch.py gui:=false   # node only
```

Keep both pads unloaded (gripper open, nothing touching) for the first second after launch while the
baselines are taken. Re-zero later with the viewer buttons, `r`, or
`ros2 service call /flexigrasp/rezero_all std_srvs/srv/Trigger`.

Viewer keys: `r` re-zero both, `v` raw/delta, `+`/`-` color range, `space` pause, `q` quit.

## Topics

| Topic | Type |
|---|---|
| `/flexigrasp/left/frame`, `/flexigrasp/right/frame` | `flexigrasp_msgs/TactileFrame` (~98 Hz) |
| `/flexigrasp/left/image`, `/flexigrasp/right/image` | `sensor_msgs/Image` (mono8, for `rqt_image_view`) |

`TactileFrame.total` (sum of delta above the contact threshold) is the contact/grip signal;
`in_contact`, `contact_taxels`, `centroid_row/col` describe where the contact is.
For force estimates, prefer the sum of positive baseline-subtracted values (see Calibration below):
`total` has a dead zone at light loads.

## Record

```bash
ros2 bag record /flexigrasp/left/frame /flexigrasp/right/frame /joint_states
```

Arm tests run through the X6 package (`bottle_test.launch.py`) log to `~/flexigrasp_logs/`: a CSV, a
`_steps.csv` and a bag per run. Source both workspaces in the terminal that launches them, or the pad
topics are skipped.

## Analysis

```
analysis/
  flexigrasp_bag.py             reads the .db3 bags directly (no ROS needed): pad frames, joint states,
                                sequence steps, Float32 topics
  01_coin_calibration.ipynb     pad -> load with coins
  02_marker_pick_place.ipynb    marker from the table into a bowl, 10 runs
  03_squeeze_pilot.ipynb        current-step squeezes: bottle and sponge
  04_experiment_A.ipynb         Experiment A: block, bottle and three sponges, 10 runs each
  05_load_cell_calibration.ipynb  gripper force vs current and pads, with the load cell
  06_experiment_B_crush.ipynb   Experiment B part 1: paper-cup crush with per-step width measurements
  07_experiment_B_hold.ipynb    Experiment B part 2: safe hold (lift and hold at caps 10/15/20)
  08_feature_ranking_pilot.ipynb  Random-forest feature ranking, pilot on Experiment A + cups (caps 30-50)
  09_experiment_C_lowcap_probe.ipynb  Experiment C: low-cap probe with re-seating, 9 objects incl. 3 foods
  10_comparison_grace_vs_fixed.ipynb  GRACE (rule v2) vs fixed cap-50 grip, 8 objects
```

Each notebook states its setup and questions, runs the analysis, and ends with its findings. Set the
data folder in the first code cell (`COIN_DIR`, `LOG_DIR` or `SQ_DIR`), then run all cells.
Run them with `pip install notebook matplotlib` and then `jupyter notebook`, using the same Python each time.

GRACE claims referred to below: **(1)** grip-relevant compliance can be estimated from motor signals
alone; **(2)** touch adds what the motor cannot see; **(3)** an adaptive grip beats a fixed grip.

| Notebook | Test | Key findings | Contribution to GRACE |
|---|---|---|---|
| `01_coin_calibration` (13 Nov) | Left pad facing up, 10-yen coins 0 → 45 g → 0, 3 repeats | ~17 counts/g (R² 0.95–0.97) on the positive-taxel sum; **no saturation up to 45 g**; `total` has a dead zone below ~5–9 g; repeats within ±5–18% | Sets the pad force signal (positive-taxel sum) and corrects the "19 g saturation" assumption. Stage 0 calibration for claim 2 |
| `02_marker_pick_place` (13 Nov) | Marker from the table into a bowl, gripper saved in the poses, cap 80, 10 runs | 10/10 success, no slips; grip held at the cap (0.215 A); during carry the pad signal dips at most ~10% within 100 ms; contact 2.03–2.14 s after `grasp` starts | **Fixed-grip baseline** for claim 3, and the noise floor a slip alarm must exceed. Showed the right pad's mounting problem (fixed 14 Nov) |
| `03_squeeze_pilot` (14 Nov) | Current cap 30 → 120 → 30 in steps of 10, 9 s holds; bottle near the top (4 runs), sponge narrow side (5 runs) | Sponge closes ~2× further than the bottle (0.41 vs 0.20 rad; ~0.6 vs ~1.2 A/rad). The jaw moves in **jumps** (gear friction): the current rises between jumps but the pads stay flat, and on unloading the jaw stays locked. The pads level out at cap 100–120 for the bottle and 90–100 for the sponge, at a jaw jump | **Claim 1:** objects separate on motor signals alone (loading branch). **Claim 2:** the pads follow the real jaw force while the current does not under friction; pad balance flags a poorly seated grasp. Sets the protocol for Experiment A |
| `04_experiment_A` (12 Dec) | Cap 30 → 130 in steps of 20, 5 s holds, short unload; block, bottle, tough, kitchen and netted sponges, 10 runs each (47 usable). Jaw distance in mm from the caliper fit | **Ranking from the gentle start of the squeeze:** compression from contact to cap 30 is block 2.4, bottle 2.5, tough 2.9, kitchen 3.7, netted 6.4 mm, repeatable within ±0.2–0.7 mm. At higher caps the sponges collapse to the squeeze limit. The block (fingers' own give) closes ~8 mm; the bottle neck is indistinguishable from it. Pads follow the jaw, not the current (4 vs 177 counts per step), but their signal flattens above cap ~50. Bottle: 7 of 13 starts touched only the left pad | **Claim 1 supported** on 5 objects: a short, low-current probe ranks firmness; objects stiffer than the TPU fingers group as "rigid". **Claim 2 refined:** touch gives contact state, seating (L/R ratio ~1 vs 1.7) and light-force sensing; the motor carries higher forces. Defines the GRACE probe (contact + caps 30–50) for the unknown-object demo |
| `05_load_cell_calibration` (14 Dec) | 5 kg load cell between the pads (`~/ForceSensor_ws`), cap 30 → 150 → 30 in steps of 20, 5 s holds, 11 runs | While loading, **F ≈ 35 N/A × current** (±0.5 N; cap 30 ≈ 2.8 N, 50 ≈ 4.7 N, 130 ≈ 12.3 N). Lowering the current keeps **93–96%** of the peak force (gearbox holds it). Pads: steep up to ~3 N, then only ~76 counts/N. Gripper gives 0.6–1.5 mm/N against rigid objects | **Forces in newtons for every result:** the GRACE probe (caps 30–50) is ~3–5 N; sponges collapse at ~7–8 N. Grip force is latched by the peak current, so release means opening. Pads are the sensor below ~3 N and for contact/seating; the motor carries higher forces (claims 1 and 2) |
| `06_experiment_B_crush` (15 Dec) | Inverted small paper cups (unloaded 42.2 mm at 30 mm height), cap 20 → +10 per step with jaw gap, pads and a manual across width each step, then step-wise release; 10 cups (`cup_squeeze_interactive.py`) | Crease at first contact (≈1.8 N) but width change only ≈0.1 mm; clear collapse at median ≈3.8 N (IQR 3.7–4.6 N); **no collapse event**, ≈1–2 mm per step; width back to unloaded after release, creases remain. Compression to cap 30 ≈2.2 mm (like block and bottle), then ≈2 mm/N (block/bottle ≈0.5). Pads per newton at cap 30 ≈670 (solids ≈1,100–1,200, bottle neck ≈340) | Probe must decide by cap 20–30. At cap 30 the cup looks like the bottle: claim 2 needs the **closing slope (mm/N)** as the motor feature, compared on all objects at caps 10–30. *Corrected 15 Dec evening: first version used 45 mm as unloaded width* |
| `07_experiment_B_hold` (15 Dec) | Inverted cups + 22.5 g coins, close straight at cap 10/15/20, fast lift (≈0.9 s), 5 s hold; 3 cups per cap (`cup_hold_interactive.py`) | Held 2/3 at every cap: drops not force-limited; all drops (cup slid out) just after the lift stopped, never during the hold; pads gave no useful warning (≤0.3 s). Width −0.8 mm while held, back to unloaded after. Right pad's published `total` hides light contact (positive sum is fine) | Cap 10 (≈0.95 N) is enough force for a light fragile object; the fragile branch needs a slow, short lift. **Part 3** (upright cups, cap 15, lift ≈3× slower): 5/5 stayed in the gripper (one turned ≈20°) vs 3/9 drops before; not yet significant (p≈0.26) and orientation + speed changed together |
| `08_feature_ranking_pilot` (16 Dec) | Re-analysis: 10 motor + pad features per run at caps 30/50 for 50 Exp A runs + 9 cups; random forest (rigid/soft/fragile) with mixed vs leave-one-object-out validation; one-feature trees; depth-2 tree | Mixed CV 100%, but on unseen objects the forest fails on block, bottle and cup. Best single feature on unseen objects (gentle vs firm): closing per newton 0.86 (majority 0.66); imbalance 0.90 is a bottle artefact; free depth-2 tree picks width + area (object recognition). Also: contact area grows fastest on cups (+53% cap 30→50); sponge pad signal relaxes in holds, solids creep up (`patterns_area_drift.png`) | Validate by leaving objects out; more objects per class beat more runs; keep set-up features (pose, width) out. Closing per newton is the lead motor measure; area growth for fragile vs soft. Run Exp C with `--settle-s 5` for drift |
| `09_experiment_C_lowcap_probe` (17 Dec) | Probe at caps 10/15/20/30 (food 10/15), 5 s per cap; morning: plain steps (`C_*`, 30 runs); afternoon: re-seat 6 mm between caps (`R_*`, 30 non-food + 9 food runs; `grace_grip.py --reseat-mm 6`) | Plain steps add no force below cap 30 (jaw +0.06 mm, pads +4.5 % from cap 10 to 20): gearbox static friction. Re-seat fixes it. Foods unmarked at cap 15. At caps 10-15 jaw closing alone can't separate block from cup (fingers give ~2 mm/N); best single measure on unseen objects: pad change during the first grip (0.82 vs 0.64 chance) — firm objects' pads keep rising, cup and foods stay flat. Rule *pads flat (≤2.5 %) and jaw gives (>1.4 mm/N)* sorts 37/39 runs (fitted on the same runs) | The probe must re-seat between caps. Claim 2's fusion holds at ~1 N via pad change + jaw closing. Next: cap-50 test of foods to confirm the gentle label; implement `--mode grace`; unknown-object comparison |
| `10_comparison_grace_vs_fixed` (17, 21 Dec) | `grace_grip.py --mode grace` (rule v2) vs `--mode fixed` (cap 50), slow lift, 5 s hold; inverted cups, bread, donuts, Chip Star chips, block, bottle neck, plastic ball, 3 sponges; 3 runs per condition | Cups, bread, donuts: GRACE 0/9 damaged (gentle every time, ≤0.29 mm width loss) vs fixed 10/10 (cups ≤2.34 mm, bread 4.5–5.1 mm, donuts 13.9–14.5 mm); at cap 50 soft food kept giving way during the hold (jaw −1.2 to −5.6 mm vs −0.2 to −0.3 mm at cap 15). Chips broke in every run (whole at cap 10, cracked on the re-seat to cap 15). Other six objects: no damage, all held except one GRACE bottle run | Claim 3: GRACE avoids the damage a fixed grip causes on collapsing and soft objects, and grips rigid ones the same. Lower limit: objects that break between ~1.0 and 1.4 N (chips) |

### Notes carried forward

- **Caliper fit (12 Dec):** pad gap (mm) = −7.82·θ² − 57.37·θ − 44.18 for gripper angle θ (rad); fully open = 55 mm,
  so objects must be under ~50 mm at the squeeze spot.
- **Sponge runs:** use `squeeze_rad: 1.2` so the top caps stay force-limited (at 0.9 the jaw reached its target).
- **Protocol for Experiment A** (from `03`): `close_sign: 1.0` in every sequence file; `squeeze_rad: 0.9`
  for soft objects; cap steps of 20 with 5 s holds; only one or two unloading steps; the load cell
  must be stepped up **and** down to measure the friction band.
- **Power:** the arm stopped responding during two sponge runs with no driver error, most likely a brief
  power dip at high gripper current. Check the supply before long runs.
- **Bottle runs:** the bottle leans slightly on the left finger after release, which leaves a residual
  on the left pad. That is contact, not a mount problem.

## Calibration

### Pad → load with coins (13 Nov 2026)

![Coin calibration: three repeats, loading and unloading](coin_calibration.png)

**Setup.** Left pad on the X6 finger, facing up and level. 10-yen coins (4.5 g each, 23.5 mm across),
stacked centred with no plate, 0 → 45 g → 0 in 4.5 g steps, about 5 s per step, 3 repeats without
re-zeroing between them. The load was labelled in the bag with `coin_marker.py` (`/calib_load_g`).
Full analysis: `analysis/01_coin_calibration.ipynb`.

**Key findings**

| | Sum of positive taxels | Published `total` |
|---|---|---|
| Response to load | Rises steadily to at least 45 g; slight bend above ~25 g | Rises to at least 45 g, but unevenly |
| Sensitivity | **~17 counts/g** (15–19 across repeats, R² 0.95–0.97), 23.5 mm contact | Not linear enough to quote one value |
| Smallest load seen | 4.5 g (first coin) | ~5–9 g (dead zone below that) |
| Spread between repeats | ±5–18% | ±20–40% |

- **No saturation up to 45 g.** The earlier "pads flatten out around 19 g" was wrong. The light weights
  in the 9 Oct test barely registered because of the dead zone at low load, not saturation.
- **Use the sum of positive taxels as the force signal** (`sum(max(delta, 0))` over the pad). `total`
  ignores taxels below the contact threshold, so it misses light touches and jumps when the contact
  shifts.
- **Placement matters.** In repeat 1, `total` stayed flat between 18 and 36 g and then jumped when the
  contact centre moved 2–3 taxels. The positive sum was much less affected.
- **Loading vs unloading:** no consistent hysteresis. The 10–40% differences, mostly at light loads,
  go both ways and come from handling the coins.
- **Settling:** readings still drifted during many 5 s holds (up to 20–40 counts/s). Hold calibration
  steps 8–10 s and use the last few seconds.
- **Zero offset after unloading:** about 10–50 counts (1–3 g). Re-zero before each grasp.

**Limits.** One pad, one contact size (23.5 mm disc) and loads up to 45 g only. The counts per gram
change with contact area (the sponge in `03` lit ~115 taxels per pad, the bottle neck 23–46), so check
them against the load cell between the jaws before using them as grip force.

### Pad mounting (14 Nov 2026)

Both pads are mounted the same way on the TPU fingers, kept compliant on purpose so the fingers can
conform to objects. After remounting, the two pads read within a few percent of each other on the
sponge. The TPU's own give is part of every squeeze measurement; the rigid-block run measures it.

### Gripper force with the load cell (14 Dec 2026)

5 kg bar load cell (HX711, Arduino Uno, `~/ForceSensor_ws`, topic `/load_cell/force`), calibrated with a
520 g water bottle. Squeezed on its side between the pads, current cap 30 → 150 → 30. Full analysis:
`analysis/05_load_cell_calibration.ipynb`.

![Force vs current](loadcell_force_vs_current.png)

- **Force per current while loading: 35 N/A** (0.095 N per cap unit), within ±0.5 N after each jaw jump.
- **The gearbox holds the grip:** after lowering the current to cap 30, the force stays at 93–96% of its peak.
  Grip force follows the highest current reached since contact; release by commanding the gripper open.
- **Pads vs force:** ~3,400 counts (both pads) by 2.8 N, then only ~76 counts/N up to 14 N. The pads are a
  force sensor only up to about 3 N; above that they still show contact, seating and changes.

| Cap | 30 | 50 | 70 | 90 | 110 | 130 | 150 |
|---|---|---|---|---|---|---|---|
| Force while loading (N) | 2.8 | 4.7 | 6.6 | 8.5 | 10.4 | 12.3 | ~14 |

## If something goes wrong

- `Permission denied` on the port: not in the `dialout` group (see setup).
- Left and right swapped: the USB numbers can change; see `src/flexigrasp/udev/99-flexigrasp.rules.example`.
- Viewer says NO DATA: the node is not running or the ports are wrong; read the node's log lines.
- Build error about a symbolic link: delete `build install log` and rebuild with `--symlink-install`.
- `No module named 'flexigrasp_msgs'`, or the bag says a pad topic has an "unknown type": the FlexiGrasp
  workspace is not sourced in that terminal.
- The arm stops responding mid-run with no error: check the power supply (see Notes carried forward).