# Hangar Scan

An autonomous system that finds and scans an unknown object in an 80 × 72 m aircraft hangar, built for the GrayMatter Robotics Hangar Scan Challenge. Upload an object STL and the simulation returns one stitched point cloud (PLY) in the hangar frame, with a report and a 3D playback of the run.

**[Run the simulation](https://oedeh-hangar-scan.hf.space)** · **[Results and 3D playback](https://obiedeh.github.io/hangar-scan/)** · **[Bill of materials and write-up (PDF)](bom/Hangar_Scan_BOM.pdf)**

**Boeing 787-10: 20.4 min, 78.9 % of the surface within 3 mm, 1.12 mm RMS, 0 collisions, about $377k with used scanners serviced by Leica ($535k all new), 7 of 20 sensors.**

## Run it locally

Tested on Ubuntu 24.04 with Python 3.12. Python 3.12 or newer and about 12 GB of free memory are needed for the 787. No GPU is used.

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

# the aircraft
python run_sim.py --hangar data/Hangar_model.stl --object data/b787_10.stl --out runs/787
# any other object
python run_sim.py --hangar data/Hangar_model.stl --object tests/objects/small_bracket.stl --out runs/bracket
```

On a headless Linux machine Open3D may also need `sudo apt-get install libgl1 libegl1 libgomp1 libx11-6`.

There is one fixed configuration, `config/system.yaml`, for every object. The web app uses the same file. `--yaw 37 --shift 4 -3 0` moves the object to another pose and `--seed 5` changes the random errors; the autonomy is not told about either.

Measured for this configuration:

| Object | Setup | Wall time | Peak memory |
|---|---|---|---|
| Boeing 787-10 | Python environment, 24 cores | 15.3 min | 10.3 GB |
| 1.2 m bracket | Python environment, 24 cores | 1.4 min | 6.8 GB |
| Boeing 787-10 | Docker limited to 8 CPUs and 24 GB | 15.2 min | within the limit |
| 1.2 m bracket | Docker limited to 8 CPUs and 24 GB | 1.2 min | within the limit |
| Boeing 787-10 | Hosted link, 8 vCPU and 32 GB | 21.7 min | 14.1 GB |
| 40 m turbine blade | Hosted link, 8 vCPU and 32 GB | 6.4 min | 7.1 GB |
| 1.2 m bracket | Hosted link, 8 vCPU and 32 GB | 1.4 min | 5.0 GB |

Local machine: `rtx-5090-workstation` (Intel Core Ultra 9 285K, 31 GB of memory; the GPU is not used), one run at a time. Local memory is the peak of the process; on the hosted link it is the peak of the whole container.

The web app, with the same pipeline behind an upload page:

```bash
uvicorn web.app:app --host 0.0.0.0 --port 7860
# open http://localhost:7860 , upload an STL, download scan.ply when the run is done
# 3D playback: http://localhost:7860/viewer?job=<job id>
```

Docker, the same image as the hosted link (which adds a stored 787 reference run):

```bash
docker build -t hangarscan .
docker run -p 7860:7860 hangarscan
# one run from the command line, results in ./runs
docker run -v "$PWD/runs:/app/runs" hangarscan python run_sim.py --hangar data/Hangar_model.stl --object data/b787_10.stl --out runs/787
```

Tests: `pip install -r requirements-dev.txt && pytest tests`.

### Outputs

* `scan.ply`: binary little-endian PLY with `x y z` (float32, metres, hangar frame) and a `sensor` tag (uchar): 4 for the crane, 5 and 6 for the Spots (0 to 3 are reserved for the optional catwalk scanners).
* `report.json`: time to full scan (simulated), coverage at 1 to 100 mm, RMS point error, scan pose error before and after map registration, collisions and scans per platform.
* `run_log.json`: every platform path, scan, battery swap and collision, with the time and the parts involved. The viewer plays it back.

## Results

| Object | Time to full scan | Coverage at 3 mm | Coverage at 100 mm | RMS error | Collisions |
|---|---|---|---|---|---|
| Boeing 787-10 | 20.4 min | 78.9 % | 99.3 % | 1.12 mm | 0 |
| 787, other random errors | 16.3 min | 70.0 % | 99.3 % | 1.45 mm | 0 |
| 787, moved and turned 8° | 15.3 min | 70.6 % | 99.1 % | 1.29 mm | 0 |
| 787, turned 180° | 19.1 min | 76.3 % | 99.3 % | 1.31 mm | 0 |
| 787, moved and turned -6° | 18.2 min | 73.6 % | 99.6 % | 1.18 mm | 0 |
| 787, turned 174° | 16.1 min | 72.4 % | 98.9 % | 1.17 mm | 0 |
| 40 m turbine blade on stands, turned 25° | 13.1 min | 89.0 % | 96.9 % | 1.67 mm | 0 |
| Ship hull block, turned 70° | 17.0 min | 67.7 % | 76.2 % | 1.84 mm | 0 |
| Flat plate | 7.2 min | 48.4 % | 100.0 % | 1.01 mm | 0 |
| 1.2 m bracket near a wall | 6.3 min | 67.6 % | 100.0 % | 1.37 mm | 0 |
| 20 cm part | 3.2 min | 56.3 % | 100.0 % | 0.77 mm | 0 |
| Table (not used in development) | 5.4 min | 75.0 % | 81.6 % | 1.22 mm | 0 |
| Torus (not used in development) | 6.1 min | 74.3 % | 87.8 % | 1.16 mm | 0 |
| 20 cm part, moved 60 m (not used in development) | 9.5 min | 55.9 % | 100.0 % | 0.76 mm | 0 |

Coverage counts a surface point when a cloud point lies within 3 mm, as the challenge defines it. The coverage at 100 mm shows what is missing altogether: mostly undersides at or below the 1.25 m height of the Spot's scanner (hull block, table) and the side an object rests on. The three cases marked "not used in development" were run once, after the settings were fixed.

Coverage of the 787 against the distance threshold: 8 % at 1 mm, 46 % at 2 mm, 79 % at 3 mm, 94 % at 5 mm, 98 % at 10 mm, 99 % at 25 mm, 99 % at 50 mm, 99 % at 100 mm.

![Coverage against distance threshold](bom/fig_coverage.png)

All numbers come from one pass of `bash scripts/regression.sh`. The same case with a different number of processor threads can end with one station more or less; on the bracket that changed the 3 mm coverage from 67.6 to 68.3 %. The same can happen on another processor: the hosted link scanned the 787 in 17.3 min with 76.8 % at 3 mm, 99.3 % at 100 mm, 1.22 mm RMS and 0 collisions, against 20.4 min and 78.9 % above. Both runs take the same first eight stations; at the ninth, two stations are almost equally good and rounding decides.

## The system

| Tier | Hardware | Job |
|---|---|---|
| Overhead | 1 × Leica RTC360, inverted in a stabilised frame on the hook of the hangar's existing crane | Top surfaces from above |
| Ground | 2 × Boston Dynamics Spot, each carrying an RTC360 on a payload mast | Sides and undersides: belly, wing undersides, gear, inlets |

1. **Search.** All three scanners run a 26 s full-dome scan from where they are parked. Returns that the hangar map does not explain are clustered into the object. Nothing is read from the object STL.
2. **Localise every scan against the hangar.** A robust point-to-plane fit against the hangar STL takes each scan from the platform's rough position (66 mm, 0.9° on the 787) to 1.1 mm and 0.001° RMS.
3. **Choose the next best view.** From the surface sensed so far, the planner predicts how much new 3 mm coverage a scan from each reachable place would add per second, including occlusion, and picks the place and the scanner setting with the best value. The three platforms work in parallel.
4. **Enter only known-free space.** Robots and crane move only through space that a finished scan has looked through.
5. **Stop when no scan is worth its time.** The required gain per second rises for small objects by one fixed formula.
6. **Merge.** In every 5 cm patch, points much less accurate than the best station are dropped; the rest are averaged per 4 mm voxel with inverse-variance weights.

Hardware cost is about $377k with used RTC360s that Leica has serviced and certified, or $535k with everything new. Every price, its source and the write-up are in `bom/Hangar_Scan_BOM.pdf`.

![Cost against time to full scan](bom/fig_cost_time.png)

## Code layout and the no-shortcut boundary

```
run_sim.py      command line entry point
hangarscan/
  sim/          simulator side: owns the object STL
    scene.py      ray casting (Embree through Open3D), clearance queries
    sensors.py    Leica RTC360 model (range noise, per-scan range error, angular error, field of view)
    bus.py        platforms, clocks, batteries, collision audit, run log
    scoring.py    coverage and RMS, after the run
  autonomy/     reads only the hangar STL and the bus
    hangar_map.py   the map        localize.py   scan registration    search.py    finding the object
    viewplan.py     next best view stations.py   where platforms fit  occupancy.py occupied and proven-free space
    mission.py      the mission    fusion.py     merging
  runner.py     wires one run together
config/
  sensor_config.yaml   every perception sensor with field of view, range, resolution, noise and data sheet links
  system.yaml          platforms, speeds, batteries and planner settings: the one configuration that is used
  system_fast.yaml, system_full.yaml   documented alternatives (shorter missions, four extra scanners); nothing selects them
web/            FastAPI app (upload, queue, downloads) and the three.js playback viewer
bom/            bom.yaml (prices and sources), writeup.md, make_bom.py -> Hangar_Scan_BOM.pdf
docs/           static showcase (python scripts/build_pages.py runs/<run>)
deploy/         hosted-link bundle (bash deploy/make_space_bundle.sh runs/<run>)
scripts/        regression pass, scorecard, figures, sensor models
tests/          boundary, free-space and repository checks
```

`hangarscan.autonomy` never imports `hangarscan.sim` and never opens an STL other than the hangar; `tests/test_boundary.py` fails if that changes. The mission talks to the simulator only through `SimBus`, which returns points in the scanner frame and prior poses with realistic errors. True poses stay inside the simulator and are used only for the audit after the run.

## Known limits

* Flat undersides at or below 1.25 m, the scanner height on Spot, are not covered. Leica publishes no scan height for a sitting Spot, so a lower station is not assumed.
* A small object far from all three parking positions is not seen by the first scans. The floor sweep then finds it: the moved 20 cm part took 6.3 of its 9.5 min to find.
* The last percent of detail on the 787 costs the most time. Time and 3 mm coverage vary between poses (15.3 to 20.4 min, 70.0 to 78.9 %) because the planner stops when the next scan adds too little.

## Issues found and fixed

| Issue | Cause | Fix and measured effect |
|---|---|---|
| Only 56 % of the 787 within 3 mm, in 26.2 min | Fixed station grid at the coarsest scanner setting | Next-best-view planner that also chooses the setting: 78.9 % in 20.4 min |
| A Spot touched the hull block, and in the first version the 787 in one pose | Space that no scan had seen counted as free | Free-space map from measured ranges: 0 collisions in the 14 runs of the table |
| A Spot stood idle under a wing for most of a run | The rule for standing was looser than the rule for walking away | One shared clearance rule: 308 of 308 stations reachable instead of 1 |
| Small objects were scanned far longer than needed (tiny part 7.8 min, flat plate 12.4 min) | The stop rule asked for a fixed share of the surface per second, which is easy on a small object | Required rate scales with the sensed area: 3.2 and 7.2 min |
| Simulated range error and tilt prior were better than the data sheet | 1 ppm instead of 10 ppm, 0.01° instead of 0.05° | Set to the data sheet values before the final runs |

## Third-party models

* Boston Dynamics Spot meshes: `spot_description` by Clearpath Robotics (BSD 3-Clause), converted to GLB. See `web/static/models/spot/LICENSE_spot_description.txt`.
* Leica RTC360 and SICK DL100: our own models, built by `scripts/build_sensor_models.py` from the dimensioned drawings in the Leica user manual and the SICK data sheet.

## Change log

* 2026-12-17: Links to the hosted simulation, the results page and the bill of materials added at the top of this README.
* 2026-12-17: Write-up gains a section on deploying at a customer hangar: first-week plan and known field risks.
* 2026-12-17: Measured run time, peak memory and results of the hosted link added, with the reason why a run can differ between processors.
* 2026-12-17: SICK DL100 price updated to the current RS listing, GBP 3,267.67 before tax ($4,234 at 1 GBP = 1.2957 USD, ECB rates of 11 December 2026). Totals: $376,842 with used scanners serviced by Leica, $535,452 all new.
* 2026-12-17: One fixed configuration for every object; the profile picker is gone from the upload page and the API. Next-best-view planner (`viewplan.py`) replaces the station grid. Free-space map (`occupancy.py`) keeps platforms out of unseen space. Stop rule scaled by object size. Range error and tilt priors set to the data sheet values. Ray casting moved to Open3D and runs in parallel. New RTC360 and DL100 models built from the manufacturers' drawings; the viewer lists all 7 perception sensors with their fields of view and has a close-up camera. Charging docks replaced by the standard charger and one spare battery per Spot. BOM prices re-sourced with references; total about $377k with used scanners serviced by Leica, $535k all new. Live queue position and expected finish time on the upload page. Figures, scorecard, free-space tests and repository checks added.
* 2026-12-17: Fast scan profile (787 in 16.4 min at 99.6 % coverage, from 26.5 min), selectable on the upload page. Crane stations over empty floor are skipped. A blocked Spot waits for the other one instead of giving up. Coverage-versus-threshold curve in the report and `scripts/coverage_curve.py`. One-pass `scripts/regression.sh` for every quoted number. The live link's worker fails a job with the error if the simulator cannot start, and the Docker image installs all Open3D runtime libraries.
* 2026-12-17: Lean system is now the default (crane + 2 Spots, all three search). Spot deconfliction, robust localisation fallback, shared Spot station pool, BOM PDF, GitHub Pages showcase, Space bundle, tests on three unseen objects.
* 2026-12-16: First complete pipeline. Simulator, RTC360 model, map-based localisation, station planner, Spot A* paths, accuracy-aware fusion, web app and playback viewer.
