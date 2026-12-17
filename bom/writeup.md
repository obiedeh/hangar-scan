# System write-up

## Results first

**Cost: about $377k with Leica-serviced used RTC360s (sourced), $535k all new.** One 787-class scan takes about 20 simulated minutes at about 1 mm accuracy and reuses the crane the hangar already owns.

**Three laser scanners, one existing crane and two walking robots measure a Boeing 787-10 to millimetre accuracy in 20.4 simulated minutes, with no operator input, no markers and no trackers.** It uses **7 of the 20** allowed sensors. One fixed configuration handles every object, from a 20 cm part to the aircraft.

The design idea is to use what the hangar already has. **Its own crane becomes the overhead scanner platform, and the building itself is the position reference**, so no gantry, drone, tracker or target is bought or installed. The same scanner model rides on the crane and on both robots.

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

Coverage follows the challenge definition: a surface point counts when a cloud point lies within 3 mm of it. All objects sit at positions the software does not know.

![Cost against time to full scan, with the entries of the Results page that publish both values (read on 16 December 2026). At the 100 mm threshold this system covers 99.3 % of the 787; S-07 and S-05 report 95.3 % and 95.8 %.](fig_cost_time.png)

## What is different about the hardware

- **The hangar's own crane is the overhead scanner platform.** Every top surface needs a view from above. Instead of a gantry, a lift or a drone, one scanner hangs inverted from the crane that is already there. The added cost is a frame, a re-reeving kit and position control.
- **The building is the reference.** Every scan is a full dome, so it always sees the floor, walls, roof and catwalks. Matching it to the hangar model places the scanner within about 1.1 mm. Nothing has to be stuck on the aircraft, surveyed or tracked.
- **One instrument in the air and on the ground.** All three scanners are the same model, so there is one error budget, one calibration routine and one spare, and the clouds merge without bias between sensor types.
- **Legs go where wheels cannot.** Spot walks under the belly, past the landing gear and over hoses and chocks. Leica supplies the integration for this scanner.
- **No charging infrastructure.** The longest run uses 23 % of one Spot battery. A standard charger and one spare battery per robot replace docking stations.

## How a run works

1. **Search (34 s).** All three scanners record a full dome from where they are parked. Returns that the hangar model does not explain are clustered into the object. If nothing is found, the robots and the crane sweep the floor.
2. **Choose the next best view.** The planner keeps a model of the surface measured so far. For every place a platform could go, it predicts how much new 3 mm coverage a scan there would add, including what is hidden behind other parts, and divides by the travel and scan time. The free platform takes the best station and the scanner setting (12 mm or 6 mm at 10 m) with the best net value.
3. **Work in parallel.** The crane and both robots act independently. A scan's data reaches the planner only when that scan has finished.
4. **Stop when it no longer pays.** Scanning ends when no station adds enough surface per second. The required rate rises smoothly for small objects, by one formula, so a bracket does not get an aircraft's scan plan.
5. **Merge.** In every 5 cm patch the most accurate stations win; overlaps are averaged on a 4 mm grid with inverse-variance weights. The result is one PLY in the hangar frame.

![Coverage of the 787 at different distance thresholds. The first version of the planner used a fixed grid of stations.](fig_coverage.png)

## Safety

- **Unknown space is off limits.** Robots and crane may only enter space that a finished scan has looked through and found empty. A surface nobody has seen yet is never mistaken for open floor.
- **Margins.** Spot keeps 0.2 m beyond its body radius, crane stations keep the scanner centre 1.2 m from any sensed surface, and the two robots stay 2 m apart.
- **Independent audit.** The simulator checks every move of every platform against the true geometry, including the hoist ropes, and logs each contact with time and part. The planner never sees this audit. The runs in the table had 0 collisions.

## Position estimation

The platforms know roughly where they are: the crane from two SICK DL100 distance sensors and a hoist encoder, Spot from its odometry. In the 787 run these priors were off by 66 mm and 0.9° RMS. Each scan is then registered to the hangar model with a robust point-to-plane fit that ignores the object, which brings the error to **1.1 mm and 0.001°** RMS against the simulator's hidden truth. Because every scan is tied to the same rigid map, errors do not accumulate from scan to scan.

## Simulation and the no-shortcut boundary

The software has two packages. The simulator (`hangarscan.sim`) owns the object STL and uses it only to cast scanner rays, audit collisions and score the finished run. The autonomy (`hangarscan.autonomy`) searches, plans, registers and merges. It never imports the simulator and opens no model except the hangar; a unit test fails if that changes. Between them it gets only what real hardware gives: points in the scanner frame and an imperfect position estimate.

Sensor values come from the data sheets in `config/sensor_config.yaml`. For the RTC360 that is 1.0 mm + 10 ppm range error per scan, 18 arcsec angular error, range noise of 0.6 mm at 10 m (the data sheet's 0.4 mm, degraded for matte paint), a 300° vertical field of view, 0.5 to 130 m range and no returns beyond 80° incidence. Full-dome times are charged at 26 s (12 mm) and 60 s (6 mm) plus 8 s of overhead; Leica's manual gives 25 s and 50 s. Spot walks at 1.2 m/s of its 1.6 m/s maximum and needs 4 s to settle. The crane moves at 0.5, 0.33 and 0.13 m/s on its axes with a 6 s sway settle.

## Choices and costs

- **Why the RTC360.** It finds the object, locates itself and measures the surface with one instrument. A cheaper scanner with a 45 m range cannot use the far walls as its reference. On 9 June 2026 Leica announced the RTC300, RTC500 and RTC700 as its successors. The RTC360 is still offered by dealers and used, and Leica's Spot integration was built for it. The primary total uses three used units that Leica has serviced and certified, at $32,130 each (EUR 29,695, converted at the ECB rate of 11 December 2026). New units at $85,000 raise the total by about $159k.
- **Why two Spots.** Undersides are most of the remaining work once the crane has covered the top, and two robots halve it.
- **What we left out.** Four more scanners on the catwalk were tested with the first planner: no coverage gain for about $350,000. Docking stations, trackers and targets are not needed.

## Deploying at a customer hangar

The simulation proves the method; the first week on site proves the hardware. This is the plan, assuming the crane frame, reeving kit and load test are finished beforehand.

1. **Site survey, day 1.** Scan the empty hangar and compare it with the customer's drawings. The hangar map is the position reference, so differences (a moved catwalk, new racking) are corrected in the map before the first job.
2. **Crane integration, days 1 to 2.** Mount the RTC360 frame on the hook, fit the two SICK DL100 sensors to the runway, and agree hoist limits and a lockout procedure with the crane operator.
3. **Spot setup, day 2.** Map floor zones, no-go areas and the charging point, and agree right-of-way rules with floor staff.
4. **Calibration and proof, day 2.** Scan a reference part of known dimensions and report the accuracy measured on the customer's own floor.
5. **Supervised runs, days 3 to 5.** Run real jobs with an operator present, log every stop, block and retry, and set the clearance margins for the site.
6. **Handover.** An operator checklist, a report for every scan (sensed area, position-fit quality, contacts, skipped stations) and a weekly review of partial scans.

**Known field risks and what we do about them**

- **Low undersides, below about 1.25 m.** Not covered today. On site, raise the part on higher stands, or add a low scan station or a short-range sensor on an arm once its real height is confirmed.
- **The building drifts from its map.** Run a short map check every shift. A scan whose position fit fails already falls back to the platform's own estimate and is counted in the report.
- **Real surfaces are harder.** Bare metal and dark coatings return noisier data than the matte surfaces in the simulation. Test-scan the customer's actual parts during calibration.
- **A shared floor.** People and carts cause stops and replanning, which the simulation does not include. Quote cycle time for a busy floor, not an empty one.

## Limits

- Coverage at 3 mm depends on point spacing and stays below 100 % where surfaces are steep, narrow or seen only from afar. At 100 mm the 787 is 99.3 % covered.
- The scanner on Spot sits 1.25 m above the floor, so flat undersides at or below that height stay unseen. Leica publishes no scan height for a sitting Spot, so a lower station is not assumed. This explains the 76.2 % at 100 mm on the hull block (underside 1 m high) and the 81.6 % on the table (underside 1.25 m high). The side an object rests on cannot be seen either, which is why the flat plate stays near half at 3 mm.
- A small object far from all three parking positions is found by the floor sweep, not by the first scans. The moved 20 cm part took 6.3 of its 9.5 minutes to find.
- RMS error ranges from 0.76 to 1.84 mm over the table, with the blade and the hull block highest. Each scan draws one range error of about 1 mm, as in the data sheet, and averaging overlaps removes only part of it.
- The hangar model shows the crane bridge parked, so the simulated bridge does not block any view. The registration treats it as an outlier.
- Prices without a public source are marked as estimates. The total excludes the crane itself and integration labour.
