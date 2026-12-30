# Deck250 compact scaling series

Use one IFC and its matching JSON per case. Each file contains the entire deck for that case. The suffix B counts bays and C counts structural components. Cases.csv lists the dimensions, counts and filenames.

## Workstation run

Open the IFC4 file in a BIM viewer or import it into Revit. To run adaptive staging, use the corresponding JSON scene with its directed support edges. The adaptive mode requires the experiment code in Jee-K/IFC-TAMP at commit c6aae1a3b43b498f93118eea41708766bb5a2299 or a compatible checkout. The original main branch lacks the adaptive mode. Keep the JSON supplied here, since an IFC round-trip can change names, identifiers and connection metadata.

From the repository root in your configured environment, set DECK to the absolute path of the extracted folder. This example runs one 10-component trial.

```bash
DECK="$HOME/Downloads/Deck250_Compact"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONHASHSEED=17
export EXP_RATIO=3.0 EXP_TOUCH_CAP=3 EXP_IK_CAP=1 EXP_SKELETONS=4 EXP_POSES=3
python -u examples/pybullet/tamp/planner.py --batch \
  --scene "$DECK/Deck250_01B_10C.json" --scale 1 \
  --adaptive-stages --seed 17 --max-time 90 --mppi off \
  --task-planner ff-lazy --base-planner birrt
```

Change the JSON filename for each case. Leave scale at 1 because each scene already contains the requested number of bays. Use the same seeds, planner settings, hardware and time budgets at each size. Record both incomplete and complete trials. The adaptive search budget applies per candidate. Use a fresh log directory per trial if running concurrently.

## Geometry and controls

Each 600 × 420 mm bay retains the original 250 mm posts, 30 mm beam and joist depths and 310 mm total height. Each bay has four 40 × 40 × 250 mm posts, two 600 × 40 × 30 mm beams and four 40 × 420 × 30 mm joists. IFC lengths are in metres. Each bay adds 12 vertical support contacts. The only groups are grp_0 for joists, grp_1 for beams and grp_2 for columns. No removal sequence or target member is specified.

The uniform seam is 25 mm edge to edge. Center pitches are 625 mm in X and 445 mm in Y. Earlier bays retain their GUIDs and IFC coordinates as each new bay is added. The simulator recenters the full bounding box at load time. The first letter of a bay code indicates north, middle or south. The second indicates west, center or east. The numbers below show when each bay enters the series.

| Row | West | Center | East |
|---|---|---|---|
| North | NW · 8 | NC · 2 | NE · 4 |
| Middle | MW · 7 | MC · 1 | ME · 3 |
| South | SW · 9 | SC · 5 | SE · 6 |

At seven bays the center bay has neighbors on all four sides. Increasing the count also changes access and travel distance. These timings will measure scaling across growing physical layouts. The previous successful nine-bay run used much wider spacing, so repeat the nine-bay case with this compact geometry for a consistent comparison.

## Checks before delivery

All nine models were checked for consistent STEP references, box dimensions, local positions, group properties and IFC-to-JSON member identifiers. The repository's manifest loader, box contact detection logic and adaptive support graph were checked on all cases. In the complete 3 × 3 scene, zero separation generated 150 detected contacts. At 25 mm the result was exactly 108, with no cross-bay edges.

A conservative vertical sweep of the open Hand-E finger and housing envelopes at each nominal top grasp cleared neighboring members once the part's supported members were removed. This covers 22 top grasp locations per bay. It is a geometric screen only. Full robot reachability, IK, disconnect maneuvers, motion planning, replay and Revit import have not been tested for these compact files.
