# KarV2 Competition Course Analysis & Mission Profile

Source inspected: [Intelligent Ground Vehicle Competition Block Diagram.pdf](../course/Intelligent%20Ground%20Vehicle%20Competition%20Block%20Diagram.pdf) (page 1).

## 1. Field Geometry Read from Diagram

- Overall dimensions: `14 m x 10 m` including `1,000 mm` clear safety buffer on all sides.
- Active field: `12000 mm x 8000 mm` (`12.0 m` east `+X`, `8.0 m` north `+Y` from bottom-left origin `O`).
- Zones & obstacles (all visually read coordinates in `config/mission_igvc_draft.yaml` are **DRAFT ONLY** until physically surveyed):
  - `START`: `2000 x 2000 mm` (`~ (1.5, 1.5)` m center), facing east; `4000 mm` straight travel to `01 NAV STOP`.
  - `01 NAV STOP`: `2000 x 2000 mm` (`~ (5.5, 1.5)` m center).
  - `02 STATIC BOX`: `600 x 600 mm / H800 mm` (`~ (7.7, 1.5)` m), north corridor marked `1500 clear`.
  - `OPEN TURN` (east): right-side U-turn heading westbound into terrain.
  - `03 TERRAIN / RAMP`: `3200 mm` length (`X`), `2000 mm` width (`Y`), `+150 mm` peak height.
  - `UNEVEN / H30 MAX.`: labelled `1500` across top and `1800 wide` below (`30 mm` max bump height vs `70 mm` wheel diameter). Verify exact orientation on site!
  - `OPEN TURN AREA` (west): left-side U-turn heading eastbound along upper lane.
  - `04 STOP ACTION`: vertical dashed trigger line (`~ x=7.0 m`, `y=6.8 m`) with red octagonal `STOP` sign icon.
  - `05 PARK / FINISH`: `2500 x 2000 mm CLEAR` (`~ (10.3, 6.8)` m center).

## 2. Explicit Unconfirmed Rule Parameters (Blocking Live Competition Start)

The supplied block diagram does **NOT** specify:
1. `dwell_nav_stop_s` (`01 NAV STOP` stop duration)
2. `dwell_stop_action_s` (`04 STOP ACTION` stop duration)
3. `stop_sign_trigger_mode` (surveyed coordinate vs camera vision vs both)
4. `start_trigger_mode` (local operator start vs external horn/signal)
5. `prior_mapping_permitted` (whether pre-run SLAM mapping is permitted)
6. `scoring_and_boundary_faults`

`config/mission_igvc_draft.yaml` sets `metadata.approved: false` and leaves these rules explicitly `unconfirmed` / `null`. Live `--mode mission` refuses to start until a field-surveyed, rule-confirmed profile sets `approved: true` and `origin: surveyed_field`.

## 3. Terrain & Perception Engineering Notes

- **30 mm uneven bumps vs 70 mm wheel**: Mechanically demanding; manual supervised inspection at crawl speed (`0.07–0.08 m/s`) is mandatory before autonomous terrain attempt (Gate G7).
- **2D LiDAR on ramps**: A planar 2D scan tilts on `+150 mm` ramps and cannot detect drop-offs; geofence margins, local costmap, and checkpoint ordering (`NAV_STOP -> AVOID_BOX_NORTH -> EAST_OPEN_TURN_ENTRY -> TERRAIN_RAMP_ENTRY -> TERRAIN_UNEVEN_EXIT -> WEST_OPEN_TURN_EXIT -> STOP_ACTION -> PARK_FINISH`) prevent shortcutting terrain while keeping collision monitoring active.
- **Optional Camera STOP Sign**: `karv2_stop_sign_node` provides local OpenCV red-octagon + temporal confirmation without cloud/ML dependencies if rules require visual sign detection.
