# Map preparation tools

Tools in arcus-simulation (`sim_ws/src/scripts/map_preparation`) to turn a SLAM map from the car into what the 2D stack drives on: a cleaned map, a raceline, speed zones and algorithm zones. Run them on your host (they open windows):

```bash
cd ~/arcus-simulation/sim_ws/src/scripts/map_preparation && python3 prepare_map.py
```

`prepare_map.py` is a small window with one button per step, in order:

| Button | Runs | Does |
| --- | --- | --- |
| Import maps | `utils/importMaps.sh` | copies the SLAM maps from the car (scp; host and folders in the script's `CONFIG` block) |
| Clean map | `map_cleaner.py` | keeps only the track walls (see below) |
| Generate raceline | `generate_raceline.py` | plans the raceline and saves it as `(x, y)` CSV in metres |
| Generate speed zones | `generate_speed_zones.py` | polygons with a max speed |
| Generate algo zones | `generate_algo_zones.py` | polygons with an algorithm (`disparity` or `pure_pursuit`) |
| Edit speed coefficients | `edit_speed_coefficients.py` | speed coefficients per raceline arc |
| Export raceline / speed zones / algos | `utils/export*.sh` | copies the results to the car |

The maps are the newest timestamped YAML/PGM pair in the map folder (names like `slam_map_20260314_130422.yaml` + `.pgm`), unless a base name is forced in the config.

## Coordinates

- Grids are `int8`: `UNKNOWN(-1)`, `FREE(0)`, `OCCUPIED(100)`, built from the PGM and its YAML (resolution, origin).
- Paths inside the tools are `(row, col)` grid indices; CSVs are world `(x, y)` in metres. The Y axis is flipped between the two, because image rows grow downward while the ROS world frame grows upward.

## Cleaning the map (`map_cleaner.py`)

The map is binarized (walls = 255) and its contours found with `RETR_TREE`, which gives the parent/child hierarchy:
- the **outer** contour is the top-level contour with the largest area;
- the **inner** contours (islands inside the track) are direct children of the outer one with a meaningful area.

The auto-detected result is previewed (outer in red, inners in green). If it's wrong, pick the contours by hand: **LEFT/RIGHT** to cycle, **ENTER** to confirm (contours already chosen are drawn in green).

If one side is missing, it is generated from the other by probing along the contour normals, between a minimum and a maximum distance in pixels:
- `outer_from_inner`: normals point outside each inner contour, and a point is accepted only if it is outside all inner contours;
- `inner_from_outer`: normals point inside the outer contour.

## Raceline (`generate_raceline.py`, `raceline_config.py`)

Settings are in `raceline_config.py`:

| Setting | Default | Meaning |
| --- | --- | --- |
| `map_folder`, `forced_map_basename` | `slam_maps`, `""` | where the maps are; empty = newest pair |
| `csv_folder`, `csv_name` | `saved/`, `waypoints` | output |
| `start_world` | `[0, 0]` | start/finish position, world metres |
| `raceline_mode` | `min_curvature` | `astar`, `astar_no_min_curvature`, `min_curvature` or `manual_spline` |
| `safety_weight`, `turn_weight` | 100, 0 | A* costs: distance to walls, turning |
| `smoothing_factor` | 8000 | B-spline smoothing of the A* path |
| `manual_spline_smoothing`, `manual_spline_points` | 8, 1200 | manual spline mode |
| `enable_drag_edit` and `drag_*` | on | the drag editor after A* (see below) |
| `vehicle_width` | 0.3 m | margin for the min-curvature solver |
| `min_curv_smoothing_factor`, `debug_min_curvature` | 1000, off | min-curvature smoothing; debug plots of normals and widths |

Workflow:
1. Place checkpoints around the track in the window (and move start/finish if needed), or place spline control points in `manual_spline` mode. You can also import the last saved raceline.
2. The loop is planned with A* through start -> checkpoints -> start. A* uses a **brushfire** distance map (OpenCV distance transform, shifted by +1 so cells next to obstacles stay >= 2, the scale of the safety cost) with safety and turn penalties.
3. The path is smoothed with a cubic B-spline (`splprep`/`splev`).
4. Optionally, the **drag editor** lets you reshape it (see below).
5. In `min_curvature` mode, a minimum-curvature solver moves the line within the track: the centerline is ordered by tracing the map's skeleton as a graph (short spurs pruned; tracks with several loops, like a main loop + hairpin, are traced from a junction; user anchors choose the route), track widths left/right are found by raycasting along the normals (in metres, converted to pixels so units match), and the closed loop uses wrap-around second differences.
6. The result is saved as an `(x, y)` CSV in metres.

### Drag editor

Every `drag_handle_stride`-th point of the path becomes a handle you can drag; the raceline is rebuilt with a spline (`drag_smoothing_factor`).

| Setting | Meaning |
| --- | --- |
| `drag_adaptive_handles`, `drag_curvature_handle_ratio` | add handles in high-curvature areas (this fraction of the points) |
| `drag_min_handle_spacing` | minimum spacing between handles, in source points |
| `drag_influence_radius` | neighbouring control points on each side softly pulled along when dragging |
| `drag_preview_points`, `drag_final_preview_points` | preview resolution while dragging (low, for speed) and on release (high) |
| `drag_max_redraw_hz` | redraw rate cap while dragging |

The start/finish handle can be locked. Cancel returns nothing; confirm returns the edited path.

## Speed and algorithm zones

`generate_speed_zones.py` and `generate_algo_zones.py` open the map to draw polygons:
- **left-click**: add a vertex; **right-click**: undo the last one;
- set the max speed in the text box (speed zones) or pick `disparity` / `pure_pursuit` (algo zones) before committing;
- **New Polygon**: commit the current polygon (at least 3 vertices) and start another; **Save**: commit and exit; **Cancel**: discard.

CSV columns (world coordinates, metres): `polygon_id,vertex_index,x,y,max_speed` or `polygon_id,vertex_index,x,y,algorithm`.

## Speed coefficients (`edit_speed_coefficients.py`)

Assigns a speed coefficient from 0 to 2 (red at 0, orange at 1, green at 2) to arcs of the raceline. Two waypoints always define two arcs on a closed loop:
1. Click waypoint A, then waypoint B: one arc lights up in blue, the other is dimmed.
2. Click **Flip arc** to switch to the other arc.
3. Set the slider (it starts at the average of the active arc) and click **Apply**.
4. Repeat, then **Save & Close** (or **Cancel**).

## Fixing a bag for the sim (`ros_bag/fix_bag_for_simu.py`)

Removes the `map -> odom` TFs from a bag (the particle filter publishes them when the bag is replayed in the sim) and fixes relative timestamps, in two passes: find the time offset, then rewrite. The full replay procedure is in `ros_bag/README.md`.

```bash
python3 fix_bag_for_simu.py <input_bag> [output_bag]   # default output: <input_bag>_clean
```
