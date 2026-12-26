# Vendored upstream sources (ground segmentation for nav_stack:=ground)

| Package | Upstream | Commit |
|---|---|---|
| `ground_segmentation` | https://github.com/dfki-ric/ground_segmentation | `e5aa4c2c47a961eae491056cf616fd415ff3d602` |
| `ground_segmentation_ros2` | https://github.com/dfki-ric/ground_segmentation_ros2 | `c0d60fd8ddcf561d006a907e04c84f9a8847372a` |
| `nav2_ground_consistency_costmap_plugin` | https://github.com/dfki-ric/nav2_ground_consistency_costmap_plugin | `41cec620efba6c370dccfc59a6ec1134775ff48a` |

Copied without their `.git` and `images/` (demo GIFs, 66 MB). Licenses are kept in each package.
To update: re-clone at a newer commit and replace the directory.

## Local changes (ARCh)

- `nav2_ground_consistency_costmap_plugin`: new layer parameter `clearable`
  (default `true` = upstream behaviour). `false` makes `isClearable()` return
  false (partial clears) AND makes `reset()` keep the evidence - Nav2's
  `ClearEntireCostmap` service calls `reset()` on every layer without asking
  `isClearable()`. So no recovery erases the layer's evidence. Used in the GLOBAL costmap
  (`nav2_params_ground.yaml`), where the layer is the map itself: before, every
  failed plan triggered a global clear and the global costmap collapsed back to
  the area around the rover.
- `nav2_ground_consistency_costmap_plugin`: **auto-grow** (`auto_grow`,
  `grow_margin`, `grow_step`, `grow_max_size`, `goal_margin`, `goal_topics`).
  For a fixed (non-rolling) costmap: when the robot comes within `grow_margin`
  of the edge, or a goal published on `goal_topics` lies outside, the layer
  calls `LayeredCostmap::resizeMap` (as the static layer does for a bigger
  map) to enlarge it, up to `grow_max_size`. Evidence is world-keyed, so
  nothing is lost. Cells are kept outside the window (bounded to
  `grow_max_size` around the map centre), and a robot pose far outside the
  map (localisation jump) does not trigger growth.
