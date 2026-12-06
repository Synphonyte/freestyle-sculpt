# Changelog

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

- Updated `mesh-graph` to 0.12, `parry3d` to 0.31, `bevy` to 0.20 and `rerun` to 0.43.
  `TopologyManager`'s protected sets are now `mesh_graph::hash` sets
- `morphological_open_close` zips sheets that its offset puts exactly face to face
  before merging, which used to tear holes
- Vertex movement along normals ignores non-finite normals instead of turning the
  position into NaN. Hole punching also stops counting a zero offset as progress, and
  the collision merge gate skips zero or non-finite normals like missing ones
- `TranslateDeformation` and `ErodeDilateDeformation` count their steps from
  `strength²`. Translate under-counted for `strength > 1` (steps larger than
  `max_move_dist`) and did nothing for a negative strength
- `DeformationField::apply` computes the vertex normals up front when the mesh has
  none, and no longer leaves a map that covers only the selection. Subdivision stalls
  on a vertex without a normal and left the vertex it had just added without faces;
  with a partial map that happened on the first subdividing stroke. The vertices
  that collapse and merge add get their normals right away, so the map stays
  complete. `Some` normals must now cover the whole mesh (`debug_assert!`), which
  `punch_hole` also checks
- `cleanup_mesh` without topology changes, and on hitting its iteration cap, clears
  the protected sets on return, so they no longer grow across strokes
- Warn when the step count of `apply` or `morphological_open_close` is capped.
  Documented the step cap, `punch_hole` needing vertex normals (now a
  `debug_assert!`) and that `TopologyManager` must be recreated when the sculpt
  params change
- Documented `CompoundDeformation`: which part of the compound's behaviour is
  derived from its fields, why its movement bound is conservative, and a doc
  example of summing a dilating and an eroding field that `cargo test` runs
- `Ray::cast_ray_and_get_face_id` takes the face from the ray cast itself
  (`mesh-graph`'s new `cast_local_ray_and_get_face`) instead of projecting the hit
  point back onto the mesh. The second query is gone, and the returned face can no
  longer be one the ray did not hit
- `CompoundDeformation` reports `allow_topology_change` as the conjunction of its
  fields' answers, so a field that needs the topology to stay put is not overruled by
  being put in a compound
- Documented that an open's merge distance (`2 * max_thickness_half`, which scales with
  `max_edge_length`) can weld and collapse a thin body during its erode phase, so a
  coarse mesh can lose a part that still has material after the amount.
  `eroding_a_thin_box_follows_the_mesh_not_the_solid` pins a coarse case that is
  consumed and the same body at a finer resolution surviving
- Fixed the examples' build (missing `mask` argument, bevy 0.20, mesh-graph main,
  and no more sibling `../mesh-graph` checkout needed for the log viewer)
- `TopologyManager::sync_mesh_graph` only moves the collider of a vertex that actually
  moved. Setting every collider's translation marked all of them modified, and rapier's
  next step redoes the broad-phase AABB and the narrow-phase pairs of exactly the
  modified colliders, so every cleanup iteration - and with topology changes, every
  merge - paid for a whole-mesh collision step. Measured, same fixtures, 3 runs each:
  a 60-stroke brush pass 1.6-1.8x faster, the hourglass open 1.3x, a two-sheet weld
  1.35-1.45x. The merged geometry is unchanged (`sync_marks_only_the_colliders_that_moved`
  pins the property)

  Scoping the cleanup pass itself was measured twice and dropped. To the region a merge
  touched: 2.0 ms scoped against 2.3 ms for a whole-mesh pass at 122,880 halfedges,
  because that pass costs 2.1 ms before it collapses anything (`halfedges_map` maps
  every edge) and the merge's region there carried almost all of that work again. To a
  brush region: 30 passes over the 596-vertex region an erode stroke selects cost
  52.9 ms scoped against 48.3 ms whole, and left more edges out of band (880 against
  710) - `run_scoped`'s bookkeeping and the collapse's whole-mesh boundary snapshots are
  paid either way, and the work scoping can skip is not where the work is
- `DeformationField::apply` skips its pre-move whole-mesh pass when the mesh is known to
  be in band. `TopologyManager` records the last `cleanup_mesh` verdict (`edges_in_band`,
  with `invalidate_edges_in_band` for anything that moves vertices outside the cleanup),
  so the pass - a whole collapse and subdivide, 12.5% of a stroke - runs when the band is
  in doubt instead of on every stroke. Measured over 60 brush strokes on a
  58,230-halfedge mesh: 597/593/604 ms with the pass against 526/510/524 ms without,
  13.1%. `the_edge_band_flag_follows_the_last_cleanup` and
  `a_stroke_only_pays_for_the_pre_cleanup_when_the_band_is_in_doubt` pin it; an app that
  moves vertices without invalidating costs one stroke, whose own cleanup records the
  verdict so the skip does not repeat
- Documented why `update_collisions_and_merge` merges one pair per call and re-steps
  instead of batching the pairs of one collision step. Batching was measured (up to
  3x on a recorded session: the lasso hole punch replay 125.8 s -> 41.4 s, `cargo test`
  21 s -> 10.5 s) and rejected: every exclusion rule tried - pairs sharing a vertex,
  then sharing a one-ring, then what the merge reports as rebuilt - still leaves a weld
  that depends on the order the collision pairs come back in, which the
  `weld_order_sweep_stays_watertight` sweep catches as holes (23, 55 and 71 boundary
  halfedges in three cells) and, in the last case, as a stack overflow

## [0.12.0] - 2026-09-13

- Updated dependency `mesh-graph` to 0.11
- `SculptParams::from_mesh_graph` now scales the median edge length by
  `RESOLUTION_NEUTRAL_EDGE_LENGTH_FACTOR` (1.6) so the input mesh's resolution is
  preserved instead of tripling the triangle count on the first cleanup pass
- Added `SculptParams::from_mesh_graph_with_factor` to choose the detail level
  explicitly
- Replaced the hand-rolled `FloatOrd` in `GeodesicWithFalloff` with
  `ordered_float::OrderedFloat` (already in the tree via `parry3d` and `mesh-graph`,
  no extra build)
- Fixed `cleanup_mesh` logging `did not converge` on every normal completion of the
  `allow_topology_change == false` path
- `cleanup_mesh` now returns `EdgeLengthCleanup` and stops as soon as both
  edge-length ops report a clean mesh

## [0.11.0] - 2026-09-10

- Updated dependency `mesh-graph` to 0.10
- Fixed the debug-only `instrumentation` feature, which was declared in 0.10.0 but
  did not compile: it now enables `mesh-graph/instrumentation` and pulls in `gltf`,
  so `--features instrumentation` builds and runs the replay tests. It records every
  topology operation into an internal journal and enables mesh-graph's per-operation
  integrity validators, so a mesh corruption can be dumped and replayed. Not part of
  the public API and never to be enabled for a release build.

## [0.10.0] - 2026-08-31

- Updated dependencies `mesh-graph`, `parry3d`, `rapier3d`, and `rerun`
- Added `morphological_open_close`
- Hardened against endless loops

## [0.9.0] - 2026-07-27

- Updated dependencies `mesh-graph`, `bevy`, `parry3d` and `rapier3d`
- `cleanup_mesh` now has the option to ignore topology changes
- The trait `DeformationField` has now a method `allow_topology_change` that returns `true` by default.
  - The `SmoothDeformation` now ignores topology changes by returning `false` from `allow_topology_change`.

## [0.8.1] - 2026-07-27

- Safeguards against infinite loops

## [0.8.0] - 2026-06-17

- Updated dependencies rerun, mesh-graph, parry3d, rapier, glam and itertools

## [0.7.0] - 2026-04-10

- Updated dependencies hashbrown, rerun and mesh-graph

## [0.6.0] - 2026-03-14

- Refactored the API
- Added `punch_hole`
- Implemented topology genus change, i.e. you can now split and join surfaces
- Updated dependencies

## [0.5.0] - 2025-12-22

- `SculptParams::from_mesh_graph()` now takes a parameter `min_edge_length`.
- Updated dependencies `mesh-graph` and `rerun`.

## [0.4.1] - 2025-10-08

- Fixed BVH

## [0.4.0] (yanked) - 2025-10-07

- Hardened against panics
- Updated mesh-graph to version 0.3 and other dependencies to their latest versions

## [0.3.0] - 2025-06-01

- Made selector metric configurable
- Smooth deformation is 90% less sensitive

## [0.2.0] - 2025-05-29

- Made selector fields public
- Updated parry3d to version 0.21
- Updated mesh-graph to version 0.2
- Added `from_mesh_graph` constructor to `SculptParams`
- Added `serde` support
- Fixed selection handling while sculpting
- Fixed mouse handling for the translate deformation

## [0.1.1] - 2025-05-15

- Made `SculptParams::new` const

## [0.1.0] - 2025-05-15

- Sculpting without topology genus changes works
- Implemented deformations fields:
  - Smoothing
  - Translation
- Implemented two selectors
  - Sphere with falloff
  - Surface sphere with falloff
- Bevy example
- Rerun debug
