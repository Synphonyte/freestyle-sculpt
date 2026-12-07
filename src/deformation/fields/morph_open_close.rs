use std::fmt::Debug;

use glam::Vec3;
use mesh_graph::MeshGraph;
use parry3d::query::PointQuery;
use tracing::{error, instrument, warn};

use crate::{
    SculptParams,
    deformation::{Change, TopologyManager, cleanup_mesh, normal_offset},
};

/// Morphological open/close — global mesh operator.
///
/// Every vertex is moved along its normal. The sign of `amount` selects
/// the order of the two phases:
///
/// * `amount > 0` => **open**  = erode (`-normal * |amount|`) then dilate (`+normal * |amount|`).
///   Removes small protrusions and thin bridges.
/// * `amount < 0` => **close** = dilate (`+normal * |amount|`) then erode (`-normal * |amount|`).
///   Fills small gaps and fuses close sheets via the topology manager.
///
/// `amount` is the offset per phase. Each phase moves in steps of at most
/// `params.max_move_dist_squared.sqrt()`, capped at 200 steps; beyond that the steps
/// grow and colliding sheets can pass through each other, so keep
/// `|amount| <= 200 * max_move_dist`. `0`, non-finite or near-zero
/// values are a no-op (warns). Topology merges run between and after the
/// two phases via [`cleanup_mesh`] with `allow_topology_change = true`,
/// so a close can fuse sheets separated by less than `2 * params.max_thickness_half`.
///
/// That merge distance is a property of the mesh, not of the solid: `max_thickness_half`
/// scales with `max_edge_length`, and eroding moves every surface inward, so both sides of
/// a body approach each other. A part that comes within the merge distance during the
/// erode phase is welded and the following cleanup collapses it, so on a coarse mesh an
/// open can delete a body that still has material left after the amount - while the same
/// body at a finer resolution survives. Both outcomes are pinned by
/// `eroding_a_thin_box_follows_the_mesh_not_the_solid`. If a part must not be removed, keep
/// `thickness - 2 * amount` (the thickness the erosion leaves) clearly above
/// `2 * params.max_thickness_half`.
///
/// To allow for non-uniform open/close amounts, you can provide a tuple of two values to `amount`.
/// The first value is used for the first phase, and the second value is used for the second phase.
/// For example, `(0.1, -0.2)` would dilate by `0.1` then erode by `0.2`.
/// If you want to effect a morphological **open**, the first value should be *negative* and the second value should be *positive*.
/// On the other hand, if you want to effect a morphological **close**, the first value should be *positive* and the second value should be *negative*.
///
/// `mask` is used to determine which points to affect. Everything that is inside the mask is affected,
/// and everything that is outside is left alone (apart from the mesh cleanup which is applied to the whole mesh).
/// You can provide anything that implements [`parry3d::query::PointQuery`] or `()` for no mask.
#[instrument(skip(mesh_graph, params, topology_manager, mask))]
pub fn morphological_open_close<M>(
    mesh_graph: &mut MeshGraph,
    params: &SculptParams,
    topology_manager: &mut TopologyManager,
    amount: impl Into<MorphOpenCloseAmount> + Debug,
    mask: impl ContainsPoint<M>,
) {
    let amount = amount.into();

    // Validate before touching the mesh: zero / non-finite amounts are a no-op.
    // This must run before pre-cleanup below, otherwise a no-op amount would
    // still collapse/subdivide the mesh and break the documented guarantee.
    if amount
        .get_amounts()
        .iter()
        .any(|signed| *signed == 0.0 || !signed.is_finite())
    {
        error!(
            "morphological_open_close: amount must be finite and non-zero, got {:?}. Aborting.",
            amount.get_amounts()
        );
        return;
    }

    // Cheap early-out: if mesh has no vertices, nothing to do.
    if mesh_graph.positions.is_empty() {
        return;
    }

    // Ensure normals exist — erode/dilate move along normals.
    if mesh_graph.vertex_normals.is_none() {
        mesh_graph.compute_vertex_normals();
    }

    // Pre-cleanup to enforce edge length invariants before moving.
    crate::deformation::collapse_until_edges_above_min_length_with_weld_capture(
        mesh_graph,
        params.min_edge_length_squared,
        &mut topology_manager.protected_vertices,
        None,
    );
    mesh_graph.subdivide_until_edges_below_max_length(
        params.max_edge_length_squared,
        &mut topology_manager.protected_halfedges,
        &mut topology_manager.protected_vertices,
    );

    #[cfg(feature = "rerun")]
    mesh_graph.log_rerun();

    for signed in amount.get_amounts() {
        apply_phase(mesh_graph, params, topology_manager, signed, &mask);

        // Normals are invalidated by merges/subdivisions — recompute before
        // the next phase and for final output.
        mesh_graph.compute_vertex_normals();

        #[cfg(feature = "rerun")]
        mesh_graph.log_rerun();
    }

    mesh_graph.rebuild_bvh();
}

fn apply_phase<M>(
    mesh_graph: &mut MeshGraph,
    params: &SculptParams,
    topology_manager: &mut TopologyManager,
    signed_amount: f32,
    mask: &impl ContainsPoint<M>,
) {
    let mag = signed_amount.abs();
    if mag == 0.0 || !mag.is_finite() {
        return;
    }

    // Step count mirrors DeformationField::apply: ceil(sqrt(max_move² / max_move_dist²)).
    // Global operator: max movement == |amount| (weight 1.0 for all vertices).
    const MAX_STEP_COUNT: f32 = 200.0;
    let needed_steps = (mag * mag / params.max_move_dist_squared).sqrt().ceil();
    if needed_steps > MAX_STEP_COUNT {
        warn!(
            "morphological_open_close: amount {signed_amount} needs {needed_steps} steps, \
             capped at {MAX_STEP_COUNT}; steps exceed max_move_dist and collisions can be missed"
        );
    }
    let steps = needed_steps.clamp(1.0, MAX_STEP_COUNT) as usize;

    let factor = 1.0 / steps as f32;

    for _ in 0..steps {
        // The mesh folds as it is offset, so the normals from the previous step no
        // longer describe it: they drive the motion in the wrong direction and make
        // the merge gate in `TopologyPhysicsHooks` reject colliding sheets.
        mesh_graph.compute_vertex_normals();

        mesh_graph.optimize_bvh_incremental();

        // Move every vertex along its normal by signed_amount * factor.
        // Missing normal → skip (vertex created mid-cleanup before normals recomputed).
        if let Some(normals) = mesh_graph.vertex_normals.as_ref() {
            for (v_id, pos) in mesh_graph.positions.iter_mut() {
                if !mask.contains_point(*pos) {
                    continue;
                }

                if let Some(n) = normals.get(v_id) {
                    *pos += normal_offset(*n, signed_amount * factor);
                }
            }
        } else {
            // Should not happen — we compute normals before each phase — but handle gracefully.
            for (v_id, pos) in mesh_graph.positions.iter_mut() {
                if !mask.contains_point(*pos) {
                    continue;
                }

                if let Some(n) = mesh_graph.vertex_normals.as_ref().and_then(|m| m.get(v_id)) {
                    *pos += normal_offset(*n, signed_amount * factor);
                }
            }
        }

        // Sheets `2 * amount` apart now coincide; merging into that tears holes.
        zip_coincident_sheets(mesh_graph, topology_manager);

        // The offset moved every vertex, so a seeded pass would measure the whole mesh
        // anyway, and the collider sync has nothing narrower to visit.
        cleanup_mesh(mesh_graph, params, topology_manager, true, Change::Unknown);
    }
}

/// [`MeshGraph::zip_coincident_patches`] over the whole mesh (the offset moved every
/// vertex), keeping the protected sets free of dead ids.
fn zip_coincident_sheets(mesh_graph: &mut MeshGraph, topology_manager: &mut TopologyManager) {
    let scope = mesh_graph.vertices.keys().collect::<Vec<_>>();
    let zip = mesh_graph.zip_coincident_patches(scope);

    for v_id in &zip.removed_vertices {
        topology_manager.protected_vertices.remove(v_id);
    }
    for he_id in &zip.removed_halfedges {
        topology_manager.protected_halfedges.remove(he_id);
    }
}

/// Amount of open/close deformation to apply to a mesh.
///
/// You don't need to use this enum directly. When calling [`morphological_open_close`], you can use a simple `f32` value for uniform open/close amounts, or a pair `(f32, f32)` for non-uniform amounts.
pub enum MorphOpenCloseAmount {
    /// Use the same amount for the two dilate/erode operations.
    Uniform(f32),
    /// Use a different amount for the two dilate/erode operations.
    /// Use the first value for the first operation and the second value for the second operation.
    /// Note that one should be positive and the other negative depending on if you want to do a morphological open or close operation.
    /// For an open operation, the first value should be negative and the second value should be positive.
    /// Consequently, for a close operation, the first value should be positive and the second value should be negative.
    NonUniform(f32, f32),
}

impl MorphOpenCloseAmount {
    pub fn get_amounts(&self) -> [f32; 2] {
        match self {
            Self::Uniform(amount) => [-*amount, *amount],
            Self::NonUniform(amount1, amount2) => [*amount1, *amount2],
        }
    }
}

impl From<f32> for MorphOpenCloseAmount {
    fn from(value: f32) -> Self {
        Self::Uniform(value)
    }
}

impl From<(f32, f32)> for MorphOpenCloseAmount {
    fn from(value: (f32, f32)) -> Self {
        Self::NonUniform(value.0, value.1)
    }
}

pub trait ContainsPoint<M> {
    fn contains_point(&self, point: Vec3) -> bool;
}

pub struct PointQueryMarker;

impl<PQ> ContainsPoint<PointQueryMarker> for PQ
where
    PQ: PointQuery,
{
    fn contains_point(&self, point: Vec3) -> bool {
        self.contains_local_point(point)
    }
}

pub struct UnitMarker;

impl ContainsPoint<UnitMarker> for () {
    fn contains_point(&self, _point: Vec3) -> bool {
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mesh_graph::primitives::IcoSphere;

    /// Closed cube, `n` quads per side, wound outwards.
    fn tessellated_cube(origin: Vec3, size: f32, n: usize) -> (Vec<Vec3>, Vec<usize>) {
        let mut index: hashbrown::HashMap<[usize; 3], usize> = hashbrown::HashMap::new();
        let mut positions = Vec::new();
        let mut indices = Vec::new();
        let step = size / n as f32;

        for axis in 0..3 {
            let (u_axis, v_axis) = ((axis + 1) % 3, (axis + 2) % 3);
            for side in [0, n] {
                let mut outward = Vec3::ZERO;
                outward[axis] = if side == 0 { -1.0 } else { 1.0 };

                for i in 0..n {
                    for j in 0..n {
                        let quad = [(0, 0), (1, 0), (1, 1), (0, 1)].map(|(di, dj)| {
                            let mut cell = [0; 3];
                            cell[axis] = side;
                            cell[u_axis] = i + di;
                            cell[v_axis] = j + dj;
                            *index.entry(cell).or_insert_with(|| {
                                positions.push(origin + Vec3::from(cell.map(|c| c as f32)) * step);
                                positions.len() - 1
                            })
                        });
                        let [a, b, c] = [quad[0], quad[1], quad[2]].map(|i| positions[i]);
                        if (b - a).cross(c - a).dot(outward) > 0.0 {
                            indices.extend([quad[0], quad[1], quad[2], quad[0], quad[2], quad[3]]);
                        } else {
                            indices.extend([quad[0], quad[2], quad[1], quad[0], quad[3], quad[2]]);
                        }
                    }
                }
            }
        }

        (positions, indices)
    }

    /// Two unit cubes `gap` apart along x.
    fn two_cubes(gap: f32, n: usize) -> MeshGraph {
        let (mut positions, mut indices) = tessellated_cube(Vec3::ZERO, 1.0, n);
        let (other_positions, other_indices) =
            tessellated_cube(Vec3::new(1.0 + gap, 0.0, 0.0), 1.0, n);
        let offset = positions.len();
        positions.extend(other_positions);
        indices.extend(other_indices.into_iter().map(|i| i + offset));

        let mut mesh = MeshGraph::indexed_triangles(&positions, &indices);
        mesh.compute_vertex_normals();
        mesh.rebuild_bvh();
        mesh
    }

    /// A closed box `size × size × thickness`, `n` quads per side: [`tessellated_cube`]
    /// with its z extent scaled down.
    fn scaled_box(n: usize, size: f32, thickness: f32) -> MeshGraph {
        let (positions, indices) = tessellated_cube(Vec3::ZERO, size, n);
        let mut mesh = MeshGraph::indexed_triangles(&positions, &indices);
        for (_, position) in mesh.positions.iter_mut() {
            position.z *= thickness / size;
        }
        mesh.compute_vertex_normals();
        mesh.rebuild_bvh();
        mesh
    }

    fn boundary_halfedges(mesh: &MeshGraph) -> usize {
        mesh.halfedges
            .values()
            .filter(|he| he.face.is_none())
            .count()
    }

    #[test]
    fn zip_coincident_sheets_joins_touching_cubes() {
        let n = 4;
        let mut mesh = two_cubes(0.0, n);
        let params = SculptParams::new(0.5);
        let mut tm = TopologyManager::new(&mesh, params);
        let (vertices, faces) = (mesh.vertices.len(), mesh.faces.len());

        // Protect the contact plane, where the zip removes.
        for (v_id, position) in &mesh.positions {
            if position.x == 1.0 {
                tm.protected_vertices.insert(v_id);
                for &he_id in &mesh.outgoing_halfedges[v_id] {
                    tm.protected_halfedges.insert(he_id);
                }
            }
        }

        zip_coincident_sheets(&mut mesh, &mut tm);

        // Both contact sides go; one side's vertices fuse, the other's inner ones die.
        assert_eq!(mesh.faces.len(), faces - 2 * 2 * n * n);
        assert_eq!(
            mesh.vertices.len(),
            vertices - (n + 1) * (n + 1) - (n - 1) * (n - 1)
        );
        assert_eq!(boundary_halfedges(&mesh), 0);
        assert!(
            tm.protected_vertices
                .iter()
                .all(|v| mesh.vertices.contains_key(*v))
        );
        assert!(
            tm.protected_halfedges
                .iter()
                .all(|he| mesh.halfedges.contains_key(*he))
        );
    }

    /// The gap=0.05 weld: closing by half the gap lands both sides on the midplane.
    #[test]
    fn close_joins_sheets_that_meet_on_the_midplane() {
        let mut mesh = two_cubes(0.05, 8);
        // `min_edge_length_squared` 0.0096, as in the weld.
        let params = SculptParams::new(0.2);
        let mut tm = TopologyManager::new(&mesh, params);

        morphological_open_close(&mut mesh, &params, &mut tm, -0.025, ());

        assert_eq!(boundary_halfedges(&mesh), 0);
        assert!(
            tm.protected_vertices
                .iter()
                .all(|v| mesh.vertices.contains_key(*v))
        );
    }

    fn setup_mesh() -> (MeshGraph, SculptParams, TopologyManager) {
        let mut mesh = MeshGraph::from(IcoSphere {
            subdivisions: 1,
            radius: 1.0,
        });
        mesh.compute_vertex_normals();
        mesh.rebuild_bvh();
        let params = SculptParams::new(0.5);
        let tm = TopologyManager::new(&mesh, params);
        (mesh, params, tm)
    }

    #[test]
    fn morphological_open_close_zero_and_non_finite_are_noop() {
        let (mut mesh, params, mut tm) = setup_mesh();
        let verts_before = mesh.vertices.len();
        let positions_before: Vec<_> = mesh.positions.values().copied().collect();

        morphological_open_close(&mut mesh, &params, &mut tm, 0.0, ());
        assert_eq!(mesh.vertices.len(), verts_before);

        morphological_open_close(&mut mesh, &params, &mut tm, f32::NAN, ());
        assert_eq!(mesh.vertices.len(), verts_before);

        morphological_open_close(&mut mesh, &params, &mut tm, f32::INFINITY, ());
        assert_eq!(mesh.vertices.len(), verts_before);

        // Positions unchanged for no-ops (up to floating point — should be exact no move)
        let positions_after: Vec<_> = mesh.positions.values().copied().collect();
        assert_eq!(positions_before, positions_after);
    }

    #[test]
    fn morphological_open_close_does_not_panic_on_small_mesh() {
        let (mut mesh, params, mut tm) = setup_mesh();
        // Small amount — exercises stepping with 1 step
        morphological_open_close(&mut mesh, &params, &mut tm, 0.01, ());
        assert!(!mesh.vertices.is_empty());
        assert!(mesh.vertex_normals.is_some());

        // Larger amount — exercises multi-step path
        morphological_open_close(&mut mesh, &params, &mut tm, -0.5, ());
        assert!(!mesh.vertices.is_empty());
    }

    #[test]
    fn morphological_open_and_close_are_not_noop_on_displacement() {
        // Check that open and close actually displace vertices (normals exist).
        // Use a slightly larger amount to ensure movement > edge thresholds isn't collapsed away entirely.
        let (mut mesh_open, params, mut tm_open) = setup_mesh();
        let pos_before_open: Vec<_> = mesh_open.positions.values().copied().collect();
        morphological_open_close(&mut mesh_open, &params, &mut tm_open, 0.2, ());
        let pos_after_open: Vec<_> = mesh_open.positions.values().copied().collect();
        assert_ne!(pos_before_open, pos_after_open);

        let (mut mesh_close, params2, mut tm_close) = setup_mesh();
        let pos_before_close: Vec<_> = mesh_close.positions.values().copied().collect();
        morphological_open_close(&mut mesh_close, &params2, &mut tm_close, -0.2, ());
        let pos_after_close: Vec<_> = mesh_close.positions.values().copied().collect();
        assert_ne!(pos_before_close, pos_after_close);
    }

    /// Subdivisions per face in the default weld fixtures.
    const CUBE_SUBDIVISIONS: usize = 8;

    /// A unit cube at `x_offset`, each face tessellated into an `n`x`n` quad grid. Returns
    /// `(positions, indices)`.
    ///
    /// Copied from voxel-wasm's weld fixture (`src/sculpt/mod.rs`) so this test
    /// runs on the same realistic mesh as `test_apply_weld_amount_applies_close`
    /// there. The bare 12-triangle cube is a degenerate weld fixture: its edges
    /// are far longer than the `SculptParams` derived from them, so the
    /// morphological close consumes the entire mesh and the surviving vertex
    /// count is not deterministic. Production meshes are always dense relative to
    /// the minimum sculpt edge length, so the fixture is too.
    ///
    /// Faces are emitted independently, so the seams carry duplicate vertices.
    /// That is what the real pipeline sees too - voxel-wasm's
    /// `preprocess_geometry` opens with `merge_vertices_by_distance`, which welds
    /// them; [`two_gapped_cubes`] does the same via [`MeshGraph::triangles`].
    fn tessellated_cube_at_with(x_offset: f32, n: usize) -> (Vec<Vec3>, Vec<u32>) {
        let step = 1.0 / n as f32;

        // (origin, du, dv) per face, ordered so that du x dv points outward.
        let faces: [([f32; 3], [f32; 3], [f32; 3]); 6] = [
            ([0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, -1.0, 0.0]), // -z
            ([0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),  // +z
            ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),  // -y
            ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),  // +y
            ([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]),  // -x
            ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),  // +x
        ];

        let mut positions: Vec<Vec3> = Vec::new();
        let mut indices: Vec<u32> = Vec::new();

        for (origin, du, dv) in faces {
            let base = positions.len() as u32;

            for j in 0..=n {
                for i in 0..=n {
                    let (s, t) = (i as f32 * step, j as f32 * step);
                    positions.push(Vec3::new(
                        x_offset + origin[0] + du[0] * s + dv[0] * t,
                        origin[1] + du[1] * s + dv[1] * t,
                        origin[2] + du[2] * s + dv[2] * t,
                    ));
                }
            }

            let row = (n + 1) as u32;
            for j in 0..n as u32 {
                for i in 0..n as u32 {
                    let a = base + j * row + i;
                    let (b, c, d) = (a + 1, a + row + 1, a + row);
                    indices.extend([a, b, c, a, c, d]);
                }
            }
        }

        (positions, indices)
    }

    /// The standard two-mesh weld fixture: unit cubes at x=0 and x=2, so the weld
    /// has a 1-unit gap to bridge.
    ///
    /// This is the freestyle-sculpt equivalent of voxel-wasm's
    /// `two_gapped_cubes` after `preprocess_weld_meshes`: the two cubes live in
    /// one watertight `MeshGraph`. [`MeshGraph::triangles`] welds the duplicate
    /// seam vertices, the same job `merge_vertices_by_distance` does in the
    /// production pipeline.
    fn two_gapped_cubes() -> MeshGraph {
        // Second cube at x = 1 + gap = 2, the original fixture's offset.
        two_gapped_cubes_with(CUBE_SUBDIVISIONS, 1.0)
    }

    /// Two unit cubes whose facing walls are `gap` apart, each face tessellated
    /// into an `n`x`n` quad grid. `gap == 1.0` reproduces the standard fixture.
    fn two_gapped_cubes_with(n: usize, gap: f32) -> MeshGraph {
        let mut positions = Vec::new();
        let mut indices = Vec::new();

        for x_offset in [0.0, 1.0 + gap] {
            let (cube_positions, cube_indices) = tessellated_cube_at_with(x_offset, n);
            let base = positions.len() as u32;
            positions.extend(cube_positions);
            indices.extend(cube_indices.iter().map(|i| i + base));
        }

        // Every coordinate is an exact multiple of `1/n`, so the duplicate seams
        // are byte-identical and `triangles` merges them reliably.
        let soup: Vec<Vec3> = indices.iter().map(|i| positions[*i as usize]).collect();

        MeshGraph::triangles(&soup).expect("fixture must build a mesh graph")
    }

    /// A structural check stronger than the boundary count: no wire edges, no
    /// parallel edges, and every vertex's star a single fan.
    ///
    /// A manifold vertex has one incident face per neighbour, less one when it is
    /// on the boundary (its faces form a fan that the border cuts open). A star
    /// split into several fans - the shape a bad collapse or cleanup leaves - has
    /// fewer faces than that.
    fn assert_manifold(mesh_graph: &MeshGraph, label: &str) {
        for (he_id, he) in mesh_graph.halfedges.iter() {
            if he.face.is_none() {
                let twin_faced = he
                    .twin
                    .and_then(|t| mesh_graph.halfedges.get(t))
                    .is_some_and(|t| t.face.is_some());
                assert!(twin_faced, "{label}: wire edge at {he_id:?}");
            }
        }

        for (v_id, out_hes) in mesh_graph.outgoing_halfedges.iter() {
            let mut neighbours: Vec<mesh_graph::VertexId> = Vec::new();
            let mut faces: Vec<mesh_graph::FaceId> = Vec::new();
            let mut on_boundary = false;

            for he_id in out_hes {
                let Some(he) = mesh_graph.halfedges.get(*he_id) else {
                    continue;
                };
                assert!(
                    !neighbours.contains(&he.end_vertex),
                    "{label}: parallel edge from {v_id:?} to {:?}",
                    he.end_vertex
                );
                neighbours.push(he.end_vertex);
                if let Some(face_id) = he.face {
                    if !faces.contains(&face_id) {
                        faces.push(face_id);
                    }
                } else {
                    on_boundary = true;
                }
            }

            let expected = neighbours.len() - usize::from(on_boundary);
            assert_eq!(
                faces.len(),
                expected,
                "{label}: vertex {v_id:?} has {} incident faces for {} neighbours \
                 (star is not a single fan)",
                faces.len(),
                neighbours.len()
            );
        }
    }

    /// The weld's whole measured range: every `(n, gap)` of 8..=10 x 0.05..=2.25, welded once
    /// and checked for boundary halfedges and manifoldness. All 36 cells are watertight and
    /// manifold.
    ///
    /// `#[ignore]`d for its runtime (~7 s), not for a failure: run it with `-- --ignored` when
    /// the merge or the closers change. The two focused tests above cover the two cells this
    /// grid used to fail on.
    #[test]
    #[ignore = "slow"]
    fn diag_weld_grid() {
        let previous_hook = std::panic::take_hook();
        std::panic::set_hook(Box::new(|_| {}));

        let mut failures = Vec::new();

        for n in [8usize, 9, 10] {
            for gap in [
                0.05f32, 0.1, 0.15, 0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0, 2.25,
            ] {
                let (mesh_graph, boundary) = weld_and_count(n, gap);
                let manifold = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    assert_manifold(&mesh_graph, "grid")
                }))
                .is_ok();

                println!(
                    "GRID n={n} gap={gap}: faces {} | boundary {boundary} | manifold {manifold}",
                    mesh_graph.faces.len()
                );

                if boundary != 0 || !manifold {
                    failures.push(format!(
                        "n={n} gap={gap}: {boundary} boundary, manifold {manifold}"
                    ));
                }
            }
        }

        std::panic::set_hook(previous_hook);

        assert!(
            failures.is_empty(),
            "{} of 36 cells are not watertight and manifold: {failures:?}",
            failures.len()
        );
    }

    fn boundary_halfedge_count(mesh_graph: &MeshGraph) -> usize {
        mesh_graph
            .halfedges
            .values()
            .filter(|he| he.is_boundary())
            .count()
    }

    /// Boundary halves whose twin is face-less too: an edge with no face on either
    /// side, the one defect no hole filler can repair (`describe_boundary`'s
    /// "wire").
    fn wire_halves(mesh_graph: &MeshGraph) -> usize {
        mesh_graph
            .halfedges
            .values()
            .filter(|he| {
                he.face.is_none()
                    && he
                        .twin
                        .and_then(|twin| mesh_graph.halfedges.get(twin))
                        .is_some_and(|twin| twin.face.is_none())
            })
            .count()
    }

    /// Mirrors voxel-wasm's `apply_weld_amount`: the production weld derives the
    /// sculpt params from the mesh and runs a morphological close with a fresh
    /// `TopologyManager`.
    ///
    /// With the `rerun` feature the colliders (the merge proxies that decide which
    /// sheets fuse) are logged before and after the close at the current
    /// [`mesh_graph::RR`] timeline step.
    fn apply_weld_amount(mesh_graph: &mut MeshGraph, amount: f32) {
        let sculpt_params = SculptParams::from_mesh_graph(mesh_graph, 0.2);
        let mut topology_manager = TopologyManager::new(mesh_graph, sculpt_params);

        #[cfg(feature = "rerun")]
        topology_manager.log_rerun();

        morphological_open_close(
            mesh_graph,
            &sculpt_params,
            &mut topology_manager,
            -amount.abs(),
            (),
        );

        #[cfg(feature = "rerun")]
        topology_manager.log_rerun();
    }

    /// The weld soak on a *second* fixture.
    ///
    /// `weld_flake_loop_until_failure` always welds the same two cubes, so only
    /// the merge order varies. Here the input varies as well - the facing walls
    /// sit `gap` apart and each face carries an `n`x`n` quad grid, with the weld
    /// amount scaled so the close always bridges - so the collapse, subdivide and
    /// merge sequences differ from iteration to iteration.
    ///
    /// The assertion is structural, not a face count: watertight, no wire edges,
    /// no parallel edges, and every vertex star a single fan.
    ///
    /// The gap range is 0.5..=2.25 in the shipping merge order: measured over
    /// n = 8..=10, every cell in it welds watertight and manifold. It used to be
    /// capped at 1.25 because a 1.5 gap (`gap == amount * 2`, the walls exactly
    /// meeting) left a wire edge - that wire is fixed, see
    /// [`weld_gap_1_5_leaves_no_wire`]. The lower bound is where the defect lived:
    /// 0.05 and 0.1 are the small-gap repros ([`weld_gap_0_1_stays_watertight`],
    /// and the collapse cases in mesh-graph). A non-shipping order (e.g.
    /// `WELD_ORDER_SEED=19`) opened (n=8, gap=1.25) via the same flap removal
    /// ([`weld_seed_19_gap_1_25_stays_watertight`]); the order sweep covers those
    /// orders.
    /// This soak runs in the shipping order only, so its range claim is about that
    /// order.
    #[test]
    #[ignore = "slow"]
    fn weld_soak_second_fixture() {
        let iterations: usize = std::env::var("WELD_LOOP_ITERATIONS")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(24);

        for i in 0..iterations {
            // Dense like the standard fixture: a coarse cube is a degenerate weld
            // input, because its edges are far longer than the `SculptParams`
            // derived from them and the close consumes the whole mesh.
            let n = CUBE_SUBDIVISIONS + i % 3; // 8..=10 quads per cube face
            // 0.5 is the smallest gap that still welds cleanly: 0.15..=2.25 are
            // watertight and manifold over this fixture, while 0.05 leaves a hole
            // (and panics at n=9) and 0.1 leaves the merge-phase hole of
            // `weld_gap_0_1_stays_watertight`.
            let gap = 0.5 + (i % 8) as f32 * 0.25; // 0.5..=2.25 between the walls
            // Each wall grows by half the gap, so the two just meet. More would
            // make the sheets interpenetrate, which is not what the close is for.
            let amount = gap / 2.0;

            let mut mesh_graph = two_gapped_cubes_with(n, gap);
            let before_faces = mesh_graph.faces.len();

            apply_weld_amount(&mut mesh_graph, 0.0);
            apply_weld_amount(&mut mesh_graph, amount);

            let label = format!("second fixture iteration {i} (n={n}, gap={gap}, amount={amount})");
            eprintln!(
                "ITER {i} n={n} gap={gap} amount={amount}: faces {before_faces} -> {}",
                mesh_graph.faces.len()
            );
            assert_manifold(&mesh_graph, &label);
            assert_eq!(
                boundary_halfedge_count(&mesh_graph),
                0,
                "{label}: weld left boundary halfedges"
            );
            assert!(
                mesh_graph.faces.len() > before_faces / 2,
                "{label}: weld destroyed the mesh ({before_faces} faces before)"
            );
        }

        eprintln!("{iterations} second-fixture welds all manifold");
    }

    /// The weld soak at the small gaps, where the offset sheets coincide (0.05) or end up
    /// one rounding step apart (0.1), over n = 8..=10.
    ///
    /// With `--features instrumentation` it also reports how many coincident cross-ring
    /// pairs `merge_vertices_one_rings` still had to fuse after the zip: zero means no
    /// contact reaches the merge any more and its fusion block can go.
    #[test]
    #[ignore = "slow"]
    fn weld_soak_small_gaps() {
        let mut failures = Vec::new();

        for gap in [0.05f32, 0.1] {
            for n in 8usize..=10 {
                #[cfg(feature = "instrumentation")]
                let fusions_before = mesh_graph::coincident_fusion_count();

                let (mesh_graph, boundary) = weld_and_count(n, gap);
                let manifold = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    assert_manifold(&mesh_graph, "small-gap soak")
                }))
                .is_ok();

                #[cfg(feature = "instrumentation")]
                let fusions = mesh_graph::coincident_fusion_count() - fusions_before;
                #[cfg(not(feature = "instrumentation"))]
                let fusions = "n/a";

                eprintln!(
                    "SMALL GAP n={n} gap={gap}: faces {} | boundary {boundary} ({}) | \
                     manifold {manifold} | merge fusions {fusions}",
                    mesh_graph.faces.len(),
                    describe_boundary(&mesh_graph)
                );

                if boundary != 0 || !manifold {
                    failures.push(format!(
                        "n={n} gap={gap}: {boundary} boundary, manifold {manifold}"
                    ));
                }
            }
        }

        assert!(failures.is_empty(), "small-gap welds failed: {failures:?}");
    }

    /// The merge orders the soaks cannot reach: a seeded sweep plus the reversed
    /// shipping order.
    ///
    /// `weld_order_seed` and `weld_order_reversed` read their env vars once per
    /// process, so the soaks run the shipping order and a sweep has to force the
    /// order per weld. [`with_weld_order`] is that knob: one guard sets both (they
    /// are applied in one expression: reverse first, then shuffle).
    ///
    /// A non-shipping order has opened gaps the shipping one did not
    /// (`WELD_ORDER_SEED=19` at n=8, gap=1.25 - a collapse-phase defect pinned by
    /// [`weld_seed_19_gap_1_25_stays_watertight`]), and merge order also
    /// decides which rim a coincident fusion meets, which is what the gap-0.05 and
    /// gap-0.1 repros are about. The reversed order is swept as well: it was the
    /// weld hunt's sensitive instrument - it kept finding fresh cases while the
    /// shipping order was clean - and no other test runs it.
    ///
    /// `WELD_SWEEP_SEEDS` sets how many seeded orders to sweep (default 8: the
    /// shipping order plus seeds 1..=7); the reversed order is added on top.
    ///
    /// The default gaps are the repro end of the range, the two contact cells that
    /// used to end in a wire edge ([`weld_gap_0_3_leaves_no_wire`],
    /// [`weld_gap_1_5_leaves_no_wire`]), the order-sensitive cell
    /// [`weld_seed_19_gap_1_25_stays_watertight`] and one mid-range cell: 0.05, 0.1,
    /// 0.3,
    /// 0.75, 1.25, 1.5. `WELD_SWEEP_FULL=1` widens that to the whole measured range,
    /// 0.05..=2.25 in twelve steps. Measured on this Mac (release): default 9 orders
    /// x 6 gaps x 3 n = 162 welds in ~21 s; `WELD_SWEEP_FULL=1` 9 x 12 x 3 = 324
    /// welds in ~67 s. The top of the range is what makes it slow (a gap-2.25 weld
    /// alone takes ~0.8 s against ~0.1 s at the bottom), which is why it stays
    /// behind the switch.
    #[test]
    #[ignore = "slow"]
    fn weld_order_sweep_stays_watertight() {
        use crate::deformation::topology::{WeldOrder, with_weld_order};

        let seeds: u64 = std::env::var("WELD_SWEEP_SEEDS")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(8);
        let full = std::env::var("WELD_SWEEP_FULL").is_ok_and(|value| value != "0");

        const DEFAULT_GAPS: [f32; 6] = [0.05, 0.1, 0.3, 0.75, 1.25, 1.5];
        const FULL_GAPS: [f32; 12] = [
            0.05f32, 0.1, 0.15, 0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0, 2.25,
        ];
        let gaps: &[f32] = if full { &FULL_GAPS } else { &DEFAULT_GAPS };

        // Seed 0 is the shipping order, 1..shuffle it; the reversed order is swept
        // after all of them because nothing else reaches it.
        let orders: Vec<WeldOrder> = (0..seeds)
            .map(|seed| WeldOrder {
                seed: (seed > 0).then_some(seed),
                ..WeldOrder::SHIPPING
            })
            .chain([WeldOrder::REVERSED])
            .collect();

        let previous_hook = std::panic::take_hook();
        std::panic::set_hook(Box::new(|_| {}));

        let mut failures = Vec::new();
        for order in orders {
            let order_label = order_label(order);
            for gap in gaps {
                for n in 8usize..=10 {
                    let (mesh_graph, boundary) = with_weld_order(order, || weld_and_count(n, *gap));
                    let manifold = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                        assert_manifold(&mesh_graph, "order sweep")
                    }))
                    .is_ok();

                    eprintln!(
                        "ORDER {order_label} n={n} gap={gap}: {} faces | boundary {boundary} ({}) | \
                         manifold {manifold}",
                        mesh_graph.faces.len(),
                        describe_boundary(&mesh_graph)
                    );

                    if boundary != 0 || !manifold {
                        failures.push(format!(
                            "{order_label} n={n} gap={gap}: {boundary} boundary, manifold {manifold}"
                        ));
                    }
                }
            }
        }

        std::panic::set_hook(previous_hook);
        assert!(failures.is_empty(), "order sweep failed: {failures:?}");
    }

    /// How one swept merge order reads in the sweep's output.
    fn order_label(order: crate::deformation::topology::WeldOrder) -> String {
        match (order.reversed, order.seed) {
            (false, None) => "shipping".to_owned(),
            (false, Some(seed)) => format!("seed {seed}"),
            (true, None) => "reversed".to_owned(),
            (true, Some(seed)) => format!("reversed+seed {seed}"),
        }
    }

    /// How the boundary of a welded mesh breaks down: the halves whose twin carries a
    /// face (a hole rim) versus wire halves (both sides face-less) versus orphaned ones.
    fn describe_boundary(mesh_graph: &MeshGraph) -> String {
        let (mut hole_rim, mut wire, mut twinless) = (0, 0, 0);

        for (_, he) in mesh_graph.halfedges.iter() {
            if he.face.is_some() {
                continue;
            }
            match he.twin.and_then(|t| mesh_graph.halfedges.get(t)) {
                None => twinless += 1,
                Some(twin) if twin.face.is_none() => wire += 1,
                Some(_) => hole_rim += 1,
            }
        }

        format!("{hole_rim} hole-rim + {wire} wire + {twinless} twinless")
    }

    /// Welds the second fixture at `(n, gap)` and reports the boundary halfedges left.
    fn weld_and_count(n: usize, gap: f32) -> (MeshGraph, usize) {
        let mut mesh_graph = two_gapped_cubes_with(n, gap);
        apply_weld_amount(&mut mesh_graph, 0.0);
        apply_weld_amount(&mut mesh_graph, gap / 2.0);
        let boundary = boundary_halfedge_count(&mesh_graph);
        (mesh_graph, boundary)
    }

    /// The tiny-gap weld (gap = 0.05) used to leave 8 boundary halfedges at n=8 and 51 at n=10.
    ///
    /// The hole was the coincident fusion's, not the band's: two ring vertices of the two
    /// cubes share a position, the fuse removes their faces, and the four halfedges that
    /// leaves are what every later hole extended. The merge's closer compares the boundary
    /// against a snapshot taken at op entry - *before* that fusion - so it sees those four
    /// as its own and closes them. A snapshot taken after the fusion (any later point) makes
    /// this test fail again; that is what it guards.
    #[test]
    fn weld_tiny_gap_stays_watertight() {
        for n in [8usize, 10] {
            let (mesh_graph, boundary) = weld_and_count(n, 0.05);
            let label = format!("tiny-gap weld (n={n}, gap=0.05)");

            assert_manifold(&mesh_graph, &label);
            assert_eq!(
                boundary,
                0,
                "{label}: the weld left {boundary} boundary halfedges ({})",
                describe_boundary(&mesh_graph)
            );
        }
    }

    /// The same tiny-gap weld at n=9: 18 boundary halfedges before the snapshot fix, and an
    /// outright abort - `invalid SlotMap key used` - before the fast path learned to look its
    /// shared edge up instead of indexing it (the coincident fusion can consume it).
    ///
    /// The n=9 cell is where the two shared ring vertices make the fast path fire, so it is
    /// the cell that exercises both of those fixes at once.
    #[test]
    fn weld_tiny_gap_at_n9_stays_watertight() {
        let (mesh_graph, boundary) = weld_and_count(9, 0.05);
        let label = "tiny-gap weld (n=9, gap=0.05)";

        assert_manifold(&mesh_graph, label);
        assert_eq!(
            boundary,
            0,
            "{label}: the weld left {boundary} boundary halfedges ({})",
            describe_boundary(&mesh_graph)
        );
    }

    /// The gap=0.1 weld used to end with a triangle hole: three boundary halfedges whose twins
    /// all carry faces - the shape the merge's `close_triangular_holes` repairs, so the loop
    /// shape was never the problem.
    ///
    /// It was one face short of closed for a different reason: the closer walked the boundary
    /// it had opened from a set snapshotted *before* it added anything, so after its own fan
    /// cut a triangle off a six-halfedge rim, the loop that was left consisted of the fan's
    /// diagonal - an edge that was not in that set - and the walk could not follow it. The
    /// closer now recomputes the opened boundary every pass.
    ///
    /// Green since that landed (981 faces with 3 boundary halves -> 1012 with none), and clean
    /// at n=8 and n=10 too. Down to those 3 boundary halves from 17 along the way, and that
    /// part was the *collapse* phase (`collapse_until_edges_above_min_length`, see the
    /// `weld_collapse_cases` module in mesh-graph). With `WELD_CAPTURE=1` the *merge* capture
    /// was what fired afterwards: a merge opened six boundary halfedges and no later merge's
    /// region covered the triangle left behind. This was `diag_contact_gap_leaves_a_hole`,
    /// kept as a print while that was live; the cell now closes, so it is this assertion.
    #[test]
    fn weld_gap_0_1_stays_watertight() {
        let (mesh_graph, boundary) = weld_and_count(9, 0.1);
        let label = "small-gap weld (n=9, gap=0.1)";

        assert_eq!(wire_halves(&mesh_graph), 0, "{label}: wire halves left");
        assert_eq!(
            boundary,
            0,
            "{label}: the weld left {boundary} boundary halfedges ({})",
            describe_boundary(&mesh_graph)
        );
        assert_manifold(&mesh_graph, label);
    }

    /// The small-gap contact case that used to end in a **wire** edge (0 boundary
    /// halfedges and 0 wire halves now).
    ///
    /// This was `diag_contact_gap_leaves_wire`, kept as a print while the wire was
    /// live. The wire was the cleanup's, not the merge's: between two merges the
    /// collapse of a short edge and a neighbouring `remove_face` both took a face
    /// off the same edge's two halves, so both halves survived face-less - an edge
    /// no hole filler can repair, which is why the second fixture checked it
    /// separately from the boundary count.
    #[test]
    fn weld_gap_0_3_leaves_no_wire() {
        let (n, gap) = (10, 0.3);
        let (mesh_graph, boundary) = weld_and_count(n, gap);
        let label = format!("contact weld (n={n}, gap={gap})");

        assert_eq!(wire_halves(&mesh_graph), 0, "{label}: wire halves left");
        assert_eq!(
            boundary,
            0,
            "{label}: the weld left {boundary} boundary halfedges ({})",
            describe_boundary(&mesh_graph)
        );
        assert_manifold(&mesh_graph, &label);
    }

    /// The same contact case at the far end of the gap range (0 boundary
    /// halfedges, 0 wire halves now).
    ///
    /// This was `diag_contact_gap_leaves_wire_at_large_gap`, found by
    /// [`weld_soak_second_fixture`]'s parameter sweep (iteration 14: n=10, gap=1.5,
    /// amount=0.75) and the same wire as [`weld_gap_0_3_leaves_no_wire`]. With
    /// `MESH_GRAPH_HOLE_CHECK=1` it was attributed to the cleanup's
    /// `collapse_until_edges_above_min_length`, where a twin-side face removal and
    /// a neighbouring `remove_face` both took a face off the same edge's two
    /// halves; it was also what capped the soak's gap range at 1.25 until the
    /// closer fixed it.
    #[test]
    fn weld_gap_1_5_leaves_no_wire() {
        let (n, gap) = (10, 1.5);
        let (mesh_graph, boundary) = weld_and_count(n, gap);
        let label = format!("large-gap contact weld (n={n}, gap={gap})");

        assert_eq!(wire_halves(&mesh_graph), 0, "{label}: wire halves left");
        assert_eq!(
            boundary,
            0,
            "{label}: the weld left {boundary} boundary halfedges ({})",
            describe_boundary(&mesh_graph)
        );
        assert_manifold(&mesh_graph, &label);
    }

    /// How `after` is structurally worse than `before`, in the vocabulary of the
    /// weld defects: wire halves, non-manifold edges, pinched vertices, and a closed
    /// mesh that opened. Empty when the phase kept or improved the state.
    ///
    /// Boundary halves are only compared when `before` is closed: subdividing a
    /// boundary edge of a mesh that is already open splits one boundary half into
    /// two, which is legitimate.
    fn regressions(
        before: &crate::deformation::cleanup_probe::Sample,
        after: &crate::deformation::cleanup_probe::Sample,
    ) -> Vec<String> {
        let mut worse = Vec::new();

        if after.wire_halves > before.wire_halves {
            worse.push(format!(
                "wire halves {} -> {}",
                before.wire_halves, after.wire_halves
            ));
        }
        if after.non_manifold_edges > before.non_manifold_edges {
            worse.push(format!(
                "non-manifold edges {} -> {}",
                before.non_manifold_edges, after.non_manifold_edges
            ));
        }
        if after.pinched_vertices > before.pinched_vertices {
            worse.push(format!(
                "pinched vertices {} -> {}",
                before.pinched_vertices, after.pinched_vertices
            ));
        }
        if before.boundary_halves == 0 && after.boundary_halves > 0 {
            worse.push(format!(
                "closed mesh -> {} boundary halfedges",
                after.boundary_halves
            ));
        }

        worse
    }

    /// The cleanup phases *between* the merges must not open the mesh - asserted
    /// on the phases, not on the welded result.
    ///
    /// A weld's `cleanup_mesh` alternates one collapse/subdivide pair with one
    /// merge (`update_collisions_and_merge` merges a single pair per call) until
    /// no merge is left. The welded result therefore cannot attribute a defect:
    /// mesh-graph's merge probe sees the merge op only - the `end_wire` doc in
    /// `mesh-graph/src/ops/merge_one_ring/rim_probe.rs` names exactly that gap -
    /// and a wire a *later* merge closes again never reaches the final mesh at
    /// all. So this test samples every phase boundary of the weld (the test-only
    /// `cleanup_probe` in `src/deformation/cleanup_probe.rs`) and asserts per
    /// phase that the mesh did not get worse (see [`regressions`]): no wire half,
    /// no non-manifold edge, no pinched vertex, and a closed mesh stays closed.
    ///
    /// The cells are the four the weld's defects came from: (n=10, gap=1.5) and
    /// (n=10, gap=0.3) used to end in a wire edge
    /// ([`weld_gap_1_5_leaves_no_wire`], [`weld_gap_0_3_leaves_no_wire`]), (n=9,
    /// gap=0.1) in a triangle hole ([`weld_gap_0_1_stays_watertight`]), and (n=8,
    /// gap=0.05) in the coincident fusion's hole. Each cell runs in the shipping and
    /// in the reversed merge order: the cleanup's face removals are what the weld
    /// hunt's reversed order made fail.
    #[test]
    fn weld_cleanup_between_merges_opens_nothing() {
        use crate::deformation::cleanup_probe::{Phase, with_recording};
        use crate::deformation::topology::{WeldOrder, with_weld_order};

        for order in [WeldOrder::SHIPPING, WeldOrder::REVERSED] {
            let order_label = order_label(order);
            for (n, gap) in [(8usize, 0.05f32), (9, 0.1), (10, 0.3), (10, 1.5)] {
                let label = format!("{order_label} phase weld (n={n}, gap={gap})");
                let ((mesh_graph, boundary), samples) =
                    with_recording(|| with_weld_order(order, || weld_and_count(n, gap)));

                let (mut cleanup_phases, mut merge_phases) = (0usize, 0usize);

                for pair in samples.windows(2) {
                    let (before, after) = (pair[0], pair[1]);
                    let phase = match (before.phase, after.phase) {
                        (Phase::Entry, Phase::Cleanup) => "cleanup",
                        (Phase::Cleanup, Phase::Merge) => "merge",
                        // Nothing touches the topology between a merge and the next
                        // iteration's entry. The caller's vertex movement and sheet zip
                        // sit between one `cleanup_mesh` call and the next, and are not
                        // this test's subject.
                        _ => continue,
                    };
                    if after.phase == Phase::Merge {
                        merge_phases += 1;
                    } else {
                        cleanup_phases += 1;
                    }

                    let worse = regressions(&before, &after);
                    assert!(
                        worse.is_empty(),
                        "{label}: the {phase} phase made the mesh worse ({} faces -> {}): {worse:?}",
                        before.faces,
                        after.faces,
                    );
                }

                eprintln!(
                    "PHASES {order_label} n={n} gap={gap}: {cleanup_phases} cleanup + \
                     {merge_phases} merge phases, end {} faces, boundary {boundary} ({})",
                    mesh_graph.faces.len(),
                    describe_boundary(&mesh_graph)
                );

                // Without samples every assertion above is vacuous: the weld has to
                // reach the cleanup loop, and the loop has to merge for there to be a
                // between-merge cleanup at all.
                assert!(
                    cleanup_phases > 0 && merge_phases > 0,
                    "{label}: the probe recorded {cleanup_phases} cleanup and {merge_phases} \
                     merge phases; there is nothing to assert on"
                );

                assert_eq!(
                    boundary,
                    0,
                    "{label}: the weld left {boundary} boundary halfedges ({})",
                    describe_boundary(&mesh_graph)
                );
                assert_manifold(&mesh_graph, &label);
            }
        }
    }

    /// The same contact case, opened by a *merge order* rather than by the gap size.
    ///
    /// (n=8, gap=1.25, amount=0.625) is inside the second-fixture soak's clean
    /// range and stays watertight in the shipping order; under
    /// `WELD_ORDER_SEED=19` the weld used to leave 11 boundary halfedges. The
    /// `MESH_GRAPH_HOLE_CHECK=1` probe attributed the hole to
    /// `collapse_until_edges_above_min_length` changing the boundary edge set of
    /// a *closed* region (3 added), with three `flap removal` re-pairing events
    /// in the op trace directly before - the same flap-removal family as
    /// [`weld_gap_1_5_leaves_no_wire`], reached via the merge order instead
    /// of the gap size.
    ///
    /// It closes now (0 boundary). [`weld_order_sweep_stays_watertight`] covers this
    /// gap under every order it sweeps; this pins the seed that found it, which the
    /// sweep's default order range does not reach.
    #[test]
    fn weld_seed_19_gap_1_25_stays_watertight() {
        use crate::deformation::topology::{WeldOrder, with_weld_order};

        let (mesh_graph, boundary) = with_weld_order(
            WeldOrder {
                seed: Some(19),
                reversed: false,
            },
            || weld_and_count(8, 1.25),
        );
        let label = "order-sensitive contact weld (n=8, gap=1.25, seed 19)";

        assert_eq!(wire_halves(&mesh_graph), 0, "{label}: wire halves left");
        assert_eq!(
            boundary,
            0,
            "{label}: the weld left {boundary} boundary halfedges ({})",
            describe_boundary(&mesh_graph)
        );
        assert_manifold(&mesh_graph, label);
    }

    /// The weld, repeated, under the strictest watertightness assertion we have -
    /// do not "fix" a failure by relaxing it.
    ///
    /// Copied over to freestyle-sculpt from voxel-wasm's weld test
    /// (`src/sculpt/mod.rs`), where on roughly 1 run in 12 the weld leaves 4
    /// boundary halfedges, i.e. a small hole in the output. That is a genuine
    /// defect in the morphological close, not a flaw in this test:
    /// `morphological_open_close` is nondeterministic by design, and a fraction
    /// of its outcomes fail to seal the bridged gap.
    ///
    /// The assertion only became meaningful once the fixture was densely
    /// tessellated. With the original 12-triangle cubes the close consumed the
    /// whole mesh (down to ~1 vertex), so "watertight" held vacuously and the
    /// defect was invisible.
    ///
    /// The strict assertion is deliberate: it keeps the defect visible until the
    /// close is fixed here in freestyle-sculpt.
    ///
    /// With the `rerun` feature the whole weld is recorded on a `weld_step`
    /// timeline (0: fixture, 1: after the zero-amount no-op, 2: the close's own
    /// per-phase logs, 3: final mesh) so a failing run can be inspected in the
    /// viewer. `MeshGraph::log_rerun` draws boundary halfedges offset from the
    /// mesh, so the weld hole shows up as an open rim around the gap.
    /// The weld, repeated. `test_apply_weld_amount_applies_close` runs it once,
    /// which is not enough: the close's outcome still varies between runs (the
    /// surviving face count moves by tens), so a single run passes right over a
    /// defect that the next one hits.
    ///
    /// CLEAN in the shipping order since the collapse-phase hole closer landed:
    /// 2000 iterations all weld watertight at 1480 faces, and 200 in the
    /// reversed order at 1430 faces. Do not "fix" a future failure by relaxing
    /// the assertion or lowering the iteration count; the merge sequence that
    /// opens the region is what has to be found. `WELD_LOOP_ITERATIONS` raises
    /// the count when hunting for it.
    ///
    /// Reports the first failing iteration with the face counts leading up to
    /// it, so a run points at a concrete case rather than "it flakes".
    #[test]
    #[ignore = "slow"]
    fn weld_flake_loop_until_failure() {
        let iterations: usize = std::env::var("WELD_LOOP_ITERATIONS")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(200);

        let mut face_counts = Vec::with_capacity(iterations);

        for iteration in 0..iterations {
            let mut mesh_graph = two_gapped_cubes();

            apply_weld_amount(&mut mesh_graph, 0.0);
            apply_weld_amount(&mut mesh_graph, 0.5);

            let faces = mesh_graph.faces.len();
            let boundary = boundary_halfedge_count(&mesh_graph);
            face_counts.push(faces);

            if boundary != 0 {
                // What kind of opening is it? A hole is a closed loop of
                // boundary halfedges, each paired with a face-carrying twin.
                let mut twinless = 0;
                let mut both_sides_open = 0;
                let mut normal = 0;
                for (_, he) in mesh_graph.halfedges.iter() {
                    if !he.is_boundary() {
                        continue;
                    }
                    match he.twin.and_then(|t| mesh_graph.halfedges.get(t)) {
                        None => twinless += 1,
                        Some(t) if t.face.is_none() => both_sides_open += 1,
                        Some(_) => normal += 1,
                    }
                }
                eprintln!(
                    "weld opened: {boundary} boundary halfedges = {normal} hole-rim \
                     + {both_sides_open} wire (both sides faceless) + {twinless} twinless"
                );
            }
            assert_eq!(
                boundary, 0,
                "weld left {boundary} boundary halfedges on iteration {iteration} \
                 ({faces} faces); face counts so far: {face_counts:?}"
            );
        }

        let min = face_counts.iter().copied().min().unwrap();
        let max = face_counts.iter().copied().max().unwrap();
        eprintln!("{iterations} welds all watertight; faces {min}..={max}");
    }

    #[test]
    fn test_apply_weld_amount_applies_close() {
        let mut mesh_graph = two_gapped_cubes();
        let initial_face_count = mesh_graph.faces.len();
        eprintln!(
            "fixture: {} verts {initial_face_count} faces {} boundary",
            mesh_graph.vertices.len(),
            boundary_halfedge_count(&mesh_graph)
        );

        #[cfg(feature = "rerun")]
        {
            mesh_graph::RR.set_time_sequence("weld_step", 0);
            mesh_graph.log_rerun();
        }

        // Apply zero amount - should not change topology
        apply_weld_amount(&mut mesh_graph, 0.0);
        assert_eq!(
            mesh_graph.faces.len(),
            initial_face_count,
            "zero amount must not change face count"
        );

        #[cfg(feature = "rerun")]
        {
            mesh_graph::RR.set_time_sequence("weld_step", 1);
            mesh_graph.log_rerun();
        }

        // Apply non-zero amount - should fuse the gap. Subsequent `log_rerun`
        // calls (this test's collider logs and the close's own per-phase logs)
        // land on step 2.
        #[cfg(feature = "rerun")]
        mesh_graph::RR.set_time_sequence("weld_step", 2);

        apply_weld_amount(&mut mesh_graph, 0.5);
        eprintln!(
            "weld: faces {initial_face_count} -> {} boundary {}",
            mesh_graph.faces.len(),
            boundary_halfedge_count(&mesh_graph)
        );
        // After welding, the two cubes should be fused into one component
        assert!(
            mesh_graph.faces.len() != initial_face_count,
            "non-zero amount must change topology"
        );
        // A watertightness check alone passes vacuously on an empty mesh, so pin
        // the surviving face count first: the weld removes the two touching
        // walls and stitches the rim, it does not eat the model.
        assert!(
            mesh_graph.faces.len() > initial_face_count / 2,
            "weld destroyed the mesh: {} faces left of {initial_face_count}",
            mesh_graph.faces.len()
        );
        assert_eq!(
            boundary_halfedge_count(&mesh_graph),
            0,
            "must remain watertight after welding"
        );

        #[cfg(feature = "rerun")]
        {
            // The close's internal logs all share step 2 and overwrite each
            // other, so log the final mesh once more and flush while the
            // process is still alive.
            mesh_graph::RR.set_time_sequence("weld_step", 3);
            mesh_graph.log_rerun();
            mesh_graph::RR.flush_blocking().unwrap();
        }
    }

    /// The merge distance is a property of the mesh, not of the solid: eroding moves every
    /// surface inward, so the two sides of a body approach each other, and once they come
    /// within `2 * max_thickness_half` they are welded and the following cleanup collapses
    /// them. A coarse mesh therefore deletes a body that still has material left after the
    /// erode amount, while the same body at a finer resolution survives.
    ///
    /// Both outcomes are pinned here on purpose. The first is a known limitation, documented
    /// on [`morphological_open_close`]; if it ever changes, this test and that paragraph have
    /// to change together.
    #[test]
    fn eroding_a_thin_box_follows_the_mesh_not_the_solid() {
        // Walls 1.0 apart, erode 0.25: the erosion alone leaves 0.5 of material.
        let mut mesh = scaled_box(8, 2.0, 1.0);
        let params = SculptParams::from_mesh_graph(&mesh, 0.0);
        let merge_distance = 2.0 * params.max_thickness_half;
        let mut tm = TopologyManager::new(&mesh, params);
        morphological_open_close(&mut mesh, &params, &mut tm, 0.25, ());
        assert!(
            mesh.vertices.is_empty(),
            "a coarse mesh (merge distance {merge_distance:.3}) is expected to weld and \
             collapse the 1.0 thick box; {} vertices left",
            mesh.vertices.len()
        );

        let mut mesh = scaled_box(16, 2.0, 1.0);
        let params = SculptParams::from_mesh_graph(&mesh, 0.0);
        let merge_distance = 2.0 * params.max_thickness_half;
        let mut tm = TopologyManager::new(&mesh, params);
        morphological_open_close(&mut mesh, &params, &mut tm, 0.25, ());
        assert!(
            !mesh.vertices.is_empty(),
            "the finer mesh (merge distance {merge_distance:.3}) keeps the same box"
        );
        assert_eq!(boundary_halfedges(&mesh), 0, "the open left a hole");
    }
}
