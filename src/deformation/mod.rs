/// Test-only sampling of the phases inside [`cleanup_mesh`]; see its module docs.
#[cfg(test)]
pub(crate) mod cleanup_probe;
mod fields;
/// Debug-only operation journal (`instrumentation` feature); crate-internal, not
/// part of the public API.
#[cfg(feature = "instrumentation")]
pub(crate) mod journal;
mod topology;
mod traits;

pub use fields::*;
use mesh_graph::MeshGraph;
pub use topology::*;
pub use traits::*;

use crate::SculptParams;
use crate::hash::HashSet;
use glam::Vec3;
use mesh_graph::EdgeLengthCleanup;

/// Upper bound on cleanup iterations to guarantee termination even if collapse, subdivision
/// and collision merging keep producing new work for each other.
const MAX_CLEANUP_ITERATIONS: usize = 1000;

/// The offset of moving `amount` along `normal`; zero if the normal is non-finite.
/// A NaN offset would write a NaN position, which no cleanup can repair.
#[inline]
pub(crate) fn normal_offset(normal: Vec3, amount: f32) -> Vec3 {
    if normal.is_finite() {
        normal * amount
    } else {
        Vec3::ZERO
    }
}

/// Computes the normals of those `vertex_ids` that have none, if the mesh has normals.
///
/// mesh-graph's ops add vertices without normals (except subdivision, which
/// interpolates them), while subdivision stalls on an edge whose endpoint has none.
/// The crate calls this with the vertices an op reports as added, so a complete
/// normals map stays complete; each id is a lookup unless its normal is missing.
pub(crate) fn fill_missing_normals(
    mesh_graph: &mut MeshGraph,
    vertex_ids: impl IntoIterator<Item = mesh_graph::VertexId>,
) {
    let Some(normals) = mesh_graph.vertex_normals.as_ref() else {
        return;
    };
    let missing: Vec<_> = vertex_ids
        .into_iter()
        .filter(|&v_id| !normals.contains_key(v_id) && mesh_graph.vertices.contains_key(v_id))
        .collect();
    for v_id in missing {
        mesh_graph.compute_vertex_normal(v_id);
    }
}

/// Whether every vertex with a face has a vertex normal (`false` without normals).
///
/// Linear in the mesh size; meant for `debug_assert!`s of the "normals are complete"
/// precondition.
pub(crate) fn normals_cover_mesh(mesh_graph: &MeshGraph) -> bool {
    let Some(normals) = mesh_graph.vertex_normals.as_ref() else {
        return false;
    };
    mesh_graph
        .vertices
        .iter()
        .all(|(v_id, v)| normals.contains_key(v_id) || v.faces(mesh_graph).next().is_none())
}

/// Brings the mesh back inside the edge-length band, merging colliding sheets on the
/// way when `allow_topology_change` is set.
///
/// Returns whether the mesh ended up in band. A [`EdgeLengthCleanup::Stalled`] result
/// means edges remain out of band and further passes will not fix it on their own, so
/// a caller that loops on geometric change (rather than on mesh quality) can stop
/// instead of spinning.
///
/// Each iteration is one collapse/subdivide pair followed by (with
/// `allow_topology_change`) one merge, so a defect can come from either half. In
/// tests, `cleanup_probe` samples the state at those three points, which is the
/// only way to tell the two apart from outside this function.
///
/// `change` is what the caller deformed since the mesh was last in band, and whether that
/// patch is local; see [`Change`]. A local change seeds the passes there instead of measuring
/// every edge of the mesh, and any change the caller knows about lets the collider sync visit
/// only those vertices instead of all of them.
///
/// Only the *first* iteration uses the seeded pass. A merge welds anywhere, and it runs
/// after the collapse in the same iteration, so the iteration that follows one has to look
/// at the whole mesh again rather than guess the region that merge touched. That keeps the
/// common case - one iteration, nothing to merge - local, and leaves the merge path as it
/// was.
///
/// Scoping the collapse this way is new and pays because the passes no longer walk the mesh
/// for their own bookkeeping: the boundary a collapse opens is recorded where it forms and
/// the vertex seeds are repaired where they change (mesh-graph 0e186f6, 8ddd600), which was
/// the reason `collapse_selected_*` lost when it was measured before. Seeding from what the
/// stroke moved, a brush-region pass costs 0.009 ms per pass against 0.186 ms whole at
/// 55,680 halfedges, with the same faces removed.
///
/// The subdivide half is seeded the same way and on the same iteration, with the deformation's
/// vertices *plus* what the collapse reported moving: a collapse to a midpoint lengthens some of
/// the survivor's edges, so seeding it with only the deformation's vertices would leave edges
/// the collapse pushed past `max_length` unsplit (measured on the recorded replays: 6 such edges
/// over 224 strokes, 0 once the collapse's report is added). It needs less growth than the
/// collapse - a split moves no existing vertex, so only the halves a split creates can still be
/// too long, which the scoped inner already re-queues. 0.213 ms per whole-mesh pass against
/// 0.037 ms seeded on a 55,680-halfedge grid, for a stroke that stretches one vertex, with the
/// same 18 halfedges added by both.
///
/// What the caller changed since the mesh was last in band, and how far it reaches.
///
/// The two questions are separate: the collider sync only has to visit the vertices that
/// changed, which is true for any caller that knows them, while seeding the passes is only a
/// win when the change is a local patch - a band dragged across the mesh (a punch) would be
/// seeded with a large set and the whole-mesh pass after a merge would redo the work.
#[derive(Debug, Clone, Copy)]
pub enum Change<'a> {
    /// Nothing known - the caller moved everything, or the change happened elsewhere. Both
    /// passes and the collider sync run whole-mesh.
    Unknown,
    /// A local patch: seed both passes there, and sync only the colliders that moved.
    Local(&'a [mesh_graph::VertexId]),
    /// A change that reaches across the mesh: the passes stay whole-mesh, but the collider
    /// sync still only visits what changed.
    Wide(&'a [mesh_graph::VertexId]),
}

impl<'a> Change<'a> {
    /// The vertices the caller changed, if it knows them: what the collider sync visits.
    fn changed(self) -> Option<&'a [mesh_graph::VertexId]> {
        match self {
            Self::Unknown => None,
            Self::Local(vertices) | Self::Wide(vertices) => Some(vertices),
        }
    }

    /// The vertices the passes may be seeded with, or `None` for a whole-mesh pass.
    fn seed(self) -> Option<&'a [mesh_graph::VertexId]> {
        match self {
            Self::Local(vertices) => Some(vertices),
            Self::Unknown | Self::Wide(_) => None,
        }
    }
}

/// The collision step around the merge stays whole-mesh;
/// [`TopologyManager::sync_mesh_graph`] keeps it incremental.
pub fn cleanup_mesh(
    mesh_graph: &mut MeshGraph,
    params: &SculptParams,
    topology_manager: &mut TopologyManager,
    allow_topology_change: bool,
    change: Change<'_>,
) -> EdgeLengthCleanup {
    let outcome = cleanup_mesh_inner(
        mesh_graph,
        params,
        topology_manager,
        allow_topology_change,
        change,
    );

    // This call's answer is also the next caller's answer to "is a whole-mesh pass
    // pointless?" (`TopologyManager::edges_in_band`), so record it once here instead of at
    // every return below.
    topology_manager.note_edge_band(outcome.converged());

    outcome
}

fn cleanup_mesh_inner(
    mesh_graph: &mut MeshGraph,
    params: &SculptParams,
    topology_manager: &mut TopologyManager,
    allow_topology_change: bool,
    change: Change<'_>,
) -> EdgeLengthCleanup {
    let mut protected_vertices_count = topology_manager.protected_vertices.len();

    // The vertices whose colliders this cleanup has to revisit, accumulated across iterations:
    // the caller's change, then each merge's pair and added vertices.
    let mut dirty: HashSet<mesh_graph::VertexId> = HashSet::default();
    dirty.extend(change.changed().unwrap_or_default().iter().copied());

    for iteration in 0..MAX_CLEANUP_ITERATIONS {
        #[cfg(feature = "rerun")]
        mesh_graph.log_rerun();

        #[cfg(test)]
        cleanup_probe::record(cleanup_probe::Phase::Entry, mesh_graph);

        // Seeded from what the caller moved, on the first iteration only; see the doc
        // comment above for why the merge iterations stay whole-mesh.
        #[cfg(feature = "instrumentation")]
        {
            journal::record_step(
                journal::JournalOp::Collapse {
                    min_len_sqr: params.min_edge_length_squared,
                },
                &topology_manager.protected_vertices,
                &topology_manager.protected_halfedges,
            );
        }
        // Seeded from what the caller moved. What the collapse itself moves goes into the same
        // set, because collapsing to a midpoint lengthens some of the survivor's edges: the
        // subdivision below has to be seeded where the collapse worked too, or an edge it
        // pushed past `max_length` is never split.
        let mut cleaned: Vec<mesh_graph::VertexId> = Vec::new();
        // Every vertex the collapse moved or created, whichever variant ran: the sync has to
        // revisit exactly those colliders.
        let mut collapse_touched: HashSet<mesh_graph::VertexId> = HashSet::default();
        let collapse_outcome = match change.seed() {
            Some(seeded) if iteration == 0 && !seeded.is_empty() => {
                let mut collapse_moved: HashSet<mesh_graph::VertexId> = HashSet::default();
                let outcome = topology::collapse_around_with_weld_capture(
                    mesh_graph,
                    seeded,
                    params.min_edge_length_squared,
                    &mut topology_manager.protected_vertices,
                    &mut collapse_moved,
                );
                cleaned.extend(seeded.iter().copied());
                collapse_touched.extend(collapse_moved);
                outcome
            }
            _ => {
                let mut whole_mesh_moved: HashSet<mesh_graph::VertexId> = HashSet::default();
                let outcome = topology::collapse_until_edges_above_min_length_with_weld_capture(
                    mesh_graph,
                    params.min_edge_length_squared,
                    &mut topology_manager.protected_vertices,
                    Some(&mut whole_mesh_moved),
                );
                // A whole-mesh pass reports too: its survivors moved and its cleanups split
                // vertices, so the sync has to revisit exactly those, not the mesh.
                collapse_touched.extend(whole_mesh_moved);
                outcome
            }
        };

        #[cfg(feature = "instrumentation")]
        {
            journal::record_step(
                journal::JournalOp::Subdivide {
                    max_len_sqr: params.max_edge_length_squared,
                },
                &topology_manager.protected_vertices,
                &topology_manager.protected_halfedges,
            );
        }
        let mut created_vertices: HashSet<mesh_graph::VertexId> = HashSet::default();
        let subdivide_outcome = if cleaned.is_empty() {
            mesh_graph.subdivide_until_edges_below_max_length(
                params.max_edge_length_squared,
                &mut topology_manager.protected_halfedges,
                &mut created_vertices,
            )
        } else {
            mesh_graph.subdivide_until_edges_below_max_length_around(
                cleaned.iter().copied(),
                params.max_edge_length_squared,
                &mut topology_manager.protected_halfedges,
                &mut created_vertices,
            )
        };
        // The created vertices stay out of later merges, as when they went into that set
        // directly; they are also this iteration's answer to "which colliders are new".
        topology_manager
            .protected_vertices
            .extend(created_vertices.iter().copied());
        topology_manager
            .protected_vertices
            .retain(|v_id| mesh_graph.vertices.contains_key(*v_id));

        #[cfg(test)]
        cleanup_probe::record(cleanup_probe::Phase::Cleanup, mesh_graph);

        if allow_topology_change {
            // Which colliders this iteration can have made stale: what the collapse reported
            // moving, the vertices the subdivision created, and (accumulated in `dirty`) the
            // caller's change and every merge's pair and added vertices.
            //
            // The set is only known to be complete when the caller vouched for its change;
            // otherwise the first iteration syncs every collider.
            dirty.extend(cleaned.iter().copied());
            dirty.extend(collapse_touched.iter().copied());
            dirty.extend(created_vertices.iter().copied());
            dirty.retain(|v_id| mesh_graph.vertices.contains_key(*v_id));
            let known = iteration > 0 || change.changed().is_some();
            // The reconcile walks the mesh, so it runs once per cleanup and fixes anything the
            // reports above missed.
            topology_manager.sync_mesh_graph(
                mesh_graph,
                params,
                known.then_some(&dirty),
                iteration == 0,
            );

            let Some((merged, pair)) =
                topology_manager.update_collisions_and_merge(mesh_graph, params)
            else {
                // No more sheets to merge. Report whether the last pass also left the
                // edge lengths in band, which is a separate question from merging.
                return combine(collapse_outcome, subdivide_outcome);
            };
            // The next iteration's sync starts from these: the welded pair and what the
            // merge's repair created.
            dirty.extend(pair);
            dirty.extend(merged.added_vertices.iter().copied());
            dirty.retain(|v_id| mesh_graph.vertices.contains_key(*v_id));

            #[cfg(test)]
            cleanup_probe::record(cleanup_probe::Phase::Merge, mesh_graph);
        } else {
            // The marked sets only record what this call's collapses and splits
            // created, to detect progress below. The topology branch clears them once
            // nothing is left to merge; this branch has to as well, or they grow
            // across every stroke and keep those vertices out of later merges.
            if collapse_outcome.converged() && subdivide_outcome.converged() {
                topology_manager.protected_vertices.clear();
                topology_manager.protected_halfedges.clear();
                // Every edge is within the length band, so there is nothing left to
                // iterate on. This used to be inferred from `protected_vertices` not
                // growing, which could not tell a clean mesh from a marked set that
                // happened to be the same size twice — and which fell through to the
                // error below on the way out, reporting a failure on every success.
                return EdgeLengthCleanup::Converged;
            }

            // Edges remain out of band. Keep going only while the marked set is still
            // growing: once it stops, the ops have stopped being able to make progress
            // and further iterations cannot change that.
            let new_count = topology_manager.protected_vertices.len();
            if new_count == protected_vertices_count {
                topology_manager.protected_vertices.clear();
                topology_manager.protected_halfedges.clear();
                return EdgeLengthCleanup::Stalled;
            }
            protected_vertices_count = new_count;
        }
    }

    tracing::error!("cleanup_mesh did not converge after {MAX_CLEANUP_ITERATIONS} iterations");

    // Same as the returns above: the marked sets are this call's bookkeeping.
    topology_manager.protected_vertices.clear();
    topology_manager.protected_halfedges.clear();

    EdgeLengthCleanup::Stalled
}

/// Converged only if both halves of the cleanup converged.
fn combine(collapse: EdgeLengthCleanup, subdivide: EdgeLengthCleanup) -> EdgeLengthCleanup {
    if collapse.converged() && subdivide.converged() {
        EdgeLengthCleanup::Converged
    } else {
        EdgeLengthCleanup::Stalled
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The contract both call sites rely on: a listed vertex without a normal gets
    /// one, a listed vertex with a normal keeps it, and without normals nothing
    /// happens.
    #[test]
    fn fill_missing_normals_fills_only_the_missing_ones() {
        use mesh_graph::primitives::IcoSphere;

        let mut mesh_graph = MeshGraph::from(IcoSphere {
            subdivisions: 1,
            radius: 1.0,
        });
        let ids: Vec<_> = mesh_graph.vertices.keys().take(2).collect();
        let (missing, present) = (ids[0], ids[1]);

        // Without normals it is a no-op.
        mesh_graph.vertex_normals = None;
        fill_missing_normals(&mut mesh_graph, [missing, present]);
        assert!(mesh_graph.vertex_normals.is_none());

        mesh_graph.compute_vertex_normals();
        let expected = mesh_graph.vertex_normals.as_ref().unwrap()[missing];
        let normals = mesh_graph.vertex_normals.as_mut().unwrap();
        normals.remove(missing);
        // A deliberately wrong normal, to see that it is not recomputed.
        let sentinel = Vec3::new(0.0, 0.0, -1.0);
        normals.insert(present, sentinel);

        fill_missing_normals(&mut mesh_graph, [missing, present]);

        let normals = mesh_graph.vertex_normals.as_ref().unwrap();
        // The helper averages unit face normals while `compute_vertex_normals` weights
        // them by area, so compare directions loosely rather than exactly.
        let filled = normals[missing];
        assert!(
            (filled.length() - 1.0).abs() < 1e-5,
            "not a unit normal: {filled}"
        );
        assert!(
            filled.dot(expected) > 3f32.to_radians().cos(),
            "filled normal {filled} is not close to {expected}"
        );
        assert_eq!(normals[present], sentinel);
        assert!(normals_cover_mesh(&mesh_graph));
    }

    /// The flag `DeformationField::apply` skips its pre-cleanup on: `false` until a cleanup
    /// has said something, the last cleanup's verdict after that, and `false` again as soon
    /// as someone says the mesh changed behind the cleanup's back.
    #[test]
    fn the_edge_band_flag_follows_the_last_cleanup() {
        use mesh_graph::primitives::IcoSphere;

        let mut mesh_graph = MeshGraph::from(IcoSphere {
            subdivisions: 2,
            radius: 1.0,
        });
        let params = crate::SculptParams::from_mesh_graph(&mesh_graph, 0.0);
        let mut topology_manager = TopologyManager::new(&mesh_graph, params);

        // A fresh manager knows nothing about the mesh.
        assert!(!topology_manager.edges_in_band());

        let outcome = cleanup_mesh(
            &mut mesh_graph,
            &params,
            &mut topology_manager,
            false,
            Change::Unknown,
        );
        assert!(outcome.converged(), "an icosphere is already in band");
        assert!(topology_manager.edges_in_band());

        topology_manager.invalidate_edges_in_band();
        assert!(!topology_manager.edges_in_band());

        let outcome = cleanup_mesh(
            &mut mesh_graph,
            &params,
            &mut topology_manager,
            false,
            Change::Unknown,
        );
        assert!(outcome.converged());
        assert!(topology_manager.edges_in_band());
    }

    /// `DeformationField::apply` runs its pre-move whole-mesh pass once and then skips it
    /// while the manager reports the band intact - and runs it again as soon as something
    /// invalidates that.
    #[test]
    fn a_stroke_only_pays_for_the_pre_cleanup_when_the_band_is_in_doubt() {
        use crate::deformation::cleanup_probe;
        use crate::deformation::{DeformationField, ErodeDilateDeformation};
        use crate::ray::Ray;
        use crate::selectors::{DistanceWithFalloff, SMOOTH_FALLOFF};
        use glam::Vec3;
        use mesh_graph::primitives::IcoSphere;

        let mut mesh_graph = MeshGraph::from(IcoSphere {
            subdivisions: 3,
            radius: 1.0,
        });
        mesh_graph.compute_vertex_normals();
        let params = crate::SculptParams::from_mesh_graph(&mesh_graph, 0.0);
        let mut topology_manager = TopologyManager::new(&mesh_graph, params);
        let selector = DistanceWithFalloff::sphere(0.3, 0.2, SMOOTH_FALLOFF);

        let stroke = |mesh_graph: &mut MeshGraph, topology_manager: &mut TopologyManager| {
            let hit = Ray {
                origin: Vec3::new(5.0, 0.0, 0.0),
                direction: Vec3::NEG_X,
            }
            .cast_ray_and_get_face_id(mesh_graph)
            .unwrap();
            let mut erode = ErodeDilateDeformation::new(-0.08);
            erode.on_pointer_move(mesh_graph, hit.point, Some(hit));
            erode.apply(mesh_graph, &selector, 1.0, params, topology_manager);
        };

        // A fresh manager does not know whether the mesh is in band, so the first stroke
        // pays for the pass.
        assert!(!topology_manager.edges_in_band());
        let before = cleanup_probe::pre_cleanup_runs();
        stroke(&mut mesh_graph, &mut topology_manager);
        assert_eq!(cleanup_probe::pre_cleanup_runs(), before + 1);

        // Now the manager knows it is in band, and nothing has touched the mesh since.
        assert!(topology_manager.edges_in_band());
        stroke(&mut mesh_graph, &mut topology_manager);
        assert_eq!(
            cleanup_probe::pre_cleanup_runs(),
            before + 1,
            "a stroke on an in-band mesh must not pay for the pre-cleanup"
        );

        // Anything that changes the mesh behind the cleanup's back brings the pass back.
        topology_manager.invalidate_edges_in_band();
        stroke(&mut mesh_graph, &mut topology_manager);
        assert_eq!(cleanup_probe::pre_cleanup_runs(), before + 2);
    }

    #[test]
    fn normal_offset_ignores_a_non_finite_normal() {
        assert_eq!(normal_offset(Vec3::NAN, 1.0), Vec3::ZERO);
        assert_eq!(
            normal_offset(Vec3::new(0.0, f32::INFINITY, 0.0), -2.0),
            Vec3::ZERO
        );
        assert_eq!(normal_offset(Vec3::X, 2.0), Vec3::new(2.0, 0.0, 0.0));
    }
}
