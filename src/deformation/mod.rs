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
/// One collapse and one subdivision per iteration, as before, and neither can leave a mesh
/// perfectly in band: a split creates edges - the halves, and the spokes to the opposite
/// corners - that can be shorter than the minimum, and nothing later in the same cleanup looks
/// at them. That is expected and bounded: the next stroke's whole-mesh pass picks them up.
///
/// What is not allowed is *saying* the mesh is in band when it may not be, because
/// [`TopologyManager::edges_in_band`] is what skips that next whole-mesh pass: an optimistic
/// claim turns a mesh that is one pass short of clean into one that piles up stroke after
/// stroke. So a cleanup that a subdivision created geometry in does not claim it, and a changed
/// [`SculptParams`] voids the claim outright.
///
/// The collision step around the merge stays whole-mesh;
/// [`TopologyManager::sync_mesh_graph`] keeps it incremental.
pub fn cleanup_mesh(
    mesh_graph: &mut MeshGraph,
    params: &SculptParams,
    topology_manager: &mut TopologyManager,
    allow_topology_change: bool,
    change: Change<'_>,
) -> EdgeLengthCleanup {
    // The recorded verdict, and the caller's region, are answers about one edge-length band.
    // With a new one, the mesh outside that region has to be measured again.
    let band = (
        params.min_edge_length_squared,
        params.max_edge_length_squared,
    );
    let change = match topology_manager.last_edge_band {
        Some(last) if band_differs(last, band) => Change::Unknown,
        _ => change,
    };
    topology_manager.last_edge_band = Some(band);

    let (outcome, vouched) = cleanup_mesh_inner(
        mesh_graph,
        params,
        topology_manager,
        allow_topology_change,
        change,
    );

    // This call's answer is also the next caller's answer to "is a whole-mesh pass
    // pointless?" (`TopologyManager::edges_in_band`), so record it once here instead of at
    // every return below.
    topology_manager.note_edge_band(outcome.converged() && vouched);

    outcome
}

/// How much either threshold may move before the recorded verdict is about another band.
///
/// A caller that derives [`SculptParams`] from the deforming mesh re-derives it every stroke,
/// so the thresholds drift slightly all the time. Reacting to that would cost the seeded path
/// on every stroke, while leaving it alone cannot hide an edge far outside the band: the next
/// whole-mesh pass (a different band by more than this) still measures everything.
const EDGE_BAND_TOLERANCE: f32 = 0.05;

/// Whether `now` is a materially different edge-length band from `last`.
fn band_differs(last: (f32, f32), now: (f32, f32)) -> bool {
    let close = |a: f32, b: f32| {
        // Relative, because the thresholds are squared lengths of very different magnitudes.
        (a - b).abs() <= EDGE_BAND_TOLERANCE * a.abs().max(b.abs())
    };
    !(close(last.0, now.0) && close(last.1, now.1))
}

fn cleanup_mesh_inner(
    mesh_graph: &mut MeshGraph,
    params: &SculptParams,
    topology_manager: &mut TopologyManager,
    allow_topology_change: bool,
    change: Change<'_>,
) -> (EdgeLengthCleanup, bool) {
    let mut protected_vertices_count = topology_manager.protected_vertices.len();

    // Whether this cleanup can vouch that every edge of the mesh is in band; see where the
    // subdivision runs below.
    let mut vouched = true;

    // The vertices whose colliders this cleanup has to revisit, accumulated across iterations:
    // the caller's change, then each merge's pair and added vertices.
    let mut dirty: HashSet<mesh_graph::VertexId> = HashSet::default();
    dirty.extend(change.changed().unwrap_or_default().iter().copied());

    for iteration in 0..MAX_CLEANUP_ITERATIONS {
        #[cfg(feature = "rerun")]
        mesh_graph.log_rerun();

        #[cfg(test)]
        cleanup_probe::record(cleanup_probe::Phase::Entry, mesh_graph);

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
        // Every vertex the collapse moved and the split-off vertices it created, for the
        // collider sync.
        let mut collapse_touched: HashSet<mesh_graph::VertexId> = HashSet::default();

        // One collapse and one subdivision, as before. Two passes cannot leave a mesh fully in
        // band - a split creates edges that can be shorter than the minimum, and only a collapse
        // looks for those - so what matters is not that the passes settle everything, it is that
        // the cleanup does not *claim* they did: see `vouched` below.
        // Where the passes start: the caller's region, on the first iteration only. A merge
        // welds anywhere and runs after the collapse, so the iteration that follows one looks at
        // the whole mesh again rather than guess the region it touched.
        let seed: Option<Vec<mesh_graph::VertexId>> = if iteration == 0 {
            change.seed().map(<[mesh_graph::VertexId]>::to_vec)
        } else {
            None
        };
        let whole_mesh = seed
            .as_deref()
            .is_none_or(<[mesh_graph::VertexId]>::is_empty);

        // Collapse what the caller changed, or the whole mesh.
        let mut collapse_moved: HashSet<mesh_graph::VertexId> = HashSet::default();
        let collapse_outcome = match seed.as_deref() {
            Some(seeded) if !whole_mesh => topology::collapse_around_with_weld_capture(
                mesh_graph,
                seeded,
                params.min_edge_length_squared,
                &mut topology_manager.protected_vertices,
                &mut collapse_moved,
            ),
            _ => topology::collapse_until_edges_above_min_length_with_weld_capture(
                mesh_graph,
                params.min_edge_length_squared,
                &mut topology_manager.protected_vertices,
                Some(&mut collapse_moved),
            ),
        };
        collapse_touched.extend(collapse_moved.iter().copied());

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

        // Subdivide where the collapse worked too - it lengthened edges there. A whole-mesh
        // collapse stays followed by a whole-mesh subdivision: seeding it with only what the
        // collapse moved would leave every other over-long edge unsplit.
        let mut subdivide_seed: Vec<mesh_graph::VertexId> = seed.clone().unwrap_or_default();
        subdivide_seed.extend(collapse_moved.iter().copied());
        let mut created: HashSet<mesh_graph::VertexId> = HashSet::default();
        // The subdivision's own protection set for this pass, extended afterwards: the complete
        // report below is a different set, and keeping them apart leaves the protection rule
        // exactly as it was.
        let mut marked: HashSet<mesh_graph::VertexId> = HashSet::default();
        let subdivide_outcome = if whole_mesh {
            mesh_graph.subdivide_until_edges_below_max_length_reporting(
                params.max_edge_length_squared,
                &mut topology_manager.protected_halfedges,
                &mut marked,
                &mut created,
            )
        } else {
            mesh_graph.subdivide_until_edges_below_max_length_around(
                subdivide_seed.iter().copied(),
                params.max_edge_length_squared,
                &mut topology_manager.protected_halfedges,
                &mut marked,
                &mut created,
            )
        };
        topology_manager
            .protected_vertices
            .extend(marked.iter().copied());

        // Every edge a pass touched was measured by that pass, and every edge it did not touch
        // is unchanged - so a two-pass cleanup *could* vouch for the mesh, except for one thing:
        // a split creates edges (the halves, and the spokes to the opposite corners) and the
        // subdivision only checks the maximum. One of those can be shorter than the minimum and
        // nothing in this cleanup will look at it. `edges_in_band` is what the caller uses to
        // skip the whole-mesh pass before the next stroke, and a claim that is one stroke too
        // optimistic is exactly what turns an imperfect mesh into one that piles up.
        if !created.is_empty() {
            vouched = false;
        }

        // The merge's protection set stays what the subdivision put there by its own rule:
        // protecting every vertex a split made keeps the merge away from geometry it is meant
        // to weld.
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
            dirty.extend(collapse_touched.iter().copied());
            // The subdivision's created vertices are deliberately *not* named here, although the
            // pass reports them: naming them means a collider for every vertex a split makes,
            // including the ones the same cleanup then collapses away again, and that cost 4-5 s
            // (11%) of the ten recorded replays - driven by the punch-heavy ones. The price is
            // that a vertex created after a merge has no collider until the next cleanup's
            // reconcile, so a merge cannot weld it during this one. Measured both ways; this is
            // the cheaper half of the trade.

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
                return (combine(collapse_outcome, subdivide_outcome), vouched);
            };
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
                return (EdgeLengthCleanup::Converged, vouched);
            }

            // Edges remain out of band. Keep going only while the marked set is still
            // growing: once it stops, the ops have stopped being able to make progress
            // and further iterations cannot change that.
            let new_count = topology_manager.protected_vertices.len();
            if new_count == protected_vertices_count {
                topology_manager.protected_vertices.clear();
                topology_manager.protected_halfedges.clear();
                return (EdgeLengthCleanup::Stalled, vouched);
            }
            protected_vertices_count = new_count;
        }
    }

    tracing::error!("cleanup_mesh did not converge after {MAX_CLEANUP_ITERATIONS} iterations");

    // Same as the returns above: the marked sets are this call's bookkeeping.
    topology_manager.protected_vertices.clear();
    topology_manager.protected_halfedges.clear();

    (EdgeLengthCleanup::Stalled, vouched)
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

    /// A different edge-length band cannot be applied to the region the caller named only.
    ///
    /// The skip in `DeformationField::apply` and the seeded passes both answer a question
    /// about one band. With another, the mesh outside the named region has to be measured
    /// again, or an edge the new band calls too short is only ever seen inside a stroke.
    #[test]
    fn a_changed_edge_band_is_measured_over_the_whole_mesh() {
        use mesh_graph::primitives::IcoSphere;

        let mut mesh_graph = MeshGraph::from(IcoSphere {
            subdivisions: 3,
            radius: 1.0,
        });
        let params = SculptParams::from_mesh_graph(&mesh_graph, 0.0);

        // Squeeze one patch of the far hemisphere towards its own centre: short edges,
        // nowhere near the vertex the "stroke" below names.
        let ids: Vec<_> = mesh_graph.vertices.keys().collect();
        let far: Vec<_> = ids.iter().rev().take(ids.len() / 8).copied().collect();
        let centre: Vec3 = far
            .iter()
            .map(|v_id| mesh_graph.positions[*v_id])
            .sum::<Vec3>()
            / far.len() as f32;
        for v_id in &far {
            mesh_graph.positions[*v_id] = centre + (mesh_graph.positions[*v_id] - centre) * 0.2;
        }
        let mut topology_manager = TopologyManager::new(&mesh_graph, params);
        let stroke_vertex = [ids[0]];
        let survivors = |mesh_graph: &MeshGraph| {
            far.iter()
                .filter(|v_id| mesh_graph.vertices.contains_key(**v_id))
                .count()
        };
        let before = survivors(&mesh_graph);

        // Same band, far away: the seeded pass never looks at the squeezed patch.
        cleanup_mesh(
            &mut mesh_graph,
            &params,
            &mut topology_manager,
            false,
            Change::Local(&stroke_vertex),
        );
        assert_eq!(
            survivors(&mesh_graph),
            before,
            "a pass seeded at a vertex on the other side must leave the patch alone"
        );

        // A materially different band: the whole mesh is measured, so the patch is cleaned.
        let mut stricter = params;
        stricter.min_edge_length_squared = params.min_edge_length_squared * 4.0;
        assert!(band_differs(
            (
                params.min_edge_length_squared,
                params.max_edge_length_squared
            ),
            (
                stricter.min_edge_length_squared,
                stricter.max_edge_length_squared
            )
        ));
        cleanup_mesh(
            &mut mesh_graph,
            &stricter,
            &mut topology_manager,
            false,
            Change::Local(&stroke_vertex),
        );
        assert!(
            survivors(&mesh_graph) < before,
            "a new band has to be applied outside the named region: {} of {} patch vertices left",
            survivors(&mesh_graph),
            before
        );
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
