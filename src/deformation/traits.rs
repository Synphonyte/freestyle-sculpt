use crate::hash::{HashMap, HashSet};
use glam::Vec3;
use itertools::Itertools;
use mesh_graph::{MeshGraph, VertexId};
use parry3d::query::PointQueryWithLocation;
use tracing::{error, instrument, warn};

#[cfg(feature = "instrumentation")]
use crate::deformation::journal::{self};
use crate::deformation::{Change, TopologyManager, cleanup_mesh};
use crate::selectors::WeightedSelection;
use crate::{ray::FaceIntersection, selectors::MeshSelector};

use crate::SculptParams;

/// Trait for deformation fields.
///
/// It describes how vertices should be moved based on factors like
/// pointer position, selection, pointer movement and strength.
pub trait DeformationField {
    /// Returns the movement vector for the given vertex.
    fn vertex_movement(&self, vertex: VertexId, position: Vec3, mesh_graph: &MeshGraph) -> Vec3;

    /// Called when the pointer is pressed.
    ///
    /// The parameter `face_intersection` is the intersection of the pointer with the mesh.
    fn on_pointer_down(&mut self, _face_intersection: FaceIntersection) {
        // by default, do nothing
    }

    /// Called when the pointer is moved.
    ///
    /// Parameters:
    /// - `pointer_translation` is the translation of the pointer in 3D space.
    /// - `face_intersection` is the intersection of the pointer with the mesh.
    ///
    /// It returns true if the deformation should be applied after this.
    fn on_pointer_move(
        &mut self,
        _mesh_graph: &MeshGraph,
        _pointer_translation: Vec3,
        _face_intersection: Option<FaceIntersection>,
    ) -> bool {
        // by default, do nothing
        true
    }

    /// Returns the latest face intersection.
    fn intersection(&self) -> Option<&FaceIntersection>;

    fn update_intersection(&mut self, mesh_graph: &MeshGraph);

    /// Returns whether the deformation should allow topology changes. Disable for performance boost but
    /// only if you know the deformation will not affect topology.
    ///
    /// By default, returns `true`.
    #[inline(always)]
    fn allow_topology_change(&self) -> bool {
        true
    }

    /// This computes the maximum vertex movement of all the affected vertices.
    /// Used to determine the number of steps needed to apply the deformation.
    #[instrument(skip_all)]
    fn max_movement_squared(
        &self,
        mesh_graph: &MeshGraph,
        selector: &dyn MeshSelector,
        strength: f32,
        intersection: &FaceIntersection,
    ) -> f32 {
        let WeightedSelection { vertex_to_weight } = selector.select(mesh_graph, intersection);

        let mut max_movement_squared: f32 = 0.0;

        for (&v_id, &weight) in &vertex_to_weight {
            let Some(&pos) = mesh_graph.positions.get(v_id) else {
                error!("Vertex position not found");
                continue;
            };

            let movement = self.vertex_movement(v_id, pos, mesh_graph) * weight * strength;

            max_movement_squared = max_movement_squared.max(movement.length_squared());
        }

        max_movement_squared
    }

    /// This is the main method of this trait. It applies the deformation to the mesh graph.
    ///
    /// This method should be called after `on_pointer_move` returns `true`.
    ///
    /// `strength` must be finite. If the mesh has vertex normals they must cover every
    /// vertex (as [`MeshGraph::compute_vertex_normals`] leaves them); `None` is fine
    /// and computes them. The movement is split into steps of at most
    /// `params.max_move_dist_squared.sqrt()` so that collisions are not skipped, but
    /// the step count is capped at 100: a larger movement per call takes bigger steps
    /// and can let sheets pass through each other, so split it across calls instead.
    #[instrument(skip_all)]
    fn apply(
        &mut self,
        mesh_graph: &mut MeshGraph,
        selector: &dyn MeshSelector,
        strength: f32,
        params: SculptParams,
        topology_manager: &mut TopologyManager,
    ) -> HashMap<VertexId, f32> {
        const MAX_STEP_COUNT: f32 = 100.0;

        let Some(intersection) = self.intersection() else {
            error!("Intersection should be set before calling `apply` on the DeformationField");
            return HashMap::default();
        };

        debug_assert!(
            strength.is_finite(),
            "strength must be finite, got {strength}"
        );

        // `Some` normals must cover the whole mesh: subdivision interpolates the new
        // vertex's normal from the edge's endpoints and stalls (leaving the vertex it
        // just added without faces) when one is missing. Subdivision fills in the
        // normals of the vertices it adds; for the ones collapse and merge add, the
        // cleanup calls `fill_missing_normals`, so a complete map stays complete.
        if mesh_graph.vertex_normals.is_none() {
            mesh_graph.compute_vertex_normals();
        }
        debug_assert!(
            super::normals_cover_mesh(mesh_graph),
            "`vertex_normals` is `Some` but misses vertices; recompute it with \
             `compute_vertex_normals` or set it to `None`"
        );

        let max_movement_squared =
            self.max_movement_squared(mesh_graph, selector, strength, intersection);

        let needed_steps = (max_movement_squared / params.max_move_dist_squared)
            .sqrt()
            .ceil();
        if needed_steps > MAX_STEP_COUNT {
            warn!(
                "movement needs {needed_steps} steps, capped at {MAX_STEP_COUNT}; \
                 steps exceed max_move_dist and collisions can be missed"
            );
        }
        let steps = needed_steps.clamp(1.0, MAX_STEP_COUNT);

        let factor = 1.0 / steps;

        #[cfg(feature = "rerun")]
        {
            mesh_graph.log_rerun();
        }

        // Enforce the edge-length band before moving anything - unless the manager's last
        // cleanup left every edge in band and nothing has touched the mesh since, which is
        // the steady state between strokes. This costs a whole-mesh collapse and subdivide
        // pass per stroke (12% of one, measured), and it could not find anything there: the
        // band is only broken by moving vertices, and the pass runs before the move.
        if !topology_manager.edges_in_band() {
            #[cfg(test)]
            crate::deformation::cleanup_probe::note_pre_cleanup();
            #[cfg(feature = "instrumentation")]
            journal::record_step(
                journal::JournalOp::Collapse {
                    min_len_sqr: params.min_edge_length_squared,
                },
                &topology_manager.protected_vertices,
                &topology_manager.protected_halfedges,
            );
            crate::deformation::collapse_until_edges_above_min_length_with_weld_capture(
                mesh_graph,
                params.min_edge_length_squared,
                &mut topology_manager.protected_vertices,
                None,
            );

            #[cfg(feature = "instrumentation")]
            journal::record_step(
                journal::JournalOp::Subdivide {
                    max_len_sqr: params.max_edge_length_squared,
                },
                &topology_manager.protected_vertices,
                &topology_manager.protected_halfedges,
            );
            mesh_graph.subdivide_until_edges_below_max_length(
                params.max_edge_length_squared,
                &mut topology_manager.protected_halfedges,
                &mut topology_manager.protected_vertices,
            );
        }

        let mut vertex_to_weight: HashMap<VertexId, f32>;

        for _ in 0..steps as usize {
            mesh_graph.optimize_bvh_incremental();

            self.update_intersection(mesh_graph);

            let Some(intersection) = self.intersection() else {
                error!(
                    "Couldn't find intersection even after calling `update_intersection` on the DeformationField"
                );
                return HashMap::default();
            };

            vertex_to_weight = selector.select(mesh_graph, intersection).vertex_to_weight;

            for (&v_id, &weight) in &vertex_to_weight {
                let Some(&pos) = mesh_graph.positions.get(v_id) else {
                    error!("Vertex position not found");
                    continue;
                };

                let movement = self.vertex_movement(v_id, pos, mesh_graph) * weight * strength;

                // already checked above
                mesh_graph.positions[v_id] = pos + movement * factor;
            }

            // What this step moved: the only vertices whose edges can have gone out of band,
            // so the collapse cleans this region instead of measuring the whole mesh. A vertex
            // in the map with weight 0 was selected but not moved; seeding it costs a handful
            // of length reads and collapses nothing.
            let moved: Vec<VertexId> = vertex_to_weight.keys().copied().collect();

            cleanup_mesh(
                mesh_graph,
                &params,
                topology_manager,
                self.allow_topology_change(),
                Change::Local(&moved),
            );
        }

        let mut affected_face_ids = HashSet::default();

        self.update_intersection(mesh_graph);

        let Some(intersection) = self.intersection() else {
            error!(
                "Couldn't find intersection even after calling `update_intersection` on the DeformationField"
            );
            return HashMap::default();
        };

        vertex_to_weight = selector.select(mesh_graph, intersection).vertex_to_weight;

        let mut invalid_vertex_ids = vec![];

        for &v_id in vertex_to_weight.keys() {
            // A custom `MeshSelector` is free to return vertex ids that are no longer
            // part of the mesh, so look the vertex up defensively instead of indexing.
            let Some(v) = mesh_graph.vertices.get(v_id) else {
                error!("Vertex not found");
                invalid_vertex_ids.push(v_id);
                continue;
            };

            affected_face_ids.extend(v.faces(mesh_graph));

            mesh_graph
                .vertex_normals
                .as_mut()
                .unwrap()
                .insert(v_id, Vec3::ZERO);
        }

        for v_id in invalid_vertex_ids {
            vertex_to_weight.remove(&v_id);
        }

        for face_id in affected_face_ids {
            let Some(f) = mesh_graph.faces.get(face_id) else {
                error!("Face not found");
                continue;
            };

            if let Some(face_normal) = f.normal(mesh_graph) {
                for v_id in f.vertices(mesh_graph).collect_vec() {
                    if vertex_to_weight.contains_key(&v_id) {
                        mesh_graph.vertex_normals.as_mut().unwrap()[v_id] += face_normal;
                    }
                }
            } else {
                error!("Couldn't compute Face normal");
            };

            mesh_graph
                .bvh
                .insert_or_update_partially(f.aabb(mesh_graph), f.index, 0.0);
        }

        for &v_id in vertex_to_weight.keys() {
            mesh_graph.vertex_normals.as_mut().unwrap()[v_id] =
                mesh_graph.vertex_normals.as_ref().unwrap()[v_id].normalize_or_zero()
        }

        mesh_graph.refit_bvh();

        vertex_to_weight
    }
}

/// Makes sure that the face of the intersection is up to date. If it has been deleted, the previous point is projected onto the
/// mesh_graph to find the closest face.
pub fn update_face_intersection(intersection: &mut FaceIntersection, mesh_graph: &MeshGraph) {
    if let Some(face) = mesh_graph.faces.get(intersection.face.id) {
        intersection.face = *face;
    } else if let Some((_, face)) = mesh_graph.project_local_point_and_get_location_with_max_dist(
        intersection.point,
        true,
        f32::MAX,
    ) {
        intersection.face = face;
    }
}

#[macro_export]
macro_rules! impl_deformation_field_boilerplate {
    () => {
        #[inline(always)]
        fn intersection(&self) -> Option<&FaceIntersection> {
            self.intersection.as_ref()
        }

        #[inline(always)]
        fn update_intersection(&mut self, mesh_graph: &MeshGraph) {
            if let Some(intersection) = self.intersection.as_mut() {
                update_face_intersection(intersection, mesh_graph);
            }
        }
    };
}
