#[cfg(all(feature = "gltf", feature = "serde"))]
mod logs;

use super::*;

#[test]
fn new_produces_consistent_params() {
    let params = SculptParams::new(2.0);

    assert_eq!(params.max_edge_length_squared, 4.0);
    assert!(params.max_move_dist_squared > 0.0);
    assert!(params.min_edge_length_squared > 0.0);
    assert!(params.min_edge_length_squared < params.max_edge_length_squared);
    assert!(params.max_thickness_squared > 0.0);
    assert!(params.max_thickness_half.is_finite());
}

/// A `MeshSelector` implementation that returns a stale/invalid vertex id
/// (e.g. from a previously deleted mesh) to simulate misbehaving user code.
struct StaleIdSelector;

impl crate::selectors::MeshSelector for StaleIdSelector {
    fn select(
        &self,
        _mesh_graph: &MeshGraph,
        _face_intersection: &crate::ray::FaceIntersection,
    ) -> crate::selectors::WeightedSelection {
        use crate::hash::HashMap;

        // The null key is never present in any `SlotMap`.
        crate::selectors::WeightedSelection {
            vertex_to_weight: HashMap::from_iter([(mesh_graph::VertexId::default(), 1.0)]),
        }
    }
}

#[test]
fn apply_ignores_stale_selector_vertex_ids() {
    use crate::deformation::{DeformationField, SmoothDeformation, TopologyManager};
    use crate::ray::FaceIntersection;
    use mesh_graph::primitives::IcoSphere;

    let mut mesh_graph = MeshGraph::from(IcoSphere {
        subdivisions: 1,
        radius: 1.0,
    });

    // Any face from the mesh is fine; the selector ignores it.
    let face = *mesh_graph.faces.values().next().unwrap();
    let intersection = FaceIntersection {
        point: glam::Vec3::ZERO,
        face,
        toi: 0.0,
    };

    let mut deformation = SmoothDeformation::new(0.1);
    deformation.on_pointer_move(&mesh_graph, glam::Vec3::ZERO, Some(intersection));

    let params = SculptParams::new(1.0);
    let mut topology_manager = TopologyManager::new(&mesh_graph, params);

    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        deformation.apply(
            &mut mesh_graph,
            &StaleIdSelector,
            1.0,
            params,
            &mut topology_manager,
        )
    }));

    assert!(
        result.is_ok(),
        "`apply` must not panic when a selector returns a stale vertex id"
    );
    assert!(mesh_graph.vertex_normals.is_some());
}

#[test]
fn from_mesh_graph_is_resolution_neutral() {
    use mesh_graph::primitives::IcoSphere;

    let mesh_graph = MeshGraph::from(IcoSphere {
        subdivisions: 3,
        radius: 1.0,
    });

    let mut edge_lengths = mesh_graph
        .halfedges
        .values()
        .map(|he| he.length(&mesh_graph))
        .collect_vec();
    let median_edge_length = parry3d::utils::median(&mut edge_lengths);

    let params = SculptParams::from_mesh_graph(&mesh_graph, 0.0);

    // The target is the *upper* bound of the band, so it must sit above the
    // median — otherwise half the edges are split on the first cleanup pass.
    assert!(
        params.max_edge_length_squared.sqrt() > median_edge_length,
        "target edge length must exceed the median, got {} for median {median_edge_length}",
        params.max_edge_length_squared.sqrt()
    );
    assert!(
        (params.max_edge_length_squared.sqrt()
            - median_edge_length * SculptParams::RESOLUTION_NEUTRAL_EDGE_LENGTH_FACTOR)
            .abs()
            < 1e-5
    );
}

#[test]
fn from_mesh_graph_with_factor_clamps_to_min_edge_length_after_scaling() {
    use mesh_graph::primitives::IcoSphere;

    let mesh_graph = MeshGraph::from(IcoSphere {
        subdivisions: 2,
        radius: 1.0,
    });

    // A floor far above anything the median could produce must win.
    let params = SculptParams::from_mesh_graph_with_factor(&mesh_graph, 100.0, 1.6);
    assert!((params.max_edge_length_squared.sqrt() - 100.0).abs() < 1e-3);

    // A larger factor must produce a coarser (longer) target.
    let fine = SculptParams::from_mesh_graph_with_factor(&mesh_graph, 0.0, 1.0);
    let coarse = SculptParams::from_mesh_graph_with_factor(&mesh_graph, 0.0, 2.0);
    assert!(coarse.max_edge_length_squared > fine.max_edge_length_squared);
}

#[test]
fn from_mesh_graph_handles_mesh_without_halfedges() {
    let mesh_graph = MeshGraph::default();
    let params = SculptParams::from_mesh_graph(&mesh_graph, 0.5);
    assert!((params.max_edge_length_squared.sqrt() - 0.5).abs() < 1e-6);
}

/// `max_movement_squared` decides the step count, so it must bound the real
/// movement `translation * weight * strength` for any strength, including
/// negative ones (which used to give a NaN step count and no movement).
#[test]
fn translate_max_movement_scales_with_strength_squared() {
    use crate::deformation::{DeformationField, TranslateDeformation};
    use crate::ray::{FaceIntersection, Ray};
    use crate::selectors::{DistanceWithFalloff, SMOOTH_FALLOFF};
    use glam::Vec3;
    use mesh_graph::primitives::IcoSphere;

    let mesh_graph = MeshGraph::from(IcoSphere {
        subdivisions: 2,
        radius: 1.0,
    });
    let hit = Ray {
        origin: Vec3::new(5.0, 0.0, 0.0),
        direction: Vec3::NEG_X,
    }
    .cast_ray_and_get_face_id(&mesh_graph)
    .unwrap();
    let intersection = FaceIntersection { toi: 0.0, ..hit };

    let mut translate = TranslateDeformation::new();
    translate.on_pointer_down(intersection);
    translate.on_pointer_move(&mesh_graph, Vec3::X * 0.2, Some(intersection));

    let selector = DistanceWithFalloff::sphere(0.3, 0.2, SMOOTH_FALLOFF);
    for strength in [1.0f32, 4.0, -1.0, -3.0] {
        let max_movement =
            translate.max_movement_squared(&mesh_graph, &selector, strength, &intersection);
        let expected = 0.2 * strength.abs();
        assert!(
            (max_movement.sqrt() - expected).abs() < 1e-5,
            "strength {strength}: got {}, expected {expected}",
            max_movement.sqrt()
        );
    }
}

/// `cast_ray_and_get_face_id` returns the face the ray hit, with a `point`/`toi` pair that
/// agree with each other: the brush selects around `point` on `face`.
#[test]
fn ray_hit_reports_the_face_it_hit() {
    use crate::ray::Ray;
    use glam::Vec3;
    use mesh_graph::primitives::IcoSphere;

    let mesh_graph = MeshGraph::from(IcoSphere {
        subdivisions: 2,
        radius: 1.0,
    });
    let ray = Ray {
        origin: Vec3::new(5.0, 0.0, 0.0),
        direction: Vec3::NEG_X,
    };
    let hit = ray.cast_ray_and_get_face_id(&mesh_graph).unwrap();

    assert!((hit.point - ray.point_at(hit.toi)).length() < 1e-6);
    assert!(
        (hit.point.x - 1.0).abs() < 0.05,
        "the first hit on a unit sphere is at x = 1, got {:?}",
        hit.point
    );

    // The reported face must be the triangle the ray hit, so its plane has to contain
    // the hit point. The next face's plane is far enough away on this sphere to tell.
    let face_normal = mesh_graph
        .triangle(hit.face.index)
        .normal()
        .expect("the hit face must not be degenerate");
    let distance_to_face = (hit.point - hit.face.center(&mesh_graph)).dot(face_normal);
    assert!(
        distance_to_face.abs() < 1e-5,
        "the hit point is {distance_to_face} off the reported face's plane"
    );
}

/// Without topology changes the protected sets are never drained by a merge pass,
/// so the cleanup itself must clear them, or they grow across strokes.
#[test]
fn cleanup_without_topology_change_clears_protected_sets() {
    use crate::deformation::{TopologyManager, cleanup_mesh};
    use mesh_graph::primitives::IcoSphere;

    let mut mesh_graph = MeshGraph::from(IcoSphere {
        subdivisions: 2,
        radius: 1.0,
    });
    // A much finer target forces subdivisions, which mark their new vertices.
    let params = SculptParams::from_mesh_graph_with_factor(&mesh_graph, 0.0, 0.5);
    let mut topology_manager = TopologyManager::new(&mesh_graph, params);
    topology_manager
        .protected_halfedges
        .extend(mesh_graph.halfedges.keys());

    cleanup_mesh(
        &mut mesh_graph,
        &params,
        &mut topology_manager,
        false,
        crate::deformation::Change::Unknown,
    );

    assert!(topology_manager.protected_vertices.is_empty());
    assert!(topology_manager.protected_halfedges.is_empty());
}

/// `apply` computes the normals of a mesh that has none, so a field that moves
/// along normals moves it; the vertices the cleanup adds get theirs from
/// subdivision.
#[test]
fn erode_dilate_moves_vertices_without_normals() {
    use crate::deformation::{DeformationField, ErodeDilateDeformation, TopologyManager};
    use crate::ray::Ray;
    use crate::selectors::{DistanceWithFalloff, SMOOTH_FALLOFF};
    use glam::Vec3;
    use mesh_graph::primitives::IcoSphere;

    let mut mesh_graph = MeshGraph::from(IcoSphere {
        subdivisions: 3,
        radius: 1.0,
    });
    mesh_graph.vertex_normals = None;

    let hit = Ray {
        origin: Vec3::new(5.0, 0.0, 0.0),
        direction: Vec3::NEG_X,
    }
    .cast_ray_and_get_face_id(&mesh_graph)
    .unwrap();

    let params = SculptParams::from_mesh_graph(&mesh_graph, 0.0);
    let mut topology_manager = TopologyManager::new(&mesh_graph, params);

    let mut dilate = ErodeDilateDeformation::new(0.05);
    dilate.on_pointer_move(&mesh_graph, Vec3::ZERO, Some(hit));
    dilate.apply(
        &mut mesh_graph,
        &DistanceWithFalloff::sphere(0.2, 0.1, SMOOTH_FALLOFF),
        1.0,
        params,
        &mut topology_manager,
    );

    let max_x = mesh_graph
        .positions
        .values()
        .map(|p| p.x)
        .fold(f32::MIN, f32::max);
    assert!(
        max_x > 1.04,
        "the brush did not dilate the sphere: max x {max_x}"
    );
}

/// A closed surface of revolution around the z axis: `rings` rings of `k`
/// vertices from `z = 0` to `z = len`, radius `radius(z)`, closed by flat caps.
fn surface_of_revolution(
    k: usize,
    rings: usize,
    len: f32,
    radius: impl Fn(f32) -> f32,
) -> MeshGraph {
    use glam::Vec3;

    let ring = |j: usize| -> Vec<Vec3> {
        let z = len * j as f32 / (rings - 1) as f32;
        (0..k)
            .map(|i| {
                let a = std::f32::consts::TAU * i as f32 / k as f32;
                Vec3::new(radius(z) * a.cos(), radius(z) * a.sin(), z)
            })
            .collect()
    };

    let mut soup = Vec::new();
    for j in 0..rings - 1 {
        let (a, b) = (ring(j), ring(j + 1));
        for i in 0..k {
            let i2 = (i + 1) % k;
            soup.extend([a[i], a[i2], b[i2], a[i], b[i2], b[i]]);
        }
    }
    let (bottom, top) = (ring(0), ring(rings - 1));
    for i in 0..k {
        let i2 = (i + 1) % k;
        soup.extend([Vec3::ZERO, bottom[i2], bottom[i]]);
        soup.extend([Vec3::new(0.0, 0.0, len), top[i], top[i2]]);
    }

    MeshGraph::triangles(&soup).expect("surface of revolution must build a mesh graph")
}

/// The number of connected components, and the vertex count of each.
fn component_sizes(mesh_graph: &MeshGraph) -> Vec<usize> {
    let mut seen = crate::hash::HashSet::default();
    let mut sizes = Vec::new();

    for start in mesh_graph.vertices.keys() {
        if !seen.insert(start) {
            continue;
        }
        let mut size = 0;
        let mut stack = vec![start];
        while let Some(v_id) = stack.pop() {
            size += 1;
            for n in mesh_graph.vertices[v_id].neighbours(mesh_graph) {
                if seen.insert(n) {
                    stack.push(n);
                }
            }
        }
        sizes.push(size);
    }

    sizes
}

/// Eroding an hourglass must cut its neck: the opposite walls of a part thinner
/// than `max_thickness` are merged, splitting the mesh in two. A merge gate that
/// only accepts sheets facing each other (as a crease fix once tried) leaves the
/// neck as an ever thinner tube instead.
///
/// The bulbs are long and wide so that the open (erode, then dilate) leaves
/// plenty of surface on either side of the cut and the mesh cannot vanish.
#[test]
fn eroding_an_hourglass_splits_its_neck() {
    use crate::deformation::{TopologyManager, morphological_open_close};

    const LEN: f32 = 12.0;
    const BULB_RADIUS: f32 = 2.0;
    const NECK_RADIUS: f32 = 0.3;
    const NECK_HALF_LEN: f32 = 2.0;

    let mut mesh_graph = surface_of_revolution(40, 61, LEN, |z| {
        let t = ((z - LEN / 2.0).abs() / NECK_HALF_LEN).min(1.0);
        NECK_RADIUS + (BULB_RADIUS - NECK_RADIUS) * t * t
    });
    mesh_graph.compute_vertex_normals();
    assert_eq!(component_sizes(&mesh_graph).len(), 1);

    let params = SculptParams::new(0.35);
    let mut topology_manager = TopologyManager::new(&mesh_graph, params);

    // Open: erode by 0.3, then dilate by 0.3. The neck is thinner than the erode.
    morphological_open_close(&mut mesh_graph, &params, &mut topology_manager, 0.3, ());

    let sizes = component_sizes(&mesh_graph);
    let boundary = mesh_graph
        .halfedges
        .values()
        .filter(|he| he.face.is_none())
        .count();
    let euler = mesh_graph.vertices.len() as i64 - (mesh_graph.halfedges.len() / 2) as i64
        + mesh_graph.faces.len() as i64;

    assert_eq!(sizes.len(), 2, "the neck was not cut: components {sizes:?}");
    assert!(
        sizes.iter().all(|&size| size > 100),
        "a bulb lost most of its surface: components {sizes:?}"
    );
    assert_eq!(boundary, 0, "the cut left a hole");
    assert_eq!(euler, 4, "expected two closed spheres");
}

/// Strokes that subdivide must leave no vertex without faces, starting from a mesh
/// without normals. Subdivision interpolates a new vertex's normal from its edge's
/// endpoints and stalls when one is missing, after it has added the vertex, so a
/// normals map that only covers part of the mesh left dangling vertices.
#[test]
fn subdividing_strokes_leave_no_dangling_vertices() {
    use crate::deformation::{DeformationField, ErodeDilateDeformation, TopologyManager};
    use crate::ray::Ray;
    use crate::selectors::{DistanceWithFalloff, SMOOTH_FALLOFF};
    use glam::Vec3;
    use mesh_graph::primitives::IcoSphere;

    let mut mesh_graph = MeshGraph::from(IcoSphere {
        subdivisions: 2,
        radius: 1.0,
    });
    mesh_graph.vertex_normals = None;

    // Half the resolution-neutral edge length, so every cleanup subdivides.
    let params = SculptParams::from_mesh_graph_with_factor(&mesh_graph, 0.0, 0.5);
    let mut topology_manager = TopologyManager::new(&mesh_graph, params);
    let selector = DistanceWithFalloff::sphere(0.3, 0.2, SMOOTH_FALLOFF);
    let vertices_before = mesh_graph.vertices.len();

    for stroke in 0..2 {
        let hit = Ray {
            origin: Vec3::new(5.0, 0.0, 0.0),
            direction: Vec3::NEG_X,
        }
        .cast_ray_and_get_face_id(&mesh_graph)
        .unwrap();

        let mut erode = ErodeDilateDeformation::new(-0.05);
        erode.on_pointer_move(&mesh_graph, Vec3::ZERO, Some(hit));
        erode.apply(
            &mut mesh_graph,
            &selector,
            1.0,
            params,
            &mut topology_manager,
        );

        let dangling = mesh_graph
            .vertices
            .values()
            .filter(|v| v.faces(&mesh_graph).next().is_none())
            .count();
        assert_eq!(dangling, 0, "stroke {stroke} left vertices without faces");
        assert!(
            crate::deformation::normals_cover_mesh(&mesh_graph),
            "stroke {stroke} left vertices without normals"
        );
    }

    assert!(
        mesh_graph.vertices.len() > 4 * vertices_before,
        "the cleanup stopped subdividing early: {} -> {} vertices",
        vertices_before,
        mesh_graph.vertices.len()
    );
}

/// The step count `apply` derives from `max_movement_squared` must keep every
/// step within `max_move_dist`, or collisions between steps can be missed. With
/// `strength > 1` the old `len² * strength` bound took steps of twice that.
#[test]
fn apply_steps_stay_within_max_move_dist() {
    use crate::deformation::{DeformationField, TopologyManager, TranslateDeformation};
    use crate::ray::{FaceIntersection, Ray};
    use crate::selectors::{DistanceWithFalloff, MeshSelector, SMOOTH_FALLOFF, WeightedSelection};
    use glam::Vec3;
    use mesh_graph::{VertexId, primitives::IcoSphere};
    use std::cell::RefCell;

    /// Snapshots the positions whenever `apply` selects. `apply` selects before every
    /// step, so the vertices move by one step at most between two snapshots, however
    /// many other selects it makes.
    struct Recording {
        inner: DistanceWithFalloff,
        snapshots: RefCell<Vec<Vec<(VertexId, Vec3)>>>,
    }

    impl MeshSelector for Recording {
        fn select(&self, mesh_graph: &MeshGraph, hit: &FaceIntersection) -> WeightedSelection {
            self.snapshots
                .borrow_mut()
                .push(mesh_graph.positions.iter().map(|(v, p)| (v, *p)).collect());
            self.inner.select(mesh_graph, hit)
        }
    }

    let mut mesh_graph = MeshGraph::from(IcoSphere {
        subdivisions: 3,
        radius: 1.0,
    });
    mesh_graph.compute_vertex_normals();

    // Params with an edge-length band so wide, and colliders so small, that the
    // cleanup between steps never moves a vertex: every displacement is a step.
    let max_move_dist: f32 = 0.08;
    let params = SculptParams {
        max_move_dist_squared: max_move_dist * max_move_dist,
        min_edge_length_squared: 0.0,
        max_edge_length_squared: 100.0,
        max_thickness_half: 1e-6,
        max_thickness_squared: 4e-12,
    };

    let hit = Ray {
        origin: Vec3::new(5.0, 0.0, 0.0),
        direction: Vec3::NEG_X,
    }
    .cast_ray_and_get_face_id(&mesh_graph)
    .unwrap();

    let mut translate = TranslateDeformation::new();
    translate.on_pointer_down(hit);
    translate.on_pointer_move(&mesh_graph, Vec3::X * 0.1, Some(hit));

    let selector = Recording {
        inner: DistanceWithFalloff::sphere(1.0, 0.5, SMOOTH_FALLOFF),
        snapshots: RefCell::default(),
    };
    let before: Vec<Vec3> = mesh_graph.positions.values().copied().collect();
    let mut topology_manager = TopologyManager::new(&mesh_graph, params);
    // The total movement is 0.1 * 4 = 0.4, five times max_move_dist.
    translate.apply(
        &mut mesh_graph,
        &selector,
        4.0,
        params,
        &mut topology_manager,
    );

    let snapshots = selector.snapshots.into_inner();
    for pair in snapshots.windows(2) {
        let earlier: crate::hash::HashMap<_, _> = pair[0].iter().copied().collect();
        let step = pair[1]
            .iter()
            .filter_map(|(v, p)| earlier.get(v).map(|q| p.distance(*q)))
            .fold(0.0f32, f32::max);
        assert!(
            step <= max_move_dist * 1.0001,
            "a step moved a vertex by {step}, more than max_move_dist {max_move_dist}"
        );
    }

    // And the steps add up to the whole movement.
    let moved = mesh_graph
        .positions
        .values()
        .zip(&before)
        .map(|(p, q)| p.distance(*q))
        .fold(0.0f32, f32::max);
    assert!((moved - 0.4).abs() < 1e-4, "moved {moved}, expected 0.4");
}

/// `ErodeDilateDeformation` moves `normal * amount * weight * strength`, so its
/// step bound has to scale with `strength²`.
#[test]
fn erode_dilate_max_movement_scales_with_strength_squared() {
    use crate::deformation::{DeformationField, ErodeDilateDeformation};
    use crate::ray::FaceIntersection;
    use crate::selectors::{DistanceWithFalloff, SMOOTH_FALLOFF};
    use mesh_graph::primitives::IcoSphere;

    let mesh_graph = MeshGraph::from(IcoSphere {
        subdivisions: 1,
        radius: 1.0,
    });
    let face = *mesh_graph.faces.values().next().unwrap();
    let hit = FaceIntersection {
        point: glam::Vec3::ZERO,
        face,
        toi: 0.0,
    };
    let selector = DistanceWithFalloff::sphere(0.3, 0.2, SMOOTH_FALLOFF);
    let erode = ErodeDilateDeformation::new(0.1);

    for strength in [1.0f32, 2.0, -3.0] {
        let bound = erode.max_movement_squared(&mesh_graph, &selector, strength, &hit);
        let expected = 0.01 * strength * strength;
        assert!(
            (bound - expected).abs() < 1e-7,
            "strength {strength}: got {bound}, expected {expected}"
        );
    }
}

/// Two arms of one strip, folded so they run 0.1 apart. Every vertex of the other arm is
/// 0.1 away in space and ~1 along the surface, so a selector that only knows Euclidean
/// distance reaches across the gap while a geodesic one must not.
#[test]
fn geodesic_selection_does_not_cross_a_gap() {
    use crate::ray::Ray;
    use crate::selectors::{
        DistanceWithFalloff, GeodesicWithFalloff, MeshSelector, SMOOTH_FALLOFF,
    };
    use glam::Vec3;

    const GAP: f32 = 0.1;
    const ARM: f32 = 2.0;
    const WIDTH: f32 = 1.0;
    const STEPS: usize = 41;
    const ACROSS: usize = 8;

    // The strip's centre line: out along z = 0, up over the fold, back along z = GAP.
    let path = |s: f32| -> (f32, f32) {
        if s <= ARM {
            (s, 0.0)
        } else if s <= ARM + GAP {
            (ARM, s - ARM)
        } else {
            (ARM - (s - ARM - GAP), GAP)
        }
    };

    let mut soup = Vec::new();
    let point = |i: usize, j: usize| {
        let (x, z) = path(0.1 * i as f32);
        Vec3::new(x, WIDTH * j as f32 / ACROSS as f32, z)
    };
    for i in 0..STEPS {
        for j in 0..ACROSS {
            soup.extend([point(i, j), point(i + 1, j), point(i + 1, j + 1)]);
            soup.extend([point(i, j), point(i + 1, j + 1), point(i, j + 1)]);
        }
    }

    let mesh_graph = MeshGraph::triangles(&soup).expect("the folded strip must build a mesh graph");
    // Aim at the outer arm, away from the fold.
    let hit = Ray {
        origin: Vec3::new(1.5, 0.5, 5.0),
        direction: Vec3::NEG_Z,
    }
    .cast_ray_and_get_face_id(&mesh_graph)
    .expect("the ray should hit the outer arm");
    assert!(
        (hit.point.z - GAP).abs() < 1e-4,
        "the ray should hit the outer arm at z = {GAP}, got {:?}",
        hit.point
    );

    let geodesic = GeodesicWithFalloff::sphere(0.3, 0.2, SMOOTH_FALLOFF).select(&mesh_graph, &hit);
    assert!(
        !geodesic.vertex_to_weight.is_empty(),
        "the geodesic selection must not be empty"
    );
    for v_id in geodesic.vertex_to_weight.keys() {
        let z = mesh_graph
            .positions
            .get(*v_id)
            .expect("selected vertex must be live")
            .z;
        assert!(
            z > GAP - 1e-4,
            "geodesic selection crossed the gap: vertex {v_id:?} at z = {z}"
        );
    }

    // The same sphere, measured in space instead of along the surface, does reach across,
    // so this fixture would catch a selector that leaked through the gap.
    let euclidean = DistanceWithFalloff::sphere(0.3, 0.2, SMOOTH_FALLOFF).select(&mesh_graph, &hit);
    assert!(
        euclidean
            .vertex_to_weight
            .keys()
            .any(|v_id| mesh_graph.positions.get(*v_id).is_some_and(|p| p.z < 0.05)),
        "the fixture is not discriminating: the Euclidean selector did not reach the other arm"
    );
}

/// The incremental collider sync must leave exactly the state the whole-mesh one does.
///
/// `sync_mesh_graph` visits only the vertices an op reported changing. A vertex it misses keeps
/// a collider at its old position, and the collision step then sees a surface that is not the
/// mesh's - which is how a weld ends up fusing the wrong pair. The check is the whole-mesh
/// answer: every live vertex's collider sits at its vertex's position, and no collider names a
/// vertex that is gone.
fn assert_colliders_match_mesh(
    mesh_graph: &MeshGraph,
    topology_manager: &crate::deformation::TopologyManager,
) {
    for (vertex_id, &position) in mesh_graph.positions.iter() {
        let handle = topology_manager
            .vertex_id_to_collider_handle
            .get(&vertex_id)
            .unwrap_or_else(|| panic!("no collider for live vertex {vertex_id:?}"));
        let collider = &topology_manager.collider_set[*handle];
        assert_eq!(
            collider.translation(),
            position,
            "collider of {vertex_id:?} is at {:?}, vertex at {position:?}",
            collider.translation()
        );
    }
    for &vertex_id in topology_manager.vertex_id_to_collider_handle.keys() {
        assert!(
            mesh_graph.vertices.contains_key(vertex_id),
            "collider left behind for dead vertex {vertex_id:?}"
        );
    }
}

/// A stroke reports what it moved (`Change::Local`), so the sync only visits those - and the
/// collider state still matches the mesh exactly, which is the invariant the collision step and
/// therefore every weld depends on.
#[test]
fn deform_keeps_colliders_on_the_mesh() {
    use crate::deformation::{Change, TopologyManager, cleanup_mesh};
    use glam::Vec3;
    use mesh_graph::primitives::IcoSphere;

    for (label, change_is_local) in [("local", true), ("wide", false)] {
        let mut mesh_graph = MeshGraph::from(IcoSphere {
            subdivisions: 3,
            radius: 1.0,
        });
        mesh_graph.compute_vertex_normals();
        mesh_graph.rebuild_bvh();
        let params = SculptParams::from_mesh_graph_with_factor(&mesh_graph, 0.1, 1.5);
        let mut topology_manager = TopologyManager::new(&mesh_graph, params);

        // A stroke: pull a patch of vertices inwards, which is what makes edges short.
        let moved: Vec<_> = mesh_graph.vertices.keys().take(40).collect();
        for &vertex_id in &moved {
            mesh_graph.positions[vertex_id] += Vec3::new(0.0, 0.0, -0.15);
        }

        let change = if change_is_local {
            Change::Local(&moved)
        } else {
            Change::Wide(&moved)
        };
        cleanup_mesh(
            &mut mesh_graph,
            &params,
            &mut topology_manager,
            true,
            change,
        );

        assert_colliders_match_mesh(&mesh_graph, &topology_manager);
        assert!(
            !topology_manager.vertex_id_to_collider_handle.is_empty(),
            "[{label}] no colliders at all - the fixture is vacuous"
        );
    }
}

/// Strikes of a brush must not degrade the edge-length band, stroke after stroke.
///
/// The cleanup seeds its passes where the stroke worked. Two things can leave an edge out of
/// band without any later pass looking at it: a split that creates a short edge (the
/// subdivision's own doing), and a whole-mesh skip that was granted when the last cleanup said
/// "in band". Before the seeded passes, the pre-stroke whole-mesh pass picked both up one stroke
/// later; with them, nothing did.
#[test]
fn many_strokes_keep_the_edge_length_band() {
    use crate::deformation::{DeformationField, ErodeDilateDeformation, TopologyManager};
    use crate::ray::Ray;
    use crate::selectors::{DistanceWithFalloff, SMOOTH_FALLOFF};
    use glam::Vec3;
    use mesh_graph::primitives::IcoSphere;

    let mut mesh_graph = MeshGraph::from(IcoSphere {
        subdivisions: 4,
        radius: 1.0,
    });
    mesh_graph.compute_vertex_normals();
    let params = SculptParams::from_mesh_graph(&mesh_graph, 0.0);
    let mut topology_manager = TopologyManager::new(&mesh_graph, params);

    let min_sqr = params.min_edge_length_squared;
    let out_of_band = |mesh_graph: &MeshGraph| -> usize {
        let mut short = 0;
        for (he_id, he) in mesh_graph.halfedges.iter() {
            if let Some(twin_id) = he.twin
                && he_id < twin_id
                && he.length_squared(mesh_graph) < min_sqr
            {
                short += 1;
            }
        }
        short
    };

    // Deterministic "random" directions, so a failure is reproducible.
    let mut state = 0x9e3779b97f4a7c15u64;
    let mut next = || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        state
    };

    let strokes = 150;
    // After every stroke: how many short edges a whole-mesh pass could still fix (`missed`), and
    // how many short edges the mesh holds in total (`short_now`, bounded - no pile-up means this
    // stays flat instead of climbing stroke after stroke).
    //
    // A cleanup may leave work behind - two passes cannot settle a mesh - but it may not leave it
    // behind *and* report `edges_in_band`, because that is what skips the whole-mesh pass before
    // the next stroke.
    let mut unmet = 0usize;
    let mut worst = 0usize;
    for stroke in 0..strokes {
        let direction = {
            let a = (next() % 10_000) as f32 / 10_000.0 * std::f32::consts::TAU;
            let b = (next() % 10_000) as f32 / 10_000.0 * std::f32::consts::PI;
            Vec3::new(a.cos() * b.sin(), a.sin() * b.sin(), b.cos())
        };
        mesh_graph.refit_bvh();
        let Some(hit) = (Ray {
            origin: direction * 5.0,
            direction: -direction,
        })
        .cast_ray_and_get_face_id(&mesh_graph) else {
            continue;
        };

        let strength = if stroke % 2 == 0 { 0.6 } else { -0.6 };
        let mut field = ErodeDilateDeformation::new(strength);
        field.on_pointer_move(&mesh_graph, Vec3::ZERO, Some(hit));
        field.apply(
            &mut mesh_graph,
            &DistanceWithFalloff::sphere(0.3, 0.15, SMOOTH_FALLOFF),
            1.0,
            params,
            &mut topology_manager,
        );

        // What this stroke's cleanup left behind that a whole-mesh pass could still fix.
        // Measured on a copy, so the trajectory is unaffected: a pass that only looked at the
        // stroke's region would show up here as edges it never went back to.
        let short_now = out_of_band(&mesh_graph);
        let mut probe_mesh = mesh_graph.clone();
        let mut probe_manager = TopologyManager::new(&probe_mesh, params);
        crate::deformation::cleanup_mesh(
            &mut probe_mesh,
            &params,
            &mut probe_manager,
            false,
            crate::deformation::Change::Unknown,
        );
        let missed = short_now.saturating_sub(out_of_band(&probe_mesh));
        unmet += usize::from(missed > 0 && topology_manager.edges_in_band());
        worst = worst.max(short_now);
        assert!(
            mesh_graph.vertices.len() > 100,
            "stroke {stroke} destroyed the mesh"
        );
    }

    // Mostly zero. The few that get through are the protection window: the cleanup refuses to
    // collapse geometry it has just created, while the probe's whole-mesh pass - a fresh
    // manager, nothing protected - does not. With the skip granted on a region-only cleanup
    // instead (as reviewed), every one of the 150 strokes lands here.
    assert!(
        unmet <= 5,
        "{unmet} strokes left short edges for a whole-mesh pass while reporting in band"
    );
    // Not "no short edges" - two passes never leave a mesh perfectly in band, and the strokes
    // themselves get bigger as the mesh deforms. What must not happen is a climb: with the
    // passes looking only where the stroke worked and the skip granted anyway, this ends at
    // 119 instead of 35 before the perf commits.
    let at_end = out_of_band(&mesh_graph);
    assert!(
        worst <= 120 && at_end <= 60,
        "the band degrades stroke after stroke: peak {worst}, {at_end} short edges at the end"
    );
}

/// A pass seeded where the caller worked may not claim more than it measured.
///
/// Splitting a long edge creates edges of its own - the halves and the spokes to the opposite
/// corners - and one of those can be shorter than the minimum. The collapse for the stroke has
/// already run by then, so unless the two passes hand the region back to each other, the short
/// edges it made survive until something else measures them, and the cleanup reports "in band"
/// in the meantime.
#[test]
fn a_seeded_cleanup_leaves_its_region_in_band() {
    use crate::deformation::TopologyManager;
    use mesh_graph::primitives::IcoSphere;

    let mut mesh_graph = MeshGraph::from(IcoSphere {
        subdivisions: 3,
        radius: 1.0,
    });
    let params = SculptParams::from_mesh_graph(&mesh_graph, 0.0);
    let mut topology_manager = TopologyManager::new(&mesh_graph, params);
    let short = |mesh_graph: &MeshGraph, min_sqr: f32| {
        mesh_graph
            .halfedges
            .iter()
            .filter(|(he_id, he)| {
                he.twin.is_some_and(|twin_id| {
                    *he_id < twin_id && he.length_squared(mesh_graph) < min_sqr
                })
            })
            .count()
    };

    // One vertex pulled out of the surface: long edges all around it, which the stroke's
    // subdivision splits.
    let ids: Vec<_> = mesh_graph.vertices.keys().collect();
    let stretched = ids[0];
    let moved = vec![stretched];
    mesh_graph.positions[stretched] *= 2.0;

    let outcome = crate::deformation::cleanup_mesh(
        &mut mesh_graph,
        &params,
        &mut topology_manager,
        false,
        crate::deformation::Change::Local(&moved),
    );
    let after = short(&mesh_graph, params.min_edge_length_squared);

    // What a whole-mesh pass would still find: none of it may be left behind by the region.
    let mut probe_mesh = mesh_graph.clone();
    let mut probe_manager = TopologyManager::new(&probe_mesh, params);
    crate::deformation::cleanup_mesh(
        &mut probe_mesh,
        &params,
        &mut probe_manager,
        false,
        crate::deformation::Change::Unknown,
    );
    let missed = after.saturating_sub(short(&probe_mesh, params.min_edge_length_squared));
    // Either it left nothing for a whole-mesh pass, or it says so - and then `apply` will run
    // that pass before the next stroke. What it may not do is leave them *and* report
    // `edges_in_band`, because that is what skips the pass that would have fixed them.
    assert!(
        missed == 0 || !topology_manager.edges_in_band(),
        "{missed} of {after} short edges were left for a whole-mesh pass, and the cleanup \
         reported in band ({outcome:?})"
    );
}
