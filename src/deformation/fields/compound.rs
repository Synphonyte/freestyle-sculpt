use glam::Vec3;
use mesh_graph::{MeshGraph, VertexId};

use crate::{deformation::DeformationField, ray::FaceIntersection, selectors::MeshSelector};

/// A [`DeformationField`] that applies the sum of several other fields.
///
/// The contained fields are independent: each keeps its own pointer state, and the
/// compound only forwards the pointer events to all of them and adds up what they
/// report.
///
/// What the compound reports is derived from its fields:
///
/// - [`vertex_movement`](DeformationField::vertex_movement) is the sum of the
///   fields' movements, so fields moving a vertex along its normal by `0.1` and
///   `-0.05` move it by `0.05`.
/// - [`intersection`](DeformationField::intersection) is the first field's
///   intersection. Every field receives the same pointer, so this is only a choice
///   of which copy to hand back.
/// - [`max_movement_squared`](DeformationField::max_movement_squared) is the square
///   of the sum of the fields' square roots. By the triangle inequality that bounds
///   the summed movement, which is what the step count in
///   [`DeformationField::apply`] needs, but it can exceed the exact maximum of the
///   sum.
/// - [`allow_topology_change`](DeformationField::allow_topology_change) keeps the
///   trait's default of `true`; it does not combine the fields' answers.
///
/// `C` is the number of fields and is fixed at compile time; see
/// [`Self::new`].
///
/// # Example
///
/// A dilating and an eroding field sum to a net dilate:
///
/// ```
/// use freestyle_sculpt::deformation::{
///     CompoundDeformation, DeformationField, ErodeDilateDeformation,
/// };
/// use freestyle_sculpt::ray::FaceIntersection;
/// use glam::Vec3;
/// use mesh_graph::{MeshGraph, primitives::IcoSphere};
///
/// let mut mesh = MeshGraph::from(IcoSphere {
///     subdivisions: 2,
///     radius: 1.0,
/// });
/// mesh.compute_vertex_normals();
///
/// let vertex = mesh.vertices.keys().next().unwrap();
/// let position = *mesh.positions.get(vertex).unwrap();
/// let face = FaceIntersection {
///     point: position,
///     face: *mesh.faces.values().next().unwrap(),
///     toi: 0.0,
/// };
///
/// let fields: [Box<dyn DeformationField>; 2] = [
///     Box::new(ErodeDilateDeformation::new(0.1)),
///     Box::new(ErodeDilateDeformation::new(-0.05)),
/// ];
/// let mut compound = CompoundDeformation::new(fields);
///
/// assert!(compound.on_pointer_move(&mesh, Vec3::ZERO, Some(face)));
///
/// // `0.1 + (-0.05)` along the vertex normal.
/// let normal = *mesh.vertex_normals.as_ref().unwrap().get(vertex).unwrap();
/// let movement = compound.vertex_movement(vertex, position, &mesh);
/// assert!((movement - normal * 0.05).length() < 1e-6);
/// ```
pub struct CompoundDeformation<const C: usize> {
    fields: [Box<dyn DeformationField>; C],
}

impl<const C: usize> CompoundDeformation<C> {
    /// Creates a compound field out of exactly `C` fields.
    ///
    /// `C` must not be zero: an empty compound has no movement, no intersection and
    /// nothing to forward to, so it is rejected at compile time.
    ///
    /// ```compile_fail,E0080
    /// use freestyle_sculpt::deformation::{CompoundDeformation, DeformationField};
    ///
    /// let fields: [Box<dyn DeformationField>; 0] = [];
    /// let empty = CompoundDeformation::new(fields);
    /// ```
    pub fn new(fields: [Box<dyn DeformationField>; C]) -> Self {
        const {
            assert!(
                C > 0,
                "CompoundDeformation requires at least one deformation field"
            )
        };
        CompoundDeformation { fields }
    }
}

impl<const C: usize> DeformationField for CompoundDeformation<C> {
    fn vertex_movement(&self, vertex: VertexId, position: Vec3, mesh_graph: &MeshGraph) -> Vec3 {
        let mut movement = Vec3::ZERO;

        for field in &self.fields {
            movement += field.vertex_movement(vertex, position, mesh_graph);
        }

        movement
    }

    #[inline(always)]
    fn intersection(&self) -> Option<&FaceIntersection> {
        // the other fields should yield the same intersections. For performance,
        // we only use the first field's intersection.
        self.fields[0].intersection()
    }

    fn update_intersection(&mut self, mesh_graph: &MeshGraph) {
        for field in &mut self.fields {
            field.update_intersection(mesh_graph);
        }
    }

    fn on_pointer_down(&mut self, face_intersection: FaceIntersection) {
        for field in &mut self.fields {
            field.on_pointer_down(face_intersection);
        }
    }

    fn on_pointer_move(
        &mut self,
        mesh_graph: &MeshGraph,
        pointer_translation: Vec3,
        face_intersection: Option<FaceIntersection>,
    ) -> bool {
        let mut compound_result = false;

        for field in &mut self.fields {
            let field_result =
                field.on_pointer_move(mesh_graph, pointer_translation, face_intersection);

            compound_result = compound_result || field_result;
        }

        compound_result
    }

    fn max_movement_squared(
        &self,
        mesh_graph: &MeshGraph,
        selector: &dyn MeshSelector,
        strength: f32,
        intersection: &FaceIntersection,
    ) -> f32 {
        let mut movement = 0.0;

        for field in &self.fields {
            movement += field
                .max_movement_squared(mesh_graph, selector, strength, intersection)
                .sqrt()
        }

        movement * movement
    }
}
