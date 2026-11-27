use glam::Vec3;
use mesh_graph::{Face, MeshGraph};

#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Ray {
    pub origin: Vec3,
    pub direction: Vec3,
}

impl Ray {
    /// Returns the point on the ray `origin + toi * direction`
    pub fn point_at(self, toi: f32) -> Vec3 {
        self.origin + toi * self.direction
    }

    /// Casts the ray and returns the face id and point of the first intersection.
    pub fn cast_ray_and_get_face_id(self, mesh_graph: &MeshGraph) -> Option<FaceIntersection> {
        let parry_ray = self.into();

        // One query: the ray cast names the triangle it hit, which is the face the brush
        // acts on. Projecting the hit point back onto the mesh was a second BVH query, and
        // it could name a different face than the ray hit (a hit on an edge shared by two
        // faces, or a sheet just behind the hit).
        let (face, hit) = mesh_graph.cast_local_ray_and_get_face(&parry_ray, f32::MAX, true)?;
        let toi = hit.time_of_impact;

        Some(FaceIntersection {
            point: parry_ray.point_at(toi),
            face,
            toi,
        })
    }
}

impl From<Ray> for parry3d::query::Ray {
    fn from(ray: Ray) -> Self {
        Self::new(ray.origin, ray.direction)
    }
}

/// Used with pointer-mesh interactions.
/// - **`point`** is the point on the mesh, that has been clicked or touched.
///   This is is usually found by ray casting.
/// - **`face`** is the face on the mesh, that has been clicked or touched.
///   This is also usually found by ray casting.
#[derive(Debug, Clone, Copy)]
pub struct FaceIntersection {
    pub point: Vec3,
    pub face: Face,
    pub toi: f32,
}
