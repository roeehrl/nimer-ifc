//! 4x4 affine transformations, hierarchical `IfcLocalPlacement` chains,
//! `IfcAxis2Placement3D`/`2D`, `IfcCartesianTransformationOperator3D`,
//! and georeference `survey_offset` extraction.

use crate::step::StepGraph;
use crate::units::UnitContext;
use std::collections::HashSet;

/// Double-precision 4x4 affine matrix in row-major order (`m[row][col]`).
/// Translations are always stored in canonical metres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mat4 {
    pub m: [[f64; 4]; 4],
}

impl Default for Mat4 {
    fn default() -> Self {
        Self::identity()
    }
}

impl Mat4 {
    pub const fn identity() -> Self {
        Self {
            m: [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    pub fn from_axes_and_origin(x: [f64; 3], y: [f64; 3], z: [f64; 3], origin: [f64; 3]) -> Self {
        Self {
            m: [
                [x[0], y[0], z[0], origin[0]],
                [x[1], y[1], z[1], origin[1]],
                [x[2], y[2], z[2], origin[2]],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    pub fn from_translation(t: [f64; 3]) -> Self {
        Self {
            m: [
                [1.0, 0.0, 0.0, t[0]],
                [0.0, 1.0, 0.0, t[1]],
                [0.0, 0.0, 1.0, t[2]],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    pub fn translation(&self) -> [f64; 3] {
        [self.m[0][3], self.m[1][3], self.m[2][3]]
    }

    pub fn x_axis(&self) -> [f64; 3] {
        [self.m[0][0], self.m[1][0], self.m[2][0]]
    }

    pub fn y_axis(&self) -> [f64; 3] {
        [self.m[0][1], self.m[1][1], self.m[2][1]]
    }

    pub fn z_axis(&self) -> [f64; 3] {
        [self.m[0][2], self.m[1][2], self.m[2][2]]
    }

    pub fn mul(&self, rhs: &Mat4) -> Mat4 {
        let mut out = [[0.0; 4]; 4];
        for r in 0..4 {
            for c in 0..4 {
                out[r][c] = self.m[r][0] * rhs.m[0][c]
                    + self.m[r][1] * rhs.m[1][c]
                    + self.m[r][2] * rhs.m[2][c]
                    + self.m[r][3] * rhs.m[3][c];
            }
        }
        Mat4 { m: out }
    }

    pub fn transform_point(&self, p: [f64; 3]) -> [f64; 3] {
        [
            self.m[0][0] * p[0] + self.m[0][1] * p[1] + self.m[0][2] * p[2] + self.m[0][3],
            self.m[1][0] * p[0] + self.m[1][1] * p[1] + self.m[1][2] * p[2] + self.m[1][3],
            self.m[2][0] * p[0] + self.m[2][1] * p[1] + self.m[2][2] * p[2] + self.m[2][3],
        ]
    }

    pub fn transform_point2(&self, p: [f64; 2]) -> [f64; 3] {
        self.transform_point([p[0], p[1], 0.0])
    }

    pub fn transform_dir(&self, d: [f64; 3]) -> [f64; 3] {
        normalize3([
            self.m[0][0] * d[0] + self.m[0][1] * d[1] + self.m[0][2] * d[2],
            self.m[1][0] * d[0] + self.m[1][1] * d[1] + self.m[1][2] * d[2],
            self.m[2][0] * d[0] + self.m[2][1] * d[1] + self.m[2][2] * d[2],
        ])
    }

    /// Transform a surface normal by the inverse-transpose of the upper-left 3x3 matrix.
    /// Correct under rigid motion, non-uniform scaling, and mirroring (`det < 0`).
    pub fn transform_normal(&self, n: [f64; 3]) -> [f64; 3] {
        let a = &self.m;
        let c00 = a[1][1] * a[2][2] - a[1][2] * a[2][1];
        let c01 = -(a[1][0] * a[2][2] - a[1][2] * a[2][0]);
        let c02 = a[1][0] * a[2][1] - a[1][1] * a[2][0];
        let c10 = -(a[0][1] * a[2][2] - a[0][2] * a[2][1]);
        let c11 = a[0][0] * a[2][2] - a[0][2] * a[2][0];
        let c12 = -(a[0][0] * a[2][1] - a[0][1] * a[2][0]);
        let c20 = a[0][1] * a[1][2] - a[0][2] * a[1][1];
        let c21 = -(a[0][0] * a[1][2] - a[0][2] * a[1][0]);
        let c22 = a[0][0] * a[1][1] - a[0][1] * a[1][0];
        let det = a[0][0] * c00 + a[0][1] * c01 + a[0][2] * c02;
        if det.abs() < 1e-14 {
            return self.transform_dir(n);
        }
        // Cofactor matrix IS det * (A^-1)^T; multiply by sign(det) so normal direction stays consistent
        // for mirrored transforms (the caller also reverses triangle winding when det < 0).
        let sign = if det < 0.0 { -1.0 } else { 1.0 };
        normalize3([
            sign * (c00 * n[0] + c01 * n[1] + c02 * n[2]),
            sign * (c10 * n[0] + c11 * n[1] + c12 * n[2]),
            sign * (c20 * n[0] + c21 * n[1] + c22 * n[2]),
        ])
    }

    /// Invert an affine rigid/scaled 3D matrix (falls back to identity if singular).
    pub fn inverse(&self) -> Mat4 {
        let a = [
            [self.m[0][0], self.m[0][1], self.m[0][2]],
            [self.m[1][0], self.m[1][1], self.m[1][2]],
            [self.m[2][0], self.m[2][1], self.m[2][2]],
        ];
        let c00 = a[1][1] * a[2][2] - a[1][2] * a[2][1];
        let c01 = -(a[1][0] * a[2][2] - a[1][2] * a[2][0]);
        let c02 = a[1][0] * a[2][1] - a[1][1] * a[2][0];

        let det = a[0][0] * c00 + a[0][1] * c01 + a[0][2] * c02;
        if det.abs() < 1e-14 {
            return Mat4::identity();
        }
        let inv_det = 1.0 / det;

        let c10 = -(a[0][1] * a[2][2] - a[0][2] * a[2][1]);
        let c11 = a[0][0] * a[2][2] - a[0][2] * a[2][0];
        let c12 = -(a[0][0] * a[2][1] - a[0][1] * a[2][0]);

        let c20 = a[0][1] * a[1][2] - a[0][2] * a[1][1];
        let c21 = -(a[0][0] * a[1][2] - a[0][2] * a[1][0]);
        let c22 = a[0][0] * a[1][1] - a[0][1] * a[1][0];

        let inv_r = [
            [c00 * inv_det, c10 * inv_det, c20 * inv_det],
            [c01 * inv_det, c11 * inv_det, c21 * inv_det],
            [c02 * inv_det, c12 * inv_det, c22 * inv_det],
        ];
        let t = self.translation();
        let inv_t = [
            -(inv_r[0][0] * t[0] + inv_r[0][1] * t[1] + inv_r[0][2] * t[2]),
            -(inv_r[1][0] * t[0] + inv_r[1][1] * t[1] + inv_r[1][2] * t[2]),
            -(inv_r[2][0] * t[0] + inv_r[2][1] * t[1] + inv_r[2][2] * t[2]),
        ];

        Mat4 {
            m: [
                [inv_r[0][0], inv_r[0][1], inv_r[0][2], inv_t[0]],
                [inv_r[1][0], inv_r[1][1], inv_r[1][2], inv_t[1]],
                [inv_r[2][0], inv_r[2][1], inv_r[2][2], inv_t[2]],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    pub fn determinant3(&self) -> f64 {
        let a = &self.m;
        a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
            - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
            + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0])
    }
}

pub fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

pub fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

pub fn scale3(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

pub fn normalize3(v: [f64; 3]) -> [f64; 3] {
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if len > 1e-12 {
        [v[0] / len, v[1] / len, v[2] / len]
    } else {
        [0.0, 0.0, 0.0]
    }
}

/// Read an `IfcCartesianPoint` scaled into canonical metres.
pub fn read_cartesian_point3(graph: &StepGraph, id: u64, units: &UnitContext) -> Option<[f64; 3]> {
    let ent = graph.get(id)?;
    if ent.entity_type != "IFCCARTESIANPOINT" {
        return None;
    }
    let coords = ent.arg(0)?.as_f64_list()?;
    let x = coords.first().copied().unwrap_or(0.0) * units.length_to_m;
    let y = coords.get(1).copied().unwrap_or(0.0) * units.length_to_m;
    let z = coords.get(2).copied().unwrap_or(0.0) * units.length_to_m;
    Some([x, y, z])
}

/// Read an `IfcCartesianPoint` as 2D `[x, y]` in canonical metres.
pub fn read_cartesian_point2(graph: &StepGraph, id: u64, units: &UnitContext) -> Option<[f64; 2]> {
    let p = read_cartesian_point3(graph, id, units)?;
    Some([p[0], p[1]])
}

/// Read an `IfcDirection` as a normalized 3D unit vector (dimensionless).
pub fn read_direction3(graph: &StepGraph, id: u64) -> Option<[f64; 3]> {
    let ent = graph.get(id)?;
    if ent.entity_type != "IFCDIRECTION" {
        return None;
    }
    let ratios = ent.arg(0)?.as_f64_list()?;
    let x = ratios.first().copied().unwrap_or(0.0);
    let y = ratios.get(1).copied().unwrap_or(0.0);
    let z = ratios.get(2).copied().unwrap_or(0.0);
    let n = normalize3([x, y, z]);
    if n == [0.0, 0.0, 0.0] {
        None
    } else {
        Some(n)
    }
}

/// Build an orthonormal 3D coordinate system per ISO 10303-42 `IfcBuildAxes`.
pub fn build_axes_3d(
    axis_z: Option<[f64; 3]>,
    ref_dir_x: Option<[f64; 3]>,
) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let z = axis_z
        .map(normalize3)
        .filter(|v| *v != [0.0, 0.0, 0.0])
        .unwrap_or([0.0, 0.0, 1.0]);
    let mut rx = ref_dir_x
        .map(normalize3)
        .filter(|v| *v != [0.0, 0.0, 0.0])
        .unwrap_or([1.0, 0.0, 0.0]);

    // If ref_dir_x is nearly collinear with z, pick a perpendicular fallback
    if dot3(rx, z).abs() > 0.999_999 {
        rx = if z[0].abs() < 0.9 {
            [1.0, 0.0, 0.0]
        } else {
            [0.0, 1.0, 0.0]
        };
    }

    let proj = dot3(rx, z);
    let x = normalize3(sub3(rx, scale3(z, proj)));
    let y = normalize3(cross3(z, x));
    (x, y, z)
}

/// Resolve `IfcAxis2Placement3D` or `IfcAxis2Placement2D` into a 4x4 transform matrix.
pub fn resolve_axis2_placement(graph: &StepGraph, id: u64, units: &UnitContext) -> Mat4 {
    let Some(ent) = graph.get(id) else {
        return Mat4::identity();
    };
    match ent.entity_type.as_str() {
        "IFCAXIS2PLACEMENT3D" => {
            let origin = ent
                .arg(0)
                .and_then(|v| v.as_ref())
                .and_then(|pid| read_cartesian_point3(graph, pid, units))
                .unwrap_or([0.0, 0.0, 0.0]);
            let axis_z = ent
                .arg(1)
                .and_then(|v| v.as_ref())
                .and_then(|did| read_direction3(graph, did));
            let ref_x = ent
                .arg(2)
                .and_then(|v| v.as_ref())
                .and_then(|did| read_direction3(graph, did));
            let (x, y, z) = build_axes_3d(axis_z, ref_x);
            Mat4::from_axes_and_origin(x, y, z, origin)
        }
        "IFCAXIS2PLACEMENT2D" => {
            let origin = ent
                .arg(0)
                .and_then(|v| v.as_ref())
                .and_then(|pid| read_cartesian_point2(graph, pid, units))
                .unwrap_or([0.0, 0.0]);
            let ref_x = ent
                .arg(1)
                .and_then(|v| v.as_ref())
                .and_then(|did| read_direction3(graph, did))
                .map(|d| normalize3([d[0], d[1], 0.0]))
                .filter(|d| *d != [0.0, 0.0, 0.0])
                .unwrap_or([1.0, 0.0, 0.0]);
            let y = [-ref_x[1], ref_x[0], 0.0];
            Mat4::from_axes_and_origin(ref_x, y, [0.0, 0.0, 1.0], [origin[0], origin[1], 0.0])
        }
        _ => Mat4::identity(),
    }
}

/// Resolve an `IfcLocalPlacement` (or direct `IfcAxis2Placement*`) chain into a world 4x4 matrix,
/// guarding against cyclic `PlacementRelTo` references.
pub fn resolve_local_placement(
    graph: &StepGraph,
    placement_id: Option<u64>,
    units: &UnitContext,
) -> Mat4 {
    let Some(start_id) = placement_id else {
        return Mat4::identity();
    };
    let mut visited = HashSet::new();
    resolve_placement_inner(graph, start_id, units, &mut visited)
}

fn resolve_placement_inner(
    graph: &StepGraph,
    id: u64,
    units: &UnitContext,
    visited: &mut HashSet<u64>,
) -> Mat4 {
    if !visited.insert(id) {
        return Mat4::identity();
    }
    let Some(ent) = graph.get(id) else {
        return Mat4::identity();
    };
    match ent.entity_type.as_str() {
        "IFCLOCALPLACEMENT" => {
            let parent = ent
                .arg(0)
                .and_then(|v| v.as_ref())
                .map(|pid| resolve_placement_inner(graph, pid, units, visited))
                .unwrap_or_else(Mat4::identity);
            let local = ent
                .arg(1)
                .and_then(|v| v.as_ref())
                .map(|aid| resolve_axis2_placement(graph, aid, units))
                .unwrap_or_else(Mat4::identity);
            parent.mul(&local)
        }
        "IFCAXIS2PLACEMENT3D" | "IFCAXIS2PLACEMENT2D" => resolve_axis2_placement(graph, id, units),
        _ => Mat4::identity(),
    }
}

/// Resolve `IfcCartesianTransformationOperator3D` / `3DnonUniform` / `2D` used by `IfcMappedItem`.
pub fn resolve_cartesian_transform_operator(
    graph: &StepGraph,
    id: u64,
    units: &UnitContext,
) -> Mat4 {
    let Some(ent) = graph.get(id) else {
        return Mat4::identity();
    };
    match ent.entity_type.as_str() {
        "IFCCARTESIANTRANSFORMATIONOPERATOR3D"
        | "IFCCARTESIANTRANSFORMATIONOPERATOR3DNONUNIFORM" => {
            // Args: Axis1(0), Axis2(1), LocalOrigin(2), Scale(3), Axis3(4), [Scale2(5), Scale3(6)]
            let axis1 = ent
                .arg(0)
                .and_then(|v| v.as_ref())
                .and_then(|did| read_direction3(graph, did));
            let axis2 = ent
                .arg(1)
                .and_then(|v| v.as_ref())
                .and_then(|did| read_direction3(graph, did));
            let origin = ent
                .arg(2)
                .and_then(|v| v.as_ref())
                .and_then(|pid| read_cartesian_point3(graph, pid, units))
                .unwrap_or([0.0, 0.0, 0.0]);
            let s1 = ent.arg(3).and_then(|v| v.as_f64()).unwrap_or(1.0);
            let axis3 = ent
                .arg(4)
                .and_then(|v| v.as_ref())
                .and_then(|did| read_direction3(graph, did));
            let s2 = ent.arg(5).and_then(|v| v.as_f64()).unwrap_or(s1);
            let s3 = ent.arg(6).and_then(|v| v.as_f64()).unwrap_or(s1);

            let (mut x, mut y, z) = build_axes_3d(axis3, axis1);
            if let Some(a2) = axis2 {
                // Honour mirrored handedness if Axis2 points opposite to cross(z, x)
                if dot3(a2, y) < 0.0 {
                    y = scale3(y, -1.0);
                }
            }
            x = scale3(x, s1);
            y = scale3(y, s2);
            let zs = scale3(z, s3);
            Mat4::from_axes_and_origin(x, y, zs, origin)
        }
        "IFCCARTESIANTRANSFORMATIONOPERATOR2D"
        | "IFCCARTESIANTRANSFORMATIONOPERATOR2DNONUNIFORM" => {
            let axis1 = ent
                .arg(0)
                .and_then(|v| v.as_ref())
                .and_then(|did| read_direction3(graph, did))
                .unwrap_or([1.0, 0.0, 0.0]);
            let axis2 = ent
                .arg(1)
                .and_then(|v| v.as_ref())
                .and_then(|did| read_direction3(graph, did));
            let origin = ent
                .arg(2)
                .and_then(|v| v.as_ref())
                .and_then(|pid| read_cartesian_point2(graph, pid, units))
                .unwrap_or([0.0, 0.0]);
            let s1 = ent.arg(3).and_then(|v| v.as_f64()).unwrap_or(1.0);
            let s2 = ent.arg(4).and_then(|v| v.as_f64()).unwrap_or(s1);
            let x_dir = normalize3([axis1[0], axis1[1], 0.0]);
            let mut y_dir = [-x_dir[1], x_dir[0], 0.0];
            if let Some(a2) = axis2 {
                if dot3([a2[0], a2[1], 0.0], y_dir) < 0.0 {
                    y_dir = scale3(y_dir, -1.0);
                }
            }
            let x = scale3(x_dir, s1);
            let y = scale3(y_dir, s2);
            Mat4::from_axes_and_origin(x, y, [0.0, 0.0, 1.0], [origin[0], origin[1], 0.0])
        }
        _ => Mat4::identity(),
    }
}

/// Extract survey georeference offset `[eastings_m, northings_m, height_m]` if present:
/// 1. `IfcMapConversion` (IFC4 / IFC4.3)
/// 2. Large `IfcSite` placement (> 10 km from local origin, e.g. Israeli ITM EPSG:2039).
///
/// Also returns whether the offset came from `IfcSite` placement (in which case world coordinates
/// of building elements should subtract it so the building sits near `(0, 0, 0)`).
pub fn extract_survey_offset(graph: &StepGraph, units: &UnitContext) -> ([f64; 3], bool) {
    if let Some(mc) = graph.entities_of_type("IFCMAPCONVERSION").next() {
        let eastings = mc.arg(2).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
        let northings = mc.arg(3).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
        let height = mc.arg(4).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
        return ([eastings, northings, height], false);
    }

    if let Some(site) = graph.entities_of_type("IFCSITE").next() {
        let site_placement = site.arg(5).and_then(|v| v.as_ref());
        let mat = resolve_local_placement(graph, site_placement, units);
        let t = mat.translation();
        if t[0].hypot(t[1]) > 10_000.0 {
            return (t, true);
        }
    }

    ([0.0, 0.0, 0.0], false)
}
