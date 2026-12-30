//! IFC 2D profile evaluation, hole-bridging polygon triangulation, 3D solid/surface
//! tessellation (`IfcExtrudedAreaSolid`, `IfcBooleanClippingResult`, `IfcFacetedBrep`,
//! `IfcTriangulatedFaceSet`, `IfcPolygonalFaceSet`, `IfcMappedItem`), and wall opening cutouts.

use crate::model::{polygon_to_curves, Curve2, FaceSet, Mesh3D, RadialFace};
use crate::placement::{
    add3, build_axes_3d, cross3, dot3, normalize3, read_cartesian_point2, read_cartesian_point3,
    read_direction3, resolve_axis2_placement, resolve_cartesian_transform_operator, scale3, sub3,
    Mat4,
};
use crate::step::{StepEntity, StepGraph, StepValue};
use crate::units::UnitContext;
use std::f64::consts::{PI, TAU};

/// Evaluated 2D closed profile (outer boundary + optional inner void loops) in canonical metres.
#[derive(Debug, Clone, Default)]
pub struct Profile2D {
    pub outer: Vec<[f64; 2]>,
    pub holes: Vec<Vec<[f64; 2]>>,
    pub outer_curves: Vec<Curve2>,
    pub hole_curves: Vec<Vec<Curve2>>,
}

/// Extracted 2D curve chain (both exact `Curve2` segments and sampled polyline points).
#[derive(Debug, Clone, Default)]
pub struct SampledCurve2D {
    pub points: Vec<[f64; 2]>,
    pub curves: Vec<Curve2>,
}

// ============================================================================
// 2D Polygon Math & Hole-Bridging Ear-Clipping Triangulator
// ============================================================================

pub fn signed_area_2d(poly: &[[f64; 2]]) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        sum += a[0] * b[1] - b[0] * a[1];
    }
    0.5 * sum
}

pub fn clean_ring_2d(points: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let mut out: Vec<[f64; 2]> = Vec::with_capacity(points.len());
    for &p in points {
        if let Some(&last) = out.last() {
            if (p[0] - last[0]).hypot(p[1] - last[1]) < 1e-8 {
                continue;
            }
        }
        out.push(p);
    }
    if out.len() >= 2 {
        let first = out[0];
        let last = out[out.len() - 1];
        if (first[0] - last[0]).hypot(first[1] - last[1]) < 1e-8 {
            out.pop();
        }
    }
    out
}

fn orient_2d(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

fn point_in_triangle_2d(p: [f64; 2], a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> bool {
    let o1 = orient_2d(a, b, p);
    let o2 = orient_2d(b, c, p);
    let o3 = orient_2d(c, a, p);
    o1 >= -1e-11 && o2 >= -1e-11 && o3 >= -1e-11
}

pub fn point_in_polygon_2d(p: [f64; 2], poly: &[[f64; 2]]) -> bool {
    let mut inside = false;
    if poly.len() < 3 {
        return false;
    }
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        let pi = poly[i];
        let pj = poly[j];
        if ((pi[1] > p[1]) != (pj[1] > p[1]))
            && (p[0] < (pj[0] - pi[0]) * (p[1] - pi[1]) / (pj[1] - pi[1] + 1e-30) + pi[0])
        {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// Triangulate a planar 2D polygon with optional inner hole rings.
///
/// Returns `(combined_vertices_2d, triangles)` where `combined_vertices_2d` starts with the
/// cleaned outer vertices followed by cleaned hole vertices, and `triangles` indexes into it.
pub fn triangulate_polygon_with_holes(
    outer_raw: &[[f64; 2]],
    holes_raw: &[Vec<[f64; 2]>],
) -> (Vec<[f64; 2]>, Vec<[u32; 3]>) {
    let mut outer = clean_ring_2d(outer_raw);
    if outer.len() < 3 {
        return (outer, Vec::new());
    }
    if signed_area_2d(&outer) < 0.0 {
        outer.reverse();
    }

    let mut all_pts: Vec<[f64; 2]> = outer.clone();
    // Active merged ring as indices into `all_pts`
    let mut ring: Vec<u32> = (0..outer.len() as u32).collect();

    // Prepare holes (CW winding) sorted by rightmost X coordinate descending
    let mut holes_indexed: Vec<Vec<u32>> = Vec::new();
    for h_raw in holes_raw {
        let mut h = clean_ring_2d(h_raw);
        if h.len() < 3 {
            continue;
        }
        if signed_area_2d(&h) > 0.0 {
            h.reverse();
        }
        let base = all_pts.len() as u32;
        all_pts.extend_from_slice(&h);
        holes_indexed.push((0..h.len() as u32).map(|k| base + k).collect());
    }

    holes_indexed.sort_by(|a, b| {
        let max_a = a
            .iter()
            .map(|&idx| all_pts[idx as usize][0])
            .fold(f64::NEG_INFINITY, f64::max);
        let max_b = b
            .iter()
            .map(|&idx| all_pts[idx as usize][0])
            .fold(f64::NEG_INFINITY, f64::max);
        max_b
            .partial_cmp(&max_a)
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    for hole in holes_indexed {
        bridge_hole_into_ring(&all_pts, &mut ring, &hole);
    }

    let tris = ear_clip_ring(&all_pts, &ring);
    (all_pts, tris)
}

fn bridge_hole_into_ring(pts: &[[f64; 2]], ring: &mut Vec<u32>, hole: &[u32]) {
    // Find rightmost vertex in hole
    let mut hole_pos = 0usize;
    let mut max_x = f64::NEG_INFINITY;
    for (idx, &v_id) in hole.iter().enumerate() {
        let x = pts[v_id as usize][0];
        if x > max_x {
            max_x = x;
            hole_pos = idx;
        }
    }
    let m = pts[hole[hole_pos] as usize];

    // Cast horizontal ray +X from `m` to intersect `ring` edges
    let mut best_intersect_x = f64::INFINITY;
    let mut candidate_ring_pos: Option<usize> = None;

    for i in 0..ring.len() {
        let a_id = ring[i] as usize;
        let b_id = ring[(i + 1) % ring.len()] as usize;
        let a = pts[a_id];
        let b = pts[b_id];

        if (a[1] > m[1] && b[1] > m[1]) || (a[1] < m[1] && b[1] < m[1]) {
            continue;
        }
        if (b[1] - a[1]).abs() < 1e-12 {
            if (a[1] - m[1]).abs() < 1e-9 && a[0].max(b[0]) >= m[0] - 1e-9 {
                let rx = a[0].min(b[0]).max(m[0]);
                if rx < best_intersect_x {
                    best_intersect_x = rx;
                    candidate_ring_pos = Some(if a[0] >= b[0] {
                        i
                    } else {
                        (i + 1) % ring.len()
                    });
                }
            }
            continue;
        }
        let t = (m[1] - a[1]) / (b[1] - a[1]);
        if (-1e-9..=1.0 + 1e-9).contains(&t) {
            let ix = a[0] + t * (b[0] - a[0]);
            if ix >= m[0] - 1e-9 && ix < best_intersect_x {
                best_intersect_x = ix;
                // Pick endpoint with greater X
                candidate_ring_pos = Some(if a[0] >= b[0] {
                    i
                } else {
                    (i + 1) % ring.len()
                });
            }
        }
    }

    let mut bridge_pos = candidate_ring_pos.unwrap_or_else(|| {
        // Fallback: closest vertex to the right
        ring.iter()
            .enumerate()
            .min_by(|(_, &ia), (_, &ib)| {
                let da = (pts[ia as usize][0] - m[0]).hypot(pts[ia as usize][1] - m[1]);
                let db = (pts[ib as usize][0] - m[0]).hypot(pts[ib as usize][1] - m[1]);
                da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
            })
            .map(|(idx, _)| idx)
            .unwrap_or(0)
    });

    // Check reflex vertices inside triangle (m, intersect_pt, p_candidate)
    let p_cand = pts[ring[bridge_pos] as usize];
    let intersect_pt = [best_intersect_x.min(p_cand[0].max(m[0])), m[1]];
    let mut min_angle = f64::INFINITY;
    let mut min_dist = f64::INFINITY;
    for (ri, &rv_id) in ring.iter().enumerate() {
        let rv = pts[rv_id as usize];
        if rv[0] < m[0] - 1e-9 {
            continue;
        }
        let (t0, t1, t2) = if orient_2d(m, intersect_pt, p_cand) >= 0.0 {
            (m, intersect_pt, p_cand)
        } else {
            (m, p_cand, intersect_pt)
        };
        let dist = (rv[0] - m[0]).hypot(rv[1] - m[1]);
        if dist > 1e-9
            && (rv[0] - p_cand[0]).hypot(rv[1] - p_cand[1]) > 1e-9
            && point_in_triangle_2d(rv, t0, t1, t2)
        {
            let ang = (rv[1] - m[1]).abs().atan2((rv[0] - m[0]).max(1e-12));
            if ang < min_angle - 1e-9 || ((ang - min_angle).abs() <= 1e-9 && dist < min_dist) {
                min_angle = ang;
                min_dist = dist;
                bridge_pos = ri;
            }
        }
    }

    // Splice hole into ring at `bridge_pos`:
    // ring[0..=bridge_pos], hole[hole_pos..], hole[..hole_pos], hole[hole_pos], ring[bridge_pos..]
    let outer_bridge_v = ring[bridge_pos];
    let mut merged = Vec::with_capacity(ring.len() + hole.len() + 2);
    merged.extend_from_slice(&ring[..=bridge_pos]);
    for k in 0..hole.len() {
        merged.push(hole[(hole_pos + k) % hole.len()]);
    }
    merged.push(hole[hole_pos]);
    merged.push(outer_bridge_v);
    if bridge_pos + 1 < ring.len() {
        merged.extend_from_slice(&ring[bridge_pos + 1..]);
    }
    *ring = merged;
}

fn ear_clip_ring(pts: &[[f64; 2]], initial_ring: &[u32]) -> Vec<[u32; 3]> {
    let mut poly: Vec<u32> = initial_ring.to_vec();
    let mut tris = Vec::with_capacity(poly.len().saturating_sub(2));
    if poly.len() < 3 {
        return tris;
    }

    let mut guard = poly.len() * poly.len() * 2 + 16;
    let mut eps = 1e-11;

    while poly.len() > 3 && guard > 0 {
        guard -= 1;
        let n = poly.len();
        let mut clipped = false;

        for i in 0..n {
            let prev = poly[(i + n - 1) % n];
            let curr = poly[i];
            let next = poly[(i + 1) % n];

            let a = pts[prev as usize];
            let b = pts[curr as usize];
            let c = pts[next as usize];

            let area2 = orient_2d(a, b, c);
            if area2 <= eps {
                if area2.abs() <= 1e-13 {
                    // Degenerate collinear vertex — drop cleanly
                    poly.remove(i);
                    clipped = true;
                    break;
                }
                continue;
            }

            let mut any_inside = false;
            for &other in &poly {
                if other == prev || other == curr || other == next {
                    continue;
                }
                let p = pts[other as usize];
                // Ignore duplicate bridge vertices sitting directly on triangle corners
                if (p[0] - a[0]).hypot(p[1] - a[1]) < 1e-8
                    || (p[0] - b[0]).hypot(p[1] - b[1]) < 1e-8
                    || (p[0] - c[0]).hypot(p[1] - c[1]) < 1e-8
                {
                    continue;
                }
                if point_in_triangle_2d(p, a, b, c) {
                    any_inside = true;
                    break;
                }
            }

            if !any_inside {
                tris.push([prev, curr, next]);
                poly.remove(i);
                clipped = true;
                break;
            }
        }

        if !clipped {
            if eps > -1e-6 {
                // Relax tolerance slightly for nearly self-touching bridge edges
                eps = -1e-7;
            } else {
                // Emergency fan step so malformed polygons still produce triangles
                tris.push([poly[0], poly[1], poly[2]]);
                poly.remove(1);
            }
        }
    }

    if poly.len() == 3 {
        let a = pts[poly[0] as usize];
        let b = pts[poly[1] as usize];
        let c = pts[poly[2] as usize];
        if orient_2d(a, b, c).abs() > 1e-13 {
            tris.push([poly[0], poly[1], poly[2]]);
        }
    }

    tris
}

// ============================================================================
// 2D Curve & Profile Evaluation
// ============================================================================

pub fn evaluate_curve_2d(graph: &StepGraph, id: u64, units: &UnitContext) -> SampledCurve2D {
    let Some(ent) = graph.get(id) else {
        return SampledCurve2D::default();
    };
    match ent.entity_type.as_str() {
        "IFCPOLYLINE" => {
            let mut pts = Vec::new();
            if let Some(list) = ent.arg(0).and_then(|v| v.as_ref_list()) {
                for pid in list {
                    if let Some(p) = read_cartesian_point2(graph, pid, units) {
                        pts.push(p);
                    }
                }
            }
            let mut curves = Vec::new();
            for w in pts.windows(2) {
                if (w[0][0] - w[1][0]).hypot(w[0][1] - w[1][1]) > 1e-8 {
                    curves.push(Curve2::Line {
                        start: w[0],
                        end: w[1],
                    });
                }
            }
            SampledCurve2D {
                points: pts,
                curves,
            }
        }
        "IFCINDEXEDPOLYCURVE" => evaluate_indexed_poly_curve(graph, ent, units),
        "IFCCOMPOSITECURVE" => {
            let mut all_pts = Vec::new();
            let mut all_curves = Vec::new();
            if let Some(seg_ids) = ent.arg(0).and_then(|v| v.as_ref_list()) {
                for sid in seg_ids {
                    let Some(seg) = graph.get(sid) else {
                        continue;
                    };
                    // IfcCompositeCurveSegment(Transition, SameSense, ParentCurve)
                    let same_sense = seg.arg(1).and_then(|v| v.as_bool()).unwrap_or(true);
                    let Some(parent_id) = seg.arg(2).and_then(|v| v.as_ref()) else {
                        continue;
                    };
                    let mut sub = evaluate_curve_2d(graph, parent_id, units);
                    if !same_sense {
                        sub.points.reverse();
                        sub.curves = reverse_curves(&sub.curves);
                    }
                    append_sampled_points(&mut all_pts, &sub.points);
                    all_curves.extend(sub.curves);
                }
            }
            SampledCurve2D {
                points: all_pts,
                curves: all_curves,
            }
        }
        "IFCTRIMMEDCURVE" => evaluate_trimmed_curve_2d(graph, ent, units),
        "IFCCIRCLE" => {
            let mat = ent
                .arg(0)
                .and_then(|v| v.as_ref())
                .map(|pid| resolve_axis2_placement(graph, pid, units))
                .unwrap_or_else(Mat4::identity);
            let r = ent.arg(1).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
            let steps = 32usize;
            let mut pts = Vec::with_capacity(steps);
            for i in 0..steps {
                let ang = TAU * (i as f64) / (steps as f64);
                let p3 = mat.transform_point2([r * ang.cos(), r * ang.sin()]);
                pts.push([p3[0], p3[1]]);
            }
            let t = mat.translation();
            SampledCurve2D {
                points: pts,
                curves: vec![Curve2::Arc {
                    center: [t[0], t[1]],
                    radius: r,
                    start_angle_rad: 0.0,
                    end_angle_rad: TAU,
                    ccw: true,
                }],
            }
        }
        "IFCELLIPSE" => {
            let mat = ent
                .arg(0)
                .and_then(|v| v.as_ref())
                .map(|pid| resolve_axis2_placement(graph, pid, units))
                .unwrap_or_else(Mat4::identity);
            let rx = ent.arg(1).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
            let ry = ent.arg(2).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
            let steps = 32usize;
            let mut pts = Vec::with_capacity(steps);
            for i in 0..steps {
                let ang = TAU * (i as f64) / (steps as f64);
                let p3 = mat.transform_point2([rx * ang.cos(), ry * ang.sin()]);
                pts.push([p3[0], p3[1]]);
            }
            let curves = polygon_to_curves(&pts);
            SampledCurve2D {
                points: pts,
                curves,
            }
        }
        _ => SampledCurve2D::default(),
    }
}

fn evaluate_indexed_poly_curve(
    graph: &StepGraph,
    ent: &StepEntity,
    units: &UnitContext,
) -> SampledCurve2D {
    let Some(pt_list_id) = ent.arg(0).and_then(|v| v.as_ref()) else {
        return SampledCurve2D::default();
    };
    let coords = read_point_list_2d(graph, pt_list_id, units);
    if coords.is_empty() {
        return SampledCurve2D::default();
    }

    let Some(segments) = ent.arg(1).and_then(|v| v.as_list()) else {
        // When `Segments` is `$`, all points form a straight polyline
        let mut curves = Vec::new();
        for w in coords.windows(2) {
            if (w[0][0] - w[1][0]).hypot(w[0][1] - w[1][1]) > 1e-8 {
                curves.push(Curve2::Line {
                    start: w[0],
                    end: w[1],
                });
            }
        }
        return SampledCurve2D {
            points: coords,
            curves,
        };
    };

    let mut pts = Vec::new();
    let mut curves = Vec::new();

    for seg in segments {
        let tname = seg.type_name().unwrap_or("");
        let Some(indices_val) = seg.unwrap_typed().as_list() else {
            continue;
        };
        let idx_list: Vec<usize> = indices_val
            .iter()
            .filter_map(|v| v.as_i64())
            .filter(|&i| i >= 1)
            .map(|i| (i - 1) as usize)
            .collect();

        if tname == "IFCARCINDEX" && idx_list.len() == 3 {
            if let (Some(&p1), Some(&p2), Some(&p3)) = (
                coords.get(idx_list[0]),
                coords.get(idx_list[1]),
                coords.get(idx_list[2]),
            ) {
                let (arc_pts, arc_curve) = sample_arc_through_3_points(p1, p2, p3, 12);
                append_sampled_points(&mut pts, &arc_pts);
                curves.push(arc_curve);
            }
        } else {
            let seg_pts: Vec<[f64; 2]> = idx_list
                .iter()
                .filter_map(|&idx| coords.get(idx).copied())
                .collect();
            for w in seg_pts.windows(2) {
                if (w[0][0] - w[1][0]).hypot(w[0][1] - w[1][1]) > 1e-8 {
                    curves.push(Curve2::Line {
                        start: w[0],
                        end: w[1],
                    });
                }
            }
            append_sampled_points(&mut pts, &seg_pts);
        }
    }

    SampledCurve2D {
        points: pts,
        curves,
    }
}

fn evaluate_trimmed_curve_2d(
    graph: &StepGraph,
    ent: &StepEntity,
    units: &UnitContext,
) -> SampledCurve2D {
    // IfcTrimmedCurve(BasisCurve(0), Trim1(1), Trim2(2), SenseAgreement(3), MasterRepresentation(4))
    let Some(basis_id) = ent.arg(0).and_then(|v| v.as_ref()) else {
        return SampledCurve2D::default();
    };
    let Some(basis) = graph.get(basis_id) else {
        return SampledCurve2D::default();
    };
    let sense = ent.arg(3).and_then(|v| v.as_bool()).unwrap_or(true);

    match basis.entity_type.as_str() {
        "IFCLINE" => {
            // IfcLine(Pnt: IfcCartesianPoint, Dir: IfcVector(Orientation, Magnitude))
            let p0 = basis
                .arg(0)
                .and_then(|v| v.as_ref())
                .and_then(|pid| read_cartesian_point2(graph, pid, units))
                .unwrap_or([0.0, 0.0]);
            let (dir, mag) = basis
                .arg(1)
                .and_then(|v| v.as_ref())
                .and_then(|vid| graph.get(vid))
                .map(|vec_ent| {
                    let d = vec_ent
                        .arg(0)
                        .and_then(|v| v.as_ref())
                        .and_then(|did| read_direction3(graph, did))
                        .unwrap_or([1.0, 0.0, 0.0]);
                    let m =
                        vec_ent.arg(1).and_then(|v| v.as_f64()).unwrap_or(1.0) * units.length_to_m;
                    ([d[0], d[1]], m)
                })
                .unwrap_or(([1.0, 0.0], units.length_to_m));

            let start =
                resolve_trim_point_on_line(graph, ent.arg(1), p0, dir, mag, units).unwrap_or(p0);
            let end = resolve_trim_point_on_line(graph, ent.arg(2), p0, dir, mag, units)
                .unwrap_or([p0[0] + dir[0] * mag, p0[1] + dir[1] * mag]);
            let (a, b) = if sense { (start, end) } else { (end, start) };
            SampledCurve2D {
                points: vec![a, b],
                curves: vec![Curve2::Line { start: a, end: b }],
            }
        }
        "IFCCIRCLE" => {
            let mat = basis
                .arg(0)
                .and_then(|v| v.as_ref())
                .map(|pid| resolve_axis2_placement(graph, pid, units))
                .unwrap_or_else(Mat4::identity);
            let r = basis.arg(1).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
            let a1 = resolve_trim_angle_on_circle(graph, ent.arg(1), &mat, units).unwrap_or(0.0);
            let a2 = resolve_trim_angle_on_circle(graph, ent.arg(2), &mat, units).unwrap_or(PI);

            let mut sweep = if sense { a2 - a1 } else { a1 - a2 };
            while sweep <= 1e-9 {
                sweep += TAU;
            }
            let steps = ((sweep / (PI / 16.0)).ceil() as usize).max(4);
            let mut pts = Vec::with_capacity(steps + 1);
            for i in 0..=steps {
                let t = (i as f64) / (steps as f64);
                let ang = if sense {
                    a1 + t * sweep
                } else {
                    a1 - t * sweep
                };
                let p3 = mat.transform_point2([r * ang.cos(), r * ang.sin()]);
                pts.push([p3[0], p3[1]]);
            }
            let origin = mat.translation();
            let rot = mat.x_axis()[1].atan2(mat.x_axis()[0]);
            SampledCurve2D {
                points: pts,
                curves: vec![Curve2::Arc {
                    center: [origin[0], origin[1]],
                    radius: r,
                    start_angle_rad: a1 + rot,
                    end_angle_rad: a2 + rot,
                    ccw: sense,
                }],
            }
        }
        _ => SampledCurve2D::default(),
    }
}

fn resolve_trim_point_on_line(
    graph: &StepGraph,
    trim_arg: Option<&StepValue>,
    p0: [f64; 2],
    dir: [f64; 2],
    mag: f64,
    units: &UnitContext,
) -> Option<[f64; 2]> {
    let list = trim_arg?.as_list()?;
    // Prefer Cartesian point if present, otherwise parameter value
    for item in list {
        if let Some(pid) = item.as_ref() {
            if let Some(pt) = read_cartesian_point2(graph, pid, units) {
                return Some(pt);
            }
        }
    }
    for item in list {
        if let Some(param) = item.as_f64() {
            return Some([p0[0] + dir[0] * mag * param, p0[1] + dir[1] * mag * param]);
        }
    }
    None
}

fn resolve_trim_angle_on_circle(
    graph: &StepGraph,
    trim_arg: Option<&StepValue>,
    circle_mat: &Mat4,
    units: &UnitContext,
) -> Option<f64> {
    let list = trim_arg?.as_list()?;
    for item in list {
        if let Some(param) = item.as_f64() {
            return Some(param * units.angle_to_rad);
        }
    }
    let inv = circle_mat.inverse();
    for item in list {
        if let Some(pid) = item.as_ref() {
            if let Some(pt) = read_cartesian_point2(graph, pid, units) {
                let local = inv.transform_point([pt[0], pt[1], 0.0]);
                return Some(local[1].atan2(local[0]));
            }
        }
    }
    None
}

fn sample_arc_through_3_points(
    p1: [f64; 2],
    p2: [f64; 2],
    p3: [f64; 2],
    steps: usize,
) -> (Vec<[f64; 2]>, Curve2) {
    let d = 2.0 * (p1[0] * (p2[1] - p3[1]) + p2[0] * (p3[1] - p1[1]) + p3[0] * (p1[1] - p2[1]));
    if d.abs() < 1e-10 {
        return (vec![p1, p3], Curve2::Line { start: p1, end: p3 });
    }
    let n1 = p1[0] * p1[0] + p1[1] * p1[1];
    let n2 = p2[0] * p2[0] + p2[1] * p2[1];
    let n3 = p3[0] * p3[0] + p3[1] * p3[1];
    let cx = (n1 * (p2[1] - p3[1]) + n2 * (p3[1] - p1[1]) + n3 * (p1[1] - p2[1])) / d;
    let cy = (n1 * (p3[0] - p2[0]) + n2 * (p1[0] - p3[0]) + n3 * (p2[0] - p1[0])) / d;
    let r = (p1[0] - cx).hypot(p1[1] - cy);

    let a1 = (p1[1] - cy).atan2(p1[0] - cx);
    let a2 = (p2[1] - cy).atan2(p2[0] - cx);
    let a3 = (p3[1] - cy).atan2(p3[0] - cx);

    let mut ccw_12 = a2 - a1;
    if ccw_12 < 0.0 {
        ccw_12 += TAU;
    }
    let mut ccw_13 = a3 - a1;
    if ccw_13 < 0.0 {
        ccw_13 += TAU;
    }
    let ccw = ccw_12 < ccw_13;
    let sweep = if ccw { ccw_13 } else { TAU - ccw_13 };

    let mut pts = Vec::with_capacity(steps + 1);
    for i in 0..=steps {
        let t = (i as f64) / (steps as f64);
        let ang = if ccw { a1 + t * sweep } else { a1 - t * sweep };
        pts.push([cx + r * ang.cos(), cy + r * ang.sin()]);
    }
    (
        pts,
        Curve2::Arc {
            center: [cx, cy],
            radius: r,
            start_angle_rad: a1,
            end_angle_rad: a3,
            ccw,
        },
    )
}

fn reverse_curves(curves: &[Curve2]) -> Vec<Curve2> {
    curves
        .iter()
        .rev()
        .map(|c| match c {
            Curve2::Line { start, end } => Curve2::Line {
                start: *end,
                end: *start,
            },
            Curve2::Arc {
                center,
                radius,
                start_angle_rad,
                end_angle_rad,
                ccw,
            } => Curve2::Arc {
                center: *center,
                radius: *radius,
                start_angle_rad: *end_angle_rad,
                end_angle_rad: *start_angle_rad,
                ccw: !*ccw,
            },
        })
        .collect()
}

fn append_sampled_points(target: &mut Vec<[f64; 2]>, next: &[[f64; 2]]) {
    for &p in next {
        if let Some(&last) = target.last() {
            if (last[0] - p[0]).hypot(last[1] - p[1]) < 1e-8 {
                continue;
            }
        }
        target.push(p);
    }
}

pub fn read_point_list_2d(graph: &StepGraph, id: u64, units: &UnitContext) -> Vec<[f64; 2]> {
    let Some(ent) = graph.get(id) else {
        return Vec::new();
    };
    let Some(list) = ent.arg(0).and_then(|v| v.as_list()) else {
        return Vec::new();
    };
    let mut out = Vec::with_capacity(list.len());
    for item in list {
        if let Some(coords) = item.as_f64_list() {
            let x = coords.first().copied().unwrap_or(0.0) * units.length_to_m;
            let y = coords.get(1).copied().unwrap_or(0.0) * units.length_to_m;
            out.push([x, y]);
        }
    }
    out
}

pub fn read_point_list_3d(graph: &StepGraph, id: u64, units: &UnitContext) -> Vec<[f64; 3]> {
    let Some(ent) = graph.get(id) else {
        return Vec::new();
    };
    let Some(list) = ent.arg(0).and_then(|v| v.as_list()) else {
        return Vec::new();
    };
    let mut out = Vec::with_capacity(list.len());
    for item in list {
        if let Some(coords) = item.as_f64_list() {
            let x = coords.first().copied().unwrap_or(0.0) * units.length_to_m;
            let y = coords.get(1).copied().unwrap_or(0.0) * units.length_to_m;
            let z = coords.get(2).copied().unwrap_or(0.0) * units.length_to_m;
            out.push([x, y, z]);
        }
    }
    out
}

/// Evaluate a 2D `IfcProfileDef` entity into a [`Profile2D`] in canonical metres.
pub fn evaluate_profile_2d(graph: &StepGraph, id: u64, units: &UnitContext) -> Option<Profile2D> {
    let ent = graph.get(id)?;
    match ent.entity_type.as_str() {
        "IFCRECTANGLEPROFILEDEF" | "IFCROUNDEDRECTANGLEPROFILEDEF" => {
            // Args: ProfileType(0), ProfileName(1), Position(2), XDim(3), YDim(4)
            let mat = ent
                .arg(2)
                .and_then(|v| v.as_ref())
                .map(|pid| resolve_axis2_placement(graph, pid, units))
                .unwrap_or_else(Mat4::identity);
            let xdim = ent.arg(3).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
            let ydim = ent.arg(4).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
            if xdim <= 0.0 || ydim <= 0.0 {
                return None;
            }
            let hx = 0.5 * xdim;
            let hy = 0.5 * ydim;
            let corners = [[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]]
                .map(|p| {
                    let p3 = mat.transform_point2(p);
                    [p3[0], p3[1]]
                })
                .to_vec();
            let curves = polygon_to_curves(&corners);
            Some(Profile2D {
                outer: corners,
                holes: Vec::new(),
                outer_curves: curves,
                hole_curves: Vec::new(),
            })
        }
        "IFCRECTANGLEHOLLOWPROFILEDEF" => {
            let mat = ent
                .arg(2)
                .and_then(|v| v.as_ref())
                .map(|pid| resolve_axis2_placement(graph, pid, units))
                .unwrap_or_else(Mat4::identity);
            let xdim = ent.arg(3).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
            let ydim = ent.arg(4).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
            let wt = ent.arg(5).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
            if xdim <= 0.0 || ydim <= 0.0 {
                return None;
            }
            let hx = 0.5 * xdim;
            let hy = 0.5 * ydim;
            let outer: Vec<[f64; 2]> = [[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]]
                .iter()
                .map(|&p| {
                    let p3 = mat.transform_point2(p);
                    [p3[0], p3[1]]
                })
                .collect();
            let mut holes = Vec::new();
            let mut hole_curves = Vec::new();
            let ihx = hx - wt;
            let ihy = hy - wt;
            if ihx > 1e-6 && ihy > 1e-6 {
                let inner: Vec<[f64; 2]> = [[-ihx, -ihy], [-ihx, ihy], [ihx, ihy], [ihx, -ihy]]
                    .iter()
                    .map(|&p| {
                        let p3 = mat.transform_point2(p);
                        [p3[0], p3[1]]
                    })
                    .collect();
                hole_curves.push(polygon_to_curves(&inner));
                holes.push(inner);
            }
            let outer_curves = polygon_to_curves(&outer);
            Some(Profile2D {
                outer,
                holes,
                outer_curves,
                hole_curves,
            })
        }
        "IFCCIRCLEPROFILEDEF" => {
            let mat = ent
                .arg(2)
                .and_then(|v| v.as_ref())
                .map(|pid| resolve_axis2_placement(graph, pid, units))
                .unwrap_or_else(Mat4::identity);
            let r = ent.arg(3).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
            if r <= 0.0 {
                return None;
            }
            let steps = 28usize;
            let mut outer = Vec::with_capacity(steps);
            for i in 0..steps {
                let ang = TAU * (i as f64) / (steps as f64);
                let p3 = mat.transform_point2([r * ang.cos(), r * ang.sin()]);
                outer.push([p3[0], p3[1]]);
            }
            let c = mat.translation();
            Some(Profile2D {
                outer,
                holes: Vec::new(),
                outer_curves: vec![Curve2::Arc {
                    center: [c[0], c[1]],
                    radius: r,
                    start_angle_rad: 0.0,
                    end_angle_rad: TAU,
                    ccw: true,
                }],
                hole_curves: Vec::new(),
            })
        }
        "IFCCIRCLEHOLLOWPROFILEDEF" => {
            let mat = ent
                .arg(2)
                .and_then(|v| v.as_ref())
                .map(|pid| resolve_axis2_placement(graph, pid, units))
                .unwrap_or_else(Mat4::identity);
            let r = ent.arg(3).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
            let wt = ent.arg(4).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
            if r <= 0.0 {
                return None;
            }
            let steps = 28usize;
            let mut outer = Vec::with_capacity(steps);
            for i in 0..steps {
                let ang = TAU * (i as f64) / (steps as f64);
                let p3 = mat.transform_point2([r * ang.cos(), r * ang.sin()]);
                outer.push([p3[0], p3[1]]);
            }
            let mut holes = Vec::new();
            let ir = r - wt;
            if ir > 1e-6 {
                let mut inner = Vec::with_capacity(steps);
                for i in (0..steps).rev() {
                    let ang = TAU * (i as f64) / (steps as f64);
                    let p3 = mat.transform_point2([ir * ang.cos(), ir * ang.sin()]);
                    inner.push([p3[0], p3[1]]);
                }
                holes.push(inner);
            }
            let c = mat.translation();
            Some(Profile2D {
                outer,
                holes,
                outer_curves: vec![Curve2::Arc {
                    center: [c[0], c[1]],
                    radius: r,
                    start_angle_rad: 0.0,
                    end_angle_rad: TAU,
                    ccw: true,
                }],
                hole_curves: Vec::new(),
            })
        }
        "IFCELLIPSEPROFILEDEF" => {
            let mat = ent
                .arg(2)
                .and_then(|v| v.as_ref())
                .map(|pid| resolve_axis2_placement(graph, pid, units))
                .unwrap_or_else(Mat4::identity);
            let rx = ent.arg(3).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
            let ry = ent.arg(4).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
            if rx <= 0.0 || ry <= 0.0 {
                return None;
            }
            let steps = 28usize;
            let mut outer = Vec::with_capacity(steps);
            for i in 0..steps {
                let ang = TAU * (i as f64) / (steps as f64);
                let p3 = mat.transform_point2([rx * ang.cos(), ry * ang.sin()]);
                outer.push([p3[0], p3[1]]);
            }
            let outer_curves = polygon_to_curves(&outer);
            Some(Profile2D {
                outer,
                holes: Vec::new(),
                outer_curves,
                hole_curves: Vec::new(),
            })
        }
        "IFCISHAPEPROFILEDEF" => {
            let mat = ent
                .arg(2)
                .and_then(|v| v.as_ref())
                .map(|pid| resolve_axis2_placement(graph, pid, units))
                .unwrap_or_else(Mat4::identity);
            let w = ent.arg(3).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
            let d = ent.arg(4).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
            let tw = ent.arg(5).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
            let tf = ent.arg(6).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
            if w <= 0.0 || d <= 0.0 {
                return None;
            }
            let hw = 0.5 * w;
            let hd = 0.5 * d;
            let htw = 0.5 * tw.max(0.001);
            let iy = (hd - tf).max(htw);
            let raw = [
                [-hw, -hd],
                [hw, -hd],
                [hw, -iy],
                [htw, -iy],
                [htw, iy],
                [hw, iy],
                [hw, hd],
                [-hw, hd],
                [-hw, iy],
                [-htw, iy],
                [-htw, -iy],
                [-hw, -iy],
            ];
            let outer: Vec<[f64; 2]> = raw
                .iter()
                .map(|&p| {
                    let p3 = mat.transform_point2(p);
                    [p3[0], p3[1]]
                })
                .collect();
            let outer_curves = polygon_to_curves(&outer);
            Some(Profile2D {
                outer,
                holes: Vec::new(),
                outer_curves,
                hole_curves: Vec::new(),
            })
        }
        "IFCARBITRARYCLOSEDPROFILEDEF" => {
            let curve_id = ent.arg(2)?.as_ref()?;
            let sampled = evaluate_curve_2d(graph, curve_id, units);
            let outer = clean_ring_2d(&sampled.points);
            if outer.len() < 3 {
                return None;
            }
            let outer_curves = if sampled.curves.is_empty() {
                polygon_to_curves(&outer)
            } else {
                sampled.curves
            };
            Some(Profile2D {
                outer,
                holes: Vec::new(),
                outer_curves,
                hole_curves: Vec::new(),
            })
        }
        "IFCARBITRARYPROFILEDEFWITHVOIDS" => {
            let outer_id = ent.arg(2)?.as_ref()?;
            let sampled = evaluate_curve_2d(graph, outer_id, units);
            let outer = clean_ring_2d(&sampled.points);
            if outer.len() < 3 {
                return None;
            }
            let outer_curves = if sampled.curves.is_empty() {
                polygon_to_curves(&outer)
            } else {
                sampled.curves
            };
            let mut holes = Vec::new();
            let mut hole_curves = Vec::new();
            if let Some(inner_ids) = ent.arg(3).and_then(|v| v.as_ref_list()) {
                for hid in inner_ids {
                    let h_sampled = evaluate_curve_2d(graph, hid, units);
                    let h_ring = clean_ring_2d(&h_sampled.points);
                    if h_ring.len() >= 3 {
                        hole_curves.push(if h_sampled.curves.is_empty() {
                            polygon_to_curves(&h_ring)
                        } else {
                            h_sampled.curves
                        });
                        holes.push(h_ring);
                    }
                }
            }
            Some(Profile2D {
                outer,
                holes,
                outer_curves,
                hole_curves,
            })
        }
        _ => None,
    }
}

// ============================================================================
// 3D Solid & Surface Tessellation
// ============================================================================

/// Evaluate all 3D body representations of an `IfcProduct` into a world-space [`Mesh3D`].
/// (`product.arg(5)` = `ObjectPlacement`, `product.arg(6)` = `Representation`).
pub fn extract_product_mesh(
    graph: &StepGraph,
    product: &StepEntity,
    world_mat: &Mat4,
    units: &UnitContext,
) -> Mesh3D {
    let Some(rep_shape_id) = product.arg(6).and_then(|v| v.as_ref()) else {
        return Mesh3D::default();
    };
    let Some(rep_shape) = graph.get(rep_shape_id) else {
        return Mesh3D::default();
    };
    let Some(rep_ids) = rep_shape.arg(2).and_then(|v| v.as_ref_list()) else {
        return Mesh3D::default();
    };

    let mut combined = Mesh3D::default();
    // Prefer 'Body' / 'Mesh' / 'Facetation' representations; skip 'Axis' / 'Box' / 'FootPrint'
    for rid in &rep_ids {
        let Some(rep) = graph.get(*rid) else {
            continue;
        };
        let rep_ident = rep
            .arg(1)
            .and_then(|v| v.as_str())
            .unwrap_or("")
            .to_ascii_uppercase();
        let rep_type = rep
            .arg(2)
            .and_then(|v| v.as_str())
            .unwrap_or("")
            .to_ascii_uppercase();

        if matches!(
            rep_ident.as_str(),
            "AXIS" | "BOX" | "FOOTPRINT" | "SURVEYPOINTS" | "ANNOTATION"
        ) || rep_type == "CURVE2D"
            || rep_type == "BOUNDINGBOX"
        {
            continue;
        }

        if let Some(items) = rep.arg(3).and_then(|v| v.as_ref_list()) {
            for item_id in items {
                let m = evaluate_representation_item(graph, item_id, world_mat, units, 0);
                combined.append(&m);
            }
        }
    }
    combined
}

/// Extract the 2D `'Axis'` representation curves of a wall (transformed into building XY metres).
pub fn extract_product_axis_curves(
    graph: &StepGraph,
    product: &StepEntity,
    world_mat: &Mat4,
    units: &UnitContext,
) -> Option<SampledCurve2D> {
    extract_product_curve_by_idents(graph, product, world_mat, units, &["AXIS"])
}

/// Extract a 2D path curve from `'Axis'` or `'FootPrint'` representation (used by railings).
pub fn extract_product_path_curves(
    graph: &StepGraph,
    product: &StepEntity,
    world_mat: &Mat4,
    units: &UnitContext,
) -> Option<SampledCurve2D> {
    extract_product_curve_by_idents(graph, product, world_mat, units, &["AXIS", "FOOTPRINT"])
}

fn extract_product_curve_by_idents(
    graph: &StepGraph,
    product: &StepEntity,
    world_mat: &Mat4,
    units: &UnitContext,
    idents: &[&str],
) -> Option<SampledCurve2D> {
    let rep_shape_id = product.arg(6).and_then(|v| v.as_ref())?;
    let rep_shape = graph.get(rep_shape_id)?;
    let rep_ids = rep_shape.arg(2).and_then(|v| v.as_ref_list())?;

    for target_ident in idents {
        for rid in &rep_ids {
            let Some(rep) = graph.get(*rid) else {
                continue;
            };
            let rep_ident = rep
                .arg(1)
                .and_then(|v| v.as_str())
                .unwrap_or("")
                .to_ascii_uppercase();
            if rep_ident == *target_ident {
                if let Some(items) = rep.arg(3).and_then(|v| v.as_ref_list()) {
                    for item_id in items {
                        let local = evaluate_curve_2d(graph, item_id, units);
                        if local.points.len() >= 2 {
                            return Some(transform_sampled_curve_2d(&local, world_mat));
                        }
                    }
                }
            }
        }
    }
    None
}

/// Extract the first `IfcExtrudedAreaSolid` `(Profile2D_in_world_XY, world_base_z, depth_m)`
/// from a product's `'Body'` representation (even if wrapped inside `IfcBooleanClippingResult`).
pub fn extract_primary_extrusion(
    graph: &StepGraph,
    product: &StepEntity,
    world_mat: &Mat4,
    units: &UnitContext,
) -> Option<(Profile2D, f64, f64)> {
    let rep_shape_id = product.arg(6).and_then(|v| v.as_ref())?;
    let rep_shape = graph.get(rep_shape_id)?;
    let rep_ids = rep_shape.arg(2).and_then(|v| v.as_ref_list())?;

    for rid in rep_ids {
        let Some(rep) = graph.get(rid) else {
            continue;
        };
        let rep_ident = rep
            .arg(1)
            .and_then(|v| v.as_str())
            .unwrap_or("")
            .to_ascii_uppercase();
        if matches!(rep_ident.as_str(), "AXIS" | "BOX") {
            continue;
        }
        if let Some(items) = rep.arg(3).and_then(|v| v.as_ref_list()) {
            for item_id in items {
                if let Some(res) = find_extrusion_in_item(graph, item_id, world_mat, units, 0) {
                    return Some(res);
                }
            }
        }
    }
    None
}

fn find_extrusion_in_item(
    graph: &StepGraph,
    item_id: u64,
    parent_mat: &Mat4,
    units: &UnitContext,
    depth: usize,
) -> Option<(Profile2D, f64, f64)> {
    if depth > 12 {
        return None;
    }
    let ent = graph.get(item_id)?;
    match ent.entity_type.as_str() {
        "IFCEXTRUDEDAREASOLID" => {
            let prof_id = ent.arg(0)?.as_ref()?;
            let local_prof = evaluate_profile_2d(graph, prof_id, units)?;
            let pos_mat = ent
                .arg(1)
                .and_then(|v| v.as_ref())
                .map(|pid| resolve_axis2_placement(graph, pid, units))
                .unwrap_or_else(Mat4::identity);
            let dir = ent
                .arg(2)
                .and_then(|v| v.as_ref())
                .and_then(|did| read_direction3(graph, did))
                .unwrap_or([0.0, 0.0, 1.0]);
            let ext_depth = ent.arg(3).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
            let combined = parent_mat.mul(&pos_mat);
            let dir_world = combined.transform_dir(dir);
            if dir_world[2].abs() < 0.5 {
                // Horizontal extrusion (e.g. elevation profile extruded along wall thickness):
                // caller should fall back to vertical planar face clustering on the 3D mesh.
                return None;
            }

            let world_prof = transform_profile_to_world_xy(&local_prof, &combined);
            let p_start = combined.transform_point([0.0, 0.0, 0.0]);
            let p_end = combined.transform_point(scale3(dir, ext_depth));
            let base_z = p_start[2].min(p_end[2]);
            let height_z = (p_end[2] - p_start[2]).abs().max(ext_depth);
            Some((world_prof, base_z, height_z))
        }
        "IFCBOOLEANCLIPPINGRESULT" | "IFCBOOLEANRESULT" => {
            let first_op = ent.arg(1)?.as_ref()?;
            find_extrusion_in_item(graph, first_op, parent_mat, units, depth + 1)
        }
        "IFCMAPPEDITEM" => {
            let map_id = ent.arg(0)?.as_ref()?;
            let target_id = ent.arg(1)?.as_ref()?;
            let map_ent = graph.get(map_id)?;
            let origin_mat = map_ent
                .arg(0)
                .and_then(|v| v.as_ref())
                .map(|oid| resolve_axis2_placement(graph, oid, units))
                .unwrap_or_else(Mat4::identity);
            let target_mat = resolve_cartesian_transform_operator(graph, target_id, units);
            let mapped_rep_id = map_ent.arg(1)?.as_ref()?;
            let mapped_rep = graph.get(mapped_rep_id)?;
            let next_mat = parent_mat.mul(&target_mat).mul(&origin_mat.inverse());
            for sub_id in mapped_rep.arg(3)?.as_ref_list()? {
                if let Some(res) =
                    find_extrusion_in_item(graph, sub_id, &next_mat, units, depth + 1)
                {
                    return Some(res);
                }
            }
            None
        }
        _ => None,
    }
}

fn transform_sampled_curve_2d(curve: &SampledCurve2D, mat: &Mat4) -> SampledCurve2D {
    let rot = mat.x_axis()[1].atan2(mat.x_axis()[0]);
    let mirrored = mat.determinant3() < 0.0;
    let points = curve
        .points
        .iter()
        .map(|&p| {
            let w = mat.transform_point2(p);
            [w[0], w[1]]
        })
        .collect();
    let curves = curve
        .curves
        .iter()
        .map(|c| match c {
            Curve2::Line { start, end } => {
                let s = mat.transform_point2(*start);
                let e = mat.transform_point2(*end);
                Curve2::Line {
                    start: [s[0], s[1]],
                    end: [e[0], e[1]],
                }
            }
            Curve2::Arc {
                center,
                radius,
                start_angle_rad,
                end_angle_rad,
                ccw,
            } => {
                let c3 = mat.transform_point2(*center);
                Curve2::Arc {
                    center: [c3[0], c3[1]],
                    radius: *radius,
                    start_angle_rad: start_angle_rad + rot,
                    end_angle_rad: end_angle_rad + rot,
                    ccw: if mirrored { !*ccw } else { *ccw },
                }
            }
        })
        .collect();
    SampledCurve2D { points, curves }
}

fn transform_profile_to_world_xy(prof: &Profile2D, mat: &Mat4) -> Profile2D {
    let outer: Vec<[f64; 2]> = prof
        .outer
        .iter()
        .map(|&p| {
            let w = mat.transform_point2(p);
            [w[0], w[1]]
        })
        .collect();
    let holes: Vec<Vec<[f64; 2]>> = prof
        .holes
        .iter()
        .map(|h| {
            h.iter()
                .map(|&p| {
                    let w = mat.transform_point2(p);
                    [w[0], w[1]]
                })
                .collect()
        })
        .collect();
    let dummy_outer = SampledCurve2D {
        points: Vec::new(),
        curves: prof.outer_curves.clone(),
    };
    let outer_curves = transform_sampled_curve_2d(&dummy_outer, mat).curves;
    let hole_curves = prof
        .hole_curves
        .iter()
        .map(|hc| {
            transform_sampled_curve_2d(
                &SampledCurve2D {
                    points: Vec::new(),
                    curves: hc.clone(),
                },
                mat,
            )
            .curves
        })
        .collect();
    Profile2D {
        outer,
        holes,
        outer_curves,
        hole_curves,
    }
}

/// Evaluate a single `IfcRepresentationItem` into a [`Mesh3D`] transformed by `parent_mat`.
pub fn evaluate_representation_item(
    graph: &StepGraph,
    item_id: u64,
    parent_mat: &Mat4,
    units: &UnitContext,
    depth: usize,
) -> Mesh3D {
    if depth > 16 {
        return Mesh3D::default();
    }
    let Some(ent) = graph.get(item_id) else {
        return Mesh3D::default();
    };

    match ent.entity_type.as_str() {
        "IFCEXTRUDEDAREASOLID" => tessellate_extruded_area_solid(graph, ent, parent_mat, units),
        "IFCBOOLEANCLIPPINGRESULT" | "IFCBOOLEANRESULT" => {
            tessellate_boolean_result(graph, ent, parent_mat, units, depth)
        }
        "IFCFACETEDBREP" | "IFCFACETEDBREPWITHVOIDS" => {
            tessellate_faceted_brep(graph, ent, parent_mat, units)
        }
        "IFCFACEBASEDSURFACEMODEL" | "IFCSHELLBASEDSURFACEMODEL" => {
            tessellate_surface_model(graph, ent, parent_mat, units)
        }
        "IFCTRIANGULATEDFACESET" => tessellate_triangulated_face_set(graph, ent, parent_mat, units),
        "IFCPOLYGONALFACESET" => tessellate_polygonal_face_set(graph, ent, parent_mat, units),
        "IFCMAPPEDITEM" => {
            let Some(map_id) = ent.arg(0).and_then(|v| v.as_ref()) else {
                return Mesh3D::default();
            };
            let Some(target_id) = ent.arg(1).and_then(|v| v.as_ref()) else {
                return Mesh3D::default();
            };
            let Some(map_ent) = graph.get(map_id) else {
                return Mesh3D::default();
            };
            let origin_mat = map_ent
                .arg(0)
                .and_then(|v| v.as_ref())
                .map(|oid| resolve_axis2_placement(graph, oid, units))
                .unwrap_or_else(Mat4::identity);
            let target_mat = resolve_cartesian_transform_operator(graph, target_id, units);
            let Some(mapped_rep_id) = map_ent.arg(1).and_then(|v| v.as_ref()) else {
                return Mesh3D::default();
            };
            let Some(mapped_rep) = graph.get(mapped_rep_id) else {
                return Mesh3D::default();
            };
            let next_mat = parent_mat.mul(&target_mat).mul(&origin_mat.inverse());
            let mut out = Mesh3D::default();
            if let Some(sub_items) = mapped_rep.arg(3).and_then(|v| v.as_ref_list()) {
                for sid in sub_items {
                    out.append(&evaluate_representation_item(
                        graph,
                        sid,
                        &next_mat,
                        units,
                        depth + 1,
                    ));
                }
            }
            out
        }
        _ => Mesh3D::default(),
    }
}

pub fn extrude_profile_to_mesh(profile: &Profile2D, ext_vec: [f64; 3], transform: &Mat4) -> Mesh3D {
    let (pts2d, tris2d) = triangulate_polygon_with_holes(&profile.outer, &profile.holes);
    if pts2d.len() < 3 || tris2d.is_empty() {
        return Mesh3D::default();
    }

    let flip_extrude = ext_vec[2] < 0.0;
    let flip_det = transform.determinant3() < 0.0;
    let flip_winding = flip_extrude ^ flip_det;

    let mut mesh = Mesh3D::default();

    // 1. Bottom cap (at local z = 0, normal -ext_dir)
    let cap_n_bottom = transform.transform_normal(if flip_extrude {
        [0.0, 0.0, 1.0]
    } else {
        [0.0, 0.0, -1.0]
    });
    let base_bot = mesh.positions.len() as u32;
    for &p in &pts2d {
        mesh.positions
            .push(transform.transform_point([p[0], p[1], 0.0]));
        mesh.normals.push(cap_n_bottom);
    }
    for &[a, b, c] in &tris2d {
        if flip_winding {
            mesh.indices
                .push([base_bot + a, base_bot + b, base_bot + c]);
        } else {
            mesh.indices
                .push([base_bot + a, base_bot + c, base_bot + b]);
        }
    }

    // 2. Top cap (at local + ext_vec)
    let cap_n_top = scale3(cap_n_bottom, -1.0);
    let base_top = mesh.positions.len() as u32;
    for &p in &pts2d {
        mesh.positions.push(transform.transform_point([
            p[0] + ext_vec[0],
            p[1] + ext_vec[1],
            ext_vec[2],
        ]));
        mesh.normals.push(cap_n_top);
    }
    for &[a, b, c] in &tris2d {
        if flip_winding {
            mesh.indices
                .push([base_top + a, base_top + c, base_top + b]);
        } else {
            mesh.indices
                .push([base_top + a, base_top + b, base_top + c]);
        }
    }

    // 3. Side walls for outer ring (CCW) and each hole ring (CW)
    let mut rings = Vec::with_capacity(1 + profile.holes.len());
    let mut outer_ccw = clean_ring_2d(&profile.outer);
    if signed_area_2d(&outer_ccw) < 0.0 {
        outer_ccw.reverse();
    }
    rings.push(outer_ccw);
    for h in &profile.holes {
        let mut h_cw = clean_ring_2d(h);
        if h_cw.len() >= 3 {
            if signed_area_2d(&h_cw) > 0.0 {
                h_cw.reverse();
            }
            rings.push(h_cw);
        }
    }

    for ring in &rings {
        for i in 0..ring.len() {
            let p0 = ring[i];
            let p1 = ring[(i + 1) % ring.len()];
            let v00 = transform.transform_point([p0[0], p0[1], 0.0]);
            let v10 = transform.transform_point([p1[0], p1[1], 0.0]);
            let v11 =
                transform.transform_point([p1[0] + ext_vec[0], p1[1] + ext_vec[1], ext_vec[2]]);
            let v01 =
                transform.transform_point([p0[0] + ext_vec[0], p0[1] + ext_vec[1], ext_vec[2]]);

            let (q0, q1, q2, q3) = if flip_winding {
                (v00, v01, v11, v10)
            } else {
                (v00, v10, v11, v01)
            };
            push_quad(&mut mesh, q0, q1, q2, q3);
            let b = (mesh.positions.len() - 4) as u32;
            mesh.edges.push([b, b + 1]);
            mesh.edges.push([b + 2, b + 3]);
            mesh.edges.push([b, b + 3]);
        }
    }

    mesh
}

fn tessellate_extruded_area_solid(
    graph: &StepGraph,
    ent: &StepEntity,
    parent_mat: &Mat4,
    units: &UnitContext,
) -> Mesh3D {
    let Some(prof_id) = ent.arg(0).and_then(|v| v.as_ref()) else {
        return Mesh3D::default();
    };
    let Some(profile) = evaluate_profile_2d(graph, prof_id, units) else {
        return Mesh3D::default();
    };
    let pos_mat = ent
        .arg(1)
        .and_then(|v| v.as_ref())
        .map(|pid| resolve_axis2_placement(graph, pid, units))
        .unwrap_or_else(Mat4::identity);
    let dir = ent
        .arg(2)
        .and_then(|v| v.as_ref())
        .and_then(|did| read_direction3(graph, did))
        .unwrap_or([0.0, 0.0, 1.0]);
    let depth = ent.arg(3).and_then(|v| v.as_f64()).unwrap_or(0.0) * units.length_to_m;
    if depth <= 0.0 {
        return Mesh3D::default();
    }
    let ext_vec = scale3(dir, depth);
    let full_mat = parent_mat.mul(&pos_mat);
    extrude_profile_to_mesh(&profile, ext_vec, &full_mat)
}

/// A world-space half-space clipping plane extracted from `IfcBooleanClippingResult`.
/// Retains the region `{ P : dot(P - plane_origin, keep_normal) >= 0 }`.
#[derive(Debug, Clone)]
pub struct HalfSpaceClip {
    pub plane_origin: [f64; 3],
    pub keep_normal: [f64; 3],
    pub polygonal_bound: Option<(Mat4, Vec<[f64; 2]>)>,
}

/// Extract all half-space boolean clipping planes from a product's `'Body'` representation
/// in evaluation order (innermost clip first, outermost clip last).
pub fn extract_boolean_clips(
    graph: &StepGraph,
    product: &StepEntity,
    world_mat: &Mat4,
    units: &UnitContext,
) -> Vec<HalfSpaceClip> {
    let mut clips = Vec::new();
    let Some(rep_shape_id) = product.arg(6).and_then(|v| v.as_ref()) else {
        return clips;
    };
    let Some(rep_shape) = graph.get(rep_shape_id) else {
        return clips;
    };
    let Some(rep_ids) = rep_shape.arg(2).and_then(|v| v.as_ref_list()) else {
        return clips;
    };
    for rid in rep_ids {
        let Some(rep) = graph.get(rid) else {
            continue;
        };
        let rep_ident = rep
            .arg(1)
            .and_then(|v| v.as_str())
            .unwrap_or("")
            .to_ascii_uppercase();
        if matches!(
            rep_ident.as_str(),
            "AXIS" | "BOX" | "FOOTPRINT" | "SURVEYPOINTS" | "ANNOTATION"
        ) {
            continue;
        }
        if let Some(items) = rep.arg(3).and_then(|v| v.as_ref_list()) {
            for item_id in items {
                collect_boolean_clips_in_item(graph, item_id, world_mat, units, 0, &mut clips);
            }
        }
    }
    clips
}

fn collect_boolean_clips_in_item(
    graph: &StepGraph,
    item_id: u64,
    parent_mat: &Mat4,
    units: &UnitContext,
    depth: usize,
    out: &mut Vec<HalfSpaceClip>,
) {
    if depth > 16 {
        return;
    }
    let Some(ent) = graph.get(item_id) else {
        return;
    };
    match ent.entity_type.as_str() {
        "IFCBOOLEANCLIPPINGRESULT" | "IFCBOOLEANRESULT" => {
            if let Some(first_id) = ent.arg(1).and_then(|v| v.as_ref()) {
                collect_boolean_clips_in_item(graph, first_id, parent_mat, units, depth + 1, out);
            }
            let op = ent.arg(0).and_then(|v| v.as_enum()).unwrap_or("DIFFERENCE");
            if op == "DIFFERENCE" {
                if let Some(second_id) = ent.arg(2).and_then(|v| v.as_ref()) {
                    collect_difference_operand_clips(
                        graph,
                        second_id,
                        parent_mat,
                        units,
                        depth + 1,
                        out,
                    );
                }
            }
        }
        "IFCMAPPEDITEM" => {
            let (Some(map_id), Some(target_id)) = (
                ent.arg(0).and_then(|v| v.as_ref()),
                ent.arg(1).and_then(|v| v.as_ref()),
            ) else {
                return;
            };
            let Some(map_ent) = graph.get(map_id) else {
                return;
            };
            let origin_mat = map_ent
                .arg(0)
                .and_then(|v| v.as_ref())
                .map(|oid| resolve_axis2_placement(graph, oid, units))
                .unwrap_or_else(Mat4::identity);
            let target_mat = resolve_cartesian_transform_operator(graph, target_id, units);
            let Some(mapped_rep_id) = map_ent.arg(1).and_then(|v| v.as_ref()) else {
                return;
            };
            let Some(mapped_rep) = graph.get(mapped_rep_id) else {
                return;
            };
            let next_mat = parent_mat.mul(&target_mat).mul(&origin_mat.inverse());
            if let Some(sub_items) = mapped_rep.arg(3).and_then(|v| v.as_ref_list()) {
                for sid in sub_items {
                    collect_boolean_clips_in_item(graph, sid, &next_mat, units, depth + 1, out);
                }
            }
        }
        _ => {}
    }
}

fn parse_halfspace_clip(
    graph: &StepGraph,
    second: &StepEntity,
    parent_mat: &Mat4,
    units: &UnitContext,
) -> Option<HalfSpaceClip> {
    if !matches!(
        second.entity_type.as_str(),
        "IFCHALFSPACESOLID" | "IFCPOLYGONALBOUNDEDHALFSPACE"
    ) {
        return None;
    }
    // BaseSurface(0): IfcPlane(Position), AgreementFlag(1): BOOLEAN
    let surf_id = second.arg(0)?.as_ref()?;
    let surf = graph.get(surf_id)?;
    if surf.entity_type != "IFCPLANE" {
        return None;
    }
    let plane_local = surf
        .arg(0)
        .and_then(|v| v.as_ref())
        .map(|pid| resolve_axis2_placement(graph, pid, units))
        .unwrap_or_else(Mat4::identity);
    let plane_world = parent_mat.mul(&plane_local);
    let plane_origin = plane_world.translation();
    let raw_normal = normalize3(plane_world.z_axis());
    if raw_normal == [0.0, 0.0, 0.0] {
        return None;
    }
    let agreement = second.arg(1).and_then(|v| v.as_bool()).unwrap_or(false);

    // Per ISO 10303-42 `half_space_solid`:
    // AgreementFlag == TRUE  => plane normal points AWAY from half-space material,
    //                           so subtracting the half-space KEEPS dot(P - P0, N) >= 0.
    // AgreementFlag == FALSE => plane normal points INTO half-space material,
    //                           so subtracting the half-space KEEPS dot(P - P0, -N) >= 0.
    let keep_normal = if agreement {
        raw_normal
    } else {
        scale3(raw_normal, -1.0)
    };

    let polygonal_bound = if second.entity_type == "IFCPOLYGONALBOUNDEDHALFSPACE" {
        let b_pos = second
            .arg(2)
            .and_then(|v| v.as_ref())
            .map(|pid| resolve_axis2_placement(graph, pid, units))
            .unwrap_or_else(Mat4::identity);
        let b_world_inv = parent_mat.mul(&b_pos).inverse();
        let b_poly = second
            .arg(3)
            .and_then(|v| v.as_ref())
            .map(|cid| clean_ring_2d(&evaluate_curve_2d(graph, cid, units).points))
            .unwrap_or_default();
        if b_poly.len() >= 3 {
            Some((b_world_inv, b_poly))
        } else {
            None
        }
    } else {
        None
    };

    Some(HalfSpaceClip {
        plane_origin,
        keep_normal,
        polygonal_bound,
    })
}

fn collect_difference_operand_clips(
    graph: &StepGraph,
    operand_id: u64,
    parent_mat: &Mat4,
    units: &UnitContext,
    depth: usize,
    out: &mut Vec<HalfSpaceClip>,
) {
    if depth > 16 {
        return;
    }
    let Some(op_ent) = graph.get(operand_id) else {
        return;
    };
    if let Some(clip) = parse_halfspace_clip(graph, op_ent, parent_mat, units) {
        out.push(clip);
        return;
    }
    // Descend nested `IfcBooleanResult` UNION operands: A - (H1 U H2) = (A - H1) - H2.
    if matches!(
        op_ent.entity_type.as_str(),
        "IFCBOOLEANCLIPPINGRESULT" | "IFCBOOLEANRESULT"
    ) && op_ent.arg(0).and_then(|v| v.as_enum()) == Some("UNION")
    {
        if let Some(a) = op_ent.arg(1).and_then(|v| v.as_ref()) {
            collect_difference_operand_clips(graph, a, parent_mat, units, depth + 1, out);
        }
        if let Some(b) = op_ent.arg(2).and_then(|v| v.as_ref()) {
            collect_difference_operand_clips(graph, b, parent_mat, units, depth + 1, out);
        }
    }
}

fn tessellate_boolean_result(
    graph: &StepGraph,
    ent: &StepEntity,
    parent_mat: &Mat4,
    units: &UnitContext,
    depth: usize,
) -> Mesh3D {
    if depth > 16 {
        return Mesh3D::default();
    }
    // IfcBooleanResult / IfcBooleanClippingResult(Operator(0), FirstOperand(1), SecondOperand(2))
    let op = ent.arg(0).and_then(|v| v.as_enum()).unwrap_or("DIFFERENCE");
    let Some(first_id) = ent.arg(1).and_then(|v| v.as_ref()) else {
        return Mesh3D::default();
    };
    let mut first_mesh =
        evaluate_representation_item(graph, first_id, parent_mat, units, depth + 1);
    let Some(second_id) = ent.arg(2).and_then(|v| v.as_ref()) else {
        return first_mesh;
    };
    let Some(second) = graph.get(second_id) else {
        return first_mesh;
    };

    match op {
        "UNION" => {
            let second_mesh =
                evaluate_representation_item(graph, second_id, parent_mat, units, depth + 1);
            if !second_mesh.is_empty() {
                first_mesh.append(&second_mesh);
            }
            first_mesh
        }
        "INTERSECTION" => {
            if let Some(clip) = parse_halfspace_clip(graph, second, parent_mat, units) {
                clip_mesh_by_halfspace(
                    &first_mesh,
                    clip.plane_origin,
                    scale3(clip.keep_normal, -1.0),
                    clip.polygonal_bound.as_ref(),
                )
            } else if matches!(
                second.entity_type.as_str(),
                "IFCBOOLEANRESULT" | "IFCBOOLEANCLIPPINGRESULT"
            ) {
                let mut sub_clips = Vec::new();
                collect_difference_operand_clips(
                    graph,
                    second_id,
                    parent_mat,
                    units,
                    depth + 1,
                    &mut sub_clips,
                );
                let mut m = first_mesh;
                for clip in &sub_clips {
                    m = clip_mesh_by_halfspace(
                        &m,
                        clip.plane_origin,
                        scale3(clip.keep_normal, -1.0),
                        clip.polygonal_bound.as_ref(),
                    );
                }
                m
            } else {
                first_mesh
            }
        }
        _ => {
            if first_mesh.is_empty() {
                return first_mesh;
            }
            apply_difference_operand(graph, first_mesh, second, parent_mat, units, depth + 1)
        }
    }
}

fn apply_difference_operand(
    graph: &StepGraph,
    first_mesh: Mesh3D,
    second: &StepEntity,
    parent_mat: &Mat4,
    units: &UnitContext,
    depth: usize,
) -> Mesh3D {
    if depth > 16 {
        return first_mesh;
    }
    if let Some(clip) = parse_halfspace_clip(graph, second, parent_mat, units) {
        return clip_mesh_by_halfspace(
            &first_mesh,
            clip.plane_origin,
            clip.keep_normal,
            clip.polygonal_bound.as_ref(),
        );
    }
    // Nested boolean operand descent.
    if matches!(
        second.entity_type.as_str(),
        "IFCBOOLEANRESULT" | "IFCBOOLEANCLIPPINGRESULT"
    ) {
        let sub_op = second
            .arg(0)
            .and_then(|v| v.as_enum())
            .unwrap_or("DIFFERENCE");
        let sub_first = second
            .arg(1)
            .and_then(|v| v.as_ref())
            .and_then(|id| graph.get(id));
        let sub_second = second
            .arg(2)
            .and_then(|v| v.as_ref())
            .and_then(|id| graph.get(id));
        match (sub_op, sub_first, sub_second) {
            // A - (S1 U S2) = (A - S1) - S2
            ("UNION", Some(s1), Some(s2)) => {
                let after_s1 =
                    apply_difference_operand(graph, first_mesh, s1, parent_mat, units, depth + 1);
                return apply_difference_operand(graph, after_s1, s2, parent_mat, units, depth + 1);
            }
            // A - (H1 - H2) = (A - H1) U (A ∩ H2) when H1, H2 are halfspaces.
            ("DIFFERENCE", Some(s1), Some(s2)) => {
                if let (Some(c1), Some(c2)) = (
                    parse_halfspace_clip(graph, s1, parent_mat, units),
                    parse_halfspace_clip(graph, s2, parent_mat, units),
                ) {
                    let mut keep_outside_h1 = clip_mesh_by_halfspace(
                        &first_mesh,
                        c1.plane_origin,
                        c1.keep_normal,
                        c1.polygonal_bound.as_ref(),
                    );
                    let keep_inside_h2 = clip_mesh_by_halfspace(
                        &first_mesh,
                        c2.plane_origin,
                        scale3(c2.keep_normal, -1.0),
                        c2.polygonal_bound.as_ref(),
                    );
                    keep_outside_h1.append(&keep_inside_h2);
                    return keep_outside_h1;
                }
                // Fallback: descend operand as an evaluated solid difference.
                return apply_difference_operand(
                    graph,
                    first_mesh,
                    s1,
                    parent_mat,
                    units,
                    depth + 1,
                );
            }
            // A - (H1 ∩ H2) = (A - H1) U (A - H2) — exact union for halfspaces,
            // approximated only when non-halfspace operands occur.
            ("INTERSECTION", Some(s1), Some(s2)) => {
                if let (Some(c1), Some(c2)) = (
                    parse_halfspace_clip(graph, s1, parent_mat, units),
                    parse_halfspace_clip(graph, s2, parent_mat, units),
                ) {
                    let mut outside_h1 = clip_mesh_by_halfspace(
                        &first_mesh,
                        c1.plane_origin,
                        c1.keep_normal,
                        c1.polygonal_bound.as_ref(),
                    );
                    let h1_inside = clip_mesh_by_halfspace(
                        &first_mesh,
                        c1.plane_origin,
                        scale3(c1.keep_normal, -1.0),
                        c1.polygonal_bound.as_ref(),
                    );
                    let inside_h1_outside_h2 = clip_mesh_by_halfspace(
                        &h1_inside,
                        c2.plane_origin,
                        c2.keep_normal,
                        c2.polygonal_bound.as_ref(),
                    );
                    outside_h1.append(&inside_h1_outside_h2);
                    return outside_h1;
                }
            }
            _ => {}
        }
    }
    first_mesh
}

/// Clip a 3D triangle mesh against the half-space `{ P : dot(P - plane_pt, keep_normal) >= 0 }`,
/// generating clean clipped triangles and closing the planar cut cap!
pub fn clip_mesh_by_halfspace(
    mesh: &Mesh3D,
    plane_pt: [f64; 3],
    keep_normal: [f64; 3],
    polygonal_bound: Option<&(Mat4, Vec<[f64; 2]>)>,
) -> Mesh3D {
    let mut out = Mesh3D::default();
    let mut cut_segments: Vec<([f64; 3], [f64; 3])> = Vec::new();
    let eps = 1e-7;

    for tri in &mesh.indices {
        let p0 = mesh.positions[tri[0] as usize];
        let p1 = mesh.positions[tri[1] as usize];
        let p2 = mesh.positions[tri[2] as usize];

        if let Some((inv_mat, bound_poly)) = polygonal_bound {
            let centroid = scale3(add3(add3(p0, p1), p2), 1.0 / 3.0);
            let local_c = inv_mat.transform_point(centroid);
            if !point_in_polygon_2d([local_c[0], local_c[1]], bound_poly) {
                push_triangle(&mut out, p0, p1, p2);
                continue;
            }
        }

        let verts = [p0, p1, p2];
        let dists = [
            dot3(sub3(p0, plane_pt), keep_normal),
            dot3(sub3(p1, plane_pt), keep_normal),
            dot3(sub3(p2, plane_pt), keep_normal),
        ];

        let mut poly: Vec<[f64; 3]> = Vec::with_capacity(4);
        let mut cut_pts: Vec<[f64; 3]> = Vec::new();

        for i in 0..3 {
            let j = (i + 1) % 3;
            let vi = verts[i];
            let vj = verts[j];
            let di = dists[i];
            let dj = dists[j];

            let in_i = di >= -eps;

            if in_i {
                poly.push(vi);
            }
            if (di > eps && dj < -eps) || (di < -eps && dj > eps) {
                let t = di / (di - dj);
                let inter = add3(vi, scale3(sub3(vj, vi), t));
                poly.push(inter);
                cut_pts.push(inter);
            } else if di.abs() <= eps {
                cut_pts.push(vi);
            }
        }

        if cut_pts.len() >= 2 {
            let a = cut_pts[0];
            let b = cut_pts[1];
            if dot3(sub3(b, a), sub3(b, a)) > 1e-12 {
                cut_segments.push((a, b));
            }
        }

        if poly.len() >= 3 {
            for k in 1..(poly.len() - 1) {
                push_triangle(&mut out, poly[0], poly[k], poly[k + 1]);
            }
        }
    }

    // Close the planar cut face if cut segments form a loop/polygon
    if cut_segments.len() >= 3 {
        let cap_normal = scale3(keep_normal, -1.0);
        let (u_axis, v_axis, _) = build_axes_3d(Some(cap_normal), None);
        let mut unique_3d: Vec<[f64; 3]> = Vec::new();
        for (a, b) in &cut_segments {
            for p in [a, b] {
                if !unique_3d
                    .iter()
                    .any(|q| dot3(sub3(*q, *p), sub3(*q, *p)) < 1e-9)
                {
                    unique_3d.push(*p);
                }
            }
        }
        if unique_3d.len() >= 3 {
            // Order convex/star cut loop around centroid in 2D cut plane
            let mut center = [0.0, 0.0, 0.0];
            for p in &unique_3d {
                center = add3(center, *p);
            }
            center = scale3(center, 1.0 / (unique_3d.len() as f64));
            unique_3d.sort_by(|a, b| {
                let da = sub3(*a, center);
                let db = sub3(*b, center);
                let ang_a = dot3(da, v_axis).atan2(dot3(da, u_axis));
                let ang_b = dot3(db, v_axis).atan2(dot3(db, u_axis));
                ang_a
                    .partial_cmp(&ang_b)
                    .unwrap_or(std::cmp::Ordering::Equal)
            });
            for k in 1..(unique_3d.len() - 1) {
                push_triangle_with_normal(
                    &mut out,
                    unique_3d[0],
                    unique_3d[k],
                    unique_3d[k + 1],
                    cap_normal,
                );
            }
        }
    }

    // Recompute boundary/crease edges
    if out.edges.is_empty() && !out.indices.is_empty() {
        for &[a, b, c] in &out.indices {
            out.edges.push([a, b]);
            out.edges.push([b, c]);
        }
    }

    out
}

fn tessellate_faceted_brep(
    graph: &StepGraph,
    ent: &StepEntity,
    parent_mat: &Mat4,
    units: &UnitContext,
) -> Mesh3D {
    let mut mesh = Mesh3D::default();
    if let Some(outer_shell_id) = ent.arg(0).and_then(|v| v.as_ref()) {
        tessellate_shell(graph, outer_shell_id, parent_mat, units, &mut mesh);
    }
    if let Some(void_shells) = ent.arg(1).and_then(|v| v.as_ref_list()) {
        for vid in void_shells {
            tessellate_shell(graph, vid, parent_mat, units, &mut mesh);
        }
    }
    mesh
}

fn tessellate_surface_model(
    graph: &StepGraph,
    ent: &StepEntity,
    parent_mat: &Mat4,
    units: &UnitContext,
) -> Mesh3D {
    let mut mesh = Mesh3D::default();
    if let Some(shells) = ent.arg(0).and_then(|v| v.as_ref_list()) {
        for sid in shells {
            tessellate_shell(graph, sid, parent_mat, units, &mut mesh);
        }
    }
    mesh
}

fn tessellate_shell(
    graph: &StepGraph,
    shell_id: u64,
    parent_mat: &Mat4,
    units: &UnitContext,
    mesh: &mut Mesh3D,
) {
    let Some(shell) = graph.get(shell_id) else {
        return;
    };
    let Some(face_ids) = shell.arg(0).and_then(|v| v.as_ref_list()) else {
        return;
    };
    let flip_winding = parent_mat.determinant3() < 0.0;
    for fid in face_ids {
        let Some(face) = graph.get(fid) else {
            continue;
        };
        let Some(bound_ids) = face.arg(0).and_then(|v| v.as_ref_list()) else {
            continue;
        };
        let mut outer_3d: Option<Vec<[f64; 3]>> = None;
        let mut holes_3d: Vec<Vec<[f64; 3]>> = Vec::new();

        for bid in bound_ids {
            let Some(bound) = graph.get(bid) else {
                continue;
            };
            let Some(loop_id) = bound.arg(0).and_then(|v| v.as_ref()) else {
                continue;
            };
            let orientation = bound.arg(1).and_then(|v| v.as_bool()).unwrap_or(true);
            let Some(poly_loop) = graph.get(loop_id) else {
                continue;
            };
            let Some(pt_ids) = poly_loop.arg(0).and_then(|v| v.as_ref_list()) else {
                continue;
            };
            let mut pts: Vec<[f64; 3]> = pt_ids
                .iter()
                .filter_map(|&pid| read_cartesian_point3(graph, pid, units))
                .map(|p| parent_mat.transform_point(p))
                .collect();
            if !orientation ^ flip_winding {
                pts.reverse();
            }
            if pts.len() < 3 {
                continue;
            }
            if bound.entity_type == "IFCFACEOUTERBOUND" || outer_3d.is_none() {
                if let Some(prev) = outer_3d.replace(pts) {
                    holes_3d.push(prev);
                }
            } else {
                holes_3d.push(pts);
            }
        }

        if let Some(outer_pts) = outer_3d {
            append_planar_face_3d(mesh, &outer_pts, &holes_3d);
        }
    }
}

fn append_planar_face_3d(mesh: &mut Mesh3D, outer_3d: &[[f64; 3]], holes_3d: &[Vec<[f64; 3]>]) {
    if outer_3d.len() < 3 {
        return;
    }
    let normal = newell_normal_3d(outer_3d);
    if normal == [0.0, 0.0, 0.0] {
        return;
    }
    let origin = outer_3d[0];
    let (u_axis, v_axis, _) = build_axes_3d(Some(normal), None);

    let project = |p: [f64; 3]| -> [f64; 2] {
        let d = sub3(p, origin);
        [dot3(d, u_axis), dot3(d, v_axis)]
    };

    let outer_2d: Vec<[f64; 2]> = outer_3d.iter().map(|&p| project(p)).collect();
    let holes_2d: Vec<Vec<[f64; 2]>> = holes_3d
        .iter()
        .map(|h| h.iter().map(|&p| project(p)).collect())
        .collect();

    let (pts_2d, tris) = triangulate_polygon_with_holes(&outer_2d, &holes_2d);
    if tris.is_empty() {
        return;
    }

    let base = mesh.positions.len() as u32;
    for p2 in &pts_2d {
        let p3 = add3(origin, add3(scale3(u_axis, p2[0]), scale3(v_axis, p2[1])));
        mesh.positions.push(p3);
        mesh.normals.push(normal);
    }
    for &[a, b, c] in &tris {
        mesh.indices.push([base + a, base + b, base + c]);
    }
    let n_outer = clean_ring_2d(&outer_2d).len() as u32;
    for i in 0..n_outer {
        mesh.edges.push([base + i, base + ((i + 1) % n_outer)]);
    }
}

pub fn newell_normal_3d(pts: &[[f64; 3]]) -> [f64; 3] {
    let mut n = [0.0, 0.0, 0.0];
    for i in 0..pts.len() {
        let curr = pts[i];
        let next = pts[(i + 1) % pts.len()];
        n[0] += (curr[1] - next[1]) * (curr[2] + next[2]);
        n[1] += (curr[2] - next[2]) * (curr[0] + next[0]);
        n[2] += (curr[0] - next[0]) * (curr[1] + next[1]);
    }
    normalize3(n)
}

fn tessellate_triangulated_face_set(
    graph: &StepGraph,
    ent: &StepEntity,
    parent_mat: &Mat4,
    units: &UnitContext,
) -> Mesh3D {
    // IfcTriangulatedFaceSet(Coordinates(0), Normals(1), Closed(2), CoordIndex(3), PnIndex(4))
    let Some(coord_id) = ent.arg(0).and_then(|v| v.as_ref()) else {
        return Mesh3D::default();
    };
    let coords = read_point_list_3d(graph, coord_id, units);
    if coords.is_empty() {
        return Mesh3D::default();
    }
    let pn_index: Option<Vec<usize>> = ent.arg(4).and_then(|v| v.as_list()).map(|list| {
        list.iter()
            .filter_map(|x| x.as_i64())
            .filter(|&i| i >= 1)
            .map(|i| (i - 1) as usize)
            .collect()
    });

    let resolve_pt = |one_based: i64| -> Option<[f64; 3]> {
        if one_based < 1 {
            return None;
        }
        let idx = (one_based - 1) as usize;
        let coord_idx = if let Some(pn) = &pn_index {
            *pn.get(idx)?
        } else {
            idx
        };
        coords
            .get(coord_idx)
            .map(|&p| parent_mat.transform_point(p))
    };

    let mut mesh = Mesh3D::default();
    let flip = parent_mat.determinant3() < 0.0;

    if let Some(tri_list) = ent.arg(3).and_then(|v| v.as_list()) {
        for tri_val in tri_list {
            let Some(items) = tri_val.as_list() else {
                continue;
            };
            if items.len() < 3 {
                continue;
            }
            let (Some(i0), Some(i1), Some(i2)) = (
                items[0].as_i64().and_then(resolve_pt),
                items[1].as_i64().and_then(resolve_pt),
                items[2].as_i64().and_then(resolve_pt),
            ) else {
                continue;
            };
            if flip {
                push_triangle(&mut mesh, i0, i2, i1);
            } else {
                push_triangle(&mut mesh, i0, i1, i2);
            }
        }
    }
    mesh
}

fn tessellate_polygonal_face_set(
    graph: &StepGraph,
    ent: &StepEntity,
    parent_mat: &Mat4,
    units: &UnitContext,
) -> Mesh3D {
    // IfcPolygonalFaceSet(Coordinates(0), Closed(1), Faces(2), PnIndex(3))
    let Some(coord_id) = ent.arg(0).and_then(|v| v.as_ref()) else {
        return Mesh3D::default();
    };
    let coords = read_point_list_3d(graph, coord_id, units);
    if coords.is_empty() {
        return Mesh3D::default();
    }
    let pn_index: Option<Vec<usize>> = ent.arg(3).and_then(|v| v.as_list()).map(|list| {
        list.iter()
            .filter_map(|x| x.as_i64())
            .filter(|&i| i >= 1)
            .map(|i| (i - 1) as usize)
            .collect()
    });

    let resolve_pt = |one_based: i64| -> Option<[f64; 3]> {
        if one_based < 1 {
            return None;
        }
        let idx = (one_based - 1) as usize;
        let coord_idx = if let Some(pn) = &pn_index {
            *pn.get(idx)?
        } else {
            idx
        };
        coords
            .get(coord_idx)
            .map(|&p| parent_mat.transform_point(p))
    };

    let mut mesh = Mesh3D::default();
    let flip_winding = parent_mat.determinant3() < 0.0;
    if let Some(face_ids) = ent.arg(2).and_then(|v| v.as_ref_list()) {
        for fid in face_ids {
            let Some(face_ent) = graph.get(fid) else {
                continue;
            };
            let Some(outer_list) = face_ent.arg(0).and_then(|v| v.as_list()) else {
                continue;
            };
            let mut outer_pts: Vec<[f64; 3]> = outer_list
                .iter()
                .filter_map(|x| x.as_i64())
                .filter_map(resolve_pt)
                .collect();
            if flip_winding {
                outer_pts.reverse();
            }

            let mut holes: Vec<Vec<[f64; 3]>> = Vec::new();
            if face_ent.entity_type == "IFCINDEXEDPOLYGONALFACEWITHVOIDS" {
                if let Some(inner_loops) = face_ent.arg(1).and_then(|v| v.as_list()) {
                    for loop_val in inner_loops {
                        if let Some(loop_indices) = loop_val.as_list() {
                            let mut h_pts: Vec<[f64; 3]> = loop_indices
                                .iter()
                                .filter_map(|x| x.as_i64())
                                .filter_map(resolve_pt)
                                .collect();
                            if h_pts.len() >= 3 {
                                if flip_winding {
                                    h_pts.reverse();
                                }
                                holes.push(h_pts);
                            }
                        }
                    }
                }
            }
            append_planar_face_3d(&mut mesh, &outer_pts, &holes);
        }
    }
    mesh
}

pub fn mesh_to_faceset(mesh: &Mesh3D) -> FaceSet {
    let faces = mesh
        .indices
        .iter()
        .map(|&[a, b, c]| RadialFace {
            outer_loop: vec![a, b, c],
            hole_loops: Vec::new(),
            material: None,
        })
        .collect();
    FaceSet {
        vertices: mesh.positions.clone(),
        edges: mesh.edges.clone(),
        faces,
    }
}

/// Build an exact 3D wall mesh with rectangular window/door opening cutouts along a straight
/// or polyline wall axis!
pub fn build_wall_mesh_with_openings(
    axis: &[Curve2],
    thickness: f64,
    base_z: f64,
    height: f64,
    openings: &[(f64, f64, f64, f64)], // (offset_start_m, width_m, sill_m, height_m)
) -> Mesh3D {
    let mut mesh = Mesh3D::default();
    if axis.is_empty() || thickness <= 1e-6 || height <= 1e-6 {
        return mesh;
    }

    let half_t = 0.5 * thickness;
    let mut running_offset = 0.0;

    for seg in axis {
        match seg {
            Curve2::Line { start, end } => {
                let dx = end[0] - start[0];
                let dy = end[1] - start[1];
                let seg_len = dx.hypot(dy);
                if seg_len < 1e-6 {
                    continue;
                }
                let ux = dx / seg_len;
                let uy = dy / seg_len;
                let nx = -uy;
                let ny = ux;

                // Collect openings overlapping this segment
                let mut holes_2d: Vec<Vec<[f64; 2]>> = Vec::new();
                for &(o_off, o_w, o_sill, o_h) in openings {
                    let s0 = (o_off - running_offset).clamp(0.0, seg_len);
                    let s1 = (o_off + o_w - running_offset).clamp(0.0, seg_len);
                    let z0 = o_sill.clamp(0.0, height);
                    let z1 = (o_sill + o_h).clamp(0.0, height);
                    if s1 - s0 > 1e-4 && z1 - z0 > 1e-4 {
                        holes_2d.push(vec![[s0, z0], [s0, z1], [s1, z1], [s1, z0]]);
                    }
                }

                // Wall elevation profile in (s, z_rel) coordinates extruded across thickness [-half_t..+half_t]
                let outer_elev = vec![[0.0, 0.0], [seg_len, 0.0], [seg_len, height], [0.0, height]];
                let (pts2d, tris2d) = triangulate_polygon_with_holes(&outer_elev, &holes_2d);

                let map_pt = |s: f64, z_rel: f64, side: f64| -> [f64; 3] {
                    [
                        start[0] + ux * s + nx * side,
                        start[1] + uy * s + ny * side,
                        base_z + z_rel,
                    ]
                };

                // Front face (+half_t, normal +n) — note in (s, z): X=u, Y=(0,0,1), X cross Y = (uy, -ux, 0) = -n!
                // So front (+n) reverses triangle order; back (-n) uses normal triangle order.
                let n_plus = [nx, ny, 0.0];
                let n_minus = [-nx, -ny, 0.0];

                let base_front = mesh.positions.len() as u32;
                for &[s, z] in &pts2d {
                    mesh.positions.push(map_pt(s, z, half_t));
                    mesh.normals.push(n_plus);
                }
                for &[a, b, c] in &tris2d {
                    mesh.indices
                        .push([base_front + a, base_front + c, base_front + b]);
                }

                let base_back = mesh.positions.len() as u32;
                for &[s, z] in &pts2d {
                    mesh.positions.push(map_pt(s, z, -half_t));
                    mesh.normals.push(n_minus);
                }
                for &[a, b, c] in &tris2d {
                    mesh.indices
                        .push([base_back + a, base_back + b, base_back + c]);
                }

                // Perimeter strips (outer elevation rectangle + each opening jamb/sill/lintel)
                let mut all_loops = vec![outer_elev];
                all_loops.extend(holes_2d);
                for loop_pts in &all_loops {
                    for i in 0..loop_pts.len() {
                        let a = loop_pts[i];
                        let b = loop_pts[(i + 1) % loop_pts.len()];
                        let v0 = map_pt(a[0], a[1], -half_t);
                        let v1 = map_pt(a[0], a[1], half_t);
                        let v2 = map_pt(b[0], b[1], half_t);
                        let v3 = map_pt(b[0], b[1], -half_t);
                        push_quad(&mut mesh, v0, v1, v2, v3);
                        let qb = (mesh.positions.len() - 4) as u32;
                        mesh.edges.push([qb, qb + 3]);
                        mesh.edges.push([qb + 1, qb + 2]);
                    }
                }

                running_offset += seg_len;
            }
            Curve2::Arc {
                center,
                radius,
                start_angle_rad,
                end_angle_rad,
                ccw,
            } => {
                // Discretize curved wall segment into clean chord prisms
                let steps = 16usize;
                let mut sweep = if *ccw {
                    end_angle_rad - start_angle_rad
                } else {
                    start_angle_rad - end_angle_rad
                };
                while sweep <= 0.0 {
                    sweep += TAU;
                }
                let mut sub_lines = Vec::with_capacity(steps);
                for k in 0..steps {
                    let t0 = (k as f64) / (steps as f64);
                    let t1 = ((k + 1) as f64) / (steps as f64);
                    let a0 = if *ccw {
                        start_angle_rad + t0 * sweep
                    } else {
                        start_angle_rad - t0 * sweep
                    };
                    let a1 = if *ccw {
                        start_angle_rad + t1 * sweep
                    } else {
                        start_angle_rad - t1 * sweep
                    };
                    sub_lines.push(Curve2::Line {
                        start: [center[0] + radius * a0.cos(), center[1] + radius * a0.sin()],
                        end: [center[0] + radius * a1.cos(), center[1] + radius * a1.sin()],
                    });
                }
                mesh.append(&build_wall_mesh_with_openings(
                    &sub_lines,
                    thickness,
                    base_z,
                    height,
                    &[],
                ));
                running_offset += radius.abs() * sweep;
            }
        }
    }

    mesh
}

pub fn push_triangle(mesh: &mut Mesh3D, p0: [f64; 3], p1: [f64; 3], p2: [f64; 3]) {
    let n = normalize3(cross3(sub3(p1, p0), sub3(p2, p0)));
    push_triangle_with_normal(mesh, p0, p1, p2, n);
}

pub fn push_triangle_with_normal(
    mesh: &mut Mesh3D,
    p0: [f64; 3],
    p1: [f64; 3],
    p2: [f64; 3],
    n: [f64; 3],
) {
    let base = mesh.positions.len() as u32;
    mesh.positions.extend_from_slice(&[p0, p1, p2]);
    mesh.normals.extend_from_slice(&[n, n, n]);
    mesh.indices.push([base, base + 1, base + 2]);
}

pub fn push_quad(mesh: &mut Mesh3D, p0: [f64; 3], p1: [f64; 3], p2: [f64; 3], p3: [f64; 3]) {
    let n = normalize3(cross3(sub3(p1, p0), sub3(p2, p0)));
    let base = mesh.positions.len() as u32;
    mesh.positions.extend_from_slice(&[p0, p1, p2, p3]);
    mesh.normals.extend_from_slice(&[n, n, n, n]);
    mesh.indices.push([base, base + 1, base + 2]);
    mesh.indices.push([base, base + 2, base + 3]);
}

// ============================================================================
// Analytical Wall Axis, Vertical Face Clustering & Footprint Extraction
// ============================================================================

/// Derive a wall's centerline segment and perpendicular thickness from a 2D footprint profile.
/// Accumulates total edge length per undirected direction (modulo PI, 0.5° tolerance) so arbitrary
/// angles (e.g. `1.37°`), swapped local X/Y axes, and notched/segmented profiles are handled
/// without any Manhattan snapping.
pub fn derive_principal_axis_from_profile(profile: &Profile2D) -> Option<(Vec<Curve2>, f64)> {
    let pts = &profile.outer;
    if pts.len() < 3 {
        return None;
    }

    // (accumulated_len, weighted_ux, weighted_uy) in canonical half-plane (ux > 0 or ux == 0 && uy > 0)
    let mut buckets: Vec<(f64, f64, f64)> = Vec::new();
    let cos_tol = (0.5_f64.to_radians()).cos();
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let len = dx.hypot(dy);
        if len < 1e-5 {
            continue;
        }
        let mut ux = dx / len;
        let mut uy = dy / len;
        if ux < -1e-9 || (ux.abs() <= 1e-9 && uy < 0.0) {
            ux = -ux;
            uy = -uy;
        }
        if let Some(bucket) = buckets.iter_mut().find(|(w, bx, by)| {
            let bl = bx.hypot(*by).max(1e-12);
            let dot = (ux * (*bx) + uy * (*by)) / bl;
            let _ = w;
            dot >= cos_tol
        }) {
            bucket.0 += len;
            bucket.1 += ux * len;
            bucket.2 += uy * len;
        } else {
            buckets.push((len, ux * len, uy * len));
        }
    }

    let (_, wx, wy) = buckets
        .into_iter()
        .max_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal))?;
    let wlen = wx.hypot(wy);
    if wlen < 1e-5 {
        return None;
    }
    let dir = [wx / wlen, wy / wlen];
    let perp = [-dir[1], dir[0]];
    let origin = pts[0];

    let mut min_u = f64::INFINITY;
    let mut max_u = f64::NEG_INFINITY;
    let mut min_v = f64::INFINITY;
    let mut max_v = f64::NEG_INFINITY;
    for &p in pts {
        let rx = p[0] - origin[0];
        let ry = p[1] - origin[1];
        let u = rx * dir[0] + ry * dir[1];
        let v = rx * perp[0] + ry * perp[1];
        min_u = min_u.min(u);
        max_u = max_u.max(u);
        min_v = min_v.min(v);
        max_v = max_v.max(v);
    }
    if max_u - min_u < 1e-5 {
        return None;
    }
    let mid_v = 0.5 * (min_v + max_v);
    let start = [
        origin[0] + dir[0] * min_u + perp[0] * mid_v,
        origin[1] + dir[1] * min_u + perp[1] * mid_v,
    ];
    let end = [
        origin[0] + dir[0] * max_u + perp[0] * mid_v,
        origin[1] + dir[1] * max_u + perp[1] * mid_v,
    ];
    let thick = (max_v - min_v).max(0.02);
    Some((vec![Curve2::Line { start, end }], thick))
}

/// Derive a wall's exact centerline axis and thickness by clustering opposite parallel vertical
/// planar faces on a B-Rep / `IfcFacetedBrep` / `IfcPolygonalFaceSet` / `IfcTriangulatedFaceSet`
/// mesh. Preserves arbitrary wall angles without Manhattan snapping.
pub fn derive_wall_axis_from_vertical_faces(mesh: &Mesh3D) -> Option<(Vec<Curve2>, f64)> {
    if mesh.indices.is_empty() || mesh.positions.len() < 3 {
        return None;
    }

    #[derive(Clone)]
    struct PlaneCluster {
        normal_sum: [f64; 2],
        area: f64,
        point_weighted: [f64; 2],
        pts_xy: Vec<[f64; 2]>,
    }

    impl PlaneCluster {
        fn normal(&self) -> [f64; 2] {
            let l = self.normal_sum[0].hypot(self.normal_sum[1]).max(1e-12);
            [self.normal_sum[0] / l, self.normal_sum[1] / l]
        }
        fn centroid(&self) -> [f64; 2] {
            let a = self.area.max(1e-12);
            [self.point_weighted[0] / a, self.point_weighted[1] / a]
        }
    }

    let cos_same = (1.0_f64.to_radians()).cos();
    let cos_opp = -(1.5_f64.to_radians()).cos();
    let mut clusters: Vec<PlaneCluster> = Vec::new();

    for tri in &mesh.indices {
        let p0 = mesh.positions[tri[0] as usize];
        let p1 = mesh.positions[tri[1] as usize];
        let p2 = mesh.positions[tri[2] as usize];
        let cross = cross3(sub3(p1, p0), sub3(p2, p0));
        let dbl_area = (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt();
        if dbl_area < 1e-8 {
            continue;
        }
        let area = 0.5 * dbl_area;
        let n = [
            cross[0] / dbl_area,
            cross[1] / dbl_area,
            cross[2] / dbl_area,
        ];
        // Keep vertical faces (near-horizontal normal)
        if n[2].abs() > 0.15 {
            continue;
        }
        let nl = n[0].hypot(n[1]);
        if nl < 1e-6 {
            continue;
        }
        let nh = [n[0] / nl, n[1] / nl];
        let c = [(p0[0] + p1[0] + p2[0]) / 3.0, (p0[1] + p1[1] + p2[1]) / 3.0];
        let d = nh[0] * c[0] + nh[1] * c[1];

        let mut merged = false;
        for cl in &mut clusters {
            let cn = cl.normal();
            if cn[0] * nh[0] + cn[1] * nh[1] >= cos_same {
                let cc = cl.centroid();
                let cd = cn[0] * cc[0] + cn[1] * cc[1];
                if (d - cd).abs() <= 0.015 {
                    cl.normal_sum[0] += nh[0] * area;
                    cl.normal_sum[1] += nh[1] * area;
                    cl.point_weighted[0] += c[0] * area;
                    cl.point_weighted[1] += c[1] * area;
                    cl.area += area;
                    cl.pts_xy.push([p0[0], p0[1]]);
                    cl.pts_xy.push([p1[0], p1[1]]);
                    cl.pts_xy.push([p2[0], p2[1]]);
                    merged = true;
                    break;
                }
            }
        }
        if !merged {
            clusters.push(PlaneCluster {
                normal_sum: [nh[0] * area, nh[1] * area],
                area,
                point_weighted: [c[0] * area, c[1] * area],
                pts_xy: vec![[p0[0], p0[1]], [p1[0], p1[1]], [p2[0], p2[1]]],
            });
        }
    }

    // Score opposite parallel vertical plane pairs by min(area_i, area_j) * tangent overlap
    let mut best_score = 0.0_f64;
    let mut best_result: Option<(Vec<Curve2>, f64)> = None;

    for i in 0..clusters.len() {
        let ni = clusters[i].normal();
        let ci = clusters[i].centroid();
        for j in (i + 1)..clusters.len() {
            let nj = clusters[j].normal();
            if ni[0] * nj[0] + ni[1] * nj[1] > cos_opp {
                continue;
            }
            let avg_n_raw = [ni[0] - nj[0], ni[1] - nj[1]];
            let anl = avg_n_raw[0].hypot(avg_n_raw[1]);
            if anl < 1e-6 {
                continue;
            }
            let n_dir = [avg_n_raw[0] / anl, avg_n_raw[1] / anl];
            let t_dir = [-n_dir[1], n_dir[0]];
            let cj = clusters[j].centroid();
            let dist = ((ci[0] - cj[0]) * n_dir[0] + (ci[1] - cj[1]) * n_dir[1]).abs();
            if !(0.03..=1.5).contains(&dist) {
                continue;
            }

            let span = |pts: &[[f64; 2]]| -> (f64, f64) {
                let mut mn = f64::INFINITY;
                let mut mx = f64::NEG_INFINITY;
                for p in pts {
                    let u = p[0] * t_dir[0] + p[1] * t_dir[1];
                    mn = mn.min(u);
                    mx = mx.max(u);
                }
                (mn, mx)
            };
            let (i_min, i_max) = span(&clusters[i].pts_xy);
            let (j_min, j_max) = span(&clusters[j].pts_xy);
            let overlap = i_max.min(j_max) - i_min.max(j_min);
            if overlap <= 0.05 {
                continue;
            }
            let score = clusters[i].area.min(clusters[j].area) * overlap;
            if score > best_score {
                best_score = score;
                let d_i = ci[0] * n_dir[0] + ci[1] * n_dir[1];
                let d_j = cj[0] * n_dir[0] + cj[1] * n_dir[1];
                let mid_n = 0.5 * (d_i + d_j);
                let s_min = i_min.min(j_min);
                let s_max = i_max.max(j_max);
                let start = [
                    t_dir[0] * s_min + n_dir[0] * mid_n,
                    t_dir[1] * s_min + n_dir[1] * mid_n,
                ];
                let end = [
                    t_dir[0] * s_max + n_dir[0] * mid_n,
                    t_dir[1] * s_max + n_dir[1] * mid_n,
                ];
                best_result = Some((vec![Curve2::Line { start, end }], dist));
            }
        }
    }

    best_result
}

/// Extracted 2D outer polygon and inner hole loops: `(outer_ring, hole_rings)`.
pub type FootprintWithHoles = (Vec<[f64; 2]>, Vec<Vec<[f64; 2]>>);

/// Extract a true 2D horizontal footprint polygon and any inner hole loops by chaining the
/// boundary edges of the largest horizontal planar face level in `mesh`.
pub fn extract_horizontal_footprint_with_holes(mesh: &Mesh3D) -> Option<FootprintWithHoles> {
    use std::collections::HashMap;

    if mesh.indices.is_empty() || mesh.positions.len() < 3 {
        return None;
    }

    struct HorizTri {
        p: [[f64; 2]; 3],
        z_avg: f64,
        area: f64,
        upward: bool,
    }

    let mut tris_strict: Vec<HorizTri> = Vec::new();
    let mut tris_sloped_up: Vec<HorizTri> = Vec::new();

    for tri in &mesh.indices {
        let p0 = mesh.positions[tri[0] as usize];
        let p1 = mesh.positions[tri[1] as usize];
        let p2 = mesh.positions[tri[2] as usize];
        let cross = cross3(sub3(p1, p0), sub3(p2, p0));
        let dbl_area = (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt();
        if dbl_area < 1e-8 {
            continue;
        }
        let nz = cross[2] / dbl_area;
        let area_xy =
            0.5 * ((p1[0] - p0[0]) * (p2[1] - p0[1]) - (p2[0] - p0[0]) * (p1[1] - p0[1])).abs();
        if area_xy < 1e-8 {
            continue;
        }
        let z_avg = (p0[2] + p1[2] + p2[2]) / 3.0;
        let item = HorizTri {
            p: [[p0[0], p0[1]], [p1[0], p1[1]], [p2[0], p2[1]]],
            z_avg,
            area: area_xy,
            upward: nz >= 0.0,
        };
        if nz.abs() > 0.7 {
            tris_strict.push(item);
        } else if nz > 0.2 {
            tris_sloped_up.push(HorizTri {
                upward: true,
                ..item
            });
        }
    }

    // Cluster strict horizontal triangles by (upward, Z elevation within 0.03 m)
    let selected: Vec<&HorizTri> = if !tris_strict.is_empty() {
        let mut level_groups: Vec<(bool, f64, f64, Vec<usize>)> = Vec::new();
        for (idx, t) in tris_strict.iter().enumerate() {
            if let Some(g) = level_groups
                .iter_mut()
                .find(|(up, z, _, _)| *up == t.upward && (*z - t.z_avg).abs() <= 0.03)
            {
                let new_area = g.2 + t.area;
                g.1 = (g.1 * g.2 + t.z_avg * t.area) / new_area;
                g.2 = new_area;
                g.3.push(idx);
            } else {
                level_groups.push((t.upward, t.z_avg, t.area, vec![idx]));
            }
        }
        let best = level_groups
            .into_iter()
            .max_by(|a, b| a.2.partial_cmp(&b.2).unwrap_or(std::cmp::Ordering::Equal))?;
        best.3.into_iter().map(|i| &tris_strict[i]).collect()
    } else if !tris_sloped_up.is_empty() {
        tris_sloped_up.iter().collect()
    } else {
        return None;
    };

    // Quantize 2D coordinates to 0.1 mm grid for reliable edge cancellation
    type QPt = (i64, i64);
    let q = |p: [f64; 2]| -> QPt {
        (
            (p[0] * 10_000.0).round() as i64,
            (p[1] * 10_000.0).round() as i64,
        )
    };
    let unq = |qp: QPt| -> [f64; 2] { [qp.0 as f64 / 10_000.0, qp.1 as f64 / 10_000.0] };

    // Directed edge net count: interior shared edges cancel to 0!
    // We orient all triangles CCW in XY before counting so outer boundaries flow CCW and holes flow CW.
    let mut edge_counts: HashMap<(QPt, QPt), i32> = HashMap::new();
    for t in &selected {
        let [a, b, c] = t.p;
        let area2 = orient_2d(a, b, c);
        let ring = if area2 >= 0.0 { [a, b, c] } else { [a, c, b] };
        for i in 0..3 {
            let qa = q(ring[i]);
            let qb = q(ring[(i + 1) % 3]);
            if qa == qb {
                continue;
            }
            if let Some(rev) = edge_counts.get_mut(&(qb, qa)) {
                *rev -= 1;
                if *rev == 0 {
                    edge_counts.remove(&(qb, qa));
                }
            } else {
                *edge_counts.entry((qa, qb)).or_insert(0) += 1;
            }
        }
    }

    let mut adj: HashMap<QPt, Vec<QPt>> = HashMap::new();
    for ((a, b), count) in edge_counts {
        if count > 0 {
            let entry = adj.entry(a).or_default();
            for _ in 0..count {
                entry.push(b);
            }
        }
    }

    // Chain directed boundary edges into simple closed polygon loops
    let mut raw_loops: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut starts: Vec<QPt> = adj.keys().copied().collect();
    starts.sort();

    for start in starts {
        while let Some(first_next) = adj.get_mut(&start).and_then(Vec::pop) {
            let mut loop_pts: Vec<QPt> = vec![start, first_next];
            let mut prev = start;
            let mut curr = first_next;
            let mut guard = 10_000usize;
            while curr != start && guard > 0 {
                guard -= 1;
                let Some(candidates) = adj.get_mut(&curr) else {
                    break;
                };
                if candidates.is_empty() {
                    break;
                }
                let next_idx = if candidates.len() == 1 {
                    0
                } else {
                    // Pick sharpest left/right turn to keep simple loops separate at touching vertices
                    let in_dx = (curr.0 - prev.0) as f64;
                    let in_dy = (curr.1 - prev.1) as f64;
                    let in_ang = in_dy.atan2(in_dx);
                    candidates
                        .iter()
                        .enumerate()
                        .min_by(|(_, &a), (_, &b)| {
                            let turn = |p: QPt| {
                                let out_ang = ((p.1 - curr.1) as f64).atan2((p.0 - curr.0) as f64);
                                let mut d = out_ang - in_ang;
                                while d <= -PI {
                                    d += TAU;
                                }
                                while d > PI {
                                    d -= TAU;
                                }
                                d
                            };
                            turn(a)
                                .partial_cmp(&turn(b))
                                .unwrap_or(std::cmp::Ordering::Equal)
                        })
                        .map(|(idx, _)| idx)
                        .unwrap_or(0)
                };
                let next = candidates.swap_remove(next_idx);
                if next == start {
                    curr = start;
                    break;
                }
                loop_pts.push(next);
                prev = curr;
                curr = next;
            }
            if curr == start && loop_pts.len() >= 3 {
                let pts_2d: Vec<[f64; 2]> = loop_pts.into_iter().map(unq).collect();
                let simplified = simplify_collinear_ring_2d(&pts_2d, 1e-4);
                if simplified.len() >= 3 && signed_area_2d(&simplified).abs() > 1e-4 {
                    raw_loops.push(simplified);
                }
            }
        }
    }

    if raw_loops.is_empty() {
        return None;
    }

    raw_loops.sort_by(|a, b| {
        signed_area_2d(b)
            .abs()
            .partial_cmp(&signed_area_2d(a).abs())
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    let mut outer = raw_loops.remove(0);
    if signed_area_2d(&outer) < 0.0 {
        outer.reverse();
    }
    let mut holes = Vec::new();
    for mut loop_pts in raw_loops {
        if loop_pts.len() >= 3 && point_in_polygon_2d(loop_pts[0], &outer) {
            if signed_area_2d(&loop_pts) > 0.0 {
                loop_pts.reverse();
            }
            holes.push(loop_pts);
        }
    }

    Some((outer, holes))
}

fn simplify_collinear_ring_2d(ring: &[[f64; 2]], tol: f64) -> Vec<[f64; 2]> {
    let mut pts = clean_ring_2d(ring);
    if pts.len() <= 3 {
        return pts;
    }
    let mut changed = true;
    while changed && pts.len() > 3 {
        changed = false;
        let n = pts.len();
        let mut keep = Vec::with_capacity(n);
        for i in 0..n {
            let a = pts[(i + n - 1) % n];
            let b = pts[i];
            let c = pts[(i + 1) % n];
            let abx = c[0] - a[0];
            let aby = c[1] - a[1];
            let len = abx.hypot(aby);
            let dist = if len > 1e-9 {
                ((b[0] - a[0]) * aby - (b[1] - a[1]) * abx).abs() / len
            } else {
                (b[0] - a[0]).hypot(b[1] - a[1])
            };
            if dist > tol {
                keep.push(b);
            } else {
                changed = true;
            }
        }
        if keep.len() >= 3 {
            pts = keep;
        } else {
            break;
        }
    }
    pts
}

/// Derive a 2D principal axis centerline `[start, end]` at elevation `z_level` from a mesh's
/// XY vertex covariance (2D PCA). Avoids world AABB diagonal artifacts on rotated railings/bars.
pub fn derive_principal_line_from_mesh(mesh: &Mesh3D, z_level: f64) -> Option<Vec<[f64; 3]>> {
    if mesh.positions.len() < 2 {
        return None;
    }
    let n = mesh.positions.len() as f64;
    let mut mx = 0.0;
    let mut my = 0.0;
    for p in &mesh.positions {
        mx += p[0];
        my += p[1];
    }
    mx /= n;
    my /= n;

    let mut cxx = 0.0;
    let mut cxy = 0.0;
    let mut cyy = 0.0;
    for p in &mesh.positions {
        let dx = p[0] - mx;
        let dy = p[1] - my;
        cxx += dx * dx;
        cxy += dx * dy;
        cyy += dy * dy;
    }
    let angle = 0.5 * (2.0 * cxy).atan2(cxx - cyy);
    let ux = angle.cos();
    let uy = angle.sin();

    let mut min_u = f64::INFINITY;
    let mut max_u = f64::NEG_INFINITY;
    for p in &mesh.positions {
        let u = (p[0] - mx) * ux + (p[1] - my) * uy;
        min_u = min_u.min(u);
        max_u = max_u.max(u);
    }
    if max_u - min_u < 1e-5 {
        return None;
    }
    Some(vec![
        [mx + ux * min_u, my + uy * min_u, z_level],
        [mx + ux * max_u, my + uy * max_u, z_level],
    ])
}
