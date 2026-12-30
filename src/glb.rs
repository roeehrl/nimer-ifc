//! Per-storey and full-building binary glTF 2.0 (`.glb`) exporter and `DisplayList` compiler.
//!
//! Converts canonical Z-up building coordinates (`[x, y, z]` in metres) into right-handed
//! glTF 2.0 Y-up coordinates (`[x, z, -y]`, `det = +1`) in one place.

use crate::geometry::{
    build_wall_mesh_with_openings, clean_ring_2d, extrude_profile_to_mesh, Profile2D,
};
use crate::mapper::MappedIfc;
use crate::model::{
    curves_to_polygon, Bounds3D, CanonicalDocument, Curve2, DisplayBatch2D, DisplayBatch3D,
    DisplayElement, DisplayList, Mesh3D, OpeningKind, ValueSource,
};
use crate::placement::{normalize3, Mat4};
use serde::{Deserialize, Serialize};
use serde_json::json;
use std::collections::{BTreeMap, HashMap};
use uuid::Uuid;

/// Per-storey `.glb` bundle produced by [`build_storey_glbs`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StoreyGlb {
    pub storey_id: Uuid,
    pub storey_name_he: String,
    pub storey_name_en: String,
    pub order: i32,
    pub element_count: usize,
    pub triangle_count: usize,
    #[serde(skip)]
    pub glb_bytes: Vec<u8>,
}

struct RenderItem {
    entity_id: Uuid,
    ifc_guid: Option<String>,
    label: String,
    kind: &'static str,
    material_idx: usize,
    storey_id: Option<Uuid>,
    source: ValueSource,
    locked: bool,
    mesh: Mesh3D,
}

/// Build binary glTF 2.0 (`.glb`) bytes for the entire building (or a single `storey_filter`).
pub fn build_glb(
    doc: &CanonicalDocument,
    precomputed_meshes: Option<&BTreeMap<Uuid, Mesh3D>>,
    storey_filter: Option<Uuid>,
) -> Vec<u8> {
    let items = collect_render_items(doc, precomputed_meshes, storey_filter);
    encode_items_to_glb(&doc.building.building_name, &items)
}

/// Build one binary `.glb` per storey in `doc.building.storeys`.
pub fn build_storey_glbs(
    doc: &CanonicalDocument,
    precomputed_meshes: Option<&BTreeMap<Uuid, Mesh3D>>,
) -> Vec<StoreyGlb> {
    let mut out = Vec::with_capacity(doc.building.storeys.len());
    for st in &doc.building.storeys {
        let items = collect_render_items(doc, precomputed_meshes, Some(st.id));
        let tri_count: usize = items.iter().map(|i| i.mesh.indices.len()).sum();
        let glb_bytes = encode_items_to_glb(&st.name.en, &items);
        out.push(StoreyGlb {
            storey_id: st.id,
            storey_name_he: st.name.he.clone(),
            storey_name_en: st.name.en.clone(),
            order: st.order,
            element_count: items.len(),
            triangle_count: tri_count,
            glb_bytes,
        });
    }
    out
}

/// Compile a [`MappedIfc`] or [`CanonicalDocument`] into a [`DisplayList`].
pub fn build_display_list(
    doc: &CanonicalDocument,
    precomputed_meshes: Option<&BTreeMap<Uuid, Mesh3D>>,
) -> DisplayList {
    let items = collect_render_items(doc, precomputed_meshes, None);
    let mut global_min = [f64::INFINITY; 3];
    let mut global_max = [f64::NEG_INFINITY; 3];
    let mut any_bounds = false;

    let mut batches_map: BTreeMap<(Option<Uuid>, String), DisplayBatch3D> = BTreeMap::new();
    let mut elements = Vec::with_capacity(items.len());
    let mut batch_2d = DisplayBatch2D {
        layer_id: doc
            .layers
            .first()
            .map(|l| l.id.clone())
            .unwrap_or_else(|| "layer-arch".to_string()),
        ..DisplayBatch2D::default()
    };

    for (idx, item) in items.iter().enumerate() {
        let pick_id = (idx + 1) as u32;
        let bbox = if let Some((mn, mx)) = item.mesh.bbox() {
            any_bounds = true;
            for a in 0..3 {
                global_min[a] = global_min[a].min(mn[a]);
                global_max[a] = global_max[a].max(mx[a]);
            }
            Bounds3D { min: mn, max: mx }
        } else {
            Bounds3D::default()
        };

        elements.push(DisplayElement {
            pick_id,
            entity_id: item.entity_id,
            label: item.label.clone(),
            kind: item.kind.to_string(),
            storey_id: item.storey_id,
            bbox,
            source: item.source,
            locked: item.locked,
        });

        let mat_name = material_name(item.material_idx).to_string();
        let batch = batches_map
            .entry((item.storey_id, mat_name.clone()))
            .or_insert_with(|| DisplayBatch3D {
                storey_id: item.storey_id,
                material_id: mat_name,
                ..DisplayBatch3D::default()
            });

        let v_base = (batch.positions_f32.len() / 3) as u32;
        for (vi, &p) in item.mesh.positions.iter().enumerate() {
            batch
                .positions_f32
                .extend_from_slice(&[p[0] as f32, p[1] as f32, p[2] as f32]);
            let n = item
                .mesh
                .normals
                .get(vi)
                .copied()
                .unwrap_or([0.0, 0.0, 1.0]);
            batch
                .normals_f32
                .extend_from_slice(&[n[0] as f32, n[1] as f32, n[2] as f32]);
            batch.uvs_f32.extend_from_slice(&[p[0] as f32, p[1] as f32]);
            batch.pick_ids_u32.push(pick_id);
        }
        for &[a, b, c] in &item.mesh.indices {
            batch
                .indices_u32
                .extend_from_slice(&[v_base + a, v_base + b, v_base + c]);
        }
        for &[a, b] in &item.mesh.edges {
            batch
                .edge_indices_u32
                .extend_from_slice(&[v_base + a, v_base + b]);
        }
    }

    // Add 2D plan wall axes to `batches_2d`
    for (w_idx, wall) in doc.building.walls.iter().enumerate() {
        let pick_id = (w_idx + 1) as u32;
        for c in &wall.axis {
            let s = c.start_point();
            let e = c.end_point();
            batch_2d.lines_xy.extend_from_slice(&[
                s[0] as f32,
                s[1] as f32,
                e[0] as f32,
                e[1] as f32,
            ]);
            batch_2d.line_colors.extend_from_slice(&[40, 44, 52, 255]);
            batch_2d
                .line_widths
                .push((wall.thickness.value * 1000.0) as f32);
            batch_2d.pick_ids.push(pick_id);
        }
    }

    let bounds = if any_bounds {
        Bounds3D {
            min: global_min,
            max: global_max,
        }
    } else {
        Bounds3D::default()
    };

    DisplayList {
        version_hash: format!("nimer-ifc-{}-e{}", doc.engine_version, elements.len()),
        bounds,
        batches_2d: if batch_2d.lines_xy.is_empty() {
            Vec::new()
        } else {
            vec![batch_2d]
        },
        batches_3d: batches_map.into_values().collect(),
        elements,
    }
}

pub fn mapped_to_glb(mapped: &MappedIfc, storey_filter: Option<Uuid>) -> Vec<u8> {
    build_glb(&mapped.document, Some(&mapped.meshes), storey_filter)
}

fn collect_render_items(
    doc: &CanonicalDocument,
    precomputed: Option<&BTreeMap<Uuid, Mesh3D>>,
    storey_filter: Option<Uuid>,
) -> Vec<RenderItem> {
    let mut storey_elevs: HashMap<Uuid, f64> = HashMap::new();
    for st in &doc.building.storeys {
        storey_elevs.insert(st.id, st.elevation.value);
    }

    let mut wall_cutouts: HashMap<Uuid, Vec<(f64, f64, f64, f64)>> = HashMap::new();
    for op in &doc.building.openings {
        wall_cutouts.entry(op.host).or_default().push((
            op.offset,
            op.width.value,
            op.sill.value,
            op.height.value,
        ));
    }

    let mut items = Vec::new();

    for wall in &doc.building.walls {
        if storey_filter.is_some_and(|sf| sf != wall.storey) {
            continue;
        }
        let mesh = precomputed
            .and_then(|m| m.get(&wall.id))
            .cloned()
            .unwrap_or_else(|| {
                let elev = storey_elevs.get(&wall.storey).copied().unwrap_or(0.0);
                let cuts = wall_cutouts.get(&wall.id).cloned().unwrap_or_default();
                build_wall_mesh_with_openings(
                    &wall.axis,
                    wall.thickness.value,
                    elev + wall.base.value,
                    wall.height.value,
                    &cuts,
                )
            });
        if !mesh.is_empty() {
            items.push(RenderItem {
                entity_id: wall.id,
                ifc_guid: wall.refs.first().and_then(|r| r.ifc_guid.clone()),
                label: wall.label.clone(),
                kind: "wall",
                material_idx: 0,
                storey_id: Some(wall.storey),
                source: wall.height.source,
                locked: wall.lock.is_some(),
                mesh,
            });
        }
    }

    for op in &doc.building.openings {
        if op.kind == OpeningKind::Void || storey_filter.is_some_and(|sf| sf != op.storey) {
            continue;
        }
        let mesh = precomputed
            .and_then(|m| m.get(&op.id))
            .cloned()
            .unwrap_or_else(|| {
                if let Some(host) = doc.building.walls.iter().find(|w| w.id == op.host) {
                    let elev = storey_elevs.get(&host.storey).copied().unwrap_or(0.0);
                    if let Some(first) = host.axis.first() {
                        let s = first.start_point();
                        let e = first.end_point();
                        let dx = e[0] - s[0];
                        let dy = e[1] - s[1];
                        let l = dx.hypot(dy).max(1e-6);
                        let ux = dx / l;
                        let uy = dy / l;
                        return build_wall_mesh_with_openings(
                            &[Curve2::Line {
                                start: [s[0] + ux * op.offset, s[1] + uy * op.offset],
                                end: [
                                    s[0] + ux * (op.offset + op.width.value),
                                    s[1] + uy * (op.offset + op.width.value),
                                ],
                            }],
                            0.05,
                            elev + host.base.value + op.sill.value,
                            op.height.value,
                            &[],
                        );
                    }
                }
                Mesh3D::default()
            });
        if !mesh.is_empty() {
            let (kind_str, mat_idx) = match op.kind {
                OpeningKind::Door => ("door", 2),
                OpeningKind::Window => ("window", 3),
                OpeningKind::Void => ("void", 0),
            };
            items.push(RenderItem {
                entity_id: op.id,
                ifc_guid: op.refs.first().and_then(|r| r.ifc_guid.clone()),
                label: op.label.clone(),
                kind: kind_str,
                material_idx: mat_idx,
                storey_id: Some(op.storey),
                source: op.height.source,
                locked: op.lock.is_some(),
                mesh,
            });
        }
    }

    for slab in &doc.building.slabs {
        if storey_filter.is_some_and(|sf| sf != slab.storey) {
            continue;
        }
        let mesh = precomputed
            .and_then(|m| m.get(&slab.id))
            .cloned()
            .unwrap_or_else(|| {
                let elev = storey_elevs.get(&slab.storey).copied().unwrap_or(0.0);
                let prof = Profile2D {
                    outer: clean_ring_2d(&curves_to_polygon(&slab.outline)),
                    holes: slab
                        .holes
                        .iter()
                        .map(|h| clean_ring_2d(&curves_to_polygon(h)))
                        .collect(),
                    outer_curves: Vec::new(),
                    hole_curves: Vec::new(),
                };
                extrude_profile_to_mesh(
                    &prof,
                    [0.0, 0.0, slab.thickness.value],
                    &Mat4::from_translation([0.0, 0.0, elev + slab.elevation_offset]),
                )
            });
        if !mesh.is_empty() {
            items.push(RenderItem {
                entity_id: slab.id,
                ifc_guid: slab.refs.first().and_then(|r| r.ifc_guid.clone()),
                label: slab.label.clone(),
                kind: "slab",
                material_idx: 1,
                storey_id: Some(slab.storey),
                source: slab.thickness.source,
                locked: slab.lock.is_some(),
                mesh,
            });
        }
    }

    for roof in &doc.building.roofs {
        if storey_filter.is_some_and(|sf| sf != roof.storey) {
            continue;
        }
        let mesh = precomputed
            .and_then(|m| m.get(&roof.id))
            .cloned()
            .unwrap_or_else(|| {
                let elev = storey_elevs.get(&roof.storey).copied().unwrap_or(0.0);
                let prof = Profile2D {
                    outer: clean_ring_2d(&curves_to_polygon(&roof.outline)),
                    holes: Vec::new(),
                    outer_curves: Vec::new(),
                    hole_curves: Vec::new(),
                };
                extrude_profile_to_mesh(
                    &prof,
                    [0.0, 0.0, roof.thickness.value],
                    &Mat4::from_translation([0.0, 0.0, elev + roof.base_offset]),
                )
            });
        if !mesh.is_empty() {
            items.push(RenderItem {
                entity_id: roof.id,
                ifc_guid: roof.refs.first().and_then(|r| r.ifc_guid.clone()),
                label: roof.label.clone(),
                kind: "roof",
                material_idx: 4,
                storey_id: Some(roof.storey),
                source: roof.thickness.source,
                locked: roof.lock.is_some(),
                mesh,
            });
        }
    }

    for stair in &doc.building.stairs {
        if storey_filter.is_some_and(|sf| sf != stair.storey) {
            continue;
        }
        let mesh = precomputed
            .and_then(|m| m.get(&stair.id))
            .cloned()
            .unwrap_or_else(|| {
                let mut m = Mesh3D::default();
                for fl in &stair.flights {
                    m.append(&build_wall_mesh_with_openings(
                        &[Curve2::Line {
                            start: [fl.start[0], fl.start[1]],
                            end: [fl.end[0], fl.end[1]],
                        }],
                        fl.width,
                        fl.start[2],
                        (fl.end[2] - fl.start[2]).abs().max(0.3),
                        &[],
                    ));
                }
                m
            });
        if !mesh.is_empty() {
            items.push(RenderItem {
                entity_id: stair.id,
                ifc_guid: stair.refs.first().and_then(|r| r.ifc_guid.clone()),
                label: stair.label.clone(),
                kind: "stair",
                material_idx: 5,
                storey_id: Some(stair.storey),
                source: stair.riser.source,
                locked: stair.lock.is_some(),
                mesh,
            });
        }
    }

    for rail in &doc.building.railings {
        if storey_filter.is_some_and(|sf| sf != rail.storey) {
            continue;
        }
        let mesh = precomputed
            .and_then(|m| m.get(&rail.id))
            .cloned()
            .unwrap_or_else(|| {
                let p0 = rail.path.first().copied().unwrap_or([0.0, 0.0, 0.0]);
                let p1 = rail.path.last().copied().unwrap_or([1.0, 0.0, 0.0]);
                build_wall_mesh_with_openings(
                    &[Curve2::Line {
                        start: [p0[0], p0[1]],
                        end: [p1[0], p1[1]],
                    }],
                    0.05,
                    p0[2],
                    rail.height.value,
                    &[],
                )
            });
        if !mesh.is_empty() {
            items.push(RenderItem {
                entity_id: rail.id,
                ifc_guid: rail.refs.first().and_then(|r| r.ifc_guid.clone()),
                label: rail.label.clone(),
                kind: "railing",
                material_idx: 6,
                storey_id: Some(rail.storey),
                source: rail.height.source,
                locked: rail.lock.is_some(),
                mesh,
            });
        }
    }

    for fixture in &doc.building.fixtures {
        if storey_filter.is_some_and(|sf| sf != fixture.storey) {
            continue;
        }
        let mesh = precomputed
            .and_then(|m| m.get(&fixture.id))
            .cloned()
            .unwrap_or_else(|| {
                let hw = 0.5 * fixture.width.max(0.05);
                let hd = 0.5 * fixture.depth.max(0.05);
                let (s, c) = fixture.rotation_rad.sin_cos();
                let rot = |x: f64, y: f64| -> [f64; 2] {
                    [
                        fixture.center[0] + x * c - y * s,
                        fixture.center[1] + x * s + y * c,
                    ]
                };
                let prof = Profile2D {
                    outer: vec![rot(-hw, -hd), rot(hw, -hd), rot(hw, hd), rot(-hw, hd)],
                    holes: Vec::new(),
                    outer_curves: Vec::new(),
                    hole_curves: Vec::new(),
                };
                let z0 = fixture.center[2] - 0.5 * fixture.height.max(0.05);
                extrude_profile_to_mesh(
                    &prof,
                    [0.0, 0.0, fixture.height.max(0.05)],
                    &Mat4::from_translation([0.0, 0.0, z0]),
                )
            });
        if !mesh.is_empty() {
            items.push(RenderItem {
                entity_id: fixture.id,
                ifc_guid: fixture.refs.first().and_then(|r| r.ifc_guid.clone()),
                label: fixture.label.clone(),
                kind: "fixture",
                material_idx: 7,
                storey_id: Some(fixture.storey),
                source: ValueSource::Import,
                locked: fixture.lock.is_some(),
                mesh,
            });
        }
    }

    for shape in &doc.shapes {
        if let Some(sf) = storey_filter {
            if shape.storey != Some(sf) {
                continue;
            }
        }
        let mesh = precomputed
            .and_then(|m| m.get(&shape.id))
            .cloned()
            .unwrap_or_else(|| {
                let mut m = Mesh3D::default();
                for rf in &shape.faces.faces {
                    if rf.outer_loop.len() >= 3 {
                        let i0 = rf.outer_loop[0] as usize;
                        for k in 1..(rf.outer_loop.len() - 1) {
                            let i1 = rf.outer_loop[k] as usize;
                            let i2 = rf.outer_loop[k + 1] as usize;
                            if let (Some(&p0), Some(&p1), Some(&p2)) = (
                                shape.faces.vertices.get(i0),
                                shape.faces.vertices.get(i1),
                                shape.faces.vertices.get(i2),
                            ) {
                                crate::geometry::push_triangle(&mut m, p0, p1, p2);
                            }
                        }
                    }
                }
                m
            });
        if !mesh.is_empty() {
            items.push(RenderItem {
                entity_id: shape.id,
                ifc_guid: shape.refs.first().and_then(|r| r.ifc_guid.clone()),
                label: shape.label.clone(),
                kind: "shape",
                material_idx: 7,
                storey_id: shape.storey,
                source: ValueSource::Import,
                locked: shape.lock.is_some(),
                mesh,
            });
        }
    }

    items
}

fn material_name(idx: usize) -> &'static str {
    match idx {
        0 => "wall",
        1 => "slab",
        2 => "door",
        3 => "window",
        4 => "roof",
        5 => "stair",
        6 => "railing",
        _ => "shape",
    }
}

fn encode_items_to_glb(scene_name: &str, items: &[RenderItem]) -> Vec<u8> {
    let mut bin_buf: Vec<u8> = Vec::new();
    let mut buffer_views = Vec::new();
    let mut accessors = Vec::new();
    let mut meshes_json = Vec::new();
    let mut nodes_json = Vec::new();
    let mut root_node_indices = Vec::new();

    for item in items {
        if item.mesh.is_empty() {
            continue;
        }
        // Align each bufferView to 4-byte boundary
        while bin_buf.len() % 4 != 0 {
            bin_buf.push(0);
        }

        // 1. POSITION bufferView (Z-up `[x, y, z]` -> glTF Y-up `[x, z, -y]`)
        let pos_offset = bin_buf.len();
        let mut min_v = [f32::INFINITY; 3];
        let mut max_v = [f32::NEG_INFINITY; 3];
        for &p in &item.mesh.positions {
            let gx = p[0] as f32;
            let gy = p[2] as f32;
            let gz = (-p[1]) as f32;
            for (axis, val) in [gx, gy, gz].into_iter().enumerate() {
                min_v[axis] = min_v[axis].min(val);
                max_v[axis] = max_v[axis].max(val);
            }
            bin_buf.extend_from_slice(&gx.to_le_bytes());
            bin_buf.extend_from_slice(&gy.to_le_bytes());
            bin_buf.extend_from_slice(&gz.to_le_bytes());
        }
        let pos_len = bin_buf.len() - pos_offset;
        let pos_bv_idx = buffer_views.len();
        buffer_views.push(json!({
            "buffer": 0,
            "byteOffset": pos_offset,
            "byteLength": pos_len,
            "target": 34962
        }));
        let pos_acc_idx = accessors.len();
        accessors.push(json!({
            "bufferView": pos_bv_idx,
            "componentType": 5126,
            "count": item.mesh.positions.len(),
            "type": "VEC3",
            "min": [min_v[0], min_v[1], min_v[2]],
            "max": [max_v[0], max_v[1], max_v[2]]
        }));

        // 2. NORMAL bufferView (`[nx, ny, nz]` -> `[nx, nz, -ny]`)
        let norm_offset = bin_buf.len();
        for i in 0..item.mesh.positions.len() {
            let raw_n = item.mesh.normals.get(i).copied().unwrap_or([0.0, 0.0, 1.0]);
            let n = normalize3(raw_n);
            let n = if n == [0.0, 0.0, 0.0] {
                [0.0, 0.0, 1.0]
            } else {
                n
            };
            let nx = n[0] as f32;
            let ny = n[2] as f32;
            let nz = (-n[1]) as f32;
            bin_buf.extend_from_slice(&nx.to_le_bytes());
            bin_buf.extend_from_slice(&ny.to_le_bytes());
            bin_buf.extend_from_slice(&nz.to_le_bytes());
        }
        let norm_len = bin_buf.len() - norm_offset;
        let norm_bv_idx = buffer_views.len();
        buffer_views.push(json!({
            "buffer": 0,
            "byteOffset": norm_offset,
            "byteLength": norm_len,
            "target": 34962
        }));
        let norm_acc_idx = accessors.len();
        accessors.push(json!({
            "bufferView": norm_bv_idx,
            "componentType": 5126,
            "count": item.mesh.positions.len(),
            "type": "VEC3"
        }));

        // 3. INDICES bufferView (`u32`, `ELEMENT_ARRAY_BUFFER` = 34963)
        let idx_offset = bin_buf.len();
        for &[i0, i1, i2] in &item.mesh.indices {
            bin_buf.extend_from_slice(&i0.to_le_bytes());
            bin_buf.extend_from_slice(&i1.to_le_bytes());
            bin_buf.extend_from_slice(&i2.to_le_bytes());
        }
        let idx_len = bin_buf.len() - idx_offset;
        let idx_bv_idx = buffer_views.len();
        buffer_views.push(json!({
            "buffer": 0,
            "byteOffset": idx_offset,
            "byteLength": idx_len,
            "target": 34963
        }));
        let idx_acc_idx = accessors.len();
        accessors.push(json!({
            "bufferView": idx_bv_idx,
            "componentType": 5125,
            "count": item.mesh.indices.len() * 3,
            "type": "SCALAR"
        }));

        let mesh_idx = meshes_json.len();
        meshes_json.push(json!({
            "name": item.label,
            "primitives": [{
                "attributes": {
                    "POSITION": pos_acc_idx,
                    "NORMAL": norm_acc_idx
                },
                "indices": idx_acc_idx,
                "material": item.material_idx,
                "mode": 4
            }]
        }));

        let node_idx = nodes_json.len();
        nodes_json.push(json!({
            "name": item.label,
            "mesh": mesh_idx,
            "extras": {
                "id": item.entity_id,
                "ifc_guid": item.ifc_guid,
                "kind": item.kind,
                "label": item.label,
                "storey_id": item.storey_id,
                "source": item.source,
                "locked": item.locked
            }
        }));
        root_node_indices.push(node_idx);
    }

    // Pad BIN chunk to 4-byte boundary (keep at least 4 bytes if non-empty, or omit BIN chunk if empty)
    while bin_buf.len() % 4 != 0 {
        bin_buf.push(0);
    }

    let materials_json = json!([
        {
            "name": "wall",
            "doubleSided": true,
            "pbrMetallicRoughness": {
                "baseColorFactor": [0.88, 0.87, 0.84, 1.0],
                "metallicFactor": 0.0,
                "roughnessFactor": 0.85
            }
        },
        {
            "name": "slab",
            "doubleSided": true,
            "pbrMetallicRoughness": {
                "baseColorFactor": [0.72, 0.73, 0.75, 1.0],
                "metallicFactor": 0.0,
                "roughnessFactor": 0.9
            }
        },
        {
            "name": "door",
            "doubleSided": true,
            "pbrMetallicRoughness": {
                "baseColorFactor": [0.58, 0.42, 0.28, 1.0],
                "metallicFactor": 0.0,
                "roughnessFactor": 0.7
            }
        },
        {
            "name": "window",
            "doubleSided": true,
            "alphaMode": "BLEND",
            "pbrMetallicRoughness": {
                "baseColorFactor": [0.55, 0.78, 0.92, 0.42],
                "metallicFactor": 0.1,
                "roughnessFactor": 0.15
            }
        },
        {
            "name": "roof",
            "doubleSided": true,
            "pbrMetallicRoughness": {
                "baseColorFactor": [0.65, 0.36, 0.28, 1.0],
                "metallicFactor": 0.0,
                "roughnessFactor": 0.85
            }
        },
        {
            "name": "stair",
            "doubleSided": true,
            "pbrMetallicRoughness": {
                "baseColorFactor": [0.78, 0.76, 0.72, 1.0],
                "metallicFactor": 0.0,
                "roughnessFactor": 0.8
            }
        },
        {
            "name": "railing",
            "doubleSided": true,
            "pbrMetallicRoughness": {
                "baseColorFactor": [0.25, 0.27, 0.30, 1.0],
                "metallicFactor": 0.6,
                "roughnessFactor": 0.4
            }
        },
        {
            "name": "shape",
            "doubleSided": true,
            "pbrMetallicRoughness": {
                "baseColorFactor": [0.68, 0.72, 0.78, 1.0],
                "metallicFactor": 0.0,
                "roughnessFactor": 0.75
            }
        }
    ]);

    let gltf_root = if bin_buf.is_empty() {
        json!({
            "asset": {
                "version": "2.0",
                "generator": format!("nimer-ifc {}", env!("CARGO_PKG_VERSION"))
            },
            "scene": 0,
            "scenes": [{
                "name": if scene_name.is_empty() { "Building" } else { scene_name },
                "nodes": []
            }]
        })
    } else {
        json!({
            "asset": {
                "version": "2.0",
                "generator": format!("nimer-ifc {}", env!("CARGO_PKG_VERSION"))
            },
            "scene": 0,
            "scenes": [{
                "name": if scene_name.is_empty() { "Building" } else { scene_name },
                "nodes": root_node_indices
            }],
            "nodes": nodes_json,
            "meshes": meshes_json,
            "materials": materials_json,
            "accessors": accessors,
            "bufferViews": buffer_views,
            "buffers": [{
                "byteLength": bin_buf.len()
            }]
        })
    };

    let mut json_bytes = serde_json::to_vec(&gltf_root).expect("valid glTF JSON");
    while json_bytes.len() % 4 != 0 {
        json_bytes.push(b' ');
    }

    let total_len = 12
        + 8
        + json_bytes.len()
        + if bin_buf.is_empty() {
            0
        } else {
            8 + bin_buf.len()
        };

    let mut glb = Vec::with_capacity(total_len);
    glb.extend_from_slice(&0x4654_6C67_u32.to_le_bytes()); // "glTF"
    glb.extend_from_slice(&2_u32.to_le_bytes()); // version 2
    glb.extend_from_slice(&(total_len as u32).to_le_bytes());

    // Chunk 0: JSON
    glb.extend_from_slice(&(json_bytes.len() as u32).to_le_bytes());
    glb.extend_from_slice(&0x4E4F_534A_u32.to_le_bytes()); // "JSON"
    glb.extend_from_slice(&json_bytes);

    // Chunk 1: BIN
    if !bin_buf.is_empty() {
        glb.extend_from_slice(&(bin_buf.len() as u32).to_le_bytes());
        glb.extend_from_slice(&0x004E_4942_u32.to_le_bytes()); // "BIN\0"
        glb.extend_from_slice(&bin_buf);
    }

    glb
}
