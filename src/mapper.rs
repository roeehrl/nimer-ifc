//! Architectural Building Mapper: maps an ISO-10303-21 [`StepGraph`] (IFC2x3, IFC4, IFC4.3)
//! into a [`CanonicalDocument`], per-element 3D meshes, lossless pass-through entities,
//! and a bilingual [`FileReport`].

use crate::geometry::{
    build_wall_mesh_with_openings, clean_ring_2d, clip_mesh_by_halfspace,
    derive_principal_axis_from_profile, derive_principal_line_from_mesh,
    derive_wall_axis_from_vertical_faces, extract_boolean_clips,
    extract_horizontal_footprint_with_holes, extract_primary_extrusion,
    extract_product_axis_curves, extract_product_mesh, extract_product_path_curves,
    extrude_profile_to_mesh, mesh_to_faceset, signed_area_2d, HalfSpaceClip, Profile2D,
    SampledCurve2D,
};
use crate::guid::{decompress_guid, deterministic_uuid};
use crate::model::{
    polygon_to_curves, BilingualText, CanonicalDocument, Confidence, Curve2, EntityRefRecord,
    FileReport, Fixture, Flight, FreeShape, JoinEnd, JoinKind, Layer, Lock, LockReason, Mesh3D,
    Opening, OpeningKind, PassThroughEntity, PassThroughStore, Railing, ReportItem, ReportStatus,
    Roof, RoofForm, Slab, Space, SpaceBoundarySide, SpaceWallBoundary, Stair, Storey, Swing,
    Transform2, Val, ValueSource, Wall, WallJoin, WallRole,
};
use crate::placement::{extract_survey_offset, resolve_local_placement, sub3, Mat4};
use crate::step::{is_ifc_root_entity, StepEntity, StepGraph, StepValue};
use crate::units::UnitContext;
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use uuid::Uuid;

pub const IFC4X3_WARNING_HE: &str = "גרסת IFC 4.3 נתמכת ברמת ניסוי מוקדמת";
pub const IFC4X3_WARNING_EN: &str = "IFC 4.3 opened with experimental coverage note";

/// Output of reading and mapping an IFC STEP graph.
#[derive(Debug, Clone)]
pub struct MappedIfc {
    pub document: CanonicalDocument,
    pub report: FileReport,
    /// Tessellated 3D meshes keyed by canonical element `Uuid`.
    pub meshes: BTreeMap<Uuid, Mesh3D>,
}

#[derive(Debug, Clone, Copy)]
struct MaterialLayerInfo {
    total_thickness_m: f64,
    /// Offset from reference line to layer-set centerline along wall local +Y (when AXIS2 usage exists).
    center_offset_m: Option<f64>,
}

#[derive(Debug, Default)]
struct PropertyIndex {
    /// `element_step_id -> pset_name_upper -> prop_name_upper -> StepValue`
    psets: HashMap<u64, HashMap<String, HashMap<String, StepValue>>>,
    /// `element_step_id -> qty_name_upper -> f64 (already in SI m / m^2 / m^3)`
    quantities: HashMap<u64, HashMap<String, f64>>,
    /// `element_step_id -> type_step_id` (`IfcRelDefinesByType`)
    element_types: HashMap<u64, u64>,
    /// `element_step_id -> MaterialLayerInfo` (from `IfcRelAssociatesMaterial`)
    material_layers: HashMap<u64, MaterialLayerInfo>,
    /// IDs of `IfcPropertySet`, `IfcElementQuantity`, and `IfcRelDefinesByProperties` consumed as architectural psets
    consumed_pset_ids: HashSet<u64>,
}

impl PropertyIndex {
    fn build(graph: &StepGraph, units: &UnitContext) -> Self {
        let mut idx = Self::default();

        // 1. Type-level property sets via `IfcRelDefinesByType`
        for rel in graph.entities_of_type("IFCRELDEFINESBYTYPE") {
            let Some(related) = rel.arg(4).and_then(|v| v.as_ref_list()) else {
                continue;
            };
            let Some(type_id) = rel.arg(5).and_then(|v| v.as_ref()) else {
                continue;
            };
            for &obj_id in &related {
                idx.element_types.insert(obj_id, type_id);
            }
            let Some(type_ent) = graph.get(type_id) else {
                continue;
            };
            if let Some(pset_ids) = type_ent.arg(5).and_then(|v| v.as_ref_list()) {
                for pid in pset_ids {
                    for obj_id in &related {
                        idx.ingest_definition(graph, *obj_id, pid, units, None);
                    }
                }
            }
        }

        // 2. Instance-level property sets & quantities via `IfcRelDefinesByProperties`
        // (processed second so instance properties override type defaults)
        for rel in graph.entities_of_type("IFCRELDEFINESBYPROPERTIES") {
            let Some(related) = rel.arg(4).and_then(|v| v.as_ref_list()) else {
                continue;
            };
            let Some(def_id) = rel.arg(5).and_then(|v| v.as_ref()) else {
                continue;
            };
            for obj_id in &related {
                idx.ingest_definition(graph, *obj_id, def_id, units, Some(rel.id));
            }
        }

        // 3. Material layer sets via `IfcRelAssociatesMaterial` (type-level first, then instance-level)
        let mut type_materials: HashMap<u64, MaterialLayerInfo> = HashMap::new();
        for rel in graph.entities_of_type("IFCRELASSOCIATESMATERIAL") {
            let Some(related) = rel.arg(4).and_then(|v| v.as_ref_list()) else {
                continue;
            };
            let Some(mat_id) = rel.arg(5).and_then(|v| v.as_ref()) else {
                continue;
            };
            let Some(info) = resolve_material_layer_info(graph, mat_id, units) else {
                continue;
            };
            for obj_id in related {
                if graph.get(obj_id).is_some_and(|e| {
                    e.entity_type.ends_with("TYPE") || e.entity_type.ends_with("STYLE")
                }) {
                    type_materials.insert(obj_id, info);
                } else {
                    idx.material_layers.insert(obj_id, info);
                }
            }
        }
        // Inherit type-level material layer set for instances without an explicit override
        for (&elem_id, &type_id) in &idx.element_types {
            if let std::collections::hash_map::Entry::Vacant(e) = idx.material_layers.entry(elem_id)
            {
                if let Some(&info) = type_materials.get(&type_id) {
                    e.insert(info);
                }
            }
        }

        idx
    }

    fn get_material_layer_info(&self, elem_id: u64) -> Option<MaterialLayerInfo> {
        self.material_layers.get(&elem_id).copied()
    }

    fn get_type_entity<'a>(&self, graph: &'a StepGraph, elem_id: u64) -> Option<&'a StepEntity> {
        let tid = self.element_types.get(&elem_id)?;
        graph.get(*tid)
    }

    fn ingest_definition(
        &mut self,
        graph: &StepGraph,
        target_id: u64,
        def_id: u64,
        units: &UnitContext,
        rel_id: Option<u64>,
    ) {
        let Some(def) = graph.get(def_id) else {
            return;
        };
        match def.entity_type.as_str() {
            "IFCPROPERTYSET" => {
                let pset_name = def
                    .arg(2)
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .trim()
                    .to_ascii_uppercase();
                let is_standard_arch_pset = matches!(
                    pset_name.as_str(),
                    "PSET_WALLCOMMON"
                        | "PSET_DOORCOMMON"
                        | "PSET_WINDOWCOMMON"
                        | "PSET_SLABCOMMON"
                        | "PSET_ROOFCOMMON"
                        | "PSET_STAIRCOMMON"
                        | "PSET_STAIRFLIGHTCOMMON"
                        | "PSET_SPACECOMMON"
                        | "PSET_SOURCEPROVENANCE"
                );
                if is_standard_arch_pset {
                    self.consumed_pset_ids.insert(def_id);
                    if let Some(rid) = rel_id {
                        self.consumed_pset_ids.insert(rid);
                    }
                }
                if let Some(prop_ids) = def.arg(4).and_then(|v| v.as_ref_list()) {
                    let pmap = self
                        .psets
                        .entry(target_id)
                        .or_default()
                        .entry(pset_name)
                        .or_default();
                    for pid in prop_ids {
                        if let Some(p_ent) = graph.get(pid) {
                            if is_standard_arch_pset {
                                self.consumed_pset_ids.insert(pid);
                            }
                            if p_ent.entity_type == "IFCPROPERTYSINGLEVALUE" {
                                if let (Some(pname), Some(pval)) =
                                    (p_ent.arg(0).and_then(|v| v.as_str()), p_ent.arg(2))
                                {
                                    if !pval.is_null() {
                                        pmap.insert(
                                            pname.trim().to_ascii_uppercase(),
                                            pval.clone(),
                                        );
                                    }
                                }
                            }
                        }
                    }
                }
            }
            "IFCELEMENTQUANTITY" => {
                self.consumed_pset_ids.insert(def_id);
                if let Some(rid) = rel_id {
                    self.consumed_pset_ids.insert(rid);
                }
                if let Some(qty_ids) = def.arg(5).and_then(|v| v.as_ref_list()) {
                    let qmap = self.quantities.entry(target_id).or_default();
                    for qid in qty_ids {
                        if let Some(q_ent) = graph.get(qid) {
                            self.consumed_pset_ids.insert(qid);
                            let Some(qname) = q_ent.arg(0).and_then(|v| v.as_str()) else {
                                continue;
                            };
                            let val_opt = match q_ent.entity_type.as_str() {
                                "IFCQUANTITYLENGTH" => q_ent
                                    .arg(3)
                                    .and_then(|v| v.as_f64())
                                    .map(|v| v * units.length_to_m),
                                "IFCQUANTITYAREA" => q_ent
                                    .arg(3)
                                    .and_then(|v| v.as_f64())
                                    .map(|v| v * units.area_to_m2),
                                "IFCQUANTITYVOLUME" => q_ent
                                    .arg(3)
                                    .and_then(|v| v.as_f64())
                                    .map(|v| v * units.volume_to_m3),
                                "IFCQUANTITYCOUNT" | "IFCQUANTITYNUMBER" => {
                                    q_ent.arg(3).and_then(|v| v.as_f64())
                                }
                                _ => None,
                            };
                            if let Some(val) = val_opt {
                                qmap.insert(qname.trim().to_ascii_uppercase(), val);
                            }
                        }
                    }
                }
            }
            "IFCDOORLININGPROPERTIES" => {
                // Note: IfcDoorLiningProperties carries lining thickness, NOT explicit ClearWidth unless explicitly stated in Pset_DoorCommon.
            }
            _ => {}
        }
    }

    fn get_prop(&self, elem_id: u64, pset: &str, prop: &str) -> Option<&StepValue> {
        self.psets
            .get(&elem_id)?
            .get(&pset.to_ascii_uppercase())?
            .get(&prop.to_ascii_uppercase())
    }

    fn get_any_prop(&self, elem_id: u64, prop: &str) -> Option<&StepValue> {
        let key = prop.to_ascii_uppercase();
        for pmap in self.psets.get(&elem_id)?.values() {
            if let Some(v) = pmap.get(&key) {
                return Some(v);
            }
        }
        None
    }

    fn get_quantity(&self, elem_id: u64, qty_name: &str) -> Option<f64> {
        self.quantities
            .get(&elem_id)?
            .get(&qty_name.to_ascii_uppercase())
            .copied()
    }
}

/// Map a parsed [`StepGraph`] into a [`MappedIfc`] containing [`CanonicalDocument`],
/// [`FileReport`], and 3D [`Mesh3D`] buffers.
pub fn map_step_graph(graph: &StepGraph) -> MappedIfc {
    let schema = graph.header.primary_schema();
    let raw_schema = if graph.header.primary_schema_raw().is_empty() {
        schema.canonical_label().to_string()
    } else {
        graph.header.primary_schema_raw().to_string()
    };

    let mut report = FileReport::new(raw_schema.clone(), "read");
    if schema.is_ifc4x3() {
        report
            .warnings
            .push(format!("{IFC4X3_WARNING_HE} | {IFC4X3_WARNING_EN}"));
        report.items.push(ReportItem {
            status: ReportStatus::Approximated,
            handle: "FILE_SCHEMA".to_string(),
            entity_type: raw_schema.clone(),
            sheet: None,
            message_he: IFC4X3_WARNING_HE.to_string(),
            message_en: IFC4X3_WARNING_EN.to_string(),
        });
    }

    let units = UnitContext::from_graph(graph);
    let (survey_offset, rebase_site) = extract_survey_offset(graph, &units);
    let rebase_vec = if rebase_site {
        survey_offset
    } else {
        [0.0, 0.0, 0.0]
    };

    let prop_idx = PropertyIndex::build(graph, &units);

    let mut doc = CanonicalDocument {
        units: "m".to_string(),
        survey_offset,
        layers: extract_presentation_layers(graph),
        ..CanonicalDocument::default()
    };

    let mut used_uuids: HashSet<Uuid> = HashSet::new();
    fn alloc_entity_uuid(
        used_uuids: &mut HashSet<Uuid>,
        ent: &StepEntity,
    ) -> (Uuid, Option<String>) {
        let raw_guid = ent.global_id().map(ToOwned::to_owned);
        if let Some(ref g) = raw_guid {
            if let Ok(u) = decompress_guid(g) {
                if used_uuids.insert(u) {
                    return (u, Some(g.clone()));
                }
            }
        }
        let fallback = deterministic_uuid(&format!("ifc-step-{}", ent.id));
        used_uuids.insert(fallback);
        (fallback, raw_guid)
    }

    // Project / Site / Building metadata
    if let Some(proj) = graph.entities_of_type("IFCPROJECT").next() {
        doc.building.project_name = proj
            .arg(2)
            .and_then(|v| v.as_str())
            .or_else(|| proj.arg(5).and_then(|v| v.as_str()))
            .unwrap_or("Project")
            .to_string();
        doc.building.project_ifc_guid = proj.global_id().map(ToOwned::to_owned);
    }
    if let Some(site) = graph.entities_of_type("IFCSITE").next() {
        doc.building.site_name = site
            .arg(2)
            .and_then(|v| v.as_str())
            .unwrap_or("Site")
            .to_string();
        doc.building.site_ifc_guid = site.global_id().map(ToOwned::to_owned);
    }
    if let Some(bldg) = graph.entities_of_type("IFCBUILDING").next() {
        doc.building.building_name = bldg
            .arg(2)
            .and_then(|v| v.as_str())
            .unwrap_or("Building")
            .to_string();
        doc.building.building_ifc_guid = bldg.global_id().map(ToOwned::to_owned);
    }

    // Spatial aggregation & containment maps
    // `agg_parent`: child_id -> parent_id (`IfcRelAggregates`)
    // `agg_children`: parent_id -> Vec<child_id>
    let mut agg_parent: HashMap<u64, u64> = HashMap::new();
    let mut agg_children: HashMap<u64, Vec<u64>> = HashMap::new();
    for rel in graph.entities_of_type("IFCRELAGGREGATES") {
        if let (Some(parent_id), Some(children)) = (
            rel.arg(4).and_then(|v| v.as_ref()),
            rel.arg(5).and_then(|v| v.as_ref_list()),
        ) {
            for cid in children {
                agg_parent.insert(cid, parent_id);
                agg_children.entry(parent_id).or_default().push(cid);
            }
        }
    }

    // `contained_in`: element_id -> spatial_structure_id (`IfcRelContainedInSpatialStructure`)
    let mut contained_in: HashMap<u64, u64> = HashMap::new();
    for rel in graph.entities_of_type("IFCRELCONTAINEDINSPATIALSTRUCTURE") {
        if let (Some(elements), Some(spatial_id)) = (
            rel.arg(4).and_then(|v| v.as_ref_list()),
            rel.arg(5).and_then(|v| v.as_ref()),
        ) {
            for eid in elements {
                contained_in.insert(eid, spatial_id);
            }
        }
    }

    // 1. Storeys (`IfcBuildingStorey`) with deduplication/merge of near-identical datum storeys (<= 0.05 m)
    let mut storey_elem_counts: HashMap<u64, usize> = HashMap::new();
    for &spatial_id in contained_in.values() {
        *storey_elem_counts.entry(spatial_id).or_insert(0) += 1;
    }

    let mut raw_storeys: Vec<(&StepEntity, f64)> = graph
        .entities_of_type("IFCBUILDINGSTOREY")
        .map(|st| {
            let world_mat = element_world_mat(graph, st, &units, rebase_vec);
            let attr_elev = st
                .arg(9)
                .and_then(|v| v.as_f64())
                .map(|e| e * units.length_to_m);
            let elev = attr_elev.unwrap_or_else(|| world_mat.translation()[2]);
            (st, elev)
        })
        .collect();
    raw_storeys.sort_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal));

    let mut storey_step_to_uuid: HashMap<u64, Uuid> = HashMap::new();
    let mut storey_elev_by_uuid: HashMap<Uuid, f64> = HashMap::new();
    let mut storey_remap: HashMap<Uuid, Uuid> = HashMap::new();

    // Cluster consecutive storeys whose datum elevation differs by <= 0.05 m
    let mut storey_clusters: Vec<Vec<(&StepEntity, f64)>> = Vec::new();
    for item in raw_storeys {
        if let Some(last_cluster) = storey_clusters.last_mut() {
            if (item.1 - last_cluster[0].1).abs() <= 0.05 {
                last_cluster.push(item);
                continue;
            }
        }
        storey_clusters.push(vec![item]);
    }

    if storey_clusters.is_empty() {
        // Synthesize a single default ground storey if an export omitted `IfcBuildingStorey`
        let sid = deterministic_uuid("synthetic-ground-storey");
        used_uuids.insert(sid);
        doc.building.storeys.push(Storey {
            id: sid,
            name: BilingualText {
                he: "קומת קרקע".to_string(),
                en: "Ground Floor".to_string(),
            },
            order: 0,
            elevation: Val::defaulted(0.0, "No IfcBuildingStorey present in file"),
            floor_to_floor: Val::defaulted(3.0, "Default storey height (no storey height in IFC)"),
            plan_transform: Transform2::default(),
            heights_confirmed: false,
            refs: Vec::new(),
        });
        storey_elev_by_uuid.insert(sid, 0.0);
    } else {
        let cluster_elevs: Vec<f64> = storey_clusters.iter().map(|c| c[0].1).collect();
        for (idx, cluster) in storey_clusters.iter().enumerate() {
            // Pick canonical storey in cluster: prefer Hebrew/descriptive name, then most contained elements, then explicit elevation attribute
            let &(st_ent, elev) = cluster
                .iter()
                .max_by_key(|(ent, _)| {
                    let raw_name = ent.arg(2).and_then(|v| v.as_str()).unwrap_or("").trim();
                    let long_name = ent.arg(7).and_then(|v| v.as_str()).unwrap_or("").trim();
                    let has_he = raw_name
                        .chars()
                        .chain(long_name.chars())
                        .any(|c| ('\u{0590}'..='\u{05FF}').contains(&c));
                    let has_name = !raw_name.is_empty() || !long_name.is_empty();
                    let elem_count = storey_elem_counts.get(&ent.id).copied().unwrap_or(0);
                    let has_attr_elev = ent.arg(9).and_then(|v| v.as_f64()).is_some();
                    (has_he, elem_count, has_name, has_attr_elev)
                })
                .unwrap();

            let (st_uuid, ifc_guid) = alloc_entity_uuid(&mut used_uuids, st_ent);
            let raw_name = st_ent.arg(2).and_then(|v| v.as_str()).unwrap_or("");
            let long_name = st_ent.arg(7).and_then(|v| v.as_str()).unwrap_or("");
            let name = make_bilingual_storey_name(raw_name, long_name, idx);

            let (h_src, h_conf) = read_source_height_provenance(&prop_idx, st_ent.id)
                .unwrap_or((ValueSource::Import, Confidence::High));

            let explicit_qty_h = cluster.iter().find_map(|(ent, _)| {
                prop_idx
                    .get_quantity(ent.id, "GROSSHEIGHT")
                    .or_else(|| prop_idx.get_quantity(ent.id, "NETHEIGHT"))
            });
            let next_diff = cluster_elevs
                .get(idx + 1)
                .map(|&next_e| next_e - elev)
                .filter(|&d| d > 0.5);

            let (f2f_val, confirmed) = if let Some(qh) = explicit_qty_h {
                (Val::new(qh, h_src, h_conf), h_src != ValueSource::Default)
            } else if let Some(diff) = next_diff {
                (
                    Val::new(diff, h_src, h_conf).with_reason("Derived from next storey elevation"),
                    h_src != ValueSource::Default,
                )
            } else {
                (
                    Val::defaulted(
                        3.0,
                        "Top/single storey without explicit floor-to-floor height",
                    ),
                    false,
                )
            };

            let elev_val = if st_ent.arg(9).and_then(|v| v.as_f64()).is_some() {
                Val::new(elev, h_src, h_conf)
            } else {
                Val::new(elev, ValueSource::Import, Confidence::Medium)
                    .with_reason("Taken from storey placement Z")
            };

            let mut refs = vec![EntityRefRecord::from_ifc(st_ent.id, ifc_guid)];
            storey_step_to_uuid.insert(st_ent.id, st_uuid);
            storey_elev_by_uuid.insert(st_uuid, elev);
            for &(dup_ent, _) in cluster {
                if dup_ent.id != st_ent.id {
                    let (dup_uuid, dup_guid) = alloc_entity_uuid(&mut used_uuids, dup_ent);
                    storey_step_to_uuid.insert(dup_ent.id, st_uuid);
                    storey_remap.insert(dup_uuid, st_uuid);
                    refs.push(EntityRefRecord::from_ifc(dup_ent.id, dup_guid));
                }
            }

            doc.building.storeys.push(Storey {
                id: st_uuid,
                name,
                order: idx as i32,
                elevation: elev_val,
                floor_to_floor: f2f_val,
                plan_transform: Transform2::default(),
                heights_confirmed: confirmed,
                refs,
            });
        }
    }

    let default_storey_uuid = doc.building.storeys[0].id;
    let storey_z_levels: Vec<(Uuid, f64)> = doc
        .building
        .storeys
        .iter()
        .map(|s| (s.id, s.elevation.value))
        .collect();

    let resolve_element_storey = |elem_id: u64, z_world: f64| -> Uuid {
        if let Some(&sp_id) = contained_in.get(&elem_id) {
            if let Some(&su) = storey_step_to_uuid.get(&sp_id) {
                return su;
            }
            // Element might be contained in an IfcSpace which is aggregated under an IfcBuildingStorey
            let mut cur = sp_id;
            for _ in 0..6 {
                if let Some(&p) = agg_parent.get(&cur) {
                    if let Some(&su) = storey_step_to_uuid.get(&p) {
                        return su;
                    }
                    cur = p;
                } else {
                    break;
                }
            }
        }
        let mut cur = elem_id;
        for _ in 0..6 {
            if let Some(&p) = agg_parent.get(&cur) {
                if let Some(&su) = storey_step_to_uuid.get(&p) {
                    return su;
                }
                cur = p;
            } else {
                break;
            }
        }
        // Fallback: closest storey at or below `z_world`
        storey_z_levels
            .iter()
            .rev()
            .find(|(_, elev)| z_world >= *elev - 0.25)
            .map(|(id, _)| *id)
            .unwrap_or(default_storey_uuid)
    };

    // Index `IfcRelVoidsElement` and `IfcRelFillsElement`
    // `wall_to_openings`: building_elem_id -> Vec<opening_elem_id>
    // `opening_to_filler`: opening_elem_id -> door_or_window_id
    let mut wall_to_openings: HashMap<u64, Vec<u64>> = HashMap::new();
    let mut opening_to_host: HashMap<u64, u64> = HashMap::new();
    for rel in graph.entities_of_type("IFCRELVOIDSELEMENT") {
        if let (Some(host_id), Some(open_id)) = (
            rel.arg(4).and_then(|v| v.as_ref()),
            rel.arg(5).and_then(|v| v.as_ref()),
        ) {
            wall_to_openings.entry(host_id).or_default().push(open_id);
            opening_to_host.insert(open_id, host_id);
        }
    }

    let mut opening_to_filler: HashMap<u64, u64> = HashMap::new();
    let mut filler_to_opening: HashMap<u64, u64> = HashMap::new();
    for rel in graph.entities_of_type("IFCRELFILLSELEMENT") {
        if let (Some(open_id), Some(fill_id)) = (
            rel.arg(4).and_then(|v| v.as_ref()),
            rel.arg(5).and_then(|v| v.as_ref()),
        ) {
            opening_to_filler.insert(open_id, fill_id);
            filler_to_opening.insert(fill_id, open_id);
        }
    }

    let mut meshes: BTreeMap<Uuid, Mesh3D> = BTreeMap::new();
    let mut architectural_step_ids: HashSet<u64> = HashSet::new();

    // Mark root spatial structure & architectural relationships as understood
    for t in [
        "IFCPROJECT",
        "IFCSITE",
        "IFCBUILDING",
        "IFCBUILDINGSTOREY",
        "IFCRELAGGREGATES",
        "IFCRELCONTAINEDINSPATIALSTRUCTURE",
        "IFCRELVOIDSELEMENT",
        "IFCRELFILLSELEMENT",
        "IFCRELSPACEBOUNDARY",
        "IFCRELSPACEBOUNDARY1STLEVEL",
        "IFCRELSPACEBOUNDARY2NDLEVEL",
        "IFCRELDEFINESBYTYPE",
    ] {
        for e in graph.entities_of_type(t) {
            architectural_step_ids.insert(e.id);
        }
    }
    architectural_step_ids.extend(&prop_idx.consumed_pset_ids);

    // 2. Walls (`IfcWall`, `IfcWallStandardCase`, `IfcWallElementedCase`, `IfcCurtainWall`)
    let mut wall_step_to_uuid: HashMap<u64, Uuid> = HashMap::new();
    let mut wall_step_to_index: HashMap<u64, usize> = HashMap::new();
    let mut wall_raw_meshes: HashMap<Uuid, (Mesh3D, Option<f64>, Vec<HalfSpaceClip>, bool)> =
        HashMap::new();

    for wall_ent in graph.entities.values().filter(|e| {
        matches!(
            e.entity_type.as_str(),
            "IFCWALL" | "IFCWALLSTANDARDCASE" | "IFCWALLELEMENTEDCASE" | "IFCCURTAINWALL"
        )
    }) {
        let is_curtain_wall = wall_ent.entity_type == "IFCCURTAINWALL";
        architectural_step_ids.insert(wall_ent.id);
        let (wall_uuid, ifc_guid) = alloc_entity_uuid(&mut used_uuids, wall_ent);
        let world_mat = element_world_mat(graph, wall_ent, &units, rebase_vec);
        let mut raw_mesh = extract_product_mesh(graph, wall_ent, &world_mat, &units);
        if is_curtain_wall {
            // Curtain wall geometry commonly lives on aggregated `IfcPlate` / `IfcMember` children.
            let mut stack: Vec<u64> = agg_children.get(&wall_ent.id).cloned().unwrap_or_default();
            let mut visited: HashSet<u64> = HashSet::new();
            while let Some(child_id) = stack.pop() {
                if !visited.insert(child_id) {
                    continue;
                }
                if let Some(child_ent) = graph.get(child_id) {
                    architectural_step_ids.insert(child_ent.id);
                    let child_mat = element_world_mat(graph, child_ent, &units, rebase_vec);
                    let child_mesh = extract_product_mesh(graph, child_ent, &child_mat, &units);
                    raw_mesh.append(&child_mesh);
                }
                if let Some(grandchildren) = agg_children.get(&child_id) {
                    stack.extend(grandchildren.iter().copied());
                }
            }
        }
        let bbox = raw_mesh.bbox();
        let z_min = bbox
            .map(|(mn, _)| mn[2])
            .unwrap_or_else(|| world_mat.translation()[2]);
        let storey_uuid = resolve_element_storey(wall_ent.id, z_min);
        let storey_elev = storey_elev_by_uuid
            .get(&storey_uuid)
            .copied()
            .unwrap_or(0.0);

        let extrusion_info = extract_primary_extrusion(graph, wall_ent, &world_mat, &units);
        let axis_sampled = extract_product_axis_curves(graph, wall_ent, &world_mat, &units);

        let (axis_curves, thickness_val) = derive_wall_axis_and_thickness(
            axis_sampled.as_ref(),
            extrusion_info.as_ref().map(|(p, _, _)| p),
            &raw_mesh,
            bbox,
            &world_mat,
            &prop_idx,
            wall_ent.id,
            is_curtain_wall,
        );

        let (src_h_src, src_h_conf) = read_source_height_provenance(&prop_idx, wall_ent.id)
            .unwrap_or((ValueSource::Import, Confidence::High));

        let unclipped_ext_h = extrusion_info.as_ref().map(|(_, _, h)| *h);
        let qto_wall_h = prop_idx
            .get_quantity(wall_ent.id, "HEIGHT")
            .or_else(|| prop_idx.get_quantity(wall_ent.id, "NETHEIGHT"))
            .or_else(|| prop_idx.get_quantity(wall_ent.id, "GROSSHEIGHT"))
            .filter(|&h| h > 0.05);
        let height_val = if let Some((_, _, ext_h)) = extrusion_info {
            let actual_h = bbox
                .map(|(mn, mx)| (mx[2] - mn[2]).max(ext_h.min(mx[2] - mn[2])))
                .unwrap_or(ext_h);
            Val::new(actual_h, src_h_src, src_h_conf)
        } else if let Some(qh) = qto_wall_h {
            Val::new(qh, src_h_src, src_h_conf)
        } else if let Some((mn, mx)) = bbox {
            if mx[2] - mn[2] > 0.05 {
                Val::new(mx[2] - mn[2], src_h_src, src_h_conf)
            } else {
                Val::defaulted(2.8, "Wall mesh lacks vertical height; applied default")
            }
        } else {
            Val::defaulted(2.8, "Wall lacks geometry height; applied default")
        };

        let base_rel = z_min - storey_elev;
        let base_val = Val::new(base_rel, src_h_src, src_h_conf);

        // `IsExternal` from `Pset_WallCommon` (or `Pset_CurtainWallCommon` for curtain walls)
        let ext_prop = if is_curtain_wall {
            prop_idx
                .get_prop(wall_ent.id, "Pset_CurtainWallCommon", "IsExternal")
                .or_else(|| prop_idx.get_prop(wall_ent.id, "Pset_WallCommon", "IsExternal"))
        } else {
            prop_idx.get_prop(wall_ent.id, "Pset_WallCommon", "IsExternal")
        };
        let exterior_val = if let Some(ext_bool) = ext_prop.and_then(|v| v.as_bool()) {
            let pset_label = if is_curtain_wall {
                "Pset_CurtainWallCommon"
            } else {
                "Pset_WallCommon"
            };
            Val::new(ext_bool, ValueSource::Import, Confidence::High).with_reason(format!(
                "{pset_label}.IsExternal = .{}.",
                if ext_bool { "T" } else { "F" }
            ))
        } else {
            Val::new(false, ValueSource::Import, Confidence::Low)
                .with_reason("Pset_WallCommon.IsExternal not present in IFC")
        };

        // `LoadBearing` from `Pset_WallCommon` / `Pset_SourceProvenance` / `PredefinedType`
        let (role_val, wall_lock) = classify_wall_role(wall_ent, &prop_idx);

        let label = wall_ent
            .arg(2)
            .and_then(|v| v.as_str())
            .filter(|s| !s.is_empty())
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| format!("W{}", doc.building.walls.len() + 1));

        let has_boolean_clip = has_boolean_clipping(graph, wall_ent);
        let bool_clips = if has_boolean_clip {
            extract_boolean_clips(graph, wall_ent, &world_mat, &units)
        } else {
            Vec::new()
        };
        wall_raw_meshes.insert(
            wall_uuid,
            (raw_mesh, unclipped_ext_h, bool_clips, has_boolean_clip),
        );
        wall_step_to_uuid.insert(wall_ent.id, wall_uuid);
        wall_step_to_index.insert(wall_ent.id, doc.building.walls.len());

        doc.building.walls.push(Wall {
            id: wall_uuid,
            label,
            storey: storey_uuid,
            axis: axis_curves,
            thickness: thickness_val,
            base: base_val,
            height: height_val,
            exterior: exterior_val,
            role: role_val,
            joins: Vec::new(),
            refs: vec![EntityRefRecord::from_ifc(wall_ent.id, ifc_guid)],
            lock: wall_lock,
        });
    }

    compute_wall_joins(&mut doc.building.walls, doc.tolerance_m.max(0.05));

    // Update single-storey default height if all walls on that storey had clear imported heights
    for storey in &mut doc.building.storeys {
        if storey.floor_to_floor.source == ValueSource::Default {
            let max_wall_h = doc
                .building
                .walls
                .iter()
                .filter(|w| w.storey == storey.id && w.height.source != ValueSource::Default)
                .map(|w| w.base.value.max(0.0) + w.height.value)
                .fold(0.0_f64, f64::max);
            if max_wall_h > 1.8 {
                storey.floor_to_floor =
                    Val::new(max_wall_h, ValueSource::Import, Confidence::Medium)
                        .with_reason("Inferred from imported wall heights on storey");
                storey.heights_confirmed = true;
            }
        }
    }

    // 3. Openings (`IfcOpeningElement` + `IfcRelVoidsElement` + `IfcRelFillsElement` -> `IfcDoor` / `IfcWindow`)
    let mut wall_cutouts: HashMap<Uuid, Vec<(f64, f64, f64, f64)>> = HashMap::new();
    let mut handled_fillers: HashSet<u64> = HashSet::new();

    for open_ent in graph.entities.values().filter(|e| {
        matches!(
            e.entity_type.as_str(),
            "IFCOPENINGELEMENT" | "IFCOPENINGSTANDARDCASE"
        )
    }) {
        architectural_step_ids.insert(open_ent.id);
        let Some(&host_step_id) = opening_to_host.get(&open_ent.id) else {
            continue;
        };
        let Some(&wall_idx) = wall_step_to_index.get(&host_step_id) else {
            continue;
        };
        let host_wall = doc.building.walls[wall_idx].clone();

        let open_world_mat = element_world_mat(graph, open_ent, &units, rebase_vec);
        let open_mesh = extract_product_mesh(graph, open_ent, &open_world_mat, &units);
        let open_ext_prof = extract_primary_extrusion(graph, open_ent, &open_world_mat, &units);

        let filler_ent = opening_to_filler
            .get(&open_ent.id)
            .and_then(|&fid| graph.get(fid));

        if let Some(f_ent) = filler_ent {
            architectural_step_ids.insert(f_ent.id);
            handled_fillers.insert(f_ent.id);
        }

        let primary_ent = filler_ent.unwrap_or(open_ent);
        let (opening_uuid, primary_guid) = alloc_entity_uuid(&mut used_uuids, primary_ent);
        let void_guid = if filler_ent.is_some() {
            open_ent.global_id().map(ToOwned::to_owned)
        } else {
            None
        };

        let kind = match filler_ent.map(|e| e.entity_type.as_str()) {
            Some("IFCDOOR" | "IFCDOORSTANDARDCASE") => OpeningKind::Door,
            Some("IFCWINDOW" | "IFCWINDOWSTANDARDCASE") => OpeningKind::Window,
            _ => OpeningKind::Void,
        };

        let filler_mat = filler_ent
            .map(|f| element_world_mat(graph, f, &units, rebase_vec))
            .unwrap_or(open_world_mat);
        let filler_mesh = filler_ent
            .map(|f| extract_product_mesh(graph, f, &filler_mat, &units))
            .unwrap_or_default();
        let filler_ext_prof =
            filler_ent.and_then(|f| extract_primary_extrusion(graph, f, &filler_mat, &units));

        // Read dimensions from instance attributes (`OverallHeight`, `OverallWidth`),
        // `IfcRelDefinesByType` / `Pset_DoorCommon` / `Pset_WindowCommon`, and `IfcElementQuantity`
        // BEFORE geometry fallback.
        let (attr_width, attr_height) =
            read_opening_dimensions(filler_ent, open_ent, &prop_idx, &units);

        let geom_mesh = if !open_mesh.is_empty() {
            Some(&open_mesh)
        } else if !filler_mesh.is_empty() {
            Some(&filler_mesh)
        } else {
            None
        };
        let geom_profile = open_ext_prof
            .as_ref()
            .map(|(p, _, _)| p.outer.as_slice())
            .or_else(|| filler_ext_prof.as_ref().map(|(p, _, _)| p.outer.as_slice()));
        let geom_z_range = open_ext_prof
            .as_ref()
            .map(|(_, z0, h)| (*z0, *h))
            .or_else(|| filler_ext_prof.as_ref().map(|(_, z0, h)| (*z0, *h)));

        let (geom_offset, geom_width, geom_z_min, geom_height) = measure_opening_along_wall(
            &host_wall,
            geom_mesh,
            geom_profile,
            geom_z_range,
            open_world_mat.translation(),
            attr_width,
        );

        let width_m = attr_width.unwrap_or(geom_width).max(0.02);
        let height_m = attr_height.unwrap_or(geom_height).max(0.02);

        let storey_elev = storey_elev_by_uuid
            .get(&host_wall.storey)
            .copied()
            .unwrap_or(0.0);
        let wall_abs_base = storey_elev + host_wall.base.value;
        let sill_m = (geom_z_min - wall_abs_base).max(0.0);

        // Always cut the void out of the host wall's 3D mesh
        wall_cutouts.entry(host_wall.id).or_default().push((
            geom_offset,
            width_m,
            sill_m,
            height_m,
        ));

        // Filter tiny MEP pipe / HVAC sleeves without an `IfcDoor`/`IfcWindow` filler:
        // they cut visual voids in the 3D wall mesh without becoming regulated Opening entities.
        if filler_ent.is_none() && is_mep_sleeve_opening(open_ent, width_m, height_m) {
            continue;
        }

        let (src_h_src, src_h_conf) = read_source_height_provenance(&prop_idx, primary_ent.id)
            .unwrap_or((ValueSource::Import, Confidence::High));

        // CRITICAL: `clear_width` is populated ONLY when explicit evidence
        // exists in `Pset_DoorCommon.ClearWidth` (or `Qto_DoorBaseQuantities.ClearWidth`),
        // NEVER copied from nominal `OverallWidth`!
        let clear_width = if kind == OpeningKind::Door {
            extract_explicit_door_clear_width(&prop_idx, primary_ent.id, &units)
        } else {
            None
        };

        let swing = filler_ent.and_then(|f| extract_door_swing(graph, f, &prop_idx));

        let label = primary_ent
            .arg(2)
            .and_then(|v| v.as_str())
            .filter(|s| !s.is_empty())
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| match kind {
                OpeningKind::Door => format!("D{}", doc.building.openings.len() + 1),
                OpeningKind::Window => format!("WIN{}", doc.building.openings.len() + 1),
                OpeningKind::Void => format!("V{}", doc.building.openings.len() + 1),
            });

        let mut refs = vec![EntityRefRecord::from_ifc(primary_ent.id, primary_guid)];
        if filler_ent.is_some() {
            refs.push(EntityRefRecord::from_ifc(
                open_ent.id,
                open_ent.global_id().map(ToOwned::to_owned),
            ));
        }

        // Mesh for door/window leaf & frame
        let final_filler_mesh = if !filler_mesh.is_empty() {
            filler_mesh
        } else if kind != OpeningKind::Void {
            synthesize_opening_leaf_mesh(
                &host_wall,
                wall_abs_base,
                geom_offset,
                width_m,
                sill_m,
                height_m,
            )
        } else {
            Mesh3D::default()
        };
        if !final_filler_mesh.is_empty() {
            meshes.insert(opening_uuid, final_filler_mesh);
        }

        doc.building.openings.push(Opening {
            id: opening_uuid,
            label,
            storey: host_wall.storey,
            host: host_wall.id,
            offset: geom_offset,
            kind,
            width: Val::imported(width_m),
            clear_width,
            height: Val::new(height_m, src_h_src, src_h_conf),
            sill: Val::new(sill_m, src_h_src, src_h_conf),
            swing,
            void_ifc_guid: void_guid,
            refs,
            lock: None,
        });
    }

    // Also handle standalone `IfcDoor` / `IfcWindow` placed without `IfcRelFillsElement`
    // (common in simplified BIM exports) by snapping to nearest coaxial wall on the storey!
    for dw_ent in graph.entities.values().filter(|e| {
        matches!(
            e.entity_type.as_str(),
            "IFCDOOR" | "IFCDOORSTANDARDCASE" | "IFCWINDOW" | "IFCWINDOWSTANDARDCASE"
        ) && !handled_fillers.contains(&e.id)
    }) {
        architectural_step_ids.insert(dw_ent.id);
        let world_mat = element_world_mat(graph, dw_ent, &units, rebase_vec);
        let dw_mesh = extract_product_mesh(graph, dw_ent, &world_mat, &units);
        let dw_pos = world_mat.translation();
        let storey_uuid = resolve_element_storey(dw_ent.id, dw_pos[2]);

        if let Some(host_wall) =
            find_nearest_wall(&doc.building.walls, storey_uuid, [dw_pos[0], dw_pos[1]])
        {
            let host_wall = host_wall.clone();
            let (opening_uuid, ifc_guid) = alloc_entity_uuid(&mut used_uuids, dw_ent);
            let kind = if dw_ent.entity_type.starts_with("IFCDOOR") {
                OpeningKind::Door
            } else {
                OpeningKind::Window
            };
            let (attr_w_opt, attr_h_opt) =
                read_opening_dimensions(Some(dw_ent), dw_ent, &prop_idx, &units);
            let attr_h = attr_h_opt.unwrap_or(if kind == OpeningKind::Door { 2.1 } else { 1.2 });
            let attr_w = attr_w_opt.unwrap_or(0.9);
            let dw_ext_prof = extract_primary_extrusion(graph, dw_ent, &world_mat, &units);
            let (offset, _, z_min, _) = measure_opening_along_wall(
                &host_wall,
                if dw_mesh.is_empty() {
                    None
                } else {
                    Some(&dw_mesh)
                },
                dw_ext_prof.as_ref().map(|(p, _, _)| p.outer.as_slice()),
                dw_ext_prof.as_ref().map(|(_, z0, h)| (*z0, *h)),
                dw_pos,
                Some(attr_w),
            );
            let storey_elev = storey_elev_by_uuid
                .get(&host_wall.storey)
                .copied()
                .unwrap_or(0.0);
            let wall_abs_base = storey_elev + host_wall.base.value;
            let sill_m = (z_min - wall_abs_base).max(0.0);
            let clear_width = if kind == OpeningKind::Door {
                extract_explicit_door_clear_width(&prop_idx, dw_ent.id, &units)
            } else {
                None
            };
            let swing = extract_door_swing(graph, dw_ent, &prop_idx);

            wall_cutouts
                .entry(host_wall.id)
                .or_default()
                .push((offset, attr_w, sill_m, attr_h));

            let final_mesh = if !dw_mesh.is_empty() {
                dw_mesh
            } else {
                synthesize_opening_leaf_mesh(
                    &host_wall,
                    wall_abs_base,
                    offset,
                    attr_w,
                    sill_m,
                    attr_h,
                )
            };
            meshes.insert(opening_uuid, final_mesh);

            let label = dw_ent
                .arg(2)
                .and_then(|v| v.as_str())
                .filter(|s| !s.is_empty())
                .map(ToOwned::to_owned)
                .unwrap_or_else(|| format!("O{}", doc.building.openings.len() + 1));

            doc.building.openings.push(Opening {
                id: opening_uuid,
                label,
                storey: host_wall.storey,
                host: host_wall.id,
                offset,
                kind,
                width: Val::imported(attr_w),
                clear_width,
                height: Val::imported(attr_h),
                sill: Val::imported(sill_m),
                swing,
                void_ifc_guid: None,
                refs: vec![EntityRefRecord::from_ifc(dw_ent.id, ifc_guid)],
                lock: None,
            });
        }
    }

    // Finalize wall meshes (cutting hosted openings out cleanly AND applying half-space boolean clips!)
    for wall in &doc.building.walls {
        let cutouts = wall_cutouts.get(&wall.id).cloned().unwrap_or_default();
        let storey_elev = storey_elev_by_uuid
            .get(&wall.storey)
            .copied()
            .unwrap_or(0.0);
        let abs_base = storey_elev + wall.base.value;
        let (raw_mesh, unclipped_ext_h, bool_clips, has_clip) =
            wall_raw_meshes.remove(&wall.id).unwrap_or_default();

        let wall_mesh = if !cutouts.is_empty() && !bool_clips.is_empty() {
            // Punch openings into the FULL unclipped height first, then apply every half-space
            // boolean clipping plane so gable walls keep BOTH angled roof cut AND door/window voids!
            let base_h = unclipped_ext_h
                .unwrap_or(wall.height.value)
                .max(wall.height.value);
            let mut m = build_wall_mesh_with_openings(
                &wall.axis,
                wall.thickness.value,
                abs_base,
                base_h,
                &cutouts,
            );
            for clip in &bool_clips {
                m = clip_mesh_by_halfspace(
                    &m,
                    clip.plane_origin,
                    clip.keep_normal,
                    clip.polygonal_bound.as_ref(),
                );
            }
            if m.is_empty() {
                report.items.push(ReportItem {
                    status: ReportStatus::Approximated,
                    handle: wall
                        .refs
                        .first()
                        .and_then(|r| r.handles.first().cloned())
                        .unwrap_or_else(|| wall.label.clone()),
                    entity_type: "IFCWALL".to_string(),
                    sheet: None,
                    message_he: "חיתוך בוליאני יצר גיאומטריה ריקה; נשמר גוף הקיר המקורי"
                        .to_string(),
                    message_en: "Boolean clip produced empty wall mesh; retained original body"
                        .to_string(),
                });
                raw_mesh
            } else {
                m
            }
        } else if !cutouts.is_empty() && has_clip && bool_clips.is_empty() {
            // Never silently return an uncut wall mesh when boolean operand could not be
            // evaluated as half-space clips: cut openings into the wall extrusion and report it.
            let handle = wall
                .refs
                .first()
                .and_then(|r| r.handles.first().cloned())
                .unwrap_or_else(|| wall.label.clone());
            report.items.push(ReportItem {
                status: ReportStatus::Approximated,
                handle: handle.clone(),
                entity_type: "IFCBOOLEANRESULT".to_string(),
                sheet: None,
                message_he: "אופרנד חיתוך בוליאני שאינו חצי-מרחב; הפתחים נחתכו בגוף הקיר המוחץ"
                    .to_string(),
                message_en:
                    "Non-halfspace boolean clipping operand could not be evaluated; openings cut into extruded wall mesh"
                        .to_string(),
            });
            report.warnings.push(format!(
                "Wall {handle} has non-halfspace boolean operand; openings cut into extruded wall mesh"
            ));
            let base_h = unclipped_ext_h
                .unwrap_or(wall.height.value)
                .max(wall.height.value);
            build_wall_mesh_with_openings(
                &wall.axis,
                wall.thickness.value,
                abs_base,
                base_h,
                &cutouts,
            )
        } else if !cutouts.is_empty() && !has_clip {
            build_wall_mesh_with_openings(
                &wall.axis,
                wall.thickness.value,
                abs_base,
                wall.height.value,
                &cutouts,
            )
        } else if !raw_mesh.is_empty() {
            if has_clip && bool_clips.is_empty() {
                let handle = wall
                    .refs
                    .first()
                    .and_then(|r| r.handles.first().cloned())
                    .unwrap_or_else(|| wall.label.clone());
                report.items.push(ReportItem {
                    status: ReportStatus::Approximated,
                    handle: handle.clone(),
                    entity_type: "IFCBOOLEANRESULT".to_string(),
                    sheet: None,
                    message_he: "אופרנד חיתוך בוליאני שאינו חצי-מרחב נשמר בקירוב"
                        .to_string(),
                    message_en:
                        "Non-halfspace boolean clipping operand approximated with raw representation"
                            .to_string(),
                });
                report.warnings.push(format!(
                    "Wall {handle} has non-halfspace boolean operand; raw mesh kept"
                ));
            }
            raw_mesh
        } else {
            build_wall_mesh_with_openings(
                &wall.axis,
                wall.thickness.value,
                abs_base,
                wall.height.value,
                &cutouts,
            )
        };
        if !wall_mesh.is_empty() {
            meshes.insert(wall.id, wall_mesh);
        }
    }

    // Collect landing slab IDs aggregated under `IfcStair` so we don't duplicate them as floor slabs if desired,
    // or map regular `IfcSlab` (`.FLOOR.`, `.BASESLAB.`, `.LANDING.`) and `.ROOF.` slabs.
    let mut stair_aggregated_children: HashSet<u64> = HashSet::new();
    for st in graph.entities_of_type("IFCSTAIR") {
        if let Some(children) = agg_children.get(&st.id) {
            for &cid in children {
                if let Some(cent) = graph.get(cid) {
                    if cent.entity_type == "IFCSTAIRFLIGHT" {
                        stair_aggregated_children.insert(cid);
                    }
                }
            }
        }
    }

    // 4. Slabs (`IfcSlab`, `IfcSlabStandardCase`, `IfcSlabElementedCase`)
    for slab_ent in graph.entities.values().filter(|e| {
        matches!(
            e.entity_type.as_str(),
            "IFCSLAB" | "IFCSLABSTANDARDCASE" | "IFCSLABELEMENTEDCASE"
        )
    }) {
        architectural_step_ids.insert(slab_ent.id);
        let predef = slab_ent.arg(8).and_then(|v| v.as_enum()).unwrap_or("FLOOR");
        let world_mat = element_world_mat(graph, slab_ent, &units, rebase_vec);
        let mut mesh = extract_product_mesh(graph, slab_ent, &world_mat, &units);
        let bbox = mesh.bbox();
        let z_top = bbox
            .map(|(_, mx)| mx[2])
            .unwrap_or_else(|| world_mat.translation()[2]);
        let storey_uuid = resolve_element_storey(slab_ent.id, z_top);
        let storey_elev = storey_elev_by_uuid
            .get(&storey_uuid)
            .copied()
            .unwrap_or(0.0);

        let slab_explicit_thick = prop_idx
            .get_material_layer_info(slab_ent.id)
            .map(|m| m.total_thickness_m)
            .or_else(|| prop_idx.get_quantity(slab_ent.id, "WIDTH"))
            .or_else(|| prop_idx.get_quantity(slab_ent.id, "DEPTH"))
            .or_else(|| prop_idx.get_quantity(slab_ent.id, "THICKNESS"))
            .filter(|&t| t > 0.01);

        let ext_info = extract_primary_extrusion(graph, slab_ent, &world_mat, &units);
        let (outline, mut outer_pts_2d, mut hole_pts_2d, mut holes, thickness_m) =
            if let Some((prof, _, depth)) = ext_info {
                let thick = slab_explicit_thick.unwrap_or(depth);
                (
                    prof.outer_curves,
                    prof.outer,
                    prof.holes,
                    prof.hole_curves,
                    thick,
                )
            } else if let Some((outer_pts, hole_rings)) =
                extract_horizontal_footprint_with_holes(&mesh)
            {
                let thick = slab_explicit_thick
                    .or_else(|| bbox.map(|(mn, mx)| (mx[2] - mn[2]).max(0.05)))
                    .unwrap_or(0.2);
                (
                    polygon_to_curves(&outer_pts),
                    outer_pts,
                    hole_rings.clone(),
                    hole_rings.iter().map(|h| polygon_to_curves(h)).collect(),
                    thick,
                )
            } else if let Some((rect, obb_thick)) = oriented_footprint_from_mesh(&world_mat, &mesh)
            {
                let thick = slab_explicit_thick.unwrap_or(obb_thick.max(0.05));
                (
                    polygon_to_curves(&rect),
                    rect,
                    Vec::new(),
                    Vec::new(),
                    thick,
                )
            } else if let Some((mn, mx)) = bbox {
                let rect = vec![
                    [mn[0], mn[1]],
                    [mx[0], mn[1]],
                    [mx[0], mx[1]],
                    [mn[0], mx[1]],
                ];
                let thick = slab_explicit_thick.unwrap_or((mx[2] - mn[2]).max(0.2));
                (
                    polygon_to_curves(&rect),
                    rect,
                    Vec::new(),
                    Vec::new(),
                    thick,
                )
            } else {
                (
                    Vec::new(),
                    Vec::new(),
                    Vec::new(),
                    Vec::new(),
                    slab_explicit_thick.unwrap_or(0.2),
                )
            };

        // Also include vertical `IfcOpeningElement` voids cutting this slab, and rebuild
        // the slab 3D mesh with those holes punched out so voids appear in 3D as well.
        let mut added_slab_void = false;
        if let Some(void_ids) = wall_to_openings.get(&slab_ent.id) {
            for &vid in void_ids {
                architectural_step_ids.insert(vid);
                if let Some(vent) = graph.get(vid) {
                    let vmat = element_world_mat(graph, vent, &units, rebase_vec);
                    if let Some((vprof, _, _)) =
                        extract_primary_extrusion(graph, vent, &vmat, &units)
                    {
                        if vprof.outer.len() >= 3 {
                            hole_pts_2d.push(vprof.outer);
                            holes.push(vprof.outer_curves);
                            added_slab_void = true;
                        }
                    }
                }
            }
        }
        if added_slab_void && outer_pts_2d.len() >= 3 {
            let z_min = bbox
                .map(|(mn, _)| mn[2])
                .unwrap_or(storey_elev - thickness_m);
            let prof_with_holes = Profile2D {
                outer: std::mem::take(&mut outer_pts_2d),
                holes: hole_pts_2d,
                outer_curves: outline.clone(),
                hole_curves: holes.clone(),
            };
            let cut_mesh = extrude_profile_to_mesh(
                &prof_with_holes,
                [0.0, 0.0, thickness_m],
                &Mat4::from_translation([0.0, 0.0, z_min]),
            );
            if !cut_mesh.is_empty() {
                mesh = cut_mesh;
            }
        }

        let (slab_uuid, ifc_guid) = alloc_entity_uuid(&mut used_uuids, slab_ent);
        let label = slab_ent
            .arg(2)
            .and_then(|v| v.as_str())
            .filter(|s| !s.is_empty())
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| format!("SL{}", doc.building.slabs.len() + 1));

        if !mesh.is_empty() {
            meshes.insert(slab_uuid, mesh);
        }

        if predef == "ROOF" {
            let z_min = bbox.map(|(mn, _)| mn[2]).unwrap_or(storey_elev + 2.8);
            doc.building.roofs.push(Roof {
                id: slab_uuid,
                label,
                storey: storey_uuid,
                outline,
                form: RoofForm::Flat,
                thickness: Val::imported(thickness_m),
                pitch: None,
                base_offset: z_min - storey_elev,
                refs: vec![EntityRefRecord::from_ifc(slab_ent.id, ifc_guid)],
                lock: None,
            });
        } else {
            let z_min = bbox
                .map(|(mn, _)| mn[2])
                .unwrap_or(storey_elev - thickness_m);
            doc.building.slabs.push(Slab {
                id: slab_uuid,
                label,
                storey: storey_uuid,
                outline,
                thickness: Val::imported(thickness_m),
                holes,
                elevation_offset: z_min - storey_elev,
                refs: vec![EntityRefRecord::from_ifc(slab_ent.id, ifc_guid)],
                lock: None,
            });
        }
    }

    // 5. Roofs (`IfcRoof`)
    for roof_ent in graph.entities_of_type("IFCROOF") {
        architectural_step_ids.insert(roof_ent.id);
        let (roof_uuid, ifc_guid) = alloc_entity_uuid(&mut used_uuids, roof_ent);
        let world_mat = element_world_mat(graph, roof_ent, &units, rebase_vec);
        let mut roof_mesh = extract_product_mesh(graph, roof_ent, &world_mat, &units);
        if let Some(children) = agg_children.get(&roof_ent.id) {
            for &cid in children {
                if let Some(cent) = graph.get(cid) {
                    let cmat = element_world_mat(graph, cent, &units, rebase_vec);
                    roof_mesh.append(&extract_product_mesh(graph, cent, &cmat, &units));
                }
            }
        }
        let bbox = roof_mesh.bbox();
        let z_min = bbox
            .map(|(mn, _)| mn[2])
            .unwrap_or_else(|| world_mat.translation()[2]);
        let storey_uuid = resolve_element_storey(roof_ent.id, z_min);
        let storey_elev = storey_elev_by_uuid
            .get(&storey_uuid)
            .copied()
            .unwrap_or(0.0);

        let form = match roof_ent
            .arg(8)
            .and_then(|v| v.as_enum())
            .unwrap_or("FLAT_ROOF")
        {
            "FLAT_ROOF" => RoofForm::Flat,
            "SHED_ROOF" => RoofForm::Shed,
            "GABLE_ROOF" => RoofForm::Gable,
            "HIP_ROOF" | "HIPPED_GABLE_ROOF" => RoofForm::Hip,
            _ => RoofForm::Complex,
        };

        let roof_explicit_thick = prop_idx
            .get_material_layer_info(roof_ent.id)
            .map(|m| m.total_thickness_m)
            .or_else(|| prop_idx.get_quantity(roof_ent.id, "WIDTH"))
            .or_else(|| prop_idx.get_quantity(roof_ent.id, "DEPTH"))
            .or_else(|| prop_idx.get_quantity(roof_ent.id, "THICKNESS"))
            .filter(|&t| t > 0.01);

        let (outline, thickness_m) = if let Some((prof, _, depth)) =
            extract_primary_extrusion(graph, roof_ent, &world_mat, &units)
        {
            (prof.outer_curves, roof_explicit_thick.unwrap_or(depth))
        } else if let Some((outer_pts, _)) = extract_horizontal_footprint_with_holes(&roof_mesh) {
            let thick = roof_explicit_thick
                .or_else(|| bbox.map(|(mn, mx)| (mx[2] - mn[2]).clamp(0.15, 0.4)))
                .unwrap_or(0.25);
            (polygon_to_curves(&outer_pts), thick)
        } else if let Some((rect, obb_thick)) = oriented_footprint_from_mesh(&world_mat, &roof_mesh)
        {
            let thick = roof_explicit_thick.unwrap_or(obb_thick.clamp(0.15, 0.4));
            (polygon_to_curves(&rect), thick)
        } else if let Some((mn, mx)) = bbox {
            let rect = vec![
                [mn[0], mn[1]],
                [mx[0], mn[1]],
                [mx[0], mx[1]],
                [mn[0], mx[1]],
            ];
            let thick = roof_explicit_thick.unwrap_or((mx[2] - mn[2]).clamp(0.15, 0.4));
            (polygon_to_curves(&rect), thick)
        } else {
            (Vec::new(), roof_explicit_thick.unwrap_or(0.25))
        };

        let pitch = prop_idx
            .get_prop(roof_ent.id, "Pset_RoofCommon", "PitchAngle")
            .or_else(|| prop_idx.get_any_prop(roof_ent.id, "Pitch"))
            .and_then(|v| v.as_f64())
            .map(Val::imported);

        let label = roof_ent
            .arg(2)
            .and_then(|v| v.as_str())
            .filter(|s| !s.is_empty())
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| format!("RF{}", doc.building.roofs.len() + 1));

        if !roof_mesh.is_empty() {
            meshes.insert(roof_uuid, roof_mesh);
        }

        doc.building.roofs.push(Roof {
            id: roof_uuid,
            label,
            storey: storey_uuid,
            outline,
            form,
            thickness: Val::imported(thickness_m),
            pitch,
            base_offset: z_min - storey_elev,
            refs: vec![EntityRefRecord::from_ifc(roof_ent.id, ifc_guid)],
            lock: None,
        });
    }

    // 6. Stairs (`IfcStair` aggregating `IfcStairFlight`s, plus standalone `IfcStairFlight`s)
    for stair_ent in graph.entities_of_type("IFCSTAIR") {
        architectural_step_ids.insert(stair_ent.id);
        let (stair_uuid, ifc_guid) = alloc_entity_uuid(&mut used_uuids, stair_ent);
        let world_mat = element_world_mat(graph, stair_ent, &units, rebase_vec);
        let mut stair_mesh = extract_product_mesh(graph, stair_ent, &world_mat, &units);

        let mut flights = Vec::new();
        let mut riser_h_opt: Option<f64> = None;
        let mut tread_l_opt: Option<f64> = None;
        let mut width_opt: Option<f64> = None;

        if let Some(children) = agg_children.get(&stair_ent.id) {
            for &cid in children {
                let Some(cent) = graph.get(cid) else {
                    continue;
                };
                if cent.entity_type == "IFCSTAIRFLIGHT" {
                    architectural_step_ids.insert(cid);
                    let (fl, f_mesh, rh, tl) =
                        extract_stair_flight(graph, cent, &prop_idx, &units, rebase_vec);
                    riser_h_opt = riser_h_opt.or(rh);
                    tread_l_opt = tread_l_opt.or(tl);
                    width_opt = width_opt.or(Some(fl.width));
                    stair_mesh.append(&f_mesh);
                    flights.push(fl);
                }
            }
        }

        let bbox = stair_mesh.bbox();
        let z_min = bbox
            .map(|(mn, _)| mn[2])
            .unwrap_or_else(|| world_mat.translation()[2]);
        let z_max = bbox.map(|(_, mx)| mx[2]).unwrap_or(z_min + 3.0);
        let storey_uuid = resolve_element_storey(stair_ent.id, z_min);
        let to_storey = doc
            .building
            .storeys
            .iter()
            .find(|s| s.id != storey_uuid && (s.elevation.value - z_max).abs() < 0.6)
            .map(|s| s.id);

        if flights.is_empty() {
            let total_h = (z_max - z_min).max(2.7);
            let risers = (total_h / 0.17).round().max(1.0) as u32;
            let (start, end, w) = compute_oriented_flight_geometry(
                &world_mat,
                &stair_mesh,
                risers,
                risers.saturating_sub(1).max(1),
                riser_h_opt,
                tread_l_opt,
                width_opt,
            );
            flights.push(Flight {
                start,
                end,
                riser_count: risers,
                tread_count: risers.saturating_sub(1).max(1),
                width: w,
                ifc_guid: None,
            });
            width_opt = Some(w);
        }

        let riser_val = riser_h_opt
            .map(Val::imported)
            .unwrap_or_else(|| Val::defaulted(0.17, "Stair riser height not explicit in IFC"));
        let tread_val = tread_l_opt
            .map(Val::imported)
            .unwrap_or_else(|| Val::defaulted(0.28, "Stair tread length not explicit in IFC"));
        let width_val = Val::imported(width_opt.unwrap_or(1.1));

        let label = stair_ent
            .arg(2)
            .and_then(|v| v.as_str())
            .filter(|s| !s.is_empty())
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| format!("ST{}", doc.building.stairs.len() + 1));

        if !stair_mesh.is_empty() {
            meshes.insert(stair_uuid, stair_mesh);
        }

        doc.building.stairs.push(Stair {
            id: stair_uuid,
            label,
            storey: storey_uuid,
            to_storey,
            flights,
            riser: riser_val,
            tread: tread_val,
            width: width_val,
            refs: vec![EntityRefRecord::from_ifc(stair_ent.id, ifc_guid)],
            lock: None,
        });
    }

    // Standalone `IfcStairFlight` (not aggregated inside an `IfcStair`)
    for fl_ent in graph
        .entities_of_type("IFCSTAIRFLIGHT")
        .filter(|e| !stair_aggregated_children.contains(&e.id))
    {
        architectural_step_ids.insert(fl_ent.id);
        let (stair_uuid, ifc_guid) = alloc_entity_uuid(&mut used_uuids, fl_ent);
        let (fl, f_mesh, rh, tl) =
            extract_stair_flight(graph, fl_ent, &prop_idx, &units, rebase_vec);
        let storey_uuid = resolve_element_storey(fl_ent.id, fl.start[2]);
        let to_storey = doc
            .building
            .storeys
            .iter()
            .find(|s| s.id != storey_uuid && (s.elevation.value - fl.end[2]).abs() < 0.6)
            .map(|s| s.id);
        let width = fl.width;
        let label = fl_ent
            .arg(2)
            .and_then(|v| v.as_str())
            .filter(|s| !s.is_empty())
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| format!("ST{}", doc.building.stairs.len() + 1));
        if !f_mesh.is_empty() {
            meshes.insert(stair_uuid, f_mesh);
        }
        doc.building.stairs.push(Stair {
            id: stair_uuid,
            label,
            storey: storey_uuid,
            to_storey,
            flights: vec![fl],
            riser: rh
                .map(Val::imported)
                .unwrap_or_else(|| Val::defaulted(0.17, "Riser height not specified")),
            tread: tl
                .map(Val::imported)
                .unwrap_or_else(|| Val::defaulted(0.28, "Tread length not specified")),
            width: Val::imported(width),
            refs: vec![EntityRefRecord::from_ifc(fl_ent.id, ifc_guid)],
            lock: None,
        });
    }

    // 7. Railings (`IfcRailing`)
    for rail_ent in graph.entities_of_type("IFCRAILING") {
        architectural_step_ids.insert(rail_ent.id);
        let (rail_uuid, ifc_guid) = alloc_entity_uuid(&mut used_uuids, rail_ent);
        let world_mat = element_world_mat(graph, rail_ent, &units, rebase_vec);
        let mesh = extract_product_mesh(graph, rail_ent, &world_mat, &units);
        let bbox = mesh.bbox();
        let t = world_mat.translation();
        let z_min = bbox.map(|(mn, _)| mn[2]).unwrap_or(t[2]);
        let storey_uuid = resolve_element_storey(rail_ent.id, z_min);
        let height_m = prop_idx
            .get_prop(rail_ent.id, "Pset_RailingCommon", "Height")
            .and_then(|v| v.as_f64())
            .map(|h| h * units.length_to_m)
            .or_else(|| bbox.map(|(mn, mx)| (mx[2] - mn[2]).max(0.9)))
            .unwrap_or(1.05);
        let path = if let Some(axis_curve) =
            extract_product_path_curves(graph, rail_ent, &world_mat, &units)
        {
            axis_curve
                .points
                .into_iter()
                .map(|p| [p[0], p[1], z_min])
                .collect()
        } else if let Some((prof, _, _)) =
            extract_primary_extrusion(graph, rail_ent, &world_mat, &units)
        {
            if let Some((curves, _)) = derive_principal_axis_from_profile(&prof) {
                let mut pts = Vec::new();
                for c in &curves {
                    if pts.is_empty() {
                        let s = c.start_point();
                        pts.push([s[0], s[1], z_min]);
                    }
                    let e = c.end_point();
                    pts.push([e[0], e[1], z_min]);
                }
                pts
            } else {
                derive_principal_line_from_mesh(&mesh, z_min).unwrap_or_else(|| {
                    vec![
                        t,
                        [
                            t[0] + world_mat.x_axis()[0],
                            t[1] + world_mat.x_axis()[1],
                            t[2],
                        ],
                    ]
                })
            }
        } else if let Some(line) = derive_principal_line_from_mesh(&mesh, z_min) {
            line
        } else {
            let x_ax = world_mat.x_axis();
            vec![t, [t[0] + x_ax[0], t[1] + x_ax[1], t[2]]]
        };
        let label = rail_ent
            .arg(2)
            .and_then(|v| v.as_str())
            .filter(|s| !s.is_empty())
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| format!("RL{}", doc.building.railings.len() + 1));
        if !mesh.is_empty() {
            meshes.insert(rail_uuid, mesh);
        }
        doc.building.railings.push(Railing {
            id: rail_uuid,
            label,
            storey: storey_uuid,
            path,
            height: Val::imported(height_m),
            refs: vec![EntityRefRecord::from_ifc(rail_ent.id, ifc_guid)],
            lock: None,
        });
    }

    // 8. Spaces (`IfcSpace` + `IfcRelSpaceBoundary`)
    let mut space_bound_walls: HashMap<u64, Vec<u64>> = HashMap::new();
    for rel_type in [
        "IFCRELSPACEBOUNDARY",
        "IFCRELSPACEBOUNDARY1STLEVEL",
        "IFCRELSPACEBOUNDARY2NDLEVEL",
    ] {
        for rel in graph.entities_of_type(rel_type) {
            if let (Some(space_id), Some(elem_id)) = (
                rel.arg(4).and_then(|v| v.as_ref()),
                rel.arg(5).and_then(|v| v.as_ref()),
            ) {
                space_bound_walls.entry(space_id).or_default().push(elem_id);
            }
        }
    }

    for sp_ent in graph.entities_of_type("IFCSPACE") {
        architectural_step_ids.insert(sp_ent.id);
        let (space_uuid, ifc_guid) = alloc_entity_uuid(&mut used_uuids, sp_ent);
        let world_mat = element_world_mat(graph, sp_ent, &units, rebase_vec);
        let sp_mesh = extract_product_mesh(graph, sp_ent, &world_mat, &units);
        let bbox = sp_mesh.bbox();
        let z_min = bbox
            .map(|(mn, _)| mn[2])
            .unwrap_or_else(|| world_mat.translation()[2]);
        let storey_uuid = resolve_element_storey(sp_ent.id, z_min);

        let qto_space_h = prop_idx
            .get_quantity(sp_ent.id, "HEIGHT")
            .or_else(|| prop_idx.get_quantity(sp_ent.id, "FINISHCEILINGHEIGHT"))
            .or_else(|| prop_idx.get_quantity(sp_ent.id, "UNOBSTRUCTEDHEIGHT"))
            .filter(|&h| h > 0.5);

        let ext_info = extract_primary_extrusion(graph, sp_ent, &world_mat, &units);
        let (polygon, hole_rings, ceiling_val) = if let Some((prof, _, depth)) = ext_info {
            let (h_src, h_conf) = read_source_height_provenance(&prop_idx, sp_ent.id)
                .unwrap_or((ValueSource::Import, Confidence::High));
            let h = qto_space_h.unwrap_or(depth);
            (
                clean_ring_2d(&prof.outer),
                prof.holes
                    .into_iter()
                    .map(|hr| clean_ring_2d(&hr))
                    .filter(|hr| hr.len() >= 3)
                    .collect::<Vec<_>>(),
                Val::new(h, h_src, h_conf),
            )
        } else if let Some((outer_pts, inner_holes)) =
            extract_horizontal_footprint_with_holes(&sp_mesh)
        {
            let (h_src, h_conf) = read_source_height_provenance(&prop_idx, sp_ent.id)
                .unwrap_or((ValueSource::Import, Confidence::Medium));
            let h = qto_space_h
                .or_else(|| bbox.map(|(mn, mx)| (mx[2] - mn[2]).max(2.5)))
                .unwrap_or(2.7);
            (
                clean_ring_2d(&outer_pts),
                inner_holes
                    .into_iter()
                    .map(|hr| clean_ring_2d(&hr))
                    .filter(|hr| hr.len() >= 3)
                    .collect::<Vec<_>>(),
                Val::new(h, h_src, h_conf),
            )
        } else if let Some((rect, obb_h)) = oriented_footprint_from_mesh(&world_mat, &sp_mesh) {
            let (h_src, h_conf) = read_source_height_provenance(&prop_idx, sp_ent.id)
                .unwrap_or((ValueSource::Import, Confidence::Medium));
            let h = qto_space_h.unwrap_or(obb_h.max(2.5));
            (rect, Vec::new(), Val::new(h, h_src, h_conf))
        } else if let Some((mn, mx)) = bbox {
            let poly = vec![
                [mn[0], mn[1]],
                [mx[0], mn[1]],
                [mx[0], mx[1]],
                [mn[0], mx[1]],
            ];
            let (h_src, h_conf) = read_source_height_provenance(&prop_idx, sp_ent.id)
                .unwrap_or((ValueSource::Import, Confidence::Medium));
            let h = qto_space_h.unwrap_or((mx[2] - mn[2]).max(2.5));
            (poly, Vec::new(), Val::new(h, h_src, h_conf))
        } else {
            (
                Vec::new(),
                Vec::new(),
                Val::defaulted(qto_space_h.unwrap_or(2.7), "Space lacks 3D volume height"),
            )
        };

        let hole_area: f64 = hole_rings.iter().map(|h| signed_area_2d(h).abs()).sum();
        let area_m2 = (signed_area_2d(&polygon).abs() - hole_area).max(0.0);
        let stated_area = prop_idx
            .get_quantity(sp_ent.id, "NETFLOORAREA")
            .or_else(|| prop_idx.get_quantity(sp_ent.id, "GROSSFLOORAREA"))
            .or_else(|| {
                prop_idx
                    .get_prop(sp_ent.id, "Pset_SpaceCommon", "NetPlannedArea")
                    .and_then(|v| v.as_f64())
                    .map(|a| a * units.area_to_m2)
            })
            .map(Val::imported);

        let code_label = sp_ent
            .arg(2)
            .and_then(|v| v.as_str())
            .filter(|s| !s.is_empty())
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| format!("R{}", doc.building.spaces.len() + 1));
        let room_name = sp_ent
            .arg(7)
            .and_then(|v| v.as_str())
            .filter(|s| !s.is_empty())
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| code_label.clone());

        let category = prop_idx
            .get_prop(sp_ent.id, "Pset_SpaceCommon", "Category")
            .and_then(|v| v.as_str())
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| infer_room_use(&room_name));

        // Resolve `IfcRelSpaceBoundary` wall links + left/right side
        let centroid = polygon_centroid(&polygon);
        let mut seen_walls = HashSet::new();
        let mut boundary = Vec::new();
        if let Some(elem_ids) = space_bound_walls.get(&sp_ent.id) {
            for &eid in elem_ids {
                if let Some(&w_uuid) = wall_step_to_uuid.get(&eid) {
                    if !seen_walls.insert(w_uuid) {
                        continue;
                    }
                    if let Some(w) = doc.building.walls.iter().find(|w| w.id == w_uuid) {
                        let side = determine_wall_side(&w.axis, centroid);
                        boundary.push(SpaceWallBoundary { wall: w_uuid, side });
                    }
                }
            }
        }

        // If protected room ("ממ״ד" / "ממד" / "MAMAD"), mark bounding walls whose role is unknown as ProtectedRoom!
        if is_protected_room_name(&room_name) {
            for b in &boundary {
                if let Some(w) = doc.building.walls.iter_mut().find(|w| w.id == b.wall) {
                    if w.role.value == WallRole::Unknown {
                        w.role = Val::new(
                            WallRole::ProtectedRoom,
                            ValueSource::Import,
                            Confidence::High,
                        )
                        .with_reason(format!("Bounds protected room '{room_name}'"));
                        w.lock = Some(Lock {
                            why: LockReason::ProtectedRoom,
                            source: ValueSource::Import,
                            unlocked: None,
                        });
                    }
                }
            }
        }

        doc.building.spaces.push(Space {
            id: space_uuid,
            label: code_label,
            storey: storey_uuid,
            name: room_name,
            boundary,
            polygon,
            area_m2,
            space_use: Val::imported(category),
            ceiling: ceiling_val,
            stated_area,
            refs: vec![EntityRefRecord::from_ifc(sp_ent.id, ifc_guid)],
            lock: None,
        });
    }

    // 9. Fixtures: furnishing, sanitary terminals, transport (elevators), columns & beams
    for fix_ent in graph.entities.values().filter(|e| {
        matches!(
            e.entity_type.as_str(),
            "IFCFURNISHINGELEMENT"
                | "IFCFURNITURE"
                | "IFCSANITARYTERMINAL"
                | "IFCSYSTEMFURNITUREELEMENT"
                | "IFCDISCRETEACCESSORY"
                | "IFCTRANSPORTELEMENT"
                | "IFCCOLUMN"
                | "IFCCOLUMNSTANDARDCASE"
                | "IFCBEAM"
                | "IFCBEAMSTANDARDCASE"
        )
    }) {
        architectural_step_ids.insert(fix_ent.id);
        let (fix_uuid, ifc_guid) = alloc_entity_uuid(&mut used_uuids, fix_ent);
        let world_mat = element_world_mat(graph, fix_ent, &units, rebase_vec);
        let mesh = extract_product_mesh(graph, fix_ent, &world_mat, &units);
        let bbox = mesh.bbox();
        let t = world_mat.translation();
        let z_min = bbox.map(|(mn, _)| mn[2]).unwrap_or(t[2]);
        let storey_uuid = resolve_element_storey(fix_ent.id, z_min);
        let storey_elev = storey_elev_by_uuid
            .get(&storey_uuid)
            .copied()
            .unwrap_or(0.0);
        let raw_sill = z_min - storey_elev;
        let sill_m = if raw_sill.abs() < 1e-6 { 0.0 } else { raw_sill };

        let (center, width, depth, height, rotation_rad) =
            compute_oriented_fixture_box(&world_mat, &mesh);

        let type_ent = prop_idx.get_type_entity(graph, fix_ent.id);
        let kind = classify_fixture_kind(fix_ent, type_ent, width, depth, height);

        let label = fix_ent
            .arg(2)
            .and_then(|v| v.as_str())
            .filter(|s| !s.is_empty())
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| format!("{kind}_{}", fix_ent.id));

        if !mesh.is_empty() {
            meshes.insert(fix_uuid, mesh);
        }

        let lock = if matches!(
            fix_ent.entity_type.as_str(),
            "IFCCOLUMN" | "IFCCOLUMNSTANDARDCASE" | "IFCBEAM" | "IFCBEAMSTANDARDCASE"
        ) {
            Some(Lock {
                why: LockReason::LoadBearing,
                source: ValueSource::Import,
                unlocked: None,
            })
        } else if kind == "elevator" {
            Some(Lock {
                why: LockReason::Shaft,
                source: ValueSource::Import,
                unlocked: None,
            })
        } else {
            None
        };

        doc.building.fixtures.push(Fixture {
            id: fix_uuid,
            label,
            storey: storey_uuid,
            kind,
            center,
            width,
            depth,
            height,
            rotation_rad,
            sill_m,
            refs: vec![EntityRefRecord::from_ifc(fix_ent.id, ifc_guid)],
            lock,
        });
    }

    // 10. `IfcBuildingElementProxy` -> `CanonicalDocument.shapes` (`FreeShape`) so exported generic shapes
    // (common in 3D surface-modeller IFC exports) are visible in 3D and round-trip cleanly!
    for proxy_ent in graph.entities_of_type("IFCBUILDINGELEMENTPROXY") {
        architectural_step_ids.insert(proxy_ent.id);
        let (shape_uuid, ifc_guid) = alloc_entity_uuid(&mut used_uuids, proxy_ent);
        let world_mat = element_world_mat(graph, proxy_ent, &units, rebase_vec);
        let mesh = extract_product_mesh(graph, proxy_ent, &world_mat, &units);
        let z_min = mesh
            .bbox()
            .map(|(mn, _)| mn[2])
            .unwrap_or_else(|| world_mat.translation()[2]);
        let storey_uuid = resolve_element_storey(proxy_ent.id, z_min);
        let label = proxy_ent
            .arg(2)
            .and_then(|v| v.as_str())
            .filter(|s| !s.is_empty())
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| format!("Proxy_{}", proxy_ent.id));
        let faces = mesh_to_faceset(&mesh);
        if !mesh.is_empty() {
            meshes.insert(shape_uuid, mesh);
        }
        doc.shapes.push(FreeShape {
            id: shape_uuid,
            label,
            storey: Some(storey_uuid),
            ifc_class: "IFCBUILDINGELEMENTPROXY".to_string(),
            faces,
            refs: vec![EntityRefRecord::from_ifc(proxy_ent.id, ifc_guid)],
            lock: Some(Lock {
                why: LockReason::Foreign,
                source: ValueSource::Import,
                unlocked: None,
            }),
        });
    }

    // 10. Pass-Through Preservation (`PassThroughStore`) & `FileReport` Accounting
    // Identify all non-architectural root entities (MEP, structural reinforcement, custom property sets,
    // owner history, columns/beams/furnishing, etc.) and compute their transitive dependency closure
    // across non-architectural STEP nodes!
    let mut passthrough_roots: BTreeSet<u64> = BTreeSet::new();
    for ent in graph.entities.values() {
        if architectural_step_ids.contains(&ent.id) {
            continue;
        }
        let is_non_arch_root = is_ifc_root_entity(&ent.entity_type)
            || matches!(
                ent.entity_type.as_str(),
                "IFCOWNERHISTORY"
                    | "IFCPERSONANDORGANIZATION"
                    | "IFCPERSON"
                    | "IFCORGANIZATION"
                    | "IFCAPPLICATION"
                    | "IFCPRESENTATIONLAYERASSIGNMENT"
            );
        if is_non_arch_root {
            passthrough_roots.insert(ent.id);
        }
    }

    // Compute transitive closure of all support nodes referenced by `passthrough_roots`
    // (excluding `architectural_step_ids` which are regenerated from `Building` on write).
    let mut passthrough_all: BTreeSet<u64> = BTreeSet::new();
    let mut stack: Vec<u64> = passthrough_roots.iter().copied().collect();
    while let Some(id) = stack.pop() {
        if architectural_step_ids.contains(&id) || !passthrough_all.insert(id) {
            continue;
        }
        if let Some(ent) = graph.get(id) {
            let mut refs = Vec::new();
            for arg in &ent.args {
                arg.collect_refs(&mut refs);
            }
            for r in refs {
                if !architectural_step_ids.contains(&r) && !passthrough_all.contains(&r) {
                    stack.push(r);
                }
            }
        }
    }

    let mut passthrough_entities = Vec::with_capacity(passthrough_all.len());
    for id in &passthrough_all {
        if let Some(ent) = graph.get(*id) {
            passthrough_entities.push(PassThroughEntity {
                step_id: ent.id,
                entity_type: ent.entity_type.clone(),
                global_id: ent.global_id().map(ToOwned::to_owned),
                args: ent.args.clone(),
                raw_step: ent.raw_step.clone(),
            });
        }
    }

    for &root_id in &passthrough_roots {
        if let Some(ent) = graph.get(root_id) {
            report.items.push(ReportItem {
                status: ReportStatus::KeptOpaque,
                handle: format!("#{}", ent.id),
                entity_type: ent.entity_type.clone(),
                sheet: None,
                message_he: "יישות IFC לא־אדריכלית נשמרה בשלמותה להעברה (pass-through)".to_string(),
                message_en: "Non-architectural IFC entity preserved intact for pass-through"
                    .to_string(),
            });
        }
    }

    report.counts.kept_opaque = passthrough_all.len();
    report.counts.understood = graph.entities.len().saturating_sub(passthrough_all.len());
    report.counts.approximated = report
        .items
        .iter()
        .filter(|i| i.status == ReportStatus::Approximated)
        .count();
    report.counts.lost = report
        .items
        .iter()
        .filter(|i| i.status == ReportStatus::Lost)
        .count();

    let pt_store = PassThroughStore {
        original_schema: raw_schema,
        file_name: graph.header.file_name.clone(),
        author: graph.header.author.clone(),
        organization: graph.header.organization.clone(),
        originating_system: graph.header.originating_system.clone(),
        extra_header: graph.header.extra_entries.clone(),
        entities: passthrough_entities,
    };
    doc.set_passthrough(&pt_store);

    // Final guarantee: remap any merged/orphaned `storey_id` across every entity collection
    normalize_storey_references(&mut doc, &storey_remap);

    MappedIfc {
        document: doc,
        report,
        meshes,
    }
}

// ============================================================================
// Helper Functions
// ============================================================================

fn element_world_mat(
    graph: &StepGraph,
    product: &StepEntity,
    units: &UnitContext,
    rebase: [f64; 3],
) -> Mat4 {
    let placement_id = product.arg(5).and_then(|v| v.as_ref());
    let mut mat = resolve_local_placement(graph, placement_id, units);
    if rebase != [0.0, 0.0, 0.0] {
        mat.m[0][3] -= rebase[0];
        mat.m[1][3] -= rebase[1];
        mat.m[2][3] -= rebase[2];
    }
    mat
}

fn read_source_height_provenance(
    prop_idx: &PropertyIndex,
    elem_id: u64,
) -> Option<(ValueSource, Confidence)> {
    let src = prop_idx
        .get_prop(elem_id, "Pset_SourceProvenance", "HeightSource")
        .and_then(|v| v.as_str())
        .map(ValueSource::from_label)?;
    let conf = prop_idx
        .get_prop(elem_id, "Pset_SourceProvenance", "Confidence")
        .and_then(|v| v.as_str())
        .map(Confidence::from_label)
        .unwrap_or(Confidence::High);
    Some((src, conf))
}

fn make_bilingual_storey_name(raw_name: &str, long_name: &str, idx: usize) -> BilingualText {
    let primary = if !long_name.is_empty() {
        long_name
    } else if !raw_name.is_empty() {
        raw_name
    } else {
        ""
    };
    let has_hebrew = |s: &str| s.chars().any(|c| ('\u{0590}'..='\u{05FF}').contains(&c));
    if has_hebrew(primary) {
        let en = if !raw_name.is_empty() && !has_hebrew(raw_name) {
            raw_name.to_string()
        } else if primary.contains("מרתף") {
            "Basement".to_string()
        } else if primary.contains("קרקע") {
            "Ground Floor".to_string()
        } else if primary.contains("כניסה") {
            "Entrance Floor".to_string()
        } else if primary.contains("גלריה") {
            "Gallery".to_string()
        } else if primary.contains("עליית גג") {
            "Attic".to_string()
        } else if primary.contains("גג") {
            "Roof".to_string()
        } else {
            format!("Level {idx}")
        };
        BilingualText {
            he: primary.to_string(),
            en,
        }
    } else if !primary.is_empty() {
        let low = primary.to_ascii_lowercase();
        let he = if has_hebrew(raw_name) {
            raw_name.to_string()
        } else if low.contains("basement") || low == "b1" || low == "-1" {
            "קומת מרתף".to_string()
        } else if low.contains("ground") || idx == 0 {
            format!("קומת קרקע ({primary})")
        } else if low.contains("roof") {
            "גג".to_string()
        } else {
            format!("קומה {idx} ({primary})")
        };
        BilingualText {
            he,
            en: primary.to_string(),
        }
    } else {
        BilingualText {
            he: format!("קומה {idx}"),
            en: format!("Storey {idx}"),
        }
    }
}

fn classify_wall_role(
    wall_ent: &StepEntity,
    prop_idx: &PropertyIndex,
) -> (Val<WallRole>, Option<Lock>) {
    // 1. Check `Pset_SourceProvenance.WallRole` first (preserves exact role on round-trip)
    if let Some(role_str) = prop_idx
        .get_prop(wall_ent.id, "Pset_SourceProvenance", "WallRole")
        .and_then(|v| v.as_str())
    {
        let role = WallRole::from_label(role_str);
        let conf = prop_idx
            .get_prop(wall_ent.id, "Pset_SourceProvenance", "WallRoleConfidence")
            .and_then(|v| v.as_str())
            .map(Confidence::from_label)
            .unwrap_or(Confidence::High);
        let lock = lock_for_wall_role(role, ValueSource::Import);
        return (
            Val::new(role, ValueSource::Import, conf)
                .with_reason(format!("Pset_SourceProvenance.WallRole = '{role_str}'")),
            lock,
        );
    }

    if wall_ent.entity_type == "IFCCURTAINWALL" {
        return (
            Val::new(WallRole::Curtain, ValueSource::Import, Confidence::High)
                .with_reason("Entity type is IfcCurtainWall"),
            None,
        );
    }

    // 1b. Israeli shelter / blast wall name heuristic (when Pset_WallCommon lacks LoadBearing)
    let wall_label = format!(
        "{} {} {}",
        wall_ent.arg(2).and_then(|v| v.as_str()).unwrap_or(""),
        wall_ent.arg(3).and_then(|v| v.as_str()).unwrap_or(""),
        wall_ent.arg(4).and_then(|v| v.as_str()).unwrap_or("")
    );
    if is_protected_room_name(&wall_label) || wall_label.contains("קיר הדף") {
        return (
            Val::new(
                WallRole::ProtectedRoom,
                ValueSource::Import,
                Confidence::High,
            )
            .with_reason(format!("Shelter wall label '{wall_label}'")),
            Some(Lock {
                why: LockReason::ProtectedRoom,
                source: ValueSource::Import,
                unlocked: None,
            }),
        );
    }

    // 2. High-confidence BIM evidence: `Pset_WallCommon.LoadBearing`
    if let Some(lb) = prop_idx
        .get_prop(wall_ent.id, "Pset_WallCommon", "LoadBearing")
        .and_then(|v| v.as_bool())
    {
        if lb {
            return (
                Val::new(WallRole::LoadBearing, ValueSource::Import, Confidence::High)
                    .with_reason("Pset_WallCommon.LoadBearing = .T."),
                Some(Lock {
                    why: LockReason::LoadBearing,
                    source: ValueSource::Import,
                    unlocked: None,
                }),
            );
        } else {
            return (
                Val::new(WallRole::Partition, ValueSource::Import, Confidence::High)
                    .with_reason("Pset_WallCommon.LoadBearing = .F."),
                None,
            );
        }
    }

    // 3. IFC4 `IfcWall.PredefinedType`
    if let Some(predef) = wall_ent.arg(8).and_then(|v| v.as_enum()) {
        match predef {
            "SHEAR" => {
                return (
                    Val::new(WallRole::LoadBearing, ValueSource::Import, Confidence::High)
                        .with_reason("IfcWall.PredefinedType = .SHEAR."),
                    Some(Lock {
                        why: LockReason::LoadBearing,
                        source: ValueSource::Import,
                        unlocked: None,
                    }),
                );
            }
            "PARTITIONING" | "MOVABLE" => {
                return (
                    Val::new(WallRole::Partition, ValueSource::Import, Confidence::Medium)
                        .with_reason(format!("IfcWall.PredefinedType = .{predef}.")),
                    None,
                );
            }
            "PLUMBINGWALL" => {
                return (
                    Val::new(
                        WallRole::ShaftOrCore,
                        ValueSource::Import,
                        Confidence::Medium,
                    )
                    .with_reason("IfcWall.PredefinedType = .PLUMBINGWALL."),
                    Some(Lock {
                        why: LockReason::Shaft,
                        source: ValueSource::Import,
                        unlocked: None,
                    }),
                );
            }
            _ => {}
        }
    }

    (
        Val::new(WallRole::Unknown, ValueSource::Import, Confidence::Low)
            .with_reason("No LoadBearing property in Pset_WallCommon"),
        None,
    )
}

fn lock_for_wall_role(role: WallRole, source: ValueSource) -> Option<Lock> {
    match role {
        WallRole::LoadBearing => Some(Lock {
            why: LockReason::LoadBearing,
            source,
            unlocked: None,
        }),
        WallRole::ProtectedRoom => Some(Lock {
            why: LockReason::ProtectedRoom,
            source,
            unlocked: None,
        }),
        WallRole::ShaftOrCore => Some(Lock {
            why: LockReason::Shaft,
            source,
            unlocked: None,
        }),
        WallRole::Partition | WallRole::Curtain | WallRole::Unknown => None,
    }
}

/// Compute a 2D oriented rectangular footprint and Z thickness in the element's
/// local placement frame (`world_mat` XY axes) before falling back to world-AABB.
fn oriented_footprint_from_mesh(world_mat: &Mat4, mesh: &Mesh3D) -> Option<(Vec<[f64; 2]>, f64)> {
    if mesh.positions.is_empty() {
        return None;
    }
    let inv = world_mat.inverse();
    let mut mn = [f64::INFINITY; 3];
    let mut mx = [f64::NEG_INFINITY; 3];
    for &p in &mesh.positions {
        let lp = inv.transform_point(p);
        for k in 0..3 {
            mn[k] = mn[k].min(lp[k]);
            mx[k] = mx[k].max(lp[k]);
        }
    }
    if !(mx[0] - mn[0] > 1e-4 && mx[1] - mn[1] > 1e-4) {
        return None;
    }
    let corners_local = [
        [mn[0], mn[1], mn[2]],
        [mx[0], mn[1], mn[2]],
        [mx[0], mx[1], mn[2]],
        [mn[0], mx[1], mn[2]],
    ];
    let rect: Vec<[f64; 2]> = corners_local
        .iter()
        .map(|&c| {
            let wp = world_mat.transform_point(c);
            [wp[0], wp[1]]
        })
        .collect();
    Some((rect, (mx[2] - mn[2]).max(0.05)))
}

#[allow(clippy::too_many_arguments)]
fn derive_wall_axis_and_thickness(
    axis_opt: Option<&SampledCurve2D>,
    profile_opt: Option<&Profile2D>,
    raw_mesh: &Mesh3D,
    bbox: Option<([f64; 3], [f64; 3])>,
    world_mat: &Mat4,
    prop_idx: &PropertyIndex,
    wall_id: u64,
    is_curtain_wall: bool,
) -> (Vec<Curve2>, Val<f64>) {
    let mat_info = prop_idx.get_material_layer_info(wall_id);
    let qto_width = prop_idx
        .get_quantity(wall_id, "WIDTH")
        .filter(|&w| w > 0.01);

    let prof_axis_and_thick = profile_opt.and_then(derive_principal_axis_from_profile);
    let face_axis_and_thick =
        if axis_opt.is_none() && prof_axis_and_thick.is_none() && !is_curtain_wall {
            derive_wall_axis_from_vertical_faces(raw_mesh)
        } else {
            None
        };

    // Thickness precedence:
    // 1. `IfcMaterialLayerSetUsage` / `IfcMaterialLayerSet` total layer thickness
    // 2. `Qto_WallBaseQuantities.Width`
    // 3. Analytical profile perpendicular span
    // 4. Vertical planar face pair distance (B-Rep / face set)
    let explicit_thick = mat_info
        .map(|m| (m.total_thickness_m, "IfcMaterialLayerSet total thickness"))
        .or_else(|| qto_width.map(|w| (w, "Qto_WallBaseQuantities.Width")));

    if let Some(ax) = axis_opt {
        if !ax.curves.is_empty() {
            let (thick, reason) = explicit_thick
                .or_else(|| {
                    prof_axis_and_thick
                        .as_ref()
                        .map(|(_, th)| (*th, "Derived from extrusion profile"))
                })
                .or_else(|| {
                    derive_wall_axis_from_vertical_faces(raw_mesh)
                        .map(|(_, th)| (th, "Derived from vertical planar face pair"))
                })
                .unwrap_or((0.20, "Default thickness (no wall width metadata)"));

            let mut curves = ax.curves.clone();
            // If `IfcMaterialLayerSetUsage` defines an AXIS2 offset from the reference line,
            // shift the axis to the layer-set centerline only if it stays inside the wall mesh bbox.
            if let Some(shift) = mat_info.and_then(|m| m.center_offset_m) {
                if shift.abs() > 1e-4 && shift.abs() <= thick + 0.05 {
                    let shifted = shift_curves_normal(&curves, shift);
                    if curves_within_bbox(&shifted, bbox) {
                        curves = shifted;
                    }
                }
            }

            let val = if mat_info.is_none()
                && qto_width.is_none()
                && prof_axis_and_thick.is_none()
                && raw_mesh.is_empty()
            {
                Val::defaulted(thick, reason)
            } else {
                Val::imported(thick).with_reason(reason)
            };
            return (curves, val);
        }
    }

    if let Some((curves, prof_thick)) = prof_axis_and_thick {
        let (t, reason) =
            explicit_thick.unwrap_or((prof_thick, "Derived from analytical extrusion profile"));
        return (curves, Val::imported(t).with_reason(reason));
    }

    if let Some((curves, face_thick)) = face_axis_and_thick {
        let (t, reason) =
            explicit_thick.unwrap_or((face_thick, "Derived from vertical planar face pair"));
        return (curves, Val::imported(t).with_reason(reason));
    }

    // Prefer oriented bounding box in local placement frame over world AABB.
    if !raw_mesh.positions.is_empty() {
        let inv = world_mat.inverse();
        let mut lmn = [f64::INFINITY; 3];
        let mut lmx = [f64::NEG_INFINITY; 3];
        for &p in &raw_mesh.positions {
            let lp = inv.transform_point(p);
            for k in 0..3 {
                lmn[k] = lmn[k].min(lp[k]);
                lmx[k] = lmx[k].max(lp[k]);
            }
        }
        let lx = lmx[0] - lmn[0];
        let ly = lmx[1] - lmn[1];
        if lx > 1e-4 && ly > 1e-4 {
            let (s_local, e_local, obb_thick) = if lx >= ly {
                let mid_y = 0.5 * (lmn[1] + lmx[1]);
                (
                    [lmn[0], mid_y, lmn[2]],
                    [lmx[0], mid_y, lmn[2]],
                    ly.max(0.10),
                )
            } else {
                let mid_x = 0.5 * (lmn[0] + lmx[0]);
                (
                    [mid_x, lmn[1], lmn[2]],
                    [mid_x, lmx[1], lmn[2]],
                    lx.max(0.10),
                )
            };
            let sw = world_mat.transform_point(s_local);
            let ew = world_mat.transform_point(e_local);
            let (t, reason) = explicit_thick.unwrap_or((
                obb_thick,
                "Derived from local placement oriented bounding box",
            ));
            return (
                vec![Curve2::Line {
                    start: [sw[0], sw[1]],
                    end: [ew[0], ew[1]],
                }],
                Val::imported(t).with_reason(reason),
            );
        }
    }

    if let Some((mn, mx)) = bbox {
        let dx = mx[0] - mn[0];
        let dy = mx[1] - mn[1];
        if dx >= dy {
            let mid_y = 0.5 * (mn[1] + mx[1]);
            let (t, reason) = explicit_thick.unwrap_or((dy.max(0.10), "Derived from bounding box"));
            return (
                vec![Curve2::Line {
                    start: [mn[0], mid_y],
                    end: [mx[0], mid_y],
                }],
                Val::imported(t).with_reason(reason),
            );
        } else {
            let mid_x = 0.5 * (mn[0] + mx[0]);
            let (t, reason) = explicit_thick.unwrap_or((dx.max(0.10), "Derived from bounding box"));
            return (
                vec![Curve2::Line {
                    start: [mid_x, mn[1]],
                    end: [mid_x, mx[1]],
                }],
                Val::imported(t).with_reason(reason),
            );
        }
    }

    let (t, val) = match explicit_thick {
        Some((th, reason)) => (th, Val::imported(th).with_reason(reason)),
        None => (0.20, Val::defaulted(0.20, "Wall lacks footprint geometry")),
    };
    let _ = t;
    (
        vec![Curve2::Line {
            start: [0.0, 0.0],
            end: [1.0, 0.0],
        }],
        val,
    )
}

fn shift_curves_normal(curves: &[Curve2], shift: f64) -> Vec<Curve2> {
    curves
        .iter()
        .map(|c| match c {
            Curve2::Line { start, end } => {
                let dx = end[0] - start[0];
                let dy = end[1] - start[1];
                let len = dx.hypot(dy).max(1e-9);
                let nx = -dy / len;
                let ny = dx / len;
                Curve2::Line {
                    start: [start[0] + nx * shift, start[1] + ny * shift],
                    end: [end[0] + nx * shift, end[1] + ny * shift],
                }
            }
            Curve2::Arc {
                center,
                radius,
                start_angle_rad,
                end_angle_rad,
                ccw,
            } => Curve2::Arc {
                center: *center,
                radius: (radius + shift).max(0.01),
                start_angle_rad: *start_angle_rad,
                end_angle_rad: *end_angle_rad,
                ccw: *ccw,
            },
        })
        .collect()
}

fn curves_within_bbox(curves: &[Curve2], bbox: Option<([f64; 3], [f64; 3])>) -> bool {
    let Some((mn, mx)) = bbox else {
        return true;
    };
    let pad = 0.05;
    curves.iter().all(|c| {
        let s = c.start_point();
        let e = c.end_point();
        s[0] >= mn[0] - pad
            && s[0] <= mx[0] + pad
            && s[1] >= mn[1] - pad
            && s[1] <= mx[1] + pad
            && e[0] >= mn[0] - pad
            && e[0] <= mx[0] + pad
            && e[1] >= mn[1] - pad
            && e[1] <= mx[1] + pad
    })
}

fn resolve_material_layer_info(
    graph: &StepGraph,
    mat_id: u64,
    units: &UnitContext,
) -> Option<MaterialLayerInfo> {
    let ent = graph.get(mat_id)?;
    match ent.entity_type.as_str() {
        "IFCMATERIALLAYERSETUSAGE" => {
            // Args: ForLayerSet(0), LayerSetDirection(1), DirectionSense(2), OffsetFromReferenceLine(3)
            let ls_id = ent.arg(0)?.as_ref()?;
            let total = sum_material_layer_set_thickness(graph, ls_id, units)?;
            let layer_dir = ent.arg(1).and_then(|v| v.as_enum()).unwrap_or("");
            let sense = ent.arg(2).and_then(|v| v.as_enum()).unwrap_or("POSITIVE");
            let offset_ref = ent
                .arg(3)
                .and_then(|v| v.as_f64())
                .map(|o| o * units.length_to_m);
            let center_offset_m = if layer_dir == "AXIS2" {
                offset_ref.map(|off| {
                    if sense == "NEGATIVE" {
                        off - 0.5 * total
                    } else {
                        off + 0.5 * total
                    }
                })
            } else {
                None
            };
            Some(MaterialLayerInfo {
                total_thickness_m: total,
                center_offset_m,
            })
        }
        "IFCMATERIALLAYERSET" => {
            let total = sum_material_layer_set_thickness(graph, mat_id, units)?;
            Some(MaterialLayerInfo {
                total_thickness_m: total,
                center_offset_m: None,
            })
        }
        _ => None,
    }
}

fn sum_material_layer_set_thickness(
    graph: &StepGraph,
    ls_id: u64,
    units: &UnitContext,
) -> Option<f64> {
    let ent = graph.get(ls_id)?;
    if ent.entity_type != "IFCMATERIALLAYERSET" {
        return None;
    }
    let layer_ids = ent.arg(0)?.as_ref_list()?;
    let mut sum = 0.0_f64;
    for lid in layer_ids {
        if let Some(layer) = graph.get(lid) {
            if let Some(th) = layer.arg(1).and_then(|v| v.as_f64()) {
                if th > 0.0 {
                    sum += th * units.length_to_m;
                }
            }
        }
    }
    if sum > 0.01 {
        Some(sum)
    } else {
        None
    }
}

fn has_boolean_clipping(graph: &StepGraph, product: &StepEntity) -> bool {
    let Some(rep_shape_id) = product.arg(6).and_then(|v| v.as_ref()) else {
        return false;
    };
    let Some(rep_shape) = graph.get(rep_shape_id) else {
        return false;
    };
    let Some(rep_ids) = rep_shape.arg(2).and_then(|v| v.as_ref_list()) else {
        return false;
    };
    for rid in rep_ids {
        if let Some(rep) = graph.get(rid) {
            if let Some(items) = rep.arg(3).and_then(|v| v.as_ref_list()) {
                for iid in items {
                    if let Some(item) = graph.get(iid) {
                        if matches!(
                            item.entity_type.as_str(),
                            "IFCBOOLEANCLIPPINGRESULT" | "IFCBOOLEANRESULT"
                        ) {
                            return true;
                        }
                    }
                }
            }
        }
    }
    false
}

struct WallEndpoint {
    id: Uuid,
    storey: Uuid,
    start: [f64; 2],
    end: [f64; 2],
    thickness: f64,
}

fn compute_wall_joins(walls: &mut [Wall], tol: f64) {
    let endpoints: Vec<WallEndpoint> = walls
        .iter()
        .filter_map(|w| {
            let start = w.axis.first()?.start_point();
            let end = w.axis.last()?.end_point();
            Some(WallEndpoint {
                id: w.id,
                storey: w.storey,
                start,
                end,
                thickness: w.thickness.value,
            })
        })
        .collect();

    for (i, wall_i) in walls.iter_mut().enumerate() {
        let Some(wi) = endpoints.get(i) else {
            continue;
        };
        let len_i = (wi.end[0] - wi.start[0]).hypot(wi.end[1] - wi.start[1]);
        let dir_i = if len_i > 1e-6 {
            Some([
                (wi.end[0] - wi.start[0]) / len_i,
                (wi.end[1] - wi.start[1]) / len_i,
            ])
        } else {
            None
        };
        let mut joins = Vec::new();

        for wj in &endpoints {
            if wi.id == wj.id || wi.storey != wj.storey {
                continue;
            }
            let len_j = (wj.end[0] - wj.start[0]).hypot(wj.end[1] - wj.start[1]);
            let parallel = match (dir_i, len_j > 1e-6) {
                (Some(ui), true) => {
                    let uj = [
                        (wj.end[0] - wj.start[0]) / len_j,
                        (wj.end[1] - wj.start[1]) / len_j,
                    ];
                    (ui[0] * uj[0] + ui[1] * uj[1]).abs() > 0.985
                }
                _ => false,
            };
            // Non-parallel butt/corner joins reach across both half-thicknesses;
            // parallel walls only join when their endpoints actually meet within tol.
            let reach = if parallel {
                tol
            } else {
                0.5 * (wi.thickness + wj.thickness) + tol
            };
            for (end_tag, pt) in [(JoinEnd::Start, wi.start), (JoinEnd::End, wi.end)] {
                let d_start = (pt[0] - wj.start[0]).hypot(pt[1] - wj.start[1]);
                let d_end = (pt[0] - wj.end[0]).hypot(pt[1] - wj.end[1]);
                if d_start <= reach || d_end <= reach {
                    joins.push(WallJoin {
                        at: end_tag,
                        wall: wj.id,
                        kind: JoinKind::L,
                    });
                } else if !parallel && point_to_segment_dist(pt, wj.start, wj.end) <= reach {
                    joins.push(WallJoin {
                        at: end_tag,
                        wall: wj.id,
                        kind: JoinKind::T,
                    });
                }
            }
        }
        wall_i.joins = joins;
    }
}

fn point_to_segment_dist(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let vx = b[0] - a[0];
    let vy = b[1] - a[1];
    let len2 = vx * vx + vy * vy;
    if len2 < 1e-12 {
        return (p[0] - a[0]).hypot(p[1] - a[1]);
    }
    let t = (((p[0] - a[0]) * vx + (p[1] - a[1]) * vy) / len2).clamp(0.0, 1.0);
    let proj = [a[0] + t * vx, a[1] + t * vy];
    (p[0] - proj[0]).hypot(p[1] - proj[1])
}

fn extract_explicit_door_clear_width(
    prop_idx: &PropertyIndex,
    door_id: u64,
    units: &UnitContext,
) -> Option<Val<f64>> {
    if let Some(cw_val) = prop_idx.get_prop(door_id, "Pset_DoorCommon", "ClearWidth") {
        if let Some(raw) = cw_val.as_f64() {
            let m = raw * units.length_to_m;
            if m > 0.01 {
                return Some(
                    Val::new(m, ValueSource::Import, Confidence::High)
                        .with_reason("Pset_DoorCommon.ClearWidth"),
                );
            }
        }
    }
    if let Some(q_cw) = prop_idx.get_quantity(door_id, "CLEARWIDTH") {
        if q_cw > 0.01 {
            return Some(
                Val::new(q_cw, ValueSource::Import, Confidence::High)
                    .with_reason("IfcElementQuantity.ClearWidth"),
            );
        }
    }
    None
}

fn extract_door_swing(
    graph: &StepGraph,
    door_ent: &StepEntity,
    prop_idx: &PropertyIndex,
) -> Option<Swing> {
    // IFC4/4.3 `IfcDoor.OperationType` is `arg(11)`
    let mut op_str = door_ent
        .arg(11)
        .and_then(|v| v.as_enum())
        .map(ToOwned::to_owned);

    // Check `IfcRelDefinesByType` -> `IfcDoorStyle` (`arg(6)`) or `IfcDoorType` (`arg(10)`)
    if op_str.is_none() || op_str.as_deref() == Some("NOTDEFINED") {
        for rel in graph.entities_of_type("IFCRELDEFINESBYTYPE") {
            let Some(related) = rel.arg(4).and_then(|v| v.as_ref_list()) else {
                continue;
            };
            if !related.contains(&door_ent.id) {
                continue;
            }
            if let Some(tid) = rel.arg(5).and_then(|v| v.as_ref()) {
                if let Some(tent) = graph.get(tid) {
                    let type_op = match tent.entity_type.as_str() {
                        "IFCDOORSTYLE" => tent.arg(6).and_then(|v| v.as_enum()),
                        "IFCDOORTYPE" => tent.arg(10).and_then(|v| v.as_enum()),
                        _ => None,
                    };
                    if let Some(s) = type_op {
                        op_str = Some(s.to_owned());
                        break;
                    }
                }
            }
        }
    }

    if op_str.is_none() {
        op_str = prop_idx
            .get_any_prop(door_ent.id, "OperationType")
            .and_then(|v| v.as_str().or_else(|| v.as_enum()))
            .map(|s| s.to_ascii_uppercase());
    }

    match op_str.as_deref()? {
        "SINGLE_SWING_LEFT" => Some(Swing::SingleLeft),
        "SINGLE_SWING_RIGHT" => Some(Swing::SingleRight),
        "DOUBLE_DOOR_SINGLE_SWING"
        | "DOUBLE_DOOR_DOUBLE_SWING"
        | "DOUBLE_SWING_LEFT"
        | "DOUBLE_SWING_RIGHT" => Some(Swing::DoubleDoor),
        "SLIDING_TO_LEFT" => Some(Swing::SlidingLeft),
        "SLIDING_TO_RIGHT" | "DOUBLE_DOOR_SLIDING" => Some(Swing::SlidingRight),
        "FOLDING_TO_LEFT" | "FOLDING_TO_RIGHT" | "DOUBLE_DOOR_FOLDING" => Some(Swing::Folding),
        "REVOLVING" => Some(Swing::Revolving),
        "FIXED_PANEL" => Some(Swing::Fixed),
        _ => None,
    }
}

/// Read opening `(width_m, height_m)` from instance attributes, type/instance property sets
/// (`Pset_DoorCommon`/`Pset_WindowCommon`), and `IfcElementQuantity` BEFORE geometry fallback.
fn read_opening_dimensions(
    filler_ent: Option<&StepEntity>,
    open_ent: &StepEntity,
    prop_idx: &PropertyIndex,
    units: &UnitContext,
) -> (Option<f64>, Option<f64>) {
    let mut width: Option<f64> = None;
    let mut height: Option<f64> = None;

    if let Some(f) = filler_ent {
        // 1. Instance attributes (`OverallHeight` = arg(8), `OverallWidth` = arg(9))
        height = f
            .arg(8)
            .and_then(|v| v.as_f64())
            .map(|h| h * units.length_to_m)
            .filter(|&h| h > 0.01);
        width = f
            .arg(9)
            .and_then(|v| v.as_f64())
            .map(|w| w * units.length_to_m)
            .filter(|&w| w > 0.01);

        // 2. Type/instance property sets (`Pset_DoorCommon` / `Pset_WindowCommon` — includes `IfcRelDefinesByType`)
        for pset in ["Pset_DoorCommon", "Pset_WindowCommon"] {
            if width.is_none() {
                width = prop_idx
                    .get_prop(f.id, pset, "OverallWidth")
                    .or_else(|| prop_idx.get_prop(f.id, pset, "Width"))
                    .and_then(|v| v.as_f64())
                    .map(|w| w * units.length_to_m)
                    .filter(|&w| w > 0.01);
            }
            if height.is_none() {
                height = prop_idx
                    .get_prop(f.id, pset, "OverallHeight")
                    .or_else(|| prop_idx.get_prop(f.id, pset, "Height"))
                    .and_then(|v| v.as_f64())
                    .map(|h| h * units.length_to_m)
                    .filter(|&h| h > 0.01);
            }
        }

        // 3. `IfcElementQuantity` on filler
        if width.is_none() {
            width = prop_idx
                .get_quantity(f.id, "OVERALLWIDTH")
                .or_else(|| prop_idx.get_quantity(f.id, "WIDTH"))
                .filter(|&w| w > 0.01);
        }
        if height.is_none() {
            height = prop_idx
                .get_quantity(f.id, "OVERALLHEIGHT")
                .or_else(|| prop_idx.get_quantity(f.id, "HEIGHT"))
                .filter(|&h| h > 0.01);
        }
    }

    // 4. `IfcElementQuantity` / property sets on the `IfcOpeningElement` itself
    if width.is_none() {
        width = prop_idx
            .get_quantity(open_ent.id, "WIDTH")
            .or_else(|| prop_idx.get_quantity(open_ent.id, "OVERALLWIDTH"))
            .filter(|&w| w > 0.01);
    }
    if height.is_none() {
        height = prop_idx
            .get_quantity(open_ent.id, "HEIGHT")
            .or_else(|| prop_idx.get_quantity(open_ent.id, "OVERALLHEIGHT"))
            .filter(|&h| h > 0.01);
    }

    (width, height)
}

fn is_mep_sleeve_opening(open_ent: &StepEntity, width_m: f64, height_m: f64) -> bool {
    if width_m < 0.35 && height_m < 0.35 {
        return true;
    }
    let text = format!(
        "{} {} {} {}",
        open_ent.arg(2).and_then(|v| v.as_str()).unwrap_or(""),
        open_ent.arg(3).and_then(|v| v.as_str()).unwrap_or(""),
        open_ent.arg(4).and_then(|v| v.as_str()).unwrap_or(""),
        open_ent.arg(8).and_then(|v| v.as_enum()).unwrap_or("")
    )
    .to_ascii_lowercase();
    let sleeve_keywords = [
        "sleeve",
        "penetration",
        "pipe",
        "duct",
        "hvac",
        "conduit",
        "cable",
        "plumbing",
        "שרוול",
        "צנרת",
        "צינור",
        "מיזוג",
        "סינון",
        "כניסת אוויר",
        "שחרור אוויר",
        "שחרור אויר",
        "מעבר צנרת",
        "4\"",
        "8\"",
    ];
    sleeve_keywords.iter().any(|kw| text.contains(kw)) && width_m < 0.8 && height_m < 0.8
}

/// Measure an opening's offset, width, base Z, and height by projecting actual mesh vertices
/// (or extrusion profile corners) onto the host wall's true `(ux, uy)` tangent and `(-uy, ux)`
/// normal vectors — never projecting a world-axis-aligned `[mn, mx]` box!
fn measure_opening_along_wall(
    wall: &Wall,
    mesh: Option<&Mesh3D>,
    profile_corners: Option<&[[f64; 2]]>,
    profile_z_range: Option<(f64, f64)>,
    fallback_origin: [f64; 3],
    attr_width: Option<f64>,
) -> (f64, f64, f64, f64) {
    let first_seg = wall.axis.first();
    let (ws, we) = match first_seg {
        Some(c) => (c.start_point(), c.end_point()),
        None => ([0.0, 0.0], [1.0, 0.0]),
    };
    let dx = we[0] - ws[0];
    let dy = we[1] - ws[1];
    let wlen = dx.hypot(dy).max(1e-6);
    let ux = dx / wlen;
    let uy = dy / wlen;
    let nx = -uy;
    let ny = ux;

    let mut s_min = f64::INFINITY;
    let mut s_max = f64::NEG_INFINITY;
    let mut n_min = f64::INFINITY;
    let mut n_max = f64::NEG_INFINITY;
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;

    if let Some(m) = mesh {
        for &p in &m.positions {
            let rx = p[0] - ws[0];
            let ry = p[1] - ws[1];
            let s = rx * ux + ry * uy;
            let n = rx * nx + ry * ny;
            s_min = s_min.min(s);
            s_max = s_max.max(s);
            n_min = n_min.min(n);
            n_max = n_max.max(n);
            z_min = z_min.min(p[2]);
            z_max = z_max.max(p[2]);
        }
    } else if let Some(corners) = profile_corners {
        for &p in corners {
            let rx = p[0] - ws[0];
            let ry = p[1] - ws[1];
            let s = rx * ux + ry * uy;
            let n = rx * nx + ry * ny;
            s_min = s_min.min(s);
            s_max = s_max.max(s);
            n_min = n_min.min(n);
            n_max = n_max.max(n);
        }
        if let Some((z0, h)) = profile_z_range {
            z_min = z0;
            z_max = z0 + h;
        }
    }

    let _ = (n_min, n_max); // normal span kept available for projection verification

    if s_min.is_finite() && s_max.is_finite() {
        let geom_w = (s_max - s_min).max(0.02);
        let w = attr_width.unwrap_or(geom_w);
        let center_s = 0.5 * (s_min + s_max);
        let offset = (center_s - 0.5 * w).max(0.0);
        let z0 = if z_min.is_finite() {
            z_min
        } else {
            fallback_origin[2]
        };
        let h = if z_min.is_finite() && z_max.is_finite() {
            (z_max - z_min).max(0.05)
        } else {
            2.1
        };
        (offset, w, z0, h)
    } else {
        let s_proj =
            ((fallback_origin[0] - ws[0]) * ux + (fallback_origin[1] - ws[1]) * uy).max(0.0);
        let w = attr_width.unwrap_or(0.9);
        (s_proj, w, fallback_origin[2], 2.1)
    }
}

fn find_nearest_wall(walls: &[Wall], storey: Uuid, pt: [f64; 2]) -> Option<&Wall> {
    walls
        .iter()
        .filter(|w| w.storey == storey)
        .filter_map(|w| {
            let s = w.axis.first()?.start_point();
            let e = w.axis.last()?.end_point();
            let d = point_to_segment_dist(pt, s, e);
            if d <= w.thickness.value + 0.35 {
                Some((w, d))
            } else {
                None
            }
        })
        .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal))
        .map(|(w, _)| w)
}

fn synthesize_opening_leaf_mesh(
    wall: &Wall,
    wall_abs_base: f64,
    offset: f64,
    width: f64,
    sill: f64,
    height: f64,
) -> Mesh3D {
    let Some(first) = wall.axis.first() else {
        return Mesh3D::default();
    };
    let s = first.start_point();
    let e = first.end_point();
    let dx = e[0] - s[0];
    let dy = e[1] - s[1];
    let len = dx.hypot(dy).max(1e-6);
    let ux = dx / len;
    let uy = dy / len;
    let p_start = [s[0] + ux * offset, s[1] + uy * offset];
    let p_end = [s[0] + ux * (offset + width), s[1] + uy * (offset + width)];
    let leaf_thick = (wall.thickness.value * 0.25).clamp(0.03, 0.06);
    build_wall_mesh_with_openings(
        &[Curve2::Line {
            start: p_start,
            end: p_end,
        }],
        leaf_thick,
        wall_abs_base + sill,
        height,
        &[],
    )
}

fn compute_oriented_flight_geometry(
    world_mat: &Mat4,
    mesh: &Mesh3D,
    risers: u32,
    treads: u32,
    riser_h: Option<f64>,
    tread_l: Option<f64>,
    attr_width: Option<f64>,
) -> ([f64; 3], [f64; 3], f64) {
    let t = world_mat.translation();
    let x_raw = world_mat.x_axis();
    let xl = x_raw[0].hypot(x_raw[1]);
    let ux = if xl > 1e-6 {
        [x_raw[0] / xl, x_raw[1] / xl]
    } else {
        [1.0, 0.0]
    };
    let y_raw = world_mat.y_axis();
    let yl = y_raw[0].hypot(y_raw[1]);
    let uy = if yl > 1e-6 {
        [y_raw[0] / yl, y_raw[1] / yl]
    } else {
        [-ux[1], ux[0]]
    };

    if mesh.positions.is_empty() {
        let rh = riser_h.unwrap_or(0.17);
        let tl = tread_l.unwrap_or(0.28);
        let run = (treads as f64) * tl;
        let rise = (risers as f64) * rh;
        return (
            t,
            [t[0] + ux[0] * run, t[1] + ux[1] * run, t[2] + rise],
            attr_width.unwrap_or(1.1),
        );
    }

    let project_axis = |dir: [f64; 2]| -> (f64, f64, f64, f64) {
        let perp = [-dir[1], dir[0]];
        let mut mn_u = f64::INFINITY;
        let mut mx_u = f64::NEG_INFINITY;
        let mut mn_v = f64::INFINITY;
        let mut mx_v = f64::NEG_INFINITY;
        for p in &mesh.positions {
            let rx = p[0] - t[0];
            let ry = p[1] - t[1];
            let u = rx * dir[0] + ry * dir[1];
            let v = rx * perp[0] + ry * perp[1];
            mn_u = mn_u.min(u);
            mx_u = mx_u.max(u);
            mn_v = mn_v.min(v);
            mx_v = mx_v.max(v);
        }
        (mn_u, mx_u, mn_v, mx_v)
    };

    let (x0, x1, xv0, xv1) = project_axis(ux);
    let (y0, y1, yv0, yv1) = project_axis(uy);
    let span_x = x1 - x0;
    let span_y = y1 - y0;

    // Pick flight run direction from local X/Y axes:
    // - If `expected_run = treads * tread_l` is known, choose the axis closest to it.
    // - Otherwise prefer local +X (IFC convention) unless local Y is clearly longer.
    let expected_run = tread_l.map(|tl| (treads as f64) * tl);
    let use_y = if let Some(exp) = expected_run {
        (span_y - exp).abs() + 0.05 < (span_x - exp).abs()
    } else {
        span_y > span_x + 0.05
    };

    let (mut dir, mn_u, mx_u, mn_v, mx_v) = if use_y {
        (uy, y0, y1, yv0, yv1)
    } else {
        (ux, x0, x1, xv0, xv1)
    };

    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    let u_len = (mx_u - mn_u).max(1e-6);
    let mut z_lo_sum = 0.0;
    let mut z_lo_cnt = 0usize;
    let mut z_hi_sum = 0.0;
    let mut z_hi_cnt = 0usize;
    for p in &mesh.positions {
        z_min = z_min.min(p[2]);
        z_max = z_max.max(p[2]);
        let u = (p[0] - t[0]) * dir[0] + (p[1] - t[1]) * dir[1];
        if u <= mn_u + 0.25 * u_len {
            z_lo_sum += p[2];
            z_lo_cnt += 1;
        } else if u >= mx_u - 0.25 * u_len {
            z_hi_sum += p[2];
            z_hi_cnt += 1;
        }
    }

    // Orient `dir` so `start` is the bottom end and `end` is the top end
    let (s_u, e_u) = if z_lo_cnt > 0
        && z_hi_cnt > 0
        && (z_lo_sum / z_lo_cnt as f64) > (z_hi_sum / z_hi_cnt as f64) + 0.05
    {
        dir = [-dir[0], -dir[1]];
        (-mx_u, -mn_u)
    } else {
        (mn_u, mx_u)
    };
    let perp = [-dir[1], dir[0]];
    let mid_v = if z_lo_cnt > 0
        && z_hi_cnt > 0
        && (z_lo_sum / z_lo_cnt as f64) > (z_hi_sum / z_hi_cnt as f64) + 0.05
    {
        -0.5 * (mn_v + mx_v)
    } else {
        0.5 * (mn_v + mx_v)
    };

    let start = [
        t[0] + dir[0] * s_u + perp[0] * mid_v,
        t[1] + dir[1] * s_u + perp[1] * mid_v,
        z_min,
    ];
    let end = [
        t[0] + dir[0] * e_u + perp[0] * mid_v,
        t[1] + dir[1] * e_u + perp[1] * mid_v,
        z_max,
    ];
    let width = attr_width.unwrap_or_else(|| (mx_v - mn_v).max(0.6));
    (start, end, width)
}

fn extract_stair_flight(
    graph: &StepGraph,
    fl_ent: &StepEntity,
    prop_idx: &PropertyIndex,
    units: &UnitContext,
    rebase_vec: [f64; 3],
) -> (Flight, Mesh3D, Option<f64>, Option<f64>) {
    let world_mat = element_world_mat(graph, fl_ent, units, rebase_vec);
    let mesh = extract_product_mesh(graph, fl_ent, &world_mat, units);

    let risers = fl_ent
        .arg(8)
        .and_then(|v| v.as_i64())
        .or_else(|| {
            prop_idx
                .get_prop(fl_ent.id, "Pset_StairFlightCommon", "NumberOfRiser")
                .or_else(|| {
                    prop_idx.get_prop(fl_ent.id, "Pset_StairFlightCommon", "NumberOfRisers")
                })
                .and_then(|v| v.as_i64())
        })
        .unwrap_or(16)
        .max(1) as u32;
    let treads = fl_ent
        .arg(9)
        .and_then(|v| v.as_i64())
        .or_else(|| {
            prop_idx
                .get_prop(fl_ent.id, "Pset_StairFlightCommon", "NumberOfTreads")
                .and_then(|v| v.as_i64())
        })
        .unwrap_or((risers.saturating_sub(1).max(1)) as i64)
        .max(1) as u32;
    let riser_h = fl_ent
        .arg(10)
        .and_then(|v| v.as_f64())
        .map(|v| v * units.length_to_m)
        .or_else(|| {
            prop_idx
                .get_prop(fl_ent.id, "Pset_StairFlightCommon", "RiserHeight")
                .and_then(|v| v.as_f64())
                .map(|v| v * units.length_to_m)
        });
    let tread_l = fl_ent
        .arg(11)
        .and_then(|v| v.as_f64())
        .map(|v| v * units.length_to_m)
        .or_else(|| {
            prop_idx
                .get_prop(fl_ent.id, "Pset_StairFlightCommon", "TreadLength")
                .and_then(|v| v.as_f64())
                .map(|v| v * units.length_to_m)
        });
    let attr_width = prop_idx
        .get_prop(fl_ent.id, "Pset_StairFlightCommon", "Width")
        .or_else(|| prop_idx.get_prop(fl_ent.id, "Pset_StairFlightCommon", "ClearWidth"))
        .and_then(|v| v.as_f64())
        .map(|v| v * units.length_to_m)
        .or_else(|| prop_idx.get_quantity(fl_ent.id, "WIDTH"))
        .filter(|&w| w > 0.2);

    let (start, end, width) = compute_oriented_flight_geometry(
        &world_mat, &mesh, risers, treads, riser_h, tread_l, attr_width,
    );

    let final_mesh = if !mesh.is_empty() {
        mesh
    } else {
        let dir_xy = sub3([end[0], end[1], 0.0], [start[0], start[1], 0.0]);
        build_wall_mesh_with_openings(
            &[Curve2::Line {
                start: [start[0], start[1]],
                end: [start[0] + dir_xy[0], start[1] + dir_xy[1]],
            }],
            width,
            start[2],
            (end[2] - start[2]).abs().max(0.3),
            &[],
        )
    };

    (
        Flight {
            start,
            end,
            riser_count: risers,
            tread_count: treads,
            width,
            ifc_guid: fl_ent.global_id().map(ToOwned::to_owned),
        },
        final_mesh,
        riser_h,
        tread_l,
    )
}

fn compute_oriented_fixture_box(world_mat: &Mat4, mesh: &Mesh3D) -> ([f64; 3], f64, f64, f64, f64) {
    let t = world_mat.translation();
    let x_raw = world_mat.x_axis();
    let xl = x_raw[0].hypot(x_raw[1]);
    let ux = if xl > 1e-6 {
        [x_raw[0] / xl, x_raw[1] / xl]
    } else {
        [1.0, 0.0]
    };
    let uy = [-ux[1], ux[0]];
    let rotation_rad = ux[1].atan2(ux[0]);

    if mesh.positions.is_empty() {
        return (t, 0.6, 0.6, 0.8, rotation_rad);
    }

    let mut mn_u = f64::INFINITY;
    let mut mx_u = f64::NEG_INFINITY;
    let mut mn_v = f64::INFINITY;
    let mut mx_v = f64::NEG_INFINITY;
    let mut mn_z = f64::INFINITY;
    let mut mx_z = f64::NEG_INFINITY;
    for p in &mesh.positions {
        let rx = p[0] - t[0];
        let ry = p[1] - t[1];
        let u = rx * ux[0] + ry * ux[1];
        let v = rx * uy[0] + ry * uy[1];
        mn_u = mn_u.min(u);
        mx_u = mx_u.max(u);
        mn_v = mn_v.min(v);
        mx_v = mx_v.max(v);
        mn_z = mn_z.min(p[2]);
        mx_z = mx_z.max(p[2]);
    }
    let mid_u = 0.5 * (mn_u + mx_u);
    let mid_v = 0.5 * (mn_v + mx_v);
    let center = [
        t[0] + ux[0] * mid_u + uy[0] * mid_v,
        t[1] + ux[1] * mid_u + uy[1] * mid_v,
        0.5 * (mn_z + mx_z),
    ];
    let width = (mx_u - mn_u).max(0.05);
    let depth = (mx_v - mn_v).max(0.05);
    let height = (mx_z - mn_z).max(0.05);
    (center, width, depth, height, rotation_rad)
}

fn classify_fixture_kind(
    ent: &StepEntity,
    type_ent: Option<&StepEntity>,
    width: f64,
    depth: f64,
    height: f64,
) -> String {
    match ent.entity_type.as_str() {
        "IFCCOLUMN" | "IFCCOLUMNSTANDARDCASE" => return "column".to_string(),
        "IFCBEAM" | "IFCBEAMSTANDARDCASE" => return "beam".to_string(),
        "IFCTRANSPORTELEMENT" => return "elevator".to_string(),
        _ => {}
    }

    let mut hay = String::new();
    for src in [Some(ent), type_ent].into_iter().flatten() {
        for idx in [2usize, 3, 4] {
            if let Some(s) = src.arg(idx).and_then(|v| v.as_str()) {
                hay.push(' ');
                hay.push_str(s);
            }
        }
        // PredefinedType on IFC4 entities (arg 8 on instances, arg 8 on some types)
        for idx in [8usize, 9] {
            if let Some(en) = src.arg(idx).and_then(|v| v.as_enum()) {
                hay.push(' ');
                hay.push_str(en);
            }
        }
    }
    let lower = hay.to_ascii_lowercase();
    let has = |terms: &[&str]| terms.iter().any(|t| lower.contains(t) || hay.contains(t));

    if has(&["elevator", "lift", "מעלית"]) {
        return "elevator".to_string();
    }
    if has(&[
        "toilet",
        "watercloset",
        "wc",
        "urinal",
        "bidet",
        "אסלה",
        "שירותים",
        "משתנה",
        "בידה",
    ]) {
        return "toilet".to_string();
    }
    if has(&["shower", "מקלחון", "מקלחת"]) {
        return "shower".to_string();
    }
    if has(&["bathtub", "bath", "אמבטיה", "אמבט"]) {
        return "bath".to_string();
    }
    if has(&[
        "washingmachine",
        "washer",
        "dryer",
        "laundry",
        "כביסה",
        "מייבש",
    ]) {
        return "washer".to_string();
    }
    if has(&["washhandbasin", "basin", "sink", "lavatory", "כיור"]) {
        return "sink".to_string();
    }
    if has(&[
        "kitchen",
        "counter",
        "worktop",
        "countertop",
        "שיש",
        "דלפק",
        "מטבח",
        "משטח עבודה",
    ]) {
        return "kitchen_counter".to_string();
    }
    if has(&["bed", "מיטה"]) {
        if has(&["double", "queen", "king", "זוגית", "זוגי"])
            || (width.max(depth) >= 1.70 && width.min(depth) >= 1.35)
        {
            return "bed_double".to_string();
        }
        return "bed_single".to_string();
    }
    if has(&["armchair", "כורסא", "כורסה"]) {
        return "armchair".to_string();
    }
    let is_table_with_chairs = (lower.contains("table") || hay.contains("שולחן"))
        && (lower.contains("w-chair")
            || lower.contains("w/chair")
            || lower.contains("with chair")
            || lower.contains("with_chair")
            || lower.contains("with-chair")
            || hay.contains("עם כיסאות")
            || hay.contains("עם כסאות"));
    if !is_table_with_chairs
        && has(&["chair", "stool", "כיסא", "כסא", "שרפרף"])
        && !lower.contains("wheelchair")
    {
        return "chair".to_string();
    }
    if has(&["sofa", "couch", "settee", "loveseat", "sectional", "ספה"]) {
        return "sofa".to_string();
    }
    if has(&[
        "tv",
        "television",
        "screen",
        "monitor",
        "טלוויזיה",
        "טלויזיה",
        "מסך",
    ]) {
        return "tv".to_string();
    }
    if has(&["coffee", "side table", "שולחן קפה", "שולחן סלון"]) {
        return "coffee_table".to_string();
    }
    if has(&["dining", "שולחן אוכל", "פינת אוכל"]) {
        return "dining_table".to_string();
    }
    if has(&[
        "wardrobe",
        "closet",
        "armoire",
        "cupboard",
        "dresser",
        "ארון",
        "מלתחה",
    ]) {
        return "wardrobe".to_string();
    }
    if has(&["desk", "שולחן עבודה", "מכתבה"]) {
        return "desk".to_string();
    }
    if has(&["table", "שולחן"]) {
        return if height <= 0.58 {
            "coffee_table".to_string()
        } else {
            "dining_table".to_string()
        };
    }
    // Preserve original IFC class and PredefinedType instead of collapsing to generic labels.
    let ifc_class = ent.entity_type.to_ascii_lowercase();
    let predef = [ent.arg(8), type_ent.and_then(|t| t.arg(8))]
        .into_iter()
        .flatten()
        .filter_map(|v| v.as_enum())
        .find(|e| !e.is_empty() && !matches!(*e, "NOTDEFINED" | "USERDEFINED"));
    match predef {
        Some(p) => format!("{ifc_class}:{}", p.to_ascii_lowercase()),
        None => ifc_class,
    }
}

fn normalize_storey_references(doc: &mut CanonicalDocument, storey_remap: &HashMap<Uuid, Uuid>) {
    if doc.building.storeys.is_empty() {
        return;
    }
    let valid_ids: HashSet<Uuid> = doc.building.storeys.iter().map(|s| s.id).collect();
    let fallback = doc.building.storeys[0].id;
    let fix = |id: &mut Uuid| {
        if let Some(&mapped) = storey_remap.get(id) {
            *id = mapped;
        }
        if !valid_ids.contains(id) {
            *id = fallback;
        }
    };

    for w in &mut doc.building.walls {
        fix(&mut w.storey);
    }
    let wall_storeys: HashMap<Uuid, Uuid> = doc
        .building
        .walls
        .iter()
        .map(|w| (w.id, w.storey))
        .collect();
    for o in &mut doc.building.openings {
        if let Some(&ws) = wall_storeys.get(&o.host) {
            o.storey = ws;
        } else {
            fix(&mut o.storey);
        }
    }
    for s in &mut doc.building.slabs {
        fix(&mut s.storey);
    }
    for r in &mut doc.building.roofs {
        fix(&mut r.storey);
    }
    for st in &mut doc.building.stairs {
        fix(&mut st.storey);
        if let Some(ref mut ts) = st.to_storey {
            fix(ts);
            if *ts == st.storey {
                st.to_storey = None;
            }
        }
    }
    for rl in &mut doc.building.railings {
        fix(&mut rl.storey);
    }
    for sp in &mut doc.building.spaces {
        fix(&mut sp.storey);
    }
    for fx in &mut doc.building.fixtures {
        fix(&mut fx.storey);
    }
    for sh in &mut doc.shapes {
        if let Some(ref mut sid) = sh.storey {
            fix(sid);
        } else {
            sh.storey = Some(fallback);
        }
    }
}

fn polygon_centroid(poly: &[[f64; 2]]) -> [f64; 2] {
    if poly.is_empty() {
        return [0.0, 0.0];
    }
    let mut sx = 0.0;
    let mut sy = 0.0;
    for p in poly {
        sx += p[0];
        sy += p[1];
    }
    let n = poly.len() as f64;
    [sx / n, sy / n]
}

fn determine_wall_side(axis: &[Curve2], room_pt: [f64; 2]) -> SpaceBoundarySide {
    let Some(first) = axis.first() else {
        return SpaceBoundarySide::Left;
    };
    let s = first.start_point();
    let e = first.end_point();
    let cross = (e[0] - s[0]) * (room_pt[1] - s[1]) - (e[1] - s[1]) * (room_pt[0] - s[0]);
    if cross >= 0.0 {
        SpaceBoundarySide::Left
    } else {
        SpaceBoundarySide::Right
    }
}

fn is_protected_room_name(name: &str) -> bool {
    let lower = name.to_ascii_lowercase();
    if name.contains("מבואת ממ") || name.contains("מבואה ממ") {
        return false;
    }
    name.contains("ממ\"ד")
        || name.contains("ממ״ד")
        || name.contains("ממ''ד")
        || name.contains("ממד")
        || name.contains("ממ\"ק")
        || name.contains("ממ״ק")
        || name.contains("ממ''ק")
        || name.contains("ממק")
        || name.contains("ממ\"מ")
        || name.contains("ממ״מ")
        || name.contains("ממ''מ")
        || name.contains("מממ")
        || name.contains("מקלט")
        || name.contains("מרחב מוגן")
        || name.contains("חדר מחוזק")
        || lower.contains("mamad")
        || lower.contains("mamak")
        || lower.contains("shelter")
        || lower.contains("protected")
}

fn infer_room_use(name: &str) -> String {
    let lower = name.to_ascii_lowercase();
    if name.contains("מבואת ממ") || name.contains("מבואה ממ") {
        "corridor".to_string()
    } else if is_protected_room_name(name) {
        "protected_room".to_string()
    } else if name.contains("חדר רטוב")
        || name.contains("רחצה")
        || name.contains("אמבטיה")
        || name.contains("אמבט")
        || name.contains("מקלחת")
        || name.contains("מקלחון")
        || lower.contains("bath")
        || lower.contains("wet")
    {
        "bathroom".to_string()
    } else if name.contains("שירותים")
        || name.contains("ש. אורחים")
        || name.contains("בתי שימוש")
        || lower.contains("toilet")
        || lower.contains("wc")
    {
        "toilet".to_string()
    } else if name.contains("מרפסת שירות")
        || name.contains("מסתור כביסה")
        || name.contains("חדר כביסה")
        || name.contains("חדר מכונות")
        || name.contains("חדר חשמל")
        || name.contains("חדר משאבות")
        || name.contains("חדר אשפה")
        || name.contains("מז\"ח")
        || name.contains("מז״ח")
    {
        "service".to_string()
    } else if name.contains("מרפסת") || name.contains("גזוזטרה") || lower.contains("balcony")
    {
        "balcony".to_string()
    } else if name.contains("מטבח") || lower.contains("kitchen") {
        "kitchen".to_string()
    } else if name.contains("מחסן")
        || name.contains("מזווה")
        || name.contains("חדר ארונות")
        || lower.contains("storage")
    {
        "storage".to_string()
    } else if name.contains("מסדרון")
        || name.contains("פרוזדור")
        || name.contains("מבואה")
        || name.contains("לובי")
        || lower.contains("corridor")
        || lower.contains("hall")
    {
        "corridor".to_string()
    } else if name.contains("פיר") || lower.contains("shaft") {
        "shaft".to_string()
    } else if name.contains("חדר מדרגות") || lower.contains("stair") {
        "stair".to_string()
    } else if name.contains("סלון") || name.contains("מגורים") || lower.contains("living")
    {
        "living_room".to_string()
    } else if name.contains("חדר שינה")
        || name.contains("שינה")
        || name.contains("חדר ילדים")
        || name.contains("חדר הורים")
        || lower.contains("bed")
    {
        "bedroom".to_string()
    } else if name.contains("חדר עבודה") || name.contains("גלריה") || name.contains("עליית גג")
    {
        "habitable".to_string()
    } else {
        "room".to_string()
    }
}

fn extract_presentation_layers(graph: &StepGraph) -> Vec<Layer> {
    let mut layers = Vec::new();
    let mut seen = HashSet::new();
    for ent in graph.entities_of_type("IFCPRESENTATIONLAYERASSIGNMENT") {
        if let Some(name) = ent.arg(0).and_then(|v| v.as_str()) {
            if seen.insert(name.to_string()) {
                layers.push(Layer {
                    id: format!("layer-{}", layers.len() + 1),
                    name: name.to_string(),
                    color_rgba: [200, 200, 200, 255],
                    line_weight_mm: 0.25,
                    linetype: "Continuous".to_string(),
                    visible: true,
                    locked: false,
                    frozen: false,
                    plottable: true,
                });
            }
        }
    }
    if layers.is_empty() {
        layers.push(Layer {
            id: "layer-arch".to_string(),
            name: "A-ARCH".to_string(),
            color_rgba: [210, 210, 210, 255],
            line_weight_mm: 0.25,
            linetype: "Continuous".to_string(),
            visible: true,
            locked: false,
            frozen: false,
            plottable: true,
        });
    }
    layers
}
