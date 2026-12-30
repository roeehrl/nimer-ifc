//! Clean-room IFC4 STEP Exporter (`write_ifc` / `write_ifc_with_options`).
//!
//! - Exports the canonical [`CanonicalDocument`] to valid `IFC4` (Reference View) ISO-10303-21 STEP.
//! - Encodes all Hebrew and Unicode text via `\X2\HHHH...\X0\` UTF-16BE sequences.
//! - Writes a configurable provenance property set (defaulting to [`DEFAULT_SOURCE_PSET_NAME`],
//!   `"Pset_SourceProvenance"`) with `HeightSource`, `Confidence`, `WallRole`, and
//!   `WallRoleConfidence` on every exported architectural element.
//! - Explicitly lists all default-sourced heights in the returned [`FileReport`].
//! - Preserves non-architectural pass-through STEP entities (MEP, structural reinforcement,
//!   custom property sets, owner history) with their original `#id`s and `GlobalId`s.
//! - Validates the generated STEP output with [`validate_ifc`] before returning.

use crate::error::IfcError;
use crate::guid::{compress_uuid, deterministic_ifc_guid, is_valid_ifc_guid};
use crate::model::{
    curves_to_polygon, CanonicalDocument, Confidence, DefaultHeightEntry, EntityRefRecord,
    FileReport, OpeningKind, ReportItem, ReportStatus, RoofForm, Swing, ValueSource, Wall,
    WallRole, CODEC_NAME, CODEC_VERSION,
};
use crate::step::{encode_step_string, format_step_real, write_step_value, StepValue};
use crate::validator::validate_ifc;
use std::collections::{BTreeMap, HashMap, HashSet};
use uuid::Uuid;

/// Default property set name attached to exported elements for provenance metadata.
pub const DEFAULT_SOURCE_PSET_NAME: &str = "Pset_SourceProvenance";

/// Options controlling [`write_ifc_with_options`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WriteIfcOptions {
    /// Name of the provenance property set attached to exported elements.
    /// Defaults to [`DEFAULT_SOURCE_PSET_NAME`] (`"Pset_SourceProvenance"`).
    pub source_pset_name: String,
}

impl Default for WriteIfcOptions {
    fn default() -> Self {
        Self {
            source_pset_name: DEFAULT_SOURCE_PSET_NAME.to_string(),
        }
    }
}

impl WriteIfcOptions {
    pub fn with_pset_name(name: impl Into<String>) -> Self {
        let trimmed = name.into().trim().to_string();
        Self {
            source_pset_name: if trimmed.is_empty() {
                DEFAULT_SOURCE_PSET_NAME.to_string()
            } else {
                trimmed
            },
        }
    }

    pub fn effective_pset_name(&self) -> &str {
        let trimmed = self.source_pset_name.trim();
        if trimmed.is_empty() {
            DEFAULT_SOURCE_PSET_NAME
        } else {
            trimmed
        }
    }
}

/// Result of exporting a [`CanonicalDocument`] to IFC4 STEP text.
#[derive(Debug, Clone)]
pub struct WrittenIfc {
    pub ifc_step: String,
    pub report: FileReport,
}

struct StepBuilder {
    entities: BTreeMap<u64, String>,
    reserved_ids: HashSet<u64>,
    used_guids: HashSet<String>,
    next_id: u64,
}

impl StepBuilder {
    fn new(reserved_ids: HashSet<u64>) -> Self {
        let max_res = reserved_ids.iter().copied().max().unwrap_or(0);
        Self {
            entities: BTreeMap::new(),
            reserved_ids,
            used_guids: HashSet::new(),
            next_id: max_res + 1,
        }
    }

    fn alloc_id(&mut self) -> u64 {
        while self.reserved_ids.contains(&self.next_id) || self.entities.contains_key(&self.next_id)
        {
            self.next_id += 1;
        }
        let id = self.next_id;
        self.next_id += 1;
        id
    }

    fn claim_preferred_id(&mut self, preferred: Option<u64>) -> u64 {
        if let Some(pid) = preferred {
            if pid > 0 && !self.entities.contains_key(&pid) {
                self.reserved_ids.insert(pid);
                return pid;
            }
        }
        self.alloc_id()
    }

    fn alloc_guid(
        &mut self,
        preferred_guid: Option<&str>,
        fallback_uuid: Option<Uuid>,
        key: &str,
    ) -> String {
        if let Some(g) = preferred_guid {
            if is_valid_ifc_guid(g) && self.used_guids.insert(g.to_string()) {
                return g.to_string();
            }
        }
        if let Some(u) = fallback_uuid {
            let g = compress_uuid(&u);
            if self.used_guids.insert(g.clone()) {
                return g;
            }
        }
        let mut attempt = 0usize;
        loop {
            let candidate = if attempt == 0 {
                deterministic_ifc_guid(key)
            } else {
                deterministic_ifc_guid(&format!("{key}#{attempt}"))
            };
            if self.used_guids.insert(candidate.clone()) {
                return candidate;
            }
            attempt += 1;
        }
    }

    fn put(&mut self, id: u64, body_without_id: String) -> u64 {
        self.entities
            .insert(id, format!("#{id}={body_without_id};"));
        id
    }

    fn add(&mut self, body_without_id: String) -> u64 {
        let id = self.alloc_id();
        self.put(id, body_without_id)
    }

    fn pt2(&mut self, x: f64, y: f64) -> u64 {
        let mut bx = String::new();
        let mut by = String::new();
        format_step_real(&mut bx, x);
        format_step_real(&mut by, y);
        self.add(format!("IFCCARTESIANPOINT(({bx},{by}))"))
    }

    fn pt3(&mut self, x: f64, y: f64, z: f64) -> u64 {
        let mut bx = String::new();
        let mut by = String::new();
        let mut bz = String::new();
        format_step_real(&mut bx, x);
        format_step_real(&mut by, y);
        format_step_real(&mut bz, z);
        self.add(format!("IFCCARTESIANPOINT(({bx},{by},{bz}))"))
    }

    fn dir2(&mut self, dx: f64, dy: f64) -> u64 {
        let mut bx = String::new();
        let mut by = String::new();
        format_step_real(&mut bx, dx);
        format_step_real(&mut by, dy);
        self.add(format!("IFCDIRECTION(({bx},{by}))"))
    }

    fn dir3(&mut self, dx: f64, dy: f64, dz: f64) -> u64 {
        let mut bx = String::new();
        let mut by = String::new();
        let mut bz = String::new();
        format_step_real(&mut bx, dx);
        format_step_real(&mut by, dy);
        format_step_real(&mut bz, dz);
        self.add(format!("IFCDIRECTION(({bx},{by},{bz}))"))
    }

    fn axis2_3d(&mut self, origin_pt: u64, axis_z: Option<u64>, ref_x: Option<u64>) -> u64 {
        let az = axis_z
            .map(|i| format!("#{i}"))
            .unwrap_or_else(|| "$".to_string());
        let rx = ref_x
            .map(|i| format!("#{i}"))
            .unwrap_or_else(|| "$".to_string());
        self.add(format!("IFCAXIS2PLACEMENT3D(#{origin_pt},{az},{rx})"))
    }

    fn axis2_2d(&mut self, origin_pt: u64, ref_x: Option<u64>) -> u64 {
        let rx = ref_x
            .map(|i| format!("#{i}"))
            .unwrap_or_else(|| "$".to_string());
        self.add(format!("IFCAXIS2PLACEMENT2D(#{origin_pt},{rx})"))
    }

    fn local_placement(&mut self, parent: Option<u64>, rel_axis: u64) -> u64 {
        let p = parent
            .map(|i| format!("#{i}"))
            .unwrap_or_else(|| "$".to_string());
        self.add(format!("IFCLOCALPLACEMENT({p},#{rel_axis})"))
    }

    fn polyline_2d(&mut self, pts: &[[f64; 2]], closed: bool) -> u64 {
        let mut ids = Vec::with_capacity(pts.len() + usize::from(closed));
        for p in pts {
            ids.push(self.pt2(p[0], p[1]));
        }
        if closed {
            if let Some(&first_id) = ids.first() {
                ids.push(first_id);
            }
        }
        let refs = join_refs(&ids);
        self.add(format!("IFCPOLYLINE(({refs}))"))
    }
}

/// Export a [`CanonicalDocument`] to a valid `IFC4` STEP file using [`WriteIfcOptions::default`].
pub fn write_ifc(doc: &CanonicalDocument) -> Result<WrittenIfc, IfcError> {
    write_ifc_with_options(doc, &WriteIfcOptions::default())
}

/// Export a [`CanonicalDocument`] to a valid `IFC4` STEP file using caller-supplied options
/// (including a configurable provenance property set name).
pub fn write_ifc_with_options(
    doc: &CanonicalDocument,
    options: &WriteIfcOptions,
) -> Result<WrittenIfc, IfcError> {
    let source_pset_name = options.effective_pset_name();
    let mut report = FileReport::new("IFC4", "write");
    let passthrough = doc.get_passthrough();

    // Reserve all pass-through entity IDs and preferred architectural entity IDs first
    let mut reserved_ids: HashSet<u64> = HashSet::new();
    let mut pt_id_set: HashSet<u64> = HashSet::new();
    if let Some(ref pt) = passthrough {
        for ent in &pt.entities {
            reserved_ids.insert(ent.step_id);
            pt_id_set.insert(ent.step_id);
        }
    }

    for r in doc
        .building
        .storeys
        .iter()
        .flat_map(|s| &s.refs)
        .chain(doc.building.walls.iter().flat_map(|w| &w.refs))
        .chain(doc.building.openings.iter().flat_map(|o| &o.refs))
        .chain(doc.building.slabs.iter().flat_map(|s| &s.refs))
        .chain(doc.building.roofs.iter().flat_map(|r| &r.refs))
        .chain(doc.building.stairs.iter().flat_map(|s| &s.refs))
        .chain(doc.building.railings.iter().flat_map(|r| &r.refs))
        .chain(doc.building.spaces.iter().flat_map(|s| &s.refs))
        .chain(doc.shapes.iter().flat_map(|s| &s.refs))
    {
        if let Some(id) = parse_ref_handle_id(r) {
            reserved_ids.insert(id);
        }
    }

    let mut sb = StepBuilder::new(reserved_ids);

    // Reserve pass-through GlobalIds so generated architectural GUIDs never collide with them
    if let Some(ref pt) = passthrough {
        for ent in &pt.entities {
            if let Some(ref g) = ent.global_id {
                sb.used_guids.insert(g.clone());
            }
        }
    }

    // Common geometric primitives
    let origin_3d = sb.pt3(0.0, 0.0, 0.0);
    let origin_2d = sb.pt2(0.0, 0.0);
    let dir_z = sb.dir3(0.0, 0.0, 1.0);
    let dir_x = sb.dir3(1.0, 0.0, 0.0);
    let dir_x_2d = sb.dir2(1.0, 0.0);
    let world_wcs = sb.axis2_3d(origin_3d, Some(dir_z), Some(dir_x));
    let plan_wcs = sb.axis2_2d(origin_2d, Some(dir_x_2d));

    // Units (canonical SI metres, square metres, cubic metres, radians)
    let u_len = sb.add("IFCSIUNIT(*,.LENGTHUNIT.,$,.METRE.)".to_string());
    let u_area = sb.add("IFCSIUNIT(*,.AREAUNIT.,$,.SQUARE_METRE.)".to_string());
    let u_vol = sb.add("IFCSIUNIT(*,.VOLUMEUNIT.,$,.CUBIC_METRE.)".to_string());
    let u_ang = sb.add("IFCSIUNIT(*,.PLANEANGLEUNIT.,$,.RADIAN.)".to_string());
    let unit_assign = sb.add(format!(
        "IFCUNITASSIGNMENT((#{u_len},#{u_area},#{u_vol},#{u_ang}))"
    ));

    // Representation contexts (`Model` 3D + `Body` subcontext, `Plan` 2D + `Axis` subcontext)
    let ctx_3d = sb.add(format!(
        "IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.E-05,#{world_wcs},$)"
    ));
    let subctx_body = sb.add(format!(
        "IFCGEOMETRICREPRESENTATIONSUBCONTEXT('Body','Model',*,*,*,*,#{ctx_3d},$,.MODEL_VIEW.,$)"
    ));
    let ctx_2d = sb.add(format!(
        "IFCGEOMETRICREPRESENTATIONCONTEXT($,'Plan',2,1.E-05,#{plan_wcs},$)"
    ));
    let subctx_axis = sb.add(format!(
        "IFCGEOMETRICREPRESENTATIONSUBCONTEXT('Axis','Plan',*,*,*,*,#{ctx_2d},$,.GRAPH_VIEW.,$)"
    ));

    // Optional `IfcMapConversion` + `IfcProjectedCRS` if `survey_offset` is set
    if doc.survey_offset != [0.0, 0.0, 0.0] {
        let crs = sb.add(
            "IFCPROJECTEDCRS('EPSG:2039','Israel 1993 / Israeli TM Grid','EPSG:2039',$,'Transverse Mercator',$,#".to_string()
                + &format!("{u_len})"),
        );
        let mut be = String::new();
        let mut bn = String::new();
        let mut bh = String::new();
        format_step_real(&mut be, doc.survey_offset[0]);
        format_step_real(&mut bn, doc.survey_offset[1]);
        format_step_real(&mut bh, doc.survey_offset[2]);
        sb.add(format!(
            "IFCMAPCONVERSION(#{ctx_3d},#{crs},{be},{bn},{bh},1.,0.,1.)"
        ));
    }

    // `IfcProject` -> `IfcSite` -> `IfcBuilding`
    let proj_name = if doc.building.project_name.is_empty() {
        "Project"
    } else {
        doc.building.project_name.as_str()
    };
    let proj_guid = sb.alloc_guid(
        doc.building.project_ifc_guid.as_deref(),
        None,
        "ifc-project-root",
    );
    let project_id = sb.add(format!(
        "IFCPROJECT({0},$,{1},$,$,$,$,(#{ctx_3d},#{ctx_2d}),#{unit_assign})",
        encode_step_string(&proj_guid),
        encode_step_string(proj_name)
    ));

    let site_name = if doc.building.site_name.is_empty() {
        "Site"
    } else {
        doc.building.site_name.as_str()
    };
    let site_guid = sb.alloc_guid(doc.building.site_ifc_guid.as_deref(), None, "ifc-site-root");
    let site_placement = sb.local_placement(None, world_wcs);
    let site_id = sb.add(format!(
        "IFCSITE({0},$,{1},$,$,#{site_placement},$,$,.ELEMENT.,$,$,$,$,$)",
        encode_step_string(&site_guid),
        encode_step_string(site_name)
    ));

    let bldg_name = if doc.building.building_name.is_empty() {
        "Building"
    } else {
        doc.building.building_name.as_str()
    };
    let bldg_guid = sb.alloc_guid(
        doc.building.building_ifc_guid.as_deref(),
        None,
        "ifc-building-root",
    );
    let bldg_placement = sb.local_placement(Some(site_placement), world_wcs);
    let building_id = sb.add(format!(
        "IFCBUILDING({0},$,{1},$,$,#{bldg_placement},$,$,.ELEMENT.,$,$,$)",
        encode_step_string(&bldg_guid),
        encode_step_string(bldg_name)
    ));

    let rel_proj_site_guid = sb.alloc_guid(None, None, "rel-agg-proj-site");
    sb.add(format!(
        "IFCRELAGGREGATES({0},$,'ProjectToSite',$,#{project_id},(#{site_id}))",
        encode_step_string(&rel_proj_site_guid)
    ));
    let rel_site_bldg_guid = sb.alloc_guid(None, None, "rel-agg-site-bldg");
    sb.add(format!(
        "IFCRELAGGREGATES({0},$,'SiteToBuilding',$,#{site_id},(#{building_id}))",
        encode_step_string(&rel_site_bldg_guid)
    ));

    // Ensure at least one storey exists for valid spatial hierarchy
    let storeys_cow = if doc.building.storeys.is_empty() {
        vec![crate::model::Storey {
            id: crate::guid::deterministic_uuid("default-export-storey"),
            name: crate::model::BilingualText {
                he: "קומת קרקע".to_string(),
                en: "Ground Floor".to_string(),
            },
            order: 0,
            elevation: crate::model::Val::defaulted(0.0, "Default storey elevation"),
            floor_to_floor: crate::model::Val::defaulted(3.0, "Default storey height"),
            plan_transform: crate::model::Transform2::default(),
            heights_confirmed: false,
            refs: Vec::new(),
        }]
    } else {
        doc.building.storeys.clone()
    };

    let mut storey_step_ids: HashMap<Uuid, u64> = HashMap::new();
    let mut storey_placements: HashMap<Uuid, u64> = HashMap::new();
    let mut storey_names: HashMap<Uuid, String> = HashMap::new();
    let mut storey_contained_elements: HashMap<Uuid, Vec<u64>> = HashMap::new();
    let mut storey_aggregated_spaces: HashMap<Uuid, Vec<u64>> = HashMap::new();
    let mut ordered_storey_step_ids = Vec::with_capacity(storeys_cow.len());

    for st in &storeys_cow {
        let pref_id = preferred_non_pt_id(&st.refs, &pt_id_set);
        let st_step_id = sb.claim_preferred_id(pref_id);
        let st_guid = sb.alloc_guid(
            first_ifc_guid(&st.refs),
            Some(st.id),
            &format!("storey-{}", st.id),
        );
        let st_origin = sb.pt3(0.0, 0.0, st.elevation.value);
        let st_axis = sb.axis2_3d(st_origin, Some(dir_z), Some(dir_x));
        let st_placement = sb.local_placement(Some(bldg_placement), st_axis);

        let mut elev_buf = String::new();
        format_step_real(&mut elev_buf, st.elevation.value);
        let short_name = if !st.name.en.is_empty() {
            &st.name.en
        } else {
            &st.name.he
        };
        let long_name = if !st.name.he.is_empty() {
            &st.name.he
        } else {
            &st.name.en
        };

        sb.put(
            st_step_id,
            format!(
                "IFCBUILDINGSTOREY({0},$,{1},$,$,#{st_placement},$,{2},.ELEMENT.,{elev_buf})",
                encode_step_string(&st_guid),
                encode_step_string(short_name),
                encode_step_string(long_name)
            ),
        );

        // Attach provenance property set + `Qto_BuildingStoreyBaseQuantities`
        write_source_pset(
            &mut sb,
            source_pset_name,
            st_step_id,
            st.floor_to_floor.source,
            st.floor_to_floor.confidence,
            None,
        );
        let mut h_buf = String::new();
        format_step_real(&mut h_buf, st.floor_to_floor.value.max(0.1));
        let q_h = sb.add(format!("IFCQUANTITYLENGTH('GrossHeight',$,$,{h_buf},$)"));
        let qto_guid = sb.alloc_guid(None, None, &format!("qto-storey-{}", st.id));
        let qto_id = sb.add(format!(
            "IFCELEMENTQUANTITY({0},$,'Qto_BuildingStoreyBaseQuantities',$,$,(#{q_h}))",
            encode_step_string(&qto_guid)
        ));
        let rel_qto_guid = sb.alloc_guid(None, None, &format!("rel-qto-storey-{}", st.id));
        sb.add(format!(
            "IFCRELDEFINESBYPROPERTIES({0},$,$,$,(#{st_step_id}),#{qto_id})",
            encode_step_string(&rel_qto_guid)
        ));

        if st.floor_to_floor.source == ValueSource::Default
            || st.elevation.source == ValueSource::Default
        {
            record_default_height(
                &mut report,
                st.id,
                long_name,
                "storey",
                long_name,
                st.floor_to_floor.value,
                format!("#{st_step_id}"),
                "IFCBUILDINGSTOREY",
            );
        }

        storey_step_ids.insert(st.id, st_step_id);
        storey_placements.insert(st.id, st_placement);
        storey_names.insert(st.id, long_name.clone());
        ordered_storey_step_ids.push(st_step_id);
        report.counts.understood += 1;
    }

    let rel_bldg_storeys_guid = sb.alloc_guid(None, None, "rel-agg-bldg-storeys");
    sb.add(format!(
        "IFCRELAGGREGATES({0},$,'BuildingToStoreys',$,#{building_id},({1}))",
        encode_step_string(&rel_bldg_storeys_guid),
        join_refs(&ordered_storey_step_ids)
    ));

    let fallback_storey_id = storeys_cow[0].id;

    // 1. Walls (`IfcWall`)
    let mut wall_step_ids: HashMap<Uuid, u64> = HashMap::new();
    let mut wall_placements: HashMap<Uuid, (u64, [f64; 2], [f64; 2], f64)> = HashMap::new();

    for wall in &doc.building.walls {
        let storey_uuid = if storey_placements.contains_key(&wall.storey) {
            wall.storey
        } else {
            fallback_storey_id
        };
        let st_pl = storey_placements[&storey_uuid];
        let st_name = storey_names[&storey_uuid].clone();

        let pref_id = preferred_non_pt_id(&wall.refs, &pt_id_set);
        let wall_step_id = sb.claim_preferred_id(pref_id);
        let wall_guid = sb.alloc_guid(
            first_ifc_guid(&wall.refs),
            Some(wall.id),
            &format!("wall-{}", wall.id),
        );

        let (start_xy, dir_xy, total_len) = wall_local_frame(wall);
        let w_origin = sb.pt3(start_xy[0], start_xy[1], wall.base.value);
        let w_ref_x = sb.dir3(dir_xy[0], dir_xy[1], 0.0);
        let w_axis3 = sb.axis2_3d(w_origin, Some(dir_z), Some(w_ref_x));
        let w_placement = sb.local_placement(Some(st_pl), w_axis3);

        let thickness = wall.thickness.value.max(0.05);
        let height = wall.height.value.max(0.1);

        // 'Axis' 2D representation in wall local coordinates: (0,0) -> (total_len, 0)
        let ax_p0 = sb.pt2(0.0, 0.0);
        let ax_p1 = sb.pt2(total_len, 0.0);
        let ax_poly = sb.add(format!("IFCPOLYLINE((#{ax_p0},#{ax_p1}))"));
        let axis_rep = sb.add(format!(
            "IFCSHAPEREPRESENTATION(#{subctx_axis},'Axis','Curve2D',(#{ax_poly}))"
        ));

        // 'Body' 3D representation: rectangle centered at (total_len/2, 0) of size (total_len, thickness), extruded by height
        let prof_center = sb.pt2(0.5 * total_len, 0.0);
        let prof_pos = sb.axis2_2d(prof_center, Some(dir_x_2d));
        let mut len_buf = String::new();
        let mut th_buf = String::new();
        let mut h_buf = String::new();
        format_step_real(&mut len_buf, total_len);
        format_step_real(&mut th_buf, thickness);
        format_step_real(&mut h_buf, height);
        let rect_prof = sb.add(format!(
            "IFCRECTANGLEPROFILEDEF(.AREA.,'WallProfile',#{prof_pos},{len_buf},{th_buf})"
        ));
        let solid = sb.add(format!(
            "IFCEXTRUDEDAREASOLID(#{rect_prof},#{world_wcs},#{dir_z},{h_buf})"
        ));
        let body_rep = sb.add(format!(
            "IFCSHAPEREPRESENTATION(#{subctx_body},'Body','SweptSolid',(#{solid}))"
        ));
        let prod_shape = sb.add(format!(
            "IFCPRODUCTDEFINITIONSHAPE($,$,(#{axis_rep},#{body_rep}))"
        ));

        // `Pset_WallCommon` / `Pset_CurtainWallCommon` (`IsExternal`, `LoadBearing`)
        let is_ext_tf = if wall.exterior.value { ".T." } else { ".F." };
        let p_ext = sb.add(format!(
            "IFCPROPERTYSINGLEVALUE('IsExternal',$,IFCBOOLEAN({is_ext_tf}),$)"
        ));
        let mut wall_common_props = vec![p_ext];
        if wall.role.value == WallRole::Curtain {
            sb.put(
                wall_step_id,
                format!(
                    "IFCCURTAINWALL({0},$,{1},$,$,#{w_placement},#{prod_shape},$,.NOTDEFINED.)",
                    encode_step_string(&wall_guid),
                    encode_step_string(&wall.label)
                ),
            );
            attach_pset(
                &mut sb,
                wall_step_id,
                "Pset_CurtainWallCommon",
                &wall_common_props,
                &format!("pset-curtainwallcommon-{}", wall.id),
            );
        } else {
            let predef = match wall.role.value {
                WallRole::Partition => ".PARTITIONING.",
                WallRole::LoadBearing => ".SHEAR.",
                _ => ".STANDARD.",
            };
            sb.put(
                wall_step_id,
                format!(
                    "IFCWALL({0},$,{1},$,$,#{w_placement},#{prod_shape},$,{predef})",
                    encode_step_string(&wall_guid),
                    encode_step_string(&wall.label)
                ),
            );

            match wall.role.value {
                WallRole::LoadBearing | WallRole::ProtectedRoom => {
                    wall_common_props.push(sb.add(
                        "IFCPROPERTYSINGLEVALUE('LoadBearing',$,IFCBOOLEAN(.T.),$)".to_string(),
                    ));
                }
                WallRole::Partition => {
                    wall_common_props.push(sb.add(
                        "IFCPROPERTYSINGLEVALUE('LoadBearing',$,IFCBOOLEAN(.F.),$)".to_string(),
                    ));
                }
                _ => {}
            }
            attach_pset(
                &mut sb,
                wall_step_id,
                "Pset_WallCommon",
                &wall_common_props,
                &format!("pset-wallcommon-{}", wall.id),
            );
        }

        // Attach provenance property set
        write_source_pset(
            &mut sb,
            source_pset_name,
            wall_step_id,
            wall.height.source,
            wall.height.confidence,
            Some((wall.role.value, wall.role.confidence)),
        );

        if wall.height.source == ValueSource::Default {
            record_default_height(
                &mut report,
                wall.id,
                &wall.label,
                "wall",
                &st_name,
                wall.height.value,
                format!("#{wall_step_id}"),
                "IFCWALL",
            );
        }

        wall_step_ids.insert(wall.id, wall_step_id);
        wall_placements.insert(wall.id, (w_placement, start_xy, dir_xy, thickness));
        storey_contained_elements
            .entry(storey_uuid)
            .or_default()
            .push(wall_step_id);
        report.counts.understood += 1;
    }

    // 2. Openings (`IfcOpeningElement` + `IfcRelVoidsElement` + `IfcDoor`/`IfcWindow` + `IfcRelFillsElement`)
    for opening in &doc.building.openings {
        let Some(&(host_wall_step, _, _, wall_thick)) = wall_placements.get(&opening.host) else {
            continue;
        };
        let Some(&host_wall_entity_id) = wall_step_ids.get(&opening.host) else {
            continue;
        };
        let storey_uuid = if storey_placements.contains_key(&opening.storey) {
            opening.storey
        } else {
            fallback_storey_id
        };
        let st_name = storey_names[&storey_uuid].clone();
        let host_wall_pl = host_wall_step;

        let width = opening.width.value.max(0.1);
        let height = opening.height.value.max(0.1);
        let sill = opening.sill.value.max(0.0);

        // Opening placement relative to host wall local frame: (offset, 0, sill)
        let op_origin = sb.pt3(opening.offset, 0.0, sill);
        let op_axis3 = sb.axis2_3d(op_origin, Some(dir_z), Some(dir_x));
        let op_placement = sb.local_placement(Some(host_wall_pl), op_axis3);

        let prof_center = sb.pt2(0.5 * width, 0.0);
        let prof_pos = sb.axis2_2d(prof_center, Some(dir_x_2d));
        let mut w_buf = String::new();
        let mut t_buf = String::new();
        let mut h_buf = String::new();
        format_step_real(&mut w_buf, width);
        format_step_real(&mut t_buf, wall_thick + 0.02);
        format_step_real(&mut h_buf, height);
        let op_prof = sb.add(format!(
            "IFCRECTANGLEPROFILEDEF(.AREA.,'OpeningProfile',#{prof_pos},{w_buf},{t_buf})"
        ));
        let op_solid = sb.add(format!(
            "IFCEXTRUDEDAREASOLID(#{op_prof},#{world_wcs},#{dir_z},{h_buf})"
        ));
        let op_rep = sb.add(format!(
            "IFCSHAPEREPRESENTATION(#{subctx_body},'Body','SweptSolid',(#{op_solid}))"
        ));
        let op_shape = sb.add(format!("IFCPRODUCTDEFINITIONSHAPE($,$,(#{op_rep}))"));

        let open_elem_id = if opening.kind == OpeningKind::Void {
            let pref = preferred_non_pt_id(&opening.refs, &pt_id_set);
            let id = sb.claim_preferred_id(pref);
            let guid = sb.alloc_guid(
                first_ifc_guid(&opening.refs),
                Some(opening.id),
                &format!("void-{}", opening.id),
            );
            sb.put(
                id,
                format!(
                    "IFCOPENINGELEMENT({0},$,{1},$,$,#{op_placement},#{op_shape},$,.OPENING.)",
                    encode_step_string(&guid),
                    encode_step_string(&opening.label)
                ),
            );
            write_source_pset(
                &mut sb,
                source_pset_name,
                id,
                opening.height.source,
                opening.height.confidence,
                None,
            );
            id
        } else {
            let pref_open_ref = opening
                .refs
                .get(1)
                .and_then(parse_ref_handle_id)
                .filter(|id| !pt_id_set.contains(id));
            let id = sb.claim_preferred_id(pref_open_ref);
            let void_guid = sb.alloc_guid(
                opening.void_ifc_guid.as_deref(),
                None,
                &format!("void-for-{}", opening.id),
            );
            sb.put(
                id,
                format!(
                    "IFCOPENINGELEMENT({0},$,{1},$,$,#{op_placement},#{op_shape},$,.OPENING.)",
                    encode_step_string(&void_guid),
                    encode_step_string(&format!("{}_Opening", opening.label))
                ),
            );
            id
        };

        let rel_void_guid = sb.alloc_guid(None, None, &format!("rel-void-{}", opening.id));
        sb.add(format!(
            "IFCRELVOIDSELEMENT({0},$,$,$,#{host_wall_entity_id},#{open_elem_id})",
            encode_step_string(&rel_void_guid)
        ));

        if opening.kind != OpeningKind::Void {
            let pref_fill = preferred_non_pt_id(&opening.refs, &pt_id_set);
            let fill_id = sb.claim_preferred_id(pref_fill);
            let fill_guid = sb.alloc_guid(
                first_ifc_guid(&opening.refs),
                Some(opening.id),
                &format!("fill-{}", opening.id),
            );
            let fill_placement = sb.local_placement(Some(op_placement), world_wcs);

            let mut leaf_t = String::new();
            format_step_real(&mut leaf_t, (wall_thick * 0.3).clamp(0.04, 0.08));
            let leaf_prof = sb.add(format!(
                "IFCRECTANGLEPROFILEDEF(.AREA.,'PanelProfile',#{prof_pos},{w_buf},{leaf_t})"
            ));
            let leaf_solid = sb.add(format!(
                "IFCEXTRUDEDAREASOLID(#{leaf_prof},#{world_wcs},#{dir_z},{h_buf})"
            ));
            let leaf_rep = sb.add(format!(
                "IFCSHAPEREPRESENTATION(#{subctx_body},'Body','SweptSolid',(#{leaf_solid}))"
            ));
            let leaf_shape = sb.add(format!("IFCPRODUCTDEFINITIONSHAPE($,$,(#{leaf_rep}))"));

            match opening.kind {
                OpeningKind::Door => {
                    let op_enum = match opening.swing {
                        Some(Swing::SingleLeft) => ".SINGLE_SWING_LEFT.",
                        Some(Swing::SingleRight) => ".SINGLE_SWING_RIGHT.",
                        Some(Swing::DoubleDoor) => ".DOUBLE_DOOR_SINGLE_SWING.",
                        Some(Swing::SlidingLeft) => ".SLIDING_TO_LEFT.",
                        Some(Swing::SlidingRight) => ".SLIDING_TO_RIGHT.",
                        Some(Swing::Folding) => ".FOLDING_TO_LEFT.",
                        Some(Swing::Revolving) => ".REVOLVING.",
                        Some(Swing::Fixed) => ".FIXED_PANEL.",
                        None => ".NOTDEFINED.",
                    };
                    sb.put(
                        fill_id,
                        format!(
                            "IFCDOOR({0},$,{1},$,$,#{fill_placement},#{leaf_shape},$,{h_buf},{w_buf},.DOOR.,{op_enum},$)",
                            encode_step_string(&fill_guid),
                            encode_step_string(&opening.label)
                        ),
                    );
                    if let Some(ref cw) = opening.clear_width {
                        let mut cw_buf = String::new();
                        format_step_real(&mut cw_buf, cw.value);
                        let p_cw = sb.add(format!(
                            "IFCPROPERTYSINGLEVALUE('ClearWidth',$,IFCPOSITIVELENGTHMEASURE({cw_buf}),$)"
                        ));
                        attach_pset(
                            &mut sb,
                            fill_id,
                            "Pset_DoorCommon",
                            &[p_cw],
                            &format!("pset-doorcommon-{}", opening.id),
                        );
                    }
                }
                OpeningKind::Window => {
                    sb.put(
                        fill_id,
                        format!(
                            "IFCWINDOW({0},$,{1},$,$,#{fill_placement},#{leaf_shape},$,{h_buf},{w_buf},.WINDOW.,.SINGLE_PANEL.,$)",
                            encode_step_string(&fill_guid),
                            encode_step_string(&opening.label)
                        ),
                    );
                }
                OpeningKind::Void => unreachable!(),
            }

            write_source_pset(
                &mut sb,
                source_pset_name,
                fill_id,
                opening.height.source,
                opening.height.confidence,
                None,
            );

            let rel_fill_guid = sb.alloc_guid(None, None, &format!("rel-fill-{}", opening.id));
            sb.add(format!(
                "IFCRELFILLSELEMENT({0},$,$,$,#{open_elem_id},#{fill_id})",
                encode_step_string(&rel_fill_guid)
            ));
            storey_contained_elements
                .entry(storey_uuid)
                .or_default()
                .push(fill_id);
        }

        if opening.height.source == ValueSource::Default {
            record_default_height(
                &mut report,
                opening.id,
                &opening.label,
                match opening.kind {
                    OpeningKind::Door => "door",
                    OpeningKind::Window => "window",
                    OpeningKind::Void => "opening",
                },
                &st_name,
                opening.height.value,
                format!("#{open_elem_id}"),
                "IFCOPENINGELEMENT",
            );
        }
        report.counts.understood += 1;
    }

    // 3. Slabs (`IfcSlab`)
    for slab in &doc.building.slabs {
        let storey_uuid = if storey_placements.contains_key(&slab.storey) {
            slab.storey
        } else {
            fallback_storey_id
        };
        let st_pl = storey_placements[&storey_uuid];
        let pref_id = preferred_non_pt_id(&slab.refs, &pt_id_set);
        let slab_id = sb.claim_preferred_id(pref_id);
        let slab_guid = sb.alloc_guid(
            first_ifc_guid(&slab.refs),
            Some(slab.id),
            &format!("slab-{}", slab.id),
        );

        let outer_pts = {
            let p = curves_to_polygon(&slab.outline);
            if p.len() >= 3 {
                p
            } else {
                vec![[0.0, 0.0], [4.0, 0.0], [4.0, 4.0], [0.0, 4.0]]
            }
        };
        let outer_poly = sb.polyline_2d(&outer_pts, true);
        let prof_id = if slab.holes.is_empty() {
            sb.add(format!(
                "IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,'SlabProfile',#{outer_poly})"
            ))
        } else {
            let mut hole_ids = Vec::new();
            for h in &slab.holes {
                let hp = curves_to_polygon(h);
                if hp.len() >= 3 {
                    hole_ids.push(sb.polyline_2d(&hp, true));
                }
            }
            if hole_ids.is_empty() {
                sb.add(format!(
                    "IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,'SlabProfile',#{outer_poly})"
                ))
            } else {
                sb.add(format!(
                    "IFCARBITRARYPROFILEDEFWITHVOIDS(.AREA.,'SlabProfile',#{outer_poly},({}))",
                    join_refs(&hole_ids)
                ))
            }
        };

        let thickness = slab.thickness.value.max(0.05);
        let sl_origin = sb.pt3(0.0, 0.0, slab.elevation_offset);
        let sl_axis = sb.axis2_3d(sl_origin, Some(dir_z), Some(dir_x));
        let sl_pl = sb.local_placement(Some(st_pl), sl_axis);

        let mut th_buf = String::new();
        format_step_real(&mut th_buf, thickness);
        let solid = sb.add(format!(
            "IFCEXTRUDEDAREASOLID(#{prof_id},#{world_wcs},#{dir_z},{th_buf})"
        ));
        let rep = sb.add(format!(
            "IFCSHAPEREPRESENTATION(#{subctx_body},'Body','SweptSolid',(#{solid}))"
        ));
        let shape = sb.add(format!("IFCPRODUCTDEFINITIONSHAPE($,$,(#{rep}))"));

        sb.put(
            slab_id,
            format!(
                "IFCSLAB({0},$,{1},$,$,#{sl_pl},#{shape},$,.FLOOR.)",
                encode_step_string(&slab_guid),
                encode_step_string(&slab.label)
            ),
        );
        write_source_pset(
            &mut sb,
            source_pset_name,
            slab_id,
            slab.thickness.source,
            slab.thickness.confidence,
            None,
        );
        storey_contained_elements
            .entry(storey_uuid)
            .or_default()
            .push(slab_id);
        report.counts.understood += 1;
    }

    // 4. Roofs (`IfcRoof`)
    for roof in &doc.building.roofs {
        let storey_uuid = if storey_placements.contains_key(&roof.storey) {
            roof.storey
        } else {
            fallback_storey_id
        };
        let st_pl = storey_placements[&storey_uuid];
        let pref_id = preferred_non_pt_id(&roof.refs, &pt_id_set);
        let roof_id = sb.claim_preferred_id(pref_id);
        let roof_guid = sb.alloc_guid(
            first_ifc_guid(&roof.refs),
            Some(roof.id),
            &format!("roof-{}", roof.id),
        );

        let outer_pts = {
            let p = curves_to_polygon(&roof.outline);
            if p.len() >= 3 {
                p
            } else {
                vec![[0.0, 0.0], [4.0, 0.0], [4.0, 4.0], [0.0, 4.0]]
            }
        };
        let outer_poly = sb.polyline_2d(&outer_pts, true);
        let prof_id = sb.add(format!(
            "IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,'RoofProfile',#{outer_poly})"
        ));
        let rf_origin = sb.pt3(0.0, 0.0, roof.base_offset);
        let rf_axis = sb.axis2_3d(rf_origin, Some(dir_z), Some(dir_x));
        let rf_pl = sb.local_placement(Some(st_pl), rf_axis);

        let mut th_buf = String::new();
        format_step_real(&mut th_buf, roof.thickness.value.max(0.1));
        let solid = sb.add(format!(
            "IFCEXTRUDEDAREASOLID(#{prof_id},#{world_wcs},#{dir_z},{th_buf})"
        ));
        let rep = sb.add(format!(
            "IFCSHAPEREPRESENTATION(#{subctx_body},'Body','SweptSolid',(#{solid}))"
        ));
        let shape = sb.add(format!("IFCPRODUCTDEFINITIONSHAPE($,$,(#{rep}))"));

        let form_enum = match roof.form {
            RoofForm::Flat => ".FLAT_ROOF.",
            RoofForm::Shed => ".SHED_ROOF.",
            RoofForm::Gable => ".GABLE_ROOF.",
            RoofForm::Hip => ".HIP_ROOF.",
            RoofForm::Complex => ".FREEFORM.",
        };
        sb.put(
            roof_id,
            format!(
                "IFCROOF({0},$,{1},$,$,#{rf_pl},#{shape},$,{form_enum})",
                encode_step_string(&roof_guid),
                encode_step_string(&roof.label)
            ),
        );
        write_source_pset(
            &mut sb,
            source_pset_name,
            roof_id,
            roof.thickness.source,
            roof.thickness.confidence,
            None,
        );
        storey_contained_elements
            .entry(storey_uuid)
            .or_default()
            .push(roof_id);
        report.counts.understood += 1;
    }

    // 5. Stairs (`IfcStair` + `IfcStairFlight`)
    for stair in &doc.building.stairs {
        let storey_uuid = if storey_placements.contains_key(&stair.storey) {
            stair.storey
        } else {
            fallback_storey_id
        };
        let st_pl = storey_placements[&storey_uuid];
        let st_name = storey_names[&storey_uuid].clone();
        let st_elev = storeys_cow
            .iter()
            .find(|s| s.id == storey_uuid)
            .map(|s| s.elevation.value)
            .unwrap_or(0.0);

        let pref_id = preferred_non_pt_id(&stair.refs, &pt_id_set);
        let stair_id = sb.claim_preferred_id(pref_id);
        let stair_guid = sb.alloc_guid(
            first_ifc_guid(&stair.refs),
            Some(stair.id),
            &format!("stair-{}", stair.id),
        );
        let stair_pl = sb.local_placement(Some(st_pl), world_wcs);

        let predef = if stair.flights.len() > 1 {
            ".TWO_RUN_STAIR."
        } else {
            ".STRAIGHT_RUN_STAIR."
        };
        sb.put(
            stair_id,
            format!(
                "IFCSTAIR({0},$,{1},$,$,#{stair_pl},$,$,{predef})",
                encode_step_string(&stair_guid),
                encode_step_string(&stair.label)
            ),
        );
        write_source_pset(
            &mut sb,
            source_pset_name,
            stair_id,
            stair.riser.source,
            stair.riser.confidence,
            None,
        );

        let mut flight_ids = Vec::new();
        for (f_idx, fl) in stair.flights.iter().enumerate() {
            let fl_guid = sb.alloc_guid(
                fl.ifc_guid.as_deref(),
                None,
                &format!("stair-{}-flight-{}", stair.id, f_idx),
            );
            let dx = fl.end[0] - fl.start[0];
            let dy = fl.end[1] - fl.start[1];
            let run_len = dx.hypot(dy).max(0.5);
            let rise_h = (fl.end[2] - fl.start[2]).abs().max(0.3);
            let fl_origin = sb.pt3(fl.start[0], fl.start[1], fl.start[2] - st_elev);
            let fl_dir = if dx.hypot(dy) > 1e-6 {
                sb.dir3(dx / run_len, dy / run_len, 0.0)
            } else {
                dir_x
            };
            let fl_axis = sb.axis2_3d(fl_origin, Some(dir_z), Some(fl_dir));
            let fl_pl = sb.local_placement(Some(stair_pl), fl_axis);

            let prof_c = sb.pt2(0.5 * run_len, 0.0);
            let prof_pos = sb.axis2_2d(prof_c, Some(dir_x_2d));
            let mut rl_buf = String::new();
            let mut fw_buf = String::new();
            let mut rh_total_buf = String::new();
            let mut riser_buf = String::new();
            let mut tread_buf = String::new();
            format_step_real(&mut rl_buf, run_len);
            format_step_real(&mut fw_buf, fl.width.max(0.8));
            format_step_real(&mut rh_total_buf, rise_h);
            format_step_real(&mut riser_buf, stair.riser.value.max(0.1));
            format_step_real(&mut tread_buf, stair.tread.value.max(0.2));

            let prof = sb.add(format!(
                "IFCRECTANGLEPROFILEDEF(.AREA.,'FlightProfile',#{prof_pos},{rl_buf},{fw_buf})"
            ));
            let solid = sb.add(format!(
                "IFCEXTRUDEDAREASOLID(#{prof},#{world_wcs},#{dir_z},{rh_total_buf})"
            ));
            let rep = sb.add(format!(
                "IFCSHAPEREPRESENTATION(#{subctx_body},'Body','SweptSolid',(#{solid}))"
            ));
            let shape = sb.add(format!("IFCPRODUCTDEFINITIONSHAPE($,$,(#{rep}))"));

            let fid = sb.add(format!(
                "IFCSTAIRFLIGHT({0},$,{1},$,$,#{fl_pl},#{shape},$,{2},{3},{riser_buf},{tread_buf},.STRAIGHT.)",
                encode_step_string(&fl_guid),
                encode_step_string(&format!("{}_F{}", stair.label, f_idx + 1)),
                fl.riser_count.max(1),
                fl.tread_count.max(1)
            ));
            write_source_pset(
                &mut sb,
                source_pset_name,
                fid,
                stair.riser.source,
                stair.riser.confidence,
                None,
            );
            flight_ids.push(fid);
        }

        if !flight_ids.is_empty() {
            let rel_guid = sb.alloc_guid(None, None, &format!("rel-agg-stair-{}", stair.id));
            sb.add(format!(
                "IFCRELAGGREGATES({0},$,'StairFlights',$,#{stair_id},({1}))",
                encode_step_string(&rel_guid),
                join_refs(&flight_ids)
            ));
        }

        if stair.riser.source == ValueSource::Default {
            record_default_height(
                &mut report,
                stair.id,
                &stair.label,
                "stair",
                &st_name,
                stair.riser.value,
                format!("#{stair_id}"),
                "IFCSTAIR",
            );
        }

        storey_contained_elements
            .entry(storey_uuid)
            .or_default()
            .push(stair_id);
        report.counts.understood += 1;
    }

    // 6. Railings (`IfcRailing`)
    for rail in &doc.building.railings {
        let storey_uuid = if storey_placements.contains_key(&rail.storey) {
            rail.storey
        } else {
            fallback_storey_id
        };
        let st_pl = storey_placements[&storey_uuid];
        let st_elev = storeys_cow
            .iter()
            .find(|s| s.id == storey_uuid)
            .map(|s| s.elevation.value)
            .unwrap_or(0.0);

        let pref_id = preferred_non_pt_id(&rail.refs, &pt_id_set);
        let rail_id = sb.claim_preferred_id(pref_id);
        let rail_guid = sb.alloc_guid(
            first_ifc_guid(&rail.refs),
            Some(rail.id),
            &format!("rail-{}", rail.id),
        );

        let p0 = rail.path.first().copied().unwrap_or([0.0, 0.0, st_elev]);
        let p1 = rail.path.last().copied().unwrap_or([1.0, 0.0, st_elev]);
        let dx = p1[0] - p0[0];
        let dy = p1[1] - p0[1];
        let len = dx.hypot(dy).max(0.5);
        let r_origin = sb.pt3(p0[0], p0[1], p0[2] - st_elev);
        let r_dir = if dx.hypot(dy) > 1e-6 {
            sb.dir3(dx / len, dy / len, 0.0)
        } else {
            dir_x
        };
        let r_axis = sb.axis2_3d(r_origin, Some(dir_z), Some(r_dir));
        let r_pl = sb.local_placement(Some(st_pl), r_axis);

        let prof_c = sb.pt2(0.5 * len, 0.0);
        let prof_pos = sb.axis2_2d(prof_c, Some(dir_x_2d));
        let mut l_buf = String::new();
        let mut h_buf = String::new();
        format_step_real(&mut l_buf, len);
        format_step_real(&mut h_buf, rail.height.value.max(0.9));
        let prof = sb.add(format!(
            "IFCRECTANGLEPROFILEDEF(.AREA.,'RailingProfile',#{prof_pos},{l_buf},0.05)"
        ));
        let solid = sb.add(format!(
            "IFCEXTRUDEDAREASOLID(#{prof},#{world_wcs},#{dir_z},{h_buf})"
        ));
        let rep = sb.add(format!(
            "IFCSHAPEREPRESENTATION(#{subctx_body},'Body','SweptSolid',(#{solid}))"
        ));
        let shape = sb.add(format!("IFCPRODUCTDEFINITIONSHAPE($,$,(#{rep}))"));

        sb.put(
            rail_id,
            format!(
                "IFCRAILING({0},$,{1},$,$,#{r_pl},#{shape},$,.GUARDRAIL.)",
                encode_step_string(&rail_guid),
                encode_step_string(&rail.label)
            ),
        );
        write_source_pset(
            &mut sb,
            source_pset_name,
            rail_id,
            rail.height.source,
            rail.height.confidence,
            None,
        );
        storey_contained_elements
            .entry(storey_uuid)
            .or_default()
            .push(rail_id);
        report.counts.understood += 1;
    }

    // 7. Spaces (`IfcSpace` aggregated under `IfcBuildingStorey` + `IfcRelSpaceBoundary`)
    for space in &doc.building.spaces {
        let storey_uuid = if storey_placements.contains_key(&space.storey) {
            space.storey
        } else {
            fallback_storey_id
        };
        let st_pl = storey_placements[&storey_uuid];
        let st_name = storey_names[&storey_uuid].clone();

        let pref_id = preferred_non_pt_id(&space.refs, &pt_id_set);
        let space_id = sb.claim_preferred_id(pref_id);
        let space_guid = sb.alloc_guid(
            first_ifc_guid(&space.refs),
            Some(space.id),
            &format!("space-{}", space.id),
        );
        let sp_pl = sb.local_placement(Some(st_pl), world_wcs);

        let poly_pts = if space.polygon.len() >= 3 {
            space.polygon.clone()
        } else {
            vec![[0.0, 0.0], [3.0, 0.0], [3.0, 3.0], [0.0, 3.0]]
        };
        let poly_id = sb.polyline_2d(&poly_pts, true);
        let prof_id = sb.add(format!(
            "IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,'SpaceProfile',#{poly_id})"
        ));
        let mut ceil_buf = String::new();
        format_step_real(&mut ceil_buf, space.ceiling.value.max(2.0));
        let solid = sb.add(format!(
            "IFCEXTRUDEDAREASOLID(#{prof_id},#{world_wcs},#{dir_z},{ceil_buf})"
        ));
        let rep = sb.add(format!(
            "IFCSHAPEREPRESENTATION(#{subctx_body},'Body','SweptSolid',(#{solid}))"
        ));
        let shape = sb.add(format!("IFCPRODUCTDEFINITIONSHAPE($,$,(#{rep}))"));

        sb.put(
            space_id,
            format!(
                "IFCSPACE({0},$,{1},$,$,#{sp_pl},#{shape},{2},.ELEMENT.,.INTERNAL.,$)",
                encode_step_string(&space_guid),
                encode_step_string(&space.label),
                encode_step_string(&space.name)
            ),
        );

        let p_cat = sb.add(format!(
            "IFCPROPERTYSINGLEVALUE('Category',$,IFCLABEL({}),$)",
            encode_step_string(&space.space_use.value)
        ));
        attach_pset(
            &mut sb,
            space_id,
            "Pset_SpaceCommon",
            &[p_cat],
            &format!("pset-spacecommon-{}", space.id),
        );

        let net_area = space
            .stated_area
            .as_ref()
            .map(|a| a.value)
            .unwrap_or(space.area_m2)
            .max(0.01);
        let mut area_buf = String::new();
        format_step_real(&mut area_buf, net_area);
        let q_area = sb.add(format!("IFCQUANTITYAREA('NetFloorArea',$,$,{area_buf},$)"));
        let qto_guid = sb.alloc_guid(None, None, &format!("qto-space-{}", space.id));
        let qto_id = sb.add(format!(
            "IFCELEMENTQUANTITY({0},$,'Qto_SpaceBaseQuantities',$,$,(#{q_area}))",
            encode_step_string(&qto_guid)
        ));
        let rel_qto_guid = sb.alloc_guid(None, None, &format!("rel-qto-space-{}", space.id));
        sb.add(format!(
            "IFCRELDEFINESBYPROPERTIES({0},$,$,$,(#{space_id}),#{qto_id})",
            encode_step_string(&rel_qto_guid)
        ));

        write_source_pset(
            &mut sb,
            source_pset_name,
            space_id,
            space.ceiling.source,
            space.ceiling.confidence,
            None,
        );

        for (b_idx, bnd) in space.boundary.iter().enumerate() {
            if let Some(&w_step) = wall_step_ids.get(&bnd.wall) {
                let sb_guid = sb.alloc_guid(
                    None,
                    None,
                    &format!("rel-spacebound-{}-{}", space.id, b_idx),
                );
                sb.add(format!(
                    "IFCRELSPACEBOUNDARY({0},$,'1stLevel',$,#{space_id},#{w_step},$,.PHYSICAL.,.INTERNAL.)",
                    encode_step_string(&sb_guid)
                ));
            }
        }

        if space.ceiling.source == ValueSource::Default {
            record_default_height(
                &mut report,
                space.id,
                &space.name,
                "space",
                &st_name,
                space.ceiling.value,
                format!("#{space_id}"),
                "IFCSPACE",
            );
        }

        storey_aggregated_spaces
            .entry(storey_uuid)
            .or_default()
            .push(space_id);
        report.counts.understood += 1;
    }

    // 7b. Fixtures (`IfcFurnishingElement` / `IfcSanitaryTerminal` / `IfcTransportElement` / `IfcColumn` / `IfcBeam`)
    for fixture in &doc.building.fixtures {
        let storey_uuid = if storey_placements.contains_key(&fixture.storey) {
            fixture.storey
        } else {
            fallback_storey_id
        };
        let st_pl = storey_placements[&storey_uuid];
        let st_elev = storeys_cow
            .iter()
            .find(|s| s.id == storey_uuid)
            .map(|s| s.elevation.value)
            .unwrap_or(0.0);

        let pref_id = preferred_non_pt_id(&fixture.refs, &pt_id_set);
        let fix_id = sb.claim_preferred_id(pref_id);
        let fix_guid = sb.alloc_guid(
            first_ifc_guid(&fixture.refs),
            Some(fixture.id),
            &format!("fixture-{}", fixture.id),
        );

        let (sin_r, cos_r) = fixture.rotation_rad.sin_cos();
        let dir_fx = sb.add(format!("IFCDIRECTION(({cos_r:.8},{sin_r:.8},0.))"));
        let z_base = fixture.center[2] - 0.5 * fixture.height.max(0.05) - st_elev;
        let orig_pt = sb.pt3(fixture.center[0], fixture.center[1], z_base);
        let fix_ax = sb.add(format!(
            "IFCAXIS2PLACEMENT3D(#{orig_pt},#{dir_z},#{dir_fx})"
        ));
        let fix_pl = sb.local_placement(Some(st_pl), fix_ax);

        let mut bx = String::new();
        let mut by = String::new();
        let mut bz = String::new();
        format_step_real(&mut bx, fixture.width.max(0.05));
        format_step_real(&mut by, fixture.depth.max(0.05));
        format_step_real(&mut bz, fixture.height.max(0.05));
        let prof_id = sb.add(format!(
            "IFCRECTANGLEPROFILEDEF(.AREA.,'FixtureProf',$,{bx},{by})"
        ));
        let solid = sb.add(format!(
            "IFCEXTRUDEDAREASOLID(#{prof_id},#{world_wcs},#{dir_z},{bz})"
        ));
        let rep = sb.add(format!(
            "IFCSHAPEREPRESENTATION(#{subctx_body},'Body','SweptSolid',(#{solid}))"
        ));
        let shape = sb.add(format!("IFCPRODUCTDEFINITIONSHAPE($,$,(#{rep}))"));

        let g_enc = encode_step_string(&fix_guid);
        let l_enc = encode_step_string(&fixture.label);
        let k_enc = encode_step_string(&fixture.kind);
        let stmt = match fixture.kind.as_str() {
            "column" => format!("IFCCOLUMN({g_enc},$,{l_enc},$,{k_enc},#{fix_pl},#{shape},$,.COLUMN.)"),
            "beam" => format!("IFCBEAM({g_enc},$,{l_enc},$,{k_enc},#{fix_pl},#{shape},$,.BEAM.)"),
            "elevator" => format!(
                "IFCTRANSPORTELEMENT({g_enc},$,{l_enc},$,{k_enc},#{fix_pl},#{shape},$,.ELEVATOR.)"
            ),
            "toilet" => format!(
                "IFCSANITARYTERMINAL({g_enc},$,{l_enc},$,{k_enc},#{fix_pl},#{shape},$,.TOILETPAN.)"
            ),
            "sink" => format!(
                "IFCSANITARYTERMINAL({g_enc},$,{l_enc},$,{k_enc},#{fix_pl},#{shape},$,.WASHHANDBASIN.)"
            ),
            "shower" => format!(
                "IFCSANITARYTERMINAL({g_enc},$,{l_enc},$,{k_enc},#{fix_pl},#{shape},$,.SHOWER.)"
            ),
            "bath" => format!(
                "IFCSANITARYTERMINAL({g_enc},$,{l_enc},$,{k_enc},#{fix_pl},#{shape},$,.BATH.)"
            ),
            _ => format!("IFCFURNITURE({g_enc},$,{l_enc},$,{k_enc},#{fix_pl},#{shape},$,.NOTDEFINED.)"),
        };
        sb.put(fix_id, stmt);
        write_source_pset(
            &mut sb,
            source_pset_name,
            fix_id,
            ValueSource::Import,
            Confidence::High,
            None,
        );
        storey_contained_elements
            .entry(storey_uuid)
            .or_default()
            .push(fix_id);
        report.counts.understood += 1;
    }

    // 8. FreeShapes -> `IfcBuildingElementProxy` with `IfcTriangulatedFaceSet`
    for fshape in &doc.shapes {
        let storey_uuid = fshape
            .storey
            .filter(|s| storey_placements.contains_key(s))
            .unwrap_or(fallback_storey_id);
        let st_pl = storey_placements[&storey_uuid];
        let st_elev = storeys_cow
            .iter()
            .find(|s| s.id == storey_uuid)
            .map(|s| s.elevation.value)
            .unwrap_or(0.0);

        let pref_id = preferred_non_pt_id(&fshape.refs, &pt_id_set);
        let proxy_id = sb.claim_preferred_id(pref_id);
        let proxy_guid = sb.alloc_guid(
            first_ifc_guid(&fshape.refs),
            Some(fshape.id),
            &format!("shape-{}", fshape.id),
        );
        let pr_pl = sb.local_placement(Some(st_pl), world_wcs);

        let shape_rep_opt = if fshape.faces.vertices.len() >= 3 && !fshape.faces.faces.is_empty() {
            let mut pt_strs = Vec::with_capacity(fshape.faces.vertices.len());
            for v in &fshape.faces.vertices {
                let mut bx = String::new();
                let mut by = String::new();
                let mut bz = String::new();
                format_step_real(&mut bx, v[0]);
                format_step_real(&mut by, v[1]);
                format_step_real(&mut bz, v[2] - st_elev);
                pt_strs.push(format!("({bx},{by},{bz})"));
            }
            let pt_list = sb.add(format!("IFCCARTESIANPOINTLIST3D(({}))", pt_strs.join(",")));
            let mut tri_strs = Vec::new();
            for rf in &fshape.faces.faces {
                if rf.outer_loop.len() >= 3 {
                    let i0 = rf.outer_loop[0] + 1;
                    for k in 1..(rf.outer_loop.len() - 1) {
                        let i1 = rf.outer_loop[k] + 1;
                        let i2 = rf.outer_loop[k + 1] + 1;
                        tri_strs.push(format!("({i0},{i1},{i2})"));
                    }
                }
            }
            if !tri_strs.is_empty() {
                let tfs = sb.add(format!(
                    "IFCTRIANGULATEDFACESET(#{pt_list},$,.F.,({}),$)",
                    tri_strs.join(",")
                ));
                let rep = sb.add(format!(
                    "IFCSHAPEREPRESENTATION(#{subctx_body},'Body','Tessellation',(#{tfs}))"
                ));
                Some(sb.add(format!("IFCPRODUCTDEFINITIONSHAPE($,$,(#{rep}))")))
            } else {
                None
            }
        } else {
            None
        };

        let shape_arg = shape_rep_opt
            .map(|id| format!("#{id}"))
            .unwrap_or_else(|| "$".to_string());
        sb.put(
            proxy_id,
            format!(
                "IFCBUILDINGELEMENTPROXY({0},$,{1},$,$,#{pr_pl},{shape_arg},$,.NOTDEFINED.)",
                encode_step_string(&proxy_guid),
                encode_step_string(&fshape.label)
            ),
        );
        write_source_pset(
            &mut sb,
            source_pset_name,
            proxy_id,
            ValueSource::Import,
            Confidence::Medium,
            None,
        );
        storey_contained_elements
            .entry(storey_uuid)
            .or_default()
            .push(proxy_id);
        report.counts.understood += 1;
    }

    // Emit spatial containment (`IfcRelContainedInSpatialStructure`) and space aggregation (`IfcRelAggregates`) per storey
    for st in &storeys_cow {
        let st_step_id = storey_step_ids[&st.id];
        if let Some(elems) = storey_contained_elements.get(&st.id) {
            if !elems.is_empty() {
                let rel_guid = sb.alloc_guid(None, None, &format!("rel-contain-{}", st.id));
                sb.add(format!(
                    "IFCRELCONTAINEDINSPATIALSTRUCTURE({0},$,'StoreyElements',$,({1}),#{st_step_id})",
                    encode_step_string(&rel_guid),
                    join_refs(elems)
                ));
            }
        }
        if let Some(spaces) = storey_aggregated_spaces.get(&st.id) {
            if !spaces.is_empty() {
                let rel_guid = sb.alloc_guid(None, None, &format!("rel-agg-spaces-{}", st.id));
                sb.add(format!(
                    "IFCRELAGGREGATES({0},$,'StoreySpaces',$,#{st_step_id},({1}))",
                    encode_step_string(&rel_guid),
                    join_refs(spaces)
                ));
            }
        }
    }

    // 9. Re-insert preserved pass-through entities (`PassThroughStore`), pruning any references to
    // deleted architectural IDs so the output STEP file is 100% dangling-reference-free!
    if let Some(ref pt) = passthrough {
        let mut valid_all_ids: HashSet<u64> = sb.entities.keys().copied().collect();
        for ent in &pt.entities {
            valid_all_ids.insert(ent.step_id);
        }

        for ent in &pt.entities {
            let mut refs = Vec::new();
            for a in &ent.args {
                a.collect_refs(&mut refs);
            }
            let all_refs_intact = refs.iter().all(|r| valid_all_ids.contains(r));

            if all_refs_intact {
                if let Some(ref raw) = ent.raw_step {
                    sb.entities.insert(ent.step_id, raw.clone());
                } else {
                    let formatted = format_entity_body(&ent.entity_type, &ent.args);
                    sb.put(ent.step_id, formatted);
                }
            } else {
                let sanitized_args: Vec<StepValue> = ent
                    .args
                    .iter()
                    .map(|a| sanitize_dangling_refs(a, &valid_all_ids))
                    .collect();
                let formatted = format_entity_body(&ent.entity_type, &sanitized_args);
                sb.put(ent.step_id, formatted);
            }
            report.counts.kept_opaque += 1;
        }
    }

    // Assemble full ISO-10303-21 STEP file
    let file_name = passthrough
        .as_ref()
        .map(|p| p.file_name.as_str())
        .filter(|s| !s.is_empty())
        .unwrap_or("export.ifc");
    let author = passthrough
        .as_ref()
        .and_then(|p| p.author.first().map(|s| s.as_str()))
        .unwrap_or("");
    let org = passthrough
        .as_ref()
        .and_then(|p| p.organization.first().map(|s| s.as_str()))
        .unwrap_or("");

    let mut out = String::with_capacity(sb.entities.len() * 80 + 512);
    out.push_str("ISO-10303-21;\nHEADER;\n");
    out.push_str("FILE_DESCRIPTION(('ViewDefinition [ReferenceView_V1.2]'),'2;1');\n");
    out.push_str(&format!(
        "FILE_NAME({0},'2026-12-28T00:00:00',({1}),({2}),'{CODEC_NAME} {CODEC_VERSION}','{CODEC_NAME}','');\n",
        encode_step_string(file_name),
        encode_step_string(author),
        encode_step_string(org),
    ));
    out.push_str("FILE_SCHEMA(('IFC4'));\n");
    out.push_str("ENDSEC;\nDATA;\n");
    for stmt in sb.entities.values() {
        out.push_str(stmt);
        out.push('\n');
    }
    out.push_str("ENDSEC;\nEND-ISO-10303-21;\n");

    // Read-back & validate before returning
    let validation = validate_ifc(&out);
    if !validation.valid {
        let summary: Vec<String> = validation
            .errors
            .iter()
            .map(|e| format!("[{}] {}", e.code, e.message_en))
            .collect();
        return Err(IfcError::ValidationFailed(summary.join("; ")));
    }

    Ok(WrittenIfc {
        ifc_step: out,
        report,
    })
}

fn write_source_pset(
    sb: &mut StepBuilder,
    pset_name: &str,
    target_step_id: u64,
    height_source: ValueSource,
    height_confidence: Confidence,
    wall_role: Option<(WallRole, Confidence)>,
) {
    let p_hsrc = sb.add(format!(
        "IFCPROPERTYSINGLEVALUE('HeightSource',$,IFCLABEL({}),$)",
        encode_step_string(height_source.as_str())
    ));
    let p_conf = sb.add(format!(
        "IFCPROPERTYSINGLEVALUE('Confidence',$,IFCLABEL({}),$)",
        encode_step_string(height_confidence.as_str())
    ));
    let mut props = vec![p_hsrc, p_conf];
    if let Some((role, role_conf)) = wall_role {
        props.push(sb.add(format!(
            "IFCPROPERTYSINGLEVALUE('WallRole',$,IFCLABEL({}),$)",
            encode_step_string(role.as_str())
        )));
        props.push(sb.add(format!(
            "IFCPROPERTYSINGLEVALUE('WallRoleConfidence',$,IFCLABEL({}),$)",
            encode_step_string(role_conf.as_str())
        )));
    }
    let seed_slug: String = pset_name
        .chars()
        .filter(|c| c.is_ascii_alphanumeric())
        .map(|c| c.to_ascii_lowercase())
        .collect();
    attach_pset(
        sb,
        target_step_id,
        pset_name,
        &props,
        &format!("pset-{seed_slug}-{target_step_id}"),
    );
}

fn attach_pset(
    sb: &mut StepBuilder,
    target_step_id: u64,
    pset_name: &str,
    prop_ids: &[u64],
    guid_seed: &str,
) {
    let pset_guid = sb.alloc_guid(None, None, guid_seed);
    let pset_id = sb.add(format!(
        "IFCPROPERTYSET({0},$,{1},$,({2}))",
        encode_step_string(&pset_guid),
        encode_step_string(pset_name),
        join_refs(prop_ids)
    ));
    let rel_guid = sb.alloc_guid(None, None, &format!("rel-{guid_seed}"));
    sb.add(format!(
        "IFCRELDEFINESBYPROPERTIES({0},$,$,$,(#{target_step_id}),#{pset_id})",
        encode_step_string(&rel_guid)
    ));
}

#[allow(clippy::too_many_arguments)]
fn record_default_height(
    report: &mut FileReport,
    element_id: Uuid,
    label: &str,
    kind: &str,
    storey_name: &str,
    height_m: f64,
    handle: String,
    entity_type: &str,
) {
    let msg_he = format!(
        "גובה ברירת מחדל ({:.2} מ׳) יוצא עבור {} '{}' בקומה '{}'",
        height_m, kind, label, storey_name
    );
    let msg_en = format!(
        "Default-sourced height ({:.2} m) exported on {} '{}' (storey '{}')",
        height_m, kind, label, storey_name
    );
    report.default_heights.push(DefaultHeightEntry {
        element_id,
        label: label.to_string(),
        kind: kind.to_string(),
        storey_name: storey_name.to_string(),
        height_m,
        message_he: msg_he.clone(),
        message_en: msg_en.clone(),
    });
    report.warnings.push(format!("{msg_he} | {msg_en}"));
    report.items.push(ReportItem {
        status: ReportStatus::Approximated,
        handle,
        entity_type: entity_type.to_string(),
        sheet: Some(storey_name.to_string()),
        message_he: msg_he,
        message_en: msg_en,
    });
    report.counts.approximated += 1;
}

fn wall_local_frame(wall: &Wall) -> ([f64; 2], [f64; 2], f64) {
    if let (Some(first), Some(last)) = (wall.axis.first(), wall.axis.last()) {
        let s = first.start_point();
        let e = last.end_point();
        let dx = e[0] - s[0];
        let dy = e[1] - s[1];
        let chord = dx.hypot(dy);
        let arc_sum: f64 = wall.axis.iter().map(|c| c.length()).sum();
        if chord > 1e-6 {
            return (s, [dx / chord, dy / chord], arc_sum.max(chord));
        }
    }
    ([0.0, 0.0], [1.0, 0.0], 1.0)
}

fn parse_ref_handle_id(r: &EntityRefRecord) -> Option<u64> {
    let h = r.handles.first()?;
    let digits = h.strip_prefix('#').unwrap_or(h);
    digits.parse::<u64>().ok()
}

fn preferred_non_pt_id(refs: &[EntityRefRecord], pt_ids: &HashSet<u64>) -> Option<u64> {
    let id = refs.first().and_then(parse_ref_handle_id)?;
    if pt_ids.contains(&id) {
        None
    } else {
        Some(id)
    }
}

fn first_ifc_guid(refs: &[EntityRefRecord]) -> Option<&str> {
    refs.iter().find_map(|r| r.ifc_guid.as_deref())
}

fn join_refs(ids: &[u64]) -> String {
    let mut s = String::with_capacity(ids.len() * 6);
    for (i, id) in ids.iter().enumerate() {
        if i > 0 {
            s.push(',');
        }
        s.push('#');
        s.push_str(&id.to_string());
    }
    s
}

fn sanitize_dangling_refs(val: &StepValue, valid_ids: &HashSet<u64>) -> StepValue {
    match val {
        StepValue::EntityRef(id) => {
            if valid_ids.contains(id) {
                StepValue::EntityRef(*id)
            } else {
                StepValue::Null
            }
        }
        StepValue::List(items) => {
            let mut out = Vec::with_capacity(items.len());
            for item in items {
                if let StepValue::EntityRef(id) = item {
                    if !valid_ids.contains(id) {
                        continue;
                    }
                }
                out.push(sanitize_dangling_refs(item, valid_ids));
            }
            StepValue::List(out)
        }
        StepValue::Typed { type_name, value } => StepValue::Typed {
            type_name: type_name.clone(),
            value: Box::new(sanitize_dangling_refs(value, valid_ids)),
        },
        other => other.clone(),
    }
}

fn format_entity_body(entity_type: &str, args: &[StepValue]) -> String {
    let mut buf = String::with_capacity(entity_type.len() + args.len() * 8 + 4);
    buf.push_str(entity_type);
    buf.push('(');
    for (i, arg) in args.iter().enumerate() {
        if i > 0 {
            buf.push(',');
        }
        write_step_value(&mut buf, arg);
    }
    buf.push(')');
    buf
}
