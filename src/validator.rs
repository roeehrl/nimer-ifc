//! Structural and architectural IFC validator (`validate_ifc`) per `DESIGN.md` §20.
//!
//! Validates:
//! 1. ISO-10303-21 STEP syntax and unique `#id` definitions.
//! 2. `HEADER` completeness (`FILE_DESCRIPTION`, `FILE_NAME`, `FILE_SCHEMA`) and recognized IFC schema.
//! 3. Zero dangling `#id` references across all entity attributes.
//! 4. 22-character base-64 `IfcGloballyUniqueId` validity (128-bit range) and global uniqueness.
//! 5. Spatial containment tree (`IfcProject -> IfcSite -> IfcBuilding -> IfcBuildingStorey`) & cycle-freedom.
//! 6. Positive extrusion depths and profile dimensions, and in-bounds face set indices.
//! 7. Valid `IfcRelVoidsElement` and `IfcRelFillsElement` host/opening/filler links.

use crate::guid::decompress_guid;
use crate::mapper::{IFC4X3_WARNING_EN, IFC4X3_WARNING_HE};
use crate::step::{is_ifc_root_entity, StepEntity, StepGraph};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum IssueSeverity {
    Error,
    Warning,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ValidationIssue {
    pub severity: IssueSeverity,
    pub code: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub entity_id: Option<u64>,
    pub message_he: String,
    pub message_en: String,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ValidationReport {
    pub valid: bool,
    pub schema: String,
    pub entity_count: usize,
    pub errors: Vec<ValidationIssue>,
    pub warnings: Vec<ValidationIssue>,
}

/// Validate an IFC STEP file string for structural, referential, GUID, geometric,
/// and architectural relationship integrity.
pub fn validate_ifc(step_text: &str) -> ValidationReport {
    let graph = match StepGraph::parse(step_text) {
        Ok(g) => g,
        Err(err) => {
            return ValidationReport {
                valid: false,
                schema: String::new(),
                entity_count: 0,
                errors: vec![ValidationIssue {
                    severity: IssueSeverity::Error,
                    code: "STEP_SYNTAX_ERROR".to_string(),
                    entity_id: None,
                    message_he: format!("שגיאת תחביר בקובץ STEP: {err}"),
                    message_en: format!("STEP syntax error: {err}"),
                }],
                warnings: Vec::new(),
            };
        }
    };

    validate_step_graph(&graph)
}

/// Validate an already-parsed [`StepGraph`].
pub fn validate_step_graph(graph: &StepGraph) -> ValidationReport {
    let mut errors = Vec::new();
    let mut warnings = Vec::new();

    // 1. Duplicate `#id` definitions
    for &dup_id in &graph.duplicate_ids {
        errors.push(ValidationIssue {
            severity: IssueSeverity::Error,
            code: "DUPLICATE_STEP_ID".to_string(),
            entity_id: Some(dup_id),
            message_he: format!("מזהה שורה כפול #{dup_id} במקטע DATA"),
            message_en: format!("Duplicate entity instance #{dup_id} in DATA section"),
        });
    }

    // 2. Header checks
    if !graph.header.has_file_description {
        errors.push(ValidationIssue {
            severity: IssueSeverity::Error,
            code: "MISSING_FILE_DESCRIPTION".to_string(),
            entity_id: None,
            message_he: "חסרה הצהרת FILE_DESCRIPTION בכותרת הקובץ".to_string(),
            message_en: "Missing FILE_DESCRIPTION in HEADER section".to_string(),
        });
    }
    if !graph.header.has_file_name {
        errors.push(ValidationIssue {
            severity: IssueSeverity::Error,
            code: "MISSING_FILE_NAME".to_string(),
            entity_id: None,
            message_he: "חסרה הצהרת FILE_NAME בכותרת הקובץ".to_string(),
            message_en: "Missing FILE_NAME in HEADER section".to_string(),
        });
    }
    let schema = graph.header.primary_schema();
    let schema_raw = graph.header.primary_schema_raw().to_string();
    if !graph.header.has_file_schema || graph.header.schemas.is_empty() {
        errors.push(ValidationIssue {
            severity: IssueSeverity::Error,
            code: "MISSING_FILE_SCHEMA".to_string(),
            entity_id: None,
            message_he: "חסרה הצהרת FILE_SCHEMA בכותרת הקובץ".to_string(),
            message_en: "Missing FILE_SCHEMA in HEADER section".to_string(),
        });
    } else if !schema.is_known_ifc() {
        errors.push(ValidationIssue {
            severity: IssueSeverity::Error,
            code: "UNSUPPORTED_FILE_SCHEMA".to_string(),
            entity_id: None,
            message_he: format!("סכמת קובץ לא מוכרת: '{schema_raw}'"),
            message_en: format!("Unrecognized IFC schema '{schema_raw}'"),
        });
    } else if schema.is_ifc4x3() {
        warnings.push(ValidationIssue {
            severity: IssueSeverity::Warning,
            code: "IFC4X3_EXPERIMENTAL".to_string(),
            entity_id: None,
            message_he: IFC4X3_WARNING_HE.to_string(),
            message_en: IFC4X3_WARNING_EN.to_string(),
        });
    }

    // 3. Dangling `#id` references & 4. `GlobalId` validity + uniqueness
    let mut seen_guids: HashMap<String, u64> = HashMap::new();
    let mut ref_buf = Vec::new();

    for ent in graph.entities.values() {
        if ent.id == 0 {
            errors.push(ValidationIssue {
                severity: IssueSeverity::Error,
                code: "INVALID_ZERO_ID".to_string(),
                entity_id: Some(0),
                message_he: "מזהה #0 אינו חוקי בתקן ISO-10303-21".to_string(),
                message_en: "Entity instance #0 is invalid in ISO-10303-21".to_string(),
            });
        }

        ref_buf.clear();
        for arg in &ent.args {
            arg.collect_refs(&mut ref_buf);
        }
        for &target in &ref_buf {
            if target == 0 || !graph.entities.contains_key(&target) {
                errors.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    code: "DANGLING_ENTITY_REF".to_string(),
                    entity_id: Some(ent.id),
                    message_he: format!(
                        "יישות #{} ({}) מפנה ליישות חסרה #{}",
                        ent.id, ent.entity_type, target
                    ),
                    message_en: format!(
                        "Entity #{} ({}) references missing entity #{}",
                        ent.id, ent.entity_type, target
                    ),
                });
            }
        }

        if is_ifc_root_entity(&ent.entity_type) {
            match ent.arg(0).and_then(|v| v.as_str()) {
                None => {
                    errors.push(ValidationIssue {
                        severity: IssueSeverity::Error,
                        code: "MISSING_GLOBAL_ID".to_string(),
                        entity_id: Some(ent.id),
                        message_he: format!(
                            "חסר מזהה GlobalId ביישות #{} ({})",
                            ent.id, ent.entity_type
                        ),
                        message_en: format!(
                            "Missing GlobalId string on IfcRoot entity #{} ({})",
                            ent.id, ent.entity_type
                        ),
                    });
                }
                Some(guid) => {
                    if let Err(err) = decompress_guid(guid) {
                        errors.push(ValidationIssue {
                            severity: IssueSeverity::Error,
                            code: "INVALID_GLOBAL_ID".to_string(),
                            entity_id: Some(ent.id),
                            message_he: format!(
                                "מזהה GlobalId לא תקין ביישות #{} ({}): '{}'",
                                ent.id, ent.entity_type, guid
                            ),
                            message_en: format!(
                                "Invalid 22-char GlobalId on #{} ({}): {err}",
                                ent.id, ent.entity_type
                            ),
                        });
                    } else if let Some(&first_id) = seen_guids.get(guid) {
                        errors.push(ValidationIssue {
                            severity: IssueSeverity::Error,
                            code: "DUPLICATE_GLOBAL_ID".to_string(),
                            entity_id: Some(ent.id),
                            message_he: format!(
                                "מזהה GlobalId כפול '{}' ביישויות #{} ו־#{}",
                                guid, first_id, ent.id
                            ),
                            message_en: format!(
                                "Duplicate GlobalId '{}' shared by #{} and #{}",
                                guid, first_id, ent.id
                            ),
                        });
                    } else {
                        seen_guids.insert(guid.to_string(), ent.id);
                    }
                }
            }
        }

        // 6. Positive extrusion depths, profile dimensions & face set index bounds
        validate_geometry_entity(graph, ent, &mut errors);
    }

    // 5. Spatial containment tree (`IfcProject -> IfcSite -> IfcBuilding -> IfcBuildingStorey`)
    validate_spatial_tree(graph, &mut errors, &mut warnings);

    // 7. `IfcRelVoidsElement` and `IfcRelFillsElement` integrity
    validate_voids_and_fills(graph, &mut errors, &mut warnings);

    ValidationReport {
        valid: errors.is_empty(),
        schema: schema_raw,
        entity_count: graph.entities.len(),
        errors,
        warnings,
    }
}

fn validate_geometry_entity(
    graph: &StepGraph,
    ent: &StepEntity,
    errors: &mut Vec<ValidationIssue>,
) {
    match ent.entity_type.as_str() {
        "IFCEXTRUDEDAREASOLID" => {
            let depth = ent.arg(3).and_then(|v| v.as_f64()).unwrap_or(0.0);
            if !depth.is_finite() || depth <= 0.0 {
                errors.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    code: "NON_POSITIVE_EXTRUSION_DEPTH".to_string(),
                    entity_id: Some(ent.id),
                    message_he: format!(
                        "עומק משיכה (Extrusion Depth) חייב להיות חיובי ביישות #{} (נמצא {})",
                        ent.id, depth
                    ),
                    message_en: format!(
                        "IfcExtrudedAreaSolid #{} must have positive Depth, got {depth}",
                        ent.id
                    ),
                });
            }
        }
        "IFCRECTANGLEPROFILEDEF" | "IFCROUNDEDRECTANGLEPROFILEDEF" => {
            let xdim = ent.arg(3).and_then(|v| v.as_f64()).unwrap_or(0.0);
            let ydim = ent.arg(4).and_then(|v| v.as_f64()).unwrap_or(0.0);
            if xdim <= 0.0 || ydim <= 0.0 {
                errors.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    code: "NON_POSITIVE_PROFILE_DIM".to_string(),
                    entity_id: Some(ent.id),
                    message_he: format!(
                        "מידות חתך מלבני ביישות #{} חייבות להיות חיוביות ({xdim} x {ydim})",
                        ent.id
                    ),
                    message_en: format!(
                        "Rectangle profile #{} dimensions must be positive ({xdim} x {ydim})",
                        ent.id
                    ),
                });
            }
        }
        "IFCCIRCLEPROFILEDEF" => {
            let r = ent.arg(3).and_then(|v| v.as_f64()).unwrap_or(0.0);
            if r <= 0.0 {
                errors.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    code: "NON_POSITIVE_PROFILE_DIM".to_string(),
                    entity_id: Some(ent.id),
                    message_he: format!(
                        "רדיוס חתך מעגלי ביישות #{} חייב להיות חיובי ({r})",
                        ent.id
                    ),
                    message_en: format!("Circle profile #{} radius must be positive ({r})", ent.id),
                });
            }
        }
        "IFCTRIANGULATEDFACESET" => {
            if let Some(coord_id) = ent.arg(0).and_then(|v| v.as_ref()) {
                if let Some(coord_ent) = graph.get(coord_id) {
                    let pt_count = coord_ent
                        .arg(0)
                        .and_then(|v| v.as_list())
                        .map(|l| l.len())
                        .unwrap_or(0);
                    if let Some(tris) = ent.arg(3).and_then(|v| v.as_list()) {
                        for tri in tris {
                            if let Some(idxs) = tri.as_list() {
                                if idxs.len() != 3 {
                                    errors.push(ValidationIssue {
                                        severity: IssueSeverity::Error,
                                        code: "INVALID_FACE_SET_INDEX".to_string(),
                                        entity_id: Some(ent.id),
                                        message_he: format!(
                                            "משולש ב־IfcTriangulatedFaceSet #{} אינו מכיל 3 קודקודים",
                                            ent.id
                                        ),
                                        message_en: format!(
                                            "Triangle in IfcTriangulatedFaceSet #{} does not have 3 indices",
                                            ent.id
                                        ),
                                    });
                                }
                                for iv in idxs {
                                    let idx = iv.as_i64().unwrap_or(0);
                                    if idx < 1 || (idx as usize) > pt_count {
                                        errors.push(ValidationIssue {
                                            severity: IssueSeverity::Error,
                                            code: "INVALID_FACE_SET_INDEX".to_string(),
                                            entity_id: Some(ent.id),
                                            message_he: format!(
                                                "אינדקס קודקוד {} חורג מטווח הנקודות (1..={}) ביישות #{}",
                                                idx, pt_count, ent.id
                                            ),
                                            message_en: format!(
                                                "CoordIndex {idx} out of bounds (1..={pt_count}) in #{}",
                                                ent.id
                                            ),
                                        });
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        _ => {}
    }
}

fn validate_spatial_tree(
    graph: &StepGraph,
    errors: &mut Vec<ValidationIssue>,
    warnings: &mut Vec<ValidationIssue>,
) {
    let projects: Vec<&StepEntity> = graph.entities_of_type("IFCPROJECT").collect();
    if projects.is_empty() {
        errors.push(ValidationIssue {
            severity: IssueSeverity::Error,
            code: "MISSING_IFCPROJECT".to_string(),
            entity_id: None,
            message_he: "חסרה יישות שורש IfcProject בקובץ".to_string(),
            message_en: "Missing root IfcProject entity in IFC file".to_string(),
        });
        return;
    }
    if projects.len() > 1 {
        errors.push(ValidationIssue {
            severity: IssueSeverity::Error,
            code: "MULTIPLE_IFCPROJECT".to_string(),
            entity_id: Some(projects[1].id),
            message_he: "נמצאו מספר יישויות IfcProject באותו קובץ".to_string(),
            message_en: "Multiple IfcProject entities found in a single IFC file".to_string(),
        });
    }
    let project_id = projects[0].id;

    let mut agg_children: HashMap<u64, Vec<u64>> = HashMap::new();
    let mut agg_parent: HashMap<u64, u64> = HashMap::new();
    for rel in graph.entities_of_type("IFCRELAGGREGATES") {
        let Some(parent_id) = rel.arg(4).and_then(|v| v.as_ref()) else {
            errors.push(ValidationIssue {
                severity: IssueSeverity::Error,
                code: "INVALID_REL_AGGREGATES".to_string(),
                entity_id: Some(rel.id),
                message_he: format!("חסר RelatingObject ב־IfcRelAggregates #{}", rel.id),
                message_en: format!("Missing RelatingObject in IfcRelAggregates #{}", rel.id),
            });
            continue;
        };
        let Some(children) = rel.arg(5).and_then(|v| v.as_ref_list()) else {
            continue;
        };
        for cid in children {
            if cid == parent_id {
                errors.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    code: "SPATIAL_TREE_CYCLE".to_string(),
                    entity_id: Some(rel.id),
                    message_he: format!(
                        "יישות #{cid} מכילה את עצמה ב־IfcRelAggregates #{}",
                        rel.id
                    ),
                    message_en: format!("Self-aggregation cycle on #{cid} in #{}", rel.id),
                });
            }
            agg_parent.insert(cid, parent_id);
            agg_children.entry(parent_id).or_default().push(cid);
        }
    }

    // Traverse decomposition tree from `IfcProject` and detect cycles
    let mut reachable = HashSet::new();
    let mut stack = vec![project_id];
    while let Some(curr) = stack.pop() {
        if !reachable.insert(curr) {
            errors.push(ValidationIssue {
                severity: IssueSeverity::Error,
                code: "SPATIAL_TREE_CYCLE".to_string(),
                entity_id: Some(curr),
                message_he: format!("התגלה מעגל בעץ המבנה המרחבי ביישות #{curr}"),
                message_en: format!("Cycle detected in spatial aggregation tree at #{curr}"),
            });
            break;
        }
        if let Some(kids) = agg_children.get(&curr) {
            for &k in kids {
                stack.push(k);
            }
        }
    }

    let sites: Vec<&StepEntity> = graph.entities_of_type("IFCSITE").collect();
    let buildings: Vec<&StepEntity> = graph.entities_of_type("IFCBUILDING").collect();
    let storeys: Vec<&StepEntity> = graph.entities_of_type("IFCBUILDINGSTOREY").collect();

    if sites.is_empty() {
        warnings.push(ValidationIssue {
            severity: IssueSeverity::Warning,
            code: "MISSING_IFCSITE".to_string(),
            entity_id: None,
            message_he: "לא נמצאה יישות IfcSite בעץ המרחבי".to_string(),
            message_en: "No IfcSite present in spatial hierarchy".to_string(),
        });
    }
    if buildings.is_empty() {
        errors.push(ValidationIssue {
            severity: IssueSeverity::Error,
            code: "MISSING_IFCBUILDING".to_string(),
            entity_id: None,
            message_he: "חסרה יישות IfcBuilding בעץ המרחבי".to_string(),
            message_en: "Missing IfcBuilding in spatial hierarchy".to_string(),
        });
    }
    if storeys.is_empty() {
        warnings.push(ValidationIssue {
            severity: IssueSeverity::Warning,
            code: "MISSING_IFCBUILDINGSTOREY".to_string(),
            entity_id: None,
            message_he: "לא נמצאה יישות IfcBuildingStorey בקובץ".to_string(),
            message_en: "No IfcBuildingStorey present in spatial hierarchy".to_string(),
        });
    }

    for st in &storeys {
        if !reachable.contains(&st.id) {
            errors.push(ValidationIssue {
                severity: IssueSeverity::Error,
                code: "UNATTACHED_STOREY".to_string(),
                entity_id: Some(st.id),
                message_he: format!(
                    "קומה #{} אינה מחוברת לעץ IfcProject דרך IfcRelAggregates",
                    st.id
                ),
                message_en: format!(
                    "IfcBuildingStorey #{} is not reachable from IfcProject via IfcRelAggregates",
                    st.id
                ),
            });
        }
    }
    for b in &buildings {
        if !reachable.contains(&b.id) {
            errors.push(ValidationIssue {
                severity: IssueSeverity::Error,
                code: "UNATTACHED_BUILDING".to_string(),
                entity_id: Some(b.id),
                message_he: format!(
                    "מבנה #{} אינו מחובר לעץ IfcProject דרך IfcRelAggregates",
                    b.id
                ),
                message_en: format!(
                    "IfcBuilding #{} is not reachable from IfcProject via IfcRelAggregates",
                    b.id
                ),
            });
        }
    }

    // Check `IfcRelContainedInSpatialStructure` targets valid spatial elements
    for rel in graph.entities_of_type("IFCRELCONTAINEDINSPATIALSTRUCTURE") {
        let Some(spatial_id) = rel.arg(5).and_then(|v| v.as_ref()) else {
            errors.push(ValidationIssue {
                severity: IssueSeverity::Error,
                code: "INVALID_SPATIAL_CONTAINMENT".to_string(),
                entity_id: Some(rel.id),
                message_he: format!(
                    "חסר RelatingStructure ב־IfcRelContainedInSpatialStructure #{}",
                    rel.id
                ),
                message_en: format!(
                    "Missing RelatingStructure in IfcRelContainedInSpatialStructure #{}",
                    rel.id
                ),
            });
            continue;
        };
        if let Some(sp_ent) = graph.get(spatial_id) {
            if !is_spatial_structure_type(&sp_ent.entity_type) {
                errors.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    code: "INVALID_SPATIAL_CONTAINMENT".to_string(),
                    entity_id: Some(rel.id),
                    message_he: format!(
                        "יישות #{} ({}) אינה מבנה מרחבי תקין עבור IfcRelContainedInSpatialStructure #{}",
                        spatial_id, sp_ent.entity_type, rel.id
                    ),
                    message_en: format!(
                        "RelatingStructure #{} ({}) in #{} is not a spatial structure element",
                        spatial_id, sp_ent.entity_type, rel.id
                    ),
                });
            }
        }
    }
}

fn is_spatial_structure_type(t: &str) -> bool {
    matches!(
        t,
        "IFCSITE"
            | "IFCBUILDING"
            | "IFCBUILDINGSTOREY"
            | "IFCSPACE"
            | "IFCSPATIALZONE"
            | "IFCFACILITY"
            | "IFCFACILITYPART"
            | "IFCBRIDGE"
            | "IFCROAD"
            | "IFCRAILWAY"
    )
}

fn validate_voids_and_fills(
    graph: &StepGraph,
    errors: &mut Vec<ValidationIssue>,
    warnings: &mut Vec<ValidationIssue>,
) {
    let mut voided_openings: HashMap<u64, u64> = HashMap::new();

    for rel in graph.entities_of_type("IFCRELVOIDSELEMENT") {
        let host_id = rel.arg(4).and_then(|v| v.as_ref());
        let open_id = rel.arg(5).and_then(|v| v.as_ref());

        match host_id.and_then(|id| graph.get(id)) {
            Some(host_ent) if is_voidable_building_element(&host_ent.entity_type) => {}
            Some(host_ent) => {
                errors.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    code: "INVALID_REL_VOIDS_HOST".to_string(),
                    entity_id: Some(rel.id),
                    message_he: format!(
                        "קשר פתח #{} מצביע על יישות מארחת שאינה רכיב בניין (#{}, {})",
                        rel.id, host_ent.id, host_ent.entity_type
                    ),
                    message_en: format!(
                        "IfcRelVoidsElement #{} RelatingBuildingElement #{} ({}) is not a building element",
                        rel.id, host_ent.id, host_ent.entity_type
                    ),
                });
            }
            None => {
                errors.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    code: "INVALID_REL_VOIDS_HOST".to_string(),
                    entity_id: Some(rel.id),
                    message_he: format!("חסר רכיב מארח תקין ב־IfcRelVoidsElement #{}", rel.id),
                    message_en: format!(
                        "Missing valid RelatingBuildingElement in IfcRelVoidsElement #{}",
                        rel.id
                    ),
                });
            }
        }

        match open_id.and_then(|id| graph.get(id)) {
            Some(open_ent)
                if matches!(
                    open_ent.entity_type.as_str(),
                    "IFCOPENINGELEMENT" | "IFCOPENINGSTANDARDCASE"
                ) =>
            {
                if let Some(h_id) = host_id {
                    if let Some(prev_host) = voided_openings.insert(open_ent.id, h_id) {
                        if prev_host != h_id {
                            errors.push(ValidationIssue {
                                severity: IssueSeverity::Error,
                                code: "DUPLICATE_OPENING_VOID".to_string(),
                                entity_id: Some(rel.id),
                                message_he: format!(
                                    "פתח #{} חותך שני רכיבים שונים (#{} ו־#{})",
                                    open_ent.id, prev_host, h_id
                                ),
                                message_en: format!(
                                    "IfcOpeningElement #{} voids multiple elements (#{} and #{})",
                                    open_ent.id, prev_host, h_id
                                ),
                            });
                        }
                    }
                }
            }
            Some(open_ent) => {
                errors.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    code: "INVALID_REL_VOIDS_OPENING".to_string(),
                    entity_id: Some(rel.id),
                    message_he: format!(
                        "יישות #{} ({}) ב־IfcRelVoidsElement #{} אינה IfcOpeningElement",
                        open_ent.id, open_ent.entity_type, rel.id
                    ),
                    message_en: format!(
                        "RelatedOpeningElement #{} ({}) in #{} is not an IfcOpeningElement",
                        open_ent.id, open_ent.entity_type, rel.id
                    ),
                });
            }
            None => {
                errors.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    code: "INVALID_REL_VOIDS_OPENING".to_string(),
                    entity_id: Some(rel.id),
                    message_he: format!("חסר פתח תקין ב־IfcRelVoidsElement #{}", rel.id),
                    message_en: format!(
                        "Missing valid RelatedOpeningElement in IfcRelVoidsElement #{}",
                        rel.id
                    ),
                });
            }
        }
    }

    for rel in graph.entities_of_type("IFCRELFILLSELEMENT") {
        let open_id = rel.arg(4).and_then(|v| v.as_ref());
        let fill_id = rel.arg(5).and_then(|v| v.as_ref());

        match open_id.and_then(|id| graph.get(id)) {
            Some(open_ent)
                if matches!(
                    open_ent.entity_type.as_str(),
                    "IFCOPENINGELEMENT" | "IFCOPENINGSTANDARDCASE"
                ) =>
            {
                if !voided_openings.contains_key(&open_ent.id) {
                    warnings.push(ValidationIssue {
                        severity: IssueSeverity::Warning,
                        code: "ORPHAN_FILLED_OPENING".to_string(),
                        entity_id: Some(rel.id),
                        message_he: format!(
                            "פתח #{} מכיל דלת/חלון ב־#{} אך אינו מחובר לקיר מארח דרך IfcRelVoidsElement",
                            open_ent.id, rel.id
                        ),
                        message_en: format!(
                            "IfcOpeningElement #{} filled in #{} does not void any host element via IfcRelVoidsElement",
                            open_ent.id, rel.id
                        ),
                    });
                }
            }
            _ => {
                errors.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    code: "INVALID_REL_FILLS_OPENING".to_string(),
                    entity_id: Some(rel.id),
                    message_he: format!(
                        "יישות הפתח ב־IfcRelFillsElement #{} חסרה או אינה IfcOpeningElement",
                        rel.id
                    ),
                    message_en: format!(
                        "RelatingOpeningElement in IfcRelFillsElement #{} is missing or not an IfcOpeningElement",
                        rel.id
                    ),
                });
            }
        }

        match fill_id.and_then(|id| graph.get(id)) {
            Some(fill_ent)
                if matches!(
                    fill_ent.entity_type.as_str(),
                    "IFCDOOR"
                        | "IFCDOORSTANDARDCASE"
                        | "IFCWINDOW"
                        | "IFCWINDOWSTANDARDCASE"
                        | "IFCBUILDINGELEMENTPROXY"
                ) => {}
            _ => {
                errors.push(ValidationIssue {
                    severity: IssueSeverity::Error,
                    code: "INVALID_REL_FILLS_ELEMENT".to_string(),
                    entity_id: Some(rel.id),
                    message_he: format!(
                        "הרכיב הממלא ב־IfcRelFillsElement #{} חסר או אינו דלת/חלון תקינים",
                        rel.id
                    ),
                    message_en: format!(
                        "RelatedBuildingElement in IfcRelFillsElement #{} is missing or not a valid door/window",
                        rel.id
                    ),
                });
            }
        }
    }
}

fn is_voidable_building_element(t: &str) -> bool {
    matches!(
        t,
        "IFCWALL"
            | "IFCWALLSTANDARDCASE"
            | "IFCWALLELEMENTEDCASE"
            | "IFCSLAB"
            | "IFCSLABSTANDARDCASE"
            | "IFCSLABELEMENTEDCASE"
            | "IFCROOF"
            | "IFCBEAM"
            | "IFCBEAMSTANDARDCASE"
            | "IFCCOLUMN"
            | "IFCCOLUMNSTANDARDCASE"
            | "IFCMEMBER"
            | "IFCPLATE"
            | "IFCCOVERING"
            | "IFCBUILDINGELEMENTPROXY"
    )
}
