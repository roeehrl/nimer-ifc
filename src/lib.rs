//! # `nimer-ifc`
//!
//! Clean-room **IFC2x3, IFC4, and IFC4.3** architectural ISO-10303-21 STEP reader, writer,
//! validator, building mapper, and binary glTF 2.0 (`.glb`) tessellator in Rust and WebAssembly.
//!
//! Licensed under **Apache-2.0** with zero copyleft dependencies.

pub mod error;
pub mod geometry;
pub mod glb;
pub mod guid;
pub mod mapper;
pub mod model;
pub mod placement;
pub mod step;
pub mod units;
pub mod validator;
pub mod writer;

#[cfg(feature = "wasm")]
pub mod wasm;

use crate::error::IfcError;
use crate::glb::{build_display_list, build_storey_glbs, mapped_to_glb, StoreyGlb};
use crate::mapper::{map_step_graph, MappedIfc};
use crate::model::{CanonicalDocument, DisplayList, FileReport};
use crate::step::StepGraph;
use crate::units::UnitContext;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use uuid::Uuid;

pub use crate::step::decode_ifc_bytes;
pub use crate::validator::{validate_ifc, ValidationIssue, ValidationReport};
pub use crate::writer::{
    write_ifc, write_ifc_with_options, WriteIfcOptions, WrittenIfc, DEFAULT_SOURCE_PSET_NAME,
};

/// Inspect raw IFC bytes (supports UTF-8, UTF-16 BOM, Windows-1255, ISO-8859-8, and DOS-862).
pub fn inspect_ifc_bytes(bytes: &[u8]) -> Result<IfcInspectSummary, IfcError> {
    inspect_ifc(&decode_ifc_bytes(bytes))
}

/// Read raw IFC bytes (supports UTF-8, UTF-16 BOM, Windows-1255, ISO-8859-8, and DOS-862).
pub fn read_ifc_bytes(bytes: &[u8]) -> Result<ReadIfcOutput, IfcError> {
    read_ifc(&decode_ifc_bytes(bytes))
}

/// Validate raw IFC bytes (supports UTF-8, UTF-16 BOM, Windows-1255, ISO-8859-8, and DOS-862).
pub fn validate_ifc_bytes(bytes: &[u8]) -> ValidationReport {
    validate_ifc(&decode_ifc_bytes(bytes))
}

/// High-level summary returned by [`inspect_ifc`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct IfcInspectSummary {
    pub schema: String,
    pub schema_family: String,
    pub file_name: String,
    pub originating_system: String,
    pub author: Vec<String>,
    pub organization: Vec<String>,
    pub length_unit: String,
    pub length_to_m: f64,
    pub total_entities: usize,
    pub entity_counts: BTreeMap<String, usize>,
    pub warnings: Vec<String>,
}

/// Result returned by [`read_ifc`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReadIfcOutput {
    pub document: CanonicalDocument,
    pub report: FileReport,
}

/// Quickly inspect an IFC STEP file's header, schema, units, and entity counts.
pub fn inspect_ifc(step_text: &str) -> Result<IfcInspectSummary, IfcError> {
    let graph = StepGraph::parse(step_text)?;
    let units = UnitContext::from_graph(&graph);
    let schema = graph.header.primary_schema();
    let raw_schema = if graph.header.primary_schema_raw().is_empty() {
        schema.canonical_label().to_string()
    } else {
        graph.header.primary_schema_raw().to_string()
    };

    let mut counts: BTreeMap<String, usize> = BTreeMap::new();
    for ent in graph.entities.values() {
        *counts.entry(ent.entity_type.clone()).or_insert(0) += 1;
    }

    let mut warnings = Vec::new();
    if schema.is_ifc4x3() {
        warnings.push(format!(
            "{} | {}",
            mapper::IFC4X3_WARNING_HE,
            mapper::IFC4X3_WARNING_EN
        ));
    }

    Ok(IfcInspectSummary {
        schema: raw_schema,
        schema_family: schema.canonical_label().to_string(),
        file_name: graph.header.file_name,
        originating_system: graph.header.originating_system,
        author: graph.header.author,
        organization: graph.header.organization,
        length_unit: units.length_unit_label.to_string(),
        length_to_m: units.length_to_m,
        total_entities: graph.entities.len(),
        entity_counts: counts,
        warnings,
    })
}

/// Parse an IFC2x3, IFC4, or IFC4.3 STEP file into a [`CanonicalDocument`] and [`FileReport`].
pub fn read_ifc(step_text: &str) -> Result<ReadIfcOutput, IfcError> {
    let mapped = read_ifc_with_meshes(step_text)?;
    Ok(ReadIfcOutput {
        document: mapped.document,
        report: mapped.report,
    })
}

/// Parse an IFC STEP file into [`MappedIfc`] (including pre-tessellated per-element 3D meshes).
pub fn read_ifc_with_meshes(step_text: &str) -> Result<MappedIfc, IfcError> {
    let graph = StepGraph::parse(step_text)?;
    Ok(map_step_graph(&graph))
}

/// Convert an IFC STEP file into binary glTF 2.0 (`.glb`) bytes (whole building or single storey).
pub fn ifc_to_glb(step_text: &str, storey_filter: Option<Uuid>) -> Result<Vec<u8>, IfcError> {
    let mapped = read_ifc_with_meshes(step_text)?;
    Ok(mapped_to_glb(&mapped, storey_filter))
}

/// Convert an IFC STEP file into one `.glb` buffer per `IfcBuildingStorey`.
pub fn ifc_to_storey_glbs(step_text: &str) -> Result<Vec<StoreyGlb>, IfcError> {
    let mapped = read_ifc_with_meshes(step_text)?;
    Ok(build_storey_glbs(&mapped.document, Some(&mapped.meshes)))
}

/// Convert an IFC STEP file into a `DisplayList` for `nimer-render`.
pub fn ifc_to_display_list(step_text: &str) -> Result<DisplayList, IfcError> {
    let mapped = read_ifc_with_meshes(step_text)?;
    Ok(build_display_list(&mapped.document, Some(&mapped.meshes)))
}
