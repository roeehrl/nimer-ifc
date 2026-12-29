//! Coarse WebAssembly (`wasm-bindgen`) entry points for in-browser IFC reading,
//! writing, validation, and binary `.glb` generation without server round-trips.

use crate::guid::{compress_uuid, decompress_guid};
use crate::model::CanonicalDocument;
use crate::{
    ifc_to_display_list, ifc_to_glb, inspect_ifc, read_ifc, validate_ifc, write_ifc_with_options,
    WriteIfcOptions,
};
use uuid::Uuid;
use wasm_bindgen::prelude::*;

/// Inspect an IFC STEP file header, schema, units, and entity type histogram (JSON string).
#[wasm_bindgen]
pub fn wasm_inspect_ifc(ifc_text: &str) -> Result<String, JsValue> {
    let summary = inspect_ifc(ifc_text).map_err(|e| JsValue::from_str(&e.to_string()))?;
    serde_json::to_string(&summary).map_err(|e| JsValue::from_str(&e.to_string()))
}

/// Read an IFC2x3, IFC4, or IFC4.3 STEP string and return `{ "document": ..., "report": ... }` JSON.
#[wasm_bindgen]
pub fn wasm_read_ifc(ifc_text: &str) -> Result<String, JsValue> {
    let result = read_ifc(ifc_text).map_err(|e| JsValue::from_str(&e.to_string()))?;
    serde_json::to_string(&result).map_err(|e| JsValue::from_str(&e.to_string()))
}

/// Export a `CanonicalDocument` JSON string into a valid `IFC4` STEP file, returning
/// `{ "ifc": "...", "report": ... }` JSON.
///
/// Pass an optional `pset_name` to customize the exported provenance property set name
/// (defaults to `"Pset_SourceProvenance"`).
#[wasm_bindgen]
pub fn wasm_write_ifc(
    canonical_doc_json: &str,
    pset_name: Option<String>,
) -> Result<String, JsValue> {
    let doc: CanonicalDocument =
        serde_json::from_str(canonical_doc_json).map_err(|e| JsValue::from_str(&e.to_string()))?;
    let opts = match pset_name {
        Some(name) if !name.trim().is_empty() => WriteIfcOptions::with_pset_name(name),
        _ => WriteIfcOptions::default(),
    };
    let written =
        write_ifc_with_options(&doc, &opts).map_err(|e| JsValue::from_str(&e.to_string()))?;
    let payload = serde_json::json!({
        "ifc": written.ifc_step,
        "report": written.report,
    });
    serde_json::to_string(&payload).map_err(|e| JsValue::from_str(&e.to_string()))
}

/// Validate an IFC STEP string and return `ValidationReport` JSON.
#[wasm_bindgen]
pub fn wasm_validate_ifc(ifc_text: &str) -> Result<String, JsValue> {
    let report = validate_ifc(ifc_text);
    serde_json::to_string(&report).map_err(|e| JsValue::from_str(&e.to_string()))
}

/// Convert an IFC STEP string directly to a binary glTF 2.0 `.glb` `Uint8Array` buffer
/// (optionally filtered to a single storey UUID string).
#[wasm_bindgen]
pub fn wasm_ifc_to_glb(ifc_text: &str, storey_id: Option<String>) -> Result<Vec<u8>, JsValue> {
    let filter = match storey_id {
        Some(ref s) if !s.trim().is_empty() => Some(
            Uuid::parse_str(s.trim())
                .map_err(|e| JsValue::from_str(&format!("Invalid UUID: {e}")))?,
        ),
        _ => None,
    };
    ifc_to_glb(ifc_text, filter).map_err(|e| JsValue::from_str(&e.to_string()))
}

/// Compile an IFC STEP string into a `DisplayList` JSON envelope for `nimer-render`.
#[wasm_bindgen]
pub fn wasm_ifc_to_display_list(ifc_text: &str) -> Result<String, JsValue> {
    let dl = ifc_to_display_list(ifc_text).map_err(|e| JsValue::from_str(&e.to_string()))?;
    serde_json::to_string(&dl).map_err(|e| JsValue::from_str(&e.to_string()))
}

/// Compress a standard 36-char UUID string into a 22-char `IfcGloballyUniqueId`.
#[wasm_bindgen]
pub fn wasm_compress_guid(uuid_str: &str) -> Result<String, JsValue> {
    let u = Uuid::parse_str(uuid_str.trim()).map_err(|e| JsValue::from_str(&e.to_string()))?;
    Ok(compress_uuid(&u))
}

/// Decompress a 22-char `IfcGloballyUniqueId` into a hyphenated 36-char UUID string.
#[wasm_bindgen]
pub fn wasm_decompress_guid(ifc_guid: &str) -> Result<String, JsValue> {
    let u = decompress_guid(ifc_guid.trim()).map_err(|e| JsValue::from_str(&e.to_string()))?;
    Ok(u.to_string())
}
