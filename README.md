# nimer-ifc

Clean-room **IFC2x3, IFC4, and IFC4.3** architectural ISO-10303-21 STEP reader, writer, validator, canonical building mapper, and binary glTF 2.0 (`.glb`) tessellator in **Rust** and **WebAssembly**.

Part of the **Nimer Open-Source CAD & 3D Engine Suite**, licensed under **Apache-2.0** with zero copyleft (GPL/LGPL) dependencies.

---

## Features

- **Zero-Copy ISO-10303-21 STEP Lexer, Parser & Lossless Graph Store**:
  - Parses `HEADER` (`FILE_DESCRIPTION`, `FILE_NAME`, `FILE_SCHEMA`: `IFC2X3`, `IFC4`, `IFC4X3` / `IFC4X3_ADD2`) and `DATA` (`#id = ENTITY(...)`), including nested block comments, complex entity instances, typed inline values (`IFCLABEL(...)`, `IFCBOOLEAN(.T.)`), and enumerations.
  - Full ISO-10303-21 string escape decoding and encoding, including `\X2\HHHH...\X0\` UTF-16BE Hebrew text (with surrogate pairs), `\X4\...\X0\` UTF-32BE, `\X\HH`, and `\P<a>\` / `\S\` code-page escapes.
  - Flags `IFC4X3` models in `FileReport.warnings` with a bilingual experimental coverage note (`"גרסת IFC 4.3 נתמכת ברמת ניסוי מוקדמת"` / `"IFC 4.3 opened with experimental coverage note"`).
- **Pass-Through Entity Preservation**:
  - Non-architectural STEP entities (MEP ducts/pipes, structural reinforcement bars, custom property sets, owner history) are preserved intact with their original `#id` handles and 22-character `IfcGloballyUniqueId`s across read-modify-write round-trips.
  - Clean-room 22-character base-64 `IfcGloballyUniqueId` <-> 128-bit `Uuid` compressor and decompressor.
- **Architectural Semantic Building Mapper & 3D Mesh Tessellator**:
  - Resolves `IfcUnitAssignment` (`MILLIMETRE`, `CENTIMETRE`, `METRE`, `INCH`, `FOOT`, `YARD`, `DEGREE`, `RADIAN`) into canonical SI metres and radians.
  - Evaluates hierarchical `IfcLocalPlacement` (`IfcAxis2Placement3D` / `2D`) 4x4 double-precision transforms and extracts georeference offsets (`IfcMapConversion` / large `IfcSite` survey coordinates) into `survey_offset` so building geometry remains near `(0, 0, 0)`.
  - Tessellates `IfcExtrudedAreaSolid` (`IfcRectangleProfileDef`, `IfcRectangleHollowProfileDef`, `IfcCircleProfileDef`, `IfcCircleHollowProfileDef`, `IfcEllipseProfileDef`, `IfcIShapeProfileDef`, `IfcArbitraryClosedProfileDef`, `IfcArbitraryProfileDefWithVoids`), `IfcBooleanClippingResult` (`IfcHalfSpaceSolid` & `IfcPolygonalBoundedHalfSpace` 3D planar clipping with cap generation), `IfcFacetedBrep`, `IfcTriangulatedFaceSet`, `IfcPolygonalFaceSet` (with voids), and `IfcMappedItem` instances.
  - Maps `IfcBuildingStorey`, `IfcWall` / `IfcWallStandardCase` (`Pset_WallCommon` `LoadBearing` & `IsExternal` as high-confidence provenance), `IfcOpeningElement` (`IfcRelVoidsElement`) + `IfcDoor` / `IfcWindow` (`IfcRelFillsElement`, keeping `clear_width` strictly separate from nominal `OverallWidth` unless `Pset_DoorCommon.ClearWidth` is explicitly present), `IfcSlab`, `IfcRoof`, `IfcStair` / `IfcStairFlight`, `IfcRailing`, `IfcSpace` (`IfcRelSpaceBoundary`), and `IfcBuildingElementProxy` free shapes.
- **IFC4 Exporter & Built-In Structural/Architectural Validator**:
  - Writes standards-compliant `IFC4` (Reference View) STEP files with a configurable provenance property set (defaulting to `Pset_SourceProvenance` — `HeightSource`, `Confidence`, `WallRole`, `WallRoleConfidence`) on every exported architectural element, and explicitly lists all default-sourced heights in the export `FileReport`.
  - Built-in `validate_ifc` checker verifying STEP syntax, header fields, dangling `#id` references, 22-char `GlobalId` validity and uniqueness, spatial tree connectivity (`IfcProject -> IfcSite -> IfcBuilding -> IfcBuildingStorey`), positive extrusion depths, and valid `IfcRelVoidsElement` / `IfcRelFillsElement` relationships.
  - Every file produced by `write_ifc` is automatically validated before returning.
- **Per-Storey Binary glTF 2.0 (`.glb`) & `DisplayList` Output**:
  - Emits compact binary `.glb` buffers per storey or for the entire building, turning canonical Z-up coordinates into right-handed glTF Y-up coordinates (`[x, z, -y]`) in one place and attaching element metadata in `node.extras`.
- **Native Rust, WebAssembly (`wasm32-unknown-unknown`), and CLI**:
  - Identical deterministic output on servers and inside browser Web Workers (`--features wasm`).

---

## Architecture

```mermaid
flowchart LR
    IFC["IFC2x3 / IFC4 / IFC4.3 STEP"] --> STEP["Zero-Copy STEP Lexer & StepGraph"]
    STEP --> VAL["validate_ifc Validator"]
    STEP --> MAP["Architectural Mapper & Tessellator"]
    MAP --> DOC["CanonicalDocument + FileReport"]
    MAP --> PT["PassThroughStore (#id + GlobalId)"]
    MAP --> GLB["Per-Storey .glb & DisplayList"]
    DOC --> WR["IFC4 STEP Exporter (Pset_SourceProvenance)"]
    PT --> WR
    WR --> VAL
```

See [ARCHITECTURE.md](ARCHITECTURE.md) for data structures, algorithms, and coordinate conventions.

---

## Installation

### Rust Library

```toml
[dependencies]
nimer-ifc = { git = "https://github.com/roeehrl/nimer-ifc" }
```

For WebAssembly builds (`wasm32-unknown-unknown`):

```bash
cargo build --target wasm32-unknown-unknown --features wasm --release
```

### CLI Binary

```bash
cargo build --release
./target/release/nimer-ifc --help
```

---

## Usage

### Rust API

```rust
use nimer_ifc::{ifc_to_storey_glbs, read_ifc, validate_ifc, write_ifc};

fn process_model(step_input: &str) -> Result<(), nimer_ifc::error::IfcError> {
    // 1. Validate input IFC
    let check = validate_ifc(step_input);
    assert!(check.valid, "validation errors: {:?}", check.errors);

    // 2. Read into CanonicalDocument + FileReport
    let parsed = read_ifc(step_input)?;
    println!(
        "Storeys: {}, Walls: {}, Spaces: {}, Kept opaque: {}",
        parsed.document.building.storeys.len(),
        parsed.document.building.walls.len(),
        parsed.document.building.spaces.len(),
        parsed.report.counts.kept_opaque,
    );

    // 3. Generate per-storey binary glTF 2.0 (.glb) buffers
    for storey_glb in ifc_to_storey_glbs(step_input)? {
        println!(
            "Storey {} ({} triangles): {} bytes",
            storey_glb.storey_name_he,
            storey_glb.triangle_count,
            storey_glb.glb_bytes.len()
        );
    }

    // 4. Export back to IFC4 (preserving pass-through entities + Pset_SourceProvenance)
    let exported = write_ifc(&parsed.document)?;
    println!("Exported IFC4 ({} bytes)", exported.ifc_step.len());
    Ok(())
}
```

### Command-Line Interface (`nimer-ifc`)

```bash
# Inspect schema, units, and entity counts
nimer-ifc inspect model.ifc --json

# Read IFC into CanonicalDocument JSON + FileReport
nimer-ifc read model.ifc -o document.json --json

# Export CanonicalDocument JSON to validated IFC4 STEP (customizable provenance Pset name)
nimer-ifc write document.json -o exported.ifc --pset-name Pset_SourceProvenance --report write_report.json --json

# Validate structural & architectural IFC rules (exits non-zero on failure)
nimer-ifc validate exported.ifc --json

# Generate one binary .glb per storey + index.json
nimer-ifc to-glb model.ifc --out-dir ./storey-glbs --json
```

### WebAssembly (`wasm-bindgen`)

When compiled with `--features wasm`, `nimer-ifc` exports coarse boundary functions:

- `wasm_inspect_ifc(ifc_text: &str) -> Result<String, JsValue>`
- `wasm_read_ifc(ifc_text: &str) -> Result<String, JsValue>`
- `wasm_write_ifc(canonical_doc_json: &str, pset_name?: string) -> Result<String, JsValue>`
- `wasm_validate_ifc(ifc_text: &str) -> Result<String, JsValue>`
- `wasm_ifc_to_glb(ifc_text: &str, storey_id: Option<String>) -> Result<Vec<u8>, JsValue>`
- `wasm_ifc_to_display_list(ifc_text: &str) -> Result<String, JsValue>`
- `wasm_compress_guid(uuid_str: &str) -> Result<String, JsValue>`
- `wasm_decompress_guid(ifc_guid: &str) -> Result<String, JsValue>`

---

## Safety & Warranty Notice

`nimer-ifc` is provided **"AS IS"**, without warranty of any kind. It is not licensed architectural, structural, fire-safety, shelter, or building-code compliance software, and its outputs must not be used for construction, permitting, or life-safety decisions without independent verification by a licensed professional. Always keep backup copies of original files and verify exported files in your target software. See [DISCLAIMER.md](DISCLAIMER.md) for details.

## Clean-Room & Licensing Notice

`nimer-ifc` is a 100% clean-room implementation written from the public ISO-10303-21, ISO-10303-42, and buildingSMART IFC2x3 / IFC4 / IFC4.3 specifications. It contains zero code derived from GPL, LGPL, or AGPL projects, and depends solely on permissively licensed (`MIT OR Apache-2.0`) Rust crates (`serde`, `serde_json`, `uuid`, and optional `wasm-bindgen`).

 All test inputs in `tests/` are synthetically generated in code; no customer or unlicensed third-party drawings are stored in this repository.

Licensed under the [Apache License, Version 2.0](LICENSE). See [CONTRIBUTING.md](CONTRIBUTING.md) for the Clean-Room Contributor Agreement.
