# `nimer-ifc` Architecture

This document details the internal pipeline, data structures, geometric algorithms, and round-trip preservation invariants of `nimer-ifc`.

---

## 1. Module Overview

| Module | Responsibility |
| --- | --- |
| `src/step.rs` | Zero-copy cursor lexer, recursive-descent ISO-10303-21 parser, `\X2\...\X0\` UTF-16BE string decoder/encoder, and `StepGraph` lossless entity store |
| `src/guid.rs` | 22-character base-64 `IfcGloballyUniqueId` <-> 128-bit `Uuid` codec and deterministic UUIDv5 derivation |
| `src/units.rs` | `IfcUnitAssignment` (`IfcSIUnit`, `IfcConversionBasedUnit`, `IfcMeasureWithUnit`) resolution to canonical SI metres, square metres, cubic metres, and radians |
| `src/placement.rs` | Double-precision 4x4 affine matrices (`Mat4`), cycle-guarded `IfcLocalPlacement` chains, ISO 10303-42 `build_axes_3d`, `IfcCartesianTransformationOperator3D`, and `survey_offset` extraction |
| `src/geometry.rs` | 2D curve & profile evaluation, hole-bridging ear-clipping triangulator, 3D solid/surface tessellation, 3D Sutherland-Hodgman half-space clipping, and parametric wall voiding |
| `src/model.rs` | Shared `CanonicalDocument`, `Building`, `Val<T>` provenance wrapper, `FileReport`, `PassThroughStore`, `Mesh3D`, and `DisplayList` |
| `src/mapper.rs` | Architectural semantic mapping (`StepGraph` -> `CanonicalDocument` + `FileReport` + `PassThroughStore` + per-element `Mesh3D` map) |
| `src/writer.rs` | Clean-room `IFC4` Reference View STEP exporter with configurable provenance property set (`Pset_SourceProvenance` default), default-height reporting, pass-through merging, dangling-ref sanitization, and read-back validation |
| `src/validator.rs` | Structural and architectural validator (`validate_ifc`) enforcing 7 families of STEP & IFC invariants |
| `src/glb.rs` | Binary glTF 2.0 (`.glb`) writer (Z-up -> Y-up in one place) and `DisplayList` batch compiler |
| `src/wasm.rs` | Coarse `wasm-bindgen` exports for zero-round-trip browser worker execution |

---

## 2. Zero-Copy ISO-10303-21 Lexer & UTF-16BE String Codec

### Statement Slicing
`StepParser` scans the input `&str` in a single pass with line and column tracking:
- Nested and consecutive `/* ... */` comments are skipped outside string literals.
- For each `#id = ENTITY_NAME(...);` statement in `DATA`, the exact byte range `stmt_start..stmt_end` is captured directly from the input slice into `StepEntity.raw_step`. Untouched pass-through entities can therefore be re-emitted byte-for-byte on export when all referenced `#id`s remain live.

### String Escapes & Hebrew Encoding
ISO-10303-21 uses `''` for escaped single quotes, `\\` for literal backslashes, and backslash-delimited control directives (`\X2\...\X0\`, `\X4\...\X0\`, `\X\HH`, `\P<a>\`, `\S\<c>`, `\N\`). Notably, a directive terminator such as `\X0\` ends with `\` immediately before the closing `'` of `'...'`; `StepParser::parse_string` distinguishes `\\` from directive-closing `\` so strings ending in Hebrew characters (`'\X2\05E105DC05D505DF\X0\'`) lex without ambiguity.

On export, `encode_step_string` groups contiguous non-ASCII codepoints into compact `\X2\HHHH...\X0\` UTF-16BE runs (encoding supplementary plane characters as UTF-16 surrogate pairs), ensuring compatibility across legacy IFC2x3 and modern IFC4/4.3 tools.

---

## 3. `IfcGloballyUniqueId` & Determinism

An `IfcGloballyUniqueId` encodes a 128-bit UUID into 22 base-64 characters over `0-9A-Za-z_$`:
- Character `0` carries bits `127..=126` (`'0'..='3'`; values `'4'..='$'` are rejected by `decompress_guid` as 128-bit overflow).
- Characters `1..=21` carry 6 bits each (`2 + 21 * 6 = 128` bits) in big-endian RFC 4122 byte order.

To guarantee identical output on server and browser (`wasm32-unknown-unknown`) without OS RNG dependencies:
1. Imported elements with a valid unique 22-character `GlobalId` use the exact decompressed `Uuid` as their canonical `id` — compressing back to the identical `GlobalId` on export.
2. Synthetic or helper relationships derive deterministic UUIDv5 values under `NIMER_IFC_NAMESPACE`.

---

## 4. Coordinate System, Units & Georeferencing

1. **Canonical Units**: All building element coordinates, dimensions, areas, and meshes are normalized to SI metres (`f64`) at import using `UnitContext`.
2. **Survey Offset (`survey_offset`)**: Real-world BIM projects are frequently georeferenced hundreds of kilometres from `(0, 0, 0)` (e.g., Israeli Transverse Mercator `EPSG:2039` around `[180_000, 665_000]`). `extract_survey_offset` reads `IfcMapConversion` (IFC4/4.3) or detects large `IfcSite` translations (`> 10 km`), stores the offset in `CanonicalDocument.survey_offset`, and keeps local building coordinates near `(0, 0, 0)` to preserve floating-point and `f32` GPU vertex precision.
3. **Z-up vs. glTF Y-up**: Canonical building coordinates are right-handed Z-up (`+X` east, `+Y` north, `+Z` elevation). Binary `.glb` export converts vertices and normals in a single place via `(x, y, z) -> (x, z, -y)` (`det = +1`), preserving right-handedness and triangle winding without flipping face normals.

---

## 5. Geometry Tessellation & Boolean Half-Space Clipping

- **Hole-Bridging Polygon Triangulation**: `triangulate_polygon_with_holes` enforces CCW winding on outer loops and CW winding on void loops, orders holes by descending maximum `X`, casts `+X` visibility rays to splice each hole into a single simple polygon ring, and triangulates via ear-clipping. This powers `IfcArbitraryProfileDefWithVoids`, `IfcFacetedBrep` faces with inner bounds, `IfcPolygonalFaceSet` with `IfcIndexedPolygonalFaceWithVoids`, and wall elevation faces with window/door cutouts.
- **3D Half-Space Boolean Clipping (`IfcBooleanClippingResult`)**: Per ISO 10303-42 `half_space_solid`, `AgreementFlag = .T.` indicates the `IfcPlane` normal points *away* from the half-space material, whereas `.F.` indicates it points *into* the half-space material. `clip_mesh_by_halfspace` clips triangles in 3D via Sutherland-Hodgman against the retained half-space (scoped to the extruded 2D `PolygonalBoundary` prism for `IfcPolygonalBoundedHalfSpace`) and closes the planar cut cap.

---

## 6. Provenance, `ClearWidth`, and Pass-Through Round-Trips

- **Per-Value Provenance (`Val<T>`)**: Every architectural dimension and classification carries `{ value, source, confidence, basis, reasons }`. `Pset_WallCommon.LoadBearing` and `IsExternal` map to `source: "import", confidence: "high"`. On export, `write_ifc` attaches a configurable provenance property set (defaulting to `Pset_SourceProvenance` with `HeightSource`, `Confidence`, `WallRole`, `WallRoleConfidence`) to every element and lists all `ValueSource::Default` heights in `FileReport.default_heights`.
- **Door `ClearWidth` Separation**: Nominal `IfcDoor.OverallWidth` includes frame/lining tolerances and never proves accessible clear passage width. `Opening.clear_width` is populated *only* when explicit evidence (`Pset_DoorCommon.ClearWidth` or `IfcElementQuantity.ClearWidth`) exists; otherwise it remains `None` (`null`).
- **Pass-Through Graph Closure**: During `read_ifc`, non-architectural root entities (MEP, structural reinforcement, custom property sets, owner history) and their transitive non-architectural support nodes are stored in `PassThroughStore`. During `write_ifc`, preserved `#id`s and architectural `#id` handles are reserved up front so newly generated geometry/property nodes allocate above `max_reserved_id + 1`. If an architectural element was deleted in the canonical model, `sanitize_dangling_refs` prunes references to its removed `#id` from pass-through relationship lists before serialization, ensuring `validate_ifc` passes with zero dangling references.
