//! Canonical Document, Building Model, Pass-Through Graph Store, `FileReport`, and `DisplayList`
//! matching the Nimer engine suite shared JSON contracts.

use crate::step::{HeaderEntry, StepValue};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use uuid::Uuid;

pub const CODEC_NAME: &str = "nimer-ifc";
pub const CODEC_VERSION: &str = env!("CARGO_PKG_VERSION");

// ============================================================================
// FileReport
// ============================================================================

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ReportStatus {
    Understood,
    KeptOpaque,
    Approximated,
    Lost,
}

#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ReportCounts {
    pub understood: usize,
    pub kept_opaque: usize,
    pub approximated: usize,
    pub lost: usize,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReportItem {
    pub status: ReportStatus,
    pub handle: String,
    pub entity_type: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sheet: Option<String>,
    pub message_he: String,
    pub message_en: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DefaultHeightEntry {
    pub element_id: Uuid,
    pub label: String,
    pub kind: String,
    pub storey_name: String,
    pub height_m: f64,
    pub message_he: String,
    pub message_en: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FileReport {
    pub codec: String,
    pub codec_version: String,
    pub format: String,
    pub format_version: String,
    pub operation: String,
    pub counts: ReportCounts,
    pub items: Vec<ReportItem>,
    pub font_substitutions: Vec<String>,
    pub warnings: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub default_heights: Vec<DefaultHeightEntry>,
}

impl FileReport {
    pub fn new(format_version: impl Into<String>, operation: impl Into<String>) -> Self {
        Self {
            codec: CODEC_NAME.to_string(),
            codec_version: CODEC_VERSION.to_string(),
            format: "ifc".to_string(),
            format_version: format_version.into(),
            operation: operation.into(),
            counts: ReportCounts::default(),
            items: Vec::new(),
            font_substitutions: Vec::new(),
            warnings: Vec::new(),
            default_heights: Vec::new(),
        }
    }
}

// ============================================================================
// Provenance, Confidence, References & Locks
// ============================================================================

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ValueSource {
    Drawing,
    Section,
    Note,
    Import,
    Default,
    User,
    Assistant,
}

impl ValueSource {
    pub fn as_str(&self) -> &'static str {
        match self {
            ValueSource::Drawing => "drawing",
            ValueSource::Section => "section",
            ValueSource::Note => "note",
            ValueSource::Import => "import",
            ValueSource::Default => "default",
            ValueSource::User => "user",
            ValueSource::Assistant => "assistant",
        }
    }

    pub fn from_label(s: &str) -> Self {
        match s.trim().to_ascii_lowercase().as_str() {
            "drawing" => ValueSource::Drawing,
            "section" => ValueSource::Section,
            "note" => ValueSource::Note,
            "import" => ValueSource::Import,
            "default" => ValueSource::Default,
            "user" => ValueSource::User,
            "assistant" => ValueSource::Assistant,
            _ => ValueSource::Import,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Confidence {
    High,
    Medium,
    Low,
}

impl Confidence {
    pub fn as_str(&self) -> &'static str {
        match self {
            Confidence::High => "high",
            Confidence::Medium => "medium",
            Confidence::Low => "low",
        }
    }

    pub fn from_label(s: &str) -> Self {
        match s.trim().to_ascii_lowercase().as_str() {
            "high" => Confidence::High,
            "medium" => Confidence::Medium,
            "low" => Confidence::Low,
            _ => Confidence::Medium,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Confirmation {
    pub by: String,
    pub at: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Val<T> {
    pub value: T,
    pub source: ValueSource,
    pub confidence: Confidence,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub basis: Vec<EntityRefRecord>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub reasons: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub confirmed: Option<Confirmation>,
}

impl<T> Val<T> {
    pub fn new(value: T, source: ValueSource, confidence: Confidence) -> Self {
        Self {
            value,
            source,
            confidence,
            basis: Vec::new(),
            reasons: Vec::new(),
            confirmed: None,
        }
    }

    pub fn with_reason(mut self, reason: impl Into<String>) -> Self {
        self.reasons.push(reason.into());
        self
    }

    pub fn imported(value: T) -> Self {
        Self::new(value, ValueSource::Import, Confidence::High)
    }

    pub fn defaulted(value: T, reason: impl Into<String>) -> Self {
        Self::new(value, ValueSource::Default, Confidence::Low).with_reason(reason)
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct EntityRefRecord {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub file_version: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sheet: Option<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub handles: Vec<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ifc_guid: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub external_pid: Option<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pdf_paths: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub outline: Vec<[f64; 2]>,
}

impl EntityRefRecord {
    pub fn from_ifc(step_id: u64, ifc_guid: Option<String>) -> Self {
        Self {
            handles: vec![format!("#{step_id}")],
            ifc_guid,
            ..Self::default()
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LockReason {
    ProtectedRoom,
    Shaft,
    Core,
    LoadBearing,
    Facade,
    Boundary,
    Xref,
    Foreign,
    Person,
    StudioRule,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct UnlockRecord {
    pub by: String,
    pub at: String,
    pub reason: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Lock {
    pub why: LockReason,
    pub source: ValueSource,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub unlocked: Option<UnlockRecord>,
}

// ============================================================================
// Exact 2D Curves & 3D Shapes
// ============================================================================

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Curve2 {
    Line {
        start: [f64; 2],
        end: [f64; 2],
    },
    Arc {
        center: [f64; 2],
        radius: f64,
        start_angle_rad: f64,
        end_angle_rad: f64,
        ccw: bool,
    },
}

impl Curve2 {
    pub fn start_point(&self) -> [f64; 2] {
        match self {
            Curve2::Line { start, .. } => *start,
            Curve2::Arc {
                center,
                radius,
                start_angle_rad,
                ..
            } => [
                center[0] + radius * start_angle_rad.cos(),
                center[1] + radius * start_angle_rad.sin(),
            ],
        }
    }

    pub fn end_point(&self) -> [f64; 2] {
        match self {
            Curve2::Line { end, .. } => *end,
            Curve2::Arc {
                center,
                radius,
                end_angle_rad,
                ..
            } => [
                center[0] + radius * end_angle_rad.cos(),
                center[1] + radius * end_angle_rad.sin(),
            ],
        }
    }

    pub fn length(&self) -> f64 {
        match self {
            Curve2::Line { start, end } => {
                let dx = end[0] - start[0];
                let dy = end[1] - start[1];
                (dx * dx + dy * dy).sqrt()
            }
            Curve2::Arc {
                radius,
                start_angle_rad,
                end_angle_rad,
                ccw,
                ..
            } => {
                let mut sweep = if *ccw {
                    end_angle_rad - start_angle_rad
                } else {
                    start_angle_rad - end_angle_rad
                };
                while sweep < 0.0 {
                    sweep += std::f64::consts::TAU;
                }
                radius.abs() * sweep
            }
        }
    }
}

pub fn polygon_to_curves(points: &[[f64; 2]]) -> Vec<Curve2> {
    if points.len() < 2 {
        return Vec::new();
    }
    let mut curves = Vec::with_capacity(points.len());
    for i in 0..points.len() {
        let a = points[i];
        let b = points[(i + 1) % points.len()];
        if (a[0] - b[0]).hypot(a[1] - b[1]) > 1e-7 {
            curves.push(Curve2::Line { start: a, end: b });
        }
    }
    curves
}

pub fn curves_to_polygon(curves: &[Curve2]) -> Vec<[f64; 2]> {
    let mut pts = Vec::new();
    for c in curves {
        match c {
            Curve2::Line { start, .. } => pts.push(*start),
            Curve2::Arc {
                center,
                radius,
                start_angle_rad,
                end_angle_rad,
                ccw,
            } => {
                let steps = 12usize;
                let mut sweep = if *ccw {
                    end_angle_rad - start_angle_rad
                } else {
                    start_angle_rad - end_angle_rad
                };
                while sweep < 0.0 {
                    sweep += std::f64::consts::TAU;
                }
                for s in 0..steps {
                    let t = (s as f64) / (steps as f64);
                    let ang = if *ccw {
                        start_angle_rad + t * sweep
                    } else {
                        start_angle_rad - t * sweep
                    };
                    pts.push([
                        center[0] + radius * ang.cos(),
                        center[1] + radius * ang.sin(),
                    ]);
                }
            }
        }
    }
    pts
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct RadialFace {
    pub outer_loop: Vec<u32>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub hole_loops: Vec<Vec<u32>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub material: Option<String>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct FaceSet {
    pub vertices: Vec<[f64; 3]>,
    pub edges: Vec<[u32; 2]>,
    pub faces: Vec<RadialFace>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FreeShape {
    pub id: Uuid,
    pub label: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub storey: Option<Uuid>,
    pub ifc_class: String,
    pub faces: FaceSet,
    pub refs: Vec<EntityRefRecord>,
    pub lock: Option<Lock>,
}

// ============================================================================
// Building Elements
// ============================================================================

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct BilingualText {
    pub he: String,
    pub en: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Transform2 {
    pub origin: [f64; 2],
    pub rotation_rad: f64,
    pub scale: f64,
}

impl Default for Transform2 {
    fn default() -> Self {
        Self {
            origin: [0.0, 0.0],
            rotation_rad: 0.0,
            scale: 1.0,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Storey {
    pub id: Uuid,
    pub name: BilingualText,
    pub order: i32,
    pub elevation: Val<f64>,
    pub floor_to_floor: Val<f64>,
    pub plan_transform: Transform2,
    pub heights_confirmed: bool,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub refs: Vec<EntityRefRecord>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WallRole {
    Partition,
    LoadBearing,
    ShaftOrCore,
    ProtectedRoom,
    Curtain,
    Unknown,
}

impl WallRole {
    pub fn as_str(&self) -> &'static str {
        match self {
            WallRole::Partition => "partition",
            WallRole::LoadBearing => "load_bearing",
            WallRole::ShaftOrCore => "shaft_or_core",
            WallRole::ProtectedRoom => "protected_room",
            WallRole::Curtain => "curtain",
            WallRole::Unknown => "unknown",
        }
    }

    pub fn from_label(s: &str) -> Self {
        match s.trim().to_ascii_lowercase().as_str() {
            "partition" => WallRole::Partition,
            "load_bearing" => WallRole::LoadBearing,
            "shaft_or_core" => WallRole::ShaftOrCore,
            "protected_room" => WallRole::ProtectedRoom,
            "curtain" => WallRole::Curtain,
            _ => WallRole::Unknown,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum JoinEnd {
    Start,
    End,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum JoinKind {
    L,
    T,
    X,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WallJoin {
    pub at: JoinEnd,
    pub wall: Uuid,
    pub kind: JoinKind,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Wall {
    pub id: Uuid,
    pub label: String,
    pub storey: Uuid,
    pub axis: Vec<Curve2>,
    pub thickness: Val<f64>,
    pub base: Val<f64>,
    pub height: Val<f64>,
    pub exterior: Val<bool>,
    pub role: Val<WallRole>,
    pub joins: Vec<WallJoin>,
    pub refs: Vec<EntityRefRecord>,
    pub lock: Option<Lock>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum OpeningKind {
    Door,
    Window,
    Void,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Swing {
    SingleLeft,
    SingleRight,
    DoubleDoor,
    SlidingLeft,
    SlidingRight,
    Folding,
    Revolving,
    Fixed,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Opening {
    pub id: Uuid,
    pub label: String,
    pub storey: Uuid,
    pub host: Uuid,
    /// Distance (in metres) along the host wall's axis to the opening start/center.
    pub offset: f64,
    pub kind: OpeningKind,
    /// Nominal overall width (`OverallWidth` in IFC).
    pub width: Val<f64>,
    /// Clear passage width — populated ONLY when explicit evidence (`Pset_DoorCommon.ClearWidth` etc.) exists;
    /// otherwise `None` (`null` in JSON), strictly distinct from `width`.
    pub clear_width: Option<Val<f64>>,
    pub height: Val<f64>,
    pub sill: Val<f64>,
    pub swing: Option<Swing>,
    /// Optional separate `GlobalId` for the `IfcOpeningElement` distinct from the hosted `IfcDoor`/`IfcWindow`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub void_ifc_guid: Option<String>,
    pub refs: Vec<EntityRefRecord>,
    pub lock: Option<Lock>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Slab {
    pub id: Uuid,
    pub label: String,
    pub storey: Uuid,
    pub outline: Vec<Curve2>,
    pub thickness: Val<f64>,
    pub holes: Vec<Vec<Curve2>>,
    #[serde(default)]
    pub elevation_offset: f64,
    pub refs: Vec<EntityRefRecord>,
    pub lock: Option<Lock>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RoofForm {
    Flat,
    Shed,
    Gable,
    Hip,
    Complex,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Roof {
    pub id: Uuid,
    pub label: String,
    pub storey: Uuid,
    pub outline: Vec<Curve2>,
    pub form: RoofForm,
    pub thickness: Val<f64>,
    pub pitch: Option<Val<f64>>,
    pub base_offset: f64,
    pub refs: Vec<EntityRefRecord>,
    pub lock: Option<Lock>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Flight {
    pub start: [f64; 3],
    pub end: [f64; 3],
    pub riser_count: u32,
    pub tread_count: u32,
    pub width: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ifc_guid: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Stair {
    pub id: Uuid,
    pub label: String,
    pub storey: Uuid,
    pub to_storey: Option<Uuid>,
    pub flights: Vec<Flight>,
    pub riser: Val<f64>,
    pub tread: Val<f64>,
    pub width: Val<f64>,
    pub refs: Vec<EntityRefRecord>,
    pub lock: Option<Lock>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Railing {
    pub id: Uuid,
    pub label: String,
    pub storey: Uuid,
    pub path: Vec<[f64; 3]>,
    pub height: Val<f64>,
    pub refs: Vec<EntityRefRecord>,
    pub lock: Option<Lock>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SpaceBoundarySide {
    Left,
    Right,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SpaceWallBoundary {
    pub wall: Uuid,
    pub side: SpaceBoundarySide,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Space {
    pub id: Uuid,
    pub label: String,
    pub storey: Uuid,
    pub name: String,
    pub boundary: Vec<SpaceWallBoundary>,
    pub polygon: Vec<[f64; 2]>,
    pub area_m2: f64,
    #[serde(rename = "use")]
    pub space_use: Val<String>,
    pub ceiling: Val<f64>,
    pub stated_area: Option<Val<f64>>,
    pub refs: Vec<EntityRefRecord>,
    pub lock: Option<Lock>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Fixture {
    pub id: Uuid,
    pub label: String,
    pub storey: Uuid,
    pub kind: String,
    pub center: [f64; 3],
    pub width: f64,
    pub depth: f64,
    pub height: f64,
    pub rotation_rad: f64,
    /// Height of fixture bottom (`z_min`) relative to its host storey elevation (metres).
    #[serde(default)]
    pub sill_m: f64,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub refs: Vec<EntityRefRecord>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lock: Option<Lock>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Building {
    pub project_name: String,
    pub site_name: String,
    pub building_name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub project_ifc_guid: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub site_ifc_guid: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub building_ifc_guid: Option<String>,
    pub storeys: Vec<Storey>,
    pub walls: Vec<Wall>,
    pub openings: Vec<Opening>,
    pub slabs: Vec<Slab>,
    pub roofs: Vec<Roof>,
    pub stairs: Vec<Stair>,
    #[serde(default)]
    pub railings: Vec<Railing>,
    pub spaces: Vec<Space>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub fixtures: Vec<Fixture>,
}

// ============================================================================
// Pass-Through Entity Preservation (`ifc_passthrough` in `CanonicalDocument.ext`)
// ============================================================================

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PassThroughEntity {
    pub step_id: u64,
    pub entity_type: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub global_id: Option<String>,
    pub args: Vec<StepValue>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub raw_step: Option<String>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct PassThroughStore {
    pub original_schema: String,
    pub file_name: String,
    pub author: Vec<String>,
    pub organization: Vec<String>,
    pub originating_system: String,
    pub extra_header: Vec<HeaderEntry>,
    /// Non-architectural STEP entities (MEP, structural reinforcement, custom property sets,
    /// owner history, support nodes referenced by them) preserved intact with `#id` and `GlobalId`.
    pub entities: Vec<PassThroughEntity>,
}

// ============================================================================
// CanonicalDocument
// ============================================================================

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Layer {
    pub id: String,
    pub name: String,
    pub color_rgba: [u8; 4],
    pub line_weight_mm: f64,
    pub linetype: String,
    pub visible: bool,
    pub locked: bool,
    pub frozen: bool,
    pub plottable: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CanonicalDocument {
    pub schema_version: u32,
    pub engine_version: String,
    pub units: String,
    pub survey_offset: [f64; 3],
    pub tolerance_m: f64,
    pub layers: Vec<Layer>,
    pub drafting: Vec<serde_json::Value>,
    pub shapes: Vec<FreeShape>,
    pub definitions: Vec<serde_json::Value>,
    pub instances: Vec<serde_json::Value>,
    pub building: Building,
    #[serde(default)]
    pub ext: BTreeMap<String, serde_json::Value>,
}

impl Default for CanonicalDocument {
    fn default() -> Self {
        Self {
            schema_version: 1,
            engine_version: CODEC_VERSION.to_string(),
            units: "m".to_string(),
            survey_offset: [0.0, 0.0, 0.0],
            tolerance_m: 0.001,
            layers: Vec::new(),
            drafting: Vec::new(),
            shapes: Vec::new(),
            definitions: Vec::new(),
            instances: Vec::new(),
            building: Building::default(),
            ext: BTreeMap::new(),
        }
    }
}

impl CanonicalDocument {
    pub const IFC_PASSTHROUGH_KEY: &'static str = "ifc_passthrough";

    pub fn set_passthrough(&mut self, store: &PassThroughStore) {
        if let Ok(val) = serde_json::to_value(store) {
            self.ext.insert(Self::IFC_PASSTHROUGH_KEY.to_string(), val);
        }
    }

    pub fn get_passthrough(&self) -> Option<PassThroughStore> {
        self.ext
            .get(Self::IFC_PASSTHROUGH_KEY)
            .and_then(|v| serde_json::from_value(v.clone()).ok())
    }
}

// ============================================================================
// 3D Triangle Mesh & DisplayList
// ============================================================================

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Mesh3D {
    pub positions: Vec<[f64; 3]>,
    pub normals: Vec<[f64; 3]>,
    pub indices: Vec<[u32; 3]>,
    pub edges: Vec<[u32; 2]>,
}

impl Mesh3D {
    pub fn is_empty(&self) -> bool {
        self.indices.is_empty() || self.positions.is_empty()
    }

    pub fn append(&mut self, other: &Mesh3D) {
        if other.is_empty() {
            return;
        }
        let base = self.positions.len() as u32;
        self.positions.extend_from_slice(&other.positions);
        self.normals.extend_from_slice(&other.normals);
        for tri in &other.indices {
            self.indices
                .push([tri[0] + base, tri[1] + base, tri[2] + base]);
        }
        for edge in &other.edges {
            self.edges.push([edge[0] + base, edge[1] + base]);
        }
    }

    pub fn bbox(&self) -> Option<([f64; 3], [f64; 3])> {
        let first = self.positions.first()?;
        let mut min = *first;
        let mut max = *first;
        for p in &self.positions[1..] {
            for axis in 0..3 {
                if p[axis] < min[axis] {
                    min[axis] = p[axis];
                }
                if p[axis] > max[axis] {
                    max[axis] = p[axis];
                }
            }
        }
        Some((min, max))
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Bounds3D {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

impl Default for Bounds3D {
    fn default() -> Self {
        Self {
            min: [0.0, 0.0, 0.0],
            max: [0.0, 0.0, 0.0],
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct DisplayBatch2D {
    pub layer_id: String,
    pub lines_xy: Vec<f32>,
    pub line_colors: Vec<u8>,
    pub line_widths: Vec<f32>,
    pub pick_ids: Vec<u32>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct DisplayBatch3D {
    pub storey_id: Option<Uuid>,
    pub material_id: String,
    pub positions_f32: Vec<f32>,
    pub normals_f32: Vec<f32>,
    pub uvs_f32: Vec<f32>,
    pub indices_u32: Vec<u32>,
    pub edge_indices_u32: Vec<u32>,
    pub pick_ids_u32: Vec<u32>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DisplayElement {
    pub pick_id: u32,
    pub entity_id: Uuid,
    pub label: String,
    pub kind: String,
    pub storey_id: Option<Uuid>,
    pub bbox: Bounds3D,
    pub source: ValueSource,
    pub locked: bool,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct DisplayList {
    pub version_hash: String,
    pub bounds: Bounds3D,
    pub batches_2d: Vec<DisplayBatch2D>,
    pub batches_3d: Vec<DisplayBatch3D>,
    pub elements: Vec<DisplayElement>,
}
