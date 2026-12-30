//! Zero-copy ISO-10303-21 STEP lexer, recursive-descent parser, UTF-16BE string codec,
//! and lossless entity graph store.

use crate::error::IfcError;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Recognized IFC schema family from `FILE_SCHEMA`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum IfcSchema {
    Ifc2x3,
    Ifc4,
    Ifc4x3,
    Other(String),
}

impl IfcSchema {
    pub fn from_name(raw: &str) -> Self {
        let upper = raw.trim().to_ascii_uppercase();
        if upper.starts_with("IFC2X3") || upper.starts_with("IFC2X2") || upper == "IFC2X" {
            IfcSchema::Ifc2x3
        } else if upper.starts_with("IFC4X3") {
            IfcSchema::Ifc4x3
        } else if upper == "IFC4"
            || upper.starts_with("IFC4_")
            || upper.starts_with("IFC4X1")
            || upper.starts_with("IFC4X2")
        {
            IfcSchema::Ifc4
        } else {
            IfcSchema::Other(upper)
        }
    }

    pub fn canonical_label(&self) -> &str {
        match self {
            IfcSchema::Ifc2x3 => "IFC2X3",
            IfcSchema::Ifc4 => "IFC4",
            IfcSchema::Ifc4x3 => "IFC4X3",
            IfcSchema::Other(s) => s.as_str(),
        }
    }

    pub fn is_ifc4x3(&self) -> bool {
        matches!(self, IfcSchema::Ifc4x3)
    }

    pub fn is_known_ifc(&self) -> bool {
        matches!(
            self,
            IfcSchema::Ifc2x3 | IfcSchema::Ifc4 | IfcSchema::Ifc4x3
        )
    }
}

/// Parsed ISO-10303-21 `HEADER` section.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct StepHeader {
    pub description: Vec<String>,
    pub implementation_level: String,
    pub file_name: String,
    pub time_stamp: String,
    pub author: Vec<String>,
    pub organization: Vec<String>,
    pub preprocessor_version: String,
    pub originating_system: String,
    pub authorization: String,
    pub schemas: Vec<String>,
    /// Any extra header statements (`FILE_POPULATION`, `SECTION_LANGUAGE`, etc.) preserved verbatim.
    pub extra_entries: Vec<HeaderEntry>,
    pub has_file_description: bool,
    pub has_file_name: bool,
    pub has_file_schema: bool,
}

impl StepHeader {
    pub fn primary_schema(&self) -> IfcSchema {
        self.schemas
            .first()
            .map(|s| IfcSchema::from_name(s))
            .unwrap_or_else(|| IfcSchema::Other(String::new()))
    }

    pub fn primary_schema_raw(&self) -> &str {
        self.schemas.first().map(|s| s.as_str()).unwrap_or("")
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HeaderEntry {
    pub name: String,
    pub args: Vec<StepValue>,
}

/// A value inside an ISO-10303-21 STEP entity parameter list.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum StepValue {
    /// `$` — unset / optional null attribute
    Null,
    /// `*` — derived attribute in subtype
    Derived,
    /// Signed integer literal (`42`, `-7`)
    Integer(i64),
    /// Floating-point literal (`2800.`, `0.25`, `1.5E-3`)
    Real(f64),
    /// Decoded Unicode string (`'...'` with `\X2\...\X0\` etc. decoded)
    String(String),
    /// Enumeration / boolean / logical literal without dots (`ELEMENT`, `T`, `F`, `U`)
    Enum(String),
    /// Entity instance reference (`#123`)
    EntityRef(u64),
    /// Parenthesized parameter list (`(...)`)
    List(Vec<StepValue>),
    /// Inline typed value such as `IFCLABEL('...')` or `IFCPOSITIVELENGTHMEASURE(3.0)`
    Typed {
        type_name: String,
        value: Box<StepValue>,
    },
}

impl StepValue {
    pub fn unwrap_typed(&self) -> &StepValue {
        match self {
            StepValue::Typed { value, .. } => value.unwrap_typed(),
            other => other,
        }
    }

    pub fn type_name(&self) -> Option<&str> {
        match self {
            StepValue::Typed { type_name, .. } => Some(type_name.as_str()),
            _ => None,
        }
    }

    pub fn as_str(&self) -> Option<&str> {
        match self.unwrap_typed() {
            StepValue::String(s) => Some(s.as_str()),
            _ => None,
        }
    }

    pub fn as_enum(&self) -> Option<&str> {
        match self.unwrap_typed() {
            StepValue::Enum(s) => Some(s.as_str()),
            _ => None,
        }
    }

    pub fn as_bool(&self) -> Option<bool> {
        match self.unwrap_typed() {
            StepValue::Enum(s) => match s.as_str() {
                "T" | "TRUE" => Some(true),
                "F" | "FALSE" => Some(false),
                _ => None,
            },
            _ => None,
        }
    }

    pub fn as_i64(&self) -> Option<i64> {
        match self.unwrap_typed() {
            StepValue::Integer(v) => Some(*v),
            StepValue::Real(v) => Some(*v as i64),
            _ => None,
        }
    }

    pub fn as_f64(&self) -> Option<f64> {
        match self.unwrap_typed() {
            StepValue::Real(v) => Some(*v),
            StepValue::Integer(v) => Some(*v as f64),
            _ => None,
        }
    }

    pub fn as_ref(&self) -> Option<u64> {
        match self.unwrap_typed() {
            StepValue::EntityRef(id) => Some(*id),
            _ => None,
        }
    }

    pub fn as_list(&self) -> Option<&[StepValue]> {
        match self.unwrap_typed() {
            StepValue::List(items) => Some(items.as_slice()),
            _ => None,
        }
    }

    pub fn as_ref_list(&self) -> Option<Vec<u64>> {
        let items = self.as_list()?;
        let mut out = Vec::with_capacity(items.len());
        for item in items {
            out.push(item.as_ref()?);
        }
        Some(out)
    }

    pub fn as_f64_list(&self) -> Option<Vec<f64>> {
        let items = self.as_list()?;
        let mut out = Vec::with_capacity(items.len());
        for item in items {
            out.push(item.as_f64()?);
        }
        Some(out)
    }

    pub fn is_null(&self) -> bool {
        matches!(self.unwrap_typed(), StepValue::Null)
    }

    /// Collect all `#id` references nested anywhere within this parameter value.
    pub fn collect_refs(&self, out: &mut Vec<u64>) {
        match self {
            StepValue::EntityRef(id) => out.push(*id),
            StepValue::List(items) => {
                for item in items {
                    item.collect_refs(out);
                }
            }
            StepValue::Typed { value, .. } => value.collect_refs(out),
            _ => {}
        }
    }
}

/// A parsed entity instance in the STEP `DATA` section (`#id = ENTITY_NAME(...)`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepEntity {
    pub id: u64,
    /// Uppercase canonical entity name (e.g. `"IFCWALL"`, `"IFCRELVOIDSELEMENT"`).
    pub entity_type: String,
    pub args: Vec<StepValue>,
    /// Exact original STEP statement slice (`#id=...;`) captured zero-copy at parse time
    /// for lossless pass-through serialization.
    pub raw_step: Option<String>,
}

impl StepEntity {
    pub fn arg(&self, index: usize) -> Option<&StepValue> {
        self.args.get(index)
    }

    /// If this entity is an `IfcRoot` subtype whose first argument is a string `GlobalId`,
    /// returns it (only when the entity type is known or structurally rooted).
    pub fn global_id(&self) -> Option<&str> {
        if is_ifc_root_entity(&self.entity_type) {
            self.args.first().and_then(|v| v.as_str())
        } else {
            None
        }
    }
}

/// Lossless in-memory ISO-10303-21 entity graph.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct StepGraph {
    pub header: StepHeader,
    pub entities: BTreeMap<u64, StepEntity>,
    /// Duplicate `#id` definitions encountered during parsing (for validation reporting).
    pub duplicate_ids: Vec<u64>,
}

impl StepGraph {
    pub fn parse(input: &str) -> Result<Self, IfcError> {
        let mut parser = StepParser::new(input);
        parser.parse_exchange_file()
    }

    pub fn get(&self, id: u64) -> Option<&StepEntity> {
        self.entities.get(&id)
    }

    pub fn entities_of_type<'a>(
        &'a self,
        entity_type: &'a str,
    ) -> impl Iterator<Item = &'a StepEntity> {
        let target = entity_type.to_ascii_uppercase();
        self.entities
            .values()
            .filter(move |e| e.entity_type == target)
    }

    pub fn max_id(&self) -> u64 {
        self.entities.keys().next_back().copied().unwrap_or(0)
    }
}

/// Check whether an uppercase IFC entity name inherits from `IfcRoot` (meaning `args[0]` is `GlobalId`).
pub fn is_ifc_root_entity(entity_type: &str) -> bool {
    let t = entity_type.trim();
    if !t.starts_with("IFC") {
        return false;
    }
    // Relationships, property definitions, spatial structure, products, types, actors, groups, controls, processes
    if t.starts_with("IFCREL") {
        return true;
    }
    matches!(
        t,
        "IFCPROJECT"
            | "IFCPROJECTLIBRARY"
            | "IFCSITE"
            | "IFCBUILDING"
            | "IFCBUILDINGSTOREY"
            | "IFCSPACE"
            | "IFCZONE"
            | "IFCSPATIALZONE"
            | "IFCFACILITY"
            | "IFCFACILITYPART"
            | "IFCWALL"
            | "IFCWALLSTANDARDCASE"
            | "IFCWALLELEMENTEDCASE"
            | "IFCCURTAINWALL"
            | "IFCOPENINGELEMENT"
            | "IFCOPENINGSTANDARDCASE"
            | "IFCDOOR"
            | "IFCDOORSTANDARDCASE"
            | "IFCDOORSTYLE"
            | "IFCDOORTYPE"
            | "IFCWINDOW"
            | "IFCWINDOWSTANDARDCASE"
            | "IFCWINDOWSTYLE"
            | "IFCWINDOWTYPE"
            | "IFCSLAB"
            | "IFCSLABSTANDARDCASE"
            | "IFCSLABELEMENTEDCASE"
            | "IFCROOF"
            | "IFCSTAIR"
            | "IFCSTAIRFLIGHT"
            | "IFCRAMP"
            | "IFCRAMPFLIGHT"
            | "IFCRAILING"
            | "IFCCOLUMN"
            | "IFCCOLUMNSTANDARDCASE"
            | "IFCBEAM"
            | "IFCBEAMSTANDARDCASE"
            | "IFCMEMBER"
            | "IFCPLATE"
            | "IFCFOOTING"
            | "IFCPILE"
            | "IFCCOVERING"
            | "IFCFURNISHINGELEMENT"
            | "IFCFURNITURE"
            | "IFCFURNITURETYPE"
            | "IFCSYSTEMFURNITUREELEMENT"
            | "IFCSYSTEMFURNITUREELEMENTTYPE"
            | "IFCSANITARYTERMINAL"
            | "IFCSANITARYTERMINALTYPE"
            | "IFCDISCRETEACCESSORY"
            | "IFCDISCRETEACCESSORYTYPE"
            | "IFCTRANSPORTELEMENT"
            | "IFCTRANSPORTELEMENTTYPE"
            | "IFCBUILDINGELEMENTPROXY"
            | "IFCBUILDINGELEMENTPART"
            | "IFCELEMENTASSEMBLY"
            | "IFCGRID"
            | "IFCANNOTATION"
            | "IFCPROPERTYSET"
            | "IFCELEMENTQUANTITY"
            | "IFCDOORLININGPROPERTIES"
            | "IFCDOORPANELPROPERTIES"
            | "IFCWINDOWLININGPROPERTIES"
            | "IFCWINDOWPANELPROPERTIES"
            | "IFCWALLTYPE"
            | "IFCSLABTYPE"
            | "IFCROOFTYPE"
            | "IFCSTAIRTYPE"
            | "IFCSTAIRFLIGHTTYPE"
            | "IFCRAILINGTYPE"
            | "IFCSPACETYPE"
            | "IFCCOLUMNTYPE"
            | "IFCBEAMTYPE"
            | "IFCBUILDINGELEMENTPROXYTYPE"
            | "IFCSYSTEM"
            | "IFCGROUP"
            | "IFCACTOR"
            | "IFCDISTRIBUTIONELEMENT"
            | "IFCDISTRIBUTIONFLOWELEMENT"
            | "IFCDISTRIBUTIONCONTROLELEMENT"
            | "IFCDISTRIBUTIONCHAMBERELEMENT"
            | "IFCDISTRIBUTIONPORT"
            | "IFCFLOWSEGMENT"
            | "IFCFLOWTERMINAL"
            | "IFCFLOWFITTING"
            | "IFCFLOWCONTROLLER"
            | "IFCFLOWMOVINGDEVICE"
            | "IFCFLOWSTORAGEDEVICE"
            | "IFCFLOWTREATMENTDEVICE"
            | "IFCENERGYCONVERSIONDEVICE"
            | "IFCPIPESEGMENT"
            | "IFCDUCTSEGMENT"
            | "IFCCABLECARRIERSEGMENT"
            | "IFCCABLESEGMENT"
            | "IFCREINFORCINGBAR"
            | "IFCREINFORCINGMESH"
            | "IFCTENDON"
            | "IFCSTRUCTURALCURVEMEMBER"
            | "IFCSTRUCTURALSURFACEMEMBER"
            | "IFCSTRUCTURALPOINTCONNECTION"
            | "IFCSTRUCTURALCURVECONNECTION"
            | "IFCSTRUCTURALANALYSISMODEL"
            | "IFCSTRUCTURALLOADGROUP"
    )
}

/// Decode raw IFC STEP bytes into UTF-8 text.
///
/// Supports UTF-8 (with or without BOM), UTF-16LE/BE (with BOM), and legacy 8-bit Israeli
/// STEP files containing raw Windows-1255 (`0xE0..=0xFA`, `0xD7`/`0xD8`), ISO-8859-8, or
/// DOS-862 (`0x80..=0x9A`, `0x9E` -> `±`) bytes inside string literals.
pub fn decode_ifc_bytes(bytes: &[u8]) -> String {
    if bytes.starts_with(&[0xEF, 0xBB, 0xBF]) {
        if let Ok(s) = std::str::from_utf8(&bytes[3..]) {
            return s.to_string();
        }
    }
    if bytes.starts_with(&[0xFF, 0xFE]) {
        let units: Vec<u16> = bytes[2..]
            .chunks_exact(2)
            .map(|c| u16::from_le_bytes([c[0], c[1]]))
            .collect();
        return String::from_utf16_lossy(&units);
    }
    if bytes.starts_with(&[0xFE, 0xFF]) {
        let units: Vec<u16> = bytes[2..]
            .chunks_exact(2)
            .map(|c| u16::from_be_bytes([c[0], c[1]]))
            .collect();
        return String::from_utf16_lossy(&units);
    }
    if let Ok(s) = std::str::from_utf8(bytes) {
        return s.to_string();
    }
    let high_dos = bytes
        .iter()
        .filter(|&&b| (0x80..=0x9A).contains(&b) || b == 0x9E)
        .count();
    let high_1255 = bytes
        .iter()
        .filter(|&&b| (0xE0..=0xFA).contains(&b))
        .count();
    if high_dos > high_1255 && high_dos > 0 {
        bytes.iter().map(|&b| decode_cp862_byte(b)).collect()
    } else {
        bytes.iter().map(|&b| decode_cp1255_byte(b)).collect()
    }
}

fn decode_cp1255_byte(b: u8) -> char {
    match b {
        0x00..=0x7F => b as char,
        0x96 => '\u{2013}',
        0x97 => '\u{2014}',
        0xA4 => '\u{20AA}', // ₪
        0xAA => '\u{00D7}', // ×
        0xBA => '\u{00F7}', // ÷
        0xA0..=0xBF => b as char,
        0xC0..=0xD6 => char::from_u32(0x05B0 + (b - 0xC0) as u32).unwrap_or(' '),
        0xD7 => '\u{05F3}', // ׳
        0xD8 => '\u{05F4}', // ״
        0xE0..=0xFA => char::from_u32(0x05D0 + (b - 0xE0) as u32).unwrap_or('?'),
        0xFD => '\u{200E}',
        0xFE => '\u{200F}',
        _ => b as char,
    }
}

fn decode_cp862_byte(b: u8) -> char {
    match b {
        0x00..=0x7F => b as char,
        0x80..=0x9A => char::from_u32(0x05D0 + (b - 0x80) as u32).unwrap_or('?'),
        0x9E => '\u{00B1}', // ±
        0xF1 => '\u{00B1}',
        0xF8 => '\u{00B0}', // °
        0xFD => '\u{00B2}', // ²
        _ => '\u{FFFD}',
    }
}

fn is_hebrew_letter(ch: char) -> bool {
    ('\u{05D0}'..='\u{05EA}').contains(&ch)
}

fn strip_bidi_and_normalize_hebrew(raw: &str) -> String {
    let cleaned: String = raw
        .chars()
        .filter(|&c| {
            !matches!(
                c,
                '\u{200E}'
                    | '\u{200F}'
                    | '\u{202A}'..='\u{202E}'
                    | '\u{2066}'..='\u{2069}'
                    | '\u{FEFF}'
            )
        })
        .collect();
    if !cleaned.chars().any(is_hebrew_letter) {
        return cleaned;
    }
    // Normalize '' adjacent to Hebrew letters into " (e.g. ממ''ד -> ממ"ד).
    let chars: Vec<char> = cleaned.chars().collect();
    let mut quoted = String::with_capacity(cleaned.len());
    let mut i = 0;
    while i < chars.len() {
        if i + 1 < chars.len() && chars[i] == '\'' && chars[i + 1] == '\'' {
            let prev_heb = i > 0 && is_hebrew_letter(chars[i - 1]);
            let next_heb = i + 2 < chars.len() && is_hebrew_letter(chars[i + 2]);
            if prev_heb || next_heb {
                quoted.push('"');
                i += 2;
                continue;
            }
        }
        quoted.push(chars[i]);
        i += 1;
    }
    // Detect clearly reversed visual-order Hebrew architectural stems (never reversing logical text).
    if looks_visual_hebrew(&quoted) {
        reverse_visual_hebrew(&quoted)
    } else {
        quoted
    }
}

fn looks_visual_hebrew(s: &str) -> bool {
    const REVERSED_STEMS: &[&str] = &[
        "ד\"ממ",
        "ד״ממ",
        "ק\"ממ",
        "ק״ממ",
        "מ\"ממ",
        "מ״ממ",
        "המוק",
        "תמוק",
        "עקרק",
        "ףתרמ",
        "ןולס",
        "חבטמ",
        "תספרמ",
        "םיתוריש",
        "החלקמ",
        "היטבמא",
        "בוטר",
        "רדח",
        "הניש",
        "םירוגמ",
        "םידילי",
        "ןסחמ",
        "הסיבכ",
        "מ\"נק",
        "מ״נק",
        "ר\"מ",
        "ר״מ",
    ];
    let mut rev_hits = 0usize;
    let mut fwd_hits = 0usize;
    const LOGICAL_STEMS: &[&str] = &[
        "ממ\"ד",
        "ממ״ד",
        "ממ\"ק",
        "ממ״ק",
        "ממ\"מ",
        "ממ״מ",
        "קומה",
        "קומת",
        "קרקע",
        "מרתף",
        "סלון",
        "מטבח",
        "מרפסת",
        "שירותים",
        "מקלחת",
        "אמבטיה",
        "רטוב",
        "חדר",
        "שינה",
        "מגורים",
        "ילדים",
        "מחסן",
        "כביסה",
        "קנ\"מ",
        "קנ״מ",
        "מ\"ר",
        "מ״ר",
    ];
    for r in REVERSED_STEMS {
        if s.contains(r) {
            rev_hits += 1;
        }
    }
    for f in LOGICAL_STEMS {
        if s.contains(f) {
            fwd_hits += 1;
        }
    }
    if rev_hits > fwd_hits {
        return true;
    }
    // Final letter (ךםןףץ) starting an unquoted Hebrew word strongly signals visual LTR storage.
    for w in s.split(|c: char| !is_hebrew_letter(c) && !matches!(c, '"' | '״' | '\'' | '׳')) {
        if w.contains('"') || w.contains('״') || w.contains('\'') || w.contains('׳') {
            continue;
        }
        let letters: Vec<char> = w.chars().filter(|&c| is_hebrew_letter(c)).collect();
        if letters.len() >= 2 && matches!(letters[0], 'ך' | 'ם' | 'ן' | 'ף' | 'ץ') && fwd_hits == 0
        {
            return true;
        }
    }
    false
}

fn reverse_visual_hebrew(visual: &str) -> String {
    let chars: Vec<char> = visual.chars().collect();
    let mut tokens: Vec<String> = Vec::new();
    let mut i = 0;
    while i < chars.len() {
        let ch = chars[i];
        let starts_signed = matches!(ch, '+' | '-' | '\u{00B1}')
            && i + 1 < chars.len()
            && chars[i + 1].is_ascii_digit();
        if ch.is_ascii_alphanumeric() || starts_signed {
            let start = i;
            i += 1;
            while i < chars.len() {
                let c = chars[i];
                if c.is_ascii_alphanumeric()
                    || (matches!(c, '.' | ':' | '/' | ',' | '-' | '+' | '\u{00B1}')
                        && i + 1 < chars.len()
                        && chars[i + 1].is_ascii_alphanumeric())
                {
                    i += 1;
                } else {
                    break;
                }
            }
            let mut run: String = chars[start..i].iter().collect();
            if i < chars.len()
                && matches!(chars[i], '+' | '-' | '\u{00B1}')
                && run.chars().all(|c| c.is_ascii_digit() || c == '.')
            {
                run = format!("{}{run}", chars[i]);
                i += 1;
            }
            tokens.push(run);
        } else {
            let mirrored = match ch {
                '(' => ')',
                ')' => '(',
                '[' => ']',
                ']' => '[',
                '{' => '}',
                '}' => '{',
                '<' => '>',
                '>' => '<',
                other => other,
            };
            tokens.push(mirrored.to_string());
            i += 1;
        }
    }
    tokens.into_iter().rev().collect()
}

/// Decode an ISO-10303-21 STEP string body (inside the outer single quotes `'...'`).
///
/// Supports:
/// - `''` -> `'`
/// - `\\` -> `\`
/// - `\N\` -> `\n`
/// - `\P<a>\` -> ISO 8859 code-page switch (`A`=Latin-1 .. `H`=ISO-8859-8 Hebrew)
/// - `\S\<c>` -> shifted 8-bit character `(c as u8) + 0x80` in active code page
/// - `\X\HH` -> 8-bit hex byte
/// - `\X2\HHHH...\X0\` -> UTF-16BE sequence (including Hebrew and surrogate pairs)
/// - `\X4\HHHHHHHH...\X0\` -> UTF-32BE sequence
/// - Direct UTF-8 text (ISO-10303-21 Edition 3)
pub fn decode_step_string(raw_inner: &str) -> Result<String, String> {
    let bytes = raw_inner.as_bytes();
    let len = bytes.len();
    let mut i = 0usize;
    let mut out = String::with_capacity(len);
    // Default ISO-8859-1 ('A')
    let mut code_page: u8 = b'A';

    while i < len {
        let b = bytes[i];
        if b == b'\'' {
            if i + 1 < len && bytes[i + 1] == b'\'' {
                out.push('\'');
                i += 2;
            } else {
                out.push('\'');
                i += 1;
            }
        } else if b == b'\\' {
            if i + 1 >= len {
                out.push('\\');
                break;
            }
            match bytes[i + 1] {
                b'\\' => {
                    out.push('\\');
                    i += 2;
                }
                b'N' if i + 2 < len && bytes[i + 2] == b'\\' => {
                    out.push('\n');
                    i += 3;
                }
                b'P' if i + 3 < len && bytes[i + 3] == b'\\' => {
                    code_page = bytes[i + 2].to_ascii_uppercase();
                    i += 4;
                }
                b'S' if i + 3 < len && bytes[i + 2] == b'\\' => {
                    let shifted = bytes[i + 3].wrapping_add(0x80);
                    out.push(decode_iso8859_byte(shifted, code_page));
                    i += 4;
                }
                b'X' => {
                    if i + 2 < len && bytes[i + 2] == b'\\' {
                        // \X\HH (collect contiguous runs so Hebrew Windows-1255/ISO-8859-8 bytes decode cleanly)
                        if i + 4 >= len {
                            return Err("truncated \\X\\HH escape in STEP string".to_string());
                        }
                        let first = parse_hex_u8(&bytes[i + 3..i + 5])?;
                        let mut raw_run = vec![first];
                        let mut j = i + 5;
                        while j + 5 <= len
                            && bytes[j] == b'\\'
                            && bytes[j + 1] == b'X'
                            && bytes[j + 2] == b'\\'
                        {
                            raw_run.push(parse_hex_u8(&bytes[j + 3..j + 5])?);
                            j += 5;
                        }
                        let is_hebrew_run = code_page == b'H'
                            || code_page == b'I'
                            || raw_run.iter().any(|&x| (0xE0..=0xFA).contains(&x))
                                && raw_run.iter().all(|&x| {
                                    x < 0x80
                                        || (0xE0..=0xFA).contains(&x)
                                        || matches!(x, 0xD7 | 0xD8 | 0xA4 | 0xB0..=0xB3)
                                });
                        if is_hebrew_run {
                            for &bv in &raw_run {
                                out.push(decode_cp1255_byte(bv));
                            }
                        } else {
                            for &bv in &raw_run {
                                out.push(decode_iso8859_byte(bv, code_page));
                            }
                        }
                        i = j;
                    } else if i + 3 < len && bytes[i + 2] == b'2' && bytes[i + 3] == b'\\' {
                        // \X2\HHHH...\X0\
                        i += 4;
                        let end_pos = find_x0_terminator(bytes, i).ok_or_else(|| {
                            "unterminated \\X2\\ escape (missing \\X0\\)".to_string()
                        })?;
                        let hex_slice = &bytes[i..end_pos];
                        let mut u16_units = Vec::with_capacity(hex_slice.len() / 4);
                        let mut digits = [0u8; 4];
                        let mut d_count = 0;
                        for &hb in hex_slice {
                            if hb.is_ascii_whitespace() {
                                continue;
                            }
                            digits[d_count] = hb;
                            d_count += 1;
                            if d_count == 4 {
                                u16_units.push(parse_hex_u16(&digits)?);
                                d_count = 0;
                            }
                        }
                        if d_count != 0 {
                            return Err("odd number of hex digits inside \\X2\\...\\X0\\ escape"
                                .to_string());
                        }
                        for decoded in char::decode_utf16(u16_units) {
                            match decoded {
                                Ok(ch) => out.push(ch),
                                Err(_) => out.push(char::REPLACEMENT_CHARACTER),
                            }
                        }
                        i = end_pos + 4; // skip \X0\
                    } else if i + 3 < len && bytes[i + 2] == b'4' && bytes[i + 3] == b'\\' {
                        // \X4\HHHHHHHH...\X0\
                        i += 4;
                        let end_pos = find_x0_terminator(bytes, i).ok_or_else(|| {
                            "unterminated \\X4\\ escape (missing \\X0\\)".to_string()
                        })?;
                        let hex_slice = &bytes[i..end_pos];
                        let mut digits = [0u8; 8];
                        let mut d_count = 0;
                        for &hb in hex_slice {
                            if hb.is_ascii_whitespace() {
                                continue;
                            }
                            digits[d_count] = hb;
                            d_count += 1;
                            if d_count == 8 {
                                let cp = parse_hex_u32(&digits)?;
                                out.push(char::from_u32(cp).unwrap_or(char::REPLACEMENT_CHARACTER));
                                d_count = 0;
                            }
                        }
                        if d_count != 0 {
                            return Err("invalid hex digit length inside \\X4\\...\\X0\\ escape"
                                .to_string());
                        }
                        i = end_pos + 4; // skip \X0\
                    } else {
                        out.push('\\');
                        i += 1;
                    }
                }
                _ => {
                    out.push('\\');
                    i += 1;
                }
            }
        } else if b.is_ascii() {
            out.push(b as char);
            i += 1;
        } else {
            // Direct UTF-8 character inside string slice
            let rest = &raw_inner[i..];
            if let Some(ch) = rest.chars().next() {
                out.push(ch);
                i += ch.len_utf8();
            } else {
                break;
            }
        }
    }

    Ok(strip_bidi_and_normalize_hebrew(&out))
}

/// Encode a Unicode `&str` into an ISO-10303-21 STEP string literal (including outer `'...'`),
/// escaping `'` as `''`, `\` as `\\`, and encoding non-ASCII characters (including Hebrew)
/// into standard `\X2\HHHH...\X0\` UTF-16BE blocks.
pub fn encode_step_string(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 8);
    out.push('\'');
    let mut in_x2 = false;
    let mut utf16_buf = [0u16; 2];

    for ch in s.chars() {
        let code = ch as u32;
        let is_plain_ascii = (0x20..=0x7E).contains(&code);
        if is_plain_ascii {
            if in_x2 {
                out.push_str("\\X0\\");
                in_x2 = false;
            }
            match ch {
                '\'' => out.push_str("''"),
                '\\' => out.push_str("\\\\"),
                c => out.push(c),
            }
        } else {
            if !in_x2 {
                out.push_str("\\X2\\");
                in_x2 = true;
            }
            for &unit in ch.encode_utf16(&mut utf16_buf).iter() {
                push_hex_u16(&mut out, unit);
            }
        }
    }

    if in_x2 {
        out.push_str("\\X0\\");
    }
    out.push('\'');
    out
}

/// Format a [`StepValue`] as valid ISO-10303-21 parameter text.
pub fn format_step_value(val: &StepValue) -> String {
    let mut buf = String::new();
    write_step_value(&mut buf, val);
    buf
}

pub fn write_step_value(buf: &mut String, val: &StepValue) {
    match val {
        StepValue::Null => buf.push('$'),
        StepValue::Derived => buf.push('*'),
        StepValue::Integer(n) => buf.push_str(&n.to_string()),
        StepValue::Real(v) => format_step_real(buf, *v),
        StepValue::String(s) => buf.push_str(&encode_step_string(s)),
        StepValue::Enum(e) => {
            buf.push('.');
            buf.push_str(e);
            buf.push('.');
        }
        StepValue::EntityRef(id) => {
            buf.push('#');
            buf.push_str(&id.to_string());
        }
        StepValue::List(items) => {
            buf.push('(');
            for (idx, item) in items.iter().enumerate() {
                if idx > 0 {
                    buf.push(',');
                }
                write_step_value(buf, item);
            }
            buf.push(')');
        }
        StepValue::Typed { type_name, value } => {
            buf.push_str(type_name);
            buf.push('(');
            write_step_value(buf, value);
            buf.push(')');
        }
    }
}

pub fn format_step_real(buf: &mut String, v: f64) {
    if !v.is_finite() {
        buf.push_str("0.");
        return;
    }
    // Avoid negative zero `-0.`
    let clean = if v == 0.0 { 0.0 } else { v };
    let abs = clean.abs();
    if abs != 0.0 && !(1e-4..1e12).contains(&abs) {
        let s = format!("{clean:E}");
        if let Some((mantissa, exp)) = s.split_once('E') {
            buf.push_str(mantissa);
            if !mantissa.contains('.') {
                buf.push('.');
            }
            buf.push('E');
            buf.push_str(exp);
        } else {
            buf.push_str(&s);
        }
    } else {
        let s = format!("{clean}");
        buf.push_str(&s);
        if !s.contains('.') && !s.contains('e') && !s.contains('E') {
            buf.push('.');
        }
    }
}

fn find_x0_terminator(bytes: &[u8], from: usize) -> Option<usize> {
    let mut j = from;
    while j + 3 < bytes.len() {
        if bytes[j] == b'\\'
            && (bytes[j + 1] == b'X' || bytes[j + 1] == b'x')
            && bytes[j + 2] == b'0'
            && bytes[j + 3] == b'\\'
        {
            return Some(j);
        }
        j += 1;
    }
    None
}

fn hex_val(b: u8) -> Result<u8, String> {
    match b {
        b'0'..=b'9' => Ok(b - b'0'),
        b'A'..=b'F' => Ok(b - b'A' + 10),
        b'a'..=b'f' => Ok(b - b'a' + 10),
        _ => Err(format!("invalid hex digit '{}'", b as char)),
    }
}

fn parse_hex_u8(bytes: &[u8]) -> Result<u8, String> {
    Ok((hex_val(bytes[0])? << 4) | hex_val(bytes[1])?)
}

fn parse_hex_u16(bytes: &[u8; 4]) -> Result<u16, String> {
    let hi = parse_hex_u8(&bytes[0..2])? as u16;
    let lo = parse_hex_u8(&bytes[2..4])? as u16;
    Ok((hi << 8) | lo)
}

fn parse_hex_u32(bytes: &[u8; 8]) -> Result<u32, String> {
    let mut val = 0u32;
    for &b in bytes {
        val = (val << 4) | (hex_val(b)? as u32);
    }
    Ok(val)
}

fn push_hex_u16(out: &mut String, unit: u16) {
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    out.push(HEX[((unit >> 12) & 0xF) as usize] as char);
    out.push(HEX[((unit >> 8) & 0xF) as usize] as char);
    out.push(HEX[((unit >> 4) & 0xF) as usize] as char);
    out.push(HEX[(unit & 0xF) as usize] as char);
}

fn decode_iso8859_byte(byte: u8, code_page: u8) -> char {
    match code_page {
        // ISO-8859-8 (Hebrew) — `\PH\` or `\PI\`
        b'H' | b'I' => match byte {
            0xE0..=0xFA => char::from_u32(0x05D0 + (byte - 0xE0) as u32).unwrap_or('?'),
            0xAA => '\u{00D7}',
            0xBA => '\u{00F7}',
            _ => byte as char,
        },
        // Default ISO-8859-1 (Latin-1) maps 1:1 to Unicode U+0080..U+00FF
        _ => byte as char,
    }
}

// ============================================================================
// Zero-copy cursor lexer & recursive-descent STEP parser
// ============================================================================

struct StepParser<'a> {
    input: &'a str,
    bytes: &'a [u8],
    pos: usize,
    line: usize,
    col: usize,
}

impl<'a> StepParser<'a> {
    fn new(input: &'a str) -> Self {
        // Skip optional UTF-8 BOM
        let start = if input.as_bytes().starts_with(&[0xEF, 0xBB, 0xBF]) {
            3
        } else {
            0
        };
        Self {
            input,
            bytes: input.as_bytes(),
            pos: start,
            line: 1,
            col: 1,
        }
    }

    fn err<T>(&self, msg: impl Into<String>) -> Result<T, IfcError> {
        Err(IfcError::StepSyntax {
            line: self.line,
            column: self.col,
            message: msg.into(),
        })
    }

    fn advance_byte(&mut self) {
        if self.pos < self.bytes.len() {
            if self.bytes[self.pos] == b'\n' {
                self.line += 1;
                self.col = 1;
            } else {
                self.col += 1;
            }
            self.pos += 1;
        }
    }

    fn skip_ws_and_comments(&mut self) -> Result<(), IfcError> {
        loop {
            while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_whitespace() {
                self.advance_byte();
            }
            if self.pos + 1 < self.bytes.len()
                && self.bytes[self.pos] == b'/'
                && self.bytes[self.pos + 1] == b'*'
            {
                let open_line = self.line;
                let open_col = self.col;
                self.advance_byte();
                self.advance_byte();
                let mut depth = 1usize;
                while self.pos < self.bytes.len() && depth > 0 {
                    if self.pos + 1 < self.bytes.len()
                        && self.bytes[self.pos] == b'/'
                        && self.bytes[self.pos + 1] == b'*'
                    {
                        depth += 1;
                        self.advance_byte();
                        self.advance_byte();
                    } else if self.pos + 1 < self.bytes.len()
                        && self.bytes[self.pos] == b'*'
                        && self.bytes[self.pos + 1] == b'/'
                    {
                        depth -= 1;
                        self.advance_byte();
                        self.advance_byte();
                    } else {
                        self.advance_byte();
                    }
                }
                if depth != 0 {
                    return Err(IfcError::StepSyntax {
                        line: open_line,
                        column: open_col,
                        message: "unterminated /* ... */ block comment".to_string(),
                    });
                }
            } else {
                break;
            }
        }
        Ok(())
    }

    fn peek_byte(&mut self) -> Result<Option<u8>, IfcError> {
        self.skip_ws_and_comments()?;
        Ok(self.bytes.get(self.pos).copied())
    }

    fn expect_char(&mut self, expected: u8) -> Result<(), IfcError> {
        self.skip_ws_and_comments()?;
        match self.bytes.get(self.pos).copied() {
            Some(b) if b == expected => {
                self.advance_byte();
                Ok(())
            }
            Some(b) => self.err(format!(
                "expected '{}', found '{}'",
                expected as char, b as char
            )),
            None => self.err(format!(
                "expected '{}', found end of input",
                expected as char
            )),
        }
    }

    fn read_keyword(&mut self) -> Result<&'a str, IfcError> {
        self.skip_ws_and_comments()?;
        let start = self.pos;
        while self.pos < self.bytes.len() {
            let b = self.bytes[self.pos];
            if b.is_ascii_alphanumeric() || b == b'_' || b == b'-' || b == b'!' {
                self.advance_byte();
            } else {
                break;
            }
        }
        if self.pos == start {
            return self.err("expected STEP keyword or entity name");
        }
        Ok(&self.input[start..self.pos])
    }

    fn parse_exchange_file(&mut self) -> Result<StepGraph, IfcError> {
        let magic = self.read_keyword()?;
        if !magic.eq_ignore_ascii_case("ISO-10303-21") {
            return self.err(format!("expected 'ISO-10303-21;' prolog, found '{magic}'"));
        }
        self.expect_char(b';')?;

        let mut graph = StepGraph::default();
        let mut saw_header = false;
        let mut saw_data = false;
        let mut saw_end_magic = false;

        while self.peek_byte()?.is_some() {
            let kw = self.read_keyword()?;
            if kw.eq_ignore_ascii_case("HEADER") {
                self.expect_char(b';')?;
                saw_header = true;
                self.parse_header_section(&mut graph.header)?;
            } else if kw.eq_ignore_ascii_case("DATA") {
                // ISO-10303-21 Ed.2/3 allows optional `DATA('name', ('SCHEMA'));` parameters
                if self.peek_byte()? == Some(b'(') {
                    let _ = self.parse_arg_list()?;
                }
                self.expect_char(b';')?;
                saw_data = true;
                self.parse_data_section(&mut graph)?;
            } else if kw.eq_ignore_ascii_case("ANCHOR")
                || kw.eq_ignore_ascii_case("REFERENCE")
                || kw.eq_ignore_ascii_case("SIGNATURE")
            {
                self.expect_char(b';')?;
                self.skip_until_endsec()?;
            } else if kw.eq_ignore_ascii_case("END-ISO-10303-21") {
                self.expect_char(b';')?;
                saw_end_magic = true;
                break;
            } else {
                return self.err(format!("unexpected section keyword '{kw}'"));
            }
        }

        if !saw_header {
            return self.err("missing HEADER section");
        }
        if !saw_data {
            return self.err("missing DATA section");
        }
        if !saw_end_magic {
            return self.err("missing 'END-ISO-10303-21;' epilog");
        }

        Ok(graph)
    }

    fn skip_until_endsec(&mut self) -> Result<(), IfcError> {
        while self.pos < self.bytes.len() {
            self.skip_ws_and_comments()?;
            if self.pos >= self.bytes.len() {
                break;
            }
            if self.bytes[self.pos].is_ascii_alphabetic() {
                let kw = self.read_keyword()?;
                if kw.eq_ignore_ascii_case("ENDSEC") {
                    self.expect_char(b';')?;
                    return Ok(());
                }
            } else if self.bytes[self.pos] == b'\'' {
                let _ = self.parse_string()?;
            } else {
                self.advance_byte();
            }
        }
        self.err("unterminated section (missing ENDSEC;)")
    }

    fn parse_header_section(&mut self, header: &mut StepHeader) -> Result<(), IfcError> {
        loop {
            let kw = self.read_keyword()?;
            if kw.eq_ignore_ascii_case("ENDSEC") {
                self.expect_char(b';')?;
                break;
            }
            let args = self.parse_arg_list()?;
            self.expect_char(b';')?;

            let upper = kw.to_ascii_uppercase();
            match upper.as_str() {
                "FILE_DESCRIPTION" => {
                    header.has_file_description = true;
                    if let Some(list) = args.first().and_then(|v| v.as_list()) {
                        header.description = list
                            .iter()
                            .filter_map(|v| v.as_str().map(ToOwned::to_owned))
                            .collect();
                    }
                    if let Some(level) = args.get(1).and_then(|v| v.as_str()) {
                        header.implementation_level = level.to_owned();
                    }
                }
                "FILE_NAME" => {
                    header.has_file_name = true;
                    header.file_name = args
                        .first()
                        .and_then(|v| v.as_str())
                        .unwrap_or("")
                        .to_owned();
                    header.time_stamp = args
                        .get(1)
                        .and_then(|v| v.as_str())
                        .unwrap_or("")
                        .to_owned();
                    if let Some(list) = args.get(2).and_then(|v| v.as_list()) {
                        header.author = list
                            .iter()
                            .filter_map(|v| v.as_str().map(ToOwned::to_owned))
                            .collect();
                    }
                    if let Some(list) = args.get(3).and_then(|v| v.as_list()) {
                        header.organization = list
                            .iter()
                            .filter_map(|v| v.as_str().map(ToOwned::to_owned))
                            .collect();
                    }
                    header.preprocessor_version = args
                        .get(4)
                        .and_then(|v| v.as_str())
                        .unwrap_or("")
                        .to_owned();
                    header.originating_system = args
                        .get(5)
                        .and_then(|v| v.as_str())
                        .unwrap_or("")
                        .to_owned();
                    header.authorization = args
                        .get(6)
                        .and_then(|v| v.as_str())
                        .unwrap_or("")
                        .to_owned();
                }
                "FILE_SCHEMA" => {
                    header.has_file_schema = true;
                    if let Some(list) = args.first().and_then(|v| v.as_list()) {
                        header.schemas = list
                            .iter()
                            .filter_map(|v| v.as_str().map(ToOwned::to_owned))
                            .collect();
                    }
                }
                _ => {
                    header.extra_entries.push(HeaderEntry { name: upper, args });
                }
            }
        }
        Ok(())
    }

    fn parse_data_section(&mut self, graph: &mut StepGraph) -> Result<(), IfcError> {
        loop {
            match self.peek_byte()? {
                Some(b'#') => {
                    let stmt_start = self.pos;
                    let id = self.parse_entity_ref()?;
                    self.expect_char(b'=')?;
                    self.skip_ws_and_comments()?;

                    let (entity_type, args) = if self.peek_byte()? == Some(b'(') {
                        // Complex entity instance `#id = (TYPE_A(...) TYPE_B(...));`
                        let complex_args = self.parse_complex_entity()?;
                        ("COMPLEX_ENTITY".to_string(), complex_args)
                    } else {
                        let name = self.read_keyword()?.to_ascii_uppercase();
                        let args = self.parse_arg_list()?;
                        (name, args)
                    };

                    self.expect_char(b';')?;
                    let stmt_end = self.pos;
                    let raw_slice = self.input[stmt_start..stmt_end].trim().to_string();

                    let entity = StepEntity {
                        id,
                        entity_type,
                        args,
                        raw_step: Some(raw_slice),
                    };
                    if graph.entities.insert(id, entity).is_some() {
                        graph.duplicate_ids.push(id);
                    }
                }
                Some(_) => {
                    let kw = self.read_keyword()?;
                    if kw.eq_ignore_ascii_case("ENDSEC") {
                        self.expect_char(b';')?;
                        break;
                    } else {
                        return self.err(format!(
                            "expected '#id = ...' or 'ENDSEC;' in DATA section, found '{kw}'"
                        ));
                    }
                }
                None => return self.err("unterminated DATA section (missing ENDSEC;)"),
            }
        }
        Ok(())
    }

    fn parse_complex_entity(&mut self) -> Result<Vec<StepValue>, IfcError> {
        self.expect_char(b'(')?;
        let mut parts = Vec::new();
        while self.peek_byte()? != Some(b')') {
            if self.peek_byte()?.is_none() {
                return self.err("unterminated complex entity instance");
            }
            let sub_name = self.read_keyword()?.to_ascii_uppercase();
            let sub_args = self.parse_arg_list()?;
            parts.push(StepValue::Typed {
                type_name: sub_name,
                value: Box::new(StepValue::List(sub_args)),
            });
        }
        self.expect_char(b')')?;
        Ok(parts)
    }

    fn parse_arg_list(&mut self) -> Result<Vec<StepValue>, IfcError> {
        self.expect_char(b'(')?;
        let mut items = Vec::new();
        if self.peek_byte()? == Some(b')') {
            self.advance_byte();
            return Ok(items);
        }
        loop {
            items.push(self.parse_value()?);
            match self.peek_byte()? {
                Some(b',') => {
                    self.advance_byte();
                }
                Some(b')') => {
                    self.advance_byte();
                    break;
                }
                Some(other) => {
                    return self.err(format!(
                        "expected ',' or ')' in parameter list, found '{}'",
                        other as char
                    ))
                }
                None => return self.err("unterminated parameter list"),
            }
        }
        Ok(items)
    }

    fn parse_value(&mut self) -> Result<StepValue, IfcError> {
        match self.peek_byte()? {
            Some(b'$') => {
                self.advance_byte();
                Ok(StepValue::Null)
            }
            Some(b'*') => {
                self.advance_byte();
                Ok(StepValue::Derived)
            }
            Some(b'#') => Ok(StepValue::EntityRef(self.parse_entity_ref()?)),
            Some(b'\'') => Ok(StepValue::String(self.parse_string()?)),
            Some(b'(') => Ok(StepValue::List(self.parse_arg_list()?)),
            Some(b'.') => self.parse_enum_or_leading_dot_real(),
            Some(b'+') | Some(b'-') | Some(b'0'..=b'9') => self.parse_number(),
            Some(b'"') => self.parse_binary_literal(),
            Some(b) if b.is_ascii_alphabetic() || b == b'_' => {
                let type_name = self.read_keyword()?.to_ascii_uppercase();
                self.expect_char(b'(')?;
                // Typed parameter can hold 0, 1, or multiple inner arguments (usually 1)
                if self.peek_byte()? == Some(b')') {
                    self.advance_byte();
                    Ok(StepValue::Typed {
                        type_name,
                        value: Box::new(StepValue::List(Vec::new())),
                    })
                } else {
                    let first = self.parse_value()?;
                    if self.peek_byte()? == Some(b',') {
                        let mut list = vec![first];
                        while self.peek_byte()? == Some(b',') {
                            self.advance_byte();
                            list.push(self.parse_value()?);
                        }
                        self.expect_char(b')')?;
                        Ok(StepValue::Typed {
                            type_name,
                            value: Box::new(StepValue::List(list)),
                        })
                    } else {
                        self.expect_char(b')')?;
                        Ok(StepValue::Typed {
                            type_name,
                            value: Box::new(first),
                        })
                    }
                }
            }
            Some(other) => self.err(format!("unexpected character '{}' in value", other as char)),
            None => self.err("unexpected end of input while parsing STEP value"),
        }
    }

    fn parse_entity_ref(&mut self) -> Result<u64, IfcError> {
        self.expect_char(b'#')?;
        let start = self.pos;
        while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
            self.advance_byte();
        }
        if self.pos == start {
            return self.err("expected integer id after '#'");
        }
        self.input[start..self.pos]
            .parse::<u64>()
            .map_err(|e| IfcError::StepSyntax {
                line: self.line,
                column: self.col,
                message: format!("invalid entity id: {e}"),
            })
    }

    fn parse_string(&mut self) -> Result<String, IfcError> {
        let open_line = self.line;
        let open_col = self.col;
        self.expect_char(b'\'')?;
        let start = self.pos;
        loop {
            if self.pos >= self.bytes.len() {
                return Err(IfcError::StepSyntax {
                    line: open_line,
                    column: open_col,
                    message: "unterminated STEP string literal".to_string(),
                });
            }
            let b = self.bytes[self.pos];
            if b == b'\\' {
                // In ISO-10303-21, `\\` escapes a literal backslash, while control directives
                // like `\X0\` or `\N\` end with `\` immediately before the closing `'`.
                self.advance_byte();
                if self.pos < self.bytes.len() && self.bytes[self.pos] == b'\\' {
                    self.advance_byte();
                }
            } else if b == b'\'' {
                if self.pos + 1 < self.bytes.len() && self.bytes[self.pos + 1] == b'\'' {
                    // Doubled single quote `''` inside string
                    self.advance_byte();
                    self.advance_byte();
                } else {
                    let end = self.pos;
                    self.advance_byte(); // consume closing `'`
                    return decode_step_string(&self.input[start..end]).map_err(|msg| {
                        IfcError::StepSyntax {
                            line: open_line,
                            column: open_col,
                            message: msg,
                        }
                    });
                }
            } else {
                self.advance_byte();
            }
        }
    }

    fn parse_binary_literal(&mut self) -> Result<StepValue, IfcError> {
        self.expect_char(b'"')?;
        let start = self.pos;
        while self.pos < self.bytes.len() && self.bytes[self.pos] != b'"' {
            self.advance_byte();
        }
        let raw = self.input[start..self.pos].to_string();
        self.expect_char(b'"')?;
        Ok(StepValue::String(raw))
    }

    fn parse_enum_or_leading_dot_real(&mut self) -> Result<StepValue, IfcError> {
        self.skip_ws_and_comments()?;
        if self.pos + 1 < self.bytes.len() && self.bytes[self.pos + 1].is_ascii_digit() {
            return self.parse_number();
        }
        self.expect_char(b'.')?;
        let start = self.pos;
        while self.pos < self.bytes.len() && self.bytes[self.pos] != b'.' {
            let b = self.bytes[self.pos];
            if b.is_ascii_alphanumeric() || b == b'_' {
                self.advance_byte();
            } else {
                return self.err(format!(
                    "invalid character '{}' inside STEP enum literal",
                    b as char
                ));
            }
        }
        let name = self.input[start..self.pos].to_ascii_uppercase();
        self.expect_char(b'.')?;
        Ok(StepValue::Enum(name))
    }

    fn parse_number(&mut self) -> Result<StepValue, IfcError> {
        self.skip_ws_and_comments()?;
        let start = self.pos;
        let mut is_real = false;

        if self.pos < self.bytes.len()
            && (self.bytes[self.pos] == b'+' || self.bytes[self.pos] == b'-')
        {
            self.advance_byte();
        }
        while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
            self.advance_byte();
        }
        if self.pos < self.bytes.len() && self.bytes[self.pos] == b'.' {
            is_real = true;
            self.advance_byte();
            while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
                self.advance_byte();
            }
        }
        if self.pos < self.bytes.len()
            && (self.bytes[self.pos] == b'E' || self.bytes[self.pos] == b'e')
        {
            is_real = true;
            self.advance_byte();
            if self.pos < self.bytes.len()
                && (self.bytes[self.pos] == b'+' || self.bytes[self.pos] == b'-')
            {
                self.advance_byte();
            }
            while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
                self.advance_byte();
            }
        }

        let slice = &self.input[start..self.pos];
        if is_real {
            let v = slice.parse::<f64>().map_err(|e| IfcError::StepSyntax {
                line: self.line,
                column: self.col,
                message: format!("invalid real literal '{slice}': {e}"),
            })?;
            Ok(StepValue::Real(v))
        } else {
            if let Ok(n) = slice.parse::<i64>() {
                Ok(StepValue::Integer(n))
            } else {
                let v = slice.parse::<f64>().map_err(|e| IfcError::StepSyntax {
                    line: self.line,
                    column: self.col,
                    message: format!("invalid numeric literal '{slice}': {e}"),
                })?;
                Ok(StepValue::Real(v))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn utf16be_hebrew_decode_and_encode_roundtrip() {
        // "סלון" = 05E1 05DC 05D5 05DF
        let decoded = decode_step_string("\\X2\\05E105DC05D505DF\\X0\\").unwrap();
        assert_eq!(decoded, "סלון");

        let encoded = encode_step_string("סלון");
        assert_eq!(encoded, "'\\X2\\05E105DC05D505DF\\X0\\'");

        // Mixed Hebrew + quotes + English: ממ"ד / ממ״ד
        let mixed = "ממ״ד - קומה 1 ('צפון')";
        let step_lit = encode_step_string(mixed);
        assert!(step_lit.starts_with('\'') && step_lit.ends_with('\''));
        let inner = &step_lit[1..step_lit.len() - 1];
        assert_eq!(decode_step_string(inner).unwrap(), mixed);
    }

    #[test]
    fn surrogate_pair_and_iso8859_escapes() {
        // Emoji U+1F3E0 (house 🏠) = D83C DFE0 in UTF-16BE
        let house = "בניין 🏠";
        let encoded = encode_step_string(house);
        let inner = &encoded[1..encoded.len() - 1];
        assert_eq!(decode_step_string(inner).unwrap(), house);

        // \PH\ switches to ISO-8859-8 Hebrew, \S\a = 0x61 + 0x80 = 0xE1 = 'ב'
        let shifted = decode_step_string("\\PH\\\\S\\`\\S\\a").unwrap();
        assert_eq!(shifted, "אב");
    }

    #[test]
    fn parses_nested_comments_and_typed_parameters() {
        let sample = r#"ISO-10303-21;
HEADER;
/* Header block /* nested comment */ */
FILE_DESCRIPTION(('ViewDefinition [CoordinationView_V2.0]'),'2;1');
FILE_NAME('test.ifc','2026-12-28T10:00:00',('Architect'),('Studio'),'nimer-ifc','nimer','');
FILE_SCHEMA(('IFC2X3'));
ENDSEC;
DATA;
#10=IFCPROPERTYSINGLEVALUE('LoadBearing',$,IFCBOOLEAN(.T.),$);
#11=IFCPROPERTYSINGLEVALUE('ClearWidth',$,IFCPOSITIVELENGTHMEASURE(850.),$);
#12=IFCSPACE('0000000000000000000001',$,'101',$,$,$,$,'\X2\05E105DC05D505DF\X0\',.ELEMENT.,.INTERNAL.,$);
ENDSEC;
END-ISO-10303-21;
"#;
        let graph = StepGraph::parse(sample).unwrap();
        assert_eq!(graph.header.primary_schema(), IfcSchema::Ifc2x3);
        assert_eq!(graph.entities.len(), 3);
        let e10 = graph.get(10).unwrap();
        assert_eq!(e10.arg(2).unwrap().type_name(), Some("IFCBOOLEAN"));
        assert_eq!(e10.arg(2).unwrap().as_bool(), Some(true));
        let e12 = graph.get(12).unwrap();
        assert_eq!(e12.arg(7).unwrap().as_str(), Some("סלון"));
    }

    #[test]
    fn decodes_raw_cp1255_bytes_x_escapes_quotes_and_visual_hebrew() {
        // Raw Windows-1255 bytes for "קומת קרקע"
        let raw_cp1255 = [0xF7u8, 0xE5, 0xEE, 0xFA, 0x20, 0xF7, 0xF8, 0xF7, 0xF2];
        assert_eq!(decode_ifc_bytes(&raw_cp1255), "קומת קרקע");

        // \X\HH Hebrew Windows-1255 sequence for "ממ״ד" (0xEE 0xEE 0xD8 0xE3)
        assert_eq!(decode_step_string(r"\X\EE\X\EE\X\D8\X\E3").unwrap(), "ממ״ד");

        // STEP-escaped double single-quote ('''' -> '' -> ") inside Hebrew acronym and visual RTL reversal
        assert_eq!(decode_step_string("ממ''''ד").unwrap(), "ממ\"ד");
        assert_eq!(decode_step_string("ד\"ממ").unwrap(), "ממ\"ד");
        assert_eq!(decode_step_string("בוטר רדח").unwrap(), "חדר רטוב");
        assert_eq!(decode_step_string("\u{200F}סלון\u{200E}").unwrap(), "סלון");
        // Logical Hebrew stays untouched
        assert_eq!(decode_step_string("קומת קרקע").unwrap(), "קומת קרקע");
    }
}
