//! `IfcUnitAssignment` unit resolution into canonical SI metres, square metres,
//! cubic metres, and radians.

use crate::step::{StepEntity, StepGraph};
use std::f64::consts::PI;

/// Resolved unit conversion factors from an IFC STEP graph to canonical SI units.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UnitContext {
    /// Multiply file length values by `length_to_m` to obtain canonical metres.
    pub length_to_m: f64,
    /// Multiply file area values by `area_to_m2` to obtain square metres.
    pub area_to_m2: f64,
    /// Multiply file volume values by `volume_to_m3` to obtain cubic metres.
    pub volume_to_m3: f64,
    /// Multiply file plane-angle values by `angle_to_rad` to obtain radians.
    pub angle_to_rad: f64,
    /// Canonical short unit label (`"mm"`, `"cm"`, `"m"`, `"in"`, `"ft"`).
    pub length_unit_label: &'static str,
}

impl Default for UnitContext {
    fn default() -> Self {
        Self {
            length_to_m: 1.0,
            area_to_m2: 1.0,
            volume_to_m3: 1.0,
            angle_to_rad: 1.0,
            length_unit_label: "m",
        }
    }
}

impl UnitContext {
    pub fn from_graph(graph: &StepGraph) -> Self {
        let mut ctx = Self::default();
        let mut explicit_area = false;
        let mut explicit_volume = false;

        let unit_assignment_id = graph
            .entities_of_type("IFCPROJECT")
            .find_map(|proj| proj.arg(8).and_then(|v| v.as_ref()))
            .or_else(|| {
                graph
                    .entities_of_type("IFCUNITASSIGNMENT")
                    .next()
                    .map(|e| e.id)
            });

        if let Some(ua_id) = unit_assignment_id {
            if let Some(ua) = graph.get(ua_id) {
                if let Some(unit_list) = ua.arg(0).and_then(|v| v.as_list()) {
                    for u_val in unit_list {
                        if let Some(u_id) = u_val.as_ref() {
                            if let Some(u_ent) = graph.get(u_id) {
                                apply_unit_entity(
                                    graph,
                                    u_ent,
                                    &mut ctx,
                                    &mut explicit_area,
                                    &mut explicit_volume,
                                );
                            }
                        }
                    }
                }
            }
        }

        if !explicit_area {
            ctx.area_to_m2 = ctx.length_to_m * ctx.length_to_m;
        }
        if !explicit_volume {
            ctx.volume_to_m3 = ctx.length_to_m * ctx.length_to_m * ctx.length_to_m;
        }
        ctx.length_unit_label = classify_length_label(ctx.length_to_m);
        ctx
    }
}

fn apply_unit_entity(
    graph: &StepGraph,
    ent: &StepEntity,
    ctx: &mut UnitContext,
    explicit_area: &mut bool,
    explicit_volume: &mut bool,
) {
    match ent.entity_type.as_str() {
        "IFCSIUNIT" => {
            let unit_type = ent.arg(1).and_then(|v| v.as_enum()).unwrap_or("");
            let prefix = ent.arg(2).and_then(|v| v.as_enum());
            let factor = si_prefix_factor(prefix);
            match unit_type {
                "LENGTHUNIT" => {
                    ctx.length_to_m = factor;
                }
                "AREAUNIT" => {
                    // Note: in IFC, IFCSIUNIT(*, .AREAUNIT., .MILLI., .SQUARE_METRE.) means (1e-3)^2 or 1e-3 depending on prefix convention;
                    // standard IFC uses SQUARE_METRE with no prefix (1.0), or prefix^2 on derived SI area.
                    ctx.area_to_m2 = if prefix.is_some() {
                        factor * factor
                    } else {
                        1.0
                    };
                    *explicit_area = true;
                }
                "VOLUMEUNIT" => {
                    ctx.volume_to_m3 = if prefix.is_some() {
                        factor * factor * factor
                    } else {
                        1.0
                    };
                    *explicit_volume = true;
                }
                "PLANEANGLEUNIT" => {
                    ctx.angle_to_rad = factor;
                }
                _ => {}
            }
        }
        "IFCCONVERSIONBASEDUNIT" | "IFCCONVERSIONBASEDUNITWITHOFFSET" => {
            let unit_type = ent.arg(1).and_then(|v| v.as_enum()).unwrap_or("");
            let name = ent
                .arg(2)
                .and_then(|v| v.as_str())
                .unwrap_or("")
                .trim()
                .to_ascii_uppercase();
            let measured = ent
                .arg(3)
                .and_then(|v| v.as_ref())
                .and_then(|id| resolve_measure_with_unit(graph, id, 0));

            match unit_type {
                "LENGTHUNIT" => {
                    ctx.length_to_m = measured.unwrap_or(match name.as_str() {
                        "INCH" | "INCHES" => 0.0254,
                        "FOOT" | "FEET" | "SURVEY FOOT" => 0.3048,
                        "YARD" | "YARDS" => 0.9144,
                        "MILE" | "MILES" => 1609.344,
                        "MILLIMETRE" | "MILLIMETER" => 0.001,
                        "CENTIMETRE" | "CENTIMETER" => 0.01,
                        _ => 1.0,
                    });
                }
                "AREAUNIT" => {
                    if let Some(f) = measured.or(match name.as_str() {
                        "SQUARE INCH" | "SQUARE_INCH" => Some(0.0254 * 0.0254),
                        "SQUARE FOOT" | "SQUARE_FOOT" | "SQUARE FEET" => Some(0.3048 * 0.3048),
                        _ => None,
                    }) {
                        ctx.area_to_m2 = f;
                        *explicit_area = true;
                    }
                }
                "VOLUMEUNIT" => {
                    if let Some(f) = measured.or_else(|| match name.as_str() {
                        "CUBIC INCH" | "CUBIC_INCH" => Some(0.0254_f64.powi(3)),
                        "CUBIC FOOT" | "CUBIC_FOOT" | "CUBIC FEET" => Some(0.3048_f64.powi(3)),
                        _ => None,
                    }) {
                        ctx.volume_to_m3 = f;
                        *explicit_volume = true;
                    }
                }
                "PLANEANGLEUNIT" => {
                    ctx.angle_to_rad = measured.unwrap_or(match name.as_str() {
                        "DEGREE" | "DEGREES" | "DEG" => PI / 180.0,
                        "GRAD" | "GRADIAN" => PI / 200.0,
                        _ => 1.0,
                    });
                }
                _ => {}
            }
        }
        _ => {}
    }
}

fn resolve_measure_with_unit(graph: &StepGraph, id: u64, depth: usize) -> Option<f64> {
    if depth > 8 {
        return None;
    }
    let mwu = graph.get(id)?;
    if mwu.entity_type != "IFCMEASUREWITHUNIT" {
        return None;
    }
    let val = mwu.arg(0)?.as_f64()?;
    let unit_id = mwu.arg(1)?.as_ref()?;
    let unit_ent = graph.get(unit_id)?;
    let base_scale = match unit_ent.entity_type.as_str() {
        "IFCSIUNIT" => {
            let prefix = unit_ent.arg(2).and_then(|v| v.as_enum());
            si_prefix_factor(prefix)
        }
        "IFCCONVERSIONBASEDUNIT" | "IFCCONVERSIONBASEDUNITWITHOFFSET" => {
            let inner_mwu = unit_ent.arg(3)?.as_ref()?;
            resolve_measure_with_unit(graph, inner_mwu, depth + 1)?
        }
        _ => 1.0,
    };
    Some(val * base_scale)
}

fn si_prefix_factor(prefix: Option<&str>) -> f64 {
    match prefix {
        Some("EXA") => 1e18,
        Some("PETA") => 1e15,
        Some("TERA") => 1e12,
        Some("GIGA") => 1e9,
        Some("MEGA") => 1e6,
        Some("KILO") => 1e3,
        Some("HECTO") => 1e2,
        Some("DECA") => 1e1,
        Some("DECI") => 1e-1,
        Some("CENTI") => 1e-2,
        Some("MILLI") => 1e-3,
        Some("MICRO") => 1e-6,
        Some("NANO") => 1e-9,
        Some("PICO") => 1e-12,
        _ => 1.0,
    }
}

fn classify_length_label(length_to_m: f64) -> &'static str {
    if (length_to_m - 0.001).abs() < 1e-7 {
        "mm"
    } else if (length_to_m - 0.01).abs() < 1e-6 {
        "cm"
    } else if (length_to_m - 0.0254).abs() < 1e-6 {
        "in"
    } else if (length_to_m - 0.3048).abs() < 1e-5 {
        "ft"
    } else {
        "m"
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn resolves_millimetre_and_foot_units() {
        let mm_ifc = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('','','','','','','');
FILE_SCHEMA(('IFC4'));
ENDSEC;
DATA;
#1=IFCSIUNIT(*,.LENGTHUNIT.,.MILLI.,.METRE.);
#2=IFCSIUNIT(*,.PLANEANGLEUNIT.,$,.RADIAN.);
#3=IFCMEASUREWITHUNIT(IFCPLANEANGLEMEASURE(0.017453292519943295),#2);
#4=IFCDIMENSIONALEXPONENTS(0,0,0,0,0,0,0);
#5=IFCCONVERSIONBASEDUNIT(#4,.PLANEANGLEUNIT.,'DEGREE',#3);
#6=IFCUNITASSIGNMENT((#1,#5));
#7=IFCPROJECT('0000000000000000000001',$,'Proj',$,$,$,$,$,#6);
ENDSEC;
END-ISO-10303-21;"#;
        let g = StepGraph::parse(mm_ifc).unwrap();
        let u = UnitContext::from_graph(&g);
        assert!((u.length_to_m - 0.001).abs() < 1e-12);
        assert!((u.area_to_m2 - 1e-6).abs() < 1e-12);
        assert!((u.angle_to_rad - PI / 180.0).abs() < 1e-12);
        assert_eq!(u.length_unit_label, "mm");

        let ft_ifc = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('','','','','','','');
FILE_SCHEMA(('IFC2X3'));
ENDSEC;
DATA;
#1=IFCSIUNIT(*,.LENGTHUNIT.,.MILLI.,.METRE.);
#2=IFCMEASUREWITHUNIT(IFCLENGTHMEASURE(25.4),#1);
#3=IFCDIMENSIONALEXPONENTS(1,0,0,0,0,0,0);
#4=IFCCONVERSIONBASEDUNIT(#3,.LENGTHUNIT.,'INCH',#2);
#5=IFCMEASUREWITHUNIT(IFCLENGTHMEASURE(12.),#4);
#6=IFCCONVERSIONBASEDUNIT(#3,.LENGTHUNIT.,'FOOT',#5);
#7=IFCUNITASSIGNMENT((#6));
#8=IFCPROJECT('0000000000000000000002',$,'Imperial',$,$,$,$,$,#7);
ENDSEC;
END-ISO-10303-21;"#;
        let g_ft = StepGraph::parse(ft_ifc).unwrap();
        let u_ft = UnitContext::from_graph(&g_ft);
        assert!((u_ft.length_to_m - 0.3048).abs() < 1e-9);
        assert_eq!(u_ft.length_unit_label, "ft");
    }
}
