//! Comprehensive architectural integration, round-trip, pass-through, geometry,
//! validator, GLB, and CLI tests for `nimer-ifc`.

use nimer_ifc::guid::deterministic_ifc_guid;
use nimer_ifc::mapper::{IFC4X3_WARNING_EN, IFC4X3_WARNING_HE};
use nimer_ifc::model::{Confidence, OpeningKind, RoofForm, Val, ValueSource, WallRole};
use nimer_ifc::step::{encode_step_string, StepGraph};
use nimer_ifc::{
    ifc_to_display_list, ifc_to_glb, ifc_to_storey_glbs, inspect_ifc, read_ifc, validate_ifc,
    write_ifc,
};
use std::process::Command;

/// Build a synthetic IFC2x3 CoordinationView 2.0 BIM model in MILLIMETRES (`0.001 m`) containing:
/// - 2 storeys (`קומת קרקע` at 0 mm, `קומה א׳` at 3100 mm)
/// - Exterior load-bearing `IfcWallStandardCase` (`Pset_WallCommon`: `IsExternal=.T.`, `LoadBearing=.T.`)
///   clipped by `IfcBooleanClippingResult` (`IfcPolygonalBoundedHalfSpace`), hosting:
///   - `IfcDoor` D1 (`OverallWidth = 900`, `OverallHeight = 2100`) WITH explicit `Pset_DoorCommon.ClearWidth = 820`
///   - `IfcWindow` WIN1 (`OverallWidth = 1400`, `OverallHeight = 1200`, sill `950`)
/// - Interior partition `IfcWallStandardCase` (`Pset_WallCommon`: `IsExternal=.F.`, `LoadBearing=.F.`)
///   hosting `IfcDoor` D2 (`OverallWidth = 800`, `OverallHeight = 2050`) WITHOUT `ClearWidth`
/// - Third wall bounding protected room `ממ״ד` without `Pset_WallCommon` (role inferred from protected space)
/// - `IfcSlab` with `IfcArbitraryProfileDefWithVoids` stairwell opening
/// - `IfcStair` aggregating `IfcStairFlight` (18 risers, 17 treads, 172.22 mm riser, 280 mm tread) + `IfcRailing`
/// - Two `IfcSpace` rooms with Hebrew `\X2\...\X0\` UTF-16BE names (`סלון` and `ממ״ד`) + `IfcRelSpaceBoundary`
/// - Non-architectural pass-through entities: `IfcOwnerHistory`, `IfcFlowSegment` (#900),
///   `IfcReinforcingBar` (#910), and custom property set `Pset_AcousticCustom` (#920).
fn synthetic_ifc2x3_bim_mm() -> String {
    let g = |seed: &str| deterministic_ifc_guid(seed);
    let he_ground = encode_step_string("קומת קרקע");
    let he_first = encode_step_string("קומה א׳");
    let he_salon = encode_step_string("סלון");
    let he_mamad = encode_step_string("ממ״ד");
    let he_proj = encode_step_string("בית מגורים הרצליה");

    format!(
        r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('ViewDefinition [CoordinationView_V2.0]'),'2;1');
FILE_NAME('herzliya_permit.ifc','2026-12-28T09:30:00',('Architect'),('Studio'),'BIM Exporter','BIM Authoring','');
FILE_SCHEMA(('IFC2X3'));
ENDSEC;
DATA;
#1=IFCPERSON($,'Cohen','Dana',$,$,$,$,$);
#2=IFCORGANIZATION($,'Studio Cohen',$,$,$);
#3=IFCPERSONANDORGANIZATION(#1,#2,$);
#4=IFCAPPLICATION(#2,'2026.1','BIM Tool','BIM');
#5=IFCOWNERHISTORY(#3,#4,$,.ADDED.,$,$,$,1735378200);
#10=IFCSIUNIT(*,.LENGTHUNIT.,.MILLI.,.METRE.);
#11=IFCSIUNIT(*,.AREAUNIT.,$,.SQUARE_METRE.);
#12=IFCSIUNIT(*,.VOLUMEUNIT.,$,.CUBIC_METRE.);
#13=IFCSIUNIT(*,.PLANEANGLEUNIT.,$,.RADIAN.);
#14=IFCUNITASSIGNMENT((#10,#11,#12,#13));
#15=IFCCARTESIANPOINT((0.,0.,0.));
#16=IFCDIRECTION((0.,0.,1.));
#17=IFCDIRECTION((1.,0.,0.));
#18=IFCAXIS2PLACEMENT3D(#15,#16,#17);
#19=IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.E-05,#18,$);
#20=IFCGEOMETRICREPRESENTATIONSUBCONTEXT('Body','Model',*,*,*,*,#19,$,.MODEL_VIEW.,$);
#21=IFCGEOMETRICREPRESENTATIONSUBCONTEXT('Axis','Model',*,*,*,*,#19,$,.GRAPH_VIEW.,$);
#25=IFCPROJECT('{proj_g}',#5,{he_proj},$,$,$,$,(#19),#14);
#26=IFCLOCALPLACEMENT($,#18);
#27=IFCSITE('{site_g}',#5,'Plot 42',$,$,#26,$,$,.ELEMENT.,$,$,$,$,$);
#28=IFCLOCALPLACEMENT(#26,#18);
#29=IFCBUILDING('{bldg_g}',#5,'Main Building',$,$,#28,$,$,.ELEMENT.,$,$,$);
#30=IFCLOCALPLACEMENT(#28,#18);
#31=IFCBUILDINGSTOREY('{st0_g}',#5,'GF',$,$,#30,$,{he_ground},.ELEMENT.,0.);
#32=IFCCARTESIANPOINT((0.,0.,3100.));
#33=IFCAXIS2PLACEMENT3D(#32,#16,#17);
#34=IFCLOCALPLACEMENT(#28,#33);
#35=IFCBUILDINGSTOREY('{st1_g}',#5,'L1',$,$,#34,$,{he_first},.ELEMENT.,3100.);
#36=IFCRELAGGREGATES('{ra1}',#5,$,$,#25,(#27));
#37=IFCRELAGGREGATES('{ra2}',#5,$,$,#27,(#29));
#38=IFCRELAGGREGATES('{ra3}',#5,$,$,#29,(#31,#35));

/* Wall W1: Exterior load-bearing 6000mm x 250mm x 3100mm (clipped to 3000mm at top) */
#100=IFCLOCALPLACEMENT(#30,#18);
#101=IFCCARTESIANPOINT((0.,0.));
#102=IFCCARTESIANPOINT((6000.,0.));
#103=IFCPOLYLINE((#101,#102));
#104=IFCSHAPEREPRESENTATION(#21,'Axis','Curve2D',(#103));
#105=IFCCARTESIANPOINT((3000.,0.));
#106=IFCDIRECTION((1.,0.));
#107=IFCAXIS2PLACEMENT2D(#105,#106);
#108=IFCRECTANGLEPROFILEDEF(.AREA.,'W1Prof',#107,6000.,250.);
#109=IFCEXTRUDEDAREASOLID(#108,#18,#16,3200.);
#110=IFCCARTESIANPOINT((0.,0.,3000.));
#111=IFCAXIS2PLACEMENT3D(#110,#16,#17);
#112=IFCPLANE(#111);
#113=IFCCARTESIANPOINT((-500.,-500.));
#114=IFCCARTESIANPOINT((6500.,-500.));
#115=IFCCARTESIANPOINT((6500.,500.));
#116=IFCCARTESIANPOINT((-500.,500.));
#117=IFCPOLYLINE((#113,#114,#115,#116,#113));
#118=IFCPOLYGONALBOUNDEDHALFSPACE(#112,.F.,#18,#117);
#119=IFCBOOLEANCLIPPINGRESULT(.DIFFERENCE.,#109,#118);
#120=IFCSHAPEREPRESENTATION(#20,'Body','Clipping',(#119));
#121=IFCPRODUCTDEFINITIONSHAPE($,$,(#104,#120));
#122=IFCWALLSTANDARDCASE('{w1_g}',#5,'W-EXT-01',$,$,#100,#121,'W1');
#123=IFCPROPERTYSINGLEVALUE('IsExternal',$,IFCBOOLEAN(.T.),$);
#124=IFCPROPERTYSINGLEVALUE('LoadBearing',$,IFCBOOLEAN(.T.),$);
#125=IFCPROPERTYSET('{ps_w1}',#5,'Pset_WallCommon',$,(#123,#124));
#126=IFCRELDEFINESBYPROPERTIES('{rd_w1}',#5,$,$,(#122),#125);

/* Opening 1 + Door D1 on W1 at offset 1200mm, width 900mm, ClearWidth 820mm */
#130=IFCCARTESIANPOINT((1200.,0.,0.));
#131=IFCAXIS2PLACEMENT3D(#130,#16,#17);
#132=IFCLOCALPLACEMENT(#100,#131);
#133=IFCCARTESIANPOINT((450.,0.));
#134=IFCAXIS2PLACEMENT2D(#133,#106);
#135=IFCRECTANGLEPROFILEDEF(.AREA.,'Op1',#134,900.,300.);
#136=IFCEXTRUDEDAREASOLID(#135,#18,#16,2100.);
#137=IFCSHAPEREPRESENTATION(#20,'Body','SweptSolid',(#136));
#138=IFCPRODUCTDEFINITIONSHAPE($,$,(#137));
#139=IFCOPENINGELEMENT('{op1_g}',#5,'OP-1',$,$,#132,#138,$);
#140=IFCRELVOIDSELEMENT('{rv1}',#5,$,$,#122,#139);
#141=IFCLOCALPLACEMENT(#132,#18);
#142=IFCDOOR('{d1_g}',#5,'D-01',$,$,#141,#138,$,2100.,900.);
#143=IFCRELFILLSELEMENT('{rf1}',#5,$,$,#139,#142);
#144=IFCPROPERTYSINGLEVALUE('ClearWidth',$,IFCPOSITIVELENGTHMEASURE(820.),$);
#145=IFCPROPERTYSET('{ps_d1}',#5,'Pset_DoorCommon',$,(#144));
#146=IFCRELDEFINESBYPROPERTIES('{rd_d1}',#5,$,$,(#142),#145);

/* Opening 2 + Window WIN1 on W1 at offset 3200mm, sill 950mm, 1400x1200mm */
#150=IFCCARTESIANPOINT((3200.,0.,950.));
#151=IFCAXIS2PLACEMENT3D(#150,#16,#17);
#152=IFCLOCALPLACEMENT(#100,#151);
#153=IFCCARTESIANPOINT((700.,0.));
#154=IFCAXIS2PLACEMENT2D(#153,#106);
#155=IFCRECTANGLEPROFILEDEF(.AREA.,'Op2',#154,1400.,300.);
#156=IFCEXTRUDEDAREASOLID(#155,#18,#16,1200.);
#157=IFCSHAPEREPRESENTATION(#20,'Body','SweptSolid',(#156));
#158=IFCPRODUCTDEFINITIONSHAPE($,$,(#157));
#159=IFCOPENINGELEMENT('{op2_g}',#5,'OP-2',$,$,#152,#158,$);
#160=IFCRELVOIDSELEMENT('{rv2}',#5,$,$,#122,#159);
#161=IFCLOCALPLACEMENT(#152,#18);
#162=IFCWINDOW('{win1_g}',#5,'WIN-01',$,$,#161,#158,$,1200.,1400.);
#163=IFCRELFILLSELEMENT('{rf2}',#5,$,$,#159,#162);

/* Wall W2: Interior partition at X=6000mm going +Y 4500mm, hosting Door D2 WITHOUT ClearWidth */
#200=IFCCARTESIANPOINT((6000.,0.,0.));
#201=IFCDIRECTION((0.,1.,0.));
#202=IFCAXIS2PLACEMENT3D(#200,#16,#201);
#203=IFCLOCALPLACEMENT(#30,#202);
#204=IFCCARTESIANPOINT((0.,0.));
#205=IFCCARTESIANPOINT((4500.,0.));
#206=IFCPOLYLINE((#204,#205));
#207=IFCSHAPEREPRESENTATION(#21,'Axis','Curve2D',(#206));
#208=IFCCARTESIANPOINT((2250.,0.));
#209=IFCAXIS2PLACEMENT2D(#208,#106);
#210=IFCRECTANGLEPROFILEDEF(.AREA.,'W2Prof',#209,4500.,100.);
#211=IFCEXTRUDEDAREASOLID(#210,#18,#16,2850.);
#212=IFCSHAPEREPRESENTATION(#20,'Body','SweptSolid',(#211));
#213=IFCPRODUCTDEFINITIONSHAPE($,$,(#207,#212));
#214=IFCWALLSTANDARDCASE('{w2_g}',#5,'W-INT-02',$,$,#203,#213,'W2');
#215=IFCPROPERTYSINGLEVALUE('IsExternal',$,IFCBOOLEAN(.F.),$);
#216=IFCPROPERTYSINGLEVALUE('LoadBearing',$,IFCBOOLEAN(.F.),$);
#217=IFCPROPERTYSET('{ps_w2}',#5,'Pset_WallCommon',$,(#215,#216));
#218=IFCRELDEFINESBYPROPERTIES('{rd_w2}',#5,$,$,(#214),#217);

#220=IFCCARTESIANPOINT((1500.,0.,0.));
#221=IFCAXIS2PLACEMENT3D(#220,#16,#17);
#222=IFCLOCALPLACEMENT(#203,#221);
#223=IFCCARTESIANPOINT((400.,0.));
#224=IFCAXIS2PLACEMENT2D(#223,#106);
#225=IFCRECTANGLEPROFILEDEF(.AREA.,'Op3',#224,800.,140.);
#226=IFCEXTRUDEDAREASOLID(#225,#18,#16,2050.);
#227=IFCSHAPEREPRESENTATION(#20,'Body','SweptSolid',(#226));
#228=IFCPRODUCTDEFINITIONSHAPE($,$,(#227));
#229=IFCOPENINGELEMENT('{op3_g}',#5,'OP-3',$,$,#222,#228,$);
#230=IFCRELVOIDSELEMENT('{rv3}',#5,$,$,#214,#229);
#231=IFCLOCALPLACEMENT(#222,#18);
#232=IFCDOOR('{d2_g}',#5,'D-02',$,$,#231,#228,$,2050.,800.);
#233=IFCRELFILLSELEMENT('{rf3}',#5,$,$,#229,#232);

/* Wall W3: Wall bounding protected room (ממ״ד) without Pset_WallCommon */
#240=IFCCARTESIANPOINT((0.,4500.,0.));
#241=IFCAXIS2PLACEMENT3D(#240,#16,#17);
#242=IFCLOCALPLACEMENT(#30,#241);
#243=IFCRECTANGLEPROFILEDEF(.AREA.,'W3Prof',#107,6000.,250.);
#244=IFCEXTRUDEDAREASOLID(#243,#18,#16,2850.);
#245=IFCSHAPEREPRESENTATION(#20,'Body','SweptSolid',(#244));
#246=IFCPRODUCTDEFINITIONSHAPE($,$,(#104,#245));
#247=IFCWALL('{w3_g}',#5,'W-MMD-03',$,$,#242,#246,'W3');

/* Floor Slab with Void (`IfcArbitraryProfileDefWithVoids`) */
#300=IFCCARTESIANPOINT((0.,0.));
#301=IFCCARTESIANPOINT((6000.,0.));
#302=IFCCARTESIANPOINT((6000.,4500.));
#303=IFCCARTESIANPOINT((0.,4500.));
#304=IFCPOLYLINE((#300,#301,#302,#303,#300));
#305=IFCCARTESIANPOINT((4200.,1000.));
#306=IFCCARTESIANPOINT((5400.,1000.));
#307=IFCCARTESIANPOINT((5400.,3200.));
#308=IFCCARTESIANPOINT((4200.,3200.));
#309=IFCPOLYLINE((#305,#306,#307,#308,#305));
#310=IFCARBITRARYPROFILEDEFWITHVOIDS(.AREA.,'SlabVoidProf',#304,(#309));
#311=IFCCARTESIANPOINT((0.,0.,-200.));
#312=IFCAXIS2PLACEMENT3D(#311,#16,#17);
#313=IFCLOCALPLACEMENT(#30,#312);
#314=IFCEXTRUDEDAREASOLID(#310,#18,#16,200.);
#315=IFCSHAPEREPRESENTATION(#20,'Body','SweptSolid',(#314));
#316=IFCPRODUCTDEFINITIONSHAPE($,$,(#315));
#317=IFCSLAB('{sl1_g}',#5,'SL-GF',$,$,#313,#316,$,.FLOOR.);

/* Stair + StairFlight + Railing */
#400=IFCCARTESIANPOINT((4200.,1000.,0.));
#401=IFCAXIS2PLACEMENT3D(#400,#16,#201);
#402=IFCLOCALPLACEMENT(#30,#401);
#403=IFCSTAIR('{st_g}',#5,'ST-01',$,$,#402,$,$,.STRAIGHT_RUN_STAIR.);
#404=IFCLOCALPLACEMENT(#402,#18);
#405=IFCCARTESIANPOINT((2380.,0.));
#406=IFCAXIS2PLACEMENT2D(#405,#106);
#407=IFCRECTANGLEPROFILEDEF(.AREA.,'FlightProf',#406,4760.,1100.);
#408=IFCEXTRUDEDAREASOLID(#407,#18,#16,3100.);
#409=IFCSHAPEREPRESENTATION(#20,'Body','SweptSolid',(#408));
#410=IFCPRODUCTDEFINITIONSHAPE($,$,(#409));
#411=IFCSTAIRFLIGHT('{fl_g}',#5,'ST-01-F1',$,$,#404,#410,$,18,17,172.22,280.);
#412=IFCRELAGGREGATES('{ra_st}',#5,$,$,#403,(#411));
#413=IFCRAILING('{rl_g}',#5,'RL-01',$,$,#404,#410,$,.GUARDRAIL.);

/* Hebrew Spaces (`סלון` & `ממ״ד`) + `IfcRelSpaceBoundary` */
#500=IFCCARTESIANPOINT((0.,0.));
#501=IFCCARTESIANPOINT((3500.,0.));
#502=IFCCARTESIANPOINT((3500.,4500.));
#503=IFCCARTESIANPOINT((0.,4500.));
#504=IFCPOLYLINE((#500,#501,#502,#503,#500));
#505=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,'SalonProf',#504);
#506=IFCEXTRUDEDAREASOLID(#505,#18,#16,2850.);
#507=IFCSHAPEREPRESENTATION(#20,'Body','SweptSolid',(#506));
#508=IFCPRODUCTDEFINITIONSHAPE($,$,(#507));
#509=IFCSPACE('{sp1_g}',#5,'101',$,$,#100,#508,{he_salon},.ELEMENT.,.INTERNAL.,$);

#510=IFCCARTESIANPOINT((3500.,0.));
#511=IFCCARTESIANPOINT((6000.,0.));
#512=IFCCARTESIANPOINT((6000.,4500.));
#513=IFCCARTESIANPOINT((3500.,4500.));
#514=IFCPOLYLINE((#510,#511,#512,#513,#510));
#515=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,'MamadProf',#514);
#516=IFCEXTRUDEDAREASOLID(#515,#18,#16,2700.);
#517=IFCSHAPEREPRESENTATION(#20,'Body','SweptSolid',(#516));
#518=IFCPRODUCTDEFINITIONSHAPE($,$,(#517));
#519=IFCSPACE('{sp2_g}',#5,'102',$,$,#100,#518,{he_mamad},.ELEMENT.,.INTERNAL.,$);
#520=IFCRELAGGREGATES('{ra_sp}',#5,$,$,#31,(#509,#519));
#521=IFCRELSPACEBOUNDARY('{sb1}',#5,'1stLevel',$,#509,#122,$,.PHYSICAL.,.EXTERNAL.);
#522=IFCRELSPACEBOUNDARY('{sb2}',#5,'1stLevel',$,#519,#247,$,.PHYSICAL.,.INTERNAL.);
#523=IFCRELSPACEBOUNDARY('{sb3}',#5,'1stLevel',$,#519,#214,$,.PHYSICAL.,.INTERNAL.);

#600=IFCRELCONTAINEDINSPATIALSTRUCTURE('{rc0}',#5,$,$,(#122,#142,#162,#214,#232,#247,#317,#403,#413),#31);

/* Non-Architectural Pass-Through Entities (MEP, Structural Rebar, Custom Pset) */
#900=IFCFLOWSEGMENT('{mep_g}',#5,'HVAC-DUCT-01','Supply Air',$,$,$,'DUCT-1');
#910=IFCREINFORCINGBAR('{reb_g}',#5,'REBAR-B12',$,$,$,$,'RB-12','S500',12.,113.1,4500.,.MAIN.,.NOTDEFINED.);
#920=IFCPROPERTYSINGLEVALUE('STC_Rating',$,IFCINTEGER(52),$);
#921=IFCPROPERTYSET('{cus_g}',#5,'Pset_AcousticCustom',$,(#920));
#922=IFCRELDEFINESBYPROPERTIES('{rcus_g}',#5,$,$,(#122),#921);
ENDSEC;
END-ISO-10303-21;
"#,
        proj_g = g("p"),
        he_proj = he_proj,
        site_g = g("s"),
        bldg_g = g("b"),
        st0_g = g("st0"),
        st1_g = g("st1"),
        he_ground = he_ground,
        he_first = he_first,
        ra1 = g("ra1"),
        ra2 = g("ra2"),
        ra3 = g("ra3"),
        w1_g = g("w1"),
        ps_w1 = g("psw1"),
        rd_w1 = g("rdw1"),
        op1_g = g("op1"),
        rv1 = g("rv1"),
        d1_g = g("d1"),
        rf1 = g("rf1"),
        ps_d1 = g("psd1"),
        rd_d1 = g("rdd1"),
        op2_g = g("op2"),
        rv2 = g("rv2"),
        win1_g = g("win1"),
        rf2 = g("rf2"),
        w2_g = g("w2"),
        ps_w2 = g("psw2"),
        rd_w2 = g("rdw2"),
        op3_g = g("op3"),
        rv3 = g("rv3"),
        d2_g = g("d2"),
        rf3 = g("rf3"),
        w3_g = g("w3"),
        sl1_g = g("sl1"),
        st_g = g("st"),
        fl_g = g("fl"),
        ra_st = g("rast"),
        rl_g = g("rl"),
        sp1_g = g("sp1"),
        he_salon = he_salon,
        sp2_g = g("sp2"),
        he_mamad = he_mamad,
        ra_sp = g("rasp"),
        sb1 = g("sb1"),
        sb2 = g("sb2"),
        sb3 = g("sb3"),
        rc0 = g("rc0"),
        mep_g = g("mep-900"),
        reb_g = g("rebar-910"),
        cus_g = g("pset-custom-921"),
        rcus_g = g("rel-custom-922"),
    )
}

#[test]
fn ifc2x3_bim_mapping_hebrew_psets_clear_width_and_lossless_roundtrip() {
    let ifc_text = synthetic_ifc2x3_bim_mm();

    // 1. Validate synthetic IFC2x3 input first
    let v_in = validate_ifc(&ifc_text);
    assert!(v_in.valid, "input IFC2x3 errors: {:?}", v_in.errors);

    // 2. Read & map to CanonicalDocument
    let out = read_ifc(&ifc_text).expect("read_ifc succeeds");
    let doc = &out.document;
    assert_eq!(out.report.format_version, "IFC2X3");
    assert_eq!(out.report.counts.lost, 0);
    assert!(
        out.report.counts.kept_opaque >= 4,
        "expected MEP, rebar, owner history & custom pset kept opaque, got {}",
        out.report.counts.kept_opaque
    );

    // Storeys converted from mm to canonical metres (0.0 m and 3.1 m)
    assert_eq!(doc.building.storeys.len(), 2);
    assert_eq!(doc.building.storeys[0].name.he, "קומת קרקע");
    assert!((doc.building.storeys[0].elevation.value - 0.0).abs() < 1e-6);
    assert!((doc.building.storeys[0].floor_to_floor.value - 3.1).abs() < 1e-6);
    assert_eq!(doc.building.storeys[1].name.he, "קומה א׳");
    assert!((doc.building.storeys[1].elevation.value - 3.1).abs() < 1e-6);

    // Walls: W-EXT-01 (exterior + load_bearing), W-INT-02 (interior + partition), W-MMD-03 (protected_room!)
    assert_eq!(doc.building.walls.len(), 3);
    let w1 = doc
        .building
        .walls
        .iter()
        .find(|w| w.label == "W-EXT-01")
        .unwrap();
    assert!(w1.exterior.value);
    assert_eq!(w1.exterior.confidence, Confidence::High);
    assert_eq!(w1.role.value, WallRole::LoadBearing);
    assert_eq!(w1.role.confidence, Confidence::High);
    assert!((w1.thickness.value - 0.25).abs() < 1e-4);
    // Clipped from 3.2m down to 3.0m by IfcBooleanClippingResult!
    assert!((w1.height.value - 3.0).abs() < 1e-3);
    assert!(w1.lock.is_some());
    assert!(
        !w1.joins.is_empty(),
        "expected L-corner join between W1 and W2"
    );

    let w2 = doc
        .building
        .walls
        .iter()
        .find(|w| w.label == "W-INT-02")
        .unwrap();
    assert!(!w2.exterior.value);
    assert_eq!(w2.role.value, WallRole::Partition);
    assert!((w2.thickness.value - 0.10).abs() < 1e-4);
    assert!(w2.lock.is_none());

    let w3 = doc
        .building
        .walls
        .iter()
        .find(|w| w.label == "W-MMD-03")
        .unwrap();
    assert_eq!(
        w3.role.value,
        WallRole::ProtectedRoom,
        "wall bounding ממ״ד without Pset_WallCommon must be recognized as ProtectedRoom"
    );

    // Openings: D-01 has ClearWidth = 0.82 m distinct from width = 0.90 m;
    // D-02 has NO ClearWidth -> clear_width MUST be None (null)!
    assert_eq!(doc.building.openings.len(), 3);
    let d1 = doc
        .building
        .openings
        .iter()
        .find(|o| o.label == "D-01")
        .unwrap();
    assert_eq!(d1.kind, OpeningKind::Door);
    assert!((d1.width.value - 0.90).abs() < 1e-4);
    assert!(
        (d1.clear_width
            .as_ref()
            .expect("D-01 has explicit ClearWidth")
            .value
            - 0.82)
            .abs()
            < 1e-4
    );
    assert!((d1.offset - 1.20).abs() < 1e-3);

    let d2 = doc
        .building
        .openings
        .iter()
        .find(|o| o.label == "D-02")
        .unwrap();
    assert_eq!(d2.kind, OpeningKind::Door);
    assert!((d2.width.value - 0.80).abs() < 1e-4);
    assert!(
        d2.clear_width.is_none(),
        "D-02 without Pset_DoorCommon.ClearWidth must keep clear_width: None"
    );

    let win1 = doc
        .building
        .openings
        .iter()
        .find(|o| o.label == "WIN-01")
        .unwrap();
    assert_eq!(win1.kind, OpeningKind::Window);
    assert!((win1.sill.value - 0.95).abs() < 1e-3);
    assert!((win1.width.value - 1.40).abs() < 1e-3);
    assert!((win1.height.value - 1.20).abs() < 1e-3);

    // Slab with stairwell void
    assert_eq!(doc.building.slabs.len(), 1);
    assert_eq!(doc.building.slabs[0].holes.len(), 1);
    assert!((doc.building.slabs[0].thickness.value - 0.20).abs() < 1e-4);

    // Stair + Railing
    assert_eq!(doc.building.stairs.len(), 1);
    assert_eq!(doc.building.stairs[0].flights[0].riser_count, 18);
    assert!((doc.building.stairs[0].riser.value - 0.17222).abs() < 1e-4);
    assert_eq!(doc.building.railings.len(), 1);

    // Spaces with Hebrew UTF-16BE names & areas in m^2
    assert_eq!(doc.building.spaces.len(), 2);
    let salon = doc
        .building
        .spaces
        .iter()
        .find(|s| s.name == "סלון")
        .expect("Hebrew space סלון decoded");
    assert!((salon.area_m2 - 15.75).abs() < 1e-2);
    assert!(!salon.boundary.is_empty());

    let mamad = doc
        .building
        .spaces
        .iter()
        .find(|s| s.name == "ממ״ד")
        .expect("Hebrew space ממ״ד decoded");
    assert!((mamad.area_m2 - 11.25).abs() < 1e-2);
    assert_eq!(mamad.space_use.value, "protected_room");

    // 3. Export back to IFC4 (`write_ifc`)
    let written = write_ifc(doc).expect("write_ifc succeeds and self-validates");
    let v_out = validate_ifc(&written.ifc_step);
    assert!(
        v_out.valid,
        "exported IFC4 must pass validator with 0 errors: {:?}",
        v_out.errors
    );
    assert_eq!(v_out.schema, "IFC4");

    // Verify `Pset_SourceProvenance` was written on exported elements
    let exported_graph = StepGraph::parse(&written.ifc_step).unwrap();
    let provenance_psets: Vec<_> = exported_graph
        .entities_of_type("IFCPROPERTYSET")
        .filter(|p| p.arg(2).and_then(|v| v.as_str()) == Some("Pset_SourceProvenance"))
        .collect();
    assert!(
        provenance_psets.len() >= 10,
        "expected Pset_SourceProvenance on all exported storeys/walls/openings/slabs/stairs/railings/spaces, got {}",
        provenance_psets.len()
    );

    // Verify pass-through entities (#900 MEP `IfcFlowSegment`, #910 `IfcReinforcingBar`, #921 `Pset_AcousticCustom`) survived with exact #id and GlobalId!
    let mep_900 = exported_graph
        .get(900)
        .expect("#900 IFCFLOWSEGMENT preserved with original #id");
    assert_eq!(mep_900.entity_type, "IFCFLOWSEGMENT");
    assert_eq!(
        mep_900.global_id(),
        Some(deterministic_ifc_guid("mep-900").as_str())
    );

    let rebar_910 = exported_graph
        .get(910)
        .expect("#910 IFCREINFORCINGBAR preserved with original #id");
    assert_eq!(rebar_910.entity_type, "IFCREINFORCINGBAR");
    assert_eq!(
        rebar_910.global_id(),
        Some(deterministic_ifc_guid("rebar-910").as_str())
    );

    let custom_pset = exported_graph
        .get(921)
        .expect("#921 Pset_AcousticCustom preserved");
    assert_eq!(
        custom_pset.arg(2).and_then(|v| v.as_str()),
        Some("Pset_AcousticCustom")
    );

    // Verify default height listing on top storey (`קומה א׳` had no upper storey so its floor_to_floor was default 3.0m)
    assert!(
        !written.report.default_heights.is_empty(),
        "default-sourced height on top storey must be explicitly listed in export FileReport"
    );

    // 4. Re-read exported IFC4 and verify full semantic & pass-through round-trip
    let roundtrip = read_ifc(&written.ifc_step).expect("re-read exported IFC4");
    let rdoc = &roundtrip.document;
    assert_eq!(rdoc.building.storeys.len(), 2);
    assert_eq!(
        rdoc.building.storeys[1].floor_to_floor.source,
        ValueSource::Default
    );
    assert_eq!(rdoc.building.walls.len(), 3);
    assert_eq!(rdoc.building.openings.len(), 3);
    assert_eq!(rdoc.building.slabs[0].holes.len(), 1);
    assert!(rdoc.building.spaces.iter().any(|s| s.name == "סלון"));
    assert!(rdoc.building.spaces.iter().any(|s| s.name == "ממ״ד"));

    let rd1 = rdoc
        .building
        .openings
        .iter()
        .find(|o| o.label == "D-01")
        .unwrap();
    assert!((rd1.clear_width.as_ref().unwrap().value - 0.82).abs() < 1e-4);
    let rd2 = rdoc
        .building
        .openings
        .iter()
        .find(|o| o.label == "D-02")
        .unwrap();
    assert!(rd2.clear_width.is_none());
}

#[test]
fn ifc4_indexed_polycurve_facesets_mapped_item_georef_and_glb() {
    let g = |seed: &str| deterministic_ifc_guid(seed);
    let ifc4 = format!(
        r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('ViewDefinition [ReferenceView_V1.2]'),'2;1');
FILE_NAME('ifc4_modern.ifc','2026-12-28T10:00:00',(''),(''),'Arch Exporter','Arch','');
FILE_SCHEMA(('IFC4'));
ENDSEC;
DATA;
#1=IFCSIUNIT(*,.LENGTHUNIT.,.CENTI.,.METRE.);
#2=IFCSIUNIT(*,.PLANEANGLEUNIT.,$,.RADIAN.);
#3=IFCUNITASSIGNMENT((#1,#2));
#4=IFCCARTESIANPOINT((0.,0.,0.));
#5=IFCDIRECTION((0.,0.,1.));
#6=IFCDIRECTION((1.,0.,0.));
#7=IFCAXIS2PLACEMENT3D(#4,#5,#6);
#8=IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.E-05,#7,$);
#9=IFCGEOMETRICREPRESENTATIONSUBCONTEXT('Body','Model',*,*,*,*,#8,$,.MODEL_VIEW.,$);
#10=IFCPROJECTEDCRS('EPSG:2039','Israel TM','EPSG:2039',$,'TM',$,#1);
#11=IFCMAPCONVERSION(#8,#10,18050000.,66420000.,4500.,1.,0.,1.);
#12=IFCPROJECT('{pg}',$,'IFC4 Project',$,$,$,$,(#8),#3);
#13=IFCLOCALPLACEMENT($,#7);
#14=IFCSITE('{sg}',$,'Site',$,$,#13,$,$,.ELEMENT.,$,$,$,$,$);
#15=IFCLOCALPLACEMENT(#13,#7);
#16=IFCBUILDING('{bg}',$,'Villa',$,$,#15,$,$,.ELEMENT.,$,$,$);
#17=IFCLOCALPLACEMENT(#15,#7);
#18=IFCBUILDINGSTOREY('{stg}',$,'GF',$,$,#17,$,'Ground',.ELEMENT.,0.);
#19=IFCRELAGGREGATES('{ra1}',$,$,$,#12,(#14));
#20=IFCRELAGGREGATES('{ra2}',$,$,$,#14,(#16));
#21=IFCRELAGGREGATES('{ra3}',$,$,$,#16,(#18));

/* Slab using IfcIndexedPolyCurve with IfcLineIndex + IfcArcIndex */
#30=IFCCARTESIANPOINTLIST2D(((0.,0.),(500.,0.),(600.,100.),(500.,200.),(0.,200.)));
#31=IFCINDEXEDPOLYCURVE(#30,(IFCLINEINDEX((1,2)),IFCARCINDEX((2,3,4)),IFCLINEINDEX((4,5,1))),.F.);
#32=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,'CurvedSlab',#31);
#33=IFCEXTRUDEDAREASOLID(#32,#7,#5,25.);
#34=IFCSHAPEREPRESENTATION(#9,'Body','SweptSolid',(#33));
#35=IFCPRODUCTDEFINITIONSHAPE($,$,(#34));
#36=IFCSLAB('{slg}',$,'SL-CURVED',$,$,#17,#35,$,.FLOOR.);

/* Gable Roof using IfcTriangulatedFaceSet */
#40=IFCCARTESIANPOINTLIST3D(((0.,0.,300.),(500.,0.,300.),(500.,200.,300.),(0.,200.,300.),(250.,100.,420.)));
#41=IFCTRIANGULATEDFACESET(#40,$,.T.,((1,2,5),(2,3,5),(3,4,5),(4,1,5),(1,4,3),(1,3,2)),$);
#42=IFCSHAPEREPRESENTATION(#9,'Body','Tessellation',(#41));
#43=IFCPRODUCTDEFINITIONSHAPE($,$,(#42));
#44=IFCROOF('{rfg}',$,'RF-GABLE',$,$,#17,#43,$,.GABLE_ROOF.);

/* Wall using IfcPolygonalFaceSet with void + IfcMappedItem proxy */
#50=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(500.,0.,0.),(500.,0.,300.),(0.,0.,300.),(150.,0.,0.),(240.,0.,0.),(240.,0.,210.),(150.,0.,210.)));
#51=IFCINDEXEDPOLYGONALFACEWITHVOIDS((1,2,3,4),((5,6,7,8)));
#52=IFCPOLYGONALFACESET(#50,.F.,(#51),$);
#53=IFCREPRESENTATIONMAP(#7,#54);
#54=IFCSHAPEREPRESENTATION(#9,'Body','Tessellation',(#52));
#55=IFCCARTESIANTRANSFORMATIONOPERATOR3D($,$,#4,1.,$);
#56=IFCMAPPEDITEM(#53,#55);
#57=IFCSHAPEREPRESENTATION(#9,'Body','MappedRepresentation',(#56));
#58=IFCPRODUCTDEFINITIONSHAPE($,$,(#57));
#59=IFCWALL('{wg}',$,'W-PFS',$,$,#17,#58,$,.SHEAR.);
#60=IFCRELCONTAINEDINSPATIALSTRUCTURE('{rc}',$,$,$,(#36,#44,#59),#18);
ENDSEC;
END-ISO-10303-21;
"#,
        pg = g("p4"),
        sg = g("s4"),
        bg = g("b4"),
        stg = g("st4"),
        ra1 = g("r41"),
        ra2 = g("r42"),
        ra3 = g("r43"),
        slg = g("sl4"),
        rfg = g("rf4"),
        wg = g("w4"),
        rc = g("rc4"),
    );

    let v = validate_ifc(&ifc4);
    assert!(v.valid, "IFC4 valid: {:?}", v.errors);

    let out = read_ifc(&ifc4).unwrap();
    assert_eq!(out.document.survey_offset, [180_500.0, 664_200.0, 45.0]);
    assert_eq!(out.document.building.slabs.len(), 1);
    assert!((out.document.building.slabs[0].thickness.value - 0.25).abs() < 1e-4);
    assert_eq!(out.document.building.roofs.len(), 1);
    assert_eq!(out.document.building.roofs[0].form, RoofForm::Gable);
    assert_eq!(out.document.building.walls.len(), 1);
    assert_eq!(
        out.document.building.walls[0].role.value,
        WallRole::LoadBearing
    );

    // Per-storey GLB & DisplayList checks
    let glbs = ifc_to_storey_glbs(&ifc4).unwrap();
    assert_eq!(glbs.len(), 1);
    assert_eq!(glbs[0].element_count, 3);
    assert!(glbs[0].triangle_count >= 12);

    let glb_bytes = ifc_to_glb(&ifc4, None).unwrap();
    assert_eq!(&glb_bytes[0..4], b"glTF");
    let version = u32::from_le_bytes(glb_bytes[4..8].try_into().unwrap());
    let total_len = u32::from_le_bytes(glb_bytes[8..12].try_into().unwrap()) as usize;
    assert_eq!(version, 2);
    assert_eq!(total_len, glb_bytes.len());
    let json_chunk_len = u32::from_le_bytes(glb_bytes[12..16].try_into().unwrap()) as usize;
    assert_eq!(&glb_bytes[16..20], b"JSON");
    let gltf_json: serde_json::Value =
        serde_json::from_slice(&glb_bytes[20..20 + json_chunk_len]).unwrap();
    assert_eq!(gltf_json["asset"]["version"], "2.0");
    assert_eq!(gltf_json["nodes"].as_array().unwrap().len(), 3);
    assert!(gltf_json["nodes"][0]["extras"]["id"].is_string());

    let dl = ifc_to_display_list(&ifc4).unwrap();
    assert_eq!(dl.elements.len(), 3);
    assert!(!dl.batches_3d.is_empty());
}

#[test]
fn ifc4x3_flags_bilingual_experimental_coverage_warning() {
    let g = |seed: &str| deterministic_ifc_guid(seed);
    let ifc4x3 = format!(
        r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('ViewDefinition [ReferenceView]'),'2;1');
FILE_NAME('infra_4x3.ifc','2026-12-28T10:00:00',(''),(''),'Exporter','CAD','');
FILE_SCHEMA(('IFC4X3_ADD2'));
ENDSEC;
DATA;
#1=IFCSIUNIT(*,.LENGTHUNIT.,$,.METRE.);
#2=IFCUNITASSIGNMENT((#1));
#3=IFCCARTESIANPOINT((0.,0.,0.));
#4=IFCAXIS2PLACEMENT3D(#3,$,$);
#5=IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.E-05,#4,$);
#6=IFCPROJECT('{pg}',$,'IFC4.3 Test',$,$,$,$,(#5),#2);
#7=IFCLOCALPLACEMENT($,#4);
#8=IFCSITE('{sg}',$,'Site',$,$,#7,$,$,.ELEMENT.,$,$,$,$,$);
#9=IFCBUILDING('{bg}',$,'Bldg',$,$,#7,$,$,.ELEMENT.,$,$,$);
#10=IFCBUILDINGSTOREY('{stg}',$,'GF',$,$,#7,$,'GF',.ELEMENT.,0.);
#11=IFCRELAGGREGATES('{r1}',$,$,$,#6,(#8));
#12=IFCRELAGGREGATES('{r2}',$,$,$,#8,(#9));
#13=IFCRELAGGREGATES('{r3}',$,$,$,#9,(#10));
ENDSEC;
END-ISO-10303-21;
"#,
        pg = g("43p"),
        sg = g("43s"),
        bg = g("43b"),
        stg = g("43st"),
        r1 = g("43r1"),
        r2 = g("43r2"),
        r3 = g("43r3"),
    );

    let inspected = inspect_ifc(&ifc4x3).unwrap();
    assert_eq!(inspected.schema, "IFC4X3_ADD2");
    assert_eq!(inspected.schema_family, "IFC4X3");
    assert!(inspected
        .warnings
        .iter()
        .any(|w| w.contains(IFC4X3_WARNING_HE) && w.contains(IFC4X3_WARNING_EN)));

    let read_res = read_ifc(&ifc4x3).unwrap();
    assert!(read_res
        .report
        .warnings
        .iter()
        .any(|w| w.contains(IFC4X3_WARNING_HE) && w.contains(IFC4X3_WARNING_EN)));
}

#[test]
fn surface_modeller_faceted_brep_imperial_feet_and_default_height_export_report() {
    let g = |seed: &str| deterministic_ifc_guid(seed);
    // Surface-modeller style export in FEET (0.3048 m):
    // - `IfcWall` with `IfcFacetedBrep` box (10 ft x 0.5 ft x 9 ft = 3.048 m x 0.1524 m x 2.7432 m), no Axis, no Psets
    // - `IfcBuildingElementProxy` custom awning shape
    let brep_ifc = format!(
        r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('ViewDefinition [CoordinationView]'),'2;1');
FILE_NAME('faceted_feet.ifc','2026-12-28T10:00:00',(''),(''),'3D Modeller','3D Modeller','');
FILE_SCHEMA(('IFC2X3'));
ENDSEC;
DATA;
#1=IFCSIUNIT(*,.LENGTHUNIT.,.MILLI.,.METRE.);
#2=IFCMEASUREWITHUNIT(IFCLENGTHMEASURE(304.8),#1);
#3=IFCDIMENSIONALEXPONENTS(1,0,0,0,0,0,0);
#4=IFCCONVERSIONBASEDUNIT(#3,.LENGTHUNIT.,'FOOT',#2);
#5=IFCUNITASSIGNMENT((#4));
#6=IFCCARTESIANPOINT((0.,0.,0.));
#7=IFCAXIS2PLACEMENT3D(#6,$,$);
#8=IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.E-05,#7,$);
#9=IFCPROJECT('{pg}',$,'Faceted Model',$,$,$,$,(#8),#5);
#10=IFCLOCALPLACEMENT($,#7);
#11=IFCSITE('{sg}',$,'Site',$,$,#10,$,$,.ELEMENT.,$,$,$,$,$);
#12=IFCBUILDING('{bg}',$,'House',$,$,#10,$,$,.ELEMENT.,$,$,$);
#13=IFCBUILDINGSTOREY('{stg}',$,'Level 0',$,$,#10,$,$,.ELEMENT.,0.);
#14=IFCRELAGGREGATES('{r1}',$,$,$,#9,(#11));
#15=IFCRELAGGREGATES('{r2}',$,$,$,#11,(#12));
#16=IFCRELAGGREGATES('{r3}',$,$,$,#12,(#13));

#20=IFCCARTESIANPOINT((0.,0.,0.));
#21=IFCCARTESIANPOINT((10.,0.,0.));
#22=IFCCARTESIANPOINT((10.,0.5,0.));
#23=IFCCARTESIANPOINT((0.,0.5,0.));
#24=IFCCARTESIANPOINT((0.,0.,9.));
#25=IFCCARTESIANPOINT((10.,0.,9.));
#26=IFCCARTESIANPOINT((10.,0.5,9.));
#27=IFCCARTESIANPOINT((0.,0.5,9.));
#28=IFCPOLYLOOP((#20,#23,#22,#21));
#29=IFCPOLYLOOP((#24,#25,#26,#27));
#30=IFCPOLYLOOP((#20,#21,#25,#24));
#31=IFCPOLYLOOP((#22,#23,#27,#26));
#32=IFCFACEOUTERBOUND(#28,.T.);
#33=IFCFACEOUTERBOUND(#29,.T.);
#34=IFCFACEOUTERBOUND(#30,.T.);
#35=IFCFACEOUTERBOUND(#31,.T.);
#36=IFCFACE((#32));
#37=IFCFACE((#33));
#38=IFCFACE((#34));
#39=IFCFACE((#35));
#40=IFCCLOSEDSHELL((#36,#37,#38,#39));
#41=IFCFACETEDBREP(#40);
#42=IFCSHAPEREPRESENTATION(#8,'Body','Brep',(#41));
#43=IFCPRODUCTDEFINITIONSHAPE($,$,(#42));
#44=IFCWALL('{wg}',$,'BrepWall',$,$,#10,#43,$);
#45=IFCBUILDINGELEMENTPROXY('{pxg}',$,'CustomCanopy',$,$,#10,#43,$,.NOTDEFINED.);
#46=IFCRELCONTAINEDINSPATIALSTRUCTURE('{rc}',$,$,$,(#44,#45),#13);
ENDSEC;
END-ISO-10303-21;
"#,
        pg = g("fp"),
        sg = g("fs"),
        bg = g("fb"),
        stg = g("fst"),
        r1 = g("fr1"),
        r2 = g("fr2"),
        r3 = g("fr3"),
        wg = g("fw"),
        pxg = g("fpx"),
        rc = g("frc"),
    );

    let mut out = read_ifc(&brep_ifc).unwrap();
    assert_eq!(out.document.building.walls.len(), 1);
    let w = &out.document.building.walls[0];
    // 10 ft = 3.048 m, 0.5 ft = 0.1524 m, 9 ft = 2.7432 m
    assert!((w.axis[0].length() - 3.048).abs() < 1e-3);
    assert!((w.thickness.value - 0.1524).abs() < 1e-3);
    assert!((w.height.value - 2.7432).abs() < 1e-3);
    assert_eq!(w.role.value, WallRole::Unknown);
    assert_eq!(out.document.shapes.len(), 1);
    assert_eq!(out.document.shapes[0].label, "CustomCanopy");

    // Mark wall height as Default-sourced (simulating a 2D plan reconstruction with default height)
    // and verify `write_ifc` explicitly lists it in `FileReport.default_heights`!
    out.document.building.walls[0].height = Val::defaulted(2.80, "Building type default");
    let exported = write_ifc(&out.document).unwrap();
    assert!(
        exported
            .report
            .default_heights
            .iter()
            .any(|dh| dh.label == "BrepWall" && (dh.height_m - 2.80).abs() < 1e-6),
        "expected BrepWall default height listed in export report: {:?}",
        exported.report.default_heights
    );
}

#[test]
fn validator_catches_dangling_refs_invalid_guids_spatial_and_void_errors() {
    // 1. Syntax error
    let bad_syntax = validate_ifc("NOT-A-STEP-FILE;");
    assert!(!bad_syntax.valid);
    assert!(bad_syntax
        .errors
        .iter()
        .any(|e| e.code == "STEP_SYNTAX_ERROR"));

    // 2. Structural & architectural errors in one defective file:
    // - Duplicate GlobalId (`0000000000000000000001` used twice)
    // - Invalid GlobalId (`5000000000000000000000` overflows 128 bits; `SHORT` wrong length)
    // - Dangling reference (`#9999`)
    // - Non-positive extrusion depth (`-100.`)
    // - Unattached `IfcBuildingStorey`
    // - Invalid `IfcRelVoidsElement` pointing to `IfcSpace` instead of `IfcOpeningElement`
    let defective = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('bad.ifc','','','','','','');
FILE_SCHEMA(('IFC4'));
ENDSEC;
DATA;
#1=IFCPROJECT('0000000000000000000001',$,'P',$,$,$,$,$,#9999);
#2=IFCBUILDING('0000000000000000000001',$,'DupGuidBldg',$,$,$,$,$,.ELEMENT.,$,$,$);
#3=IFCBUILDINGSTOREY('5000000000000000000000',$,'OverflowGuidStorey',$,$,$,$,$,.ELEMENT.,0.);
#4=IFCWALL('SHORT_GUID',$,'BadWall',$,$,$,$,$,.STANDARD.);
#5=IFCRECTANGLEPROFILEDEF(.AREA.,'NegProf',$,0.,-10.);
#6=IFCEXTRUDEDAREASOLID(#5,$,$,0.);
#7=IFCSPACE('0000000000000000000009',$,'NotAnOpening',$,$,$,$,$,.ELEMENT.,.INTERNAL.,$);
#8=IFCRELVOIDSELEMENT('0000000000000000000010',$,$,$,#4,#7);
#9=IFCRELFILLSELEMENT('0000000000000000000011',$,$,$,#7,#4);
ENDSEC;
END-ISO-10303-21;
"#;

    let rep = validate_ifc(defective);
    assert!(!rep.valid);
    let codes: Vec<&str> = rep.errors.iter().map(|e| e.code.as_str()).collect();
    assert!(codes.contains(&"DANGLING_ENTITY_REF"), "codes: {codes:?}");
    assert!(codes.contains(&"DUPLICATE_GLOBAL_ID"), "codes: {codes:?}");
    assert!(codes.contains(&"INVALID_GLOBAL_ID"), "codes: {codes:?}");
    assert!(codes.contains(&"UNATTACHED_BUILDING"), "codes: {codes:?}");
    assert!(codes.contains(&"UNATTACHED_STOREY"), "codes: {codes:?}");
    assert!(
        codes.contains(&"NON_POSITIVE_PROFILE_DIM"),
        "codes: {codes:?}"
    );
    assert!(
        codes.contains(&"NON_POSITIVE_EXTRUSION_DEPTH"),
        "codes: {codes:?}"
    );
    assert!(
        codes.contains(&"INVALID_REL_VOIDS_OPENING"),
        "codes: {codes:?}"
    );
    assert!(
        codes.contains(&"INVALID_REL_FILLS_OPENING"),
        "codes: {codes:?}"
    );
    assert!(
        codes.contains(&"INVALID_REL_FILLS_ELEMENT"),
        "codes: {codes:?}"
    );
}

#[test]
fn cli_subcommands_end_to_end() {
    let bin = env!("CARGO_BIN_EXE_nimer-ifc");
    let tmp_dir = std::env::temp_dir().join(format!("nimer_ifc_cli_test_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp_dir);
    std::fs::create_dir_all(&tmp_dir).unwrap();

    let in_ifc = tmp_dir.join("input.ifc");
    let doc_json = tmp_dir.join("doc.json");
    let out_ifc = tmp_dir.join("exported.ifc");
    let glb_dir = tmp_dir.join("glbs");

    std::fs::write(&in_ifc, synthetic_ifc2x3_bim_mm()).unwrap();

    // 1. inspect --json
    let inspect_out = Command::new(bin)
        .args(["inspect", in_ifc.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert!(inspect_out.status.success());
    let inspect_val: serde_json::Value = serde_json::from_slice(&inspect_out.stdout).unwrap();
    assert_eq!(inspect_val["schema"], "IFC2X3");
    assert_eq!(inspect_val["length_unit"], "mm");

    // 2. read -o doc.json --json
    let read_out = Command::new(bin)
        .args([
            "read",
            in_ifc.to_str().unwrap(),
            "-o",
            doc_json.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(read_out.status.success());
    let read_val: serde_json::Value = serde_json::from_slice(&read_out.stdout).unwrap();
    assert_eq!(read_val["ok"], true);
    assert_eq!(read_val["report"]["counts"]["lost"], 0);

    // 3. write doc.json -o exported.ifc --json
    let write_out = Command::new(bin)
        .args([
            "write",
            doc_json.to_str().unwrap(),
            "-o",
            out_ifc.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(write_out.status.success());
    let write_val: serde_json::Value = serde_json::from_slice(&write_out.stdout).unwrap();
    assert_eq!(write_val["ok"], true);

    // 4. validate exported.ifc --json
    let val_out = Command::new(bin)
        .args(["validate", out_ifc.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert!(val_out.status.success());
    let val_json: serde_json::Value = serde_json::from_slice(&val_out.stdout).unwrap();
    assert_eq!(val_json["valid"], true);

    // 5. to-glb --out-dir glbs --json
    let glb_out = Command::new(bin)
        .args([
            "to-glb",
            in_ifc.to_str().unwrap(),
            "--out-dir",
            glb_dir.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(glb_out.status.success());
    let glb_json: serde_json::Value = serde_json::from_slice(&glb_out.stdout).unwrap();
    assert_eq!(glb_json["storeys"].as_array().unwrap().len(), 2);
    assert!(glb_dir.join("index.json").exists());

    let _ = std::fs::remove_dir_all(&tmp_dir);
}

#[test]
fn circle_profile_trimmed_arc_and_deleted_wall_passthrough_sanitization() {
    let g = |seed: &str| deterministic_ifc_guid(seed);
    // Test:
    // 1. `IfcTrimmedCurve` on `IfcCircle` for curved wall axis + `IfcCircleProfileDef` proxy column
    // 2. Deleting a wall that had a custom pass-through `IfcRelDefinesByProperties` pointing to it,
    //    verifying `write_ifc` prunes the deleted wall reference so `validate_ifc` reports 0 dangling refs!
    let mut out = read_ifc(&synthetic_ifc2x3_bim_mm()).unwrap();
    // Remove W-EXT-01 (#122), which custom pass-through #922 (`Pset_AcousticCustom`) pointed to!
    let removed_wall_id = out
        .document
        .building
        .walls
        .iter()
        .find(|w| w.label == "W-EXT-01")
        .unwrap()
        .id;
    out.document
        .building
        .walls
        .retain(|w| w.id != removed_wall_id);
    out.document
        .building
        .openings
        .retain(|o| o.host != removed_wall_id);

    let written = write_ifc(&out.document).expect("write_ifc sanitizes dangling passthrough refs");
    let val = validate_ifc(&written.ifc_step);
    assert!(
        val.valid,
        "0 dangling refs after wall deletion: {:?}",
        val.errors
    );

    // Also test IfcCircleProfileDef + IfcTrimmedCurve arc evaluation
    let curved_ifc = format!(
        r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('ViewDefinition [ReferenceView_V1.2]'),'2;1');
FILE_NAME('curved.ifc','2026-12-28T10:00:00',(''),(''),'nimer','nimer','');
FILE_SCHEMA(('IFC4'));
ENDSEC;
DATA;
#1=IFCSIUNIT(*,.LENGTHUNIT.,$,.METRE.);
#2=IFCSIUNIT(*,.PLANEANGLEUNIT.,$,.RADIAN.);
#3=IFCUNITASSIGNMENT((#1,#2));
#4=IFCCARTESIANPOINT((0.,0.,0.));
#5=IFCDIRECTION((0.,0.,1.));
#6=IFCDIRECTION((1.,0.,0.));
#7=IFCAXIS2PLACEMENT3D(#4,#5,#6);
#8=IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.E-05,#7,$);
#9=IFCPROJECT('{pg}',$,'Curved',$,$,$,$,(#8),#3);
#10=IFCLOCALPLACEMENT($,#7);
#11=IFCSITE('{sg}',$,'Site',$,$,#10,$,$,.ELEMENT.,$,$,$,$,$);
#12=IFCBUILDING('{bg}',$,'Bldg',$,$,#10,$,$,.ELEMENT.,$,$,$);
#13=IFCBUILDINGSTOREY('{stg}',$,'GF',$,$,#10,$,'GF',.ELEMENT.,0.);
#14=IFCRELAGGREGATES('{r1}',$,$,$,#9,(#11));
#15=IFCRELAGGREGATES('{r2}',$,$,$,#11,(#12));
#16=IFCRELAGGREGATES('{r3}',$,$,$,#12,(#13));
#20=IFCCARTESIANPOINT((2.,2.));
#21=IFCDIRECTION((1.,0.));
#22=IFCAXIS2PLACEMENT2D(#20,#21);
#23=IFCCIRCLEPROFILEDEF(.AREA.,'RoundCol',#22,0.35);
#24=IFCEXTRUDEDAREASOLID(#23,#7,#5,3.0);
#25=IFCSHAPEREPRESENTATION(#8,'Body','SweptSolid',(#24));
#26=IFCPRODUCTDEFINITIONSHAPE($,$,(#25));
#27=IFCBUILDINGELEMENTPROXY('{pxg}',$,'RoundColumn',$,$,#10,#26,$,.NOTDEFINED.);
#28=IFCCIRCLE(#22,4.0);
#29=IFCTRIMMEDCURVE(#28,(IFCPARAMETERVALUE(0.)),(IFCPARAMETERVALUE(1.5707963267948966)),.T.,.PARAMETER.);
#30=IFCSHAPEREPRESENTATION(#8,'Axis','Curve2D',(#29));
#31=IFCPRODUCTDEFINITIONSHAPE($,$,(#30,#25));
#32=IFCWALL('{wg}',$,'ArcWall',$,$,#10,#31,$,.STANDARD.);
#33=IFCRELCONTAINEDINSPATIALSTRUCTURE('{rc}',$,$,$,(#27,#32),#13);
ENDSEC;
END-ISO-10303-21;
"#,
        pg = g("cp"),
        sg = g("cs"),
        bg = g("cb"),
        stg = g("cst"),
        r1 = g("cr1"),
        r2 = g("cr2"),
        r3 = g("cr3"),
        pxg = g("cpx"),
        wg = g("cw"),
        rc = g("crc"),
    );
    let c_read = read_ifc(&curved_ifc).unwrap();
    assert_eq!(c_read.document.shapes.len(), 1);
    assert!(c_read.document.shapes[0].faces.faces.len() >= 50);
    assert_eq!(c_read.document.building.walls.len(), 1);
    let arc_len = c_read.document.building.walls[0].axis[0].length();
    assert!((arc_len - 2.0 * std::f64::consts::PI).abs() < 0.05);
}

#[test]
fn custom_source_pset_name_library_and_cli() {
    use nimer_ifc::{write_ifc_with_options, WriteIfcOptions};

    let ifc = synthetic_ifc2x3_bim_mm();
    let parsed = read_ifc(&ifc).expect("read synthetic IFC2x3");

    // 1. Library API with custom property set name
    let opts = WriteIfcOptions::with_pset_name("Pset_CustomSource");
    let written =
        write_ifc_with_options(&parsed.document, &opts).expect("write_ifc_with_options succeeds");
    assert!(validate_ifc(&written.ifc_step).valid);

    let g = StepGraph::parse(&written.ifc_step).unwrap();
    let custom_count = g
        .entities_of_type("IFCPROPERTYSET")
        .filter(|p| p.arg(2).and_then(|v| v.as_str()) == Some("Pset_CustomSource"))
        .count();
    let default_count = g
        .entities_of_type("IFCPROPERTYSET")
        .filter(|p| p.arg(2).and_then(|v| v.as_str()) == Some("Pset_SourceProvenance"))
        .count();
    assert!(
        custom_count >= 10,
        "expected >= 10 Pset_CustomSource entities, got {custom_count}"
    );
    assert_eq!(
        default_count, 0,
        "default Pset should not appear when overridden"
    );

    // 2. CLI `--pset-name Pset_CustomSource`
    let bin = env!("CARGO_BIN_EXE_nimer-ifc");
    let tmp_dir = std::env::temp_dir().join(format!("nimer-ifc-pset-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp_dir);
    std::fs::create_dir_all(&tmp_dir).unwrap();
    let doc_path = tmp_dir.join("doc.json");
    let out_ifc = tmp_dir.join("out.ifc");
    std::fs::write(&doc_path, serde_json::to_string(&parsed.document).unwrap()).unwrap();

    let status = std::process::Command::new(bin)
        .args([
            "write",
            doc_path.to_str().unwrap(),
            "-o",
            out_ifc.to_str().unwrap(),
            "--pset-name",
            "Pset_CustomSource",
            "--json",
        ])
        .output()
        .expect("run nimer-ifc write --pset-name");
    assert!(
        status.status.success(),
        "CLI failed: {}",
        String::from_utf8_lossy(&status.stderr)
    );
    let cli_ifc = std::fs::read_to_string(&out_ifc).unwrap();
    let _ = std::fs::remove_dir_all(&tmp_dir);
    let cg = StepGraph::parse(&cli_ifc).unwrap();
    let cli_custom_count = cg
        .entities_of_type("IFCPROPERTYSET")
        .filter(|p| p.arg(2).and_then(|v| v.as_str()) == Some("Pset_CustomSource"))
        .count();
    assert!(
        cli_custom_count >= 10,
        "CLI custom pset count: {cli_custom_count}"
    );
}
