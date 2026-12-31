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

fn assert_no_orphaned_storey_ids(doc: &nimer_ifc::model::CanonicalDocument) {
    let valid: std::collections::HashSet<_> = doc.building.storeys.iter().map(|s| s.id).collect();
    assert!(!valid.is_empty(), "expected at least one storey");
    for w in &doc.building.walls {
        assert!(valid.contains(&w.storey), "orphan wall storey: {}", w.label);
    }
    for o in &doc.building.openings {
        assert!(
            valid.contains(&o.storey),
            "orphan opening storey: {}",
            o.label
        );
    }
    for s in &doc.building.slabs {
        assert!(valid.contains(&s.storey), "orphan slab storey: {}", s.label);
    }
    for r in &doc.building.roofs {
        assert!(valid.contains(&r.storey), "orphan roof storey: {}", r.label);
    }
    for st in &doc.building.stairs {
        assert!(
            valid.contains(&st.storey),
            "orphan stair storey: {}",
            st.label
        );
        if let Some(ts) = st.to_storey {
            assert!(valid.contains(&ts), "orphan stair to_storey: {}", st.label);
        }
    }
    for rl in &doc.building.railings {
        assert!(
            valid.contains(&rl.storey),
            "orphan railing storey: {}",
            rl.label
        );
    }
    for sp in &doc.building.spaces {
        assert!(
            valid.contains(&sp.storey),
            "orphan space storey: {}",
            sp.label
        );
    }
    for fx in &doc.building.fixtures {
        assert!(
            valid.contains(&fx.storey),
            "orphan fixture storey: {}",
            fx.label
        );
    }
    for sh in &doc.shapes {
        let sid = sh.storey.expect("shape must have storey");
        assert!(valid.contains(&sid), "orphan shape storey: {}", sh.label);
    }
}

fn mesh_signed_volume(mesh: &nimer_ifc::model::Mesh3D) -> f64 {
    let mut vol6 = 0.0_f64;
    for &[i0, i1, i2] in &mesh.indices {
        let a = mesh.positions[i0 as usize];
        let b = mesh.positions[i1 as usize];
        let c = mesh.positions[i2 as usize];
        let bx = b[1] * c[2] - b[2] * c[1];
        let by = b[2] * c[0] - b[0] * c[2];
        let bz = b[0] * c[1] - b[1] * c[0];
        vol6 += a[0] * bx + a[1] * by + a[2] * bz;
    }
    vol6 / 6.0
}

#[test]
fn angled_wall_1_37_deg_opening_projection_material_layer_set_and_sleeve_filter() {
    use nimer_ifc::read_ifc_with_meshes;

    let g = |seed: &str| deterministic_ifc_guid(seed);
    let angle = 1.37_f64.to_radians();
    let (s, c) = angle.sin_cos();

    // Synthetic IFC2x3 file with:
    // - 1.37° angled wall (no 'Axis' rep — derived from analytical rotated extrusion profile!)
    // - IfcMaterialLayerSetUsage (layers 0.02 + 0.20 + 0.06 = 0.28 m) overriding Qto_WallBaseQuantities.Width (0.22 m)
    // - Door opening at exact wall offset 2.00 m, width 0.90 m (no OverallWidth attr -> must measure exact 0.90 m via true vertex projection)
    // - Tiny MEP pipe sleeve (0.15 m x 0.15 m) with no filler -> cuts void in wall mesh, excluded from doc.building.openings!
    // - Swapped local X/Y profile wall (XDim=0.18, YDim=5.0) keeping exact 5.0 m length & 0.18 m thickness
    let ifc = format!(
        r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('ViewDefinition [CoordinationView_V2.0]'),'2;1');
FILE_NAME('angled_wall.ifc','2026-12-30T10:00:00',(''),(''),'CAD','CAD','');
FILE_SCHEMA(('IFC2X3'));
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
#9=IFCPROJECT('{pg}',$,'Angled Wall Test',$,$,$,$,(#8),#3);
#10=IFCLOCALPLACEMENT($,#7);
#11=IFCSITE('{sg}',$,'Site',$,$,#10,$,$,.ELEMENT.,$,$,$,$,$);
#12=IFCBUILDING('{bg}',$,'Bldg',$,$,#10,$,$,.ELEMENT.,$,$,$);
#13=IFCBUILDINGSTOREY('{stg}',$,'GF',$,$,#10,$,'Ground',.ELEMENT.,0.);
#14=IFCRELAGGREGATES('{ra1}',$,$,$,#9,(#11));
#15=IFCRELAGGREGATES('{ra2}',$,$,$,#11,(#12));
#16=IFCRELAGGREGATES('{ra3}',$,$,$,#12,(#13));

/* 1.37 degree angled wall (10.0m long, 0.25m extrusion thick, MaterialLayerSet=0.28m, Qto Width=0.22m) */
#20=IFCDIRECTION(({c:.10},{s:.10},0.));
#21=IFCAXIS2PLACEMENT3D(#4,#5,#20);
#22=IFCLOCALPLACEMENT(#10,#21);
#23=IFCCARTESIANPOINT((5.,0.));
#24=IFCDIRECTION((1.,0.));
#25=IFCAXIS2PLACEMENT2D(#23,#24);
#26=IFCRECTANGLEPROFILEDEF(.AREA.,'AngledProf',#25,10.,0.25);
#27=IFCEXTRUDEDAREASOLID(#26,#7,#5,3.0);
#28=IFCSHAPEREPRESENTATION(#8,'Body','SweptSolid',(#27));
#29=IFCPRODUCTDEFINITIONSHAPE($,$,(#28));
#30=IFCWALL('{wg}',$,'W-ANGLED-137',$,$,#22,#29,'W137');

/* Material layer set: 0.02 + 0.20 + 0.06 = 0.28 m */
#31=IFCMATERIAL('Plaster');
#32=IFCMATERIAL('Block');
#33=IFCMATERIAL('Insulation');
#34=IFCMATERIALLAYER(#31,0.02,.F.);
#35=IFCMATERIALLAYER(#32,0.20,.F.);
#36=IFCMATERIALLAYER(#33,0.06,.F.);
#37=IFCMATERIALLAYERSET((#34,#35,#36),'ExtWallLayers');
#38=IFCMATERIALLAYERSETUSAGE(#37,.AXIS2.,.POSITIVE.,-0.14);
#39=IFCRELASSOCIATESMATERIAL('{rm}',$,$,$,(#30),#38);
#40=IFCQUANTITYLENGTH('Width',$,$,0.22);
#41=IFCELEMENTQUANTITY('{qt}',$,'Qto_WallBaseQuantities',$,$,(#40));
#42=IFCRELDEFINESBYPROPERTIES('{rq}',$,$,$,(#30),#41);

/* Door opening at exact wall offset 2.0m, width 0.90m (no attr width -> projected vertices) */
#50=IFCCARTESIANPOINT((2.0,0.,0.));
#51=IFCAXIS2PLACEMENT3D(#50,#5,#6);
#52=IFCLOCALPLACEMENT(#22,#51);
#53=IFCCARTESIANPOINT((0.45,0.));
#54=IFCAXIS2PLACEMENT2D(#53,#24);
#55=IFCRECTANGLEPROFILEDEF(.AREA.,'DoorOpProf',#54,0.90,0.32);
#56=IFCEXTRUDEDAREASOLID(#55,#7,#5,2.10);
#57=IFCSHAPEREPRESENTATION(#8,'Body','SweptSolid',(#56));
#58=IFCPRODUCTDEFINITIONSHAPE($,$,(#57));
#59=IFCOPENINGELEMENT('{opg}',$,'OP-ANG',$,$,#52,#58,$);
#60=IFCRELVOIDSELEMENT('{rv1}',$,$,$,#30,#59);
#61=IFCLOCALPLACEMENT(#52,#7);
#62=IFCDOOR('{dg}',$,'D-ANG',$,$,#61,#58,$,$,$);
#63=IFCRELFILLSELEMENT('{rf1}',$,$,$,#59,#62);

/* Tiny MEP pipe sleeve (0.15m x 0.15m) with no filler */
#70=IFCCARTESIANPOINT((6.5,0.,0.6));
#71=IFCAXIS2PLACEMENT3D(#70,#5,#6);
#72=IFCLOCALPLACEMENT(#22,#71);
#73=IFCCARTESIANPOINT((0.075,0.));
#74=IFCAXIS2PLACEMENT2D(#73,#24);
#75=IFCRECTANGLEPROFILEDEF(.AREA.,'SleeveProf',#74,0.15,0.40);
#76=IFCEXTRUDEDAREASOLID(#75,#7,#5,0.15);
#77=IFCSHAPEREPRESENTATION(#8,'Body','SweptSolid',(#76));
#78=IFCPRODUCTDEFINITIONSHAPE($,$,(#77));
#79=IFCOPENINGELEMENT('{slvg}',$,'PIPE-SLEEVE',$,$,#72,#78,$);
#80=IFCRELVOIDSELEMENT('{rv2}',$,$,$,#30,#79);

/* Swapped local X/Y wall (XDim=0.18, YDim=5.0) */
#81=IFCCARTESIANPOINT((0.,4.,0.));
#82=IFCAXIS2PLACEMENT3D(#81,#5,#6);
#83=IFCLOCALPLACEMENT(#10,#82);
#84=IFCCARTESIANPOINT((0.,2.5));
#85=IFCAXIS2PLACEMENT2D(#84,#24);
#86=IFCRECTANGLEPROFILEDEF(.AREA.,'SwappedProf',#85,0.18,5.0);
#87=IFCEXTRUDEDAREASOLID(#86,#7,#5,2.8);
#88=IFCSHAPEREPRESENTATION(#8,'Body','SweptSolid',(#87));
#89=IFCPRODUCTDEFINITIONSHAPE($,$,(#88));
#90=IFCWALL('{wsg}',$,'W-SWAPPED-XY',$,$,#83,#89,'WSWAP');

#99=IFCRELCONTAINEDINSPATIALSTRUCTURE('{rc}',$,$,$,(#30,#62,#90),#13);
ENDSEC;
END-ISO-10303-21;
"#,
        pg = g("ap"),
        sg = g("as"),
        bg = g("ab"),
        stg = g("ast"),
        ra1 = g("ara1"),
        ra2 = g("ara2"),
        ra3 = g("ara3"),
        c = c,
        s = s,
        wg = g("aw1"),
        rm = g("arm"),
        qt = g("aqt"),
        rq = g("arq"),
        opg = g("aop"),
        rv1 = g("arv1"),
        dg = g("ad1"),
        rf1 = g("arf1"),
        slvg = g("aslv"),
        rv2 = g("arv2"),
        wsg = g("aws"),
        rc = g("arc"),
    );

    assert!(validate_ifc(&ifc).valid);
    let mapped = read_ifc_with_meshes(&ifc).unwrap();
    let doc = &mapped.document;
    assert_no_orphaned_storey_ids(doc);

    // 1. Verify exact 1.37° angle preserved (NOT snapped to Manhattan!)
    let w_ang = doc
        .building
        .walls
        .iter()
        .find(|w| w.label == "W-ANGLED-137")
        .unwrap();
    let ws = w_ang.axis[0].start_point();
    let we = w_ang.axis[0].end_point();
    let wall_angle_deg = (we[1] - ws[1]).atan2(we[0] - ws[0]).to_degrees();
    assert!(
        (wall_angle_deg - 1.37).abs() < 0.01,
        "expected exact 1.37° wall angle, got {wall_angle_deg}°"
    );
    assert!((w_ang.axis[0].length() - 10.0).abs() < 1e-3);

    // 2. Verify IfcMaterialLayerSetUsage thickness (0.28 m) takes precedence over Qto_WallBaseQuantities.Width (0.22 m)
    assert!(
        (w_ang.thickness.value - 0.28).abs() < 1e-4,
        "expected material layer thickness 0.28 m, got {}",
        w_ang.thickness.value
    );

    // 3. Verify door opening measured by true vertex projection (0.90 m width, 2.00 m offset)
    //    AND tiny MEP pipe sleeve excluded from regulated openings list!
    assert_eq!(
        doc.building.openings.len(),
        1,
        "MEP pipe sleeve must be excluded from openings list; got {:?}",
        doc.building.openings
    );
    let door = &doc.building.openings[0];
    assert_eq!(door.label, "D-ANG");
    assert!(
        (door.width.value - 0.90).abs() < 1e-3,
        "expected exact 0.90 m projected door width, got {}",
        door.width.value
    );
    assert!(
        (door.offset - 2.00).abs() < 1e-3,
        "expected exact 2.00 m offset along angled wall, got {}",
        door.offset
    );

    // Verify sleeve cut a void in the wall mesh (more triangles than single door cutout!)
    let w_mesh = mapped.meshes.get(&w_ang.id).unwrap();
    assert!(
        w_mesh.indices.len() >= 36,
        "expected both door and sleeve voids cut in wall mesh, got {} tris",
        w_mesh.indices.len()
    );

    // 4. Verify swapped local X/Y profile wall keeps exact 5.0 m length & 0.18 m thickness
    let w_swap = doc
        .building
        .walls
        .iter()
        .find(|w| w.label == "W-SWAPPED-XY")
        .unwrap();
    assert!((w_swap.axis[0].length() - 5.0).abs() < 1e-3);
    assert!((w_swap.thickness.value - 0.18).abs() < 1e-3);
}

#[test]
fn gable_boolean_clipping_wall_keeps_both_roof_cut_and_door_void() {
    use nimer_ifc::read_ifc_with_meshes;

    let g = |seed: &str| deterministic_ifc_guid(seed);
    // Wall 10 m long, 0.25 m thick, extruded to 5.0 m height.
    // Clipped by two roof slope planes meeting at center (x=5.0, z=4.5) and eaves (x=0/10, z=2.5).
    // Hosts a 1.0 m x 2.1 m door at offset 4.5 m..5.5 m!
    let slope_len = (5.0_f64 * 5.0 + 2.0 * 2.0).sqrt();
    let nx_l = -2.0 / slope_len;
    let nz_l = 5.0 / slope_len;
    let nx_r = 2.0 / slope_len;
    let nz_r = 5.0 / slope_len;

    let ifc = format!(
        r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('ViewDefinition [ReferenceView_V1.2]'),'2;1');
FILE_NAME('gable_door.ifc','2026-12-30T10:00:00',(''),(''),'CAD','CAD','');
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
#9=IFCPROJECT('{pg}',$,'Gable Door',$,$,$,$,(#8),#3);
#10=IFCLOCALPLACEMENT($,#7);
#11=IFCSITE('{sg}',$,'Site',$,$,#10,$,$,.ELEMENT.,$,$,$,$,$);
#12=IFCBUILDING('{bg}',$,'House',$,$,#10,$,$,.ELEMENT.,$,$,$);
#13=IFCBUILDINGSTOREY('{stg}',$,'GF',$,$,#10,$,'GF',.ELEMENT.,0.);
#14=IFCRELAGGREGATES('{ra1}',$,$,$,#9,(#11));
#15=IFCRELAGGREGATES('{ra2}',$,$,$,#11,(#12));
#16=IFCRELAGGREGATES('{ra3}',$,$,$,#12,(#13));

#20=IFCCARTESIANPOINT((5.,0.));
#21=IFCDIRECTION((1.,0.));
#22=IFCAXIS2PLACEMENT2D(#20,#21);
#23=IFCRECTANGLEPROFILEDEF(.AREA.,'GableProf',#22,10.,0.25);
#24=IFCEXTRUDEDAREASOLID(#23,#7,#5,5.0);
#25=IFCCARTESIANPOINT((5.,0.,4.5));
#26=IFCDIRECTION(({nx_l:.10},0.,{nz_l:.10}));
#27=IFCAXIS2PLACEMENT3D(#25,#26,#6);
#28=IFCPLANE(#27);
#29=IFCHALFSPACESOLID(#28,.F.);
#30=IFCBOOLEANCLIPPINGRESULT(.DIFFERENCE.,#24,#29);
#31=IFCDIRECTION(({nx_r:.10},0.,{nz_r:.10}));
#32=IFCAXIS2PLACEMENT3D(#25,#31,#6);
#33=IFCPLANE(#32);
#34=IFCHALFSPACESOLID(#33,.F.);
#35=IFCBOOLEANCLIPPINGRESULT(.DIFFERENCE.,#30,#34);
#36=IFCSHAPEREPRESENTATION(#8,'Body','Clipping',(#35));
#37=IFCPRODUCTDEFINITIONSHAPE($,$,(#36));
#38=IFCWALL('{wg}',$,'W-GABLE',$,$,#10,#37,$,.STANDARD.);

#40=IFCCARTESIANPOINT((4.5,0.,0.));
#41=IFCAXIS2PLACEMENT3D(#40,#5,#6);
#42=IFCLOCALPLACEMENT(#10,#41);
#43=IFCCARTESIANPOINT((0.5,0.));
#44=IFCAXIS2PLACEMENT2D(#43,#21);
#45=IFCRECTANGLEPROFILEDEF(.AREA.,'OpProf',#44,1.0,0.35);
#46=IFCEXTRUDEDAREASOLID(#45,#7,#5,2.10);
#47=IFCSHAPEREPRESENTATION(#8,'Body','SweptSolid',(#46));
#48=IFCPRODUCTDEFINITIONSHAPE($,$,(#47));
#49=IFCOPENINGELEMENT('{opg}',$,'OP-GABLE',$,$,#42,#48,$,.OPENING.);
#50=IFCRELVOIDSELEMENT('{rv}',$,$,$,#38,#49);
#51=IFCDOOR('{dg}',$,'D-GABLE',$,$,#42,#48,$,2.10,1.00,$,.SINGLE_SWING_LEFT.,$,$);
#52=IFCRELFILLSELEMENT('{rf}',$,$,$,#49,#51);
#53=IFCRELCONTAINEDINSPATIALSTRUCTURE('{rc}',$,$,$,(#38,#51),#13);
ENDSEC;
END-ISO-10303-21;
"#,
        pg = g("gp"),
        sg = g("gs"),
        bg = g("gb"),
        stg = g("gst"),
        ra1 = g("gra1"),
        ra2 = g("gra2"),
        ra3 = g("gra3"),
        nx_l = nx_l,
        nz_l = nz_l,
        nx_r = nx_r,
        nz_r = nz_r,
        wg = g("gw"),
        opg = g("gop"),
        rv = g("grv"),
        dg = g("gd"),
        rf = g("grf"),
        rc = g("grc"),
    );

    assert!(validate_ifc(&ifc).valid);
    let mapped = read_ifc_with_meshes(&ifc).unwrap();
    let w = &mapped.document.building.walls[0];
    let mesh = mapped.meshes.get(&w.id).unwrap();

    // Verify angled gable roof cut: peak at center x=5 is ~4.5m, ends at x=0/10 are ~2.5m
    let end_max_z = mesh
        .positions
        .iter()
        .filter(|p| p[0] < 0.1 || p[0] > 9.9)
        .map(|p| p[2])
        .fold(0.0_f64, f64::max);
    let mid_max_z = mesh
        .positions
        .iter()
        .filter(|p| (p[0] - 5.0).abs() < 0.5)
        .map(|p| p[2])
        .fold(0.0_f64, f64::max);
    assert!(
        (end_max_z - 2.5).abs() < 0.05,
        "expected gable eaves height ~2.5 m, got {end_max_z}"
    );
    assert!(
        (mid_max_z - 4.5).abs() < 0.05,
        "expected gable peak height ~4.5 m, got {mid_max_z}"
    );

    // Verify door cutout IS punched (no wall triangle centroid inside door opening x=[4.6..5.4], z=[0.1..2.0])
    for &[a, b, c] in &mesh.indices {
        let cx = (mesh.positions[a as usize][0]
            + mesh.positions[b as usize][0]
            + mesh.positions[c as usize][0])
            / 3.0;
        let cz = (mesh.positions[a as usize][2]
            + mesh.positions[b as usize][2]
            + mesh.positions[c as usize][2])
            / 3.0;
        assert!(
            !(cx > 4.6 && cx < 5.4 && cz > 0.1 && cz < 2.0),
            "found unclipped wall triangle blocking door void at ({cx:.2}, {cz:.2})"
        );
    }
}

#[test]
fn l_shaped_faceted_brep_slab_with_hole_and_polygonal_faceset_multi_voids() {
    use nimer_ifc::geometry::signed_area_2d;
    use nimer_ifc::model::curves_to_polygon;
    use nimer_ifc::read_ifc_with_meshes;

    let g = |seed: &str| deterministic_ifc_guid(seed);
    // L-shaped slab (area = 6*4 - 2*2 = 20 m^2) with 1m x 1m inner hole (net area = 19 m^2)
    // modeled purely as `IfcFacetedBrep` (NO `IfcExtrudedAreaSolid`).
    // Plus a wall face using `IfcIndexedPolygonalFaceWithVoids` with TWO inner window holes!
    let ifc = format!(
        r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('ViewDefinition [ReferenceView_V1.2]'),'2;1');
FILE_NAME('brep_l_slab.ifc','2026-12-30T10:00:00',(''),(''),'CAD','CAD','');
FILE_SCHEMA(('IFC4'));
ENDSEC;
DATA;
#1=IFCSIUNIT(*,.LENGTHUNIT.,$,.METRE.);
#2=IFCUNITASSIGNMENT((#1));
#3=IFCCARTESIANPOINT((0.,0.,0.));
#4=IFCAXIS2PLACEMENT3D(#3,$,$);
#5=IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.E-05,#4,$);
#6=IFCPROJECT('{pg}',$,'L Slab',$,$,$,$,(#5),#2);
#7=IFCLOCALPLACEMENT($,#4);
#8=IFCSITE('{sg}',$,'Site',$,$,#7,$,$,.ELEMENT.,$,$,$,$,$);
#9=IFCBUILDING('{bg}',$,'Bldg',$,$,#7,$,$,.ELEMENT.,$,$,$);
#10=IFCBUILDINGSTOREY('{stg}',$,'GF',$,$,#7,$,'GF',.ELEMENT.,0.);
#11=IFCRELAGGREGATES('{ra1}',$,$,$,#6,(#8));
#12=IFCRELAGGREGATES('{ra2}',$,$,$,#8,(#9));
#13=IFCRELAGGREGATES('{ra3}',$,$,$,#9,(#10));

/* L-shape outer: (0,0)-(6,0)-(6,2)-(4,2)-(4,4)-(0,4), thickness 0.25m, hole (1,1)-(2,1)-(2,2)-(1,2) */
#20=IFCCARTESIANPOINT((0.,0.,0.));
#21=IFCCARTESIANPOINT((6.,0.,0.));
#22=IFCCARTESIANPOINT((6.,2.,0.));
#23=IFCCARTESIANPOINT((4.,2.,0.));
#24=IFCCARTESIANPOINT((4.,4.,0.));
#25=IFCCARTESIANPOINT((0.,4.,0.));
#26=IFCCARTESIANPOINT((1.,1.,0.));
#27=IFCCARTESIANPOINT((2.,1.,0.));
#28=IFCCARTESIANPOINT((2.,2.,0.));
#29=IFCCARTESIANPOINT((1.,2.,0.));
#30=IFCCARTESIANPOINT((0.,0.,0.25));
#31=IFCCARTESIANPOINT((6.,0.,0.25));
#32=IFCCARTESIANPOINT((6.,2.,0.25));
#33=IFCCARTESIANPOINT((4.,2.,0.25));
#34=IFCCARTESIANPOINT((4.,4.,0.25));
#35=IFCCARTESIANPOINT((0.,4.,0.25));
#36=IFCCARTESIANPOINT((1.,1.,0.25));
#37=IFCCARTESIANPOINT((2.,1.,0.25));
#38=IFCCARTESIANPOINT((2.,2.,0.25));
#39=IFCCARTESIANPOINT((1.,2.,0.25));
#40=IFCPOLYLOOP((#20,#25,#24,#23,#22,#21));
#41=IFCPOLYLOOP((#26,#27,#28,#29));
#42=IFCFACEOUTERBOUND(#40,.T.);
#43=IFCFACEBOUND(#41,.T.);
#44=IFCFACE((#42,#43));
#45=IFCPOLYLOOP((#30,#31,#32,#33,#34,#35));
#46=IFCPOLYLOOP((#36,#39,#38,#37));
#47=IFCFACEOUTERBOUND(#45,.T.);
#48=IFCFACEBOUND(#46,.T.);
#49=IFCFACE((#47,#48));
#50=IFCCLOSEDSHELL((#44,#49));
#51=IFCFACETEDBREP(#50);
#52=IFCSHAPEREPRESENTATION(#5,'Body','Brep',(#51));
#53=IFCPRODUCTDEFINITIONSHAPE($,$,(#52));
#54=IFCSLAB('{slg}',$,'SL-L-BREP',$,$,#7,#53,$,.FLOOR.);

/* IfcPolygonalFaceSet with IfcIndexedPolygonalFaceWithVoids (2 window holes!) */
#60=IFCCARTESIANPOINTLIST3D(((0.,0.,0.),(8.,0.,0.),(8.,0.,3.),(0.,0.,3.),(1.,0.,1.),(2.5,0.,1.),(2.5,0.,2.2),(1.,0.,2.2),(4.5,0.,1.),(6.,0.,1.),(6.,0.,2.2),(4.5,0.,2.2)));
#61=IFCINDEXEDPOLYGONALFACEWITHVOIDS((1,2,3,4),((5,6,7,8),(9,10,11,12)));
#62=IFCPOLYGONALFACESET(#60,.F.,(#61),$);
#63=IFCSHAPEREPRESENTATION(#5,'Body','Tessellation',(#62));
#64=IFCPRODUCTDEFINITIONSHAPE($,$,(#63));
#65=IFCBUILDINGELEMENTPROXY('{pxg}',$,'PFS-TwoHoles',$,$,#7,#64,$,.NOTDEFINED.);

#70=IFCRELCONTAINEDINSPATIALSTRUCTURE('{rc}',$,$,$,(#54,#65),#10);
ENDSEC;
END-ISO-10303-21;
"#,
        pg = g("lp"),
        sg = g("ls"),
        bg = g("lb"),
        stg = g("lst"),
        ra1 = g("lra1"),
        ra2 = g("lra2"),
        ra3 = g("lra3"),
        slg = g("lsl"),
        pxg = g("lpx"),
        rc = g("lrc"),
    );

    assert!(validate_ifc(&ifc).valid);
    let mapped = read_ifc_with_meshes(&ifc).unwrap();
    let slab = &mapped.document.building.slabs[0];
    let outer_poly = curves_to_polygon(&slab.outline);
    assert_eq!(
        outer_poly.len(),
        6,
        "L-shaped slab must have 6 outer vertices, not 4-corner AABB: {:?}",
        outer_poly
    );
    let outer_area = signed_area_2d(&outer_poly).abs();
    assert!(
        (outer_area - 20.0).abs() < 1e-3,
        "expected L-slab outer area 20.0 m^2, got {outer_area}"
    );
    assert_eq!(slab.holes.len(), 1, "expected 1 inner hole on L-slab");
    let hole_area = signed_area_2d(&curves_to_polygon(&slab.holes[0])).abs();
    assert!(
        (hole_area - 1.0).abs() < 1e-3,
        "expected hole area 1.0 m^2, got {hole_area}"
    );

    // Check IfcIndexedPolygonalFaceWithVoids (outer 8*3=24, two holes 1.5*1.2=1.8 each -> net 20.4 m^2)
    let pfs_shape = &mapped.document.shapes[0];
    let pfs_mesh = mapped.meshes.get(&pfs_shape.id).unwrap();
    let mut area = 0.0_f64;
    for &[a, b, c] in &pfs_mesh.indices {
        let p0 = pfs_mesh.positions[a as usize];
        let p1 = pfs_mesh.positions[b as usize];
        let p2 = pfs_mesh.positions[c as usize];
        let cx = (p0[0] + p1[0] + p2[0]) / 3.0;
        let cz = (p0[2] + p1[2] + p2[2]) / 3.0;
        assert!(
            !(cx > 1.05 && cx < 2.45 && cz > 1.05 && cz < 2.15),
            "triangle centroid inside hole 1 at ({cx}, {cz})"
        );
        assert!(
            !(cx > 4.55 && cx < 5.95 && cz > 1.05 && cz < 2.15),
            "triangle centroid inside hole 2 at ({cx}, {cz})"
        );
        let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
        let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
        let cr = [
            e1[1] * e2[2] - e1[2] * e2[1],
            e1[2] * e2[0] - e1[0] * e2[2],
            e1[0] * e2[1] - e1[1] * e2[0],
        ];
        area += 0.5 * (cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]).sqrt();
    }
    assert!(
        (area - 20.4).abs() < 1e-3,
        "expected net face area 20.4 m^2, got {area}"
    );
}

#[test]
fn mirrored_mapped_item_preserves_outward_winding_fixtures_and_storey_dedup() {
    use nimer_ifc::read_ifc_with_meshes;

    let g = |seed: &str| deterministic_ifc_guid(seed);
    let he_bed = encode_step_string("מיטה זוגית");
    let he_sofa = encode_step_string("ספה");
    let he_toilet = encode_step_string("אסלה");
    let he_sink = encode_step_string("כיור");

    // Tests:
    // 1. Mirrored `IfcMappedItem` (`Scale = -1.0` -> det < 0) on both `IfcFacetedBrep` box and `IfcExtrudedAreaSolid` box -> POSITIVE signed volume (outward normals!)
    // 2. Duplicate near-identical datum storeys (`0.00 m` and `0.03 m`) merged into 1 storey with 0 orphaned `storey_id`s across all collections
    // 3. Specific fixture classification (English & Hebrew): bed_double, sofa, toilet, sink, elevator, column, beam (0 generic "furniture"!)
    let ifc = format!(
        r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('ViewDefinition [ReferenceView_V1.2]'),'2;1');
FILE_NAME('mirror_fixtures.ifc','2026-12-30T10:00:00',(''),(''),'CAD','CAD','');
FILE_SCHEMA(('IFC4'));
ENDSEC;
DATA;
#1=IFCSIUNIT(*,.LENGTHUNIT.,$,.METRE.);
#2=IFCUNITASSIGNMENT((#1));
#3=IFCCARTESIANPOINT((0.,0.,0.));
#4=IFCDIRECTION((0.,0.,1.));
#5=IFCDIRECTION((1.,0.,0.));
#6=IFCAXIS2PLACEMENT3D(#3,#4,#5);
#7=IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.E-05,#6,$);
#8=IFCPROJECT('{pg}',$,'Mirror & Fixtures',$,$,$,$,(#7),#2);
#9=IFCLOCALPLACEMENT($,#6);
#10=IFCSITE('{sg}',$,'Site',$,$,#9,$,$,.ELEMENT.,$,$,$,$,$);
#11=IFCBUILDING('{bg}',$,'Bldg',$,$,#9,$,$,.ELEMENT.,$,$,$);
#12=IFCBUILDINGSTOREY('{st0g}',$,'GF',$,$,#9,$,'Ground',.ELEMENT.,0.00);
#13=IFCBUILDINGSTOREY('{st1g}',$,'GF_DUP',$,$,#9,$,'Dup',.ELEMENT.,0.03);
#14=IFCBUILDINGSTOREY('{st2g}',$,'L1',$,$,#9,$,'First',.ELEMENT.,3.00);
#15=IFCRELAGGREGATES('{ra1}',$,$,$,#8,(#10));
#16=IFCRELAGGREGATES('{ra2}',$,$,$,#10,(#11));
#17=IFCRELAGGREGATES('{ra3}',$,$,$,#11,(#12,#13,#14));

/* Unit closed box IfcFacetedBrep mapped with non-uniform mirrored scale (-1, 1, 1) */
#20=IFCCARTESIANPOINT((0.,0.,0.));
#21=IFCCARTESIANPOINT((1.,0.,0.));
#22=IFCCARTESIANPOINT((1.,1.,0.));
#23=IFCCARTESIANPOINT((0.,1.,0.));
#24=IFCCARTESIANPOINT((0.,0.,1.));
#25=IFCCARTESIANPOINT((1.,0.,1.));
#26=IFCCARTESIANPOINT((1.,1.,1.));
#27=IFCCARTESIANPOINT((0.,1.,1.));
#28=IFCPOLYLOOP((#20,#23,#22,#21));
#29=IFCPOLYLOOP((#24,#25,#26,#27));
#30=IFCPOLYLOOP((#20,#21,#25,#24));
#31=IFCPOLYLOOP((#21,#22,#26,#25));
#32=IFCPOLYLOOP((#22,#23,#27,#26));
#33=IFCPOLYLOOP((#23,#20,#24,#27));
#34=IFCFACEOUTERBOUND(#28,.T.);
#35=IFCFACEOUTERBOUND(#29,.T.);
#36=IFCFACEOUTERBOUND(#30,.T.);
#37=IFCFACEOUTERBOUND(#31,.T.);
#38=IFCFACEOUTERBOUND(#32,.T.);
#39=IFCFACEOUTERBOUND(#33,.T.);
#40=IFCFACE((#34));
#41=IFCFACE((#35));
#42=IFCFACE((#36));
#43=IFCFACE((#37));
#44=IFCFACE((#38));
#45=IFCFACE((#39));
#46=IFCCLOSEDSHELL((#40,#41,#42,#43,#44,#45));
#47=IFCFACETEDBREP(#46);
#48=IFCSHAPEREPRESENTATION(#7,'Body','Brep',(#47));
#49=IFCREPRESENTATIONMAP(#6,#48);
#50=IFCDIRECTION((0.,1.,0.));
#51=IFCCARTESIANTRANSFORMATIONOPERATOR3DNONUNIFORM(#5,#50,#3,-1.,#4,1.,1.);
#52=IFCMAPPEDITEM(#49,#51);
#53=IFCSHAPEREPRESENTATION(#7,'Body','MappedRepresentation',(#52));
#54=IFCPRODUCTDEFINITIONSHAPE($,$,(#53));
#55=IFCBUILDINGELEMENTPROXY('{pxg}',$,'MirroredBox',$,$,#9,#54,$,.NOTDEFINED.);

/* Fixtures (Hebrew & English names + IFC4 classes) placed across BOTH GF and GF_DUP! */
#60=IFCRECTANGLEPROFILEDEF(.AREA.,'FixProf',$,1.8,2.0);
#61=IFCEXTRUDEDAREASOLID(#60,#6,#4,0.55);
#62=IFCSHAPEREPRESENTATION(#7,'Body','SweptSolid',(#61));
#63=IFCPRODUCTDEFINITIONSHAPE($,$,(#62));
#70=IFCFURNITURE('{f1}',$,{he_bed},$,$,#9,#63,$,.BED.);
#71=IFCFURNISHINGELEMENT('{f2}',$,{he_sofa},$,$,#9,#63,$);
#72=IFCSANITARYTERMINAL('{f3}',$,{he_toilet},$,$,#9,#63,$,.TOILETPAN.);
#73=IFCSANITARYTERMINAL('{f4}',$,{he_sink},$,$,#9,#63,$,.WASHHANDBASIN.);
#74=IFCTRANSPORTELEMENT('{f5}',$,'Main Lift',$,$,#9,#63,$,.ELEVATOR.);
#75=IFCCOLUMN('{f6}',$,'C-101',$,$,#9,#63,$,.COLUMN.);
#76=IFCBEAM('{f7}',$,'B-101',$,$,#9,#63,$,.BEAM.);

#80=IFCRELCONTAINEDINSPATIALSTRUCTURE('{rc0}',$,$,$,(#55,#70,#71,#72),#12);
#81=IFCRELCONTAINEDINSPATIALSTRUCTURE('{rc1}',$,$,$,(#73,#74,#75,#76),#13);
ENDSEC;
END-ISO-10303-21;
"#,
        pg = g("mp"),
        sg = g("ms"),
        bg = g("mb"),
        st0g = g("mst0"),
        st1g = g("mst1"),
        st2g = g("mst2"),
        ra1 = g("mra1"),
        ra2 = g("mra2"),
        ra3 = g("mra3"),
        pxg = g("mpx"),
        he_bed = he_bed,
        he_sofa = he_sofa,
        he_toilet = he_toilet,
        he_sink = he_sink,
        f1 = g("mf1"),
        f2 = g("mf2"),
        f3 = g("mf3"),
        f4 = g("mf4"),
        f5 = g("mf5"),
        f6 = g("mf6"),
        f7 = g("mf7"),
        rc0 = g("mrc0"),
        rc1 = g("mrc1"),
    );

    assert!(validate_ifc(&ifc).valid);
    let mapped = read_ifc_with_meshes(&ifc).unwrap();
    let doc = &mapped.document;

    // 1. Duplicate datum storeys (0.00 m & 0.03 m) merged -> only 2 storeys remain, 0 orphans!
    assert_eq!(doc.building.storeys.len(), 2);
    assert_no_orphaned_storey_ids(doc);

    // 2. Mirrored IfcMappedItem box keeps outward winding (positive signed volume +1.0 m^3)
    let box_shape = &doc.shapes[0];
    let box_mesh = mapped.meshes.get(&box_shape.id).unwrap();
    let vol = mesh_signed_volume(box_mesh);
    assert!(
        (vol - 1.0).abs() < 1e-3,
        "mirrored IfcMappedItem must have positive outward volume +1.0 m^3, got {vol}"
    );

    // 3. Specific fixtures classified with 0 generic "furniture"
    let kinds: std::collections::BTreeSet<&str> = doc
        .building
        .fixtures
        .iter()
        .map(|f| f.kind.as_str())
        .collect();
    for expected in [
        "bed_double",
        "sofa",
        "toilet",
        "sink",
        "elevator",
        "column",
        "beam",
    ] {
        assert!(
            kinds.contains(expected),
            "missing fixture kind '{expected}'; got {kinds:?}"
        );
    }
    assert!(
        !kinds.contains("furniture"),
        "expected 0 generic 'furniture' fixtures, got {kinds:?}"
    );

    // Round-trip export passes validator with 0 errors and preserves fixtures
    let written = write_ifc(doc).expect("write_ifc exports fixtures cleanly");
    assert!(validate_ifc(&written.ifc_step).valid);
    let rt = read_ifc(&written.ifc_step).unwrap();
    assert_eq!(rt.document.building.fixtures.len(), 7);
    assert_no_orphaned_storey_ids(&rt.document);
}

#[test]
fn rotated_stair_flight_and_railing_pca_centerline() {
    use nimer_ifc::read_ifc_with_meshes;

    let g = |seed: &str| deterministic_ifc_guid(seed);
    let angle = 37.0_f64.to_radians();
    let (s, c) = angle.sin_cos();

    // Stair flight rotated 37°, run = 4.2 m along local +X, width = 1.2 m along local +Y
    // Railing rotated 37° with length 4.2 m (must NOT produce world AABB diagonal!)
    let ifc = format!(
        r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('ViewDefinition [ReferenceView_V1.2]'),'2;1');
FILE_NAME('rotated_stair.ifc','2026-12-30T10:00:00',(''),(''),'CAD','CAD','');
FILE_SCHEMA(('IFC4'));
ENDSEC;
DATA;
#1=IFCSIUNIT(*,.LENGTHUNIT.,$,.METRE.);
#2=IFCUNITASSIGNMENT((#1));
#3=IFCCARTESIANPOINT((0.,0.,0.));
#4=IFCDIRECTION((0.,0.,1.));
#5=IFCDIRECTION(({c:.10},{s:.10},0.));
#6=IFCAXIS2PLACEMENT3D(#3,#4,#5);
#7=IFCAXIS2PLACEMENT3D(#3,#4,$);
#8=IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.E-05,#7,$);
#9=IFCPROJECT('{pg}',$,'Rotated Stair',$,$,$,$,(#8),#2);
#10=IFCLOCALPLACEMENT($,#7);
#11=IFCSITE('{sg}',$,'Site',$,$,#10,$,$,.ELEMENT.,$,$,$,$,$);
#12=IFCBUILDING('{bg}',$,'Bldg',$,$,#10,$,$,.ELEMENT.,$,$,$);
#13=IFCBUILDINGSTOREY('{stg}',$,'GF',$,$,#10,$,'GF',.ELEMENT.,0.);
#14=IFCRELAGGREGATES('{ra1}',$,$,$,#9,(#11));
#15=IFCRELAGGREGATES('{ra2}',$,$,$,#11,(#12));
#16=IFCRELAGGREGATES('{ra3}',$,$,$,#12,(#13));

#20=IFCLOCALPLACEMENT(#10,#6);
#21=IFCCARTESIANPOINT((2.1,0.));
#22=IFCDIRECTION((1.,0.));
#23=IFCAXIS2PLACEMENT2D(#21,#22);
#24=IFCRECTANGLEPROFILEDEF(.AREA.,'FlProf',#23,4.2,1.2);
#25=IFCEXTRUDEDAREASOLID(#24,#7,#4,3.0);
#26=IFCSHAPEREPRESENTATION(#8,'Body','SweptSolid',(#25));
#27=IFCPRODUCTDEFINITIONSHAPE($,$,(#26));
#28=IFCSTAIRFLIGHT('{flg}',$,'FL-37',$,$,#20,#27,$,16,15,0.1875,0.28,.STRAIGHT.);

#30=IFCRECTANGLEPROFILEDEF(.AREA.,'RlProf',#23,4.2,0.06);
#31=IFCEXTRUDEDAREASOLID(#30,#7,#4,1.05);
#32=IFCSHAPEREPRESENTATION(#8,'Body','SweptSolid',(#31));
#33=IFCPRODUCTDEFINITIONSHAPE($,$,(#32));
#34=IFCRAILING('{rlg}',$,'RL-37',$,$,#20,#33,$,.HANDRAIL.);

#40=IFCRELCONTAINEDINSPATIALSTRUCTURE('{rc}',$,$,$,(#28,#34),#13);
ENDSEC;
END-ISO-10303-21;
"#,
        pg = g("rp"),
        sg = g("rs"),
        bg = g("rb"),
        stg = g("rst"),
        ra1 = g("rra1"),
        ra2 = g("rra2"),
        ra3 = g("rra3"),
        c = c,
        s = s,
        flg = g("rfl"),
        rlg = g("rrl"),
        rc = g("rrc"),
    );

    assert!(validate_ifc(&ifc).valid);
    let mapped = read_ifc_with_meshes(&ifc).unwrap();
    let fl = &mapped.document.building.stairs[0].flights[0];
    let fdx = fl.end[0] - fl.start[0];
    let fdy = fl.end[1] - fl.start[1];
    let f_ang = fdy.atan2(fdx).to_degrees();
    assert!(
        (f_ang - 37.0).abs() < 0.1,
        "expected stair flight angle 37°, got {f_ang}°"
    );
    assert!(
        (fdx.hypot(fdy) - 4.2).abs() < 0.01,
        "expected stair flight run 4.2 m, got {}",
        fdx.hypot(fdy)
    );
    assert!(
        (fl.width - 1.2).abs() < 0.01,
        "expected stair flight width 1.2 m, got {}",
        fl.width
    );

    let rl = &mapped.document.building.railings[0];
    let rdx = rl.path.last().unwrap()[0] - rl.path.first().unwrap()[0];
    let rdy = rl.path.last().unwrap()[1] - rl.path.first().unwrap()[1];
    let r_ang = rdy.atan2(rdx).to_degrees();
    assert!(
        (r_ang - 37.0).abs() < 0.1,
        "expected railing path angle 37°, got {r_ang}°"
    );
    assert!(
        (rdx.hypot(rdy) - 4.2).abs() < 0.01,
        "expected railing path length 4.2 m, got {}",
        rdx.hypot(rdy)
    );
}

#[test]
fn faceted_brep_angled_wall_face_pair_clustering_and_pca_railing() {
    let g = |seed: &str| deterministic_ifc_guid(seed);
    let angle = 1.37_f64.to_radians();
    let (s, c) = angle.sin_cos();
    let len = 8.0_f64;
    let half_t = 0.12_f64; // 0.24 m thick wall
    let pt = |u: f64, v: f64, z: f64| -> (f64, f64, f64) { (u * c - v * s, u * s + v * c, z) };

    let p0 = pt(0.0, -half_t, 0.0);
    let p1 = pt(len, -half_t, 0.0);
    let p2 = pt(len, half_t, 0.0);
    let p3 = pt(0.0, half_t, 0.0);
    let p4 = pt(0.0, -half_t, 2.9);
    let p5 = pt(len, -half_t, 2.9);
    let p6 = pt(len, half_t, 2.9);
    let p7 = pt(0.0, half_t, 2.9);

    let ifc = format!(
        r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('ViewDefinition [ReferenceView_V1.2]'),'2;1');
FILE_NAME('brep_angled.ifc','2026-12-30T10:00:00',(''),(''),'CAD','CAD','');
FILE_SCHEMA(('IFC4'));
ENDSEC;
DATA;
#1=IFCSIUNIT(*,.LENGTHUNIT.,$,.METRE.);
#2=IFCUNITASSIGNMENT((#1));
#3=IFCCARTESIANPOINT((0.,0.,0.));
#4=IFCDIRECTION((0.,0.,1.));
#5=IFCDIRECTION((1.,0.,0.));
#6=IFCAXIS2PLACEMENT3D(#3,#4,#5);
#7=IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.E-05,#6,$);
#8=IFCPROJECT('{pg}',$,'Brep Angled',$,$,$,$,(#7),#2);
#9=IFCLOCALPLACEMENT($,#6);
#10=IFCSITE('{sg}',$,'Site',$,$,#9,$,$,.ELEMENT.,$,$,$,$,$);
#11=IFCBUILDING('{bg}',$,'Bldg',$,$,#9,$,$,.ELEMENT.,$,$,$);
#12=IFCBUILDINGSTOREY('{stg}',$,'GF',$,$,#9,$,'GF',.ELEMENT.,0.);
#13=IFCRELAGGREGATES('{ra1}',$,$,$,#8,(#10));
#14=IFCRELAGGREGATES('{ra2}',$,$,$,#10,(#11));
#15=IFCRELAGGREGATES('{ra3}',$,$,$,#11,(#12));

#20=IFCCARTESIANPOINT(({:.8},{:.8},{:.8}));
#21=IFCCARTESIANPOINT(({:.8},{:.8},{:.8}));
#22=IFCCARTESIANPOINT(({:.8},{:.8},{:.8}));
#23=IFCCARTESIANPOINT(({:.8},{:.8},{:.8}));
#24=IFCCARTESIANPOINT(({:.8},{:.8},{:.8}));
#25=IFCCARTESIANPOINT(({:.8},{:.8},{:.8}));
#26=IFCCARTESIANPOINT(({:.8},{:.8},{:.8}));
#27=IFCCARTESIANPOINT(({:.8},{:.8},{:.8}));
#28=IFCPOLYLOOP((#20,#23,#22,#21));
#29=IFCPOLYLOOP((#24,#25,#26,#27));
#30=IFCPOLYLOOP((#20,#21,#25,#24));
#31=IFCPOLYLOOP((#21,#22,#26,#25));
#32=IFCPOLYLOOP((#22,#23,#27,#26));
#33=IFCPOLYLOOP((#23,#20,#24,#27));
#34=IFCFACEOUTERBOUND(#28,.T.);
#35=IFCFACEOUTERBOUND(#29,.T.);
#36=IFCFACEOUTERBOUND(#30,.T.);
#37=IFCFACEOUTERBOUND(#31,.T.);
#38=IFCFACEOUTERBOUND(#32,.T.);
#39=IFCFACEOUTERBOUND(#33,.T.);
#40=IFCFACE((#34));
#41=IFCFACE((#35));
#42=IFCFACE((#36));
#43=IFCFACE((#37));
#44=IFCFACE((#38));
#45=IFCFACE((#39));
#46=IFCCLOSEDSHELL((#40,#41,#42,#43,#44,#45));
#47=IFCFACETEDBREP(#46);
#48=IFCSHAPEREPRESENTATION(#7,'Body','Brep',(#47));
#49=IFCPRODUCTDEFINITIONSHAPE($,$,(#48));
#50=IFCWALL('{wg}',$,'W-BREP-137',$,$,#9,#49,$,.NOTDEFINED.);
#51=IFCRAILING('{rlg}',$,'RL-BREP-137',$,$,#9,#49,$,.GUARDRAIL.);
#52=IFCRELCONTAINEDINSPATIALSTRUCTURE('{rc}',$,$,$,(#50,#51),#12);
ENDSEC;
END-ISO-10303-21;
"#,
        p0.0,
        p0.1,
        p0.2,
        p1.0,
        p1.1,
        p1.2,
        p2.0,
        p2.1,
        p2.2,
        p3.0,
        p3.1,
        p3.2,
        p4.0,
        p4.1,
        p4.2,
        p5.0,
        p5.1,
        p5.2,
        p6.0,
        p6.1,
        p6.2,
        p7.0,
        p7.1,
        p7.2,
        pg = g("bp"),
        sg = g("bs"),
        bg = g("bb"),
        stg = g("bst"),
        ra1 = g("bra1"),
        ra2 = g("bra2"),
        ra3 = g("bra3"),
        wg = g("bw"),
        rlg = g("brl"),
        rc = g("brc"),
    );

    assert!(validate_ifc(&ifc).valid);
    let out = read_ifc(&ifc).unwrap();
    let w = &out.document.building.walls[0];
    let ws = w.axis[0].start_point();
    let we = w.axis[0].end_point();
    let wall_ang = (we[1] - ws[1]).atan2(we[0] - ws[0]).to_degrees();
    assert!(
        (wall_ang - 1.37).abs() < 0.02,
        "B-Rep face pair clustering must preserve exact 1.37° angle, got {wall_ang}°"
    );
    assert!(
        (w.axis[0].length() - 8.0).abs() < 1e-2,
        "expected length 8.0 m, got {}",
        w.axis[0].length()
    );
    assert!(
        (w.thickness.value - 0.24).abs() < 1e-3,
        "expected exact 0.24 m perpendicular face distance, got {}",
        w.thickness.value
    );

    let rl = &out.document.building.railings[0];
    let rdx = rl.path[1][0] - rl.path[0][0];
    let rdy = rl.path[1][1] - rl.path[0][1];
    let rl_ang = rdy.atan2(rdx).to_degrees();
    assert!(
        (rl_ang - 1.37).abs() < 0.1,
        "PCA railing centerline must preserve 1.37° angle (not AABB diagonal), got {rl_ang}°"
    );
}

#[test]
fn non_halfspace_bool_space_hole_slab_void_and_fixture_class() {
    let ifc = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('ViewDefinition [CoordinationView]'),'2;1');
FILE_NAME('regression.ifc','2026-12-30T00:00:00',(''),(''),'nimer-ifc','nimer-ifc','');
FILE_SCHEMA(('IFC4'));
ENDSEC;
DATA;
#1=IFCORGANIZATION($,'Org',$,$,$);
#2=IFCAPPLICATION(#1,'1.0','App','App');
#3=IFCPERSON($,'User',$,$,$,$,$,$);
#4=IFCPERSONANDORGANIZATION(#3,#1,$);
#5=IFCOWNERHISTORY(#4,#2,$,.NOCHANGE.,$,$,$,0);
#6=IFCSIUNIT(*,.LENGTHUNIT.,$,.METRE.);
#7=IFCSIUNIT(*,.AREAUNIT.,$,.SQUARE_METRE.);
#8=IFCSIUNIT(*,.VOLUMEUNIT.,$,.CUBIC_METRE.);
#9=IFCUNITASSIGNMENT((#6,#7,#8));
#10=IFCCARTESIANPOINT((0.,0.,0.));
#11=IFCDIRECTION((0.,0.,1.));
#12=IFCDIRECTION((1.,0.,0.));
#13=IFCAXIS2PLACEMENT3D(#10,#11,#12);
#14=IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.E-5,#13,$);
#15=IFCPROJECT('1000000000000000000001',#5,'Proj',$,$,$,$,(#14),#9);
#16=IFCLOCALPLACEMENT($,#13);
#17=IFCSITE('1000000000000000000002',#5,'Site',$,$,#16,$,$,.ELEMENT.,$,$,$,$,$);
#18=IFCLOCALPLACEMENT(#16,#13);
#19=IFCBUILDING('1000000000000000000003',#5,'Bldg',$,$,#18,$,$,.ELEMENT.,$,$,$);
#20=IFCLOCALPLACEMENT(#18,#13);
#21=IFCBUILDINGSTOREY('1000000000000000000004',#5,'L0',$,$,#20,$,$,.ELEMENT.,0.);
#22=IFCRELAGGREGATES('1000000000000000000005',#5,$,$,#15,(#17));
#23=IFCRELAGGREGATES('1000000000000000000006',#5,$,$,#17,(#19));
#24=IFCRELAGGREGATES('1000000000000000000007',#5,$,$,#19,(#21));

#30=IFCCARTESIANPOINT((0.,0.));
#31=IFCCARTESIANPOINT((6.,0.));
#32=IFCCARTESIANPOINT((6.,0.2));
#33=IFCCARTESIANPOINT((0.,0.2));
#34=IFCPOLYLINE((#30,#31,#32,#33,#30));
#35=IFCARBITRARYCLOSEDPROFILEDEF(.AREA.,$,#34);
#36=IFCEXTRUDEDAREASOLID(#35,#13,#11,3.);
#37=IFCCARTESIANPOINT((2.,0.,0.));
#38=IFCAXIS2PLACEMENT3D(#37,#11,#12);
#39=IFCRECTANGLEPROFILEDEF(.AREA.,$,#38,1.,0.4);
#40=IFCEXTRUDEDAREASOLID(#39,#13,#11,2.);
#41=IFCBOOLEANRESULT(.DIFFERENCE.,#36,#40);
#42=IFCSHAPEREPRESENTATION(#14,'Body','CSG',(#41));
#43=IFCPRODUCTDEFINITIONSHAPE($,$,(#42));
#44=IFCLOCALPLACEMENT(#20,#13);
#45=IFCWALL('1000000000000000000008',#5,'W_BOOL',$,$,#44,#43,$,.SOLIDWALL.);
#50=IFCCARTESIANPOINT((2.,-0.1,0.));
#51=IFCAXIS2PLACEMENT3D(#50,#11,#12);
#52=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,1.,0.4);
#53=IFCEXTRUDEDAREASOLID(#52,#13,#11,2.1);
#54=IFCSHAPEREPRESENTATION(#14,'Body','SweptSolid',(#53));
#55=IFCPRODUCTDEFINITIONSHAPE($,$,(#54));
#56=IFCLOCALPLACEMENT(#44,#51);
#57=IFCOPENINGELEMENT('1000000000000000000009',#5,'OP1',$,$,#56,#55,$,.OPENING.);
#58=IFCRELVOIDSELEMENT('1000000000000000000010',#5,$,$,#45,#57);

#60=IFCCARTESIANPOINT((0.,0.));
#61=IFCCARTESIANPOINT((6.,0.));
#62=IFCCARTESIANPOINT((6.,5.));
#63=IFCCARTESIANPOINT((0.,5.));
#64=IFCPOLYLINE((#60,#61,#62,#63,#60));
#65=IFCCARTESIANPOINT((2.,2.));
#66=IFCCARTESIANPOINT((4.,2.));
#67=IFCCARTESIANPOINT((4.,3.));
#68=IFCCARTESIANPOINT((2.,3.));
#69=IFCPOLYLINE((#65,#66,#67,#68,#65));
#70=IFCARBITRARYPROFILEDEFWITHVOIDS(.AREA.,$,#64,(#69));
#71=IFCEXTRUDEDAREASOLID(#70,#13,#11,2.8);
#72=IFCSHAPEREPRESENTATION(#14,'Body','SweptSolid',(#71));
#73=IFCPRODUCTDEFINITIONSHAPE($,$,(#72));
#74=IFCLOCALPLACEMENT(#20,#13);
#75=IFCSPACE('1000000000000000000011',#5,'S1',$,$,#74,#73,'Atrium',.ELEMENT.,$,$);
#76=IFCRELAGGREGATES('1000000000000000000012',#5,$,$,#21,(#75));

#80=IFCEXTRUDEDAREASOLID(#35,#13,#11,0.2);
#81=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,6.,4.);
#82=IFCCARTESIANPOINT((3.,2.,-0.2));
#83=IFCAXIS2PLACEMENT3D(#82,#11,#12);
#84=IFCEXTRUDEDAREASOLID(#81,#13,#11,0.2);
#85=IFCSHAPEREPRESENTATION(#14,'Body','SweptSolid',(#84));
#86=IFCPRODUCTDEFINITIONSHAPE($,$,(#85));
#87=IFCLOCALPLACEMENT(#20,#83);
#88=IFCSLAB('1000000000000000000013',#5,'SL1',$,$,#87,#86,$,.FLOOR.);
#89=IFCRECTANGLEPROFILEDEF(.AREA.,$,$,1.,1.);
#90=IFCCARTESIANPOINT((3.,2.,-0.3));
#91=IFCAXIS2PLACEMENT3D(#90,#11,#12);
#92=IFCEXTRUDEDAREASOLID(#89,#13,#11,0.5);
#93=IFCSHAPEREPRESENTATION(#14,'Body','SweptSolid',(#92));
#94=IFCPRODUCTDEFINITIONSHAPE($,$,(#93));
#95=IFCLOCALPLACEMENT(#20,#91);
#96=IFCOPENINGELEMENT('1000000000000000000014',#5,'SL_VOID',$,$,#95,#94,$,.OPENING.);
#97=IFCRELVOIDSELEMENT('1000000000000000000015',#5,$,$,#88,#96);

#100=IFCSANITARYTERMINAL('1000000000000000000016',#5,'OBJ1',$,$,#44,$,$,.CISTERN.);
#101=IFCFURNISHINGELEMENT('1000000000000000000017',#5,'OBJ2',$,$,#44,$,$,$);
#102=IFCRELCONTAINEDINSPATIALSTRUCTURE('1000000000000000000018',#5,$,$,(#45,#88,#100,#101),#21);

#110=IFCCARTESIANPOINT((0.,0.,2.5));
#111=IFCAXIS2PLACEMENT3D(#110,#11,#12);
#112=IFCPLANE(#111);
#113=IFCHALFSPACESOLID(#112,.F.);
#114=IFCCARTESIANPOINT((0.,0.,2.0));
#115=IFCAXIS2PLACEMENT3D(#114,#11,#12);
#116=IFCPLANE(#115);
#117=IFCHALFSPACESOLID(#116,.F.);
#118=IFCBOOLEANRESULT(.UNION.,#113,#117);
#119=IFCBOOLEANCLIPPINGRESULT(.DIFFERENCE.,#36,#118);
#120=IFCSHAPEREPRESENTATION(#14,'Body','CSG',(#119));
#121=IFCPRODUCTDEFINITIONSHAPE($,$,(#120));
#122=IFCWALL('1000000000000000000019',#5,'W_NESTED',$,$,#44,#121,$,.SOLIDWALL.);
#123=IFCRELCONTAINEDINSPATIALSTRUCTURE('1000000000000000000020',#5,$,$,(#122),#21);
ENDSEC;
END-ISO-10303-21;
"#;

    let mapped = nimer_ifc::read_ifc_with_meshes(ifc).expect("read regression ifc");
    // 1. Non-halfspace boolean wall cuts opening and reports Approximated.
    assert!(
        mapped.report.counts.approximated >= 1,
        "expected Approximated report item for non-halfspace boolean operand, got {:?}",
        mapped.report.counts
    );
    let w_bool = mapped
        .document
        .building
        .walls
        .iter()
        .find(|w| w.label == "W_BOOL")
        .unwrap();
    let w_bool_mesh = mapped.meshes.get(&w_bool.id).expect("wall mesh");
    assert!(!w_bool_mesh.is_empty());
    // 2. Nested IfcBooleanResult A - (H1 U H2) clips down to z <= 2.0 m.
    let w_nested = mapped
        .document
        .building
        .walls
        .iter()
        .find(|w| w.label == "W_NESTED")
        .unwrap();
    let (_, nmx) = mapped.meshes[&w_nested.id].bbox().unwrap();
    assert!(
        nmx[2] <= 2.01,
        "nested boolean union clip must cut wall to z<=2.0, got {}",
        nmx[2]
    );
    // 3. Space area subtracts inner hole (6*5 - 2*1 = 28.0 m²).
    let sp = &mapped.document.building.spaces[0];
    assert!(
        (sp.area_m2 - 28.0).abs() < 1e-2,
        "space area must subtract inner hole loop (expected 28.0, got {})",
        sp.area_m2
    );
    // 4. Slab void punches hole into slab mesh (more triangles than unholed 12-tri box).
    let sl = &mapped.document.building.slabs[0];
    assert_eq!(sl.holes.len(), 1);
    assert!(
        mapped.meshes[&sl.id].indices.len() > 12,
        "slab void must be cut into slab 3D mesh, got {} tris",
        mapped.meshes[&sl.id].indices.len()
    );
    // 5. Generic fixtures preserve IFC class / PredefinedType instead of "furniture"/"sink".
    let obj1 = mapped
        .document
        .building
        .fixtures
        .iter()
        .find(|f| f.label == "OBJ1")
        .unwrap();
    let obj2 = mapped
        .document
        .building
        .fixtures
        .iter()
        .find(|f| f.label == "OBJ2")
        .unwrap();
    assert_eq!(obj1.kind, "ifcsanitaryterminal:cistern");
    assert_eq!(obj2.kind, "ifcfurnishingelement");
}

#[test]
fn v033_curtain_wall_aggregation_and_fixture_sill_elevation() {
    let ifc = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('ViewDefinition [ReferenceView]'),'2;1');
FILE_NAME('curtain_and_upper_cabinet.ifc','2026-12-30T00:00:00',(''),(''),'nimer-ifc','nimer-ifc','');
FILE_SCHEMA(('IFC4'));
ENDSEC;
DATA;
#1=IFCPERSON($,'Arch',$,$,$,$,$,$);
#2=IFCORGANIZATION($,'Studio',$,$,$);
#3=IFCPERSONANDORGANIZATION(#1,#2,$);
#4=IFCAPPLICATION(#2,'1.0','NimerTest','NT');
#5=IFCOWNERHISTORY(#3,#4,$,.NOCHANGE.,$,$,$,0);
#6=IFCSIUNIT(*,.LENGTHUNIT.,$,.METRE.);
#7=IFCSIUNIT(*,.AREAUNIT.,$,.SQUARE_METRE.);
#8=IFCSIUNIT(*,.VOLUMEUNIT.,$,.CUBIC_METRE.);
#9=IFCUNITASSIGNMENT((#6,#7,#8));
#10=IFCCARTESIANPOINT((0.,0.,0.));
#11=IFCDIRECTION((0.,0.,1.));
#12=IFCDIRECTION((1.,0.,0.));
#13=IFCAXIS2PLACEMENT3D(#10,#11,#12);
#14=IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.E-5,#13,$);
#15=IFCLOCALPLACEMENT($,#13);
#16=IFCPROJECT('1000000000000000000101',#5,'P',$,$,$,$,(#14),#9);
#17=IFCSITE('1000000000000000000102',#5,'S',$,$,#15,$,$,.ELEMENT.,$,$,$,$,$);
#18=IFCRELAGGREGATES('1000000000000000000103',#5,$,$,#16,(#17));
#19=IFCBUILDING('1000000000000000000104',#5,'B',$,$,#15,$,$,.ELEMENT.,$,$,$);
#20=IFCRELAGGREGATES('1000000000000000000105',#5,$,$,#17,(#19));
#21=IFCBUILDINGSTOREY('1000000000000000000106',#5,'L1',$,$,#15,$,$,.ELEMENT.,3.0);
#22=IFCRELAGGREGATES('1000000000000000000107',#5,$,$,#19,(#21));
#23=IFCLOCALPLACEMENT(#15,#13);
#24=IFCCARTESIANPOINT((0.,0.,3.0));
#25=IFCAXIS2PLACEMENT3D(#24,#11,#12);
#26=IFCLOCALPLACEMENT($,#25);
#27=IFCCURTAINWALL('1000000000000000000108',#5,'CW-West',$,$,#26,$,$,.NOTDEFINED.);
#28=IFCCARTESIANPOINT((2.0,0.0));
#29=IFCAXIS2PLACEMENT2D(#28,$);
#30=IFCRECTANGLEPROFILEDEF(.AREA.,'PlateProf',#29,4.0,0.08);
#31=IFCEXTRUDEDAREASOLID(#30,#13,#11,2.8);
#32=IFCSHAPEREPRESENTATION(#14,'Body','SweptSolid',(#31));
#33=IFCPRODUCTDEFINITIONSHAPE($,$,(#32));
#34=IFCPLATE('1000000000000000000109',#5,'CW-Plate-1',$,$,#26,#33,$,.CURTAIN_PANEL.);
#35=IFCRELAGGREGATES('1000000000000000000110',#5,$,$,#27,(#34));
#36=IFCPROPERTYSINGLEVALUE('IsExternal',$,IFCBOOLEAN(.T.),$);
#37=IFCPROPERTYSET('1000000000000000000111',#5,'Pset_CurtainWallCommon',$,(#36));
#38=IFCRELDEFINESBYPROPERTIES('1000000000000000000112',#5,$,$,(#27),#37);
#39=IFCCARTESIANPOINT((1.0,1.0,4.45));
#40=IFCAXIS2PLACEMENT3D(#39,#11,#12);
#41=IFCLOCALPLACEMENT($,#40);
#42=IFCCARTESIANPOINT((0.,0.));
#43=IFCAXIS2PLACEMENT2D(#42,$);
#44=IFCRECTANGLEPROFILEDEF(.AREA.,'UpperCabProf',#43,1.2,0.35);
#45=IFCEXTRUDEDAREASOLID(#44,#13,#11,0.65);
#46=IFCSHAPEREPRESENTATION(#14,'Body','SweptSolid',(#45));
#47=IFCPRODUCTDEFINITIONSHAPE($,$,(#46));
#48=IFCFURNISHINGELEMENT('1000000000000000000113',#5,'Upper Cabinet-Wall',$,$,#41,#47,$);
#49=IFCRELCONTAINEDINSPATIALSTRUCTURE('1000000000000000000114',#5,$,$,(#27,#48),#21);
ENDSEC;
END-ISO-10303-21;
"#;

    let mapped = nimer_ifc::read_ifc_with_meshes(ifc).expect("read curtain wall + cabinet ifc");
    assert_eq!(mapped.document.building.walls.len(), 1);
    let cw = &mapped.document.building.walls[0];
    assert_eq!(cw.role.value, WallRole::Curtain);
    assert!(cw.exterior.value);
    assert!((cw.height.value - 2.8).abs() < 1e-2);
    assert!(!mapped.meshes[&cw.id].is_empty());

    // Round-trip preserves curtain wall entity and role.
    let written = nimer_ifc::write_ifc(&mapped.document).expect("write round-trip ifc");
    assert!(written.ifc_step.contains("IFCCURTAINWALL("));
    let rt = nimer_ifc::read_ifc(&written.ifc_step).expect("re-read round-trip ifc");
    assert_eq!(rt.document.building.walls.len(), 1);
    assert_eq!(rt.document.building.walls[0].role.value, WallRole::Curtain);

    // Wall-mounted upper cabinet keeps real sill elevation relative to storey (4.45 - 3.0 = 1.45 m)
    // and real mesh-derived dimensions.
    assert_eq!(mapped.document.building.fixtures.len(), 1);
    let fx = &mapped.document.building.fixtures[0];
    assert!((fx.sill_m - 1.45).abs() < 1e-3, "got sill_m={}", fx.sill_m);
    assert!((fx.width - 1.2).abs() < 1e-3, "got width={}", fx.width);
    assert!((fx.depth - 0.35).abs() < 1e-3, "got depth={}", fx.depth);
    assert!((fx.height - 0.65).abs() < 1e-3, "got height={}", fx.height);

    // Backwards-compatible serde: Fixture JSON without `sill_m` defaults to 0.0.
    let mut val = serde_json::to_value(fx).expect("serialize fixture");
    val.as_object_mut().unwrap().remove("sill_m");
    let decoded: nimer_ifc::model::Fixture =
        serde_json::from_value(val).expect("deserialize fixture without sill_m");
    assert_eq!(decoded.sill_m, 0.0);
}

#[test]
fn fixture_classification_chairs_armchairs_desk_and_symmetric_wall_joins() {
    let ifc = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('ViewDefinition [CoordinationView]'),'2;1');
FILE_NAME('chairs_and_joins.ifc','2026-12-31T00:00:00',(''),(''),'nimer-ifc','','');
FILE_SCHEMA(('IFC4'));
ENDSEC;
DATA;
#1=IFCPROJECT('1000000000000000000201',#5,'P',$,$,$,$,(#10),#7);
#2=IFCSIUNIT(*,.LENGTHUNIT.,$,.METRE.);
#3=IFCSIUNIT(*,.AREAUNIT.,$,.SQUARE_METRE.);
#4=IFCSIUNIT(*,.VOLUMEUNIT.,$,.CUBIC_METRE.);
#5=IFCOWNERHISTORY(#6,#6,$,.ADDED.,$,$,$,0);
#6=IFCPERSONANDORGANIZATION($,$,$);
#7=IFCUNITASSIGNMENT((#2,#3,#4));
#8=IFCCARTESIANPOINT((0.,0.,0.));
#9=IFCDIRECTION((0.,0.,1.));
#10=IFCDIRECTION((1.,0.,0.));
#11=IFCAXIS2PLACEMENT3D(#8,#9,#10);
#12=IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.E-05,#11,$);
#13=IFCGEOMETRICREPRESENTATIONSUBCONTEXT('Body','Model',*,*,*,*,#12,$,.MODEL_VIEW.,$);
#14=IFCLOCALPLACEMENT($,#11);
#15=IFCSITE('1000000000000000000202',#5,'Site',$,$,#14,$,$,.ELEMENT.,$,$,$,$,$);
#16=IFCBUILDING('1000000000000000000203',#5,'Bldg',$,$,#14,$,$,.ELEMENT.,$,$,$);
#17=IFCBUILDINGSTOREY('1000000000000000000204',#5,'Ground',$,$,#14,$,$,.ELEMENT.,0.);
#18=IFCRELAGGREGATES('1000000000000000000205',#5,$,$,#1,(#15));
#19=IFCRELAGGREGATES('1000000000000000000206',#5,$,$,#15,(#16));
#20=IFCRELAGGREGATES('1000000000000000000207',#5,$,$,#16,(#17));
#21=IFCCARTESIANPOINT((0.,0.));
#22=IFCAXIS2PLACEMENT2D(#21,$);
#23=IFCRECTANGLEPROFILEDEF(.AREA.,'Seat',#22,0.5,0.5);
#24=IFCEXTRUDEDAREASOLID(#23,#11,#9,0.9);
#25=IFCSHAPEREPRESENTATION(#13,'Body','SweptSolid',(#24));
#26=IFCPRODUCTDEFINITIONSHAPE($,$,(#25));
#27=IFCEXTRUDEDAREASOLID(#23,#11,#9,0.45);
#28=IFCSHAPEREPRESENTATION(#13,'Body','SweptSolid',(#27));
#29=IFCPRODUCTDEFINITIONSHAPE($,$,(#28));
#30=IFCFURNISHINGELEMENT('1000000000000000000210',#5,'Chair - Dining:1',$,$,#14,#26,$);
#31=IFCFURNISHINGELEMENT('1000000000000000000211',#5,'Furniture_Chair_Viper:2',$,$,#14,#26,$);
#32=IFCFURNISHINGELEMENT('1000000000000000000212',#5,'Bar Stool:3',$,$,#14,#26,$);
#33=IFCFURNISHINGELEMENT('1000000000000000000213',#5,'\X2\05DB05D905E105D0\X0\ \X2\05D005D505DB05DC\X0\',$,$,#14,#26,$);
#34=IFCFURNISHINGELEMENT('1000000000000000000214',#5,'Armchair Lounge',$,$,#14,#26,$);
#35=IFCFURNISHINGELEMENT('1000000000000000000215',#5,'\X2\05DB05D505E805E105D4\X0\',$,$,#14,#26,$);
#36=IFCFURNISHINGELEMENT('1000000000000000000216',#5,'Wheelchair Access',$,$,#14,#26,$);
#37=IFCFURNISHINGELEMENT('1000000000000000000217',#5,'Furniture_Table_Dining_w-Chairs_Rectangular',$,$,#14,#26,$);
#38=IFCFURNISHINGELEMENT('1000000000000000000218',#5,'Furniture_Desk:1525x762mm',$,$,#14,#26,$);
#39=IFCFURNISHINGELEMENT('1000000000000000000219',#5,'\X2\05E905D505DC05D705DF\X0\ \X2\05E205D105D505D305D4\X0\',$,$,#14,#26,$);
#40=IFCFURNISHINGELEMENT('1000000000000000000220',#5,'Work Table Tall',$,$,#14,#26,$);
#41=IFCFURNISHINGELEMENT('1000000000000000000221',#5,'Side Table Low',$,$,#14,#29,$);
#50=IFCCARTESIANPOINT((0.,0.,0.));
#51=IFCAXIS2PLACEMENT3D(#50,#9,#10);
#52=IFCLOCALPLACEMENT(#14,#51);
#53=IFCPOLYLINE((#21,#54));
#54=IFCCARTESIANPOINT((10.,0.));
#55=IFCSHAPEREPRESENTATION(#13,'Axis','Curve2D',(#53));
#56=IFCRECTANGLEPROFILEDEF(.AREA.,'W1',#22,10.,0.29);
#57=IFCCARTESIANPOINT((5.,0.,0.));
#58=IFCAXIS2PLACEMENT3D(#57,#9,#10);
#59=IFCEXTRUDEDAREASOLID(#56,#58,#9,2.8);
#60=IFCSHAPEREPRESENTATION(#13,'Body','SweptSolid',(#59));
#61=IFCPRODUCTDEFINITIONSHAPE($,$,(#55,#60));
#62=IFCWALL('1000000000000000000230',#5,'NorthExt',$,$,#52,#61,$);
#63=IFCCARTESIANPOINT((9.855,-0.145,0.));
#64=IFCDIRECTION((0.,-1.,0.));
#65=IFCAXIS2PLACEMENT3D(#63,#9,#64);
#66=IFCLOCALPLACEMENT(#14,#65);
#67=IFCCARTESIANPOINT((5.,0.));
#68=IFCPOLYLINE((#21,#67));
#69=IFCSHAPEREPRESENTATION(#13,'Axis','Curve2D',(#68));
#70=IFCRECTANGLEPROFILEDEF(.AREA.,'W2',#22,5.,0.29);
#71=IFCCARTESIANPOINT((2.5,0.,0.));
#72=IFCAXIS2PLACEMENT3D(#71,#9,#10);
#73=IFCEXTRUDEDAREASOLID(#70,#72,#9,2.8);
#74=IFCSHAPEREPRESENTATION(#13,'Body','SweptSolid',(#73));
#75=IFCPRODUCTDEFINITIONSHAPE($,$,(#69,#74));
#76=IFCWALL('1000000000000000000231',#5,'EastExt',$,$,#66,#75,$);
#77=IFCCARTESIANPOINT((4.0,-0.145,0.));
#78=IFCAXIS2PLACEMENT3D(#77,#9,#64);
#79=IFCLOCALPLACEMENT(#14,#78);
#80=IFCCARTESIANPOINT((4.,0.));
#81=IFCPOLYLINE((#21,#80));
#82=IFCSHAPEREPRESENTATION(#13,'Axis','Curve2D',(#81));
#83=IFCRECTANGLEPROFILEDEF(.AREA.,'W3',#22,4.,0.095);
#84=IFCCARTESIANPOINT((2.,0.,0.));
#85=IFCAXIS2PLACEMENT3D(#84,#9,#10);
#86=IFCEXTRUDEDAREASOLID(#83,#85,#9,2.8);
#87=IFCSHAPEREPRESENTATION(#13,'Body','SweptSolid',(#86));
#88=IFCPRODUCTDEFINITIONSHAPE($,$,(#82,#87));
#89=IFCWALL('1000000000000000000232',#5,'ThinPartn',$,$,#79,#88,$);
#90=IFCCARTESIANPOINT((0.,-0.30,0.));
#91=IFCAXIS2PLACEMENT3D(#90,#9,#10);
#92=IFCLOCALPLACEMENT(#14,#91);
#93=IFCPOLYLINE((#21,#54));
#94=IFCSHAPEREPRESENTATION(#13,'Axis','Curve2D',(#93));
#95=IFCRECTANGLEPROFILEDEF(.AREA.,'W4',#22,10.,0.29);
#96=IFCEXTRUDEDAREASOLID(#95,#58,#9,2.8);
#97=IFCSHAPEREPRESENTATION(#13,'Body','SweptSolid',(#96));
#98=IFCPRODUCTDEFINITIONSHAPE($,$,(#94,#97));
#99=IFCWALL('1000000000000000000233',#5,'ParallelFurring',$,$,#92,#98,$);
#100=IFCRELCONTAINEDINSPATIALSTRUCTURE('1000000000000000000240',#5,$,$,(#30,#31,#32,#33,#34,#35,#36,#37,#38,#39,#40,#41,#62,#76,#89,#99),#17);
ENDSEC;
END-ISO-10303-21;
"#;

    let res = nimer_ifc::read_ifc(ifc).expect("read chairs and joins ifc");
    let kind_of = |substr: &str| {
        res.document
            .building
            .fixtures
            .iter()
            .find(|f| f.label.contains(substr))
            .unwrap_or_else(|| panic!("missing fixture matching {substr}"))
            .kind
            .as_str()
    };
    assert_eq!(kind_of("Chair - Dining"), "chair");
    assert_eq!(kind_of("Furniture_Chair_Viper"), "chair");
    assert_eq!(kind_of("Bar Stool"), "chair");
    assert_eq!(kind_of("כיסא אוכל"), "chair");
    assert_eq!(kind_of("Armchair Lounge"), "armchair");
    assert_eq!(kind_of("כורסה"), "armchair");
    assert_eq!(kind_of("Wheelchair"), "ifcfurnishingelement");
    assert_eq!(kind_of("Table_Dining_w-Chairs"), "dining_table");
    assert_eq!(kind_of("Furniture_Desk"), "desk");
    assert_eq!(kind_of("שולחן עבודה"), "desk");
    assert_eq!(kind_of("Work Table Tall"), "dining_table");
    assert_eq!(kind_of("Side Table Low"), "coffee_table");

    let wall_of = |label: &str| {
        res.document
            .building
            .walls
            .iter()
            .find(|w| w.label == label)
            .unwrap_or_else(|| panic!("missing wall {label}"))
    };
    let north = wall_of("NorthExt");
    let east = wall_of("EastExt");
    let partn = wall_of("ThinPartn");
    let parallel = wall_of("ParallelFurring");
    assert!(
        north
            .joins
            .iter()
            .any(|j| j.wall == east.id && j.kind == nimer_ifc::model::JoinKind::L),
        "NorthExt should L-join EastExt: {:?}",
        north.joins
    );
    assert!(
        east.joins
            .iter()
            .any(|j| j.wall == north.id && j.kind == nimer_ifc::model::JoinKind::L),
        "EastExt should L-join NorthExt: {:?}",
        east.joins
    );
    assert!(
        partn
            .joins
            .iter()
            .any(|j| j.wall == north.id && j.kind == nimer_ifc::model::JoinKind::T),
        "ThinPartn should T-join NorthExt: {:?}",
        partn.joins
    );
    assert!(
        parallel.joins.iter().all(|j| j.wall != north.id),
        "ParallelFurring must not spuriously join NorthExt: {:?}",
        parallel.joins
    );
}
