// Copyright (c) 2026 DraftCraft Engineering Ventures {D.E.V.} and contributors.
// SPDX-License-Identifier: MIT OR Apache-2.0

use serde_json::{Value, json};

use super::*;

const YEARS: [&str; 6] = ["2000", "2004", "2007", "2010", "2013", "2018"];

/// What SolidCraft 0.54 answered about a test design (`scripts/fixtures.py`).
fn fixture(case: &str) -> Value {
    let path = format!("{}/tests-data/{case}.json", env!("CARGO_MANIFEST_DIR"));
    serde_json::from_str(&std::fs::read_to_string(&path).expect("fixture")).expect("fixture JSON")
}

/// `run` answering from a fixture, as SolidCraft would.
fn host(data: &Value) -> impl FnMut(&str, Value) -> Result<Value, String> + '_ {
    move |command: &str, args: Value| {
        if command == "document.inspect" {
            return Ok(data["document.inspect"].clone());
        }
        if command == "sketch.inspect" {
            let id = args["sketch"].as_u64().ok_or("no sketch")?;
            return data["sketches"].get(id.to_string()).cloned().ok_or_else(|| format!("sketch {id} was not asked for"));
        }
        let body = args.get("body").or_else(|| args.get("bodies").and_then(|b| b.get(0))).and_then(Value::as_str).ok_or("no body")?;
        data["bodies"][body].get(command).cloned().ok_or_else(|| format!("{command} was not asked for {body}"))
    }
}

/// The measured volumes of a fixture's bodies.
fn volumes(data: &Value) -> Vec<f64> {
    data["document.inspect"]["bodies"]
        .as_array()
        .expect("bodies")
        .iter()
        .map(|b| data["bodies"][b["name"].as_str().expect("name")]["inspect.measure"]["bodies"][0]["volume_mm3"].as_f64().expect("volume"))
        .collect()
}

/// A DXF's entities as (type, groups), from its ENTITIES section.
fn dxf_entities(text: &str) -> Vec<(String, Vec<(i32, String)>)> {
    let lines: Vec<&str> = text.lines().map(str::trim).collect();
    let pairs: Vec<(i32, String)> = lines.chunks(2).filter_map(|c| Some((c.first()?.parse().ok()?, c.get(1)?.to_string()))).collect();
    let start = pairs.iter().position(|(c, v)| *c == 2 && v == "ENTITIES").expect("ENTITIES");
    let mut out: Vec<(String, Vec<(i32, String)>)> = Vec::new();
    for (c, v) in &pairs[start + 1..] {
        if *c == 0 {
            if v == "ENDSEC" {
                break;
            }
            out.push((v.clone(), Vec::new()));
        } else if let Some(last) = out.last_mut() {
            last.1.push((*c, v.clone()));
        }
    }
    out
}

fn f(groups: &[(i32, String)], code: i32) -> f64 {
    groups.iter().find(|(c, _)| *c == code).and_then(|(_, v)| v.parse().ok()).unwrap_or(0.0)
}
fn fs(groups: &[(i32, String)], code: i32) -> Vec<f64> {
    groups.iter().filter(|(c, _)| *c == code).filter_map(|(_, v)| v.parse().ok()).collect()
}

/// The ACIS of a DXF's 3DSOLIDs: SAT from the entity, or SAB from the data store by handle.
fn dxf_solids(text: &str) -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    let lines: Vec<&str> = text.lines().map(str::trim).collect();
    let pairs: Vec<(i32, String)> = lines.chunks(2).filter_map(|c| Some((c.first()?.parse().ok()?, c.get(1)?.to_string()))).collect();
    let store: Vec<(String, Vec<u8>)> = {
        let mut recs = Vec::new();
        let mut i = 0;
        while i < pairs.len() {
            if pairs[i] == (0, "ACDSRECORD".to_string()) {
                let mut h = String::new();
                let mut data = Vec::new();
                let mut j = i + 1;
                while j < pairs.len() && pairs[j].0 != 0 {
                    match pairs[j].0 {
                        320 => h = pairs[j].1.clone(),
                        310 => data.extend((0..pairs[j].1.len() / 2).map(|k| u8::from_str_radix(&pairs[j].1[2 * k..2 * k + 2], 16).expect("hex"))),
                        _ => {}
                    }
                    j += 1;
                }
                if !data.is_empty() {
                    recs.push((h, data));
                }
                i = j;
            } else {
                i += 1;
            }
        }
        recs
    };
    for (kind, g) in dxf_entities(text) {
        if kind != "3DSOLID" {
            continue;
        }
        let handle = g.iter().find(|(c, _)| *c == 5).map(|(_, v)| v.clone()).unwrap_or_default();
        if let Some((_, d)) = store.iter().find(|(h, _)| *h == handle) {
            out.push(d.clone());
            continue;
        }
        let mut sat = String::new();
        for (c, v) in &g {
            match c {
                1 => {
                    if !sat.is_empty() {
                        sat.push('\n');
                    }
                    sat.push_str(&v.replace("^ ", "^"));
                }
                3 => sat.push_str(&v.replace("^ ", "^")),
                _ => {}
            }
        }
        sat.push('\n');
        out.push(sat.chars().map(|c| if ('!'..='~').contains(&c) { char::from(159 - c as u8) } else { c }).collect::<String>().into_bytes());
    }
    out
}

/// Every solid of every test design is written, in every version, as ACIS that reads back as a
/// solid of SolidCraft's volume; DWG and DXF alike.
#[test]
fn every_test_design_writes_its_solids_in_every_version() {
    for case in ["plate", "fillets", "slanted-hole", "pipe", "primitives", "drawing"] {
        let data = fixture(case);
        let want = volumes(&data);
        for year in YEARS {
            let opts = json!({"version": year}).to_string();
            // DXF: the solids' ACIS, from the entity or the data store, reads back.
            let dxf = export(host(&data), "dxf", &opts).unwrap_or_else(|e| panic!("{case} {year}: {e}"));
            let text = String::from_utf8_lossy(&dxf);
            let solids = dxf_solids(&text);
            assert_eq!(solids.len(), want.len(), "{case} {year}: solids in the DXF");
            for (acis, want) in solids.iter().zip(&want) {
                let back = acis::to_step(acis, case).unwrap_or_else(|e| panic!("{case} {year}: {e}"));
                let (bodies, failures) = acis::step_solids(&back.step).expect("STEP");
                assert!(failures.is_empty(), "{case} {year}: {failures:?}");
                let got: f64 = bodies.iter().map(|b| b.volume(1e-7).expect("volume")).sum();
                assert!((got - want).abs() <= 1e-6 * want, "{case} {year}: {got} != {want}");
            }
            // DWG: every solid is in model space, and from 2013 its SAB is in the data store.
            let dwg = export(host(&data), "dwg", &opts).unwrap_or_else(|e| panic!("{case} {year} dwg: {e}"));
            let d = draftcraft_dwg::read_bytes(&dwg).unwrap_or_else(|e| panic!("{case} {year}: {e}"));
            let n = d.model_space_entities().iter().filter(|o| o.type_name == "3DSOLID").count();
            assert_eq!(n, want.len(), "{case} {year}: 3DSOLIDs in the DWG");
            if year >= "2013" {
                let file = draftcraft_dwg::file::DwgFile::open(&dwg).expect("open");
                let store = draftcraft_dwg::datastore::read(file.section("AcDb:AcDsPrototype_1b").expect("data store")).expect("store");
                let sabs: Vec<_> = store.records_of(draftcraft_dwg::datastore::ASM_SCHEMA).collect();
                assert_eq!(sabs.len(), want.len(), "{case} {year}: data store records");
                for (r, want) in sabs.iter().zip(&want) {
                    let back = acis::to_step(&r.data, case).unwrap_or_else(|e| panic!("{case} {year}: {e}"));
                    let (bodies, _) = acis::step_solids(&back.step).expect("STEP");
                    let got: f64 = bodies.iter().map(|b| b.volume(1e-7).expect("volume")).sum();
                    assert!((got - want).abs() <= 1e-6 * want, "{case} {year} dwg: {got} != {want}");
                }
            }
        }
    }
}

/// The world point of an entity's OCS point (AutoCAD's arbitrary axis rule).
fn wcs(p: [f64; 3], n: [f64; 3]) -> [f64; 3] {
    let n = if n == [0.0, 0.0, 0.0] { [0.0, 0.0, 1.0] } else { n };
    let w = if n[0].abs() < 1.0 / 64.0 && n[1].abs() < 1.0 / 64.0 { [0.0, 1.0, 0.0] } else { [0.0, 0.0, 1.0] };
    let cross = |a: [f64; 3], b: [f64; 3]| [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    let unit = |a: [f64; 3]| {
        let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
        [a[0] / l, a[1] / l, a[2] / l]
    };
    let ax = unit(cross(w, n));
    let ay = unit(cross(n, ax));
    [0, 1, 2].map(|i| ax[i] * p[0] + ay[i] * p[1] + n[i] * p[2])
}

fn near(a: [f64; 3], b: [f64; 3]) -> bool {
    (0..3).all(|i| (a[i] - b[i]).abs() < 1e-9)
}

/// Each sketch's curves are in the drawing where they are in the model: on XY, on XZ (which
/// faces −Y), raised above XY, and on a tilted plane.
#[test]
fn sketches_are_written_where_they_are_in_the_model() {
    let data = fixture("drawing");
    for year in YEARS {
        let dxf = export(host(&data), "dxf", &json!({"version": year}).to_string()).expect("export");
        let ents = dxf_entities(&String::from_utf8_lossy(&dxf));
        let on = |layer: &str| -> Vec<&(String, Vec<(i32, String)>)> {
            ents.iter().filter(|(_, g)| g.iter().any(|(c, v)| *c == 8 && v == layer)).collect()
        };
        let kinds = |layer: &str| -> Vec<String> {
            let mut k: Vec<String> = on(layer).iter().map(|(t, _)| t.clone()).collect();
            k.sort();
            k
        };
        assert_eq!(kinds("Plate outline"), ["ARC", "CIRCLE", "ELLIPSE", "LINE", "LINE", "LINE", "LINE", "SPLINE", "SPLINE", "SPLINE"], "{year}");
        assert_eq!(kinds("Side"), ["ARC", "CIRCLE", "LINE"], "{year}");
        assert_eq!(kinds("Raised"), ["CIRCLE", "SPLINE"], "{year}");
        assert_eq!(kinds("Tilted"), ["CIRCLE", "ELLIPSE", "LINE", "LINE", "SPLINE"], "{year}");
        assert_eq!(kinds("Body1"), ["3DSOLID"], "{year}");
        let circle = |layer: &str| -> ([f64; 3], f64) {
            let (_, g) = on(layer).into_iter().find(|(t, _)| t == "CIRCLE").expect("circle");
            (wcs([f(g, 10), f(g, 20), f(g, 30)], [f(g, 210), f(g, 220), f(g, 230)]), f(g, 40))
        };
        // Sketch (40, 60) r 11 on XY; (25, 15) r 5 on XZ, whose y is −Z; (10, 10) r 4 at z 40;
        // (15, 10) r 3 on the plane through (300, 0, 0) with x along (0.6, 0, 0.8).
        assert!(near(circle("Plate outline").0, [40.0, 60.0, 0.0]) && circle("Plate outline").1 == 11.0, "{year}");
        assert!(near(circle("Side").0, [25.0, 0.0, -15.0]) && circle("Side").1 == 5.0, "{year}: {:?}", circle("Side"));
        assert!(near(circle("Raised").0, [10.0, 10.0, 40.0]), "{year}: {:?}", circle("Raised"));
        assert!(near(circle("Tilted").0, [309.0, 10.0, 12.0]), "{year}: {:?}", circle("Tilted"));
        // The arc on XY runs counter-clockwise from (170, 60) to (130, 60): 0° to 180°.
        let (_, arc) = on("Plate outline").into_iter().find(|(t, _)| t == "ARC").expect("arc");
        assert!((f(arc, 50) - 0.0).abs() < 1e-9 && (f(arc, 51) - 180.0).abs() < 1e-9, "{year}: {arc:?}");
        // The ellipse on XY: centre (100, 60), major axis 25 along X, minor radius 10.
        let (_, el) = on("Plate outline").into_iter().find(|(t, _)| t == "ELLIPSE").expect("ellipse");
        assert!(near([f(el, 10), f(el, 20), f(el, 30)], [100.0, 60.0, 0.0]) && near([f(el, 11), f(el, 21), f(el, 31)], [25.0, 0.0, 0.0]), "{year}");
        assert!((f(el, 40) - 0.4).abs() < 1e-12, "{year}");
        // The control point spline keeps its control points.
        let control: Vec<f64> = on("Plate outline")
            .into_iter()
            .filter(|(t, _)| t == "SPLINE")
            .map(|(_, g)| fs(g, 10))
            .find(|x| x.first() == Some(&10.0) && x.len() == 4)
            .expect("control spline");
        assert_eq!(control, [10.0, 40.0, 70.0, 100.0], "{year}");
        // The raised fit point spline passes through its fit points at z 40.
        let (_, raised) = on("Raised").into_iter().find(|(t, _)| t == "SPLINE").expect("spline");
        assert_eq!(fs(raised, 11), [0.0, 20.0, 40.0], "{year}");
        assert!(fs(raised, 31).iter().all(|z| (z - 40.0).abs() < 1e-9), "{year}: {raised:?}");
    }
}

/// A conic is written exactly, as the rational quadratic spline it is: its start, apex and end
/// as control points, the apex weighted rho / (1 - rho), so the curve's middle is at rho from
/// the chord's middle to the apex, as SolidCraft draws it. On XY and on the tilted plane.
#[test]
fn conics_are_written_as_exact_rational_splines() {
    let data = fixture("drawing");
    // (start, apex, end, rho) in the model: on XY, and on the plane through (300, 0, 0) with x
    // along (0.6, 0, 0.8).
    let tilted = |p: [f64; 2]| [300.0 + 0.6 * p[0], p[1], 0.8 * p[0]];
    let flat = |p: [f64; 2]| [p[0], p[1], 0.0];
    let want = [
        ("Plate outline", [flat([120.0, 10.0]), flat([140.0, 30.0]), flat([160.0, 10.0])], 0.4),
        ("Tilted", [tilted([0.0, 30.0]), tilted([10.0, 40.0]), tilted([20.0, 30.0])], 0.7),
    ];
    for year in YEARS {
        let dxf = export(host(&data), "dxf", &json!({"version": year}).to_string()).expect("export");
        let ents = dxf_entities(&String::from_utf8_lossy(&dxf));
        for (layer, pts, rho) in want {
            let (_, g) = ents
                .iter()
                .filter(|(t, g)| t == "SPLINE" && g.iter().any(|(c, v)| *c == 8 && v == layer))
                .find(|(_, g)| fs(g, 10).len() == 3 && fs(g, 41).len() == 3)
                .unwrap_or_else(|| panic!("{year} {layer}: no rational quadratic spline"));
            assert_eq!(f(g, 71), 2.0, "{year} {layer}: degree");
            assert!(f(g, 70) as i64 & 4 != 0, "{year} {layer}: rational flag");
            assert_eq!(fs(g, 40), [0.0, 0.0, 0.0, 1.0, 1.0, 1.0], "{year} {layer}: knots");
            let (xs, ys, zs, ws) = (fs(g, 10), fs(g, 20), fs(g, 30), fs(g, 41));
            let ctrl: Vec<[f64; 3]> = (0..3).map(|i| [xs[i], ys[i], zs[i]]).collect();
            for (got, want) in ctrl.iter().zip(&pts) {
                assert!(near(*got, *want), "{year} {layer}: {got:?} != {want:?}");
            }
            let w = rho / (1.0 - rho);
            assert!((ws[0] - 1.0).abs() < 1e-12 && (ws[1] - w).abs() < 1e-12 && (ws[2] - 1.0).abs() < 1e-12, "{year} {layer}: {ws:?}");
            // The spline at its middle parameter, and the conic's shoulder point.
            let mid: [f64; 3] = [0, 1, 2].map(|k| (ctrl[0][k] + 2.0 * ws[1] * ctrl[1][k] + ctrl[2][k]) / (2.0 + 2.0 * ws[1]));
            let chord: [f64; 3] = [0, 1, 2].map(|k| (pts[0][k] + pts[2][k]) / 2.0);
            let shoulder: [f64; 3] = [0, 1, 2].map(|k| chord[k] + rho * (pts[1][k] - chord[k]));
            assert!(near(mid, shoulder), "{year} {layer}: {mid:?} != {shoulder:?}");
        }
    }
}

/// The DWG holds the same drawing: every entity, on its layer, read back by DraftCraft's codec.
#[test]
fn the_dwg_holds_what_the_dxf_does() {
    let data = fixture("drawing");
    for year in YEARS {
        let opts = json!({"version": year}).to_string();
        let dxf = export(host(&data), "dxf", &opts).expect("dxf");
        let mut from_dxf: Vec<String> = dxf_entities(&String::from_utf8_lossy(&dxf)).into_iter().map(|(t, _)| t).collect();
        let dwg = export(host(&data), "dwg", &opts).expect("dwg");
        let code = match year {
            "2000" => "AC1015",
            "2004" => "AC1018",
            "2007" => "AC1021",
            "2010" => "AC1024",
            "2013" => "AC1027",
            _ => "AC1032",
        };
        assert_eq!(draftcraft_dwg::version(&dwg).as_deref(), Some(code), "{year}");
        let d = draftcraft_dwg::read_bytes(&dwg).unwrap_or_else(|e| panic!("{year}: {e}"));
        let mut from_dwg: Vec<String> = d.model_space_entities().iter().map(|o| o.type_name.clone()).collect();
        from_dxf.sort();
        from_dwg.sort();
        assert_eq!(from_dwg, from_dxf, "{year}");
        assert_eq!(d.header.insunits, Some(4), "{year}: millimetres");
    }
}

#[test]
fn a_sketch_only_design_is_written_and_an_empty_one_refused() {
    let mut data = fixture("drawing");
    data["document.inspect"]["bodies"] = json!([]);
    let dxf = export(host(&data), "dxf", "{}").expect("sketches alone");
    assert!(!dxf_entities(&String::from_utf8_lossy(&dxf)).iter().any(|(t, _)| t == "3DSOLID"));
    data["document.inspect"]["sketches"] = json!([]);
    let err = export(host(&data), "dwg", "{}").unwrap_err();
    assert!(err.contains("no visible body or sketch"), "{err}");
}

#[test]
fn bad_options_and_spline_faces_are_refused_with_the_reason() {
    let data = fixture("plate");
    let err = export(host(&data), "dwg", r#"{"version": "1999"}"#).unwrap_err();
    assert!(err.contains("1999"), "{err}");
    assert!(export(host(&data), "dwg", "not json").is_err());
    let mut data = fixture("pipe");
    data["bodies"]["Body1"]["model.faces"]["faces"][0]["surface_type"] = json!("spline");
    let err = export(host(&data), "dxf", "{}").unwrap_err();
    assert!(err.starts_with("Body1:"), "{err}");
}

#[test]
fn hostile_replies_never_panic() {
    let data = fixture("drawing");
    let mut bad = data.clone();
    for (_, s) in bad["sketches"].as_object_mut().expect("sketches").iter_mut() {
        for c in s["curves"].as_array_mut().expect("curves") {
            for v in ["start_at", "end_at", "center_at", "major_at", "apex_at", "rho", "points_at", "radius", "minor_radius", "degree", "knots"] {
                if c.get(v).is_some() {
                    c[v] = json!("nonsense");
                }
            }
        }
        s["world_plane"]["x_dir"] = json!([0, 0, 0]);
    }
    let _ = export(host(&bad), "dwg", "{}");
    let mut odd = data;
    odd["document.inspect"]["sketches"] = json!([{"id": 99, "name": "<>|*", "visible": true}]);
    let _ = export(host(&odd), "dxf", "{}");
    assert_eq!(drawing::layer_name("a<b>c|d"), "a_b_c_d");
    assert_eq!(drawing::layer_name("  "), "0");
}
