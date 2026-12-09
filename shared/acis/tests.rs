use solidcore_ops as ops;

use super::*;

const ACCURACY: f64 = 1e-7;

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * a.abs().max(b.abs()).max(1e-9)
}

/// Bodies as STEP text, as an app exports them.
fn step_of(bodies: &[(&str, &ops::Body)]) -> String {
    solidcore_step::write::product::solidcore_bodies(bodies, &solidcore_step::write::product::Header::default()).expect("STEP")
}

/// The solids of STEP text, read as an app reads them: each its volume and face count.
fn solids_of(step: &str) -> Vec<(f64, usize)> {
    let ex = solidcore_step::p21::parse(step).expect("parse");
    let read = solidcore_step::topology::read_solids_with(&ex, &read::file_trims());
    assert!(read.failures.is_empty(), "{:?}", read.failures.iter().map(|f| f.message.clone()).collect::<Vec<_>>());
    read.solids
        .iter()
        .map(|s| {
            let (b, _) = ops::Body::from_record(&s.brep, false).expect("body");
            (b.volume(ACCURACY).expect("volume"), s.brep.faces.len())
        })
        .collect()
}

/// Written as SAT, scrambled SAT (as DWG and DXF keep it) and SAB, each read back as STEP: the
/// same volume and faces.
fn round_trip(name: &str, body: &ops::Body) {
    let want = body.volume(ACCURACY).expect("volume");
    let step = step_of(&[(name, body)]);
    let faces = solids_of(&step)[0].1;
    let sat = from_step(&step, false).unwrap_or_else(|e| panic!("{name}: write SAT: {e}"));
    let text = String::from_utf8(sat.clone()).expect("SAT is text");
    let sab = from_step(&step, true).unwrap_or_else(|e| panic!("{name}: write SAB: {e}"));
    assert!(looks_like_sab(&sab) && !looks_like_sab(&sat), "{name}");
    for (form, data) in [("SAT", sat), ("scrambled SAT", scramble(&text).into_bytes()), ("SAB", sab)] {
        let back = to_step(&data, name).unwrap_or_else(|e| panic!("{name}: read {form}: {e}\n{text}"));
        assert_eq!(back.solids, 1, "{name} {form}");
        assert!(close(back.mm_per_unit, 1.0, 1e-12), "{name} {form}: {}", back.mm_per_unit);
        let got = solids_of(&back.step);
        assert_eq!(got.len(), 1, "{name} {form}");
        assert!(close(got[0].0, want, 1e-5), "{name} {form}: volume {want} → {}\n{text}", got[0].0);
        assert_eq!(got[0].1, faces, "{name} {form}: faces\n{text}");
    }
}

fn subtract(a: ops::Body, b: ops::Body) -> ops::Body {
    ops::boolean::boolean(a, b, ops::boolean::BooleanOp::Subtract).expect("subtract").expect("a solid")
}

#[test]
fn primitives_round_trip_through_acis() {
    round_trip("box", &ops::make_box([0.0, 0.0, 0.0], [100.0, 60.0, 40.0]).expect("box"));
    round_trip("cylinder", &ops::make_cylinder([200.0, 0.0, 0.0], 25.0, 50.0).expect("cylinder"));
    round_trip("cone", &ops::make_cone([300.0, 0.0, 0.0], 30.0, 0.0, 60.0).expect("cone"));
    round_trip("frustum", &ops::make_cone([300.0, 0.0, 0.0], 30.0, 10.0, 60.0).expect("frustum"));
    round_trip("sphere", &ops::make_sphere([400.0, 0.0, 30.0], 30.0).expect("sphere"));
    round_trip("torus", &ops::make_torus([500.0, 0.0, 0.0], 40.0, 10.0).expect("torus"));
}

#[test]
fn a_plate_with_a_hole_round_trips_through_acis() {
    let plate = ops::make_box([0.0, 0.0, 0.0], [100.0, 100.0, 20.0]).expect("plate");
    let pin = ops::make_cylinder([50.0, 50.0, -10.0], 11.0, 40.0).expect("pin");
    round_trip("plate with a hole", &subtract(plate, pin));
}

/// A 1-unit cube in a file whose unit is the inch comes in as 25.4 mm on a side.
#[test]
fn a_file_in_inches_comes_in_at_its_size_in_millimetres() {
    let b = ops::make_box([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]).expect("box");
    let sat = String::from_utf8(from_step(&step_of(&[("cube", &b)]), false).expect("SAT")).expect("text");
    // The header's third line: millimetres per unit, then the resolution and normal tolerance.
    let mut lines: Vec<String> = sat.lines().map(String::from).collect();
    let mut words: Vec<String> = lines[2].split(' ').map(String::from).collect();
    words[0] = "25.4".into();
    lines[2] = words.join(" ");
    let inch = lines.join("\n") + "\n";
    let back = to_step(inch.as_bytes(), "cube").expect("read");
    assert!(close(back.mm_per_unit, 25.4, 1e-12), "{}", back.mm_per_unit);
    let got = solids_of(&back.step);
    assert!(close(got[0].0, 25.4_f64.powi(3), 1e-6), "{got:?}");
}

#[test]
fn several_solids_are_several_acis_bodies() {
    let a = ops::make_box([0.0, 0.0, 0.0], [10.0, 20.0, 30.0]).expect("a");
    let b = ops::make_cylinder([100.0, 0.0, 0.0], 5.0, 10.0).expect("b");
    let step = step_of(&[("A", &a), ("B", &b)]);
    for binary in [false, true] {
        let data = from_step(&step, binary).expect("write");
        let back = to_step(&data, "part").expect("read");
        assert_eq!(back.solids, 2);
        let mut got: Vec<f64> = solids_of(&back.step).into_iter().map(|s| s.0).collect();
        got.sort_by(f64::total_cmp);
        let want = [std::f64::consts::PI * 25.0 * 10.0, 6000.0];
        assert!(got.iter().zip(want).all(|(g, w)| close(*g, w, 1e-5)), "{got:?}");
        assert!(back.step.contains("'part 1'") && back.step.contains("'part 2'"), "the bodies are named after the file");
    }
}

#[test]
fn sat_text_looks_like_acis_400() {
    let b = ops::make_box([0.0, 0.0, 0.0], [1.0, 2.0, 3.0]).expect("box");
    let sat = String::from_utf8(from_step(&step_of(&[("box", &b)]), false).expect("sat")).expect("text");
    let lines: Vec<&str> = sat.lines().collect();
    assert!(lines.first().is_some_and(|l| l.starts_with("400 ")), "{sat}");
    assert_eq!(lines.iter().filter(|l| l.starts_with("face ")).count(), 6);
    assert_eq!(lines.iter().filter(|l| l.starts_with("plane-surface ")).count(), 6);
    assert_eq!(lines.iter().filter(|l| l.starts_with("edge ")).count(), 12);
    assert_eq!(lines.iter().filter(|l| l.starts_with("vertex ")).count(), 8);
    assert_eq!(lines.last().copied(), Some("End-of-ACIS-data "));
    assert_eq!(scramble(&scramble(&sat)), sat);
}

#[test]
fn hostile_input_is_an_error_not_a_panic() {
    for data in
        [&b""[..], b"700 0 1 0", b"ACIS BinaryFile", b"garbage\n#\n", b"700 0 1 0 \n4 x 4 y 4 z \n1 1e-06 1e-10 \nbody $5 -1 $-1 $9 $-1 $-1 #\n"]
    {
        assert!(to_step(data, "x").is_err());
    }
    let b = ops::make_box([0.0, 0.0, 0.0], [1.0, 2.0, 3.0]).expect("box");
    let step = step_of(&[("box", &b)]);
    let sab = from_step(&step, true).expect("sab");
    for cut in [1, 10, 40, sab.len() / 2, sab.len() - 1] {
        let _ = to_step(&sab[..cut], "x");
    }
    let sat = from_step(&step, false).expect("sat");
    for cut in [5, 30, sat.len() / 3, sat.len() / 2] {
        let _ = to_step(&sat[..cut], "x");
    }
    for text in ["", "ISO-10303-21;", "ISO-10303-21;\nDATA;\n#1=MANIFOLD_SOLID_BREP('',#2);\nENDSEC;\nEND-ISO-10303-21;\n"] {
        assert!(from_step(text, false).is_err(), "{text}");
    }
}
