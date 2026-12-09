// Copyright (c) 2026 DraftCraft Engineering Ventures {D.E.V.} and contributors.
// SPDX-License-Identifier: MIT OR Apache-2.0

//! The drawing exporter: saves the open design as an AutoCAD drawing, DWG (`dwg` entry) or DXF
//! (`dxf` entry), of the AutoCAD version the options name (2000 to 2018, default 2018): its exact
//! solids as 3DSOLIDs and its sketches as 2D drawing geometry, in millimetres.
//!
//! The design is read through read-only commands every SolidCraft has, which the manifest lists:
//! `rebuild` (shared with the ACIS Exporter) turns their replies into exact solids, `acis` writes
//! each one's ACIS, `drawing` builds the drawing, and DraftCraft's writers save it.

// Never crash on a hostile file: no panicking calls outside tests.
#![cfg_attr(not(test), deny(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::unimplemented, clippy::todo, clippy::unreachable))]

#[cfg(target_arch = "wasm32")]
mod guest {
    wit_bindgen::generate!({ path: "wit", world: "exporter-plugin" });

    use craft::plugin::commands;
    use craft::plugin::types::{FieldFailure, PluginError};
    use exports::craft::plugin::formats_provider::Guest;

    struct Exporter;

    impl Guest for Exporter {
        fn export_file(slot: String, options: String) -> Result<Vec<u8>, PluginError> {
            crate::export(
                |command, args| {
                    let reply = commands::run(command, &args.to_string()).map_err(|e| format!("{command}: {e:?}"))?;
                    serde_json::from_str(&reply).map_err(|e| format!("{command} gave an unreadable reply: {e}"))
                },
                &slot,
                &options,
            )
            .map_err(|e| PluginError::InvalidInput(FieldFailure { field: "design".into(), reason: e }))
        }
    }

    export!(Exporter);
}

// Shared with the ACIS plugins, whose half (the reader) only the tests use here.
#[path = "../shared/acis/mod.rs"]
#[allow(dead_code, unused_imports, clippy::type_complexity)]
pub(crate) mod acis;
pub mod drawing;
pub mod rebuild;

use serde_json::{Value, json};

use draftcraft_dxf::Version;

/// The open design as a drawing file: DWG for the `dwg` entry, else DXF, read through `run`, which
/// runs a read-only command with JSON arguments and returns its reply. `options` is the entry's
/// JSON options: `{"version": "2000" | "2004" | "2007" | "2010" | "2013" | "2018"}`.
pub fn export(mut run: impl FnMut(&str, Value) -> Result<Value, String>, slot: &str, options: &str) -> Result<Vec<u8>, String> {
    let options: Value =
        if options.trim().is_empty() { json!({}) } else { serde_json::from_str(options).map_err(|e| format!("the options can't be read ({e})"))? };
    let year = options.get("version").and_then(Value::as_str).unwrap_or("2018");
    let version =
        drawing::version_of(year).ok_or_else(|| format!("AutoCAD {year} is not a version this writes (2000, 2004, 2007, 2010, 2013 or 2018)"))?;
    let d = build(&mut run, version)?;
    let (name, kind) = if slot == "dwg" { ("drawing.dwg", "DWG") } else { ("drawing.dxf", "DXF") };
    let opts = draftcraft_io::SaveOptions { version: Some(version), binary: false };
    draftcraft_io::write_with(&d, name, &opts).map_err(|e| format!("the {kind} can't be written ({e})"))
}

/// The design as a drawing of `version`.
pub fn build(run: &mut impl FnMut(&str, Value) -> Result<Value, String>, version: Version) -> Result<draftcraft_doc::Drawing, String> {
    let inspect = run("document.inspect", json!({}))?;
    let visible = |list: &str| -> Vec<Value> {
        inspect
            .get(list)
            .and_then(Value::as_array)
            .map(|l| l.iter().filter(|b| b.get("visible").and_then(Value::as_bool) != Some(false)).cloned().collect())
            .unwrap_or_default()
    };
    let (bodies, sketches) = (visible("bodies"), visible("sketches"));
    if bodies.is_empty() && sketches.is_empty() {
        return Err("the design has no visible body or sketch to write".into());
    }
    let mut b = drawing::Builder::new(version);
    for body in &bodies {
        let Some(name) = body.get("name").and_then(Value::as_str) else { continue };
        // One body at a time: `rebuild` reads the bodies `document.inspect` lists.
        let only = json!({"bodies": [body]});
        let step =
            rebuild::design_step(|command: &str, args: Value| if command == "document.inspect" { Ok(only.clone()) } else { run(command, args) })
                .map_err(|e| format!("{name}: {e}"))?;
        let sat = acis::from_step(&step, false).map_err(|e| format!("{name}: {}", e.0))?;
        let sab = if version >= Version::R2013 { acis::from_step(&step, true).map_err(|e| format!("{name}: {}", e.0))? } else { Vec::new() };
        b.solid(&drawing::layer_name(name), &String::from_utf8_lossy(&sat), sab)?;
    }
    for sketch in &sketches {
        let Some(id) = sketch.get("id").and_then(Value::as_u64) else { continue };
        let name = sketch.get("name").and_then(Value::as_str).unwrap_or("Sketch");
        let reply = run("sketch.inspect", json!({"sketch": id}))?;
        b.sketch(&drawing::layer_name(name), &reply).map_err(|e| format!("{name}: {e}"))?;
    }
    Ok(b.finish())
}

#[cfg(test)]
mod tests;
