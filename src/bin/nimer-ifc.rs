//! Standalone CLI binary for `nimer-ifc`:
//! - `nimer-ifc inspect <input.ifc> [--json]`
//! - `nimer-ifc read <input.ifc> [-o <output.json>] [--json]`
//! - `nimer-ifc write <input.json> [-o <output.ifc>] [--report <report.json>] [--pset-name <NAME>] [--json]`
//! - `nimer-ifc validate <input.ifc> [--json]`
//! - `nimer-ifc to-glb <input.ifc> [-o <output.glb> | --out-dir <dir>] [--storey <uuid>] [--json]`

use nimer_ifc::glb::build_storey_glbs;
use nimer_ifc::model::CanonicalDocument;
use nimer_ifc::{
    ifc_to_glb, inspect_ifc, read_ifc, read_ifc_with_meshes, validate_ifc, write_ifc_with_options,
    WriteIfcOptions,
};
use serde_json::json;
use std::env;
use std::fs;
use std::io::{self, Read, Write};
use std::path::Path;
use std::process::ExitCode;
use uuid::Uuid;

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    if args.is_empty() || args[0] == "-h" || args[0] == "--help" || args[0] == "help" {
        print_usage();
        return ExitCode::SUCCESS;
    }
    if args[0] == "-V" || args[0] == "--version" {
        println!("nimer-ifc {}", env!("CARGO_PKG_VERSION"));
        return ExitCode::SUCCESS;
    }

    let json_mode = args.iter().any(|a| a == "--json");
    match run_cli(&args, json_mode) {
        Ok(valid) => {
            if valid {
                ExitCode::SUCCESS
            } else {
                ExitCode::from(1)
            }
        }
        Err(msg) => {
            if json_mode {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&json!({
                        "ok": false,
                        "error": msg
                    }))
                    .unwrap_or_else(|_| format!("{{\"ok\":false,\"error\":\"{msg}\"}}"))
                );
            } else {
                eprintln!("error: {msg}");
            }
            ExitCode::from(2)
        }
    }
}

fn run_cli(args: &[String], json_mode: bool) -> Result<bool, String> {
    let subcmd = args[0].as_str();
    let rest = &args[1..];

    match subcmd {
        "inspect" => {
            let input_path = positional_arg(rest, 0)
                .ok_or_else(|| "missing <input.ifc> path (use '-' for stdin)".to_string())?;
            let text = read_input_text(input_path)?;
            let summary = inspect_ifc(&text).map_err(|e| e.to_string())?;
            if json_mode {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&summary).map_err(|e| e.to_string())?
                );
            } else {
                println!(
                    "Schema:      {} ({})",
                    summary.schema, summary.schema_family
                );
                println!("File name:   {}", summary.file_name);
                println!("System:      {}", summary.originating_system);
                println!(
                    "Length unit: {} ({} m)",
                    summary.length_unit, summary.length_to_m
                );
                println!("Entities:    {}", summary.total_entities);
                for w in &summary.warnings {
                    println!("Warning:     {w}");
                }
            }
            Ok(true)
        }
        "read" => {
            let input_path = positional_arg(rest, 0)
                .ok_or_else(|| "missing <input.ifc> path (use '-' for stdin)".to_string())?;
            let out_path = flag_value(rest, "-o").or_else(|| flag_value(rest, "--output"));
            let text = read_input_text(input_path)?;
            let result = read_ifc(&text).map_err(|e| e.to_string())?;

            if let Some(out) = out_path {
                let doc_json =
                    serde_json::to_string_pretty(&result.document).map_err(|e| e.to_string())?;
                fs::write(out, doc_json).map_err(|e| format!("failed to write '{out}': {e}"))?;
                if json_mode {
                    println!(
                        "{}",
                        serde_json::to_string_pretty(&json!({
                            "ok": true,
                            "output": out,
                            "report": result.report,
                        }))
                        .map_err(|e| e.to_string())?
                    );
                } else {
                    println!(
                        "Read {} storeys, {} walls, {} openings, {} slabs, {} spaces -> {}",
                        result.document.building.storeys.len(),
                        result.document.building.walls.len(),
                        result.document.building.openings.len(),
                        result.document.building.slabs.len(),
                        result.document.building.spaces.len(),
                        out
                    );
                }
            } else {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&result).map_err(|e| e.to_string())?
                );
            }
            Ok(true)
        }
        "write" => {
            let input_path = positional_arg(rest, 0)
                .ok_or_else(|| "missing <input.json> path (use '-' for stdin)".to_string())?;
            let out_path = flag_value(rest, "-o").or_else(|| flag_value(rest, "--output"));
            let report_path = flag_value(rest, "--report");
            let pset_name = flag_value(rest, "--pset-name");

            let raw_json = read_input_text(input_path)?;
            // Accept either direct `CanonicalDocument` JSON or `{ "document": ... }` envelope from `read`!
            let doc: CanonicalDocument = if let Ok(d) = serde_json::from_str(&raw_json) {
                d
            } else {
                let env_val: serde_json::Value =
                    serde_json::from_str(&raw_json).map_err(|e| e.to_string())?;
                let inner = env_val.get("document").cloned().ok_or_else(|| {
                    "input JSON is neither CanonicalDocument nor { document, report }".to_string()
                })?;
                serde_json::from_value(inner).map_err(|e| e.to_string())?
            };

            let opts = match pset_name {
                Some(name) => WriteIfcOptions::with_pset_name(name),
                None => WriteIfcOptions::default(),
            };
            let written = write_ifc_with_options(&doc, &opts).map_err(|e| e.to_string())?;
            if let Some(rp) = report_path {
                let rep_json =
                    serde_json::to_string_pretty(&written.report).map_err(|e| e.to_string())?;
                fs::write(rp, rep_json).map_err(|e| format!("failed to write '{rp}': {e}"))?;
            }

            if let Some(out) = out_path {
                fs::write(out, &written.ifc_step)
                    .map_err(|e| format!("failed to write '{out}': {e}"))?;
                if json_mode {
                    println!(
                        "{}",
                        serde_json::to_string_pretty(&json!({
                            "ok": true,
                            "output": out,
                            "bytes": written.ifc_step.len(),
                            "report": written.report,
                        }))
                        .map_err(|e| e.to_string())?
                    );
                } else {
                    println!(
                        "Wrote IFC4 ({} bytes, {} default heights flagged) -> {}",
                        written.ifc_step.len(),
                        written.report.default_heights.len(),
                        out
                    );
                }
            } else if json_mode {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&json!({
                        "ifc": written.ifc_step,
                        "report": written.report,
                    }))
                    .map_err(|e| e.to_string())?
                );
            } else {
                print!("{}", written.ifc_step);
            }
            Ok(true)
        }
        "validate" => {
            let input_path = positional_arg(rest, 0)
                .ok_or_else(|| "missing <input.ifc> path (use '-' for stdin)".to_string())?;
            let text = read_input_text(input_path)?;
            let report = validate_ifc(&text);
            if json_mode {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&report).map_err(|e| e.to_string())?
                );
            } else {
                println!(
                    "Valid:    {} (schema: {}, entities: {})",
                    report.valid, report.schema, report.entity_count
                );
                for err in &report.errors {
                    println!("ERROR [{}]: {}", err.code, err.message_en);
                }
                for warn in &report.warnings {
                    println!("WARN  [{}]: {}", warn.code, warn.message_en);
                }
            }
            Ok(report.valid)
        }
        "to-glb" => {
            let input_path = positional_arg(rest, 0)
                .ok_or_else(|| "missing <input.ifc> path (use '-' for stdin)".to_string())?;
            let out_path = flag_value(rest, "-o").or_else(|| flag_value(rest, "--output"));
            let out_dir = flag_value(rest, "--out-dir");
            let storey_opt = match flag_value(rest, "--storey") {
                Some(s) => {
                    Some(Uuid::parse_str(s).map_err(|e| format!("invalid --storey UUID: {e}"))?)
                }
                None => None,
            };

            let text = read_input_text(input_path)?;

            if let Some(dir) = out_dir {
                let dir_path = Path::new(dir);
                fs::create_dir_all(dir_path)
                    .map_err(|e| format!("failed to create directory '{dir}': {e}"))?;
                let mapped = read_ifc_with_meshes(&text).map_err(|e| e.to_string())?;
                let bundles = build_storey_glbs(&mapped.document, Some(&mapped.meshes));
                let mut written_files = Vec::new();
                for b in &bundles {
                    let fname = format!("{}.glb", b.storey_id);
                    let fpath = dir_path.join(&fname);
                    fs::write(&fpath, &b.glb_bytes)
                        .map_err(|e| format!("failed to write '{}': {e}", fpath.display()))?;
                    written_files.push(json!({
                        "storey_id": b.storey_id,
                        "name_he": b.storey_name_he,
                        "name_en": b.storey_name_en,
                        "order": b.order,
                        "elements": b.element_count,
                        "triangles": b.triangle_count,
                        "file": fname,
                        "bytes": b.glb_bytes.len(),
                    }));
                }
                let index_json = serde_json::to_string_pretty(&json!({
                    "storeys": written_files
                }))
                .map_err(|e| e.to_string())?;
                fs::write(dir_path.join("index.json"), &index_json)
                    .map_err(|e| format!("failed to write index.json: {e}"))?;

                if json_mode {
                    println!("{index_json}");
                } else {
                    println!("Wrote {} per-storey GLB files to {}", bundles.len(), dir);
                }
            } else {
                let glb = ifc_to_glb(&text, storey_opt).map_err(|e| e.to_string())?;
                if let Some(out) = out_path {
                    fs::write(out, &glb).map_err(|e| format!("failed to write '{out}': {e}"))?;
                    if json_mode {
                        println!(
                            "{}",
                            serde_json::to_string_pretty(&json!({
                                "ok": true,
                                "output": out,
                                "bytes": glb.len()
                            }))
                            .map_err(|e| e.to_string())?
                        );
                    } else {
                        println!("Wrote GLB ({} bytes) -> {}", glb.len(), out);
                    }
                } else if json_mode {
                    println!(
                        "{}",
                        serde_json::to_string_pretty(&json!({
                            "ok": true,
                            "bytes": glb.len()
                        }))
                        .map_err(|e| e.to_string())?
                    );
                } else {
                    io::stdout()
                        .write_all(&glb)
                        .map_err(|e| format!("stdout error: {e}"))?;
                }
            }
            Ok(true)
        }
        other => Err(format!(
            "unknown subcommand '{other}' (expected inspect, read, write, validate, or to-glb)"
        )),
    }
}

fn read_input_text(path: &str) -> Result<String, String> {
    if path == "-" {
        let mut buf = Vec::new();
        io::stdin()
            .read_to_end(&mut buf)
            .map_err(|e| format!("failed reading stdin: {e}"))?;
        Ok(nimer_ifc::decode_ifc_bytes(&buf))
    } else {
        let raw = fs::read(path).map_err(|e| format!("failed reading '{path}': {e}"))?;
        Ok(nimer_ifc::decode_ifc_bytes(&raw))
    }
}

fn flag_value<'a>(args: &'a [String], flag: &str) -> Option<&'a str> {
    let mut i = 0;
    while i < args.len() {
        if args[i] == flag {
            return args.get(i + 1).map(|s| s.as_str());
        }
        if let Some(val) = args[i].strip_prefix(&format!("{flag}=")) {
            return Some(val);
        }
        i += 1;
    }
    None
}

fn positional_arg(args: &[String], index: usize) -> Option<&str> {
    let mut pos_idx = 0usize;
    let mut i = 0usize;
    while i < args.len() {
        let a = args[i].as_str();
        if matches!(
            a,
            "-o" | "--output" | "--report" | "--out-dir" | "--storey" | "--pset-name"
        ) {
            i += 2;
            continue;
        }
        if a.starts_with('-') && a != "-" {
            i += 1;
            continue;
        }
        if pos_idx == index {
            return Some(a);
        }
        pos_idx += 1;
        i += 1;
    }
    None
}

fn print_usage() {
    println!(
        "nimer-ifc {} — Clean-room IFC2x3, IFC4 & IFC4.3 STEP reader, writer & validator

USAGE:
  nimer-ifc inspect <input.ifc> [--json]
  nimer-ifc read <input.ifc> [-o <doc.json>] [--json]
  nimer-ifc write <doc.json> [-o <output.ifc>] [--report <report.json>] [--pset-name <NAME>] [--json]
  nimer-ifc validate <input.ifc> [--json]
  nimer-ifc to-glb <input.ifc> [-o <output.glb> | --out-dir <dir>] [--storey <uuid>] [--json]",
        env!("CARGO_PKG_VERSION")
    );
}
