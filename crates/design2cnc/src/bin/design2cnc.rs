//! Standalone open-source `design2cnc` CLI binary.

use std::fs;
use std::path::PathBuf;
use std::process::ExitCode;

use clap::{Parser, ValueEnum};
use design2cnc::{step_to_nc, ProcessOverride, StepToNcRequest};

#[global_allocator]
static GLOBAL: mimalloc::MiMalloc = mimalloc::MiMalloc;

#[derive(Copy, Clone, Debug, ValueEnum)]
enum ProcessArg {
    Auto,
    Lathe,
    Mill3axis,
}

impl From<ProcessArg> for ProcessOverride {
    fn from(value: ProcessArg) -> Self {
        match value {
            ProcessArg::Auto => ProcessOverride::Auto,
            ProcessArg::Lathe => ProcessOverride::Lathe,
            ProcessArg::Mill3axis => ProcessOverride::Mill3axis,
        }
    }
}

#[derive(Parser, Debug)]
#[command(
    name = "design2cnc",
    version,
    about = "Open-source STEP -> ClearNC -> Verified CNC G-code compiler by Design2Order"
)]
struct Args {
    /// Input ISO-10303-21 STEP file (.step / .stp).
    step_file: PathBuf,

    /// Optional JSON file containing a full StepToNcRequest (CLI flags override individual fields).
    #[arg(long)]
    request_json: Option<PathBuf>,

    /// Process family override (`auto`, `lathe`, `mill3axis`).
    #[arg(long, value_enum)]
    process: Option<ProcessArg>,

    /// Material family (e.g. `aluminum`, `steel`, `stainless`, `brass`).
    #[arg(long)]
    material_family: Option<String>,

    /// Material grade (e.g. `AL6061-T6`, `EN8`, `SS304`).
    #[arg(long)]
    material_grade: Option<String>,

    /// Target CNC controller dialect (e.g. `mitsubishi_m80`, `syntec_22ta`, `fanuc_0i`).
    #[arg(long)]
    controller: Option<String>,

    /// Fast lathe meridian verification mode (`client_ref.purpose = "quote"`).
    #[arg(long)]
    fast_lathe: bool,

    /// Include full 2.5D/2D ClearNC material-removal simulation in JSON output.
    #[arg(long)]
    simulate: bool,

    /// Include Stage 2 geometric parity verification against legacy D2O reference NC.
    #[arg(long)]
    geom_verify: bool,

    /// Write generated ClearNC `.cnc` source to this path.
    #[arg(long)]
    out_clearnc: Option<PathBuf>,

    /// Write compiled G-code NC output to this path.
    #[arg(long)]
    out_nc: Option<PathBuf>,

    /// Write full JSON result report to this path (prints compact summary to stdout when set).
    #[arg(long)]
    out_json: Option<PathBuf>,
}

fn main() -> ExitCode {
    std::thread::Builder::new()
        .name("design2cnc-main".into())
        .stack_size(16 * 1024 * 1024)
        .spawn(run_cli)
        .expect("spawn design2cnc worker thread")
        .join()
        .unwrap_or(ExitCode::FAILURE)
}

fn run_cli() -> ExitCode {
    let args = Args::parse();
    let step_bytes = match fs::read(&args.step_file) {
        Ok(b) => b,
        Err(e) => {
            eprintln!("error: failed to read {}: {e}", args.step_file.display());
            return ExitCode::FAILURE;
        }
    };

    let mut req: StepToNcRequest = if let Some(ref json_path) = args.request_json {
        match fs::read_to_string(json_path)
            .map_err(|e| format!("read {}: {e}", json_path.display()))
            .and_then(|s| serde_json::from_str(&s).map_err(|e| format!("parse JSON: {e}")))
        {
            Ok(r) => r,
            Err(e) => {
                eprintln!("error: {e}");
                return ExitCode::FAILURE;
            }
        }
    } else {
        StepToNcRequest::default()
    };

    if req.part_name.is_none() {
        req.part_name = args
            .step_file
            .file_stem()
            .and_then(|s| s.to_str())
            .map(str::to_string);
    }
    if let Some(p) = args.process {
        req.process_override = Some(p.into());
    }
    if let Some(f) = args.material_family {
        req.material_family = Some(f);
    }
    if let Some(g) = args.material_grade {
        req.material_grade = Some(g);
    }
    if let Some(c) = args.controller {
        req.controller = Some(c);
    }
    if args.fast_lathe {
        req.lathe_purpose = Some("quote".to_string());
    }
    if args.simulate {
        req.include_simulation = true;
    }
    if args.geom_verify {
        req.include_geom_verify = true;
    }

    match step_to_nc(&step_bytes, &req) {
        Ok(res) => {
            if let Some(ref path) = args.out_clearnc {
                if let Err(e) = fs::write(path, res.clearnc_source.as_bytes()) {
                    eprintln!("error: failed to write {}: {e}", path.display());
                    return ExitCode::FAILURE;
                }
            }
            if let Some(ref path) = args.out_nc {
                let nc_text = if res.setups_nc.len() == 1 {
                    res.setups_nc[0].1.clone()
                } else {
                    res.setups_nc
                        .iter()
                        .map(|(name, nc)| format!("(=== {name} ===)\n{nc}"))
                        .collect::<Vec<_>>()
                        .join("\n")
                };
                if let Err(e) = fs::write(path, nc_text.as_bytes()) {
                    eprintln!("error: failed to write {}: {e}", path.display());
                    return ExitCode::FAILURE;
                }
            }

            let json_out = match serde_json::to_string_pretty(&res) {
                Ok(s) => s,
                Err(e) => {
                    eprintln!("error: JSON serialization failed: {e}");
                    return ExitCode::FAILURE;
                }
            };

            if let Some(ref path) = args.out_json {
                if let Err(e) = fs::write(path, json_out.as_bytes()) {
                    eprintln!("error: failed to write {}: {e}", path.display());
                    return ExitCode::FAILURE;
                }
                println!(
                    "ok={} process={} controller={} material={} setups={} clearnc_lines={} nc_bytes={} cycle_s={}",
                    res.ok,
                    res.process_family,
                    res.controller,
                    res.material,
                    res.setups_nc.len(),
                    res.clearnc_source.lines().count(),
                    res.setups_nc.iter().map(|(_, s)| s.len()).sum::<usize>(),
                    res.estimated_cycle_seconds
                        .map(|v| format!("{v:.1}"))
                        .unwrap_or_else(|| "-".to_string()),
                );
            } else {
                println!("{json_out}");
            }

            if res.ok {
                ExitCode::SUCCESS
            } else {
                ExitCode::FAILURE
            }
        }
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}
