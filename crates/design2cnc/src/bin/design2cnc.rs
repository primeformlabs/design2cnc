//! Standalone open-source `design2cnc` CLI binary.
//!
//! Supports both direct one-shot compilation (`design2cnc part.step ...`) and subcommands:
//! - `design2cnc compile <STEP_FILE> [OPTIONS]` — Convert STEP -> ClearNC -> Verified G-code
//! - `design2cnc machines [--flavor ...] [--json]` — List all 55 supported machine/controller profiles
//! - `design2cnc init-shop [--process ...] [--out shop.json]` — Export an editable starter shop & tool-crib JSON

use std::fs;
use std::path::PathBuf;
use std::process::{Command, ExitCode};

use clap::{Args as ClapArgs, Parser, Subcommand, ValueEnum};
use design2cnc::{
    build_milling_setup, internal_shop_m80_milling_tools, step_to_nc, PresetOverrides,
    ProcessOverride, StepToNcRequest,
};
use serde_json::{json, Value};

#[global_allocator]
static GLOBAL: mimalloc::MiMalloc = mimalloc::MiMalloc;

const DEFAULT_STUDIO_URL: &str = "https://primeformlabs.github.io/clearnc/studio.html";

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

#[derive(Copy, Clone, Debug, ValueEnum)]
enum InitProcessArg {
    Mill3axis,
    Lathe,
}

#[derive(Copy, Clone, Debug, ValueEnum)]
enum ShopCribArg {
    /// Generic 24-pocket metric VMC starter magazine
    Default,
    /// Physical Mitsubishi M80 VMC shop crib (11 proven cutters incl. Miranda M2 HSS drills)
    M80,
}

#[derive(Parser, Debug)]
#[command(
    name = "design2cnc",
    version,
    about = "Open-source STEP -> ClearNC -> Verified CNC G-code compiler by Design2Order (https://design2order.in)",
    args_conflicts_with_subcommands = true,
    subcommand_negates_reqs = true
)]
struct Cli {
    #[command(subcommand)]
    command: Option<Commands>,

    #[command(flatten)]
    direct: CompileArgs,
}

#[derive(Subcommand, Debug)]
enum Commands {
    /// Convert a STEP file into ClearNC and verified controller G-code
    Compile(CompileArgs),
    /// List all 55 built-in CNC machine and controller profiles
    Machines(MachinesArgs),
    /// Export an editable starter shop machine & tool-crib JSON template
    InitShop(InitShopArgs),
}

#[derive(ClapArgs, Debug)]
struct CompileArgs {
    /// Input ISO-10303-21 STEP file (.step / .stp).
    #[arg(required = true)]
    step_file: Option<PathBuf>,

    /// Optional JSON file containing a full shop/request config (CLI flags override individual fields).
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

    /// Target CNC controller profile ID (run `design2cnc machines` to list all 55).
    #[arg(long)]
    controller: Option<String>,

    /// Built-in physical tool crib preset (`default` or `m80` for internal Mitsubishi M80 shop tools).
    #[arg(long, value_enum)]
    shop_crib: Option<ShopCribArg>,

    /// Emit `optional_stop: true` (M01) between tool changes in generated milling programs.
    #[arg(long)]
    optional_stop: bool,

    /// Fast lathe meridian verification mode (`client_ref.purpose = "quote"`).
    #[arg(long)]
    fast_lathe: bool,

    /// Include full 2.5D/2D ClearNC material-removal simulation in JSON output.
    #[arg(long)]
    simulate: bool,

    /// Include geometric parity verification against reference NC.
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

    /// Open the generated ClearNC program directly in ClearNC Studio (client-side 3D simulation & collision check).
    #[arg(long)]
    studio: bool,

    /// Custom ClearNC Studio URL used with `--studio` (defaults to ClearNC Studio on GitHub Pages).
    #[arg(long, default_value = DEFAULT_STUDIO_URL)]
    studio_url: String,
}

#[derive(ClapArgs, Debug)]
struct MachinesArgs {
    /// Filter by machine flavor (`lathe`, `mill_3axis`, `mill_5axis`, `mill_turn`).
    #[arg(long)]
    flavor: Option<String>,

    /// Output machine profiles as JSON.
    #[arg(long)]
    json: bool,
}

#[derive(ClapArgs, Debug)]
struct InitShopArgs {
    /// Target process preset (`mill3axis` or `lathe`).
    #[arg(long, value_enum, default_value = "mill3axis")]
    process: InitProcessArg,

    /// Default material family (e.g. `aluminum`, `steel`, `stainless`, `brass`).
    #[arg(long)]
    material_family: Option<String>,

    /// Target controller ID (defaults to `mitsubishi_m80` for milling, `syntec_22ta` for lathe).
    #[arg(long)]
    controller: Option<String>,

    /// Built-in physical tool crib preset (`default` or `m80` for internal Mitsubishi M80 shop tools).
    #[arg(long, value_enum, default_value = "default")]
    shop_crib: ShopCribArg,

    /// Write the template to a file instead of stdout.
    #[arg(long)]
    out: Option<PathBuf>,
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
    let cli = Cli::parse();
    match cli.command {
        Some(Commands::Compile(args)) => run_compile(args),
        Some(Commands::Machines(args)) => run_machines(args),
        Some(Commands::InitShop(args)) => run_init_shop(args),
        None => run_compile(cli.direct),
    }
}

fn run_machines(args: MachinesArgs) -> ExitCode {
    let mut machines = clearnc::builtin_machines();
    if let Some(ref fl) = args.flavor {
        let want = fl.trim().to_ascii_lowercase();
        machines.retain(|m| m.flavor.eq_ignore_ascii_case(&want));
    }
    if args.json {
        let rows: Vec<Value> = machines
            .iter()
            .map(|m| {
                json!({
                    "id": m.id,
                    "flavor": m.flavor,
                    "name": m.name,
                    "manufacturer": m.manufacturer,
                    "controller": m.controller_display,
                    "extension": m.file_extension(),
                    "certification": m.certification_label,
                    "default": m.default,
                })
            })
            .collect();
        match serde_json::to_string_pretty(&rows) {
            Ok(s) => {
                println!("{s}");
                return ExitCode::SUCCESS;
            }
            Err(e) => {
                eprintln!("error: failed to serialize machines: {e}");
                return ExitCode::FAILURE;
            }
        }
    }

    println!(
        "{:<24} {:<11} {:<26} {:<22} {}",
        "ID", "FLAVOR", "CONTROLLER", "EXT", "NAME"
    );
    println!("{}", "-".repeat(106));
    for m in &machines {
        let mark = if m.default { " *" } else { "" };
        println!(
            "{:<24} {:<11} {:<26} {:<22} {}{}",
            m.id,
            m.flavor,
            truncate(&m.controller_display, 25),
            m.file_extension(),
            m.name,
            mark
        );
    }
    println!("\nTotal: {} machine profiles (* = flavor default)", machines.len());
    ExitCode::SUCCESS
}

fn run_init_shop(args: InitShopArgs) -> ExitCode {
    let template = match args.process {
        InitProcessArg::Mill3axis => {
            let fam = args.material_family.as_deref().unwrap_or("aluminum");
            let ctrl = args.controller.as_deref().unwrap_or("mitsubishi_m80");
            let shop_tools = match args.shop_crib {
                ShopCribArg::M80 => Some(internal_shop_m80_milling_tools()),
                ShopCribArg::Default => None,
            };
            let setup = build_milling_setup(&PresetOverrides {
                material_family: Some(fam),
                controller: Some(ctrl),
                tools: shop_tools.as_deref(),
                strict_owned_tools: matches!(args.shop_crib, ShopCribArg::M80),
                optional_stop: matches!(args.shop_crib, ShopCribArg::M80),
                ..Default::default()
            });
            let tools: Vec<Value> = setup
                .cutters
                .iter()
                .map(|c| {
                    let mut row = json!({
                        "pocket": c["pocket"],
                        "assembly_id": c["assembly_id"],
                        "name": c["name"],
                        "category": c["category"],
                        "diameter_mm": c["diameter_mm"],
                        "flute_length_mm": c["flute_length_mm"],
                        "reach_mm": c["reach_mm"],
                        "shank_diameter_mm": c["shank_diameter_mm"],
                        "holder_diameter_mm": c["holder_diameter_mm"],
                        "flutes": c["flutes"],
                        "tool_material": c["tool_material"],
                    });
                    for opt_key in ["pitch_mm", "angle_deg", "depth_ref", "comp_mode", "max_step_over_pct", "tip_rad_mm", "center_cutting"] {
                        if let Some(v) = c.get(opt_key) {
                            row[opt_key] = v.clone();
                        }
                    }
                    row
                })
                .collect();
            json!({
                "process_override": "mill_3axis",
                "material_family": setup.material_family,
                "material_grade": setup.material_grade,
                "controller": setup.controller,
                "strict_owned_tools": setup.strict_owned_tools,
                "optional_stop": matches!(args.shop_crib, ShopCribArg::M80),
                "machine_profile": setup.machine,
                "tools": tools
            })
        }
        InitProcessArg::Lathe => {
            let fam = args.material_family.as_deref().unwrap_or("steel");
            let ctrl = args.controller.as_deref().unwrap_or("syntec_22ta");
            let grade = match fam.to_ascii_lowercase().as_str() {
                "aluminum" | "aluminium" => "AL6061-T6",
                "stainless" | "stainless_steel" => "SS304",
                "brass" => "C36000",
                _ => "EN8",
            };
            json!({
                "process_override": "lathe",
                "material_family": fam,
                "material_grade": grade,
                "controller": ctrl,
                "machine_profile": {
                    "max_spindle_rpm": 3500,
                    "chuck": {
                        "clamp_force_kn": 35.0,
                        "min_grip_length_mm": 10.0,
                        "jaw_count": 3,
                        "jaw_sets": ["hard", "soft"],
                        "grip_ranges": [
                            { "kind": "hard", "min_diameter_mm": 6.0, "max_diameter_mm": 160.0 },
                            { "kind": "soft_s", "min_diameter_mm": 6.0, "max_diameter_mm": 80.0 },
                            { "kind": "soft_l", "min_diameter_mm": 60.0, "max_diameter_mm": 160.0 }
                        ]
                    },
                    "tailstock": {
                        "present": true,
                        "max_slenderness_chuck_only": 3.5,
                        "max_slenderness_with_tailstock": 15.0,
                        "centre_body_diameter_mm": 40.0,
                        "centre_point_length_mm": 28.0,
                        "centre_type": "live"
                    }
                }
            })
        }
    };

    let pretty = match serde_json::to_string_pretty(&template) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("error: failed to serialize shop template: {e}");
            return ExitCode::FAILURE;
        }
    };

    if let Some(ref path) = args.out {
        if let Err(e) = fs::write(path, format!("{pretty}\n")) {
            eprintln!("error: failed to write {}: {e}", path.display());
            return ExitCode::FAILURE;
        }
        println!(
            "Wrote editable shop template to {} (pass via --request-json {})",
            path.display(),
            path.display()
        );
    } else {
        println!("{pretty}");
    }
    ExitCode::SUCCESS
}

fn run_compile(args: CompileArgs) -> ExitCode {
    let Some(step_file) = args.step_file else {
        eprintln!("error: missing <STEP_FILE> argument. Run `design2cnc --help` for usage.");
        return ExitCode::FAILURE;
    };

    let step_bytes = match fs::read(&step_file) {
        Ok(b) => b,
        Err(e) => {
            eprintln!("error: failed to read {}: {e}", step_file.display());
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
        req.part_name = step_file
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
    if let Some(ShopCribArg::M80) = args.shop_crib {
        req.tools = Some(internal_shop_m80_milling_tools());
        req.strict_owned_tools = true;
        if req.optional_stop.is_none() {
            req.optional_stop = Some(true);
        }
        if req.controller.is_none() {
            req.controller = Some("mitsubishi_m80".to_string());
        }
    }
    if args.optional_stop {
        req.optional_stop = Some(true);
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
                        .join("\n\n")
                };
                if let Err(e) = fs::write(path, nc_text.as_bytes()) {
                    eprintln!("error: failed to write {}: {e}", path.display());
                    return ExitCode::FAILURE;
                }
            }
            if args.studio {
                let url = build_studio_url(&args.studio_url, &res.part_name, &res.clearnc_source);
                if open_in_browser(&url) {
                    eprintln!("Opened in ClearNC Studio ({} bytes client-side hash).", url.len());
                } else {
                    eprintln!("Open in ClearNC Studio:\n{url}");
                }
            }
            match serde_json::to_string_pretty(&res) {
                Ok(json_out) => {
                    if let Some(ref path) = args.out_json {
                        if let Err(e) = fs::write(path, json_out.as_bytes()) {
                            eprintln!("error: failed to write {}: {e}", path.display());
                            return ExitCode::FAILURE;
                        }
                        println!(
                            "ok={} process={} controller={} material={} setups={} clearnc_lines={} nc_bytes={} cycle_s={:.1}",
                            res.ok,
                            res.process_family,
                            res.controller,
                            res.material,
                            res.setups_nc.len(),
                            res.clearnc_source.lines().count(),
                            res.setups_nc.iter().map(|(_, s)| s.len()).sum::<usize>(),
                            res.estimated_cycle_seconds.unwrap_or(0.0),
                        );
                        if !res.ok && !res.errors.is_empty() {
                            for err in &res.errors {
                                eprintln!("diagnostic error: {err}");
                            }
                        }
                    } else if args.out_clearnc.is_some() || args.out_nc.is_some() || args.studio {
                        println!(
                            "ok={} process={} controller={} material={} setups={} clearnc_lines={} nc_bytes={} cycle_s={:.1}",
                            res.ok,
                            res.process_family,
                            res.controller,
                            res.material,
                            res.setups_nc.len(),
                            res.clearnc_source.lines().count(),
                            res.setups_nc.iter().map(|(_, s)| s.len()).sum::<usize>(),
                            res.estimated_cycle_seconds.unwrap_or(0.0),
                        );
                        if !res.ok && !res.errors.is_empty() {
                            for err in &res.errors {
                                eprintln!("diagnostic error: {err}");
                            }
                        }
                    } else {
                        println!("{json_out}");
                    }
                }
                Err(e) => {
                    eprintln!("error: failed to serialize result: {e}");
                    return ExitCode::FAILURE;
                }
            }
            if res.ok {
                ExitCode::SUCCESS
            } else {
                ExitCode::from(2)
            }
        }
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}

fn truncate(s: &str, max: usize) -> String {
    if s.chars().count() <= max {
        s.to_string()
    } else {
        let cut: String = s.chars().take(max.saturating_sub(1)).collect();
        format!("{cut}...")
    }
}

fn base64url_encode(input: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";
    let mut out = String::with_capacity((input.len() * 4).div_ceil(3));
    for chunk in input.chunks(3) {
        let b0 = chunk[0] as u32;
        let b1 = if chunk.len() > 1 { chunk[1] as u32 } else { 0 };
        let b2 = if chunk.len() > 2 { chunk[2] as u32 } else { 0 };
        let n = (b0 << 16) | (b1 << 8) | b2;
        out.push(TABLE[((n >> 18) & 63) as usize] as char);
        out.push(TABLE[((n >> 12) & 63) as usize] as char);
        if chunk.len() > 1 {
            out.push(TABLE[((n >> 6) & 63) as usize] as char);
        }
        if chunk.len() > 2 {
            out.push(TABLE[(n & 63) as usize] as char);
        }
    }
    out
}

fn url_encode_title(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for b in s.bytes() {
        if b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.' | b'~') {
            out.push(b as char);
        } else {
            out.push_str(&format!("%{b:02X}"));
        }
    }
    out
}

fn build_studio_url(base: &str, part_name: &str, clearnc_source: &str) -> String {
    let base_clean = base.split('#').next().unwrap_or(base);
    let encoded = base64url_encode(clearnc_source.as_bytes());
    let title = url_encode_title(part_name);
    format!("{base_clean}#cnc={encoded}&title={title}")
}

fn open_in_browser(url: &str) -> bool {
    #[cfg(target_os = "windows")]
    {
        Command::new("cmd")
            .args(["/C", "start", "", url])
            .spawn()
            .is_ok()
    }
    #[cfg(target_os = "macos")]
    {
        Command::new("open").arg(url).spawn().is_ok()
    }
    #[cfg(all(unix, not(target_os = "macos")))]
    {
        Command::new("xdg-open").arg(url).spawn().is_ok()
    }
}
