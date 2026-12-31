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
    build_milling_setup, controller_export_filename, internal_shop_m80_milling_tools,
    normalize_gcode_crlf, step_to_nc, PresetOverrides, ProcessOverride, StepToNcRequest,
    ThreadCycleMode,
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

#[derive(Copy, Clone, Debug, ValueEnum)]
enum ThreadCycleArg {
    G92,
    G76TwoLine,
    G76OneLine,
}

impl From<ThreadCycleArg> for ThreadCycleMode {
    fn from(value: ThreadCycleArg) -> Self {
        match value {
            ThreadCycleArg::G92 => ThreadCycleMode::G92,
            ThreadCycleArg::G76TwoLine => ThreadCycleMode::G76TwoLine,
            ThreadCycleArg::G76OneLine => ThreadCycleMode::G76OneLine,
        }
    }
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
    /// Check that a ClearNC milling program's clamps hold the part against the cutting forces of
    /// every feature (sliding, twisting, tipping, lift, each contact by itself), stage by stage
    CheckHolding(CheckHoldingArgs),
}

#[derive(ClapArgs, Debug)]
struct CheckHoldingArgs {
    /// ClearNC program (.cnc), or a compile JSON with `--compiled`.
    input: PathBuf,
    /// The input is ClearNC compile JSON (e.g. `clearnc compile --json`) instead of a .cnc program.
    #[arg(long)]
    compiled: bool,
    /// Controller / machine profile for compiling the program.
    #[arg(long)]
    controller: Option<String>,
    /// Clamp force of one strap / toe clamp at the part, kN, where the program gives none
    /// (`force_kn:` on a clamp, `clamp_force_kn:` on the workholding).
    #[arg(long, default_value_t = 10.0)]
    strap_kn: f64,
    /// Vise clamp force, kN, where the program gives none.
    #[arg(long, default_value_t = 20.0)]
    vise_kn: f64,
    /// Static friction coefficient at clamp pads and table.
    #[arg(long, default_value_t = 0.15)]
    friction: f64,
    /// Safety factor on cutting force.
    #[arg(long, default_value_t = 2.5)]
    safety_factor: f64,
    /// Face mill insert lead angle, degrees.
    #[arg(long, default_value_t = 90.0)]
    face_kappa: f64,
    /// Vise jaw width along X, mm.
    #[arg(long, default_value_t = 150.0)]
    jaw_width: f64,
    /// Bending / vibration of unsupported parts of the workpiece that is still accepted, mm.
    #[arg(long, default_value_t = 0.05)]
    vibration_limit: f64,
    /// Lower the feed of features that move the part and write the changed program here.
    #[arg(long, conflicts_with = "compiled")]
    fix: Option<PathBuf>,
    /// Write the full JSON report to this file.
    #[arg(long)]
    json: Option<PathBuf>,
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

    /// First-article proving mode (enables M01 between tools, safe restart blocks, and DTG checkpoints).
    #[arg(long)]
    prove: bool,

    /// Emit deterministic self-contained N-numbered safe-restart blocks at tool/stage boundaries.
    #[arg(long)]
    safe_restart: bool,

    /// Pre-stage next tool (`T<next>`) right after `T<cur> M06` for ATC double-arm changers.
    #[arg(long)]
    prestage_next_tool: bool,

    /// Emit dedicated soft-jaw pocket sub-programs (`setup_N_soft_jaws`) when a setup uses soft jaws.
    #[arg(long)]
    soft_jaw_subprograms: bool,

    /// Multi-stage export filter: compile ONLY the specified stage (name or 1-based index).
    #[arg(long)]
    only_stage: Option<String>,

    /// Multi-stage resume filter: skip earlier stages and resume from the specified stage.
    #[arg(long)]
    resume_from_stage: Option<String>,

    /// Generate companion one-time tool touch-off NC program (`tool_setup_gcode`) for all used tools.
    #[arg(long)]
    tool_setup: bool,

    /// Write companion tool touch-off NC program to this path (implies `--tool-setup`).
    #[arg(long)]
    out_setup_nc: Option<PathBuf>,

    /// Print the ClearNC Pre-Flight Operator Setup Card summary.
    #[arg(long)]
    setup_card: bool,

    /// Print the ClearNC Process Health & physics gauge summary.
    #[arg(long)]
    health: bool,

    /// Run ClearNC formal safety certification (`clearnc::certify_program`).
    #[arg(long)]
    certify: bool,

    /// Enable ClearNC tool-change ordering optimization across operations.
    #[arg(long)]
    optimize_tool_changes: bool,

    /// Datum pickup mode (`auto`, `manual`, `guided_macro`, `probe`).
    #[arg(long)]
    pickup_mode: Option<String>,

    /// Indicate machine has an active spindle/turret touch probe (`has_probe = true`).
    #[arg(long)]
    has_probe: bool,

    /// Machine vise jaw width in mm (default 150 mm).
    #[arg(long)]
    vise_jaw_width: Option<f64>,

    /// Machine vise maximum jaw opening in mm (default 200 mm; configurable up to 300+ mm).
    #[arg(long)]
    vise_max_opening: Option<f64>,

    /// Lathe threading G-code cycle override (`g92`, `g76-two-line`, `g76-one-line`).
    #[arg(long, value_enum)]
    thread_cycle: Option<ThreadCycleArg>,

    /// Emit `G28 U0.` / `G28 W0.` before lathe tool changes and program end.
    #[arg(long)]
    use_g28_home: bool,

    /// Lathe tailstock quill engage M-code override (default `M21`).
    #[arg(long)]
    tailstock_engage_code: Option<String>,

    /// Lathe tailstock quill retract M-code override (default `M22`).
    #[arg(long)]
    tailstock_retract_code: Option<String>,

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

    /// Write compiled G-code NC output to this file path (or controller-sanitized files if a directory).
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
        Some(Commands::CheckHolding(args)) => run_check_holding(args),
        None => run_compile(cli.direct),
    }
}

fn run_check_holding(args: CheckHoldingArgs) -> ExitCode {
    let text = match fs::read_to_string(&args.input) {
        Ok(t) => t,
        Err(e) => {
            eprintln!("error: cannot read {}: {e}", args.input.display());
            return ExitCode::FAILURE;
        }
    };
    let compiled: Value = if args.compiled {
        match serde_json::from_str(&text) {
            Ok(v) => v,
            Err(e) => {
                eprintln!("error: {} is not compile JSON: {e}", args.input.display());
                return ExitCode::FAILURE;
            }
        }
    } else {
        let opts = clearnc::CompileOptions { controller: args.controller.clone(), ..Default::default() };
        let res = clearnc::compile_program_with_config(&text, &opts);
        match serde_json::to_value(&res) {
            Ok(v) => v,
            Err(e) => {
                eprintln!("error: compile result: {e}");
                return ExitCode::FAILURE;
            }
        }
    };
    if compiled.pointer("/simulation/setups").is_none() {
        eprintln!("error: ClearNC produced no milling simulation (compile errors?)");
        if let Some(d) = compiled.pointer("/validation/diagnostics").and_then(Value::as_array) {
            for x in d.iter().filter(|x| x["severity"] == "error").take(10) {
                eprintln!("  {} {}", x["code"].as_str().unwrap_or(""), x["message"].as_str().unwrap_or(""));
            }
        }
        return ExitCode::FAILURE;
    }
    let opts = d2cnc_clearnc::clearnc_holding::HoldingOptions {
        strap_kn: args.strap_kn,
        vise_kn: args.vise_kn,
        friction: args.friction,
        safety_factor: args.safety_factor,
        face_kappa_deg: args.face_kappa,
        jaw_width_mm: args.jaw_width,
        vibration_limit_mm: args.vibration_limit,
        ..Default::default()
    };
    let mut report = d2cnc_clearnc::clearnc_holding::check_holding(&compiled, &opts);
    if let Some(out) = &args.fix {
        let fix = d2cnc_clearnc::clearnc_holding::hold_by_feed(&text, &opts, |src| {
            let o = clearnc::CompileOptions { controller: args.controller.clone(), ..Default::default() };
            let v = serde_json::to_value(clearnc::compile_program_with_config(src, &o)).map_err(|e| e.to_string())?;
            if v.pointer("/simulation/setups").is_none() {
                return Err("ClearNC rejects the program with the lower feed".to_string());
            }
            Ok(v)
        });
        match fix {
            Ok(f) => {
                if let Err(e) = fs::write(out, &f.source) {
                    eprintln!("error: cannot write {}: {e}", out.display());
                    return ExitCode::FAILURE;
                }
                for line in d2cnc_clearnc::clearnc_holding::hold_fix_text(&f) {
                    println!("{line}");
                }
                println!("Program written to {}\n", out.display());
                report = f.report;
            }
            Err(e) => {
                eprintln!("error: {e}");
                return ExitCode::FAILURE;
            }
        }
    }
    print!("{}", d2cnc_clearnc::clearnc_holding::holding_report_text(&report));
    if let Some(p) = &args.json {
        if let Err(e) = fs::write(p, serde_json::to_string_pretty(&report).unwrap_or_default()) {
            eprintln!("error: cannot write {}: {e}", p.display());
            return ExitCode::FAILURE;
        }
    }
    if report["ok"].as_bool().unwrap_or(false) { ExitCode::SUCCESS } else { ExitCode::from(2) }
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
    if args.vise_jaw_width.is_some() || args.vise_max_opening.is_some() {
        let mut wh = req
            .workholding
            .take()
            .and_then(|v| v.as_object().cloned())
            .unwrap_or_default();
        if let Some(jw) = args.vise_jaw_width.filter(|&v| v > 0.0) {
            wh.insert("jaw_width_mm".to_string(), json!(jw));
        }
        if let Some(mo) = args.vise_max_opening.filter(|&v| v > 0.0) {
            wh.insert("max_opening_mm".to_string(), json!(mo));
        }
        req.workholding = Some(Value::Object(wh));
    }
    if args.prove
        || args.safe_restart
        || args.prestage_next_tool
        || args.soft_jaw_subprograms
        || args.only_stage.is_some()
        || args.resume_from_stage.is_some()
        || args.optional_stop
    {
        let mut mp = req.mill3_post.clone().unwrap_or_default();
        if args.prove {
            mp.prove_mode = true;
        }
        if args.safe_restart {
            mp.safe_restart_blocks = true;
        }
        if args.optional_stop {
            mp.optional_stop_on_tool_change = true;
        }
        if args.prestage_next_tool {
            mp.prestage_next_tool = true;
        }
        if args.soft_jaw_subprograms {
            mp.emit_soft_jaw_subprograms = true;
        }
        if let Some(ref stage) = args.only_stage {
            mp.only_stage = Some(stage.clone());
        }
        if let Some(ref stage) = args.resume_from_stage {
            mp.resume_from_stage = Some(stage.clone());
        }
        req.mill3_post = Some(mp);
    }
    if args.thread_cycle.is_some()
        || args.use_g28_home
        || args.tailstock_engage_code.is_some()
        || args.tailstock_retract_code.is_some()
    {
        let mut lp = req.lathe_post.clone().unwrap_or_default();
        if let Some(tc) = args.thread_cycle {
            lp.thread_cycle = Some(tc.into());
        }
        if args.use_g28_home {
            lp.use_g28_home = true;
        }
        if let Some(ref code) = args.tailstock_engage_code {
            lp.tailstock_engage_code = code.clone();
        }
        if let Some(ref code) = args.tailstock_retract_code {
            lp.tailstock_retract_code = code.clone();
        }
        req.lathe_post = Some(lp);
    }
    if args.tool_setup || args.out_setup_nc.is_some() {
        let mut ts = req.tool_setup.clone().unwrap_or_default();
        ts.include_all_tools = true;
        req.tool_setup = Some(ts);
    }
    if args.certify {
        req.certify = true;
    }
    if args.optimize_tool_changes {
        req.optimize_tool_changes = Some(true);
    }
    if let Some(ref pm) = args.pickup_mode {
        req.pickup_mode = Some(pm.clone());
    }
    if args.has_probe {
        req.has_probe = Some(true);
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
            let is_lathe = res.process_family == "lathe";
            if let Some(ref path) = args.out_clearnc {
                if let Err(e) = fs::write(path, res.clearnc_source.as_bytes()) {
                    eprintln!("error: failed to write {}: {e}", path.display());
                    return ExitCode::FAILURE;
                }
            }
            if let Some(ref path) = args.out_nc {
                if path.is_dir() {
                    for (idx, (setup_name, nc)) in res.setups_nc.iter().enumerate() {
                        let suffix = if res.setups_nc.len() > 1 {
                            Some(setup_name.as_str())
                        } else {
                            None
                        };
                        let fname = controller_export_filename(
                            &res.part_name,
                            Some(&res.controller),
                            suffix,
                            is_lathe,
                        );
                        let target = path.join(fname);
                        let payload = normalize_gcode_crlf(nc);
                        if let Err(e) = fs::write(&target, payload.as_bytes()) {
                            eprintln!(
                                "error: failed to write setup {} to {}: {e}",
                                idx + 1,
                                target.display()
                            );
                            return ExitCode::FAILURE;
                        }
                    }
                } else {
                    let nc_text = if res.setups_nc.len() == 1 {
                        normalize_gcode_crlf(&res.setups_nc[0].1)
                    } else {
                        let combined = res
                            .setups_nc
                            .iter()
                            .map(|(name, nc)| format!("(=== {name} ===)\n{nc}"))
                            .collect::<Vec<_>>()
                            .join("\n\n");
                        normalize_gcode_crlf(&combined)
                    };
                    if let Err(e) = fs::write(path, nc_text.as_bytes()) {
                        eprintln!("error: failed to write {}: {e}", path.display());
                        return ExitCode::FAILURE;
                    }
                }
            }
            if let Some(ref path) = args.out_setup_nc {
                if let Some(ref ts_nc) = res.tool_setup_gcode {
                    let target = if path.is_dir() {
                        let fname = controller_export_filename(
                            &res.part_name,
                            Some(&res.controller),
                            Some("TOOL_SETUP"),
                            is_lathe,
                        );
                        path.join(fname)
                    } else {
                        path.clone()
                    };
                    let payload = normalize_gcode_crlf(ts_nc);
                    if let Err(e) = fs::write(&target, payload.as_bytes()) {
                        eprintln!("error: failed to write {}: {e}", target.display());
                        return ExitCode::FAILURE;
                    }
                } else {
                    eprintln!("warning: no tool_setup_gcode emitted for this program");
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
            let print_summary_mode = args.out_json.is_some()
                || args.out_clearnc.is_some()
                || args.out_nc.is_some()
                || args.out_setup_nc.is_some()
                || args.setup_card
                || args.health
                || args.studio;
            match serde_json::to_string_pretty(&res) {
                Ok(json_out) => {
                    if let Some(ref path) = args.out_json {
                        if let Err(e) = fs::write(path, json_out.as_bytes()) {
                            eprintln!("error: failed to write {}: {e}", path.display());
                            return ExitCode::FAILURE;
                        }
                    }
                    if print_summary_mode {
                        println!(
                            "ok={} process={} controller={} material={} setups={} clearnc_lines={} nc_bytes={} cycle_s={:.1} errors={} warnings={}",
                            res.ok,
                            res.process_family,
                            res.controller,
                            res.material,
                            res.setups_nc.len(),
                            res.clearnc_source.lines().count(),
                            res.setups_nc.iter().map(|(_, s)| s.len()).sum::<usize>(),
                            res.estimated_cycle_seconds.unwrap_or(0.0),
                            res.error_count,
                            res.warning_count,
                        );
                        if let Some(ref cert) = res.certification {
                            println!(
                                "certification: ok={} status={} engine={} invariants={} failures={}",
                                cert.ok,
                                cert.status,
                                cert.engine,
                                cert.invariants_verified.len(),
                                cert.failures.len(),
                            );
                        }
                        if args.health {
                            if let Some(ref health) = res.process_health {
                                if let Ok(s) = serde_json::to_string_pretty(health) {
                                    println!("--- PROCESS HEALTH ---\n{s}");
                                }
                            }
                        }
                        if args.setup_card {
                            if let Some(ref card) = res.setup_card {
                                if let Ok(s) = serde_json::to_string_pretty(card) {
                                    println!("--- PRE-FLIGHT SETUP CARD ---\n{s}");
                                }
                            }
                        }
                        if !res.warnings.is_empty() {
                            for warn in &res.warnings {
                                eprintln!("warning: {warn}");
                            }
                        }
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
