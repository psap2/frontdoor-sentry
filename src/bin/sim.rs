use std::path::PathBuf;
use std::process::ExitCode;

use diy_sentry::messages::Message;
use diy_sentry::sim::SimConfig;
use diy_sentry::{recording, scenario, sim};

const USAGE: &str = "\
Usage: sim [--scenario NAME] [--seed N] [--out FILE]

  --scenario NAME   which scene to run 
  --seed N          random seed
  --out FILE        where to save 
";

struct Args {
    scenario: String,
    out: Option<PathBuf>,
    cfg: SimConfig,
}

fn parse_args() -> Result<Args, String> {
    let mut args = Args {
        scenario: "walk-to-door".to_string(),
        out: None,
        cfg: SimConfig::default(),
    };
    let mut it = std::env::args().skip(1);
    while let Some(flag) = it.next() {
        if flag == "--help" || flag == "-h" {
            return Err(String::new());
        }
        let value = it.next().ok_or(format!("{flag} needs a value"))?;
        match flag.as_str() {
            "--scenario" => args.scenario = value,
            "--out" => args.out = Some(PathBuf::from(value)),
            "--seed" => {
                args.cfg.seed = value
                    .parse()
                    .map_err(|_| format!("--seed: '{value}' is not a whole number"))?
            }
            _ => return Err(format!("unknown option {flag}")),
        }
    }
    Ok(args)
}

fn main() -> ExitCode {
    let args = match parse_args() {
        Ok(a) => a,
        Err(msg) => {
            if !msg.is_empty() {
                eprintln!("error: {msg}\n");
            }
            eprint!("{USAGE}");
            eprintln!("\nScenarios: {}", scenario::NAMES.join(", "));
            return if msg.is_empty() { ExitCode::SUCCESS } else { ExitCode::FAILURE };
        }
    };

    let Some(scene) = scenario::by_name(&args.scenario) else {
        eprintln!(
            "error: no scenario called '{}'. Choose from: {}",
            args.scenario,
            scenario::NAMES.join(", ")
        );
        return ExitCode::FAILURE;
    };

    let messages = sim::run(&scene, &args.cfg);

    let out = args.out.unwrap_or_else(|| {
        PathBuf::from(format!("recordings/{}-seed{}.jsonl", scene.name, args.cfg.seed))
    });
    if let Some(dir) = out.parent().filter(|d| !d.as_os_str().is_empty()) {
        if let Err(e) = std::fs::create_dir_all(dir) {
            eprintln!("error: cannot create {}: {e}", dir.display());
            return ExitCode::FAILURE;
        }
    }
    if let Err(e) = recording::write(&out, &messages) {
        eprintln!("error: cannot write {}: {e}", out.display());
        return ExitCode::FAILURE;
    }

    let (mut truth, mut radar, mut detections) = (0, 0, 0);
    for m in &messages {
        match m {
            Message::Truth(_) => truth += 1,
            Message::Radar(f) => {
                radar += 1;
                detections += f.targets.len();
            }
        }
    }
    println!("scenario    {} ({} s), seed {}", scene.name, scene.duration, args.cfg.seed);
    println!("truth       {truth} frames");
    println!("radar       {radar} frames, {detections} detections");
    println!("saved to    {}", out.display());
    ExitCode::SUCCESS
}
