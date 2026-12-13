//! toy_slam_cli: runs the same VINS pipeline as the app on recorded data.
//!
//! ```text
//! toy_slam_cli euroc <MH_xx dir> --config <yaml> --out <dir>
//! toy_slam_cli replay <session> [--every-frame] [--config <yaml>] --out <dir>
//! toy_slam_cli export-kalibr <session> <out>
//! toy_slam_cli import-kalibr <camchain-imucam.yaml> <source_key> [--out <dir>]
//! ```
//! `euroc` and `replay` also take `--vocabulary <brief_k10L6.bin>` and
//! `--brief-pattern <brief_pattern.yml>` (default: the vendored files).

mod kalibr;
mod run;

use std::path::PathBuf;
use std::process::ExitCode;

const USAGE: &str = "usage:
  toy_slam_cli euroc <MH_xx dir> --config <yaml> --out <dir> [--vocabulary <bin>] [--brief-pattern <yml>]
  toy_slam_cli replay <session> [--every-frame] [--config <yaml>] --out <dir> [--vocabulary <bin>] [--brief-pattern <yml>]
  toy_slam_cli export-kalibr <session> <out>
  toy_slam_cli import-kalibr <camchain-imucam.yaml> <source_key> [--out <dir>]";

const SUPPORT_FILES: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../vins/upstream/support_files");

/// Positional arguments, `--flag value` options and bare `--switch`es.
struct Args {
    positional: Vec<String>,
    options: Vec<(String, Option<String>)>,
}

impl Args {
    fn parse(raw: impl Iterator<Item = String>, switches: &[&str]) -> Result<Self, String> {
        let mut positional = Vec::new();
        let mut options = Vec::new();
        let mut raw = raw.peekable();
        while let Some(arg) = raw.next() {
            if let Some(name) = arg.strip_prefix("--") {
                if switches.contains(&name) {
                    options.push((name.to_string(), None));
                } else {
                    let value = raw.next().ok_or_else(|| format!("--{name} needs a value"))?;
                    options.push((name.to_string(), Some(value)));
                }
            } else {
                positional.push(arg);
            }
        }
        Ok(Self { positional, options })
    }

    fn option(&self, name: &str) -> Option<PathBuf> {
        self.options
            .iter()
            .rev()
            .find(|(key, _)| key == name)
            .and_then(|(_, value)| value.as_ref().map(PathBuf::from))
    }

    fn required(&self, name: &str) -> Result<PathBuf, String> {
        self.option(name).ok_or_else(|| format!("--{name} is required"))
    }

    fn switch(&self, name: &str) -> bool {
        self.options
            .iter()
            .any(|(key, value)| key == name && value.is_none())
    }

    fn positional(&self, count: usize) -> Result<&[String], String> {
        if self.positional.len() == count {
            Ok(&self.positional)
        } else {
            Err(format!(
                "expected {count} arguments, got {}",
                self.positional.len()
            ))
        }
    }

    fn support(&self) -> run::SupportFiles {
        run::SupportFiles {
            vocabulary: self
                .option("vocabulary")
                .unwrap_or_else(|| PathBuf::from(SUPPORT_FILES).join("brief_k10L6.bin")),
            brief_pattern: self
                .option("brief-pattern")
                .unwrap_or_else(|| PathBuf::from(SUPPORT_FILES).join("brief_pattern.yml")),
        }
    }
}

fn main() -> ExitCode {
    let mut raw = std::env::args().skip(1);
    let command = raw.next().unwrap_or_default();
    let result = Args::parse(raw, &["every-frame"]).and_then(|args| match command.as_str() {
        "euroc" => {
            let [dataset] = args.positional(1)? else {
                unreachable!()
            };
            run::euroc(
                dataset.as_ref(),
                &args.required("config")?,
                &args.required("out")?,
                &args.support(),
            )
        }
        "replay" => {
            let [session] = args.positional(1)? else {
                unreachable!()
            };
            run::replay(
                session.as_ref(),
                args.option("config").as_deref(),
                args.switch("every-frame"),
                &args.required("out")?,
                &args.support(),
            )
        }
        "export-kalibr" => {
            let [session, out] = args.positional(2)? else {
                unreachable!()
            };
            kalibr::export(session.as_ref(), out.as_ref())
        }
        "import-kalibr" => {
            let [camchain, source_key] = args.positional(2)? else {
                unreachable!()
            };
            let out = args.option("out").unwrap_or_else(|| PathBuf::from("calib"));
            kalibr::import(camchain.as_ref(), source_key, &out)
        }
        _ => Err(USAGE.to_string()),
    });
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("error: {error}");
            ExitCode::FAILURE
        }
    }
}
