//! Offline summary of a Decision API session log (JSON Lines, written when
//! `DECISION_API_SESSION_LOG` is set; see `decision_api::session_log`).
//!
//! Usage:
//!
//! ```text
//! cargo run -p decision-api --bin session-replay -- session.jsonl
//! ```
//!
//! Prints, per car: duration, running and line-lost snapshots and
//! episodes, commanded-speed distribution, STOP commands and stop reasons,
//! and snapshot-gap statistics. Malformed lines are counted and reported
//! by line number, never fatal.

use std::fs::File;
use std::io::BufReader;
use std::process::ExitCode;

use decision_api::session_log::{format_summary, summarize};

const USAGE: &str = "usage: session-replay <session.jsonl>";

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let path = match args.as_slice() {
        [flag] if flag == "-h" || flag == "--help" => {
            println!("{USAGE}");
            return ExitCode::SUCCESS;
        }
        [path] => path,
        _ => {
            eprintln!("{USAGE}");
            return ExitCode::from(2);
        }
    };
    let file = match File::open(path) {
        Ok(file) => file,
        Err(err) => {
            eprintln!("error: cannot open {path}: {err}");
            return ExitCode::from(1);
        }
    };
    match summarize(BufReader::new(file)) {
        Ok(summary) => {
            print!("{}", format_summary(&summary));
            ExitCode::SUCCESS
        }
        Err(err) => {
            eprintln!("error: cannot read {path}: {err}");
            ExitCode::from(1)
        }
    }
}
