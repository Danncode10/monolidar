//! monolidar: entry point. Parses arguments and runs the requested pipeline.

#![allow(clippy::print_stdout, clippy::print_stderr)] // the terminal is this file's job

use std::process::ExitCode;

use monolidar::app;
use monolidar::cli::{self, Command};
use monolidar::estimator::Estimator;
use monolidar::live;
use monolidar::model::DepthModel;

fn main() -> ExitCode {
    let command = match cli::parse(std::env::args().skip(1)) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("error: {e}");
            return ExitCode::from(2);
        }
    };
    match command {
        Command::Help => {
            print!("{}", cli::HELP);
            ExitCode::SUCCESS
        }
        Command::Live(cmd) => {
            println!(
                "opening camera {}... (Q or Esc to quit)",
                cmd.live.webcam.device
            );
            let result = DepthModel::load(&cmd.model, cmd.threads)
                .and_then(|m| live::run(Box::new(Estimator::new(m, cmd.size)), &cmd.live));
            match result {
                Ok(()) => ExitCode::SUCCESS,
                Err(e) => {
                    eprintln!("error: {e}");
                    ExitCode::FAILURE
                }
            }
        }
        Command::Run(opts) => match app::run(&opts, &mut |n| {
            if n % 10 == 0 {
                eprint!("\r{n} frames");
            }
        }) {
            Ok(report) => {
                eprint!("\r");
                println!(
                    "done: {} frame(s) -> {}",
                    report.frames,
                    report.output.display()
                );
                if let Some(n) = report.nearest {
                    println!("      {n}");
                }
                for extra in &report.extras {
                    println!("      also wrote {}", extra.display());
                }
                ExitCode::SUCCESS
            }
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
    }
}
