//! Command line tool for scenario files.
//!
//! ```text
//! scenario check <file.json>                 list problems (exit 1 on errors)
//! scenario run <file.json> [out.jsonl]       record a run for viewer/ (stdout if no file)
//! scenario summary <file.json>               run without a recording; print totals as JSON
//! scenario examples-js <dir>                 write editor/examples.js from the files in <dir>
//! ```

use std::fs;
use std::io::{self, BufWriter, Write};
use std::process::ExitCode;

use traffic_scenario::{check, load, parse, Recorder, Scenario, Severity};
use traffic_sim::Params;

fn read(path: &str) -> Result<Scenario, String> {
    let text = fs::read_to_string(path).map_err(|e| format!("cannot read {path}: {e}"))?;
    parse(&text).map_err(|p| p.to_string())
}

fn usage() -> ExitCode {
    eprintln!(
        "usage: scenario check <file.json>\n       scenario run <file.json> [out.jsonl]\n       scenario summary <file.json>\n       scenario examples-js <dir> > editor/examples.js"
    );
    ExitCode::from(2)
}

fn run(path: &str, out: Option<&str>, record: bool) -> Result<(), String> {
    let s = read(path)?;
    let loaded = load(&s, Params::default()).map_err(|ps| {
        ps.iter()
            .map(|p| p.to_string())
            .collect::<Vec<_>>()
            .join("\n")
    })?;
    for w in &loaded.warnings {
        eprintln!("{w}");
    }
    let sink: Box<dyn Write> = match (record, out) {
        (false, _) => Box::new(io::sink()),
        (true, Some(f)) => Box::new(BufWriter::new(
            fs::File::create(f).map_err(|e| format!("cannot create {f}: {e}"))?,
        )),
        (true, None) => Box::new(BufWriter::new(io::stdout().lock())),
    };
    let mut rec = Recorder::new(loaded, sink);
    let end = rec.run.end_time();
    let mut next_report = 60.0;
    while !rec.done() {
        let t = rec.advance(10.0).map_err(|e| e.to_string())?;
        if t >= next_report || rec.done() {
            eprint!("\rsimulated {t:.0} / {end:.0} s");
            next_report += 60.0;
        }
    }
    eprintln!();
    let (mut w, summary) = rec.finish().map_err(|e| e.to_string())?;
    w.flush().map_err(|e| e.to_string())?;
    let json = serde_json::to_string_pretty(&summary).unwrap();
    if record {
        eprintln!("{json}");
    } else {
        println!("{json}");
    }
    if summary.overlap_faults > 0 {
        eprintln!("warning: {} footprint overlaps in recorded frames (a model fault: open the recording and use Scan all frames)", summary.overlap_faults);
    }
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (Some(cmd), Some(path)) = (args.first(), args.get(1)) else {
        return usage();
    };
    let result = match cmd.as_str() {
        "check" => match read(path) {
            Err(e) => Err(e),
            Ok(s) => {
                let problems = check(&s, &Params::default());
                for p in &problems {
                    println!("{p}");
                }
                let errors = problems
                    .iter()
                    .filter(|p| p.severity == Severity::Error)
                    .count();
                if errors > 0 {
                    Err(format!("{errors} error(s)"))
                } else {
                    println!("ok ({} warning(s))", problems.len());
                    Ok(())
                }
            }
        },
        "run" => run(path, args.get(2).map(|s| s.as_str()), true),
        "summary" => run(path, None, false),
        "examples-js" => examples_js(std::path::Path::new(path)).map(|js| print!("{js}")),
        _ => return usage(),
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}

/// The editor's example list: every `*.json` scenario in `dir`, sorted by file
/// name, as a script that sets `window.TRAFFIC_EXAMPLES`.
fn examples_js(dir: &std::path::Path) -> Result<String, String> {
    let mut files: Vec<_> = fs::read_dir(dir)
        .map_err(|e| format!("cannot read {}: {e}", dir.display()))?
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.extension().and_then(|x| x.to_str()) == Some("json"))
        .collect();
    files.sort();
    let mut items = Vec::new();
    for p in files {
        let s = read(&p.display().to_string())?;
        let file = p.file_name().unwrap().to_string_lossy().into_owned();
        let name = if s.name.is_empty() {
            file.clone()
        } else {
            s.name.clone()
        };
        items.push(serde_json::json!({ "file": file, "name": name, "scenario": s }));
    }
    Ok(format!(
        "// Generated from scenarios/*.json. Do not edit; run:\n// cargo run -p traffic-scenario --bin scenario -- examples-js scenarios > editor/examples.js\nwindow.TRAFFIC_EXAMPLES = {};\n",
        serde_json::to_string(&items).unwrap()
    ))
}

#[cfg(test)]
mod tests {
    #[test]
    fn editor_examples_are_up_to_date() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let want = super::examples_js(&root.join("scenarios")).unwrap();
        let have = std::fs::read_to_string(root.join("editor/examples.js")).unwrap_or_default();
        assert!(
            want == have,
            "editor/examples.js is out of date: run cargo run -p traffic-scenario --bin scenario -- examples-js scenarios > editor/examples.js"
        );
    }
}
