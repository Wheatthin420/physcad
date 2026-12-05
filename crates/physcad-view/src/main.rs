use std::path::PathBuf;

fn usage() -> ! {
    eprintln!(
        "usage: physcad-view [--capture OUT.png [--width W --height H]]\n\
         \x20 [--model FILE.pcm] open the M8b timeline editor on a model\n\
         \x20 with no args: open the demo window (needs a display)"
    );
    std::process::exit(2);
}

fn main() {
    let mut args = std::env::args().skip(1);
    let mut capture: Option<PathBuf> = None;
    let mut model_path: Option<PathBuf> = None;
    let mut width = 1280u32;
    let mut height = 720u32;
    while let Some(a) = args.next() {
        match a.as_str() {
            "--capture" => {
                let Some(p) = args.next() else {
                    eprintln!("--capture requires a path");
                    usage();
                };
                capture = Some(PathBuf::from(p));
            }
            "--width" => {
                let Some(v) = args.next() else {
                    eprintln!("--width requires a value");
                    usage();
                };
                match v.parse() {
                    Ok(n) => width = n,
                    Err(_) => {
                        eprintln!("bad --width: {v}");
                        usage();
                    }
                }
            }
            "--height" => {
                let Some(v) = args.next() else {
                    eprintln!("--height requires a value");
                    usage();
                };
                match v.parse() {
                    Ok(n) => height = n,
                    Err(_) => {
                        eprintln!("bad --height: {v}");
                        usage();
                    }
                }
            }
            "--model" => {
                let Some(v) = args.next() else {
                    eprintln!("--model requires a path");
                    usage();
                };
                model_path = Some(PathBuf::from(v));
            }
            "-h" | "--help" => usage(),
            other => {
                eprintln!("unknown argument: {other}");
                usage();
            }
        }
    }

    match capture {
        Some(path) => {
            let report =
                physcad_view::renderer::capture_png(&path, width, height).unwrap_or_else(|e| {
                    eprintln!("capture failed: {e}");
                    std::process::exit(1);
                });
            println!(
                "adapter: {} ({} / {})\n{}x{} -> {}\ndistinct colors: {}",
                report.adapter_name,
                report.adapter_device_type,
                report.adapter_backend,
                report.width,
                report.height,
                report.png_path,
                report.distinct_colors,
            );
        }
        None => {
            if let Some(p) = model_path {
                let src = match std::fs::read_to_string(&p) {
                    Ok(s) => s,
                    Err(e) => {
                        eprintln!("cannot read {}: {e}", p.display());
                        std::process::exit(1);
                    }
                };
                let model = match physcad::model::parse_model(&src, &p.display().to_string()) {
                    Ok(m) => m,
                    Err(e) => {
                        eprintln!("parse failed: {e:?}");
                        std::process::exit(1);
                    }
                };
                if let Err(e) = physcad_view::app::run_model(model, p) {
                    eprintln!("viewer exited with error: {e}");
                    std::process::exit(1);
                }
            } else if let Err(e) = physcad_view::app::run() {
                eprintln!("viewer exited with error: {e}");
                std::process::exit(1);
            }
        }
    }
}
