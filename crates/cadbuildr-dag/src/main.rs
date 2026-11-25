//! `cadbuildr-dag <dag.json> [--stl out.stl] [--repeat N] [--chord mm]`
//!
//! Compiles a foundation DAG with solidcore and prints one JSON line: parts (name, volume,
//! triangles, bbox), errors, unsupported node types and timings (the first run, then the best of
//! `--repeat` warm runs). With `--stl`, writes every part's triangles to one binary STL.

use std::io::Write;
use std::time::Instant;

use solidcraft_kernel::MeshTolerance;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let path = args.get(1).expect("usage: cadbuildr-dag <dag.json> [--stl out.stl] [--repeat N] [--chord mm]");
    let opt = |k: &str| args.iter().position(|a| a == k).and_then(|i| args.get(i + 1)).cloned();
    let repeat: usize = opt("--repeat").and_then(|v| v.parse().ok()).unwrap_or(0);
    let chord: f64 = opt("--chord").and_then(|v| v.parse().ok()).unwrap_or(0.1);
    let tol = MeshTolerance::display(chord);
    let json = std::fs::read_to_string(path).expect("read DAG");

    let t0 = Instant::now();
    let (meshes, res, first) = match cadbuildr_dag::compile_meshes(&json, &tol) {
        Ok(v) => v,
        Err(e) => {
            println!("{}", serde_json::json!({ "ok": false, "error": e }));
            return;
        }
    };
    let cold_ms = t0.elapsed().as_secs_f64() * 1e3;
    let mut warm_ms = f64::INFINITY;
    for _ in 0..repeat {
        let t = Instant::now();
        let _ = cadbuildr_dag::compile_meshes(&json, &tol);
        warm_ms = warm_ms.min(t.elapsed().as_secs_f64() * 1e3);
    }

    let mut parts = vec![];
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    let mut tris = 0usize;
    for (m, p) in meshes.iter().zip(&res.parts) {
        for c in m.positions.chunks(3) {
            for k in 0..3 {
                lo[k] = lo[k].min(f64::from(c[k]));
                hi[k] = hi[k].max(f64::from(c[k]));
            }
        }
        tris += m.indices.len() / 3;
        parts.push(serde_json::json!({ "name": m.name, "volume": cadbuildr_dag::volume(&p.body), "triangles": m.indices.len() / 3 }));
    }
    if let Some(out) = opt("--stl") {
        let mut buf = vec![0u8; 80];
        buf.extend_from_slice(&(tris as u32).to_le_bytes());
        for m in &meshes {
            for t in m.indices.chunks(3) {
                buf.extend_from_slice(&[0u8; 12]);
                for &i in t {
                    for k in 0..3 {
                        buf.extend_from_slice(&m.positions[i as usize * 3 + k].to_le_bytes());
                    }
                }
                buf.extend_from_slice(&[0u8; 2]);
            }
        }
        std::fs::File::create(out).and_then(|mut f| f.write_all(&buf)).expect("write STL");
    }
    let volume: f64 = parts.iter().filter_map(|p| p["volume"].as_f64()).filter(|v| v.is_finite()).sum();
    println!(
        "{}",
        serde_json::json!({
            "ok": !meshes.is_empty(),
            "parts": parts,
            "volume": volume,
            "triangles": tris,
            "bbox": [lo, hi],
            "errors": res.errors,
            "unsupported": res.unsupported,
            "cold_ms": cold_ms,
            "compile_ms": first.compile_ms,
            "mesh_ms": first.mesh_ms,
            "peak_rss_mb": peak_rss_mb(),
            "warm_ms": if warm_ms.is_finite() { serde_json::json!(warm_ms) } else { serde_json::Value::Null },
        })
    );
}

/// Peak resident memory of this process (Linux), in MB.
fn peak_rss_mb() -> Option<f64> {
    let s = std::fs::read_to_string("/proc/self/status").ok()?;
    let line = s.lines().find(|l| l.starts_with("VmHWM:"))?;
    let kb: f64 = line.split_whitespace().nth(1)?.parse().ok()?;
    Some(kb / 1024.0)
}
