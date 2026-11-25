//! # cadbuildr-dag
//!
//! Compiles a CADbuildr foundation DAG (`show_dag(...)`, the `CompilerInputDAG` wire format)
//! into exact solidcore B-rep bodies through `solidcraft-kernel`, one handler per node type.
//!
//! The semantics follow the reference kernel (kernel-replicad / OCCT): sketches stay exact
//! (lines, circular arcs, circles, ellipses as conics), extrusions run from `start` to `end`
//! whichever is larger, a taper scales the profile about the sketch origin to `1 - taper` at
//! `end`, a Lathe is a full revolution about the axis line, a Helix3D sweep is solidcore's
//! screw sweep with the profile placed at the helix start, and a part is its operations
//! unioned and cut in order. Assemblies are already world-placed by foundation (each part's
//! frames chain to the positioned assembly frames), so joints and anchors carry no geometry.

pub mod dag;
mod nodes;

use std::time::Instant;

pub use solidcraft_kernel::MeshTolerance;
use solidcraft_kernel::Body;

pub use nodes::Part;

/// What a compile produced: the parts plus what went wrong on the way.
pub struct CompileResult {
    pub parts: Vec<Part>,
    /// Operations that failed in the kernel (the part is built without them).
    pub errors: Vec<String>,
    /// Node types this adapter has no handler for.
    pub unsupported: Vec<String>,
}

/// Compile a DAG JSON string.
pub fn compile_json(json: &str) -> Result<CompileResult, String> {
    let dag = dag::Dag::from_json(json)?;
    Ok(nodes::compile(&dag))
}

/// One part's triangles.
pub struct PartMesh {
    pub name: String,
    pub positions: Vec<f32>,
    pub indices: Vec<u32>,
    pub volume: f64,
}

/// The tolerance a viewer meshes at: 0.1 mm chord, no facet turning more than the display
/// angle.
pub fn display_tolerance() -> MeshTolerance {
    MeshTolerance::display(0.1)
}

/// Mesh one body.
pub fn mesh_body(body: &Body, t: &MeshTolerance) -> Result<(Vec<f32>, Vec<u32>), String> {
    let m = body.mesh(t).map_err(|e| e.to_string())?;
    let mut positions = Vec::with_capacity(m.positions.len() * 3);
    for p in &m.positions {
        positions.extend_from_slice(&[p.x as f32, p.y as f32, p.z as f32]);
    }
    let mut indices = Vec::with_capacity(m.triangles.len() * 3);
    for t in &m.triangles {
        indices.extend_from_slice(t);
    }
    Ok((positions, indices))
}

/// The exact volume of a body (SMLib mass properties).
pub fn volume(body: &Body) -> f64 {
    solidcraft_kernel::measure(body).map(|m| m.volume).unwrap_or(f64::NAN)
}

/// Timings of one compile + mesh, in milliseconds.
#[derive(Debug, Default, Clone, Copy, serde::Serialize)]
pub struct Timings {
    pub compile_ms: f64,
    pub mesh_ms: f64,
}

/// Compile and mesh every part: what a viewer needs.
pub fn compile_meshes(json: &str, t: &MeshTolerance) -> Result<(Vec<PartMesh>, CompileResult, Timings), String> {
    let t0 = Instant::now();
    let res = compile_json(json)?;
    let compile_ms = t0.elapsed().as_secs_f64() * 1e3;
    let t1 = Instant::now();
    let mut out = Vec::new();
    let mut errors = Vec::new();
    for p in &res.parts {
        match mesh_body(&p.body, t) {
            Ok((positions, indices)) => out.push(PartMesh { name: p.name.clone(), positions, indices, volume: f64::NAN }),
            Err(e) => errors.push(format!("mesh {}: {e}", p.name)),
        }
    }
    let mesh_ms = t1.elapsed().as_secs_f64() * 1e3;
    let mut res = res;
    res.errors.extend(errors);
    Ok((out, res, Timings { compile_ms, mesh_ms }))
}
