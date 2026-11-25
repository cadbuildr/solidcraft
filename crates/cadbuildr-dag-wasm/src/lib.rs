//! `compile(dagJson, chord?)` -> `{ parts: [{ name, positions: Float32Array, indices: Uint32Array,
//! volume }], errors: string[], unsupported: string[] }`: the same shape as ironstream-wasm's
//! `compile`, so the Prototype's kernel adapters (and the bench) can swap one for the other.

use js_sys::{Array, Float32Array, Object, Reflect, Uint32Array};
use wasm_bindgen::prelude::*;

fn set(o: &Object, k: &str, v: &JsValue) {
    let _ = Reflect::set(o, &JsValue::from_str(k), v);
}

fn strings(v: &[String]) -> Array {
    v.iter().map(|s| JsValue::from_str(s)).collect()
}

#[wasm_bindgen]
pub fn compile(dag_json: &str, chord: Option<f64>) -> Result<JsValue, JsValue> {
    let tol = solidcraft_kernel_tolerance(chord.unwrap_or(0.1));
    let res = cadbuildr_dag::compile_json(dag_json).map_err(|e| JsValue::from_str(&e))?;
    let parts = Array::new();
    let mut errors = res.errors.clone();
    for p in &res.parts {
        match cadbuildr_dag::mesh_body(&p.body, &tol) {
            Ok((pos, idx)) => {
                let o = Object::new();
                set(&o, "name", &JsValue::from_str(&p.name));
                set(&o, "positions", &Float32Array::from(pos.as_slice()).into());
                set(&o, "indices", &Uint32Array::from(idx.as_slice()).into());
                set(&o, "volume", &JsValue::from_f64(cadbuildr_dag::volume(&p.body)));
                parts.push(&o);
            }
            Err(e) => errors.push(format!("mesh {}: {e}", p.name)),
        }
    }
    let out = Object::new();
    set(&out, "parts", &parts);
    set(&out, "errors", &strings(&errors));
    set(&out, "unsupported", &strings(&res.unsupported));
    Ok(out.into())
}

fn solidcraft_kernel_tolerance(chord: f64) -> cadbuildr_dag::MeshTolerance {
    cadbuildr_dag::MeshTolerance::display(chord)
}
