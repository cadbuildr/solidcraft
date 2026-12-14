//! `cadbuildr_solidcore._native`: the Rust half of the `cadbuildr-solidcore` Python package.
//!
//! Every function takes plain data (a foundation DAG as JSON, or a design file's bytes) and
//! returns plain data, so the Python side stays a thin, castiron-shaped wrapper:
//!
//! - `compile_dag(dag_json, chord)`: build the design with Solid Core (via `cadbuildr-dag`) and
//!   mesh every part.
//! - `dag_to_step(dag_json, name)`: the exact B-rep of every part as one STEP file.
//! - `dag_to_sc(dag_json, name)`: a SolidCraft `.sc` design holding the parts as one STEP import
//!   feature (opens in SolidCraft; not parametric there).
//! - `read_sc(bytes, chord)`: evaluate a SolidCraft design (`.sc` container or JSON) and mesh its
//!   bodies.
//! - `sc_to_step(bytes, name)`: evaluate a SolidCraft design and write its bodies as STEP.

use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict, PyList};

use cadbuildr_dag::{MeshTolerance, compile_json, mesh_body, volume};
use solidcraft_doc::{Document, Model};
use solidcraft_kernel::{Body, ExportBody, StepHeader, step_export_bodies};

fn tol(chord: f64) -> MeshTolerance {
    MeshTolerance::display(chord)
}

fn err<E: std::fmt::Display>(e: E) -> PyErr {
    PyRuntimeError::new_err(e.to_string())
}

/// One part as a dict: name, vertices (bytes of little-endian f32 xyz), triangles (bytes of
/// u32 indices), exact volume.
fn part_dict<'py>(py: Python<'py>, name: &str, body: &Body, chord: f64) -> PyResult<Bound<'py, PyDict>> {
    let (positions, indices) = mesh_body(body, &tol(chord)).map_err(|e| err(format!("mesh {name}: {e}")))?;
    let d = PyDict::new(py);
    d.set_item("name", name)?;
    let pos: Vec<u8> = positions.iter().flat_map(|v| v.to_le_bytes()).collect();
    let idx: Vec<u8> = indices.iter().flat_map(|v| v.to_le_bytes()).collect();
    d.set_item("vertices", PyBytes::new(py, &pos))?;
    d.set_item("triangles", PyBytes::new(py, &idx))?;
    d.set_item("volume", volume(body))?;
    Ok(d)
}

/// Named bodies from a DAG, failing when nothing solid came out.
fn dag_bodies(dag_json: &str) -> PyResult<(Vec<(String, Body)>, Vec<String>, Vec<String>)> {
    let res = compile_json(dag_json).map_err(PyValueError::new_err)?;
    let parts = res.parts.into_iter().map(|p| (p.name, p.body)).collect();
    Ok((parts, res.errors, res.unsupported))
}

fn step_of(bodies: &[(String, Body)], name: &str) -> PyResult<String> {
    let bs: Vec<ExportBody> = bodies.iter().map(|(n, b)| ExportBody { name: n.clone(), body: b, color: b.color() }).collect();
    step_export_bodies(&bs, &StepHeader { file_name: format!("{name}.step"), ..Default::default() }).map_err(err)
}

/// Evaluate a SolidCraft design: its bodies, plus the features that failed.
fn evaluate_design(bytes: &[u8]) -> PyResult<(Vec<(String, Body)>, Vec<String>)> {
    let doc = solidcraft_io::read_design(bytes).map_err(|e| PyValueError::new_err(e.to_string()))?;
    let mut model = Model::new();
    model.evaluate(&doc);
    let errors = model.results.iter().filter_map(|r| r.error.as_ref().map(|e| format!("{}: {e}", r.name))).collect();
    let bodies = model.state().bodies.iter().map(|b| (b.name.clone(), b.body.clone())).collect();
    Ok((bodies, errors))
}

#[pyfunction]
#[pyo3(signature = (dag_json, chord = 0.1))]
fn compile_dag<'py>(py: Python<'py>, dag_json: &str, chord: f64) -> PyResult<Bound<'py, PyDict>> {
    let (parts, mut errors, unsupported) = dag_bodies(dag_json)?;
    let list = PyList::empty(py);
    for (name, body) in &parts {
        match part_dict(py, name, body, chord) {
            Ok(d) => list.append(d)?,
            Err(e) => errors.push(e.to_string()),
        }
    }
    let out = PyDict::new(py);
    out.set_item("parts", list)?;
    out.set_item("errors", errors)?;
    out.set_item("unsupported", unsupported)?;
    Ok(out)
}

#[pyfunction]
#[pyo3(signature = (dag_json, name = "part"))]
fn dag_to_step( dag_json: &str, name: &str) -> PyResult<String> {
    let (parts, _, _) = dag_bodies(dag_json)?;
    if parts.is_empty() {
        return Err(PyValueError::new_err("design produced no solid geometry"));
    }
    step_of(&parts, name)
}

#[pyfunction]
#[pyo3(signature = (dag_json, name = "part"))]
fn dag_to_sc<'py>(py: Python<'py>, dag_json: &str, name: &str) -> PyResult<Bound<'py, PyBytes>> {
    let bytes = (|| -> PyResult<Vec<u8>> {
        let (parts, _, _) = dag_bodies(dag_json)?;
        if parts.is_empty() {
            return Err(PyValueError::new_err("design produced no solid geometry"));
        }
        let step = step_of(&parts, name)?;
        let feature = solidcraft_io::step_import_feature(step.as_bytes(), &format!("{name}.step")).map_err(err)?;
        let mut doc = Document::new(name);
        doc.add_feature(feature.kind, Some(name)).map_err(err)?;
        solidcraft_io::write_design_container(&doc).map_err(err)
    })()?;
    Ok(PyBytes::new(py, &bytes))
}

#[pyfunction]
#[pyo3(signature = (data, chord = 0.1))]
fn read_sc<'py>(py: Python<'py>, data: &[u8], chord: f64) -> PyResult<Bound<'py, PyDict>> {
    let (bodies, mut errors) = evaluate_design(data)?;
    let list = PyList::empty(py);
    for (name, body) in &bodies {
        match part_dict(py, name, body, chord) {
            Ok(d) => list.append(d)?,
            Err(e) => errors.push(e.to_string()),
        }
    }
    let out = PyDict::new(py);
    out.set_item("parts", list)?;
    out.set_item("errors", errors)?;
    Ok(out)
}

#[pyfunction]
#[pyo3(signature = (data, name = "design"))]
fn sc_to_step( data: &[u8], name: &str) -> PyResult<String> {
    let (bodies, _) = evaluate_design(data)?;
    if bodies.is_empty() {
        return Err(PyValueError::new_err("design has no bodies"));
    }
    step_of(&bodies, name)
}

#[pymodule]
fn _native(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(compile_dag, m)?)?;
    m.add_function(wrap_pyfunction!(dag_to_step, m)?)?;
    m.add_function(wrap_pyfunction!(dag_to_sc, m)?)?;
    m.add_function(wrap_pyfunction!(read_sc, m)?)?;
    m.add_function(wrap_pyfunction!(sc_to_step, m)?)?;
    Ok(())
}
