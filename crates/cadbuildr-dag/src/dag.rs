//! The foundation DAG wire format and its dependency order.
//!
//! Node type ids are per DAG (`serializableNodes`), so handlers dispatch on the type name.

use std::collections::{BTreeMap, HashMap, HashSet};

use serde::Deserialize;
use serde_json::Value;

#[derive(Debug, Clone, Deserialize)]
struct RawNode {
    #[serde(rename = "type")]
    type_id: u32,
    #[serde(default)]
    deps: Value,
    #[serde(default)]
    params: Value,
}

#[derive(Debug, Clone, Deserialize)]
struct RawDag {
    #[serde(rename = "DAG")]
    dag: BTreeMap<String, RawNode>,
    #[serde(rename = "rootNodeId", alias = "root_id")]
    root: String,
    #[serde(rename = "serializableNodes")]
    types: BTreeMap<String, u32>,
}

/// One node: its type name, literal params and dependency edges.
#[derive(Debug, Clone)]
pub struct Node {
    pub id: String,
    pub kind: String,
    pub deps: Value,
    pub params: Value,
}

impl Node {
    /// The single dependency under `key` (the first, for a list).
    pub fn dep(&self, key: &str) -> Option<&str> {
        match self.deps.get(key)? {
            Value::String(s) => Some(s),
            Value::Array(a) => a.first()?.as_str(),
            _ => None,
        }
    }

    /// Every dependency under `key`.
    pub fn dep_list(&self, key: &str) -> Vec<&str> {
        match self.deps.get(key) {
            Some(Value::String(s)) => vec![s.as_str()],
            Some(Value::Array(a)) => a.iter().filter_map(Value::as_str).collect(),
            _ => vec![],
        }
    }

    fn all_deps(&self) -> Vec<&str> {
        let mut out = vec![];
        if let Some(m) = self.deps.as_object() {
            for v in m.values() {
                match v {
                    Value::String(s) => out.push(s.as_str()),
                    Value::Array(a) => out.extend(a.iter().filter_map(Value::as_str)),
                    _ => {}
                }
            }
        }
        out
    }
}

/// A parsed DAG.
pub struct Dag {
    pub root: String,
    pub nodes: HashMap<String, Node>,
}

impl Dag {
    pub fn from_json(s: &str) -> Result<Dag, String> {
        let raw: RawDag = serde_json::from_str(s).map_err(|e| format!("DAG parse error: {e}"))?;
        let names: HashMap<u32, String> = raw.types.into_iter().map(|(k, v)| (v, k)).collect();
        let nodes = raw
            .dag
            .into_iter()
            .map(|(id, n)| {
                let kind = names.get(&n.type_id).cloned().unwrap_or_else(|| format!("<type {}>", n.type_id));
                (id.clone(), Node { id, kind, deps: n.deps, params: n.params })
            })
            .collect();
        Ok(Dag { root: raw.root, nodes })
    }

    /// The nodes reachable from the root, every dependency before its dependents.
    pub fn order(&self) -> Vec<&Node> {
        let mut seen: HashSet<&str> = HashSet::new();
        let mut out = vec![];
        let mut stack: Vec<(&str, bool)> = vec![(self.root.as_str(), false)];
        while let Some((id, done)) = stack.pop() {
            let Some(node) = self.nodes.get(id) else { continue };
            if done {
                out.push(node);
                continue;
            }
            if !seen.insert(id) {
                continue;
            }
            stack.push((id, true));
            for d in node.all_deps().into_iter().rev() {
                if !seen.contains(d) {
                    stack.push((d, false));
                }
            }
        }
        out
    }
}
