# cadbuildr-solidcore

A Python library that compiles CADbuildr foundation designs with Solid Core, the
exact B-rep kernel of SolidCraft. It has the same API as `castiron`, which compiles
with IronStream, so a script can switch kernels by changing one import. It also reads
and writes SolidCraft's native `.sc` design files.

```python
from cadbuildr_solidcore import compile, compile_meshes, write_sc, read_sc, sc_to_step

manifest = compile(my_part, format="step")   # "stl", "json", "step" or "sc"
meshes = compile_meshes(my_part)             # [{name, vertices, triangles, volume}]

write_sc(my_part, "bracket.sc")              # opens in SolidCraft
parts = read_sc("bracket.sc")                # evaluates any .sc and returns its bodies as meshes
sc_to_step("bracket.sc", "bracket.step")
```

`write_sc` stores the design as an imported STEP feature, so SolidCraft opens the
exact geometry but not an editable feature history. A feature-level export
(foundation sketches and operations as SolidCraft features) is not written yet.

## Build

```bash
maturin build --profile profiling -i python3   # abi3 wheel, Python >= 3.10
```

The full build needs about 8 GB of RAM with `CARGO_BUILD_JOBS=1`; with more parallel
jobs it runs out of memory.

## Status (2026-12-13)

- `compile_meshes` on 114 foundation/stdlib DAGs: 112 give exactly the volume of the
  `cadbuildr-dag` CLI. The other two are abstract base classes with no geometry.
- `write_sc` then `read_sc`: the volume comes back unchanged (relative difference
  ≤ 2e-16) on 4 parts, the gear pair included.
- All 9 of SolidCraft's own `.sc` test files evaluate with no errors and export to STEP.
