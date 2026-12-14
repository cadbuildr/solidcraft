"""cadbuildr-solidcore: compile CADbuildr foundation designs with Solid Core.

The same shape as castiron (which compiles with IronStream), so the two kernels are
interchangeable in a script::

    from cadbuildr_solidcore import compile, compile_meshes
    manifest = compile(my_part, format="step")   # stl, step, json or sc
    print(manifest.files)

It also reads and writes SolidCraft's native design files::

    from cadbuildr_solidcore import read_sc, write_sc
    write_sc(my_part, "bracket.sc")              # opens in SolidCraft
    parts = read_sc("bracket.sc")                # evaluated bodies as meshes

Solid Core is the exact B-rep kernel of SolidCraft (https://github.com/tangency-labs/solidcraft),
built here from the cadbuildr/solidcraft fork.
"""

from .compiler import (
    BuildManifest,
    NothingToBuildError,
    compile,
    compile_meshes,
    read_sc,
    read_sc_report,
    sc_to_step,
    write_sc,
)

__all__ = [
    "compile", "compile_meshes", "read_sc", "read_sc_report", "write_sc", "sc_to_step",
    "BuildManifest", "NothingToBuildError",
]
__version__ = "0.1.0"
