# Silisizer
Operator resize for meeting timing.

Run the timing optimizer from Tcl after loading and linking the design:

```tcl
sta::silisize workdir
```

Pass `-all` to upsize every eligible offender found during each timing pass
instead of using adaptive batch sizing:

```tcl
sta::silisize -all workdir
```

Pass `-wns` to stop after three consecutive timing passes without WNS
improvement, even if other violating paths could still improve:

```tcl
sta::silisize -wns workdir
```

Pass `-least` to upsize the *least* delay-contributing offenders first. By
default each pass upsizes the cells with the largest cumulative arc-delay
contribution across the violating paths; `-least` reverses that ranking:

```tcl
sta::silisize -least workdir
```

`-least` only changes which offenders are picked out of each pass's adaptive
batch, so it has no effect when combined with `-all` (which upsizes every
eligible offender anyway). Under either ranking, offenders with equal
contributions are taken in instance path name order, so the cells picked for a
given netlist do not depend on memory layout.

The policies can be combined:

```tcl
sta::silisize -all -wns workdir
sta::silisize -least -wns workdir
```

`silisize` always creates `workdir/data/resized_cells.tsv` (header only when no
cells are resized) so a downstream flow can back-annotate SPEED==2 runs. Failure to
create that file is a hard error.

Insert buffers on the wires of data nets that still fail setup, usually after
`silisize`:

```tcl
sta::insert_buffers workdir buffer_cell
```

It needs clocks and a SPEF read without `-keep_capacitive_coupling`. `buffer_cell` is a
buffer from a loaded Liberty file. The plan takes its delay, and the delay of every driving
cell, as one number for each edge, as in scalar tables, and wire delays as Elmore delays;
drivers whose delay depends on their load are planned pessimistically. These nets are left
alone:

- clock nets, nets a top-level port drives, and nets with several drivers or ports;
- nets whose RC is not a tree that reaches every pin, or that includes pin caps;
- nets with a wire that `set_disable_timing` disables;
- nets with a hierarchical pin or net that a `-through` exception names;
- nets with any pin that a case analysis or `set_logic_zero`, `one` or `dc` sets.

Placed cells do not move, and each buffer goes halfway along a wire segment. Each
failing net first gets the fewest buffers that make it meet setup or, if none do, the
fewest whose slack is at most 1% of its cell delay and its delay to the critical load
below the most slack any buffers give, even if a path that met setup ends up late.
Buffers that help little are then left out: a net may end 1% slower than that, counting
its cell and its longest wire delay, unless its slack is within 10% of the worst.
The buffers stay in the loaded design, and `workdir/data/inserted_buffers.tsv` lists them,
one row each:

| Column | Meaning |
|---|---|
| `Module`, `Instance` | the module the buffer is in and its name there |
| `Cell` | `buffer_cell` |
| `Net` | path name of the net it splits |
| `Resistor` | the number of the `*RES` segment it sits halfway along |

The file has only a header when no buffer helps. Failure to write it is a hard error.

# Local Building

## macOS

```bash
git submodule update --init --recursive
brew bundle sh
export CMAKE_INCLUDE_PATH="$(brew --prefix dwarfutils)/include/libdwarf-2:$(brew --prefix libelf)/include/libelf"
mkdir build
cd build
cmake ..
```
