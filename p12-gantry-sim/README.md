# p12-gantry-sim

Software rehearsal of the two-axis gantry. Everything here is simulated; all
defaults are ASSUMED values from `SPEC.md`, not measurements. `SPEC.md` is the
specification, `host/BUILD.md` gives the host build commands, and
`tests/host/test_host.py` runs the host acceptance tests.

## Simulator tests (Stage 2)

Run from the `p12-gantry-sim/` project root. Only Python 3 with NumPy is
needed; pytest is not required.

```sh
python tests/sim/test_sim.py
```

The test list ends with `SUMMARY <passed>/<total> passed` and the exit code is
nonzero if any test fails.

## Mutation runner

`tools/mutate.py` runs the deliberate mutation plan of `SPEC.md` Section 6,
C12, for the code that exists so far (the eleven mutations that apply to
`sim/` and `tests/sim/`). Run it from anywhere:

```sh
python tools/mutate.py
```

The script:

1. copies this project to a temporary directory (the original tree is not
   changed);
2. checks that the unmodified copy passes `tests/sim/test_sim.py`;
3. applies each deliberate bug in a fresh copy, one at a time, and runs the
   tests;
4. prints a table with the mutation name, the failing tests, and the first
   failing assertion;
5. deletes the temporary directory and exits 0 only if every mutation is
   killed. It exits 1 if any mutation survives or a mutation entry no longer
   matches the code (setup error), and 2 if the unmodified copy fails.

The mutation list is the `_load_mutations()` function in `tools/mutate.py`.
When later stages add code, add the remaining C12 rows there with exact text
that matches once in the target file.
