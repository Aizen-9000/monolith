# p01-motion

## Mutation testing

Run the mutation suite from this directory:

```sh
python tools/run_mutations.py
```

The script copies `src/`, `include/`, and `tests/` into a temporary directory,
applies each of the twenty-seven review mutations in turn, builds every test program
with `gcc -std=c99 -Wall -Wextra -Wpedantic -Wconversion -O2`, and runs the
full C and Python reference test suite. It prints a table of mutations versus
failing programs, exits nonzero if any mutation is not caught, and deletes the
temporary directory on exit. Set `CC` to use a different C compiler.
