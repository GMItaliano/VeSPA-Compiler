# VeSPA software tools

This repository contains an academic C-to-VeSPA toolchain and supporting experiments for the companion [VeSPA hardware project](../VeSPA). The main flow is C source → RocketC assembly → VASM hexadecimal memory data. A separate utility converts hex output to a Vivado COE image. The components are development snapshots, so check generated code and memory layout before using them on hardware.

## Contents

| Directory | Purpose |
| --- | --- |
| `Compiler/` | RocketC lexer, parser, semantic analysis, constant folding and assembly generation. |
| `Assembler/` | VASM lexer/parser, symbol handling and machine-code generation; `CoeConversion/` contains conversion and comparison utilities. |
| `Simulator/` | Interactive instruction simulator, built with CMake. |
| `Instruction Scheduler/` | Experimental assembly scheduling code and example files. |

## Prerequisites

RocketC and VASM use `make`, GCC, Flex and Bison. Their Makefiles generate scanner and parser files in `Output/`; the simulator requires CMake 3.29 or newer and a compiler with the C23 support requested by its CMake configuration. The checked-in `Output/` directories contain generated files, binaries and examples from the original environment; rebuild executables locally instead of relying on those binaries.

A build attempt on macOS with Apple Clang failed: the compiler includes the GCC-specific `stdint-gcc.h`, the assembler calls `yyparse` without a visible declaration, and the COE converter omits the standard library declarations for allocation functions. A compatible GCC environment or source changes may be needed. The commands below describe the intended workflow, not a confirmed portable build.

## Build and compile C

From the repository root:

```sh
cd Compiler
make all
./Output/RocketC TestCodeGen.c --parse
```

Run RocketC from `Compiler/`: `--parse` runs parsing, semantic analysis, constant folding and code generation, writing `Output/Rocket.asm` and printing diagnostic information. Use `--lex` to run the lexer only. The language is a project-specific subset of C; consult `Parser/Parser.y`, the semantic analyzer and the `Test*.c` examples for supported constructs. `make run` cleans and rebuilds before compiling `TestCodeGen.c`; `make clean` removes the entire `Output/` directory, including any files you have saved there.

## Assemble and generate a COE file

After building both tools, from the repository root:

```sh
cd Assembler
make all
./Output/VASM ../Compiler/Output/Rocket.asm -o Output/out.hex
cc CoeConversion/hextoCoe.c -o /tmp/vespa-hextocoe
/tmp/vespa-hextocoe Output/out.hex
```

VASM defaults to `Output/out.hex` if `-o` is omitted. `-s` prints the symbol table and `-i` prints the intermediate statements. The converter writes `Output/code.coe` relative to the current directory, so run it from `Assembler/`. Verify that the COE image and instruction-memory configuration match the target Vivado project. The assembler also accepts `-p` for parsing only, but the current implementation closes an unopened output file in that mode, so it may fail.

The assembler's `make run` target references `test.asm` in the current directory and passes an unsupported `--parse` option; use the explicit commands above instead. `make clean` deletes all of `Assembler/Output/`, including its checked-in example files.

## Simulator

```sh
cmake -S Simulator -B /tmp/vespa-simulator-build
cmake --build /tmp/vespa-simulator-build
/tmp/vespa-simulator-build/RocketSim Simulator/testCode.txt
```

The simulator reads the supplied program and presents an interactive menu with free run, stepping, breakpoints, register inspection and memory inspection. Always provide an input path: the current entry point does not validate its arguments. The simulator has not been validated against the hardware in this documentation update.

## Scheduler and tests

`Instruction Scheduler/InstructionSched.c` contains an experimental scheduler and a local `main`; inspect its hard-coded paths before running it. The compiler's `Test*.c`, assembler examples and simulator `testCode*.txt` are useful starting points, but there is no documented automated end-to-end test suite. Generated outputs should be reviewed rather than treated as reference results.

No license file is present in this checkout; check with the authors before reuse.
