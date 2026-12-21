# `embedded-c-galec-binary64`

## Use case

Use this target where the GALEC-derived embedded C of `embedded-c-galec` should
compute in double precision: a host or a target with a binary64 FPU, for
example the C inside an FMI Co-Simulation wrapper on x86_64. Microcontrollers
with a single-precision FPU keep `embedded-c-galec`.

## Contract

- Everything `embedded-c-galec` states (`../embedded-c-galec/README.md`), with
  one difference: GALEC Real values use C99 `double` storage and arithmetic.
  The manifest sets `algorithm_block_real = "binary64"`, so the checked GALEC
  block is refined into a Solve algorithm block under a binary64 Real profile
  (Integer stays the declared signed 32-bit domain), and the shared templates
  print `double`, unsuffixed literals and the unsuffixed `<math.h>` functions
  (`sqrt`, `sin`, …) and `HUGE_VAL` from that profile.
- Every file extends the shared `embedded-c-galec` template of the same role,
  so there is one copy of the C body for both formats.
- The kernel library is the binary64 one: `double` runs and accumulators, and
  a `RUMOCA_GALEC_KERNELS_VERSION` that digests the Real format with the
  templates, so it differs from the binary32 library's.
- Built with `-ffp-contract=off`, the model unit computes the bits the Solve
  evaluator computes for the same refined block on the same platform (both
  call that platform's libm for `sin`, `exp`, …).

## Unsupported

As `embedded-c-galec`: not an eFMI Production Code container, and
continuous-time dynamics, external calls, random operations and runtime event
iteration fail closed. `galec-production` stays binary32 (its manifest
declares `efmiFloat32`).

## Verification

- `galec_binary64` (suite `suite_galec_fmu`) renders a discrete PI controller
  with `sqrt`, `sin` and `exp` terms, an Integer and a Boolean through
  `render_target_files`, checks that no binary32 spelling remains, passes the
  compile preflight below, and compares 50 ticks bit for bit with the Solve
  evaluator under the target's profile.
- The template-target sweep in `suite_template_runtime` renders it like every
  built-in target.

## Example

```sh
rumoca compile Controller.mo --model Controller --target embedded-c-galec-binary64 --output generated
cc -O2 -std=c99 -pedantic -Wall -Wextra -Wconversion -Wsign-conversion \
  -Wshadow -Wundef -Wcast-qual -Wstrict-prototypes -Wmissing-prototypes \
  -Werror -c generated/Controller.c
```
