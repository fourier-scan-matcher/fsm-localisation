# The borrowed ray casting

This page describes where the ray casting of the amelioration mode comes from, what was removed from it and what was corrected in it.

## Provenance

The three casters under `fsm_localisation/include/fsm_localisation/range_libc/` are `range_libc` by Corey H. Walsh, **Apache 2.0**. They are governed by the licence file beside them rather than by the MIT terms of this package. They were taken from the vendored copy in [cbgl](https://github.com/cbgl/cbgl) rather than from `range_libc` directly. `distance_transform.h` is a separate work by Giorgio Marcias, carried along by `range_libc`, and is unmodified.

## What was removed

None of the parts below is used here, and all were removed on the way in:

* the graphics card ray marching path
* the own benchmark harness of `range_libc`
* a fourth caster built on a giant precomputed lookup table
* the trace map debugging feature
* the file based grid constructors that needed a PNG decoder, and the decoder itself

## What was corrected

Four defects in the additions of cbgl were corrected. Each was characterised by a test that failed for a stated reason before the correction was made. The full record is in the [README of the casters](../fsm_localisation/include/fsm_localisation/range_libc/README.md). It includes the one place where the code deliberately follows cbgl rather than the published `range_libc`, and the measurement that decided it.

## Faithfulness

That the casting came across faithfully is measured, not asserted. Given the same grid and the same rays, the copy in this package and the own copy of cbgl answer identically on every one of 705024 casts across six grids, three casters and two ray counts.
