# Licensing

This page gives the licence of the sources of `fsm_localisation` and the obligations that a redistributed binary carries. [Licensing](../README.md#licensing) in the README gives the summary.

## The sources

This package is MIT. See [LICENSE](../LICENSE).

The vendored ray casting under `fsm_localisation/include/fsm_localisation/range_libc/` is Apache 2.0. It is governed by the [licence file beside it](../fsm_localisation/include/fsm_localisation/range_libc/LICENSE) rather than by the MIT terms of this package. [The borrowed ray casting](ray-casting.md) gives its provenance.

## A redistributed binary

Two libraries that this package links are not MIT.

| Library | Terms |
| --- | --- |
| CGAL, in the components this package uses | GPL v3 |
| FFTW | GPL v2 or later |

A binary built from these sources therefore carries GPL v3 terms if you redistribute it.
