# Security policy

## Supported versions

Security fixes go to the latest released version of `apex-sensor-models`.

## Reporting a vulnerability

Please do not open a public issue. Report privately through GitHub:
<https://github.com/amin-abouee/apex-sensor-models/security/advisories/new>
or by email to amin.abouee@gmail.com.

Include the affected version, a minimal reproduction and the impact you see. You will get an
acknowledgement within a week and a status update after triage. Fixes are released as patch versions
and credited in the changelog unless you ask otherwise.

## Scope

The crate is numerical code with no I/O. In scope: panics or non-finite output on valid input,
out-of-bounds indexing, and unbounded allocation from untrusted sizes (for example the voxel maps and the
`json` calibration parser, which reads externally supplied files). The crate forbids `unsafe` code, and
`cargo audit` and `cargo deny` run in CI on every dependency change.
