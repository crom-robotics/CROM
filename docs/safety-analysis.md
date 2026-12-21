# Safety analysis

<!-- Written by crom/crates/crom/tests/safety_trace.rs from safety/*.yaml and the tests:
     do not edit. CROM_SAFETY_WRITE=1 cargo test -p crom --test safety_trace writes it again. -->

The evidence that CROM gives for the certification of a system that uses it (D-137): the
hazards of the middleware, the unsafe control actions that lead to them (STPA), the failure
modes of its safety core (FMEA), the requirements that control them, with the code that
implements each one and the tests that verify it, and the assumptions of use that the
integrator must make true. Its reference is IEC 61508-3, with SIL 2 as the target of the
evidence; CROM is designed to be certifiable and does not claim a certificate.

Every row is checked in each test run: what can go wrong is controlled by a requirement
or an assumption of use, every requirement is verified by a test or an analysis, and
the code and tests cited exist.

## Hazards

None yet.

## Unsafe control actions

None yet.

## Failure modes

None yet.

## Requirements

None yet.

## Assumptions of use

None yet.
