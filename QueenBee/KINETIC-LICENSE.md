# Kinetic library license

`TeamCode/src/main/java/com/kinetic` and `TeamCode/kinetic.gradle` are an unmodified copy of the Kinetic robot
library (the [Kinetic-Dashboard](https://github.com/XrxcGH/Kinetic-Dashboard) repository, branch `lib/qb-prerelease`,
at the commit named in `kinetic.pin`).

- **License:** Apache License, Version 2.0 (from Kinetic 1.9.9; earlier pins were MIT). The library ships its own
  `LICENSE` (the full Apache 2.0 text) and `NOTICE` inside `com/kinetic`, and each source file carries an
  `SPDX-License-Identifier: Apache-2.0` header. Both files are part of the pinned tree and are kept unchanged in the
  copy, as the license's redistribution terms (section 4) require.
- **Never edit the copy.** Re-pin it instead (`docs/design/KINETIC-PLAN.md` 3.2): `KineticManifestTest` and
  `tools/kinetic/pin.py --check` fail on any change, added file, or missing file under `com/kinetic`.
- Nothing is added inside `com/kinetic` (this note and `kinetic.pin` live outside it), so the copy's git tree hash
  equals the pin's `tree=`.
- When the pin moves, check that `com/kinetic/LICENSE` and `NOTICE` still name Apache 2.0, and update this note if
  the license changes.

## NOTICE (from `com/kinetic/NOTICE` at the pinned commit, summarized)

Kinetic, copyright 2026 Eric Dean, is licensed under the Apache License, Version 2.0; the full text is
`com/kinetic/LICENSE`. FIRST field CAD and FTC match audio bundled with the Kinetic app are FIRST's and are not
covered by that license; none of them is in this copy.
