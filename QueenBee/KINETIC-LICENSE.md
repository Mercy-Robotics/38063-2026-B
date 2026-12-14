# Kinetic library license

`TeamCode/src/main/java/com/kinetic` and `TeamCode/kinetic.gradle` are an unmodified copy of the Kinetic robot
library (the Kinetic-Dashboard repository, branch `lib/qb-prerelease`, at the commit named in `kinetic.pin`).

- **License:** MIT. The full license text and its copyright notice are the `LICENSE` file at the root of the
  Kinetic-Dashboard repository at the pinned commit (`git show <commit>:LICENSE`, with `<commit>` from `kinetic.pin`).
- **Never edit the copy.** Re-pin it instead (`docs/design/KINETIC-PLAN.md` 3.2): `KineticManifestTest` and
  `tools/kinetic/pin.py --check` fail on any change, added file, or missing file under `com/kinetic`.
- Nothing is added inside `com/kinetic` (this note and `kinetic.pin` live outside it), so the copy's git tree hash
  equals the pin's `tree=`.

Open (M0-NOTES.md N11): the MIT license asks that its copyright notice travel with copies of the software. Whether
the notice is copied into this file is the user's decision; until then it is referenced, not copied.
