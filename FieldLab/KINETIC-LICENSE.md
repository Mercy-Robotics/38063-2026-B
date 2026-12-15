# Kinetic library license

`TeamCode/src/main/java/com/kinetic` and `TeamCode/kinetic.gradle` are an unmodified copy of the Kinetic robot
library (the [Kinetic-Dashboard](https://github.com/XrxcGH/Kinetic-Dashboard) repository, branch `lib/qb-prerelease`,
at the commit named in `kinetic.pin`).

- **License:** MIT. The copyright and permission notice below is copied word for word from the `LICENSE` file of the
  Kinetic-Dashboard repository at the pinned commit. That file is the same as the `LICENSE` on the repository's public
  `main` branch (same git blob, `5d02dd2`). The pinned commit is public on branch `lib/qb-prerelease`, so the
  `LICENSE` there can be checked directly.
- **Never edit the copy.** Re-pin it instead (`docs/design/KINETIC-PLAN.md` 3.2): `KineticManifestTest` and
  `tools/kinetic/pin.py --check` fail on any change, added file, or missing file under `com/kinetic`.
- Nothing is added inside `com/kinetic` (this note and `kinetic.pin` live outside it), so the copy's git tree hash
  equals the pin's `tree=`.
- When the pin moves, check that the notice below still matches the `LICENSE` at the new commit.

## License text (from Kinetic-Dashboard `LICENSE`)

```text
MIT License

Copyright (c) 2026 Eric Dean

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```
