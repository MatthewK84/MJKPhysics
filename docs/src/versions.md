# Versions

- **Issue:** [#85](https://github.com/MatthewK84/MJKPhysics/issues/85)
- **Code:** `xtask/src/release.rs`, `.github/workflows/release.yml`

The project has one version, such as 0.1.0, for the crates, the program `mjk`, the viewer and the Python package. The
[changelog](https://github.com/MatthewK84/MJKPhysics/blob/main/CHANGELOG.md) says what is in each.

## What a version number promises

Versions follow [Semantic Versioning](https://semver.org). While the first number is 0, the second one stands in for it:

| From 0.1.0 to | May contain | Does not contain |
|---|---|---|
| 0.1.1 | Corrections | A change that breaks a file, a command or a program built on the crates |
| 0.2.0 | Anything, with each break named in the changelog | |

From 1.0.0 on, only a new first number may break something.

What this covers:

| Part | A break is |
|---|---|
| **The crates' public items** | A program that compiled no longer does, or a function means something else |
| **The commands of `mjk`** | A command or option that is gone or means something else, or another exit status. The words it prints may change |
| **Airframe, scenario and route files** | A file that loaded no longer does, or flies another aircraft or mission |
| **The Python package** | As for the crates |

What it does not cover:

- **The numbers of a flight.** A corrected model flies otherwise. Any change to a result is in the changelog, but it may come in any
  version. To repeat a flight to the last bit, use the version that recorded it.
- **Run logs.** A log replays with the version that wrote it. Another version refuses it if the flight would end differently.
- **The viewer's pages and the crates `mjk-wasm`, `mjk-mcap`, `mjk-alloc-counter` and `xtask`,** which only this project uses.

## Files have versions of their own

`schema_version` in a file says which version of the format it is written in. It moves only when the format does, not with each
release.

- **A new optional field** does not change it, or raises it for files that use the field. Older files load as before.
- **A break** raises it, and the [notes on moving a file](configuration.md#versions-and-migration) say what to change. The release
  that brings it reads the version before it too, unless the changelog says why it cannot.
- **A file newer than the program** is refused, with a request to update.

Release 0.1.0 reads airframes of versions 1 and 2, and scenarios and routes of version 1.

## Making a release

1. In a pull request, set the version in `Cargo.toml`, `viewer/package.json`, its lock file and `CITATION.cff`, and write its part of
   `CHANGELOG.md`. `cargo xtask release check` names what does not agree, and CI runs it.
2. After the merge, start the workflow **Release** on `main`: on GitHub under **Actions**, or with
   ```bash
   gh workflow run release.yml
   ```
3. It runs [every validation study](validation/full-report.md) again and stops if one fails or a table differs from the book's. It
   builds `mjk` for Linux, macOS and Windows, flies a scenario with each, and makes a **draft** release with them.
4. Read the draft under **Releases**, and press **Publish**. Only that makes the tag, on the commit that was checked and built.

The tag's name comes from the crates' version, so the two cannot differ. If the tag is already there, the workflow stops: a version
is released once.

What is attached for each system is one archive with the program, the airframes, the scenarios, the terrain and the licenses of
everything inside, and a file with the archives' SHA-256 sums.
