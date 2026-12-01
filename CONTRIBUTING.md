# Contributing

## Setup

```sh
rustup show                 # installs the toolchain from rust-toolchain.toml
cargo install just          # task runner
cargo install cargo-hack    # optional, for `just check-features`
```

## Checks

`just ci` runs what CI runs, in the same order:

| Recipe | Checks |
|---|---|
| `just fmt-check` | `rustfmt` |
| `just clippy` | clippy on the library and all examples, warnings are errors |
| `just build` | every example for `aarch64-unknown-none` |
| `just test` | host unit tests and doctests |
| `just doc` | rustdoc, warnings (missing docs, broken links) are errors |

CI also runs `just check-features` (each feature alone), `just msrv`
(the `rust-version` in `Cargo.toml`), a nightly docs.rs build and
`cargo deny check`.

## Tests

The hardware-independent logic (descriptor parsing, divider maths,
ring/queue bookkeeping, …) has unit tests in `#[cfg(test)] mod tests`
blocks next to the code. They run on the host:
`cargo test --lib --target <host> --no-default-features --features …`,
which `just test` spells out. Doctests compile on the host too; mark
examples that touch hardware `no_run`.

Hardware behaviour is tested with the examples on a board, see
[docs/hardware-testing.md](docs/hardware-testing.md). Test programs print
`PASS|FAIL|INFO <name>: <detail>` and end with `SUMMARY` or `DONE`, so
`just hwtest <example>` can judge them.

## Code

- Every public item has docs (`missing_docs`); register-level facts cite
  their source (datasheet, Linux driver, …), see
  [docs/sources.md](docs/sources.md).
- Large drivers are directory modules (`src/<module>/mod.rs` plus
  submodules); keep public paths flat (`crate::<module>::Item`) via
  `pub use`.
- Examples live in `examples/<group>/` and each needs an `[[example]]`
  entry in `Cargo.toml` (`autoexamples = false`) and a row in
  [docs/examples.md](docs/examples.md).
- Standalone assembly (boot code, vectors, handlers) goes into a `.s`
  file next to its module and is pulled in with
  `global_asm!(include_str!("x.s"), options(raw))`. Short `asm!`
  statements inside Rust functions stay inline.
- New features go into `Cargo.toml`, [docs/features.md](docs/features.md),
  the `features` list in the `justfile` and CI, and `package.metadata.docs.rs`.
- Record user-visible changes in [CHANGELOG.md](CHANGELOG.md), under the
  unreleased version at the top (add an `[Unreleased]` section above the
  latest release when there is none).

## Commits

[Conventional Commits](https://www.conventionalcommits.org/): `feat(i2c):
…`, `fix(dma): …`, `docs: …`, `ci: …`.
