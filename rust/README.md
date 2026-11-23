# Rust bindings (Metallic)

This fork of [Box3D](https://github.com/erincatto/box3d) adds `box3d-sys`, the Rust crate Metallic's
`metallic_physics` uses. Box3D's own sources are left as upstream has them; upstream changes are merged in on purpose,
not automatically (Metallic's ADR 0005).

- `box3d-sys/build.rs` compiles `../src/*.c` with the `cc` crate, as Box3D's CMake does: C17 with extensions,
  and `wide8.c` (the 8-wide AVX2 solver, picked at run time) with `/arch:AVX2` on MSVC.
- `box3d-sys/shim/metallic_box3d.{h,c}` is a flat C interface over the calls Metallic makes. It fills Box3D's
  definitions from their defaults in C, so the Rust side never mirrors Box3D's structs, and an upstream change to one
  cannot break the bindings' layout.

Metallic depends on it by tag:

```toml
box3d-sys = { git = "https://github.com/Metallic-Club/box3d", tag = "metallic-v0.2.0" }
```

Test with `cargo test --manifest-path rust/box3d-sys/Cargo.toml`.
