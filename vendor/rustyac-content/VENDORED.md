# rustyac-content (vendored)

From rustyAC (https://github.com/thesupersupersigma/rustyAC), commit acf765263a9e73cd67397eebfb69bc0c46eba050,
`crates/rustyac-content/`, copyright (c) 2026 thesupersupersigma, under
MIT OR Apache-2.0 (LICENSE-MIT, LICENSE-APACHE here). Changes: in
Cargo.toml the workspace-inherited fields are written out, the crate's
examples/ are left out, and `Kn5::from_bytes` with `vfs::File::Shared` (marked
"evoview:") reads a kn5 held in memory, and `Acd::open` also tries the folder's
name in lower case.

evoview reads Assetto Corsa (2014) cars and tracks with it: kn5 models,
data.acd, a track's models.ini.
