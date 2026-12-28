# gekkzero-graph

Part of [GekkZero](https://github.com/GekkGo/gekkzero), a positioning engine that checks GNSS against motion
sensors. This crate reads road tiles in the `.ggtile` v2 format and matches a moving vehicle to
their roads. It also computes S2 cell ids.

`GekkZeroEngine` in [`gekkzero`](https://crates.io/crates/gekkzero) already calls the matcher. Use this crate
directly to inspect tiles or to match roads without the engine. Tiles are written by
[`gekkzero-graphc`](https://crates.io/crates/gekkzero-graphc).

```toml
[dependencies]
gekkzero-graph = "0.3"
```

```rust
use gekkzero_graph::{TileHeaderV2, TileView, lat_lon_to_s2_hilbert};

/// The tile that holds a position, once the archive has been checked.
fn tile_at(archive: &[u8], lat_deg: f64, lon_deg: f64) -> Option<TileView<'_>> {
    let header = TileHeaderV2::decode(archive)?;
    // Both read the archive, so do this once after a download.
    if !header.validate_archive(archive) || header.verify_digest(archive) != Some(true) {
        return None;
    }
    let cell = lat_lon_to_s2_hilbert(lat_deg, lon_deg, 13)?;
    TileView::parse(header.lookup_tile_slice(archive, cell)?)
}

assert!(tile_at(b"not an archive", 25.2, 55.27).is_none());
```

## Platforms and limits

`no_std`, no heap, no `unsafe`, no features. CI builds it for `thumbv7em-none-eabihf` and
`wasm32-unknown-unknown`.

- Archives must be uncompressed. The header names LZ4 and Zstandard, but lookups refuse them.
- The digest has no key and is stored in the archive. It detects damage, and detects tampering only if you compare
  it with a digest from a source you trust.
- S2 cell ids are given for levels 0 to 30, and agree with Google's S2 except for points exactly on a cell edge.
- The version of the file format (2) is independent of the version of this crate.
- The crate contains no map data. Tiles made from OpenStreetMap or Overture data are under the ODbL.

## License

[Apache-2.0](https://github.com/GekkGo/gekkzero/blob/main/LICENSE-APACHE) or [MIT](https://github.com/GekkGo/gekkzero/blob/main/LICENSE-MIT), at your option.
