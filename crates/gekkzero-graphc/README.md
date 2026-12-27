# gekkzero-graphc

Part of [GekkZero](https://github.com/GekkGo/gekkzero), a positioning engine that checks GNSS against motion
sensors. This crate writes `.ggtile` v2 road tiles, which the engine's road matcher reads through
[`gekkzero-graph`](https://crates.io/crates/gekkzero-graph).

It turns nodes and roads that you supply into one tile. **It does not import OpenStreetMap or other maps yet**, and
contains no map data. The command writes a made-up demo tile and checks existing files:

```sh
cargo install --locked gekkzero-graphc
gekkzero-graphc demo.ggtile
gekkzero-graphc inspect demo.ggtile
```

```toml
[dependencies]
gekkzero-graphc = "0.3"
```

```rust
use gekkzero_graph::{EdgeStructure, NodeType, TileHeaderV2, TileView};
use gekkzero_graphc::{SourceEdge, SourceNode, compile_single_tile};

// Metres east, north and up from the origin.
let node = |x_m| SourceNode { x_m, y_m: 0.0, z_m: 0.0, node_type: NodeType::Intersection, layer: 0 };
let road = SourceEdge {
    u: 0,
    v: 1,
    pts: vec![[0.0, 0.0, 0.0], [200.0, 0.0, 0.0]],
    layer: 0,
    structure: EdgeStructure::Surface,
    width_m: 7.0,
    speed_kph: 60,
    portal_id: 0,
    banking_deg: 0.0,
    transit_flags: 0,
};
let (archive, tile, _warnings) =
    compile_single_tile(25.2, 55.27, 0.0, &[node(0.0), node(200.0)], &[road])?;

assert_eq!(TileHeaderV2::decode(&archive).unwrap().verify_digest(&archive), Some(true));
assert!(TileView::parse(&tile).unwrap().validate());
# Ok::<(), String>(())
```

## Platforms and limits

Needs `std`. No features. One archive holds one tile of up to 65,535 nodes and roads within 1,638 m of its origin.
Tiles made from OpenStreetMap or Overture data are under the ODbL, whatever the license of this program.

## License

[Apache-2.0](https://github.com/GekkGo/gekkzero/blob/main/LICENSE-APACHE) or [MIT](https://github.com/GekkGo/gekkzero/blob/main/LICENSE-MIT), at your option.
