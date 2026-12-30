# Local graph converter candidate

Source review only. This is separate from the current game, desktop host and ZIPs. No extracted records, game content, executable, decoder, archives, generated lane cache or personal paths are included.

## Reproduction from already decoded user-supplied inputs

Use three **unmodified, decoded CR2W records from the same supported 2.51 world**, obtained locally with permission. They must be named `all.traffic_persistent`, `all.lane_connections` and `all.lane_polygons` in the same directory. These are the metadata, directed links and traversable outlines with polygon supplements. Mixed worlds and unrecognized versions fail closed. Do not resave through an editor or pass a ZIP, archive, compressed blob or text export. This converter has no archive support.

In a private working directory, with a new output path, run one of the following using Python 3.11+.

```sh
python3 -B /path/to/graph.py /path/to/decoded-ep1 --world ep1 --out lanes.json
python3 -B /path/to/graph.py /path/to/decoded-base --world base --out lanes.json
```

The default reproduces the historical **filter choice** `--connectors` for ordinary traffic and GPS-only junctions. The historical EP1 expected count is 13,502 records, including 2,436 such junctions. `--traffic-only` removes them. Historical traffic-only counts are 11,066 EP1 and 10,840 base. The separate optional `--access` includes restricted destination access roads and changes the graph. It was used for a later alternate cache. Do not compare runs across these variants as though they used the same graph.

Set the host config's lanes field to the local output path. With the separate CET package already staged, run `python3 -B launch.py check --config /path/to/host.local.toml`. This checks the host's graph loading and installation path only. Never distribute generated graph data. Keep the three inputs and output private.

## Historical source and scope of this review

Realboyblue's original `independent/road_resource.py` appeared in RoadPilot revision 017b930. Revision c3fb9d5 added the GPS-only junction option and 2f712ff added optional access roads. The input source at 8aacabc has SHA-256 `a3e212aca04cc877e1a8f3d210f0521d4552e80141688ad6ced1bfb4d12d419c`. This converter reuses that parser's verified resource identifiers, Reader, eligible and read functions. It preserves traversal order, matching IDs and station coordinates and writes the source basename and lanes in the original JSON schema.

The historical runbook in `independent/Navigation.md` describes a distinct local archive workflow via the original `independent/unpack.c` helper, a locally compiled Windows x64 program, the installed game's private decompression library, a dedicated Wine prefix and either the EP1 or base Night City archive. The original importer passes the decoded records directly to the parser. It does not save them under the three names accepted by this candidate. This candidate begins only at the point where the user already has those three decoded records. A practical, authorized user export workflow is still needed before this can be a general installation path. No decompression, archive reading, game or graph access was used in this follow-up.

Historical format references were documented in the original project. They include [WolvenKit polygon layout](https://github.com/WolvenKit/WolvenKit/blob/main/WolvenKit.RED4/Types/ClassesExt/Appendix/worldTrafficPersistentLanePolygonResource.cs), [WolvenKit connection layout](https://github.com/WolvenKit/WolvenKit/blob/main/WolvenKit.RED4/Types/ClassesExt/Appendix/worldTrafficPersistentLaneConnectionsResource.cs) and [RED4ext SDK flags](https://github.com/WopsS/RED4ext.SDK/blob/master/include/RED4ext/Scripting/Natives/Generated/world/TrafficLanePersistentFlags.hpp). No external source was fetched. The local history identifies the author of the project's Python implementation. The [MIT license](../../LICENSE) covers the project's original Python converter and synthetic tests. The linked format references belong to their respective projects. No source from those projects, decoder, traffic resource or map is distributed here.

## Offline checks

`python3 -B -m unittest -v test_graph` passes five synthetic tests. They generate minimal artificial metadata, links and shape records, replace expected file identifiers only inside a test context and check parser order, directed station fields, optional filters, bad versions, mixed inputs, missing inputs, truncation, reciprocal edges, geometry length and overwrite refusal. The standalone host's Network.load also accepted a synthetic two-lane graph with a reciprocal directed link. The actual 2.51 record conversion and byte-for-byte match to an existing cache remain untested.
