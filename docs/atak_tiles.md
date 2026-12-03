# ATAK 3D Tiles export (`/save_grid_atak_tiles`)

```
ros2 service call /save_grid_atak_tiles std_srvs/srv/Trigger
```

Writes `./atak_tiles/tileset.json` and `./atak_tiles/tiles/*.glb` in the directory the node was started from
(the previous `atak_tiles/` is replaced). The tileset is one 3D Tiles tree: the coarsest LOD is the root and the
finer LODs are its children (`refine: REPLACE`), so the client refines as the camera approaches. Meshes larger than
`atak_tiles_max_tris` triangles are split into spatial cells, each with its own coarse -> fine chain under a
content-less root. Content is untextured, geometry only.

The service **always requires a georeference** (NavSatFix + heading, or the manual datum), whatever
`atak_georef_mode` is. Without one it returns `success: false` and writes nothing.

## Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `atak_tiles_altitude_mode` | `ground` | `ground`: lowest vertex at ellipsoid height 0 (same as the zip export). `ellipsoid`: height = geo-anchor altitude + odom z. |
| `atak_tiles_lod_multipliers` | `4,2,1` | Voxel multipliers, coarse to fine. A level with multiplier m keeps about 1/m^2 of the triangles. 1 to 8 values in [1, 64]. |
| `atak_tiles_max_tris` | `200000` | Max triangles of the finest level per spatial cell (min 1000). |
| `atak_tiles_error_scale` | `1.0` | Multiplies every LOD geometric error (`grid res x multiplier`; the finest level is 0). Raise it to make the client switch to finer tiles later, lower it to switch earlier. |

## Serving to ATAK

Serve the `atak_tiles` directory from any static web server (for example `python3 -m http.server 8080` inside it)
and add `http://<host>:8080/tileset.json` as an online map source in ATAK. This has not been verified against
TerraTAK.
