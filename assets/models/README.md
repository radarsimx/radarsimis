# Vehicle models

STL meshes used by `demos/highway_traffic.py`, copied from the
[radarsimnb repository](https://github.com/radarsimx/radarsimnb)
(`models/vehicles/`), which is licensed under the GNU GPL v3.

All models are in meters, Z-up, with the vehicle facing +X and its wheels on
z = 0.

| File | Vehicle | Size L × W × H (m) | Triangles |
|---|---|---|---|
| `lamborgini_aventador.stl` | Sports car (ego) | 5.4 × 2.6 × 1.3 | 183,302 |
| `ford_raptor.stl` | Pickup | 5.2 × 2.2 × 1.8 | 134,675 |
| `honda_cb400.stl` | Motorcycle | 2.8 × 1.1 × 1.5 | 252,136 |
| `scania_truck.stl` | Box truck | 13.2 × 3.0 × 3.7 | 196,296 |
| `gasoline_tanker.stl` | Tanker | 21.0 × 3.6 × 4.3 | 13,097 |

More models (a sedan, corner reflectors, plates, terrain) are in radarsimnb's
`models/` folder. To use one, copy it here and add it to `VEHICLES` in the
demo.
