| Measured on | |
|---|---|
| Processor | Intel(R) Xeon(R) Processor @ 2.10GHz |
| Threads it can run at once | 4 |
| System | linux, x86_64 |
| Compiler | rustc 1.97.0 (2d8144b78 2026-07-07) |
| WebAssembly run by | Node v22.24.0 |

| Flight | Rotor or propeller model | Native, steps/s | Times real time | WebAssembly, steps/s | Times real time | Allocations while stepping |
|---|---|---:|---:|---:|---:|---:|
| Crazyflie 2.x, hover | its own | 197,000 | 197 | 88,700 | 89 | 0 |
| Skywalker X8, route | its own | 97,600 | 98 | 128,000 | 128 | 0 |
| Aerosonde, route | its own | 432,000 | 432 | 225,000 | 225 | 0 |
| Example quadrotor, hover | coefficients | 58,500 | 59 | 45,900 | 46 | 0 |
| Example quadrotor, hover | table | 58,100 | 58 | 45,000 | 45 | 0 |
| Example quadrotor, hover | bemt | 166 | 0.17 | 153 | 0.15 | 0 |
| Example quadrotor, hover | bemt-oblique | 167 | 0.17 | 157 | 0.16 | 0 |
| Example quadrotor, hover | bemt-oblique, dynamic inflow | 984 | 0.98 | 898 | 0.90 | 0 |
| Holybro X500 V2, hover | coefficients | 58,600 | 59 | 45,000 | 45 | 0 |
| Holybro X500 V2, hover | table | 60,100 | 60 | 44,100 | 44 | 0 |
| Holybro X500 V2, hover | bemt | 168 | 0.17 | 151 | 0.15 | 0 |
| Holybro X500 V2, hover | bemt-oblique | 168 | 0.17 | 151 | 0.15 | 0 |
| Holybro X500 V2, hover | bemt-oblique, dynamic inflow | 982 | 0.98 | 851 | 0.85 | 0 |
| Holybro X500 V2, hover in turbulence | coefficients | 54,000 | 54 | 41,300 | 41 | 0 |
| Holybro X500 V2, hover with every sensor | coefficients | 46,200 | 46 | 33,700 | 34 | 0 |
| Holybro X500 V2, hover with a load on a rope | coefficients | 45,200 | 45 | 32,800 | 33 | 0 |
| Holybro X500 V2, hover over ground | coefficients | 49,500 | 50 | 35,200 | 35 | 0 |

| Threads | Flights | Each lasts | Took | Flights a minute | Times real time |
|---:|---:|---:|---:|---:|---:|
| 1 | 200 | 10 s | 80.3 s | 149 | 25 |
| 4 | 200 | 10 s | 21.1 s | 569 | 95 |
