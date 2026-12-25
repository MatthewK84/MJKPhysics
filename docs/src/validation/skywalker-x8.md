**Coefficients.** The largest difference between the engine's coefficients and each paper's equations:

| Paper | Flight points | `C_L` | `C_D` | `C_Y` | `C_l` | `C_m` | `C_n` | Limit | Result |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| Løw-Hansen and others, 2025 | 125 | rounding | rounding | rounding | rounding | rounding | rounding | 1e-13 | Pass |
| Gryte and others, 2018 | 125 | rounding | rounding | rounding | rounding | rounding | rounding | 1e-13 | Pass |

**Steady flight.** The engine's own trim at the published flight's 17.9 m/s through the air, 9.0° below the horizon through air that rises. The limits are 0.7° and 2 % of throttle:

| | Paper | Engine | Difference | Limit | Result |
|---|---:|---:|---:|---:|---|
| Angle of attack (°) | 7.90 | 7.82 | -0.08 | 0.70 | Pass |
| Sideslip (°) | 1.20 | 0.75 | -0.45 | 0.70 | Pass |
| Roll (°) | -0.47 | -0.64 | -0.17 | 0.70 | Pass |
| Pitch (°) | -1.11 | -1.22 | -0.11 | 0.70 | Pass |
| Elevator (°) | -2.35 | -2.16 | 0.19 | 0.70 | Pass |
| Aileron (°) | -2.16 | -2.78 | -0.62 | 0.70 | Pass |
| Throttle (%) | 44.00 | 45.51 | 1.51 | 2.00 | Pass |

Put exactly into the published state instead, the engine's aircraft accelerates by (-0.24, -0.01, -0.02) m/s² and (0.42, 0.15, 0.09) rad/s², where the paper's is steady.

**Linear model.** Each cell has the paper's number above the engine's. First the effect of the states:

| | u | v | w | p | q | r | φ | θ |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| u̇ | -0.59<br>-0.58 | -0.01<br>-0.01 | 0.92<br>0.93 | 0 | 0.61<br>0.61 | -6.26<br>-6.26 | 0 | -9.82<br>-9.82 |
| v̇ | 0.02<br>0.02 | -0.68<br>-0.68 | 0 | -0.96<br>-0.96 | 0 | -11.52<br>-11.53 | 9.82<br>9.82 | 0 |
| ẇ | -0.23<br>-0.24 | -0.02<br>-0.02 | -6.31<br>-6.34 | 6.26<br>6.26 | 4.42<br>4.37 | 0 | 0.08<br>0.08 | 0.19<br>0.19 |
| ṗ | 0.24<br>0.29 | -5.45<br>-5.59 | 0.03<br>0.04 | -16.81<br>-17.32 | 0 | 1.80<br>1.84 | 0 | 0 |
| q̇ | 0.78<br>0.80 | 0 | -5.59<br>-5.64 | 0 | -5.92<br>-6.02 | 0 | 0 | 0 |
| ṙ | 0.00<br>0.01 | 0.53<br>0.53 | 0 | -1.62<br>-1.66 | 0 | -2.10<br>-2.09 | 0 | 0 |

and of the controls and the wind, the throttle's in italics because they have no limit:

| | δe | δa | δt | u_w | v_w | w_w |
|---|---:|---:|---:|---:|---:|---:|
| u̇ | 4.26<br>4.26 | 0 | 19.43<br>*15.93* | 0.59<br>0.58 | 0.01<br>0.01 | -0.92<br>-0.93 |
| v̇ | 0 | 4.17<br>4.17 | 0 | -0.02<br>-0.02 | 0.68<br>0.68 | 0 |
| ẇ | -58.88<br>-58.89 | 0 | 0.25<br>*0.47* | 0.23<br>0.24 | 0.02<br>0.02 | 6.31<br>6.34 |
| ṗ | 0 | 92.93<br>95.56 | -5.76<br>*-5.09* | -0.24<br>-0.29 | 5.45<br>5.59 | -0.03<br>-0.04 |
| q̇ | -101.91<br>-102.74 | 0 | 0 | -0.78<br>-0.80 | 0 | 5.59<br>5.64 |
| ṙ | 0 | 1.64<br>1.61 | -0.42<br>*-0.37* | 0.00<br>-0.01 | -0.53<br>-0.53 | 0 |

**Poles.**

| Motion | Paper (1/s) | Engine (1/s) | Difference | Limit | Result |
|---|---:|---:|---:|---:|---|
| Roll | -17.50 | -17.99 | 2.8 % | 5 % | Pass |
| Dutch roll | -0.84 ± 3.73i | -0.85 ± 3.75i | 0.4 % | 5 % | Pass |
| Spiral | -0.42 | -0.41 | 2.2 % | 5 % | Pass |
| Short period | -6.19 ± 4.93i | -6.25 ± 4.92i | 0.8 % | 5 % | Pass |
| Phugoid | -0.22 ± 0.97i | -0.21 ± 0.98i | 1.1 % | 5 % | Pass |

Everything with a limit is within it: Pass.
