| Step | Loop | Rise, 10–90 % | Target | Overshoot | Target | At the end | Result |
|---|---|---:|---:|---:|---:|---:|---|
| Roll rate, 1 rad/s | rate | 59.1 ms | ≤ 65 ms | 3.9 % | ≤ 10 % | 1.038 of the step after 0.3 s | pass |
| Pitch rate, 1 rad/s | rate | 59.1 ms | ≤ 65 ms | 3.9 % | ≤ 10 % | 1.038 of the step after 0.3 s | pass |
| Yaw rate, 1 rad/s | rate | 21.9 ms | ≤ 30 ms | 2.8 % | ≤ 10 % | 0.977 of the step after 0.3 s | pass |
| Roll, 10° | attitude | 114.2 ms | ≤ 120 ms | 4.8 % | ≤ 10 % | 1.002 of the step after 0.6 s | pass |
| Pitch, 10° | attitude | 113.9 ms | ≤ 120 ms | 4.9 % | ≤ 10 % | 1.002 of the step after 0.6 s | pass |
| North speed, 2 m/s | velocity | 341.3 ms | ≤ 800 ms | 1.6 % | ≤ 10 % | 1.014 of the step after 2.5 s | pass |
| Climb, 2 m/s | velocity | 279.8 ms | ≤ 800 ms | 5.8 % | ≤ 10 % | 1.025 of the step after 2.5 s | pass |
| North, 1 m | position | 820.4 ms | ≤ 1500 ms | 1.0 % | ≤ 5 % | 1.004 of the step after 4 s | pass |
| Height, 1 m | position | 892.4 ms | ≤ 1500 ms | 0.0 % | ≤ 5 % | 0.998 of the step after 4 s | pass |

### Integrator windup

A climb of 30 m/s for 1.2 s, then a velocity of zero.

| At the release | Climb then | Fastest descent after | Limit | Result |
|---|---:|---:|---:|---|
| every rotor at its largest thrust | 20.852 m/s | 0.000 m/s | 0.5 m/s | pass |
