| Step | Loop | Rise, 10–90 % | Target | Overshoot | Target | At the end | Result |
|---|---|---:|---:|---:|---:|---:|---|
| Roll rate, 1 rad/s | rate | 28.9 ms | ≤ 30 ms | 4.9 % | ≤ 10 % | 1.016 of the step after 0.3 s | pass |
| Pitch rate, 1 rad/s | rate | 29.4 ms | ≤ 30 ms | 5.2 % | ≤ 10 % | 1.017 of the step after 0.3 s | pass |
| Yaw rate, 1 rad/s | rate | 21.9 ms | ≤ 30 ms | 2.8 % | ≤ 10 % | 0.977 of the step after 0.3 s | pass |
| Roll, 10° | attitude | 79.0 ms | ≤ 120 ms | 0.0 % | ≤ 10 % | 0.991 of the step after 0.6 s | pass |
| Pitch, 10° | attitude | 77.5 ms | ≤ 120 ms | 0.0 % | ≤ 10 % | 0.990 of the step after 0.6 s | pass |
| North speed, 2 m/s | velocity | 384.3 ms | ≤ 800 ms | 1.9 % | ≤ 10 % | 1.017 of the step after 2.5 s | pass |
| Climb, 2 m/s | velocity | 279.8 ms | ≤ 800 ms | 5.8 % | ≤ 10 % | 1.025 of the step after 2.5 s | pass |
| North, 1 m | position | 839.2 ms | ≤ 1500 ms | 1.1 % | ≤ 5 % | 1.005 of the step after 4 s | pass |
| Height, 1 m | position | 892.4 ms | ≤ 1500 ms | 0.0 % | ≤ 5 % | 0.998 of the step after 4 s | pass |

### Integrator windup

A climb of 30 m/s for 1.2 s, then a velocity of zero.

| At the release | Climb then | Fastest descent after | Limit | Result |
|---|---:|---:|---:|---|
| every rotor at its largest thrust | 20.852 m/s | 0.000 m/s | 0.5 m/s | pass |
