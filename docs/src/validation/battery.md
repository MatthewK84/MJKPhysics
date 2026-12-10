| # | Check | Closed form | Simulated | Error | Tolerance | Result |
|---:|---|---:|---:|---:|---:|---|
| 1 | Terminal voltage as 10 A is applied, full | 12.30000000 | 12.30000000 | 0.0e0 V | 1e-12 V | Pass |
| 2 | Terminal voltage at t = τ = 20 s, 10 A | 12.10940218 | 12.10940218 | 3.6e-15 V | 1e-9 V | Pass |
| 3 | Steady-state drop below OCV, 10 A, after 300 s | 0.5400000000 | 0.5399999266 | 7.3e-8 V | 1e-6 V | Pass |
| 4 | State of charge after 300 s at 10 A | 72.22222222 | 72.22222222 | 1.8e-10 % | 1e-7 % | Pass |
| 5 | Voltage recovery τ = 20 s after a 10 A load ends | 12.51170893 | 12.51170893 | 1.8e-15 V | 1e-9 V | Pass |
| 6 | Bus voltage, motor at 0.05 N·m, after 60 s | 10.81827613 | 10.81827613 | 4.4e-14 V | 1e-8 V | Pass |
| 7 | Motor speed on the sagging bus, 0.05 N·m | 983.4488195 | 983.4488195 | 9.4e-12 rad/s | 1e-6 rad/s | Pass |
| 8 | Cutoff at 3.3 V a cell, stalled rotor at 30 A | 185.1546287 | 185.1550000 | 3.7e-4 s | 1e-2 s | Pass |
| 9 | Pack current after the cutoff | 0.0000000000 | 0.0000000000 | 0.0e0 A | 0e0 A | Pass |

Why each tolerance:

- **1.** Eq. (BAT-4) at the full, rested state is a few operations: rounding, 10ε·V = 2.7e-14 V.
- **2.** RK4's truncation of e^(−h/τ), N·(h/τ)⁵/120·i·R₁ = 4.2e-21, is negligible beside rounding, N·ε·V = 5.4e-11 over N = 20000 steps: 5.4e-11 V. Charge counting is linear in time, which RK4 integrates exactly.
- **3.** The transient left after T = 15τ, n·i·R₁·e^(−T/τ) = 7.3e-8, plus rounding N·ε·V = 8.0e-10 over N = 300000 steps: 7.4e-8 V.
- **4.** Charge counting integrates a constant current, which RK4 does exactly: rounding, N·ε·100 % = 6.7e-9 %.
- **5.** RK4's truncation of e^(−h/τ) is negligible at h/τ = 5e-5; rounding, N·ε·V = 5.6e-11 V over N = 20000 steps.
- **6–7.** The RC transient left after T = 30τ, n·i·R₁·e^(−T/τ) = 1.2e-14 V, plus rounding N·ε·V = 1.5e-10: 1.5e-10 V, and K_v times that in speed. The motor's own transient, τ = 0.09 s, is gone.
- **8.** The cutoff is checked after each step, so it fires up to one step, h = 1e-3 s, after the crossing; the voltage's own error, about 10⁻¹⁰ V, moves the crossing by under 10⁻⁷ s.
- **9.** Exact: a disconnected pack gives 0 V and 0 A.
