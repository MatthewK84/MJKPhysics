The example's terminal speed falling level, √(2mg/(ρ·C_D·A)) with its vertical drag area at sea-level density, is 24.3174 m/s. Its rotors' hover induced velocity is v_h = 4.6778 m/s, and their radius R = 0.1270 m.

| # | Check | Closed form | Simulated | Error | Tolerance | Result |
|---:|---|---:|---:|---:|---:|---|
| 1 | Free fall: speed after 3 s | 20.34462677 | 20.34462677 | 3.6e-15 m/s | 1e-9 m/s | Pass |
| 2 | Free fall: distance fallen in 3 s | 36.29421694 | 36.29421694 | 3.6e-12 m | 1e-9 m | Pass |
| 3 | Free fall: terminal speed after 30 s | 24.31737509 | 24.31737509 | 1.8e-14 m/s | 1e-8 m/s | Pass |
| 4 | Ground effect: thrust ratio at z/R = 0.5, hover | 1.333333333 | 1.333333333 | 0.0e0 (relative) | 1e-13 | Pass |
| 5 | Ground effect: thrust ratio at z/R = 1, hover | 1.066666667 | 1.066666667 | 0.0e0 (relative) | 1e-13 | Pass |
| 6 | Ground effect: thrust ratio at z/R = 2, hover | 1.015873016 | 1.015873016 | 0.0e0 (relative) | 1e-13 | Pass |
| 7 | Ground effect: thrust ratio at z/R = 5, hover | 1.002506266 | 1.002506266 | 0.0e0 (relative) | 1e-13 | Pass |
| 8 | Ground effect: thrust ratio at z/R = 1, V/v_h = 1 | 1.032258065 | 1.032258065 | 0.0e0 (relative) | 1e-13 | Pass |
| 9 | Ground effect: thrust ratio at z/R = 1, V/v_h = 2 | 1.012658228 | 1.012658228 | 0.0e0 (relative) | 1e-13 | Pass |

Why each tolerance:

- **1.** RKMK4 integrates translation as RK4 does; its truncation, (T/τ)(h/τ)⁴/120 of the motion with τ = v_t/g = 2.48 s, is below 10⁻¹² of it, so rounding over N = 3000 steps sets the tolerance: N·ε·v = 1.4e-11.
- **2.** RKMK4 integrates translation as RK4 does; its truncation, (T/τ)(h/τ)⁴/120 of the motion with τ = v_t/g = 2.48 s, is below 10⁻¹² of it, so rounding over N = 3000 steps sets the tolerance: N·ε·x = 2.4e-11.
- **3.** RKMK4 integrates translation as RK4 does; its truncation, (T/τ)(h/τ)⁴/120 of the motion with τ = v_t/g = 2.48 s, is below 10⁻¹² of it, so rounding over N = 30000 steps sets the tolerance: N·ε·v = 1.6e-10.
- **4–9.** The airframe's vertical force is each rotor's thrust times the ratio, summed, so only rounding in the products and the sum separates the quotient from the ratio: a few ε, taken as 16ε = 3.6e-15.

### Thrust ratio near the ground

The model's ratio of thrust near the ground to thrust far from it at the same rotor speed, Eq. (BODY-3). Below half a radius it is held at its value there and flagged.

| z/R | V/v_h = 0 | V/v_h = 0.5 | V/v_h = 1 | V/v_h = 2 | Flag |
|---:|---:|---:|---:|---:|---|
| 0.25 | 1.3333 | 1.2500 | 1.1429 | 1.0526 | held, below range |
| 0.5 | 1.3333 | 1.2500 | 1.1429 | 1.0526 | — |
| 0.75 | 1.1250 | 1.0976 | 1.0588 | 1.0227 | — |
| 1 | 1.0667 | 1.0526 | 1.0323 | 1.0127 | — |
| 1.5 | 1.0286 | 1.0227 | 1.0141 | 1.0056 | — |
| 2 | 1.0159 | 1.0127 | 1.0079 | 1.0031 | — |
| 3 | 1.0070 | 1.0056 | 1.0035 | 1.0014 | — |
| 5 | 1.0025 | 1.0020 | 1.0013 | 1.0005 | — |
