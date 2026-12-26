| # | Check | Closed form | Simulated | Error | Tolerance | Result |
|---:|---|---:|---:|---:|---:|---|
| 1 | Bounce of a ball let go at 1 m, e = 0.3 | 0.0900000000 | 0.0901584174 | 1.8e-3 (relative) | 5e-3 | Pass |
| 2 | Bounce of a ball let go at 1 m, e = 0.5 | 0.2500000000 | 0.2504422277 | 1.8e-3 (relative) | 5e-3 | Pass |
| 3 | Bounce of a ball let go at 1 m, e = 0.8 | 0.6400000000 | 0.6411313184 | 1.8e-3 (relative) | 5e-3 | Pass |
| 4 | Bounce of a ball let go at 1 m, e = 1 | 1.000000000 | 1.001768911 | 1.8e-3 (relative) | 5e-3 | Pass |
| 5 | Slope from which a block slides, μ = 0.3 | 0.2914567945 | 0.2915026844 | 4.6e-5 rad | 1e-4 rad | Pass |
| 6 | Slope from which a block slides, μ = 0.6 | 0.5404195003 | 0.5404584706 | 3.9e-5 rad | 1e-4 rad | Pass |
| 7 | Slope from which a block slides, μ = 1 | 0.7853981634 | 0.7853267491 | 7.1e-5 rad | 1e-4 rad | Pass |
| 8 | Speed after sliding 1 s down 0.4 rad, μ = 0.2 | 2.012384827 | 2.012385200 | 3.7e-7 m/s | 1e-4 m/s | Pass |
| 9 | Ground under ten blocks after 1 s | 98.06650000 | 98.06654730 | 4.7e-5 N | 1e-2 N | Pass |
| 10 | Greatest speed of a block after that | 0.0000000000 | 0.0000083886 | 8.4e-6 m/s | 2e-3 m/s | Pass |
| 11 | Height of the top one | 1.900000000 | 1.898410250 | 1.6e-3 m | 2e-3 m | Pass |
| 12 | Overhang from which a block topples | 0.1000000000 | 0.0999339521 | 6.6e-5 m | 1e-4 m | Pass |
| 13 | Period of a weight on a rope, let go at 0.05 rad | 2.457723505 | 2.457722834 | 2.7e-7 (relative) | 1e-5 | Pass |
| 14 | Stretch of a weight on a rope, let go at 0.05 rad | 0.0000000000 | 0.0000000000 | 6.7e-16 m | 1e-11 m | Pass |
| 15 | Energy of a weight on a rope, let go at 0.05 rad | constant | largest change | 1.3e-3 (relative) | 4e-3 | Pass |
| 16 | Period of a weight on a rope, let go at 1.5 rad | 2.855351683 | 2.855349628 | 7.2e-7 (relative) | 1e-5 | Pass |
| 17 | Stretch of a weight on a rope, let go at 1.5 rad | 0.0000000000 | 0.0000000000 | 6.7e-16 m | 1e-11 m | Pass |
| 18 | Energy of a weight on a rope, let go at 1.5 rad | constant | largest change | 1.1e-3 (relative) | 4e-3 | Pass |
| 19 | Period of two rods that swing together | 2.871748444 | 2.871748105 | 1.2e-7 (relative) | 1e-5 | Pass |
| 20 | Period of two rods that swing against each other | 1.070658733 | 1.070661233 | 2.3e-6 (relative) | 1e-5 | Pass |
| 21 | Energy of two rods let go at 1.5 rad, which tumble | constant | largest change | 1.2e-3 (relative) | 2e-2 | Pass |
| 22 | Newton's cradle, balls 2 mm apart: first ball after the blow | 0.0000000000 | -0.0002264978 | 2.3e-4 of v | 1e-3 of v | Pass |
| 23 | Newton's cradle, balls 2 mm apart: last ball | 1.000000000 | 0.9998913869 | 1.1e-4 of v | 1e-3 of v | Pass |
| 24 | Newton's cradle, balls touching: sum of the speeds | 1.000000000 | 0.9999447740 | 5.5e-5 of v | 1e-3 of v | Pass |
| 25 | Newton's cradle, balls touching: energy gained | 0.0000000000 | 0.0000000000 | 0.0e0 of its own | 1e-3 of its own | Pass |

Why each tolerance:

- **1–4.** Eq. (VAL-10). The ball lands within a step, so its speed is right to one step of falling, g₀·h = 9.8e-3 m/s of 4.43, and its height to twice that share, 4.4e-3.
- **5–7.** Eq. (VAL-11). A block counts as sliding from 0.5 mm/s after 1 s on, which takes 5.1e-5 rad beyond the angle of friction; the solver's last change, 10⁻⁷ m/s a step, adds at most 1e-5 rad.
- **8.** Eq. (VAL-12). The solver stops at changes below 10⁻⁷ m/s: over 1000 steps, 1e-4 m/s.
- **9.** Eq. (VAL-13). The push is off by what the blocks still speed up or slow down: less than 0.1 mm/s in 0.1 s, times 10 kg, 1e-2 N.
- **10.** Statics. Slower than 2 mm/s, a block counts as still.
- **11.** Statics. In the first second the solver runs out of passes, and the blocks settle into each other. Nothing bounds how far; the limit is 1 % of a block.
- **12.** Statics. A contact gives way under a block by g₀/ω_c² = 1.6e-5 m, Eq. (CON-4). Loaded at the edge, both blocks lean outward by a few times that over their side of 0.2 m, which 0.3 m up is less than 1e-4 m.
- **13.** Eq. (VAL-14). A step of the second order is off by (ω₀·h)²/24 = 2.7e-7 in a slow swing; ten times that, rounded up to a power of ten.
- **14.** Eq. (JNT-1). Rounding, ε·L over 20000 steps, 4e-12 m.
- **15.** Conservation. The velocities are up to a step ahead of the positions, so the energy of the swing comes and goes by up to ω₀·h = 2.6e-3.
- **16.** Eq. (VAL-14). A step of the second order is off by (ω₀·h)²/24 = 2.7e-7 in a slow swing; ten times that, rounded up to a power of ten.
- **17.** Eq. (JNT-1). Rounding, ε·L over 20000 steps, 4e-12 m.
- **18.** Conservation. The velocities are up to a step ahead of the positions, so the energy of the swing comes and goes by up to ω₀·h = 2.6e-3.
- **19–20.** Eq. (VAL-15). The step is off by (ω·h)²/24, at most 1.6e-6, and the angles of a few thousandths by about as much.
- **21.** Conservation. As for the weights, with rods that turn at up to 13 rad/s: 1.3e-2.
- **22–25.** Eq. (VAL-16). Until the speeds are read the balls swing on by up to 0.01 rad, which takes less than 1e-3 of the speed.

**A known fault.** Newton's cradle with its balls touching, after the first has struck at the speed v:

| Speed over v | Ball 1 | Ball 2 | Ball 3 | Ball 4 | Ball 5 |
|---|---:|---:|---:|---:|---:|
| Real steel balls | 0 | 0 | 0 | 0 | 1 |
| Simulated | -0.300 | 0.075 | 0.408 | 0.408 | 0.408 |
