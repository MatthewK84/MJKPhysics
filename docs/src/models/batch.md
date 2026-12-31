# Batches

- **Issue:** [#77](https://github.com/MatthewK84/MJKPhysics/issues/77)
- **Code:** `mjk_sim::batch`, `mjk_sim::config::DispersionsConfig`, `mjk_sim::flight::Craft`
- **Equation prefix:** `MC`

## Summary

No aircraft weighs just what its file says, and no wind blows just as forecast. A batch flies one scenario or route many
times, each time with other numbers, and says how often its assertions hold and where the aircraft was at each moment. The
command is [`mjk batch`](../cli.md#batches), and a scenario lists what varies in its
[`[dispersions]`](../scenarios.md#dispersions).

## Assumptions

1. **An `uncertainty` is one standard deviation** of a normal distribution whose middle is the value in the file.
2. **Nothing is more than three standard deviations off.** A part that far out would not pass inspection.
3. **Numbers vary independently,** apart from entries across a matrix's diagonal, which vary together.
4. **The controllers do not know.** The aircraft that flies has the varied numbers. Its controllers, their gains, the mass and
   inertia they reckon with and the allocation of thrust are those of the airframe file as it is written.

## Equations

Run $`r`$ of a batch with seed $`S`$ has the seed

```math
s_r = \left\lfloor \frac{X_1(S, \text{“run } r \text{ of a batch”})}{2^{11}} \right\rfloor
\qquad\text{(MC-1)}
```

with $`X_1`$ the first draw of a [named random stream](../determinism.md). Dropping 11 bits leaves 53, which a spreadsheet keeps
exactly. The seed is the run's own for its turbulence, gusts and sensors, and for the number $`x`$ with the middle $`\mu`$ and the
standard deviation $`\sigma`$:

```math
x = \mu + \sigma z, \qquad z \sim \mathcal N(0, 1) \text{ given } |z| \le 3
\qquad\text{(MC-2)}
```

Each number has a random stream named after its place in the file. So run 17 is the same in a batch of 20 or of 2000, and a
number that starts to vary does not change the others.

Of $`n`$ values in order, $`v_0 \le \dots \le v_{n-1}`$, the $`p`$-th percentile is

```math
v_{\lfloor k \rfloor} + (k - \lfloor k \rfloor)\,(v_{\lfloor k \rfloor + 1} - v_{\lfloor k \rfloor}),
\qquad k = \frac{p}{100}(n - 1)
\qquad\text{(MC-3)}
```

When a share $`\hat p`$ of $`n`$ runs passed, the chance of a pass lies in

```math
\frac{\hat p + \dfrac{z^2}{2n} \pm z \sqrt{\dfrac{\hat p (1 - \hat p)}{n} + \dfrac{z^2}{4 n^2}}}{1 + \dfrac{z^2}{n}},
\qquad z = 1.96
\qquad\text{(MC-4)}
```

with 95 % confidence (Wilson, 1927).

## Parameters

| What varies | Where it is said |
|---|---|
| A number of the airframe | Its `uncertainty` in the [airframe file](../configuration.md), one standard deviation |
| The wind, the start and the like | The scenario's [`[dispersions]`](../scenarios.md#dispersions) |
| How many runs, and the seed of the batch | [`mjk batch`](../cli.md#batches) |

## Validity range

- 1 to 100,000 runs.
- The cut in Eq. (MC-2) makes the draws' standard deviation 1.3 % smaller than $`\sigma`$.
- Numbers that make no file, such as a mass below zero, stop the batch and name the run. A run that loads but cannot start or
  breaks off is an outcome, and did not pass.

## Implementation notes

- The envelope is taken ten times a second, at the ticks a [run log](../cli.md#run-logs) also has.
- Runs are handed to threads one at a time. Each is worked out from its number alone, and the summary is made from all of them in
  order, so the number of threads changes nothing.

## Validation

`crates/mjk-sim/tests/batch.rs`:

- **1, 2, 3 and 32 threads** give the same seeds, numbers, fingerprints, verdicts and envelope to the last bit.
- **A run flown on its own** ends with the fingerprint it had in the batch, and its log replays.
- **20,000 draws** of one number have the mean and standard deviation of Eq. (MC-2) to within four standard errors, and none is
  more than three standard deviations off.
- **An aircraft 50 g heavier than its controllers think** falls at $`g(1 - m_0/m)`$ at first, to 8 %: the rotors' coefficients are found
  at the hover of the aircraft that they carry, which gives the heavier one 0.3 % more thrust.

`crates/mjk-sim/src/batch/statistics.rs` checks Eq. (MC-3) by hand and Eq. (MC-4) against the equation that defines it.

## Limitations

- **Only numbers vary,** and only by a normal distribution. A choice, such as which motor fails, needs a scenario for each.
- **Several numbers in a file can mean one thing.** The example quadrotor's battery has a mass among the parts and another for a crash.
  They vary apart.
- **The mission is planned anew** from a varied start, so a start that varies moves the whole flight.
- **There is no search** for the numbers that make a flight fail. The table of runs shows which did.

## References

- E. B. Wilson, "Probable inference, the law of succession, and statistical inference," *Journal of the American Statistical
  Association*, vol. 22, no. 158, pp. 209–212, 1927.
