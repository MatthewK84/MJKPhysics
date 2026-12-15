#!/bin/sh
# Reproduces e63_polars.txt: XFOIL 6.99 polars of the E63 (e63.dat, from the UIUC Airfoil
# Coordinates Database) at eight Reynolds numbers, for the propeller study (#21).
#
# XFOIL rarely converges through a whole sweep at these Reynolds numbers, so each Reynolds
# number is swept nine times, each sweep continuous in 0.25 deg steps from a fresh boundary
# layer and from its own starting angle. A point is kept on the 0.5 deg grid from -10 to 20 deg
# if any sweep converged there; where several did, the first sweep in the list below wins.
#
# Usage: XFOIL=/path/to/xfoil sh sweep.sh   (writes sweeps/ and e63_polars.txt here)
set -eu
cd "$(dirname "$0")"
xfoil="${XFOIL:-xfoil}"
sweeps="0:20:0.25 0:-10:-0.25 3:-10:-0.25 2:20:0.25 5:20:0.25 -5:-10:-0.25 -5:3:0.25 10:20:0.25 10:3:-0.25"
mkdir -p sweeps
for re in 20000 30000 40000 50000 75000 100000 150000 200000; do
    for sweep in $sweeps; do
        IFS=: read -r start end step <<SWEEP
$sweep
SWEEP
        out="sweeps/p_${re}_${start}_${end}.txt"
        rm -f "$out"
        printf '%s\n' "PLOP" "G F" "" "LOAD e63.dat" "PANE" "OPER" "VISC $re" "MACH 0" \
            "ITER 300" "VPAR" "N 9" "" "PACC" "$out" "" "ASEQ $start $end $step" "PACC" "" \
            "QUIT" | "$xfoil" > /dev/null 2>&1 || true
    done
done
{
    echo "# XFOIL 6.99, E63, Ncrit 9, Mach 0, 160 panels (PANE). Converged points only."
    echo "# Columns: Reynolds number, alpha (deg), CL, CD, the sweep that converged it (start_end deg)."
    for re in 20000 30000 40000 50000 75000 100000 150000 200000; do
        for sweep in $sweeps; do
            IFS=: read -r start end step <<SWEEP
$sweep
SWEEP
            file="sweeps/p_${re}_${start}_${end}.txt"
            [ -f "$file" ] || continue
            awk -v re="$re" -v tag="${start}_${end}" 'NR > 12 && NF >= 3 {
                a = $1 * 2; r = (a < 0) ? -int(-a + 0.5) : int(a + 0.5)
                if (a - r < 1e-6 && r - a < 1e-6 && r >= -20 && r <= 40)
                    printf "%d %6.2f %8.4f %8.5f %s\n", re, r / 2, $2, $3, tag }' "$file"
        done
    done | awk '!seen[$1 " " $2]++' | sort -k1,1n -k2,2n
} > e63_polars.txt
