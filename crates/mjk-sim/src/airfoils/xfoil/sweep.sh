#!/bin/sh
# Reproduces NAME_polars.txt: XFOIL 6.99 polars of the airfoil in NAME.dat, for the propeller study
# (#21, #102).
#
# XFOIL rarely converges through a whole sweep at these Reynolds numbers, so each Reynolds
# number is swept nine times, each sweep continuous in 0.25 deg steps from a fresh boundary
# layer and from its own starting angle. A point is kept on the 0.5 deg grid from -10 to 20 deg
# if any sweep converged there; where several did, the first sweep in the list below wins. A few
# sweeps never end; each stops after 300 s and keeps the points it has.
#
# Usage, for the two airfoils here (writes sweeps/NAME/ and NAME_polars.txt):
#   sh sweep.sh e63 20000 30000 40000 50000 75000 100000 150000 200000
#   sh sweep.sh sda1075 15000 20000 30000 40000 50000 60000 80000 100000
#
# XFOIL=/path/to/xfoil names another program. Debian's and Ubuntu's package is built to stop at the
# first floating-point exception, which these sweeps raise. It gives the committed values when a
# preloaded library replaces _gfortran_set_fpe with a function that does nothing.
set -eu
cd "$(dirname "$0")"
xfoil="${XFOIL:-xfoil}"
name="$1"
shift
sweeps="0:20:0.25 0:-10:-0.25 3:-10:-0.25 2:20:0.25 5:20:0.25 -5:-10:-0.25 -5:3:0.25 10:20:0.25 10:3:-0.25"
mkdir -p "sweeps/$name"
for re in "$@"; do
    for sweep in $sweeps; do
        IFS=: read -r start end step <<SWEEP
$sweep
SWEEP
        out="sweeps/$name/p_${re}_${start}_${end}.txt"
        rm -f "$out"
        printf '%s\n' "PLOP" "G F" "" "LOAD $name.dat" "PANE" "OPER" "VISC $re" "MACH 0" \
            "ITER 300" "VPAR" "N 9" "" "PACC" "$out" "" "ASEQ $start $end $step" "PACC" "" \
            "QUIT" | timeout 300 "$xfoil" > /dev/null 2>&1 &
    done
    wait
done
{
    echo "# XFOIL 6.99, $(echo "$name" | tr '[:lower:]' '[:upper:]'), Ncrit 9, Mach 0, 160 panels (PANE). Converged points only."
    echo "# Columns: Reynolds number, alpha (deg), CL, CD, the sweep that converged it (start_end deg)."
    for re in "$@"; do
        for sweep in $sweeps; do
            IFS=: read -r start end step <<SWEEP
$sweep
SWEEP
            file="sweeps/$name/p_${re}_${start}_${end}.txt"
            [ -f "$file" ] || continue
            awk -v re="$re" -v tag="${start}_${end}" 'NR > 12 && NF >= 3 {
                a = $1 * 2; r = (a < 0) ? -int(-a + 0.5) : int(a + 0.5)
                if (a - r < 1e-6 && r - a < 1e-6 && r >= -20 && r <= 40)
                    printf "%d %6.2f %8.4f %8.5f %s\n", re, r / 2, $2, $3, tag }' "$file"
        done
    done | awk '!seen[$1 " " $2]++' | sort -k1,1n -k2,2n
} > "${name}_polars.txt"
