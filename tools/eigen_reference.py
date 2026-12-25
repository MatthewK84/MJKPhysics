"""Writes the eigenvalues LAPACK finds for the test matrices of `mjk_math::eigenvalues` (#48).

Run it from the repository root with NumPy installed:

    python3 -I tools/eigen_reference.py crates/mjk-math/tests/fixtures/eigenvalues.txt

Each matrix is a line `name size`, its rows, one to a line, and a line of eigenvalues as pairs of
real and imaginary parts. The test compares sets, so the order does not matter.
"""

import sys
from collections.abc import Callable
from pathlib import Path
from typing import Final

import numpy as np
from numpy.typing import NDArray

Matrix = NDArray[np.float64]

SEED: Final[int] = 48


def companion(coefficients: list[float]) -> Matrix:
    """The companion matrix of the monic polynomial with these lower coefficients."""
    size: int = len(coefficients)
    matrix: Matrix = np.eye(size, k=-1)
    matrix[0, :] = -np.array(coefficients)
    return matrix


def cyclic(size: int) -> Matrix:
    """A cyclic shift, whose eigenvalues all have size one: plain shifts never converge on it."""
    return np.roll(np.eye(size), 1, axis=0)


def grcar(size: int) -> Matrix:
    """Grcar's nonnormal Toeplitz matrix."""
    diagonals: range = range(4)
    matrix: Matrix = -np.eye(size, k=-1)
    return matrix + sum(np.eye(size, k=offset) for offset in diagonals)


def frank(size: int) -> Matrix:
    """Frank's matrix, whose small eigenvalues are sensitive."""
    rows, columns = np.indices((size, size))
    entries: Matrix = size - np.maximum(rows, columns)
    return np.where(columns >= rows - 1, entries, 0).astype(np.float64)


def rosser() -> Matrix:
    """Rosser's symmetric matrix with a double, two close and one zero eigenvalue."""
    rows: list[list[int]] = [
        [611, 196, -192, 407, -8, -52, -49, 29],
        [196, 899, 113, -192, -71, -43, -8, -44],
        [-192, 113, 899, 196, 61, 49, 8, 52],
        [407, -192, 196, 611, 8, 44, 59, -23],
        [-8, -71, 61, 8, 411, -599, 208, 208],
        [-52, -43, 49, 44, -599, 411, 208, 208],
        [-49, -8, 8, 59, 208, 208, 99, -911],
        [29, -44, 52, -23, 208, 208, -911, 99],
    ]
    return np.array(rows, dtype=np.float64)


def random_matrix(size: int) -> Matrix:
    """Entries from a normal distribution, rounded so that the file holds them exactly."""
    generator: np.random.Generator = np.random.default_rng(SEED)
    return np.round(generator.normal(size=(size, size)), 3)


def badly_scaled() -> Matrix:
    """A random matrix whose rows and columns differ by up to a million."""
    scales: Matrix = np.array([1.0, 1e3, 1e-3, 1.0, 1e2, 1e-1])
    return random_matrix(6) * scales[:, None] / scales[None, :]


MATRICES: Final[dict[str, Callable[[], Matrix]]] = {
    "one": lambda: np.array([[-2.5]]),
    "zero": lambda: np.zeros((3, 3)),
    "triangular": lambda: np.triu(random_matrix(5)),
    "rotation": lambda: np.array([[0.0, -3.0], [3.0, 0.0]]),
    "quartic": lambda: companion([10.0, 35.0, 50.0, 24.0]),
    "cyclic4": lambda: cyclic(4),
    "cyclic5": lambda: cyclic(5),
    "grcar": lambda: grcar(12),
    "frank": lambda: frank(8),
    "rosser": rosser,
    "random10": lambda: random_matrix(10),
    "random25": lambda: random_matrix(25),
    "scaled": badly_scaled,
}


def lines_of(name: str, matrix: Matrix) -> list[str]:
    """The fixture's lines for one matrix."""
    found: NDArray[np.complex128] = np.linalg.eigvals(matrix).astype(np.complex128)
    values: list[str] = [f"{float(v.real)!r} {float(v.imag)!r}" for v in found]
    rows: list[str] = [" ".join(repr(float(x)) for x in row) for row in matrix]
    return [f"{name} {matrix.shape[0]}", *rows, " ".join(values)]


def main(arguments: list[str]) -> int:
    """Writes the fixture to the one path given."""
    if len(arguments) != 1:
        print("usage: eigen_reference.py <file>", file=sys.stderr)
        return 2
    lines: list[str] = [
        line for name, build in MATRICES.items() for line in lines_of(name, build())
    ]
    try:
        Path(arguments[0]).write_text("\n".join(lines) + "\n", encoding="utf-8")
    except OSError as error:
        print(f"cannot write the fixture: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
