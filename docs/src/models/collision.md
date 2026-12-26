# Collision detection

- **Issue:** [#55](https://github.com/MatthewK84/MJKPhysics/issues/55)
- **Code:** `mjk_contact::{Shape, ConvexHull, Placed, Separation, distance}`
- **Equation prefix:** `COL`

## Summary

How far apart two shapes are, or how deep one is in the other, and along which line. The contact solver
([#57](https://github.com/MatthewK84/MJKPhysics/issues/57)) pushes along that line.

| Shape | What it is |
|---|---|
| Sphere, capsule | everything within a radius of a point or a segment |
| Box, convex hull | the hull of up to 64 points |
| Half-space | everything below a plane: flat ground |

Pairs of round shapes, and any shape with a half-space, have closed forms. Every other pair goes through the
algorithm of Gilbert, Johnson and Keerthi (GJK) while it is apart, and the expanding polytope algorithm
(EPA) of van den Bergen once it overlaps.

Nothing in the flight loop uses this yet. Manifolds of several points, uneven ground, bodies of
several shapes and fast bodies follow with the rest of
[#55](https://github.com/MatthewK84/MJKPhysics/issues/55).

## Assumptions

1. **Shapes are rigid and convex.** A part with a hollow is given as several shapes.
2. **The flat and the round are apart.** Only a radius around a point or a segment is curved, so the
   distance is exact to rounding, with no tolerance for a curve approached in steps.
3. **A half-space has no other side.** A body wholly below the ground is as deep as its lowest point.

## Equations

### Supports and the difference of two shapes

Each shape has a straight core $`K`$, a point, a segment or a polyhedron, and a radius $`r`$ around it, zero for
a hull. The core's *support* is its point farthest along a direction $`\mathbf d`$:

```math
\mathbf s_K(\mathbf d) = \arg\max_{\mathbf x\in K}\ \mathbf d\cdot\mathbf x
\qquad\text{(COL-1)}
```

The difference of two cores holds every vector from a point of the second to a point of the first. It is
convex, its support comes from theirs, and it holds the origin exactly if the cores overlap:

```math
A\ominus B = \{\mathbf a-\mathbf b\},\qquad
\mathbf s_{A\ominus B}(\mathbf d) = \mathbf s_A(\mathbf d) - \mathbf s_B(-\mathbf d)
\qquad\text{(COL-2)}
```

### Apart: GJK

The distance of the cores is that of their difference from the origin. A simplex of up to four of
the difference's points has its nearest point $`\mathbf v`$; the support $`\mathbf w`$ along $`-\mathbf v`$ joins the corners
that $`\mathbf v`$ rests on, and so on. No point of the difference lies nearer than the plane through
$`\mathbf w`$, so the distance is found when

```math
\mathbf v\cdot\mathbf w = \lVert\mathbf v\rVert^2
\qquad\text{(COL-3)}
```

and until then each step comes nearer. The search ends when one does not. The nearest point of the simplex is the nearest among the feet of the
perpendiculars on its corners, edges and sides that lie inside their part. For the side
$`\mathbf a\mathbf b\mathbf c`$ with the normal $`\mathbf n = (\mathbf b-\mathbf a)\times(\mathbf c-\mathbf a)`$, the corners' shares of the foot are

```math
\lambda_a = \frac{\mathbf n\cdot(\mathbf b\times\mathbf c)}{\lVert\mathbf n\rVert^2},\quad
\lambda_b = \frac{\mathbf n\cdot(\mathbf c\times\mathbf a)}{\lVert\mathbf n\rVert^2},\quad
\lambda_c = \frac{\mathbf n\cdot(\mathbf a\times\mathbf b)}{\lVert\mathbf n\rVert^2}
\qquad\text{(COL-4)}
```

and the foot is inside if none is negative. The same shares of the first shape's points give its point nearest to
the second.

### Overlapping: EPA

The depth is the least distance from the origin to the surface of the difference, over the outward
unit directions:

```math
d = \min_{\lVert\mathbf n\rVert=1}\ \mathbf n\cdot\mathbf s_{A\ominus B}(\mathbf n)
\qquad\text{(COL-5)}
```

A polyhedron of the difference's points starts as a tetrahedron. Its side nearest the origin is pushed out to
the support along its normal, until there is nothing farther out: that side is then part of the
surface, and gives $`d`$ and $`\mathbf n`$.

### Radii

With the cores $`c`$ apart along the unit vector $`\mathbf n`$ from the first to the second, $`c`$ negative by the
depth of an overlap, the shapes' distance is

```math
\delta = c - r_A - r_B
\qquad\text{(COL-6)}
```

and their nearest points lie $`r_A`$ and $`r_B`$ along $`\mathbf n`$ from the cores'.

### A half-space

For ground through $`\mathbf p`$ with the upward normal $`\mathbf u`$, the distance is the height of the
shape's lowest point:

```math
\delta = \mathbf u\cdot\left(\mathbf s_A(-\mathbf u) - \mathbf p\right) - r_A
\qquad\text{(COL-7)}
```

## Validity range

- **Sizes from a millimeter to 100 m,** together in one pair if need be. The error is about
  $`10^{-9}`$ m at 50 km from the world's origin, since each pair is worked out from its first shape's.
- **Hulls of 4 to 64 points** that are finite and do not lie in one plane. Others are refused, as are sizes
  that are not positive.
- **Touching cores have no single normal.** If two capsules' axes cross, the line across both is taken; for two
  spheres about one point, a horizontal one. The depth is right in every case.

## Parameters

| Quantity | Value |
|---|---|
| GJK steps, at most | 64 |
| EPA corners, at most | 64; random pairs need up to 20 |
| Least growth of EPA's polyhedron | $`10^{-10}`$ m |
| Hull points that count as one, and as in one plane | $`10^{-9}`$ m |

## Implementation notes

- **Every part of the simplex is tried,** 14 feet for a tetrahedron, rather than the few that the
  origin's place suggests. A simplex that is nearly flat needs no special case: a part without an area or a
  volume is passed over.
- **EPA's tetrahedron need not hold the origin.** A side that has the origin in front of it is at a negative
  distance, so it is the nearest and grows first.
- **Every direction in EPA is tilted by $`10^{-10}`$,** so that of several points equally far along it a corner is
  found, never a point amid a face, which would leave slivers.
- **Work and memory are bounded.** Both loops have a fixed limit, and nothing is allocated. Only building a
  hull allocates, once, when a shape is loaded.
- **Hulls are built by trying the plane of every three points.** That takes a while for many points, and is
  simple for the few a collision shape needs.

## Validation

Each statement is tested on 2,000 random pairs of turned shapes, and was tried once on 300,000:

- **Distances prove themselves.** The two points lie on their shapes, as far apart as stated, so the distance is
  no more; both shapes stay behind the planes through them, so it is no less. All to $`10^{-9}`$ m.
- **Depths of hulls** match the separating axes: the least overlap over every face's normal and every
  line across two edges, which is exact for polyhedra, to $`10^{-8}`$ m.
- **Spheres in hulls** are as deep as the nearest face, and **round shapes** as far apart as their segments,
  by the closed form and by the general way alike, to $`10^{-9}`$ m.
- **The ground** meets the lowest point of a shape to $`10^{-12}`$ m.
- **Order and place** do not matter, to $`10^{-9}`$ m, at the origin and 58 km from it.
- **Arrangements that chance does not find** have tests of their own: faces in one plane, centers in one
  place, surfaces that touch, crossed and parallel capsules, and a 1 cm ball near the rim of a 100 m wall.

Known limitation: a pair that overlaps deeply has several ways out of nearly the same length, and a small motion
can change which is shortest. The solver sees such pairs only if bodies were let through each other.

## References

- E. G. Gilbert, D. W. Johnson and S. S. Keerthi, "A fast procedure for computing the distance between complex
  objects in three-dimensional space," *IEEE Journal of Robotics and Automation*, vol. 4, no. 2, 1988.
- G. van den Bergen, *Collision Detection in Interactive 3D Environments*, Morgan Kaufmann, 2003.
- C. Ericson, *Real-Time Collision Detection*, Morgan Kaufmann, 2004.
