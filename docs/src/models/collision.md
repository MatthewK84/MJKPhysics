# Collision detection

- **Issue:** [#55](https://github.com/MatthewK84/MJKPhysics/issues/55)
- **Code:** `mjk_contact::{Shape, ConvexHull, Placed, Separation, distance}`,
  `mjk_contact::{Manifold, manifold}`, `mjk_contact::{Fixture, Impact, impact}`,
  `mjk_contact::{HeightField, TerrainError}`, `mjk_contact::{Bounds, MovingTree, FixedTree}`,
  `mjk_contact::{Ray, ray_cast, shape_cast}`
- **Equation prefix:** `COL`

## Summary

How far apart two shapes are, or how deep one is in the other, along which line, and at which points
they touch. The contact solver ([#57](https://github.com/MatthewK84/MJKPhysics/issues/57)) pushes along that
line at those points.

| Shape | What it is |
|---|---|
| Sphere, capsule | everything within a radius of a point or a segment |
| Box, convex hull | the hull of up to 64 points |
| Half-space | everything below a plane: flat ground |
| Height field | uneven ground through a grid of heights |

Pairs of round shapes, and any shape with a half-space, have closed forms. Every other pair goes through the
algorithm of Gilbert, Johnson and Keerthi (GJK) while it is apart, and the expanding polytope algorithm
(EPA) of van den Bergen once it overlaps.

Around that distance:

- `manifold` gives up to four points where two shapes touch, and names what touches at each, so that the
  solver can go on from its last step.
- `impact` gives the time at which two moving shapes first meet, so that a fast body does not jump
  through a thin wall between two steps.
- A `Fixture` is one of the several shapes of a body.
- `MovingTree` and `FixedTree` find what is near a body, or along a ray, without trying everything.
- `ray_cast` and `shape_cast` give what a ray, or a shape that moves along one, meets first: for
  rangefinders, and for cameras that must not pass through walls.

Nothing in the flight loop uses this yet.

## Assumptions

1. **Shapes are rigid and convex.** A part with a hollow is given as several shapes.
2. **The flat and the round are apart.** Only a radius around a point or a segment is curved, so the
   distance is exact to rounding, with no tolerance for a curve approached in steps.
3. **The ground has no other side.** A body wholly below it is as deep as its lowest point, and is pushed
   up. A height field cannot have overhangs, and nothing is there beyond its edge.
4. **Between two steps a body keeps its velocity and its body rates.** That is what `impact` assumes.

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

### Manifolds

Two shapes touch if they are no farther apart than a margin $`m`$, which lets the solver see a contact a step
before it happens:

```math
\delta\le m
\qquad\text{(COL-8)}
```

If the line between them is the normal $`\mathbf n`$ of a face of one, they touch along that face. The other's
face at its lowest corner, or a capsule's axis, is clipped to the first by each of its sides, with
corners $`\mathbf p_k`$ and outward normals $`\mathbf m_k`$ in its plane (Sutherland and Hodgman). Of what is left,
the corners near the face are contacts:

```math
\left\{\mathbf x\in F_B:\ (\mathbf x-\mathbf p_k)\cdot\mathbf m_k\le 0\ \text{for every } k,\quad
\delta(\mathbf x) = (\mathbf x-\mathbf p_0)\cdot\mathbf n\le m\right\}
\qquad\text{(COL-9)}
```

Of more than four, four stand for all: the deepest, $`\mathbf a`$; the one farthest from it, $`\mathbf b`$; the one
farthest from the line of both, $`\mathbf c`$; and the one farthest outside the triangle of the three:

```math
\mathbf b = \arg\max_{\mathbf x}\lVert\mathbf x-\mathbf a\rVert,\quad
\mathbf c = \arg\max_{\mathbf x}\left|\mathbf n\cdot(\mathbf b-\mathbf a)\times(\mathbf x-\mathbf a)\right|
\qquad\text{(COL-10)}
```

At a corner, across two edges, and between two round shapes there is one point.

Each contact keeps the two lines that meet there, each an edge of the clipped outline or a side of the
face. They are the same from step to step while the shapes touch in the same way.

### Bodies of several shapes

A fixture at $`\mathbf r`$ from the center of mass, with the axes $`\mathbf q_{bp}`$, is in the world at

```math
\mathbf x_p = \mathbf x + \mathbf R_{wb}\,\mathbf r,\qquad \mathbf q_{wp} = \mathbf q_{wb}\,\mathbf q_{bp}
\qquad\text{(COL-11)}
```

### Moving shapes

No point of a body turning at $`\omega`$ moves faster about its center of mass than $`\omega R`$, with $`R`$ the
reach of the shape from there. So two shapes $`\delta`$ apart along $`\mathbf n`$ need at least

```math
\Delta t = \frac{\delta}{(\mathbf v_A-\mathbf v_B)\cdot\mathbf n + \omega_A R_A + \omega_B R_B}
\qquad\text{(COL-12)}
```

to meet. They are moved on by that time, over and over, until they touch, the step is over, or the
denominator shows that they part (conservative advancement).

### Uneven ground

Each cell of the grid is split along its diagonal toward the northeast into two triangles, each the top of a prism
that reaches 10 m below the lowest point. Next to a seam, the nearest point of a prism may be on its
hidden side. A contact at a point $`\mathbf p`$ of an edge or a corner is with the ground only if the ground falls
away on every side: for each neighbor's far corner $`\mathbf q`$ beyond the edge, or at the other end
of each of the six edges from the corner,

```math
\mathbf n\cdot(\mathbf q-\mathbf p)\le 0
\qquad\text{(COL-13)}
```

Else the shape is clipped to the triangle by Eq. (COL-9), along the triangle's own normal. A shape whose middle is above
the ground is not pushed by a triangle that faces away from it, on the far side of a ridge.

### What is near

Every shape has a box along the world's axes. Boxes are the leaves of a binary tree whose branches have
the box around both children, so a search skips all that lies below a box it misses. A stray line meets a
box in proportion to the box's surface, so a good tree has little of it. Splitting $`n`$ boxes into $`n_1`$
and $`n_2`$ costs a search

```math
C = n_1 S_1 + n_2 S_2, \qquad S = l_x l_y + l_y l_z + l_z l_x
\qquad\text{(COL-14)}
```

with $`S`$ half the surface of the box around each group.

- **A fixed tree,** for obstacles, is built once from the top down. Each group is sorted along each axis in turn, and
  split where $`C`$ is least.
- **A moving tree,** for bodies, gives each a box a little larger than it needs, and changes only when the body leaves
  that. A new leaf goes down to where it adds little surface. A branch with one side two levels
  taller than the other is turned, so the height stays below $`1.45\log_2 n + 1`$.

### Rays

A point $`\mathbf o + s\,\mathbf u`$ of a ray lies in a box or a hull while it is behind each of the planes
$`\mathbf n_k\cdot\mathbf x\le d_k`$. It passes plane $`k`$ at

```math
s_k = \frac{d_k-\mathbf n_k\cdot\mathbf o}{\mathbf n_k\cdot\mathbf u}
\qquad\text{(COL-15)}
```

inward where the denominator is negative. The ray enters with the last plane passed inward, if it has
passed none outward by then. It enters a sphere of radius $`r`$ about $`\mathbf c`$ at

```math
s = -\mathbf w\cdot\mathbf u - \sqrt{r^2-\lVert\mathbf w-(\mathbf w\cdot\mathbf u)\,\mathbf u\rVert^2},
\qquad \mathbf w=\mathbf o-\mathbf c
\qquad\text{(COL-16)}
```

and a capsule through its cylinder, which is the same in the plane across its axis, or through one of its
ends. A ray that starts inside a solid meets it at once, with a normal against the ray. A moving shape
is advanced by Eq. (COL-12).

## Validity range

- **Sizes from a millimeter to 100 m,** together in one pair if need be. The error is about
  $`10^{-9}`$ m at 50 km from the world's origin, since each pair is worked out from its first shape's.
- **Hulls of 4 to 64 points** that are finite and do not lie in one plane. Others are refused, as are sizes
  that are not positive.
- **Touching cores have no single normal.** If two capsules' axes cross, the line across both is taken; for two
  spheres about one point, a horizontal one. The depth is right in every case.

- **Grids of up to 4,000,000 cells,** finite heights, a positive spacing. Others are refused.
- **A capsule on a capsule** has one contact even if they lie alongside, so a stack of rods may roll.

## Parameters

| Quantity | Value |
|---|---|
| GJK steps, at most | 64 |
| EPA corners, at most | 64; random pairs need up to 20 |
| Least growth of EPA's polyhedron | $`10^{-10}`$ m |
| Hull points that count as one, and as in one plane | $`10^{-9}`$ m |
| A face and a contact's normal that count as one direction | within 1.4 mrad |
| Points beyond a face's side that still count as over it | $`10^{-6}`$ m |
| Moving shapes that count as touching | $`10^{-5}`$ m |

## Implementation notes

- **Every part of the simplex is tried,** 14 feet for a tetrahedron, rather than the few that the
  origin's place suggests. A simplex that is nearly flat needs no special case: a part without an area or a
  volume is passed over.
- **EPA's tetrahedron need not hold the origin.** A side that has the origin in front of it is at a negative
  distance, so it is the nearest and grows first.
- **Every direction in EPA is tilted by $`10^{-10}`$,** so that of several points equally far along it a corner is
  found, never a point amid a face, which would leave slivers.
- **Work and memory are bounded.** Both loops have a fixed limit, and nothing is allocated in flight. Building
  a hull allocates, once, when a shape is loaded. The prisms of uneven ground are written one after another into a
  single hull that was made then.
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

And of the rest:

- **Manifolds** of 2,000 random stacks of turned prisms lie in both outlines, as deep as the prisms, and do not depend on
  the order. The points of a stack keep their names as rounding shifts it.
- **The second criterion of #55.** A spinning Crazyflie at 20 m/s meets a wall 0.1 m thick at 1 kHz, wherever its
  steps of 20 mm fall, at the right time to a microsecond. It also meets one of 1 mm, which a step would jump.
- **A turning blade** meets a wall beside it at the angle geometry gives, to 0.1 mrad.
- **Seams.** On 500 even slopes given as grids, a box lying across the seams is as deep as in the plane, and
  every normal is the plane's.
- **The first criterion of #56.** After random moves and removals, on 500 scenes, the moving tree finds the pairs, and what
  is near a box or along a ray, that trying every box finds. So does the fixed tree.
- **The second.** With 64 times the boxes, a search tries 1.7 times as many in a fixed tree and 7.5 times as many in a
  moving one. The times below are from one machine (`cargo run --release -p mjk-contact --example tree_scaling`).
- **Rays.** On 2,000 random shapes each, a ray's hit lies on the surface to 0.1 µm, with nothing before it, and the normal points out
  of it; a moving ball stops where it touches. On 2,000 rough grounds a ray stops at the map's height.
- **Rough ground.** On 500 random grids, a ball is as far from the ground as from the nearest of its triangles, to
  $`10^{-9}`$ m.

| Bodies | Moving tree, ns | Fixed tree, ns | Trying all, ns |
|---|---|---|---|
| 250 | 881 | 245 | 906 |
| 1,000 | 850 | 317 | 3,511 |
| 4,000 | 1,472 | 454 | 11,681 |
| 16,000 | 3,859 | 574 | 41,095 |

The moving tree is made for the few bodies of a flight: it is worth little below some 200 of them.

Known limitation: a pair that overlaps deeply has several ways out of nearly the same length, and a small motion
can change which is shortest. The solver sees such pairs only if bodies were let through each other.

## References

- E. G. Gilbert, D. W. Johnson and S. S. Keerthi, "A fast procedure for computing the distance between complex
  objects in three-dimensional space," *IEEE Journal of Robotics and Automation*, vol. 4, no. 2, 1988.
- G. van den Bergen, *Collision Detection in Interactive 3D Environments*, Morgan Kaufmann, 2003.
- J. Goldsmith and J. Salmon, "Automatic creation of object hierarchies for ray tracing," *IEEE Computer Graphics
  and Applications*, vol. 7, no. 5, 1987.
- B. Mirtich, *Impulse-based Dynamic Simulation of Rigid Body Systems*, Ph.D. thesis, University of California,
  Berkeley, 1996.
- I. E. Sutherland and G. W. Hodgman, "Reentrant polygon clipping," *Communications of the ACM*, vol. 17, no. 1,
  1974.
- C. Ericson, *Real-Time Collision Detection*, Morgan Kaufmann, 2004.
