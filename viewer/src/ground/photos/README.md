# Photos of the ground

All five are by [ambientCG](https://ambientcg.com), which gives them to the public domain under
[CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/).

| Files        | Source                                                   | One photo covers |
| ------------ | -------------------------------------------------------- | ---------------- |
| `grass-*`    | [Grass004](https://ambientcg.com/view?id=Grass004)       | 1.4 m            |
| `soil-*`     | [Ground106](https://ambientcg.com/view?id=Ground106)     | 2.5 m            |
| `concrete-*` | [Concrete046](https://ambientcg.com/view?id=Concrete046) | 2.4 m            |
| `asphalt-*`  | [Asphalt020L](https://ambientcg.com/view?id=Asphalt020L) | 4.6 m            |
| `rock-*`     | [Rock030](https://ambientcg.com/view?id=Rock030)         | 6 m              |

They were made from the `1K-JPG` downloads, 1024 points along each side:

- `*-color.webp` is the `Color` picture, as WebP of quality 80.
- `*-detail.jpg` has the red and green of `NormalGL`, which way the surface faces, and the gray of `Roughness` as
  its blue. It is a JPEG of quality 80 with its colors at full size, because they are numbers here.

`src/ground/materials.ts` has the mean of each `Color` picture. Measure it again if a picture changes.
