# The ground

The ground is grass, worn down to soil in places, with woods and rock on the [hills](hills.md). A flight over even
ground starts on a concrete apron beside an asphalt runway, with a [pond](dust.md#the-pond) to the north. Photos of
real ground give the patterns. `viewer/src/ground/` draws it.

## Photos

The five photos are by [ambientCG](https://ambientcg.com), which gives them to the public domain (CC0 1.0). Each
is drawn at its true size.

| Material | Photo | One photo covers |
|---|---|---|
| Grass | [Grass004](https://ambientcg.com/view?id=Grass004) | 1.4 m |
| Soil | [Ground106](https://ambientcg.com/view?id=Ground106) | 2.5 m |
| Concrete | [Concrete046](https://ambientcg.com/view?id=Concrete046) | 2.4 m |
| Asphalt | [Asphalt020L](https://ambientcg.com/view?id=Asphalt020L) | 4.6 m |
| Rock | [Rock030](https://ambientcg.com/view?id=Rock030) | 6 m |

A photo gives the pattern of the color, which way each bit of the surface faces, and how rough it is. It does not
give the mean color: that is the page's own, `--scene-grass` and the like in `viewer/src/styles/tokens.css`. So
the ground reflects the light that [Daylight](daylight.md) reckons with, whatever the photo.

They take 3.3 MB, and the first picture does not wait for them. Until they arrive the ground is drawn plain. If
they can't be loaded it stays plain, and the page says so beside **Graphics**.

## Hiding the repeats

A photo laid side by side over a whole field shows as a grid. So each region of the ground, about 2.5 photos wide,
takes a copy of the photo that is moved by its own amount. Between two regions one copy goes over into the other,
sooner where they are alike, so there is no seam. The idea is Inigo Quilez's. At the `low` [level](quality.md) the
photo simply repeats.

Larger patches, from 1 m to 23 m, make the grass lighter and darker, because no field is of one color. They come
from one small picture of Perlin noise that the page works out when it opens, so each point only has to look it up.

## One material for each point

Each point reads the photo of one material only. The mean colors of two materials do blend across their edge, by the
exact share of the point that each covers. So an edge is crisp from near and steady from afar, for the price of one
material.

The grass is worn along the edges of what is paved, and in patches.

## On the hills

How steep the ground is decides what covers it:

| Rise | Cover |
|---|---|
| up to 10% | grass |
| from 10% to 30% | more and more of it wooded, in patches |
| from 70% to 105% | more and more rock |

The woods are a dark green on the ground, not trees, which is what they look like from a kilometer away. Their edges
and the rock's are ragged, from the same noise as the patches.

## What a level changes

| [Level](quality.md) | Repeats hidden | Samples of a photo seen at a slant |
|---|---|---|
| `low` | no | 1 |
| `medium` | yes | 4 |
| `high` | yes | 8 |
| `ultra` | yes | 16 |

More samples keep the ground sharp toward the horizon.

## What CI checks

| Property | Check |
|---|---|
| The patches make the ground no lighter or darker on average, and they repeat without a seam | `viewer/tests/unit/ground.test.ts` |
| The photos change the pattern and not the mean color, and without them the ground is plain and the page says so | `viewer/tests/browser/ground.spec.ts` |

## References

- I. Quilez, [Texture repetition](https://iquilezles.org/articles/texturerepetition/), technique 3
