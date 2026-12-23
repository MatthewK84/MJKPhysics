**In hover,** both models settled, at each rotor speed over the calibrated hover speed:

| Rotor | Speed | Thrust, tier 3 (N) | Dynamic (N) | Difference | Torque, tier 3 (mN·m) | Dynamic (mN·m) | Difference |
|---|---:|---:|---:|---:|---:|---:|---:|
| Example | 70 % | 1.2626 | 1.2581 | -0.36 % | 19.820 | 19.760 | -0.30 % |
| Example | 85 % | 1.9177 | 1.9158 | -0.10 % | 29.632 | 29.606 | -0.09 % |
| Example | 100 % | 2.7164 | 2.7164 | 0.00 % | 41.509 | 41.509 | 0.00 % |
| Example | 115 % | 3.6633 | 3.6664 | +0.09 % | 55.461 | 55.489 | +0.05 % |
| Example | 130 % | 4.7677 | 4.7780 | +0.22 % | 71.583 | 71.645 | +0.09 % |
| X500 | 70 % | 2.3762 | 2.3712 | -0.21 % | 33.967 | 33.818 | -0.44 % |
| X500 | 85 % | 3.5792 | 3.5758 | -0.10 % | 50.469 | 50.366 | -0.20 % |
| X500 | 100 % | 5.0610 | 5.0610 | 0.00 % | 70.600 | 70.600 | 0.00 % |
| X500 | 115 % | 6.8326 | 6.8371 | +0.07 % | 94.539 | 94.627 | +0.09 % |
| X500 | 130 % | 8.8887 | 8.9028 | +0.16 % | 122.277 | 122.480 | +0.17 % |

The largest difference is 0.44 %, against 1 %: Pass.

**In climb, forward flight and braking,** the dynamic inflow's loads less tier 3's, as a fraction of tier 3's. These are reported, not judged:

| Rotor | Speed | Climb (m/s) | Forward (m/s) | Thrust | Torque | H-force | Wake held |
|---|---:|---:|---:|---:|---:|---:|---|
| Example | 100 % | 3.0 | 0.0 | +2.44 % | +0.85 % | — | no |
| Example | 100 % | 0.0 | 3.0 | +1.56 % | -0.37 % | -9.53 % | no |
| Example | 100 % | 0.0 | 6.0 | +1.78 % | -1.23 % | -2.56 % | no |
| Example | 100 % | 0.0 | 11.0 | -1.16 % | -0.18 % | +5.75 % | no |
| Example | 115 % | 3.6 | 8.0 | +0.78 % | +0.94 % | -9.07 % | no |
| Example | 80 % | -3.0 | 9.0 | -5.16 % | +5.69 % | +1.06 % | yes |
| X500 | 100 % | 3.0 | 0.0 | +0.86 % | +1.59 % | — | no |
| X500 | 100 % | 0.0 | 3.0 | -0.55 % | -0.07 % | -9.14 % | no |
| X500 | 100 % | 0.0 | 6.0 | -0.60 % | -0.19 % | -5.11 % | no |
| X500 | 100 % | 0.0 | 11.0 | -1.19 % | -1.74 % | +2.44 % | no |
| X500 | 115 % | 3.6 | 8.0 | -1.24 % | +0.92 % | -11.80 % | no |
| X500 | 80 % | -3.0 | 9.0 | -3.50 % | -9.11 % | +19.78 % | no |

**The time constant** of the induced flow after a 1 % step in rotor speed in hover:

| Rotor | Speed | Measured (ms) | Theory (ms) | Difference | Theory, thrust fixed (ms) |
|---|---:|---:|---:|---:|---:|
| Example | 70 % | 5.242 | 5.173 | +1.34 % | 8.376 |
| Example | 100 % | 3.333 | 3.271 | +1.88 % | 5.700 |
| Example | 130 % | 2.560 | 2.530 | +1.18 % | 4.297 |
| X500 | 70 % | 3.441 | 3.293 | +4.48 % | 6.394 |
| X500 | 100 % | 2.343 | 2.333 | +0.42 % | 4.376 |
| X500 | 130 % | 1.791 | 1.755 | +2.03 % | 3.299 |

The largest difference is 4.48 %, against 5 %: Pass.

**The thrust** after a 10 % step in rotor speed in hover:

<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 780 330" width="780" font-family="sans-serif" font-size="11" role="img" aria-label="Thrust over the hover thrust after a 10 % step in rotor speed: tier 3 jumps to its new value, and with dynamic inflow the thrust overshoots and settles to it within about 15 ms">
<rect width="780" height="330" fill="#ffffff"/>
<text x="14.0" y="170.0" fill="#191919" transform="rotate(-90 14.0 170.0)" text-anchor="middle">Thrust / hover thrust</text>
<line x1="60.0" y1="20.0" x2="84.0" y2="20.0" stroke="#666666" stroke-width="2" stroke-dasharray="6 4"/>
<text x="90.0" y="24.0" fill="#191919">Tier 3</text>
<line x1="260.0" y1="20.0" x2="284.0" y2="20.0" stroke="#257de0" stroke-width="2"/>
<text x="290.0" y="24.0" fill="#191919">Dynamic inflow</text>
<text x="60.0" y="53.0" fill="#191919">Example</text>
<line x1="60.0" y1="275.0" x2="360.0" y2="275.0" stroke="#e0e0e0"/>
<text x="54.0" y="279.0" text-anchor="end" fill="#666666">0.9</text>
<line x1="60.0" y1="240.0" x2="360.0" y2="240.0" stroke="#e0e0e0"/>
<text x="54.0" y="244.0" text-anchor="end" fill="#666666">1.0</text>
<line x1="60.0" y1="205.0" x2="360.0" y2="205.0" stroke="#e0e0e0"/>
<text x="54.0" y="209.0" text-anchor="end" fill="#666666">1.1</text>
<line x1="60.0" y1="170.0" x2="360.0" y2="170.0" stroke="#e0e0e0"/>
<text x="54.0" y="174.0" text-anchor="end" fill="#666666">1.2</text>
<line x1="60.0" y1="135.0" x2="360.0" y2="135.0" stroke="#e0e0e0"/>
<text x="54.0" y="139.0" text-anchor="end" fill="#666666">1.3</text>
<line x1="60.0" y1="100.0" x2="360.0" y2="100.0" stroke="#e0e0e0"/>
<text x="54.0" y="104.0" text-anchor="end" fill="#666666">1.4</text>
<line x1="60.0" y1="65.0" x2="360.0" y2="65.0" stroke="#e0e0e0"/>
<text x="54.0" y="69.0" text-anchor="end" fill="#666666">1.5</text>
<text x="110.0" y="291.0" text-anchor="middle" fill="#666666">0</text>
<text x="160.0" y="291.0" text-anchor="middle" fill="#666666">4</text>
<text x="210.0" y="291.0" text-anchor="middle" fill="#666666">8</text>
<text x="260.0" y="291.0" text-anchor="middle" fill="#666666">12</text>
<text x="310.0" y="291.0" text-anchor="middle" fill="#666666">16</text>
<text x="360.0" y="291.0" text-anchor="middle" fill="#666666">20</text>
<line x1="60.0" y1="275.0" x2="360.0" y2="275.0" stroke="#666666"/>
<text x="210.0" y="309.0" text-anchor="middle" fill="#191919">Time after the step (ms)</text>
<polyline points="60.0,240.0 110.0,240.0 110.0,160.7 360.0,160.7" fill="none" stroke="#666666" stroke-width="2" stroke-dasharray="6 4"/>
<polyline points="60.0,240.0 110.0,240.0 110.0,105.2 113.1,109.1 116.2,112.7 119.4,116.0 122.5,119.1 125.6,122.1 128.8,124.9 131.9,127.5 135.0,129.9 138.1,132.1 141.2,134.1 144.4,136.0 147.5,137.8 150.6,139.5 153.8,141.1 156.9,142.6 160.0,144.0 163.1,145.2 166.2,146.4 169.4,147.5 172.5,148.5 175.6,149.4 178.8,150.3 181.9,151.1 185.0,151.8 188.1,152.5 191.2,153.2 194.4,153.8 197.5,154.3 200.6,154.8 203.8,155.3 206.9,155.7 210.0,156.1 213.1,156.4 216.2,156.8 219.4,157.1 222.5,157.4 225.6,157.6 228.8,157.9 231.9,158.1 235.0,158.3 238.1,158.5 241.2,158.6 244.4,158.8 247.5,158.9 250.6,159.1 253.8,159.2 256.9,159.3 260.0,159.4 263.1,159.5 266.2,159.6 269.4,159.7 272.5,159.7 275.6,159.8 278.8,159.9 281.9,159.9 285.0,160.0 288.1,160.0 291.2,160.1 294.4,160.1 297.5,160.2 300.6,160.2 303.8,160.2 306.9,160.3 310.0,160.3 313.1,160.3 316.2,160.3 319.4,160.4 322.5,160.4 325.6,160.4 328.8,160.4 331.9,160.4 335.0,160.4 338.1,160.4 341.2,160.5 344.4,160.5 347.5,160.5 350.6,160.5 353.8,160.5 356.9,160.5 360.0,160.5" fill="none" stroke="#257de0" stroke-width="2"/>
<text x="445.0" y="53.0" fill="#191919">X500</text>
<line x1="445.0" y1="275.0" x2="745.0" y2="275.0" stroke="#e0e0e0"/>
<text x="439.0" y="279.0" text-anchor="end" fill="#666666">0.9</text>
<line x1="445.0" y1="240.0" x2="745.0" y2="240.0" stroke="#e0e0e0"/>
<text x="439.0" y="244.0" text-anchor="end" fill="#666666">1.0</text>
<line x1="445.0" y1="205.0" x2="745.0" y2="205.0" stroke="#e0e0e0"/>
<text x="439.0" y="209.0" text-anchor="end" fill="#666666">1.1</text>
<line x1="445.0" y1="170.0" x2="745.0" y2="170.0" stroke="#e0e0e0"/>
<text x="439.0" y="174.0" text-anchor="end" fill="#666666">1.2</text>
<line x1="445.0" y1="135.0" x2="745.0" y2="135.0" stroke="#e0e0e0"/>
<text x="439.0" y="139.0" text-anchor="end" fill="#666666">1.3</text>
<line x1="445.0" y1="100.0" x2="745.0" y2="100.0" stroke="#e0e0e0"/>
<text x="439.0" y="104.0" text-anchor="end" fill="#666666">1.4</text>
<line x1="445.0" y1="65.0" x2="745.0" y2="65.0" stroke="#e0e0e0"/>
<text x="439.0" y="69.0" text-anchor="end" fill="#666666">1.5</text>
<text x="495.0" y="291.0" text-anchor="middle" fill="#666666">0</text>
<text x="545.0" y="291.0" text-anchor="middle" fill="#666666">4</text>
<text x="595.0" y="291.0" text-anchor="middle" fill="#666666">8</text>
<text x="645.0" y="291.0" text-anchor="middle" fill="#666666">12</text>
<text x="695.0" y="291.0" text-anchor="middle" fill="#666666">16</text>
<text x="745.0" y="291.0" text-anchor="middle" fill="#666666">20</text>
<line x1="445.0" y1="275.0" x2="745.0" y2="275.0" stroke="#666666"/>
<text x="595.0" y="309.0" text-anchor="middle" fill="#191919">Time after the step (ms)</text>
<polyline points="445.0,240.0 495.0,240.0 495.0,160.5 745.0,160.5" fill="none" stroke="#666666" stroke-width="2" stroke-dasharray="6 4"/>
<polyline points="445.0,240.0 495.0,240.0 495.0,92.4 498.1,99.2 501.2,105.2 504.4,110.7 507.5,115.8 510.6,120.3 513.8,124.4 516.9,128.0 520.0,131.4 523.1,134.5 526.2,137.3 529.4,139.8 532.5,142.0 535.6,144.0 538.8,145.7 541.9,147.3 545.0,148.7 548.1,150.0 551.2,151.1 554.4,152.1 557.5,153.0 560.6,153.8 563.8,154.6 566.9,155.2 570.0,155.7 573.1,156.2 576.2,156.7 579.4,157.1 582.5,157.4 585.6,157.8 588.8,158.0 591.9,158.3 595.0,158.5 598.1,158.7 601.2,158.9 604.4,159.0 607.5,159.2 610.6,159.3 613.8,159.4 616.9,159.5 620.0,159.6 623.1,159.7 626.2,159.7 629.4,159.8 632.5,159.9 635.6,159.9 638.8,160.0 641.9,160.0 645.0,160.0 648.1,160.1 651.2,160.1 654.4,160.1 657.5,160.1 660.6,160.2 663.8,160.2 666.9,160.2 670.0,160.2 673.1,160.2 676.2,160.2 679.4,160.2 682.5,160.2 685.6,160.2 688.8,160.3 691.9,160.3 695.0,160.3 698.1,160.3 701.2,160.3 704.4,160.3 707.5,160.3 710.6,160.3 713.8,160.3 716.9,160.3 720.0,160.3 723.1,160.3 726.2,160.3 729.4,160.3 732.5,160.3 735.6,160.3 738.8,160.3 741.9,160.3 745.0,160.3" fill="none" stroke="#257de0" stroke-width="2"/>
</svg>
