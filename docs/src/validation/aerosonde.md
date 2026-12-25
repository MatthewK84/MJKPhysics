**The steady flights,** by the reference's numbers:

| Flight | Airspeed (m/s) | Climb (°) | Turn radius (m) | Angle of attack (°) | Roll (°) | Elevator (°) | Aileron (°) | Rudder (°) | Throttle (%) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Level | 25 | 0 | straight | 2.85 | -0.03 | -7.10 | 0.34 | -0.05 | 77.4 |
| Fast | 32 | 0 | straight | 0.76 | -0.05 | -1.33 | 0.33 | -0.05 | 98.6 |
| Climb | 25 | 6 | straight | 2.79 | -0.06 | -6.94 | 0.61 | -0.10 | 87.4 |
| Climbing turn | 22 | 3 | 120 | 4.91 | 22.80 | -13.49 | -0.65 | -0.86 | 74.6 |

**Trim, linear model and eigenvalues.** The largest difference between the engine and the reference, as a share of the reference's number:

| Flight | State | Controls | `A` | `B` | Eigenvalues | Limit | Result |
|---|---:|---:|---:|---:|---:|---:|---|
| Level | 8e-13 | 7e-13 | 1e-7 | 9e-8 | 1e-10 | 1e-3 | Pass |
| Fast | 8e-13 | 7e-13 | 2e-7 | 5e-8 | 3e-10 | 1e-3 | Pass |
| Climb | 2e-12 | 4e-12 | 3e-7 | 4e-8 | 2e-10 | 1e-3 | Pass |
| Climbing turn | 1e-12 | 8e-13 | 2e-7 | 3e-8 | 8e-11 | 1e-3 | Pass |

**The textbook's own numbers.** A yaw damper for the level flight, by the textbook's formulas from the engine's linear model:

| Number | Textbook | Engine | Limit |
|---|---:|---:|---:|
| Gain from yaw rate to rudder (s) | 0.196 | 0.1963 | ±0.0005 |
| Pole of the washout (rad/s) | 0.45 | 0.453 | ±0.005 |

**Doublets.** From the level flight, each control is held above its trim from 1 s to 2 s and as far below it to 3 s. The largest difference over 10 s, as a share of the largest motion of its kind:

| Control | Moved by (°) | Velocities | Rates | Angles | Limit | Result |
|---|---:|---:|---:|---:|---:|---|
| Elevator | ±1.7 | 2e-10 | 4e-12 | 2e-12 | 1e-3 | Pass |
| Aileron | ±1.7 | 3e-10 | 2e-12 | 2e-12 | 1e-3 | Pass |
| Rudder | ±2.9 | 2e-11 | 4e-12 | 2e-12 | 1e-3 | Pass |

<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 780 620" width="780" font-family="sans-serif" font-size="11" role="img" aria-label="Pitch, roll and yaw rate over time after a doublet of the elevator, the aileron and the rudder; the engine's lines pass through the reference's marks">
<rect width="780" height="620" fill="#ffffff"/>
<line x1="60.0" y1="20.0" x2="84.0" y2="20.0" stroke="#257de0" stroke-width="2"/>
<text x="90.0" y="24.0" fill="#191919">Engine</text>
<circle cx="172.0" cy="20.0" r="4" fill="#191919" stroke="#ffffff"/>
<text x="190.0" y="24.0" fill="#191919">Reference</text>
<text x="60.0" y="52.0" fill="#191919">Elevator: pitch rate (°/s)</text>
<line x1="60.0" y1="180.0" x2="750.0" y2="180.0" stroke="#e0e0e0"/>
<text x="54.0" y="184.0" text-anchor="end" fill="#666666">-10</text>
<line x1="60.0" y1="150.0" x2="750.0" y2="150.0" stroke="#e0e0e0"/>
<text x="54.0" y="154.0" text-anchor="end" fill="#666666">-5</text>
<line x1="60.0" y1="120.0" x2="750.0" y2="120.0" stroke="#e0e0e0"/>
<text x="54.0" y="124.0" text-anchor="end" fill="#666666">0</text>
<line x1="60.0" y1="90.0" x2="750.0" y2="90.0" stroke="#e0e0e0"/>
<text x="54.0" y="94.0" text-anchor="end" fill="#666666">5</text>
<line x1="60.0" y1="60.0" x2="750.0" y2="60.0" stroke="#e0e0e0"/>
<text x="54.0" y="64.0" text-anchor="end" fill="#666666">10</text>
<text x="60.0" y="196.0" text-anchor="middle" fill="#666666">0</text>
<text x="198.0" y="196.0" text-anchor="middle" fill="#666666">2</text>
<text x="336.0" y="196.0" text-anchor="middle" fill="#666666">4</text>
<text x="474.0" y="196.0" text-anchor="middle" fill="#666666">6</text>
<text x="612.0" y="196.0" text-anchor="middle" fill="#666666">8</text>
<text x="750.0" y="196.0" text-anchor="middle" fill="#666666">10</text>
<line x1="60.0" y1="180.0" x2="750.0" y2="180.0" stroke="#666666"/>
<text x="405.0" y="214.0" text-anchor="middle" fill="#191919">Time (s)</text>
<polyline points="60.0,120.0 66.9,120.0 73.8,120.0 80.7,120.0 87.6,120.0 94.5,120.0 101.4,120.0 108.3,120.0 115.2,120.0 122.1,120.0 129.0,120.0 135.9,144.6 142.8,145.6 149.7,137.1 156.6,130.9 163.5,129.8 170.4,131.4 177.3,132.7 184.2,132.9 191.1,132.4 198.0,131.8 204.9,81.8 211.8,79.7 218.7,96.9 225.6,109.0 232.5,110.5 239.4,107.0 246.3,104.0 253.2,103.4 260.1,104.1 267.0,104.9 273.9,130.1 280.8,130.9 287.7,122.2 294.6,116.2 301.5,115.5 308.4,117.4 315.3,119.0 322.2,119.5 329.1,119.3 336.0,119.0 342.9,119.1 349.8,119.2 356.7,119.4 363.6,119.6 370.5,119.7 377.4,119.8 384.3,119.9 391.2,120.0 398.1,120.1 405.0,120.2 411.9,120.3 418.8,120.4 425.7,120.5 432.6,120.6 439.5,120.7 446.4,120.8 453.3,120.8 460.2,120.9 467.1,121.0 474.0,121.0 480.9,121.1 487.8,121.2 494.7,121.2 501.6,121.3 508.5,121.3 515.4,121.3 522.3,121.4 529.2,121.4 536.1,121.4 543.0,121.4 549.9,121.5 556.8,121.5 563.7,121.5 570.6,121.5 577.5,121.5 584.4,121.5 591.3,121.5 598.2,121.5 605.1,121.5 612.0,121.4 618.9,121.4 625.8,121.4 632.7,121.4 639.6,121.3 646.5,121.3 653.4,121.3 660.3,121.2 667.2,121.2 674.1,121.2 681.0,121.1 687.9,121.1 694.8,121.0 701.7,121.0 708.6,120.9 715.5,120.9 722.4,120.8 729.3,120.8 736.2,120.7 743.1,120.7 750.0,120.6" fill="none" stroke="#257de0" stroke-width="2"/>
<line x1="60.0" y1="120.0" x2="60.0" y2="120.0" stroke="#191919"/>
<circle cx="60.0" cy="120.0" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="80.7" y1="120.0" x2="80.7" y2="120.0" stroke="#191919"/>
<circle cx="80.7" cy="120.0" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="101.4" y1="120.0" x2="101.4" y2="120.0" stroke="#191919"/>
<circle cx="101.4" cy="120.0" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="122.1" y1="120.0" x2="122.1" y2="120.0" stroke="#191919"/>
<circle cx="122.1" cy="120.0" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="142.8" y1="145.6" x2="142.8" y2="145.6" stroke="#191919"/>
<circle cx="142.8" cy="145.6" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="163.5" y1="129.8" x2="163.5" y2="129.8" stroke="#191919"/>
<circle cx="163.5" cy="129.8" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="184.2" y1="132.9" x2="184.2" y2="132.9" stroke="#191919"/>
<circle cx="184.2" cy="132.9" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="204.9" y1="81.8" x2="204.9" y2="81.8" stroke="#191919"/>
<circle cx="204.9" cy="81.8" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="225.6" y1="109.0" x2="225.6" y2="109.0" stroke="#191919"/>
<circle cx="225.6" cy="109.0" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="246.3" y1="104.0" x2="246.3" y2="104.0" stroke="#191919"/>
<circle cx="246.3" cy="104.0" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="267.0" y1="104.9" x2="267.0" y2="104.9" stroke="#191919"/>
<circle cx="267.0" cy="104.9" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="287.7" y1="122.2" x2="287.7" y2="122.2" stroke="#191919"/>
<circle cx="287.7" cy="122.2" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="308.4" y1="117.4" x2="308.4" y2="117.4" stroke="#191919"/>
<circle cx="308.4" cy="117.4" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="329.1" y1="119.3" x2="329.1" y2="119.3" stroke="#191919"/>
<circle cx="329.1" cy="119.3" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="349.8" y1="119.2" x2="349.8" y2="119.2" stroke="#191919"/>
<circle cx="349.8" cy="119.2" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="370.5" y1="119.7" x2="370.5" y2="119.7" stroke="#191919"/>
<circle cx="370.5" cy="119.7" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="391.2" y1="120.0" x2="391.2" y2="120.0" stroke="#191919"/>
<circle cx="391.2" cy="120.0" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="411.9" y1="120.3" x2="411.9" y2="120.3" stroke="#191919"/>
<circle cx="411.9" cy="120.3" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="432.6" y1="120.6" x2="432.6" y2="120.6" stroke="#191919"/>
<circle cx="432.6" cy="120.6" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="453.3" y1="120.8" x2="453.3" y2="120.8" stroke="#191919"/>
<circle cx="453.3" cy="120.8" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="474.0" y1="121.0" x2="474.0" y2="121.0" stroke="#191919"/>
<circle cx="474.0" cy="121.0" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="494.7" y1="121.2" x2="494.7" y2="121.2" stroke="#191919"/>
<circle cx="494.7" cy="121.2" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="515.4" y1="121.3" x2="515.4" y2="121.3" stroke="#191919"/>
<circle cx="515.4" cy="121.3" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="536.1" y1="121.4" x2="536.1" y2="121.4" stroke="#191919"/>
<circle cx="536.1" cy="121.4" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="556.8" y1="121.5" x2="556.8" y2="121.5" stroke="#191919"/>
<circle cx="556.8" cy="121.5" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="577.5" y1="121.5" x2="577.5" y2="121.5" stroke="#191919"/>
<circle cx="577.5" cy="121.5" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="598.2" y1="121.5" x2="598.2" y2="121.5" stroke="#191919"/>
<circle cx="598.2" cy="121.5" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="618.9" y1="121.4" x2="618.9" y2="121.4" stroke="#191919"/>
<circle cx="618.9" cy="121.4" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="639.6" y1="121.3" x2="639.6" y2="121.3" stroke="#191919"/>
<circle cx="639.6" cy="121.3" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="660.3" y1="121.2" x2="660.3" y2="121.2" stroke="#191919"/>
<circle cx="660.3" cy="121.2" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="681.0" y1="121.1" x2="681.0" y2="121.1" stroke="#191919"/>
<circle cx="681.0" cy="121.1" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="701.7" y1="121.0" x2="701.7" y2="121.0" stroke="#191919"/>
<circle cx="701.7" cy="121.0" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="722.4" y1="120.8" x2="722.4" y2="120.8" stroke="#191919"/>
<circle cx="722.4" cy="120.8" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="743.1" y1="120.7" x2="743.1" y2="120.7" stroke="#191919"/>
<circle cx="743.1" cy="120.7" r="4" fill="#191919" stroke="#ffffff"/>
<text x="60.0" y="247.0" fill="#191919">Aileron: roll rate (°/s)</text>
<line x1="60.0" y1="375.0" x2="750.0" y2="375.0" stroke="#e0e0e0"/>
<text x="54.0" y="379.0" text-anchor="end" fill="#666666">-20</text>
<line x1="60.0" y1="345.0" x2="750.0" y2="345.0" stroke="#e0e0e0"/>
<text x="54.0" y="349.0" text-anchor="end" fill="#666666">-10</text>
<line x1="60.0" y1="315.0" x2="750.0" y2="315.0" stroke="#e0e0e0"/>
<text x="54.0" y="319.0" text-anchor="end" fill="#666666">0</text>
<line x1="60.0" y1="285.0" x2="750.0" y2="285.0" stroke="#e0e0e0"/>
<text x="54.0" y="289.0" text-anchor="end" fill="#666666">10</text>
<line x1="60.0" y1="255.0" x2="750.0" y2="255.0" stroke="#e0e0e0"/>
<text x="54.0" y="259.0" text-anchor="end" fill="#666666">20</text>
<text x="60.0" y="391.0" text-anchor="middle" fill="#666666">0</text>
<text x="198.0" y="391.0" text-anchor="middle" fill="#666666">2</text>
<text x="336.0" y="391.0" text-anchor="middle" fill="#666666">4</text>
<text x="474.0" y="391.0" text-anchor="middle" fill="#666666">6</text>
<text x="612.0" y="391.0" text-anchor="middle" fill="#666666">8</text>
<text x="750.0" y="391.0" text-anchor="middle" fill="#666666">10</text>
<line x1="60.0" y1="375.0" x2="750.0" y2="375.0" stroke="#666666"/>
<text x="405.0" y="409.0" text-anchor="middle" fill="#191919">Time (s)</text>
<polyline points="60.0,315.0 66.9,315.0 73.8,315.0 80.7,315.0 87.6,315.0 94.5,315.0 101.4,315.0 108.3,315.0 115.2,315.0 122.1,315.0 129.0,315.0 135.9,287.7 142.8,284.0 149.7,282.7 156.6,281.7 163.5,281.0 170.4,280.5 177.3,280.2 184.2,280.2 191.1,280.2 198.0,280.3 204.9,335.0 211.8,342.4 218.7,344.8 225.6,346.5 232.5,347.6 239.4,348.2 246.3,348.3 253.2,348.0 260.1,347.4 267.0,346.9 273.9,319.2 280.8,315.3 287.7,314.2 294.6,313.5 301.5,313.3 308.4,313.4 315.3,313.7 322.2,314.2 329.1,314.6 336.0,315.0 342.9,315.2 349.8,315.3 356.7,315.2 363.6,315.0 370.5,314.8 377.4,314.6 384.3,314.4 391.2,314.3 398.1,314.3 405.0,314.4 411.9,314.4 418.8,314.5 425.7,314.6 432.6,314.7 439.5,314.7 446.4,314.7 453.3,314.7 460.2,314.6 467.1,314.6 474.0,314.5 480.9,314.5 487.8,314.5 494.7,314.5 501.6,314.5 508.5,314.6 515.4,314.6 522.3,314.6 529.2,314.6 536.1,314.6 543.0,314.6 549.9,314.6 556.8,314.6 563.7,314.6 570.6,314.6 577.5,314.6 584.4,314.6 591.3,314.6 598.2,314.6 605.1,314.6 612.0,314.6 618.9,314.6 625.8,314.6 632.7,314.6 639.6,314.6 646.5,314.6 653.4,314.6 660.3,314.6 667.2,314.6 674.1,314.6 681.0,314.6 687.9,314.6 694.8,314.6 701.7,314.6 708.6,314.6 715.5,314.6 722.4,314.6 729.3,314.6 736.2,314.6 743.1,314.6 750.0,314.6" fill="none" stroke="#257de0" stroke-width="2"/>
<line x1="60.0" y1="315.0" x2="60.0" y2="315.0" stroke="#191919"/>
<circle cx="60.0" cy="315.0" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="80.7" y1="315.0" x2="80.7" y2="315.0" stroke="#191919"/>
<circle cx="80.7" cy="315.0" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="101.4" y1="315.0" x2="101.4" y2="315.0" stroke="#191919"/>
<circle cx="101.4" cy="315.0" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="122.1" y1="315.0" x2="122.1" y2="315.0" stroke="#191919"/>
<circle cx="122.1" cy="315.0" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="142.8" y1="284.0" x2="142.8" y2="284.0" stroke="#191919"/>
<circle cx="142.8" cy="284.0" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="163.5" y1="281.0" x2="163.5" y2="281.0" stroke="#191919"/>
<circle cx="163.5" cy="281.0" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="184.2" y1="280.2" x2="184.2" y2="280.2" stroke="#191919"/>
<circle cx="184.2" cy="280.2" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="204.9" y1="335.0" x2="204.9" y2="335.0" stroke="#191919"/>
<circle cx="204.9" cy="335.0" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="225.6" y1="346.5" x2="225.6" y2="346.5" stroke="#191919"/>
<circle cx="225.6" cy="346.5" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="246.3" y1="348.3" x2="246.3" y2="348.3" stroke="#191919"/>
<circle cx="246.3" cy="348.3" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="267.0" y1="346.9" x2="267.0" y2="346.9" stroke="#191919"/>
<circle cx="267.0" cy="346.9" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="287.7" y1="314.2" x2="287.7" y2="314.2" stroke="#191919"/>
<circle cx="287.7" cy="314.2" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="308.4" y1="313.4" x2="308.4" y2="313.4" stroke="#191919"/>
<circle cx="308.4" cy="313.4" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="329.1" y1="314.6" x2="329.1" y2="314.6" stroke="#191919"/>
<circle cx="329.1" cy="314.6" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="349.8" y1="315.3" x2="349.8" y2="315.3" stroke="#191919"/>
<circle cx="349.8" cy="315.3" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="370.5" y1="314.8" x2="370.5" y2="314.8" stroke="#191919"/>
<circle cx="370.5" cy="314.8" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="391.2" y1="314.3" x2="391.2" y2="314.3" stroke="#191919"/>
<circle cx="391.2" cy="314.3" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="411.9" y1="314.4" x2="411.9" y2="314.4" stroke="#191919"/>
<circle cx="411.9" cy="314.4" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="432.6" y1="314.7" x2="432.6" y2="314.7" stroke="#191919"/>
<circle cx="432.6" cy="314.7" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="453.3" y1="314.7" x2="453.3" y2="314.7" stroke="#191919"/>
<circle cx="453.3" cy="314.7" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="474.0" y1="314.5" x2="474.0" y2="314.5" stroke="#191919"/>
<circle cx="474.0" cy="314.5" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="494.7" y1="314.5" x2="494.7" y2="314.5" stroke="#191919"/>
<circle cx="494.7" cy="314.5" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="515.4" y1="314.6" x2="515.4" y2="314.6" stroke="#191919"/>
<circle cx="515.4" cy="314.6" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="536.1" y1="314.6" x2="536.1" y2="314.6" stroke="#191919"/>
<circle cx="536.1" cy="314.6" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="556.8" y1="314.6" x2="556.8" y2="314.6" stroke="#191919"/>
<circle cx="556.8" cy="314.6" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="577.5" y1="314.6" x2="577.5" y2="314.6" stroke="#191919"/>
<circle cx="577.5" cy="314.6" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="598.2" y1="314.6" x2="598.2" y2="314.6" stroke="#191919"/>
<circle cx="598.2" cy="314.6" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="618.9" y1="314.6" x2="618.9" y2="314.6" stroke="#191919"/>
<circle cx="618.9" cy="314.6" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="639.6" y1="314.6" x2="639.6" y2="314.6" stroke="#191919"/>
<circle cx="639.6" cy="314.6" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="660.3" y1="314.6" x2="660.3" y2="314.6" stroke="#191919"/>
<circle cx="660.3" cy="314.6" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="681.0" y1="314.6" x2="681.0" y2="314.6" stroke="#191919"/>
<circle cx="681.0" cy="314.6" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="701.7" y1="314.6" x2="701.7" y2="314.6" stroke="#191919"/>
<circle cx="701.7" cy="314.6" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="722.4" y1="314.6" x2="722.4" y2="314.6" stroke="#191919"/>
<circle cx="722.4" cy="314.6" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="743.1" y1="314.6" x2="743.1" y2="314.6" stroke="#191919"/>
<circle cx="743.1" cy="314.6" r="4" fill="#191919" stroke="#ffffff"/>
<text x="60.0" y="442.0" fill="#191919">Rudder: yaw rate (°/s)</text>
<line x1="60.0" y1="570.0" x2="750.0" y2="570.0" stroke="#e0e0e0"/>
<text x="54.0" y="574.0" text-anchor="end" fill="#666666">-20</text>
<line x1="60.0" y1="540.0" x2="750.0" y2="540.0" stroke="#e0e0e0"/>
<text x="54.0" y="544.0" text-anchor="end" fill="#666666">-10</text>
<line x1="60.0" y1="510.0" x2="750.0" y2="510.0" stroke="#e0e0e0"/>
<text x="54.0" y="514.0" text-anchor="end" fill="#666666">0</text>
<line x1="60.0" y1="480.0" x2="750.0" y2="480.0" stroke="#e0e0e0"/>
<text x="54.0" y="484.0" text-anchor="end" fill="#666666">10</text>
<line x1="60.0" y1="450.0" x2="750.0" y2="450.0" stroke="#e0e0e0"/>
<text x="54.0" y="454.0" text-anchor="end" fill="#666666">20</text>
<text x="60.0" y="586.0" text-anchor="middle" fill="#666666">0</text>
<text x="198.0" y="586.0" text-anchor="middle" fill="#666666">2</text>
<text x="336.0" y="586.0" text-anchor="middle" fill="#666666">4</text>
<text x="474.0" y="586.0" text-anchor="middle" fill="#666666">6</text>
<text x="612.0" y="586.0" text-anchor="middle" fill="#666666">8</text>
<text x="750.0" y="586.0" text-anchor="middle" fill="#666666">10</text>
<line x1="60.0" y1="570.0" x2="750.0" y2="570.0" stroke="#666666"/>
<text x="405.0" y="604.0" text-anchor="middle" fill="#191919">Time (s)</text>
<polyline points="60.0,510.0 66.9,510.0 73.8,510.0 80.7,510.0 87.6,510.0 94.5,510.0 101.4,510.0 108.3,510.0 115.2,510.0 122.1,510.0 129.0,510.0 135.9,529.3 142.8,542.9 149.7,549.4 156.6,549.3 163.5,544.4 170.4,537.0 177.3,529.5 184.2,523.7 191.1,520.7 198.0,521.0 204.9,485.6 211.8,463.7 218.7,456.8 225.6,462.9 232.5,477.7 239.4,496.2 246.3,513.6 253.2,526.3 260.1,532.4 267.0,531.8 273.9,544.9 280.8,548.7 287.7,544.2 294.6,534.1 301.5,521.6 308.4,509.6 315.3,500.4 322.2,495.5 329.1,494.8 336.0,497.6 342.9,502.8 349.8,508.7 356.7,514.0 363.6,517.8 370.5,519.6 377.4,519.5 384.3,517.8 391.2,515.3 398.1,512.6 405.0,510.3 411.9,508.8 418.8,508.2 425.7,508.5 432.6,509.4 439.5,510.7 446.4,511.9 453.3,512.9 460.2,513.5 467.1,513.7 474.0,513.5 480.9,513.0 487.8,512.4 494.7,511.9 501.6,511.5 508.5,511.3 515.4,511.3 522.3,511.4 529.2,511.7 536.1,511.9 543.0,512.2 549.9,512.4 556.8,512.5 563.7,512.5 570.6,512.4 577.5,512.3 584.4,512.2 591.3,512.1 598.2,512.0 605.1,512.0 612.0,512.1 618.9,512.1 625.8,512.2 632.7,512.3 639.6,512.3 646.5,512.4 653.4,512.4 660.3,512.4 667.2,512.4 674.1,512.4 681.0,512.4 687.9,512.4 694.8,512.4 701.7,512.4 708.6,512.4 715.5,512.5 722.4,512.5 729.3,512.5 736.2,512.5 743.1,512.6 750.0,512.6" fill="none" stroke="#257de0" stroke-width="2"/>
<line x1="60.0" y1="510.0" x2="60.0" y2="510.0" stroke="#191919"/>
<circle cx="60.0" cy="510.0" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="80.7" y1="510.0" x2="80.7" y2="510.0" stroke="#191919"/>
<circle cx="80.7" cy="510.0" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="101.4" y1="510.0" x2="101.4" y2="510.0" stroke="#191919"/>
<circle cx="101.4" cy="510.0" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="122.1" y1="510.0" x2="122.1" y2="510.0" stroke="#191919"/>
<circle cx="122.1" cy="510.0" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="142.8" y1="542.9" x2="142.8" y2="542.9" stroke="#191919"/>
<circle cx="142.8" cy="542.9" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="163.5" y1="544.4" x2="163.5" y2="544.4" stroke="#191919"/>
<circle cx="163.5" cy="544.4" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="184.2" y1="523.7" x2="184.2" y2="523.7" stroke="#191919"/>
<circle cx="184.2" cy="523.7" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="204.9" y1="485.6" x2="204.9" y2="485.6" stroke="#191919"/>
<circle cx="204.9" cy="485.6" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="225.6" y1="462.9" x2="225.6" y2="462.9" stroke="#191919"/>
<circle cx="225.6" cy="462.9" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="246.3" y1="513.6" x2="246.3" y2="513.6" stroke="#191919"/>
<circle cx="246.3" cy="513.6" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="267.0" y1="531.8" x2="267.0" y2="531.8" stroke="#191919"/>
<circle cx="267.0" cy="531.8" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="287.7" y1="544.2" x2="287.7" y2="544.2" stroke="#191919"/>
<circle cx="287.7" cy="544.2" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="308.4" y1="509.6" x2="308.4" y2="509.6" stroke="#191919"/>
<circle cx="308.4" cy="509.6" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="329.1" y1="494.8" x2="329.1" y2="494.8" stroke="#191919"/>
<circle cx="329.1" cy="494.8" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="349.8" y1="508.7" x2="349.8" y2="508.7" stroke="#191919"/>
<circle cx="349.8" cy="508.7" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="370.5" y1="519.6" x2="370.5" y2="519.6" stroke="#191919"/>
<circle cx="370.5" cy="519.6" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="391.2" y1="515.3" x2="391.2" y2="515.3" stroke="#191919"/>
<circle cx="391.2" cy="515.3" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="411.9" y1="508.8" x2="411.9" y2="508.8" stroke="#191919"/>
<circle cx="411.9" cy="508.8" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="432.6" y1="509.4" x2="432.6" y2="509.4" stroke="#191919"/>
<circle cx="432.6" cy="509.4" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="453.3" y1="512.9" x2="453.3" y2="512.9" stroke="#191919"/>
<circle cx="453.3" cy="512.9" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="474.0" y1="513.5" x2="474.0" y2="513.5" stroke="#191919"/>
<circle cx="474.0" cy="513.5" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="494.7" y1="511.9" x2="494.7" y2="511.9" stroke="#191919"/>
<circle cx="494.7" cy="511.9" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="515.4" y1="511.3" x2="515.4" y2="511.3" stroke="#191919"/>
<circle cx="515.4" cy="511.3" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="536.1" y1="511.9" x2="536.1" y2="511.9" stroke="#191919"/>
<circle cx="536.1" cy="511.9" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="556.8" y1="512.5" x2="556.8" y2="512.5" stroke="#191919"/>
<circle cx="556.8" cy="512.5" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="577.5" y1="512.3" x2="577.5" y2="512.3" stroke="#191919"/>
<circle cx="577.5" cy="512.3" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="598.2" y1="512.0" x2="598.2" y2="512.0" stroke="#191919"/>
<circle cx="598.2" cy="512.0" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="618.9" y1="512.1" x2="618.9" y2="512.1" stroke="#191919"/>
<circle cx="618.9" cy="512.1" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="639.6" y1="512.3" x2="639.6" y2="512.3" stroke="#191919"/>
<circle cx="639.6" cy="512.3" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="660.3" y1="512.4" x2="660.3" y2="512.4" stroke="#191919"/>
<circle cx="660.3" cy="512.4" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="681.0" y1="512.4" x2="681.0" y2="512.4" stroke="#191919"/>
<circle cx="681.0" cy="512.4" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="701.7" y1="512.4" x2="701.7" y2="512.4" stroke="#191919"/>
<circle cx="701.7" cy="512.4" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="722.4" y1="512.5" x2="722.4" y2="512.5" stroke="#191919"/>
<circle cx="722.4" cy="512.5" r="4" fill="#191919" stroke="#ffffff"/>
<line x1="743.1" y1="512.6" x2="743.1" y2="512.6" stroke="#191919"/>
<circle cx="743.1" cy="512.6" r="4" fill="#191919" stroke="#ffffff"/>
</svg>

Every number is within its limit: Pass.
