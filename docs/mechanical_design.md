# Mechanical Design and Sizing Calculations

## Concept

The manual wheelchair itself was not redesigned. Instead, an **auxiliary motorized drive platform** is mounted beneath its seat frame. A wooden mounting plate carries the two motors, the battery and the electronics:

- Two MY1016Z geared DC motors, mounted symmetrically, each driving a rear wheel through a chain and sprocket
- Battery placed centrally to keep the centre of gravity balanced
- Encoder discs on the wheel hubs, so measurements are independent of gearbox and chain backlash

![Wooden platform assembly](../images/wooden_platform_assembly.jpg)

Wood was chosen for fast, low-cost iteration while component placement was still changing. An aluminium 6061 chassis is planned as future work.

## Design parameters

| Parameter | Value |
|---|---|
| Total mass (user 65 kg + chair and drive 45 kg) | 110 kg |
| Design incline | 5° |
| Rolling resistance coefficient μ | 0.02 |
| Drive wheel diameter (as built) | 0.56 m |
| Wheel circumference | 1.759 m |
| Encoder resolution | 16 ticks/rev (22.5° per tick, ≈ 110 mm per tick) |
| Mechanical speed limit | 1.0 m/s |

## Driving force on a 5° incline

$$F = m g \sin\theta + \mu m g \cos\theta$$

$$F = 110 \cdot 9.81 \cdot 0.0872 + 0.02 \cdot 110 \cdot 9.81 \cdot 0.9962 \approx 94.1 + 21.5 = 115.6 \ \text{N} \approx 116 \ \text{N}$$

## Torque per motor

The preliminary sizing assumed a wheel radius of r = 0.30 m:

$$T = \frac{F \cdot r}{2} = \frac{116 \cdot 0.30}{2} = 17.4 \ \text{N·m per motor}$$

The as-built wheels are 0.56 m in diameter (r = 0.28 m). The smaller radius lowers the required torque to about 16.2 N·m, so the original sizing stays conservative.

On a flat floor (the main use case), only rolling resistance remains: ≈ 21.5 N, or about 3.2 N·m per motor at r = 0.30 m.

## Motor check

The MY1016Z (250 W, 24 V nominal, gear ratio ≈ 9.78:1) is rated at roughly 19–22 N·m continuous at 24 V, with a stall torque above 33 N·m. In this prototype it runs at 12 V, which mainly lowers the top speed. The documented stall torque at 12 V is about 20 N·m, which covers the 17.4 N·m worst case. The flat-floor demand is far lower.

## Battery runtime

12 V, 24 Ah gel battery with an 80% depth-of-discharge limit:

$$C_{usable} = 24 \cdot 0.80 = 19.2 \ \text{Ah}$$

Assuming a conservative average current of 20 A for both motors in mixed indoor use:

$$t = \frac{19.2}{20} = 0.96 \ \text{h} \approx 57 \ \text{min}$$

The design figure is ≈ 50–55 min, to keep a margin.

## Power cable sizing

The worst-case peak is about 30 A per motor at 12 V:

$$I_{peak} = 2 \cdot 30 = 60 \ \text{A}$$

A 10 mm² PVC-insulated copper conductor in free air at 40 °C is rated for about 65–70 A continuous (IEC 60228). The 50 A fuse is below this limit, so the fuse opens before the cable reaches its thermal limit. The lines are terminated with MC4 connectors and heat-shrink to allow safe, repeated assembly.

## Load test

A 65 kg user sat on the fully assembled platform (110 kg total with electronics, battery and structure), on level ground with the motors disabled. There was no permanent deformation, no cracking and no joint separation. Fastener torque was checked before and after the test.
