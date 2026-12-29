# Servo pulse specs

Researched 2026-12-20. "Datasheet" means the manufacturer's sheet. "Secondary"
means retailers or servodatabase.com. "Measured" means our own camera range
test (`servo_range_test.py`).

| Servo | Type | Centre | Rated range → travel | Physical limits (to the end stops) | Notes |
| --- | --- | --- | --- | --- | --- |
| Hitec HS-311 | Analog | 1500 µs (Hitec default) | 1100–1900 µs → 80° (datasheet) | 575–2460 µs → 202° (secondary). **Measured: 540 µs to beyond 2540 µs, ~218°; healthy (backlash ~4°)** | |
| Tower Hobbies TS-53 | Analog (probably) | Probably 1520 µs (unconfirmed) | Not found | Not found | Tower servos were sold as Futaba-compatible; no datasheet found |
| Futaba S9001 | Analog, coreless | 1520 µs (Futaba default; not model-specific) | Not found | Not found | Discontinued |
| Futaba S3151 | Digital | 1520 µs (secondary) | 920–2120 µs → 120° (secondary) | ~750–2250 µs (one forum report). **Measured: 780–2160 µs, ~132° (likely electronic limits); healthy (backlash 3.6°, repeatability 1.3°)** | **4.8 V only**; reviews say 6 V is a problem |
| Futaba S9303 | Analog (secondary) | 1520 µs (Futaba default; not model-specific) | Not found | Not found | Discontinued; no datasheet found. **Faulty (2026-12-29):** didn't move or hold on SER2 under any pulse; plug orientation, power and hold checks all tried |
| Futaba S9252 | Digital, coreless | 1520 µs (secondary) | 1120–1920 µs → 90° (secondary) | Not found | **4.8 V only.** Standard servo, not the 760 µs tail type (that's the S9251/S9256) |
| HPI SX-1 | ? | ? | ? | **Measured: 520–2480 µs, ~210°; healthy (backlash 2.0°, repeatability 2.8°)** | Model still unidentified, but it works at 5 V. An early run looked faulty only because its horn hit the next servo's |
| Hitec HS-65HB | Analog, Karbonite gears | 1500 µs (datasheet) | 1100–1900 µs → 80° (datasheet) | 610–2360 µs → 189° (secondary). **Measured: 610–2360 µs, ~190°; damaged: a missing gear tooth (felt by hand), and motion below ~1100 µs got jerky between runs** | Clockwise from 1500 to 1900 µs. Ours needs a new gear set |
| Hitec HS-81 | Analog | 1500 µs (datasheet) | 1100–1900 µs → 80° (datasheet) | 640–2250 µs → 165° (secondary). **Measured: 750–2300 µs, ~160°; healthy (backlash 1.6°, repeatability 3.4°)** | Clockwise from 1500 to 1900 µs |

## What this means for testing

- **Centre:** Hitec is 1500 µs. Futaba is about 1520 µs, but only secondary
  sources say so, and forums also report 1500 or 1510. 20 µs is about 2°, so
  starting every servo at 1500 µs is fine.
- **Rated range vs physical limits:** the rated range is what a normal radio
  sends. The physical limits are where the gears hit the end stops, measured on
  one sample each, so they vary between units. Find each servo's real limits by
  stepping out slowly, as `servo_range_test.py` does, rather than jumping to the
  published figures.
- **Narrow-band servos:** none of the identified models is a 760 µs tail
  servo. Identify the SX-1 before powering it. If it turns out
  to be one, 1500 µs would drive it hard into its end stop.
- **Voltage:** the S3151 and S9252 are rated for 4.8 V. The Arduino's 5 V is
  fine, but don't use a 6 V pack.

## Sources

- [Hitec HS-311 datasheet](https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/489/HS-311.pdf), [ServoCity HS-311](https://www.servocity.com/hs-311/)
- [Hitec HS-65HB datasheet](https://www.hitecrcd.co.jp/material/spec_sheet/servo/33065.pdf), [ServoCity HS-65HB](https://servocity.com/hs-65hb-servo)
- [Hitec HS-81 spec](https://xcopter.com/download/HS-81_Specification.pdf), [ServoCity HS-81](https://www.servocity.com/hs-81)
- [servodatabase: Futaba S3151](https://servodatabase.com/servo/futaba/s3151), [S9252](https://www.servodatabase.com/servo/futaba/s9252), [S9001](https://servodatabase.com/servo/futaba/s9001), [Tower Hobbies](https://servodatabase.com/servos/tower-hobbies)
- [AMain: Futaba S9252](https://amainhobbies.com/futaba-s9252-digital-all-purpose-servo-futm0222/p23765), [S9256 (760 µs)](https://www.amainhobbies.com/futaba-s9256-digital-helicopter-gyro-servo-gy611-only-futm0226/p12580)
- [RobotShop forum: servo limits](https://community.robotshop.com/forum/t/servo-limits-lets-consolidate-them/16917)
- [servodatabase: Futaba S9303](https://servodatabase.com/servo/futaba/s9303)
- [HPI car servos](https://www.hpiracing.com/en/product-category/ecsv)
