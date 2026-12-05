# Red auto plan + catapult rework (Dec 5)

## Field facts used (Competition Manual TU12)
- AUTO is 30 s. Points: LEAVE 3, PARK in the LOADING ZONE at the end of auto 5, each HIVE TIP 20.
- Up cell starts with 3 NECTAR, so 3 POLLEN tips it. After a tip the other cell is up and empty: 8 POLLEN to tip it.
- Pollen on our side in auto: 4 preload, 4 in the red GARDEN (bottom-left corner), 4 in the LEFT FLOWER, 4 in the TOP FLOWER. That's 16 total.
- A robot can control at most 4 elements (G407). Stay on columns A-C (G402). Don't catch balls falling out of a tipping hive (G409).
- Hive frame legs on the floor: x 46-48.6, y 50-91.4 (visualizer obstacle). The paths stay left of them.

## The route (`CompAutoRed`, FULL)
| # | Leg | Wait at the end |
|---|---|---|
| 1 | start (56, 9) -> S1 (56.8, 29), shoot preload into the BOTTOM cell: **tip 1** | shot |
| 2 | S1 -> GARDEN (11.3, 11), intake on during the drive | 0.5 s intake |
| 3 | GARDEN -> S2 (57.3, 112.5), one curve around the left side, shoot into the TOP cell | shot |
| 4 | S2 -> LEFT FLOWER (12.2, 48.3) | 0.5 s intake |
| 5 | LEFT FLOWER -> S2, shoot TOP | shot |
| 6 | S2 -> TOP FLOWER (45.7, 129.9) | 0.5 s intake |
| 7 | TOP FLOWER -> S2, shoot TOP: **tip 2** (12 balls aimed at a cell that needs 8) | shot |
| 8 | S2 -> PARK (10.6, 116) | |

Visualizer: open visualizer.pedropathing.com in your Chrome. The route is already loaded there. Or use File > Open on `auto/CompAutoRed.pp`, then press play. It runs in **18.6 s** of driving at your Pedro max speeds. My model (with intake and shot time added) says **~21 s**, so about 9 s of spare time before the 30 s buzzer.

## The math (auto/opt.py)
I tried every order of the 3 pickups (and fewer pickups), with:
- a trapezoid drive model (45 in/s, 45 in/s²) and corridor detours around the frame;
- a 4,000-run Monte Carlo where each ball goes in with probability p.

| Setup | Best order | Expected auto points | Expected tips |
|---|---|---|---|
| Today's catapult (timed, ~70% balls in) | GARDEN, LEFT, TOP | **37.7** | 1.49 |
| New catapult, 80% in | same | **44.0** | 1.80 |
| New catapult, 90% in | same | **47.3** | 1.96 |
| New catapult 90% + partner fires its 4 preload into the top cell after our tip 1 | same | **51.1** | 2.16 |

What actually limits the auto:
- **Time is not the limit.** Even today's route fits (~26 s).
- **The limit is balls and accuracy.** 16 balls can make at most 2 tips alone: 3 for the first, 8 for the second, and the third would need 8 more. So the solo ceiling is 48 pts, and a better catapult is what gets you from ~38 to ~47.
- **A third tip needs the partner.** If the partner fires its 4 preload into the top cell right after our first tip, a third tip becomes possible (60+ pts). Use the start-delay setting to coordinate with them.

The team's RedUpAuto order (GARDEN, LEFT FLOWER, TOP FLOWER) was already the best order. What changes is the time each step takes and the catapult.

## Shot time, before vs after
| | Before | After (ENCODER mode) |
|---|---|---|
| Auto shot | -0.9 for 250 ms, then (CompAutoRed) +0.9 for 200 ms: **~0.45 s standing still** | fire until the release angle (~0.10-0.15 s), then **the robot drives away** while the arm returns (~0.3 s, overlapped) |
| Auto pickup | drive, stop, intake 1500 ms | intake runs during the approach + 500 ms: **~1 s saved each** |
| Teleop shot | gp A (hold), gp A (fire), hold RB to drag the arm down: **3 inputs** | gp2 A once. Auto-return, green light when ready, fire-on-arrival with gp1 Y |
| Release point | wherever the arm is after 0.25 s (changes with battery) | the same arm angle every shot, power scaled by 12.5 V / battery |

Auto total: about 26 s down to about 21 s. The time saved doesn't buy more tips (no balls left). It buys slack for a blocked path and a guaranteed park.

## Things to know
- **RedUpAuto bug (latest commit):** `instant(() -> robot.setCatapultPower(0.8));` after `waitForStart()` builds a command but never schedules it, so it does nothing. After `intake()`, the catapult is left holding at 0.8 through every drive (stall current the whole auto). CompAutoRed doesn't have either problem.
- The hives can be driven UNDER (bottom of hive 30.6 in, legs only on the outside). Going S1 -> S2 straight under the red hive at x ~ 60 is 83 in instead of ~110 in. It's not used, because time isn't the limit and it's riskier with a tipping hive above.
- If the top cell tips early (partner balls), the next up cell is the BOTTOM one again. The auto can't see that (no camera). Check where the balls are going in practice.
