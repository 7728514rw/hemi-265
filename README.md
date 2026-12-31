# Hemi 265, Hemi 245, MGB GT 1800, CLK 240 V6 and BA Falcon E-Gas

Engines to look at and listen to: two Australian Chrysler Hemi Sixes (a 265 in E49 Six Pack trim and a standard two-barrel 245), the 1.8 litre four from a 1973 MGB GT, the 2.6 litre V6 from a 2004 Mercedes CLK 240, and the 4.0 litre LPG straight six from a 2003 Ford BA Falcon. C++20, SDL3 and Metal, macOS. One set of code makes all the programs.

`./build.sh --install` builds the 265, copies it to /Applications and opens it. `./build.sh 245 --install` does the same for the 245. `./build.sh black --install` makes "Hemi 265 Black", the same 265 in front of a black wall with yellow stripes, and `./build.sh white --install` makes "Hemi 265 White", in a plain white room with no lettering. `./build.sh mgb --install` makes "MGB GT 1800", `./build.sh clk --install` makes "CLK 240 V6" and `./build.sh ba --install` makes "BA Falcon E-Gas". Needs Xcode and `brew install sdl3`.

**© 2026 Holdfast Maintenance. All rights reserved.** You can look at this code here, but you can't copy, change, share or sell it, or use it in your own work, without written permission. See [LICENSE](LICENSE).

## Using it
- START, then hold the space bar (or drag the throttle).
- Drag to walk round it, scroll to move closer. The sound changes with where you stand.
- Point at a part to see its name.
- Keys: S start/stop, 1 whole, 2 cutaway, 3 moving parts, F full screen.

## How it's put together
- `src/engine_sim.*`: the running engine at 96 kHz. Cylinder pressure, valve flow, combustion, wave action in every pipe, crank speed. The sound is the pressure at the tailpipe, Weber mouths and block. No recordings.
- `src/model.*`: every part of the Hemis, built from code in millimetres. `src/model_mgb.cpp`, `src/model_clk.cpp` and `src/model_ba.cpp` are the other three engines, `src/kit.hpp` holds the parts they share, and `src/mesh.*` is the solid-modelling kit.
- `src/render.*`, `src/shaders.metal`: drawing, including the sawn faces in the cutaway.
- `src/main.cpp`, `src/text.*`: window, dash, camera.

- `src/spec.hpp`: the switch between engines. `either(a, b)` gives `a` in the 265 and `b` in the 245; `per(a, b, c, d, e)` adds the MGB, the CLK and the Falcon. With only four values the Falcon shares the CLK's.
- The V6 rolls 45 degrees on its stand for the cutaway, so the bank being cut stands upright. The saw takes out a wedge with two cuts instead of one.

## Checking it
- Add `-DHEMI245` when compiling a tool to get the 245, `-DENGINE_MGB` for the MGB, `-DENGINE_CLK` for the CLK and `-DENGINE_BA` for the Falcon.
- `tools/listen.cpp` renders the sound to WAV and prints dyno and quarter-mile figures; `tools/spectrum.cpp` measures a WAV.
- `tools/look.cpp` takes pictures from any angle without a window.
- `Hemi265 --selftest` runs the real window and audio silently and reports frame rate and audio load.

## What's real and what's estimated
From published figures: bore, stroke, compression, valve sizes, 18 degree valve splay, port side, firing order, E49-style cam (reproduction grinds), power and torque.
From photos: layout, colours, rear distributor, finned cover, filters.
Estimated: cylinder spacing, rod length, extractor lengths and layout, muffler, gear ratios, and most casting shapes.
The combustion, friction and pipe lengths were tuned so the dyno lands near 302 hp and 320 lb-ft.

### The 245
From the Chrysler Valiant L Series service manual, section 9-3A: bore, stroke, rod length, valve sizes and lift, valve timing, firing order, Carter throat sizes, idle speed, and every torque figure shown on the parts. The torque page, valve timing and engine numbers were checked by eye against the scan.
From published figures: 9.5:1 compression, 185 hp at 4,600 and 240 lb-ft at 2,000 for the two-barrel. (The L Series manual lists 9.0:1 and 7.6:1 for later engines.)
From the manual's photos: layout, steel cover, air cleaner, manifolds.
Estimated: paint colour, casting shapes, pipe lengths and mufflers, gear ratios, car weight.
The dyno lands near 184 hp and 243 lb-ft; its power peak sits about 500 rpm higher than the factory's.

The manual gives 5.75 in (146.05 mm) rods for the 265 as well. The 265 program still uses its original 157 mm estimate.

### The MGB GT 1800
From published figures: bore, stroke, 9.0:1 compression, firing order, twin SU carburettors, 105 lb-ft at 2,500 and about 94 hp at 5,500, tune-up settings, oil quantity, axle ratio, black paint.
Estimated: casting shapes, pipe lengths and silencers, cam curve, fan colour, car weight and drag.
The dyno lands near 106 lb-ft at 3,000 and 96 hp at 5,800, so both peaks sit a little higher in the revs than the factory's.

### The CLK 240 V6
The badge says 240, but the engine is 2,597 cc (M112 E26).
From published figures: bore, stroke, 90 degree angle, three valves and two plugs a cylinder, balance shaft, firing order, 10.5:1 compression, 177 lb-ft at 4,500 and 168 hp at 5,500.
Estimated: casting shapes, runner and pipe lengths, cam curve, chain and belt routes, car weight and drag.
The dyno lands near 179 lb-ft at 4,300 and 170 hp at 5,600.

### The BA Falcon E-Gas
The factory LPG version of the 4.0 Barra. Its dyno card is in Nm and kW, as Ford gave them.
From Ford's 2003 specification sheet: 3,984 cc, 10.7:1 compression, 372 Nm at 3,000, 156 kW at 4,750, automatic ratios, 3.23 axle, weight, 116 litre wagon tank.
From Ford's 2008 Falcon workshop manual (the petrol engine of the same family): bore and stroke, rod length, journals, firing order, valve sizes, lift and cam timing, belt layout, which side things sit on, tightening torques, oil quantity.
Estimated: cylinder spacing, valve angle, casting shapes, how the cam timing moves, runner and pipe lengths, and the shape and position of the gas mixer, converter and hoses. The power steering pump is left off because its position wasn't in the drawings.
The dyno lands near 375 Nm at 3,000 to 3,400 and 156 kW at 4,800. Idle settles near 720 (Ford: 700).
