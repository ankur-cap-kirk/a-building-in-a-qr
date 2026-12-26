# A Building in a QR Code

[![A robot draws an occupancy grid of a real office floor, the grid becomes a QR code, and a lost robot uses the code to find itself](media/real.gif)](https://ankur-cap-kirk.github.io/a-building-in-a-qr/media/real.mp4)

**This QR code is the map of a real office floor, about 40 m long, drawn from a robot's laser scans.** Scan it with a phone, and a web page unpacks the building from the letters in the link. Then you are the robot, lost somewhere inside. Can you find out where? On a computer, click the code.

<a href="https://ankur-cap-kirk.github.io/a-building-in-a-qr/"><img src="media/real_code.png" width="452" alt="A QR code that holds the map of the office floor"></a>

A robot with a laser scanner drives through a building that it has no map of, and draws one. The whole map, in 20 cm squares, fits in the one code. Later it wakes up with no idea where it is. It reads the code, looks around, and lays what it sees over the map. Sometimes one look is enough. If not, it drives on and looks again.

The same code could hang in every room. It does not say where it hangs, so a robot still has to work that out by looking around. But the map is in the code itself, and the robot needs no network to read it.

*The clip (click it for a sharper video) shows the same office floor, at the University of Freiburg, from a [recording](#the-recording) that a robot made in 2003. The first half of its drive makes the map and the code, and in the second half the same robot wakes up lost. The "2 cm" in the last caption is not measured against the truth, but against the same program following the whole drive.*

*White is floor, black is wall or furniture, and grey is unknown. The blue line is the robot's path, the blue area is what its laser sees right now, up to 12 m away, and the faint arrows are places where the lost robot might be.*

It is a small SLAM system (simultaneous localisation and mapping) written from scratch in MATLAB. It was developed in simulated buildings and then run on the recording without changing any of its settings. Only the coarser map in the code came later, so that phones can read it.

## Does it work?

"Typically" means the median. A robot counts as being in the wrong place if it is more than 50 cm or 10° off.

### In the real building

| | |
|---|---|
| Size of the [map of the whole drive](media/real_map.png), which is 202 m long | **0.9 kB**, in a code of 105 by 105 squares. A PNG picture of the same map with one pixel per square takes 1.7 kB |
| Average distance (RMS) between the robot's path and the corrected path that was published with the recording, after laying one over the other as well as possible | **6 cm**, and 17 cm at most. With wheels alone it is 5.4 m |
| Lost robots that became sure where they are within 60 sweeps of the laser, one every 25 cm or 10° of turning. Each half of the drive made a map, and a robot woke up at every sweep of the other half | **730 of 890**, 324 of them at first sight and the last after 15 m |
| How far off they were then, compared with the corrected path | **4 cm** typically. In the wrong place: **2** |

Of the 162 robots that were wrong or never sure, 119 woke up more than 2 m away from where the robot had driven when it drew their map.

The code holds a coarser map than the robot draws, so that phones can read it. With the full map in 10 cm squares, which needs a code of about 160 by 160 squares, 748 robots became sure, 506 of them at first sight, and 6 were wrong. So here the smaller code costs some robots a longer drive and leaves 18 more of them lost, but it misled no more of them. In the two simulated runs below it misled a few more: 2 instead of 0 of 400 after the furniture was replaced, and 11 instead of 7 of 400 with the wrong code.

Nobody measured where the robot really was. The corrected path was worked out from the same laser data with another program, so it is a second opinion and not the truth.

### In simulation

[![The same in a simulated building](media/demo.gif)](https://ankur-cap-kirk.github.io/a-building-in-a-qr/media/demo.mp4)

Here the truth is known. These are 20 random office floors of 900 m² that were never used while writing the program, with 200 lost robots that may drive up to 15 m each.

| | |
|---|---|
| Size of the whole map | **0.60 kB** typically, in a code of 89 by 89 squares, and 0.65 kB at most, in one of 93 by 93. As a PNG picture the typical map would be 1.2 kB |
| Average error (RMS) along the first robot's path, a drive of about 325 m, with both paths starting at the same spot | **3.5 cm** typically, 11 cm in the worst building. With wheels alone it is 5.0 m |
| Lost robots that became sure where they are | **200 of 200**, 167 of them at first sight and the last after 10 m |
| How far off they were then | **4.3 cm** typically. In the wrong place: **0** |
| The same after all the furniture has been replaced | 196 of 200 became sure, 90 of them at first sight and the last after 15 m. **1** was in the wrong place |
| The same with the code of a different building | **4 of 200** became sure. It should be 0 |

An earlier run on 20 other floors came out much the same: 2.2 cm along the path, and 200, 188 and 7 of 200 lost robots sure.

## How it works

1. **Lining up.** The wheels say only roughly where the robot is. To correct that, it slides each laser sweep (one full turn of the scanner, or half a turn in the recording) onto the walls it already knows. For this it remembers every stretch of wall as a stretched blob (a 2-D Gaussian), because sliding sweeps onto the squares of the map itself was several times less accurate in early tests in simulated buildings.
2. **Drawing.** Each laser beam marks the squares it crosses as floor and the square where it ends as wall. That gives an ordinary occupancy grid. It is turned along the walls that the robot sees first, because straight walls take less room in the code than slanted ones.
3. **Squeezing.** Every four squares of 10 cm become one of 20 cm, to keep the code small enough for phones: a wall if any of the four was a wall, and floor only if some of it was seen to be floor. Thin strips of floor are left grey, because they take much room. Then, going through the map square by square, the program guesses each one from five neighbours it has already stored, and an arithmetic coder saves only the surprises. That takes about 2 bits for every 10 squares in the simulated buildings and 4.5 in the real one, and not one square is lost.
4. **The QR code.** It is a web link, and the map is in the letters after the `#`. A browser keeps those to itself and never sends them to the web server. MATLAB can read QR codes but not make them, so [`qrEncode.m`](qrEncode.m) does. It packs the letters almost as tightly as plain bytes by using only signs that both a link and the short alphabet of QR codes allow. [Others](https://github.com/TylusKinas/QRG) use the same trick.
5. **Finding itself.** The lost robot lays everything it has seen since it woke up over the map, turned in steps of 3 degrees. For each step, a Fourier transform tries all positions, 20 cm apart, at once. It says it is sure only when one place fits well, and clearly better than all others. Until then it keeps driving.

## Run it

Make this folder MATLAB's current folder first. Anywhere else, `demo` opens MATLAB's own examples.

```matlab
demo("data/fr079.log.gz", 211)    % the clip of the real building, live
demo                              % a simulated one
demo(12, 3)                       % any other simulated building and lost robot
check                             % tests the main parts in a few seconds
realBuilding                      % the table about the real building and the files for the page, in about 6 minutes
benchmark                         % the table about the simulation, in 6 to 13 minutes
```

You need MATLAB with the Computer Vision Toolbox (only to read QR codes) and the Image Processing Toolbox (only to enlarge and tidy the grid and to measure how far each square is from a wall). The Parallel Computing Toolbox is optional and only speeds up `realBuilding` and `benchmark`, which take several times longer without it. Written and tested in R2025b. The page needs only a browser. If Node.js is installed, `check` also compares the page with MATLAB, square by square.

| File | What it does |
|---|---|
| [`slam.m`](slam.m) | The mapping loop: guess from the wheels, line the sweep up, draw it |
| [`GridMap.m`](GridMap.m) | The map: drawing, squeezing, QR code in and out |
| [`BlobMap.m`](BlobMap.m) | The stretches of wall that the robot lines its sweeps up with |
| [`lostRobot.m`](lostRobot.m) | Finding out where you are with no first guess |
| [`qrEncode.m`](qrEncode.m) | Writes QR codes of every size but one, which some readers get wrong |
| [`index.html`](index.html), [`page.js`](page.js) | The page behind the code: unpacks the map and plays the game, with no libraries |
| [`demo.m`](demo.m) | The whole story in one building, live or as a clip |
| [`realBuilding.m`](realBuilding.m), [`benchmark.m`](benchmark.m) | The tests behind the two tables |
| [`check.m`](check.m), [`check.js`](check.js) | Do the main parts still work? |

The helpers are in the folder [`private`](private). The files above find them there by themselves, but you cannot call them from the Command Window:

| File | What it does |
|---|---|
| [`readLog.m`](private/readLog.m) | Reads the recording of a real robot (a CARMEN log file) |
| [`simBuilding.m`](private/simBuilding.m), [`simDrive.m`](private/simDrive.m) | Random buildings, and robots with a noisy laser and imprecise wheels |
| [`dropRobot.m`](private/dropRobot.m) | The lost robots in both tests |
| [`place.m`](private/place.m), [`seenFrom.m`](private/seenFrom.m) | Move points from the robot's view into the map, and back |

## The page

It is at <https://ankur-cap-kirk.github.io/a-building-in-a-qr/>. GitHub Pages serves it straight from this folder, and there is nothing to build.

The map comes out of the link and from nothing else. What the robot sees in the four places of the game, and the right answers, are in [`media/robots.js`](media/robots.js), worked out beforehand in MATLAB. That file also holds a copy of the letters, for visitors who click the code instead of scanning it. The four places were picked by hand, because most places on this floor look too much alike for a fair puzzle.

To put it at another address, write that into `Page` in [`GridMap.m`](GridMap.m), then run `realBuilding`, `demo("data/fr079.log.gz", 211, "media/real")` and `demo(103, 24, "media/demo")` to make the codes and clips again, and copy `index.html`, `page.js` and the folder `media` there and change the links in this README. Choose an address that will never change, because a printed code cannot be changed either. Up to 120 characters, the code on the page stays as small as it is.

## Limits

- Only one real building has been tried, and only from a recording. The lost robot is the robot that drew the map, a few minutes later or earlier. Another robot, with another laser, sees a building differently. No real one has been tried, and in rough simulations of one on this floor, fewer than half of the lost robots became sure with the small map from the code.
- The simulated buildings have straight walls, no glass and nobody walking around.
- The robots do not choose their own way. In the simulation, a planner that knows every wall chooses their routes: past every room it can get into for the first robot, past three random spots for a lost one.
- The robots read the code from its image file. An iPhone has read it from a screen and opened the map. Other phones, a camera on a robot and a code on paper have not been tried.
- There is no loop closing: the robot never goes back to correct its past path. That was not needed for the 202 m of the recording or for simulated drives of up to 870 m, but it would be for much longer ones.
- Simulated floors of twice the size (1800 m²) take 1.1 to 1.2 kB (8 were tried). One code holds up to 2.8 kB, but the more it holds, the harder it is for a phone to read.

## The recording

It is [`fr079`](https://dspace.mit.edu/handle/1721.1/62290) from the Radish collection of robot recordings at MIT, published by Cyrill Stachniss and free to use (CC0). `data/fr079.log.gz` is the raw log, and `data/fr079-sm.log.gz` is the same log with the corrected path. The log of another robot should work too, if its laser lines start with `FLASER` like these, its laser sees half a turn and does not write a distance below 12 m for a beam that hits nothing, and its map fits into one code: `demo("another.log")`.

## Related work

- [QRmap](https://arxiv.org/abs/2601.11547) puts a floor plan and a guide program into a QR code. The plan is entered by hand and is meant mainly for people.
- [Speed Maps](https://arxiv.org/abs/2111.02659) lets a robot scan a QR code when it enters a building for the first time. That code holds links to the map and the place where it hangs, not the map itself.
- [Hector SLAM](https://github.com/tu-darmstadt-ros-pkg/hector_slam) also lines laser sweeps up with a map as it drives, and does it on the grid itself.
- [IR-MCL](https://github.com/PRBonn/ir-mcl) finds lost robots with a neural network as the map, about 2 MB in size.
