OpenMW: seamless doors
======================

An experimental fork of [OpenMW](https://gitlab.com/OpenMW/openmw) that turns load doors into real doors. An
open door shows the interior or the street behind it, and the player walks through the doorway into it with no
fade and no loading screen.

[![Seamless doors in OpenMW: demo video](https://img.youtube.com/vi/YoHI8yAsMpI/hqdefault.jpg)](https://www.youtube.com/watch?v=YoHI8yAsMpI)

Demo video: https://www.youtube.com/watch?v=YoHI8yAsMpI

The work is on the `seamless-door-portal` branch. It is based on OpenMW `master` at
[`cabdec2`](https://gitlab.com/OpenMW/openmw/-/commit/cabdec2fd45d03ece21e7084e70dd65fd0e7eec1) (December 2026,
after 0.52 RC1). This section describes the fork; the original OpenMW README follows it.

## What the player sees

- A load door opens and shuts like an ordinary hinged door instead of starting a loading screen.
- Through the open doorway you see the other side: from the street, the room with its own lights, items and
  people; from inside, the street with its land, buildings, sky, sun and fog for the current hour and weather.
- Walking through the doorway puts you on the other side with nothing in between; the cell change takes a few
  tens of milliseconds.
- Each doorway has one door. Inside, the street's door is drawn through the doorway as it stands, and opening or
  shutting the room's side works the same door.
- Flat doors (trapdoors and hatches) stay ordinary load doors.

## State

This is a working prototype, not a finished feature, and it has not been proposed upstream.

Checked in the game at various stages of the work, looking and walking both ways: Seyda Neen (Arrille's
Tradehouse), Balmora, Caldera, Pelagiad, Gnisis and Suran, including at night and in bad weather. Sadrith Mora (Telvanni round door) was checked
from outside but not up close. Ald-ruhn's raised Manor District doors show the far side but cannot be walked
through.

Not tested: third-person camera, legacy (fixed-function) lighting, stereo/VR, saving and loading with a doorway
open in many places, mods that add their own doors or scripts on load doors, low-end hardware.

## How it works, and why

**Drawing the far side: a stencil portal in the main camera.** The far cell is built as its own scene graph
(statics, items, lights, idle actors; outdoors, the 3x3 cells around the far door with land and sky), moved so
that its door lies in this door's doorway, and drawn in the same camera pass where a stencil mask marks the
doorway. No second camera and no render-to-texture: the far side gets the scene's own depth, shaders and
resolution, and costs one extra subgraph rather than another frame.

**Lining up the two doors.** The two sides are usually different models facing different local axes. The far
space is turned by the planes of the two door leaves (and by quarter turns that put the arrival spots on the
right side), then shifted so that the gaps in the walls and the floors in front of the doors meet (rays sideways
and down from each door). Lining up only the door models left rooms a quarter turn off and floors 17 units apart.

**One doorway plane.** The plane is the back face of this side's door leaf; the far door's back face is laid on
it. In front of it is the player's space, past it the far space (clipped at the plane). The mask is the shut
door's own mesh squashed flat onto the plane, plus a frame around it close up, where the eye can see past the end
of the walls. When the eye is past the plane, the far space fills the screen and the near space is seen only back
through the door's shape. After the far space, the doorway's depth is written, so near water and transparent
objects stay behind it.

**A lining between the two doorways.** Two doorways rarely have the same outline, and buildings are hollow behind
their doors. The outline of each passage is traced with rays from its axis (the floor, each side up to half the
height, and the top separately, 54 points per side, outliers replaced by the median of their neighbours). The far
space is pushed back by the lining depth and a band of quads joins the two outlines. It is drawn in two halves
that meet mid-passage: the near half with the near side's wall and floor materials and lights, the far half with
the far side's. Its vertex colour is darkened the way models shade their nooks. The outlines sit exactly on the
planes where the two spaces end and begin, with a small polygon offset, to avoid z-fighting. The far space is also
drawn a second time with front faces culled and dimmed, so that a wall seen from behind reads as dark rather than
see-through.

**Light and fog.** The far space is lit and fogged as it is from inside it: an interior's own lights, ambient and
sun colours, or the outdoor sun and fog for the current weather. A cull callback overrides the sun and fog
uniforms for the far subgraph, so there is no colour jump on walking through.

**Doors.** Seamless doors turn about the end of the leaf away from the handle (where a handle can be found) so the
open leaf ends up along the wall instead of edge-on in the doorway. The street side's door is the one door of the
doorway; the room's door stands open and hidden. Only one doorway is open at a time, other seamless doors shut.
Many load doors are one-sided meshes (paper-thin, invisible from behind); the common styles are drawn as the
matching vanilla two-sided door, fitted to the original's size (collision stays the original's).

**Walking through.** In the open doorway, within 64 units of the plane, the player passes through walls (the
building's shell often closes the doorway right behind the door) and is kept within the doorway's width. Crossing
the far end of the lining, the player is moved to the same spot in the far cell, facing the same way, before the
next physics step (as a door activation would), with a short cooldown against bouncing back.

**No hand-made assets.** Everything above is derived from the existing meshes at run time, so it applies to every
door in the game without per-style models or edits to the data files.

## Tried and dropped

- **A box around the door as the mask:** it poked out through the walls next to the door. The door's own mesh is
  used instead.
- **A flat rectangle as the mask up close, drawn without a shader:** the fixed-function projection does not use the
  scene's reversed depth, so it was depth-tested wrongly. Mask quads now go through a shader.
- **Drawing the far space again, nearer the camera, to fill empty pixels in the doorway:** it hid the gaps but
  showed the wrong geometry; replaced by the single doorway plane.
- **A dark plane with a door-shaped hole where rays found the far walls:** it closed the gap in Balmora but in
  Caldera the rays hit an awning far out and the doorway became a black tunnel.
- **A flat end of the wall where the doorways differ** (with the wall's texture at a guessed scale): a rounded
  reveal looked like a step. Still available with a lining depth of 0.
- **Tracing the outline with rays all round from one point:** it cut off the corners at the floor (black
  triangles). The floor, sides and top are traced separately now.
- **The near side's materials over the whole lining:** seen from the street, street stone ran into the room. The
  lining is now split into a near and a far half.
- **An unshaded (white) lining:** it stood out as a pale band.
- **A flat colour instead of the sky through the doorway:** replaced by the real sky, turned with the far space.

## Known problems

- The lining's materials are taken from the wall and floor beside the door; they may not match the actual reveal,
  and the shade (0.35) was chosen by eye.
- Z-fighting and seams are easiest to see in motion; a thin dark line can show at the far arch where the dark
  backs pass, and a dark band beside the doorway at very steep angles where the far space has no wall (Gnisis
  cave).
- Where two doors disagree slightly in position (Sadrith Mora: about 5 units along the normal), there is a small
  step on walking through.
- One-sided door models outside the swapped styles stay paper-thin when open. The handle side, and so the hinge,
  is a guess on doors with painted handles.
- Only the closest seamless door within 2048 units gets a portal, and its far space is built synchronously the
  first time, which can hitch.
- Actors behind the door are drawn standing idle: no AI, physics or movement until the player is on their side.
- Followers do not come along through a seamless doorway.
- Water in the far space is not drawn through the doorway.
- Raised doors (Ald-ruhn's Manor District) cannot be walked through.
- Scripts and mods that expect a loading screen or a cell change at the moment a load door is activated may
  behave differently: the cell change now happens when the player walks through. Untested.

## Settings

In `settings.cfg`, section `[Game]`:

| Setting | Default | Meaning |
|---|---|---|
| `seamless doors` | `true` | Turn the feature on or off. Off, load doors work as in vanilla OpenMW. |
| `seamless door model swaps` | `true` | Draw one-sided load door models as the matching two-sided vanilla doors. |
| `seamless door lining depth` | `16.0` | Depth of the lining between the two doorways (0 to 128; 0: no lining, a flat wall end). |
| `seamless door lining shade` | `0.35` | Vertex colour shade of the lining (0 black, 1 unshaded). |

## Building

Build it like OpenMW itself: see the [OpenMW build instructions](https://wiki.openmw.org/index.php?title=Development_Environment_Setup).
Check out the `seamless-door-portal` branch. Most of the code is in `apps/openmw/mwrender/doorportal.cpp` and
`apps/openmw/mwworld/scene.cpp`.

## Test scripts

The Windows scripts used to test this (starting the game at a door, walking through on their own, saving frames
and contact sheets, on a hidden desktop) are in [`tools/seamless-doors`](tools/seamless-doors/README.md). They
drive the game through debug environment variables that exist only on the
[`seamless-door-portal-debug`](https://github.com/Geckostya/openmw-seamlessdoors/tree/seamless-door-portal-debug)
branch: the same work before those were removed.

## Credits

Some ideas come from [SeamlessSkyrim](https://github.com/OneManMonkeySquad/SeamlessSkyrim): drawing only the near
side's door, keeping hatches as load doors, and lighting the street seen through a doorway with the outdoor sun.

---

*Original OpenMW README follows.*

OpenMW
======

OpenMW is an open-source open-world RPG game engine that supports playing Morrowind by Bethesda Softworks. You need to own the game for OpenMW to play Morrowind.

OpenMW also comes with OpenMW-CS, a replacement for Bethesda's Construction Set.

* Version: 0.53.0
* License: GPLv3 (see [LICENSE](https://gitlab.com/OpenMW/openmw/-/raw/master/LICENSE) for more information)
* Website: https://www.openmw.org
* IRC: [#openmw on irc.libera.chat](https://web.libera.chat/#openmw)
* Discord: [official server](https://discord.com/servers/openmw-260439894298460160)
* Matrix #openmw-space:openmw.org
* _Note_: IRC, Discord, and Matrix are bridged to each other.

Font Licenses:
* DejaVuLGCSansMono.ttf: custom (see [files/data/fonts/DejaVuFontLicense.txt](https://gitlab.com/OpenMW/openmw/-/raw/master/files/data/fonts/DejaVuFontLicense.txt) for more information)
* DemonicLetters.ttf: SIL Open Font License (see [files/data/fonts/DemonicLettersFontLicense.txt](https://gitlab.com/OpenMW/openmw/-/raw/master/files/data/fonts/DemonicLettersFontLicense.txt) for more information)
* MysticCards.ttf: SIL Open Font License (see [files/data/fonts/MysticCardsFontLicense.txt](https://gitlab.com/OpenMW/openmw/-/raw/master/files/data/fonts/MysticCardsFontLicense.txt) for more information)

Current Status
--------------

The main quests in Morrowind, Tribunal and Bloodmoon are all completable. Some issues with side quests are to be expected (but rare). Check the [bug tracker](https://gitlab.com/OpenMW/openmw/-/issues/?milestone_title=openmw-1.0) for a list of issues we need to resolve before the "1.0" release. Even before the "1.0" release, however, OpenMW boasts some new [features](https://wiki.openmw.org/index.php?title=Features), such as improved graphics and user interfaces.

Pre-existing modifications created for the original Morrowind engine can be hit-and-miss. The OpenMW script compiler performs more thorough error-checking than Morrowind does, meaning that a mod created for Morrowind may not necessarily run in OpenMW. Some mods also rely on quirky behaviour or engine bugs in order to work. We are considering such compatibility issues on a case-by-case basis - in some cases adding a workaround to OpenMW may be feasible, in other cases fixing the mod will be the only option. If you know of any mods that work or don't work, feel free to add them to the [Mod status](https://wiki.openmw.org/index.php?title=Mod_status) wiki page.

Platform Support
------------------

The officially supported platforms at this time are:

- Windows 10 or later
- macOS 14.8 or later
- Linux

We do not support 32-bit platforms.

We welcome efforts to add more supported platforms!

Getting Started
---------------

* [Installation instructions](https://openmw.readthedocs.io/en/latest/manuals/installation/index.html)
* [Build from source](https://wiki.openmw.org/index.php?title=Development_Environment_Setup)
* [Report a bug](https://gitlab.com/OpenMW/openmw/issues) - read the [guidelines](https://wiki.openmw.org/index.php?title=Bug_Reporting_Guidelines) before submitting your first bug!
* [Known issues](https://gitlab.com/OpenMW/openmw/issues?label_name%5B%5D=Bug)

Contributing
---------

Not sure what to do with all your free time? OpenMW is always looking for new contributions. [See here for how to contribute.](./CONTRIBUTING.md)

The data path
-------------

The data path tells OpenMW where to find your Morrowind files. If you run the launcher, OpenMW should be able to pick up the location of these files on its own, if both Morrowind and OpenMW are installed properly (installing Morrowind under WINE is considered a proper install).

Command line options
--------------------

    Syntax: openmw <options>
    Allowed options:
      --config arg                          additional config directories
      --replace arg                         settings where the values from the
                                            current source should replace those
                                            from lower-priority sources instead of
                                            being appended
      --user-data arg                       set user data directory (used for
                                            saves, screenshots, etc)
      --resources arg (=resources)          set resources directory
      --help                                print help message
      --version                             print version information and quit
      --data arg (=data)                    set data directories (later directories
                                            have higher priority)
      --data-local arg                      set local data directory (highest
                                            priority)
      --fallback-archive arg (=fallback-archive)
                                            set fallback BSA archives (later
                                            archives have higher priority)
      --start arg                           set initial cell
      --content arg                         content file(s): esm/esp, or
                                            omwgame/omwaddon/omwscripts
      --groundcover arg                     groundcover content file(s): esm/esp,
                                            or omwgame/omwaddon
      --no-sound [=arg(=1)] (=0)            disable all sounds
      --script-all [=arg(=1)] (=0)          compile all scripts (excluding dialogue
                                            scripts) at startup
      --script-all-dialogue [=arg(=1)] (=0) compile all dialogue scripts at startup
      --script-console [=arg(=1)] (=0)      enable console-only script
                                            functionality
      --script-run arg                      select a file containing a list of
                                            console commands that is executed on
                                            startup
      --script-warn [=arg(=1)] (=1)         handling of warnings when compiling
                                            scripts
                                            0 - ignore warnings
                                            1 - show warnings but consider script as
                                            correctly compiled anyway
                                            2 - treat warnings as errors
      --load-savegame arg                   load a save game file on game startup
                                            (specify an absolute filename or a
                                            filename relative to the current
                                            working directory)
      --skip-menu [=arg(=1)] (=0)           skip main menu on game startup
      --new-game [=arg(=1)] (=0)            run new game sequence (ignored if
                                            skip-menu=0)
      --encoding arg (=win1252)             Character encoding used in OpenMW game
                                            messages:

                                            win1250 - Central and Eastern European
                                            such as Polish, Czech, Slovak,
                                            Hungarian, Slovene, Bosnian, Croatian,
                                            Serbian (Latin script), Romanian and
                                            Albanian languages

                                            win1251 - Cyrillic alphabet such as
                                            Russian, Bulgarian, Serbian Cyrillic
                                            and other languages

                                            win1252 - Western European (Latin)
                                            alphabet, used by default
      --fallback arg                        fallback values
      --no-grab [=arg(=1)] (=0)             Don't grab mouse cursor
      --export-fonts [=arg(=1)] (=0)        Export Morrowind .fnt fonts to PNG
                                            image and XML file in current directory
      --activate-dist arg (=-1)             activation distance override
      --random-seed arg (=<impl defined>)   seed value for random number generator
