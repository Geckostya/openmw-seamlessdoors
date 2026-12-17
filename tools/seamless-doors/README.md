# Seamless doors: test scripts

Windows scripts used while developing seamless doors, to start the game in a given place, look at a doorway,
walk through it and save frames for comparison. They are kept here for whoever picks the work up.

**They need the debug build.** The scripts drive the game through `OPENMW_DOOR_PORTAL_*` environment variables
(scripted poses, teleports, walking, screenshots), which exist only on the
[`seamless-door-portal-debug`](https://github.com/Geckostya/openmw-seamlessdoors/tree/seamless-door-portal-debug) branch. The `seamless-door-portal`
branch had them removed for publishing, so on it the scripts start the game but do nothing else. Check out the
debug branch, copy this folder into it (the debug branch predates it) and build.

## Requirements

- Windows, PowerShell 5 or later.
- A build of the debug branch, by default in `<repo>\MSVC2022_64\RelWithDebInfo` (what `build_openmw.bat` makes).
  Other locations: `-Bin <folder with openmw.exe>`.
- A test config in `testcfg\` next to the scripts (or `-Config <folder>`): an `openmw.cfg` made from
  `testcfg\openmw.cfg.example` and the `settings.cfg` there. The game keeps its saves, log and screenshots in
  `testcfg\data`; your own OpenMW config is not touched.
- Morrowind with Tribunal and Bloodmoon.
- For `make_sheet.py` and `sweep.ps1`: Python 3 with Pillow (`pip install pillow`).

## Scripts

| Script | What it does |
|---|---|
| `build_openmw.bat` | Configures and builds the repository with OpenMW's own CI script (`CI/before_script.msvc.sh`, Visual Studio 2022, RelWithDebInfo), then builds `openmw` and `openmw-launcher`. Logs in `logs\`. |
| `run_auto.ps1` | The main test runner. Starts the game on a hidden Windows desktop of its own (no window over yours, no focus taken, no input sent), lets the game put the player in front of a door, walk, turn and pose by itself, save its own frames as `<Out>_N.jpg` and quit. Safe to run while using the computer. `-Visible` shows the window. |
| `run_test.ps1` | Older runner: starts the game in a normal window, takes a screenshot of the window and can hold W to walk, taking shots on the way. It presses real keys in the window in front: do not use it while someone is at the computer. |
| `sweep.ps1` | Takes 20 fixed views of one doorway (outside, at an angle, in the doorway, inside looking back) through `run_auto.ps1` and joins them into `shots\<Dir>\<Name>_sheet.png`. |
| `test_matrix.ps1` | Runs `run_test.ps1` in several towns by day, at night and in a storm, walking in each time, and prints what the log says about the portal and the walk. |
| `test_door.ps1` | Finds the door the portal picks in a cell from the log, films it from the front with the portal off and on and walks through. Written for an early log format (`outside spot ... facing ...`); needs updating to the current `DoorPortal: showing` line. |
| `make_sheet.py` | `python make_sheet.py <dir> <name>...`: joins a run's frames (`<name>.png` and `<name>_walkN.png`, or `<name>_N.jpg`) into `<name>_sheet.png`, four to a row. |

`testcfg\pos_front.txt` is an example console script for `run_test.ps1 -Script`: it stands the player in front
of Arrille's Tradehouse in Seyda Neen.

## Main parameters of `run_auto.ps1`

| Parameter | Meaning |
|---|---|
| `-Cell` | Cell to start in (`"Seyda Neen"`, `Balmora`, `"Seyda Neen, Arrille's Tradehouse"`). |
| `-Snap N` | Stand 260 units in front of the N-th closest unlocked seamless door, facing it. `-SnapModel velothi`: only doors whose model path contains that. |
| `-Open` | Open the door snapped to. |
| `-WalkStart`, `-WalkFrames` | Walk forward from that frame for that many frames, without input. |
| `-Turn N` | Turn around N frames after each walk through a door (so a walk goes in, out, in again). |
| `-Poses "side across yaw pitch;..."` | Stand in these spots relative to the doorway in turn, from frame 420, 40 frames each (past the doorway's plane the player is carried into the far space). |
| `-ShotStart`, `-ShotEvery`, `-Shots` | Which frames to save; the game quits after the last one. |
| `-Hour`, `-Weather` | Time of day and weather (0 clear .. 5 thunder .. 9 blizzard), without a transition. |
| `-Teleport "x y z yaw"` | Put the player there once the scene has settled. |
| `-Extra "NAME=value,..."` | Any other `OPENMW_DOOR_PORTAL_NAME` variable, e.g. `LINING=0`, `NOFRAME=1`, `BGDEBUG=1`. |
| `-Out` | Frame prefix, default `shots\auto\run`. |
| `-Timeout` | Seconds before the game is stopped if it hasn't quit. |

Frames are counted, not seconds: at a high frame rate a short walk does not reach the door, so give it enough
frames (1500 at about 200 fps).

## Example

```powershell
# Open the closest door in Balmora, walk in, turn round and walk back out, 12 frames, then a contact sheet.
powershell -File run_auto.ps1 -Cell Balmora -Snap 0 -Open -Turn 150 -WalkStart 260 -WalkFrames 900 -Out shots\bal\walk
python make_sheet.py shots\bal walk

# 20 views of one doorway as one sheet.
powershell -File sweep.ps1 -Cell Balmora -Name bal
```
