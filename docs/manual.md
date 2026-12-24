# RevoTraffic manual

Draw invisible multi-lane AI roads in the World Editor, join them with
connectors that carry yield/stop/right-of-way rules, add traffic lights,
and let AI traffic obey them.

## Install
**Method 1: straight into the user folder** (use this one if the `mods/` folder does not work for you)
1. Open `RevoTraffic.zip`. It holds `lua/`, `art/` and `scripts/` (`scripts/` is only for the `mods/` folder).
2. Copy `lua/` and `art/` straight into the BeamNG user folder,
   `C:\Users\<name>\AppData\Local\BeamNG\BeamNG.drive\current\`, merging them with the folders already there.
   Afterwards these exist:
   - `current\lua\ge\extensions\revoTraffic\` (the modules)
   - `current\lua\ge\extensions\editor\revoTraffic.lua` (the editor window)
   - `current\art\shapes\revoTraffic\` (the traffic light models)
3. If they exist, delete the old version's files: the folder `current\lua\ge\extensions\aiLanes\` and the file
   `current\lua\ge\extensions\editor\aiLaneEditor.lua`.
4. Restart the game fully.

**Method 2: mods folder** (the way the BeamNG repository needs; not tried in the game yet). Remove the files of method 1 first, or the old
copy hides the new one. Put `RevoTraffic.zip` unopened into `<user folder>/mods/`, then restart the game.
`scripts/revoTraffic/modScript.lua` in the zip starts it by itself.

**Method 3: unpacked mod.** Unzip `RevoTraffic.zip` to `<user folder>/mods/unpacked/RevoTraffic/`
(so that `mods/unpacked/RevoTraffic/lua/` and `mods/unpacked/RevoTraffic/art/` exist), then restart the game.

## Editor
- Open the World Editor with **F11**, then **Window → RevoTraffic**.
- If "RevoTraffic" isn't in the menu, run `extensions.load('editor_revoTraffic')` in the GE Lua console.
- The window has three tabs: **Roads**, **Lights** and **Priority**. The overlay shows roads and lights in both; each tab's
  tools work only while that tab is open.

### Roads tab
- Tools: **Draw road** (click points, then press **Finish drawing**; right mouse only moves the camera),
  **Select**, **Add lane**, **Split lane**, **Connect lanes**, **Join roads**.
- **Add lane**: click a lane where the new one starts, then where it ends. Click the left half of the lane for a lane on
  its left, the right half for one on its right (on a two-way road there is no room on the oncoming side, so it goes to
  the other side). It branches out of the lane you clicked and joins it again at the end, both with *right of way*, so
  nobody stops for it. About half of the cars use it; change that with the probability of the connector where it starts.
- **Hide roads / Show roads** (top of the window): the blue drawing only; traffic keeps using the roads. It also hides by itself while no
  RevoTraffic tool is in use (tick box). Never drawn farther than 300 m from the camera (slider 50-300); arrows, centre lines, points and
  labels only within 120 m.
- **Undo / Redo** (top of the window, all tabs): the last 50 edits of roads, lanes, connectors, rules, lights and Flows. While you draw a
  road, Undo takes back its last point. The buttons only; Ctrl+Z belongs to the World Editor.
- **Split the road here**: with **Edit points** click the road where the cut should be (that adds a point), or select a point, then press
  the button. All lanes are cut there; traffic drives on across the cut. **Join roads** puts them together again.
- **Join roads**: click near the end of one road, then near the end of another; they become one road with the first one's
  name, direction and width. Side roads, added lanes and speeds stay where they were. If one has more lanes, those
  become added lanes on that part. A one-way and a two-way road can't be joined. There is no undo, so save a copy first if unsure.
- **Where road ends meet**: two ends that touch (1 m or less apart, or their lanes are) let traffic drive straight on, without giving way; a lane
  too many merges and gives way. Ends that are near but do not touch are not connected. The highlight while you drag shows when they touch. With three
  or more road ends at one point it is a junction with the usual rules, and a rule you pick for a road end always counts. Use **Connect lanes** to
  connect anything by hand. **Update road ends** (Roads tab) applies this to a map made with an older version.
- **Edit points** tool: click a road to add a point there and drag it into place; drag any point to move it; Delete removes the selected point.
- **Extend from start / Extend from end** (road panel, or **Extend from this end** with an end point selected): click new points, then **Finish drawing**. Connectors, added lanes and speed sections along the road stay where they were; the new end connects to roads it meets.
- Road settings: lanes, width, speed, end/start rules, reverse, closed (roundabout), no-lane-change range.
- Connector settings: rule, probability, swap priority, delete. A deleted automatic connector stays deleted.
  Click a selected connector to add a shape point; drag it to bend the connector.
- Colors: yellow = yield, red = stop, green = right of way, purple = equal junction. The rule buttons use the same colours.
  - The last 6 m of a lane before a connector is tinted in that connector's colour, or white when a traffic light controls it.
  - Where side connectors join or cross the main road, that part of the main road is tinted green.
  - A connector's yield priority shows as a number box above its % label.
- Your work is **saved automatically** a few seconds after each change, and when the level or the editor closes, to
  `levels/<level>/revoTraffic.json` in the user folder. The status line shows `Autosaved to …` or the error.
- **Save** writes the same file right away, reloads the traffic director and exports invisible AI roads that stock traffic can use.
  A level with only an old `aiLaneNetwork.json` still loads; it is saved under the new name.

### Priority tab: yield priority and equal junctions

- **Rules a connector can have:**
  - **Yield**, **Stop** and **Right of way** (the main road).
  - **Equal junction** (*lygiavertė sankryža*): give way to the right, and a car turning left gives way to oncoming traffic. An equal-junction connector goes before yield or stop connectors and gives way to the main road. It is drawn in purple.
    Choosing it for a connector sets every connector that crosses there (not those with traffic lights), and lanes that run
    straight through the junction follow the right-hand rule too, shown in purple.
- **Yield priority** is a number per side connector (yield, stop or equal junction). Set it with **−** / **+** in the Priority tab, which lists every side connector, or in the connector panel.
  - When two crossing or merging side connectors both have a number, the **lower number goes first** and never gives way to the higher one.
  - Both still give way to the main road.
  - `0` means off: the normal rules decide.
  - Example: main road (Right of way), lane A = 1, lane B = 2. A yields to the main road only; B yields to the main road and to A.
  - The number shows next to the % label as `P1`, `P2`, ….
- **Swap priority** on a connector (per pair) overrides the numbers for that pair.

### Lights tab: workflow
The tab has three parts: tools and the current selection, a **list of everything** (junction > Flow > light), and the
settings of whatever you click in that list or in the world. The list shows what is still **to do** for each junction and,
while the director runs, which light each Flow shows now.

1. **Lanes end before the stop line.** In the Roads tab, let the approach lanes end where cars should stop,
   and join them across the junction with connectors. The lights control those connectors.
2. **Place light** puts a signal head over the road, facing the nearest lane's traffic. **Place truss/pole/sign** places the rest (see below).
3. **Select** a light by clicking the light itself; Ctrl+click picks several.
   - Drag moves it level from where you grabbed it (all selected lights move together); **Shift+drag** changes the height;
     **Esc** while dragging puts it back; **Undo** (top of the window) afterwards.
   - A press shorter than a few pixels only selects. **Lock positions** makes every click select only.
   - *Position*: Left / Right / Closer / Away / Up / Down buttons (5 cm, 25 cm or 1 m), exact height, heading, snap over lane end.
4. **New junction from these** makes a junction of the selected lights. It has a mode
   (Normal = detector-actuated, Fixed = fixed green times, Flashing amber, Off), *Timing* with presets, and *Night*.
5. **Flows** are the lights that are green together; they take turns from top to bottom (Earlier / Later).
   - **+ New Flow** under the junction makes an empty one. Select lights in the world (Ctrl+click: several) and press
     **Add to flow** next to the Flow's name. Lights on the same connector come along.
   - A light can be in **several Flows**: add it to each. It is green in all of them, and stays green when one follows the other.
     The list says *also in Flow B*; **Take out** takes it out of that one Flow only.
   - Click a Flow's name to open it: it lists only its own lights, each with **Take out**. In the world its lights and connectors
     turn green and the junction's others red. Click the name again to close it.
   - Click a light in that list to select it. Every selected light has a white bubble around it in the world.
   - An arrow box comes along with its light, unless it already has a Flow of its own.
   **Hide** / **Show** (and *Hide all* / *Show all*) closes a junction in the list and on the screen, where only its name
   stays in the middle. **Show lights within** sets from how far lights, lines and names are drawn (junction names: twice as far).
6. **Link.** Click a light (Ctrl+click: several), then the connector. With lights already selected, **Link to a connector** uses them all.
   - A connector can have several lights (near and far side). They join the same junction and Flows and stay together
     when you change the Flow of one of them.
   - **Unlink:** the tool next to Link. Click a connector and all its lights come off; for one light only, click the light first.
     **Unlink from all connectors** frees the selected lights; a connector's own panel (Roads tab) has **Unlink traffic lights**.
     The connector then follows its own rule again.
   - Lights and their connectors are joined by white beams. Hold Ctrl to link more connectors in a row.
7. **Save.** Saving also reloads the traffic director, so cars and lights use what you saved. Lamp changes show
   live in the overlay while the director runs.

### Truss, step by step
1. **Place truss/pole/sign → Truss**, then click at the roadside: post 1 stands there.
2. **Duplicate**: post 2 stands level with it, across the road. **Left / Right** (as you look at it) changes the distance; or drag it.
   *Foot lower / higher* fits its foot to uneven ground without changing the top.
3. **Turn around post 1** swings post 2 around post 1. Post 1 stays where it is.
4. **Height − / +** raises or lowers everything together, also after connecting.
5. **Connect** puts the beam between the two tops; **Disconnect** takes it away.

The steps use the *Move by* size (5 cm, 25 cm, 1 m). Lights are separate from the truss: move them yourself, or select them and press
**Line up on the truss** (again after changing the height).

### Bent poles
**Place truss/pole/sign → Bent pole** is the same tool with round poles that bend over the road (or switch *Design* on a placed truss).
**Arm Shorter / Longer** sets how far it reaches. **Duplicate** adds the pole across the road, facing the first; **Connect** joins both
arms into one beam. **Line up on the truss** also works on a single bent pole.

### Priority signs
**Place truss/pole/sign → Priority sign**: click at the foot of a pole and it hangs on the pole's front; click elsewhere and it stands free.
Move it with the buttons or drag it; switch between *Priority road* and *Yield*. They are looks only: the cars follow the Priority tab.

**Main road tables** (the white plate that shows where the main road goes): select the sign, press **+ Main road table**, choose how the main
road runs (thick line) and press **Rotate** for each quarter turn clockwise. Add as many as you like; **Delete table** removes one.

### Blue lane signs
- On a light: **Blue lane sign → Show the blue lane sign**, choose the arrow (it starts at the left of the light), and move it Left / Right / Out / In / Up / Down. It moves with the light.
- Trusses, poles and signs follow the ground when you drag them (Shift = only the height). Lost one? Select it in the list, then **Put on the ground** or **Bring here**.
- On its own: **Place truss/pole/sign → Blue lane sign**.

### Lane signs made from your connectors
1. Connect the lanes first (Roads tab): the arrows come from the connectors.
2. Lights tab → **Suggest lane signs**, then click the road before the junction, where the sign should stand. One board for all lanes of that
   direction appears at the roadside, facing the traffic. Ctrl+click a road beside it to add its lanes to the same board.
3. **Show it as**: *Board on a post*, *Board over the road* or *A sign over each lane*. The last two hang on a truss or bent pole that is already
   there (within 15 m), else a bent pole is put up. Switching replaces what the tool made, never your own trusses. Clicking the same road again moves the sign.
- Connectors under 5 % are left out: they are for rare rule breakers, not for a sign. A U-turn counts as a turn to its side.
- Change the arrow of any lane in the panel. A lane without a connector gets *Straight* and the window says so.
- If you change the connectors later, a light warning names the sign; **Match the lanes** corrects it. Signs whose arrows you chose yourself are left alone.
- A lane that starts here: choose **New lane left / right** for the lane it splits from. It adds the second arrow itself, so do not add that lane too.
- By hand: **Place truss/pole/sign → Lane board**, then **+ Lane / - Lane** and an arrow for each lane.

### Night rules
- The night schedule (default 23:00–05:00 game time) and the `Flashing amber` / `Off` modes turn the lights
  into give-way rules: tick `Main road` on the Flows of the main road; their connectors get right of way, and
  side roads get `Yield` or `Stop` (`Side roads`). With no main road chosen, every linked connector yields.
- `Preview night rules` colours the group's connectors with the rules they get at night.
- Lit lamps always glow: more by day (7:00-19:00 game time), less at night.

### Presets
Lithuania (default): red+amber 2 s, amber 3 s, flashing green 3 s at 1 Hz, all-red 2 s, min green 7 s,
max green 40 s, gap 3 s. Germany: red+amber 1 s, no flashing green. USA: no red+amber, amber 4 s, all-red
1.5 s, near-side turn on red after a stop. UK: red+amber 2 s, no flashing green. A preset changes only the
values it names; everything stays editable.

## Traffic
- Start the director once per game session with `extensions.load('revoTraffic_director')`. It then stays loaded and
  picks up the saved network of every level you load.
- Opening the World Editor starts the director too, and puts back the invisible AI roads, which are not part of the level file.
- Speed limits are a target: each car drifts a little under and over the limit, rolling off the gas above it instead of braking.
- Spawn cars from the editor window ("Spawn cars").
- **More traffic near you** (Roads tab):
  - **Keep traffic near me**: a car that is far away and out of sight starts again on a road within the chosen distance, mostly driving
    towards you. Roundabouts and the roads into and out of them come first. Ahead of the camera cars appear at least 150 m away, elsewhere
    60 m (less when the distance is set small). Racers, wrecks and police on their way are left alone, and so are cars of the game's own traffic.
  - **Lanes that just end** (no connector): cars drive on by themselves to the nearest lane, at most 80 m away: they turn round onto the other side
    of the road, or go over to another road and give way there. Worked out when the level loads and after *Save*; walls, holes and steep ground are
    avoided. Only where there is no way does a car start again elsewhere. To decide it yourself, add a connector.
  - **Fill**: adds one car every 2 s up to **Cars**, and stops when the frame rate drops under **Stop under (fps)**. If it stays too low, cars
    you do not see are removed again, down to half. Press **Fill** again to try for more. Each new car can cause a short hitch while it loads.
  - **Simple cars (lighter)**: new cars use the game's own low-detail traffic model. Cars that are already there stay as they are.
- Stock traffic on these roads is taken over automatically.
- Your car always counts in the rules. A parked player inside a junction blocks AI; after 20 s, AI creeps past.
- Turning the director off (`revoTraffic_director.setEnabled(false)`) hands cars back to normal traffic.

## Reporting problems
- Copy the console lines starting with `revoTraffic` and send them.
- For more detail, run `revoTraffic_director.debug = true` in the GE Lua console: every path and respawn sent
  to a car is logged. `revoTraffic_director.debug = false` turns it off.
