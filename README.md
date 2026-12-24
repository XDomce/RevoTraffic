# RevoTraffic
Draw your own AI lanes, junctions and traffic lights simpler.

> [!WARNING]
> **WORK IN PROGRESS**
>
> This is not finished and not perfect. Expect bugs, odd AI behaviour and changes between versions. Back up your level before you use it.

<img width="954" height="569" alt="image" src="https://github.com/user-attachments/assets/8d38b67b-5c25-435d-ae6c-d4b8b263d283" />
<img width="954" height="516" alt="image" src="https://github.com/user-attachments/assets/2ee4a25d-eded-4001-8b62-07d5640d7be1" />

## What is it for?

Versatility. The aim is one tool for every kind of junction and traffic situation: crossroads, roundabouts, merges, multi-lane roads, turn lanes, equal junctions, junctions with lights made simpler. You draw, set who gives way, and the AI drives it.

## What it can do

- Draw invisible AI roads with one or more lanes; add, split, join and extend them
- Connect any lane to any other lane and set how many cars take that way
- A rule for every connection: yield, stop, right of way or equal junction (give way to the right)
- Yield priority: choose which side road goes first
- Traffic lights with timing, car detection, arrows and a night mode
- Presets for Lithuania, Germany, USA and UK (only the Lithuanian one is tested)
- Poles, trusses and lane signs to hang the lights on
- Lane signs and main road signs made to match your junction
- Lanes that just end: cars find their way to the nearest lane by themselves
- Keep traffic near you, or fill the map with cars up to a frame rate you choose
- Undo / redo and autosave

## Made with AI

I want to be open about this: the code and the traffic light models were made with an AI assistant (Claude). The ideas, the design decisions and the in-game testing are mine. It went through many rounds of testing and fixing, plus hundreds of automated tests and simulated traffic. That does not make it bug free, which is why I need your reports. I also included AI generated animation which shows a clear and visual guide.

## Install

Made for BeamNG.drive 0.41.

All folders below are in your BeamNG user folder: `C:\Users\<name>\AppData\Local\BeamNG\BeamNG.drive\current\`

1. Unzip `RevoTraffic.zip`.
2. Copy:
   - the `revoTraffic` folder from the zip's `lua\ge\extensions` into `current\lua\ge\extensions`
   - the file `revoTraffic.lua` from the zip's `lua\ge\extensions\editor` into `current\lua\ge\extensions\editor`
   - the `art` folder into `current`

   **Be careful to not overwrite existing BeamNG game folders!** If Windows asks, merge the folders.
3. Restart the game, or reload Lua by pressing **Ctrl+L**. The first time, restart, or the traffic light models may not show up.
4. Go into your custom level, press **F11**, then **Window > RevoTraffic**.
5. Draw roads, connect the lanes, set the rules and press **Save**.
6. Spawn traffic. To start the traffic control, run this once per session in the console (`~`), set to **GE - Lua**:

   ```lua
   extensions.load('revoTraffic_director')
   ```

To remove it, delete `lua\ge\extensions\revoTraffic`, `lua\ge\extensions\editor\revoTraffic.lua` and `art\shapes\revoTraffic` from that same folder.

**Download:** [Releases](../../releases)

Every button and setting is explained in the [manual](docs/manual.md).

## Known limits

- AI cars can still get stuck or do something silly in complicated junctions
- The yield and priority signs are only for looks; cars follow the rules you set in the tool
- May conflict with other mods that change traffic AI
- Not tested in multiplayer

## Found a bug?

Reply with your map, what happened, a screenshot or video, and any console lines that start with `revoTraffic`.

## Support

The tool is free. If you like it and want to help, you can donate here: https://ko-fi.com/xdomce

Donating is optional and unlocks nothing extra.
