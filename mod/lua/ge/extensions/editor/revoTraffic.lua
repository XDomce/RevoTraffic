-- RevoTraffic: World Editor window (Roads / Lights tabs), edit mode and overlay drawing.
-- Thin glue: all logic lives in revoTraffic/editorModel + lightsEditorModel (state, picking, actions) and
-- revoTraffic/overlay + lightsOverlay (what to draw). This file only talks to the engine: editor API, imgui,
-- mouse ray, debugDrawer, the lights runtime and the traffic director.
--
-- Lights edits and the runtime: every edit of heads, props, groups, Flows or links calls
-- lightsRuntime.rebuild(model.net, id) (id nil for edits that spawn nothing), once the mouse button is up.
-- From then on the runtime ticks the editor's network, so edits show at once. Autosave writes only
-- the file; Save also calls revoTraffic_director.reload(), which loads it again: director and runtime share one network again.
local M = {}
local imgui = ui_imgui

local network = require('revoTraffic/network')
local connectors = require('revoTraffic/connectors')
local storage = require('revoTraffic/storage')
local overlay = require('revoTraffic/overlay')
local editorModel = require('revoTraffic/editorModel')
local history = require('revoTraffic/history')
local lights = require('revoTraffic/lights')
local lem = require('revoTraffic/lightsEditorModel')
local lightsOverlay = require('revoTraffic/lightsOverlay')
local lightsRuntime = require('revoTraffic/lightsRuntime')

local WIN = 'revoTraffic'
local EDIT_MODE = 'revoTrafficEdit'
local TOOL_LABELS = { draw = 'Draw road', select = 'Select', reshape = 'Edit points', addLane = 'Add lane', split = 'Split lane',
  connect = 'Connect lanes', joinRoads = 'Join roads' }
local RULES = { { 'yield', 'Yield' }, { 'stop', 'Stop' }, { 'rightOfWay', 'Right of way' },
  { 'equal', 'Equal junction' }, { nil, 'None' } } -- equal junction = lygiaverte sankryza (right-hand rule)
local LIGHT_TOOL_LABELS = { placeHead = 'Place light', placeProp = 'Place truss/pole/sign', suggestSigns = 'Suggest lane signs', selectLight = 'Select',
  link = 'Link', unlink = 'Unlink' }
local HEAD_KINDS = { { 'vehicle', 'Vehicle' }, { 'pedestrian', 'Pedestrian' }, { 'bicycle', 'Bicycle' },
  { 'arrowOnly', 'Arrow only' } }
local LENS_SYMBOLS = { { 'plain', 'Plain' }, { 'left', 'Left' }, { 'straight', 'Straight' }, { 'right', 'Right' },
  { 'straightLeft', 'Straight+left' }, { 'straightRight', 'Straight+right' } }
local LENS_NAMES = { 'Red', 'Amber', 'Green' }
local PROP_KINDS = { { 'truss', 'Truss' }, { 'bentPole', 'Bent pole' }, { 'sign', 'Blue lane sign' }, { 'laneBoard', 'Lane board' }, { 'prioritySign', 'Priority sign' },
  { 'pole', 'Pole' }, { 'arm', 'Arm' }, { 'gantry', 'Gantry' } }
local PROP_NAMES = {}
for _, k in ipairs(PROP_KINDS) do PROP_NAMES[k[1]] = k[2] end
local PRIORITY_SIGNS = { { 'priority', 'Priority road' }, { 'yield', 'Yield' } }
local function propName(p)
  local pri = p.arrow == 'priority' or p.arrow == 'yield'
  local key = p.design == 'bent' and 'bentPole' or p.kind == 'sign' and (p.lanes and 'laneBoard' or pri and 'prioritySign') or p.kind
  return PROP_NAMES[key] or key
end
local SIGN_ARROWS = { { 'straight', 'Straight' }, { 'left', 'Left' }, { 'right', 'Right' },
  { 'straightLeft', 'Straight+left' }, { 'straightRight', 'Straight+right' },
  { 'leftRight', 'Left+right' }, { 'allWays', 'All three' } }
local BOARD_ARROWS = { { 'newLeft', 'New lane left' }, { 'newRight', 'New lane right' } }
for i, a in ipairs(SIGN_ARROWS) do table.insert(BOARD_ARROWS, i, a) end
local TABLE_ROADS = { { 'turn', 'Turns' }, { 'straight', 'Goes straight' }, { 'sideAhead', 'T: turns, side road ahead' },
  { 'sideRight', 'T: turns, side road opposite' }, { 'sideLeft', 'T: goes straight' } }
local SIGN_STYLES = { { 'pole', 'Board on a post' }, { 'hang', 'Board over the road' }, { 'each', 'A sign over each lane' } }
local MODES = { { 'normal', 'Normal' }, { 'fixed', 'Fixed' }, { 'flash', 'Flashing amber' }, { 'off', 'Off' } }
local PRESETS = { { 'LT', 'Lithuania' }, { 'DE', 'Germany' }, { 'US', 'USA' }, { 'UK', 'UK' } }
local SIDE_RULES = { { 'yield', 'Yield' }, { 'stop', 'Stop' } }
local TIMINGS = { { 'redAmberS', 'Red+amber (s)', 0, 5 }, { 'amberS', 'Amber (s)', 0, 8 },
  { 'flashGreenS', 'Flashing green (s)', 0, 8 }, { 'flashHz', 'Flash rate (Hz)', 0.5, 3 },
  { 'allRedS', 'All red (s)', 0, 10 }, { 'minGreenS', 'Min green (s)', 1, 60 },
  { 'maxGreenS', 'Max green (s)', 5, 180 }, { 'gapS', 'Gap (s)', 0.5, 10 } }
local TIMING_TOGGLES = { { 'redAmberOn', 'Red+amber before green' }, { 'flashGreenOn', 'Flashing green before amber' },
  { 'rightOnRed', 'Near-side turn on red after a stop' } }

local model = editorModel.new(network.new())
local ui = { opacity = 0.35, showLabels = true, spawnN = 10, nlc0 = 0, nlc1 = 30, saveStatus = nil,
  maxDist = 300, roadsHidden = false, autoHide = true, -- the blue road drawing
  lightDist = 120, openFlow = nil, -- lights, their lines and names are drawn this near (m); Flow open in the list
  tab = 'roads', groupId = nil, nightPreview = false, zBase = {}, nudge = 0.25, states = nil,
  errors = {} } -- [call key] = message shown in the window until that call succeeds again
local lightEdits = {} -- [id or true] = pending lightsRuntime.rebuild (true: no object, just the network)
local loadedLevel = nil
local steps = history.new() -- undo / redo
local STEP_S, stepAt, stepRev = 0.5, 0, nil -- s between looks for an edit the model did not count
local savedData = nil    -- copy of the network as it is on disk; autosave compares against it
local loadError = nil    -- set when the level's file could not be read: autosave must not overwrite it
local AUTOSAVE_S = 3     -- seconds between autosave checks
local autosaveAt = 0
local editModeActive = false

-- ---------------------------------------------------------------- guards
local logged = {}
local function logOnce(key, msg)
  if logged[key] then return end
  logged[key] = true
  if log then log('W', 'revoTraffic', tostring(msg)) else print('[revoTraffic] ' .. tostring(msg)) end
end
-- pcall fn; on error log once under key and return nil
local function try(key, fn, ...)
  if type(fn) ~= 'function' then logOnce(key, key .. ': function not available'); return nil end
  local res = { pcall(fn, ...) }
  if not res[1] then logOnce(key, key .. ': ' .. tostring(res[2])); return nil end
  return unpack(res, 2)
end
-- like try, and the error is also shown in the window (errorLines) until the same call succeeds
local function tryShown(key, fn, ...)
  if type(fn) ~= 'function' then
    ui.errors[key] = key .. ': function not available'
    return try(key, fn, ...)
  end
  local res = { pcall(fn, ...) }
  if not res[1] then
    logOnce(key .. ':' .. tostring(res[2]), key .. ': ' .. tostring(res[2]))
    ui.errors[key] = key .. ': ' .. tostring(res[2]):gsub('^.-:%d+: ', '')
    return nil
  end
  ui.errors[key] = nil
  return unpack(res, 2)
end

-- ================================================================ EDITOR API (one place to fix names)
local E = {}
function E.register(handlers)
  editor.registerWindow(WIN, imgui.ImVec2(420, 520))
  editor.addWindowMenuItem('RevoTraffic', function() editor.showWindow(WIN) end)
  editor.editModes[EDIT_MODE] = {
    displayName = 'RevoTraffic',
    onActivate = handlers.onActivate,
    onDeactivate = handlers.onDeactivate,
    onUpdate = handlers.onUpdate,
    icon = editor.icons and (editor.icons.create_road or editor.icons.road) or nil,
    iconTooltip = 'RevoTraffic',
    auxShortcuts = {},
  }
  return true
end
function E.activateEditMode()
  if editor.editModes[EDIT_MODE] and editor.editMode ~= editor.editModes[EDIT_MODE] then
    editor.selectEditMode(editor.editModes[EDIT_MODE])
  end
end
function E.beginWindow() return editor.beginWindow(WIN, 'RevoTraffic') end
function E.endWindow() editor.endWindow() end
-- camera position for overlay culling (nil = no culling)
function E.cameraPos()
  local p
  if getCameraPosition then p = getCameraPosition()
  elseif core_camera and core_camera.getPosition then p = core_camera.getPosition() end
  if p then return { x = p.x, y = p.y, z = p.z } end
end
-- camera ray through the mouse: { pos, dir }. Without the engine call, from the camera to the ground point
function E.mouseRay(hit)
  if getCameraMouseRay then
    local ok, r = pcall(getCameraMouseRay)
    if ok and r and r.pos and r.dir then
      local d = { x = r.dir.x, y = r.dir.y, z = r.dir.z }
      local n = math.sqrt(d.x * d.x + d.y * d.y + d.z * d.z)
      if n > 1e-6 then
        return { pos = { x = r.pos.x, y = r.pos.y, z = r.pos.z }, dir = { x = d.x / n, y = d.y / n, z = d.z / n } }
      end
    end
  end
  local c = hit and E.cameraPos()
  if not c then return nil end
  local d = { x = hit.x - c.x, y = hit.y - c.y, z = hit.z - c.z }
  local n = math.sqrt(d.x * d.x + d.y * d.y + d.z * d.z)
  if n < 1e-6 then return nil end
  return { pos = c, dir = { x = d.x / n, y = d.y / n, z = d.z / n } }
end
-- the ground, for posts and signs (our own have no collision, so they are never in the way)
E.ground = {
  hit = function(ray, max)
    local ok, t = pcall(castRayStatic, vec3(ray.pos.x, ray.pos.y, ray.pos.z), vec3(ray.dir.x, ray.dir.y, ray.dir.z), max)
    if not (ok and type(t) == 'number' and t > 0 and t < max - 0.01) then return nil end
    return { x = ray.pos.x + ray.dir.x * t, y = ray.pos.y + ray.dir.y * t, z = ray.pos.z + ray.dir.z * t }
  end,
  -- the surface at this level (a bridge, a road); without one the terrain
  z = function(x, y, near)
    local ok, z = pcall(function() return be:getSurfaceHeightBelow(vec3(x, y, near + 2)) end)
    if ok and type(z) == 'number' and math.abs(z - near) <= 3 then return z end
    local okT, t = pcall(function() return core_terrain.getTerrainHeight(vec3(x, y, near)) end)
    if okT and type(t) == 'number' and t > -1e5 then return t end
    ok, z = pcall(function() return be:getSurfaceHeightBelow(vec3(x, y, near + 500)) end)
    if ok and type(z) == 'number' and z > -1e5 then return z end
  end,
}
-- the ground in front of the camera, to fetch something that got lost
function E.inFront()
  local c = E.cameraPos()
  local ok, f = pcall(function() return core_camera.getForward() end)
  if not (c and ok and f) then error('no camera direction') end
  return E.ground.hit({ pos = c, dir = { x = f.x, y = f.y, z = f.z } }, 60) or { x = c.x + f.x * 15, y = c.y + f.y * 15, z = c.z }
end
function E.windowVisible()
  if editor.isWindowVisible then return editor.isWindowVisible(WIN) end
  return true
end
function E.director()
  local d = extensions and extensions.revoTraffic_director
  if type(d) == 'table' and type(d.spawnCars) == 'function' then return d end
end
function E.lightStates()
  local d = E.director()
  if d and type(d.getLightStates) == 'function' then return d.getLightStates() end
end
function E.blinkOn() return (os.clock() % 1) < 0.5 end -- 1 Hz overlay blink of flashing states
-- ================================================================ end of editor API

-- ---------------------------------------------------------------- level load / save
local function levelDir()
  local lvl = getCurrentLevelIdentifier and getCurrentLevelIdentifier()
  if type(lvl) ~= 'string' or lvl == '' then return nil end
  return lvl
end

local function ensureLoaded()
  local lvl = levelDir()
  if not lvl or lvl == loadedLevel then return end
  loadedLevel = lvl
  local net, err = try('storage.load', storage.load, lvl)
  loadError = err or (not net and 'could not load the network (see log)') or nil
  net = net or network.new()
  editorModel.setNet(model, net)
  history.reset(steps, net)
  savedData = network.toData(net)
  if loadError then
    ui.saveStatus = 'Load failed: ' .. loadError .. '. Autosave is off; Save overwrites that file.'
  else
    ui.saveStatus = next(net.roads) and ('Loaded roads for ' .. lvl) or ('No saved roads for ' .. lvl)
  end
end

-- The AI roads (DecalRoads) are not in the level file, so after a restart they have to be made again.
-- The traffic director does it when it runs; start it, and make them here if they are still missing.
local decalsFor, decalsAt = nil, 0
local function ensureAiRoads()
  if not loadedLevel or loadError or decalsFor == loadedLevel then return end
  if decalsAt == 0 then decalsAt = os.clock() + 1 end -- let the level finish loading
  if os.clock() < decalsAt then return end
  decalsFor, decalsAt = loadedLevel, 0
  if not next(model.net.roads) then return end
  if not E.director() and extensions and extensions.load then
    tryShown('Traffic director start', extensions.load, 'revoTraffic_director')
  end
  if not tryShown('AI road check', storage.isExported, model.net) then
    tryShown('AI roads', storage.exportDecalRoads, model.net)
    if not ui.errors['AI roads'] then ui.saveStatus = 'AI roads were missing in the level: made again' end
  end
end

local same = history.same

-- Write the file when the network differs from what is on disk. Always to the level the network was
-- loaded for, so it is also safe while that level is closing.
local function saveIfChanged()
  if not loadedLevel or not savedData or loadError or same(model.net, savedData) then return end
  local ok, res = pcall(storage.save, model.net, loadedLevel)
  if ok then
    savedData = network.toData(model.net)
    ui.saveStatus = 'Autosaved to ' .. tostring(res)
  else
    logOnce('autosave:' .. tostring(res), 'autosave: ' .. tostring(res))
    ui.saveStatus = 'AUTOSAVE FAILED: ' .. tostring(res)
  end
end

local function autosave()
  local now = os.clock()
  if now < autosaveAt or imgui.IsMouseDown(0) then return end
  autosaveAt = now + AUTOSAVE_S
  saveIfChanged()
end

local function save()
  local lvl = levelDir()
  if not lvl then ui.saveStatus = 'No level loaded'; return end
  local ok, err = pcall(storage.save, model.net, lvl)
  if not ok then ui.saveStatus = 'Save failed: ' .. tostring(err); return end
  savedData, loadError = network.toData(model.net), nil
  local ok2, err2 = pcall(storage.exportDecalRoads, model.net)
  ui.saveStatus = ok2 and ('Saved to ' .. tostring(err) .. ' and exported DecalRoads')
    or ('Saved, but DecalRoad export failed: ' .. tostring(err2))
  -- the director (and the lights runtime with it) loads the saved file: one shared network again
  local d = E.director()
  if d and type(d.reload) == 'function' then
    lightEdits = {}
    local ok3, err3 = pcall(d.reload)
    ui.saveStatus = ui.saveStatus .. (ok3 and '; traffic reloaded' or ('; traffic reload failed: ' .. tostring(err3)))
  end
end

local function director() return E.director() end

-- ---------------------------------------------------------------- lights runtime upkeep
local function lightsEdited(id) lightEdits[id or true] = true end
-- respawn edited lights once the mouse is up (a dragged slider would respawn every frame)
local function flushLightEdits()
  if next(lightEdits) == nil or imgui.IsMouseDown(0) then return end
  local edits = lightEdits
  lightEdits = {}
  for id in pairs(edits) do
    if id ~= true then tryShown('Light rebuild', lightsRuntime.rebuild, model.net, id) end
  end
  if edits[true] then tryShown('Light rebuild', lightsRuntime.rebuild, model.net, nil) end
end

-- ---------------------------------------------------------------- overlay drawing
local drawCache = { key = nil, prims = {}, items = {} } -- items: overlay per-road/connector cache
local lightsCache = {} -- lightsOverlay per-item cache (its own table, see lightsOverlay.lua)
local TEXT_BG = nil

local function V(p) return vec3(p.x, p.y, p.z) end
local function CF(c) return ColorF(c.r, c.g, c.b, c.a) end
local function CI(c)
  local function b(x) return math.max(0, math.min(255, math.floor(x * 255 + 0.5))) end
  return color(b(c.r), b(c.g), b(c.b), b(c.a))
end

-- overlay primitive -> engine objects, done once per primitive (overlay caches the result)
local function convert(p)
  if p.kind == 'line' then return { 1, V(p.a), V(p.b), CF(p.color) }
  elseif p.kind == 'sphere' then return { 2, V(p.p), p.r, CF(p.color) }
  elseif p.kind == 'tri' then return { 3, V(p.a), V(p.b), V(p.c), CI(p.color) }
  else return { 4, V(p.p), String(p.text), CF(p.color) } end
end

-- while extending a road, the draft line starts at the road end being extended
local function extendDraft()
  local a = model.extend and editorModel.extendAnchor(model)
  if not a then return model.draft end
  local d = { a }
  for _, p in ipairs(model.draft) do d[#d + 1] = p end
  return d
end

local function rebuildPrims(cam)
  local hint = model.snapHint or (model.pendingLane and model.pendingLane.pos) or (model.pendingConn and model.pendingConn.pos)
    or (model.pendingJoin and model.pendingJoin.pos)
  return overlay.build(model.net, { opacity = ui.opacity, showLabels = ui.showLabels, selected = model.selection,
    draft = extendDraft(), snapHint = hint, camPos = cam, maxDist = ui.maxDist,
    cache = drawCache.items, convert = convert, conflicts = try('conflict index', editorModel.conflictIndex, model) })
end

-- group whose night rules the Lights tab previews, or nil
local function nightPreviewGroup()
  local l = model.net.lights
  if ui.tab == 'lights' and ui.nightPreview and ui.groupId and l and l.groups[ui.groupId] then return ui.groupId end
end

-- lights overlay: live lamp states from the runtime, or (never both) one group's night preview
local function lightPrims()
  local opts = { selected = model.selection, lightSel = model.lightSel, cache = lightsCache, convert = convert,
    labels = ui.tab == 'lights', camPos = try('camera position', E.cameraPos), maxDist = ui.lightDist,
    checkFlow = ui.tab == 'lights' and model.tool ~= 'link' and model.tool ~= 'unlink' and ui.openFlow or nil, -- linking shows the links
    blinkOn = try('blink clock', E.blinkOn) and true or false }
  local gid = nightPreviewGroup()
  if gid then
    opts.nightPreview = gid
  else
    local st = tryShown('Light states', E.lightStates)
    if type(st) == 'table' and next(st) ~= nil then opts.states = st end
    ui.states = opts.states
  end
  return lightsOverlay.build(model.net, opts)
end

local function drawPrims(dd, prims)
  for _, q in ipairs(prims) do
    local k = q[1]
    if k == 1 then dd:drawLine(q[2], q[3], q[4])
    elseif k == 2 then dd:drawSphere(q[2], q[3], q[4])
    elseif k == 3 then
      dd:drawTriSolid(q[2], q[3], q[4], q[5])
      dd:drawTriSolid(q[2], q[4], q[3], q[5]) -- both windings, so back-face culling can't hide the fill
    else dd:drawTextAdvanced(q[2], q[3], q[4], true, false, TEXT_BG) end
  end
end

-- the blue roads: hidden with the button, or by themselves while no RevoTraffic tool is in use
local function roadsShown()
  return not ui.roadsHidden and (editModeActive or not ui.autoHide or ui.regError ~= nil)
end

local function drawOverlay()
  local cam = try('camera position', E.cameraPos)
  local camKey = cam and (math.floor(cam.x / 25) .. ',' .. math.floor(cam.y / 25) .. ',' .. math.floor(cam.z / 25)) or '-'
  local key = table.concat({ model.rev, ui.opacity, tostring(ui.showLabels), ui.maxDist, camKey }, '|')
  if not roadsShown() then
    drawCache.key, drawCache.prims = nil, {}
  elseif key ~= drawCache.key then
    local prims = try('overlay.build', rebuildPrims, cam)
    drawCache.key, drawCache.prims = key, prims or {}
  end
  if not TEXT_BG then TEXT_BG = ColorI(0, 0, 0, 160) end
  local dd = debugDrawer
  drawPrims(dd, drawCache.prims)
  drawPrims(dd, try('lightsOverlay.build', lightPrims) or {})
end

-- ---------------------------------------------------------------- input (edit mode onUpdate)
local function mouseHit()
  local hit = cameraMouseRayCast(true)
  if not hit or not hit.pos then return nil end
  local p = hit.pos
  return { x = p.x, y = p.y, z = p.z }, math.max(0.8, (hit.distance or 50) * 0.015)
end

local function keyPressed(name)
  local k = imgui[name]
  if k == nil then return false end
  if imgui.GetKeyIndex then k = imgui.GetKeyIndex(k) end
  return imgui.IsKeyPressed(k)
end

local function mouseXY()
  local p = imgui.GetMousePos()
  return p.x, p.y
end

local function isLightTool(t)
  for _, x in ipairs(lem.TOOLS) do if x == t then return true end end
  return false
end
-- the Lights tools work only while the Lights tab is open
local function lightsActive() return ui.tab == 'lights' and isLightTool(model.tool) end

local function lightsMoved(ids)
  for _, id in ipairs(ids) do
    ui.zBase[id] = nil -- the height slider is centred on the new height
    lightsEdited(id)
  end
end

local function lightRelease() lightsMoved(lem.release(model)) end

local function lightPress(pos, radius, ray)
  local tool = model.tool -- placing a truss goes on to Select
  local ids = lem.press(model, pos, radius, ray, castRayStatic and E.ground or nil)
  if tool == 'suggestSigns' then lightsMoved(ids or {}); return end
  local sel = model.selection
  if (tool == 'placeHead' or tool == 'placeProp') and pos and sel then lightsEdited(sel.id) end
  if tool == 'link' or tool == 'unlink' then lightsEdited(nil) end
end

local function lightDelete()
  local sel = model.selection
  lem.deleteSelection(model)
  if sel then lightsEdited((sel.kind == 'head' or sel.kind == 'prop') and sel.id or nil) end
end

local DRAG_PX = 6 -- the mouse must move this far before a pressed light starts to move
local pressAt = nil

local function handleInput()
  local lightsOn = lightsActive()
  -- release first, so a drag that ends over a window still finishes
  if model.drag and imgui.IsMouseReleased(0) then
    if lightsOn then lightRelease() else editorModel.release(model) end
  end
  if imgui.GetIO().WantCaptureMouse then return end
  local pos, radius = mouseHit()
  if lightsOn then
    local ray = try('mouse ray', E.mouseRay, pos)
    if not pos and not ray then return end
    model.multi = imgui.GetIO().KeyCtrl and true or false
    if imgui.IsMouseClicked(0) then
      pressAt = { mouseXY() }
      lightPress(pos, radius or 1.5, ray)
    elseif model.drag and imgui.IsMouseDown(0) then
      if pressAt then -- a click with a shaky hand is still a click
        local x, y = mouseXY()
        if math.abs(x - pressAt[1]) + math.abs(y - pressAt[2]) < DRAG_PX then return end
        pressAt = nil
      end
      lem.drag(model, pos, ray, imgui.GetIO().KeyShift and true or false, castRayStatic and E.ground or nil)
    end
  elseif pos then
    if imgui.IsMouseClicked(0) then
      if ui.roadsHidden then model.status = 'The roads are hidden: press Show roads first'; return end -- no blind edits
      editorModel.press(model, pos, radius)
    elseif model.drag and imgui.IsMouseDown(0) then editorModel.drag(model, pos) end
  end
end

local function handleKeys()
  if imgui.GetIO().WantCaptureKeyboard then return end
  if lightsActive() then
    if keyPressed('Key_Escape') then
      if model.drag then lightsMoved(lem.cancelDrag(model)) end
      editorModel.cancel(model)
      model.pendingLink, model.pendingMore = nil, nil
    end
    if keyPressed('Key_Delete') then lightDelete() end
    return
  end
  if keyPressed('Key_Enter') and model.tool == 'draw' then editorModel.finish(model) end
  if keyPressed('Key_Escape') then editorModel.cancel(model) end
  if keyPressed('Key_Delete') and not ui.roadsHidden then editorModel.deleteSelection(model) end
end

local function onEditModeUpdate()
  try('input.mouse', handleInput)
  try('input.keys', handleKeys)
end
local function onEditModeActivate() editModeActive = true end
local function onEditModeDeactivate()
  editModeActive = false
  if model.drag and lightsActive() then lightRelease() end
  editorModel.cancel(model)
  model.pendingLink, model.pendingMore = nil, nil
end

-- ---------------------------------------------------------------- imgui helpers
local function text(s) (imgui.TextUnformatted or imgui.Text)(tostring(s)) end
local function sameLine() imgui.SameLine() end
local function errorLines()
  local keys = {}
  for k in pairs(ui.errors) do keys[#keys + 1] = k end
  table.sort(keys)
  for _, k in ipairs(keys) do text('Error: ' .. ui.errors[k]) end
end
local function header(label)
  local f = imgui.CollapsingHeader1 or imgui.CollapsingHeader
  return f(label)
end
local function selectable(label)
  local f = imgui.Selectable1 or imgui.Selectable
  return f(label)
end
local function intInput(label, v, lo, hi)
  local p = imgui.IntPtr(v)
  if imgui.InputInt(label, p) then return math.max(lo, math.min(hi, p[0])) end
end
local function floatInput(label, v, lo, hi)
  local p = imgui.FloatPtr(v)
  if imgui.InputFloat(label, p) then return math.max(lo, math.min(hi, p[0])) end
end
local function checkbox(label, v)
  local p = imgui.BoolPtr(v and true or false)
  if imgui.Checkbox(label, p) then return p[0] and true or false end
end
-- slider that also takes typing (input field next to it); returns the new value or nil
local function sliderInput(label, v, lo, hi, fmt, typedLo, typedHi)
  local name, id = label:match('^(.-)(##.*)$')
  name, id = name or label, id or ''
  local p = imgui.FloatPtr(v)
  local out
  if imgui.SliderFloat('##slider' .. name .. id, p, lo, hi, fmt or '%.1f') then out = p[0] end
  sameLine()
  local t = imgui.FloatPtr(v)
  if imgui.InputFloat(name .. id, t) then
    out = math.max(typedLo or lo, math.min(typedHi or hi, t[0]))
  end
  return out
end
-- one button per option, the current one in [brackets]
local function choiceButtons(options, current, idSuffix, onPick)
  for i, o in ipairs(options) do
    if i > 1 then sameLine() end
    local label = o[2]
    if current == o[1] then label = '[' .. label .. ']' end
    if imgui.Button(label .. '##' .. idSuffix .. i) then onPick(o[1]) end
  end
end
-- a button in a rule's overlay colour (dark text on the bright ones); plain if the style calls fail
local DARK_TEXT = { yield = true, rightOfWay = true }
local function ruleColored(rule, current, fn)
  local c = rule and overlay.RULE_COLORS[rule]
  local pushed = 0
  if c and type(imgui.PushStyleColor2) == 'function' and type(imgui.ImVec4) == 'function' then
    local k = current and 1 or 0.6 -- the current rule bright, the others dimmed
    local ok = pcall(function()
      imgui.PushStyleColor2(imgui.Col_Button, imgui.ImVec4(c[1] * k, c[2] * k, c[3] * k, 1)); pushed = pushed + 1
      imgui.PushStyleColor2(imgui.Col_ButtonHovered, imgui.ImVec4(math.min(1, c[1] * 1.15), math.min(1, c[2] * 1.15), math.min(1, c[3] * 1.15), 1)); pushed = pushed + 1
      imgui.PushStyleColor2(imgui.Col_ButtonActive, imgui.ImVec4(c[1], c[2], c[3], 1)); pushed = pushed + 1
      local t = (DARK_TEXT[rule] and current) and 0 or 1
      imgui.PushStyleColor2(imgui.Col_Text, imgui.ImVec4(t, t, t, 1)); pushed = pushed + 1
    end)
    if not ok then logOnce('ruleColors', 'rule button colours not available') end
  end
  local okF, res = pcall(fn)
  if pushed > 0 then pcall(imgui.PopStyleColor, pushed) end
  if not okF then error(res, 0) end
  return res
end
local function ruleButtons(current, idSuffix, onPick)
  for i, r in ipairs(RULES) do
    if i > 1 then sameLine() end
    local label = r[2]
    if current == r[1] then label = '[' .. label .. ']' end
    if ruleColored(r[1], current == r[1], function() return imgui.Button(label .. '##' .. idSuffix .. i) end) then
      onPick(r[1])
    end
  end
end

-- ---------------------------------------------------------------- window sections
local function toolRow()
  for i, t in ipairs(editorModel.TOOLS) do
    if i > 1 then sameLine() end
    local label = TOOL_LABELS[t]
    if model.tool == t then label = '[' .. label .. ']' end
    if imgui.Button(label .. '##tool' .. t) then
      editorModel.setTool(model, t)
      ui.roadsHidden = false
      try('editor.selectEditMode', E.activateEditMode)
    end
  end
  if model.tool == 'reshape' then
    text('Click a road to add a point there (drag to place it). Drag a point to move it; Delete removes it.')
    text('Select a road to extend it from its start or end.')
  end
  if model.tool == 'draw' then
    if model.extend then
      text(string.format('Extending %s from its %s: click new points (%d so far).', model.extend.roadId,
        model.extend.whichEnd, #model.draft))
    else
      text(string.format('Click to add points (%d so far). Right mouse only moves the camera.', #model.draft))
    end
    if #model.draft >= (model.extend and 1 or 2) then
      if imgui.Button('[Finish drawing]') then editorModel.finish(model) end
    elseif imgui.BeginDisabled then
      imgui.BeginDisabled(true); imgui.Button('[Finish drawing]'); imgui.EndDisabled()
    end
    if #model.draft > 0 then
      sameLine()
      if imgui.Button('Undo point') then editorModel.undoPoint(model) end
    end
    if #model.draft > 0 or model.extend then
      sameLine()
      if imgui.Button('Cancel##draw') then editorModel.cancel(model) end
    end
  end
  if model.tool == 'addLane' then
    text(model.pendingLane and 'Now click where the new lane ends (same road).'
      or 'Click on a lane where the new lane starts: on its left half for a lane on the left, on its right half for one on the right.')
    text('Full-length lane: select the road and raise Lanes forward / Lanes back.')
    if model.pendingLane then
      if imgui.Button('Cancel##lane') then editorModel.cancel(model) end
    end
  end
  if model.tool == 'connect' then text('Click a lane end (or a lane point for an exit), then the target lane.') end
  if model.tool == 'joinRoads' then
    text(model.pendingJoin and 'Now click the end of the other road.' or 'Makes one road of two: click near the end of the first road.')
    if model.pendingJoin and imgui.Button('Cancel##join') then editorModel.cancel(model) end
  end
  if model.tool == 'select' then text('Click a road again to pick a lane, again for a section.') end

  if imgui.Button('Save') then save() end
  sameLine()
  local d = director()
  local n = intInput('##spawnN', ui.spawnN, 1, 100)
  if n then ui.spawnN = n end
  sameLine()
  if d then
    if imgui.Button('Spawn cars') then try('director.spawnCars', d.spawnCars, ui.spawnN) end
  else
    if imgui.BeginDisabled then
      imgui.BeginDisabled(true); imgui.Button('Spawn cars'); imgui.EndDisabled()
      sameLine()
    end
    text('start traffic director first')
  end

  if imgui.Button('Update road ends') then try('updateEnds', editorModel.updateEnds, model) end
  sameLine()
  text('Older map: touching roads go straight on, near ends come apart. Undo brings it back.')

  if d and d.getTraffic and header('More traffic near you') then
    local t = d.getTraffic()
    local function set(f) try('director.setTraffic', d.setTraffic, f) end
    local v = checkbox('Keep traffic near me', t.near)
    if v ~= nil then set({ near = v }) end
    text('Cars that get far away come back on roads near you, where you do not see it. Roundabouts and their ways in and out first.')
    v = sliderInput('Within (m)##near', t.radius, 100, 600, '%.0f', 100, 600)
    if v then set({ radius = v }) end
    v = checkbox('Simple cars (lighter)', t.simple)
    if v ~= nil then set({ simple = v }) end
    v = intInput('Cars', t.target, 1, 100); if v and v ~= t.target then set({ target = v }) end
    v = intInput('Stop under (fps)', t.minFps, 15, 120); if v and v ~= t.minFps then set({ minFps = v }) end
    local st = d.fillStatus()
    if st.active then
      if imgui.Button('Stop filling') then d.fill(false) end
    elseif imgui.Button('Fill') then d.fill(true) end
    sameLine()
    text(string.format('%d cars, %d near you%s%s', st.count, st.near, st.fps and string.format(', %.0f fps', st.fps) or '',
      st.text and st.active and ' (' .. st.text .. ')' or ''))
    if st.note then text(st.note) end
  end

  local op = imgui.FloatPtr(ui.opacity)
  if imgui.SliderFloat('Overlay opacity', op, 0, 1, '%.2f') then ui.opacity = op[0] end

  if header('Map settings') then
    text('Driving side: ' .. model.net.drivingSide)
    if imgui.Button('Right-hand traffic') then editorModel.setDrivingSide(model, 'right') end
    sameLine()
    if imgui.Button('Left-hand traffic') then editorModel.setDrivingSide(model, 'left') end
  end
  if ui.regError then text(ui.regError) end
  if model.status then text(model.status) end
  if ui.saveStatus then text(ui.saveStatus) end
  imgui.Separator()
end

local function roadPanel(rid)
  local net = model.net
  local r = net.roads[rid]
  local sel = model.selection
  text(string.format('Road %s  (%.0f m, %d points)', rid, editorModel.roadLength(model, rid), #r.points))
  if imgui.Button('Reverse direction') then editorModel.reverseRoad(model, rid) end
  if not r.closed then
    sameLine()
    if imgui.Button('Extend from start') then editorModel.startExtend(model, rid, 'start') end
    sameLine()
    if imgui.Button('Extend from end') then editorModel.startExtend(model, rid, 'end') end
  end

  local v = intInput('Lanes forward', r.lanesFwd, 0, 8)
  if v and v ~= r.lanesFwd and v + r.lanesBack > 0 then editorModel.setRoad(model, rid, { lanesFwd = v }) end
  v = intInput('Lanes back', r.lanesBack, 0, 8)
  if v and v ~= r.lanesBack and v + r.lanesFwd > 0 then editorModel.setRoad(model, rid, { lanesBack = v }) end
  v = floatInput('Lane width (m)', r.laneWidth, 2, 6)
  if v and v ~= r.laneWidth then editorModel.setRoad(model, rid, { laneWidth = v }) end
  v = intInput('Speed (km/h)', r.speedKmh, 5, 250)
  if v and v ~= r.speedKmh then editorModel.setRoad(model, rid, { speedKmh = v }) end

  text('Rule at the road end (all its connectors):')
  ruleButtons(r.endRule, 'end', function(rule) editorModel.setEndRule(model, rid, 'end', rule) end)
  text('Rule at the road start (back lanes):')
  ruleButtons(r.startRule, 'start', function(rule) editorModel.setEndRule(model, rid, 'start', rule) end)

  text(string.format('No lane change ranges: %d', #(r.noLaneChange or {})))
  local a = floatInput('From (m)##nlc', ui.nlc0, 0, 100000); if a then ui.nlc0 = a end
  local b = floatInput('To (m)##nlc', ui.nlc1, 0, 100000); if b then ui.nlc1 = b end
  if imgui.Button('Add no-lane-change range') then editorModel.addNoLaneChange(model, rid, ui.nlc0, ui.nlc1) end
  if #(r.noLaneChange or {}) > 0 then
    sameLine()
    if imgui.Button('Clear ranges') then editorModel.clearNoLaneChange(model, rid) end
  end

  local closed = imgui.BoolPtr(r.closed and true or false)
  if imgui.Checkbox('Closed loop', closed) then editorModel.setRoad(model, rid, { closed = closed[0] }) end

  if sel.kind == 'lane' then
    local l = network.lane(net, sel.id)
    if l and l.extra then
      if imgui.Button('Delete added lane') then editorModel.deleteSelection(model) end
    end
  elseif sel.kind == 'point' then
    if imgui.Button('Delete point') then editorModel.deleteSelection(model) end
    if not r.closed and sel.index > 1 and sel.index < #r.points then
      sameLine()
      if imgui.Button('Split the road here') then editorModel.splitRoad(model, rid, sel.index); return end
    end
    if not r.closed and (sel.index == 1 or sel.index == #r.points) then
      sameLine()
      if imgui.Button('Extend from this end') then
        editorModel.startExtend(model, rid, sel.index == 1 and 'start' or 'end')
      end
    end
  end
  if imgui.Button('Delete road') then
    editorModel.select(model, { kind = 'road', id = rid })
    editorModel.deleteSelection(model)
  end
end

local function sectionPanel(sel)
  text(string.format('Section %d-%d of road %s', sel.index, sel.index + 1, sel.id))
  local cur = editorModel.sectionSpeed(model, sel.id, sel.index)
  local v = intInput('Speed override (km/h)', cur or model.net.roads[sel.id].speedKmh, 5, 250)
  if v then editorModel.setSectionSpeed(model, sel.id, sel.index, v) end
  if cur then
    if imgui.Button('Clear override') then editorModel.setSectionSpeed(model, sel.id, sel.index, nil) end
    sameLine()
  end
  if imgui.Button('Whole road') then editorModel.select(model, { kind = 'road', id = sel.id }) end
end

-- yield priority: [-] n [+]; 0 = off. The lower number goes first between two side connectors
local function priorityStepper(cid, idSuffix)
  local n = editorModel.yieldPriority(model, cid)
  text('Yield priority:')
  sameLine()
  if imgui.Button('-##' .. idSuffix) then editorModel.stepYieldPriority(model, cid, -1) end
  sameLine()
  text(n > 0 and tostring(n) or '0 (off)')
  sameLine()
  if imgui.Button('+##' .. idSuffix) then editorModel.stepYieldPriority(model, cid, 1) end
end

local function connectorPanel(cid)
  local net = model.net
  local c = net.connectors[cid]
  text(string.format('Connector %s: %s -> %s', cid, c.fromLane, c.toLane))
  text('Rule' .. (c.ruleOverride and ' (own rule, road end rule ignored):' or ' (from road end):'))
  ruleButtons(c.rule, 'conn', function(rule) editorModel.setJunctionRule(model, cid, rule) end)
  if c.rule == 'equal' then
    text('Equal junction: gives way to the right; turning left gives way to oncoming traffic.')
    text('Choosing it sets every connector that crosses here; lanes that run through follow it too.')
  end
  priorityStepper(cid, 'connPrio')
  local p = imgui.FloatPtr(c.prob)
  if imgui.SliderFloat('Probability %', p, 0, 100, '%.0f') then editorModel.setProb(model, cid, p[0]) end
  sameLine()
  local pt = imgui.FloatPtr(c.prob)
  if imgui.InputFloat('##probType', pt) then editorModel.setProb(model, cid, math.max(0, math.min(100, pt[0]))) end
  text('Click the selected connector to add a shape point, drag to move, Delete removes it.')
  local ids = connectors.group(net, cid)
  if #ids > 1 then
    local parts = {}
    for _, id in ipairs(ids) do parts[#parts + 1] = id .. ' ' .. overlay.probLabel(net.connectors[id].prob) end
    text('Group: ' .. table.concat(parts, ', '))
  end
  for _, e in ipairs(editorModel.yieldPartners(model, cid)) do
    text(string.format('Yield vs yield with %s: %s', e.otherId, e.mustYield and 'this one waits' or 'this one goes first'))
    sameLine()
    if imgui.Button('Swap priority##' .. e.otherId) then editorModel.swapPriority(model, cid, e.otherId) end
  end
  local on = net.lights and lights.sectionsOf(net, cid) or {}
  if #on > 0 then
    text('Traffic lights: ' .. lem.labels(on) .. ' (they decide, not the rule above)')
    sameLine()
    if imgui.Button('Unlink traffic lights') then lem.unlinkConnector(model, cid); lightsEdited(nil) end
  end
  if imgui.Button('Delete connector') then editorModel.deleteSelection(model) end
end

local function warningsList()
  local ws = editorModel.warnings(model)
  imgui.Separator()
  text(string.format('Warnings (%d)', #ws))
  for i, w in ipairs(ws) do
    if selectable(w.text .. '##warn' .. i) and w.select then editorModel.select(model, w.select) end
  end
end

local function roadsTab()
  toolRow()
  local sel = model.selection
  local cid = editorModel.selectedConnector(model)
  if cid then
    connectorPanel(cid)
  elseif sel and sel.kind == 'section' and model.net.roads[sel.id] then
    sectionPanel(sel)
  else
    local rid = editorModel.selectedRoad(model)
    if rid then roadPanel(rid) else text('Nothing selected.') end
  end
  warningsList()
end

-- ---------------------------------------------------------------- Lights tab
local function sortedIds(t)
  local ks = {}
  for k in pairs(t or {}) do ks[#ks + 1] = k end
  table.sort(ks, function(a, b)
    local na, nb = tonumber(a:match('(%d+)$')) or 0, tonumber(b:match('(%d+)$')) or 0
    if na ~= nb then return na < nb end
    return a < b
  end)
  return ks
end

-- group shown in the Lights tab: the selected group / Flow / grouped head, else the last one shown
local function currentGroup()
  local l, sel = model.net.lights, model.selection
  if not l then return nil end
  if sel then
    if sel.kind == 'group' then ui.groupId = sel.id
    elseif sel.kind == 'flow' then ui.groupId = sel.groupId
    elseif sel.kind == 'head' and l.heads[sel.id] and l.heads[sel.id].groupId then ui.groupId = l.heads[sel.id].groupId end
  end
  if ui.groupId and not l.groups[ui.groupId] then ui.groupId = nil end
  return ui.groupId
end

local function groupChanged()
  editorModel.touch(model)
  lightsEdited(nil)
end

-- text in a colour ({r,g,b}); plain if the style calls fail
local function colored(c, fn)
  local pushed = 0
  if c and type(imgui.PushStyleColor2) == 'function' and type(imgui.ImVec4) == 'function' then
    if pcall(function() imgui.PushStyleColor2(imgui.Col_Text, imgui.ImVec4(c[1], c[2], c[3], 1)) end) then pushed = 1 end
  end
  local ok, res = pcall(fn)
  if pushed > 0 then pcall(imgui.PopStyleColor, pushed) end
  if not ok then error(res, 0) end
  return res
end
local TODO_COLOR, GOOD_COLOR = { 1, 0.75, 0.25 }, { 0.5, 0.9, 0.5 }
local STATE_TEXT = { red = { 'RED', { 1, 0.35, 0.35 } }, redAmber = { 'RED+AMBER', { 1, 0.6, 0.2 } },
  amber = { 'AMBER', { 1, 0.75, 0.2 } }, green = { 'GREEN', { 0.4, 1, 0.45 } },
  flashGreen = { 'FLASHING GREEN', { 0.4, 1, 0.45 } }, flashAmber = { 'FLASHING AMBER', { 1, 0.75, 0.2 } },
  off = { 'OFF', { 0.6, 0.6, 0.6 } } }

local function selectHead(hid)
  model.selection, model.lightSel = { kind = 'head', id = hid }, { hid }
  editorModel.touch(model, 'select')
end
local function selectGroup(gid)
  model.selection = { kind = 'group', id = gid }
  ui.groupId = gid
  editorModel.touch(model, 'select')
end
local function selectFlow(gid, fid)
  model.selection = { kind = 'flow', id = fid, groupId = gid }
  ui.groupId, ui.openFlow = gid, { groupId = gid, id = fid }
  editorModel.touch(model, 'select')
end

local function lightToolRow()
  for i, t in ipairs(lem.TOOLS) do
    if i > 1 then sameLine() end
    local label = LIGHT_TOOL_LABELS[t]
    if model.tool == t then label = '[' .. label .. ']' end
    if imgui.Button(label .. '##ltool' .. t) then
      if t == 'link' then lem.startLink(model) else lem.setTool(model, t) end
      try('editor.selectEditMode', E.activateEditMode)
    end
  end
  if model.tool == 'placeProp' then
    text('Place:')
    sameLine()
    choiceButtons(PROP_KINDS, model.propKind or 'truss', 'propKind', function(k) model.propKind = k end)
  end
  local plan = lem.signPlan(model)
  if plan and (model.tool == 'suggestSigns' or model.selection and plan.props[model.selection.id]) then
    text('Show it as:')
    sameLine()
    choiceButtons(SIGN_STYLES, plan.style, 'signStyle', function(v)
      lightsMoved(lem.signStyle(model, v, castRayStatic and E.ground or nil))
    end)
  end
  local hint = lem.STATUS[model.tool]
  if hint then text(hint) end
  if model.status and model.status ~= hint then colored(GOOD_COLOR, function() text(model.status) end) end
  if model.pendingLink and imgui.Button((model.tool == 'unlink' and 'Cancel' or 'Cancel linking') .. '##link') then model.pendingLink, model.pendingMore = nil, nil end
end

-- what is picked right now, and the things one does with it
local function selectionRow()
  local sel = model.lightSel or {}
  if #sel == 0 then
    text('Selected: nothing')
  else
    local sids = {}
    for i, hid in ipairs(sel) do sids[i] = hid .. ':main' end
    text(string.format('Selected (%d): %s', #sel, lem.labels(sids)))
    if imgui.Button('Link to a connector##sel') then
      lem.startLink(model)
      try('editor.selectEditMode', E.activateEditMode)
    end
    sameLine()
    if imgui.Button('Unlink from all connectors##sel') then lem.unlinkSelected(model); lightsEdited(nil) end
    sameLine()
    if imgui.Button('New junction from these') then lem.newGroup(model); lightsEdited(nil) end
    sameLine()
    if lem.trussNear(model, sel[#sel]) then
      if imgui.Button('Line up on the truss##sel') then lightsMoved(lem.alignToTruss(model)) end
      sameLine()
    end
    if imgui.Button('Clear##sel') then model.selection, model.lightSel = nil, {}; editorModel.touch(model, 'select') end
  end
  local lock = checkbox('Lock positions (clicks only select)', model.lockLights)
  if lock ~= nil then model.lockLights = lock end
end

local function saveRow()
  if imgui.Button('Save##lights') then save() end
  if ui.regError then text(ui.regError) end
  if ui.saveStatus then text(ui.saveStatus) end
end

-- arrow buttons for exact placing, seen by a driver facing the light
local function stepRow(id)
  text('Move by')
  sameLine()
  choiceButtons({ { 0.05, '5 cm' }, { 0.25, '25 cm' }, { 1, '1 m' } }, ui.nudge, 'nudgeStep' .. (id or ''), function(v) ui.nudge = v end)
end
local function moveButtons(id, onMove, out, into)
  local n = ui.nudge
  for i, b in ipairs({ { 'Left', -n, 0, 0 }, { 'Right', n, 0, 0 }, { out, 0, n, 0 }, { into, 0, -n, 0 },
    { 'Up', 0, 0, n }, { 'Down', 0, 0, -n } }) do
    if i > 1 then sameLine() end
    if imgui.Button(b[1] .. '##' .. id) then onMove(b[2], b[3], b[4]) end
  end
end
local function nudgeRow()
  stepRow()
  moveButtons('nudge', function(right, closer, up)
    lightsMoved(lem.nudge(model, right, closer, up, try('camera position', E.cameraPos)))
  end, 'Closer', 'Away')
end

-- text field for a name; returns the new name when it was edited
local function nameField(id, name)
  text('Name:')
  sameLine()
  local buf = imgui.ArrayChar(64, name or '')
  if tryShown('Name field', imgui.InputText, '##name' .. id, buf, 64) then
    local v = tryShown('Name', function() return require('ffi').string(buf) end)
    if v and v ~= '' then return v end
  end
end

local function headingSlider(id, heading)
  local v = sliderInput('Heading (deg)##' .. id, heading or 0, 0, 360, '%.0f', -100000, 100000)
  if v then
    local changed = lem.setHeading(model, v)
    if changed then lightsEdited(changed) end
  end
end

-- junction and Flow of a light, one click each; and the connectors it controls
local function assignPanel(hid)
  local l = model.net.lights
  local h = l.heads[hid]
  if not h.groupId then
    text('Junction: none. Put it in:')
    for _, j in ipairs(lem.overview(model).junctions) do
      sameLine()
      if imgui.Button(j.name .. '##into' .. j.id) then
        model.lightSel = { hid }
        lem.addSelectedToGroup(model, j.id); lightsEdited(nil)
        return
      end
    end
    sameLine()
    if imgui.Button('New junction##into') then
      model.lightSel = { hid }
      lem.newGroup(model); lightsEdited(nil)
      return
    end
  end
  local flows = lights.flowOfSections(model.net)
  for _, sid in ipairs(lights.sections(model.net, hid)) do
    local g = h.groupId and l.groups[h.groupId]
    if g and #g.flows > 0 then
      local cur = flows[sid]
      text((#lights.sections(model.net, hid) > 1 and lights.sectionLabel(sid) .. ' - ' or '') .. 'Flows (click to add or take out, several are fine):')
      local pick = {}
      for i, f in ipairs(g.flows) do pick[i] = { f.id, f.name, lights.flowColor(i) } end
      pick[#pick + 1] = { false, 'None' }
      for i, o in ipairs(pick) do
        sameLine()
        local on = not (cur or o[1])
        for _, x in ipairs(cur and cur.all or {}) do on = on or x.id == o[1] end
        if colored(o[3], function()
          return imgui.Button((on and '[' .. o[2] .. ']' or o[2]) .. '##flowof' .. sid .. i)
        end) then
          if not o[1] then lem.setSectionFlow(model, sid, nil)
          elseif on then lem.flowTakeOut(model, g.id, o[1], sid)
          else lem.flowAddSection(model, g.id, o[1], sid) end
          lightsEdited(nil)
        end
      end
    end
    local conns = lights.connectorsOf(model.net, sid)
    text(#conns > 0 and (lights.sectionLabel(sid) .. ' controls:') or (lights.sectionLabel(sid) .. ' controls no connector yet.'))
    for _, cid in ipairs(conns) do
      local others = {}
      for _, x in ipairs(lights.sectionsOf(model.net, cid)) do if x ~= sid then others[#others + 1] = x end end
      text(string.format('    %s%s', cid, #others > 0 and ('  (together with ' .. lem.labels(others) .. ')') or ''))
      sameLine()
      if imgui.Button('Unlink##' .. cid .. sid) then lem.unlinkSection(model, cid, sid); lightsEdited(nil) end
    end
  end
end

local function headPanel(hid)
  local h = model.net.lights.heads[hid]
  assignPanel(hid)
  if not model.net.lights.heads[hid] then return end
  if header('Position##head') then
    nudgeRow()
    local base = ui.zBase[hid] or h.pos.z
    ui.zBase[hid] = base
    local z = sliderInput('Height (m)##head', h.pos.z, base - 6, base + 6, '%.2f', -100000, 100000)
    if z then
      lem.setHead(model, hid, { pos = { x = h.pos.x, y = h.pos.y, z = z } })
      lightsEdited(hid)
    end
    headingSlider('head', h.heading)
    if imgui.Button('Snap over lane end') then
      if lem.snapToNearestLaneEnd(model, hid) then
        ui.zBase[hid] = nil
        lightsEdited(hid)
      else
        model.status = 'No lane end within ' .. lem.LANE_REACH .. ' m of this head.'
      end
    end
  end
  if header('Look: type, symbols, arrows##head') then
    choiceButtons(HEAD_KINDS, h.kind, 'kind', function(k)
      if k ~= h.kind then lem.setHeadKind(model, hid, k); lightsEdited(hid) end
    end)
    if h.kind == 'vehicle' or h.kind == 'arrowOnly' then
      for i, sym in ipairs(h.lenses) do
        text((#h.lenses == 1 and 'Lens' or (LENS_NAMES[i] or ('Lens ' .. i))) .. ':')
        sameLine()
        choiceButtons(LENS_SYMBOLS, sym, 'lens' .. i .. '_', function(v)
          local lenses = { unpack(h.lenses) }
          lenses[i] = v
          lem.setHead(model, hid, { lenses = lenses })
          lightsEdited(hid)
        end)
      end
    end
    if h.kind == 'vehicle' then
      for _, o in ipairs({ { 'sideLeft', 'Green arrow lamp left' }, { 'sideRight', 'Green arrow lamp right' },
        { 'plateLeft', 'Green arrow plate left' }, { 'plateRight', 'Green arrow plate right' } }) do
        local v = checkbox(o[2] .. '##head', h[o[1]])
        if v ~= nil then lem.setHead(model, hid, { [o[1]] = v }); lightsEdited(hid) end
      end
    end
  end
  if header('Blue lane sign##head') then
    local on = checkbox('Show the blue lane sign##head', h.sign and h.sign.on)
    if on ~= nil then lem.setSign(model, hid, { on = on }); lightsEdited(hid) end
    if h.sign and h.sign.on then
      text('Arrow:')
      sameLine()
      choiceButtons(SIGN_ARROWS, h.sign.arrow, 'signArrow', function(a) lem.setSign(model, hid, { arrow = a }); lightsEdited(hid) end)
      stepRow('sign')
      moveButtons('sign', function(right, out, up) lem.nudgeSign(model, hid, right, out, up); lightsEdited(hid) end, 'Out', 'In')
      if imgui.Button('Back to its usual place##sign') then lem.setSign(model, hid, { x = 0, y = 0, z = 0, side = true }); lightsEdited(hid) end
    end
  end
  if imgui.Button('Delete light##head') then lightDelete() end
end

-- the steps to a finished truss, top to bottom
local function groundRow(pid)
  if imgui.Button('Put on the ground##prop') then lightsMoved(try('ground', lem.toGround, model, pid, E.ground) or {}) end
  sameLine()
  if imgui.Button('Bring here (in front of the camera)##prop') then
    local pos = try('ground', E.inFront)
    if pos then lightsMoved(try('ground', lem.toGround, model, pid, E.ground, pos) or {}) end
  end
end

local function trussPanel(pid, p)
  local function set(fields) lem.setProp(model, pid, fields); lightsEdited(pid) end
  local bent = p.design == 'bent'
  text(propName(p) .. ' ' .. pid:sub(2) .. (p.connected and ' (connected)' or ''))
  text('Design:')
  sameLine()
  choiceButtons({ { 'lattice', 'Truss' }, { 'bent', 'Bent pole' } }, bent and 'bent' or 'lattice', 'design',
    function(d) set({ design = d }) end)
  text(p.second and '1. Move the whole truss (or drag post 1)' or '1. Move post 1 (or drag it)')
  nudgeRow()
  text('2. Second post')
  if not p.second then
    sameLine()
    if imgui.Button('Duplicate##truss') then
      set({ second = true, foot2 = 0, span = bent and math.max(p.span, 2 * p.arm + 1) or p.span })
    end
  else
    text('    Level with post 1; you can also drag it.')
    for _, b in ipairs({ { 'Left', -1 }, { 'Right', 1 } }) do
      if imgui.Button(b[1] .. '##post2') then
        lem.moveTrussEnd(model, pid, b[2] * ui.nudge, try('camera position', E.cameraPos))
        lightsEdited(pid)
      end
      sameLine()
    end
    text(string.format('%.2f m apart', p.span))
    text('    Its foot, if the ground is uneven:')
    for _, b in ipairs({ { 'Foot lower', -1 }, { 'Foot higher', 1 } }) do
      sameLine()
      if imgui.Button(b[1] .. '##post2') then set({ foot2 = p.foot2 + b[2] * ui.nudge }) end
    end
    sameLine()
    if imgui.Button('Remove second post##truss') then set({ second = false }) end
  end
  text('3. Turn around post 1')
  for _, a in ipairs({ -5, -1, 1, 5 }) do
    sameLine()
    if imgui.Button(string.format('%+d deg##turn', a)) then lem.setHeading(model, (p.heading or 0) + a); lightsEdited(pid) end
  end
  headingSlider('prop', p.heading)
  text(string.format('4. Height: %.2f m (everything together)', p.height))
  for _, b in ipairs({ { '-', -1 }, { '+', 1 } }) do
    sameLine()
    if imgui.Button(b[1] .. '##trussHeight') then set({ height = p.height + b[2] * ui.nudge }) end
  end
  if bent and not p.connected then
    text(string.format('    Arm: %.2f m over the road', (lights.trussArms(p))))
    for _, b in ipairs({ { 'Shorter', -1 }, { 'Longer', 1 } }) do
      sameLine()
      if imgui.Button(b[1] .. '##arm') then set({ arm = p.arm + b[2] * ui.nudge }) end
    end
  end
  if p.second then
    text('5.')
    sameLine()
    if imgui.Button((p.connected and 'Disconnect' or 'Connect') .. '##truss') then set({ connected = not p.connected }) end
  end
  groundRow(pid)
  text('Lights stay separate: select them and press Line up on the truss, or move them yourself.')
  if imgui.Button('Delete##prop') then lightDelete() end
end

local function propPanel(pid)
  local p = model.net.lights.props[pid]
  if p.kind == 'truss' then trussPanel(pid, p); return end
  text(string.format('%s %s', propName(p), pid:sub(2)))
  if p.lanes then
    text('Arrow of each lane, from the left:')
    for i, a in ipairs(p.lanes) do
      text(i .. ':')
      sameLine()
      choiceButtons(BOARD_ARROWS, a, 'lane' .. i, function(v) lem.setLaneArrow(model, pid, i, v); lightsEdited(pid) end)
    end
    for _, b in ipairs({ { '+ Lane', 1 }, { '- Lane', -1 } }) do
      if imgui.Button(b[1] .. '##board') then lem.setBoardLanes(model, pid, b[2]); lightsEdited(pid) end
      sameLine()
    end
    local post = checkbox('Post##board', p.post ~= nil)
    if post ~= nil then p.post = post and lights.BOARD_POST or nil; editorModel.touch(model); lightsEdited(pid) end
  elseif p.kind == 'sign' then
    local pri = p.arrow == 'priority' or p.arrow == 'yield'
    text(pri and 'Sign (looks only; set the rules in the Priority tab):' or 'Arrow:')
    sameLine()
    choiceButtons(pri and PRIORITY_SIGNS or SIGN_ARROWS, p.arrow, 'signArrow', function(a) lem.setLaneArrow(model, pid, 1, a); lightsEdited(pid) end)
    if pri or #(p.tables or {}) > 0 then
      for i, t in ipairs(p.tables or {}) do
        text(string.format('Table %d, the main road (thick line; you come from below when not rotated):', i))
        choiceButtons(TABLE_ROADS, t.road, 'road' .. i, function(v) lem.setTable(model, pid, i, v); lightsEdited(pid) end)
        if imgui.Button('Rotate##table' .. i) then lem.rotateTable(model, pid, i); lightsEdited(pid) end
        sameLine()
        text(string.format('%d deg', t.turn * 90))
        sameLine()
        if imgui.Button('Delete table##table' .. i) then lem.removeTable(model, pid, i); lightsEdited(pid); break end
      end
      if imgui.Button('+ Main road table##tables') then lem.addTable(model, pid); lightsEdited(pid) end
    end
  end
  if p.from and imgui.Button('Match the lanes##sign') then lem.matchLanes(model, pid); lightsEdited(pid) end
  groundRow(pid)
  nudgeRow()
  headingSlider('prop', p.heading)
  if imgui.Button('Delete##prop') then lightDelete() end
end

local function timingPanel(g)
  local tm = g.timing
  text('Preset:')
  sameLine()
  choiceButtons(PRESETS, g.preset, 'preset', function(code)
    lights.applyPreset(g, code)
    groupChanged()
  end)
  for _, t in ipairs(TIMINGS) do
    local v = sliderInput(t[2] .. '##' .. g.id, tm[t[1]] or 0, t[3], t[4], '%.1f', t[3], 1000)
    if v then tm[t[1]] = v; groupChanged() end
  end
  for _, t in ipairs(TIMING_TOGGLES) do
    local v = checkbox(t[2] .. '##' .. g.id, tm[t[1]])
    if v ~= nil then tm[t[1]] = v; groupChanged() end
  end
end

local function schedulePanel(g)
  local sch = g.schedule
  local on = checkbox('Night schedule (flashing amber)##' .. g.id, sch.on)
  if on ~= nil then sch.on = on; groupChanged() end
  if sch.on then
    local a = sliderInput('Night from (h)##' .. g.id, sch.startH, 0, 24, '%.1f')
    if a then sch.startH = a; groupChanged() end
    local b = sliderInput('Night until (h)##' .. g.id, sch.endH, 0, 24, '%.1f')
    if b then sch.endH = b; groupChanged() end
  end
end

local function flowPanel(g, fid)
  local f, i
  for k, x in ipairs(g.flows) do if x.id == fid then f, i = x, k end end
  if not f then return end
  local newName = nameField('flow' .. fid, f.name)
  if newName then f.name = newName; editorModel.touch(model, 'select') end
  text(string.format('Goes green as number %d of %d in the cycle.', i, #g.flows))
  if i > 1 then
    sameLine()
    if imgui.Button('Earlier##f' .. fid) then lem.moveFlow(model, g.id, fid, -1); lightsEdited(nil) end
  end
  if i < #g.flows then
    sameLine()
    if imgui.Button('Later##f' .. fid) then lem.moveFlow(model, g.id, fid, 1); lightsEdited(nil) end
  end
  local main = checkbox('Main road at night##' .. fid, lem.isMainFlow(model.net, g.id, fid))
  if main ~= nil then lem.setMainFlow(model, g.id, fid, main); lightsEdited(nil) end
  if header('Green time##f' .. fid) then
    local v = sliderInput('Green, fixed mode (s)##' .. fid, f.greenS or 20, 1, 120, '%.0f', 1, 1000)
    if v then f.greenS = v; groupChanged() end
    local own = checkbox('Own min/max green##' .. fid, f.minGreenS ~= nil or f.maxGreenS ~= nil)
    if own ~= nil then
      if own then f.minGreenS, f.maxGreenS = g.timing.minGreenS, g.timing.maxGreenS
      else f.minGreenS, f.maxGreenS = nil, nil end
      groupChanged()
    end
    if f.minGreenS or f.maxGreenS then
      local a = sliderInput('Min green (s)##f' .. fid, f.minGreenS or g.timing.minGreenS or 7, 1, 60, '%.1f', 1, 1000)
      if a then f.minGreenS = a; groupChanged() end
      local b = sliderInput('Max green (s)##f' .. fid, f.maxGreenS or g.timing.maxGreenS or 40, 5, 180, '%.1f', 1, 1000)
      if b then f.maxGreenS = b; groupChanged() end
    end
  end
  if imgui.Button('Delete Flow##f' .. fid) then lightDelete() end
end

local function groupPanel(gid)
  local g = model.net.lights.groups[gid]
  local newName = nameField('group' .. gid, g.name)
  if newName then g.name = newName; editorModel.touch(model, 'select') end
  if imgui.Button('Add selected lights##group') then lem.addSelectedToGroup(model, gid); lightsEdited(nil) end
  sameLine()
  if imgui.Button('Delete junction') then lightDelete(); return end
  text('Mode:')
  sameLine()
  choiceButtons(MODES, g.mode or 'normal', 'mode' .. gid, function(m) g.mode = m; groupChanged() end)
  if header('Timing##' .. gid) then timingPanel(g) end
  if header('Night##' .. gid) then
    schedulePanel(g)
    text('Night / off rules: side roads')
    sameLine()
    choiceButtons(SIDE_RULES, g.sideRule or 'yield', 'side' .. g.id, function(r) g.sideRule = r; groupChanged() end)
    if #(g.mainFlows or {}) == 0 then text('No main road chosen (tick it on a Flow): at night every linked connector yields.') end
    local pv = checkbox('Preview night rules', ui.nightPreview)
    if pv ~= nil then ui.nightPreview = pv; editorModel.touch(model, 'select') end
  end
end

-- folded: closed in the list, and on the screen only its name is left
local function fold(gid, on)
  local l, sel = model.net.lights, model.selection
  l.groups[gid].folded = on or nil
  if on then
    if sel and (sel.id == gid or sel.groupId == gid or (sel.kind == 'head' and l.heads[sel.id] and l.heads[sel.id].groupId == gid)) then
      model.selection, model.lightSel = nil, {}
    end
    if ui.groupId == gid then ui.groupId = nil end
    if ui.openFlow and ui.openFlow.groupId == gid then ui.openFlow = nil end
  end
  editorModel.touch(model, 'select')
end

-- One Flow of junction j: its name (opens and closes it) with Add to flow beside it. Open, it lists only its own lights,
-- and in the world its lights and connectors are green, the junction's others red.
local function flowRow(j, f)
  local sel, n = model.selection or {}, 0
  for _, hid in ipairs(model.lightSel or {}) do if model.net.lights.heads[hid] then n = n + 1 end end
  local open = ui.openFlow and ui.openFlow.id == f.id
  text('   ')
  sameLine()
  if colored(f.color, function()
    return imgui.Button(string.format('%s %d. %s##flow%s', open and 'v' or '>', f.index, f.name, f.id))
  end) then
    if open then
      ui.openFlow, open = nil, false
      if sel.kind == 'flow' then model.selection = nil end
      editorModel.touch(model, 'select')
    else selectFlow(j.id, f.id); open = true end
  end
  sameLine()
  if imgui.Button((n > 0 and 'Add to flow (' .. n .. ')' or 'Add to flow') .. '##add' .. f.id) then
    if lem.flowAddSelected(model, j.id, f.id) > 0 then ui.openFlow = { groupId = j.id, id = f.id }; lightsEdited(nil) end
    return
  end
  sameLine()
  text(string.format('%d light%s, %d connector%s', #f.sections, #f.sections == 1 and '' or 's', #f.conns, #f.conns == 1 and '' or 's'))
  for _, w in ipairs(lem.warnings(model)) do
    local head = j.name .. ' ' .. f.name .. ': '
    if w:sub(1, #head) == head then colored(TODO_COLOR, function() text('         ! ' .. w:sub(#head + 1)) end) end
  end
  if not open then return end
  local st = ui.states and f.sections[1] and STATE_TEXT[ui.states[f.sections[1]]]
  if st then colored(st[2], function() text('         now: ' .. st[1]) end) end
  if #f.sections == 0 then text('         No lights yet. Select them in the world, then press Add to flow.') end
  local flowOf = lights.flowOfSections(model.net)
  for _, sid in ipairs({ unpack(f.sections) }) do
    local hid, on = sid:match('^(.-):'), false
    for _, x in ipairs(model.lightSel or {}) do on = on or x == hid end
    text('         ')
    sameLine()
    if imgui.Button((on and '[' .. lights.sectionLabel(sid) .. ']' or lights.sectionLabel(sid)) .. '##fl' .. f.id .. sid) then selectHead(hid) end
    sameLine()
    if imgui.Button('Take out##' .. f.id .. sid) then lem.flowTakeOut(model, j.id, f.id, sid); lightsEdited(nil) end
    local also = {}
    for _, x in ipairs(flowOf[sid] and flowOf[sid].all or {}) do if x.id ~= f.id then also[#also + 1] = x.name end end
    if #also > 0 then sameLine(); text('also in ' .. table.concat(also, ', ')) end
  end
end

-- the whole setup as a list: junction > Flow > light. An open junction shows its Flows and lights.
local function overviewPanel()
  local ov = lem.overview(model)
  local sel = model.selection or {}
  currentGroup() -- keeps ui.groupId on what is selected
  if #ov.junctions == 0 and #ov.loose == 0 then
    text('No lights yet. 1. Place lights  2. Select them and make a junction  3. + New Flow, select lights, Add to flow  4. Link lights to connectors')
  end
  local function headRow(hid, indent, c)
    local on = sel.kind == 'head' and sel.id == hid
    if colored(c, function()
      return selectable(string.format('%s%s%s##ovh%s', indent, on and '> ' or '', lights.sectionLabel(hid .. ':main'), hid))
    end) then selectHead(hid) end
  end
  if ui.openFlow then -- the Flow or its junction may be gone
    local g, there = model.net.lights.groups[ui.openFlow.groupId], false
    for _, f in ipairs(g and g.flows or {}) do there = there or f.id == ui.openFlow.id end
    if not there then ui.openFlow = nil end
  end
  if #ov.junctions > 0 then
    local v = sliderInput('Show lights within (m)##lightDist', ui.lightDist, 20, 500, '%.0f', 5, 5000)
    if v then ui.lightDist = v end
    if imgui.Button('Hide all##folds') then for _, j in ipairs(ov.junctions) do fold(j.id, true) end end
    sameLine()
    if imgui.Button('Show all##folds') then for _, j in ipairs(ov.junctions) do fold(j.id, false) end end
  end
  for _, j in ipairs(ov.junctions) do
    local open = not model.net.lights.groups[j.id].folded
    if imgui.Button((open and 'Hide##fold' or 'Show##fold') .. j.id) then fold(j.id, open); open = not open end
    sameLine()
    local on = sel.kind == 'group' and sel.id == j.id
    if selectable(string.format('%s   %d lights, %d Flows%s##ovg%s',
      (on and '> ' or '') .. j.name, #j.heads, #j.flows, #j.todo > 0 and ('   (' .. #j.todo .. ' to do)') or '   OK', j.id)) then
      if not open then fold(j.id, false); open = true end
      selectGroup(j.id)
    end
    if open then
      for _, f in ipairs(j.flows) do flowRow(j, f) end
      text('   ')
      sameLine()
      if imgui.Button('+ New Flow##' .. j.id) then selectFlow(j.id, lem.newFlow(model, j.id)); lightsEdited(nil) end
      if #j.noFlow > 0 then
        text('      In no Flow:')
        for _, hid in ipairs(j.noFlow) do headRow(hid, '            ') end
      end
      for _, t in ipairs(j.todo) do colored(TODO_COLOR, function() text('      To do: ' .. t) end) end
    end
  end
  if #ov.loose > 0 then
    text('In no junction:')
    for _, hid in ipairs(ov.loose) do headRow(hid, '      ') end
  end
  local props = sortedIds(model.net.lights and model.net.lights.props)
  if #props > 0 then text('Trusses, poles and signs:') end
  for _, pid in ipairs(props) do
    local p = model.net.lights.props[pid]
    if selectable(string.format('      %s%s %s##ovp%s', sel.kind == 'prop' and sel.id == pid and '> ' or '',
      propName(p), pid:sub(2), pid)) then
      model.selection, model.lightSel = { kind = 'prop', id = pid }, {}
      editorModel.touch(model, 'select')
    end
  end
end

-- the selected thing with the way to it: Junction > Flow > Light, each step clickable
local function detailsPanel()
  local sel, l = model.selection, model.net.lights
  if not (sel and l) then text('Click a junction, Flow or light in the list or in the world to edit it.'); return end
  local gid = sel.kind == 'group' and sel.id or sel.groupId or (sel.kind == 'head' and l.heads[sel.id] and l.heads[sel.id].groupId)
  local g = gid and l.groups[gid]
  if g and sel.kind ~= 'group' then
    if imgui.Button(g.name .. '##crumbG') then selectGroup(gid); return end
    sameLine(); text('>'); sameLine()
  end
  if sel.kind == 'head' and l.heads[sel.id] then
    local f = lights.flowOfSections(model.net)[sel.id .. ':main']
    if f then
      for _, x in ipairs(f.all) do -- the open one, when the light is in several
        if ui.openFlow and x.id == ui.openFlow.id then
          for i, y in ipairs(g.flows) do if y.id == x.id then f = { groupId = gid, flowId = x.id, name = x.name, color = lights.flowColor(i) } end end
          break
        end
      end
      if colored(f.color, function() return imgui.Button(f.name .. '##crumbF') end) then selectFlow(f.groupId, f.flowId); return end
      sameLine(); text('>'); sameLine()
    end
    text(lights.sectionLabel(sel.id .. ':main'))
    headPanel(sel.id)
  elseif sel.kind == 'prop' and l.props[sel.id] then propPanel(sel.id)
  elseif sel.kind == 'group' and g then
    text('Junction'); groupPanel(gid)
  elseif sel.kind == 'flow' and g then
    text('Flow'); flowPanel(g, sel.id)
  else text('Click a junction, Flow or light in the list or in the world to edit it.') end
end

local function lightWarnings()
  local ws = lem.warnings(model)
  if #ws == 0 then return end
  imgui.Separator()
  colored(TODO_COLOR, function()
    text(string.format('Light warnings (%d)', #ws))
    for _, w in ipairs(ws) do text(w) end
  end)
end

local function lightsTab()
  saveRow()
  imgui.Separator()
  lightToolRow()
  imgui.Separator()
  selectionRow()
  imgui.Separator()
  overviewPanel()
  imgui.Separator()
  detailsPanel()
  lightWarnings()
end

-- switching tabs switches the tool set: Lights tools never run under the Roads tab, and back
-- Priority tab: every side connector (yield / stop / equal junction) with its yield priority
local PRIORITY_RULES = { yield = true, stop = true, equal = true }
local RULE_NAMES = { yield = 'yield', stop = 'stop', equal = 'equal junction' }
local function priorityTab()
  text('Yield priority: between two side connectors that both have a number, the LOWER number goes')
  text('first and never yields to the higher one. Both still give way to the main road (Right of way).')
  text('0 = off (the normal rules decide). Swap priority on a connector overrides these numbers for that pair.')
  local ids = {}
  for id, c in pairs(model.net.connectors) do if PRIORITY_RULES[c.rule] then ids[#ids + 1] = id end end
  table.sort(ids, function(a, b)
    local na, nb = tonumber(a:match('(%d+)$')) or 0, tonumber(b:match('(%d+)$')) or 0
    if na ~= nb then return na < nb end
    return a < b
  end)
  if #ids == 0 then text('No yield, stop or equal-junction connectors yet.') end
  local selId = editorModel.selectedConnector(model)
  for _, id in ipairs(ids) do
    local c = model.net.connectors[id]
    if imgui.Button('Select##prio' .. id) then editorModel.select(model, { kind = 'connector', id = id }) end
    sameLine()
    text(string.format('%s%s (%s): %s -> %s', id == selId and '> ' or '', id, RULE_NAMES[c.rule], c.fromLane, c.toLane))
    sameLine()
    if imgui.Button('-##prio' .. id) then editorModel.stepYieldPriority(model, id, -1) end
    sameLine()
    local n = editorModel.yieldPriority(model, id)
    text(n > 0 and tostring(n) or '0 (off)')
    sameLine()
    if imgui.Button('+##prio' .. id) then editorModel.stepYieldPriority(model, id, 1) end
  end
end

-- one undo step per finished edit: not while the mouse is down (a dragged slider or road is one step)
local function noteEdit()
  local now = os.clock()
  if model.drag or imgui.IsMouseDown(0) or model.rev == stepRev and now < stepAt then return end
  stepRev, stepAt = model.rev, now + STEP_S
  history.note(steps, model.net)
end

local function travel(which)
  if which == 'undo' and #model.draft > 0 then editorModel.undoPoint(model); return end -- a road being drawn
  local old = model.net
  local net = history[which](steps, old)
  if not net then return end
  editorModel.setNet(model, net)
  model.lightSel, model.lastMove, model.pendingJoin, model.pendingLink, model.pendingMore, model.extend = {}, nil, nil, nil, nil, nil
  ui.zBase = {}
  for _, id in ipairs(history.changedLights(old, net)) do lightsEdited(id) end
  lightsEdited(nil) -- the lamps run on this network from now on
  model.status = which == 'undo' and 'Undone' or 'Done again'
end

local function undoRow()
  for i, b in ipairs({ { 'Undo', 'undo', #steps.past + #model.draft }, { 'Redo', 'redo', #steps.future } }) do
    if i > 1 then sameLine() end
    local off = b[3] == 0 and imgui.BeginDisabled
    if off then imgui.BeginDisabled(true) end
    if imgui.Button(b[1] .. '##all') and b[3] > 0 then tryShown(b[1], travel, b[2]) end
    if off then imgui.EndDisabled() end
  end
  sameLine()
  text(string.format('%d back, %d forward', #steps.past + #model.draft, #steps.future))
end

local function setTab(tab)
  if ui.tab == tab then return end
  if model.drag and lightsActive() then lightRelease() end
  ui.tab = tab
  model.multi = false
  if tab == 'lights' and not isLightTool(model.tool) then lem.setTool(model, 'selectLight')
  elseif tab == 'roads' and isLightTool(model.tool) then editorModel.setTool(model, 'select'); model.pendingLink, model.pendingMore = nil, nil end
end

-- one tab: its body runs guarded, so EndTabItem always follows a BeginTabItem that returned true
local function tab(label, key, body)
  local okB, open = pcall(imgui.BeginTabItem, label, nil, 0)
  if not okB then tryShown(key, error, open); return end
  if not open then return end
  setTab(key == 'Lights tab' and 'lights' or 'roads')
  tryShown(key, body)
  try('imgui.EndTabItem', imgui.EndTabItem)
end

local function viewRow()
  if imgui.Button((ui.roadsHidden and 'Show roads' or 'Hide roads') .. '##view') then ui.roadsHidden = not ui.roadsHidden end
  sameLine()
  local v = checkbox('Hide by themselves when no tool is in use##view', ui.autoHide)
  if v ~= nil then ui.autoHide = v end
  v = sliderInput('Show roads within (m)##view', ui.maxDist, 50, 300, '%.0f')
  if v then ui.maxDist = v end
  if not ui.roadsHidden and not roadsShown() then text('Roads are hidden until you press a tool.') end
end

local function windowBody()
  errorLines() -- above the tabs: visible even when a tab body fails early
  undoRow()
  viewRow()
  local okB, open = pcall(imgui.BeginTabBar, '##revoTrafficTabs', 0)
  if not okB then tryShown('Tab bar', error, open); return end
  if not open then return end
  tab('Roads##revoTraffic', 'Roads tab', roadsTab)
  tab('Lights##revoTraffic', 'Lights tab', lightsTab)
  tab('Priority##revoTraffic', 'Priority tab', priorityTab)
  try('imgui.EndTabBar', imgui.EndTabBar)
end

-- ---------------------------------------------------------------- extension hooks
local function onEditorGui()
  try('level load', ensureLoaded)
  local okB, open = pcall(E.beginWindow)
  if not okB then logOnce('editor.beginWindow', open) end
  if okB and open then
    local ok, err = pcall(windowBody)
    if not ok then logOnce('gui:' .. tostring(err), 'window: ' .. tostring(err)) end
  end
  if okB then try('editor.endWindow', E.endWindow) end
  try('undo', noteEdit)
  try('lights rebuild', flushLightEdits)
  try('autosave', autosave)
  try('AI roads', ensureAiRoads)
  local visible = editModeActive or (try('editor.isWindowVisible', E.windowVisible) and true or false)
  if visible then try('overlay draw', drawOverlay) end
end

local function onEditorInitialized()
  local ok = try('editor registration', E.register, {
    onActivate = onEditModeActivate, onDeactivate = onEditModeDeactivate, onUpdate = onEditModeUpdate })
  -- kept on screen (not model.status, which clicks clear) until a registration succeeds
  ui.regError = (not ok) and 'Edit mode registration failed (see log): world clicks will not work' or nil
  try('level load', ensureLoaded)
end

local function onClientStartMission()
  loadedLevel, decalsFor, decalsAt = nil, nil, 0
  try('level load', ensureLoaded)
end

M.onEditorInitialized = onEditorInitialized
M.onEditorGui = onEditorGui
M.onClientStartMission = onClientStartMission
-- changes made since the last autosave check
local function flush() try('autosave', saveIfChanged) end
M.onClientEndMission = flush
M.onEditorDeactivated = flush
M.onExtensionUnloaded = flush
-- for the director / console
M.getModel = function() return model end
M.getNetwork = function() return model.net end

return M
