-- RevoTraffic lights runtime (glue): spawns the light props, ticks each group's controller,
-- switches lamps and hands the effective rules to the director.
--
-- lightsRuntime.build(net)            spawn every head (housing, a lit and a dark object per lens, side
--                                     boxes, plates) and prop; objects named revoTraffic_<id>_<part>
-- lightsRuntime.rebuild(net, id)      re-spawn one head or prop after an edit (gone: just deleted)
-- lightsRuntime.clear()               delete everything spawned
-- lightsRuntime.update(dt, vehicles) -> rules, lightInfo   (effectiveRules.compute)
--   vehicles: directorCore.vehicleSnapshotForDemand list; demand is recomputed only when a new
--   list is passed. Lamps are touched only when their on/off state changes.
-- lightsRuntime.getStates() -> { [sectionId] = state }   (for the overlay)
-- Every lit lens has a weak PointLight in front of it, stronger by day than at night (M.GLOW).
-- lightsRuntime.gameHour() -> 0..24 | nil
--
-- Engine calls (docs/beamng-api-notes.md, "Lights spike (Task 3) — results"):
--   createObject('TSStatic'), setField shapeName / collisionType / scale, setPosRot, registerObject;
--   objects are not added to the MissionGroup. Lamp technique T2: a lit and a dark lens, switched with
--   setHidden (showLamp is the only place that knows it).
-- Every engine call runs in a pcall; a failing object is logged once and never breaks the frame.
local lights = require('revoTraffic/lights')
local signalCore = require('revoTraffic/signalCore')
local effectiveRules = require('revoTraffic/effectiveRules')

local M = {}

M.ART = '/art/shapes/revoTraffic/'
M.PREFIX = 'revoTraffic_'
M.GLOW = { night = '0.3', day = '1', radius = '1.2', ahead = 0.3 } -- brightness; 2 was far too strong at dusk
M.DAY = { 7, 19 } -- hours
M.PLATE_W, M.PLATE_H = lights.PLATE_W, lights.PLATE_H

local GLOW_COLORS = { red = '1 0.08 0.05 1', amber = '1 0.55 0 1', green = '0.1 1 0.6 1' } -- gen_lights COLORS
local SYMBOLS = { plain = true, left = true, straight = true, right = true, straightLeft = true,
  straightRight = true, bicycle = true, pedStand = true, pedWalk = true }
local PROP_SHAPES = { pole = { 'rt_pole', 4, 'z' }, arm = { 'rt_arm', 3, 'x' }, gantry = { 'rt_gantry', 6, 'x' } }

local S = { net = nil, items = {}, ctl = {}, states = {}, time = 0, glow = M.GLOW.night, demand = {}, demandFor = nil }

-- ---------------------------------------------------------------- guards
local logged = {}
local function logOnce(key, msg)
  if logged[key] then return end
  logged[key] = true
  if log then log('W', 'revoTraffic', tostring(msg)) else print('[revoTraffic] ' .. tostring(msg)) end
end

local function findByName(name)
  if not (scenetree and scenetree.findObject) then return nil end
  local ok, o = pcall(scenetree.findObject, name)
  return ok and o or nil
end

-- delete by name: the engine may already have deleted the object (mission end), so never touch
-- a stale reference when the scene tree can be asked
local function deleteNamed(name, obj)
  local o
  if scenetree and scenetree.findObject then o = findByName(name) else o = obj end
  if o then
    local ok, err = pcall(function() o:delete() end)
    if not ok then logOnce('delete:' .. name, 'lights: deleting ' .. name .. ': ' .. tostring(err)) end
  end
end

-- quaternion for a rotation of `heading` degrees about +Z (lenses then face (-sin h, cos h))
local function rot(heading)
  local fx, fy = lights.forward(heading)
  if quatFromDir and vec3 then
    local ok, q = pcall(quatFromDir, vec3(fx, fy, 0), vec3(0, 0, 1))
    if ok and q then return q end
  end
  local h = math.rad(heading or 0) / 2
  return { x = 0, y = 0, z = math.sin(h), w = math.cos(h) }
end

local function spawnStatic(item, name, shape, pos, heading, scale)
  deleteNamed(name) -- leftover of an earlier session (Lua reload) with the same name
  local o
  local ok, err = pcall(function()
    o = createObject('TSStatic')
    if not o then error('createObject returned nil') end
    o:setField('shapeName', 0, M.ART .. shape .. '.dae')
    o:setField('collisionType', 0, 'None')
    o:setField('scale', 0, scale or '1 1 1')
    local q = rot(heading)
    o:setPosRot(pos.x, pos.y, pos.z, q.x, q.y, q.z, q.w)
    o:registerObject(name)
  end)
  if not ok then
    logOnce(name, 'lights: spawning ' .. name .. ' (' .. shape .. '): ' .. tostring(err))
    if o then pcall(function() o:delete() end) end
    return nil
  end
  item.names[#item.names + 1] = name
  return o
end

-- ---------------------------------------------------------------- lamp technique (T2)
-- a lit and a dark lens in the same place, one of them hidden: the lit one can be as bright as it likes
local function showLamp(lamp, on)
  if lamp.obj then lamp.obj:setHidden(not on) end
  if lamp.dark then lamp.dark:setHidden(on and lamp.obj ~= nil) end
end

local function switchLamp(lamp, on)
  lamp.lit = on
  local ok, err = pcall(showLamp, lamp, on)
  if not ok then logOnce(lamp.name, 'lights: switching ' .. lamp.name .. ': ' .. tostring(err)) end
  if lamp.glowObj then
    local ok, err = pcall(function() lamp.glowObj:setField('isEnabled', 0, on and '1' or '0') end)
    if not ok then logOnce(lamp.glowName, 'lights: switching ' .. lamp.glowName .. ': ' .. tostring(err)) end
  end
end

-- ---------------------------------------------------------------- glow
local function addGlow(lamp)
  if lamp.glowObj or not lamp.obj then return end
  local name = lamp.glowName
  deleteNamed(name)
  local o
  local ok, err = pcall(function()
    o = createObject('PointLight')
    if not o then error('createObject returned nil') end
    o:setField('color', 0, GLOW_COLORS[lamp.color])
    o:setField('radius', 0, M.GLOW.radius)
    o:setField('brightness', 0, S.glow)
    o:setField('castShadows', 0, '0')
    o:setField('isEnabled', 0, lamp.lit and '1' or '0')
    local p = lamp.glowPos
    if vec3 then o:setPosition(vec3(p.x, p.y, p.z))
    else o:setField('position', 0, string.format('%f %f %f', p.x, p.y, p.z)) end
    o:registerObject(name)
  end)
  if not ok then
    logOnce(name, 'lights: spawning ' .. name .. ': ' .. tostring(err))
    if o then pcall(function() o:delete() end) end
    return
  end
  lamp.glowObj = o
end

local function removeGlow(lamp)
  if not lamp.glowObj then return end
  deleteNamed(lamp.glowName, lamp.glowObj)
  lamp.glowObj = nil
end

-- lamps must shine against the sun by day; the same strength at night would hide the lenses
local function glowFor(hour) return hour and (hour >= M.DAY[1] and hour < M.DAY[2]) and M.GLOW.day or M.GLOW.night end
local function setGlow(brightness)
  if brightness == S.glow then return end
  S.glow = brightness
  for _, item in pairs(S.items) do
    for _, lamps in pairs(item.lamps) do
      for _, lamp in ipairs(lamps) do
        if lamp.glowObj then
          local ok, err = pcall(function() lamp.glowObj:setField('brightness', 0, brightness) end)
          if not ok then logOnce(lamp.glowName, 'lights: brightness of ' .. lamp.glowName .. ': ' .. tostring(err)) end
        end
      end
    end
  end
end

-- ---------------------------------------------------------------- spawning
local function lensSymbol(head, i, color)
  local s
  if head.kind == 'pedestrian' then s = (color == 'red') and 'pedStand' or 'pedWalk'
  elseif head.kind == 'bicycle' then s = 'bicycle'
  else s = head.lenses[i] end
  return SYMBOLS[s] and s or 'plain'
end

local function housingShape(head)
  if head.kind == 'pedestrian' then return 'rt_housing_2ped' end
  if #lights.housing(head).lenses == 1 then return 'rt_housing_1' end
  return 'rt_housing_3'
end

-- one housing with its lenses; ox, oz = local offset of the housing, scale = of its models; part = '' (main) | 'left' | 'right'
local function spawnHousing(item, head, spec, shape, ox, sectionId, part, size, symbolOf, oz, scale)
  oz = oz or 0
  local base = M.PREFIX .. head.id .. '_'
  spawnStatic(item, base .. (part == '' and 'housing' or (part .. 'Housing')), shape,
    lights.toWorld(head, ox, 0, oz), head.heading, scale)
  local lamps = {}
  local fx, fy = lights.forward(head.heading)
  for i, ln in ipairs(spec.lenses) do
    local suffix = (part == '') and ('lens' .. i) or (part .. 'Lens')
    local glowSuffix = (part == '') and ('glow' .. i) or (part .. 'Glow')
    local pos = lights.toWorld(head, ox + ln.x, ln.y, oz + ln.z)
    local shapeName = string.format('rt_lens_%d__rt_lens_%s_%s_', size, ln.color, symbolOf(i, ln.color))
    local o = spawnStatic(item, base .. suffix, shapeName .. 'lit', pos, head.heading, scale)
    local dark = spawnStatic(item, base .. suffix .. 'Dark', shapeName .. 'dark', pos, head.heading, scale)
    local lamp = { obj = o, dark = dark, name = base .. suffix, color = ln.color, lit = false, glowName = base .. glowSuffix,
      glowPos = { x = pos.x + fx * M.GLOW.ahead, y = pos.y + fy * M.GLOW.ahead, z = pos.z } }
    lamps[#lamps + 1] = lamp
    switchLamp(lamp, false)
    addGlow(lamp)
  end
  item.lamps[sectionId] = lamps
end

local function spawnHead(item, head)
  local main = lights.housing(head)
  local size = (head.kind == 'pedestrian' or head.kind == 'bicycle') and 200 or 300
  spawnHousing(item, head, main, housingShape(head), 0, head.id .. ':main', '', size,
    function(i, color) return lensSymbol(head, i, color) end)
  local side = lights.sideHousing()
  local k = string.format('%g', lights.SIDE_SCALE)
  local small = k .. ' ' .. k .. ' ' .. k
  for _, part in ipairs({ 'left', 'right' }) do
    local on = (part == 'left') and head.sideLeft or (part == 'right' and head.sideRight)
    if on then
      local ox = (part == 'left' and 1 or -1) * lights.sideX(head)
      spawnHousing(item, head, side, 'rt_housing_1', ox, head.id .. ':' .. part, part, 300,
        function() return part end, lights.sideZ(head), small)
    end
  end
  -- green arrow plates: beside the main housing (outside a side box on that side), centred on the green lens
  local greenZ = lights.greenZ(head)
  for _, part in ipairs({ 'left', 'right' }) do
    local on = (part == 'left') and head.plateLeft or (part == 'right' and head.plateRight)
    if on then
      local sideOn = (part == 'left') and head.sideLeft or head.sideRight
      local inner = sideOn and (lights.sideX(head) + side.w / 2) or (main.w / 2)
      local ox = (part == 'left' and 1 or -1) * (inner - lights.TOUCH + M.PLATE_W / 2)
      local name = M.PREFIX .. head.id .. '_plate' .. (part == 'left' and 'Left' or 'Right')
      spawnStatic(item, name, 'rt_plate_' .. part, lights.toWorld(head, ox, 0, greenZ + M.PLATE_H / 2), head.heading, small)
    end
  end
  local sp = lights.signPos(head)
  if sp then spawnStatic(item, M.PREFIX .. head.id .. '_sign', 'rt_sign_' .. (head.sign.arrow or 'straight'), sp, head.heading) end
end

local function fmtScale(x) return string.format('%g', x) end

local function spawnProp(item, prop)
  if prop.kind == 'sign' and prop.lanes then
    for i, part in ipairs(lights.boardParts(prop)) do
      spawnStatic(item, M.PREFIX .. prop.id .. '_board' .. i, part.shape, part.pos, prop.heading, part.k and ('1 1 ' .. fmtScale(part.k)))
    end
    return
  elseif prop.kind == 'sign' then
    for i, t in ipairs(lights.tableParts(prop)) do
      spawnStatic(item, M.PREFIX .. prop.id .. '_table' .. i, t.shape, t.pos, prop.heading)
    end
    spawnStatic(item, M.PREFIX .. prop.id .. '_prop', 'rt_sign_' .. (prop.arrow or 'straight'), prop.pos, prop.heading)
    return
  elseif prop.kind == 'truss' then
    for i, part in ipairs(lights.trussParts(prop)) do
      spawnStatic(item, M.PREFIX .. prop.id .. '_truss' .. i, part.shape, part.pos, (prop.heading or 0) + (part.turn or 0),
        part.axis == 'z' and ('1 1 ' .. fmtScale(part.k)) or (fmtScale(part.k) .. ' 1 1'))
    end
    return
  end
  local def = PROP_SHAPES[prop.kind]
  if not def then logOnce('propKind:' .. tostring(prop.kind), 'lights: unknown prop kind ' .. tostring(prop.kind)); return end
  local k = (tonumber(prop.length) or def[2]) / def[2]
  if not (k > 0) then k = 1 end
  local scale = (def[3] == 'z') and ('1 1 ' .. fmtScale(k)) or (fmtScale(k) .. ' 1 1')
  spawnStatic(item, M.PREFIX .. prop.id .. '_prop', def[1], prop.pos, prop.heading, scale)
end

local function removeItem(id)
  local item = S.items[id]
  if not item then return end
  for _, lamps in pairs(item.lamps) do
    for _, lamp in ipairs(lamps) do removeGlow(lamp) end
  end
  for _, name in ipairs(item.names) do deleteNamed(name) end
  S.items[id] = nil
end

local function spawnItem(net, id)
  local L = net.lights
  local item = { names = {}, lamps = {} }
  if L.heads[id] then spawnHead(item, L.heads[id])
  elseif L.props[id] then spawnProp(item, L.props[id])
  else return end
  S.items[id] = item
end

-- ---------------------------------------------------------------- public API
function M.clear()
  local ids = {}
  for id in pairs(S.items) do ids[#ids + 1] = id end
  for _, id in ipairs(ids) do removeItem(id) end
  S.items, S.ctl, S.states, S.net, S.demand, S.demandFor = {}, {}, {}, nil, {}, nil
end

function M.build(net)
  M.clear()
  S.net = net
  S.glow = glowFor(M.gameHour())
  local L = net and net.lights
  if not L then return end
  for id in pairs(L.heads or {}) do spawnItem(net, id) end
  for id in pairs(L.props or {}) do spawnItem(net, id) end
end

function M.rebuild(net, id)
  S.net = net
  removeItem(id)
  if net and net.lights then spawnItem(net, id) end
end

function M.getStates() return S.states end

-- Ruling L: time 0 = noon, 0.5 = midnight
function M.gameHour()
  if not (core_environment and core_environment.getTimeOfDay) then return nil end
  local ok, tod = pcall(core_environment.getTimeOfDay)
  if not ok or type(tod) ~= 'table' or type(tod.time) ~= 'number' then return nil end
  return (12 + tod.time * 24) % 24
end

function M.update(dt, vehicles)
  local net = S.net
  local L = net and net.lights
  if not L then S.states = {}; return {}, {} end
  dt = tonumber(dt) or 0
  S.time = S.time + dt
  local hour = M.gameHour()
  setGlow(glowFor(hour))
  if vehicles ~= S.demandFor then
    S.demand = effectiveRules.demand(net, vehicles or {})
    S.demandFor = vehicles
  end
  -- controllers
  local modes = {}
  for gid, g in pairs(L.groups or {}) do
    local gs = S.ctl[gid]
    if not gs then gs = signalCore.new(g); S.ctl[gid] = gs end
    signalCore.tick(g, gs, dt, S.demand, hour)
    modes[gid] = gs.mode
  end
  for gid in pairs(S.ctl) do if not L.groups[gid] then S.ctl[gid] = nil end end
  -- section states and the lamps they light
  local states, remaining, lampSets = {}, {}, {}
  for hid, h in pairs(L.heads) do
    local g = h.groupId and L.groups[h.groupId]
    local gs = g and S.ctl[g.id]
    if gs then
      local tm = g.timing or {}
      for _, sid in ipairs(lights.sections(net, hid)) do
        local st, rem = signalCore.sectionState(g, gs, sid)
        states[sid], remaining[sid] = st, rem
        -- flashing green starts with the lamp on; night amber flashes on the runtime clock
        local t = S.time
        if st == 'flashGreen' then t = (tm.flashGreenS or 3) - (rem or 0) end
        lampSets[sid] = signalCore.lamps(st, t, tm.flashHz)
      end
    end
  end
  S.states = states
  for _, item in pairs(S.items) do
    for sid, lamps in pairs(item.lamps) do
      local set = lampSets[sid]
      for _, lamp in ipairs(lamps) do
        local want = (set and set[lamp.color]) and true or false
        if want ~= lamp.lit then switchLamp(lamp, want) end
      end
    end
  end
  return effectiveRules.compute(net, states, modes, remaining)
end

return M
