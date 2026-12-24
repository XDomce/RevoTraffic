-- RevoTraffic: runtime traffic director (extension "revoTraffic_director").
-- Thin glue: all decisions live in revoTraffic/directorCore (pure, unit-tested with a simulated
-- vehicle stub). This file reads vehicles from the engine, runs directorCore.tick every
-- DECISION_DT seconds and turns its commands into vehicle-Lua calls (API notes items 3, 4, 7):
--   path    -> veh:queueLuaCommand("ai.startFollowing({path={ {x=,y=,z=,t=}... }}, nil, nil, 'neverReset')")  (scriptAI;
--              its default loopType 'alwaysReset' calls obj:requestReset(RESET_PHYSICS) on every new path)
--   hold    -> ai.setMode('stop')      (setSpeed(0) does not stop a scriptAI follower)
--   release -> ai.setMode('traffic')   (back to stock traffic)
-- Vehicle-side commands run inside a pcall in the vehicle; a failure comes back through
-- obj:queueGameEngineLua -> M.onVehicleCmdError (a GE pcall can't see vehicle Lua errors).
-- If a decision tick throws, every car is handed to stock traffic AI (setMode('traffic')) and the
-- director switches itself off.
--   respawn -> veh:setPositionRotation(x,y,z, qx,qy,qz,qw)
--   despawn -> veh:delete()
-- Traffic lights (revoTraffic/lightsRuntime): spawned from the network on load, ticked every frame
-- (also while the director is off), their effective rules handed to directorCore before each
-- decision tick; cleared on mission end.
-- Console: extensions.load('revoTraffic_director'); revoTraffic_director.spawnCars(10)
local M = {}

local network = require('revoTraffic/network')
local storage = require('revoTraffic/storage')
local overlay = require('revoTraffic/overlay')
local core = require('revoTraffic/directorCore')
local nearTraffic = require('revoTraffic/nearTraffic')
local lightsRuntime = require('revoTraffic/lightsRuntime')
local deadEnds = require('revoTraffic/deadEnds')

M.takeOverTraffic = true          -- take over stock traffic on our lanes (user-approved fallback: false)
M.detachSpawnedFromTraffic = true -- spawned pool cars: gameplay_traffic.removeTraffic(id) so stock traffic leaves them alone
M.fallbackModel = 'pickup'        -- core_vehicles.spawnNewVehicle model when the traffic pool can't spawn
M.spawnZ = 0.5                    -- m above the lane point when placing a car
M.showCarState = true             -- with the overlay on: phase text above controlled cars
M.SPAWN_WAIT = 10                 -- s to wait for gameplay_traffic.spawnTraffic vehicles to appear
M.staggerFrames = 4               -- a decision tick's cars are decided over this many frames (one snapshot)
M.STEP_MS = 4                     -- ms of deciding per frame (at least one car); the rest waits for the next frame
M.MAX_STATE_FAILS = 3             -- consecutive vehicle state read failures before a car is let go
M.HONK_S = 0.6                    -- s the horn stays on
M.debug = false                   -- console: log every path / respawn sent (revoTraffic_director.debug = true)

local S = {
  enabled = false, state = nil, net = nil, level = nil, acc = 0,
  overlayOn = false, draw = { key = nil, prims = {}, items = {} },
  traffic = nil,    -- the settings of getTraffic
  fps = nil, fill = nil, -- smoothed frame rate; { t, low, best, text } while filling
  pending = nil,    -- { spots = {...}, before = {id=true}, t = 0 }
  behaviour = nil,  -- add-on hooks (setBehaviour)
  gas = {},         -- vehicle id -> s until full throttle is sent again
  swapped = {},     -- vehicle id -> real time its car was exchanged
  horns = {},       -- vehicle id -> s until its horn goes off
  fails = {},       -- vehicle id -> consecutive state read failures
  lightRules = nil, lightInfo = nil, -- last lightsRuntime.update result
  demandVehicles = nil,              -- vehicles of the last decision tick, for light demand
}

-- ---------------------------------------------------------------- guards
local logged = {}
local function say(level, msg)
  if log then log(level, 'revoTraffic_director', tostring(msg)) else print('[revoTraffic_director] ' .. tostring(msg)) end
end
local function logOnce(key, msg)
  if logged[key] then return end
  logged[key] = true
  say('W', msg)
end
local function try(key, fn, ...)
  if type(fn) ~= 'function' then logOnce(key, key .. ': function not available'); return nil end
  local res = { pcall(fn, ...) }
  if not res[1] then logOnce(key, key .. ': ' .. tostring(res[2])); return nil end
  return unpack(res, 2)
end

-- ================================================================ ENGINE API (one place to fix names)
local E = {}
local guarded -- below
function E.levelDir()
  local lvl = getCurrentLevelIdentifier and getCurrentLevelIdentifier()
  if type(lvl) ~= 'string' or lvl == '' then return nil end
  return lvl
end
function E.obj(id)
  local o = be:getObjectByID(id)
  if not o and scenetree and scenetree.findObjectById then o = scenetree.findObjectById(id) end
  return o
end
local function T(v) return v and { x = v.x, y = v.y, z = v.z } or nil end
function E.vehicleState(veh)
  local pos = T(veh:getPosition())
  local vel = T(veh:getVelocity())
  local okD, dir = pcall(function() return veh:getDirectionVector() end) -- unverified; optional
  return pos, vel, okD and T(dir) or nil
end
function E.playerId()
  local p = be:getPlayerVehicle(0)
  return p and p:getID() or nil
end
function E.trafficIds()
  local out = {}
  if not gameplay_traffic then return out end
  if gameplay_traffic.getTrafficAiVehIds then
    local ok, ids = pcall(gameplay_traffic.getTrafficAiVehIds)
    if ok and type(ids) == 'table' then
      for _, id in ipairs(ids) do out[#out + 1] = id end
      if #out > 0 then return out end
    end
  end
  if gameplay_traffic.getTrafficData then
    local ok, data = pcall(gameplay_traffic.getTrafficData)
    if ok and type(data) == 'table' then
      for id in pairs(data) do out[#out + 1] = tonumber(id) or id end
    end
  end
  return out
end
-- every vehicle in the scene (parked cars, a car the player left, ...)
function E.allVehicleIds()
  local out = {}
  if be.getObjectCount and be.getObject then
    local okN, n = pcall(be.getObjectCount, be)
    if okN and type(n) == 'number' then
      for i = 0, n - 1 do
        local okO, o = pcall(be.getObject, be, i)
        if okO and o then
          local okI, id = pcall(o.getID, o)
          if okI and id then out[#out + 1] = id end
        end
      end
      return out
    end
  end
  if getAllVehicles then
    local ok, list = pcall(getAllVehicles)
    if ok and type(list) == 'table' then
      for _, o in ipairs(list) do
        local okI, id = pcall(o.getID, o)
        if okI and id then out[#out + 1] = id end
      end
    end
  end
  return out
end
-- a car the game's police system is using right now: chasing, blocking the road, or the one being chased
function E.busy(id)
  if not (gameplay_traffic and gameplay_traffic.getTrafficData) then return false end
  local ok, res = pcall(function()
    local t = gameplay_traffic.getTrafficData()[id]
    if not t then return false end
    local r = t.role or {}
    local f = r.flags or {}
    if r.name == 'police' then
      return f.pursuit or f.roadblock or f.busy or r.state == 'chase' or r.state == 'follow' or (r.targetPursuitMode or 0) > 0
    end
    return (t.pursuit and t.pursuit.mode or 0) ~= 0 or r.state == 'flee'
  end)
  return ok and res and true or false
end
-- our last command may have come after the game's own: the chase goes on
function E.rejoin(id)
  local veh, t = E.obj(id), gameplay_traffic.getTrafficData()[id]
  local mode = veh and t and t.role and ({ chase = 'chase', follow = 'follow', flee = 'flee' })[t.role.state]
  if mode then E.vehLua(veh, guarded(id, "ai.setMode('" .. mode .. "')")) end
end
function E.isPolice(id)
  local ok, res = pcall(function() return gameplay_traffic.getTrafficData()[id].role.name == 'police' end)
  return ok and res or false
end
function E.vehLua(veh, cmd) veh:queueLuaCommand(cmd) end
function E.rot(dir)
  return quatFromDir(vec3(dir.x, dir.y, dir.z), vec3(0, 0, 1))
end
function E.teleport(veh, pos, dir)
  local r = E.rot(dir)
  veh:setPositionRotation(pos.x, pos.y, pos.z + M.spawnZ, r.x, r.y, r.z, r.w)
end
function E.spawnPool(n) gameplay_traffic.spawnTraffic(n) end
-- the game's light traffic model (few parts, little detail): its configs, asked once
M.SIMPLE = 'simple_traffic'
local simpleConfigs
function E.simpleCar()
  if not simpleConfigs then
    simpleConfigs = {}
    pcall(function()
      for k, c in pairs(core_vehicles.getModel(M.SIMPLE).configs) do
        simpleConfigs[#simpleConfigs + 1] = 'vehicles/' .. M.SIMPLE .. '/' .. (type(c) == 'table' and c.key or k) .. '.pc'
      end
    end)
  end
  if #simpleConfigs == 0 then return nil end
  return M.SIMPLE, simpleConfigs[math.random(#simpleConfigs)]
end
function E.detach(id) gameplay_traffic.removeTraffic(id) end
function E.spawnVehicle(pos, dir, model, config)
  local veh = core_vehicles.spawnNewVehicle(model or M.fallbackModel, {
    config = config, pos = vec3(pos.x, pos.y, pos.z + M.spawnZ), rot = E.rot(dir), autoEnterVehicle = false, cling = true })
  if type(veh) == 'number' then veh = E.obj(veh) end
  return veh
end
-- a police car for spawnNewVehicle: model, config file
M.policeModel, M.policeConfig = 'fullsize', 'vehicles/fullsize/police.pc' -- when the game's list has none
local policeCars -- the list is slow to build: asked once
function E.policeCar()
  local found = policeCars or {}
  if not policeCars then policeCars = found
  pcall(function()
    for _, c in pairs(core_vehicles.getConfigList().configs) do
      if c['Config Type'] == 'Police' and c.model_key and c.key and M.POLICE_MODELS[c.model_key] then
        found[#found + 1] = { c.model_key, 'vehicles/' .. c.model_key .. '/' .. c.key .. '.pc' }
      end
    end
  end)
  end
  if M.policeCars and #M.policeCars > 0 then local c = M.policeCars[math.random(#M.policeCars)]; return c.model, c.config end
  local c = found[math.random(math.max(1, #found))] or { M.policeModel, M.policeConfig }
  return c[1], c[2]
end
-- list = { { model, config }, ... } to choose from instead of the game's; empty or nil = the game's
function M.setPoliceCars(list) M.policeCars = list end
M.POLICE_MODELS = { fullsize = true, etk800 = true, sunburst2 = true, sunburst = true, bastion = true, midsize = true, vivace = true, roamer = true }
function E.cameraPos()
  local p
  if getCameraPosition then p = getCameraPosition()
  elseif core_camera and core_camera.getPosition then p = core_camera.getPosition() end
  return T(p)
end
-- the ground and what stands on it, for the ways on from lanes that just end
function E.world()
  if not (castRayStatic and vec3) then return {} end
  local function hit(x, y, z, dx, dy, dz, max)
    local d = castRayStatic(vec3(x, y, z), vec3(dx, dy, dz), max)
    return type(d) == 'number' and d < max - 0.01 and d or nil
  end
  return {
    ground = function(x, y, z)
      local d = hit(x, y, z + 1.5, 0, 0, -1, 4)
      return d and z + 1.5 - d
    end,
    free = function(a, b)
      local d = math.sqrt((b.x - a.x) ^ 2 + (b.y - a.y) ^ 2 + (b.z - a.z) ^ 2)
      return d < 0.01 or not hit(a.x, a.y, a.z, (b.x - a.x) / d, (b.y - a.y) / d, (b.z - a.z) / d, d)
    end,
  }
end
function E.cameraDir()
  local ok, f = pcall(function() return core_camera.getForward() end)
  return ok and T(f) or nil
end
-- ================================================================ end of engine API

local function finite(x) return type(x) == 'number' and x == x and x ~= math.huge and x ~= -math.huge end
local function luaNum(x) return string.format('%.3f', x) end
-- vehicle-side errors are invisible to our pcall: the vehicle reports them back (spike: obj:queueGameEngineLua)
function guarded(id, body)
  return 'local ok, err = pcall(function() ' .. body .. ' end) if not ok then '
    .. 'obj:queueGameEngineLua("if revoTraffic_director then revoTraffic_director.onVehicleCmdError(' .. tostring(id)
    .. ', " .. string.format("%q", tostring(err)) .. ") end") end'
end
local function pathCommand(cmd)
  local parts = {}
  for i, p in ipairs(cmd.points) do
    if not (finite(p.x) and finite(p.y) and finite(p.z) and finite(p.t)) then return nil end
    parts[i] = '{x=' .. luaNum(p.x) .. ',y=' .. luaNum(p.y) .. ',z=' .. luaNum(p.z) .. ',t=' .. luaNum(p.t) .. '}'
  end
  local avoid = cmd.avoidCars and "'on'" or "'off'"
  return guarded(cmd.vehId, 'if ai.setAvoidCars then pcall(ai.setAvoidCars,' .. avoid .. ') end local P={'
    .. table.concat(parts, ',') .. '} ' .. M.LIVE_START .. " ai.startFollowing({path=P}, nil, nil, 'neverReset')")
end
-- Runs in the vehicle when the path arrives: the path was built from a snapshot that is a few
-- tenths of a second old, and scriptAI puts the car on the path's first point. Start the path at
-- the car's own position right now (closest point on the first segments), times shifted to match,
-- so a new path never pulls the car back.
M.LIVE_START = 'do local p=obj:getPosition() local bi,bf,bd=nil,0,math.huge '
  .. 'for i=1,math.min(#P-1,25) do local a,b=P[i],P[i+1] local dx,dy=b.x-a.x,b.y-a.y local L=dx*dx+dy*dy '
  .. 'local f=0 if L>1e-9 then f=math.max(0,math.min(1,((p.x-a.x)*dx+(p.y-a.y)*dy)/L)) end '
  .. 'local qx,qy=a.x+dx*f,a.y+dy*f local d=(p.x-qx)^2+(p.y-qy)^2 if d<bd then bd,bi,bf=d,i,f end end '
  .. 'if bi and bd<64 then local a,b=P[bi],P[bi+1] local t0=a.t+(b.t-a.t)*bf '
  .. 'local Q={{x=p.x,y=p.y,z=a.z+(b.z-a.z)*bf,t=0}} '
  .. 'for i=bi+1,#P do local q=P[i] if q.t-t0>0.05 then Q[#Q+1]={x=q.x,y=q.y,z=q.z,t=q.t-t0} end end '
  .. 'if #Q>=2 then P=Q end end end'

-- ---------------------------------------------------------------- network / state
-- ---------------------------------------------------------------- settings
M.SETTINGS = 'settings/revoTraffic.json'
local DEFAULTS = { near = false, radius = 250, target = 30, minFps = 35, simple = false }
local RANGE = { radius = { 100, 600 }, target = { 1, 100 }, minFps = { 15, 120 } }
local function merge(into, from)
  for k, d in pairs(DEFAULTS) do
    local v = from[k]
    if type(v) == type(d) and v == v then
      if RANGE[k] then v = math.max(RANGE[k][1], math.min(RANGE[k][2], v)) end
      into[k] = v
    end
  end
  return into
end
-- { near = cars that get far away come back near the camera, radius (m), target (cars), minFps, simple = light car models }
function M.getTraffic()
  if not S.traffic then
    S.traffic = merge({}, DEFAULTS)
    local ok, data = pcall(function() return jsonReadFile(M.SETTINGS) end)
    if ok and type(data) == 'table' then merge(S.traffic, data) end
  end
  return S.traffic
end
function M.setTraffic(fields)
  merge(M.getTraffic(), fields or {})
  if jsonWriteFile then try('settings', jsonWriteFile, M.SETTINGS, S.traffic, true) end
end

local function applyTraffic(st)
  local t = M.getTraffic()
  st.cfg.near = t.near and { radius = t.radius } or nil
  local pos = try('camera', E.cameraPos)
  st.focus = pos and { pos = pos, dir = E.cameraDir() } or nil
end

local function freshState(net)
  local st = core.newState(net, { takeOverTraffic = M.takeOverTraffic })
  st.cfg.behaviour = S.behaviour
  return st
end

local function resetLights()
  try('lights clear', lightsRuntime.clear)
  S.lightRules, S.lightInfo, S.demandVehicles = nil, nil, nil
end

local function loadNetwork()
  local lvl = E.levelDir()
  S.level = lvl
  resetLights()
  if not lvl then S.net, S.state = nil, nil; return false end
  local net, err = try('storage.load', storage.load, lvl)
  if err then say('E', 'saved network not loaded: ' .. tostring(err)) end
  net = net or network.new()
  S.net = net
  try('lights build', lightsRuntime.build, net)
  local n, none = try('dead ends', deadEnds.connect, net, E.world())
  if n and n + none > 0 then
    say('I', string.format('lanes that just end: cars drive on from %d of them; %d road ends have no way to another lane', n, none))
  end
  S.state = try('director state', freshState, net)
  if S.state then say('I', string.format('network for %s: %d roads', lvl, (function()
    local n = 0
    for _ in pairs(net.roads) do n = n + 1 end
    return n
  end)())) end
  return S.state ~= nil and core.hasRoads(net)
end

-- reload the saved network (after saving in the editor); controlled cars are kept and re-planned
function M.reload()
  local old = S.state
  loadNetwork()
  if old and S.state then
    for id, car in pairs(old.cars) do core.addCar(S.state, id, car.origin) end
  end
end

-- ---------------------------------------------------------------- commands
-- let go of one car: every car (taken over or ours) is handed to stock traffic AI, so nothing
-- is left standing in the road
local function letGo(id)
  local veh = E.obj(id)
  if not veh then return end
  try('vehicle release', E.vehLua, veh, guarded(id, "ai.setMode('traffic')"))
end

local function releaseAll()
  if not S.state then return end
  for id in pairs(S.state.cars) do letGo(id) end
  S.state.cars = {}
  S.state.pass = nil
end

local function execute(cmd)
  local veh = E.obj(cmd.vehId)
  if not veh then core.removeCar(S.state, cmd.vehId); return end
  if cmd.kind == 'path' then
    local text = pathCommand(cmd)
    if M.debug then say('I', string.format('car %s path (%s) %d points', tostring(cmd.vehId), tostring(cmd.reason), #cmd.points)) end
    if not text then logOnce('nonFinite', 'path with a non-finite number skipped'); return end
    local ok, err = pcall(E.vehLua, veh, text)
    if not ok then
      if cmd.takeover and M.takeOverTraffic then
        M.takeOverTraffic = false
        core.setTakeOver(S.state, false)
        logOnce('takeover', 'taking over stock traffic failed, takeOverTraffic=false: ' .. tostring(err))
      else
        logOnce('path', 'ai.startFollowing failed: ' .. tostring(err))
      end
    end
  elseif cmd.kind == 'hold' then
    try('ai.setMode(stop)', E.vehLua, veh, guarded(cmd.vehId, "ai.setMode('stop')"))
  elseif cmd.kind == 'signal' then
    -- the toggles are what the game's own AI uses; turnsignal: < 0 left, > 0 right
    try('turn signal', E.vehLua, veh, guarded(cmd.vehId, 'local t = tonumber(electrics.values.turnsignal) or 0 '
      .. (cmd.dir < 0 and 'if t >= 0 then electrics.toggle_left_signal() end' or cmd.dir > 0 and 'if t <= 0 then electrics.toggle_right_signal() end'
        or 'if t < 0 then electrics.toggle_left_signal() elseif t > 0 then electrics.toggle_right_signal() end')))
  elseif cmd.kind == 'honk' then
    try('horn', E.vehLua, veh, guarded(cmd.vehId, 'if electrics and electrics.horn then electrics.horn(true) end'))
    S.horns[cmd.vehId] = M.HONK_S
  elseif cmd.kind == 'release' then
    try('ai.setMode(release)', E.vehLua, veh,
      guarded(cmd.vehId, cmd.toPlayer and "ai.setMode('disabled')" or "ai.setMode('traffic')"))
  elseif cmd.kind == 'respawn' then
    if M.debug then say('I', string.format('car %s respawn to %s', tostring(cmd.vehId), tostring(cmd.laneId))) end
    if not (finite(cmd.pos.x) and finite(cmd.pos.y) and finite(cmd.pos.z) and finite(cmd.dir.x) and finite(cmd.dir.y)) then
      logOnce('nonFinite', 'respawn with a non-finite number skipped'); return
    end
    try('ai.setMode(stop)', E.vehLua, veh, guarded(cmd.vehId, "ai.setMode('stop')"))
    try('teleport', E.teleport, veh, cmd.pos, cmd.dir)
  elseif cmd.kind == 'despawn' then
    try('delete vehicle', function() veh:delete() end)
    core.removeCar(S.state, cmd.vehId)
  end
end

-- one snapshot of every vehicle. Player, our cars and stock traffic are flagged; anything else
-- (parked cars, a car the player left, props) is "unknown": counted like the player, never commanded.
-- Controlled cars whose state can't be read are listed in .missing (kept, retried); after
-- MAX_STATE_FAILS reads in a row they are let go.
-- count=true (decision ticks only) advances the read-failure counters
local function snapshot(count)
  local list, seen, missing = {}, {}, {}
  local pid = try('be:getPlayerVehicle', E.playerId)
  local traffic = {}
  for _, id in ipairs(E.trafficIds()) do traffic[id] = true end
  local function add(id)
    if id == nil or seen[id] then return end
    seen[id] = true
    local veh = E.obj(id)
    if not veh then return end
    local ok, pos, vel, dir = pcall(E.vehicleState, veh)
    local car = S.state.cars[id]
    if not ok or not pos then
      logOnce('vehicleState', 'vehicle state: ' .. tostring(pos))
      if car and not count then
        missing[id] = true
      elseif car then
        S.fails[id] = (S.fails[id] or 0) + 1
        if S.fails[id] >= M.MAX_STATE_FAILS then
          say('W', 'car ' .. tostring(id) .. ': state unreadable ' .. M.MAX_STATE_FAILS .. ' times, letting it go')
          letGo(id)
          core.removeCar(S.state, id)
          S.fails[id] = nil
        else
          missing[id] = true
        end
      end
      return
    end
    S.fails[id] = nil
    list[#list + 1] = { id = id, pos = pos, vel = vel or { x = 0, y = 0, z = 0 }, dir = dir,
      isPlayer = (id == pid) or nil, busy = (id ~= pid and traffic[id] and E.busy(id)) or nil, isTraffic = (traffic[id] and not car) or nil,
      unknown = (id ~= pid and not car and not traffic[id]) or nil }
  end
  add(pid)
  for id in pairs(S.state.cars) do add(id) end
  for id in pairs(traffic) do add(id) end
  for _, id in ipairs(E.allVehicleIds()) do add(id) end
  return { vehicles = list, missing = missing }
end

-- ---------------------------------------------------------------- spawning
local function trafficSet()
  local set = {}
  for _, id in ipairs(E.trafficIds()) do set[id] = true end
  return set
end

local function dist2(a, b) local dx, dy = a.x - b.x, a.y - b.y; return math.sqrt(dx * dx + dy * dy) end

-- n places for cars: near the camera while that is switched on, anywhere else for what does not fit there
local function pickSpots(vehicles, n, reserved)
  applyTraffic(S.state)
  local out, taken = {}, {}
  for _, p in ipairs(reserved) do taken[#taken + 1] = p end
  while #out < n do
    local spot = core.pickNear(S.state, vehicles, math.random, taken)
    if not spot then break end
    out[#out + 1], taken[#taken + 1] = spot, spot.pos
  end
  if #out < n then
    for _, sp in ipairs(core.pickSpawns(S.state, vehicles, n - #out, math.random, false, taken)) do out[#out + 1] = sp end
  end
  return out
end

-- one placement snapshot per frame, plus the spots filled since it was taken
local function placeSnap()
  if S.placeFrame ~= S.frame or not S.placeSnap then
    S.placeSnap, S.placed, S.placeFrame = snapshot(false), {}, S.frame
  end
  return S.placeSnap, S.placed
end

-- re-check a spot against this frame's snapshot (and the other pending spots); re-pick if it went stale
local function freshSpot(spot, exceptId, otherSpots)
  local snap, placed = placeSnap()
  local vehicles = {}
  for _, v in ipairs(snap.vehicles) do if v.id ~= exceptId then vehicles[#vehicles + 1] = v end end
  local reserved = {}
  for _, sp in ipairs(otherSpots or {}) do reserved[#reserved + 1] = sp.pos end
  for _, q in ipairs(placed) do reserved[#reserved + 1] = q end
  local ok, gap = true, S.state.cfg.near and nearTraffic.GAP or core.SPAWN_GAP
  for _, v in ipairs(vehicles) do if dist2(v.pos, spot.pos) < gap then ok = false end end
  for _, p in ipairs(reserved) do if dist2(p, spot.pos) < gap then ok = false end end
  if not ok then spot = pickSpots(vehicles, 1, reserved)[1] end
  if spot then placed[#placed + 1] = spot.pos end
  return spot
end

local function placeSpawned(veh, spot, origin)
  local id = veh:getID()
  try('teleport', E.teleport, veh, spot.pos, spot.dir)
  core.addCar(S.state, id, origin or 'spawned', spot.laneId, spot.s)
end

local function spawnFallback(spots, simple)
  for i, spot0 in ipairs(spots) do
    local rest = {}
    for j = i + 1, #spots do rest[#rest + 1] = spots[j] end
    local spot = freshSpot(spot0, nil, rest)
    local veh = spot and try('core_vehicles.spawnNewVehicle', E.spawnVehicle, spot.pos, spot.dir, unpack(simple and { E.simpleCar() } or {}))
    if veh then core.addCar(S.state, veh:getID(), 'spawned', spot.laneId, spot.s) end
  end
end

local function updatePending(dt)
  local p = S.pending
  if not p then return end
  p.t = p.t + dt
  for _, id in ipairs(E.trafficIds()) do
    if #p.spots == 0 then break end
    if not p.before[id] and not S.state.cars[id] then
      local veh = E.obj(id)
      if veh then
        local spot = freshSpot(table.remove(p.spots, 1), id, p.spots)
        local police = E.isPolice(id) -- stays with the game's traffic, or it could never chase anybody
        if M.detachSpawnedFromTraffic and not police then try('gameplay_traffic.removeTraffic', E.detach, id) end
        if spot then placeSpawned(veh, spot, police and 'traffic')
        else
          say('W', 'spawnCars: no free lane position 30 m from other vehicles any more, removing the spawned car')
          try('delete vehicle', function() veh:delete() end)
        end
      end
    end
  end
  if #p.spots == 0 then S.pending = nil
  elseif p.t > M.SPAWN_WAIT then
    logOnce('spawnPool', string.format('gameplay_traffic.spawnTraffic: %d vehicles did not appear, spawning %s instead',
      #p.spots, M.fallbackModel))
    spawnFallback(p.spots)
    S.pending = nil
  end
end

function M.spawnCars(n)
  n = math.max(1, math.floor(tonumber(n) or 1))
  if not S.state then loadNetwork() end
  if not S.state or not core.hasRoads(S.net) then logOnce('spawnNoNet', 'spawnCars: no RevoTraffic network on this level'); return 0 end
  if not S.enabled then M.setEnabled(true) end
  local snap = snapshot(false)
  local reserved = {}
  if S.pending then for _, sp in ipairs(S.pending.spots) do reserved[#reserved + 1] = sp.pos end end
  local spots = pickSpots(snap.vehicles, n, reserved)
  if #spots == 0 then say('W', 'spawnCars: no free lane position 30 m from other cars'); return 0 end
  if #spots < n then say('W', string.format('spawnCars: only %d free positions for %d cars', #spots, n)) end
  if M.getTraffic().simple then
    if E.simpleCar() then S.note = nil; spawnFallback(spots, true); return #spots end
    S.note = 'This game has no simple cars: normal ones are used.'
  else S.note = nil end
  local poolOk = gameplay_traffic and type(gameplay_traffic.spawnTraffic) == 'function'
  if poolOk then
    local before = trafficSet()
    local ok, err = pcall(E.spawnPool, #spots)
    if not ok then logOnce('spawnPool', 'gameplay_traffic.spawnTraffic: ' .. tostring(err)) end
    if ok then
      local p = S.pending or { spots = {}, before = before, t = 0 }
      for _, sp in ipairs(spots) do p.spots[#p.spots + 1] = sp end
      p.t = 0
      S.pending = p
      return #spots
    end
  end
  spawnFallback(spots)
  return #spots
end

-- ---------------------------------------------------------------- filling the roads
-- Cars come one at a time until there are enough or the frame rate gets too low; while it stays low some go again.
M.FILL_S, M.LOW_S = 2, 5     -- s between two cars / of a low frame rate before one goes
M.FILL_KEEP = 10             -- cars that always stay
function M.fill(on)
  S.fill = on and { t = 0, low = 0, best = 0 } or nil
  if on and not S.enabled then M.setEnabled(true) end
end

local function ownCars()
  local n, near = 0, 0
  local cam = S.state and S.state.focus
  for _, c in pairs(S.state and S.state.cars or {}) do
    n = n + 1
    if cam and c.lastPos and dist2(c.lastPos, cam.pos) <= M.getTraffic().radius then near = near + 1 end
  end
  return n, near
end

function M.fillStatus()
  local n, near = ownCars()
  return { count = n, near = near, fps = S.fps, text = S.fill and S.fill.text, active = S.fill ~= nil, note = S.note }
end

local function updateFill(dtReal)
  local dt = math.min(tonumber(dtReal) or 0, 0.25) -- one long frame (a car being loaded) is no low frame rate
  if dt <= 0 then return end
  S.frameT = S.frameT and S.frameT + (dt - S.frameT) * math.min(1, dt / 1.5) or dt
  S.fps = 1 / S.frameT
  local f, t = S.fill, M.getTraffic()
  if not f then return end
  local n = ownCars()
  f.t, f.best = f.t + dt, math.max(f.best, n)
  f.low = S.fps < t.minFps and f.low + dt or 0
  if f.low >= M.LOW_S then
    f.low, f.stopped = 0, true
    f.text = string.format('stopped: %.0f fps is under your %d', S.fps, t.minFps)
    local id = n > math.max(M.FILL_KEEP, math.ceil(f.best / 2)) and core.farCar(S.state, 100)
    if id then M.removeCar(id) end
  elseif not f.stopped and n >= t.target then f.text = 'full'
  elseif not f.stopped then
    f.text = 'filling'
    if f.t >= M.FILL_S and not S.pending and S.fps >= t.minFps then
      f.t = 0
      if M.spawnCars(1) == 0 then f.text = 'no free place on the roads right now' end
    end
  end
end

-- a police car starts somewhere on our lanes and belongs to us; the add-on's directive.goal takes it to pos.
-- unit = one of ours that is free: it is moved when nobody looks, or drives from where it is; nothing is loaded.
-- Returns its id, or nil and why not
function M.sendPolice(pos, unit)
  if not S.enabled or not S.state then return nil, 'the traffic director is off' end
  local snap, reserved = snapshot(false), {}
  if S.pending then for _, sp in ipairs(S.pending.spots) do reserved[#reserved + 1] = sp.pos end end
  local cam = try('camera', E.cameraPos)
  local spot = core.pickToward(S.state, snap.vehicles, pos, cam, math.random, reserved)
  local old = unit and S.state.cars[unit] and E.obj(unit)
  if old then
    local p = S.state.cars[unit].lastPos
    if spot and p and cam and dist2(p, cam) > core.SEND_SIGHT then placeSpawned(old, spot, 'spawned') end
    return unit
  end
  if not spot then return nil, 'no road leads there' end
  local model, config = E.policeCar()
  local veh = try('police car', E.spawnVehicle, spot.pos, spot.dir, model, config)
  if not veh then return nil, 'the game did not spawn ' .. config end
  core.addCar(S.state, veh:getID(), 'spawned', spot.laneId, spot.s)
  return veh:getID()
end

-- a wreck disappears: the car starts again, repaired, somewhere else on our lanes
function M.moveAway(id)
  local car, veh = S.state and S.state.cars[id], E.obj(id)
  if not car or not veh then return end
  local spot = pickSpots(snapshot(false).vehicles, 1, {})[1]
  if not spot then return end
  try('teleport', E.teleport, veh, spot.pos, spot.dir)
  try('repair', E.vehLua, veh, guarded(id, 'obj:requestReset(RESET_PHYSICS)'))
  core.addCar(S.state, id, car.origin, spot.laneId, spot.s)
end

-- the driver gets another car, at the same place. True when it worked
function M.swapCar(id, model, config)
  local car, veh = S.state and S.state.cars[id], E.obj(id)
  if not car or not veh or not car.laneId or car.connId or car.off then return false end
  S.swapped[id] = os.clock()
  local ok, new = pcall(core_vehicles.replaceVehicle, model, { config = config }, veh)
  if not ok then logOnce('swap', 'core_vehicles.replaceVehicle: ' .. tostring(new)); return false end
  local nid = type(new) == 'number' and new or new and new.getID and new:getID() or id
  if nid ~= id then core.removeCar(S.state, id) end
  core.addCar(S.state, nid, car.origin, car.laneId, car.s) -- its Lua is new: everything is sent again
  return true
end

function M.removeCar(id)
  if not (S.state and S.state.cars[id]) then return end
  execute({ kind = 'despawn', vehId = id })
end

-- ---------------------------------------------------------------- overlay
local TEXT_BG
local function V(p) return vec3(p.x, p.y, p.z) end
local function CF(c) return ColorF(c.r, c.g, c.b, c.a) end
local function CI(c)
  local function b(x) return math.max(0, math.min(255, math.floor(x * 255 + 0.5))) end
  return color(b(c.r), b(c.g), b(c.b), b(c.a))
end
local function convert(p)
  if p.kind == 'line' then return { 1, V(p.a), V(p.b), CF(p.color) }
  elseif p.kind == 'sphere' then return { 2, V(p.p), p.r, CF(p.color) }
  elseif p.kind == 'tri' then return { 3, V(p.a), V(p.b), V(p.c), CI(p.color) }
  else return { 4, V(p.p), String(p.text), CF(p.color) } end
end

local function drawOverlay()
  if not S.net then return end
  local cam = E.cameraPos()
  local camKey = cam and (math.floor(cam.x / 25) .. ',' .. math.floor(cam.y / 25) .. ',' .. math.floor(cam.z / 25)) or '-'
  if camKey ~= S.draw.key then
    S.draw.prims = overlay.build(S.net, { opacity = 0.35, showLabels = true, camPos = cam, maxDist = overlay.MAX_DIST,
      cache = S.draw.items, convert = convert })
    S.draw.key = camKey
  end
  if not TEXT_BG then TEXT_BG = ColorI(0, 0, 0, 160) end
  local dd = debugDrawer
  for _, q in ipairs(S.draw.prims) do
    local k = q[1]
    if k == 1 then dd:drawLine(q[2], q[3], q[4])
    elseif k == 2 then dd:drawSphere(q[2], q[3], q[4])
    elseif k == 3 then
      dd:drawTriSolid(q[2], q[3], q[4], q[5])
      dd:drawTriSolid(q[2], q[4], q[3], q[5])
    else dd:drawTextAdvanced(q[2], q[3], q[4], true, false, TEXT_BG) end
  end
  if M.showCarState and S.state then
    local white = ColorF(1, 1, 1, 1)
    for id, car in pairs(S.state.cars) do
      local p, d = car.lastPos, car.debug
      if p and d and (not cam or (p.x - cam.x) ^ 2 + (p.y - cam.y) ^ 2 + (p.z - cam.z) ^ 2 < 60 ^ 2) then
        local txt = string.format('%s %s%s%s', tostring(id), tostring(d.phase), d.waitingFor and (' wait ' .. tostring(d.waitingFor)) or '',
          d.creep and ' creep' or '')
        dd:drawTextAdvanced(vec3(p.x, p.y, p.z + 2.5), String(txt), white, true, false, TEXT_BG)
      end
    end
  end
end

-- ---------------------------------------------------------------- public API
-- racing cars floor it: car.gas (directorCore) -> full throttle, renewed every second, and always taken back
M.GAS_AGAIN = 1
local function pedals(dt)
  local cars = S.enabled and S.state and S.state.cars or {}
  for id, t in pairs(S.gas) do
    if not (cars[id] and cars[id].gas) then
      S.gas[id] = nil
      local veh = E.obj(id)
      if veh then try('gas', E.vehLua, veh, guarded(id, 'if electrics.values.throttleOverride == 1 then electrics.values.throttleOverride = nil end')) end
    else S.gas[id] = t - dt end
  end
  for id, car in pairs(cars) do
    if car.gas and (S.gas[id] or 0) <= 0 then
      S.gas[id] = M.GAS_AGAIN
      local veh = E.obj(id)
      if veh then try('gas', E.vehLua, veh, guarded(id, 'local e = electrics.values if (tonumber(e.gearIndex) or 1) >= 0 then e.throttleOverride = 1 '
        .. 'elseif e.throttleOverride == 1 then e.throttleOverride = nil end')) end
    end
  end
end

function M.setEnabled(on)
  on = on and true or false
  if on and not S.state then loadNetwork() end
  if not on and S.enabled then releaseAll() end
  if not on then S.demandVehicles = nil end -- no decision ticks: no fresh vehicles for light demand
  S.enabled = on and S.state ~= nil
  if not S.enabled then pedals(0) end
  S.acc = 0
  say('I', 'traffic director ' .. (S.enabled and 'enabled' or 'disabled'))
  return S.enabled
end

function M.setOverlay(on)
  S.overlayOn = on and true or false
  if S.overlayOn and not S.net then loadNetwork() end
end

function M.isEnabled() return S.enabled end
function M.getLightStates() return lightsRuntime.getStates() end
function M.getState() return S.state end
function M.whereIs(id) return S.state and core.where(S.state, id) or nil end
function M.getCarInfo(id) return S.state and core.carInfo(S.state, id) or nil end

-- Behaviour add-on (RevoBehaviours): b = { traits, mistake, broke, directive } as in directorCore, nil = none.
-- An error in the add-on switches the add-on off, never the traffic.
function M.setBehaviour(b)
  local safe
  if b then
    safe = {}
    for _, k in ipairs({ 'traits', 'mistake', 'broke', 'directive' }) do
      if type(b[k]) == 'function' then
        safe[k] = function(...)
          if S.behaviour ~= safe then return nil end
          local ok, res = pcall(b[k], ...)
          if ok then return res end
          say('E', 'behaviour add-on switched off after an error: ' .. tostring(res))
          M.setBehaviour(nil)
        end
      end
    end
  end
  S.behaviour = safe
  if S.state then S.state.cfg.behaviour = safe end
end
-- load the add-on when it is installed
local function loadAddOn()
  local file = '/lua/ge/extensions/revoBehaviours/manager.lua'
  if FS and FS.fileExists and FS:fileExists(file) and extensions and extensions.load then
    extensions.load('revoBehaviours_manager')
  end
end

-- ---------------------------------------------------------------- extension hooks
-- keep running when a level is (re)loaded; the game drops extensions in the default mode
function M.onInit()
  if setExtensionUnloadMode then try('setExtensionUnloadMode', setExtensionUnloadMode, M, 'manual') end
end

-- the exported AI roads are not part of the level file, so they are made again on every level load
local function exportRoads() try('DecalRoad export', storage.exportDecalRoads, S.net) end

function M.onExtensionLoaded()
  try('RevoBehaviours', loadAddOn)
  if E.levelDir() then
    local hasRoads = loadNetwork()
    if hasRoads then exportRoads(); M.setEnabled(true) end
  end
end

function M.onClientStartMission()
  S.pending, S.fill = nil, nil
  local hasRoads = loadNetwork()
  S.enabled = false
  if hasRoads then exportRoads(); M.setEnabled(true) end
end

function M.onClientEndMission()
  resetLights()
  S.enabled, S.state, S.net, S.pending = false, nil, nil, nil
  S.fails = {}
  S.draw = { key = nil, prims = {}, items = {} }
end

function M.onExtensionUnloaded() resetLights() end

function M.onVehicleDestroyed(id)
  if S.swapped[id] and os.clock() - S.swapped[id] < 2 and E.obj(id) then return end -- exchanged, not gone
  if S.state then core.removeCar(S.state, id) end
end

-- the director failed: no car may stay frozen on a dead director
local function failSafe(err)
  say('E', 'traffic director stopped after an error: ' .. tostring(err))
  pcall(releaseAll)
  S.enabled = false
  pcall(pedals, 0)
end

local function runCommands(cmds)
  for _, c in ipairs(cmds or {}) do
    local ok, err = pcall(execute, c)
    if not ok then logOnce('exec:' .. c.kind, 'command ' .. c.kind .. ': ' .. tostring(err)) end
  end
end

local function flushLog()
  for _, msg in ipairs(S.state.log) do say('I', msg) end
  S.state.log = {}
end

local function decide()
  local st = S.state
  local cmds = {}
  if not st.pass and S.acc >= core.DECISION_DT then
    local tickDt = S.acc
    S.acc = 0
    if st.cfg.takeOverTraffic ~= M.takeOverTraffic then core.setTakeOver(st, M.takeOverTraffic) end
    -- pending spawn spots are reserved for respawns too
    st.extraReserved = {}
    if S.pending then for _, sp in ipairs(S.pending.spots) do st.extraReserved[#st.extraReserved + 1] = sp.pos end end
    applyTraffic(st)
    if S.lightRules then core.setEffectiveRules(st, S.lightRules, S.lightInfo) end
    local snap = snapshot(true)
    for _, v in ipairs(snap.vehicles) do if v.busy and st.cars[v.id] then try('back to the chase', E.rejoin, v.id) end end
    cmds = core.tickBegin(st, snap, tickDt, math.random)
    S.demandVehicles = core.vehicleSnapshotForDemand(st)
  end
  if st.pass then
    local n = #st.pass.ids
    local frames = math.max(1, M.staggerFrames) * (n > 20 and 2 or 1)
    local t0 = os.clock()
    for _ = 1, math.max(1, math.ceil(n / frames)) do
      for _, c in ipairs((core.tickStep(st, 1))) do cmds[#cmds + 1] = c end
      if not st.pass or (os.clock() - t0) * 1000 > M.STEP_MS then break end
    end
  end
  return cmds
end

local function updateLights(dt)
  local rules, info = try('lights update', lightsRuntime.update, dt, S.demandVehicles)
  if rules then S.lightRules, S.lightInfo = rules, info end
end

local function update(dtReal, dtSim)
  if S.overlayOn then try('overlay draw', drawOverlay) end
  local dt = tonumber(dtSim) or 0
  if dt > 0 and S.net then updateLights(dt) end -- lamps run while the director is off too
  if not S.enabled or not S.state then return end
  if dt <= 0 then return end -- paused
  S.frame = (S.frame or 0) + 1
  for id, t in pairs(S.horns) do
    S.horns[id] = t - dt
    if t <= dt then
      S.horns[id] = nil
      local veh = E.obj(id)
      if veh then try('horn', E.vehLua, veh, guarded(id, 'if electrics and electrics.horn then electrics.horn(false) end')) end
    end
  end
  try('spawn', updatePending, dt)
  try('fill', updateFill, dtReal)
  S.acc = S.acc + dt
  local ok, cmds = pcall(decide)
  if not ok then failSafe(cmds); return end
  flushLog()
  runCommands(cmds)
  pedals(dt)
end

-- how long our part of a frame takes; the slowest one is shown in the RevoBehaviours window
M.SLOW_MS, M.slow = 25, nil
local slowSaid = 0
function M.onUpdate(dtReal, dtSim)
  local t0 = os.clock()
  update(dtReal, dtSim)
  local ms = (os.clock() - t0) * 1000
  if ms < M.SLOW_MS then return end
  if not M.slow or ms > M.slow.ms then M.slow = { what = 'traffic director', ms = ms } end
  slowSaid = slowSaid + 1
  if slowSaid <= 20 then say('I', string.format('slow step: %.0f ms', ms)) end
end

-- reply channel from vehicle Lua (see guarded): a vehicle-side command failed
function M.onVehicleCmdError(id, msg)
  local car = S.state and S.state.cars[id]
  if car and car.origin == 'traffic' then
    if M.takeOverTraffic then
      M.takeOverTraffic = false
      if S.state then core.setTakeOver(S.state, false) end -- the next tick releases every taken-over car
      logOnce('takeover', 'taking over stock traffic failed in vehicle ' .. tostring(id) .. ' (' .. tostring(msg)
        .. '): takeOverTraffic=false')
    end
  else
    logOnce('vehcmd:' .. tostring(msg), 'vehicle ' .. tostring(id) .. ' command failed: ' .. tostring(msg))
  end
end

return M
