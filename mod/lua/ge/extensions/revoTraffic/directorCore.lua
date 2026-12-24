-- Traffic director core: everything the runtime director decides, as pure logic.
-- Pure: no BeamNG globals. The glue (revoTraffic/director.lua) feeds snapshots and executes commands.
--
-- state = directorCore.newState(net, opts)
-- cmds  = directorCore.tick(state, snapshot, dt, rng)
--   snapshot = { vehicles = { { id, pos={x,y,z}, vel={x,y,z}, dir={x,y,z}?, isPlayer?, isTraffic? } } }
--     (one snapshot per decision tick; dt is the same for every car this tick)
--   rng() -> [0,1)
--   cmds[i] = one of
--     { kind="path",    vehId, points={ {x,y,z,t}... }, avoidCars=bool, takeover=bool, sig }
--         -> ai.startFollowing({path=points}) (scriptAI, t = seconds from now)
--     { kind="hold",    vehId }            -> ai.setMode('stop'); sent once within HOLD_SEND_DIST of the hold point
--     { kind="release", vehId, toPlayer? } -> give a taken-over car back to stock traffic: ai.setMode('traffic')
--                                             (toPlayer: the player switched into it: switch its AI off)
--     { kind="respawn", vehId, pos, dir, laneId, s } -> teleport (pos on the lane, facing dir), car waits for a path
--     { kind="signal",  vehId, dir }     -> turn signal: -1 left, 1 right, 0 off
--     { kind="despawn", vehId }            -> delete the vehicle (respawn found no free spot)
--   A path is (re)sent only when its signature (element, plan, hold point, leader, creep) changes,
--   or every RESEND_S seconds; a held car gets nothing until its hold moves away (then a path = release).
--
-- directorCore.locate(net, pos, vel, opts) -> { laneId, s, d } | { connId, s, d } | nil
--   lanes/connectors within width/2 + 1 m whose tangent is within 45 deg of the heading
--   (velocity when moving, opts.dir when standing, no heading check without either).
-- directorCore.addCar(state, id, origin, laneId?, s?)   origin = "spawned" | "traffic"
-- directorCore.removeCar(state, id)
-- directorCore.pickSpawns(state, vehicles, n, rng, atStart) -> { {laneId, s, pos, dir} ... }, >= SPAWN_GAP apart
-- directorCore.scriptPath(raw, opts) -> points {x,y,z,t}  (raw = { {pos, speedKmh}... } 2 m apart)
-- directorCore.setEffectiveRules(state, map, lightInfo)  (glue, before tickBegin)
--   map[connId] = effective rule (effectiveRules.compute); connectors not in it keep c.rule.
--   Priorities of the conflict entries of connectors whose rule changed are recomputed in place
--   (conflicts.updateRules); an unchanged map costs one pass over it.
-- directorCore.vehicleSnapshotForDemand(state) -> { {id, pos, laneId?, s?, connId?, speed, planConnId?}... }
--   every vehicle of the last tick, for effectiveRules.demand
-- state.log: list of strings for the glue to print (it empties the list).
local vec = require('revoTraffic/vec')
local spline = require('revoTraffic/spline')
local network = require('revoTraffic/network')
local connectors = require('revoTraffic/connectors')
local conflicts = require('revoTraffic/conflicts')
local route = require('revoTraffic/route')
local goal = require('revoTraffic/goal')
local rules = require('revoTraffic/rules')

local nearTraffic = require('revoTraffic/nearTraffic')
local M = {}

M.DECISION_DT = 0.25     -- s between decision ticks (glue)
M.HORIZON = 150          -- m of path sent
M.FAR_HORIZON = 400      -- m: the most, for a racing car at full speed
M.RESEND_S = 2.0         -- s: unchanged paths are refreshed at most this often ...
M.RESEND_FRAC = 0.5      -- ... and only once this share of the sent path's time has run out
M.HOLD_SEND_DIST = 2.0   -- m: setMode('stop') once this close to the hold point ...
M.HOLD_SEND_SPEED = 1.0  -- m/s ... and this slow (or within HOLD_SEND_NEAR); else the braking path does it
M.HOLD_SEND_NEAR = 0.5
M.HOLD_RELEASE_DIST = 3.5 -- m: a held car is released when its hold moves farther than this
M.MIN_T_SPEED = 1.0      -- m/s floor when turning distance into scriptAI time
M.BRAKE = 4.5            -- m/s^2 (same as rules)
M.COMFORT_DECEL = 3.5    -- m/s^2: planned stops and slowing for curves (confident driver)
M.BRAKE_MAX = 7.0        -- m/s^2: firmest planned braking when a stop comes up late
M.STOP_TAU = 0.6         -- s: the last metres before a stop roll out (speed ~ remaining / STOP_TAU)
M.ACCEL = 2.5            -- m/s^2 assumed when building the time profile
M.LAT_ACC = 4.0          -- m/s^2 lateral: curve speed cap sqrt(LAT_ACC * radius)
M.FOLLOW_GAP = 6.5       -- m centre to centre behind a stopped leader
M.HEADWAY = 0.35         -- s extra gap per m/s of a moving leader
M.REACTION = 0.5         -- s command latency + decision interval allowed for in speed profiles
-- Speed limits are not braked for: a driver gives gas to a bit over the limit, lifts off, rolls to a bit
-- under it and gives a little gas again. Ranges are redrawn per car every time it changes over.
M.CRUISE_HI = { 1.02, 1.12 }   -- x limit: lifts off here
M.CRUISE_LO = { 0.88, 0.98 }   -- x limit: gas again here
M.CRUISE_GAS = { 0.25, 0.7 }   -- m/s^2: light gas between the two
M.CRUISE_COAST = { 0.35, 0.6 } -- m/s^2: rolling off the gas
M.COAST_FAR = 1.0              -- m/s^2: ... when more than 25 % over the limit (engine braking)
M.CAR_HALF_LEN = 2.3     -- m (4.6 x 1.9 m footprint)
M.CAR_HALF_WID = 0.95
M.LEADER_MARGIN = 0.35   -- m: footprints closer than this to our swept path count as on it
M.CROSS_SPEED = 2.0      -- m/s: a car this fast moving across our path is crossing traffic ...
M.CROSS_CLEAR_MARGIN = 1.0 -- s ... ignored as a leader if it is off our path this long before we get there
M.ZONE_R = 8.0           -- m: laneCross / join zone around the conflict point
M.APPROACH_MARGIN = 10.0 -- m: approach = braking distance + this
M.CROSS_HOLD_BACK = 8.0  -- m (centre) before a laneCross point where a main-lane car holds
M.JOIN_HOLD_BACK = 12.0  -- m (centre) before a join point: car length + margin behind the joiner
M.AT_LINE = 3.0          -- m: as rules.AT_LINE; overshooting a held line by less is still "at the line"
M.RAW_REBUILD_M = 15.0   -- m: cached raw path is rebuilt after the car moved this far on it
M.MUTUAL_S = 3.0       -- s two cars stand in each other's way before one squeezes past
M.HOLD_TIMEOUT = 20.0    -- s holding behind a stationary blocker before creeping
M.CREEP_KMH = 10
M.CREEP_MAX_S = 30.0     -- creeping ends after this long ...
M.CREEP_DIST = 40.0      -- ... or this far from where it started, or when the car is past its connector
M.STUCK_SPEED = 0.5
M.STUCK_TIMEOUT = 30.0
M.SPAWN_GAP = 30.0
M.LOST_TIMEOUT = 3.0
M.RELEASE_COOLDOWN = 10.0
M.RAN_OFF = 25          -- m before the end: a car that is off the road from here on ran off it
M.WRONG_WAY_S = 3        -- s a car of the game's traffic may drive against one of our lanes
M.DEAD_END_DIST = 5.0    -- m before an open lane's end where a car with no way on is done
M.NO_SPOT_WAIT = 20.0    -- s a car waits for a free lane start before it is despawned

local COS45 = math.cos(math.rad(45))
local GROUP_TOL = 1.0

-- ---------------------------------------------------------------- small helpers
local function speedOf(v) return v.vel and vec.len(v.vel) or 0 end
local function dist2d(a, b) local dx, dy = a.x - b.x, a.y - b.y; return math.sqrt(dx * dx + dy * dy) end
local function brakeDist(v) return v * v / (2 * M.BRAKE) end
local function wrapS(poly, s)
  if poly.closed and poly.length > 0 then return s % poly.length end
  return s
end
local function idLess(a, b)
  local na, nb = tonumber(a), tonumber(b)
  if na and nb then return na < nb end
  return tostring(a) < tostring(b)
end
local function sortedKeys(t)
  local k = {}
  for x in pairs(t) do k[#k + 1] = x end
  table.sort(k, idLess)
  return k
end
local function idNum(id) return tonumber(tostring(id):match('(%d+)$')) or 0 end
local function log(state, msg) state.log[#state.log + 1] = msg end
local function finite(x) return type(x) == 'number' and x == x and x ~= math.huge and x ~= -math.huge end
local function finiteVec(p) return p ~= nil and finite(p.x) and finite(p.y) and finite(p.z) end
local function finitePoints(pts)
  for _, p in ipairs(pts) do
    if not (finiteVec(p) and finite(p.t)) then return false end
  end
  return true
end

local bboxCache = setmetatable({}, { __mode = 'k' })
local function bbox(poly)
  local b = bboxCache[poly]
  if b then return b end
  local x0, y0, x1, y1 = math.huge, math.huge, -math.huge, -math.huge
  for _, p in ipairs(poly.pts) do
    x0, y0 = math.min(x0, p.x), math.min(y0, p.y)
    x1, y1 = math.max(x1, p.x), math.max(y1, p.y)
  end
  b = { x0, y0, x1, y1 }
  bboxCache[poly] = b
  return b
end
local function nearBox(poly, p, pad)
  local b = bbox(poly)
  return p.x >= b[1] - pad and p.x <= b[3] + pad and p.y >= b[2] - pad and p.y <= b[4] + pad
end

local function allLaneIds(net)
  local rids = {}
  for rid in pairs(net.roads) do rids[#rids + 1] = rid end
  table.sort(rids, function(a, b) return idNum(a) < idNum(b) end)
  local out = {}
  for _, rid in ipairs(rids) do
    for _, lid in ipairs(network.lanes(net, rid)) do out[#out + 1] = lid end
  end
  return out
end

-- connector geometry, cached per net (nets are not edited while the director runs; setNetwork rebuilds)
local geoCache = setmetatable({}, { __mode = 'k' })
local function geo(net, connId)
  local c = geoCache[net]
  if not c then c = {}; geoCache[net] = c end
  if not c[connId] then c[connId] = connectors.geometry(net, connId) end
  return c[connId]
end

-- ---------------------------------------------------------------- locate
local function headingOk(poly, s, dir)
  if not dir then return true end
  local t = spline.tangentAt(poly, s)
  local tl = math.sqrt(t.x * t.x + t.y * t.y)
  local dl = math.sqrt(dir.x * dir.x + dir.y * dir.y)
  if tl < 1e-9 or dl < 1e-9 then return true end
  return (t.x * dir.x + t.y * dir.y) / (tl * dl) >= COS45
end

local function headingOf(vel, dir)
  if vel and vec.len(vel) >= M.STUCK_SPEED then return vel end
  return dir
end

function M.locate(net, pos, vel, opts)
  opts = opts or {}
  local dir = headingOf(vel, opts.dir)
  local bestLane, bestConn
  for _, lid in ipairs(opts.laneIds or allLaneIds(net)) do
    local lane = network.lane(net, lid)
    local tol = lane and (lane.width / 2 + 1)
    if lane and nearBox(lane.poly, pos, tol) then
      local s, d = spline.closestS(lane.poly, pos)
      if d <= tol and headingOk(lane.poly, s, dir) and (not bestLane or d < bestLane.d) then
        bestLane = { laneId = lid, s = s, d = d }
      end
    end
  end
  if opts.lanesOnly then return bestLane end
  for _, cid in ipairs(opts.connIds or sortedKeys(net.connectors)) do
    local c = net.connectors[cid]
    local fl = c and network.lane(net, c.fromLane)
    local tol = (fl and fl.width or 3.5) / 2 + 1
    local g = c and geo(net, cid)
    if g and nearBox(g, pos, tol) then
      local s, d = spline.closestS(g, pos)
      if d <= tol and headingOk(g, s, dir) and (not bestConn or d < bestConn.d) then
        bestConn = { connId = cid, s = s, d = d }
      end
    end
  end
  if bestLane and (not bestConn or bestLane.d <= bestConn.d + 0.5) then return bestLane end
  return bestConn
end

-- ---------------------------------------------------------------- state
local function buildLaneEntries(net, index)
  local out = {}
  for _, cid in ipairs(sortedKeys(index)) do
    for _, e in ipairs(index[cid]) do
      if e.otherKind == 'lane' and (e.kind == 'laneCross' or e.kind == 'join') then
        local l = out[e.otherId] or {}
        out[e.otherId] = l
        l[#l + 1] = { connId = cid, kind = e.kind, myS = e.myS, otherS = e.otherS, point = e.point, src = e }
      end
    end
  end
  return out
end

function M.setNetwork(state, net)
  state.net = net
  state.places = nil
  geoCache[net] = nil
  state.conflicts = conflicts.build(net)
  state.laneEntries = buildLaneEntries(net, state.conflicts)
  -- effective (light) rules: none until the glue sets them
  state.ruleMap, state.lightInfo = {}, {}
  state.ruleOf = function(c) return state.ruleMap[c.id] or c.rule end
  state.geo = function(id) return geo(net, id) end
  state.onward = {}
  state.laneIds = allLaneIds(net)
  state.connIds = sortedKeys(net.connectors)
  state.rings = nearTraffic.rings(net, state.laneIds)
  -- network entry lanes: open lanes no connector arrives at the start of (respawn there first)
  local fed = {}
  for _, c in pairs(net.connectors) do
    if (c.toS or 0) < 1 and not c.auto then fed[c.toLane] = true end
  end
  state.entryLaneIds = {}
  for _, lid in ipairs(state.laneIds) do
    local l = network.lane(net, lid)
    -- an added lane that starts along the road is no way in
    local midRoad = l.extra and ((l.dir == 'fwd' and l.s0 > 1) or (l.dir == 'back' and l.s1 < network.baseLength(net, l.roadId) - 1))
    if not fed[lid] and not l.poly.closed and not midRoad then state.entryLaneIds[#state.entryLaneIds + 1] = lid end
  end
end

function M.newState(net, opts)
  opts = opts or {}
  local state = {
    cars = {}, now = 0, log = {}, released = {}, against = {},
    cfg = { takeOverTraffic = opts.takeOverTraffic ~= false, cruise = opts.cruise ~= false, wishes = opts.wishes ~= false, profile = opts.profile },
  }
  M.setNetwork(state, net)
  return state
end

function M.setEffectiveRules(state, map, lightInfo)
  map = map or {}
  state.lightInfo = lightInfo or {}
  local old, changed = state.ruleMap, {}
  for k, v in pairs(map) do if old[k] ~= v then changed[#changed + 1] = k end end
  for k in pairs(old) do if map[k] == nil then changed[#changed + 1] = k end end
  if #changed == 0 then return end
  local copy = {}
  for k, v in pairs(map) do copy[k] = v end
  state.ruleMap = copy
  table.sort(changed)
  conflicts.updateRules(state.net, state.conflicts, changed, state.ruleOf)
end

function M.vehicleSnapshotForDemand(state)
  local out = {}
  for _, o in ipairs(state.lastOthers or {}) do
    out[#out + 1] = { id = o.id, pos = o.pos, laneId = o.laneId, s = o.s, connId = o.connId,
      speed = speedOf(o), planConnId = o.planConnId }
  end
  return out
end

-- where any vehicle was in the last tick: { laneId, connId, s, limit = km/h there, rules = { [connId] = rule } of the
-- ways out of its lane }; nil = on no road of ours
function M.where(state, id)
  for _, o in ipairs(state.lastOthers or {}) do
    if o.id == id then
      if not (o.laneId or o.connId) then return nil end
      local c = o.connId and state.net.connectors[o.connId]
      local laneId = o.laneId or c and c.fromLane
      if not (laneId and network.lane(state.net, laneId)) then return nil end
      local out = { laneId = o.laneId, connId = o.connId, s = o.s, rules = {}, limit = network.speedAt(state.net, laneId, o.laneId and o.s or network.lane(state.net, laneId).poly.length) }
      if o.laneId then for cid, k in pairs(state.net.connectors) do if k.fromLane == laneId then out.rules[cid] = state.ruleOf(k) end end end
      return out
    end
  end
end

function M.hasRoads(net) return net ~= nil and next(net.roads or {}) ~= nil end

local function resetCar(car)
  car.connId, car.connS, car.plan, car.nextPlan, car.decS, car.decPrev = nil, nil, nil, nil, nil, nil
  car.rs = rules.newCarState()
  car.roam, car.wishAt, car.change = nil, nil, nil
  car.mode, car.lastSig, car.lastSent = nil, nil, -math.huge
  car.holdT, car.stuckT, car.lostT, car.creep = 0, 0, 0, nil
end

function M.addCar(state, id, origin, laneId, s)
  local car = { id = id, origin = origin or 'spawned', laneId = laneId, s = s, speed = 0 }
  resetCar(car)
  car.needsTakeover = (origin == 'traffic')
  state.cars[id] = car
  return car
end

function M.removeCar(state, id) state.cars[id] = nil end

-- where an add-on sends the car (directive.goal = a position), nil = wherever it likes
local function setGoal(state, car, pos)
  local g = car.goal
  if not pos then
    if g then car.goal, car.plan, car.decS, car.decPrev = nil, nil, nil, nil end
  elseif not g or g.net ~= state.net or vec.dist(g.pos, pos) > 1 then
    car.goal = goal.new(state.net, vec.new(pos.x, pos.y, pos.z))
    car.goal.net = state.net
    car.plan, car.decS, car.decPrev = nil, nil, nil
  end
end

function M.setTakeOver(state, on) state.cfg.takeOverTraffic = on and true or false end

-- ---------------------------------------------------------------- spawning
function M.pickSpawns(state, vehicles, n, rng, atStart, reserved)
  local net = state.net
  local taken = {}
  for _, v in ipairs(vehicles or {}) do taken[#taken + 1] = v.pos end
  for _, p in ipairs(reserved or {}) do taken[#taken + 1] = p end
  local out = {}
  local ids = state.laneIds
  if atStart and #state.entryLaneIds > 0 then ids = state.entryLaneIds end
  if #ids == 0 then return out end
  for _ = 1, 40 * n do
    if #out >= n then break end
    local lid = ids[math.min(#ids, math.floor(rng() * #ids) + 1)]
    local lane = network.lane(net, lid)
    local L = lane.poly.length
    if L >= 12 then
      local s
      if lane.poly.closed then s = rng() * L
      elseif atStart then s = math.min(5, L * 0.25)
      else s = 5 + rng() * (L - 12) end
      local pos = spline.pointAt(lane.poly, s)
      local ok = true
      for _, p in ipairs(taken) do
        if dist2d(p, pos) < M.SPAWN_GAP then ok = false; break end
      end
      if ok then
        out[#out + 1] = { laneId = lid, s = s, pos = pos, dir = spline.tangentAt(lane.poly, s) }
        taken[#taken + 1] = pos
      end
    end
  end
  return out
end

-- a place near the camera (state.focus = { pos, dir }) while cfg.near = { radius } is on; nil = none
function M.pickNear(state, vehicles, rng, reserved)
  local n = state.cfg.near
  if not (n and state.focus) then return nil end
  state.places = state.places or nearTraffic.places(state.net, state.laneIds, state.rings)
  return nearTraffic.pick(state.places, state.focus, n.radius, vehicles, rng, reserved)
end

-- a car far from the camera that nobody would miss; minDist: other than beyond the circle
function M.farCar(state, minDist)
  if not state.focus then return nil end
  local b = state.cfg.behaviour
  return nearTraffic.farthest(state.cars, state.focus, state.cfg.near and state.cfg.near.radius or 250,
    function(id) return b and b.directive and b.directive(id) end, state.now, minDist)
end

-- a place to start from towards pos: a way there, not too near, out of the camera's sight. nil = no way at all
M.SEND_NEAR, M.SEND_FAR, M.SEND_SIGHT = 250, 900, 180 -- m: to drive, to drive, from the camera
function M.pickToward(state, vehicles, pos, cam, rng, reserved)
  local g = goal.new(state.net, vec.new(pos.x, pos.y, pos.z))
  local best, bestV
  for _, sp in ipairs(M.pickSpawns(state, vehicles, 30, rng, false, reserved)) do
    local way = goal.cost(g, state.net, sp.laneId, sp.s)
    if way < math.huge and way > 20 then
      local v = 3 * math.max(0, M.SEND_NEAR - way) + math.max(0, way - M.SEND_FAR)
        + 5 * math.max(0, M.SEND_SIGHT - (cam and dist2d(sp.pos, cam) or math.huge))
      if not best or v < bestV then best, bestV = sp, v end
    end
  end
  return best
end

-- ---------------------------------------------------------------- planning
-- the option to take: towards the car's goal, the straightest (a race; straight = route.straightest's cache) or by chance
local function choose(state, dec, laneId, rng, straight, g)
  local o = g and goal.pick(g, state.net, dec, laneId)
  return o or (straight and route.straightest(state.net, dec, laneId, straight) or route.choose(dec, rng))
end

local function makePlanOn(state, laneId, s, rng, skipFirst, straight, g)
  local net = state.net
  local dec = route.nextDecision(net, laneId, s)
  if skipFirst and dec and dec.s - s <= GROUP_TOL + 0.5 then
    dec = route.nextDecision(net, laneId, s + GROUP_TOL + 0.5)
  end
  if not dec then
    local lane = network.lane(net, laneId)
    return { targetLane = laneId, deadEnd = not lane.poly.closed }, nil
  end
  local opt = choose(state, dec, laneId, rng, straight, g)
  if not opt then return { targetLane = laneId, deadEnd = true }, nil end
  return route.planLane(net, laneId, s, opt, rng), dec.s
end

local function makePlan(state, car, rng, skipFirst)
  car.plan, car.decS = makePlanOn(state, car.laneId, car.s, rng, skipFirst, car.straight and car.raceWays.seen, car.goal)
  car.decPrev = nil
end

-- replan=true from rules: pick an option reachable from the car's current lane
local function replanFromLane(state, car, rng)
  local net = state.net
  local lane = network.lane(net, car.laneId)
  local dec = route.nextDecision(net, car.laneId, car.s)
  local opts = { }
  if dec then
    for _, o in ipairs(dec.options) do
      for _, cid in ipairs(o.conns) do
        if net.connectors[cid].fromLane == car.laneId then opts[#opts + 1] = o; break end
      end
    end
    local remaining = lane.poly.closed and math.huge or (lane.poly.length - car.s)
    if dec.options.continue and remaining > (dec.s - car.s) + 2 then opts.continue = dec.options.continue end
  end
  if #opts == 0 and not opts.continue then
    car.plan, car.decS = { targetLane = car.laneId, deadEnd = not lane.poly.closed }, nil
    return
  end
  local left = { s = dec.s, options = opts }
  local opt = choose(state, left, car.laneId, rng, car.straight and car.raceWays.seen, car.goal)
  car.plan, car.decS = route.planLane(net, car.laneId, car.s, opt, rng), dec.s
  car.decPrev = nil
end

-- frame change for a lane change: keep "distance ahead" of plan positions
local function reproject(oldPoly, oldS, newS, val)
  if val == nil then return nil end
  if oldPoly.closed then return newS + spline.aheadDist(oldPoly, oldS, wrapS(oldPoly, val)) end
  return newS + (val - oldS)
end

local function changeLane(state, car, nid, pos, byChoice)
  local net = state.net
  local old = network.lane(net, car.laneId)
  local nl = network.lane(net, nid)
  local ns = spline.closestS(nl.poly, pos)
  if car.plan then
    car.plan.changeBy = reproject(old.poly, car.s, ns, car.plan.changeBy)
  end
  car.decS = reproject(old.poly, car.s, ns, car.decS)
  car.decPrev = nil
  local plan = car.plan
  if byChoice and plan then
    -- the new lane leads to the same exit, or the road just goes on: stay there; else come back in time
    local same = plan.connId and route.sameExit(net, plan.connId, nid)
    if same then plan.connId, plan.targetLane = same, nid
    elseif not plan.connId then plan.targetLane = nid end
  end
  car.roam = plan ~= nil and plan.targetLane ~= nid and (byChoice or car.roam) or nil
  car.laneId, car.s = nid, ns
  car.latD = vec.dist(spline.pointAt(nl.poly, ns), pos)
  car.laneChangeAt = state.now
  car.change = nil
  -- merged out of an ending lane: that join is done, plan on from here
  local c = plan and plan.connId and net.connectors[plan.connId]
  if c and c.fromLane == old.id and c.toLane == nid and c.fromS == nil then
    car.roam = nil
    makePlan(state, car, state.rng)
  end
end

-- ---------------------------------------------------------------- tracking
local function lostTol(lane) return lane.width * 1.5 + 1.5 end

local function enterLane(state, car, laneId, pos)
  local lane = network.lane(state.net, laneId)
  car.laneId = laneId
  car.s = (spline.closestS(lane.poly, pos))
  car.connId, car.connS, car.roam, car.change = nil, nil, nil, nil
  car.plan, car.decS, car.decPrev = car.nextPlan, car.nextDecS, nil
  car.nextPlan, car.nextDecS = nil, nil
  car.creep = nil
  -- an old wish to change lanes (there was no lane for it) must not throw the car out of its new lane at once
  if car.wishAt and state.now >= car.wishAt then car.wishAt = nil end
end

-- returns false when the car is lost this tick
-- place along a connector and distance from it. A way that turns round comes back close to where it began: only the
-- stretch around the last place (from) counts there
local function placeOn(c, g, pos, from)
  if not c.auto then return spline.closestS(g, pos) end
  local a = math.max(0, from - 4)
  local s, d = spline.closestS(spline.slice(g, a, math.min(g.length, from + 8)), pos)
  return a + s, d
end

local function track(state, car, v)
  local net = state.net
  if car.connId then
    local c = net.connectors[car.connId]
    if not c then return false end
    local g = geo(net, car.connId)
    local gs, gd = placeOn(c, g, v.pos, car.connS or 0)
    if gs >= g.length - 1.5 then
      -- the next plan was made at toS (its frame is the target lane's s, unwrapped from toS)
      enterLane(state, car, c.toLane, v.pos)
      return true
    end
    if gd > 6 then return false end
    car.connS = gs
    return true
  end
  if not car.laneId then
    local loc = M.locate(net, v.pos, v.vel, { dir = v.dir, laneIds = state.laneIds, lanesOnly = true })
    if not loc then return false end
    car.laneId, car.s = loc.laneId, loc.s
    return true
  end
  local lane = network.lane(net, car.laneId)
  if not lane then return false end
  local s, d = spline.closestS(lane.poly, v.pos)
  if d > lostTol(lane) then return false end
  car.s, car.latD = s, d
  if car.change and d <= 0.2 and (car.odo or 0) - car.change.at > 0.8 * car.change.len then car.change = nil end
  local plan = car.plan
  local c = plan and plan.connId and net.connectors[plan.connId]
  if c and c.fromLane == car.laneId then
    local g = geo(net, c.id)
    local gs, gd = placeOn(c, g, v.pos, 0)
    local lineS = c.fromS or lane.poly.length
    local ahead = spline.aheadDist(lane.poly, s, wrapS(lane.poly, lineS))
    -- a car overshooting a line it was held at stays "at the line" (rules treat <= AT_LINE as at it)
    local released = car.rs.phase == 'go' or car.creep ~= nil or gs > M.AT_LINE + 0.5
    local passed = released and gs > 0.5 and gd < lane.width
      and (ahead < 1.5 or (lane.poly.closed and ahead > lane.poly.length - 8))
    if passed then
      car.connId, car.connS, car.change = c.id, gs, nil
      car.nextPlan, car.nextDecS = makePlanOn(state, c.toLane, c.toS, state.rng, false, car.straight and car.raceWays.seen, car.goal)
    end
  end
  return true
end

-- ---------------------------------------------------------------- paths
-- raw path for the car's current element and plan
-- only as far as the car needs to brake (a long path costs time), in steps of 50 m
local function horizonOf(car)
  local v = car.speed or 0
  local need = car.straight and 100 + 6 * v or 40 + v * v / 6
  return math.max(M.HORIZON, math.min(M.FAR_HORIZON, math.ceil(need / 50) * 50))
end

-- a racing car sees its way through the next junctions too, or it would brake for the end of the path.
-- From s on the lane, through connId (nil = not known yet: look, unless own = false) and on, H m long
-- known = car.raceWays: exits found before, { [lane and place] = { connId, decS, deadEnd } }
local function raceWay(state, laneId, s, connId, H, own, known)
  local net, out, left = state.net, {}, H
  for _ = 1, 8 do
    local probe = s
    for _ = 1, 6 do -- past side roads it does not take
      if connId or own == false then break end
      local key = laneId .. '@' .. math.floor(probe)
      local k = known[key]
      if not k then
        local plan, decS = makePlanOn(state, laneId, probe, state.rng or math.random, false, known.seen)
        k = { connId = plan.connId, decS = decS, deadEnd = plan.deadEnd }
        known[key] = k
      end
      local c = k.connId and net.connectors[k.connId]
      if c then connId = c.fromLane == laneId and k.connId or nil; break end
      if not k.decS or k.deadEnd or k.decS - s > left then break end
      probe = k.decS + GROUP_TOL + 0.5
    end
    own = nil
    local c = connId and net.connectors[connId]
    local poly = network.lane(net, laneId).poly
    local len = c and math.max(0, spline.aheadDist(poly, s, c.fromS or poly.length)) + geo(net, connId).length or left
    for _, p in ipairs(route.pathAlong(net, laneId, s, connId, math.min(left, len))) do out[#out + 1] = p end
    left = left - len
    if not c or left <= 1 then break end
    laneId, s, connId = c.toLane, c.toS or 0, nil
  end
  return out
end

M.CHANGE_MIN = 12 -- m: how long it takes to move over, at least
M.CHANGE_S = { 3.4, 5.0, 14, 33 } -- s in town, s on a motorway, and the speeds (m/s) that stand for them
M.CHANGE_RACE_S = 2.0
local function changeTime(car)
  local c = M.CHANGE_S
  if car.straight then return M.CHANGE_RACE_S end
  return c[1] + (c[2] - c[1]) * math.max(0, math.min(1, (car.speed - c[3]) / (c[4] - c[3])))
end
local function isChanging(state, car)
  if car.connId then return false end
  return car.laneChangeAt and state.now - car.laneChangeAt < 1e-9 or car.change ~= nil and (car.latD or 0) > 0.2 or (car.latD or 0) > 1.0
end

-- a path that ends on a road that goes on: the likeliest way with right of way after it, so that a road made of short
-- pieces is seen as one. What the car really takes there is decided later
M.PIECES = 12
local function onwardOf(state, laneId)
  local o = state.onward[laneId]
  if o == nil then
    o = {}
    local ids = connectors.outgoing(state.net, laneId)
    for _, id in ipairs(ids) do
      local c = state.net.connectors[id]
      if c.fromS == nil and not c.auto then o[#o + 1] = c end
    end
    table.sort(o, function(a, b) if a.prob ~= b.prob then return a.prob > b.prob end return a.id < b.id end)
    state.onward[laneId] = o
  end
  return o[1] and o[1].prob > 0 and state.ruleOf(o[1]) == 'rightOfWay' and o[1] or nil
end
-- the lane a path from laneId over connId ends on
local function endLane(state, laneId, connId) return connId and state.net.connectors[connId].toLane or laneId end
local function buildRawPath(state, car, pos)
  local net = state.net
  local H = horizonOf(car)
  if car.connId then
    local c = net.connectors[car.connId]
    local g = geo(net, car.connId)
    local out = {}
    local sp = math.min(network.speedAt(net, c.fromLane, c.fromS or network.lane(net, c.fromLane).poly.length),
      network.speedAt(net, c.toLane, c.toS))
    local x = car.connS or 0
    while x < g.length - 1e-6 do
      out[#out + 1] = { pos = spline.pointAt(g, x), speedKmh = sp }
      x = x + 2
    end
    local used = g.length - (car.connS or 0)
    local np = car.nextPlan
    local nconn = np and np.connId and net.connectors[np.connId]
    local onward = nconn and nconn.fromLane == c.toLane and np.connId or nil
    local rest = car.straight and raceWay(state, c.toLane, c.toS or 0, onward, math.max(0, H - used), not nconn or onward ~= nil, car.raceWays)
      or route.pathAlong(net, c.toLane, c.toS, onward, math.max(0, H - used))
    for _, p in ipairs(rest) do out[#out + 1] = p end
    return out, endLane(state, c.toLane, onward)
  end
  local plan = car.plan or {}
  local c = plan.connId and net.connectors[plan.connId]
  local useConn = c and c.fromLane == car.laneId and plan.connId or nil
  local lane = network.lane(net, car.laneId)
  local startS = car.s
  local out = {}
  if isChanging(state, car) then
    -- lane change: from where the car is, onto the new lane a little ahead
    local lead = math.max(M.CHANGE_MIN, changeTime(car) * car.speed)
    if useConn then -- in the lane before it leaves it again
      lead = math.min(lead, math.max(M.CHANGE_MIN, spline.aheadDist(lane.poly, startS, c.fromS or lane.poly.length)))
    end
    local sp = network.speedAt(net, car.laneId, wrapS(lane.poly, startS))
    out[1] = { pos = pos, speedKmh = sp }
    if not lane.poly.closed then lead = math.min(lead, math.max(0, lane.poly.length - startS)) end
    -- an S from its place and heading into the new lane, as a corner in the path would be braked for; ~2 m between
    -- the points (leader detection needs them)
    local s0 = wrapS(lane.poly, startS)
    local t0 = spline.tangentAt(lane.poly, s0)
    local off = vec.sub(pos, spline.pointAt(lane.poly, s0))
    local side = off.y * t0.x - off.x * t0.y
    local h = car.heading
    local slope = h and (h.x * t0.x + h.y * t0.y) > 0.5 and (h.y * t0.x - h.x * t0.y) / (h.x * t0.x + h.y * t0.y) or 0
    slope = math.max(-0.35, math.min(0.35, slope))
    -- one S from where it began to its end, however often the path is sent anew meanwhile; what the car is off it fades out
    local odo, ch = car.odo or 0, car.change
    if not ch or odo - ch.at >= ch.len - M.CHANGE_MIN then
      ch = { at = odo, len = lead, side = side, slope = slope * lead }
      car.change = car.laneChangeAt and ch or nil
    end
    local function across(x)
      local u = math.min(1, x / ch.len)
      return ch.side * (1 - u ^ 3 * (10 - 15 * u + 6 * u * u)) + ch.slope * (u - u ^ 3 * (6 - 8 * u + 3 * u * u))
    end
    local done = odo - ch.at
    lead = math.min(lead, ch.len - done)
    local err = side - across(done)
    local k = math.floor(lead / 2)
    for j = 1, k - 1 do
      local u = j / k
      local y = across(done + u * lead) + err * (1 - u) ^ 2 * (1 + 2 * u)
      local x = wrapS(lane.poly, startS + u * lead)
      local p, t = spline.pointAt(lane.poly, x), spline.tangentAt(lane.poly, x)
      local n = math.max(1e-6, math.sqrt(t.x * t.x + t.y * t.y))
      local r = route.radiusAt(net, car.laneId, x) -- the road's bend and that of the S
      out[#out + 1] = { pos = vec.new(p.x - t.y / n * y, p.y + t.x / n * y, p.z), speedKmh = sp,
        r = r and 1 / (1 / r + 5.8 * math.abs(ch.side) / ch.len ^ 2) }
    end
    startS = startS + lead
  end
  local way = car.straight and raceWay(state, car.laneId, startS, useConn, H, not c or useConn ~= nil, car.raceWays)
    or route.pathAlong(net, car.laneId, startS, useConn, H)
  for _, p in ipairs(way) do out[#out + 1] = p end
  return out, endLane(state, car.laneId, useConn)
end

local function pathLength(raw)
  local d = 0
  for i = 2, #raw do d = d + vec.dist(raw[i - 1].pos, raw[i].pos) end
  return d
end

-- raw path, cached per car: rebuilt when the element, plan or lane change state changes or the
-- car moved RAW_REBUILD_M along it; otherwise the points behind the car are dropped and the
-- car's projection is put first. Returns raw, terminal (the path ends before the horizon).
local function rawPath(state, car, pos)
  local net = state.net
  local changing = isChanging(state, car)
  local key = table.concat({ car.connId and ('c' .. car.connId) or ('l' .. tostring(car.laneId)),
    tostring(car.plan and car.plan.connId), tostring(car.nextPlan and car.nextPlan.connId), horizonOf(car), car.straight and 'race' or '' }, '|')
  local cache = car.rawCache
  local poly, s
  if car.connId then poly, s = geo(net, car.connId), car.connS or 0
  else poly, s = network.lane(net, car.laneId).poly, car.s end
  if cache and not changing and cache.key == key then
    local moved = spline.aheadDist(poly, cache.s0, s)
    if moved >= 0 and moved < M.RAW_REBUILD_M then
      local out = { { pos = spline.pointAt(poly, s), speedKmh = cache.raw[1].speedKmh, r = cache.raw[1].r } }
      for i, p in ipairs(cache.raw) do
        if cache.cum[i] > moved + 0.5 then out[#out + 1] = p end
      end
      return out, cache.terminal
    end
  end
  local raw, last = buildRawPath(state, car, pos)
  local H, len = horizonOf(car), pathLength(raw)
  for _ = 1, M.PIECES do
    -- points are 2 m apart: a path up to 2 m short is a whole one
    if len >= H - 4 or car.straight then break end
    local c = network.lane(net, last).poly.closed and nil or onwardOf(state, last)
    if not c then break end
    local g = geo(net, c.id)
    local sp = math.min(raw[#raw].speedKmh or 50, network.speedAt(net, c.toLane, c.toS))
    for x = 2, g.length - 1, 2 do raw[#raw + 1] = { pos = spline.pointAt(g, x), speedKmh = sp } end
    for _, p in ipairs(route.pathAlong(net, c.toLane, c.toS, nil, math.max(2, H - len - g.length))) do raw[#raw + 1] = p end
    last, len = c.toLane, pathLength(raw)
  end
  local terminal = pathLength(raw) < H - 4
  if changing then car.rawCache = nil
  else
    local cum, d = { 0 }, 0
    for i = 2, #raw do d = d + vec.dist(raw[i - 1].pos, raw[i].pos); cum[i] = d end
    car.rawCache = { key = key, s0 = s, raw = raw, cum = cum, terminal = terminal }
  end
  return raw, terminal
end

-- highest speed that can still stop within dist after REACTION s
local function reactSpeed(dist)
  local bt = M.BRAKE * M.REACTION
  return math.max(0, -bt + math.sqrt(bt * bt + 2 * M.BRAKE * dist))
end

-- highest speed from which a car rolls to a stop within dist, braking at most a (m/s^2):
-- constant deceleration a, easing off over the last a*STOP_TAU^2 m (speed = dist / STOP_TAU)
function M.stopSpeed(dist, a)
  dist = math.max(0, dist)
  local x0 = a * M.STOP_TAU * M.STOP_TAU
  if dist <= x0 then return dist / M.STOP_TAU end
  return math.sqrt((a * M.STOP_TAU) ^ 2 + 2 * a * (dist - x0))
end

-- What a car's behaviour add-on may change, all optional factors (1 = the values above):
--   speed, accel, brake (planned deceleration), curve (lateral g), followGap, headway, mergeGap, laneGap,
--   stopHold; and passDeltaKmh, startDelay (s), side (m, + = left), weave (m), honkAfter (s), laneChange (x as often).
-- state.cfg.behaviour = { traits = fn(carId) -> table|nil, mistake = fn(carId, kind) -> bool,
--   broke = fn(carId, kind) }; kind = 'yield' | 'stop' | 'red' | 'lane' | 'sleep'. mistake is asked once
--   per planned connector and kind; broke tells when the car really broke the rule.
-- state.cfg.behaviour.directive(carId) -> nil or what the car should do right now:
--   off = leave it alone completely (it crashed, or somebody else drives it); goal = a position to drive to (chase = true: without stopping there);
--   rethink = number: with every new one the car picks its way at the next junction again;
--   emergency = a red light is a yield sign;
--   waive = while it stands, the others need not wait for it;
--   hold = stay where it stands; cap = km/h, never faster; awake = sets off without delay;
--   move = 'slow' (next slower lane when there is a gap; no other lane changes meanwhile) or 'stay';
--   beside = vehicle id: take the lane next to it;
--   swerve = { n = number, amp = m (+ left) }: one bump inside the lane for every new n;
--   top = km/h: the speed limit does not count, this does; race = no speed limit, no lights, stops or yields, the straightest way, and car.gas = true whenever the road ahead allows full throttle.
local NEUTRAL = {}
local function mul(t, k, base) return base * (t[k] or 1) end
local MISTAKES = { 'yield', 'stop', 'red', 'lane', 'sleep' }

-- mistakes this car makes at the line it is planning for (rolled once per plan)
local function mistakesFor(car, b)
  if not b or not b.mistake or not car.plan or not car.plan.connId then return nil end
  if car.mistakePlan ~= car.plan then
    car.mistakePlan, car.mistakes, car.told = car.plan, {}, {}
    for _, k in ipairs(MISTAKES) do car.mistakes[k] = b.mistake(car.id, k) or nil end
  end
  return car.mistakes
end

local function tellBroke(car, b, kind)
  if car.straight then return end -- a race: on purpose
  if kind and b and b.broke and car.told and not car.told[kind] then
    car.told[kind] = true
    b.broke(car.id, kind)
  end
end

-- s of waiting after which even a careful driver takes a normal gap
M.PATIENCE_S = 20
local function rulesProfile(base, t, ignore, waitT)
  local p = {}
  for k, v in pairs(base or {}) do p[k] = v end
  if t.mergeGap then
    local g = t.mergeGap
    if g > 1 then g = 1 + (g - 1) * math.max(0, 1 - (waitT or 0) / M.PATIENCE_S) end
    p.gapS, p.clearS = (p.gapS or 2.5) * g, 1.5 * math.max(0.8, math.min(1.5, g))
  end
  if t.laneGap then p.laneChangeGapS = (p.laneChangeGapS or 3.0) * t.laneGap end
  if t.stopHold then p.stopHoldS = (p.stopHoldS or 1.0) * t.stopHold end
  if t.passDeltaKmh then p.passDeltaKmh = t.passDeltaKmh end
  p.gambles = t.gambles
  p.decel = mul(t, 'brake', M.COMFORT_DECEL)
  p.ignore = ignore
  return p
end

-- shift the points sideways: a fixed place in the lane plus a slow weave (odo = m driven so far)
local function sideways(pts, side, weave, odo)
  if side == 0 and weave == 0 then return pts end
  local out, d = {}, 0
  for i, p in ipairs(pts) do
    local a, b = pts[math.max(1, i - 1)], pts[math.min(#pts, i + 1)]
    if i > 1 then d = d + dist2d(pts[i - 1], p) end
    local tx, ty = b.x - a.x, b.y - a.y
    local n = math.sqrt(tx * tx + ty * ty)
    local off = side + weave * math.sin((odo + d) * 2 * math.pi / 55)
    out[i] = n > 1e-6 and { x = p.x - ty / n * off, y = p.y + tx / n * off, z = p.z, t = p.t } or p
  end
  return out
end
M.sideways = sideways

-- one smooth bump of height amp (m, + left) from from m to from + len m along the path
function M.bump(pts, amp, from, len)
  local out, d = {}, 0
  for i, p in ipairs(pts) do
    if i > 1 then d = d + dist2d(pts[i - 1], p) end
    local u = (d - from) / len
    out[i] = p
    if u > 0 and u < 1 then
      out[i] = sideways({ pts[math.max(1, i - 1)], p, pts[math.min(#pts, i + 1)] }, amp * math.sin(math.pi * u) ^ 2, 0, 0)[2]
    end
  end
  return out
end

-- one car's way of holding a speed limit; its own number sequence, so the shared rng is not disturbed
local function drawCruise(c)
  local function pick(r)
    c.seed = (c.seed * 16807) % 2147483647
    return r[1] + (r[2] - r[1]) * (c.seed / 2147483647)
  end
  c.hi, c.lo = pick(M.CRUISE_HI), pick(M.CRUISE_LO)
  c.gas, c.coast = pick(M.CRUISE_GAS), pick(M.CRUISE_COAST)
end

-- keeps car.cruise in step with the real speed (phase 'gas' | 'coast')
function M.updateCruise(car, limit)
  local c = car.cruise
  if not c then
    c = { seed = 1 + (idNum(car.id) * 7919) % 2147483646, phase = 'gas' }
    for _ = 1, 3 do drawCruise(c) end -- neighbouring ids start alike: move on a little
    car.cruise = c
  end
  if c.phase == 'gas' and car.speed >= c.hi * limit - 0.15 then
    c.phase = 'coast'; drawCruise(c)
  elseif c.phase == 'coast' and car.speed <= c.lo * limit + 0.15 then
    c.phase = 'gas'; drawCruise(c)
  else return c end
  -- on a fast road a driver holds his speed more evenly
  local k = 1 - 0.65 * math.max(0, math.min(1, (limit - 16) / 18))
  c.hi, c.lo = 1 + (c.hi - 1) * k, 1 - (1 - c.lo) * k
  return c
end

-- speeds along the path when limits are only a target: hard[i] = speeds that must be kept (stops,
-- curves, cars ahead: those are braked for), limit[i] = the speed limit in m/s
local function cruiseProfile(d, hard, limit, v0, c, accel)
  local n = #d
  local top = {}
  for i = 1, n do top[i] = limit[i] * c.hi end
  -- a lower limit ahead: off the gas early enough to roll down to it, as far as the path shows it
  for i = n - 1, 1, -1 do top[i] = math.min(top[i], math.sqrt(top[i + 1] ^ 2 + 2 * c.coast * (d[i + 1] - d[i]))) end
  local v, phase = { math.min(v0, hard[1]) }, c.phase
  for i = 2, n do
    local u, ds = v[i - 1], d[i] - d[i - 1]
    local lo = math.min(limit[i] * c.lo, top[i] * 0.97)
    if u > top[i] then phase = 'coast' elseif u <= lo then phase = 'gas' end
    local w
    if phase == 'coast' then
      local a = u > limit[i] * 1.25 and M.COAST_FAR or c.coast
      w = math.max(math.sqrt(math.max(0, u * u - 2 * a * ds)), lo)
    else
      w = math.sqrt(u * u + 2 * (u < lo and accel or c.gas) * ds)
      if u < lo and w > lo then w = lo end
      if w >= top[i] then w, phase = math.max(u, top[i]), 'coast' end
      w = math.min(w, math.max(u, top[i]))
    end
    v[i] = math.min(w, hard[i])
  end
  return v
end

-- may the car floor it? w[i] = highest speed at d[i] from which every curve, stop and car ahead can still be
-- braked for. on = it does so already
M.GAS_LOOK_S, M.GAS_LOOK = 1.2, 10 -- s, m
M.GAS_FROM = 3     -- m/s forwards: below that the game's AI pulls away by itself. The forced pedal works in any gear: on a
                   -- standing car the gearbox may still be in reverse
M.ROLLS_BACK = 1   -- m/s backwards: a car with a directive is stopped first, then drives on
function M.fullThrottle(d, w, v0, on)
  local look, need = M.GAS_LOOK + M.GAS_LOOK_S * v0, v0 + (on and 1 or 3)
  if d[#d] < look then return false end
  for i = 1, #d do
    if w[i] < need then return false end
    if d[i] > look then break end
  end
  return true
end

-- scriptAI points from raw path points
--   opts = { v0 (m/s), capKmh, holdD (m along the path: stop there), leaderD, leaderV, terminal (stop at end),
--            cruise (car.cruise: speed limits are a target, not a cap; without it they are never exceeded),
--            traits (behaviour factors, see above) }
M.EASE, M.EASE_S, M.EASE_K, M.EASE_T = 0.9, 0.25, 0.12, 5 -- m/s2 rolling off the gas, s more than the shortest gap, m/s per m too near, s to close up
function M.scriptPath(raw, opts)
  opts = opts or {}
  local tr = opts.traits or NEUTRAL
  local comfort = mul(tr, 'brake', M.COMFORT_DECEL)
  local brakeMax = math.max(M.BRAKE_MAX, comfort)
  local accel = mul(tr, 'accel', M.ACCEL)
  local latAcc = mul(tr, 'curve', M.LAT_ACC)
  local pts, d = {}, {}
  local acc = 0
  for i, p in ipairs(raw) do
    if i > 1 then
      local step = vec.dist(raw[i - 1].pos, p.pos)
      if step < 1e-3 then goto continue end
      acc = acc + step
    end
    pts[#pts + 1] = p
    d[#d + 1] = acc
    ::continue::
  end
  if #pts == 0 then return {} end
  -- truncate at the hold point
  local stopAtEnd = opts.terminal
  if opts.holdD then
    local hd = math.max(0, opts.holdD)
    local cut = #pts
    for i = 2, #pts do
      if d[i] >= hd - 1e-6 then cut = i; break end
    end
    if d[cut] > hd + 1e-6 then
      local f = (hd - d[cut - 1]) / (d[cut] - d[cut - 1])
      pts[cut] = { pos = vec.lerp(pts[cut - 1].pos, pts[cut].pos, f), speedKmh = pts[cut].speedKmh, r = pts[cut].r }
      d[cut] = hd
    end
    for i = #pts, cut + 1, -1 do pts[i] = nil; d[i] = nil end
    if hd <= d[#d] + 1e-6 then stopAtEnd = true end
  end
  local n = #pts
  local v, limit = {}, {}
  -- a slower car ahead: off the gas early and down to its speed; the braking below is for when that is not enough
  local easeTo
  if opts.leaderD and opts.leaderV and not opts.topKmh then
    local want = mul(tr, 'followGap', M.FOLLOW_GAP) + (mul(tr, 'headway', M.HEADWAY) + M.REACTION + M.EASE_S) * opts.leaderV
    local closing = math.max(0, 1 - opts.leaderV / math.max(opts.v0 or 0, 3)) -- m nearer per m driven
    easeTo = function(at)
      local room = opts.leaderD - want - closing * at
      if room <= 0 then return math.max(0, opts.leaderV + M.EASE_K * room) end
      return opts.leaderV + math.min(math.sqrt(2 * M.EASE * room), room / M.EASE_T)
    end
  end
  -- curve speed: heading change over the two neighbouring segments
  local curveCap = {}
  for i = 2, n - 1 do
    local a, b, c = pts[i - 1].pos, pts[i].pos, pts[i + 1].pos
    local h1, h2 = math.atan2(b.y - a.y, b.x - a.x), math.atan2(c.y - b.y, c.x - b.x)
    local turn = math.abs((h2 - h1 + math.pi) % (2 * math.pi) - math.pi)
    local len = (d[i + 1] - d[i - 1]) / 2
    if pts[i].r then curveCap[i] = math.sqrt(latAcc * pts[i].r)
    elseif turn > 1e-4 and len > 1e-6 then curveCap[i] = math.sqrt(latAcc * len / turn) end
  end
  for i = 1, n do
    limit[i] = opts.topKmh and opts.topKmh / 3.6 or (pts[i].speedKmh or 50) / 3.6 * (tr.speed or 1)
    local x = opts.cruise and math.huge or limit[i]
    local cc = math.min(curveCap[i] or math.huge, curveCap[i + 1] or math.huge, curveCap[i - 1] or math.huge)
    x = math.min(x, cc)
    if opts.capKmh then x = math.min(x, opts.capKmh / 3.6) end
    if opts.leaderD and opts.leaderV then
      -- stop behind where the leader could stop, after REACTION s at our speed
      local gap = opts.leaderD - mul(tr, 'followGap', M.FOLLOW_GAP) - mul(tr, 'headway', M.HEADWAY) * opts.leaderV
      -- it drives on until the next path is sent (at once when its speed changes), or we would brake where it was
      gap = gap + opts.leaderV * math.min(M.RESEND_S, d[i] / math.max(opts.v0 or 0, 3))
      x = math.min(x, reactSpeed(math.max(0, gap - d[i]) + opts.leaderV ^ 2 / (2 * M.BRAKE)))
    end
    if easeTo then x = math.min(x, math.max(easeTo(d[i]), math.sqrt(math.max(0, (opts.v0 or 0) ^ 2 - 2 * M.EASE * d[i])))) end
    v[i] = x
  end
  -- braking: as gently as the room allows. Try COMFORT_DECEL; when the car is already too
  -- fast for that (a stop or a slow section came up late), the smallest deceleration up to
  -- BRAKE_MAX that still starts at the car's own speed (no sudden drop at the path start).
  local v0 = math.max(opts.v0 or 0, 0)
  local function profile(a)
    local w = {}
    for i = 1, n do
      w[i] = v[i]
      if stopAtEnd then w[i] = math.min(w[i], M.stopSpeed(d[n] - d[i], a)) end
    end
    if stopAtEnd then w[n] = 0 end
    for i = n - 1, 1, -1 do w[i] = math.min(w[i], math.sqrt(w[i + 1] ^ 2 + 2 * a * (d[i + 1] - d[i]))) end
    return w
  end
  local w = profile(comfort)
  if w[1] < v0 - 1e-6 then
    local hi = profile(brakeMax)
    if hi[1] < v0 - 1e-6 then
      w = hi
    else
      local lo, up = comfort, brakeMax
      w = hi
      for _ = 1, 14 do
        local mid = (lo + up) / 2
        local t = profile(mid)
        if t[1] >= v0 - 1e-6 then up, w = mid, t else lo = mid end
      end
    end
  end
  local room = M.fullThrottle(d, w, v0, opts.gas)
  if opts.cruise then
    v = cruiseProfile(d, w, limit, v0, opts.cruise, accel)
  else
    v = w
    v[1] = math.min(v[1], v0)
    for i = 2, n do v[i] = math.min(v[i], math.sqrt(v[i - 1] ^ 2 + 2 * accel * (d[i] - d[i - 1]))) end
  end
  local out = {}
  local t = 0
  for i = 1, n do
    if i > 1 then t = t + (d[i] - d[i - 1]) / math.max(M.MIN_T_SPEED, (v[i - 1] + v[i]) / 2) end
    local p = pts[i].pos
    out[i] = { x = p.x, y = p.y, z = p.z, t = t }
  end
  return out, d, v, room
end

-- first vehicle on the path ahead: distance along the path and its speed along it
local function findLeader(car, pos, heading, raw, vehicles, ignore)
  local best
  local dAcc, d = {}, 0
  for i, p in ipairs(raw) do
    if i > 1 then d = d + vec.dist(raw[i - 1].pos, p.pos) end
    dAcc[i] = d
  end
  local reach = (dAcc[#dAcc] or 0) + M.CAR_HALF_LEN + 2
  for _, o in ipairs(vehicles) do
    if o.id ~= car.id and dist2d(o.pos, pos) <= reach then
      -- the other footprint's half extent across our path, from its heading
      local oh = o.vel and vec.len(o.vel) >= M.STUCK_SPEED and o.vel or o.dir
      local rel = vec.sub(o.pos, pos)
      local inFront = not heading or (rel.x * heading.x + rel.y * heading.y) > 0
      if inFront then
        local i, n = 1, #raw
        while i <= n do
          local p = raw[i]
          if best and dAcc[i] >= best.d then break end
          local dist = dist2d(o.pos, p.pos)
          if dist > 2.0 + M.CAR_HALF_LEN + 4 then
            -- a point a path length L further on is at least dist - L from the vehicle: skip by
            -- path length (point spacing varies), never past a point that could be close enough
            local target = dAcc[i] + (dist - 2.0 - M.CAR_HALF_LEN)
            local k = i + 1
            while k <= n and dAcc[k] < target do k = k + 1 end
            i = k
            goto nextPoint
          end
          do
          local j = math.min(#raw, i + 1)
          local tan = vec.norm(vec.sub(raw[j].pos, raw[math.max(1, j - 1)].pos))
          local ext = M.CAR_HALF_WID
          if oh and vec.len(oh) > 1e-6 then
            local on = vec.norm(oh)
            local sin = math.abs(on.x * tan.y - on.y * tan.x)
            ext = sin * M.CAR_HALF_LEN + (1 - sin) * M.CAR_HALF_WID
          end
          local lat = math.abs((o.pos.x - p.pos.x) * tan.y - (o.pos.y - p.pos.y) * tan.x)
          if dist < 2.0 + M.CAR_HALF_LEN and lat < M.CAR_HALF_WID + ext + M.LEADER_MARGIN then
            local along = o.vel and (o.vel.x * tan.x + o.vel.y * tan.y) or 0
            local sp = o.vel and vec.len(o.vel) or 0
            local d0 = math.max(0, dAcc[i] - dist)
            -- a car moving ACROSS our path (not along it) is crossing traffic, not a car to queue
            -- behind: if it is off our path before we get there, the rules (conflicts) handle it
            if sp >= M.CROSS_SPEED and math.abs(along) < sp * 0.5 then
              local across = math.abs(o.vel.x * tan.y - o.vel.y * tan.x)
              local tClear = 2 * (M.CAR_HALF_WID + ext + M.LEADER_MARGIN) / math.max(across, 0.1)
              local tArrive = d0 / math.max(car.speed or 0, 1)
              if tClear + M.CROSS_CLEAR_MARGIN < tArrive then break end
            end
            best = { d = d0, v = math.max(0, along), o = o }
            break
          end
          end
          i = i + 1
          ::nextPoint::
        end
      end
    end
  end
  return best
end

M.findLeader = findLeader
M.buildRawPath = buildRawPath

-- ---------------------------------------------------------------- main-lane conflict hold (laneCross / join)
-- equal junction: o comes from the right on connector connId and is about to drive
M.EQUAL_NEAR_S = 3.0 -- s to its line
local function comesFromRight(state, car, connId, o)
  local c = state.net.connectors[connId]
  if not c or o.connId or not o.s or o.laneId ~= c.fromLane then return false end
  if o.planConnId ~= connId and not (o.planConnId == nil and o.phase == nil) then return false end
  if o.waitingFor ~= nil and o.waitingFor ~= car.id then return false end -- held by somebody else
  local poly = network.lane(state.net, o.laneId).poly
  local d = spline.aheadDist(poly, o.s, wrapS(poly, c.fromS or poly.length))
  return d >= -2 and d <= 6 + M.EQUAL_NEAR_S * speedOf(o)
end

-- we are over the point long before o, on its connector, gets there
M.AHEAD_S = 1.2
local function aheadOf(state, car, d, e, o)
  local c = state.cars[o.id]
  if c and c.debug and c.debug.leader == car.id and speedOf(o) < 1 and o.s < e.myS then return true end -- it stands and waits for us
  if car.speed < 3 or o.s >= e.myS then return false end
  local v, a = speedOf(o), 1.2 * M.ACCEL
  return (d + M.CAR_HALF_LEN) / car.speed + M.AHEAD_S < (math.sqrt(v * v + 2 * a * math.max(0, e.myS - o.s - M.CAR_HALF_LEN)) - v) / a
end

local function crossHold(state, car, others, tr)
  if car.connId or not car.laneId then return nil end
  local entries = state.laneEntries[car.laneId]
  if not entries then return nil end
  local lane = network.lane(state.net, car.laneId)
  local approach = car.speed * car.speed / (2 * mul(tr, 'brake', M.COMFORT_DECEL)) + M.APPROACH_MARGIN
  -- a car leaving this lane on its planned connector never reaches conflict points past that line
  local plan = car.plan
  local pc = plan and plan.connId and state.net.connectors[plan.connId]
  local lineD = math.huge
  if pc and pc.fromLane == car.laneId then
    lineD = spline.aheadDist(lane.poly, car.s, wrapS(lane.poly, pc.fromS or lane.poly.length))
    if lineD < 0 then lineD = math.huge end
  end
  local best
  for _, e in ipairs(entries) do
    local d = spline.aheadDist(lane.poly, car.s, wrapS(lane.poly, e.otherS))
    if d >= 0 and d <= approach and d <= lineD + 0.5 then
      local yields = e.src.laneYields and d - M.CROSS_HOLD_BACK >= brakeDist(car.speed) - 0.5
      for _, o in ipairs(others) do
        if o.id ~= car.id and (o.connId == e.connId and o.s
            and (o.s < e.myS or vec.dist(o.pos, e.point) <= M.ZONE_R) and not aheadOf(state, car, d, e, o) or yields and comesFromRight(state, car, e.connId, o)) then
          local hd = math.max(0, d - (e.kind == 'join' and M.JOIN_HOLD_BACK or M.CROSS_HOLD_BACK))
          if not best or hd < best.d then best = { d = hd, blocker = o.id, s = wrapS(lane.poly, car.s + hd) } end
        end
      end
    end
  end
  return best
end

-- ---------------------------------------------------------------- others[]
local function buildOthers(state, vehicles, locs)
  local others = {}
  local still = {} -- since when vehicles that are not ours stand
  for _, v in ipairs(vehicles) do
    if speedOf(v) < M.STUCK_SPEED and not state.cars[v.id] then still[v.id] = state.still and state.still[v.id] or state.now end
  end
  state.still = still
  for _, v in ipairs(vehicles) do
    -- vehicles we know nothing about (parked, left by the player, props) count like the player
    local o = { id = v.id, pos = v.pos, vel = v.vel or vec.new(0, 0, 0), isPlayer = (v.isPlayer or v.unknown) or nil,
      stillT = still[v.id] and state.now - still[v.id] or nil }
    local car = state.cars[v.id]
    if car and car.off then o.wreck = true end
    if car and not car.off then
      if car.connId then o.connId, o.s = car.connId, car.connS
      else o.laneId, o.s = car.laneId, car.s end
      o.phase = car.rs.phase
      o.waitT = car.rs.waitT
      o.arrivedAt = car.rs.arrivedAt
      o.waitingFor = car.rs.waitingFor
      o.planConnId = car.plan and car.plan.connId or nil
      o.nextConnId = car.connId and car.nextPlan and car.nextPlan.connId or nil
      o.behind = car.debug and car.debug.leader or nil
      o.targetLane = car.plan and car.plan.targetLane or nil
      local b = state.cfg.behaviour
      local d = b and b.directive and b.directive(v.id)
      o.waives = d and d.waive and not car.connId or nil
      local tr = b and b.traits and b.traits(v.id)
      if tr then o.speedF, o.accelF = math.max(1, tr.speed or 1), math.max(1, tr.accel or 1) end
    else
      local loc = locs[v.id]
      if loc then
        if loc.connId then o.connId, o.s = loc.connId, loc.s
        else o.laneId, o.s = loc.laneId, loc.s end
      end
    end
    others[#others + 1] = o
  end
  return others
end
M.buildOthers = buildOthers

-- ---------------------------------------------------------------- tick
local function restart(state, car, spot, reserved, cmds, why)
  reserved[#reserved + 1] = spot.pos
  if not (finiteVec(spot.pos) and finiteVec(spot.dir)) then log(state, 'respawn spot not finite, skipped'); return end
  cmds[#cmds + 1] = { kind = 'respawn', vehId = car.id, pos = spot.pos, dir = spot.dir, laneId = spot.laneId, s = spot.s }
  local origin = car.origin
  resetCar(car)
  car.origin = origin
  car.laneId, car.s, car.speed = spot.laneId, spot.s, 0
  car.respawnedAt = state.now
  car.noSpotSince = nil
  if why == 'too far away' then return end -- all the time, no news
  car.respawns = (car.respawns or 0) + 1
  if why ~= 'dead end' or car.respawns <= 3 or car.respawns % 20 == 0 then
    log(state, string.format('car %s respawned (%s, %d times so far)', tostring(car.id), why, car.respawns))
  end
end

-- one car that is far away starts again near the player
local function bringNear(state, vehicles, reserved, rng, cmds)
  if not (state.cfg.near and state.focus) or state.now - (state.nearAt or -math.huge) < nearTraffic.EVERY_S then return end
  state.nearAt = state.now
  local id = M.farCar(state)
  if not id then return end
  local others, res = {}, {}
  for _, v in ipairs(vehicles) do if v.id ~= id then others[#others + 1] = v end end
  for _, p in ipairs(reserved) do res[#res + 1] = p end
  for _, p in ipairs(state.extraReserved or {}) do res[#res + 1] = p end
  local spot = M.pickNear(state, others, rng, res)
  if spot then restart(state, state.cars[id], spot, reserved, cmds, 'too far away') end
end

local function respawnOrDespawn(state, car, vehicles, reserved, rng, cmds, why)
  -- where our lanes end the game's own AI would turn round and drive back against the traffic: only a car that left
  -- the lanes somewhere else goes back to it, the others start again on another road
  if car.origin == 'traffic' and why == 'left the network' then
    cmds[#cmds + 1] = { kind = 'release', vehId = car.id }
    state.released[car.id] = state.now
    state.cars[car.id] = nil
    log(state, string.format('car %s released to stock traffic (%s)', tostring(car.id), why))
    return
  end
  local others = {}
  for _, v in ipairs(vehicles) do if v.id ~= car.id then others[#others + 1] = v end end
  -- a network entry lane start first, else anywhere on a lane
  local res = {}
  for _, p in ipairs(reserved) do res[#res + 1] = p end
  for _, p in ipairs(state.extraReserved or {}) do res[#res + 1] = p end
  local spot = M.pickNear(state, others, rng, res) or M.pickSpawns(state, others, 1, rng, true, res)[1]
    or M.pickSpawns(state, others, 1, rng, false, res)[1]
  if not spot then
    -- wait (the car stands at its lane end / where it is stuck) and retry every tick
    car.noSpotSince = car.noSpotSince or state.now
    if state.now - car.noSpotSince < M.NO_SPOT_WAIT or car.origin == 'traffic' then return end -- the game's cars are not ours to delete
    cmds[#cmds + 1] = { kind = 'despawn', vehId = car.id }
    state.cars[car.id] = nil
    log(state, string.format('car %s despawned (%s, no free lane start for %.0f s)', tostring(car.id), why,
      M.NO_SPOT_WAIT))
    return
  end
  restart(state, car, spot, reserved, cmds, why)
end

-- reaction time at the front of a queue or at a light; a sleeping driver takes a few seconds more
M.SLEEP_S = 4.0
function M.startsLate(state, car, tr, mistakes)
  -- a gap in traffic is only good when it is taken at once: no late start into it
  if car.heldForGap then return false end
  local wait = (tr.startDelay or 0) + (mistakes and mistakes.sleep and not car.connId and M.SLEEP_S or 0)
  if wait <= 0 then return false end
  car.freeSince = car.freeSince or state.now
  if state.now - car.freeSince >= wait then
    car.freeSince = nil
    if mistakes then mistakes.sleep = nil end -- awake now
    return false
  end
  if state.now - car.freeSince > (tr.startDelay or 0) then tellBroke(car, state.cfg.behaviour, 'sleep') end
  return true
end

-- impatient drivers honk when they have stood behind something for a while, and again now and then
local function honk(state, car, tr, waiting, dt, cmds)
  if not tr.honkAfter or tr.honkAfter <= 0 or not waiting then car.honkT = 0; return end
  car.honkT = (car.honkT or 0) + dt
  if car.honkT >= tr.honkAfter then
    car.honkT = -tr.honkAfter
    cmds[#cmds + 1] = { kind = 'honk', vehId = car.id }
  end
end

-- now and then a driver changes lanes just because: every LANE_EVERY s, divided by traits.laneChange
-- (0 = never). The wish stays until there is a lane and a gap for it.
M.LANE_EVERY = { 30, 90 }
local function wishesLane(state, car, tr)
  local rate = state.cfg.wishes == false and 0 or tr.laneChange or 1
  if rate <= 0 then car.wishAt = nil; return nil end
  if not car.wishAt then
    car.wishSeed = ((car.wishSeed or ((tonumber(car.id) or 1) * 7919 + 13)) * 16807) % 2147483647
    local u = car.wishSeed / 2147483647
    car.wishAt = state.now + (M.LANE_EVERY[1] + (M.LANE_EVERY[2] - M.LANE_EVERY[1]) * u) / rate
  end
  return state.now >= car.wishAt
end

-- a red light a racing car only yields at
M.RACE_LANE = 80      -- m to the junction a race start needs to change lanes for the straightest way
M.RACE_TOP = 250       -- km/h, when the add-on names none
local RACE_IGNORES = { yield = true, stop = true, red = true }
M.RACE_RESEND = 1.0   -- s: paths of a racing car are never older
local LIGHT = { red = true, amber = true, redAmber = true, flashGreen = true }
local function raceRule(ruleOf)
  return function(c)
    local r = ruleOf(c)
    return LIGHT[r] and 'yield' or r
  end
end

-- the lane next to vehicle o, on the car's own side when there is a choice; nil = none
local function laneBeside(net, car, o)
  local ol = o and o.laneId and not o.connId and network.lane(net, o.laneId)
  local cl = network.lane(net, car.laneId)
  if not ol or not cl or ol.roadId ~= cl.roadId then return nil end
  local a, b = network.adjacentLanes(net, o.laneId, o.s)
  a, b = a or nil, b or nil
  if a == car.laneId or b == car.laneId then return car.laneId end
  return b or a
end

-- zipping in where a lane ends: of two cars side by side the one behind eases off, so there is a gap in time.
-- Returns the speed (km/h) it eases off to, or nil.
M.ZIP_GAP, M.ZIP_GAP_S, M.ZIP_EASE = 12, 0.4, 2.5 -- m, s of own speed, m/s slower than the car beside
local function zipSpeed(state, car, others)
  if car.connId then return nil end
  local net = state.net
  -- the lane a car's own lane ends into, when it is close to that end
  local function into(laneId, s, speed, connId)
    local c = connId and net.connectors[connId]
    if not c or c.fromS ~= nil or c.fromLane ~= laneId then return nil end
    local a, b = network.lane(net, laneId), network.lane(net, c.toLane)
    if a and b and a.roadId == b.roadId and a.dir == b.dir and a.poly.length - s <= rules.mergeRoom(speed) then return c.toLane end
  end
  local mine = into(car.laneId, car.s, car.speed, car.plan and car.plan.connId)
  local poly = network.lane(net, mine or car.laneId).poly
  local me, cap = nil, nil
  for _, o in ipairs(others) do
    if o.id ~= car.id and o.laneId and not o.connId and o.s then
      local v = speedOf(o)
      if (mine and o.laneId == mine) or (not mine and into(o.laneId, o.s, v, o.planConnId) == car.laneId) then
        me = me or (mine and spline.closestS(poly, spline.pointAt(network.lane(net, car.laneId).poly, car.s)) or car.s)
        local d = (mine and o.s or spline.closestS(poly, o.pos)) - me
        if d < M.ZIP_GAP + M.ZIP_GAP_S * car.speed and (d > 0.5 or d > -0.5 and idLess(o.id, car.id)) then
          cap = math.min(cap or math.huge, math.max(10, (v - M.ZIP_EASE) * 3.6))
        end
      end
    end
  end
  return cap
end

local UNDER_S = 5 -- s: an undertaker makes up its mind anew this often
local function undertakes(state, car, tr, rng)
  local chance = tr.undertake or 0
  if chance <= 0 then return nil end
  if state.now >= (car.underAt or 0) then car.underAt, car.under = state.now + UNDER_S, rng() < chance end
  return car.under or nil
end

-- s of a swerve, m at least; the car stays inside its lane
M.SWERVE_S, M.SWERVE_M = 1.5, 14
M.ASIDE_V = 0.5 -- m/s sideways inside the lane
local function swerve(car, d, lane, tr, pts)
  local w = d and d.swerve
  if w and w.n ~= car.swerveN then
    car.swerveN = w.n
    local room = math.max(0, lane.width / 2 - M.CAR_HALF_WID - 0.2 - math.abs(tr.side or 0) - (tr.weave or 0))
    car.swerve = { amp = math.max(-room, math.min(room, w.amp or 0)), at = (car.odo or 0) + 2,
      len = math.max(M.SWERVE_M, M.SWERVE_S * car.speed) }
  end
  local s = car.swerve
  if not s then return pts end
  local from = s.at - (car.odo or 0)
  if from + s.len < 0 or car.connId then car.swerve = nil; return pts end
  return M.bump(pts, s.amp, from, s.len)
end

-- what an add-on may want to know about a car: { laneId, onConn, speed, rule = rule of the junction it is coming up to, dist = m to it }
M.JUNCTION_NEAR = 60 -- m
function M.carInfo(state, id)
  local car = state.cars[id]
  if not car then return nil end
  local c = car.plan and car.plan.connId and state.net.connectors[car.plan.connId]
  local lane = c and c.fromLane == car.laneId and network.lane(state.net, car.laneId)
  if not lane or spline.aheadDist(lane.poly, car.s, wrapS(lane.poly, c.fromS or lane.poly.length)) > M.JUNCTION_NEAR then c = nil end
  local ahead = c and spline.aheadDist(lane.poly, car.s, wrapS(lane.poly, c.fromS or lane.poly.length)) or nil
  return { laneId = car.laneId, onConn = car.connId ~= nil, speed = car.speed, rule = c and state.ruleOf(c) or nil, dist = ahead }
end

-- Turn signals of a lane change: on for SIGNAL_S before the car moves over, off once it is in the new lane or gave up.
-- Returns true while the change has to wait. No time left (the lane ends, the exit is near): signals and goes.
M.SIGNAL_S, M.SIGNAL_KEEP, M.SIGNAL_ROOM = 1.5, 3, 15 -- s before, s after the last wish, m
local function signalFirst(state, car, out, pos, cmds)
  local net, nid = state.net, out.doLaneChange
  local lane = network.lane(net, car.laneId)
  local p, t = spline.pointAt(network.lane(net, nid).poly, (spline.closestS(network.lane(net, nid).poly, pos))), spline.tangentAt(lane.poly, car.s)
  local dir = t.x * (p.y - pos.y) - t.y * (p.x - pos.x) > 0 and -1 or 1
  local b = car.blink
  if not b or b.lane ~= nid then
    if not b or b.dir ~= dir then cmds[#cmds + 1] = { kind = 'signal', vehId = car.id, dir = dir } end
    b = { dir = dir, lane = nid, since = state.now }
    car.blink = b
  end
  b.seen = state.now
  if state.now - b.since >= M.SIGNAL_S - 1e-9 then return false end
  if out.byChoice then return true end
  local c = car.plan and car.plan.connId and net.connectors[car.plan.connId]
  local room = lane.poly.closed and math.huge or lane.poly.length - car.s
  if c and c.fromLane == car.laneId and c.fromS then room = math.min(room, c.fromS - car.s) end
  if car.plan and car.plan.changeBy and car.plan.targetLane ~= car.laneId then
    room = math.min(room, spline.aheadDist(lane.poly, car.s, wrapS(lane.poly, car.plan.changeBy)))
  end
  return room > M.SIGNAL_ROOM + M.SIGNAL_S * car.speed
end
local function signalOff(state, car, cmds)
  local b = car.blink
  if not b then return end
  if car.laneId == b.lane and not car.connId then
    if (car.latD or 0) > 0.6 and state.now - b.seen < 2 * M.SIGNAL_KEEP or state.now - b.seen < 1 then return end
  elseif not car.connId and state.now - b.seen < M.SIGNAL_KEEP then return end
  car.blink = nil
  cmds[#cmds + 1] = { kind = 'signal', vehId = car.id, dir = 0 }
end

local function processCar(state, P, id)
  local net, others, othersById, byId = state.net, P.others, P.othersById, P.byId
  local vehicles, reserved, rng, dt, cmds = P.vehicles, P.reserved, P.rng, P.dt, P.cmds
  local car = state.cars[id]
  local v = byId[id]
  if car and not (car.straight and v) then car.gas = nil end
  local d = car and state.cfg.behaviour and state.cfg.behaviour.directive and state.cfg.behaviour.directive(id) or nil
  if car and car.laneId and v and not car.off and not (d and d.off) then
    -- creep (timeout 1) lasts only while its blocker stands still and the car has not got past it
    if car.creep then
      local b = othersById[car.creep.blocker]
      if not b or speedOf(b) >= M.STUCK_SPEED or state.now > car.creep.untilT
          or vec.dist(v.pos, car.creep.from) > M.CREEP_DIST
          or (car.creep.connId ~= (car.plan and car.plan.connId) and car.creep.connId ~= car.connId) then
        car.creep = nil
      end
    end
    -- while creeping, the rules run without that one blocker; every other hold stays
    local ctxOthers = others
    if car.creep then
      ctxOthers = {}
      for _, o in ipairs(others) do if o.id ~= car.creep.blocker then ctxOthers[#ctxOthers + 1] = o end end
    end
    local ctxCar = { id = id, speed = car.speed, plan = car.plan, state = car.rs }
    if car.connId then
      local c = net.connectors[car.connId]
      ctxCar.connId, ctxCar.laneId, ctxCar.s = car.connId, c.toLane, c.toS
    else
      ctxCar.laneId, ctxCar.s = car.laneId, car.s
    end
    local b = state.cfg.behaviour
    local tr = b and b.traits and b.traits(id) or NEUTRAL
    ctxCar.roam, ctxCar.latD, ctxCar.wish = car.roam, car.latD, wishesLane(state, car, tr)
    local straight = d and d.race and true or nil
    if straight and not car.straight then -- a race: the straightest way; no lane change for it right before a junction
      car.straight, car.raceWays = true, { seen = {} }
      if not car.connId then
        makePlan(state, car, rng, false)
        if car.plan.targetLane ~= car.laneId and (car.decS or car.s) - car.s < M.RACE_LANE then replanFromLane(state, car, rng) end
        ctxCar.plan = car.plan
      end
    end
    if car.straight and not straight then car.slowDown = true end -- the race is over: brakes down to the limit
    car.straight = straight
    if d and d.move == 'stay' then ctxCar.wish, ctxCar.moveTo = false, car.laneId
    elseif d and d.move then ctxCar.moveTo = d.move
    elseif d and d.beside then ctxCar.moveTo = laneBeside(net, car, othersById[d.beside]) or car.laneId end
    ctxCar.undertake = undertakes(state, car, tr, rng)
    ctxCar.speedX = tr.speed or 1
    ctxCar.keepX = 1 / math.max(0.15, tr.laneChange or 1) -- the lazy ones stay in the fast lane for a while
    local mistakes = mistakesFor(car, b)
    if straight then mistakes = RACE_IGNORES -- no rule counts; a car on its path does
    elseif d and d.awake and mistakes then mistakes.sleep = nil end
    if straight then ctxCar.top, ctxCar.undertake = d.top or M.RACE_TOP, true end
    ctxCar.sinceChange = car.laneChangeAt and state.now - car.laneChangeAt
    local profile = state.cfg.profile
    if tr ~= NEUTRAL or mistakes then profile = rulesProfile(profile, tr, mistakes, car.rs.waitT) end
    local out = rules.decide({ net = net, conflicts = state.conflicts, car = ctxCar, others = ctxOthers,
      dt = dt, now = state.now, profile = profile, ruleOf = (straight or d and d.emergency) and raceRule(state.ruleOf) or state.ruleOf, lightInfo = state.lightInfo,
      geo = state.geo })

    if out.broke == 'lane' then tellBroke(car, b, 'lane')
    elseif not car.connId then
      -- counts once it really drives over the line; once committed the rules no longer repeat it
      local keep = out.phase == 'go' and car.willBreak
      if keep == 'red' then
        local c = car.plan and net.connectors[car.plan.connId]
        keep = c and state.ruleOf(c) == 'red' and 'red' -- it turned green in time
      end
      car.willBreak = out.broke or keep or nil
    elseif car.willBreak then
      tellBroke(car, b, car.willBreak)
      car.willBreak = nil
    end

    if not car.connId then
      if out.replan then replanFromLane(state, car, rng) end
      if out.doLaneChange and not straight and out.broke ~= 'lane' and signalFirst(state, car, out, v.pos, cmds) then out.doLaneChange = nil end
      if out.doLaneChange then
        changeLane(state, car, out.doLaneChange, v.pos, out.byChoice)
        car.wishAt = nil
        local me = othersById[id] -- the cars after us in this tick must see where we go
        if me then me.laneId, me.s, me.planConnId = car.laneId, car.s, car.plan and car.plan.connId or nil end
      end
    end

    signalOff(state, car, cmds)
    local lane = network.lane(net, car.laneId)
    -- holds
    local ruleHoldD, crossH
    if not car.connId and out.holdAtS and not out.doLaneChange then
      ruleHoldD = math.max(0, spline.aheadDist(lane.poly, car.s, wrapS(lane.poly, out.holdAtS)))
      if lane.poly.closed and ruleHoldD > lane.poly.length - 3 then ruleHoldD = 0 end
    end
    crossH = not straight and crossHold(state, car, ctxOthers, tr) or nil
    local ruleHeld = ruleHoldD ~= nil or crossH ~= nil
    local blockerId = out.waitingFor or (crossH and crossH.blocker)

    -- timeout 1: held for HOLD_TIMEOUT by ONE blocker that stood still the whole time
    if ruleHeld and car.speed < M.STUCK_SPEED and not car.creep then
      car.holdT = car.holdT + dt
      local b = blockerId ~= nil and othersById[blockerId]
      if b and speedOf(b) < M.STUCK_SPEED then
        if car.blockStill and car.blockStill.id == b.id then car.blockStill.t = car.blockStill.t + dt
        else car.blockStill = { id = b.id, t = dt } end
      else
        car.blockStill = nil
      end
      if car.blockStill and car.blockStill.t >= M.HOLD_TIMEOUT - 1e-9 and car.holdT >= M.HOLD_TIMEOUT - 1e-9 then
        car.creep = { blocker = b.id, untilT = state.now + M.CREEP_MAX_S, connId = car.plan and car.plan.connId,
          from = v.pos }
        car.holdT, car.blockStill = 0, nil
        log(state, string.format('car %s held %.0f s by stationary %s %s: proceeding at %d km/h',
          tostring(id), M.HOLD_TIMEOUT, b.isPlayer and 'player' or 'vehicle', tostring(b.id), M.CREEP_KMH))
      end
    elseif not car.creep then
      car.holdT, car.blockStill = 0, nil
    end

    -- path and leader (any vehicle physically on the path, the creep blocker included)
    car.heading = headingOf(v.vel, v.dir)
    local raw, terminal = rawPath(state, car, v.pos)
    local cruise = state.cfg.cruise and raw[1] and M.updateCruise(car, (raw[1].speedKmh or 50) / 3.6 * (tr.speed or 1)) or nil
    local heading = headingOf(v.vel, v.dir) or (raw[2] and vec.sub(raw[2].pos, raw[1].pos))
    local ahead = vehicles
    if car.creep and car.creep.mutual then
      ahead = {}
      for _, o in ipairs(vehicles) do if o.id ~= car.creep.blocker then ahead[#ahead + 1] = o end end
    end
    local leader = findLeader(car, v.pos, heading, raw, ahead)
    -- two cars that both stand because of the other: one of them squeezes past
    local lead = leader and state.cars[leader.o.id]
    if lead and lead.debug and lead.debug.leader == id and car.speed < M.STUCK_SPEED and lead.speed < M.STUCK_SPEED then
      car.mutualT = (car.mutualT or 0) + dt
      if car.mutualT >= M.MUTUAL_S and not car.creep and not lead.creep and (lead.rs.waitingFor ~= nil or idLess(id, leader.o.id)) and not out.waitingFor then
        car.creep = { blocker = leader.o.id, untilT = state.now + M.CREEP_MAX_S, connId = car.plan and car.plan.connId, from = v.pos, mutual = true }
      end
    else car.mutualT = nil end
    local holdD, holdKey
    local function addHold(d, key)
      if d and (not holdD or d < holdD) then holdD, holdKey = d, key end
    end
    if ruleHoldD then addHold(ruleHoldD, 'r' .. tostring(out.holdAtS and math.floor(out.holdAtS + 0.5))) end
    local toGoal = car.goal and not car.connId and goal.ahead(car.goal, net, car.laneId, car.s)
    if d and d.chase then toGoal = nil end
    if toGoal and toGoal < 150 then addHold(toGoal, 'goal') end
    local toldToHold = (d and d.hold or toGoal and toGoal < 3) and car.speed < 1.5
    if toldToHold then addHold(0, 'told') end
    if crossH then addHold(crossH.d, 'x' .. math.floor(crossH.s + 0.5)) end
    local leaderV, leaderD, leaderKey
    local queued = false
    if leader then
      if leader.v < 1.0 then
        addHold(math.max(0, leader.d - mul(tr, 'followGap', M.FOLLOW_GAP)),
          string.format('f%s@%d,%d', tostring(leader.o.id), math.floor(leader.o.pos.x + 0.5), math.floor(leader.o.pos.y + 0.5)))
        -- queued behind a controlled car: that car has its own timeouts
        queued = state.cars[leader.o.id] ~= nil
      else
        leaderD, leaderV = leader.d, leader.v
        leaderKey = tostring(leader.o.id) .. ':' .. math.floor(leader.v / 2)
      end
    end

    -- honk at a car in front that does not move, but not when that car waits at a red light
    local lc = leader and state.cars[leader.o.id]
    local lconn = lc and lc.plan and lc.plan.connId and net.connectors[lc.plan.connId]
    local atRed = lconn and not lc.connId and state.ruleOf and state.ruleOf(lconn) == 'red'
    honk(state, car, tr, leader and leader.v < 1.0 and leader.d < 15 and car.speed < M.STUCK_SPEED and not atRed, dt, cmds)

    -- dead end: no way on from an open lane
    local plan = car.plan
    local deadEnd = not car.connId and plan and plan.deadEnd and not lane.poly.closed
      and lane.poly.length - car.s <= M.DEAD_END_DIST

    -- timeout 2: stuck while not held by rules
    -- (behind the player at a red light it is the light that holds it)
    local own = not car.connId and plan and plan.connId and net.connectors[plan.connId]
    local red = own and leader and state.ruleOf(own) == 'red'
    if car.speed < M.STUCK_SPEED and not ruleHeld and not queued and not red and not deadEnd and not toldToHold then
      car.stuckT = car.stuckT + dt
    else
      car.stuckT = 0
    end

    local handled = false
    if deadEnd or car.stuckT > M.STUCK_TIMEOUT then
      local before = car.respawns
      respawnOrDespawn(state, car, vehicles, reserved, rng, cmds,
        deadEnd and 'dead end' or string.format('stuck %.0f s', M.STUCK_TIMEOUT))
      handled = state.cars[id] == nil or car.respawns ~= before
    end
    if handled then car.gas = nil else
      local cap = car.creep and M.CREEP_KMH or d and d.cap or nil
      local zip = zipSpeed(state, car, ctxOthers)
      if zip then cap = math.min(cap or zip, zip) end
      -- place in the lane; d.aside: at its edge, for somebody in a hurry behind. Moves there bit by bit
      local side = tr.side or 0
      if d and d.aside then
        -- to the outside; in the fast lane of several to the other side: a way opens between the lanes
        local left, right = network.adjacentLanes(net, car.laneId, car.s)
        local slow, fast = right, left
        if net.drivingSide == 'left' then slow, fast = left, right end
        local out = net.drivingSide == 'left' and 1 or -1
        if slow and not fast then out = -out end
        side = math.max(0, lane.width / 2 - M.CAR_HALF_WID - 0.1) * out
      end
      local now = car.sideNow or tr.side or 0
      car.sideNow = now + math.max(-M.ASIDE_V * dt, math.min(M.ASIDE_V * dt, side - now))
      local element = car.connId and ('c' .. car.connId) or ('l' .. car.laneId)
      local sig = table.concat({ element, tostring(plan and plan.connId), tostring(car.nextPlan and car.nextPlan.connId),
        tostring(holdKey), tostring(leaderKey), car.creep and 'creep' or '',
        cap and not car.creep and math.floor(cap / 4) or '', math.floor(car.sideNow * 5 + 0.5), d and d.swerve and d.swerve.n or '' }, '|')
      local along = v.vel and v.dir and vec.dot(v.vel, v.dir) or car.speed
      if d and along < -M.ROLLS_BACK then
        if not car.rollsBack then log(state, string.format('car %s rolled backwards at %.1f m/s: stopped', tostring(id), -along)) end
        car.rollsBack = true
      elseif along > -0.3 then car.rollsBack = nil end
      local takeover = car.needsTakeover
      -- setMode('stop') only once slow (or right at the point); before that the braking path stops it
      local sendHold = holdD and holdD <= M.HOLD_SEND_DIST
        and (car.speed <= M.HOLD_SEND_SPEED or holdD <= M.HOLD_SEND_NEAR) or car.rollsBack
      if holdD and holdD <= M.HOLD_RELEASE_DIST then car.freeSince = nil end -- not free yet
      if ruleHoldD or sendHold then car.heldForGap = out.waitingFor ~= nil end
      -- a race: limits are caps, not a pace to roll at, and the pedal goes down whenever there is room
      if car.slowDown and (straight or car.speed <= 1.15 * (raw[1] and raw[1].speedKmh or 50) / 3.6 * (tr.speed or 1)) then car.slowDown = nil end
      local pathOpts = { v0 = car.speed, holdD = holdD, leaderD = leaderD, leaderV = leaderV,
        terminal = terminal, cruise = not (straight or car.slowDown or d and d.top) and cruise or nil, traits = tr, capKmh = cap, gas = car.gas,
        topKmh = d and d.top or straight and M.RACE_TOP or nil }
      if not straight or sendHold or along < M.GAS_FROM then car.gas = nil
      else car.gas = select(4, M.scriptPath(raw, pathOpts)) or nil end
      if sendHold then
        if car.mode ~= 'held' then
          cmds[#cmds + 1] = { kind = 'hold', vehId = id }
          car.mode, car.lastSig, car.lastSent = 'held', sig, state.now
        end
      elseif car.mode == 'held' and holdD and holdD <= M.HOLD_RELEASE_DIST then
        -- stay held: the hold point barely moved
      elseif car.mode == 'held' and not (d and d.awake) and M.startsLate(state, car, tr, mistakes) then
        -- the way is free, but this driver has not noticed yet
      elseif car.mode ~= 'follow' or sig ~= car.lastSig or car.laneChangeAt == state.now
          or straight and state.now - car.lastSent >= M.RACE_RESEND - 1e-9
          or state.now - car.lastSent >= (leaderD and M.RESEND_S or math.max(M.RESEND_S, M.RESEND_FRAC * (car.sentT or 0))) - 1e-9 then
        local reason = car.mode ~= 'follow' and (car.mode == 'held' and 'release' or 'new')
          or (sig ~= car.lastSig or car.laneChangeAt == state.now) and 'changed' or 'refresh'
        local pts = M.scriptPath(raw, pathOpts)
        pts = sideways(pts, car.sideNow, tr.weave or 0, car.odo or 0)
        pts = swerve(car, d, lane, tr, pts)
        if not finitePoints(pts) then
          log(state, string.format('car %s: path with a non-finite number skipped', tostring(id)))
        elseif #pts >= 2 then
          cmds[#cmds + 1] = { kind = 'path', vehId = id, points = pts, avoidCars = car.creep and true or false,
            takeover = takeover or false, sig = sig, reason = reason }
          car.needsTakeover = false
          car.sentT = pts[#pts].t
          car.mode, car.lastSig, car.lastSent = 'follow', sig, state.now
        elseif car.mode ~= 'held' then
          cmds[#cmds + 1] = { kind = 'hold', vehId = id }
          car.mode, car.lastSig, car.lastSent = 'held', sig, state.now
        end
      end
      car.debug = { phase = car.rs.phase, holdD = holdD, waitingFor = out.waitingFor, creep = car.creep ~= nil,
        crossBlocker = crossH and crossH.blocker, leader = leader and leader.o.id }
    end
  end
end

-- start a decision tick: track, plan, take over, build others[] (one snapshot). An unfinished
-- pass from the previous tick is completed first against its own snapshot.
function M.tickBegin(state, snapshot, dt, rng)
  local leftover = state.pass and M.tickStep(state) or {}
  local net = state.net
  state.now = state.now + dt
  state.rng = rng
  local cmds = leftover
  local vehicles = snapshot.vehicles or {}
  local byId = {}
  for _, v in ipairs(vehicles) do byId[v.id] = v end
  local missing = snapshot.missing or {} -- ids the glue could not read this tick: keep, skip

  -- cars that vanished; a car the player switched into is the player's now
  for _, id in ipairs(sortedKeys(state.cars)) do
    if not byId[id] then
      if not missing[id] then state.cars[id] = nil end
    elseif byId[id].busy then -- somebody else drives it now (a police chase): no command
      state.cars[id] = nil
    elseif byId[id].isPlayer then
      cmds[#cmds + 1] = { kind = 'release', vehId = id, toPlayer = true }
      state.cars[id] = nil
    end
  end

  -- stock traffic handover
  if not state.cfg.takeOverTraffic then
    for _, id in ipairs(sortedKeys(state.cars)) do
      if state.cars[id].origin == 'traffic' then
        cmds[#cmds + 1] = { kind = 'release', vehId = id }
        state.released[id] = state.now
        state.cars[id] = nil
      end
    end
  end

  -- locate uncontrolled vehicles; take over stock traffic on our lanes
  local locs, wrongWay = {}, {}
  for id in pairs(state.against) do if not byId[id] or state.cars[id] then state.against[id] = nil end end
  for _, v in ipairs(vehicles) do
    if not state.cars[v.id] then
      local loc = M.locate(net, v.pos, v.vel, { dir = v.dir, laneIds = state.laneIds, connIds = state.connIds })
      locs[v.id] = loc
      local cool = state.released[v.id] and state.now - state.released[v.id] < M.RELEASE_COOLDOWN
      if v.isTraffic and not v.isPlayer and not v.busy and state.cfg.takeOverTraffic and not cool and loc and loc.laneId then
        M.addCar(state, v.id, 'traffic', loc.laneId, loc.s)
        locs[v.id] = nil
      end
      -- the game's traffic going the wrong way on our lanes: starts again on a right one
      local against = v.isTraffic and not v.isPlayer and not v.busy and state.cfg.takeOverTraffic and not loc and speedOf(v) > 2
        and M.locate(net, v.pos, vec.scale(v.vel, -1), { dir = v.dir and vec.scale(v.dir, -1), laneIds = state.laneIds, lanesOnly = true })
      state.against[v.id] = against and (state.against[v.id] or 0) + dt or nil
      if against and state.against[v.id] >= M.WRONG_WAY_S then
        wrongWay[#wrongWay + 1], state.against[v.id] = { id = v.id, laneId = against.laneId, s = against.s }, nil
      end
    end
  end

  -- track controlled cars
  local reserved = {}
  for _, w in ipairs(wrongWay) do
    respawnOrDespawn(state, M.addCar(state, w.id, 'traffic', w.laneId, w.s), vehicles, reserved, rng, cmds, 'wrong way')
    if not state.cars[w.id].respawns then state.cars[w.id] = nil end -- no room now: looks again later
  end
  local ids = sortedKeys(state.cars)
  local b = state.cfg.behaviour
  for _, id in ipairs(ids) do
    local car, v = state.cars[id], byId[id]
    if not v then goto nextCar end
    car.speed = speedOf(v)
    car.lastPos = v.pos
    local d = b and b.directive and b.directive(id) or nil
    setGoal(state, car, d and d.goal)
    if d and d.rethink and d.rethink ~= car.rethink then
      car.rethink = d.rethink
      if not car.connId then car.plan, car.decS, car.decPrev = nil, nil, nil end
    end
    if d and d.off then -- crashed or running away: not ours for now, for the others it is a vehicle like any
      car.off, car.debug, car.gas, car.straight = true, nil, nil, nil
      locs[id] = M.locate(net, v.pos, v.vel, { dir = v.dir, laneIds = state.laneIds, connIds = state.connIds })
      goto nextCar
    elseif car.off then
      car.off = nil
      resetCar(car)
      local loc = M.locate(net, v.pos, v.vel, { dir = v.dir, laneIds = state.laneIds, lanesOnly = true })
      if loc then car.laneId, car.s = loc.laneId, loc.s end
    end
    car.odo = (car.odo or 0) + car.speed * dt
    if track(state, car, v) then
      car.lostT = 0
    else
      car.lostT = car.lostT + dt
      local loc = M.locate(net, v.pos, v.vel, { dir = v.dir, laneIds = state.laneIds, lanesOnly = true })
      if loc then
        resetCar(car)
        car.laneId, car.s = loc.laneId, loc.s
      elseif car.lostT >= M.LOST_TIMEOUT or car.origin == 'traffic' then
        local lane = not car.connId and car.laneId and network.lane(net, car.laneId)
        local ranOff = lane and car.plan and car.plan.deadEnd and not lane.poly.closed and lane.poly.length - car.s <= M.RAN_OFF
        respawnOrDespawn(state, car, vehicles, reserved, rng, cmds, ranOff and 'dead end' or 'left the network')
      end
    end
    ::nextCar::
  end

  bringNear(state, vehicles, reserved, rng, cmds)

  -- plans (lane cars)
  ids = sortedKeys(state.cars)
  for _, id in ipairs(ids) do
    local car = state.cars[id]
    if car.laneId and not car.connId and byId[id] and not car.off then
      if not car.plan then
        makePlan(state, car, rng, false)
      elseif car.plan.connId == nil and car.decS then
        local lane = network.lane(net, car.laneId)
        local ahead = spline.aheadDist(lane.poly, car.s, wrapS(lane.poly, car.decS))
        local prev = car.decPrev
        if prev and prev < 8 and (ahead < 0 or ahead > prev + 8) then
          makePlan(state, car, rng, true)
        else
          car.decPrev = ahead
        end
      end
    end
  end

  -- one snapshot of everybody, before any decision
  local others = buildOthers(state, vehicles, locs)
  state.lastOthers = others
  local othersById = {}
  for _, o in ipairs(others) do othersById[o.id] = o end

  -- the per-car part runs from tickStep (all at once from tick, or spread over frames by the glue);
  -- every car decides against this one snapshot and this dt
  state.pass = { ids = ids, i = 1, byId = byId, others = others, othersById = othersById, vehicles = vehicles,
    reserved = reserved, rng = rng, dt = dt, cmds = {} }
  return cmds
end

-- decide for up to maxCars more cars of the current pass; returns commands, done
function M.tickStep(state, maxCars)
  local P = state.pass
  if not P then return {}, true end
  P.cmds = {}
  local n = 0
  while P.i <= #P.ids and (not maxCars or n < maxCars) do
    processCar(state, P, P.ids[P.i])
    P.i, n = P.i + 1, n + 1
  end
  local done = P.i > #P.ids
  if done then state.pass = nil end
  return P.cmds, done
end

-- one whole decision tick: tickBegin + every car
function M.tick(state, snapshot, dt, rng)
  local cmds = M.tickBegin(state, snapshot, dt, rng)
  local more = M.tickStep(state)
  for _, c in ipairs(more) do cmds[#cmds + 1] = c end
  return cmds
end

return M
