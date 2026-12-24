-- Traffic rules: stop / yield / merge / lane change / gap acceptance. Pure: no BeamNG globals.
--
-- rules.decide(ctx) -> { targetSpeedKmh, holdAtS, doLaneChange, phase, waitingFor, replan }
--   ctx = { net, conflicts (conflicts.build index), car, others, dt, now, profile, ruleOf?, lightInfo?, geo? }
--   ruleOf(c) -> the connector's rule now (default c.rule): besides yield / stop / rightOfWay the
--     light rules 'red' (hold at the line, never released by gaps), 'amber' (hold if the car can
--     stop at <= BRAKE, else go; decided once and latched until the light shows something else
--     or traffic holds the car, then decided again) and 'flashGreen' (go if the line is
--     reached within lightInfo[connId].remainingS + amberS, else as amber). A light rule never
--     holds a car on its connector or past its line; a car that goes on amber / flashing green
--     still applies the conflict index's gap checks (it gives way as the index says).
--   lightInfo[connId] = { remainingS, amberS } (flashGreen; amberS defaults to 3 s)
--   car = { id, laneId, s, speed (m/s), plan (route.planLane result), state (newCarState),
--           connId (set while the car drives on a connector) }
--   others[i] = { id, pos, vel, laneId?, s?, connId?, phase?, waitT?, arrivedAt?, waitingFor?, isPlayer?,
--                 planConnId?, nextConnId? (on a connector: the one after it), targetLane?, stillT? (s it stands), behind? (id of the vehicle in its way) }
--     (s is along laneId, or along the connector geometry when connId is set; planConnId is
--      the connector the vehicle plans to take next: when given, a lane car is only checked
--      against that connector; without it every connector from its lane is assumed)
--   holdAtS: stop here, in the car's current lane, wrapped to [0, length) on closed lanes.
--   waitingFor: id of the vehicle blocking this car (director copies it into others[]).
--   replan: true when the car is past changeBy and not in plan.targetLane: it holds at the
--     line and the caller should choose an option reachable from the current lane.
--
-- Frames (Ruling I): plan.changeBy may be UNWRAPPED on closed lanes; every comparison is a
-- distance ahead of the car (spline.aheadDist), never a raw s comparison.
local vec = require('revoTraffic/vec')
local spline = require('revoTraffic/spline')
local network = require('revoTraffic/network')
local connectors = require('revoTraffic/connectors')
local route = require('revoTraffic/route')
local M = {}

local NO_CHANGE_ZONE = 30.0  -- m before a yield/stop line (and past changeBy)
local ZONE_R = 8.0           -- conflict zone radius
local BRAKE = 4.5            -- m/s^2
local APPROACH_MARGIN = 10.0 -- approach = comfortable braking distance + this
local COMFORT_DECEL = 3.5    -- m/s^2: as directorCore.COMFORT_DECEL
local STOP_SPEED = 0.5       -- m/s
local AT_LINE = 3.0          -- m: "stopped at the line"
local DEADLOCK_T = 10.0      -- s
local WAIT_TIE = 0.5         -- s: waitT closer than this is a tie (frame skew)
local COS_HEADING = math.cos(math.rad(45))
local PASS_DIST = 50.0
local PASS_DELTA_KMH = 6.0
local PASS_S, PASS_CLOSING_S = 1.6, 6 -- fast roads: s of own speed, s of closing in at the speed it would like: it pulls out before it has to brake
local FAST_KMH = 70          -- limit from which cars keep to the slow side unless they pass somebody
local KEEP_S, KEEP_ROOM, KEEP_CLOSING_S = 4, 40, 14 -- s after a change; m more than where it would pass; s until it reaches the next car there
local SWAP_ROOM = 15.0       -- m + SWAP_S s before the no-change zone needed for a change by choice ...
local SWAP_S = 1.5
local AWAY_ROOM = 40.0       -- m + AWAY_S s ... into a lane without our exit: there has to be time to come back
local AWAY_S = 6.0
local WRECK_DIST = 150       -- m: a wreck this far ahead is seen
local RACE_CHANGE_S = 6      -- s between two lane changes in a race
local RACE_CLOSE, RACE_CLOSE_S = 40, 5 -- m + s until it reaches the slower car: then it passes, before it has to brake much
local WISH_SPEED = 5.0       -- m/s: slower cars do not change lanes just because
local LC_MIN_GAP = 8.0       -- m centre to centre
local RACE_ROOM, RACE_ROOM_S = 12, 0.6 -- m, s: a racing car keeps this clear of the player when it changes lanes
local LC_HEADWAY = 0.35      -- s of the rear car's speed
local LC_CLOSING_S = 2.0     -- s of the speed difference when the rear car is faster
local PLAYER_S = 6.0          -- s the player needs at least to reach a car that moves into its way
local PLAYER_HEADWAY = 1.0    -- s of its speed that stay free in front of it, whoever drives
local ACCEL = 2.0            -- m/s^2 assumed for vehicles pulling away (Ruling M)
local CLEAR_S = 1.5          -- s after our own arrival at a conflict point
local PASSED_S = 2.0         -- s: a vehicle due at the point this long before us is through by then ...
local OCCUPY_T = 2.5         -- s: ... and one moving through the zone only holds us if we arrive within this ...
local MOVING_APPROACH = 5.0  -- m/s: ... both only while we are still approaching at speed (not pulling away)
-- ctx.profile may override these per car; profile.ignore = { yield=, stop=, red=, lane= } makes the
-- car break that rule (out.broke then names the rule it broke)
local DEFAULTS = { gapS = 2.5, stopHoldS = 1.0, laneChangeGapS = 3.0, clearS = CLEAR_S, decel = COMFORT_DECEL,
  passDeltaKmh = PASS_DELTA_KMH }
local UNDER_ROOM = 25.0      -- m free beyond the slow car before it is passed on the slow side
local LATE_LANE = 45.0       -- m before the line: a car ignoring lane discipline cuts across from here
local THROUGH_V = 4.0        -- m/s
local AMBER_S = 3.0          -- s: amber time when lightInfo does not say
local LINE_RULES = { yield = true, equal = true, stop = true, red = true, amber = true, flashGreen = true }

local function defaultRuleOf(c) return c.rule end

function M.newCarState()
  return { phase = 'drive', waitT = 0, stoppedT = 0, arrivedAt = nil }
end

-- ---------- helpers ----------
local function prof(ctx, k)
  local p = ctx.profile
  return (p and p[k]) or DEFAULTS[k]
end

local function wrap(poly, s)
  if poly.closed and poly.length > 0 then return s % poly.length end
  return s
end

-- distance from a to b along poly in travel direction (negative = behind, open polys only)
local function ahead(poly, a, b)
  return spline.aheadDist(poly, a, wrap(poly, b))
end

local function idLess(a, b)
  local na, nb = tonumber(a), tonumber(b)
  if na and nb then return na < nb end
  local sa, sb = tostring(a), tostring(b)
  local xa, xb = tonumber(sa:match('(%d+)$')), tonumber(sb:match('(%d+)$'))
  if xa and xb and xa ~= xb then return xa < xb end
  return sa < sb
end

local function speedOf(o) return o.vel and vec.len(o.vel) or 0 end

local function brakeDist(v) return v * v / (2 * BRAKE) end

-- s of connector c's start projected onto lane (the "line" in the car's lane)
local function lineOnLane(net, lane, c)
  if c.fromLane == lane.id then return wrap(lane.poly, c.fromS or lane.poly.length) end
  local fl = network.lane(net, c.fromLane)
  local p = spline.pointAt(fl.poly, c.fromS or fl.poly.length)
  return wrap(lane.poly, (spline.closestS(lane.poly, p)))
end

-- ---------- gap acceptance ----------
local function isWaiting(o) return o.phase == 'waitGap' or o.phase == 'stopping' end

-- time for o to cover d at current speed v. Ruling M: a vehicle that is not itself waiting
-- (phase nil = player counts as not waiting) may accelerate at ACCEL: d = v t + a t^2 / 2.
-- A waiting vehicle keeps the constant-speed estimate with a 1 m/s floor.
-- vmax (m/s, optional): the vehicle accelerates at ACCEL only up to vmax, then cruises (Ruling Q)
-- o.accelF / o.speedF (optional, >= 1): a driver known to pull away harder / drive faster than the limit
local function timeTo(o, d, v, vmax)
  local ACCEL = ACCEL * (o.accelF or 1)
  if d <= 0 then return 0 end
  if isWaiting(o) then return d / math.max(v, 1.0) end
  if vmax and v >= vmax then return d / math.max(v, 1e-6) end
  if vmax then
    local d1 = (vmax * vmax - v * v) / (2 * ACCEL)
    if d > d1 then return (vmax - v) / ACCEL + (d - d1) / vmax end
  end
  return (-v + math.sqrt(v * v + 2 * ACCEL * d)) / ACCEL
end

-- Ruling Q: the speed another vehicle accelerates up to: its lane's limit, else max(speed, 50 km/h)
local DEFAULT_VMAX = 50 / 3.6
local function vmaxOf(net, o, sp)
  local lim = o.laneId and network.speedAt(net, o.laneId, o.s or 0)
  if lim and lim > 0 then return math.max(sp, lim / 3.6 * (o.speedF or 1)) end
  return math.max(sp, DEFAULT_VMAX * (o.speedF or 1))
end

-- ctx.geo(connId) -> its geometry, kept by the caller; without it it is made anew
local function geoOf(ctx, id) return ctx.geo and ctx.geo(id) or connectors.geometry(ctx.net, id) end

-- does o, on lane laneId at s, leave it by its planned connector before targetS?
local function leavesBefore(net, laneId, s, planId, targetS)
  local c = planId and net.connectors[planId]
  if not c or c.fromLane ~= laneId then return false end
  local poly = network.lane(net, laneId).poly
  local d = ahead(poly, s, c.fromS or poly.length)
  return d >= 0 and d < ahead(poly, s, targetS) - 0.5
end

-- a vehicle on a lane or connector that is not itself part of entry e: it gets there only along the roads, over one
-- connector. nil = it does not, or it still has to give way before that
local function ttaVia(ctx, e, o, sp, vm)
  local net, ruleOf = ctx.net, ctx.ruleOf or defaultRuleOf
  local target, targetS, extra = e.otherId, e.otherS, 0
  if e.otherKind == 'conn' then
    local oc = net.connectors[e.otherId]
    target, targetS, extra = oc.fromLane, oc.fromS or network.lane(net, oc.fromLane).poly.length, e.otherS
  end
  local tl = network.lane(net, target)
  if not tl then return nil end
  local best
  local function via(id)
    local c = net.connectors[id]
    if not c or c.toLane ~= target then return end
    local before = geoOf(ctx, id).length
    if o.connId then before = math.max(0, before - o.s)
    else
      local fl = network.lane(net, c.fromLane)
      local line = ahead(fl.poly, o.s, c.fromS or fl.poly.length)
      if line < -AT_LINE then return end
      line = math.max(0, line)
      -- it has to give way at its own line, and still can
      if ruleOf(c) ~= 'rightOfWay' and o.phase ~= 'go' and (sp < STOP_SPEED or brakeDist(sp) <= line) then return end
      before = before + line
    end
    local after = ahead(tl.poly, wrap(tl.poly, c.toS), targetS)
    if after < 0 or o.connId and leavesBefore(net, target, wrap(tl.poly, c.toS), o.nextConnId, targetS) then return end
    local t = timeTo(o, before + after + extra, sp, vm)
    if not best or t < best then best = t end
  end
  if o.connId then via(o.connId)
  elseif o.planConnId then via(o.planConnId)
  elseif o.phase == nil then for _, id in ipairs(connectors.outgoing(net, o.laneId)) do via(id) end end
  return best
end

-- time-to-arrival of o at conflict entry e, or nil if o is not heading there
local function tta(ctx, e, o, carId)
  local net = ctx.net
  local sp = speedOf(o)
  local vm = vmaxOf(net, o, sp)
  if e.otherKind == 'lane' and o.laneId == e.otherId and not o.connId and o.s then
    local lane = network.lane(net, e.otherId)
    local d = ahead(lane.poly, o.s, e.otherS)
    if d < 0 or leavesBefore(net, o.laneId, o.s, o.planConnId, e.otherS) then return nil end
    return timeTo(o, d, sp, vm)
  end
  if e.otherKind == 'conn' and o.connId == e.otherId and o.s then
    local d = e.otherS - o.s
    if d < 0 then return nil end
    return timeTo(o, d, sp, vm)
  end
  local oc = e.otherKind == 'conn' and net.connectors[e.otherId]
  local headedThere = o.planConnId == nil or o.planConnId == e.otherId
  if oc and headedThere and o.laneId == oc.fromLane and not o.connId and o.s then
    -- on the lane that feeds the priority connector: lane distance to its line + otherS
    local fl = network.lane(net, oc.fromLane)
    local d = ahead(fl.poly, o.s, oc.fromS or fl.poly.length)
    if d >= -AT_LINE then
      d = math.max(0, d)
      if isWaiting(o) and d <= AT_LINE and o.waitingFor ~= nil and o.waitingFor ~= carId then
        -- Ruling N(a), also while creeping at its line: may be released any frame
        return timeTo({}, d + e.otherS, sp, vm)
      end
      if sp < STOP_SPEED then
        -- stationary: a car waiting at its own line (waitGap/stopping) does not move off;
        -- any other stationary car may pull away (Ruling M) unless it is known to plan a
        -- different connector. Mutual holds from guessed plans are broken by mutualRelease.
        -- The player (phase nil) always counts.
        if isWaiting(o) then
          -- Ruling N(a): a car waiting at its line for someone else may be released any
          -- frame; only one waiting for us (or for nothing) stays put
          if d > AT_LINE or o.waitingFor == nil or o.waitingFor == carId then return nil end
          return timeTo({}, d + e.otherS, sp, vm)
        end
        if o.phase ~= nil and o.planConnId ~= nil and o.planConnId ~= e.otherId then return nil end
      end
      return timeTo(o, d + e.otherS, sp, vm)
    end
  end
  -- a lane car known to plan a different connector reaches this point only through that
  -- connector's own entry
  if oc and o.planConnId ~= nil and o.planConnId ~= e.otherId and not o.connId and o.laneId then return nil end
  if (o.laneId or o.connId) and o.s then
    -- in the lane next to it, and about to move over (nobody knows what a person will do)
    local tl = e.otherKind == 'lane' and network.lane(net, e.otherId)
    local ol = tl and o.laneId and network.lane(net, o.laneId)
    if not (ol and ol.roadId == tl.roadId and ol.dir == tl.dir and (o.phase == nil or o.targetLane == e.otherId)) then
      return ttaVia(ctx, e, o, sp, vm)
    end
  end
  local to = vec.sub(e.point, o.pos)
  local dist = vec.len(to)
  if sp < STOP_SPEED or dist < 1e-6 then return nil end
  local toward = vec.dot(o.vel, to) / dist
  if toward < sp * COS_HEADING then return nil end
  return timeTo(o, dist, toward, vm)
end

-- the speed (m/s) the sharpest bend of a connector allows
local TURN_LAT = 4.0 -- m/s^2: as directorCore.LAT_ACC
local function turnSpeed(g)
  if g.turnV then return g.turnV end
  local v = math.huge
  for s = 4, g.length - 4, 2 do
    local a, b = spline.tangentAt(g, s - 3), spline.tangentAt(g, s + 3)
    local turn = math.acos(math.max(-1, math.min(1, vec.dot(vec.norm(a), vec.norm(b)))))
    if turn > 1e-3 then v = math.min(v, math.sqrt(TURN_LAT * 6 / turn)) end
  end
  g.turnV = v
  return v
end

-- when we are at a point myS along our connector, line m away: a car going fast slows down for the bend first
local function myTime(ctx, connId, line, myS)
  local v = ctx.car.speed
  local t = timeTo({}, line + myS, v)
  local vt = turnSpeed(geoOf(ctx, connId))
  if v <= vt then return t end
  local b = (v * v - vt * vt) / (2 * COMFORT_DECEL)
  local t1 = line > b and (line - b) / v + (v - vt) / COMFORT_DECEL or line / ((v + vt) / 2)
  return math.max(t, t1 + myS / vt)
end

-- do two connectors pass so close that two cars on them would touch, though they do not cross?
local SIDE_BY_SIDE, AT_ANGLE = 2.6, 3.6 -- m: side by side; at an angle a car's nose needs more
local function closeBy(ctx, a, b)
  local ga, gb = geoOf(ctx, a), geoOf(ctx, b)
  ga.near = ga.near or setmetatable({}, { __mode = 'k' })
  local r = ga.near[gb]
  if r == nil then
    r = false
    for s = 0, ga.length, 1 do
      local at, d = spline.closestS(gb, spline.pointAt(ga, s))
      if d < SIDE_BY_SIDE or d < AT_ANGLE and vec.dot(vec.norm(spline.tangentAt(ga, s)), vec.norm(spline.tangentAt(gb, at))) < 0.85 then r = true; break end
    end
    ga.near[gb] = r
  end
  return r
end

-- distance o still has to travel to the merge point of sameTarget entry e (nil = unknown)
local function zipperDist(net, e, o)
  if o.connId == e.otherId and o.s then return e.otherS - o.s end
  local oc = net.connectors[e.otherId]
  local headedThere = o.planConnId == nil or o.planConnId == e.otherId
  if oc and headedThere and o.laneId == oc.fromLane and not o.connId and o.s then
    local fl = network.lane(net, oc.fromLane)
    local d = ahead(fl.poly, o.s, oc.fromS or fl.poly.length)
    if d < -1e-6 then return nil end
    return d + e.otherS
  end
end

-- Ruling K: only vehicles on a connector, off-lane, or moving occupy a conflict zone;
-- a stationary vehicle on a lane (waiting upstream of its own line) does not.
local function occupies(o)
  return o.connId ~= nil or o.laneId == nil or speedOf(o) >= STOP_SPEED
end

-- Is o in the way at the point of entry e? Somebody who only stands beside it is not, nor is a car whose way
-- does not touch it: one that crosses ours elsewhere has an entry of its own.
local BODY = 3.0       -- m from the point: a standing vehicle this near covers it
local STANDS_S = 4.0   -- s without moving: it is parked, or waits for something else
local QUEUE = 11.0     -- m
local PAST = 5.5       -- m behind the point, and moving on: we follow it
local function inZone(ctx, connId, e, o)
  local net = ctx.net
  if not occupies(o) and not (e.kind == 'join' and o.laneId == e.otherId) then return false end
  local d = vec.dist(o.pos, e.point)
  local sp = speedOf(o)
  -- a queue right behind the point: no room for us yet
  if e.kind == 'join' and o.laneId == e.otherId and not o.connId and o.s and sp < 3 and d < QUEUE then
    local past = ahead(network.lane(net, e.otherId).poly, e.otherS, o.s)
    if past >= 0 and past < QUEUE then return true end
  end
  if d > ZONE_R or not occupies(o) then return false end
  if o.stillT and o.stillT >= STANDS_S then return d <= BODY end
  if o.phase == nil or sp < STOP_SPEED and not o.laneId then
    if not o.connId or o.phase == nil then return true end
  end
  if o.connId then
    if o.connId == e.otherId then return not (o.s and sp >= 3 and o.s > e.otherS + PAST) end
    local c = net.connectors[o.connId]
    local mine = net.connectors[e.otherId]
    return c ~= nil and (e.otherKind == 'lane' and c.toLane == e.otherId or e.otherKind == 'conn' and mine ~= nil and c.toLane == mine.toLane)
      and not (e.otherKind == 'lane' and leavesBefore(net, c.toLane, c.toS, o.nextConnId, e.otherS)) or d <= BODY or c ~= nil and closeBy(ctx, connId, o.connId)
  end
  -- setting off on a turn that passes close to ours: the one with right of way first, else the lower id
  local pc = o.phase == 'go' and o.planConnId and sp >= STOP_SPEED and net.connectors[o.planConnId]
  if pc and pc.fromLane == o.laneId and pc.fromLane ~= ctx.car.laneId and closeBy(ctx, connId, o.planConnId) then
    local ruleOf = ctx.ruleOf or defaultRuleOf
    local his, mine = ruleOf(pc) == 'rightOfWay', ruleOf(net.connectors[connId]) == 'rightOfWay'
    if his and not mine or his == mine and idLess(o.id, ctx.car.id) then return true end
  end
  local laneId = e.otherId
  if e.otherKind == 'conn' then
    local oc = net.connectors[e.otherId]
    if o.laneId == oc.fromLane then return true end -- at its line, creeping
    laneId = oc.toLane
  end
  if o.laneId ~= laneId then return d <= BODY or o.targetLane == laneId end
  if e.otherKind == 'lane' and o.s then
    if leavesBefore(net, laneId, o.s, o.planConnId, e.otherS) then return d <= BODY end
    local poly = network.lane(net, laneId).poly
    local past = ahead(poly, e.otherS, o.s)
    if sp >= 3 and past > PAST and past < ZONE_R + 2 then return false end
  end
  return true
end

-- does the other connector of conn/conn entry e yield to connId? (zipper only applies
-- when neither side yields)
local function mirrorYields(ctx, connId, e)
  if e.otherKind ~= 'conn' then return false end
  for _, m in ipairs((ctx.conflicts and ctx.conflicts[e.otherId]) or {}) do
    if m.otherId == connId and m.kind == e.kind and m.mustYield then return true end
  end
  return false
end

-- Both connectors must yield to each other (no override, not all-way) and o is waiting,
-- stationary, at the other connector's line: without a tie-break both would leave at once.
-- Returns true if o goes first (longer waitT, tie -> lower id), false if the car goes
-- first, nil if the case does not apply.
local function mutualPrecedence(ctx, connId, e, o)
  if e.otherKind ~= 'conn' or not e.mustYield or e.allWayStop then return nil end
  if not mirrorYields(ctx, connId, e) then return nil end
  local net, car = ctx.net, ctx.car
  local oc = net.connectors[e.otherId]
  if not (oc and o.laneId == oc.fromLane and not o.connId and o.s) then return nil end
  if o.planConnId ~= nil and o.planConnId ~= e.otherId then return nil end
  if speedOf(o) >= STOP_SPEED then return nil end
  local fl = network.lane(net, oc.fromLane)
  if ahead(fl.poly, o.s, oc.fromS or fl.poly.length) > AT_LINE then return nil end
  if car.state.phase == 'go' then return false end -- already won and pulling away
  if o.phase == 'go' then return true end
  local mine, theirs = car.state.waitT, o.waitT or 0
  if math.abs(mine - theirs) > WAIT_TIE then return theirs > mine end
  return idLess(o.id, car.id)
end

-- Entry e where the car has priority: does o already take the other connector across our
-- path? A yielder that left with nobody in sight (or the player) is not held by its own
-- rules any more; we hold for it instead. Counts: o on the other connector before the
-- point, or still within ZONE_R of it; o off-lane within ZONE_R; o on the feeding lane in
-- phase 'go', moving, at its line (it has started across). A car standing at its line
-- (waiting, or released but not moving yet) does not count: it re-checks and yields to us.
local function committedAcross(net, e, o)
  if e.otherKind ~= 'conn' then return false end
  if o.connId == e.otherId and o.s then
    return o.s < e.otherS or vec.dist(o.pos, e.point) <= ZONE_R
  end
  if o.connId == nil and o.laneId == nil then return vec.dist(o.pos, e.point) <= ZONE_R end
  local oc = net.connectors[e.otherId]
  if oc and o.laneId == oc.fromLane and not o.connId and o.s and o.phase == 'go'
      and (o.planConnId == nil or o.planConnId == e.otherId) then
    local sp = speedOf(o)
    if sp < STOP_SPEED then return false end
    local fl = network.lane(net, oc.fromLane)
    local d = ahead(fl.poly, o.s, oc.fromS or fl.poly.length)
    return d >= -AT_LINE and d <= AT_LINE + brakeDist(sp)
  end
  return false
end

-- o is a controlled car (phase known) facing a red light on connector e.otherId that is stopped
-- or can still stop before its line: it will not move off, so it is no gap risk. The player
-- (phase nil) is not trusted to stop at a red; a car in phase 'go' is committed and still counts;
-- a car on a lane leading to the from-lane counts only when stopped.
local function heldByRed(ctx, e, o)
  if e.otherKind ~= 'conn' or o.phase == nil or o.phase == 'go' or o.connId or not o.laneId then return false end
  local oc = ctx.net.connectors[e.otherId]
  if not oc or (ctx.ruleOf or defaultRuleOf)(oc) ~= 'red' then return false end
  if not (o.planConnId == e.otherId or (o.planConnId == nil and o.laneId == oc.fromLane)) then return false end
  local sp = speedOf(o)
  if sp < STOP_SPEED then return true end
  if o.laneId ~= oc.fromLane or not o.s then return false end
  local fl = network.lane(ctx.net, oc.fromLane)
  return brakeDist(sp) <= ahead(fl.poly, o.s, oc.fromS or fl.poly.length)
end

-- first vehicle that blocks the car from taking connId, or nil
-- s the player must be away from a conflict point, whoever drives: nobody pulls out close in front of a person, and
-- a car that joins the player's lane is still slow there while the player comes up from behind
local function playerGap(car, e, o, d, myT)
  local gap = math.max(DEFAULTS.gapS, myT + DEFAULTS.clearS)
  if e.kind ~= 'join' and e.kind ~= 'sameTarget' then return gap end
  local v = speedOf(o)
  local slower = math.max(0, v - math.sqrt(car.speed ^ 2 + 2 * ACCEL * d))
  return gap + slower * slower / (4 * ACCEL) / math.max(v, 1) -- the player eases off a little, half of the difference is ours
end

local function findBlocker(ctx, connId, myDistToLine, ignore)
  local net, car, st = ctx.net, ctx.car, ctx.car.state
  local gapS = prof(ctx, 'gapS')
  local entries = (ctx.conflicts and ctx.conflicts[connId]) or {}
  -- lanes whose cars must stop at an all-way stop shared with this connector
  local allWayLanes = {}
  for _, e in ipairs(entries) do
    local oc = e.allWayStop and e.otherKind == 'conn' and net.connectors[e.otherId]
    if oc then allWayLanes[oc.fromLane] = true end
  end
  for _, e in ipairs(entries) do
    local zipper = e.kind == 'sameTarget' and not e.mustYield and not e.allWayStop
      and not mirrorYields(ctx, connId, e)
    if e.mustYield or e.allWayStop or zipper then
      for _, o in ipairs(ctx.others or {}) do
        local mine = o.id == car.id or ignore[o.id] or o.connId == connId
          or (o.laneId == car.laneId and not o.connId)
        if not mine then
          local waitingAtOther = o.laneId and allWayLanes[o.laneId] and not o.connId
          if e.allWayStop and waitingAtOther and (o.arrivedAt or not o.isPlayer) then
            -- all-way stop: whoever arrived first goes; AI cars not yet stopped must stop
            -- anyway (the player is not trusted to: falls through to the normal checks)
            if o.arrivedAt and (st.arrivedAt == nil or o.arrivedAt < st.arrivedAt
                or (o.arrivedAt == st.arrivedAt and idLess(o.id, car.id))) then
              return o
            end
          else
            local theirs = zipper and zipperDist(net, e, o)
            if theirs then
              -- sameTarget partner: zipper decides, before occupancy (Ruling K)
              local mineD = myDistToLine + e.myS
              -- a partner already released ('go') and moving off its line has won the zipper:
              -- distances alone would flip once it creeps slower than we approach
              local started = o.phase == 'go' and speedOf(o) >= STOP_SPEED and theirs <= e.otherS + AT_LINE
              if started or theirs < mineD or (theirs == mineD and idLess(o.id, car.id)) then return o end
            elseif inZone(ctx, connId, e, o)
                and (speedOf(o) < STOP_SPEED or car.speed < MOVING_APPROACH
                  or myTime(ctx, connId, myDistToLine, e.myS) < OCCUPY_T) then
              -- in the zone: a stopped one always holds us; a moving one is gone before we arrive
              return o
            elseif not zipper and not heldByRed(ctx, e, o) then
              local prec = mutualPrecedence(ctx, connId, e, o)
              if prec ~= nil then
                if prec then return o end
              else
                -- gap: the other must arrive later than gapS AND later than our own arrival
                -- at the point plus CLEAR_S (far conflict points need more than gapS)
                local myT, soonest = myTime(ctx, connId, myDistToLine, e.myS), timeTo({}, myDistToLine + e.myS, car.speed)
                local t = tta(ctx, e, o, car.id)
                local passed = car.speed >= MOVING_APPROACH and t and t < soonest - PASSED_S
                -- standing at the line: one that is through well before we get there, even if it does not speed up
                if t and not passed and not o.isPlayer and speedOf(o) >= THROUGH_V and e.kind == 'join' and o.laneId == e.otherId then
                  passed = ahead(network.lane(net, o.laneId).poly, o.s, e.otherS) / speedOf(o) < 0.8 * soonest - CLEAR_S
                end
                if t and t <= math.max(gapS, myT + prof(ctx, 'clearS')) and not passed then return o end
                if t and o.isPlayer and not passed and t <= playerGap(car, e, o, myDistToLine + e.myS, myT) then return o end
              end
            end
          end
        end
      end
    elseif e.laneYields then
      -- the lane's cars give way to us, but not one too close to stop, and nobody trusts the player to
      for _, o in ipairs(ctx.others or {}) do
        if o.id ~= car.id and not ignore[o.id] and o.laneId == e.otherId and not o.connId and o.s then
          local d = ahead(network.lane(net, o.laneId).poly, o.s, e.otherS)
          local sp = speedOf(o)
          if sp >= STOP_SPEED and (vec.dist(o.pos, e.point) <= ZONE_R or d >= 0 and (o.phase == nil or brakeDist(sp) > d - ZONE_R - 1)) then
            local t = tta(ctx, e, o, car.id)
            local myT = myTime(ctx, connId, myDistToLine, e.myS)
            if vec.dist(o.pos, e.point) <= ZONE_R or t and t <= math.max(gapS, myT + prof(ctx, 'clearS')) then return o end
          end
        end
      end
    elseif e.otherKind == 'conn' then
      -- we have priority here, but a yielder already committed across our path still holds us
      for _, o in ipairs(ctx.others or {}) do
        local mine = o.id == car.id or ignore[o.id] or o.connId == connId
          or (o.laneId == car.laneId and not o.connId)
        if not mine and committedAcross(net, e, o) then return o end
      end
    end
  end
end

-- blocker after the deadlock guard (Review Focus 4)
local function blockerWithGuard(ctx, connId, distToLine, extraIgnore)
  local car, st = ctx.car, ctx.car.state
  local ignore = {}
  for id in pairs(extraIgnore or {}) do ignore[id] = true end
  -- somebody who stands and lets others go first, or stands because we are in its way
  for _, o in ipairs(ctx.others or {}) do
    if speedOf(o) < STOP_SPEED and (o.waives or o.behind ~= nil and o.behind == car.id) then ignore[o.id] = true end
  end
  if st.grantedOver ~= nil then
    -- the grant only covers the other car while it stays on its lane and either stays put
    -- or still declares it is waiting for us (N1)
    for _, o in ipairs(ctx.others or {}) do
      if o.id == st.grantedOver and o.laneId and not o.connId
          and (speedOf(o) < STOP_SPEED or o.waitingFor == car.id) then
        ignore[o.id] = true
      end
    end
  end
  while true do
    local b = findBlocker(ctx, connId, distToLine, ignore)
    if b and st.grantedOver ~= nil and b.id ~= st.grantedOver then st.grantedOver = nil end
    if not b then return nil end
    local resolvable = st.waitT > DEADLOCK_T and b.waitingFor ~= nil and b.waitingFor == car.id
    if not resolvable then return b end
    local mine, theirs = st.waitT, b.waitT or 0
    local iWin = (mine > theirs + WAIT_TIE) or (math.abs(mine - theirs) <= WAIT_TIE and idLess(car.id, b.id))
    if not iWin then return b end
    -- sticky until the car is on its connector or past the line (no livelock)
    st.grantedOver = b.id
    ignore[b.id] = true
  end
end

-- Ruling N(b): waitingFor cycles. Follow the waitingFor chain from startId; if it returns
-- to this car through vehicles standing still on their lanes, return the members, else nil.
local function cycleFrom(ctx, startId)
  local car = ctx.car
  local byId = {}
  for _, o in ipairs(ctx.others or {}) do byId[o.id] = o end
  local members, seen, id = {}, {}, startId
  while id ~= nil and not seen[id] do
    if id == car.id then return members end
    local o = byId[id]
    if not o or not o.laneId or o.connId or speedOf(o) >= STOP_SPEED or o.phase == 'go' then return nil end
    members[#members + 1] = o
    seen[id] = true
    id = o.waitingFor
  end
  return nil
end

-- precedence within a cycle: longest waitT first, then lowest id. Exact comparison (a
-- tolerance would not be transitive over 3+ members, so two members could both win); every
-- member sees the same waitT values from the director's snapshot.
local function cycleWinnerIsMe(ctx, members)
  local car = ctx.car
  local bestId, bestT = car.id, car.state.waitT
  for _, o in ipairs(members) do
    local t = o.waitT or 0
    if t > bestT + 1e-6 or (math.abs(t - bestT) <= 1e-6 and idLess(o.id, bestId)) then
      bestId, bestT = o.id, t
    end
  end
  return bestId == car.id
end

-- ---------- lane change ----------
-- is there room for the car on lane nid? Next to cars of our own speed a short gap will do; the faster the
-- rear one of the two closes in, the longer it must be. laneChangeGapS (3 = normal) scales it.
-- onlyPlayer: a driver that looks out for nobody else
local function laneGapOk(ctx, lane, nid, onlyPlayer)
  local net, car = ctx.net, ctx.car
  local nl = network.lane(net, nid)
  if not nl then return false end
  local np = nl.poly
  local ns = spline.closestS(np, spline.pointAt(lane.poly, car.s))
  local f = prof(ctx, 'laneChangeGapS') / 3.0
  for _, o in ipairs(ctx.others or {}) do
    if o.id ~= car.id and (o.isPlayer or not onlyPlayer) then
      local os
      if o.laneId == nid and not o.connId and o.s then os = o.s
      elseif o.laneId == nid or not o.laneId or o.connId or o.isPlayer then -- the player may be between two lanes
        local s, d = spline.closestS(np, o.pos)
        if d <= nl.width * (o.laneId and o.laneId ~= nid and not o.connId and 0.75 or 1) then os = s end
      end
      if os then
        local d = spline.aheadDist(np, ns, os)
        if np.closed and d > np.length / 2 then d = d - np.length end
        local vo = o.vel and vec.dot(o.vel, spline.tangentAt(np, os)) or 0
        local rear, front = car.speed, vo
        if d < 0 then rear, front = vo, car.speed end
        local closing = math.max(0, rear - front)
        if car.top and o.isPlayer and math.abs(d) < RACE_ROOM + RACE_ROOM_S * math.max(car.speed, vo) then return false end
        local need = LC_MIN_GAP + math.max(f * (LC_HEADWAY * math.max(0, rear) + LC_CLOSING_S * closing),
          closing * closing / (2 * BRAKE))
        -- a person cannot see it coming: no driver, however pushy, pulls out close in front of the player
        if o.isPlayer and d < 0 and not car.top then need = math.max(need, LC_MIN_GAP + PLAYER_HEADWAY * vo + PLAYER_S * closing) end
        if math.abs(d) < need then return false end
      end
    end
  end
  return true
end

-- adjacent lane one step from lane toward lane `toward` (same road and direction)
local function stepToward(net, lane, toward, s)
  local tl = network.lane(net, toward)
  if not tl or tl.roadId ~= lane.roadId or tl.dir ~= lane.dir then return nil end
  local a, b = network.adjacentLanes(net, lane.id, s)
  for _, nid in ipairs({ a or false, b or false }) do
    if nid then
      local nl = network.lane(net, nid)
      if math.abs(nl.index - tl.index) < math.abs(lane.index - tl.index) then return nid end
    end
  end
end

-- a lane that ends is used first; merging starts this far before its end
local MERGE_ROOM, MERGE_S = 40, 4 -- m, s
function M.mergeRoom(speed) return MERGE_ROOM + MERGE_S * speed end

-- ---------- decide ----------
function M.decide(ctx)
  local net, car = ctx.net, ctx.car
  local st = car.state
  local dt = ctx.dt or 0
  local plan = car.plan or {}
  local lane = network.lane(net, car.laneId)
  local poly = lane.poly
  local out = { phase = st.phase }
  local ignore = ctx.profile and ctx.profile.ignore or {}

  local function finish(holdAtS, speedKmh)
    local v = speedKmh or network.speedAt(net, car.laneId, wrap(poly, car.s))
    if holdAtS then
      local d = math.max(0, ahead(poly, car.s, holdAtS))
      v = math.min(v, math.sqrt(2 * BRAKE * d) * 3.6)
    end
    out.holdAtS, out.targetSpeedKmh = holdAtS, v
    if out.phase == 'waitGap' then st.waitT = st.waitT + dt else st.waitT = 0 end
    st.phase = out.phase
    st.waitingFor = out.waitingFor
    return out
  end

  -- on a connector: committed
  if car.connId then
    local c = net.connectors[car.connId]
    st.grantedOver = nil
    out.phase = 'go'
    local v = c and math.min(network.speedAt(net, c.fromLane, c.fromS or network.lane(net, c.fromLane).poly.length),
      network.speedAt(net, c.toLane, c.toS)) or nil
    return finish(nil, v)
  end

  -- new plan (or a fresh car on the target lane): reset per-line state
  if st.forConn ~= plan.connId then
    if st.forConn ~= nil then
      st.stoppedT, st.arrivedAt, st.waitT, st.grantedOver = 0, nil, 0, nil
      st.cycleHoldFor, st.cycleHoldLane = nil, nil
      st.lightGo = nil
    end
    st.forConn = plan.connId
  end

  local c = plan.connId and net.connectors[plan.connId]
  local lineS = c and lineOnLane(net, lane, c)
  local distToLine = lineS and ahead(poly, car.s, lineS)
  if distToLine then
    -- overshot the line by up to AT_LINE: still "at the line", hold where the car is
    local over = (not poly.closed and distToLine < 0 and distToLine > -AT_LINE)
      or (poly.closed and distToLine > poly.length - AT_LINE)
    if over then lineS, distToLine = wrap(poly, car.s), 0
    elseif distToLine < 0 then lineS, distToLine = nil, nil end -- passed (open lane)
  end
  local brake = brakeDist(car.speed)
  -- lines are looked at early enough for a normal stop (directorCore brakes at COMFORT_DECEL)
  local approachDist = car.speed * car.speed / (2 * prof(ctx, 'decel')) + APPROACH_MARGIN
  local rule = c and (ctx.ruleOf or defaultRuleOf)(c)
  -- the amber / flashing-green decision lasts while the light shows one of them
  if rule ~= 'amber' and rule ~= 'flashGreen' then st.lightGo = nil end
  local isLine = c and LINE_RULES[rule] or false
  local canChangeHere = network.canChangeLane(net, car.laneId, wrap(poly, car.s))
    and not (isLine and distToLine and distToLine < NO_CHANGE_ZONE)

  -- lane-end merge into a lane of the same road: lane change, hard deadline at the lane end
  local merge = c and c.fromS == nil and c.fromLane == car.laneId
    and network.lane(net, c.toLane) and network.lane(net, c.toLane).roadId == lane.roadId
  if merge and distToLine and distToLine <= M.mergeRoom(car.speed) then
    local nid = stepToward(net, lane, c.toLane, car.s)
    if nid and network.canChangeLane(net, car.laneId, wrap(poly, car.s)) and laneGapOk(ctx, lane, nid) then
      out.doLaneChange = nid
      out.phase = 'drive'
      return finish(nil)
    end
    -- no gap: fall through to the connector's own yield/stop handling at the lane end
  end

  -- planned lane change (hard deadline: changeBy; hold at changeBy + 30)
  local targetLane = plan.targetLane
  -- a car that left its lane by choice stays out until its exit comes near
  local away = car.roam and not poly.closed and plan.changeBy
    and ahead(poly, car.s, plan.changeBy) > AWAY_ROOM / 2 + AWAY_S * car.speed
  if not merge and not away and targetLane and targetLane ~= car.laneId and plan.changeBy then
    local deadline = wrap(poly, plan.changeBy + NO_CHANGE_ZONE)
    local distDeadline = ahead(poly, car.s, deadline)
    local pastChangeBy = distDeadline < NO_CHANGE_ZONE
    if ignore.lane and distDeadline >= 0 then
      -- stays in the wrong lane until the last moment, then cuts across; only for the player does it look
      out.phase = 'drive'
      if distDeadline <= LATE_LANE then
        out.doLaneChange = stepToward(net, lane, targetLane, car.s)
        if out.doLaneChange and not laneGapOk(ctx, lane, out.doLaneChange, true) then out.doLaneChange = nil end
        if out.doLaneChange then out.broke = 'lane' end
      end
      return finish(nil)
    end
    if not pastChangeBy and canChangeHere then
      local nid = stepToward(net, lane, targetLane, car.s)
      if nid and laneGapOk(ctx, lane, nid) then
        out.doLaneChange = nid
        out.phase = 'drive'
        return finish(nil)
      end
    end
    out.phase = 'drive'
    if pastChangeBy then out.replan = true end
    if distDeadline < 0 then return finish(wrap(poly, car.s)) end -- past the deadline: stop here
    if pastChangeBy or distDeadline <= approachDist then
      return finish(deadline)
    end
    return finish(nil)
  end

  -- passing a slower leader
  -- far enough before our exit to move to lane nid by choice?
  local function roomFor(nid)
    local limit = distToLine or (plan.changeBy and not poly.closed and ahead(poly, car.s, plan.changeBy) + NO_CHANGE_ZONE)
    if not limit then return true end
    local room = limit - NO_CHANGE_ZONE
    if nid == targetLane or not plan.connId or route.sameExit(net, plan.connId, nid) then
      return room > SWAP_ROOM + SWAP_S * car.speed
    end
    return room > AWAY_ROOM + AWAY_S * car.speed
  end
  -- what an add-on asked for: car.moveTo = 'slow' (the next slower lane) or a lane id
  local function usable(nid)
    local nl = network.lane(net, nid)
    return nl and (not nl.extra or (plan.connId and route.sameExit(net, plan.connId, nid)))
  end
  local function tryMove()
    if not car.moveTo or not canChangeHere or (car.latD or 0) > 1.0 then return nil end
    local nid
    if car.moveTo == 'slow' then
      local left, right = network.adjacentLanes(net, car.laneId, wrap(poly, car.s))
      nid = (net.drivingSide == 'left') and left or right
      if not nid then nid = nil end
    elseif car.moveTo ~= car.laneId then
      nid = stepToward(net, lane, car.moveTo, car.s)
    end
    if nid and usable(nid) and roomFor(nid) and laneGapOk(ctx, lane, nid) then return nid end
  end
  -- a wreck (o.wreck: it will not move for minutes) in this lane, or a queue behind one: out of the lane on
  -- either side, wherever the change still fits before the line; the way is planned again from there
  local function tryAround()
    if not canChangeHere then return nil end
    local wreckD, movingD = math.huge, math.huge
    for _, o in ipairs(ctx.others or {}) do
      if o.id ~= car.id and o.laneId == car.laneId and not o.connId and o.s then
        local d = spline.aheadDist(poly, car.s, o.s)
        if poly.closed and d > poly.length / 2 then d = -1 end
        if d > 0 and o.wreck then wreckD = math.min(wreckD, d)
        elseif d > 0 and speedOf(o) > 3 then movingD = math.min(movingD, d) end
      end
    end
    if wreckD > WRECK_DIST or movingD < wreckD and car.speed > WISH_SPEED and wreckD > PASS_DIST then return nil end
    local ends = distToLine or (plan.changeBy and not poly.closed and ahead(poly, car.s, plan.changeBy) + NO_CHANGE_ZONE)
    if ends and ends < wreckD then return nil end -- our way leaves the lane before the wreck
    local left, right = network.adjacentLanes(net, car.laneId, wrap(poly, car.s))
    for _, nid in ipairs({ (net.drivingSide == 'left') and right or left or false, (net.drivingSide == 'left') and left or right or false }) do
      if nid and laneGapOk(ctx, lane, nid) then
        local free = true
        for _, o in ipairs(ctx.others or {}) do
          if o.wreck and o.laneId == nid and o.s then
            local d = spline.aheadDist(network.lane(net, nid).poly, spline.closestS(network.lane(net, nid).poly, spline.pointAt(poly, car.s)), o.s)
            if d > 0 and d < WRECK_DIST then free = false end
          end
        end
        if free then return nid end
      end
    end
  end
  local function passFrom(o)
    local limit = network.speedAt(net, car.laneId, wrap(poly, car.s)) or 0
    if limit < FAST_KMH then return PASS_DIST end
    local want = math.max(car.speed, limit / 3.6 * math.min(1, car.speedX or 1))
    return math.max(PASS_DIST, PASS_S * car.speed + PASS_CLOSING_S * math.max(0, want - speedOf(o)))
  end
  -- on a fast road nobody pulls out behind a car that is no faster than the one in front
  local function worthIt(nid, leader, best)
    if (network.speedAt(net, car.laneId, wrap(poly, car.s)) or 0) < FAST_KMH then return true end
    local np = network.lane(net, nid).poly
    local ns = spline.closestS(np, spline.pointAt(poly, car.s))
    for _, o in ipairs(ctx.others or {}) do
      if o.id ~= car.id and o.laneId == nid and not o.connId and o.s then
        local d = spline.aheadDist(np, ns, o.s)
        if np.closed and d > np.length / 2 then d = -1 end
        if d > 0 and d < best + UNDER_ROOM and speedOf(o) < speedOf(leader) + 1 then return false end
      end
    end
    return true
  end
  local function tryPass()
    if not canChangeHere or (car.latD or 0) > 1.0 then return nil end
    -- car.top (km/h): a race, the limit does not matter. It leaves its lane only for a car it would soon have to
    -- brake for, and not again right after the last time
    if car.top and car.sinceChange and car.sinceChange < RACE_CHANGE_S then return nil end
    local speedKmh = car.top or network.speedAt(net, car.laneId, wrap(poly, car.s))
    local leader, best = nil, math.huge
    for _, o in ipairs(ctx.others or {}) do
      if o.id ~= car.id and o.laneId == car.laneId and not o.connId and o.s then
        local d = spline.aheadDist(poly, car.s, o.s)
        if poly.closed and d > poly.length / 2 then d = -1 end
        if d > 0 and (car.top or d <= passFrom(o)) and d < best then leader, best = o, d end
      end
    end
    if leader and car.top and best > RACE_CLOSE + RACE_CLOSE_S * math.max(0, car.speed - speedOf(leader)) then return nil end
    if not leader or speedOf(leader) * 3.6 >= speedKmh - prof(ctx, 'passDeltaKmh') then return nil end
    local left, right = network.adjacentLanes(net, car.laneId, wrap(poly, car.s))
    local nid = (net.drivingSide == 'left') and right or left
    if nid and usable(nid) and roomFor(nid) and (car.top or worthIt(nid, leader, best)) and laneGapOk(ctx, lane, nid) then return nid end
    -- undertaking: the slow side, when it is free for a good way ahead
    nid = car.undertake and ((net.drivingSide == 'left') and left or right)
    if nid and usable(nid) and roomFor(nid) and laneGapOk(ctx, lane, nid) then
      local np = network.lane(net, nid).poly
      local ns = spline.closestS(np, spline.pointAt(poly, car.s))
      for _, o in ipairs(ctx.others or {}) do
        if o.laneId == nid and not o.connId and o.s then
          local d = spline.aheadDist(np, ns, o.s)
          if d > 0 and d < best + UNDER_ROOM and speedOf(o) < car.speed then return nil end
        end
      end
      return nid
    end
  end

  -- a change just because (car.wish, timed by the director): the neighbour lane with the most room ahead
  local function tryWish()
    if (network.speedAt(net, car.laneId, wrap(poly, car.s)) or 0) >= FAST_KMH then
      -- a fast road: back to the slow side once there is nobody to pass for a good while; no other change without a reason
      if car.wish == nil or not canChangeHere or car.speed < WISH_SPEED or (car.latD or 0) > 0.5 or (car.sinceChange or math.huge) < KEEP_S * (car.keepX or 1) then return nil end
      local left, right = network.adjacentLanes(net, car.laneId, wrap(poly, car.s))
      local nid = (net.drivingSide == 'left') and left or right
      local nl = nid and network.lane(net, nid)
      if not nl or nl.extra and not (plan.connId and route.sameExit(net, plan.connId, nid)) or not roomFor(nid) then return nil end
      local ns = spline.closestS(nl.poly, spline.pointAt(poly, car.s))
      for _, o in ipairs(ctx.others or {}) do
        if o.laneId == nid and not o.connId and o.s and o.id ~= car.id then
          local d, closing = spline.aheadDist(nl.poly, ns, o.s), car.speed - speedOf(o)
          if nl.poly.closed and d > nl.poly.length / 2 then d = -1 end
          if d > 0 and closing > 0.5 and d < passFrom(o) + KEEP_ROOM + KEEP_CLOSING_S * closing then return nil end
        end
      end
      return laneGapOk(ctx, lane, nid) and nid or nil
    end
    if not car.wish or poly.closed or not canChangeHere or car.speed < WISH_SPEED or (car.latD or 0) > 1.0 then return nil end
    local a, b = network.adjacentLanes(net, car.laneId, wrap(poly, car.s))
    local best, bestRoom
    for _, nid in ipairs({ a or false, b or false }) do
      local nl = nid and network.lane(net, nid)
      -- an extra lane ends somewhere: only when it leads to our exit
      if nl and (not nl.extra or (plan.connId and route.sameExit(net, plan.connId, nid)))
          and roomFor(nid) and laneGapOk(ctx, lane, nid) then
        local ns, room = spline.closestS(nl.poly, spline.pointAt(poly, car.s)), PASS_DIST
        for _, o in ipairs(ctx.others or {}) do
          if o.laneId == nid and not o.connId and o.s and speedOf(o) < car.speed - 2 then
            local d = o.s - ns
            if d > 0 and d < room then room = d end
          end
        end
        if room >= PASS_DIST / 2 and room > (bestRoom or 0) then best, bestRoom = nid, room end
      end
    end
    return best
  end

  -- no line ahead (continue, or connector without a line): drive
  local needsCheck = false
  if c and distToLine then
    if isLine then needsCheck = true
    else
      for _, e in ipairs((ctx.conflicts and ctx.conflicts[c.id]) or {}) do
        needsCheck = true -- priority entries too: a committed yielder holds us
      end
    end
  end
  local inApproach = needsCheck and distToLine <= approachDist
  if not inApproach then
    st.grantedOver = nil
    out.phase = 'drive'
    out.doLaneChange = tryMove()
    if not car.moveTo then out.doLaneChange = tryAround() or tryPass() or tryWish() end
    out.byChoice = out.doLaneChange ~= nil
    return finish(nil)
  end

  -- committed: already too close to stop
  if st.phase == 'go' and car.speed > STOP_SPEED and distToLine < brake then
    out.phase = 'go'
    return finish(nil)
  end

  -- lights: hold at the line for red, and for amber / flashing green when the car can stop
  -- comfortably (decided once). Waiting for the light is not waiting for a gap: waitT stays 0.
  if rule == 'amber' or rule == 'flashGreen' then
    if st.lightGo == nil then
      local go = false
      if rule == 'flashGreen' or ctx.profile and ctx.profile.gambles then -- a gambler takes yellow for green
        local li = ctx.lightInfo and ctx.lightInfo[c.id] or {}
        go = distToLine / math.max(car.speed, 1) <= (li.remainingS or 0) + (rule == 'flashGreen' and (li.amberS or AMBER_S) or 0)
      end
      st.lightGo = go or brake > distToLine
    end
  end
  if rule == 'red' and ignore.red then
    out.phase, out.broke = 'go', 'red'
    return finish(nil)
  end
  if rule == 'red' or ((rule == 'amber' or rule == 'flashGreen') and not st.lightGo) then
    out.phase = (car.speed >= STOP_SPEED) and 'approach' or 'waitGap'
    local r = finish(lineS)
    st.waitT = 0
    return r
  end

  -- stop rule: full stop at the line for stopHoldS
  if rule == 'stop' and ignore.stop then out.broke = 'stop' end
  if rule == 'stop' and not ignore.stop and st.stoppedT < prof(ctx, 'stopHoldS') then
    if car.speed < STOP_SPEED and distToLine <= AT_LINE then
      if st.arrivedAt == nil then st.arrivedAt = ctx.now end
      st.stoppedT = st.stoppedT + dt
      if st.stoppedT < prof(ctx, 'stopHoldS') - 1e-9 then
        out.phase = 'stopping'
        return finish(lineS)
      end
    else
      out.phase = 'approach'
      return finish(lineS)
    end
  end

  local blocker = blockerWithGuard(ctx, c.id, distToLine)
  -- Ruling N(b): in a waitingFor cycle exactly one member (precedence) leaves per release;
  -- the others keep holding for the car they were waiting for
  local cycleId = blocker and blocker.id or st.waitingFor
  local cyc = cycleId ~= nil and cycleFrom(ctx, cycleId)
  if cyc then
    if cycleWinnerIsMe(ctx, cyc) then
      -- skip every cycle we head; a blocker outside any cycle still holds us
      st.cycleHoldFor, st.cycleHoldLane = nil, nil
      local skip = {}
      for _ = 1, #(ctx.others or {}) + 1 do
        for _, o in ipairs(cyc) do skip[o.id] = true end
        blocker = blockerWithGuard(ctx, c.id, distToLine, skip)
        cyc = blocker and cycleFrom(ctx, blocker.id)
        if not cyc then break end
        if not cycleWinnerIsMe(ctx, cyc) then break end
      end
    else
      -- keep holding for the winner until it has left its lane and its connector
      local winner
      for _, o in ipairs(cyc) do
        if not winner or (o.waitT or 0) > (winner.waitT or 0) + 1e-6
            or (math.abs((o.waitT or 0) - (winner.waitT or 0)) <= 1e-6 and idLess(o.id, winner.id)) then
          winner = o
        end
      end
      st.cycleHoldFor, st.cycleHoldLane = winner.id, winner.laneId
      if not blocker then blocker = cyc[1] end
    end
  end
  if not blocker and st.cycleHoldFor ~= nil then
    local w
    for _, o in ipairs(ctx.others or {}) do if o.id == st.cycleHoldFor then w = o end end
    if w and (w.connId ~= nil or w.laneId == st.cycleHoldLane) then blocker = w
    else st.cycleHoldFor, st.cycleHoldLane = nil, nil end
  end
  if blocker and ignore.yield and (rule == 'yield' or rule == 'stop' or rule == 'equal') then
    blocker, out.broke = nil, 'yield'
  end
  if blocker then
    -- held by traffic: a go decision on amber / flashing green no longer stands (a car standing
    -- at the line can stop); decide again next time
    st.lightGo = nil
    out.phase = (car.speed >= STOP_SPEED) and 'approach' or 'waitGap'
    out.waitingFor = blocker.id
    return finish(lineS)
  end
  out.phase = 'go'
  return finish(nil)
end

return M
