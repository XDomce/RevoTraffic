-- Effective rules: light states + night rules -> the rule each light-linked connector has now,
-- and per-Flow demand from the vehicles near the lines. Pure: no BeamNG globals.
--
-- effectiveRules.compute(net, states, modes, remaining?) -> map, info
--   states[sectionId] = state from signalCore.sectionState ('green', 'red', 'redAmber',
--     'amber', 'flashGreen', 'flashAmber', 'off'); modes[groupId] = signalCore.effectiveMode;
--   remaining[sectionId] = remainingS from signalCore.sectionState (optional).
--   map[connId] = 'rightOfWay' | 'yield' | 'stop' | 'red' | 'amber' | 'flashGreen'
--     (only connectors linked to a section of a head in a group appear)
--   info[connId] = { remainingS, amberS } for rules.decide's ctx.lightInfo
-- effectiveRules.demand(net, vehicles, locate?) -> demand[flowId] = { waiting = bool, gapT = s|nil, at = { [sectionId] = true } }
--   (at = the lights cars wait at)
--   vehicles[i] = { laneId?, s?, speed? | vel?, connId?, planConnId?, pos? }; a vehicle without
--   laneId (and not on a connector) is placed with locate(net, pos, vel) -> { laneId, s } | nil.
-- effectiveRules.turnOf(net, connId) -> 'left' | 'right' | 'straight'
local vec = require('revoTraffic/vec')
local spline = require('revoTraffic/spline')
local network = require('revoTraffic/network')
local connectors = require('revoTraffic/connectors')
local lights = require('revoTraffic/lights')
local M = {}

local TURN_MIN = math.rad(30) -- heading change above this is a turn
local DEMAND_RANGE = 60       -- m before the line
local WAIT_SPEED = 0.5        -- m/s
local DEFAULT_AMBER_S = 3

-- ---------- turn direction ----------
-- total signed heading change along the connector geometry (positive = counter-clockwise =
-- left); summed per segment so a U-turn keeps its sign. Cached per geometry key.
local turnCache = setmetatable({}, { __mode = 'k' })

local function signedTurn(g)
  local total, prev = 0, nil
  for i = 1, #g.pts - 1 do
    local d = vec.sub(g.pts[i + 1], g.pts[i])
    if d.x * d.x + d.y * d.y > 1e-12 then
      if prev then
        total = total + math.atan2(prev.x * d.y - prev.y * d.x, prev.x * d.x + prev.y * d.y)
      end
      prev = d
    end
  end
  return total
end

function M.turnOf(net, connId)
  local c = turnCache[net]
  if not c then c = {}; turnCache[net] = c end
  local key = connectors.geometryKey(net, connId)
  local e = c[connId]
  if not e or e.key ~= key then
    local a = signedTurn(connectors.geometry(net, connId))
    local t = 'straight'
    if a > TURN_MIN then t = 'left' elseif a < -TURN_MIN then t = 'right' end
    e = { key = key, turn = t }
    c[connId] = e
  end
  return e.turn
end

-- ---------- compute ----------
local function inMainFlow(group, sectionId)
  local main = {}
  for _, fid in ipairs(group.mainFlows or {}) do main[fid] = true end
  for _, f in ipairs(group.flows or {}) do
    if main[f.id] then
      for _, s in ipairs(f.sections) do if s == sectionId then return true end end
    end
  end
  return false
end

local function nightRule(group, connId, sectionId)
  local o = group.nightOverrides and group.nightOverrides[connId]
  if o then return o end
  if #(group.mainFlows or {}) == 0 then return 'yield' end -- no main road: everybody gives way
  if inMainFlow(group, sectionId) then return 'rightOfWay' end
  return group.sideRule or 'yield'
end

-- red: a plate pointing the connector's turn, or right-on-red for the near-side turn, makes it a stop
local function redRule(net, group, connId, info)
  local turn = M.turnOf(net, connId)
  if turn ~= 'straight' then
    if info.plate == 'both' or info.plate == turn then return 'stop' end
    local nearSide = (net.drivingSide == 'left') and 'left' or 'right'
    if group.timing and group.timing.rightOnRed and turn == nearSide then return 'stop' end
  end
  return 'red'
end

function M.compute(net, states, modes, remaining)
  local map, info = {}, {}
  local L = net.lights
  if not L then return map, info end
  for connId, sectionId in pairs(L.links or {}) do
    local si = net.connectors[connId] and lights.sectionInfo(net, sectionId)
    local head = si and L.heads[si.headId]
    local group = head and head.groupId and L.groups[head.groupId]
    if group then
      local mode = modes and modes[group.id]
      local state = states and states[sectionId]
      local rule
      if mode == 'flash' or mode == 'off' or state == nil or state == 'off' or state == 'flashAmber' then
        rule = nightRule(group, connId, sectionId)
      elseif state == 'red' or state == 'redAmber' then
        rule = redRule(net, group, connId, si)
      elseif state == 'green' then
        rule = si.sideBox and 'yield' or 'rightOfWay'
      elseif state == 'flashGreen' or state == 'amber' then
        rule = state
      else
        rule = nightRule(group, connId, sectionId)
      end
      map[connId] = rule
      info[connId] = { remainingS = (remaining and remaining[sectionId]) or 0,
        amberS = (group.timing and group.timing.amberS) or DEFAULT_AMBER_S }
    end
  end
  return map, info
end

-- ---------- demand ----------
local function speedOf(v)
  if v.speed then return v.speed end
  return v.vel and vec.len(v.vel) or 0
end

-- flowsOfConn[connId] = { flowId, ... } for linked connectors of grouped heads
local function flowsByConn(net)
  local L = net.lights
  local out = {}
  if not L then return out end
  local flowsOfSection = {}
  for _, g in pairs(L.groups or {}) do
    for _, f in ipairs(g.flows or {}) do
      for _, s in ipairs(f.sections) do
        flowsOfSection[s] = flowsOfSection[s] or {}
        table.insert(flowsOfSection[s], f.id)
      end
    end
  end
  for connId, sid in pairs(L.links or {}) do
    if net.connectors[connId] and flowsOfSection[sid] then out[connId] = flowsOfSection[sid] end
  end
  return out
end

-- distance along `poly` from s to the line at lineS, or nil when behind it
local function toLine(poly, s, lineS)
  if poly.closed and poly.length > 0 then lineS = lineS % poly.length end
  local d = spline.aheadDist(poly, s, lineS)
  if d < 0 then return nil end
  return d
end

function M.demand(net, vehicles, locate)
  local out = {}
  local byConn = flowsByConn(net)
  if next(byConn) == nil then return out end
  -- place every vehicle on a lane (vehicles on connectors are already past a line)
  local placed = {}
  for _, v in ipairs(vehicles or {}) do
    if not v.connId then
      local laneId, s = v.laneId, v.s
      if not laneId and locate and v.pos then
        local loc = locate(net, v.pos, v.vel)
        if loc and loc.laneId then laneId, s = loc.laneId, loc.s end
      end
      if laneId and s and network.lane(net, laneId) then
        placed[#placed + 1] = { laneId = laneId, s = s, speed = speedOf(v), plan = v.planConnId }
      end
    end
  end
  local function add(cid, d, sp)
    for _, fid in ipairs(byConn[cid]) do
      local e = out[fid] or { waiting = false, at = {} }
      out[fid] = e
      if sp < WAIT_SPEED then e.waiting = true; e.at[net.lights.links[cid]] = true
      else
        local t = d / math.max(sp, 1)
        if not e.gapT or t < e.gapT then e.gapT = t end
      end
    end
  end
  local ids = {}
  for cid in pairs(byConn) do ids[#ids + 1] = cid end
  table.sort(ids)
  -- connectors by the lane they lead to (one pass, not one per linked connector)
  local into = {}
  for _, u in pairs(net.connectors) do
    into[u.toLane] = into[u.toLane] or {}
    table.insert(into[u.toLane], u)
  end
  for _, cid in ipairs(ids) do
    local c = net.connectors[cid]
    local fl = network.lane(net, c.fromLane)
    if fl then
      local lineS = c.fromS or fl.poly.length
      -- lanes leading to the from-lane: { conn, extra distance from their line to ours }
      local feeders = {}
      for _, u in ipairs(into[c.fromLane] or {}) do
        local ul = network.lane(net, u.fromLane)
        if ul and u.fromLane ~= c.fromLane then
          local rest = toLine(fl.poly, u.toS or 0, lineS)
          if rest then
            local us = u.fromS or ul.poly.length
            local chord = vec.dist(spline.pointAt(ul.poly, us), spline.pointAt(fl.poly, u.toS or 0))
            feeders[#feeders + 1] = { u = u, lane = ul, lineS = us, extra = chord + rest }
          end
        end
      end
      for _, p in ipairs(placed) do
        if p.laneId == c.fromLane and (p.plan == nil or p.plan == cid) then
          local d = toLine(fl.poly, p.s, lineS)
          if d and d <= DEMAND_RANGE then add(cid, d, p.speed) end
        else
          for _, f in ipairs(feeders) do
            if p.laneId == f.u.fromLane and (p.plan == nil or p.plan == f.u.id) then
              local d = toLine(f.lane.poly, p.s, f.lineS)
              if d and d + f.extra <= DEMAND_RANGE then add(cid, d + f.extra, p.speed) end
            end
          end
        end
      end
    end
  end
  return out
end

return M
