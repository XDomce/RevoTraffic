-- The way to a place: cost of every connector to a point on the network, so a car can choose its exits. Pure.
--   g = goal.new(net, pos)              stops STOP_BACK m before pos, on any lane beside it
--   goal.cost(g, net, laneId, s)        metres to drive, math.huge = no way
--   goal.pick(g, net, dec, laneId)      the option of route.nextDecision that leads there (nil = none does)
--   goal.ahead(g, net, laneId, s)       metres to the stopping point on this road, or nil
local network = require('revoTraffic/network')
local connectors = require('revoTraffic/connectors')
local spline = require('revoTraffic/spline')
local M = {}
M.STOP_BACK = 14   -- m
M.BESIDE = 14      -- m: lanes this near to the place count
M.SAME_LANE = 300  -- m added for the lane the place is on: whoever waits behind it blocks that way

-- metres along the road in travel direction, the same for all lanes of one direction
local function travel(net, l, s)
  local L = network.baseLength(net, l.roadId)
  local from = l.dir == 'fwd' and l.s0 or L - l.s1
  return from + s / math.max(l.poly.length, 1e-6) * (l.s1 - l.s0), L
end
local function keyOf(l) return l.roadId .. l.dir end

local function gap(g, key, from, to)
  local d = to - from
  local L = g.ring[key]
  if L then return d % L end
  return d >= -1 and math.max(0, d) or nil
end

local function after(g, key, t)
  local best = math.huge
  for _, x in ipairs(g.stops[key] or {}) do
    local d = gap(g, key, t, x.t)
    if d and d + x.extra < best then best = d + x.extra end
  end
  for _, x in ipairs(g.exits[key] or {}) do
    local d = gap(g, key, t, x.t)
    if d and d + g.conn[x.id] < best then best = d + g.conn[x.id] end
  end
  return best
end

function M.new(net, pos)
  local g = { pos = pos, stops = {}, exits = {}, conn = {}, ring = {} }
  local near, nearest = {}, nil
  for rid, r in pairs(net.roads) do
    for _, lid in ipairs(network.lanes(net, rid)) do
      local l = network.lane(net, lid)
      if l and l.poly.length > 1 then
        local s, d = spline.closestS(l.poly, pos)
        local x = { l = l, s = s, d = d }
        if r.closed then g.ring[keyOf(l)] = network.baseLength(net, rid) end
        if d <= M.BESIDE then near[#near + 1] = x end
        if not nearest or d < nearest.d then nearest = x end
      end
    end
  end
  if not nearest then return g end
  if #near == 0 then near[1] = nearest end
  for _, x in ipairs(near) do
    local k = keyOf(x.l)
    g.stops[k] = g.stops[k] or {}
    local t = travel(net, x.l, math.max(math.min(3, x.s), x.s - M.STOP_BACK))
    table.insert(g.stops[k], { t = t, extra = x == nearest and #near > 1 and M.SAME_LANE or x.d })
    if x.d < x.l.width / 2 then g.onKey = k end
  end
  local list = {}
  for id, c in pairs(net.connectors) do
    local a, b = network.lane(net, c.fromLane), network.lane(net, c.toLane)
    local ok, geo = pcall(connectors.geometry, net, id)
    if a and b and ok then
      local k = keyOf(a)
      g.exits[k] = g.exits[k] or {}
      table.insert(g.exits[k], { id = id, t = (travel(net, a, c.fromS or a.poly.length)) })
      g.conn[id] = math.huge
      list[#list + 1] = { id = id, len = geo.length, key = keyOf(b), t = (travel(net, b, c.toS or 0)) }
    end
  end
  for _ = 1, #list + 1 do
    local changed = false
    for _, c in ipairs(list) do
      local v = c.len + after(g, c.key, c.t)
      if v < g.conn[c.id] - 1e-6 then g.conn[c.id], changed = v, true end
    end
    if not changed then break end
  end
  return g
end

function M.cost(g, net, laneId, s)
  local l = network.lane(net, laneId)
  return l and after(g, keyOf(l), (travel(net, l, s))) or math.huge
end

function M.ahead(g, net, laneId, s)
  local l = network.lane(net, laneId)
  local k = l and keyOf(l)
  local best
  for _, x in ipairs(k and g.stops[k] or {}) do
    local d = gap(g, k, travel(net, l, s), x.t)
    if d and (not best or d < best) then best = d end
  end
  return best
end

function M.pick(g, net, dec, laneId)
  local best, bestV = nil, math.huge
  for _, o in ipairs(dec.options) do
    for _, cid in ipairs(o.conns) do
      local v = g.conn[cid] or math.huge
      if v < bestV then
        best, bestV = { targetRoad = o.targetRoad, conns = { cid }, weight = 1, decisionS = o.decisionS }, v
      end
    end
  end
  if dec.options.continue and M.cost(g, net, laneId, dec.s + 3) < bestV then
    best = { isContinue = true, conns = {}, weight = 1, decisionS = dec.s }
  end
  return best
end

return M
