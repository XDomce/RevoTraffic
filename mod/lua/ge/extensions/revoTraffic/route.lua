-- Route choice and lane planning. Pure: no BeamNG globals.
--
-- Frames: a decision's `s` is in the arc length of the lane the caller passed, UNWRAPPED
-- (s + distance ahead), so on a closed lane it may exceed the lane length. `changeBy` is in
-- that same frame (compare it with the car's travelled s, not a wrapped s).
local vec = require('revoTraffic/vec')
local spline = require('revoTraffic/spline')
local network = require('revoTraffic/network')
local connectors = require('revoTraffic/connectors')
local M = {}

local GROUP_TOL = 1.0
local NO_CHANGE_ZONE = 30.0
local STEP = 2.0

local function roadOf(net, connId)
  local tl = network.lane(net, net.connectors[connId].toLane)
  return tl and tl.roadId
end

-- groups of a lane's outgoing connectors: { {fromS=nil|n, pos=, conns={}} ... }
local function laneGroups(net, lane)
  local groups = {}
  for _, id in ipairs(connectors.outgoing(net, lane.id)) do
    local c = net.connectors[id]
    local g = groups[#groups]
    local same = g and ((g.fromS == nil and c.fromS == nil) or
      (g.fromS ~= nil and c.fromS ~= nil and math.abs(c.fromS - g.fromS) <= GROUP_TOL))
    if same then g.conns[#g.conns + 1] = id
    else groups[#groups + 1] = { fromS = c.fromS, pos = c.fromS or lane.poly.length, conns = { id } } end
  end
  return groups
end

local function sameDirLanes(net, lane)
  local out = {}
  for _, id in ipairs(network.lanes(net, lane.roadId)) do
    local l = network.lane(net, id)
    if l.dir == lane.dir then out[#out + 1] = l end
  end
  return out
end

-- does lane l exist at 3D point p (matters for extra lanes)?
local function covers(l, p)
  if not l.extra then return true end
  local s = spline.closestS(l.poly, p)
  local len = l.poly.length
  if s > 1e-6 and s < len - 1e-6 then return true end
  local q, t
  if s <= 1e-6 then q, t = l.poly.pts[1], spline.tangentAt(l.poly, 0)
  else q, t = l.poly.pts[#l.poly.pts], spline.tangentAt(l.poly, len) end
  return math.abs(vec.dot(vec.sub(p, q), t)) <= GROUP_TOL
end

-- joins within one road (an added lane's start and end) concern only the cars in that lane
local function internal(net, lane, g)
  for _, cid in ipairs(g.conns) do
    local t = network.lane(net, net.connectors[cid].toLane)
    if not t or t.roadId ~= lane.roadId or t.dir ~= lane.dir or lane.poly.closed then return false end
    if g.fromS == nil and not lane.extra then return false end -- the road's own end
  end
  return true
end

function M.nextDecision(net, laneId, s)
  local lane = network.lane(net, laneId)
  if not lane then return nil end
  local poly = lane.poly
  local lanes = sameDirLanes(net, lane)
  -- every exit group of every lane, as (lane, group, ahead distance along the car's lane)
  local all = {}
  for _, l in ipairs(lanes) do
    for _, g in ipairs(laneGroups(net, l)) do
      local pos = (l.id == laneId) and g.pos or spline.closestS(poly, spline.pointAt(l.poly, g.pos))
      local ahead = spline.aheadDist(poly, s, pos)
      if ahead >= -GROUP_TOL and (l.id == laneId or not internal(net, l, g)) then
        all[#all + 1] = { lane = l, g = g, ahead = math.max(0, ahead) }
      end
    end
  end
  if #all == 0 then return nil end
  table.sort(all, function(a, b) return a.ahead < b.ahead end)
  local first = all[1].ahead
  local members = {}
  for _, e in ipairs(all) do
    if e.ahead - first <= GROUP_TOL and not members[e.lane.id] then members[e.lane.id] = e end
  end
  local own = members[laneId]
  local join = own and internal(net, lane, own.g) -- into / out of an added lane: only this lane decides
  if join then members = { [laneId] = own } end
  local p = spline.pointAt(poly, s + first)
  local covered, isEnd = {}, true
  for _, l in ipairs(lanes) do
    if l.id == laneId or not join and (members[l.id] or covers(l, p)) then covered[#covered + 1] = l end
  end
  for _, e in pairs(members) do if e.g.fromS ~= nil then isEnd = false end end

  local byRoad, order, contSum = {}, {}, 0
  for _, l in ipairs(covered) do
    local e = members[l.id]
    if e then
      for _, cid in ipairs(e.g.conns) do
        local rid = roadOf(net, cid)
        if not byRoad[rid] then byRoad[rid] = { targetRoad = rid, conns = {}, weight = 0 }; order[#order + 1] = rid end
        local o = byRoad[rid]
        o.conns[#o.conns + 1] = cid
        o.weight = o.weight + net.connectors[cid].prob
      end
      if not isEnd then contSum = contSum + connectors.continueProb(net, l.id, e.g.fromS) end
    elseif not isEnd then
      contSum = contSum + 100
    end
  end
  table.sort(order)
  local n = #covered
  local options = {}
  for _, rid in ipairs(order) do
    local o = byRoad[rid]
    o.weight = o.weight / n
    o.decisionS = s + first
    options[#options + 1] = o
  end
  if not isEnd then options.continue = contSum / n end
  return { s = s + first, options = options }
end

-- Weighted pick. Returns an option from decision.options, or, for "keep going", a pseudo-option
-- { isContinue = true, conns = {}, weight = w, decisionS = decision.s }.
function M.choose(decision, rng)
  local opts = {}
  for _, o in ipairs(decision.options) do opts[#opts + 1] = o end
  local cont = decision.options.continue
  if cont then opts[#opts + 1] = { isContinue = true, conns = {}, weight = cont, decisionS = decision.s } end
  if #opts == 0 then return nil end
  local total = 0
  for _, o in ipairs(opts) do total = total + o.weight end
  if total <= 1e-9 then return opts[math.min(#opts, math.floor(rng() * #opts) + 1)] end
  local r = rng() * total
  for _, o in ipairs(opts) do
    r = r - o.weight
    if r < 0 then return o end
  end
  return opts[#opts]
end

-- the way that bends least over the next LOOK m, not only at this junction. A bend counts by how tight it is,
-- one near more than one far; a road that ends counts like a few sharp turns.
local ASIDE, OTHER_LANE = 0.3, 0.5 -- what a change to the lane beside costs: across a junction, before it
local LOOK, DEEP, TIGHT, SAMPLE = 1200, 3, 60, 20 -- m, junctions, m radius, m
local function bend(a, b, len)
  local turn = math.acos(math.max(-1, math.min(1, a.x * b.x + a.y * b.y)))
  return turn * math.min(1, TIGHT * turn / math.max(len, 0.1))
end
local wayOn
local seen -- decisions looked up during one search: { [laneId] = { [s] = decision or false } }
local function decisionAt(net, laneId, s)
  local l = seen[laneId]
  if not l then l = {}; seen[laneId] = l end
  if l[s] == nil then l[s] = M.nextDecision(net, laneId, s) or false end
  return l[s] or nil
end

local function wayThrough(net, cid, left, deep)
  local c = net.connectors[cid]
  local from, to = network.lane(net, c.fromLane), network.lane(net, c.toLane)
  if not (from and to) then return math.huge end
  local fs, ts = c.fromS or from.poly.length, c.toS or 0
  local p, q, t = spline.pointAt(from.poly, fs), spline.pointAt(to.poly, ts), spline.tangentAt(from.poly, fs)
  local len = vec.dist(p, q)
  -- a way across into the lane beside is a lane change too: how far q lies to the side, unless the road turns there
  local along = vec.dot(t, spline.tangentAt(to.poly, ts))
  local aside = along > 0.9 and math.abs(t.x * (q.y - p.y) - t.y * (q.x - p.x)) or 0
  return (aside > 2 and ASIDE or 0) + bend(spline.tangentAt(from.poly, fs), spline.tangentAt(to.poly, ts), len) * left / LOOK
    + wayOn(net, c.toLane, ts, left - len, deep - 1)
end

function wayOn(net, laneId, s, left, deep)
  if left <= 0 or deep <= 0 then return 0 end
  local poly = network.lane(net, laneId).poly
  if poly.closed then s = s % poly.length end
  local dec = decisionAt(net, laneId, s)
  local to = math.min(s + left, dec and dec.s or poly.closed and math.huge or poly.length)
  local cost, t0 = 0, spline.tangentAt(poly, s)
  for x = s + SAMPLE, to, SAMPLE do
    local t1 = spline.tangentAt(poly, poly.closed and x % poly.length or x)
    cost = cost + bend(t0, t1, SAMPLE) * (left - (x - s)) / LOOK
    t0 = t1
  end
  left = left - (to - s)
  if left <= 0 then return cost end
  local best
  for _, o in ipairs(dec and dec.options or {}) do
    for _, cid in ipairs(o.conns) do best = math.min(best or math.huge, wayThrough(net, cid, left, deep)) end
  end
  if dec and dec.options.continue then best = math.min(best or math.huge, wayOn(net, laneId, dec.s + GROUP_TOL + 0.5, left, deep - 1)) end
  return cost + (best or 4 * left / LOOK)
end

-- cache (optional table): kept by the caller over several searches in the same network
function M.straightest(net, decision, laneId, cache)
  seen = cache or {}
  local best, bestV
  for _, o in ipairs(decision.options) do
    local costs, low = {}, math.huge
    for i, cid in ipairs(o.conns) do
      costs[i] = wayThrough(net, cid, LOOK, DEEP) + (net.connectors[cid].fromLane ~= laneId and OTHER_LANE or 0)
      low = math.min(low, costs[i])
    end
    if low < (bestV or math.huge) then
      local conns = {}
      for i, cid in ipairs(o.conns) do if costs[i] <= low + 0.05 then conns[#conns + 1] = cid end end
      best, bestV = { targetRoad = o.targetRoad, conns = conns, weight = o.weight, decisionS = o.decisionS }, low
    end
  end
  if decision.options.continue then
    local v = laneId and wayOn(net, laneId, decision.s + GROUP_TOL + 0.5, LOOK, DEEP) or 0
    if v <= (bestV or math.huge) then best = { isContinue = true, conns = {}, weight = decision.options.continue, decisionS = decision.s } end
  end
  return best
end

local function pickWeighted(ids, net, rng)
  if #ids == 1 then return ids[1] end
  local total = 0
  for _, id in ipairs(ids) do total = total + net.connectors[id].prob end
  if total <= 1e-9 then return ids[math.min(#ids, math.floor(rng() * #ids) + 1)] end
  local r = rng() * total
  for _, id in ipairs(ids) do
    r = r - net.connectors[id].prob
    if r < 0 then return id end
  end
  return ids[#ids]
end

function M.planLane(net, laneId, s, option, rng)
  local lane = network.lane(net, laneId)
  local decisionS = option.decisionS or s
  local changeBy = decisionS - NO_CHANGE_ZONE
  if option.isContinue or #option.conns == 0 then
    return { targetLane = laneId, connId = nil, changeBy = changeBy }
  end
  local byLane, laneOrder = {}, {}
  for _, cid in ipairs(option.conns) do
    local fl = net.connectors[cid].fromLane
    if not byLane[fl] then byLane[fl] = {}; laneOrder[#laneOrder + 1] = fl end
    table.insert(byLane[fl], cid)
  end
  local target
  if byLane[laneId] then target = laneId
  else
    local best, cands = math.huge, {}
    for _, lid in ipairs(laneOrder) do
      local l = network.lane(net, lid)
      local d = math.abs(l.index - lane.index)
      if d < best then best, cands = d, { lid } elseif d == best then cands[#cands + 1] = lid end
    end
    target = cands[1]
    if #cands > 1 then target = cands[math.min(#cands, math.floor(rng() * #cands) + 1)] end
  end
  return { targetLane = target, connId = pickWeighted(byLane[target], net, rng), changeBy = changeBy }
end

-- a connector from lane nid that leaves at the same place to the same road as connId, or nil
function M.sameExit(net, connId, nid)
  local c = net.connectors[connId]
  local from, to = c and network.lane(net, c.fromLane), network.lane(net, nid)
  if not from or not to then return nil end
  local rid = roadOf(net, connId)
  local at = spline.closestS(to.poly, spline.pointAt(from.poly, c.fromS or from.poly.length))
  for _, id in ipairs(connectors.outgoing(net, nid)) do
    local o = net.connectors[id]
    if roadOf(net, id) == rid and math.abs((o.fromS or to.poly.length) - at) <= 5 * GROUP_TOL then return id end
  end
end

-- Radius (m) of a lane's bend at s, for lanes of 70 km/h and more (nil below: junctions are close there). A road drawn by
-- hand wavers a little, and nobody brakes for that: measured on the lane averaged over SMOOTH m to each side, unless
-- that is more than OFF m beside it - then it is a real bend
local SMOOTH, OFF, ARM, FAST = 8, 0.35, 3, 70 -- samples of 2 m, m, samples, km/h
local bends = setmetatable({}, { __mode = 'k' })
local function bendsOf(poly)
  local n = math.floor(poly.length / STEP)
  if n < 2 * (SMOOTH + ARM) + 2 then return {} end
  local closed = poly.closed
  local P, Q, out = {}, {}, { n = n }
  local function at(i) return closed and i % n or math.max(0, math.min(n, i)) end
  for i = 0, n do P[i] = spline.pointAt(poly, i * STEP) end
  for i = 0, n do
    local w = closed and SMOOTH or math.min(SMOOTH, i, n - i)
    local x, y = 0, 0
    for k = i - w, i + w do local p = P[at(k)]; x, y = x + p.x, y + p.y end
    Q[i] = { x = x / (2 * w + 1), y = y / (2 * w + 1) }
  end
  local function radius(T, i, arm)
    local a, b, c = T[at(i - arm)], T[at(i)], T[at(i + arm)]
    local h = math.atan2(c.y - b.y, c.x - b.x) - math.atan2(b.y - a.y, b.x - a.x)
    h = math.abs((h + math.pi) % (2 * math.pi) - math.pi)
    return arm * STEP / math.max(h, 1e-5)
  end
  local edge = SMOOTH + ARM
  for i = 0, n do
    -- close to an open end there is too little to average: as at the first place where there is enough, unless it bends sharply
    local j = closed and i or math.max(edge, math.min(n - edge, i))
    local r = radius(Q, j, ARM)
    if j ~= i then
      local k = math.max(2 * ARM, math.min(n - 2 * ARM, i))
      local own = radius(P, k, 2 * ARM)
      if own < 150 then r = math.min(r, own) end
    end
    if math.sqrt((Q[i].x - P[i].x) ^ 2 + (Q[i].y - P[i].y) ^ 2) > OFF then r = math.min(r, radius(P, math.max(1, math.min(n - 1, i)), 1)) end
    out[i] = r
  end
  return out
end
function M.radiusAt(net, laneId, s)
  local l = network.lane(net, laneId)
  if not l or (network.speedAt(net, laneId, s) or 0) < FAST then return nil end
  local b = bends[l.poly]
  if not b then b = bendsOf(l.poly); bends[l.poly] = b end
  if not b.n then return nil end
  local i = math.floor(s / STEP + 0.5)
  return b[l.poly.closed and i % b.n or math.max(0, math.min(b.n, i))]
end

function M.pathAlong(net, laneId, s, connId, horizonM)
  local out = {}
  local used = 0
  local function emit(poly, from, to, speedFn, id)
    -- points from `from` to `to` (arc length on poly, to >= from), then the end point
    local len = to - from
    local d = (#out > 0) and STEP or 0 -- first point duplicates the previous segment's end
    while d < len - 1e-6 and used + d < horizonM do
      out[#out + 1] = { pos = spline.pointAt(poly, from + d), speedKmh = speedFn(from + d), r = id and M.radiusAt(net, id, from + d) }
      d = d + STEP
    end
    if used + len <= horizonM + 1e-6 then
      if #out == 0 or len > 1e-6 or d == 0 then
        out[#out + 1] = { pos = spline.pointAt(poly, to), speedKmh = speedFn(to), r = id and M.radiusAt(net, id, to) }
      end
    end
    used = used + math.min(len, math.max(0, horizonM - used))
    return used < horizonM - 1e-6
  end

  local lane = network.lane(net, laneId)
  if not lane then return out end
  local poly = lane.poly
  local c = connId and net.connectors[connId]
  local laneSpeed = function(x) return network.speedAt(net, laneId, x) end
  if not c then
    local avail = poly.closed and horizonM or math.max(0, poly.length - s)
    local to = s + math.min(avail, horizonM)
    local d = 0
    while d < to - s + 1e-6 do
      out[#out + 1] = { pos = spline.pointAt(poly, s + d), speedKmh = laneSpeed(s + d), r = M.radiusAt(net, laneId, s + d) }
      d = d + STEP
    end
    return out
  end
  local fromS = c.fromS or poly.length
  local ahead = spline.aheadDist(poly, s, fromS)
  if ahead < 0 then ahead = 0 end
  -- lane part (s -> fromS), expressed as unwrapped s so pointAt wraps on closed lanes
  if not emit(poly, s, s + ahead, laneSpeed, laneId) then return out end
  local g = connectors.geometry(net, connId)
  local toLane = network.lane(net, c.toLane)
  local connSpeed = function(x)
    return math.min(network.speedAt(net, laneId, fromS), network.speedAt(net, c.toLane, c.toS), c.speedKmh or math.huge)
  end
  if not emit(g, 0, g.length, connSpeed) then return out end
  local tpoly = toLane.poly
  local avail = tpoly.closed and horizonM or math.max(0, tpoly.length - c.toS)
  local tspeed = function(x) return network.speedAt(net, c.toLane, tpoly.closed and x % tpoly.length or x) end
  emit(tpoly, c.toS, c.toS + math.min(avail, math.max(0, horizonM - used)), tspeed, c.toLane)
  return out
end

return M
