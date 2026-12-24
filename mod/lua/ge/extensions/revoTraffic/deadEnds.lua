-- Where a lane ends and nothing is connected, cars drive on to the nearest lane: they turn round onto the other side of
-- their road, or go over to another road. Pure: no BeamNG globals.
--   deadEnds.connect(net, { ground = function(x, y, z) -> z or nil, free = function(a, b) -> bool }) -> added, without a way
-- Adds connectors with auto = true, path = { points } and speedKmh to this net. Only for the net the director drives on:
-- they are never saved, and the editor does not see them.
--   ground: the height of the ground near z; free: nothing solid between two points. Without them everything counts as free.
local vec = require('revoTraffic/vec')
local spline = require('revoTraffic/spline')
local network = require('revoTraffic/network')
local connectors = require('revoTraffic/connectors')
local route = require('revoTraffic/route')
local M = {}

M.RADII = { 6.5, 5.2 }     -- m: turning circles, the comfortable one first
M.EARLY = { 0, 8, 17 }     -- m before the end where they may turn off: a turn takes about 16 m, better on the road than behind it
M.REACH = 80               -- m to the other lane at most
M.LONGEST = 120            -- m
M.STEP = 4                 -- m between the places tried on a lane
M.TRIES = 10               -- ways checked against walls and ground, per lane and radius
M.WORSE = 25               -- m a way may be longer than the best one to be tried at all
M.ROOM = 15                -- m of the new lane that must be left
M.KMH, M.TURN_KMH = 30, 15
M.STEEP = 0.35             -- height per m
M.HALF_WID = 1.1

local TAU = 2 * math.pi
local function mod(a) a = a % TAU; if TAU - a < 1e-6 then a = 0 end; return a end

-- Dubins: the ways from one place and heading to another made of three pieces: L / R circles of radius 1 and S straight
local function words(a, b, d)
  local sa, sb, ca, cb, cab = math.sin(a), math.sin(b), math.cos(a), math.cos(b), math.cos(a - b)
  local out = {}
  local function add(kind, t, p, q) out[#out + 1] = { kind = kind, mod(t), p, mod(q) } end
  local p2 = 2 + d * d - 2 * cab + 2 * d * (sa - sb)
  if p2 >= 0 then local th = math.atan2(cb - ca, d + sa - sb); add('LSL', -a + th, math.sqrt(p2), b - th) end
  p2 = 2 + d * d - 2 * cab + 2 * d * (sb - sa)
  if p2 >= 0 then local th = math.atan2(ca - cb, d - sa + sb); add('RSR', a - th, math.sqrt(p2), -b + th) end
  p2 = -2 + d * d + 2 * cab + 2 * d * (sa + sb)
  if p2 >= 0 then
    local p = math.sqrt(p2)
    local th = math.atan2(-ca - cb, d + sa + sb) - math.atan2(-2, p)
    add('LSR', -a + th, p, -b + th)
  end
  p2 = -2 + d * d + 2 * cab - 2 * d * (sa + sb)
  if p2 >= 0 then
    local p = math.sqrt(p2)
    local th = math.atan2(ca + cb, d - sa - sb) - math.atan2(2, p)
    add('RSL', a - th, p, b - th)
  end
  local c = (6 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8
  if math.abs(c) <= 1 then
    local p = mod(TAU - math.acos(c))
    local t = mod(a - math.atan2(ca - cb, d - sa + sb) + p / 2)
    add('RLR', t, p, a - b - t + p)
  end
  c = (6 - d * d + 2 * cab + 2 * d * (sb - sa)) / 8
  if math.abs(c) <= 1 then
    local p = mod(TAU - math.acos(c))
    local t = mod(-a + math.atan2(cb - ca, d + sa - sb) + p / 2)
    add('LRL', t, p, b - a - t + p)
  end
  return out
end

local TURN = { L = 1, R = -1, S = 0 }
local function advance(x, y, h, k, s, r)
  if k == 0 then return x + s * math.cos(h), y + s * math.sin(h), h end
  local h2 = h + k * s / r
  return x + (math.sin(h2) - math.sin(h)) * r * k, y - (math.cos(h2) - math.cos(h)) * r * k, h2
end

local function angle(t) return math.atan2(t.y, t.x) end

-- shortest way from p heading t to q heading u, or nil: { len, pieces = { { turn, m } ... }, turn = rad turned in all }
function M.way(p, t, q, u, r)
  local dx, dy = q.x - p.x, q.y - p.y
  local th, h0, h1 = math.atan2(dy, dx), angle(t), angle(u)
  local best
  for _, w in ipairs(words(h0 - th, h1 - th, math.sqrt(dx * dx + dy * dy) / r)) do
    local len = (w[1] + w[2] + w[3]) * r
    if not best or len < best.len then
      local x, y, h, pieces, turn = p.x, p.y, h0, {}, 0
      for i = 1, 3 do
        local k = TURN[w.kind:sub(i, i)]
        pieces[i] = { k, w[i] * r }
        x, y, h = advance(x, y, h, k, w[i] * r, r)
        turn = turn + math.abs(k) * w[i]
      end
      if math.abs(x - q.x) + math.abs(y - q.y) < 0.05 and math.cos(h - h1) > 0.999 then best = { len = len, pieces = pieces, turn = turn, r = r } end
    end
  end
  return best
end

-- its points every half metre; heights evenly from one end to the other
local function pointsOf(w, p, t, q)
  local out, done = { vec.new(p.x, p.y, p.z) }, 0
  local x, y, h = p.x, p.y, angle(t)
  for _, pc in ipairs(w.pieces) do
    local n = math.ceil(pc[2] / 0.5)
    for i = 1, n do
      local px, py = advance(x, y, h, pc[1], pc[2] * i / n, w.r)
      out[#out + 1] = vec.new(px, py, p.z + (q.z - p.z) * (done + pc[2] * i / n) / w.len)
    end
    done = done + pc[2]
    x, y, h = advance(x, y, h, pc[1], pc[2], w.r)
  end
  out[#out] = vec.new(q.x, q.y, q.z)
  return out
end

-- on the ground, not too steep, and nothing solid in the way of the car's middle and sides. Puts the points on the ground.
local function drivable(pts, world)
  local n = #pts
  if world.ground then
    local z = pts[1].z
    local last = 1
    for i = 5, n, 4 do
      local g = world.ground(pts[i].x, pts[i].y, z)
      if not g or math.abs(g - z) > M.STEEP * 2 + 0.1 then return false end
      for k = last + 1, i do pts[k].z = z + (g - z) * (k - last) / (i - last) end
      z, last = g, i
    end
    if math.abs(pts[n].z - z) > 1.2 then return false end
    for k = last + 1, n - 1 do pts[k].z = z + (pts[n].z - z) * (k - last) / (n - last) end
  end
  if world.free then
    for i = 1, n - 1, 4 do
      local a, b = pts[i], pts[math.min(n, i + 4)]
      local dx, dy = b.x - a.x, b.y - a.y
      local l = math.sqrt(dx * dx + dy * dy)
      if l > 0.1 then
        for side = -1, 1 do
          local ox, oy = -dy / l * M.HALF_WID * side, dx / l * M.HALF_WID * side
          if not world.free(vec.new(a.x + ox, a.y + oy, a.z + 0.8), vec.new(b.x + ox, b.y + oy, b.z + 0.8)) then return false end
        end
      end
    end
  end
  return true
end

-- m from p to the box around lane l
local boxes = setmetatable({}, { __mode = 'k' })
local function boxDist(l, p)
  local b = boxes[l.poly]
  if not b then
    b = { math.huge, math.huge, -math.huge, -math.huge }
    for _, q in ipairs(l.poly.pts) do
      b[1], b[2], b[3], b[4] = math.min(b[1], q.x), math.min(b[2], q.y), math.max(b[3], q.x), math.max(b[4], q.y)
    end
    boxes[l.poly] = b
  end
  return math.max(b[1] - p.x, p.x - b[3], b[2] - p.y, p.y - b[4], 0)
end

-- best way on from lane, turning off at fromS: { cost, laneId, toS, pts, turn } or nil
local function wayFrom(net, lane, fromS, early, all, world)
  local p, t = spline.pointAt(lane.poly, fromS), spline.tangentAt(lane.poly, math.min(fromS, lane.poly.length - 1e-6))
  -- the places on other lanes, nearest first
  local places = {}
  for _, l in ipairs(all) do
    local L = l.poly.length
    local own = l.roadId == lane.roadId
    if not (own and l.dir == lane.dir) and boxDist(l, p) <= M.REACH then
      for s = 0, l.poly.closed and L - M.STEP or math.max(0, L - M.ROOM), M.STEP do
        local q = spline.pointAt(l.poly, s)
        local far = math.sqrt((q.x - p.x) ^ 2 + (q.y - p.y) ^ 2)
        -- turning round is better done before the end, going on to another road at the end
        if far <= M.REACH and math.abs(q.z - p.z) <= 1 + M.STEEP / 2 * far then
          places[#places + 1] = { least = far - early * (own and 0.5 or 0.9), laneId = l.id, l = l, toS = s, q = q }
        end
      end
    end
  end
  table.sort(places, function(a, b)
    if a.least ~= b.least then return a.least < b.least end
    if a.laneId ~= b.laneId then return a.laneId < b.laneId end
    return a.toS < b.toS
  end)
  for _, r in ipairs(M.RADII) do
    local list, best = {}, math.huge
    for _, c in ipairs(places) do
      if c.least > best + M.WORSE then break end
      local w = M.way(p, t, c.q, spline.tangentAt(c.l.poly, c.toS), r)
      if w and w.len <= M.LONGEST and w.len > 2 then
        local cost = c.least + w.len - vec.dist(vec.new(p.x, p.y, 0), vec.new(c.q.x, c.q.y, 0))
        best = math.min(best, cost)
        list[#list + 1] = { cost = cost, laneId = c.laneId, toS = c.toS, w = w, q = c.q }
      end
    end
    table.sort(list, function(a, b)
      if math.abs(a.cost - b.cost) > 1e-6 then return a.cost < b.cost end
      if a.laneId ~= b.laneId then return a.laneId < b.laneId end
      return a.toS < b.toS
    end)
    local tried = {}
    for _, c in ipairs(list) do
      if #tried >= M.TRIES then break end
      local again = false
      for _, x in ipairs(tried) do if x.laneId == c.laneId and math.abs(x.toS - c.toS) <= 2 * M.STEP then again = true end end
      if not again then
        local pts = pointsOf(c.w, p, t, c.q)
        if drivable(pts, world) then return { cost = c.cost, laneId = c.laneId, toS = c.toS, pts = pts, turn = c.w.turn } end
        tried[#tried + 1] = c
      end
    end
  end
end

-- the lanes that end with no way on, by road and direction: { { lane, ... }, ... }
local function ends(net, all)
  local groups, byKey = {}, {}
  for _, l in ipairs(all) do
    if not l.poly.closed and l.poly.length > 5 and not route.nextDecision(net, l.id, l.poly.length - 0.5) then
      local key = l.roadId .. l.dir
      if not byKey[key] then byKey[key] = {}; groups[#groups + 1] = byKey[key] end
      table.insert(byKey[key], l)
    end
  end
  return groups
end

function M.connect(net, world)
  world = world or {}
  local rids, all = {}, {}
  for id in pairs(net.roads) do rids[#rids + 1] = id end
  table.sort(rids)
  for _, rid in ipairs(rids) do for _, id in ipairs(network.lanes(net, rid)) do all[#all + 1] = network.lane(net, id) end end
  local found, none = {}, 0
  for _, lanes in ipairs(ends(net, all)) do
    -- all lanes of one direction turn off at the same place, or none would know which lane to be in
    local best
    for _, early in ipairs(M.EARLY) do
      local base = lanes[1].poly
      local room = true
      for _, l in ipairs(lanes) do if l.poly.length < early + M.ROOM or l.extra then room = false end end
      if early == 0 or room then
        local at = spline.pointAt(base, base.length - early)
        local set = { cost = 0 }
        for _, l in ipairs(lanes) do
          local fromS = early > 0 and spline.closestS(l.poly, at) or nil
          local w = wayFrom(net, l, fromS or l.poly.length, early, all, world)
          if w then
            w.fromLane, w.fromS = l.id, fromS
            set[#set + 1], set.cost = w, set.cost + w.cost
          end
        end
        if (#set == #lanes or early == 0 and #set > 0) and (not best or #set > #best or #set == #best and set.cost < best.cost) then best = set end
      end
    end
    for _, w in ipairs(best or {}) do found[#found + 1] = w end
    if not best then none = none + 1 end
  end
  for _, w in ipairs(found) do
    local id = connectors.add(net, w.fromLane, w.fromS, w.laneId, w.toS, 'yield')
    local c = net.connectors[id]
    c.prob, c.auto, c.path = 100, true, w.pts
    c.speedKmh = w.turn > 1.75 and M.TURN_KMH or M.KMH
  end
  return #found, none
end

return M
