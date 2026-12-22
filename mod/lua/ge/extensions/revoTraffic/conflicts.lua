-- Conflict detection and priority between lane connectors (and the lanes they cross/join).
-- Pure: no BeamNG globals.
--
-- index[connId] = list of entries, sorted by myS:
--   { kind = "crossing"|"sameTarget"|"join"|"laneCross",
--     otherKind = "conn"|"lane", otherId, myS, otherS, point, mustYield = bool,
--     laneYields = true   -- only on lane entries of an equal junction: the lane's cars give way
--     allWayStop = true   -- only on stop-vs-stop conn pairs without a priority override }
-- myS is arc length along this connector's geometry; otherS along the other connector's
-- geometry (conn) or along the lane in travel direction (lane).
-- conn/conn pairs appear in BOTH connectors' lists with mirrored mustYield.
-- join / laneCross are one-sided (lanes have no list of their own).
-- join is only reported when the target point is more than JOIN_MIN_S from a non-closed
-- lane's start (a connector entering a lane at its start continues it, nothing to yield to).
local vec = require('revoTraffic/vec')
local spline = require('revoTraffic/spline')
local network = require('revoTraffic/network')
local connectors = require('revoTraffic/connectors')
local M = {}

local SAME_TARGET_DIST = 5.0
local JOIN_MIN_S = 1.0
local ONCOMING_DOT = -0.5 -- start headings with dot below this are oncoming (Ruling L)
local HEADING_TIE = 0.1 -- rad (~6 deg): turn angles closer than this count as equal

local function idNum(id) return tonumber(id:match('(%d+)$')) or 0 end

local function sortedIds(net)
  local ids = {}
  for id in pairs(net.connectors) do ids[#ids + 1] = id end
  table.sort(ids, function(a, b) return idNum(a) < idNum(b) end)
  return ids
end

-- priorityOverrides key: the two ids ordered by numeric suffix, joined by "|".
function M.priorityKey(a, b)
  if idNum(a) > idNum(b) or (idNum(a) == idNum(b) and a > b) then a, b = b, a end
  return a .. '|' .. b
end

function M.setPriority(net, connA, connB, winnerId)
  if not net.connectors[connA] or not net.connectors[connB] then error('no such connector') end
  if winnerId ~= connA and winnerId ~= connB then error('winner must be one of the pair') end
  net.priorityOverrides[M.priorityKey(connA, connB)] = winnerId
end

-- XY bounding box of a polyline: { x0, y0, x1, y1 }
local function bbox(poly)
  local x0, y0, x1, y1 = math.huge, math.huge, -math.huge, -math.huge
  for _, p in ipairs(poly.pts) do
    x0 = math.min(x0, p.x); x1 = math.max(x1, p.x); y0 = math.min(y0, p.y); y1 = math.max(y1, p.y)
  end
  return { x0, y0, x1, y1 }
end

local function boxesOverlap(a, b)
  return not (a[3] < b[1] or b[3] < a[1] or a[4] < b[2] or b[4] < a[2])
end

-- Segment intersections of two polylines in XY (the caller has checked their boxes overlap).
-- Returns list of { sA, sB, point }.
local function intersect(pa, pb)
  local out = {}
  for i = 1, #pa.pts - 1 do
    local a, b = pa.pts[i], pa.pts[i + 1]
    local rx, ry = b.x - a.x, b.y - a.y
    for j = 1, #pb.pts - 1 do
      local c, d = pb.pts[j], pb.pts[j + 1]
      local sx, sy = d.x - c.x, d.y - c.y
      local den = rx * sy - ry * sx
      if math.abs(den) > 1e-12 then
        local qx, qy = c.x - a.x, c.y - a.y
        local t = (qx * sy - qy * sx) / den
        local u = (qx * ry - qy * rx) / den
        local sA = pa.s[i] + t * (pa.s[i + 1] - pa.s[i])
        local last = out[#out]
        -- rounding must not lose a crossing right at a shared vertex, nor count it twice
        if t > -1e-7 and t < 1 + 1e-7 and u > -1e-7 and u < 1 + 1e-7 and not (last and math.abs(last.sA - sA) < 1e-3) then
          out[#out + 1] = {
            sA = sA,
            sB = pb.s[j] + u * (pb.s[j + 1] - pb.s[j]),
            point = vec.new(a.x + t * rx, a.y + t * ry, a.z + t * (b.z - a.z)),
          }
        end
      end
    end
  end
  return out
end

local function startDir(g) return vec.norm(vec.sub(g.pts[2], g.pts[1])) end

-- signed heading change along the connector (positive = turning left / counter-clockwise)
local function signedHeadingChange(g)
  local n = #g.pts
  local t0 = vec.norm(vec.sub(g.pts[2], g.pts[1]))
  local t1 = vec.norm(vec.sub(g.pts[n], g.pts[n - 1]))
  return math.atan2(t0.x * t1.y - t0.y * t1.x, t0.x * t1.x + t0.y * t1.y)
end

-- absolute heading change along the connector
local function headingChange(g) return math.abs(signedHeadingChange(g)) end

-- true if A yields to B by the approach-side rule (Ruling H): right-hand traffic yields to
-- a vehicle on its right; left-hand to a vehicle on its left. Exactly on-axis: A yields.
local function sideYields(net, ga, gb)
  local d = startDir(ga)
  local r = vec.sub(gb.pts[1], ga.pts[1])
  local crossZ = d.x * r.y - d.y * r.x
  if net.drivingSide == 'left' then return crossZ >= 0 end
  return crossZ <= 0
end

-- ruleOf(c) -> the connector's rule now (effective light rule, default c.rule). Only
-- rightOfWay (green) has priority; red, amber, flashGreen, stop and yield do not; 'equal'
-- (equal junction) goes before those and uses the right-hand rule among its own kind.
local function defaultRuleOf(c) return c.rule end

-- returns yieldA, yieldB, allWayStop
local function decide(net, kind, ca, cb, ga, gb, ruleOf)
  local rua, rub = ruleOf(ca), ruleOf(cb)
  local ra, rb = rua == 'rightOfWay', rub == 'rightOfWay'
  if ra and rb then
    if kind == 'sameTarget' then return false, false end
    local ha, hb = headingChange(ga), headingChange(gb)
    if ha > hb + HEADING_TIE then return true, false end
    if hb > ha + HEADING_TIE then return false, true end
    local ay = sideYields(net, ga, gb)
    return ay, not ay
  end
  if ra then return false, true end
  if rb then return true, false end
  local winner = net.priorityOverrides[M.priorityKey(ca.id, cb.id)]
  if winner == ca.id then return false, true end
  if winner == cb.id then return true, false end
  -- yield priority (both set, different): the lower number goes first
  local pa, pb = ca.yieldPriority or 0, cb.yieldPriority or 0
  if pa > 0 and pb > 0 and pa ~= pb then
    if pa < pb then return false, true end
    return true, false
  end
  -- equal junction (lygiaverte sankryza): an equal-junction connector goes before
  -- yield / stop / light-controlled ones; between two of them the side and turn rules below decide
  local ea, eb = rua == 'equal', rub == 'equal'
  if ea and not eb then return false, true end
  if eb and not ea then return true, false end
  if rua == 'stop' and rub == 'stop' then return true, true, true end
  -- Ruling L (+N c): oncoming crossing or sameTarget approaches (start headings roughly opposite): the turning
  -- one (larger heading change) gives way, e.g. a left turn yields to oncoming straight.
  if (kind == 'crossing' or kind == 'sameTarget') and vec.dot(startDir(ga), startDir(gb)) < ONCOMING_DOT then
    local ha, hb = headingChange(ga), headingChange(gb)
    if ha > hb + HEADING_TIE then return true, false end
    if hb > ha + HEADING_TIE then return false, true end
    -- equal turns: the one turning across oncoming traffic (left in right-hand traffic,
    -- right in left-hand traffic) yields
    local sa, sb = signedHeadingChange(ga), signedHeadingChange(gb)
    local across = (net.drivingSide == 'left') and -1 or 1
    local aAcross, bAcross = sa * across > HEADING_TIE, sb * across > HEADING_TIE
    if aAcross and not bAcross then return true, false end
    if bAcross and not aAcross then return false, true end
  end
  local ay = sideYields(net, ga, gb)
  return ay, not ay
end

-- connector against a lane that runs through: the lane is the main road, except for an equal junction,
-- where the one coming from the right goes first. Sets e.mustYield / e.laneYields (nil or true).
local LANE_LOOK = 12 -- m before the conflict point: where the lane's cars come from
local function decideLane(net, e, c, g, ruleOf)
  local rule = ruleOf(c)
  e.laneYields = nil
  if rule == 'equal' then
    local poly = network.lane(net, e.otherId).poly
    local s = poly.closed and e.otherS % poly.length or e.otherS
    local dot = vec.dot(startDir(g), vec.norm(spline.tangentAt(poly, s)))
    local from = vec.sub(e.point, vec.scale(vec.norm(spline.tangentAt(poly, s)), LANE_LOOK))
    -- oncoming (we turn across it) and alongside (we move over): we give way
    if dot > ONCOMING_DOT and dot < 0.8 and not sideYields(net, g, { pts = { from } }) then
      e.mustYield, e.laneYields = false, true
      return
    end
  end
  e.mustYield = e.kind == 'laneCross' or rule ~= 'rightOfWay'
end

local function laneDist(lane, sa, sb)
  local d = math.abs(sa - sb)
  if lane.poly.closed then d = math.min(d, lane.poly.length - d) end
  return d
end

-- Geometry-derived data cached per net between builds (Ruling A): connector geometry and its
-- box keyed by connectors.geometryKey (end points, tangents, control points); intersections of
-- connector pairs whose boxes overlap, keyed by both geometry keys; intersections with lanes
-- whose boxes overlap, keyed by the connector's key and the lane polyline (network makes a new
-- polyline when a road changes). Pairs that cannot meet are rejected by box and not stored.
local geoCache = setmetatable({}, { __mode = 'k' })
local laneBoxes = setmetatable({}, { __mode = 'k' }) -- [poly] = box

local function laneBox(poly)
  local b = laneBoxes[poly]
  if not b then b = bbox(poly); laneBoxes[poly] = b end
  return b
end

local function connGeo(net, id)
  local cache = geoCache[net]
  local hit = cache and cache.geo[id]
  if hit then return hit.g end
  return connectors.geometry(net, id)
end

-- ids ordered as in build (numeric suffix)
local function firstOf(a, b) return idNum(a) < idNum(b) or (idNum(a) == idNum(b) and a < b) end

function M.build(net, ruleOf)
  ruleOf = ruleOf or defaultRuleOf
  local old = geoCache[net] or { geo = {}, pairs = {}, lanes = {} }
  local cache = { geo = {}, pairs = {}, lanes = {} }
  geoCache[net] = cache
  local index = {}
  local ids = sortedIds(net)
  local geo, key, box = {}, {}, {}
  for _, id in ipairs(ids) do
    local k = connectors.geometryKey(net, id)
    local hit = old.geo[id]
    if not (hit and hit.key == k) then
      local g = connectors.geometry(net, id)
      hit = { key = k, g = g, box = bbox(g) }
    end
    cache.geo[id] = hit
    geo[id], key[id], box[id] = hit.g, k, hit.box
    index[id] = {}
  end

  local function crossings(ia, ib)
    if not boxesOverlap(box[ia], box[ib]) then return {} end
    local pk = ia .. '|' .. ib
    local hit = old.pairs[pk]
    if not (hit and hit.ka == key[ia] and hit.kb == key[ib]) then
      hit = { ka = key[ia], kb = key[ib], xs = intersect(geo[ia], geo[ib]) }
    end
    cache.pairs[pk] = hit
    return hit.xs
  end

  local function laneCrossings(id, lid, poly)
    if not boxesOverlap(box[id], laneBox(poly)) then return {} end
    local per = cache.lanes[id]
    if not per then per = { key = key[id], xs = {} }; cache.lanes[id] = per end
    local prev = old.lanes[id]
    local hit = prev and prev.key == key[id] and prev.xs[lid]
    if not (hit and hit.poly == poly) then hit = { poly = poly, xs = intersect(geo[id], poly) } end
    per.xs[lid] = hit
    return hit.xs
  end

  local function pair(kind, ia, ib, sA, sB, point)
    local ca, cb = net.connectors[ia], net.connectors[ib]
    local ya, yb, allWay = decide(net, kind, ca, cb, geo[ia], geo[ib], ruleOf)
    index[ia][#index[ia] + 1] = { kind = kind, otherKind = 'conn', otherId = ib, myS = sA, otherS = sB,
      point = point, mustYield = ya, allWayStop = allWay }
    index[ib][#index[ib] + 1] = { kind = kind, otherKind = 'conn', otherId = ia, myS = sB, otherS = sA,
      point = point, mustYield = yb, allWayStop = allWay }
  end

  for i = 1, #ids do
    for j = i + 1, #ids do
      local ia, ib = ids[i], ids[j]
      local ca, cb = net.connectors[ia], net.connectors[ib]
      if ca.fromLane ~= cb.fromLane then
        if ca.toLane == cb.toLane then
          local tl = network.lane(net, ca.toLane)
          if laneDist(tl, ca.toS, cb.toS) <= SAME_TARGET_DIST then
            local ea, eb = geo[ia].pts[#geo[ia].pts], geo[ib].pts[#geo[ib].pts]
            pair('sameTarget', ia, ib, geo[ia].length, geo[ib].length, vec.lerp(ea, eb, 0.5))
          end
        else
          for _, x in ipairs(crossings(ia, ib)) do
            pair('crossing', ia, ib, x.sA, x.sB, x.point)
          end
        end
      end
    end
  end

  -- one-sided conflicts with lanes
  local laneIds = {}
  local rids = {}
  for rid in pairs(net.roads) do rids[#rids + 1] = rid end
  table.sort(rids, function(a, b) return idNum(a) < idNum(b) end)
  for _, rid in ipairs(rids) do
    for _, lid in ipairs(network.lanes(net, rid)) do laneIds[#laneIds + 1] = lid end
  end
  for _, id in ipairs(ids) do
    local c, g = net.connectors[id], geo[id]
    local tl = network.lane(net, c.toLane)
    if tl.poly.closed or c.toS > JOIN_MIN_S then
      index[id][#index[id] + 1] = { kind = 'join', otherKind = 'lane', otherId = c.toLane, myS = g.length,
        otherS = c.toS, point = g.pts[#g.pts] }
      decideLane(net, index[id][#index[id]], c, g, ruleOf)
    end
    for _, lid in ipairs(laneIds) do
      if lid ~= c.fromLane and lid ~= c.toLane then
        local lane = network.lane(net, lid)
        for _, x in ipairs(laneCrossings(id, lid, lane.poly)) do
          index[id][#index[id] + 1] = { kind = 'laneCross', otherKind = 'lane', otherId = lid,
            myS = x.sA, otherS = x.sB, point = x.point }
          decideLane(net, index[id][#index[id]], c, g, ruleOf)
        end
      end
    end
    table.sort(index[id], function(a, b) return a.myS < b.myS end)
  end
  return index
end

-- Recompute, in place, the priorities of every entry that involves one of connIds (a list),
-- after their rules (as ruleOf now returns them) changed. Gives the same priorities as a fresh
-- build(net, ruleOf) for an index built from the same network; geometry is not recomputed.
function M.updateRules(net, index, connIds, ruleOf)
  ruleOf = ruleOf or defaultRuleOf
  local done = {}
  for _, id in ipairs(connIds) do
    local c = net.connectors[id]
    if c and index[id] then
      for _, e in ipairs(index[id]) do
        if e.otherKind == 'lane' then
          decideLane(net, e, c, connGeo(net, id), ruleOf)
        else
          local o = e.otherId
          local a, b = id, o
          if not firstOf(a, b) then a, b = o, id end
          local pk = a .. '|' .. b .. '|' .. e.kind
          if not done[pk] then
            done[pk] = true
            local ya, yb, allWay = decide(net, e.kind, net.connectors[a], net.connectors[b],
              connGeo(net, a), connGeo(net, b), ruleOf)
            for _, m in ipairs(index[a]) do
              if m.otherId == b and m.kind == e.kind then m.mustYield, m.allWayStop = ya, allWay end
            end
            for _, m in ipairs(index[b]) do
              if m.otherId == a and m.kind == e.kind then m.mustYield, m.allWayStop = yb, allWay end
            end
          end
        end
      end
    end
  end
end

return M
