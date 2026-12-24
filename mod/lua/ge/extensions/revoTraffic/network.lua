-- Lane network model: roads, lanes, add/split lane, serialization. Pure: no BeamNG globals.
local vec = require('revoTraffic/vec')
local spline = require('revoTraffic/spline')
local lights = require('revoTraffic/lights')
local M = {}

local STEP = 1.0
local cache = setmetatable({}, { __mode = 'k' }) -- cache[net][roadId] = {sig, base, ctrlS, lanes}

local function deepCopy(v)
  if type(v) ~= 'table' then return v end
  local o = {}
  for k, x in pairs(v) do o[k] = deepCopy(x) end
  return o
end

local function copyPts(points)
  local out = {}
  for i, p in ipairs(points) do out[i] = vec.new(p.x, p.y, p.z or 0) end
  return out
end

function M.new()
  return { version = 1, drivingSide = 'right', roads = {}, connectors = {}, priorityOverrides = {}, nextId = 1, lights = lights.default() }
end

local function newId(net, prefix)
  local id = prefix .. net.nextId
  net.nextId = net.nextId + 1
  return id
end

local function invalidate(net, roadId)
  if cache[net] then cache[net][roadId] = nil end
end

function M.addRoad(net, points, opts)
  opts = opts or {}
  local id = newId(net, 'r')
  net.roads[id] = {
    id = id, points = copyPts(points), closed = opts.closed and true or false,
    lanesFwd = opts.lanesFwd or 1, lanesBack = opts.lanesBack or 1,
    laneWidth = opts.laneWidth or 3.5, speedKmh = opts.speedKmh or 50,
    sectionSpeeds = {}, extraLanes = {}, noLaneChange = {},
  }
  return id
end

function M.updateRoad(net, roadId, fields)
  local r = net.roads[roadId]
  if not r then error('no such road ' .. tostring(roadId)) end
  for k, v in pairs(fields) do
    if k == 'points' then v = copyPts(v) end
    r[k] = v
  end
  invalidate(net, roadId)
end

local function roadOfLane(laneId) return laneId:match('^([^:]+):') end

function M.removeRoad(net, roadId)
  local removed = {}
  for cid, c in pairs(net.connectors) do
    if roadOfLane(c.fromLane or '') == roadId or roadOfLane(c.toLane or '') == roadId then
      removed[cid] = true
    end
  end
  for cid in pairs(removed) do net.connectors[cid] = nil end
  for key, winner in pairs(net.priorityOverrides) do
    local a, b = key:match('^(.-)|(.*)$')
    if removed[a] or removed[b] or removed[winner] then net.priorityOverrides[key] = nil end
  end
  net.roads[roadId] = nil
  if cache[net] then cache[net][roadId] = nil end
end

-- ---------- geometry cache ----------
local function entry(net, road)
  local c = cache[net]
  if not c then c = {}; cache[net] = c end
  local e = c[road.id]
  -- compared field by field: this runs thousands of times a second
  if e and e.side == net.drivingSide and e.fwd == road.lanesFwd and e.back == road.lanesBack and e.width == road.laneWidth
    and e.closed == road.closed and e.points == #road.points and e.extras == #road.extraLanes then return e end
  e = { side = net.drivingSide, fwd = road.lanesFwd, back = road.lanesBack, width = road.laneWidth, closed = road.closed,
    points = #road.points, extras = #road.extraLanes, base = spline.sample(road.points, road.closed, STEP), lanes = {} }
  c[road.id] = e
  return e
end

-- left-positive lateral offset (road frame) of lane index i on side dir
local function lateralOffset(net, road, dir, i)
  local r = (net.drivingSide == 'left') and 1 or -1 -- sign of "fwd lanes' side"
  local w = road.laneWidth
  if road.lanesBack == 0 then
    return r * (i - 1 - (road.lanesFwd - 1) / 2) * w
  end
  local mag = (i - 0.5) * w
  if dir == 'fwd' then return r * mag end
  return -r * mag
end

-- Added lanes: extra.k = how many lanes beyond the regular ones, on extra.side 'outer' or 'inner' (inner =
-- before lane 1, index 0, -1, ...; one-way roads only). Without k (older files): stacked outside in order.
local function extraIndex(road, extra)
  local n = extra.dir == 'fwd' and road.lanesFwd or road.lanesBack
  if extra.k then return extra.side == 'inner' and 1 - extra.k or n + extra.k end
  local k = 0
  for _, e in ipairs(road.extraLanes) do
    if e.dir == extra.dir and not e.k then
      k = k + 1
      if e == extra then break end
    end
  end
  return n + k
end

-- ordered ids of a direction: regulars innermost->outer, then extras
local function dirSequence(road, dir)
  local seq = {}
  local n = (dir == 'fwd') and road.lanesFwd or road.lanesBack
  local p = (dir == 'fwd') and 'f' or 'b'
  for i = 1, n do seq[#seq + 1] = road.id .. ':' .. p .. i end
  for _, e in ipairs(road.extraLanes) do
    if e.dir == dir then seq[#seq + 1] = e.id end
  end
  return seq
end

function M.lanes(net, roadId)
  local road = net.roads[roadId]
  if not road then return {} end
  local out = {}
  for _, id in ipairs(dirSequence(road, 'fwd')) do out[#out + 1] = id end
  for _, id in ipairs(dirSequence(road, 'back')) do out[#out + 1] = id end
  return out
end

local function findExtra(road, laneId)
  for _, e in ipairs(road.extraLanes) do
    if e.id == laneId then return e end
  end
end

-- centerline length of a road (the s frame of extra lanes)
function M.baseLength(net, roadId)
  local road = net.roads[roadId]
  return road and entry(net, road).base.length or 0
end

function M.lane(net, laneId)
  local roadId = roadOfLane(laneId)
  local road = roadId and net.roads[roadId]
  if not road then return nil end
  local e = entry(net, road)
  if e.lanes[laneId] then return e.lanes[laneId] end
  local lane
  local suffix = laneId:sub(#roadId + 2)
  local kind, idx = suffix:match('^([fb])(%d+)$')
  if kind then
    idx = tonumber(idx)
    local dir = (kind == 'f') and 'fwd' or 'back'
    local count = (dir == 'fwd') and road.lanesFwd or road.lanesBack
    if idx < 1 or idx > count then return nil end
    local poly = spline.offset(e.base, lateralOffset(net, road, dir, idx))
    if dir == 'back' then poly = spline.reverse(poly) end
    lane = { id = laneId, roadId = roadId, dir = dir, index = idx, poly = poly,
      width = road.laneWidth, s0 = 0, s1 = e.base.length }
  else
    local ex = findExtra(road, laneId)
    if not ex then return nil end
    local idxE = extraIndex(road, ex)
    local full = spline.offset(e.base, lateralOffset(net, road, ex.dir, idxE))
    -- s0/s1 are base (centerline) arc length; the offset polyline's length differs on curves
    local k = full.length / e.base.length
    local poly = spline.slice(full, ex.s0 * k, ex.s1 * k)
    if ex.dir == 'back' then poly = spline.reverse(poly) end
    lane = { id = laneId, roadId = roadId, dir = ex.dir, index = idxE, poly = poly,
      width = road.laneWidth, s0 = ex.s0, s1 = ex.s1, extra = true, taper = ex.taper }
  end
  e.lanes[laneId] = lane
  return lane
end

local laneToRoadS -- below
-- left, right neighbour of a lane. With s (on laneId): only a lane that exists there; without: one that
-- exists beside some part of it.
function M.adjacentLanes(net, laneId, s)
  local l = M.lane(net, laneId)
  if not l then return nil, nil end
  local road = net.roads[l.roadId]
  local a, b = l.s0, l.s1
  if s then a = laneToRoadS(net, l, s); b = a end
  local function at(index)
    local n = l.dir == 'fwd' and road.lanesFwd or road.lanesBack
    if index >= 1 and index <= n then return road.id .. (l.dir == 'fwd' and ':f' or ':b') .. index end
    for _, e in ipairs(road.extraLanes) do
      if e.dir == l.dir and e.s0 <= b + 0.5 and e.s1 >= a - 0.5 and extraIndex(road, e) == index then return e.id end
    end
  end
  local inner, outer = at(l.index - 1), at(l.index + 1)
  -- inner lane is toward the centerline: on the left of travel for right-hand traffic
  if net.drivingSide == 'left' then return outer, inner end
  return inner, outer
end

-- lane s -> road s
function laneToRoadS(net, l, s)
  local road = net.roads[l.roadId]
  local L = entry(net, road).base.length
  local len = l.poly.length
  local frac = (len > 1e-9) and (s / len) or 0
  if l.extra then
    local span = l.s1 - l.s0
    if l.dir == 'fwd' then return l.s0 + frac * span end
    return l.s1 - frac * span
  end
  if l.dir == 'fwd' then return frac * L end
  return L - frac * L
end

function M.speedAt(net, laneId, s)
  local l = M.lane(net, laneId)
  if not l then return nil end
  local road = net.roads[l.roadId]
  local e = entry(net, road)
  local rs = laneToRoadS(net, l, s)
  if road.sectionSpeeds and #road.sectionSpeeds > 0 then
    if not e.ctrlS then
      e.ctrlS = {}
      for i, p in ipairs(road.points) do e.ctrlS[i] = (spline.closestS(e.base, p)) end
    end
    for _, sec in ipairs(road.sectionSpeeds) do
      local a, b = e.ctrlS[sec.fromIdx], e.ctrlS[sec.toIdx]
      if a and b and rs >= math.min(a, b) - 1e-6 and rs <= math.max(a, b) + 1e-6 then
        return sec.speedKmh
      end
    end
  end
  return road.speedKmh
end

function M.canChangeLane(net, laneId, s)
  local l = M.lane(net, laneId)
  if not l then return false end
  local rs = laneToRoadS(net, l, s)
  for _, r in ipairs(net.roads[l.roadId].noLaneChange or {}) do
    if rs >= r.s0 and rs <= r.s1 then return false end
  end
  return true
end

-- side of the lane to put a new one on ('left' | 'right' in travel direction) -> index, 'oncoming' when the
-- other direction is there. The first place beyond the lane that is free between s0 and s1.
function M.freeIndex(net, laneId, side, s0, s1)
  local l = M.lane(net, laneId)
  local road = net.roads[l.roadId]
  if s0 > s1 then s0, s1 = s1, s0 end
  local n = l.dir == 'fwd' and road.lanesFwd or road.lanesBack
  local step = ((side == 'left') == (net.drivingSide ~= 'left')) and -1 or 1
  local i = l.index
  while true do
    i = i + step
    if i < 1 and road.lanesBack > 0 then return nil, 'oncoming' end
    local free = i < 1 or i > n
    for _, e in ipairs(road.extraLanes) do
      if e.dir == l.dir and e.s0 < s1 and e.s1 > s0 and extraIndex(road, e) == i then free = false end
    end
    if free then return i end
  end
end

-- index: its place (freeIndex); nil = outside, after the ones that are there
function M.addLane(net, roadId, dir, s0, s1, index)
  local road = net.roads[roadId]
  if not road then error('no such road ' .. tostring(roadId)) end
  if dir ~= 'fwd' and dir ~= 'back' then error('dir must be fwd or back') end
  if dir == 'back' and road.lanesBack == 0 then error('road is one-way') end
  if s0 > s1 then s0, s1 = s1, s0 end
  local maxN = 0
  for _, e in ipairs(road.extraLanes) do
    maxN = math.max(maxN, tonumber(e.id:match(':x(%d+)$')) or 0)
  end
  local id = roadId .. ':x' .. (maxN + 1)
  local e = { id = id, dir = dir, s0 = s0, s1 = s1, taper = math.min(20, (s1 - s0) / 3) }
  if index then
    if index < 1 then e.side, e.k = 'inner', 1 - index
    else e.side, e.k = 'outer', index - (dir == 'fwd' and road.lanesFwd or road.lanesBack) end
  end
  road.extraLanes[#road.extraLanes + 1] = e
  invalidate(net, roadId)
  return id
end

local function thin(pts, closed)
  local out, last = {}, nil
  local n = #pts
  if closed and n > 1 then n = n - 1 end -- drop duplicated closing point
  for i = 1, n do
    local p = pts[i]
    if not last or vec.dist(p, last) >= 5 or i == n then
      if last and i == n and vec.dist(p, last) < 1 then
        -- skip near-duplicate end point
      else
        out[#out + 1] = vec.new(p.x, p.y, p.z); last = p
      end
    end
  end
  return out
end

function M.splitLane(net, laneId)
  local l = M.lane(net, laneId)
  if not l then error('no such lane ' .. tostring(laneId)) end
  local parent = net.roads[l.roadId]
  if not l.extra and parent.lanesFwd + parent.lanesBack == 1 and #parent.extraLanes > 0 then
    error('split extra lanes first')
  end
  local newId_ = M.addRoad(net, thin(l.poly.pts, l.poly.closed and not l.extra), {
    lanesFwd = 1, lanesBack = 0, laneWidth = parent.laneWidth, speedKmh = parent.speedKmh,
    closed = l.poly.closed and not l.extra })
  local nr = net.roads[newId_]
  nr.endRule = (l.dir == 'fwd') and parent.endRule or parent.startRule

  local map = {}      -- old lane id -> new lane id (renumbering + split lane)
  map[laneId] = newId_ .. ':f1'
  if l.extra then
    for i, e in ipairs(parent.extraLanes) do
      if e.id == laneId then table.remove(parent.extraLanes, i); break end
    end
  else
    local p = (l.dir == 'fwd') and 'f' or 'b'
    local count = (l.dir == 'fwd') and parent.lanesFwd or parent.lanesBack
    for i = l.index + 1, count do
      map[parent.id .. ':' .. p .. i] = parent.id .. ':' .. p .. (i - 1)
    end
    if l.dir == 'fwd' then parent.lanesFwd = count - 1 else parent.lanesBack = count - 1 end
  end
  for _, c in pairs(net.connectors) do
    if map[c.fromLane] then c.fromLane = map[c.fromLane] end
    if map[c.toLane] then c.toLane = map[c.toLane] end
  end
  invalidate(net, parent.id)
  if parent.lanesFwd + parent.lanesBack == 0 then
    net.roads[parent.id] = nil
    if cache[net] then cache[net][parent.id] = nil end
  end
  return newId_
end

-- Two-way roads: points reversed and fwd/back swapped, so every physical lane keeps its travel
-- direction (connector lane ids f<->b are remapped). One-way roads: travel direction flips.
function M.reverseRoad(net, roadId)
  local road = net.roads[roadId]
  if not road then error('no such road ' .. tostring(roadId)) end
  local L = entry(net, road).base.length
  local n = #road.points
  local rev = {}
  for i = 1, n do rev[i] = road.points[n + 1 - i] end
  road.points = rev
  road.endRule, road.startRule = road.startRule, road.endRule
  for _, sec in ipairs(road.sectionSpeeds or {}) do
    sec.fromIdx, sec.toIdx = n + 1 - sec.toIdx, n + 1 - sec.fromIdx
  end
  for _, r in ipairs(road.noLaneChange or {}) do r.s0, r.s1 = L - r.s1, L - r.s0 end
  if road.lanesBack == 0 then -- driven the other way, left becomes right: added lanes stay where they are
    local k = {}
    for _, e in ipairs(road.extraLanes) do k[e] = e.k or extraIndex(road, e) - road.lanesFwd end
    for e, v in pairs(k) do e.k, e.side = v, e.side == 'inner' and 'outer' or 'inner' end
  end
  for _, e in ipairs(road.extraLanes) do e.s0, e.s1 = L - e.s1, L - e.s0 end
  if road.lanesBack > 0 then
    road.lanesFwd, road.lanesBack = road.lanesBack, road.lanesFwd
    for _, e in ipairs(road.extraLanes) do e.dir = (e.dir == 'fwd') and 'back' or 'fwd' end
    local function swap(id)
      if roadOfLane(id or '') ~= roadId then return id end
      local k, i = id:sub(#roadId + 2):match('^([fb])(%d+)$')
      if not k then return id end
      return roadId .. ':' .. (k == 'f' and 'b' or 'f') .. i
    end
    for _, c in pairs(net.connectors) do
      c.fromLane = swap(c.fromLane); c.toLane = swap(c.toLane)
    end
  end
  invalidate(net, roadId)
end

function M.toData(net) return deepCopy(net) end

function M.fromData(tbl)
  local net = deepCopy(tbl)
  net.version = net.version or 1
  net.drivingSide = net.drivingSide or 'right'
  net.roads = net.roads or {}
  net.connectors = net.connectors or {}
  net.priorityOverrides = net.priorityOverrides or {}
  net.nextId = net.nextId or 1
  local d = lights.default()
  net.lights = net.lights or d
  for k, v in pairs(d) do if net.lights[k] == nil then net.lights[k] = v end end
  return net
end

return M
