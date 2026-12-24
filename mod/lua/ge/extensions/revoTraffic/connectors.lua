-- Lane connectors: geometry, sliding, auto-connect, rules, probabilities, validation.
-- Pure: no BeamNG globals. Never mutates road points.
local vec = require('revoTraffic/vec')
local spline = require('revoTraffic/spline')
local network = require('revoTraffic/network')
local M = {}

local GROUP_TOL = 1.0
local EPS = 1e-6

local function newId(net)
  local id = 'c' .. net.nextId
  net.nextId = net.nextId + 1
  return id
end

local function idNum(id) return tonumber(id:match('(%d+)$')) or 0 end

-- ids in order; only(c): of these connectors
local function sortedIds(net, only)
  local ids = {}
  for id, c in pairs(net.connectors) do if not only or only(c) then ids[#ids + 1] = id end end
  table.sort(ids, function(a, b) return idNum(a) < idNum(b) end)
  return ids
end

local function sameGroup(a, b)
  if a.fromLane ~= b.fromLane then return false end
  if a.fromS == nil or b.fromS == nil then return a.fromS == nil and b.fromS == nil end
  return math.abs(a.fromS - b.fromS) <= GROUP_TOL
end

function M.group(net, connId)
  local c = net.connectors[connId]
  if not c then error('no such connector ' .. tostring(connId)) end
  local out = {}
  out = sortedIds(net, function(o) return sameGroup(c, o) end)
  return out, c.fromS == nil
end

local function normToS(lane, s)
  local L = lane.poly.length
  if lane.poly.closed and L > 0 then return s % L end
  return math.max(0, math.min(L, s))
end

-- Distribute `total` over ids: proportional to their current prob, equal if they are all 0.
local function distribute(net, ids, total)
  if #ids == 0 then return end
  local sum = 0
  for _, id in ipairs(ids) do sum = sum + net.connectors[id].prob end
  for _, id in ipairs(ids) do
    local c = net.connectors[id]
    if sum > EPS then c.prob = c.prob / sum * total else c.prob = total / #ids end
  end
end

function M.add(net, fromLane, fromS, toLane, toS, rule)
  local fl, tl = network.lane(net, fromLane), network.lane(net, toLane)
  if not fl then error('no such lane ' .. tostring(fromLane)) end
  if not tl then error('no such lane ' .. tostring(toLane)) end
  local members = {}
  local probe = { fromLane = fromLane, fromS = fromS }
  for _, id in ipairs(sortedIds(net)) do
    if sameGroup(probe, net.connectors[id]) then members[#members + 1] = id end
  end
  local id = newId(net)
  local newP
  if fromS == nil then
    newP = 100 / (#members + 1)
    distribute(net, members, 100 - newP)
  else
    -- mid group: the implicit "continue" counts as a member (exits + continue = 100)
    newP = 100 / (#members + 2)
    for _, mid in ipairs(members) do
      local c = net.connectors[mid]
      c.prob = c.prob * (100 - newP) / 100
    end
  end
  net.connectors[id] = { id = id, fromLane = fromLane, fromS = fromS, toLane = toLane,
    toS = normToS(tl, toS or 0), rule = rule or 'yield', ruleOverride = false, prob = newP }
  return id
end

function M.remove(net, connId)
  local c = net.connectors[connId]
  if not c then return end
  local ids, isEnd = M.group(net, connId)
  local rest = {}
  for _, id in ipairs(ids) do if id ~= connId then rest[#rest + 1] = id end end
  net.connectors[connId] = nil
  for key, winner in pairs(net.priorityOverrides) do
    local a, b = key:match('^(.-)|(.*)$')
    if a == connId or b == connId or winner == connId then net.priorityOverrides[key] = nil end
  end
  if isEnd then distribute(net, rest, 100) end -- mid groups: remainder simply becomes "continue"
end

function M.setProb(net, connId, p)
  local c = net.connectors[connId]
  if not c then error('no such connector ' .. tostring(connId)) end
  p = math.max(0, math.min(100, p or 0))
  local ids, isEnd = M.group(net, connId)
  local others, prevTotal = {}, 0
  for _, id in ipairs(ids) do
    prevTotal = prevTotal + net.connectors[id].prob
    if id ~= connId then others[#others + 1] = id end
  end
  if #others == 0 then
    c.prob = isEnd and 100 or p
    return
  end
  local total = isEnd and 100 or math.min(100, prevTotal)
  c.prob = p
  distribute(net, others, math.max(0, total - p))
end

function M.continueProb(net, laneId, fromS)
  local probe = { fromLane = laneId, fromS = fromS }
  local sum = 0
  for _, id in ipairs(sortedIds(net, function(c) return sameGroup(probe, c) end)) do sum = sum + net.connectors[id].prob end
  return math.max(0, 100 - sum)
end

function M.outgoing(net, laneId)
  local out = sortedIds(net, function(c) return c.fromLane == laneId end)
  table.sort(out, function(a, b)
    local sa, sb = net.connectors[a].fromS, net.connectors[b].fromS
    if sa == sb then return idNum(a) < idNum(b) end
    if sa == nil then return false end
    if sb == nil then return true end
    return sa < sb
  end)
  return out
end

-- End points and unit tangents of a connector: from the from-lane (end or fromS) to the to-lane at toS.
local function endpoints(net, c)
  local fl, tl = network.lane(net, c.fromLane), network.lane(net, c.toLane)
  local fs = c.fromS or fl.poly.length
  local p0, t0 = spline.pointAt(fl.poly, fs), spline.tangentAt(fl.poly, fs)
  if c.fromS == nil and fl.poly.closed then t0 = spline.tangentAt(fl.poly, fl.poly.length - 1e-6) end
  local p3, t3 = spline.pointAt(tl.poly, c.toS), spline.tangentAt(tl.poly, c.toS)
  return p0, t0, p3, t3
end

-- Everything the geometry depends on (end points, end tangents, control points) as a string:
-- equal keys give equal geometry. Used to cache geometry-derived data between rebuilds.
function M.geometryKey(net, connId)
  local c = net.connectors[connId]
  if not c then error('no such connector ' .. tostring(connId)) end
  local p0, t0, p3, t3 = endpoints(net, c)
  local parts = {}
  for _, p in ipairs({ p0, t0, p3, t3 }) do
    parts[#parts + 1] = string.format('%.9g,%.9g,%.9g', p.x, p.y, p.z)
  end
  for _, q in ipairs(c.ctrl or {}) do
    parts[#parts + 1] = string.format('%.9g,%.9g,%.9g', q.x, q.y, q.z or 0)
  end
  if c.path then local m = c.path[math.ceil(#c.path / 2)]; parts[#parts + 1] = string.format('%d,%.9g,%.9g', #c.path, m.x, m.y) end
  return table.concat(parts, ';')
end

local DUP_DIST = 0.1 -- m: consecutive shaping points closer than this are dropped
local HANDLE_MAX = 4 -- m

-- Catmull-Rom through p0, p0 + t0*h, ctrl..., p3 - t3*h, p3 (h = min(4, chord/4)).
local function shapedGeometry(c, p0, t0, p3, t3)
  local chord = vec.dist(p0, p3)
  local h = math.min(HANDLE_MAX, chord / 4)
  local list = { p0, vec.add(p0, vec.scale(t0, h)) }
  for _, q in ipairs(c.ctrl) do list[#list + 1] = vec.new(q.x, q.y, q.z or 0) end
  list[#list + 1] = vec.sub(p3, vec.scale(t3, h))
  local kept = { p0 }
  for i = 2, #list do
    if vec.dist(list[i], kept[#kept]) >= DUP_DIST then kept[#kept + 1] = list[i] end
  end
  -- the end point always stays; whatever sits too close in front of it goes
  if vec.dist(p3, kept[#kept]) < DUP_DIST and #kept > 1 then kept[#kept] = nil end
  kept[#kept + 1] = p3
  return spline.sample(kept, false, 0.5)
end

-- Cubic Bezier from the from-point to the join point; handles = chord/3 along the lane tangents.
-- With c.ctrl (control points) a Catmull-Rom through them instead (shapedGeometry).
function M.geometry(net, connId)
  local c = net.connectors[connId]
  if not c then error('no such connector ' .. tostring(connId)) end
  if c.path then -- made by deadEnds
    local s, acc = { 0 }, 0
    for i = 2, #c.path do acc = acc + vec.dist(c.path[i - 1], c.path[i]); s[i] = acc end
    return { pts = c.path, s = s, length = acc, closed = false }
  end
  local p0, t0, p3, t3 = endpoints(net, c)
  if c.ctrl and #c.ctrl > 0 then return shapedGeometry(c, p0, t0, p3, t3) end
  local chord = vec.dist(p0, p3)
  local h = chord / 3
  local p1, p2 = vec.add(p0, vec.scale(t0, h)), vec.sub(p3, vec.scale(t3, h))
  local n = math.max(2, math.ceil(chord / 0.5))
  local pts, s, acc = {}, {}, 0
  for i = 0, n do
    local t = i / n
    local u = 1 - t
    local a, b, cc, d = u * u * u, 3 * u * u * t, 3 * u * t * t, t * t * t
    pts[#pts + 1] = vec.new(
      a * p0.x + b * p1.x + cc * p2.x + d * p3.x,
      a * p0.y + b * p1.y + cc * p2.y + d * p3.y,
      a * p0.z + b * p1.z + cc * p2.z + d * p3.z)
    if i > 0 then acc = acc + vec.dist(pts[i], pts[i + 1]) end
    s[i + 1] = acc
  end
  return { pts = pts, s = s, length = acc, closed = false }
end

-- Insert a control point after the path point (from point, ctrl..., join point) whose segment is
-- nearest to pos. Returns its index in c.ctrl.
function M.addCtrl(net, connId, pos)
  local c = net.connectors[connId]
  if not c then error('no such connector ' .. tostring(connId)) end
  local p0, _, p3 = endpoints(net, c)
  c.ctrl = c.ctrl or {}
  local path = { p0 }
  for _, q in ipairs(c.ctrl) do path[#path + 1] = q end
  path[#path + 1] = p3
  local best, bestD = 1, math.huge
  for i = 1, #path - 1 do
    local a, b = path[i], path[i + 1]
    local abx, aby = b.x - a.x, b.y - a.y
    local l2 = abx * abx + aby * aby
    local f = 0
    if l2 > 1e-12 then f = math.max(0, math.min(1, ((pos.x - a.x) * abx + (pos.y - a.y) * aby) / l2)) end
    local d = math.sqrt((pos.x - (a.x + abx * f)) ^ 2 + (pos.y - (a.y + aby * f)) ^ 2)
    if d < bestD then best, bestD = i, d end
  end
  table.insert(c.ctrl, best, vec.new(pos.x, pos.y, pos.z or 0))
  return best
end

function M.moveCtrl(net, connId, index, pos)
  local c = net.connectors[connId]
  if not (c and c.ctrl and c.ctrl[index]) then error('no such control point ' .. tostring(connId) .. ' ' .. tostring(index)) end
  c.ctrl[index] = vec.new(pos.x, pos.y, pos.z or 0)
end

function M.removeCtrl(net, connId, index)
  local c = net.connectors[connId]
  if not (c and c.ctrl and c.ctrl[index]) then return end
  table.remove(c.ctrl, index)
  if #c.ctrl == 0 then c.ctrl = nil end
end

function M.slideJoin(net, connId, newToS)
  local c = net.connectors[connId]
  if not c then error('no such connector ' .. tostring(connId)) end
  local tl = network.lane(net, c.toLane)
  c.toS = normToS(tl, newToS)
end

function M.setRule(net, connId, rule)
  local c = net.connectors[connId]
  if not c then error('no such connector ' .. tostring(connId)) end
  c.rule = rule
  c.ruleOverride = true
end

-- yield priority: whole number >= 0; 0 = off. Between two non-rightOfWay connectors that both
-- have one, the lower number goes first (conflicts.decide); the main road still always wins.
function M.setYieldPriority(net, connId, n)
  local c = net.connectors[connId]
  if not c then error('no such connector ' .. tostring(connId)) end
  c.yieldPriority = math.max(0, math.floor((tonumber(n) or 0) + 0.5))
end

-- rule = nil: back to yield, or straight on where the road just goes on into the next one (c.through)
function M.setRoadEndRule(net, roadId, whichEnd, rule)
  local road = net.roads[roadId]
  if not road then error('no such road ' .. tostring(roadId)) end
  local dir
  if whichEnd == 'end' then road.endRule = rule; dir = 'fwd'
  else road.startRule = rule; dir = 'back' end
  for _, c in pairs(net.connectors) do
    if c.fromS == nil and not c.ruleOverride then
      local l = network.lane(net, c.fromLane)
      if l and l.roadId == roadId and l.dir == dir then c.rule = rule or (c.through and 'rightOfWay' or 'yield') end
    end
  end
end

-- Lanes of a road for one travel direction, regular lanes only, innermost first.
local function regularLanes(net, road, dir)
  local out = {}
  local n = (dir == 'fwd') and road.lanesFwd or road.lanesBack
  local p = (dir == 'fwd') and 'f' or 'b'
  for i = 1, n do out[#out + 1] = network.lane(net, road.id .. ':' .. p .. i) end
  return out
end

function M.snap(net, roadId, whichEnd, maxDist)
  maxDist = maxDist or 3
  local road = net.roads[roadId]
  if not road then error('no such road ' .. tostring(roadId)) end
  local arriving = regularLanes(net, road, whichEnd == 'end' and 'fwd' or 'back')
  if #arriving == 0 then return nil end
  local cx, cy, cz = 0, 0, 0
  local ends = {}
  for i, l in ipairs(arriving) do
    local p = l.poly.pts[#l.poly.pts]
    local t = spline.tangentAt(l.poly, l.poly.length - 1e-6)
    ends[i] = { p = p, t = t }
    cx, cy, cz = cx + p.x / #arriving, cy + p.y / #arriving, cz + p.z / #arriving
  end
  local center = vec.new(cx, cy, cz)
  -- nearest other road
  local bestRoad, bestD = nil, math.huge
  local rids = {}
  for rid in pairs(net.roads) do if rid ~= roadId then rids[#rids + 1] = rid end end
  table.sort(rids, function(a, b) return idNum(a) < idNum(b) end)
  for _, rid in ipairs(rids) do
    for _, lid in ipairs(network.lanes(net, rid)) do
      local _, d = spline.closestS(network.lane(net, lid).poly, center)
      if d < bestD then bestD, bestRoad = d, rid end
    end
  end
  if not bestRoad or bestD > maxDist then return nil end
  local target = net.roads[bestRoad]
  -- Target lane directions: same direction (dot > 0.3) wins; otherwise a perpendicular/oblique
  -- join connects to both directions; opposing (dot < -0.3) directions are skipped.
  local cand = {}
  for _, dir in ipairs({ 'fwd', 'back' }) do
    local lanes = regularLanes(net, target, dir)
    if #lanes > 0 then
      local s = spline.closestS(lanes[1].poly, center)
      cand[#cand + 1] = { lanes = lanes, dot = vec.dot(spline.tangentAt(lanes[1].poly, s), ends[1].t) }
    end
  end
  local groups, anySame = {}, false
  for _, cd in ipairs(cand) do if cd.dot > 0.3 then anySame = true end end
  for _, cd in ipairs(cand) do
    if (anySame and cd.dot > 0.3) or (not anySame and cd.dot >= -0.3) then groups[#groups + 1] = cd.lanes end
  end
  if #groups == 0 then return nil end
  local rule = (whichEnd == 'end' and road.endRule or road.startRule) or 'yield'
  local made = {}
  for _, same in ipairs(groups) do
    local nA, nT = #arriving, #same
    local pairsList = {}
    for i = 1, math.min(nA, nT) do pairsList[#pairsList + 1] = { i, i } end
    for j = nA + 1, nT do pairsList[#pairsList + 1] = { nA, j } end
    for i = nT + 1, nA do pairsList[#pairsList + 1] = { i, nT } end
    for _, pr in ipairs(pairsList) do
      local a, t = arriving[pr[1]], same[pr[2]]
      local exists = false
      for _, c in pairs(net.connectors) do
        if c.fromLane == a.id and c.fromS == nil and c.toLane == t.id then exists = true end
      end
      local s = spline.closestS(t.poly, ends[pr[1]].p)
      -- never join a lane right before its own end (that lane is arriving here too)
      local nearEnd = not t.poly.closed and vec.dist(spline.pointAt(t.poly, s), t.poly.pts[#t.poly.pts]) <= maxDist
      if not exists and not nearEnd then
        made[#made + 1] = M.add(net, a.id, nil, t.id, s, rule)
      end
    end
  end
  return made
end

function M.validate(net)
  local issues = {}
  local rids = {}
  for rid in pairs(net.roads) do rids[#rids + 1] = rid end
  table.sort(rids, function(a, b) return idNum(a) < idNum(b) end)
  for _, rid in ipairs(rids) do
    local road = net.roads[rid]
    if not road.closed then
      for _, dir in ipairs({ 'fwd', 'back' }) do
        for _, l in ipairs(regularLanes(net, road, dir)) do
          local has = false
          for _, id in ipairs(M.outgoing(net, l.id)) do
            if net.connectors[id].fromS == nil then has = true end
          end
          if not has then issues[#issues + 1] = { kind = 'deadEnd', laneId = l.id } end
        end
      end
    end
  end
  local seen = {}
  for _, id in ipairs(sortedIds(net)) do
    if not seen[id] then
      local ids, isEnd = M.group(net, id)
      local sum = 0
      for _, g in ipairs(ids) do seen[g] = true; sum = sum + net.connectors[g].prob end
      local bad = (sum ~= sum) or (isEnd and math.abs(sum - 100) > 0.01) or (not isEnd and sum > 100.01)
      if bad then issues[#issues + 1] = { kind = 'probSum', group = ids } end
    end
  end
  return issues
end

return M
