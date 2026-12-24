-- Editor state, picking and tool actions for the RevoTraffic editor. Pure: no BeamNG globals, no imgui.
-- The World Editor glue (editor/revoTraffic.lua) feeds it world positions and calls the actions.
--
-- model = { net, tool = "select"|"draw"|"reshape"|"addLane"|"split"|"connect", selection = {kind,id,index?}|nil,
--           extend = nil|{roadId, whichEnd} (draw tool continues an existing road),
--           draft = {pts}, drag = nil|{kind="point",roadId,index}|{kind="joinHandle",connId}|{kind="ctrlPoint",connId,index},
--           pendingLane = nil|{roadId,s0,dir,pos}, pendingConn = nil|{laneId,fromS,pos},
--           snapHint = pos|nil, status = string|nil,
--           rev = number (bumped on every change; the glue caches overlay primitives on it),
--           geoRev = number (bumped on changes other than probabilities and selection),
--           snapDist = 3, defaults = {lanesFwd, lanesBack, laneWidth, speedKmh} }
local vec = require('revoTraffic/vec')
local spline = require('revoTraffic/spline')
local network = require('revoTraffic/network')
local connectors = require('revoTraffic/connectors')
local conflicts = require('revoTraffic/conflicts')
local lights = require('revoTraffic/lights')
local M = {}

M.TOOLS = { 'draw', 'select', 'reshape', 'addLane', 'split', 'connect', 'joinRoads' }
M.EXIT_LEAD = 10 -- m: a connector leaving mid-lane starts this far before the joining road

local function idNum(id) return tonumber(tostring(id):match('(%d+)$')) or 0 end
local function sortedKeys(t)
  local k = {}
  for key in pairs(t) do k[#k + 1] = key end
  table.sort(k, function(a, b) if idNum(a) ~= idNum(b) then return idNum(a) < idNum(b) end return a < b end)
  return k
end
local function distXY(a, b) local dx, dy = a.x - b.x, a.y - b.y return math.sqrt(dx * dx + dy * dy) end

-- closest arc length on a polyline, measured in XY (ray hits and road z can differ)
local function closestXY(poly, p)
  local bestS, bestD = 0, math.huge
  for i = 1, #poly.pts - 1 do
    local a, b = poly.pts[i], poly.pts[i + 1]
    local abx, aby = b.x - a.x, b.y - a.y
    local l2 = abx * abx + aby * aby
    local f = 0
    if l2 > 1e-12 then f = math.max(0, math.min(1, ((p.x - a.x) * abx + (p.y - a.y) * aby) / l2)) end
    local qx, qy = a.x + abx * f, a.y + aby * f
    local d = math.sqrt((p.x - qx) ^ 2 + (p.y - qy) ^ 2)
    if d < bestD then bestD, bestS = d, poly.s[i] + f * (poly.s[i + 1] - poly.s[i]) end
  end
  return bestS, bestD
end
M.closestXY = closestXY

-- kind 'prob' / 'select' leave geoRev alone (geometry, rules and conflicts are unchanged)
function M.touch(model, kind)
  model.rev = model.rev + 1
  if kind ~= 'prob' and kind ~= 'select' then model.geoRev = model.geoRev + 1 end
end

function M.new(net)
  return {
    net = net or network.new(), tool = 'select', selection = nil, draft = {}, drag = nil,
    pendingLane = nil, pendingConn = nil, snapHint = nil, status = nil, rev = 0, geoRev = 0, snapDist = 3,
    defaults = { lanesFwd = 1, lanesBack = 1, laneWidth = 3.5, speedKmh = 50 },
    probEdit = {}, cache = {}, baseCache = setmetatable({}, { __mode = 'k' }),
    endSig = {}, -- [roadId|end] = who met that end when it was last wired
  }
end

function M.setNet(model, net)
  model.net = net or network.new()
  model.selection, model.drag, model.pendingLane, model.pendingConn, model.snapHint = nil, nil, nil, nil, nil
  model.draft, model.probEdit, model.cache, model.endSig = {}, {}, {}, {}
  M.touch(model)
end

-- memo for things the window asks for every frame, keyed on model[revField] ('rev' or 'geoRev')
local function memo(model, key, revField, fn)
  local rev = model[revField]
  local c = model.cache[key]
  if c and c.rev == rev then return c.value end
  local v = fn()
  model.cache[key] = { rev = rev, value = v }
  return v
end

-- road centerline, cached on the points table (network.updateRoad always installs a new one)
local function base(model, roadId)
  local r = model.net.roads[roadId]
  local e = model.baseCache[r.points]
  if e and e.closed == r.closed then return e.poly end
  local poly = spline.sample(r.points, r.closed, 1)
  model.baseCache[r.points] = { closed = r.closed, poly = poly }
  return poly
end

local function geometries(model)
  return memo(model, 'geo', 'geoRev', function()
    local out = {}
    for _, cid in ipairs(sortedKeys(model.net.connectors)) do
      local ok, g = pcall(connectors.geometry, model.net, cid)
      if ok and g then out[#out + 1] = { id = cid, g = g } end
    end
    return out
  end)
end

-- ---------------------------------------------------------------- picking
function M.pick(model, pos, radius)
  radius = radius or 1.5
  local net = model.net
  local best, bestD = nil, math.huge
  -- control points of the selected connector come first
  local sel = model.selection
  local sc = sel and (sel.kind == 'connector' or sel.kind == 'joinHandle' or sel.kind == 'ctrlPoint') and net.connectors[sel.id]
  if sc and sc.ctrl then
    for i, q in ipairs(sc.ctrl) do
      local d = distXY(q, pos)
      if d <= radius and d < bestD then best, bestD = { kind = 'ctrlPoint', id = sel.id, index = i }, d end
    end
    if best then return best end
  end
  for _, e in ipairs(geometries(model)) do
    local d = distXY(e.g.pts[#e.g.pts], pos)
    if d <= radius and d < bestD then best, bestD = { kind = 'joinHandle', id = e.id }, d end
  end
  if best then return best end
  local rids = sortedKeys(net.roads)
  for _, rid in ipairs(rids) do
    for i, p in ipairs(net.roads[rid].points) do
      local d = distXY(p, pos)
      if d <= radius and d < bestD then best, bestD = { kind = 'point', id = rid, index = i }, d end
    end
  end
  if best then return best end
  for _, e in ipairs(geometries(model)) do
    local _, d = closestXY(e.g, pos)
    if d <= radius and d < bestD then best, bestD = { kind = 'connector', id = e.id }, d end
  end
  if best then return best end
  local lane, s = M.pickLane(model, pos)
  if lane then return { kind = 'lane', id = lane.id, roadId = lane.roadId, s = s } end
  for _, rid in ipairs(rids) do
    local r = net.roads[rid]
    if #r.points >= 2 then
      local s, d = closestXY(base(model, rid), pos)
      local half = r.laneWidth * math.max(r.lanesFwd + r.lanesBack, 1) / 2
      if d <= half + radius and d < bestD then best, bestD = { kind = 'road', id = rid, s = s }, d end
    end
  end
  return best
end

-- lane whose fill contains pos (nearest centerline wins): lane, s
function M.pickLane(model, pos)
  local net = model.net
  local best, bestS, bestD = nil, nil, math.huge
  for _, rid in ipairs(sortedKeys(net.roads)) do
    for _, lid in ipairs(network.lanes(net, rid)) do
      local lane = network.lane(net, lid)
      if lane and #lane.poly.pts >= 2 then
        local s, d = closestXY(lane.poly, pos)
        if d <= lane.width / 2 and d < bestD then best, bestS, bestD = lane, s, d end
      end
    end
  end
  return best, bestS
end

-- index of the section (between control points i and i+1) containing centerline s
function M.sectionAt(model, roadId, s)
  local r = model.net.roads[roadId]
  local b = base(model, roadId)
  local ctrlS = {}
  for i, p in ipairs(r.points) do ctrlS[i] = (closestXY(b, p)) end
  ctrlS[1] = 0
  local n = #r.points
  for i = 1, n - 1 do
    if s >= ctrlS[i] - 1e-6 and s <= ctrlS[i + 1] + 1e-6 then return i end
  end
  return r.closed and n or (n - 1)
end

-- ---------------------------------------------------------------- selection
function M.select(model, sel)
  model.selection = sel
  M.touch(model, 'select')
end

-- road the selection belongs to (road, section, point, lane), or nil
function M.selectedRoad(model)
  local s = model.selection
  if not s then return nil end
  if s.kind == 'road' or s.kind == 'section' or s.kind == 'point' then
    return model.net.roads[s.id] and s.id or nil
  end
  if s.kind == 'lane' then
    local l = network.lane(model.net, s.id)
    return l and l.roadId
  end
end

function M.selectedConnector(model)
  local s = model.selection
  if s and (s.kind == 'connector' or s.kind == 'joinHandle' or s.kind == 'ctrlPoint') and model.net.connectors[s.id] then return s.id end
end

function M.setTool(model, tool)
  model.tool = tool
  model.draft, model.drag, model.pendingLane, model.pendingConn, model.snapHint = {}, nil, nil, nil, nil
  model.extend, model.pendingJoin = nil, nil
  M.touch(model)
end

-- ---------------------------------------------------------------- connector upkeep
-- Remove connectors whose lanes no longer exist (lane counts changed, extra lane deleted).
-- Suppressed pairs: automatic connectors the user deleted (forbidden turns). Saved with the
-- network as net.suppressed[wantKey] = true; snapping never re-creates them.
local function suppressed(net)
  net.suppressed = net.suppressed or {}
  return net.suppressed
end

function M.prune(model)
  local net = model.net
  local sup = suppressed(net)
  for k in pairs(sup) do
    local from, to = k:match('^(.-)|(.-)|[EM]$')
    if not (from and network.lane(net, from) and network.lane(net, to)) then sup[k] = nil end
  end
  for _, cid in ipairs(sortedKeys(net.connectors)) do
    local c = net.connectors[cid]
    if c and (not network.lane(net, c.fromLane) or not network.lane(net, c.toLane)) then
      connectors.remove(net, cid)
    end
  end
  lights.pruneConnectors(net) -- links to deleted connectors/roads must not dangle
end

local function regular(net, roadId, dir)
  local r = net.roads[roadId]
  local out = {}
  local n = (dir == 'fwd') and r.lanesFwd or r.lanesBack
  for i = 1, n do
    local l = network.lane(net, roadId .. ':' .. ((dir == 'fwd') and 'f' or 'b') .. i)
    if l then out[#out + 1] = l end
  end
  return out
end

-- added lanes of direction dir that reach a road end ('start'|'end'), after the regular ones
M.EXTRA_END_TOL = 1.0 -- m: an added lane this close to a road end counts as reaching it
local function withExtras(net, roadId, dir, whichEnd, out)
  local r = net.roads[roadId]
  local L = network.baseLength(net, roadId)
  for _, e in ipairs(r.extraLanes or {}) do
    local reaches = (whichEnd == 'end') and e.s1 >= L - M.EXTRA_END_TOL or (whichEnd == 'start' and e.s0 <= M.EXTRA_END_TOL)
    if e.dir == dir and reaches then
      local l = network.lane(net, e.id)
      if l then out[#out + 1] = l end
    end
  end
  table.sort(out, function(a, b) return a.index < b.index end)
  return out
end

-- lanes arriving at / departing from a road end ('start'|'end'), innermost first
local function lanesAt(net, roadId, whichEnd)
  if whichEnd == 'end' then
    return withExtras(net, roadId, 'fwd', 'end', regular(net, roadId, 'fwd')),
      withExtras(net, roadId, 'back', 'end', regular(net, roadId, 'back'))
  end
  return withExtras(net, roadId, 'back', 'start', regular(net, roadId, 'back')),
    withExtras(net, roadId, 'fwd', 'start', regular(net, roadId, 'fwd'))
end
local function endPoint(road, whichEnd) return (whichEnd == 'end') and road.points[#road.points] or road.points[1] end
local function laneEnd(l) return l.poly.pts[#l.poly.pts] end
local function endTangent(l) return spline.tangentAt(l.poly, l.poly.length - 1e-6) end
local function tangentAtS(l, s) return spline.tangentAt(l.poly, math.min(s, l.poly.length - 1e-6)) end

-- Roads meeting at P (an end point of roadId). The one distance test used by snapping AND the snap
-- highlight: another road's end touching P ('start'/'end'; an end that is near but does not touch
-- counts for nothing); otherwise its
-- centerline within snapDist of P ('pass': T-junction or ring).
M.TOUCH = 1.0 -- m between two road ends, or between a lane's end and the next one's start, that still count as touching
local function touching(net, idA, endA, idB, endB)
  local d = distXY(endPoint(net.roads[idA], endA), endPoint(net.roads[idB], endB))
  if d <= M.TOUCH then return true end
  local aa, ad = lanesAt(net, idA, endA)
  local ba, bd = lanesAt(net, idB, endB)
  for _, p in ipairs({ { aa, bd }, { ba, ad } }) do
    for _, x in ipairs(p[1]) do for _, y in ipairs(p[2]) do
      if distXY(laneEnd(x), y.poly.pts[1]) <= M.TOUCH then return true end
    end end
  end
  return false
end

local function junction(model, roadId, whichEnd)
  local P = endPoint(model.net.roads[roadId], whichEnd)
  local out = {}
  for _, rid in ipairs(sortedKeys(model.net.roads)) do
    local x = model.net.roads[rid]
    if rid ~= roadId and #x.points >= 2 then
      local matched = false
      if not x.closed then
        if distXY(x.points[1], P) <= model.snapDist then
          matched = true
          if touching(model.net, roadId, whichEnd, rid, 'start') then out[#out + 1] = { roadId = rid, how = 'start', point = x.points[1] } end
        end
        if distXY(x.points[#x.points], P) <= model.snapDist then
          matched = true
          if touching(model.net, roadId, whichEnd, rid, 'end') then out[#out + 1] = { roadId = rid, how = 'end', point = x.points[#x.points] } end
        end
      end
      if not matched then
        local b = base(model, rid)
        local s, d = closestXY(b, P)
        if d <= model.snapDist then out[#out + 1] = { roadId = rid, how = 'pass', point = spline.pointAt(b, s) } end
      end
    end
  end
  return out
end

local function endRuleOf(net, roadId, whichEnd)
  local r = net.roads[roadId]
  return ((whichEnd == 'end') and r.endRule or r.startRule) or 'yield'
end

-- A wanted connector: { from, fromS (nil = lane end), to, toS, rule }. Matched against existing
-- connectors by from lane, to lane and end/mid kind; matches keep their rule and prob. Join points
-- placed by snapping (joinAuto) follow the geometry; a join the user slid by hand stays put.
local function wantKey(from, fromS, to) return from .. '|' .. to .. '|' .. ((fromS == nil) and 'E' or 'M') end

-- Lane ENDS -> lane STARTS, paired innermost-first; extra targets fan out from the last arriving
-- lane, extra arriving lanes merge into the last target. U-turns (opposing directions) are skipped.
-- through: the only two roads here, one goes on into the other: nobody gives way, but a lane too many does
local function pairEnds(want, arr, dep, rule, through)
  if #arr == 0 or #dep == 0 then return end
  if vec.dot(endTangent(arr[1]), spline.tangentAt(dep[1].poly, 0)) < -0.5 then return end
  local nA, nD = #arr, #dep
  local list = {}
  for i = 1, math.min(nA, nD) do list[#list + 1] = { i, i } end
  for j = nA + 1, nD do list[#list + 1] = { nA, j } end
  for i = nD + 1, nA do list[#list + 1] = { i, nD } end
  for _, pr in ipairs(list) do
    local on = through and pr[1] <= nD
    local a, t = arr[pr[1]], dep[pr[2]]
    -- the roads overlap a little: go on from where we are, not back to the start of the next lane
    local s = through and math.min(M.TOUCH - 0.01, (closestXY(t.poly, laneEnd(a)))) or 0
    want[#want + 1] = { a.id, nil, t.id, s, rule or (on and 'rightOfWay' or 'yield'), on }
  end
end

local function nearestLane(group, p)
  local best, bs, bd = nil, nil, math.huge
  for _, l in ipairs(group) do
    local s, d = closestXY(l.poly, p)
    if d < bd then best, bs, bd = l, s, d end
  end
  return best, bs
end

-- Road end meets the middle of road x (T-junction, ring): arriving lanes join x's lanes at the
-- nearest point (never within snapDist of that lane's own end); departing lanes get exits that start
-- EXIT_LEAD m earlier, only on rings or far enough from both ends of x's lane.
local function connectPassing(model, want, arr, dep, rule, x)
  local net, sd = model.net, model.snapDist
  for _, dir in ipairs({ 'fwd', 'back' }) do
    local group = regular(net, x.roadId, dir)
    if #group > 0 then
      for _, a in ipairs(arr) do
        local l, s = nearestLane(group, laneEnd(a))
        local clear = l.poly.closed or distXY(spline.pointAt(l.poly, s), laneEnd(l)) > sd
        if clear and vec.dot(tangentAtS(l, s), endTangent(a)) >= -0.3 then
          want[#want + 1] = { a.id, nil, l.id, s, rule }
        end
      end
      for _, d in ipairs(dep) do
        local l, s = nearestLane(group, d.poly.pts[1])
        local L = l.poly.length
        if vec.dot(tangentAtS(l, s), spline.tangentAt(d.poly, 0)) >= -0.3 then
          local fromS
          if l.poly.closed then fromS = (s - M.EXIT_LEAD) % L
          elseif s > M.EXIT_LEAD + sd and L - s > M.EXIT_LEAD + sd then fromS = s - M.EXIT_LEAD end
          if fromS then want[#want + 1] = { l.id, fromS, d.id, 0, 'yield' } end
        end
      end
    end
  end
end

-- automatic connectors at a road end: from its arriving lane ends, or into its departing lane starts
local function connectorsAtEnd(net, roadId, whichEnd)
  local arr, dep = lanesAt(net, roadId, whichEnd)
  local isArr, isDep = {}, {}
  for _, l in ipairs(arr) do isArr[l.id] = true end
  for _, l in ipairs(dep) do isDep[l.id] = true end
  local out = {}
  for _, cid in ipairs(sortedKeys(net.connectors)) do
    local c = net.connectors[cid]
    if not c.manual then
      local other
      if c.fromS == nil and isArr[c.fromLane] then other = c.toLane
      elseif isDep[c.toLane] and c.toS <= 1 then other = c.fromLane end
      local orid = other and other:match('^([^:]+):')
      if orid and orid ~= roadId then out[#out + 1] = { id = cid, otherRoad = orid } end
    end
  end
  return out
end

-- Re-wire one road end: work out every connector it should have with the roads meeting it, drop
-- automatic ones that are no longer wanted (road moved away, open road closed into a ring, ...),
-- add the missing ones. Connectors made with the Connect lanes tool (manual = true) are kept.
local function ids(lanes)
  local o = {}
  for _, l in ipairs(lanes) do o[#o + 1] = l.id end
  return table.concat(o, ',')
end

local function snapEnd(model, roadId, e)
  local net = model.net
  local road = net.roads[roadId]
  local want = {}
  local arr, dep = lanesAt(net, roadId, e)
  local sig = { ids(arr), ids(dep) }
  local meets = junction(model, roadId, e)
  for _, x in ipairs(meets) do
    if x.how == 'pass' then
      connectPassing(model, want, arr, dep, endRuleOf(net, roadId, e), x)
      sig[#sig + 1] = x.roadId .. ':pass:' .. ids(regular(net, x.roadId, 'fwd')) .. ';' .. ids(regular(net, x.roadId, 'back'))
    else
      local xa, xd = lanesAt(net, x.roadId, x.how)
      -- a rule chosen for the end counts, else straight on
      pairEnds(want, arr, xd, (e == 'end' and road.endRule or e == 'start' and road.startRule) or nil, #meets == 1)
      local xr = net.roads[x.roadId]
      pairEnds(want, xa, dep, (x.how == 'end' and xr.endRule or x.how == 'start' and xr.startRule) or nil, #meets == 1)
      sig[#sig + 1] = x.roadId .. ':' .. x.how .. ':' .. ids(xa) .. ';' .. ids(xd)
    end
  end
  -- Only re-wire (add/remove, which rebalances probabilities) when who meets this end changed;
  -- otherwise just let auto-placed join points follow the geometry.
  sig = table.concat(sig, '|')
  local sigKey = roadId .. '|' .. e
  local rewire = model.endSig[sigKey] ~= sig
  model.endSig[sigKey] = sig
  local sup = suppressed(net)
  local wanted = {}
  for _, w in ipairs(want) do wanted[wantKey(w[1], w[2], w[3])] = true end
  if rewire then
    for _, h in ipairs(connectorsAtEnd(net, roadId, e)) do
      local c = net.connectors[h.id]
      if c and not wanted[wantKey(c.fromLane, c.fromS, c.toLane)] then connectors.remove(net, h.id) end
    end
  end
  local have = {}
  for _, c in pairs(net.connectors) do have[wantKey(c.fromLane, c.fromS, c.toLane)] = c end
  for _, w in ipairs(want) do
    local k = wantKey(w[1], w[2], w[3])
    local c = have[k]
    if not c then
      if rewire and not sup[k] then
        local id = connectors.add(net, w[1], w[2], w[3], w[4], w[5])
        net.connectors[id].joinAuto = true
        net.connectors[id].through = w[6] or nil
        have[k] = net.connectors[id]
      end
    elseif c.joinAuto and not c.manual then
      connectors.slideJoin(net, c.id, w[4])
      if (c.through or nil) ~= (w[6] or nil) then -- a third road came or went; a map from before roads could just go on
        local was = c.through and 'rightOfWay' or 'yield'
        c.through = w[6] or nil
        if c.rule == was and not c.ruleOverride then c.rule = w[5] end
      end
      if w[2] ~= nil then c.fromS = w[2] end
    end
  end
end

-- Connect one end (or both ends, whichEnd=nil) of a road with every road meeting it there.
-- A closed road has no ends: lane-end connectors left from when it was open are removed.
function M.snapEnds(model, roadId, whichEnd)
  local net = model.net
  local road = net.roads[roadId]
  if not road then return end
  if road.closed then
    local prefix = roadId .. ':'
    for _, cid in ipairs(sortedKeys(net.connectors)) do
      local c = net.connectors[cid]
      if c and not c.manual and c.fromS == nil and c.fromLane:sub(1, #prefix) == prefix then
        connectors.remove(net, cid)
      end
    end
  else
    for _, e in ipairs(whichEnd and { whichEnd } or { 'start', 'end' }) do snapEnd(model, roadId, e) end
  end
  M.touch(model)
end

-- every road end of the map by today's rules: near ends apart, touching ends straight on. Connectors made by hand stay.
function M.updateEnds(model)
  local before = 0
  for _ in pairs(model.net.connectors) do before = before + 1 end
  model.endSig = {}
  for _, rid in ipairs(sortedKeys(model.net.roads)) do M.snapEnds(model, rid) end
  local now, on = 0, 0
  for _, c in pairs(model.net.connectors) do now = now + 1; if c.through then on = on + 1 end end
  model.status = string.format('Road ends updated: %d joints straight on, connectors %d -> %d', on, before, now)
  M.touch(model)
end

-- After a road changed (drawn, moved, reshaped, closed, lane counts, reversed): re-wire its own ends
-- and every end of another open road that meets it now or was connected to it before.
-- Makes the result independent of draw order (side road first, ring last, ...).
function M.resnapAround(model, roadId)
  local net = model.net
  if not net.roads[roadId] then return end
  M.snapEnds(model, roadId)
  -- same reach as junction(): end points or centerline of the changed road within snapDist
  local changed, sd = net.roads[roadId], model.snapDist
  local x0, y0, x1, y1 = math.huge, math.huge, -math.huge, -math.huge
  for _, p in ipairs(changed.points) do
    x0, y0, x1, y1 = math.min(x0, p.x), math.min(y0, p.y), math.max(x1, p.x), math.max(y1, p.y)
  end
  local pad = sd + 50 -- the spline may bulge past its control points
  x0, y0, x1, y1 = x0 - pad, y0 - pad, x1 + pad, y1 + pad
  for _, xid in ipairs(sortedKeys(net.roads)) do
    local x = net.roads[xid]
    if xid ~= roadId and not x.closed and #x.points >= 2 then
      for _, e in ipairs({ 'start', 'end' }) do
        local P = endPoint(x, e)
        local touch = P.x >= x0 and P.x <= x1 and P.y >= y0 and P.y <= y1
          and (distXY(changed.points[1], P) <= sd or distXY(changed.points[#changed.points], P) <= sd
            or select(2, closestXY(base(model, roadId), P)) <= sd)
        if not touch then
          for _, h in ipairs(connectorsAtEnd(net, xid, e)) do
            if h.otherRoad == roadId then touch = true end
          end
        end
        if touch then snapEnd(model, xid, e) end
      end
    end
  end
  M.touch(model)
end

-- where the snap highlight goes for a dragged road end (same test as snapEnds), or nil
local function snapTarget(model, roadId, whichEnd)
  local J = junction(model, roadId, whichEnd)
  return J[1] and J[1].point or nil
end

-- ---------------------------------------------------------------- tool input
function M.finish(model)
  if model.tool == 'draw' and model.extend then
    local ex = model.extend
    if #model.draft < 1 then return nil end
    local ok, res = pcall(M.extendRoad, model, ex.roadId, ex.whichEnd, model.draft)
    model.draft, model.extend = {}, nil
    if not ok then model.status = tostring(res):gsub('^.-:%d+: ', ''); M.touch(model); return nil end
    model.selection = { kind = 'road', id = ex.roadId }
    M.touch(model)
    return ex.roadId
  end
  if model.tool ~= 'draw' or #model.draft < 2 then return nil end
  local d = model.defaults
  local id = network.addRoad(model.net, model.draft,
    { lanesFwd = d.lanesFwd, lanesBack = d.lanesBack, laneWidth = d.laneWidth, speedKmh = d.speedKmh })
  model.draft = {}
  M.resnapAround(model, id)
  model.selection = { kind = 'road', id = id }
  M.touch(model)
  return id
end

function M.undoPoint(model)
  if model.tool == 'draw' and #model.draft > 0 then
    model.draft[#model.draft] = nil
    M.touch(model)
  end
end

function M.cancel(model)
  model.draft, model.drag, model.pendingLane, model.pendingConn, model.snapHint = {}, nil, nil, nil, nil
  model.extend, model.pendingJoin = nil, nil
  M.touch(model)
end

local function sideDir(model, roadId, pos)
  local net = model.net
  local r = net.roads[roadId]
  local b = base(model, roadId)
  local s = closestXY(b, pos)
  if r.lanesBack == 0 then return 'fwd', s end
  local q, t = spline.pointAt(b, s), spline.tangentAt(b, math.min(s, b.length - 1e-6))
  local left = (t.x * (pos.y - q.y) - t.y * (pos.x - q.x)) > 0
  local fwdLeft = (net.drivingSide == 'left')
  return (left == fwdLeft) and 'fwd' or 'back', s
end

local function laneOrRoad(hit)
  if not hit then return nil end
  if hit.kind == 'lane' then return hit.roadId end
  if hit.kind == 'road' then return hit.id end
end

-- join an added lane to the lane beside it: out of it where it starts, back into it where it ends. Not at a
-- road end: there it gets the road's own connectors.
M.JOIN_RUN = 20 -- m to change over
local function joinLane(net, laneId, besideId, which) -- which: nil = both ends, 'start' | 'end' in travel direction
  local l, b = network.lane(net, laneId), network.lane(net, besideId)
  local L = network.baseLength(net, l.roadId)
  local fwd = l.dir == 'fwd'
  local from, to = fwd and l.s0 or L - l.s1, fwd and l.s1 or L - l.s0 -- m along the travel direction
  local run = math.min(M.JOIN_RUN, l.poly.length / 3)
  local function make(a, aS, c, cS)
    net.connectors[connectors.add(net, a, aS, c, cS, 'rightOfWay')].manual = true
  end
  if from > M.EXTRA_END_TOL and which ~= 'end' then
    local s = spline.closestS(b.poly, l.poly.pts[1])
    make(besideId, s, laneId, run)
  end
  if L - to > M.EXTRA_END_TOL and which ~= 'start' then
    local s = spline.closestS(b.poly, l.poly.pts[#l.poly.pts])
    make(laneId, nil, besideId, math.min(b.poly.length - 1, s + run))
  end
end

function M.press(model, pos, radius)
  local net = model.net
  model.status = nil
  if model.tool == 'draw' then
    model.draft[#model.draft + 1] = vec.new(pos.x, pos.y, pos.z or 0)
    M.touch(model)
    return
  end
  local hit = M.pick(model, pos, radius)
  if model.tool == 'split' then
    if hit and hit.kind == 'lane' then
      local ok, res = pcall(network.splitLane, net, hit.id)
      if ok then
        M.prune(model)
        model.selection = { kind = 'road', id = res }
      else
        model.status = tostring(res):gsub('^.-:%d+: ', '')
      end
    else
      model.status = 'Click a lane to split it off'
    end
    M.touch(model)
    return
  end
  if model.tool == 'connect' then
    local lane, s = M.pickLane(model, pos)
    local pc = model.pendingConn
    if not lane then
      model.status = 'Click on a lane'
    elseif not pc then
      local fromS = s
      if not lane.poly.closed and distXY(spline.pointAt(lane.poly, s), lane.poly.pts[#lane.poly.pts]) <= model.snapDist then
        fromS = nil
      end
      model.pendingConn = { laneId = lane.id, fromS = fromS, pos = spline.pointAt(lane.poly, fromS or lane.poly.length) }
      model.status = (fromS and 'Exit from the middle of ' or 'From the end of ') .. lane.id .. ': now click the target lane'
    elseif lane.id == pc.laneId then
      model.status = 'Pick a different lane'
    else
      local ok, res = pcall(connectors.add, net, pc.laneId, pc.fromS, lane.id, s, 'yield')
      if ok then
        net.connectors[res].manual = true
        suppressed(net)[wantKey(pc.laneId, pc.fromS, lane.id)] = nil
        model.selection = { kind = 'connector', id = res }
      else
        model.status = tostring(res):gsub('^.-:%d+: ', '')
      end
      model.pendingConn = nil
    end
    M.touch(model)
    return
  end
  if model.tool == 'joinRoads' then
    local pj = model.pendingJoin
    local rid, e = M.pickEnd(model, pos, pj and pj.roadId)
    if not rid then
      model.status = pj and 'Click near the end of another road' or 'Click near the end of a road'
    elseif not pj then
      local P = endPoint(net.roads[rid], e)
      model.pendingJoin = { roadId = rid, whichEnd = e, pos = vec.new(P.x, P.y, P.z) }
      model.status = e .. ' of ' .. rid .. ': now click the end of the road to join it to'
    else
      local id = M.joinRoads(model, pj.roadId, pj.whichEnd, rid, e)
      model.pendingJoin = nil
      if id then model.selection = { kind = 'road', id = id } end
    end
    M.touch(model)
    return
  end
  if model.tool == 'addLane' then
    local rid = laneOrRoad(hit)
    if not rid and hit and hit.kind == 'point' then rid = hit.id end
    if not rid then model.status = 'Click on a road'; M.touch(model); return end
    local dir, s = sideDir(model, rid, pos)
    local pl = model.pendingLane
    if pl and pl.roadId == rid then
      if math.abs(s - pl.s0) < 5 then
        model.status = 'Too short: click farther along the road where the lane ends'
        M.touch(model)
        return
      end
      local L = network.baseLength(net, rid)
      local function toEnd(x) if x < 8 then return 0 elseif x > L - 8 then return L end return x end
      local s0, s1 = toEnd(pl.s0), toEnd(s)
      local side, note = pl.side, ''
      local index = network.freeIndex(net, pl.laneId, side, s0, s1)
      if not index then
        side, note = side == 'left' and 'right' or 'left', ': the oncoming lane is on the other side'
        index = network.freeIndex(net, pl.laneId, side, s0, s1)
      end
      local ok, res = pcall(network.addLane, net, rid, pl.dir, s0, s1, index)
      if ok then
        local mid = network.lane(net, res).poly.length / 2
        local left, right = network.adjacentLanes(net, res, mid)
        joinLane(net, res, side == 'left' and right or left)
        model.selection = { kind = 'lane', id = res }
        M.resnapAround(model, rid)
        model.status = 'Lane added on the ' .. side .. note
      else
        model.status = tostring(res):gsub('^.-:%d+: ', '')
      end
      model.pendingLane = nil
    elseif pl then
      model.status = 'That is another road: click the same road, or Cancel'
    else
      local lane, ls = M.pickLane(model, pos)
      if not (lane and lane.roadId == rid) then -- just beside the road: its nearest lane
        local best = math.huge
        for _, lid in ipairs(network.lanes(net, rid)) do
          local x = network.lane(net, lid)
          local xs, xd = closestXY(x.poly, pos)
          if x.dir == dir and xd < best then lane, ls, best = x, xs, xd end
        end
      end
      local q, t = spline.pointAt(lane.poly, ls), tangentAtS(lane, ls)
      local side = t.x * (pos.y - q.y) - t.y * (pos.x - q.x) > 0 and 'left' or 'right'
      local index = network.freeIndex(net, lane.id, side, s, s)
      if not index then index = network.freeIndex(net, lane.id, side == 'left' and 'right' or 'left', s, s) end
      -- shown where the lane will be
      local off = (index - lane.index) * lane.width * (net.drivingSide == 'left' and 1 or -1)
      model.pendingLane = { roadId = rid, laneId = lane.id, side = side, s0 = s, dir = lane.dir,
        pos = vec.new(q.x - t.y * off, q.y + t.x * off, q.z) }
      model.status = 'New lane on the ' .. side .. ' of this lane: now click where it ends'
    end
    M.touch(model)
    return
  end
  if model.tool == 'reshape' then
    if hit and hit.kind == 'point' then
      model.selection = hit
      model.drag = { kind = 'point', roadId = hit.id, index = hit.index }
    else
      local rid = laneOrRoad(hit)
      if rid then
        local idx = M.insertPoint(model, rid, pos)
        model.selection = { kind = 'point', id = rid, index = idx }
        model.drag = { kind = 'point', roadId = rid, index = idx }
      else
        model.selection = nil
        model.status = 'Click a road to add a point, drag a point to move it'
      end
    end
    M.touch(model)
    return
  end
  -- select
  if not hit then model.selection = nil; M.touch(model); return end
  if hit.kind == 'point' then
    model.selection = hit
    model.drag = { kind = 'point', roadId = hit.id, index = hit.index }
  elseif hit.kind == 'joinHandle' then
    model.selection = hit
    model.drag = { kind = 'joinHandle', connId = hit.id }
  elseif hit.kind == 'ctrlPoint' then
    model.selection = hit
    model.drag = { kind = 'ctrlPoint', connId = hit.id, index = hit.index }
  elseif hit.kind == 'connector' then
    local cur = model.selection
    if cur and (cur.kind == 'connector' or cur.kind == 'joinHandle' or cur.kind == 'ctrlPoint') and cur.id == hit.id then
      -- clicking the selected connector again shapes it: add a control point and drag it
      local idx = connectors.addCtrl(net, hit.id, pos)
      model.selection = { kind = 'ctrlPoint', id = hit.id, index = idx }
      model.drag = { kind = 'ctrlPoint', connId = hit.id, index = idx }
    else
      model.selection = hit
    end
  else
    -- clicking the selected road again cycles: road -> lane -> section -> road
    local rid = laneOrRoad(hit)
    local cur = model.selection
    local curRoad = cur and (cur.kind == 'road' or cur.kind == 'section' or cur.kind == 'lane') and M.selectedRoad(model)
    if curRoad == rid and cur.kind == 'road' and hit.kind == 'lane' then
      model.selection = { kind = 'lane', id = hit.id }
    elseif curRoad == rid and (cur.kind == 'road' or cur.kind == 'lane') then
      local s = closestXY(base(model, rid), pos)
      model.selection = { kind = 'section', id = rid, index = M.sectionAt(model, rid, s) }
    else
      model.selection = { kind = 'road', id = rid }
    end
  end
  M.touch(model)
end

function M.drag(model, pos)
  local d = model.drag
  if not d then return end
  local net = model.net
  if d.kind == 'point' then
    local r = net.roads[d.roadId]
    if not r then model.drag = nil; return end
    local pts = {}
    for i, p in ipairs(r.points) do pts[i] = p end
    pts[d.index] = vec.new(pos.x, pos.y, pos.z or 0)
    network.updateRoad(net, d.roadId, { points = pts })
    local isEnd = not r.closed and (d.index == 1 or d.index == #r.points)
    model.snapHint = isEnd and snapTarget(model, d.roadId, d.index == 1 and 'start' or 'end') or nil
  elseif d.kind == 'joinHandle' then
    local c = net.connectors[d.connId]
    if not c then model.drag = nil; return end
    local tl = network.lane(net, c.toLane)
    if tl then connectors.slideJoin(net, d.connId, (spline.closestS(tl.poly, vec.new(pos.x, pos.y, pos.z or 0)))) end
    c.joinAuto = nil -- placed by hand now: re-snapping keeps it
  elseif d.kind == 'ctrlPoint' then
    local c = net.connectors[d.connId]
    if not (c and c.ctrl and c.ctrl[d.index]) then model.drag = nil; return end
    connectors.moveCtrl(net, d.connId, d.index, pos)
  end
  d.moved = true
  M.touch(model)
end

function M.release(model)
  local d = model.drag
  model.drag, model.snapHint = nil, nil
  if d and d.kind == 'point' and model.net.roads[d.roadId] then M.resnapAround(model, d.roadId) end
  M.touch(model)
end

-- ---------------------------------------------------------------- edits
function M.deleteSelection(model)
  local s = model.selection
  if not s then return false end
  local net = model.net
  if s.kind == 'ctrlPoint' and net.connectors[s.id] then
    connectors.removeCtrl(net, s.id, s.index)
    model.selection = { kind = 'connector', id = s.id }
    M.touch(model)
    return true
  elseif (s.kind == 'connector' or s.kind == 'joinHandle') and net.connectors[s.id] then
    local c = net.connectors[s.id]
    if not c.manual then suppressed(net)[wantKey(c.fromLane, c.fromS, c.toLane)] = true end
    connectors.remove(net, s.id)
  elseif s.kind == 'road' and net.roads[s.id] then
    -- connectors.remove rebalances the groups the road's connectors leave behind
    local prefix = s.id .. ':'
    for _, cid in ipairs(sortedKeys(net.connectors)) do
      local c = net.connectors[cid]
      if c and (c.fromLane:sub(1, #prefix) == prefix or c.toLane:sub(1, #prefix) == prefix) then
        connectors.remove(net, cid)
      end
    end
    network.removeRoad(net, s.id)
  elseif s.kind == 'point' and net.roads[s.id] then
    local r = net.roads[s.id]
    if #r.points <= (r.closed and 3 or 2) then model.status = 'A road needs more points'; M.touch(model); return false end
    local pts = {}
    for i, p in ipairs(r.points) do if i ~= s.index then pts[#pts + 1] = p end end
    local secs = {}
    for _, sec in ipairs(r.sectionSpeeds or {}) do
      if sec.fromIdx ~= s.index and sec.toIdx ~= s.index then
        secs[#secs + 1] = { fromIdx = sec.fromIdx > s.index and sec.fromIdx - 1 or sec.fromIdx,
          toIdx = sec.toIdx > s.index and sec.toIdx - 1 or sec.toIdx, speedKmh = sec.speedKmh }
      end
    end
    network.updateRoad(net, s.id, { points = pts, sectionSpeeds = secs })
    M.prune(model)
    M.resnapAround(model, s.id)
  elseif s.kind == 'lane' then
    local l = network.lane(net, s.id)
    if not (l and l.extra) then model.status = 'Change the lane count on the road instead'; M.touch(model); return false end
    local r = net.roads[l.roadId]
    local keep = {}
    for _, e in ipairs(r.extraLanes) do if e.id ~= s.id then keep[#keep + 1] = e end end
    network.updateRoad(net, l.roadId, { extraLanes = keep })
  elseif s.kind == 'section' then
    M.setSectionSpeed(model, s.id, s.index, nil)
  else
    return false
  end
  M.prune(model)
  model.selection = nil
  M.touch(model)
  return true
end

-- ---------------------------------------------------------------- reshaping and extending roads
-- Insert a control point into the road at pos, between the two points whose segment is closest.
-- Returns its index. Section speeds keep covering the same points.
function M.insertPoint(model, roadId, pos)
  local net = model.net
  local r = net.roads[roadId]
  if not r then error('no such road ' .. tostring(roadId)) end
  local n = #r.points
  local bestI, bestD = 1, math.huge
  local last = r.closed and n or n - 1
  for i = 1, last do
    local a, b = r.points[i], r.points[i % n + 1]
    local abx, aby = b.x - a.x, b.y - a.y
    local l2 = abx * abx + aby * aby
    local f = l2 > 1e-12 and math.max(0, math.min(1, ((pos.x - a.x) * abx + (pos.y - a.y) * aby) / l2)) or 0
    local dx, dy = pos.x - (a.x + abx * f), pos.y - (a.y + aby * f)
    local d = dx * dx + dy * dy
    if d < bestD then bestI, bestD = i, d end
  end
  local idx = bestI + 1
  local pts = {}
  for i, p in ipairs(r.points) do
    pts[#pts + 1] = p
    if i == bestI then pts[#pts + 1] = vec.new(pos.x, pos.y, pos.z or p.z) end
  end
  local secs = {}
  for _, sec in ipairs(r.sectionSpeeds or {}) do
    secs[#secs + 1] = { fromIdx = sec.fromIdx >= idx and sec.fromIdx + 1 or sec.fromIdx,
      toIdx = sec.toIdx >= idx and sec.toIdx + 1 or sec.toIdx, speedKmh = sec.speedKmh }
  end
  network.updateRoad(net, roadId, { points = pts, sectionSpeeds = secs })
  M.touch(model)
  return idx
end

-- Draw tool continues roadId from one end: clicks add points, Finish drawing appends them.
function M.startExtend(model, roadId, whichEnd)
  local r = model.net.roads[roadId]
  if not r or r.closed then
    model.status = 'A closed road (ring) has no end to extend'
    M.touch(model)
    return false
  end
  M.setTool(model, 'draw')
  model.extend = { roadId = roadId, whichEnd = whichEnd }
  model.selection = { kind = 'road', id = roadId }
  model.status = 'Extending ' .. roadId .. ' from its ' .. whichEnd .. ': click new points, then Finish drawing'
  M.touch(model)
  return true
end

-- the end point the extension starts from (for drawing the draft), or nil
function M.extendAnchor(model)
  local ex = model.extend
  local r = ex and model.net.roads[ex.roadId]
  if not r then return nil end
  return endPoint(r, ex.whichEnd)
end

-- Add points to one end of an open road. Everything measured along the road keeps its place:
-- lane positions counted from the extended end (fwd lanes from the start, back lanes from the
-- end) shift by that lane's added length; extra lanes, no-lane-change ranges and section
-- indices shift when the start moves. Automatic connectors at the extended end are rebuilt;
-- manual ones that left from the old lane end keep leaving from that spot.
function M.extendRoad(model, roadId, whichEnd, newPts)
  local net = model.net
  local r = net.roads[roadId]
  if not r then error('no such road ' .. tostring(roadId)) end
  if r.closed then error('a closed road has no end to extend') end
  if #newPts < 1 then error('no points to add') end
  local atStart = whichEnd == 'start'
  local shiftDir = atStart and 'fwd' or 'back'  -- lanes whose s starts at the extended end
  local endDir = atStart and 'back' or 'fwd'    -- lanes that END at the extended end
  local prefix = roadId .. ':'
  local oldLen, oldDir = {}, {}
  for _, lid in ipairs(network.lanes(net, roadId)) do
    local l = network.lane(net, lid)
    if l then oldLen[lid], oldDir[lid] = l.poly.length, (not l.extra) and l.dir or nil end
  end
  local oldBase = network.baseLength(net, roadId)
  -- automatic connectors at the extended end: removed, re-made by snapping at the new end
  for _, cid in ipairs(sortedKeys(net.connectors)) do
    local c = net.connectors[cid]
    if c and not c.manual then
      local fromEnd = c.fromS == nil and oldDir[c.fromLane] == endDir
      local intoStart = oldDir[c.toLane] == shiftDir and c.toS <= 1
      if fromEnd or intoStart then connectors.remove(net, cid) end
    end
  end
  local pts, k = {}, #newPts
  if atStart then
    for i = k, 1, -1 do pts[#pts + 1] = newPts[i] end
    for _, p in ipairs(r.points) do pts[#pts + 1] = p end
  else
    for _, p in ipairs(r.points) do pts[#pts + 1] = p end
    for _, p in ipairs(newPts) do pts[#pts + 1] = p end
  end
  local secs = {}
  for _, sec in ipairs(r.sectionSpeeds or {}) do
    local d = atStart and k or 0
    secs[#secs + 1] = { fromIdx = sec.fromIdx + d, toIdx = sec.toIdx + d, speedKmh = sec.speedKmh }
  end
  network.updateRoad(net, roadId, { points = pts, sectionSpeeds = secs })
  local dBase = network.baseLength(net, roadId) - oldBase
  if atStart then
    local extra = {}
    for _, e in ipairs(r.extraLanes or {}) do
      local c = {}
      for kk, v in pairs(e) do c[kk] = v end
      c.s0, c.s1 = e.s0 + dBase, e.s1 + dBase
      extra[#extra + 1] = c
    end
    local nlc = {}
    for _, z in ipairs(r.noLaneChange or {}) do nlc[#nlc + 1] = { s0 = z.s0 + dBase, s1 = z.s1 + dBase } end
    network.updateRoad(net, roadId, { extraLanes = extra, noLaneChange = nlc })
  end
  local function delta(lid)
    local l = network.lane(net, lid)
    return l and oldLen[lid] and (l.poly.length - oldLen[lid]) or 0
  end
  for _, cid in ipairs(sortedKeys(net.connectors)) do
    local c = net.connectors[cid]
    if c.fromLane:sub(1, #prefix) == prefix then
      if c.fromS ~= nil and oldDir[c.fromLane] == shiftDir then c.fromS = c.fromS + delta(c.fromLane)
      elseif c.fromS == nil and oldDir[c.fromLane] == endDir then c.fromS = oldLen[c.fromLane] end
    end
    if c.toLane:sub(1, #prefix) == prefix and oldDir[c.toLane] == shiftDir then
      c.toS = c.toS + delta(c.toLane)
    end
  end
  M.prune(model)
  M.resnapAround(model, roadId)
  M.touch(model)
  return roadId
end

local RESNAP_FIELDS = { points = true, closed = true, lanesFwd = true, lanesBack = true, laneWidth = true }

function M.setRoad(model, roadId, fields)
  if (fields.lanesBack or 0) > 0 then
    for _, e in ipairs(model.net.roads[roadId].extraLanes or {}) do
      if e.side == 'inner' then
        model.status = 'Delete the lane added on the inside first: the lanes back would lie on top of it'
        M.touch(model)
        return
      end
    end
  end
  network.updateRoad(model.net, roadId, fields)
  M.prune(model)
  for k in pairs(fields) do
    if RESNAP_FIELDS[k] then M.resnapAround(model, roadId); break end
  end
  M.touch(model)
end

function M.reverseRoad(model, roadId)
  local net = model.net
  if net.roads[roadId] and net.roads[roadId].lanesBack > 0 then
    local function swap(id)
      local k, i = id:match('^' .. roadId:gsub('%p', '%%%0') .. ':([fb])(%d+)$')
      if not k then return id end
      return roadId .. ':' .. (k == 'f' and 'b' or 'f') .. i
    end
    local sup, out = suppressed(net), {}
    for k in pairs(sup) do
      local from, to, kind = k:match('^(.-)|(.-)|([EM])$')
      if from then out[swap(from) .. '|' .. swap(to) .. '|' .. kind] = true end
    end
    net.suppressed = out
  end
  -- one-way: the joins of added lanes are made again for the new direction
  local r, joins = net.roads[roadId], {}
  if r and r.lanesBack == 0 then
    for cid, c in pairs(net.connectors) do
      local a, b = network.lane(net, c.fromLane), network.lane(net, c.toLane)
      if a and b and a.roadId == roadId and b.roadId == roadId and (a.extra or b.extra) then
        local ex, beside = a.extra and a or b, a.extra and b or a
        joins[ex.id] = beside.extra and beside.id or roadId .. ':f' .. (r.lanesFwd + 1 - beside.index)
        net.connectors[cid] = nil
      end
    end
  end
  network.reverseRoad(net, roadId)
  for ex, beside in pairs(joins) do joinLane(net, ex, beside) end
  M.resnapAround(model, roadId)
  M.touch(model)
end

-- the road end meant by a click: the nearest one within END_REACH, else the nearer end of the road clicked
M.END_REACH = 15 -- m
function M.pickEnd(model, pos, notRoad)
  local net = model.net
  local best, bestE, bestD = nil, nil, M.END_REACH
  for _, rid in ipairs(sortedKeys(net.roads)) do
    local r = net.roads[rid]
    if rid ~= notRoad and not r.closed and #r.points >= 2 then
      for _, e in ipairs({ 'start', 'end' }) do
        local d = distXY(endPoint(r, e), pos)
        if d < bestD then best, bestE, bestD = rid, e, d end
      end
    end
  end
  if best then return best, bestE end
  local lane = M.pickLane(model, pos)
  local r = lane and lane.roadId ~= notRoad and net.roads[lane.roadId]
  if not r or r.closed then return nil end
  return lane.roadId, distXY(r.points[1], pos) < distXY(r.points[#r.points], pos) and 'start' or 'end'
end

-- Join two open roads at the given ends into one, which keeps the first one's id, direction and width.
-- Everything keeps its place in the world. Where one has more lanes, the others become added lanes on that
-- part, joined with right of way. Returns the road id, or nil (model.status says why).
function M.joinRoads(model, idA, endA, idB, endB)
  local net = model.net
  local A, B = net.roads[idA], net.roads[idB]
  local function no(why) model.status = why; M.touch(model); return nil end
  if not A or not B then return no('No such road') end
  if idA == idB then return no('Those are ends of the same road: use its Closed setting for a ring') end
  if A.closed or B.closed then return no('A closed road (ring) has no end to join') end
  local oneA, oneB = A.lanesBack == 0, B.lanesBack == 0
  if oneA ~= oneB then return no('One road is one-way and the other two-way: give both the same first') end
  if endA == endB then
    if oneA then return no('These one-way roads drive towards or away from each other: reverse one first') end
    M.reverseRoad(model, idB)
  end
  local atEnd = endA == 'end' -- B goes on after A, else before it

  -- lanes of both, in the world
  local lanes, conns = {}, {}
  local function P(p) return vec.new(p.x, p.y, p.z) end
  local function take(rid, mine)
    local r, joint = net.roads[rid], (mine == atEnd) and 'end' or 'start' -- its end at the joint
    local L = network.baseLength(net, rid)
    for _, lid in ipairs(network.lanes(net, rid)) do
      local l = network.lane(net, lid)
      lanes[lid] = { id = lid, dir = l.dir, index = l.index, extra = l.extra, mine = mine, len = l.poly.length,
        s0 = l.s0, s1 = l.s1, touches = joint == 'end' and l.s1 >= L - M.EXTRA_END_TOL or joint == 'start' and l.s0 <= M.EXTRA_END_TOL,
        arrives = (l.dir == 'fwd') == (joint == 'end'),
        p0 = P(spline.pointAt(base(model, rid), l.s0)), p1 = P(spline.pointAt(base(model, rid), l.s1)) }
    end
    local z = {}
    for _, n in ipairs(r.noLaneChange or {}) do
      z[#z + 1] = { P(spline.pointAt(base(model, rid), n.s0)), P(spline.pointAt(base(model, rid), n.s1)) }
    end
    return z
  end
  local zones = take(idA, true)
  for _, z in ipairs(take(idB, false)) do zones[#zones + 1] = z end

  -- connectors: those between the two roads at the joint go, the rest remember their world position
  local drop = {}
  for _, cid in ipairs(sortedKeys(net.connectors)) do
    local c = net.connectors[cid]
    local f, t = lanes[c.fromLane], lanes[c.toLane]
    local leaves = f and f.touches and f.arrives and (c.fromS == nil or c.fromS >= f.len - 1)
    if leaves and t and t.touches and not t.arrives and f.mine ~= t.mine and c.toS <= 1 then drop[#drop + 1] = cid
    elseif f or t then
      conns[cid] = { prob = c.prob,
        from = f and (c.fromS or leaves) and P(spline.pointAt(network.lane(net, c.fromLane).poly, c.fromS or f.len)) or nil,
        to = t and P(spline.pointAt(network.lane(net, c.toLane).poly, c.toS)) or nil }
    end
  end
  for _, cid in ipairs(drop) do connectors.remove(net, cid) end
  for cid, k in pairs(conns) do net.connectors[cid].prob = k.prob end -- what went to the other road now drives on

  -- points: two ends that (nearly) touch become one point
  local first, second = atEnd and A or B, atEnd and B or A
  local pts, e1, e2 = {}, first.points[#first.points], second.points[1]
  for _, p in ipairs(first.points) do pts[#pts + 1] = P(p) end
  local off = #pts
  if vec.dist(e1, e2) < 4 then pts[#pts] = vec.lerp(e1, e2, 0.5); off = off - 1 end
  for i, p in ipairs(second.points) do if i > 1 or off == #pts then pts[off + i] = P(p) end end
  local secs = {}
  for _, h in ipairs({ { first, 0 }, { second, off } }) do
    local r, d = h[1], h[2]
    for _, x in ipairs(r.sectionSpeeds or {}) do secs[#secs + 1] = { fromIdx = x.fromIdx + d, toIdx = x.toIdx + d, speedKmh = x.speedKmh } end
    if r.speedKmh ~= A.speedKmh then
      for i = 1, #r.points - 1 do secs[#secs + 1] = { fromIdx = i + d, toIdx = i + d + 1, speedKmh = r.speedKmh } end
    end
  end
  local nF, nB = math.min(A.lanesFwd, B.lanesFwd), math.min(A.lanesBack, B.lanesBack)
  local startRule, endRule = first.startRule, second.endRule
  net.roads[idB] = nil
  network.updateRoad(net, idA, { points = pts, sectionSpeeds = secs, lanesFwd = nF, lanesBack = nB, extraLanes = {}, noLaneChange = {} })
  A.startRule, A.endRule = startRule, endRule
  local b, L = base(model, idA), network.baseLength(net, idA)
  local function along(p) return (closestXY(b, p)) end
  for _, z in ipairs(zones) do A.noLaneChange[#A.noLaneChange + 1] = { s0 = along(z[1]), s1 = along(z[2]) } end

  -- lanes: the ones both have stay regular, the others are added lanes; two that meet at the joint become one
  local map, more = {}, {}
  for _, lid in ipairs(sortedKeys(lanes)) do
    local l = lanes[lid]
    if l.index >= 1 and l.index <= (l.dir == 'fwd' and nF or nB) then map[lid] = idA .. (l.dir == 'fwd' and ':f' or ':b') .. l.index
    else more[#more + 1] = l end
  end
  local meet, todo = {}, {}
  for _, l in ipairs(more) do
    local s0, s1 = along(l.p0), along(l.p1)
    if s0 <= M.EXTRA_END_TOL then s0 = 0 end
    if s1 >= L - M.EXTRA_END_TOL then s1 = L end
    local key = l.dir .. l.index
    local o = l.touches and meet[key]
    if o and o.mine ~= l.mine then
      o.s0, o.s1, o.both = math.min(o.s0, s0), math.max(o.s1, s1), true
      o.ids[#o.ids + 1] = l.id
    else
      o = { dir = l.dir, index = l.index, s0 = s0, s1 = s1, mine = l.mine, ids = { l.id }, touches = l.touches, arrives = l.arrives }
      todo[#todo + 1] = o
      if l.touches then meet[key] = o end
    end
  end
  for _, o in ipairs(todo) do
    o.id = network.addLane(net, idA, o.dir, o.s0, o.s1, o.index)
    for _, lid in ipairs(o.ids) do map[lid] = o.id end
  end

  for cid, k in pairs(conns) do
    local c = net.connectors[cid]
    c.fromLane, c.toLane = map[c.fromLane] or c.fromLane, map[c.toLane] or c.toLane
    if k.from then
      local l = network.lane(net, c.fromLane)
      local s = closestXY(l.poly, k.from)
      c.fromS = s < l.poly.length - 0.5 and s or nil
    end
    if k.to then c.toS = (closestXY(network.lane(net, c.toLane).poly, k.to)) end
  end
  local sup, out = suppressed(net), {}
  for k in pairs(sup) do
    local from, to, kind = k:match('^(.-)|(.-)|([EM])$')
    if from then out[(map[from] or from) .. '|' .. (map[to] or to) .. '|' .. kind] = true end
  end
  net.suppressed = out
  local added = 0
  for _, o in ipairs(todo) do
    if o.touches and not o.both then
      added = added + 1
      local l = network.lane(net, o.id)
      local left, right = network.adjacentLanes(net, o.id, l.poly.length / 2)
      for _, n in ipairs({ left or false, right or false }) do
        local x = n and network.lane(net, n)
        if x and (o.index < 1 and x.index > o.index or o.index >= 1 and x.index < o.index) then
          joinLane(net, o.id, n, o.arrives and 'end' or 'start')
        end
      end
    end
  end
  M.prune(model)
  M.resnapAround(model, idA)
  model.status = 'Joined into one road' .. (added > 0 and ' (' .. added .. ' lane(s) only one of them had stay on that part)' or '')
  M.touch(model)
  return idA
end

-- Cut an open road (and every lane on it) in two at one of its points. The first part keeps the id, the second is a new
-- road; both keep lanes, speeds, rules and connectors, and traffic drives on across the cut with right of way.
-- Returns the new road's id, or nil (model.status says why).
function M.splitRoad(model, roadId, index)
  local net = model.net
  local A = net.roads[roadId]
  local function no(why) model.status = why; M.touch(model); return nil end
  if not A then return no('No such road') end
  if A.closed then return no('A closed road (ring) can not be split: untick Closed loop first') end
  local n = #A.points
  if not index or index <= 1 or index >= n then return no('Select a point between the two ends of the road') end
  local L = network.baseLength(net, roadId)
  local cut = closestXY(base(model, roadId), A.points[index])

  -- every lane: which part each end lies on; connectors remember their place in the world
  local lanes, conns = {}, {}
  for _, lid in ipairs(network.lanes(net, roadId)) do
    local l = network.lane(net, lid)
    lanes[lid] = { dir = l.dir, index = l.index, extra = l.extra, s0 = l.s0, s1 = l.s1, len = l.poly.length }
  end
  local function part(l, s) -- s on the lane -> 1 | 2
    local f = s / l.len
    if l.dir == 'back' then f = 1 - f end
    return l.s0 + (l.s1 - l.s0) * f < cut and 1 or 2
  end
  for cid, c in pairs(net.connectors) do
    local f, t = lanes[c.fromLane], lanes[c.toLane]
    if f or t then
      conns[cid] = { fp = f and part(f, c.fromS or f.len), tp = t and part(t, c.toS),
        from = f and c.fromS and spline.pointAt(network.lane(net, c.fromLane).poly, c.fromS),
        to = t and spline.pointAt(network.lane(net, c.toLane).poly, c.toS) }
    end
  end

  local pts = { {}, {} }
  for i, p in ipairs(A.points) do
    if i <= index then pts[1][#pts[1] + 1] = p end
    if i >= index then pts[2][#pts[2] + 1] = p end
  end
  local secs = { {}, {} }
  for _, x in ipairs(A.sectionSpeeds or {}) do
    local a, b = math.min(x.fromIdx, x.toIdx), math.max(x.fromIdx, x.toIdx)
    if a < index then secs[1][#secs[1] + 1] = { fromIdx = a, toIdx = math.min(b, index), speedKmh = x.speedKmh } end
    if b > index then secs[2][#secs[2] + 1] = { fromIdx = math.max(a, index) - index + 1, toIdx = b - index + 1, speedKmh = x.speedKmh } end
  end
  local zones, extras, endRule = A.noLaneChange or {}, A.extraLanes, A.endRule
  local idB = network.addRoad(net, pts[2], { lanesFwd = A.lanesFwd, lanesBack = A.lanesBack, laneWidth = A.laneWidth, speedKmh = A.speedKmh })
  local B = net.roads[idB]
  network.updateRoad(net, roadId, { points = pts[1], sectionSpeeds = secs[1], extraLanes = {}, noLaneChange = {} })
  network.updateRoad(net, idB, { sectionSpeeds = secs[2] })
  A.endRule, B.endRule = nil, endRule
  -- the curve bends a little differently now: scale places along the road to the new lengths
  local k = { network.baseLength(net, roadId) / cut, network.baseLength(net, idB) / (L - cut) }
  local function pieces(s0, s1, least) -- { part, from, to } on the new roads
    local out = {}
    if math.min(s1, cut) - s0 > least then out[1] = { 1, s0 * k[1], math.min(s1, cut) * k[1] } end
    if s1 - math.max(s0, cut) > least then out[#out + 1] = { 2, (math.max(s0, cut) - cut) * k[2], (s1 - cut) * k[2] } end
    return out
  end
  local rid = { roadId, idB }
  for _, z in ipairs(zones) do
    for _, p in ipairs(pieces(z.s0, z.s1, 0.5)) do local r = net.roads[rid[p[1]]]; r.noLaneChange[#r.noLaneChange + 1] = { s0 = p[2], s1 = p[3] } end
  end

  local map = {} -- old lane id -> { [part] = new lane id }
  for lid, l in pairs(lanes) do
    if not l.extra then
      local s = (l.dir == 'fwd' and ':f' or ':b') .. l.index
      map[lid] = { roadId .. s, idB .. s }
    end
  end
  for _, e in ipairs(extras) do
    local l = lanes[e.id]
    map[e.id] = {}
    for _, p in ipairs(pieces(l.s0, l.s1, M.EXTRA_END_TOL)) do map[e.id][p[1]] = network.addLane(net, rid[p[1]], l.dir, p[2], p[3], l.index) end
  end
  local function newLane(lid, p) local m = map[lid]; return m and (m[p] or m[3 - p]) or lid end
  for cid, w in pairs(conns) do
    local c = net.connectors[cid]
    c.fromLane, c.toLane = newLane(c.fromLane, w.fp), newLane(c.toLane, w.tp)
    if w.from then c.fromS = (closestXY(network.lane(net, c.fromLane).poly, w.from)) end
    if w.to then c.toS = (closestXY(network.lane(net, c.toLane).poly, w.to)) end
  end
  local sup, out = suppressed(net), {}
  for key in pairs(sup) do
    local from, to, kind = key:match('^(.-)|(.-)|([EM])$')
    if from then
      local f, t = map[from] or { from }, map[to] or { to }
      for _, a in pairs(f) do for _, b in pairs(t) do
        local own = map[from] and map[to] -- a turn forbidden from this road to itself says nothing about the cut
        if not own or a:match('^[^:]+') == b:match('^[^:]+') then out[a .. '|' .. b .. '|' .. kind] = true end
      end end
    end
  end
  net.suppressed = out
  for _, lid in ipairs(sortedKeys(lanes)) do -- drive on across the cut
    local a, b = map[lid][1], map[lid][2]
    if lanes[lid].dir == 'back' then a, b = b, a end
    if a and b then connectors.add(net, a, nil, b, 0, 'rightOfWay') end
  end
  M.prune(model)
  M.resnapAround(model, roadId)
  M.resnapAround(model, idB)
  model.selection = { kind = 'road', id = idB }
  model.status = 'Split in two: ' .. roadId .. ' and ' .. idB
  M.touch(model)
  return idB
end

function M.setEndRule(model, roadId, whichEnd, rule)
  connectors.setRoadEndRule(model.net, roadId, whichEnd, rule)
  M.touch(model)
end

-- the rule buttons: 'equal' is a rule of the whole junction, so every connector that crosses or meets this one
-- (and those that cross them) gets it too, except where lights decide. Other rules: this connector only.
M.JUNCTION_REACH = 40 -- m
function M.setJunctionRule(model, connId, rule)
  local net = model.net
  connectors.setRule(net, connId, rule)
  if rule == 'equal' then
    local index, links = M.conflictIndex(model), net.lights and net.lights.links or {}
    local at = connectors.geometry(net, connId).pts[1]
    local queue, seen, n = { connId }, { [connId] = true }, 1
    while #queue > 0 do
      local id = table.remove(queue)
      for _, e in ipairs(index[id] or {}) do
        local o = e.otherKind == 'conn' and not seen[e.otherId] and not links[e.otherId] and net.connectors[e.otherId]
        if o and distXY(connectors.geometry(net, o.id).pts[1], at) <= M.JUNCTION_REACH
            and network.lane(net, o.fromLane).roadId ~= network.lane(net, o.toLane).roadId then
          seen[o.id] = true
          queue[#queue + 1] = o.id
          connectors.setRule(net, o.id, 'equal')
          n = n + 1
        end
      end
    end
    model.status = n == 1 and 'Equal junction' or ('Equal junction: ' .. n .. ' connectors set')
  end
  M.touch(model)
end

function M.setConnRule(model, connId, rule)
  connectors.setRule(model.net, connId, rule)
  M.touch(model)
end

-- Like connectors.setProb, but in an end group of 3+ the previously edited connector (a different
-- one than this) keeps its value when possible, so 60 then 25 gives 60/25/15 instead of re-scaling
-- the 60. Repeated calls for the same connector (slider frames) keep locking that same one.
function M.setProb(model, connId, p)
  local net = model.net
  local c = net.connectors[connId]
  if not c then return end
  p = math.max(0, math.min(100, p or 0))
  local ids, isEnd = connectors.group(net, connId)
  local key = c.fromLane .. '|' .. (c.fromS and string.format('%.1f', c.fromS) or 'end')
  local ge = model.probEdit[key] or {}
  model.probEdit[key] = ge
  local last
  if ge.last == connId then last = ge.prev else last = ge.last; ge.prev, ge.last = ge.last, connId end
  local inGroup = false
  for _, id in ipairs(ids) do if id == last then inGroup = true end end
  local done = false
  if isEnd and #ids >= 3 and inGroup and last ~= connId then
    local rest = 100 - p - net.connectors[last].prob
    if rest >= -1e-9 then
      rest = math.max(0, rest)
      local others, sum = {}, 0
      for _, id in ipairs(ids) do
        if id ~= connId and id ~= last then others[#others + 1] = id; sum = sum + net.connectors[id].prob end
      end
      for _, id in ipairs(others) do
        local o = net.connectors[id]
        if sum > 1e-6 then o.prob = o.prob / sum * rest else o.prob = rest / #others end
      end
      c.prob = p
      done = true
    end
  end
  if not done then connectors.setProb(net, connId, p) end
  M.touch(model, 'prob')
end

-- Yield-vs-yield crossings of a connector: { {otherId, mustYield, kind}, ... }
-- conflict index of the current network (rebuilt when geometry or rules change)
function M.conflictIndex(model)
  return memo(model, 'conflicts', 'geoRev', function() return conflicts.build(model.net) end)
end

-- connectors whose pairwise priority the user can set (swap / yield priority): no main road
local PARTNER_RULES = { yield = true, stop = true, equal = true }

function M.yieldPriority(model, connId)
  local c = model.net.connectors[connId]
  return c and c.yieldPriority or 0
end

function M.stepYieldPriority(model, connId, delta)
  connectors.setYieldPriority(model.net, connId, M.yieldPriority(model, connId) + delta)
  M.touch(model)
end

function M.yieldPartners(model, connId)
  local net = model.net
  local c = net.connectors[connId]
  if not c or not PARTNER_RULES[c.rule] then return {} end
  local index = M.conflictIndex(model)
  local out, seen = {}, {}
  for _, e in ipairs(index[connId] or {}) do
    local o = e.otherKind == 'conn' and net.connectors[e.otherId]
    if o and PARTNER_RULES[o.rule] and not seen[e.otherId] and (e.kind == 'crossing' or e.kind == 'sameTarget') then
      seen[e.otherId] = true
      out[#out + 1] = { otherId = e.otherId, mustYield = e.mustYield, kind = e.kind }
    end
  end
  return out
end

function M.swapPriority(model, connId, otherId)
  for _, e in ipairs(M.yieldPartners(model, connId)) do
    if e.otherId == otherId then
      conflicts.setPriority(model.net, connId, otherId, e.mustYield and connId or otherId)
      M.touch(model)
      return true
    end
  end
  return false
end

function M.sectionSpeed(model, roadId, index)
  local r = model.net.roads[roadId]
  for _, sec in ipairs((r and r.sectionSpeeds) or {}) do
    if sec.fromIdx == index then return sec.speedKmh end
  end
end

function M.setSectionSpeed(model, roadId, index, kmh)
  local r = model.net.roads[roadId]
  if not r then return false end
  if index + 1 > #r.points then
    model.status = 'The closing section of a ring cannot have its own speed'
    M.touch(model)
    return false
  end
  local secs = {}
  for _, sec in ipairs(r.sectionSpeeds or {}) do if sec.fromIdx ~= index then secs[#secs + 1] = sec end end
  if kmh then secs[#secs + 1] = { fromIdx = index, toIdx = index + 1, speedKmh = kmh } end
  network.updateRoad(model.net, roadId, { sectionSpeeds = secs })
  M.touch(model)
  return true
end

function M.roadLength(model, roadId)
  return base(model, roadId).length
end

function M.addNoLaneChange(model, roadId, s0, s1)
  local r = model.net.roads[roadId]
  if not r then return end
  if s0 > s1 then s0, s1 = s1, s0 end
  local list = {}
  for _, x in ipairs(r.noLaneChange or {}) do list[#list + 1] = x end
  list[#list + 1] = { s0 = s0, s1 = s1 }
  network.updateRoad(model.net, roadId, { noLaneChange = list })
  M.touch(model)
end

function M.clearNoLaneChange(model, roadId)
  network.updateRoad(model.net, roadId, { noLaneChange = {} })
  M.touch(model)
end

function M.setDrivingSide(model, side)
  model.net.drivingSide = (side == 'left') and 'left' or 'right'
  M.touch(model)
end

-- connectors.validate as display rows: { text, issue, select = {kind,id} }
function M.warnings(model)
  return memo(model, 'warnings', 'rev', function()
    local out = {}
    for _, w in ipairs(connectors.validate(model.net)) do
      if w.kind == 'deadEnd' then
        out[#out + 1] = { issue = w, text = 'Dead end: lane ' .. w.laneId .. ' has no connector at its end',
          select = { kind = 'lane', id = w.laneId } }
      elseif w.kind == 'probSum' then
        local first = w.group and w.group[1]
        out[#out + 1] = { issue = w, text = 'Probabilities do not add up (' .. table.concat(w.group or {}, ', ') .. ')',
          select = first and { kind = 'connector', id = first } or nil }
      else
        out[#out + 1] = { issue = w, text = tostring(w.kind) }
      end
    end
    return out
  end)
end

return M
