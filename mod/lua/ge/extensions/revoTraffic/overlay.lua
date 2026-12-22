-- Overlay primitives for the editor and the in-game debug view. Pure: no BeamNG globals.
-- overlay.build(net, opts) -> list of primitives (colors are RGBA 0-1 tables {r,g,b,a}):
--   { kind="tri",    a, b, c, color }
--   { kind="line",   a, b, color }
--   { kind="sphere", p, r, color }
--   { kind="text",   p, text, color }
-- Primitives also carry tags for picking/highlighting/tests: tag ("fill"|"edge"|"divider"|"arrow"|
-- "connector"|"label"|"joinHandle"|"ctrlPoint"|"center"|"point"|"highlight"|"section"|"snap"|"draft"), roadId, laneId,
-- connId, index, shaft (arrow shaft line).
-- opts = { opacity=0.35, selected={kind,id,index}, showLabels=true, lift=0.15, draft={pts},
--          snapHint=pos, showPoints=true,
--          camPos={x,y,z}, maxDist=300   -- draw only the parts of roads and connectors nearer than maxDist
--          detailDist=120 -- arrows, centre lines, dividers, points and labels only this near
--          cache={}      -- keep across calls: per-road / per-connector primitives are rebuilt only
--                        -- when that item (or its selection state, opacity, ...) changed
--          convert=fn }  -- optional prim -> anything; cached converted values are returned instead
-- Triangles are emitted with one winding; drawers that cull back faces should draw both.
local vec = require('revoTraffic/vec')
local spline = require('revoTraffic/spline')
local network = require('revoTraffic/network')
local connectors = require('revoTraffic/connectors')
local M = {}

M.RULE_COLORS = {
  yield = { 1, 0.85, 0, 1 },
  stop = { 1, 0.1, 0.1, 1 },
  rightOfWay = { 0.1, 0.9, 0.2, 1 },
  equal = { 0.75, 0.35, 1, 1 },     -- equal junction (lygiaverte sankryza)
}
M.NO_RULE_COLOR = { 0.75, 0.75, 0.75, 1 }
M.FILL = { 0.25, 0.6, 1 }
M.FILL_SELECTED = { 0.2, 1, 1 }
M.EDGE = { 1, 1, 1, 0.9 }
M.DIVIDER = { 1, 1, 1, 0.6 }
M.ARROW = { 1, 1, 1, 0.85 }
M.POINT = { 1, 1, 1, 0.9 }
M.CENTER = { 1, 1, 1, 0.6 }
M.CENTER_STEP = 2    -- m between centre line samples
M.HIGHLIGHT = { 0.2, 1, 1, 1 }
M.FILL_STEP = 5      -- m between fill strip samples
M.END_TINT_LEN = 6.0    -- m of lane before a connector start tinted in the connector's rule colour
M.JOIN_ZONE_BACK = 20.0 -- m of main lane before a side connector's join point tinted green ...
M.JOIN_ZONE_AHEAD = 2.0 -- ... and this far after it
M.CROSS_ZONE = 6.0      -- m either side of a side connector's crossing with a main lane
M.TINT_ALPHA = 0.55
M.LIGHT_TINT = { 1, 1, 1, 1 } -- lane end of a connector linked to a traffic light
M.EDGE_STEP = 4      -- m between edge/divider samples; dividers alternate 4 m on / 4 m off
M.ARROW_EVERY = 10   -- m
M.MAX_DIST = 300     -- m, culling distance when opts.camPos is given
M.DETAIL_DIST = 120  -- m, small things
M.CELL = 25          -- m, roads are culled in pieces of this size
local DETAIL = { center = true, arrow = true, divider = true, point = true, label = true, priority = true }

local function col(t, a) return { r = t[1], g = t[2], b = t[3], a = a or t[4] } end
local function idNum(id) return tonumber(tostring(id):match('(%d+)$')) or 0 end
local function sortedKeys(t)
  local k = {}
  for key in pairs(t) do k[#k + 1] = key end
  table.sort(k, function(a, b) if idNum(a) ~= idNum(b) then return idNum(a) < idNum(b) end return a < b end)
  return k
end

function M.ruleColor(rule)
  return col(M.RULE_COLORS[rule] or M.NO_RULE_COLOR)
end

function M.probLabel(p)
  return string.format('%d%%', math.floor((p or 0) + 0.5))
end

-- s positions from 0 to L every step, always including L
local function stations(L, step)
  local out = {}
  local n = math.max(1, math.ceil(L / step - 1e-9))
  for i = 0, n do out[#out + 1] = L * i / n end
  return out
end

local function fmt(x) return string.format('%.2f', x) end

-- everything that shapes a road's lanes (connector geometry depends on it too)
local function geoSig(net, road)
  local parts = { net.drivingSide, road.lanesFwd, road.lanesBack, road.laneWidth, tostring(road.closed) }
  for _, p in ipairs(road.points) do parts[#parts + 1] = fmt(p.x) .. ',' .. fmt(p.y) .. ',' .. fmt(p.z) end
  for _, e in ipairs(road.extraLanes or {}) do parts[#parts + 1] = e.id .. e.dir .. fmt(e.s0) .. fmt(e.s1) .. tostring(e.side) .. tostring(e.k) end
  return table.concat(parts, '|')
end

local function roadBox(road)
  local x0, y0, x1, y1 = math.huge, math.huge, -math.huge, -math.huge
  for _, p in ipairs(road.points) do
    x0, y0, x1, y1 = math.min(x0, p.x), math.min(y0, p.y), math.max(x1, p.x), math.max(y1, p.y)
  end
  local pad = road.laneWidth * (road.lanesFwd + road.lanesBack + #(road.extraLanes or {}))
  return x0 - pad, y0 - pad, x1 + pad, y1 + pad
end

local function boxDist(x0, y0, x1, y1, p)
  local dx = math.max(x0 - p.x, 0, p.x - x1)
  local dy = math.max(y0 - p.y, 0, p.y - y1)
  return math.sqrt(dx * dx + dy * dy)
end

local function selection(net, sel)
  local selRoad, selLane
  if sel.kind == 'road' or sel.kind == 'section' or sel.kind == 'point' then selRoad = sel.id end
  if sel.kind == 'lane' then
    selLane = sel.id
    local l = network.lane(net, sel.id)
    selRoad = l and l.roadId
  end
  return selRoad, selLane
end

local function buildRoad(net, rid, ctx, add)
  local road = net.roads[rid]
  local opacity, sel, up = ctx.opacity, ctx.sel, ctx.up
  local selRoad, selLane = ctx.selRoad, ctx.selLane
  local function poly(pts, color, tagged)
    for i = 1, #pts - 1 do
      local prim = { kind = 'line', a = up(pts[i]), b = up(pts[i + 1]), color = color }
      for k, v in pairs(tagged) do prim[k] = v end
      add(prim)
    end
  end
  -- lanes: fill + arrows (+ edges of extra lanes)
  for _, lid in ipairs(network.lanes(net, rid)) do
    local lane = network.lane(net, lid)
    if lane and lane.poly.length > 1e-6 then
      local hw = lane.width / 2
      local fillC = (lid == selLane) and col(M.FILL_SELECTED, math.min(1, opacity + 0.25)) or col(M.FILL, opacity)
      local st = stations(lane.poly.length, M.FILL_STEP)
      local L, R = {}, {}
      for i, s in ipairs(st) do
        local p, t = spline.pointAt(lane.poly, s), spline.tangentAt(lane.poly, math.min(s, lane.poly.length - 1e-6))
        local n = vec.new(-t.y, t.x, 0)
        L[i], R[i] = up(vec.add(p, vec.scale(n, hw))), up(vec.sub(p, vec.scale(n, hw)))
      end
      for i = 1, #st - 1 do
        add({ kind = 'tri', a = L[i], b = R[i], c = L[i + 1], color = fillC, tag = 'fill', laneId = lid, roadId = rid })
        add({ kind = 'tri', a = R[i], b = R[i + 1], c = L[i + 1], color = fillC, tag = 'fill', laneId = lid, roadId = rid })
      end
      if lane.extra then
        local ec = (rid == selRoad) and col(M.HIGHLIGHT) or col(M.EDGE)
        for i = 1, #st - 1 do
          add({ kind = 'line', a = L[i], b = L[i + 1], color = ec, tag = 'edge', roadId = rid, laneId = lid })
          add({ kind = 'line', a = R[i], b = R[i + 1], color = ec, tag = 'edge', roadId = rid, laneId = lid })
        end
      end
      local cst, cc = stations(lane.poly.length, M.CENTER_STEP), col(M.CENTER)
      for i = 1, #cst - 1 do
        add({ kind = 'line', a = up(spline.pointAt(lane.poly, cst[i])), b = up(spline.pointAt(lane.poly, cst[i + 1])),
          color = cc, tag = 'center', laneId = lid, roadId = rid })
      end
      local s = M.ARROW_EVERY / 2
      local ac = col(M.ARROW)
      while s < lane.poly.length do
        local p, t = up(spline.pointAt(lane.poly, s)), spline.tangentAt(lane.poly, s)
        local n = vec.new(-t.y, t.x, 0)
        local tail, tip = vec.sub(p, vec.scale(t, 1.2)), vec.add(p, vec.scale(t, 1.2))
        local back = vec.sub(tip, vec.scale(t, 0.8))
        add({ kind = 'line', a = tail, b = tip, color = ac, tag = 'arrow', laneId = lid, roadId = rid, shaft = true })
        add({ kind = 'line', a = tip, b = vec.add(back, vec.scale(n, 0.6)), color = ac, tag = 'arrow', laneId = lid, roadId = rid })
        add({ kind = 'line', a = tip, b = vec.sub(back, vec.scale(n, 0.6)), color = ac, tag = 'arrow', laneId = lid, roadId = rid })
        s = s + M.ARROW_EVERY
      end
    end
  end

  -- road edges (solid) and dividers (dashed), offset from the centerline
  local base = spline.sample(road.points, road.closed, M.EDGE_STEP)
  local w = road.laneWidth
  local r = (net.drivingSide == 'left') and 1 or -1
  local edges, dividers = {}, {}
  if road.lanesBack == 0 then
    local n = road.lanesFwd
    edges = { -n * w / 2, n * w / 2 }
    for k = 1, n - 1 do dividers[#dividers + 1] = -n * w / 2 + k * w end
  else
    edges = { r * road.lanesFwd * w, -r * road.lanesBack * w }
    dividers[1] = 0
    for k = 1, road.lanesFwd - 1 do dividers[#dividers + 1] = r * k * w end
    for k = 1, road.lanesBack - 1 do dividers[#dividers + 1] = -r * k * w end
  end
  local ec = (rid == selRoad) and col(M.HIGHLIGHT) or col(M.EDGE)
  for _, d in ipairs(edges) do poly(spline.offset(base, d).pts, ec, { tag = 'edge', roadId = rid }) end
  local dc = col(M.DIVIDER)
  for _, d in ipairs(dividers) do
    local p = spline.offset(base, d)
    for i = 1, #p.pts - 1, 2 do
      add({ kind = 'line', a = up(p.pts[i]), b = up(p.pts[i + 1]), color = dc, tag = 'divider', roadId = rid })
    end
  end

  -- selected section: highlight the centerline between control points index, index+1
  if sel.kind == 'section' and sel.id == rid and road.points[sel.index] then
    local j = sel.index + 1
    if j > #road.points and road.closed then j = 1 end
    if road.points[j] then
      local s0 = spline.closestS(base, road.points[sel.index])
      local s1 = spline.closestS(base, road.points[j])
      if j == 1 then s1 = base.length end
      if s1 > s0 then
        poly(spline.slice(base, s0, s1).pts, col(M.HIGHLIGHT), { tag = 'section', roadId = rid, index = sel.index })
      end
    end
  end

  if ctx.showPoints then
    for i, p in ipairs(road.points) do
      local isSel = (sel.kind == 'point' and sel.id == rid and sel.index == i)
      add({ kind = 'sphere', p = up(p), r = isSel and 0.6 or ((rid == selRoad) and 0.45 or 0.3),
        color = isSel and col(M.HIGHLIGHT) or col(M.POINT), tag = 'point', roadId = rid, index = i })
    end
  end
end

-- tris over part of a lane (s0..s1, clamped), slightly above the lane fill
local function laneStrip(net, laneId, s0, s1, color, ctx, add, tagged)
  local lane = network.lane(net, laneId)
  if not lane or lane.poly.length < 1e-6 then return end
  local L = lane.poly.length
  s0, s1 = math.max(0, math.min(L, s0)), math.max(0, math.min(L, s1))
  if s1 - s0 < 0.05 then return end
  local hw, lift = lane.width / 2, ctx.lift + 0.03
  local n = math.max(1, math.ceil((s1 - s0) / 2))
  local Lp, Rp = {}, {}
  for i = 0, n do
    local s = s0 + (s1 - s0) * i / n
    local p, t = spline.pointAt(lane.poly, s), spline.tangentAt(lane.poly, math.min(s, L - 1e-6))
    local nx, ny = -t.y, t.x
    Lp[i] = vec.new(p.x + nx * hw, p.y + ny * hw, p.z + lift)
    Rp[i] = vec.new(p.x - nx * hw, p.y - ny * hw, p.z + lift)
  end
  for i = 0, n - 1 do
    for _, tri in ipairs({ { Lp[i], Rp[i], Lp[i + 1] }, { Rp[i], Rp[i + 1], Lp[i + 1] } }) do
      local prim = { kind = 'tri', a = tri[1], b = tri[2], c = tri[3], color = color, laneId = laneId }
      for k, v in pairs(tagged) do prim[k] = v end
      add(prim)
    end
  end
end

local function isLit(net, cid) return net.lights and net.lights.links and net.lights.links[cid] ~= nil end

local function buildConnector(net, cid, ctx, add)
  local c = net.connectors[cid]
  local ok, g = pcall(connectors.geometry, net, cid)
  if not (ok and g and #g.pts >= 2) then return end
  local sel, up = ctx.sel, ctx.up
  local cc = M.ruleColor(c.rule)
  local isSel = (sel.kind == 'connector' or sel.kind == 'joinHandle' or sel.kind == 'ctrlPoint') and sel.id == cid
  local i = 1
  while i < #g.pts do
    local j = math.min(#g.pts, i + 4)
    add({ kind = 'line', a = up(g.pts[i]), b = up(g.pts[j]), color = cc, tag = 'connector', connId = cid })
    i = j
  end
  if isSel then
    for _, s in ipairs(stations(g.length, 2)) do
      add({ kind = 'sphere', p = up(spline.pointAt(g, s)), r = 0.15, color = col(M.HIGHLIGHT), tag = 'highlight', connId = cid })
    end
  end
  if ctx.showLabels then
    local mp = spline.pointAt(g, g.length / 2)
    add({ kind = 'text', p = vec.new(mp.x, mp.y, mp.z + ctx.lift + 0.5), text = M.probLabel(c.prob), color = cc,
      tag = 'label', connId = cid })
    if (c.yieldPriority or 0) > 0 then
      add({ kind = 'text', p = vec.new(mp.x, mp.y, mp.z + ctx.lift + 1.6), text = tostring(c.yieldPriority), color = cc,
        tag = 'priority', connId = cid })
    end
  end
  -- the lane end before the connector: rule colour (white when a traffic light controls it)
  local fl = network.lane(net, c.fromLane)
  if fl then
    local sEnd = c.fromS or fl.poly.length
    local tc = isLit(net, cid) and col(M.LIGHT_TINT, M.TINT_ALPHA) or col(M.RULE_COLORS[c.rule] or M.NO_RULE_COLOR, M.TINT_ALPHA)
    laneStrip(net, c.fromLane, sEnd - M.END_TINT_LEN, sEnd, tc, ctx, add, { tag = 'endTint', connId = cid })
  end
  -- the main road where a side connector joins it part-way: green
  local tl = network.lane(net, c.toLane)
  if tl and c.rule ~= 'rightOfWay' and (c.toS or 0) > 1.0 then
    laneStrip(net, c.toLane, c.toS - M.JOIN_ZONE_BACK, c.toS + M.JOIN_ZONE_AHEAD,
      col(c.rule == 'equal' and M.RULE_COLORS.equal or M.RULE_COLORS.rightOfWay, M.TINT_ALPHA * 0.8), ctx, add, { tag = 'mainZone', connId = cid })
  end
  if isSel then
    for i, q in ipairs(c.ctrl or {}) do
      local on = sel.kind == 'ctrlPoint' and sel.index == i
      add({ kind = 'sphere', p = up(q), r = 0.35, color = on and col(M.HIGHLIGHT) or col(M.POINT),
        tag = 'ctrlPoint', connId = cid, index = i })
    end
  end
  local hs = (sel.kind == 'joinHandle' and sel.id == cid)
  add({ kind = 'sphere', p = up(g.pts[#g.pts]), r = hs and 0.7 or 0.4, color = hs and col(M.HIGHLIGHT) or cc,
    tag = 'joinHandle', connId = cid })
end

function M.build(net, opts)
  opts = opts or {}
  local lift = opts.lift or 0.15
  local sel = opts.selected or {}
  local selRoad, selLane = selection(net, sel)
  local ctx = { opacity = opts.opacity or 0.35, showLabels = opts.showLabels ~= false, lift = lift, sel = sel,
    selRoad = selRoad, selLane = selLane, showPoints = opts.showPoints ~= false,
    up = function(p) return vec.new(p.x, p.y, p.z + lift) end }
  local cache, convert, cam = opts.cache, opts.convert, opts.camPos
  local maxDist = opts.maxDist or M.MAX_DIST
  local detailDist = math.min(maxDist, opts.detailDist or M.DETAIL_DIST)
  local function away(x, y, z) return math.sqrt((x - cam.x) ^ 2 + (y - cam.y) ^ 2 + (z - (cam.z or z)) ^ 2) end
  local out = {}
  local seen = {}

  -- fetch from cache or build; append to out
  local function item(key, sig, builder)
    seen[key] = true
    local e = cache and cache[key]
    if not (e and e.sig == sig) then
      local cells, at = {}, {}
      local function add(p)
        local q = p.p or p.a
        local k = math.floor(q.x / M.CELL) .. ',' .. math.floor(q.y / M.CELL)
        local c = at[k]
        if not c then
          c = { x = (math.floor(q.x / M.CELL) + 0.5) * M.CELL, y = (math.floor(q.y / M.CELL) + 0.5) * M.CELL, z = q.z, main = {}, detail = {} }
          at[k], cells[#cells + 1] = c, c
        end
        local list = DETAIL[p.tag] and c.detail or c.main
        list[#list + 1] = convert and convert(p) or p
      end
      builder(add)
      e = { sig = sig, cells = cells }
      if cache then cache[key] = e end
    end
    for _, c in ipairs(e.cells) do
      local d = cam and away(c.x, c.y, c.z) + M.CELL * 0.71 or 0 -- its far corner: nothing beyond the limit
      if d <= maxDist then for _, p in ipairs(c.main) do out[#out + 1] = p end end
      if d <= detailDist then for _, p in ipairs(c.detail) do out[#out + 1] = p end end
    end
  end
  local common = table.concat({ ctx.opacity, tostring(ctx.showLabels), tostring(ctx.showPoints), lift }, '|')

  local geo, visible = {}, {}
  for _, rid in ipairs(sortedKeys(net.roads)) do
    local road = net.roads[rid]
    if #road.points >= 2 then
      geo[rid] = geoSig(net, road)
      local x0, y0, x1, y1 = roadBox(road)
      visible[rid] = not cam or boxDist(x0, y0, x1, y1, cam) <= maxDist
      if visible[rid] then
        local selSig = ''
        if rid == selRoad then selSig = table.concat({ sel.kind, sel.id, tostring(sel.index) }, '|') end
        item('r:' .. rid, geo[rid] .. '#' .. common .. '#' .. selSig, function(add) buildRoad(net, rid, ctx, add) end)
      end
    end
  end

  for _, cid in ipairs(sortedKeys(net.connectors)) do
    local c = net.connectors[cid]
    local fr, tr = c.fromLane:match('^([^:]+):'), c.toLane:match('^([^:]+):')
    if geo[fr] and geo[tr] and (visible[fr] or visible[tr]) then
      local isSel = (sel.kind == 'connector' or sel.kind == 'joinHandle' or sel.kind == 'ctrlPoint') and sel.id == cid
      local ctrlSig = {}
      for _, q in ipairs(c.ctrl or {}) do ctrlSig[#ctrlSig + 1] = fmt(q.x) .. ',' .. fmt(q.y) .. ',' .. fmt(q.z) end
      local sig = table.concat({ c.fromLane, tostring(c.fromS), c.toLane, tostring(c.toS), tostring(c.rule),
        fmt(c.prob or 0), isSel and (sel.kind .. tostring(sel.index)) or '', table.concat(ctrlSig, ';'),
        tostring(c.yieldPriority or 0), tostring(isLit(net, cid)),
        geo[fr], geo[tr], common }, '#')
      item('c:' .. cid, sig, function(add) buildConnector(net, cid, ctx, add) end)
    end
  end

  if cache then
    for k in pairs(cache) do if not seen[k] then cache[k] = nil end end
  end

  -- editing aids (never cached)
  local function add(p) out[#out + 1] = convert and convert(p) or p end
  -- main lanes a side connector crosses (needs the conflict index): green around the crossing,
  -- purple at an equal junction, where they are no main road
  if opts.conflicts then
    for _, cid in ipairs(sortedKeys(opts.conflicts)) do
      local c = net.connectors[cid]
      if c and c.rule ~= 'rightOfWay' then
        local zone = col(c.rule == 'equal' and M.RULE_COLORS.equal or M.RULE_COLORS.rightOfWay, M.TINT_ALPHA * 0.8)
        for _, e in ipairs(opts.conflicts[cid]) do
          if e.kind == 'laneCross' and (e.mustYield or e.laneYields) then
            local rid = tostring(e.otherId):match('^([^:]+):')
            local l = rid and visible[rid] and network.lane(net, e.otherId)
            local q = l and cam and spline.pointAt(l.poly, e.otherS)
            if l and (not q or away(q.x, q.y, q.z) + M.CROSS_ZONE <= maxDist) then
              laneStrip(net, e.otherId, e.otherS - M.CROSS_ZONE, e.otherS + M.CROSS_ZONE, zone, ctx, add,
                { tag = 'mainZone', connId = cid })
            end
          end
        end
      end
    end
  end
  if opts.draft and #opts.draft > 0 then
    local hc = col(M.HIGHLIGHT)
    for i, p in ipairs(opts.draft) do
      add({ kind = 'sphere', p = ctx.up(p), r = 0.4, color = hc, tag = 'draft', index = i })
      if i > 1 then add({ kind = 'line', a = ctx.up(opts.draft[i - 1]), b = ctx.up(p), color = hc, tag = 'draft' }) end
    end
  end
  if opts.snapHint then
    add({ kind = 'sphere', p = ctx.up(opts.snapHint), r = 1.0, color = col(M.HIGHLIGHT, 0.6), tag = 'snap' })
  end
  return out
end

return M
