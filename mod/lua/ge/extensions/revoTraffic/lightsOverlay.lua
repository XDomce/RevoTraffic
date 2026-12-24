-- Overlay primitives for the Lights tab: signal heads, props, link lines and live / night connector colours.
-- Pure: no BeamNG globals. Same primitive format as overlay.lua (colors are RGBA 0-1 tables {r,g,b,a}).
-- lightsOverlay.build(net, opts) -> prims
--   head wire box   { kind='line', tag='headBox' (main) | 'sideBox', headId, sectionId? }
--   facing arrow    { kind='line', tag='facing', headId }          (out of the lenses)
--   lens            { kind='sphere', tag='lens', headId, sectionId, lens=index, lit=bool|nil, p, r, color }
--   prop            { kind='line'|'sphere', tag='prop', propId }
--   link            { kind='line', tag='link', connId, sectionId }  lens-stack centre -> connector start,
--                   always white, inside a thin white beam { kind='tri', tag='linkBeam' }
--   Flow            each Flow of a junction has its own colour (lights.flowColor): head boxes, the start of its
--                   connectors { kind='tri', tag='flowMark', connId } (the whole connector when the Flow is
--                   selected) and, with opts.labels, 'headLabel' / 'junctionLabel' texts
--   junction        { kind='line', tag='junctionSpoke', headId } centre -> its lights, when it is selected
--   live colour     { kind='line', tag='liveRule', connId }         when opts.states
--   night preview   { kind='line', tag='nightRule', connId }        when opts.nightPreview = groupId
--   Flow check      { kind='tri', tag='checkOn' | 'checkOff', connId } when opts.checkFlow = { groupId, id }: whole
--                   connectors of that junction, green = green in that Flow, faint red = not; its head boxes likewise
--   selected light  { kind='sphere', tag='bubble', headId } white and see-through, with a white ring, round opts.lightSel
-- A junction with group.folded shows its name only. With opts.camPos + opts.maxDist nothing farther than that is
-- drawn (junction names: NAME_FAR times as far), except the selection and the junction being checked.
-- opts = { selected={kind,id,groupId?}, lightSel={headId...}, states={[sectionId]=state}, blinkOn=bool, labels=bool,
--          nightPreview=groupId, lift=0.15, cache={}, convert=fn }
-- `cache` must be a table of its own (not the one given to overlay.build): per-item primitives are
-- rebuilt only when that item's signature changed, and items no longer present are dropped.
local vec = require('revoTraffic/vec')
local spline = require('revoTraffic/spline')
local connectors = require('revoTraffic/connectors')
local lights = require('revoTraffic/lights')
local overlay = require('revoTraffic/overlay')
local effectiveRules = require('revoTraffic/effectiveRules')
local M = {}

M.STATE_COLORS = {
  red = { 1, 0.1, 0.1, 1 },
  amber = { 1, 0.7, 0, 1 },
  green = { 0.1, 0.9, 0.2, 1 },
}
M.EDIT_LINK = { 1, 1, 1, 1 }
M.LINK_HALF = 0.05     -- m: half width of the link beam
M.FLOW_HALF = 0.45     -- m: half width of the Flow colour on a connector
M.FLOW_LEN = 5         -- m of connector coloured when its Flow is not selected
M.NAME_FAR = 2
M.CHECK_HALF = 0.9     -- m: half width of a green connector in the Flow check
M.CHECK_ON = { 0.1, 1, 0.25, 1 }
M.CHECK_OFF = { 1, 0.15, 0.15, 0.2 }
M.BUBBLE = { 1, 1, 1, 0.3 }
M.BOX = { 0.9, 0.9, 0.9, 1 }
M.PROP = { 0.7, 0.7, 0.75, 1 }
M.FACING = { 0.9, 0.9, 0.4, 1 }
M.SIGN = { 0.25, 0.5, 1, 1 }
M.DIM = 0.25 -- alpha of an unlit lens while states are shown

local function col(t, a) return { r = t[1], g = t[2], b = t[3], a = a or t[4] } end
local function idNum(id) return tonumber(tostring(id):match('(%d+)$')) or 0 end
local function sortedKeys(t)
  local k = {}
  for key in pairs(t) do k[#k + 1] = key end
  table.sort(k, function(a, b) if idNum(a) ~= idNum(b) then return idNum(a) < idNum(b) end return a < b end)
  return k
end
local function fmt(x) return string.format('%.2f', x) end

-- which lens colours a section state lights: set {red=true,...}; flashing ones only on blinkOn
local function litColors(state, blinkOn)
  if state == 'red' then return { red = true }
  elseif state == 'amber' then return { amber = true }
  elseif state == 'redAmber' then return { red = true, amber = true }
  elseif state == 'green' then return { green = true }
  elseif state == 'flashGreen' then return blinkOn and { green = true } or {}
  elseif state == 'flashAmber' then return blinkOn and { amber = true } or {}
  end
  return {}
end

-- colour name of the connector recolour for a state, nil when nothing should be drawn
local function liveColorName(state, blinkOn)
  if state == 'red' or state == 'redAmber' then return 'red' end
  if state == 'amber' then return 'amber' end
  if state == 'green' then return 'green' end
  if blinkOn then
    if state == 'flashGreen' then return 'green' end
    if state == 'flashAmber' then return 'amber' end
  end
  return nil
end

local BOX_EDGES = {
  { 1, 2 }, { 2, 4 }, { 4, 3 }, { 3, 1 }, { 5, 6 }, { 6, 8 }, { 8, 7 }, { 7, 5 }, { 1, 5 }, { 2, 6 }, { 3, 7 }, { 4, 8 },
}

-- wire box + lens circles of one housing at local x offset ox; sectionId names the section it shows
local function housingPrims(head, spec, ox, sectionId, isMain, ctx, add, oz)
  oz = oz or 0
  local corners = {}
  for _, x in ipairs({ -spec.w / 2, spec.w / 2 }) do
    for _, y in ipairs({ 0, spec.d }) do
      for _, z in ipairs({ -spec.h, 0 }) do corners[#corners + 1] = lights.toWorld(head, ox + x, y, oz + z) end
    end
  end
  local flow = ctx.flows and ctx.flows[sectionId]
  local checked = ctx.check and (ctx.check[sectionId] and M.CHECK_ON or M.CHECK_OFF)
  local boxC = col(checked or ctx.hot and overlay.HIGHLIGHT or (flow and flow.color) or M.BOX, 1)
  for _, e in ipairs(BOX_EDGES) do
    add({ kind = 'line', a = corners[e[1]], b = corners[e[2]], color = boxC, tag = isMain and 'headBox' or 'sideBox',
      headId = head.id, sectionId = sectionId })
  end
  local lit = ctx.states and litColors(ctx.states[sectionId], ctx.blinkOn)
  for i, ln in ipairs(spec.lenses) do
    local base = M.STATE_COLORS[ln.color]
    local c, isLit
    if lit then
      isLit = lit[ln.color] == true
      c = col(base, isLit and 1 or M.DIM)
    else
      c = col(base, 0.8)
    end
    add({ kind = 'sphere', p = lights.toWorld(head, ox + ln.x, ln.y, oz + ln.z), r = spec.r, color = c, tag = 'lens',
      headId = head.id, sectionId = sectionId, lens = i, lit = isLit })
  end
end

-- outline of a blue lane sign; o = something with pos and heading, p = its top-centre back
local function signPrims(o, p, outline, color, extra, add)
  local at, c = { pos = p, heading = o.heading }, {}
  for i, q in ipairs(outline) do c[i] = lights.toWorld(at, q[1], 0.02, q[2]) end
  for i = 1, #c do
    local l = { kind = 'line', a = c[i], b = c[i % #c + 1], color = color, tag = 'sign' }
    for k, v in pairs(extra) do l[k] = v end
    add(l)
  end
end

local function buildHead(net, head, ctx, add)
  local main = lights.housing(head)
  housingPrims(head, main, 0, head.id .. ':main', true, ctx, add)
  local side = lights.sideHousing()
  if head.sideLeft then housingPrims(head, side, lights.sideX(head), head.id .. ':left', false, ctx, add, lights.sideZ(head)) end
  if head.sideRight then housingPrims(head, side, -lights.sideX(head), head.id .. ':right', false, ctx, add, lights.sideZ(head)) end
  local sp = lights.signPos(head)
  if sp then signPrims(head, sp, lights.signOutline(head.sign.arrow), col(ctx.hot and overlay.HIGHLIGHT or M.SIGN), { headId = head.id }, add) end
  local a = lights.toWorld(head, 0, main.d, -main.h / 2)
  add({ kind = 'line', a = a, b = lights.toWorld(head, 0, main.d + 1.2, -main.h / 2), color = col(M.FACING),
    tag = 'facing', headId = head.id })
  if ctx.labels then
    local flow = ctx.flows and ctx.flows[head.id .. ':main']
    local name = lights.sectionLabel(head.id .. ':main')
    add({ kind = 'text', p = vec.new(head.pos.x, head.pos.y, head.pos.z + 0.45),
      text = flow and (name .. ' - ' .. lights.flowNames(flow)) or (name .. ' - no flow'),
      color = col(flow and flow.color or M.BOX, 1), tag = 'headLabel', headId = head.id })
  end
end

local function quad(a, b, c, d, color, tag, extra, add)
  local p, q = { kind = 'tri', a = a, b = b, c = c, color = color, tag = tag }, { kind = 'tri', a = a, b = c, c = d, color = color, tag = tag }
  for k, v in pairs(extra) do p[k], q[k] = v, v end
  add(p); add(q)
end

-- a thin beam from a to b that is visible from every side: an upright and a level strip
local function beam(a, b, half, color, tag, extra, add)
  local d = vec.sub(b, a)
  local n = math.sqrt(d.x * d.x + d.y * d.y)
  local sx, sy = 1, 0
  if n > 1e-6 then sx, sy = -d.y / n, d.x / n end
  for _, o in ipairs({ vec.new(sx * half, sy * half, 0), vec.new(0, 0, half) }) do
    quad(vec.add(a, o), vec.add(b, o), vec.sub(b, o), vec.sub(a, o), color, tag, extra, add)
  end
end

-- flat strip along the first `len` m of a connector
local function connStrip(g, len, z, half, color, tag, extra, add)
  local u, left, right = 0, nil, nil
  for i = 1, #g.pts do
    local p, q = g.pts[i], g.pts[math.min(#g.pts, i + 1)]
    local prev = g.pts[math.max(1, i - 1)]
    local t = vec.sub(q, prev)
    local n = math.sqrt(t.x * t.x + t.y * t.y)
    if n > 1e-6 then
      local ox, oy = -t.y / n * half, t.x / n * half
      local l2, r2 = vec.new(p.x + ox, p.y + oy, p.z + z), vec.new(p.x - ox, p.y - oy, p.z + z)
      if left then quad(left, l2, r2, right, color, tag, extra, add) end
      left, right = l2, r2
    end
    if u >= len then break end
    u = u + vec.dist(p, q)
  end
end

local function buildProp(p, ctx, add)
  local c = col(ctx.hot and overlay.HIGHLIGHT or M.PROP)
  if p.kind == 'sign' then
    signPrims(p, p.pos, p.lanes and lights.boardOutline(p) or lights.signOutline(p.arrow),
      col(ctx.hot and overlay.HIGHLIGHT or M.SIGN), { propId = p.id }, add)
    for _, t in ipairs(p.lanes and {} or lights.tableParts(p)) do
      signPrims(p, t.pos, lights.TABLE_OUTLINE, col(ctx.hot and overlay.HIGHLIGHT or M.SIGN), { propId = p.id }, add)
    end
    return
  end
  if p.kind == 'truss' then
    for _, l in ipairs(lights.trussLines(p)) do
      add({ kind = 'line', a = lights.trussPoint(p, l[1], l[2]), b = lights.trussPoint(p, l[3], l[4]),
        color = l.guide and col(M.PROP, 0.35) or c, tag = l.guide and 'trussGuide' or 'prop', propId = p.id })
    end
    add({ kind = 'sphere', p = lights.trussPoint(p, 0, 0), r = 0.25, color = c, tag = 'prop', propId = p.id })
    if p.second then
      add({ kind = 'sphere', p = lights.trussPoint(p, p.span, p.foot2), r = 0.25, color = c, tag = 'prop', propId = p.id })
    end
    return
  end
  local top
  if p.kind == 'pole' then
    top = vec.new(p.pos.x, p.pos.y, p.pos.z + p.length)
  else -- arm / gantry run along the local +x of the prop (rotated by its heading)
    local r = math.rad(p.heading or 0)
    top = vec.new(p.pos.x + math.cos(r) * p.length, p.pos.y + math.sin(r) * p.length, p.pos.z)
  end
  add({ kind = 'line', a = vec.new(p.pos.x, p.pos.y, p.pos.z), b = top, color = c, tag = 'prop', propId = p.id })
  add({ kind = 'sphere', p = vec.new(p.pos.x, p.pos.y, p.pos.z), r = 0.25, color = c, tag = 'prop', propId = p.id })
end

-- lens-stack centre of the part a section belongs to
local function sectionOrigin(net, sectionId)
  local info = lights.sectionInfo(net, sectionId)
  local head = info and net.lights.heads[info.headId]
  if not head then return nil end
  if info.part == 'main' then
    local m = lights.housing(head)
    return lights.toWorld(head, 0, m.d, -m.h / 2)
  end
  local s = lights.sideHousing()
  return lights.toWorld(head, (info.part == 'left' and 1 or -1) * lights.sideX(head), s.d, lights.sideZ(head) - s.h / 2)
end

local function polyLines(g, up, color, tag, connId, add)
  local i = 1
  while i < #g.pts do
    local j = math.min(#g.pts, i + 4)
    add({ kind = 'line', a = up(g.pts[i]), b = up(g.pts[j]), color = color, tag = tag, connId = connId })
    i = j
  end
end

local function headSig(head, ctx)
  local parts = { fmt(head.pos.x), fmt(head.pos.y), fmt(head.pos.z), fmt(head.heading), head.kind,
    table.concat(head.lenses, ','), tostring(head.sideLeft), tostring(head.sideRight), tostring(ctx.hot), tostring(ctx.labels) }
  local sg = head.sign
  if sg and sg.on then parts[#parts + 1] = 'B' .. tostring(sg.side) .. fmt(sg.x) .. fmt(sg.y) .. fmt(sg.z) end
  for _, sid in ipairs(lights.sections(ctx.net, head.id)) do
    local f = ctx.flows[sid]
    parts[#parts + 1] = f and (f.flowId .. f.index .. lights.flowNames(f)) or '-'
    if ctx.check then parts[#parts + 1] = ctx.check[sid] and 'on' or 'off' end
  end
  if ctx.states then
    parts[#parts + 1] = 'S'
    for _, sid in ipairs(lights.sections(ctx.net, head.id)) do
      parts[#parts + 1] = tostring(ctx.states[sid]) .. (ctx.blinkOn and '*' or '')
    end
  end
  return table.concat(parts, '|')
end

function M.build(net, opts)
  opts = opts or {}
  local lift = opts.lift or 0.15
  local l = net.lights
  local out = {}
  if not l then
    if opts.cache then for k in pairs(opts.cache) do opts.cache[k] = nil end end
    return out
  end
  local cache, convert = opts.cache, opts.convert
  local seen = {}
  local function item(key, sig, builder)
    seen[key] = true
    local e = cache and cache[key]
    if not (e and e.sig == sig) then
      local prims = {}
      local function add(p) prims[#prims + 1] = convert and convert(p) or p end
      builder(add)
      e = { sig = sig, prims = prims }
      if cache then cache[key] = e end
    end
    for _, p in ipairs(e.prims) do out[#out + 1] = p end
  end
  local up = function(p) return vec.new(p.x, p.y, p.z + lift) end
  local states, blinkOn = opts.states, opts.blinkOn and true or false

  -- heads highlighted by the selection: the head itself, multi-selected ones, members of a selected group / Flow
  local hot, sel = {}, opts.selected or {}
  if sel.kind == 'head' then hot[sel.id] = true end
  for _, id in ipairs(opts.lightSel or {}) do hot[id] = true end
  if sel.kind == 'group' and l.groups[sel.id] then
    for hid, h in pairs(l.heads) do if h.groupId == sel.id then hot[hid] = true end end
  elseif sel.kind == 'flow' and sel.groupId and l.groups[sel.groupId] then
    for _, f in ipairs(l.groups[sel.groupId].flows) do
      if f.id == sel.id then
        for _, sid in ipairs(f.sections) do
          local info = lights.sectionInfo(net, sid)
          if info then hot[info.headId] = true end
        end
      end
    end
  end

  local cam, maxDist, check = opts.camPos, opts.maxDist, opts.checkFlow
  if check and not l.groups[check.groupId] then check = nil end
  local function near(p, far)
    if not (cam and maxDist) then return true end
    local dx, dy, dz, m = p.x - cam.x, p.y - cam.y, p.z - cam.z, maxDist * (far or 1)
    return dx * dx + dy * dy + dz * dz <= m * m
  end
  local function shown(head)
    local g = head.groupId and l.groups[head.groupId]
    if g and g.folded then return false end
    return hot[head.id] or (check and head.groupId == check.groupId) or near(head.pos)
  end

  local green = {} -- sections that are green in the Flow being checked
  for _, f in ipairs(check and l.groups[check.groupId].flows or {}) do
    if f.id == check.id then for _, sid in ipairs(f.sections) do green[sid] = true end end
  end
  for _, hid in ipairs(opts.lightSel or {}) do
    local h = l.heads[hid]
    if h then
      item('b:' .. hid, table.concat({ fmt(h.pos.x), fmt(h.pos.y), fmt(h.pos.z), fmt(h.heading), h.kind, #h.lenses }, '|'), function(add)
        local m = lights.housing(h)
        local r = m.h / 2 + 0.35
        add({ kind = 'sphere', p = lights.toWorld(h, 0, m.d / 2, -m.h / 2), r = r, color = col(M.BUBBLE), tag = 'bubble', headId = hid })
        for i = 0, 23 do -- the ring faces the drivers, so the bubble also stands out against a bright sky
          local a, b = i / 24 * 2 * math.pi, (i + 1) / 24 * 2 * math.pi
          add({ kind = 'line', a = lights.toWorld(h, r * math.cos(a), m.d / 2, -m.h / 2 + r * math.sin(a)),
            b = lights.toWorld(h, r * math.cos(b), m.d / 2, -m.h / 2 + r * math.sin(b)), color = col(M.BUBBLE, 1), tag = 'bubbleRing', headId = hid })
        end
      end)
    end
  end

  local flows = lights.flowOfSections(net)
  for _, hid in ipairs(sortedKeys(l.heads)) do
    local head = l.heads[hid]
    local ctx = { net = net, flows = flows, labels = opts.labels and true or false, states = states, blinkOn = blinkOn, hot = hot[hid] or false,
      check = check and head.groupId == check.groupId and green or nil }
    if shown(head) then item('h:' .. hid, headSig(head, ctx), function(add) buildHead(net, head, ctx, add) end) end
  end
  for _, pid in ipairs(sortedKeys(l.props)) do
    local p = l.props[pid]
    local ctx = { hot = sel.kind == 'prop' and sel.id == pid }
    local sig = table.concat({ fmt(p.pos.x), fmt(p.pos.y), fmt(p.pos.z), fmt(p.heading), p.kind, fmt(p.length or 0),
      fmt(p.height or 0), fmt(p.span or 0), fmt(p.foot2 or 0), tostring(p.second), tostring(p.connected),
      tostring(p.design), fmt(p.arm or 0), tostring(p.arrow), p.lanes and table.concat(p.lanes, ',') or '', p.tables and #p.tables or 0,
      tostring(ctx.hot) }, '|')
    if ctx.hot or near(p.pos) then item('p:' .. pid, sig, function(add) buildProp(p, ctx, add) end) end
  end

  -- junctions: name over the middle of its lights, spokes to them while it is selected
  for _, gid in ipairs(sortedKeys(l.groups)) do
    local g, n, cx, cy, cz, spokes = l.groups[gid], 0, 0, 0, -math.huge, {}
    for _, hid in ipairs(sortedKeys(l.heads)) do
      local h = l.heads[hid]
      if h.groupId == gid then
        n, cx, cy, cz = n + 1, cx + h.pos.x, cy + h.pos.y, math.max(cz, h.pos.z)
        spokes[#spokes + 1] = h
      end
    end
    local selected = sel.kind == 'group' and sel.id == gid and not g.folded
    local c = n > 0 and vec.new(cx / n, cy / n, cz + 1.5)
    if c and (selected or opts.labels and near(c, M.NAME_FAR)) then
      local sig = { fmt(c.x), fmt(c.y), fmt(c.z), g.name, tostring(selected), tostring(opts.labels) }
      for _, h in ipairs(spokes) do sig[#sig + 1] = h.id .. fmt(h.pos.x) .. fmt(h.pos.y) .. fmt(h.pos.z) end
      item('j:' .. gid, table.concat(sig, '|'), function(add)
        if opts.labels then
          add({ kind = 'text', p = c, text = g.name, color = col(selected and overlay.HIGHLIGHT or M.BOX, 1),
            tag = 'junctionLabel', groupId = gid })
        end
        if selected then
          for _, h in ipairs(spokes) do
            add({ kind = 'line', a = c, b = vec.new(h.pos.x, h.pos.y, h.pos.z), color = col(overlay.HIGHLIGHT, 1),
              tag = 'junctionSpoke', headId = h.id })
          end
        end
      end)
    end
  end

  -- links, Flow colour and live recolour of every linked connector
  for _, cid in ipairs(sortedKeys(l.links)) do
    local ok, g = false, nil
    local info = lights.sectionInfo(net, l.links[cid])
    local owner = info and l.heads[info.headId]
    local gid = owner and owner.groupId
    local folded = gid and l.groups[gid] and l.groups[gid].folded
    local checked = check and gid == check.groupId
    if net.connectors[cid] and (checked or not folded) then ok, g = pcall(connectors.geometry, net, cid) end
    if ok and g and checked and #g.pts >= 2 then
      local c = green[l.links[cid]] and M.CHECK_ON
      item('c:' .. cid, table.concat({ connectors.geometryKey(net, cid), check.id, tostring(c), lift }, '|'), function(add)
        connStrip(g, math.huge, lift + (c and 0.1 or 0.04), c and M.CHECK_HALF or M.FLOW_HALF,
          c and col(c, 1) or col(M.CHECK_OFF), c and 'checkOn' or 'checkOff', { connId = cid }, add)
      end)
    elseif ok and g and #g.pts >= 1 then
      local isNear = near(g.pts[1])
      local gkey = connectors.geometryKey(net, cid)
      for _, sid in ipairs(lights.sectionsOf(net, cid)) do
        local si = lights.sectionInfo(net, sid)
        local origin = si and l.heads[si.headId] and shown(l.heads[si.headId]) and sectionOrigin(net, sid)
        if origin then
          local sig = table.concat({ gkey, sid, fmt(origin.x), fmt(origin.y), fmt(origin.z), lift }, '|')
          item('l:' .. cid .. ':' .. sid, sig, function(add)
            local b = up(g.pts[1])
            add({ kind = 'line', a = origin, b = b, color = col(M.EDIT_LINK), tag = 'link', connId = cid, sectionId = sid })
            beam(origin, b, M.LINK_HALF, col(M.EDIT_LINK), 'linkBeam', { connId = cid, sectionId = sid }, add)
          end)
        end
      end
      local first = l.links[cid]
      local state = states and states[first]
      local name = states and liveColorName(state, blinkOn)
      if name and isNear then
        item('s:' .. cid, gkey .. '|' .. name .. '|' .. lift, function(add)
          polyLines(g, function(p) return vec.new(p.x, p.y, p.z + lift + 0.08) end, col(M.STATE_COLORS[name]), 'liveRule', cid, add)
        end)
      end
      local flow = flows[first]
      if flow and #g.pts >= 2 then
        local whole = sel.kind == 'flow' and sel.id == flow.flowId
        if whole or isNear then item('f:' .. cid, table.concat({ gkey, flow.flowId, flow.index, tostring(whole), lift }, '|'), function(add)
          connStrip(g, whole and math.huge or M.FLOW_LEN, lift + 0.04, M.FLOW_HALF, col(flow.color, whole and 0.85 or 0.6),
            'flowMark', { connId = cid, flowId = flow.flowId }, add)
        end) end
      end
    end
  end

  -- night preview of one group: the rules its connectors fall back to in flash / off mode
  local gid = opts.nightPreview
  if gid and l.groups[gid] then
    local rules = effectiveRules.compute(net, {}, { [gid] = 'flash' })
    for _, cid in ipairs(sortedKeys(rules)) do
      if lights.groupOfConnector(net, cid) == gid then
        local ok, g = pcall(connectors.geometry, net, cid)
        if ok and g and #g.pts >= 2 then
          local rule = rules[cid]
          item('n:' .. cid, connectors.geometryKey(net, cid) .. '|' .. rule .. '|' .. lift, function(add)
            polyLines(g, function(p) return vec.new(p.x, p.y, p.z + lift + 0.08) end, overlay.ruleColor(rule),
              'nightRule', cid, add)
          end)
        end
      end
    end
  end

  if cache then
    for k in pairs(cache) do if not seen[k] then cache[k] = nil end end
  end
  return out
end

return M
