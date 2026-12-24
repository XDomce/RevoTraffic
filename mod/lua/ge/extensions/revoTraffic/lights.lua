-- Traffic light data model: heads, props, groups, Flows, links, presets, warnings.
-- Pure: no BeamNG globals. All data lives in net.lights as plain tables (JSON round-trippable).
--
-- links[connId] = the section that decides the connector's rule; extraLinks[connId] = { sectionId, ... }
-- are more heads showing the same signal (near / far side repeaters). All sections of a connector
-- are kept in the same group and the same Flows.
local M = {}

local ARROWS = { left = true, straight = true, right = true, straightLeft = true, straightRight = true }
local TIMING_LT = { redAmberS = 2, amberS = 3, flashGreenS = 3, flashHz = 1, allRedS = 2,
  minGreenS = 7, maxGreenS = 40, gapS = 3, redAmberOn = true, flashGreenOn = true }

-- Presets: national practice summaries; all values are editable afterwards.
-- Fields not listed (min/max green, gap, flashGreenS, flashHz) are left unchanged.
local PRESETS = {
  LT = { redAmberS = 2, redAmberOn = true, amberS = 3, flashGreenOn = true, allRedS = 2 },
  DE = { redAmberS = 1, redAmberOn = true, amberS = 3, flashGreenOn = false, allRedS = 2 },
  US = { redAmberOn = false, amberS = 4, flashGreenOn = false, allRedS = 1.5, rightOnRed = true },
  UK = { redAmberS = 2, redAmberOn = true, amberS = 3, flashGreenOn = false, allRedS = 2 },
}

function M.default()
  return { nextId = 1, heads = {}, props = {}, groups = {}, links = {}, extraLinks = {} }
end

local function L(net)
  if not net.lights then net.lights = M.default() end
  if not net.lights.extraLinks then net.lights.extraLinks = {} end -- files from before extra heads
  return net.lights
end

local function newId(net, prefix)
  local l = L(net)
  local id = prefix .. l.nextId
  l.nextId = l.nextId + 1
  return id
end

local function copyPos(p) return { x = p.x, y = p.y, z = p.z or 0 } end

local function sortedKeys(t)
  local ks = {}
  for k in pairs(t) do ks[#ks + 1] = k end
  table.sort(ks, function(a, b)
    local na, nb = tonumber(tostring(a):match('(%d+)$')), tonumber(tostring(b):match('(%d+)$'))
    if na and nb and na ~= nb then return na < nb end
    return tostring(a) < tostring(b)
  end)
  return ks
end

-- ---------- heads ----------
-- lens symbols a new head of this kind starts with (pedestrian heads have fixed symbols)
function M.defaultLenses(kind)
  if kind == 'bicycle' then return { 'bicycle', 'bicycle', 'bicycle' }
  elseif kind == 'arrowOnly' then return { 'straight' }
  elseif kind == 'pedestrian' then return {} end
  return { 'plain', 'plain', 'plain' }
end

function M.addHead(net, pos, heading, opts)
  opts = opts or {}
  local id = newId(net, 'h')
  local kind = opts.kind or 'vehicle'
  local lenses = opts.lenses or M.defaultLenses(kind)
  local h = { id = id, pos = copyPos(pos), heading = heading or 0, kind = kind,
    lenses = { unpack(lenses) }, sideLeft = opts.sideLeft and true or false,
    sideRight = opts.sideRight and true or false, plateLeft = opts.plateLeft and true or false,
    plateRight = opts.plateRight and true or false, groupId = nil }
  L(net).heads[id] = h
  if opts.groupId then M.addToGroup(net, opts.groupId, id) end
  return id
end

local function dropSection(net, sectionId)
  for _, cid in ipairs(M.connectorsOf(net, sectionId)) do M.unlinkSection(net, cid, sectionId) end
  for _, g in pairs(L(net).groups) do
    for _, f in ipairs(g.flows) do
      for i = #f.sections, 1, -1 do
        if f.sections[i] == sectionId then table.remove(f.sections, i) end
      end
    end
  end
end

function M.setHead(net, id, fields)
  local h = L(net).heads[id]
  if not h then error('no such head ' .. tostring(id)) end
  for k, v in pairs(fields) do
    if k == 'pos' then v = copyPos(v)
    elseif k == 'lenses' then v = { unpack(v) }
    elseif k == 'groupId' or k == 'id' then v = nil end -- membership via addToGroup only
    if k ~= 'groupId' and k ~= 'id' then h[k] = v end
  end
  if not h.sideLeft then dropSection(net, id .. ':left') end
  if not h.sideRight then dropSection(net, id .. ':right') end
end

function M.removeFromGroup(net, headId)
  local h = L(net).heads[headId]
  if not h then return end
  h.groupId = nil
  for _, s in ipairs({ headId .. ':main', headId .. ':left', headId .. ':right' }) do dropSection(net, s) end
end

function M.removeHead(net, id)
  if not L(net).heads[id] then return end
  M.removeFromGroup(net, id)
  L(net).heads[id] = nil
end

-- ---------- signs ----------
M.SIGN_ARROWS = { 'left', 'straight', 'right', 'straightLeft', 'straightRight', 'leftRight', 'allWays' }
M.SIGN_SIZE = 0.7 -- blue lane signs (square); sizes as in tools/gen_lights.py
local OUTLINES = { -- corners (local x, z) below the top-centre
  priority = { { 0, 0 }, { 0.425, -0.425 }, { 0, -0.85 }, { -0.425, -0.425 } },
  yield = { { -0.45, 0 }, { 0.45, 0 }, { 0, -0.78 } },
}
local LANE_OUTLINE = { { -0.35, 0 }, { 0.35, 0 }, { 0.35, -0.7 }, { -0.35, -0.7 } }
function M.signOutline(arrow) return OUTLINES[arrow] or LANE_OUTLINE end

-- Wide lane board: a sign prop with lanes = { arrow of each lane, from the driver's left }; post = m from
-- the ground to its lower edge when it stands on its own post. Sizes as in tools/gen_lights.py
M.BOARD_H, M.BOARD_LANE, M.BOARD_DIV, M.BOARD_CAP = 1.0, 0.65, 0.05, 0.04
M.BOARD_POST = 2.2
M.POLE_R, M.POLE_LEN = 0.057, 4 -- of the rt_pole model
-- 'newLeft' / 'newRight' = a lane that starts here beside this one: its panel is two lanes wide
local function isNew(arrow) return arrow == 'newLeft' or arrow == 'newRight' end
local function panelWidth(arrow) return isNew(arrow) and 2 * M.BOARD_LANE + M.BOARD_DIV or M.BOARD_LANE end
M.isNewLane = isNew
-- of a number of plain lanes, or of a board's lanes
function M.boardWidth(lanes)
  if type(lanes) == 'number' then return lanes * M.BOARD_LANE + (lanes - 1) * M.BOARD_DIV + 2 * M.BOARD_CAP end
  local w = (#lanes - 1) * M.BOARD_DIV + 2 * M.BOARD_CAP
  for _, a in ipairs(lanes) do w = w + panelWidth(a) end
  return w
end

-- main road tables: p.tables = { { road = one of ROADS, turn = quarter turns clockwise } ... } below a priority or yield sign
M.TABLE_SIZE, M.TABLE_GAP = 0.6, 0.02
M.ROADS = { 'turn', 'straight', 'sideAhead', 'sideRight', 'sideLeft' }
local TABLE_OUTLINE = { { -0.3, 0 }, { 0.3, 0 }, { 0.3, -0.6 }, { -0.3, -0.6 } }
M.TABLE_OUTLINE = TABLE_OUTLINE
function M.tableParts(p)
  local out, low = {}, 0
  for _, q in ipairs(M.signOutline(p.arrow)) do low = math.min(low, q[2]) end
  for i, t in ipairs(p.tables or {}) do
    local z = low - M.TABLE_GAP - (i - 1) * (M.TABLE_SIZE + M.TABLE_GAP)
    out[i] = { shape = 'rt_table_' .. t.road .. '_' .. ('abcd'):sub(t.turn % 4 + 1, t.turn % 4 + 1), pos = M.toWorld(p, 0, 0, z) }
  end
  return out
end

function M.boardOutline(p)
  local w = M.boardWidth(p.lanes) / 2
  return { { -w, 0 }, { w, 0 }, { w, -M.BOARD_H }, { -w, -M.BOARD_H } }
end

-- the pieces of a board: { { shape, pos, k = length scale of a post } ... }
function M.boardParts(p)
  local out, w, divider = {}, M.boardWidth(p.lanes), 'rt_board_divider'
  for _, a in ipairs(p.lanes) do if isNew(a) then divider = 'rt_board_dividerTop' end end
  local function part(shape, x, y, z, k) out[#out + 1] = { shape = shape, pos = M.toWorld(p, x, y, z), k = k } end
  part('rt_board_capLeft', w / 2 - M.BOARD_CAP / 2, 0, 0)
  part('rt_board_capRight', -w / 2 + M.BOARD_CAP / 2, 0, 0)
  local x = w / 2 - M.BOARD_CAP
  for i, arrow in ipairs(p.lanes) do
    if i > 1 then part(divider, x - M.BOARD_DIV / 2, 0, 0); x = x - M.BOARD_DIV end
    part('rt_board_' .. arrow, x - panelWidth(arrow) / 2, 0, 0); x = x - panelWidth(arrow)
  end
  if p.post then
    for _, at in ipairs(#p.lanes > 2 and { -w / 3, w / 3 } or { 0 }) do
      part('rt_pole', at, -M.POLE_R - 0.002, -M.BOARD_H - p.post, (p.post + 0.9 * M.BOARD_H) / M.POLE_LEN)
    end
  end
  return out
end

-- blue lane sign of a head: head.sign = { on, arrow, x, y, z, side }: x, y, z = m from its usual place,
-- in the head's own frame (+x = the driver's left, +y = out towards the traffic). The usual place is at
-- the driver's left of the light; signs saved without `side` have it above the light until ticked again.
function M.setSign(net, headId, fields)
  local h = L(net).heads[headId]
  if not h then error('no such head ' .. tostring(headId)) end
  local old = h.sign
  local s = { on = true, arrow = 'straight', x = 0, y = 0, z = 0 }
  for k, v in pairs(old or {}) do s[k] = v end
  if not old then s.side = true
  elseif not old.side and not old.on and fields and fields.on then s.side, s.x, s.y, s.z = true, 0, 0, 0 end
  for k, v in pairs(fields or {}) do s[k] = v end
  h.sign = s
end

-- world position of the sign's top-centre back, nil without a sign
function M.signPos(head)
  local s = head.sign
  if not (s and s.on) then return nil end
  if not s.side then return M.toWorld(head, s.x, s.y + 0.02, s.z + M.SIGN_SIZE + 0.05) end
  local top = -0.03
  local edge = M.housing(head).w / 2
  local low = top - M.SIGN_SIZE
  -- an arrow lamp / plate at that height (one-lens lights): outside it
  if head.sideLeft and M.sideZ(head) > low then edge = M.sideX(head) + M.sideHousing().w / 2 end
  if head.plateLeft and M.greenZ(head) + M.PLATE_H / 2 > low then edge = edge + M.PLATE_W end
  return M.toWorld(head, edge + 0.06 + M.SIGN_SIZE / 2 + s.x, s.y + 0.02, top + s.z)
end

-- ---------- props ----------
-- kinds: pole, arm, gantry (length); sign (arrow = a lane sign's arrow, 'priority' or 'yield', or lanes = a board;
-- pos = top-centre back, faces like a head);
-- truss: post 1 at pos, height above it; second = true: post 2 stands `span` m along the heading
-- (local +x) with its foot foot2 m higher / lower; connected = true: a beam joins the tops.
-- design 'lattice' (default) or 'bent': round poles that bend over the road, each reaching `arm` m.
M.TRUSS_W, M.TRUSS_MODULE = 0.4, 2.0
M.BEND_R = 1.5                                       -- m: radius of a bent pole's curve
M.BEND_R0, M.BEND_R1, M.BEND_TIP = 0.11, 0.10, 0.055 -- m: pipe radius of the column, arm root, arm tip
local LIMITS = { height = { 1, 15 }, span = { 1, 60 }, arm = { M.BEND_R + 0.2, 20 } }
function M.minSpan(p) return p.design == 'bent' and 2 * M.BEND_R + 0.5 or LIMITS.span[1] end
function M.addProp(net, kind, pos, heading)
  local id = newId(net, 'p')
  L(net).props[id] = { id = id, kind = kind, pos = copyPos(pos), heading = heading or 0, length = 4 }
  local p = L(net).props[id]
  if kind == 'truss' then p.height, p.second, p.span, p.foot2, p.connected, p.design, p.arm = 6, false, 10, 0, false, 'lattice', 6
  elseif kind == 'sign' then p.arrow = 'straight' end
  return id
end

function M.setProp(net, id, fields)
  local p = L(net).props[id]
  if not p then error('no such prop ' .. tostring(id)) end
  for k, v in pairs(fields) do
    if k == 'pos' then v = copyPos(v) end
    if LIMITS[k] then v = math.max(LIMITS[k][1], math.min(LIMITS[k][2], v)) end
    if k ~= 'id' then p[k] = v end
  end
  if p.kind == 'truss' then
    local bent = p.design == 'bent'
    if bent then p.height = math.max(M.BEND_R + 1, p.height) end
    p.span = math.max(M.minSpan(p), p.span)
    p.foot2 = math.max(-10, math.min(p.height - (bent and M.BEND_R + 0.6 or 1), p.foot2 or 0))
    if not p.second then p.connected = false end
  end
end

-- point on a truss: u m along it from post 1, at height z above post 1's foot
function M.trussPoint(p, u, z)
  local r = math.rad(p.heading or 0)
  return { x = p.pos.x + math.cos(r) * u, y = p.pos.y + math.sin(r) * u, z = p.pos.z + z }
end

-- stand post 2 at a world position (level with post 1): turns the truss about post 1 and sets the span
function M.setTrussEnd(net, id, pos)
  local p = L(net).props[id]
  local dx, dy = pos.x - p.pos.x, pos.y - p.pos.y
  local d = math.sqrt(dx * dx + dy * dy)
  if d < 1e-3 then return end
  M.setProp(net, id, { heading = math.deg(math.atan2(dy, dx)) % 360, span = d })
end

-- reach of a bent pole's arms, shortened evenly while the posts are too close for both
function M.trussArms(p)
  local a = p.arm or 6
  if not p.second then return a, 0 end
  a = math.min(a, p.span / 2)
  return a, a
end

-- height of the beam's axis above post 1's foot
function M.beamZ(p) return p.height - (p.design == 'bent' and M.BEND_R1 or M.TRUSS_W / 2) end

-- u of the nearest place on the beam that can carry a light, and the beam's half thickness there;
-- nil when there is nothing to hang it on
function M.beamAt(p, u)
  if p.design ~= 'bent' then
    if not p.second then return nil end
    return math.max(0, math.min(p.span, u)), M.TRUSS_W / 2
  end
  if p.connected then return math.max(M.BEND_R, math.min(p.span - M.BEND_R, u)), M.BEND_R1 end
  local a = M.trussArms(p)
  local far = p.second and u > p.span / 2
  local v = math.max(M.BEND_R, math.min(a - 0.2, far and p.span - u or u))
  local half = M.BEND_R1 + (M.BEND_TIP - M.BEND_R1) * (v - M.BEND_R) / (a - M.BEND_R)
  return far and p.span - v or v, half
end

-- the lines a truss is drawn and picked by: { { u1, z1, u2, z2, part = 2 for post 2, beam, guide } ... }
function M.trussLines(p)
  local out = {}
  local function add(u1, z1, u2, z2, o)
    o = o or {}
    o[1], o[2], o[3], o[4] = u1, z1, u2, z2
    out[#out + 1] = o
  end
  if p.design ~= 'bent' then
    add(0, 0, 0, p.height)
    if p.second then
      add(p.span, p.foot2, p.span, p.height, { part = 2 })
      -- before it is connected: a guide shows where the beam will be
      add(0, p.height, p.span, p.height, { beam = true, guide = not p.connected })
    end
    return out
  end
  local z, R = M.beamZ(p), M.BEND_R
  local function post(u0, dir, foot, arm, part)
    add(u0, foot, u0, z - R, { part = part })
    for i = 1, 4 do
      local a, b = math.pi / 8 * (i - 1), math.pi / 8 * i
      add(u0 + dir * R * (1 - math.cos(a)), z - R + R * math.sin(a),
        u0 + dir * R * (1 - math.cos(b)), z - R + R * math.sin(b), { part = part })
    end
    if not p.connected then add(u0 + dir * R, z, u0 + dir * arm, z, { part = part }) end
  end
  local a1, a2 = M.trussArms(p)
  post(0, 1, 0, a1)
  if p.second then
    post(p.span, -1, p.foot2, a2, 2)
    if p.connected then add(R, z, p.span - R, z, { beam = true })
    else add(a1, z, p.span - a2, z, { beam = true, guide = true }) end
  end
  return out
end

-- a post, pole or bent pole's column within maxD of pos: its place and half thickness, or nil
function M.postNear(net, pos, maxD)
  local best, bestD, half
  local function try(q, h)
    local d = math.sqrt((q.x - pos.x) ^ 2 + (q.y - pos.y) ^ 2)
    if d <= maxD and (not bestD or d < bestD) then best, bestD, half = q, d, h end
  end
  for _, id in ipairs(sortedKeys(L(net).props)) do
    local p = L(net).props[id]
    if p.kind == 'pole' then try(p.pos, 0.057)
    elseif p.kind == 'truss' then
      local h = p.design == 'bent' and M.BEND_R0 or M.TRUSS_W / 2
      try(p.pos, h)
      if p.second then try(M.trussPoint(p, p.span, 0), h) end
    end
  end
  return best, half
end

local function bentParts(p)
  local out, z, R = {}, M.beamZ(p), M.BEND_R
  local function part(shape, axis, k, u, h, turn)
    out[#out + 1] = { shape = shape, axis = axis, k = k, pos = M.trussPoint(p, u, h), turn = turn }
  end
  local function post(u, foot, arm, turn)
    part('rt_bendFoot', 'z', 1, u, foot, turn)
    part('rt_bendPost', 'z', z - R - foot, u, foot, turn)
    part('rt_bendCurve', 'z', 1, u, z - R, turn)
    if not p.connected then part('rt_bendArm', 'x', arm - R, u + (turn == 0 and R or -R), z, turn) end
  end
  local a1, a2 = M.trussArms(p)
  post(0, 0, a1, 0)
  if p.second then post(p.span, p.foot2, a2, 180) end
  if p.connected then part('rt_bendBeam', 'x', p.span - 2 * R, R, z, 0) end
  return out
end

-- the modules a truss is built from: { { shape, pos, axis = 'x'|'z', k = length scale, turn = degrees
-- added to the truss's heading } ... }
function M.trussParts(p)
  if p.design == 'bent' then return bentParts(p) end
  local out = {}
  local function run(shape, axis, len, at)
    local n = math.max(1, math.floor(len / M.TRUSS_MODULE + 0.5))
    for i = 0, n - 1 do out[#out + 1] = { shape = shape, axis = axis, k = len / n / M.TRUSS_MODULE, pos = at(len * i / n) } end
  end
  local function post(u, foot)
    out[#out + 1] = { shape = 'rt_trussFoot', axis = 'z', k = 1, pos = M.trussPoint(p, u, foot) }
    run('rt_trussPost', 'z', p.height - foot, function(z) return M.trussPoint(p, u, foot + z) end)
  end
  post(0, 0)
  if p.second then post(p.span, p.foot2) end
  if p.second and p.connected and p.span > M.TRUSS_W + 0.1 then
    run('rt_truss', 'x', p.span - M.TRUSS_W, function(x)
      return M.trussPoint(p, M.TRUSS_W / 2 + x, p.height - M.TRUSS_W / 2) end)
  end
  return out
end

-- Put a light on the front of a truss beam: same place along it, level with the beam, facing the side
-- it faces now. The light stays its own object.
function M.alignToTruss(net, trussId, headId)
  local p, h = L(net).props[trussId], L(net).heads[headId]
  local r = math.rad(p.heading or 0)
  local ux, uy = math.cos(r), math.sin(r)
  local fx, fy = M.forward(h.heading)
  local side = (fx * -uy + fy * ux) >= 0 and 1 or -1
  local u = (h.pos.x - p.pos.x) * ux + (h.pos.y - p.pos.y) * uy
  local at, half = M.beamAt(p, u)
  if not at then return end
  local q = M.trussPoint(p, at, M.beamZ(p) + M.housing(h).h / 2)
  local off = side * (half + 0.02)
  M.setHead(net, headId, { pos = { x = q.x - uy * off, y = q.y + ux * off, z = q.z },
    heading = ((p.heading or 0) + (side == 1 and 0 or 180)) % 360 })
end

function M.removeProp(net, id) L(net).props[id] = nil end

-- ---------- groups & Flows ----------
function M.applyPreset(group, code)
  local p = PRESETS[code]
  if not p then error('unknown preset ' .. tostring(code)) end
  group.timing.rightOnRed = nil
  for k, v in pairs(p) do group.timing[k] = v end
  group.preset = code
end

function M.addGroup(net, name)
  local id = newId(net, 'g')
  local timing = {}
  for k, v in pairs(TIMING_LT) do timing[k] = v end
  L(net).groups[id] = { id = id, name = name or ('Junction ' .. id:sub(2)), mode = 'normal', preset = 'LT',
    timing = timing, flows = {}, restFlow = nil, mainFlows = {}, sideRule = 'yield',
    nightOverrides = {}, schedule = { on = true, startH = 23, endH = 5 } }
  return id
end

function M.removeGroup(net, id)
  if not L(net).groups[id] then return end
  for _, hid in ipairs(sortedKeys(L(net).heads)) do
    if L(net).heads[hid].groupId == id then M.removeFromGroup(net, hid) end
  end
  L(net).groups[id] = nil
end

function M.addToGroup(net, groupId, headId)
  local h = L(net).heads[headId]
  if not (h and L(net).groups[groupId]) then error('bad head or group') end
  if h.groupId and h.groupId ~= groupId then M.removeFromGroup(net, headId) end
  h.groupId = groupId
end

local function group(net, groupId)
  local g = L(net).groups[groupId]
  if not g then error('no such group ' .. tostring(groupId)) end
  return g
end

local function findFlow(g, flowId)
  for i, f in ipairs(g.flows) do if f.id == flowId then return f, i end end
end

local function flowName(g)
  local used = {}
  for _, f in ipairs(g.flows) do used[f.name] = true end
  for i = 1, 1000 do
    local n = (i <= 26) and ('Flow ' .. string.char(64 + i)) or ('Flow ' .. i)
    if not used[n] then return n end
  end
end

function M.addFlow(net, groupId, sectionIds, name)
  local g = group(net, groupId)
  local id = newId(net, 'f')
  local secs, seen = {}, {}
  for _, s in ipairs(sectionIds or {}) do
    if not seen[s] then secs[#secs + 1] = s; seen[s] = true end
  end
  g.flows[#g.flows + 1] = { id = id, name = name or flowName(g), sections = secs, greenS = 20 }
  return id
end

function M.setFlow(net, groupId, flowId, fields)
  local f = findFlow(group(net, groupId), flowId)
  if not f then error('no such flow ' .. tostring(flowId)) end
  for k, v in pairs(fields) do
    if k == 'sections' then v = { unpack(v) } end
    if k ~= 'id' then f[k] = v end
  end
end

function M.removeFlow(net, groupId, flowId)
  local g = group(net, groupId)
  local _, i = findFlow(g, flowId)
  if not i then return end
  table.remove(g.flows, i)
  if g.restFlow == flowId then g.restFlow = nil end
  for j = #g.mainFlows, 1, -1 do
    if g.mainFlows[j] == flowId then table.remove(g.mainFlows, j) end
  end
end

function M.flowAddSection(net, groupId, flowId, sectionId)
  local f = findFlow(group(net, groupId), flowId)
  if not f then error('no such flow ' .. tostring(flowId)) end
  for _, s in ipairs(f.sections) do if s == sectionId then return end end
  f.sections[#f.sections + 1] = sectionId
end

function M.flowRemoveSection(net, groupId, flowId, sectionId)
  local f = findFlow(group(net, groupId), flowId)
  if not f then return end
  for i = #f.sections, 1, -1 do
    if f.sections[i] == sectionId then table.remove(f.sections, i) end
  end
end

-- ---------- sections ----------
function M.sections(net, headId)
  local h = L(net).heads[headId]
  if not h then return {} end
  local out = { headId .. ':main' }
  if h.sideLeft then out[#out + 1] = headId .. ':left' end
  if h.sideRight then out[#out + 1] = headId .. ':right' end
  return out
end

function M.sectionInfo(net, sectionId)
  local headId, part = tostring(sectionId):match('^(.-):(%a+)$')
  local h = headId and L(net).heads[headId]
  if not h then return nil end
  if part == 'left' or part == 'right' then
    if not (part == 'left' and h.sideLeft or part == 'right' and h.sideRight) then return nil end
    return { headId = headId, part = part, arrow = true, sideBox = true, plate = nil }
  elseif part ~= 'main' then
    return nil
  end
  local arrow = (h.kind == 'arrowOnly')
  if not arrow then
    for _, l in ipairs(h.lenses) do if ARROWS[l] then arrow = true end end
  end
  local plate
  if h.plateLeft and h.plateRight then plate = 'both'
  elseif h.plateLeft then plate = 'left'
  elseif h.plateRight then plate = 'right' end
  return { headId = headId, part = 'main', arrow = arrow, sideBox = false, plate = plate }
end

-- ---------- links ----------
function M.link(net, connId, sectionId)
  if not net.connectors[connId] then error('no such connector ' .. tostring(connId)) end
  if not M.sectionInfo(net, sectionId) then error('no such section ' .. tostring(sectionId)) end
  L(net).links[connId] = sectionId
  L(net).extraLinks[connId] = nil
end

function M.unlink(net, connId) L(net).links[connId], L(net).extraLinks[connId] = nil, nil end

-- every section linked to a connector, the deciding one first
function M.sectionsOf(net, connId)
  local out = {}
  if L(net).links[connId] then out[1] = L(net).links[connId] end
  for _, sid in ipairs(L(net).extraLinks[connId] or {}) do out[#out + 1] = sid end
  return out
end

-- connectors a section is linked to (sorted)
function M.connectorsOf(net, sectionId)
  local out = {}
  for _, cid in ipairs(sortedKeys(L(net).links)) do
    for _, sid in ipairs(M.sectionsOf(net, cid)) do
      if sid == sectionId then out[#out + 1] = cid; break end
    end
  end
  return out
end

-- take one section off a connector; the next one becomes the deciding section
function M.unlinkSection(net, connId, sectionId)
  local keep = {}
  for _, sid in ipairs(M.sectionsOf(net, connId)) do if sid ~= sectionId then keep[#keep + 1] = sid end end
  L(net).links[connId] = table.remove(keep, 1)
  L(net).extraLinks[connId] = #keep > 0 and keep or nil
end

-- sections that must show the same signal as sectionId: linked to the same connector, directly or
-- through another shared one (sorted, sectionId included)
function M.siblings(net, sectionId)
  local seen, queue = { [sectionId] = true }, { sectionId }
  local i = 1
  while queue[i] do
    for _, cid in ipairs(M.connectorsOf(net, queue[i])) do
      for _, sid in ipairs(M.sectionsOf(net, cid)) do
        if not seen[sid] then seen[sid] = true; queue[#queue + 1] = sid end
      end
    end
    i = i + 1
  end
  table.sort(queue)
  return queue
end

-- Link one more section to a connector that may already have some. The heads end up in one group and
-- in the same Flows. A head that belongs to another junction is refused (moving it would drop its links).
function M.linkAlso(net, connId, sectionId)
  local first = L(net).links[connId]
  if not first then
    M.link(net, connId, sectionId)
  else
    local info = M.sectionInfo(net, sectionId)
    if not info then error('no such section ' .. tostring(sectionId)) end
    for _, sid in ipairs(M.sectionsOf(net, connId)) do if sid == sectionId then return end end
    local g1 = M.groupOfConnector(net, connId)
    local g2 = L(net).heads[info.headId].groupId
    if g1 and g2 and g1 ~= g2 then
      error('that light belongs to ' .. L(net).groups[g2].name .. ', the connector to ' .. L(net).groups[g1].name)
    end
    local extra = L(net).extraLinks[connId] or {}
    extra[#extra + 1] = sectionId
    L(net).extraLinks[connId] = extra
  end
  M.syncSection(net, sectionId)
end

-- put all siblings of a section into the group and Flows that any of them is in
function M.syncSection(net, sectionId)
  local sibs = M.siblings(net, sectionId)
  if #sibs < 2 then return end
  local gid
  for _, sid in ipairs(sibs) do
    local info = M.sectionInfo(net, sid)
    gid = gid or (info and L(net).heads[info.headId].groupId)
  end
  if not gid then return end
  local isSib = {}
  for _, sid in ipairs(sibs) do
    isSib[sid] = true
    local h = L(net).heads[sid:match('^(.-):')]
    if h and not h.groupId then h.groupId = gid end
  end
  for _, f in ipairs(L(net).groups[gid].flows) do
    local has = false
    for _, sid in ipairs(f.sections) do if isSib[sid] then has = true end end
    if has then for _, sid in ipairs(sibs) do M.flowAddSection(net, gid, f.id, sid) end end
  end
end

function M.groupOfConnector(net, connId)
  local sid = L(net).links[connId]
  local info = sid and M.sectionInfo(net, sid)
  local h = info and L(net).heads[info.headId]
  return h and h.groupId or nil
end

function M.pruneConnectors(net)
  for cid in pairs(L(net).links) do
    if not net.connectors[cid] then M.unlink(net, cid) end
  end
  for _, g in pairs(L(net).groups) do
    for cid in pairs(g.nightOverrides) do
      if not net.connectors[cid] then g.nightOverrides[cid] = nil end
    end
  end
end

-- ---------- warnings ----------
-- 'h3:main' -> 'Light 3', 'h3:left' -> 'Light 3 left arrow'
function M.sectionLabel(sectionId)
  local n, part = tostring(sectionId):match('^h(%d+):(%a+)$')
  if not n then return tostring(sectionId) end
  return 'Light ' .. n .. (part == 'left' and ' left arrow' or part == 'right' and ' right arrow' or '')
end

-- 'Flow A + Flow B' of an entry of flowOfSections
function M.flowNames(e)
  local out = {}
  for i, f in ipairs(e.all) do out[i] = f.name end
  return table.concat(out, ' + ')
end

-- colours that tell the Flows of one junction apart (cyan is left out: it marks the selection)
M.FLOW_COLORS = { { 1, 0.4, 0.75 }, { 0.4, 0.6, 1 }, { 1, 0.55, 0.15 }, { 0.6, 1, 0.8 }, { 0.65, 0.5, 1 }, { 0.85, 0.75, 0.55 } }
function M.flowColor(index) return M.FLOW_COLORS[(index - 1) % #M.FLOW_COLORS + 1] end

-- [sectionId] = { groupId, flowId, name, index, color, all } of the first Flow a section is in; all = { { id, name }, ... }:
-- every Flow it is in
function M.flowOfSections(net)
  local out = {}
  for _, gid in ipairs(sortedKeys(L(net).groups)) do
    for i, f in ipairs(L(net).groups[gid].flows) do
      for _, sid in ipairs(f.sections) do
        out[sid] = out[sid] or { groupId = gid, flowId = f.id, name = f.name, index = i, color = M.flowColor(i), all = {} }
        table.insert(out[sid].all, { id = f.id, name = f.name })
      end
    end
  end
  return out
end

local CROSS_KINDS = { crossing = true, join = true, sameTarget = true }

function M.warnings(net, conflictsIndex)
  local out = {}
  local l = L(net)
  for _, gid in ipairs(sortedKeys(l.groups)) do
    local g = l.groups[gid]
    for _, f in ipairs(g.flows) do
      local inFlow = {}
      for _, s in ipairs(f.sections) do inFlow[s] = true end
      local protected = {}
      for _, cid in ipairs(sortedKeys(l.links)) do
        local sid = l.links[cid]
        local info = inFlow[sid] and M.sectionInfo(net, sid)
        if info and info.part == 'main' and not info.sideBox and not info.plate then
          protected[#protected + 1] = cid
        end
      end
      local isProt = {}
      for _, cid in ipairs(protected) do isProt[cid] = true end
      for i, c1 in ipairs(protected) do
        local seen = {}
        for _, e in ipairs((conflictsIndex and conflictsIndex[c1]) or {}) do
          local c2 = e.otherId
          if CROSS_KINDS[e.kind] and e.otherKind == 'conn' and isProt[c2] and not seen[c2] then
            seen[c2] = true
            local later = false
            for j = i + 1, #protected do if protected[j] == c2 then later = true end end
            if later then
              out[#out + 1] = g.name .. ' ' .. f.name .. ': ' .. c1 .. ' and ' .. c2 .. ' cross while both green'
            end
          end
        end
      end
    end
  end
  return out
end

-- ---------- geometry (shared by the editor model and the overlay) ----------
-- Heading is degrees counter-clockwise from +y; lenses face (fx, fy) = (-sin h, cos h).
-- Housing-local frame (see tools/gen_lights.py): origin top-centre of the back, +y out of the
-- lenses, +x = the viewer's left (the viewer faces the lenses), z up.
M.SIDE_SCALE = 0.85  -- arrow lamp and arrow plate against the full-size models
M.PLATE_W, M.PLATE_H = 0.45 * M.SIDE_SCALE, 0.30 * M.SIDE_SCALE -- arrow plate (tools/gen_lights.py)
M.TOUCH = 0.01       -- m: arrow lamp and plate reach this far into their neighbour, so no gap shows

function M.forward(heading)
  local r = math.rad(heading or 0)
  return -math.sin(r), math.cos(r)
end

-- housing-local point -> world
function M.toWorld(head, lx, ly, lz)
  local r = math.rad(head.heading or 0)
  local c, s = math.cos(r), math.sin(r)
  return { x = head.pos.x + lx * c - ly * s, y = head.pos.y + lx * s + ly * c, z = head.pos.z + lz }
end

local LENS_COLORS = {
  [1] = { 'green' }, [2] = { 'red', 'green' }, [3] = { 'red', 'amber', 'green' },
}

-- size and lens centres of a housing with n lenses scaled by k (matches gen_lights.housing)
local function housingOf(n, k)
  local w, d, cap, pitch = 0.38 * k, 0.25 * k, 0.02 * k, 0.36 * k
  local out = { w = w, d = d, h = n * pitch + 2 * cap, r = 0.15 * k, lenses = {} }
  for i = 1, n do
    out.lenses[i] = { x = 0, y = d + 0.002, z = -(cap + pitch * (i - 1) + pitch / 2), color = LENS_COLORS[n][i] }
  end
  return out
end

-- main housing of a head: { w, d, h, r, lenses = {{x,y,z,color}} }
function M.housing(head)
  if head.kind == 'pedestrian' then return housingOf(2, 2 / 3) end
  if head.kind == 'arrowOnly' or #head.lenses < 2 then return housingOf(1, 1) end
  return housingOf(3, 1)
end

-- housing of a side box (one lens)
function M.sideHousing() return housingOf(1, M.SIDE_SCALE) end

-- local x of the left side box's centre (the right one's is the negative): it touches the main housing
function M.sideX(head) return (M.housing(head).w + M.sideHousing().w) / 2 - M.TOUCH end

-- height of the green lens (local z), where the arrow lamp and the arrow plate are centred
function M.greenZ(head)
  local ls = M.housing(head).lenses
  return ls[#ls].z
end
-- local z of a side box's top, so that its lens is level with the green one
function M.sideZ(head) return M.greenZ(head) - M.sideHousing().lenses[1].z end

return M
