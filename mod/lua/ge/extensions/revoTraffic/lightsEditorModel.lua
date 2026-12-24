-- Lights-tab tools for the RevoTraffic editor. Pure: no BeamNG globals, no imgui.
-- Works on the same model table as editorModel (model.net, model.selection, model.status, M.touch) and adds:
--   model.tool      'placeHead' | 'placeProp' | 'selectLight' | 'link' | 'unlink' (shared with the Roads tools)
--   model.lightSel  { headId, ... } multi-selection (input of newGroup / flowAddSelected)
--   model.multi     true while the glue sees Ctrl held: clicks toggle heads in lightSel / keep a link pending
--   model.pendingLink  sectionId waiting for its connector (link tool); model.pendingMore = more of them
--   model.lockLights   true: clicks select only, nothing can be dragged
--   model.headOpts  lights.addHead opts for placed heads; model.propKind  'truss'|'bentPole'|'sign'|'laneBoard'|'prioritySign'|'pole'|'arm'|'gantry' for placeProp
-- Selection kinds written here: head, prop, group, flow ({kind='flow', id, groupId}).
local vec = require('revoTraffic/vec')
local network = require('revoTraffic/network')
local spline = require('revoTraffic/spline')
local lights = require('revoTraffic/lights')
local connectors = require('revoTraffic/connectors')
local laneSigns = require('revoTraffic/laneSigns')
local editorModel = require('revoTraffic/editorModel')
local M = {}

M.TOOLS = { 'placeHead', 'placeProp', 'suggestSigns', 'selectLight', 'link', 'unlink' }
M.HEAD_HEIGHT = 5.5   -- m above the clicked ground point (top of the housing)
M.SIGN_HEIGHT = 3.5   -- m: top of a priority sign above the clicked ground point
M.LANE_REACH = 30     -- m: farthest lane a placed head will face

local function touch(model, kind) editorModel.touch(model, kind) end
local function distXY(a, b) local dx, dy = a.x - b.x, a.y - b.y return math.sqrt(dx * dx + dy * dy) end
local STATUS = { -- tool guidance, shown until a click has something of its own to say
  placeHead = 'Click to place a signal head over the road; it faces the nearest lane\'s traffic.',
  placeProp = 'Click to place it. Truss: click where the first post stands.',
  suggestSigns = 'Click a road before the junction, where the sign should stand. Ctrl+click: add the lanes of a road beside it.',
  selectLight = 'Click a light to select it (Ctrl+click: several). Drag to move, Shift+drag for height, Esc to put it back.',
  link = 'Click a light (Ctrl+click: several), then the connector they control.',
  unlink = 'Click a connector to take all its lights off. For one light only: click the light first, then the connector.',
}
M.STATUS = STATUS

function M.setTool(model, tool)
  model.tool = tool
  model.draft, model.drag, model.pendingLane, model.pendingConn, model.snapHint = {}, nil, nil, nil, nil
  model.pendingLink, model.pendingMore = nil, nil
  model.lightSel = model.lightSel or {}
  model.status = STATUS[tool]
  touch(model)
end

-- heading (degrees) of a head whose lenses face against travel direction t
local function headingFacing(t)
  return math.deg(math.atan2(t.x, -t.y)) -- forward = (-sin h, cos h) = -t
end

-- nearest lane to p within M.LANE_REACH: lane, s, tangent
local function nearestLane(model, p, laneId)
  local net = model.net
  local best, bestS, bestD
  local function try(lane)
    if lane and #lane.poly.pts >= 2 then
      local s, d = editorModel.closestXY(lane.poly, p)
      if not bestD or d < bestD then best, bestS, bestD = lane, s, d end
    end
  end
  if laneId then try(network.lane(net, laneId))
  else
    for rid in pairs(net.roads) do
      for _, lid in ipairs(network.lanes(net, rid)) do try(network.lane(net, lid)) end
    end
  end
  if not best or (not laneId and bestD > M.LANE_REACH) then return nil end
  return best, bestS, spline.tangentAt(best.poly, math.min(bestS, best.poly.length - 1e-6))
end

-- ---------------------------------------------------------------- picking
-- pick(model, pos, radius) -> { kind = 'head', id } | { kind = 'section', id = '<head>:left' } | { kind = 'prop', id } | nil
-- a head of a folded junction is not drawn, so it cannot be clicked either
local function headIds(l)
  local k = {}
  for id, h in pairs(l.heads) do
    local g = h.groupId and l.groups[h.groupId]
    if not (g and g.folded) then k[#k + 1] = id end
  end
  table.sort(k)
  return k
end

-- The part of a head nearest to pos (main housing or a side box) wins; heads before props.
function M.pick(model, pos, radius)
  radius = radius or 1.5
  local l = model.net.lights
  if not l then return nil end
  local best, bestD = nil, math.huge
  for _, id in ipairs(headIds(l)) do
    local h = l.heads[id]
    local parts = { { pos = h.pos, hit = { kind = 'head', id = id } } }
    if h.sideLeft then
      parts[#parts + 1] = { pos = lights.toWorld(h, lights.sideX(h), 0, 0), hit = { kind = 'section', id = id .. ':left' } }
    end
    if h.sideRight then
      parts[#parts + 1] = { pos = lights.toWorld(h, -lights.sideX(h), 0, 0), hit = { kind = 'section', id = id .. ':right' } }
    end
    for _, part in ipairs(parts) do
      local d = distXY(part.pos, pos)
      if d <= radius and d < bestD then best, bestD = part.hit, d end
    end
  end
  if best then return best end
  local ids = {}
  for id in pairs(l.props) do ids[#ids + 1] = id end
  table.sort(ids)
  for _, id in ipairs(ids) do
    local d = distXY(l.props[id].pos, pos)
    if d <= radius and d < bestD then best, bestD = { kind = 'prop', id = id }, d end
  end
  return best
end

-- Pick by the camera ray, so the light itself is what you click, wherever the ground behind it is.
-- ray = { pos, dir (unit) }. Same result as pick.
function M.pickRay(model, ray)
  local l = model.net.lights
  if not l then return nil end
  local best, bestQ
  local function try(p, size, hit)
    local rel = vec.sub(p, ray.pos)
    local depth = vec.dot(rel, ray.dir)
    if depth <= 0.2 then return end
    local off = vec.dist(rel, vec.scale(ray.dir, depth))
    if off <= size + 0.012 * depth then
      local q = off / depth
      if not bestQ or q < bestQ - 1e-9 then best, bestQ = hit, q end
    end
  end
  local function ids(t) local k = {}; for id in pairs(t) do k[#k + 1] = id end table.sort(k); return k end
  for _, id in ipairs(headIds(l)) do
    local h = l.heads[id]
    local function box(spec, ox, hit, oz)
      for _, ln in ipairs(spec.lenses) do try(lights.toWorld(h, ox + ln.x, ln.y, (oz or 0) + ln.z), 0.25, hit) end
    end
    box(lights.housing(h), 0, { kind = 'head', id = id })
    if h.sideLeft then box(lights.sideHousing(), lights.sideX(h), { kind = 'section', id = id .. ':left' }, lights.sideZ(h)) end
    if h.sideRight then box(lights.sideHousing(), -lights.sideX(h), { kind = 'section', id = id .. ':right' }, lights.sideZ(h)) end
    local sp = lights.signPos(h)
    if sp then try(vec.new(sp.x, sp.y, sp.z - lights.SIGN_SIZE / 2), 0.35, { kind = 'head', id = id }) end
  end
  if best then return best end
  for _, id in ipairs(ids(l.props)) do
    local p = l.props[id]
    local r = math.rad(p.heading or 0)
    local n = math.max(1, math.ceil((p.length or 0) / 0.5))
    if p.kind == 'truss' then
      local function along(u1, z1, u2, z2, hit)
        local m = math.max(1, math.ceil((math.abs(u2 - u1) + math.abs(z2 - z1)) / 0.5))
        for i = 0, m do try(lights.trussPoint(p, u1 + (u2 - u1) * i / m, z1 + (z2 - z1) * i / m), 0.3, hit) end
      end
      for _, q in ipairs(lights.trussLines(p)) do
        local e = q.beam and 0.6 or 0 -- a beam's ends belong to the posts
        if not q.guide then along(q[1] + e, q[2], q[3] - e, q[4], { kind = 'prop', id = id, part = q.part }) end
      end
      n = -1
    elseif p.kind == 'sign' then
      if p.lanes then
        local w = lights.boardWidth(p.lanes)
        local n = math.max(1, math.floor(w / 0.7 + 0.5))
        for i = 1, n do
          local x = (i - (n + 1) / 2) * w / n
          try(lights.toWorld(p, x, 0, -lights.BOARD_H / 2), 0.45, { kind = 'prop', id = id })
        end
      else
        try(vec.new(p.pos.x, p.pos.y, p.pos.z - lights.SIGN_SIZE / 2), 0.35, { kind = 'prop', id = id })
        for _, q in ipairs(lights.tableParts(p)) do
          try(vec.new(q.pos.x, q.pos.y, q.pos.z - lights.TABLE_SIZE / 2), 0.3, { kind = 'prop', id = id })
        end
      end
      n = -1
    end
    for i = 0, n do
      local a = (p.length or 0) * i / n
      local q = p.kind == 'pole' and vec.new(p.pos.x, p.pos.y, p.pos.z + a)
        or vec.new(p.pos.x + math.cos(r) * a, p.pos.y + math.sin(r) * a, p.pos.z)
      try(q, 0.25, { kind = 'prop', id = id })
    end
  end
  return best
end

-- ---------------------------------------------------------------- placing
local function selectSingle(model, kind, id)
  model.selection = { kind = kind, id = id }
  model.lightSel = (kind == 'head') and { id } or {}
end

local function placeHead(model, pos)
  local net = model.net
  local lane, _, t = nearestLane(model, pos)
  local heading = lane and headingFacing(t) or 0
  local id = lights.addHead(net, vec.new(pos.x, pos.y, (pos.z or 0) + M.HEAD_HEIGHT), heading, model.headOpts)
  selectSingle(model, 'head', id)
  return id
end

local function placeProp(model, pos)
  local net, kind = model.net, model.propKind or 'truss'
  local fields
  if kind == 'bentPole' then kind, fields = 'truss', { design = 'bent' }
  elseif kind == 'prioritySign' then kind, fields = 'sign', { arrow = 'priority' }
  elseif kind == 'laneBoard' then kind, fields = 'sign', { lanes = { 'straight', 'straight' }, post = lights.BOARD_POST } end
  local lane, s, t = nearestLane(model, pos)
  local p, heading = vec.new(pos.x, pos.y, pos.z or 0), 0
  if kind == 'sign' then
    local board = fields and fields.lanes
    p.z = p.z + (board and lights.BOARD_POST + lights.BOARD_H or fields and M.SIGN_HEIGHT or M.HEAD_HEIGHT)
    heading = lane and headingFacing(t) or 0
    local post, half = lights.postNear(net, pos, 1)
    if fields and post and not board then -- on the front of the pole
      local fx, fy = lights.forward(heading)
      p.x, p.y = post.x + fx * (half + 0.01), post.y + fy * (half + 0.01)
    end
  elseif kind == 'truss' and lane then -- points across the road, away from the side it stands on
    local q = spline.pointAt(lane.poly, s)
    local nx, ny = -t.y, t.x
    if (q.x - p.x) * nx + (q.y - p.y) * ny < 0 then nx, ny = -nx, -ny end
    heading = math.deg(math.atan2(ny, nx)) % 360
  end
  local id = lights.addProp(net, kind, p, heading)
  if fields then lights.setProp(net, id, fields) end
  if kind == 'truss' then -- one click = one truss; the next click may drag it
    M.setTool(model, 'selectLight')
    model.status = 'Post 1 stands. Press Duplicate below for the second post.'
  end
  selectSingle(model, 'prop', id)
  return id
end

-- ---------------------------------------------------------------- lane signs from the connectors
-- model.plan = the signs just suggested: { lanes = { { lane, s, arrow, at = m to the driver's right } }, o, t (point and
-- direction of travel), style = 'pole' | 'hang' | 'each', props = { [id] = the prop it made } }. Another style replaces them.
local ROAD_REACH = 5      -- m: a click farther from every lane is no click on a road
local SIDE_GAP = 0.5      -- m between the road and a board beside it
local HANG_HEIGHT = 6     -- m: top of a pole put up for signs over the road
local TRUSS_REACH = 15    -- m along the road: an existing truss this near is used

-- the live plan, nil once an undo, a delete or another network took its signs away
function M.signPlan(model)
  local plan, l = model.plan, model.net.lights
  if not plan then return nil end
  for id, p in pairs(plan.props) do
    if not l or l.props[id] ~= p then model.plan = nil; return nil end
  end
  return plan
end

-- u of every lateral place (m to the driver's right) on a beam that can carry signs there, or nil
local function onBeam(p, plan, right, ats)
  if p.kind ~= 'truss' then return nil end
  local r = math.rad(p.heading or 0)
  local ux, uy = math.cos(r), math.sin(r)
  if math.abs(ux * right.x + uy * right.y) < 0.8 then return nil end
  local us, half = {}, nil
  for i, at in ipairs(ats) do
    local x, y = plan.o.x + right.x * at - p.pos.x, plan.o.y + right.y * at - p.pos.y
    local u = x * ux + y * uy
    local q, h = lights.beamAt(p, u)
    if not q or math.abs(q - u) > 0.3 or math.abs(-x * uy + y * ux) > TRUSS_REACH then return nil end
    us[i], half = u, math.max(half or 0, h)
  end
  return us, half
end

local function buildSigns(model, plan, ground)
  local net = model.net
  local lanes, t = plan.lanes, plan.t
  local right = vec.new(t.y, -t.x, 0)
  local side = net.drivingSide == 'left' and -1 or 1 -- signs stand at the outer side of the road
  local last = side == 1 and lanes[#lanes] or lanes[1]
  local edge = last.at + side * network.lane(net, last.lane).width / 2
  local mid = (lanes[1].at + lanes[#lanes].at) / 2
  local heading = headingFacing(t)
  local fx, fy = lights.forward(heading)
  plan.props = {}
  local function onGround(at)
    local x, y = plan.o.x + right.x * at, plan.o.y + right.y * at
    return vec.new(x, y, ground and ground.z(x, y, plan.o.z) or plan.o.z)
  end
  local function put(kind, pos, h, fields)
    local id = lights.addProp(net, kind, pos, h)
    lights.setProp(net, id, fields)
    plan.props[id] = net.lights.props[id]
    return id
  end
  local function watch(from, to)
    if plan.manual then return nil end -- arrows chosen by hand are not checked against the lanes
    local out = {}
    for i = from, to do out[#out + 1] = { lane = lanes[i].lane, s = lanes[i].s } end
    return out
  end
  local arrows = {}
  for i, l in ipairs(lanes) do
    arrows[i] = l.arrow or 'straight'
    if plan.style == 'each' and lights.isNewLane(arrows[i]) then arrows[i] = 'straight' end -- only a board can show it
  end
  local w, select = lights.boardWidth(arrows), nil
  if plan.style == 'pole' then
    local pos = onGround(edge + side * (SIDE_GAP + w / 2))
    pos.z = pos.z + lights.BOARD_POST + lights.BOARD_H
    select = put('sign', pos, heading, { lanes = arrows, post = lights.BOARD_POST, from = watch(1, #lanes) })
  else
    local each, ats = plan.style == 'each', {}
    if each then for i, l in ipairs(lanes) do ats[i] = l.at end else ats[1] = mid end
    local beam, us, half
    for id, p in pairs(net.lights and net.lights.props or {}) do
      if not beam or id < beam.id then
        local u, h = onBeam(p, plan, right, ats)
        if u then beam, us, half = p, u, h end
      end
    end
    if not beam then
      local at = edge + side
      local far = each and math.abs(at - (side == 1 and lanes[1] or lanes[#lanes]).at) + lights.SIGN_SIZE / 2 or math.abs(at - mid) + w / 2
      local id = put('truss', onGround(at), math.deg(math.atan2(-side * right.y, -side * right.x)) % 360,
        { design = 'bent', height = HANG_HEIGHT, arm = far })
      beam = net.lights.props[id]
      us, half = onBeam(beam, plan, right, ats)
      if not us then error('the road is too wide for one pole; put up a truss first') end
    end
    for i, u in ipairs(us) do
      local pos = lights.trussPoint(beam, u, lights.beamZ(beam) + (each and lights.SIGN_SIZE or lights.BOARD_H) / 2)
      pos = vec.new(pos.x + fx * (half + 0.02), pos.y + fy * (half + 0.02), pos.z)
      local id = put('sign', pos, heading, each and { arrow = arrows[i], from = watch(i, i) } or { lanes = arrows, from = watch(1, #lanes) })
      select = select or id
    end
  end
  selectSingle(model, 'prop', select)
end

-- show the suggested signs in another way: 'pole' (board at the roadside), 'hang' (board over the road), 'each' (a small
-- sign over each lane). Returns the ids to rebuild: the ones taken away and the new ones
function M.signStyle(model, style, ground)
  local plan = M.signPlan(model)
  if not plan then return {} end
  local ids, was = {}, plan.style
  local function clear()
    for id in pairs(plan.props) do lights.removeProp(model.net, id); ids[#ids + 1] = id end
  end
  clear()
  plan.style = style
  local ok, err = pcall(buildSigns, model, plan, ground)
  if not ok then -- back to what stood there
    clear()
    plan.style = was
    buildSigns(model, plan, ground)
    model.status = tostring(err):gsub('^.-:%d+: ', '')
  end
  for id in pairs(plan.props) do ids[#ids + 1] = id end
  touch(model)
  return ids
end

local function suggestSigns(model, pos, ground)
  local net = model.net
  local lane, s, t = nearestLane(model, pos)
  local o = lane and spline.pointAt(lane.poly, s)
  if not o or distXY(o, pos) > ROAD_REACH then model.status = 'No lane here: click on a road.'; return {} end
  local old = M.signPlan(model)
  local lanes = laneSigns.lanesAt(net, lane.id, s)
  local has, same = {}, old ~= nil
  for _, l in ipairs(lanes) do has[l.lane] = true end
  if old and model.multi then -- the lanes of one more road; the sign stays where it is
    for _, l in ipairs(old.lanes) do if not has[l.lane] then lanes[#lanes + 1] = l end end
    o, t = old.o, old.t
  elseif old then
    for _, l in ipairs(old.lanes) do same = same and has[l.lane] end
    same = same and #old.lanes == #lanes
  end
  local n = math.sqrt(t.x * t.x + t.y * t.y)
  t = vec.new(t.x / n, t.y / n, 0)
  local open = {}
  for _, l in ipairs(lanes) do
    local q = spline.pointAt(network.lane(net, l.lane).poly, l.s)
    l.at = (q.x - o.x) * t.y - (q.y - o.y) * t.x
    l.arrow = laneSigns.arrow(net, l.lane, l.s)
  end
  table.sort(lanes, function(a, b) return a.at < b.at end)
  for i, l in ipairs(lanes) do if not l.arrow then open[#open + 1] = 'Lane ' .. i end end
  model.plan = { lanes = lanes, o = o, t = t, style = old and old.style or 'pole', props = same and old.props or {} }
  local ids = M.signStyle(model, model.plan.style, ground)
  if #open > 0 then
    model.status = table.concat(open, ', ') .. (#open == 1 and ' has' or ' have') .. ' no connector yet (counted from the left): choose the arrow yourself.'
  end
  return ids
end

-- arrow of one lane of a sign, chosen by hand; it is no longer compared with the connectors
function M.setLaneArrow(model, id, i, arrow)
  local p = model.net.lights.props[id]
  if p.lanes then p.lanes[i] = arrow else p.arrow = arrow end
  p.from = nil
  local plan = M.signPlan(model)
  if plan and plan.props[id] then
    plan.manual = true
    if p.lanes then plan.lanes[i].arrow = arrow end
  end
  touch(model)
end

-- one lane more (+1) or less (-1) at the right of a board
function M.setBoardLanes(model, id, d)
  local p = model.net.lights.props[id]
  if d > 0 and #p.lanes < 8 then p.lanes[#p.lanes + 1] = 'straight'
  elseif d < 0 and #p.lanes > 1 then p.lanes[#p.lanes] = nil end
  p.from, model.plan = nil, nil
  touch(model)
end

-- main road tables under a priority / yield sign (lights.tableParts)
function M.addTable(model, id)
  local p = model.net.lights.props[id]
  p.tables = p.tables or {}
  -- the usual ones: the main road turns off, or it passes in front of the one who yields
  p.tables[#p.tables + 1] = p.arrow == 'yield' and { road = 'straight', turn = 1 } or { road = 'turn', turn = 0 }
  touch(model)
end
function M.removeTable(model, id, i) table.remove(model.net.lights.props[id].tables, i); touch(model) end
function M.setTable(model, id, i, road) model.net.lights.props[id].tables[i].road = road; touch(model) end
function M.rotateTable(model, id, i)
  local t = model.net.lights.props[id].tables[i]
  t.turn = (t.turn + 1) % 4
  touch(model)
end

-- what a sign should show now: { arrow per lane }, and whether it does; nil without lanes to compare with
local function signNow(net, p)
  if not p.from then return nil end
  local out, ok = {}, true
  for i, f in ipairs(p.from) do
    local shown = p.lanes and p.lanes[i] or p.arrow
    out[i] = laneSigns.arrow(net, f.lane, f.s) or shown
    ok = ok and out[i] == shown
  end
  return out, ok
end

function M.matchLanes(model, id)
  local p = model.net.lights.props[id]
  local now = signNow(model.net, p)
  if not now then return end
  if p.lanes then p.lanes = now else p.arrow = now[1] end
  local plan = M.signPlan(model)
  if plan and plan.props[id] and p.lanes then for i, a in ipairs(now) do plan.lanes[i].arrow = a end end
  touch(model)
end

-- put an existing head above the end of a lane, facing the cars that arrive on it
function M.snapOverLaneEnd(model, headId, laneId)
  local net = model.net
  if not (net.lights and net.lights.heads[headId]) then return false end
  local lane = network.lane(net, laneId)
  if not (lane and #lane.poly.pts >= 2) then return false end
  local _, _, t = nearestLane(model, lane.poly.pts[#lane.poly.pts], laneId)
  local e = lane.poly.pts[#lane.poly.pts]
  lights.setHead(net, headId, { pos = vec.new(e.x, e.y, e.z + M.HEAD_HEIGHT), heading = headingFacing(t) })
  touch(model)
  return true
end

-- head above the lane end nearest to it (within M.LANE_REACH, horizontal distance)
function M.snapToNearestLaneEnd(model, headId)
  local net = model.net
  local h = net.lights and net.lights.heads[headId]
  if not h then return false end
  local best, bestD
  for rid in pairs(net.roads) do
    for _, lid in ipairs(network.lanes(net, rid)) do
      local lane = network.lane(net, lid)
      if lane and #lane.poly.pts >= 2 then
        local d = distXY(lane.poly.pts[#lane.poly.pts], h.pos)
        if d <= M.LANE_REACH and (not bestD or d < bestD or (d == bestD and lid < best)) then best, bestD = lid, d end
      end
    end
  end
  return best and M.snapOverLaneEnd(model, headId, best) or false
end

-- ---------------------------------------------------------------- head / prop options
-- heading (degrees, kept in 0..360) of the selected head or prop; returns its id, or nil
function M.setHeading(model, deg)
  local sel, l = model.selection, model.net.lights
  if not (sel and l and tonumber(deg)) then return nil end
  deg = tonumber(deg) % 360
  if sel.kind == 'head' and l.heads[sel.id] then lights.setHead(model.net, sel.id, { heading = deg })
  elseif sel.kind == 'prop' and l.props[sel.id] then lights.setProp(model.net, sel.id, { heading = deg })
  else return nil end
  touch(model)
  return sel.id
end

-- ---------------------------------------------------------------- trusses and lane signs
function M.setProp(model, id, fields)
  lights.setProp(model.net, id, fields)
  touch(model)
end

-- step `right` m to the right (as seen by the camera) for post 2; it stays level. Past post 1 it goes
-- on at the other side.
function M.moveTrussEnd(model, id, right, cam)
  local p = model.net.lights.props[id]
  local r = math.rad(p.heading or 0)
  local dir = 1
  if cam then -- right of the view towards post 1 = (dy, -dx)
    local dx, dy = p.pos.x - cam.x, p.pos.y - cam.y
    if math.cos(r) * dy - math.sin(r) * dx < 0 then dir = -1 end
  end
  local span = p.span + right * dir
  if span < lights.minSpan(p) then lights.setProp(model.net, id, { span = lights.minSpan(p), heading = (p.heading + 180) % 360 })
  else lights.setProp(model.net, id, { span = span }) end
  touch(model)
end

-- nearest truss with a beam or arm within maxD of a head (level distance to the beam line), or nil
function M.trussNear(model, headId, maxD)
  local l = model.net.lights
  local h = l and l.heads[headId]
  local best, bestD
  for id, p in pairs(h and l.props or {}) do
    if p.kind == 'truss' then
      local r = math.rad(p.heading or 0)
      local u = (h.pos.x - p.pos.x) * math.cos(r) + (h.pos.y - p.pos.y) * math.sin(r)
      local at = lights.beamAt(p, u)
      local d = at and distXY(h.pos, lights.trussPoint(p, at, 0))
      if d and d <= (maxD or 15) and (not bestD or d < bestD) then best, bestD = id, d end
    end
  end
  return best
end

-- put the selected lights on the front of the truss nearest to each; returns the moved ids
function M.alignToTruss(model)
  local ids, before = {}, {}
  for _, hid in ipairs(model.lightSel or {}) do
    local tid = M.trussNear(model, hid)
    if tid then
      local h = model.net.lights.heads[hid]
      before[hid] = { x = h.pos.x, y = h.pos.y, z = h.pos.z, heading = h.heading }
      lights.alignToTruss(model.net, tid, hid)
      ids[#ids + 1] = hid
    end
  end
  if #ids > 0 then model.lastMove = before end
  touch(model)
  return ids
end

function M.setSign(model, headId, fields)
  lights.setSign(model.net, headId, fields)
  touch(model)
end

-- step a light's sign as its driver sees it: right (+) / left, out to the traffic (+) / in, up (+) / down
function M.nudgeSign(model, headId, right, out, up)
  local s = model.net.lights.heads[headId].sign
  M.setSign(model, headId, { x = s.x - right, y = s.y + out, z = s.z + up })
end

-- change a head's kind; its lenses go back to that kind's defaults
function M.setHeadKind(model, headId, kind)
  lights.setHead(model.net, headId, { kind = kind, lenses = lights.defaultLenses(kind) })
  touch(model)
end

function M.setHead(model, headId, fields)
  lights.setHead(model.net, headId, fields)
  touch(model)
end

-- ---------------------------------------------------------------- tools
local function connectorOf(model, pos, radius)
  local hit = editorModel.pick(model, pos, radius)
  if hit and (hit.kind == 'connector' or hit.kind == 'joinHandle' or hit.kind == 'ctrlPoint') then return hit.id end
end

local function sectionOf(hit) return hit.kind == 'head' and hit.id .. ':main' or hit.id end

-- sections waiting for their connector: pendingLink is the last one, pendingMore the others
local function pendingSections(model)
  local out = {}
  for _, sid in ipairs(model.pendingMore or {}) do out[#out + 1] = sid end
  if model.pendingLink then out[#out + 1] = model.pendingLink end
  return out
end
M.pendingSections = pendingSections

local function labels(sids)
  local out = {}
  for _, sid in ipairs(sids) do out[#out + 1] = lights.sectionLabel(sid) end
  return table.concat(out, ', ')
end
M.labels = labels

-- start linking with every selected head at once (main lights)
function M.startLink(model)
  local sel = {}
  for _, hid in ipairs(model.lightSel or {}) do
    if model.net.lights.heads[hid] then sel[#sel + 1] = hid .. ':main' end
  end
  M.setTool(model, 'link')
  if #sel > 0 then
    model.pendingLink = table.remove(sel)
    model.pendingMore = sel
    model.status = 'Now click a connector for ' .. labels(pendingSections(model)) .. '.'
  end
end

local function pendHead(model, sid)
  if model.multi and model.pendingLink then -- Ctrl+click: one more light for the same connector
    local more = {}
    for _, x in ipairs(pendingSections(model)) do if x ~= sid then more[#more + 1] = x end end
    model.pendingMore = more
  else
    model.pendingMore = {}
  end
  model.pendingLink = sid
  model.status = 'Now click a connector for ' .. labels(pendingSections(model)) .. '.'
end

local function linkTo(model, cid)
  local net = model.net
  local done = {}
  for _, sid in ipairs(pendingSections(model)) do
    local ok, err = pcall(lights.linkAlso, net, cid, sid)
    if not ok then
      model.status = lights.sectionLabel(sid) .. ' not linked: ' .. tostring(err):gsub('^.-:%d+: ', '')
      return
    end
    done[#done + 1] = sid
  end
  model.status = string.format('Linked %s to %s (%d light%s on it now)', cid, labels(done), #lights.sectionsOf(net, cid),
    #lights.sectionsOf(net, cid) == 1 and '' or 's') .. (model.multi and '. Click more connectors, or another light.' or '.')
  if not model.multi then model.pendingLink, model.pendingMore = nil, nil end
end

local function pressLink(model, pos, radius, ray)
  -- a light under the mouse wins: the ground behind it may well be a connector
  local hit = ray and M.pickRay(model, ray)
  if not hit and model.pendingLink and pos then
    local cid = connectorOf(model, pos, radius)
    if cid then linkTo(model, cid); return end
  end
  hit = hit or (pos and M.pick(model, pos, radius))
  if hit and hit.kind ~= 'prop' then
    pendHead(model, sectionOf(hit))
  else
    model.status = model.pendingLink and 'Click a connector (or another light).' or STATUS.link
  end
end

-- nearest connector under the mouse that has lights (with sids: one of these lights); others in the way do not count
local function linkedAt(model, pos, radius, sids)
  local want, best, bestD = {}, nil, radius
  for _, sid in ipairs(sids) do want[sid] = true end
  for cid in pairs(model.net.lights and model.net.lights.links or {}) do
    local ok = #sids == 0
    for _, sid in ipairs(lights.sectionsOf(model.net, cid)) do ok = ok or want[sid] or false end
    if ok and model.net.connectors[cid] then
      local _, d = spline.closestS(connectors.geometry(model.net, cid), pos)
      if d < bestD or d == bestD and (not best or cid < best) then best, bestD = cid, d end
    end
  end
  return best
end

local function pressUnlink(model, pos, radius, ray)
  local hit = ray and M.pickRay(model, ray)
  local sids = pendingSections(model)
  local cid = not hit and pos and linkedAt(model, pos, radius, sids)
  if cid then
    if #sids == 0 then
      sids = lights.sectionsOf(model.net, cid)
      lights.unlink(model.net, cid)
    else for _, sid in ipairs(sids) do lights.unlinkSection(model.net, cid, sid) end end
    model.status = string.format('Unlinked %s from %s.', cid, labels(sids))
    if not model.multi then model.pendingLink, model.pendingMore = nil, nil end
    return
  end
  hit = hit or (pos and M.pick(model, pos, radius))
  if hit and hit.kind ~= 'prop' then
    pendHead(model, sectionOf(hit))
    model.status = 'Now click the connector to take ' .. labels(pendingSections(model)) .. ' off.'
  elseif pos and connectorOf(model, pos, radius) then
    model.status = #sids > 0 and 'That connector is not linked to ' .. labels(sids) .. '.' or 'That connector has no lights.'
  else model.status = STATUS.unlink end
end

-- take the selected heads (arrow sections too) off every connector; returns how many links went
function M.unlinkSelected(model)
  local n = 0
  for _, hid in ipairs(model.lightSel or {}) do
    if model.net.lights.heads[hid] then
      for _, sid in ipairs(lights.sections(model.net, hid)) do
        for _, cid in ipairs(lights.connectorsOf(model.net, sid)) do lights.unlinkSection(model.net, cid, sid); n = n + 1 end
      end
    end
  end
  model.status = n > 0 and string.format('Unlinked from %d connector%s.', n, n == 1 and '' or 's') or 'The selected lights had no connector.'
  touch(model)
  return n
end

-- ---------------------------------------------------------------- selecting and moving
local function posOf(model, id, part)
  local l = model.net.lights
  local tr = part == 2 and l.props[id]
  if tr then return lights.trussPoint(tr, tr.span, 0) end
  local o = l.heads[id] or l.props[id]
  return o and o.pos
end

-- post of a board moved to p: straight up or down it gets longer or shorter, its foot stays on the ground
local function postAfter(prop, p)
  if not prop.post or math.abs(p.x - prop.pos.x) + math.abs(p.y - prop.pos.y) > 1e-6 then return prop.post end
  return math.max(0.1, prop.post + p.z - prop.pos.z)
end

local function moveTo(model, id, p, part)
  local l = model.net.lights
  if part == 2 then if l.props[id] then lights.setTrussEnd(model.net, id, p) end
  elseif l.heads[id] then lights.setHead(model.net, id, { pos = p, heading = p.heading })
  elseif l.props[id] then lights.setProp(model.net, id, { pos = p, post = postAfter(l.props[id], p) }) end
end

local function startDrag(model, kind, ids, ray, part)
  if model.lockLights then return end
  local d = { kind = kind, id = ids[1], ids = ids, from = {}, ray = ray, part = part }
  for _, id in ipairs(ids) do
    local p = posOf(model, id, part)
    d.from[id] = vec.new(p.x, p.y, p.z)
    d.from[id].part = part
    d.from[id].foot2 = (model.net.lights.props[id] or {}).foot2
  end
  d.z = d.from[d.id].z
  model.drag = d
end

local function pressSelect(model, pos, radius, ray)
  local hit = (ray and M.pickRay(model, ray)) or (pos and M.pick(model, pos, radius))
  model.lightSel = model.lightSel or {}
  if not hit then
    if not model.multi then model.selection, model.lightSel = nil, {} end
    return
  end
  if hit.kind == 'prop' then
    selectSingle(model, 'prop', hit.id)
    startDrag(model, 'lightProp', { hit.id }, ray, hit.part)
    return
  end
  local headId = (hit.kind == 'head') and hit.id or hit.id:match('^(.-):')
  local at
  for i, id in ipairs(model.lightSel) do if id == headId then at = i end end
  if model.multi then
    if at then -- Ctrl+click on a selected head takes it out; nothing to drag
      table.remove(model.lightSel, at)
      local last = model.lightSel[#model.lightSel]
      model.selection = last and { kind = 'head', id = last } or nil
      return
    end
    model.lightSel[#model.lightSel + 1] = headId
    model.selection = { kind = 'head', id = headId }
    startDrag(model, 'lightHead', { headId }, ray)
  elseif at and #model.lightSel > 1 then
    -- one of several selected heads: dragging moves them all, a plain click selects just this one
    local ids = { headId }
    for _, id in ipairs(model.lightSel) do
      if id ~= headId and model.net.lights.heads[id] then ids[#ids + 1] = id end
    end
    startDrag(model, 'lightHead', ids, ray)
    if model.drag then model.drag.clickSelects = headId else selectSingle(model, 'head', headId) end
  else
    selectSingle(model, 'head', headId)
    startDrag(model, 'lightHead', { headId }, ray)
  end
end

-- pos = ground point under the mouse (nil over the sky), ray = { pos, dir } camera ray (optional)
-- returns the ids of signs that came, went or moved with a click of Suggest lane signs
function M.press(model, pos, radius, ray, ground)
  model.status = STATUS[model.tool]
  local tool = model.tool
  if tool == 'placeHead' and pos then placeHead(model, pos)
  elseif tool == 'placeProp' and pos then
    placeProp(model, pos)
  elseif tool == 'suggestSigns' and pos then return suggestSigns(model, pos, ground)
  elseif tool == 'selectLight' then pressSelect(model, pos, radius, ray)
  elseif tool == 'link' then pressLink(model, pos, radius, ray)
  elseif tool == 'unlink' then pressUnlink(model, pos, radius, ray)
  end
  touch(model)
end

local MAX_REACH = 400 -- m along the ray
local FLAT = 0.12     -- |dir.z| below this: too flat a view to aim at a horizontal plane

-- where the ray meets the horizontal plane at height z, or nil
local function onLevel(ray, z)
  if math.abs(ray.dir.z) < 1e-6 then return nil end
  local t = (z - ray.pos.z) / ray.dir.z
  if t <= 0 or t > MAX_REACH then return nil end
  return vec.add(ray.pos, vec.scale(ray.dir, t))
end

-- where the ray meets the upright plane through p that faces the camera, and that plane's sideways axis
local function onUpright(ray, p, face)
  local nx, ny = p.x - face.x, p.y - face.y
  local n = math.sqrt(nx * nx + ny * ny)
  if n < 0.1 then return nil end
  nx, ny = nx / n, ny / n
  local along = ray.dir.x * nx + ray.dir.y * ny
  if along < 1e-3 then return nil end
  local t = ((p.x - ray.pos.x) * nx + (p.y - ray.pos.y) * ny) / along
  if t <= 0 or t > MAX_REACH then return nil end
  return vec.add(ray.pos, vec.scale(ray.dir, t)), vec.new(-ny, nx, 0)
end

-- ---------------------------------------------------------------- standing on the ground
-- ground = { hit = function(ray, max) -> point | nil, z = function(x, y, near) -> height | nil } (the game's, or a test's)
local REACH_MIN, REACH_X = 80, 2 -- a drag goes no further from the camera than this many m, or x where it began

-- the second post follows the ground too
local function standPost2(model, id, ground)
  local p = model.net.lights.props[id]
  if not (p.kind == 'truss' and p.second) then return end
  local e = lights.trussPoint(p, p.span, p.foot2 or 0)
  local z = ground.z(e.x, e.y, p.pos.z)
  if z then lights.setProp(model.net, id, { foot2 = z - p.pos.z }) end
end

-- m a prop keeps above the ground: posts stand on it, signs stay at their height
local function clearance(p, from, ground)
  if p.kind == 'truss' then return 0 end
  local z = ground.z(from.x, from.y, from.z)
  local up = z and from.z - z or -1
  return up >= -0.05 and up or p.kind == 'sign' and M.SIGN_HEIGHT or 0
end

-- the foot follows the mouse over the ground: aim at the foot, turned by as much as the mouse turned since the press
local function dragOnGround(model, d, ray, ground)
  local p, from = model.net.lights.props[d.id], d.from[d.id]
  d.up = d.up or clearance(p, from, ground)
  local toFoot = vec.sub(vec.new(from.x, from.y, from.z - d.up), d.ray.pos)
  local far = vec.len(toFoot)
  local function yaw(v) return math.atan2(v.y, v.x) end
  local function pitch(v) return math.atan2(v.z, math.sqrt(v.x * v.x + v.y * v.y)) end
  local a = yaw(toFoot) + yaw(ray.dir) - yaw(d.ray.dir)
  local b = math.max(-1.5, math.min(1.5, pitch(toFoot) + pitch(ray.dir) - pitch(d.ray.dir)))
  local dir = vec.new(math.cos(a) * math.cos(b), math.sin(a) * math.cos(b), math.sin(b))
  local q = ground.hit({ pos = ray.pos, dir = dir }, math.min(MAX_REACH, math.max(REACH_MIN, REACH_X * far)))
  if not q then return false end
  local z = ground.z(q.x, q.y, q.z) or q.z
  if d.part == 2 then lights.setTrussEnd(model.net, d.id, q)
  else lights.setProp(model.net, d.id, { pos = vec.new(q.x, q.y, z + d.up) }) end
  standPost2(model, d.id, ground)
  return true
end

-- put a truss, pole or sign (back) on the ground, where it is or at pos. Returns the moved ids
function M.toGround(model, id, ground, pos)
  local p = model.net.lights.props[id]
  local at = p and (pos or p.pos)
  local z = at and ground.z(at.x, at.y, at.z)
  if not z then return {} end
  local up = clearance(p, p.pos, ground)
  model.lastMove = { [id] = vec.new(p.pos.x, p.pos.y, p.pos.z) }
  model.lastMove[id].foot2 = p.foot2
  lights.setProp(model.net, id, { pos = vec.new(at.x, at.y, z + up) })
  standPost2(model, id, ground)
  touch(model)
  return { id }
end

-- Move what was grabbed by as much as the mouse moved, so it never jumps to the pointer.
-- With a ray: level movement, or height only when `upright` (Shift). Without: straight to pos.
-- With ground, posts and signs follow the ground instead of a level plane.
function M.drag(model, pos, ray, upright, ground)
  local d = model.drag
  if not d then return end
  local l = model.net.lights
  if not (l and posOf(model, d.id, d.part)) then model.drag = nil; return end
  local off
  local function moved()
    if d.moved then return end
    d.moved = true
    local before = {}
    for _, id in ipairs(d.ids) do before[id] = d.from[id] end
    model.lastMove = before
  end
  if ground and ray and d.ray and d.kind == 'lightProp' and not upright and d.upright == nil then
    d.onGround = true
    if dragOnGround(model, d, ray, ground) then moved(); touch(model) end
    return
  end
  if ray and d.ray then
    upright = upright and true or false
    if d.upright == nil then d.upright = not d.onGround and upright end
    if d.upright ~= upright then -- Shift pressed or released half way: go on from here
      for _, id in ipairs(d.ids) do local p = posOf(model, id, d.part); if p then d.from[id] = vec.new(p.x, p.y, p.z); d.from[id].part = d.part end end
      d.ray, d.upright = ray, upright
    end
    local p0 = d.from[d.id]
    if upright then
      local a, b = onUpright(d.ray, p0, d.ray.pos), onUpright(ray, p0, d.ray.pos)
      if a and b then off = vec.new(0, 0, b.z - a.z) end
    elseif math.abs(d.ray.dir.z) < FLAT then -- looking along the road: only sideways is certain
      local a, side = onUpright(d.ray, p0, d.ray.pos)
      local b = onUpright(ray, p0, d.ray.pos)
      if a and b then
        local k = (b.x - a.x) * side.x + (b.y - a.y) * side.y
        off = vec.new(side.x * k, side.y * k, 0)
      end
    else
      local a, b = onLevel(d.ray, p0.z), onLevel(ray, p0.z)
      local far = math.max(REACH_MIN, REACH_X * vec.dist(p0, ray.pos)) -- a flat view must not throw it to the horizon
      if a and b and vec.dist(b, ray.pos) <= far then off = vec.new(b.x - a.x, b.y - a.y, 0) end
    end
  elseif pos then
    off = vec.new(pos.x - d.from[d.id].x, pos.y - d.from[d.id].y, 0)
  end
  if not off then return end
  for _, id in ipairs(d.ids) do
    local f = d.from[id]
    moveTo(model, id, vec.new(f.x + off.x, f.y + off.y, f.z + off.z), d.part)
  end
  moved()
  touch(model)
end

-- returns the ids of moved lights / props (for a rebuild)
function M.release(model)
  local d = model.drag
  model.drag = nil
  if d and not d.moved and d.clickSelects then selectSingle(model, 'head', d.clickSelects) end
  touch(model)
  return d and d.moved and d.ids or {}
end

local function restore(model, before)
  local l, ids = model.net.lights, {}
  for id, p in pairs(before or {}) do
    if l.heads[id] or l.props[id] then
      moveTo(model, id, p, p.part); ids[#ids + 1] = id
      if p.foot2 and l.props[id] then lights.setProp(model.net, id, { foot2 = p.foot2 }) end
    end
  end
  table.sort(ids)
  touch(model)
  return ids
end

-- Escape while dragging: back where it was
function M.cancelDrag(model)
  local d = model.drag
  model.drag = nil
  if d and d.moved then model.lastMove = nil; return restore(model, d.from) end
  return {}
end

-- put the last moved lights back; returns their ids
function M.undoMove(model)
  local before = model.lastMove
  model.lastMove = nil
  return restore(model, before)
end

-- Move the selected heads (or prop) in steps, as a driver facing the first one sees it:
-- right (+) / left, closer (+) / away, up (+) / down. Returns the moved ids.
-- A truss has no front: with cam its directions are those of the camera's side.
function M.nudge(model, right, closer, up, cam)
  local l, sel = model.net.lights, model.selection
  local ids = {}
  if sel and sel.kind == 'prop' and l.props[sel.id] then ids[1] = sel.id
  else for _, id in ipairs(model.lightSel or {}) do if l.heads[id] then ids[#ids + 1] = id end end end
  if #ids == 0 then return ids end
  local r = math.rad((l.heads[ids[1]] or l.props[ids[1]]).heading or 0)
  local c, s = math.cos(r), math.sin(r)
  local pr = l.props[ids[1]]
  if pr and pr.kind == 'truss' and cam and (cam.x - pr.pos.x) * -s + (cam.y - pr.pos.y) * c < 0 then
    right, closer = -right, -closer
  end
  local dx, dy = -right * c - closer * s, -right * s + closer * c -- local +x is the driver's left, +y towards them
  local before = {}
  for _, id in ipairs(ids) do local p = posOf(model, id); before[id] = vec.new(p.x, p.y, p.z) end
  model.lastMove = before
  for _, id in ipairs(ids) do
    local p = before[id]
    local fields = { pos = vec.new(p.x + dx, p.y + dy, p.z + up) }
    if l.props[id] then fields.post = postAfter(l.props[id], fields.pos) end
    if l.heads[id] then lights.setHead(model.net, id, fields) else lights.setProp(model.net, id, fields) end
  end
  touch(model)
  return ids
end

-- ---------------------------------------------------------------- groups & Flows
-- New group named `name`; heads in model.lightSel join it. Returns the group id.
function M.newGroup(model, name)
  local net = model.net
  local gid = lights.addGroup(net, name)
  for _, hid in ipairs(model.lightSel or {}) do
    if net.lights.heads[hid] then lights.addToGroup(net, gid, hid) end
  end
  model.selection = { kind = 'group', id = gid }
  touch(model)
  return gid
end

-- New Flow without lights; it becomes the selection, the selected lights stay selected.
function M.newFlow(model, groupId, name)
  local fid = lights.addFlow(model.net, groupId, {}, name)
  model.selection = { kind = 'flow', id = fid, groupId = groupId }
  touch(model)
  return fid
end

function M.addSelectedToGroup(model, groupId)
  local net = model.net
  for _, hid in ipairs(model.lightSel or {}) do
    if net.lights.heads[hid] then
      lights.addToGroup(net, groupId, hid)
      for _, sid in ipairs(lights.sections(net, hid)) do lights.syncSection(net, sid) end
    end
  end
  touch(model)
end

-- Put one section (and the lights that share its connectors) into exactly this Flow of its junction;
-- flowId nil = no Flow.
function M.setSectionFlow(model, sectionId, flowId)
  local net = model.net
  local info = lights.sectionInfo(net, sectionId)
  local gid = info and net.lights.heads[info.headId].groupId
  if not gid then return false end
  local sibs = lights.siblings(net, sectionId)
  for _, f in ipairs(net.lights.groups[gid].flows) do
    for _, sid in ipairs(sibs) do
      if f.id == flowId then lights.flowAddSection(net, gid, f.id, sid) else lights.flowRemoveSection(net, gid, f.id, sid) end
    end
  end
  touch(model)
  return true
end

-- put one light or arrow box (and what shares its connectors) into a Flow, next to those it is in already
function M.flowAddSection(model, groupId, flowId, sectionId)
  for _, sid in ipairs(lights.siblings(model.net, sectionId)) do lights.flowAddSection(model.net, groupId, flowId, sid) end
  touch(model)
end

-- Add to flow: the selected lights (and those that share their connectors) join this Flow and stay in the others they
-- are in: then they are green in each of them. A light in no junction
-- joins this one; one of another junction is refused, it would lose its links. An arrow box comes along unless it has a
-- Flow of its own. Returns how many lights were added; the Flow is selected then, and no light any more.
function M.flowAddSelected(model, groupId, flowId)
  local net, done, refused = model.net, {}, {}
  local g = net.lights.groups[groupId]
  local flow
  for _, f in ipairs(g.flows) do if f.id == flowId then flow = f end end
  if not flow then return 0 end
  local function flowsOf(sid)
    local out = {}
    for _, f in ipairs(g.flows) do for _, x in ipairs(f.sections) do if x == sid then out[f.id] = true end end end
    return out
  end
  for _, hid in ipairs(model.lightSel or {}) do
    local h = net.lights.heads[hid]
    if h and h.groupId and h.groupId ~= groupId then
      refused[#refused + 1] = string.format('%s belongs to %s', lights.sectionLabel(hid .. ':main'), net.lights.groups[h.groupId].name)
    elseif h then
      lights.addToGroup(net, groupId, hid)
      local mainFlows, join = flowsOf(hid .. ':main'), {}
      for _, sid in ipairs(lights.sections(net, hid)) do
        lights.syncSection(net, sid) -- lights on the same connector join the junction too
        local own, shared = flowsOf(sid), false
        for fid in pairs(own) do shared = shared or mainFlows[fid] or false end
        if next(own) == nil or shared or sid == hid .. ':main' then join[#join + 1] = sid end
      end
      for _, sid in ipairs(join) do M.flowAddSection(model, groupId, flowId, sid) end
      done[#done + 1] = hid .. ':main'
    end
  end
  if #done > 0 then
    model.selection, model.lightSel = { kind = 'flow', id = flowId, groupId = groupId }, {}
    model.status = 'Added ' .. labels(done) .. ' to ' .. flow.name .. '.'
  elseif #refused == 0 then model.status = 'Select lights in the world first (Ctrl+click: several), then press Add to flow.' end
  if #refused > 0 then model.status = (#done > 0 and model.status .. ' ' or '') .. 'Not added: ' .. table.concat(refused, ', ') .. '.' end
  touch(model)
  return #done
end

-- take one light or arrow box (and what shares its connectors) out of a Flow
function M.flowTakeOut(model, groupId, flowId, sectionId)
  for _, sid in ipairs(lights.siblings(model.net, sectionId)) do lights.flowRemoveSection(model.net, groupId, flowId, sid) end
  touch(model)
end

function M.unlinkSection(model, connId, sectionId)
  lights.unlinkSection(model.net, connId, sectionId)
  touch(model)
end

local function byNumber(a, b)
  local na, nb = tonumber(tostring(a):match('(%d+)')) or 0, tonumber(tostring(b):match('(%d+)')) or 0
  if na ~= nb then return na < nb end
  return tostring(a) < tostring(b)
end

-- What the Lights tab lists, junction by junction:
--   { junctions = { { id, name, mode, heads = {id...}, flows = { { id, name, index, color, sections, conns = {id...} } },
--                     noFlow = { headId... }, todo = { text... } } },
--     loose = { headId... } }     (loose = in no junction). Recomputed when the model changes.
function M.overview(model)
  local c = model.cache.lightOverview
  if c and c.rev == model.rev then return c.value end
  local net = model.net
  local l = net.lights or lights.default()
  local out, byGroup = { junctions = {}, loose = {} }, {}
  local hids = {}
  for hid in pairs(l.heads) do hids[#hids + 1] = hid end
  table.sort(hids, byNumber)
  for _, hid in ipairs(hids) do
    local g = l.heads[hid].groupId
    if g then byGroup[g] = byGroup[g] or {}; table.insert(byGroup[g], hid) else out.loose[#out.loose + 1] = hid end
  end
  local flowOf = lights.flowOfSections(net)
  local connsOf = {}
  for cid in pairs(l.links) do
    for _, sid in ipairs(lights.sectionsOf(net, cid)) do connsOf[sid] = connsOf[sid] or {}; table.insert(connsOf[sid], cid) end
  end
  local gids = {}
  for gid in pairs(l.groups) do gids[#gids + 1] = gid end
  table.sort(gids, byNumber)
  for _, gid in ipairs(gids) do
    local g = l.groups[gid]
    local j = { id = gid, name = g.name, mode = g.mode or 'normal', heads = byGroup[gid] or {}, flows = {}, noFlow = {}, todo = {} }
    local function todo(...) j.todo[#j.todo + 1] = string.format(...) end
    for i, f in ipairs(g.flows) do
      local conns, seen = {}, {}
      for _, sid in ipairs(f.sections) do
        for _, cid in ipairs(connsOf[sid] or {}) do if not seen[cid] then seen[cid] = true; conns[#conns + 1] = cid end end
      end
      table.sort(conns, byNumber)
      j.flows[i] = { id = f.id, name = f.name, index = i, color = lights.flowColor(i), sections = f.sections, conns = conns }
      if #f.sections == 0 then todo('%s has no lights yet: select lights, then press Add to flow next to its name.', f.name) end
    end
    if #j.heads == 0 then todo('No lights here yet: select lights, then click the junction and press Add selected lights.') end
    if #j.heads > 0 and #j.flows == 0 then todo('No flows yet: press + New Flow, select the lights that are green together, press Add to flow.') end
    for _, hid in ipairs(j.heads) do
      if not flowOf[hid .. ':main'] then j.noFlow[#j.noFlow + 1] = hid end
      if not connsOf[hid .. ':main'] and l.heads[hid].kind ~= 'pedestrian' then
        todo('%s controls no connector: use Link.', lights.sectionLabel(hid .. ':main'))
      end
    end
    if #j.flows > 0 and #j.noFlow > 0 then
      todo('%d light%s in no flow.', #j.noFlow, #j.noFlow == 1 and ' is' or 's are')
    end
    out.junctions[#out.junctions + 1] = j
  end
  model.cache.lightOverview = { rev = model.rev, value = out }
  return out
end

-- move a Flow up (delta -1) or down (+1) in the phase order
function M.moveFlow(model, groupId, flowId, delta)
  local flows = model.net.lights.groups[groupId].flows
  for i, f in ipairs(flows) do
    if f.id == flowId then
      local j = i + delta
      if j >= 1 and j <= #flows then flows[i], flows[j] = flows[j], flows[i]; touch(model) end
      return
    end
  end
end

function M.isMainFlow(net, groupId, flowId)
  for _, fid in ipairs(net.lights.groups[groupId].mainFlows or {}) do if fid == flowId then return true end end
  return false
end

function M.setMainFlow(model, groupId, flowId, on)
  local g = model.net.lights.groups[groupId]
  g.mainFlows = g.mainFlows or {}
  for i = #g.mainFlows, 1, -1 do if g.mainFlows[i] == flowId then table.remove(g.mainFlows, i) end end
  if on then g.mainFlows[#g.mainFlows + 1] = flowId end
  touch(model)
end

-- lights.warnings for the window (strings), recomputed when the model changes
function M.warnings(model)
  local c = model.cache.lightWarnings
  if c and c.rev == model.rev then return c.value end
  local v = lights.warnings(model.net, editorModel.conflictIndex(model))
  local props = model.net.lights and model.net.lights.props or {}
  local pids = {}
  for id in pairs(props) do pids[#pids + 1] = id end
  table.sort(pids)
  for _, id in ipairs(pids) do
    local now, ok = signNow(model.net, props[id])
    if now and not ok then
      v[#v + 1] = string.format('%s %s: its arrows no longer match the connectors. Select it and press Match the lanes.',
        props[id].lanes and 'Lane board' or 'Blue lane sign', id:sub(2))
    end
  end
  model.cache.lightWarnings = { rev = model.rev, value = v }
  return v
end

function M.unlinkConnector(model, connId)
  lights.unlink(model.net, connId)
  touch(model)
end

function M.deleteSelection(model)
  local net, sel = model.net, model.selection
  if not (sel and net.lights) then return end
  if sel.kind == 'head' then lights.removeHead(net, sel.id)
  elseif sel.kind == 'prop' then lights.removeProp(net, sel.id)
  elseif sel.kind == 'group' then lights.removeGroup(net, sel.id)
  elseif sel.kind == 'flow' then lights.removeFlow(net, sel.groupId, sel.id)
  else return end
  model.selection, model.lightSel, model.drag, model.pendingLink, model.pendingMore = nil, {}, nil, nil, nil
  touch(model)
end

return M
