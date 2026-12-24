-- Traffic that stays near the player: places on our lanes around the camera, out of its sight, roundabouts and
-- their ways in and out first; and which car that is far away comes back next. Pure: no BeamNG globals.
local vec = require('revoTraffic/vec')
local spline = require('revoTraffic/spline')
local network = require('revoTraffic/network')
local M = {}

M.STEP = 15          -- m between the places looked at on a lane
M.GAP = 15           -- m to any other car, more to one that is coming (its braking distance)
M.BRAKE = 4.5        -- m/s^2
M.AHEAD = 150        -- m: nearest place in the camera's view (at most 0.6 of the radius) ...
M.BEHIND = 60        -- m: ... and out of it
M.VIEW = 0.5         -- cosine of half the angle that counts as view
M.CROWD, M.CROWD_R = 10, 60 -- no more cars go where this many are already within so many metres
M.APPROACH, M.EXIT = 120, 80 -- m of a way into / out of a roundabout that count as belonging to it
M.OUT = 1.25         -- x radius: a car farther away than this comes back
M.EVERY_S = 0.5      -- s between two cars moved
M.REST_S = 5         -- s a car stays where it was put
M.RING_M, M.RING_PIECES = 300, 8 -- a roundabout built from several roads: longest way round, most pieces
M.WEIGHT = { ring = 2, approach = 6, exit = 3, other = 1 }

local function dist(a, b) local dx, dy = a.x - b.x, a.y - b.y; return math.sqrt(dx * dx + dy * dy) end

-- lanes that go round a roundabout: closed one-way roads, or short one-way roads connected in a circle
function M.rings(net, laneIds)
  local rings, next_, oneWay = {}, {}, {}
  for _, id in ipairs(laneIds) do
    local l = network.lane(net, id)
    local r = net.roads[l.roadId]
    if r.lanesFwd == 0 or r.lanesBack == 0 then
      if l.poly.closed then rings[id] = true
      elseif l.poly.length <= M.RING_M then oneWay[id] = l.poly.length end
    end
  end
  for _, c in pairs(net.connectors) do
    if not c.auto and oneWay[c.fromLane] and oneWay[c.toLane] then
      next_[c.fromLane] = next_[c.fromLane] or {}
      next_[c.fromLane][c.toLane] = true
    end
  end
  for id in pairs(next_) do
    if not rings[id] then
      local trail, on = { id }, { [id] = true }
      local function walk(at, len)
        for to in pairs(next_[at] or {}) do
          if to == id then return true end
          if not on[to] and #trail < M.RING_PIECES and len + oneWay[to] <= M.RING_M then
            on[to], trail[#trail + 1] = true, to
            if walk(to, len + oneWay[to]) then return true end
            on[to], trail[#trail] = nil, nil
          end
        end
        return false
      end
      if walk(id, oneWay[id]) then for _, x in ipairs(trail) do rings[x] = true end end
    end
  end
  return rings
end

-- every place a car can be put: { laneId, s, pos, dir, w = weight }
function M.places(net, laneIds, rings)
  local into, from = {}, {}
  for _, c in pairs(net.connectors) do
    if rings[c.toLane] and not rings[c.fromLane] then
      local l = network.lane(net, c.fromLane)
      if l then into[c.fromLane] = into[c.fromLane] or {}; table.insert(into[c.fromLane], c.fromS or l.poly.length) end
    elseif rings[c.fromLane] and not rings[c.toLane] then
      from[c.toLane] = from[c.toLane] or {}; table.insert(from[c.toLane], c.toS or 0)
    end
  end
  local out = {}
  for _, id in ipairs(laneIds) do
    local poly = network.lane(net, id).poly
    local L = poly.length
    if L >= 12 then
      local n = math.max(1, math.floor((L - 12) / M.STEP))
      for i = 0, n do
        local s = poly.closed and L * i / (n + 1) or 5 + (L - 12) * i / n
        local w = rings[id] and M.WEIGHT.ring or M.WEIGHT.other
        for _, e in ipairs(from[id] or {}) do if s >= e and s - e <= M.EXIT then w = math.max(w, M.WEIGHT.exit) end end
        for _, e in ipairs(into[id] or {}) do if e >= s and e - s <= M.APPROACH then w = math.max(w, M.WEIGHT.approach) end end
        out[#out + 1] = { laneId = id, s = s, pos = spline.pointAt(poly, s), dir = spline.tangentAt(poly, s), w = w }
      end
    end
  end
  return out
end

-- how near a place or car may be to the camera without being seen popping up
local function sight(focus, pos, radius)
  local d = dist(pos, focus.pos)
  local f = focus.dir
  local n = f and math.sqrt(f.x * f.x + f.y * f.y) or 0
  local seen = n > 1e-3 and d > 1e-3 and ((pos.x - focus.pos.x) * f.x + (pos.y - focus.pos.y) * f.y) / (n * d) >= M.VIEW
  return seen and math.min(M.AHEAD, 0.6 * radius) or math.min(M.BEHIND, 0.4 * radius), d
end

local function free(p, vehicles, reserved)
  local crowd = 0
  for _, q in ipairs(reserved) do if dist(q, p.pos) < M.GAP then return false end end
  for _, v in ipairs(vehicles) do
    local d = dist(v.pos, p.pos)
    if d < M.CROWD_R then crowd = crowd + 1 end
    if crowd >= M.CROWD then return false end
    local need, vel = M.GAP, v.vel
    if vel and vel.x * (p.pos.x - v.pos.x) + vel.y * (p.pos.y - v.pos.y) > 0 then
      local s = math.sqrt(vel.x * vel.x + vel.y * vel.y)
      need = need + s + s * s / (2 * M.BRAKE)
    end
    if d < need then return false end
  end
  return true
end

-- a place for one more car, nil when there is none
function M.pick(places, focus, radius, vehicles, rng, reserved)
  local list = {}
  for _, p in ipairs(places) do
    if math.abs(p.pos.x - focus.pos.x) <= radius and math.abs(p.pos.y - focus.pos.y) <= radius then
      local min, d = sight(focus, p.pos, radius)
      if d <= radius and d >= min then
        -- towards the player: it will be seen
        local to = (p.dir.x * (focus.pos.x - p.pos.x) + p.dir.y * (focus.pos.y - p.pos.y)) / math.max(d, 1)
        list[#list + 1] = { p = p, key = math.log(math.max(rng(), 1e-9)) / (p.w * (to > 0 and 2 or 1)) }
      end
    end
  end
  table.sort(list, function(a, b) return a.key > b.key end) -- a weighted draw
  for _, x in ipairs(list) do
    if free(x.p, vehicles, reserved) then return { laneId = x.p.laneId, s = x.p.s, pos = x.p.pos, dir = x.p.dir } end
  end
end

-- may this car be moved: ours, and nobody has plans for it
function M.movable(car, directive, now)
  if car.origin ~= 'spawned' or car.off or car.goal then return false end
  if car.respawnedAt and now - car.respawnedAt < M.REST_S then return false end
  local d = directive
  return not (d and (d.off or d.goal or d.race or d.beside or d.hold))
end

-- the farthest car beyond the circle that nobody sees; minDist: another limit than the circle's
function M.farthest(cars, focus, radius, directiveOf, now, minDist)
  local best, bestD
  for id, car in pairs(cars) do
    if car.lastPos and M.movable(car, directiveOf(id), now) then
      local min, d = sight(focus, car.lastPos, math.max(radius, M.AHEAD / 0.6))
      if d > (minDist or radius * M.OUT) and d >= min and (not bestD or d > bestD) then best, bestD = id, d end
    end
  end
  return best
end

return M
