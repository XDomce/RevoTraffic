-- Spline geometry: centripetal Catmull-Rom sampling, arc length, offset,
-- closest point, closed loops. Pure: no BeamNG globals.
-- poly = { pts = {vec...}, s = {cumulative dist...}, length = number, closed = bool }
-- Closed polys repeat the first point as the last point so length covers the loop.
local vec = require('revoTraffic/vec')
local M = {}

local function build(pts, closed)
  local s, acc = { 0 }, 0
  for i = 2, #pts do
    acc = acc + vec.dist(pts[i - 1], pts[i])
    s[i] = acc
  end
  return { pts = pts, s = s, length = acc, closed = closed and true or false }
end

-- Barry-Goldman centripetal Catmull-Rom between p1 and p2, t in [0,1].
local function crPoint(p0, p1, p2, p3, t)
  local function knot(a, b) return math.max(vec.dist(a, b), 1e-6) ^ 0.5 end
  local t0 = 0
  local t1 = t0 + knot(p0, p1)
  local t2 = t1 + knot(p1, p2)
  local t3 = t2 + knot(p2, p3)
  local u = t1 + (t2 - t1) * t
  local function mix(a, b, ta, tb) return vec.lerp(a, b, (u - ta) / (tb - ta)) end
  local a1 = mix(p0, p1, t0, t1)
  local a2 = mix(p1, p2, t1, t2)
  local a3 = mix(p2, p3, t2, t3)
  local b1 = vec.lerp(a1, a2, (u - t0) / (t2 - t0))
  local b2 = vec.lerp(a2, a3, (u - t1) / (t3 - t1))
  return vec.lerp(b1, b2, (u - t1) / (t2 - t1))
end

function M.sample(points, closed, stepM)
  stepM = stepM or 1
  local n = #points
  assert(n >= 2, 'spline needs at least 2 points')
  -- 1) dense sampling of the Catmull-Rom curve
  local function ctrl(i)
    if closed then return points[((i - 1) % n) + 1] end
    if i < 1 then return vec.sub(vec.scale(points[1], 2), points[2]) end -- phantom start
    if i > n then return vec.sub(vec.scale(points[n], 2), points[n - 1]) end -- phantom end
    return points[i]
  end
  local segs = closed and n or (n - 1)
  local dense = { vec.new(points[1].x, points[1].y, points[1].z) }
  local FINE = 16
  for i = 1, segs do
    local p0, p1, p2, p3 = ctrl(i - 1), ctrl(i), ctrl(i + 1), ctrl(i + 2)
    for k = 1, FINE do
      dense[#dense + 1] = (k == FINE) and vec.new(p2.x, p2.y, p2.z) or crPoint(p0, p1, p2, p3, k / FINE)
    end
  end
  local d = build(dense, closed)
  -- 2) resample at roughly stepM by arc length (evenly spaced, exact endpoints)
  local count = math.max(1, math.floor(d.length / stepM + 0.5))
  local out = {}
  for i = 0, count do
    out[#out + 1] = M.pointAt(d, d.length * i / count)
  end
  return build(out, closed)
end

local function locate(poly, s)
  -- returns segment index i (1..#pts-1) and fraction f
  local pts, ss = poly.pts, poly.s
  local lo, hi = 1, #pts - 1
  while lo < hi do
    local mid = math.floor((lo + hi) / 2)
    if ss[mid + 1] < s then lo = mid + 1 else hi = mid end
  end
  local seg = ss[lo + 1] - ss[lo]
  local f = seg > 1e-12 and (s - ss[lo]) / seg or 0
  return lo, f
end

local function normS(poly, s)
  if poly.closed and poly.length > 0 then
    s = s % poly.length
  else
    s = math.max(0, math.min(poly.length, s))
  end
  return s
end

function M.pointAt(poly, s)
  s = normS(poly, s)
  local i, f = locate(poly, s)
  return vec.lerp(poly.pts[i], poly.pts[i + 1], math.max(0, math.min(1, f)))
end

function M.tangentAt(poly, s)
  s = normS(poly, s)
  local i = locate(poly, s)
  return vec.norm(vec.sub(poly.pts[i + 1], poly.pts[i]))
end

function M.offset(poly, d)
  local pts, n = poly.pts, #poly.pts
  local out = {}
  for i = 1, n do
    local a, b
    if poly.closed then
      -- pts[n] == pts[1]; neighbours wrap through the loop
      local prev = (i == 1) and pts[n - 1] or pts[i - 1]
      local nxt = (i == n) and pts[2] or pts[i + 1]
      a, b = prev, nxt
    else
      a, b = pts[math.max(1, i - 1)], pts[math.min(n, i + 1)]
    end
    local t = vec.norm(vec.sub(b, a))
    local nx, ny = -t.y, t.x -- left normal in XY
    out[i] = vec.new(pts[i].x + nx * d, pts[i].y + ny * d, pts[i].z)
  end
  if poly.closed then out[n] = vec.new(out[1].x, out[1].y, out[1].z) end
  return build(out, poly.closed)
end

function M.reverse(poly)
  local out, n = {}, #poly.pts
  for i = 1, n do
    local p = poly.pts[n + 1 - i]
    out[i] = vec.new(p.x, p.y, p.z)
  end
  return build(out, poly.closed)
end

function M.closestS(poly, p)
  local best, bestS, bestD = math.huge, 0, math.huge
  for i = 1, #poly.pts - 1 do
    local a, b = poly.pts[i], poly.pts[i + 1]
    local ab = vec.sub(b, a)
    local l2 = vec.dot(ab, ab)
    local f = 0
    if l2 > 1e-12 then f = math.max(0, math.min(1, vec.dot(vec.sub(p, a), ab) / l2)) end
    local q = vec.lerp(a, b, f)
    local d = vec.dist(p, q)
    if d < best then
      best = d
      bestS = poly.s[i] + f * (poly.s[i + 1] - poly.s[i])
      bestD = d
    end
  end
  return bestS, bestD
end

function M.aheadDist(poly, sFrom, sTo)
  if poly.closed and poly.length > 0 then
    return (sTo - sFrom) % poly.length
  end
  return sTo - sFrom
end

function M.slice(poly, s0, s1)
  local L = poly.length
  local out = {}
  local function push(p) out[#out + 1] = vec.new(p.x, p.y, p.z) end
  if poly.closed then
    s0 = s0 % L
    local span = (s1 - s0) % L
    if span == 0 and s1 ~= s0 then span = L end
    push(M.pointAt(poly, s0))
    for i = 2, #poly.pts do
      local rel = poly.s[i] - s0
      if rel < 0 then rel = rel + L end
      if rel > 1e-9 and rel < span - 1e-9 then out[#out + 1] = { rel = rel, p = poly.pts[i] } end
    end
    -- sort interior points by distance travelled from s0
    local inner = {}
    for i = 2, #out do inner[#inner + 1] = out[i] end
    table.sort(inner, function(a, b) return a.rel < b.rel end)
    local res = { out[1] }
    for _, e in ipairs(inner) do res[#res + 1] = vec.new(e.p.x, e.p.y, e.p.z) end
    res[#res + 1] = M.pointAt(poly, s0 + span)
    return build(res, false)
  end
  s0, s1 = normS(poly, s0), normS(poly, s1)
  push(M.pointAt(poly, s0))
  for i = 1, #poly.pts do
    if poly.s[i] > s0 + 1e-9 and poly.s[i] < s1 - 1e-9 then push(poly.pts[i]) end
  end
  push(M.pointAt(poly, s1))
  return build(out, false)
end

return M
