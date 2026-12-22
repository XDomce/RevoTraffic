-- Tiny 3D vector math. Pure: no BeamNG globals. Vectors are plain {x,y,z} tables.
local M = {}
function M.new(x, y, z) return { x = x, y = y, z = z or 0 } end
function M.add(a, b) return { x = a.x + b.x, y = a.y + b.y, z = a.z + b.z } end
function M.sub(a, b) return { x = a.x - b.x, y = a.y - b.y, z = a.z - b.z } end
function M.scale(a, k) return { x = a.x * k, y = a.y * k, z = a.z * k } end
function M.dot(a, b) return a.x * b.x + a.y * b.y + a.z * b.z end
function M.cross(a, b)
  return { x = a.y * b.z - a.z * b.y, y = a.z * b.x - a.x * b.z, z = a.x * b.y - a.y * b.x }
end
function M.len(a) return math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z) end
function M.dist(a, b) return M.len(M.sub(a, b)) end
function M.norm(a)
  local l = M.len(a)
  if l < 1e-12 then return { x = 0, y = 0, z = 0 } end
  return { x = a.x / l, y = a.y / l, z = a.z / l }
end
function M.lerp(a, b, t)
  return { x = a.x + (b.x - a.x) * t, y = a.y + (b.y - a.y) * t, z = a.z + (b.z - a.z) * t }
end
function M.heading2d(a) return math.atan2(a.y, a.x) end
return M
