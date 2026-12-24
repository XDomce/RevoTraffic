-- What a lane sign has to show: the ways a lane goes at the junction ahead, read from its connectors.
-- Pure: no BeamNG globals.
local vec = require('revoTraffic/vec')
local spline = require('revoTraffic/spline')
local network = require('revoTraffic/network')
local connectors = require('revoTraffic/connectors')
local rules = require('revoTraffic/effectiveRules')
local M = {}

M.MIN_PROB = 5        -- %: connectors under this are for rare rule breakers and stay off the signs
local JUNCTION = 40   -- m: exits this close after the first one belong to the same junction
local SEAM = 5        -- m: a straight connector this short joins two pieces of road, it crosses no junction
local MAX_SEAMS = 5

local ARROWS = { L = 'left', S = 'straight', R = 'right', LS = 'straightLeft', SR = 'straightRight',
  LR = 'leftRight', LSR = 'allWays' }
-- as shown in the window, in whole %
local function common(p) return math.floor((p or 0) + 0.5) >= M.MIN_PROB end

-- the arrow for a lane as seen from s m along it, nil when no connector says where it goes
local function arrowAt(net, laneId, s, seams)
  local lane = network.lane(net, laneId)
  if not lane then return nil end
  local len = lane.poly.length
  s = math.min(s, len)
  local ways, first, last = {}, nil, nil -- last: where the exits counted so far are
  local on, ended = 100, false -- on: % of the cars still on the lane
  for _, id in ipairs(connectors.outgoing(net, laneId)) do
    local c = net.connectors[id]
    local at = c.fromS or len
    if at >= s and network.lane(net, c.toLane) then
      if last and at ~= last then on = on * connectors.continueProb(net, laneId, last) / 100 end
      if not common(on) or first and at > first + JUNCTION then break end
      if common(c.prob) then
        local turn = rules.turnOf(net, id)
        if not c.fromS and not first and turn == 'straight' and seams > 0 then
          local g = connectors.geometry(net, id).pts
          if vec.dist(g[1], g[#g]) <= SEAM then return arrowAt(net, c.toLane, c.toS or 0, seams - 1) end
        end
        ways[turn] = true
      end
      if c.fromS then first, last = first or at, at else ended = true end
    end
  end
  if last and not ended and common(on * connectors.continueProb(net, laneId, last) / 100) then ways.straight = true end -- past the exits the lane goes on
  return ARROWS[(ways.left and 'L' or '') .. (ways.straight and 'S' or '') .. (ways.right and 'R' or '')]
end
function M.arrow(net, laneId, s) return arrowAt(net, laneId, s, MAX_SEAMS) end

-- all lanes beside a lane that go the same way at s: { { lane, s }, ... }, in no order
function M.lanesAt(net, laneId, s)
  local lane = network.lane(net, laneId)
  local p = spline.pointAt(lane.poly, s)
  local out, seen = {}, {}
  local function walk(id, at)
    if not id or seen[id] then return end
    seen[id] = true
    out[#out + 1] = { lane = id, s = at }
    for _, nb in ipairs({ network.adjacentLanes(net, id, at) }) do walk(nb, (spline.closestS(network.lane(net, nb).poly, p))) end
    local _, r = network.adjacentLanes(net, id, at) -- ipairs stops at a missing left neighbour
    if r then walk(r, (spline.closestS(network.lane(net, r).poly, p))) end
  end
  walk(laneId, s)
  return out
end

return M
