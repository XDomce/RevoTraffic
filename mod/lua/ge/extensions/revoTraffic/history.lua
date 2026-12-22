-- Undo / redo for everything in the network (roads, lanes, connectors, rules, lights, Flows). Pure.
--   h = history.new(); history.reset(h, net) after loading
--   history.note(h, net)   after an edit: one step when anything differs from the last time (true then)
--   history.undo(h, net), history.redo(h, net) -> the network to go on with | nil
--   history.changedLights(a, b) -> ids of the lights and props that differ
-- A step is a full copy, so no kind of edit can be forgotten.
local network = require('revoTraffic/network')
local M = {}
M.LIMIT = 50

function M.same(a, b)
  if type(a) ~= 'table' or type(b) ~= 'table' then return a == b end
  for k, v in pairs(a) do if not M.same(v, b[k]) then return false end end
  for k in pairs(b) do if a[k] == nil then return false end end
  return true
end

function M.new() return { past = {}, future = {} } end
function M.reset(h, net) h.past, h.future, h.now = {}, {}, network.toData(net) end

function M.note(h, net)
  if not h.now then M.reset(h, net); return false end
  if M.same(h.now, net) then return false end
  h.past[#h.past + 1], h.future = h.now, {}
  if #h.past > M.LIMIT then table.remove(h.past, 1) end
  h.now = network.toData(net)
  return true
end

local function go(h, net, from, to)
  M.note(h, net) -- an edit nobody has noted yet is a step too
  local list = h[from]
  if #list == 0 then return nil end
  h[to][#h[to] + 1] = h.now
  h.now = table.remove(list)
  return network.fromData(h.now)
end
function M.undo(h, net) return go(h, net, 'past', 'future') end
function M.redo(h, net) return go(h, net, 'future', 'past') end

function M.changedLights(a, b)
  local out = {}
  for _, kind in ipairs({ 'heads', 'props' }) do
    local x, y = a.lights[kind], b.lights[kind]
    for id, v in pairs(x) do if not M.same(v, y[id]) then out[#out + 1] = id end end
    for id in pairs(y) do if not x[id] then out[#out + 1] = id end end
  end
  table.sort(out)
  return out
end

return M
