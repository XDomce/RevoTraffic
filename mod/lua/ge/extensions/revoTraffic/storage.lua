-- Storage + DecalRoad export. exportPlan is pure; save/load/exportDecalRoads are thin engine glue.
local network = require('revoTraffic/network')
local spline = require('revoTraffic/spline')
local connectors = require('revoTraffic/connectors')

local M = {}
M.FILE = 'revoTraffic.json'
M.LEGACY_FILE = 'aiLaneNetwork.json'
M.STEP = 5            -- node spacing along roads (m)
M.PREFIX = 'revoTraffic_'
M.LEGACY_PREFIX = 'aiLanes_'   -- DecalRoads exported by pre-rename versions
M.MATERIAL = 'road_invisible'

local exported = {} -- names created by the last exportDecalRoads

local function sortedKeys(t)
  local k = {}
  for key in pairs(t) do k[#k + 1] = key end
  table.sort(k)
  return k
end

local function fields(lanesLeft, lanesRight, oneWay)
  return { drivability = '1', lanesLeft = tostring(lanesLeft), lanesRight = tostring(lanesRight),
    oneWay = oneWay and '1' or '0', material = M.MATERIAL }
end

local function node(p, w) return { pos = { x = p.x, y = p.y, z = p.z }, width = w } end

-- Pure: list of DecalRoad descriptions for the network.
function M.exportPlan(net)
  local plan = {}
  for _, id in ipairs(sortedKeys(net.roads)) do
    local road = net.roads[id]
    local poly = spline.sample(road.points, road.closed, M.STEP)
    local width = road.laneWidth * (road.lanesFwd + road.lanesBack)
    local n = math.max(1, math.ceil(poly.length / M.STEP))
    local nodes = {}
    for i = 0, n - 1 do nodes[#nodes + 1] = node(spline.pointAt(poly, poly.length * i / n), width) end
    if road.closed then
      nodes[#nodes + 1] = node(nodes[1].pos, width) -- repeat first node
    else
      nodes[#nodes + 1] = node(spline.pointAt(poly, poly.length), width)
    end
    plan[#plan + 1] = { name = M.PREFIX .. id, nodes = nodes,
      fields = fields(road.lanesBack, road.lanesFwd, road.lanesBack == 0) }
  end
  for _, id in ipairs(sortedKeys(net.connectors)) do if not net.connectors[id].auto then
    local g = connectors.geometry(net, id)
    local width = network.lane(net, net.connectors[id].toLane).width
    local nodes = {}
    for _, p in ipairs(g.pts) do nodes[#nodes + 1] = node(p, width) end
    plan[#plan + 1] = { name = M.PREFIX .. id, nodes = nodes, fields = fields(0, 1, true) }
  end end
  return plan
end

-- The game's getCurrentLevelIdentifier() gives a bare name ('bandau'); the file belongs in the level
-- folder. A full folder is used as it is.
function M.levelFolder(level)
  if not level:find('/', 1, true) then level = '/levels/' .. level end
  if level:sub(-1) ~= '/' then level = level .. '/' end
  return level
end

-- Files to try when loading, best first. Older versions wrote to '<level name>/' instead of the level folder.
local function candidates(level)
  local dir = M.levelFolder(level)
  local out = { dir .. M.FILE }
  local name = dir:match('^/levels/([^/]+)/$')
  if name then out[#out + 1] = name .. '/' .. M.FILE end
  out[#out + 1] = dir .. M.LEGACY_FILE
  if name then out[#out + 1] = name .. '/' .. M.LEGACY_FILE end
  return out
end

-- Writes the file and reads it back: a write that failed raises an error. Returns the file's path.
function M.save(net, level)
  if not jsonWriteFile then error('storage.save: jsonWriteFile not available (not running in BeamNG)') end
  local file = M.levelFolder(level) .. M.FILE
  local res = jsonWriteFile(file, network.toData(net), true)
  if res == false or (jsonReadFile and type(jsonReadFile(file)) ~= 'table') then
    error('could not write ' .. file, 0)
  end
  return file
end

-- Returns net, err. err is set (and net is empty) when a saved file exists but can't be used.
function M.load(level)
  if not jsonReadFile then error('storage.load: jsonReadFile not available (not running in BeamNG)') end
  for _, file in ipairs(candidates(level)) do
    local data = jsonReadFile(file)
    if type(data) == 'table' then
      local ok, net = pcall(network.fromData, data)
      if ok and type(net.roads) == 'table' and type(net.connectors) == 'table' then return net end
      return network.new(), 'could not use ' .. file
    elseif FS and FS.fileExists and FS:fileExists(file) then
      return network.new(), 'could not read ' .. file
    end
  end
  return network.new()
end

local function deleteObj(obj)
  if not obj then return end
  if obj.delete then obj:delete() end
end

local function deleteStale()
  for _, name in ipairs(exported) do deleteObj(scenetree.findObject(name)) end
  exported = {}
  if scenetree.findClassObjects then
    for _, name in ipairs(scenetree.findClassObjects('DecalRoad') or {}) do
      if type(name) == 'string' and (name:sub(1, #M.PREFIX) == M.PREFIX
          or name:sub(1, #M.LEGACY_PREFIX) == M.LEGACY_PREFIX) then
        deleteObj(scenetree.findObject(name))
      end
    end
  end
end

-- are the AI roads of this network in the level right now? (they are never part of the level file)
function M.isExported(net)
  for _, id in ipairs(sortedKeys(net.roads)) do
    if not scenetree.findObject(M.PREFIX .. id) then return false end
  end
  return true
end

function M.exportDecalRoads(net)
  for _, g in ipairs({ 'createObject', 'scenetree', 'vec3' }) do
    if _G[g] == nil then error('storage.exportDecalRoads: global ' .. g .. ' not available (not running in BeamNG)') end
  end
  deleteStale()
  for _, entry in ipairs(M.exportPlan(net)) do
    local road = createObject('DecalRoad')
    if road then
      for _, k in ipairs(sortedKeys(entry.fields)) do road:setField(k, 0, entry.fields[k]) end
      pcall(function() road.canSave = false end) -- keep the editor from saving these into the level file
      road:registerObject(entry.name)
      if scenetree.MissionGroup and scenetree.MissionGroup.addObject then
        scenetree.MissionGroup:addObject(road)
      end
      for i, nd in ipairs(entry.nodes) do
        road:insertNode(vec3(nd.pos.x, nd.pos.y, nd.pos.z), nd.width, i - 1)
      end
      exported[#exported + 1] = entry.name
    end
  end
  if map and map.reset then map.reset() end
end

return M
