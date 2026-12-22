-- Signal controller: per-group state machine (actuated / fixed phases, transitions, flashing, schedule).
-- Pure: no BeamNG globals. Group tables come from revoTraffic/lights.lua.
local M = {}
local EPS = 1e-9
local DEFAULT_MAX_GREEN = 40 -- s, when neither the flow nor the timing sets one

local function timing(group) return group.timing or {} end

local function nonEmpty(f) return f and f.sections and #f.sections > 0 end

local function hasFlows(group)
  for _, f in ipairs(group.flows or {}) do if nonEmpty(f) then return true end end
  return false
end

local function restIdx(group)
  local flows = group.flows or {}
  if group.restFlow then
    for i, f in ipairs(flows) do if f.id == group.restFlow and nonEmpty(f) then return i end end
  end
  for i, f in ipairs(flows) do if nonEmpty(f) then return i end end
  return nil
end

local function inFlow(f, sectionId)
  if not f then return false end
  for _, s in ipairs(f.sections) do if s == sectionId then return true end end
  return false
end

function M.effectiveMode(group, hour)
  local m = group.mode or 'normal'
  if m ~= 'normal' and m ~= 'fixed' then return m end
  local s = group.schedule
  if s and s.on and hour and s.startH ~= s.endH then
    local inside
    if s.startH < s.endH then inside = hour >= s.startH and hour < s.endH
    else inside = hour >= s.startH or hour < s.endH end
    if inside then return 'flash' end
  end
  return m
end

local function reset(group, gs)
  gs.step = 'green'; gs.flowIdx = restIdx(group); gs.nextIdx = nil; gs.prevIdx = nil
  gs.t = 0; gs.greenT = 0
end

function M.new(group)
  local gs = { step = 'green', t = 0, greenT = 0, mode = M.effectiveMode(group, nil) }
  reset(group, gs)
  return gs
end

local function stepDur(group, step)
  local tm = timing(group)
  if step == 'flashGreen' then return tm.flashGreenOn == false and 0 or (tm.flashGreenS or 0) end
  if step == 'amber' then return tm.amberS or 0 end
  if step == 'allRed' then return tm.allRedS or 0 end
  if step == 'redAmber' then return tm.redAmberOn == false and 0 or (tm.redAmberS or 0) end
  return 0
end

local ORDER = { green = 'flashGreen', flashGreen = 'amber', amber = 'allRed', allRed = 'redAmber', redAmber = 'green' }

-- Move to the next step with non-zero duration, switching flows after allRed.
local function advance(group, gs)
  local step = gs.step
  repeat
    step = ORDER[step]
    if step == 'redAmber' then
      gs.prevIdx = gs.flowIdx; gs.flowIdx = gs.nextIdx
    end
  until step == 'green' or stepDur(group, step) > 0
  if step == 'green' then
    if gs.nextIdx and gs.flowIdx ~= gs.nextIdx then gs.prevIdx = gs.flowIdx; gs.flowIdx = gs.nextIdx end
    gs.nextIdx = nil
  end
  gs.step = step; gs.t = 0; gs.greenT = 0
end

local function startChange(group, gs, nextIdx)
  gs.nextIdx = nextIdx
  gs.step = 'green' -- advance() steps out of green
  advance(group, gs)
end

-- somebody waits for flow d who is not already getting green in flow cur (a light can be in several Flows)
local function calls(d, cur)
  if not (d and d.waiting) then return false end
  if not (d.at and next(d.at)) then return true end
  for sid in pairs(d.at) do if not inFlow(cur, sid) then return true end end
  return false
end

local function nextWithDemand(group, gs, demand)
  local flows = group.flows
  for k = 1, #flows - 1 do
    local i = (gs.flowIdx - 1 + k) % #flows + 1
    local d = demand and demand[flows[i].id]
    if nonEmpty(flows[i]) and calls(d, flows[gs.flowIdx]) then return i end
  end
end

local function nextInOrder(group, gs)
  local flows = group.flows
  for k = 1, #flows - 1 do
    local i = (gs.flowIdx - 1 + k) % #flows + 1
    if nonEmpty(flows[i]) then return i end
  end
end

local function greenTick(group, gs, dt, demand)
  gs.t = gs.t + dt; gs.greenT = gs.t
  local flows, cur, tm = group.flows, group.flows[gs.flowIdx], timing(group)
  if gs.mode == 'fixed' then
    local nxt = nextInOrder(group, gs)
    if nxt and gs.t >= (cur.greenS or 20) - EPS then startChange(group, gs, nxt) end
    return
  end
  local minG = cur.minGreenS or tm.minGreenS or 0
  local maxG = cur.maxGreenS or tm.maxGreenS or DEFAULT_MAX_GREEN
  local d = demand and demand[cur.id]
  local extending = d and d.gapT and d.gapT <= (tm.gapS or 0)
  local other = nextWithDemand(group, gs, demand)
  if other then
    if (gs.t >= minG - EPS and not extending) or gs.t >= maxG - EPS then startChange(group, gs, other) end
    return
  end
  local rest = restIdx(group)
  -- Ruling F: a non-rest flow whose own cars are still waiting is in use like an arriving one
  local inUse = extending or (d and d.waiting)
  if rest and rest ~= gs.flowIdx and gs.t >= minG - EPS and (not inUse or gs.t >= maxG - EPS) then
    startChange(group, gs, rest)
  end
end

function M.tick(group, gs, dt, demand, hour)
  local mode = M.effectiveMode(group, hour)
  local prev = gs.mode
  gs.mode = mode
  if not hasFlows(group) or mode == 'flash' or mode == 'off' then return gs end
  if prev == 'flash' or prev == 'off' or not (gs.flowIdx and nonEmpty(group.flows[gs.flowIdx])) then
    reset(group, gs)
  end
  if gs.nextIdx and not nonEmpty(group.flows[gs.nextIdx]) then gs.nextIdx = gs.flowIdx end
  if gs.step == 'green' then
    greenTick(group, gs, dt, demand)
    return gs
  end
  local left = dt
  while left > EPS and gs.step ~= 'green' do
    local remain = stepDur(group, gs.step) - gs.t
    if left >= remain - EPS then
      left = left - math.max(remain, 0)
      advance(group, gs)
    else
      gs.t = gs.t + left; left = 0
    end
  end
  if left > EPS and gs.step == 'green' then greenTick(group, gs, left, demand) end
  return gs
end

function M.sectionState(group, gs, sectionId)
  if gs.mode == 'off' or not hasFlows(group) then return 'off', 0 end
  local anywhere = false
  for _, f in ipairs(group.flows) do if inFlow(f, sectionId) then anywhere = true; break end end
  if not anywhere then return 'off', 0 end
  if gs.mode == 'flash' then return 'flashAmber', 0 end
  local flows = group.flows
  local cur, step = flows[gs.flowIdx], gs.step
  if step == 'green' then
    if inFlow(cur, sectionId) then
      local remain
      if gs.mode == 'fixed' then remain = (cur.greenS or 20) - gs.t
      else remain = (cur.minGreenS or timing(group).minGreenS or 0) - gs.t end
      return 'green', math.max(0, remain)
    end
    return 'red', 0
  end
  local remain = math.max(0, stepDur(group, step) - gs.t)
  if step == 'redAmber' then
    if inFlow(cur, sectionId) then
      return inFlow(flows[gs.prevIdx], sectionId) and 'green' or 'redAmber', remain
    end
    return 'red', remain
  end
  -- flashGreen / amber / allRed: outgoing flow is cur, incoming gs.nextIdx
  if inFlow(cur, sectionId) then
    if inFlow(flows[gs.nextIdx], sectionId) then return 'green', remain end
    if step == 'allRed' then return 'red', remain end
    return step, remain
  end
  return 'red', remain
end

function M.lamps(state, timeS, flashHz)
  local hz = (flashHz and flashHz > 0) and flashHz or 1
  local phaseOn = ((timeS or 0) * hz) % 1 < 0.5
  local l = { red = false, amber = false, green = false }
  if state == 'red' then l.red = true
  elseif state == 'redAmber' then l.red = true; l.amber = true
  elseif state == 'green' then l.green = true
  elseif state == 'amber' then l.amber = true
  elseif state == 'flashGreen' then l.green = phaseOn
  elseif state == 'flashAmber' then l.amber = phaseOn end
  return l
end

return M
