-- Loads the mission in mission.waypoints into ArduPilot, then arms it and flies the mission as soon as its
-- own checks let it (#74). ArduPilot runs this script itself; the link to the simulation knows nothing of it.

local FILE = 'mission.waypoints'
local AUTO = tonumber(assert(io.open('auto-mode'), 'no auto-mode'):read('l'))
local AGAIN_MS = 1000
local INFO = 6
local TO_1E7 = 1e7

-- The numbers in a line of the file.
local function numbers(line)
  local found = {}
  for word in string.gmatch(line, '%S+') do
    found[#found + 1] = tonumber(word)
  end
  return found
end

-- A line of the file as a mission item: number, current, frame, command, four parameters, latitude,
-- longitude, altitude and whether the mission goes on.
local function item_of(row)
  local item = mavlink_mission_item_int_t()
  item:seq(row[1])
  item:frame(row[3])
  item:command(row[4])
  item:param1(row[5])
  item:param2(row[6])
  item:param3(row[7])
  item:param4(row[8])
  item:x(math.floor(row[9] * TO_1E7 + 0.5))
  item:y(math.floor(row[10] * TO_1E7 + 0.5))
  item:z(row[11])
  return item
end

local function load_mission()
  local file = assert(io.open(FILE), 'there is no ' .. FILE)
  assert(string.find(file:read('l'), 'QGC WPL 110', 1, true) == 1, FILE .. ' is not a list of waypoints')
  assert(mission:clear(), 'the mission from before stays')
  local count = 0
  for line in file:lines() do
    local row = numbers(line)
    assert(row[1] == count, FILE .. ' does not number its items from 0')
    assert(mission:set_item(count, item_of(row)), 'ArduPilot refuses item ' .. count)
    count = count + 1
  end
  file:close()
  gcs:send_text(INFO, 'mission.lua: ' .. count .. ' items')
end

-- Tries once a second. ArduPilot's own checks say when it knows where it is.
local function take_off()
  if arming:is_armed() then
    gcs:send_text(INFO, 'mission.lua: armed')
    return
  end
  if arming:pre_arm_checks() and vehicle:set_mode(AUTO) then
    arming:arm()
  end
  return take_off, AGAIN_MS
end

local function begin()
  load_mission()
  return take_off, AGAIN_MS
end

return begin, AGAIN_MS
