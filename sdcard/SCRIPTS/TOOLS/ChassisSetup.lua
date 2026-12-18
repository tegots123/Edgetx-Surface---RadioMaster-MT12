-- TNS|Chassis Setup|TNE
-- MT12 Surface: chassis setup sheets for the RadioMaster MT12 (128 x 64).
--
-- Reads and writes /CARSETUP/<model name>.yml (format: see CAR_FORK.md).
--   Current     : values of the current setup (ENTER edits, F/R in turn)
--   Setups      : setups with date and best EasyLap lap; ENTER = set current,
--                 long ENTER = copy
--   History     : every change, ENTER shows lap averages before/after
--   Gearing     : final drive ratio and rollout from Spur/Pinion/Tire dia
--   Pinions     : FDR and rollout for nearby pinions
--   Lap graph   : lap times of the last EasyLap run of this model
--   Params      : what can be adjusted (side, step, range; names and
--                 option lists are edited on the PC)
--
-- Laps come from /LOGS/ezlap.csv, written by the firmware (or ezlap.lua).
-- No 'table' library on this radio: lists are built by hand.

local DIR = "/CARSETUP/"
local LAPLOG = "/LOGS/ezlap.csv"

---------------------------------------------------------------- state
local modelName = ""
local path = ""
local sheet = nil          -- { header, car, params, setups, history }
local msg = nil            -- message line on the main menu
local page = "menu"
local sel, top = 1, 1      -- list selection and first visible row
local edit = nil           -- editing state on the current setup page
local detail = nil         -- history detail / lap stats cache
local graph = nil          -- lap graph data

---------------------------------------------------------------- text helpers
local function trim(s)
  return (string.gsub(s, "^%s*(.-)%s*$", "%1"))
end

local function unquote(s)
  s = trim(s)
  local q = string.sub(s, 1, 1)
  if (q == '"' or q == "'") and string.sub(s, -1) == q then
    return string.sub(s, 2, -2)
  end
  return s
end

local function scalar(s)
  s = trim(s)
  if s == "~" or s == "" or s == "null" then return nil end
  local q = string.sub(s, 1, 1)
  if q == '"' or q == "'" then return unquote(s) end
  local n = tonumber(s)
  if n then return n end
  if s == "true" then return true end
  if s == "false" then return false end
  return s
end

-- split at top-level commas (outside quotes and brackets)
local function splitTop(s)
  local parts, depth, inq, start = {}, 0, nil, 1
  for i = 1, #s do
    local c = string.sub(s, i, i)
    if inq then
      if c == inq then inq = nil end
    elseif c == '"' or c == "'" then
      inq = c
    elseif c == "[" or c == "{" then
      depth = depth + 1
    elseif c == "]" or c == "}" then
      depth = depth - 1
    elseif c == "," and depth == 0 then
      parts[#parts + 1] = string.sub(s, start, i - 1)
      start = i + 1
    end
  end
  parts[#parts + 1] = string.sub(s, start)
  return parts
end

local function parseList(s)            -- ["a", "b"] -> { "a", "b" }
  s = trim(s)
  s = string.sub(s, 2, -2)
  local out = {}
  if trim(s) == "" then return out end
  local parts = splitTop(s)
  for i = 1, #parts do out[#out + 1] = unquote(parts[i]) end
  return out
end

local function parseFlow(s)            -- {a: 1, b: x} -> table
  s = trim(s)
  if string.sub(s, 1, 1) == "{" then s = string.sub(s, 2, -2) end
  local out = {}
  local parts = splitTop(s)
  for i = 1, #parts do
    local p = parts[i]
    local k, v = string.match(p, "^%s*([^:]+):%s*(.-)%s*$")
    if k then
      k = trim(k)
      if string.sub(v, 1, 1) == "[" then
        out[k] = parseList(v)
      else
        out[k] = scalar(v)
      end
    end
  end
  return out
end

local function braceDepth(s)
  local d, inq = 0, nil
  for i = 1, #s do
    local c = string.sub(s, i, i)
    if inq then
      if c == inq then inq = nil end
    elseif c == '"' or c == "'" then inq = c
    elseif c == "{" or c == "[" then d = d + 1
    elseif c == "}" or c == "]" then d = d - 1 end
  end
  return d
end

---------------------------------------------------------------- file io
local function readFile(p)
  local f = io.open(p, "r")
  if not f then return nil end
  local chunks, n = {}, 0
  while true do
    local c = io.read(f, 512)
    if not c or #c == 0 then break end
    n = n + 1
    chunks[n] = c
  end
  io.close(f)
  local s = ""
  for i = 1, n do s = s .. chunks[i] end
  return s
end

-- call fn(line) for each line of a file, reading in chunks (big lap logs)
local function eachLine(p, fn)
  local f = io.open(p, "r")
  if not f then return false end
  local rest = ""
  while true do
    local c = io.read(f, 512)
    if not c or #c == 0 then break end
    rest = rest .. c
    while true do
      local nl = string.find(rest, "\n", 1, true)
      if not nl then break end
      local line = string.sub(rest, 1, nl - 1)
      rest = string.sub(rest, nl + 1)
      if string.sub(line, -1) == "\r" then line = string.sub(line, 1, -2) end
      fn(line)
    end
  end
  if #rest > 0 then fn(rest) end
  io.close(f)
  return true
end

---------------------------------------------------------------- sheet parse
local function parseSheet(text)
  local sh = { header = {}, car = "", params = {}, setups = {}, history = {} }
  local section = nil
  local pending = nil              -- multi-line flow mapping
  local setup = nil
  local inValues = false

  local lines = {}
  for line in string.gmatch(text .. "\n", "(.-)\r?\n") do lines[#lines + 1] = line end

  for i = 1, #lines do
    local line = lines[i]
    local t = trim(line)
    if pending then
      pending = pending .. " " .. t
      if braceDepth(pending) <= 0 then
        local p = parseFlow(pending)
        if p.name then sh.params[#sh.params + 1] = p end
        pending = nil
      end
    elseif section == nil and string.sub(t, 1, 1) == "#" then
      sh.header[#sh.header + 1] = line
    elseif t == "" or string.sub(t, 1, 1) == "#" then
      -- blank or comment
    elseif string.sub(line, 1, 1) ~= " " then
      local k, v = string.match(line, "^([%w_]+):%s*(.-)%s*$")
      if k == "car" then sh.car = unquote(v); section = "car"
      elseif k == "params" then section = "params"
      elseif k == "setups" then section = "setups"
      elseif k == "history" then section = "history" end
    elseif section == "params" then
      local body = string.match(t, "^%-%s*(.*)$")
      if body then
        if braceDepth(body) > 0 then
          pending = body
        else
          local p = parseFlow(body)
          if p.name then sh.params[#sh.params + 1] = p end
        end
      end
    elseif section == "setups" then
      local item = string.match(t, "^%-%s*(.*)$")
      if item then
        setup = { values = {} }
        sh.setups[#sh.setups + 1] = setup
        inValues = false
        t = item
      end
      if setup then
        local k, v = string.match(t, "^([^:]+):%s*(.-)$")
        if k then
          k = trim(k)
          local indent = #string.match(line, "^(%s*)")
          if inValues and indent >= 6 and not item then
            if string.sub(v, 1, 1) == "{" then
              setup.values[k] = parseFlow(v)
            else
              setup.values[k] = scalar(v)
            end
          elseif k == "values" then
            inValues = true
          else
            inValues = false
            if k == "name" or k == "date" or k == "note" then
              setup[k] = unquote(v)
            elseif k == "current" then
              setup.current = (trim(v) == "true")
            end
          end
        end
      end
    elseif section == "history" then
      local item = string.match(t, "^%-%s*(.*)$")
      if item then sh.history[#sh.history + 1] = unquote(item) end
    end
  end
  return sh
end

---------------------------------------------------------------- sheet write
local function q(s)
  s = tostring(s)
  s = string.gsub(s, '"', "'")
  return '"' .. s .. '"'
end

local function fmtNum(v, step)
  if type(v) ~= "number" then return tostring(v) end
  local d = 0
  local st = tostring(step or 1)
  local dot = string.find(st, ".", 1, true)
  if dot then d = #st - dot end
  if d == 0 and v == math.floor(v) then return string.format("%d", v) end
  if d == 0 then d = 2 end
  return string.format("%." .. d .. "f", v)
end

local function valText(v, step)
  if v == nil then return "~" end
  if type(v) == "number" then return fmtNum(v, step) end
  if type(v) == "boolean" then return v and "true" or "false" end
  return q(v)
end

local function findParam(name)
  local first = nil
  for i = 1, #sheet.params do
    if sheet.params[i].name == name then
      first = first or sheet.params[i]
    end
  end
  return first
end

local function writeSheet()
  local out = ""
  for i = 1, #sheet.header do out = out .. sheet.header[i] .. "\n" end
  if #sheet.header > 0 then out = out .. "\n" end
  out = out .. "car: " .. sheet.car .. "\n\nparams:\n"
  for i = 1, #sheet.params do
    local p = sheet.params[i]
    local s = "  - {name: " .. p.name .. ", side: " .. (p.side or "ALL") ..
              ", type: " .. (p.type or "number")
    if p.type == "list" then
      local o = ""
      local opts = p.options or {}
      for j = 1, #opts do
        o = o .. (j > 1 and ", " or "") .. q(opts[j])
      end
      s = s .. ", options: [" .. o .. "]"
    else
      if p.unit then s = s .. ", unit: " .. p.unit end
      if p.step then s = s .. ", step: " .. tostring(p.step) end
      if p.min then s = s .. ", min: " .. tostring(p.min) end
      if p.max then s = s .. ", max: " .. tostring(p.max) end
    end
    if p.note then s = s .. ",\n     note: " .. q(p.note) end
    out = out .. s .. "}\n"
  end
  out = out .. "\nsetups:\n"
  for i = 1, #sheet.setups do
    local su = sheet.setups[i]
    out = out .. "  - name: " .. su.name .. "\n"
    out = out .. "    current: " .. (su.current and "true" or "false") .. "\n"
    out = out .. "    date: " .. (su.date or "") .. "\n"
    if su.note and su.note ~= "" then out = out .. "    note: " .. q(su.note) .. "\n" end
    out = out .. "    values:\n"
    -- keep the parameter order; each name once
    local done = {}
    for j = 1, #sheet.params do
      local name = sheet.params[j].name
      if not done[name] then
        done[name] = true
        local v = su.values[name]
        local step = sheet.params[j].step
        -- sides this name has (a name can be listed once as F and once as R)
        local hasF, hasR, isAll = false, false, false
        for jj = 1, #sheet.params do
          local pp = sheet.params[jj]
          if pp.name == name then
            if pp.side == "F" or pp.side == "F+R" then hasF = true end
            if pp.side == "R" or pp.side == "F+R" then hasR = true end
            if pp.side == "ALL" or pp.side == nil then isAll = true end
          end
        end
        if isAll and not hasF and not hasR then
          if type(v) == "table" then v = nil end
          out = out .. "      " .. name .. ": " .. valText(v, step) .. "\n"
        else
          if type(v) ~= "table" then v = {} end
          local s = "{"
          if hasF then s = s .. "F: " .. valText(v.F, step) end
          if hasR then s = s .. (hasF and ", " or "") .. "R: " .. valText(v.R, step) end
          out = out .. "      " .. name .. ": " .. s .. "}\n"
        end
      end
    end
  end
  if #sheet.history == 0 then
    out = out .. "\nhistory: []\n"
  else
    out = out .. "\nhistory:\n"
    for i = 1, #sheet.history do out = out .. "  - " .. q(sheet.history[i]) .. "\n" end
  end

  -- a fresh EdgeTX SD card has no /CARSETUP folder: make it (mkdir is in
  -- EdgeTX 2.11 and later; an existing folder is fine)
  if mkdir then mkdir(string.sub(DIR, 1, -2)) end
  local f = io.open(path, "w")
  if not f then msg = "SD write error"; return false end
  io.write(f, out)
  io.close(f)
  return true
end

---------------------------------------------------------------- model helpers
local function nowText(withSec)
  local d = getDateTime()
  if withSec then
    return string.format("%04d-%02d-%02d %02d:%02d:%02d", d.year, d.mon, d.day, d.hour, d.min, d.sec)
  end
  return string.format("%04d-%02d-%02d %02d:%02d", d.year, d.mon, d.day, d.hour, d.min)
end

local function today()
  local d = getDateTime()
  return string.format("%04d-%02d-%02d", d.year, d.mon, d.day)
end

local function currentSetup()
  for i = 1, #sheet.setups do
    if sheet.setups[i].current then return sheet.setups[i], i end
  end
  return sheet.setups[1], 1
end

local function sidesOf(p)
  if p.side == "F+R" then return { "F", "R" } end
  if p.side == "F" then return { "F" } end
  if p.side == "R" then return { "R" } end
  return { "ALL" }
end

local function getVal(su, p, side)
  local v = su.values[p.name]
  if side == "ALL" then
    if type(v) == "table" then return nil end
    return v
  end
  if type(v) ~= "table" then return nil end
  return v[side]
end

local function setVal(su, p, side, v)
  if side == "ALL" then
    su.values[p.name] = v
    return
  end
  local t = su.values[p.name]
  if type(t) ~= "table" then t = {}; su.values[p.name] = t end
  t[side] = v
end

local function shown(v, p)
  if v == nil then return "--" end
  if type(v) == "number" then return fmtNum(v, p.step) end
  return tostring(v)
end

local function addHistory(su, p, side, old, new)
  sheet.history[#sheet.history + 1] = nowText(true) .. "|" .. su.name .. "|" ..
    p.name .. "|" .. side .. "|" .. shown(old, p) .. "|" .. shown(new, p)
end

local function splitBar(s)
  local out, start = {}, 1
  while true do
    local b = string.find(s, "|", start, true)
    if not b then out[#out + 1] = string.sub(s, start); break end
    out[#out + 1] = string.sub(s, start, b - 1)
    start = b + 1
  end
  return out
end

---------------------------------------------------------------- template
local TEMPLATE = [[
car: NEW CAR

params:
  - {name: Caster, side: F, type: number, unit: deg, step: 0.5, min: 0, max: 10}
  - {name: Camber, side: F+R, type: number, unit: deg, step: 0.25, min: -4, max: 2}
  - {name: Toe, side: F+R, type: number, unit: deg, step: 0.5, min: -4, max: 4}
  - {name: Ride height, side: F+R, type: number, unit: mm, step: 0.05, min: 1.0, max: 10.0}
  - {name: Droop, side: F+R, type: number, unit: mm, step: 0.05, min: 0, max: 10}
  - {name: Spring, side: F+R, type: list, options: ["Soft", "Med", "Hard"]}
  - {name: Shock oil, side: F+R, type: number, unit: cSt, step: 50, min: 100, max: 10000}
  - {name: Diff, side: ALL, type: list, options: ["Loose", "Med", "Tight"]}
  - {name: Spur, side: ALL, type: number, unit: T, step: 1, min: 20, max: 120}
  - {name: Pinion, side: ALL, type: number, unit: T, step: 1, min: 6, max: 60}
  - {name: Internal, side: ALL, type: number, step: 0.01, min: 1.0, max: 5.0}
  - {name: Tire compound, side: F+R, type: list, options: ["Soft", "Med", "Hard"]}
  - {name: Tire dia, side: F+R, type: number, unit: mm, step: 0.1, min: 15, max: 150}
  - {name: Total weight, side: ALL, type: number, unit: g, step: 1, min: 50, max: 5000}

setups:
  - name: Base
    current: true
    date: DATE
    values:

history: []
]]

---------------------------------------------------------------- laps
-- laps of this model from the lap log: fn(timeText, lapNumber, ms)
local function eachLap(fn)
  return eachLine(LAPLOG, function(line)
    -- date time,model,lap,ms[,volts[,setup]]  (volts: car battery at the
    -- crossing; setup: the setup that was current, written by the radio)
    local t, name, n, ms, rest = string.match(line, "^([^,]+),([^,]*),(%d+),(%d+)(.*)$")
    if t and trim(name) == trim(modelName) then
      local vtext, su = string.match(rest or "", "^,([^,]*),?(.*)$")
      local v = vtext and tonumber(string.match(vtext, "^%s*([%d%.]+)"))
      if v and v <= 0 then v = nil end
      su = su and trim(su) or ""
      if su == "" then su = nil end
      fn(t, tonumber(n), tonumber(ms), v, su)
    end
  end)
end

-- the setup that was current at time t (history "*current*" events)
local function setupAt(t)
  local name, first = nil, nil
  for i = 1, #sheet.history do
    local h = splitBar(sheet.history[i])
    if h[3] == "*current*" then
      first = first or h
      if h[1] <= t then name = h[2] end
    end
  end
  if name then return name end
  -- before the first switch: the setup that was current then
  if first and first[5] and first[5] ~= "" then return first[5] end
  local su = currentSetup()
  return su and su.name
end

local bestCache = nil
local function bestPerSetup()
  if bestCache then return bestCache end
  bestCache = {}
  eachLap(function(t, n, ms, v, su)
    -- the setup the radio logged with the lap, else the one current then
    local s = su or setupAt(t)
    if s and (not bestCache[s] or ms < bestCache[s]) then bestCache[s] = ms end
  end)
  return bestCache
end

local function lapText(ms)
  if not ms then return "--.---" end
  return string.format("%d.%03d", math.floor(ms / 1000), ms % 1000)
end

---------------------------------------------------------------- load
local function load()
  local info = model.getInfo()
  modelName = info and info.name or "MODEL"
  path = DIR .. modelName .. ".yml"
  local text = readFile(path)
  sheet = nil
  bestCache = nil
  if text then
    sheet = parseSheet(text)
    if #sheet.setups == 0 then
      sheet.setups[1] = { name = "Base", current = true, date = today(), values = {} }
    end
  end
end

local function createFromTemplate()
  local t = string.gsub(TEMPLATE, "NEW CAR", modelName)
  t = string.gsub(t, "DATE", today())
  sheet = parseSheet(t)
  sheet.header[1] = "# EdgeTX MT12 Surface chassis setup sheet - " .. modelName
  if writeSheet() then msg = "Created " .. modelName .. ".yml" end
end

---------------------------------------------------------------- drawing
local function header(left, right)
  lcd.drawFilledRectangle(0, 0, LCD_W, 8)
  lcd.drawText(1, 1, left, INVERS)
  if right then lcd.drawText(LCD_W - 1, 1, right, INVERS + RIGHT) end
end

local function scrollFix(count, rows)
  if sel < 1 then sel = 1 end
  if sel > count then sel = count end
  if sel < top then top = sel end
  if sel >= top + rows then top = sel - rows + 1 end
  if top < 1 then top = 1 end
end

local function isNext(e) return e == EVT_VIRTUAL_NEXT or e == EVT_VIRTUAL_INC end
local function isPrev(e) return e == EVT_VIRTUAL_PREV or e == EVT_VIRTUAL_DEC end

---------------------------------------------------------------- pages
local MENU = { "Current setup", "Setups", "History", "Gearing", "Pinion table", "Lap graph", "Params" }
local MENU_PAGE = { "current", "setups", "history", "gearing", "pinions", "graph", "params" }

local menuSel, menuTop = 1, 1
local function go(p)
  if page == "menu" then menuSel, menuTop = sel, top end
  page = p
  sel, top = 1, 1
  if p == "menu" then sel, top = menuSel, menuTop end
  edit, detail, graph = nil, nil, nil
end

local function runMenu(e)
  if not sheet then
    lcd.clear()
    header("CHASSIS", modelName)
    lcd.drawText(2, 14, "No setup sheet for", SMLSIZE)
    lcd.drawText(2, 22, DIR .. modelName .. ".yml", SMLSIZE)
    lcd.drawText(2, 36, "ENTER: create one", SMLSIZE)
    lcd.drawText(2, 44, "(or copy yours to the SD)", SMLSIZE)
    if e == EVT_VIRTUAL_ENTER then createFromTemplate() end
    return
  end
  if isNext(e) then sel = sel + 1 elseif isPrev(e) then sel = sel - 1 end
  scrollFix(#MENU, 6)
  if e == EVT_VIRTUAL_ENTER then go(MENU_PAGE[sel]); return end

  lcd.clear()
  local su = currentSetup()
  header(string.sub(sheet.car, 1, 14), su and string.sub(su.name, 1, 10))
  for r = 0, 5 do
    local i = top + r
    if MENU[i] then
      lcd.drawText(4, 10 + r * 8, MENU[i], i == sel and INVERS or 0)
    end
  end
  if msg then lcd.drawText(1, 57, msg, SMLSIZE) end
end

-- rows of the current-setup page: one per param and side
local function setupRows()
  local rows = {}
  for i = 1, #sheet.params do
    rows[#rows + 1] = sheet.params[i]
  end
  return rows
end

local function stepValue(p, v, dir)
  if p.type == "list" then
    local opts = p.options or {}
    if #opts == 0 then return v end
    local idx = 0
    for i = 1, #opts do if opts[i] == v then idx = i end end
    idx = idx + dir
    if idx < 1 then idx = #opts end
    if idx > #opts then idx = 1 end
    return opts[idx]
  end
  local step = tonumber(p.step) or 1
  local n = tonumber(v)
  if not n then n = tonumber(p.min) or 0 end
  n = n + dir * step
  if p.min and n < tonumber(p.min) then n = tonumber(p.min) end
  if p.max and n > tonumber(p.max) then n = tonumber(p.max) end
  n = math.floor(n / step + 0.5) * step     -- keep to the step grid
  return n
end

local function runCurrent(e)
  local su = currentSetup()
  local rows = setupRows()
  if #rows == 0 then go("menu"); return end

  if edit then
    local p = rows[edit.row]
    local side = edit.sides[edit.idx]
    if isNext(e) then edit.value = stepValue(p, edit.value, 1)
    elseif isPrev(e) then edit.value = stepValue(p, edit.value, -1)
    elseif e == EVT_VIRTUAL_ENTER then
      local old = getVal(su, p, side)
      if old ~= edit.value then
        setVal(su, p, side, edit.value)
        addHistory(su, p, side, old, edit.value)
        edit.changed = true
      end
      edit.idx = edit.idx + 1
      if edit.idx > #edit.sides then
        if edit.changed then writeSheet(); bestCache = nil end
        edit = nil
      else
        edit.value = getVal(su, p, edit.sides[edit.idx])
      end
    elseif e == EVT_VIRTUAL_EXIT then
      if edit.changed then writeSheet(); bestCache = nil end
      edit = nil
    end
  else
    if isNext(e) then sel = sel + 1 elseif isPrev(e) then sel = sel - 1 end
    if e == EVT_VIRTUAL_EXIT then go("menu"); return end
    if e == EVT_VIRTUAL_ENTER then
      local p = rows[sel]
      local sides = sidesOf(p)
      edit = { row = sel, sides = sides, idx = 1, value = getVal(su, p, sides[1]), changed = false }
    end
  end
  scrollFix(#rows, 6)

  lcd.clear()
  header(string.sub(su.name, 1, 14), "F    R")
  for r = 0, 6 do
    local i = top + r
    local p = rows[i]
    if p then
      local y = 9 + r * 8
      lcd.drawText(1, y, string.sub(p.name, 1, 13), SMLSIZE + ((i == sel and not edit) and INVERS or 0))
      local sides = sidesOf(p)
      for s = 1, #sides do
        local side = sides[s]
        local x = (side == "R") and (LCD_W - 1) or ((side == "F") and 92 or (LCD_W - 1))
        local v = getVal(su, p, side)
        local flags = SMLSIZE + RIGHT
        if edit and edit.row == i and edit.sides[edit.idx] == side then
          v = edit.value
          flags = flags + INVERS + BLINK
        end
        lcd.drawText(x, y, string.sub(shown(v, p), 1, 8), flags)
      end
    end
  end
end

local function runSetups(e)
  local n = #sheet.setups
  if isNext(e) then sel = sel + 1 elseif isPrev(e) then sel = sel - 1 end
  scrollFix(n, 5)
  if e == EVT_VIRTUAL_EXIT then go("menu"); return end
  if e == EVT_VIRTUAL_ENTER then
    local su = sheet.setups[sel]
    if not su.current then
      local old = currentSetup()
      for i = 1, n do sheet.setups[i].current = false end
      su.current = true
      sheet.history[#sheet.history + 1] = nowText(true) .. "|" .. su.name .. "|*current*||" ..
        (old and old.name or "") .. "|" .. su.name
      writeSheet()
      bestCache = nil
      msg = "Current: " .. su.name
    end
  elseif e == EVT_VIRTUAL_ENTER_LONG then
    -- copy the selected setup as a new one
    local src = sheet.setups[sel]
    local copy = { name = src.name .. " 2", current = false, date = today(), values = {} }
    for k, v in pairs(src.values) do
      if type(v) == "table" then
        local t = {}
        for kk, vv in pairs(v) do t[kk] = vv end
        copy.values[k] = t
      else
        copy.values[k] = v
      end
    end
    sheet.setups[n + 1] = copy
    sheet.history[#sheet.history + 1] = nowText(true) .. "|" .. copy.name .. "|*new*||copy of|" .. src.name
    writeSheet()
    sel = n + 1
    scrollFix(n + 1, 5)
  end

  local best = bestPerSetup()
  lcd.clear()
  header("SETUPS", modelName)
  lcd.drawText(1, 10, "NAME", SMLSIZE)
  lcd.drawText(92, 10, "DATE", SMLSIZE + RIGHT)
  lcd.drawText(LCD_W - 1, 10, "BEST", SMLSIZE + RIGHT)
  for r = 0, 4 do
    local i = top + r
    local su = sheet.setups[i]
    if su then
      local y = 18 + r * 8
      if su.current then lcd.drawText(1, y, ">", SMLSIZE) end
      lcd.drawText(6, y, string.sub(su.name, 1, 12), SMLSIZE + (i == sel and INVERS or 0))
      lcd.drawText(92, y, string.sub(su.date or "", 6, 10), SMLSIZE + RIGHT)
      lcd.drawText(LCD_W - 1, y, lapText(best[su.name]), SMLSIZE + RIGHT)
    end
  end
  local cur = sheet.setups[sel]
  if cur and cur.note and cur.note ~= "" then
    lcd.drawText(1, 58, string.sub(cur.note, 1, 30), SMLSIZE)   -- track note (edit on PC)
  else
    lcd.drawText(1, 58, "ENTER current  long ENTER copy", SMLSIZE)
  end
end

local function lapAverages(fromT, toT)
  local n, sum = 0, 0
  eachLap(function(t, lap, ms)
    if t >= fromT and (toT == nil or t < toT) then n = n + 1; sum = sum + ms end
  end)
  if n == 0 then return nil, 0 end
  return math.floor(sum / n), n
end

local function runHistory(e)
  local n = #sheet.history
  if n == 0 then
    lcd.clear()
    header("HISTORY", modelName)
    lcd.drawText(2, 20, "No changes yet", SMLSIZE)
    if e == EVT_VIRTUAL_EXIT then go("menu") end
    return
  end

  if detail then
    if e == EVT_VIRTUAL_EXIT or e == EVT_VIRTUAL_ENTER then detail = nil; return end
    lcd.clear()
    local h = detail.h
    header(string.sub(h[1], 1, 16), nil)
    lcd.drawText(1, 10, string.sub(h[2], 1, 20), SMLSIZE)
    lcd.drawText(1, 18, h[3] .. " " .. h[4] .. ": " .. h[5] .. " > " .. h[6], SMLSIZE)
    lcd.drawText(1, 30, "Laps before", SMLSIZE)
    lcd.drawText(LCD_W - 1, 30, lapText(detail.before) .. " (" .. detail.nb .. ")", SMLSIZE + RIGHT)
    lcd.drawText(1, 38, "Laps after", SMLSIZE)
    lcd.drawText(LCD_W - 1, 38, lapText(detail.after) .. " (" .. detail.na .. ")", SMLSIZE + RIGHT)
    lcd.drawText(1, 50, "average lap (count)", SMLSIZE)
    return
  end

  -- newest first
  if isNext(e) then sel = sel + 1 elseif isPrev(e) then sel = sel - 1 end
  scrollFix(n, 7)
  if e == EVT_VIRTUAL_EXIT then go("menu"); return end
  if e == EVT_VIRTUAL_ENTER then
    local idx = n - sel + 1
    local h = splitBar(sheet.history[idx])
    local prevT = idx > 1 and splitBar(sheet.history[idx - 1])[1] or "0000"
    local nextT = idx < n and splitBar(sheet.history[idx + 1])[1] or nil
    local b, nb = lapAverages(prevT, h[1])
    local a, na = lapAverages(h[1], nextT)
    detail = { h = h, before = b, nb = nb, after = a, na = na }
    return
  end

  lcd.clear()
  header("HISTORY", tostring(n))
  for r = 0, 6 do
    local i = top + r
    if i <= n then
      local h = splitBar(sheet.history[n - i + 1])
      local y = 9 + r * 8
      local what
      if h[3] == "*current*" then what = "> " .. (h[2] or "")
      elseif h[3] == "*new*" then what = "+ " .. (h[2] or "")
      else what = (h[3] or "") .. " " .. (h[4] or "") end
      lcd.drawText(1, y, string.sub(h[1] or "", 9, 10) .. "/" .. string.sub(h[1] or "", 6, 7), SMLSIZE)
      lcd.drawText(24, y, string.sub(what, 1, 12), SMLSIZE + (i == sel and INVERS or 0))
      if h[5] and h[6] and h[6] ~= "" and h[3] ~= "*new*" then
        lcd.drawText(LCD_W - 1, y, string.sub(h[5] .. ">" .. h[6], 1, 11), SMLSIZE + RIGHT)
      end
    end
  end
end

-- value of a param in the current setup (rear wins for F+R, e.g. tire dia)
local function numParam(name, side)
  local su = currentSetup()
  local p = findParam(name)
  if not p then return nil end
  local v
  if p.side == "F+R" then
    v = getVal(su, p, side or "R")
    if v == nil then v = getVal(su, p, "F") end
  elseif p.side == "F" or p.side == "R" then
    v = getVal(su, p, p.side)
  else
    v = getVal(su, p, "ALL")
  end
  return tonumber(v)
end

local function gearing(pinion)
  local spur = numParam("Spur")
  local internal = numParam("Internal") or 1.0
  local tire = numParam("Tire dia")
  if not spur or not pinion or pinion == 0 then return nil end
  local fdr = spur / pinion * internal
  local roll = tire and (math.pi * tire / fdr) or nil
  return fdr, roll
end

local function runGearing(e)
  if e == EVT_VIRTUAL_EXIT then go("menu"); return end
  local spur = numParam("Spur")
  local pinion = numParam("Pinion")
  local internal = numParam("Internal") or 1.0
  local tire = numParam("Tire dia")
  lcd.clear()
  header("GEARING", string.sub(sheet.car, 1, 10))
  local rows = {
    { "Spur", spur and (fmtNum(spur) .. "T") or "--" },
    { "Pinion", pinion and (fmtNum(pinion) .. "T") or "--" },
    { "Internal", string.format("%.2f", internal) },
    { "Tire dia", tire and string.format("%.1fmm", tire) or "--" },
  }
  for i = 1, #rows do
    lcd.drawText(1, 2 + i * 7, rows[i][1], SMLSIZE)
    lcd.drawText(LCD_W - 1, 2 + i * 7, rows[i][2], SMLSIZE + RIGHT)
  end
  lcd.drawLine(0, 38, LCD_W - 1, 38, DOTTED, 0)
  local fdr, roll = gearing(pinion)
  lcd.drawText(1, 41, "FDR", SMLSIZE)
  lcd.drawText(1, 49, fdr and string.format("%.2f", fdr) or "--", MIDSIZE)
  lcd.drawText(67, 41, "ROLLOUT", SMLSIZE)
  lcd.drawText(67, 49, roll and string.format("%.2f", roll) or "--", MIDSIZE)
  if roll then lcd.drawText(LCD_W - 1, 53, "mm", SMLSIZE + RIGHT) end
  if not spur or not pinion then
    lcd.drawText(1, 57, "Needs Spur and Pinion", SMLSIZE)
  end
end

local function runPinions(e)
  if e == EVT_VIRTUAL_EXIT then go("menu"); return end
  local pinion = numParam("Pinion")
  local spur = numParam("Spur")
  lcd.clear()
  header("PINION TABLE", spur and (fmtNum(spur) .. "T") or "")
  if not pinion or not spur then
    lcd.drawText(2, 20, "Needs Spur and Pinion", SMLSIZE)
    return
  end
  lcd.drawText(1, 10, "PIN", SMLSIZE)
  lcd.drawText(70, 10, "FDR", SMLSIZE + RIGHT)
  lcd.drawText(LCD_W - 1, 10, "ROLLOUT", SMLSIZE + RIGHT)
  for r = 0, 5 do
    local p = pinion - 2 + r
    if p > 0 then
      local y = 18 + r * 7
      local fdr, roll = gearing(p)
      local cur = (p == pinion)
      if cur then lcd.drawText(1, y, ">", SMLSIZE) end
      lcd.drawText(7, y, fmtNum(p) .. "T", SMLSIZE + (cur and INVERS or 0))
      lcd.drawText(70, y, fdr and string.format("%.2f", fdr) or "--", SMLSIZE + RIGHT)
      lcd.drawText(LCD_W - 1, y, roll and string.format("%.2fmm", roll) or "--", SMLSIZE + RIGHT)
    end
  end
end

local function runGraph(e)
  if e == EVT_VIRTUAL_EXIT then go("menu"); return end
  if not graph then
    -- last run of this model: laps after the last lap-number reset
    local laps, volts, last = {}, {}, nil
    eachLap(function(t, n, ms, v)
      if last == nil or n <= last then laps, volts = {}, {} end
      last = n
      if #laps < 60 then
        laps[#laps + 1] = ms
        volts[#laps] = v
      end
    end)
    graph = { laps = laps, volts = volts }
  end
  local laps, volts = graph.laps, graph.volts
  lcd.clear()
  header("LAP GRAPH", tostring(#laps) .. " laps")
  if #laps < 2 then
    lcd.drawText(2, 20, "Not enough laps", SMLSIZE)
    return
  end
  local mn, mx, sum = laps[1], laps[1], 0
  for i = 1, #laps do
    if laps[i] < mn then mn = laps[i] end
    if laps[i] > mx then mx = laps[i] end
    sum = sum + laps[i]
  end
  if mx == mn then mx = mn + 1 end
  local x0, y0, w, h = 1, 18, LCD_W - 2, 38
  lcd.drawText(1, 10, "best " .. lapText(mn), SMLSIZE)
  lcd.drawText(LCD_W - 1, 10, "avg " .. lapText(math.floor(sum / #laps)), SMLSIZE + RIGHT)
  lcd.drawRectangle(x0, y0, w, h)
  local px, py = nil, nil
  for i = 1, #laps do
    local x = x0 + 1 + math.floor((i - 1) * (w - 3) / (#laps - 1))
    -- faster laps higher
    local y = y0 + 1 + math.floor((laps[i] - mn) * (h - 3) / (mx - mn))
    if px then lcd.drawLine(px, py, x, y, SOLID, 0) end
    px, py = x, y
  end
  -- car battery per lap, dotted, on its own scale (only if logged)
  local vmn, vmx = nil, nil
  for i = 1, #laps do
    local v = volts[i]
    if v then
      if not vmn or v < vmn then vmn = v end
      if not vmx or v > vmx then vmx = v end
    end
  end
  if vmn then
    local span = vmx - vmn
    if span < 0.1 then span = 0.1 end
    local qx, qy = nil, nil
    for i = 1, #laps do
      local v = volts[i]
      if v then
        local x = x0 + 1 + math.floor((i - 1) * (w - 3) / (#laps - 1))
        local y = y0 + h - 2 - math.floor((v - vmn) * (h - 3) / span)
        if qx then lcd.drawLine(qx, qy, x, y, DOTTED, 0) end
        qx, qy = x, y
      end
    end
    lcd.drawText(1, 57, "max " .. lapText(mx), SMLSIZE)
    lcd.drawText(LCD_W - 1, 57, string.format("..V %.1f-%.1f", vmn, vmx), SMLSIZE + RIGHT)
  else
    lcd.drawText(1, 57, "top = fastest  " .. lapText(mx) .. " max", SMLSIZE)
  end
end

local function runParams(e)
  local n = #sheet.params
  if edit then
    local p = sheet.params[edit.row]
    local f = edit.fields[edit.idx]
    if isNext(e) or isPrev(e) then
      local d = isNext(e) and 1 or -1
      if f == "side" then
        local sides = { "F+R", "F", "R", "ALL" }
        local idx = 1
        for i = 1, 4 do if sides[i] == p.side then idx = i end end
        idx = idx + d
        if idx < 1 then idx = 4 end
        if idx > 4 then idx = 1 end
        p.side = sides[idx]
      else
        local st = tonumber(p.step) or 1
        if f == "step" then
          local steps = { 0.01, 0.05, 0.1, 0.25, 0.5, 1, 5, 10, 50, 100, 1000 }
          local idx = 1
          for i = 1, #steps do if steps[i] <= st + 1e-9 then idx = i end end
          idx = idx + d
          if idx < 1 then idx = 1 end
          if idx > #steps then idx = #steps end
          p.step = steps[idx]
        else
          p[f] = (tonumber(p[f]) or 0) + d * st
        end
      end
      edit.changed = true
    elseif e == EVT_VIRTUAL_ENTER then
      edit.idx = edit.idx + 1
      if edit.idx > #edit.fields then
        if edit.changed then writeSheet() end
        edit = nil
      end
    elseif e == EVT_VIRTUAL_EXIT then
      if edit.changed then writeSheet() end
      edit = nil
    end
  else
    if isNext(e) then sel = sel + 1 elseif isPrev(e) then sel = sel - 1 end
    if e == EVT_VIRTUAL_EXIT then go("menu"); return end
    if e == EVT_VIRTUAL_ENTER and n > 0 then
      local p = sheet.params[sel]
      local fields = { "side" }
      if p.type ~= "list" then fields = { "side", "step", "min", "max" } end
      edit = { row = sel, fields = fields, idx = 1, changed = false }
    end
  end
  scrollFix(n, 7)

  lcd.clear()
  header("PARAMS", tostring(n))
  for r = 0, 6 do
    local i = top + r
    local p = sheet.params[i]
    if p then
      local y = 9 + r * 8
      local editing = edit and edit.row == i
      lcd.drawText(1, y, string.sub(p.name, 1, 13), SMLSIZE + ((i == sel and not edit) and INVERS or 0))
      local function fld(name, txt, x)
        local fl = SMLSIZE + RIGHT
        if editing and edit.fields[edit.idx] == name then fl = fl + INVERS + BLINK end
        lcd.drawText(x, y, txt, fl)
      end
      fld("side", p.side or "ALL", 72)
      if p.type == "list" then
        lcd.drawText(LCD_W - 1, y, tostring(#(p.options or {})) .. " opts", SMLSIZE + RIGHT)
      elseif editing and edit.idx > 1 then
        local f = edit.fields[edit.idx]
        fld(f, f .. " " .. fmtNum(tonumber(p[f]) or 0, p.step), LCD_W - 1)
      else
        lcd.drawText(LCD_W - 1, y, (p.unit or "") .. " " .. tostring(p.step or ""), SMLSIZE + RIGHT)
      end
    end
  end
end

---------------------------------------------------------------- entry
local PAGES = {
  menu = runMenu, current = runCurrent, setups = runSetups, history = runHistory,
  gearing = runGearing, pinions = runPinions, graph = runGraph, params = runParams,
}

local function init()
  load()
  go("menu")
end

local function run(e)
  if page == "menu" and e == EVT_VIRTUAL_EXIT then return 1 end
  if page ~= "menu" and not sheet then go("menu") end
  local fn = PAGES[page]
  if fn then fn(e) end
  return 0
end

return { init = init, run = run }
