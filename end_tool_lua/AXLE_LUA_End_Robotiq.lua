-- FAIRINO end-tool Lua open protocol: Robotiq 2F-85 / 2F-140 (Modbus RTU)
--
-- Built on the gripper example in the FAIRINO manual (Peripherals > end Lua open protocol).
-- The controller sends one command per GetGripCmd():
--   Rcmd1 : 1 = a command is valid
--   Rcmd2 : gripper address on the controller (1..8); ignored, the Robotiq ID is ROBOTIQ_ID
--   Rcmd3 : command type
--            1 execute motion   2 initialize (activate)   3 set position   4 set speed   5 set torque
--            7 read status      8 read init state         9 read fault
--           10 read position   11 read speed             12 read torque
--   Rcmd4 : data for set commands (percent 0..100, same as MoveGripper)
--
-- Robotiq registers (Robotiq 2F manual, Modbus RTU): write FC 0x10 from 0x03E8
--   [action: bit0 rACT, bit3 rGTO][0] [0][position 0 open..255 closed] [speed][force];
--   read FC 0x04 from 0x07D0, 6 bytes: status (bit0 gACT, bit3 gGTO, bit4-5 gSTA, bit6-7 gOBJ),
--   reserved, fault, position echo, position, current (x10 mA).
--
-- Behaviour:
--   * At script start: reset + activate once (calibration stroke = proof the script runs).
--   * Command 3 (set position) starts the motion immediately. Opening (target at least
--     OPEN_MARGIN_RAW more open than the position read just before the move) always runs at
--     OPEN_SPEED / OPEN_FORCE; anything else (closing, or that read failed) uses the stored
--     speed/force. So the speed/torque function codes can stay off on the controller (they delay
--     every move by ~300 ms). Commands 4/5 only store speed/force; command 1 is acknowledged only.
--   * Stored speed/force at script start: DEFAULT_SPEED / DEFAULT_FORCE (the ROS grasp values).
--     They are lost at every restart of the end board.
--   * Command 2 (initialize) writes rACT=1 only, never a reset, so repeats do not abort calibration.
--   * Commands 7 and 8 read the status from the gripper; 9..12 answer from that cache.
--   * Every command is answered with GripStateBack (missing answers raise gripper fault 8).

ROBOTIQ_ID = 0x09
RX_WAIT_MS = 10        -- wait after sending before reading the reply (example uses 10 ms)

function Pct2Raw(p)    -- percent 0..100 -> integer 0..255
  p = p or 0
  if p < 0 then p = 0 end
  if p > 100 then p = 100 end
  return ((p * 255 + 50) // 100) | 0   -- '| 0' makes an integer without the math library
end

function Raw2Pct(r)    -- 0..255 -> integer percent 0..100
  return ((r * 100 + 127) // 255) | 0
end

-- Robotiq gOBJ -> FAIRINO status for command 7: 0 moving, 1 done, 2 done with object
function ObjToState(gObj)
  if gObj == 0x00 then
    return 0x00
  elseif gObj == 0x03 then
    return 0x01
  else
    return 0x02
  end
end

DEFAULT_SPEED = 128    -- raw 0..255: 50 %, the grasp speed of the ROS driver (gripper_vel)
DEFAULT_FORCE = 3      -- raw 0..255: 1 %, the grasp force of the ROS driver (gripper_force)
OPEN_SPEED = 255       -- raw: opening moves always run at full speed
OPEN_FORCE = 255       -- raw: and full force
OPEN_MARGIN_RAW = 3    -- raw (~1 % of travel): at least this much more open = opening

Pos, Speed, Force = 0, DEFAULT_SPEED, DEFAULT_FORCE   -- raw; commands 4/5 replace Speed/Force
Booted = 0                        -- 0 until the one-time activation at script start has run
StStatus, StFault, StPos, StCur = 0, 0, 0, 0   -- cached from the last status read
StValid = 0
LastRxN = 0   -- byte count of the last status reply (debug, see command 9)

-- Read the 3 input registers from 0x07D0 and update the cache. Returns 1 when the reply is valid.
function ReadStatus()
  local T = {ROBOTIQ_ID, 0x04, 0x07, 0xD0, 0x00, 0x03, 0x00, 0x00}
  T[7], T[8] = CrcValue(T[1], T[2], T[3], T[4], T[5], T[6])
  EndTxGripData(T[1], T[2], T[3], T[4], T[5], T[6], T[7], T[8])
  DelayMs(RX_WAIT_MS)
  local n, r1, r2, r3, r4, r5, r6, r7, r8, r9, r10, r11 = EndRxGripData()
  n = n or 0             -- no reply may return nil; nil arithmetic would stop the script
  LastRxN = n
  -- the manual example gets n == 8 for a 7-byte reply, so accept len and len + 1
  if ((n ~= 11) and (n ~= 12)) or (r11 == nil) then return 0 end
  local c1, c2 = CrcValue(r1, r2, r3, r4, r5, r6, r7, r8, r9)
  if (r1 == ROBOTIQ_ID) and (r2 == 0x04) and (r3 == 0x06) and (r10 == c1) and (r11 == c2) then
    StStatus, StFault, StPos, StCur = r4, r6, r8, r9
    StValid = 1
    return 1
  end
  return 0
end

-- Write the 3 output registers from 0x03E8 in one FC 0x10 frame. Returns 1 when acknowledged.
function WriteOutputs(action, pos, speed, force)
  local T = {ROBOTIQ_ID, 0x10, 0x03, 0xE8, 0x00, 0x03, 0x06,
             action, 0x00, 0x00, pos, speed, force, 0x00, 0x00}
  T[14], T[15] = CrcValue(T[1], T[2], T[3], T[4], T[5], T[6], T[7],
                          T[8], T[9], T[10], T[11], T[12], T[13])
  EndTxGripData(T[1], T[2], T[3], T[4], T[5], T[6], T[7], T[8],
                T[9], T[10], T[11], T[12], T[13], T[14], T[15])
  DelayMs(RX_WAIT_MS)
  local n, r1, r2, r3, r4, r5, r6, r7, r8 = EndRxGripData()
  n = n or 0
  if ((n ~= 8) and (n ~= 9)) or (r8 == nil) then return 0 end   -- no/short reply: skip CRC on nil
  local c1, c2 = CrcValue(r1, r2, r3, r4, r5, r6)
  if (r1 == ROBOTIQ_ID) and (r2 == 0x10) and (r7 == c1) and (r8 == c2) then
    return 1
  end
  return 0
end

while(1)
do
  IwdgTaskHandle()
  MainLoop()
  UpDownLoadHandle()
  SdoRwPara()
  EndErrClear()
  local BFlag = LuaBreak()
  if (BFlag == 1) then
    break
  end

  -- Once at script start: reset, then activate (calibration stroke = the script runs).
  if Booted == 0 then
    Booted = 1
    WriteOutputs(0x00, 0x00, 0x00, 0x00)
    DelayMs(50)
    WriteOutputs(0x01, 0x00, 0x00, 0x00)
  end

  Rcmd1, Rcmd2, Rcmd3, Rcmd4 = GetGripCmd()
  if (Rcmd1 == 1) then
    if (Rcmd3 == 1) then          -- execute / enable: acknowledge only
      -- Motion is started by command 3. rGTO=1 here during activation latched fault 0x05.
      GripStateBack(0x03)         -- same ack byte as the manual example
    elseif (Rcmd3 == 2) then      -- initialize: activate only (rACT=1), no reset
      -- The controller repeats this command; a reset on every repeat aborted the calibration.
      WriteOutputs(0x01, 0x00, 0x00, 0x00)
      GripStateBack(0x03)
    elseif (Rcmd3 == 3) then      -- set position (percent) and start the motion right away
      Pos = Pct2Raw(Rcmd4)
      -- Fresh position read: a stale one could turn a grasp into a full-force move.
      -- If the read fails the move counts as closing (gentle).
      if (ReadStatus() == 1) and (Pos + OPEN_MARGIN_RAW <= StPos) then
        WriteOutputs(0x09, Pos, OPEN_SPEED, OPEN_FORCE)   -- opening
      else
        WriteOutputs(0x09, Pos, Speed, Force)             -- closing
      end
      GripStateBack(0x03)
    elseif (Rcmd3 == 4) then      -- set speed (percent)
      Speed = Pct2Raw(Rcmd4)
      GripStateBack(0x03)
    elseif (Rcmd3 == 5) then      -- set torque/force (percent)
      Force = Pct2Raw(Rcmd4)
      GripStateBack(0x03)
    -- Unknown commands and failed reads are answered with a default (no answer = fault 8).
    elseif (Rcmd3 == 7) then      -- read motion status (fresh bus read)
      if ReadStatus() == 1 then
        if ((StStatus & 0x08) >> 3) == 0 then
          GripStateBack(0x01)     -- gGTO=0: no motion requested -> idle/done
        else
          GripStateBack(ObjToState((StStatus & 0xC0) >> 6))
        end
      else
        GripStateBack(0x00)       -- read failed: report "moving"
      end
    elseif (Rcmd3 == 8) then      -- read init state: 1 when gSTA == 3 (activation complete)
      ReadStatus()                -- fresh read
      if (StValid == 1) and (((StStatus & 0x30) >> 4) == 0x03) then
        GripStateBack(1)
      else
        GripStateBack(0)
      end
    elseif (Rcmd3 == 9) then      -- read fault (0xE0 + reply length until a read succeeds)
      if StValid == 1 then GripStateBack(StFault) else GripStateBack(0xE0 + (LastRxN & 0x1F)) end
    elseif (Rcmd3 == 10) then     -- read position (percent)
      if StValid == 1 then GripStateBack(Raw2Pct(StPos)) else GripStateBack(0) end
    elseif (Rcmd3 == 11) then     -- read speed: no feedback on a Robotiq; the set value
      GripStateBack(Raw2Pct(Speed))
    elseif (Rcmd3 == 12) then     -- read torque: motor current byte (x10 mA)
      if StValid == 1 then GripStateBack(StCur) else GripStateBack(0) end
    else                          -- functions this gripper does not have (rotary etc.)
      GripStateBack(0)
    end
  end
  LuaGc()
end
