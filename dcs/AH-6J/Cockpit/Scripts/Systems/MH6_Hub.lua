-- Exterior rotor and cockpit controls: 34 poses, main phase, pedal, cyclic and collective.
-- The EFM publishes the existing geometric solver's result; this device is
-- the sole writer of the custom model arguments, independent of draw-buffer size.
local visual_pose=dofile(LockOn_Options.script_path.."Systems/J_Rotor_Visual_Pose.lua")
local visual_nr=get_param_handle("EFM_NR_RPM")
local base, count = 600, 209
local frame = get_param_handle("MH6_HUB_FRAME")
local valid = get_param_handle("MH6_HUB_VALID")
local handles, values = {}, {}
for i = 1, count do
    handles[i] = get_param_handle("MH6_HUB_ARG_" .. (base + i - 1))
end

local function report(message)
    if log and log.write then log.write("MH6_HUB", log.INFO, message) end
end
local connected, warned_missing, warned_invalid = false, false, false
local updates = 0

make_default_activity(0.01)
report("Hub animation device loaded; model arguments 600..808")

function update()
    updates = updates + 1
    local before = frame:get()
    if before <= 0 or before % 2 ~= 0 then
        if updates >= 500 and not connected and not warned_missing then
            report("No complete EFM hub pose received after 5 seconds")
            warned_missing = true
        end
        return
    end
    local finite = true
    for i = 1, count do
        local v = handles[i]:get()
        values[i] = v
        if v ~= v or v < -1.00001 or v > 1.00001 then finite = false end
    end
    local pose_valid = valid:get()
    local pose_rpm = visual_nr:get()
    -- Do not combine parts from different simulation frames.
    if frame:get() ~= before then return end
    if not finite then
        if not warned_invalid then report("Rejected a non-finite or out-of-range hub pose") end
        warned_invalid = true
        return
    end
    -- Match the counterclockwise source animation without changing EFM forces.
    if not visual_pose.apply(values,pose_rpm,pose_valid) then return end
    for i = 1, count do
        set_aircraft_draw_argument_value(base + i - 1, values[i])
    end
    if not connected then
        report("Applied first complete EFM hub pose; frame=" .. before)
        connected = true
    end
    if pose_valid < 0.5 and not warned_invalid then
        report("Hub solver supplied its neutral fallback pose")
        warned_invalid = true
    end
end

need_to_be_closed = false
