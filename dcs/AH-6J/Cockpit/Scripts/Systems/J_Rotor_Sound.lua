-- One authoritative player rotor-effects mix; native exterior reads its output.
-- Only J_AUDIO_V3_* parameters are written. FM and shake are read-only.
local mix=dofile(LockOn_Options.script_path..'Systems/J_Rotor_Sound_Logic.lua')
local shake=dofile(LockOn_Options.script_path..'Systems/J_Shake_Logic.lua')
local sensor=get_base_data()
local handles={}
for key,name in pairs({n1='EFM_N1_RPM',nr='EFM_NR_RPM',torque='V6_MR_TORQUE',inflow='V7_MR_INFLOW',
    ready='J_SHAKE_OUTPUT_VALID',session='J_SHAKE_SESSION',etl='J_SHAKE_ETL_INTENSITY'}) do
    handles[key]=get_param_handle(name)
end
local output={}
for _,name in ipairs({'SCHEMA','VALID','SEQUENCE','TIME','SESSION','X','Y','Z','ROTOR_GAIN','LOAD_GAIN','SLAP_GAIN','TRANSITION_GAIN'}) do
    output[name]=get_param_handle('J_AUDIO_V3_'..name)
end
local state=mix.new()
local host,sources,lastTime,lastSession,released,transport,owner
local sequence=0
local function invalidate()
    if transport and owner then transport.clear(owner) end
    output.VALID:set(0)
    output.ROTOR_GAIN:set(0);output.LOAD_GAIN:set(0);output.SLAP_GAIN:set(0);output.TRANSITION_GAIN:set(0)
end
local function stopAll()
    if sources then for _,s in pairs(sources) do s:stop() end end
end
local function control(source,pitch,gain)
    local playing=source:is_playing()
    if gain>(playing and .004 or .012) then
        source:update(pitch,gain,24000)
        if not playing then source:play_continue() end
    elseif playing then source:stop() end
end
make_default_activity(.02)
function post_initialize()
    released=false;invalidate();stopAll();state=mix.new()
    lastTime=get_model_time();lastSession=handles.session:get()
    -- Full path loads this module from THIS mod, even after folder relocation.
    -- Windows subsequently resolves the same loaded DLL by its unique basename
    -- in the exterior Lua state. No hardcoded username, file polling or sockets.
    if type(package)=='table' and type(package.loadlib)=='function' then
        local loader=package.loadlib(LockOn_Options.script_path..'../../bin/AH6J_AudioState.dll','luaopen_AH6J_AudioState')
        if loader then local ok,t=pcall(loader);if ok and type(t)=='table' and t.schema==3 then transport=t end end
    end
    if transport then owner=transport.claim()
    elseif type(log)=='table' and type(log.write)=='function' then
        log.write('AH6J_AUDIO_V3',log.ERROR or 1,'Audio transport unavailable; paired rotor effects muted')
    end
    if not host then
        host=create_sound_host('AH6J_AUDIO_V3_COCKPIT','2D',0,0,0)
        local prefix='Aircrafts/AH6J_LittleBird/'
        sources={whine=host:create_sound(prefix..'TurbineCockpit'),
            rotor=host:create_sound(prefix..'RotorLoadCockpit'),start=host:create_sound(prefix..'Start')}
    end
end
function update()
    if released or not sources then return end
    local now=get_model_time();local session=handles.session:get()
    if not mix.finite(now) then invalidate();stopAll();lastTime=nil;return end
    local dt=lastTime and now-lastTime or -1;lastTime=now
    if dt<0 or dt>1 or session~=lastSession then
        invalidate();stopAll();state=mix.new();lastSession=session
        return
    end
    if dt==0 then return end -- pause/duplicate callbacks cannot advance the mix
    local i={n1=handles.n1:get(),nr=handles.nr:get(),
        mrTorque=handles.torque:get(),inflow=handles.inflow:get(),tas=sensor.getTrueAirSpeed(),
        agl=sensor.getRadarAltitude(),g=sensor.getVerticalAcceleration(),verticalSpeed=sensor.getVerticalVelocity(),
        etlActivity=handles.etl:get()/shake.etl_intensity}
    i.valid=handles.ready:get()>.5
    for _,k in ipairs({'n1','nr','mrTorque','inflow','tas','agl','g','verticalSpeed','etlActivity'}) do
        if not mix.finite(i[k]) then i.valid=false end
    end
    if not i.valid then invalidate();stopAll();state=mix.new();return end
    local o=mix.update(state,i,dt)
    control(sources.whine,o.whinePitch,o.whineGain)
    if o.startTrigger then sources.start:play_once() end
    if o.startGain>.004 then sources.start:update(o.startPitch,o.startGain,24000)
    elseif sources.start:is_playing() then sources.start:stop() end
    -- Odd/even sequence plus VALID brackets the publication. The native
    -- reader discards incomplete snapshots; it never writes cockpit state.
    output.VALID:set(0);sequence=2*math.floor(sequence/2)+1;output.SEQUENCE:set(sequence)
    local x,y,z=sensor.getSelfCoordinates()
    if not (mix.finite(x) and mix.finite(y) and mix.finite(z)) then invalidate();sources.rotor:stop();return end
    local published=transport and transport.publish(owner,now,session,x,y,z,o.rotorGain,o.loadGain,o.slapGain,o.transitionGain)
    if not published then invalidate();sources.rotor:stop();return end
    control(sources.rotor,o.rotorPitch,o.rotorGain)
    output.SCHEMA:set(3);output.TIME:set(now);output.SESSION:set(session)
    output.X:set(x);output.Y:set(y);output.Z:set(z)
    output.ROTOR_GAIN:set(o.rotorGain);output.LOAD_GAIN:set(o.loadGain)
    output.SLAP_GAIN:set(o.slapGain);output.TRANSITION_GAIN:set(o.transitionGain)
    sequence=sequence+1;output.SEQUENCE:set(sequence);output.VALID:set(1)
end
function release() invalidate();stopAll();released=true end
need_to_be_closed=false
