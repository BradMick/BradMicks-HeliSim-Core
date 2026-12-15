-- J cockpit instruments. Display logic owns only J_* parameters.
-- Aircraft physics, engine, fuel and electrical simulation remain in their existing devices.
dofile(LockOn_Options.script_path.."command_defs.lua")
local dev, sensor = GetSelf(), get_base_data()
local drums = dofile(LockOn_Options.script_path.."J_Instruments/drum_math.lua")
local drum_values = {}
local dt = 0.02
make_default_activity(dt)
local handles = {}
local function H(name)
    if not handles[name] then handles[name] = get_param_handle(name) end
    return handles[name]
end
local function set(name, value) H(name):set(value) end
local function clamp(x, lo, hi) return math.max(lo, math.min(hi, x)) end
local function interp(x, points)
    if x <= points[1][1] then return points[1][2] end
    for i=2,#points do
        if x <= points[i][1] then
            local a,b=points[i-1],points[i]
            return a[2]+(b[2]-a[2])*(x-a[1])/(b[1]-a[1])
        end
    end
    return points[#points][2]
end
local function turn(degrees) return (degrees % 360)/360 end
local function update_drums(prefix, value, digits)
    local previous = drum_values[prefix]
    local shown = previous and (previous+(value-previous)*(1-math.exp(-dt/.08))) or value
    if math.abs(shown-value)<.000001 then shown=value end
    drum_values[prefix]=shown
    if prefix=='J_DRUM_ALT' then
        -- Hundreds roll continuously. Thousands and ten-thousands carry
        -- with the hundreds wheel during its final 9-to-0 revolution step.
        local hundreds=clamp(shown,0,99900)/100
        for column=1,3 do
            set(prefix..'_'..column,drums.phase(hundreds,10^(3-column)))
        end
        set(prefix..'_4',0)
        set(prefix..'_5',0)
    else
        for column=1,digits do
            set(prefix..'_'..column,drums.phase(shown,10^(digits-column)))
        end
    end
end
local FT, KNOT = 3.280839895, 1.943844492
local setting, adi_adjust, radar_lo, radar_hi = 29.92, 0, 100, 1000
local adi_caged = false
local qnh_min, qnh_span = 2810, 290 -- hundredths of inHg
local pressure_sample_height, needle_feet
local needle_response = 1-math.exp(-dt/.08)
local radar_on, radar_test, lamp_test = true, false, false
local clock_mode, clock_running, elapsed, control_start = 1, false, 0, nil
local previous_clock_time = nil
local dc, ac = H("DC_Bus_Voltage"), H("AC_115_Bus_Voltage")
local pressure, temperature = nil, 15
local weather_counter = 0
local weather_ok, weather_module = pcall(require, 'Weather')
local weather_api = weather or ((weather_ok and type(weather_module)=='table') and weather_module or nil)
local magnetic_last = 0
local diagnostic_ticks=0
-- Match the supplied radar-altimeter scale: 0 bottom, 100 left,
-- 200 top, 1500 right. Both threshold bugs use the same calibration.
local radar_scale={{0,180},{100,270},{200,360},{500,380.77},{1000,415.38},{1500,450}}
-- Angles are measured from the authored left-pointing needle, against the J artwork.
local asi_scale={{0,105},{20,150},{40,195},{60,240},{80,285},{100,330},{120,375},{140,420},{150,442.5}}
local vvi_scale={{-6000,-180},{-4000,-135},{-2000,-90},{-1000,-45},{-500,-23},{0,0},{500,23},{1000,45},{2000,90},{4000,135},{6000,180}}
local function radar_angle(feet) return turn(interp(feet,radar_scale)) end
local timezone_hours={Caucasus=3,Nevada=-8,["Persian Gulf"]=4,Syria=2,SinaiMap=2,MarianaIslands=10,Falklands=-3,Normandy=1,["The Channel"]=0,Kola=2,Afghanistan=4.5,Iraq=3}
local theatre = get_terrain_related_data and get_terrain_related_data("name") or ""
local utc_offset=timezone_hours[theatre]
local listened={device_commands.AltimeterSet,device_commands.ADIadjust,device_commands.LOset,device_commands.HIset,
    J_commands.RadarPower,J_commands.RadarTest,J_commands.LampTest,J_commands.ClockSelect,J_commands.ClockControl,J_commands.ADICage}
for _,command in ipairs(listened) do dev:listen_command(command) end
function SetCommand(command,value)
    if command==device_commands.AltimeterSet then
        setting=(qnh_min+math.floor(clamp(value,0,1)*qnh_span+.5))/100
    elseif command==device_commands.ADIadjust then adi_adjust=clamp(value,-1,1)*math.rad(10)
    elseif command==J_commands.ADICage then adi_caged=value>.5
    elseif command==device_commands.LOset then radar_lo=clamp(radar_lo+value*100,0,1500)
    elseif command==device_commands.HIset then radar_hi=clamp(radar_hi+value*100,0,1500)
    elseif command==J_commands.RadarPower and value>.5 then radar_on=not radar_on
    elseif command==J_commands.RadarTest then radar_test=value>.5
    elseif command==J_commands.LampTest then lamp_test=value>.5
    elseif command==J_commands.ClockSelect and value>.5 then
        clock_mode=(clock_mode+1)%3
        if clock_mode==0 and not utc_offset then clock_mode=1 end
    elseif command==J_commands.ClockControl then
        if value>.5 then control_start=get_model_time()
        elseif control_start then
            if get_model_time()-control_start>=1.0 then elapsed=0;clock_running=false
            else clock_running=not clock_running end
            control_start=nil
        end
    end
end
-- Cockpit Weather uses Celsius and Pascals. getSelfCoordinates returns
-- three values; a named table field would otherwise retain only X.
local weather_position, weather_error = nil, 'not sampled'
local function finite(value)
    return type(value)=='number' and value==value and math.abs(value)<math.huge
end
local function longitudinal_ias()
    -- DCS supplies wind-relative XYZ in world axes. getHeading is positive
    -- from +X towards -Z. Only the horizontal nose-to-tail projection counts.
    local x,y,z=sensor.getSelfAirspeed()
    if type(x)=='table' then x,y,z=x.x,x.y,x.z end
    if not (finite(x) and finite(y) and finite(z)) then return 0 end
    local heading=sensor.getHeading()
    local longitudinal=math.abs(x*math.cos(heading)-z*math.sin(heading))
    local total=math.sqrt(x*x+y*y+z*z)
    if total<.00001 then return 0 end
    return sensor.getIndicatedAirSpeed()*KNOT*math.min(1,longitudinal/total)
end
local function read_weather()
    pressure=nil
    weather_position=nil
    weather_error='unavailable'
    if weather_api and weather_api.getTemperatureAndPressureAtPoint then
        local x,y,z=sensor.getSelfCoordinates()
        if type(x)=='table' then x,y,z=x.x,x.y,x.z end
        if finite(x) and finite(y) and finite(z) then
            weather_position={x=x,y=y,z=z}
            local ok,t,p=pcall(weather_api.getTemperatureAndPressureAtPoint,{position=weather_position})
            if ok and finite(t) and finite(p) and t>=-100 and t<=80 and p>=500 and p<=120000 then
                temperature=t
                pressure=p
                pressure_sample_height=sensor.getBarometricAltitude()
                weather_error='ok'
                set('J_WEATHER_VALID',1)
                return
            end
            weather_error=ok and 'invalid weather values' or tostring(t)
        else
            weather_error='invalid aircraft coordinates'
        end
    end
    set('J_WEATHER_VALID',0)
end

function update()
    local powered=dc:get()>=20
    local gyro_powered=powered and ac:get()>=100
    set('J_DC',powered and 1 or 0)
    set('J_AC',gyro_powered and 1 or 0)
    weather_counter=weather_counter-dt
    if weather_counter<=0 then read_weather();weather_counter=0.10 end
    local altitude
    if pressure then
        -- Temperature-compensated pressure altitude: invert the hydrostatic
        -- pressure law using local Kelvin temperature and the 6.5 K/km lapse.
        -- The selected sea-level pressure remains manual; it is not fixed at 29.92.
        local delta_height=sensor.getBarometricAltitude()-pressure_sample_height
        local temperature_kelvin=temperature+273.15
        altitude=(temperature_kelvin/0.0065*((setting*3386.389/pressure)^0.1902632365-1)+delta_height)*FT
    else
        altitude=sensor.getBarometricAltitude()*FT+(setting-29.92)*1000
    end
    set('J_ALTITUDE_FT',altitude)
    -- Smooth feet before wrapping the pointer, including descent through zero.
    needle_feet = needle_feet and needle_feet+(altitude-needle_feet)*needle_response or altitude
    set('J_ALT_NEEDLE',turn(90+needle_feet*.36))
    set('J_ALT_DIGITS',math.floor(clamp(altitude,0,99999)/100)*100)
    set('J_QNH_IN',setting)
    set('J_QNH_MB',math.floor(setting*33.86389+.5))
    update_drums('J_DRUM_ALT',clamp(altitude,0,99999),5)
    update_drums('J_DRUM_QNH_MB',setting*33.86389,4)
    update_drums('J_DRUM_QNH_IN',math.floor(setting*100+.5),4)
    local indicated_knots=longitudinal_ias()
    set('J_ASI_NEEDLE',turn(interp(indicated_knots,asi_scale)))
    -- Read-only VRS feed: exactly the value used by this airspeed gauge.
    if finite(indicated_knots) and indicated_knots>=0 then
        set('J_VRS_IAS_KT',indicated_knots)
        set('J_VRS_IAS_SEQUENCE',H('J_VRS_IAS_SEQUENCE'):get()+1)
        set('J_VRS_IAS_VALID',1)
    else
        set('J_VRS_IAS_VALID',0)
    end
    set('J_VVI_NEEDLE',interp(sensor.getVerticalVelocity()*FT*60,vvi_scale)/360)
    local pitch,roll=sensor.getPitch(),sensor.getRoll()
    if adi_caged then
        set('J_ADI_PITCH',0);set('J_ADI_ROLL',0)
    elseif gyro_powered then
        set('J_ADI_PITCH',clamp(-(pitch-adi_adjust)/(2*math.pi),-.25,.25))
        set('J_ADI_ROLL',-roll/(2*math.pi))
    end
    set('J_ADI_OFF',(gyro_powered and not adi_caged) and 0 or 1)
    -- A slip ball follows apparent lateral/vertical acceleration, not sideslip angle.
    local lateral,vertical=sensor.getLateralAcceleration(),sensor.getVerticalAcceleration()
    set('J_SLIP',clamp(lateral/math.max(.1,math.abs(vertical))*2,-1,1))
    -- DCS magnetic heading already increases clockwise from magnetic north.
    magnetic_last=math.deg(sensor.getMagneticHeading())%360
    -- The authored card is offset; positive rotation advances its reversed headings.
    set('J_COMPASS',turn(magnetic_last+158))
    set('J_HEADING',math.floor(magnetic_last+.5)%360)
    -- The aligned skid support plane is 1.71770 m below the aircraft origin.
    -- Subtract its projected vertical offset, replacing the old arbitrary six feet.
    local ralt=math.max(0,(sensor.getRadarAltitude()-1.717702579*math.cos(pitch)*math.cos(roll))*FT)
    local valid=powered and radar_on and math.abs(pitch)<math.rad(35) and math.abs(roll)<math.rad(45) and ralt<=1500
    if powered and radar_on and radar_test then ralt=100;valid=true end
    set('J_RALT_VALID',valid and 1 or 0)
    set('J_RALT_OFF',valid and 0 or 1)
    set('J_RALT_FT',valid and math.floor(ralt+.5) or 0)
    set('J_RALT_NEEDLE',radar_angle(valid and ralt or 0))
    set('J_RALT_LO_NEEDLE',turn(interp(radar_lo,radar_scale)+45))
    set('J_RALT_HI_NEEDLE',radar_angle(radar_hi))
    set('J_RALT_LO',valid and ralt<radar_lo and 1 or 0)
    set('J_RALT_HI',valid and ralt>radar_hi and 1 or 0)
    -- Separate model arguments consume the legacy EFM readings; no second writer.
    local oil_pressure=get_cockpit_draw_argument_value(319)*200
    local n1=H('EFM_N1_RPM'):get()
    set('J_OIL_PRESS',powered and clamp(oil_pressure,0,150) or 0)
    set('J_OIL_TEMP',powered and H('J_OIL_TEMP_C'):get() or 0)
    set('J_N1',n1)
    set('J_N1_NEEDLE',turn(105+clamp(n1,0,110)*2.5))
    set('J_N1_FINE_NEEDLE',turn(-45+(n1%10)*36))
    set('J_OAT_C',temperature)
    set('J_FUEL_LB',clamp(H('MH6_INTERNAL_FUEL_KG'):get()*2.204622622,0,400))
    -- Keep each 20 lb segment lit until its full interval has been consumed.
    set('J_FUEL_BAR_COUNT',math.ceil(H('J_FUEL_LB'):get()/20))
    set('J_FUEL_HUNDREDS',H('J_FUEL_LB'):get()/100)
    set('J_TOT',H('ENGINE_TOT'):get())
    set('J_TRQ',H('ENGINE_TRQ'):get())
    set('J_N2',H('EFM_N2_RPM'):get())
    set('J_NR',H('EFM_NR_RPM'):get())
    for i=0,15 do
        local state=get_cockpit_draw_argument_value(411+i)>.5
        set('J_CAUTION_'..i,powered and (lamp_test or state) and 1 or 0)
    end
    local now=get_model_time()
    if previous_clock_time and clock_running then elapsed=elapsed+math.max(0,now-previous_clock_time) end
    previous_clock_time=now
    local clock_seconds=get_absolute_model_time()
    if clock_mode==0 and utc_offset then clock_seconds=clock_seconds-utc_offset*3600 end
    if clock_mode==2 then clock_seconds=elapsed end
    clock_seconds=math.floor(clock_seconds)%86400
    set('J_CLOCK_MAIN',clock_seconds)
    set('J_CLOCK_HH',math.floor(clock_seconds/3600))
    set('J_CLOCK_MM',math.floor(clock_seconds/60)%60)
    set('J_CLOCK_SS',clock_seconds%60)
    set('J_CLOCK_ET',math.floor(elapsed)%6000)
    set('J_CLOCK_ET_MM',math.floor(elapsed/60)%100)
    set('J_CLOCK_ET_SS',math.floor(elapsed)%60)
    set('J_CLOCK_MODE',clock_mode)
    -- Native text_using_parameter consumes numeric values. Never pass %s:
    -- during loading a parameter can still be its initial numeric zero.
    for i=1,10 do
        local key=string.format('RWR_CONTACT_%02d_',i)
        local kind=H(key..'UNIT_TYPE'):get()
        local number=tonumber(string.match(tostring(kind),'%d+')) or 0
        local general=H(key..'GENERAL_TYPE'):get()
        if general~=1 then number=0 end
        set('J_RWR_CODE_'..i,number)
        set('J_RWR_DISTANCE_'..i,clamp(1-H(key..'POWER'):get()+.1,0,1.1))
    end
    diagnostic_ticks=diagnostic_ticks+1
    if diagnostic_ticks==50 and log and log.write then
        log.write('AH6J_INSTRUMENTS',log.INFO,string.format('Numeric displays initialized; weather=%d OAT=%.1fC DC=%.1fV AC=%.1fV N1=%.1f N2=%.1f NR=%.1f oil=%.1fC magnetic=%.1f',H('J_WEATHER_VALID'):get(),temperature,dc:get(),ac:get(),n1,H('J_N2'):get(),H('J_NR'):get(),H('J_OIL_TEMP_C'):get(),magnetic_last))
    end
    -- Bounded diagnostics for the next DCS validation: the first minute only.
    if (diagnostic_ticks==50 or (diagnostic_ticks<=3000 and diagnostic_ticks%250==0)) and log and log.write then
        local pos=weather_position or {x=0,y=0,z=0}
        log.write('AH6J_ALTIMETER',log.INFO,string.format(
            'sample=%s xyz=%.1f,%.1f,%.1f pressure=%.1fPa OAT=%.1fC qnh=%.2finHg indicated=%.1fft sensor=%.1fft needle=%.4f',
            weather_error,pos.x,pos.y,pos.z,pressure or -1,temperature,setting,altitude,sensor.getBarometricAltitude()*FT,H('J_ALT_NEEDLE'):get()))
    end
    -- Preserve legacy read-only consumers, with corrected units and heading.
    set('CURRENT_RALT',valid and ralt or 0);set('RALT_OFF',valid and 0 or 1)
    set('CURRENT_HDG',magnetic_last);set('CURRENT_FUELT',math.max(0,sensor.getTotalFuelWeight()*2.204622622))
end
function post_initialize()
    set('J_VRS_IAS_VALID',0);set('J_VRS_IAS_SEQUENCE',0)
    radar_on=true
    dev:performClickableAction(device_commands.AltimeterSet,(setting*100-qnh_min)/qnh_span,false)
    update()
end
need_to_be_closed=false
