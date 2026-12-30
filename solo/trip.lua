-- Only a matching host acknowledgement changes the public driving state.
local vehicle,active,tripProfile,tripEpoch
local prefs={slide=true,cinematic=true}
local api={}
function api.isDriving(id)
    return active==true and id==tostring(vehicle)
end
local pending,token,started,lastAck,style,serial=false,nil,0,0,2,0
local original,retained=nil,false
local modes={22,29,37}
local titles={"Precision","Johnny","Full Send"}
local function notify(text)
    pcall(function() Game.GetPlayer():SetWarningMessage(text,SimpleMessageType.Autodrive) end)
end
-- Parked advisory only. Never create a request, change a marker or arm the car.
local lastHint,checkedHint,checks
local function preview(q,car)
    if not q or (q.x==0 and q.y==0 and q.z==0) then lastHint,checkedHint=nil,nil;return end
    if seq%6~=0 then return end
    local tag=table.concat({epoch,tostring(car:GetEntityID().hash),q.x,q.y,q.z},' ')
    if lastHint==tag then return end
    if checkedHint~=tag then checkedHint,checks=tag,0 end
    if checks>=6 then return end
    local v=car:GetLinearVelocity()
    if v.x*v.x+v.y*v.y>.14*.14 then return end
    checks=checks+1
    local file=io.open('pinhint','r')
    if not file then return end
    local line=file:read(240)
    file:close()
    if not line then return end
    local n,goal,hint,echo=line:match('^(%d+) (.-) (%a+) (%d+)%s*$')
    if not n or n~=echo or goal~=tag or seq<tonumber(n) or seq-tonumber(n)>30 then return end
    local notices={
        above='Pin above nearby street. Zoom in and mark the road centre.',
        below='Pin below nearby street. Zoom in and mark the road centre.',
        offset='Pin beyond the lane. I may have to stop short. Mark the street centre.',
        outbound='Only exits at this pin. Mark the approach road before the junction.',
        away='No street at pin level. Zoom in and mark the road centre.'}
    if notices[hint] then
        lastHint=tag
        notify('Autopilot  |  '..notices[hint])
    end
end
local function pursued()
    local ps=Game.GetScriptableSystemsContainer():Get('PreventionSystem')
    return ps and ps:IsChasingPlayer()
end
local function danger(pl)
    if pl:IsInCombat() or pl:PSIsInDriverCombat() then return true end
    local ok,hot=pcall(pursued)
    return ok and hot==true
end
-- A combat transition can hide the minimap marker. Retain only the
-- selected XYZ, never create a game marker or follow a different pin.
recoverPin=function(q,pl,car)
    if not token then pcall(preview,q,car) end
    if not token or not original or vehicle~=car:GetEntityID().hash then return q end
    if q and (q.x~=0 or q.y~=0 or q.z~=0) then return q end
    if retained or danger(pl) then
        retained=true
        return original
    end
    return q
end
-- The profile is descriptive. v1 has no certified calibration numbers.
-- Keep the stock model and the pilot's own measured braking bound.
local function handlingProfile(id)
    local ok,r=pcall(function()
        return GetMod('SilverhandHandling').getResponse(id)
    end)
    if ok and type(r)=='table' and r.version==1 and r.vehicleId==id and
        (r.profile=='grip' or r.profile=='arcade' or r.profile=='drift' or r.profile=='rush') then
        return r.profile
    end
    return 'stock'
end
local handling='stock'
local assistCode={grip=1,arcade=2,drift=3,rush=4}
activeAssist=function(id)
    if not active or id~=tostring(vehicle) then return end
    handling=handlingProfile(id)
    return assistCode[handling]
end
local function emit(kind)
    for _,name in ipairs({'SilverhandDriverModels','SilverhandPersonality','SilverhandHandling'}) do
        pcall(function()
            local listener=GetMod(name)
            if listener and type(listener.onDriveEvent)=='function' then
                listener.onDriveEvent({v=1,kind=kind,vehicle=tostring(vehicle),trip=token,
                    controller='independent',profile=tripProfile,handling=handling})
            end
        end)
    end
end
local function finish(event)
    local was=active
    passingSurvey,mountedSurvey,pending,active=false,false,false,false
    pcall(write,'request','OFF')
    if token then emit(was and event=='arrived' and 'arrival' or 'stop') end
    token,vehicle,original,retained=nil,nil,nil,false
    if event=='disconnected' then notify('Autopilot  |  No connected route. Face down the lane and mark the street centre.')
    elseif event=='offroad' then notify('Autopilot  |  No street at that pin. Mark a road near the entrance.')
    elseif event=='arrived' and was then notify('Autopilot  |  Arrived. Controls released.')
    elseif event=='fail' and not was then notify('Autopilot  |  No safe route or driver unavailable')
    elseif was then notify('Autopilot  |  Disconnected. Take control.') end
end
local function cancel(reason)
    revoke()
    finish(reason)
end
local function toggle()
    if pending or active then
        cancel('hand')
        return
    end
    if not valid then notify('Autopilot  |  Park in the driver seat and close menus');return end
    local car=GetMountedVehicle(Game.GetPlayer())
    if not car or not car:IsPlayerDriver() or car:IsAutoDriveModeEnabled() then return end
    local kind=car:GetVehicleType()
    if kind~=gamedataVehicleType.Car and kind~=gamedataVehicleType.Bike then return end
    serial=serial+1
    vehicle=car:GetEntityID().hash
    pending,started,lastAck=true,clock,seq
    tripEpoch,tripProfile=epoch,titles[style]
    handling='stock'
    token=table.concat({epoch,seq,tostring(vehicle),serial},'-')
    local maps=Game.GetMappinSystem()
    local pin=maps:GetMappin(maps:GetManuallyTrackedMappinID())
    local q=pin and pin:GetWorldPosition()
    original,retained=q and {x=q.x,y=q.y,z=q.z} or nil,false
    local speed=modes[style]
    passingSurvey=speed>22 and car:GetVehicleType()==gamedataVehicleType.Car
    mountedSurvey=passingSurvey and speed==37
    local slide=prefs.slide and 1 or 0
    -- A matching mass alone cannot identify the calibrated vehicle.
    if passingSurvey and prefs.slide and prefs.cinematic and q then
        local ok,hoon=pcall(function()
            return car:GetRecordID()==TweakDBID.new('Vehicle.v_sport2_quadra_type66_nomad_tribute')
        end)
        if ok and hoon then slide='hoon' end
    end
    write('request',table.concat({token,epoch,seq,tostring(vehicle),speed,
        car:GetVehicleType()==gamedataVehicleType.Bike and 1 or 0,
        slide,prefs.cinematic and 1 or 0,
        q and q.x or 0,q and q.y or 0,q and q.z or 0,token},' '))
    notify('Autopilot  |  Checking route')
end
local function requestDrive()
    local ok,err=pcall(toggle)
    if not ok then
        cancel('fail')
        pcall(write,'tap.err',tostring(err))
    end
end
local function rideKey()
    if not pending and not active and valid then
        local car=GetMountedVehicle(Game.GetPlayer())
        if car then
            local v=car:GetLinearVelocity()
            if v.x*v.x+v.y*v.y>.20*.20 then
                notify('Autopilot  |  Stop completely and release the controls before starting.')
                return
            end
        end
    end
    requestDrive()
end
local function styleKey()
    style=style%3+1
    write('style',tostring(style))
    notify(titles[style]..'  |  Next trip')
end
registerHotkey('SilverhandAutopilotRide','Autopilot | Start / Stop',rideKey)
registerHotkey('SilverhandAutopilotStyle','Autopilot | Precision / Johnny / Full Send',styleKey)
registerHotkey('SilverhandAutopilotCorners','Autopilot | Cornering for next trip',function()
    prefs.slide=not prefs.slide
    write('corners',prefs.slide and '1' or '0')
    notify('Autopilot  |  Loose corners '..(prefs.slide and 'on' or 'off')..' for next trip')
end)
listen('onInit',function()
    write('request','OFF')
    local saved=io.open('style','r')
    if saved then
        local n=tonumber(saved:read('*l'))
        if n and modes[n] then style=n end
        saved:close()
    end
    saved=io.open('corners','r')
    if saved then prefs.slide=saved:read('*l')=='1';saved:close() end
end)
local threat,queue,clearSince,previousEvent,slopeNotice
local function trafficCue(event)
    if event=='block' then
        clearSince=nil
        if not queue then queue=true;emit('blocked') end
    elseif event=='drive' or event=='pass' then
        clearSince=clearSince or clock
        if queue and clock-clearSince>=3 then queue=false;emit('clear') end
    else
        clearSince=nil
    end
    if (event=='pass' or event=='recovery') and previousEvent~=event then emit(event) end
    if event=='slope' and slopeNotice~=token then
        slopeNotice=token
        notify('Autopilot  |  Braking on slope. Hold Space to take over now.')
    end
    previousEvent=event
end
local function feedback()
    if not token then return end
    if not valid or epoch~=tripEpoch or observedCar~=tostring(vehicle) then
        cancel('hand')
        return
    end
    if active and impactAt==seq then emit('collision') end
    local file=io.open('response','r')
    if file then
        local line=file:read(240)
        file:close()
        if line then
            local key,n,event,ending=line:match('^(%S+) (%d+) (%a+) (%S+)%s*$')
            if key==token and ending==token and tonumber(n)>=lastAck and tonumber(n)<=seq then
                lastAck=tonumber(n)
                if event=='hand' or event=='fail' or event=='arrived' or event=='offroad' or event=='disconnected' then
                    finish(event)
                    return
                end
                if not active then
                    active,pending=true,false
                    threat,queue,clearSince,previousEvent=false,false,nil,nil
                    handling=handlingProfile(tostring(vehicle))
                    emit('start')
                    notify(tripProfile..'  |  Autopilot engaged. Space takes over.')
                end
                trafficCue(event)
            end
        end
    end
    if (pending and clock-started>6) or (active and seq-lastAck>22) then
        cancel('fail')
        return
    end
    if active then
        local hot=danger(Game.GetPlayer())
        if hot~=threat then
            threat=hot
            emit(hot and 'combat' or 'escape')
        end
    end
end
listen('onUpdate',function()
    local ok,err=pcall(feedback)
    if not ok then
        cancel('fail')
        pcall(write,'feedback.err',tostring(err))
    end
end)
listen('onOverlayOpen',function() finish('hand') end)
listen('onShutdown',function() finish('hand') end)
return api
