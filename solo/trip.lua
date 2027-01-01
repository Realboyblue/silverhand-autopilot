-- Only a matching host acknowledgement changes the public driving state.
local vehicle,active,tripProfile,tripEpoch,waitingStreet
local prefs={slide=true,cinematic=true}
local api={inputContract='street-xinput-1'}
function api.isDriving(id)
    return not waitingStreet and active==true and id==tostring(vehicle)
end
local pending,token,started,lastAck,style,serial=false,nil,0,0,2,0
local original,retained=nil,false
-- Bind the tap and every later observer sample to the same measured force lease.
-- A missing optional module leaves stock alone. Losing a detected module revokes.
local plant,seenDynamics,tripStreet,tripLoss=nil,false,false,nil
local function tracePlant(id,s,why)
    if not timing or not token then return end
    local f=io.open('authority.csv','a')
    if not f then return end
    local row={seq,epoch,id,token,active and 'driver' or 'pending',why,nativeDrive or '-',clock}
    if s then
        for _,k in ipairs({'implementation','profile','tick','losses','drive','mask',
          'turn','gas','brake','hand','rack','throttle','service','torque','rpm','slip',
          'u','v','yaw','health','fx','fy','rx','ry'}) do
            row[#row+1]=s[k] or '-'
        end
    end
    f:write(table.concat(row,','),'\n')
    f:close()
end
-- Game dt and the CET publisher's monotonic sample clock can disagree.
-- Only a current publisher sample may retain a navigation request. The pad
-- independently neutralizes at 85 ms, fences queued commands and requires
-- two new decisions. Preserve the *actual* long dt in the wire frame.
local streetFault
local function brokenLease(prior,s,dt,now)
    if not (type(dt)=='number' and dt>0 and dt<.15) then return 'frame' end
    if not s then return 'missing' end
    if s.losses~=tripLoss then return 'generation' end
    if not prior or type(prior.stamp)~='number' or type(s.stamp)~='number' or
       not (s.stamp>prior.stamp and s.stamp<prior.stamp+.15) then return 'continuity' end
    if not (now>=s.stamp and now<s.stamp+.15) then return 'age' end
end
local function traceLoss(fault)
    local f=io.open('street-loss.csv','a')
    if not f then return end
    f:write(table.concat(fault,','),'\n')
    f:close()
end
local function sameJourney(id,dt,q,prior)
    return active and not pending and epoch==tripEpoch and id==tostring(vehicle)
        and nativeDrive==0 and not token:find('-practice-',1,true)
        and original and q and not retained and (q.x~=0 or q.y~=0 or q.z~=0)
        and q.x==original.x and q.y==original.y and q.z==original.z
        and dt>=.15 and dt<.35 and prior and prior.vehicle==id
end
-- The publisher can have completed one more frame after the last read.
-- This link authenticates chronology only. It never supplies motion data.
local function resetAnchor(proof,prior)
    if proof.tick==prior.tick then return proof.stamp==prior.stamp end
    return proof.tick==prior.tick+1 and proof.previousStamp==prior.stamp and
           proof.stamp>prior.stamp and proof.stamp-prior.stamp<.085 and proof.stamp<proof.at
end
local function navigationGap(id,dt,q,prior,s,now)
    return sameJourney(id,dt,q,prior) and s
        and s.losses==tripLoss and type(tripLoss)=='number'
        and s.tick==prior.tick+1 and s.drive>prior.drive and s.mask>prior.mask
        and s.stamp>prior.stamp and s.stamp<prior.stamp+.35
        and now>=s.stamp and now<s.stamp+.085
end
readPlant=function(id,dt,q)
    local module=GetMod and GetMod('SilverhandDynamics')
    if not module and not seenDynamics then
        tracePlant(id,nil,'native')
        return true
    end
    seenDynamics=true
    local prior=plant
    plant=nil
    if not module or module.streetContract~=api.inputContract or GetMod('SilverhandHandling') or
        GetMod('RoadPilot') or GetMod('Corsapunk') or GetMod('CityAxlesPOC') then
        tracePlant(id,nil,'conflict')
        return false
    end
    local s=module.getStreetFrame(id)
    if token and tripStreet then
        local now=os.clock()
        -- On an observer-first hitch Street can have already aged out its
        -- previous snapshot. Never refresh the frame file from that snapshot.
        local waiting=waitingStreet
        waitingStreet=nil
        local why=brokenLease(prior,s,dt,now)
        if waiting then
            prior=waiting.prior
            why='resume-context'
            if seq==waiting.seq+1 and token==waiting.token and dt>0 and dt<.085
                and now>=waiting.at and now<prior.stamp+.50
                and sameJourney(id,waiting.dt,q,prior) then
                local proof=module.getStreetReset and module.getStreetReset(id)
                why=not proof and 'resume-no-proof' or not resetAnchor(proof,prior)
                    and 'resume-anchor' or 'resume-proof'
                if not waiting.visible and not waiting.reset and now<prior.stamp+.35
                    and navigationGap(id,waiting.dt,q,prior,s,now) then
                    why=nil
                elseif not waiting.cadence and proof and proof.id==id and resetAnchor(proof,prior) and proof.dt==waiting.dt and
                        (not waiting.visible or (proof.stamp==waiting.visible and proof.tick==prior.tick+1)) and
                        proof.generation==tripLoss+1 and proof.at>=prior.stamp and
                        proof.at<=now and proof.at<prior.stamp+.35 and
                        (not waiting.reset or proof.at==waiting.reset) then
                    why=s and 'resume-freshness' or 'resume-unavailable'
                    if not s and seq-waiting.first<5 then
                        waiting.reset,waiting.seq,waitingStreet=proof.at,seq,waiting
                        tracePlant(id,nil,'suspended')
                        return 'suspended'
                    end
                    -- The bridge requires both native counters to advance
                    -- after setup. Counters can restart at the new generation.
                    if s and s.losses==proof.generation and s.tick==proof.tick+1
                        and s.stamp>proof.at and now>=s.stamp and now<s.stamp+.085 then
                        why=nil
                    end
                end
            end
        elseif why=='continuity' and prior and s.stamp>=prior.stamp+.15
                and navigationGap(id,math.max(.15,s.stamp-prior.stamp),q,prior,s,now)
                and s.vehicle==id and s.leased==true and s.profile=='street'
                and s.implementation=='jolt-hybrid' then
            -- Publisher cadence and game dt need not cross the threshold on
            -- the same callback. Quarantine this sample. Only the next fresh
            -- observation in the same generation can restore motion.
            waitingStreet={prior=s,first=seq,seq=seq,at=now,dt=math.max(.15,s.stamp-prior.stamp),
                           token=token,cadence=true}
            tracePlant(id,nil,'suspended')
            return 'suspended'
        elseif why=='frame' and s and dt>.15 and sameJourney(id,dt,q,prior)
                and now>=prior.stamp+.15 and now<prior.stamp+.35
                and s.vehicle==id and s.leased==true and s.profile=='street'
                and s.implementation=='jolt-hybrid' and s.losses==tripLoss
                and s.tick==prior.tick+1 and s.drive>prior.drive and s.mask>prior.mask
                and s.stamp>prior.stamp and s.stamp<prior.stamp+.085
                and now>=s.stamp+.085 and now<s.stamp+.15 then
            -- Observer ran just before Street reset. The visible sample is
            -- too old to drive. Retain only its stamp for the reset proof.
            waitingStreet={prior=prior,first=seq,seq=seq,at=now,dt=dt,token=token,visible=s.stamp}
            tracePlant(id,nil,'suspended')
            return 'suspended'
        elseif why=='frame' and not s and sameJourney(id,dt,q,prior)
                and now>=prior.stamp+.15 and now<prior.stamp+.35 then
            waitingStreet={prior=prior,first=seq,seq=seq,at=now,dt=dt,token=token}
            tracePlant(id,nil,'suspended')
            return 'suspended'
        end
        if why=='frame' and navigationGap(id,dt,q,prior,s,now) then
            -- Same trip only. Full Street identity checks still apply below.
            why=nil
        end
        if why then
            -- Keep this failure distinct from a deliberate handover. Diagnostics
            -- are optional and only flushed after request OFF.
            streetFault={token,seq,why,dt or '-',prior and prior.stamp or '-',
                         s and s.stamp or '-',now,tripLoss or '-',s and s.losses or '-'}
            tracePlant(id,s,'lost')
            return false
        end
    end
    if not s or s.vehicle~=id or s.leased~=true or s.implementation~='jolt-hybrid' or
        s.profile~='street' or not (s.drive>0 and s.mask>0) or
        (prior and prior.vehicle==id and s.tick<=prior.tick) or
        (token and not tripStreet) then
        tracePlant(id,s,'lost')
        return false
    end
    if token and tripStreet and tripLoss~=s.losses then
        tripLoss=s.losses
        -- Authority rows stay one per observer update. The new publisher
        -- generation is visible on the first verified Street row.
    end
    plant=s
    tracePlant(id,s,'street')
    return true
end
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
    local n,goal,hint,echo=line:match('^(%d+) (.-) (%w+) (%d+)%s*$')
    if not n or n~=echo or goal~=tag or seq<tonumber(n) or seq-tonumber(n)>30 then return end
    local notices={
        above='Pin above nearby street. Zoom in and mark the road centre.',
        below='Pin below nearby street. Zoom in and mark the road centre.',
        offset='Pin beyond the lane. I may have to stop short. Mark the street centre.',
        detour='Tight turns block the short route. Expect a long drive to this pin.',
        outbound='Only exits at this pin. Mark the approach road before the junction.',
        away='No street at pin level. Zoom in and mark the road centre.'}
    local bearing,distance=hint:match('^near([NSEW]+)(%d+)$')
    if bearing and #bearing<=2 and tonumber(distance)<=60 then
        notices[hint]='No direct stop. Try the street '..distance..' m '..bearing..' of the pin.'
    end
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
    if plant and plant.vehicle==id then return 'street' end
    local ok,r=pcall(function()
        return GetMod('SilverhandHandling').getResponse(id)
    end)
    if ok and type(r)=='table' and r.version==1 and r.vehicleId==id and
        (r.profile=='grip' or r.profile=='arcade' or r.profile=='drift' or r.profile=='rush' or r.profile=='send') then
        return r.profile
    end
    return 'stock'
end
local handling='stock'
local assistCode={grip=1,arcade=2,drift=3,rush=4,send=5}
activeAssist=function(id)
    if plant and plant.vehicle==id then return 6 end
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
    if timing and streetFault then pcall(traceLoss,streetFault) end
    streetFault=nil
    if token then emit(was and event=='arrived' and 'arrival' or 'stop') end
    if token then pcall(tracePlant,tostring(vehicle),nil,event) end
    waitingStreet=nil
    tripStreet,tripLoss=false,nil
    local goal=original
    token,vehicle,original,retained=nil,nil,nil,false
    if event=='streetloss' then notify('Autopilot  |  Street signal lost. Take control. Restart when safe.')
    elseif event=='disconnected' then notify('Autopilot  |  No connected route. Face down the lane and mark the street centre.')
    elseif event=='offroad' then notify('Autopilot  |  No street at that pin. Mark a road near the entrance.')
    elseif event=='arrived' and was then
        local message='Arrived. Controls released.'
        if goal then
            pcall(function()
                local q=GetMountedVehicle(Game.GetPlayer()):GetWorldPosition()
                local miss=math.sqrt((goal.x-q.x)^2+(goal.y-q.y)^2)
                if miss>=.5 then
                    message=string.format('Stopped %.1f m from your pin. Controls released.',miss)
                end
            end)
        end
        notify('Autopilot  |  '..message)
    elseif event=='offline' and not was then notify('Autopilot  |  No driver response. Restart the Silverhand launcher.')
    elseif event=='align' and not was then notify('Autopilot  |  Coast forward in a lane and tap again. Stop only for a turnaround.')
    elseif event=='hand' and not was then notify('Autopilot  |  Cancelled. Controls are yours.')
    elseif event=='fail' and not was then notify('Autopilot  |  Could not start. Check the marked street and release controls.')
    elseif was then notify('Autopilot  |  Disconnected. Take control.') end
end
local function cancel(reason)
    revoke()
    finish(reason)
end
local function toggle(rolling,exercise)
    if pending or active then
        cancel('hand')
        return
    end
    if not valid then notify('Autopilot  |  Take the driver seat and close menus');return end
    local car=GetMountedVehicle(Game.GetPlayer())
    if not car or not car:IsPlayerDriver() or car:IsAutoDriveModeEnabled() then return end
    local kind=car:GetVehicleType()
    if kind~=gamedataVehicleType.Car and kind~=gamedataVehicleType.Bike then return end
    if exercise then
        local v=car:GetLinearVelocity()
        if rolling or not exercise:match('^[a-z0-9_]+$') or #exercise>16 or
            v.x*v.x+v.y*v.y>.0225 or
            car:GetRecordID()~=TweakDBID.new('Vehicle.v_sport2_quadra_type66_nomad_tribute') then return end
    end
    if seenDynamics and (not plant or plant.vehicle~=tostring(car:GetEntityID().hash)) then return end
    tripStreet,tripLoss=plant~=nil,plant and plant.losses
    serial=serial+1
    vehicle=car:GetEntityID().hash
    pending,started,lastAck=true,clock,seq
    tripEpoch,tripProfile=epoch,titles[style]
    handling='stock'
    token=table.concat({epoch,seq,tostring(vehicle),serial},'-')
    if exercise then token=token..'-practice-'..exercise end
    if tripStreet then token=token..'-street' end
    if rolling then token=token..'-roll' end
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
    notify(rolling and 'Autopilot  |  Release controls. Checking the lane ahead.'
        or 'Autopilot  |  Checking route')
end
local function requestDrive(rolling,exercise)
    local ok,err=pcall(toggle,rolling,exercise)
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
                requestDrive(true)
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
-- Separate binding, deliberately excluded from rideKey and ordinary navigation.
registerHotkey('SilverhandAutopilotPractice','Autopilot | Private closed course',function()
    if token then cancel('hand');return end
    local file=io.open('exercise','r')
    if not file then return end
    local kind=file:read('*l')
    file:close()
    if kind then requestDrive(false,kind) end
end)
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
local pullSeq,pullToken,pullTime
-- Advisory only. A repeated response cannot renew this sample. A query
-- from a later game update, even before our callback, must expire promptly.
function api.powerRoom(id)
    return api.isDriving(id) and valid==true and epoch==tripEpoch and
        tripProfile=='Full Send' and (handling=='rush' or handling=='send') and token~=nil and
        pullToken==token and pullSeq==seq and type(pullTime)=='number' and
        os.clock()>=pullTime and os.clock()-pullTime<.018
end
local function feedback()
    if not token then return end
    if not valid or epoch~=tripEpoch or observedCar~=tostring(vehicle) then
        cancel(streetFault and streetFault[1]==token and 'streetloss' or 'hand')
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
                if event=='hand' or event=='fail' or event=='arrived' or event=='offroad' or event=='disconnected' or event=='align' then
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
                if event=='power' then
                    if tonumber(n)==seq-1 and lastMotion and lastMotion.epoch==epoch
                        and lastMotion.dt<=.055 and lastMotion.sampled then
                        pullSeq,pullToken,pullTime=seq,token,lastMotion.sampled
                    end
                    event='drive'
                end
                trafficCue(event)
            end
        end
    end
    if (pending and clock-started>6) or (active and seq-lastAck>22) then
        cancel(pending and 'offline' or 'fail')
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
