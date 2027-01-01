-- SilverhandAutopilot read-only game observer. No vehicle, input, time, AI or transform writes.
local paths,epoch,seq,clock,blocked=nil,0,0,0,false
local function write(name,data)
    if name=='frame' and data:match('^%d') then
        -- Revoke creates the file. Publish one fixed-width line without
        -- truncating the live snapshot. The host still verifies both
        -- sequence numbers and measures age from the write itself.
        assert(#data<=766)
        local payload=data..string.rep(' ',766-#data)..'\n'
        local f=assert(io.open(name,'r+'))
        assert(f:write(payload))
        assert(f:close())
        return
    end
    local f=assert(io.open(name,'w'))
    f:write(data,'\n')
    f:close()
end
-- Opt in at launch. The game clock is a separate domain from the
-- host clock. Join on seq, never use these measurements as authority.
local timing,marks,buffer,roadRays=false,{},{},0
local function mark()
    if timing then marks[#marks+1]=os.clock() end
end
local function flushTimes()
    if #buffer>0 then
        local f=assert(io.open('timing.log','a'))
        f:write(table.concat(buffer,'\n'),'\n')
        f:close()
        buffer={}
    end
end
local function timed(dt)
    if timing then mark() end
    buffer[#buffer+1]=table.concat({seq,dt,table.concat(marks,' '),roadRays},' ')
    if #buffer>=32 then flushTimes() end
end
local survey,lastRequest
local function revoke()
    survey=nil
    epoch=epoch+1
    pcall(write,'frame','OFF '..epoch)
end

-- Some flat triangle pairs return opposite normals at identical heights.
-- Require a second short ray on the expected deck, at the same XY. The
-- pitch, height and bumper checks on the ordinary sample still apply.
local function deckFace(sq,group,x,y,hit,expected)
    local z=hit.position.z
    if hit.normal.z>-.995 or math.abs(z-expected)>.17 then return hit end
    local a=Vector4.new(x,y,expected+.19,1)
    local b=Vector4.new(x,y,expected-.19,1)
    local ok,r=sq:SyncRaycastByCollisionGroup(a,b,group,false,false)
    if ok and math.abs(r.normal.z)>=.995 and math.abs(z-r.position.z)<=.005 then
        local n=hit.normal
        return {position=hit.position,normal={x=-n.x,y=-n.y,z=-n.z}}
    end
    return hit
end

-- Sample a bounded patch around a stopped car before a tight manoeuvre.
-- Ground normals distinguish a continuous grade from a kerb. Also test
-- bumper height horizontally because a down ray can miss a narrow post.
local function surface(p,v)
    if v.x*v.x+v.y*v.y>.04 then survey=nil;return end
    if not survey and seq%10==3 then
        local file=io.open('survey','r')
        if not file then return end
        local line=file:read('*l')
        file:close()
        if not line or line==lastRequest then return end
        local values={}
        for n in line:gmatch('%S+') do values[#values+1]=tonumber(n) end
        if #values~=8 then return end
        local id,e,x,y,z,n,m,h=(table.unpack or unpack)(values)
        if e~=epoch or (x-p.x)^2+(y-p.y)^2>6400 or math.abs(z-p.z)>7 or
           h<.45 or h>1.5 or n<1 or m<1 or n*m>10000 or n%1~=0 or m%1~=0 then return end
        lastRequest=line
        survey={x=x,y=y,z=z,n=n,m=m,h=h,i=0,out={line}}
    end
    local a=survey
    if not a then return end
    local sq=Game.GetSpatialQueriesSystem()
    local static=CName.new('Static')
    for _=1,96 do
        local x=a.x+(a.i%a.n)*a.h
        local y=a.y+math.floor(a.i/a.n)*a.h
        local top,base=Vector4.new(x,y,a.z+6,1),Vector4.new(x,y,a.z-7,1)
        local ok,r=sq:SyncRaycastByCollisionGroup(top,base,static,false,false)
        if not ok then ok,r=sq:SyncRaycastByCollisionGroup(top,base,CName.new('Terrain'),false,false)
        elseif r.normal.z<=.88 then r=deckFace(sq,static,x,y,r,a.z-.42) end
        local row='-999'
        if ok and r.normal.z>.88 then
            local z=r.position.z
            row=table.concat({z,r.normal.x,r.normal.y},' ')
            local d=a.h*.92
            for k=0,1 do
                local dx,dy=k*d,(1-k)*d
                local hit,b=sq:SyncRaycastByCollisionGroup(Vector4.new(x-dx,y-dy,z+.65,1),
                    Vector4.new(x+dx,y+dy,z+.65,1),static,false,false)
                if hit and math.abs(b.normal.z)<.65 then
                    row=row..' '..b.position.x..' '..b.position.y
                    break
                end
            end
        end
        a.out[#a.out+1]=row
        a.i=a.i+1
        if a.i>=a.n*a.m then
            write('surface',table.concat(a.out,'\n')..'\n'..a.out[1])
            survey=nil
            return
        end
    end
end
listen('onInit',function()
    -- A CET reload may leave a host process running. Advance the epoch
    -- beyond the last persisted observation before accepting any tap.
    local flag=io.open('measure','r')
    if flag then
        timing=os and type(os.clock)=='function'
        flag:close()
    end
    local previousFrame=io.open('frame','r')
    if previousFrame then
        local line=previousFrame:read(200) or ''
        previousFrame:close()
        epoch=tonumber(line:match('^%S+ (%d+)')) or epoch
    end
    revoke()
    local function attach(c)
        paths={inkWidgetRef.Get(c.gpsPlayerTrackedPathWidget),inkWidgetRef.Get(c.gpsQuestPathWidget)}
    end
    Observe('gameuiMinimapContainerController','OnInitialize',attach)
    Observe('gameuiMinimapContainerController','OnPlayerAttach',attach)
    Observe('gameuiMinimapContainerController','OnPlayerDetach',function() paths=nil; revoke() end)
end)
listen('onOverlayOpen',function() blocked=true; revoke() end)
listen('onOverlayClose',function() blocked=false end)
listen('onShutdown',function() revoke();pcall(flushTimes) end)

-- Read-only, bounded, staggered road cross sections. A request expires
-- even if the client dies without clearing it. Never mix observer epochs.
local batch,previous,centreline
local sprint
local passingSurvey=false
local mountedSurvey=false
-- A thin post between the 1.6 m longitudinal strips can intersect
-- the outside front corner. Cut both bounding cells of a transverse
-- hit using the same unsupported sentinel as the bumper test.
local function crossCheck(sq,static,row,x,y,fx,fy)
    local z=row[11]
    if z < -990 then return end
    for _,height in ipairs({.64,1.16}) do
        local hit,r=sq:SyncRaycastByCollisionGroup(
            Vector4.new(x+4.8*fy,y-4.8*fx,z+height,1),
            Vector4.new(x-4.8*fy,y+4.8*fx,z+height,1),static,false,false)
        if hit then
            local q=r.position
            local k=math.max(-3,math.min(2,math.floor(((q.y-y)*fx-(q.x-x)*fy)/1.6)))
            row[11+2*k],row[13+2*k]=-997,-997
        end
    end
end

local function sections(p,car,trafficTick)
    if batch and (batch.epoch~=epoch or seq-batch.seq>12) then batch=nil end
    -- A reset must not sit behind the rest of an invalidated
    -- batch. Only inspect for a new urgent request during a survey.
    local urgent
    if batch and passingSurvey then
        local f=io.open('look','r')
        if f then
            local raw=f:read(4096)
            f:close()
            if raw and raw~=previous and raw:match('^%d+%s+%d+%s+%-%d+') then
                urgent=raw
            end
        end
    end
    if urgent or not batch then
        local file=not urgent and io.open('look','r')
        if not urgent and not file then return end
        local raw=urgent or file:read(4096)
        if file then file:close() end
        if not raw or raw==previous then return end
        local a={}
        for v in raw:gmatch('%S+') do a[#a+1]=tonumber(v) end
        if #a<9 or #a>149 or #a%5~=4 or a[1]~=epoch or a[2]>seq or seq-a[2]>6 or
           a[3]~=a[#a] then return end
        local fast=a[3]<0
        if fast then
            if not passingSurvey or (#a~=79 and not (mountedSurvey and #a==109)) then return end
            a[3]=-a[3]
        end
        previous=raw
        sprint=#a>84 and {epoch=epoch,stamp=seq,token=a[3],long=#a>104} or nil
        if centreline and centreline.token~=a[3] then centreline=nil end
        batch={epoch=epoch,seq=a[2],a=a,fast=fast,j=4,out={epoch,a[2],a[3]},z=p.z-.42,last=0,
               line={epoch=epoch,token=a[3],stamp=clock}}
    end
    local b=batch
    local sq=Game.GetSpatialQueriesSystem()
    local static,terrain=CName.new('Static'),CName.new('Terrain')
    local extended=#b.a>84
    -- Move deck work off the dense traffic scan. At most two
    -- scan frames per five ticks, so 29 rows still finish in five.
    for _=1,(b.fast and (#b.a==109 and 7 or 5) or #b.a>104 and (trafficTick and 3 or 8) or extended and 4 or mountedSurvey and #b.a==79 and (trafficTick and 2 or 4) or 3) do
        local a,j=b.a,b.j
        local st,x,y,fx,fy=a[j],a[j+1],a[j+2],a[j+3],a[j+4]
        local dist=math.sqrt((x-p.x)^2+(y-p.y)^2)
        if not (dist<(#a>104 and 280 or extended and 160 or 100) and math.abs(fx*fx+fy*fy-1)<.01) then batch=nil;return end
        local step=math.min(14,math.max(2,dist-b.last))
        local h=b.z
        local row={st,clock}
        for k=-4,4 do
            local px,py=x-1.6*k*fy,y+1.6*k*fx
            local top=Vector4.new(px,py,h+1.4+.26*step,1)
            local bottom=Vector4.new(px,py,h-1.4-.26*step,1)
            local ok,r=sq:SyncRaycastByCollisionGroup(top,bottom,static,false,false)
            local normal
            if ok then
                normal=r.normal
                if normal.z<=.89 then
                    r=deckFace(sq,static,px,py,r,h)
                    normal=r.normal
                end
            else
                ok,r=sq:SyncRaycastByCollisionGroup(top,bottom,terrain,false,false)
                if ok then normal=r.normal end
            end
            -- Distinguish no ground, a steep face, and a bumper-height
            -- obstruction. All remain unsupported in the existing reader.
            local z,slope=ok and -998 or -999,0
            if ok and normal.z>.89 then
                z=r.position.z
                local nx,ny,nz=normal.x,normal.y,normal.z
                slope=(nx*fy-ny*fx)/nz
                if k==0 then b.z=z end
                local grade=-(nx*fx+ny*fy)/nz
                local dx,dy=fx*step,fy*step
                local hit,wall=sq:SyncRaycastByCollisionGroup(
                    Vector4.new(px-dx,py-dy,z+.67-grade*step,1),
                    Vector4.new(px+fx,py+fy,z+.67+grade,1),static,false,false)
                if hit and math.abs(wall.normal.z)<.6 then z=-997 end
            end
            row[#row+1]=z
            row[#row+1]=slope
        end
        local last=b.line[#b.line]
        if passingSurvey and last and st>=0 and st<22000 and dist<=40
            and math.abs(last.fx*fy-last.fy*fx)>.04 then
            crossCheck(sq,static,row,x,y,fx,fy)
        end
        -- Keep ordinary centre samples only. A missing deck breaks the
        -- chain. Interleaved, rear and destination surveys are unrelated.
        if st>=0 and st<22000 then
            b.line[#b.line+1]={x=x,y=y,z=row[11],station=st,fx=fx,fy=fy,left=row[15],outer=row[17]}
        end
        b.last=dist
        b.out[#b.out+1]=table.concat(row,' ')
        b.j=j+5
        if b.j>=#a then
            write('road',table.concat(b.out,' ')..' '..seq..' '..a[3])
            centreline=b.line
            batch=nil
            -- The first long recovery batch needs a matching traffic
            -- curtain even when it falls between regular scan ticks.
            return b.fast and #a==109
        end
    end
end

-- Extra curtain aiming only. Never use a body pitch correction as road
-- evidence. Keep this in sync with corridor.curtain_grade (rows start
-- with eight pose fields, followed by three five-wide strips).
local function curtainGrade(rows,altitude,pitch)
    local x,y,z=rows[11],rows[16],rows[21]
    for k=11,21,5 do
        for j=k-1,k+1 do
            if rows[j]<-900 or math.abs(rows[j]-rows[k])>.16 then return end
        end
    end
    local grade=(z-x)/29
    if math.max(math.abs(z-x),math.abs(y-x))<=.09 then grade=0 end
    if math.abs(grade)<=.06 and math.abs(pitch-grade)>.002 and
        math.abs(x+.42-altitude-9*grade)<=.15 and math.abs(y-x-14*grade)<=.08 then
        return grade
    end
end

local function scan(car,p,f)
    local sq=Game.GetSpatialQueriesSystem()
    -- Only share immutable group names and identical ray endpoints
    -- within this scan. Every query and actor sample remains live.
    local layers={Vehicle=CName.new('Vehicle'),Character=CName.new('Character'),
                  Static=CName.new('Static'),Terrain=CName.new('Terrain')}
    -- CET vectors cross the scripting boundary on field access. Copy
    -- once per scan, without caching any physics hit across frames.
    local px,py,pz,fx,fy,fz=p.x,p.y,p.z,f.x,f.y,f.z
    local function at(x,y,h)
        return Vector4.new(px+x*fx-y*fy,py+x*fy+y*fx,pz+h+x*fz,1)
    end
    local rows={seq,clock,px,py,pz,fx,fy,fz}
    local seen={}
    local okChase,hot=pcall(function()
        return Game.GetScriptableSystemsContainer():Get('PreventionSystem'):IsChasingPlayer()
    end)
    local id=car:GetEntityID().hash
    local function add(o,vehicleOnly)
        if not o or not o.IsVehicle then return end
        local pedestrian=not o:IsVehicle()
        if pedestrian and (vehicleOnly or not o.IsNPC or not o:IsNPC()) then return end
        local entity=o:GetEntityID()
        local key=tostring(entity.hash)
        if key==tostring(id) then return end
        if seen[key] then return seen[key] end
        if pedestrian then
            local ok,tagged=pcall(function()
                return Game.GetDynamicEntitySystem():IsTagged(entity,'SilverhandDriverModelsStandIn')
            end)
            if ok and tagged then return end
        end
        local q,b=o:GetWorldPosition(),o:GetWorldForward()
        local vel,v=pcall(function()
            if pedestrian then return o:GetVelocity() end
            return o:GetLinearVelocity()
        end)
        local measured=vel and v~=nil
        if not measured then v=Vector4.new(0,0,0,0) end
        local ok,police=pcall(function() return o:IsPrevention() end)
        local kind=pedestrian and 2 or (ok and police and (okChase and hot and 3 or 1) or 0)
        if passingSurvey and kind==0 and ok and police==false and measured then
            local known,ordinary=pcall(function()
                if o:GetVehicleType()~=gamedataVehicleType.Car then return false end
                local mass=o:GetTotalMass()
                return mass<2600 and mass>500
            end)
            if known and ordinary then kind=4 end
        end
        if mountedSurvey and passingSurvey and pedestrian and ok and police==false and measured then
            -- Only the engine can establish a mount. A matching pose is
            -- a veto check on that exact parent, never a substitute.
            local valid,seated=pcall(function()
                local parent=GetMountedVehicle(o)
                if not parent or not parent:IsVehicle() then return false end
                local hash=parent:GetEntityID().hash
                if not hash or hash==0 or tostring(hash)==key or hash==id then return false end
                local row=add(parent,true)
                if not row or row[1]~=tostring(hash) then return false end
                -- The small-car contact class is deliberately narrower
                -- than the set of cars with occupied seats. The larger
                -- parent must still be observed and never becomes kind 4.
                if row[10]~=4 then
                    if row[10]~=0 or parent:IsPrevention()~=false
                       or parent:GetVehicleType()~=gamedataVehicleType.Car
                       or not (parent:GetTotalMass()>=2600) then return false end
                    local u=parent:GetLinearVelocity()
                    if not u or not ((v.x-u.x)^2+(v.y-u.y)^2<1) then return false end
                end
                local dx,dy=q.x-row[2],q.y-row[3]
                local fx,fy=row[8],row[9]
                return fx*fx+fy*fy>.9 and fx*fx+fy*fy<1.1 and math.abs(q.z-row[4])<=1.8
                    and math.abs(dx*fx+dy*fy)<=2.35 and math.abs(dy*fx-dx*fy)<=1.16
            end)
            if valid and seated then kind=5 end
        end
        seen[key]={key,q.x,q.y,q.z,v.x,v.y,v.z,b.x,b.y,kind}
        return seen[key]
    end
    local query=Game['TSQ_ALL;']()
    local far=sprint and sprint.epoch==epoch and seq-sprint.stamp<=5
    query.maxDistance=far and (sprint.long and 285 or 170) or 90
    query.includeSecondaryTargets=true
    query.ignoreInstigator=true
    local found,parts=Game.GetTargetingSystem():GetTargetParts(Game.GetPlayer(),query)
    if found then
        for _,part in ipairs(parts) do
            local c=part:GetComponent(part)
            if c then add(c:GetEntity()) end
        end
    end
    for _,side in ipairs({-3.5,3.5}) do
        for _,d in ipairs({-35,65}) do
            local hit,h=sq:SyncRaycastByCollisionGroup(at(0,side,.6),at(d,side,.6),layers.Vehicle,false,false)
            if hit then add(h:GetHitEntity(h)) end
        end
    end
    -- At the third car on line1 the lane had diverged by 2 m. The
    -- camera lost the car at +4.96 m and the +3.5 m ray missed its side.
    -- Look back from the flanks, keeping the near corners in view.
    for _,sign in ipairs({-1,1}) do
        -- At a junction a vehicle can turn back across us while outside
        -- both the camera and the 6.55 m flank sweep. Acquire its actual
        -- pose and velocity. A miss grants no clearance or gap evidence.
        local cross=layers.Vehicle
        for _,d in ipairs({2,4,6,8,10,12,15,18,21,24,27,30}) do
            local hit,h=sq:SyncRaycastByCollisionGroup(at(d,1.55*sign,.62),
                at(d,20*sign,.62),cross,false,false)
            if hit then add(h:GetHitEntity(h)) end
        end
        for _,offset in ipairs({2.4,4.85,6.25}) do
            local side=sign*offset
            local a,b=at(-2,side,.62),at(-24,side,.62)
            local hit,h=sq:SyncRaycastByCollisionGroup(a,b,layers.Vehicle,false,false)
            if hit then add(h:GetHitEntity(h)) end
        end
    end
    -- Tangent rays can pass above an oncoming car on a grade change.
    -- Re-query vehicles along the measured deck on this very scan.
    -- A miss never extends clearance or changes a stopping distance.
    local line=centreline
    if line and line.epoch==epoch and clock-line.stamp<=.30 then
        local group=layers.Vehicle
        for j=2,#line do
            local a,b=line[j-1],line[j]
            local dx,dy=b.x-p.x,b.y-p.y
            local d2=dx*dx+dy*dy
            local span=(a.x-b.x)^2+(a.y-b.y)^2
            if d2>=24^2 and d2<=90^2 and dx*f.x+dy*f.y>0 and
               a.z>-900 and b.z>-900 and b.station>a.station and b.station-a.station<=14 and
               span>=1 and span<=15^2 and (a.z-b.z)^2<=.26^2*span then
                local hit,h=sq:SyncRaycastByCollisionGroup(Vector4.new(a.x,a.y,a.z+.67,1),
                    Vector4.new(b.x,b.y,b.z+.67,1),group,false,false)
                if hit then add(h:GetHitEntity(h)) end
            end
        end
    end
    -- Transverse terrain strips. Preserve discontinuities and missing support.
    for _,d in ipairs({9,23,38}) do
        for _,side in ipairs({-5,-2.5,0,2.5,5}) do
            local z=-999
            -- At a crest also cover the current deck, without raising the top.
            local low=-4-math.max(0,d*f.z)
            local top,bottom=at(d,side,4),at(d,side,low)
            for _,group in ipairs({'Static','Terrain'}) do
                local ok,h=sq:SyncRaycastByCollisionGroup(top,bottom,layers[group],false,false)
                if ok then
                    if group=='Static' and h.normal.z<=-.995 then
                        local q=at(d,side,-.42)
                        h=deckFace(sq,layers[group],q.x,q.y,h,q.z)
                    end
                    if h.normal.z>.9 and h.position.z>=math.min(p.z,p.z+d*f.z)-4 then
                        z=h.position.z
                    end
                    break
                end
            end
            rows[#rows+1]=z
        end
    end
    local out={seq}
    for _,side in ipairs({-1,0,1, -3,3,-6,6}) do
        local sign=side<0 and -1 or 1
        local a,b=at(2.85,sign*math.min(math.abs(side),1),.68),at(58,side,.68)
        for _,group in ipairs({'Vehicle','Character','Static'}) do
            local hit,r=sq:SyncRaycastByCollisionGroup(a,b,layers[group],false,false)
            if hit and (group=='Vehicle' or group=='Character') then
                local o=r:GetHitEntity(r)
                if o and o:GetEntityID().hash==id then hit=false else add(o) end
            end
            local d=100
            if hit and (group~='Static' or math.abs(r.normal.z)<.45) then
                d=(r.position.x-p.x)*f.x+(r.position.y-p.y)*f.y
            end
            out[#out+1]=d
        end
    end
    -- Fill the gaps between the three axial beams. Narrow posts can
    -- disappear between them until too late to stop. Preserve each XY.
    for _,y in ipairs({-.8,-.6,-.4,-.2,.2,.4,.6,.8}) do
        local hit,r=sq:SyncRaycastByCollisionGroup(at(2.85,y,.68),at(58,y,.68),
            layers.Static,false,false)
        local d=100
        if hit and math.abs(r.normal.z)<.45 then
            d=(r.position.x-p.x)*f.x+(r.position.y-p.y)*f.y
        end
        out[#out+1]=d
    end
    if far then
        -- Keep every near beam. The extra curtain is a veto, never an
        -- actor or a ground sample. A hit anywhere shortens available range.
        local reach=sprint.long and 280 or 160
        local depth=sprint.long and 300 or 200
        -- Aim the far fan parallel to a recently sampled road tangent.
        -- Two degrees of yaw at 150 m can point beyond the next lane.
        -- The host must prove the swept path inside this exact fan.
        local aim=0
        if sprint.long and mountedSurvey and line and line.epoch==epoch and
           line.token==sprint.token and clock-line.stamp<=.40 then
            -- Use the chord between two measured rows on a sweeper.
            -- A tangent beyond the bend can miss the entire approach.
            -- Keep the origin on the car, including its lateral offset.
            local near
            for _,row in ipairs(line) do
                local along=(row.x-p.x)*f.x+(row.y-p.y)*f.y
                if along>=0 and along<=14 and row.z>-900 and not near then near=row end
                if along>=100 and along<=150 and row.z>-900 then
                    local dx,dy=row.fx,row.fy
                    if near then dx,dy=row.x-near.x,row.y-near.y end
                    local dot=dx*f.x+dy*f.y
                    local side=dy*f.x-dx*f.y
                    if dot>.98 and math.abs(side)<=.025*dot then aim=side/dot end
                    break
                end
            end
        end
        -- Body pitch can send the original long fan into the asphalt.
        -- Only classify a static hit as road when this very scan also
        -- measures the grade and will cast a complete second fan.
        local deck
        if sprint.long and passingSurvey then
            deck=curtainGrade(rows,p.z,f.z)
            for i=2,10 do if out[i]~=100 then deck=nil end end
            for i=23,30 do if out[i]~=100 then deck=nil end end
        end
        local function roadHit(hit,d,y)
            if not deck or d<62 or d>reach-6 or deck-f.z<.004 or
               not hit.normal or not (hit.normal.z>.99) then return false end
            local z=hit.position.z
            if not z or not (math.abs(z-(p.z-.42+d*deck))<.18) then return false end
            local function point(dx,h)
                return at(d+dx,y+(d+dx)*aim,z-p.z-d*f.z+dx*(deck-f.z)+h)
            end
            -- A flat roof, ledge or different level is not road. Match
            -- the same deck from above at the hit and on both sides.
            for _,dx in ipairs({-4,0,6}) do
                local ok,q=sq:SyncRaycastByCollisionGroup(point(dx,.40),point(dx,-.30),layers.Static,false,false)
                if not ok or not q.normal or not (q.normal.z>.99) or
                   not (math.abs(q.position.z-z-dx*deck)<.065) then return false end
            end
            for _,h in ipairs({.22,.65}) do
                if sq:SyncRaycastByCollisionGroup(point(-4,h),point(6,h),layers.Static,false,false) then
                    return false
                end
            end
            return true
        end
        local trace
        local function probe(y,group,grade,label)
            local start=grade and 2.85 or 58
            local diff=grade and grade-f.z or 0
            local a,b=at(start,y+start*aim,.68+start*diff),at(reach,y+reach*aim,.68+reach*diff)
            local hit,r=sq:SyncRaycastByCollisionGroup(a,b,group,false,false)
            if hit then
                local function distance(h)
                    return ((h.position.x-p.x)*f.x+(h.position.y-p.y)*f.y)/(f.x*f.x+f.y*f.y)
                end
                local d=distance(r)
                if not grade and label=='static' and roadHit(r,d,y) then
                    if timing then roadRays=roadRays+1 end
                    return
                end
                if grade and d<=58 then
                    local function own(h)
                        local ok,matched=pcall(function()
                            local o=h:GetHitEntity(h)
                            return o and o:GetEntityID().hash==id
                        end)
                        return ok and matched
                    end
                    -- A grille hit at the origin cannot clear a lane. Require
                    -- a second ray from beyond the entire segment, terminating
                    -- on this exact same vehicle. Any other answer still vetoes.
                    local selfHit=label=='vehicle' and d>=2 and d<=4 and own(r)
                    local both=false
                    if selfHit then
                        local rev,h=sq:SyncRaycastByCollisionGroup(b,a,group,false,false)
                        both=rev and own(h) and distance(h)>=d-.05 and distance(h)<=4
                    end
                    if trace==nil then trace=io.open('beamDebug','r+') or false end
                    if trace then
                        pcall(function()
                            if trace:seek('end')<1048576 then
                                trace:write(table.concat({epoch,seq,label,y,d,grade,r.normal and r.normal.z or -9,
                                    selfHit and 1 or 0,both and 1 or 0},' '),'\n')
                            end
                        end)
                    end
                    if both then return end
                end
                depth=math.min(depth,math.max(58,math.min(reach,d)))
            end
        end
        local wall=layers.Static
        local n=sprint.long and 15 or 9
        local function curtain(grade)
            for i=-n,n do probe(i*.2,wall,grade,'static') end
            for index,group in ipairs({layers.Vehicle,layers.Character}) do
                local m=sprint.long and 4 or 2
                for i=-m,m do probe(i*.75,group,grade,index==1 and 'vehicle' or 'character') end
            end
        end
        curtain()
        local tag=(sprint.long and 2000000000 or 1000000000)+sprint.token
        if deck then
            -- All characters and vehicles and every unclassified hit
            -- remain vetoes, including hits in the second fan.
            curtain(deck)
            tag=tag+(deck==0 and .5 or .25)
        end
        if trace then trace:close() end
        out[#out+1]=tag
        out[#out+1]=depth
        if aim~=0 then out[#out+1]=aim end
    end
    for i=-1,1 do
        local d=100
        local a,b=at(-2.9,i,.65),at(-14,i,.65)
        for _,group in ipairs({'Vehicle','Character','Static'}) do
            local hit,r=sq:SyncRaycastByCollisionGroup(a,b,layers[group],false,false)
            if hit and (group=='Vehicle' or group=='Character') then
                local o=r:GetHitEntity(r)
                if o and o:GetEntityID().hash==id then hit=false else add(o) end
            end
            if hit and (group~='Static' or math.abs(r.normal.z)<.45) then
                d=math.min(d,-(r.position.x-p.x)*f.x-(r.position.y-p.y)*f.y)
            end
        end
        out[#out+1]=d
    end
    -- Targeting can drop an actor just beside the car. Report the
    -- negative measurements as well as the identities. A full flank
    -- must be clear at both heights for a possible return.
    -- Measure an opposing corridor along the actual bank and bends.
    -- A sequence of short chords, with the vertical origin taken from
    -- the last supported left strip. Stop at the first blind section.
    local function opposite()
        if not (passingSurvey and sprint and sprint.long and line and line.token==sprint.token
                and line.epoch==epoch and clock-line.stamp<=.4 and seq-sprint.stamp<=5
                and #line>=14) then return end
        -- Chord sweeps buy no authority on an empty approach.
        local traffic=false
        for _,a in pairs(seen) do
            local d=(a[2]-p.x)*f.x+(a[3]-p.y)*f.y
            if (a[10]==0 or a[10]==4) and d>2 and d<94 and
               math.abs((a[2]-p.x)*f.y-(a[3]-p.y)*f.x)<14 then
                traffic=true
                break
            end
        end
        if not traffic then return end
        local first=line[1]
        if (first.x-p.x)^2+(first.y-p.y)^2>100 or f.x*first.fx+f.y*first.fy<.9 then return end
        local groups={layers.Vehicle,layers.Character,layers.Static}
        local last
        for j=2,#line do
            local a,b=line[j-1],line[j]
            local span=(a.x-b.x)^2+(a.y-b.y)^2
            if a.left<-900 or b.left<-900 or a.outer<-900 or b.outer<-900 or
               a.z<-900 or b.z<-900 or b.station<=a.station or b.station-a.station>14 or
               span<1 or span>225 or (a.left-b.left)^2>.30^2*span or
               ((a.left-b.left)^2>.25^2*span and
                (math.abs((a.left-b.left)-(a.z-b.z))>.08 or
                 math.abs((a.left-b.left)-(a.outer-b.outer))>.08)) or
               math.abs(a.outer-a.left)>.2 or math.abs(b.outer-b.left)>.2 or
               math.abs(b.left-b.z)>.34 or a.fx*b.fx+a.fy*b.fy<.94 then break end
            local free=true
            for _,y in ipairs({2.55,3.65,4.75}) do
                local u=Vector4.new(a.x-y*a.fy,a.y+y*a.fx,a.left+.78,1)
                local v=Vector4.new(b.x-y*b.fy,b.y+y*b.fx,b.left+.78,1)
                for k,group in ipairs(groups) do
                    local hit,h=sq:SyncRaycastByCollisionGroup(u,v,group,false,false)
                    if hit then
                        if k<3 then add(h:GetHitEntity(h)) end
                        free=false
                        break
                    end
                end
                if not free then break end
            end
            if not free then break end
            last=b.station
        end
        if last and last-first.station>=90 then return 'R'..line.token..':'..last end
    end
    local gap={'gap'}
    for _,sign in ipairs({-1,1}) do
        local clear=1
        for k=0,5 do
            local side=sign*(1.55+k)
            for _,z in ipairs({.28,.74}) do
                local hit,h=sq:SyncRaycastByCollisionGroup(at(-16,side,z),at(12,side,z),
                    layers.Vehicle,false,false)
                if hit then clear=0;add(h:GetHitEntity(h)) end
            end
        end
        -- A separate long check for an opposing lane. A short clear
        -- flank on its own only authorizes the ordinary gap checks.
        if passingSurvey and clear==1 and math.abs(f.z)<.02 then
            clear=2
            for _,y in ipairs({2.6,3.65,4.7}) do
                local a,b=at(1,y*sign,.65),at(200,y*sign,.65)
                for _,group in ipairs({'Vehicle','Character','Static'}) do
                    local hit,r=sq:SyncRaycastByCollisionGroup(a,b,layers[group],false,false)
                    if hit then
                        clear=1
                        if group~='Static' then add(r:GetHitEntity(r)) end
                        break
                    end
                end
                if clear==1 then break end
            end
        end
        if sign==1 and clear>0 then clear=opposite() or clear end
        gap[#gap+1]=clear
    end
    for _,row in pairs(seen) do
        for _,value in ipairs(row) do rows[#rows+1]=value end
    end
    write('world',table.concat(rows,' ')..' '..table.concat(gap,' '))
    write('scan',table.concat(out,' '))
end

local recoverPin,activeAssist,readPlant,nativeDrive
local impactAt,observedCar
local lastMotion
local valid=false
local scanSeq,scanTime
local priorHealth
local function update(dt)
    nativeDrive=nil
    -- Ownership only. The actuator has a shorter, independent motion lease.
    if blocked or not (dt>0 and dt<.60) then return end
    local sys=Game.GetSystemRequestsHandler()
    if sys:IsPreGame() or sys:IsGamePaused() or Game.GetTimeSystem():IsTimeDilationActive(CName.new('radialMenu')) then return end
    local pl=Game.GetPlayer()
    local car=pl and GetMountedVehicle(pl)
    if not paths or not car or not car:IsPlayerDriver() then return end
    nativeDrive=car:IsAutoDriveModeEnabled() and 1 or 0
    if nativeDrive==1 or
        pl:IsReplacer() or PlayerPuppet.GetSceneTier(pl)~=1 or car:IsPerformingSceneAnimation() or
        car:IsInQuestOrScenePhysicsState() then return end
    local defs=(GetAllBlackboardDefs or Game.GetAllBlackboardDefs)()
    local system=Game.GetBlackboardSystem()
    local ui=system and system:Get(defs.UI_System)
    local photo=system and system:Get(defs.PhotoMode)
    if not ui or ui:GetBool(defs.UI_System.IsInMenu) or not photo or photo:GetBool(defs.PhotoMode.IsActive) then return end
    local pools=Game.GetStatPoolsSystem()
    local hp=pools:GetStatPoolValue(car:GetEntityID(),gamedataStatPoolType.Health,true)
    if hp<=0 or pools:GetStatPoolValue(pl:GetEntityID(),gamedataStatPoolType.Health,true)<=0 then return end
    local maps=Game.GetMappinSystem()
    local pin=maps:GetMappin(maps:GetManuallyTrackedMappinID())
    local q=pin and pin:GetWorldPosition()
    if recoverPin then q=recoverPin(q,pl,car) end
    local p,v,f=car:GetWorldPosition(),car:GetLinearVelocity(),car:GetWorldForward()
    seq,clock=seq+1,clock+dt
    local interrupted=dt>=.085
    -- At 18–20 fps four ticks can outlive the 150 ms forward curtain.
    -- Move a whole scan forward, never extend an observation's lifetime.
    local rapid=mountedSurvey and v.x*v.x+v.y*v.y>=18*18
    local trafficTick=seq%4==1
    if mountedSurvey and scanSeq and sprint and sprint.long then
        local frames=seq-scanSeq
        -- Stay on the last scan's phase during braking. Returning to
        -- seq%4 here can inadvertently skip an entire scheduled scan.
        trafficTick=frames>=4 or (rapid and frames>=3 and clock-scanTime>=.110)
    elseif mountedSurvey and scanSeq and seq-scanSeq>=4 then
        -- Back on the short survey, bridge to its regular cadence.
        trafficTick=true
    end
    -- Four slow frames can outlive the 210 ms stationary-track chain.
    if mountedSurvey and scanSeq and seq-scanSeq>=3 and clock-scanTime>=.15 and v.x*v.x+v.y*v.y<9 then
        trafficTick=seq-scanSeq>=4 or (seq-scanSeq>=3 and clock-scanTime>=.15)
    end
    if timing then mark() end
    local refreshed=false
    if interrupted then
        batch,centreline,sprint=nil,nil,nil
    else
        refreshed=sections(p,car,trafficTick)
    end
    surface(p,v)
    if timing then mark() end
    local bb=car:GetBlackboard()
    local b=defs.Vehicle
    if interrupted or refreshed or trafficTick then
        scan(car,p,f)
        scanSeq,scanTime=seq,clock
    end
    if timing then mark() end
    local out={seq,epoch,tostring(car:GetEntityID().hash),clock,dt,p.x,p.y,p.z,v.x,v.y,v.z,f.x,f.y,f.z,
        hp,car.acceleration or -1,car.deceleration or -1,bb:GetInt(b.GearValue),car:AreFrontWheelsCentered() and 1 or 0,
        car:IsInAir() and 1 or 0,car:GetTotalMass(),q and q.x or 0,q and q.y or 0,q and q.z or 0,seq}
    -- Context only. Combat does not establish the cause of a health drop.
    -- Bind it to this exact frame and vehicle before publishing the frame.
    if observedCar~=out[3] then priorHealth,lastMotion=nil,nil end
    observedCar=out[3]
    -- A cue for a suspected impact only. Never a contact score or a control input.
    if lastMotion and lastMotion.epoch==epoch and priorHealth and hp<priorHealth and
       dt<.085 and (v.x-lastMotion.x)^2+(v.y-lastMotion.y)^2>(1.5+10*dt)^2 then
        impactAt=seq
    end
    lastMotion={x=v.x,y=v.y,epoch=epoch,dt=dt,hp=hp,
        sampled=os and os.clock and os.clock()}
    if priorHealth and hp<priorHealth and (pl:IsInCombat() or pl:PSIsInDriverCombat()) then
        pcall(write,'combatLoss',table.concat({seq,epoch,out[3],clock,hp,priorHealth,seq},' '))
    end
    priorHealth=hp
    -- Optional activity sample immediately before the echo. Keep the
    -- historical frame format when parked, absent or on Stock.
    if readPlant then
        local state=readPlant(out[3],dt,q)
        if not state then return end
        -- Preserve navigation only. Leave the actuator's frame untouched so
        -- its independent watchdog stays neutral until fresh observations.
        if state=='suspended' then return true end
    end
    local aid=activeAssist and activeAssist(out[3])
    if aid then table.insert(out,#out,aid) end
    local packet=table.concat(out,' ')
    if timing then mark() end
    write('frame',packet)
    return true
end
listen('onUpdate',function(dt)
    if timing then marks={};roadRays=0;mark() end
    local ok,r=pcall(update,dt)
    if timing and r==true and not pcall(timed,dt) then timing=false end
    if not ok then blocked=true;pcall(write,'err',tostring(r)) end
    if valid and not (ok and r) then revoke() end
    valid=ok and r
end)
