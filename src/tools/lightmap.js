// Runs in a worker. Light reconstruction uses only headset poses and camera rays.
function reconstruct() {
  'use strict';
  const dot = (a,b) => a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
  const sub = (a,b) => [a[0]-b[0],a[1]-b[1],a[2]-b[2]];
  const add = (a,b,k=1) => [a[0]+k*b[0],a[1]+k*b[1],a[2]+k*b[2]];
  const norm = a => Math.sqrt(dot(a,a));
  const unit = a => { const n=norm(a)||1; return [a[0]/n,a[1]/n,a[2]/n]; };
  const cross = (a,b) => [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
  const deg = Math.PI/180, rayNoise=.25*deg;
  const minDiscoveryDistance=1; // metres from the headset
  const frames=[], tracks=[], live=[], pool=[];
  const layouts=[], manual=[], calibrations=[], mappings=[];
  let pins=[], calibrationIndex=0, lastLayout;
  let layoutIndex=-1, cursor=0, bestPair=null;
  const cameras=new Map(), pending=new Map(), poses=[];
  let rays=0, start, lastPose, seed=42, nextMerge=0;
  function random(n) {
    seed=(Math.imul(seed,1664525)+1013904223)>>>0;
    return Math.floor(n*seed/4294967296);
  }

  // Squared sine of the angular residual. Never fit the backward extension of a ray.
  function error(p,r) {
    const x=p[0]-r.o[0], y=p[1]-r.o[1], z=p[2]-r.o[2];
    const d=x*r.d[0]+y*r.d[1]+z*r.d[2];
    return d>.15 ? Math.max(0,1-d*d/(x*x+y*y+z*z)) : Infinity;
  }

  // Weighted closest point to lines: sum w(I-dd')p = sum w(I-dd')o.
  // As in Solver::Triangulate, divide by range squared to fit angular errors.
  function solve(samples,p,trial=false) {
    let sigma;
    for(let pass=0;pass<(trial?2:3);pass++) {
      let a=0,b=0,c=0,e=0,f=0,g=0, rhs=[0,0,0];
      for(const r of samples) {
        const [x,y,z]=r.d, dx=p[0]-r.o[0],dy=p[1]-r.o[1],dz=p[2]-r.o[2];
        // A new baseline may contradict the old depth. Give the new ray full
        // leverage until we can measure its residual at the proposed depth.
        const weight=trial && pass===0 ? 1 : 1+error(p,r)/(.35*deg)**2;
        const w=1/((dx*dx+dy*dy+dz*dz)*weight);
        a+=w*(1-x*x); b-=w*x*y; c-=w*x*z;
        e+=w*(1-y*y); f-=w*y*z; g+=w*(1-z*z);
        const od=dot(r.o,r.d);
        rhs[0]+=w*(r.o[0]-x*od);rhs[1]+=w*(r.o[1]-y*od);rhs[2]+=w*(r.o[2]-z*od);
      }
      const A=[a,b,c], B=[b,e,f], C=[c,f,g];
      const u=cross(B,C), v=cross(C,A), w=cross(A,B), det=dot(A,u);
      if(!(det>1e-12)) return null;
      p=[dot(rhs,u)/det,dot(rhs,v)/det,dot(rhs,w)/det];
      sigma=rayNoise*Math.sqrt((u[0]+v[1]+w[2])/det);
    }
    return {p,sigma};
  }
  function tolerance(r) {
    return Math.min(2.5*deg,.75*deg+.5*r.radius);
  }
  // Approximate the blob by an equal-area disk in angular space. Score the
  // center separation relative to the sum of BOTH radii: <= 1 means overlap.
  // Outside the disks, retain angular ordering for the depth-correction trial.
  function association(l,r) {
    const e=error(l.p,r);
    if(!Number.isFinite(e)) return Infinity;
    const extent=Math.asin(Math.min(1,l.radius/norm(sub(l.p,r.o))))+r.radius;
    const limit=Math.sin(Math.min(Math.PI/2,extent))**2;
    return e<=limit ? e/Math.max(limit,1e-12) : 1+e;
  }
  function fit(samples,p) {
    const result=solve(samples,p);
    if(!result) return null;
    const {sigma}=result;
    p=result.p;
    const good=samples.filter(r=>error(p,r)<tolerance(r)**2);
    if(good.length<6 || good.length<samples.length*.65 || !(sigma<.25)) return null;
    let direction=[0,0,0], sum=0;
    const radii=[];
    for(const r of good) {
      direction=add(direction,r.d,-1);
      sum+=error(p,r);
      radii.push(norm(sub(p,r.o))*r.radius);
    }
    radii.sort((x,y)=>x-y);
    const rms=Math.sqrt(sum/good.length)/deg;
    const confidence=Math.min(1,Math.sqrt(good.length/24)) / (1+sigma/.15+(rms/.7)**2);
    return {p,normal:unit(direction),radius:radii[radii.length>>1],sigma,rms,confidence,samples:good};
  }

  // Keep distinct camera locations, not hundreds of exposures from one chair.
  function nearby(list,r) {
    for(let i=list.length-1;i>=0;i--) {
      const q=list[i], v=sub(r.o,q.o);
      if(dot(v,v)<.035**2 && dot(r.d,q.d)>.9998) return i;
    }
    return -1;
  }
  // Discovery fits from the shared history. Partition overlapping support using
  // the original positions, then refit once per changed track. Keep the split
  // atomic: a failed proposal must not strip evidence from a working track.
  function splitSupport(best,r,headPosition) {
    const owners=new Map(live.map(l=>[l.id,l]));
    const won=best.samples.filter(q=>{
      const owner=owners.get(q.winner);
      return !owner || (q.frame!==frames.length && association(best,q)<association(owner,q));
    });
    if(won.length<6) return null;
    const samples=won.sort((a,b)=>a.t-b.t).slice(-128);
    const candidate=fit(samples,best.p);
    if(!candidate || !candidate.samples.includes(r) || norm(sub(candidate.p,headPosition))<minDiscoveryDistance) return null;
    if(live.some(l=>norm(sub(l.p,candidate.p))<.05+Math.min(.15,l.sigma+candidate.sigma))) return null;

    const transferred=new Set(candidate.samples);
    const changes=[];
    for(const l of live) {
      if(!candidate.samples.some(q=>q.winner===l.id)) continue;
      const remaining=l.samples.filter(q=>!transferred.has(q));
      const changed=remaining.length!==l.samples.length;
      const result=changed ? fit(remaining,l.p) : l;
      if(!result) return null;
      // Two blobs in one exposure are evidence of separate sources. Otherwise
      // don't publish a split that the next merge pass would undo.
      if(l.lastFrame!==r.frame && commonFit(result,candidate)) return null;
      if(changed) changes.push({l,result});
    }
    for(const {l,result} of changes) {
      Object.assign(l,result,{dirty:false,refit:r.t});
      save(l);
    }
    for(const q of candidate.samples) q.winner=tracks.length;
    return candidate;
  }
  function discover(r,headPosition) {
    if(pool.length<5 || live.length>=128) return;
    let best=null, score=4, tried=0;
    const offset=random(pool.length);
    for(let i=0;i<pool.length && tried<12;i++) {
      const q=pool[(i+offset)%pool.length];
      const c=dot(r.d,q.d), sin2=1-c*c;
      if(sin2<.0027) continue; // less than three degrees of parallax
      const v=sub(q.o,r.o), a=dot(v,r.d), b=dot(v,q.d);
      const t=(a-b*c)/sin2, u=t*c-b;
      if(t<.25 || u<.25 || t>12 || u>12) continue;
      const p=add(r.o,r.d,t);
      if(error(p,q)>(1.2*deg)**2) continue;
      tried++;
      const support=[r];
      for(const x of pool) if(error(p,x)<(.85*deg)**2) support.push(x);
      if(support.length<=score || support.length<6) continue;
      const result=fit(support,p);
      if(!result || error(result.p,r)>(.85*deg)**2 || norm(sub(result.p,headPosition))<minDiscoveryDistance) continue;
      const s=result.samples.length/(1+result.rms);
      if(s>score) { best=result; score=s; }
    }
    if(!best) return;
    // One outlier plus five already explained rays can otherwise recreate a
    // discarded track immediately. Retain shared evidence for triangulation,
    // but require several independent sightings of the new source itself.
    let novel=0;
    for(const q of best.samples) {
      if(!live.some(l=>error(l.p,q)<tolerance(q)**2 ||
        (!q.separate?.includes(l.id) && association(l,q)<=1)) && ++novel>=4) break;
    }
    if(novel<4) return;
    best=splitSupport(best,r,headPosition);
    if(!best) return;
    const light={...best,id:tracks.length,first:best.samples[0].time,last:r.time,
      hits:0,misses:0,hitScore:0,refit:r.t,views:new Map(),distinct:new Set()};
    tracks.push([]);
    live.push(light);
    return light;
  }

  // Store only changes. A frame index, not a fitted track's first observation,
  // determines when the user can first see that track while scrubbing.
  const confirmed=l=>l.last-l.first>=5;
  function save(l) {
    if(!confirmed(l)) return;
    tracks[l.id].push({frame:frames.length,p:l.p,normal:l.normal,radius:l.radius,
      sigma:l.sigma,rms:l.rms,count:l.samples.length,confidence:quality(l)});
  }
  // A short initial baseline can produce two depths for a single light. Only
  // combine tracks when a common fit explains both sets of bearings and a
  // camera hasn't resolved them as distinct blobs in the same exposure.
  function commonFit(a,b) {
    if(norm(sub(a.p,b.p))>.35) return null;
    const samples=a.samples.slice();
    for(const r of b.samples) if(nearby(samples,r)<0) samples.push(r);
    // Residual weighting depends on the initial depth. Try both seeds before
    // rejecting a pair, without relaxing the support required from either.
    for(const seed of a.confidence>b.confidence?[a.p,b.p]:[b.p,a.p]) {
      const result=fit(samples,seed);
      if(!result) continue;
      const consistent=l=>l.samples.filter(r=>association(result,r)<=1 || error(result.p,r)<tolerance(r)**2).length>=.8*l.samples.length;
      if(consistent(a) && consistent(b)) return result;
    }
    return null;
  }
  function merge() {
    for(let i=live.length-1;i>=0;i--) for(let j=0;j<i;j++) {
      const a=live[j], b=live[i];
      if(a.distinct.has(b.id)) continue;
      const result=commonFit(a,b);
      if(!result) continue;
      Object.assign(a,result);
      for(const q of pool) {
        if(q.winner===b.id) q.winner=a.id;
        if(q.separate?.includes(b.id)) q.separate.push(a.id);
      }
      a.samples=a.samples.sort((x,y)=>x.t-y.t).slice(-128);
      a.first=Math.min(a.first,b.first); a.last=Math.max(a.last,b.last); a.hitScore+=b.hitScore;
      a.hits+=b.hits; a.misses+=b.misses;
      for(const [cam,v] of b.views) if(!a.views.has(cam)) a.views.set(cam,v);
      for(const l of live) if(l.distinct.delete(b.id)) { l.distinct.add(a.id); a.distinct.add(l.id); }
      tracks[b.id].push({frame:frames.length,confidence:0,successor:a.id});
      live.splice(i,1); save(a); break;
    }
  }
  // Test the joint fit before changing either the track or its sample buffer.
  // Check the new ray separately: its error can disappear in a large average.
  function tryRay(l,r) {
    const samples=l.samples.concat(r);
    const joint=solve(samples,l.p,true);
    if(!joint || error(joint.p,r)>tolerance(r)**2) return false;
    let change=0;
    for(const q of l.samples) {
      const before=error(l.p,q), after=error(joint.p,q);
      if(!Number.isFinite(after) || after>Math.max(tolerance(q)**2,before)+(.4*deg)**2) return false;
      change+=after-before;
    }
    // Allow one measurement-noise variance of extra mean squared error.
    if(change>l.samples.length*rayNoise**2) return false;
    const old=nearby(l.samples,r);
    if(old>=0 && error(joint.p,r)>=error(joint.p,l.samples[old])) return true;
    if(old>=0) samples.splice(old,1);
    if(samples.length>128) samples.shift();
    l.samples=samples;
    l.p=joint.p;
    l.dirty=true;
    return true;
  }
  function update(l,r) {
    l.hits++;
    l.last=Math.max(l.last,r.time); l.lastFrame=r.frame;
    if(l.dirty && r.t-l.refit>.1) {
      const result=fit(l.samples,l.p);
      if(result) Object.assign(l,result);
      l.refit=r.t; l.dirty=false;
    }
    l.hitScore+=l.confidence;
    save(l);
  }

  function local(pose,d) {
    return [0,1,2].map(i=>pose[i]*d[0]+pose[i+4]*d[1]+pose[i+8]*d[2]);
  }
  function rotate(p,yaw) {
    const c=Math.cos(yaw), s=Math.sin(yaw);
    return [c*p[0]+s*p[2],p[1],c*p[2]-s*p[0]];
  }
  // 36 cm along the hemisphere axis costs as much as 12 cm across it.
  // A weak depth term keeps parallel lines from sliding arbitrarily far.
  const depthWeight=1/9, lateralScale=.12;
  const quality=l=>l.hits ? l.hitScore/(l.hits+l.misses) : l.confidence;
  function distance2(p,l) {
    const v=sub(p,l.p), depth=dot(v,l.normal);
    return dot(v,v)-(1-depthWeight)*depth*depth;
  }
  // OpenVR station poses face local -Z. Both the station's forward axis
  // and the light's normal point out towards the observing cameras.
  function forward(q) {
    const [w,x,y,z]=q, k=2/(w*w+x*x+y*y+z*z);
    return [-k*(x*z+y*w),-k*(y*z-x*w),k*(x*x+y*y)-1];
  }
  function support(p,axis,l) {
    const facing=axis?dot(axis,l.normal):1;
    if(facing<=0) return 0;
    return Math.sqrt(facing)*quality(l)/(1+distance2(p,l)/lateralScale**2);
  }
  const direction=(pose,st)=>st.axis && rotate(st.axis,pose.yaw);
  const place=(pose,station)=>add(rotate(station.p,pose.yaw),pose.offset);

  // Gauss-Newton on (x,y,z,yaw), with W = I - (1-depthWeight) nn'.
  // Only the rigid layout moves. Neither light positions nor station spacing
  // are adjusted to make a better fit.
  function refine(pose,matches) {
    for(let pass=0;pass<4;pass++) {
      const rows=Array.from({length:4},()=>[0,0,0,0,0]);
      for(const {station,light} of matches) {
        const q=rotate(station.p,pose.yaw), v=sub(light.p,add(q,pose.offset));
        const turn=[q[2],0,-q[0]], n=light.normal, weight=quality(light);
        const wt=add(turn,n,(depthWeight-1)*dot(n,turn));
        const wv=add(v,n,(depthWeight-1)*dot(n,v));
        for(let i=0;i<3;i++) {
          for(let j=0;j<3;j++) rows[i][j]+=weight*((i===j?1:0)+(depthWeight-1)*n[i]*n[j]);
          rows[i][3]+=weight*wt[i]; rows[3][i]+=weight*wt[i]; rows[i][4]+=weight*wv[i];
        }
        rows[3][3]+=weight*dot(turn,wt); rows[3][4]+=weight*dot(turn,wv);
      }
      // Positive definite for a nonvertical station baseline and nonzero depth weight.
      for(let i=0;i<4;i++) {
        const pivot=rows[i][i];
        if(!(pivot>1e-10)) return false;
        for(let j=i+1;j<=4;j++) rows[i][j]/=pivot;
        for(let k=0;k<4;k++) if(k!==i) {
          for(let j=i+1;j<=4;j++) rows[k][j]-=rows[k][i]*rows[i][j];
        }
      }
      for(let i=0;i<3;i++) pose.offset[i]+=rows[i][4];
      pose.yaw+=rows[3][4];
      if(Math.abs(rows[3][4])<1e-6) break;
    }
    return true;
  }
  const layoutScore=(sum,matched,total)=>sum/total*(matched/total)**2;
  function evaluatePair(a,b,stations) {
    const d=sub(b.p,a.p), h=Math.hypot(d[0],d[2]);
    if(h<.05) return;
    for(const s of stations) for(const t of stations) {
      if(s===t) continue;
      const v=sub(t.p,s.p), length=Math.hypot(v[0],v[2]);
      // Try both orderings when signed heights are ambiguous. A third light
      // can distinguish the solutions even when the first two are level.
      if(length<.05 || Math.hypot(h-length,d[1]-v[1])>.8) continue;
      const yaw=Math.atan2(v[2],v[0])-Math.atan2(d[2],d[0]);
      const offset=sub(add(a.p,b.p),rotate(add(s.p,t.p),yaw)).map(x=>x/2);
      const pose={yaw,offset}, matches=[{station:s,light:a},{station:t,light:b}];
      if(!refine(pose,matches)) continue;
      const options=[];
      for(const station of stations) {
        if(station===s || station===t) continue;
        const p=place(pose,station), axis=direction(pose,station);
        for(const light of live) {
          if(!confirmed(light) || light===a || light===b || distance2(p,light)>.2**2) continue;
          const score=support(p,axis,light);
          if(score>=.08) options.push({station,light,score});
        }
      }
      for(const option of options.sort((x,y)=>y.score-x.score)) {
        if(!matches.some(m=>m.station===option.station || m.light===option.light)) matches.push(option);
      }
      if(matches.length>2 && !refine(pose,matches)) continue;
      let sum=0, squared=0;
      for(const {station,light} of matches) {
        const p=place(pose,station), e=distance2(p,light);
        const value=support(p,direction(pose,station),light);
        if(e>.2**2 || !value) { sum=0; break; }
        squared+=e; sum+=value;
      }
      // Projections have no optical support. Discount incomplete layouts even
      // when their two seed lights happen to fit very well.
      const score=layoutScore(sum,matches.length,stations.length);
      if(score<.1 || score<=(bestPair?.score??0)) continue;
      const mapped=stations.map(st=>stationMatch(st.serial,place(pose,st),direction(pose,st),
        matches.find(m=>m.station===st)?.light));
      // Once acquired, a one-centimetre correction needs a 1% gain. Cap the
      // margin so a clearly superior hypothesis can still replace a bad lock.
      if(bestPair && matches.length<=bestPair.ids.length && bestPair.ids.every(id=>live.find(l=>l.id===id)?.hits>=50)) {
        const step=Math.max(...mapped.map((s,i)=>norm(sub(s.p,bestPair.stations[i].p))));
        if(score<bestPair.score*(1+Math.min(.1,step))) continue;
      }
      bestPair={frame:frames.length,score,residual:Math.sqrt(squared/matches.length),
        stations:mapped,ids:matches.map(m=>m.light.id)};
    }
  }
  function stationMatch(serial,p,axis,light) {
    if(!light) return {serial,p,axis,light:null};
    const v=sub(p,light.p), depth=dot(v,light.normal);
    const angle=axis?Math.acos(Math.min(1,dot(axis,light.normal)))/deg:null;
    return {serial,p,axis,angle,light:light.id,depth,lateral:norm(add(v,light.normal,-depth))};
  }
  // Tracks can merge while the physical station stays put. If a
  // nearby track supports the saved pose, transfer the ID without moving it.
  function retainMapping(pair) {
    const used=new Set(pair.ids);
    let changed=false, sum=0;
    const stations=[];
    for(const s of pair.stations) {
      if(s.light===null) { stations.push(s); continue; }
      // A merge can correct depth by more than the proximity limit below.
      // Validate the actual successor against the saved station pose first.
      let id=s.light;
      while(tracks[id].at(-1)?.successor!==undefined) id=tracks[id].at(-1).successor;
      const old=id===s.light || !used.has(id) ? live.find(l=>l.id===id) : null;
      if(old) {
        if(!confirmed(old)) return null;
        if(distance2(s.p,old)>.2**2 || (s.axis && dot(s.axis,old.normal)<=0)) return null;
        sum+=support(s.p,s.axis,old);
        if(id!==s.light) {
          changed=true;
          used.add(id);
          stations.push(stationMatch(s.serial,s.p,s.axis,old));
        } else stations.push(s);
        continue;
      }
      const last=tracks[s.light].findLast(sample=>sample.p);
      let replacement, best=.08;
      for(const l of live) {
        if(!confirmed(l) || used.has(l.id) || norm(sub(l.p,last.p))>.15 || dot(l.normal,last.normal)<.8) continue;
        const score=support(s.p,s.axis,l);
        if(score>best) { replacement=l; best=score; }
      }
      if(!replacement) return null;
      sum+=best;
      changed=true;
      used.add(replacement.id);
      stations.push(stationMatch(s.serial,s.p,s.axis,replacement));
    }
    const score=layoutScore(sum,pair.ids.length,stations.length);
    if(!changed) return score===pair.score?pair:{...pair,score};
    const ids=pair.ids.map(id=>stations[pair.stations.findIndex(s=>s.light===id)].light);
    return {...pair,score,ids,stations,frame:frames.length,fitFrame:pair.fitFrame??pair.frame};
  }
  function mapStations(time) {
    const previous=bestPair;
    while(layoutIndex+1<layouts.length && layouts[layoutIndex+1].time<=time) {
      const layout=layouts[++layoutIndex];
      // Ignore ordinary pose jitter; a new station or changed relative layout
      // invalidates the saved fit, without disturbing the reconstructed lights.
      const base=bestPair?.layout;
      if(base && (base.length!==layout.stations.length || base.some((s,i)=>{
        const t=layout.stations[i];
        return s.serial!==t.serial || norm(sub(s.p,t.p))>.1 ||
          (s.axis && t.axis && dot(s.axis,t.axis)<Math.cos(10*deg));
      }))) bestPair=null;
    }
    const stations=layouts[layoutIndex]?.stations;
    // On a revised SteamVR layout, evaluate the old correspondences first
    // rather than publishing whichever pair the sampling cursor happens upon.
    if(!bestPair && previous && stations?.length>=2) {
      const [a,b]=previous.ids.slice(0,2).map(id=>live.find(l=>l.id===id));
      if(a && b && confirmed(a) && confirmed(b)) evaluatePair(a,b,stations);
    }
    if(bestPair) bestPair=retainMapping(bestPair);
    const eligible=live.filter(confirmed), n=eligible.length, count=n*(n-1)/2;
    if(stations?.length>=2 && count) {
      // Enumerate the lower triangle in a cycle. No random draws from the
      // discovery generator, so station data cannot change the light map.
      for(let k=0;k<Math.min(count,4);k++) {
        const j=cursor++%count, i=Math.floor((1+Math.sqrt(1+8*j))/2);
        evaluatePair(eligible[j-i*(i-1)/2],eligible[i],stations);
      }
    }
    // Score-only updates belong to the frame; keep one mapping per fit or ID change.
    if(previous?.stations!==bestPair?.stations) {
      if(bestPair && !bestPair.layout) bestPair.layout=stations;
      mappings.push(bestPair??{frame:frames.length,stations:[]});
    }
  }
  // manualcal::Lock::Output: fit the raw layout to the current manual anchors.
  function manualFit(raw) {
    const pairs=[];
    const resumed=pins.some(pin=>pin.light!==null);
    for(const pin of pins) {
      if(pin.hasTarget===false || (resumed && pin.recovering)) continue;
      const station=raw.find(s=>s.serial===pin.serial);
      if(station) pairs.push([station.p,pin.p]);
    }
    if(pairs.length<2) return null;
    const center=i=>pairs.reduce((sum,pair)=>add(sum,pair[i],1/pairs.length),[0,0,0]);
    const a=center(0), b=center(1);
    let sn=0, cs=0;
    for(const [p,q] of pairs) {
      const x=sub(p,a), y=sub(q,b);
      sn+=y[0]*x[2]-y[2]*x[0]; cs+=y[0]*x[0]+y[2]*x[2];
    }
    if(Math.hypot(sn,cs)<.01) return null;
    const yaw=Math.atan2(sn,cs);
    return {yaw,offset:sub(b,rotate(a,yaw))};
  }
  function updateManual(time,reset) {
    const raw=layouts[layoutIndex]?.stations??initialStations;
    let changed=(reset || !manual.length || lastLayout!==raw) && pins.length>0;
    lastLayout=raw;
    if(reset) for(const pin of pins) if(pin.light!==null) {
      pin.light=null;
      pin.recovering=true;
    }
    // Use each accepted controller fit once, like native --cal-results. The
    // subsequent manual_cal_station and manual_cal_output are diagnostics only.
    while(calibrationIndex<calibrations.length && calibrations[calibrationIndex].time<=time) {
      const fit=calibrations[calibrationIndex++];
      pins=fit.clear?[]:raw.map(s=>({serial:s.serial,p:place(fit,s),light:null}));
      changed=true;
    }
    // A full tracking-space reset invalidates the positions, not the offsets.
    // As in manualcal::Lock, avoid accepting a mirrored partial acquisition.
    const estimated=pin=>bestPair?.stations.find(s=>s.serial===pin.serial);
    // A change anywhere in the rigid fit invalidates every pin's offset.
    const assignmentsChanged=pins.some(pin=>pin.light!==(estimated(pin)?.light??null));
    const pending=pins.filter(pin=>pin.recovering);
    const ready=!pending.length || pins.some(pin=>pin.light!==null) ||
      pending.filter(pin=>estimated(pin)?.light!=null).length>=Math.min(3,pending.length);
    if(ready) for(const pin of pins) {
      const station=estimated(pin);
      const id=station?.light??null;
      if(pin.recovering) {
        if(id===null) continue;
        pin.p=add(station.p,pin.offset);
        pin.hasTarget=true;
        pin.light=id;
        pin.recovering=false;
        changed=true;
      } else if(assignmentsChanged) {
        pin.light=id;
        if(id!==null) pin.offset=sub(pin.p,station.p);
        changed=true;
      } else if(id!==null) {
        const target=add(station.p,pin.offset);
        if(norm(sub(target,pin.p))>1e-12) { pin.p=target; changed=true; }
      }
    }
    if(changed) manual.push({frame:frames.length,stations:pins.filter(s=>s.hasTarget!==false).map(s=>({...s})),fit:manualFit(raw)});
  }
  function process(f,pose) {
    const {cam,t,blobs}=f, hits=[], pairs=[];
    const reset=lastPose && pose && norm(sub(head(pose),head(lastPose)))>.5;
    if(reset) {
      for(const l of live) tracks[l.id].push({frame:frames.length,confidence:0});
      live.length=pool.length=0;
      seed=42; cursor=0; nextMerge=t;
      if(bestPair) mappings.push({frame:frames.length,stations:[]});
      bestPair=null;
    }
    if(pose) lastPose=pose;
    if(t>=nextMerge) { merge(); nextMerge=t+1; }
    while(pool.length && t-pool[0].t>45) pool.shift();
    for(const r of blobs) for(const l of live) {
      const score=association(l,r);
      if(score<Infinity) pairs.push({l,r,score});
    }
    function match(l,r) {
      update(l,r); hits.push(l.id); r.winner=l.id;
      if(pose) l.views.set(cam,{bearing:local(pose,r.d),margin:r.margin,offset:local(pose,sub(r.o,head(pose)))});
    }
    // Prefer overlapping disks. A matched blob can establish visibility even
    // if its centroid would degrade the triangulation.
    for(const {l,r,score} of pairs.sort((a,b)=>a.score-b.score)) {
      if(r.tried || hits.includes(l.id)) continue;
      r.tried=true;
      const refined=!r.clipped && tryRay(l,r);
      if(score<=1 || refined || (r.clipped && error(l.p,r)<tolerance(r)**2)) match(l,r);
    }
    for(const r of blobs) {
      if(r.clipped || nearby(pool,r)>=0) continue;
      if(r.winner===undefined && pose) {
        // A second resolved blob in this exposure remains independent evidence
        // even if it overlaps the footprint of a light that already matched.
        if(hits.length) r.separate=hits.slice();
        const l=discover(r,head(pose));
        if(l) match(l,r);
      }
      // Shared history: matching a ray doesn't remove it from later fits.
      pool.push(r);
      if(pool.length>1024) pool.shift();
    }
    if(hits.length>1) for(const l of live) if(hits.includes(l.id)) {
      for(const id of hits) if(id!==l.id) l.distinct.add(id);
    }
    // A conservative visibility test: only count misses close to a previously
    // observed bearing in this camera, within that blob's image-edge margin.
    for(let i=live.length-1;i>=0;i--) {
      const l=live[i], v=l.views.get(cam);
      if(!pose || hits.includes(l.id) || !f.valid) continue;
      const lost=blobs.some(r=>r.winner!==undefined && !l.distinct.has(r.winner) &&
        (association(l,r)<=1 || error(l.p,r)<tolerance(r)**2));
      if(!lost) {
        if(!v) continue;
        const d=unit(sub(local(pose,sub(l.p,head(pose))),v.offset));
        if(dot(d,v.bearing)<Math.cos(v.margin)) continue;
      }
      l.misses++;
      save(l);
    }
    mapStations(f.time);
    updateManual(f.time,reset);
    frames.push({t,cam,seq:f.seq,pose,hits,blobs:blobs.length,score:bestPair?.score});
  }

  const head=m=>[m[3],m[7],m[11]];
  const vec=s=>s.split(',').map(Number);
  function fields(s) {
    const obj={};
    for(const field of s.split(' ')) {
      const i=field.indexOf('=');
      if(i>0) obj[field.slice(0,i)]=field.slice(i+1);
    }
    return obj;
  }
  // A recording can start with an established map. Native IDs start at 1;
  // reserve previously allocated IDs so the labels stay comparable to the recording.
  const initialStations=[];
  function restore(s,time) {
    const v=fields(s), kind=s.split(' ',3)[2], id=+v.id-1;
    if(kind==='light_map') {
      if(+v.next>0 && +v.next<10000000) tracks.length=+v.next-1;
    } else if(kind==='light_source' && id>=0 && id<tracks.length) {
      const l={id,p:vec(v.p),normal:vec(v.normal),radius:+v.radius,sigma:+v.sigma,rms:+v.rms,
        confidence:+v.confidence,hitScore:Number(v.hit_score??(+v.confidence*v.hits)),hits:+v.hits,misses:+v.misses,
        first:Number(v.first??(+v.last-5)),last:+v.last,refit:+v.refit-time,dirty:v.dirty==='1',samples:[],views:new Map(),distinct:new Set()};
      tracks[id]=[]; live.push(l); save(l);
    } else if(kind==='light_station') {
      initialStations.push({serial:v.serial,p:vec(v.p),axis:vec(v.axis),id});
    } else if(kind==='light_fit') {
      const pose={yaw:+v.yaw,offset:vec(v.offset)}, ids=[+v.a-1,+v.b-1];
      let squared=0;
      const stations=initialStations.map(st=>{
        const l=live.find(l=>l.id===st.id), p=place(pose,st);
        if(l) {
          if(!ids.includes(l.id)) ids.push(l.id);
          squared+=distance2(p,l);
        }
        return stationMatch(st.serial,p,direction(pose,st),l);
      });
      if(!ids.every(id=>stations.some(st=>st.light===id))) return;
      bestPair={frame:0,score:+v.score,residual:Math.sqrt(squared/ids.length),ids,stations,layout:initialStations};
      mappings.push(bestPair);
    } else if(kind==='light_pin') {
      const bound=v.ref?.trim()==='station' && v.anchored==='1' && +v.light>0;
      pins.push({serial:v.serial,p:vec(v.ideal),offset:vec(v.offset),light:bound?+v.light-1:null,
        recovering:+v.recovering===1,hasTarget:+v.has_target!==0});
    } else {
      const l=live.at(-1);
      if(!l || l.id!==id) return;
      if(kind==='light_ray') {
        l.samples.push({time:+v.t,t:+v.t-time,o:vec(v.o),d:vec(v.d),radius:+v.radius,frame:-1,winner:id});
        if(tracks[id].length) tracks[id][0].count=l.samples.length;
        rays++;
      } else if(kind==='light_distinct') l.distinct.add(+v.other-1);
      else if(kind==='light_view') l.views.set(+v.cam,{bearing:vec(v.bearing),offset:vec(v.offset),margin:+v.margin});
    }
  }
  // D frame is logged on arrival, D observation after waiting for the pose.
  // Drain in arrival order including empty exposures, even when cameras interleave.
  function drain(end=false) {
    for(const [key,f] of pending) {
      if(!end && pending.size<64 && (f.left>0 || !poses.length || poses.at(-1).t<f.time)) break;
      pending.delete(key);
      let nearest;
      for(let i=poses.length-1;i>=0;i--) {
        const p=poses[i];
        if(!nearest || Math.abs(p.t-f.time)<Math.abs(nearest.t-f.time)) nearest=p;
        if(p.t<=f.time) break;
      }
      if(!Number.isFinite(f.time)) continue;
      start??=f.time;
      f.t=Math.max(frames.at(-1)?.t||0,f.time-start);
      for(const r of f.blobs) { r.time=f.time; r.t=f.t; r.frame=frames.length; }
      process(f,nearest && Math.abs(nearest.t-f.time)<.1 ? nearest.m : null);
    }
  }
  function line(s) {
    const i=s.indexOf(' ');
    if(s.startsWith(' D light_',i) && !s.startsWith(' D light_raw ',i)) {
      restore(s,Number(s.slice(0,i))/1e9);
    } else if(s.startsWith(' D raw_station ',i) || s.startsWith(' D light_raw ',i)) {
      const time=Number(s.slice(0,i))/1e9, v=fields(s);
      if(layouts.at(-1)?.time!==time) layouts.push({time,stations:[]});
      const p=vec(v.p), q=v.q ? vec(v.q) : [];
      const axis=q.length===4 && q.every(Number.isFinite) && Math.hypot(...q)>0 ? forward(q) : null;
      if(p.length===3 && p.every(Number.isFinite)) layouts.at(-1).stations.push({serial:v.serial,p,axis});
    } else if(s.startsWith(' D manual_cal_result ',i)) {
      const v=fields(s);
      if(v.ok==='1') calibrations.push({time:Number(s.slice(0,i))/1e9,yaw:+v.yaw_deg*deg,offset:vec(v.b)});
    } else if(s.startsWith(' J event "manual calibration: cleared',i) || s.startsWith(' I recalibrate',i)) {
      calibrations.push({time:Number(s.slice(0,i))/1e9,clear:true});
    } else if(s.startsWith(' P 0 ',i)) {
      const m=s.slice(i+5).trim().split(/ +/).map(Number);
      if(m.length===12 && m.every(Number.isFinite)) poses.push({t:Number(s.slice(0,i))/1e9,m});
      if(poses.length>512) poses.shift();
    } else if(s.startsWith(' D camera_calibration ',i)) {
      const c=fields(s); cameras.set(c.cam,c);
    } else if(s.startsWith(' D frame ',i)) {
      const f=fields(s);
      pending.set(f.cam+':'+f.seq,{time:+f.pose_t,cam:+f.cam,seq:+f.seq,left:+f.blobs,blobs:[],valid:true});
      drain();
    } else if(s.startsWith(' D observation ',i)) {
      const b=fields(s), f=pending.get(b.cam+':'+b.seq);
      if(!f) return;
      f.left--;
      if(b.world==='1' && b.ray_valid==='1' && +b.speed_deg_s<=60) {
        const c=cameras.get(b.cam), focal=c ? Math.sqrt(c.f*c.fy) : 250;
        const x=b.x10/10-.5,y=b.y10/10-.5;
        const edge=c ? Math.min(x,y,c.w-x,c.h-y) : Infinity;
        const margin=c ? Math.max(0,edge-6)/focal : 0;
        const o=vec(b.O), d=vec(b.D);
        if(o.every(Number.isFinite) && norm(d)>.99) {
          const pixels=Math.sqrt(+b.npx/Math.PI);
          f.blobs.push({o,d,radius:pixels/focal,clipped:edge<=pixels+1,margin:Math.min(.25,margin*.65)});
          rays++;
        }
      } else f.valid=false;
      if(!f.left) drain();
    }
  }
  self.onmessage=async ({data:file})=>{
    try {
      const decoder=new TextDecoder(), size=2**20;
      let tail='';
      for(let pos=0;pos<file.size;pos+=size) {
        const chunk=await file.slice(pos,pos+size).arrayBuffer();
        const lines=(tail+decoder.decode(chunk,{stream:true})).split('\n');
        tail=lines.pop();
        for(const s of lines) line(s);
        self.postMessage({progress:Math.min(1,(pos+size)/file.size),frames:frames.length,lights:live.filter(confirmed).length});
      }
      line(tail+decoder.decode()); drain(true);
      if(!frames.length || !rays || !lastPose) throw Error('Expected a QuestLHSync recording with frame, world-ray and headset pose records.');
      // Some recordings continue to receive camera packets after pose logging stops.
      while(!frames.at(-1).pose) frames.pop();
      self.postMessage({frames,tracks,rays,mappings,manual});
    } catch(e) { self.postMessage({error:e.message}); }
  };
}
