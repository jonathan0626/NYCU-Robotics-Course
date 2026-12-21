"use strict";

// Orthographic solid links. Endpoints, orientation and both paths come from MATLAB.
// The decorative housings have no role in the sampled or continuous kinematics.
globalThis.armBench = (() => {
  const data = globalThis.motionData, rad = Math.PI/180, tau = 2*Math.PI;
  const colors = {joint:"#58afff", cartesian:"#ff9b53"};
  const silver = ["#496581","#d1e0ed","#f5fbff","#d7e3ed","#97aec8","#637f9c","#394e69"];
  const graphite = ["#132641","#637995","#40546b","#1c3049","#0b172a","#0b1121","#314864"];
  const chrome = ["#6684a3","#d4eaff","#fff","#576984","#b6d1eb","#214263","#8fa7c5"];
  const blue = ["#205fa2","#73caff","#379bfe","#2081e6","#1557ba","#103b78","#1975ce"];
  const amber = ["#a74616","#ffd9a1","#ffb261","#ff8e2b","#ca4e18","#7c300e","#ee7928"];
  const add = (a,b,f=1) => a.map((x,i)=>x+b[i]*f);
  const point = (a,b,t) => a.map((x,i)=>x+(b[i]-x)*t);
  const base = [0,0,0];

  function camera(width,height,yaw,pitch) {
    const a = Math.cos(yaw*rad), b = Math.sin(yaw*rad);
    const c = Math.cos(pitch*rad), d = Math.sin(pitch*rad);
    const rotate = ([x,y,z]) => [a*x-b*y, -d*(b*x+a*y)-c*z, d*z-c*(b*x+a*y)];
    const bounds = [base,[0,0,-18],...data.targets];
    for (const mode of ["joint","cartesian"]) {
      bounds.push(...data[mode].xyz,...data[mode].shoulder);
    }
    const flat = bounds.map(rotate);
    const [xr,yr] = [0,1].map(k => {
      const values = flat.map(p=>p[k]);
      return [Math.min(...values),Math.max(...values)];
    });
    const unit = Math.min(width/(xr[1]-xr[0]+20),height/(yr[1]-yr[0]+16),height/40);
    const x0 = width/2 - unit*(xr[0]+xr[1])/2;
    const y0 = height/2 - unit*(yr[0]+yr[1])/2;
    const map = p => {
      const [x,y,z] = rotate(p);
      return [x0+unit*x, y0+unit*y, unit*z];
    };
    return {map,unit,rotate};
  }

  function renderer(canvas) {
    const ctx = canvas.getContext("2d");
    let width,height,unit,map,rotate,frame;
    function line(a,b,color,stroke=1) {
      ctx.beginPath();
      ctx.moveTo(a[0],a[1]);
      ctx.lineTo(b[0],b[1]);
      ctx.strokeStyle=color;
      ctx.lineWidth=stroke;
      ctx.stroke();
    }
    function ellipse(x,y,rx,ry,color,edge) {
      ctx.beginPath();
      ctx.ellipse(x,y,rx,ry,0,0,tau);
      ctx.fillStyle=color;
      ctx.fill();
      if (edge) {ctx.lineWidth=.8;ctx.strokeStyle=edge;ctx.stroke();}
    }
    function label([x,y],text,color,font) {
      ctx.fillStyle=color;
      ctx.font=font;
      ctx.textAlign="center";
      ctx.textBaseline="middle";
      ctx.fillText(text,x,y);
    }

    // Project a circular section as an ellipse. A fixed key light from
    // the upper left highlights the curved side as the camera rotates.
    function cylinder(start,end,radius,material) {
      let p=map(start), q=map(end);
      if (p[2]>q[2]) [p,q]=[q,p];
      const dx=q[0]-p[0], dy=q[1]-p[1], dz=q[2]-p[2];
      const length=Math.hypot(dx,dy), r=unit*radius;
      const depth=r*dz/Math.max(.0001, Math.hypot(dx,dy,dz));
      ctx.save();
      ctx.translate(p[0],p[1]);
      ctx.rotate(Math.atan2(dy,dx));
      const light=dx-.55*dy<0?-1:1;
      const gradient=ctx.createLinearGradient(0,-light*r,0,light*r);
      material.forEach((color,i)=>gradient.addColorStop([0,.14,.23,.42,.7,.95,1][i],color));
      ctx.beginPath();
      ctx.ellipse(0,0,depth,r,0,Math.PI/2,Math.PI*1.5);
      ctx.ellipse(length,0,depth,r,0,-Math.PI/2,Math.PI/2);
      ctx.closePath();
      ctx.fillStyle=gradient;
      ctx.fill();
      ctx.strokeStyle="#041326a3";ctx.lineWidth=.65;ctx.stroke();
      if (depth>.18) {
        const face=ctx.createLinearGradient(0,-light*r,0,light*r);
        face.addColorStop(0,material[3]);face.addColorStop(1,material[5]);
        ellipse(length,0,depth,r,face,material[1]);
      }
      ctx.restore();
    }

    function floor() {
      const depth=-18;
      ctx.save();
      for(let n=-150;n<=150;n+=5) {
        const color=n%20===0?"#34557b8c":"#29456363";
        line(map([n,-150,depth]),map([n,150,depth]),color,.8);
        line(map([-150,n,depth]),map([150,n,depth]),color,.8);
      }
      const [x,y]=map([0,0,depth]);
      const shadow=ctx.createRadialGradient(x,y,0,x,y,unit*19);
      shadow.addColorStop(0,"#020610ed");shadow.addColorStop(1,"#01051200");
      ellipse(x,y,unit*19,unit*12,shadow);
      for(const target of data.targets) {
        const anchor=map([target[0],target[1],depth]);
        ctx.setLineDash([3,5]);
        line(map(target),anchor,"#5a7d9f9c");
        ctx.setLineDash([]);
        ellipse(anchor[0],anchor[1],2.8,1.8,"#6791b9");
      }
      ctx.restore();
    }
    function path(mode,selected) {
      ctx.save();
      ctx.strokeStyle=colors[mode];
      ctx.lineWidth=mode===selected?3:2;
      ctx.globalAlpha=mode===selected?1:.88;
      if (mode==="cartesian") ctx.setLineDash([6,5]);
      ctx.lineJoin="round";
      ctx.beginPath();
      for(const p of data[mode].xyz) {
        const [x,y]=map(p);
        ctx.lineTo(x,y);
      }
      ctx.stroke();
      ctx.restore();
    }

    function mechanism(elbow,tip,axes,metal) {
      const solids=[];
      function part(start,end,r,m) {
        solids.push({start,end,r,m,z:rotate(point(start,end,.5))[2]});
      }
      const vertical=(z1,z2,r,m)=>part([0,0,z1],[0,0,z2],r,m);
      vertical(-18,-16.9,7.8,graphite);
      vertical(-16.9,-16.55,7.65,chrome);
      vertical(-16.55,-15.6,7.5,graphite);
      for(let i=0;i<10;i++) {
        const a=i*tau/10, x=6.38*Math.sin(a),y=6.38*Math.cos(a);
        part([x,y,-15.6],[x,y,-15.1],.35,chrome);
      }
      vertical(-15.6,-14.4,5.65,graphite);
      vertical(-14.4,-14,5.58,metal);
      vertical(-14,-12.7,5.45,silver);
      vertical(-12.7,-11.4,4.35,silver);
      vertical(-11.1,-5.2,4.35,silver);
      vertical(-11.4,-11.1,4.38,graphite);
      vertical(-6.1,-5.0,4.62,graphite);
      vertical(-5.0,-4.4,4.65,metal);
      vertical(-4.4,.6,4.53,silver);
      const along=(a,b)=> (t1,t2,r,m)=>part(point(a,b,t1),point(a,b,t2),r,m);
      const shoulder=along(base,elbow);
      shoulder(.18,.29,3.38,graphite);
      shoulder(.29,.34,2.91,silver);
      shoulder(.39,.71,2.91,silver);
      shoulder(.34,.39,2.99,metal);
      shoulder(.71,.88,3.4,graphite);
      shoulder(.87,1.14,3.95,silver);
      // Caps are drawn concentrically, from housing down to recessed fastener.
      const facing = map(elbow)[2] > map(base)[2] ? 1 : -1;
      const edge = facing===1 ? 1.14 : .87;
      for(const [offset,r,m] of [[.02,3.3,graphite],[.05,2.8,metal],[.065,2.25,graphite],
        [.08,1.55,chrome],[.09,1.15,graphite],[.1,.48,chrome]]) {
        shoulder(edge,edge+facing*offset,r,m);
      }
      vertical(.6,1.4,4.5,graphite);
      vertical(1.4,1.9,4.12,metal);
      vertical(1.9,2.6,3.86,silver);
      vertical(2.6,2.9,2.5,graphite);

      const size=Math.hypot(...add(tip,elbow,-1));
      if (size>.01) {
        const connector=along(elbow,tip);
        const r=Math.min(1,size/9);
        connector(.18,.38,2.7*r,silver);
        connector(.08,.15,2.96*r,graphite);
        connector(.15,.18,2.99*r,metal);
        connector(.38,.51,2.84*r,metal);
        connector(.51,.535,2.81*r,graphite);
        connector(.535,.565,2.2*r,chrome);
        connector(.565,.79,1.33*r,chrome);
        connector(.79,.82,1.6*r,graphite);
        connector(.82,.92,1.88*r,silver);
        connector(.91,.95,2.06*r,metal);
        connector(.95,1,1.8*r,graphite);
      }
      const wrist=along(tip,add(tip,axes.slice(6,9),3));
      wrist(-.5,.33,1.85,silver);
      wrist(.33,.56,1.65,graphite);
      wrist(.56,.7,1.6,metal);
      wrist(.7,.81,1.2,chrome);
      solids.sort((a,b)=>a.z-b.z);
      for(const part of solids) cylinder(part.start,part.end,part.r,part.m);
      const at=map(tip);
      const s=width<500?1.1:1;
      for(let k=0;k<3;k++) {
        const to=map(add(tip,axes.slice(k*3,k*3+3),6*s));
        const color=["#ff667c","#56e3a7","#78bbff"][k];
        line(at,to,color,2.2);ellipse(to[0],to[1],2.6,2.6,color);
      }
      ellipse(at[0],at[1],3,3,"white","#07101d");
    }

    function labels() {
      const size=width<500?9:11;
      for(const [i,target] of data.targets.entries()){
        const [x,y]=map(target);
        const offset=x>width*.5?1:-1;
        const cx=Math.max(size+3,Math.min(width-size-3,x+offset*3*size));
        const cy=Math.max(size+3,Math.min(height-size-3,y+(i===2?1:-1)*size));
        line([x,y],[cx,cy],"#b0d1f2",1);
        ellipse(x,y,3,3,"#dceeff","#30597d");
        ellipse(cx,cy,size,size,"#152b44","#a4c8e7");
        label([cx,cy],"ABC"[i],"#eff8ff","600 "+(size+1)+"px Geist, sans-serif");
      }
      const origin=[33,height-43];
      for(const [k,axis] of [[0,[1,0,0]],[1,[0,1,0]],[2,[0,0,1]]]) {
        const delta=rotate(axis);
        if(Math.hypot(delta[0],delta[1])<.25) continue;
        const color=["#ff7187","#59d9a8","#82beff"][k];
        line(origin,add(origin,delta,18),color,1.6);
        label(add(origin,delta,27),"XYZ"[k],color,"600 10px Geist, sans-serif");
      }
    }

    function draw(yaw,pitch,mode,index,event) {
      const dpr=Math.min(2,globalThis.devicePixelRatio||1);
      width=canvas.clientWidth; height=canvas.clientHeight;
      if (!width || !height) return;
      const key=[width,height,dpr,yaw,pitch,mode].join("/");
      if (!frame || key!==frame.key) {
        canvas.width=Math.round(width*dpr);canvas.height=Math.round(height*dpr);
        ctx.setTransform(dpr,0,0,dpr,0,0);
        ({map,unit,rotate}=camera(width,height,yaw,pitch));
        floor();
        for(const plan of ["joint","cartesian"]) path(plan,mode);
        const layer=document.createElement("canvas");
        layer.width=canvas.width;layer.height=canvas.height;
        layer.getContext("2d").drawImage(canvas,0,0);
        frame={key,layer};
      } else {
        ctx.clearRect(0,0,width,height);
        ctx.drawImage(frame.layer,0,0,width,height);
      }
      const track=data[mode];
      const tip=event?.xyz??track.xyz[index];
      mechanism(event?.shoulder??track.shoulder[index],tip,event?.axes??track.axes[index],mode==="joint"?blue:amber);
      if(!event) {
        const other=mode==="joint"?"cartesian":"joint";
        const at=map(data[other].xyz[index]);
        if (Math.hypot(...add(at,map(tip),-1))>7) {
          ctx.setLineDash([3,3]);line(at,map(tip),"#e8eeffbe");ctx.setLineDash([]);
          ellipse(at[0],at[1],4,4,colors[other],"#fff");
        }
      }
      labels();
    }
    return draw;
  }
  return {renderer,camera,colors};
})();
