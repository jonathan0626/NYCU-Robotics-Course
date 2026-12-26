"use strict";

const el = id => document.getElementById(id);
const lab = globalThis.armScene, data = globalThis.motionData;
const scene = el("scene"), chart = el("chart"), seek = el("seek");
const bench = globalThis.armBench;
const render = bench?.renderer(el("machine"));
const colors = bench?.colors ?? {joint:"#58afff", cartesian:"#ff9b53"};
const defaultYaw = render ? -135 : 34, defaultPitch=render?28:24;
let mode = "joint", index = 0, yaw = defaultYaw, pitch = defaultPitch, projection, axis = 4;
let frame = null, playhead, lastTick, rate, drag, focused;
const duration = data.time[lab.last];
const position = () => focused?.time ?? data.time[index];
const nearest = time => Math.round(lab.last*time/duration);
const events = [...data.events].sort((a,b) => a.time-b.time);
const notes = {
  wrist: ["Wrist alignment", "At θ₅ = 0° the fourth and sixth axes align. The arm loses one independent rotation."],
  extension: ["Zero extension", "At d₃ = 0 the shoulder and wrist origins coincide. The Jacobian loses rank even though its determinant does not change sign."],
  limit: ["Wrist limit", "The Cartesian path reaches 100° on axis 5 here. The first recorded sample beyond this bound is at 0.768 s. The Jacobian still has full rank."]
};
const defaultNote = el("explanation").textContent;
const seconds = event => event.time.toFixed(6) + " s";
el("events").innerHTML = data.events.map(event =>
  `<button id="event-${event.kind}" aria-pressed="false">${notes[event.kind][0]}
    <small>${seconds(event)} · Rank ${event.rank}/6</small></button>`
).join("");
const names = ["θ₁", "θ₂", "d₃", "θ₄", "θ₅", "θ₆"];
seek.max = lab.last;
el("axes").innerHTML = names.map((name,k) =>
  `<button class="reading" id="r${k}" aria-pressed="false">
    <b>${name}</b><span class="bar"><span id="fill${k}"></span></span>
    <span id="q${k}"></span>
  </button>`).join("");

function displayPose() {
  if (render) render(yaw,pitch,mode,index,focused);
  else el("arm").innerHTML = lab.robot(projection,mode,index,focused);
}

function orbit() {
  for (const [id, angle, tilt] of [["reset",defaultYaw,defaultPitch],["front",0,0],["overhead",0,90]]) {
    el(id).setAttribute("aria-pressed",String(yaw === angle && pitch === tilt));
  }
  if (render) return displayPose();
  projection = lab.project(yaw,pitch);
  scene.innerHTML = '<svg viewBox="0 0 640 460">' + lab.background(projection,mode) + '<g id="arm"></g>' + lab.labels(projection) + '</svg>';
  displayPose();
}

function show(i,event=null) {
  index = i;
  seek.value = i;
  const ownEvent = event?.mode === mode;
  // The selected path can change while the event stays fixed.
  if (event || focused !== event) {
    focused = event;
    let explanation = defaultNote;
    if (ownEvent) explanation = notes[event.kind][1];
    else if (event) {
      const plan = event.mode === "joint" ? "joint-space" : "Cartesian";
      explanation = `Comparing both paths at ${seconds(event)}. ${notes[event.kind][0]} occurs on the ${plan} path.`;
    }
    el("explanation").textContent = explanation;
    for (const row of data.events) {
      el("event-"+row.kind).setAttribute("aria-pressed",String(ownEvent && row === event));
    }
  }
  const {q:joints,xyz,rank} = lab.poseAt(mode,i,event);
  const other = lab.poseAt(mode === "joint" ? "cartesian" : "joint",i,event);
  const valid = event ? joints.every((v,k) => inRange(v,k)) : data[mode].valid[i];
  displayPose();
  el("separation").textContent = Math.hypot(...xyz.map((v,k) => v-other.xyz[k])).toFixed(2)+" cm";
  el("clock").textContent = event ? seconds(event) : data.time[i].toFixed(3) + " s";
  el("xyz").textContent = xyz.map(value => value.toFixed(1)).join(" / ");
  el("state").textContent = ownEvent ? notes[event.kind][0] : valid ? "Within limits" : "Outside limits";
  seek.setAttribute("aria-valuetext",el("clock").textContent + ", " + el("state").textContent);
  el("previous").disabled = position() === 0;
  el("next").disabled = position() === duration;
  el("state").classList.toggle("singular", rank < 6);
  el("state").classList.toggle("warning", !valid);
  const fraction = position()/duration;
  seek.style.setProperty?.("--progress",fraction*100+"%");
  el("needle").setAttribute("transform", `translate(${1000*fraction} 0)`);
  joints.forEach((q,k) => {
    const [low, high] = data.limits[k];
    const unit = k === 2 ? " cm" : "°";
    el("r"+k).classList.toggle("warning", !inRange(q,k));
    // The first extension sample after zero is −0.029 cm. Keep its sign visible.
    const value = Math.abs(q) < 0.0005 ? 0 : q;
    el("q"+k).textContent = value.toFixed(value !== 0 && Math.abs(value) < 0.05 ? 3 : 1) + unit;
    const offset = Math.min(50, Math.abs(q)*100/(high-low));
    const fill = el("fill"+k);
    fill.style.width = offset + "%";
    fill.style.left = (q < 0 ? 50-offset : 50) + "%";
  });
  if (frame === null) el("play").textContent = i === lab.last ? "Restart" : "Play";
}

function inRange(q,k) {
  const [low,high] = data.limits[k];
  return q >= low - 1e-9 && q <= high + 1e-9;
}

function pause() {
  if (frame !== null) cancelAnimationFrame(frame);
  frame = null;
  el("play").classList.toggle("running",false);
  el("play").textContent = index === lab.last ? "Restart" : "Play";
}

const axisTitles = ["Base rotation","Shoulder angle","Extension","Wrist rotation","Wrist angle","Tool rotation"];
function graph(k) {
  axis=k;
  const [lo,hi]=data.limits[k], unit=k===2?" cm":"°";
  const missed=data[mode].q.filter(q=>!inRange(q[k],k)).length;
  const magnitude=Math.max(hi,...["joint","cartesian"].flatMap(plan=>data[plan].q.map(q=>Math.abs(q[k]))));
  const y=v=>(59-53*v/magnitude).toFixed(2);
  el("plotTitle").textContent=axisTitles[k]+" · "+names[k];
  el("summary").textContent=missed ? missed+" samples outside limits" : "All samples in range";
  el("summary").classList.toggle("warning",missed>0);
  el("ceiling").textContent=hi+unit;
  el("floor").textContent=lo+unit;
  // Limits sit inside the plot when either path exceeds the joint's range.
  el("ceiling").style.top = y(hi)/118*100+"%";
  el("floor").style.top = y(lo)/118*100+"%";
  for (let j=0;j<6;j++) el("r"+j).setAttribute("aria-pressed",String(j===k));
  chart.setAttribute("aria-label",axisTitles[k]+" over time. Limits "+lo+" to "+hi+unit);
  chart.innerHTML = '<path d="M0 59H1000M250 0V118M500 0V118M750 0V118" stroke="#29415c"/>' +
    (magnitude>hi ? `<path class="outside-limit" d="M0 0H1000V${y(hi)}H0ZM0 118H1000V${y(lo)}H0Z" fill="#ff667c" opacity=".12"/>` : "") +
    [lo,hi].map(v=>`<path d="M0 ${y(v)}H1000" stroke="#a56072" stroke-dasharray="5 5"/>`).join("") +
    [mode==="joint"?"cartesian":"joint",mode].map(key=>{
      const points=data[key].q.map((q,i)=>2*i+","+y(q[k])).join(" ");
      return `<polyline points="${points}" fill="none" stroke="${colors[key]}" stroke-width="${mode===key?2.8:1.9}" vector-effect="non-scaling-stroke" stroke-dasharray="${key==="joint"?"none":"6 4"}"/>`;
    }).join("")+'<path id="needle" d="M0 0V118" stroke="#f3f9ff" stroke-width="2.5" vector-effect="non-scaling-stroke"/>';
  el("needle").setAttribute("transform",`translate(${1000*position()/duration} 0)`);
}

function select(key, i=index, event=null) {
  pause();
  mode = key;
  document.documentElement.style.setProperty("--accent",colors[key]);
  for (const kind of ["joint","cartesian"]) el(kind).setAttribute("aria-pressed",String(key === kind));
  el("length").textContent = data[key].length.toFixed(2) + " cm";
  el("stageLabel").textContent = key === "joint" ? "Joint-space motion" : "Cartesian motion";
  graph(axis);
  orbit();
  show(i,event);
}

// Keep MATLAB's off-grid events in chronological order without synthesizing poses.
function between(from,to) {
  if (to >= from) return events.find(e => e.mode === mode && e.time > from && e.time <= to);
  return events.findLast(e => e.mode === mode && e.time < from && e.time >= to);
}

function step(direction) {
  pause();
  const time = position();
  // An event's nearest slider index may already be the requested adjacent sample.
  const next = direction*(data.time[index]-time) > 0 ? index : index+direction;
  if (next < 0 || next > lab.last) return;
  const event = between(time,data.time[next]);
  if (event) show(nearest(event.time),event);
  else show(next);
}

function advance(now) {
  const time = Math.min(duration,playhead + Math.max(0,now-lastTick)*rate/1000);
  lastTick = Math.max(lastTick,now);
  const event = el("stopAtEvents").checked && between(playhead,time);
  if (event) {
    pause();
    show(nearest(event.time),event);
    return;
  }
  playhead = time;
  const next = Math.floor(time*lab.last/duration);
  // Hold the exact event until the first sample after it, even if both share a slider index.
  if (focused ? data.time[next] > focused.time : next !== index) show(next);
  if (time === duration) pause();
}

function tick(now) {
  advance(now);
  if (frame !== null) frame = requestAnimationFrame(tick);
}

el("play").onclick = () => {
  if (frame !== null) return pause();
  if (index === lab.last) show(0);
  playhead = position();
  lastTick = performance.now();
  rate = Number(el("speed").value);
  el("play").textContent = "Pause";
  el("play").classList.toggle("running",true);
  frame = requestAnimationFrame(tick);
};
el("speed").onchange = () => {
  if (frame === null) return;
  advance(performance.now());
  rate = Number(el("speed").value);
};
document.addEventListener("visibilitychange",() => { if (document.hidden) pause(); });
el("previous").onclick = () => step(-1);
el("next").onclick = () => step(1);
seek.onkeydown = event => {
  if (!["ArrowLeft","ArrowRight","ArrowDown","ArrowUp"].includes(event.key)) return;
  event.preventDefault();
  step(event.key === "ArrowLeft" || event.key === "ArrowDown" ? -1 : 1);
};
seek.oninput = () => { pause(); show(Number(seek.value)); };
el("joint").onclick = () => select("joint",index,focused);
el("cartesian").onclick = () => select("cartesian",index,focused);
el("violation").hidden = lab.firstFault < 0;
el("violation").onclick = () => { axis=4; select("cartesian",lab.firstFault); };
el("blend").onclick = () => select(mode,lab.last/2);
for (const event of data.events) {
  el("event-"+event.kind).onclick = () => {
    axis = event.kind==="extension" ? 2 : 4;
    select(event.mode,nearest(event.time),event);
  };
}
el("reset").onclick = () => { yaw = defaultYaw; pitch = defaultPitch; orbit(); };
el("front").onclick = () => { yaw = 0; pitch = 0; orbit(); };
el("overhead").onclick = () => { yaw = 0; pitch = 90; orbit(); };
if (render) new ResizeObserver(orbit).observe(scene);
function scrubChart(event) {
  const bounds = chart.getBoundingClientRect();
  if (!bounds.width) return;
  const sample = Math.max(0,Math.min(lab.last,Math.round((event.clientX-bounds.left)/bounds.width*lab.last)));
  if (frame !== null) pause();
  if (focused || sample !== index) show(sample);
}
let chartDrag;
chart.onclick = scrubChart;
chart.onpointerdown = event => {
  if (chartDrag || event.button !== 0 || !event.isPrimary) return;
  // Let vertical swipes scroll the page. A simple tap is handled by onclick.
  chart.setPointerCapture(event.pointerId);
  chartDrag = {pointer:event.pointerId,x:event.clientX,y:event.clientY};
};
chart.onpointermove = event => {
  if (chartDrag?.pointer !== event.pointerId || !chart.hasPointerCapture(event.pointerId)) return;
  if (!chartDrag.active) {
    const dx = Math.abs(event.clientX-chartDrag.x);
    if (dx < 3 || dx <= Math.abs(event.clientY-chartDrag.y)) return;
    chartDrag.active = true;
  }
  scrubChart(event);
};
chart.onlostpointercapture = event => {
  if (chartDrag?.pointer === event.pointerId) chartDrag = null;
};
scene.onpointerdown = event => {
  if (drag || !event.isPrimary || event.button !== 0) return;
  scene.setPointerCapture(event.pointerId);
  drag = {pointer:event.pointerId,x:event.clientX,y:event.clientY,yaw,pitch};
};
scene.onpointermove = event => {
  if (drag?.pointer !== event.pointerId || !scene.hasPointerCapture(event.pointerId)) return;
  yaw = drag.yaw + (event.clientX-drag.x)*0.5;
  pitch = Math.max(-55,Math.min(90,drag.pitch+(event.clientY-drag.y)*0.4));
  orbit();
};
scene.onlostpointercapture = event => { if (drag?.pointer === event.pointerId) drag = null; };
scene.onkeydown = event => {
  if (!["ArrowUp","ArrowDown","ArrowLeft","ArrowRight"].includes(event.key)) return;
  event.preventDefault();
  if (event.key === "ArrowLeft") yaw -= 5;
  if (event.key === "ArrowRight") yaw += 5;
  if (event.key === "ArrowUp") pitch = Math.min(90,pitch+5);
  if (event.key === "ArrowDown") pitch = Math.max(-55,pitch-5);
  orbit();
};
for (const [i,name] of names.entries()) {
  el("r"+i).onclick = () => graph(i);
  el("r"+i).title = name + " limits " + data.limits[i].join(" to ") + (i === 2 ? " cm" : "°");
}
select("joint");
