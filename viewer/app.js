"use strict";

const el = id => document.getElementById(id);
const lab = globalThis.armScene, data = globalThis.motionData;
const scene = el("scene"), chart = el("chart"), seek = el("seek");
let mode = "joint", index = 0, yaw = 34, pitch = 24, projection;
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
  `<div class="reading" id="r${k}">
    <b>${name}</b><div class="bar"><span id="fill${k}"></span></div>
    <output id="q${k}"></output>
  </div>`).join("");

function orbit() {
  projection = lab.project(yaw,pitch);
  scene.innerHTML = lab.background(projection,mode) + '<g id="arm"></g>' + lab.labels(projection);
  el("arm").innerHTML = lab.robot(projection,mode,index,focused);
}

function show(i,event=null) {
  index = i;
  seek.value = i;
  if (focused !== event) {
    focused = event;
    el("explanation").textContent = event ? notes[event.kind][1] : defaultNote;
    for (const row of data.events) {
      el("event-"+row.kind).setAttribute("aria-pressed",String(row === event));
    }
  }
  const track = data[mode];
  const joints = event?.q ?? track.q[i];
  const valid = event ? joints.every((v,k) => inRange(v,k)) : track.valid[i];
  el("arm").innerHTML = lab.robot(projection,mode,i,event);
  el("clock").textContent = event ? seconds(event) : data.time[i].toFixed(3) + " s";
  el("xyz").textContent = (event?.xyz ?? track.xyz[i]).map(value => value.toFixed(1)).join(" / ");
  el("state").textContent = event ? notes[event.kind][0] : valid ? "Within limits" : "Outside limits";
  seek.setAttribute("aria-valuetext",el("clock").textContent + ", " + el("state").textContent);
  el("previous").disabled = position() === 0;
  el("next").disabled = position() === duration;
  el("state").classList.toggle("singular", event?.rank < 6);
  el("state").classList.toggle("warning", !valid);
  const fraction = position()/duration;
  el("needle").setAttribute("transform", `translate(${1000*fraction} 0)`);
  joints.forEach((q,k) => {
    const [low, high] = data.limits[k];
    const unit = k === 2 ? " cm" : "°";
    el("r"+k).classList.toggle("warning", !inRange(q,k));
    // The first extension sample after zero is −0.029 cm. Keep its sign visible.
    el("q"+k).textContent = q.toFixed(q !== 0 && Math.abs(q) < 0.05 ? 3 : 1) + unit;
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
  el("play").textContent = index === lab.last ? "Restart" : "Play";
}

function select(key, i=index, event=null) {
  pause();
  mode = key;
  document.documentElement.style.setProperty("--accent",lab.colors[key]);
  for (const kind of ["joint","cartesian"]) el(kind).setAttribute("aria-pressed",String(key === kind));
  el("length").textContent = data[key].length.toFixed(2) + " cm";
  el("stageLabel").textContent = key === "joint" ? "Joint-space motion" : "Cartesian motion";
  const missed = data[key].valid.filter(ok => !ok).length;
  el("summary").textContent = missed ? `${missed} samples above 100°` : "All samples in range";
  el("summary").classList.toggle("warning", missed > 0);
  chart.innerHTML = lab.plot(1000,118,key) +
    '<path id="needle" d="M0 1V117" stroke="#102d4e" stroke-width="2.5"/>';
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
el("joint").onclick = () => select("joint");
el("cartesian").onclick = () => select("cartesian");
el("violation").hidden = lab.firstFault < 0;
el("violation").onclick = () => select("cartesian",lab.firstFault);
el("blend").onclick = () => select(mode,lab.last/2);
for (const event of data.events) {
  el("event-"+event.kind).onclick = () => select(event.mode,nearest(event.time),event);
}
el("reset").onclick = () => { yaw = 34; pitch = 24; orbit(); };
scene.onpointerdown = event => {
  scene.setPointerCapture(event.pointerId);
  drag = {x:event.clientX,y:event.clientY,yaw,pitch};
};
scene.onpointermove = event => {
  if (!drag || !scene.hasPointerCapture(event.pointerId)) return;
  yaw = drag.yaw + (event.clientX-drag.x)*0.5;
  pitch = Math.max(-55,Math.min(75,drag.pitch+(event.clientY-drag.y)*0.4));
  orbit();
};
scene.onlostpointercapture = () => { drag = null; };
scene.onkeydown = event => {
  if (!["ArrowUp","ArrowDown","ArrowLeft","ArrowRight"].includes(event.key)) return;
  event.preventDefault();
  if (event.key === "ArrowLeft") yaw -= 5;
  if (event.key === "ArrowRight") yaw += 5;
  if (event.key === "ArrowUp") pitch = Math.min(75,pitch+5);
  if (event.key === "ArrowDown") pitch = Math.max(-55,pitch-5);
  orbit();
};
for (const [i,name] of names.entries()) {
  el("r"+i).title = name + " limits " + data.limits[i].join(" to ") + (i === 2 ? " cm" : "°");
}
select("joint");
