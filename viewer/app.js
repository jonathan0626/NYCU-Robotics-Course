"use strict";

const el = id => document.getElementById(id);
const lab = globalThis.armScene, data = globalThis.motionData;
const scene = el("scene"), chart = el("chart"), seek = el("seek");
let mode = "joint", index = 0, yaw = 34, pitch = 24, projection;
let frame = null, started, drag;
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
  el("arm").innerHTML = lab.robot(projection,mode,index);
}

function show(i) {
  index = i;
  seek.value = i;
  const track = data[mode], valid = track.valid[i];
  el("arm").innerHTML = lab.robot(projection,mode,i);
  el("clock").textContent = data.time[i].toFixed(3) + " s";
  el("xyz").textContent = track.xyz[i].map(value => value.toFixed(1)).join(" / ");
  el("state").textContent = valid ? "Within limits" : "Outside limits";
  el("state").classList.toggle("warning", !valid);
  el("needle").setAttribute("transform", `translate(${1000*i/lab.last} 0)`);
  track.q[i].forEach((q,k) => {
    const [low, high] = data.limits[k];
    const unit = k === 2 ? " cm" : "°";
    el("r"+k).classList.toggle("warning", q < low || q > high);
    el("q"+k).textContent = q.toFixed(1) + unit;
    const offset = Math.min(50, Math.abs(q)*100/(high-low));
    const fill = el("fill"+k);
    fill.style.width = offset + "%";
    fill.style.left = (q < 0 ? 50-offset : 50) + "%";
  });
  if (frame === null) el("play").textContent = i === lab.last ? "Restart" : "Play";
}

function pause() {
  if (frame !== null) cancelAnimationFrame(frame);
  frame = null;
  el("play").textContent = index === lab.last ? "Restart" : "Play";
}

function select(key, i=index) {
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
  show(i);
}

function tick(now) {
  const seconds = Math.max(0,now-started)*Number(el("speed").value)/1000;
  const next = Math.min(lab.last,Math.round(seconds*lab.last/data.time[lab.last]));
  if (next !== index) show(next);
  if (index === lab.last) pause();
  else frame = requestAnimationFrame(tick);
}

el("play").onclick = () => {
  if (frame !== null) return pause();
  if (index === lab.last) show(0);
  started = performance.now() - 1000*data.time[index]/Number(el("speed").value);
  el("play").textContent = "Pause";
  frame = requestAnimationFrame(tick);
};
el("speed").onchange = () => {
  started = performance.now() - 1000*data.time[index]/Number(el("speed").value);
};
seek.oninput = () => { pause(); show(Number(seek.value)); };
el("joint").onclick = () => select("joint");
el("cartesian").onclick = () => select("cartesian");
el("violation").hidden = lab.firstFault < 0;
el("violation").onclick = () => select("cartesian",lab.firstFault);
el("blend").onclick = () => select(mode,lab.last/2);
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
