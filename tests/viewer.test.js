"use strict";
const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");
const read = file => fs.readFileSync("viewer/" + file, "utf8");

// Test the file-based UI using the IDs declared in its HTML and generated rows.
const elements = {};
function register(text) {
  for (const [,id] of text.matchAll(/ id="([^"]+)"/g)) {
    elements[id] = {
      style: {}, attrs: {}, classes: new Set(),
      classList: {toggle(key,on) { this.owner.classes[on ? "add" : "delete"](key); }},
      setAttribute(key,value) { this.attrs[key] = value; },
      set innerHTML(value) { this.markup = value; register(value); },
    };
    elements[id].classList.owner = elements[id];
  }
}
register(read("index.html"));
elements.speed.value = 0.25;
let tick, now = 100;
const listeners = {};
const context = vm.createContext({
  document: {
    getElementById: key => elements[key], documentElement: {style: {setProperty() {}}},
    addEventListener(type,callback) { listeners[type] = callback; },
  },
  requestAnimationFrame(fn) { tick = fn; return 1; },
  cancelAnimationFrame() { tick = undefined; },
  performance: {now: () => now},
});
for (const file of ["samples.js","scene.js","app.js"]) vm.runInContext(read(file),context);
const {motionData,armScene} = context;
assert.equal(motionData.time.length,501);
assert.equal(armScene.firstFault,384);
for (const key of ["joint","cartesian"]) {
  const track = motionData[key];
  const project = armScene.project(34,24);
  for (let i=0; i<501; i++) {
    const valid = track.q[i].every((v,k) => v >= motionData.limits[k][0] && v <= motionData.limits[k][1]);
    assert.equal(valid,track.valid[i]);
    assert.doesNotMatch(armScene.robot(project,key,i),/NaN|Infinity|undefined/);
  }
}
elements.violation.onclick();
assert.equal(elements.clock.textContent,"0.768 s");
assert.equal(elements.state.textContent,"Outside limits");
assert.ok(elements.r4.classes.has("warning"));
elements.joint.onclick();
assert.equal(elements.clock.textContent,"0.768 s");
assert.equal(elements.state.textContent,"Within limits");
elements.blend.onclick();
assert.equal(elements.clock.textContent,"0.500 s");
const initial = elements.arm.markup;
elements.scene.onkeydown({key:"ArrowLeft",preventDefault(){}});
assert.notEqual(elements.arm.markup,initial);
elements.reset.onclick();
assert.equal(elements.arm.markup,initial);
elements.play.onclick();
tick(2100);
assert.equal(elements.play.textContent,"Restart");
elements.play.onclick();
tick(99);
assert.equal(elements.clock.textContent,"0.000 s");
elements.seek.value = 123;
elements.seek.oninput();
assert.equal(elements.clock.textContent,"0.246 s");
assert.equal(tick,undefined);
for (const event of motionData.events) {
  const button = elements["event-"+event.kind];
  button.onclick();
  assert.equal(button.attrs["aria-pressed"],"true");
  assert.equal(elements.clock.textContent,event.time.toFixed(6)+" s");
  assert.equal(elements.state.classes.has("singular"),event.rank === 5);
  assert.doesNotMatch(elements.arm.markup,/NaN|Infinity|undefined/);
  const expected = armScene.robot(armScene.project(34,24),event.mode,Number(elements.seek.value),event);
  assert.equal(elements.arm.markup,expected);
  elements.reset.onclick();
  assert.equal(elements.arm.markup,expected);
}
assert.equal(elements.q4.textContent,"100.0°");
assert.equal(elements.r4.classes.has("warning"),false);
elements.violation.onclick();
assert.equal(elements.r4.classes.has("warning"),true);
assert.equal(elements["event-limit"].attrs["aria-pressed"],"false");

function seekTo(i) {
  elements.seek.value = i;
  elements.seek.oninput();
}
function arrow(key) {
  let cancelled = false;
  elements.seek.onkeydown({key,preventDefault() { cancelled = true; }});
  assert.ok(cancelled);
}

// The closest sample can be either before or after the computed event.
for (const event of motionData.events) {
  const after = motionData.time.findIndex(time => time > event.time);
  const clock = event.time.toFixed(6) + " s";
  elements["event-"+event.kind].onclick();
  elements.previous.onclick();
  assert.equal(Number(elements.seek.value),after-1);
  assert.equal(elements.clock.textContent,motionData.time[after-1].toFixed(3)+" s");
  arrow("ArrowRight");
  assert.equal(elements.clock.textContent,clock);
  assert.ok(elements.seek.attrs["aria-valuetext"].includes(clock));
  elements.next.onclick();
  assert.equal(elements.clock.textContent,motionData.time[after].toFixed(3)+" s");
  if (event.kind === "extension") assert.equal(elements.q2.textContent,"-0.029 cm");
  if (event.kind === "limit") assert.equal(elements.state.textContent,"Outside limits");
  arrow("ArrowLeft");
  assert.equal(elements.clock.textContent,clock);

  // Changing the plan at this position must not snap to a sample or move
  // the event's rank and warning state to the other arm.
  const {other} = event;
  const gap = Math.hypot(...event.xyz.map((v,k)=>v-other.xyz[k])).toFixed(2)+" cm";
  const needle = elements.needle.attrs.transform;
  const originalPose = elements.arm.markup;
  const status = elements.state.textContent;
  elements.r5.onclick();
  elements[other.mode].onclick();
  assert.equal(elements.clock.textContent,clock);
  assert.equal(elements.needle.attrs.transform,needle);
  assert.equal(elements.separation.textContent,gap);
  assert.equal(elements.state.textContent,"Within limits");
  assert.equal(elements.state.classes.has("singular"),false);
  assert.equal(elements["event-"+event.kind].attrs["aria-pressed"],"false");
  assert.equal(elements.r5.attrs["aria-pressed"],"true");
  assert.equal(elements.q5.textContent,other.q[5].toFixed(1)+"°");
  if (event.kind === "limit") assert.equal(elements.q3.textContent,"0.0°");
  assert.equal(elements.xyz.textContent,other.xyz.map(v=>v.toFixed(1)).join(" / "));
  assert.notEqual(elements.arm.markup,originalPose);
  assert.equal(elements.arm.markup,armScene.robot(armScene.project(34,24),other.mode,after,other));
  elements[event.mode].onclick();
  assert.equal(elements.clock.textContent,clock);
  assert.equal(elements.separation.textContent,gap);
  assert.equal(elements.arm.markup,originalPose);
  assert.equal(elements.state.textContent,status);
  assert.equal(elements.state.classes.has("warning"),false);
  assert.equal(elements["event-"+event.kind].attrs["aria-pressed"],"true");
  elements[other.mode].onclick();
  elements.next.onclick();
  assert.equal(elements.clock.textContent,motionData.time[after].toFixed(3)+" s");
}
elements.joint.onclick();
seekTo(383);
elements.next.onclick();
assert.equal(elements.clock.textContent,"0.768 s"); // No Cartesian events on this path.
seekTo(0);
assert.ok(elements.previous.disabled);
elements.stopAtEvents.checked = true;
elements.play.onclick();
// A large gap between animation frames must not skip either singularity.
for (const kind of ["wrist","extension"]) {
  tick(now += 5000);
  assert.equal(elements["event-"+kind].attrs["aria-pressed"],"true");
  assert.equal(tick,undefined);
  elements.play.onclick();
}
tick(now += 5000);
assert.ok(elements.next.disabled);
assert.equal(elements.play.textContent,"Restart");

elements.cartesian.onclick();
seekTo(383);
elements.play.onclick();
tick(now += 8);
assert.equal(elements.clock.textContent,"0.767652 s");
assert.equal(tick,undefined);
elements.play.onclick();
tick(now += 1);
assert.equal(elements.clock.textContent,"0.767652 s");
tick(now += 1);
assert.equal(elements.clock.textContent,"0.768 s");
assert.equal(elements.state.textContent,"Outside limits");

// Change speed between frames. Time before the change uses the old rate.
seekTo(0);
elements.play.onclick();
now += 403;
elements.speed.value = 1;
elements.speed.onchange();
tick(now += 101.5);
assert.equal(elements.clock.textContent,"0.202 s");
context.document.hidden = true;
listeners.visibilitychange();
assert.equal(tick,undefined);
assert.equal(elements.play.textContent,"Play");
console.log("Validated 1,002 sampled poses, three exact events, bidirectional stepping, orbit and playback.");

// Joint inspection changes only the graph.
for (let k=0;k<6;k++) {
  elements["r"+k].onclick();
  assert.equal(elements["r"+k].attrs["aria-pressed"],"true");
  assert.doesNotMatch(elements.chart.markup,/NaN|Infinity|undefined/);
  assert.equal(elements.clock.textContent,"0.202 s");
}
elements["event-extension"].onclick();
assert.equal(elements.separation.textContent,"9.22 cm");
assert.equal(elements.r2.attrs["aria-pressed"],"true");
elements.chart.getBoundingClientRect=()=>({left:100,width:400});
elements.chart.onclick({clientX:300,currentTarget:elements.chart});
assert.equal(elements.clock.textContent,"0.500 s");
const expectedGap=Math.hypot(...motionData.joint.xyz[250].map((v,k)=>v-motionData.cartesian.xyz[250][k]));
assert.equal(elements.separation.textContent,expectedGap.toFixed(2)+" cm");
// A vertical swipe or second finger must not move the playhead.
for (const surface of [elements.chart,elements.scene]) {
  surface.setPointerCapture = id => { surface.captured = id; };
  surface.hasPointerCapture = id => surface.captured === id;
}
const touch = {pointerId:1,button:0,isPrimary:true,clientX:300,clientY:40};
const extra = {...touch,pointerId:2,isPrimary:false};
elements.play.onclick();
elements.chart.onpointerdown(touch);
elements.chart.onpointermove({...touch,clientX:310,clientY:80});
assert.equal(elements.play.textContent,"Pause");
elements.chart.onlostpointercapture(touch);
elements.chart.onpointerdown(touch);
elements.chart.onpointermove({...touch,clientX:200});
assert.equal(elements.play.textContent,"Play");
assert.equal(elements.clock.textContent,"0.250 s");
elements.chart.onpointerdown(extra);
elements.chart.onpointermove({...extra,clientX:400});
elements.chart.onlostpointercapture(extra);
assert.equal(elements.clock.textContent,"0.250 s");
elements.chart.onpointermove({...touch,clientX:550});
assert.equal(elements.clock.textContent,"1.000 s");
elements.chart.onlostpointercapture(touch);
elements.chart.onpointermove(touch);
assert.equal(elements.clock.textContent,"1.000 s");
elements.scene.onpointerdown(touch);
elements.scene.onpointerdown(extra);
elements.scene.onlostpointercapture(extra);
const beforeDrag = elements.arm.markup;
elements.scene.onpointermove({...touch,clientX:340});
assert.notEqual(elements.arm.markup,beforeDrag);
elements.scene.onlostpointercapture(touch);
const afterDrag = elements.arm.markup;
elements.scene.onpointermove(touch);
assert.equal(elements.arm.markup,afterDrag);
// Both paths share one scale. The 100° wrist limit lies inside this axis.
elements.r4.onclick();
const [upper,lower] = ["ceiling","floor"].map(id => parseFloat(elements[id].style.top)*118/100);
assert.ok(upper > 6 && lower < 112);
assert.ok(Math.abs(upper+lower-118) < 1e-8);
for (const y of [upper,lower]) assert.ok(elements.chart.markup.includes(`M0 ${y.toFixed(2)}H1000`));
assert.match(elements.chart.markup,/class="outside-limit"/);
elements.r1.onclick();
assert.doesNotMatch(elements.chart.markup,/class="outside-limit"/);
vm.runInContext(read("workbench.js"),context);
for (const [yaw,pitch] of [[-135,28],[0,90],[0,0],[180,-55]]) {
  const {map}=context.armBench.camera(360,310,yaw,pitch);
  for(const mode of ["joint","cartesian"]) {
    for(const p of [...motionData[mode].xyz,...motionData[mode].shoulder]) {
      const [x,y,z]=map(p);
      assert.ok(x>=0&&x<=360&&y>=0&&y<=310&&Number.isFinite(z));
    }
  }
}
console.log("Validated six axis plots, chart seeking, paired event poses, tool separation and four camera angles.");
