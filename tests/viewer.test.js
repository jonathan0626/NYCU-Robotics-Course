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
let tick;
const context = vm.createContext({
  document: {getElementById: key => elements[key], documentElement: {style: {setProperty() {}}}},
  requestAnimationFrame(fn) { tick = fn; return 1; },
  cancelAnimationFrame() { tick = undefined; },
  performance: {now: () => 100},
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
console.log("Validated 1,002 sampled poses, three continuous-time events, orbit and playback.");
